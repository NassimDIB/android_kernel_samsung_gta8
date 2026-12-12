// SPDX-License-Identifier: GPL-2.0-only
/*
 * DDR frequency scaling (DFS) through the PM sys (SP/CM4) firmware.
 *
 * The DDR frequency is changed by the pm_sys firmware. The AP asks for it
 * over bare smsg on channel 22 (SMSG_CH_PM_CTRL): requests are
 * SMSG_TYPE_DFS with the command in the flag field, replies come back as
 * SMSG_TYPE_DFS_RSP. There is no shared-memory ring behind this channel,
 * the 8-byte mailbox message is the whole protocol.
 *
 * Once enabled, the firmware scales the frequency on its own from the bus
 * load ("auto DFS"). The AP only votes for a floor, as the highest
 * frequency of the scenes that are currently entered. A scene whose
 * frequency is DFS_BACKDOOR pins the DDR at the backdoor frequency instead.
 *
 * The scenes are entered by the kernel (display on/off) and by the vendor
 * HALs, which expect the interface of the vendor driver:
 *   /sys/class/devfreq/scene-frequency/sprd-governor/
 *
 * The raw channel stays available for probing:
 *   echo "<cmd> [value]" > /sys/kernel/debug/sprd-sipc-dfs/send   (hex)
 *   cat /sys/kernel/debug/sprd-sipc-dfs/status
 */

#include <linux/ctype.h>
#include <linux/debugfs.h>
#include <linux/devfreq.h>
#include "../devfreq/governor.h"
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/slab.h>
#include <linux/soc/sprd/ddr_dfs.h>

#include "sprd_sipc.h"

#define DFS_CMD_NORMAL		0x0000
#define DFS_CMD_ENABLE		0x0300
#define DFS_CMD_DISABLE		0x0305
#define DFS_CMD_AUTO_ENABLE	0x0310
#define DFS_CMD_AUTO_DISABLE	0x0315
#define DFS_CMD_INQ_DDR_FREQ	0x0500
#define DFS_CMD_INQ_CP_FREQ	0x0503
#define DFS_CMD_INQ_DDR_TABLE	0x0505
#define DFS_CMD_INQ_STATUS	0x050A
#define DFS_CMD_INQ_AUTO_STATUS	0x050B
#define DFS_CMD_INQ_OVERFLOW	0x0510
#define DFS_CMD_INQ_UNDERFLOW	0x0520
#define DFS_CMD_SET_DDR_FREQ	0x0600

#define DFS_RET_ADJ_OK		0x0000
#define DFS_RET_ADJ_VER_FAIL	0x0001
#define DFS_RET_ADJ_BUSY	0x0002
#define DFS_RET_ADJ_NOCHANGE	0x0003
#define DFS_RET_ADJ_FAIL	0x0004
#define DFS_RET_DISABLE		0x0005
#define DFS_RET_ON_OFF_SUCCEED	0x0300
#define DFS_RET_INQ_SUCCEED	0x0500
#define DFS_RET_SET_SUCCEED	0x0600
#define DFS_RET_PARA_OK		0x070F
#define DFS_RET_DEBUG_OK	0x0F00

#define DFS_FREQ_NUM		8
#define DFS_BACKDOOR		0xbacd
#define DFS_INIT_TRIES		30

static bool dfs_auto = true;
module_param(dfs_auto, bool, 0444);
MODULE_PARM_DESC(dfs_auto,
		 "Enable DDR frequency scaling in the pm_sys firmware (default: on)");

struct dfs_scene {
	const char *name;
	u32 freq;
	u32 count;
};

struct sipc_dfs {
	struct sipc_channel *channel;
	struct dentry *debugfs;

	spinlock_t lock;		/* last response */
	bool have_rsp;
	u8 rsp_type;
	u16 rsp_cmd;
	u32 rsp_value;
	struct completion rsp_done;
	struct mutex msg_lock;		/* one request at a time */

	struct delayed_work init_work;
	unsigned int init_tries;
	bool ready;

	u32 table[DFS_FREQ_NUM];
	u32 overflow[DFS_FREQ_NUM];
	u32 underflow[DFS_FREQ_NUM];

	struct mutex scene_lock;	/* scenes, votes, backdoor */
	struct dfs_scene *scenes;
	int scene_num;
	u32 last_vote;
	u32 force_freq;
	u32 backdoor_freq;
	u32 backdoor_count;

	struct platform_device *pdev;
	struct devfreq_dev_profile profile;
	struct devfreq *devfreq;
};

static struct sipc_dfs *g_dfs;

/* ---- messages ----------------------------------------------------------- */

static void sipc_dfs_rx(struct sipc_channel *channel, u8 type, u16 cmd, u32 value)
{
	struct sipc_dfs *dfs = channel->priv;
	unsigned long flags;

	dev_dbg(channel->parent, "dfs rx: type=0x%02x flag=0x%04x value=0x%08x\n",
		type, cmd, value);

	spin_lock_irqsave(&dfs->lock, flags);
	dfs->have_rsp = true;
	dfs->rsp_type = type;
	dfs->rsp_cmd = cmd;
	dfs->rsp_value = value;
	spin_unlock_irqrestore(&dfs->lock, flags);
	complete(&dfs->rsp_done);
}

static int dfs_ret_to_errno(u16 flag)
{
	switch (flag) {
	case DFS_RET_ADJ_OK:
	case DFS_RET_ON_OFF_SUCCEED:
	case DFS_RET_INQ_SUCCEED:
	case DFS_RET_SET_SUCCEED:
	case DFS_RET_PARA_OK:
	case DFS_RET_DEBUG_OK:
		return 0;
	case DFS_RET_ADJ_VER_FAIL:
		return -EIO;
	case DFS_RET_ADJ_BUSY:
		return -EBUSY;
	case DFS_RET_ADJ_NOCHANGE:
	case DFS_RET_ADJ_FAIL:
		return -EFAULT;
	case DFS_RET_DISABLE:
		return -EPERM;
	default:
		return -EINVAL;
	}
}

/* Raw exchange: the answer is left in dfs->rsp_*. */
static int dfs_xfer(struct sipc_dfs *dfs, u16 cmd, u32 value, unsigned int wait_ms)
{
	int ret;

	reinit_completion(&dfs->rsp_done);
	ret = sipc_send(dfs->channel, SMSG_TYPE_DFS, cmd, value);
	if (ret)
		return ret;
	if (!wait_for_completion_timeout(&dfs->rsp_done, msecs_to_jiffies(wait_ms)))
		return -ETIMEDOUT;
	return 0;
}

static int dfs_msg(struct sipc_dfs *dfs, u16 cmd, u32 value, u32 *data,
		   unsigned int wait_ms)
{
	unsigned long flags;
	u16 flag;
	u32 rsp;
	int ret;

	if (!test_bit(SIPC_REMOTE_OPEN, &dfs->channel->state))
		return -ENOENT;

	mutex_lock(&dfs->msg_lock);
	ret = dfs_xfer(dfs, cmd, value, wait_ms);
	spin_lock_irqsave(&dfs->lock, flags);
	flag = dfs->rsp_cmd;
	rsp = dfs->rsp_value;
	spin_unlock_irqrestore(&dfs->lock, flags);
	mutex_unlock(&dfs->msg_lock);
	if (ret)
		return ret;

	ret = dfs_ret_to_errno(flag);
	if (ret)
		dev_dbg(dfs->channel->parent,
			"dfs cmd 0x%04x value %u: answer 0x%04x value %u\n",
			cmd, value, flag, rsp);
	if (data)
		*data = rsp;
	return ret;
}

/* ---- scenes ------------------------------------------------------------- */

static struct dfs_scene *dfs_find_scene(struct sipc_dfs *dfs, const char *name)
{
	int i;

	for (i = 0; i < dfs->scene_num; i++)
		if (!strcmp(dfs->scenes[i].name, name))
			return &dfs->scenes[i];
	return NULL;
}

/* Vote for the highest frequency among the entered scenes. */
static int dfs_apply_votes(struct sipc_dfs *dfs)
{
	u32 target = 0;
	int i, ret;

	lockdep_assert_held(&dfs->scene_lock);

	if (!dfs->ready)
		return 0;

	for (i = 0; i < dfs->scene_num; i++) {
		struct dfs_scene *scene = &dfs->scenes[i];

		if (scene->count && scene->freq != DFS_BACKDOOR &&
		    scene->freq > target)
			target = scene->freq;
	}
	if (target == dfs->last_vote)
		return 0;

	ret = dfs_msg(dfs, DFS_CMD_NORMAL, target, NULL, 500);
	if (!ret)
		dfs->last_vote = target;
	return ret;
}

static int dfs_force_freq(struct sipc_dfs *dfs, u32 freq)
{
	int ret;

	lockdep_assert_held(&dfs->scene_lock);

	if (!dfs->ready)
		return -ENOENT;
	ret = dfs_msg(dfs, DFS_CMD_SET_DDR_FREQ, freq, NULL, 500);
	if (!ret)
		dfs->force_freq = freq;
	return ret;
}

static int dfs_release_freq(struct sipc_dfs *dfs)
{
	int ret;

	lockdep_assert_held(&dfs->scene_lock);

	if (!dfs->ready)
		return -ENOENT;
	ret = dfs_msg(dfs, DFS_CMD_AUTO_ENABLE, 0, NULL, 2000);
	if (!ret)
		dfs->force_freq = 0;
	return ret;
}

static int dfs_backdoor_get(struct sipc_dfs *dfs)
{
	int ret = 0;

	lockdep_assert_held(&dfs->scene_lock);

	if (!dfs->backdoor_freq)
		return -EINVAL;
	if (!dfs->backdoor_count++ && dfs->ready)
		ret = dfs_force_freq(dfs, dfs->backdoor_freq);
	return ret;
}

static int dfs_backdoor_put(struct sipc_dfs *dfs)
{
	int ret = 0;

	lockdep_assert_held(&dfs->scene_lock);

	if (!dfs->backdoor_freq || !dfs->backdoor_count)
		return -EINVAL;
	if (!--dfs->backdoor_count && dfs->ready)
		ret = dfs_release_freq(dfs);
	return ret;
}

/**
 * sprd_ddr_dfs_scene_request() - enter a DDR frequency scene
 * @name: scene name from the device tree
 *
 * A scene entered before the firmware is ready is applied once it is.
 */
int sprd_ddr_dfs_scene_request(const char *name)
{
	struct sipc_dfs *dfs = g_dfs;
	struct dfs_scene *scene;
	int ret;

	if (!dfs)
		return -ENOENT;

	mutex_lock(&dfs->scene_lock);
	scene = dfs_find_scene(dfs, name);
	if (!scene) {
		ret = -EINVAL;
	} else {
		scene->count++;
		if (scene->freq == DFS_BACKDOOR)
			ret = dfs_backdoor_get(dfs);
		else
			ret = dfs_apply_votes(dfs);
	}
	mutex_unlock(&dfs->scene_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(sprd_ddr_dfs_scene_request);

/**
 * sprd_ddr_dfs_scene_exit() - leave a DDR frequency scene
 * @name: scene name from the device tree
 */
int sprd_ddr_dfs_scene_exit(const char *name)
{
	struct sipc_dfs *dfs = g_dfs;
	struct dfs_scene *scene;
	int ret = 0;

	if (!dfs)
		return -ENOENT;

	mutex_lock(&dfs->scene_lock);
	scene = dfs_find_scene(dfs, name);
	if (!scene) {
		ret = -EINVAL;
	} else if (scene->count) {
		scene->count--;
		if (scene->freq == DFS_BACKDOOR)
			ret = dfs_backdoor_put(dfs);
		else
			ret = dfs_apply_votes(dfs);
	}
	mutex_unlock(&dfs->scene_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(sprd_ddr_dfs_scene_exit);

/* ---- firmware bring-up -------------------------------------------------- */

static void dfs_init_work(struct work_struct *work)
{
	struct sipc_dfs *dfs = container_of(to_delayed_work(work),
					    struct sipc_dfs, init_work);
	struct device *dev = dfs->channel->parent;
	u32 cur = 0;
	int i, ret;

	if (dfs->ready)
		return;

	ret = dfs_msg(dfs, DFS_CMD_ENABLE, 0, NULL, 2000);
	if (ret) {
		if (++dfs->init_tries < DFS_INIT_TRIES)
			schedule_delayed_work(&dfs->init_work, 2 * HZ);
		else
			dev_err(dev, "dfs: enable failed (%d), giving up\n", ret);
		return;
	}

	for (i = 0; i < DFS_FREQ_NUM; i++) {
		if (dfs_msg(dfs, DFS_CMD_INQ_DDR_TABLE, i, &dfs->table[i], 500))
			dfs->table[i] = 0;
		if (dfs_msg(dfs, DFS_CMD_INQ_OVERFLOW, i, &dfs->overflow[i], 500))
			dfs->overflow[i] = 0;
		if (dfs_msg(dfs, DFS_CMD_INQ_UNDERFLOW, i, &dfs->underflow[i], 500))
			dfs->underflow[i] = 0;
	}

	ret = dfs_msg(dfs, DFS_CMD_AUTO_ENABLE, 0, NULL, 2000);
	if (ret) {
		dev_err(dev, "dfs: auto enable failed (%d)\n", ret);
		return;
	}

	mutex_lock(&dfs->scene_lock);
	dfs->ready = true;
	dfs->last_vote = 0;
	ret = dfs_apply_votes(dfs);
	if (!ret && dfs->backdoor_count)
		ret = dfs_force_freq(dfs, dfs->backdoor_freq);
	mutex_unlock(&dfs->scene_lock);

	dfs_msg(dfs, DFS_CMD_INQ_DDR_FREQ, 0, &cur, 500);
	dev_info(dev,
		 "dfs: DDR scaling enabled, table %u %u %u %u %u %u %u %u MHz, vote %u, now %u MHz (%d)\n",
		 dfs->table[0], dfs->table[1], dfs->table[2], dfs->table[3],
		 dfs->table[4], dfs->table[5], dfs->table[6], dfs->table[7],
		 dfs->last_vote, cur, ret);
}

static int sipc_dfs_open(struct sipc_channel *channel)
{
	struct sipc_dfs *dfs = channel->priv;

	dev_info(channel->parent, "dfs channel %d: remote opened\n", channel->id);
	if (dfs_auto && !dfs->ready)
		schedule_delayed_work(&dfs->init_work, 0);
	return 0;
}

static void sipc_dfs_close(struct sipc_channel *channel)
{
	struct sipc_dfs *dfs = channel->priv;

	dev_info(channel->parent, "dfs channel %d: closed\n", channel->id);
	cancel_delayed_work_sync(&dfs->init_work);
	mutex_lock(&dfs->scene_lock);
	dfs->ready = false;
	dfs->init_tries = 0;
	mutex_unlock(&dfs->scene_lock);
}

/* ---- vendor sysfs interface --------------------------------------------- */

static ssize_t dfs_scene_name(const char *buf, char *name, size_t size)
{
	size_t len = 0;

	while (buf[len] && !isspace(buf[len]))
		len++;
	if (!len || len >= size)
		return -EINVAL;
	memcpy(name, buf, len);
	name[len] = '\0';
	return len;
}

static ssize_t scenario_dfs_store(struct device *dev, struct device_attribute *attr,
				  const char *buf, size_t count)
{
	char name[32];
	int ret;

	if (dfs_scene_name(buf, name, sizeof(name)) < 0)
		return -EINVAL;
	ret = sprd_ddr_dfs_scene_request(name);
	if (ret)
		dev_dbg(dev, "scene %s: enter failed (%d)\n", name, ret);
	return count;
}
static DEVICE_ATTR_WO(scenario_dfs);

static ssize_t exit_scene_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	char name[32];
	int ret;

	if (dfs_scene_name(buf, name, sizeof(name)) < 0)
		return -EINVAL;
	ret = sprd_ddr_dfs_scene_exit(name);
	if (ret)
		dev_dbg(dev, "scene %s: exit failed (%d)\n", name, ret);
	return count;
}
static DEVICE_ATTR_WO(exit_scene);

static ssize_t scene_boost_dfs_store(struct device *dev, struct device_attribute *attr,
				     const char *buf, size_t count)
{
	unsigned int enable, freq;

	if (sscanf(buf, "%u %u", &enable, &freq) < 2)
		return count;
	if (enable == 1)
		sprd_ddr_dfs_scene_request("boost");
	else if (enable == 0)
		sprd_ddr_dfs_scene_exit("boost");
	return count;
}
static DEVICE_ATTR_WO(scene_boost_dfs);

static ssize_t scene_freq_set_store(struct device *dev, struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct sipc_dfs *dfs = g_dfs;
	struct dfs_scene *scene;
	unsigned int freq;
	char name[32];
	ssize_t len;

	len = dfs_scene_name(buf, name, sizeof(name));
	if (len < 0)
		return -EINVAL;
	if (kstrtouint(skip_spaces(buf + len), 0, &freq))
		return count;

	mutex_lock(&dfs->scene_lock);
	scene = dfs_find_scene(dfs, name);
	if (scene && scene->freq != DFS_BACKDOOR && freq != DFS_BACKDOOR) {
		scene->freq = freq;
		dfs_apply_votes(dfs);
	}
	mutex_unlock(&dfs->scene_lock);
	return count;
}
static DEVICE_ATTR_WO(scene_freq_set);

static ssize_t scene_dfs_list_show(struct device *dev, struct device_attribute *attr,
				   char *buf)
{
	struct sipc_dfs *dfs = g_dfs;
	ssize_t count = 0;
	int i;

	mutex_lock(&dfs->scene_lock);
	for (i = 0; i < dfs->scene_num; i++)
		count += sysfs_emit_at(buf, count, "%s freq %u  magic 0x0 count %u\n",
				       dfs->scenes[i].name, dfs->scenes[i].freq,
				       dfs->scenes[i].count);
	mutex_unlock(&dfs->scene_lock);
	return count;
}
static DEVICE_ATTR_RO(scene_dfs_list);

static ssize_t dfs_show_inq(char *buf, u16 cmd)
{
	u32 data;
	int ret;

	ret = dfs_msg(g_dfs, cmd, 0, &data, 500);
	if (ret)
		return ret;
	return sysfs_emit(buf, "%u\n", data);
}

static ssize_t ddrinfo_cur_freq_show(struct device *dev, struct device_attribute *attr,
				     char *buf)
{
	return dfs_show_inq(buf, DFS_CMD_INQ_DDR_FREQ);
}
static DEVICE_ATTR_RO(ddrinfo_cur_freq);

static ssize_t ddrinfo_cp_freq_show(struct device *dev, struct device_attribute *attr,
				    char *buf)
{
	return dfs_show_inq(buf, DFS_CMD_INQ_CP_FREQ);
}
static DEVICE_ATTR_RO(ddrinfo_cp_freq);

static ssize_t ddrinfo_ap_freq_show(struct device *dev, struct device_attribute *attr,
				    char *buf)
{
	return sysfs_emit(buf, "%u\n", g_dfs->last_vote);
}
static DEVICE_ATTR_RO(ddrinfo_ap_freq);

static ssize_t dfs_show_table(char *buf, const u32 *table, bool skip_zero)
{
	ssize_t count = 0;
	int i;

	for (i = 0; i < DFS_FREQ_NUM; i++)
		if (table[i] || !skip_zero)
			count += sysfs_emit_at(buf, count, "%u ", table[i]);
	count += sysfs_emit_at(buf, count, "\n");
	return count;
}

static ssize_t ddrinfo_freq_table_show(struct device *dev, struct device_attribute *attr,
				       char *buf)
{
	return dfs_show_table(buf, g_dfs->table, true);
}
static DEVICE_ATTR_RO(ddrinfo_freq_table);

static ssize_t scaling_overflow_show(struct device *dev, struct device_attribute *attr,
				     char *buf)
{
	return dfs_show_table(buf, g_dfs->overflow, false);
}
static DEVICE_ATTR_RO(scaling_overflow);

static ssize_t scaling_underflow_show(struct device *dev, struct device_attribute *attr,
				      char *buf)
{
	return dfs_show_table(buf, g_dfs->underflow, false);
}
static DEVICE_ATTR_RO(scaling_underflow);

static ssize_t dfs_on_off_show(struct device *dev, struct device_attribute *attr,
			       char *buf)
{
	return dfs_show_inq(buf, DFS_CMD_INQ_STATUS);
}

static ssize_t dfs_on_off_store(struct device *dev, struct device_attribute *attr,
				const char *buf, size_t count)
{
	bool enable;
	int ret;

	if (kstrtobool(buf, &enable))
		return -EINVAL;
	ret = dfs_msg(g_dfs, enable ? DFS_CMD_ENABLE : DFS_CMD_DISABLE, 0, NULL, 2000);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(dfs_on_off);

static ssize_t auto_dfs_on_off_show(struct device *dev, struct device_attribute *attr,
				    char *buf)
{
	return dfs_show_inq(buf, DFS_CMD_INQ_AUTO_STATUS);
}

static ssize_t auto_dfs_on_off_store(struct device *dev, struct device_attribute *attr,
				     const char *buf, size_t count)
{
	bool enable;
	int ret;

	if (kstrtobool(buf, &enable))
		return -EINVAL;
	ret = dfs_msg(g_dfs, enable ? DFS_CMD_AUTO_ENABLE : DFS_CMD_AUTO_DISABLE,
		      0, NULL, 2000);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(auto_dfs_on_off);

static ssize_t scaling_force_ddr_freq_show(struct device *dev,
					   struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", g_dfs->force_freq);
}

static ssize_t scaling_force_ddr_freq_store(struct device *dev,
					    struct device_attribute *attr,
					    const char *buf, size_t count)
{
	struct sipc_dfs *dfs = g_dfs;
	unsigned int freq;
	int ret;

	if (kstrtouint(buf, 0, &freq))
		return -EINVAL;

	mutex_lock(&dfs->scene_lock);
	ret = freq ? dfs_force_freq(dfs, freq) : dfs_release_freq(dfs);
	mutex_unlock(&dfs->scene_lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(scaling_force_ddr_freq);

static ssize_t backdoor_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	return sysfs_emit(buf, "%u\n", g_dfs->backdoor_count);
}

static ssize_t backdoor_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct sipc_dfs *dfs = g_dfs;
	bool enable;
	int ret;

	if (kstrtobool(buf, &enable))
		return -EINVAL;

	mutex_lock(&dfs->scene_lock);
	ret = enable ? dfs_backdoor_get(dfs) : dfs_backdoor_put(dfs);
	mutex_unlock(&dfs->scene_lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(backdoor);

static struct attribute *dfs_gov_attrs[] = {
	&dev_attr_scaling_force_ddr_freq.attr,
	&dev_attr_scaling_overflow.attr,
	&dev_attr_scaling_underflow.attr,
	&dev_attr_dfs_on_off.attr,
	&dev_attr_auto_dfs_on_off.attr,
	&dev_attr_ddrinfo_cur_freq.attr,
	&dev_attr_ddrinfo_ap_freq.attr,
	&dev_attr_ddrinfo_cp_freq.attr,
	&dev_attr_ddrinfo_freq_table.attr,
	&dev_attr_scenario_dfs.attr,
	&dev_attr_exit_scene.attr,
	&dev_attr_scene_freq_set.attr,
	&dev_attr_scene_boost_dfs.attr,
	&dev_attr_scene_dfs_list.attr,
	&dev_attr_backdoor.attr,
	NULL,
};

static const struct attribute_group dfs_gov_group = {
	.name = "sprd-governor",
	.attrs = dfs_gov_attrs,
};

/*
 * The devfreq device only carries the sysfs directory the HALs look for:
 * the firmware picks the frequency, not the devfreq core.
 */
static int dfs_gov_get_target(struct devfreq *devfreq, unsigned long *freq)
{
	*freq = devfreq->previous_freq;
	return 0;
}

static int dfs_gov_event(struct devfreq *devfreq, unsigned int event, void *data)
{
	switch (event) {
	case DEVFREQ_GOV_START:
		return sysfs_create_group(&devfreq->dev.kobj, &dfs_gov_group);
	case DEVFREQ_GOV_STOP:
		sysfs_remove_group(&devfreq->dev.kobj, &dfs_gov_group);
		return 0;
	default:
		return 0;
	}
}

static struct devfreq_governor dfs_governor = {
	.name = "sprd-governor",
	.flags = DEVFREQ_GOV_FLAG_IMMUTABLE,
	.get_target_freq = dfs_gov_get_target,
	.event_handler = dfs_gov_event,
};

static int dfs_devfreq_target(struct device *dev, unsigned long *freq, u32 flags)
{
	return 0;
}

static const unsigned int dfs_default_table[] = {
	256, 384, 512, 768, 1024, 1333, 1866
};

static int dfs_devfreq_register(struct sipc_dfs *dfs)
{
	struct device *dev;
	int i, ret;

	dfs->pdev = platform_device_register_simple("scene-frequency",
						    PLATFORM_DEVID_NONE, NULL, 0);
	if (IS_ERR(dfs->pdev))
		return PTR_ERR(dfs->pdev);
	dev = &dfs->pdev->dev;

	for (i = 0; i < ARRAY_SIZE(dfs_default_table); i++) {
		ret = dev_pm_opp_add(dev, dfs_default_table[i] * 1000000UL, 0);
		if (ret)
			goto err_opp;
	}

	ret = devfreq_add_governor(&dfs_governor);
	if (ret)
		goto err_opp;

	dfs->profile.target = dfs_devfreq_target;
	dfs->profile.initial_freq = dfs_default_table[0] * 1000000UL;
	dfs->devfreq = devfreq_add_device(dev, &dfs->profile, dfs_governor.name, NULL);
	if (IS_ERR(dfs->devfreq)) {
		ret = PTR_ERR(dfs->devfreq);
		dfs->devfreq = NULL;
		goto err_gov;
	}
	return 0;

err_gov:
	devfreq_remove_governor(&dfs_governor);
err_opp:
	dev_pm_opp_remove_all_dynamic(dev);
	platform_device_unregister(dfs->pdev);
	dfs->pdev = NULL;
	return ret;
}

static void dfs_devfreq_unregister(struct sipc_dfs *dfs)
{
	if (!dfs->pdev)
		return;
	devfreq_remove_device(dfs->devfreq);
	devfreq_remove_governor(&dfs_governor);
	dev_pm_opp_remove_all_dynamic(&dfs->pdev->dev);
	platform_device_unregister(dfs->pdev);
}

/* ---- raw channel in debugfs --------------------------------------------- */

static ssize_t sipc_dfs_send_write(struct file *file, const char __user *buf,
				   size_t count, loff_t *ppos)
{
	struct sipc_dfs *dfs = file->private_data;
	char kbuf[32];
	unsigned int cmd, value = 0;
	int n, ret;

	if (count >= sizeof(kbuf))
		return -EINVAL;
	if (copy_from_user(kbuf, buf, count))
		return -EFAULT;
	kbuf[count] = '\0';

	n = sscanf(kbuf, "%x %x", &cmd, &value);
	if (n < 1 || cmd > 0xffff)
		return -EINVAL;

	mutex_lock(&dfs->msg_lock);
	ret = dfs_xfer(dfs, cmd, value, 2000);
	mutex_unlock(&dfs->msg_lock);
	if (ret == -ETIMEDOUT) {
		dev_warn(dfs->channel->parent, "dfs cmd 0x%04x: no response\n", cmd);
		ret = 0;
	}

	return ret ? ret : count;
}

static const struct file_operations sipc_dfs_send_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.write = sipc_dfs_send_write,
};

static int sipc_dfs_status_show(struct seq_file *s, void *unused)
{
	struct sipc_dfs *dfs = s->private;
	struct sipc_channel *channel = dfs->channel;
	unsigned long flags;

	seq_printf(s, "remote_open: %d\n",
		   !!test_bit(SIPC_REMOTE_OPEN, &channel->state));
	seq_printf(s, "ready: %d\n", dfs->ready);
	spin_lock_irqsave(&dfs->lock, flags);
	if (dfs->have_rsp)
		seq_printf(s, "last_rsp: type=0x%02x flag=0x%04x value=0x%08x\n",
			   dfs->rsp_type, dfs->rsp_cmd, dfs->rsp_value);
	else
		seq_puts(s, "last_rsp: none\n");
	spin_unlock_irqrestore(&dfs->lock, flags);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(sipc_dfs_status);

/* ---- channel ------------------------------------------------------------ */

static void sipc_dfs_free(struct sipc_channel *channel)
{
	struct sipc_dfs *dfs = channel->priv;

	cancel_delayed_work_sync(&dfs->init_work);
	if (g_dfs == dfs) {
		dfs_devfreq_unregister(dfs);
		g_dfs = NULL;
	}
	debugfs_remove_recursive(dfs->debugfs);
	kfree(dfs->scenes);
	kfree(dfs);
}

static struct sipc_channel_ops sipc_dfs_ops = {
	.rx = sipc_dfs_rx,
	.open = sipc_dfs_open,
	.close = sipc_dfs_close,
	.free = sipc_dfs_free,
};

static int dfs_parse_scenes(struct sipc_dfs *dfs, struct device_node *np)
{
	int i, num;

	of_property_read_u32(np, "sprd,dfs-backdoor-mhz", &dfs->backdoor_freq);

	num = of_property_count_strings(np, "sprd,dfs-scenes");
	if (num <= 0)
		return 0;

	dfs->scenes = kzalloc_objs(*dfs->scenes, num, GFP_KERNEL);
	if (!dfs->scenes)
		return -ENOMEM;

	for (i = 0; i < num; i++) {
		if (of_property_read_string_index(np, "sprd,dfs-scenes", i,
						  &dfs->scenes[i].name) ||
		    of_property_read_u32_index(np, "sprd,dfs-scene-mhz", i,
					       &dfs->scenes[i].freq))
			return -EINVAL;
	}
	dfs->scene_num = num;
	return 0;
}

int sipc_dfs_init(struct sipc_channel *channel)
{
	struct sipc_dfs *dfs;
	int ret;

	dfs = kzalloc_obj(*dfs, GFP_KERNEL);
	if (!dfs)
		return -ENOMEM;

	dfs->channel = channel;
	spin_lock_init(&dfs->lock);
	init_completion(&dfs->rsp_done);
	mutex_init(&dfs->msg_lock);
	mutex_init(&dfs->scene_lock);
	INIT_DELAYED_WORK(&dfs->init_work, dfs_init_work);
	memcpy(dfs->table, dfs_default_table, sizeof(dfs_default_table));

	ret = dfs_parse_scenes(dfs, channel->node);
	if (ret) {
		kfree(dfs->scenes);
		kfree(dfs);
		return ret;
	}

	dfs->debugfs = debugfs_create_dir("sprd-sipc-dfs", NULL);
	debugfs_create_file("send", 0200, dfs->debugfs, dfs, &sipc_dfs_send_fops);
	debugfs_create_file("status", 0444, dfs->debugfs, dfs, &sipc_dfs_status_fops);

	channel->priv = dfs;
	channel->ops = &sipc_dfs_ops;

	if (!g_dfs) {
		g_dfs = dfs;
		ret = dfs_devfreq_register(dfs);
		if (ret)
			dev_warn(channel->parent,
				 "dfs: no devfreq interface (%d)\n", ret);
	}

	return 0;
}
