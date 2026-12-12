// SPDX-License-Identifier: GPL-2.0
/*
 * /proc/pmic loader interface for the Unisoc pm_sys coprocessor (CM4 sensor
 * hub) on boards where the secure world owns its reset.
 *
 * On those boards the pm_sys image is loaded by a user space loader inside a
 * window opened and closed by the kernelbootcp trusted application: the TA
 * holds the CM4 in reset and opens the DDR firewall, the loader copies the
 * image through /proc/pmic/pm_sys, then the TA closes the firewall, verifies
 * the image and releases the reset. This driver only provides the file
 * interface the vendor loader expects. It never touches a reset, clock or
 * sleep control register and it exposes no way to read coprocessor memory.
 *
 * The TA only releases the reset; what the CM4 runs first is a small boot
 * stub at the start of the SP IRAM, which is where its vector table lives.
 * The vendor kernel writes that stub itself, on the first write to an image
 * node after a stop, and so does this driver: see pmic_stub_write_locked().
 *
 * The AP may only touch the pm_sys DDR while the firewall is open, and the
 * kernel has no way to query the firewall. The image node is therefore only
 * writable while the interface is "armed", which takes an explicit write to
 * the stop node and expires on its own after arm_window_ms. The region is
 * mapped while armed and at no other time.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/crc32.h>
#include <linux/cred.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/mfd/syscon.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/proc_fs.h>
#include <linux/regmap.h>
#include <linux/rpmsg/sprd_sipc.h>
#include <linux/sched.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/uidgid.h>
#include <linux/workqueue.h>

#include "sprd_common.h"

#define PMIC_LOADER_COMM	"modem_control"
#define PMIC_LOADER_UID		1000

#define PMIC_PMSYS_SIZE		0x200000
#define PMIC_IRAM_BASE		0x849000
#define PMIC_IRAM_SIZE		0x5000
#define PMIC_COPY_CHUNK		SZ_64K

/* Start of the SP IRAM: vector table and boot stub of the CM4. */
#define PMIC_STUB_BASE		0x800000
#define PMIC_STUB_MAP_SIZE	0x1000
#define PMIC_STUB_MAX_WORDS	0x40

/* AON_APB and PMU_APB registers, all of them only ever read here. */
#define AON_CM4_SYS_SOFT_RST		0x008c
#define  AON_CM4_CORE_SOFT_RST_BIT	BIT(0)
#define  AON_CM4_SYS_SOFT_RST_BIT	BIT(4)
#define AON_SP_CFG_BUS			0x0124
#define  AON_SP_CFG_BUS_SLEEP		BIT(0)
#define  AON_CM4_LOCKUP_STAT		BIT(5)
#define  AON_CM4_SLEEPING_STAT		BIT(6)
#define  AON_SP_AHB_CLK_SOFT_EN		BIT(7)
#define AON_SP_WAKEUP_MASK_EN0		0x0984
#define AON_SP_WAKEUP_MASK_EN1		0x0988
#define AON_SP_WAKEUP_MASK_EN2		0x098c
#define PMU_CP_SOFT_RST			0x00b0
#define  PMU_SP_SYS_SOFT_RST		BIT(8)
#define PMU_SLEEP_CTRL			0x00cc
#define  PMU_SP_SYS_FORCE_DEEP_SLEEP	BIT(20)
#define PMU_SLEEP_STATUS		0x00d4
#define  PMU_AP_SLP_STATUS		GENMASK(3, 0)
#define  PMU_SP_SYS_SLP_STATUS		GENMASK(23, 20)
#define PMU_SP_SYS_DEEP_SLEEP_CNT	0x0774

/*
 * SIPC open request retries after start: immediately, then every second. The
 * vendor kernel sees the hub answer about 1.3 s after the TEE released it.
 */
#define PMIC_REOPEN_PERIOD	HZ

static bool disable;
module_param(disable, bool, 0444);
MODULE_PARM_DESC(disable, "Do not create /proc/pmic at all");

static bool allow_iram;
module_param(allow_iram, bool, 0444);
MODULE_PARM_DESC(allow_iram,
		 "Really write cali_lib data to the SP IRAM instead of discarding it");

static unsigned int reopen_tries = 10;
module_param(reopen_tries, uint, 0644);
MODULE_PARM_DESC(reopen_tries,
		 "SIPC open requests repeated, one per second, after the coprocessor was started");

static bool log_state = true;
module_param(log_state, bool, 0644);
MODULE_PARM_DESC(log_state,
		 "Log the reset and sleep state of the coprocessor when it is stopped, started and at each repeated open request");

static unsigned int arm_window_ms = 5000;
module_param(arm_window_ms, uint, 0644);
MODULE_PARM_DESC(arm_window_ms,
		 "Time after a write to stop during which pm_sys accepts data, 0 for no limit");

static bool write_stub = true;
module_param(write_stub, bool, 0644);
MODULE_PARM_DESC(write_stub,
		 "Write the CM4 boot stub to the SP IRAM on the first pm_sys write after a stop");

static char *stub_source = "auto";
module_param(stub_source, charp, 0644);
MODULE_PARM_DESC(stub_source,
		 "Boot stub to write: dt (sprd,iram-data), builtin, or auto for dt when present and builtin otherwise");

/*
 * The stub the boot loader of the Galaxy Tab A8 carries for the vendor
 * kernel, which gets it as sprd,iram-data: initial stack pointer 0x3800,
 * reset vector 0x9, then Thumb code that ends with a jump to 0x10040000.
 * Used when the device tree the kernel was booted with has no such property.
 */
static const u32 pmic_stub_builtin[] = {
	0x00003800, 0x00000009, 0xf44f4818, 0xf44f2380,
	0xf04f06c0, 0x1d026800, 0x1440f44f, 0x05a0f44f,
	0x07e0f44f, 0x0900f44f, 0x0c10f44f, 0x8024f8c0,
	0x12f8e882, 0xf8df6c02, 0xea42a038, 0x6402020a,
	0x527cea4f, 0x490b6582, 0x0e04f101, 0x8024f8c1,
	0x12f8e88e, 0xea436c0b, 0x640b030a, 0xf240658a,
	0x60022202, 0x4804600a, 0x00004687, 0x60600000,
	0x20000002, 0x60400000, 0x10040000,
};

/* Layout of one /proc/pmic/ldinfo record, as read by the vendor loader. */
struct pmic_load_node {
	char name[32];
	u32 base;
	u32 size;
};

struct pmic_shim {
	struct device *dev;
	struct device_node *sipc_np;
	struct mutex lock;
	struct pmic_load_node ldinfo[2];
	phys_addr_t base;
	void *mem;
	bool armed;
	bool started;
	unsigned long arm_deadline;
	size_t copied;
	size_t discarded;
	struct delayed_work arm_expire;
	struct delayed_work reopen;
	unsigned int reopen_left;
	struct regmap *aon;
	struct regmap *pmu;
	u32 dt_stub[PMIC_STUB_MAX_WORDS];
	unsigned int dt_stub_words;
	bool stub_done;
	bool copy_logged;
	struct delayed_work diag;
	unsigned int diag_step;
};

/*
 * One line with the reset, clock and sleep state of the SP subsystem. These
 * registers sit in always-on domains and are only read. What the values of
 * the sleep status field mean is not documented; the AP field of the same
 * register is printed next to it, as the reading of a subsystem that is
 * certainly running.
 */
static void pmic_diag(struct pmic_shim *s, const char *when)
{
	enum { A8C, A124, A984, A988, A98C, PB0, PCC, PD4, P774, NREGS };
	static const struct {
		bool pmu;
		u16 reg;
	} regs[NREGS] = {
		[A8C]  = { false, AON_CM4_SYS_SOFT_RST },
		[A124] = { false, AON_SP_CFG_BUS },
		[A984] = { false, AON_SP_WAKEUP_MASK_EN0 },
		[A988] = { false, AON_SP_WAKEUP_MASK_EN1 },
		[A98C] = { false, AON_SP_WAKEUP_MASK_EN2 },
		[PB0]  = { true, PMU_CP_SOFT_RST },
		[PCC]  = { true, PMU_SLEEP_CTRL },
		[PD4]  = { true, PMU_SLEEP_STATUS },
		[P774] = { true, PMU_SP_SYS_DEEP_SLEEP_CNT },
	};
	u32 v[NREGS] = { };
	int err = 0;
	int i;

	if (!log_state || !s->aon || !s->pmu)
		return;

	for (i = 0; i < NREGS; i++)
		err |= regmap_read(regs[i].pmu ? s->pmu : s->aon, regs[i].reg,
				   &v[i]);

	dev_info(s->dev,
		 "diag %s: AON 8c=%08x[core_rst=%u sys_rst=%u] 124=%08x[lockup=%u sleeping=%u ahb_clk_en=%u cfg_bus_sleep=%u] 984=%08x 988=%08x 98c=%08x PMU b0=%08x[sp_sys_rst=%u] cc=%08x[sp_force_ds=%u] d4=%08x[slp sp=%lu ap=%lu] 774=%08x%s\n",
		 when,
		 v[A8C], !!(v[A8C] & AON_CM4_CORE_SOFT_RST_BIT),
		 !!(v[A8C] & AON_CM4_SYS_SOFT_RST_BIT),
		 v[A124], !!(v[A124] & AON_CM4_LOCKUP_STAT),
		 !!(v[A124] & AON_CM4_SLEEPING_STAT),
		 !!(v[A124] & AON_SP_AHB_CLK_SOFT_EN),
		 !!(v[A124] & AON_SP_CFG_BUS_SLEEP),
		 v[A984], v[A988], v[A98C],
		 v[PB0], !!(v[PB0] & PMU_SP_SYS_SOFT_RST),
		 v[PCC], !!(v[PCC] & PMU_SP_SYS_FORCE_DEEP_SLEEP),
		 v[PD4], FIELD_GET(PMU_SP_SYS_SLP_STATUS, v[PD4]),
		 FIELD_GET(PMU_AP_SLP_STATUS, v[PD4]),
		 v[P774], err ? " (read error, values unreliable)" : "");
}

/* One and three seconds after start. */
static void pmic_diag_work(struct work_struct *work)
{
	struct pmic_shim *s = container_of(to_delayed_work(work),
					   struct pmic_shim, diag);

	if (s->diag_step++) {
		pmic_diag(s, "start +3s");
		return;
	}

	pmic_diag(s, "start +1s");
	schedule_delayed_work(&s->diag, 2 * HZ);
}

static u32 pmic_stub_crc(const u32 *words, unsigned int n)
{
	u32 crc = ~0U;
	unsigned int i;

	for (i = 0; i < n; i++) {
		__le32 w = cpu_to_le32(words[i]);

		crc = crc32_le(crc, (const u8 *)&w, sizeof(w));
	}

	return ~crc;
}

/*
 * The boot loader adds sprd,iram-data and sprd,iram-dsize to the node whose
 * sprd,name is "pmic". Take the stub from there when the tree the kernel
 * runs on has it, wherever the node is, provided the node describes the same
 * IRAM as this driver writes to.
 */
static void pmic_stub_parse_dt(struct pmic_shim *s)
{
	struct device_node *np;
	struct resource res;
	u32 dsize;
	u32 crc;
	int n;

	np = of_node_get(s->dev->of_node);
	if (!of_property_present(np, "sprd,iram-data")) {
		of_node_put(np);
		np = of_find_node_with_property(NULL, "sprd,iram-data");
	}
	if (!np) {
		dev_info(s->dev, "stub: no sprd,iram-data in the device tree\n");
		return;
	}

	n = of_property_count_u32_elems(np, "sprd,iram-data");
	if (!of_property_read_u32(np, "sprd,iram-dsize", &dsize)) {
		if (n < 0 || dsize > (u32)n) {
			dev_warn(s->dev,
				 "stub: %pOF: sprd,iram-dsize %u but %d words of sprd,iram-data, ignored\n",
				 np, dsize, n);
			goto out;
		}
		n = dsize;
	}

	if (n < 2 || n > PMIC_STUB_MAX_WORDS) {
		dev_warn(s->dev, "stub: %pOF: %d words of sprd,iram-data, ignored\n",
			 np, n);
		goto out;
	}

	if (of_address_to_resource(np, 0, &res) ||
	    res.start != PMIC_STUB_BASE) {
		dev_warn(s->dev,
			 "stub: %pOF: sprd,iram-data is not for the IRAM at %#x, ignored\n",
			 np, PMIC_STUB_BASE);
		goto out;
	}

	if (of_property_read_u32_array(np, "sprd,iram-data", s->dt_stub, n))
		goto out;

	s->dt_stub_words = n;
	crc = pmic_stub_crc(s->dt_stub, n);
	dev_info(s->dev,
		 "stub: %d words of sprd,iram-data in %pOF, crc32 %08x, built-in table has %zu words, crc32 %08x\n",
		 n, np, crc, ARRAY_SIZE(pmic_stub_builtin),
		 pmic_stub_crc(pmic_stub_builtin,
			       ARRAY_SIZE(pmic_stub_builtin)));
out:
	of_node_put(np);
}

static const u32 *pmic_stub_select(struct pmic_shim *s, unsigned int *words,
				   const char **source)
{
	const unsigned int nb = ARRAY_SIZE(pmic_stub_builtin);
	const char *want = stub_source ? stub_source : "auto";
	unsigned int n = s->dt_stub_words;
	unsigned int i;

	if (sysfs_streq(want, "builtin"))
		goto builtin;

	if (sysfs_streq(want, "dt")) {
		if (!n)
			return NULL;
		goto dt;
	}

	if (!sysfs_streq(want, "auto"))
		dev_warn(s->dev, "stub: unknown stub_source, using auto\n");

	if (!n)
		goto builtin;

	for (i = 0; i < min(n, nb); i++)
		if (s->dt_stub[i] != pmic_stub_builtin[i])
			break;

	if (i < nb || n != nb)
		dev_warn(s->dev,
			 "stub: device tree (%u words, crc32 %08x) and built-in table (%u words, crc32 %08x) differ from word %u on, using the device tree\n",
			 n, pmic_stub_crc(s->dt_stub, n), nb,
			 pmic_stub_crc(pmic_stub_builtin, nb), i);
dt:
	*words = n;
	*source = "the device tree";
	return s->dt_stub;

builtin:
	*words = nb;
	*source = "the built-in table";
	return pmic_stub_builtin;
}

/*
 * Write the boot stub, once per arming and before any image data, the way the
 * vendor kernel does on the first write to an image node after a stop.
 *
 * The IRAM hangs the bus instead of failing when the SP subsystem is not
 * reachable, so the write only happens in the state the vendor sequence has
 * at that point: SP_SYS and CM4_SYS out of reset, forced deep sleep cleared,
 * and the core itself still held in reset. None of that is changed here. If
 * it does not hold the IRAM is left alone and the image write fails, since an
 * image without its stub is of no use. The IRAM is never read, not even to
 * verify.
 */
static int pmic_stub_write_locked(struct pmic_shim *s)
{
	u32 rst = 0, slp = 0, cprst = 0;
	const char *source = NULL;
	unsigned int words = 0;
	void __iomem *iram;
	const u32 *stub;
	unsigned int i;

	if (s->stub_done)
		return 0;

	if (!write_stub) {
		s->stub_done = true;
		dev_info(s->dev, "stub: not written, SP IRAM not touched (write_stub=0)\n");
		return 0;
	}

	stub = pmic_stub_select(s, &words, &source);
	if (!stub) {
		dev_err_ratelimited(s->dev,
				    "stub: stub_source=dt but no usable sprd,iram-data, SP IRAM not touched, pm_sys write refused\n");
		return -ENOENT;
	}

	if (!s->aon || !s->pmu) {
		dev_err_ratelimited(s->dev,
				    "stub: no AON_APB/PMU_APB regmap to check the SP state with, SP IRAM not touched, pm_sys write refused\n");
		return -ENODEV;
	}

	if (regmap_read(s->aon, AON_CM4_SYS_SOFT_RST, &rst) ||
	    regmap_read(s->pmu, PMU_SLEEP_CTRL, &slp) ||
	    regmap_read(s->pmu, PMU_CP_SOFT_RST, &cprst)) {
		dev_err_ratelimited(s->dev,
				    "stub: SP state unreadable, SP IRAM not touched, pm_sys write refused\n");
		return -EIO;
	}

	if (!(rst & AON_CM4_CORE_SOFT_RST_BIT) ||
	    (rst & AON_CM4_SYS_SOFT_RST_BIT) ||
	    (slp & PMU_SP_SYS_FORCE_DEEP_SLEEP) ||
	    (cprst & PMU_SP_SYS_SOFT_RST)) {
		dev_err_ratelimited(s->dev,
				    "stub: SP not in the state to load it, SP IRAM not touched, pm_sys write refused: AON 8c=%08x (core reset %u want 1, CM4_SYS reset %u want 0) PMU cc=%08x (SP forced deep sleep %u want 0) PMU b0=%08x (SP_SYS reset %u want 0)\n",
				    rst, !!(rst & AON_CM4_CORE_SOFT_RST_BIT),
				    !!(rst & AON_CM4_SYS_SOFT_RST_BIT),
				    slp, !!(slp & PMU_SP_SYS_FORCE_DEEP_SLEEP),
				    cprst, !!(cprst & PMU_SP_SYS_SOFT_RST));
		return -EBUSY;
	}

	iram = ioremap(PMIC_STUB_BASE, PMIC_STUB_MAP_SIZE);
	if (!iram) {
		dev_err(s->dev, "stub: failed to map the SP IRAM, pm_sys write refused\n");
		return -ENOMEM;
	}

	for (i = 0; i < words; i++)
		writel(stub[i], iram + i * sizeof(u32));

	iounmap(iram);
	s->stub_done = true;

	dev_info(s->dev,
		 "stub: %u words from %s written to the SP IRAM at %#x, crc32 %08x, not read back\n",
		 words, source, PMIC_STUB_BASE, pmic_stub_crc(stub, words));

	return 0;
}

static int pmic_check_loader(struct pmic_shim *s, const char *node)
{
	uid_t uid = from_kuid(&init_user_ns, current_euid());

	if (!strcmp(current->comm, PMIC_LOADER_COMM) &&
	    (uid == 0 || uid == PMIC_LOADER_UID))
		return 0;

	dev_warn_ratelimited(s->dev, "%s: write refused for %s[%d] uid %u\n",
			     node, current->comm, task_pid_nr(current), uid);
	return -EPERM;
}

static void pmic_disarm_locked(struct pmic_shim *s, const char *why)
{
	if (!s->armed)
		return;

	s->armed = false;
	memunmap(s->mem);
	s->mem = NULL;
	cancel_delayed_work(&s->arm_expire);

	dev_info(s->dev,
		 "disarmed (%s): %zu bytes copied to pm_sys, %zu cali_lib bytes discarded\n",
		 why, s->copied, s->discarded);
}

static bool pmic_arm_expired(struct pmic_shim *s)
{
	return arm_window_ms && time_after_eq(jiffies, s->arm_deadline);
}

static void pmic_arm_expire_work(struct work_struct *work)
{
	struct pmic_shim *s = container_of(to_delayed_work(work),
					   struct pmic_shim, arm_expire);

	mutex_lock(&s->lock);
	if (s->armed && pmic_arm_expired(s))
		pmic_disarm_locked(s, "arm window expired");
	mutex_unlock(&s->lock);
}

static void pmic_reopen_work(struct work_struct *work)
{
	struct pmic_shim *s = container_of(to_delayed_work(work),
					   struct pmic_shim, reopen);
	int pending;

	if (log_state)
		sprd_pmsys_log_state_of_node(s->sipc_np);

	pending = sprd_sipc_reannounce(s->sipc_np);
	if (pending < 0) {
		dev_info(s->dev, "no SIPC instance for %pOF to announce channels on (%d)\n",
			 s->sipc_np, pending);
		return;
	}

	if (!pending) {
		dev_info(s->dev, "all SIPC channels answered by the coprocessor\n");
		return;
	}

	if (s->reopen_left && --s->reopen_left)
		schedule_delayed_work(&s->reopen, PMIC_REOPEN_PERIOD);
	else
		dev_info(s->dev, "%d SIPC channel(s) still unanswered, giving up\n",
			 pending);
}

static ssize_t pmic_ldinfo_read(struct file *file, char __user *buf,
				size_t count, loff_t *ppos)
{
	struct pmic_shim *s = pde_data(file_inode(file));

	return simple_read_from_buffer(buf, count, ppos, s->ldinfo,
				       sizeof(s->ldinfo));
}

static ssize_t pmic_status_read(struct file *file, char __user *buf,
				size_t count, loff_t *ppos)
{
	struct pmic_shim *s = pde_data(file_inode(file));
	const char *str = READ_ONCE(s->started) ? "started\n" : "stopped\n";

	return simple_read_from_buffer(buf, count, ppos, str, strlen(str));
}

/*
 * Arm the image node. The vendor loader writes here right after the TA has
 * opened the firewall and right before it copies the image. Content starting
 * with '0' only disarms, which lets a loader close the node before it asks
 * the TA to shut the firewall again.
 */
static ssize_t pmic_stop_write(struct file *file, const char __user *buf,
			       size_t count, loff_t *ppos)
{
	struct pmic_shim *s = pde_data(file_inode(file));
	char c = '1';
	int ret;

	ret = pmic_check_loader(s, "stop");
	if (ret)
		return ret;

	if (count && get_user(c, buf))
		return -EFAULT;

	mutex_lock(&s->lock);

	if (c == '0') {
		pmic_disarm_locked(s, "stop 0");
		pmic_diag(s, "stop 0");
		goto out;
	}

	if (!s->armed) {
		s->mem = memremap(s->base, PMIC_PMSYS_SIZE, MEMREMAP_WC);
		if (!s->mem) {
			dev_err(s->dev, "stop: failed to map %pa\n", &s->base);
			count = -ENOMEM;
			goto out;
		}
		s->armed = true;
	}

	s->started = false;
	s->copied = 0;
	s->discarded = 0;
	s->stub_done = false;
	s->copy_logged = false;
	cancel_delayed_work_sync(&s->reopen);
	cancel_delayed_work_sync(&s->diag);

	if (log_state)
		sprd_pmsys_log_state_of_node(s->sipc_np);
	pmic_diag(s, "armed");

	if (arm_window_ms) {
		unsigned long window = msecs_to_jiffies(arm_window_ms);

		s->arm_deadline = jiffies + window;
		cancel_delayed_work(&s->arm_expire);
		schedule_delayed_work(&s->arm_expire, window + 1);
		dev_info(s->dev,
			 "armed by %s[%d]: pm_sys writes to %pa accepted for %u ms, no reset register touched\n",
			 current->comm, task_pid_nr(current), &s->base,
			 arm_window_ms);
	} else {
		dev_info(s->dev,
			 "armed by %s[%d]: pm_sys writes to %pa accepted until start, no reset register touched\n",
			 current->comm, task_pid_nr(current), &s->base);
	}

out:
	mutex_unlock(&s->lock);
	return count;
}

static ssize_t pmic_start_write(struct file *file, const char __user *buf,
				size_t count, loff_t *ppos)
{
	struct pmic_shim *s = pde_data(file_inode(file));
	int ret;

	ret = pmic_check_loader(s, "start");
	if (ret)
		return ret;

	mutex_lock(&s->lock);
	pmic_disarm_locked(s, "start");
	s->started = true;
	dev_info(s->dev,
		 "start by %s[%d]: status is now started, reset release is left to the TEE\n",
		 current->comm, task_pid_nr(current));

	pmic_diag(s, "start");
	cancel_delayed_work_sync(&s->diag);
	s->diag_step = 0;
	schedule_delayed_work(&s->diag, HZ);

	if (s->sipc_np) {
		cancel_delayed_work_sync(&s->reopen);
		s->reopen_left = max(reopen_tries, 1U);
		schedule_delayed_work(&s->reopen, 0);
	}
	mutex_unlock(&s->lock);

	return count;
}

static ssize_t pmic_pmsys_write(struct file *file, const char __user *buf,
				size_t count, loff_t *ppos)
{
	struct pmic_shim *s = pde_data(file_inode(file));
	loff_t pos = *ppos;
	size_t done = 0;
	void *bounce;
	ssize_t ret;

	ret = pmic_check_loader(s, "pm_sys");
	if (ret)
		return ret;

	if (pos < 0)
		return -EINVAL;
	if (pos >= PMIC_PMSYS_SIZE)
		return -ENOSPC;
	count = min_t(size_t, count, PMIC_PMSYS_SIZE - pos);
	if (!count)
		return 0;

	bounce = kvmalloc(min_t(size_t, count, PMIC_COPY_CHUNK), GFP_KERNEL);
	if (!bounce)
		return -ENOMEM;

	mutex_lock(&s->lock);

	if (s->armed && pmic_arm_expired(s))
		pmic_disarm_locked(s, "arm window expired");

	if (!s->armed) {
		dev_warn(s->dev,
			 "pm_sys: write of %zu bytes at %#llx refused, not armed (write to stop first)\n",
			 count, pos);
		ret = -EPERM;
		goto out;
	}

	ret = pmic_stub_write_locked(s);
	if (ret)
		goto out;

	while (done < count) {
		size_t n = min_t(size_t, count - done, PMIC_COPY_CHUNK);

		if (copy_from_user(bounce, buf + done, n)) {
			ret = -EFAULT;
			break;
		}
		memcpy(s->mem + pos + done, bounce, n);
		done += n;
	}

	if (done) {
		s->copied += done;
		*ppos = pos + done;
		ret = done;
		dev_info(s->dev,
			 "pm_sys: %zu bytes copied at offset %#llx (%zu since armed)\n",
			 done, pos, s->copied);
		if (!s->copy_logged) {
			s->copy_logged = true;
			pmic_diag(s, "after first pm_sys write");
		}
	}

out:
	mutex_unlock(&s->lock);
	kvfree(bounce);
	return ret;
}

static ssize_t pmic_iram_copy(struct pmic_shim *s, const char __user *buf,
			      size_t count, loff_t pos)
{
	void __iomem *iram;
	void *bounce;
	ssize_t ret = count;

	bounce = memdup_user(buf, count);
	if (IS_ERR(bounce))
		return PTR_ERR(bounce);

	mutex_lock(&s->lock);

	if (s->armed && pmic_arm_expired(s))
		pmic_disarm_locked(s, "arm window expired");

	if (!s->armed) {
		dev_warn(s->dev, "cali_lib: write refused, not armed\n");
		ret = -EPERM;
		goto out;
	}

	iram = ioremap(PMIC_IRAM_BASE + pos, count);
	if (!iram) {
		ret = -ENOMEM;
		goto out;
	}

	memcpy_toio(iram, bounce, count);
	iounmap(iram);
	dev_info(s->dev, "cali_lib: %zu bytes copied to the SP IRAM at offset %#llx\n",
		 count, pos);

out:
	mutex_unlock(&s->lock);
	kfree(bounce);
	return ret;
}

/*
 * The calibration library lives in the SP IRAM, which hangs the bus when the
 * SP subsystem is not clocked. Unless allow_iram is set the data is accepted,
 * so that the vendor loader carries on, and dropped without any access.
 */
static ssize_t pmic_cali_write(struct file *file, const char __user *buf,
			       size_t count, loff_t *ppos)
{
	struct pmic_shim *s = pde_data(file_inode(file));
	loff_t pos = *ppos;
	ssize_t ret;

	ret = pmic_check_loader(s, "cali_lib");
	if (ret)
		return ret;

	if (pos < 0)
		return -EINVAL;
	if (pos >= PMIC_IRAM_SIZE)
		return -ENOSPC;
	count = min_t(size_t, count, PMIC_IRAM_SIZE - pos);
	if (!count)
		return 0;

	if (allow_iram) {
		ret = pmic_iram_copy(s, buf, count, pos);
		if (ret < 0)
			return ret;
	} else {
		mutex_lock(&s->lock);
		if (!s->discarded)
			dev_info(s->dev,
				 "cali_lib: data accepted and discarded, SP IRAM not touched (allow_iram=0)\n");
		s->discarded += count;
		mutex_unlock(&s->lock);
	}

	*ppos = pos + count;
	return count;
}

static const struct proc_ops pmic_ldinfo_ops = {
	.proc_read	= pmic_ldinfo_read,
	.proc_lseek	= default_llseek,
};

static const struct proc_ops pmic_status_ops = {
	.proc_read	= pmic_status_read,
	.proc_lseek	= default_llseek,
};

static const struct proc_ops pmic_stop_ops = {
	.proc_write	= pmic_stop_write,
	.proc_lseek	= noop_llseek,
};

static const struct proc_ops pmic_start_ops = {
	.proc_write	= pmic_start_write,
	.proc_lseek	= noop_llseek,
};

static const struct proc_ops pmic_pmsys_ops = {
	.proc_write	= pmic_pmsys_write,
	.proc_lseek	= default_llseek,
};

static const struct proc_ops pmic_cali_ops = {
	.proc_write	= pmic_cali_write,
	.proc_lseek	= default_llseek,
};

static const struct {
	const char *name;
	umode_t mode;
	const struct proc_ops *ops;
} pmic_nodes[] = {
	{ "ldinfo",	0444, &pmic_ldinfo_ops },
	{ "status",	0444, &pmic_status_ops },
	{ "stop",	0220, &pmic_stop_ops },
	{ "start",	0220, &pmic_start_ops },
	{ "pm_sys",	0220, &pmic_pmsys_ops },
	{ "cali_lib",	0220, &pmic_cali_ops },
};

static int pmic_shim_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct proc_dir_entry *dir, *entry;
	struct reserved_mem *rmem;
	struct device_node *np;
	struct pmic_shim *s;
	int i;

	s = devm_kzalloc(dev, sizeof(*s), GFP_KERNEL);
	if (!s)
		return -ENOMEM;

	np = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL, "no memory-region\n");

	rmem = of_reserved_mem_lookup(np);
	of_node_put(np);
	if (!rmem)
		return dev_err_probe(dev, -EINVAL, "memory-region is not reserved\n");

	if (rmem->size < PMIC_PMSYS_SIZE || rmem->base > U32_MAX - PMIC_PMSYS_SIZE)
		return dev_err_probe(dev, -EINVAL,
				     "memory-region %pa+%pa cannot hold pm_sys\n",
				     &rmem->base, &rmem->size);

	s->dev = dev;
	s->base = rmem->base;
	s->sipc_np = of_parse_phandle(dev->of_node, "sprd,sipc", 0);
	mutex_init(&s->lock);
	INIT_DELAYED_WORK(&s->arm_expire, pmic_arm_expire_work);
	INIT_DELAYED_WORK(&s->reopen, pmic_reopen_work);
	INIT_DELAYED_WORK(&s->diag, pmic_diag_work);

	/*
	 * The registers that tell the state of the SP subsystem are reached
	 * through the syscon handles of the coprocessor node. Without them
	 * the stub is never written.
	 */
	if (s->sipc_np) {
		s->aon = syscon_regmap_lookup_by_phandle(s->sipc_np,
							 "sprd,syscon-aon-apb");
		s->pmu = syscon_regmap_lookup_by_phandle(s->sipc_np,
							 "sprd,syscon-pmu-apb");
		if (PTR_ERR(s->aon) == -EPROBE_DEFER ||
		    PTR_ERR(s->pmu) == -EPROBE_DEFER) {
			of_node_put(s->sipc_np);
			return -EPROBE_DEFER;
		}
		if (IS_ERR(s->aon) || IS_ERR(s->pmu)) {
			dev_warn(dev, "no AON_APB/PMU_APB syscon in %pOF: no boot stub, no state log\n",
				 s->sipc_np);
			s->aon = NULL;
			s->pmu = NULL;
		}
	}

	pmic_stub_parse_dt(s);

	strscpy(s->ldinfo[0].name, "pm_sys", sizeof(s->ldinfo[0].name));
	s->ldinfo[0].base = rmem->base;
	s->ldinfo[0].size = PMIC_PMSYS_SIZE;
	strscpy(s->ldinfo[1].name, "cali_lib", sizeof(s->ldinfo[1].name));
	s->ldinfo[1].base = PMIC_IRAM_BASE;
	s->ldinfo[1].size = PMIC_IRAM_SIZE;

	dir = proc_mkdir("pmic", NULL);
	if (!dir) {
		of_node_put(s->sipc_np);
		return dev_err_probe(dev, -ENOMEM, "failed to create /proc/pmic\n");
	}

	for (i = 0; i < ARRAY_SIZE(pmic_nodes); i++) {
		entry = proc_create_data(pmic_nodes[i].name, pmic_nodes[i].mode,
					 dir, pmic_nodes[i].ops, s);
		if (!entry) {
			proc_remove(dir);
			of_node_put(s->sipc_np);
			return dev_err_probe(dev, -ENOMEM,
					     "failed to create /proc/pmic/%s\n",
					     pmic_nodes[i].name);
		}
		proc_set_user(entry, GLOBAL_ROOT_UID, KGIDT_INIT(PMIC_LOADER_UID));
	}

	platform_set_drvdata(pdev, s);

	dev_info(dev,
		 "/proc/pmic ready: pm_sys %pa+%#x writable only while armed, cali_lib %s, no reset control, SIPC re-open %s\n",
		 &s->base, PMIC_PMSYS_SIZE,
		 allow_iram ? "written to the SP IRAM" : "discarded",
		 s->sipc_np ? "on start" : "unavailable");
	dev_info(dev,
		 "boot stub: write_stub=%d stub_source=%s; when enabled it is written to the SP IRAM at %#x on the first pm_sys write after each stop%s\n",
		 write_stub, stub_source ? stub_source : "auto", PMIC_STUB_BASE,
		 s->aon ? ", only with the core in reset and the SP subsystem out of reset" :
			  ", impossible without the syscon handles");

	return 0;
}

static const struct of_device_id pmic_shim_of_match[] = {
	{ .compatible = "sprd,pmsys-proc-loader" },
	{ }
};

static struct platform_driver pmic_shim_driver = {
	.probe = pmic_shim_probe,
	.driver = {
		.name = "sprd-pmic-proc",
		.of_match_table = pmic_shim_of_match,
		/* the proc files and the armed mapping are never torn down */
		.suppress_bind_attrs = true,
	},
};

static int __init pmic_shim_init(void)
{
	if (disable) {
		pr_info("sprd-pmic-proc: disabled on the command line, no /proc/pmic\n");
		return 0;
	}

	return platform_driver_register(&pmic_shim_driver);
}
device_initcall(pmic_shim_init);
