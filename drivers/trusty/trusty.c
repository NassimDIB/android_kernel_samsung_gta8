/*
 * Copyright (C) 2013 Google, Inc.
 *
 * This software is licensed under the terms of the GNU General Public
 * License version 2, as published by the Free Software Foundation, and
 * may be copied, distributed, and modified under those terms.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 */

#include <linux/arm-smccc.h>
#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/percpu.h>
#include <linux/platform_device.h>
#include <linux/psci.h>
#include <linux/slab.h>
#include <linux/stat.h>
#include <linux/string.h>
#include <linux/workqueue.h>
#include <linux/trusty/smcall.h>
#include <linux/trusty/sm_err.h>
#include <linux/trusty/trusty.h>

#define TRUSTY_VERSION_STR_MAX	1024
#define TRUSTY_FIQ_RESTART_MAX	10000

/* trusty.disable=1: never issue a single SMC, do not create any device */
static bool trusty_disable;
module_param_named(disable, trusty_disable, bool, 0444);

/* trusty.stage=<n>: stop the bring-up after stage n (see trusty.h) */
static unsigned int trusty_stage = TRUSTY_STAGE_TSHM;
module_param_named(stage, trusty_stage, uint, 0444);

/*
 * trusty.call_timeout_ms=<n>: give up on a standard call which is still
 * busy/interrupted after n ms instead of retrying forever. 0 = no limit.
 */
static unsigned int trusty_call_timeout_ms = 20000;
module_param_named(call_timeout_ms, trusty_call_timeout_ms, uint, 0644);

/*
 * trusty.can_down_check=0: stop asking trusty whether a CPU may be powered
 * down (SMC_FC_CPU_CAN_DOWN). Can be changed at run time.
 */
static bool trusty_can_down_check = true;
module_param_named(can_down_check, trusty_can_down_check, bool, 0644);

static DEFINE_PER_CPU(unsigned long, trusty_can_down_allowed);
static DEFINE_PER_CPU(unsigned long, trusty_can_down_refused);

struct trusty_state;

struct trusty_work {
	struct trusty_state *ts;
	struct work_struct work;
};

struct trusty_state {
	struct mutex smc_lock;
	struct atomic_notifier_head notifier;
	struct completion cpu_idle_completion;
	char *version_str;
	u32 api_version;
	bool dead;
	bool irq_ready;
	struct device *dev;
	struct workqueue_struct *nop_wq;
	struct trusty_work __percpu *nop_works;
	struct list_head nop_queue;
	spinlock_t nop_lock; /* protects nop_queue */
	bool veto_registered;
};

/* true while SMCs to Trusty are allowed */
static bool trusty_ready;

bool trusty_stage_enabled(unsigned int stage)
{
	return !trusty_disable && READ_ONCE(trusty_ready) &&
	       trusty_stage >= stage;
}
EXPORT_SYMBOL(trusty_stage_enabled);

static ulong smc(ulong r0, ulong r1, ulong r2, ulong r3)
{
	struct arm_smccc_res res;

	arm_smccc_smc(r0, r1, r2, r3, 0, 0, 0, 0, &res);

	return res.a0;
}

static void trusty_mark_dead(struct trusty_state *s, const char *why,
			     u32 smcnr, int ret)
{
	if (s->dead)
		return;

	s->dead = true;
	WRITE_ONCE(trusty_ready, false);
	dev_err(s->dev,
		"%s (smc 0x%x, ret %d): trusty calls are now disabled until reboot\n",
		why, smcnr, ret);
}

/*
 * Trusty keeps per-cpu state the non-secure side cannot see, such as a timer
 * armed for a sleeping trusted application. A CPU that is powered down takes
 * that timer with it and the application never wakes up, so the PSCI idle and
 * hotplug paths ask first.
 *
 * The answer is 0 when the CPU has to stay up and non-zero when it may go
 * down. An unknown call also reads as non-zero, so a trusty without the call
 * never holds a CPU back. This is the convention of the vendor kernel, which
 * refuses to suspend or unplug a CPU exactly when the call returns 0.
 *
 * Called on the CPU in question with interrupts disabled.
 */
static bool trusty_cpu_can_down(unsigned int cpu)
{
	if (!READ_ONCE(trusty_ready) || !READ_ONCE(trusty_can_down_check))
		return true;

	if ((u32)smc(SMC_FC_CPU_CAN_DOWN, cpu, 0, 0)) {
		this_cpu_inc(trusty_can_down_allowed);
		return true;
	}

	this_cpu_inc(trusty_can_down_refused);

	return false;
}

s32 trusty_fast_call32(struct device *dev, u32 smcnr, u32 a0, u32 a1, u32 a2)
{
	if (WARN_ON(!SMC_IS_FASTCALL(smcnr)))
		return SM_ERR_INVALID_PARAMETERS;
	if (WARN_ON(SMC_IS_SMC64(smcnr)))
		return SM_ERR_INVALID_PARAMETERS;
	if (!READ_ONCE(trusty_ready))
		return SM_ERR_UNDEFINED_SMC;

	return smc(smcnr, a0, a1, a2);
}
EXPORT_SYMBOL(trusty_fast_call32);

#ifdef CONFIG_64BIT
s64 trusty_fast_call64(struct device *dev, u64 smcnr, u64 a0, u64 a1, u64 a2)
{
	if (WARN_ON(!SMC_IS_FASTCALL(smcnr)))
		return SM_ERR_INVALID_PARAMETERS;
	if (WARN_ON(!SMC_IS_SMC64(smcnr)))
		return SM_ERR_INVALID_PARAMETERS;
	if (!READ_ONCE(trusty_ready))
		return SM_ERR_UNDEFINED_SMC;

	return smc(smcnr, a0, a1, a2);
}
EXPORT_SYMBOL(trusty_fast_call64);
#endif

static bool trusty_deadline_passed(unsigned long deadline)
{
	return trusty_call_timeout_ms && time_after(jiffies, deadline);
}

static ulong trusty_std_call_inner(struct device *dev, ulong smcnr,
				   ulong a0, ulong a1, ulong a2)
{
	ulong ret;
	int retry = 5;
	int fiq_restarts = 0;

	dev_dbg(dev, "%s(0x%lx 0x%lx 0x%lx 0x%lx)\n",
		__func__, smcnr, a0, a1, a2);
	while (true) {
		ret = smc(smcnr, a0, a1, a2);
		while ((s32)ret == SM_ERR_FIQ_INTERRUPTED) {
			if (++fiq_restarts > TRUSTY_FIQ_RESTART_MAX)
				return (ulong)SM_ERR_INTERNAL_FAILURE;
			ret = smc(SMC_SC_RESTART_FIQ, 0, 0, 0);
		}
		if ((int)ret != SM_ERR_BUSY || !retry)
			break;

		dev_dbg(dev, "%s(0x%lx 0x%lx 0x%lx 0x%lx) returned busy, retry\n",
			__func__, smcnr, a0, a1, a2);
		retry--;
	}

	return ret;
}

static ulong trusty_std_call_helper(struct device *dev, ulong smcnr,
				    ulong a0, ulong a1, ulong a2,
				    unsigned long deadline)
{
	ulong ret;
	int sleep_time = 1;
	struct trusty_state *s = platform_get_drvdata(to_platform_device(dev));

	while (true) {
		local_irq_disable();
		atomic_notifier_call_chain(&s->notifier, TRUSTY_CALL_PREPARE,
					   NULL);
		ret = trusty_std_call_inner(dev, smcnr, a0, a1, a2);
		atomic_notifier_call_chain(&s->notifier, TRUSTY_CALL_RETURNED,
					   NULL);
		local_irq_enable();

		if ((int)ret != SM_ERR_BUSY)
			break;

		if (trusty_deadline_passed(deadline))
			break;

		if (sleep_time == 256)
			dev_warn(dev, "%s(0x%lx 0x%lx 0x%lx 0x%lx) returned busy\n",
				 __func__, smcnr, a0, a1, a2);
		dev_dbg(dev, "%s(0x%lx 0x%lx 0x%lx 0x%lx) returned busy, wait %d ms\n",
			__func__, smcnr, a0, a1, a2, sleep_time);

		msleep(sleep_time);
		if (sleep_time < 1000)
			sleep_time <<= 1;

		dev_dbg(dev, "%s(0x%lx 0x%lx 0x%lx 0x%lx) retry\n",
			__func__, smcnr, a0, a1, a2);
	}

	if (sleep_time > 256 && (int)ret != SM_ERR_BUSY)
		dev_warn(dev, "%s(0x%lx 0x%lx 0x%lx 0x%lx) busy cleared\n",
			 __func__, smcnr, a0, a1, a2);

	return ret;
}

static void trusty_std_call_cpu_idle(struct trusty_state *s)
{
	int ret;

	ret = wait_for_completion_timeout(&s->cpu_idle_completion, HZ * 10);
	if (!ret) {
		dev_warn(s->dev,
			 "%s: timed out waiting for cpu idle to clear, retry anyway\n",
			 __func__);
	}
}

s32 trusty_std_call32(struct device *dev, u32 smcnr, u32 a0, u32 a1, u32 a2)
{
	int ret;
	unsigned long deadline;
	struct trusty_state *s;

	if (WARN_ON(!dev))
		return SM_ERR_INVALID_PARAMETERS;
	if (WARN_ON(SMC_IS_FASTCALL(smcnr)))
		return SM_ERR_INVALID_PARAMETERS;
	if (WARN_ON(SMC_IS_SMC64(smcnr)))
		return SM_ERR_INVALID_PARAMETERS;

	s = platform_get_drvdata(to_platform_device(dev));
	if (!s || s->dead)
		return SM_ERR_INTERNAL_FAILURE;

	if (smcnr != SMC_SC_NOP) {
		mutex_lock(&s->smc_lock);
		reinit_completion(&s->cpu_idle_completion);
		if (s->dead) {
			mutex_unlock(&s->smc_lock);
			return SM_ERR_INTERNAL_FAILURE;
		}
	}

	dev_dbg(dev, "%s(0x%x 0x%x 0x%x 0x%x) started\n",
		__func__, smcnr, a0, a1, a2);

	deadline = jiffies + msecs_to_jiffies(trusty_call_timeout_ms);

	ret = trusty_std_call_helper(dev, smcnr, a0, a1, a2, deadline);
	while (ret == SM_ERR_INTERRUPTED || ret == SM_ERR_CPU_IDLE) {
		dev_dbg(dev, "%s(0x%x 0x%x 0x%x 0x%x) interrupted\n",
			__func__, smcnr, a0, a1, a2);
		if (trusty_deadline_passed(deadline))
			break;
		if (ret == SM_ERR_CPU_IDLE)
			trusty_std_call_cpu_idle(s);
		ret = trusty_std_call_helper(dev, SMC_SC_RESTART_LAST, 0, 0, 0,
					     deadline);
	}
	dev_dbg(dev, "%s(0x%x 0x%x 0x%x 0x%x) returned 0x%x\n",
		__func__, smcnr, a0, a1, a2, ret);

	if (ret == SM_ERR_PANIC) {
		trusty_mark_dead(s, "trusty crashed", smcnr, ret);
	} else if (ret == SM_ERR_INTERRUPTED || ret == SM_ERR_CPU_IDLE ||
		   ret == SM_ERR_BUSY) {
		trusty_mark_dead(s, "standard call did not complete in time",
				 smcnr, ret);
		ret = SM_ERR_INTERNAL_FAILURE;
	}

	if (smcnr == SMC_SC_NOP)
		complete(&s->cpu_idle_completion);
	else
		mutex_unlock(&s->smc_lock);

	return ret;
}
EXPORT_SYMBOL(trusty_std_call32);

int trusty_call_notifier_register(struct device *dev, struct notifier_block *n)
{
	struct trusty_state *s = platform_get_drvdata(to_platform_device(dev));

	return atomic_notifier_chain_register(&s->notifier, n);
}
EXPORT_SYMBOL(trusty_call_notifier_register);

int trusty_call_notifier_unregister(struct device *dev,
				    struct notifier_block *n)
{
	struct trusty_state *s = platform_get_drvdata(to_platform_device(dev));

	return atomic_notifier_chain_unregister(&s->notifier, n);
}
EXPORT_SYMBOL(trusty_call_notifier_unregister);

void trusty_irq_set_ready(struct device *dev, bool ready)
{
	struct trusty_state *s = platform_get_drvdata(to_platform_device(dev));

	s->irq_ready = ready;
}
EXPORT_SYMBOL(trusty_irq_set_ready);

bool trusty_irq_ready(struct device *dev)
{
	struct trusty_state *s = platform_get_drvdata(to_platform_device(dev));

	return s && s->irq_ready && !s->dead;
}
EXPORT_SYMBOL(trusty_irq_ready);

static int trusty_remove_child(struct device *dev, void *data)
{
	platform_device_unregister(to_platform_device(dev));
	return 0;
}

static ssize_t trusty_version_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct trusty_state *s = platform_get_drvdata(to_platform_device(dev));

	return scnprintf(buf, PAGE_SIZE, "%s\n", s->version_str ?: "unknown");
}

static DEVICE_ATTR(trusty_version, 0400, trusty_version_show, NULL);

static ssize_t cpu_can_down_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct trusty_state *s = platform_get_drvdata(to_platform_device(dev));
	unsigned int cpu;
	int len;

	len = sysfs_emit(buf, "check %s\n",
			 !s->veto_registered ? "not registered" :
			 READ_ONCE(trusty_can_down_check) ? "on" : "off");

	for_each_possible_cpu(cpu)
		len += sysfs_emit_at(buf, len, "cpu%u allowed %lu refused %lu\n",
				     cpu,
				     per_cpu(trusty_can_down_allowed, cpu),
				     per_cpu(trusty_can_down_refused, cpu));

	return len;
}

static DEVICE_ATTR_RO(cpu_can_down);

static struct attribute *trusty_attrs[] = {
	&dev_attr_trusty_version.attr,
	&dev_attr_cpu_can_down.attr,
	NULL,
};
ATTRIBUTE_GROUPS(trusty);

const char *trusty_version_str_get(struct device *dev)
{
	struct trusty_state *s = platform_get_drvdata(to_platform_device(dev));

	return s->version_str;
}
EXPORT_SYMBOL(trusty_version_str_get);

static void trusty_init_version(struct trusty_state *s, struct device *dev)
{
	int ret;
	int i;
	int version_str_len;

	ret = trusty_fast_call32(dev, SMC_FC_GET_VERSION_STR, -1, 0, 0);
	if (ret <= 0 || ret > TRUSTY_VERSION_STR_MAX)
		goto err_get_size;

	version_str_len = ret;

	s->version_str = kmalloc(version_str_len + 1, GFP_KERNEL);
	if (!s->version_str) {
		ret = -ENOMEM;
		goto err_get_size;
	}
	for (i = 0; i < version_str_len; i++) {
		ret = trusty_fast_call32(dev, SMC_FC_GET_VERSION_STR, i, 0, 0);
		if (ret < 0)
			goto err_get_char;
		s->version_str[i] = ret;
	}
	s->version_str[i] = '\0';

	dev_info(dev, "stage 1: trusty version: %s\n", s->version_str);
	return;

err_get_char:
	kfree(s->version_str);
	s->version_str = NULL;
err_get_size:
	dev_err(dev, "stage 1: failed to get version: %d\n", ret);
}

u32 trusty_get_api_version(struct device *dev)
{
	struct trusty_state *s = platform_get_drvdata(to_platform_device(dev));

	return s->api_version;
}
EXPORT_SYMBOL(trusty_get_api_version);

static int trusty_init_api_version(struct trusty_state *s, struct device *dev)
{
	u32 api_version;

	api_version = trusty_fast_call32(dev, SMC_FC_API_VERSION,
					 TRUSTY_API_VERSION_CURRENT, 0, 0);
	if (api_version == SM_ERR_UNDEFINED_SMC) {
		if (!s->version_str) {
			dev_err(dev,
				"stage 1: SMC_FC_API_VERSION is undefined and no version string: no trusty\n");
			return -ENODEV;
		}
		api_version = 0;
	}

	if (api_version > TRUSTY_API_VERSION_CURRENT) {
		dev_err(dev, "stage 1: unsupported api version %u > %u\n",
			api_version, TRUSTY_API_VERSION_CURRENT);
		return -EINVAL;
	}

	dev_info(dev, "stage 1: selected api version: %u (requested %u)\n",
		 api_version, TRUSTY_API_VERSION_CURRENT);
	s->api_version = api_version;

	return 0;
}

static bool dequeue_nop(struct trusty_state *s, u32 *args)
{
	unsigned long flags;
	struct trusty_nop *nop = NULL;

	spin_lock_irqsave(&s->nop_lock, flags);
	if (!list_empty(&s->nop_queue)) {
		nop = list_first_entry(&s->nop_queue,
				       struct trusty_nop, node);
		list_del_init(&nop->node);
		args[0] = nop->args[0];
		args[1] = nop->args[1];
		args[2] = nop->args[2];
	} else {
		args[0] = 0;
		args[1] = 0;
		args[2] = 0;
	}
	spin_unlock_irqrestore(&s->nop_lock, flags);
	return nop;
}

static void locked_nop_work_func(struct work_struct *work)
{
	int ret;
	struct trusty_work *tw = container_of(work, struct trusty_work, work);
	struct trusty_state *s = tw->ts;

	dev_dbg(s->dev, "%s\n", __func__);

	ret = trusty_std_call32(s->dev, SMC_SC_LOCKED_NOP, 0, 0, 0);
	if (ret != 0)
		dev_err_ratelimited(s->dev, "%s: SMC_SC_LOCKED_NOP failed %d",
				    __func__, ret);

	dev_dbg(s->dev, "%s: done\n", __func__);
}

static void nop_work_func(struct work_struct *work)
{
	int ret;
	bool next;
	u32 args[3];
	struct trusty_work *tw = container_of(work, struct trusty_work, work);
	struct trusty_state *s = tw->ts;

	dev_dbg(s->dev, "%s:\n", __func__);

	dequeue_nop(s, args);
	do {
		dev_dbg(s->dev, "%s: %x %x %x\n",
			__func__, args[0], args[1], args[2]);

		ret = trusty_std_call32(s->dev, SMC_SC_NOP,
					args[0], args[1], args[2]);

		next = dequeue_nop(s, args);

		if (ret == SM_ERR_NOP_INTERRUPTED) {
			next = true;
		} else if (ret != SM_ERR_NOP_DONE) {
			dev_err_ratelimited(s->dev, "%s: SMC_SC_NOP failed %d",
					    __func__, ret);
			if (s->dead)
				break;
		}
		cond_resched();
	} while (next);

	dev_dbg(s->dev, "%s: done\n", __func__);
}

void trusty_enqueue_nop(struct device *dev, struct trusty_nop *nop)
{
	unsigned long flags;
	struct trusty_work *tw;
	struct trusty_state *s = platform_get_drvdata(to_platform_device(dev));

	preempt_disable();
	tw = this_cpu_ptr(s->nop_works);
	if (nop) {
		WARN_ON(s->api_version < TRUSTY_API_VERSION_SMP_NOP);

		spin_lock_irqsave(&s->nop_lock, flags);
		if (list_empty(&nop->node))
			list_add_tail(&nop->node, &s->nop_queue);
		spin_unlock_irqrestore(&s->nop_lock, flags);
	}
	queue_work(s->nop_wq, &tw->work);
	preempt_enable();
}
EXPORT_SYMBOL(trusty_enqueue_nop);

void trusty_dequeue_nop(struct device *dev, struct trusty_nop *nop)
{
	unsigned long flags;
	struct trusty_state *s = platform_get_drvdata(to_platform_device(dev));

	if (WARN_ON(!nop))
		return;

	spin_lock_irqsave(&s->nop_lock, flags);
	if (!list_empty(&nop->node))
		list_del_init(&nop->node);
	spin_unlock_irqrestore(&s->nop_lock, flags);
}
EXPORT_SYMBOL(trusty_dequeue_nop);

static int trusty_probe(struct platform_device *pdev)
{
	int ret;
	unsigned int cpu;
	work_func_t work_func;
	struct trusty_state *s;
	struct device_node *node = pdev->dev.of_node;

	if (!node) {
		dev_err(&pdev->dev, "of_node required\n");
		return -EINVAL;
	}

	if (trusty_disable || !trusty_stage) {
		dev_warn(&pdev->dev,
			 "disabled on the kernel command line, no SMC issued\n");
		return -ENODEV;
	}

	s = kzalloc(sizeof(*s), GFP_KERNEL);
	if (!s) {
		ret = -ENOMEM;
		goto err_allocate_state;
	}

	s->dev = &pdev->dev;
	spin_lock_init(&s->nop_lock);
	INIT_LIST_HEAD(&s->nop_queue);
	mutex_init(&s->smc_lock);
	ATOMIC_INIT_NOTIFIER_HEAD(&s->notifier);
	init_completion(&s->cpu_idle_completion);
	platform_set_drvdata(pdev, s);

	dev_info(&pdev->dev, "stage 1: probing trusty (trusty.stage=%u)\n",
		 trusty_stage);
	WRITE_ONCE(trusty_ready, true);

	trusty_init_version(s, &pdev->dev);

	ret = trusty_init_api_version(s, &pdev->dev);
	if (ret < 0)
		goto err_api_version;

	s->nop_wq = alloc_workqueue("trusty-nop-wq",
				    WQ_CPU_INTENSIVE | WQ_PERCPU, 0);
	if (!s->nop_wq) {
		ret = -ENODEV;
		dev_err(&pdev->dev, "Failed create trusty-nop-wq\n");
		goto err_create_nop_wq;
	}

	s->nop_works = alloc_percpu(struct trusty_work);
	if (!s->nop_works) {
		ret = -ENOMEM;
		dev_err(&pdev->dev, "Failed to allocate works\n");
		goto err_alloc_works;
	}

	if (s->api_version < TRUSTY_API_VERSION_SMP)
		work_func = locked_nop_work_func;
	else
		work_func = nop_work_func;

	for_each_possible_cpu(cpu) {
		struct trusty_work *tw = per_cpu_ptr(s->nop_works, cpu);

		tw->ts = s;
		INIT_WORK(&tw->work, work_func);
	}

	ret = psci_tos_veto_register(trusty_cpu_can_down);
	if (ret) {
		dev_warn(&pdev->dev,
			 "stage 1: cpu power down is not checked with trusty (%d)\n",
			 ret);
	} else {
		s->veto_registered = true;
		dev_info(&pdev->dev,
			 "stage 1: cpu idle and hotplug now ask trusty before a cpu is powered down\n");
	}

	if (trusty_stage < TRUSTY_STAGE_LOG) {
		dev_info(&pdev->dev,
			 "stage 1 done, trusty.stage=%u: children not created\n",
			 trusty_stage);
		return 0;
	}

	ret = of_platform_populate(pdev->dev.of_node, NULL, NULL, &pdev->dev);
	if (ret < 0) {
		dev_err(&pdev->dev, "Failed to add children: %d\n", ret);
		goto err_add_children;
	}

	dev_info(&pdev->dev, "stage 1 done, children created\n");

	return 0;

err_add_children:
	if (s->veto_registered)
		psci_tos_veto_unregister();
	for_each_possible_cpu(cpu) {
		struct trusty_work *tw = per_cpu_ptr(s->nop_works, cpu);

		flush_work(&tw->work);
	}
	free_percpu(s->nop_works);
err_alloc_works:
	destroy_workqueue(s->nop_wq);
err_create_nop_wq:
err_api_version:
	WRITE_ONCE(trusty_ready, false);
	kfree(s->version_str);
	device_for_each_child(&pdev->dev, NULL, trusty_remove_child);
	mutex_destroy(&s->smc_lock);
	platform_set_drvdata(pdev, NULL);
	kfree(s);
err_allocate_state:
	dev_err(&pdev->dev, "stage 1 failed: %d\n", ret);
	return ret;
}

static void trusty_remove(struct platform_device *pdev)
{
	unsigned int cpu;
	struct trusty_state *s = platform_get_drvdata(pdev);

	if (s->veto_registered)
		psci_tos_veto_unregister();

	device_for_each_child(&pdev->dev, NULL, trusty_remove_child);

	for_each_possible_cpu(cpu) {
		struct trusty_work *tw = per_cpu_ptr(s->nop_works, cpu);

		flush_work(&tw->work);
	}
	free_percpu(s->nop_works);
	destroy_workqueue(s->nop_wq);

	WRITE_ONCE(trusty_ready, false);
	mutex_destroy(&s->smc_lock);
	kfree(s->version_str);
	kfree(s);
}

static const struct of_device_id trusty_of_match[] = {
	{ .compatible = "android,trusty-smc-v1", },
	{},
};

static struct platform_driver trusty_driver = {
	.probe = trusty_probe,
	.remove = trusty_remove,
	.driver	= {
		.name = "trusty",
		.of_match_table = trusty_of_match,
		.dev_groups = trusty_groups,
		.suppress_bind_attrs = true,
	},
};

static int __init trusty_driver_init(void)
{
	return platform_driver_register(&trusty_driver);
}

static void __exit trusty_driver_exit(void)
{
	platform_driver_unregister(&trusty_driver);
}

subsys_initcall(trusty_driver_init);
module_exit(trusty_driver_exit);

MODULE_LICENSE("GPL v2");
MODULE_DESCRIPTION("Trusty core driver");
