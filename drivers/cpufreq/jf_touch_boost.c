// SPDX-License-Identifier: GPL-2.0-only
// Short touch-down boost for the two first Krait policies on Galaxy S4.
// This passive input handler never wakes the panel or offlines a CPU.
#include <linux/cpufreq.h>
#include <linux/input.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_qos.h>
#include <linux/slab.h>
#include <linux/suspend.h>
#include <linux/workqueue.h>

#define FLOOR_KHZ 810000
#define DURATION_MS 80
#define INTERVAL_MS 240

static struct {
	struct cpufreq_policy *policy;
	struct freq_qos_request req;
} floors[2];

static DEFINE_SPINLOCK(gate);
static bool blocked, busy;
static unsigned long next_allowed, expires;
static unsigned int touches, pulses, releases, attached;
static bool test_once;

/* Read-only diagnostics. No coordinates or event stream are retained. */
module_param(touches, uint, 0444);
module_param(pulses, uint, 0444);
module_param(releases, uint, 0444);
module_param(attached, uint, 0444);
module_param(test_once, bool, 0);
MODULE_PARM_DESC(test_once, "Exercise one bounded QoS pulse at module load");

static void clear_floors(void)
{
	unsigned long flags;
	int cpu;
	bool active = false;

	for (cpu = 0; cpu < ARRAY_SIZE(floors); ++cpu) {
		if (!floors[cpu].policy)
			continue;
		freq_qos_remove_request(&floors[cpu].req);
		cpufreq_cpu_put(floors[cpu].policy);
		floors[cpu].policy = NULL;
		active = true;
	}
	if (active)
		WRITE_ONCE(releases, releases + 1);
	spin_lock_irqsave(&gate, flags);
	busy = false;
	spin_unlock_irqrestore(&gate, flags);
}

static void release_fn(struct work_struct *work)
{
	clear_floors();
}
static DECLARE_DELAYED_WORK(release_work, release_fn);

static void boost_fn(struct work_struct *work)
{
	unsigned long now;
	int cpu;
	bool active = false;

	if (time_after_eq(jiffies, expires))
		goto clear;
	for (cpu = 0; cpu < ARRAY_SIZE(floors); ++cpu) {
		struct cpufreq_policy *p = cpufreq_cpu_get(cpu);
		int ret;

		if (!p)
			continue;
		/* Separate request: do not rewrite userspace limits or thermal caps. */
		ret = freq_qos_add_request(&p->constraints, &floors[cpu].req,
					   FREQ_QOS_MIN, FLOOR_KHZ);
		if (ret < 0) {
			cpufreq_cpu_put(p);
			continue;
		}
		floors[cpu].policy = p;
		active = true;
	}
	if (active)
		WRITE_ONCE(pulses, pulses + 1);
	now = jiffies;
	if (active && time_before(now, expires) &&
	    queue_delayed_work(system_highpri_wq, &release_work, expires - now))
		return;
clear:
	clear_floors();
}
static DECLARE_WORK(boost_work, boost_fn);

static void request_pulse(bool physical)
{
	unsigned long flags, now;

	spin_lock_irqsave(&gate, flags);
	now = jiffies;
	if (physical)
		WRITE_ONCE(touches, touches + 1);
	if (!blocked && !busy && time_after_eq(now, next_allowed)) {
		busy = true;
		expires = now + msecs_to_jiffies(DURATION_MS);
		next_allowed = now + msecs_to_jiffies(INTERVAL_MS);
		if (!queue_work(system_highpri_wq, &boost_work))
			busy = false;
	}
	spin_unlock_irqrestore(&gate, flags);
}

static void jf_event(struct input_handle *h, unsigned int type,
		     unsigned int code, int value)
{
	if (type == EV_ABS && code == ABS_MT_TRACKING_ID && value >= 0)
		request_pulse(true);
}

static bool jf_match(struct input_handler *handler, struct input_dev *dev)
{
	return test_bit(INPUT_PROP_DIRECT, dev->propbit) &&
	       test_bit(ABS_MT_TRACKING_ID, dev->absbit);
}

static int jf_connect(struct input_handler *handler, struct input_dev *dev,
		      const struct input_device_id *id)
{
	struct input_handle *h = kzalloc(sizeof(*h), GFP_KERNEL);
	int ret;

	if (!h)
		return -ENOMEM;
	h->name = "jf_touch_boost";
	h->dev = dev;
	h->handler = handler;
	ret = input_register_handle(h);
	if (ret)
		goto free;
	ret = input_open_device(h);
	if (ret) {
		input_unregister_handle(h);
		goto free;
	}
	WRITE_ONCE(attached, attached + 1);
	return 0;
free:
	kfree(h);
	return ret;
}

static void jf_disconnect(struct input_handle *h)
{
	input_close_device(h);
	input_unregister_handle(h);
	WRITE_ONCE(attached, attached - 1);
	kfree(h);
}

static const struct input_device_id jf_ids[] = {
	{ .flags = INPUT_DEVICE_ID_MATCH_BUS, .bustype = BUS_RMI },
	{ }
};
static struct input_handler jf_handler = {
	.name = "jf_touch_boost",
	.id_table = jf_ids,
	.match = jf_match,
	.passive_observer = true,
	.event = jf_event,
	.connect = jf_connect,
	.disconnect = jf_disconnect,
};

static void quiesce(void)
{
	unsigned long flags;

	spin_lock_irqsave(&gate, flags);
	blocked = true;
	spin_unlock_irqrestore(&gate, flags);
	cancel_work_sync(&boost_work);
	cancel_delayed_work_sync(&release_work);
	clear_floors();
}

static int jf_pm(struct notifier_block *nb, unsigned long action, void *unused)
{
	unsigned long flags;

	switch (action) {
	case PM_SUSPEND_PREPARE:
	case PM_HIBERNATION_PREPARE:
	case PM_RESTORE_PREPARE:
		quiesce();
		break;
	case PM_POST_SUSPEND:
	case PM_POST_HIBERNATION:
	case PM_POST_RESTORE:
		spin_lock_irqsave(&gate, flags);
		next_allowed = jiffies;
		blocked = false;
		spin_unlock_irqrestore(&gate, flags);
		break;
	}
	return NOTIFY_OK;
}

static struct notifier_block jf_pm_notifier = { .notifier_call = jf_pm };

static int __init jf_boost_init(void)
{
	int ret;

	if (!of_machine_is_compatible("samsung,jfvelte") &&
	    !of_machine_is_compatible("samsung,jflte"))
		return -ENODEV;
	next_allowed = jiffies;
	ret = register_pm_notifier(&jf_pm_notifier);
	if (ret)
		return ret;
	ret = input_register_handler(&jf_handler);
	if (ret) {
		unregister_pm_notifier(&jf_pm_notifier);
		quiesce();
		return ret;
	}
	if (test_once)
		request_pulse(false);
	return 0;
}

static void __exit jf_boost_exit(void)
{
	input_unregister_handler(&jf_handler);
	unregister_pm_notifier(&jf_pm_notifier);
	quiesce();
}

module_init(jf_boost_init);
module_exit(jf_boost_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Galaxy S4 RMI touch CPU frequency boost");
