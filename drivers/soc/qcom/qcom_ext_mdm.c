// SPDX-License-Identifier: GPL-2.0-only
/*
 * Power and status control for an external Qualcomm MDM9x15 modem wired to
 * an APQ8064 over HSIC ("Fusion 3"), as on the Samsung Galaxy S4 GT-I9505.
 *
 * The modem has no firmware of its own in flash. After power-on its
 * primary boot loader enumerates on the HSIC bus as 05c6:9008 and waits for
 * userspace to send its images over the Sahara protocol. Once the modem
 * runs, it raises MDM2AP_STATUS and re-enumerates with its QMI/DIAG
 * composition; HSIC has no disconnect detection, so the host controller is
 * restarted at that point, as the downstream driver did.
 *
 * Written from the behaviour of arch/arm/mach-msm/mdm2.c and mdm_common.c
 * in the downstream 3.4 kernel. Ramdumps and the vddmin handshake are not
 * implemented.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

#define MDM_RESET_PULSE_MS		10
#define MDM_PBLRDY_POLLS		20
#define MDM_PBLRDY_POLL_US		5000
#define MDM_SHUTDOWN_POLLS		20
#define MDM_SHUTDOWN_POLL_MS		100
#define MDM_HARD_RESET_HOLD_MS		4000	/* PMIC debounce, downstream */
#define MDM_CONNECT_SETTLE_MS		200

enum mdm_state {
	MDM_OFF,
	MDM_BOOTING,	/* PBL up, waiting for images from userspace */
	MDM_RUNNING,
	MDM_CRASHED,
};

static const char * const mdm_state_names[] = {
	[MDM_OFF]	= "off",
	[MDM_BOOTING]	= "booting",
	[MDM_RUNNING]	= "running",
	[MDM_CRASHED]	= "crashed",
};

struct ext_mdm {
	struct device *dev;

	struct gpio_desc *ap2mdm_status;
	struct gpio_desc *ap2mdm_errfatal;
	struct gpio_desc *ap2mdm_wakeup;
	struct gpio_desc *reset;
	struct gpio_desc *mdm2ap_status;
	struct gpio_desc *mdm2ap_errfatal;
	struct gpio_desc *mdm2ap_pblrdy;

	int status_irq;
	int errfatal_irq;

	/* The HSIC host the modem sits on. */
	struct device *usb_host;
	bool keep_host;

	struct mutex lock;
	enum mdm_state state;
	struct work_struct status_work;
	struct work_struct crash_work;
};

static void ext_mdm_set_state(struct ext_mdm *mdm, enum mdm_state state)
{
	if (mdm->state == state)
		return;

	dev_info(mdm->dev, "%s -> %s\n", mdm_state_names[mdm->state],
		 mdm_state_names[state]);
	mdm->state = state;
	sysfs_notify(&mdm->dev->kobj, NULL, "state");
}

/*
 * Restart the HSIC host so that it sees the modem again. Without a
 * disconnect event this is the only way to make it enumerate anew.
 */
static void ext_mdm_reconnect(struct ext_mdm *mdm)
{
	int ret;

	if (!mdm->usb_host || mdm->keep_host)
		return;

	ret = device_reprobe(mdm->usb_host);
	if (ret)
		dev_warn(mdm->dev, "failed to restart the HSIC host: %d\n", ret);

	msleep(MDM_CONNECT_SETTLE_MS);
}

static void ext_mdm_toggle_reset(struct ext_mdm *mdm)
{
	gpiod_set_value_cansleep(mdm->reset, 1);
	msleep(MDM_RESET_PULSE_MS);
	gpiod_set_value_cansleep(mdm->reset, 0);
}

/* Called with mdm->lock held. */
static void ext_mdm_power_on(struct ext_mdm *mdm)
{
	int i;

	gpiod_set_value_cansleep(mdm->ap2mdm_wakeup, 0);
	gpiod_set_value_cansleep(mdm->ap2mdm_errfatal, 0);

	/*
	 * The modem may still be on, after a crash or a warm reboot, so
	 * toggle the reset line rather than just releasing it.
	 */
	ext_mdm_toggle_reset(mdm);
	gpiod_set_value_cansleep(mdm->ap2mdm_status, 1);

	if (mdm->mdm2ap_pblrdy) {
		for (i = 0; i < MDM_PBLRDY_POLLS; i++) {
			if (gpiod_get_value_cansleep(mdm->mdm2ap_pblrdy) > 0)
				break;
			usleep_range(MDM_PBLRDY_POLL_US, MDM_PBLRDY_POLL_US + 500);
		}
		if (i == MDM_PBLRDY_POLLS)
			dev_warn(mdm->dev, "PBL did not signal ready\n");
	}

	ext_mdm_set_state(mdm, MDM_BOOTING);
	ext_mdm_reconnect(mdm);
}

/* Called with mdm->lock held. */
static void ext_mdm_power_off(struct ext_mdm *mdm)
{
	int i;

	/* Tell the modem we are going down and let it finish. */
	gpiod_set_value_cansleep(mdm->ap2mdm_status, 0);

	for (i = 0; i < MDM_SHUTDOWN_POLLS; i++) {
		if (gpiod_get_value_cansleep(mdm->mdm2ap_status) == 0)
			break;
		msleep(MDM_SHUTDOWN_POLL_MS);
	}

	gpiod_set_value_cansleep(mdm->reset, 1);
	if (i == MDM_SHUTDOWN_POLLS) {
		dev_warn(mdm->dev, "status never went low, hard reset\n");
		msleep(MDM_HARD_RESET_HOLD_MS);
	}

	gpiod_set_value_cansleep(mdm->ap2mdm_wakeup, 0);
	ext_mdm_set_state(mdm, MDM_OFF);
}

static void ext_mdm_status_work(struct work_struct *work)
{
	struct ext_mdm *mdm = container_of(work, struct ext_mdm, status_work);
	int up = gpiod_get_value_cansleep(mdm->mdm2ap_status);

	mutex_lock(&mdm->lock);
	if (up > 0 && mdm->state == MDM_BOOTING) {
		/* The modem OS runs and re-enumerates: pick it up. */
		ext_mdm_reconnect(mdm);
		gpiod_set_value_cansleep(mdm->ap2mdm_wakeup, 1);
		ext_mdm_set_state(mdm, MDM_RUNNING);
	} else if (up == 0 && mdm->state == MDM_RUNNING) {
		dev_err(mdm->dev, "modem reset on its own\n");
		ext_mdm_set_state(mdm, MDM_CRASHED);
	}
	mutex_unlock(&mdm->lock);
}

static void ext_mdm_crash_work(struct work_struct *work)
{
	struct ext_mdm *mdm = container_of(work, struct ext_mdm, crash_work);

	mutex_lock(&mdm->lock);
	if (mdm->state == MDM_RUNNING) {
		dev_err(mdm->dev, "modem reported a fatal error\n");
		ext_mdm_set_state(mdm, MDM_CRASHED);
	}
	mutex_unlock(&mdm->lock);
}

static irqreturn_t ext_mdm_status_irq(int irq, void *data)
{
	struct ext_mdm *mdm = data;

	schedule_work(&mdm->status_work);
	return IRQ_HANDLED;
}

static irqreturn_t ext_mdm_errfatal_irq(int irq, void *data)
{
	struct ext_mdm *mdm = data;

	schedule_work(&mdm->crash_work);
	return IRQ_HANDLED;
}

static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct ext_mdm *mdm = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n", mdm_state_names[mdm->state]);
}

/*
 * "on" (re)starts the modem into its boot loader, "off" shuts it down.
 * Userspace restarts a crashed modem by writing "on".
 */
static ssize_t state_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t len)
{
	struct ext_mdm *mdm = dev_get_drvdata(dev);

	mutex_lock(&mdm->lock);
	if (sysfs_streq(buf, "on")) {
		if (mdm->state != MDM_OFF)
			ext_mdm_power_off(mdm);
		ext_mdm_power_on(mdm);
	} else if (sysfs_streq(buf, "off")) {
		if (mdm->state != MDM_OFF)
			ext_mdm_power_off(mdm);
	} else {
		len = -EINVAL;
	}
	mutex_unlock(&mdm->lock);

	return len;
}
static DEVICE_ATTR_RW(state);

static struct attribute *ext_mdm_attrs[] = {
	&dev_attr_state.attr,
	NULL
};
ATTRIBUTE_GROUPS(ext_mdm);

static void ext_mdm_put_usb_host(void *data)
{
	put_device(data);
}

static int ext_mdm_get_usb_host(struct ext_mdm *mdm)
{
	struct device_node *np;
	struct platform_device *pdev;

	np = of_parse_phandle(mdm->dev->of_node, "qcom,usb-host", 0);
	if (!np)
		return 0;

	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return -EPROBE_DEFER;

	mdm->usb_host = &pdev->dev;
	return devm_add_action_or_reset(mdm->dev, ext_mdm_put_usb_host,
					mdm->usb_host);
}

static int ext_mdm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct ext_mdm *mdm;
	int ret;

	mdm = devm_kzalloc(dev, sizeof(*mdm), GFP_KERNEL);
	if (!mdm)
		return -ENOMEM;

	mdm->dev = dev;
	mdm->keep_host = of_machine_is_compatible("samsung,jfvelte");
	mdm->state = MDM_OFF;
	platform_set_drvdata(pdev, mdm);
	INIT_WORK(&mdm->status_work, ext_mdm_status_work);
	INIT_WORK(&mdm->crash_work, ext_mdm_crash_work);

	ret = devm_mutex_init(dev, &mdm->lock);
	if (ret)
		return ret;

	mdm->ap2mdm_status = devm_gpiod_get(dev, "ap2mdm-status", GPIOD_OUT_LOW);
	if (IS_ERR(mdm->ap2mdm_status))
		return dev_err_probe(dev, PTR_ERR(mdm->ap2mdm_status),
				     "ap2mdm-status\n");

	mdm->ap2mdm_errfatal = devm_gpiod_get(dev, "ap2mdm-errfatal",
					      GPIOD_OUT_LOW);
	if (IS_ERR(mdm->ap2mdm_errfatal))
		return dev_err_probe(dev, PTR_ERR(mdm->ap2mdm_errfatal),
				     "ap2mdm-errfatal\n");

	mdm->ap2mdm_wakeup = devm_gpiod_get(dev, "ap2mdm-wakeup", GPIOD_OUT_LOW);
	if (IS_ERR(mdm->ap2mdm_wakeup))
		return dev_err_probe(dev, PTR_ERR(mdm->ap2mdm_wakeup),
				     "ap2mdm-wakeup\n");

	/* Hold reset on jfvelte until the power-on sequence. */
	mdm->reset = devm_gpiod_get(dev, "reset", mdm->keep_host ?
				    GPIOD_OUT_HIGH : GPIOD_OUT_LOW);
	if (IS_ERR(mdm->reset))
		return dev_err_probe(dev, PTR_ERR(mdm->reset), "reset\n");

	mdm->mdm2ap_status = devm_gpiod_get(dev, "mdm2ap-status", GPIOD_IN);
	if (IS_ERR(mdm->mdm2ap_status))
		return dev_err_probe(dev, PTR_ERR(mdm->mdm2ap_status),
				     "mdm2ap-status\n");

	mdm->mdm2ap_errfatal = devm_gpiod_get(dev, "mdm2ap-errfatal", GPIOD_IN);
	if (IS_ERR(mdm->mdm2ap_errfatal))
		return dev_err_probe(dev, PTR_ERR(mdm->mdm2ap_errfatal),
				     "mdm2ap-errfatal\n");

	mdm->mdm2ap_pblrdy = devm_gpiod_get_optional(dev, "mdm2ap-pblrdy",
						     GPIOD_IN);
	if (IS_ERR(mdm->mdm2ap_pblrdy))
		return dev_err_probe(dev, PTR_ERR(mdm->mdm2ap_pblrdy),
				     "mdm2ap-pblrdy\n");

	ret = ext_mdm_get_usb_host(mdm);
	if (ret)
		return dev_err_probe(dev, ret, "failed to find the HSIC host\n");

	mdm->status_irq = gpiod_to_irq(mdm->mdm2ap_status);
	if (mdm->status_irq < 0)
		return mdm->status_irq;

	mdm->errfatal_irq = gpiod_to_irq(mdm->mdm2ap_errfatal);
	if (mdm->errfatal_irq < 0)
		return mdm->errfatal_irq;

	ret = devm_request_irq(dev, mdm->status_irq, ext_mdm_status_irq,
			       IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING,
			       "mdm-status", mdm);
	if (ret)
		return ret;

	ret = devm_request_irq(dev, mdm->errfatal_irq, ext_mdm_errfatal_irq,
			       IRQF_TRIGGER_RISING, "mdm-errfatal", mdm);
	if (ret)
		return ret;

	mutex_lock(&mdm->lock);
	ext_mdm_power_on(mdm);
	mutex_unlock(&mdm->lock);

	return 0;
}

static void ext_mdm_remove(struct platform_device *pdev)
{
	struct ext_mdm *mdm = platform_get_drvdata(pdev);

	disable_irq(mdm->status_irq);
	disable_irq(mdm->errfatal_irq);
	cancel_work_sync(&mdm->status_work);
	cancel_work_sync(&mdm->crash_work);

	mutex_lock(&mdm->lock);
	if (mdm->state != MDM_OFF)
		ext_mdm_power_off(mdm);
	mutex_unlock(&mdm->lock);
}

static void ext_mdm_shutdown(struct platform_device *pdev)
{
	ext_mdm_remove(pdev);
}

static const struct of_device_id ext_mdm_of_match[] = {
	{ .compatible = "qcom,mdm9215-ext-modem" },
	{ }
};
MODULE_DEVICE_TABLE(of, ext_mdm_of_match);

static struct platform_driver ext_mdm_driver = {
	.probe = ext_mdm_probe,
	.remove = ext_mdm_remove,
	.shutdown = ext_mdm_shutdown,
	.driver = {
		.name = "qcom-ext-mdm",
		.of_match_table = ext_mdm_of_match,
		.dev_groups = ext_mdm_groups,
	},
};
module_platform_driver(ext_mdm_driver);

MODULE_DESCRIPTION("Qualcomm external MDM9x15 modem power control");
MODULE_LICENSE("GPL");
