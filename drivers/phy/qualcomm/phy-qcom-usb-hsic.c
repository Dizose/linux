// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2016 Linaro Ltd
 */
#include <linux/module.h>
#include <linux/ulpi/driver.h>
#include <linux/ulpi/regs.h>
#include <linux/phy/phy.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pinctrl/pinctrl-state.h>
#include <linux/delay.h>
#include <linux/clk.h>
#include <linux/mfd/syscon.h>
#include <linux/regmap.h>

#define ULPI_HSIC_CFG		0x30
#define ULPI_HSIC_IO_CAL	0x33

/*
 * On APQ8064 the HSIC strobe and data lines are ordinary TLMM GPIOs, and
 * their pads have to be put in 1.2 V (LV) mode by hand. Offsets are from
 * the start of the "qcom,pad-ctl" syscon, TLMM + 0x20c0.
 */
#define HSIC_STROBE_PAD_CTL	0x0
#define HSIC_DATA_PAD_CTL	0x4
#define HSIC_CAL_PAD_CTL	0x8
#define HSIC_CAL_PAD_LV_MODE	0x04
/* LV_MODE = 1, DCC = 2, as the downstream kernel programs them */
#define HSIC_GPIO_PAD_VAL	0x0a0aaa10

struct qcom_usb_hsic_phy {
	struct ulpi *ulpi;
	struct phy *phy;
	struct pinctrl *pctl;
	struct clk *phy_clk;
	struct clk *cal_clk;
	struct clk *cal_sleep_clk;
	struct regmap *pad_ctl;
};

static int qcom_usb_hsic_phy_power_on(struct phy *phy)
{
	struct qcom_usb_hsic_phy *uphy = phy_get_drvdata(phy);
	struct ulpi *ulpi = uphy->ulpi;
	struct pinctrl_state *pins_default;
	const char *step = "pad setup";
	int ret;

	ret = clk_prepare_enable(uphy->phy_clk);
	if (ret)
		return ret;

	ret = clk_prepare_enable(uphy->cal_clk);
	if (ret)
		goto err_cal;

	ret = clk_prepare_enable(uphy->cal_sleep_clk);
	if (ret)
		goto err_sleep;

	if (uphy->pad_ctl) {
		ret = regmap_write(uphy->pad_ctl, HSIC_CAL_PAD_CTL,
				   HSIC_CAL_PAD_LV_MODE);
		if (ret)
			goto err_ulpi;
	}

	/* Set periodic calibration interval to ~2.048sec in HSIC_IO_CAL_REG */
	step = "calibration interval";
	ret = ulpi_write(ulpi, ULPI_HSIC_IO_CAL, 0xff);
	if (ret)
		goto err_ulpi;

	/* Enable periodic IO calibration in HSIC_CFG register */
	step = "periodic calibration";
	ret = ulpi_write(ulpi, ULPI_HSIC_CFG, 0xa8);
	if (ret)
		goto err_ulpi;

	/* Configure pins for HSIC functionality */
	step = "pin selection";
	pins_default = pinctrl_lookup_state(uphy->pctl, "hsic-active");
	if (IS_ERR(pins_default))
		pins_default = pinctrl_lookup_state(uphy->pctl, PINCTRL_STATE_DEFAULT);
	if (IS_ERR(pins_default)) {
		ret = PTR_ERR(pins_default);
		goto err_ulpi;
	}

	ret = pinctrl_select_state(uphy->pctl, pins_default);
	if (ret)
		goto err_ulpi;

	if (uphy->pad_ctl) {
		ret = regmap_write(uphy->pad_ctl, HSIC_STROBE_PAD_CTL,
				   HSIC_GPIO_PAD_VAL);
		if (!ret)
			ret = regmap_write(uphy->pad_ctl, HSIC_DATA_PAD_CTL,
					   HSIC_GPIO_PAD_VAL);
		if (ret)
			goto err_ulpi;
	}

	/* On APQ8064 the viewport can stop responding once a ready
	 * modem sees HSIC enable. Finish PHY setup before connecting.
	 */
	if (uphy->pad_ctl) {
		unsigned int strobe, data, cal;
		int cfg, interval;

		step = "pad readback";
		ret = regmap_read(uphy->pad_ctl, HSIC_STROBE_PAD_CTL, &strobe);
		if (!ret)
			ret = regmap_read(uphy->pad_ctl, HSIC_DATA_PAD_CTL, &data);
		if (!ret)
			ret = regmap_read(uphy->pad_ctl, HSIC_CAL_PAD_CTL, &cal);
		if (ret)
			goto err_ulpi;
		cfg = ulpi_read(ulpi, ULPI_HSIC_CFG);
		interval = ulpi_read(ulpi, ULPI_HSIC_IO_CAL);
		dev_info(&ulpi->dev,
			 "HSIC pads strobe=%08x data=%08x cal=%x cfg=%d interval=%d\n",
			 strobe, data, cal, cfg, interval);
		step = "disable auto-resume before connect";
		ret = ulpi_write(ulpi, ULPI_CLR(ULPI_IFC_CTRL),
				 ULPI_IFC_CTRL_AUTORESUME);
		if (ret)
			goto err_ulpi;
	}

	/* Enable HSIC mode in HSIC_CFG register */
	step = "enable HSIC";
	ret = ulpi_write(ulpi, ULPI_SET(ULPI_HSIC_CFG), 0x01);
	if (ret)
		goto err_ulpi;

	if (uphy->pad_ctl)
		return 0;

	/* Disable auto-resume */
	step = "disable auto-resume";
	ret = ulpi_write(ulpi, ULPI_CLR(ULPI_IFC_CTRL),
			 ULPI_IFC_CTRL_AUTORESUME);
	if (ret)
		goto err_ulpi;

	return ret;
err_ulpi:
	dev_err(&ulpi->dev, "HSIC %s failed: %d\n", step, ret);
	clk_disable_unprepare(uphy->cal_sleep_clk);
err_sleep:
	clk_disable_unprepare(uphy->cal_clk);
err_cal:
	clk_disable_unprepare(uphy->phy_clk);
	return ret;
}

static int qcom_usb_hsic_phy_power_off(struct phy *phy)
{
	struct qcom_usb_hsic_phy *uphy = phy_get_drvdata(phy);

	clk_disable_unprepare(uphy->cal_sleep_clk);
	clk_disable_unprepare(uphy->cal_clk);
	clk_disable_unprepare(uphy->phy_clk);

	return 0;
}

static const struct phy_ops qcom_usb_hsic_phy_ops = {
	.power_on = qcom_usb_hsic_phy_power_on,
	.power_off = qcom_usb_hsic_phy_power_off,
	.owner = THIS_MODULE,
};

static int qcom_usb_hsic_phy_probe(struct ulpi *ulpi)
{
	struct qcom_usb_hsic_phy *uphy;
	struct phy_provider *p;
	struct clk *clk;

	uphy = devm_kzalloc(&ulpi->dev, sizeof(*uphy), GFP_KERNEL);
	if (!uphy)
		return -ENOMEM;
	ulpi_set_drvdata(ulpi, uphy);

	uphy->ulpi = ulpi;
	uphy->pctl = devm_pinctrl_get(&ulpi->dev);
	if (IS_ERR(uphy->pctl))
		return PTR_ERR(uphy->pctl);

	uphy->phy_clk = clk = devm_clk_get(&ulpi->dev, "phy");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	uphy->cal_clk = clk = devm_clk_get(&ulpi->dev, "cal");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	uphy->cal_sleep_clk = clk = devm_clk_get(&ulpi->dev, "cal_sleep");
	if (IS_ERR(clk))
		return PTR_ERR(clk);

	uphy->pad_ctl = syscon_regmap_lookup_by_phandle_optional(
						ulpi->dev.of_node, "qcom,pad-ctl");
	if (IS_ERR(uphy->pad_ctl))
		return PTR_ERR(uphy->pad_ctl);

	uphy->phy = devm_phy_create(&ulpi->dev, ulpi->dev.of_node,
				    &qcom_usb_hsic_phy_ops);
	if (IS_ERR(uphy->phy))
		return PTR_ERR(uphy->phy);
	phy_set_drvdata(uphy->phy, uphy);

	p = devm_of_phy_provider_register(&ulpi->dev, of_phy_simple_xlate);
	return PTR_ERR_OR_ZERO(p);
}

static const struct of_device_id qcom_usb_hsic_phy_match[] = {
	{ .compatible = "qcom,usb-hsic-phy", },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_usb_hsic_phy_match);

static struct ulpi_driver qcom_usb_hsic_phy_driver = {
	.probe = qcom_usb_hsic_phy_probe,
	.driver = {
		.name = "qcom_usb_hsic_phy",
		.of_match_table = qcom_usb_hsic_phy_match,
	},
};
module_ulpi_driver(qcom_usb_hsic_phy_driver);

MODULE_DESCRIPTION("Qualcomm USB HSIC phy");
MODULE_LICENSE("GPL v2");
