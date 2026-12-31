// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sunplus SP7021 thermal sensor driver
 *
 * Copyright (C) Sunplus Technology Co., Ltd.
 * Copyright (C) 2026 Andrew Gaylard <ag@ffroot.co.za>
 *
 * Based on the Sunplus driver by Li-hao Kuo.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/platform_device.h>
#include <linux/thermal.h>

#include "thermal_hwmon.h"

#define SP7021_CTL0			0x00
/* Bits 31:16 of CTL0 are a write mask for bits 15:0 */
#define SP7021_CTL0_WRITE_MASK_PD	BIT(31)
#define SP7021_CTL0_PD_TSENS		BIT(15)
#define SP7021_STS0			0x30
#define SP7021_TCODE_MASK		GENMASK(10, 0)

/* The calibration value is the TCODE at 35 degrees C */
#define SP7021_OTP_DEFAULT		1518
#define SP7021_TEMP_BASE		3500	/* in 1/100 degrees C */
#define SP7021_TEMP_RATE		608

struct sp7021_thermal {
	struct device *dev;
	void __iomem *regs;
	int otp_temp0;
};

static int sp7021_thermal_read_temp(struct sp7021_thermal *sensor)
{
	int tcode = FIELD_GET(SP7021_TCODE_MASK,
			      readl(sensor->regs + SP7021_STS0));

	return ((sensor->otp_temp0 - tcode) * 10000 / SP7021_TEMP_RATE +
		SP7021_TEMP_BASE) * 10;
}

static int sp7021_thermal_get_temp(struct thermal_zone_device *tz, int *temp)
{
	*temp = sp7021_thermal_read_temp(thermal_zone_device_priv(tz));

	return 0;
}

static const struct thermal_zone_device_ops sp7021_thermal_ops = {
	.get_temp = sp7021_thermal_get_temp,
};

static int sp7021_thermal_read_calibration(struct sp7021_thermal *sensor)
{
	u32 value;
	int ret;

	ret = nvmem_cell_read_variable_le_u32(sensor->dev, "calibration", &value);
	if (ret == -EPROBE_DEFER)
		return ret;

	sensor->otp_temp0 = ret ? 0 : FIELD_GET(SP7021_TCODE_MASK, value);
	if (!sensor->otp_temp0) {
		dev_warn(sensor->dev, "no valid calibration, using default %d\n",
			 SP7021_OTP_DEFAULT);
		sensor->otp_temp0 = SP7021_OTP_DEFAULT;
	}

	return 0;
}

static void sp7021_thermal_power_off(void *data)
{
	struct sp7021_thermal *sensor = data;

	writel(SP7021_CTL0_WRITE_MASK_PD | SP7021_CTL0_PD_TSENS,
	       sensor->regs + SP7021_CTL0);
}

static int sp7021_thermal_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct thermal_zone_device *tz;
	struct sp7021_thermal *sensor;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;

	sensor->dev = dev;
	sensor->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(sensor->regs))
		return dev_err_probe(dev, PTR_ERR(sensor->regs),
				     "failed to map registers\n");

	ret = sp7021_thermal_read_calibration(sensor);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read calibration\n");

	writel(SP7021_CTL0_WRITE_MASK_PD, sensor->regs + SP7021_CTL0);
	/* Readings are not valid until the sensor has settled */
	fsleep(1000);
	ret = devm_add_action_or_reset(dev, sp7021_thermal_power_off, sensor);
	if (ret)
		return ret;

	tz = devm_thermal_of_zone_register(dev, 0, sensor,
					   &sp7021_thermal_ops);
	if (IS_ERR(tz))
		return dev_err_probe(dev, PTR_ERR(tz),
				     "failed to register thermal zone\n");

	devm_thermal_add_hwmon_sysfs(dev, tz);

	return 0;
}

static const struct of_device_id sp7021_thermal_of_match[] = {
	{ .compatible = "sunplus,sp7021-thermal" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sp7021_thermal_of_match);

static struct platform_driver sp7021_thermal_driver = {
	.probe = sp7021_thermal_probe,
	.driver = {
		.name = "sp7021-thermal",
		.of_match_table = sp7021_thermal_of_match,
	},
};
module_platform_driver(sp7021_thermal_driver);

MODULE_AUTHOR("Li-hao Kuo <lhjeff911@gmail.com>");
MODULE_AUTHOR("Andrew Gaylard <ag@ffroot.co.za>");
MODULE_DESCRIPTION("Sunplus SP7021 thermal sensor driver");
MODULE_LICENSE("GPL");
