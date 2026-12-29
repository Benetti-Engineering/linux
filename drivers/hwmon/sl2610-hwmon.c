// SPDX-License-Identifier: GPL-2.0
/*
 * Synaptics SL2610 SoC temperature sensor driver
 *
 * Copyright (C) 2020 Synaptics Incorporated
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 *
 * Author: Jisheng Zhang <jszhang@kernel.org>
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/hwmon.h>
#include <linux/hwspinlock.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/reset.h>

#define PVT_CTRL		0x0
#define  PVT_CTRL_ENA		BIT(0)
#define  PVT_CTRL_CLK_EN	BIT(1)
#define PVT_STATUS		0x8
#define  PVT_STATUS_DATA_RDY	BIT(0)
#define  PVT_STATUS_INT_EN	BIT(1)
#define PVT_DATA		0xc

#define PVT_HWLOCK_TIMEOUT_MS	500
#define PVT_POLL_US		320
#define PVT_TIMEOUT_US		200000

struct sl2610_hwmon {
	void __iomem *base;
	struct hwspinlock *hwlock;
};

static void sl2610_hwmon_rmw(struct sl2610_hwmon *hwmon, u32 reg, u32 clear, u32 set)
{
	u32 val = readl(hwmon->base + reg);

	writel((val & ~clear) | set, hwmon->base + reg);
}

/* Fourth degree polynomial, in millidegree Celsius */
static long sl2610_hwmon_to_temp(long code)
{
	long t;

	t = 80705 - 18439 * code / 1000;
	t = 185010 - t * code / 1000;
	t = 328430 - t * code / 1000;

	return t * code / 1000 - 48690;
}

/* Called with the lock of the hwmon core held */
static int sl2610_hwmon_read_temp(struct sl2610_hwmon *hwmon, long *temp)
{
	u32 val;
	int ret;

	/* The MCU uses the sensor too */
	ret = hwspin_lock_timeout_raw(hwmon->hwlock, PVT_HWLOCK_TIMEOUT_MS);
	if (ret)
		return ret;

	/* The clock can only be enabled after the sensor */
	sl2610_hwmon_rmw(hwmon, PVT_CTRL, 0, PVT_CTRL_ENA);
	sl2610_hwmon_rmw(hwmon, PVT_CTRL, 0, PVT_CTRL_CLK_EN);

	ret = readl_poll_timeout(hwmon->base + PVT_STATUS, val,
				 val & PVT_STATUS_DATA_RDY,
				 PVT_POLL_US, PVT_TIMEOUT_US);
	if (!ret) {
		*temp = sl2610_hwmon_to_temp(readl(hwmon->base + PVT_DATA));
		sl2610_hwmon_rmw(hwmon, PVT_STATUS, PVT_STATUS_DATA_RDY, 0);
	}

	sl2610_hwmon_rmw(hwmon, PVT_CTRL, PVT_CTRL_ENA, 0);
	sl2610_hwmon_rmw(hwmon, PVT_CTRL, PVT_CTRL_CLK_EN, 0);

	hwspin_unlock_raw(hwmon->hwlock);

	return ret;
}

static int sl2610_hwmon_read(struct device *dev, enum hwmon_sensor_types type,
			     u32 attr, int channel, long *val)
{
	struct sl2610_hwmon *hwmon = dev_get_drvdata(dev);

	if (type != hwmon_temp || attr != hwmon_temp_input)
		return -EOPNOTSUPP;

	return sl2610_hwmon_read_temp(hwmon, val);
}

static const struct hwmon_channel_info * const sl2610_hwmon_info[] = {
	HWMON_CHANNEL_INFO(chip, HWMON_C_REGISTER_TZ),
	HWMON_CHANNEL_INFO(temp, HWMON_T_INPUT),
	NULL
};

static const struct hwmon_ops sl2610_hwmon_ops = {
	.visible = 0444,
	.read = sl2610_hwmon_read,
};

static const struct hwmon_chip_info sl2610_hwmon_chip_info = {
	.ops = &sl2610_hwmon_ops,
	.info = sl2610_hwmon_info,
};

static int sl2610_hwmon_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct sl2610_hwmon *hwmon;
	struct clk_bulk_data *clks;
	struct device *hwmon_dev;
	int ret;

	hwmon = devm_kzalloc_obj(dev, *hwmon);
	if (!hwmon)
		return -ENOMEM;

	hwmon->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(hwmon->base))
		return PTR_ERR(hwmon->base);

	ret = of_hwspin_lock_get_id(dev->of_node, 0);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to get the hwspinlock\n");

	hwmon->hwlock = devm_hwspin_lock_request_specific(dev, ret);
	if (!hwmon->hwlock)
		return dev_err_probe(dev, -EBUSY, "failed to request the hwspinlock\n");

	ret = devm_clk_bulk_get_all_enabled(dev, &clks);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to enable the clocks\n");

	/* Never asserted again, the MCU may be using the sensor */
	rst = devm_reset_control_array_get_exclusive(dev);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "failed to get the resets\n");

	ret = reset_control_deassert(rst);
	if (ret)
		return dev_err_probe(dev, ret, "failed to deassert the resets\n");

	/* The driver polls, the interrupt cannot be shared with the MCU */
	ret = hwspin_lock_timeout_raw(hwmon->hwlock, PVT_HWLOCK_TIMEOUT_MS);
	if (ret)
		return dev_err_probe(dev, ret, "failed to take the hwspinlock\n");
	sl2610_hwmon_rmw(hwmon, PVT_STATUS, PVT_STATUS_INT_EN, 0);
	hwspin_unlock_raw(hwmon->hwlock);

	hwmon_dev = devm_hwmon_device_register_with_info(dev, "sl2610", hwmon,
							 &sl2610_hwmon_chip_info,
							 NULL);
	return PTR_ERR_OR_ZERO(hwmon_dev);
}

static const struct of_device_id sl2610_hwmon_of_match[] = {
	{ .compatible = "syna,sl2610-hwmon" },
	{ }
};
MODULE_DEVICE_TABLE(of, sl2610_hwmon_of_match);

static struct platform_driver sl2610_hwmon_driver = {
	.probe = sl2610_hwmon_probe,
	.driver = {
		.name = "sl2610-hwmon",
		.of_match_table = sl2610_hwmon_of_match,
	},
};
module_platform_driver(sl2610_hwmon_driver);

MODULE_AUTHOR("Jisheng Zhang <jszhang@kernel.org>");
MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Synaptics SL2610 SoC temperature sensor driver");
MODULE_LICENSE("GPL");
