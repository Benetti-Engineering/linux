// SPDX-License-Identifier: GPL-2.0-only
/*
 * Regulator driver for the D-Robotics HPU3501 PMIC
 *
 * The HPU3501 has five buck converters and three LDOs. Each output has an
 * 8 bit voltage selector and an enable bit in a shared register. LDO 2 has
 * a second voltage selector, which this driver leaves alone. A voltage
 * selector is only applied by an enabled output, so it is written again
 * once the output is turned on.
 */

#include <linux/bits.h>
#include <linux/err.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>

#define HPU3501_ON_OFF			0x10
#define HPU3501_VSEL(n)			(0x18 + 2 * (n))
#define HPU3501_LDO3_VSEL		0x27

#define HPU3501_NUM_VOLTAGES		256

enum hpu3501_id {
	HPU3501_BUCK1,
	HPU3501_BUCK2,
	HPU3501_BUCK3,
	HPU3501_BUCK4,
	HPU3501_BUCK5,
	HPU3501_LDO1,
	HPU3501_LDO2,
	HPU3501_LDO3,
};

/* Bucks 1 to 4: 600 mV to 1.275 V in 5 mV steps */
static const struct linear_range hpu3501_buck_ranges[] = {
	REGULATOR_LINEAR_RANGE(600000, 1, 120, 0),
	REGULATOR_LINEAR_RANGE(605000, 121, 255, 5000),
};

/* Buck 5: 600 mV to 3.825 V in 15 mV steps */
static const struct linear_range hpu3501_buck5_ranges[] = {
	REGULATOR_LINEAR_RANGE(600000, 40, 255, 15000),
};

/* LDO 1: 600 mV to 1.3 V in 10 mV steps */
static const struct linear_range hpu3501_ldo1_ranges[] = {
	REGULATOR_LINEAR_RANGE(600000, 1, 60, 0),
	REGULATOR_LINEAR_RANGE(610000, 61, 129, 10000),
	REGULATOR_LINEAR_RANGE(1300000, 130, 255, 0),
};

/* LDOs 2 and 3: 1.2 V to 3.7 V in 20 mV steps */
static const struct linear_range hpu3501_ldo_ranges[] = {
	REGULATOR_LINEAR_RANGE(1200000, 1, 60, 0),
	REGULATOR_LINEAR_RANGE(1220000, 61, 184, 20000),
	REGULATOR_LINEAR_RANGE(3700000, 185, 255, 0),
};

static int hpu3501_enable(struct regulator_dev *rdev)
{
	unsigned int sel;
	int ret;

	ret = regmap_read(rdev->regmap, rdev->desc->vsel_reg, &sel);
	if (ret)
		return ret;

	ret = regulator_enable_regmap(rdev);
	if (ret)
		return ret;

	/* Apply a voltage which was selected while the output was off */
	return regmap_write(rdev->regmap, rdev->desc->vsel_reg, sel);
}

static const struct regulator_ops hpu3501_ops = {
	.list_voltage = regulator_list_voltage_linear_range,
	.map_voltage = regulator_map_voltage_linear_range,
	.get_voltage_sel = regulator_get_voltage_sel_regmap,
	.set_voltage_sel = regulator_set_voltage_sel_regmap,
	.set_voltage_time_sel = regulator_set_voltage_time_sel,
	.enable = hpu3501_enable,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
};

#define HPU3501_REG(_id, _name, _ranges, _vsel, _en)			\
	[HPU3501_##_id] = {						\
		.name = _name,						\
		.of_match = _name,					\
		.regulators_node = "regulators",			\
		.id = HPU3501_##_id,					\
		.type = REGULATOR_VOLTAGE,				\
		.owner = THIS_MODULE,					\
		.ops = &hpu3501_ops,					\
		.n_voltages = HPU3501_NUM_VOLTAGES,			\
		.linear_ranges = _ranges,				\
		.n_linear_ranges = ARRAY_SIZE(_ranges),			\
		.vsel_reg = _vsel,					\
		.vsel_mask = 0xff,					\
		.enable_reg = HPU3501_ON_OFF,				\
		.enable_mask = _en,					\
	}

static const struct regulator_desc hpu3501_regulators[] = {
	HPU3501_REG(BUCK1, "buck1", hpu3501_buck_ranges, HPU3501_VSEL(0), BIT(0)),
	HPU3501_REG(BUCK2, "buck2", hpu3501_buck_ranges, HPU3501_VSEL(1), BIT(1)),
	HPU3501_REG(BUCK3, "buck3", hpu3501_buck_ranges, HPU3501_VSEL(2), BIT(2)),
	HPU3501_REG(BUCK4, "buck4", hpu3501_buck_ranges, HPU3501_VSEL(3), BIT(3)),
	HPU3501_REG(BUCK5, "buck5", hpu3501_buck5_ranges, HPU3501_VSEL(4), BIT(4)),
	HPU3501_REG(LDO1, "ldo1", hpu3501_ldo1_ranges, HPU3501_VSEL(5), BIT(5)),
	HPU3501_REG(LDO2, "ldo2", hpu3501_ldo_ranges, HPU3501_VSEL(6), BIT(6)),
	HPU3501_REG(LDO3, "ldo3", hpu3501_ldo_ranges, HPU3501_LDO3_VSEL, BIT(7)),
};

static int hpu3501_regulator_probe(struct platform_device *pdev)
{
	struct regulator_config config = { };
	struct device *dev = &pdev->dev;
	unsigned int i;

	/* The PMIC owns the regmap and the device tree node */
	config.dev = dev->parent;

	for (i = 0; i < ARRAY_SIZE(hpu3501_regulators); i++) {
		struct regulator_dev *rdev;

		rdev = devm_regulator_register(dev, &hpu3501_regulators[i],
					       &config);
		if (IS_ERR(rdev))
			return dev_err_probe(dev, PTR_ERR(rdev),
					     "failed to register %s\n",
					     hpu3501_regulators[i].name);
	}

	return 0;
}

static struct platform_driver hpu3501_regulator_driver = {
	.driver = {
		.name = "hpu3501-regulator",
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = hpu3501_regulator_probe,
};
module_platform_driver(hpu3501_regulator_driver);

MODULE_DESCRIPTION("D-Robotics HPU3501 PMIC regulator driver");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:hpu3501-regulator");
