// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Espressif ESP32-S31 temperature sensor
 *
 * Copyright (C) 2026 Benetti Engineering sas
 * Author: Giulio Benetti <giulio.benetti@benettiengineering.com>
 *
 * The sensor has an 8-bit output and a 4-bit offset that moves its range.
 * With the figures of ESP-IDF the temperature is
 *
 *   T = 0.4386 * out - 27.88 * offset - 20.52 [degrees Celsius]
 *
 * where offset goes from -2 to 2. One step of the output is about 0.44
 * degrees. ESP-IDF gives five ranges with the error it expects in each, from
 * 1 degree in the middle one to 3 degrees in the outer ones, and has no
 * calibration value in eFuse for this chip, so none is applied here either.
 * The range follows the temperature, as it does in ESP-IDF.
 *
 * The offset is not in the register block of the sensor but in a register of
 * the analog part, on its internal configuration bus (regi2c). Nothing else
 * in the kernel uses that bus yet, so the few accesses needed are done here,
 * through the master's register block. The master is in the modem power
 * domain and this driver does not control its clock, which the ESP-IDF
 * bootloader leaves enabled: the offset is read back, and the probe fails
 * when the bus does not answer.
 */

#include <linux/array_size.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/math.h>
#include <linux/mfd/syscon.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/thermal.h>

#include "thermal_hwmon.h"

#define ESP32S31_TSENS_CTRL			0x000
#define ESP32S31_TSENS_OUT			GENMASK(7, 0)
#define ESP32S31_TSENS_SAMPLE_EN		BIT(9)
#define ESP32S31_TSENS_POWER_UP			BIT(22)

/* Write 1 to clear the enable of the threshold interrupt */
#define ESP32S31_TSENS_INT_ENA_W1TC		0x020
#define ESP32S31_TSENS_WAKE_INT			BIT(0)

#define ESP32S31_TSENS_WAKEUP_CTRL		0x024
#define ESP32S31_TSENS_WAKEUP_EN		BIT(30)

/* In the PMU: power and reset of the configuration bus of the analog part. */
#define ESP32S31_PMU_ANA_PERI_PWR_CTRL		0x208
#define ESP32S31_PMU_XPD_PERIF_I2C		BIT(30)
#define ESP32S31_PMU_RSTB_PERIF_I2C		BIT(31)

/*
 * Master of the configuration bus. It has two command registers; a bit per
 * block in ANA_CONF2 tells which of them reaches that block, and the bit of
 * the block has to be clear in ANA_CONF1 for an access.
 */
#define ESP32S31_REGI2C_I2C0_CTRL		0x000
#define ESP32S31_REGI2C_I2C1_CTRL		0x004
#define ESP32S31_REGI2C_BLOCK			GENMASK(7, 0)
#define ESP32S31_REGI2C_ADDR			GENMASK(15, 8)
#define ESP32S31_REGI2C_DATA			GENMASK(23, 16)
#define ESP32S31_REGI2C_WRITE			BIT(24)
#define ESP32S31_REGI2C_BUSY			BIT(25)
#define ESP32S31_REGI2C_ANA_CONF1		0x01c
#define ESP32S31_REGI2C_ANA_CONF1_MASK		GENMASK(23, 0)
#define ESP32S31_REGI2C_ANA_CONF1_PERIF		BIT(11)
#define ESP32S31_REGI2C_ANA_CONF2		0x020
#define ESP32S31_REGI2C_ANA_CONF2_PERIF		BIT(13)

/* The block of the SAR ADC and of the temperature sensor, and the offset */
#define ESP32S31_REGI2C_BLOCK_PERIF		0x69
#define ESP32S31_REGI2C_PERIF_TSENS		0x06
#define ESP32S31_REGI2C_PERIF_TSENS_DAC		GENMASK(3, 0)

#define ESP32S31_REGI2C_POLL_US			10
#define ESP32S31_REGI2C_TIMEOUT_US		1000

/* ESP-IDF waits 300 us after power up and after a change of range. */
#define ESP32S31_TSENS_SETTLE_US		300

/* In millidegrees: the weight of an output step, of an offset step, and T0 */
#define ESP32S31_TSENS_OUT_NUM			4386
#define ESP32S31_TSENS_OUT_DEN			10
#define ESP32S31_TSENS_OFFSET_MC		27880
#define ESP32S31_TSENS_ZERO_MC			20520

struct esp32s31_tsens_range {
	int offset;
	unsigned int dac;
	int min;
	int max;
};

/* From ESP-IDF, the limits in millidegrees. The middle one is the default. */
static const struct esp32s31_tsens_range esp32s31_tsens_ranges[] = {
	{ -2,  5,  50000, 125000 },
	{ -1,  7,  20000, 100000 },
	{  0, 15, -10000,  80000 },
	{  1, 11, -30000,  50000 },
	{  2, 10, -40000,  20000 },
};

#define ESP32S31_TSENS_DEFAULT_RANGE		2

struct esp32s31_tsens {
	void __iomem *base;
	struct regmap *regi2c;
	/* Serialises the readings, which may change the range. */
	struct mutex lock;
	unsigned int range;
};

static void esp32s31_tsens_update(struct esp32s31_tsens *tsens,
				  unsigned int reg, u32 clear, u32 set)
{
	u32 val;

	val = readl(tsens->base + reg);
	val &= ~clear;
	val |= set;
	writel(val, tsens->base + reg);
}

static int esp32s31_tsens_regi2c_xfer(struct esp32s31_tsens *tsens, u32 cmd,
				      unsigned int *data)
{
	unsigned int ctrl, val;
	int ret;

	ret = regmap_read(tsens->regi2c, ESP32S31_REGI2C_ANA_CONF2, &val);
	if (ret)
		return ret;

	ctrl = val & ESP32S31_REGI2C_ANA_CONF2_PERIF ?
	       ESP32S31_REGI2C_I2C0_CTRL : ESP32S31_REGI2C_I2C1_CTRL;

	ret = regmap_write(tsens->regi2c, ESP32S31_REGI2C_ANA_CONF1,
			   ESP32S31_REGI2C_ANA_CONF1_MASK &
			   ~ESP32S31_REGI2C_ANA_CONF1_PERIF);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(tsens->regi2c, ctrl, val,
				       !(val & ESP32S31_REGI2C_BUSY),
				       ESP32S31_REGI2C_POLL_US,
				       ESP32S31_REGI2C_TIMEOUT_US);
	if (ret)
		return ret;

	cmd |= FIELD_PREP(ESP32S31_REGI2C_BLOCK, ESP32S31_REGI2C_BLOCK_PERIF) |
	       FIELD_PREP(ESP32S31_REGI2C_ADDR, ESP32S31_REGI2C_PERIF_TSENS);

	ret = regmap_write(tsens->regi2c, ctrl, cmd);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(tsens->regi2c, ctrl, val,
				       !(val & ESP32S31_REGI2C_BUSY),
				       ESP32S31_REGI2C_POLL_US,
				       ESP32S31_REGI2C_TIMEOUT_US);
	if (ret)
		return ret;

	*data = FIELD_GET(ESP32S31_REGI2C_DATA, val);

	return 0;
}

static int esp32s31_tsens_set_range(struct esp32s31_tsens *tsens,
				    unsigned int range)
{
	unsigned int dac = esp32s31_tsens_ranges[range].dac;
	unsigned int val;
	int ret;

	ret = esp32s31_tsens_regi2c_xfer(tsens, 0, &val);
	if (ret)
		return ret;

	val &= ~ESP32S31_REGI2C_PERIF_TSENS_DAC;
	val |= FIELD_PREP(ESP32S31_REGI2C_PERIF_TSENS_DAC, dac);

	ret = esp32s31_tsens_regi2c_xfer(tsens, ESP32S31_REGI2C_WRITE |
					 FIELD_PREP(ESP32S31_REGI2C_DATA, val),
					 &val);
	if (ret)
		return ret;

	/*
	 * The master reports no error. No range has an offset code of zero,
	 * so reading the code back tells a bus that works from one that does
	 * not, be it for its clock or for its power.
	 */
	ret = esp32s31_tsens_regi2c_xfer(tsens, 0, &val);
	if (ret)
		return ret;

	if (FIELD_GET(ESP32S31_REGI2C_PERIF_TSENS_DAC, val) != dac)
		return -EIO;

	tsens->range = range;

	return 0;
}

static int esp32s31_tsens_read(struct esp32s31_tsens *tsens)
{
	const struct esp32s31_tsens_range *range =
		&esp32s31_tsens_ranges[tsens->range];
	int out;

	out = FIELD_GET(ESP32S31_TSENS_OUT,
			readl(tsens->base + ESP32S31_TSENS_CTRL));

	return DIV_ROUND_CLOSEST(out * ESP32S31_TSENS_OUT_NUM,
				 ESP32S31_TSENS_OUT_DEN) -
	       range->offset * ESP32S31_TSENS_OFFSET_MC -
	       ESP32S31_TSENS_ZERO_MC;
}

/* The range ESP-IDF moves to for a temperature outside the current one. */
static unsigned int esp32s31_tsens_pick_range(int temp)
{
	if (temp >= esp32s31_tsens_ranges[1].max)
		return 0;

	if (temp >= esp32s31_tsens_ranges[2].max)
		return 1;

	if (temp <= esp32s31_tsens_ranges[3].min)
		return 4;

	if (temp <= esp32s31_tsens_ranges[2].min)
		return 3;

	return 2;
}

static int esp32s31_tsens_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct esp32s31_tsens *tsens = thermal_zone_device_priv(tz);
	const struct esp32s31_tsens_range *range;
	unsigned int new_range;
	int ret;

	guard(mutex)(&tsens->lock);

	*temp = esp32s31_tsens_read(tsens);

	range = &esp32s31_tsens_ranges[tsens->range];
	if (*temp >= range->min && *temp <= range->max)
		return 0;

	new_range = esp32s31_tsens_pick_range(*temp);
	if (new_range == tsens->range)
		return 0;

	ret = esp32s31_tsens_set_range(tsens, new_range);
	if (ret)
		return ret;

	usleep_range(ESP32S31_TSENS_SETTLE_US, 2 * ESP32S31_TSENS_SETTLE_US);

	*temp = esp32s31_tsens_read(tsens);

	return 0;
}

static const struct thermal_zone_device_ops esp32s31_tsens_ops = {
	.get_temp = esp32s31_tsens_get_temp,
};

/*
 * The configuration bus of the block the sensor is in is shared with the SAR
 * ADC, so leave it alone when it is already out of reset, and never switch it
 * off again: a reset would lose the offset.
 */
static int esp32s31_tsens_enable_regi2c(struct regmap *pmu)
{
	const u32 mask = ESP32S31_PMU_XPD_PERIF_I2C |
			 ESP32S31_PMU_RSTB_PERIF_I2C;
	unsigned int val;
	int ret;

	ret = regmap_read(pmu, ESP32S31_PMU_ANA_PERI_PWR_CTRL, &val);
	if (ret)
		return ret;

	if ((val & mask) == mask)
		return 0;

	ret = regmap_clear_bits(pmu, ESP32S31_PMU_ANA_PERI_PWR_CTRL,
				ESP32S31_PMU_RSTB_PERIF_I2C);
	if (ret)
		return ret;

	udelay(1);

	ret = regmap_set_bits(pmu, ESP32S31_PMU_ANA_PERI_PWR_CTRL,
			      ESP32S31_PMU_XPD_PERIF_I2C);
	if (ret)
		return ret;

	return regmap_set_bits(pmu, ESP32S31_PMU_ANA_PERI_PWR_CTRL,
			       ESP32S31_PMU_RSTB_PERIF_I2C);
}

static void esp32s31_tsens_power_down(void *data)
{
	struct esp32s31_tsens *tsens = data;

	esp32s31_tsens_update(tsens, ESP32S31_TSENS_WAKEUP_CTRL,
			      ESP32S31_TSENS_WAKEUP_EN, 0);
	esp32s31_tsens_update(tsens, ESP32S31_TSENS_CTRL,
			      ESP32S31_TSENS_SAMPLE_EN |
			      ESP32S31_TSENS_POWER_UP, 0);
}

static int esp32s31_tsens_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct thermal_zone_device *tz;
	struct esp32s31_tsens *tsens;
	struct reset_control *rst;
	struct regmap *pmu;
	struct clk *clk;
	int ret;

	tsens = devm_kzalloc(dev, sizeof(*tsens), GFP_KERNEL);
	if (!tsens)
		return -ENOMEM;

	ret = devm_mutex_init(dev, &tsens->lock);
	if (ret)
		return ret;

	tsens->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(tsens->base))
		return PTR_ERR(tsens->base);

	pmu = syscon_regmap_lookup_by_phandle(dev->of_node, "esp,pmu");
	if (IS_ERR(pmu))
		return dev_err_probe(dev, PTR_ERR(pmu),
				     "failed to get pmu regmap\n");

	tsens->regi2c = syscon_regmap_lookup_by_phandle(dev->of_node,
							"esp,i2c-ana-mst");
	if (IS_ERR(tsens->regi2c))
		return dev_err_probe(dev, PTR_ERR(tsens->regi2c),
				     "failed to get i2c-ana-mst regmap\n");

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "failed to get clock\n");

	rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst),
				     "failed to get reset\n");

	/* This reset controller has no .reset callback. */
	ret = reset_control_assert(rst);
	if (ret)
		return dev_err_probe(dev, ret, "failed to assert reset\n");

	ret = reset_control_deassert(rst);
	if (ret)
		return dev_err_probe(dev, ret, "failed to deassert reset\n");

	ret = esp32s31_tsens_enable_regi2c(pmu);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to enable the analog bus\n");

	esp32s31_tsens_update(tsens, ESP32S31_TSENS_CTRL, 0,
			      ESP32S31_TSENS_POWER_UP);

	ret = devm_add_action_or_reset(dev, esp32s31_tsens_power_down, tsens);
	if (ret)
		return ret;

	ret = esp32s31_tsens_set_range(tsens, ESP32S31_TSENS_DEFAULT_RANGE);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to set the range: no answer from the analog bus\n");

	/*
	 * Polled: no threshold interrupt. The comparison and the automatic
	 * sampling are still switched on, as ESP-IDF does before it reads.
	 */
	writel(ESP32S31_TSENS_WAKE_INT,
	       tsens->base + ESP32S31_TSENS_INT_ENA_W1TC);
	esp32s31_tsens_update(tsens, ESP32S31_TSENS_WAKEUP_CTRL, 0,
			      ESP32S31_TSENS_WAKEUP_EN);
	esp32s31_tsens_update(tsens, ESP32S31_TSENS_CTRL, 0,
			      ESP32S31_TSENS_SAMPLE_EN);

	usleep_range(ESP32S31_TSENS_SETTLE_US, 2 * ESP32S31_TSENS_SETTLE_US);

	tz = devm_thermal_of_zone_register(dev, 0, tsens, &esp32s31_tsens_ops);
	if (IS_ERR(tz))
		return dev_err_probe(dev, PTR_ERR(tz),
				     "failed to register the thermal zone\n");

	ret = devm_thermal_add_hwmon_sysfs(dev, tz);
	if (ret)
		dev_warn(dev, "failed to add hwmon sysfs attributes\n");

	return 0;
}

static const struct of_device_id esp32s31_tsens_of_match[] = {
	{ .compatible = "esp,esp32s31-tsens" },
	{ }
};
MODULE_DEVICE_TABLE(of, esp32s31_tsens_of_match);

static struct platform_driver esp32s31_tsens_driver = {
	.probe = esp32s31_tsens_probe,
	.driver = {
		.name = "esp32s31-tsens",
		.of_match_table = esp32s31_tsens_of_match,
	},
};
module_platform_driver(esp32s31_tsens_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Espressif ESP32-S31 temperature sensor");
MODULE_LICENSE("GPL");
