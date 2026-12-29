// SPDX-License-Identifier: GPL-2.0
/*
 * Synaptics SL2610 ADC driver
 *
 * Copyright (C) 2026 Synaptics Incorporated
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 *
 * Author: Jisheng Zhang <jszhang@kernel.org>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/hwspinlock.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
#include <linux/units.h>

#include <linux/iio/iio.h>

#define ADC_CTRL			0x00
#define  ADC_CTRL_PD			BIT(0)
#define  ADC_CTRL_RESETN		BIT(1)
#define  ADC_CTRL_SEL			GENMASK(4, 2)
#define  ADC_CTRL_CONV_MODE		GENMASK(6, 5)
#define   ADC_CTRL_CONV_MODE_21CYCLE	0
#define  ADC_CTRL_SEL_EN		BIT(7)
#define  ADC_CTRL_EN			BIT(8)
#define  ADC_CTRL_START_CONV		BIT(9)
#define  ADC_CTRL_CONV_TYPE		GENMASK(11, 10)
#define   ADC_CTRL_CONV_TYPE_SINGLE	0
#define  ADC_CTRL_BGCLK_DIV		GENMASK(15, 12)
#define  ADC_CTRL_CONT_CONV_INTV	GENMASK(23, 16)
#define  ADC_CTRL_CONV_DATA_LT		GENMASK(29, 24)
#define ADC_CTRL1			0x04
#define  ADC_CTRL1_BIAS			GENMASK(6, 4)
#define   ADC_CTRL1_BIAS_7P3UA		3
#define  ADC_CTRL1_VOL_FROM_BANDGAP	BIT(7)
#define ADC_DATA_ULIMIT			0x08
#define ADC_DATA_LLIMIT			0x0c
#define ADC_STATUS			0x10
#define  ADC_STATUS_CONV_DONE		BIT(0)
#define  ADC_STATUS_ULIMIT_FAIL		BIT(1)
#define  ADC_STATUS_LLIMIT_FAIL		BIT(2)
#define ADC_DATA			0x18
#define  ADC_DATA_MASK			GENMASK(11, 0)

#define ADC_RESOLUTION_BITS		12
#define ADC_HWLOCK_TIMEOUT_MS		500

struct sl2610_adc {
	void __iomem *base;
	struct hwspinlock *hwlock;
	struct reset_control *rst;
	struct mutex lock;	/* serializes conversions */
	int vref_mV;
};

static void sl2610_adc_rmw(struct sl2610_adc *adc, u32 reg, u32 clear, u32 set)
{
	u32 val = readl(adc->base + reg);

	writel((val & ~clear) | set, adc->base + reg);
}

static int sl2610_adc_convert(struct sl2610_adc *adc, unsigned int channel, int *val)
{
	u32 status;
	int ret;

	guard(mutex)(&adc->lock);

	/* The MCU uses the ADC too */
	ret = hwspin_lock_timeout_raw(adc->hwlock, ADC_HWLOCK_TIMEOUT_MS);
	if (ret)
		return ret;

	sl2610_adc_rmw(adc, ADC_CTRL, ADC_CTRL_SEL, FIELD_PREP(ADC_CTRL_SEL, channel));
	sl2610_adc_rmw(adc, ADC_CTRL, ADC_CTRL_CONV_TYPE,
		       FIELD_PREP(ADC_CTRL_CONV_TYPE, ADC_CTRL_CONV_TYPE_SINGLE) |
		       ADC_CTRL_START_CONV);

	ret = readl_poll_timeout(adc->base + ADC_STATUS, status,
				 status & ADC_STATUS_CONV_DONE, 1, 100);
	if (!ret) {
		if (status & (ADC_STATUS_ULIMIT_FAIL | ADC_STATUS_LLIMIT_FAIL))
			ret = -EIO;
		else
			*val = FIELD_GET(ADC_DATA_MASK, readl(adc->base + ADC_DATA));

		sl2610_adc_rmw(adc, ADC_STATUS, 0, ADC_STATUS_CONV_DONE);
	}

	sl2610_adc_rmw(adc, ADC_CTRL, ADC_CTRL_START_CONV, 0);

	hwspin_unlock_raw(adc->hwlock);

	return ret;
}

static int sl2610_adc_read_raw(struct iio_dev *indio_dev,
			       struct iio_chan_spec const *chan,
			       int *val, int *val2, long mask)
{
	struct sl2610_adc *adc = iio_priv(indio_dev);
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		ret = sl2610_adc_convert(adc, chan->channel, val);
		if (ret)
			return ret;
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		*val = adc->vref_mV;
		*val2 = ADC_RESOLUTION_BITS;
		return IIO_VAL_FRACTIONAL_LOG2;
	default:
		return -EINVAL;
	}
}

static const struct iio_info sl2610_adc_info = {
	.read_raw = sl2610_adc_read_raw,
};

#define SL2610_ADC_CHANNEL(n)						\
	{								\
		.type = IIO_VOLTAGE,					\
		.indexed = 1,						\
		.channel = (n),						\
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),		\
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),	\
	}

/* Input 6 is not available */
static const struct iio_chan_spec sl2610_adc_channels[] = {
	SL2610_ADC_CHANNEL(0),
	SL2610_ADC_CHANNEL(1),
	SL2610_ADC_CHANNEL(2),
	SL2610_ADC_CHANNEL(3),
	SL2610_ADC_CHANNEL(4),
	SL2610_ADC_CHANNEL(5),
	SL2610_ADC_CHANNEL(7),
};

static int sl2610_adc_hw_init(struct sl2610_adc *adc)
{
	int ret;

	/* Never asserted again, the MCU may be using the ADC */
	ret = reset_control_deassert(adc->rst);
	if (ret)
		return ret;

	ret = hwspin_lock_timeout_raw(adc->hwlock, ADC_HWLOCK_TIMEOUT_MS);
	if (ret)
		return ret;

	/* Already set up by the MCU */
	if (readl(adc->base + ADC_CTRL) & ADC_CTRL_EN)
		goto unlock;

	sl2610_adc_rmw(adc, ADC_CTRL, 0, ADC_CTRL_RESETN);
	udelay(1);
	sl2610_adc_rmw(adc, ADC_CTRL, ADC_CTRL_PD, 0);

	writel(ADC_DATA_MASK, adc->base + ADC_DATA_ULIMIT);
	writel(0, adc->base + ADC_DATA_LLIMIT);

	sl2610_adc_rmw(adc, ADC_CTRL,
		       ADC_CTRL_CONV_MODE | ADC_CTRL_BGCLK_DIV |
		       ADC_CTRL_CONT_CONV_INTV | ADC_CTRL_CONV_DATA_LT,
		       FIELD_PREP(ADC_CTRL_CONV_MODE, ADC_CTRL_CONV_MODE_21CYCLE) |
		       FIELD_PREP(ADC_CTRL_BGCLK_DIV, 3) |
		       FIELD_PREP(ADC_CTRL_CONT_CONV_INTV, 64) |
		       FIELD_PREP(ADC_CTRL_CONV_DATA_LT, 21));

	sl2610_adc_rmw(adc, ADC_CTRL, 0, ADC_CTRL_SEL_EN);
	udelay(1);
	sl2610_adc_rmw(adc, ADC_CTRL, 0, ADC_CTRL_EN);

	/* The 1.8V mode needs this bit to be toggled */
	sl2610_adc_rmw(adc, ADC_CTRL1, ADC_CTRL1_VOL_FROM_BANDGAP, 0);
	sl2610_adc_rmw(adc, ADC_CTRL1, 0, ADC_CTRL1_VOL_FROM_BANDGAP);
	writel(FIELD_PREP(ADC_CTRL1_BIAS, ADC_CTRL1_BIAS_7P3UA), adc->base + ADC_CTRL1);

unlock:
	hwspin_unlock_raw(adc->hwlock);

	return 0;
}

static int sl2610_adc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct iio_dev *indio_dev;
	struct clk_bulk_data *clks;
	struct sl2610_adc *adc;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*adc));
	if (!indio_dev)
		return -ENOMEM;

	adc = iio_priv(indio_dev);
	platform_set_drvdata(pdev, adc);

	ret = devm_mutex_init(dev, &adc->lock);
	if (ret)
		return ret;

	adc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(adc->base))
		return PTR_ERR(adc->base);

	ret = of_hwspin_lock_get_id(dev->of_node, 0);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to get the hwspinlock\n");

	adc->hwlock = devm_hwspin_lock_request_specific(dev, ret);
	if (!adc->hwlock)
		return dev_err_probe(dev, -EBUSY, "failed to request the hwspinlock\n");

	ret = devm_regulator_get_enable_read_voltage(dev, "vref");
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to get the reference voltage\n");
	adc->vref_mV = ret / (MICRO / MILLI);

	ret = devm_clk_bulk_get_all_enabled(dev, &clks);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to enable the clocks\n");

	adc->rst = devm_reset_control_array_get_exclusive(dev);
	if (IS_ERR(adc->rst))
		return dev_err_probe(dev, PTR_ERR(adc->rst), "failed to get the resets\n");

	ret = sl2610_adc_hw_init(adc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize the ADC\n");

	indio_dev->name = "sl2610-adc";
	indio_dev->info = &sl2610_adc_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = sl2610_adc_channels;
	indio_dev->num_channels = ARRAY_SIZE(sl2610_adc_channels);

	return devm_iio_device_register(dev, indio_dev);
}

static int sl2610_adc_resume(struct device *dev)
{
	return sl2610_adc_hw_init(dev_get_drvdata(dev));
}

static DEFINE_SIMPLE_DEV_PM_OPS(sl2610_adc_pm_ops, NULL, sl2610_adc_resume);

static const struct of_device_id sl2610_adc_of_match[] = {
	{ .compatible = "syna,sl2610-adc" },
	{ }
};
MODULE_DEVICE_TABLE(of, sl2610_adc_of_match);

static struct platform_driver sl2610_adc_driver = {
	.probe = sl2610_adc_probe,
	.driver = {
		.name = "sl2610-adc",
		.of_match_table = sl2610_adc_of_match,
		.pm = pm_sleep_ptr(&sl2610_adc_pm_ops),
	},
};
module_platform_driver(sl2610_adc_driver);

MODULE_AUTHOR("Jisheng Zhang <jszhang@kernel.org>");
MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Synaptics SL2610 ADC driver");
MODULE_LICENSE("GPL");
