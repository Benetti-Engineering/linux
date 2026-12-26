// SPDX-License-Identifier: GPL-2.0-only
/*
 * D-Robotics X5 ADC
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iio/iio.h>
#include <linux/mfd/syscon.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>

#define X5_ADC_PWD_CTRL		0x000
#define X5_ADC_PWD_STS		0x004
#define X5_ADC_PWD_LOCKED	BIT(0)
#define X5_ADC_ANA_CTRL1	0x014
#define X5_ADC_ANA_CTRL1_INIT	0x33
#define X5_ADC_TRIM		0x804
#define X5_ADC_CTRL_RESET	0x9c0
#define X5_ADC_ERR_ABORT	0x9c4
#define X5_ADC_SW_CTRL		0xa00
#define X5_ADC_START		0xa08
#define X5_ADC_CHAN_EN		0xa14
#define X5_ADC_MODE		0xa18
#define X5_ADC_MODE_SINGLE	1
#define X5_ADC_FIFO_RESET	0xa20
#define X5_ADC_FIFO_STS		0xa24
#define X5_ADC_FIFO_EMPTY	BIT(0)
#define X5_ADC_FIFO_RD_EN	0xa28
#define X5_ADC_FIFO_DATA	0xa2c
#define X5_ADC_FIFO_DATA_VAL	GENMASK(11, 2)
#define X5_ADC_INT_EN		0xa30
#define X5_ADC_INT_STS		0xa34
#define X5_ADC_INT_CLR		0xa3c
#define X5_ADC_INT_DONE		BIT(0)

/* Unlock register in the LSIO system controller */
#define X5_LSIO_ADC_PWD		0x100
#define X5_ADC_KEY		12345678

#define X5_ADC_CALIB_OFFSET	GENMASK(27, 22)
#define X5_ADC_CALIB_TRIM	GENMASK(31, 28)

#define X5_ADC_BITS		10
#define X5_ADC_MAX		(BIT(X5_ADC_BITS) - 1)
#define X5_ADC_TIMEOUT		msecs_to_jiffies(100)

struct x5_adc {
	void __iomem *base;
	struct regmap *syscon;
	int vref_mv;
	struct completion done;
	/* Serializes the conversions */
	struct mutex lock;
	int offset;
	u32 trim;
	u32 sample;
};

#define X5_ADC_CHANNEL(_ch)						\
	{								\
		.type = IIO_VOLTAGE,					\
		.indexed = 1,						\
		.channel = _ch,						\
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),		\
		.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),	\
		.datasheet_name = "adc" #_ch,				\
	}

static const struct iio_chan_spec x5_adc_channels[] = {
	X5_ADC_CHANNEL(0), X5_ADC_CHANNEL(1),
	X5_ADC_CHANNEL(2), X5_ADC_CHANNEL(3),
	X5_ADC_CHANNEL(4), X5_ADC_CHANNEL(5),
	X5_ADC_CHANNEL(6), X5_ADC_CHANNEL(7),
};

static int x5_adc_unlock(struct x5_adc *adc)
{
	int ret;

	ret = regmap_write(adc->syscon, X5_LSIO_ADC_PWD, X5_ADC_KEY);
	if (ret)
		return ret;

	writel(X5_ADC_KEY, adc->base + X5_ADC_PWD_CTRL);
	if (readl(adc->base + X5_ADC_PWD_STS) & X5_ADC_PWD_LOCKED)
		return -EACCES;

	return 0;
}

static void x5_adc_hw_init(struct x5_adc *adc)
{
	writel(adc->trim, adc->base + X5_ADC_TRIM);
	writel(0, adc->base + X5_ADC_ERR_ABORT);
	writel(X5_ADC_MODE_SINGLE, adc->base + X5_ADC_MODE);
	/* Driven by software, measuring voltages */
	writel(1, adc->base + X5_ADC_SW_CTRL);
	writel(X5_ADC_ANA_CTRL1_INIT, adc->base + X5_ADC_ANA_CTRL1);
}

static int x5_adc_convert(struct x5_adc *adc, unsigned int channel, int *val)
{
	int ret = 0;

	reinit_completion(&adc->done);

	writel(0, adc->base + X5_ADC_CTRL_RESET);
	fsleep(10);
	writel(1, adc->base + X5_ADC_CTRL_RESET);
	writel(0, adc->base + X5_ADC_FIFO_RESET);
	writel(1, adc->base + X5_ADC_FIFO_RESET);

	writel(X5_ADC_INT_DONE, adc->base + X5_ADC_INT_EN);
	writel(1, adc->base + X5_ADC_FIFO_RD_EN);
	writel(BIT(channel), adc->base + X5_ADC_CHAN_EN);
	writel(1, adc->base + X5_ADC_START);

	if (!wait_for_completion_timeout(&adc->done, X5_ADC_TIMEOUT))
		ret = -ETIMEDOUT;

	writel(0, adc->base + X5_ADC_START);
	writel(0, adc->base + X5_ADC_CHAN_EN);
	writel(0, adc->base + X5_ADC_INT_EN);
	writel(0, adc->base + X5_ADC_FIFO_RD_EN);

	if (!ret)
		*val = clamp_t(int, (int)adc->sample - adc->offset, 0, X5_ADC_MAX);

	return ret;
}

static irqreturn_t x5_adc_irq(int irq, void *data)
{
	struct x5_adc *adc = data;
	u32 sts = readl(adc->base + X5_ADC_INT_STS);

	if (!(sts & X5_ADC_INT_DONE))
		return IRQ_NONE;

	if (!(readl(adc->base + X5_ADC_FIFO_STS) & X5_ADC_FIFO_EMPTY)) {
		adc->sample = FIELD_GET(X5_ADC_FIFO_DATA_VAL,
					readl(adc->base + X5_ADC_FIFO_DATA));
		complete(&adc->done);
	}

	writel(1, adc->base + X5_ADC_INT_CLR);

	return IRQ_HANDLED;
}

static int x5_adc_read_raw(struct iio_dev *indio_dev,
			   struct iio_chan_spec const *chan,
			   int *val, int *val2, long mask)
{
	struct x5_adc *adc = iio_priv(indio_dev);
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		mutex_lock(&adc->lock);
		ret = x5_adc_convert(adc, chan->channel, val);
		mutex_unlock(&adc->lock);
		return ret ?: IIO_VAL_INT;

	case IIO_CHAN_INFO_SCALE:
		*val = adc->vref_mv;
		*val2 = X5_ADC_BITS;
		return IIO_VAL_FRACTIONAL_LOG2;

	default:
		return -EINVAL;
	}
}

static const struct iio_info x5_adc_info = {
	.read_raw = x5_adc_read_raw,
};

static int x5_adc_read_calib(struct device *dev, struct x5_adc *adc)
{
	u32 calib;
	int ret;

	ret = nvmem_cell_read_u32(dev, "calib", &calib);
	if (ret == -ENOENT)
		return 0;
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the calibration\n");

	adc->offset = sign_extend32(FIELD_GET(X5_ADC_CALIB_OFFSET, calib), 5);
	adc->trim = FIELD_GET(X5_ADC_CALIB_TRIM, calib);

	return 0;
}

static int x5_adc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct iio_dev *indio_dev;
	struct x5_adc *adc;
	struct clk *clk;
	int irq, ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*adc));
	if (!indio_dev)
		return -ENOMEM;

	adc = iio_priv(indio_dev);
	init_completion(&adc->done);

	ret = devm_mutex_init(dev, &adc->lock);
	if (ret)
		return ret;

	adc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(adc->base))
		return PTR_ERR(adc->base);

	adc->syscon = syscon_regmap_lookup_by_phandle(dev->of_node,
						      "d-robotics,syscon");
	if (IS_ERR(adc->syscon))
		return dev_err_probe(dev, PTR_ERR(adc->syscon),
				     "failed to get the syscon\n");

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ret = x5_adc_read_calib(dev, adc);
	if (ret)
		return ret;

	ret = devm_regulator_get_enable_read_voltage(dev, "vref");
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to get the vref voltage\n");
	adc->vref_mv = ret / 1000;

	clk = devm_clk_get_enabled(dev, "pclk");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get pclk\n");

	clk = devm_clk_get_enabled(dev, "adc");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get adc clock\n");

	rst = devm_reset_control_get_exclusive_deasserted(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "failed to get the reset\n");

	ret = reset_control_assert(rst);
	if (ret)
		return ret;
	usleep_range(10, 20);
	ret = reset_control_deassert(rst);
	if (ret)
		return ret;

	ret = x5_adc_unlock(adc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to unlock the ADC\n");

	x5_adc_hw_init(adc);

	ret = devm_request_irq(dev, irq, x5_adc_irq, 0, dev_name(dev), adc);
	if (ret)
		return ret;

	indio_dev->name = "x5-adc";
	indio_dev->info = &x5_adc_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = x5_adc_channels;
	indio_dev->num_channels = ARRAY_SIZE(x5_adc_channels);

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id x5_adc_of_match[] = {
	{ .compatible = "d-robotics,x5-adc" },
	{ }
};
MODULE_DEVICE_TABLE(of, x5_adc_of_match);

static struct platform_driver x5_adc_driver = {
	.probe = x5_adc_probe,
	.driver = {
		.name = "x5-adc",
		.of_match_table = x5_adc_of_match,
	},
};
module_platform_driver(x5_adc_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("D-Robotics X5 ADC driver");
MODULE_LICENSE("GPL");
