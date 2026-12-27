// SPDX-License-Identifier: GPL-2.0
/*
 * Bouffalo Lab BL808 DAC driver
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/iio/iio.h>
#include <linux/io.h>
#include <linux/kstrtox.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/sysfs.h>

/* General purpose analog interface */
#define BL808_DAC_CONFIG		0x00
#define  BL808_DAC_CONFIG_EN		BIT(0)
#define BL808_DAC_DMA_CONFIG		0x04

/* Global registers */
#define BL808_DAC_CTRL			0x00
#define  BL808_DAC_CTRL_REF_EXT		BIT(8)
#define  BL808_DAC_CTRL_RSTN		GENMASK(1, 0)
#define BL808_DAC_OUT_CTRL(ch)		(0x04 + (ch) * 4)
#define  BL808_DAC_OUT_RANGE		GENMASK(19, 18)
#define   BL808_DAC_RANGE_1V8		3
#define  BL808_DAC_OUT_EN		GENMASK(1, 0)
#define BL808_DAC_DATA			0x0c
#define  BL808_DAC_DATA_B		GENMASK(9, 0)
#define  BL808_DAC_DATA_A		GENMASK(25, 16)

#define BL808_DAC_BITS			10
#define BL808_DAC_CHANNELS		2

/* The widest range of the internal reference is from 0.2 V to 1.8 V */
#define BL808_DAC_MIN_MV		200
#define BL808_DAC_SPAN_MV		1600

struct bl808_dac {
	void __iomem *gpip;
	void __iomem *glb;
	/* Protects read-modify-write of the registers */
	struct mutex lock;
};

static void bl808_dac_update(void __iomem *reg, u32 clear, u32 set)
{
	writel((readl(reg) & ~clear) | set, reg);
}

static int bl808_dac_read_raw(struct iio_dev *indio_dev,
			      const struct iio_chan_spec *chan, int *val,
			      int *val2, long mask)
{
	struct bl808_dac *priv = iio_priv(indio_dev);
	u32 data;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		data = readl(priv->glb + BL808_DAC_DATA);
		*val = chan->channel ? FIELD_GET(BL808_DAC_DATA_B, data) :
				       FIELD_GET(BL808_DAC_DATA_A, data);
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_OFFSET:
		*val = (BL808_DAC_MIN_MV << BL808_DAC_BITS) / BL808_DAC_SPAN_MV;
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		*val = BL808_DAC_SPAN_MV;
		*val2 = BL808_DAC_BITS;
		return IIO_VAL_FRACTIONAL_LOG2;
	default:
		return -EINVAL;
	}
}

static int bl808_dac_write_raw(struct iio_dev *indio_dev,
			       const struct iio_chan_spec *chan, int val,
			       int val2, long mask)
{
	struct bl808_dac *priv = iio_priv(indio_dev);

	if (mask != IIO_CHAN_INFO_RAW)
		return -EINVAL;

	if (val < 0 || val >= BIT(BL808_DAC_BITS))
		return -EINVAL;

	guard(mutex)(&priv->lock);

	if (chan->channel)
		bl808_dac_update(priv->glb + BL808_DAC_DATA, BL808_DAC_DATA_B,
				 FIELD_PREP(BL808_DAC_DATA_B, val));
	else
		bl808_dac_update(priv->glb + BL808_DAC_DATA, BL808_DAC_DATA_A,
				 FIELD_PREP(BL808_DAC_DATA_A, val));

	return 0;
}

static const struct iio_info bl808_dac_info = {
	.read_raw = bl808_dac_read_raw,
	.write_raw = bl808_dac_write_raw,
};

static ssize_t bl808_dac_read_powerdown(struct iio_dev *indio_dev,
					uintptr_t private,
					const struct iio_chan_spec *chan,
					char *buf)
{
	struct bl808_dac *priv = iio_priv(indio_dev);
	u32 val = readl(priv->glb + BL808_DAC_OUT_CTRL(chan->channel));

	return sysfs_emit(buf, "%d\n", !(val & BL808_DAC_OUT_EN));
}

static ssize_t bl808_dac_write_powerdown(struct iio_dev *indio_dev,
					 uintptr_t private,
					 const struct iio_chan_spec *chan,
					 const char *buf, size_t len)
{
	struct bl808_dac *priv = iio_priv(indio_dev);
	bool powerdown;
	int ret;

	ret = kstrtobool(buf, &powerdown);
	if (ret)
		return ret;

	guard(mutex)(&priv->lock);

	bl808_dac_update(priv->glb + BL808_DAC_OUT_CTRL(chan->channel),
			 BL808_DAC_OUT_EN, powerdown ? 0 : BL808_DAC_OUT_EN);

	return len;
}

static const struct iio_chan_spec_ext_info bl808_dac_ext_info[] = {
	{
		.name = "powerdown",
		.shared = IIO_SEPARATE,
		.read = bl808_dac_read_powerdown,
		.write = bl808_dac_write_powerdown,
	},
	{ }
};

#define BL808_DAC_CHANNEL(n, label) {					\
	.type = IIO_VOLTAGE,						\
	.indexed = 1,							\
	.output = 1,							\
	.channel = (n),							\
	.datasheet_name = (label),					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_OFFSET) |		\
				    BIT(IIO_CHAN_INFO_SCALE),		\
	.ext_info = bl808_dac_ext_info,					\
}

static const struct iio_chan_spec bl808_dac_channels[] = {
	BL808_DAC_CHANNEL(0, "dac_a"),
	BL808_DAC_CHANNEL(1, "dac_b"),
};

static void bl808_dac_disable(void *data)
{
	struct bl808_dac *priv = data;
	unsigned int i;

	for (i = 0; i < BL808_DAC_CHANNELS; i++)
		bl808_dac_update(priv->glb + BL808_DAC_OUT_CTRL(i),
				 BL808_DAC_OUT_EN, 0);

	writel(0, priv->gpip + BL808_DAC_CONFIG);
}

/* The outputs stay in power-down until the user enables them */
static void bl808_dac_enable(struct bl808_dac *priv)
{
	unsigned int i;

	bl808_dac_disable(priv);

	bl808_dac_update(priv->glb + BL808_DAC_CTRL,
			 BL808_DAC_CTRL_RSTN | BL808_DAC_CTRL_REF_EXT, 0);
	udelay(1);
	bl808_dac_update(priv->glb + BL808_DAC_CTRL, 0, BL808_DAC_CTRL_RSTN);

	for (i = 0; i < BL808_DAC_CHANNELS; i++)
		bl808_dac_update(priv->glb + BL808_DAC_OUT_CTRL(i),
				 BL808_DAC_OUT_RANGE,
				 FIELD_PREP(BL808_DAC_OUT_RANGE,
					    BL808_DAC_RANGE_1V8));

	/* Take the values from the registers and not from DMA */
	writel(0, priv->glb + BL808_DAC_DATA);
	writel(0, priv->gpip + BL808_DAC_DMA_CONFIG);
	writel(BL808_DAC_CONFIG_EN, priv->gpip + BL808_DAC_CONFIG);
}

static int bl808_dac_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct iio_dev *indio_dev;
	struct bl808_dac *priv;
	struct clk *clk;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*priv));
	if (!indio_dev)
		return -ENOMEM;
	priv = iio_priv(indio_dev);

	ret = devm_mutex_init(dev, &priv->lock);
	if (ret)
		return ret;

	priv->gpip = devm_platform_ioremap_resource_byname(pdev, "gpip");
	if (IS_ERR(priv->gpip))
		return PTR_ERR(priv->gpip);

	priv->glb = devm_platform_ioremap_resource_byname(pdev, "glb");
	if (IS_ERR(priv->glb))
		return PTR_ERR(priv->glb);

	clk = devm_clk_get_enabled(dev, "bus");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get bus clock\n");

	clk = devm_clk_get_enabled(dev, "dac");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get DAC clock\n");

	/* The ADC has the same one */
	rst = devm_reset_control_get_shared_deasserted(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "failed to get reset\n");

	bl808_dac_enable(priv);
	ret = devm_add_action_or_reset(dev, bl808_dac_disable, priv);
	if (ret)
		return ret;

	indio_dev->name = "bl808-dac";
	indio_dev->info = &bl808_dac_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = bl808_dac_channels;
	indio_dev->num_channels = ARRAY_SIZE(bl808_dac_channels);

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id bl808_dac_of_match[] = {
	{ .compatible = "bflb,bl808-dac" },
	{ }
};
MODULE_DEVICE_TABLE(of, bl808_dac_of_match);

static struct platform_driver bl808_dac_driver = {
	.probe = bl808_dac_probe,
	.driver = {
		.name = "bl808-dac",
		.of_match_table = bl808_dac_of_match,
	},
};
module_platform_driver(bl808_dac_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Bouffalo Lab BL808 DAC driver");
MODULE_LICENSE("GPL");
