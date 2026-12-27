// SPDX-License-Identifier: GPL-2.0
/*
 * Bouffalo Lab BL808 ADC driver
 *
 * The analog part is in the always-on domain, while the results go to a FIFO of
 * the general purpose analog interface. Every read selects the input, runs
 * continuous conversions, and takes the average of some of them.
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/iio/iio.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/platform_device.h>
#include <linux/reset.h>

/* General purpose analog interface */
#define BL808_GPIP_CONFIG		0x00
#define  BL808_GPIP_FIFO_THL		GENMASK(23, 22)
#define  BL808_GPIP_FIFO_COUNT		GENMASK(21, 16)
#define  BL808_GPIP_UNDERRUN_MASK	BIT(14)
#define  BL808_GPIP_OVERRUN_MASK	BIT(13)
#define  BL808_GPIP_RDY_MASK		BIT(12)
#define  BL808_GPIP_FIFO_CLR		BIT(1)
#define  BL808_GPIP_DMA_EN		BIT(0)
#define BL808_GPIP_RDATA		0x04
#define  BL808_GPIP_RDATA_POS		GENMASK(25, 21)
#define  BL808_GPIP_RDATA_VALUE		GENMASK(15, 0)

/* Always-on domain */
#define BL808_ADC_CMD			0x00
#define  BL808_ADC_CMD_MIC2_DIFF	BIT(19)
#define  BL808_ADC_CMD_NEG_GND		BIT(13)
#define  BL808_ADC_CMD_POS_SEL		GENMASK(12, 8)
#define  BL808_ADC_CMD_NEG_SEL		GENMASK(7, 3)
#define  BL808_ADC_CMD_SOFT_RST		BIT(2)
#define  BL808_ADC_CMD_CONV_START	BIT(1)
#define  BL808_ADC_CMD_GLOBAL_EN	BIT(0)
#define BL808_ADC_CONFIG1		0x04
#define  BL808_ADC_CONFIG1_V18_SEL	GENMASK(30, 29)
#define  BL808_ADC_CONFIG1_V11_SEL	GENMASK(28, 27)
#define  BL808_ADC_CONFIG1_CLK_DIV	GENMASK(20, 18)
#define   BL808_ADC_CLK_DIV_32		7
#define  BL808_ADC_CONFIG1_RES_SEL	GENMASK(4, 2)
#define   BL808_ADC_RES_16BIT		4
#define  BL808_ADC_CONFIG1_CONT_CONV	BIT(1)
#define BL808_ADC_CONFIG2		0x08
#define  BL808_ADC_CONFIG2_TSVBE_LOW	BIT(31)
#define  BL808_ADC_CONFIG2_DLY_SEL	GENMASK(30, 28)
#define  BL808_ADC_CONFIG2_PGA1_GAIN	GENMASK(27, 25)
#define  BL808_ADC_CONFIG2_PGA2_GAIN	GENMASK(24, 22)
#define  BL808_ADC_CONFIG2_CHOP_MODE	GENMASK(16, 15)
#define   BL808_ADC_CHOP_VREF		1
#define   BL808_ADC_CHOP_VREF_PGA	2
#define  BL808_ADC_CONFIG2_PGA_EN	BIT(13)
#define  BL808_ADC_CONFIG2_PGA_OS_CAL	GENMASK(12, 9)
#define  BL808_ADC_CONFIG2_PGA_VCM	GENMASK(8, 7)
#define  BL808_ADC_CONFIG2_TS_EN	BIT(6)
#define  BL808_ADC_CONFIG2_VBAT_EN	BIT(4)
#define  BL808_ADC_CONFIG2_VREF_2V	BIT(3)
#define BL808_ADC_ISR			0x20
#define  BL808_ADC_ISR_POS_SATUR_MASK	BIT(9)
#define  BL808_ADC_ISR_NEG_SATUR_MASK	BIT(8)

/* Inputs */
#define BL808_ADC_IN_TSEN		14
#define BL808_ADC_IN_VBAT		18
#define BL808_ADC_IN_GND		23

/* Calibration word of the eFuse */
#define BL808_TRIM_GAIN_EN		BIT(27)
#define BL808_TRIM_GAIN_PARITY		BIT(26)
#define BL808_TRIM_GAIN			GENMASK(25, 14)
#define BL808_TRIM_TSEN_EN		BIT(13)
#define BL808_TRIM_TSEN_PARITY		BIT(12)
#define BL808_TRIM_TSEN			GENMASK(11, 0)

#define BL808_TSEN_OFFSET_DEFAULT	2042
#define BL808_GAIN_ONE			2048

/* The converter clock must be below 500 kHz, after the division by 32 */
#define BL808_ADC_MAX_RATE		(32 * 500000 - 1)

#define BL808_ADC_DISCARD		8
#define BL808_ADC_SAMPLES		16
#define BL808_ADC_TIMEOUT_US		100000

struct bl808_adc {
	void __iomem *gpip;
	void __iomem *aon;
	/* Serializes the conversions */
	struct mutex lock;
	unsigned int gain;
	int tsen_offset;
};

#define BL808_ADC_VOLTAGE(n, in, label) {				\
	.type = IIO_VOLTAGE,						\
	.indexed = 1,							\
	.channel = (n),							\
	.address = (in),						\
	.datasheet_name = (label),					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |			\
			      BIT(IIO_CHAN_INFO_SCALE),			\
}

static const struct iio_chan_spec bl808_adc_channels[] = {
	BL808_ADC_VOLTAGE(0, 0, "adc_ch0"),
	BL808_ADC_VOLTAGE(1, 1, "adc_ch1"),
	BL808_ADC_VOLTAGE(2, 2, "adc_ch2"),
	BL808_ADC_VOLTAGE(3, 3, "adc_ch3"),
	BL808_ADC_VOLTAGE(4, 4, "adc_ch4"),
	BL808_ADC_VOLTAGE(5, 5, "adc_ch5"),
	BL808_ADC_VOLTAGE(6, 6, "adc_ch6"),
	BL808_ADC_VOLTAGE(7, 7, "adc_ch7"),
	BL808_ADC_VOLTAGE(8, 8, "adc_ch8"),
	BL808_ADC_VOLTAGE(9, 9, "adc_ch9"),
	BL808_ADC_VOLTAGE(10, 10, "adc_ch10"),
	BL808_ADC_VOLTAGE(11, 11, "adc_ch11"),
	BL808_ADC_VOLTAGE(12, BL808_ADC_IN_VBAT, "vdd33"),
	{
		.type = IIO_TEMP,
		.channel = 13,
		.address = BL808_ADC_IN_TSEN,
		.datasheet_name = "tsen",
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_OFFSET) |
				      BIT(IIO_CHAN_INFO_SCALE),
	},
};

static void bl808_adc_update(void __iomem *reg, u32 clear, u32 set)
{
	writel((readl(reg) & ~clear) | set, reg);
}

static void bl808_adc_clear_fifo(struct bl808_adc *priv)
{
	bl808_adc_update(priv->gpip + BL808_GPIP_CONFIG, 0, BL808_GPIP_FIFO_CLR);
	bl808_adc_update(priv->gpip + BL808_GPIP_CONFIG, BL808_GPIP_FIFO_CLR, 0);
}

static int bl808_adc_convert(struct bl808_adc *priv, unsigned int in, u32 config2)
{
	u32 val, sum = 0;
	unsigned int i;
	int ret = 0;

	config2 |= FIELD_PREP(BL808_ADC_CONFIG2_DLY_SEL, 2) |
		   FIELD_PREP(BL808_ADC_CONFIG2_PGA1_GAIN, 1) |
		   FIELD_PREP(BL808_ADC_CONFIG2_PGA2_GAIN, 1) |
		   FIELD_PREP(BL808_ADC_CONFIG2_PGA_OS_CAL, 8) |
		   FIELD_PREP(BL808_ADC_CONFIG2_PGA_VCM, 1) |
		   BL808_ADC_CONFIG2_PGA_EN;
	writel(config2, priv->aon + BL808_ADC_CONFIG2);

	bl808_adc_update(priv->aon + BL808_ADC_CMD,
			 BL808_ADC_CMD_POS_SEL | BL808_ADC_CMD_NEG_SEL |
			 BL808_ADC_CMD_CONV_START,
			 FIELD_PREP(BL808_ADC_CMD_POS_SEL, in) |
			 FIELD_PREP(BL808_ADC_CMD_NEG_SEL, BL808_ADC_IN_GND));
	fsleep(100);

	bl808_adc_clear_fifo(priv);
	bl808_adc_update(priv->aon + BL808_ADC_CMD, 0, BL808_ADC_CMD_CONV_START);

	/* The first conversions are not settled yet */
	for (i = 0; i < BL808_ADC_DISCARD + BL808_ADC_SAMPLES; i++) {
		ret = readl_poll_timeout(priv->gpip + BL808_GPIP_CONFIG, val,
					 val & BL808_GPIP_FIFO_COUNT, 10,
					 BL808_ADC_TIMEOUT_US);
		if (ret)
			break;

		val = readl(priv->gpip + BL808_GPIP_RDATA);
		if (FIELD_GET(BL808_GPIP_RDATA_POS, val) != in) {
			ret = -EIO;
			break;
		}

		if (i >= BL808_ADC_DISCARD)
			sum += FIELD_GET(BL808_GPIP_RDATA_VALUE, val);
	}

	bl808_adc_update(priv->aon + BL808_ADC_CMD, BL808_ADC_CMD_CONV_START, 0);

	return ret ?: DIV_ROUND_CLOSEST(sum, BL808_ADC_SAMPLES);
}

static int bl808_adc_read_raw_value(struct bl808_adc *priv, unsigned int in)
{
	u32 config2;
	int v0, v1;

	guard(mutex)(&priv->lock);

	switch (in) {
	case BL808_ADC_IN_TSEN:
		/* Difference of the diode voltage at two currents */
		config2 = FIELD_PREP(BL808_ADC_CONFIG2_CHOP_MODE,
				     BL808_ADC_CHOP_VREF) |
			  BL808_ADC_CONFIG2_TS_EN | BL808_ADC_CONFIG2_VREF_2V;
		v0 = bl808_adc_convert(priv, in, config2);
		if (v0 < 0)
			return v0;

		v1 = bl808_adc_convert(priv, in,
				       config2 | BL808_ADC_CONFIG2_TSVBE_LOW);
		if (v1 < 0)
			return v1;

		return abs(v1 - v0);
	case BL808_ADC_IN_VBAT:
		config2 = FIELD_PREP(BL808_ADC_CONFIG2_CHOP_MODE,
				     BL808_ADC_CHOP_VREF_PGA) |
			  BL808_ADC_CONFIG2_VBAT_EN | BL808_ADC_CONFIG2_VREF_2V;
		return bl808_adc_convert(priv, in, config2);
	default:
		config2 = FIELD_PREP(BL808_ADC_CONFIG2_CHOP_MODE,
				     BL808_ADC_CHOP_VREF_PGA);
		return bl808_adc_convert(priv, in, config2);
	}
}

static int bl808_adc_read_raw(struct iio_dev *indio_dev,
			      const struct iio_chan_spec *chan, int *val,
			      int *val2, long mask)
{
	struct bl808_adc *priv = iio_priv(indio_dev);
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		ret = bl808_adc_read_raw_value(priv, chan->address);
		if (ret < 0)
			return ret;
		*val = ret;
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_OFFSET:
		*val = -priv->tsen_offset;
		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		if (chan->type == IIO_TEMP) {
			/* 7.753 per degree */
			*val = 1000 * 1000;
			*val2 = 7753;
			return IIO_VAL_FRACTIONAL;
		}

		/* Half of VDD33 is measured with the 2 V reference */
		*val = chan->address == BL808_ADC_IN_VBAT ? 2 * 2000 : 3200;
		*val *= BL808_GAIN_ONE;
		*val2 = 65536 * priv->gain;
		return IIO_VAL_FRACTIONAL;
	default:
		return -EINVAL;
	}
}

static const struct iio_info bl808_adc_info = {
	.read_raw = bl808_adc_read_raw,
};

static int bl808_adc_read_trim(struct device *dev, struct bl808_adc *priv)
{
	u32 trim, val;
	int ret;

	priv->gain = BL808_GAIN_ONE;
	priv->tsen_offset = BL808_TSEN_OFFSET_DEFAULT;

	ret = nvmem_cell_read_u32(dev, "calibration", &trim);
	if (ret == -ENOENT || ret == -EOPNOTSUPP)
		return 0;
	if (ret)
		return dev_err_probe(dev, ret, "failed to read calibration\n");

	val = FIELD_GET(BL808_TRIM_GAIN, trim);
	if ((trim & BL808_TRIM_GAIN_EN) &&
	    FIELD_GET(BL808_TRIM_GAIN_PARITY, trim) == hweight32(val) % 2)
		priv->gain = BL808_GAIN_ONE - sign_extend32(val, 11);

	val = FIELD_GET(BL808_TRIM_TSEN, trim);
	if ((trim & BL808_TRIM_TSEN_EN) &&
	    FIELD_GET(BL808_TRIM_TSEN_PARITY, trim) == hweight32(val) % 2)
		priv->tsen_offset = val;

	return 0;
}

static void bl808_adc_disable(void *data)
{
	struct bl808_adc *priv = data;

	bl808_adc_update(priv->aon + BL808_ADC_CMD,
			 BL808_ADC_CMD_CONV_START | BL808_ADC_CMD_GLOBAL_EN, 0);
}

static void bl808_adc_enable(struct bl808_adc *priv)
{
	u32 val;

	bl808_adc_update(priv->aon + BL808_ADC_CMD, BL808_ADC_CMD_GLOBAL_EN, 0);
	bl808_adc_update(priv->aon + BL808_ADC_CMD, 0, BL808_ADC_CMD_GLOBAL_EN);
	bl808_adc_update(priv->aon + BL808_ADC_CMD, 0, BL808_ADC_CMD_SOFT_RST);
	udelay(1);
	bl808_adc_update(priv->aon + BL808_ADC_CMD, BL808_ADC_CMD_SOFT_RST, 0);

	/* 1.82 V and 1.1 V for the internal supplies */
	val = FIELD_PREP(BL808_ADC_CONFIG1_V18_SEL, 2) |
	      FIELD_PREP(BL808_ADC_CONFIG1_V11_SEL, 1) |
	      FIELD_PREP(BL808_ADC_CONFIG1_CLK_DIV, BL808_ADC_CLK_DIV_32) |
	      FIELD_PREP(BL808_ADC_CONFIG1_RES_SEL, BL808_ADC_RES_16BIT) |
	      BL808_ADC_CONFIG1_CONT_CONV;
	writel(val, priv->aon + BL808_ADC_CONFIG1);

	bl808_adc_update(priv->aon + BL808_ADC_CMD, 0,
			 BL808_ADC_CMD_MIC2_DIFF | BL808_ADC_CMD_NEG_GND);

	/* The FIFO is polled, so mask all the interrupts */
	bl808_adc_update(priv->aon + BL808_ADC_ISR, 0,
			 BL808_ADC_ISR_POS_SATUR_MASK |
			 BL808_ADC_ISR_NEG_SATUR_MASK);
	bl808_adc_update(priv->gpip + BL808_GPIP_CONFIG,
			 BL808_GPIP_FIFO_THL | BL808_GPIP_DMA_EN,
			 BL808_GPIP_UNDERRUN_MASK | BL808_GPIP_OVERRUN_MASK |
			 BL808_GPIP_RDY_MASK);
}

static int bl808_adc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct iio_dev *indio_dev;
	struct bl808_adc *priv;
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

	priv->aon = devm_platform_ioremap_resource_byname(pdev, "aon");
	if (IS_ERR(priv->aon))
		return PTR_ERR(priv->aon);

	ret = bl808_adc_read_trim(dev, priv);
	if (ret)
		return ret;

	clk = devm_clk_get_enabled(dev, "bus");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get bus clock\n");

	clk = devm_clk_get_optional_enabled_with_rate(dev, "adc",
						      BL808_ADC_MAX_RATE);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get ADC clock\n");

	/* The DAC has the same one */
	rst = devm_reset_control_get_shared_deasserted(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "failed to get reset\n");

	bl808_adc_enable(priv);
	ret = devm_add_action_or_reset(dev, bl808_adc_disable, priv);
	if (ret)
		return ret;

	indio_dev->name = "bl808-adc";
	indio_dev->info = &bl808_adc_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = bl808_adc_channels;
	indio_dev->num_channels = ARRAY_SIZE(bl808_adc_channels);

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id bl808_adc_of_match[] = {
	{ .compatible = "bflb,bl808-adc" },
	{ }
};
MODULE_DEVICE_TABLE(of, bl808_adc_of_match);

static struct platform_driver bl808_adc_driver = {
	.probe = bl808_adc_probe,
	.driver = {
		.name = "bl808-adc",
		.of_match_table = bl808_adc_of_match,
	},
};
module_platform_driver(bl808_adc_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Bouffalo Lab BL808 ADC driver");
MODULE_LICENSE("GPL");
