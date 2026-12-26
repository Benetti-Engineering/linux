// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Espressif ESP32-S31 SAR ADC
 *
 * Copyright (C) 2026 Benetti Engineering sas
 * Author: Giulio Benetti <giulio.benetti@benettiengineering.com>
 *
 * The SoC has two SAR ADC units behind one digital controller. This driver
 * does polled one-shot conversions on the eight inputs of SAR ADC1
 * (GPIO42-GPIO49); SAR ADC2, the scan/DMA mode, the threshold monitors and
 * the differential mode are not supported.
 *
 * The register sequence follows the one-shot path of ESP-IDF (adc_ll.h and
 * adc_oneshot_hal.c). The registers have no public description, so what is
 * not spelled out there is left at its reset value.
 *
 * The converter is differential, with a raw code of 0 to 4393 for -2 V to
 * +2 V between the positive and the negative input and no programmable
 * attenuation. In single-ended mode the odd channels are positive inputs and
 * the even ones negative inputs, so 0 V to 2 V reads about 2196 to 4393 on an
 * odd channel and about 2196 to 0 on an even one. The raw value is the
 * hardware code, and the scale of the even channels is negative.
 *
 * Scale and offset are the nominal ones: ESP-IDF has no eFuse calibration
 * scheme for this chip yet, so readings are uncalibrated.
 */

#include <linux/array_size.h>
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/iio/iio.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/reset.h>

/* Control of SAR ADC1; CTRL1 at 0x004 is the same for SAR ADC2. */
#define ESP32S31_ADC_CTRL0			0x000
#define ESP32S31_ADC_SAR_TRIGGER_STOP		BIT(0)
#define ESP32S31_ADC_SAR_TRIGGER_START		BIT(1)
#define ESP32S31_ADC_SAR_TRIGGER_MODE		GENMASK(3, 2)
#define ESP32S31_ADC_SAR_PATT_LEN		GENMASK(17, 14)
#define ESP32S31_ADC_SAR_PATT_P_CLEAR		BIT(22)
#define ESP32S31_ADC_SAR_PATT_TYPE		BIT(23)
#define ESP32S31_ADC_SAR_CONTINUE_MODE_EN	BIT(25)
#define ESP32S31_ADC_XPD_SAR_FORCE		GENMASK(27, 26)

#define ESP32S31_ADC_TRIGGER_MODE_OFF		0
#define ESP32S31_ADC_TRIGGER_MODE_SW		2

/* 0 and 1 leave the power to the controller's state machine, 2 forces it off. */
#define ESP32S31_ADC_XPD_FSM			0
#define ESP32S31_ADC_XPD_FORCE_ON		3

#define ESP32S31_ADC_CTRL2			0x008
#define ESP32S31_ADC_TIMER_EN			BIT(24)

/*
 * Pattern table of SAR ADC1: four 6-bit entries per register, the first one
 * in the top bits. An entry is the channel in its upper four bits and the
 * conversion mode in the lower two, 0 being single-ended.
 */
#define ESP32S31_ADC_SAR1_PATT_TAB1		0x01c
#define ESP32S31_ADC_PATT_TAB_CH0		GENMASK(23, 20)

/* Conversion result of SAR ADC1: the channel in bits 21:17, then the code. */
#define ESP32S31_ADC_SAR1_DATA_STATUS		0x040
#define ESP32S31_ADC_SAR_DATA			GENMASK(16, 0)

#define ESP32S31_ADC_INT_ENA			0x064
#define ESP32S31_ADC_INT_RAW			0x068
#define ESP32S31_ADC_INT_CLR			0x070
#define ESP32S31_ADC_SAR1_DONE_INT		BIT(31)

#define ESP32S31_ADC_REF_CONTROL		0x078
#define ESP32S31_ADC_RTC_REF_DELAY		BIT(29)
#define ESP32S31_ADC_RTC_PRE_CHARGE		BIT(30)
#define ESP32S31_ADC_RTC_XPD_REFGEN		BIT(31)

#define ESP32S31_ADC_CTRL_DATE			0x3fc
#define ESP32S31_ADC_CLK_EN			BIT(31)

/* In the PMU: power and reset of the configuration bus of the analog part. */
#define ESP32S31_PMU_ANA_PERI_PWR_CTRL		0x208
#define ESP32S31_PMU_XPD_PERIF_I2C		BIT(30)
#define ESP32S31_PMU_RSTB_PERIF_I2C		BIT(31)

/*
 * ESP-IDF clocks the controller with the 40 MHz crystal divided by 5. The
 * software trigger is a pulse in the bus clock domain, which the controller
 * may miss when its own clock is much slower than the bus one.
 */
#define ESP32S31_ADC_CLK_HZ			8000000

/*
 * Nominal transfer function, from ESP-IDF: the code is the sum of 17
 * non-binary weighted comparator bits and goes from 0 to 4393 for -2 V to
 * +2 V, and a grounded single-ended input reads 2196.
 */
#define ESP32S31_ADC_RAW_MAX			4393
#define ESP32S31_ADC_RAW_ZERO			2196
#define ESP32S31_ADC_SPAN_MV			4000

#define ESP32S31_ADC_POLL_US			20
#define ESP32S31_ADC_TIMEOUT_US			10000

struct esp32s31_adc {
	void __iomem *base;
	struct reset_control *rst;
	/* Serialises the conversions, which share the pattern table. */
	struct mutex lock;
};

#define ESP32S31_ADC_CHANNEL(_ch) {					\
	.type = IIO_VOLTAGE,						\
	.indexed = 1,							\
	.channel = (_ch),						\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |			\
			      BIT(IIO_CHAN_INFO_SCALE),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_OFFSET),		\
}

static const struct iio_chan_spec esp32s31_adc_channels[] = {
	ESP32S31_ADC_CHANNEL(0),
	ESP32S31_ADC_CHANNEL(1),
	ESP32S31_ADC_CHANNEL(2),
	ESP32S31_ADC_CHANNEL(3),
	ESP32S31_ADC_CHANNEL(4),
	ESP32S31_ADC_CHANNEL(5),
	ESP32S31_ADC_CHANNEL(6),
	ESP32S31_ADC_CHANNEL(7),
};

static void esp32s31_adc_update(struct esp32s31_adc *adc, unsigned int reg,
				u32 mask, u32 val)
{
	u32 tmp;

	tmp = readl(adc->base + reg);
	tmp &= ~mask;
	tmp |= val;
	writel(tmp, adc->base + reg);
}

static int esp32s31_adc_convert(struct esp32s31_adc *adc, unsigned int channel,
				int *val)
{
	u32 ctrl, status;
	int ret;

	guard(mutex)(&adc->lock);

	/* A table of one entry, restarted from its first entry. */
	writel(FIELD_PREP(ESP32S31_ADC_PATT_TAB_CH0, channel),
	       adc->base + ESP32S31_ADC_SAR1_PATT_TAB1);

	ctrl = readl(adc->base + ESP32S31_ADC_CTRL0);
	ctrl &= ~(ESP32S31_ADC_SAR_PATT_LEN |
		  ESP32S31_ADC_SAR_CONTINUE_MODE_EN |
		  ESP32S31_ADC_SAR_TRIGGER_MODE);
	ctrl |= ESP32S31_ADC_SAR_PATT_TYPE |
		FIELD_PREP(ESP32S31_ADC_SAR_TRIGGER_MODE,
			   ESP32S31_ADC_TRIGGER_MODE_SW);

	writel(ctrl, adc->base + ESP32S31_ADC_CTRL0);

	/* Pattern pointer clear, stop and start are write-to-trigger bits. */
	writel(ctrl | ESP32S31_ADC_SAR_PATT_P_CLEAR,
	       adc->base + ESP32S31_ADC_CTRL0);
	writel(ESP32S31_ADC_SAR1_DONE_INT, adc->base + ESP32S31_ADC_INT_CLR);
	writel(ctrl | ESP32S31_ADC_SAR_TRIGGER_STOP,
	       adc->base + ESP32S31_ADC_CTRL0);
	writel(ctrl | ESP32S31_ADC_SAR_TRIGGER_START,
	       adc->base + ESP32S31_ADC_CTRL0);

	ret = readl_poll_timeout(adc->base + ESP32S31_ADC_INT_RAW, status,
				 status & ESP32S31_ADC_SAR1_DONE_INT,
				 ESP32S31_ADC_POLL_US, ESP32S31_ADC_TIMEOUT_US);
	if (!ret)
		*val = FIELD_GET(ESP32S31_ADC_SAR_DATA,
				 readl(adc->base +
				       ESP32S31_ADC_SAR1_DATA_STATUS));

	ctrl &= ~ESP32S31_ADC_SAR_TRIGGER_MODE;
	ctrl |= FIELD_PREP(ESP32S31_ADC_SAR_TRIGGER_MODE,
			   ESP32S31_ADC_TRIGGER_MODE_OFF);
	writel(ctrl, adc->base + ESP32S31_ADC_CTRL0);

	return ret;
}

static int esp32s31_adc_read_raw(struct iio_dev *indio_dev,
				 struct iio_chan_spec const *chan,
				 int *val, int *val2, long mask)
{
	struct esp32s31_adc *adc = iio_priv(indio_dev);
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		ret = esp32s31_adc_convert(adc, chan->channel, val);
		if (ret)
			return ret;

		return IIO_VAL_INT;
	case IIO_CHAN_INFO_OFFSET:
		*val = -ESP32S31_ADC_RAW_ZERO;

		return IIO_VAL_INT;
	case IIO_CHAN_INFO_SCALE:
		/* Nominal, in mV. Even channels are negative inputs. */
		*val = chan->channel & 1 ? ESP32S31_ADC_SPAN_MV :
					   -ESP32S31_ADC_SPAN_MV;
		*val2 = ESP32S31_ADC_RAW_MAX;

		return IIO_VAL_FRACTIONAL;
	default:
		return -EINVAL;
	}
}

static const struct iio_info esp32s31_adc_info = {
	.read_raw = esp32s31_adc_read_raw,
};

/*
 * ESP-IDF enables the configuration bus of the analog part (regi2c) before it
 * powers the ADC, although its one-shot path does not write to that bus. The
 * bus is shared with the temperature sensor, so leave it alone when it is
 * already out of reset and never switch it off again.
 */
static int esp32s31_adc_enable_regi2c(struct regmap *pmu)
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

static void esp32s31_adc_power_down(void *data)
{
	struct esp32s31_adc *adc = data;

	esp32s31_adc_update(adc, ESP32S31_ADC_CTRL0,
			    ESP32S31_ADC_SAR_TRIGGER_MODE |
			    ESP32S31_ADC_XPD_SAR_FORCE,
			    FIELD_PREP(ESP32S31_ADC_SAR_TRIGGER_MODE,
				       ESP32S31_ADC_TRIGGER_MODE_OFF) |
			    FIELD_PREP(ESP32S31_ADC_XPD_SAR_FORCE,
				       ESP32S31_ADC_XPD_FSM));
	esp32s31_adc_update(adc, ESP32S31_ADC_CTRL_DATE, ESP32S31_ADC_CLK_EN, 0);

	reset_control_assert(adc->rst);
}

static int esp32s31_adc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct iio_dev *indio_dev;
	struct esp32s31_adc *adc;
	struct regmap *pmu;
	struct clk *clk;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*adc));
	if (!indio_dev)
		return -ENOMEM;

	adc = iio_priv(indio_dev);

	ret = devm_mutex_init(dev, &adc->lock);
	if (ret)
		return ret;

	adc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(adc->base))
		return PTR_ERR(adc->base);

	pmu = syscon_regmap_lookup_by_phandle(dev->of_node, "esp,pmu");
	if (IS_ERR(pmu))
		return dev_err_probe(dev, PTR_ERR(pmu),
				     "failed to get pmu regmap\n");

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "failed to get clock\n");

	ret = clk_set_rate(clk, ESP32S31_ADC_CLK_HZ);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set clock rate\n");

	adc->rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(adc->rst))
		return dev_err_probe(dev, PTR_ERR(adc->rst),
				     "failed to get reset\n");

	/* This reset controller has no .reset callback. */
	ret = reset_control_assert(adc->rst);
	if (ret)
		return dev_err_probe(dev, ret, "failed to assert reset\n");

	ret = reset_control_deassert(adc->rst);
	if (ret)
		return dev_err_probe(dev, ret, "failed to deassert reset\n");

	/* The clock of the controller's own logic, gated in its own window. */
	esp32s31_adc_update(adc, ESP32S31_ADC_CTRL_DATE, 0, ESP32S31_ADC_CLK_EN);

	ret = devm_add_action_or_reset(dev, esp32s31_adc_power_down, adc);
	if (ret)
		return ret;

	ret = esp32s31_adc_enable_regi2c(pmu);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to enable the analog bus\n");

	/* Polled: no interrupt, and no conversions from the scan timer. */
	writel(0, adc->base + ESP32S31_ADC_INT_ENA);
	esp32s31_adc_update(adc, ESP32S31_ADC_CTRL2, ESP32S31_ADC_TIMER_EN, 0);

	/* Reference generator and SAR ADC1 on for as long as the driver is bound. */
	esp32s31_adc_update(adc, ESP32S31_ADC_REF_CONTROL, 0,
			    ESP32S31_ADC_RTC_XPD_REFGEN |
			    ESP32S31_ADC_RTC_PRE_CHARGE |
			    ESP32S31_ADC_RTC_REF_DELAY);
	esp32s31_adc_update(adc, ESP32S31_ADC_CTRL0, ESP32S31_ADC_XPD_SAR_FORCE,
			    FIELD_PREP(ESP32S31_ADC_XPD_SAR_FORCE,
				       ESP32S31_ADC_XPD_FORCE_ON));

	/*
	 * ESP-IDF gives no settling time for the reference; it can convert
	 * right after power up, so this margin is only a precaution.
	 */
	usleep_range(1000, 2000);

	indio_dev->name = "esp32s31-adc";
	indio_dev->info = &esp32s31_adc_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = esp32s31_adc_channels;
	indio_dev->num_channels = ARRAY_SIZE(esp32s31_adc_channels);

	return devm_iio_device_register(dev, indio_dev);
}

static const struct of_device_id esp32s31_adc_of_match[] = {
	{ .compatible = "esp,esp32s31-adc" },
	{ }
};
MODULE_DEVICE_TABLE(of, esp32s31_adc_of_match);

static struct platform_driver esp32s31_adc_driver = {
	.probe = esp32s31_adc_probe,
	.driver = {
		.name = "esp32s31-adc",
		.of_match_table = esp32s31_adc_of_match,
	},
};
module_platform_driver(esp32s31_adc_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Espressif ESP32-S31 SAR ADC");
MODULE_LICENSE("GPL");
