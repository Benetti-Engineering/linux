// SPDX-License-Identifier: GPL-2.0-only
/*
 * X-Powers AC107 two-channel audio ADC
 *
 * Only the clock consumer mode with the system clock taken from the MCLK
 * pin is supported: the PLL, the digital microphone input and the PDM
 * output are not.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>
#include <sound/tlv.h>

#define AC107_CHIP_AUDIO_RST		0x00
#define AC107_CHIP_AUDIO_RST_MAGIC		0x12
#define AC107_PWR_CTRL1			0x01
#define AC107_PWR_CTRL1_VREF_EN			7
#define AC107_PWR_CTRL1_VREF_FSU_DISABLE	BIT(5)
#define AC107_PWR_CTRL2			0x02
#define AC107_PWR_CTRL2_MICBIAS2_EN		6
#define AC107_PWR_CTRL2_MICBIAS1_EN		2
#define AC107_SYSCLK_CTRL		0x20
#define AC107_SYSCLK_CTRL_SRC			GENMASK(3, 2)
#define AC107_SYSCLK_CTRL_SRC_MCLK			0
#define AC107_SYSCLK_CTRL_EN			BIT(0)
#define AC107_MOD_CLK_EN		0x21
#define AC107_MOD_RST_CTRL		0x22
#define AC107_MOD_ADC_ANALOG			BIT(2)
#define AC107_MOD_ADC_DIGITAL			BIT(1)
#define AC107_MOD_I2S				BIT(0)
#define AC107_I2S_CTRL			0x30
#define AC107_I2S_CTRL_BCLK_IOEN		BIT(7)
#define AC107_I2S_CTRL_LRCK_IOEN		BIT(6)
#define AC107_I2S_CTRL_SDO_EN			BIT(4)
#define AC107_I2S_CTRL_TXEN			2
#define AC107_I2S_CTRL_GEN			0
#define AC107_I2S_BCLK_CTRL		0x31
#define AC107_I2S_BCLK_CTRL_EDGE_TRANSFER	BIT(5)
#define AC107_I2S_BCLK_CTRL_POLARITY		BIT(4)
#define AC107_I2S_LRCK_CTRL1		0x32
#define AC107_I2S_LRCK_CTRL1_POLARITY		BIT(4)
#define AC107_I2S_LRCK_CTRL1_PERIODH		GENMASK(1, 0)
#define AC107_I2S_LRCK_CTRL2		0x33
#define AC107_I2S_FMT_CTRL1		0x34
#define AC107_I2S_FMT_CTRL1_ENCD_SEL		BIT(6)
#define AC107_I2S_FMT_CTRL1_MODE		GENMASK(5, 4)
#define AC107_I2S_FMT_CTRL1_MODE_PCM			0
#define AC107_I2S_FMT_CTRL1_MODE_LEFT			1
#define AC107_I2S_FMT_CTRL1_MODE_RIGHT			2
#define AC107_I2S_FMT_CTRL1_TX_OFFSET		BIT(2)
#define AC107_I2S_FMT_CTRL1_TX_SLOT_HIZ		BIT(1)
#define AC107_I2S_FMT_CTRL1_TX_STATE		BIT(0)
#define AC107_I2S_FMT_CTRL2		0x35
#define AC107_I2S_FMT_CTRL2_SLOT_WIDTH		GENMASK(6, 4)
#define AC107_I2S_FMT_CTRL2_RESOLUTION		GENMASK(2, 0)
#define AC107_I2S_FMT_CTRL3		0x36
#define AC107_I2S_FMT_CTRL3_SEXT		GENMASK(6, 5)
#define AC107_I2S_FMT_CTRL3_SEXT_SIGN			1
#define AC107_I2S_FMT_CTRL3_SEXT_ZERO_AFTER		3
#define AC107_I2S_TX_CTRL1		0x38
#define AC107_I2S_TX_CTRL2		0x39
#define AC107_I2S_TX_CTRL3		0x3a
#define AC107_I2S_TX_CHMP_CTRL1		0x3c
#define AC107_I2S_TX_CHMP_CTRL2		0x3d
#define AC107_ADC_SPRC			0x60
#define AC107_ADC_DIG_EN		0x61
#define AC107_ADC_DIG_EN_DG			BIT(2)
#define AC107_ADC_DIG_EN_ADC2			BIT(1)
#define AC107_ADC_DIG_EN_ADC1			BIT(0)
#define AC107_HPF_EN			0x66
#define AC107_ADC1_DVOL_CTRL		0x70
#define AC107_ADC2_DVOL_CTRL		0x71
#define AC107_ANA_ADC1_CTRL3		0xa2
#define AC107_ANA_ADC1_CTRL5		0xa4
#define AC107_ANA_ADC2_CTRL3		0xa7
#define AC107_ANA_ADC2_CTRL5		0xa9
#define AC107_ANA_ADC_CTRL5_GLOBAL_EN		6
#define AC107_ADC_DITHER_CTRL		0xaa

/* The system clock is 256 times the highest sample rate of each family */
#define AC107_SYSCLK_48K		12288000
#define AC107_SYSCLK_44K1		11289600

static const char * const ac107_supplies[] = {
	"avcc", "dvcc", "vcc-dio",
};

struct ac107 {
	struct regmap *regmap;
	unsigned int sysclk;
	unsigned int fmt;
	unsigned int slots;
	unsigned int slot_width;
	struct snd_pcm_hw_constraint_list rates;
};

/* The value of the ADC_SPRC register is the index */
static const unsigned int ac107_rates[] = {
	8000, 11025, 12000, 16000, 22050, 24000, 32000, 44100, 48000,
};

static const unsigned int ac107_rates_48k[] = {
	8000, 12000, 16000, 24000, 32000, 48000,
};

static const unsigned int ac107_rates_44k1[] = {
	11025, 22050, 44100,
};

/* -6dB, then 0dB, then 3dB to 30dB in 1dB steps */
static const DECLARE_TLV_DB_RANGE(ac107_pga_gain_tlv,
	0, 0, TLV_DB_SCALE_ITEM(-600, 0, 0),
	1, 3, TLV_DB_SCALE_ITEM(0, 0, 0),
	4, 31, TLV_DB_SCALE_ITEM(300, 100, 0),
);

static const DECLARE_TLV_DB_SCALE(ac107_digital_vol_tlv, -12000, 75, 1);

static const struct snd_kcontrol_new ac107_controls[] = {
	SOC_SINGLE_TLV("ADC1 PGA Capture Volume", AC107_ANA_ADC1_CTRL3,
		       0, 0x1f, 0, ac107_pga_gain_tlv),
	SOC_SINGLE_TLV("ADC2 PGA Capture Volume", AC107_ANA_ADC2_CTRL3,
		       0, 0x1f, 0, ac107_pga_gain_tlv),
	SOC_SINGLE_TLV("ADC1 Digital Capture Volume", AC107_ADC1_DVOL_CTRL,
		       0, 0xff, 0, ac107_digital_vol_tlv),
	SOC_SINGLE_TLV("ADC2 Digital Capture Volume", AC107_ADC2_DVOL_CTRL,
		       0, 0xff, 0, ac107_digital_vol_tlv),
	SOC_SINGLE("ADC1 High Pass Filter Capture Switch", AC107_HPF_EN,
		   0, 1, 0),
	SOC_SINGLE("ADC2 High Pass Filter Capture Switch", AC107_HPF_EN,
		   1, 1, 0),
};

/*
 * Let the reference voltage ramp up with its fast start-up circuit, then
 * switch that off, like the vendor driver does.
 */
static int ac107_vref_event(struct snd_soc_dapm_widget *w,
			    struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component = snd_soc_dapm_to_component(w->dapm);

	switch (event) {
	case SND_SOC_DAPM_PRE_PMU:
		snd_soc_component_update_bits(component, AC107_PWR_CTRL1,
					      AC107_PWR_CTRL1_VREF_FSU_DISABLE,
					      0);
		break;
	case SND_SOC_DAPM_POST_PMU:
		msleep(100);
		snd_soc_component_update_bits(component, AC107_PWR_CTRL1,
					      AC107_PWR_CTRL1_VREF_FSU_DISABLE,
					      AC107_PWR_CTRL1_VREF_FSU_DISABLE);
		break;
	}

	return 0;
}

static const struct snd_soc_dapm_widget ac107_dapm_widgets[] = {
	SND_SOC_DAPM_INPUT("MIC1"),
	SND_SOC_DAPM_INPUT("MIC2"),

	SND_SOC_DAPM_SUPPLY("VREF", AC107_PWR_CTRL1,
			    AC107_PWR_CTRL1_VREF_EN, 0, ac107_vref_event,
			    SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMU),
	SND_SOC_DAPM_SUPPLY("MICBIAS1", AC107_PWR_CTRL2,
			    AC107_PWR_CTRL2_MICBIAS1_EN, 0, NULL, 0),
	SND_SOC_DAPM_SUPPLY("MICBIAS2", AC107_PWR_CTRL2,
			    AC107_PWR_CTRL2_MICBIAS2_EN, 0, NULL, 0),

	SND_SOC_DAPM_ADC("ADC1", NULL, AC107_ANA_ADC1_CTRL5,
			 AC107_ANA_ADC_CTRL5_GLOBAL_EN, 0),
	SND_SOC_DAPM_ADC("ADC2", NULL, AC107_ANA_ADC2_CTRL5,
			 AC107_ANA_ADC_CTRL5_GLOBAL_EN, 0),

	SND_SOC_DAPM_SUPPLY("I2S", AC107_I2S_CTRL, AC107_I2S_CTRL_GEN, 0,
			    NULL, 0),
	SND_SOC_DAPM_AIF_OUT("AIF", "Capture", 0, AC107_I2S_CTRL,
			     AC107_I2S_CTRL_TXEN, 0),
};

static const struct snd_soc_dapm_route ac107_dapm_routes[] = {
	{ "ADC1", NULL, "MIC1" },
	{ "ADC2", NULL, "MIC2" },
	{ "ADC1", NULL, "VREF" },
	{ "ADC2", NULL, "VREF" },
	{ "AIF", NULL, "ADC1" },
	{ "AIF", NULL, "ADC2" },
	{ "AIF", NULL, "I2S" },
};

static int ac107_set_sysclk(struct snd_soc_dai *dai, int clk_id,
			    unsigned int freq, int dir)
{
	struct ac107 *ac107 = snd_soc_component_get_drvdata(dai->component);

	switch (freq) {
	case 0:
		break;
	case AC107_SYSCLK_48K:
		ac107->rates.list = ac107_rates_48k;
		ac107->rates.count = ARRAY_SIZE(ac107_rates_48k);
		break;
	case AC107_SYSCLK_44K1:
		ac107->rates.list = ac107_rates_44k1;
		ac107->rates.count = ARRAY_SIZE(ac107_rates_44k1);
		break;
	default:
		return -EINVAL;
	}

	ac107->sysclk = freq;

	return 0;
}

static int ac107_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct snd_soc_component *component = dai->component;
	struct ac107 *ac107 = snd_soc_component_get_drvdata(component);
	unsigned int mode, offset, sext;
	unsigned int bclk = 0, lrck = 0;

	/* BCLK and LRCK are inputs */
	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_CBC_CFC)
		return -EINVAL;

	switch (fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_I2S:
		mode = AC107_I2S_FMT_CTRL1_MODE_LEFT;
		offset = 1;
		sext = AC107_I2S_FMT_CTRL3_SEXT_ZERO_AFTER;
		break;
	case SND_SOC_DAIFMT_RIGHT_J:
		mode = AC107_I2S_FMT_CTRL1_MODE_RIGHT;
		offset = 0;
		sext = AC107_I2S_FMT_CTRL3_SEXT_SIGN;
		break;
	case SND_SOC_DAIFMT_LEFT_J:
		mode = AC107_I2S_FMT_CTRL1_MODE_LEFT;
		offset = 0;
		sext = AC107_I2S_FMT_CTRL3_SEXT_ZERO_AFTER;
		break;
	case SND_SOC_DAIFMT_DSP_A:
		mode = AC107_I2S_FMT_CTRL1_MODE_PCM;
		offset = 1;
		sext = AC107_I2S_FMT_CTRL3_SEXT_ZERO_AFTER;
		break;
	case SND_SOC_DAIFMT_DSP_B:
		mode = AC107_I2S_FMT_CTRL1_MODE_PCM;
		offset = 0;
		sext = AC107_I2S_FMT_CTRL3_SEXT_ZERO_AFTER;
		break;
	default:
		return -EINVAL;
	}

	snd_soc_component_update_bits(component, AC107_I2S_CTRL,
				      AC107_I2S_CTRL_BCLK_IOEN |
				      AC107_I2S_CTRL_LRCK_IOEN, 0);
	snd_soc_component_update_bits(component, AC107_I2S_FMT_CTRL1,
				      AC107_I2S_FMT_CTRL1_MODE |
				      AC107_I2S_FMT_CTRL1_TX_OFFSET,
				      FIELD_PREP(AC107_I2S_FMT_CTRL1_MODE, mode) |
				      FIELD_PREP(AC107_I2S_FMT_CTRL1_TX_OFFSET,
						 offset));
	snd_soc_component_update_bits(component, AC107_I2S_FMT_CTRL3,
				      AC107_I2S_FMT_CTRL3_SEXT,
				      FIELD_PREP(AC107_I2S_FMT_CTRL3_SEXT, sext));

	switch (fmt & SND_SOC_DAIFMT_INV_MASK) {
	case SND_SOC_DAIFMT_NB_NF:
		break;
	case SND_SOC_DAIFMT_NB_IF:
		lrck = AC107_I2S_LRCK_CTRL1_POLARITY;
		break;
	case SND_SOC_DAIFMT_IB_NF:
		bclk = AC107_I2S_BCLK_CTRL_POLARITY;
		break;
	case SND_SOC_DAIFMT_IB_IF:
		bclk = AC107_I2S_BCLK_CTRL_POLARITY;
		lrck = AC107_I2S_LRCK_CTRL1_POLARITY;
		break;
	default:
		return -EINVAL;
	}

	snd_soc_component_update_bits(component, AC107_I2S_BCLK_CTRL,
				      AC107_I2S_BCLK_CTRL_POLARITY, bclk);
	snd_soc_component_update_bits(component, AC107_I2S_LRCK_CTRL1,
				      AC107_I2S_LRCK_CTRL1_POLARITY, lrck);

	ac107->fmt = fmt;

	return 0;
}

static int ac107_set_tdm_slot(struct snd_soc_dai *dai, unsigned int tx_mask,
			      unsigned int rx_mask, int slots, int slot_width)
{
	struct ac107 *ac107 = snd_soc_component_get_drvdata(dai->component);

	if (slots > 16)
		return -EINVAL;

	if (slot_width && (slot_width < 8 || slot_width > 32 || slot_width % 4))
		return -EINVAL;

	ac107->slots = slots;
	ac107->slot_width = slot_width;

	return 0;
}

static int ac107_startup(struct snd_pcm_substream *substream,
			 struct snd_soc_dai *dai)
{
	struct ac107 *ac107 = snd_soc_component_get_drvdata(dai->component);

	if (!ac107->sysclk)
		return 0;

	return snd_pcm_hw_constraint_list(substream->runtime, 0,
					  SNDRV_PCM_HW_PARAM_RATE,
					  &ac107->rates);
}

static int ac107_hw_params(struct snd_pcm_substream *substream,
			   struct snd_pcm_hw_params *params,
			   struct snd_soc_dai *dai)
{
	struct snd_soc_component *component = dai->component;
	struct ac107 *ac107 = snd_soc_component_get_drvdata(component);
	unsigned int channels = params_channels(params);
	unsigned int width = params_width(params);
	unsigned int slots, slot_width, period, rate;
	bool dsp;

	switch (ac107->fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_DSP_A:
	case SND_SOC_DAIFMT_DSP_B:
		dsp = true;
		break;
	default:
		dsp = false;
		break;
	}

	slot_width = ac107->slot_width ?: params_physical_width(params);
	slots = ac107->slots ?: (dsp ? channels : 2);
	if (channels > slots || width > slot_width)
		return -EINVAL;

	for (rate = 0; rate < ARRAY_SIZE(ac107_rates); rate++)
		if (ac107_rates[rate] == params_rate(params))
			break;
	if (rate == ARRAY_SIZE(ac107_rates))
		return -EINVAL;

	snd_soc_component_write(component, AC107_ADC_SPRC, rate);

	/*
	 * LRCK lasts one frame in the DSP modes. In the other modes it is
	 * high for half of the slots and low for the other half.
	 */
	if (dsp) {
		period = slots * slot_width;
	} else {
		if (slots % 2)
			return -EINVAL;

		period = slots / 2 * slot_width;
	}

	if (period > 1024)
		return -EINVAL;

	period--;
	snd_soc_component_update_bits(component, AC107_I2S_LRCK_CTRL1,
				      AC107_I2S_LRCK_CTRL1_PERIODH,
				      FIELD_PREP(AC107_I2S_LRCK_CTRL1_PERIODH,
						 period >> 8));
	snd_soc_component_write(component, AC107_I2S_LRCK_CTRL2, period & 0xff);

	snd_soc_component_write(component, AC107_I2S_FMT_CTRL2,
				FIELD_PREP(AC107_I2S_FMT_CTRL2_SLOT_WIDTH,
					   slot_width / 4 - 1) |
				FIELD_PREP(AC107_I2S_FMT_CTRL2_RESOLUTION,
					   width / 4 - 1));

	snd_soc_component_write(component, AC107_I2S_TX_CTRL1, channels - 1);
	snd_soc_component_write(component, AC107_I2S_TX_CTRL2,
				GENMASK(channels - 1, 0));
	snd_soc_component_write(component, AC107_I2S_TX_CTRL3, 0);

	return 0;
}

static const struct snd_soc_dai_ops ac107_dai_ops = {
	.set_sysclk	= ac107_set_sysclk,
	.set_fmt	= ac107_set_fmt,
	.set_tdm_slot	= ac107_set_tdm_slot,
	.startup	= ac107_startup,
	.hw_params	= ac107_hw_params,
};

static struct snd_soc_dai_driver ac107_dai = {
	.name = "ac107",
	.capture = {
		.stream_name = "Capture",
		.channels_min = 1,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_8000_48000 | SNDRV_PCM_RATE_12000 |
			 SNDRV_PCM_RATE_24000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE |
			   SNDRV_PCM_FMTBIT_S32_LE,
	},
	.ops = &ac107_dai_ops,
};

static int ac107_component_probe(struct snd_soc_component *component)
{
	unsigned int mods = AC107_MOD_ADC_ANALOG | AC107_MOD_ADC_DIGITAL |
			    AC107_MOD_I2S;

	/* System clock from MCLK */
	snd_soc_component_update_bits(component, AC107_SYSCLK_CTRL,
				      AC107_SYSCLK_CTRL_SRC |
				      AC107_SYSCLK_CTRL_EN,
				      FIELD_PREP(AC107_SYSCLK_CTRL_SRC,
						 AC107_SYSCLK_CTRL_SRC_MCLK) |
				      AC107_SYSCLK_CTRL_EN);
	snd_soc_component_write(component, AC107_MOD_CLK_EN, mods);
	snd_soc_component_write(component, AC107_MOD_RST_CTRL,
				AC107_MOD_ADC_DIGITAL | AC107_MOD_I2S);

	/*
	 * Data changes and is sampled on opposite BCLK edges. No encoding
	 * mode, and the data line is driven low outside of the slots in use.
	 */
	snd_soc_component_update_bits(component, AC107_I2S_BCLK_CTRL,
				      AC107_I2S_BCLK_CTRL_EDGE_TRANSFER, 0);
	snd_soc_component_update_bits(component, AC107_I2S_FMT_CTRL1,
				      AC107_I2S_FMT_CTRL1_ENCD_SEL |
				      AC107_I2S_FMT_CTRL1_TX_SLOT_HIZ |
				      AC107_I2S_FMT_CTRL1_TX_STATE,
				      AC107_I2S_FMT_CTRL1_TX_STATE);
	snd_soc_component_update_bits(component, AC107_I2S_CTRL,
				      AC107_I2S_CTRL_SDO_EN,
				      AC107_I2S_CTRL_SDO_EN);

	/* Odd slots carry ADC1, even slots ADC2 */
	snd_soc_component_write(component, AC107_I2S_TX_CHMP_CTRL1, 0xaa);
	snd_soc_component_write(component, AC107_I2S_TX_CHMP_CTRL2, 0xaa);

	snd_soc_component_write(component, AC107_ADC_DIG_EN,
				AC107_ADC_DIG_EN_DG | AC107_ADC_DIG_EN_ADC2 |
				AC107_ADC_DIG_EN_ADC1);
	snd_soc_component_write(component, AC107_HPF_EN, 0x03);

	return 0;
}

static const struct snd_soc_component_driver ac107_component = {
	.probe			= ac107_component_probe,
	.controls		= ac107_controls,
	.num_controls		= ARRAY_SIZE(ac107_controls),
	.dapm_widgets		= ac107_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(ac107_dapm_widgets),
	.dapm_routes		= ac107_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(ac107_dapm_routes),
	.endianness		= 1,
};

static const struct regmap_config ac107_regmap_config = {
	.reg_bits	= 8,
	.val_bits	= 8,
	.max_register	= AC107_ADC_DITHER_CTRL,
};

static int ac107_i2c_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct ac107 *ac107;
	int ret;

	ac107 = devm_kzalloc(dev, sizeof(*ac107), GFP_KERNEL);
	if (!ac107)
		return -ENOMEM;

	i2c_set_clientdata(i2c, ac107);

	ret = devm_regulator_bulk_get_enable(dev, ARRAY_SIZE(ac107_supplies),
					     ac107_supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable the supplies\n");

	ac107->regmap = devm_regmap_init_i2c(i2c, &ac107_regmap_config);
	if (IS_ERR(ac107->regmap))
		return PTR_ERR(ac107->regmap);

	/* Back to the reset values */
	ret = regmap_write(ac107->regmap, AC107_CHIP_AUDIO_RST,
			   AC107_CHIP_AUDIO_RST_MAGIC);
	if (ret)
		return dev_err_probe(dev, ret, "failed to reset the chip\n");

	return devm_snd_soc_register_component(dev, &ac107_component,
					       &ac107_dai, 1);
}

static const struct of_device_id ac107_of_match[] = {
	{ .compatible = "x-powers,ac107" },
	{ }
};
MODULE_DEVICE_TABLE(of, ac107_of_match);

static const struct i2c_device_id ac107_i2c_id[] = {
	{ "ac107" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ac107_i2c_id);

static struct i2c_driver ac107_i2c_driver = {
	.driver = {
		.name		= "ac107",
		.of_match_table	= ac107_of_match,
	},
	.probe		= ac107_i2c_probe,
	.id_table	= ac107_i2c_id,
};
module_i2c_driver(ac107_i2c_driver);

MODULE_DESCRIPTION("X-Powers AC107 audio ADC driver");
MODULE_LICENSE("GPL");
