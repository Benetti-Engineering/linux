// SPDX-License-Identifier: GPL-2.0-only
/*
 * Audio ADC of the Rockchip RV1126B
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 *
 * The block has one differential microphone input with a programmable gain
 * amplifier and sends I2S to the SAI2 controller inside of the SoC.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/hw_bitfield.h>
#include <linux/log2.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/tlv.h>

#define ADC_ADC0			0x0008
#define ADC_ADC0_PWD			BIT(0)
#define ADC_ADC0_DEM			GENMASK(3, 2)
#define ADC_ADC0_DEM_DWA		1
#define ADC_ADC2			0x0010
#define ADC_ADC2_CAPTRIM		GENMASK(2, 0)
#define ADC_ADC2_CAPTRIM_100		2
#define ADC_ADC2_CHOP_OFF		BIT(4)
#define ADC_PGA0			0x0014
#define ADC_PGA0_PWD			BIT(0)
#define ADC_PGA0_INPUT_DEC		GENMASK(2, 1)
#define ADC_PGA0_INPUT_DEC_4_34DB	1
#define ADC_PGA0_GAIN			GENMASK(7, 3)
#define ADC_PGA0_GAIN_SHIFT		3
#define ADC_PGA0_GAIN_DEFAULT		0x10
#define ADC_PGA1			0x0018
#define ADC_PGA1_CHOP_SEL		GENMASK(1, 0)
#define ADC_PGA1_CHOP_SEL_200K		1
#define ADC_PGA2			0x001c
#define ADC_PGA2_BUF_IB_SEL		GENMASK(2, 1)
#define ADC_PGA2_BUF_IB_SEL_167		3
#define ADC_PGA2_BUF_CHOP_SEL		GENMASK(4, 3)
#define ADC_PGA2_BUF_CHOP_SEL_400K	2
#define ADC_LDO				0x0020
#define ADC_LDO_VSEL			GENMASK(3, 2)
#define ADC_LDO_VSEL_1V65		3
#define ADC_LDO_IP_EN			BIT(7)
#define ADC_HK0				0x0024
#define ADC_HK0_VAG_BUF			BIT(2)
#define ADC_HK0_ADC_BUF			BIT(3)
#define ADC_HK1				0x0028
#define ADC_HK1_VREF_SEL		GENMASK(1, 0)
#define ADC_HK1_VREF_SEL_N10M		2
#define ADC_DIGEN_CLKE			0x002c
#define ADC_DIGEN_CLKE_SRT		GENMASK(2, 0)
#define ADC_DIGEN_CLKE_SRST		BIT(3)
#define ADC_DIGEN_CLKE_I2STX_EN		BIT(4)
#define ADC_DIGEN_CLKE_ADC_EN		BIT(5)
#define ADC_DIGEN_CLKE_I2STX_CKE	BIT(6)
#define ADC_DIGEN_CLKE_ADC_CKE		BIT(7)
#define ADC_VOLL			0x0030
#define ADC_AGC0			0x0034
#define ADC_AGC0_NG_MODE		BIT(1)
#define ADC_AGC0_BYPASS			BIT(3)
#define ADC_AGC8			0x0054
#define ADC_FILTER			0x0060
#define ADC_FILTER_CICCOMP_EN32		BIT(0)
#define ADC_FILTER_CICCOMP_EN64		BIT(1)
#define ADC_FILTER_CICCOMP_CF		GENMASK(3, 2)
#define ADC_FILTER_CICCOMP_CF_100	2
#define ADC_FILTER_HPF_EN_SHIFT		4
#define ADC_FILTER_HPF_CF		GENMASK(7, 6)
#define ADC_FILTER_HPF_CF_SHIFT		6
#define ADC_FILTER_HPF_CF_60HZ		1
#define ADC_I2S_CKM			0x0064
#define ADC_I2S_CKM_PROVIDER		BIT(0)
#define ADC_I2S_CKM_SCK_INV		BIT(1)
#define ADC_I2S_CKM_SCK_EN		BIT(2)
#define ADC_I2S_CKM_SCK_DIV		GENMASK(7, 4)
#define ADC_I2S_TSD			0x0068
#define ADC_I2S_TSD_LRCK_INV		BIT(0)
#define ADC_I2S_TSD_SCKD		GENMASK(2, 1)
#define ADC_I2S_TSD_SCKD_64		0
#define ADC_I2S_TSD_VDW			GENMASK(7, 3)
#define ADC_I2S_TXCMD			0x0070
#define ADC_I2S_TXCMD_CLEAR		BIT(6)
#define ADC_I2S_TXCMD_START		BIT(7)

/*
 * The two ADCs of the SoC feed the first two data inputs of SAI2 in place of
 * the pins. Which ADC feeds which input is not documented, so both selects are
 * set, and the I2S clocks of the ADCs are taken from SAI2.
 */
#define RV1126B_GRF_AUDIO_CON0		0x0040
#define RV1126B_GRF_ADC_SDI0_SEL	BIT(7)
#define RV1126B_GRF_ADC_SDI1_SEL	BIT(11)
#define RV1126B_PMU_GRF_SOC_CON0	0x30008
#define RV1126B_PMU_GRF_ADC_CLK_PINS	BIT(7)

#define ADC_SAMPLE_BITS			24

/* Time the analog part takes to settle after power on */
#define ADC_STABLE_MS			80

struct rv1126b_adc {
	struct device *dev;
	struct regmap *regmap;
	struct clk *mclk;
	struct clk *pclk;
	struct reset_control *rst;
	bool powered;
};

/* From -95.625 dB up to no attenuation in steps of 0.375 dB */
static const DECLARE_TLV_DB_MINMAX(rv1126b_adc_volume_tlv, -9563, 0);

static const char * const rv1126b_adc_hpf_cutoff_text[] = {
	"3.79Hz", "60Hz", "243Hz", "493Hz",
};

static SOC_ENUM_SINGLE_DECL(rv1126b_adc_hpf_cutoff_enum, ADC_FILTER,
			    ADC_FILTER_HPF_CF_SHIFT, rv1126b_adc_hpf_cutoff_text);

static const struct snd_kcontrol_new rv1126b_adc_controls[] = {
	SOC_SINGLE_TLV("ADC Capture Volume", ADC_VOLL, 0, 255, 0,
		       rv1126b_adc_volume_tlv),
	/* The gain of each step is not documented */
	SOC_SINGLE("Mic Capture Volume", ADC_PGA0, ADC_PGA0_GAIN_SHIFT, 31, 0),
	SOC_SINGLE("ADC HPF Capture Switch", ADC_FILTER, ADC_FILTER_HPF_EN_SHIFT,
		   1, 0),
	SOC_ENUM("ADC HPF Cutoff", rv1126b_adc_hpf_cutoff_enum),
};

static const struct snd_soc_dapm_widget rv1126b_adc_widgets[] = {
	SND_SOC_DAPM_INPUT("MIC"),
	SND_SOC_DAPM_ADC("ADC", NULL, SND_SOC_NOPM, 0, 0),
};

static const struct snd_soc_dapm_route rv1126b_adc_routes[] = {
	{ "ADC", NULL, "MIC" },
	{ "Capture", NULL, "ADC" },
};

static const struct snd_soc_component_driver rv1126b_adc_component = {
	.controls = rv1126b_adc_controls,
	.num_controls = ARRAY_SIZE(rv1126b_adc_controls),
	.dapm_widgets = rv1126b_adc_widgets,
	.num_dapm_widgets = ARRAY_SIZE(rv1126b_adc_widgets),
	.dapm_routes = rv1126b_adc_routes,
	.num_dapm_routes = ARRAY_SIZE(rv1126b_adc_routes),
	.endianness = 1,
};

static int rv1126b_adc_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct rv1126b_adc *adc = snd_soc_dai_get_drvdata(dai);
	unsigned int ckm = ADC_I2S_CKM_SCK_EN, tsd = 0;
	int ret;

	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_I2S)
		return -EINVAL;

	switch (fmt & SND_SOC_DAIFMT_INV_MASK) {
	case SND_SOC_DAIFMT_NB_NF:
		break;
	case SND_SOC_DAIFMT_NB_IF:
		tsd = ADC_I2S_TSD_LRCK_INV;
		break;
	case SND_SOC_DAIFMT_IB_NF:
		ckm |= ADC_I2S_CKM_SCK_INV;
		break;
	case SND_SOC_DAIFMT_IB_IF:
		ckm |= ADC_I2S_CKM_SCK_INV;
		tsd = ADC_I2S_TSD_LRCK_INV;
		break;
	default:
		return -EINVAL;
	}

	switch (fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) {
	case SND_SOC_DAIFMT_CBC_CFC:
		break;
	case SND_SOC_DAIFMT_CBP_CFP:
		ckm |= ADC_I2S_CKM_PROVIDER;
		break;
	default:
		return -EINVAL;
	}

	ret = pm_runtime_resume_and_get(adc->dev);
	if (ret)
		return ret;

	regmap_update_bits(adc->regmap, ADC_I2S_CKM,
			   ADC_I2S_CKM_PROVIDER | ADC_I2S_CKM_SCK_INV |
			   ADC_I2S_CKM_SCK_EN, ckm);
	regmap_update_bits(adc->regmap, ADC_I2S_TSD, ADC_I2S_TSD_LRCK_INV, tsd);
	pm_runtime_put(adc->dev);

	return 0;
}

static void rv1126b_adc_power_on(struct rv1126b_adc *adc)
{
	if (adc->powered)
		return;

	regmap_set_bits(adc->regmap, ADC_DIGEN_CLKE,
			ADC_DIGEN_CLKE_ADC_EN | ADC_DIGEN_CLKE_ADC_CKE);
	fsleep(10);

	regmap_update_bits(adc->regmap, ADC_I2S_TXCMD,
			   ADC_I2S_TXCMD_CLEAR | ADC_I2S_TXCMD_START,
			   ADC_I2S_TXCMD_START);
	regmap_set_bits(adc->regmap, ADC_DIGEN_CLKE,
			ADC_DIGEN_CLKE_I2STX_EN | ADC_DIGEN_CLKE_I2STX_CKE);

	regmap_set_bits(adc->regmap, ADC_LDO, ADC_LDO_IP_EN);
	regmap_clear_bits(adc->regmap, ADC_PGA0, ADC_PGA0_PWD);
	regmap_update_bits(adc->regmap, ADC_ADC0,
			   ADC_ADC0_PWD | ADC_ADC0_DEM,
			   FIELD_PREP(ADC_ADC0_DEM, ADC_ADC0_DEM_DWA));
	msleep(ADC_STABLE_MS);

	adc->powered = true;
}

static void rv1126b_adc_power_off(struct rv1126b_adc *adc)
{
	if (!adc->powered)
		return;

	regmap_update_bits(adc->regmap, ADC_I2S_TXCMD,
			   ADC_I2S_TXCMD_CLEAR | ADC_I2S_TXCMD_START,
			   ADC_I2S_TXCMD_CLEAR);
	regmap_clear_bits(adc->regmap, ADC_DIGEN_CLKE,
			  ADC_DIGEN_CLKE_I2STX_EN | ADC_DIGEN_CLKE_I2STX_CKE |
			  ADC_DIGEN_CLKE_ADC_EN | ADC_DIGEN_CLKE_ADC_CKE);

	regmap_set_bits(adc->regmap, ADC_PGA0, ADC_PGA0_PWD);
	regmap_set_bits(adc->regmap, ADC_ADC0, ADC_ADC0_PWD);
	regmap_clear_bits(adc->regmap, ADC_LDO, ADC_LDO_IP_EN);

	adc->powered = false;
}

static int rv1126b_adc_hw_params(struct snd_pcm_substream *substream,
				 struct snd_pcm_hw_params *params,
				 struct snd_soc_dai *dai)
{
	struct rv1126b_adc *adc = snd_soc_dai_get_drvdata(dai);
	unsigned int rate = params_rate(params);
	unsigned int base, mclk, filter;
	int ret;

	/* The ADC runs at 4096 times 8, 11.025 or 12 kHz for all the rates */
	if (!(rate % 12000))
		base = 12000;
	else if (!(rate % 11025))
		base = 11025;
	else if (!(rate % 8000))
		base = 8000;
	else
		return -EINVAL;
	mclk = base * 4096;

	ret = clk_set_rate(adc->mclk, mclk);
	if (ret) {
		dev_err(adc->dev, "failed to set mclk to %u Hz: %d\n", mclk, ret);
		return ret;
	}

	/* The compensation of the decimation filter depends on its ratio */
	switch (rate / base) {
	case 2:
		filter = FIELD_PREP(ADC_FILTER_CICCOMP_CF,
				    ADC_FILTER_CICCOMP_CF_100) |
			 ADC_FILTER_CICCOMP_EN64;
		break;
	case 4:
		filter = FIELD_PREP(ADC_FILTER_CICCOMP_CF,
				    ADC_FILTER_CICCOMP_CF_100) |
			 ADC_FILTER_CICCOMP_EN32;
		break;
	default:
		filter = 0;
		break;
	}
	regmap_update_bits(adc->regmap, ADC_FILTER,
			   ADC_FILTER_CICCOMP_CF | ADC_FILTER_CICCOMP_EN64 |
			   ADC_FILTER_CICCOMP_EN32, filter);

	/* Only used if the ADC provides the clocks */
	regmap_update_bits(adc->regmap, ADC_I2S_CKM, ADC_I2S_CKM_SCK_DIV,
			   FIELD_PREP(ADC_I2S_CKM_SCK_DIV,
				      mclk / (4 * 64 * rate) - 1));
	regmap_update_bits(adc->regmap, ADC_I2S_TSD,
			   ADC_I2S_TSD_SCKD | ADC_I2S_TSD_VDW,
			   FIELD_PREP(ADC_I2S_TSD_SCKD, ADC_I2S_TSD_SCKD_64) |
			   FIELD_PREP(ADC_I2S_TSD_VDW, ADC_SAMPLE_BITS - 1));
	regmap_update_bits(adc->regmap, ADC_DIGEN_CLKE, ADC_DIGEN_CLKE_SRT,
			   FIELD_PREP(ADC_DIGEN_CLKE_SRT, ilog2(rate / base)));

	rv1126b_adc_power_on(adc);

	return 0;
}

static int rv1126b_adc_hw_free(struct snd_pcm_substream *substream,
			       struct snd_soc_dai *dai)
{
	rv1126b_adc_power_off(snd_soc_dai_get_drvdata(dai));

	return 0;
}

static const struct snd_soc_dai_ops rv1126b_adc_dai_ops = {
	.set_fmt = rv1126b_adc_set_fmt,
	.hw_params = rv1126b_adc_hw_params,
	.hw_free = rv1126b_adc_hw_free,
};

static struct snd_soc_dai_driver rv1126b_adc_dai = {
	.name = "rv1126b-audio-adc",
	.capture = {
		.stream_name = "Capture",
		/* The frame always has two slots */
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_8000_48000 | SNDRV_PCM_RATE_12000 |
			 SNDRV_PCM_RATE_24000 | SNDRV_PCM_RATE_64000 |
			 SNDRV_PCM_RATE_88200 | SNDRV_PCM_RATE_96000 |
			 SNDRV_PCM_RATE_128000 | SNDRV_PCM_RATE_176400 |
			 SNDRV_PCM_RATE_192000,
		/*
		 * The transmitter sends 64 bit clocks per frame. The SAI only
		 * takes 32 with 16-bit samples, so leave them out.
		 */
		.formats = SNDRV_PCM_FMTBIT_S24_LE | SNDRV_PCM_FMTBIT_S32_LE,
		.sig_bits = ADC_SAMPLE_BITS,
	},
	.ops = &rv1126b_adc_dai_ops,
};

static bool rv1126b_adc_writeable_reg(struct device *dev, unsigned int reg)
{
	return reg <= ADC_AGC8 || reg >= ADC_FILTER;
}

static const struct regmap_config rv1126b_adc_regmap_config = {
	.reg_bits = 32,
	.reg_stride = 4,
	.val_bits = 32,
	.max_register = ADC_I2S_TXCMD,
	.writeable_reg = rv1126b_adc_writeable_reg,
	.cache_type = REGCACHE_MAPLE,
};

/* The settings of the analog part recommended for the SoC */
static const struct {
	unsigned int reg;
	unsigned int mask;
	unsigned int val;
} rv1126b_adc_init[] = {
	{ ADC_LDO, ADC_LDO_VSEL,
	  FIELD_PREP_CONST(ADC_LDO_VSEL, ADC_LDO_VSEL_1V65) },
	{ ADC_PGA1, ADC_PGA1_CHOP_SEL,
	  FIELD_PREP_CONST(ADC_PGA1_CHOP_SEL, ADC_PGA1_CHOP_SEL_200K) },
	{ ADC_HK0, ADC_HK0_VAG_BUF | ADC_HK0_ADC_BUF,
	  ADC_HK0_VAG_BUF | ADC_HK0_ADC_BUF },
	{ ADC_ADC2, ADC_ADC2_CHOP_OFF | ADC_ADC2_CAPTRIM,
	  ADC_ADC2_CHOP_OFF |
	  FIELD_PREP_CONST(ADC_ADC2_CAPTRIM, ADC_ADC2_CAPTRIM_100) },
	{ ADC_AGC0, ADC_AGC0_BYPASS | ADC_AGC0_NG_MODE,
	  ADC_AGC0_BYPASS | ADC_AGC0_NG_MODE },
	{ ADC_HK1, ADC_HK1_VREF_SEL,
	  FIELD_PREP_CONST(ADC_HK1_VREF_SEL, ADC_HK1_VREF_SEL_N10M) },
	{ ADC_PGA2, ADC_PGA2_BUF_IB_SEL | ADC_PGA2_BUF_CHOP_SEL,
	  FIELD_PREP_CONST(ADC_PGA2_BUF_IB_SEL, ADC_PGA2_BUF_IB_SEL_167) |
	  FIELD_PREP_CONST(ADC_PGA2_BUF_CHOP_SEL, ADC_PGA2_BUF_CHOP_SEL_400K) },
	{ ADC_PGA0, ADC_PGA0_INPUT_DEC | ADC_PGA0_GAIN,
	  FIELD_PREP_CONST(ADC_PGA0_INPUT_DEC, ADC_PGA0_INPUT_DEC_4_34DB) |
	  FIELD_PREP_CONST(ADC_PGA0_GAIN, ADC_PGA0_GAIN_DEFAULT) },
	{ ADC_FILTER, ADC_FILTER_HPF_CF,
	  FIELD_PREP_CONST(ADC_FILTER_HPF_CF, ADC_FILTER_HPF_CF_60HZ) },
};

static int rv1126b_adc_runtime_suspend(struct device *dev)
{
	struct rv1126b_adc *adc = dev_get_drvdata(dev);

	regcache_cache_only(adc->regmap, true);
	clk_disable_unprepare(adc->mclk);
	clk_disable_unprepare(adc->pclk);

	return 0;
}

static int rv1126b_adc_runtime_resume(struct device *dev)
{
	struct rv1126b_adc *adc = dev_get_drvdata(dev);
	int ret;

	ret = clk_prepare_enable(adc->pclk);
	if (ret)
		return ret;

	ret = clk_prepare_enable(adc->mclk);
	if (ret)
		goto err_pclk;

	reset_control_assert(adc->rst);
	udelay(5);
	reset_control_deassert(adc->rst);
	udelay(5);

	/* The bit clears itself, so keep it out of the cache */
	regcache_cache_only(adc->regmap, false);
	regcache_cache_bypass(adc->regmap, true);
	regmap_write(adc->regmap, ADC_DIGEN_CLKE, ADC_DIGEN_CLKE_SRST);
	regcache_cache_bypass(adc->regmap, false);
	fsleep(10);

	regcache_mark_dirty(adc->regmap);
	ret = regcache_sync(adc->regmap);
	if (ret)
		goto err_mclk;

	return 0;

err_mclk:
	regcache_cache_only(adc->regmap, true);
	clk_disable_unprepare(adc->mclk);
err_pclk:
	clk_disable_unprepare(adc->pclk);

	return ret;
}

static void rv1126b_adc_disconnect(void *data)
{
	regmap_write(data, RV1126B_GRF_AUDIO_CON0,
		     FIELD_PREP_WM16(RV1126B_GRF_ADC_SDI0_SEL, 0) |
		     FIELD_PREP_WM16(RV1126B_GRF_ADC_SDI1_SEL, 0));
}

static int rv1126b_adc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct rv1126b_adc *adc;
	struct regmap *grf;
	void __iomem *base;
	unsigned int i;
	int ret;

	adc = devm_kzalloc(dev, sizeof(*adc), GFP_KERNEL);
	if (!adc)
		return -ENOMEM;

	adc->dev = dev;
	platform_set_drvdata(pdev, adc);

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	adc->regmap = devm_regmap_init_mmio(dev, base, &rv1126b_adc_regmap_config);
	if (IS_ERR(adc->regmap))
		return dev_err_probe(dev, PTR_ERR(adc->regmap),
				     "failed to create the regmap\n");
	regcache_cache_only(adc->regmap, true);

	grf = syscon_regmap_lookup_by_phandle(dev->of_node, "rockchip,grf");
	if (IS_ERR(grf))
		return dev_err_probe(dev, PTR_ERR(grf), "failed to get the GRF\n");

	adc->mclk = devm_clk_get(dev, "mclk");
	if (IS_ERR(adc->mclk))
		return dev_err_probe(dev, PTR_ERR(adc->mclk),
				     "failed to get mclk\n");

	adc->pclk = devm_clk_get(dev, "pclk");
	if (IS_ERR(adc->pclk))
		return dev_err_probe(dev, PTR_ERR(adc->pclk),
				     "failed to get pclk\n");

	adc->rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(adc->rst))
		return dev_err_probe(dev, PTR_ERR(adc->rst),
				     "failed to get the reset\n");

	ret = regmap_write(grf, RV1126B_PMU_GRF_SOC_CON0,
			   FIELD_PREP_WM16(RV1126B_PMU_GRF_ADC_CLK_PINS, 0));
	if (ret)
		return ret;

	ret = regmap_write(grf, RV1126B_GRF_AUDIO_CON0,
			   FIELD_PREP_WM16(RV1126B_GRF_ADC_SDI0_SEL, 1) |
			   FIELD_PREP_WM16(RV1126B_GRF_ADC_SDI1_SEL, 1));
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, rv1126b_adc_disconnect, grf);
	if (ret)
		return ret;

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to resume\n");

	for (i = 0; i < ARRAY_SIZE(rv1126b_adc_init) && !ret; i++)
		ret = regmap_update_bits(adc->regmap, rv1126b_adc_init[i].reg,
					 rv1126b_adc_init[i].mask,
					 rv1126b_adc_init[i].val);
	pm_runtime_put(dev);
	if (ret)
		return ret;

	return devm_snd_soc_register_component(dev, &rv1126b_adc_component,
					       &rv1126b_adc_dai, 1);
}

static const struct dev_pm_ops rv1126b_adc_pm_ops = {
	RUNTIME_PM_OPS(rv1126b_adc_runtime_suspend, rv1126b_adc_runtime_resume,
		       NULL)
	SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
};

static const struct of_device_id rv1126b_adc_of_match[] = {
	{ .compatible = "rockchip,rv1126b-audio-adc" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, rv1126b_adc_of_match);

static struct platform_driver rv1126b_adc_driver = {
	.probe = rv1126b_adc_probe,
	.driver = {
		.name = "rv1126b-audio-adc",
		.of_match_table = rv1126b_adc_of_match,
		.pm = pm_ptr(&rv1126b_adc_pm_ops),
	},
};
module_platform_driver(rv1126b_adc_driver);

MODULE_DESCRIPTION("Rockchip RV1126B audio ADC driver");
MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_LICENSE("GPL");
