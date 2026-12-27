// SPDX-License-Identifier: GPL-2.0-only
/*
 * Delta-sigma audio DAC of the Rockchip RV1126B
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 *
 * The block takes I2S from the SAI2 controller inside of the SoC and drives
 * one differential pair of pins for each channel with a delta-sigma bitstream.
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

#define DSM_DACVUCTL			0x0000
#define DSM_DACDIGEN			0x0008
#define DSM_DACDIGEN_DACEN_L0R1		BIT(0)
#define DSM_DACDIGEN_DAC_GLBEN		BIT(4)
#define DSM_DACCLKCTRL			0x000c
#define DSM_DACCLKCTRL_MODE_ATTENU	BIT(0)
#define DSM_DACCLKCTRL_SYNC_ENA		BIT(2)
#define DSM_DACCLKCTRL_CKE_BCLKRX	BIT(3)
#define DSM_DACCLKCTRL_I2SRX_CKE	BIT(4)
#define DSM_DACCLKCTRL_DAC_CKE		BIT(5)
#define DSM_DACINT_DIV			0x0014
#define DSM_DACSCLKRXINT_DIV		0x0020
#define DSM_DACSCLKRXINT_DIV_MASK	GENMASK(7, 0)
#define DSM_DACDSM_DIV			0x0024
#define DSM_DACDSM_CTRL			0x0028
#define DSM_DACDSM_CTRL_EN		BIT(3)
#define DSM_DACDSM_CTRL_MODE		GENMASK(5, 4)
#define DSM_DACDSM_CTRL_MODE_0		1
#define DSM_DACDSM_CTRL_CKE		BIT(6)
#define DSM_DACCFG1			0x0044
#define DSM_DACCFG1_SRT			GENMASK(4, 2)
#define DSM_DACVOLL0			0x0050
#define DSM_DACVOLR0			0x0060
#define DSM_DACHPF			0x00a8
#define DSM_DACHPF_EN_SHIFT		0
#define DSM_DACHPF_CUTOFF_SHIFT		4
#define DSM_I2S_RXCR0			0x010c
#define DSM_I2S_RXCR0_VDW		GENMASK(4, 0)
#define DSM_I2S_CKR0			0x0114
#define DSM_I2S_CKR0_RSD		GENMASK(3, 2)
#define DSM_I2S_CKR0_RSD_64		0
#define DSM_I2S_CKR1			0x0118
#define DSM_I2S_CKR1_LRCK_INV		BIT(1)
#define DSM_I2S_CKR1_SCLK_INV		BIT(2)
#define DSM_I2S_CKR1_CONSUMER		BIT(3)
#define DSM_I2S_XFER			0x011c
#define DSM_I2S_XFER_RXS		BIT(1)
#define DSM_I2S_CLR			0x0120
#define DSM_I2S_CLR_RXC			BIT(1)
#define DSM_VERSION			0x0140

/* Connects the block to SAI2 */
#define RV1126B_GRF_AUDIO_CON0		0x0040
#define RV1126B_GRF_DSM_SEL		BIT(15)

#define DSM_SAMPLE_BITS			24

/* The pins follow the bitstream if on, or are held at a fixed level */
#define RV1126B_IOC_DSM_CON		0x40ca0
#define RV1126B_IOC_DSM_PINS_ON		FIELD_PREP_WM16_CONST(GENMASK(15, 0), 0x0003)
#define RV1126B_IOC_DSM_PINS_OFF	FIELD_PREP_WM16_CONST(GENMASK(15, 0), 0xf990)

struct rv1126b_dsm {
	struct device *dev;
	struct regmap *regmap;
	struct regmap *ioc_grf;
	struct clk *mclk;
	struct clk *hclk;
	struct reset_control *rst;
};

/* From no attenuation down to -95.625 dB in steps of 0.375 dB */
static const DECLARE_TLV_DB_MINMAX(rv1126b_dsm_volume_tlv, -9563, 0);

static const char * const rv1126b_dsm_hpf_cutoff_text[] = {
	"80Hz", "100Hz", "120Hz", "140Hz",
};

static SOC_ENUM_SINGLE_DECL(rv1126b_dsm_hpf_cutoff_enum, DSM_DACHPF,
			    DSM_DACHPF_CUTOFF_SHIFT, rv1126b_dsm_hpf_cutoff_text);

static const struct snd_kcontrol_new rv1126b_dsm_controls[] = {
	SOC_DOUBLE_R_TLV("DAC Playback Volume", DSM_DACVOLL0, DSM_DACVOLR0, 0,
			 255, 1, rv1126b_dsm_volume_tlv),
	SOC_SINGLE("DAC HPF Playback Switch", DSM_DACHPF, DSM_DACHPF_EN_SHIFT,
		   1, 0),
	SOC_ENUM("DAC HPF Cutoff", rv1126b_dsm_hpf_cutoff_enum),
};

static const struct snd_soc_dapm_widget rv1126b_dsm_widgets[] = {
	SND_SOC_DAPM_DAC("DAC", NULL, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_OUTPUT("OUTL"),
	SND_SOC_DAPM_OUTPUT("OUTR"),
};

static const struct snd_soc_dapm_route rv1126b_dsm_routes[] = {
	{ "DAC", NULL, "Playback" },
	{ "OUTL", NULL, "DAC" },
	{ "OUTR", NULL, "DAC" },
};

static const struct snd_soc_component_driver rv1126b_dsm_component = {
	.controls = rv1126b_dsm_controls,
	.num_controls = ARRAY_SIZE(rv1126b_dsm_controls),
	.dapm_widgets = rv1126b_dsm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(rv1126b_dsm_widgets),
	.dapm_routes = rv1126b_dsm_routes,
	.num_dapm_routes = ARRAY_SIZE(rv1126b_dsm_routes),
	.endianness = 1,
};

static int rv1126b_dsm_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct rv1126b_dsm *dsm = snd_soc_dai_get_drvdata(dai);
	unsigned int val = 0;
	int ret;

	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_I2S)
		return -EINVAL;

	switch (fmt & SND_SOC_DAIFMT_INV_MASK) {
	case SND_SOC_DAIFMT_NB_NF:
		break;
	case SND_SOC_DAIFMT_NB_IF:
		val = DSM_I2S_CKR1_LRCK_INV;
		break;
	case SND_SOC_DAIFMT_IB_NF:
		val = DSM_I2S_CKR1_SCLK_INV;
		break;
	case SND_SOC_DAIFMT_IB_IF:
		val = DSM_I2S_CKR1_SCLK_INV | DSM_I2S_CKR1_LRCK_INV;
		break;
	default:
		return -EINVAL;
	}

	switch (fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) {
	case SND_SOC_DAIFMT_CBC_CFC:
		val |= DSM_I2S_CKR1_CONSUMER;
		break;
	case SND_SOC_DAIFMT_CBP_CFP:
		break;
	default:
		return -EINVAL;
	}

	ret = pm_runtime_resume_and_get(dsm->dev);
	if (ret)
		return ret;

	ret = regmap_update_bits(dsm->regmap, DSM_I2S_CKR1,
				 DSM_I2S_CKR1_LRCK_INV | DSM_I2S_CKR1_SCLK_INV |
				 DSM_I2S_CKR1_CONSUMER, val);
	pm_runtime_put(dsm->dev);

	return ret;
}

static int rv1126b_dsm_hw_params(struct snd_pcm_substream *substream,
				 struct snd_pcm_hw_params *params,
				 struct snd_soc_dai *dai)
{
	struct rv1126b_dsm *dsm = snd_soc_dai_get_drvdata(dai);
	unsigned int rate = params_rate(params);
	unsigned int base, mclk;
	int ret;

	/* The DAC runs at 1024 times 32, 44.1 or 48 kHz for all the rates */
	if (!(rate % 12000))
		base = 12000;
	else if (!(rate % 11025))
		base = 11025;
	else if (!(rate % 8000))
		base = 8000;
	else
		return -EINVAL;
	mclk = base * 4 * 1024;

	ret = clk_set_rate(dsm->mclk, mclk);
	if (ret) {
		dev_err(dsm->dev, "failed to set mclk to %u Hz: %d\n", mclk, ret);
		return ret;
	}

	regmap_update_bits(dsm->regmap, DSM_DACSCLKRXINT_DIV,
			   DSM_DACSCLKRXINT_DIV_MASK, mclk / (64 * rate) - 1);
	regmap_update_bits(dsm->regmap, DSM_I2S_CKR0, DSM_I2S_CKR0_RSD,
			   FIELD_PREP(DSM_I2S_CKR0_RSD, DSM_I2S_CKR0_RSD_64));
	regmap_update_bits(dsm->regmap, DSM_DACCFG1, DSM_DACCFG1_SRT,
			   FIELD_PREP(DSM_DACCFG1_SRT, ilog2(rate / base)));
	regmap_update_bits(dsm->regmap, DSM_I2S_RXCR0, DSM_I2S_RXCR0_VDW,
			   FIELD_PREP(DSM_I2S_RXCR0_VDW, DSM_SAMPLE_BITS - 1));

	return 0;
}

static int rv1126b_dsm_prepare(struct snd_pcm_substream *substream,
			       struct snd_soc_dai *dai)
{
	struct rv1126b_dsm *dsm = snd_soc_dai_get_drvdata(dai);
	const u32 clks = DSM_DACCLKCTRL_DAC_CKE | DSM_DACCLKCTRL_I2SRX_CKE |
			 DSM_DACCLKCTRL_CKE_BCLKRX | DSM_DACCLKCTRL_SYNC_ENA |
			 DSM_DACCLKCTRL_MODE_ATTENU;

	regmap_update_bits(dsm->regmap, DSM_DACCLKCTRL, clks, clks);
	regmap_set_bits(dsm->regmap, DSM_DACDSM_CTRL,
			DSM_DACDSM_CTRL_CKE | DSM_DACDSM_CTRL_EN);
	regmap_set_bits(dsm->regmap, DSM_I2S_XFER, DSM_I2S_XFER_RXS);
	regmap_set_bits(dsm->regmap, DSM_DACDIGEN,
			DSM_DACDIGEN_DAC_GLBEN | DSM_DACDIGEN_DACEN_L0R1);

	return 0;
}

static int rv1126b_dsm_hw_free(struct snd_pcm_substream *substream,
			       struct snd_soc_dai *dai)
{
	struct rv1126b_dsm *dsm = snd_soc_dai_get_drvdata(dai);

	regmap_clear_bits(dsm->regmap, DSM_DACDSM_CTRL,
			  DSM_DACDSM_CTRL_CKE | DSM_DACDSM_CTRL_EN);
	regmap_clear_bits(dsm->regmap, DSM_I2S_XFER, DSM_I2S_XFER_RXS);
	regmap_write(dsm->regmap, DSM_I2S_CLR, DSM_I2S_CLR_RXC);
	regmap_clear_bits(dsm->regmap, DSM_DACDIGEN,
			  DSM_DACDIGEN_DAC_GLBEN | DSM_DACDIGEN_DACEN_L0R1);

	return 0;
}

static int rv1126b_dsm_trigger(struct snd_pcm_substream *substream, int cmd,
			       struct snd_soc_dai *dai)
{
	struct rv1126b_dsm *dsm = snd_soc_dai_get_drvdata(dai);

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		return regmap_write(dsm->ioc_grf, RV1126B_IOC_DSM_CON,
				    RV1126B_IOC_DSM_PINS_ON);
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		/*
		 * Move both pins of a pair to the same level right away. This
		 * keeps the pop noise low when the data stops.
		 */
		return regmap_write(dsm->ioc_grf, RV1126B_IOC_DSM_CON,
				    RV1126B_IOC_DSM_PINS_OFF);
	default:
		return -EINVAL;
	}
}

static const struct snd_soc_dai_ops rv1126b_dsm_dai_ops = {
	.set_fmt = rv1126b_dsm_set_fmt,
	.hw_params = rv1126b_dsm_hw_params,
	.prepare = rv1126b_dsm_prepare,
	.hw_free = rv1126b_dsm_hw_free,
	.trigger = rv1126b_dsm_trigger,
};

static struct snd_soc_dai_driver rv1126b_dsm_dai = {
	.name = "rv1126b-dsm",
	.playback = {
		.stream_name = "Playback",
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_8000_48000 | SNDRV_PCM_RATE_12000 |
			 SNDRV_PCM_RATE_24000 | SNDRV_PCM_RATE_64000 |
			 SNDRV_PCM_RATE_88200 | SNDRV_PCM_RATE_96000 |
			 SNDRV_PCM_RATE_128000 | SNDRV_PCM_RATE_176400 |
			 SNDRV_PCM_RATE_192000,
		/*
		 * The receiver needs at least 64 bit clocks per frame. The SAI
		 * only sends 32 with 16-bit samples, so leave them out.
		 */
		.formats = SNDRV_PCM_FMTBIT_S24_LE | SNDRV_PCM_FMTBIT_S32_LE,
		.sig_bits = DSM_SAMPLE_BITS,
	},
	.ops = &rv1126b_dsm_dai_ops,
};

static bool rv1126b_dsm_volatile_reg(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case DSM_DACCLKCTRL:
	case DSM_I2S_CLR:
	case DSM_VERSION:
		return true;
	default:
		return false;
	}
}

static const struct reg_default rv1126b_dsm_reg_defaults[] = {
	{ DSM_DACVUCTL, 0x1 },
	{ DSM_DACDIGEN, 0x0 },
	{ DSM_DACINT_DIV, 0x7 },
	{ DSM_DACDSM_DIV, 0x3 },
	{ DSM_DACVOLL0, 0x0 },
	{ DSM_DACVOLR0, 0x0 },
	{ DSM_DACHPF, 0x0 },
};

static const struct regmap_config rv1126b_dsm_regmap_config = {
	.reg_bits = 32,
	.reg_stride = 4,
	.val_bits = 32,
	.max_register = DSM_VERSION,
	.volatile_reg = rv1126b_dsm_volatile_reg,
	.reg_defaults = rv1126b_dsm_reg_defaults,
	.num_reg_defaults = ARRAY_SIZE(rv1126b_dsm_reg_defaults),
	.cache_type = REGCACHE_MAPLE,
};

static int rv1126b_dsm_runtime_suspend(struct device *dev)
{
	struct rv1126b_dsm *dsm = dev_get_drvdata(dev);

	regcache_cache_only(dsm->regmap, true);
	clk_disable_unprepare(dsm->mclk);
	clk_disable_unprepare(dsm->hclk);

	return 0;
}

static int rv1126b_dsm_runtime_resume(struct device *dev)
{
	struct rv1126b_dsm *dsm = dev_get_drvdata(dev);
	int ret;

	ret = clk_prepare_enable(dsm->hclk);
	if (ret)
		return ret;

	ret = clk_prepare_enable(dsm->mclk);
	if (ret)
		goto err_hclk;

	reset_control_assert(dsm->rst);
	udelay(5);
	reset_control_deassert(dsm->rst);
	udelay(5);

	regcache_cache_only(dsm->regmap, false);
	regcache_mark_dirty(dsm->regmap);
	ret = regcache_sync(dsm->regmap);
	if (ret)
		goto err_mclk;

	return 0;

err_mclk:
	regcache_cache_only(dsm->regmap, true);
	clk_disable_unprepare(dsm->mclk);
err_hclk:
	clk_disable_unprepare(dsm->hclk);

	return ret;
}

static void rv1126b_dsm_disconnect(void *data)
{
	regmap_write(data, RV1126B_GRF_AUDIO_CON0,
		     FIELD_PREP_WM16(RV1126B_GRF_DSM_SEL, 0));
}

static int rv1126b_dsm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct rv1126b_dsm *dsm;
	struct regmap *grf;
	void __iomem *base;
	int ret;

	dsm = devm_kzalloc(dev, sizeof(*dsm), GFP_KERNEL);
	if (!dsm)
		return -ENOMEM;

	dsm->dev = dev;
	platform_set_drvdata(pdev, dsm);

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	dsm->regmap = devm_regmap_init_mmio(dev, base, &rv1126b_dsm_regmap_config);
	if (IS_ERR(dsm->regmap))
		return dev_err_probe(dev, PTR_ERR(dsm->regmap),
				     "failed to create the regmap\n");
	regcache_cache_only(dsm->regmap, true);

	grf = syscon_regmap_lookup_by_phandle(dev->of_node, "rockchip,grf");
	if (IS_ERR(grf))
		return dev_err_probe(dev, PTR_ERR(grf), "failed to get the GRF\n");

	dsm->ioc_grf = syscon_regmap_lookup_by_phandle(dev->of_node,
						       "rockchip,ioc-grf");
	if (IS_ERR(dsm->ioc_grf))
		return dev_err_probe(dev, PTR_ERR(dsm->ioc_grf),
				     "failed to get the IOC GRF\n");

	dsm->mclk = devm_clk_get(dev, "mclk");
	if (IS_ERR(dsm->mclk))
		return dev_err_probe(dev, PTR_ERR(dsm->mclk),
				     "failed to get mclk\n");

	dsm->hclk = devm_clk_get(dev, "hclk");
	if (IS_ERR(dsm->hclk))
		return dev_err_probe(dev, PTR_ERR(dsm->hclk),
				     "failed to get hclk\n");

	dsm->rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(dsm->rst))
		return dev_err_probe(dev, PTR_ERR(dsm->rst),
				     "failed to get the reset\n");

	ret = regmap_write(dsm->ioc_grf, RV1126B_IOC_DSM_CON,
			   RV1126B_IOC_DSM_PINS_OFF);
	if (ret)
		return ret;

	ret = regmap_write(grf, RV1126B_GRF_AUDIO_CON0,
			   FIELD_PREP_WM16(RV1126B_GRF_DSM_SEL, 1));
	if (ret)
		return ret;

	ret = devm_add_action_or_reset(dev, rv1126b_dsm_disconnect, grf);
	if (ret)
		return ret;

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to resume\n");

	ret = regmap_update_bits(dsm->regmap, DSM_DACDSM_CTRL,
				 DSM_DACDSM_CTRL_MODE,
				 FIELD_PREP(DSM_DACDSM_CTRL_MODE,
					    DSM_DACDSM_CTRL_MODE_0));
	pm_runtime_put(dev);
	if (ret)
		return ret;

	return devm_snd_soc_register_component(dev, &rv1126b_dsm_component,
					       &rv1126b_dsm_dai, 1);
}

static const struct dev_pm_ops rv1126b_dsm_pm_ops = {
	RUNTIME_PM_OPS(rv1126b_dsm_runtime_suspend, rv1126b_dsm_runtime_resume,
		       NULL)
	SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
};

static const struct of_device_id rv1126b_dsm_of_match[] = {
	{ .compatible = "rockchip,rv1126b-dsm" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, rv1126b_dsm_of_match);

static struct platform_driver rv1126b_dsm_driver = {
	.probe = rv1126b_dsm_probe,
	.driver = {
		.name = "rv1126b-dsm",
		.of_match_table = rv1126b_dsm_of_match,
		.pm = pm_ptr(&rv1126b_dsm_pm_ops),
	},
};
module_platform_driver(rv1126b_dsm_driver);

MODULE_DESCRIPTION("Rockchip RV1126B delta-sigma audio DAC driver");
MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_LICENSE("GPL");
