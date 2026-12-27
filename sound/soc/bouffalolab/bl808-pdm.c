// SPDX-License-Identifier: GPL-2.0
/*
 * Bouffalo Lab BL808 PDM controller
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/reset.h>

#include <sound/dmaengine_pcm.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/tlv.h>

#define PDM_TOP				0x00
#define  PDM_TOP_RATE			GENMASK(30, 28)
#define  PDM_TOP_CLK_EN			BIT(0)
#define PDM_ITF				0x04
#define  PDM_ITF_EN			BIT(30)
#define  PDM_ITF_FILTER_EN		GENMASK(2, 0)
#define PDM_INPUT			0x10
/* The filters can take the data of the ADC of the audio codec too */
#define  PDM_INPUT_SRC_PDM		(BIT(12) | BIT(15) | BIT(18))
#define PDM_LINES			0x1c
#define  PDM_LINES_EN			GENMASK(1, 0)
#define PDM_VOLUME(n)			(0x38 + (n) * 4)
#define PDM_FIFO_CTRL			0x80
#define  PDM_FIFO_DATA_MODE		GENMASK(25, 24)
#define   PDM_FIFO_DATA_MODE_MSB	0
#define  PDM_FIFO_THRESHOLD		GENMASK(21, 16)
#define  PDM_FIFO_DRQ_CNT		GENMASK(15, 14)
#define  PDM_FIFO_CHANNELS		GENMASK(10, 8)
#define  PDM_FIFO_20BIT			BIT(5)
#define  PDM_FIFO_DMA_EN		BIT(4)
#define  PDM_FIFO_FLUSH			BIT(0)
#define PDM_FIFO_DATA			0x88

/* The FIFO holds 32 words */
#define PDM_FIFO_LEVEL			8
#define PDM_BURST_WORDS			4
#define PDM_BURST_BYTES			(PDM_BURST_WORDS * 4)

/* 128 times 48 kHz and 44.1 kHz, the controller divides it for lower rates */
#define PDM_REF_RATE_48K		6144000
#define PDM_REF_RATE_44K1		5644800

#define BL808_PDM_RATES		(SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 | \
				 SNDRV_PCM_RATE_22050 | SNDRV_PCM_RATE_24000 | \
				 SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_44100 | \
				 SNDRV_PCM_RATE_48000)

struct bl808_pdm {
	struct regmap *regmap;
	struct clk *ref_clk;
	struct snd_dmaengine_dai_dma_data dma_data;
	bool clocked;
};

static int bl808_pdm_dai_probe(struct snd_soc_dai *dai)
{
	struct bl808_pdm *pdm = snd_soc_dai_get_drvdata(dai);

	snd_soc_dai_init_dma_data(dai, NULL, &pdm->dma_data);

	return 0;
}

static int bl808_pdm_startup(struct snd_pcm_substream *substream,
			     struct snd_soc_dai *dai)
{
	return snd_pcm_hw_constraint_step(substream->runtime, 0,
					  SNDRV_PCM_HW_PARAM_PERIOD_BYTES,
					  PDM_BURST_BYTES);
}

static int bl808_pdm_hw_free(struct snd_pcm_substream *substream,
			     struct snd_soc_dai *dai)
{
	struct bl808_pdm *pdm = snd_soc_dai_get_drvdata(dai);

	if (pdm->clocked)
		clk_disable_unprepare(pdm->ref_clk);
	pdm->clocked = false;

	return 0;
}

static int bl808_pdm_hw_params(struct snd_pcm_substream *substream,
			       struct snd_pcm_hw_params *params,
			       struct snd_soc_dai *dai)
{
	struct bl808_pdm *pdm = snd_soc_dai_get_drvdata(dai);
	unsigned int rate = params_rate(params);
	u32 val;
	int ret;

	switch (rate) {
	case 8000:
		val = 0;
		break;
	case 16000:
		val = 1;
		break;
	case 22050:
	case 24000:
		val = 2;
		break;
	case 32000:
		val = 3;
		break;
	case 44100:
	case 48000:
		val = 4;
		break;
	default:
		return -EINVAL;
	}

	/* The rate can't change while the clock is enabled */
	bl808_pdm_hw_free(substream, dai);

	ret = clk_set_rate(pdm->ref_clk, rate % 11025 ?
			   PDM_REF_RATE_48K : PDM_REF_RATE_44K1);
	if (!ret)
		ret = clk_prepare_enable(pdm->ref_clk);
	if (ret) {
		dev_err(dai->dev, "failed to set up the reference clock: %d\n", ret);
		return ret;
	}
	pdm->clocked = true;

	regmap_update_bits(pdm->regmap, PDM_TOP, PDM_TOP_RATE,
			   FIELD_PREP(PDM_TOP_RATE, val));

	return 0;
}

static int bl808_pdm_trigger(struct snd_pcm_substream *substream, int cmd,
			     struct snd_soc_dai *dai)
{
	struct bl808_pdm *pdm = snd_soc_dai_get_drvdata(dai);
	u32 channels = GENMASK(substream->runtime->channels - 1, 0);

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		regmap_set_bits(pdm->regmap, PDM_FIFO_CTRL, PDM_FIFO_FLUSH);
		regmap_update_bits(pdm->regmap, PDM_FIFO_CTRL,
				   PDM_FIFO_CHANNELS | PDM_FIFO_DMA_EN,
				   FIELD_PREP(PDM_FIFO_CHANNELS, channels) |
				   PDM_FIFO_DMA_EN);
		/* Start all the filters together */
		regmap_update_bits(pdm->regmap, PDM_ITF,
				   PDM_ITF_EN | PDM_ITF_FILTER_EN,
				   PDM_ITF_EN | channels);
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		regmap_clear_bits(pdm->regmap, PDM_ITF,
				  PDM_ITF_EN | PDM_ITF_FILTER_EN);
		regmap_clear_bits(pdm->regmap, PDM_FIFO_CTRL,
				  PDM_FIFO_CHANNELS | PDM_FIFO_DMA_EN);
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct snd_soc_dai_ops bl808_pdm_dai_ops = {
	.probe		= bl808_pdm_dai_probe,
	.startup	= bl808_pdm_startup,
	.hw_params	= bl808_pdm_hw_params,
	.hw_free	= bl808_pdm_hw_free,
	.trigger	= bl808_pdm_trigger,
};

static struct snd_soc_dai_driver bl808_pdm_dai = {
	.name = "bl808-pdm",
	.ops = &bl808_pdm_dai_ops,
	.capture = {
		.stream_name	= "Capture",
		.channels_min	= 1,
		.channels_max	= 3,
		.rates		= BL808_PDM_RATES,
		.formats	= SNDRV_PCM_FMTBIT_S32_LE,
		.sig_bits	= 20,
	},
};

/* From -95.5 dB to 18 dB in steps of 0.5 dB, as a signed value of 9 bits */
static const DECLARE_TLV_DB_SCALE(bl808_pdm_volume_tlv, -9550, 50, 0);

#define BL808_PDM_VOLUME(name, n)					\
	SOC_SINGLE_S_TLV(name, PDM_VOLUME(n), 0, -191, 36, 8, 0,	\
			 bl808_pdm_volume_tlv)

static const struct snd_kcontrol_new bl808_pdm_controls[] = {
	BL808_PDM_VOLUME("Mic 1 Capture Volume", 0),
	BL808_PDM_VOLUME("Mic 2 Capture Volume", 1),
	BL808_PDM_VOLUME("Mic 3 Capture Volume", 2),
};

static const struct snd_soc_component_driver bl808_pdm_component = {
	.name		= "bl808-pdm",
	.controls	= bl808_pdm_controls,
	.num_controls	= ARRAY_SIZE(bl808_pdm_controls),
};

static const struct regmap_config bl808_pdm_regmap_config = {
	.reg_bits	= 32,
	.val_bits	= 32,
	.reg_stride	= 4,
	.max_register	= PDM_FIFO_DATA,
};

static void bl808_pdm_init(struct bl808_pdm *pdm)
{
	regmap_set_bits(pdm->regmap, PDM_TOP, PDM_TOP_CLK_EN);
	regmap_set_bits(pdm->regmap, PDM_INPUT, PDM_INPUT_SRC_PDM);
	regmap_set_bits(pdm->regmap, PDM_LINES, PDM_LINES_EN);

	/* A request is there when the words are more than the threshold */
	regmap_update_bits(pdm->regmap, PDM_FIFO_CTRL,
			   PDM_FIFO_DATA_MODE | PDM_FIFO_THRESHOLD |
			   PDM_FIFO_DRQ_CNT | PDM_FIFO_20BIT,
			   FIELD_PREP(PDM_FIFO_DATA_MODE, PDM_FIFO_DATA_MODE_MSB) |
			   FIELD_PREP(PDM_FIFO_THRESHOLD, PDM_FIFO_LEVEL - 1) |
			   PDM_FIFO_20BIT);
}

static int bl808_pdm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct bl808_pdm *pdm;
	struct resource *res;
	void __iomem *base;
	struct clk *clk;
	int ret;

	pdm = devm_kzalloc(dev, sizeof(*pdm), GFP_KERNEL);
	if (!pdm)
		return -ENOMEM;

	platform_set_drvdata(pdev, pdm);

	base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(base))
		return PTR_ERR(base);

	pdm->regmap = devm_regmap_init_mmio(dev, base, &bl808_pdm_regmap_config);
	if (IS_ERR(pdm->regmap))
		return PTR_ERR(pdm->regmap);

	clk = devm_clk_get_enabled(dev, "bus");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get bus clock\n");

	pdm->ref_clk = devm_clk_get(dev, "ref");
	if (IS_ERR(pdm->ref_clk))
		return dev_err_probe(dev, PTR_ERR(pdm->ref_clk),
				     "failed to get reference clock\n");

	rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "failed to get reset\n");

	ret = reset_control_reset(rst);
	if (ret)
		return dev_err_probe(dev, ret, "failed to reset\n");

	bl808_pdm_init(pdm);

	pdm->dma_data.addr = res->start + PDM_FIFO_DATA;
	pdm->dma_data.addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES;
	pdm->dma_data.maxburst = PDM_BURST_WORDS;

	ret = devm_snd_dmaengine_pcm_register(dev, NULL, 0);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register PCM\n");

	return devm_snd_soc_register_component(dev, &bl808_pdm_component,
					       &bl808_pdm_dai, 1);
}

static const struct of_device_id bl808_pdm_of_match[] = {
	{ .compatible = "bflb,bl808-pdm" },
	{ }
};
MODULE_DEVICE_TABLE(of, bl808_pdm_of_match);

static struct platform_driver bl808_pdm_driver = {
	.probe = bl808_pdm_probe,
	.driver = {
		.name = "bl808-pdm",
		.of_match_table = bl808_pdm_of_match,
	},
};
module_platform_driver(bl808_pdm_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Bouffalo Lab BL808 PDM driver");
MODULE_LICENSE("GPL");
