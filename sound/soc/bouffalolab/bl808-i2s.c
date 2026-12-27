// SPDX-License-Identifier: GPL-2.0
/*
 * Bouffalo Lab BL808 I2S controller
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/cleanup.h>
#include <linux/err.h>
#include <linux/math.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/spinlock.h>

#include <sound/dmaengine_pcm.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#define I2S_CONFIG			0x00
#define  I2S_CONFIG_OFS_EN		BIT(25)
#define  I2S_CONFIG_OFS_CNT		GENMASK(24, 20)
#define  I2S_CONFIG_LSB_FIRST		BIT(18)
#define  I2S_CONFIG_MODE		GENMASK(17, 16)
#define   I2S_CONFIG_MODE_LEFT		0
#define   I2S_CONFIG_MODE_RIGHT		1
#define   I2S_CONFIG_MODE_DSP		2
/* The same values are used for these two */
#define  I2S_CONFIG_DATA_SIZE		GENMASK(15, 14)
#define  I2S_CONFIG_FRAME_SIZE		GENMASK(13, 12)
#define   I2S_CONFIG_SIZE_16		1
#define   I2S_CONFIG_SIZE_24		2
#define   I2S_CONFIG_SIZE_32		3
#define  I2S_CONFIG_FS_CH_CNT		GENMASK(8, 7)
#define  I2S_CONFIG_FS_1T		BIT(6)
#define  I2S_CONFIG_MUTE		BIT(5)
#define  I2S_CONFIG_MONO		BIT(4)
#define  I2S_CONFIG_RXD_EN		BIT(3)
#define  I2S_CONFIG_TXD_EN		BIT(2)
#define  I2S_CONFIG_SLAVE_EN		BIT(1)
#define  I2S_CONFIG_MASTER_EN		BIT(0)
#define I2S_INT_STS			0x04
#define  I2S_INT_MASK_ALL		GENMASK(10, 8)
#define I2S_BCLK_CONFIG			0x10
#define  I2S_BCLK_DIV_H			GENMASK(27, 16)
#define  I2S_BCLK_DIV_L			GENMASK(11, 0)
#define I2S_FIFO_CONFIG_0		0x80
#define  I2S_FIFO_24B_LEFT		BIT(10)
#define  I2S_FIFO_LR_EXCHANGE		BIT(9)
#define  I2S_FIFO_LR_MERGE		BIT(8)
#define  I2S_FIFO_RX_CLR		BIT(3)
#define  I2S_FIFO_TX_CLR		BIT(2)
#define  I2S_FIFO_DMA_RX_EN		BIT(1)
#define  I2S_FIFO_DMA_TX_EN		BIT(0)
#define I2S_FIFO_CONFIG_1		0x84
#define  I2S_FIFO_RX_TH			GENMASK(27, 24)
#define  I2S_FIFO_TX_TH			GENMASK(19, 16)
#define I2S_FIFO_WDATA			0x88
#define I2S_FIFO_RDATA			0x8c
#define I2S_IO_CONFIG			0xfc
#define  I2S_IO_DEGLITCH_EN		BIT(7)
#define  I2S_IO_BCLK_INV		BIT(3)
#define  I2S_IO_FS_INV			BIT(2)
#define  I2S_IO_RXD_INV			BIT(1)
#define  I2S_IO_TXD_INV			BIT(0)

/* Half of the FIFOs, that hold 16 words */
#define I2S_BURST_WORDS			8
#define I2S_BURST_BYTES			(I2S_BURST_WORDS * 4)

/* 512 times 48 kHz and 44.1 kHz */
#define I2S_REF_RATE_48K		24576000
#define I2S_REF_RATE_44K1		22579200

#define BL808_I2S_RATES		(SNDRV_PCM_RATE_8000_48000 | \
				 SNDRV_PCM_RATE_64000 | SNDRV_PCM_RATE_88200 | \
				 SNDRV_PCM_RATE_96000 | SNDRV_PCM_RATE_176400 | \
				 SNDRV_PCM_RATE_192000)
#define BL808_I2S_FORMATS	(SNDRV_PCM_FMTBIT_S16_LE | \
				 SNDRV_PCM_FMTBIT_S24_LE | \
				 SNDRV_PCM_FMTBIT_S32_LE)

struct bl808_i2s {
	struct regmap *regmap;
	struct clk *ref_clk;
	struct snd_dmaengine_dai_dma_data dma_data[SNDRV_PCM_STREAM_LAST + 1];
	/* Serializes the start and the stop of the two streams */
	spinlock_t lock;
	/* Bitmaps of the streams that need the clock and that are running */
	unsigned long clocked;
	unsigned long running;
	/* I2S_CONFIG_MASTER_EN or I2S_CONFIG_SLAVE_EN */
	u32 role;
};

static int bl808_i2s_dai_probe(struct snd_soc_dai *dai)
{
	struct bl808_i2s *i2s = snd_soc_dai_get_drvdata(dai);

	snd_soc_dai_init_dma_data(dai,
				  &i2s->dma_data[SNDRV_PCM_STREAM_PLAYBACK],
				  &i2s->dma_data[SNDRV_PCM_STREAM_CAPTURE]);

	return 0;
}

static int bl808_i2s_startup(struct snd_pcm_substream *substream,
			     struct snd_soc_dai *dai)
{
	/* The FIFO requests whole bursts only */
	return snd_pcm_hw_constraint_step(substream->runtime, 0,
					  SNDRV_PCM_HW_PARAM_PERIOD_BYTES,
					  I2S_BURST_BYTES);
}

static int bl808_i2s_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct bl808_i2s *i2s = snd_soc_dai_get_drvdata(dai);
	u32 config = 0, io = 0;

	switch (fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) {
	case SND_SOC_DAIFMT_BP_FP:
		i2s->role = I2S_CONFIG_MASTER_EN;
		break;
	case SND_SOC_DAIFMT_BC_FC:
		i2s->role = I2S_CONFIG_SLAVE_EN;
		break;
	default:
		return -EINVAL;
	}

	switch (fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_I2S:
		/* The left channel is where the frame clock is high by default */
		config = FIELD_PREP(I2S_CONFIG_MODE, I2S_CONFIG_MODE_LEFT) |
			 I2S_CONFIG_OFS_EN;
		io = I2S_IO_FS_INV;
		break;
	case SND_SOC_DAIFMT_LEFT_J:
		config = FIELD_PREP(I2S_CONFIG_MODE, I2S_CONFIG_MODE_LEFT);
		break;
	case SND_SOC_DAIFMT_RIGHT_J:
		config = FIELD_PREP(I2S_CONFIG_MODE, I2S_CONFIG_MODE_RIGHT);
		break;
	case SND_SOC_DAIFMT_DSP_A:
		config = FIELD_PREP(I2S_CONFIG_MODE, I2S_CONFIG_MODE_DSP) |
			 I2S_CONFIG_FS_1T | I2S_CONFIG_OFS_EN;
		break;
	case SND_SOC_DAIFMT_DSP_B:
		config = FIELD_PREP(I2S_CONFIG_MODE, I2S_CONFIG_MODE_DSP) |
			 I2S_CONFIG_FS_1T;
		break;
	default:
		return -EINVAL;
	}

	switch (fmt & SND_SOC_DAIFMT_INV_MASK) {
	case SND_SOC_DAIFMT_NB_NF:
		break;
	case SND_SOC_DAIFMT_NB_IF:
		io ^= I2S_IO_FS_INV;
		break;
	case SND_SOC_DAIFMT_IB_NF:
		io ^= I2S_IO_BCLK_INV;
		break;
	case SND_SOC_DAIFMT_IB_IF:
		io ^= I2S_IO_FS_INV | I2S_IO_BCLK_INV;
		break;
	default:
		return -EINVAL;
	}

	/* An offset count of 0 is one cycle */
	regmap_update_bits(i2s->regmap, I2S_CONFIG,
			   I2S_CONFIG_OFS_EN | I2S_CONFIG_OFS_CNT |
			   I2S_CONFIG_MODE | I2S_CONFIG_FS_1T, config);
	regmap_update_bits(i2s->regmap, I2S_IO_CONFIG,
			   I2S_IO_FS_INV | I2S_IO_BCLK_INV, io);

	return 0;
}

static void bl808_i2s_clk_disable(struct bl808_i2s *i2s, int stream)
{
	if (!__test_and_clear_bit(stream, &i2s->clocked))
		return;

	if (!i2s->clocked)
		clk_disable_unprepare(i2s->ref_clk);
}

/* The rate can't change while the clock is enabled */
static int bl808_i2s_clk_enable(struct bl808_i2s *i2s, int stream,
				unsigned int rate)
{
	int ret;

	bl808_i2s_clk_disable(i2s, stream);

	/* The other stream has the same rate, so it's already set */
	if (!i2s->clocked) {
		ret = clk_set_rate(i2s->ref_clk, rate % 11025 ?
				   I2S_REF_RATE_48K : I2S_REF_RATE_44K1);
		if (ret)
			return ret;

		ret = clk_prepare_enable(i2s->ref_clk);
		if (ret)
			return ret;
	}
	__set_bit(stream, &i2s->clocked);

	return 0;
}

static int bl808_i2s_hw_params(struct snd_pcm_substream *substream,
			       struct snd_pcm_hw_params *params,
			       struct snd_soc_dai *dai)
{
	struct bl808_i2s *i2s = snd_soc_dai_get_drvdata(dai);
	u32 data_size, frame_size, fifo = 0;
	unsigned int slot_width, div;
	int ret;

	switch (params_format(params)) {
	case SNDRV_PCM_FORMAT_S16_LE:
		/* Each word of the FIFO has both channels, the left one first */
		fifo = I2S_FIFO_LR_MERGE;
		data_size = I2S_CONFIG_SIZE_16;
		frame_size = I2S_CONFIG_SIZE_16;
		slot_width = 16;
		break;
	case SNDRV_PCM_FORMAT_S24_LE:
		data_size = I2S_CONFIG_SIZE_24;
		frame_size = I2S_CONFIG_SIZE_32;
		slot_width = 32;
		break;
	case SNDRV_PCM_FORMAT_S32_LE:
		data_size = I2S_CONFIG_SIZE_32;
		frame_size = I2S_CONFIG_SIZE_32;
		slot_width = 32;
		break;
	default:
		return -EINVAL;
	}

	ret = bl808_i2s_clk_enable(i2s, substream->stream, params_rate(params));
	if (ret) {
		dev_err(dai->dev, "failed to set up the reference clock: %d\n", ret);
		return ret;
	}

	/* The registers hold the length of the two halves minus one */
	div = DIV_ROUND_CLOSEST(clk_get_rate(i2s->ref_clk),
				params_rate(params) * 2 * slot_width);

	/* With the other stream running all of these are already the same */
	regmap_write(i2s->regmap, I2S_BCLK_CONFIG,
		     FIELD_PREP(I2S_BCLK_DIV_H, div / 2 - 1) |
		     FIELD_PREP(I2S_BCLK_DIV_L, div - div / 2 - 1));
	regmap_update_bits(i2s->regmap, I2S_FIFO_CONFIG_0, I2S_FIFO_LR_MERGE,
			   fifo);
	regmap_update_bits(i2s->regmap, I2S_CONFIG,
			   I2S_CONFIG_DATA_SIZE | I2S_CONFIG_FRAME_SIZE,
			   FIELD_PREP(I2S_CONFIG_DATA_SIZE, data_size) |
			   FIELD_PREP(I2S_CONFIG_FRAME_SIZE, frame_size));

	return 0;
}

static int bl808_i2s_hw_free(struct snd_pcm_substream *substream,
			     struct snd_soc_dai *dai)
{
	bl808_i2s_clk_disable(snd_soc_dai_get_drvdata(dai), substream->stream);

	return 0;
}

static void bl808_i2s_start(struct bl808_i2s *i2s, int stream)
{
	bool tx = stream == SNDRV_PCM_STREAM_PLAYBACK;

	guard(spinlock_irqsave)(&i2s->lock);

	regmap_set_bits(i2s->regmap, I2S_FIFO_CONFIG_0,
			tx ? I2S_FIFO_TX_CLR : I2S_FIFO_RX_CLR);
	regmap_set_bits(i2s->regmap, I2S_FIFO_CONFIG_0,
			tx ? I2S_FIFO_DMA_TX_EN : I2S_FIFO_DMA_RX_EN);
	regmap_set_bits(i2s->regmap, I2S_CONFIG, i2s->role |
			(tx ? I2S_CONFIG_TXD_EN : I2S_CONFIG_RXD_EN));
	__set_bit(stream, &i2s->running);
}

static void bl808_i2s_stop(struct bl808_i2s *i2s, int stream)
{
	bool tx = stream == SNDRV_PCM_STREAM_PLAYBACK;
	u32 config = tx ? I2S_CONFIG_TXD_EN : I2S_CONFIG_RXD_EN;

	guard(spinlock_irqsave)(&i2s->lock);

	__clear_bit(stream, &i2s->running);
	if (!i2s->running)
		config |= I2S_CONFIG_MASTER_EN | I2S_CONFIG_SLAVE_EN;

	regmap_clear_bits(i2s->regmap, I2S_CONFIG, config);
	regmap_clear_bits(i2s->regmap, I2S_FIFO_CONFIG_0,
			  tx ? I2S_FIFO_DMA_TX_EN : I2S_FIFO_DMA_RX_EN);
}

static int bl808_i2s_trigger(struct snd_pcm_substream *substream, int cmd,
			     struct snd_soc_dai *dai)
{
	struct bl808_i2s *i2s = snd_soc_dai_get_drvdata(dai);

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		bl808_i2s_start(i2s, substream->stream);
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		bl808_i2s_stop(i2s, substream->stream);
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct snd_soc_dai_ops bl808_i2s_dai_ops = {
	.probe		= bl808_i2s_dai_probe,
	.startup	= bl808_i2s_startup,
	.set_fmt	= bl808_i2s_set_fmt,
	.hw_params	= bl808_i2s_hw_params,
	.hw_free	= bl808_i2s_hw_free,
	.trigger	= bl808_i2s_trigger,
};

static struct snd_soc_dai_driver bl808_i2s_dai = {
	.name = "bl808-i2s",
	.ops = &bl808_i2s_dai_ops,
	.playback = {
		.stream_name	= "Playback",
		.channels_min	= 2,
		.channels_max	= 2,
		.rates		= BL808_I2S_RATES,
		.formats	= BL808_I2S_FORMATS,
	},
	.capture = {
		.stream_name	= "Capture",
		.channels_min	= 2,
		.channels_max	= 2,
		.rates		= BL808_I2S_RATES,
		.formats	= BL808_I2S_FORMATS,
	},
	/* The two directions share the clocks and the configuration */
	.symmetric_rate = 1,
	.symmetric_sample_bits = 1,
};

static const struct snd_soc_component_driver bl808_i2s_component = {
	.name = "bl808-i2s",
};

static const struct regmap_config bl808_i2s_regmap_config = {
	.reg_bits	= 32,
	.val_bits	= 32,
	.reg_stride	= 4,
	.max_register	= I2S_IO_CONFIG,
};

static void bl808_i2s_init(struct bl808_i2s *i2s, dma_addr_t addr)
{
	struct snd_dmaengine_dai_dma_data *dma_data;
	int stream;

	for_each_pcm_streams(stream) {
		dma_data = &i2s->dma_data[stream];
		dma_data->addr = addr + (stream == SNDRV_PCM_STREAM_PLAYBACK ?
					 I2S_FIFO_WDATA : I2S_FIFO_RDATA);
		dma_data->addr_width = DMA_SLAVE_BUSWIDTH_4_BYTES;
		dma_data->maxburst = I2S_BURST_WORDS;
	}

	/* The interrupts are not needed, as DMA handles the FIFOs */
	regmap_set_bits(i2s->regmap, I2S_INT_STS, I2S_INT_MASK_ALL);

	regmap_clear_bits(i2s->regmap, I2S_CONFIG,
			  I2S_CONFIG_LSB_FIRST | I2S_CONFIG_FS_CH_CNT |
			  I2S_CONFIG_MUTE | I2S_CONFIG_MONO | I2S_CONFIG_RXD_EN |
			  I2S_CONFIG_TXD_EN | I2S_CONFIG_SLAVE_EN |
			  I2S_CONFIG_MASTER_EN);
	regmap_clear_bits(i2s->regmap, I2S_FIFO_CONFIG_0,
			  I2S_FIFO_24B_LEFT | I2S_FIFO_LR_EXCHANGE |
			  I2S_FIFO_DMA_RX_EN | I2S_FIFO_DMA_TX_EN);
	regmap_write(i2s->regmap, I2S_FIFO_CONFIG_1,
		     FIELD_PREP(I2S_FIFO_RX_TH, I2S_BURST_WORDS) |
		     FIELD_PREP(I2S_FIFO_TX_TH, I2S_BURST_WORDS));
	regmap_clear_bits(i2s->regmap, I2S_IO_CONFIG,
			  I2S_IO_DEGLITCH_EN | I2S_IO_RXD_INV | I2S_IO_TXD_INV);
}

static int bl808_i2s_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct bl808_i2s *i2s;
	struct resource *res;
	void __iomem *base;
	struct clk *clk;
	int ret;

	i2s = devm_kzalloc(dev, sizeof(*i2s), GFP_KERNEL);
	if (!i2s)
		return -ENOMEM;

	spin_lock_init(&i2s->lock);
	i2s->role = I2S_CONFIG_MASTER_EN;
	platform_set_drvdata(pdev, i2s);

	base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(base))
		return PTR_ERR(base);

	i2s->regmap = devm_regmap_init_mmio(dev, base, &bl808_i2s_regmap_config);
	if (IS_ERR(i2s->regmap))
		return PTR_ERR(i2s->regmap);

	clk = devm_clk_get_enabled(dev, "bus");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get bus clock\n");

	i2s->ref_clk = devm_clk_get(dev, "ref");
	if (IS_ERR(i2s->ref_clk))
		return dev_err_probe(dev, PTR_ERR(i2s->ref_clk),
				     "failed to get reference clock\n");

	rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "failed to get reset\n");

	ret = reset_control_reset(rst);
	if (ret)
		return dev_err_probe(dev, ret, "failed to reset\n");

	bl808_i2s_init(i2s, res->start);

	ret = devm_snd_dmaengine_pcm_register(dev, NULL, 0);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register PCM\n");

	return devm_snd_soc_register_component(dev, &bl808_i2s_component,
					       &bl808_i2s_dai, 1);
}

static const struct of_device_id bl808_i2s_of_match[] = {
	{ .compatible = "bflb,bl808-i2s" },
	{ }
};
MODULE_DEVICE_TABLE(of, bl808_i2s_of_match);

static struct platform_driver bl808_i2s_driver = {
	.probe = bl808_i2s_probe,
	.driver = {
		.name = "bl808-i2s",
		.of_match_table = bl808_i2s_of_match,
	},
};
module_platform_driver(bl808_i2s_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Bouffalo Lab BL808 I2S driver");
MODULE_LICENSE("GPL");
