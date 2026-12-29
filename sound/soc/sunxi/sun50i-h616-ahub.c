// SPDX-License-Identifier: GPL-2.0-only
/*
 * Allwinner H616 Audio Hub
 *
 * The Audio Hub has three PCM interfaces (APBIF), each with a playback and
 * a capture FIFO served by DMA, four I2S ports and two mixers (DAM). Any
 * source can be routed to any sink. I2S1 is wired to the HDMI transmitter
 * inside the SoC, the other ports go to pins.
 *
 * This driver has one DAI per I2S port. When a stream is opened on a port,
 * a free PCM interface is connected straight to it. The mixers are not
 * used.
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/dmaengine.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/sizes.h>

#include <sound/dmaengine_pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dai.h>

#define AHUB_CTL			0x00
#define AHUB_CTL_HDMI_SRC_SEL			BIT(4)
#define AHUB_RST			0x08
#define AHUB_GAT			0x0c
/* Bits of AHUB_RST and AHUB_GAT */
#define AHUB_MOD_APBIF_TX(n)			BIT(31 - (n))
#define AHUB_MOD_APBIF_RX(n)			BIT(27 - (n))
#define AHUB_MOD_I2S(n)				BIT(23 - (n))

#define AHUB_APBIF_TX_CTL(n)		(0x10 + (n) * 0x30)
#define AHUB_APBIF_TX_IRQ_CTL(n)	(0x14 + (n) * 0x30)
#define AHUB_APBIF_TXFIFO_CTL(n)	(0x20 + (n) * 0x30)
#define AHUB_APBIF_TXFIFO(n)		(0x30 + (n) * 0x30)
#define AHUB_APBIF_RX_CTL(n)		(0x100 + (n) * 0x30)
#define AHUB_APBIF_RX_IRQ_CTL(n)	(0x104 + (n) * 0x30)
#define AHUB_APBIF_RXFIFO_CTL(n)	(0x110 + (n) * 0x30)
#define AHUB_APBIF_RXFIFO_CONT(n)	(0x118 + (n) * 0x30)
#define AHUB_APBIF_RXFIFO(n)		(0x120 + (n) * 0x30)
/* Same layout for TX_CTL and RX_CTL, and for TX_IRQ_CTL and RX_IRQ_CTL */
#define AHUB_APBIF_CTL_WS			GENMASK(18, 16)
#define AHUB_APBIF_CTL_CHAN_NUM			GENMASK(11, 8)
#define AHUB_APBIF_CTL_START			BIT(4)
#define AHUB_APBIF_IRQ_CTL_DRQ			BIT(3)
#define AHUB_APBIF_FIFO_CTL_FLUSH		BIT(12)
#define AHUB_APBIF_TXFIFO_CTL_TXIM		BIT(0)
#define AHUB_APBIF_RXFIFO_CTL_RXOM		GENMASK(1, 0)

#define AHUB_I2S_CTL(n)			(0x200 + (n) * 0x100)
#define AHUB_I2S_CTL_CLK_OUT			BIT(18)
#define AHUB_I2S_CTL_SDI0_EN			BIT(12)
#define AHUB_I2S_CTL_SDO0_EN			BIT(8)
#define AHUB_I2S_CTL_MODE			GENMASK(5, 4)
#define AHUB_I2S_CTL_MODE_PCM				0
#define AHUB_I2S_CTL_MODE_LEFT				1
#define AHUB_I2S_CTL_MODE_RIGHT				2
#define AHUB_I2S_CTL_TXEN			BIT(2)
#define AHUB_I2S_CTL_RXEN			BIT(1)
#define AHUB_I2S_CTL_GEN			BIT(0)
#define AHUB_I2S_FMT0(n)		(0x204 + (n) * 0x100)
#define AHUB_I2S_FMT0_LRCK_POLARITY		BIT(19)
#define AHUB_I2S_FMT0_LRCK_PERIOD		GENMASK(17, 8)
#define AHUB_I2S_FMT0_BCLK_POLARITY		BIT(7)
#define AHUB_I2S_FMT0_SR			GENMASK(6, 4)
#define AHUB_I2S_FMT0_SW			GENMASK(2, 0)
#define AHUB_I2S_FMT1(n)		(0x208 + (n) * 0x100)
#define AHUB_I2S_FMT1_SEXT			GENMASK(5, 4)
#define AHUB_I2S_CLKD(n)		(0x20c + (n) * 0x100)
#define AHUB_I2S_CLKD_MCLK_EN			BIT(8)
#define AHUB_I2S_CLKD_BCLKDIV			GENMASK(7, 4)
#define AHUB_I2S_CLKD_MCLKDIV			GENMASK(3, 0)
#define AHUB_I2S_RXCONT(n)		(0x220 + (n) * 0x100)
#define AHUB_I2S_CHCFG(n)		(0x224 + (n) * 0x100)
#define AHUB_I2S_CHCFG_RX_CHAN_NUM		GENMASK(7, 4)
#define AHUB_I2S_CHCFG_TX_CHAN_NUM		GENMASK(3, 0)
#define AHUB_I2S_OUT_SLOT0(n)		(0x230 + (n) * 0x100)
#define AHUB_I2S_OUT_CH0MAP0(n)		(0x234 + (n) * 0x100)
#define AHUB_I2S_OUT_CH0MAP1(n)		(0x238 + (n) * 0x100)
#define AHUB_I2S_IN_SLOT(n)		(0x270 + (n) * 0x100)
#define AHUB_I2S_IN_CHMAP0(n)		(0x274 + (n) * 0x100)
#define AHUB_I2S_IN_CHMAP1(n)		(0x278 + (n) * 0x100)
/* Same layout for OUT_SLOT0 and IN_SLOT, the latter has no slot enables */
#define AHUB_I2S_SLOT_OFFSET			BIT(20)
#define AHUB_I2S_SLOT_NUM			GENMASK(19, 16)
#define AHUB_I2S_OUT_SLOT_EN			GENMASK(15, 0)

/* Sources of AHUB_I2S_RXCONT and AHUB_APBIF_RXFIFO_CONT */
#define AHUB_SRC_APBIF_TX(n)			BIT(31 - (n))

#define AHUB_MAX_REG			0xaec

#define AHUB_NUM_APBIF			3
#define AHUB_NUM_I2S			4

#define AHUB_FIFO_BURST			4

/* Module clock rates for the 48kHz and the 44.1kHz sample rate families */
#define AHUB_CLK_RATE_48K		98304000
#define AHUB_CLK_RATE_44K1		90316800

struct sun50i_ahub_port {
	unsigned int fmt;
	unsigned int mclk_freq;
	unsigned int slots;
	unsigned int slot_width;
	unsigned int clk_rate;
	/* PCM interface of each stream direction */
	unsigned int apbif[SNDRV_PCM_STREAM_LAST + 1];
	/* Stream directions that are set up */
	unsigned int active;
	/* Frame layout in use, shared by the two directions */
	unsigned int cur_slots;
	unsigned int cur_slot_width;
	unsigned int cur_width;
};

struct sun50i_ahub {
	struct device *dev;
	struct regmap *regmap;
	struct clk *bus_clk;
	struct clk *mod_clk;
	resource_size_t base;

	/* Protects apbif_busy and the ports */
	struct mutex lock;
	unsigned long apbif_busy[SNDRV_PCM_STREAM_LAST + 1];
	struct sun50i_ahub_port port[AHUB_NUM_I2S];
};

static const char * const sun50i_ahub_dma_names[][AHUB_NUM_APBIF] = {
	[SNDRV_PCM_STREAM_PLAYBACK] = { "tx0", "tx1", "tx2" },
	[SNDRV_PCM_STREAM_CAPTURE] = { "rx0", "rx1", "rx2" },
};

/* Sources of the I2S ports in AHUB_APBIF_RXFIFO_CONT, bit 24 is not used */
static const u32 sun50i_ahub_src_i2s[AHUB_NUM_I2S] = {
	BIT(27), BIT(26), BIT(25), BIT(23),
};

/* Dividers of the BCLKDIV and MCLKDIV fields, the field value is the index */
static const unsigned int sun50i_ahub_clk_divs[] = {
	0, 1, 2, 4, 6, 8, 12, 16, 24, 32, 48, 64, 96, 128, 176, 192,
};

static int sun50i_ahub_clk_div(unsigned int parent, unsigned int rate)
{
	unsigned int i;

	if (!rate || parent % rate)
		return -EINVAL;

	for (i = 1; i < ARRAY_SIZE(sun50i_ahub_clk_divs); i++)
		if (sun50i_ahub_clk_divs[i] == parent / rate)
			return i;

	return -EINVAL;
}

/* PCM */

static const struct snd_pcm_hardware sun50i_ahub_pcm_hardware = {
	.info			= SNDRV_PCM_INFO_MMAP |
				  SNDRV_PCM_INFO_MMAP_VALID |
				  SNDRV_PCM_INFO_INTERLEAVED |
				  SNDRV_PCM_INFO_BLOCK_TRANSFER,
	.period_bytes_min	= 256,
	.period_bytes_max	= SZ_64K,
	.periods_min		= 2,
	.periods_max		= 64,
	.buffer_bytes_max	= SZ_128K,
};

static int sun50i_ahub_pcm_open(struct snd_soc_component *component,
				struct snd_pcm_substream *substream)
{
	struct sun50i_ahub *ahub = snd_soc_component_get_drvdata(component);
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *dai = snd_soc_rtd_to_cpu(rtd, 0);
	int dir = substream->stream;
	struct dma_chan *chan;
	unsigned int apbif;
	int ret;

	snd_soc_set_runtime_hwparams(substream, &sun50i_ahub_pcm_hardware);

	ret = snd_pcm_hw_constraint_integer(substream->runtime,
					    SNDRV_PCM_HW_PARAM_PERIODS);
	if (ret < 0)
		return ret;

	scoped_guard(mutex, &ahub->lock) {
		apbif = find_first_zero_bit(&ahub->apbif_busy[dir],
					    AHUB_NUM_APBIF);
		if (apbif >= AHUB_NUM_APBIF)
			return -EBUSY;

		__set_bit(apbif, &ahub->apbif_busy[dir]);
		ahub->port[dai->id].apbif[dir] = apbif;
	}

	chan = dma_request_chan(ahub->dev, sun50i_ahub_dma_names[dir][apbif]);
	if (IS_ERR(chan)) {
		ret = PTR_ERR(chan);
		goto err_free_apbif;
	}

	ret = snd_dmaengine_pcm_open(substream, chan);
	if (ret) {
		dma_release_channel(chan);
		goto err_free_apbif;
	}

	return 0;

err_free_apbif:
	scoped_guard(mutex, &ahub->lock)
		__clear_bit(apbif, &ahub->apbif_busy[dir]);

	return ret;
}

static int sun50i_ahub_pcm_close(struct snd_soc_component *component,
				 struct snd_pcm_substream *substream)
{
	struct sun50i_ahub *ahub = snd_soc_component_get_drvdata(component);
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *dai = snd_soc_rtd_to_cpu(rtd, 0);
	int dir = substream->stream;

	snd_dmaengine_pcm_close_release_chan(substream);

	guard(mutex)(&ahub->lock);
	__clear_bit(ahub->port[dai->id].apbif[dir], &ahub->apbif_busy[dir]);

	return 0;
}

static int sun50i_ahub_pcm_hw_params(struct snd_soc_component *component,
				     struct snd_pcm_substream *substream,
				     struct snd_pcm_hw_params *params)
{
	struct sun50i_ahub *ahub = snd_soc_component_get_drvdata(component);
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *dai = snd_soc_rtd_to_cpu(rtd, 0);
	struct dma_chan *chan = snd_dmaengine_pcm_get_chan(substream);
	int dir = substream->stream;
	unsigned int apbif = ahub->port[dai->id].apbif[dir];
	struct dma_slave_config config = {};
	int ret;

	ret = snd_hwparams_to_dma_slave_config(substream, params, &config);
	if (ret)
		return ret;

	if (dir == SNDRV_PCM_STREAM_PLAYBACK) {
		config.dst_addr = ahub->base + AHUB_APBIF_TXFIFO(apbif);
		config.dst_maxburst = AHUB_FIFO_BURST;
	} else {
		config.src_addr = ahub->base + AHUB_APBIF_RXFIFO(apbif);
		config.src_maxburst = AHUB_FIFO_BURST;
	}

	return dmaengine_slave_config(chan, &config);
}

static int sun50i_ahub_pcm_trigger(struct snd_soc_component *component,
				   struct snd_pcm_substream *substream, int cmd)
{
	return snd_dmaengine_pcm_trigger(substream, cmd);
}

static snd_pcm_uframes_t
sun50i_ahub_pcm_pointer(struct snd_soc_component *component,
			struct snd_pcm_substream *substream)
{
	return snd_dmaengine_pcm_pointer(substream);
}

static int sun50i_ahub_pcm_new(struct snd_soc_component *component,
			       struct snd_soc_pcm_runtime *rtd)
{
	snd_pcm_set_managed_buffer_all(rtd->pcm, SNDRV_DMA_TYPE_DEV,
				       component->dev,
				       sun50i_ahub_pcm_hardware.buffer_bytes_max,
				       sun50i_ahub_pcm_hardware.buffer_bytes_max);

	return 0;
}

static const struct snd_soc_component_driver sun50i_ahub_component = {
	.name			= "sun50i-h616-ahub",
	.open			= sun50i_ahub_pcm_open,
	.close			= sun50i_ahub_pcm_close,
	.hw_params		= sun50i_ahub_pcm_hw_params,
	.trigger		= sun50i_ahub_pcm_trigger,
	.pointer		= sun50i_ahub_pcm_pointer,
	.pcm_new		= sun50i_ahub_pcm_new,
};

/* DAI */

static int sun50i_ahub_dai_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct sun50i_ahub *ahub = snd_soc_dai_get_drvdata(dai);

	switch (fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) {
	case SND_SOC_DAIFMT_BP_FP:
	case SND_SOC_DAIFMT_BC_FC:
		break;
	default:
		return -EINVAL;
	}

	switch (fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_I2S:
	case SND_SOC_DAIFMT_LEFT_J:
	case SND_SOC_DAIFMT_RIGHT_J:
		break;
	case SND_SOC_DAIFMT_DSP_A:
	case SND_SOC_DAIFMT_DSP_B:
		/* The frame clock cannot be inverted in the DSP modes */
		switch (fmt & SND_SOC_DAIFMT_INV_MASK) {
		case SND_SOC_DAIFMT_NB_NF:
		case SND_SOC_DAIFMT_IB_NF:
			break;
		default:
			return -EINVAL;
		}
		break;
	default:
		return -EINVAL;
	}

	/* The registers are written when the stream is set up */
	ahub->port[dai->id].fmt = fmt;

	return 0;
}

static int sun50i_ahub_dai_set_sysclk(struct snd_soc_dai *dai, int clk_id,
				      unsigned int freq, int dir)
{
	struct sun50i_ahub *ahub = snd_soc_dai_get_drvdata(dai);

	/* Only the MCLK output can be set */
	if (dir != SND_SOC_CLOCK_OUT)
		return 0;

	ahub->port[dai->id].mclk_freq = freq;

	return 0;
}

static int sun50i_ahub_dai_set_tdm_slot(struct snd_soc_dai *dai,
					unsigned int tx_mask,
					unsigned int rx_mask,
					int slots, int slot_width)
{
	struct sun50i_ahub *ahub = snd_soc_dai_get_drvdata(dai);

	if (slots > 16)
		return -EINVAL;

	if (slot_width && (slot_width < 8 || slot_width > 32 || slot_width % 4))
		return -EINVAL;

	ahub->port[dai->id].slots = slots;
	ahub->port[dai->id].slot_width = slot_width;

	return 0;
}

static bool sun50i_ahub_fmt_is_dsp(unsigned int fmt)
{
	switch (fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_DSP_A:
	case SND_SOC_DAIFMT_DSP_B:
		return true;
	default:
		return false;
	}
}

static int sun50i_ahub_dai_startup(struct snd_pcm_substream *substream,
				   struct snd_soc_dai *dai)
{
	struct sun50i_ahub *ahub = snd_soc_dai_get_drvdata(dai);
	struct sun50i_ahub_port *port = &ahub->port[dai->id];
	unsigned int channels = port->slots;
	int ret;

	/* Without TDM slots, a frame has two channels except in DSP modes */
	if (!channels)
		channels = sun50i_ahub_fmt_is_dsp(port->fmt) ? 8 : 2;

	ret = snd_pcm_hw_constraint_minmax(substream->runtime,
					   SNDRV_PCM_HW_PARAM_CHANNELS,
					   1, channels);

	return ret < 0 ? ret : 0;
}

/*
 * Set the module clock and work out the AHUB_I2S_CLKD value of the port.
 *
 * The audio PLL is shared with other audio devices, so every stream that
 * is set up keeps the rate of the module clock locked: @locked tells that
 * this stream already does.
 */
static int sun50i_ahub_set_clocks(struct sun50i_ahub *ahub, unsigned int id,
				  unsigned int rate, unsigned int bclk_rate,
				  bool locked, u32 *clkd)
{
	struct sun50i_ahub_port *port = &ahub->port[id];
	unsigned int clk_rate;
	unsigned int i;
	int div, ret;

	*clkd = 0;

	clk_rate = rate % 4000 ? AHUB_CLK_RATE_44K1 : AHUB_CLK_RATE_48K;

	/* The four ports share the module clock */
	for (i = 0; i < AHUB_NUM_I2S; i++)
		if (i != id && ahub->port[i].clk_rate &&
		    ahub->port[i].clk_rate != clk_rate)
			return -EBUSY;

	if ((port->fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) ==
	    SND_SOC_DAIFMT_BP_FP) {
		div = sun50i_ahub_clk_div(clk_rate, bclk_rate);
		if (div < 0) {
			dev_err(ahub->dev, "unsupported BCLK rate %u\n",
				bclk_rate);
			return div;
		}

		*clkd |= FIELD_PREP(AHUB_I2S_CLKD_BCLKDIV, div);
	}

	if (port->mclk_freq) {
		div = sun50i_ahub_clk_div(clk_rate, port->mclk_freq);
		if (div < 0) {
			dev_err(ahub->dev, "unsupported MCLK rate %u\n",
				port->mclk_freq);
			return div;
		}

		*clkd |= AHUB_I2S_CLKD_MCLK_EN |
			 FIELD_PREP(AHUB_I2S_CLKD_MCLKDIV, div);
	}

	if (locked)
		ret = clk_set_rate(ahub->mod_clk, clk_rate);
	else
		ret = clk_set_rate_exclusive(ahub->mod_clk, clk_rate);
	if (ret)
		return ret;

	if (clk_get_rate(ahub->mod_clk) != clk_rate) {
		if (!locked)
			clk_rate_exclusive_put(ahub->mod_clk);

		return -EINVAL;
	}

	port->clk_rate = clk_rate;

	return 0;
}

static void sun50i_ahub_set_format(struct sun50i_ahub *ahub, unsigned int id,
				   unsigned int *offset)
{
	unsigned int fmt = ahub->port[id].fmt;
	bool dsp = sun50i_ahub_fmt_is_dsp(fmt);
	bool lrck_inv, bclk_inv;
	unsigned int mode;
	u32 val;

	switch (fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_RIGHT_J:
		mode = AHUB_I2S_CTL_MODE_RIGHT;
		*offset = 0;
		break;
	case SND_SOC_DAIFMT_LEFT_J:
		mode = AHUB_I2S_CTL_MODE_LEFT;
		*offset = 0;
		break;
	case SND_SOC_DAIFMT_DSP_A:
		mode = AHUB_I2S_CTL_MODE_PCM;
		*offset = 1;
		break;
	case SND_SOC_DAIFMT_DSP_B:
		mode = AHUB_I2S_CTL_MODE_PCM;
		*offset = 0;
		break;
	case SND_SOC_DAIFMT_I2S:
	default:
		mode = AHUB_I2S_CTL_MODE_LEFT;
		*offset = 1;
		break;
	}

	val = FIELD_PREP(AHUB_I2S_CTL_MODE, mode);
	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) == SND_SOC_DAIFMT_BP_FP)
		val |= AHUB_I2S_CTL_CLK_OUT;

	regmap_update_bits(ahub->regmap, AHUB_I2S_CTL(id),
			   AHUB_I2S_CTL_MODE | AHUB_I2S_CTL_CLK_OUT, val);

	switch (fmt & SND_SOC_DAIFMT_INV_MASK) {
	case SND_SOC_DAIFMT_NB_IF:
		lrck_inv = true;
		bclk_inv = false;
		break;
	case SND_SOC_DAIFMT_IB_NF:
		lrck_inv = false;
		bclk_inv = true;
		break;
	case SND_SOC_DAIFMT_IB_IF:
		lrck_inv = true;
		bclk_inv = true;
		break;
	case SND_SOC_DAIFMT_NB_NF:
	default:
		lrck_inv = false;
		bclk_inv = false;
		break;
	}

	/* In the DSP modes the polarity bit is the other way round */
	if (dsp)
		lrck_inv = !lrck_inv;

	val = 0;
	if (lrck_inv)
		val |= AHUB_I2S_FMT0_LRCK_POLARITY;
	if (bclk_inv)
		val |= AHUB_I2S_FMT0_BCLK_POLARITY;

	regmap_update_bits(ahub->regmap, AHUB_I2S_FMT0(id),
			   AHUB_I2S_FMT0_LRCK_POLARITY |
			   AHUB_I2S_FMT0_BCLK_POLARITY, val);
}

static int sun50i_ahub_dai_hw_params(struct snd_pcm_substream *substream,
				     struct snd_pcm_hw_params *params,
				     struct snd_soc_dai *dai)
{
	struct sun50i_ahub *ahub = snd_soc_dai_get_drvdata(dai);
	struct sun50i_ahub_port *port = &ahub->port[dai->id];
	struct regmap *regmap = ahub->regmap;
	bool dsp = sun50i_ahub_fmt_is_dsp(port->fmt);
	unsigned int channels = params_channels(params);
	unsigned int width = params_width(params);
	int dir = substream->stream;
	unsigned int apbif = port->apbif[dir];
	unsigned int id = dai->id;
	unsigned int slots, slot_width, period, offset;
	u32 val, clkd;
	int ret;

	slot_width = port->slot_width ?: params_physical_width(params);
	slots = port->slots ?: (dsp ? channels : 2);

	/* Only the first data line is used */
	if (channels > slots || width > slot_width)
		return -EINVAL;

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

	if (period > FIELD_MAX(AHUB_I2S_FMT0_LRCK_PERIOD) + 1)
		return -EINVAL;

	guard(mutex)(&ahub->lock);

	/* The two directions of a port share its frame layout */
	if ((port->active & ~BIT(dir)) &&
	    (port->cur_slots != slots || port->cur_slot_width != slot_width ||
	     port->cur_width != width))
		return -EBUSY;

	ret = sun50i_ahub_set_clocks(ahub, id, params_rate(params),
				     params_rate(params) * slots * slot_width,
				     port->active & BIT(dir), &clkd);
	if (ret)
		return ret;

	port->active |= BIT(dir);
	port->cur_slots = slots;
	port->cur_slot_width = slot_width;
	port->cur_width = width;

	/*
	 * Take the I2S port and the PCM interface out of reset: their
	 * registers can only be written after this.
	 */
	val = AHUB_MOD_I2S(id);
	if (dir == SNDRV_PCM_STREAM_PLAYBACK)
		val |= AHUB_MOD_APBIF_TX(apbif);
	else
		val |= AHUB_MOD_APBIF_RX(apbif);

	regmap_set_bits(regmap, AHUB_RST, val);
	regmap_set_bits(regmap, AHUB_GAT, val);

	regmap_write(regmap, AHUB_I2S_CLKD(id), clkd);

	sun50i_ahub_set_format(ahub, id, &offset);

	regmap_update_bits(regmap, AHUB_I2S_FMT0(id),
			   AHUB_I2S_FMT0_LRCK_PERIOD | AHUB_I2S_FMT0_SR |
			   AHUB_I2S_FMT0_SW,
			   FIELD_PREP(AHUB_I2S_FMT0_LRCK_PERIOD, period - 1) |
			   FIELD_PREP(AHUB_I2S_FMT0_SR, width / 4 - 1) |
			   FIELD_PREP(AHUB_I2S_FMT0_SW, slot_width / 4 - 1));

	/* MSB first, linear PCM, zeros after the sample in each slot */
	regmap_write(regmap, AHUB_I2S_FMT1(id), AHUB_I2S_FMT1_SEXT);

	val = FIELD_PREP(AHUB_I2S_SLOT_OFFSET, offset) |
	      FIELD_PREP(AHUB_I2S_SLOT_NUM, channels - 1);

	if (dir == SNDRV_PCM_STREAM_PLAYBACK) {
		regmap_update_bits(regmap, AHUB_I2S_CHCFG(id),
				   AHUB_I2S_CHCFG_TX_CHAN_NUM,
				   FIELD_PREP(AHUB_I2S_CHCFG_TX_CHAN_NUM,
					      channels - 1));
		regmap_write(regmap, AHUB_I2S_OUT_SLOT0(id), val |
			     FIELD_PREP(AHUB_I2S_OUT_SLOT_EN,
					GENMASK(channels - 1, 0)));
		regmap_write(regmap, AHUB_I2S_OUT_CH0MAP0(id), 0x76543210);
		regmap_write(regmap, AHUB_I2S_OUT_CH0MAP1(id), 0xfedcba98);

		regmap_update_bits(regmap, AHUB_APBIF_TX_CTL(apbif),
				   AHUB_APBIF_CTL_WS | AHUB_APBIF_CTL_CHAN_NUM,
				   FIELD_PREP(AHUB_APBIF_CTL_WS, width / 4 - 1) |
				   FIELD_PREP(AHUB_APBIF_CTL_CHAN_NUM,
					      channels - 1));
		/* The sample is in the low bits of the FIFO word */
		regmap_set_bits(regmap, AHUB_APBIF_TXFIFO_CTL(apbif),
				AHUB_APBIF_TXFIFO_CTL_TXIM);

		regmap_write(regmap, AHUB_I2S_RXCONT(id),
			     AHUB_SRC_APBIF_TX(apbif));
	} else {
		regmap_update_bits(regmap, AHUB_I2S_CHCFG(id),
				   AHUB_I2S_CHCFG_RX_CHAN_NUM,
				   FIELD_PREP(AHUB_I2S_CHCFG_RX_CHAN_NUM,
					      channels - 1));
		regmap_write(regmap, AHUB_I2S_IN_SLOT(id), val);
		/* One byte per channel: its slot on the first data line */
		regmap_write(regmap, AHUB_I2S_IN_CHMAP0(id), 0x03020100);
		regmap_write(regmap, AHUB_I2S_IN_CHMAP1(id), 0x07060504);

		regmap_update_bits(regmap, AHUB_APBIF_RX_CTL(apbif),
				   AHUB_APBIF_CTL_WS | AHUB_APBIF_CTL_CHAN_NUM,
				   FIELD_PREP(AHUB_APBIF_CTL_WS, width / 4 - 1) |
				   FIELD_PREP(AHUB_APBIF_CTL_CHAN_NUM,
					      channels - 1));
		/* Sign extend the sample to the FIFO word */
		regmap_update_bits(regmap, AHUB_APBIF_RXFIFO_CTL(apbif),
				   AHUB_APBIF_RXFIFO_CTL_RXOM,
				   FIELD_PREP(AHUB_APBIF_RXFIFO_CTL_RXOM, 1));

		regmap_write(regmap, AHUB_APBIF_RXFIFO_CONT(apbif),
			     sun50i_ahub_src_i2s[id]);
		regmap_set_bits(regmap, AHUB_I2S_CTL(id),
				AHUB_I2S_CTL_SDI0_EN);
	}

	/* The vendor driver enables the data output for capture as well */
	regmap_set_bits(regmap, AHUB_I2S_CTL(id),
			AHUB_I2S_CTL_SDO0_EN | AHUB_I2S_CTL_GEN);

	return 0;
}

static int sun50i_ahub_dai_hw_free(struct snd_pcm_substream *substream,
				   struct snd_soc_dai *dai)
{
	struct sun50i_ahub *ahub = snd_soc_dai_get_drvdata(dai);
	struct sun50i_ahub_port *port = &ahub->port[dai->id];
	struct regmap *regmap = ahub->regmap;
	int dir = substream->stream;
	unsigned int apbif = port->apbif[dir];
	unsigned int id = dai->id;
	u32 val;

	guard(mutex)(&ahub->lock);

	if (!(port->active & BIT(dir)))
		return 0;

	port->active &= ~BIT(dir);
	clk_rate_exclusive_put(ahub->mod_clk);

	if (dir == SNDRV_PCM_STREAM_PLAYBACK) {
		regmap_write(regmap, AHUB_I2S_RXCONT(id), 0);
		val = AHUB_MOD_APBIF_TX(apbif);
	} else {
		regmap_clear_bits(regmap, AHUB_I2S_CTL(id),
				  AHUB_I2S_CTL_SDI0_EN);
		regmap_write(regmap, AHUB_APBIF_RXFIFO_CONT(apbif), 0);
		val = AHUB_MOD_APBIF_RX(apbif);
	}

	if (!port->active) {
		regmap_clear_bits(regmap, AHUB_I2S_CTL(id),
				  AHUB_I2S_CTL_SDO0_EN | AHUB_I2S_CTL_GEN);
		regmap_write(regmap, AHUB_I2S_CLKD(id), 0);
		port->clk_rate = 0;
		val |= AHUB_MOD_I2S(id);
	}

	regmap_clear_bits(regmap, AHUB_GAT, val);
	regmap_clear_bits(regmap, AHUB_RST, val);

	return 0;
}

static int sun50i_ahub_dai_trigger(struct snd_pcm_substream *substream,
				   int cmd, struct snd_soc_dai *dai)
{
	struct sun50i_ahub *ahub = snd_soc_dai_get_drvdata(dai);
	struct sun50i_ahub_port *port = &ahub->port[dai->id];
	struct regmap *regmap = ahub->regmap;
	int dir = substream->stream;
	unsigned int apbif = port->apbif[dir];
	unsigned int id = dai->id;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
	case SNDRV_PCM_TRIGGER_PAUSE_RELEASE:
		if (dir == SNDRV_PCM_STREAM_PLAYBACK) {
			regmap_set_bits(regmap, AHUB_APBIF_TXFIFO_CTL(apbif),
					AHUB_APBIF_FIFO_CTL_FLUSH);
			regmap_set_bits(regmap, AHUB_I2S_CTL(id),
					AHUB_I2S_CTL_TXEN);
			regmap_set_bits(regmap, AHUB_APBIF_TX_CTL(apbif),
					AHUB_APBIF_CTL_START);
			regmap_set_bits(regmap, AHUB_APBIF_TX_IRQ_CTL(apbif),
					AHUB_APBIF_IRQ_CTL_DRQ);
		} else {
			regmap_set_bits(regmap, AHUB_APBIF_RXFIFO_CTL(apbif),
					AHUB_APBIF_FIFO_CTL_FLUSH);
			regmap_set_bits(regmap, AHUB_APBIF_RX_CTL(apbif),
					AHUB_APBIF_CTL_START);
			regmap_set_bits(regmap, AHUB_APBIF_RX_IRQ_CTL(apbif),
					AHUB_APBIF_IRQ_CTL_DRQ);
			regmap_set_bits(regmap, AHUB_I2S_CTL(id),
					AHUB_I2S_CTL_RXEN);
		}
		break;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
		if (dir == SNDRV_PCM_STREAM_PLAYBACK) {
			regmap_clear_bits(regmap, AHUB_APBIF_TX_IRQ_CTL(apbif),
					  AHUB_APBIF_IRQ_CTL_DRQ);
			regmap_clear_bits(regmap, AHUB_APBIF_TX_CTL(apbif),
					  AHUB_APBIF_CTL_START);
			regmap_clear_bits(regmap, AHUB_I2S_CTL(id),
					  AHUB_I2S_CTL_TXEN);
		} else {
			regmap_clear_bits(regmap, AHUB_I2S_CTL(id),
					  AHUB_I2S_CTL_RXEN);
			regmap_clear_bits(regmap, AHUB_APBIF_RX_IRQ_CTL(apbif),
					  AHUB_APBIF_IRQ_CTL_DRQ);
			regmap_clear_bits(regmap, AHUB_APBIF_RX_CTL(apbif),
					  AHUB_APBIF_CTL_START);
		}
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const struct snd_soc_dai_ops sun50i_ahub_dai_ops = {
	.set_fmt	= sun50i_ahub_dai_set_fmt,
	.set_sysclk	= sun50i_ahub_dai_set_sysclk,
	.set_tdm_slot	= sun50i_ahub_dai_set_tdm_slot,
	.startup	= sun50i_ahub_dai_startup,
	.hw_params	= sun50i_ahub_dai_hw_params,
	.hw_free	= sun50i_ahub_dai_hw_free,
	.trigger	= sun50i_ahub_dai_trigger,
};

#define SUN50I_AHUB_RATES	SNDRV_PCM_RATE_8000_192000
#define SUN50I_AHUB_FORMATS	(SNDRV_PCM_FMTBIT_S16_LE | \
				 SNDRV_PCM_FMTBIT_S24_LE | \
				 SNDRV_PCM_FMTBIT_S32_LE)

#define SUN50I_AHUB_DAI(_id)						\
	{								\
		.name = "i2s" #_id,					\
		.id = _id,						\
		.playback = {						\
			.stream_name = "I2S" #_id " Playback",		\
			.channels_min = 1,				\
			.channels_max = 8,				\
			.rates = SUN50I_AHUB_RATES,			\
			.formats = SUN50I_AHUB_FORMATS,			\
		},							\
		.capture = {						\
			.stream_name = "I2S" #_id " Capture",		\
			.channels_min = 1,				\
			.channels_max = 8,				\
			.rates = SUN50I_AHUB_RATES,			\
			.formats = SUN50I_AHUB_FORMATS,			\
		},							\
		.ops = &sun50i_ahub_dai_ops,				\
		.symmetric_rate = 1,					\
		.symmetric_sample_bits = 1,				\
	}

static struct snd_soc_dai_driver sun50i_ahub_dais[AHUB_NUM_I2S] = {
	SUN50I_AHUB_DAI(0),
	SUN50I_AHUB_DAI(1),
	SUN50I_AHUB_DAI(2),
	SUN50I_AHUB_DAI(3),
};

static const struct regmap_config sun50i_ahub_regmap_config = {
	.reg_bits	= 32,
	.reg_stride	= 4,
	.val_bits	= 32,
	.max_register	= AHUB_MAX_REG,
};

static int sun50i_ahub_runtime_resume(struct device *dev)
{
	struct sun50i_ahub *ahub = dev_get_drvdata(dev);
	int ret;

	ret = clk_prepare_enable(ahub->bus_clk);
	if (ret)
		return ret;

	ret = clk_prepare_enable(ahub->mod_clk);
	if (ret) {
		clk_disable_unprepare(ahub->bus_clk);
		return ret;
	}

	/* Feed the HDMI transmitter from I2S1 */
	regmap_write(ahub->regmap, AHUB_CTL, AHUB_CTL_HDMI_SRC_SEL);

	return 0;
}

static int sun50i_ahub_runtime_suspend(struct device *dev)
{
	struct sun50i_ahub *ahub = dev_get_drvdata(dev);

	clk_disable_unprepare(ahub->mod_clk);
	clk_disable_unprepare(ahub->bus_clk);

	return 0;
}

static void sun50i_ahub_disable(void *data)
{
	sun50i_ahub_runtime_suspend(data);
}

static int sun50i_ahub_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct sun50i_ahub *ahub;
	struct resource *res;
	void __iomem *base;
	int ret;

	ahub = devm_kzalloc(dev, sizeof(*ahub), GFP_KERNEL);
	if (!ahub)
		return -ENOMEM;

	ahub->dev = dev;
	platform_set_drvdata(pdev, ahub);

	ret = devm_mutex_init(dev, &ahub->lock);
	if (ret)
		return ret;

	base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(base))
		return PTR_ERR(base);

	ahub->base = res->start;

	ahub->regmap = devm_regmap_init_mmio(dev, base,
					     &sun50i_ahub_regmap_config);
	if (IS_ERR(ahub->regmap))
		return PTR_ERR(ahub->regmap);

	ahub->bus_clk = devm_clk_get(dev, "bus");
	if (IS_ERR(ahub->bus_clk))
		return dev_err_probe(dev, PTR_ERR(ahub->bus_clk),
				     "failed to get the bus clock\n");

	ahub->mod_clk = devm_clk_get(dev, "mod");
	if (IS_ERR(ahub->mod_clk))
		return dev_err_probe(dev, PTR_ERR(ahub->mod_clk),
				     "failed to get the module clock\n");

	/* The registers keep their values while the clocks are off */
	rst = devm_reset_control_get_exclusive_deasserted(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst),
				     "failed to get the reset\n");

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	if (!pm_runtime_enabled(dev)) {
		ret = sun50i_ahub_runtime_resume(dev);
		if (ret)
			return ret;

		ret = devm_add_action_or_reset(dev, sun50i_ahub_disable, dev);
		if (ret)
			return ret;
	}

	return devm_snd_soc_register_component(dev, &sun50i_ahub_component,
					       sun50i_ahub_dais,
					       ARRAY_SIZE(sun50i_ahub_dais));
}

static const struct of_device_id sun50i_ahub_of_match[] = {
	{ .compatible = "allwinner,sun50i-h616-ahub" },
	{ }
};
MODULE_DEVICE_TABLE(of, sun50i_ahub_of_match);

static const struct dev_pm_ops sun50i_ahub_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
	RUNTIME_PM_OPS(sun50i_ahub_runtime_suspend,
		       sun50i_ahub_runtime_resume, NULL)
};

static struct platform_driver sun50i_ahub_driver = {
	.probe	= sun50i_ahub_probe,
	.driver	= {
		.name		= "sun50i-h616-ahub",
		.of_match_table	= sun50i_ahub_of_match,
		.pm		= pm_ptr(&sun50i_ahub_pm_ops),
	},
};
module_platform_driver(sun50i_ahub_driver);

MODULE_DESCRIPTION("Allwinner H616 Audio Hub driver");
MODULE_LICENSE("GPL");
