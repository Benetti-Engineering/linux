// SPDX-License-Identifier: GPL-2.0
/*
 * Espressif ESP32-S31 I2S controller
 *
 * Copyright (C) 2026 Benetti Engineering sas
 *
 * Author: Giulio Benetti <giulio.benetti@benettiengineering.com>
 *
 * The controller has a transmitter and a receiver, each with its own clock
 * and its own BCK and WS. Only the standard two-slot mode with the SoC
 * providing the clocks is implemented: the transmitter generates BCK and WS
 * and the receiver takes them from it inside the controller, the way the
 * vendor driver runs a full-duplex port. The transmitter therefore also runs,
 * without data, while only capturing.
 *
 * The module clocks are in HP_SYS_CLKRST, not in the controller: a source
 * select and a fractional divider N + b/a giving the master clock, from
 * which the controller divides BCK by an integer.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/spinlock.h>

#include <sound/dmaengine_pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

/* Controller registers */
#define ESP_I2S_INT_ENA			0x14
#define ESP_I2S_RX_CONF			0x20
#define ESP_I2S_TX_CONF			0x24
#define ESP_I2S_RX_CONF1		0x28
#define ESP_I2S_TX_CONF1		0x2c
#define ESP_I2S_RX_PDM2PCM_CONF		0x4c
#define ESP_I2S_RX_TDM_CTRL		0x50
#define ESP_I2S_TX_TDM_CTRL		0x54
#define ESP_I2S_RXEOF_NUM		0x64

/* RX_CONF and TX_CONF: bits the two registers have in common */
#define ESP_I2S_CONF_RESET		BIT(0)
#define ESP_I2S_CONF_FIFO_RESET		BIT(1)
#define ESP_I2S_CONF_START		BIT(2)
#define ESP_I2S_CONF_SLAVE_MOD		BIT(3)
#define ESP_I2S_CONF_MONO		BIT(6)
#define ESP_I2S_CONF_BIG_ENDIAN		BIT(7)
#define ESP_I2S_CONF_UPDATE		BIT(8)
#define ESP_I2S_CONF_MSB_SHIFT		BIT(13)
#define ESP_I2S_CONF_LEFT_ALIGN		BIT(15)
#define ESP_I2S_CONF_WS_IDLE_POL	BIT(17)
#define ESP_I2S_CONF_BIT_ORDER		BIT(18)
#define ESP_I2S_CONF_TDM_EN		BIT(19)
#define ESP_I2S_CONF_PDM_EN		BIT(20)
#define ESP_I2S_CONF_BCK_DIV_NUM	GENMASK(26, 21)

/* TX_CONF only */
#define ESP_I2S_TX_CONF_STOP_EN		BIT(4)
#define ESP_I2S_TX_CONF_CHAN_EQUAL	BIT(5)
#define ESP_I2S_TX_CONF_SIG_LOOPBACK	BIT(30)

/* RX_CONF1 and TX_CONF1 */
#define ESP_I2S_CONF1_TDM_WS_WIDTH	GENMASK(8, 0)
#define ESP_I2S_CONF1_BITS_MOD		GENMASK(18, 14)
#define ESP_I2S_CONF1_HALF_SAMPLE_BITS	GENMASK(26, 19)
#define ESP_I2S_CONF1_TDM_CHAN_BITS	GENMASK(31, 27)

#define ESP_I2S_RX_PDM2PCM_EN		BIT(19)

/* RX_TDM_CTRL and TX_TDM_CTRL */
#define ESP_I2S_TDM_CHAN_EN		GENMASK(15, 0)
#define ESP_I2S_TDM_TOT_CHAN_NUM	GENMASK(19, 16)
#define ESP_I2S_TX_TDM_SKIP_MSK_EN	BIT(20)

#define ESP_I2S_RX_EOF_NUM		GENMASK(15, 0)

/*
 * HP_SYS_CLKRST I2Sn_RX_CTRL0, I2Sn_RX_DIV_CTRL0, I2Sn_TX_CTRL0 and
 * I2Sn_TX_DIV_CTRL0, as offsets from the first one.
 */
#define ESP_I2S_CLKRST_RX_CTRL		0x0
#define ESP_I2S_CLKRST_TX_CTRL		0x8
#define ESP_I2S_CLKRST_DIV_CTRL		0x4	/* from RX_CTRL or TX_CTRL */
#define ESP_I2S_CLK_EN			BIT(0)
#define ESP_I2S_CLK_SRC_SEL		GENMASK(2, 1)
#define ESP_I2S_CLK_SRC_XTAL		0
#define ESP_I2S_CLK_DIV_N		GENMASK(10, 3)
/* In RX_CTRL only: the master clock pad follows the TX clock, not the RX one */
#define ESP_I2S_MST_CLK_SEL_TX		BIT(11)
#define ESP_I2S_CLK_DIV_X		GENMASK(8, 0)
#define ESP_I2S_CLK_DIV_Y		GENMASK(17, 9)
#define ESP_I2S_CLK_DIV_Z		GENMASK(26, 18)
#define ESP_I2S_CLK_DIV_YN1		BIT(27)

/* Limits of the master clock divider N + b/a */
#define ESP_I2S_CLK_DIV_N_MAX		256
#define ESP_I2S_CLK_DIV_AB_MAX		512

/* The master clock the vendor driver defaults to, as a multiple of the rate */
#define ESP_I2S_MCLK_FS			256

/*
 * BCK is the master clock divided by an integer. The receiver samples the
 * looped back BCK with its own copy of the master clock and the vendor driver
 * measured that it needs at least four master clock cycles per bit.
 */
#define ESP_I2S_BCK_DIV_MIN		4
#define ESP_I2S_BCK_DIV_MAX		64

#define ESP_I2S_UPDATE_TIMEOUT_US	1000

/*
 * One DMA descriptor holds at most 4092 bytes and the DMA driver uses one per
 * period. The buffers come from the DMA pool the whole system shares, so keep
 * them small.
 */
#define ESP_I2S_PERIOD_BYTES_MAX	4092
#define ESP_I2S_BUFFER_BYTES_MAX	(32 * 1024)
#define ESP_I2S_BUFFER_BYTES_PREALLOC	(16 * 1024)

struct esp_i2s {
	struct device *dev;
	void __iomem *base;
	struct regmap *clkrst;
	unsigned int clkrst_reg;
	struct clk *clk_src;

	/* Format, clock setup and the open and configured stream counts */
	struct mutex cfg_lock;
	unsigned int fmt;
	unsigned int sysclk;
	unsigned int rate;
	unsigned int width;
	unsigned int open;
	unsigned int configured;

	/* Controller registers and the streams being run */
	spinlock_t lock;
	unsigned int running;
};

static void esp_i2s_update_bits(struct esp_i2s *i2s, unsigned int reg,
				u32 mask, u32 val)
{
	u32 tmp = readl(i2s->base + reg);

	tmp &= ~mask;
	tmp |= val;
	writel(tmp, i2s->base + reg);
}

/* The reset bits do not clear themselves. */
static void esp_i2s_pulse(struct esp_i2s *i2s, unsigned int reg, u32 bit)
{
	esp_i2s_update_bits(i2s, reg, bit, bit);
	esp_i2s_update_bits(i2s, reg, bit, 0);
}

/* Latch the configuration into the clock domain of the module. */
static int esp_i2s_update(struct esp_i2s *i2s, unsigned int reg)
{
	u32 val;

	esp_i2s_update_bits(i2s, reg, ESP_I2S_CONF_UPDATE, ESP_I2S_CONF_UPDATE);

	return readl_poll_timeout_atomic(i2s->base + reg, val,
					 !(val & ESP_I2S_CONF_UPDATE), 1,
					 ESP_I2S_UPDATE_TIMEOUT_US);
}

/*
 * Closest N + b/a to src / mclk, the way the vendor HAL searches it: every
 * denominator is tried, and the integer part is rounded up when the fraction
 * is too close to one for the denominator range.
 */
static int esp_i2s_calc_mclk_div(unsigned long src, unsigned long mclk,
				 u32 *div_n, u32 *div_a, u32 *div_b)
{
	u32 n = src / mclk;
	u32 rem = src % mclk;
	u32 min = U32_MAX;
	u32 a, b, diff;

	*div_a = 2;
	*div_b = 0;

	if (rem) {
		if (rem < mclk - mclk / (ESP_I2S_CLK_DIV_AB_MAX - 1) * 2) {
			for (a = 2; min && a < ESP_I2S_CLK_DIV_AB_MAX; a++) {
				b = DIV_ROUND_CLOSEST_ULL((u64)a * rem, mclk);
				diff = abs_diff((u64)mclk * b, (u64)rem * a);
				if (diff < min) {
					*div_a = a;
					*div_b = b;
					min = diff;
				}
			}
		} else {
			n++;
		}
	}

	/* A fraction of one is the next integer. */
	if (*div_b >= *div_a) {
		*div_b = 0;
		n++;
	}

	if (!n || n >= ESP_I2S_CLK_DIV_N_MAX)
		return -EINVAL;

	*div_n = n;

	return 0;
}

/*
 * The fraction b/a is not programmed as such but as the pattern of the
 * cycles to stretch. The order of the writes is the one of the vendor HAL,
 * which goes through a small integer divider first to work around a
 * "double division" problem of the hardware.
 */
static void esp_i2s_write_mclk_div(struct esp_i2s *i2s, unsigned int ctrl,
				   u32 div_n, u32 div_a, u32 div_b)
{
	unsigned int reg = i2s->clkrst_reg + ctrl;
	unsigned int div = reg + ESP_I2S_CLKRST_DIV_CTRL;
	u32 x = 0, y = 0, z = 0, yn1 = 0;

	if (div_a && div_b) {
		yn1 = div_b * 2 > div_a;
		z = yn1 ? div_a - div_b : div_b;
		x = div_a / z - 1;
		y = div_a % z;
	}

	regmap_update_bits(i2s->clkrst, reg, ESP_I2S_CLK_DIV_N,
			   FIELD_PREP(ESP_I2S_CLK_DIV_N, 2));
	regmap_update_bits(i2s->clkrst, div, ESP_I2S_CLK_DIV_YN1, 0);
	regmap_update_bits(i2s->clkrst, div, ESP_I2S_CLK_DIV_Y,
			   FIELD_PREP(ESP_I2S_CLK_DIV_Y, 1));
	regmap_update_bits(i2s->clkrst, div, ESP_I2S_CLK_DIV_Z, 0);
	regmap_update_bits(i2s->clkrst, div, ESP_I2S_CLK_DIV_X, 0);

	regmap_update_bits(i2s->clkrst, div, ESP_I2S_CLK_DIV_YN1,
			   FIELD_PREP(ESP_I2S_CLK_DIV_YN1, yn1));
	regmap_update_bits(i2s->clkrst, div, ESP_I2S_CLK_DIV_Z,
			   FIELD_PREP(ESP_I2S_CLK_DIV_Z, z));
	regmap_update_bits(i2s->clkrst, div, ESP_I2S_CLK_DIV_Y,
			   FIELD_PREP(ESP_I2S_CLK_DIV_Y, y));
	regmap_update_bits(i2s->clkrst, div, ESP_I2S_CLK_DIV_X,
			   FIELD_PREP(ESP_I2S_CLK_DIV_X, x));
	regmap_update_bits(i2s->clkrst, reg, ESP_I2S_CLK_DIV_N,
			   FIELD_PREP(ESP_I2S_CLK_DIV_N, div_n));
}

/*
 * Program the clocks and the frame of both the transmitter and the receiver:
 * the transmitter makes BCK and WS in every case, and the receiver needs the
 * same master clock to sample them.
 */
static int esp_i2s_configure(struct esp_i2s *i2s, unsigned int rate,
			     unsigned int width)
{
	unsigned long src = clk_get_rate(i2s->clk_src);
	unsigned long bclk = rate * width * 2;
	unsigned long mclk = i2s->sysclk ?: rate * ESP_I2S_MCLK_FS;
	u32 div_n, div_a, div_b, bck_div;
	u32 conf, conf1, tdm, ws_width;
	unsigned long flags;
	bool msb_shift, ws_pol;
	int ret;

	if (mclk % bclk) {
		dev_err(i2s->dev, "master clock %lu Hz is not a multiple of BCK %lu Hz\n",
			mclk, bclk);
		return -EINVAL;
	}

	bck_div = mclk / bclk;
	if (bck_div < ESP_I2S_BCK_DIV_MIN || bck_div > ESP_I2S_BCK_DIV_MAX) {
		dev_err(i2s->dev, "unsupported master clock to BCK ratio %u\n",
			bck_div);
		return -EINVAL;
	}

	/* The vendor driver refuses a divider below 1.99. */
	if ((u64)src * 100 <= (u64)mclk * 199)
		return -EINVAL;

	ret = esp_i2s_calc_mclk_div(src, mclk, &div_n, &div_a, &div_b);
	if (ret)
		return ret;

	regmap_update_bits(i2s->clkrst, i2s->clkrst_reg + ESP_I2S_CLKRST_TX_CTRL,
			   ESP_I2S_CLK_EN | ESP_I2S_CLK_SRC_SEL,
			   ESP_I2S_CLK_EN |
			   FIELD_PREP(ESP_I2S_CLK_SRC_SEL, ESP_I2S_CLK_SRC_XTAL));
	regmap_update_bits(i2s->clkrst, i2s->clkrst_reg + ESP_I2S_CLKRST_RX_CTRL,
			   ESP_I2S_CLK_EN | ESP_I2S_CLK_SRC_SEL |
			   ESP_I2S_MST_CLK_SEL_TX,
			   ESP_I2S_CLK_EN | ESP_I2S_MST_CLK_SEL_TX |
			   FIELD_PREP(ESP_I2S_CLK_SRC_SEL, ESP_I2S_CLK_SRC_XTAL));
	esp_i2s_write_mclk_div(i2s, ESP_I2S_CLKRST_TX_CTRL, div_n, div_a, div_b);
	esp_i2s_write_mclk_div(i2s, ESP_I2S_CLKRST_RX_CTRL, div_n, div_a, div_b);

	/*
	 * I2S and DSP_A delay the data by one bit. Only I2S starts the frame
	 * with WS low. WS toggles every slot, or in the DSP formats is a pulse
	 * of one bit at the start of the frame.
	 */
	switch (i2s->fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_LEFT_J:
		msb_shift = false;
		ws_pol = true;
		ws_width = width;
		break;
	case SND_SOC_DAIFMT_DSP_A:
		msb_shift = true;
		ws_pol = true;
		ws_width = 1;
		break;
	case SND_SOC_DAIFMT_DSP_B:
		msb_shift = false;
		ws_pol = true;
		ws_width = 1;
		break;
	default:
		msb_shift = true;
		ws_pol = false;
		ws_width = width;
		break;
	}
	if ((i2s->fmt & SND_SOC_DAIFMT_INV_MASK) == SND_SOC_DAIFMT_NB_IF)
		ws_pol = !ws_pol;

	conf = ESP_I2S_CONF_LEFT_ALIGN | ESP_I2S_CONF_TDM_EN |
	       FIELD_PREP(ESP_I2S_CONF_BCK_DIV_NUM, bck_div - 1);
	if (msb_shift)
		conf |= ESP_I2S_CONF_MSB_SHIFT;
	if (ws_pol)
		conf |= ESP_I2S_CONF_WS_IDLE_POL;

	/* Two slots as wide as the samples. */
	conf1 = FIELD_PREP(ESP_I2S_CONF1_TDM_WS_WIDTH, ws_width - 1) |
		FIELD_PREP(ESP_I2S_CONF1_BITS_MOD, width - 1) |
		FIELD_PREP(ESP_I2S_CONF1_HALF_SAMPLE_BITS, width - 1) |
		FIELD_PREP(ESP_I2S_CONF1_TDM_CHAN_BITS, width - 1);

	tdm = FIELD_PREP(ESP_I2S_TDM_CHAN_EN, 0x3) |
	      FIELD_PREP(ESP_I2S_TDM_TOT_CHAN_NUM, 1);

	spin_lock_irqsave(&i2s->lock, flags);

	esp_i2s_pulse(i2s, ESP_I2S_TX_CONF, ESP_I2S_CONF_RESET);
	esp_i2s_update_bits(i2s, ESP_I2S_TX_CONF,
			    ESP_I2S_CONF_SLAVE_MOD | ESP_I2S_CONF_MONO |
			    ESP_I2S_TX_CONF_CHAN_EQUAL |
			    ESP_I2S_CONF_BIG_ENDIAN | ESP_I2S_CONF_MSB_SHIFT |
			    ESP_I2S_CONF_LEFT_ALIGN | ESP_I2S_CONF_WS_IDLE_POL |
			    ESP_I2S_CONF_BIT_ORDER | ESP_I2S_CONF_TDM_EN |
			    ESP_I2S_CONF_PDM_EN | ESP_I2S_CONF_BCK_DIV_NUM |
			    ESP_I2S_TX_CONF_SIG_LOOPBACK,
			    conf | ESP_I2S_TX_CONF_SIG_LOOPBACK);
	writel(conf1, i2s->base + ESP_I2S_TX_CONF1);
	esp_i2s_update_bits(i2s, ESP_I2S_TX_TDM_CTRL,
			    ESP_I2S_TDM_CHAN_EN | ESP_I2S_TDM_TOT_CHAN_NUM |
			    ESP_I2S_TX_TDM_SKIP_MSK_EN, tdm);

	esp_i2s_pulse(i2s, ESP_I2S_RX_CONF, ESP_I2S_CONF_RESET);
	esp_i2s_update_bits(i2s, ESP_I2S_RX_CONF,
			    ESP_I2S_CONF_SLAVE_MOD | ESP_I2S_CONF_MONO |
			    ESP_I2S_CONF_BIG_ENDIAN | ESP_I2S_CONF_MSB_SHIFT |
			    ESP_I2S_CONF_LEFT_ALIGN | ESP_I2S_CONF_WS_IDLE_POL |
			    ESP_I2S_CONF_BIT_ORDER | ESP_I2S_CONF_TDM_EN |
			    ESP_I2S_CONF_PDM_EN | ESP_I2S_CONF_BCK_DIV_NUM,
			    conf | ESP_I2S_CONF_SLAVE_MOD);
	writel(conf1, i2s->base + ESP_I2S_RX_CONF1);
	esp_i2s_update_bits(i2s, ESP_I2S_RX_TDM_CTRL,
			    ESP_I2S_TDM_CHAN_EN | ESP_I2S_TDM_TOT_CHAN_NUM,
			    tdm);
	esp_i2s_update_bits(i2s, ESP_I2S_RX_PDM2PCM_CONF,
			    ESP_I2S_RX_PDM2PCM_EN, 0);

	spin_unlock_irqrestore(&i2s->lock, flags);

	return 0;
}

static int esp_i2s_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct esp_i2s *i2s = snd_soc_dai_get_drvdata(dai);

	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_BP_FP)
		return -EINVAL;

	switch (fmt & SND_SOC_DAIFMT_FORMAT_MASK) {
	case SND_SOC_DAIFMT_I2S:
	case SND_SOC_DAIFMT_LEFT_J:
	case SND_SOC_DAIFMT_DSP_A:
	case SND_SOC_DAIFMT_DSP_B:
		break;
	default:
		return -EINVAL;
	}

	/* BCK can only be inverted in the GPIO matrix. */
	switch (fmt & SND_SOC_DAIFMT_INV_MASK) {
	case SND_SOC_DAIFMT_NB_NF:
	case SND_SOC_DAIFMT_NB_IF:
		break;
	default:
		return -EINVAL;
	}

	mutex_lock(&i2s->cfg_lock);
	i2s->fmt = fmt;
	mutex_unlock(&i2s->cfg_lock);

	return 0;
}

static int esp_i2s_set_sysclk(struct snd_soc_dai *dai, int clk_id,
			      unsigned int freq, int dir)
{
	struct esp_i2s *i2s = snd_soc_dai_get_drvdata(dai);

	/*
	 * The master clock is always generated here, so an input clock has no
	 * meaning. simple-card passes the rate of the first clock of the node,
	 * the bus clock, as one.
	 */
	if (dir != SND_SOC_CLOCK_OUT)
		return 0;

	mutex_lock(&i2s->cfg_lock);
	i2s->sysclk = freq;
	mutex_unlock(&i2s->cfg_lock);

	return 0;
}

static int esp_i2s_startup(struct snd_pcm_substream *substream,
			   struct snd_soc_dai *dai)
{
	struct esp_i2s *i2s = snd_soc_dai_get_drvdata(dai);

	mutex_lock(&i2s->cfg_lock);
	i2s->open++;
	mutex_unlock(&i2s->cfg_lock);

	return 0;
}

static void esp_i2s_shutdown(struct snd_pcm_substream *substream,
			     struct snd_soc_dai *dai)
{
	struct esp_i2s *i2s = snd_soc_dai_get_drvdata(dai);

	mutex_lock(&i2s->cfg_lock);
	if (!--i2s->open) {
		regmap_update_bits(i2s->clkrst,
				   i2s->clkrst_reg + ESP_I2S_CLKRST_TX_CTRL,
				   ESP_I2S_CLK_EN, 0);
		regmap_update_bits(i2s->clkrst,
				   i2s->clkrst_reg + ESP_I2S_CLKRST_RX_CTRL,
				   ESP_I2S_CLK_EN, 0);
	}
	mutex_unlock(&i2s->cfg_lock);
}

static int esp_i2s_hw_params(struct snd_pcm_substream *substream,
			     struct snd_pcm_hw_params *params,
			     struct snd_soc_dai *dai)
{
	struct esp_i2s *i2s = snd_soc_dai_get_drvdata(dai);
	unsigned int rate = params_rate(params);
	unsigned int width = params_width(params);
	int ret = 0;

	mutex_lock(&i2s->cfg_lock);

	if (i2s->configured & ~BIT(substream->stream)) {
		/* The other direction owns the clocks: they are shared. */
		if (rate != i2s->rate || width != i2s->width)
			ret = -EINVAL;
	} else {
		ret = esp_i2s_configure(i2s, rate, width);
	}
	if (ret)
		goto out;

	i2s->rate = rate;
	i2s->width = width;
	i2s->configured |= BIT(substream->stream);

	/*
	 * The receiver ends a DMA frame every RX_EOF_NUM bytes, and the DMA
	 * driver reports a period on each of them. The register description
	 * counts in samples, the vendor driver writes bytes: follow the
	 * driver.
	 */
	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE)
		writel(FIELD_PREP(ESP_I2S_RX_EOF_NUM,
				  params_period_bytes(params)),
		       i2s->base + ESP_I2S_RXEOF_NUM);

out:
	mutex_unlock(&i2s->cfg_lock);

	return ret;
}

static int esp_i2s_hw_free(struct snd_pcm_substream *substream,
			   struct snd_soc_dai *dai)
{
	struct esp_i2s *i2s = snd_soc_dai_get_drvdata(dai);

	mutex_lock(&i2s->cfg_lock);
	i2s->configured &= ~BIT(substream->stream);
	mutex_unlock(&i2s->cfg_lock);

	return 0;
}

/*
 * The vendor driver resets the module and its FIFO before it starts the DMA
 * and the module after it. The DMA is started between prepare and the DAI
 * trigger, so the resets are done here.
 */
static int esp_i2s_prepare(struct snd_pcm_substream *substream,
			   struct snd_soc_dai *dai)
{
	struct esp_i2s *i2s = snd_soc_dai_get_drvdata(dai);
	unsigned long flags;

	spin_lock_irqsave(&i2s->lock, flags);
	if (substream->stream == SNDRV_PCM_STREAM_CAPTURE) {
		esp_i2s_pulse(i2s, ESP_I2S_RX_CONF, ESP_I2S_CONF_RESET);
		esp_i2s_pulse(i2s, ESP_I2S_RX_CONF, ESP_I2S_CONF_FIFO_RESET);
	} else if (!i2s->running) {
		/* Not while the transmitter clocks a running capture. */
		esp_i2s_pulse(i2s, ESP_I2S_TX_CONF, ESP_I2S_CONF_RESET);
		esp_i2s_pulse(i2s, ESP_I2S_TX_CONF, ESP_I2S_CONF_FIFO_RESET);
	}
	spin_unlock_irqrestore(&i2s->lock, flags);

	return 0;
}

/*
 * Start the transmitter. For playback it is left to pause BCK and WS while
 * its FIFO is empty, which is the reset default and what the vendor driver
 * runs with. When it only clocks the receiver it has no data at all, so it
 * must keep them running.
 */
static int esp_i2s_start_tx(struct esp_i2s *i2s, bool clock_only)
{
	int ret;

	if (clock_only) {
		esp_i2s_pulse(i2s, ESP_I2S_TX_CONF, ESP_I2S_CONF_RESET);
		esp_i2s_pulse(i2s, ESP_I2S_TX_CONF, ESP_I2S_CONF_FIFO_RESET);
	}
	esp_i2s_update_bits(i2s, ESP_I2S_TX_CONF, ESP_I2S_TX_CONF_STOP_EN,
			    clock_only ? 0 : ESP_I2S_TX_CONF_STOP_EN);

	ret = esp_i2s_update(i2s, ESP_I2S_TX_CONF);
	if (ret)
		return ret;

	esp_i2s_update_bits(i2s, ESP_I2S_TX_CONF, ESP_I2S_CONF_START,
			    ESP_I2S_CONF_START);

	return 0;
}

static int esp_i2s_start(struct esp_i2s *i2s, int stream)
{
	int ret;

	if (stream == SNDRV_PCM_STREAM_CAPTURE) {
		ret = esp_i2s_update(i2s, ESP_I2S_RX_CONF);
		if (ret)
			return ret;

		esp_i2s_update_bits(i2s, ESP_I2S_RX_CONF, ESP_I2S_CONF_START,
				    ESP_I2S_CONF_START);
	}

	/*
	 * A playback that starts while the transmitter already clocks a
	 * capture feeds a running transmitter. The vendor driver never does
	 * that and whether the first sample then lands in the left slot could
	 * not be checked.
	 */
	if (!i2s->running) {
		ret = esp_i2s_start_tx(i2s, stream == SNDRV_PCM_STREAM_CAPTURE);
		if (ret) {
			esp_i2s_update_bits(i2s, ESP_I2S_RX_CONF,
					    ESP_I2S_CONF_START, 0);
			return ret;
		}
	}

	i2s->running |= BIT(stream);

	return 0;
}

static void esp_i2s_stop(struct esp_i2s *i2s, int stream)
{
	if (!(i2s->running & BIT(stream)))
		return;

	i2s->running &= ~BIT(stream);

	if (stream == SNDRV_PCM_STREAM_CAPTURE)
		esp_i2s_update_bits(i2s, ESP_I2S_RX_CONF, ESP_I2S_CONF_START, 0);

	if (!i2s->running) {
		esp_i2s_update_bits(i2s, ESP_I2S_TX_CONF, ESP_I2S_CONF_START, 0);
	} else if (stream == SNDRV_PCM_STREAM_PLAYBACK) {
		/* Keep clocking the capture once the FIFO has drained. */
		esp_i2s_update_bits(i2s, ESP_I2S_TX_CONF,
				    ESP_I2S_TX_CONF_STOP_EN, 0);
		esp_i2s_update(i2s, ESP_I2S_TX_CONF);
	}
}

static int esp_i2s_trigger(struct snd_pcm_substream *substream, int cmd,
			   struct snd_soc_dai *dai)
{
	struct esp_i2s *i2s = snd_soc_dai_get_drvdata(dai);
	unsigned long flags;
	int ret = 0;

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		spin_lock_irqsave(&i2s->lock, flags);
		ret = esp_i2s_start(i2s, substream->stream);
		spin_unlock_irqrestore(&i2s->lock, flags);
		if (ret)
			dev_err(i2s->dev, "failed to start the %s: %d\n",
				snd_pcm_direction_name(substream->stream), ret);
		break;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		spin_lock_irqsave(&i2s->lock, flags);
		esp_i2s_stop(i2s, substream->stream);
		spin_unlock_irqrestore(&i2s->lock, flags);
		break;
	default:
		ret = -EINVAL;
		break;
	}

	return ret;
}

static const struct snd_soc_dai_ops esp_i2s_dai_ops = {
	.set_fmt = esp_i2s_set_fmt,
	.set_sysclk = esp_i2s_set_sysclk,
	.startup = esp_i2s_startup,
	.shutdown = esp_i2s_shutdown,
	.hw_params = esp_i2s_hw_params,
	.hw_free = esp_i2s_hw_free,
	.prepare = esp_i2s_prepare,
	.trigger = esp_i2s_trigger,
};

#define ESP_I2S_FORMATS	(SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S32_LE)

static struct snd_soc_dai_driver esp_i2s_dai = {
	.name = "esp32s31-i2s",
	.playback = {
		.stream_name = "Playback",
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_8000_48000,
		.formats = ESP_I2S_FORMATS,
	},
	.capture = {
		.stream_name = "Capture",
		.channels_min = 2,
		.channels_max = 2,
		.rates = SNDRV_PCM_RATE_8000_48000,
		.formats = ESP_I2S_FORMATS,
	},
	.ops = &esp_i2s_dai_ops,
	.symmetric_rate = 1,
	.symmetric_sample_bits = 1,
};

static const struct snd_soc_component_driver esp_i2s_component = {
	.name = "esp32s31-i2s",
	.legacy_dai_naming = 1,
};

static const struct snd_pcm_hardware esp_i2s_pcm_hardware = {
	.info = SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID |
		SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER |
		SNDRV_PCM_INFO_BATCH,
	.period_bytes_min = 256,
	.period_bytes_max = ESP_I2S_PERIOD_BYTES_MAX,
	.periods_min = 2,
	.periods_max = ESP_I2S_BUFFER_BYTES_MAX / 256,
	.buffer_bytes_max = ESP_I2S_BUFFER_BYTES_MAX,
};

/* The DMA needs no slave configuration: no .prepare_slave_config. */
static const struct snd_dmaengine_pcm_config esp_i2s_pcm_config = {
	.pcm_hardware = &esp_i2s_pcm_hardware,
	.prealloc_buffer_size = ESP_I2S_BUFFER_BYTES_PREALLOC,
};

static void esp_i2s_assert_reset(void *data)
{
	reset_control_assert(data);
}

static int esp_i2s_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct esp_i2s *i2s;
	struct clk *clk;
	int ret;

	i2s = devm_kzalloc(dev, sizeof(*i2s), GFP_KERNEL);
	if (!i2s)
		return -ENOMEM;

	i2s->dev = dev;
	i2s->fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
		   SND_SOC_DAIFMT_BP_FP;
	spin_lock_init(&i2s->lock);
	ret = devm_mutex_init(dev, &i2s->cfg_lock);
	if (ret)
		return ret;

	i2s->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(i2s->base))
		return PTR_ERR(i2s->base);

	i2s->clkrst = syscon_regmap_lookup_by_phandle_args(dev->of_node,
							   "esp,clkrst", 1,
							   &i2s->clkrst_reg);
	if (IS_ERR(i2s->clkrst))
		return dev_err_probe(dev, PTR_ERR(i2s->clkrst),
				     "failed to get clock syscon\n");

	clk = devm_clk_get_enabled(dev, "apb");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "failed to get APB clock\n");

	i2s->clk_src = devm_clk_get_enabled(dev, "xtal");
	if (IS_ERR(i2s->clk_src))
		return dev_err_probe(dev, PTR_ERR(i2s->clk_src),
				     "failed to get source clock\n");

	rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "failed to get reset\n");

	/* Start from the reset state, whatever the boot stages left. */
	ret = reset_control_assert(rst);
	if (ret)
		return dev_err_probe(dev, ret, "failed to assert reset\n");

	ret = reset_control_deassert(rst);
	if (ret)
		return dev_err_probe(dev, ret, "failed to deassert reset\n");

	ret = devm_add_action_or_reset(dev, esp_i2s_assert_reset, rst);
	if (ret)
		return ret;

	/* The data goes through the DMA, whose interrupts report the periods. */
	writel(0, i2s->base + ESP_I2S_INT_ENA);

	platform_set_drvdata(pdev, i2s);

	/*
	 * A card that waits for the DAI binds as soon as it is registered, and
	 * would do without the PCM if that came later.
	 */
	ret = devm_snd_dmaengine_pcm_register(dev, &esp_i2s_pcm_config, 0);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register PCM\n");

	ret = devm_snd_soc_register_component(dev, &esp_i2s_component,
					      &esp_i2s_dai, 1);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register DAI\n");

	return 0;
}

static const struct of_device_id esp_i2s_of_match[] = {
	{ .compatible = "esp,esp32s31-i2s" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, esp_i2s_of_match);

static struct platform_driver esp_i2s_driver = {
	.probe = esp_i2s_probe,
	.driver = {
		.name = "esp32s31-i2s",
		.of_match_table = esp_i2s_of_match,
	},
};
module_platform_driver(esp_i2s_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Espressif ESP32-S31 I2S controller driver");
MODULE_LICENSE("GPL");
