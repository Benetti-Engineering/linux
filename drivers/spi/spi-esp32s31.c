// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Espressif ESP32-S31 general-purpose SPI controller
 *
 * Copyright (C) 2026 Benetti Engineering sas
 * Author: Giulio Benetti <giulio.benetti@benettiengineering.com>
 *
 * GPSPI2 and GPSPI3 as a SPI controller. A transfer goes through the sixteen
 * data buffer registers, 64 bytes at a time: the controller shifts the buffer
 * out and writes what it receives back into it. DMA, the command, address and
 * dummy phases and the dual, quad and octal modes are not used.
 *
 * The registers are written from the bus clock domain and reach the module
 * clock domain when SPI_UPDATE is set, so every chunk ends its setup with it.
 *
 * A native chip select is driven by the controller for the time of a chunk.
 * SPI_CS_KEEP_ACTIVE holds it after the chunk, which is what joins the chunks
 * of a transfer and the transfers of a message. The line is released by the
 * last chunk that does not ask to keep it, so a delay the SPI core inserts
 * before it releases the chip select comes after the line went up.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/list.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/reset.h>
#include <linux/spi/spi.h>
#include <linux/string.h>
#include <linux/time.h>
#include <linux/unaligned.h>

#define ESP32S31_SPI_CMD		0x000
#define ESP32S31_SPI_UPDATE		BIT(23)
#define ESP32S31_SPI_USR		BIT(24)

#define ESP32S31_SPI_CTRL		0x008
#define ESP32S31_SPI_Q_POL		BIT(18)
#define ESP32S31_SPI_D_POL		BIT(19)
#define ESP32S31_SPI_HOLD_POL		BIT(20)
#define ESP32S31_SPI_WP_POL		BIT(21)
#define ESP32S31_SPI_RD_BIT_ORDER	GENMASK(24, 23)
#define ESP32S31_SPI_WR_BIT_ORDER	GENMASK(26, 25)
#define ESP32S31_SPI_BIT_ORDER_LSB	1

/*
 * SCK is the module clock divided by (CLKDIV_PRE + 1) * (CLKCNT_N + 1), or
 * the module clock itself with CLK_EQU_SYSCLK. CLKCNT_H and CLKCNT_L are the
 * counter values SCK changes at and give the duty cycle.
 */
#define ESP32S31_SPI_CLOCK		0x00c
#define ESP32S31_SPI_CLKCNT_L		GENMASK(5, 0)
#define ESP32S31_SPI_CLKCNT_H		GENMASK(11, 6)
#define ESP32S31_SPI_CLKCNT_N		GENMASK(17, 12)
#define ESP32S31_SPI_CLKDIV_PRE		GENMASK(21, 18)
#define ESP32S31_SPI_CLK_EQU_SYSCLK	BIT(31)
#define ESP32S31_SPI_CLKCNT_MIN		2
#define ESP32S31_SPI_CLKCNT_MAX		64
#define ESP32S31_SPI_CLKDIV_PRE_MAX	16

#define ESP32S31_SPI_USER		0x010
#define ESP32S31_SPI_DOUTDIN		BIT(0)
#define ESP32S31_SPI_CS_HOLD		BIT(6)
#define ESP32S31_SPI_CS_SETUP		BIT(7)
#define ESP32S31_SPI_CK_OUT_EDGE	BIT(9)
#define ESP32S31_SPI_SIO		BIT(17)
#define ESP32S31_SPI_USR_MOSI		BIT(27)
#define ESP32S31_SPI_USR_MISO		BIT(28)

/* CS_SETUP_TIME holds the SCK cycles minus one, CS_HOLD_TIME the cycles. */
#define ESP32S31_SPI_USER1		0x014
#define ESP32S31_SPI_CS_SETUP_TIME	GENMASK(21, 17)
#define ESP32S31_SPI_CS_HOLD_TIME	GENMASK(26, 22)

#define ESP32S31_SPI_USER2		0x018

/* Length of the data phase in bits, minus one */
#define ESP32S31_SPI_MS_DLEN		0x01c

#define ESP32S31_SPI_MISC		0x020
#define ESP32S31_SPI_CS_DIS		GENMASK(5, 0)
#define ESP32S31_SPI_MASTER_CS_POL	GENMASK(12, 7)
#define ESP32S31_SPI_CK_IDLE_EDGE	BIT(29)
#define ESP32S31_SPI_CS_KEEP_ACTIVE	BIT(30)

#define ESP32S31_SPI_DMA_CONF		0x030
#define ESP32S31_SPI_SLV_RX_SEG_TRANS_CLR_EN	BIT(19)
#define ESP32S31_SPI_SLV_TX_SEG_TRANS_CLR_EN	BIT(20)

#define ESP32S31_SPI_DMA_INT_ENA	0x034
#define ESP32S31_SPI_DMA_INT_CLR	0x038
#define ESP32S31_SPI_DMA_INT_RAW	0x03c
#define ESP32S31_SPI_DMA_INT_ST		0x040
#define ESP32S31_SPI_TRANS_DONE_INT	BIT(12)

/* Data buffer: byte n of a chunk is byte n % 4 of register n / 4. */
#define ESP32S31_SPI_W(n)		(0x098 + (n) * 4)
#define ESP32S31_SPI_BUF_SIZE		64

#define ESP32S31_SPI_SLAVE		0x0e0
#define ESP32S31_SPI_SOFT_RESET		BIT(27)

#define ESP32S31_SPI_MAX_CS		6

/*
 * A chunk shorter than this is waited for with the CPU: 64 bytes at 20 MHz
 * take 26 us, less than an interrupt and a wake-up of the transfer thread.
 * A longer one waits for the transfer done interrupt.
 */
#define ESP32S31_SPI_POLL_US		200

/* Time for the registers to cross into the module clock domain */
#define ESP32S31_SPI_UPDATE_TIMEOUT_US	10000

struct esp32s31_spi {
	void __iomem *base;
	unsigned long clk_rate;
	struct completion done;
	/* SPI_CS_HIGH of the devices on the native chip selects */
	u32 cs_pol;
	/* A native chip select is held by SPI_CS_KEEP_ACTIVE */
	bool cs_held;
	/* Last requested rate and the register value for it */
	u32 speed_hz;
	u32 effective_speed_hz;
	u32 clock;
};

static int esp32s31_spi_update(struct esp32s31_spi *es)
{
	u32 val;

	writel(ESP32S31_SPI_UPDATE, es->base + ESP32S31_SPI_CMD);

	return readl_poll_timeout_atomic(es->base + ESP32S31_SPI_CMD, val,
					 !(val & ESP32S31_SPI_UPDATE), 1,
					 ESP32S31_SPI_UPDATE_TIMEOUT_US);
}

/* MISC for a transfer to @spi, or with no chip select if @spi is NULL. */
static u32 esp32s31_spi_misc(struct esp32s31_spi *es, struct spi_device *spi,
			     bool native_cs)
{
	u32 cs_dis = ESP32S31_SPI_CS_DIS;
	u32 misc;

	if (spi && native_cs)
		cs_dis &= ~BIT(spi_get_chipselect(spi, 0));

	misc = cs_dis | FIELD_PREP(ESP32S31_SPI_MASTER_CS_POL, es->cs_pol);
	if (spi && (spi->mode & SPI_CPOL))
		misc |= ESP32S31_SPI_CK_IDLE_EDGE;

	return misc;
}

/*
 * Stop what the controller is doing and let go of the chip select. The soft
 * reset is documented to reset the clock, chip select and data lines.
 */
static void esp32s31_spi_release(struct esp32s31_spi *es,
				 struct spi_device *spi)
{
	writel(0, es->base + ESP32S31_SPI_DMA_INT_ENA);
	writel(esp32s31_spi_misc(es, spi, false),
	       es->base + ESP32S31_SPI_MISC);
	writel(ESP32S31_SPI_SOFT_RESET, es->base + ESP32S31_SPI_SLAVE);
	esp32s31_spi_update(es);
	es->cs_held = false;
}

/*
 * Only called for the native chip selects. The controller asserts the line by
 * itself with the transfer, so there is nothing to do for that. On release
 * the line is already up unless the last chunk asked to keep it.
 */
static void esp32s31_spi_set_cs(struct spi_device *spi, bool level)
{
	struct esp32s31_spi *es = spi_controller_get_devdata(spi->controller);
	bool cs_high = spi->mode & SPI_CS_HIGH;
	u32 bit = BIT(spi_get_chipselect(spi, 0));

	if (cs_high)
		es->cs_pol |= bit;
	else
		es->cs_pol &= ~bit;

	if (level == cs_high)
		return;

	if (es->cs_held) {
		esp32s31_spi_release(es, spi);
		return;
	}

	/* Give the line its idle level, which spi_setup() relies on. */
	writel(esp32s31_spi_misc(es, spi, false),
	       es->base + ESP32S31_SPI_MISC);
	esp32s31_spi_update(es);
}

/*
 * The core asserts a GPIO chip select before the first transfer. The clock
 * line needs the idle level of the device by then.
 */
static int esp32s31_spi_prepare_message(struct spi_controller *ctlr,
					struct spi_message *msg)
{
	struct esp32s31_spi *es = spi_controller_get_devdata(ctlr);

	/* A chip select kept by cs_change must not be dropped here. */
	if (es->cs_held)
		return 0;

	writel(esp32s31_spi_misc(es, msg->spi, false),
	       es->base + ESP32S31_SPI_MISC);

	return esp32s31_spi_update(es);
}

static void esp32s31_spi_handle_err(struct spi_controller *ctlr,
				    struct spi_message *msg)
{
	struct esp32s31_spi *es = spi_controller_get_devdata(ctlr);

	esp32s31_spi_release(es, msg->spi);
}

/*
 * The fastest SCK that is not above @hz. Among the dividers that give it,
 * take the longest counter, which has the duty cycle closest to one half.
 */
static void esp32s31_spi_set_speed(struct esp32s31_spi *es, u32 hz)
{
	u32 n, pre, rate, best_n, best_pre, best_rate = 0;

	if (hz == es->speed_hz)
		return;

	es->speed_hz = hz;

	if (hz >= es->clk_rate) {
		es->clock = ESP32S31_SPI_CLK_EQU_SYSCLK;
		es->effective_speed_hz = es->clk_rate;
		return;
	}

	/* The slowest SCK, should @hz be below it */
	best_n = ESP32S31_SPI_CLKCNT_MAX;
	best_pre = ESP32S31_SPI_CLKDIV_PRE_MAX;

	for (n = ESP32S31_SPI_CLKCNT_MAX; n >= ESP32S31_SPI_CLKCNT_MIN; n--) {
		pre = DIV_ROUND_UP(DIV_ROUND_UP(es->clk_rate, n), hz);
		if (pre > ESP32S31_SPI_CLKDIV_PRE_MAX)
			continue;

		rate = es->clk_rate / (pre * n);
		if (rate > best_rate) {
			best_rate = rate;
			best_n = n;
			best_pre = pre;
		}
	}

	es->clock = FIELD_PREP(ESP32S31_SPI_CLKCNT_N, best_n - 1) |
		    FIELD_PREP(ESP32S31_SPI_CLKCNT_H, best_n / 2 - 1) |
		    FIELD_PREP(ESP32S31_SPI_CLKCNT_L, best_n - 1) |
		    FIELD_PREP(ESP32S31_SPI_CLKDIV_PRE, best_pre - 1);
	es->effective_speed_hz = es->clk_rate / (best_pre * best_n);
}

/*
 * The buffer is shifted out one byte after the other, each one MSB or LSB
 * first. Words wider than a byte are in CPU order in the transfer buffers, so
 * their bytes have to be put in the order of the wire.
 */
static void esp32s31_spi_swab(u8 *buf, unsigned int len, unsigned int bpw)
{
	unsigned int i;

	if (bpw == 2) {
		for (i = 0; i < len; i += 2)
			swap(buf[i], buf[i + 1]);
	} else if (bpw == 4) {
		for (i = 0; i < len; i += 4) {
			swap(buf[i], buf[i + 3]);
			swap(buf[i + 1], buf[i + 2]);
		}
	}
}

static bool esp32s31_spi_needs_swab(struct spi_device *spi)
{
	bool lsb_first = spi->mode & SPI_LSB_FIRST;

	return lsb_first != IS_ENABLED(CONFIG_CPU_LITTLE_ENDIAN);
}

static void esp32s31_spi_write_buf(struct esp32s31_spi *es,
				   struct spi_device *spi, const u8 *tx,
				   unsigned int len, unsigned int bpw)
{
	u8 buf[ESP32S31_SPI_BUF_SIZE] = { };
	unsigned int i;

	if (tx) {
		memcpy(buf, tx, len);
		if (esp32s31_spi_needs_swab(spi))
			esp32s31_spi_swab(buf, len, bpw);
	}

	for (i = 0; i < len; i += 4)
		writel(get_unaligned_le32(buf + i),
		       es->base + ESP32S31_SPI_W(i / 4));
}

static void esp32s31_spi_read_buf(struct esp32s31_spi *es,
				  struct spi_device *spi, u8 *rx,
				  unsigned int len, unsigned int bpw)
{
	u8 buf[ESP32S31_SPI_BUF_SIZE];
	unsigned int i;

	for (i = 0; i < len; i += 4)
		put_unaligned_le32(readl(es->base + ESP32S31_SPI_W(i / 4)),
				   buf + i);

	if (esp32s31_spi_needs_swab(spi))
		esp32s31_spi_swab(buf, len, bpw);

	memcpy(rx, buf, len);
}

static irqreturn_t esp32s31_spi_irq(int irq, void *data)
{
	struct esp32s31_spi *es = data;

	if (!(readl(es->base + ESP32S31_SPI_DMA_INT_ST) &
	      ESP32S31_SPI_TRANS_DONE_INT))
		return IRQ_NONE;

	/* The raw flag stays set for the waiter and is cleared by the next chunk. */
	writel(0, es->base + ESP32S31_SPI_DMA_INT_ENA);
	complete(&es->done);

	return IRQ_HANDLED;
}

static int esp32s31_spi_wait(struct esp32s31_spi *es, unsigned int len)
{
	/* Chip select setup and hold take two more cycles. */
	u64 us = div_u64((u64)(len * 8 + 2) * USEC_PER_SEC,
			 es->effective_speed_hz) + 1;
	u32 val;

	if (us <= ESP32S31_SPI_POLL_US) {
		writel(ESP32S31_SPI_USR, es->base + ESP32S31_SPI_CMD);

		return readl_poll_timeout(es->base + ESP32S31_SPI_DMA_INT_RAW,
					  val,
					  val & ESP32S31_SPI_TRANS_DONE_INT, 0,
					  2 * us + USEC_PER_MSEC);
	}

	reinit_completion(&es->done);
	writel(ESP32S31_SPI_TRANS_DONE_INT,
	       es->base + ESP32S31_SPI_DMA_INT_ENA);
	writel(ESP32S31_SPI_USR, es->base + ESP32S31_SPI_CMD);

	if (!wait_for_completion_timeout(&es->done,
					 usecs_to_jiffies(2 * us) + HZ / 10)) {
		writel(0, es->base + ESP32S31_SPI_DMA_INT_ENA);
		return -ETIMEDOUT;
	}

	return 0;
}

/*
 * Whether the chip select has to stay asserted after @xfer, the way the SPI
 * core handles it for a chip select it drives.
 */
static bool esp32s31_spi_keep_cs(struct spi_message *msg,
				 struct spi_transfer *xfer)
{
	if (list_is_last(&xfer->transfer_list, &msg->transfers))
		return xfer->cs_change;

	return !xfer->cs_change && !list_next_entry(xfer, transfer_list)->cs_off;
}

static int esp32s31_spi_transfer_one(struct spi_controller *ctlr,
				     struct spi_device *spi,
				     struct spi_transfer *xfer)
{
	struct esp32s31_spi *es = spi_controller_get_devdata(ctlr);
	bool native_cs = !spi_get_csgpiod(spi, 0) && !xfer->cs_off;
	bool keep_cs = native_cs && esp32s31_spi_keep_cs(ctlr->cur_msg, xfer);
	unsigned int bpw = xfer->bits_per_word / 8;
	unsigned int order = 0;
	const u8 *tx = xfer->tx_buf;
	u8 *rx = xfer->rx_buf;
	unsigned int done = 0;
	u32 user, misc;
	int ret;

	esp32s31_spi_set_speed(es, xfer->speed_hz);
	xfer->effective_speed_hz = es->effective_speed_hz;

	if (spi->mode & SPI_LSB_FIRST)
		order = ESP32S31_SPI_BIT_ORDER_LSB;

	/*
	 * In 3-wire mode the data line is driven for a write and released for
	 * a read. Otherwise the transfer is full duplex and zeroes go out
	 * while reading.
	 */
	user = ESP32S31_SPI_CS_SETUP | ESP32S31_SPI_CS_HOLD;
	if (spi->mode & SPI_3WIRE)
		user |= ESP32S31_SPI_SIO |
			(rx ? ESP32S31_SPI_USR_MISO : ESP32S31_SPI_USR_MOSI);
	else
		user |= ESP32S31_SPI_DOUTDIN | ESP32S31_SPI_USR_MOSI |
			(rx ? ESP32S31_SPI_USR_MISO : 0);

	/* Modes 1 and 2, where the polarity and the phase differ. */
	if (!(spi->mode & SPI_CPOL) != !(spi->mode & SPI_CPHA))
		user |= ESP32S31_SPI_CK_OUT_EDGE;

	misc = esp32s31_spi_misc(es, spi, native_cs);

	writel(ESP32S31_SPI_Q_POL | ESP32S31_SPI_D_POL |
	       ESP32S31_SPI_HOLD_POL | ESP32S31_SPI_WP_POL |
	       FIELD_PREP(ESP32S31_SPI_RD_BIT_ORDER, order) |
	       FIELD_PREP(ESP32S31_SPI_WR_BIT_ORDER, order),
	       es->base + ESP32S31_SPI_CTRL);
	writel(es->clock, es->base + ESP32S31_SPI_CLOCK);
	writel(user, es->base + ESP32S31_SPI_USER);

	while (done < xfer->len) {
		unsigned int len = min(xfer->len - done, ESP32S31_SPI_BUF_SIZE);
		bool last = done + len == xfer->len;
		bool keep = native_cs && (!last || keep_cs);

		writel(ESP32S31_SPI_TRANS_DONE_INT,
		       es->base + ESP32S31_SPI_DMA_INT_CLR);
		writel(misc | (keep ? ESP32S31_SPI_CS_KEEP_ACTIVE : 0),
		       es->base + ESP32S31_SPI_MISC);
		writel(len * 8 - 1, es->base + ESP32S31_SPI_MS_DLEN);

		if (!(spi->mode & SPI_3WIRE) || tx)
			esp32s31_spi_write_buf(es, spi, tx ? tx + done : NULL,
					       len, bpw);

		ret = esp32s31_spi_update(es);
		if (ret)
			return ret;

		if (native_cs)
			es->cs_held = keep;

		ret = esp32s31_spi_wait(es, len);
		if (ret) {
			/* Whatever the line does now, have it released. */
			es->cs_held = native_cs;
			return ret;
		}

		if (rx)
			esp32s31_spi_read_buf(es, spi, rx + done, len, bpw);

		done += len;
	}

	return 0;
}

static void esp32s31_spi_init(struct esp32s31_spi *es)
{
	/* Controller mode, no command, address or dummy phase */
	writel(0, es->base + ESP32S31_SPI_SLAVE);
	writel(0, es->base + ESP32S31_SPI_USER);
	writel(0, es->base + ESP32S31_SPI_USER2);
	/* One SCK cycle between the chip select and the clock, both ways */
	writel(FIELD_PREP(ESP32S31_SPI_CS_SETUP_TIME, 0) |
	       FIELD_PREP(ESP32S31_SPI_CS_HOLD_TIME, 1),
	       es->base + ESP32S31_SPI_USER1);
	writel(ESP32S31_SPI_SLV_RX_SEG_TRANS_CLR_EN |
	       ESP32S31_SPI_SLV_TX_SEG_TRANS_CLR_EN,
	       es->base + ESP32S31_SPI_DMA_CONF);
	writel(0, es->base + ESP32S31_SPI_DMA_INT_ENA);
	writel(~0, es->base + ESP32S31_SPI_DMA_INT_CLR);
	writel(esp32s31_spi_misc(es, NULL, false),
	       es->base + ESP32S31_SPI_MISC);
}

static int esp32s31_spi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct spi_controller *ctlr;
	struct esp32s31_spi *es;
	struct clk *clk;
	u32 num_cs = 1;
	int irq, ret;

	ctlr = devm_spi_alloc_host(dev, sizeof(*es));
	if (!ctlr)
		return -ENOMEM;

	es = spi_controller_get_devdata(ctlr);
	init_completion(&es->done);

	es->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(es->base))
		return PTR_ERR(es->base);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	device_property_read_u32(dev, "num-cs", &num_cs);
	if (!num_cs || num_cs > ESP32S31_SPI_MAX_CS)
		return dev_err_probe(dev, -EINVAL, "invalid num-cs %u\n",
				     num_cs);

	clk = devm_clk_get_enabled(dev, "bus");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "failed to get the bus clock\n");

	rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst),
				     "failed to get the reset\n");

	ret = reset_control_assert(rst);
	if (!ret)
		ret = reset_control_deassert(rst);
	if (ret)
		return dev_err_probe(dev, ret, "failed to reset\n");

	clk = devm_clk_get_enabled(dev, "core");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "failed to get the module clock\n");

	es->clk_rate = clk_get_rate(clk);
	if (!es->clk_rate)
		return dev_err_probe(dev, -EINVAL, "no module clock rate\n");

	esp32s31_spi_init(es);
	ret = esp32s31_spi_update(es);
	if (ret)
		return dev_err_probe(dev, ret, "controller does not answer\n");

	ret = devm_request_irq(dev, irq, esp32s31_spi_irq, 0, dev_name(dev),
			       es);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request the IRQ\n");

	ctlr->dev.of_node = dev->of_node;
	ctlr->bus_num = -1;
	ctlr->mode_bits = SPI_CPOL | SPI_CPHA | SPI_CS_HIGH | SPI_LSB_FIRST |
			  SPI_3WIRE;
	ctlr->bits_per_word_mask = SPI_BPW_MASK(8) | SPI_BPW_MASK(16) |
				   SPI_BPW_MASK(32);
	ctlr->max_speed_hz = es->clk_rate;
	ctlr->min_speed_hz = DIV_ROUND_UP(es->clk_rate,
					  ESP32S31_SPI_CLKCNT_MAX *
					  ESP32S31_SPI_CLKDIV_PRE_MAX);
	ctlr->num_chipselect = num_cs;
	ctlr->max_native_cs = num_cs;
	ctlr->use_gpio_descriptors = true;
	ctlr->set_cs = esp32s31_spi_set_cs;
	ctlr->prepare_message = esp32s31_spi_prepare_message;
	ctlr->transfer_one = esp32s31_spi_transfer_one;
	ctlr->handle_err = esp32s31_spi_handle_err;

	ret = devm_spi_register_controller(dev, ctlr);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register the controller\n");

	return 0;
}

static const struct of_device_id esp32s31_spi_of_match[] = {
	{ .compatible = "esp,esp32s31-spi" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, esp32s31_spi_of_match);

static struct platform_driver esp32s31_spi_driver = {
	.probe = esp32s31_spi_probe,
	.driver = {
		.name = "esp32s31-spi",
		.of_match_table = esp32s31_spi_of_match,
	},
};
module_platform_driver(esp32s31_spi_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Espressif ESP32-S31 general-purpose SPI controller driver");
MODULE_LICENSE("GPL");
