// SPDX-License-Identifier: GPL-2.0
/*
 * Bouffalo Lab BL808 SPI controller driver
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/dmaengine.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/spi/spi.h>

#include "internals.h"

#define SPI_CONFIG			0x00
#define  SPI_CONFIG_LSB_FIRST		BIT(6)
#define  SPI_CONFIG_NO_CPHA		BIT(5)
#define  SPI_CONFIG_CPOL		BIT(4)
#define  SPI_CONFIG_MASTER_EN		BIT(0)
#define SPI_INT				0x04
#define  SPI_INT_EN			GENMASK(29, 24)
#define  SPI_INT_MASK			GENMASK(13, 8)
#define   SPI_INT_MASK_RX_FIFO		BIT(10)
#define  SPI_INT_RX_FIFO		BIT(2)
#define SPI_PRD_0			0x10
#define  SPI_PRD_0_DATA_PH1		GENMASK(31, 24)
#define  SPI_PRD_0_DATA_PH0		GENMASK(23, 16)
#define  SPI_PRD_0_STOP			GENMASK(15, 8)
#define  SPI_PRD_0_START		GENMASK(7, 0)
#define SPI_PRD_1			0x14
#define  SPI_PRD_1_INTERVAL		GENMASK(7, 0)
#define SPI_FIFO_CONFIG_0		0x80
#define  SPI_FIFO_RX_OVERFLOW		BIT(6)
#define  SPI_FIFO_RX_CLR		BIT(3)
#define  SPI_FIFO_TX_CLR		BIT(2)
#define  SPI_FIFO_RX_DMA_EN		BIT(1)
#define  SPI_FIFO_TX_DMA_EN		BIT(0)
#define SPI_FIFO_CONFIG_1		0x84
#define  SPI_FIFO_RX_THRESHOLD		GENMASK(28, 24)
#define SPI_FIFO_WDATA			0x88
#define SPI_FIFO_RDATA			0x8c

#define BL808_SPI_FIFO_SIZE		32
#define BL808_SPI_MAX_PHASE		256

struct bl808_spi {
	void __iomem *base;
	struct clk *clk;
	const u8 *tx;
	u8 *rx;
	/* Bytes that still have to be sent */
	unsigned int len;
	/* Bytes in the FIFOs or on the wire */
	unsigned int pending;
	/* The transfer that uses DMA */
	struct spi_transfer *dma_xfer;
};

static void bl808_spi_mask_ints(struct bl808_spi *bs)
{
	writel(SPI_INT_EN | SPI_INT_MASK, bs->base + SPI_INT);
}

/*
 * Every byte sent gives a received one. Never have more of them around than
 * what fits in the RX FIFO, and get an interrupt when they are all there.
 */
static void bl808_spi_send_chunk(struct bl808_spi *bs)
{
	unsigned int i, n = min(bs->len, BL808_SPI_FIFO_SIZE);

	writel(FIELD_PREP(SPI_FIFO_RX_THRESHOLD, n - 1),
	       bs->base + SPI_FIFO_CONFIG_1);

	for (i = 0; i < n; i++)
		writel(bs->tx ? *bs->tx++ : 0, bs->base + SPI_FIFO_WDATA);

	bs->len -= n;
	bs->pending = n;
}

static irqreturn_t bl808_spi_irq(int irq, void *data)
{
	struct spi_controller *ctlr = data;
	struct bl808_spi *bs = spi_controller_get_devdata(ctlr);
	u32 val = readl(bs->base + SPI_INT);

	if ((val & SPI_INT_MASK_RX_FIFO) || !(val & SPI_INT_RX_FIFO))
		return IRQ_NONE;

	for (; bs->pending; bs->pending--) {
		u8 byte = readl(bs->base + SPI_FIFO_RDATA);

		if (bs->rx)
			*bs->rx++ = byte;
	}

	if (bs->len) {
		bl808_spi_send_chunk(bs);
	} else {
		bl808_spi_mask_ints(bs);
		spi_finalize_current_transfer(ctlr);
	}

	return IRQ_HANDLED;
}

static void bl808_spi_set_speed(struct bl808_spi *bs, struct spi_transfer *xfer)
{
	unsigned long rate = clk_get_rate(bs->clk);
	unsigned int phase;
	u32 val;

	/* A bit is made of two phases */
	phase = clamp(DIV_ROUND_UP(rate, 2 * xfer->speed_hz), 1,
		      BL808_SPI_MAX_PHASE);
	xfer->effective_speed_hz = rate / (2 * phase);

	val = phase - 1;
	writel(FIELD_PREP(SPI_PRD_0_START, val) |
	       FIELD_PREP(SPI_PRD_0_STOP, val) |
	       FIELD_PREP(SPI_PRD_0_DATA_PH0, val) |
	       FIELD_PREP(SPI_PRD_0_DATA_PH1, val), bs->base + SPI_PRD_0);
	writel(FIELD_PREP(SPI_PRD_1_INTERVAL, val), bs->base + SPI_PRD_1);
}

static int bl808_spi_prepare_message(struct spi_controller *ctlr,
				     struct spi_message *msg)
{
	struct bl808_spi *bs = spi_controller_get_devdata(ctlr);
	u32 mode = msg->spi->mode;
	u32 config = 0;

	if (mode & SPI_CPOL)
		config |= SPI_CONFIG_CPOL;
	if (!(mode & SPI_CPHA))
		config |= SPI_CONFIG_NO_CPHA;
	if (mode & SPI_LSB_FIRST)
		config |= SPI_CONFIG_LSB_FIRST;

	/* The polarity must be right before the chip select is asserted */
	writel(config, bs->base + SPI_CONFIG);

	return 0;
}

static bool bl808_spi_can_dma(struct spi_controller *ctlr,
			      struct spi_device *spi, struct spi_transfer *xfer)
{
	return xfer->len > BL808_SPI_FIFO_SIZE;
}

/* The last byte is received after the last one is sent, so only wait for RX */
static void bl808_spi_dma_done(void *data)
{
	struct spi_controller *ctlr = data;
	struct bl808_spi *bs = spi_controller_get_devdata(ctlr);

	if (readl(bs->base + SPI_FIFO_CONFIG_0) & SPI_FIFO_RX_OVERFLOW)
		bs->dma_xfer->error |= SPI_TRANS_FAIL_IO;

	writel(0, bs->base + SPI_FIFO_CONFIG_0);
	spi_finalize_current_transfer(ctlr);
}

static int bl808_spi_start_dma(struct spi_controller *ctlr,
			       struct spi_transfer *xfer)
{
	struct bl808_spi *bs = spi_controller_get_devdata(ctlr);
	struct dma_async_tx_descriptor *rx, *tx;

	rx = dmaengine_prep_slave_sg(ctlr->dma_rx, xfer->rx_sg.sgl,
				     xfer->rx_sg.nents, DMA_DEV_TO_MEM,
				     DMA_PREP_INTERRUPT);
	if (!rx)
		goto err_no_start;

	rx->callback = bl808_spi_dma_done;
	rx->callback_param = ctlr;
	if (dma_submit_error(dmaengine_submit(rx)))
		goto err_no_start;

	tx = dmaengine_prep_slave_sg(ctlr->dma_tx, xfer->tx_sg.sgl,
				     xfer->tx_sg.nents, DMA_MEM_TO_DEV, 0);
	if (!tx || dma_submit_error(dmaengine_submit(tx))) {
		dmaengine_terminate_sync(ctlr->dma_rx);
		goto err_no_start;
	}

	bs->dma_xfer = xfer;
	dma_async_issue_pending(ctlr->dma_rx);
	dma_async_issue_pending(ctlr->dma_tx);

	/* Request a byte whenever there is one, or space for one */
	writel(0, bs->base + SPI_FIFO_CONFIG_1);
	writel(SPI_FIFO_RX_DMA_EN | SPI_FIFO_TX_DMA_EN,
	       bs->base + SPI_FIFO_CONFIG_0);

	return 0;

err_no_start:
	xfer->error |= SPI_TRANS_FAIL_NO_START;

	return -EAGAIN;
}

static int bl808_spi_transfer_one(struct spi_controller *ctlr,
				  struct spi_device *spi,
				  struct spi_transfer *xfer)
{
	struct bl808_spi *bs = spi_controller_get_devdata(ctlr);
	u32 config = readl(bs->base + SPI_CONFIG) & ~SPI_CONFIG_MASTER_EN;
	int ret;

	writel(config, bs->base + SPI_CONFIG);
	writel(SPI_FIFO_RX_CLR | SPI_FIFO_TX_CLR, bs->base + SPI_FIFO_CONFIG_0);
	bl808_spi_set_speed(bs, xfer);

	if (spi_xfer_is_dma_mapped(ctlr, spi, xfer)) {
		ret = bl808_spi_start_dma(ctlr, xfer);
		if (ret)
			return ret;

		writel(config | SPI_CONFIG_MASTER_EN, bs->base + SPI_CONFIG);

		return 1;
	}

	bs->tx = xfer->tx_buf;
	bs->rx = xfer->rx_buf;
	bs->len = xfer->len;

	bl808_spi_send_chunk(bs);
	writel(SPI_INT_EN | (SPI_INT_MASK & ~SPI_INT_MASK_RX_FIFO),
	       bs->base + SPI_INT);
	writel(config | SPI_CONFIG_MASTER_EN, bs->base + SPI_CONFIG);

	return 1;
}

static void bl808_spi_handle_err(struct spi_controller *ctlr,
				 struct spi_message *msg)
{
	struct bl808_spi *bs = spi_controller_get_devdata(ctlr);

	bl808_spi_mask_ints(bs);
	writel(readl(bs->base + SPI_CONFIG) & ~SPI_CONFIG_MASTER_EN,
	       bs->base + SPI_CONFIG);

	if (ctlr->dma_rx) {
		writel(0, bs->base + SPI_FIFO_CONFIG_0);
		dmaengine_terminate_sync(ctlr->dma_tx);
		dmaengine_terminate_sync(ctlr->dma_rx);
	}
}

/* DMA is optional */
static int bl808_spi_init_dma(struct device *dev, struct spi_controller *ctlr,
			      phys_addr_t base)
{
	struct dma_slave_config config = {
		.src_addr = base + SPI_FIFO_RDATA,
		.dst_addr = base + SPI_FIFO_WDATA,
		.src_addr_width = DMA_SLAVE_BUSWIDTH_1_BYTE,
		.dst_addr_width = DMA_SLAVE_BUSWIDTH_1_BYTE,
		.src_maxburst = 1,
		.dst_maxburst = 1,
	};
	struct dma_chan *rx, *tx;
	int ret;

	rx = devm_dma_request_chan(dev, "rx");
	if (IS_ERR(rx))
		return PTR_ERR(rx) == -ENODEV ? 0 : PTR_ERR(rx);

	tx = devm_dma_request_chan(dev, "tx");
	if (IS_ERR(tx))
		return PTR_ERR(tx);

	config.direction = DMA_DEV_TO_MEM;
	ret = dmaengine_slave_config(rx, &config);
	if (ret)
		return ret;

	config.direction = DMA_MEM_TO_DEV;
	ret = dmaengine_slave_config(tx, &config);
	if (ret)
		return ret;

	ctlr->dma_rx = rx;
	ctlr->dma_tx = tx;
	ctlr->can_dma = bl808_spi_can_dma;
	/* Both directions always run */
	ctlr->flags |= SPI_CONTROLLER_MUST_RX | SPI_CONTROLLER_MUST_TX;

	return 0;
}

static int bl808_spi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct spi_controller *ctlr;
	struct reset_control *rst;
	struct bl808_spi *bs;
	struct resource *res;
	unsigned long rate;
	int irq, ret;

	ctlr = devm_spi_alloc_host(dev, sizeof(*bs));
	if (!ctlr)
		return -ENOMEM;

	bs = spi_controller_get_devdata(ctlr);

	bs->base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(bs->base))
		return PTR_ERR(bs->base);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	bs->clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(bs->clk))
		return dev_err_probe(dev, PTR_ERR(bs->clk),
				     "failed to get clock\n");

	rate = clk_get_rate(bs->clk);
	if (!rate)
		return dev_err_probe(dev, -EINVAL, "invalid clock rate\n");

	rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "failed to get reset\n");

	ret = reset_control_reset(rst);
	if (ret)
		return dev_err_probe(dev, ret, "failed to reset\n");

	bl808_spi_mask_ints(bs);

	ret = devm_request_irq(dev, irq, bl808_spi_irq, 0, dev_name(dev), ctlr);
	if (ret)
		return ret;

	ret = bl808_spi_init_dma(dev, ctlr, res->start);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set up DMA\n");

	/*
	 * The hardware chip select is deasserted when the FIFO is empty, so
	 * only GPIOs can be used.
	 */
	ctlr->use_gpio_descriptors = true;
	ctlr->mode_bits = SPI_CPOL | SPI_CPHA | SPI_LSB_FIRST;
	ctlr->bits_per_word_mask = SPI_BPW_MASK(8);
	ctlr->max_speed_hz = rate / 2;
	ctlr->min_speed_hz = DIV_ROUND_UP(rate, 2 * BL808_SPI_MAX_PHASE);
	ctlr->prepare_message = bl808_spi_prepare_message;
	ctlr->transfer_one = bl808_spi_transfer_one;
	ctlr->handle_err = bl808_spi_handle_err;

	return devm_spi_register_controller(dev, ctlr);
}

static const struct of_device_id bl808_spi_of_match[] = {
	{ .compatible = "bflb,bl808-spi" },
	{ }
};
MODULE_DEVICE_TABLE(of, bl808_spi_of_match);

static struct platform_driver bl808_spi_driver = {
	.probe = bl808_spi_probe,
	.driver = {
		.name = "bl808-spi",
		.of_match_table = bl808_spi_of_match,
	},
};
module_platform_driver(bl808_spi_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Bouffalo Lab BL808 SPI controller driver");
MODULE_LICENSE("GPL");
