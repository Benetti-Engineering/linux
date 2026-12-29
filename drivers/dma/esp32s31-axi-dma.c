// SPDX-License-Identifier: GPL-2.0
/*
 * Espressif ESP32-S31 AXI DMA controller
 *
 * Copyright (C) 2026 Benetti Engineering sas
 *
 * Author: Giulio Benetti <giulio.benetti@benettiengineering.com>
 *
 * The controller has three channel pairs, each made of a transmit (OUT,
 * memory to peripheral) and a receive (IN, peripheral to memory) half with
 * their own registers and interrupt. Transfers follow a linked list of
 * descriptors that the hardware fetches from memory. The peripheral is
 * selected per half and there is no FIFO address to program: the request
 * line also carries the data.
 *
 * The halves of a pair are independent. The direction of a channel is only
 * known from its first transfer, so there are as many channels as halves, and a
 * channel takes a free half of the right kind then. It keeps it, and with it the
 * direction, until it is released.
 *
 * An interleaved transfer to a peripheral is a repeated one (DMA_PREP_REPEAT),
 * which is what the LCD controller needs to scan a frame buffer out: the
 * descriptors of a transfer form a ring. A transfer submitted with
 * DMA_PREP_LOAD_EOT replaces the running one at the end of a pass, by pointing
 * the last descriptor of the running ring at the new one.
 *
 * On the receive halves a transfer ends when the peripheral says so, which
 * the camera controller does at the end of a frame, and it may then be
 * shorter than its buffer: the residue is reported with the result. Each
 * transfer starts the half again, so the first byte after the end goes to
 * the start of a buffer. A repeated transfer is started again and again
 * until one submitted with DMA_PREP_LOAD_EOT is there to replace it.
 *
 * A scatterlist is transferred once. To a peripheral it is complete when its
 * last byte has left the controller, from a peripheral when the peripheral ends
 * it or when the scatterlist is full.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/dmaengine.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_dma.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include "virt-dma.h"

#define ESP_AXI_DMA_NR_PAIRS		3
#define ESP_AXI_DMA_NR_CHANS		(2 * ESP_AXI_DMA_NR_PAIRS)

/* One register block per channel half */
#define ESP_AXI_DMA_IN_CH(ch)		(0x000 + (ch) * 0x68)
#define ESP_AXI_DMA_OUT_CH(ch)		(0x138 + (ch) * 0x68)

/* Registers the two halves have at the same offset */
#define ESP_AXI_DMA_INT_ST		0x04
#define ESP_AXI_DMA_INT_ENA		0x08
#define ESP_AXI_DMA_INT_CLR		0x0c
#define ESP_AXI_DMA_PERI_SEL		0x44
#define ESP_AXI_DMA_PERI_SEL_MASK	GENMASK(5, 0)
#define ESP_AXI_DMA_PERI_SEL_NONE	0x3f

#define ESP_AXI_DMA_IN_SUC_EOF		BIT(1)
#define ESP_AXI_DMA_IN_DSCR_ERR		BIT(3)
#define ESP_AXI_DMA_IN_DSCR_EMPTY	BIT(4)
#define ESP_AXI_DMA_IN_FIFO_OVF		(BIT(5) | BIT(7) | BIT(9))
#define ESP_AXI_DMA_IN_INT_ALL		GENMASK(10, 0)

#define ESP_AXI_DMA_OUT_EOF		BIT(1)
#define ESP_AXI_DMA_OUT_DSCR_ERR	BIT(2)
#define ESP_AXI_DMA_OUT_INT_ALL		GENMASK(10, 0)

/* Registers of a transmit half */
#define ESP_AXI_DMA_OUT_CONF0		0x10
#define ESP_AXI_DMA_OUT_RST		BIT(0)
/* Raise OUT_EOF when the data has left the FIFO, not when it was fetched */
#define ESP_AXI_DMA_OUT_EOF_MODE	BIT(3)
#define ESP_AXI_DMA_OUT_BURST_SIZE_SEL	GENMASK(7, 5)
#define ESP_AXI_DMA_OUT_BURST_64	3
#define ESP_AXI_DMA_OUTDSCR_BURST_EN	BIT(10)
#define ESP_AXI_DMA_OUT_LINK1		0x20
#define ESP_AXI_DMA_OUTLINK_STOP	BIT(0)
#define ESP_AXI_DMA_OUTLINK_START	BIT(1)
#define ESP_AXI_DMA_OUT_LINK2		0x24
#define ESP_AXI_DMA_OUT_EOF_DES_ADDR	0x2c

/* Registers of a receive half */
#define ESP_AXI_DMA_IN_CONF0		0x10
#define ESP_AXI_DMA_IN_RST		BIT(0)
#define ESP_AXI_DMA_IN_BURST_SIZE_SEL	GENMASK(6, 4)
#define ESP_AXI_DMA_IN_BURST_64		3
#define ESP_AXI_DMA_INDSCR_BURST_EN	BIT(9)
#define ESP_AXI_DMA_IN_LINK1		0x20
#define ESP_AXI_DMA_INLINK_STOP		BIT(1)
#define ESP_AXI_DMA_INLINK_START	BIT(2)
#define ESP_AXI_DMA_IN_LINK2		0x24

/* Address space the controller may access */
#define ESP_AXI_DMA_INTR_MEM_START_ADDR	0x27c
#define ESP_AXI_DMA_INTR_MEM_END_ADDR	0x280
#define ESP_AXI_DMA_EXTR_MEM_START_ADDR	0x284
#define ESP_AXI_DMA_EXTR_MEM_END_ADDR	0x288
#define ESP_AXI_DMA_INTR_MEM_START	0x2f000000
#define ESP_AXI_DMA_INTR_MEM_END	0x2f07ffff
#define ESP_AXI_DMA_EXTR_MEM_START	0x40000000
#define ESP_AXI_DMA_EXTR_MEM_END	0x53ffffff

/* Descriptor control word */
#define ESP_AXI_DMA_LLI_SIZE		GENMASK(11, 0)
#define ESP_AXI_DMA_LLI_LENGTH		GENMASK(23, 12)
#define ESP_AXI_DMA_LLI_SUC_EOF		BIT(30)
#define ESP_AXI_DMA_LLI_OWNER_DMA	BIT(31)

/*
 * The size field is 12 bits wide. Stay on a multiple of the 64 byte bursts,
 * which is also the cache line size.
 */
#define ESP_AXI_DMA_MAX_SEG_SIZE	4032

/**
 * struct esp_axi_dma_lli - hardware descriptor
 * @ctrl: buffer size, number of valid bytes, end of frame and owner flags
 * @buf: address of the buffer
 * @next: address of the next descriptor
 * @reserved: the hardware wants the descriptors on 8 byte boundaries
 */
struct esp_axi_dma_lli {
	__le32 ctrl;
	__le32 buf;
	__le32 next;
	__le32 reserved;
};

struct esp_axi_dma_desc {
	struct virt_dma_desc vd;
	struct esp_axi_dma_lli *lli;
	dma_addr_t phys;
	unsigned int nr_lli;
	size_t len;
	/* From a scatterlist */
	bool sg;
	/* Receive only: the pass that is running lost data */
	bool failed;
};

struct esp_axi_dma_chan;

/**
 * struct esp_axi_dma_half - transmit or receive half of a channel pair
 * @base: its registers
 * @irq: its interrupt
 * @chan: the channel that uses it, or NULL; set under the lock of the controller
 */
struct esp_axi_dma_half {
	void __iomem *base;
	int irq;
	struct esp_axi_dma_chan *chan;
};

struct esp_axi_dma_chan {
	struct virt_dma_chan vc;
	u32 periph;
	/* Set by the first transfer, until the channel is released */
	struct esp_axi_dma_half *half;
	enum dma_transfer_direction dir;
	/* The transfer the hardware runs */
	struct esp_axi_dma_desc *desc;
	/* The transfer the hardware was told to move to, until it gets there */
	struct esp_axi_dma_desc *next;
};

struct esp_axi_dma {
	struct dma_device ddev;
	void __iomem *base;
	struct reset_control *rst;
	/* Protects the assignment of the halves to the channels */
	spinlock_t lock;
	struct esp_axi_dma_half tx[ESP_AXI_DMA_NR_PAIRS];
	struct esp_axi_dma_half rx[ESP_AXI_DMA_NR_PAIRS];
	struct esp_axi_dma_chan chans[ESP_AXI_DMA_NR_CHANS];
};

static struct esp_axi_dma_chan *to_esp_axi_dma_chan(struct dma_chan *chan)
{
	return container_of(chan, struct esp_axi_dma_chan, vc.chan);
}

static struct esp_axi_dma *to_esp_axi_dma(struct esp_axi_dma_chan *c)
{
	return container_of(c->vc.chan.device, struct esp_axi_dma, ddev);
}

static struct esp_axi_dma_desc *to_esp_axi_dma_desc(struct virt_dma_desc *vd)
{
	return container_of(vd, struct esp_axi_dma_desc, vd);
}

/* Give the channel a half for @dir, unless it has one already. */
static bool esp_axi_dma_get_half(struct esp_axi_dma_chan *c,
				 enum dma_transfer_direction dir)
{
	struct esp_axi_dma *adma = to_esp_axi_dma(c);
	struct esp_axi_dma_half *half;
	unsigned int i;

	guard(spinlock_irqsave)(&adma->lock);

	if (c->half)
		return c->dir == dir;

	half = dir == DMA_DEV_TO_MEM ? adma->rx : adma->tx;
	for (i = 0; i < ESP_AXI_DMA_NR_PAIRS; i++, half++) {
		if (half->chan)
			continue;

		c->half = half;
		c->dir = dir;
		WRITE_ONCE(half->chan, c);
		return true;
	}

	return false;
}

static void esp_axi_dma_put_half(struct esp_axi_dma_chan *c)
{
	struct esp_axi_dma *adma = to_esp_axi_dma(c);
	struct esp_axi_dma_half *half = c->half;

	if (!half)
		return;

	writel(ESP_AXI_DMA_PERI_SEL_NONE, half->base + ESP_AXI_DMA_PERI_SEL);
	/* The handler must be done with this channel before another gets in. */
	synchronize_irq(half->irq);

	guard(spinlock_irqsave)(&adma->lock);
	WRITE_ONCE(half->chan, NULL);
	c->half = NULL;
	c->dir = DMA_TRANS_NONE;
}

static dma_addr_t esp_axi_dma_last_lli(struct esp_axi_dma_desc *desc)
{
	return desc->phys + (desc->nr_lli - 1) * sizeof(*desc->lli);
}

static void esp_axi_dma_rx_stop(struct esp_axi_dma_chan *c)
{
	void __iomem *in = c->half->base;
	u32 conf0;

	writel(0, in + ESP_AXI_DMA_INT_ENA);
	writel(ESP_AXI_DMA_INLINK_STOP, in + ESP_AXI_DMA_IN_LINK1);
	conf0 = readl(in + ESP_AXI_DMA_IN_CONF0);
	writel(conf0 | ESP_AXI_DMA_IN_RST, in + ESP_AXI_DMA_IN_CONF0);
	writel(conf0, in + ESP_AXI_DMA_IN_CONF0);
	writel(ESP_AXI_DMA_IN_INT_ALL, in + ESP_AXI_DMA_INT_CLR);
}

static void esp_axi_dma_stop(struct esp_axi_dma_chan *c)
{
	void __iomem *out = c->half->base;
	u32 conf0;

	if (c->dir == DMA_DEV_TO_MEM) {
		esp_axi_dma_rx_stop(c);
		return;
	}

	writel(0, out + ESP_AXI_DMA_INT_ENA);
	writel(ESP_AXI_DMA_OUTLINK_STOP, out + ESP_AXI_DMA_OUT_LINK1);
	/* Reset the state machine: the descriptors are freed after this. */
	conf0 = readl(out + ESP_AXI_DMA_OUT_CONF0);
	writel(conf0 | ESP_AXI_DMA_OUT_RST, out + ESP_AXI_DMA_OUT_CONF0);
	writel(conf0, out + ESP_AXI_DMA_OUT_CONF0);
	writel(ESP_AXI_DMA_OUT_INT_ALL, out + ESP_AXI_DMA_INT_CLR);
}

/*
 * Same order as the vendor HAL: reset the half, point it at the first
 * descriptor, then start it. The end of frame flag of a repeated transfer is
 * raised when the data is fetched from memory, not when the peripheral has
 * taken it.
 */
static void esp_axi_dma_start(struct esp_axi_dma_chan *c)
{
	void __iomem *out = c->half->base;
	u32 ena = ESP_AXI_DMA_OUT_DSCR_ERR;
	u32 conf0;

	conf0 = ESP_AXI_DMA_OUTDSCR_BURST_EN |
		FIELD_PREP(ESP_AXI_DMA_OUT_BURST_SIZE_SEL,
			   ESP_AXI_DMA_OUT_BURST_64);
	if (c->desc->sg) {
		conf0 |= ESP_AXI_DMA_OUT_EOF_MODE;
		ena |= ESP_AXI_DMA_OUT_EOF;
	}

	writel(conf0 | ESP_AXI_DMA_OUT_RST, out + ESP_AXI_DMA_OUT_CONF0);
	writel(conf0, out + ESP_AXI_DMA_OUT_CONF0);

	writel(FIELD_PREP(ESP_AXI_DMA_PERI_SEL_MASK, c->periph),
	       out + ESP_AXI_DMA_PERI_SEL);

	writel(ESP_AXI_DMA_OUT_INT_ALL, out + ESP_AXI_DMA_INT_CLR);
	writel(ena, out + ESP_AXI_DMA_INT_ENA);

	writel(lower_32_bits(c->desc->phys), out + ESP_AXI_DMA_OUT_LINK2);
	writel(ESP_AXI_DMA_OUTLINK_START, out + ESP_AXI_DMA_OUT_LINK1);
}

/*
 * Receive into the buffer of c->desc from its start. The half is stopped and
 * reset first, as the vendor driver does between two frames: what is left of
 * the previous transfer is dropped. The hardware writes the number of bytes
 * it stored to each descriptor, which is cleared here.
 */
static void esp_axi_dma_rx_start(struct esp_axi_dma_chan *c)
{
	struct esp_axi_dma_desc *desc = c->desc;
	void __iomem *in = c->half->base;
	unsigned int i;
	u32 conf0;

	for (i = 0; i < desc->nr_lli; i++) {
		u32 ctrl = le32_to_cpu(desc->lli[i].ctrl);

		desc->lli[i].ctrl = cpu_to_le32((ctrl & ESP_AXI_DMA_LLI_SIZE) |
						ESP_AXI_DMA_LLI_OWNER_DMA);
	}
	desc->failed = false;

	conf0 = ESP_AXI_DMA_INDSCR_BURST_EN |
		FIELD_PREP(ESP_AXI_DMA_IN_BURST_SIZE_SEL,
			   ESP_AXI_DMA_IN_BURST_64);

	writel(ESP_AXI_DMA_INLINK_STOP, in + ESP_AXI_DMA_IN_LINK1);
	writel(conf0 | ESP_AXI_DMA_IN_RST, in + ESP_AXI_DMA_IN_CONF0);
	writel(conf0, in + ESP_AXI_DMA_IN_CONF0);

	writel(FIELD_PREP(ESP_AXI_DMA_PERI_SEL_MASK, c->periph),
	       in + ESP_AXI_DMA_PERI_SEL);

	writel(ESP_AXI_DMA_IN_INT_ALL, in + ESP_AXI_DMA_INT_CLR);
	writel(ESP_AXI_DMA_IN_SUC_EOF | ESP_AXI_DMA_IN_DSCR_ERR |
	       ESP_AXI_DMA_IN_DSCR_EMPTY | ESP_AXI_DMA_IN_FIFO_OVF,
	       in + ESP_AXI_DMA_INT_ENA);

	writel(lower_32_bits(desc->phys), in + ESP_AXI_DMA_IN_LINK2);
	writel(ESP_AXI_DMA_INLINK_START, in + ESP_AXI_DMA_IN_LINK1);
}

/* What the hardware did not fill of the buffer of a receive transfer. */
static u32 esp_axi_dma_rx_residue(struct esp_axi_dma_desc *desc)
{
	size_t done = 0;
	unsigned int i;

	for (i = 0; i < desc->nr_lli; i++) {
		u32 ctrl = le32_to_cpu(desc->lli[i].ctrl);

		done += FIELD_GET(ESP_AXI_DMA_LLI_LENGTH, ctrl);
		if (ctrl & ESP_AXI_DMA_LLI_SUC_EOF)
			break;
	}

	return desc->len - min(done, desc->len);
}

/*
 * The peripheral ended the running receive transfer. Move to the next issued
 * one if there is one to move to, or receive the same again if it is a
 * repeated one, in which case nothing is reported: its buffer is overwritten.
 */
static void esp_axi_dma_rx_done(struct esp_axi_dma_chan *c)
{
	struct virt_dma_desc *vd = vchan_next_desc(&c->vc);
	struct esp_axi_dma_desc *desc = c->desc;
	bool repeat = desc->vd.tx.flags & DMA_PREP_REPEAT;

	if (vd && repeat && !(vd->tx.flags & DMA_PREP_LOAD_EOT))
		vd = NULL;

	if (vd || !repeat) {
		desc->vd.tx_result.result = desc->failed ?
			DMA_TRANS_READ_FAILED : DMA_TRANS_NOERROR;
		desc->vd.tx_result.residue = esp_axi_dma_rx_residue(desc);
		vchan_cookie_complete(&desc->vd);
		c->desc = NULL;
	}

	if (vd) {
		list_del(&vd->node);
		c->desc = to_esp_axi_dma_desc(vd);
	}

	if (c->desc)
		esp_axi_dma_rx_start(c);
	else
		esp_axi_dma_rx_stop(c);
}

/*
 * Take the next issued transfer. An idle channel starts it. A receiving one,
 * or one that sends a scatterlist, takes it when the running transfer ends. One
 * that sends a repeated transfer moves to it at the end of the current pass, if
 * the transfer asks for that, and one move at a time: the hardware reads
 * descriptors ahead, so the running ring may go round once more before the new
 * one is reached. The end of frame interrupt, which names the descriptor it
 * comes from, tells when that happened; it is only enabled while a move is
 * pending.
 */
static void esp_axi_dma_load(struct esp_axi_dma_chan *c)
{
	struct virt_dma_desc *vd = vchan_next_desc(&c->vc);
	void __iomem *out = c->half->base;
	struct esp_axi_dma_desc *desc;

	if (!vd || c->next)
		return;

	desc = to_esp_axi_dma_desc(vd);

	if (!c->desc) {
		list_del(&vd->node);
		c->desc = desc;
		if (c->dir == DMA_DEV_TO_MEM)
			esp_axi_dma_rx_start(c);
		else
			esp_axi_dma_start(c);
		return;
	}

	if (c->dir == DMA_DEV_TO_MEM || c->desc->sg ||
	    !(vd->tx.flags & DMA_PREP_LOAD_EOT))
		return;

	list_del(&vd->node);
	c->next = desc;

	c->desc->lli[c->desc->nr_lli - 1].next =
		cpu_to_le32(lower_32_bits(desc->phys));

	writel(ESP_AXI_DMA_OUT_EOF, out + ESP_AXI_DMA_INT_CLR);
	writel(ESP_AXI_DMA_OUT_DSCR_ERR | ESP_AXI_DMA_OUT_EOF,
	       out + ESP_AXI_DMA_INT_ENA);
}

/* The running scatterlist has been sent, or stopped on a bad descriptor. */
static void esp_axi_dma_tx_done(struct esp_axi_dma_chan *c, bool failed)
{
	struct esp_axi_dma_desc *desc = c->desc;

	if (failed) {
		esp_axi_dma_stop(c);
		desc->vd.tx_result.result = DMA_TRANS_WRITE_FAILED;
		desc->vd.tx_result.residue = desc->len;
	}

	vchan_cookie_complete(&desc->vd);
	c->desc = NULL;
	esp_axi_dma_load(c);
}

static irqreturn_t esp_axi_dma_out_irq(int irq, void *data)
{
	struct esp_axi_dma_half *half = data;
	struct esp_axi_dma_chan *c = READ_ONCE(half->chan);
	void __iomem *out = half->base;
	u32 status, eof_addr;

	if (!c)
		return IRQ_NONE;

	/* Under the lock: the status belongs to the transfer that is running. */
	spin_lock(&c->vc.lock);

	status = readl(out + ESP_AXI_DMA_INT_ST);
	if (!status) {
		spin_unlock(&c->vc.lock);
		return IRQ_NONE;
	}

	writel(status, out + ESP_AXI_DMA_INT_CLR);

	if (c->desc && c->desc->sg) {
		esp_axi_dma_tx_done(c, status & ESP_AXI_DMA_OUT_DSCR_ERR);
	} else if ((status & ESP_AXI_DMA_OUT_EOF) && c->next) {
		eof_addr = readl(out + ESP_AXI_DMA_OUT_EOF_DES_ADDR);

		/* A pass of the new ring has ended: the old one is free. */
		if (eof_addr == lower_32_bits(esp_axi_dma_last_lli(c->next))) {
			vchan_cookie_complete(&c->desc->vd);
			c->desc = c->next;
			c->next = NULL;

			writel(ESP_AXI_DMA_OUT_DSCR_ERR,
			       out + ESP_AXI_DMA_INT_ENA);
			esp_axi_dma_load(c);
		}
	}

	spin_unlock(&c->vc.lock);

	if (status & ESP_AXI_DMA_OUT_DSCR_ERR)
		dev_err_ratelimited(c->vc.chan.device->dev,
				    "channel %d descriptor error\n",
				    c->vc.chan.chan_id);

	return IRQ_HANDLED;
}

static irqreturn_t esp_axi_dma_in_irq(int irq, void *data)
{
	struct esp_axi_dma_half *half = data;
	struct esp_axi_dma_chan *c = READ_ONCE(half->chan);
	void __iomem *in = half->base;
	u32 status;

	if (!c)
		return IRQ_NONE;

	/* Under the lock: the status belongs to the transfer that is running. */
	spin_lock(&c->vc.lock);

	status = readl(in + ESP_AXI_DMA_INT_ST);
	if (!status) {
		spin_unlock(&c->vc.lock);
		return IRQ_NONE;
	}

	writel(status, in + ESP_AXI_DMA_INT_CLR);

	if (c->desc) {
		u32 errors = status & ~ESP_AXI_DMA_IN_SUC_EOF;
		u32 end = ESP_AXI_DMA_IN_SUC_EOF | ESP_AXI_DMA_IN_DSCR_ERR |
			  ESP_AXI_DMA_IN_DSCR_EMPTY;

		/*
		 * Running out of descriptors is how a full scatterlist ends
		 * if the peripheral does not end it, and no error. If it is
		 * not full yet, the peripheral has still to end it.
		 */
		if (c->desc->sg) {
			errors &= ~ESP_AXI_DMA_IN_DSCR_EMPTY;
			if (esp_axi_dma_rx_residue(c->desc))
				end &= ~ESP_AXI_DMA_IN_DSCR_EMPTY;
		}

		if (errors)
			c->desc->failed = true;

		/*
		 * A transfer also ends, as a failed one, when the half has
		 * stopped: on a descriptor error, or with its buffer full
		 * before the peripheral ended it.
		 */
		if (status & end)
			esp_axi_dma_rx_done(c);
	}

	spin_unlock(&c->vc.lock);

	if (status & ESP_AXI_DMA_IN_DSCR_ERR)
		dev_err_ratelimited(c->vc.chan.device->dev,
				    "channel %d descriptor error\n",
				    c->vc.chan.chan_id);

	return IRQ_HANDLED;
}

static void esp_axi_dma_desc_free(struct virt_dma_desc *vd)
{
	struct esp_axi_dma_desc *desc = to_esp_axi_dma_desc(vd);

	dma_free_coherent(vd->tx.chan->device->dev,
			  desc->nr_lli * sizeof(*desc->lli), desc->lli,
			  desc->phys);
	kfree(desc);
}

static struct esp_axi_dma_desc *
esp_axi_dma_desc_alloc(struct dma_chan *chan, unsigned int nr_lli, size_t len)
{
	struct esp_axi_dma_desc *desc;

	desc = kzalloc(sizeof(*desc), GFP_NOWAIT);
	if (!desc)
		return NULL;

	desc->len = len;
	desc->nr_lli = nr_lli;
	desc->lli = dma_alloc_coherent(chan->device->dev,
				       nr_lli * sizeof(*desc->lli),
				       &desc->phys, GFP_NOWAIT);
	if (!desc->lli) {
		kfree(desc);
		return NULL;
	}

	return desc;
}

static struct dma_async_tx_descriptor *
esp_axi_dma_prep_slave_sg(struct dma_chan *chan, struct scatterlist *sgl,
			  unsigned int sg_len, enum dma_transfer_direction dir,
			  unsigned long flags, void *context)
{
	struct esp_axi_dma_chan *c = to_esp_axi_dma_chan(chan);
	bool rx = dir == DMA_DEV_TO_MEM;
	struct esp_axi_dma_desc *desc;
	unsigned int i, n = 0, nr_lli = 0;
	struct scatterlist *sg;
	size_t total = 0;

	if (!rx && dir != DMA_MEM_TO_DEV)
		return NULL;

	/* A scatterlist is neither repeated nor joined to a repeated transfer. */
	if (flags & (DMA_PREP_REPEAT | DMA_PREP_LOAD_EOT))
		return NULL;

	for_each_sg(sgl, sg, sg_len, i) {
		/*
		 * Send from any address and any number of bytes. The vendor
		 * drivers only receive whole words.
		 */
		if (rx && !IS_ALIGNED(sg_dma_address(sg) | sg_dma_len(sg), 4))
			return NULL;

		nr_lli += DIV_ROUND_UP(sg_dma_len(sg), ESP_AXI_DMA_MAX_SEG_SIZE);
		total += sg_dma_len(sg);
	}

	if (!nr_lli || !esp_axi_dma_get_half(c, dir))
		return NULL;

	desc = esp_axi_dma_desc_alloc(chan, nr_lli, total);
	if (!desc)
		return NULL;

	desc->sg = true;

	for_each_sg(sgl, sg, sg_len, i) {
		dma_addr_t buf = sg_dma_address(sg);
		size_t len = sg_dma_len(sg);

		while (len) {
			size_t seg = min_t(size_t, len, ESP_AXI_DMA_MAX_SEG_SIZE);
			struct esp_axi_dma_lli *lli = &desc->lli[n++];
			bool last = n == nr_lli;
			u32 ctrl;

			ctrl = FIELD_PREP(ESP_AXI_DMA_LLI_SIZE, seg) |
			       ESP_AXI_DMA_LLI_OWNER_DMA;
			if (!rx) {
				ctrl |= FIELD_PREP(ESP_AXI_DMA_LLI_LENGTH, seg);
				if (last)
					ctrl |= ESP_AXI_DMA_LLI_SUC_EOF;
			}

			lli->ctrl = cpu_to_le32(ctrl);
			lli->buf = cpu_to_le32(lower_32_bits(buf));
			lli->next = last ? 0 :
				cpu_to_le32(lower_32_bits(desc->phys +
							  n * sizeof(*lli)));

			buf += seg;
			len -= seg;
		}
	}

	return vchan_tx_prep(&c->vc, &desc->vd, flags);
}

static struct dma_async_tx_descriptor *
esp_axi_dma_prep_interleaved(struct dma_chan *chan,
			     struct dma_interleaved_template *xt,
			     unsigned long flags)
{
	struct esp_axi_dma_chan *c = to_esp_axi_dma_chan(chan);
	bool rx = xt->dir == DMA_DEV_TO_MEM;
	struct esp_axi_dma_desc *desc;
	unsigned int i;
	dma_addr_t buf;
	size_t len;

	/*
	 * One contiguous buffer, sent to the peripheral again and again or
	 * filled by it.
	 */
	if (xt->numf != 1 || xt->frame_size != 1 || !xt->sgl[0].size)
		return NULL;

	if (!rx && (xt->dir != DMA_MEM_TO_DEV || !(flags & DMA_PREP_REPEAT)))
		return NULL;

	if (!esp_axi_dma_get_half(c, xt->dir))
		return NULL;

	buf = rx ? xt->dst_start : xt->src_start;
	len = xt->sgl[0].size;

	desc = esp_axi_dma_desc_alloc(chan,
				      DIV_ROUND_UP(len, ESP_AXI_DMA_MAX_SEG_SIZE),
				      len);
	if (!desc)
		return NULL;

	for (i = 0; i < desc->nr_lli; i++) {
		size_t seg = min_t(size_t, len, ESP_AXI_DMA_MAX_SEG_SIZE);
		struct esp_axi_dma_lli *lli = &desc->lli[i];
		unsigned int next = (i + 1) % desc->nr_lli;
		u32 ctrl;

		ctrl = FIELD_PREP(ESP_AXI_DMA_LLI_SIZE, seg) |
		       ESP_AXI_DMA_LLI_OWNER_DMA;
		if (!rx) {
			ctrl |= FIELD_PREP(ESP_AXI_DMA_LLI_LENGTH, seg);
			if (!next)
				ctrl |= ESP_AXI_DMA_LLI_SUC_EOF;
		}

		lli->ctrl = cpu_to_le32(ctrl);
		lli->buf = cpu_to_le32(lower_32_bits(buf));
		/* A ring to send from, a list that ends to receive into. */
		if (rx && !next)
			lli->next = 0;
		else
			lli->next = cpu_to_le32(lower_32_bits(desc->phys +
							      next * sizeof(*lli)));

		buf += seg;
		len -= seg;
	}

	return vchan_tx_prep(&c->vc, &desc->vd, flags);
}

/* Nothing to configure: the peripheral has no address and no burst size. */
static int esp_axi_dma_config(struct dma_chan *chan,
			      struct dma_slave_config *config)
{
	return 0;
}

static void esp_axi_dma_issue_pending(struct dma_chan *chan)
{
	struct esp_axi_dma_chan *c = to_esp_axi_dma_chan(chan);
	unsigned long flags;

	spin_lock_irqsave(&c->vc.lock, flags);
	if (vchan_issue_pending(&c->vc))
		esp_axi_dma_load(c);
	spin_unlock_irqrestore(&c->vc.lock, flags);
}

/* The position within a transfer is not tracked: all of it or nothing is left. */
static enum dma_status esp_axi_dma_tx_status(struct dma_chan *chan,
					     dma_cookie_t cookie,
					     struct dma_tx_state *state)
{
	struct esp_axi_dma_chan *c = to_esp_axi_dma_chan(chan);
	struct esp_axi_dma_desc *desc = NULL;
	struct virt_dma_desc *vd;
	enum dma_status ret;
	unsigned long flags;

	ret = dma_cookie_status(chan, cookie, state);
	if (ret == DMA_COMPLETE || !state)
		return ret;

	spin_lock_irqsave(&c->vc.lock, flags);
	if (c->desc && c->desc->vd.tx.cookie == cookie) {
		desc = c->desc;
	} else if (c->next && c->next->vd.tx.cookie == cookie) {
		desc = c->next;
	} else {
		vd = vchan_find_desc(&c->vc, cookie);
		if (vd)
			desc = to_esp_axi_dma_desc(vd);
	}
	dma_set_residue(state, desc ? desc->len : 0);
	spin_unlock_irqrestore(&c->vc.lock, flags);

	return ret;
}

/*
 * The descriptors come from dma_alloc_coherent(), which may not be freed
 * with interrupts off, and this may be called from atomic context: leave
 * everything to esp_axi_dma_synchronize().
 */
static int esp_axi_dma_terminate_all(struct dma_chan *chan)
{
	struct esp_axi_dma_chan *c = to_esp_axi_dma_chan(chan);
	unsigned long flags;
	LIST_HEAD(head);

	spin_lock_irqsave(&c->vc.lock, flags);
	if (c->half)
		esp_axi_dma_stop(c);
	vchan_get_all_descriptors(&c->vc, &head);
	list_splice_tail(&head, &c->vc.desc_terminated);
	if (c->desc) {
		vchan_terminate_vdesc(&c->desc->vd);
		c->desc = NULL;
	}
	if (c->next) {
		vchan_terminate_vdesc(&c->next->vd);
		c->next = NULL;
	}
	spin_unlock_irqrestore(&c->vc.lock, flags);

	return 0;
}

static void esp_axi_dma_synchronize(struct dma_chan *chan)
{
	struct esp_axi_dma_chan *c = to_esp_axi_dma_chan(chan);

	vchan_synchronize(&c->vc);
}

static void esp_axi_dma_free_chan_resources(struct dma_chan *chan)
{
	struct esp_axi_dma_chan *c = to_esp_axi_dma_chan(chan);

	esp_axi_dma_terminate_all(chan);
	vchan_synchronize(&c->vc);
	vchan_free_chan_resources(&c->vc);

	esp_axi_dma_put_half(c);
}

static int esp_axi_dma_init_half(struct platform_device *pdev,
				 struct esp_axi_dma_half *half,
				 const char *name, irq_handler_t handler)
{
	struct device *dev = &pdev->dev;
	int ret;

	writel(0, half->base + ESP_AXI_DMA_INT_ENA);

	half->irq = platform_get_irq_byname(pdev, name);
	if (half->irq < 0)
		return half->irq;

	ret = devm_request_irq(dev, half->irq, handler, 0, dev_name(dev), half);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request %s\n", name);

	return 0;
}

static struct dma_chan *esp_axi_dma_xlate(struct of_phandle_args *spec,
					  struct of_dma *ofdma)
{
	struct esp_axi_dma *adma = ofdma->of_dma_data;
	struct dma_chan *chan;

	if (spec->args_count != 1 ||
	    spec->args[0] >= ESP_AXI_DMA_PERI_SEL_NONE)
		return NULL;

	chan = dma_get_any_slave_channel(&adma->ddev);
	if (!chan)
		return NULL;

	to_esp_axi_dma_chan(chan)->periph = spec->args[0];

	return chan;
}

static void esp_axi_dma_assert_reset(void *data)
{
	reset_control_assert(data);
}

static void esp_axi_dma_of_dma_free(void *data)
{
	of_dma_controller_free(data);
}

static int esp_axi_dma_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct esp_axi_dma *adma;
	struct dma_device *ddev;
	struct clk *clk;
	unsigned int i;
	int ret;

	adma = devm_kzalloc(dev, sizeof(*adma), GFP_KERNEL);
	if (!adma)
		return -ENOMEM;

	adma->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(adma->base))
		return PTR_ERR(adma->base);

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get clock\n");

	adma->rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(adma->rst))
		return dev_err_probe(dev, PTR_ERR(adma->rst),
				     "failed to get reset\n");

	/* Start from the reset state, whatever the boot stages left. */
	ret = reset_control_assert(adma->rst);
	if (ret)
		return dev_err_probe(dev, ret, "failed to assert reset\n");

	ret = reset_control_deassert(adma->rst);
	if (ret)
		return dev_err_probe(dev, ret, "failed to deassert reset\n");

	ret = devm_add_action_or_reset(dev, esp_axi_dma_assert_reset,
				       adma->rst);
	if (ret)
		return ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	/* A segment of any length is split over as many descriptors as needed. */
	dma_set_max_seg_size(dev, UINT_MAX);

	/* The windows the vendor HAL opens: HP SRAM, flash and external RAM. */
	writel(ESP_AXI_DMA_INTR_MEM_START,
	       adma->base + ESP_AXI_DMA_INTR_MEM_START_ADDR);
	writel(ESP_AXI_DMA_INTR_MEM_END,
	       adma->base + ESP_AXI_DMA_INTR_MEM_END_ADDR);
	writel(ESP_AXI_DMA_EXTR_MEM_START,
	       adma->base + ESP_AXI_DMA_EXTR_MEM_START_ADDR);
	writel(ESP_AXI_DMA_EXTR_MEM_END,
	       adma->base + ESP_AXI_DMA_EXTR_MEM_END_ADDR);

	ddev = &adma->ddev;
	ddev->dev = dev;
	INIT_LIST_HEAD(&ddev->channels);

	spin_lock_init(&adma->lock);

	for (i = 0; i < ESP_AXI_DMA_NR_CHANS; i++) {
		struct esp_axi_dma_chan *c = &adma->chans[i];

		c->periph = ESP_AXI_DMA_PERI_SEL_NONE;
		c->dir = DMA_TRANS_NONE;
		c->vc.desc_free = esp_axi_dma_desc_free;
		vchan_init(&c->vc, ddev);
	}

	for (i = 0; i < ESP_AXI_DMA_NR_PAIRS; i++) {
		char name[8];

		adma->tx[i].base = adma->base + ESP_AXI_DMA_OUT_CH(i);
		snprintf(name, sizeof(name), "out%u", i);
		ret = esp_axi_dma_init_half(pdev, &adma->tx[i], name,
					    esp_axi_dma_out_irq);
		if (ret)
			return ret;

		adma->rx[i].base = adma->base + ESP_AXI_DMA_IN_CH(i);
		writel(ESP_AXI_DMA_IN_INT_ALL,
		       adma->rx[i].base + ESP_AXI_DMA_INT_CLR);
		snprintf(name, sizeof(name), "in%u", i);
		ret = esp_axi_dma_init_half(pdev, &adma->rx[i], name,
					    esp_axi_dma_in_irq);
		if (ret)
			return ret;
	}

	dma_cap_set(DMA_SLAVE, ddev->cap_mask);
	dma_cap_set(DMA_INTERLEAVE, ddev->cap_mask);
	dma_cap_set(DMA_REPEAT, ddev->cap_mask);
	dma_cap_set(DMA_LOAD_EOT, ddev->cap_mask);

	ddev->device_free_chan_resources = esp_axi_dma_free_chan_resources;
	ddev->device_prep_slave_sg = esp_axi_dma_prep_slave_sg;
	ddev->device_prep_interleaved_dma = esp_axi_dma_prep_interleaved;
	ddev->device_config = esp_axi_dma_config;
	ddev->device_issue_pending = esp_axi_dma_issue_pending;
	ddev->device_tx_status = esp_axi_dma_tx_status;
	ddev->device_terminate_all = esp_axi_dma_terminate_all;
	ddev->device_synchronize = esp_axi_dma_synchronize;
	ddev->dst_addr_widths = BIT(DMA_SLAVE_BUSWIDTH_1_BYTE) |
				BIT(DMA_SLAVE_BUSWIDTH_2_BYTES) |
				BIT(DMA_SLAVE_BUSWIDTH_4_BYTES);
	ddev->src_addr_widths = ddev->dst_addr_widths;
	ddev->directions = BIT(DMA_MEM_TO_DEV) | BIT(DMA_DEV_TO_MEM);
	ddev->residue_granularity = DMA_RESIDUE_GRANULARITY_DESCRIPTOR;

	ret = dmaenginem_async_device_register(ddev);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register DMA device\n");

	ret = of_dma_controller_register(dev->of_node, esp_axi_dma_xlate,
					 adma);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register DMA controller\n");

	return devm_add_action_or_reset(dev, esp_axi_dma_of_dma_free,
					dev->of_node);
}

static const struct of_device_id esp_axi_dma_of_match[] = {
	{ .compatible = "esp,esp32s31-axi-dma" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, esp_axi_dma_of_match);

static struct platform_driver esp_axi_dma_driver = {
	.probe = esp_axi_dma_probe,
	.driver = {
		.name = "esp32s31-axi-dma",
		.of_match_table = esp_axi_dma_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(esp_axi_dma_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Espressif ESP32-S31 AXI DMA controller driver");
MODULE_LICENSE("GPL");
