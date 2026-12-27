// SPDX-License-Identifier: GPL-2.0-only
/*
 * DMA controller driver for the Rockchip RV1126B
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 *
 * The controller has up to 64 logical channels, which share a smaller number
 * of physical ones. The hardware assigns the physical channels on its own, so
 * only the logical channels matter here. The request line of a peripheral is
 * tied to the logical channel of the same number.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/dmaengine.h>
#include <linux/dmapool.h>
#include <linux/err.h>
#include <linux/hw_bitfield.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/log2.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_dma.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/sizes.h>
#include <linux/slab.h>

#include "virt-dma.h"

/* Common registers */
#define RKDMA_VER			0x0000
#define RKDMA_VER_1_2			0x00010002
#define RKDMA_CFG			0x0004
#define RKDMA_CFG_EN			BIT(0)
#define RKDMA_CFG_IRQ_EN		BIT(2)
#define RKDMA_DYNCTL			0x0014
#define RKDMA_IS(n)			(0x0018 + (n) * 4)
#define RKDMA_IE(n)			(0x0020 + (n) * 4)
#define RKDMA_CAP0			0x0030
#define RKDMA_CAP0_LCH_NUM		GENMASK(5, 0)
#define RKDMA_CAP0_PCH_NUM		GENMASK(11, 6)
#define RKDMA_CAP0_BUF_DEPTH		GENMASK(31, 21)
#define RKDMA_CAP1			0x0034
#define RKDMA_CAP1_AXI_SIZE		GENMASK(2, 0)
#define RKDMA_PCH_EN			0x0040

/* Registers of each logical channel */
#define RKDMA_LCH(n)			(0x0100 + (n) * 0x40)
#define RKDMA_LCH_CTL0			0x0000
#define RKDMA_LCH_CTL0_EN		BIT(0)
#define RKDMA_LCH_CMDBA			0x0008
#define RKDMA_LCH_TRF_CMD		0x000c
#define RKDMA_LCH_TRF_CMD_START		BIT(0)
#define RKDMA_LCH_TRF_CMD_SRC_MT	GENMASK(11, 10)
#define RKDMA_LCH_TRF_CMD_DST_MT	GENMASK(13, 12)
#define RKDMA_LCH_TRF_CMD_TT_FC		GENMASK(15, 14)
#define RKDMA_LCH_IS			0x0014
#define RKDMA_LCH_IE			0x0018
#define RKDMA_LCH_INT_DMA_DONE		BIT(0)
#define RKDMA_LCH_INT_BLOCK_DONE	BIT(1)
#define RKDMA_LCH_INT_SRC_RD_ERR	BIT(6)
#define RKDMA_LCH_INT_DST_WR_ERR	BIT(7)
#define RKDMA_LCH_INT_CMD_RD_ERR	BIT(8)
#define RKDMA_LCH_INT_CMD_WR_ERR	BIT(9)
#define RKDMA_LCH_INT_LLI_RD_ERR	BIT(10)
#define RKDMA_LCH_INT_LLI_INVALID	BIT(11)
#define RKDMA_LCH_INT_ERR		(RKDMA_LCH_INT_SRC_RD_ERR | \
					 RKDMA_LCH_INT_DST_WR_ERR | \
					 RKDMA_LCH_INT_CMD_RD_ERR | \
					 RKDMA_LCH_INT_CMD_WR_ERR | \
					 RKDMA_LCH_INT_LLI_RD_ERR | \
					 RKDMA_LCH_INT_LLI_INVALID)

/* Values of the SRC_MT, DST_MT and TT_FC fields */
#define RKDMA_MT_LINK_LIST		2
#define RKDMA_TT_MEM_TO_MEM		0
#define RKDMA_TT_MEM_TO_DEV		1
#define RKDMA_TT_DEV_TO_MEM		2

/* Fields of the linked list items */
#define RKDMA_LLI_CTL0_VALID		BIT(0)
#define RKDMA_LLI_CTL0_LAST		BIT(1)
#define RKDMA_LLI_CTL0_IOC		BIT(3)
#define RKDMA_LLI_CTL0_CNT_CLR		BIT(4)
#define RKDMA_LLI_CTL0_MSIZE		GENMASK(31, 15)
#define RKDMA_LLI_CTL1_SRC_INCR		BIT(0)
#define RKDMA_LLI_CTL1_SRC_SIZE		GENMASK(4, 2)
#define RKDMA_LLI_CTL1_SRC_LEN		GENMASK(10, 5)
#define RKDMA_LLI_CTL1_SRC_OSR		GENMASK(14, 11)
#define RKDMA_LLI_CTL1_DST_INCR		BIT(16)
#define RKDMA_LLI_CTL1_DST_SIZE		GENMASK(20, 18)
#define RKDMA_LLI_CTL1_DST_LEN		GENMASK(26, 21)
#define RKDMA_LLI_CTL1_DST_OSR		GENMASK(30, 27)
#define RKDMA_LLI_CFG_SRC_MT		GENMASK(1, 0)
#define RKDMA_LLI_CFG_DST_MT		GENMASK(5, 4)
#define RKDMA_LLI_CFG_TT_FC		GENMASK(9, 8)

#define RKDMA_MAX_LCH			64
#define RKDMA_MAX_BURST			16
#define RKDMA_OUTSTANDING		4
#define RKDMA_LLI_ALIGN			64
/* The length field has 25 bits, stay at a multiple of any burst size */
#define RKDMA_LLI_MAX_LEN		SZ_16M

#define RKDMA_BUSWIDTHS			(BIT(DMA_SLAVE_BUSWIDTH_1_BYTE) | \
					 BIT(DMA_SLAVE_BUSWIDTH_2_BYTES) | \
					 BIT(DMA_SLAVE_BUSWIDTH_4_BYTES) | \
					 BIT(DMA_SLAVE_BUSWIDTH_8_BYTES) | \
					 BIT(DMA_SLAVE_BUSWIDTH_16_BYTES))

/* Linked list item as read, and for the first one written, by the hardware */
struct rkdma_lli {
	__le32 ctl0;
	__le32 ctl1;
	__le32 src;
	__le32 dst;
	__le32 len;
	__le32 next;
	__le16 src_high;
	__le16 dst_high;
	__le16 next_high;
	__le16 index;
	__le32 cfg;
	__le32 done;
	__le32 src_reload;
	__le32 dst_reload;
	__le16 src_reload_high;
	__le16 dst_reload_high;
	__le32 stride_ch;
	__le32 stride_inc;
	__le32 reserved;
};
static_assert(sizeof(struct rkdma_lli) == 64);

struct rkdma_item {
	struct rkdma_lli *lli;
	dma_addr_t phys;
	/* Start of the memory side, which is the one that moves */
	dma_addr_t addr;
	u32 len;
};

struct rkdma_desc {
	struct virt_dma_desc vd;
	enum dma_transfer_direction dir;
	bool cyclic;
	size_t size;
	/*
	 * The first item describes no data. It holds the settings of the whole
	 * list and the hardware stores the current position in it.
	 */
	unsigned int num_items;
	struct rkdma_item items[] __counted_by(num_items);
};

struct rkdma_chan {
	struct virt_dma_chan vc;
	void __iomem *base;
	struct rkdma_desc *desc;
	struct dma_slave_config config;
};

struct rkdma {
	struct dma_device ddev;
	void __iomem *base;
	struct clk_bulk_data *clks;
	int num_clks;
	struct dma_pool *pool;
	unsigned int bus_width;
	unsigned int max_burst;
	unsigned int num_chans;
	struct rkdma_chan chans[RKDMA_MAX_LCH];
};

/* What the items of a transfer have in common */
struct rkdma_params {
	enum dma_transfer_direction dir;
	dma_addr_t dev_addr;
	u32 ctl0;
	u32 ctl1;
	u32 cfg;
};

static struct rkdma *to_rkdma(struct dma_device *ddev)
{
	return container_of(ddev, struct rkdma, ddev);
}

static struct rkdma_chan *to_rkdma_chan(struct dma_chan *chan)
{
	return container_of(chan, struct rkdma_chan, vc.chan);
}

static struct rkdma_desc *to_rkdma_desc(struct virt_dma_desc *vd)
{
	return container_of(vd, struct rkdma_desc, vd);
}

static u32 rkdma_transfer_type(enum dma_transfer_direction dir)
{
	switch (dir) {
	case DMA_MEM_TO_DEV:
		return RKDMA_TT_MEM_TO_DEV;
	case DMA_DEV_TO_MEM:
		return RKDMA_TT_DEV_TO_MEM;
	default:
		return RKDMA_TT_MEM_TO_MEM;
	}
}

static void rkdma_chan_stop(struct rkdma_chan *c)
{
	u32 val;

	writel(0, c->base + RKDMA_LCH_IE);
	writel(0, c->base + RKDMA_LCH_CTL0);
	if (readl_poll_timeout_atomic(c->base + RKDMA_LCH_CTL0, val,
				      !(val & RKDMA_LCH_CTL0_EN), 1, 100))
		dev_warn(c->vc.chan.device->dev, "channel %d doesn't stop\n",
			 c->vc.chan.chan_id);
	writel(readl(c->base + RKDMA_LCH_IS), c->base + RKDMA_LCH_IS);
}

/* Called with the lock of the virtual channel held */
static void rkdma_chan_start_next(struct rkdma_chan *c)
{
	struct virt_dma_desc *vd = vchan_next_desc(&c->vc);
	struct rkdma_desc *desc;
	u32 irqs = RKDMA_LCH_INT_ERR;

	if (!vd) {
		c->desc = NULL;
		return;
	}

	list_del(&vd->node);
	desc = to_rkdma_desc(vd);
	c->desc = desc;

	irqs |= desc->cyclic ? RKDMA_LCH_INT_BLOCK_DONE : RKDMA_LCH_INT_DMA_DONE;

	writel(RKDMA_LCH_CTL0_EN, c->base + RKDMA_LCH_CTL0);
	writel(irqs, c->base + RKDMA_LCH_IE);
	writel(lower_32_bits(desc->items[0].phys), c->base + RKDMA_LCH_CMDBA);
	writel(FIELD_PREP_WM16(RKDMA_LCH_TRF_CMD_SRC_MT, RKDMA_MT_LINK_LIST) |
	       FIELD_PREP_WM16(RKDMA_LCH_TRF_CMD_DST_MT, RKDMA_MT_LINK_LIST) |
	       FIELD_PREP_WM16(RKDMA_LCH_TRF_CMD_TT_FC,
			       rkdma_transfer_type(desc->dir)) |
	       FIELD_PREP_WM16(RKDMA_LCH_TRF_CMD_START, 1),
	       c->base + RKDMA_LCH_TRF_CMD);
}

static void rkdma_chan_error(struct rkdma_chan *c, u32 status)
{
	struct rkdma_desc *desc = c->desc;

	dev_err_ratelimited(c->vc.chan.device->dev,
			    "channel %d failed, status 0x%x\n",
			    c->vc.chan.chan_id, status);

	if (status & RKDMA_LCH_INT_SRC_RD_ERR)
		desc->vd.tx_result.result = DMA_TRANS_READ_FAILED;
	else if (status & RKDMA_LCH_INT_DST_WR_ERR)
		desc->vd.tx_result.result = DMA_TRANS_WRITE_FAILED;
	else
		desc->vd.tx_result.result = DMA_TRANS_ABORTED;
	desc->vd.tx_result.residue = desc->size;
}

static void rkdma_chan_irq(struct rkdma_chan *c)
{
	u32 status;

	guard(spinlock)(&c->vc.lock);

	status = readl(c->base + RKDMA_LCH_IS);
	writel(status, c->base + RKDMA_LCH_IS);

	if (!c->desc)
		return;

	if (status & RKDMA_LCH_INT_ERR) {
		rkdma_chan_error(c, status);
	} else if (c->desc->cyclic) {
		if (status & RKDMA_LCH_INT_BLOCK_DONE)
			vchan_cyclic_callback(&c->desc->vd);
		return;
	} else if (!(status & RKDMA_LCH_INT_DMA_DONE)) {
		return;
	}

	rkdma_chan_stop(c);
	vchan_cookie_complete(&c->desc->vd);
	rkdma_chan_start_next(c);
}

static irqreturn_t rkdma_irq(int irq, void *data)
{
	struct rkdma *d = data;
	irqreturn_t ret = IRQ_NONE;
	unsigned long pending;
	unsigned int bank, bit;

	for (bank = 0; bank < DIV_ROUND_UP(d->num_chans, 32); bank++) {
		pending = readl(d->base + RKDMA_IS(bank));
		if (!pending)
			continue;

		for_each_set_bit(bit, &pending, 32) {
			if (bank * 32 + bit < d->num_chans)
				rkdma_chan_irq(&d->chans[bank * 32 + bit]);
		}

		writel(pending, d->base + RKDMA_IS(bank));
		ret = IRQ_HANDLED;
	}

	return ret;
}

static void rkdma_desc_free(struct virt_dma_desc *vd)
{
	struct rkdma *d = to_rkdma(vd->tx.chan->device);
	struct rkdma_desc *desc = to_rkdma_desc(vd);
	unsigned int i;

	for (i = 0; i < desc->num_items; i++) {
		if (desc->items[i].lli)
			dma_pool_free(d->pool, desc->items[i].lli,
				      desc->items[i].phys);
	}

	kfree(desc);
}

/* Allocate a transfer with room for num blocks of data */
static struct rkdma_desc *rkdma_desc_alloc(struct rkdma_chan *c,
					   const struct rkdma_params *p,
					   unsigned int num)
{
	struct rkdma *d = to_rkdma(c->vc.chan.device);
	struct rkdma_desc *desc;
	unsigned int i;

	desc = kzalloc_flex(*desc, items, num + 1, GFP_NOWAIT);
	if (!desc)
		return NULL;

	desc->num_items = num + 1;
	desc->dir = p->dir;
	/* rkdma_desc_free() needs it before vchan_tx_prep() sets it */
	desc->vd.tx.chan = &c->vc.chan;

	for (i = 0; i < desc->num_items; i++) {
		struct rkdma_item *item = &desc->items[i];

		item->lli = dma_pool_zalloc(d->pool, GFP_NOWAIT, &item->phys);
		if (!item->lli) {
			rkdma_desc_free(&desc->vd);
			return NULL;
		}

		if (i)
			desc->items[i - 1].lli->next =
				cpu_to_le32(lower_32_bits(item->phys));
	}

	desc->items[0].lli->cfg = cpu_to_le32(p->cfg);

	return desc;
}

/* Fill in block number n, counted from 0 */
static void rkdma_desc_set_block(struct rkdma_desc *desc, unsigned int n,
				 const struct rkdma_params *p, dma_addr_t src,
				 dma_addr_t dst, u32 len)
{
	struct rkdma_item *item = &desc->items[n + 1];

	item->addr = p->dir == DMA_MEM_TO_DEV ? src : dst;
	item->len = len;
	item->lli->src = cpu_to_le32(lower_32_bits(src));
	item->lli->dst = cpu_to_le32(lower_32_bits(dst));
	item->lli->len = cpu_to_le32(len);
	item->lli->ctl0 = cpu_to_le32(p->ctl0);
	item->lli->ctl1 = cpu_to_le32(p->ctl1);
	desc->size += len;
}

/* Fill in block number n of a transfer from or to a peripheral */
static void rkdma_desc_set_slave_block(struct rkdma_desc *desc, unsigned int n,
				       const struct rkdma_params *p,
				       dma_addr_t addr, u32 len)
{
	if (p->dir == DMA_MEM_TO_DEV)
		rkdma_desc_set_block(desc, n, p, addr, p->dev_addr, len);
	else
		rkdma_desc_set_block(desc, n, p, p->dev_addr, addr, len);
}

static void rkdma_desc_end(struct rkdma_desc *desc)
{
	struct rkdma_lli *last = desc->items[desc->num_items - 1].lli;

	last->ctl0 |= cpu_to_le32(RKDMA_LLI_CTL0_LAST);
}

static void rkdma_set_params(struct rkdma_params *p, unsigned int width,
			     unsigned int burst)
{
	/* Both sides use the same accesses, the controller has no packing */
	p->ctl1 = FIELD_PREP(RKDMA_LLI_CTL1_SRC_SIZE, ilog2(width)) |
		  FIELD_PREP(RKDMA_LLI_CTL1_SRC_LEN, burst - 1) |
		  FIELD_PREP(RKDMA_LLI_CTL1_SRC_OSR, RKDMA_OUTSTANDING) |
		  FIELD_PREP(RKDMA_LLI_CTL1_DST_SIZE, ilog2(width)) |
		  FIELD_PREP(RKDMA_LLI_CTL1_DST_LEN, burst - 1) |
		  FIELD_PREP(RKDMA_LLI_CTL1_DST_OSR, RKDMA_OUTSTANDING);
	if (p->dir != DMA_DEV_TO_MEM)
		p->ctl1 |= RKDMA_LLI_CTL1_SRC_INCR;
	if (p->dir != DMA_MEM_TO_DEV)
		p->ctl1 |= RKDMA_LLI_CTL1_DST_INCR;

	p->ctl0 = RKDMA_LLI_CTL0_VALID;
	/* Amount of data to move for each request of the peripheral */
	if (p->dir != DMA_MEM_TO_MEM)
		p->ctl0 |= FIELD_PREP(RKDMA_LLI_CTL0_MSIZE, width * burst);

	p->cfg = FIELD_PREP(RKDMA_LLI_CFG_SRC_MT, RKDMA_MT_LINK_LIST) |
		 FIELD_PREP(RKDMA_LLI_CFG_DST_MT, RKDMA_MT_LINK_LIST) |
		 FIELD_PREP(RKDMA_LLI_CFG_TT_FC, rkdma_transfer_type(p->dir));
}

static int rkdma_set_slave_params(struct rkdma_chan *c, struct rkdma_params *p,
				  enum dma_transfer_direction dir)
{
	struct rkdma *d = to_rkdma(c->vc.chan.device);
	unsigned int width, burst;

	switch (dir) {
	case DMA_MEM_TO_DEV:
		p->dev_addr = c->config.dst_addr;
		width = c->config.dst_addr_width;
		burst = c->config.dst_maxburst;
		break;
	case DMA_DEV_TO_MEM:
		p->dev_addr = c->config.src_addr;
		width = c->config.src_addr_width;
		burst = c->config.src_maxburst;
		break;
	default:
		return -EINVAL;
	}

	if (width > DMA_SLAVE_BUSWIDTH_16_BYTES || !(RKDMA_BUSWIDTHS & BIT(width)))
		return -EINVAL;

	p->dir = dir;
	rkdma_set_params(p, width, clamp(burst, 1, d->max_burst));

	return width;
}

static struct dma_async_tx_descriptor *
rkdma_prep_memcpy(struct dma_chan *chan, dma_addr_t dst, dma_addr_t src,
		  size_t len, unsigned long flags)
{
	struct rkdma_chan *c = to_rkdma_chan(chan);
	struct rkdma *d = to_rkdma(chan->device);
	struct rkdma_params p = { .dir = DMA_MEM_TO_MEM };
	struct rkdma_desc *desc;
	unsigned int n;

	if (!len)
		return NULL;

	/* The controller uses smaller accesses where the alignment needs it */
	rkdma_set_params(&p, d->bus_width, d->max_burst);

	desc = rkdma_desc_alloc(c, &p, DIV_ROUND_UP(len, RKDMA_LLI_MAX_LEN));
	if (!desc)
		return NULL;

	for (n = 0; len; n++) {
		u32 block = min_t(size_t, len, RKDMA_LLI_MAX_LEN);

		rkdma_desc_set_block(desc, n, &p, src, dst, block);
		src += block;
		dst += block;
		len -= block;
	}

	rkdma_desc_end(desc);

	return vchan_tx_prep(&c->vc, &desc->vd, flags);
}

static struct dma_async_tx_descriptor *
rkdma_prep_slave_sg(struct dma_chan *chan, struct scatterlist *sgl,
		    unsigned int sg_len, enum dma_transfer_direction dir,
		    unsigned long flags, void *context)
{
	struct rkdma_chan *c = to_rkdma_chan(chan);
	struct rkdma_params p = {};
	struct rkdma_desc *desc;
	struct scatterlist *sg;
	unsigned int i, n = 0;
	int width, nents;

	width = rkdma_set_slave_params(c, &p, dir);
	if (width < 0)
		return NULL;

	for_each_sg(sgl, sg, sg_len, i) {
		if (!IS_ALIGNED(sg_dma_address(sg) | sg_dma_len(sg), width))
			return NULL;
	}

	nents = sg_nents_for_dma(sgl, sg_len, RKDMA_LLI_MAX_LEN);
	if (nents <= 0)
		return NULL;

	desc = rkdma_desc_alloc(c, &p, nents);
	if (!desc)
		return NULL;

	for_each_sg(sgl, sg, sg_len, i) {
		dma_addr_t addr = sg_dma_address(sg);
		u32 len = sg_dma_len(sg);

		while (len) {
			u32 block = min_t(u32, len, RKDMA_LLI_MAX_LEN);

			rkdma_desc_set_slave_block(desc, n++, &p, addr, block);
			addr += block;
			len -= block;
		}
	}

	rkdma_desc_end(desc);

	return vchan_tx_prep(&c->vc, &desc->vd, flags);
}

static struct dma_async_tx_descriptor *
rkdma_prep_dma_cyclic(struct dma_chan *chan, dma_addr_t addr, size_t len,
		      size_t period_len, enum dma_transfer_direction dir,
		      unsigned long flags)
{
	struct rkdma_chan *c = to_rkdma_chan(chan);
	struct rkdma_params p = {};
	struct rkdma_desc *desc;
	unsigned int i, periods;
	struct rkdma_lli *last;
	int width;

	if (!period_len || period_len > RKDMA_LLI_MAX_LEN || !len ||
	    len % period_len)
		return NULL;

	width = rkdma_set_slave_params(c, &p, dir);
	if (width < 0 || !IS_ALIGNED(addr | period_len, width))
		return NULL;

	p.ctl0 |= RKDMA_LLI_CTL0_IOC;

	periods = len / period_len;
	desc = rkdma_desc_alloc(c, &p, periods);
	if (!desc)
		return NULL;

	desc->cyclic = true;

	for (i = 0; i < periods; i++)
		rkdma_desc_set_slave_block(desc, i, &p, addr + i * period_len,
					   period_len);

	/* Go back to the first period and restart the count of the data */
	last = desc->items[periods].lli;
	last->next = cpu_to_le32(lower_32_bits(desc->items[1].phys));
	last->ctl0 |= cpu_to_le32(RKDMA_LLI_CTL0_CNT_CLR);

	return vchan_tx_prep(&c->vc, &desc->vd, flags);
}

/* Bytes left in the running transfer */
static size_t rkdma_desc_residue(struct rkdma_desc *desc)
{
	struct rkdma_lli *first = desc->items[0].lli;
	size_t left = desc->size;
	unsigned int i;
	u32 pos;

	/* The hardware updates the position after each burst */
	pos = le32_to_cpu(READ_ONCE(*(desc->dir == DMA_MEM_TO_DEV ?
				      &first->src : &first->dst)));

	for (i = 1; i < desc->num_items; i++) {
		u32 offset = pos - lower_32_bits(desc->items[i].addr);

		if (offset < desc->items[i].len)
			return left - offset;
		left -= desc->items[i].len;
	}

	/* Just past the end of a block that no other block follows in memory */
	left = desc->size;
	for (i = 1; i < desc->num_items; i++) {
		left -= desc->items[i].len;
		if (pos == lower_32_bits(desc->items[i].addr) + desc->items[i].len)
			return left;
	}

	/* No burst done yet */
	return desc->size;
}

static enum dma_status rkdma_tx_status(struct dma_chan *chan,
				       dma_cookie_t cookie,
				       struct dma_tx_state *state)
{
	struct rkdma_chan *c = to_rkdma_chan(chan);
	struct virt_dma_desc *vd;
	enum dma_status status;
	size_t residue = 0;

	status = dma_cookie_status(chan, cookie, state);
	if (status == DMA_COMPLETE || !state)
		return status;

	scoped_guard(spinlock_irqsave, &c->vc.lock) {
		vd = vchan_find_desc(&c->vc, cookie);
		if (vd)
			residue = to_rkdma_desc(vd)->size;
		else if (c->desc && c->desc->vd.tx.cookie == cookie)
			residue = rkdma_desc_residue(c->desc);
	}

	dma_set_residue(state, residue);

	return status;
}

static void rkdma_issue_pending(struct dma_chan *chan)
{
	struct rkdma_chan *c = to_rkdma_chan(chan);

	guard(spinlock_irqsave)(&c->vc.lock);

	if (vchan_issue_pending(&c->vc) && !c->desc)
		rkdma_chan_start_next(c);
}

static int rkdma_config(struct dma_chan *chan, struct dma_slave_config *config)
{
	struct rkdma_chan *c = to_rkdma_chan(chan);

	c->config = *config;

	return 0;
}

static int rkdma_terminate_all(struct dma_chan *chan)
{
	struct rkdma_chan *c = to_rkdma_chan(chan);
	LIST_HEAD(head);

	scoped_guard(spinlock_irqsave, &c->vc.lock) {
		if (c->desc) {
			rkdma_chan_stop(c);
			vchan_terminate_vdesc(&c->desc->vd);
			c->desc = NULL;
		}
		vchan_get_all_descriptors(&c->vc, &head);
	}

	vchan_dma_desc_free_list(&c->vc, &head);

	return 0;
}

static void rkdma_synchronize(struct dma_chan *chan)
{
	vchan_synchronize(&to_rkdma_chan(chan)->vc);
}

static void rkdma_free_chan_resources(struct dma_chan *chan)
{
	vchan_free_chan_resources(&to_rkdma_chan(chan)->vc);
}

static struct dma_chan *rkdma_xlate(struct of_phandle_args *spec,
				    struct of_dma *ofdma)
{
	struct rkdma *d = ofdma->of_dma_data;
	unsigned int request = spec->args[0];

	if (request >= d->num_chans)
		return NULL;

	return dma_get_slave_channel(&d->chans[request].vc.chan);
}

static void rkdma_hw_init(struct rkdma *d)
{
	unsigned int i, num_pch;

	writel(FIELD_PREP_WM16(RKDMA_CFG_EN, 1) |
	       FIELD_PREP_WM16(RKDMA_CFG_IRQ_EN, 1), d->base + RKDMA_CFG);

	/* Let the controller gate the clocks of its idle parts */
	writel(U32_MAX, d->base + RKDMA_DYNCTL);

	for (i = 0; i < 2; i++) {
		writel(U32_MAX, d->base + RKDMA_IS(i));
		if (readl(d->base + RKDMA_VER) >= RKDMA_VER_1_2)
			writel(U32_MAX, d->base + RKDMA_IE(i));
	}

	/* The upper half of the register is the write mask of the lower one */
	num_pch = FIELD_GET(RKDMA_CAP0_PCH_NUM, readl(d->base + RKDMA_CAP0)) + 1;
	for (i = 0; i < min(num_pch, 16); i++)
		writel(BIT(i + 16) | BIT(i), d->base + RKDMA_PCH_EN);
}

static int rkdma_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct dma_device *ddev;
	struct rkdma *d;
	unsigned int i;
	int irq, ret;
	u32 cap;

	d = devm_kzalloc(dev, sizeof(*d), GFP_KERNEL);
	if (!d)
		return -ENOMEM;

	platform_set_drvdata(pdev, d);

	d->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(d->base))
		return PTR_ERR(d->base);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	d->num_clks = devm_clk_bulk_get_all_enabled(dev, &d->clks);
	if (d->num_clks < 0)
		return dev_err_probe(dev, d->num_clks, "failed to get the clocks\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	dma_set_max_seg_size(dev, RKDMA_LLI_MAX_LEN);

	d->pool = dmam_pool_create(dev_name(dev), dev, sizeof(struct rkdma_lli),
				   RKDMA_LLI_ALIGN, 0);
	if (!d->pool)
		return -ENOMEM;

	cap = readl(d->base + RKDMA_CAP0);
	d->num_chans = FIELD_GET(RKDMA_CAP0_LCH_NUM, cap) + 1;
	d->max_burst = min(FIELD_GET(RKDMA_CAP0_BUF_DEPTH, cap) + 1,
			   RKDMA_MAX_BURST);
	cap = readl(d->base + RKDMA_CAP1);
	d->bus_width = BIT(FIELD_GET(RKDMA_CAP1_AXI_SIZE, cap));

	ddev = &d->ddev;
	ddev->dev = dev;
	INIT_LIST_HEAD(&ddev->channels);

	for (i = 0; i < d->num_chans; i++) {
		struct rkdma_chan *c = &d->chans[i];

		c->base = d->base + RKDMA_LCH(i);
		c->vc.desc_free = rkdma_desc_free;
		vchan_init(&c->vc, ddev);
	}

	rkdma_hw_init(d);

	ret = devm_request_irq(dev, irq, rkdma_irq, 0, dev_name(dev), d);
	if (ret)
		return ret;

	dma_cap_set(DMA_SLAVE, ddev->cap_mask);
	dma_cap_set(DMA_CYCLIC, ddev->cap_mask);
	dma_cap_set(DMA_MEMCPY, ddev->cap_mask);
	/* Each channel belongs to a peripheral, don't hand them out for memcpy */
	dma_cap_set(DMA_PRIVATE, ddev->cap_mask);
	ddev->device_prep_dma_memcpy = rkdma_prep_memcpy;
	ddev->device_prep_slave_sg = rkdma_prep_slave_sg;
	ddev->device_prep_dma_cyclic = rkdma_prep_dma_cyclic;
	ddev->device_config = rkdma_config;
	ddev->device_issue_pending = rkdma_issue_pending;
	ddev->device_tx_status = rkdma_tx_status;
	ddev->device_terminate_all = rkdma_terminate_all;
	ddev->device_synchronize = rkdma_synchronize;
	ddev->device_free_chan_resources = rkdma_free_chan_resources;
	ddev->src_addr_widths = RKDMA_BUSWIDTHS;
	ddev->dst_addr_widths = RKDMA_BUSWIDTHS;
	ddev->directions = BIT(DMA_MEM_TO_DEV) | BIT(DMA_DEV_TO_MEM);
	ddev->max_burst = d->max_burst;
	ddev->residue_granularity = DMA_RESIDUE_GRANULARITY_BURST;

	ret = dmaenginem_async_device_register(ddev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register the DMA device\n");

	ret = of_dma_controller_register(dev->of_node, rkdma_xlate, d);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register the controller\n");

	return 0;
}

static void rkdma_remove(struct platform_device *pdev)
{
	struct rkdma *d = platform_get_drvdata(pdev);
	unsigned int i;

	of_dma_controller_free(pdev->dev.of_node);

	for (i = 0; i < d->num_chans; i++)
		tasklet_kill(&d->chans[i].vc.task);
}

static int rkdma_suspend(struct device *dev)
{
	struct rkdma *d = dev_get_drvdata(dev);
	unsigned int i;

	for (i = 0; i < d->num_chans; i++) {
		if (d->chans[i].desc) {
			dev_err(dev, "channel %u is still in use\n", i);
			return -EBUSY;
		}
	}

	clk_bulk_disable_unprepare(d->num_clks, d->clks);

	return 0;
}

static int rkdma_resume(struct device *dev)
{
	struct rkdma *d = dev_get_drvdata(dev);
	int ret;

	ret = clk_bulk_prepare_enable(d->num_clks, d->clks);
	if (ret)
		return ret;

	rkdma_hw_init(d);

	return 0;
}

static const struct dev_pm_ops rkdma_pm_ops = {
	LATE_SYSTEM_SLEEP_PM_OPS(rkdma_suspend, rkdma_resume)
};

static const struct of_device_id rkdma_of_match[] = {
	{ .compatible = "rockchip,rv1126b-dma" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, rkdma_of_match);

static struct platform_driver rkdma_driver = {
	.probe = rkdma_probe,
	.remove = rkdma_remove,
	.driver = {
		.name = "rockchip-dma",
		.of_match_table = rkdma_of_match,
		.pm = pm_sleep_ptr(&rkdma_pm_ops),
	},
};
module_platform_driver(rkdma_driver);

MODULE_DESCRIPTION("Rockchip RV1126B DMA controller driver");
MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_LICENSE("GPL");
