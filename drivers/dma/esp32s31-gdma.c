// SPDX-License-Identifier: GPL-2.0
/*
 * Espressif ESP32-S31 AHB DMA controller (GDMA)
 *
 * Copyright (C) 2026 Benetti Engineering sas
 *
 * Author: Giulio Benetti <giulio.benetti@benettiengineering.com>
 *
 * The controller has five channel pairs, each made of a transmit (OUT,
 * memory to peripheral) and a receive (IN, peripheral to memory) half with
 * their own registers and interrupt. Transfers follow a linked list of
 * descriptors that the hardware fetches from memory. The peripheral is
 * selected per half and there is no FIFO address to program: the request
 * line also carries the data.
 *
 * A dmaengine channel is one pair, used in one direction at a time. Only
 * cyclic transfers are implemented, which is what audio needs.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/dmaengine.h>
#include <linux/dmapool.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_dma.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include "virt-dma.h"

#define ESP_GDMA_NR_CHANS		5

/* Interrupt registers, one set per channel half */
#define ESP_GDMA_IN_INT(ch)		(0x000 + (ch) * 0x10)
#define ESP_GDMA_OUT_INT(ch)		(0x050 + (ch) * 0x10)
#define ESP_GDMA_INT_ST			0x4
#define ESP_GDMA_INT_ENA		0x8
#define ESP_GDMA_INT_CLR		0xc

#define ESP_GDMA_IN_SUC_EOF		BIT(1)
#define ESP_GDMA_IN_ERR_EOF		BIT(2)
#define ESP_GDMA_IN_DSCR_ERR		BIT(3)
#define ESP_GDMA_IN_DSCR_EMPTY		BIT(4)
#define ESP_GDMA_IN_RESP_ERR		BIT(7)
#define ESP_GDMA_IN_INT_ERRORS		(ESP_GDMA_IN_ERR_EOF | \
					 ESP_GDMA_IN_DSCR_ERR | \
					 ESP_GDMA_IN_DSCR_EMPTY | \
					 ESP_GDMA_IN_RESP_ERR)
#define ESP_GDMA_IN_INT_ALL		GENMASK(7, 0)

#define ESP_GDMA_OUT_EOF		BIT(1)
#define ESP_GDMA_OUT_DSCR_ERR		BIT(2)
#define ESP_GDMA_OUT_RESP_ERR		BIT(6)
#define ESP_GDMA_OUT_INT_ERRORS		(ESP_GDMA_OUT_DSCR_ERR | \
					 ESP_GDMA_OUT_RESP_ERR)
#define ESP_GDMA_OUT_INT_ALL		GENMASK(6, 0)

/*
 * Channel registers. The two halves have the same layout as far as this
 * driver goes, with different bit positions in the link register.
 */
#define ESP_GDMA_IN_CH(ch)		(0x100 + (ch) * 0x100)
#define ESP_GDMA_OUT_CH(ch)		(0x180 + (ch) * 0x100)
#define ESP_GDMA_CONF0			0x00
#define ESP_GDMA_CONF0_RST		BIT(0)
#define ESP_GDMA_IN_CONF0_MEM_TRANS_EN	BIT(4)
#define ESP_GDMA_LINK			0x10
#define ESP_GDMA_IN_LINK_STOP		BIT(1)
#define ESP_GDMA_IN_LINK_START		BIT(2)
#define ESP_GDMA_OUT_LINK_STOP		BIT(0)
#define ESP_GDMA_OUT_LINK_START		BIT(1)
#define ESP_GDMA_LINK_ADDR		0x14
#define ESP_GDMA_EOF_DES_ADDR		0x1c
#define ESP_GDMA_PERI_SEL		0x38
#define ESP_GDMA_PERI_SEL_MASK		GENMASK(5, 0)
#define ESP_GDMA_PERI_SEL_NONE		0x3f

/* Address space the controller may access */
#define ESP_GDMA_INTR_MEM_START_ADDR	0x600
#define ESP_GDMA_INTR_MEM_END_ADDR	0x604
#define ESP_GDMA_MEM_START		0x2f000000
#define ESP_GDMA_MEM_END		0x53ffffff

/* Descriptor control word */
#define ESP_GDMA_LLI_SIZE		GENMASK(11, 0)
#define ESP_GDMA_LLI_LENGTH		GENMASK(23, 12)
#define ESP_GDMA_LLI_SUC_EOF		BIT(30)
#define ESP_GDMA_LLI_OWNER_DMA		BIT(31)

/* The size field is 12 bits wide and the receive side wants whole words. */
#define ESP_GDMA_MAX_SEG_SIZE		4092

/**
 * struct esp_gdma_lli - hardware descriptor
 * @ctrl: buffer size, number of valid bytes, end of frame and owner flags
 * @buf: address of the buffer
 * @next: address of the next descriptor
 */
struct esp_gdma_lli {
	__le32 ctrl;
	__le32 buf;
	__le32 next;
};

struct esp_gdma_seg {
	struct esp_gdma_lli *lli;
	dma_addr_t phys;
};

struct esp_gdma_desc {
	struct virt_dma_desc vd;
	enum dma_transfer_direction dir;
	size_t buf_len;
	size_t period_len;
	unsigned int nr_segs;
	struct esp_gdma_seg segs[] __counted_by(nr_segs);
};

struct esp_gdma_chan {
	struct virt_dma_chan vc;
	unsigned int id;
	u32 periph;
	struct esp_gdma_desc *desc;
	/* Bytes of the cyclic buffer completed so far, modulo its length */
	size_t pos;
};

struct esp_gdma {
	struct dma_device ddev;
	void __iomem *base;
	struct dma_pool *pool;
	struct reset_control *rst;
	struct esp_gdma_chan chans[ESP_GDMA_NR_CHANS];
};

static struct esp_gdma_chan *to_esp_gdma_chan(struct dma_chan *chan)
{
	return container_of(chan, struct esp_gdma_chan, vc.chan);
}

static struct esp_gdma *to_esp_gdma(struct esp_gdma_chan *c)
{
	return container_of(c->vc.chan.device, struct esp_gdma, ddev);
}

static struct esp_gdma_desc *to_esp_gdma_desc(struct virt_dma_desc *vd)
{
	return container_of(vd, struct esp_gdma_desc, vd);
}

static struct device *esp_gdma_chan_dev(struct esp_gdma_chan *c)
{
	return c->vc.chan.device->dev;
}

static void esp_gdma_set_bits(void __iomem *reg, u32 bits)
{
	writel(readl(reg) | bits, reg);
}

static void esp_gdma_clear_bits(void __iomem *reg, u32 bits)
{
	writel(readl(reg) & ~bits, reg);
}

/* Stop one half of a pair and silence its interrupt. */
static void esp_gdma_stop_half(struct esp_gdma *gdma, unsigned int id, bool in)
{
	void __iomem *ch = gdma->base +
			   (in ? ESP_GDMA_IN_CH(id) : ESP_GDMA_OUT_CH(id));
	void __iomem *irq = gdma->base +
			    (in ? ESP_GDMA_IN_INT(id) : ESP_GDMA_OUT_INT(id));

	writel(0, irq + ESP_GDMA_INT_ENA);
	esp_gdma_set_bits(ch + ESP_GDMA_LINK,
			  in ? ESP_GDMA_IN_LINK_STOP : ESP_GDMA_OUT_LINK_STOP);
	/* Reset the state machine: nothing may touch the buffer after this. */
	esp_gdma_set_bits(ch + ESP_GDMA_CONF0, ESP_GDMA_CONF0_RST);
	esp_gdma_clear_bits(ch + ESP_GDMA_CONF0, ESP_GDMA_CONF0_RST);
	writel(in ? ESP_GDMA_IN_INT_ALL : ESP_GDMA_OUT_INT_ALL,
	       irq + ESP_GDMA_INT_CLR);
}

static void esp_gdma_stop(struct esp_gdma_chan *c)
{
	struct esp_gdma *gdma = to_esp_gdma(c);

	if (!c->desc)
		return;

	esp_gdma_stop_half(gdma, c->id, c->desc->dir == DMA_DEV_TO_MEM);
}

/*
 * Same order as the vendor HAL: reset the half, point it at the first
 * descriptor, then start it. The peripheral selection survives the reset
 * there; it is written here on every start, which costs nothing.
 */
static void esp_gdma_start(struct esp_gdma_chan *c)
{
	struct esp_gdma *gdma = to_esp_gdma(c);
	struct virt_dma_desc *vd = vchan_next_desc(&c->vc);
	struct esp_gdma_desc *desc;
	void __iomem *ch, *irq;
	bool in;

	if (!vd)
		return;

	list_del(&vd->node);
	desc = to_esp_gdma_desc(vd);
	c->desc = desc;
	c->pos = 0;

	in = desc->dir == DMA_DEV_TO_MEM;
	ch = gdma->base + (in ? ESP_GDMA_IN_CH(c->id) : ESP_GDMA_OUT_CH(c->id));
	irq = gdma->base +
	      (in ? ESP_GDMA_IN_INT(c->id) : ESP_GDMA_OUT_INT(c->id));

	esp_gdma_set_bits(ch + ESP_GDMA_CONF0, ESP_GDMA_CONF0_RST);
	esp_gdma_clear_bits(ch + ESP_GDMA_CONF0, ESP_GDMA_CONF0_RST);

	if (in)
		esp_gdma_clear_bits(ch + ESP_GDMA_CONF0,
				    ESP_GDMA_IN_CONF0_MEM_TRANS_EN);
	writel(FIELD_PREP(ESP_GDMA_PERI_SEL_MASK, c->periph),
	       ch + ESP_GDMA_PERI_SEL);

	writel(in ? ESP_GDMA_IN_INT_ALL : ESP_GDMA_OUT_INT_ALL,
	       irq + ESP_GDMA_INT_CLR);
	writel(in ? ESP_GDMA_IN_SUC_EOF | ESP_GDMA_IN_INT_ERRORS :
		    ESP_GDMA_OUT_EOF | ESP_GDMA_OUT_INT_ERRORS,
	       irq + ESP_GDMA_INT_ENA);

	writel(lower_32_bits(desc->segs[0].phys), ch + ESP_GDMA_LINK_ADDR);
	esp_gdma_set_bits(ch + ESP_GDMA_LINK,
			  in ? ESP_GDMA_IN_LINK_START : ESP_GDMA_OUT_LINK_START);
}

/*
 * One period has ended. The hardware reports the descriptor it ended on,
 * which gives the position even when an interrupt was served late.
 */
static void esp_gdma_period_done(struct esp_gdma_chan *c, u32 eof_addr)
{
	struct esp_gdma_desc *desc = c->desc;
	unsigned int i;

	for (i = 0; i < desc->nr_segs; i++) {
		if (lower_32_bits(desc->segs[i].phys) == eof_addr)
			break;
	}

	if (i < desc->nr_segs)
		c->pos = ((i + 1) % desc->nr_segs) * desc->period_len;
	else
		c->pos = (c->pos + desc->period_len) % desc->buf_len;

	vchan_cyclic_callback(&desc->vd);
}

static irqreturn_t esp_gdma_irq(struct esp_gdma_chan *c, bool in)
{
	struct esp_gdma *gdma = to_esp_gdma(c);
	void __iomem *ch = gdma->base +
			   (in ? ESP_GDMA_IN_CH(c->id) : ESP_GDMA_OUT_CH(c->id));
	void __iomem *irq = gdma->base +
			    (in ? ESP_GDMA_IN_INT(c->id) : ESP_GDMA_OUT_INT(c->id));
	u32 eof = in ? ESP_GDMA_IN_SUC_EOF : ESP_GDMA_OUT_EOF;
	u32 errors = in ? ESP_GDMA_IN_INT_ERRORS : ESP_GDMA_OUT_INT_ERRORS;
	u32 status;

	status = readl(irq + ESP_GDMA_INT_ST);
	if (!status)
		return IRQ_NONE;

	writel(status, irq + ESP_GDMA_INT_CLR);

	if (status & errors)
		dev_err_ratelimited(esp_gdma_chan_dev(c),
				    "channel %u %s error, status %#x\n",
				    c->id, in ? "in" : "out", status);

	/* Only the half the running transfer uses. */
	spin_lock(&c->vc.lock);
	if ((status & eof) && c->desc &&
	    c->desc->dir == (in ? DMA_DEV_TO_MEM : DMA_MEM_TO_DEV))
		esp_gdma_period_done(c, readl(ch + ESP_GDMA_EOF_DES_ADDR));
	spin_unlock(&c->vc.lock);

	return IRQ_HANDLED;
}

static irqreturn_t esp_gdma_in_irq(int irq, void *data)
{
	return esp_gdma_irq(data, true);
}

static irqreturn_t esp_gdma_out_irq(int irq, void *data)
{
	return esp_gdma_irq(data, false);
}

static void esp_gdma_desc_free(struct virt_dma_desc *vd)
{
	struct esp_gdma_chan *c = to_esp_gdma_chan(vd->tx.chan);
	struct esp_gdma_desc *desc = to_esp_gdma_desc(vd);
	struct esp_gdma *gdma = to_esp_gdma(c);
	unsigned int i;

	for (i = 0; i < desc->nr_segs; i++) {
		if (desc->segs[i].lli)
			dma_pool_free(gdma->pool, desc->segs[i].lli,
				      desc->segs[i].phys);
	}

	kfree(desc);
}

static struct dma_async_tx_descriptor *
esp_gdma_prep_dma_cyclic(struct dma_chan *chan, dma_addr_t buf_addr,
			 size_t buf_len, size_t period_len,
			 enum dma_transfer_direction dir, unsigned long flags)
{
	struct esp_gdma_chan *c = to_esp_gdma_chan(chan);
	struct esp_gdma *gdma = to_esp_gdma(c);
	struct esp_gdma_desc *desc;
	unsigned int nr_segs, i;
	u32 ctrl;

	if (dir != DMA_MEM_TO_DEV && dir != DMA_DEV_TO_MEM)
		return NULL;

	/*
	 * One descriptor per period. A receiving peripheral closes the
	 * descriptor in use when it signals the end of a frame, so it has to
	 * be told the same period length; splitting a period over several
	 * descriptors is left out until someone can test it.
	 */
	if (!period_len || period_len > ESP_GDMA_MAX_SEG_SIZE ||
	    buf_len < period_len || buf_len % period_len ||
	    (dir == DMA_DEV_TO_MEM && period_len % 4))
		return NULL;

	nr_segs = buf_len / period_len;

	desc = kzalloc(struct_size(desc, segs, nr_segs), GFP_NOWAIT);
	if (!desc)
		return NULL;

	desc->nr_segs = nr_segs;
	desc->dir = dir;
	desc->buf_len = buf_len;
	desc->period_len = period_len;

	for (i = 0; i < nr_segs; i++) {
		desc->segs[i].lli = dma_pool_alloc(gdma->pool, GFP_NOWAIT,
						   &desc->segs[i].phys);
		if (!desc->segs[i].lli)
			goto err_free;
	}

	ctrl = FIELD_PREP(ESP_GDMA_LLI_SIZE, period_len) |
	       FIELD_PREP(ESP_GDMA_LLI_LENGTH, period_len) |
	       ESP_GDMA_LLI_SUC_EOF | ESP_GDMA_LLI_OWNER_DMA;

	for (i = 0; i < nr_segs; i++) {
		struct esp_gdma_lli *lli = desc->segs[i].lli;
		dma_addr_t next = desc->segs[(i + 1) % nr_segs].phys;

		lli->ctrl = cpu_to_le32(ctrl);
		lli->buf = cpu_to_le32(lower_32_bits(buf_addr +
						     i * period_len));
		lli->next = cpu_to_le32(lower_32_bits(next));
	}

	return vchan_tx_prep(&c->vc, &desc->vd, flags);

err_free:
	/* Not yet a virtual descriptor: free it by hand. */
	for (i = 0; i < nr_segs; i++) {
		if (desc->segs[i].lli)
			dma_pool_free(gdma->pool, desc->segs[i].lli,
				      desc->segs[i].phys);
	}
	kfree(desc);

	return NULL;
}

/* Nothing to configure: the peripheral has no address and no burst size. */
static int esp_gdma_config(struct dma_chan *chan,
			   struct dma_slave_config *config)
{
	return 0;
}

static void esp_gdma_issue_pending(struct dma_chan *chan)
{
	struct esp_gdma_chan *c = to_esp_gdma_chan(chan);
	unsigned long flags;

	spin_lock_irqsave(&c->vc.lock, flags);
	if (vchan_issue_pending(&c->vc) && !c->desc)
		esp_gdma_start(c);
	spin_unlock_irqrestore(&c->vc.lock, flags);
}

static enum dma_status esp_gdma_tx_status(struct dma_chan *chan,
					  dma_cookie_t cookie,
					  struct dma_tx_state *state)
{
	struct esp_gdma_chan *c = to_esp_gdma_chan(chan);
	struct virt_dma_desc *vd;
	enum dma_status ret;
	unsigned long flags;
	size_t residue = 0;

	ret = dma_cookie_status(chan, cookie, state);
	if (ret == DMA_COMPLETE || !state)
		return ret;

	spin_lock_irqsave(&c->vc.lock, flags);
	if (c->desc && c->desc->vd.tx.cookie == cookie) {
		residue = c->desc->buf_len - c->pos;
	} else {
		vd = vchan_find_desc(&c->vc, cookie);
		if (vd)
			residue = to_esp_gdma_desc(vd)->buf_len;
	}
	spin_unlock_irqrestore(&c->vc.lock, flags);

	dma_set_residue(state, residue);

	return ret;
}

static int esp_gdma_terminate_all(struct dma_chan *chan)
{
	struct esp_gdma_chan *c = to_esp_gdma_chan(chan);
	unsigned long flags;
	LIST_HEAD(head);

	spin_lock_irqsave(&c->vc.lock, flags);
	if (c->desc) {
		esp_gdma_stop(c);
		vchan_terminate_vdesc(&c->desc->vd);
		c->desc = NULL;
	}
	vchan_get_all_descriptors(&c->vc, &head);
	spin_unlock_irqrestore(&c->vc.lock, flags);

	vchan_dma_desc_free_list(&c->vc, &head);

	return 0;
}

static void esp_gdma_synchronize(struct dma_chan *chan)
{
	struct esp_gdma_chan *c = to_esp_gdma_chan(chan);

	vchan_synchronize(&c->vc);
}

static void esp_gdma_free_chan_resources(struct dma_chan *chan)
{
	struct esp_gdma_chan *c = to_esp_gdma_chan(chan);
	struct esp_gdma *gdma = to_esp_gdma(c);

	esp_gdma_terminate_all(chan);
	vchan_free_chan_resources(&c->vc);

	writel(ESP_GDMA_PERI_SEL_NONE,
	       gdma->base + ESP_GDMA_IN_CH(c->id) + ESP_GDMA_PERI_SEL);
	writel(ESP_GDMA_PERI_SEL_NONE,
	       gdma->base + ESP_GDMA_OUT_CH(c->id) + ESP_GDMA_PERI_SEL);
}

static struct dma_chan *esp_gdma_xlate(struct of_phandle_args *spec,
				       struct of_dma *ofdma)
{
	struct esp_gdma *gdma = ofdma->of_dma_data;
	struct dma_chan *chan;

	if (spec->args_count != 1 || spec->args[0] >= ESP_GDMA_PERI_SEL_NONE)
		return NULL;

	chan = dma_get_any_slave_channel(&gdma->ddev);
	if (!chan)
		return NULL;

	to_esp_gdma_chan(chan)->periph = spec->args[0];

	return chan;
}

static void esp_gdma_assert_reset(void *data)
{
	reset_control_assert(data);
}

static void esp_gdma_of_dma_free(void *data)
{
	of_dma_controller_free(data);
}

static int esp_gdma_probe(struct platform_device *pdev)
{
	static const char * const irq_fmt[] = { "in%u", "out%u" };
	struct device *dev = &pdev->dev;
	struct dma_device *ddev;
	struct esp_gdma *gdma;
	struct clk *clk;
	unsigned int i, j;
	int ret;

	gdma = devm_kzalloc(dev, sizeof(*gdma), GFP_KERNEL);
	if (!gdma)
		return -ENOMEM;

	gdma->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(gdma->base))
		return PTR_ERR(gdma->base);

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get clock\n");

	gdma->rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(gdma->rst))
		return dev_err_probe(dev, PTR_ERR(gdma->rst),
				     "failed to get reset\n");

	/* Start from the reset state, whatever the boot stages left. */
	ret = reset_control_assert(gdma->rst);
	if (ret)
		return dev_err_probe(dev, ret, "failed to assert reset\n");

	ret = reset_control_deassert(gdma->rst);
	if (ret)
		return dev_err_probe(dev, ret, "failed to deassert reset\n");

	ret = devm_add_action_or_reset(dev, esp_gdma_assert_reset, gdma->rst);
	if (ret)
		return ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	dma_set_max_seg_size(dev, ESP_GDMA_MAX_SEG_SIZE);

	gdma->pool = dmam_pool_create(dev_name(dev), dev,
				      sizeof(struct esp_gdma_lli),
				      __alignof__(struct esp_gdma_lli), 0);
	if (!gdma->pool)
		return -ENOMEM;

	/* The window the vendor HAL opens: HP SRAM up to the external RAM. */
	writel(ESP_GDMA_MEM_START, gdma->base + ESP_GDMA_INTR_MEM_START_ADDR);
	writel(ESP_GDMA_MEM_END, gdma->base + ESP_GDMA_INTR_MEM_END_ADDR);

	ddev = &gdma->ddev;
	ddev->dev = dev;
	INIT_LIST_HEAD(&ddev->channels);

	for (i = 0; i < ESP_GDMA_NR_CHANS; i++) {
		struct esp_gdma_chan *c = &gdma->chans[i];

		c->id = i;
		c->periph = ESP_GDMA_PERI_SEL_NONE;
		c->vc.desc_free = esp_gdma_desc_free;
		vchan_init(&c->vc, ddev);

		writel(0, gdma->base + ESP_GDMA_IN_INT(i) + ESP_GDMA_INT_ENA);
		writel(0, gdma->base + ESP_GDMA_OUT_INT(i) + ESP_GDMA_INT_ENA);

		for (j = 0; j < ARRAY_SIZE(irq_fmt); j++) {
			char name[8];
			int irq;

			snprintf(name, sizeof(name), irq_fmt[j], i);
			irq = platform_get_irq_byname(pdev, name);
			if (irq < 0)
				return irq;

			ret = devm_request_irq(dev, irq,
					       j ? esp_gdma_out_irq :
						   esp_gdma_in_irq,
					       0, dev_name(dev), c);
			if (ret)
				return dev_err_probe(dev, ret,
						     "failed to request %s\n",
						     name);
		}
	}

	dma_cap_set(DMA_SLAVE, ddev->cap_mask);
	dma_cap_set(DMA_CYCLIC, ddev->cap_mask);

	ddev->device_free_chan_resources = esp_gdma_free_chan_resources;
	ddev->device_prep_dma_cyclic = esp_gdma_prep_dma_cyclic;
	ddev->device_config = esp_gdma_config;
	ddev->device_issue_pending = esp_gdma_issue_pending;
	ddev->device_tx_status = esp_gdma_tx_status;
	ddev->device_terminate_all = esp_gdma_terminate_all;
	ddev->device_synchronize = esp_gdma_synchronize;
	ddev->src_addr_widths = BIT(DMA_SLAVE_BUSWIDTH_1_BYTE) |
				BIT(DMA_SLAVE_BUSWIDTH_2_BYTES) |
				BIT(DMA_SLAVE_BUSWIDTH_4_BYTES);
	ddev->dst_addr_widths = ddev->src_addr_widths;
	ddev->directions = BIT(DMA_DEV_TO_MEM) | BIT(DMA_MEM_TO_DEV);
	/* The position is only known at the end of each period. */
	ddev->residue_granularity = DMA_RESIDUE_GRANULARITY_SEGMENT;

	ret = dmaenginem_async_device_register(ddev);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register DMA device\n");

	ret = of_dma_controller_register(dev->of_node, esp_gdma_xlate, gdma);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register DMA controller\n");

	return devm_add_action_or_reset(dev, esp_gdma_of_dma_free,
					dev->of_node);
}

static const struct of_device_id esp_gdma_of_match[] = {
	{ .compatible = "esp,esp32s31-ahb-dma" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, esp_gdma_of_match);

static struct platform_driver esp_gdma_driver = {
	.probe = esp_gdma_probe,
	.driver = {
		.name = "esp32s31-gdma",
		.of_match_table = esp_gdma_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(esp_gdma_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Espressif ESP32-S31 AHB DMA controller driver");
MODULE_LICENSE("GPL");
