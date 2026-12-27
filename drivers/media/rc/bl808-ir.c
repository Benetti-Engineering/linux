// SPDX-License-Identifier: GPL-2.0
/*
 * Bouffalo Lab BL808 IR receiver
 *
 * The controller can decode NEC and RC5, but it can measure the pulses too. Use
 * the latter, so that rc-core can decode any protocol.
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/units.h>

#include <media/rc-core.h>

#define IRRX_CONFIG		0x40
#define  IRRX_CONFIG_MODE	GENMASK(3, 2)
#define   IRRX_MODE_PULSE_WIDTH	2
#define  IRRX_CONFIG_INVERT	BIT(1)
#define  IRRX_CONFIG_EN		BIT(0)
#define IRRX_INT_STS		0x44
#define  IRRX_INT_EN		GENMASK(26, 24)
#define  IRRX_INT_END_CLR	BIT(16)
#define  IRRX_INT_MASK		GENMASK(10, 8)
#define  IRRX_INT_FIFO_ERROR	BIT(2)
#define  IRRX_INT_END		BIT(0)
#define IRRX_PW_CONFIG		0x48
#define  IRRX_PW_END_TH		GENMASK(31, 16)
#define IR_FIFO_CONFIG_0	0x80
#define  IR_RX_FIFO_CLR		BIT(3)
#define IR_FIFO_CONFIG_1	0x84
#define  IR_RX_FIFO_TH		GENMASK(29, 24)
#define  IR_RX_FIFO_CNT		GENMASK(14, 8)
#define IR_FIFO_RDATA		0x8c
#define  IR_FIFO_RDATA_WIDTH	GENMASK(15, 0)

/* The FIFO holds 64 pulses or spaces */
#define BL808_IR_FIFO_LEVEL	32

/* A tick is 1 us, so the longest pulse that can be measured is 65.5 ms */
#define BL808_IR_REF_RATE	HZ_PER_MHZ
#define BL808_IR_MIN_TIMEOUT	1000
#define BL808_IR_MAX_TIMEOUT	65000
#define BL808_IR_TIMEOUT	20000

struct bl808_ir {
	void __iomem *base;
	struct clk *ref_clk;
	struct rc_dev *rc;
	/* If the next word in the FIFO is a pulse, otherwise it's a space */
	bool pulse;
};

static void bl808_ir_stop(struct bl808_ir *ir)
{
	writel(0, ir->base + IRRX_CONFIG);
	writel(IR_RX_FIFO_CLR, ir->base + IR_FIFO_CONFIG_0);
}

/* It starts to measure at the first pulse */
static void bl808_ir_start(struct bl808_ir *ir)
{
	ir->pulse = true;
	writel(IRRX_INT_EN | IRRX_INT_END_CLR, ir->base + IRRX_INT_STS);
	/* The output of the IR demodulators is active low */
	writel(FIELD_PREP(IRRX_CONFIG_MODE, IRRX_MODE_PULSE_WIDTH) |
	       IRRX_CONFIG_INVERT | IRRX_CONFIG_EN, ir->base + IRRX_CONFIG);
}

static irqreturn_t bl808_ir_irq(int irq, void *data)
{
	struct bl808_ir *ir = data;
	u32 status = readl(ir->base + IRRX_INT_STS);
	unsigned int count;

	if (status & IRRX_INT_FIFO_ERROR) {
		ir_raw_event_overflow(ir->rc);
		bl808_ir_stop(ir);
		bl808_ir_start(ir);
		return IRQ_HANDLED;
	}

	count = FIELD_GET(IR_RX_FIFO_CNT, readl(ir->base + IR_FIFO_CONFIG_1));
	while (count--) {
		struct ir_raw_event ev = {
			.pulse = ir->pulse,
			.duration = FIELD_GET(IR_FIFO_RDATA_WIDTH,
					      readl(ir->base + IR_FIFO_RDATA)),
		};

		/* This is the space of the timeout, that is reported below */
		if ((status & IRRX_INT_END) && !count && !ev.pulse)
			break;

		ir_raw_event_store(ir->rc, &ev);
		ir->pulse = !ir->pulse;
	}

	/* There was no edge for the whole timeout */
	if (status & IRRX_INT_END) {
		struct ir_raw_event ev = {
			.timeout = true,
			.duration = ir->rc->timeout,
		};

		ir_raw_event_store(ir->rc, &ev);
		bl808_ir_stop(ir);
		bl808_ir_start(ir);
	}

	ir_raw_event_handle(ir->rc);

	return IRQ_HANDLED;
}

static int bl808_ir_set_timeout(struct rc_dev *rc, unsigned int timeout)
{
	struct bl808_ir *ir = rc->priv;

	writel(FIELD_PREP(IRRX_PW_END_TH, timeout - 1), ir->base + IRRX_PW_CONFIG);
	rc->timeout = timeout;

	return 0;
}

static int bl808_ir_open(struct rc_dev *rc)
{
	struct bl808_ir *ir = rc->priv;
	int ret;

	ret = clk_prepare_enable(ir->ref_clk);
	if (ret)
		return ret;

	bl808_ir_start(ir);

	return 0;
}

static void bl808_ir_close(struct rc_dev *rc)
{
	struct bl808_ir *ir = rc->priv;

	writel(IRRX_INT_MASK | IRRX_INT_END_CLR, ir->base + IRRX_INT_STS);
	bl808_ir_stop(ir);
	clk_disable_unprepare(ir->ref_clk);
}

static int bl808_ir_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct bl808_ir *ir;
	struct rc_dev *rc;
	struct clk *clk;
	int irq, ret;

	ir = devm_kzalloc(dev, sizeof(*ir), GFP_KERNEL);
	if (!ir)
		return -ENOMEM;

	ir->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(ir->base))
		return PTR_ERR(ir->base);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	clk = devm_clk_get_enabled(dev, "bus");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get bus clock\n");

	ir->ref_clk = devm_clk_get(dev, "ref");
	if (IS_ERR(ir->ref_clk))
		return dev_err_probe(dev, PTR_ERR(ir->ref_clk),
				     "failed to get reference clock\n");

	ret = clk_set_rate(ir->ref_clk, BL808_IR_REF_RATE);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set reference clock\n");

	rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "failed to get reset\n");

	ret = reset_control_reset(rst);
	if (ret)
		return dev_err_probe(dev, ret, "failed to reset\n");

	rc = devm_rc_allocate_device(dev, RC_DRIVER_IR_RAW);
	if (!rc)
		return -ENOMEM;

	ir->rc = rc;
	rc->priv = ir;
	rc->device_name = "Bouffalo Lab BL808 IR receiver";
	rc->input_phys = "bl808-ir/input0";
	rc->input_id.bustype = BUS_HOST;
	rc->driver_name = KBUILD_MODNAME;
	rc->map_name = of_get_property(dev->of_node, "linux,rc-map-name", NULL) ?:
		       RC_MAP_EMPTY;
	rc->allowed_protocols = RC_PROTO_BIT_ALL_IR_DECODER;
	rc->rx_resolution = 1;
	rc->min_timeout = BL808_IR_MIN_TIMEOUT;
	rc->max_timeout = BL808_IR_MAX_TIMEOUT;
	rc->s_timeout = bl808_ir_set_timeout;
	rc->open = bl808_ir_open;
	rc->close = bl808_ir_close;

	writel(IRRX_INT_MASK, ir->base + IRRX_INT_STS);
	writel(FIELD_PREP(IR_RX_FIFO_TH, BL808_IR_FIFO_LEVEL - 1),
	       ir->base + IR_FIFO_CONFIG_1);
	bl808_ir_set_timeout(rc, BL808_IR_TIMEOUT);

	ret = devm_request_irq(dev, irq, bl808_ir_irq, 0, dev_name(dev), ir);
	if (ret)
		return ret;

	return devm_rc_register_device(dev, rc);
}

static const struct of_device_id bl808_ir_of_match[] = {
	{ .compatible = "bflb,bl808-ir" },
	{ }
};
MODULE_DEVICE_TABLE(of, bl808_ir_of_match);

static struct platform_driver bl808_ir_driver = {
	.probe = bl808_ir_probe,
	.driver = {
		.name = "bl808-ir",
		.of_match_table = bl808_ir_of_match,
	},
};
module_platform_driver(bl808_ir_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Bouffalo Lab BL808 IR receiver driver");
MODULE_LICENSE("GPL");
