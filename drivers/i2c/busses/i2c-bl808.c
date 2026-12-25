// SPDX-License-Identifier: GPL-2.0
/*
 * Bouffalo Lab BL808 I2C controller driver
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/unaligned.h>

#define I2C_CONFIG			0x00
#define  I2C_CONFIG_PKT_LEN		GENMASK(27, 20)
#define  I2C_CONFIG_ADDR		GENMASK(17, 8)
#define  I2C_CONFIG_10BIT		BIT(7)
#define  I2C_CONFIG_SUB_ADDR_LEN	GENMASK(6, 5)
#define  I2C_CONFIG_SUB_ADDR_EN		BIT(4)
#define  I2C_CONFIG_SCL_SYNC_EN		BIT(3)
#define  I2C_CONFIG_READ		BIT(1)
#define  I2C_CONFIG_EN			BIT(0)
#define I2C_INT				0x04
#define  I2C_INT_EN			GENMASK(29, 24)
#define  I2C_INT_CLR			GENMASK(21, 16)
#define  I2C_INT_MASK			GENMASK(13, 8)
#define  I2C_INT_STATUS			GENMASK(5, 0)
#define   I2C_INT_ARB			BIT(4)
#define   I2C_INT_NAK			BIT(3)
#define   I2C_INT_RX_FIFO		BIT(2)
#define   I2C_INT_TX_FIFO		BIT(1)
#define   I2C_INT_END			BIT(0)
#define I2C_SUB_ADDR			0x08
#define I2C_BUS_BUSY			0x0c
#define  I2C_BUS_BUSY_STATUS		BIT(0)
#define I2C_PRD_START			0x10
#define I2C_PRD_STOP			0x14
#define I2C_PRD_DATA			0x18
#define  I2C_PRD_PH3			GENMASK(31, 24)
#define  I2C_PRD_PH2			GENMASK(23, 16)
#define  I2C_PRD_PH1			GENMASK(15, 8)
#define  I2C_PRD_PH0			GENMASK(7, 0)
#define I2C_FIFO_CONFIG_0		0x80
#define  I2C_FIFO_RX_CLR		BIT(3)
#define  I2C_FIFO_TX_CLR		BIT(2)
#define I2C_FIFO_CONFIG_1		0x84
#define  I2C_FIFO_RX_CNT		GENMASK(9, 8)
#define  I2C_FIFO_TX_FREE		GENMASK(1, 0)
#define I2C_FIFO_WDATA			0x88
#define I2C_FIFO_RDATA			0x8c

#define BL808_I2C_MAX_LEN		256
#define BL808_I2C_MAX_SUB_ADDR		4
/* Clock cycles that SCL synchronization adds to the high time */
#define BL808_I2C_SCL_SYNC_CYCLES	3

struct bl808_i2c {
	void __iomem *base;
	struct i2c_adapter adap;
	struct completion done;
	u8 *buf;
	unsigned int len;
	bool read;
	int err;
};

static void bl808_i2c_set_int_mask(struct bl808_i2c *i2c, u32 enabled)
{
	writel(I2C_INT_EN |
	       FIELD_PREP(I2C_INT_MASK, ~enabled & FIELD_MAX(I2C_INT_MASK)),
	       i2c->base + I2C_INT);
}

/* The FIFOs are made of words. The first byte on the bus is the lowest one. */
static void bl808_i2c_fill_fifo(struct bl808_i2c *i2c)
{
	while (i2c->len && FIELD_GET(I2C_FIFO_TX_FREE,
				     readl(i2c->base + I2C_FIFO_CONFIG_1))) {
		unsigned int n = min(i2c->len, 4);
		u8 word[4] = { };

		memcpy(word, i2c->buf, n);
		writel(get_unaligned_le32(word), i2c->base + I2C_FIFO_WDATA);
		i2c->buf += n;
		i2c->len -= n;
	}
}

static void bl808_i2c_drain_fifo(struct bl808_i2c *i2c)
{
	while (i2c->len && FIELD_GET(I2C_FIFO_RX_CNT,
				     readl(i2c->base + I2C_FIFO_CONFIG_1))) {
		unsigned int n = min(i2c->len, 4);
		u8 word[4];

		put_unaligned_le32(readl(i2c->base + I2C_FIFO_RDATA), word);
		memcpy(i2c->buf, word, n);
		i2c->buf += n;
		i2c->len -= n;
	}
}

static u32 bl808_i2c_wanted_ints(struct bl808_i2c *i2c)
{
	u32 ints = I2C_INT_END | I2C_INT_NAK | I2C_INT_ARB;

	if (i2c->len)
		ints |= i2c->read ? I2C_INT_RX_FIFO : I2C_INT_TX_FIFO;

	return ints;
}

static irqreturn_t bl808_i2c_irq(int irq, void *data)
{
	struct bl808_i2c *i2c = data;
	u32 val = readl(i2c->base + I2C_INT);
	u32 status = FIELD_GET(I2C_INT_STATUS, val) &
		     ~FIELD_GET(I2C_INT_MASK, val);

	if (!status)
		return IRQ_NONE;

	if (status & (I2C_INT_NAK | I2C_INT_ARB)) {
		i2c->err = status & I2C_INT_ARB ? -EAGAIN : -ENXIO;
	} else {
		if (i2c->read)
			bl808_i2c_drain_fifo(i2c);
		else
			bl808_i2c_fill_fifo(i2c);

		if (!(status & I2C_INT_END)) {
			bl808_i2c_set_int_mask(i2c, bl808_i2c_wanted_ints(i2c));
			return IRQ_HANDLED;
		}

		if (i2c->len)
			i2c->err = -EIO;
	}

	bl808_i2c_set_int_mask(i2c, 0);
	complete(&i2c->done);

	return IRQ_HANDLED;
}

/* Stop the controller and forget about the last transfer */
static void bl808_i2c_disable(struct bl808_i2c *i2c)
{
	writel(readl(i2c->base + I2C_CONFIG) & ~I2C_CONFIG_EN,
	       i2c->base + I2C_CONFIG);
	writel(I2C_FIFO_RX_CLR | I2C_FIFO_TX_CLR, i2c->base + I2C_FIFO_CONFIG_0);
	writel(I2C_INT_EN | I2C_INT_CLR | I2C_INT_MASK, i2c->base + I2C_INT);
}

/* Transfer msg, after having written sub if it's not NULL */
static int bl808_i2c_xfer_one(struct bl808_i2c *i2c, const struct i2c_msg *sub,
			      struct i2c_msg *msg)
{
	u32 config, busy;
	int ret;

	ret = readl_poll_timeout(i2c->base + I2C_BUS_BUSY, busy,
				 !(busy & I2C_BUS_BUSY_STATUS), 10,
				 jiffies_to_usecs(i2c->adap.timeout));
	if (ret)
		return ret;

	bl808_i2c_disable(i2c);

	i2c->buf = msg->buf;
	i2c->len = msg->len;
	i2c->read = msg->flags & I2C_M_RD;
	i2c->err = 0;
	reinit_completion(&i2c->done);

	config = I2C_CONFIG_SCL_SYNC_EN |
		 FIELD_PREP(I2C_CONFIG_PKT_LEN, msg->len - 1) |
		 FIELD_PREP(I2C_CONFIG_ADDR, msg->addr);
	if (msg->flags & I2C_M_TEN)
		config |= I2C_CONFIG_10BIT;
	if (i2c->read)
		config |= I2C_CONFIG_READ;
	if (sub) {
		u8 word[BL808_I2C_MAX_SUB_ADDR] = { };

		memcpy(word, sub->buf, sub->len);
		writel(get_unaligned_le32(word), i2c->base + I2C_SUB_ADDR);
		config |= I2C_CONFIG_SUB_ADDR_EN |
			  FIELD_PREP(I2C_CONFIG_SUB_ADDR_LEN, sub->len - 1);
	}
	writel(config, i2c->base + I2C_CONFIG);

	if (!i2c->read)
		bl808_i2c_fill_fifo(i2c);

	/* Only now, as before that nothing would empty a full TX FIFO */
	writel(config | I2C_CONFIG_EN, i2c->base + I2C_CONFIG);
	bl808_i2c_set_int_mask(i2c, bl808_i2c_wanted_ints(i2c));

	if (!wait_for_completion_timeout(&i2c->done, i2c->adap.timeout)) {
		bl808_i2c_set_int_mask(i2c, 0);
		i2c->err = -ETIMEDOUT;
	}

	bl808_i2c_disable(i2c);

	return i2c->err;
}

static int bl808_i2c_xfer(struct i2c_adapter *adap, struct i2c_msg *msgs,
			  int num)
{
	struct bl808_i2c *i2c = i2c_get_adapdata(adap);
	int ret;

	/* The quirks only allow for a short write followed by a read */
	if (num == 2)
		ret = bl808_i2c_xfer_one(i2c, &msgs[0], &msgs[1]);
	else
		ret = bl808_i2c_xfer_one(i2c, NULL, &msgs[0]);

	return ret ? ret : num;
}

static u32 bl808_i2c_functionality(struct i2c_adapter *adap)
{
	return I2C_FUNC_I2C | I2C_FUNC_10BIT_ADDR |
	       (I2C_FUNC_SMBUS_EMUL & ~I2C_FUNC_SMBUS_QUICK);
}

static const struct i2c_algorithm bl808_i2c_algo = {
	.xfer = bl808_i2c_xfer,
	.functionality = bl808_i2c_functionality,
};

/*
 * There can't be a repeated start, but for the one after the so called
 * sub-address, that is up to 4 bytes long.
 */
static const struct i2c_adapter_quirks bl808_i2c_quirks = {
	.flags = I2C_AQ_COMB_WRITE_THEN_READ | I2C_AQ_NO_ZERO_LEN,
	.max_num_msgs = 2,
	.max_write_len = BL808_I2C_MAX_LEN,
	.max_read_len = BL808_I2C_MAX_LEN,
	.max_comb_1st_msg_len = BL808_I2C_MAX_SUB_ADDR,
	.max_comb_2nd_msg_len = BL808_I2C_MAX_LEN,
};

static u32 bl808_i2c_prd(unsigned int ph0, unsigned int ph1, unsigned int ph2,
			 unsigned int ph3)
{
	return FIELD_PREP(I2C_PRD_PH0, clamp(ph0, 1, 256) - 1) |
	       FIELD_PREP(I2C_PRD_PH1, clamp(ph1, 2, 256) - 1) |
	       FIELD_PREP(I2C_PRD_PH2, clamp(ph2, 1, 256) - 1) |
	       FIELD_PREP(I2C_PRD_PH3, clamp(ph3, 1, 256) - 1);
}

/*
 * A bit is made of 4 phases: SCL is low in the first and in the last one, high
 * in the others.
 */
static int bl808_i2c_set_speed(struct bl808_i2c *i2c, unsigned long rate,
			       u32 freq)
{
	unsigned int cycles = DIV_ROUND_UP(rate, freq);
	unsigned int low, high, ph0, ph1, ph2, ph3;

	/* From fast mode on the low time must be longer than the high one */
	high = freq > I2C_MAX_STANDARD_MODE_FREQ ? cycles / 3 : cycles / 2;
	low = cycles - high;

	ph0 = low / 2;
	ph3 = low - ph0;
	ph1 = high / 2;
	ph2 = high - ph1;

	if (ph3 > 256 || ph1 < BL808_I2C_SCL_SYNC_CYCLES + 2)
		return -EINVAL;

	writel(bl808_i2c_prd(ph0, ph1 - BL808_I2C_SCL_SYNC_CYCLES, ph2, ph3),
	       i2c->base + I2C_PRD_DATA);
	writel(bl808_i2c_prd(ph0, low, high, ph3), i2c->base + I2C_PRD_START);
	writel(bl808_i2c_prd(ph0, high, ph0, ph3), i2c->base + I2C_PRD_STOP);

	return 0;
}

static int bl808_i2c_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct bl808_i2c *i2c;
	struct i2c_timings t;
	struct clk *clk;
	int irq, ret;

	i2c = devm_kzalloc(dev, sizeof(*i2c), GFP_KERNEL);
	if (!i2c)
		return -ENOMEM;

	i2c->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(i2c->base))
		return PTR_ERR(i2c->base);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get clock\n");

	rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "failed to get reset\n");

	ret = reset_control_reset(rst);
	if (ret)
		return dev_err_probe(dev, ret, "failed to reset\n");

	init_completion(&i2c->done);
	bl808_i2c_disable(i2c);

	i2c_parse_fw_timings(dev, &t, true);
	ret = bl808_i2c_set_speed(i2c, clk_get_rate(clk), t.bus_freq_hz);
	if (ret)
		return dev_err_probe(dev, ret, "can't run at %u Hz\n",
				     t.bus_freq_hz);

	ret = devm_request_irq(dev, irq, bl808_i2c_irq, 0, dev_name(dev), i2c);
	if (ret)
		return ret;

	strscpy(i2c->adap.name, "BL808 I2C adapter", sizeof(i2c->adap.name));
	i2c->adap.owner = THIS_MODULE;
	i2c->adap.algo = &bl808_i2c_algo;
	i2c->adap.quirks = &bl808_i2c_quirks;
	i2c->adap.dev.parent = dev;
	i2c->adap.dev.of_node = dev->of_node;
	i2c_set_adapdata(&i2c->adap, i2c);

	return devm_i2c_add_adapter(dev, &i2c->adap);
}

static const struct of_device_id bl808_i2c_of_match[] = {
	{ .compatible = "bflb,bl808-i2c" },
	{ }
};
MODULE_DEVICE_TABLE(of, bl808_i2c_of_match);

static struct platform_driver bl808_i2c_driver = {
	.probe = bl808_i2c_probe,
	.driver = {
		.name = "bl808-i2c",
		.of_match_table = bl808_i2c_of_match,
	},
};
module_platform_driver(bl808_i2c_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Bouffalo Lab BL808 I2C controller driver");
MODULE_LICENSE("GPL");
