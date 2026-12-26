// SPDX-License-Identifier: GPL-2.0
/*
 * Bouffalo Lab BL808 true random number generator driver
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/hw_random.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/string.h>

#define BL808_TRNG_CTRL_0		0x00
#define  BL808_TRNG_INT_MASK		BIT(11)
#define  BL808_TRNG_INT_CLR		BIT(9)
#define  BL808_TRNG_HT_ERROR		BIT(4)
#define  BL808_TRNG_DOUT_CLR		BIT(3)
#define  BL808_TRNG_EN			BIT(2)
#define  BL808_TRNG_TRIG		BIT(1)
#define  BL808_TRNG_BUSY		BIT(0)
#define BL808_TRNG_DOUT(n)		(0x08 + (n) * 4)

#define BL808_TRNG_WORDS		8
#define BL808_TRNG_TIMEOUT_US		100000

/* Always written, as the interrupt is not used */
#define BL808_TRNG_ON			(BL808_TRNG_INT_MASK | BL808_TRNG_EN)

struct bl808_trng {
	struct hwrng rng;
	void __iomem *base;
};

static int bl808_trng_wait(struct bl808_trng *trng)
{
	u32 val;

	/* Busy is set one clock cycle after the trigger */
	udelay(1);

	return readl_poll_timeout(trng->base + BL808_TRNG_CTRL_0, val,
				  !(val & BL808_TRNG_BUSY), 10,
				  BL808_TRNG_TIMEOUT_US);
}

static int bl808_trng_init(struct hwrng *rng)
{
	struct bl808_trng *trng = container_of(rng, struct bl808_trng, rng);

	writel(BL808_TRNG_ON | BL808_TRNG_INT_CLR, trng->base + BL808_TRNG_CTRL_0);

	return bl808_trng_wait(trng);
}

static void bl808_trng_cleanup(struct hwrng *rng)
{
	struct bl808_trng *trng = container_of(rng, struct bl808_trng, rng);

	writel(BL808_TRNG_INT_MASK, trng->base + BL808_TRNG_CTRL_0);
}

static int bl808_trng_read(struct hwrng *rng, void *data, size_t max, bool wait)
{
	struct bl808_trng *trng = container_of(rng, struct bl808_trng, rng);
	u32 buf[BL808_TRNG_WORDS];
	unsigned int i;
	int ret;

	if (!wait)
		return 0;

	writel(BL808_TRNG_ON | BL808_TRNG_INT_CLR | BL808_TRNG_TRIG,
	       trng->base + BL808_TRNG_CTRL_0);
	ret = bl808_trng_wait(trng);
	if (ret)
		return ret;

	/* The health test of the entropy source failed */
	if (readl(trng->base + BL808_TRNG_CTRL_0) & BL808_TRNG_HT_ERROR)
		ret = -EIO;

	for (i = 0; !ret && i < BL808_TRNG_WORDS; i++)
		buf[i] = readl(trng->base + BL808_TRNG_DOUT(i));

	/* Don't leave the data in the registers */
	writel(BL808_TRNG_ON | BL808_TRNG_DOUT_CLR, trng->base + BL808_TRNG_CTRL_0);
	writel(BL808_TRNG_ON, trng->base + BL808_TRNG_CTRL_0);
	if (ret)
		return ret;

	max = min(max, sizeof(buf));
	memcpy(data, buf, max);
	memzero_explicit(buf, sizeof(buf));

	return max;
}

static int bl808_trng_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct bl808_trng *trng;
	struct clk *clk;

	trng = devm_kzalloc(dev, sizeof(*trng), GFP_KERNEL);
	if (!trng)
		return -ENOMEM;

	trng->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(trng->base))
		return PTR_ERR(trng->base);

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get clock\n");

	trng->rng.name = "bl808-trng";
	trng->rng.init = bl808_trng_init;
	trng->rng.cleanup = bl808_trng_cleanup;
	trng->rng.read = bl808_trng_read;

	return devm_hwrng_register(dev, &trng->rng);
}

static const struct of_device_id bl808_trng_of_match[] = {
	{ .compatible = "bflb,bl808-trng" },
	{ }
};
MODULE_DEVICE_TABLE(of, bl808_trng_of_match);

static struct platform_driver bl808_trng_driver = {
	.probe = bl808_trng_probe,
	.driver = {
		.name = "bl808-trng",
		.of_match_table = bl808_trng_of_match,
	},
};
module_platform_driver(bl808_trng_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Bouffalo Lab BL808 true random number generator driver");
MODULE_LICENSE("GPL");
