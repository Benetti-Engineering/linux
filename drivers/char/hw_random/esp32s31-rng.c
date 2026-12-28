// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Espressif ESP32-S31 true random number generator
 *
 * Copyright (C) 2026 Benetti Engineering sas
 * Author: Giulio Benetti <giulio.benetti@benettiengineering.com>
 *
 * The TRNG samples noise sources of the chip and feeds the samples into a
 * CRC32, whose running state is the random number software reads. ESP-IDF
 * documents a ring oscillator, the RF ADC, the SAR ADC and the 40 MHz clock
 * as the sources, and switches the block on with the three bits this driver
 * sets (trng_ll.h); the noise source select is left at its reset value there
 * as well.
 *
 * The block also has a request/valid read path with health tests and a keyed
 * conditioner. ESP-IDF does not use it and its registers have no public
 * description, so neither does this driver.
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/hw_random.h>
#include <linux/io.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/string.h>

#define ESP32S31_RNG_CONF		0x000
#define ESP32S31_RNG_NOISE_CRC_EN	BIT(30)
#define ESP32S31_RNG_SAMPLE_ENABLE	BIT(31)

/* Running state of the CRC32, synchronised to the bus clock */
#define ESP32S31_RNG_CRC_SYNC_DATA	0x048

#define ESP32S31_RNG_DATE		0x0fc
#define ESP32S31_RNG_CLK_EN		BIT(28)

/*
 * The CRC32 only gathers noise as time goes by, so two reads close to each
 * other are related. ESP-IDF waits 16 APB clock cycles for each byte it
 * takes, which is under a microsecond for a word at the APB rates in use.
 * Wait much longer than that between words: nothing here needs the speed.
 */
#define ESP32S31_RNG_WORD_DELAY_US	10

/*
 * Entropy per 1024 bits of output. Nothing published says how much noise
 * goes into the CRC32 with the radio off, the CRC32 is not a cryptographic
 * conditioner and this read path has no health test, so claim little.
 */
#define ESP32S31_RNG_QUALITY		128

struct esp32s31_rng {
	struct hwrng rng;
	void __iomem *base;
	struct reset_control *rst;
};

static void esp32s31_rng_update(struct esp32s31_rng *priv, unsigned int reg,
				u32 clear, u32 set)
{
	u32 val;

	val = readl(priv->base + reg);
	val &= ~clear;
	val |= set;
	writel(val, priv->base + reg);
}

static int esp32s31_rng_init(struct hwrng *rng)
{
	struct esp32s31_rng *priv = container_of(rng, struct esp32s31_rng, rng);
	int ret;

	/* This reset controller has no .reset callback. */
	ret = reset_control_assert(priv->rst);
	if (ret)
		return ret;

	ret = reset_control_deassert(priv->rst);
	if (ret)
		return ret;

	esp32s31_rng_update(priv, ESP32S31_RNG_DATE, 0, ESP32S31_RNG_CLK_EN);
	esp32s31_rng_update(priv, ESP32S31_RNG_CONF, 0,
			    ESP32S31_RNG_SAMPLE_ENABLE);
	esp32s31_rng_update(priv, ESP32S31_RNG_CONF, 0,
			    ESP32S31_RNG_NOISE_CRC_EN);

	return 0;
}

static void esp32s31_rng_cleanup(struct hwrng *rng)
{
	struct esp32s31_rng *priv = container_of(rng, struct esp32s31_rng, rng);

	esp32s31_rng_update(priv, ESP32S31_RNG_CONF,
			    ESP32S31_RNG_SAMPLE_ENABLE, 0);
	esp32s31_rng_update(priv, ESP32S31_RNG_CONF,
			    ESP32S31_RNG_NOISE_CRC_EN, 0);
	esp32s31_rng_update(priv, ESP32S31_RNG_DATE, ESP32S31_RNG_CLK_EN, 0);
}

static int esp32s31_rng_read(struct hwrng *rng, void *data, size_t max,
			     bool wait)
{
	struct esp32s31_rng *priv = container_of(rng, struct esp32s31_rng, rng);
	size_t done = 0;

	while (done < max) {
		size_t len = min(max - done, sizeof(u32));
		u32 val;

		udelay(ESP32S31_RNG_WORD_DELAY_US);
		val = readl(priv->base + ESP32S31_RNG_CRC_SYNC_DATA);
		memcpy(data + done, &val, len);
		done += len;
	}

	return done;
}

static int esp32s31_rng_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct esp32s31_rng *priv;
	struct clk *clk;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "failed to get clock\n");

	priv->rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(priv->rst))
		return dev_err_probe(dev, PTR_ERR(priv->rst),
				     "failed to get reset\n");

	priv->rng.name = dev_driver_string(dev);
	priv->rng.init = esp32s31_rng_init;
	priv->rng.cleanup = esp32s31_rng_cleanup;
	priv->rng.read = esp32s31_rng_read;
	priv->rng.quality = ESP32S31_RNG_QUALITY;

	return devm_hwrng_register(dev, &priv->rng);
}

static const struct of_device_id esp32s31_rng_of_match[] = {
	{ .compatible = "esp,esp32s31-trng" },
	{ }
};
MODULE_DEVICE_TABLE(of, esp32s31_rng_of_match);

static struct platform_driver esp32s31_rng_driver = {
	.probe = esp32s31_rng_probe,
	.driver = {
		.name = "esp32s31-rng",
		.of_match_table = esp32s31_rng_of_match,
	},
};
module_platform_driver(esp32s31_rng_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Espressif ESP32-S31 true random number generator");
MODULE_LICENSE("GPL");
