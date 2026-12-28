// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Espressif ESP32-S31 RTC watchdog
 *
 * Copyright (C) 2026 Benetti Engineering sas
 * Author: Giulio Benetti <giulio.benetti@benettiengineering.com>
 *
 * The RTC watchdog sits in the low-power domain and counts cycles of the
 * low-power slow clock through four stages, each with a duration and an
 * action. It is the only watchdog of the SoC that can reset the whole chip,
 * the low-power domain included.
 *
 * Stage 0 lasts for the timeout and resets the digital system. Should that
 * not bring the system back, stage 1 resets the whole chip one second later.
 * The interrupt action is not used, so there is no pretimeout.
 *
 * The register use follows ESP-IDF (rwdt_ll.h and wdt_hal_iram.c).
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/limits.h>
#include <linux/mfd/syscon.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/watchdog.h>

#define ESP32S31_WDT_CONFIG0			0x000
#define ESP32S31_WDT_PAUSE_IN_SLP		BIT(9)
#define ESP32S31_WDT_APPCPU_RESET_EN		BIT(10)
#define ESP32S31_WDT_PROCPU_RESET_EN		BIT(11)
/* Set by the boot ROM: the watchdog runs even with ESP32S31_WDT_EN clear. */
#define ESP32S31_WDT_FLASHBOOT_MOD_EN		BIT(12)
#define ESP32S31_WDT_SYS_RESET_LENGTH		GENMASK(15, 13)
#define ESP32S31_WDT_CPU_RESET_LENGTH		GENMASK(18, 16)
#define ESP32S31_WDT_STG3			GENMASK(21, 19)
#define ESP32S31_WDT_STG2			GENMASK(24, 22)
#define ESP32S31_WDT_STG1			GENMASK(27, 25)
#define ESP32S31_WDT_STG0			GENMASK(30, 28)
#define ESP32S31_WDT_EN				BIT(31)

/* Stage actions */
#define ESP32S31_WDT_STG_OFF			0
#define ESP32S31_WDT_STG_RESET_SYSTEM		3
#define ESP32S31_WDT_STG_RESET_RTC		4

/* The longest reset pulse, 3.2 us, as ESP-IDF uses */
#define ESP32S31_WDT_RESET_LENGTH_3200_NS	7

/* Duration of stage 0 and of stage 1, in cycles of the slow clock */
#define ESP32S31_WDT_CONFIG1			0x004
#define ESP32S31_WDT_CONFIG2			0x008

#define ESP32S31_WDT_FEED			0x014
#define ESP32S31_WDT_FEED_EN			BIT(31)

/* The other registers ignore writes unless this one holds the key. */
#define ESP32S31_WDT_WPROTECT			0x018
#define ESP32S31_WDT_WKEY			0x50d83aa1

#define ESP32S31_WDT_INT_ENA			0x02c
#define ESP32S31_WDT_INT_CLR			0x030
#define ESP32S31_WDT_LP_WDT_INT			BIT(31)

/*
 * In the eFuse block: the hardware multiplies the duration of stage 0 by
 * 2 << WDT_DELAY_SEL.
 */
#define ESP32S31_EFUSE_RD_REPEAT_DATA1		0x034
#define ESP32S31_EFUSE_WDT_DELAY_SEL		BIT(19)

#define ESP32S31_WDT_DEFAULT_TIMEOUT		30

struct esp32s31_wdt {
	struct watchdog_device wdd;
	void __iomem *base;
	unsigned long rate;
	unsigned int stg0_shift;
};

static bool nowayout = WATCHDOG_NOWAYOUT;
module_param(nowayout, bool, 0);
MODULE_PARM_DESC(nowayout, "Watchdog cannot be stopped once started (default="
		 __MODULE_STRING(WATCHDOG_NOWAYOUT) ")");

static void esp32s31_wdt_unlock(struct esp32s31_wdt *wdt)
{
	writel(ESP32S31_WDT_WKEY, wdt->base + ESP32S31_WDT_WPROTECT);
}

static void esp32s31_wdt_lock(struct esp32s31_wdt *wdt)
{
	writel(0, wdt->base + ESP32S31_WDT_WPROTECT);
}

static void esp32s31_wdt_set_stages(struct esp32s31_wdt *wdt,
				    unsigned int timeout)
{
	/* max_timeout keeps this within 32 bits. */
	u32 ticks = timeout * wdt->rate;

	writel(ticks >> wdt->stg0_shift, wdt->base + ESP32S31_WDT_CONFIG1);
	writel(wdt->rate, wdt->base + ESP32S31_WDT_CONFIG2);
}

static int esp32s31_wdt_start(struct watchdog_device *wdd)
{
	struct esp32s31_wdt *wdt = watchdog_get_drvdata(wdd);
	u32 val;

	val = ESP32S31_WDT_PAUSE_IN_SLP |
	      ESP32S31_WDT_APPCPU_RESET_EN |
	      ESP32S31_WDT_PROCPU_RESET_EN |
	      FIELD_PREP(ESP32S31_WDT_SYS_RESET_LENGTH,
			 ESP32S31_WDT_RESET_LENGTH_3200_NS) |
	      FIELD_PREP(ESP32S31_WDT_CPU_RESET_LENGTH,
			 ESP32S31_WDT_RESET_LENGTH_3200_NS) |
	      FIELD_PREP(ESP32S31_WDT_STG0, ESP32S31_WDT_STG_RESET_SYSTEM) |
	      FIELD_PREP(ESP32S31_WDT_STG1, ESP32S31_WDT_STG_RESET_RTC) |
	      FIELD_PREP(ESP32S31_WDT_STG2, ESP32S31_WDT_STG_OFF) |
	      FIELD_PREP(ESP32S31_WDT_STG3, ESP32S31_WDT_STG_OFF);

	esp32s31_wdt_unlock(wdt);
	/* Restart from stage 0 before the stages change under a running one. */
	writel(ESP32S31_WDT_FEED_EN, wdt->base + ESP32S31_WDT_FEED);
	esp32s31_wdt_set_stages(wdt, wdd->timeout);
	writel(0, wdt->base + ESP32S31_WDT_INT_ENA);
	writel(ESP32S31_WDT_LP_WDT_INT, wdt->base + ESP32S31_WDT_INT_CLR);
	writel(val, wdt->base + ESP32S31_WDT_CONFIG0);
	writel(ESP32S31_WDT_FEED_EN, wdt->base + ESP32S31_WDT_FEED);
	writel(val | ESP32S31_WDT_EN, wdt->base + ESP32S31_WDT_CONFIG0);
	esp32s31_wdt_lock(wdt);

	return 0;
}

static int esp32s31_wdt_stop(struct watchdog_device *wdd)
{
	struct esp32s31_wdt *wdt = watchdog_get_drvdata(wdd);
	u32 val;

	esp32s31_wdt_unlock(wdt);
	writel(ESP32S31_WDT_FEED_EN, wdt->base + ESP32S31_WDT_FEED);
	val = readl(wdt->base + ESP32S31_WDT_CONFIG0);
	val &= ~(ESP32S31_WDT_EN | ESP32S31_WDT_FLASHBOOT_MOD_EN);
	writel(val, wdt->base + ESP32S31_WDT_CONFIG0);
	esp32s31_wdt_lock(wdt);

	return 0;
}

static int esp32s31_wdt_ping(struct watchdog_device *wdd)
{
	struct esp32s31_wdt *wdt = watchdog_get_drvdata(wdd);

	esp32s31_wdt_unlock(wdt);
	writel(ESP32S31_WDT_FEED_EN, wdt->base + ESP32S31_WDT_FEED);
	esp32s31_wdt_lock(wdt);

	return 0;
}

static int esp32s31_wdt_set_timeout(struct watchdog_device *wdd,
				    unsigned int timeout)
{
	struct esp32s31_wdt *wdt = watchdog_get_drvdata(wdd);

	wdd->timeout = timeout;

	/* Harmless while stopped: start programs the stages again. */
	esp32s31_wdt_unlock(wdt);
	writel(ESP32S31_WDT_FEED_EN, wdt->base + ESP32S31_WDT_FEED);
	esp32s31_wdt_set_stages(wdt, timeout);
	writel(ESP32S31_WDT_FEED_EN, wdt->base + ESP32S31_WDT_FEED);
	esp32s31_wdt_lock(wdt);

	return 0;
}

static const struct watchdog_info esp32s31_wdt_info = {
	.options = WDIOF_SETTIMEOUT | WDIOF_KEEPALIVEPING | WDIOF_MAGICCLOSE,
	.identity = "ESP32-S31 RTC watchdog",
};

static const struct watchdog_ops esp32s31_wdt_ops = {
	.owner = THIS_MODULE,
	.start = esp32s31_wdt_start,
	.stop = esp32s31_wdt_stop,
	.ping = esp32s31_wdt_ping,
	.set_timeout = esp32s31_wdt_set_timeout,
};

static int esp32s31_wdt_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct watchdog_device *wdd;
	struct esp32s31_wdt *wdt;
	struct regmap *efuse;
	unsigned int val;
	struct clk *clk;
	int ret;

	wdt = devm_kzalloc(dev, sizeof(*wdt), GFP_KERNEL);
	if (!wdt)
		return -ENOMEM;

	wdt->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(wdt->base))
		return PTR_ERR(wdt->base);

	efuse = syscon_regmap_lookup_by_phandle(dev->of_node, "esp,efuse");
	if (IS_ERR(efuse))
		return dev_err_probe(dev, PTR_ERR(efuse),
				     "failed to get efuse regmap\n");

	ret = regmap_read(efuse, ESP32S31_EFUSE_RD_REPEAT_DATA1, &val);
	if (ret)
		return ret;

	wdt->stg0_shift = 1 + FIELD_GET(ESP32S31_EFUSE_WDT_DELAY_SEL, val);

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "failed to get clock\n");

	wdt->rate = clk_get_rate(clk);
	if (!wdt->rate)
		return dev_err_probe(dev, -EINVAL,
				     "unknown slow clock rate\n");

	wdd = &wdt->wdd;
	wdd->info = &esp32s31_wdt_info;
	wdd->ops = &esp32s31_wdt_ops;
	wdd->parent = dev;
	wdd->min_timeout = 1;
	wdd->max_timeout = U32_MAX / wdt->rate;
	wdd->timeout = ESP32S31_WDT_DEFAULT_TIMEOUT;

	watchdog_set_drvdata(wdd, wdt);
	watchdog_set_nowayout(wdd, nowayout);
	watchdog_init_timeout(wdd, 0, dev);
	watchdog_stop_on_unregister(wdd);

	/*
	 * Firmware may hand the watchdog over running, by its enable bit or
	 * by the one the boot ROM sets. Take it over with the stages of this
	 * driver, which also clears the latter, and let the core feed it
	 * until userspace opens the device.
	 */
	val = readl(wdt->base + ESP32S31_WDT_CONFIG0);
	if (val & (ESP32S31_WDT_EN | ESP32S31_WDT_FLASHBOOT_MOD_EN)) {
		esp32s31_wdt_start(wdd);
		set_bit(WDOG_HW_RUNNING, &wdd->status);
	}

	return devm_watchdog_register_device(dev, wdd);
}

static const struct of_device_id esp32s31_wdt_of_match[] = {
	{ .compatible = "esp,esp32s31-rtc-wdt" },
	{ }
};
MODULE_DEVICE_TABLE(of, esp32s31_wdt_of_match);

static struct platform_driver esp32s31_wdt_driver = {
	.probe = esp32s31_wdt_probe,
	.driver = {
		.name = "esp32s31-wdt",
		.of_match_table = esp32s31_wdt_of_match,
	},
};
module_platform_driver(esp32s31_wdt_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Espressif ESP32-S31 RTC watchdog");
MODULE_LICENSE("GPL");
