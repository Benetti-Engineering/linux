// SPDX-License-Identifier: GPL-2.0
/*
 * Bouffalo Lab BL808 watchdog driver
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>
#include <linux/time64.h>
#include <linux/watchdog.h>

#define BL808_TCCR			0x00
#define  BL808_TCCR_CS_WDT		GENMASK(11, 8)
#define  BL808_TCCR_CS_WDT_F32K		1
#define BL808_WMER			0x64
#define  BL808_WMER_WRIE		BIT(1)
#define  BL808_WMER_WE			BIT(0)
#define BL808_WMR			0x68
#define  BL808_WMR_WMR			GENMASK(15, 0)
#define BL808_WVR			0x6c
#define  BL808_WVR_CNT			GENMASK(15, 0)
#define BL808_WSR			0x70
#define  BL808_WSR_WTS			BIT(0)
#define BL808_WCR			0x98
#define  BL808_WCR_WCR			BIT(0)
#define BL808_WFAR			0x9c
#define  BL808_WFAR_KEY			0xbaba
#define BL808_WSAR			0xa0
#define  BL808_WSAR_KEY			0xeb10
#define BL808_TCDR			0xbc
#define  BL808_TCDR_WCDR		GENMASK(31, 24)

#define BL808_WDT_DIV			256
#define BL808_WDT_DEFAULT_TIMEOUT	30

struct bl808_wdt {
	struct watchdog_device wdd;
	void __iomem *base;
	/* The keys and the write that they unlock must not be interleaved */
	spinlock_t lock;
	unsigned long rate;
};

static unsigned int timeout;
module_param(timeout, uint, 0);
MODULE_PARM_DESC(timeout, "Watchdog timeout in seconds");

static bool nowayout = WATCHDOG_NOWAYOUT;
module_param(nowayout, bool, 0);
MODULE_PARM_DESC(nowayout, "Watchdog cannot be stopped once started");

/* The watchdog registers accept one write after each pair of keys */
static void bl808_wdt_write(struct bl808_wdt *wdt, u32 val, unsigned int reg)
{
	guard(spinlock_irqsave)(&wdt->lock);

	writel(BL808_WFAR_KEY, wdt->base + BL808_WFAR);
	writel(BL808_WSAR_KEY, wdt->base + BL808_WSAR);
	writel(val, wdt->base + reg);
}

static int bl808_wdt_ping(struct watchdog_device *wdd)
{
	struct bl808_wdt *wdt = watchdog_get_drvdata(wdd);

	bl808_wdt_write(wdt, BL808_WCR_WCR, BL808_WCR);

	return 0;
}

static void bl808_wdt_set_match(struct bl808_wdt *wdt, unsigned int t)
{
	u64 ticks = (u64)t * wdt->rate;

	bl808_wdt_write(wdt, min_t(u64, ticks, BL808_WMR_WMR), BL808_WMR);
}

static int bl808_wdt_set_timeout(struct watchdog_device *wdd, unsigned int t)
{
	struct bl808_wdt *wdt = watchdog_get_drvdata(wdd);

	wdd->timeout = t;

	/* Restart from zero, as the counter may be already past the new value */
	bl808_wdt_ping(wdd);
	bl808_wdt_set_match(wdt, t);

	return 0;
}

static int bl808_wdt_start(struct watchdog_device *wdd)
{
	struct bl808_wdt *wdt = watchdog_get_drvdata(wdd);

	bl808_wdt_set_timeout(wdd, wdd->timeout);
	bl808_wdt_write(wdt, BL808_WMER_WRIE | BL808_WMER_WE, BL808_WMER);

	return 0;
}

static int bl808_wdt_stop(struct watchdog_device *wdd)
{
	struct bl808_wdt *wdt = watchdog_get_drvdata(wdd);

	bl808_wdt_write(wdt, BL808_WMER_WRIE, BL808_WMER);

	return 0;
}

static unsigned int bl808_wdt_get_timeleft(struct watchdog_device *wdd)
{
	struct bl808_wdt *wdt = watchdog_get_drvdata(wdd);
	u32 match = readl(wdt->base + BL808_WMR) & BL808_WMR_WMR;
	u32 cnt = readl(wdt->base + BL808_WVR) & BL808_WVR_CNT;

	return cnt < match ? (match - cnt) / wdt->rate : 0;
}

static const struct watchdog_info bl808_wdt_info = {
	.options = WDIOF_SETTIMEOUT | WDIOF_KEEPALIVEPING | WDIOF_MAGICCLOSE |
		   WDIOF_CARDRESET,
	.identity = "BL808 watchdog",
};

static const struct watchdog_ops bl808_wdt_ops = {
	.owner		= THIS_MODULE,
	.start		= bl808_wdt_start,
	.stop		= bl808_wdt_stop,
	.ping		= bl808_wdt_ping,
	.set_timeout	= bl808_wdt_set_timeout,
	.get_timeleft	= bl808_wdt_get_timeleft,
};

/* These are shared with the timers, but don't need the keys */
static void bl808_wdt_set_clock(struct bl808_wdt *wdt)
{
	u32 val;

	val = readl(wdt->base + BL808_TCCR);
	val &= ~BL808_TCCR_CS_WDT;
	val |= FIELD_PREP(BL808_TCCR_CS_WDT, BL808_TCCR_CS_WDT_F32K);
	writel(val, wdt->base + BL808_TCCR);

	val = readl(wdt->base + BL808_TCDR);
	val |= FIELD_PREP(BL808_TCDR_WCDR, BL808_WDT_DIV - 1);
	writel(val, wdt->base + BL808_TCDR);
}

static int bl808_wdt_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct watchdog_device *wdd;
	struct bl808_wdt *wdt;
	struct clk *clk;

	wdt = devm_kzalloc(dev, sizeof(*wdt), GFP_KERNEL);
	if (!wdt)
		return -ENOMEM;

	wdt->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(wdt->base))
		return PTR_ERR(wdt->base);

	clk = devm_clk_get_enabled(dev, "bus");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get bus clock\n");

	clk = devm_clk_get_enabled(dev, "f32k");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get 32 kHz clock\n");

	wdt->rate = clk_get_rate(clk) / BL808_WDT_DIV;
	if (!wdt->rate)
		return dev_err_probe(dev, -EINVAL, "invalid clock rate\n");

	spin_lock_init(&wdt->lock);

	wdd = &wdt->wdd;
	wdd->info = &bl808_wdt_info;
	wdd->ops = &bl808_wdt_ops;
	wdd->parent = dev;
	wdd->min_timeout = 1;
	wdd->timeout = BL808_WDT_DEFAULT_TIMEOUT;
	wdd->max_hw_heartbeat_ms = div_u64((u64)BL808_WMR_WMR * MSEC_PER_SEC,
					   wdt->rate);
	watchdog_set_drvdata(wdd, wdt);
	watchdog_init_timeout(wdd, timeout, dev);
	watchdog_set_nowayout(wdd, nowayout);
	watchdog_stop_on_reboot(wdd);
	watchdog_stop_on_unregister(wdd);

	if (readl(wdt->base + BL808_WSR) & BL808_WSR_WTS) {
		wdd->bootstatus = WDIOF_CARDRESET;
		bl808_wdt_write(wdt, 0, BL808_WSR);
	}

	/* The bootloader may have started it, with another clock and mode */
	if (readl(wdt->base + BL808_WMER) & BL808_WMER_WE) {
		bl808_wdt_stop(wdd);
		bl808_wdt_set_clock(wdt);
		bl808_wdt_start(wdd);
		set_bit(WDOG_HW_RUNNING, &wdd->status);
	} else {
		bl808_wdt_set_clock(wdt);
	}

	return devm_watchdog_register_device(dev, wdd);
}

static const struct of_device_id bl808_wdt_of_match[] = {
	{ .compatible = "bflb,bl808-timer" },
	{ }
};
MODULE_DEVICE_TABLE(of, bl808_wdt_of_match);

static struct platform_driver bl808_wdt_driver = {
	.probe = bl808_wdt_probe,
	.driver = {
		.name = "bl808-wdt",
		.of_match_table = bl808_wdt_of_match,
	},
};
module_platform_driver(bl808_wdt_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Bouffalo Lab BL808 watchdog driver");
MODULE_LICENSE("GPL");
