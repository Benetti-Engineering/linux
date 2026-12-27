// SPDX-License-Identifier: GPL-2.0
/*
 * Bouffalo Lab BL808 RTC driver
 *
 * The RTC is a free running 40-bit counter of the 32 kHz clock, that can't be
 * written and wraps after 388 days. So keep a reference, that is the time at a
 * given value of the counter, in the RAM of the hibernate domain, that retains
 * its content as long as the counter runs.
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/platform_device.h>
#include <linux/rtc.h>

#define BL808_HBN_CTL			0x00
#define  BL808_HBN_CTL_RTC_DLY_OPTION	BIT(4)
#define  BL808_HBN_CTL_RTC_CMP_MASK	GENMASK(3, 1)
#define  BL808_HBN_CTL_RTC_CMP_39_0	BIT(1)
#define  BL808_HBN_CTL_RTC_EN		BIT(0)
#define BL808_HBN_TIME_L		0x04
#define BL808_HBN_TIME_H		0x08
#define BL808_HBN_RTC_TIME_L		0x0c
#define BL808_HBN_RTC_TIME_H		0x10
#define  BL808_HBN_RTC_TIME_LATCH	BIT(31)
#define  BL808_HBN_RTC_TIME_H_MASK	GENMASK(7, 0)
#define BL808_HBN_IRQ_STAT		0x18
#define BL808_HBN_IRQ_CLR		0x1c
#define  BL808_HBN_IRQ_RTC		BIT(16)

#define BL808_RTC_CNT_MASK		GENMASK_ULL(39, 0)

/* Layout of the reference in the retention RAM */
#define BL808_RTC_REF_TIME		0x0
#define BL808_RTC_REF_CNT_L		0x4
#define BL808_RTC_REF_CNT_H		0x8
#define BL808_RTC_REF_CHECK		0xc
#define BL808_RTC_REF_SIZE		0x10
#define BL808_RTC_REF_MAGIC		0x43545242	/* "BRTC" */

struct bl808_rtc {
	void __iomem *base;
	void __iomem *ref;
	struct rtc_device *rtc;
	unsigned long rate;
	u64 ref_cnt;
	u32 ref_time;
	bool valid;
};

static u64 bl808_rtc_read_cnt(struct bl808_rtc *priv)
{
	u32 low, high;

	high = readl(priv->base + BL808_HBN_RTC_TIME_H);
	writel(high | BL808_HBN_RTC_TIME_LATCH,
	       priv->base + BL808_HBN_RTC_TIME_H);
	writel(high & ~BL808_HBN_RTC_TIME_LATCH,
	       priv->base + BL808_HBN_RTC_TIME_H);

	low = readl(priv->base + BL808_HBN_RTC_TIME_L);
	high = readl(priv->base + BL808_HBN_RTC_TIME_H);

	return (u64)(high & BL808_HBN_RTC_TIME_H_MASK) << 32 | low;
}

static u64 bl808_rtc_elapsed(struct bl808_rtc *priv)
{
	return (bl808_rtc_read_cnt(priv) - priv->ref_cnt) & BL808_RTC_CNT_MASK;
}

static void bl808_rtc_save_ref(struct bl808_rtc *priv)
{
	u32 low = lower_32_bits(priv->ref_cnt);
	u32 high = upper_32_bits(priv->ref_cnt);

	/* The check doesn't match until the last write */
	writel(0, priv->ref + BL808_RTC_REF_CHECK);
	writel(priv->ref_time, priv->ref + BL808_RTC_REF_TIME);
	writel(low, priv->ref + BL808_RTC_REF_CNT_L);
	writel(high, priv->ref + BL808_RTC_REF_CNT_H);
	writel(BL808_RTC_REF_MAGIC ^ priv->ref_time ^ low ^ high,
	       priv->ref + BL808_RTC_REF_CHECK);
}

static void bl808_rtc_load_ref(struct bl808_rtc *priv)
{
	u32 time = readl(priv->ref + BL808_RTC_REF_TIME);
	u32 low = readl(priv->ref + BL808_RTC_REF_CNT_L);
	u32 high = readl(priv->ref + BL808_RTC_REF_CNT_H);
	u32 check = readl(priv->ref + BL808_RTC_REF_CHECK);
	u64 secs;

	if (check != (BL808_RTC_REF_MAGIC ^ time ^ low ^ high) ||
	    high & ~BL808_HBN_RTC_TIME_H_MASK)
		return;

	priv->ref_time = time;
	priv->ref_cnt = (u64)high << 32 | low;

	/* Move the reference forward, to have 388 days again from now */
	secs = div_u64(bl808_rtc_elapsed(priv), priv->rate);
	if (time + secs > U32_MAX)
		return;

	priv->ref_time += secs;
	priv->ref_cnt = (priv->ref_cnt + secs * priv->rate) & BL808_RTC_CNT_MASK;
	bl808_rtc_save_ref(priv);
	priv->valid = true;
}

static int bl808_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct bl808_rtc *priv = dev_get_drvdata(dev);

	if (!priv->valid)
		return -EINVAL;

	rtc_time64_to_tm(priv->ref_time +
			 div_u64(bl808_rtc_elapsed(priv), priv->rate), tm);

	return 0;
}

static void bl808_rtc_disable_alarm(struct bl808_rtc *priv)
{
	u32 val = readl(priv->base + BL808_HBN_CTL);

	writel(val & ~BL808_HBN_CTL_RTC_CMP_MASK, priv->base + BL808_HBN_CTL);

	/* The clear bit doesn't go back to zero by itself */
	val = readl(priv->base + BL808_HBN_IRQ_CLR);
	writel(val | BL808_HBN_IRQ_RTC, priv->base + BL808_HBN_IRQ_CLR);
	writel(val & ~BL808_HBN_IRQ_RTC, priv->base + BL808_HBN_IRQ_CLR);
}

static void bl808_rtc_enable_alarm(struct bl808_rtc *priv)
{
	u32 val = readl(priv->base + BL808_HBN_CTL);

	val &= ~BL808_HBN_CTL_RTC_CMP_MASK;
	writel(val | BL808_HBN_CTL_RTC_CMP_39_0, priv->base + BL808_HBN_CTL);
}

static int bl808_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct bl808_rtc *priv = dev_get_drvdata(dev);

	/* The compare value of a pending alarm depends on the old reference */
	bl808_rtc_disable_alarm(priv);

	priv->ref_time = rtc_tm_to_time64(tm);
	priv->ref_cnt = bl808_rtc_read_cnt(priv);
	bl808_rtc_save_ref(priv);
	priv->valid = true;

	return 0;
}

static int bl808_rtc_read_alarm(struct device *dev, struct rtc_wkalrm *alrm)
{
	struct bl808_rtc *priv = dev_get_drvdata(dev);
	u64 cnt;

	if (!priv->valid)
		return -EINVAL;

	cnt = (u64)(readl(priv->base + BL808_HBN_TIME_H) &
		    BL808_HBN_RTC_TIME_H_MASK) << 32 |
	      readl(priv->base + BL808_HBN_TIME_L);
	cnt = (cnt - priv->ref_cnt) & BL808_RTC_CNT_MASK;

	rtc_time64_to_tm(priv->ref_time + div_u64(cnt, priv->rate), &alrm->time);
	alrm->enabled = !!(readl(priv->base + BL808_HBN_CTL) &
			   BL808_HBN_CTL_RTC_CMP_MASK);
	alrm->pending = !!(readl(priv->base + BL808_HBN_IRQ_STAT) &
			   BL808_HBN_IRQ_RTC);

	return 0;
}

static int bl808_rtc_set_alarm(struct device *dev, struct rtc_wkalrm *alrm)
{
	struct bl808_rtc *priv = dev_get_drvdata(dev);
	time64_t secs = rtc_tm_to_time64(&alrm->time) - priv->ref_time;
	u64 cnt, target;

	if (!priv->valid)
		return -EINVAL;

	bl808_rtc_disable_alarm(priv);

	if (secs < 0)
		return -ETIME;

	target = secs * priv->rate;
	if (target > BL808_RTC_CNT_MASK)
		return -ERANGE;

	cnt = (priv->ref_cnt + target) & BL808_RTC_CNT_MASK;
	writel(lower_32_bits(cnt), priv->base + BL808_HBN_TIME_L);
	writel(upper_32_bits(cnt), priv->base + BL808_HBN_TIME_H);

	if (!alrm->enabled)
		return 0;

	bl808_rtc_enable_alarm(priv);

	/* It's not documented if a value already passed still matches */
	if (bl808_rtc_elapsed(priv) >= target &&
	    !(readl(priv->base + BL808_HBN_IRQ_STAT) & BL808_HBN_IRQ_RTC)) {
		bl808_rtc_disable_alarm(priv);
		return -ETIME;
	}

	return 0;
}

static int bl808_rtc_alarm_irq_enable(struct device *dev, unsigned int enabled)
{
	struct bl808_rtc *priv = dev_get_drvdata(dev);

	if (enabled)
		bl808_rtc_enable_alarm(priv);
	else
		bl808_rtc_disable_alarm(priv);

	return 0;
}

static const struct rtc_class_ops bl808_rtc_ops = {
	.read_time		= bl808_rtc_read_time,
	.set_time		= bl808_rtc_set_time,
	.read_alarm		= bl808_rtc_read_alarm,
	.set_alarm		= bl808_rtc_set_alarm,
	.alarm_irq_enable	= bl808_rtc_alarm_irq_enable,
};

static irqreturn_t bl808_rtc_irq(int irq, void *data)
{
	struct bl808_rtc *priv = data;

	/* The line is shared with the wake-up pins */
	if (!(readl(priv->base + BL808_HBN_IRQ_STAT) & BL808_HBN_IRQ_RTC))
		return IRQ_NONE;

	rtc_lock(priv->rtc);
	bl808_rtc_disable_alarm(priv);
	rtc_unlock(priv->rtc);

	rtc_update_irq(priv->rtc, 1, RTC_IRQF | RTC_AF);

	return IRQ_HANDLED;
}

static int bl808_rtc_map_ref(struct device *dev, struct bl808_rtc *priv)
{
	struct device_node *np;
	struct resource res;
	int ret;

	np = of_parse_phandle(dev->of_node, "sram", 0);
	if (!np)
		return -ENODEV;

	ret = of_address_to_resource(np, 0, &res);
	of_node_put(np);
	if (ret)
		return ret;

	if (resource_size(&res) < BL808_RTC_REF_SIZE)
		return -EINVAL;

	/* The SRAM driver may have requested the whole RAM */
	priv->ref = devm_ioremap(dev, res.start, resource_size(&res));

	return priv->ref ? 0 : -ENOMEM;
}

static int bl808_rtc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct bl808_rtc *priv;
	struct clk *clk;
	int irq, ret;
	u32 val;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;
	platform_set_drvdata(pdev, priv);

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	ret = bl808_rtc_map_ref(dev, priv);
	if (ret)
		return dev_err_probe(dev, ret, "failed to map the retention RAM\n");

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get clock\n");

	priv->rate = clk_get_rate(clk);
	if (!priv->rate)
		return dev_err_probe(dev, -EINVAL, "invalid clock rate\n");

	priv->rtc = devm_rtc_allocate_device(dev);
	if (IS_ERR(priv->rtc))
		return PTR_ERR(priv->rtc);

	priv->rtc->ops = &bl808_rtc_ops;
	priv->rtc->range_max = U32_MAX;

	bl808_rtc_disable_alarm(priv);

	/* If the counter was stopped the reference is of no use */
	val = readl(priv->base + BL808_HBN_CTL);
	writel(val | BL808_HBN_CTL_RTC_DLY_OPTION | BL808_HBN_CTL_RTC_EN,
	       priv->base + BL808_HBN_CTL);
	if (val & BL808_HBN_CTL_RTC_EN)
		bl808_rtc_load_ref(priv);

	ret = devm_request_threaded_irq(dev, irq, NULL, bl808_rtc_irq,
					IRQF_ONESHOT, dev_name(dev), priv);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request irq\n");

	/* The alarm also wakes up the chip from hibernation, as in power off */
	ret = devm_device_init_wakeup(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to init wakeup\n");

	return devm_rtc_register_device(priv->rtc);
}

static const struct of_device_id bl808_rtc_of_match[] = {
	{ .compatible = "bflb,bl808-rtc" },
	{ }
};
MODULE_DEVICE_TABLE(of, bl808_rtc_of_match);

static struct platform_driver bl808_rtc_driver = {
	.probe = bl808_rtc_probe,
	.driver = {
		.name = "bl808-rtc",
		.of_match_table = bl808_rtc_of_match,
	},
};
module_platform_driver(bl808_rtc_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Bouffalo Lab BL808 RTC driver");
MODULE_LICENSE("GPL");
