// SPDX-License-Identifier: GPL-2.0-only
/*
 * RTC driver for the Rockchip RV1126B
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 */

#include <linux/bcd.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/hw_bitfield.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/regmap.h>
#include <linux/rtc.h>
#include <linux/string.h>

/* Date and time, one BCD value in each register */
#define RV1126B_RTC_TIME		0x00
#define RV1126B_RTC_ALARM		0x20
#define RV1126B_RTC_CTRL		0x3c
#define RV1126B_RTC_CTRL_START		BIT(0)
#define RV1126B_RTC_CTRL_READSEL	BIT(7)
#define RV1126B_RTC_STATUS0		0x40
#define RV1126B_RTC_STATUS0_ALARM	BIT(4)
#define RV1126B_RTC_STATUS0_ALL		GENMASK(7, 0)
#define RV1126B_RTC_STATUS1		0x44
#define RV1126B_RTC_STATUS1_RUNNING	BIT(0)
#define RV1126B_RTC_INT0_EN		0x48
#define RV1126B_RTC_INT0_ALARM_EN	BIT(7)
/* Alarm on a match of all the fields of the date and time */
#define RV1126B_RTC_INT0_ALARM_ALL	GENMASK(7, 0)
#define RV1126B_RTC_XO_TRIM0		0x64
#define RV1126B_RTC_XO_EN		BIT(0)
#define RV1126B_RTC_XO_TRIM1		0x68
#define RV1126B_RTC_XO_CUR_SEL		BIT(2)
#define RV1126B_RTC_LDO_CTRL		0x70
#define RV1126B_RTC_POR_SEL1		BIT(4)
#define RV1126B_RTC_CLK_32K_EN		BIT(5)
#define RV1126B_RTC_ANALOG_EN		0x74
#define RV1126B_RTC_CLK_OUT_EN		BIT(3)

/* The registers are 8 bit wide, writes without this key are ignored */
#define RV1126B_RTC_WRITE_KEY		0xc4522900

/* Clearing this bit isolates the RTC from the rest of the SoC */
#define RV1126B_GRF_PMU_SOC_CON0	0x30000
#define RV1126B_GRF_RTC_CONNECT		BIT(15)

/* The time read from the registers is only up to date from the third read */
#define RV1126B_RTC_MIN_READS		3
#define RV1126B_RTC_MAX_READS		10

enum rv1126b_rtc_field {
	RTC_FIELD_SEC,
	RTC_FIELD_MIN,
	RTC_FIELD_HOUR,
	RTC_FIELD_MDAY,
	RTC_FIELD_MON,
	RTC_FIELD_YEAR,
	RTC_FIELD_CENTURY,
	RTC_FIELD_WDAY,
	RTC_NUM_TIME_FIELDS,
	/* The alarm has no day of the week */
	RTC_NUM_ALARM_FIELDS = RTC_FIELD_WDAY,
};

struct rv1126b_rtc {
	void __iomem *base;
	struct rtc_device *rtc;
};

static void rv1126b_rtc_write(struct rv1126b_rtc *priv, u32 reg, u8 val)
{
	writel(RV1126B_RTC_WRITE_KEY | val, priv->base + reg);
}

static u8 rv1126b_rtc_read(struct rv1126b_rtc *priv, u32 reg)
{
	return readl(priv->base + reg);
}

static void rv1126b_rtc_set_bits(struct rv1126b_rtc *priv, u32 reg, u8 bits)
{
	rv1126b_rtc_write(priv, reg, rv1126b_rtc_read(priv, reg) | bits);
}

static void rv1126b_rtc_clear_status(struct rv1126b_rtc *priv)
{
	rv1126b_rtc_write(priv, RV1126B_RTC_STATUS0, RV1126B_RTC_STATUS0_ALL);
	rv1126b_rtc_write(priv, RV1126B_RTC_STATUS0, 0);
}

static void rv1126b_rtc_read_fields(struct rv1126b_rtc *priv, u32 reg,
				    u8 *fields, unsigned int num)
{
	unsigned int i;

	for (i = 0; i < num; i++)
		fields[i] = rv1126b_rtc_read(priv, reg + i * 4);
}

static void rv1126b_rtc_write_fields(struct rv1126b_rtc *priv, u32 reg,
				     const u8 *fields, unsigned int num)
{
	unsigned int i;

	for (i = 0; i < num; i++)
		rv1126b_rtc_write(priv, reg + i * 4, fields[i]);
}

static void rv1126b_rtc_fields_to_tm(const u8 *fields, struct rtc_time *tm)
{
	tm->tm_sec = bcd2bin(fields[RTC_FIELD_SEC] & 0x7f);
	tm->tm_min = bcd2bin(fields[RTC_FIELD_MIN] & 0x7f);
	tm->tm_hour = bcd2bin(fields[RTC_FIELD_HOUR] & 0x3f);
	tm->tm_mday = bcd2bin(fields[RTC_FIELD_MDAY] & 0x3f);
	tm->tm_mon = bcd2bin(fields[RTC_FIELD_MON] & 0x1f) - 1;
	/* Centuries are counted from the year 2000 */
	tm->tm_year = bcd2bin(fields[RTC_FIELD_CENTURY]) * 100 +
		      bcd2bin(fields[RTC_FIELD_YEAR]) + 100;
}

static void rv1126b_rtc_tm_to_fields(const struct rtc_time *tm, u8 *fields)
{
	fields[RTC_FIELD_SEC] = bin2bcd(tm->tm_sec);
	fields[RTC_FIELD_MIN] = bin2bcd(tm->tm_min);
	fields[RTC_FIELD_HOUR] = bin2bcd(tm->tm_hour);
	fields[RTC_FIELD_MDAY] = bin2bcd(tm->tm_mday);
	fields[RTC_FIELD_MON] = bin2bcd(tm->tm_mon + 1);
	fields[RTC_FIELD_YEAR] = bin2bcd(tm->tm_year % 100);
	fields[RTC_FIELD_CENTURY] = bin2bcd(tm->tm_year / 100 - 1);
}

static int rv1126b_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct rv1126b_rtc *priv = dev_get_drvdata(dev);
	u8 fields[RTC_NUM_TIME_FIELDS], last[RTC_NUM_TIME_FIELDS];
	unsigned int i;

	/* Only set_time starts the RTC, so it stops for good on a power loss */
	if (!(rv1126b_rtc_read(priv, RV1126B_RTC_CTRL) & RV1126B_RTC_CTRL_START))
		return -EINVAL;

	/* The fields aren't latched, retry if they changed between two reads */
	for (i = 1; i <= RV1126B_RTC_MAX_READS; i++) {
		rv1126b_rtc_read_fields(priv, RV1126B_RTC_TIME, fields,
					RTC_NUM_TIME_FIELDS);
		if (i >= RV1126B_RTC_MIN_READS &&
		    !memcmp(fields, last, sizeof(fields))) {
			rv1126b_rtc_fields_to_tm(fields, tm);
			tm->tm_wday = fields[RTC_FIELD_WDAY] & 0x7;
			return 0;
		}
		memcpy(last, fields, sizeof(last));
	}

	return -EIO;
}

static int rv1126b_rtc_wait_running(struct rv1126b_rtc *priv, bool running,
				    unsigned long timeout_us)
{
	u32 val;

	return readl_poll_timeout(priv->base + RV1126B_RTC_STATUS1, val,
				  !!(val & RV1126B_RTC_STATUS1_RUNNING) == running,
				  100, timeout_us);
}

static int rv1126b_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct rv1126b_rtc *priv = dev_get_drvdata(dev);
	u8 fields[RTC_NUM_TIME_FIELDS];
	int ret;

	rv1126b_rtc_tm_to_fields(tm, fields);
	fields[RTC_FIELD_WDAY] = tm->tm_wday;

	rv1126b_rtc_write(priv, RV1126B_RTC_CTRL,
			  rv1126b_rtc_read(priv, RV1126B_RTC_CTRL) &
			  ~RV1126B_RTC_CTRL_START);
	ret = rv1126b_rtc_wait_running(priv, false, 10 * USEC_PER_MSEC);
	if (ret) {
		dev_err(dev, "the RTC doesn't stop\n");
		return ret;
	}

	rv1126b_rtc_write_fields(priv, RV1126B_RTC_TIME, fields,
				 RTC_NUM_TIME_FIELDS);

	rv1126b_rtc_set_bits(priv, RV1126B_RTC_CTRL,
			     RV1126B_RTC_CTRL_START | RV1126B_RTC_CTRL_READSEL);
	/* A crystal needs up to a second to start after a power loss */
	ret = rv1126b_rtc_wait_running(priv, true, 2 * USEC_PER_SEC);
	if (ret) {
		dev_err(dev, "the RTC doesn't start, is there a crystal?\n");
		/* Don't let read_time() return a time that stands still */
		rv1126b_rtc_write(priv, RV1126B_RTC_CTRL,
				  RV1126B_RTC_CTRL_READSEL);
	}

	return ret;
}

static int rv1126b_rtc_alarm_irq_enable(struct device *dev,
					unsigned int enabled)
{
	struct rv1126b_rtc *priv = dev_get_drvdata(dev);

	if (enabled) {
		rv1126b_rtc_clear_status(priv);
		rv1126b_rtc_write(priv, RV1126B_RTC_INT0_EN,
				  RV1126B_RTC_INT0_ALARM_ALL);
	} else {
		rv1126b_rtc_write(priv, RV1126B_RTC_INT0_EN, 0);
	}

	return 0;
}

static int rv1126b_rtc_read_alarm(struct device *dev, struct rtc_wkalrm *alarm)
{
	struct rv1126b_rtc *priv = dev_get_drvdata(dev);
	u8 fields[RTC_NUM_ALARM_FIELDS];

	rv1126b_rtc_read_fields(priv, RV1126B_RTC_ALARM, fields,
				RTC_NUM_ALARM_FIELDS);
	rv1126b_rtc_fields_to_tm(fields, &alarm->time);

	alarm->enabled = !!(rv1126b_rtc_read(priv, RV1126B_RTC_INT0_EN) &
			    RV1126B_RTC_INT0_ALARM_EN);
	alarm->pending = !!(rv1126b_rtc_read(priv, RV1126B_RTC_STATUS0) &
			    RV1126B_RTC_STATUS0_ALARM);

	return 0;
}

static int rv1126b_rtc_set_alarm(struct device *dev, struct rtc_wkalrm *alarm)
{
	struct rv1126b_rtc *priv = dev_get_drvdata(dev);
	u8 fields[RTC_NUM_ALARM_FIELDS];

	rv1126b_rtc_alarm_irq_enable(dev, 0);

	rv1126b_rtc_tm_to_fields(&alarm->time, fields);
	rv1126b_rtc_write_fields(priv, RV1126B_RTC_ALARM, fields,
				 RTC_NUM_ALARM_FIELDS);

	if (alarm->enabled)
		rv1126b_rtc_alarm_irq_enable(dev, 1);

	return 0;
}

static const struct rtc_class_ops rv1126b_rtc_ops = {
	.read_time = rv1126b_rtc_read_time,
	.set_time = rv1126b_rtc_set_time,
	.read_alarm = rv1126b_rtc_read_alarm,
	.set_alarm = rv1126b_rtc_set_alarm,
	.alarm_irq_enable = rv1126b_rtc_alarm_irq_enable,
};

static irqreturn_t rv1126b_rtc_irq(int irq, void *data)
{
	struct rv1126b_rtc *priv = data;
	u8 status;

	rtc_lock(priv->rtc);
	status = rv1126b_rtc_read(priv, RV1126B_RTC_STATUS0);
	if (status)
		rv1126b_rtc_clear_status(priv);
	rtc_unlock(priv->rtc);

	if (!status)
		return IRQ_NONE;

	if (status & RV1126B_RTC_STATUS0_ALARM)
		rtc_update_irq(priv->rtc, 1, RTC_IRQF | RTC_AF);

	return IRQ_HANDLED;
}

static void rv1126b_rtc_init(struct rv1126b_rtc *priv)
{
	/* All of this keeps its value while the RTC is on battery */
	rv1126b_rtc_set_bits(priv, RV1126B_RTC_LDO_CTRL,
			     RV1126B_RTC_POR_SEL1 | RV1126B_RTC_CLK_32K_EN);
	rv1126b_rtc_set_bits(priv, RV1126B_RTC_XO_TRIM0, RV1126B_RTC_XO_EN);
	rv1126b_rtc_set_bits(priv, RV1126B_RTC_ANALOG_EN, RV1126B_RTC_CLK_OUT_EN);
	rv1126b_rtc_set_bits(priv, RV1126B_RTC_XO_TRIM1, RV1126B_RTC_XO_CUR_SEL);
}

static int rv1126b_rtc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct rv1126b_rtc *priv;
	struct regmap *grf;
	struct clk *clk;
	int irq, ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	platform_set_drvdata(pdev, priv);

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	grf = syscon_regmap_lookup_by_phandle(dev->of_node, "rockchip,grf");
	if (IS_ERR(grf))
		return dev_err_probe(dev, PTR_ERR(grf), "failed to get the GRF\n");

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get the clock\n");

	ret = regmap_write(grf, RV1126B_GRF_PMU_SOC_CON0,
			   FIELD_PREP_WM16(RV1126B_GRF_RTC_CONNECT, 1));
	if (ret)
		return dev_err_probe(dev, ret, "failed to connect the RTC\n");

	rv1126b_rtc_init(priv);

	priv->rtc = devm_rtc_allocate_device(dev);
	if (IS_ERR(priv->rtc))
		return PTR_ERR(priv->rtc);

	priv->rtc->ops = &rv1126b_rtc_ops;
	priv->rtc->range_min = RTC_TIMESTAMP_BEGIN_2000;
	priv->rtc->range_max = RTC_TIMESTAMP_END_2099;

	ret = devm_request_threaded_irq(dev, irq, NULL, rv1126b_rtc_irq,
					IRQF_ONESHOT, dev_name(dev), priv);
	if (ret)
		return ret;

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;

	ret = devm_pm_set_wake_irq(dev, irq);
	if (ret)
		return dev_err_probe(dev, ret, "failed to set the wake IRQ\n");

	return devm_rtc_register_device(priv->rtc);
}

static const struct of_device_id rv1126b_rtc_of_match[] = {
	{ .compatible = "rockchip,rv1126b-rtc" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, rv1126b_rtc_of_match);

static struct platform_driver rv1126b_rtc_driver = {
	.probe = rv1126b_rtc_probe,
	.driver = {
		.name = "rtc-rv1126b",
		.of_match_table = rv1126b_rtc_of_match,
	},
};
module_platform_driver(rv1126b_rtc_driver);

MODULE_DESCRIPTION("Rockchip RV1126B RTC driver");
MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_LICENSE("GPL");
