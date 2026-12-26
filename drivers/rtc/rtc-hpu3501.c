// SPDX-License-Identifier: GPL-2.0-only
/*
 * RTC driver for the D-Robotics HPU3501 PMIC
 *
 * The calendar is kept in BCD, with a two digit year, and is only written
 * while the RTC is held in its initialization mode. The alarm matches the
 * day of the month, the hour, the minute and the second.
 */

#include <linux/bcd.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeirq.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/rtc.h>

#define HPU3501_RTC_CTRL		0x30
#define HPU3501_RTC_INIT		BIT(0)
#define HPU3501_RTC_ALARM_OPSEL		BIT(1)
#define HPU3501_RTC_ALARM_EN		BIT(2)
#define HPU3501_RTC_ALARM_FLAG		BIT(5)
#define HPU3501_RTC_INIT_ALLOW		BIT(6)

/* Year, month, day, hours, minutes and seconds */
#define HPU3501_RTC_TIME		0x31
/* Day, hours, minutes and seconds */
#define HPU3501_RTC_ALARM		0x37

struct hpu3501_rtc {
	struct regmap *regmap;
	struct rtc_device *rtc;
};

static int hpu3501_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct hpu3501_rtc *hpu = dev_get_drvdata(dev);
	u8 buf[6];
	int ret;

	ret = regmap_bulk_read(hpu->regmap, HPU3501_RTC_TIME, buf, sizeof(buf));
	if (ret)
		return ret;

	tm->tm_year = bcd2bin(buf[0]) + 100;
	tm->tm_mon = bcd2bin(buf[1] & 0x1f) - 1;
	tm->tm_mday = bcd2bin(buf[2] & 0x3f);
	tm->tm_hour = bcd2bin(buf[3] & 0x3f);
	tm->tm_min = bcd2bin(buf[4] & 0x7f);
	tm->tm_sec = bcd2bin(buf[5] & 0x7f);

	return 0;
}

static int hpu3501_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct hpu3501_rtc *hpu = dev_get_drvdata(dev);
	unsigned int val;
	u8 buf[6];
	int ret;

	buf[0] = bin2bcd(tm->tm_year - 100);
	buf[1] = bin2bcd(tm->tm_mon + 1);
	buf[2] = bin2bcd(tm->tm_mday);
	buf[3] = bin2bcd(tm->tm_hour);
	buf[4] = bin2bcd(tm->tm_min);
	buf[5] = bin2bcd(tm->tm_sec);

	ret = regmap_set_bits(hpu->regmap, HPU3501_RTC_CTRL, HPU3501_RTC_INIT);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(hpu->regmap, HPU3501_RTC_CTRL, val,
				       val & HPU3501_RTC_INIT_ALLOW, 1, 100);
	if (!ret)
		ret = regmap_bulk_write(hpu->regmap, HPU3501_RTC_TIME, buf,
					sizeof(buf));

	val = regmap_clear_bits(hpu->regmap, HPU3501_RTC_CTRL, HPU3501_RTC_INIT);
	if (ret || val)
		return ret ?: val;

	/* The new time can only be read back after a second */
	msleep(1000);

	return 0;
}

static int hpu3501_rtc_read_alarm(struct device *dev, struct rtc_wkalrm *alrm)
{
	struct hpu3501_rtc *hpu = dev_get_drvdata(dev);
	unsigned int ctrl;
	u8 buf[4];
	int ret;

	ret = regmap_bulk_read(hpu->regmap, HPU3501_RTC_ALARM, buf, sizeof(buf));
	if (ret)
		return ret;

	ret = regmap_read(hpu->regmap, HPU3501_RTC_CTRL, &ctrl);
	if (ret)
		return ret;

	alrm->time.tm_mday = bcd2bin(buf[0] & 0x3f);
	alrm->time.tm_hour = bcd2bin(buf[1] & 0x3f);
	alrm->time.tm_min = bcd2bin(buf[2] & 0x7f);
	alrm->time.tm_sec = bcd2bin(buf[3] & 0x7f);
	alrm->enabled = !!(ctrl & HPU3501_RTC_ALARM_EN);
	alrm->pending = !!(ctrl & HPU3501_RTC_ALARM_FLAG);

	return 0;
}

static int hpu3501_rtc_alarm_irq_enable(struct device *dev,
					unsigned int enabled)
{
	struct hpu3501_rtc *hpu = dev_get_drvdata(dev);

	return regmap_assign_bits(hpu->regmap, HPU3501_RTC_CTRL,
				  HPU3501_RTC_ALARM_EN, enabled);
}

static int hpu3501_rtc_set_alarm(struct device *dev, struct rtc_wkalrm *alrm)
{
	struct hpu3501_rtc *hpu = dev_get_drvdata(dev);
	struct rtc_time now;
	u8 buf[4];
	int ret;

	ret = hpu3501_rtc_read_time(dev, &now);
	if (ret)
		return ret;

	/* The alarm does not match the month, so it must be less than a month away */
	if (rtc_tm_to_time64(&alrm->time) - rtc_tm_to_time64(&now) >=
	    28 * 24 * 3600)
		return -ERANGE;

	ret = hpu3501_rtc_alarm_irq_enable(dev, 0);
	if (ret)
		return ret;

	buf[0] = bin2bcd(alrm->time.tm_mday);
	buf[1] = bin2bcd(alrm->time.tm_hour);
	buf[2] = bin2bcd(alrm->time.tm_min);
	buf[3] = bin2bcd(alrm->time.tm_sec);

	ret = regmap_bulk_write(hpu->regmap, HPU3501_RTC_ALARM, buf, sizeof(buf));
	if (ret)
		return ret;

	return hpu3501_rtc_alarm_irq_enable(dev, alrm->enabled);
}

static const struct rtc_class_ops hpu3501_rtc_ops = {
	.read_time = hpu3501_rtc_read_time,
	.set_time = hpu3501_rtc_set_time,
	.read_alarm = hpu3501_rtc_read_alarm,
	.set_alarm = hpu3501_rtc_set_alarm,
	.alarm_irq_enable = hpu3501_rtc_alarm_irq_enable,
};

static irqreturn_t hpu3501_rtc_irq(int irq, void *data)
{
	struct hpu3501_rtc *hpu = data;
	unsigned int ctrl;

	if (regmap_read(hpu->regmap, HPU3501_RTC_CTRL, &ctrl) ||
	    !(ctrl & HPU3501_RTC_ALARM_FLAG))
		return IRQ_NONE;

	/* The flag is cleared by writing it */
	regmap_set_bits(hpu->regmap, HPU3501_RTC_CTRL, HPU3501_RTC_ALARM_FLAG);
	rtc_update_irq(hpu->rtc, 1, RTC_IRQF | RTC_AF);

	return IRQ_HANDLED;
}

static int hpu3501_rtc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct fwnode_handle *fwnode = dev_fwnode(dev->parent);
	struct hpu3501_rtc *hpu;
	int irq, ret;

	hpu = devm_kzalloc(dev, sizeof(*hpu), GFP_KERNEL);
	if (!hpu)
		return -ENOMEM;
	dev_set_drvdata(dev, hpu);

	hpu->regmap = dev_get_regmap(dev->parent, NULL);
	if (!hpu->regmap)
		return dev_err_probe(dev, -ENODEV, "failed to get the regmap\n");

	hpu->rtc = devm_rtc_allocate_device(dev);
	if (IS_ERR(hpu->rtc))
		return PTR_ERR(hpu->rtc);

	hpu->rtc->ops = &hpu3501_rtc_ops;
	hpu->rtc->range_min = RTC_TIMESTAMP_BEGIN_2000;
	hpu->rtc->range_max = RTC_TIMESTAMP_END_2099;
	clear_bit(RTC_FEATURE_UPDATE_INTERRUPT, hpu->rtc->features);

	irq = fwnode_irq_get(fwnode, 0);
	if (irq == -EPROBE_DEFER)
		return irq;

	if (irq > 0) {
		/* Drive the alarm on the interrupt output */
		ret = regmap_clear_bits(hpu->regmap, HPU3501_RTC_CTRL,
					HPU3501_RTC_ALARM_OPSEL);
		if (ret)
			return ret;

		ret = devm_request_threaded_irq(dev, irq, NULL, hpu3501_rtc_irq,
						IRQF_ONESHOT, dev_name(dev), hpu);
		if (ret)
			return dev_err_probe(dev, ret, "failed to request the IRQ\n");

		if (fwnode_property_read_bool(fwnode, "wakeup-source")) {
			device_init_wakeup(dev, true);
			ret = devm_pm_set_wake_irq(dev, irq);
			if (ret)
				return ret;
		}
	} else {
		clear_bit(RTC_FEATURE_ALARM, hpu->rtc->features);
	}

	return devm_rtc_register_device(hpu->rtc);
}

static struct platform_driver hpu3501_rtc_driver = {
	.driver = {
		.name = "hpu3501-rtc",
	},
	.probe = hpu3501_rtc_probe,
};
module_platform_driver(hpu3501_rtc_driver);

MODULE_DESCRIPTION("D-Robotics HPU3501 RTC driver");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:hpu3501-rtc");
