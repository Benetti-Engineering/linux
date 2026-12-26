// SPDX-License-Identifier: GPL-2.0
/*
 * Bouffalo Lab BL808 PWM driver
 *
 * Limitations:
 * - The four channels of each group share the period, so it can only be changed
 *   while no other channel of the group is enabled.
 * - Changing the period restarts the counter of the group, so the running
 *   period is not completed. It's not documented when a new duty cycle takes
 *   effect.
 * - When disabled, the output goes to the inactive level immediately.
 * - Each channel also has a complementary output, that is not supported.
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pwm.h>
#include <linux/reset.h>
#include <linux/time64.h>

#define BL808_PWM_GROUP(n)		(0x40 + (n) * 0x40)
#define BL808_PWM_CONFIG0		0x00
#define  BL808_PWM_CLK_SEL		GENMASK(31, 30)
#define   BL808_PWM_CLK_SEL_XCLK	0
#define  BL808_PWM_STS_STOP		BIT(29)
#define  BL808_PWM_STOP_MODE_GRACEFUL	BIT(28)
#define  BL808_PWM_STOP_EN		BIT(27)
#define  BL808_PWM_CLK_DIV		GENMASK(15, 0)
#define BL808_PWM_CONFIG1		0x04
#define  BL808_PWM_PPL(ch)		BIT(16 + (ch) * 2)
#define  BL808_PWM_PSI(ch)		BIT(1 + (ch) * 4)
#define  BL808_PWM_PEN(ch)		BIT((ch) * 4)
#define  BL808_PWM_PEN_ALL		0x1111
#define BL808_PWM_PERIOD		0x08
#define  BL808_PWM_PERIOD_PERIOD	GENMASK(15, 0)
#define BL808_PWM_THRE(ch)		(0x10 + (ch) * 4)
#define  BL808_PWM_THRE_H		GENMASK(31, 16)
#define  BL808_PWM_THRE_L		GENMASK(15, 0)

#define BL808_PWM_NR_GROUPS		2
#define BL808_PWM_CHANNELS		4
#define BL808_PWM_MAX			0xffff
#define BL808_PWM_STOP_TIMEOUT_US	10000

struct bl808_pwm {
	void __iomem *base;
	unsigned long rate;
};

static void __iomem *bl808_pwm_group(struct bl808_pwm *priv,
				     struct pwm_device *pwm)
{
	return priv->base + BL808_PWM_GROUP(pwm->hwpwm / BL808_PWM_CHANNELS);
}

static int bl808_pwm_stop(void __iomem *group)
{
	u32 val = readl(group + BL808_PWM_CONFIG0);

	/* Don't wait for the end of the period, as it can be of minutes */
	val &= ~BL808_PWM_STOP_MODE_GRACEFUL;
	writel(val | BL808_PWM_STOP_EN, group + BL808_PWM_CONFIG0);

	return readl_poll_timeout(group + BL808_PWM_CONFIG0, val,
				  val & BL808_PWM_STS_STOP, 1,
				  BL808_PWM_STOP_TIMEOUT_US);
}

static int bl808_pwm_set_period(void __iomem *group, u32 div, u32 period)
{
	u32 val;
	int ret;

	ret = bl808_pwm_stop(group);
	if (ret)
		return ret;

	val = readl(group + BL808_PWM_CONFIG0);
	val &= ~(BL808_PWM_CLK_SEL | BL808_PWM_CLK_DIV);
	val |= FIELD_PREP(BL808_PWM_CLK_SEL, BL808_PWM_CLK_SEL_XCLK) |
	       FIELD_PREP(BL808_PWM_CLK_DIV, div);
	writel(val, group + BL808_PWM_CONFIG0);
	writel(FIELD_PREP(BL808_PWM_PERIOD_PERIOD, period),
	       group + BL808_PWM_PERIOD);

	return 0;
}

static int bl808_pwm_disable(void __iomem *group, unsigned int ch)
{
	u32 val = readl(group + BL808_PWM_CONFIG1);

	/* The idle state is relative to the polarity */
	val &= ~(BL808_PWM_PEN(ch) | BL808_PWM_PSI(ch));
	writel(val, group + BL808_PWM_CONFIG1);

	return val & BL808_PWM_PEN_ALL ? 0 : bl808_pwm_stop(group);
}

static int bl808_pwm_apply(struct pwm_chip *chip, struct pwm_device *pwm,
			   const struct pwm_state *state)
{
	struct bl808_pwm *priv = pwmchip_get_drvdata(chip);
	void __iomem *group = bl808_pwm_group(priv, pwm);
	unsigned int ch = pwm->hwpwm % BL808_PWM_CHANNELS;
	u32 config0, config1, div, period, duty;
	u64 ticks;
	int ret;

	if (!state->enabled)
		return bl808_pwm_disable(group, ch);

	/* The rate is below 1 GHz, so this can't overflow */
	ticks = mul_u64_u64_div_u64(state->period, priv->rate, NSEC_PER_SEC);
	if (!ticks)
		return -EINVAL;
	ticks = min_t(u64, ticks, (u64)BL808_PWM_MAX * BL808_PWM_MAX);

	div = DIV_ROUND_UP_ULL(ticks, BL808_PWM_MAX);
	period = div_u64(ticks, div);

	ticks = mul_u64_u64_div_u64(state->duty_cycle, priv->rate,
				    (u64)NSEC_PER_SEC * div);
	duty = min_t(u64, ticks, period);

	config0 = readl(group + BL808_PWM_CONFIG0);
	config1 = readl(group + BL808_PWM_CONFIG1);

	if ((config0 & BL808_PWM_STOP_EN) ||
	    FIELD_GET(BL808_PWM_CLK_SEL, config0) != BL808_PWM_CLK_SEL_XCLK ||
	    FIELD_GET(BL808_PWM_CLK_DIV, config0) != div ||
	    readl(group + BL808_PWM_PERIOD) != period) {
		if (config1 & BL808_PWM_PEN_ALL & ~BL808_PWM_PEN(ch))
			return -EBUSY;

		ret = bl808_pwm_set_period(group, div, period);
		if (ret)
			return ret;
	}

	writel(FIELD_PREP(BL808_PWM_THRE_H, duty), group + BL808_PWM_THRE(ch));

	if (state->polarity == PWM_POLARITY_NORMAL)
		config1 |= BL808_PWM_PPL(ch);
	else
		config1 &= ~BL808_PWM_PPL(ch);
	config1 |= BL808_PWM_PEN(ch);
	writel(config1, group + BL808_PWM_CONFIG1);

	config0 = readl(group + BL808_PWM_CONFIG0);
	if (config0 & BL808_PWM_STOP_EN)
		writel(config0 & ~BL808_PWM_STOP_EN, group + BL808_PWM_CONFIG0);

	return 0;
}

static int bl808_pwm_get_state(struct pwm_chip *chip, struct pwm_device *pwm,
			       struct pwm_state *state)
{
	struct bl808_pwm *priv = pwmchip_get_drvdata(chip);
	void __iomem *group = bl808_pwm_group(priv, pwm);
	unsigned int ch = pwm->hwpwm % BL808_PWM_CHANNELS;
	u32 config0 = readl(group + BL808_PWM_CONFIG0);
	u32 config1 = readl(group + BL808_PWM_CONFIG1);
	u32 thre = readl(group + BL808_PWM_THRE(ch));
	u32 div, period, high, low;

	/* Zero and one are the same */
	div = max(FIELD_GET(BL808_PWM_CLK_DIV, config0), 1);
	period = FIELD_GET(BL808_PWM_PERIOD_PERIOD,
			   readl(group + BL808_PWM_PERIOD));
	high = min(FIELD_GET(BL808_PWM_THRE_H, thre), period);
	low = FIELD_GET(BL808_PWM_THRE_L, thre);

	state->enabled = (config1 & BL808_PWM_PEN(ch)) && period &&
			 !(config0 & BL808_PWM_STOP_EN) &&
			 FIELD_GET(BL808_PWM_CLK_SEL, config0) ==
			 BL808_PWM_CLK_SEL_XCLK;
	state->polarity = config1 & BL808_PWM_PPL(ch) ? PWM_POLARITY_NORMAL :
							PWM_POLARITY_INVERSED;
	state->period = DIV_ROUND_UP_ULL((u64)period * div * NSEC_PER_SEC,
					 priv->rate);
	state->duty_cycle = high > low ?
			    DIV_ROUND_UP_ULL((u64)(high - low) * div *
					     NSEC_PER_SEC, priv->rate) : 0;

	return 0;
}

static const struct pwm_ops bl808_pwm_ops = {
	.apply		= bl808_pwm_apply,
	.get_state	= bl808_pwm_get_state,
};

static int bl808_pwm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct bl808_pwm *priv;
	struct pwm_chip *chip;
	struct clk *clk;
	int ret;

	chip = devm_pwmchip_alloc(dev, BL808_PWM_NR_GROUPS * BL808_PWM_CHANNELS,
				  sizeof(*priv));
	if (IS_ERR(chip))
		return PTR_ERR(chip);
	priv = pwmchip_get_drvdata(chip);

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	clk = devm_clk_get_enabled(dev, "bus");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get bus clock\n");

	clk = devm_clk_get_enabled(dev, "xtal");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get xtal clock\n");

	priv->rate = clk_get_rate(clk);
	if (!priv->rate || priv->rate > NSEC_PER_SEC)
		return dev_err_probe(dev, -EINVAL, "invalid clock rate\n");

	/* Only deassert it, to keep what the bootloader may have started */
	rst = devm_reset_control_get_exclusive_deasserted(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "failed to get reset\n");

	chip->ops = &bl808_pwm_ops;

	ret = devm_pwmchip_add(dev, chip);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add PWM chip\n");

	return 0;
}

static const struct of_device_id bl808_pwm_of_match[] = {
	{ .compatible = "bflb,bl808-pwm" },
	{ }
};
MODULE_DEVICE_TABLE(of, bl808_pwm_of_match);

static struct platform_driver bl808_pwm_driver = {
	.probe = bl808_pwm_probe,
	.driver = {
		.name = "bl808-pwm",
		.of_match_table = bl808_pwm_of_match,
	},
};
module_platform_driver(bl808_pwm_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Bouffalo Lab BL808 PWM driver");
MODULE_LICENSE("GPL");
