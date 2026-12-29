// SPDX-License-Identifier: GPL-2.0
/*
 * PWM driver for the Rockchip PWM controllers with a version register,
 * as found in the RV1126B
 *
 * Limitations:
 * - Only the continuous mode is supported. One-shot mode, capture, the
 *   counter, the frequency meter, the wave generator and the infrared
 *   transmitter are not.
 * - A new period, duty cycle or polarity is taken over at the end of the
 *   running period.
 * - When disabled the output goes to its inactive level at the end of the
 *   running period.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/hw_bitfield.h>
#include <linux/io.h>
#include <linux/limits.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pwm.h>
#include <linux/time64.h>

/* The upper half of these registers is the write mask of the lower half */
#define PWM_V4_ENABLE			0x04
#define PWM_V4_ENABLE_CLK_EN		BIT(0)
#define PWM_V4_ENABLE_PWM_EN		BIT(1)
#define PWM_V4_ENABLE_CTRL_UPDATE	BIT(2)
#define PWM_V4_CLK_CTRL			0x08
#define PWM_V4_CLK_CTRL_PRESCALE	GENMASK(2, 0)
#define PWM_V4_CLK_CTRL_SCALE		GENMASK(12, 4)
#define PWM_V4_CLK_CTRL_SRC		GENMASK(14, 13)
#define PWM_V4_CLK_CTRL_SRC_PWM		0
#define PWM_V4_CTRL			0x0c
#define PWM_V4_CTRL_MODE		GENMASK(1, 0)
#define PWM_V4_CTRL_MODE_CONTINUOUS	1
#define PWM_V4_CTRL_DUTY_POSITIVE	BIT(2)
#define PWM_V4_CTRL_INACTIVE_POSITIVE	BIT(3)
#define PWM_V4_CTRL_ALIGNED_INVALID	BIT(5)

/* Period, duty cycle and offset in cycles of the counter clock */
#define PWM_V4_PERIOD			0x10
#define PWM_V4_DUTY			0x14
#define PWM_V4_OFFSET			0x18
#define PWM_V4_RPT			0x1c

struct rockchip_pwm_v4 {
	void __iomem *base;
	struct clk *clk;
	unsigned long clk_rate;
};

static bool rockchip_pwm_v4_is_enabled(struct rockchip_pwm_v4 *pc)
{
	return readl(pc->base + PWM_V4_ENABLE) & PWM_V4_ENABLE_PWM_EN;
}

static void rockchip_pwm_v4_disable(struct rockchip_pwm_v4 *pc)
{
	u64 period_us;

	writel(FIELD_PREP_WM16(PWM_V4_ENABLE_PWM_EN, 0) |
	       FIELD_PREP_WM16(PWM_V4_ENABLE_CLK_EN, 0),
	       pc->base + PWM_V4_ENABLE);

	/*
	 * The output only goes to its inactive level at the end of the
	 * running period, so the counter clock has to stay on until then.
	 */
	period_us = DIV64_U64_ROUND_UP((u64)readl(pc->base + PWM_V4_PERIOD) *
				       USEC_PER_SEC, pc->clk_rate);
	fsleep(period_us);

	clk_disable(pc->clk);
}

static int rockchip_pwm_v4_apply(struct pwm_chip *chip, struct pwm_device *pwm,
				 const struct pwm_state *state)
{
	struct rockchip_pwm_v4 *pc = pwmchip_get_drvdata(chip);
	bool enabled = rockchip_pwm_v4_is_enabled(pc);
	u64 period, duty;
	u32 ctrl;
	int ret;

	if (!state->enabled) {
		if (enabled)
			rockchip_pwm_v4_disable(pc);
		return 0;
	}

	period = mul_u64_u64_div_u64(pc->clk_rate, state->period, NSEC_PER_SEC);
	if (!period)
		return -EINVAL;
	period = min(period, U32_MAX);

	duty = mul_u64_u64_div_u64(pc->clk_rate, state->duty_cycle,
				   NSEC_PER_SEC);
	duty = min(duty, period);

	ctrl = FIELD_PREP_WM16(PWM_V4_CTRL_MODE, PWM_V4_CTRL_MODE_CONTINUOUS) |
	       FIELD_PREP_WM16(PWM_V4_CTRL_ALIGNED_INVALID, 0);
	if (state->polarity == PWM_POLARITY_INVERSED)
		ctrl |= FIELD_PREP_WM16(PWM_V4_CTRL_DUTY_POSITIVE, 0) |
			FIELD_PREP_WM16(PWM_V4_CTRL_INACTIVE_POSITIVE, 1);
	else
		ctrl |= FIELD_PREP_WM16(PWM_V4_CTRL_DUTY_POSITIVE, 1) |
			FIELD_PREP_WM16(PWM_V4_CTRL_INACTIVE_POSITIVE, 0);

	if (!enabled) {
		ret = clk_enable(pc->clk);
		if (ret)
			return ret;

		/* Run the counter from the "pwm" clock, undivided */
		writel(FIELD_PREP_WM16(PWM_V4_CLK_CTRL_PRESCALE, 0) |
		       FIELD_PREP_WM16(PWM_V4_CLK_CTRL_SCALE, 0) |
		       FIELD_PREP_WM16(PWM_V4_CLK_CTRL_SRC,
				       PWM_V4_CLK_CTRL_SRC_PWM),
		       pc->base + PWM_V4_CLK_CTRL);
	}

	writel(period, pc->base + PWM_V4_PERIOD);
	writel(duty, pc->base + PWM_V4_DUTY);
	writel(ctrl, pc->base + PWM_V4_CTRL);
	writel(0, pc->base + PWM_V4_OFFSET);
	writel(0, pc->base + PWM_V4_RPT);
	writel(FIELD_PREP_WM16(PWM_V4_ENABLE_CTRL_UPDATE, 1),
	       pc->base + PWM_V4_ENABLE);

	if (!enabled)
		writel(FIELD_PREP_WM16(PWM_V4_ENABLE_PWM_EN, 1) |
		       FIELD_PREP_WM16(PWM_V4_ENABLE_CLK_EN, 1),
		       pc->base + PWM_V4_ENABLE);

	return 0;
}

static int rockchip_pwm_v4_get_state(struct pwm_chip *chip,
				     struct pwm_device *pwm,
				     struct pwm_state *state)
{
	struct rockchip_pwm_v4 *pc = pwmchip_get_drvdata(chip);
	u32 clk_ctrl, ctrl, scale;
	u64 div;

	state->enabled = rockchip_pwm_v4_is_enabled(pc);

	/* The boot code may have left a divided counter clock */
	clk_ctrl = readl(pc->base + PWM_V4_CLK_CTRL);
	scale = FIELD_GET(PWM_V4_CLK_CTRL_SCALE, clk_ctrl);
	div = (u64)NSEC_PER_SEC * (scale ? 2 * scale : 1);

	state->period = DIV64_U64_ROUND_UP(readl(pc->base + PWM_V4_PERIOD) * div,
					   pc->clk_rate);
	state->duty_cycle = DIV64_U64_ROUND_UP(readl(pc->base + PWM_V4_DUTY) * div,
					       pc->clk_rate);

	ctrl = readl(pc->base + PWM_V4_CTRL);
	if (ctrl & PWM_V4_CTRL_DUTY_POSITIVE)
		state->polarity = PWM_POLARITY_NORMAL;
	else
		state->polarity = PWM_POLARITY_INVERSED;

	return 0;
}

static const struct pwm_ops rockchip_pwm_v4_ops = {
	.apply = rockchip_pwm_v4_apply,
	.get_state = rockchip_pwm_v4_get_state,
};

static int rockchip_pwm_v4_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct rockchip_pwm_v4 *pc;
	struct pwm_chip *chip;
	struct clk *pclk;
	int ret;

	chip = devm_pwmchip_alloc(dev, 1, sizeof(*pc));
	if (IS_ERR(chip))
		return PTR_ERR(chip);
	pc = pwmchip_get_drvdata(chip);

	pc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(pc->base))
		return PTR_ERR(pc->base);

	pclk = devm_clk_get_enabled(dev, "pclk");
	if (IS_ERR(pclk))
		return dev_err_probe(dev, PTR_ERR(pclk),
				     "failed to get the bus clock\n");

	pc->clk = devm_clk_get_prepared(dev, "pwm");
	if (IS_ERR(pc->clk))
		return dev_err_probe(dev, PTR_ERR(pc->clk),
				     "failed to get the counter clock\n");

	ret = devm_clk_rate_exclusive_get(dev, pc->clk);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to lock the counter clock rate\n");

	pc->clk_rate = clk_get_rate(pc->clk);
	if (!pc->clk_rate)
		return dev_err_probe(dev, -EINVAL,
				     "the counter clock has no rate\n");

	/* Keep an output running that the boot code has started */
	if (rockchip_pwm_v4_is_enabled(pc)) {
		ret = clk_enable(pc->clk);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to enable the counter clock\n");
	}

	chip->ops = &rockchip_pwm_v4_ops;
	platform_set_drvdata(pdev, chip);

	ret = pwmchip_add(chip);
	if (ret) {
		if (rockchip_pwm_v4_is_enabled(pc))
			clk_disable(pc->clk);
		return dev_err_probe(dev, ret, "failed to add the PWM chip\n");
	}

	return 0;
}

static void rockchip_pwm_v4_remove(struct platform_device *pdev)
{
	struct pwm_chip *chip = platform_get_drvdata(pdev);
	struct rockchip_pwm_v4 *pc = pwmchip_get_drvdata(chip);

	pwmchip_remove(chip);

	/* Balance the enable of a still running output */
	if (rockchip_pwm_v4_is_enabled(pc))
		clk_disable(pc->clk);
}

static const struct of_device_id rockchip_pwm_v4_of_match[] = {
	{ .compatible = "rockchip,rv1126b-pwm" },
	{ }
};
MODULE_DEVICE_TABLE(of, rockchip_pwm_v4_of_match);

static struct platform_driver rockchip_pwm_v4_driver = {
	.probe = rockchip_pwm_v4_probe,
	.remove = rockchip_pwm_v4_remove,
	.driver = {
		.name = "rockchip-pwm-v4",
		.of_match_table = rockchip_pwm_v4_of_match,
	},
};
module_platform_driver(rockchip_pwm_v4_driver);

MODULE_DESCRIPTION("Rockchip PWM driver for the controllers with a version register");
MODULE_LICENSE("GPL");
