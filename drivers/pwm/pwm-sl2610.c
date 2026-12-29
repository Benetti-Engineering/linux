// SPDX-License-Identifier: GPL-2.0
/*
 * Synaptics SL2610 PWM driver
 *
 * Copyright (C) 2026 Synaptics Incorporated
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 *
 * Author: Jisheng Zhang <jszhang@kernel.org>
 *
 * The block has 12 counters and a mux that routes any of them to each of the 12
 * outputs. The driver always uses counter n for output n.
 *
 * Limitations:
 * - Counters 0 to 2 are 16 bits wide, the others 32 bits.
 * - Only normal polarity, starting at the beginning of the period.
 * - A new waveform is taken over at the end of the running period. Until then
 *   the previous one is read back.
 * - Disabling stops the counter immediately, without completing the period.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/hwspinlock.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pwm.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/time64.h>

#define SL2610_PWM_NUM			12
#define SL2610_PWM_NUM_16BIT		3

/* Counter registers */
#define PWM_CNT(n, reg)			((n) * 0x64 + (reg))
#define PWM_CNT_CLK_CTRL		0x00
#define  PWM_CNT_CLK_CTRL_DIV_SEL	GENMASK(3, 0)
#define PWM_CNT_CTRL			0x04
#define  PWM_CNT_CTRL_AUTO_RELOAD_CC0	BIT(0)
#define  PWM_CNT_CTRL_AUTO_RELOAD_PERIOD BIT(2)
#define  PWM_CNT_CTRL_CC0_MATCH_UP_EN	BIT(4)
#define  PWM_CNT_CTRL_MODE		GENMASK(26, 24)
#define   PWM_CNT_CTRL_MODE_PWM		4
#define  PWM_CNT_CTRL_ENABLED		BIT(31)
#define PWM_CNT_CC0			0x0c
#define PWM_CNT_CC1			0x10
#define PWM_CNT_PERIOD			0x14
#define PWM_CNT_COUNTER			0x18
#define PWM_CNT_PWM_CTRL		0x1c
#define  PWM_CNT_PWM_CTRL_CC0_MATCH	GENMASK(1, 0)
#define  PWM_CNT_PWM_CTRL_OVERFLOW	GENMASK(3, 2)
#define  PWM_CNT_PWM_CTRL_UNDERFLOW	GENMASK(5, 4)
#define  PWM_CNT_PWM_CTRL_CC1_MATCH	GENMASK(7, 6)
#define   PWM_CNT_PWM_CTRL_SET		0
#define   PWM_CNT_PWM_CTRL_CLEAR	1
#define   PWM_CNT_PWM_CTRL_NO_CHANGE	3
#define PWM_CNT_LINE_SEL		0x20
#define  PWM_CNT_LINE_SEL_PWM		0x32
#define PWM_CNT_CC0_BUF			0x24
#define PWM_CNT_PERIOD_BUF		0x2c
#define PWM_CNT_TRIN_CTRL0		0x34
#define  PWM_CNT_TRIN_CTRL0_COUNT_SEL	GENMASK(15, 8)
#define   PWM_CNT_TRIN_CONST_1		1
#define PWM_CNT_TRIN_CTRL1		0x38
#define PWM_CNT_TRIN_EDGE_SEL		0x3c
#define  PWM_CNT_TRIN_EDGE_SEL_NONE	GENMASK(11, 0)
#define PWM_CNT_TROUT_SEL		0x40
#define PWM_CNT_TR_CMD			0x44
#define  PWM_CNT_TR_CMD_SWAP		BIT(0)
#define  PWM_CNT_TR_CMD_START		BIT(4)
#define PWM_CNT_INTR_MASK		0x50
#define  PWM_CNT_INTR_MASK_ALL		GENMASK(2, 0)
#define PWM_CNT_DEADTIME		0x58
#define PWM_CNT_SEMA_CTRL		0x5c

/* Clock divider registers */
#define PWM_DIV_CTL(n)			(0x4b0 + (n) * 0x8)
#define  PWM_DIV_CTL_MASK		GENMASK(23, 0)
#define PWM_DIV_STS(n)			(0x4b4 + (n) * 0x8)
#define  PWM_DIV_STS_EN			BIT(0)
#define PWM_DIV_CMD			0x504
#define  PWM_DIV_CMD_DIV_SEL		GENMASK(3, 0)
#define  PWM_DIV_CMD_PA_DIV_SEL		GENMASK(11, 8)
#define   PWM_DIV_CMD_PA_DIV_NONE	0xf
#define  PWM_DIV_CMD_ENABLE		BIT(31)

/* The last of the six dividers, which are shared with the MCU */
#define SL2610_PWM_DIV			5

/* Output mux, in the system controller */
#define PWM_MUX_REG(out)		((out) / 6 * 4)
#define PWM_MUX_SHIFT(out)		((out) % 6 * 4)
#define PWM_MUX_MASK(out)		(GENMASK(3, 0) << PWM_MUX_SHIFT(out))

#define PWM_HWLOCK_TIMEOUT_MS		500

struct sl2610_pwm {
	void __iomem *base;
	struct regmap *mux;
	unsigned int mux_offset;
	struct hwspinlock *hwlock;
	unsigned long rate;
};

struct sl2610_pwm_waveform {
	u32 period;	/* in clock cycles, 0 if disabled */
	u32 duty;	/* in clock cycles */
};

static struct sl2610_pwm *to_sl2610_pwm(struct pwm_chip *chip)
{
	return pwmchip_get_drvdata(chip);
}

static u32 sl2610_pwm_readl(struct sl2610_pwm *priv, unsigned int n, u32 reg)
{
	return readl(priv->base + PWM_CNT(n, reg));
}

static void sl2610_pwm_writel(struct sl2610_pwm *priv, unsigned int n, u32 reg, u32 val)
{
	writel(val, priv->base + PWM_CNT(n, reg));
}

static u32 sl2610_pwm_max(unsigned int n)
{
	return n < SL2610_PWM_NUM_16BIT ? U16_MAX : U32_MAX;
}

static int sl2610_pwm_request(struct pwm_chip *chip, struct pwm_device *pwm)
{
	struct sl2610_pwm *priv = to_sl2610_pwm(chip);
	unsigned int n = pwm->hwpwm;
	int ret;

	/* The MCU may be changing the routing of other outputs */
	ret = hwspin_lock_timeout_raw(priv->hwlock, PWM_HWLOCK_TIMEOUT_MS);
	if (ret)
		return ret;

	ret = regmap_update_bits(priv->mux, priv->mux_offset + PWM_MUX_REG(n),
				 PWM_MUX_MASK(n), n << PWM_MUX_SHIFT(n));

	hwspin_unlock_raw(priv->hwlock);

	return ret;
}

static int sl2610_pwm_round_waveform_tohw(struct pwm_chip *chip,
					  struct pwm_device *pwm,
					  const struct pwm_waveform *wf,
					  void *_wfhw)
{
	struct sl2610_pwm_waveform *wfhw = _wfhw;
	struct sl2610_pwm *priv = to_sl2610_pwm(chip);
	u64 period, duty;
	int ret = 0;

	if (!wf->period_length_ns) {
		*wfhw = (typeof(*wfhw)){ };
		return 0;
	}

	/*
	 * The rate is at most 1 GHz, so the results are not bigger than the
	 * lengths in ns. A period of max + 1 cycles would fit in the period
	 * register, but not the matching 100% duty cycle in CC0.
	 */
	period = mul_u64_u64_div_u64(wf->period_length_ns, priv->rate, NSEC_PER_SEC);
	period = min(period, sl2610_pwm_max(pwm->hwpwm));
	if (!period) {
		period = 1;
		ret = 1;
	}

	duty = mul_u64_u64_div_u64(wf->duty_length_ns, priv->rate, NSEC_PER_SEC);

	*wfhw = (typeof(*wfhw)){
		.period = period,
		.duty = min(duty, period),
	};

	return ret;
}

static int sl2610_pwm_round_waveform_fromhw(struct pwm_chip *chip,
					    struct pwm_device *pwm,
					    const void *_wfhw,
					    struct pwm_waveform *wf)
{
	const struct sl2610_pwm_waveform *wfhw = _wfhw;
	struct sl2610_pwm *priv = to_sl2610_pwm(chip);

	/* 32 bits times NSEC_PER_SEC does not overflow */
	*wf = (typeof(*wf)){
		.period_length_ns = DIV64_U64_ROUND_UP((u64)wfhw->period * NSEC_PER_SEC,
						       priv->rate),
		.duty_length_ns = DIV64_U64_ROUND_UP((u64)wfhw->duty * NSEC_PER_SEC,
						     priv->rate),
	};

	return 0;
}

static int sl2610_pwm_read_waveform(struct pwm_chip *chip, struct pwm_device *pwm,
				    void *_wfhw)
{
	struct sl2610_pwm_waveform *wfhw = _wfhw;
	struct sl2610_pwm *priv = to_sl2610_pwm(chip);
	unsigned int n = pwm->hwpwm;
	u32 max = sl2610_pwm_max(n);

	*wfhw = (typeof(*wfhw)){ };

	if (!(sl2610_pwm_readl(priv, n, PWM_CNT_CTRL) & PWM_CNT_CTRL_ENABLED))
		return 0;

	/* The firmware may have used the full width of the counter */
	wfhw->period = min(sl2610_pwm_readl(priv, n, PWM_CNT_PERIOD) & max, max - 1) + 1;
	wfhw->duty = min(sl2610_pwm_readl(priv, n, PWM_CNT_CC0) & max, wfhw->period);

	return 0;
}

static void sl2610_pwm_start(struct sl2610_pwm *priv, unsigned int n,
			     const struct sl2610_pwm_waveform *wfhw)
{
	u32 ctrl = FIELD_PREP(PWM_CNT_CTRL_MODE, PWM_CNT_CTRL_MODE_PWM) |
		   PWM_CNT_CTRL_AUTO_RELOAD_CC0 | PWM_CNT_CTRL_AUTO_RELOAD_PERIOD |
		   PWM_CNT_CTRL_CC0_MATCH_UP_EN;

	sl2610_pwm_writel(priv, n, PWM_CNT_CLK_CTRL,
			  FIELD_PREP(PWM_CNT_CLK_CTRL_DIV_SEL, SL2610_PWM_DIV));
	sl2610_pwm_writel(priv, n, PWM_CNT_CTRL, ctrl);

	sl2610_pwm_writel(priv, n, PWM_CNT_PERIOD, wfhw->period - 1);
	sl2610_pwm_writel(priv, n, PWM_CNT_CC0, wfhw->duty);
	sl2610_pwm_writel(priv, n, PWM_CNT_CC1, 0);
	sl2610_pwm_writel(priv, n, PWM_CNT_COUNTER, 0);

	/* Count on every clock cycle and use no other trigger */
	sl2610_pwm_writel(priv, n, PWM_CNT_TRIN_CTRL0,
			  FIELD_PREP(PWM_CNT_TRIN_CTRL0_COUNT_SEL, PWM_CNT_TRIN_CONST_1));
	sl2610_pwm_writel(priv, n, PWM_CNT_TRIN_CTRL1, 0);
	sl2610_pwm_writel(priv, n, PWM_CNT_TRIN_EDGE_SEL, PWM_CNT_TRIN_EDGE_SEL_NONE);
	sl2610_pwm_writel(priv, n, PWM_CNT_TROUT_SEL, 0);
	sl2610_pwm_writel(priv, n, PWM_CNT_SEMA_CTRL, 0);
	sl2610_pwm_writel(priv, n, PWM_CNT_INTR_MASK, PWM_CNT_INTR_MASK_ALL);
	sl2610_pwm_writel(priv, n, PWM_CNT_DEADTIME, 0);

	/* High from the start of the period up to the CC0 match */
	sl2610_pwm_writel(priv, n, PWM_CNT_LINE_SEL, PWM_CNT_LINE_SEL_PWM);
	sl2610_pwm_writel(priv, n, PWM_CNT_PWM_CTRL,
			  FIELD_PREP(PWM_CNT_PWM_CTRL_CC0_MATCH, PWM_CNT_PWM_CTRL_CLEAR) |
			  FIELD_PREP(PWM_CNT_PWM_CTRL_OVERFLOW, PWM_CNT_PWM_CTRL_SET) |
			  FIELD_PREP(PWM_CNT_PWM_CTRL_UNDERFLOW, PWM_CNT_PWM_CTRL_NO_CHANGE) |
			  FIELD_PREP(PWM_CNT_PWM_CTRL_CC1_MATCH, PWM_CNT_PWM_CTRL_NO_CHANGE));

	sl2610_pwm_writel(priv, n, PWM_CNT_CTRL, ctrl | PWM_CNT_CTRL_ENABLED);
	sl2610_pwm_writel(priv, n, PWM_CNT_TR_CMD, PWM_CNT_TR_CMD_START);
}

static int sl2610_pwm_write_waveform(struct pwm_chip *chip, struct pwm_device *pwm,
				     const void *_wfhw)
{
	const struct sl2610_pwm_waveform *wfhw = _wfhw;
	struct sl2610_pwm *priv = to_sl2610_pwm(chip);
	unsigned int n = pwm->hwpwm;
	u32 ctrl = sl2610_pwm_readl(priv, n, PWM_CNT_CTRL);

	if (!wfhw->period) {
		if (ctrl & PWM_CNT_CTRL_ENABLED)
			sl2610_pwm_writel(priv, n, PWM_CNT_CTRL,
					  ctrl & ~PWM_CNT_CTRL_ENABLED);
		return 0;
	}

	if (!(ctrl & PWM_CNT_CTRL_ENABLED)) {
		sl2610_pwm_start(priv, n, wfhw);
		return 0;
	}

	/* Have both values taken over together at the end of the period */
	sl2610_pwm_writel(priv, n, PWM_CNT_PERIOD_BUF, wfhw->period - 1);
	sl2610_pwm_writel(priv, n, PWM_CNT_CC0_BUF, wfhw->duty);
	sl2610_pwm_writel(priv, n, PWM_CNT_TR_CMD, PWM_CNT_TR_CMD_SWAP);

	return 0;
}

static const struct pwm_ops sl2610_pwm_ops = {
	.request = sl2610_pwm_request,
	.sizeof_wfhw = sizeof(struct sl2610_pwm_waveform),
	.round_waveform_tohw = sl2610_pwm_round_waveform_tohw,
	.round_waveform_fromhw = sl2610_pwm_round_waveform_fromhw,
	.read_waveform = sl2610_pwm_read_waveform,
	.write_waveform = sl2610_pwm_write_waveform,
};

/* The counters need a divider: enable ours, dividing by one */
static int sl2610_pwm_enable_divider(struct sl2610_pwm *priv)
{
	u32 cmd = FIELD_PREP(PWM_DIV_CMD_DIV_SEL, SL2610_PWM_DIV) |
		  FIELD_PREP(PWM_DIV_CMD_PA_DIV_SEL, PWM_DIV_CMD_PA_DIV_NONE);
	u32 val;
	int ret;

	/* Accept a divider that is already running only if it divides by one */
	if (readl(priv->base + PWM_DIV_STS(SL2610_PWM_DIV)) & PWM_DIV_STS_EN)
		return readl(priv->base + PWM_DIV_CTL(SL2610_PWM_DIV)) & PWM_DIV_CTL_MASK ?
		       -EBUSY : 0;

	ret = hwspin_lock_timeout_raw(priv->hwlock, PWM_HWLOCK_TIMEOUT_MS);
	if (ret)
		return ret;

	writel(0, priv->base + PWM_DIV_CTL(SL2610_PWM_DIV));
	writel(cmd, priv->base + PWM_DIV_CMD);
	writel(cmd | PWM_DIV_CMD_ENABLE, priv->base + PWM_DIV_CMD);

	ret = readl_poll_timeout(priv->base + PWM_DIV_STS(SL2610_PWM_DIV), val,
				 val & PWM_DIV_STS_EN, 1, 100);

	hwspin_unlock_raw(priv->hwlock);

	return ret;
}

static int sl2610_pwm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct sl2610_pwm *priv;
	struct pwm_chip *chip;
	struct clk *clk;
	int ret;

	chip = devm_pwmchip_alloc(dev, SL2610_PWM_NUM, sizeof(*priv));
	if (IS_ERR(chip))
		return PTR_ERR(chip);
	priv = to_sl2610_pwm(chip);

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	priv->mux = syscon_regmap_lookup_by_phandle_args(dev->of_node, "syna,chip-ctrl",
							 1, &priv->mux_offset);
	if (IS_ERR(priv->mux))
		return dev_err_probe(dev, PTR_ERR(priv->mux),
				     "failed to get the output mux\n");

	ret = of_hwspin_lock_get_id(dev->of_node, 0);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to get the hwspinlock\n");

	priv->hwlock = devm_hwspin_lock_request_specific(dev, ret);
	if (!priv->hwlock)
		return dev_err_probe(dev, -EBUSY, "failed to request the hwspinlock\n");

	clk = devm_clk_get_enabled(dev, "bus");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to enable the bus clock\n");

	clk = devm_clk_get_enabled(dev, "core");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to enable the core clock\n");

	ret = devm_clk_rate_exclusive_get(dev, clk);
	if (ret)
		return dev_err_probe(dev, ret, "failed to lock the clock rate\n");

	priv->rate = clk_get_rate(clk);
	if (!priv->rate || priv->rate > NSEC_PER_SEC)
		return dev_err_probe(dev, -EINVAL, "invalid clock rate %lu\n", priv->rate);

	/* Never asserted again, the MCU may be using other counters */
	rst = devm_reset_control_array_get_exclusive(dev);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "failed to get the resets\n");

	ret = reset_control_deassert(rst);
	if (ret)
		return dev_err_probe(dev, ret, "failed to deassert the resets\n");

	ret = sl2610_pwm_enable_divider(priv);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable the clock divider\n");

	chip->ops = &sl2610_pwm_ops;

	ret = devm_pwmchip_add(dev, chip);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add the PWM chip\n");

	return 0;
}

static const struct of_device_id sl2610_pwm_of_match[] = {
	{ .compatible = "syna,sl2610-pwm" },
	{ }
};
MODULE_DEVICE_TABLE(of, sl2610_pwm_of_match);

static struct platform_driver sl2610_pwm_driver = {
	.probe = sl2610_pwm_probe,
	.driver = {
		.name = "sl2610-pwm",
		.of_match_table = sl2610_pwm_of_match,
	},
};
module_platform_driver(sl2610_pwm_driver);

MODULE_AUTHOR("Jisheng Zhang <jszhang@kernel.org>");
MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Synaptics SL2610 PWM driver");
MODULE_LICENSE("GPL");
