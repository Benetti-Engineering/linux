// SPDX-License-Identifier: GPL-2.0-only
/*
 * D-Robotics X5 PWM controller
 *
 * Each controller has two channels. A channel counts its input clock, divided
 * by a power of two (2 to 256) and by a prescaler (1 to 256), up to a 16 bit
 * period, and drives its output high for the first duty cycles of each period,
 * or low when inverted.
 *
 * Limitations:
 * - The period, duty and divider registers only take effect while the channel
 *   is disabled, so a new setting stops the channel and restarts it: the
 *   period in progress is cut short.
 * - A disabled channel drives its output low.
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
#include <linux/pwm.h>
#include <linux/reset.h>

#define X5_PWM_MCR			0x00
#define X5_PWM_MCR_EN(ch)		BIT(4 * (ch))

#define X5_PWM_CTR(ch)			(0x10 + 0x20 * (ch))
#define X5_PWM_CTR_INVERT		BIT(0)
#define X5_PWM_CTR_8BIT			BIT(4)
#define X5_PWM_CCR(ch)			(0x14 + 0x20 * (ch))
#define X5_PWM_CCR_SRC_PWM		BIT(0)
#define X5_PWM_CCR_DIV			GENMASK(6, 4)
#define X5_PWM_CCR_PRESCALE		GENMASK(15, 8)
/* The duty cycle goes through a FIFO, which has room for four values */
#define X5_PWM_DUTY(ch)			(0x18 + 0x20 * (ch))
#define X5_PWM_DUTY_FIFO_DEPTH		4
#define X5_PWM_PERIOD(ch)		(0x20 + 0x20 * (ch))

#define X5_PWM_NUM			2
#define X5_PWM_PERIOD_MAX		BIT(16)
#define X5_PWM_DIV_MAX			7
#define X5_PWM_PRESCALE_MAX		256

struct x5_pwm {
	void __iomem *base;
	unsigned long rate;
	/* The duty cycle cannot be read back from its FIFO */
	u16 duty[X5_PWM_NUM];
};

struct x5_pwm_wfhw {
	bool enabled;
	bool inverted;
	u8 div;		/* the clock is divided by 2 << div */
	u16 prescale;	/* 1 to 256 */
	u32 period;	/* 1 to 65536 */
	u32 duty;	/* 0 to period */
};

static struct x5_pwm *x5_pwm_from_chip(struct pwm_chip *chip)
{
	return pwmchip_get_drvdata(chip);
}

static u64 x5_pwm_step(const struct x5_pwm_wfhw *wfhw)
{
	return (u64)wfhw->prescale << (wfhw->div + 1);
}

static int x5_pwm_round_waveform_tohw(struct pwm_chip *chip,
				      struct pwm_device *pwm,
				      const struct pwm_waveform *wf,
				      void *_wfhw)
{
	struct x5_pwm *x5 = x5_pwm_from_chip(chip);
	struct x5_pwm_wfhw *wfhw = _wfhw;
	u64 cycles, duty_ns, step, total;
	int ret = 0;

	*wfhw = (struct x5_pwm_wfhw){ };

	if (!wf->period_length_ns)
		return 0;

	duty_ns = wf->duty_length_ns;
	/* An inverted output is a duty cycle which ends with the period */
	if (wf->duty_offset_ns && duty_ns &&
	    wf->duty_offset_ns + duty_ns >= wf->period_length_ns) {
		wfhw->inverted = true;
		duty_ns = wf->period_length_ns - duty_ns;
	}

	cycles = mul_u64_u64_div_u64(wf->period_length_ns, x5->rate,
				     NSEC_PER_SEC);

	/* The smallest step which keeps the period within 16 bits */
	total = max_t(u64, DIV64_U64_ROUND_UP(cycles, X5_PWM_PERIOD_MAX), 2);
	while (wfhw->div < X5_PWM_DIV_MAX &&
	       (X5_PWM_PRESCALE_MAX << (wfhw->div + 1)) < total)
		wfhw->div++;

	wfhw->prescale = min_t(u64, DIV64_U64_ROUND_UP(total, 2 << wfhw->div),
			       X5_PWM_PRESCALE_MAX);
	step = x5_pwm_step(wfhw);

	wfhw->period = min_t(u64, div64_u64(cycles, step), X5_PWM_PERIOD_MAX);
	if (!wfhw->period) {
		/* Shorter than the hardware can do: round up */
		wfhw->period = 1;
		ret = 1;
	}

	wfhw->duty = min_t(u64,
			   div64_u64(mul_u64_u64_div_u64(duty_ns, x5->rate,
							 NSEC_PER_SEC), step),
			   wfhw->period);
	wfhw->enabled = true;

	return ret;
}

static int x5_pwm_round_waveform_fromhw(struct pwm_chip *chip,
					struct pwm_device *pwm,
					const void *_wfhw,
					struct pwm_waveform *wf)
{
	struct x5_pwm *x5 = x5_pwm_from_chip(chip);
	const struct x5_pwm_wfhw *wfhw = _wfhw;
	u64 step = x5_pwm_step(wfhw);
	u64 duty;

	*wf = (struct pwm_waveform){ };

	if (!wfhw->enabled)
		return 0;

	wf->period_length_ns = DIV64_U64_ROUND_UP(wfhw->period * step * NSEC_PER_SEC,
						  x5->rate);
	duty = DIV64_U64_ROUND_UP(wfhw->duty * step * NSEC_PER_SEC, x5->rate);

	if (wfhw->inverted && duty) {
		wf->duty_length_ns = wf->period_length_ns - duty;
		wf->duty_offset_ns = duty;
	} else {
		wf->duty_length_ns = duty;
	}

	return 0;
}

static void x5_pwm_enable(struct x5_pwm *x5, unsigned int ch, bool enable)
{
	u32 val = readl(x5->base + X5_PWM_MCR);

	if (enable)
		val |= X5_PWM_MCR_EN(ch);
	else
		val &= ~X5_PWM_MCR_EN(ch);

	writel(val, x5->base + X5_PWM_MCR);
}

static int x5_pwm_write_waveform(struct pwm_chip *chip, struct pwm_device *pwm,
				 const void *_wfhw)
{
	struct x5_pwm *x5 = x5_pwm_from_chip(chip);
	const struct x5_pwm_wfhw *wfhw = _wfhw;
	unsigned int ch = pwm->hwpwm;
	unsigned int i;

	/* The registers are only loaded while the channel is off */
	x5_pwm_enable(x5, ch, false);

	if (!wfhw->enabled)
		return 0;

	writel(FIELD_PREP(X5_PWM_CCR_DIV, wfhw->div) |
	       FIELD_PREP(X5_PWM_CCR_PRESCALE, wfhw->prescale - 1),
	       x5->base + X5_PWM_CCR(ch));
	writel(wfhw->period - 1, x5->base + X5_PWM_PERIOD(ch));

	for (i = 0; i < X5_PWM_DUTY_FIFO_DEPTH; i++)
		writel(wfhw->duty, x5->base + X5_PWM_DUTY(ch));
	x5->duty[ch] = wfhw->duty;

	writel(wfhw->inverted ? X5_PWM_CTR_INVERT : 0, x5->base + X5_PWM_CTR(ch));

	x5_pwm_enable(x5, ch, true);

	return 0;
}

static int x5_pwm_read_waveform(struct pwm_chip *chip, struct pwm_device *pwm,
				void *_wfhw)
{
	struct x5_pwm *x5 = x5_pwm_from_chip(chip);
	struct x5_pwm_wfhw *wfhw = _wfhw;
	unsigned int ch = pwm->hwpwm;
	u32 ccr;

	*wfhw = (struct x5_pwm_wfhw){ };

	wfhw->enabled = readl(x5->base + X5_PWM_MCR) & X5_PWM_MCR_EN(ch);
	if (!wfhw->enabled)
		return 0;

	ccr = readl(x5->base + X5_PWM_CCR(ch));
	wfhw->div = FIELD_GET(X5_PWM_CCR_DIV, ccr);
	wfhw->prescale = FIELD_GET(X5_PWM_CCR_PRESCALE, ccr) + 1;
	wfhw->period = (readl(x5->base + X5_PWM_PERIOD(ch)) & 0xffff) + 1;
	wfhw->duty = min_t(u32, x5->duty[ch], wfhw->period);
	wfhw->inverted = readl(x5->base + X5_PWM_CTR(ch)) & X5_PWM_CTR_INVERT;

	return 0;
}

static const struct pwm_ops x5_pwm_ops = {
	.sizeof_wfhw = sizeof(struct x5_pwm_wfhw),
	.round_waveform_tohw = x5_pwm_round_waveform_tohw,
	.round_waveform_fromhw = x5_pwm_round_waveform_fromhw,
	.read_waveform = x5_pwm_read_waveform,
	.write_waveform = x5_pwm_write_waveform,
};

static int x5_pwm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct pwm_chip *chip;
	struct x5_pwm *x5;
	struct clk *clk;
	unsigned int ch;
	int ret;

	chip = devm_pwmchip_alloc(dev, X5_PWM_NUM, sizeof(*x5));
	if (IS_ERR(chip))
		return PTR_ERR(chip);
	x5 = x5_pwm_from_chip(chip);

	x5->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(x5->base))
		return PTR_ERR(x5->base);

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get the clock\n");

	ret = devm_clk_rate_exclusive_get(dev, clk);
	if (ret)
		return dev_err_probe(dev, ret, "failed to lock the clock rate\n");

	x5->rate = clk_get_rate(clk);
	/* Keeps the conversions to nanoseconds within 64 bits */
	if (!x5->rate || x5->rate > NSEC_PER_SEC)
		return dev_err_probe(dev, -EINVAL, "invalid clock rate %lu\n",
				     x5->rate);

	rst = devm_reset_control_get_optional_exclusive_deasserted(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "failed to get the reset\n");

	/* The duty cycle of a channel left running is unknown */
	for (ch = 0; ch < X5_PWM_NUM; ch++)
		x5_pwm_enable(x5, ch, false);

	chip->ops = &x5_pwm_ops;

	ret = devm_pwmchip_add(dev, chip);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add the PWM chip\n");

	return 0;
}

static const struct of_device_id x5_pwm_of_match[] = {
	{ .compatible = "d-robotics,x5-pwm" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, x5_pwm_of_match);

static struct platform_driver x5_pwm_driver = {
	.probe = x5_pwm_probe,
	.driver = {
		.name = "pwm-x5",
		.of_match_table = x5_pwm_of_match,
	},
};
module_platform_driver(x5_pwm_driver);

MODULE_DESCRIPTION("D-Robotics X5 PWM driver");
MODULE_LICENSE("GPL");
