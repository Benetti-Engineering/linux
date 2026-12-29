// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Espressif ESP32-S31 LED PWM controller (LEDC)
 *
 * Copyright (C) 2026 Benetti Engineering sas
 * Author: Giulio Benetti <giulio.benetti@benettiengineering.com>
 *
 * The controller has eight channels and four timers. A timer divides the
 * module clock by a 10.8 bit fractional divider and counts from 0 to
 * 2^resolution - 1, which makes the period. A channel follows one timer: its
 * output goes high when the counter reaches the high point of the channel and
 * low again a duty later.
 *
 * Limitations:
 * - The period belongs to the timer. A channel takes a timer that already
 *   runs with the period it needs, or else a free one, so no more than four
 *   different periods can be on at the same time, and the request for a fifth
 *   one fails with -EBUSY. Channels with the same period share a timer and are
 *   in phase.
 * - A timer that changes its period is restarted, which cuts the running
 *   period short. A new duty cycle is taken at the end of the running period.
 * - A channel takes its new settings, the end of its output among them, when
 *   its timer overflows. So a timer is left counting once it has been used,
 *   and a channel is left powered once it has been requested.
 * - The divider is fractional: unless the period is a whole number of module
 *   clock cycles times 2^resolution, the ticks of the counter are not all of
 *   the same length.
 * - The polarity is done with the high point and the duty, the output is not
 *   inverted. A disabled channel drives its inactive level.
 * - The fades the controller can do by itself are not used.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/log2.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pwm.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/time.h>

#define ESP32S31_LEDC_NUM_CHANNELS	8
#define ESP32S31_LEDC_NUM_TIMERS	4

/* Per channel registers */
#define ESP32S31_LEDC_CH_CONF0(n)	(0x000 + (n) * 0x14)
#define ESP32S31_LEDC_TIMER_SEL		GENMASK(1, 0)
#define ESP32S31_LEDC_SIG_OUT_EN	BIT(2)
#define ESP32S31_LEDC_IDLE_LV		BIT(3)
/* Makes the channel take its new settings, at the next overflow of its timer */
#define ESP32S31_LEDC_CH_PARA_UP	BIT(4)

#define ESP32S31_LEDC_CH_HPOINT(n)	(0x004 + (n) * 0x14)

/* The duty has four fractional bits, which only a fade uses. */
#define ESP32S31_LEDC_CH_DUTY(n)	(0x008 + (n) * 0x14)
#define ESP32S31_LEDC_DUTY_SHIFT	4

#define ESP32S31_LEDC_CH_CONF1(n)	(0x00c + (n) * 0x14)
#define ESP32S31_LEDC_DUTY_START	BIT(31)

/* Per timer register */
#define ESP32S31_LEDC_TIMER_CONF(n)	(0x0a0 + (n) * 0x08)
#define ESP32S31_LEDC_TIMER_DUTY_RES	GENMASK(4, 0)
#define ESP32S31_LEDC_TIMER_CLK_DIV	GENMASK(22, 5)
#define ESP32S31_LEDC_TIMER_RST		BIT(24)
#define ESP32S31_LEDC_TIMER_PARA_UP	BIT(26)

/* Number of fade ranges of a channel in use */
#define ESP32S31_LEDC_CH_GAMMA_CONF(n)	(0x100 + (n) * 0x04)

#define ESP32S31_LEDC_CH_POWER_UP	0x174
#define ESP32S31_LEDC_TIMER_POWER_UP	0x178

/*
 * Fade ranges, sixteen for each channel, in a RAM. A duty only takes effect
 * as the start of a fade, so a constant one is a fade of a single step that
 * adds nothing.
 */
#define ESP32S31_LEDC_GAMMA_RANGE(n, r)	(0x400 + (n) * 0x40 + (r) * 0x04)
#define ESP32S31_LEDC_GAMMA_RANGES	16
#define ESP32S31_LEDC_GAMMA_DUTY_INC	BIT(0)
#define ESP32S31_LEDC_GAMMA_DUTY_CYCLE	GENMASK(10, 1)
#define ESP32S31_LEDC_GAMMA_SCALE	GENMASK(20, 11)
#define ESP32S31_LEDC_GAMMA_DUTY_NUM	GENMASK(30, 21)

/* Low power control of the RAM, in HP_SYSTEM */
#define ESP32S31_LEDC_MEM_LP_MODE		GENMASK(1, 0)
#define ESP32S31_LEDC_MEM_LP_MODE_SHUT_DOWN	2
#define ESP32S31_LEDC_MEM_LP_EN			BIT(2)
#define ESP32S31_LEDC_MEM_FORCE_CTRL		BIT(3)

#define ESP32S31_LEDC_RES_MIN		1
#define ESP32S31_LEDC_RES_MAX		20
/* The divider has eight fractional bits and may not be below one. */
#define ESP32S31_LEDC_DIV_FRAC_BITS	8
#define ESP32S31_LEDC_DIV_MIN		BIT(ESP32S31_LEDC_DIV_FRAC_BITS)
#define ESP32S31_LEDC_DIV_MAX		FIELD_MAX(ESP32S31_LEDC_TIMER_CLK_DIV)
/*
 * One unit of the divider is 1/256 of a module clock cycle. A second holds a
 * whole number of nanoseconds times 256, which keeps the conversions between
 * nanoseconds and units within 64 bits.
 */
#define ESP32S31_LEDC_NSEC_PER_UNIT	(NSEC_PER_SEC >> ESP32S31_LEDC_DIV_FRAC_BITS)

struct esp32s31_ledc_timer {
	unsigned int users;
	u32 div;
	u32 res;
};

struct esp32s31_ledc {
	void __iomem *base;
	unsigned long clk_rate;
	/* Longest period, in nanoseconds */
	u64 max_period;
	struct esp32s31_ledc_timer timers[ESP32S31_LEDC_NUM_TIMERS];
	/* Timer a channel holds, or -1 */
	int ch_timer[ESP32S31_LEDC_NUM_CHANNELS];
};

static void esp32s31_ledc_update_bits(struct esp32s31_ledc *ledc,
				      unsigned int reg, u32 mask, u32 val)
{
	writel((readl(ledc->base + reg) & ~mask) | val, ledc->base + reg);
}

static void esp32s31_ledc_timer_start(struct esp32s31_ledc *ledc,
				      unsigned int timer, u32 div, u32 res)
{
	u32 conf = FIELD_PREP(ESP32S31_LEDC_TIMER_CLK_DIV, div) |
		   FIELD_PREP(ESP32S31_LEDC_TIMER_DUTY_RES, res);

	esp32s31_ledc_update_bits(ledc, ESP32S31_LEDC_TIMER_POWER_UP, 0,
				  BIT(timer));

	/* Load the divider and the resolution, then count from zero. */
	writel(conf | ESP32S31_LEDC_TIMER_RST,
	       ledc->base + ESP32S31_LEDC_TIMER_CONF(timer));
	writel(conf | ESP32S31_LEDC_TIMER_RST | ESP32S31_LEDC_TIMER_PARA_UP,
	       ledc->base + ESP32S31_LEDC_TIMER_CONF(timer));
	writel(conf, ledc->base + ESP32S31_LEDC_TIMER_CONF(timer));

	ledc->timers[timer].div = div;
	ledc->timers[timer].res = res;
}

static void esp32s31_ledc_timer_put(struct esp32s31_ledc *ledc,
				    unsigned int channel)
{
	int timer = ledc->ch_timer[channel];

	if (timer < 0)
		return;

	/* It keeps counting, for the channel to take what was just written. */
	ledc->ch_timer[channel] = -1;
	ledc->timers[timer].users--;
}

/*
 * Give @channel a timer that counts with @div and @res: one that already does,
 * in use or not, else its own if no other channel is on it, else one that is
 * not in use.
 */
static int esp32s31_ledc_timer_get(struct esp32s31_ledc *ledc,
				   unsigned int channel, u32 div, u32 res)
{
	int cur = ledc->ch_timer[channel];
	int unused = -1;
	unsigned int i;

	if (cur >= 0 && ledc->timers[cur].div == div &&
	    ledc->timers[cur].res == res)
		return cur;

	for (i = 0; i < ESP32S31_LEDC_NUM_TIMERS; i++) {
		struct esp32s31_ledc_timer *timer = &ledc->timers[i];

		if (timer->div == div && timer->res == res) {
			esp32s31_ledc_timer_put(ledc, channel);
			timer->users++;
			ledc->ch_timer[channel] = i;
			return i;
		}

		if (!timer->users && unused < 0)
			unused = i;
	}

	if (cur >= 0 && ledc->timers[cur].users == 1) {
		esp32s31_ledc_timer_start(ledc, cur, div, res);
		return cur;
	}

	if (unused < 0)
		return -EBUSY;

	esp32s31_ledc_timer_put(ledc, channel);
	esp32s31_ledc_timer_start(ledc, unused, div, res);
	ledc->timers[unused].users = 1;
	ledc->ch_timer[channel] = unused;

	return unused;
}

/* The channel stays on its timer, whose overflow ends the output. */
static void esp32s31_ledc_disable(struct esp32s31_ledc *ledc,
				  unsigned int channel, bool inverted)
{
	u32 conf0 = readl(ledc->base + ESP32S31_LEDC_CH_CONF0(channel));

	conf0 &= ESP32S31_LEDC_TIMER_SEL;
	if (inverted)
		conf0 |= ESP32S31_LEDC_IDLE_LV;

	writel(conf0 | ESP32S31_LEDC_CH_PARA_UP,
	       ledc->base + ESP32S31_LEDC_CH_CONF0(channel));
	esp32s31_ledc_timer_put(ledc, channel);
}

static int esp32s31_ledc_request(struct pwm_chip *chip, struct pwm_device *pwm)
{
	struct esp32s31_ledc *ledc = pwmchip_get_drvdata(chip);
	unsigned int i;

	esp32s31_ledc_update_bits(ledc, ESP32S31_LEDC_CH_POWER_UP, 0,
				  BIT(pwm->hwpwm));

	/* The RAM comes up with anything in it. */
	for (i = 0; i < ESP32S31_LEDC_GAMMA_RANGES; i++)
		writel(0, ledc->base + ESP32S31_LEDC_GAMMA_RANGE(pwm->hwpwm, i));

	return 0;
}

static void esp32s31_ledc_free(struct pwm_chip *chip, struct pwm_device *pwm)
{
	struct esp32s31_ledc *ledc = pwmchip_get_drvdata(chip);
	u32 conf0 = readl(ledc->base + ESP32S31_LEDC_CH_CONF0(pwm->hwpwm));

	/* Keep the inactive level of the polarity last applied. */
	esp32s31_ledc_disable(ledc, pwm->hwpwm, conf0 & ESP32S31_LEDC_IDLE_LV);
}

static int esp32s31_ledc_apply(struct pwm_chip *chip, struct pwm_device *pwm,
			       const struct pwm_state *state)
{
	struct esp32s31_ledc *ledc = pwmchip_get_drvdata(chip);
	bool inverted = state->polarity == PWM_POLARITY_INVERSED;
	unsigned int channel = pwm->hwpwm;
	u32 div, res, max, duty, hpoint;
	u64 period, units;
	int timer;

	if (!state->enabled) {
		esp32s31_ledc_disable(ledc, channel, inverted);
		return 0;
	}

	/*
	 * The period in units of the divider is the divider times
	 * 2^resolution. Take the highest resolution that leaves a divider of
	 * at least one, and the longest period there is if that is still
	 * shorter than the requested one.
	 */
	period = min(state->period, ledc->max_period);
	units = mul_u64_u64_div_u64(period, ledc->clk_rate,
				    ESP32S31_LEDC_NSEC_PER_UNIT);
	if (units < ESP32S31_LEDC_DIV_MIN << ESP32S31_LEDC_RES_MIN)
		return -EINVAL;

	res = min(ilog2(units) - ESP32S31_LEDC_DIV_FRAC_BITS,
		  ESP32S31_LEDC_RES_MAX);
	div = min(units >> res, ESP32S31_LEDC_DIV_MAX);
	max = BIT(res);

	duty = min(mul_u64_u64_div_u64(min(state->duty_cycle, period),
				       ledc->clk_rate,
				       (u64)ESP32S31_LEDC_NSEC_PER_UNIT * div),
		   max);

	timer = esp32s31_ledc_timer_get(ledc, channel, div, res);
	if (timer < 0)
		return timer;

	/*
	 * Inversed, the output is low for the duty and high from there to the
	 * end of the period. With the whole period low the high point would be
	 * past the counter, and a duty of zero does it.
	 */
	if (!inverted) {
		hpoint = 0;
	} else if (duty == max) {
		hpoint = 0;
		duty = 0;
	} else {
		hpoint = duty;
		duty = max - duty;
	}

	writel(hpoint, ledc->base + ESP32S31_LEDC_CH_HPOINT(channel));
	writel(duty << ESP32S31_LEDC_DUTY_SHIFT,
	       ledc->base + ESP32S31_LEDC_CH_DUTY(channel));
	writel(ESP32S31_LEDC_GAMMA_DUTY_INC |
	       FIELD_PREP(ESP32S31_LEDC_GAMMA_DUTY_CYCLE, 1) |
	       FIELD_PREP(ESP32S31_LEDC_GAMMA_SCALE, 0) |
	       FIELD_PREP(ESP32S31_LEDC_GAMMA_DUTY_NUM, 1),
	       ledc->base + ESP32S31_LEDC_GAMMA_RANGE(channel, 0));
	writel(1, ledc->base + ESP32S31_LEDC_CH_GAMMA_CONF(channel));
	writel(ESP32S31_LEDC_DUTY_START,
	       ledc->base + ESP32S31_LEDC_CH_CONF1(channel));
	/* The idle level has no effect here and only records the polarity. */
	writel(FIELD_PREP(ESP32S31_LEDC_TIMER_SEL, timer) |
	       ESP32S31_LEDC_SIG_OUT_EN |
	       (inverted ? ESP32S31_LEDC_IDLE_LV : 0) |
	       ESP32S31_LEDC_CH_PARA_UP,
	       ledc->base + ESP32S31_LEDC_CH_CONF0(channel));

	return 0;
}

static int esp32s31_ledc_get_state(struct pwm_chip *chip,
				   struct pwm_device *pwm,
				   struct pwm_state *state)
{
	struct esp32s31_ledc *ledc = pwmchip_get_drvdata(chip);
	unsigned int channel = pwm->hwpwm;
	u32 conf0, conf, div, res, max, duty, hpoint;
	unsigned int timer;
	bool inverted;

	conf0 = readl(ledc->base + ESP32S31_LEDC_CH_CONF0(channel));
	inverted = conf0 & ESP32S31_LEDC_IDLE_LV;

	state->polarity = inverted ? PWM_POLARITY_INVERSED :
				     PWM_POLARITY_NORMAL;
	state->enabled = false;
	state->period = 0;
	state->duty_cycle = 0;

	if (!(conf0 & ESP32S31_LEDC_SIG_OUT_EN))
		return 0;

	timer = FIELD_GET(ESP32S31_LEDC_TIMER_SEL, conf0);
	conf = readl(ledc->base + ESP32S31_LEDC_TIMER_CONF(timer));
	div = FIELD_GET(ESP32S31_LEDC_TIMER_CLK_DIV, conf);
	res = FIELD_GET(ESP32S31_LEDC_TIMER_DUTY_RES, conf);
	if (div < ESP32S31_LEDC_DIV_MIN || res < ESP32S31_LEDC_RES_MIN ||
	    res > ESP32S31_LEDC_RES_MAX)
		return 0;

	max = BIT(res);
	hpoint = readl(ledc->base + ESP32S31_LEDC_CH_HPOINT(channel));
	duty = readl(ledc->base + ESP32S31_LEDC_CH_DUTY(channel)) >>
	       ESP32S31_LEDC_DUTY_SHIFT;
	duty = min(duty, max);
	if (inverted)
		duty = hpoint ? hpoint : max - duty;

	state->enabled = true;
	state->period = DIV64_U64_ROUND_UP((u64)div * max *
					   ESP32S31_LEDC_NSEC_PER_UNIT,
					   ledc->clk_rate);
	state->duty_cycle = DIV64_U64_ROUND_UP((u64)div * duty *
					       ESP32S31_LEDC_NSEC_PER_UNIT,
					       ledc->clk_rate);

	return 0;
}

static const struct pwm_ops esp32s31_ledc_ops = {
	.request = esp32s31_ledc_request,
	.free = esp32s31_ledc_free,
	.apply = esp32s31_ledc_apply,
	.get_state = esp32s31_ledc_get_state,
};

static int esp32s31_ledc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct esp32s31_ledc *ledc;
	struct regmap *hp_system;
	struct pwm_chip *chip;
	unsigned int mem_ctrl;
	struct clk *clk;
	unsigned int i;
	int ret;

	chip = devm_pwmchip_alloc(dev, ESP32S31_LEDC_NUM_CHANNELS,
				  sizeof(*ledc));
	if (IS_ERR(chip))
		return PTR_ERR(chip);

	ledc = pwmchip_get_drvdata(chip);
	for (i = 0; i < ESP32S31_LEDC_NUM_CHANNELS; i++)
		ledc->ch_timer[i] = -1;

	ledc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(ledc->base))
		return PTR_ERR(ledc->base);

	hp_system = syscon_regmap_lookup_by_phandle_args(dev->of_node,
							 "esp,hp-system", 1,
							 &mem_ctrl);
	if (IS_ERR(hp_system))
		return dev_err_probe(dev, PTR_ERR(hp_system),
				     "failed to get the HP_SYSTEM syscon\n");

	clk = devm_clk_get_enabled(dev, "apb");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "failed to get the bus clock\n");

	rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst),
				     "failed to get the reset\n");

	ret = reset_control_assert(rst);
	if (!ret)
		ret = reset_control_deassert(rst);
	if (ret)
		return dev_err_probe(dev, ret, "failed to reset\n");

	/* Some registers and the RAM need the module clock to be written. */
	clk = devm_clk_get_enabled(dev, "core");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "failed to get the module clock\n");

	ret = devm_clk_rate_exclusive_get(dev, clk);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to lock the module clock rate\n");

	ledc->clk_rate = clk_get_rate(clk);
	if (!ledc->clk_rate)
		return dev_err_probe(dev, -EINVAL, "no module clock rate\n");

	ledc->max_period = DIV64_U64_ROUND_UP(((u64)ESP32S31_LEDC_DIV_MAX <<
					       ESP32S31_LEDC_RES_MAX) *
					      ESP32S31_LEDC_NSEC_PER_UNIT,
					      ledc->clk_rate);

	/* Leave the power of the RAM to the power management unit. */
	ret = regmap_update_bits(hp_system, mem_ctrl,
				 ESP32S31_LEDC_MEM_LP_MODE |
				 ESP32S31_LEDC_MEM_LP_EN |
				 ESP32S31_LEDC_MEM_FORCE_CTRL,
				 FIELD_PREP(ESP32S31_LEDC_MEM_LP_MODE,
					    ESP32S31_LEDC_MEM_LP_MODE_SHUT_DOWN));
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to power the memory up\n");

	chip->ops = &esp32s31_ledc_ops;

	ret = devm_pwmchip_add(dev, chip);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add the PWM chip\n");

	return 0;
}

static const struct of_device_id esp32s31_ledc_of_match[] = {
	{ .compatible = "esp,esp32s31-ledc" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, esp32s31_ledc_of_match);

static struct platform_driver esp32s31_ledc_driver = {
	.probe = esp32s31_ledc_probe,
	.driver = {
		.name = "esp32s31-ledc",
		.of_match_table = esp32s31_ledc_of_match,
	},
};
module_platform_driver(esp32s31_ledc_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Espressif ESP32-S31 LED PWM controller driver");
MODULE_LICENSE("GPL");
