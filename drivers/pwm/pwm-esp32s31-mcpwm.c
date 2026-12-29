// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Espressif ESP32-S31 motor control PWM (MCPWM)
 *
 * Copyright (C) 2026 Benetti Engineering sas
 * Author: Giulio Benetti <giulio.benetti@benettiengineering.com>
 *
 * The controller has three timers and three operators. An operator follows one
 * timer and has two comparators, A and B, and two outputs, A and B. A timer
 * divides the module clock by an 8 bit prescaler and counts from 0 to a 16 bit
 * peak. An output changes its level when the timer is at zero, at its peak or
 * at the value of a comparator.
 *
 * Operator n is wired to timer n here, and an output to the comparator of the
 * same name: channel 2n is output A of operator n and channel 2n + 1 is its
 * output B.
 *
 * Limitations:
 * - The two channels of an operator have the same period. While one of them is
 *   enabled, a different period for the other one fails with -EBUSY.
 * - New settings, a disable among them, are taken when the timer gets to zero,
 *   so that the running period is completed. The prescaler isn't buffered: when
 *   it changes the rest of the running period is counted at the new rate.
 * - The timers count as long as the driver is bound, and are not in phase.
 * - A disabled channel drives its inactive level.
 * - Dead time, carrier, fault inputs, capture and synchronization are not used.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pwm.h>
#include <linux/reset.h>
#include <linux/time.h>

#define ESP32S31_MCPWM_NUM_OPERATORS	3
#define ESP32S31_MCPWM_NUM_CHANNELS	(2 * ESP32S31_MCPWM_NUM_OPERATORS)

/* Per timer registers */
#define ESP32S31_MCPWM_TIMER_CFG0(n)	(0x000 + (n) * 0x10)
/* Both fields hold the value minus one. */
#define ESP32S31_MCPWM_TIMER_PRESCALE	GENMASK(7, 0)
#define ESP32S31_MCPWM_TIMER_PERIOD	GENMASK(23, 8)
#define ESP32S31_MCPWM_TIMER_UP_TEZ	BIT(24)

#define ESP32S31_MCPWM_TIMER_CFG1(n)	(0x004 + (n) * 0x10)
#define ESP32S31_MCPWM_TIMER_START	GENMASK(2, 0)
#define ESP32S31_MCPWM_TIMER_START_RUN	2
#define ESP32S31_MCPWM_TIMER_MODE	GENMASK(4, 3)
#define ESP32S31_MCPWM_TIMER_MODE_STOP	0
#define ESP32S31_MCPWM_TIMER_MODE_UP	1

/* Timer each operator follows, two bits each */
#define ESP32S31_MCPWM_TIMERSEL		0x034

/* Per operator registers. TEZ is the timer at zero. */
#define ESP32S31_MCPWM_CMPR_CFG(n)	(0x038 + (n) * 0x38)
#define ESP32S31_MCPWM_CMPR_A_UP_TEZ	BIT(0)
#define ESP32S31_MCPWM_CMPR_B_UP_TEZ	BIT(4)

#define ESP32S31_MCPWM_GEN_CFG0(n)	(0x044 + (n) * 0x38)
#define ESP32S31_MCPWM_GEN_UP_TEZ	BIT(0)

/* Per output registers, with 0 for output A and 1 for output B */
#define ESP32S31_MCPWM_CMPR(n, out)	(0x03c + (n) * 0x38 + (out) * 4)

/* What an output does at each event while the timer counts up */
#define ESP32S31_MCPWM_GEN(n, out)	(0x04c + (n) * 0x38 + (out) * 4)
#define ESP32S31_MCPWM_GEN_ZERO		GENMASK(1, 0)
#define ESP32S31_MCPWM_GEN_PEAK		GENMASK(3, 2)
#define ESP32S31_MCPWM_GEN_CMPR_A	GENMASK(5, 4)
#define ESP32S31_MCPWM_GEN_CMPR_B	GENMASK(7, 6)
#define ESP32S31_MCPWM_GEN_LOW		1
#define ESP32S31_MCPWM_GEN_HIGH		2

#define ESP32S31_MCPWM_UPDATE_CFG	0x108
#define ESP32S31_MCPWM_GLOBAL_UP_EN	BIT(0)
#define ESP32S31_MCPWM_OP_UP_EN		(BIT(2) | BIT(4) | BIT(6))

#define ESP32S31_MCPWM_PRESCALE_MAX	256
/* One less than the timer can do, which ESP-IDF doesn't use either */
#define ESP32S31_MCPWM_TICKS_MAX	65535
/* With a single tick there is no room for an edge inside the period. */
#define ESP32S31_MCPWM_TICKS_MIN	2

struct esp32s31_mcpwm {
	void __iomem *base;
	unsigned long clk_rate;
	/* Longest period, in nanoseconds */
	u64 max_period;
};

/*
 * A constant level is made with the same action at zero and at the comparator.
 * The action at the peak has no use then, and tells a disabled channel from an
 * enabled one with a duty cycle of 0 or 100 %.
 */
static u32 esp32s31_mcpwm_gen(unsigned int out, u32 zero, u32 cmpr, u32 peak)
{
	return FIELD_PREP(ESP32S31_MCPWM_GEN_ZERO, zero) |
	       FIELD_PREP(ESP32S31_MCPWM_GEN_PEAK, peak) |
	       (out ? FIELD_PREP(ESP32S31_MCPWM_GEN_CMPR_B, cmpr) :
		      FIELD_PREP(ESP32S31_MCPWM_GEN_CMPR_A, cmpr));
}

/* All the actions are zero out of reset. */
static bool esp32s31_mcpwm_gen_enabled(u32 gen)
{
	return gen && !(gen & ESP32S31_MCPWM_GEN_PEAK);
}

/*
 * Convert a period to a prescaler and a number of ticks, rounding down. The
 * smallest prescaler that is enough gives the finest duty cycle.
 */
static int esp32s31_mcpwm_calc_period(struct esp32s31_mcpwm *mcpwm, u64 period,
				      u32 *prescale, u32 *ticks)
{
	u32 cycles;

	/* With the limit, the result fits in 32 bits. */
	cycles = mul_u64_u64_div_u64(min(period, mcpwm->max_period),
				     mcpwm->clk_rate, NSEC_PER_SEC);
	if (cycles < ESP32S31_MCPWM_TICKS_MIN)
		return -EINVAL;

	*prescale = min(DIV_ROUND_UP(cycles, ESP32S31_MCPWM_TICKS_MAX),
			ESP32S31_MCPWM_PRESCALE_MAX);
	*ticks = min(cycles / *prescale, ESP32S31_MCPWM_TICKS_MAX);

	/*
	 * The longest period of the previous prescaler can be closer. Taking
	 * it then also makes the result convert to itself.
	 */
	if (*prescale > 1 &&
	    (*prescale - 1) * ESP32S31_MCPWM_TICKS_MAX >= *prescale * *ticks) {
		*prescale -= 1;
		*ticks = ESP32S31_MCPWM_TICKS_MAX;
	}

	return 0;
}

static void esp32s31_mcpwm_timer_run(struct esp32s31_mcpwm *mcpwm,
				     unsigned int timer)
{
	writel(FIELD_PREP(ESP32S31_MCPWM_TIMER_START,
			  ESP32S31_MCPWM_TIMER_START_RUN) |
	       FIELD_PREP(ESP32S31_MCPWM_TIMER_MODE,
			  ESP32S31_MCPWM_TIMER_MODE_UP),
	       mcpwm->base + ESP32S31_MCPWM_TIMER_CFG1(timer));
}

static void esp32s31_mcpwm_timer_set(struct esp32s31_mcpwm *mcpwm,
				     unsigned int timer, u32 old, u32 new)
{
	bool pause = (old ^ new) & ESP32S31_MCPWM_TIMER_PRESCALE;

	/* ESP-IDF only sets the prescaler of a timer that doesn't count. */
	if (pause)
		writel(FIELD_PREP(ESP32S31_MCPWM_TIMER_MODE,
				  ESP32S31_MCPWM_TIMER_MODE_STOP),
		       mcpwm->base + ESP32S31_MCPWM_TIMER_CFG1(timer));

	writel(new, mcpwm->base + ESP32S31_MCPWM_TIMER_CFG0(timer));

	if (pause)
		esp32s31_mcpwm_timer_run(mcpwm, timer);
}

static int esp32s31_mcpwm_apply(struct pwm_chip *chip, struct pwm_device *pwm,
				const struct pwm_state *state)
{
	struct esp32s31_mcpwm *mcpwm = pwmchip_get_drvdata(chip);
	bool inverted = state->polarity == PWM_POLARITY_INVERSED;
	u32 inactive = inverted ? ESP32S31_MCPWM_GEN_HIGH : ESP32S31_MCPWM_GEN_LOW;
	u32 active = inverted ? ESP32S31_MCPWM_GEN_LOW : ESP32S31_MCPWM_GEN_HIGH;
	/* The operator, and also its timer */
	unsigned int op = pwm->hwpwm / 2;
	unsigned int out = pwm->hwpwm % 2;
	u32 prescale, ticks, duty, old, new;
	int ret;

	if (!state->enabled) {
		writel(esp32s31_mcpwm_gen(out, inactive, inactive, inactive),
		       mcpwm->base + ESP32S31_MCPWM_GEN(op, out));
		return 0;
	}

	ret = esp32s31_mcpwm_calc_period(mcpwm, state->period, &prescale,
					 &ticks);
	if (ret)
		return ret;

	duty = min(mul_u64_u64_div_u64(min(state->duty_cycle, mcpwm->max_period),
				       mcpwm->clk_rate,
				       (u64)NSEC_PER_SEC * prescale),
		   ticks);

	new = FIELD_PREP(ESP32S31_MCPWM_TIMER_PRESCALE, prescale - 1) |
	      FIELD_PREP(ESP32S31_MCPWM_TIMER_PERIOD, ticks - 1) |
	      ESP32S31_MCPWM_TIMER_UP_TEZ;
	old = readl(mcpwm->base + ESP32S31_MCPWM_TIMER_CFG0(op));

	/* The other output of the operator, if enabled, keeps the timer as it is. */
	if (new != old &&
	    esp32s31_mcpwm_gen_enabled(readl(mcpwm->base +
					     ESP32S31_MCPWM_GEN(op, !out))))
		return -EBUSY;

	/* Hold the updates back, for all of them to be taken together. */
	writel(ESP32S31_MCPWM_OP_UP_EN, mcpwm->base + ESP32S31_MCPWM_UPDATE_CFG);

	if (new != old)
		esp32s31_mcpwm_timer_set(mcpwm, op, old, new);

	/* A constant level doesn't depend on where the comparator is. */
	if (duty && duty < ticks)
		writel(duty, mcpwm->base + ESP32S31_MCPWM_CMPR(op, out));

	writel(esp32s31_mcpwm_gen(out, duty ? active : inactive,
				  duty < ticks ? inactive : active, 0),
	       mcpwm->base + ESP32S31_MCPWM_GEN(op, out));

	writel(ESP32S31_MCPWM_OP_UP_EN | ESP32S31_MCPWM_GLOBAL_UP_EN,
	       mcpwm->base + ESP32S31_MCPWM_UPDATE_CFG);

	return 0;
}

static u64 esp32s31_mcpwm_ticks_to_ns(struct esp32s31_mcpwm *mcpwm,
				      u32 prescale, u32 ticks)
{
	return DIV64_U64_ROUND_UP((u64)prescale * ticks * NSEC_PER_SEC,
				  mcpwm->clk_rate);
}

static int esp32s31_mcpwm_get_state(struct pwm_chip *chip,
				    struct pwm_device *pwm,
				    struct pwm_state *state)
{
	struct esp32s31_mcpwm *mcpwm = pwmchip_get_drvdata(chip);
	unsigned int op = pwm->hwpwm / 2;
	unsigned int out = pwm->hwpwm % 2;
	u32 gen, zero, cmpr, cfg0, prescale, ticks, duty;

	gen = readl(mcpwm->base + ESP32S31_MCPWM_GEN(op, out));
	zero = FIELD_GET(ESP32S31_MCPWM_GEN_ZERO, gen);
	cmpr = out ? FIELD_GET(ESP32S31_MCPWM_GEN_CMPR_B, gen) :
		     FIELD_GET(ESP32S31_MCPWM_GEN_CMPR_A, gen);

	if (!esp32s31_mcpwm_gen_enabled(gen)) {
		*state = (struct pwm_state){
			.polarity = zero == ESP32S31_MCPWM_GEN_HIGH ?
				    PWM_POLARITY_INVERSED : PWM_POLARITY_NORMAL,
		};
		return 0;
	}

	cfg0 = readl(mcpwm->base + ESP32S31_MCPWM_TIMER_CFG0(op));
	prescale = FIELD_GET(ESP32S31_MCPWM_TIMER_PRESCALE, cfg0) + 1;
	ticks = FIELD_GET(ESP32S31_MCPWM_TIMER_PERIOD, cfg0) + 1;

	state->enabled = true;
	state->polarity = PWM_POLARITY_NORMAL;

	if (zero == cmpr) {
		/* A constant level, which has no polarity to tell */
		duty = zero == ESP32S31_MCPWM_GEN_HIGH ? ticks : 0;
	} else {
		duty = readl(mcpwm->base + ESP32S31_MCPWM_CMPR(op, out));
		if (zero == ESP32S31_MCPWM_GEN_LOW)
			state->polarity = PWM_POLARITY_INVERSED;
	}

	state->period = esp32s31_mcpwm_ticks_to_ns(mcpwm, prescale, ticks);
	state->duty_cycle = esp32s31_mcpwm_ticks_to_ns(mcpwm, prescale, duty);

	return 0;
}

static const struct pwm_ops esp32s31_mcpwm_ops = {
	.apply = esp32s31_mcpwm_apply,
	.get_state = esp32s31_mcpwm_get_state,
};

/* Everything else is off out of reset, and the outputs are low. */
static void esp32s31_mcpwm_init(struct esp32s31_mcpwm *mcpwm)
{
	u32 timersel = 0;
	unsigned int i;

	for (i = 0; i < ESP32S31_MCPWM_NUM_OPERATORS; i++) {
		timersel |= i << (2 * i);

		writel(ESP32S31_MCPWM_CMPR_A_UP_TEZ |
		       ESP32S31_MCPWM_CMPR_B_UP_TEZ,
		       mcpwm->base + ESP32S31_MCPWM_CMPR_CFG(i));
		writel(ESP32S31_MCPWM_GEN_UP_TEZ,
		       mcpwm->base + ESP32S31_MCPWM_GEN_CFG0(i));
	}

	writel(timersel, mcpwm->base + ESP32S31_MCPWM_TIMERSEL);

	/*
	 * The updates need a timer that counts. Start with short periods, for
	 * the first update to come soon.
	 */
	for (i = 0; i < ESP32S31_MCPWM_NUM_OPERATORS; i++) {
		writel(FIELD_PREP(ESP32S31_MCPWM_TIMER_PERIOD, 255) |
		       ESP32S31_MCPWM_TIMER_UP_TEZ,
		       mcpwm->base + ESP32S31_MCPWM_TIMER_CFG0(i));
		esp32s31_mcpwm_timer_run(mcpwm, i);
	}
}

static int esp32s31_mcpwm_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct esp32s31_mcpwm *mcpwm;
	struct reset_control *rst;
	struct pwm_chip *chip;
	struct clk *clk;
	int ret;

	chip = devm_pwmchip_alloc(dev, ESP32S31_MCPWM_NUM_CHANNELS,
				  sizeof(*mcpwm));
	if (IS_ERR(chip))
		return PTR_ERR(chip);

	mcpwm = pwmchip_get_drvdata(chip);

	mcpwm->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(mcpwm->base))
		return PTR_ERR(mcpwm->base);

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

	/* The registers are in the domain of the module clock. */
	clk = devm_clk_get_enabled(dev, "core");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "failed to get the module clock\n");

	ret = devm_clk_rate_exclusive_get(dev, clk);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to lock the module clock rate\n");

	/* Up to 1 GHz a time in nanoseconds converts back to the same ticks. */
	mcpwm->clk_rate = clk_get_rate(clk);
	if (!mcpwm->clk_rate || mcpwm->clk_rate > NSEC_PER_SEC)
		return dev_err_probe(dev, -EINVAL,
				     "invalid module clock rate %lu\n",
				     mcpwm->clk_rate);

	mcpwm->max_period = esp32s31_mcpwm_ticks_to_ns(mcpwm,
						       ESP32S31_MCPWM_PRESCALE_MAX,
						       ESP32S31_MCPWM_TICKS_MAX);

	esp32s31_mcpwm_init(mcpwm);

	chip->ops = &esp32s31_mcpwm_ops;
	chip->atomic = true;

	ret = devm_pwmchip_add(dev, chip);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add the PWM chip\n");

	return 0;
}

static const struct of_device_id esp32s31_mcpwm_of_match[] = {
	{ .compatible = "esp,esp32s31-mcpwm" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, esp32s31_mcpwm_of_match);

static struct platform_driver esp32s31_mcpwm_driver = {
	.probe = esp32s31_mcpwm_probe,
	.driver = {
		.name = "esp32s31-mcpwm",
		.of_match_table = esp32s31_mcpwm_of_match,
	},
};
module_platform_driver(esp32s31_mcpwm_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Espressif ESP32-S31 motor control PWM driver");
MODULE_LICENSE("GPL");
