// SPDX-License-Identifier: GPL-2.0
/*
 * Allwinner T536 SoC pinctrl driver.
 *
 * Copyright (C) 2026 qianfan Zhao <qianfanguijin@163.com>
 * Based on the A523 pinctrl driver:
 *     Copyright (C) 2023 Arm Ltd.
 */

#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/pinctrl/pinctrl.h>

#include "pinctrl-sunxi.h"

static const u8 t536_nr_bank_pins[SUNXI_PINCTRL_MAX_BANKS] =
/*	  PA  PB  PC  PD  PE  PF  PG  PH  PI  PJ  PK */
	{ 10, 15, 17, 24, 18,  7, 15, 16, 17, 32, 24 };

static const unsigned int t536_irq_bank_map[] = {
	   0,  1,  2,  3,  4,  5,  6,  7,  8,  9, 10
};

static const u8 t536_irq_bank_muxes[SUNXI_PINCTRL_MAX_BANKS] =
/*	  PA  PB  PC  PD  PE  PF  PG  PH  PI  PJ  PK */
	{ 14, 14, 14, 14, 14, 14, 14, 14, 14, 14, 14};

static struct sunxi_pinctrl_desc t536_pinctrl_data = {
	.irq_banks = ARRAY_SIZE(t536_irq_bank_map),
	.irq_bank_map = t536_irq_bank_map,
	.io_bias_cfg_variant = BIAS_VOLTAGE_NONE,
};

static int t536_pinctrl_probe(struct platform_device *pdev)
{
	return sunxi_pinctrl_dt_table_init(pdev, t536_nr_bank_pins,
					   t536_irq_bank_muxes,
					   &t536_pinctrl_data,
					   SUNXI_PINCTRL_NCAT3_REG_LAYOUT);
}

static const struct of_device_id t536_pinctrl_match[] = {
	{ .compatible = "allwinner,sun55i-t536-pinctrl", },
	{}
};

static struct platform_driver t536_pinctrl_driver = {
	.probe	= t536_pinctrl_probe,
	.driver	= {
		.name		= "sun55i-t536-pinctrl",
		.of_match_table	= t536_pinctrl_match,
	},
};
builtin_platform_driver(t536_pinctrl_driver);
