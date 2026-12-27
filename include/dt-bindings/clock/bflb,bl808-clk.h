/* SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause */
/*
 * Bouffalo Lab BL808 clock IDs
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 */

#ifndef _DT_BINDINGS_CLOCK_BFLB_BL808_CLK_H
#define _DT_BINDINGS_CLOCK_BFLB_BL808_CLK_H

/* GLB: clocks of the MCU domain */
#define CLK_GLB_WIFIPLL		0
#define CLK_GLB_WIFIPLL_DIV10	1
#define CLK_GLB_SDH		2
#define CLK_GLB_SDH_AHB		3
#define CLK_GLB_USB_AHB		4
#define CLK_GLB_EMAC_AHB	5
#define CLK_GLB_WIFIPLL_DIV6	6
#define CLK_GLB_UART		7
#define CLK_GLB_UART0		8
#define CLK_GLB_UART1		9
#define CLK_GLB_UART2		10
#define CLK_GLB_I2C		11
#define CLK_GLB_I2C0		12
#define CLK_GLB_I2C1		13
#define CLK_GLB_SPI		14
#define CLK_GLB_SPI0		15
#define CLK_GLB_SFLASH		16
#define CLK_GLB_TIMER		17
#define CLK_GLB_SEC_ENG		18
#define CLK_GLB_EFUSE		19
#define CLK_GLB_PWM		20
#define CLK_GLB_GPIP		21
#define CLK_GLB_ADC		22
#define CLK_GLB_DMA		23
#define CLK_GLB_DMA0		24
#define CLK_GLB_DMA2		25
#define CLK_GLB_I2S		26
#define CLK_GLB_I2S_REF		27
#define CLK_GLB_PDM		28
#define CLK_GLB_PDM_REF		29
#define CLK_GLB_IR		30
#define CLK_GLB_IR_REF		31
#define CLK_GLB_DAC		32

/* MM_GLB: clocks of the multimedia domain */
#define CLK_MM_XCLK		0
#define CLK_MM_UART		1
#define CLK_MM_UART0		2
#define CLK_MM_I2C0		3
#define CLK_MM_I2C1		4
#define CLK_MM_SPI		5

#endif
