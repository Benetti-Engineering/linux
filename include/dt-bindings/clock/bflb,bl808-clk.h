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

/* MM_GLB: clocks of the multimedia domain */
#define CLK_MM_XCLK		0
#define CLK_MM_UART		1
#define CLK_MM_UART0		2

#endif
