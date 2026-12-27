/* SPDX-License-Identifier: GPL-2.0-only OR BSD-2-Clause */
/*
 * Bouffalo Lab BL808 reset IDs
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 */

#ifndef _DT_BINDINGS_RESET_BFLB_BL808_RESET_H
#define _DT_BINDINGS_RESET_BFLB_BL808_RESET_H

/* GLB: resets of the MCU domain */
#define RST_GLB_SDH		0
#define RST_GLB_USB		1
#define RST_GLB_EMAC		2
#define RST_GLB_UART0		3
#define RST_GLB_UART1		4
#define RST_GLB_UART2		5
#define RST_GLB_I2C0		6
#define RST_GLB_I2C1		7
#define RST_GLB_SPI0		8
#define RST_GLB_TIMER		9
#define RST_GLB_SEC_ENG		10
#define RST_GLB_PWM		11
#define RST_GLB_GPIP		12
#define RST_GLB_I2S		13
#define RST_GLB_PDM		14
#define RST_GLB_IR		15

/* MM_GLB: resets of the multimedia domain */
#define RST_MM_UART0		0
#define RST_MM_I2C0		1
#define RST_MM_I2C1		2
#define RST_MM_SPI		3

#endif
