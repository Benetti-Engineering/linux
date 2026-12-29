/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Espressif ESP32-S31 LCD_CAM controller: what its two halves share
 *
 * Copyright (C) 2026 Benetti Engineering sas
 */

#ifndef __LINUX_MFD_ESP32S31_LCD_CAM_H
#define __LINUX_MFD_ESP32S31_LCD_CAM_H

#include <linux/bits.h>

/*
 * The interrupt registers. Each half only touches its own bits: the enable
 * register with regmap_update_bits(), the clear register takes ones.
 */
#define ESP_LCD_CAM_INT_ENA		0x64
#define ESP_LCD_CAM_INT_ST		0x6c
#define ESP_LCD_CAM_INT_CLR		0x70
#define ESP_LCD_CAM_INT_LCD_VSYNC	BIT(0)
#define ESP_LCD_CAM_INT_LCD_TRANS_DONE	BIT(1)
#define ESP_LCD_CAM_INT_CAM_VSYNC	BIT(2)
#define ESP_LCD_CAM_INT_CAM_HS		BIT(3)
#define ESP_LCD_CAM_INT_LCD_UNDERRUN	BIT(4)
#define ESP_LCD_CAM_INT_CAM_OVERFLOW	BIT(5)
#define ESP_LCD_CAM_INT_ALL		GENMASK(5, 0)

#endif /* __LINUX_MFD_ESP32S31_LCD_CAM_H */
