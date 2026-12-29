/* SPDX-License-Identifier: (GPL-2.0 OR MIT) */
/* Copyright (c) 2026 Espressif Systems (Shanghai) Co. Ltd. */

#ifndef ESP32S31_RESET_H
#define ESP32S31_RESET_H

/*
 * Ids are dense from zero and index the provider's descriptor table directly.
 * New resets append at the next free id: they are devicetree ABI, so an id may
 * not be renumbered or reused for a different reset once a dtb references it.
 */

/* IO_MUX reset (HP_SYS_CLKRST IOMUX_CTRL0) */
#define ESP_S31_RST_IOMUX	0
/* I2C0 reset (HP_SYS_CLKRST I2C0_CTRL0) */
#define ESP_S31_RST_I2C0	1
/* I2C1 reset (HP_SYS_CLKRST I2C1_CTRL0) */
#define ESP_S31_RST_I2C1	2
/* EMAC controller reset (CNNT_SYS HP_EMAC_CTRL) */
#define ESP_S31_RST_EMAC	3
/* USB OTG-HS PHY, AHB and APB resets (CNNT_SYS USB_OTG20_CTRL) */
#define ESP_S31_RST_USB_OTGHS	4
/* PCNT0 reset (HP_SYS_CLKRST PCNT_CTRL0) */
#define ESP_S31_RST_PCNT0	5
/* PCNT1 reset (HP_SYS_CLKRST PCNT_CTRL0) */
#define ESP_S31_RST_PCNT1	6
/* SDMMC controller reset (CNNT_SYS HP_SDMMC_CTRL) */
#define ESP_S31_RST_SDMMC	7
/* SAR ADC reset (LP_PERI_CLKRST ADC_CTRL) */
#define ESP_S31_RST_ADC		8
/* I2S0 reset (HP_SYS_CLKRST I2S0_CTRL0) */
#define ESP_S31_RST_I2S0	9
/* I2S1 reset (HP_SYS_CLKRST I2S1_CTRL0) */
#define ESP_S31_RST_I2S1	10
/* AHB DMA reset (HP_SYS_CLKRST AHB_PDMA_CTRL0) */
#define ESP_S31_RST_AHB_DMA	11
/* AXI DMA reset (HP_SYS_CLKRST AXI_PDMA_CTRL0) */
#define ESP_S31_RST_AXI_DMA	12
/* LCD_CAM APB and core resets (HP_SYS_CLKRST LCDCAM_CTRL0) */
#define ESP_S31_RST_LCDCAM	13
/* TRNG reset (LP_PERI_CLKRST RNG_CTRL) */
#define ESP_S31_RST_RNG		14
/* Temperature sensor reset (LP_PERI_CLKRST TSENS_CTRL) */
#define ESP_S31_RST_TSENS	15
/* GPSPI2 reset (HP_SYS_CLKRST GPSPI2_CTRL0) */
#define ESP_S31_RST_SPI2	16
/* GPSPI3 reset (HP_SYS_CLKRST GPSPI3_CTRL0) */
#define ESP_S31_RST_SPI3	17
/* LEDC0 reset (HP_SYS_CLKRST LEDC_CTRL0) */
#define ESP_S31_RST_LEDC0	18
/* LEDC1 reset (HP_SYS_CLKRST LEDC_CTRL0) */
#define ESP_S31_RST_LEDC1	19
/* TWAI0 reset (HP_SYS_CLKRST TWAI0_CTRL0) */
#define ESP_S31_RST_TWAI0	20
/* TWAI1 reset (HP_SYS_CLKRST TWAI1_CTRL0) */
#define ESP_S31_RST_TWAI1	21
/* MCPWM0 reset (HP_SYS_CLKRST MCPWM0_CTRL0) */
#define ESP_S31_RST_MCPWM0	22
/* MCPWM1 reset (HP_SYS_CLKRST MCPWM1_CTRL0) */
#define ESP_S31_RST_MCPWM1	23
/* MCPWM2 reset (HP_SYS_CLKRST MCPWM2_CTRL0) */
#define ESP_S31_RST_MCPWM2	24
/* MCPWM3 reset (HP_SYS_CLKRST MCPWM3_CTRL0) */
#define ESP_S31_RST_MCPWM3	25

#define ESP_S31_RST_NUM		26

#endif /* ESP32S31_RESET_H */
