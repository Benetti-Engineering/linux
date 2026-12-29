/* SPDX-License-Identifier: (GPL-2.0 OR MIT) */
/* Copyright (c) 2026 Espressif Systems (Shanghai) Co. Ltd. */

#ifndef ESP32S31_CLOCK_H
#define ESP32S31_CLOCK_H

/*
 * IDs are dense from zero and identify outputs of the clock provider.
 * New clocks append at the next free ID: they are devicetree ABI, so an ID may
 * not be renumbered or reused for a different clock once a DTB references it.
 */

/* IO_MUX APB bus clock (HP_SYS_CLKRST IOMUX_CTRL0) */
#define ESP_S31_CLK_IOMUX_APB	0
/* IO_MUX function clock (HP_SYS_CLKRST IOMUX_CTRL0) */
#define ESP_S31_CLK_IOMUX	1
/* I2C0 APB bus clock (HP_SYS_CLKRST I2C0_CTRL0) */
#define ESP_S31_CLK_I2C0_APB	2
/* I2C0 module clock, source mux and divider (HP_SYS_CLKRST I2C0_CTRL0) */
#define ESP_S31_CLK_I2C0	3
/* I2C1 APB bus clock (HP_SYS_CLKRST I2C1_CTRL0) */
#define ESP_S31_CLK_I2C1_APB	4
/* I2C1 module clock, source mux and divider (HP_SYS_CLKRST I2C1_CTRL0) */
#define ESP_S31_CLK_I2C1	5
/* EMAC system clock (HP_SYS_CLKRST EMAC_CTRL0) */
#define ESP_S31_CLK_EMAC_SYS	6
/* EMAC RGMII reference clock, source mux, gate and divider (CNNT_SYS HP_EMAC_REF_CTRL) */
#define ESP_S31_CLK_EMAC_REF	7
/* USB OTG-HS APB and system clocks (HP_SYS_CLKRST USB_OTGHS_CTRL0) */
#define ESP_S31_CLK_USB_OTGHS_BUS	8
/* USB OTG-HS PHY reference clock (CNNT_SYS USB_OTG20_CTRL) */
#define ESP_S31_CLK_USB_OTGHS_PHYREF	9
/* EMAC PTP reference clock (CNNT_SYS HP_EMAC_PTP_CTRL) */
#define ESP_S31_CLK_EMAC_PTP	10
/* PCNT0 APB bus clock (HP_SYS_CLKRST PCNT_CTRL0) */
#define ESP_S31_CLK_PCNT0_APB	11
/* PCNT1 APB bus clock (HP_SYS_CLKRST PCNT_CTRL0) */
#define ESP_S31_CLK_PCNT1_APB	12
/* SDMMC bus interface clock (HP_SYS_CLKRST SDIO_HOST_CTRL0) */
#define ESP_S31_CLK_SDMMC_BIU	13
/* CPU PLL, derived from the external crystal */
#define ESP_S31_CLK_CPLL	14
/* Main PLL, derived from the external crystal */
#define ESP_S31_CLK_MPLL	15
/* Internal fast RC oscillator */
#define ESP_S31_CLK_RC_FAST	16
/* Fixed 240 MHz output derived from BBPLL */
#define ESP_S31_CLK_PLL_F240M	17
/* CPU root source mux */
#define ESP_S31_CLK_HP_ROOT	18
/* CPU clock, including its integer/fractional divider */
#define ESP_S31_CLK_CPU		19
/* System clock derived from the CPU clock */
#define ESP_S31_CLK_SYS		20
/* High-performance APB clock derived from the system clock */
#define ESP_S31_CLK_APB		21
/* SAR ADC clock, source mux, gate and divider (LP_PERI_CLKRST ADC_CTRL) */
#define ESP_S31_CLK_ADC		22
/* I2S0 APB bus clock (HP_SYS_CLKRST I2S0_CTRL0) */
#define ESP_S31_CLK_I2S0_APB	23
/* I2S1 APB bus clock (HP_SYS_CLKRST I2S1_CTRL0) */
#define ESP_S31_CLK_I2S1_APB	24
/* AHB DMA system clock (HP_SYS_CLKRST AHB_PDMA_CTRL0) */
#define ESP_S31_CLK_AHB_DMA	25
/* AXI DMA system clock (HP_SYS_CLKRST AXI_PDMA_CTRL0) */
#define ESP_S31_CLK_AXI_DMA	26
/* Fixed 160 MHz output derived from BBPLL */
#define ESP_S31_CLK_PLL_F160M	27
/* LCD_CAM APB and system clocks (HP_SYS_CLKRST LCDCAM_CTRL0) */
#define ESP_S31_CLK_LCDCAM_BUS	28
/* LCD_CAM core clock, shared by the LCD and the camera (HP_SYS_CLKRST LCDCAM_LCDCAM_CTRL0) */
#define ESP_S31_CLK_LCDCAM	29
/* LCD module clock, source mux, gate and divider (HP_SYS_CLKRST LCDCAM_LCD_CTRL0) */
#define ESP_S31_CLK_LCD		30
/* Low-power slow clock, as selected by firmware (LP_AON_CLKRST ROOT_CLK_CONF) */
#define ESP_S31_CLK_LP_SLOW	31
/* TRNG bus clock (LP_PERI_CLKRST RNG_CTRL) */
#define ESP_S31_CLK_RNG		32
/* Temperature sensor bus clock (LP_PERI_CLKRST TSENS_CTRL) */
#define ESP_S31_CLK_TSENS	33
/* GPSPI2 system and APB bus clocks (HP_SYS_CLKRST GPSPI2_CTRL0) */
#define ESP_S31_CLK_SPI2_BUS	34
/* GPSPI2 module clock, source mux, gates and divider (HP_SYS_CLKRST GPSPI2_CTRL0) */
#define ESP_S31_CLK_SPI2	35
/* GPSPI3 system and APB bus clocks (HP_SYS_CLKRST GPSPI3_CTRL0) */
#define ESP_S31_CLK_SPI3_BUS	36
/* GPSPI3 module clock, source mux, gates and divider (HP_SYS_CLKRST GPSPI3_CTRL0) */
#define ESP_S31_CLK_SPI3	37
/* LEDC0 APB bus clock (HP_SYS_CLKRST LEDC_CTRL0) */
#define ESP_S31_CLK_LEDC0_APB	38
/* LEDC0 module clock, source mux and gate (HP_SYS_CLKRST LEDC_CTRL0) */
#define ESP_S31_CLK_LEDC0	39
/* LEDC1 APB bus clock (HP_SYS_CLKRST LEDC_CTRL0) */
#define ESP_S31_CLK_LEDC1_APB	40
/* LEDC1 module clock, source mux and gate (HP_SYS_CLKRST LEDC_CTRL0) */
#define ESP_S31_CLK_LEDC1	41
/* Camera module clock, source mux, gate and divider (HP_SYS_CLKRST LCDCAM_CAM_CTRL0) */
#define ESP_S31_CLK_CAM		42
/* Fixed 80 MHz output derived from BBPLL */
#define ESP_S31_CLK_PLL_F80M	43
/* TWAI0 APB bus clock (HP_SYS_CLKRST TWAI0_CTRL0) */
#define ESP_S31_CLK_TWAI0_APB	44
/* TWAI0 module clock, source mux and gate (HP_SYS_CLKRST TWAI0_CTRL0) */
#define ESP_S31_CLK_TWAI0	45
/* TWAI1 APB bus clock (HP_SYS_CLKRST TWAI1_CTRL0) */
#define ESP_S31_CLK_TWAI1_APB	46
/* TWAI1 module clock, source mux and gate (HP_SYS_CLKRST TWAI1_CTRL0) */
#define ESP_S31_CLK_TWAI1	47
/* MCPWM0 APB bus clock (HP_SYS_CLKRST MCPWM0_CTRL0) */
#define ESP_S31_CLK_MCPWM0_APB	48
/* MCPWM0 module clock, source mux, gate and divider (HP_SYS_CLKRST MCPWM0_CTRL0) */
#define ESP_S31_CLK_MCPWM0	49
/* MCPWM1 APB bus clock (HP_SYS_CLKRST MCPWM1_CTRL0) */
#define ESP_S31_CLK_MCPWM1_APB	50
/* MCPWM1 module clock, source mux, gate and divider (HP_SYS_CLKRST MCPWM1_CTRL0) */
#define ESP_S31_CLK_MCPWM1	51
/* MCPWM2 APB bus clock (HP_SYS_CLKRST MCPWM2_CTRL0) */
#define ESP_S31_CLK_MCPWM2_APB	52
/* MCPWM2 module clock, source mux, gate and divider (HP_SYS_CLKRST MCPWM2_CTRL0) */
#define ESP_S31_CLK_MCPWM2	53
/* MCPWM3 APB bus clock (HP_SYS_CLKRST MCPWM3_CTRL0) */
#define ESP_S31_CLK_MCPWM3_APB	54
/* MCPWM3 module clock, source mux, gate and divider (HP_SYS_CLKRST MCPWM3_CTRL0) */
#define ESP_S31_CLK_MCPWM3	55

#define ESP_S31_CLK_NUM		56

#endif /* ESP32S31_CLOCK_H */
