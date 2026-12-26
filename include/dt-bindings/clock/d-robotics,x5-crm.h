/* SPDX-License-Identifier: (GPL-2.0-only OR BSD-2-Clause) */
/*
 * Clock IDs of the D-Robotics X5 clock and reset modules
 */

#ifndef _DT_BINDINGS_CLOCK_D_ROBOTICS_X5_CRM_H
#define _DT_BINDINGS_CLOCK_D_ROBOTICS_X5_CRM_H

/* Always-on CRM */
#define X5_AON_APB_CLK			0
#define X5_AON_MEM_NOC_CLK		1
#define X5_AON_RTC_CLK			2
#define X5_AON_PMU_CNT_CLK		3
#define X5_AON_PMU_PCLK			4
#define X5_AON_SRAM_CLK			5
#define X5_AON_GPIO_PCLK		6
#define X5_AON_RTC_PCLK			7
#define X5_AON_SLCR_PCLK		8

/* DSP CRM */
#define X5_DSP_PLL_P			0
#define X5_DSP_PLL_R			1
#define X5_DSP_NOC_CLK			2
#define X5_DSP_APB_CLK			3
#define X5_DSP_GPIO_PCLK		4
#define X5_DSP_UART_CLK			5
#define X5_DSP_I2C_PCLK			6
#define X5_DSP_SPI_PCLK			7
#define X5_I2S0_BCLK_GEN		8
#define X5_I2S0_MCLK_GEN		9
#define X5_I2S1_BCLK_GEN		10
#define X5_I2S1_MCLK_GEN		11
#define X5_I2S0_BCLK_DIV		12
#define X5_I2S0_MCLK_DIV		13
#define X5_I2S1_BCLK_DIV		14
#define X5_I2S1_MCLK_DIV		15
#define X5_I2S0_BCLK		16
#define X5_I2S0_MCLK		17
#define X5_I2S0_PCLK		18
#define X5_I2S1_BCLK		19
#define X5_I2S1_MCLK		20
#define X5_I2S1_PCLK		21
#define X5_DSP_DMA_AXI_CLK	22
#define X5_DSP_DMA_PCLK		23

/* HPS CRM */
#define X5_CPU_PLL_P			0
#define X5_CPU_PLL_R			1
#define X5_SYS0_PLL_P			2
#define X5_SYS0_PLL_R			3
#define X5_SYS1_PLL_P			4
#define X5_SYS1_PLL_R			5
#define X5_PIXEL_PLL_P			6
#define X5_PIXEL_PLL_R			7
#define X5_TOP_NOC_CLK			8
#define X5_GPU_NOC_CLK			9
#define X5_TOP_APB_CLK			10
#define X5_CPU_CORE_CLK			11
#define X5_CPU_SCLK			12
#define X5_CPU_PCLK			13
#define X5_CPU_ATCLK			14
#define X5_CPU_NOC_CLK			15
#define X5_WDT_PCLK			16
#define X5_WDT_TCLK			17
#define X5_HISPEED_CFG_PCLK		18
#define X5_GPU_GC820_CLK		19
#define X5_GPU_GC8000L_CLK		20
#define X5_GPU_GC820_ACLK		21
#define X5_GPU_GC8000L_ACLK		22
#define X5_GPU_PCLK			23
#define X5_GPU_NOC_PCLK			24
#define X5_HSIO_QSPI_BUS_CLK		25
#define X5_HSIO_QSPI_CORE_CLK		26
#define X5_HSIO_ENET_AXI_CLK		27
#define X5_HSIO_ENET_RGMII_CLK		28
#define X5_HSIO_ENET_PTP_REF_CLK	29
#define X5_HSIO_ENET_REF_CLK		30
#define X5_HSIO_ENET_PCLK		31
#define X5_HSIO_24M_CLK			32
#define X5_HSIO_EMMC_AXI_CLK		33
#define X5_HSIO_EMMC_CCLK		34
#define X5_HSIO_EMMC_ACLK		35
#define X5_HSIO_EMMC_HCLK		36
#define X5_HSIO_EMMC_BCLK		37
#define X5_HSIO_EMMC_TCLK		38
#define X5_HSIO_SD_AXI_CLK		39
#define X5_HSIO_SD_CCLK			40
#define X5_HSIO_SD_ACLK			41
#define X5_HSIO_SD_HCLK			42
#define X5_HSIO_SD_BCLK			43
#define X5_HSIO_SD_TCLK			44
#define X5_HSIO_SDIO_AXI_CLK		45
#define X5_HSIO_SDIO_CCLK		46
#define X5_HSIO_SDIO_ACLK		47
#define X5_HSIO_SDIO_HCLK		48
#define X5_HSIO_SDIO_BCLK		49
#define X5_HSIO_SDIO_TCLK		50
#define X5_HSIO_USB2_AXI_CLK		51
#define X5_HSIO_USB3_AXI_CLK		52
#define X5_HSIO_USB2_PCLK		53
#define X5_HSIO_USB3_PCLK		54
#define X5_HSIO_USB2_REF_CLK		55
#define X5_HSIO_USB3_REF_CLK		56
#define X5_HSIO_USB3_SUSPEND_CLK	57
#define X5_HSIO_GPIO0_PCLK		58
#define X5_HSIO_GPIO1_PCLK		59
#define X5_LSIO_UART1_CLK		60
#define X5_LSIO_UART2_CLK		61
#define X5_LSIO_UART3_CLK		62
#define X5_LSIO_UART4_CLK		63
#define X5_LSIO_UART5_CLK		64
#define X5_LSIO_UART6_CLK		65
#define X5_LSIO_UART7_CLK		66
#define X5_LSIO_UART1_PCLK		67
#define X5_LSIO_UART2_PCLK		68
#define X5_LSIO_UART3_PCLK		69
#define X5_LSIO_UART4_PCLK		70
#define X5_LSIO_UART5_PCLK		71
#define X5_LSIO_UART6_PCLK		72
#define X5_LSIO_UART7_PCLK		73
#define X5_LSIO_SPI0_CLK		74
#define X5_LSIO_SPI1_CLK		75
#define X5_LSIO_SPI2_CLK		76
#define X5_LSIO_SPI3_CLK		77
#define X5_LSIO_SPI4_CLK		78
#define X5_LSIO_SPI5_CLK		79
#define X5_LSIO_GPIO0_PCLK		80
#define X5_LSIO_GPIO1_PCLK		81
#define X5_LSIO_I2C0_PCLK		82
#define X5_LSIO_I2C1_PCLK		83
#define X5_LSIO_I2C2_PCLK		84
#define X5_LSIO_I2C3_PCLK		85
#define X5_LSIO_I2C4_PCLK		86
#define X5_LSIO_I2C5_PCLK		87
#define X5_LSIO_I2C6_PCLK		88
#define X5_LSIO_PWM0_PCLK		89
#define X5_LSIO_PWM1_PCLK		90
#define X5_LSIO_PWM2_PCLK		91
#define X5_LSIO_PWM3_PCLK		92
#define X5_LSIO_PCLK			93
#define X5_DISP_PLL_P			94
#define X5_DISP_PLL_R			95
#define X5_BT1120_PIXEL_CLK			96
#define X5_BT1120_ACLK			97
#define X5_BT1120_PCLK			98

#define X5_DC8000_PIXEL_CLK		99
#define X5_DC8000_ACLK			100
#define X5_DC8000_PCLK			101
#define X5_DMA_AXI_CLK			102
#define X5_DMA_PCLK			103
#define X5_PVT_PCLK			104
#define X5_SEC_APB_CLK			105
#define X5_LSIO_ADC_CLK			106
#define X5_LSIO_ADC_PCLK		107

#endif /* _DT_BINDINGS_CLOCK_D_ROBOTICS_X5_CRM_H */
