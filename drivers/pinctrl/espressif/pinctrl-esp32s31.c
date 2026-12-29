// SPDX-License-Identifier: GPL-2.0
/*
 * ESP32-S31 SoC data for the Espressif pinctrl driver.
 *
 * Copyright (C) 2026 Espressif Systems (Shanghai) Co. Ltd.
 *
 * Every pad has one IO_MUX register selecting one of eight functions, plus the
 * pad settings (input buffer, pulls, drive strength) in the same word. Function
 * 1 is the GPIO matrix, a crossbar that reaches any peripheral signal from any
 * pad, so most functions here are a matrix routing rather than a direct mux.
 */

#include <linux/errno.h>
#include <dt-bindings/pinctrl/esp32s31-iomux.h>
#include "pinctrl-esp.h"

/*
 * 54 user-available HP GPIO pins: 0-25, 33-40, 42-61. GPIO 26-32 are
 * dedicated to external flash, GPIO 29/41/62 are reserved (not bonded out).
 * pin_count must still equal the highest GPIO number + 1 so that per-pin
 * register addressing (pin * stride) works for every valid pin.
 */
#define S31_PIN_COUNT			62

/*
 * IO_MUX pad register: one per pad, in GPIO order, from the start of the
 * window. The field positions differ from the other SoCs in this family --
 * they are not interchangeable.
 */
#define S31_MUX_MODE_MASK		(0x7U << 12)
#define S31_FUN_DRV_M			(0x3U << 10)
#define S31_FUN_IE			BIT(9)
#define S31_FUN_PU			BIT(8)
#define S31_FUN_PD			BIT(7)

/* Registers in the GPIO matrix window, which the GPIO controller owns. */
#define S31_GPIO_PIN_REG_BASE		0xF4
#define S31_GPIO_PIN_PAD_DRIVER		BIT(2)

#define S31_MATRIX_IN_SEL_CFG_OFFSET	0x2F4
#define S31_MATRIX_OUT_SEL_CFG_OFFSET	0xAF4
#define S31_MATRIX_SIG_IN_SEL		BIT(9)

/* CNNT_IO_MUX_CTRL_REG: the per-subsystem DED_SEL bits. */
#define S31_CNNT_CTRL			0x3F4
#define S31_SDIO_PAD_PIN_CTRL_DED_SEL	BIT(0)
#define S31_GMAC_PAD_PIN_CTRL_DED_SEL	BIT(1)

/*
 * CNNT IO MUX per-pad registers, one per dedicated pad, in a single dense block
 * from GPIO13: GMAC GPIO13..GPIO19 at 0x00..0x18, SDIO GPIO20..GPIO25 at
 * 0x1C..0x30 -- i.e. (pin - 13) * 4 throughout. The electrical fields differ
 * from the IO_MUX pad word (there is no MCU_SEL) and take effect only while the
 * subsystem's DED_SEL selects the dedicated path.
 */
#define S31_CNNT_FUN_WPD		BIT(6)
#define S31_CNNT_FUN_WPU		BIT(7)
#define S31_CNNT_FUN_IE			BIT(8)
#define S31_CNNT_FUN_DRV		(0x3U << 9)
#define S31_CNNT_FIRST_PIN		13
#define S31_CNNT_GMAC_FIRST_PIN		13
#define S31_CNNT_GMAC_LAST_PIN		19
#define S31_CNNT_SDIO_FIRST_PIN		20
#define S31_CNNT_SDIO_LAST_PIN		25

/* In the USB-Serial/JTAG block, reached through its syscon. */
#define S31_USB_JTAG_CONF0		0x18
#define S31_USB_JTAG_PAD_ENABLE		BIT(14)
#define S31_USB_PHY0_DM_GPIO		33
#define S31_USB_PHY0_DP_GPIO		34

/*
 * Only user-available pins are registered with pinctrl. GPIO 26-32 (flash),
 * 29 (reserved), 41 (reserved) and 62 (reserved) are omitted.
 */
static const struct pinctrl_pin_desc esp32s31_pins[] = {
	ESP_PIN_DESC(0),  ESP_PIN_DESC(1),  ESP_PIN_DESC(2),  ESP_PIN_DESC(3),
	ESP_PIN_DESC(4),  ESP_PIN_DESC(5),  ESP_PIN_DESC(6),  ESP_PIN_DESC(7),
	ESP_PIN_DESC(8),  ESP_PIN_DESC(9),  ESP_PIN_DESC(10), ESP_PIN_DESC(11),
	ESP_PIN_DESC(12), ESP_PIN_DESC(13), ESP_PIN_DESC(14), ESP_PIN_DESC(15),
	ESP_PIN_DESC(16), ESP_PIN_DESC(17), ESP_PIN_DESC(18), ESP_PIN_DESC(19),
	ESP_PIN_DESC(20), ESP_PIN_DESC(21), ESP_PIN_DESC(22), ESP_PIN_DESC(23),
	ESP_PIN_DESC(24), ESP_PIN_DESC(25),
	/* GPIO 26-32: flash-dedicated, omitted */
	ESP_PIN_DESC(33), ESP_PIN_DESC(34), ESP_PIN_DESC(35),
	ESP_PIN_DESC(36), ESP_PIN_DESC(37), ESP_PIN_DESC(38), ESP_PIN_DESC(39),
	ESP_PIN_DESC(40),
	/* GPIO 41: reserved (not bonded), omitted */
	ESP_PIN_DESC(42), ESP_PIN_DESC(43),
	ESP_PIN_DESC(44), ESP_PIN_DESC(45), ESP_PIN_DESC(46), ESP_PIN_DESC(47),
	ESP_PIN_DESC(48), ESP_PIN_DESC(49), ESP_PIN_DESC(50), ESP_PIN_DESC(51),
	ESP_PIN_DESC(52), ESP_PIN_DESC(53), ESP_PIN_DESC(54), ESP_PIN_DESC(55),
	ESP_PIN_DESC(56), ESP_PIN_DESC(57), ESP_PIN_DESC(58), ESP_PIN_DESC(59),
	ESP_PIN_DESC(60), ESP_PIN_DESC(61),
};

/*
 * The GPIO matrix window is owned by the GPIO controller. A gpio-ranges
 * dependency means the GPIO driver waits for pinctrl, so pinctrl cannot also
 * wait for the GPIO driver's regmap. The window is mapped directly without
 * claiming, so both drivers can reach their respective register subsets.
 * Concurrent RMW on GPIO_PINn_REG is serialized by esp_gpio_pin_reg_lock.
 */
static const struct esp_region esp32s31_regions[] = {
	{ .id = ESP_REGMAP_MUX,    .dt_name = "iomux" },
	{ .id = ESP_REGMAP_MATRIX, .dt_name = "matrix", .shared = true },
	/* Without it GPIO33/34 are left to USB-Serial/JTAG. */
	{ .id = ESP_REGMAP_USB_JTAG, .syscon = "esp,usb-jtag", .optional = true },
	{ .id = ESP_REGMAP_CNNT, .dt_name = "cnnt", .optional = true },
};

static const struct esp_mux_layer esp32s31_layers[ESP_FIELD_MAX] = {
	[ESP_FIELD_FUNC]       = { ESP_REGMAP_MUX, 0, 4, S31_MUX_MODE_MASK },
	[ESP_FIELD_IE]         = { ESP_REGMAP_MUX, 0, 4, S31_FUN_IE },
	[ESP_FIELD_PULL_UP]    = { ESP_REGMAP_MUX, 0, 4, S31_FUN_PU },
	[ESP_FIELD_PULL_DOWN]  = { ESP_REGMAP_MUX, 0, 4, S31_FUN_PD },
	[ESP_FIELD_DRIVE]      = { ESP_REGMAP_MUX, 0, 4, S31_FUN_DRV_M },
	[ESP_FIELD_OPEN_DRAIN] = { ESP_REGMAP_MATRIX, S31_GPIO_PIN_REG_BASE, 4,
				   S31_GPIO_PIN_PAD_DRIVER },
};

/*
 * The CNNT dedicated pads (GMAC GPIO13-19, SDIO GPIO20-25) have no function in
 * the IO_MUX -- their signals reach the peripheral only through the dedicated
 * path -- so when that path is selected their pinconf lands in the CNNT pad
 * registers, not the IO_MUX pad word. One dense block from GPIO13, so a single
 * layer set (first_pin 13, base 0) addresses both subsystems. Same field set as
 * above minus the mux (there is no MCU_SEL here) and open-drain.
 */
static const struct esp_mux_layer esp32s31_cnnt_layers[ESP_FIELD_MAX] = {
	[ESP_FIELD_IE]        = { ESP_REGMAP_CNNT, 0, 4, S31_CNNT_FUN_IE,
				  S31_CNNT_FIRST_PIN },
	[ESP_FIELD_PULL_UP]   = { ESP_REGMAP_CNNT, 0, 4, S31_CNNT_FUN_WPU,
				  S31_CNNT_FIRST_PIN },
	[ESP_FIELD_PULL_DOWN] = { ESP_REGMAP_CNNT, 0, 4, S31_CNNT_FUN_WPD,
				  S31_CNNT_FIRST_PIN },
	[ESP_FIELD_DRIVE]     = { ESP_REGMAP_CNNT, 0, 4, S31_CNNT_FUN_DRV,
				  S31_CNNT_FIRST_PIN },
};

enum esp32s31_owner {
	S31_OWNER_USB_JTAG,
	S31_OWNER_CNNT_GMAC,
	S31_OWNER_CNNT_SDIO,
};

/*
 * GPIO33/34 are the USB PHY's D-/D+, held by USB-Serial/JTAG while its pad
 * enable is set. No function names that owner, so muxing either pad loses the
 * port until reset.
 *
 * The two CNNT subsystems each have a DED_SEL bit in the CNNT control
 * register. GMAC and SDIO functions name their corresponding owners.
 */
static const struct esp_pad_owner esp32s31_owners[] = {
	[S31_OWNER_USB_JTAG] = {
		.first_pin	= S31_USB_PHY0_DM_GPIO,
		.last_pin	= S31_USB_PHY0_DP_GPIO,
		.map		= ESP_REGMAP_USB_JTAG,
		.reg		= S31_USB_JTAG_CONF0,
		.mask		= S31_USB_JTAG_PAD_ENABLE,
	},
	[S31_OWNER_CNNT_GMAC] = {
		.first_pin	= S31_CNNT_GMAC_FIRST_PIN,
		.last_pin	= S31_CNNT_GMAC_LAST_PIN,
		.map		= ESP_REGMAP_CNNT,
		.reg		= S31_CNNT_CTRL,
		.mask		= S31_GMAC_PAD_PIN_CTRL_DED_SEL,
		.layers		= esp32s31_cnnt_layers,
	},
	[S31_OWNER_CNNT_SDIO] = {
		.first_pin	= S31_CNNT_SDIO_FIRST_PIN,
		.last_pin	= S31_CNNT_SDIO_LAST_PIN,
		.map		= ESP_REGMAP_CNNT,
		.reg		= S31_CNNT_CTRL,
		.mask		= S31_SDIO_PAD_PIN_CTRL_DED_SEL,
		.layers		= esp32s31_cnnt_layers,
	},
};

/*
 * FUN_DRV register encoding to milliamps (TRM §1.20.2, IO_MUX_GPIOn_FUN_DRV).
 * The CNNT pad registers use the same two-bit encoding.
 */
static const unsigned int esp32s31_drv_mA[ESP_DRV_LEVELS_MAX] = { 5, 10, 20, 40 };

/*
 * Function table, indexed by the function id a pinmux cell carries. Which pad
 * carries a signal is a board fact and stays in the dts; only the routing a
 * function needs is described here.
 */
static const struct esp_pin_function esp32s31_functions[] = {
	[ESP_FUNC_S31_I2C0_SCL_ID] = { GPIO_FUNC_GPIO, I2C0_SCL_PAD_IN_IDX,
				       I2C0_SCL_PAD_OUT_IDX },
	[ESP_FUNC_S31_I2C0_SDA_ID] = { GPIO_FUNC_GPIO, I2C0_SDA_PAD_IN_IDX,
				       I2C0_SDA_PAD_OUT_IDX },
	[ESP_FUNC_S31_I2C1_SCL_ID] = { GPIO_FUNC_GPIO, I2C1_SCL_PAD_IN_IDX,
				       I2C1_SCL_PAD_OUT_IDX },
	[ESP_FUNC_S31_I2C1_SDA_ID] = { GPIO_FUNC_GPIO, I2C1_SDA_PAD_IN_IDX,
				       I2C1_SDA_PAD_OUT_IDX },
	/* TX pads take IO_MUX function 2; the RX/clock pads go to the CNNT owner. */
	[ESP_FUNC_S31_GMAC_ID] = { GPIO_FUNC_GMAC, ESP_FUNC_NONE, ESP_FUNC_NONE,
				   ESP_OWNER(S31_OWNER_CNNT_GMAC) },
	[ESP_FUNC_S31_GMII_MDC_ID] = { GPIO_FUNC_GPIO, ESP_FUNC_NONE,
				       GMII_MDC_PAD_OUT_IDX },
	[ESP_FUNC_S31_GMII_MDIO_ID] = { GPIO_FUNC_GPIO, GMII_MDI_PAD_IN_IDX,
					GMII_MDO_PAD_OUT_IDX },
#define S31_PCNT_IN(sig) { GPIO_FUNC_GPIO, (sig), ESP_FUNC_NONE }
	[ESP_FUNC_S31_PCNT0_U0_SIG_CH0_ID]  = S31_PCNT_IN(PCNT0_SIG_CH0_IN0_IDX),
	[ESP_FUNC_S31_PCNT0_U0_SIG_CH1_ID]  = S31_PCNT_IN(PCNT0_SIG_CH1_IN0_IDX),
	[ESP_FUNC_S31_PCNT0_U0_CTRL_CH0_ID] = S31_PCNT_IN(PCNT0_CTRL_CH0_IN0_IDX),
	[ESP_FUNC_S31_PCNT0_U0_CTRL_CH1_ID] = S31_PCNT_IN(PCNT0_CTRL_CH1_IN0_IDX),
	[ESP_FUNC_S31_PCNT0_U1_SIG_CH0_ID]  = S31_PCNT_IN(PCNT0_SIG_CH0_IN1_IDX),
	[ESP_FUNC_S31_PCNT0_U1_SIG_CH1_ID]  = S31_PCNT_IN(PCNT0_SIG_CH1_IN1_IDX),
	[ESP_FUNC_S31_PCNT0_U1_CTRL_CH0_ID] = S31_PCNT_IN(PCNT0_CTRL_CH0_IN1_IDX),
	[ESP_FUNC_S31_PCNT0_U1_CTRL_CH1_ID] = S31_PCNT_IN(PCNT0_CTRL_CH1_IN1_IDX),
	[ESP_FUNC_S31_PCNT0_U2_SIG_CH0_ID]  = S31_PCNT_IN(PCNT0_SIG_CH0_IN2_IDX),
	[ESP_FUNC_S31_PCNT0_U2_SIG_CH1_ID]  = S31_PCNT_IN(PCNT0_SIG_CH1_IN2_IDX),
	[ESP_FUNC_S31_PCNT0_U2_CTRL_CH0_ID] = S31_PCNT_IN(PCNT0_CTRL_CH0_IN2_IDX),
	[ESP_FUNC_S31_PCNT0_U2_CTRL_CH1_ID] = S31_PCNT_IN(PCNT0_CTRL_CH1_IN2_IDX),
	[ESP_FUNC_S31_PCNT0_U3_SIG_CH0_ID]  = S31_PCNT_IN(PCNT0_SIG_CH0_IN3_IDX),
	[ESP_FUNC_S31_PCNT0_U3_SIG_CH1_ID]  = S31_PCNT_IN(PCNT0_SIG_CH1_IN3_IDX),
	[ESP_FUNC_S31_PCNT0_U3_CTRL_CH0_ID] = S31_PCNT_IN(PCNT0_CTRL_CH0_IN3_IDX),
	[ESP_FUNC_S31_PCNT0_U3_CTRL_CH1_ID] = S31_PCNT_IN(PCNT0_CTRL_CH1_IN3_IDX),
	[ESP_FUNC_S31_PCNT1_U0_SIG_CH0_ID]  = S31_PCNT_IN(PCNT1_SIG_CH0_IN0_IDX),
	[ESP_FUNC_S31_PCNT1_U0_SIG_CH1_ID]  = S31_PCNT_IN(PCNT1_SIG_CH1_IN0_IDX),
	[ESP_FUNC_S31_PCNT1_U0_CTRL_CH0_ID] = S31_PCNT_IN(PCNT1_CTRL_CH0_IN0_IDX),
	[ESP_FUNC_S31_PCNT1_U0_CTRL_CH1_ID] = S31_PCNT_IN(PCNT1_CTRL_CH1_IN0_IDX),
	[ESP_FUNC_S31_PCNT1_U1_SIG_CH0_ID]  = S31_PCNT_IN(PCNT1_SIG_CH0_IN1_IDX),
	[ESP_FUNC_S31_PCNT1_U1_SIG_CH1_ID]  = S31_PCNT_IN(PCNT1_SIG_CH1_IN1_IDX),
	[ESP_FUNC_S31_PCNT1_U1_CTRL_CH0_ID] = S31_PCNT_IN(PCNT1_CTRL_CH0_IN1_IDX),
	[ESP_FUNC_S31_PCNT1_U1_CTRL_CH1_ID] = S31_PCNT_IN(PCNT1_CTRL_CH1_IN1_IDX),
	[ESP_FUNC_S31_PCNT1_U2_SIG_CH0_ID]  = S31_PCNT_IN(PCNT1_SIG_CH0_IN2_IDX),
	[ESP_FUNC_S31_PCNT1_U2_SIG_CH1_ID]  = S31_PCNT_IN(PCNT1_SIG_CH1_IN2_IDX),
	[ESP_FUNC_S31_PCNT1_U2_CTRL_CH0_ID] = S31_PCNT_IN(PCNT1_CTRL_CH0_IN2_IDX),
	[ESP_FUNC_S31_PCNT1_U2_CTRL_CH1_ID] = S31_PCNT_IN(PCNT1_CTRL_CH1_IN2_IDX),
	[ESP_FUNC_S31_PCNT1_U3_SIG_CH0_ID]  = S31_PCNT_IN(PCNT1_SIG_CH0_IN3_IDX),
	[ESP_FUNC_S31_PCNT1_U3_SIG_CH1_ID]  = S31_PCNT_IN(PCNT1_SIG_CH1_IN3_IDX),
	[ESP_FUNC_S31_PCNT1_U3_CTRL_CH0_ID] = S31_PCNT_IN(PCNT1_CTRL_CH0_IN3_IDX),
	[ESP_FUNC_S31_PCNT1_U3_CTRL_CH1_ID] = S31_PCNT_IN(PCNT1_CTRL_CH1_IN3_IDX),
#undef S31_PCNT_IN
	[ESP_FUNC_S31_SDMMC_ID] = { ESP_FUNC_NONE, ESP_FUNC_NONE,
				    ESP_FUNC_NONE,
				    ESP_OWNER(S31_OWNER_CNNT_SDIO) },
	/*
	 * The analog blocks tap the pad directly. IO_MUX mode 1 with no matrix
	 * signal keeps every digital peripheral off it; the group's pinconf
	 * turns the input buffer and the pulls off.
	 */
	[ESP_FUNC_S31_ANALOG_ID] = { GPIO_FUNC_GPIO, ESP_FUNC_NONE,
				     ESP_FUNC_NONE },
	/* I2S0 providing the clocks: every signal but the data input is an output. */
	[ESP_FUNC_S31_I2S0_MCLK_ID] = { GPIO_FUNC_GPIO, ESP_FUNC_NONE,
					I2S0_MCLK_PAD_OUT_IDX },
	[ESP_FUNC_S31_I2S0_BCK_ID] = { GPIO_FUNC_GPIO, ESP_FUNC_NONE,
				       I2S0_O_BCK_PAD_OUT_IDX },
	[ESP_FUNC_S31_I2S0_WS_ID] = { GPIO_FUNC_GPIO, ESP_FUNC_NONE,
				      I2S0_O_WS_PAD_OUT_IDX },
	[ESP_FUNC_S31_I2S0_DOUT_ID] = { GPIO_FUNC_GPIO, ESP_FUNC_NONE,
					I2S0_O_SD_PAD_OUT_IDX },
	[ESP_FUNC_S31_I2S0_DIN_ID] = { GPIO_FUNC_GPIO, I2S0_I_SD_PAD_IN_IDX,
				       ESP_FUNC_NONE },
	/* LCD_CAM driving an RGB panel: outputs only. */
#define S31_LCD_OUT(sig) { GPIO_FUNC_GPIO, ESP_FUNC_NONE, (sig) }
	[ESP_FUNC_S31_LCD_PCLK_ID]  = S31_LCD_OUT(LCD_PCLK_PAD_OUT_IDX),
	[ESP_FUNC_S31_LCD_DE_ID]    = S31_LCD_OUT(LCD_H_ENABLE_PAD_OUT_IDX),
	[ESP_FUNC_S31_LCD_HSYNC_ID] = S31_LCD_OUT(LCD_H_SYNC_PAD_OUT_IDX),
	[ESP_FUNC_S31_LCD_VSYNC_ID] = S31_LCD_OUT(LCD_V_SYNC_PAD_OUT_IDX),
	[ESP_FUNC_S31_LCD_DATA(0)]  = S31_LCD_OUT(LCD_DATA_OUT_PAD_OUT0_IDX),
	[ESP_FUNC_S31_LCD_DATA(1)]  = S31_LCD_OUT(LCD_DATA_OUT_PAD_OUT1_IDX),
	[ESP_FUNC_S31_LCD_DATA(2)]  = S31_LCD_OUT(LCD_DATA_OUT_PAD_OUT2_IDX),
	[ESP_FUNC_S31_LCD_DATA(3)]  = S31_LCD_OUT(LCD_DATA_OUT_PAD_OUT3_IDX),
	[ESP_FUNC_S31_LCD_DATA(4)]  = S31_LCD_OUT(LCD_DATA_OUT_PAD_OUT4_IDX),
	[ESP_FUNC_S31_LCD_DATA(5)]  = S31_LCD_OUT(LCD_DATA_OUT_PAD_OUT5_IDX),
	[ESP_FUNC_S31_LCD_DATA(6)]  = S31_LCD_OUT(LCD_DATA_OUT_PAD_OUT6_IDX),
	[ESP_FUNC_S31_LCD_DATA(7)]  = S31_LCD_OUT(LCD_DATA_OUT_PAD_OUT7_IDX),
	[ESP_FUNC_S31_LCD_DATA(8)]  = S31_LCD_OUT(LCD_DATA_OUT_PAD_OUT8_IDX),
	[ESP_FUNC_S31_LCD_DATA(9)]  = S31_LCD_OUT(LCD_DATA_OUT_PAD_OUT9_IDX),
	[ESP_FUNC_S31_LCD_DATA(10)] = S31_LCD_OUT(LCD_DATA_OUT_PAD_OUT10_IDX),
	[ESP_FUNC_S31_LCD_DATA(11)] = S31_LCD_OUT(LCD_DATA_OUT_PAD_OUT11_IDX),
	[ESP_FUNC_S31_LCD_DATA(12)] = S31_LCD_OUT(LCD_DATA_OUT_PAD_OUT12_IDX),
	[ESP_FUNC_S31_LCD_DATA(13)] = S31_LCD_OUT(LCD_DATA_OUT_PAD_OUT13_IDX),
	[ESP_FUNC_S31_LCD_DATA(14)] = S31_LCD_OUT(LCD_DATA_OUT_PAD_OUT14_IDX),
	[ESP_FUNC_S31_LCD_DATA(15)] = S31_LCD_OUT(LCD_DATA_OUT_PAD_OUT15_IDX),
	[ESP_FUNC_S31_LCD_DATA(16)] = S31_LCD_OUT(LCD_DATA_OUT_PAD_OUT16_IDX),
	[ESP_FUNC_S31_LCD_DATA(17)] = S31_LCD_OUT(LCD_DATA_OUT_PAD_OUT17_IDX),
	[ESP_FUNC_S31_LCD_DATA(18)] = S31_LCD_OUT(LCD_DATA_OUT_PAD_OUT18_IDX),
	[ESP_FUNC_S31_LCD_DATA(19)] = S31_LCD_OUT(LCD_DATA_OUT_PAD_OUT19_IDX),
	[ESP_FUNC_S31_LCD_DATA(20)] = S31_LCD_OUT(LCD_DATA_OUT_PAD_OUT20_IDX),
	[ESP_FUNC_S31_LCD_DATA(21)] = S31_LCD_OUT(LCD_DATA_OUT_PAD_OUT21_IDX),
	[ESP_FUNC_S31_LCD_DATA(22)] = S31_LCD_OUT(LCD_DATA_OUT_PAD_OUT22_IDX),
	[ESP_FUNC_S31_LCD_DATA(23)] = S31_LCD_OUT(LCD_DATA_OUT_PAD_OUT23_IDX),
#undef S31_LCD_OUT
	/*
	 * The general-purpose SPI controllers as a controller. MOSI is an input
	 * as well, for the 3-wire mode that reads on it.
	 */
#define S31_OUT(sig) { GPIO_FUNC_GPIO, ESP_FUNC_NONE, (sig) }
	[ESP_FUNC_S31_SPI2_CLK_ID]  = S31_OUT(SPI2_CK_PAD_OUT_IDX),
	[ESP_FUNC_S31_SPI2_MOSI_ID] = { GPIO_FUNC_GPIO, SPI2_D_PAD_IN_IDX,
					SPI2_D_PAD_OUT_IDX },
	[ESP_FUNC_S31_SPI2_MISO_ID] = { GPIO_FUNC_GPIO, SPI2_Q_PAD_IN_IDX,
					ESP_FUNC_NONE },
	[ESP_FUNC_S31_SPI2_CS(0)]   = S31_OUT(SPI2_CS_PAD_OUT_IDX),
	[ESP_FUNC_S31_SPI2_CS(1)]   = S31_OUT(SPI2_CS1_PAD_OUT_IDX),
	[ESP_FUNC_S31_SPI2_CS(2)]   = S31_OUT(SPI2_CS2_PAD_OUT_IDX),
	[ESP_FUNC_S31_SPI2_CS(3)]   = S31_OUT(SPI2_CS3_PAD_OUT_IDX),
	[ESP_FUNC_S31_SPI2_CS(4)]   = S31_OUT(SPI2_CS4_PAD_OUT_IDX),
	[ESP_FUNC_S31_SPI2_CS(5)]   = S31_OUT(SPI2_CS5_PAD_OUT_IDX),
	[ESP_FUNC_S31_SPI3_CLK_ID]  = S31_OUT(SPI3_CK_PAD_OUT_IDX),
	[ESP_FUNC_S31_SPI3_MOSI_ID] = { GPIO_FUNC_GPIO, SPI3_D_PAD_IN_IDX,
					SPI3_D_PAD_OUT_IDX },
	[ESP_FUNC_S31_SPI3_MISO_ID] = { GPIO_FUNC_GPIO, SPI3_Q_PAD_IN_IDX,
					ESP_FUNC_NONE },
	[ESP_FUNC_S31_SPI3_CS(0)]   = S31_OUT(SPI3_CS_PAD_OUT_IDX),
	[ESP_FUNC_S31_SPI3_CS(1)]   = S31_OUT(SPI3_CS1_PAD_OUT_IDX),
	[ESP_FUNC_S31_SPI3_CS(2)]   = S31_OUT(SPI3_CS2_PAD_OUT_IDX),
	/* The outputs of the LED PWM controllers. */
	[ESP_FUNC_S31_LEDC0_CH(0)] = S31_OUT(LEDC0_LS_SIG_OUT_PAD_OUT0_IDX),
	[ESP_FUNC_S31_LEDC0_CH(1)] = S31_OUT(LEDC0_LS_SIG_OUT_PAD_OUT1_IDX),
	[ESP_FUNC_S31_LEDC0_CH(2)] = S31_OUT(LEDC0_LS_SIG_OUT_PAD_OUT2_IDX),
	[ESP_FUNC_S31_LEDC0_CH(3)] = S31_OUT(LEDC0_LS_SIG_OUT_PAD_OUT3_IDX),
	[ESP_FUNC_S31_LEDC0_CH(4)] = S31_OUT(LEDC0_LS_SIG_OUT_PAD_OUT4_IDX),
	[ESP_FUNC_S31_LEDC0_CH(5)] = S31_OUT(LEDC0_LS_SIG_OUT_PAD_OUT5_IDX),
	[ESP_FUNC_S31_LEDC0_CH(6)] = S31_OUT(LEDC0_LS_SIG_OUT_PAD_OUT6_IDX),
	[ESP_FUNC_S31_LEDC0_CH(7)] = S31_OUT(LEDC0_LS_SIG_OUT_PAD_OUT7_IDX),
	[ESP_FUNC_S31_LEDC1_CH(0)] = S31_OUT(LEDC1_LS_SIG_OUT_PAD_OUT0_IDX),
	[ESP_FUNC_S31_LEDC1_CH(1)] = S31_OUT(LEDC1_LS_SIG_OUT_PAD_OUT1_IDX),
	[ESP_FUNC_S31_LEDC1_CH(2)] = S31_OUT(LEDC1_LS_SIG_OUT_PAD_OUT2_IDX),
	[ESP_FUNC_S31_LEDC1_CH(3)] = S31_OUT(LEDC1_LS_SIG_OUT_PAD_OUT3_IDX),
	[ESP_FUNC_S31_LEDC1_CH(4)] = S31_OUT(LEDC1_LS_SIG_OUT_PAD_OUT4_IDX),
	[ESP_FUNC_S31_LEDC1_CH(5)] = S31_OUT(LEDC1_LS_SIG_OUT_PAD_OUT5_IDX),
	[ESP_FUNC_S31_LEDC1_CH(6)] = S31_OUT(LEDC1_LS_SIG_OUT_PAD_OUT6_IDX),
	[ESP_FUNC_S31_LEDC1_CH(7)] = S31_OUT(LEDC1_LS_SIG_OUT_PAD_OUT7_IDX),
	/* LCD_CAM capturing from a sensor: inputs, but for the sensor clock. */
#define S31_IN(sig) { GPIO_FUNC_GPIO, (sig), ESP_FUNC_NONE }
	[ESP_FUNC_S31_CAM_XCLK_ID]  = S31_OUT(CAM_CLK_PAD_OUT_IDX),
	[ESP_FUNC_S31_CAM_PCLK_ID]  = S31_IN(CAM_PCLK_PAD_IN_IDX),
	[ESP_FUNC_S31_CAM_DE_ID]    = S31_IN(CAM_H_ENABLE_PAD_IN_IDX),
	[ESP_FUNC_S31_CAM_HSYNC_ID] = S31_IN(CAM_H_SYNC_PAD_IN_IDX),
	[ESP_FUNC_S31_CAM_VSYNC_ID] = S31_IN(CAM_V_SYNC_PAD_IN_IDX),
	[ESP_FUNC_S31_CAM_DATA(0)]  = S31_IN(CAM_DATA0_IN_PAD_IN_IDX),
	[ESP_FUNC_S31_CAM_DATA(1)]  = S31_IN(CAM_DATA1_IN_PAD_IN_IDX),
	[ESP_FUNC_S31_CAM_DATA(2)]  = S31_IN(CAM_DATA2_IN_PAD_IN_IDX),
	[ESP_FUNC_S31_CAM_DATA(3)]  = S31_IN(CAM_DATA3_IN_PAD_IN_IDX),
	[ESP_FUNC_S31_CAM_DATA(4)]  = S31_IN(CAM_DATA4_IN_PAD_IN_IDX),
	[ESP_FUNC_S31_CAM_DATA(5)]  = S31_IN(CAM_DATA5_IN_PAD_IN_IDX),
	[ESP_FUNC_S31_CAM_DATA(6)]  = S31_IN(CAM_DATA6_IN_PAD_IN_IDX),
	[ESP_FUNC_S31_CAM_DATA(7)]  = S31_IN(CAM_DATA7_IN_PAD_IN_IDX),
	[ESP_FUNC_S31_CAM_DATA(8)]  = S31_IN(CAM_DATA8_IN_PAD_IN_IDX),
	[ESP_FUNC_S31_CAM_DATA(9)]  = S31_IN(CAM_DATA9_IN_PAD_IN_IDX),
	[ESP_FUNC_S31_CAM_DATA(10)] = S31_IN(CAM_DATA10_IN_PAD_IN_IDX),
	[ESP_FUNC_S31_CAM_DATA(11)] = S31_IN(CAM_DATA11_IN_PAD_IN_IDX),
	[ESP_FUNC_S31_CAM_DATA(12)] = S31_IN(CAM_DATA12_IN_PAD_IN_IDX),
	[ESP_FUNC_S31_CAM_DATA(13)] = S31_IN(CAM_DATA13_IN_PAD_IN_IDX),
	[ESP_FUNC_S31_CAM_DATA(14)] = S31_IN(CAM_DATA14_IN_PAD_IN_IDX),
	[ESP_FUNC_S31_CAM_DATA(15)] = S31_IN(CAM_DATA15_IN_PAD_IN_IDX),
	/* The TWAI (CAN) controllers. */
	[ESP_FUNC_S31_TWAI0_TX_ID]  = S31_OUT(TWAI0_TX_IDX),
	[ESP_FUNC_S31_TWAI0_RX_ID]  = S31_IN(TWAI0_RX_IDX),
	[ESP_FUNC_S31_TWAI1_TX_ID]  = S31_OUT(TWAI1_TX_IDX),
	[ESP_FUNC_S31_TWAI1_RX_ID]  = S31_IN(TWAI1_RX_IDX),
	/* The motor control PWM controllers. */
	[ESP_FUNC_S31_MCPWM0_CH(0)] = S31_OUT(PWM0_CH0_A_PAD_OUT_IDX),
	[ESP_FUNC_S31_MCPWM0_CH(1)] = S31_OUT(PWM0_CH0_B_PAD_OUT_IDX),
	[ESP_FUNC_S31_MCPWM0_CH(2)] = S31_OUT(PWM0_CH1_A_PAD_OUT_IDX),
	[ESP_FUNC_S31_MCPWM0_CH(3)] = S31_OUT(PWM0_CH1_B_PAD_OUT_IDX),
	[ESP_FUNC_S31_MCPWM0_CH(4)] = S31_OUT(PWM0_CH2_A_PAD_OUT_IDX),
	[ESP_FUNC_S31_MCPWM0_CH(5)] = S31_OUT(PWM0_CH2_B_PAD_OUT_IDX),
	[ESP_FUNC_S31_MCPWM1_CH(0)] = S31_OUT(PWM1_CH0_A_PAD_OUT_IDX),
	[ESP_FUNC_S31_MCPWM1_CH(1)] = S31_OUT(PWM1_CH0_B_PAD_OUT_IDX),
	[ESP_FUNC_S31_MCPWM1_CH(2)] = S31_OUT(PWM1_CH1_A_PAD_OUT_IDX),
	[ESP_FUNC_S31_MCPWM1_CH(3)] = S31_OUT(PWM1_CH1_B_PAD_OUT_IDX),
	[ESP_FUNC_S31_MCPWM1_CH(4)] = S31_OUT(PWM1_CH2_A_PAD_OUT_IDX),
	[ESP_FUNC_S31_MCPWM1_CH(5)] = S31_OUT(PWM1_CH2_B_PAD_OUT_IDX),
	[ESP_FUNC_S31_MCPWM2_CH(0)] = S31_OUT(PWM2_CH0_A_PAD_OUT_IDX),
	[ESP_FUNC_S31_MCPWM2_CH(1)] = S31_OUT(PWM2_CH0_B_PAD_OUT_IDX),
	[ESP_FUNC_S31_MCPWM2_CH(2)] = S31_OUT(PWM2_CH1_A_PAD_OUT_IDX),
	[ESP_FUNC_S31_MCPWM2_CH(3)] = S31_OUT(PWM2_CH1_B_PAD_OUT_IDX),
	[ESP_FUNC_S31_MCPWM2_CH(4)] = S31_OUT(PWM2_CH2_A_PAD_OUT_IDX),
	[ESP_FUNC_S31_MCPWM2_CH(5)] = S31_OUT(PWM2_CH2_B_PAD_OUT_IDX),
	[ESP_FUNC_S31_MCPWM3_CH(0)] = S31_OUT(PWM3_CH0_A_PAD_OUT_IDX),
	[ESP_FUNC_S31_MCPWM3_CH(1)] = S31_OUT(PWM3_CH0_B_PAD_OUT_IDX),
	[ESP_FUNC_S31_MCPWM3_CH(2)] = S31_OUT(PWM3_CH1_A_PAD_OUT_IDX),
	[ESP_FUNC_S31_MCPWM3_CH(3)] = S31_OUT(PWM3_CH1_B_PAD_OUT_IDX),
	[ESP_FUNC_S31_MCPWM3_CH(4)] = S31_OUT(PWM3_CH2_A_PAD_OUT_IDX),
	[ESP_FUNC_S31_MCPWM3_CH(5)] = S31_OUT(PWM3_CH2_B_PAD_OUT_IDX),
#undef S31_IN
#undef S31_OUT
};

static int esp_s31_matrix_set_in(struct esp_pinctrl *epctl, u32 gpio, u32 signal)
{
	if (!epctl->regs[ESP_REGMAP_MATRIX])
		return -ENODEV;

	esp_region_write(epctl, ESP_REGMAP_MATRIX,
			 S31_MATRIX_IN_SEL_CFG_OFFSET + signal * 4,
			 gpio | S31_MATRIX_SIG_IN_SEL);
	dev_dbg(epctl->dev, "s31 matrix-in: signal %u <- gpio %u\n", signal, gpio);

	return 0;
}

static int esp_s31_matrix_set_out(struct esp_pinctrl *epctl, u32 gpio, u32 signal)
{
	if (!epctl->regs[ESP_REGMAP_MATRIX])
		return -ENODEV;

	esp_region_write(epctl, ESP_REGMAP_MATRIX,
			 S31_MATRIX_OUT_SEL_CFG_OFFSET + gpio * 4, signal);
	dev_dbg(epctl->dev, "s31 matrix-out: gpio %u <- signal %u\n", gpio, signal);

	return 0;
}

/*
 * A pad reaches gpiolib through the matrix like any other signal: mux mode 1
 * takes it to the crossbar, and output signal SIG_GPIO_OUT_IDX means "drive
 * this pad from GPIO_OUT" rather than from a peripheral.
 */
static int esp_s31_gpio_request(struct esp_pinctrl *epctl, unsigned int pin)
{
	esp_set_mux(epctl, pin, GPIO_FUNC_GPIO);

	return esp_s31_matrix_set_out(epctl, pin, SIG_GPIO_OUT_IDX);
}

const struct esp_pinctrl_soc esp32s31_soc = {
	.name		= "esp32s31",
	.pins		= esp32s31_pins,
	.npins		= ARRAY_SIZE(esp32s31_pins),
	.pin_count	= S31_PIN_COUNT,
	.regions	= esp32s31_regions,
	.nregions	= ARRAY_SIZE(esp32s31_regions),
	.layers		= esp32s31_layers,
	.functions	= esp32s31_functions,
	.nfunctions	= ARRAY_SIZE(esp32s31_functions),
	.drv_mA		= esp32s31_drv_mA,
	.ndrv_levels	= ARRAY_SIZE(esp32s31_drv_mA),
	.owners		= esp32s31_owners,
	.nowners	= ARRAY_SIZE(esp32s31_owners),
	.matrix_set_in	= esp_s31_matrix_set_in,
	.matrix_set_out	= esp_s31_matrix_set_out,
	.gpio_request	= esp_s31_gpio_request,
};
