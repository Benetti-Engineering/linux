// SPDX-License-Identifier: GPL-2.0-only
/*
 * D-Robotics X5 pin controller driver
 *
 * Each pad has one byte for its electrical configuration, in one of two
 * layouts, and most of them a 2-bit function selector in another register:
 *
 *	 | 7            | 6         | 5                   | 4:1   | 0       |
 * -----+--------------+-----------+---------------------+-------+---------|
 * 1.8V | -            | pull en   | pull select, 1 = up | drive | schmitt |
 * dual | (1.8V select)| pull up   | pull down           | drive | schmitt |
 *
 * The IO voltage of the dual voltage pads is selected for a whole bank of pads,
 * either by bit 31 of one of the pad registers, or, for the high speed pads, by
 * a register of the always-on controller.
 */

#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/err.h>
#include <linux/mfd/syscon.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/slab.h>

#include <linux/pinctrl/pinconf-generic.h>
#include <linux/pinctrl/pinconf.h>
#include <linux/pinctrl/pinctrl.h>
#include <linux/pinctrl/pinmux.h>

#include "core.h"
#include "pinctrl-utils.h"
#include "pinconf.h"
#include "pinmux.h"

#define X5_PAD_PULL_HI			BIT(6)
#define X5_PAD_PULL_LO			BIT(5)
#define X5_PAD_PULL			(X5_PAD_PULL_HI | X5_PAD_PULL_LO)
#define X5_PAD_DRIVE_SHIFT		1
#define X5_PAD_DRIVE			GENMASK(4, 1)
#define X5_PAD_SCHMITT			BIT(0)

#define X5_MUX_MASK			GENMASK(1, 0)

/* IO voltage of the high speed pads, in the always-on controller */
#define X5_HSIO_MS			0x40
#define X5_HSIO_MS_SD			1
#define X5_HSIO_MS_SD_HOST		BIT(0)

#define X5_NO_REG			0xffff
#define X5_NO_GPIO			0xff

/* Values of the power-source property */
#define X5_POWER_SD_HOST		0
#define X5_POWER_1V8			1800
#define X5_POWER_3V3			3300

#define X5_NUM_DRIVE			16

enum x5_pad_type {
	X5_PAD_AON,
	X5_PAD_1V8,
	X5_PAD_DUAL,
};

struct x5_pin {
	struct pinctrl_pin_desc desc;
	enum x5_pad_type type;
	u16 pad_reg;
	u16 mux_reg;
	u16 ms_reg;
	u8 pad_shift;
	u8 mux_shift;
	u8 ms_bit;
	u8 gpio_func;
};

struct x5_pinctrl_data {
	const struct x5_pin *pins;
	unsigned int npins;
	bool ms_in_aon;
};

struct x5_pinctrl {
	struct device *dev;
	struct pinctrl_dev *pctldev;
	struct pinctrl_desc desc;
	struct regmap *regmap;
	struct regmap *ms_regmap;
	const struct x5_pinctrl_data *data;
};

#define X5_PIN(_num, _name, _type, _pad, _pad_shift, _mux, _mux_shift,	\
	       _ms, _ms_bit, _gpio)					\
	{								\
		.desc = PINCTRL_PIN(_num, _name),			\
		.type = _type,						\
		.pad_reg = _pad,					\
		.pad_shift = _pad_shift,				\
		.mux_reg = _mux,					\
		.mux_shift = _mux_shift,				\
		.ms_reg = _ms,						\
		.ms_bit = _ms_bit,					\
		.gpio_func = _gpio,					\
	}

static const struct x5_pin x5_aon_pins[] = {
	X5_PIN(0, "aon_gpio0_pin0", X5_PAD_AON, 0x00, 0, X5_NO_REG, 0, X5_NO_REG, 0, 0),
	X5_PIN(1, "aon_gpio0_pin1", X5_PAD_AON, 0x00, 8, X5_NO_REG, 0, X5_NO_REG, 0, 0),
	X5_PIN(2, "aon_gpio0_pin2", X5_PAD_AON, 0x00, 16, X5_NO_REG, 0, X5_NO_REG, 0, 0),
	X5_PIN(3, "aon_gpio0_pin3", X5_PAD_AON, 0x00, 24, X5_NO_REG, 0, X5_NO_REG, 0, 0),
	X5_PIN(4, "aon_gpio0_pin4", X5_PAD_AON, 0x04, 0, X5_NO_REG, 0, X5_NO_REG, 0, 0),
	X5_PIN(5, "aon_env_vdd", X5_PAD_AON, 0x08, 24, 0x08, 8, X5_NO_REG, 0, 1),
	X5_PIN(6, "aon_env_cnn0", X5_PAD_AON, 0x0c, 0, 0x08, 10, X5_NO_REG, 0, 1),
	X5_PIN(7, "aon_env_cnn1", X5_PAD_AON, 0x0c, 8, 0x08, 12, X5_NO_REG, 0, 1),
	X5_PIN(8, "aon_pmic_en", X5_PAD_AON, 0x08, 0, X5_NO_REG, 0, X5_NO_REG, 0, X5_NO_GPIO),
	X5_PIN(9, "aon_hw_resetn", X5_PAD_AON, 0x0c, 16, X5_NO_REG, 0, X5_NO_REG, 0, X5_NO_GPIO),
	X5_PIN(10, "aon_resetn_out", X5_PAD_AON, 0x10, 0, X5_NO_REG, 0, X5_NO_REG, 0, X5_NO_GPIO),
	X5_PIN(11, "aon_irq_out", X5_PAD_AON, 0x10, 16, X5_NO_REG, 0, X5_NO_REG, 0, X5_NO_GPIO),
	/* Pads of the DSP subsystem */
	X5_PIN(12, "dsp_i2c7_scl", X5_PAD_1V8, 0x1c, 0, 0x34, 2, X5_NO_REG, 0, 1),
	X5_PIN(13, "dsp_i2c7_sda", X5_PAD_1V8, 0x1c, 8, 0x34, 0, X5_NO_REG, 0, 1),
	X5_PIN(14, "dsp_uart0_rxd", X5_PAD_1V8, 0x1c, 16, 0x38, 10, X5_NO_REG, 0, 1),
	X5_PIN(15, "dsp_uart0_txd", X5_PAD_1V8, 0x1c, 24, 0x38, 12, X5_NO_REG, 0, 1),
	X5_PIN(16, "dsp_i2s0_mclk", X5_PAD_1V8, 0x28, 0, 0x34, 8, X5_NO_REG, 0, 1),
	X5_PIN(17, "dsp_i2s0_sclk", X5_PAD_1V8, 0x20, 8, 0x34, 10, X5_NO_REG, 0, 1),
	X5_PIN(18, "dsp_i2s0_ws", X5_PAD_1V8, 0x20, 16, 0x34, 12, X5_NO_REG, 0, 1),
	X5_PIN(19, "dsp_i2s0_di", X5_PAD_1V8, 0x20, 24, 0x34, 4, X5_NO_REG, 0, 1),
	X5_PIN(20, "dsp_i2s0_do", X5_PAD_1V8, 0x20, 0, 0x34, 6, X5_NO_REG, 0, 1),
	X5_PIN(21, "dsp_i2s1_mclk", X5_PAD_DUAL, 0x28, 8, 0x34, 18, 0x24, 31, 1),
	X5_PIN(22, "dsp_i2s1_sclk", X5_PAD_DUAL, 0x24, 8, 0x34, 20, 0x24, 31, 1),
	X5_PIN(23, "dsp_i2s1_ws", X5_PAD_DUAL, 0x24, 16, 0x34, 22, 0x24, 31, 1),
	X5_PIN(24, "dsp_i2s1_di", X5_PAD_DUAL, 0x24, 24, 0x34, 14, 0x24, 31, 1),
	X5_PIN(25, "dsp_i2s1_do", X5_PAD_DUAL, 0x24, 0, 0x34, 16, 0x24, 31, 1),
	X5_PIN(26, "dsp_pdm_cko", X5_PAD_1V8, 0x28, 16, 0x34, 24, X5_NO_REG, 0, 1),
	X5_PIN(27, "dsp_pdm_in0", X5_PAD_1V8, 0x2c, 0, 0x34, 26, X5_NO_REG, 0, 1),
	X5_PIN(28, "dsp_pdm_in1", X5_PAD_1V8, 0x2c, 8, 0x34, 28, X5_NO_REG, 0, 1),
	X5_PIN(29, "dsp_pdm_in2", X5_PAD_1V8, 0x2c, 16, 0x34, 30, X5_NO_REG, 0, 1),
	X5_PIN(30, "dsp_pdm_in3", X5_PAD_1V8, 0x2c, 24, 0x38, 0, X5_NO_REG, 0, 1),
	X5_PIN(31, "dsp_spi6_sclk", X5_PAD_1V8, 0x30, 0, 0x38, 6, X5_NO_REG, 0, 1),
	X5_PIN(32, "dsp_spi6_ssn", X5_PAD_1V8, 0x30, 8, 0x38, 8, X5_NO_REG, 0, 1),
	X5_PIN(33, "dsp_spi6_miso", X5_PAD_1V8, 0x30, 16, 0x38, 2, X5_NO_REG, 0, 1),
	X5_PIN(34, "dsp_spi6_mosi", X5_PAD_1V8, 0x30, 24, 0x38, 4, X5_NO_REG, 0, 1),
};

static const struct x5_pin x5_hsio_pins[] = {
	X5_PIN(0, "hsio_enet_mdc", X5_PAD_DUAL, 0x18, 24, 0x5c, 30, X5_HSIO_MS, 2, 2),
	X5_PIN(1, "hsio_enet_mdio", X5_PAD_DUAL, 0x18, 16, 0x5c, 28, X5_HSIO_MS, 2, 2),
	X5_PIN(2, "hsio_enet_txd_0", X5_PAD_DUAL, 0x20, 0, 0x5c, 26, X5_HSIO_MS, 2, 2),
	X5_PIN(3, "hsio_enet_txd_1", X5_PAD_DUAL, 0x20, 8, 0x5c, 24, X5_HSIO_MS, 2, 2),
	X5_PIN(4, "hsio_enet_txd_2", X5_PAD_DUAL, 0x20, 16, 0x5c, 22, X5_HSIO_MS, 2, 2),
	X5_PIN(5, "hsio_enet_txd_3", X5_PAD_DUAL, 0x20, 24, 0x5c, 20, X5_HSIO_MS, 2, 2),
	X5_PIN(6, "hsio_enet_txen", X5_PAD_DUAL, 0x24, 16, 0x5c, 18, X5_HSIO_MS, 2, 2),
	X5_PIN(7, "hsio_enet_tx_clk", X5_PAD_DUAL, 0x24, 8, 0x5c, 16, X5_HSIO_MS, 2, 2),
	X5_PIN(8, "hsio_enet_rx_clk", X5_PAD_DUAL, 0x18, 0, 0x5c, 14, X5_HSIO_MS, 2, 2),
	X5_PIN(9, "hsio_enet_rxd_0", X5_PAD_DUAL, 0x1c, 0, 0x5c, 12, X5_HSIO_MS, 2, 2),
	X5_PIN(10, "hsio_enet_rxd_1", X5_PAD_DUAL, 0x1c, 8, 0x5c, 10, X5_HSIO_MS, 2, 2),
	X5_PIN(11, "hsio_enet_rxd_2", X5_PAD_DUAL, 0x1c, 16, 0x5c, 8, X5_HSIO_MS, 2, 2),
	X5_PIN(12, "hsio_enet_rxd_3", X5_PAD_DUAL, 0x1c, 24, 0x5c, 6, X5_HSIO_MS, 2, 2),
	X5_PIN(13, "hsio_enet_rxdv", X5_PAD_DUAL, 0x24, 0, 0x5c, 4, X5_HSIO_MS, 2, 2),
	X5_PIN(14, "hsio_enet_phy_clk", X5_PAD_DUAL, 0x40, 0, 0x5c, 2, X5_HSIO_MS, 2, 2),
	X5_PIN(15, "hsio_sd_wp", X5_PAD_DUAL, 0x34, 0, 0x60, 24, X5_HSIO_MS, 1, 2),
	X5_PIN(16, "hsio_sd_clk", X5_PAD_DUAL, 0x34, 16, 0x60, 22, X5_HSIO_MS, 1, 2),
	X5_PIN(17, "hsio_sd_cmd", X5_PAD_DUAL, 0x34, 8, 0x60, 20, X5_HSIO_MS, 1, 2),
	X5_PIN(18, "hsio_sd_cdn", X5_PAD_DUAL, 0x34, 24, 0x60, 18, X5_HSIO_MS, 1, 2),
	X5_PIN(19, "hsio_sd_data0", X5_PAD_DUAL, 0x30, 0, 0x60, 16, X5_HSIO_MS, 1, 2),
	X5_PIN(20, "hsio_sd_data1", X5_PAD_DUAL, 0x30, 8, 0x60, 14, X5_HSIO_MS, 1, 2),
	X5_PIN(21, "hsio_sd_data2", X5_PAD_DUAL, 0x30, 16, 0x60, 12, X5_HSIO_MS, 1, 2),
	X5_PIN(22, "hsio_sd_data3", X5_PAD_DUAL, 0x30, 24, 0x60, 10, X5_HSIO_MS, 1, 2),
	X5_PIN(23, "hsio_sdio_wp", X5_PAD_DUAL, 0x3c, 0, 0x60, 8, X5_HSIO_MS, 1, 2),
	X5_PIN(24, "hsio_sdio_clk", X5_PAD_DUAL, 0x3c, 16, 0x58, 30, X5_HSIO_MS, 1, 2),
	X5_PIN(25, "hsio_sdio_cmd", X5_PAD_DUAL, 0x3c, 8, 0x58, 28, X5_HSIO_MS, 1, 2),
	X5_PIN(26, "hsio_sdio_cdn", X5_PAD_DUAL, 0x3c, 24, 0x58, 26, X5_HSIO_MS, 1, 2),
	X5_PIN(27, "hsio_sdio_data0", X5_PAD_DUAL, 0x38, 0, 0x5c, 0, X5_HSIO_MS, 1, 2),
	X5_PIN(28, "hsio_sdio_data1", X5_PAD_DUAL, 0x38, 8, 0x60, 30, X5_HSIO_MS, 1, 2),
	X5_PIN(29, "hsio_sdio_data2", X5_PAD_DUAL, 0x38, 16, 0x60, 28, X5_HSIO_MS, 1, 2),
	X5_PIN(30, "hsio_sdio_data3", X5_PAD_DUAL, 0x38, 24, 0x60, 26, X5_HSIO_MS, 1, 2),
	X5_PIN(31, "hsio_qspi_ssn0", X5_PAD_1V8, 0x2c, 8, 0x58, 24, X5_NO_REG, 0, 2),
	X5_PIN(32, "hsio_qspi_ssn1", X5_PAD_1V8, 0x2c, 16, 0x58, 22, X5_NO_REG, 0, 2),
	X5_PIN(33, "hsio_qspi_sclk", X5_PAD_1V8, 0x2c, 0, 0x58, 20, X5_NO_REG, 0, 2),
	X5_PIN(34, "hsio_qspi_data0", X5_PAD_1V8, 0x28, 0, 0x60, 6, X5_NO_REG, 0, 2),
	X5_PIN(35, "hsio_qspi_data1", X5_PAD_1V8, 0x28, 8, 0x60, 4, X5_NO_REG, 0, 2),
	X5_PIN(36, "hsio_qspi_data2", X5_PAD_1V8, 0x28, 16, 0x60, 2, X5_NO_REG, 0, 2),
	X5_PIN(37, "hsio_qspi_data3", X5_PAD_1V8, 0x28, 24, 0x60, 0, X5_NO_REG, 0, 2),
	X5_PIN(38, "hsio_emmc_clk", X5_PAD_DUAL, 0x54, 0, 0x58, 18, X5_HSIO_MS, 3, 2),
	X5_PIN(39, "hsio_emmc_cmd", X5_PAD_DUAL, 0x54, 16, 0x58, 16, X5_HSIO_MS, 3, 2),
	X5_PIN(40, "hsio_emmc_data0", X5_PAD_DUAL, 0x4c, 0, 0x58, 14, X5_HSIO_MS, 3, 2),
	X5_PIN(41, "hsio_emmc_data1", X5_PAD_DUAL, 0x4c, 8, 0x58, 12, X5_HSIO_MS, 3, 2),
	X5_PIN(42, "hsio_emmc_data2", X5_PAD_DUAL, 0x4c, 16, 0x58, 10, X5_HSIO_MS, 3, 2),
	X5_PIN(43, "hsio_emmc_data3", X5_PAD_DUAL, 0x4c, 24, 0x58, 8, X5_HSIO_MS, 3, 2),
	X5_PIN(44, "hsio_emmc_data4", X5_PAD_DUAL, 0x50, 0, 0x58, 6, X5_HSIO_MS, 3, 2),
	X5_PIN(45, "hsio_emmc_data5", X5_PAD_DUAL, 0x50, 8, 0x58, 4, X5_HSIO_MS, 3, 2),
	X5_PIN(46, "hsio_emmc_data6", X5_PAD_DUAL, 0x50, 16, 0x58, 2, X5_HSIO_MS, 3, 2),
	X5_PIN(47, "hsio_emmc_data7", X5_PAD_DUAL, 0x50, 24, 0x58, 0, X5_HSIO_MS, 3, 2),
	X5_PIN(48, "hsio_emmc_rstn", X5_PAD_DUAL, 0x54, 8, 0xb8, 0, X5_HSIO_MS, 3, 2),
};

static const struct x5_pin x5_lsio_pins[] = {
	X5_PIN(0, "lsio_uart7_rx", X5_PAD_DUAL, 0x1c, 0, 0x84, 4, 0x1c, 31, 2),
	X5_PIN(1, "lsio_uart7_tx", X5_PAD_DUAL, 0x1c, 8, 0x84, 6, 0x1c, 31, 2),
	X5_PIN(2, "lsio_uart7_cts", X5_PAD_DUAL, 0x1c, 24, 0x84, 8, 0x1c, 31, 2),
	X5_PIN(3, "lsio_uart7_rts", X5_PAD_DUAL, 0x1c, 16, 0x84, 10, 0x1c, 31, 2),
	X5_PIN(4, "lsio_uart1_rx", X5_PAD_DUAL, 0x18, 0, 0x84, 12, 0x18, 31, 2),
	X5_PIN(5, "lsio_uart1_tx", X5_PAD_DUAL, 0x18, 8, 0x84, 14, 0x18, 31, 2),
	X5_PIN(6, "lsio_uart1_cts", X5_PAD_DUAL, 0x18, 24, 0x84, 28, 0x18, 31, 2),
	X5_PIN(7, "lsio_uart1_rts", X5_PAD_DUAL, 0x18, 16, 0x84, 30, 0x18, 31, 2),
	X5_PIN(8, "lsio_uart2_rx", X5_PAD_DUAL, 0x38, 0, 0x84, 16, 0x38, 31, 2),
	X5_PIN(9, "lsio_uart2_tx", X5_PAD_DUAL, 0x38, 8, 0x84, 18, 0x38, 31, 2),
	X5_PIN(10, "lsio_uart3_rx", X5_PAD_DUAL, 0x3c, 0, 0x84, 20, 0x38, 31, 2),
	X5_PIN(11, "lsio_uart3_tx", X5_PAD_DUAL, 0x3c, 8, 0x84, 22, 0x38, 31, 2),
	X5_PIN(12, "lsio_uart4_rx", X5_PAD_DUAL, 0x40, 0, 0x84, 24, 0x38, 31, 2),
	X5_PIN(13, "lsio_uart4_tx", X5_PAD_DUAL, 0x40, 8, 0x84, 26, 0x38, 31, 2),
	X5_PIN(14, "lsio_spi0_sclk", X5_PAD_1V8, 0x34, 0, 0x7c, 0, X5_NO_REG, 0, 2),
	X5_PIN(15, "lsio_spi1_ssn_1", X5_PAD_1V8, 0x44, 0, 0x78, 0, X5_NO_REG, 0, 1),
	X5_PIN(16, "lsio_spi1_sclk", X5_PAD_1V8, 0x30, 0, 0x78, 2, X5_NO_REG, 0, 1),
	X5_PIN(17, "lsio_spi1_ssn", X5_PAD_1V8, 0x30, 8, 0x78, 4, X5_NO_REG, 0, 1),
	X5_PIN(18, "lsio_spi1_miso", X5_PAD_1V8, 0x30, 16, 0x78, 6, X5_NO_REG, 0, 1),
	X5_PIN(19, "lsio_spi1_mosi", X5_PAD_1V8, 0x30, 24, 0x78, 8, X5_NO_REG, 0, 1),
	X5_PIN(20, "lsio_spi2_sclk", X5_PAD_DUAL, 0x2c, 0, 0x7c, 16, 0x2c, 31, 1),
	X5_PIN(21, "lsio_spi2_ssn", X5_PAD_DUAL, 0x2c, 8, 0x7c, 18, 0x2c, 31, 1),
	X5_PIN(22, "lsio_spi2_miso", X5_PAD_DUAL, 0x2c, 16, 0x7c, 20, 0x2c, 31, 1),
	X5_PIN(23, "lsio_spi2_mosi", X5_PAD_DUAL, 0x2c, 24, 0x7c, 22, 0x2c, 31, 1),
	X5_PIN(24, "lsio_spi3_sclk", X5_PAD_1V8, 0x28, 0, 0x7c, 24, X5_NO_REG, 0, 1),
	X5_PIN(25, "lsio_spi3_ssn", X5_PAD_1V8, 0x28, 8, 0x7c, 26, X5_NO_REG, 0, 1),
	X5_PIN(26, "lsio_spi3_miso", X5_PAD_1V8, 0x28, 16, 0x7c, 28, X5_NO_REG, 0, 1),
	X5_PIN(27, "lsio_spi3_mosi", X5_PAD_1V8, 0x28, 24, 0x7c, 30, X5_NO_REG, 0, 1),
	X5_PIN(28, "lsio_spi4_sclk", X5_PAD_1V8, 0x24, 0, 0x80, 0, X5_NO_REG, 0, 1),
	X5_PIN(29, "lsio_spi4_ssn", X5_PAD_1V8, 0x24, 8, 0x80, 2, X5_NO_REG, 0, 1),
	X5_PIN(30, "lsio_spi4_miso", X5_PAD_1V8, 0x24, 16, 0x80, 4, X5_NO_REG, 0, 1),
	X5_PIN(31, "lsio_spi4_mosi", X5_PAD_1V8, 0x24, 24, 0x80, 6, X5_NO_REG, 0, 1),
	X5_PIN(32, "lsio_spi5_sclk", X5_PAD_1V8, 0x20, 0, 0x80, 8, X5_NO_REG, 0, 1),
	X5_PIN(33, "lsio_spi5_ssn", X5_PAD_1V8, 0x20, 8, 0x80, 10, X5_NO_REG, 0, 1),
	X5_PIN(34, "lsio_spi5_miso", X5_PAD_1V8, 0x20, 16, 0x80, 12, X5_NO_REG, 0, 1),
	X5_PIN(35, "lsio_spi5_mosi", X5_PAD_1V8, 0x20, 24, 0x80, 14, X5_NO_REG, 0, 1),
	X5_PIN(36, "lsio_spi0_ssn", X5_PAD_1V8, 0x34, 8, 0x7c, 2, X5_NO_REG, 0, 2),
	X5_PIN(37, "lsio_spi0_miso", X5_PAD_1V8, 0x34, 16, 0x7c, 4, X5_NO_REG, 0, 2),
	X5_PIN(38, "lsio_spi0_mosi", X5_PAD_1V8, 0x34, 24, 0x7c, 6, X5_NO_REG, 0, 2),
	X5_PIN(39, "lsio_i2c0_scl", X5_PAD_DUAL, 0x10, 8, 0x80, 16, 0x10, 31, 1),
	X5_PIN(40, "lsio_i2c0_sda", X5_PAD_DUAL, 0x10, 0, 0x80, 18, 0x10, 31, 1),
	X5_PIN(41, "lsio_i2c1_scl", X5_PAD_DUAL, 0x10, 24, 0x80, 20, 0x10, 31, 1),
	X5_PIN(42, "lsio_i2c1_sda", X5_PAD_DUAL, 0x10, 16, 0x80, 22, 0x10, 31, 1),
	X5_PIN(43, "lsio_i2c2_scl", X5_PAD_1V8, 0x0c, 8, 0x80, 24, X5_NO_REG, 0, 1),
	X5_PIN(44, "lsio_i2c2_sda", X5_PAD_1V8, 0x0c, 0, 0x80, 26, X5_NO_REG, 0, 1),
	X5_PIN(45, "lsio_i2c3_scl", X5_PAD_1V8, 0x08, 8, 0x80, 28, X5_NO_REG, 0, 1),
	X5_PIN(46, "lsio_i2c3_sda", X5_PAD_1V8, 0x08, 0, 0x80, 30, X5_NO_REG, 0, 1),
	X5_PIN(47, "lsio_i2c4_scl", X5_PAD_1V8, 0x08, 24, 0x84, 0, X5_NO_REG, 0, 1),
	X5_PIN(48, "lsio_i2c4_sda", X5_PAD_1V8, 0x08, 16, 0x84, 2, X5_NO_REG, 0, 1),
};

/* Typical output high current in mA */
static const u8 x5_drive_ma[][X5_NUM_DRIVE] = {
	[X5_PAD_AON]	= { 2, 5, 7, 10, 14, 16, 18, 20, 26, 27, 29, 30, 32, 33, 34, 35 },
	[X5_PAD_1V8]	= { 1, 1, 3, 4, 6, 7, 9, 10, 11, 13, 14, 16, 17, 18, 20, 21 },
	[X5_PAD_DUAL]	= { 6, 10, 13, 16, 19, 22, 25, 28, 32, 35, 38, 41, 44, 47, 51, 54 },
};

static const struct x5_pin *x5_get_pin(struct x5_pinctrl *pctrl, unsigned int pin)
{
	/* The pins are numbered from 0 without holes */
	if (pin >= pctrl->data->npins)
		return NULL;

	return &pctrl->data->pins[pin];
}

static int x5_pin_set_mux(struct x5_pinctrl *pctrl, unsigned int num,
			  unsigned int func)
{
	const struct x5_pin *pin = x5_get_pin(pctrl, num);

	if (!pin || func > X5_MUX_MASK)
		return -EINVAL;

	/* Pads without a function selector have function 0 only */
	if (pin->mux_reg == X5_NO_REG)
		return func ? -EINVAL : 0;

	return regmap_update_bits(pctrl->regmap, pin->mux_reg,
				  X5_MUX_MASK << pin->mux_shift,
				  func << pin->mux_shift);
}

static int x5_pin_read_pad(struct x5_pinctrl *pctrl, const struct x5_pin *pin,
			   u32 *pad)
{
	u32 val;
	int ret;

	ret = regmap_read(pctrl->regmap, pin->pad_reg, &val);
	if (ret)
		return ret;

	*pad = (val >> pin->pad_shift) & 0x7f;

	return 0;
}

static int x5_pin_set_power_source(struct x5_pinctrl *pctrl,
				   const struct x5_pin *pin, u32 source)
{
	bool sd = pctrl->data->ms_in_aon && pin->ms_bit == X5_HSIO_MS_SD;
	u32 mask, val;

	if (pin->ms_reg == X5_NO_REG)
		return source == X5_POWER_1V8 ? 0 : -EINVAL;

	mask = BIT(pin->ms_bit);

	switch (source) {
	case X5_POWER_1V8:
		val = mask;
		break;
	case X5_POWER_3V3:
		val = 0;
		break;
	case X5_POWER_SD_HOST:
		if (!sd)
			return -EINVAL;

		return regmap_set_bits(pctrl->ms_regmap, pin->ms_reg,
				       X5_HSIO_MS_SD_HOST);
	default:
		return -EINVAL;
	}

	if (sd)
		mask |= X5_HSIO_MS_SD_HOST;

	return regmap_update_bits(pctrl->ms_regmap, pin->ms_reg, mask, val);
}

static int x5_pin_get_power_source(struct x5_pinctrl *pctrl,
				   const struct x5_pin *pin, u32 *source)
{
	u32 val;
	int ret;

	if (pin->ms_reg == X5_NO_REG) {
		*source = X5_POWER_1V8;
		return 0;
	}

	ret = regmap_read(pctrl->ms_regmap, pin->ms_reg, &val);
	if (ret)
		return ret;

	if (pctrl->data->ms_in_aon && pin->ms_bit == X5_HSIO_MS_SD &&
	    val & X5_HSIO_MS_SD_HOST)
		*source = X5_POWER_SD_HOST;
	else
		*source = val & BIT(pin->ms_bit) ? X5_POWER_1V8 : X5_POWER_3V3;

	return 0;
}

static u32 x5_pin_pull_bits(const struct x5_pin *pin, bool up)
{
	if (pin->type == X5_PAD_1V8)
		return up ? X5_PAD_PULL : X5_PAD_PULL_HI;

	return up ? X5_PAD_PULL_HI : X5_PAD_PULL_LO;
}

static int x5_pinconf_get(struct pinctrl_dev *pctldev, unsigned int num,
			  unsigned long *config)
{
	struct x5_pinctrl *pctrl = pinctrl_dev_get_drvdata(pctldev);
	const struct x5_pin *pin = x5_get_pin(pctrl, num);
	enum pin_config_param param = pinconf_to_config_param(*config);
	u32 pad, arg = 1;
	int ret;

	if (!pin)
		return -EINVAL;

	ret = x5_pin_read_pad(pctrl, pin, &pad);
	if (ret)
		return ret;

	switch (param) {
	case PIN_CONFIG_BIAS_DISABLE:
		if (pin->type == X5_PAD_1V8 ? pad & X5_PAD_PULL_HI : pad & X5_PAD_PULL)
			return -EINVAL;
		break;
	case PIN_CONFIG_BIAS_PULL_UP:
		if ((pad & X5_PAD_PULL) != x5_pin_pull_bits(pin, true))
			return -EINVAL;
		break;
	case PIN_CONFIG_BIAS_PULL_DOWN:
		if ((pad & X5_PAD_PULL) != x5_pin_pull_bits(pin, false))
			return -EINVAL;
		break;
	case PIN_CONFIG_DRIVE_STRENGTH:
		arg = x5_drive_ma[pin->type][(pad & X5_PAD_DRIVE) >> X5_PAD_DRIVE_SHIFT];
		break;
	case PIN_CONFIG_INPUT_SCHMITT_ENABLE:
		if (!(pad & X5_PAD_SCHMITT))
			return -EINVAL;
		break;
	case PIN_CONFIG_POWER_SOURCE:
		ret = x5_pin_get_power_source(pctrl, pin, &arg);
		if (ret)
			return ret;
		break;
	default:
		return -ENOTSUPP;
	}

	*config = pinconf_to_config_packed(param, arg);

	return 0;
}

static int x5_pinconf_set(struct pinctrl_dev *pctldev, unsigned int num,
			  unsigned long *configs, unsigned int num_configs)
{
	struct x5_pinctrl *pctrl = pinctrl_dev_get_drvdata(pctldev);
	const struct x5_pin *pin = x5_get_pin(pctrl, num);
	u32 mask = 0, val = 0;
	unsigned int i, drive;
	int ret;

	if (!pin)
		return -EINVAL;

	for (i = 0; i < num_configs; i++) {
		u32 arg = pinconf_to_config_argument(configs[i]);

		switch (pinconf_to_config_param(configs[i])) {
		case PIN_CONFIG_BIAS_DISABLE:
			mask |= X5_PAD_PULL;
			val &= ~X5_PAD_PULL;
			break;
		case PIN_CONFIG_BIAS_PULL_UP:
			mask |= X5_PAD_PULL;
			val &= ~X5_PAD_PULL;
			val |= x5_pin_pull_bits(pin, true);
			break;
		case PIN_CONFIG_BIAS_PULL_DOWN:
			mask |= X5_PAD_PULL;
			val &= ~X5_PAD_PULL;
			val |= x5_pin_pull_bits(pin, false);
			break;
		case PIN_CONFIG_DRIVE_STRENGTH:
			/* Use the weakest setting which provides the current */
			for (drive = 0; drive < X5_NUM_DRIVE - 1; drive++)
				if (x5_drive_ma[pin->type][drive] >= arg)
					break;
			mask |= X5_PAD_DRIVE;
			val &= ~X5_PAD_DRIVE;
			val |= drive << X5_PAD_DRIVE_SHIFT;
			break;
		case PIN_CONFIG_INPUT_SCHMITT_ENABLE:
			mask |= X5_PAD_SCHMITT;
			if (arg)
				val |= X5_PAD_SCHMITT;
			else
				val &= ~X5_PAD_SCHMITT;
			break;
		case PIN_CONFIG_POWER_SOURCE:
			ret = x5_pin_set_power_source(pctrl, pin, arg);
			if (ret)
				return ret;
			break;
		default:
			return -ENOTSUPP;
		}
	}

	return regmap_update_bits(pctrl->regmap, pin->pad_reg,
				  mask << pin->pad_shift, val << pin->pad_shift);
}

static int x5_pinconf_group_set(struct pinctrl_dev *pctldev, unsigned int gsel,
				unsigned long *configs, unsigned int num_configs)
{
	const struct group_desc *group;
	unsigned int i;
	int ret;

	group = pinctrl_generic_get_group(pctldev, gsel);
	if (!group)
		return -EINVAL;

	for (i = 0; i < group->grp.npins; i++) {
		ret = x5_pinconf_set(pctldev, group->grp.pins[i], configs, num_configs);
		if (ret)
			return ret;
	}

	return 0;
}

static const struct pinconf_ops x5_pinconf_ops = {
	.pin_config_get = x5_pinconf_get,
	.pin_config_set = x5_pinconf_set,
	.pin_config_group_set = x5_pinconf_group_set,
	.is_generic = true,
};

static void x5_pinctrl_dbg_show(struct pinctrl_dev *pctldev, struct seq_file *s,
				unsigned int num)
{
	struct x5_pinctrl *pctrl = pinctrl_dev_get_drvdata(pctldev);
	const struct x5_pin *pin = x5_get_pin(pctrl, num);
	u32 mux = 0, pad;

	if (!pin || x5_pin_read_pad(pctrl, pin, &pad))
		return;

	if (pin->mux_reg != X5_NO_REG && regmap_read(pctrl->regmap, pin->mux_reg, &mux))
		return;

	seq_printf(s, "function: %lu pad: 0x%02x",
		   (mux >> pin->mux_shift) & X5_MUX_MASK, pad);
}

static const struct pinctrl_ops x5_pinctrl_ops = {
	.get_groups_count = pinctrl_generic_get_group_count,
	.get_group_name = pinctrl_generic_get_group_name,
	.get_group_pins = pinctrl_generic_get_group_pins,
	.pin_dbg_show = x5_pinctrl_dbg_show,
	.dt_node_to_map = pinctrl_generic_pinmux_dt_node_to_map,
	.dt_free_map = pinctrl_utils_free_map,
};

static int x5_pinmux_set_mux(struct pinctrl_dev *pctldev, unsigned int fsel,
			     unsigned int gsel)
{
	struct x5_pinctrl *pctrl = pinctrl_dev_get_drvdata(pctldev);
	const struct group_desc *group;
	const unsigned int *funcs;
	unsigned int i;
	int ret;

	group = pinctrl_generic_get_group(pctldev, gsel);
	if (!group)
		return -EINVAL;

	funcs = group->data;

	for (i = 0; i < group->grp.npins; i++) {
		ret = x5_pin_set_mux(pctrl, group->grp.pins[i], funcs[i]);
		if (ret) {
			dev_err(pctrl->dev, "cannot set pin %u to function %u\n",
				group->grp.pins[i], funcs[i]);
			return ret;
		}
	}

	return 0;
}

static int x5_pinmux_gpio_request_enable(struct pinctrl_dev *pctldev,
					 struct pinctrl_gpio_range *range,
					 unsigned int num)
{
	struct x5_pinctrl *pctrl = pinctrl_dev_get_drvdata(pctldev);
	const struct x5_pin *pin = x5_get_pin(pctrl, num);

	if (!pin || pin->gpio_func == X5_NO_GPIO)
		return -EINVAL;

	return x5_pin_set_mux(pctrl, num, pin->gpio_func);
}

static const struct pinmux_ops x5_pinmux_ops = {
	.get_functions_count = pinmux_generic_get_function_count,
	.get_function_name = pinmux_generic_get_function_name,
	.get_function_groups = pinmux_generic_get_function_groups,
	.set_mux = x5_pinmux_set_mux,
	.gpio_request_enable = x5_pinmux_gpio_request_enable,
};

static int x5_pinctrl_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pinctrl_pin_desc *pins;
	struct x5_pinctrl *pctrl;
	unsigned int i;
	int ret;

	pctrl = devm_kzalloc_obj(dev, *pctrl);
	if (!pctrl)
		return -ENOMEM;

	pctrl->dev = dev;
	pctrl->data = device_get_match_data(dev);

	/* Other drivers use registers of the same blocks */
	pctrl->regmap = device_node_to_regmap(dev->of_node);
	if (IS_ERR(pctrl->regmap))
		return dev_err_probe(dev, PTR_ERR(pctrl->regmap),
				     "failed to get the registers\n");

	if (pctrl->data->ms_in_aon)
		pctrl->ms_regmap = syscon_regmap_lookup_by_phandle(dev->of_node,
								   "d-robotics,aon-pinctrl");
	else
		pctrl->ms_regmap = pctrl->regmap;

	if (IS_ERR(pctrl->ms_regmap))
		return dev_err_probe(dev, PTR_ERR(pctrl->ms_regmap),
				     "failed to get the IO voltage registers\n");

	pins = devm_kcalloc(dev, pctrl->data->npins, sizeof(*pins), GFP_KERNEL);
	if (!pins)
		return -ENOMEM;

	for (i = 0; i < pctrl->data->npins; i++)
		pins[i] = pctrl->data->pins[i].desc;

	pctrl->desc.name = dev_name(dev);
	pctrl->desc.pins = pins;
	pctrl->desc.npins = pctrl->data->npins;
	pctrl->desc.pctlops = &x5_pinctrl_ops;
	pctrl->desc.pmxops = &x5_pinmux_ops;
	pctrl->desc.confops = &x5_pinconf_ops;
	pctrl->desc.owner = THIS_MODULE;

	ret = devm_pinctrl_register_and_init(dev, &pctrl->desc, pctrl, &pctrl->pctldev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register the pin controller\n");

	return pinctrl_enable(pctrl->pctldev);
}

static const struct x5_pinctrl_data x5_aon_data = {
	.pins = x5_aon_pins,
	.npins = ARRAY_SIZE(x5_aon_pins),
};

static const struct x5_pinctrl_data x5_hsio_data = {
	.pins = x5_hsio_pins,
	.npins = ARRAY_SIZE(x5_hsio_pins),
	.ms_in_aon = true,
};

static const struct x5_pinctrl_data x5_lsio_data = {
	.pins = x5_lsio_pins,
	.npins = ARRAY_SIZE(x5_lsio_pins),
};

static const struct of_device_id x5_pinctrl_of_match[] = {
	{ .compatible = "d-robotics,x5-aon-pinctrl", .data = &x5_aon_data },
	{ .compatible = "d-robotics,x5-hsio-pinctrl", .data = &x5_hsio_data },
	{ .compatible = "d-robotics,x5-lsio-pinctrl", .data = &x5_lsio_data },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, x5_pinctrl_of_match);

static struct platform_driver x5_pinctrl_driver = {
	.probe = x5_pinctrl_probe,
	.driver = {
		.name = "x5-pinctrl",
		.of_match_table = x5_pinctrl_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(x5_pinctrl_driver);

MODULE_DESCRIPTION("D-Robotics X5 pin controller driver");
MODULE_LICENSE("GPL");
