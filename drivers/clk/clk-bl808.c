// SPDX-License-Identifier: GPL-2.0
/*
 * Bouffalo Lab BL808 clock and reset controllers
 *
 * There is one for each power domain: GLB for the MCU domain and MM_GLB for the
 * multimedia one, where the 64-bit D0 core lives. The PLLs are set up by the
 * bootloader and never change, except for the audio one that has its own driver.
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/reset-controller.h>
#include <linux/spinlock.h>

#include <dt-bindings/clock/bflb,bl808-clk.h>
#include <dt-bindings/reset/bflb,bl808-reset.h>

#define GLB_ADC_CFG0			0x110
#define  GLB_ADC_CLK_EN			8
#define  GLB_ADC_CLK_SEL_XCLK		BIT(7)
#define  GLB_ADC_CLK_DIV		0
#define GLB_DMA_CFG0			0x130
#define  GLB_DMA0_CH_CLK_EN		GENMASK(31, 24)
#define GLB_DMA_CFG2			0x138
#define GLB_IR_CFG0			0x140
#define  GLB_IR_CLK_EN			23
#define  GLB_IR_CLK_DIV			16
#define GLB_UART_CFG0			0x150
#define  GLB_UART_CLK_SEL_XCLK		BIT(22)
#define  GLB_UART_CLK_SEL_160M		BIT(7)
#define  GLB_UART_CLK_EN		4
#define  GLB_UART_CLK_DIV		0
#define GLB_I2C_CFG0			0x180
#define  GLB_I2C_CLK_SEL_XCLK		BIT(25)
#define  GLB_I2C_CLK_EN			24
#define  GLB_I2C_CLK_DIV		16
#define GLB_I2S_CFG0			0x190
#define  GLB_I2S_DO_REF_CLK		BIT(8)
#define  GLB_I2S_REF_CLK_EN		7
#define  GLB_I2S_DI_REF_CLK		BIT(6)
#define  GLB_I2S_REF_CLK_DIV		0
#define GLB_SPI_CFG0			0x1b0
#define  GLB_SPI_CLK_SEL_XCLK		BIT(9)
#define  GLB_SPI_CLK_EN			8
#define  GLB_SPI_CLK_DIV		0
#define GLB_PDM_CFG0			0x1e0
#define  GLB_PDM_IO_SEL_PDM		BIT(0)
#define GLB_DIG_CLK_CFG0		0x250
#define  GLB_DIG_CLK_SEL		GENMASK(29, 28)
#define   GLB_DIG_CLK_SEL_XCLK		1
#define  GLB_DIG_512K_COMP		BIT(25)
#define  GLB_DIG_512K_EN		24
#define  GLB_DIG_512K_DIV		GENMASK(22, 16)
#define GLB_AUDIO_CFG0			0x340
#define  GLB_AUDIO_PDM_CLK_EN		7
#define  GLB_AUDIO_PDM_CLK_DIV		0
#define GLB_ETH_CFG0			0x390
#define  GLB_ETH_INV_RX_CLK		BIT(10)
#define  GLB_ETH_INV_TX_CLK		BIT(7)
#define  GLB_ETH_INV_REF_CLK_O		BIT(6)
#define  GLB_ETH_REF_CLK_O		BIT(5)
#define GLB_SDH_CFG0			0x430
#define  GLB_SDH_CLK_EN			13
#define  GLB_SDH_CLK_SEL_CPUPLL		BIT(12)
#define  GLB_SDH_CLK_DIV		9
#define GLB_PARM_CFG0			0x510
#define  GLB_SPI0_MASTER_MODE		BIT(12)
#define  GLB_MM_SPI_MASTER_MODE		BIT(27)
#define GLB_SWRST_CFG0			0x540
#define GLB_SWRST_CFG1			0x544
#define GLB_SWRST_CFG2			0x548
#define  GLB_WDT_RESET_MM_EN		BIT(6)
#define GLB_CGEN_CFG0			0x580
#define  GLB_CGEN_DMA			3
#define GLB_CGEN_CFG1			0x584
#define  GLB_CGEN_GPIP			2
#define  GLB_CGEN_SEC_ENG		4
#define  GLB_CGEN_EFUSE			7
#define  GLB_CGEN_SFLASH		11
#define  GLB_CGEN_DMA0			12
#define  GLB_CGEN_UART0			16
#define  GLB_CGEN_UART1			17
#define  GLB_CGEN_SPI0			18
#define  GLB_CGEN_I2C0			19
#define  GLB_CGEN_PWM			20
#define  GLB_CGEN_TIMER			21
#define  GLB_CGEN_IR			22
#define  GLB_CGEN_I2C1			25
#define  GLB_CGEN_UART2			26
#define  GLB_CGEN_I2S			27
#define  GLB_CGEN_PDM			28
#define GLB_CGEN_CFG2			0x588
#define  GLB_CGEN_USB			19
#define  GLB_CGEN_SDH			22
#define  GLB_CGEN_EMAC			23
#define  GLB_CGEN_DMA2			24

#define MM_GLB_CLK_CTRL_CPU		0x00
#define  MM_GLB_XCLK_SEL		10
#define  MM_GLB_SPI_CLK_SEL_XCLK	BIT(7)
#define  MM_GLB_I2C_CLK_SEL_XCLK	BIT(6)
#define  MM_GLB_UART_CLK_SEL		GENMASK(5, 4)
#define  MM_GLB_UART_CLK_SEL_XCLK	BIT(5)
#define MM_GLB_CLK_CTRL_PERI		0x10
#define  MM_GLB_UART0_CLK_DIV		17
#define  MM_GLB_UART0_CLK_EN		16
#define  MM_GLB_SPI_CLK_DIV		24
#define  MM_GLB_SPI_CLK_EN		23
#define MM_GLB_CLK_CTRL_PERI3		0x18
/* These are the same for I2C0 in PERI and for I2C1 in PERI3 */
#define  MM_GLB_I2C_CLK_EN		BIT(9)
#define  MM_GLB_I2C_DIV_EN		8
#define  MM_GLB_I2C_CLK_DIV		0
#define MM_GLB_SW_RESET_MM_PERI		0x44

struct bl808_reset_map {
	u16 reg;
	u16 bit;
};

struct bl808_clk;

struct bl808_clk_desc {
	int (*init)(struct device *dev, struct bl808_clk *priv);
	unsigned int num_clks;
	const struct bl808_reset_map *resets;
	unsigned int num_resets;
};

struct bl808_clk {
	void __iomem *base;
	/* Protects the registers, as clocks and resets share some of them */
	spinlock_t lock;
	const struct bl808_reset_map *resets;
	struct reset_controller_dev rcdev;
	struct clk_hw_onecell_data hws;
};

/* Register a divider followed by a gate, that are in the same register */
static struct clk_hw *bl808_register_div_gate(struct device *dev,
					      struct bl808_clk *priv,
					      const char *name,
					      const char *div_name,
					      const struct clk_parent_data *parent,
					      unsigned int reg, u8 div_shift,
					      u8 div_width, u8 gate_bit)
{
	struct clk_hw *div;

	div = devm_clk_hw_register_divider_parent_data(dev, div_name, parent,
						       CLK_SET_RATE_GATE,
						       priv->base + reg,
						       div_shift, div_width, 0,
						       &priv->lock);
	if (IS_ERR(div))
		return div;

	return devm_clk_hw_register_gate_parent_hw(dev, name, div, 0,
						   priv->base + reg, gate_bit,
						   0, &priv->lock);
}

/* I2C runs from the crystal oscillator, SPI from WIFIPLL */
static int bl808_glb_i2c_spi_init(struct device *dev, struct bl808_clk *priv)
{
	static const struct {
		const char *name;
		u8 id;
		u8 parent;
		u8 bit;
	} gates[] = {
		{ "i2c0", CLK_GLB_I2C0, CLK_GLB_I2C, GLB_CGEN_I2C0 },
		{ "i2c1", CLK_GLB_I2C1, CLK_GLB_I2C, GLB_CGEN_I2C1 },
		{ "spi0", CLK_GLB_SPI0, CLK_GLB_SPI, GLB_CGEN_SPI0 },
	};
	const struct clk_parent_data xtal = { .index = 0 };
	struct clk_hw **hws = priv->hws.hws;
	const struct clk_parent_data pll = { .hw = hws[CLK_GLB_WIFIPLL_DIV6] };
	unsigned int i;
	u32 val;

	val = readl(priv->base + GLB_I2C_CFG0);
	writel(val | GLB_I2C_CLK_SEL_XCLK, priv->base + GLB_I2C_CFG0);
	val = readl(priv->base + GLB_SPI_CFG0);
	writel(val & ~GLB_SPI_CLK_SEL_XCLK, priv->base + GLB_SPI_CFG0);

	/* Both SPI controllers are only supported as hosts */
	val = readl(priv->base + GLB_PARM_CFG0);
	val |= GLB_SPI0_MASTER_MODE | GLB_MM_SPI_MASTER_MODE;
	writel(val, priv->base + GLB_PARM_CFG0);

	hws[CLK_GLB_I2C] = bl808_register_div_gate(dev, priv, "i2c", "i2c_div",
						   &xtal, GLB_I2C_CFG0,
						   GLB_I2C_CLK_DIV, 8,
						   GLB_I2C_CLK_EN);
	if (IS_ERR(hws[CLK_GLB_I2C]))
		return PTR_ERR(hws[CLK_GLB_I2C]);

	hws[CLK_GLB_SPI] = bl808_register_div_gate(dev, priv, "spi", "spi_div",
						   &pll, GLB_SPI_CFG0,
						   GLB_SPI_CLK_DIV, 5,
						   GLB_SPI_CLK_EN);
	if (IS_ERR(hws[CLK_GLB_SPI]))
		return PTR_ERR(hws[CLK_GLB_SPI]);

	for (i = 0; i < ARRAY_SIZE(gates); i++) {
		struct clk_hw *hw;

		hw = devm_clk_hw_register_gate_parent_hw(dev, gates[i].name,
							 hws[gates[i].parent], 0,
							 priv->base + GLB_CGEN_CFG1,
							 gates[i].bit, 0,
							 &priv->lock);
		if (IS_ERR(hw))
			return PTR_ERR(hw);
		hws[gates[i].id] = hw;
	}

	/* The boot ROM selects the clock of the flash, so its rate is unknown */
	hws[CLK_GLB_SFLASH] =
		devm_clk_hw_register_gate(dev, "sflash", NULL, 0,
					  priv->base + GLB_CGEN_CFG1,
					  GLB_CGEN_SFLASH, 0, &priv->lock);

	return PTR_ERR_OR_ZERO(hws[CLK_GLB_SFLASH]);
}

/* These run from the bus clock too. DMA0 and DMA2 share a gate and have their own */
static int bl808_glb_dma_init(struct device *dev, struct bl808_clk *priv)
{
	struct clk_hw **hws = priv->hws.hws;
	u32 val;

	/* Each channel of DMA0 has a gate too: leave them open */
	val = readl(priv->base + GLB_DMA_CFG0);
	writel(val | GLB_DMA0_CH_CLK_EN, priv->base + GLB_DMA_CFG0);

	/* The request lines go to DMA0 or to DMA1, that is not supported */
	writel(0, priv->base + GLB_DMA_CFG2);

	hws[CLK_GLB_DMA] =
		devm_clk_hw_register_gate(dev, "dma", NULL, 0,
					  priv->base + GLB_CGEN_CFG0,
					  GLB_CGEN_DMA, 0, &priv->lock);
	if (IS_ERR(hws[CLK_GLB_DMA]))
		return PTR_ERR(hws[CLK_GLB_DMA]);

	hws[CLK_GLB_DMA0] =
		devm_clk_hw_register_gate_parent_hw(dev, "dma0",
						    hws[CLK_GLB_DMA], 0,
						    priv->base + GLB_CGEN_CFG1,
						    GLB_CGEN_DMA0, 0,
						    &priv->lock);
	if (IS_ERR(hws[CLK_GLB_DMA0]))
		return PTR_ERR(hws[CLK_GLB_DMA0]);

	hws[CLK_GLB_DMA2] =
		devm_clk_hw_register_gate_parent_hw(dev, "dma2",
						    hws[CLK_GLB_DMA], 0,
						    priv->base + GLB_CGEN_CFG2,
						    GLB_CGEN_DMA2, 0,
						    &priv->lock);

	return PTR_ERR_OR_ZERO(hws[CLK_GLB_DMA2]);
}

/* The controller runs from the bus clock, the audio from the audio PLL */
static int bl808_glb_i2s_init(struct device *dev, struct bl808_clk *priv)
{
	const struct clk_parent_data pll = { .index = 1 };
	struct clk_hw **hws = priv->hws.hws;
	struct clk_hw *div;
	u32 val;

	hws[CLK_GLB_I2S] =
		devm_clk_hw_register_gate(dev, "i2s", NULL, 0,
					  priv->base + GLB_CGEN_CFG1,
					  GLB_CGEN_I2S, 0, &priv->lock);
	if (IS_ERR(hws[CLK_GLB_I2S]))
		return PTR_ERR(hws[CLK_GLB_I2S]);

	/* The data pins can output this clock instead of the data */
	val = readl(priv->base + GLB_I2S_CFG0);
	val &= ~(GLB_I2S_DO_REF_CLK | GLB_I2S_DI_REF_CLK);
	writel(val, priv->base + GLB_I2S_CFG0);

	div = devm_clk_hw_register_divider_parent_data(dev, "i2s_ref_div", &pll,
						       CLK_SET_RATE_GATE |
						       CLK_SET_RATE_PARENT,
						       priv->base + GLB_I2S_CFG0,
						       GLB_I2S_REF_CLK_DIV, 6,
						       CLK_DIVIDER_ROUND_CLOSEST,
						       &priv->lock);
	if (IS_ERR(div))
		return PTR_ERR(div);

	hws[CLK_GLB_I2S_REF] =
		devm_clk_hw_register_gate_parent_hw(dev, "i2s_ref", div,
						    CLK_SET_RATE_PARENT,
						    priv->base + GLB_I2S_CFG0,
						    GLB_I2S_REF_CLK_EN, 0,
						    &priv->lock);

	return PTR_ERR_OR_ZERO(hws[CLK_GLB_I2S_REF]);
}

/* The PDM controller has the same clocks as the I2S one */
static int bl808_glb_pdm_init(struct device *dev, struct bl808_clk *priv)
{
	const struct clk_parent_data pll = { .index = 1 };
	struct clk_hw **hws = priv->hws.hws;
	struct clk_hw *div;

	hws[CLK_GLB_PDM] =
		devm_clk_hw_register_gate(dev, "pdm", NULL, 0,
					  priv->base + GLB_CGEN_CFG1,
					  GLB_CGEN_PDM, 0, &priv->lock);
	if (IS_ERR(hws[CLK_GLB_PDM]))
		return PTR_ERR(hws[CLK_GLB_PDM]);

	/* The audio codec can use the pins of the PDM controller */
	writel(GLB_PDM_IO_SEL_PDM, priv->base + GLB_PDM_CFG0);

	div = devm_clk_hw_register_divider_parent_data(dev, "pdm_ref_div", &pll,
						       CLK_SET_RATE_GATE |
						       CLK_SET_RATE_PARENT,
						       priv->base + GLB_AUDIO_CFG0,
						       GLB_AUDIO_PDM_CLK_DIV, 6,
						       CLK_DIVIDER_ROUND_CLOSEST,
						       &priv->lock);
	if (IS_ERR(div))
		return PTR_ERR(div);

	hws[CLK_GLB_PDM_REF] =
		devm_clk_hw_register_gate_parent_hw(dev, "pdm_ref", div,
						    CLK_SET_RATE_PARENT,
						    priv->base + GLB_AUDIO_CFG0,
						    GLB_AUDIO_PDM_CLK_EN, 0,
						    &priv->lock);

	return PTR_ERR_OR_ZERO(hws[CLK_GLB_PDM_REF]);
}

/*
 * These run from the bus clock, that is not described: the rate is unknown. ADC,
 * DAC and IR have another clock too.
 */
static int bl808_glb_bus_init(struct device *dev, struct bl808_clk *priv)
{
	static const struct {
		const char *name;
		u8 id;
		u8 bit;
	} gates[] = {
		{ "timer", CLK_GLB_TIMER, GLB_CGEN_TIMER },
		{ "sec_eng", CLK_GLB_SEC_ENG, GLB_CGEN_SEC_ENG },
		{ "efuse", CLK_GLB_EFUSE, GLB_CGEN_EFUSE },
		{ "pwm", CLK_GLB_PWM, GLB_CGEN_PWM },
		{ "gpip", CLK_GLB_GPIP, GLB_CGEN_GPIP },
		{ "ir", CLK_GLB_IR, GLB_CGEN_IR },
	};
	const struct clk_parent_data xtal = { .index = 0 };
	struct clk_hw *div;
	unsigned int i;
	u32 val;

	/*
	 * The watchdog is in the MCU domain and by default it only resets that
	 * one, leaving this CPU running. Make it reset the multimedia one too.
	 */
	val = readl(priv->base + GLB_SWRST_CFG2);
	writel(val | GLB_WDT_RESET_MM_EN, priv->base + GLB_SWRST_CFG2);

	for (i = 0; i < ARRAY_SIZE(gates); i++) {
		struct clk_hw *hw;

		hw = devm_clk_hw_register_gate(dev, gates[i].name, NULL, 0,
					       priv->base + GLB_CGEN_CFG1,
					       gates[i].bit, 0, &priv->lock);
		if (IS_ERR(hw))
			return PTR_ERR(hw);
		priv->hws.hws[gates[i].id] = hw;
	}

	/* The other parent is the audio PLL, whose rate depends on the audio */
	val = readl(priv->base + GLB_ADC_CFG0);
	writel(val & ~BIT(GLB_ADC_CLK_EN), priv->base + GLB_ADC_CFG0);
	val = (val & ~BIT(GLB_ADC_CLK_EN)) | GLB_ADC_CLK_SEL_XCLK;
	writel(val, priv->base + GLB_ADC_CFG0);

	div = devm_clk_hw_register_divider_parent_data(dev, "adc_div", &xtal,
						       CLK_SET_RATE_GATE,
						       priv->base + GLB_ADC_CFG0,
						       GLB_ADC_CLK_DIV, 6, 0,
						       &priv->lock);
	if (IS_ERR(div))
		return PTR_ERR(div);

	priv->hws.hws[CLK_GLB_ADC] =
		devm_clk_hw_register_gate_parent_hw(dev, "adc", div,
						    CLK_SET_RATE_PARENT,
						    priv->base + GLB_ADC_CFG0,
						    GLB_ADC_CLK_EN, 0,
						    &priv->lock);

	if (IS_ERR(priv->hws.hws[CLK_GLB_ADC]))
		return PTR_ERR(priv->hws.hws[CLK_GLB_ADC]);

	div = devm_clk_hw_register_divider_parent_data(dev, "ir_ref_div", &xtal,
						       CLK_SET_RATE_GATE,
						       priv->base + GLB_IR_CFG0,
						       GLB_IR_CLK_DIV, 6, 0,
						       &priv->lock);
	if (IS_ERR(div))
		return PTR_ERR(div);

	priv->hws.hws[CLK_GLB_IR_REF] =
		devm_clk_hw_register_gate_parent_hw(dev, "ir_ref", div,
						    CLK_SET_RATE_PARENT,
						    priv->base + GLB_IR_CFG0,
						    GLB_IR_CLK_EN, 0,
						    &priv->lock);

	if (IS_ERR(priv->hws.hws[CLK_GLB_IR_REF]))
		return PTR_ERR(priv->hws.hws[CLK_GLB_IR_REF]);

	/*
	 * This must be 512 kHz: the divider is 78 or 79, alternated by the
	 * compensation to get 78.125. The other parents are not always running.
	 */
	val = readl(priv->base + GLB_DIG_CLK_CFG0);
	val &= ~(BIT(GLB_DIG_512K_EN) | GLB_DIG_CLK_SEL | GLB_DIG_512K_DIV);
	writel(val, priv->base + GLB_DIG_CLK_CFG0);
	val |= FIELD_PREP(GLB_DIG_CLK_SEL, GLB_DIG_CLK_SEL_XCLK) |
	       FIELD_PREP(GLB_DIG_512K_DIV, 78) | GLB_DIG_512K_COMP;
	writel(val, priv->base + GLB_DIG_CLK_CFG0);

	div = devm_clk_hw_register_fixed_factor_index(dev, "dac_div", 0, 0, 8,
						      625);
	if (IS_ERR(div))
		return PTR_ERR(div);

	priv->hws.hws[CLK_GLB_DAC] =
		devm_clk_hw_register_gate_parent_hw(dev, "dac", div, 0,
						    priv->base + GLB_DIG_CLK_CFG0,
						    GLB_DIG_512K_EN, 0,
						    &priv->lock);

	return PTR_ERR_OR_ZERO(priv->hws.hws[CLK_GLB_DAC]);
}

/* The UARTs of the MCU domain share the same clock and have a gate each */
static int bl808_glb_uart_init(struct device *dev, struct bl808_clk *priv)
{
	static const struct {
		const char *name;
		u8 id;
		u8 bit;
	} gates[] = {
		{ "uart0", CLK_GLB_UART0, GLB_CGEN_UART0 },
		{ "uart1", CLK_GLB_UART1, GLB_CGEN_UART1 },
		{ "uart2", CLK_GLB_UART2, GLB_CGEN_UART2 },
	};
	struct clk_parent_data parent = { };
	struct clk_hw **hws = priv->hws.hws;
	unsigned int i;
	u32 val;

	/*
	 * The parent is selected in the always-on domain by the bootloader, here
	 * it can only be read. XCLK is the crystal oscillator.
	 */
	val = readl(priv->base + GLB_UART_CFG0);
	if (val & GLB_UART_CLK_SEL_XCLK) {
		parent.index = 0;
	} else if (val & GLB_UART_CLK_SEL_160M) {
		parent.hw = hws[CLK_GLB_WIFIPLL_DIV6];
	} else {
		dev_info(dev, "no UART0-2, they run from the bus clock\n");
		hws[CLK_GLB_UART] = ERR_PTR(-ENODEV);
		for (i = 0; i < ARRAY_SIZE(gates); i++)
			hws[gates[i].id] = ERR_PTR(-ENODEV);
		return 0;
	}

	hws[CLK_GLB_UART] = bl808_register_div_gate(dev, priv, "uart",
						    "uart_div", &parent,
						    GLB_UART_CFG0,
						    GLB_UART_CLK_DIV, 3,
						    GLB_UART_CLK_EN);
	if (IS_ERR(hws[CLK_GLB_UART]))
		return PTR_ERR(hws[CLK_GLB_UART]);

	for (i = 0; i < ARRAY_SIZE(gates); i++) {
		struct clk_hw *hw;

		hw = devm_clk_hw_register_gate_parent_hw(dev, gates[i].name,
							 hws[CLK_GLB_UART], 0,
							 priv->base + GLB_CGEN_CFG1,
							 gates[i].bit, 0,
							 &priv->lock);
		if (IS_ERR(hw))
			return PTR_ERR(hw);
		hws[gates[i].id] = hw;
	}

	return 0;
}

static int bl808_glb_init(struct device *dev, struct bl808_clk *priv)
{
	struct clk_hw **hws = priv->hws.hws;
	struct clk_hw *div;
	u32 val;
	int ret;

	/* 40 MHz * 24 = 960 MHz */
	hws[CLK_GLB_WIFIPLL] =
		devm_clk_hw_register_fixed_factor_index(dev, "wifipll", 0, 0, 24, 1);
	if (IS_ERR(hws[CLK_GLB_WIFIPLL]))
		return PTR_ERR(hws[CLK_GLB_WIFIPLL]);

	hws[CLK_GLB_WIFIPLL_DIV10] =
		devm_clk_hw_register_fixed_factor_parent_hw(dev, "wifipll_div10",
							    hws[CLK_GLB_WIFIPLL],
							    0, 1, 10);
	if (IS_ERR(hws[CLK_GLB_WIFIPLL_DIV10]))
		return PTR_ERR(hws[CLK_GLB_WIFIPLL_DIV10]);

	hws[CLK_GLB_WIFIPLL_DIV6] =
		devm_clk_hw_register_fixed_factor_parent_hw(dev, "wifipll_div6",
							    hws[CLK_GLB_WIFIPLL],
							    0, 1, 6);
	if (IS_ERR(hws[CLK_GLB_WIFIPLL_DIV6]))
		return PTR_ERR(hws[CLK_GLB_WIFIPLL_DIV6]);

	/* The other parent is CPUPLL, that belongs to the CPU: don't use it */
	val = readl(priv->base + GLB_SDH_CFG0);
	if (val & GLB_SDH_CLK_SEL_CPUPLL) {
		val &= ~BIT(GLB_SDH_CLK_EN);
		writel(val, priv->base + GLB_SDH_CFG0);
		writel(val & ~GLB_SDH_CLK_SEL_CPUPLL, priv->base + GLB_SDH_CFG0);
	}

	div = devm_clk_hw_register_divider_parent_hw(dev, "sdh_div",
						     hws[CLK_GLB_WIFIPLL_DIV10],
						     CLK_SET_RATE_GATE,
						     priv->base + GLB_SDH_CFG0,
						     GLB_SDH_CLK_DIV, 3, 0,
						     &priv->lock);
	if (IS_ERR(div))
		return PTR_ERR(div);

	hws[CLK_GLB_SDH] =
		devm_clk_hw_register_gate_parent_hw(dev, "sdh", div,
						    CLK_SET_RATE_PARENT,
						    priv->base + GLB_SDH_CFG0,
						    GLB_SDH_CLK_EN, 0,
						    &priv->lock);
	if (IS_ERR(hws[CLK_GLB_SDH]))
		return PTR_ERR(hws[CLK_GLB_SDH]);

	/* The bus clock tree is not described, so the rate of this is unknown */
	hws[CLK_GLB_SDH_AHB] =
		devm_clk_hw_register_gate(dev, "sdh_ahb", NULL, 0,
					  priv->base + GLB_CGEN_CFG2,
					  GLB_CGEN_SDH, 0, &priv->lock);
	if (IS_ERR(hws[CLK_GLB_SDH_AHB]))
		return PTR_ERR(hws[CLK_GLB_SDH_AHB]);

	hws[CLK_GLB_USB_AHB] =
		devm_clk_hw_register_gate(dev, "usb_ahb", NULL, 0,
					  priv->base + GLB_CGEN_CFG2,
					  GLB_CGEN_USB, 0, &priv->lock);
	if (IS_ERR(hws[CLK_GLB_USB_AHB]))
		return PTR_ERR(hws[CLK_GLB_USB_AHB]);

	/* The RMII reference clock comes from the PHY and is used as it is */
	val = readl(priv->base + GLB_ETH_CFG0);
	val &= ~(GLB_ETH_INV_RX_CLK | GLB_ETH_INV_TX_CLK |
		 GLB_ETH_INV_REF_CLK_O | GLB_ETH_REF_CLK_O);
	writel(val, priv->base + GLB_ETH_CFG0);

	hws[CLK_GLB_EMAC_AHB] =
		devm_clk_hw_register_gate(dev, "emac_ahb", NULL, 0,
					  priv->base + GLB_CGEN_CFG2,
					  GLB_CGEN_EMAC, 0, &priv->lock);

	if (IS_ERR(hws[CLK_GLB_EMAC_AHB]))
		return PTR_ERR(hws[CLK_GLB_EMAC_AHB]);

	ret = bl808_glb_i2c_spi_init(dev, priv);
	if (ret)
		return ret;

	ret = bl808_glb_bus_init(dev, priv);
	if (ret)
		return ret;

	ret = bl808_glb_dma_init(dev, priv);
	if (ret)
		return ret;

	ret = bl808_glb_i2s_init(dev, priv);
	if (ret)
		return ret;

	ret = bl808_glb_pdm_init(dev, priv);
	if (ret)
		return ret;

	return bl808_glb_uart_init(dev, priv);
}

static const struct bl808_reset_map bl808_glb_resets[] = {
	[RST_GLB_SDH]	= { GLB_SWRST_CFG0, 22 },
	[RST_GLB_USB]	= { GLB_SWRST_CFG0, 19 },
	[RST_GLB_EMAC]	= { GLB_SWRST_CFG0, 23 },
	[RST_GLB_UART0]	= { GLB_SWRST_CFG1, 16 },
	[RST_GLB_UART1]	= { GLB_SWRST_CFG1, 17 },
	[RST_GLB_UART2]	= { GLB_SWRST_CFG1, 26 },
	[RST_GLB_I2C0]	= { GLB_SWRST_CFG1, 19 },
	[RST_GLB_I2C1]	= { GLB_SWRST_CFG1, 25 },
	[RST_GLB_SPI0]	= { GLB_SWRST_CFG1, 18 },
	[RST_GLB_TIMER]	= { GLB_SWRST_CFG1, 21 },
	[RST_GLB_SEC_ENG] = { GLB_SWRST_CFG1, 4 },
	[RST_GLB_PWM]	= { GLB_SWRST_CFG1, 20 },
	[RST_GLB_GPIP]	= { GLB_SWRST_CFG1, 2 },
	[RST_GLB_I2S]	= { GLB_SWRST_CFG1, 27 },
	[RST_GLB_PDM]	= { GLB_SWRST_CFG1, 28 },
	[RST_GLB_IR]	= { GLB_SWRST_CFG1, 22 },
};

static const struct bl808_clk_desc bl808_glb_desc = {
	.init		= bl808_glb_init,
	.num_clks	= CLK_GLB_DAC + 1,
	.resets		= bl808_glb_resets,
	.num_resets	= ARRAY_SIZE(bl808_glb_resets),
};

static int bl808_mm_glb_init(struct device *dev, struct bl808_clk *priv)
{
	struct clk_parent_data xclk_parents[2] = {
		[1] = { .index = 0 },
	};
	struct clk_hw **hws = priv->hws.hws;
	struct clk_parent_data xclk = { };
	struct clk_hw *div, *rc32m;
	u32 val;

	rc32m = devm_clk_hw_register_fixed_rate(dev, "rc32m", NULL, 0, 32000000);
	if (IS_ERR(rc32m))
		return PTR_ERR(rc32m);
	xclk_parents[0].hw = rc32m;

	hws[CLK_MM_XCLK] =
		devm_clk_hw_register_mux_parent_data_table(dev, "mm_xclk",
							   xclk_parents,
							   ARRAY_SIZE(xclk_parents),
							   CLK_SET_RATE_NO_REPARENT,
							   priv->base + MM_GLB_CLK_CTRL_CPU,
							   MM_GLB_XCLK_SEL, 1, 0,
							   NULL, &priv->lock);
	if (IS_ERR(hws[CLK_MM_XCLK]))
		return PTR_ERR(hws[CLK_MM_XCLK]);

	/* The other parents depend on PLLs and are not good for baud rates */
	val = readl(priv->base + MM_GLB_CLK_CTRL_CPU);
	if ((val & MM_GLB_UART_CLK_SEL) != MM_GLB_UART_CLK_SEL_XCLK) {
		val &= ~MM_GLB_UART_CLK_SEL;
		val |= MM_GLB_UART_CLK_SEL_XCLK;
		writel(val, priv->base + MM_GLB_CLK_CTRL_CPU);
	}

	hws[CLK_MM_UART] =
		devm_clk_hw_register_fixed_factor_parent_hw(dev, "mm_uart",
							    hws[CLK_MM_XCLK],
							    0, 1, 1);
	if (IS_ERR(hws[CLK_MM_UART]))
		return PTR_ERR(hws[CLK_MM_UART]);

	div = devm_clk_hw_register_divider_parent_hw(dev, "mm_uart0_div",
						     hws[CLK_MM_UART],
						     CLK_SET_RATE_GATE,
						     priv->base + MM_GLB_CLK_CTRL_PERI,
						     MM_GLB_UART0_CLK_DIV, 3, 0,
						     &priv->lock);
	if (IS_ERR(div))
		return PTR_ERR(div);

	hws[CLK_MM_UART0] =
		devm_clk_hw_register_gate_parent_hw(dev, "mm_uart0", div,
						    CLK_SET_RATE_PARENT,
						    priv->base + MM_GLB_CLK_CTRL_PERI,
						    MM_GLB_UART0_CLK_EN, 0,
						    &priv->lock);

	if (IS_ERR(hws[CLK_MM_UART0]))
		return PTR_ERR(hws[CLK_MM_UART0]);

	/* As above, take I2C and SPI from the crystal oscillator */
	val = readl(priv->base + MM_GLB_CLK_CTRL_CPU);
	val |= MM_GLB_I2C_CLK_SEL_XCLK | MM_GLB_SPI_CLK_SEL_XCLK;
	writel(val, priv->base + MM_GLB_CLK_CTRL_CPU);

	/* I2C has two gates, before and after the divider: use the second one */
	val = readl(priv->base + MM_GLB_CLK_CTRL_PERI);
	writel(val | MM_GLB_I2C_CLK_EN, priv->base + MM_GLB_CLK_CTRL_PERI);
	val = readl(priv->base + MM_GLB_CLK_CTRL_PERI3);
	writel(val | MM_GLB_I2C_CLK_EN, priv->base + MM_GLB_CLK_CTRL_PERI3);

	xclk.hw = hws[CLK_MM_XCLK];
	hws[CLK_MM_I2C0] = bl808_register_div_gate(dev, priv, "mm_i2c0",
						   "mm_i2c0_div", &xclk,
						   MM_GLB_CLK_CTRL_PERI,
						   MM_GLB_I2C_CLK_DIV, 8,
						   MM_GLB_I2C_DIV_EN);
	if (IS_ERR(hws[CLK_MM_I2C0]))
		return PTR_ERR(hws[CLK_MM_I2C0]);

	hws[CLK_MM_I2C1] = bl808_register_div_gate(dev, priv, "mm_i2c1",
						   "mm_i2c1_div", &xclk,
						   MM_GLB_CLK_CTRL_PERI3,
						   MM_GLB_I2C_CLK_DIV, 8,
						   MM_GLB_I2C_DIV_EN);
	if (IS_ERR(hws[CLK_MM_I2C1]))
		return PTR_ERR(hws[CLK_MM_I2C1]);

	hws[CLK_MM_SPI] = bl808_register_div_gate(dev, priv, "mm_spi",
						  "mm_spi_div", &xclk,
						  MM_GLB_CLK_CTRL_PERI,
						  MM_GLB_SPI_CLK_DIV, 8,
						  MM_GLB_SPI_CLK_EN);

	return PTR_ERR_OR_ZERO(hws[CLK_MM_SPI]);
}

static const struct bl808_reset_map bl808_mm_glb_resets[] = {
	[RST_MM_UART0]	= { MM_GLB_SW_RESET_MM_PERI, 2 },
	[RST_MM_I2C0]	= { MM_GLB_SW_RESET_MM_PERI, 3 },
	[RST_MM_I2C1]	= { MM_GLB_SW_RESET_MM_PERI, 4 },
	[RST_MM_SPI]	= { MM_GLB_SW_RESET_MM_PERI, 8 },
};

static const struct bl808_clk_desc bl808_mm_glb_desc = {
	.init		= bl808_mm_glb_init,
	.num_clks	= CLK_MM_SPI + 1,
	.resets		= bl808_mm_glb_resets,
	.num_resets	= ARRAY_SIZE(bl808_mm_glb_resets),
};

static int bl808_reset_update(struct reset_controller_dev *rcdev,
			      unsigned long id, bool assert)
{
	struct bl808_clk *priv = container_of(rcdev, struct bl808_clk, rcdev);
	const struct bl808_reset_map *map = &priv->resets[id];
	u32 val;

	guard(spinlock_irqsave)(&priv->lock);

	val = readl(priv->base + map->reg);
	if (assert)
		val |= BIT(map->bit);
	else
		val &= ~BIT(map->bit);
	writel(val, priv->base + map->reg);

	return 0;
}

static int bl808_reset_assert(struct reset_controller_dev *rcdev,
			      unsigned long id)
{
	return bl808_reset_update(rcdev, id, true);
}

static int bl808_reset_deassert(struct reset_controller_dev *rcdev,
				unsigned long id)
{
	return bl808_reset_update(rcdev, id, false);
}

static int bl808_reset_reset(struct reset_controller_dev *rcdev,
			     unsigned long id)
{
	bl808_reset_update(rcdev, id, true);
	udelay(10);
	bl808_reset_update(rcdev, id, false);

	return 0;
}

static int bl808_reset_status(struct reset_controller_dev *rcdev,
			      unsigned long id)
{
	struct bl808_clk *priv = container_of(rcdev, struct bl808_clk, rcdev);
	const struct bl808_reset_map *map = &priv->resets[id];

	return !!(readl(priv->base + map->reg) & BIT(map->bit));
}

static const struct reset_control_ops bl808_reset_ops = {
	.assert		= bl808_reset_assert,
	.deassert	= bl808_reset_deassert,
	.reset		= bl808_reset_reset,
	.status		= bl808_reset_status,
};

static int bl808_clk_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct bl808_clk_desc *desc;
	struct bl808_clk *priv;
	struct resource *res;
	int ret;

	desc = device_get_match_data(dev);

	priv = devm_kzalloc(dev, struct_size(priv, hws.hws, desc->num_clks),
			    GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	/*
	 * Don't request the region, because in GLB these registers are mixed
	 * with those of its child nodes.
	 */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -EINVAL;
	priv->base = devm_ioremap(dev, res->start, resource_size(res));
	if (!priv->base)
		return -ENOMEM;

	spin_lock_init(&priv->lock);
	priv->hws.num = desc->num_clks;

	ret = desc->init(dev, priv);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register clocks\n");

	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, &priv->hws);
	if (ret)
		return ret;

	priv->resets = desc->resets;
	priv->rcdev.ops = &bl808_reset_ops;
	priv->rcdev.owner = THIS_MODULE;
	priv->rcdev.dev = dev;
	priv->rcdev.of_node = dev->of_node;
	priv->rcdev.nr_resets = desc->num_resets;

	return devm_reset_controller_register(dev, &priv->rcdev);
}

static const struct of_device_id bl808_clk_of_match[] = {
	{ .compatible = "bflb,bl808-glb", .data = &bl808_glb_desc },
	{ .compatible = "bflb,bl808-mm-glb", .data = &bl808_mm_glb_desc },
	{ }
};

static struct platform_driver bl808_clk_driver = {
	.probe = bl808_clk_probe,
	.driver = {
		.name = "bl808-clk",
		.of_match_table = bl808_clk_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(bl808_clk_driver);
