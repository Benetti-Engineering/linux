// SPDX-License-Identifier: GPL-2.0
/*
 * Espressif ESP32-S31 reset controller
 *
 * Copyright (C) 2026 Espressif Systems (Shanghai) Co. Ltd.
 *
 */

#include <linux/bitops.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/reset-controller.h>

#include <dt-bindings/reset/esp32s31.h>

/* Peripheral control registers in HP_SYS_CLKRST */
#define ESP32S31_HP_CLKRST_GPSPI2_CTRL0	0x06c
#define ESP32S31_HP_CLKRST_GPSPI3_CTRL0	0x070
#define ESP32S31_HP_CLKRST_AXI_PDMA_CTRL0	0x078
#define ESP32S31_HP_CLKRST_AHB_PDMA_CTRL0	0x07c
#define ESP32S31_HP_CLKRST_I2C0_CTRL0	0x0dc
#define ESP32S31_HP_CLKRST_I2C1_CTRL0	0x0e0
#define ESP32S31_HP_CLKRST_I2S0_CTRL0	0x0e4
#define ESP32S31_HP_CLKRST_I2S1_CTRL0	0x0f8
#define ESP32S31_HP_CLKRST_TWAI0_CTRL0	0x10c
#define ESP32S31_HP_CLKRST_TWAI1_CTRL0	0x110
#define ESP32S31_HP_CLKRST_MCPWM0_CTRL0	0x124
#define ESP32S31_HP_CLKRST_MCPWM1_CTRL0	0x128
#define ESP32S31_HP_CLKRST_MCPWM2_CTRL0	0x12c
#define ESP32S31_HP_CLKRST_MCPWM3_CTRL0	0x130
#define ESP32S31_HP_CLKRST_IOMUX_CTRL0	0x15c
#define ESP32S31_HP_CLKRST_LEDC_CTRL0	0x148
#define ESP32S31_HP_CLKRST_LCDCAM_CTRL0	0x14c
#define ESP32S31_HP_CLKRST_PCNT_CTRL0	0x138

/* Peripheral control registers in CNNT_SYS */
#define ESP32S31_CNNT_HP_EMAC_CTRL	0x03c
#define ESP32S31_CNNT_HP_SDMMC_CTRL	0x038

/* Peripheral control registers in LP_PERI_CLKRST */
#define ESP32S31_LP_PERI_CLKRST_ADC_CTRL	0x020
#define ESP32S31_LP_PERI_CLKRST_TSENS_CTRL	0x030
#define ESP32S31_LP_PERI_CLKRST_RNG_CTRL	0x03c

/*
 * The reset bit shared between IO_MUX and I2C control registers.
 */
#define ESP32S31_IOMUX_I2C_RST_EN	BIT(1)

/*
 * The EMAC's own reset bit.
 * This assumes the `EMAC_FORCE_NORST` bit is not set(which is true on bootup).
 */
#define ESP32S31_EMAC_RST_EN		BIT(1)

#define ESP32S31_CNNT_USB_OTG20_CTRL	0x030
#define ESP32S31_USB_OTGHS_RST_EN	(BIT(29) | BIT(30) | BIT(31))
#define ESP32S31_PCNT0_RST_EN		BIT(1)
#define ESP32S31_PCNT1_RST_EN		BIT(4)
#define ESP32S31_SDMMC_RST_EN		BIT(30)
#define ESP32S31_LP_ADC_RST_EN		BIT(31)
/* The other LP_PERI_CLKRST control registers keep their reset in bit 31 too. */
#define ESP32S31_LP_TSENS_RST_EN	BIT(31)
#define ESP32S31_LP_RNG_RST_EN		BIT(31)
/* The I2S and DMA control registers keep their reset bit in bit 1 too. */
#define ESP32S31_I2S_RST_EN		BIT(1)
#define ESP32S31_AHB_PDMA_RST_EN	BIT(1)
#define ESP32S31_AXI_PDMA_RST_EN	BIT(1)
/* LCD_CAM has one reset for its APB side and one for its core. */
#define ESP32S31_LCDCAM_RST_EN		(BIT(1) | BIT(3))
/* Both general-purpose SPI controllers keep their reset in bit 2. */
#define ESP32S31_GPSPI_RST_EN		BIT(2)
/* LEDC_CTRL0 holds the resets of both LED PWM controllers. */
#define ESP32S31_LEDC0_RST_EN		BIT(1)
#define ESP32S31_LEDC1_RST_EN		BIT(7)
/* Both TWAI controllers keep their reset in bit 4. */
#define ESP32S31_TWAI_RST_EN		BIT(4)
/* The four motor control PWM controllers keep their reset in bit 1. */
#define ESP32S31_MCPWM_RST_EN		BIT(1)

/*
 * LP_PERI_CLKRST comes from an optional phandle: without it the resets of
 * that window do not exist.
 */
#define ESP32S31_RST_MAP_HP_SYS_CLKRST		0
#define ESP32S31_RST_MAP_CNNT_SYS		1
#define ESP32S31_RST_MAP_LP_PERI_CLKRST		2
#define ESP32S31_RST_NUM_MAPS			3

struct esp_s31_rst_desc {
	u8 map_idx;
	u32 reg;
	u32 mask;
};

static const struct esp_s31_rst_desc esp_s31_rst_descs[ESP_S31_RST_NUM] = {
	[ESP_S31_RST_IOMUX] = {
		.reg = ESP32S31_HP_CLKRST_IOMUX_CTRL0,
		.mask = ESP32S31_IOMUX_I2C_RST_EN,
	},
	[ESP_S31_RST_I2C0] = {
		.reg = ESP32S31_HP_CLKRST_I2C0_CTRL0,
		.mask = ESP32S31_IOMUX_I2C_RST_EN,
	},
	[ESP_S31_RST_I2C1] = {
		.reg = ESP32S31_HP_CLKRST_I2C1_CTRL0,
		.mask = ESP32S31_IOMUX_I2C_RST_EN,
	},
	[ESP_S31_RST_EMAC] = {
		.map_idx = ESP32S31_RST_MAP_CNNT_SYS,
		.reg = ESP32S31_CNNT_HP_EMAC_CTRL,
		.mask = ESP32S31_EMAC_RST_EN,
	},
	[ESP_S31_RST_USB_OTGHS] = {
		.map_idx = ESP32S31_RST_MAP_CNNT_SYS,
		.reg = ESP32S31_CNNT_USB_OTG20_CTRL,
		.mask = ESP32S31_USB_OTGHS_RST_EN,
	},
	[ESP_S31_RST_PCNT0] = {
		.reg = ESP32S31_HP_CLKRST_PCNT_CTRL0,
		.mask = ESP32S31_PCNT0_RST_EN,
	},
	[ESP_S31_RST_PCNT1] = {
		.reg = ESP32S31_HP_CLKRST_PCNT_CTRL0,
		.mask = ESP32S31_PCNT1_RST_EN,
	},
	[ESP_S31_RST_SDMMC] = {
		.map_idx = ESP32S31_RST_MAP_CNNT_SYS,
		.reg = ESP32S31_CNNT_HP_SDMMC_CTRL,
		.mask = ESP32S31_SDMMC_RST_EN,
	},
	[ESP_S31_RST_ADC] = {
		.map_idx = ESP32S31_RST_MAP_LP_PERI_CLKRST,
		.reg = ESP32S31_LP_PERI_CLKRST_ADC_CTRL,
		.mask = ESP32S31_LP_ADC_RST_EN,
	},
	[ESP_S31_RST_RNG] = {
		.map_idx = ESP32S31_RST_MAP_LP_PERI_CLKRST,
		.reg = ESP32S31_LP_PERI_CLKRST_RNG_CTRL,
		.mask = ESP32S31_LP_RNG_RST_EN,
	},
	[ESP_S31_RST_TSENS] = {
		.map_idx = ESP32S31_RST_MAP_LP_PERI_CLKRST,
		.reg = ESP32S31_LP_PERI_CLKRST_TSENS_CTRL,
		.mask = ESP32S31_LP_TSENS_RST_EN,
	},
	[ESP_S31_RST_I2S0] = {
		.reg = ESP32S31_HP_CLKRST_I2S0_CTRL0,
		.mask = ESP32S31_I2S_RST_EN,
	},
	[ESP_S31_RST_I2S1] = {
		.reg = ESP32S31_HP_CLKRST_I2S1_CTRL0,
		.mask = ESP32S31_I2S_RST_EN,
	},
	[ESP_S31_RST_AHB_DMA] = {
		.reg = ESP32S31_HP_CLKRST_AHB_PDMA_CTRL0,
		.mask = ESP32S31_AHB_PDMA_RST_EN,
	},
	[ESP_S31_RST_AXI_DMA] = {
		.reg = ESP32S31_HP_CLKRST_AXI_PDMA_CTRL0,
		.mask = ESP32S31_AXI_PDMA_RST_EN,
	},
	[ESP_S31_RST_LCDCAM] = {
		.reg = ESP32S31_HP_CLKRST_LCDCAM_CTRL0,
		.mask = ESP32S31_LCDCAM_RST_EN,
	},
	[ESP_S31_RST_SPI2] = {
		.reg = ESP32S31_HP_CLKRST_GPSPI2_CTRL0,
		.mask = ESP32S31_GPSPI_RST_EN,
	},
	[ESP_S31_RST_SPI3] = {
		.reg = ESP32S31_HP_CLKRST_GPSPI3_CTRL0,
		.mask = ESP32S31_GPSPI_RST_EN,
	},
	[ESP_S31_RST_LEDC0] = {
		.reg = ESP32S31_HP_CLKRST_LEDC_CTRL0,
		.mask = ESP32S31_LEDC0_RST_EN,
	},
	[ESP_S31_RST_LEDC1] = {
		.reg = ESP32S31_HP_CLKRST_LEDC_CTRL0,
		.mask = ESP32S31_LEDC1_RST_EN,
	},
	[ESP_S31_RST_TWAI0] = {
		.reg = ESP32S31_HP_CLKRST_TWAI0_CTRL0,
		.mask = ESP32S31_TWAI_RST_EN,
	},
	[ESP_S31_RST_TWAI1] = {
		.reg = ESP32S31_HP_CLKRST_TWAI1_CTRL0,
		.mask = ESP32S31_TWAI_RST_EN,
	},
	[ESP_S31_RST_MCPWM0] = {
		.reg = ESP32S31_HP_CLKRST_MCPWM0_CTRL0,
		.mask = ESP32S31_MCPWM_RST_EN,
	},
	[ESP_S31_RST_MCPWM1] = {
		.reg = ESP32S31_HP_CLKRST_MCPWM1_CTRL0,
		.mask = ESP32S31_MCPWM_RST_EN,
	},
	[ESP_S31_RST_MCPWM2] = {
		.reg = ESP32S31_HP_CLKRST_MCPWM2_CTRL0,
		.mask = ESP32S31_MCPWM_RST_EN,
	},
	[ESP_S31_RST_MCPWM3] = {
		.reg = ESP32S31_HP_CLKRST_MCPWM3_CTRL0,
		.mask = ESP32S31_MCPWM_RST_EN,
	},
};

struct esp_s31_reset {
	struct reset_controller_dev rcdev;
	struct regmap *maps[ESP32S31_RST_NUM_MAPS];
};

static struct esp_s31_reset *to_esp_s31_reset(struct reset_controller_dev *rcdev)
{
	return container_of(rcdev, struct esp_s31_reset, rcdev);
}

static int esp_s31_reset_assert(struct reset_controller_dev *rcdev,
				unsigned long id)
{
	struct esp_s31_reset *rst = to_esp_s31_reset(rcdev);
	const struct esp_s31_rst_desc *d;

	if (id >= ESP_S31_RST_NUM)
		return -EINVAL;

	d = &esp_s31_rst_descs[id];
	if (!rst->maps[d->map_idx])
		return -ENODEV;

	return regmap_update_bits(rst->maps[d->map_idx], d->reg, d->mask, d->mask);
}

static int esp_s31_reset_deassert(struct reset_controller_dev *rcdev,
				  unsigned long id)
{
	struct esp_s31_reset *rst = to_esp_s31_reset(rcdev);
	const struct esp_s31_rst_desc *d;

	if (id >= ESP_S31_RST_NUM)
		return -EINVAL;

	d = &esp_s31_rst_descs[id];
	if (!rst->maps[d->map_idx])
		return -ENODEV;

	return regmap_update_bits(rst->maps[d->map_idx], d->reg, d->mask, 0);
}

static int esp_s31_reset_status(struct reset_controller_dev *rcdev,
				unsigned long id)
{
	struct esp_s31_reset *rst = to_esp_s31_reset(rcdev);
	const struct esp_s31_rst_desc *d;
	unsigned int val;
	int ret;

	if (id >= ESP_S31_RST_NUM)
		return -EINVAL;

	d = &esp_s31_rst_descs[id];
	if (!rst->maps[d->map_idx])
		return -ENODEV;

	ret = regmap_read(rst->maps[d->map_idx], d->reg, &val);
	if (ret)
		return ret;

	return !!(val & d->mask);
}

static const struct reset_control_ops esp_s31_reset_ops = {
	.assert = esp_s31_reset_assert,
	.deassert = esp_s31_reset_deassert,
	.status = esp_s31_reset_status,
};

static int esp_s31_reset_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct esp_s31_reset *rst;
	struct regmap *map;
	int ret;

	if (!dev->parent)
		return -ENODEV;

	rst = devm_kzalloc(dev, sizeof(*rst), GFP_KERNEL);
	if (!rst)
		return -ENOMEM;

	map = syscon_node_to_regmap(dev->parent->of_node);
	if (IS_ERR(map))
		return dev_err_probe(dev, PTR_ERR(map),
				     "failed to get parent syscon regmap\n");
	rst->maps[ESP32S31_RST_MAP_HP_SYS_CLKRST] = map;

	map = syscon_regmap_lookup_by_phandle(dev->of_node,
					      "esp,cnnt-sys");
	if (IS_ERR(map))
		return dev_err_probe(dev, PTR_ERR(map),
				     "failed to get cnnt-sys regmap\n");
	rst->maps[ESP32S31_RST_MAP_CNNT_SYS] = map;

	map = syscon_regmap_lookup_by_phandle_optional(dev->of_node,
						       "esp,lp-peri-clkrst");
	if (IS_ERR(map))
		return dev_err_probe(dev, PTR_ERR(map),
				     "failed to get lp-peri-clkrst regmap\n");
	rst->maps[ESP32S31_RST_MAP_LP_PERI_CLKRST] = map;

	rst->rcdev.ops = &esp_s31_reset_ops;
	rst->rcdev.owner = THIS_MODULE;
	rst->rcdev.dev = dev;
	rst->rcdev.of_node = dev->of_node;
	rst->rcdev.nr_resets = ESP_S31_RST_NUM;
	rst->rcdev.of_reset_n_cells = 1;

	ret = devm_reset_controller_register(dev, &rst->rcdev);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register reset controller\n");

	dev_info(dev, "ESP32-S31 reset provider registered\n");

	return 0;
}

static const struct of_device_id esp_s31_reset_of_match[] = {
	{ .compatible = "esp,esp32s31-reset" },
	{ }
};
MODULE_DEVICE_TABLE(of, esp_s31_reset_of_match);

static struct platform_driver esp_s31_reset_driver = {
	.probe = esp_s31_reset_probe,
	.driver = {
		.name = "esp32s31-reset",
		.of_match_table = esp_s31_reset_of_match,
	},
};
module_platform_driver(esp_s31_reset_driver);

MODULE_AUTHOR("Espressif Systems");
MODULE_DESCRIPTION("Espressif ESP32-S31 reset controller");
MODULE_LICENSE("GPL");
