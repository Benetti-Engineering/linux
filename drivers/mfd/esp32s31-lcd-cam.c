// SPDX-License-Identifier: GPL-2.0
/*
 * Espressif ESP32-S31 LCD_CAM controller
 *
 * Copyright (C) 2026 Benetti Engineering sas
 *
 * Author: Giulio Benetti <giulio.benetti@benettiengineering.com>
 *
 * The controller has an LCD half and a camera half, which work on their own
 * but for what is held here: the register block with its interrupt registers,
 * the bus and core clocks, the reset and the low power control of the memory
 * inside the controller. Each half that a board uses, that is the one whose
 * port has an endpoint, gets a cell. The cells have no node of their own:
 * their drivers take the one of the controller.
 */

#include <linux/clk.h>
#include <linux/io.h>
#include <linux/mfd/core.h>
#include <linux/mfd/esp32s31-lcd-cam.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_graph.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/reset.h>

#define ESP_LCD_CAM_DATE			0xfc

/* HP_SYSTEM: low power control of the memory inside the controller */
#define ESP_HP_SYSTEM_LCDCAM_MEM_LP_CTRL	0x264
#define ESP_HP_SYSTEM_LCDCAM_MEM_LP_EN		BIT(2)
#define ESP_HP_SYSTEM_LCDCAM_MEM_LP_FORCE	BIT(3)

static const struct regmap_config esp_lcd_cam_regmap_config = {
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = ESP_LCD_CAM_DATE,
};

/* Indexed by the port of the half. */
static const struct mfd_cell esp_lcd_cam_cells[] = {
	{ .name = "esp32s31-lcd" },
	{ .name = "esp32s31-cam" },
};

static void esp_lcd_cam_assert_reset(void *data)
{
	reset_control_assert(data);
}

static int esp_lcd_cam_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct regmap *regmap, *hp_system;
	void __iomem *base;
	struct clk *clk;
	unsigned int i;
	int ret;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	regmap = devm_regmap_init_mmio(dev, base, &esp_lcd_cam_regmap_config);
	if (IS_ERR(regmap))
		return PTR_ERR(regmap);

	hp_system = syscon_regmap_lookup_by_phandle(dev->of_node,
						    "esp,hp-system");
	if (IS_ERR(hp_system))
		return dev_err_probe(dev, PTR_ERR(hp_system),
				     "failed to get the HP_SYSTEM syscon\n");

	clk = devm_clk_get_enabled(dev, "bus");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "failed to get the bus clock\n");

	clk = devm_clk_get_enabled(dev, "core");
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "failed to get the core clock\n");

	rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst),
				     "failed to get the reset\n");

	/* Start from the reset state, whatever the boot stages left. */
	ret = reset_control_assert(rst);
	if (!ret)
		ret = reset_control_deassert(rst);
	if (ret)
		return dev_err_probe(dev, ret, "failed to reset\n");

	ret = devm_add_action_or_reset(dev, esp_lcd_cam_assert_reset, rst);
	if (ret)
		return ret;

	regmap_write(regmap, ESP_LCD_CAM_INT_ENA, 0);
	regmap_write(regmap, ESP_LCD_CAM_INT_CLR, ESP_LCD_CAM_INT_ALL);

	/* The memory is left to the power management unit, as the vendor HAL does. */
	ret = regmap_clear_bits(hp_system, ESP_HP_SYSTEM_LCDCAM_MEM_LP_CTRL,
				ESP_HP_SYSTEM_LCDCAM_MEM_LP_EN |
				ESP_HP_SYSTEM_LCDCAM_MEM_LP_FORCE);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(esp_lcd_cam_cells); i++) {
		struct device_node *ep;

		ep = of_graph_get_endpoint_by_regs(dev->of_node, i, -1);
		if (!ep)
			continue;

		of_node_put(ep);

		ret = devm_mfd_add_devices(dev, PLATFORM_DEVID_NONE,
					   &esp_lcd_cam_cells[i], 1, NULL, 0,
					   NULL);
		if (ret)
			return dev_err_probe(dev, ret, "failed to add %s\n",
					     esp_lcd_cam_cells[i].name);
	}

	return 0;
}

static const struct of_device_id esp_lcd_cam_of_match[] = {
	{ .compatible = "esp,esp32s31-lcd-cam" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, esp_lcd_cam_of_match);

static struct platform_driver esp_lcd_cam_driver = {
	.probe = esp_lcd_cam_probe,
	.driver = {
		.name = "esp32s31-lcd-cam",
		.of_match_table = esp_lcd_cam_of_match,
		/* The memory of mapped buffers would go with the cells. */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(esp_lcd_cam_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Espressif ESP32-S31 LCD_CAM controller driver");
MODULE_LICENSE("GPL");
