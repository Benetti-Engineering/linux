// SPDX-License-Identifier: GPL-2.0-only
/*
 * D-Robotics X5 eFuse shadow registers
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 */

#include <linux/clk.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/nvmem-provider.h>
#include <linux/platform_device.h>

struct x5_efuse {
	void __iomem *base;
};

/* Read whole 32-bit registers, as for the other APB registers */
static int x5_efuse_read(void *context, unsigned int offset, void *val,
			 size_t bytes)
{
	struct x5_efuse *efuse = context;
	u8 *buf = val;

	while (bytes--) {
		u32 word = readl(efuse->base + ALIGN_DOWN(offset, 4));

		*buf++ = word >> (8 * (offset % 4));
		offset++;
	}

	return 0;
}

static int x5_efuse_probe(struct platform_device *pdev)
{
	struct nvmem_config config = {
		.name = "x5-efuse",
		.read_only = true,
		.stride = 1,
		.word_size = 1,
		.reg_read = x5_efuse_read,
	};
	struct device *dev = &pdev->dev;
	struct nvmem_device *nvmem;
	struct x5_efuse *efuse;
	struct resource *res;
	struct clk *clk;

	efuse = devm_kzalloc(dev, sizeof(*efuse), GFP_KERNEL);
	if (!efuse)
		return -ENOMEM;

	efuse->base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(efuse->base))
		return PTR_ERR(efuse->base);

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get the clock\n");

	config.dev = dev;
	config.priv = efuse;
	config.size = resource_size(res);

	nvmem = devm_nvmem_register(dev, &config);

	return PTR_ERR_OR_ZERO(nvmem);
}

static const struct of_device_id x5_efuse_of_match[] = {
	{ .compatible = "d-robotics,x5-efuse" },
	{ }
};
MODULE_DEVICE_TABLE(of, x5_efuse_of_match);

static struct platform_driver x5_efuse_driver = {
	.probe = x5_efuse_probe,
	.driver = {
		.name = "x5-efuse",
		.of_match_table = x5_efuse_of_match,
	},
};
module_platform_driver(x5_efuse_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("D-Robotics X5 eFuse driver");
MODULE_LICENSE("GPL");
