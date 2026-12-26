// SPDX-License-Identifier: GPL-2.0
/*
 * Bouffalo Lab BL808 eFuse driver
 *
 * The controller loads each bank of fuses into a set of registers, to be read
 * from there. Programming the fuses is not supported.
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/nvmem-provider.h>
#include <linux/platform_device.h>
#include <linux/string.h>

#define EF_DATA				0x000
#define EF_IF_CTRL_0			0x800
#define EF_IF_CTRL_1			0x900
/* These are the same in both, but the last two are only in the first one */
#define  EF_IF_INT_CLR			BIT(21)
#define  EF_IF_PROT			GENMASK(15, 8)
#define   EF_IF_PROT_KEY		0xbf
#define  EF_IF_TRIG			BIT(4)
#define  EF_IF_BUSY			BIT(2)
#define  EF_IF_AUTO_RD_EN		BIT(18)
#define  EF_IF_0_AUTOLOAD_DONE		BIT(1)

#define EF_BANK_SIZE			128
#define EF_NR_BANKS			2
#define EF_SIZE				(EF_BANK_SIZE * EF_NR_BANKS)
#define EF_TIMEOUT_US			10000

/* Without the read/write bit, so that this can't ever program the fuses */
#define EF_IF_IDLE	(FIELD_PREP(EF_IF_PROT, EF_IF_PROT_KEY) | EF_IF_INT_CLR)
#define EF_IF_0_IDLE	(EF_IF_IDLE | EF_IF_AUTO_RD_EN)

struct bl808_efuse {
	void __iomem *base;
};

static int bl808_efuse_wait_idle(struct bl808_efuse *priv, unsigned int reg)
{
	u32 val;

	return readl_poll_timeout(priv->base + reg, val, !(val & EF_IF_BUSY),
				  10, EF_TIMEOUT_US);
}

static int bl808_efuse_load(struct bl808_efuse *priv)
{
	unsigned int i;
	u32 val;
	int ret;

	ret = bl808_efuse_wait_idle(priv, EF_IF_CTRL_0);
	if (ret)
		return ret;
	ret = bl808_efuse_wait_idle(priv, EF_IF_CTRL_1);
	if (ret)
		return ret;

	writel(EF_IF_0_IDLE, priv->base + EF_IF_CTRL_0);
	writel(EF_IF_IDLE, priv->base + EF_IF_CTRL_1);
	udelay(4);

	/* The load only sets bits */
	for (i = 0; i < EF_SIZE; i += 4)
		writel(0, priv->base + EF_DATA + i);

	writel(EF_IF_0_IDLE | EF_IF_TRIG, priv->base + EF_IF_CTRL_0);
	udelay(10);
	ret = readl_poll_timeout(priv->base + EF_IF_CTRL_0, val,
				 !(val & EF_IF_BUSY) &&
				 (val & EF_IF_0_AUTOLOAD_DONE), 10,
				 EF_TIMEOUT_US);
	writel(EF_IF_0_IDLE, priv->base + EF_IF_CTRL_0);
	if (ret)
		return ret;

	writel(EF_IF_IDLE | EF_IF_TRIG, priv->base + EF_IF_CTRL_1);
	udelay(10);
	ret = bl808_efuse_wait_idle(priv, EF_IF_CTRL_1);
	writel(EF_IF_IDLE, priv->base + EF_IF_CTRL_1);

	return ret;
}

static int bl808_efuse_read(void *context, unsigned int offset, void *val,
			    size_t bytes)
{
	struct bl808_efuse *priv = context;
	u8 *buf = val;

	while (bytes) {
		unsigned int shift = offset % 4;
		size_t len = min(bytes, (size_t)(4 - shift));
		__le32 word;

		word = cpu_to_le32(readl(priv->base + EF_DATA + offset - shift));
		memcpy(buf, (u8 *)&word + shift, len);
		buf += len;
		offset += len;
		bytes -= len;
	}

	return 0;
}

/* The MAC address is stored starting from its last byte */
static int bl808_efuse_mac_post_process(void *priv, const char *id, int index,
					unsigned int offset, void *data,
					size_t bytes)
{
	u8 *buf = data;
	size_t i;

	for (i = 0; i < bytes / 2; i++)
		swap(buf[i], buf[bytes - 1 - i]);

	return 0;
}

static void bl808_efuse_fixup_cell_info(struct nvmem_device *nvmem,
					struct nvmem_cell_info *cell)
{
	if (!strcmp(cell->name, "mac-address"))
		cell->read_post_process = bl808_efuse_mac_post_process;
}

static int bl808_efuse_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct nvmem_config config = {
		.dev = dev,
		.name = "bl808-efuse",
		.id = NVMEM_DEVID_NONE,
		.owner = THIS_MODULE,
		.read_only = true,
		.root_only = true,
		.size = EF_SIZE,
		.word_size = 1,
		.stride = 1,
		.reg_read = bl808_efuse_read,
		.fixup_dt_cell_info = bl808_efuse_fixup_cell_info,
	};
	struct bl808_efuse *priv;
	struct clk *clk;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get clock\n");

	ret = bl808_efuse_load(priv);
	if (ret)
		return dev_err_probe(dev, ret, "failed to load the fuses\n");

	config.priv = priv;

	return PTR_ERR_OR_ZERO(devm_nvmem_register(dev, &config));
}

static const struct of_device_id bl808_efuse_of_match[] = {
	{ .compatible = "bflb,bl808-efuse" },
	{ }
};
MODULE_DEVICE_TABLE(of, bl808_efuse_of_match);

static struct platform_driver bl808_efuse_driver = {
	.probe = bl808_efuse_probe,
	.driver = {
		.name = "bl808-efuse",
		.of_match_table = bl808_efuse_of_match,
	},
};
module_platform_driver(bl808_efuse_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Bouffalo Lab BL808 eFuse driver");
MODULE_LICENSE("GPL");
