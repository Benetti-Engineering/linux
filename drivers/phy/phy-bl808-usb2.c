// SPDX-License-Identifier: GPL-2.0
/*
 * Bouffalo Lab BL808 USB 2.0 PHY driver
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>

#define USB_CTL				0x0
#define  USB_CTL_IDDIG			BIT(5)
#define  USB_CTL_EXT_SUSP_N		BIT(1)
#define  USB_CTL_SW_RST_N		BIT(0)
#define USB_PHY_CTRL			0x4
#define  USB_PHY_CTRL_PU_PSW		BIT(6)
#define  USB_PHY_CTRL_XTLSEL		GENMASK(3, 2)
#define  USB_PHY_CTRL_PONRST		BIT(0)

struct bl808_usb2_phy {
	void __iomem *base;
	struct clk *clk;
};

static void bl808_usb2_phy_update(struct bl808_usb2_phy *priv, u32 reg,
				  u32 mask, u32 val)
{
	writel((readl(priv->base + reg) & ~mask) | val, priv->base + reg);
}

static int bl808_usb2_phy_init(struct phy *phy)
{
	struct bl808_usb2_phy *priv = phy_get_drvdata(phy);
	int ret;

	ret = clk_prepare_enable(priv->clk);
	if (ret)
		return ret;

	/* 0 selects the 40 MHz crystal */
	bl808_usb2_phy_update(priv, USB_PHY_CTRL, USB_PHY_CTRL_XTLSEL, 0);
	bl808_usb2_phy_update(priv, USB_PHY_CTRL, 0, USB_PHY_CTRL_PU_PSW);
	bl808_usb2_phy_update(priv, USB_PHY_CTRL, 0, USB_PHY_CTRL_PONRST);
	udelay(1);
	bl808_usb2_phy_update(priv, USB_CTL, USB_CTL_SW_RST_N, 0);
	udelay(1);
	bl808_usb2_phy_update(priv, USB_CTL, 0, USB_CTL_EXT_SUSP_N);

	/* The clock for the controller takes 1.2 ms to start */
	usleep_range(3000, 4000);
	bl808_usb2_phy_update(priv, USB_CTL, 0, USB_CTL_SW_RST_N);
	usleep_range(2000, 3000);

	return 0;
}

static int bl808_usb2_phy_exit(struct phy *phy)
{
	struct bl808_usb2_phy *priv = phy_get_drvdata(phy);

	bl808_usb2_phy_update(priv, USB_CTL,
			      USB_CTL_SW_RST_N | USB_CTL_EXT_SUSP_N, 0);
	bl808_usb2_phy_update(priv, USB_PHY_CTRL,
			      USB_PHY_CTRL_PU_PSW | USB_PHY_CTRL_PONRST, 0);
	clk_disable_unprepare(priv->clk);

	return 0;
}

static int bl808_usb2_phy_set_mode(struct phy *phy, enum phy_mode mode,
				   int submode)
{
	struct bl808_usb2_phy *priv = phy_get_drvdata(phy);

	/* This is the ID pin for the controller: low for host */
	switch (mode) {
	case PHY_MODE_USB_HOST:
		bl808_usb2_phy_update(priv, USB_CTL, USB_CTL_IDDIG, 0);
		return 0;
	case PHY_MODE_USB_DEVICE:
		bl808_usb2_phy_update(priv, USB_CTL, 0, USB_CTL_IDDIG);
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct phy_ops bl808_usb2_phy_ops = {
	.init		= bl808_usb2_phy_init,
	.exit		= bl808_usb2_phy_exit,
	.set_mode	= bl808_usb2_phy_set_mode,
	.owner		= THIS_MODULE,
};

static int bl808_usb2_phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phy_provider *provider;
	struct bl808_usb2_phy *priv;
	struct phy *phy;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	priv->clk = devm_clk_get(dev, NULL);
	if (IS_ERR(priv->clk))
		return dev_err_probe(dev, PTR_ERR(priv->clk),
				     "failed to get clock\n");

	phy = devm_phy_create(dev, NULL, &bl808_usb2_phy_ops);
	if (IS_ERR(phy))
		return dev_err_probe(dev, PTR_ERR(phy),
				     "failed to create PHY\n");

	phy_set_drvdata(phy, priv);

	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);

	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id bl808_usb2_phy_of_match[] = {
	{ .compatible = "bflb,bl808-usb2-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, bl808_usb2_phy_of_match);

static struct platform_driver bl808_usb2_phy_driver = {
	.probe = bl808_usb2_phy_probe,
	.driver = {
		.name = "bl808-usb2-phy",
		.of_match_table = bl808_usb2_phy_of_match,
	},
};
module_platform_driver(bl808_usb2_phy_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Bouffalo Lab BL808 USB 2.0 PHY driver");
MODULE_LICENSE("GPL");
