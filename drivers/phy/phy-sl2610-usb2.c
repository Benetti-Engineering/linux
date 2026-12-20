// SPDX-License-Identifier: GPL-2.0-only
/*
 * Synaptics SL2610 USB2 PHY driver
 *
 * Based on the Synaptics Astra SDK driver by Benson Gui.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/reset.h>

#define SL2610_USB_PHY_CTRL0		0x0
#define  SL2610_CTRL0_TXVREFTUNE	GENMASK(27, 24)
#define SL2610_USB_PHY_CTRL1		0x4
#define  SL2610_CTRL1_DPPULLDOWN	BIT(27)
#define  SL2610_CTRL1_DMPULLDOWN	BIT(28)
#define  SL2610_CTRL1_IDDIG		BIT(29)
#define SL2610_USB_PHY_CTRL2		0x8
#define  SL2610_CTRL2_SIDDQ		BIT(1)

struct sl2610_usb2_phy {
	void __iomem *base;
	struct clk *clk;
	struct reset_control *rst;
};

static int sl2610_usb2_phy_power_on(struct phy *phy)
{
	struct sl2610_usb2_phy *priv = phy_get_drvdata(phy);
	u32 val;
	int ret;

	ret = clk_prepare_enable(priv->clk);
	if (ret)
		return ret;

	ret = reset_control_deassert(priv->rst);
	if (ret) {
		clk_disable_unprepare(priv->clk);
		return ret;
	}
	udelay(100);

	val = readl(priv->base + SL2610_USB_PHY_CTRL2);
	val &= ~SL2610_CTRL2_SIDDQ;
	writel(val, priv->base + SL2610_USB_PHY_CTRL2);

	/* HS DC voltage level adjustment, as set by the vendor SDK */
	val = readl(priv->base + SL2610_USB_PHY_CTRL0);
	val &= ~SL2610_CTRL0_TXVREFTUNE;
	val |= FIELD_PREP(SL2610_CTRL0_TXVREFTUNE, 0xf);
	writel(val, priv->base + SL2610_USB_PHY_CTRL0);

	return 0;
}

static int sl2610_usb2_phy_power_off(struct phy *phy)
{
	struct sl2610_usb2_phy *priv = phy_get_drvdata(phy);
	u32 val;

	val = readl(priv->base + SL2610_USB_PHY_CTRL2);
	val |= SL2610_CTRL2_SIDDQ;
	writel(val, priv->base + SL2610_USB_PHY_CTRL2);

	clk_disable_unprepare(priv->clk);

	return 0;
}

static int sl2610_usb2_phy_set_mode(struct phy *phy, enum phy_mode mode,
				    int submode)
{
	struct sl2610_usb2_phy *priv = phy_get_drvdata(phy);
	u32 val;

	val = readl(priv->base + SL2610_USB_PHY_CTRL1);

	switch (mode) {
	case PHY_MODE_USB_HOST:
		val |= SL2610_CTRL1_DPPULLDOWN | SL2610_CTRL1_DMPULLDOWN;
		val &= ~SL2610_CTRL1_IDDIG;
		break;
	case PHY_MODE_USB_DEVICE:
		val &= ~(SL2610_CTRL1_DPPULLDOWN | SL2610_CTRL1_DMPULLDOWN);
		val |= SL2610_CTRL1_IDDIG;
		break;
	case PHY_MODE_USB_OTG:
		return 0;
	default:
		return -EINVAL;
	}

	writel(val, priv->base + SL2610_USB_PHY_CTRL1);

	return 0;
}

static const struct phy_ops sl2610_usb2_phy_ops = {
	.power_on	= sl2610_usb2_phy_power_on,
	.power_off	= sl2610_usb2_phy_power_off,
	.set_mode	= sl2610_usb2_phy_set_mode,
	.owner		= THIS_MODULE,
};

static int sl2610_usb2_phy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phy_provider *provider;
	struct sl2610_usb2_phy *priv;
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

	priv->rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(priv->rst))
		return dev_err_probe(dev, PTR_ERR(priv->rst),
				     "failed to get reset\n");

	phy = devm_phy_create(dev, NULL, &sl2610_usb2_phy_ops);
	if (IS_ERR(phy))
		return dev_err_probe(dev, PTR_ERR(phy), "failed to create PHY\n");

	phy_set_drvdata(phy, priv);

	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);

	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id sl2610_usb2_phy_of_match[] = {
	{ .compatible = "syna,sl2610-usb2-phy" },
	{ }
};
MODULE_DEVICE_TABLE(of, sl2610_usb2_phy_of_match);

static struct platform_driver sl2610_usb2_phy_driver = {
	.probe	= sl2610_usb2_phy_probe,
	.driver	= {
		.name		= "phy-sl2610-usb2",
		.of_match_table	= sl2610_usb2_phy_of_match,
	},
};
module_platform_driver(sl2610_usb2_phy_driver);

MODULE_DESCRIPTION("Synaptics SL2610 USB2 PHY driver");
MODULE_LICENSE("GPL");
