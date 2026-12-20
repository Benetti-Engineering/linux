// SPDX-License-Identifier: GPL-2.0-only
/*
 * D-Robotics X5 DWMAC glue layer
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/mfd/syscon.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/phy.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/slab.h>

#include "stmmac_platform.h"

#define X5_ENET_CTRL			0x0
#define X5_ENET_CTRL_INTF		GENMASK(3, 0)
/* These include the enable bit of the interface clock */
#define X5_ENET_CTRL_INTF_RGMII		0x9
#define X5_ENET_CTRL_INTF_RMII		0xc

struct x5_dwmac {
	struct regmap *hsio;
	u32 intf;
};

static int x5_dwmac_init(struct device *dev, void *priv)
{
	struct x5_dwmac *dwmac = priv;

	return regmap_update_bits(dwmac->hsio, X5_ENET_CTRL, X5_ENET_CTRL_INTF,
				  dwmac->intf);
}

static int x5_dwmac_probe(struct platform_device *pdev)
{
	/*
	 * The "rgmii" clock is only the source of the interface clock, which the
	 * hardware divides according to the speed selected in the MAC. Its rate
	 * must not follow the link speed.
	 */
	static const char * const clk_ids[] = { "axi", "rgmii", "ref" };
	struct plat_stmmacenet_data *plat;
	struct stmmac_resources res;
	struct device *dev = &pdev->dev;
	struct x5_dwmac *dwmac;
	unsigned int i;
	int ret;

	dwmac = devm_kzalloc_obj(dev, *dwmac);
	if (!dwmac)
		return -ENOMEM;

	ret = stmmac_get_platform_resources(pdev, &res);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get platform resources\n");

	plat = devm_stmmac_probe_config_dt(pdev, res.mac);
	if (IS_ERR(plat))
		return dev_err_probe(dev, PTR_ERR(plat), "failed to parse DT parameters\n");

	switch (plat->phy_interface) {
	case PHY_INTERFACE_MODE_RGMII:
	case PHY_INTERFACE_MODE_RGMII_ID:
	case PHY_INTERFACE_MODE_RGMII_RXID:
	case PHY_INTERFACE_MODE_RGMII_TXID:
		dwmac->intf = X5_ENET_CTRL_INTF_RGMII;
		break;
	case PHY_INTERFACE_MODE_RMII:
		dwmac->intf = X5_ENET_CTRL_INTF_RMII;
		break;
	default:
		return dev_err_probe(dev, -EINVAL, "unsupported phy-mode %s\n",
				     phy_modes(plat->phy_interface));
	}

	dwmac->hsio = syscon_regmap_lookup_by_phandle(dev->of_node, "d-robotics,hsio");
	if (IS_ERR(dwmac->hsio))
		return dev_err_probe(dev, PTR_ERR(dwmac->hsio),
				     "failed to get the HSIO syscon\n");

	for (i = 0; i < ARRAY_SIZE(clk_ids); i++) {
		struct clk *clk = devm_clk_get_enabled(dev, clk_ids[i]);

		if (IS_ERR(clk))
			return dev_err_probe(dev, PTR_ERR(clk),
					     "failed to get the %s clock\n", clk_ids[i]);
	}

	plat->flags |= STMMAC_FLAG_SPH_DISABLE | STMMAC_FLAG_RX_CLK_RUNS_IN_LPI;
	plat->init = x5_dwmac_init;
	plat->bsp_priv = dwmac;

	return devm_stmmac_pltfr_probe(pdev, plat, &res);
}

static const struct of_device_id x5_dwmac_of_match[] = {
	{ .compatible = "d-robotics,x5-dwmac" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, x5_dwmac_of_match);

static struct platform_driver x5_dwmac_driver = {
	.probe = x5_dwmac_probe,
	.driver = {
		.name = "d-robotics-dwmac",
		.pm = &stmmac_pltfr_pm_ops,
		.of_match_table = x5_dwmac_of_match,
	},
};
module_platform_driver(x5_dwmac_driver);

MODULE_DESCRIPTION("D-Robotics X5 DWMAC glue layer");
MODULE_LICENSE("GPL");
