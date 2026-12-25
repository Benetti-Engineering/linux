// SPDX-License-Identifier: GPL-2.0
/*
 * Bouffalo Lab BL808 SDHCI platform driver
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/mmc/host.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/reset.h>

#include "sdhci-pltfm.h"

#define BL808_SDHCI_TX_CFG		0x118
#define  BL808_SDHCI_TX_INT_CLK_SEL	BIT(30)

static u16 bl808_sdhci_readw(struct sdhci_host *host, int reg)
{
	switch (reg) {
	case SDHCI_HOST_VERSION:
	case SDHCI_SLOT_INT_STATUS:
		/* These are not implemented and return garbage */
		return 0;
	default:
		return readw(host->ioaddr + reg);
	}
}

static void bl808_sdhci_reset(struct sdhci_host *host, u8 mask)
{
	sdhci_reset(host, mask);

	/* Clock the outputs from the internal clock */
	if (mask & SDHCI_RESET_ALL)
		sdhci_writel(host, sdhci_readl(host, BL808_SDHCI_TX_CFG) |
			     BL808_SDHCI_TX_INT_CLK_SEL, BL808_SDHCI_TX_CFG);
}

static const struct sdhci_ops bl808_sdhci_ops = {
	.read_w			= bl808_sdhci_readw,
	.set_clock		= sdhci_set_clock,
	.set_bus_width		= sdhci_set_bus_width,
	.set_uhs_signaling	= sdhci_set_uhs_signaling,
	.get_max_clock		= sdhci_pltfm_clk_get_max_clock,
	.reset			= bl808_sdhci_reset,
};

static const struct sdhci_pltfm_data bl808_sdhci_pdata = {
	.ops	= &bl808_sdhci_ops,
	.quirks	= SDHCI_QUIRK_NO_SIMULT_VDD_AND_POWER |
		  SDHCI_QUIRK_NO_BUSY_IRQ |
		  SDHCI_QUIRK_BROKEN_TIMEOUT_VAL |
		  SDHCI_QUIRK_CAP_CLOCK_BASE_BROKEN,
};

static int bl808_sdhci_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sdhci_pltfm_host *pltfm_host;
	struct reset_control *rst;
	struct sdhci_host *host;
	struct clk *bus_clk;
	int ret;

	host = sdhci_pltfm_init(pdev, &bl808_sdhci_pdata, 0);
	if (IS_ERR(host))
		return PTR_ERR(host);

	pltfm_host = sdhci_priv(host);

	pltfm_host->clk = devm_clk_get_enabled(dev, "core");
	if (IS_ERR(pltfm_host->clk))
		return dev_err_probe(dev, PTR_ERR(pltfm_host->clk),
				     "failed to get core clock\n");

	bus_clk = devm_clk_get_enabled(dev, "bus");
	if (IS_ERR(bus_clk))
		return dev_err_probe(dev, PTR_ERR(bus_clk),
				     "failed to get bus clock\n");

	rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "failed to get reset\n");

	ret = reset_control_reset(rst);
	if (ret)
		return ret;

	ret = mmc_of_parse(host->mmc);
	if (ret)
		return ret;

	sdhci_get_of_property(pdev);

	return sdhci_add_host(host);
}

static const struct of_device_id bl808_sdhci_of_match[] = {
	{ .compatible = "bflb,bl808-sdhci" },
	{ }
};
MODULE_DEVICE_TABLE(of, bl808_sdhci_of_match);

static struct platform_driver bl808_sdhci_driver = {
	.probe	= bl808_sdhci_probe,
	.remove	= sdhci_pltfm_remove,
	.driver	= {
		.name = "sdhci-bl808",
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
		.of_match_table = bl808_sdhci_of_match,
	},
};
module_platform_driver(bl808_sdhci_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Bouffalo Lab BL808 SDHCI driver");
MODULE_LICENSE("GPL");
