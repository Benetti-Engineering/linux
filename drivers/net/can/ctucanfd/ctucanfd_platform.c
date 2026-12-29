// SPDX-License-Identifier: GPL-2.0-or-later
/*******************************************************************************
 *
 * CTU CAN FD IP Core
 *
 * Copyright (C) 2015-2018 Ondrej Ille <ondrej.ille@gmail.com> FEE CTU
 * Copyright (C) 2018-2021 Ondrej Ille <ondrej.ille@gmail.com> self-funded
 * Copyright (C) 2018-2019 Martin Jerabek <martin.jerabek01@gmail.com> FEE CTU
 * Copyright (C) 2018-2022 Pavel Pisa <pisa@cmp.felk.cvut.cz> FEE CTU/self-funded
 *
 * Project advisors:
 *     Jiri Novak <jnovak@fel.cvut.cz>
 *     Pavel Pisa <pisa@cmp.felk.cvut.cz>
 *
 * Department of Measurement         (http://meas.fel.cvut.cz/)
 * Faculty of Electrical Engineering (http://www.fel.cvut.cz)
 * Czech Technical University        (http://www.cvut.cz/)
 ******************************************************************************/

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/reset.h>

#include "ctucanfd.h"

#define DRV_NAME	"ctucanfd"

/* ESP32-S31 HP_SYSTEM CANn_MEM_LP_CTRL */
#define ESP32S31_CAN_MEM_LP_MODE		GENMASK(1, 0)
#define ESP32S31_CAN_MEM_LP_MODE_SHUT_DOWN	2
#define ESP32S31_CAN_MEM_LP_EN			BIT(2)
#define ESP32S31_CAN_MEM_FORCE_CTRL		BIT(3)

/**
 * struct ctucan_platform_data - What an integration of the core needs
 * @init: Makes the registers of the core accessible, called before any access
 */
struct ctucan_platform_data {
	int (*init)(struct device *dev);
};

static void ctucan_platform_set_drvdata(struct device *dev,
					struct net_device *ndev)
{
	struct platform_device *pdev = container_of(dev, struct platform_device,
						    dev);

	platform_set_drvdata(pdev, ndev);
}

static int ctucan_esp32s31_init(struct device *dev)
{
	struct clk_bulk_data *clks;
	struct reset_control *rst;
	struct regmap *hp_system;
	unsigned int mem_ctrl;
	int ret;

	hp_system = syscon_regmap_lookup_by_phandle_args(dev->of_node,
							 "esp,hp-system", 1,
							 &mem_ctrl);
	if (IS_ERR(hp_system))
		return dev_err_probe(dev, PTR_ERR(hp_system),
				     "failed to get the HP_SYSTEM syscon\n");

	rst = devm_reset_control_get_exclusive(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst),
				     "failed to get the reset\n");

	ret = devm_clk_bulk_get_all_enabled(dev, &clks);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to enable the clocks\n");

	ret = reset_control_assert(rst);
	if (!ret)
		ret = reset_control_deassert(rst);
	if (ret)
		return dev_err_probe(dev, ret, "failed to reset\n");

	/*
	 * The memory of the frame buffers is powered down out of reset. Leave
	 * its power to the power management unit.
	 */
	ret = regmap_update_bits(hp_system, mem_ctrl,
				 ESP32S31_CAN_MEM_LP_MODE |
				 ESP32S31_CAN_MEM_LP_EN |
				 ESP32S31_CAN_MEM_FORCE_CTRL,
				 FIELD_PREP(ESP32S31_CAN_MEM_LP_MODE,
					    ESP32S31_CAN_MEM_LP_MODE_SHUT_DOWN));
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to power the memory up\n");

	return 0;
}

/**
 * ctucan_platform_probe - Platform registration call
 * @pdev:	Handle to the platform device structure
 *
 * This function does all the memory allocation and registration for the CAN
 * device.
 *
 * Return: 0 on success and failure value on error
 */
static int ctucan_platform_probe(struct platform_device *pdev)
{
	const struct ctucan_platform_data *data;
	struct device	*dev = &pdev->dev;
	void __iomem *addr;
	int ret;
	unsigned int ntxbufs;
	int irq;

	/* Get the virtual base address for the device */
	addr = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(addr)) {
		ret = PTR_ERR(addr);
		goto err;
	}
	irq = platform_get_irq(pdev, 0);
	if (irq < 0) {
		ret = irq;
		goto err;
	}

	data = of_device_get_match_data(dev);
	if (data) {
		ret = data->init(dev);
		if (ret)
			goto err;
	}

	/* Number of tx bufs might be change in HW for future. If so,
	 * it will be passed as property via device tree
	 */
	ntxbufs = 4;
	ret = ctucan_probe_common(dev, addr, irq, ntxbufs, 0,
				  1, ctucan_platform_set_drvdata);

	if (ret < 0)
		platform_set_drvdata(pdev, NULL);

err:
	return ret;
}

/**
 * ctucan_platform_remove - Unregister the device after releasing the resources
 * @pdev:	Handle to the platform device structure
 *
 * This function frees all the resources allocated to the device.
 * Return: 0 always
 */
static void ctucan_platform_remove(struct platform_device *pdev)
{
	struct net_device *ndev = platform_get_drvdata(pdev);
	struct ctucan_priv *priv = netdev_priv(ndev);

	netdev_dbg(ndev, "ctucan_remove");

	unregister_candev(ndev);
	pm_runtime_disable(&pdev->dev);
	netif_napi_del(&priv->napi);
	free_candev(ndev);
}

static SIMPLE_DEV_PM_OPS(ctucan_platform_pm_ops, ctucan_suspend, ctucan_resume);

static const struct ctucan_platform_data ctucan_esp32s31_data = {
	.init = ctucan_esp32s31_init,
};

/* Match table for OF platform binding */
static const struct of_device_id ctucan_of_match[] = {
	{ .compatible = "ctu,ctucanfd-2", },
	{ .compatible = "ctu,ctucanfd", },
	{ .compatible = "esp,esp32s31-twaifd", .data = &ctucan_esp32s31_data },
	{ /* end of list */ },
};
MODULE_DEVICE_TABLE(of, ctucan_of_match);

static struct platform_driver ctucanfd_driver = {
	.probe	= ctucan_platform_probe,
	.remove = ctucan_platform_remove,
	.driver	= {
		.name = DRV_NAME,
		.pm = &ctucan_platform_pm_ops,
		.of_match_table	= ctucan_of_match,
	},
};

module_platform_driver(ctucanfd_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Martin Jerabek");
MODULE_DESCRIPTION("CTU CAN FD for platform");
