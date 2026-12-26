// SPDX-License-Identifier: GPL-2.0-only
/*
 * D-Robotics X5 reset driver
 *
 * The resets are part of the clock and reset modules (CRM), the clock driver
 * creates one auxiliary device for each of them.
 */

#include <linux/auxiliary_bus.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/reset-controller.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include <linux/soc/d-robotics/x5-noc.h>

#include <dt-bindings/reset/d-robotics,x5-crm.h>

#define X5_AON_RST		0x04
#define X5_DSP_RST		0x14
#define X5_TOP_RST		0x54
#define X5_MIX_RST		0x9c
#define X5_HSIO_RST		0xa4
#define X5_LSIO0_RST		0xac
#define X5_LSIO1_RST		0xb4

struct x5_reset_map {
	u32 mask;
	u16 offset;
	u16 noc_port;
};

struct x5_reset_data {
	const struct x5_reset_map *resets;
	unsigned int num_resets;
};

struct x5_reset {
	struct reset_controller_dev rcdev;
	const struct x5_reset_map *resets;
	void __iomem *base;
	struct regmap *noc;
	spinlock_t lock; /* protects the reset registers */
};

static const struct x5_reset_map x5_aon_resets[] = {
	[X5_AON_PMU_CNT_RESET]	= { BIT(0), X5_AON_RST },
	[X5_AON_GPIO_RESET]	= { BIT(2), X5_AON_RST },
	[X5_AON_RTC_RESET]	= { BIT(3) | BIT(4), X5_AON_RST },
};

static const struct x5_reset_map x5_dsp_resets[] = {
	[X5_DSP_GPIO_RESET]	= { BIT(13), X5_DSP_RST },
	[X5_DSP_UART_RESET]	= { BIT(14), X5_DSP_RST },
	[X5_DSP_I2C_RESET]	= { BIT(19), X5_DSP_RST },
	[X5_DSP_SPI_RESET]	= { BIT(20), X5_DSP_RST },
	[X5_DSP_I2S0_RESET]	= { BIT(15) | BIT(16), X5_DSP_RST },
	[X5_DSP_I2S1_RESET]	= { BIT(17) | BIT(18), X5_DSP_RST },
	[X5_DSP_DMA_RESET]	= { BIT(6) | BIT(7), X5_DSP_RST, X5_NOC_PORT_DSP_DMA },
};

static const struct x5_reset_map x5_hps_resets[] = {
	[X5_WDT_RESET]		= { BIT(4), X5_TOP_RST },
	[X5_DMA_RESET]		= { BIT(5) | BIT(6), X5_TOP_RST, X5_NOC_PORT_DMA },
	[X5_PVT_RESET]		= { BIT(11), X5_TOP_RST },
	[X5_DC8000_RESET]	= { GENMASK(3, 2), X5_MIX_RST, X5_NOC_PORT_DC8000 },
	[X5_BT1120_RESET]	= { BIT(4), X5_MIX_RST, X5_NOC_PORT_BT1120 },
	[X5_GPU_GC8000_RESET]	= { GENMASK(9, 7), X5_MIX_RST, X5_NOC_PORT_GPU3D },
	[X5_GPU_GC820_RESET]	= { GENMASK(12, 10), X5_MIX_RST, X5_NOC_PORT_GPU2D },
	[X5_VIDEO_CODEC_RESET]	= { GENMASK(26, 23), X5_MIX_RST, X5_NOC_PORT_VIDEO },
	[X5_HSIO_QSPI_RESET]	= { BIT(0), X5_HSIO_RST, X5_NOC_PORT_QSPI },
	[X5_HSIO_ENET_RESET]	= { BIT(1), X5_HSIO_RST, X5_NOC_PORT_ENET },
	[X5_HSIO_EMMC_RESET]	= { BIT(2), X5_HSIO_RST, X5_NOC_PORT_EMMC },
	[X5_HSIO_SD_RESET]	= { BIT(3), X5_HSIO_RST, X5_NOC_PORT_SD },
	[X5_HSIO_SDIO_RESET]	= { BIT(4), X5_HSIO_RST, X5_NOC_PORT_SDIO },
	[X5_HSIO_USB2_RESET]	= { BIT(5), X5_HSIO_RST, X5_NOC_PORT_USB2 },
	[X5_HSIO_USB3_RESET]	= { BIT(6), X5_HSIO_RST, X5_NOC_PORT_USB3 },
	[X5_HSIO_GPIO0_RESET]	= { BIT(9), X5_HSIO_RST },
	[X5_HSIO_GPIO1_RESET]	= { BIT(10), X5_HSIO_RST },
	[X5_LSIO_UART1_RESET]	= { BIT(1) | BIT(6), X5_LSIO0_RST },
	[X5_LSIO_UART2_RESET]	= { BIT(2) | BIT(7), X5_LSIO0_RST },
	[X5_LSIO_UART3_RESET]	= { BIT(3) | BIT(8), X5_LSIO0_RST },
	[X5_LSIO_UART4_RESET]	= { BIT(4) | BIT(9), X5_LSIO0_RST },
	[X5_LSIO_UART5_RESET]	= { BIT(2) | BIT(4), X5_LSIO1_RST },
	[X5_LSIO_UART6_RESET]	= { BIT(3) | BIT(5), X5_LSIO1_RST },
	[X5_LSIO_UART7_RESET]	= { BIT(0) | BIT(5), X5_LSIO0_RST },
	[X5_LSIO_SPI0_RESET]	= { BIT(10), X5_LSIO0_RST },
	[X5_LSIO_SPI1_RESET]	= { BIT(11), X5_LSIO0_RST },
	[X5_LSIO_SPI2_RESET]	= { BIT(12), X5_LSIO0_RST },
	[X5_LSIO_SPI3_RESET]	= { BIT(13), X5_LSIO0_RST },
	[X5_LSIO_SPI4_RESET]	= { BIT(14), X5_LSIO0_RST },
	[X5_LSIO_SPI5_RESET]	= { BIT(15), X5_LSIO0_RST },
	[X5_LSIO_GPIO0_RESET]	= { BIT(20), X5_LSIO0_RST },
	[X5_LSIO_GPIO1_RESET]	= { BIT(21), X5_LSIO0_RST },
	[X5_LSIO_I2C0_RESET]	= { BIT(22), X5_LSIO0_RST },
	[X5_LSIO_I2C1_RESET]	= { BIT(23), X5_LSIO0_RST },
	[X5_LSIO_I2C2_RESET]	= { BIT(24), X5_LSIO0_RST },
	[X5_LSIO_I2C3_RESET]	= { BIT(25), X5_LSIO0_RST },
	[X5_LSIO_I2C4_RESET]	= { BIT(26), X5_LSIO0_RST },
	[X5_LSIO_I2C5_RESET]	= { BIT(6), X5_LSIO1_RST },
	[X5_LSIO_I2C6_RESET]	= { BIT(7), X5_LSIO1_RST },
	[X5_LSIO_PWM0_RESET]	= { BIT(27), X5_LSIO0_RST },
	[X5_LSIO_PWM1_RESET]	= { BIT(28), X5_LSIO0_RST },
	[X5_LSIO_PWM2_RESET]	= { BIT(29), X5_LSIO0_RST },
	[X5_LSIO_PWM3_RESET]	= { BIT(30), X5_LSIO0_RST },
	[X5_LSIO_ADC_RESET]	= { BIT(0) | BIT(1), X5_LSIO1_RST },
};

static const struct x5_reset_data x5_aon_reset_data = {
	.resets = x5_aon_resets,
	.num_resets = ARRAY_SIZE(x5_aon_resets),
};

static const struct x5_reset_data x5_dsp_reset_data = {
	.resets = x5_dsp_resets,
	.num_resets = ARRAY_SIZE(x5_dsp_resets),
};

static const struct x5_reset_data x5_hps_reset_data = {
	.resets = x5_hps_resets,
	.num_resets = ARRAY_SIZE(x5_hps_resets),
};

static inline struct x5_reset *to_x5_reset(struct reset_controller_dev *rcdev)
{
	return container_of(rcdev, struct x5_reset, rcdev);
}

static void x5_reset_update(struct x5_reset *rst, const struct x5_reset_map *map,
			    bool assert)
{
	u32 val;

	guard(spinlock_irqsave)(&rst->lock);

	val = readl(rst->base + map->offset);
	if (assert)
		val |= map->mask;
	else
		val &= ~map->mask;
	writel(val, rst->base + map->offset);
}

static int x5_reset_assert(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct x5_reset *rst = to_x5_reset(rcdev);
	const struct x5_reset_map *map = &rst->resets[id];
	int ret;

	/* A master must not be reset with transactions in flight */
	if (map->noc_port) {
		ret = x5_noc_set_idle(rst->noc, map->noc_port, true);
		if (ret) {
			x5_noc_request(rst->noc, map->noc_port, false);
			return ret;
		}
	}

	x5_reset_update(rst, map, true);

	return 0;
}

static int x5_reset_deassert(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct x5_reset *rst = to_x5_reset(rcdev);
	const struct x5_reset_map *map = &rst->resets[id];

	x5_reset_update(rst, map, false);

	if (map->noc_port)
		return x5_noc_set_idle(rst->noc, map->noc_port, false);

	return 0;
}

static int x5_reset_status(struct reset_controller_dev *rcdev, unsigned long id)
{
	struct x5_reset *rst = to_x5_reset(rcdev);
	const struct x5_reset_map *map = &rst->resets[id];

	return !!(readl(rst->base + map->offset) & map->mask);
}

static const struct reset_control_ops x5_reset_ops = {
	.assert = x5_reset_assert,
	.deassert = x5_reset_deassert,
	.status = x5_reset_status,
};

static int x5_reset_probe(struct auxiliary_device *adev,
			  const struct auxiliary_device_id *id)
{
	const struct x5_reset_data *data = (const void *)id->driver_data;
	struct device *dev = &adev->dev;
	struct device_node *np = dev->parent->of_node;
	struct x5_reset *rst;

	rst = devm_kzalloc_obj(dev, *rst);
	if (!rst)
		return -ENOMEM;

	rst->noc = syscon_regmap_lookup_by_phandle(np, "d-robotics,noc");
	if (IS_ERR(rst->noc))
		return dev_err_probe(dev, PTR_ERR(rst->noc),
				     "failed to get the NoC syscon\n");

	spin_lock_init(&rst->lock);

	rst->base = (void __iomem *)dev_get_platdata(dev);
	rst->resets = data->resets;
	rst->rcdev.dev = dev;
	rst->rcdev.of_node = np;
	rst->rcdev.owner = THIS_MODULE;
	rst->rcdev.ops = &x5_reset_ops;
	rst->rcdev.nr_resets = data->num_resets;

	return devm_reset_controller_register(dev, &rst->rcdev);
}

static const struct auxiliary_device_id x5_reset_ids[] = {
	{ .name = "clk_x5.aon-reset", .driver_data = (kernel_ulong_t)&x5_aon_reset_data },
	{ .name = "clk_x5.dsp-reset", .driver_data = (kernel_ulong_t)&x5_dsp_reset_data },
	{ .name = "clk_x5.hps-reset", .driver_data = (kernel_ulong_t)&x5_hps_reset_data },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(auxiliary, x5_reset_ids);

static struct auxiliary_driver x5_reset_driver = {
	.probe = x5_reset_probe,
	.id_table = x5_reset_ids,
};
module_auxiliary_driver(x5_reset_driver);

MODULE_DESCRIPTION("D-Robotics X5 reset controller driver");
MODULE_LICENSE("GPL");
