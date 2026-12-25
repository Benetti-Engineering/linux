// SPDX-License-Identifier: GPL-2.0
/*
 * Bouffalo Lab BL808 serial flash controller driver
 *
 * The clock, the delays and the pins are left as set by the boot ROM, that
 * takes them from the boot header.
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/spi/spi.h>
#include <linux/spi/spi-mem.h>
#include <linux/unaligned.h>

#define SF_CTRL_0			0x00
#define  SF_CTRL_0_CLK_SAHB_SEL		BIT(5)
#define SF_CTRL_1			0x04
#define  SF_CTRL_1_XIP_EN		BIT(30)
#define  SF_CTRL_1_XIP_SEL		BIT(28)
#define SF_CTRL_CMD			0x08
#define  SF_CTRL_CMD_QPI		BIT(31)
#define  SF_CTRL_CMD_IO_MODE		GENMASK(30, 28)
#define   SF_CTRL_IO_MODE_SINGLE	0
#define   SF_CTRL_IO_MODE_DUAL_OUT	1
#define   SF_CTRL_IO_MODE_QUAD_OUT	2
#define  SF_CTRL_CMD_CMD_EN		BIT(27)
#define  SF_CTRL_CMD_ADDR_EN		BIT(26)
#define  SF_CTRL_CMD_DUMMY_EN		BIT(25)
#define  SF_CTRL_CMD_DATA_EN		BIT(24)
#define  SF_CTRL_CMD_DATA_WRITE		BIT(23)
#define  SF_CTRL_CMD_ADDR_LEN		GENMASK(19, 17)
#define  SF_CTRL_CMD_DUMMY_LEN		GENMASK(16, 12)
#define  SF_CTRL_CMD_DATA_LEN		GENMASK(11, 2)
#define  SF_CTRL_CMD_TRIGGER		BIT(1)
#define  SF_CTRL_CMD_BUSY		BIT(0)
#define SF_CTRL_CMD_BUF_0		0x0c
#define SF_CTRL_CMD_BUF_1		0x10
#define SF_CTRL_DATA_BUF		0x600

#define BL808_SFLASH_BUF_SIZE		256
#define BL808_SFLASH_MAX_ADDR		4
#define BL808_SFLASH_MAX_DUMMY		32
#define BL808_SFLASH_TIMEOUT_US		100000

struct bl808_sflash {
	void __iomem *base;
	u32 buf[BL808_SFLASH_BUF_SIZE / sizeof(u32)];
};

static bool bl808_sflash_supports_op(struct spi_mem *mem,
				     const struct spi_mem_op *op)
{
	if (!spi_mem_default_supports_op(mem, op))
		return false;

	if (op->cmd.nbytes != 1 || op->cmd.buswidth != 1)
		return false;

	if (op->addr.nbytes && (op->addr.buswidth != 1 ||
				op->addr.nbytes > BL808_SFLASH_MAX_ADDR))
		return false;

	if (op->dummy.nbytes && (op->dummy.buswidth != 1 ||
				 op->dummy.nbytes > BL808_SFLASH_MAX_DUMMY))
		return false;

	return op->data.buswidth <= 4;
}

static int bl808_sflash_adjust_op_size(struct spi_mem *mem,
				       struct spi_mem_op *op)
{
	op->data.nbytes = min(op->data.nbytes, BL808_SFLASH_BUF_SIZE);

	return 0;
}

static u32 bl808_sflash_io_mode(const struct spi_mem_op *op)
{
	switch (op->data.nbytes ? op->data.buswidth : 1) {
	case 4:
		return SF_CTRL_IO_MODE_QUAD_OUT;
	case 2:
		return SF_CTRL_IO_MODE_DUAL_OUT;
	default:
		return SF_CTRL_IO_MODE_SINGLE;
	}
}

static int bl808_sflash_exec_op(struct spi_mem *mem,
				const struct spi_mem_op *op)
{
	struct bl808_sflash *sf = spi_controller_get_devdata(mem->spi->controller);
	unsigned int len = op->data.nbytes;
	u8 cmd[8] = { op->cmd.opcode };
	u32 ctrl0, val;
	int ret;

	if (len > BL808_SFLASH_BUF_SIZE)
		return -EINVAL;

	ret = readl_poll_timeout(sf->base + SF_CTRL_CMD, val,
				 !(val & SF_CTRL_CMD_BUSY), 1,
				 BL808_SFLASH_TIMEOUT_US);
	if (ret)
		return ret;

	val = FIELD_PREP(SF_CTRL_CMD_IO_MODE, bl808_sflash_io_mode(op)) |
	      SF_CTRL_CMD_CMD_EN;

	if (op->addr.nbytes) {
		put_unaligned_be32(op->addr.val << (32 - 8 * op->addr.nbytes),
				   &cmd[1]);
		val |= SF_CTRL_CMD_ADDR_EN |
		       FIELD_PREP(SF_CTRL_CMD_ADDR_LEN, op->addr.nbytes - 1);
	}

	if (op->dummy.nbytes)
		val |= SF_CTRL_CMD_DUMMY_EN |
		       FIELD_PREP(SF_CTRL_CMD_DUMMY_LEN, op->dummy.nbytes - 1);

	if (len) {
		val |= SF_CTRL_CMD_DATA_EN |
		       FIELD_PREP(SF_CTRL_CMD_DATA_LEN, len - 1);
		if (op->data.dir == SPI_MEM_DATA_OUT) {
			val |= SF_CTRL_CMD_DATA_WRITE;
			memcpy(sf->buf, op->data.buf.out, len);
			__iowrite32_copy(sf->base + SF_CTRL_DATA_BUF, sf->buf,
					 DIV_ROUND_UP(len, sizeof(u32)));
		}
	}

	writel(get_unaligned_be32(&cmd[0]), sf->base + SF_CTRL_CMD_BUF_0);
	writel(get_unaligned_be32(&cmd[4]), sf->base + SF_CTRL_CMD_BUF_1);

	ctrl0 = readl(sf->base + SF_CTRL_0);
	writel(ctrl0 | SF_CTRL_0_CLK_SAHB_SEL, sf->base + SF_CTRL_0);

	/* It's started by the rising edge of the trigger bit */
	writel(val, sf->base + SF_CTRL_CMD);
	writel(val | SF_CTRL_CMD_TRIGGER, sf->base + SF_CTRL_CMD);

	ret = readl_poll_timeout(sf->base + SF_CTRL_CMD, val,
				 !(val & SF_CTRL_CMD_BUSY), 1,
				 BL808_SFLASH_TIMEOUT_US);

	writel(ctrl0 & ~SF_CTRL_0_CLK_SAHB_SEL, sf->base + SF_CTRL_0);

	if (!ret && len && op->data.dir == SPI_MEM_DATA_IN) {
		__ioread32_copy(sf->buf, sf->base + SF_CTRL_DATA_BUF,
				DIV_ROUND_UP(len, sizeof(u32)));
		memcpy(op->data.buf.in, sf->buf, len);
	}

	return ret;
}

static const struct spi_controller_mem_ops bl808_sflash_mem_ops = {
	.adjust_op_size = bl808_sflash_adjust_op_size,
	.supports_op = bl808_sflash_supports_op,
	.exec_op = bl808_sflash_exec_op,
};

static int bl808_sflash_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct spi_controller *ctlr;
	struct bl808_sflash *sf;
	struct clk *clk;
	u32 val;

	ctlr = devm_spi_alloc_host(dev, sizeof(*sf));
	if (!ctlr)
		return -ENOMEM;

	sf = spi_controller_get_devdata(ctlr);

	sf->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(sf->base))
		return PTR_ERR(sf->base);

	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk), "failed to get clock\n");

	/* Take the flash from the memory mapped interface */
	val = readl(sf->base + SF_CTRL_1);
	val &= ~(SF_CTRL_1_XIP_EN | SF_CTRL_1_XIP_SEL);
	writel(val, sf->base + SF_CTRL_1);

	ctlr->num_chipselect = 1;
	ctlr->mode_bits = SPI_RX_DUAL | SPI_RX_QUAD | SPI_TX_DUAL | SPI_TX_QUAD;
	ctlr->mem_ops = &bl808_sflash_mem_ops;

	return devm_spi_register_controller(dev, ctlr);
}

static const struct of_device_id bl808_sflash_of_match[] = {
	{ .compatible = "bflb,bl808-sflash" },
	{ }
};
MODULE_DEVICE_TABLE(of, bl808_sflash_of_match);

static struct platform_driver bl808_sflash_driver = {
	.probe = bl808_sflash_probe,
	.driver = {
		.name = "bl808-sflash",
		.of_match_table = bl808_sflash_of_match,
	},
};
module_platform_driver(bl808_sflash_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Bouffalo Lab BL808 serial flash controller driver");
MODULE_LICENSE("GPL");
