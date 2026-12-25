// SPDX-License-Identifier: GPL-2.0
/*
 * Bouffalo Lab BL808 MCU domain interrupt controller
 *
 * It gathers the interrupts of the peripherals in the MCU domain and forwards
 * them to the PLIC of the D0 core through a single line.
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 */

#include <linux/bitops.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqchip/chained_irq.h>
#include <linux/irqdomain.h>
#include <linux/mod_devicetable.h>
#include <linux/platform_device.h>

#define BL808_MCU_INTC_STATUS(n)	(0x00 + (n) * 4)
#define BL808_MCU_INTC_MASK(n)		(0x08 + (n) * 4)
#define BL808_MCU_INTC_CLEAR(n)		(0x10 + (n) * 4)

#define BL808_MCU_INTC_NR_BANKS		2
#define BL808_MCU_INTC_NR_IRQS		(BL808_MCU_INTC_NR_BANKS * 32)

static void bl808_mcu_intc_handler(struct irq_desc *desc)
{
	struct irq_domain *d = irq_desc_get_handler_data(desc);
	struct irq_chip *chip = irq_desc_get_chip(desc);
	unsigned int i, bit;

	chained_irq_enter(chip, desc);

	for (i = 0; i < BL808_MCU_INTC_NR_BANKS; i++) {
		struct irq_chip_generic *gc = irq_get_domain_generic_chip(d, i * 32);
		unsigned long pending;

		/* An interrupt that gets masked may still be pending */
		pending = irq_reg_readl(gc, BL808_MCU_INTC_STATUS(i)) &
			  ~irq_reg_readl(gc, BL808_MCU_INTC_MASK(i));

		for_each_set_bit(bit, &pending, 32)
			generic_handle_domain_irq(d, i * 32 + bit);
	}

	chained_irq_exit(chip, desc);
}

static int bl808_mcu_intc_init_gc(struct irq_chip_generic *gc)
{
	struct irq_domain *d = gc->domain;
	unsigned int bank = gc->irq_base / 32;
	struct irq_chip_type *ct = gc->chip_types;

	/* For linear domains irq_base is the first hwirq of the chip */
	gc->reg_base = d->host_data;
	ct->regs.mask = BL808_MCU_INTC_MASK(bank);
	ct->regs.ack = BL808_MCU_INTC_CLEAR(bank);
	ct->chip.irq_mask = irq_gc_mask_set_bit;
	ct->chip.irq_unmask = irq_gc_mask_clr_bit;
	ct->chip.irq_ack = irq_gc_ack_set_bit;

	irq_reg_writel(gc, ~0, BL808_MCU_INTC_MASK(bank));
	irq_reg_writel(gc, ~0, BL808_MCU_INTC_CLEAR(bank));

	return 0;
}

static int bl808_mcu_intc_probe(struct platform_device *pdev)
{
	/*
	 * The status is latched as long as the interrupt is not masked, so it
	 * must be cleared while masked: that's what handle_level_irq() does.
	 */
	struct irq_domain_chip_generic_info dgc_info = {
		.name		= "bl808-mcu-intc",
		.handler	= handle_level_irq,
		.irqs_per_chip	= 32,
		.num_ct		= 1,
		.irq_flags_to_set = IRQ_LEVEL,
		.gc_flags	= IRQ_GC_INIT_MASK_CACHE,
		.init		= bl808_mcu_intc_init_gc,
	};
	struct irq_domain_info info = {
		.fwnode		= dev_fwnode(&pdev->dev),
		.size		= BL808_MCU_INTC_NR_IRQS,
		.hwirq_max	= BL808_MCU_INTC_NR_IRQS,
		.ops		= &irq_generic_chip_ops,
		.dgc_info	= &dgc_info,
	};
	struct irq_domain *d;
	void __iomem *base;
	int irq;

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	info.host_data = (__force void *)base;
	d = devm_irq_domain_instantiate(&pdev->dev, &info);
	if (IS_ERR(d))
		return PTR_ERR(d);

	irq_set_chained_handler_and_data(irq, bl808_mcu_intc_handler, d);

	return 0;
}

static const struct of_device_id bl808_mcu_intc_of_match[] = {
	{ .compatible = "bflb,bl808-mcu-intc" },
	{ }
};

static struct platform_driver bl808_mcu_intc_driver = {
	.probe = bl808_mcu_intc_probe,
	.driver = {
		.name = "bl808-mcu-intc",
		.of_match_table = bl808_mcu_intc_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(bl808_mcu_intc_driver);
