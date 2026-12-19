// SPDX-License-Identifier: GPL-2.0
/*
 * RISC-V Core-Local Interrupt Controller (CLIC) with memory mapped registers
 *
 * Copyright (C) 2026 Benetti Engineering sas
 */

#define pr_fmt(fmt) "riscv-clic: " fmt

#include <linux/bits.h>
#include <linux/cpumask.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqchip.h>
#include <linux/irqdomain.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/processor.h>
#include <linux/slab.h>
#include <linux/smp.h>

#include <asm/csr.h>
#include <asm/irq.h>

/*
 * A hart's register bank has four byte wide registers per interrupt. The
 * configuration register in front of them belongs to the firmware.
 */
#define CLIC_INT_BASE		0x1000
#define CLIC_INT_STRIDE		4
#define CLIC_INT_IP		0
#define CLIC_INT_IE		1
#define CLIC_INT_ATTR		2
#define CLIC_INT_CTL		3

#define CLIC_INT_ATTR_TRIG_EDGE	BIT(1)
#define CLIC_INT_ATTR_TRIG_NEG	BIT(2)
#define CLIC_INT_ATTR_TRIG	(CLIC_INT_ATTR_TRIG_EDGE | CLIC_INT_ATTR_TRIG_NEG)

/* The interrupts below this number are the hart-local ones of CLINT mode */
#define CLIC_NUM_LOCAL_IRQS	16
#define CLIC_MAX_IRQS		BIT(CAUSE_CLIC_EXCCODE_BITS)

/**
 * struct clic_priv - CLIC state
 * @domain:	the interrupt domain, one interrupt per cause number
 * @nr_irqs:	number of interrupts of each hart
 * @self_peer:	the banks are not indexed by CPU: every hart sees its own
 *		bank first and the bank of the other hart second
 * @nr_banks:	number of register banks
 * @bank:	the register banks
 */
struct clic_priv {
	struct irq_domain	*domain;
	unsigned int		nr_irqs;
	bool			self_peer;
	unsigned int		nr_banks;
	void __iomem		*bank[] __counted_by(nr_banks);
};

/* Must be called with preemption disabled */
static void __iomem *clic_reg(struct clic_priv *priv, unsigned int cpu,
			      irq_hw_number_t hwirq, unsigned int reg)
{
	void __iomem *base;

	if (priv->self_peer)
		base = priv->bank[cpu == smp_processor_id() ? 0 : 1];
	else
		base = priv->bank[cpu];

	return base + CLIC_INT_BASE + hwirq * CLIC_INT_STRIDE + reg;
}

/*
 * The hart-local interrupts are per-CPU interrupts which every CPU handles
 * in its own register bank. The other interrupts are enabled on a single
 * CPU at a time, the one the interrupt is routed to.
 */
static unsigned int clic_irq_cpu(struct irq_data *d)
{
	if (d->hwirq < CLIC_NUM_LOCAL_IRQS || !IS_ENABLED(CONFIG_SMP))
		return smp_processor_id();

	return cpumask_first(irq_data_get_effective_affinity_mask(d));
}

static void clic_irq_mask(struct irq_data *d)
{
	struct clic_priv *priv = irq_data_get_irq_chip_data(d);

	writeb(0, clic_reg(priv, clic_irq_cpu(d), d->hwirq, CLIC_INT_IE));
}

static void clic_irq_unmask(struct irq_data *d)
{
	struct clic_priv *priv = irq_data_get_irq_chip_data(d);

	writeb(1, clic_reg(priv, clic_irq_cpu(d), d->hwirq, CLIC_INT_IE));
}

/*
 * The pending bit of an edge-triggered interrupt is under software control
 * as long as the interrupt is not hardware vectored, and the write is
 * ignored for a level-triggered interrupt. The supervisor software and timer
 * interrupts are of the first kind, the firmware sets their pending bit.
 */
static void clic_irq_ack(struct irq_data *d)
{
	struct clic_priv *priv = irq_data_get_irq_chip_data(d);

	writeb(0, clic_reg(priv, clic_irq_cpu(d), d->hwirq, CLIC_INT_IP));
}

static int clic_irq_set_trigger(struct clic_priv *priv, unsigned int cpu,
				irq_hw_number_t hwirq, unsigned int type)
{
	void __iomem *reg = clic_reg(priv, cpu, hwirq, CLIC_INT_ATTR);
	u8 attr, trig;

	switch (type) {
	case IRQ_TYPE_LEVEL_HIGH:
		trig = 0;
		break;
	case IRQ_TYPE_LEVEL_LOW:
		trig = CLIC_INT_ATTR_TRIG_NEG;
		break;
	case IRQ_TYPE_EDGE_RISING:
		trig = CLIC_INT_ATTR_TRIG_EDGE;
		break;
	case IRQ_TYPE_EDGE_FALLING:
		trig = CLIC_INT_ATTR_TRIG_EDGE | CLIC_INT_ATTR_TRIG_NEG;
		break;
	default:
		return -EINVAL;
	}

	/* The privilege mode in the other bits is the firmware's business */
	attr = readb(reg) & ~CLIC_INT_ATTR_TRIG;
	writeb(attr | trig, reg);

	/* Not all the trigger types have to be implemented */
	if ((readb(reg) & CLIC_INT_ATTR_TRIG) != trig)
		return -EINVAL;

	return 0;
}

static int clic_irq_set_type(struct irq_data *d, unsigned int type)
{
	struct clic_priv *priv = irq_data_get_irq_chip_data(d);
	int ret;

	type &= IRQ_TYPE_SENSE_MASK;

	/* The firmware sets up the interrupts it injects or forwards */
	if (d->hwirq < CLIC_NUM_LOCAL_IRQS)
		return type == IRQ_TYPE_NONE ? 0 : -EINVAL;

	ret = clic_irq_set_trigger(priv, clic_irq_cpu(d), d->hwirq, type);
	if (ret)
		return ret;

	if (type & IRQ_TYPE_EDGE_BOTH)
		irq_set_handler_locked(d, handle_edge_irq);
	else
		irq_set_handler_locked(d, handle_level_irq);

	return 0;
}

#ifdef CONFIG_SMP
static int clic_irq_set_affinity(struct irq_data *d,
				 const struct cpumask *mask_val, bool force)
{
	struct clic_priv *priv = irq_data_get_irq_chip_data(d);
	unsigned int type = irqd_get_trigger_type(d);
	unsigned int cpu, old_cpu = clic_irq_cpu(d);
	int ret;

	if (d->hwirq < CLIC_NUM_LOCAL_IRQS)
		return -EINVAL;

	if (force)
		cpu = cpumask_first(mask_val);
	else
		cpu = cpumask_first_and(mask_val, cpu_online_mask);
	if (cpu >= nr_cpu_ids)
		return -EINVAL;

	if (cpu == old_cpu)
		return IRQ_SET_MASK_OK;

	/* Bring the other bank in line before the interrupt goes live there */
	writeb(0, clic_reg(priv, old_cpu, d->hwirq, CLIC_INT_IE));
	if (type != IRQ_TYPE_NONE) {
		ret = clic_irq_set_trigger(priv, cpu, d->hwirq, type);
		if (ret)
			goto err_unmask;
	}
	writeb(0, clic_reg(priv, cpu, d->hwirq, CLIC_INT_IP));

	irq_data_update_effective_affinity(d, cpumask_of(cpu));
	if (!irqd_irq_masked(d))
		writeb(1, clic_reg(priv, cpu, d->hwirq, CLIC_INT_IE));

	return IRQ_SET_MASK_OK;

err_unmask:
	if (!irqd_irq_masked(d))
		writeb(1, clic_reg(priv, old_cpu, d->hwirq, CLIC_INT_IE));

	return ret;
}
#endif

/*
 * No irq_eoi() on purpose: the chained handlers of the hart-local interrupts
 * then get their interrupt masked and acked by chained_irq_enter().
 */
static struct irq_chip clic_chip = {
	.name			= "RISC-V CLIC",
	.irq_mask		= clic_irq_mask,
	.irq_unmask		= clic_irq_unmask,
	.irq_ack		= clic_irq_ack,
	.irq_set_type		= clic_irq_set_type,
#ifdef CONFIG_SMP
	.irq_set_affinity	= clic_irq_set_affinity,
#endif
	.flags			= IRQCHIP_SKIP_SET_WAKE,
};

static int clic_domain_map(struct irq_domain *d, unsigned int irq,
			   irq_hw_number_t hwirq)
{
	struct clic_priv *priv = d->host_data;

	if (hwirq >= priv->nr_irqs)
		return -EINVAL;

	if (hwirq < CLIC_NUM_LOCAL_IRQS) {
		irq_set_percpu_devid(irq);
		irq_domain_set_info(d, irq, hwirq, &clic_chip, priv,
				    handle_percpu_devid_irq, NULL, NULL);
		return 0;
	}

	irq_domain_set_info(d, irq, hwirq, &clic_chip, priv, handle_level_irq,
			    NULL, NULL);
	irq_set_noprobe(irq);
	irqd_set_single_target(irq_get_irq_data(irq));
	irq_data_update_effective_affinity(irq_get_irq_data(irq),
					   cpumask_of(cpumask_first(cpu_online_mask)));

	return 0;
}

static int clic_domain_alloc(struct irq_domain *domain, unsigned int virq,
			     unsigned int nr_irqs, void *arg)
{
	struct irq_fwspec *fwspec = arg;
	irq_hw_number_t hwirq;
	unsigned int type;
	int i, ret;

	ret = irq_domain_translate_twocell(domain, fwspec, &hwirq, &type);
	if (ret)
		return ret;

	for (i = 0; i < nr_irqs; i++) {
		ret = clic_domain_map(domain, virq + i, hwirq + i);
		if (ret)
			return ret;
	}

	return 0;
}

static const struct irq_domain_ops clic_domain_ops = {
	.map		= clic_domain_map,
	.xlate		= irq_domain_xlate_twocell,
	.translate	= irq_domain_translate_twocell,
	.alloc		= clic_domain_alloc,
	.free		= irq_domain_free_irqs_top,
};

/*
 * Tell which CPU each register bank belongs to. Returns the number of banks
 * found, which is zero if the node describes the banks of another privilege
 * level.
 */
static int __init clic_map_banks(struct device_node *node,
				 struct clic_priv *priv)
{
	unsigned int i, bank, nr_banks = 0;
	struct of_phandle_args parent;
	unsigned long hartid;
	int cpu, ret;

	for (i = 0; !of_irq_parse_one(node, i, &parent); i++) {
		ret = riscv_of_parent_hartid(parent.np, &hartid);
		of_node_put(parent.np);
		if (parent.args_count != 1 || parent.args[0] != RV_IRQ_EXT)
			continue;
		if (ret < 0)
			continue;
		cpu = riscv_hartid_to_cpuid(hartid);
		if (cpu < 0)
			continue;

		if (priv->self_peer)
			bank = cpu == smp_processor_id() ? 0 : 1;
		else
			bank = cpu;
		if (bank >= priv->nr_banks || priv->bank[bank])
			continue;

		priv->bank[bank] = of_iomap(node, priv->self_peer ? bank : i);
		if (!priv->bank[bank])
			return -ENOMEM;
		nr_banks++;
	}

	return nr_banks;
}

static int __init clic_init(struct device_node *node,
			    struct device_node *parent)
{
	unsigned int i, nr_banks = nr_cpu_ids;
	struct clic_priv *priv;
	bool self_peer;
	u32 nr_irqs;
	int ret;

	self_peer = of_device_is_compatible(node, "esp,esp32s31-clic");
	if (self_peer) {
		if (nr_cpu_ids > 2)
			return -EINVAL;
		nr_banks = 2;
	}

	ret = of_property_read_u32(node, "riscv,num-sources", &nr_irqs);
	if (ret)
		return ret;
	if (nr_irqs < CLIC_NUM_LOCAL_IRQS || nr_irqs > CLIC_MAX_IRQS)
		return -EINVAL;

	priv = kzalloc_flex(*priv, bank, nr_banks);
	if (!priv)
		return -ENOMEM;
	priv->nr_banks = nr_banks;
	priv->nr_irqs = nr_irqs;
	priv->self_peer = self_peer;

	ret = clic_map_banks(node, priv);
	if (ret <= 0)
		goto err_unmap;

	priv->domain = irq_domain_create_linear(of_fwnode_handle(node), nr_irqs,
						&clic_domain_ops, priv);
	if (!priv->domain) {
		ret = -ENOMEM;
		goto err_unmap;
	}

	ret = riscv_intc_set_cascade_domain(priv->domain);
	if (ret)
		goto err_remove_domain;

	pr_info("%pOF: %u interrupts per hart\n", node, nr_irqs);

	return 0;

err_remove_domain:
	irq_domain_remove(priv->domain);
err_unmap:
	for (i = 0; i < nr_banks; i++) {
		if (priv->bank[i])
			iounmap(priv->bank[i]);
	}
	kfree(priv);

	return ret;
}

IRQCHIP_DECLARE(riscv_clic, "riscv,clic", clic_init);
