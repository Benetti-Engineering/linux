// SPDX-License-Identifier: GPL-2.0
/*
 * Bouffalo Lab BL808 pin and GPIO controller
 *
 * Every pin has its own register, that holds all of its settings.
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/gpio/driver.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irqchip/chained_irq.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pinctrl/pinconf-generic.h>
#include <linux/pinctrl/pinconf.h>
#include <linux/pinctrl/pinctrl.h>
#include <linux/pinctrl/pinmux.h>
#include <linux/platform_device.h>
#include <linux/seq_file.h>
#include <linux/spinlock.h>

#include "core.h"
#include "pinctrl-utils.h"

#define BL808_GPIO_CFG(n)		((n) * 4)
#define  GPIO_CFG_OUT_MODE		GENMASK(31, 30)
#define   GPIO_CFG_OUT_MODE_SET_CLR	1
#define  GPIO_CFG_IN			BIT(28)
#define  GPIO_CFG_CLR			BIT(26)
#define  GPIO_CFG_SET			BIT(25)
#define  GPIO_CFG_OUT			BIT(24)
#define  GPIO_CFG_INT_MASK		BIT(22)
#define  GPIO_CFG_INT_STAT		BIT(21)
#define  GPIO_CFG_INT_CLR		BIT(20)
#define  GPIO_CFG_INT_MODE		GENMASK(19, 16)
#define   GPIO_INT_MODE_FALLING		0
#define   GPIO_INT_MODE_RISING		1
#define   GPIO_INT_MODE_LOW		2
#define   GPIO_INT_MODE_HIGH		3
#define   GPIO_INT_MODE_BOTH		4
#define  GPIO_CFG_FUNC			GENMASK(12, 8)
#define   GPIO_FUNC_UART		7
#define   GPIO_FUNC_ANALOG		10
#define   GPIO_FUNC_GPIO		11
#define  GPIO_CFG_OE			BIT(6)
#define  GPIO_CFG_PD			BIT(5)
#define  GPIO_CFG_PU			BIT(4)
#define  GPIO_CFG_DRV			GENMASK(3, 2)
#define  GPIO_CFG_SMT			BIT(1)
#define  GPIO_CFG_IE			BIT(0)

/* Second region: what each UART signal is, there are 12 for all the pins */
#define BL808_UART_SIG(n)		((n) / 8 * 4)
#define BL808_UART_SIG_SHIFT(n)		((n) % 8 * 4)
#define BL808_UART_SIG_MASK		0xf
#define BL808_UART_SIG_NONE		0xf
#define BL808_NR_UART_SIGS		12

/* Third region: which pin the IR receiver listens to, it must be a GPIO */
#define BL808_IR_RX_SEL			GENMASK(11, 8)
#define BL808_IR_RX_PIN_OFFSET		8
#define BL808_IR_RX_PIN_MIN		9
#define BL808_IR_RX_NR_PINS		15

#define BL808_NR_PINS			46

struct bl808_pinctrl {
	void __iomem *base;
	void __iomem *uart_sig;
	void __iomem *ir_cfg;
	/* Protects read-modify-write of the registers */
	raw_spinlock_t lock;
	struct gpio_chip gc;
};

#define BL808_PIN(n)	PINCTRL_PIN(n, "gpio" #n)

static const struct pinctrl_pin_desc bl808_pins[] = {
	BL808_PIN(0),  BL808_PIN(1),  BL808_PIN(2),  BL808_PIN(3),
	BL808_PIN(4),  BL808_PIN(5),  BL808_PIN(6),  BL808_PIN(7),
	BL808_PIN(8),  BL808_PIN(9),  BL808_PIN(10), BL808_PIN(11),
	BL808_PIN(12), BL808_PIN(13), BL808_PIN(14), BL808_PIN(15),
	BL808_PIN(16), BL808_PIN(17), BL808_PIN(18), BL808_PIN(19),
	BL808_PIN(20), BL808_PIN(21), BL808_PIN(22), BL808_PIN(23),
	BL808_PIN(24), BL808_PIN(25), BL808_PIN(26), BL808_PIN(27),
	BL808_PIN(28), BL808_PIN(29), BL808_PIN(30), BL808_PIN(31),
	BL808_PIN(32), BL808_PIN(33), BL808_PIN(34), BL808_PIN(35),
	BL808_PIN(36), BL808_PIN(37), BL808_PIN(38), BL808_PIN(39),
	BL808_PIN(40), BL808_PIN(41), BL808_PIN(42), BL808_PIN(43),
	BL808_PIN(44), BL808_PIN(45),
};

static_assert(ARRAY_SIZE(bl808_pins) == BL808_NR_PINS);

/* There is a group for each pin */
#define BL808_GROUP(n)	"gpio" #n

static const char * const bl808_groups[] = {
	BL808_GROUP(0),  BL808_GROUP(1),  BL808_GROUP(2),  BL808_GROUP(3),
	BL808_GROUP(4),  BL808_GROUP(5),  BL808_GROUP(6),  BL808_GROUP(7),
	BL808_GROUP(8),  BL808_GROUP(9),  BL808_GROUP(10), BL808_GROUP(11),
	BL808_GROUP(12), BL808_GROUP(13), BL808_GROUP(14), BL808_GROUP(15),
	BL808_GROUP(16), BL808_GROUP(17), BL808_GROUP(18), BL808_GROUP(19),
	BL808_GROUP(20), BL808_GROUP(21), BL808_GROUP(22), BL808_GROUP(23),
	BL808_GROUP(24), BL808_GROUP(25), BL808_GROUP(26), BL808_GROUP(27),
	BL808_GROUP(28), BL808_GROUP(29), BL808_GROUP(30), BL808_GROUP(31),
	BL808_GROUP(32), BL808_GROUP(33), BL808_GROUP(34), BL808_GROUP(35),
	BL808_GROUP(36), BL808_GROUP(37), BL808_GROUP(38), BL808_GROUP(39),
	BL808_GROUP(40), BL808_GROUP(41), BL808_GROUP(42), BL808_GROUP(43),
	BL808_GROUP(44), BL808_GROUP(45),
};

static_assert(ARRAY_SIZE(bl808_groups) == BL808_NR_PINS);

struct bl808_function {
	const char *name;
	unsigned int val;
	/* Only for GPIO_FUNC_UART */
	unsigned int uart_sig;
	bool ir_rx;
};

static const struct bl808_function bl808_functions[] = {
	{ "sdh",	0 },
	{ "spi0",	1 },
	{ "flash",	2 },
	{ "i2s",	3 },
	{ "pdm",	4 },
	{ "i2c0",	5 },
	{ "i2c1",	6 },
	{ "uart0-rts",	GPIO_FUNC_UART, 0 },
	{ "uart0-cts",	GPIO_FUNC_UART, 1 },
	{ "uart0-tx",	GPIO_FUNC_UART, 2 },
	{ "uart0-rx",	GPIO_FUNC_UART, 3 },
	{ "uart1-rts",	GPIO_FUNC_UART, 4 },
	{ "uart1-cts",	GPIO_FUNC_UART, 5 },
	{ "uart1-tx",	GPIO_FUNC_UART, 6 },
	{ "uart1-rx",	GPIO_FUNC_UART, 7 },
	{ "uart2-rts",	GPIO_FUNC_UART, 8 },
	{ "uart2-cts",	GPIO_FUNC_UART, 9 },
	{ "uart2-tx",	GPIO_FUNC_UART, 10 },
	{ "uart2-rx",	GPIO_FUNC_UART, 11 },
	{ "emac",	8 },
	{ "analog",	GPIO_FUNC_ANALOG },
	{ "gpio",	GPIO_FUNC_GPIO },
	{ "ir-rx",	GPIO_FUNC_GPIO, .ir_rx = true },
	{ "pwm0",	16 },
	{ "pwm1",	17 },
	{ "spi1",	18 },
	{ "i2c2",	19 },
	{ "i2c3",	20 },
	{ "uart3",	21 },
};

static void bl808_pin_update(struct bl808_pinctrl *priv, unsigned int pin,
			     u32 mask, u32 val)
{
	void __iomem *reg = priv->base + BL808_GPIO_CFG(pin);

	guard(raw_spinlock_irqsave)(&priv->lock);
	writel((readl(reg) & ~mask) | val, reg);
}

static int bl808_get_groups_count(struct pinctrl_dev *pctldev)
{
	return BL808_NR_PINS;
}

static const char *bl808_get_group_name(struct pinctrl_dev *pctldev,
					unsigned int group)
{
	return bl808_groups[group];
}

static int bl808_get_group_pins(struct pinctrl_dev *pctldev, unsigned int group,
				const unsigned int **pins, unsigned int *npins)
{
	*pins = &bl808_pins[group].number;
	*npins = 1;

	return 0;
}

static void bl808_pin_dbg_show(struct pinctrl_dev *pctldev, struct seq_file *s,
			       unsigned int pin)
{
	struct bl808_pinctrl *priv = pinctrl_dev_get_drvdata(pctldev);

	seq_printf(s, "0x%08x", readl(priv->base + BL808_GPIO_CFG(pin)));
}

static const struct pinctrl_ops bl808_pctlops = {
	.get_groups_count	= bl808_get_groups_count,
	.get_group_name		= bl808_get_group_name,
	.get_group_pins		= bl808_get_group_pins,
	.pin_dbg_show		= bl808_pin_dbg_show,
	.dt_node_to_map		= pinconf_generic_dt_node_to_map_pin,
	.dt_free_map		= pinctrl_utils_free_map,
};

static int bl808_get_functions_count(struct pinctrl_dev *pctldev)
{
	return ARRAY_SIZE(bl808_functions);
}

static const char *bl808_get_function_name(struct pinctrl_dev *pctldev,
					   unsigned int func)
{
	return bl808_functions[func].name;
}

static int bl808_get_function_groups(struct pinctrl_dev *pctldev,
				     unsigned int func,
				     const char * const **groups,
				     unsigned int *ngroups)
{
	if (bl808_functions[func].ir_rx) {
		*groups = &bl808_groups[BL808_IR_RX_PIN_MIN];
		*ngroups = BL808_IR_RX_NR_PINS;
	} else {
		*groups = bl808_groups;
		*ngroups = ARRAY_SIZE(bl808_groups);
	}

	return 0;
}

/*
 * UART0-2 have a single pin function: which signal a pin carries depends on the
 * pin number modulo 12. So two pins 12 apart can't have different signals.
 */
static void bl808_set_uart_sig(struct bl808_pinctrl *priv, unsigned int pin,
			       unsigned int sig)
{
	unsigned int i;

	guard(raw_spinlock_irqsave)(&priv->lock);

	for (i = 0; i < BL808_NR_UART_SIGS; i++) {
		void __iomem *reg = priv->uart_sig + BL808_UART_SIG(i);
		unsigned int shift = BL808_UART_SIG_SHIFT(i);
		u32 val = readl(reg);
		u32 new;

		if (i == pin % BL808_NR_UART_SIGS)
			new = sig;
		else if (((val >> shift) & BL808_UART_SIG_MASK) == sig)
			new = BL808_UART_SIG_NONE;
		else
			continue;

		val &= ~(BL808_UART_SIG_MASK << shift);
		writel(val | new << shift, reg);
	}
}

static void bl808_set_ir_rx_pin(struct bl808_pinctrl *priv, unsigned int pin)
{
	u32 val;

	guard(raw_spinlock_irqsave)(&priv->lock);

	val = readl(priv->ir_cfg) & ~BL808_IR_RX_SEL;
	val |= FIELD_PREP(BL808_IR_RX_SEL, pin - BL808_IR_RX_PIN_OFFSET);
	writel(val, priv->ir_cfg);
}

static int bl808_set_mux(struct pinctrl_dev *pctldev, unsigned int func,
			 unsigned int group)
{
	struct bl808_pinctrl *priv = pinctrl_dev_get_drvdata(pctldev);

	if (bl808_functions[func].val == GPIO_FUNC_UART)
		bl808_set_uart_sig(priv, group, bl808_functions[func].uart_sig);
	else if (bl808_functions[func].ir_rx)
		bl808_set_ir_rx_pin(priv, group);

	/* The input must always be enabled for the digital peripherals to work */
	bl808_pin_update(priv, group,
			 GPIO_CFG_FUNC | GPIO_CFG_OE | GPIO_CFG_IE,
			 FIELD_PREP(GPIO_CFG_FUNC, bl808_functions[func].val) |
			 (bl808_functions[func].val == GPIO_FUNC_ANALOG ?
			  0 : GPIO_CFG_IE));

	return 0;
}

static int bl808_gpio_request_enable(struct pinctrl_dev *pctldev,
				     struct pinctrl_gpio_range *range,
				     unsigned int pin)
{
	struct bl808_pinctrl *priv = pinctrl_dev_get_drvdata(pctldev);

	bl808_pin_update(priv, pin, GPIO_CFG_FUNC | GPIO_CFG_OUT_MODE,
			 FIELD_PREP(GPIO_CFG_FUNC, GPIO_FUNC_GPIO) |
			 FIELD_PREP(GPIO_CFG_OUT_MODE, GPIO_CFG_OUT_MODE_SET_CLR));

	return 0;
}

static const struct pinmux_ops bl808_pmxops = {
	.get_functions_count	= bl808_get_functions_count,
	.get_function_name	= bl808_get_function_name,
	.get_function_groups	= bl808_get_function_groups,
	.set_mux		= bl808_set_mux,
	.gpio_request_enable	= bl808_gpio_request_enable,
	.strict			= true,
};

static int bl808_pin_config_get(struct pinctrl_dev *pctldev, unsigned int pin,
				unsigned long *config)
{
	struct bl808_pinctrl *priv = pinctrl_dev_get_drvdata(pctldev);
	u32 val = readl(priv->base + BL808_GPIO_CFG(pin));
	enum pin_config_param param = pinconf_to_config_param(*config);
	u32 arg = 1;

	switch (param) {
	case PIN_CONFIG_BIAS_DISABLE:
		if (val & (GPIO_CFG_PU | GPIO_CFG_PD))
			return -EINVAL;
		break;
	case PIN_CONFIG_BIAS_PULL_UP:
		if (!(val & GPIO_CFG_PU))
			return -EINVAL;
		break;
	case PIN_CONFIG_BIAS_PULL_DOWN:
		if (!(val & GPIO_CFG_PD))
			return -EINVAL;
		break;
	case PIN_CONFIG_DRIVE_STRENGTH:
		arg = FIELD_GET(GPIO_CFG_DRV, val);
		break;
	case PIN_CONFIG_INPUT_SCHMITT_ENABLE:
		if (!(val & GPIO_CFG_SMT))
			return -EINVAL;
		break;
	default:
		return -ENOTSUPP;
	}

	*config = pinconf_to_config_packed(param, arg);

	return 0;
}

static int bl808_pin_config_set(struct pinctrl_dev *pctldev, unsigned int pin,
				unsigned long *configs, unsigned int num_configs)
{
	struct bl808_pinctrl *priv = pinctrl_dev_get_drvdata(pctldev);
	u32 mask = 0, val = 0;
	unsigned int i;

	for (i = 0; i < num_configs; i++) {
		u32 arg = pinconf_to_config_argument(configs[i]);

		switch (pinconf_to_config_param(configs[i])) {
		case PIN_CONFIG_BIAS_DISABLE:
			mask |= GPIO_CFG_PU | GPIO_CFG_PD;
			val &= ~(GPIO_CFG_PU | GPIO_CFG_PD);
			break;
		case PIN_CONFIG_BIAS_PULL_UP:
			mask |= GPIO_CFG_PU | GPIO_CFG_PD;
			val &= ~GPIO_CFG_PD;
			val |= GPIO_CFG_PU;
			break;
		case PIN_CONFIG_BIAS_PULL_DOWN:
			mask |= GPIO_CFG_PU | GPIO_CFG_PD;
			val &= ~GPIO_CFG_PU;
			val |= GPIO_CFG_PD;
			break;
		case PIN_CONFIG_DRIVE_STRENGTH:
			if (!FIELD_FIT(GPIO_CFG_DRV, arg))
				return -EINVAL;
			mask |= GPIO_CFG_DRV;
			val &= ~GPIO_CFG_DRV;
			val |= FIELD_PREP(GPIO_CFG_DRV, arg);
			break;
		case PIN_CONFIG_INPUT_SCHMITT_ENABLE:
			mask |= GPIO_CFG_SMT;
			val &= ~GPIO_CFG_SMT;
			if (arg)
				val |= GPIO_CFG_SMT;
			break;
		default:
			return -ENOTSUPP;
		}
	}

	bl808_pin_update(priv, pin, mask, val);

	return 0;
}

static const struct pinconf_ops bl808_confops = {
	.is_generic		= true,
	.pin_config_get		= bl808_pin_config_get,
	.pin_config_set		= bl808_pin_config_set,
	.pin_config_group_get	= bl808_pin_config_get,
	.pin_config_group_set	= bl808_pin_config_set,
};

static const struct pinctrl_desc bl808_pinctrl_desc = {
	.name		= "bl808-pinctrl",
	.pins		= bl808_pins,
	.npins		= ARRAY_SIZE(bl808_pins),
	.pctlops	= &bl808_pctlops,
	.pmxops		= &bl808_pmxops,
	.confops	= &bl808_confops,
	.owner		= THIS_MODULE,
};

static int bl808_gpio_get_direction(struct gpio_chip *gc, unsigned int offset)
{
	struct bl808_pinctrl *priv = gpiochip_get_data(gc);

	if (readl(priv->base + BL808_GPIO_CFG(offset)) & GPIO_CFG_OE)
		return GPIO_LINE_DIRECTION_OUT;

	return GPIO_LINE_DIRECTION_IN;
}

static int bl808_gpio_direction_input(struct gpio_chip *gc, unsigned int offset)
{
	struct bl808_pinctrl *priv = gpiochip_get_data(gc);

	bl808_pin_update(priv, offset, GPIO_CFG_OE, GPIO_CFG_IE);

	return 0;
}

static int bl808_gpio_get(struct gpio_chip *gc, unsigned int offset)
{
	struct bl808_pinctrl *priv = gpiochip_get_data(gc);

	return !!(readl(priv->base + BL808_GPIO_CFG(offset)) & GPIO_CFG_IN);
}

static int bl808_gpio_set(struct gpio_chip *gc, unsigned int offset, int value)
{
	struct bl808_pinctrl *priv = gpiochip_get_data(gc);

	bl808_pin_update(priv, offset, GPIO_CFG_SET | GPIO_CFG_CLR,
			 value ? GPIO_CFG_SET : GPIO_CFG_CLR);

	return 0;
}

static int bl808_gpio_direction_output(struct gpio_chip *gc,
				       unsigned int offset, int value)
{
	struct bl808_pinctrl *priv = gpiochip_get_data(gc);

	bl808_gpio_set(gc, offset, value);
	bl808_pin_update(priv, offset, GPIO_CFG_SET | GPIO_CFG_CLR,
			 GPIO_CFG_OE | GPIO_CFG_IE);

	return 0;
}

static void bl808_gpio_irq_ack(struct irq_data *d)
{
	struct bl808_pinctrl *priv = gpiochip_get_data(irq_data_get_irq_chip_data(d));
	irq_hw_number_t hwirq = irqd_to_hwirq(d);

	/* This bit is not self-clearing */
	bl808_pin_update(priv, hwirq, 0, GPIO_CFG_INT_CLR);
	bl808_pin_update(priv, hwirq, GPIO_CFG_INT_CLR, 0);
}

static void bl808_gpio_irq_mask(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct bl808_pinctrl *priv = gpiochip_get_data(gc);
	irq_hw_number_t hwirq = irqd_to_hwirq(d);

	bl808_pin_update(priv, hwirq, 0, GPIO_CFG_INT_MASK);
	gpiochip_disable_irq(gc, hwirq);
}

static void bl808_gpio_irq_unmask(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct bl808_pinctrl *priv = gpiochip_get_data(gc);
	irq_hw_number_t hwirq = irqd_to_hwirq(d);

	gpiochip_enable_irq(gc, hwirq);
	bl808_pin_update(priv, hwirq, GPIO_CFG_INT_MASK, 0);
}

static int bl808_gpio_irq_set_type(struct irq_data *d, unsigned int type)
{
	struct bl808_pinctrl *priv = gpiochip_get_data(irq_data_get_irq_chip_data(d));
	u32 mode;

	switch (type & IRQ_TYPE_SENSE_MASK) {
	case IRQ_TYPE_EDGE_FALLING:
		mode = GPIO_INT_MODE_FALLING;
		break;
	case IRQ_TYPE_EDGE_RISING:
		mode = GPIO_INT_MODE_RISING;
		break;
	case IRQ_TYPE_EDGE_BOTH:
		mode = GPIO_INT_MODE_BOTH;
		break;
	case IRQ_TYPE_LEVEL_LOW:
		mode = GPIO_INT_MODE_LOW;
		break;
	case IRQ_TYPE_LEVEL_HIGH:
		mode = GPIO_INT_MODE_HIGH;
		break;
	default:
		return -EINVAL;
	}

	bl808_pin_update(priv, irqd_to_hwirq(d), GPIO_CFG_INT_MODE,
			 FIELD_PREP(GPIO_CFG_INT_MODE, mode));

	if (type & IRQ_TYPE_LEVEL_MASK)
		irq_set_handler_locked(d, handle_level_irq);
	else
		irq_set_handler_locked(d, handle_edge_irq);

	return 0;
}

static const struct irq_chip bl808_gpio_irq_chip = {
	.name		= "bl808-gpio",
	.irq_ack	= bl808_gpio_irq_ack,
	.irq_mask	= bl808_gpio_irq_mask,
	.irq_unmask	= bl808_gpio_irq_unmask,
	.irq_set_type	= bl808_gpio_irq_set_type,
	.flags		= IRQCHIP_IMMUTABLE,
	GPIOCHIP_IRQ_RESOURCE_HELPERS,
};

static void bl808_gpio_irq_handler(struct irq_desc *desc)
{
	struct gpio_chip *gc = irq_desc_get_handler_data(desc);
	struct bl808_pinctrl *priv = gpiochip_get_data(gc);
	struct irq_chip *chip = irq_desc_get_chip(desc);
	unsigned int i;

	chained_irq_enter(chip, desc);

	/* There is no summary register */
	for (i = 0; i < BL808_NR_PINS; i++) {
		u32 val = readl(priv->base + BL808_GPIO_CFG(i));

		if ((val & GPIO_CFG_INT_STAT) && !(val & GPIO_CFG_INT_MASK))
			generic_handle_domain_irq(gc->irq.domain, i);
	}

	chained_irq_exit(chip, desc);
}

static int bl808_pinctrl_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pinctrl_dev *pctldev;
	struct bl808_pinctrl *priv;
	struct gpio_irq_chip *girq;
	unsigned int i;
	int irq, ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	priv->uart_sig = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(priv->uart_sig))
		return PTR_ERR(priv->uart_sig);

	priv->ir_cfg = devm_platform_ioremap_resource(pdev, 2);
	if (IS_ERR(priv->ir_cfg))
		return PTR_ERR(priv->ir_cfg);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	raw_spin_lock_init(&priv->lock);

	for (i = 0; i < BL808_NR_PINS; i++)
		bl808_pin_update(priv, i, 0, GPIO_CFG_INT_MASK);

	ret = devm_pinctrl_register_and_init(dev, &bl808_pinctrl_desc, priv,
					     &pctldev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register pinctrl\n");

	ret = pinctrl_enable(pctldev);
	if (ret)
		return ret;

	priv->gc.label = dev_name(dev);
	priv->gc.parent = dev;
	priv->gc.owner = THIS_MODULE;
	priv->gc.request = gpiochip_generic_request;
	priv->gc.free = gpiochip_generic_free;
	priv->gc.get_direction = bl808_gpio_get_direction;
	priv->gc.direction_input = bl808_gpio_direction_input;
	priv->gc.direction_output = bl808_gpio_direction_output;
	priv->gc.get = bl808_gpio_get;
	priv->gc.set = bl808_gpio_set;
	priv->gc.set_config = gpiochip_generic_config;
	priv->gc.base = -1;
	priv->gc.ngpio = BL808_NR_PINS;

	girq = &priv->gc.irq;
	gpio_irq_chip_set_chip(girq, &bl808_gpio_irq_chip);
	girq->parent_handler = bl808_gpio_irq_handler;
	girq->num_parents = 1;
	girq->parents = devm_kcalloc(dev, 1, sizeof(*girq->parents), GFP_KERNEL);
	if (!girq->parents)
		return -ENOMEM;
	girq->parents[0] = irq;
	girq->default_type = IRQ_TYPE_NONE;
	girq->handler = handle_bad_irq;

	return devm_gpiochip_add_data(dev, &priv->gc, priv);
}

static const struct of_device_id bl808_pinctrl_of_match[] = {
	{ .compatible = "bflb,bl808-pinctrl" },
	{ }
};
MODULE_DEVICE_TABLE(of, bl808_pinctrl_of_match);

static struct platform_driver bl808_pinctrl_driver = {
	.probe = bl808_pinctrl_probe,
	.driver = {
		.name = "bl808-pinctrl",
		.of_match_table = bl808_pinctrl_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(bl808_pinctrl_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Bouffalo Lab BL808 pin and GPIO controller driver");
MODULE_LICENSE("GPL");
