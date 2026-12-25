// SPDX-License-Identifier: GPL-2.0
/*
 * Bouffalo Lab BL808 UART driver
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/console.h>
#include <linux/err.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/math.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/serial_core.h>
#include <linux/tty_flip.h>

#define UART_TX_CONFIG			0x00
#define  UART_TX_CONFIG_STOP_BITS	GENMASK(12, 11)
#define   UART_STOP_BITS_1		1
#define   UART_STOP_BITS_2		3
#define  UART_CONFIG_DATA_BITS		GENMASK(10, 8)
#define  UART_CONFIG_PARITY_ODD		BIT(5)
#define  UART_CONFIG_PARITY_EN		BIT(4)
#define  UART_TX_CONFIG_FREE_RUN	BIT(2)
#define  UART_CONFIG_EN			BIT(0)
#define UART_RX_CONFIG			0x04
#define UART_BIT_PERIOD			0x08
#define  UART_BIT_PERIOD_RX		GENMASK(31, 16)
#define  UART_BIT_PERIOD_TX		GENMASK(15, 0)
#define UART_RX_TIMEOUT			0x18
#define UART_INT_STATUS			0x20
#define UART_INT_MASK			0x24
#define UART_INT_CLEAR			0x28
#define UART_INT_EN			0x2c
#define  UART_INT_RX_OVERFLOW		BIT(7)
#define  UART_INT_RX_PARITY		BIT(5)
#define  UART_INT_RX_TIMEOUT		BIT(4)
#define  UART_INT_RX_FIFO		BIT(3)
#define  UART_INT_TX_FIFO		BIT(2)
#define  UART_INT_ALL			GENMASK(11, 0)
#define UART_STATUS			0x30
#define  UART_STATUS_TX_BUSY		BIT(0)
#define UART_FIFO_CONFIG_0		0x80
#define  UART_FIFO_RX_CLR		BIT(3)
#define  UART_FIFO_TX_CLR		BIT(2)
#define UART_FIFO_CONFIG_1		0x84
#define  UART_FIFO_RX_THRESHOLD		GENMASK(28, 24)
#define  UART_FIFO_TX_THRESHOLD		GENMASK(20, 16)
#define  UART_FIFO_RX_CNT		GENMASK(13, 8)
#define  UART_FIFO_TX_FREE		GENMASK(5, 0)
#define UART_FIFO_WDATA			0x88
#define UART_FIFO_RDATA			0x8c

#define BL808_UART_FIFO_SIZE		32
#define BL808_UART_NR_PORTS		4
#define BL808_UART_MAX_DIV		65536
/* Idle time, in bits, after which data below the threshold is signalled */
#define BL808_UART_RX_TIMEOUT_BITS	80

/* Not a hardware flag, used to drop what is received when CREAD is not set */
#define BL808_UART_DUMMY_RX		BIT(31)

#define BL808_UART_RX_INTS		(UART_INT_RX_FIFO | \
					 UART_INT_RX_TIMEOUT | \
					 UART_INT_RX_PARITY | \
					 UART_INT_RX_OVERFLOW)

struct bl808_uart {
	struct uart_port port;
	struct clk *clk;
};

static struct bl808_uart *bl808_uarts[BL808_UART_NR_PORTS];

static u32 bl808_uart_readl(struct uart_port *port, unsigned int reg)
{
	return readl_relaxed(port->membase + reg);
}

static void bl808_uart_writel(struct uart_port *port, u32 val, unsigned int reg)
{
	writel_relaxed(val, port->membase + reg);
}

static void bl808_uart_update(struct uart_port *port, unsigned int reg,
			      u32 mask, u32 val)
{
	bl808_uart_writel(port, (bl808_uart_readl(port, reg) & ~mask) | val, reg);
}

static bool bl808_uart_tx_ready(struct uart_port *port)
{
	return bl808_uart_readl(port, UART_FIFO_CONFIG_1) & UART_FIFO_TX_FREE;
}

static void bl808_uart_putchar(struct uart_port *port, unsigned char ch)
{
	while (!bl808_uart_tx_ready(port))
		cpu_relax();
	bl808_uart_writel(port, ch, UART_FIFO_WDATA);
}

static unsigned int bl808_uart_tx_empty(struct uart_port *port)
{
	u32 fifo = bl808_uart_readl(port, UART_FIFO_CONFIG_1);

	if (FIELD_GET(UART_FIFO_TX_FREE, fifo) == BL808_UART_FIFO_SIZE &&
	    !(bl808_uart_readl(port, UART_STATUS) & UART_STATUS_TX_BUSY))
		return TIOCSER_TEMT;

	return 0;
}

static void bl808_uart_wait_tx_empty(struct uart_port *port)
{
	unsigned int temt;

	read_poll_timeout_atomic(bl808_uart_tx_empty, temt, temt, 1, 100000,
				 false, port);
}

/* There are no modem control lines, but RTS and CTS that are not supported */
static void bl808_uart_set_mctrl(struct uart_port *port, unsigned int mctrl)
{
}

static unsigned int bl808_uart_get_mctrl(struct uart_port *port)
{
	return TIOCM_CAR | TIOCM_DSR | TIOCM_CTS;
}

static void bl808_uart_stop_tx(struct uart_port *port)
{
	bl808_uart_update(port, UART_INT_MASK, 0, UART_INT_TX_FIFO);
}

static void bl808_uart_start_tx(struct uart_port *port)
{
	/* The interrupt is raised as long as there is room in the FIFO */
	bl808_uart_update(port, UART_INT_MASK, UART_INT_TX_FIFO, 0);
}

static void bl808_uart_stop_rx(struct uart_port *port)
{
	bl808_uart_update(port, UART_INT_MASK, 0, BL808_UART_RX_INTS);
}

static void bl808_uart_break_ctl(struct uart_port *port, int break_state)
{
}

static void bl808_uart_rx_chars(struct uart_port *port, u32 status)
{
	if (status & UART_INT_RX_PARITY)
		port->icount.parity++;

	if (status & UART_INT_RX_OVERFLOW) {
		port->icount.overrun++;
		tty_insert_flip_char(&port->state->port, 0, TTY_OVERRUN);
	}

	while (bl808_uart_readl(port, UART_FIFO_CONFIG_1) & UART_FIFO_RX_CNT) {
		u8 ch = bl808_uart_readl(port, UART_FIFO_RDATA);

		port->icount.rx++;
		if (!uart_prepare_sysrq_char(port, ch))
			uart_insert_char(port, BL808_UART_DUMMY_RX, 0, ch,
					 TTY_NORMAL);
	}

	/* The overflow flag is only cleared together with the FIFO */
	if (status & UART_INT_RX_OVERFLOW)
		bl808_uart_update(port, UART_FIFO_CONFIG_0, 0, UART_FIFO_RX_CLR);

	tty_flip_buffer_push(&port->state->port);
}

static void bl808_uart_tx_chars(struct uart_port *port)
{
	u8 ch;

	uart_port_tx(port, ch, bl808_uart_tx_ready(port),
		     bl808_uart_writel(port, ch, UART_FIFO_WDATA));
}

static irqreturn_t bl808_uart_interrupt(int irq, void *data)
{
	struct uart_port *port = data;
	u32 status;

	uart_port_lock(port);

	status = bl808_uart_readl(port, UART_INT_STATUS) &
		 ~bl808_uart_readl(port, UART_INT_MASK);
	if (!status) {
		uart_port_unlock(port);
		return IRQ_NONE;
	}

	/* The FIFO interrupts follow the level of the FIFOs instead */
	bl808_uart_writel(port, status, UART_INT_CLEAR);

	if (status & BL808_UART_RX_INTS)
		bl808_uart_rx_chars(port, status);
	if (status & UART_INT_TX_FIFO)
		bl808_uart_tx_chars(port);

	uart_unlock_and_check_sysrq(port);

	return IRQ_HANDLED;
}

static int bl808_uart_startup(struct uart_port *port)
{
	unsigned long flags;
	int ret;

	uart_port_lock_irqsave(port, &flags);
	bl808_uart_writel(port, UART_INT_ALL, UART_INT_MASK);
	bl808_uart_writel(port, UART_INT_ALL, UART_INT_CLEAR);
	bl808_uart_writel(port, UART_INT_ALL, UART_INT_EN);
	uart_port_unlock_irqrestore(port, flags);

	ret = request_irq(port->irq, bl808_uart_interrupt, 0,
			  dev_name(port->dev), port);
	if (ret)
		return ret;

	uart_port_lock_irqsave(port, &flags);
	bl808_uart_update(port, UART_FIFO_CONFIG_0, 0, UART_FIFO_RX_CLR);
	bl808_uart_writel(port,
			  FIELD_PREP(UART_FIFO_RX_THRESHOLD,
				     BL808_UART_FIFO_SIZE / 2 - 1) |
			  FIELD_PREP(UART_FIFO_TX_THRESHOLD,
				     BL808_UART_FIFO_SIZE / 2 - 1),
			  UART_FIFO_CONFIG_1);
	bl808_uart_writel(port, BL808_UART_RX_TIMEOUT_BITS, UART_RX_TIMEOUT);
	bl808_uart_update(port, UART_TX_CONFIG, 0,
			  UART_TX_CONFIG_FREE_RUN | UART_CONFIG_EN);
	bl808_uart_update(port, UART_RX_CONFIG, 0, UART_CONFIG_EN);
	bl808_uart_update(port, UART_INT_MASK, BL808_UART_RX_INTS, 0);
	uart_port_unlock_irqrestore(port, flags);

	return 0;
}

static void bl808_uart_shutdown(struct uart_port *port)
{
	unsigned long flags;

	uart_port_lock_irqsave(port, &flags);
	bl808_uart_writel(port, UART_INT_ALL, UART_INT_MASK);
	/* The transmitter may still be needed by the console */
	bl808_uart_update(port, UART_RX_CONFIG, UART_CONFIG_EN, 0);
	uart_port_unlock_irqrestore(port, flags);

	free_irq(port->irq, port);
}

static void bl808_uart_set_termios(struct uart_port *port,
				   struct ktermios *termios,
				   const struct ktermios *old)
{
	u32 config, tx_config, rx_config, period;
	unsigned long flags;
	unsigned int baud;

	termios->c_cflag &= ~(CRTSCTS | CMSPAR);

	baud = uart_get_baud_rate(port, termios, old,
				  DIV_ROUND_UP(port->uartclk, BL808_UART_MAX_DIV),
				  port->uartclk / 8);
	period = DIV_ROUND_CLOSEST(port->uartclk, baud) - 1;

	config = FIELD_PREP(UART_CONFIG_DATA_BITS,
			    tty_get_char_size(termios->c_cflag) - 1);
	if (termios->c_cflag & PARENB) {
		config |= UART_CONFIG_PARITY_EN;
		if (termios->c_cflag & PARODD)
			config |= UART_CONFIG_PARITY_ODD;
	}

	uart_port_lock_irqsave(port, &flags);

	bl808_uart_wait_tx_empty(port);

	uart_update_timeout(port, termios->c_cflag, baud);

	port->read_status_mask = 0;
	port->ignore_status_mask = termios->c_cflag & CREAD ?
				   0 : BL808_UART_DUMMY_RX;

	/* Preserve only what is not set here, with both directions stopped */
	tx_config = bl808_uart_readl(port, UART_TX_CONFIG);
	rx_config = bl808_uart_readl(port, UART_RX_CONFIG);
	bl808_uart_writel(port, tx_config & ~UART_CONFIG_EN, UART_TX_CONFIG);
	bl808_uart_writel(port, rx_config & ~UART_CONFIG_EN, UART_RX_CONFIG);

	bl808_uart_writel(port, FIELD_PREP(UART_BIT_PERIOD_RX, period) |
			  FIELD_PREP(UART_BIT_PERIOD_TX, period),
			  UART_BIT_PERIOD);

	tx_config &= UART_CONFIG_EN | UART_TX_CONFIG_FREE_RUN;
	tx_config |= config | FIELD_PREP(UART_TX_CONFIG_STOP_BITS,
					 termios->c_cflag & CSTOPB ?
					 UART_STOP_BITS_2 : UART_STOP_BITS_1);
	rx_config &= UART_CONFIG_EN;
	rx_config |= config;

	bl808_uart_writel(port, tx_config, UART_TX_CONFIG);
	bl808_uart_writel(port, rx_config, UART_RX_CONFIG);

	uart_port_unlock_irqrestore(port, flags);

	if (tty_termios_baud_rate(termios))
		tty_termios_encode_baud_rate(termios, baud, baud);
}

static const char *bl808_uart_type(struct uart_port *port)
{
	return "BL808 UART";
}

static void bl808_uart_config_port(struct uart_port *port, int flags)
{
	port->type = PORT_GENERIC;
}

static int bl808_uart_verify_port(struct uart_port *port,
				  struct serial_struct *ser)
{
	return -EINVAL;
}

#ifdef CONFIG_CONSOLE_POLL
static int bl808_uart_poll_get_char(struct uart_port *port)
{
	if (!(bl808_uart_readl(port, UART_FIFO_CONFIG_1) & UART_FIFO_RX_CNT))
		return NO_POLL_CHAR;

	return bl808_uart_readl(port, UART_FIFO_RDATA) & 0xff;
}
#endif

static const struct uart_ops bl808_uart_ops = {
	.tx_empty	= bl808_uart_tx_empty,
	.set_mctrl	= bl808_uart_set_mctrl,
	.get_mctrl	= bl808_uart_get_mctrl,
	.stop_tx	= bl808_uart_stop_tx,
	.start_tx	= bl808_uart_start_tx,
	.stop_rx	= bl808_uart_stop_rx,
	.break_ctl	= bl808_uart_break_ctl,
	.startup	= bl808_uart_startup,
	.shutdown	= bl808_uart_shutdown,
	.set_termios	= bl808_uart_set_termios,
	.type		= bl808_uart_type,
	.config_port	= bl808_uart_config_port,
	.verify_port	= bl808_uart_verify_port,
#ifdef CONFIG_CONSOLE_POLL
	.poll_get_char	= bl808_uart_poll_get_char,
	.poll_put_char	= bl808_uart_putchar,
#endif
};

static struct uart_driver bl808_uart_driver;

#ifdef CONFIG_SERIAL_BL808_CONSOLE
static void bl808_uart_console_write(struct console *co, const char *s,
				     unsigned int count)
{
	struct uart_port *port = &bl808_uarts[co->index]->port;
	unsigned long flags;
	bool locked = true;
	u32 mask;

	if (oops_in_progress)
		locked = uart_port_trylock_irqsave(port, &flags);
	else
		uart_port_lock_irqsave(port, &flags);

	mask = bl808_uart_readl(port, UART_INT_MASK);
	bl808_uart_writel(port, UART_INT_ALL, UART_INT_MASK);

	uart_console_write(port, s, count, bl808_uart_putchar);
	bl808_uart_wait_tx_empty(port);

	bl808_uart_writel(port, mask, UART_INT_MASK);

	if (locked)
		uart_port_unlock_irqrestore(port, flags);
}

static int bl808_uart_console_setup(struct console *co, char *options)
{
	struct uart_port *port;
	int baud = 2000000;
	int parity = 'n';
	int flow = 'n';
	int bits = 8;

	if (co->index < 0 || co->index >= BL808_UART_NR_PORTS ||
	    !bl808_uarts[co->index])
		return -ENODEV;

	port = &bl808_uarts[co->index]->port;

	if (options)
		uart_parse_options(options, &baud, &parity, &bits, &flow);

	bl808_uart_update(port, UART_TX_CONFIG, 0,
			  UART_TX_CONFIG_FREE_RUN | UART_CONFIG_EN);

	return uart_set_options(port, co, baud, parity, bits, flow);
}

static struct console bl808_uart_console = {
	.name	= "ttyBL",
	.write	= bl808_uart_console_write,
	.device	= uart_console_device,
	.setup	= bl808_uart_console_setup,
	.flags	= CON_PRINTBUFFER,
	.index	= -1,
	.data	= &bl808_uart_driver,
};

static void bl808_uart_earlycon_write(struct console *co, const char *s,
				      unsigned int count)
{
	struct earlycon_device *dev = co->data;

	uart_console_write(&dev->port, s, count, bl808_uart_putchar);
}

static int __init bl808_uart_earlycon_setup(struct earlycon_device *dev,
					    const char *options)
{
	if (!dev->port.membase)
		return -ENODEV;

	/* Everything is left as set by the bootloader */
	dev->con->write = bl808_uart_earlycon_write;

	return 0;
}

OF_EARLYCON_DECLARE(bl808, "bflb,bl808-uart", bl808_uart_earlycon_setup);

#define BL808_UART_CONSOLE	(&bl808_uart_console)
#else
#define BL808_UART_CONSOLE	NULL
#endif

static struct uart_driver bl808_uart_driver = {
	.owner		= THIS_MODULE,
	.driver_name	= "bl808_uart",
	.dev_name	= "ttyBL",
	.nr		= BL808_UART_NR_PORTS,
	.cons		= BL808_UART_CONSOLE,
};

static int bl808_uart_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct reset_control *rst;
	struct bl808_uart *uart;
	struct uart_port *port;
	struct resource *res;
	int line, ret;

	line = of_alias_get_id(dev->of_node, "serial");
	if (line < 0)
		return dev_err_probe(dev, line, "failed to get alias\n");
	if (line >= BL808_UART_NR_PORTS || bl808_uarts[line])
		return dev_err_probe(dev, -EINVAL, "invalid alias %d\n", line);

	uart = devm_kzalloc(dev, sizeof(*uart), GFP_KERNEL);
	if (!uart)
		return -ENOMEM;

	port = &uart->port;

	port->membase = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(port->membase))
		return PTR_ERR(port->membase);

	ret = platform_get_irq(pdev, 0);
	if (ret < 0)
		return ret;
	port->irq = ret;

	uart->clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(uart->clk))
		return dev_err_probe(dev, PTR_ERR(uart->clk),
				     "failed to get clock\n");

	port->uartclk = clk_get_rate(uart->clk);
	if (!port->uartclk)
		return dev_err_probe(dev, -EINVAL, "invalid clock rate\n");

	/* Don't assert it, as this may be in use as early console */
	rst = devm_reset_control_get_optional_exclusive_deasserted(dev, NULL);
	if (IS_ERR(rst))
		return dev_err_probe(dev, PTR_ERR(rst), "failed to get reset\n");

	port->dev = dev;
	port->line = line;
	port->mapbase = res->start;
	port->iotype = UPIO_MEM32;
	port->flags = UPF_BOOT_AUTOCONF;
	port->fifosize = BL808_UART_FIFO_SIZE;
	port->has_sysrq = IS_ENABLED(CONFIG_SERIAL_BL808_CONSOLE);
	port->ops = &bl808_uart_ops;
	spin_lock_init(&port->lock);

	platform_set_drvdata(pdev, uart);
	bl808_uarts[line] = uart;

	ret = uart_add_one_port(&bl808_uart_driver, port);
	if (ret)
		bl808_uarts[line] = NULL;

	return ret;
}

static void bl808_uart_remove(struct platform_device *pdev)
{
	struct bl808_uart *uart = platform_get_drvdata(pdev);

	uart_remove_one_port(&bl808_uart_driver, &uart->port);
	bl808_uarts[uart->port.line] = NULL;
}

static int bl808_uart_suspend(struct device *dev)
{
	struct bl808_uart *uart = dev_get_drvdata(dev);

	return uart_suspend_port(&bl808_uart_driver, &uart->port);
}

static int bl808_uart_resume(struct device *dev)
{
	struct bl808_uart *uart = dev_get_drvdata(dev);

	return uart_resume_port(&bl808_uart_driver, &uart->port);
}

static DEFINE_SIMPLE_DEV_PM_OPS(bl808_uart_pm_ops, bl808_uart_suspend,
				bl808_uart_resume);

static const struct of_device_id bl808_uart_of_match[] = {
	{ .compatible = "bflb,bl808-uart" },
	{ }
};
MODULE_DEVICE_TABLE(of, bl808_uart_of_match);

static struct platform_driver bl808_uart_platform_driver = {
	.probe	= bl808_uart_probe,
	.remove	= bl808_uart_remove,
	.driver	= {
		.name = "bl808-uart",
		.of_match_table = bl808_uart_of_match,
		.pm = pm_sleep_ptr(&bl808_uart_pm_ops),
	},
};

static int __init bl808_uart_init(void)
{
	int ret;

	ret = uart_register_driver(&bl808_uart_driver);
	if (ret)
		return ret;

	ret = platform_driver_register(&bl808_uart_platform_driver);
	if (ret)
		uart_unregister_driver(&bl808_uart_driver);

	return ret;
}
module_init(bl808_uart_init);

static void __exit bl808_uart_exit(void)
{
	platform_driver_unregister(&bl808_uart_platform_driver);
	uart_unregister_driver(&bl808_uart_driver);
}
module_exit(bl808_uart_exit);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Bouffalo Lab BL808 UART driver");
MODULE_LICENSE("GPL");
