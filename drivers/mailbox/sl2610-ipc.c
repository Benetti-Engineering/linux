// SPDX-License-Identifier: GPL-2.0
/*
 * Synaptics SL2610 IPC driver: mailbox and hardware spinlocks
 *
 * Copyright (C) 2025 Synaptics Incorporated
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 *
 * Author: Jisheng Zhang <jszhang@kernel.org>
 */

#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/hwspinlock.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mailbox_controller.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>

#include "../hwspinlock/hwspinlock_internal.h"

/* Each processor has its own copy of these registers */
#define IPC_INT_STATUS		0x00
#define IPC_INT_MASK		0x04
#define IPC_LOCK_STATUS		0x10
#define IPC_LOCK_SET		0x14
#define IPC_LOCK_CLR		0x18
#define IPC_MBX_INT_ENABLE	0x1c
#define IPC_MBX(n)		(0x20 + (n) * 4)

#define IPC_LOCAL		0x00	/* application processor */
#define IPC_REMOTE		0x30	/* MCU */

#define IPC_NUM_CHANS		4
#define IPC_NUM_LOCKS		32

struct sl2610_ipc {
	void __iomem *base;
	spinlock_t lock;	/* protects the interrupt enable registers */
	int irq[IPC_NUM_CHANS];
	struct mbox_controller mbox;
	struct mbox_chan chans[IPC_NUM_CHANS];
	struct hwspinlock_device bank;	/* has a flexible array, must be last */
};

static struct sl2610_ipc *to_sl2610_ipc(struct mbox_chan *chan)
{
	return container_of(chan->mbox, struct sl2610_ipc, mbox);
}

static unsigned int sl2610_ipc_chan_id(struct mbox_chan *chan)
{
	return chan - chan->mbox->chans;
}

static irqreturn_t sl2610_ipc_mbox_irq(int irq, void *data)
{
	struct mbox_chan *chan = data;
	struct sl2610_ipc *ipc = to_sl2610_ipc(chan);
	unsigned int n = sl2610_ipc_chan_id(chan);
	u32 msg;

	/* Clear first, so that a message coming in meanwhile is not lost */
	writel(BIT(n), ipc->base + IPC_LOCAL + IPC_INT_STATUS);
	msg = readl(ipc->base + IPC_LOCAL + IPC_MBX(n));

	mbox_chan_received_data(chan, &msg);

	return IRQ_HANDLED;
}

static void sl2610_ipc_mbox_irq_enable(struct sl2610_ipc *ipc, unsigned int n,
				       bool enable)
{
	static const u32 regs[] = { IPC_INT_MASK, IPC_MBX_INT_ENABLE };

	guard(spinlock_irqsave)(&ipc->lock);

	for (unsigned int i = 0; i < ARRAY_SIZE(regs); i++) {
		void __iomem *reg = ipc->base + IPC_LOCAL + regs[i];
		u32 val = readl(reg);

		if (enable)
			val |= BIT(n);
		else
			val &= ~BIT(n);
		writel(val, reg);
	}
}

static int sl2610_ipc_mbox_startup(struct mbox_chan *chan)
{
	struct sl2610_ipc *ipc = to_sl2610_ipc(chan);
	unsigned int n = sl2610_ipc_chan_id(chan);
	int ret;

	/* Drop what was received before there was a client */
	writel(BIT(n), ipc->base + IPC_LOCAL + IPC_INT_STATUS);

	ret = request_irq(ipc->irq[n], sl2610_ipc_mbox_irq, 0,
			  dev_name(chan->mbox->dev), chan);
	if (ret)
		return ret;

	sl2610_ipc_mbox_irq_enable(ipc, n, true);

	return 0;
}

static void sl2610_ipc_mbox_shutdown(struct mbox_chan *chan)
{
	struct sl2610_ipc *ipc = to_sl2610_ipc(chan);
	unsigned int n = sl2610_ipc_chan_id(chan);

	sl2610_ipc_mbox_irq_enable(ipc, n, false);
	free_irq(ipc->irq[n], chan);
}

/*
 * Writing the mailbox register of the MCU raises its interrupt. Nothing tells
 * when the message was read, so the client has to signal the completion with
 * mbox_client_txdone() according to its protocol.
 */
static int sl2610_ipc_mbox_send_data(struct mbox_chan *chan, void *data)
{
	struct sl2610_ipc *ipc = to_sl2610_ipc(chan);
	unsigned int n = sl2610_ipc_chan_id(chan);
	u32 msg = data ? *(u32 *)data : 0;

	/* writel() makes shared memory visible before the interrupt */
	writel(msg, ipc->base + IPC_REMOTE + IPC_MBX(n));

	return 0;
}

static const struct mbox_chan_ops sl2610_ipc_mbox_ops = {
	.send_data	= sl2610_ipc_mbox_send_data,
	.startup	= sl2610_ipc_mbox_startup,
	.shutdown	= sl2610_ipc_mbox_shutdown,
};

static int sl2610_ipc_hwlock_trylock(struct hwspinlock *lock)
{
	struct sl2610_ipc *ipc = lock->priv;
	u32 bit = BIT(hwlock_to_id(lock) - lock->bank->base_id);

	/* The status only shows the locks held by this processor */
	writel(bit, ipc->base + IPC_LOCAL + IPC_LOCK_SET);

	return !!(readl(ipc->base + IPC_LOCAL + IPC_LOCK_STATUS) & bit);
}

static void sl2610_ipc_hwlock_unlock(struct hwspinlock *lock)
{
	struct sl2610_ipc *ipc = lock->priv;
	u32 bit = BIT(hwlock_to_id(lock) - lock->bank->base_id);

	writel(bit, ipc->base + IPC_LOCAL + IPC_LOCK_CLR);
}

static void sl2610_ipc_hwlock_relax(struct hwspinlock *lock)
{
	ndelay(50);
}

static const struct hwspinlock_ops sl2610_ipc_hwlock_ops = {
	.trylock	= sl2610_ipc_hwlock_trylock,
	.unlock		= sl2610_ipc_hwlock_unlock,
	.relax		= sl2610_ipc_hwlock_relax,
};

static int sl2610_ipc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sl2610_ipc *ipc;
	int ret;

	ipc = devm_kzalloc_flex(dev, *ipc, bank.lock, IPC_NUM_LOCKS);
	if (!ipc)
		return -ENOMEM;

	spin_lock_init(&ipc->lock);

	ipc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(ipc->base))
		return PTR_ERR(ipc->base);

	for (unsigned int i = 0; i < IPC_NUM_CHANS; i++) {
		ipc->irq[i] = platform_get_irq(pdev, i);
		if (ipc->irq[i] < 0)
			return ipc->irq[i];
	}

	for (unsigned int i = 0; i < IPC_NUM_LOCKS; i++)
		ipc->bank.lock[i].priv = ipc;

	ret = devm_hwspin_lock_register(dev, &ipc->bank, &sl2610_ipc_hwlock_ops,
					0, IPC_NUM_LOCKS);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register the hwspinlocks\n");

	ipc->mbox.dev = dev;
	ipc->mbox.ops = &sl2610_ipc_mbox_ops;
	ipc->mbox.chans = ipc->chans;
	ipc->mbox.num_chans = IPC_NUM_CHANS;

	ret = devm_mbox_controller_register(dev, &ipc->mbox);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register the mailbox\n");

	return 0;
}

static const struct of_device_id sl2610_ipc_of_match[] = {
	{ .compatible = "syna,sl2610-ipc" },
	{ }
};
MODULE_DEVICE_TABLE(of, sl2610_ipc_of_match);

static struct platform_driver sl2610_ipc_driver = {
	.probe = sl2610_ipc_probe,
	.driver = {
		.name = "sl2610-ipc",
		.of_match_table = sl2610_ipc_of_match,
		/* The hwspinlock core does not handle locks still in use */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(sl2610_ipc_driver);

MODULE_AUTHOR("Jisheng Zhang <jszhang@kernel.org>");
MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Synaptics SL2610 IPC mailbox and hwspinlock driver");
MODULE_LICENSE("GPL");
