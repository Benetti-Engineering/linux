/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * D-Robotics X5 NoC port idle handshake
 *
 * Every bus master and the GPU slave port sit behind a NoC port which has to
 * be idled before its clock is gated, its reset is asserted or its power domain
 * is switched off, and released again afterwards. The request and status bits
 * live in a small register block which is shared by the clock, reset and power
 * domain drivers through a syscon.
 */

#ifndef __SOC_D_ROBOTICS_X5_NOC_H
#define __SOC_D_ROBOTICS_X5_NOC_H

#include <linux/bits.h>
#include <linux/regmap.h>
#include <linux/types.h>

#define X5_NOC_IDLE_REQ(n)	(0x0 + (n) * 4)
#define X5_NOC_IDLE_STATUS(n)	(0x8 + (n) * 4)

#define X5_NOC_TIMEOUT_US	3000

/* A port is identified by its request register and bit, 0 means no port */
#define X5_NOC_PORT(reg, bit)	(BIT(15) | (reg) << 5 | (bit))

#define X5_NOC_PORT_DSP_DMA	X5_NOC_PORT(0, 9)
#define X5_NOC_PORT_DMA		X5_NOC_PORT(0, 11)
#define X5_NOC_PORT_EMMC	X5_NOC_PORT(0, 12)
#define X5_NOC_PORT_ENET	X5_NOC_PORT(0, 13)
#define X5_NOC_PORT_SD		X5_NOC_PORT(0, 14)
#define X5_NOC_PORT_SDIO	X5_NOC_PORT(0, 15)
#define X5_NOC_PORT_USB2	X5_NOC_PORT(0, 17)
#define X5_NOC_PORT_USB3	X5_NOC_PORT(0, 18)
#define X5_NOC_PORT_BT1120		X5_NOC_PORT(0, 27)
#define X5_NOC_PORT_DC8000		X5_NOC_PORT(0, 28)
#define X5_NOC_PORT_PD_GPU	X5_NOC_PORT(1, 0)
#define X5_NOC_PORT_GPU3D	X5_NOC_PORT(1, 2)
#define X5_NOC_PORT_GPU2D	X5_NOC_PORT(1, 3)
#define X5_NOC_PORT_PD_VIDEO	X5_NOC_PORT(1, 7)
#define X5_NOC_PORT_VIDEO	X5_NOC_PORT(1, 10)
#define X5_NOC_PORT_QSPI	X5_NOC_PORT(1, 6)

static inline int x5_noc_request(struct regmap *map, u16 port, bool idle)
{
	return regmap_assign_bits(map, X5_NOC_IDLE_REQ((port >> 5) & 0x1),
				  BIT(port & 0x1f), idle);
}

static inline int x5_noc_wait(struct regmap *map, u16 port, bool idle)
{
	u32 mask = BIT(port & 0x1f);
	u32 val;

	return regmap_read_poll_timeout_atomic(map,
					       X5_NOC_IDLE_STATUS((port >> 5) & 0x1),
					       val, !!(val & mask) == idle,
					       1, X5_NOC_TIMEOUT_US);
}

/* Can be called from atomic context */
static inline int x5_noc_set_idle(struct regmap *map, u16 port, bool idle)
{
	int ret;

	ret = x5_noc_request(map, port, idle);
	if (ret)
		return ret;

	return x5_noc_wait(map, port, idle);
}

#endif /* __SOC_D_ROBOTICS_X5_NOC_H */
