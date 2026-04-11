// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2026 qianfan Zhao <qianfanguijin@163.com>
 * Based on the T536 CCU driver:
 *   Copyright (c) 2020 huangzhenwei@allwinnertech.com
 *   Copyright (C) 2021 Samuel Holland <samuel@sholland.org>
 */

#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#include <dt-bindings/clock/sun55i-t536-ccu.h>
#include <dt-bindings/reset/sun55i-t536-ccu.h>

#include "../clk.h"

#include "ccu_common.h"
#include "ccu_reset.h"

#include "ccu_div.h"
#include "ccu_gate.h"
#include "ccu_mp.h"
#include "ccu_mult.h"
#include "ccu_nk.h"
#include "ccu_nkm.h"
#include "ccu_nkmp.h"
#include "ccu_nm.h"

/*
 * The 24 MHz oscillator, the root of most of the clock tree.
 * .fw_name is the string used in the DT "clock-names" property, used to
 * identify the corresponding clock in the "clocks" property.
 */
static const struct clk_parent_data osc24M[] = {
	{ .fw_name = "hosc" }
};

/**************************************************************************
 *                              PLLs                                      *
 **************************************************************************/
#define SUN55I_T536_PLL_DDR_REG		0x020
static struct ccu_nm pll_ddr_clk = {
	.enable		= BIT(27),
	.lock		= BIT(28),
	.n		= _SUNXI_CCU_MULT_MIN(8, 8, 11),
	.m		= _SUNXI_CCU_DIV(1, 1), /* input divider */
	.common		= {
		.reg		= SUN55I_T536_PLL_DDR_REG,
		.hw.init	= CLK_HW_INIT_PARENTS_DATA("pll-ddr",
							   osc24M, &ccu_nm_ops,
							   CLK_SET_RATE_GATE),
	},
};

 /*
 * There is no actual clock output with that frequency (2.4 GHz), instead it
 * has multiple outputs with adjustable dividers from that base frequency.
 * Model them separately as divider clocks based on that parent here.
 *
 * pll-periph0-4x = osc24M * N / M1
 *
 * pll-periph0-2x   = pll-periph0-4x / P0
 * pll-periph0-800M = pll-periph0-4x / P1
 * pll-periph0-480M = pll-periph0-4x / P2
 */
#define SUN55I_T536_PLL_PERIPH0_REG	0x0A0
static struct ccu_nm pll_periph0_4x_clk = {
	.enable		= BIT(27),
	.lock		= BIT(28),
	.n		= _SUNXI_CCU_MULT_MIN(8, 8, 11),
	.m		= _SUNXI_CCU_DIV(1, 1), /* input divider */
	.common		= {
		.reg		= SUN55I_T536_PLL_PERIPH0_REG,
		.hw.init	= CLK_HW_INIT_PARENTS_DATA("pll-periph0-4x",
							   osc24M, &ccu_nm_ops,
							   CLK_SET_RATE_GATE),
	},
};
/*
 * Most clock-defining macros expect an *array* of parent clocks, even if
 * they do not contain a muxer to select between different parents.
 * The macros ending in just _HW take a simple clock pointer, but then create
 * a single-entry array out of that. The macros using _HWS take such an
 * array (even when it is a single entry one), this avoids having those
 * helper arrays created inside *every* clock definition.
 * This means for every clock that is referenced more than once it is
 * useful to create such a dummy array and use _HWS.
 */
static const struct clk_hw *pll_periph0_4x_hws[] = {
	&pll_periph0_4x_clk.common.hw
};

static SUNXI_CCU_M_HWS(pll_periph0_2x_clk, "pll-periph0-2x",
		       pll_periph0_4x_hws, SUN55I_T536_PLL_PERIPH0_REG,
		       16, 3, 0); /* P0 */
static const struct clk_hw *pll_periph0_2x_hws[] = {
	&pll_periph0_2x_clk.common.hw
};
static SUNXI_CCU_M_HWS(pll_periph0_800M_clk, "pll-periph0-800M",
		       pll_periph0_4x_hws, SUN55I_T536_PLL_PERIPH0_REG,
		       20, 3, 0); /* P1 */
static SUNXI_CCU_M_HWS(pll_periph0_480M_clk, "pll-periph0-480M",
		       pll_periph0_4x_hws, SUN55I_T536_PLL_PERIPH0_REG,
		       2, 3, 0); /* P2 */
static const struct clk_hw *pll_periph0_480M_hws[] = {
	&pll_periph0_480M_clk.common.hw
};
static CLK_FIXED_FACTOR_HWS(pll_periph0_600M_clk, "pll-periph0-600M",
			    pll_periph0_2x_hws, 2, 1, 0);
static CLK_FIXED_FACTOR_HWS(pll_periph0_400M_clk, "pll-periph0-400M",
			    pll_periph0_2x_hws, 3, 1, 0);
static CLK_FIXED_FACTOR_HWS(pll_periph0_300M_clk, "pll-periph0-300M",
			    pll_periph0_2x_hws, 4, 1, 0);
static CLK_FIXED_FACTOR_HWS(pll_periph0_200M_clk, "pll-periph0-200M",
			    pll_periph0_2x_hws, 6, 1, 0);
static CLK_FIXED_FACTOR_HWS(pll_periph0_160M_clk, "pll-periph0-160M",
			    pll_periph0_480M_hws, 3, 1, 0);
static CLK_FIXED_FACTOR_HWS(pll_periph0_150M_clk, "pll-periph0-150M",
			    pll_periph0_2x_hws, 8, 1, 0);

static const struct clk_hw *pll_periph0_400M_hws[] = {
	&pll_periph0_400M_clk.hw
};

#define SUN55I_T536_PLL_PERIPH1_REG	0x0C0
static struct ccu_nm pll_periph1_4x_clk = {
	.enable		= BIT(27),
	.lock		= BIT(28),
	.n		= _SUNXI_CCU_MULT_MIN(8, 8, 11),
	.m		= _SUNXI_CCU_DIV(1, 1), /* input divider */
	.common		= {
		.reg		= SUN55I_T536_PLL_PERIPH1_REG,
		.hw.init	= CLK_HW_INIT_PARENTS_DATA("pll-periph1-4x",
							   osc24M, &ccu_nm_ops,
							   CLK_SET_RATE_GATE),
	},
};

static const struct clk_hw *pll_periph1_4x_hws[] = {
	&pll_periph1_4x_clk.common.hw
};
static SUNXI_CCU_M_HWS(pll_periph1_2x_clk, "pll-periph1-2x",
		       pll_periph1_4x_hws, SUN55I_T536_PLL_PERIPH1_REG,
		       16, 3, 0);
static SUNXI_CCU_M_HWS(pll_periph1_800M_clk, "pll-periph1-800M",
		       pll_periph1_4x_hws, SUN55I_T536_PLL_PERIPH1_REG,
		       20, 3, 0);
static SUNXI_CCU_M_HWS(pll_periph1_480M_clk, "pll-periph1-480M",
		       pll_periph1_4x_hws, SUN55I_T536_PLL_PERIPH1_REG,
		       2, 3, 0);

static const struct clk_hw *pll_periph1_2x_hws[] = {
	&pll_periph1_2x_clk.common.hw
};
static CLK_FIXED_FACTOR_HWS(pll_periph1_600M_clk, "pll-periph1-600M",
			    pll_periph1_2x_hws, 2, 1, 0);
static CLK_FIXED_FACTOR_HWS(pll_periph1_400M_clk, "pll-periph1-400M",
			    pll_periph1_2x_hws, 3, 1, 0);
static CLK_FIXED_FACTOR_HWS(pll_periph1_300M_clk, "pll-periph1-300M",
			    pll_periph1_2x_hws, 4, 1, 0);
static CLK_FIXED_FACTOR_HWS(pll_periph1_200M_clk, "pll-periph1-200M",
			    pll_periph1_2x_hws, 6, 1, 0);
static CLK_FIXED_FACTOR_HWS(pll_periph1_150M_clk, "pll-periph1-150M",
			    pll_periph1_2x_hws, 8, 1, 0);
static const struct clk_hw *pll_periph1_480M_hws[] = {
	&pll_periph1_480M_clk.common.hw
};
static CLK_FIXED_FACTOR_HWS(pll_periph1_160M_clk, "pll-periph1-160M",
			    pll_periph1_480M_hws, 3, 1, 0);

#define SUN55I_T536_PLL_VIDEO0_REG	0x0120
static struct ccu_nm pll_video0_8x_clk = {
	.enable		= BIT(27),
	.lock		= BIT(28),
	.n		= _SUNXI_CCU_MULT_MIN(8, 8, 11),
	.m		= _SUNXI_CCU_DIV(1, 1), /* input divider */
	.common		= {
		.reg		= SUN55I_T536_PLL_VIDEO0_REG,
		.hw.init	= CLK_HW_INIT_PARENTS_DATA("pll-video0-8x",
							   osc24M, &ccu_nm_ops,
							   CLK_SET_RATE_GATE),
	},
};

static const struct clk_hw *pll_video0_8x_hws[] = {
	&pll_video0_8x_clk.common.hw
};
static SUNXI_CCU_M_HWS(pll_video0_4x_clk, "pll-video0-4x",
		       pll_video0_8x_hws, SUN55I_T536_PLL_VIDEO0_REG,
		       20, 3, 0); /* pll-video0-8x / P0 */
static SUNXI_CCU_M_HWS(pll_video0_1x_clk, "pll-video0-1x",
		       pll_video0_8x_hws, SUN55I_T536_PLL_VIDEO0_REG,
		       16, 3, 0); /* pll-video0-8x / P1 */

#define SUN55I_T536_PLL_VIDEO1_REG	0x0140
static struct ccu_nm pll_video1_8x_clk = {
	.enable		= BIT(27),
	.lock		= BIT(28),
	.n		= _SUNXI_CCU_MULT_MIN(8, 8, 11),
	.m		= _SUNXI_CCU_DIV(1, 1), /* input divider */
	.common		= {
		.reg		= SUN55I_T536_PLL_VIDEO1_REG,
		.hw.init	= CLK_HW_INIT_PARENTS_DATA("pll-video1-8x",
							   osc24M, &ccu_nm_ops,
							   CLK_SET_RATE_GATE),
	},
};

static const struct clk_hw *pll_video1_8x_hws[] = {
	&pll_video1_8x_clk.common.hw
};
static SUNXI_CCU_M_HWS(pll_video1_4x_clk, "pll-video1-4x",
		       pll_video1_8x_hws, SUN55I_T536_PLL_VIDEO1_REG,
		       20, 3, 0); /* pll-video1-8x / P0 */
static SUNXI_CCU_M_HWS(pll_video1_3x_clk, "pll-video1-3x",
		       pll_video1_8x_hws, SUN55I_T536_PLL_VIDEO1_REG,
		       16, 3, 0); /* pll-video1-8x / P1 */

#define SUN55I_T536_PLL_VE_REG		0x0220
static struct ccu_nkmp pll_ve_clk = {
	.enable		= BIT(27),
	.lock		= BIT(28),
	.n		= _SUNXI_CCU_MULT_MIN(8, 8, 11),
	.m		= _SUNXI_CCU_DIV(1, 1), /* input divider */
	.p		= _SUNXI_CCU_DIV(20, 3), /* output divider */
	.common		= {
		.reg		= SUN55I_T536_PLL_VE_REG,
		.hw.init	= CLK_HW_INIT_PARENTS_DATA("pll-ve", osc24M,
							   &ccu_nkmp_ops,
							   CLK_SET_RATE_GATE),
	},
};

#define SUN55I_T536_PLL_NPU_REG			0x02A0
static struct ccu_nkmp pll_npu_clk = {
	.enable		= BIT(27),
	.lock		= BIT(28),
	.n		= _SUNXI_CCU_MULT_MIN(8, 8, 11),
	.m		= _SUNXI_CCU_DIV(1, 1), /* input divider */
	.p		= _SUNXI_CCU_DIV(20, 3), /* output divider */
	.common		= {
		.reg		= SUN55I_T536_PLL_NPU_REG,
		.hw.init	= CLK_HW_INIT_PARENTS_DATA("pll-npu", osc24M,
							   &ccu_nkmp_ops,
							   CLK_SET_RATE_GATE),
	},
};


/**************************************************************************
 *                           bus clocks                                   *
 **************************************************************************/

static const struct clk_parent_data ahb_apb0_apb1_parents[] = {
	{ .fw_name = "hosc" },
	{ .fw_name = "losc" },
	{ .fw_name = "iosc" },
	{ .hw = &pll_periph0_600M_clk.hw },
};

static SUNXI_CCU_M_DATA_WITH_MUX(ahb_clk, "ahb", ahb_apb0_apb1_parents, 0x500,
				 0, 5,		/* M */
				 24, 2,		/* mux */
				 0);

static SUNXI_CCU_M_DATA_WITH_MUX(apb0_clk, "apb0", ahb_apb0_apb1_parents, 0x510,
				 0, 5,		/* M */
				 24, 2,		/* mux */
				 0);

static SUNXI_CCU_M_DATA_WITH_MUX(apb1_clk, "apb1", ahb_apb0_apb1_parents, 0x518,
				 0, 5,		/* M */
				 24, 2,		/* mux */
				 0);
static const struct clk_hw *apb1_hws[] = { &apb1_clk.common.hw };

static const struct clk_parent_data apb_uart_parents[] = {
	{ .fw_name = "hosc" },
	{ .fw_name = "losc" },
	{ .fw_name = "iosc" },
	{ .hw = &pll_periph0_600M_clk.hw },
	{ .hw = &pll_periph0_480M_clk.common.hw },
};

static SUNXI_CCU_M_DATA_WITH_MUX(apb_uart_clk, "apb_uart",
				 apb_uart_parents, 0x538,
				 0, 5,		/* M */
				 24, 3,		/* mux */
				 0);
static const struct clk_hw *apb_uart_hws[] = { &apb_uart_clk.common.hw };

static const struct clk_parent_data gic_parents[] = {
	{ .fw_name = "hosc" },
	{ .fw_name = "losc" },
	{ .fw_name = "iosc" },
	{ .hw = &pll_periph0_600M_clk.hw },
	{ .hw = &pll_periph0_480M_clk.common.hw },
	{ .hw = &pll_periph0_400M_clk.hw },
};

static SUNXI_CCU_M_DATA_WITH_MUX_GATE(gic_clk, "gic", gic_parents, 0x560,
				       0, 5,	/* M */
				       24, 3,	/* mux */
				       BIT(31),	/* gate */
				       0);

static SUNXI_CCU_GATE_FW(its0_aclk, "its0-aclk", "hosc", 0x574, BIT(1), 0);
static SUNXI_CCU_GATE_FW(its0_hclk, "its0-hclk", "hosc", 0x574, BIT(0), 0);

static const struct clk_parent_data mbus_parents[] = {
	{ .fw_name = "hosc" },
	{ .hw = &pll_periph0_600M_clk.hw },
	{ .hw = &pll_periph0_480M_clk.common.hw },
	{ .hw = &pll_periph0_400M_clk.hw },
	{ .hw = &pll_ddr_clk.common.hw },
	{ .hw = &pll_video0_4x_clk.common.hw },
};

static SUNXI_CCU_MP_DATA_WITH_MUX_GATE_FEAT(mbus_clk, "mbus", mbus_parents,
					    0x588,
					    0, 5,		/* M */
					    0, 0,		/* no P */
					    24, 3,	/* mux */
					    BIT(31),	/* gate */
					    CLK_IS_CRITICAL,
					    CCU_FEATURE_UPDATE_BIT);
static const struct clk_hw *mbus_hws[] = {
	&mbus_clk.common.hw,
};

static SUNXI_CCU_GATE_FW(iommu_clk, "iommu", "hosc", 0x58c, BIT(0), 0);

#define T536_MBUS_GATE(_name, _reg, _index)				\
static SUNXI_CCU_GATE_HWS(mbus_##_name##_clk, "mbus-"#_name,		\
			  mbus_hws, _reg, BIT(_index), 0)

T536_MBUS_GATE(can,	0x5e0,	17);
T536_MBUS_GATE(gmac1,	0x5e0,	12);
T536_MBUS_GATE(gmac0,	0x5e0,	11);
T536_MBUS_GATE(isp,	0x5e0,	9);
T536_MBUS_GATE(csi,	0x5e0,	8);
T536_MBUS_GATE(nand0,	0x5e0,	5);
T536_MBUS_GATE(dma1,	0x5e0,	3);
T536_MBUS_GATE(ce,	0x5e0,	2);
T536_MBUS_GATE(ve,	0x5e0,	1);
T536_MBUS_GATE(dma0,	0x5e0,	0);

T536_MBUS_GATE(dmac1,	0x5e4,	29);
T536_MBUS_GATE(dmac0,	0x5e4,	28);
T536_MBUS_GATE(npu,	0x5e4,	24);
T536_MBUS_GATE(mcu,	0x5e4,	21);

static SUNXI_CCU_GATE_HWS(mbus_vo_sys_clk, "mbus-vo-sys",
			  mbus_hws, 0x5e4, BIT(23), 0);
static SUNXI_CCU_GATE_HWS(mbus_nand_sw_clk, "mbus-nand-sw",
			  mbus_hws, 0x5e4, BIT(22), 0);
static SUNXI_CCU_GATE_HWS(mbus_vid_in_clk, "mbus-vid-in",
			  mbus_hws, 0x5e4, BIT(20), 0);
static SUNXI_CCU_GATE_HWS(mbus_can_sw_clk, "mbus-can-sw",
			  mbus_hws, 0x5e4, BIT(19), 0);
static SUNXI_CCU_GATE_HWS(mbus_ce_sw_clk, "mbus-ce-sw",
			  mbus_hws, 0x5e4, BIT(18), 0);
static SUNXI_CCU_GATE_HWS(mbus_ve_sw_clk, "mbus-ve-sw",
			  mbus_hws, 0x5e4, BIT(17), 0);

static SUNXI_CCU_GATE_FW(dma0_clk, "dma0", "hosc", 0x704, BIT(0), 0);
static SUNXI_CCU_GATE_FW(dma1_clk, "dma1", "hosc", 0x70c, BIT(0), 0);
static SUNXI_CCU_GATE_FW(spinlock_clk, "spinlock", "hosc", 0x724, BIT(0), 0);
static SUNXI_CCU_GATE_FW(msgbox_cpux_clk, "msgbox-cpux",
			 "hosc", 0x744, BIT(0), 0);
static SUNXI_CCU_GATE_FW(msgbox_core0_clk, "msgbox-core0",
			 "hosc", 0x74c, BIT(0), 0);
static SUNXI_CCU_GATE_FW(msgbox_core1_clk, "msgbox-core1",
			 "hosc", 0x754, BIT(0), 0);
static SUNXI_CCU_GATE_FW(msgbox_core2_clk, "msgbox-core2",
			 "hosc", 0x75c, BIT(0), 0);
static SUNXI_CCU_GATE_FW(msgbox_core3_clk, "msgbox-core3",
			 "hosc", 0x764, BIT(0), 0);
static SUNXI_CCU_GATE_FW(msgbox_mcu_clk, "msgbox-mcu",
			 "hosc", 0x76c, BIT(0), 0);
static SUNXI_CCU_GATE_FW(pwm0_clk, "pwm0", "hosc", 0x784, BIT(0), 0);
static SUNXI_CCU_GATE_FW(pwm1_clk, "pwm1", "hosc", 0x78c, BIT(0), 0);
static SUNXI_CCU_GATE_FW(pwm2_clk, "pwm2", "hosc", 0x794, BIT(0), 0);

static const struct clk_parent_data timer_parents[] = {
	{ .fw_name = "hosc" },
	{ .fw_name = "iosc" },
	{ .fw_name = "losc" },
	{ .hw = &pll_periph0_200M_clk.hw },
};

#define T536_TIMER(_name, _reg)							\
static struct ccu_div _name##_clk = {						\
	.enable		= BIT(31),						\
	.div		= _SUNXI_CCU_DIV_FLAGS(0, 2, CLK_DIVIDER_POWER_OF_TWO),	\
	.mux		= _SUNXI_CCU_MUX(24, 2),				\
	.common		= {							\
		.reg	= _reg,							\
		.hw.init= CLK_HW_INIT_PARENTS_DATA(#_name,			\
						   timer_parents,		\
						   &ccu_div_ops,		\
						   CLK_SET_RATE_PARENT),	\
	},									\
}

T536_TIMER(timer0, 0x800);
T536_TIMER(timer1, 0x804);
T536_TIMER(timer2, 0x808);
T536_TIMER(timer3, 0x80c);
T536_TIMER(timer4, 0x810);
T536_TIMER(timer5, 0x814);
T536_TIMER(timer6, 0x818);
T536_TIMER(timer7, 0x81c);
static SUNXI_CCU_GATE_FW(bus_timer_clk, "bus-timer", "hosc", 0x850, BIT(0), 0);

#define T536_MCU_TIMER(_name, _reg)						\
static struct ccu_div mcu_##_name##_clk = {					\
	.enable		= BIT(31),						\
	.div		= _SUNXI_CCU_DIV_FLAGS(0, 2, CLK_DIVIDER_POWER_OF_TWO),	\
	.mux		= _SUNXI_CCU_MUX(24, 2),				\
	.common		= {							\
		.reg	= _reg,							\
		.hw.init= CLK_HW_INIT_PARENTS_DATA("mcu-"#_name,		\
						   timer_parents,		\
						   &ccu_div_ops,		\
						   CLK_SET_RATE_PARENT),	\
	},									\
}

T536_MCU_TIMER(timer0, 0x860);
T536_MCU_TIMER(timer1, 0x864);
T536_MCU_TIMER(timer2, 0x868);
T536_MCU_TIMER(timer3, 0x870);
static SUNXI_CCU_GATE_FW(bus_mcu_timer_clk, "bus-mcu-timer", "hosc",
			 0x870, BIT(0), 0);

static const struct clk_parent_data de_g2d_parents[] = {
	{ .hw = &pll_periph0_600M_clk.hw },
	{ .hw = &pll_periph0_400M_clk.hw },
};

static SUNXI_CCU_M_DATA_WITH_MUX_GATE(de_clk, "de", de_g2d_parents, 0xa00,
				       0, 5,	/* M */
				       24, 1,	/* mux */
				       BIT(31),	/* gate */
				       0);
static SUNXI_CCU_GATE_FW(bus_de_clk, "bus-de", "hosc", 0xa04, BIT(0), 0);

static SUNXI_CCU_M_DATA_WITH_MUX_GATE(g2d_clk, "g2d", de_g2d_parents, 0xa40,
				       0, 5,	/* M */
				       24, 1,	/* mux */
				       BIT(31),	/* gate */
				       0);
static SUNXI_CCU_GATE_FW(bus_g2d_clk, "bus-g2d", "hosc", 0xa44, BIT(0), 0);

static const struct clk_parent_data mmc01_parents[] = {
	{ .fw_name = "hosc" },
	{ .hw = &pll_periph0_400M_clk.hw },
	{ .hw = &pll_periph0_300M_clk.hw },
	{ .hw = &pll_periph1_400M_clk.hw },
	{ .hw = &pll_periph1_300M_clk.hw },
};

static const struct clk_parent_data mmc2_parents[] = {
	{ .fw_name = "hosc" },
	{ .hw = &pll_periph0_800M_clk.common.hw },
	{ .hw = &pll_periph0_600M_clk.hw },
	{ .hw = &pll_periph1_800M_clk.common.hw },
	{ .hw = &pll_periph1_600M_clk.hw },
};

#define T536_MMC(_name, _reg, _bus_reg, _parents)		\
static SUNXI_CCU_M_DATA_WITH_MUX_GATE(_name##_clk, #_name,	\
				      _parents, _reg,		\
				      0, 5, /* M */		\
				      24, 3, /* mux */		\
				      BIT(31),			\
				      0);			\
static SUNXI_CCU_GATE_FW(bus_##_name##_clk, "bus-" #_name,	\
			 "hosc", _bus_reg, BIT(0), 0)

T536_MMC(mmc0, 0xd00, 0xd0c, mmc01_parents);
T536_MMC(mmc1, 0xd10, 0xd1c, mmc01_parents);
T536_MMC(mmc2, 0xd20, 0xd2c, mmc2_parents);

#define T536_BUS_UART(_name, _reg)				\
static SUNXI_CCU_GATE_HWS(bus_##_name##_clk, "bus-" #_name,	\
			  apb_uart_hws, _reg,			\
			  BIT(0), 0)

T536_BUS_UART(uart0,  0xe00);
T536_BUS_UART(uart1,  0xe04);
T536_BUS_UART(uart2,  0xe08);
T536_BUS_UART(uart3,  0xe0c);
T536_BUS_UART(uart4,  0xe10);
T536_BUS_UART(uart5,  0xe14);
T536_BUS_UART(uart6,  0xe18);
T536_BUS_UART(uart7,  0xe20);
T536_BUS_UART(uart8,  0xe24);
T536_BUS_UART(uart9,  0xe28);
T536_BUS_UART(uart10, 0xe2c);
T536_BUS_UART(uart11, 0xe30);
T536_BUS_UART(uart12, 0xe34);
T536_BUS_UART(uart13, 0xe38);
T536_BUS_UART(uart14, 0xe3c);

#define T536_BUS_I2C(_name, _reg)				\
static SUNXI_CCU_GATE_HWS(bus_##_name##_clk, "bus-" #_name,	\
			  apb1_hws, _reg, BIT(0), 0)

T536_BUS_I2C(i2c0, 0xe80);
T536_BUS_I2C(i2c1, 0xe84);
T536_BUS_I2C(i2c2, 0xe88);
T536_BUS_I2C(i2c3, 0xe8c);
T536_BUS_I2C(i2c4, 0xe90);
T536_BUS_I2C(i2c5, 0xe94);
T536_BUS_I2C(i2c6, 0xe98);

static const struct clk_parent_data spi_parents[] = {
	{ .fw_name = "hosc" },
	{ .hw = &pll_periph0_480M_clk.common.hw },
	{ .hw = &pll_periph0_300M_clk.hw },
	{ .hw = &pll_periph0_200M_clk.hw },
	{ .hw = &pll_periph1_480M_clk.common.hw },
	{ .hw = &pll_periph1_300M_clk.hw },
	{ .hw = &pll_periph1_200M_clk.hw },
};

static const struct clk_parent_data spif_parents[] = {
	{ .fw_name = "hosc" },
	{ .hw = &pll_periph0_480M_clk.common.hw },
	{ .hw = &pll_periph0_400M_clk.hw },
	{ .hw = &pll_periph0_300M_clk.hw },
	{ .hw = &pll_periph1_480M_clk.common.hw },
	{ .hw = &pll_periph1_400M_clk.hw },
	{ .hw = &pll_periph1_300M_clk.hw },
};

#define T536_SPI(_name, _reg, _bus_reg, _parent)			\
static SUNXI_CCU_DUALDIV_MUX_GATE(_name##_clk, #_name,			\
				  _parent, _reg,			\
				  0, 5,		/* M */			\
				  8, 5,		/* P */			\
				  24, 3,	/* mux */		\
				  BIT(31),	/* gate */		\
				  0);					\
static SUNXI_CCU_GATE_FW(bus_##_name##_clk, "bus-" #_name,		\
			 "hosc", _bus_reg, BIT(0), 0)

T536_SPI(spi0, 0xf00, 0xf04, spi_parents);
T536_SPI(spi1, 0xf08, 0xf0c, spi_parents);
T536_SPI(spi2, 0xf10, 0xf14, spi_parents);
T536_SPI(spif, 0xf18, 0xf1c, spif_parents);
T536_SPI(spi3, 0xf20, 0xf24, spi_parents);
T536_SPI(spi4, 0xf28, 0xf2c, spi_parents);

#define T536_CAN(_name, _reg, _bus_reg)					\
static SUNXI_CCU_M_HWS_WITH_GATE(_name##_clk, #_name,			\
				 pll_periph0_400M_hws, _reg,		\
				 0, 5, /* M */				\
				 BIT(31), 0);				\
static SUNXI_CCU_GATE_FW(bus_##_name##_clk, "bus-" #_name,		\
			 "hosc", _bus_reg, BIT(0), 0)

T536_CAN(can0, 0xf80, 0xf84);
T536_CAN(can1, 0xf88, 0xf8c);
T536_CAN(can2, 0xf90, 0xf94);
T536_CAN(can3, 0xf98, 0xf9c);

static const struct clk_parent_data gpadc_parents[] = {
	{ .fw_name = "hosc" },
	/* FIXME: the datasheet say it should be CLK48M,
	 * but i can not find such a clock.
	 */
	{ .fw_name = "hosc" },
	{ .hw = &pll_periph0_480M_clk.common.hw },
};

#define T536_GPADC(_name, _reg, _bus_reg)			\
static SUNXI_CCU_M_DATA_WITH_MUX_GATE(_name##_clk, #_name,	\
				      gpadc_parents, _reg,	\
				      0, 5, /* M */		\
				      24, 3, /* mux */		\
				      BIT(31),			\
				      0);			\
static SUNXI_CCU_GATE_FW(bus_##_name##_clk, "bus-" #_name,	\
			 "hosc", _bus_reg, BIT(0), 0)

T536_GPADC(gpadc0, 0xfc0, 0xfc4);
T536_GPADC(gpadc1, 0xfc8, 0xfcc);
T536_GPADC(gpadc2, 0xfd0, 0xfd4);
T536_GPADC(gpadc3, 0xfd8, 0xfdc);

static SUNXI_CCU_GATE_FW(bus_ths_clk, "bus-ths", "hosc", 0xfe4, BIT(0), 0);

/*
 * Contains all clocks that are controlled by a hardware register. They
 * have a (sunxi) .common member, which needs to be initialised by the common
 * sunxi CCU code, to be filled with the MMIO base address and the shared lock.
 */
static struct ccu_common *sun55i_t536_ccu_clks[] = {
	&pll_ddr_clk.common,
	&pll_periph0_4x_clk.common,
	&pll_periph0_2x_clk.common,
	&pll_periph0_800M_clk.common,
	&pll_periph0_480M_clk.common,
	&pll_periph1_4x_clk.common,
	&pll_periph1_2x_clk.common,
	&pll_periph1_800M_clk.common,
	&pll_periph1_480M_clk.common,
	&pll_video0_8x_clk.common,
	&pll_video0_4x_clk.common,
	&pll_video0_1x_clk.common,
	&pll_video1_8x_clk.common,
	&pll_video1_4x_clk.common,
	&pll_video1_3x_clk.common,
	&pll_ve_clk.common,
	&pll_npu_clk.common,
	&ahb_clk.common,
	&apb0_clk.common,
	&apb1_clk.common,
	&apb_uart_clk.common,
	&gic_clk.common,
	&its0_aclk.common,
	&its0_hclk.common,
	&mbus_clk.common,
	&iommu_clk.common,
	&mbus_can_clk.common,
	&mbus_gmac1_clk.common,
	&mbus_gmac0_clk.common,
	&mbus_isp_clk.common,
	&mbus_csi_clk.common,
	&mbus_nand0_clk.common,
	&mbus_dma1_clk.common,
	&mbus_ce_clk.common,
	&mbus_ve_clk.common,
	&mbus_dma0_clk.common,
	&mbus_dmac1_clk.common,
	&mbus_dmac0_clk.common,
	&mbus_npu_clk.common,
	&mbus_vo_sys_clk.common,
	&mbus_nand_sw_clk.common,
	&mbus_mcu_clk.common,
	&mbus_vid_in_clk.common,
	&mbus_can_sw_clk.common,
	&mbus_ce_sw_clk.common,
	&mbus_ve_sw_clk.common,
	&dma0_clk.common,
	&dma1_clk.common,
	&spinlock_clk.common,
	&msgbox_cpux_clk.common,
	&msgbox_core0_clk.common,
	&msgbox_core1_clk.common,
	&msgbox_core2_clk.common,
	&msgbox_core3_clk.common,
	&msgbox_mcu_clk.common,
	&pwm0_clk.common,
	&pwm1_clk.common,
	&pwm2_clk.common,
	&timer0_clk.common,
	&timer1_clk.common,
	&timer2_clk.common,
	&timer3_clk.common,
	&timer4_clk.common,
	&timer5_clk.common,
	&timer6_clk.common,
	&timer7_clk.common,
	&bus_timer_clk.common,
	&mcu_timer0_clk.common,
	&mcu_timer1_clk.common,
	&mcu_timer2_clk.common,
	&mcu_timer3_clk.common,
	&bus_mcu_timer_clk.common,
	&de_clk.common,
	&bus_de_clk.common,
	&g2d_clk.common,
	&bus_g2d_clk.common,
	&mmc0_clk.common,
	&mmc1_clk.common,
	&mmc2_clk.common,
	&bus_mmc0_clk.common,
	&bus_mmc1_clk.common,
	&bus_mmc2_clk.common,
	&bus_uart0_clk.common,
	&bus_uart1_clk.common,
	&bus_uart2_clk.common,
	&bus_uart3_clk.common,
	&bus_uart4_clk.common,
	&bus_uart5_clk.common,
	&bus_uart6_clk.common,
	&bus_uart7_clk.common,
	&bus_uart8_clk.common,
	&bus_uart9_clk.common,
	&bus_uart10_clk.common,
	&bus_uart11_clk.common,
	&bus_uart12_clk.common,
	&bus_uart13_clk.common,
	&bus_uart14_clk.common,
	&bus_i2c0_clk.common,
	&bus_i2c1_clk.common,
	&bus_i2c2_clk.common,
	&bus_i2c3_clk.common,
	&bus_i2c4_clk.common,
	&bus_i2c5_clk.common,
	&bus_i2c6_clk.common,
	&spi0_clk.common,
	&spi1_clk.common,
	&spi2_clk.common,
	&spi3_clk.common,
	&spi4_clk.common,
	&spif_clk.common,
	&bus_spi0_clk.common,
	&bus_spi1_clk.common,
	&bus_spi2_clk.common,
	&bus_spi3_clk.common,
	&bus_spi4_clk.common,
	&bus_spif_clk.common,
	&can0_clk.common,
	&can1_clk.common,
	&can2_clk.common,
	&can3_clk.common,
	&bus_can0_clk.common,
	&bus_can1_clk.common,
	&bus_can2_clk.common,
	&bus_can3_clk.common,
	&gpadc0_clk.common,
	&gpadc1_clk.common,
	&gpadc2_clk.common,
	&gpadc3_clk.common,
	&bus_gpadc0_clk.common,
	&bus_gpadc1_clk.common,
	&bus_gpadc2_clk.common,
	&bus_gpadc3_clk.common,
	&bus_ths_clk.common,
};

static struct clk_hw_onecell_data sun55i_t536_hw_clks = {
	.hws	= {
		[CLK_PLL_DDR]		= &pll_ddr_clk.common.hw,
		[CLK_PLL_PERIPH0_4X]	= &pll_periph0_4x_clk.common.hw,
		[CLK_PLL_PERIPH0_2X]	= &pll_periph0_2x_clk.common.hw,
		[CLK_PLL_PERIPH0_800M]	= &pll_periph0_800M_clk.common.hw,
		[CLK_PLL_PERIPH0_480M]	= &pll_periph0_480M_clk.common.hw,
		[CLK_PLL_PERIPH0_600M]	= &pll_periph0_600M_clk.hw,
		[CLK_PLL_PERIPH0_400M]	= &pll_periph0_400M_clk.hw,
		[CLK_PLL_PERIPH0_300M]	= &pll_periph0_300M_clk.hw,
		[CLK_PLL_PERIPH0_200M]	= &pll_periph0_200M_clk.hw,
		[CLK_PLL_PERIPH0_160M]	= &pll_periph0_160M_clk.hw,
		[CLK_PLL_PERIPH0_150M]	= &pll_periph0_150M_clk.hw,
		[CLK_PLL_PERIPH1_4X]	= &pll_periph1_4x_clk.common.hw,
		[CLK_PLL_PERIPH1_2X]	= &pll_periph1_2x_clk.common.hw,
		[CLK_PLL_PERIPH1_800M]	= &pll_periph1_800M_clk.common.hw,
		[CLK_PLL_PERIPH1_480M]	= &pll_periph1_480M_clk.common.hw,
		[CLK_PLL_PERIPH1_600M]	= &pll_periph1_600M_clk.hw,
		[CLK_PLL_PERIPH1_400M]	= &pll_periph1_400M_clk.hw,
		[CLK_PLL_PERIPH1_300M]	= &pll_periph1_300M_clk.hw,
		[CLK_PLL_PERIPH1_200M]	= &pll_periph1_200M_clk.hw,
		[CLK_PLL_PERIPH1_160M]	= &pll_periph1_160M_clk.hw,
		[CLK_PLL_PERIPH1_150M]	= &pll_periph1_150M_clk.hw,
		[CLK_PLL_VIDEO0_8X]	= &pll_video0_8x_clk.common.hw,
		[CLK_PLL_VIDEO0_4X]	= &pll_video0_4x_clk.common.hw,
		[CLK_PLL_VIDEO0_1X]	= &pll_video0_1x_clk.common.hw,
		[CLK_PLL_VIDEO1_8X]	= &pll_video1_8x_clk.common.hw,
		[CLK_PLL_VIDEO1_4X]	= &pll_video1_4x_clk.common.hw,
		[CLK_PLL_VIDEO1_3X]	= &pll_video1_3x_clk.common.hw,
		[CLK_PLL_VE]		= &pll_ve_clk.common.hw,
		[CLK_PLL_NPU_4X]	= &pll_npu_clk.common.hw,
		[CLK_AHB]		= &ahb_clk.common.hw,
		[CLK_APB0]		= &apb0_clk.common.hw,
		[CLK_APB1]		= &apb1_clk.common.hw,
		[CLK_APB_UART]		= &apb_uart_clk.common.hw,
		[CLK_GIC]		= &gic_clk.common.hw,
		[CLK_ITS0_ACLK]		= &its0_aclk.common.hw,
		[CLK_ITS0_HCLK]		= &its0_hclk.common.hw,
		[CLK_MBUS]		= &mbus_clk.common.hw,
		[CLK_IOMMU]		= &iommu_clk.common.hw,
		[CLK_MBUS_CAN_GATE]	= &mbus_can_clk.common.hw,
		[CLK_MBUS_GMAC1_GATE]	= &mbus_gmac1_clk.common.hw,
		[CLK_MBUS_GMAC0_GATE]	= &mbus_gmac0_clk.common.hw,
		[CLK_MBUS_ISP_GATE]	= &mbus_isp_clk.common.hw,
		[CLK_MBUS_CSI_GATE]	= &mbus_csi_clk.common.hw,
		[CLK_MBUS_NAND_GATE]	= &mbus_nand0_clk.common.hw,
		[CLK_MBUS_DMA1_GATE]	= &mbus_dma1_clk.common.hw,
		[CLK_MBUS_CE_GATE]	= &mbus_ce_clk.common.hw,
		[CLK_MBUS_VE_GATE]	= &mbus_ve_clk.common.hw,
		[CLK_MBUS_DMA0_GATE]	= &mbus_dma0_clk.common.hw,
		[CLK_MBUS_DMAC1_GATE]	= &mbus_dmac1_clk.common.hw,
		[CLK_MBUS_DMAC0_GATE]	= &mbus_dmac0_clk.common.hw,
		[CLK_MBUS_NPU_GATE]	= &mbus_npu_clk.common.hw,
		[CLK_MBUS_VO_SYS_GATE]	= &mbus_vo_sys_clk.common.hw,
		[CLK_MBUS_NAND_SW_GATE]	= &mbus_nand_sw_clk.common.hw,
		[CLK_MBUS_MCU_GATE]	= &mbus_mcu_clk.common.hw,
		[CLK_MBUS_VID_IN_GATE]	= &mbus_vid_in_clk.common.hw,
		[CLK_MBUS_CAN_SW_GATE]	= &mbus_can_sw_clk.common.hw,
		[CLK_MBUS_CE_SW_GATE]	= &mbus_ce_sw_clk.common.hw,
		[CLK_MBUS_VE_SW_GATE]	= &mbus_ve_sw_clk.common.hw,
		[CLK_DMA1]		= &dma1_clk.common.hw,
		[CLK_DMA0]		= &dma0_clk.common.hw,
		[CLK_SPINLOCK]		= &spinlock_clk.common.hw,
		[CLK_MSGBOX0]		= &msgbox_cpux_clk.common.hw,
		[CLK_MSGBOX_CORE0]	= &msgbox_core0_clk.common.hw,
		[CLK_MSGBOX_CORE1]	= &msgbox_core1_clk.common.hw,
		[CLK_MSGBOX_CORE2]	= &msgbox_core2_clk.common.hw,
		[CLK_MSGBOX_CORE3]	= &msgbox_core3_clk.common.hw,
		[CLK_MSGBOX_RV]		= &msgbox_mcu_clk.common.hw,
		[CLK_PWM0]		= &pwm0_clk.common.hw,
		[CLK_PWM1]		= &pwm1_clk.common.hw,
		[CLK_PWM2]		= &pwm2_clk.common.hw,
		[CLK_TIMER0]		= &timer0_clk.common.hw,
		[CLK_TIMER1]		= &timer1_clk.common.hw,
		[CLK_TIMER2]		= &timer2_clk.common.hw,
		[CLK_TIMER3]		= &timer3_clk.common.hw,
		[CLK_TIMER4]		= &timer4_clk.common.hw,
		[CLK_TIMER5]		= &timer5_clk.common.hw,
		[CLK_TIMER6]		= &timer6_clk.common.hw,
		[CLK_TIMER7]		= &timer7_clk.common.hw,
		[CLK_BUS_TIMER]		= &bus_timer_clk.common.hw,
		[CLK_TIMER0_RV]		= &mcu_timer0_clk.common.hw,
		[CLK_TIMER1_RV]		= &mcu_timer1_clk.common.hw,
		[CLK_TIMER2_RV]		= &mcu_timer2_clk.common.hw,
		[CLK_TIMER3_RV]		= &mcu_timer3_clk.common.hw,
		[CLK_BUS_TIMER_RV]	= &bus_mcu_timer_clk.common.hw,
		[CLK_DE]		= &de_clk.common.hw,
		[CLK_BUS_DE]		= &bus_de_clk.common.hw,
		[CLK_G2D]		= &g2d_clk.common.hw,
		[CLK_BUS_G2D]		= &bus_g2d_clk.common.hw,
		[CLK_MMC0]		= &mmc0_clk.common.hw,
		[CLK_MMC1]		= &mmc1_clk.common.hw,
		[CLK_MMC2]		= &mmc2_clk.common.hw,
		[CLK_BUS_MMC0]		= &bus_mmc0_clk.common.hw,
		[CLK_BUS_MMC1]		= &bus_mmc1_clk.common.hw,
		[CLK_BUS_MMC2]		= &bus_mmc2_clk.common.hw,
		[CLK_BUS_UART0]		= &bus_uart0_clk.common.hw,
		[CLK_BUS_UART1]		= &bus_uart1_clk.common.hw,
		[CLK_BUS_UART2]		= &bus_uart2_clk.common.hw,
		[CLK_BUS_UART3]		= &bus_uart3_clk.common.hw,
		[CLK_BUS_UART4]		= &bus_uart4_clk.common.hw,
		[CLK_BUS_UART5]		= &bus_uart5_clk.common.hw,
		[CLK_BUS_UART6]		= &bus_uart6_clk.common.hw,
		[CLK_BUS_UART7]		= &bus_uart7_clk.common.hw,
		[CLK_BUS_UART8]		= &bus_uart8_clk.common.hw,
		[CLK_BUS_UART9]		= &bus_uart9_clk.common.hw,
		[CLK_BUS_UART10]	= &bus_uart10_clk.common.hw,
		[CLK_BUS_UART11]	= &bus_uart11_clk.common.hw,
		[CLK_BUS_UART12]	= &bus_uart12_clk.common.hw,
		[CLK_BUS_UART13]	= &bus_uart13_clk.common.hw,
		[CLK_BUS_UART14]	= &bus_uart14_clk.common.hw,
		[CLK_I2C0]		= &bus_i2c0_clk.common.hw,
		[CLK_I2C1]		= &bus_i2c1_clk.common.hw,
		[CLK_I2C2]		= &bus_i2c2_clk.common.hw,
		[CLK_I2C3]		= &bus_i2c3_clk.common.hw,
		[CLK_I2C4]		= &bus_i2c4_clk.common.hw,
		[CLK_I2C5]		= &bus_i2c5_clk.common.hw,
		[CLK_SPI0]		= &spi0_clk.common.hw,
		[CLK_SPI1]		= &spi1_clk.common.hw,
		[CLK_SPI2]		= &spi2_clk.common.hw,
		[CLK_SPI3]		= &spi3_clk.common.hw,
		[CLK_SPI4]		= &spi4_clk.common.hw,
		[CLK_SPIF]		= &spif_clk.common.hw,
		[CLK_BUS_SPI0]		= &bus_spi0_clk.common.hw,
		[CLK_BUS_SPI1]		= &bus_spi1_clk.common.hw,
		[CLK_BUS_SPI2]		= &bus_spi2_clk.common.hw,
		[CLK_BUS_SPI3]		= &bus_spi3_clk.common.hw,
		[CLK_BUS_SPI4]		= &bus_spi4_clk.common.hw,
		[CLK_BUS_SPIF]		= &bus_spif_clk.common.hw,
		[CLK_CAN0]		= &can0_clk.common.hw,
		[CLK_CAN1]		= &can1_clk.common.hw,
		[CLK_CAN2]		= &can2_clk.common.hw,
		[CLK_CAN3]		= &can3_clk.common.hw,
		[CLK_BUS_CAN0]		= &bus_can0_clk.common.hw,
		[CLK_BUS_CAN1]		= &bus_can1_clk.common.hw,
		[CLK_BUS_CAN2]		= &bus_can2_clk.common.hw,
		[CLK_BUS_CAN3]		= &bus_can3_clk.common.hw,
		[CLK_GPADC0]		= &gpadc0_clk.common.hw,
		[CLK_GPADC1]		= &gpadc1_clk.common.hw,
		[CLK_GPADC2]		= &gpadc2_clk.common.hw,
		[CLK_GPADC3]		= &gpadc3_clk.common.hw,
		[CLK_BUS_GPADC0]	= &bus_gpadc0_clk.common.hw,
		[CLK_BUS_GPADC1]	= &bus_gpadc1_clk.common.hw,
		[CLK_BUS_GPADC2]	= &bus_gpadc2_clk.common.hw,
		[CLK_BUS_GPADC3]	= &bus_gpadc3_clk.common.hw,
		[CLK_THS]		= &bus_ths_clk.common.hw,
	},
	.num	= CLK_BUS_GPADC3 + 1,
};

static struct ccu_reset_map sun55i_t536_ccu_resets[] = {
	[RST_BUS_ITS0]			= { 0x0574, BIT(16) },
	[RST_BUS_NSI]			= { 0x0580, BIT(30) },
	[RST_BUS_NSI_CFG]		= { 0x0584, BIT(16) },
	[RST_BUS_DMA0]			= { 0x0704, BIT(16) },
	[RST_BUS_DMA1]			= { 0x070c, BIT(16) },
	[RST_BUS_SPINLOCK]		= { 0x0724, BIT(16) },
	[RST_BUS_MSGBOX0]		= { 0x0744, BIT(16) },
	[RST_BUS_MSGBOX_CORE0]		= { 0x074c, BIT(16) },
	[RST_BUS_MSGBOX_CORE1]		= { 0x0754, BIT(16) },
	[RST_BUS_MSGBOX_CORE2]		= { 0x075c, BIT(16) },
	[RST_BUS_MSGBOX_CORE3]		= { 0x0764, BIT(16) },
	[RST_BUS_MSGBOX_RV]		= { 0x076c, BIT(16) },
	[RST_BUS_PWM0]			= { 0x0784, BIT(16) },
	[RST_BUS_PWM1]			= { 0x078c, BIT(16) },
	[RST_BUS_PWM2]			= { 0x0794, BIT(16) },
	[RST_BUS_DBGSY]			= { 0x07a4, BIT(16) },
	[RST_BUS_SYSDAP]		= { 0x07ac, BIT(16) },
	[RST_BUS_TIME]			= { 0x0850, BIT(16) },
	[RST_BUS_TIMER_RV]		= { 0x0870, BIT(16) },
	[RST_BUS_DE0]			= { 0x0a04, BIT(16) },
	[RST_BUS_G2D]			= { 0x0a44, BIT(16) },
	[RST_BUS_DE_SY]			= { 0x0a74, BIT(16) },
	[RST_BUS_VE]			= { 0x0a8c, BIT(16) },
	[RST_BUS_CE_SY]			= { 0x0ac4, BIT(17) },
	[RST_BUS_CE]			= { 0x0ac4, BIT(16) },
	[RST_BUS_NPU_TZMA_AHB]		= { 0x0b04, BIT(21) },
	[RST_BUS_NPU_TZMA_APB]		= { 0x0b04, BIT(20) },
	[RST_BUS_NPU_GLB]		= { 0x0b04, BIT(19) },
	[RST_BUS_NPU_AHB]		= { 0x0b04, BIT(18) },
	[RST_BUS_NPU_AXI]		= { 0x0b04, BIT(17) },
	[RST_BUS_NPU_CORE]		= { 0x0b04, BIT(16) },
	[RST_BUS_RV_SY]			= { 0x0b94, BIT(17) },
	[RST_BUS_RV_CORE]		= { 0x0b94, BIT(16) },
	[RST_BUS_RV_CFG]		= { 0x0b9c, BIT(16) },
	[RST_BUS_DRAM]			= { 0x0c0c, BIT(16) },
	[RST_BUS_NAND0]			= { 0x0c8c, BIT(16) },
	[RST_BUS_SMHC0]			= { 0x0d0c, BIT(16) },
	[RST_BUS_SMHC1]			= { 0x0d1c, BIT(16) },
	[RST_BUS_SMHC2]			= { 0x0d2c, BIT(16) },
	[RST_BUS_UART0]			= { 0x0e00, BIT(16) },
	[RST_BUS_UART1]			= { 0x0e04, BIT(16) },
	[RST_BUS_UART2]			= { 0x0e08, BIT(16) },
	[RST_BUS_UART3]			= { 0x0e0c, BIT(16) },
	[RST_BUS_UART4]			= { 0x0e10, BIT(16) },
	[RST_BUS_UART5]			= { 0x0e14, BIT(16) },
	[RST_BUS_UART6]			= { 0x0e18, BIT(16) },
	[RST_BUS_UART7]			= { 0x0e20, BIT(16) },
	[RST_BUS_UART8]			= { 0x0e24, BIT(16) },
	[RST_BUS_UART9]			= { 0x0e28, BIT(16) },
	[RST_BUS_UART10]		= { 0x0e2c, BIT(16) },
	[RST_BUS_UART11]		= { 0x0e30, BIT(16) },
	[RST_BUS_UART12]		= { 0x0e34, BIT(16) },
	[RST_BUS_UART13]		= { 0x0e38, BIT(16) },
	[RST_BUS_UART14]		= { 0x0e3c, BIT(16) },
	[RST_BUS_I2C0]			= { 0x0e80, BIT(16) },
	[RST_BUS_I2C1]			= { 0x0e84, BIT(16) },
	[RST_BUS_I2C2]			= { 0x0e88, BIT(16) },
	[RST_BUS_I2C3]			= { 0x0e8c, BIT(16) },
	[RST_BUS_I2C4]			= { 0x0e90, BIT(16) },
	[RST_BUS_I2C5]			= { 0x0e94, BIT(16) },
	[RST_BUS_I2C6]			= { 0x0e98, BIT(16) },
	[RST_BUS_SPI0]			= { 0x0f04, BIT(16) },
	[RST_BUS_SPI1]			= { 0x0f0c, BIT(16) },
	[RST_BUS_SPI2]			= { 0x0f14, BIT(16) },
	[RST_BUS_SPIF]			= { 0x0f1c, BIT(16) },
	[RST_BUS_SPI3]			= { 0x0f24, BIT(16) },
	[RST_BUS_SPI4]			= { 0x0f2c, BIT(16) },
	[RST_BUS_CAN0]			= { 0x0f84, BIT(16) },
	[RST_BUS_CAN1]			= { 0x0f8c, BIT(16) },
	[RST_BUS_CAN2]			= { 0x0f94, BIT(16) },
	[RST_BUS_CAN3]			= { 0x0f9c, BIT(16) },
	[RST_BUS_GPADC0]		= { 0x0fc4, BIT(16) },
	[RST_BUS_GPADC1]		= { 0x0fcc, BIT(16) },
	[RST_BUS_GPADC2]		= { 0x0fd4, BIT(16) },
	[RST_BUS_GPADC3]		= { 0x0fdc, BIT(16) },
	[RST_BUS_TH]			= { 0x0fe4, BIT(16) },
	[RST_BUS_IRRX0]			= { 0x1004, BIT(16) },
	[RST_BUS_IRTX]			= { 0x100c, BIT(16) },
	[RST_BUS_LRADC]			= { 0x1024, BIT(16) },
	[RST_BUS_TPADC]			= { 0x1034, BIT(16) },
	[RST_BUS_LBC]			= { 0x104c, BIT(16) },
	[RST_BUS_IRRX1]			= { 0x1104, BIT(16) },
	[RST_BUS_IRRX2]			= { 0x110c, BIT(16) },
	[RST_BUS_IRRX3]			= { 0x1114, BIT(16) },
	[RST_BUS_I2SPCM0]		= { 0x120c, BIT(16) },
	[RST_BUS_I2SPCM1]		= { 0x121c, BIT(16) },
	[RST_BUS_I2SPCM2]		= { 0x122c, BIT(16) },
	[RST_BUS_I2SPCM3]		= { 0x123c, BIT(16) },
	[RST_BUS_OWA]			= { 0x128c, BIT(16) },
	[RST_BUS_DMIC]			= { 0x12cc, BIT(16) },
	[RST_BUS_AUDIO_CODEC]		= { 0x12ec, BIT(16) },
	[RST_USB_PHY0_RSTN]		= { 0x1300, BIT(30) },
	[RST_USB_20_0_DEVICE]		= { 0x1304, BIT(24) },
	[RST_USB_20_0_HOST_EHCI]	= { 0x1304, BIT(20) },
	[RST_USB_20_0_HOST_OHCI]	= { 0x1304, BIT(16) },
	[RST_USB_PHY1_RSTN]		= { 0x1308, BIT(30) },
	[RST_USB_20_1_HOST_EHCI]	= { 0x130c, BIT(20) },
	[RST_USB_20_1_HOST_OHCI]	= { 0x130c, BIT(16) },
	[RST_USB_30]			= { 0x135c, BIT(16) },
	[RST_BUS_PCIE]			= { 0x138c, BIT(17) },
	[RST_BUS_PCIE_PWRUP]		= { 0x138c, BIT(16) },
	[RST_BUS_SERDES_NOPPU]		= { 0x13cc, BIT(17) },
	[RST_BUS_SERDE]			= { 0x13cc, BIT(16) },
	[RST_BUS_GMAC0_AXI]		= { 0x140c, BIT(17) },
	[RST_BUS_GMAC0]			= { 0x140c, BIT(16) },
	[RST_BUS_GMAC1_AXI]		= { 0x141c, BIT(17) },
	[RST_BUS_GMAC1]			= { 0x141c, BIT(16) },
	[RST_BUS_VO0_TCONLCD0]		= { 0x1504, BIT(16) },
	[RST_BUS_LVDS0]			= { 0x1544, BIT(16) },
	[RST_BUS_DSI0]			= { 0x1584, BIT(16) },
	[RST_BUS_DP]			= { 0x16c4, BIT(16) },
	[RST_BUS_VIDEO_OUT0]		= { 0x16e4, BIT(16) },
	[RST_BUS_LEDC]			= { 0x1704, BIT(16) },
	[RST_BUS_CSI]			= { 0x1844, BIT(16) },
	[RST_BUS_ISP]			= { 0x1864, BIT(16) },
};

static const struct sunxi_ccu_desc sun55i_t536_ccu_desc = {
	.ccu_clks	= sun55i_t536_ccu_clks,
	.num_ccu_clks	= ARRAY_SIZE(sun55i_t536_ccu_clks),

	.hw_clks	= &sun55i_t536_hw_clks,

	.resets		= sun55i_t536_ccu_resets,
	.num_resets	= ARRAY_SIZE(sun55i_t536_ccu_resets),
};

static const u32 pll_regs[] = {
	SUN55I_T536_PLL_PERIPH0_REG,
	SUN55I_T536_PLL_PERIPH1_REG,
	SUN55I_T536_PLL_VIDEO0_REG,
	SUN55I_T536_PLL_VIDEO1_REG,
	SUN55I_T536_PLL_VE_REG,
	SUN55I_T536_PLL_NPU_REG,
};

static int sun55i_t536_ccu_probe(struct platform_device *pdev)
{
	void __iomem *reg;
	u32 val;
	int i, ret;

	reg = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(reg))
		return PTR_ERR(reg);

	/*
	 * The PLL clock code does not model all bits, for instance it does
	 * not support a separate enable and gate bit. We present the
	 * gate bit(27) as the enable bit, but then have to set the
	 * PLL Enable, LDO Enable, and Lock Enable bits on all PLLs here.
	 */
	for (i = 0; i < ARRAY_SIZE(pll_regs); i++) {
		val = readl(reg + pll_regs[i]);
		val |= BIT(31) | BIT(30) | BIT(29);
		writel(val, reg + pll_regs[i]);
	}

	ret = devm_sunxi_ccu_probe(&pdev->dev, reg, &sun55i_t536_ccu_desc);
	if (ret)
		return ret;

	return 0;
}

static const struct of_device_id sun55i_t536_ccu_ids[] = {
	{ .compatible = "allwinner,sun55i-t536-ccu" },
	{ }
};

static struct platform_driver sun55i_t536_ccu_driver = {
	.probe	= sun55i_t536_ccu_probe,
	.driver	= {
		.name			= "sun55i-t536-ccu",
		.suppress_bind_attrs	= true,
		.of_match_table		= sun55i_t536_ccu_ids,
	},
};
module_platform_driver(sun55i_t536_ccu_driver);

MODULE_IMPORT_NS("SUNXI_CCU");
MODULE_DESCRIPTION("Support for the Allwinner T536 CCU");
MODULE_LICENSE("GPL");
