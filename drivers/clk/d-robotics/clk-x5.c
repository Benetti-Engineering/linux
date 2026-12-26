// SPDX-License-Identifier: GPL-2.0-only
/*
 * D-Robotics X5 clock driver
 *
 * The SoC has three clock and reset modules (CRM), for the always-on, DSP and
 * HPS (everything else) subsystems. They are built from the same blocks:
 *
 *  - PLLs with two outputs (P and R), programmed by the boot firmware
 *  - generators: a mux, two cascaded dividers and an enable bit in one register
 *  - plain gates
 */

#include <linux/auxiliary_bus.h>
#include <linux/bitfield.h>
#include <linux/clk-provider.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include <linux/soc/d-robotics/x5-noc.h>

#include <dt-bindings/clock/d-robotics,x5-crm.h>

/* PLL registers */
#define X5_PLL_CFG			0x0
#define X5_PLL_CFG_PREDIV		GENMASK(10, 6)
#define X5_PLL_FBDIV			0x4
#define X5_PLL_FBDIV_MINT		GENMASK(25, 16)
#define X5_PLL_FBDIV_FRAC		GENMASK(15, 0)
#define X5_PLL_POSTDIV			0x8
#define X5_PLL_POSTDIV_R_EN		BIT(23)
#define X5_PLL_POSTDIV_P_EN		BIT(22)
#define X5_PLL_POSTDIV_R_DIVVCO		GENMASK(21, 18)
#define X5_PLL_POSTDIV_R_DIV		GENMASK(17, 12)
#define X5_PLL_POSTDIV_P_DIVVCO		GENMASK(11, 8)
#define X5_PLL_POSTDIV_P_DIV		GENMASK(7, 2)

#define X5_PLL_MINT_OFFSET		16
#define X5_PLL_FRAC_BITS		16

/* Generator register */
#define X5_GEN_EN			BIT(28)
#define X5_GEN_MUX			GENMASK(26, 24)
#define X5_GEN_PREDIV			GENMASK(18, 16)
#define X5_GEN_POSTDIV			GENMASK(5, 0)

#define X5_GEN_PREDIV_MAX		8
#define X5_GEN_POSTDIV_MAX		64

/*
 * The generators of the I2S controllers have their parent selection outside
 * of their register, shared by the bit and master clock generators of one
 * controller. The same register selects the internal or the external bit
 * clock of each controller.
 */
#define X5_DSP_I2S_MUX			0x1c
#define X5_DSP_I2S_GEN_MUX(n)		GENMASK(2 * (n) + 1, 2 * (n))
#define X5_DSP_I2S_SCLK_EXT(n)		BIT(4 + (n))

#define X5_I2S_DIV_WIDTH		5

/* Gate registers */
#define X5_AON_GATE			0x00
#define X5_DSP_GATE			0x10
#define X5_TOP_GATE			0x50
#define X5_MIX_GATE			0x98
#define X5_HSIO_GATE			0xa0
#define X5_LSIO0_GATE			0xa8
#define X5_LSIO1_GATE			0xb0

/* Generator registers */
#define X5_SUBSYS_GEN(n)		(0x800 + (n) * 0x20)
#define X5_HPS_GEN(n)			(0x1000 + (n) * 0x20)

struct x5_crm {
	struct device *dev;
	void __iomem *base;
	struct regmap *noc;
	spinlock_t lock; /* protects the gate and generator registers */
	struct clk_hw_onecell_data *data;
};

/* External clock inputs are told from clock IDs by negative numbers */
enum x5_ext_parent {
	X5_EXT_OSC	= -1,
	X5_EXT_DSP_PLL	= -2,
};

struct x5_parent {
	s16 id;
	u8 sel;
};

struct x5_pll_desc {
	const char *name;
	u16 id;
	u16 offset;
	bool r_out;
};

struct x5_gen_desc {
	const char *name;
	const struct x5_parent *parents;
	unsigned long flags;
	u16 id;
	u16 offset;
	u16 noc_port;
	u32 mux_mask;
	u16 mux_offset;
	u8 num_parents;
	bool noc_nowait;
	bool read_only;
	bool cpu;
};

struct x5_div_desc {
	const char *name;
	u16 id;
	u16 parent;
	u16 offset;
};

struct x5_gate_desc {
	const char *name;
	unsigned long flags;
	u16 id;
	s16 parent;
	u16 offset;
	u16 noc_port;
	u8 bit;
};

struct x5_crm_desc {
	const struct x5_pll_desc *plls;
	const struct x5_gen_desc *gens;
	const struct x5_gate_desc *gates;
	const struct x5_div_desc *divs;
	const char *reset_name;
	unsigned int num_plls;
	unsigned int num_gens;
	unsigned int num_gates;
	unsigned int num_divs;
	unsigned int num_clks;
};

struct x5_pll {
	struct clk_hw hw;
	void __iomem *reg;
	bool r_out;
};

struct x5_gen {
	struct clk_hw hw;
	struct x5_crm *crm;
	const struct x5_gen_desc *desc;
};

struct x5_gate {
	struct clk_hw hw;
	struct x5_crm *crm;
	const struct x5_gate_desc *desc;
};

#define hw_to_x5_pll(_hw)	container_of(_hw, struct x5_pll, hw)
#define hw_to_x5_gen(_hw)	container_of(_hw, struct x5_gen, hw)
#define hw_to_x5_gate(_hw)	container_of(_hw, struct x5_gate, hw)

static void x5_crm_update_bits(struct x5_crm *crm, u16 offset, u32 mask, u32 val)
{
	u32 reg;

	guard(spinlock_irqsave)(&crm->lock);

	reg = readl(crm->base + offset);
	reg &= ~mask;
	reg |= val;
	writel(reg, crm->base + offset);
}

/*
 * The port of a bus master must not be connected to the NoC while the clock is
 * off: release it after the clock is enabled, idle it before it is disabled.
 */
static int x5_crm_enable(struct x5_crm *crm, u16 offset, u32 bit, u16 noc_port,
			 bool nowait)
{
	int ret;

	x5_crm_update_bits(crm, offset, bit, bit);

	if (!noc_port)
		return 0;

	if (nowait)
		ret = x5_noc_request(crm->noc, noc_port, false);
	else
		ret = x5_noc_set_idle(crm->noc, noc_port, false);

	if (ret)
		x5_crm_update_bits(crm, offset, bit, 0);

	return ret;
}

static void x5_crm_disable(struct x5_crm *crm, const char *name, u16 offset,
			   u32 bit, u16 noc_port, bool nowait)
{
	int ret = 0;

	if (noc_port && nowait)
		ret = x5_noc_request(crm->noc, noc_port, true);
	else if (noc_port)
		ret = x5_noc_set_idle(crm->noc, noc_port, true);

	if (ret) {
		/* Keep the master running if its transactions did not drain. */
		x5_noc_request(crm->noc, noc_port, false);
		dev_warn_ratelimited(crm->dev, "%s: NoC port is still busy\n", name);
		return;
	}

	x5_crm_update_bits(crm, offset, bit, 0);
}

static u32 x5_pll_divvco(u32 val)
{
	switch (val) {
	case 0x0:
		return 2;
	case 0x8:
		return 4;
	case 0xc:
		return 8;
	case 0xd:
		return 16;
	case 0xe:
		return 32;
	case 0xf:
		return 64;
	default:
		return 0;
	}
}

static int x5_pll_is_enabled(struct clk_hw *hw)
{
	struct x5_pll *pll = hw_to_x5_pll(hw);
	u32 en = pll->r_out ? X5_PLL_POSTDIV_R_EN : X5_PLL_POSTDIV_P_EN;

	return !!(readl(pll->reg + X5_PLL_POSTDIV) & en);
}

static unsigned long x5_pll_recalc_rate(struct clk_hw *hw,
					unsigned long parent_rate)
{
	struct x5_pll *pll = hw_to_x5_pll(hw);
	u32 cfg, fbdiv, postdiv, div, divvco;
	u64 rate;

	if (!x5_pll_is_enabled(hw))
		return 0;

	cfg = readl(pll->reg + X5_PLL_CFG);
	fbdiv = readl(pll->reg + X5_PLL_FBDIV);
	postdiv = readl(pll->reg + X5_PLL_POSTDIV);

	if (pll->r_out) {
		div = FIELD_GET(X5_PLL_POSTDIV_R_DIV, postdiv) + 1;
		divvco = x5_pll_divvco(FIELD_GET(X5_PLL_POSTDIV_R_DIVVCO, postdiv));
	} else {
		div = FIELD_GET(X5_PLL_POSTDIV_P_DIV, postdiv) + 1;
		divvco = x5_pll_divvco(FIELD_GET(X5_PLL_POSTDIV_P_DIVVCO, postdiv));
	}

	if (!divvco)
		return 0;

	div *= divvco * (FIELD_GET(X5_PLL_CFG_PREDIV, cfg) + 1);

	rate = (u64)parent_rate * FIELD_GET(X5_PLL_FBDIV_FRAC, fbdiv);
	rate >>= X5_PLL_FRAC_BITS;
	rate += (u64)parent_rate *
		(FIELD_GET(X5_PLL_FBDIV_MINT, fbdiv) + X5_PLL_MINT_OFFSET);

	return DIV_ROUND_CLOSEST_ULL(rate, div);
}

static const struct clk_ops x5_pll_ops = {
	.is_enabled = x5_pll_is_enabled,
	.recalc_rate = x5_pll_recalc_rate,
};

static u16 x5_gen_mux_offset(const struct x5_gen *gen)
{
	return gen->desc->mux_mask ? gen->desc->mux_offset : gen->desc->offset;
}

static u32 x5_gen_mux_mask(const struct x5_gen *gen)
{
	return gen->desc->mux_mask ?: X5_GEN_MUX;
}

static int x5_gen_enable(struct clk_hw *hw)
{
	const struct x5_gen *gen = hw_to_x5_gen(hw);

	return x5_crm_enable(gen->crm, gen->desc->offset, X5_GEN_EN,
			     gen->desc->noc_port, gen->desc->noc_nowait);
}

static void x5_gen_disable(struct clk_hw *hw)
{
	const struct x5_gen *gen = hw_to_x5_gen(hw);

	x5_crm_disable(gen->crm, gen->desc->name, gen->desc->offset, X5_GEN_EN,
		       gen->desc->noc_port, gen->desc->noc_nowait);
}

static int x5_gen_is_enabled(struct clk_hw *hw)
{
	const struct x5_gen *gen = hw_to_x5_gen(hw);

	return !!(readl(gen->crm->base + gen->desc->offset) & X5_GEN_EN);
}

static unsigned long x5_gen_recalc_rate(struct clk_hw *hw,
					unsigned long parent_rate)
{
	const struct x5_gen *gen = hw_to_x5_gen(hw);
	u32 val = readl(gen->crm->base + gen->desc->offset);

	return DIV_ROUND_CLOSEST(parent_rate,
				 (FIELD_GET(X5_GEN_PREDIV, val) + 1) *
				 (FIELD_GET(X5_GEN_POSTDIV, val) + 1));
}

/* Find the dividers which get closest to the rate, and return the result */
static unsigned long x5_gen_calc_div(unsigned long parent_rate,
				     unsigned long rate, u32 *prediv,
				     u32 *postdiv)
{
	unsigned long best_rate = 0, best_diff = ULONG_MAX;
	u32 pre;

	for (pre = 1; pre <= X5_GEN_PREDIV_MAX; pre++) {
		unsigned long cur, diff;
		u32 post;

		post = clamp_t(u64, DIV64_U64_ROUND_CLOSEST(parent_rate, (u64)rate * pre),
			       1, X5_GEN_POSTDIV_MAX);
		cur = DIV_ROUND_CLOSEST(parent_rate, pre * post);
		diff = abs_diff(cur, rate);

		if (diff < best_diff) {
			best_diff = diff;
			best_rate = cur;
			*prediv = pre;
			*postdiv = post;
		}
	}

	return best_rate;
}

static int x5_gen_determine_rate(struct clk_hw *hw, struct clk_rate_request *req)
{
	bool reparent = !(clk_hw_get_flags(hw) & CLK_SET_RATE_NO_REPARENT);
	unsigned long rate = max(req->rate, 1UL);
	unsigned long best_diff = ULONG_MAX;
	unsigned int i;

	req->best_parent_hw = NULL;

	for (i = 0; i < clk_hw_get_num_parents(hw); i++) {
		struct clk_hw *parent = clk_hw_get_parent_by_index(hw, i);
		unsigned long parent_rate, cur;
		u32 prediv, postdiv;

		if (!parent || (!reparent && parent != clk_hw_get_parent(hw)))
			continue;

		parent_rate = clk_hw_get_rate(parent);
		if (!parent_rate)
			continue;

		cur = x5_gen_calc_div(parent_rate, rate, &prediv, &postdiv);
		if (abs_diff(cur, rate) < best_diff) {
			best_diff = abs_diff(cur, rate);
			req->rate = cur;
			req->best_parent_hw = parent;
			req->best_parent_rate = parent_rate;
		}
	}

	return req->best_parent_hw ? 0 : -EINVAL;
}

static int x5_gen_set_rate(struct clk_hw *hw, unsigned long rate,
			   unsigned long parent_rate)
{
	const struct x5_gen *gen = hw_to_x5_gen(hw);
	u32 prediv = 1, postdiv = 1;

	if (!rate)
		return -EINVAL;

	x5_gen_calc_div(parent_rate, rate, &prediv, &postdiv);
	x5_crm_update_bits(gen->crm, gen->desc->offset,
			   X5_GEN_PREDIV | X5_GEN_POSTDIV,
			   FIELD_PREP(X5_GEN_PREDIV, prediv - 1) |
			   FIELD_PREP(X5_GEN_POSTDIV, postdiv - 1));

	return 0;
}

static int x5_gen_set_parent(struct clk_hw *hw, u8 index);

static int x5_gen_set_rate_and_parent(struct clk_hw *hw, unsigned long rate,
				      unsigned long parent_rate, u8 index)
{
	int ret;

	ret = x5_gen_set_parent(hw, index);
	if (ret)
		return ret;

	return x5_gen_set_rate(hw, rate, parent_rate);
}

static u8 x5_gen_get_parent(struct clk_hw *hw)
{
	const struct x5_gen *gen = hw_to_x5_gen(hw);
	u32 mask = x5_gen_mux_mask(gen);
	u32 sel;
	u8 i;

	sel = (readl(gen->crm->base + x5_gen_mux_offset(gen)) & mask) >> __ffs(mask);
	for (i = 0; i < gen->desc->num_parents; i++)
		if (gen->desc->parents[i].sel == sel)
			return i;

	/* An out of range index makes the clock an orphan */
	return gen->desc->num_parents;
}

static int x5_gen_set_parent(struct clk_hw *hw, u8 index)
{
	const struct x5_gen *gen = hw_to_x5_gen(hw);
	u32 mask = x5_gen_mux_mask(gen);

	x5_crm_update_bits(gen->crm, x5_gen_mux_offset(gen), mask,
			   gen->desc->parents[index].sel << __ffs(mask));

	return 0;
}

static const struct clk_ops x5_gen_ops = {
	.enable = x5_gen_enable,
	.disable = x5_gen_disable,
	.is_enabled = x5_gen_is_enabled,
	.recalc_rate = x5_gen_recalc_rate,
	.determine_rate = x5_gen_determine_rate,
	.set_rate = x5_gen_set_rate,
	.set_rate_and_parent = x5_gen_set_rate_and_parent,
	.get_parent = x5_gen_get_parent,
	.set_parent = x5_gen_set_parent,
};

/*
 * The CPU clock has a generator per core, which must all be set alike, and
 * is followed by the clocks of the cluster peripheral port and of the GIC,
 * which must stay at a ratio of it that depends on its rate.
 */
#define X5_CPU_CORES			8
#define X5_CPU_PERI_OFFSET		0x160
#define X5_CPU_GIC_OFFSET		0x200

static const struct {
	unsigned long rate;
	u8 peri_div;
	u8 gic_div;
} x5_cpu_ratios[] = {
	{ 1800000000, 4, 6 },
	{ 1500000000, 3, 5 },
	{ 1200000000, 3, 4 },
	{  600000000, 2, 2 },
	{          0, 1, 1 },
};

static bool x5_cpu_calc_div(unsigned int div, u32 *val)
{
	unsigned int pre, post;

	for (pre = 1; pre <= X5_GEN_PREDIV_MAX; pre++) {
		post = div / pre;
		if (pre * post == div && post <= X5_GEN_POSTDIV_MAX) {
			*val = FIELD_PREP(X5_GEN_PREDIV, pre - 1) |
			       FIELD_PREP(X5_GEN_POSTDIV, post - 1);
			return true;
		}
	}

	return false;
}

static int x5_cpu_determine_rate(struct clk_hw *hw, struct clk_rate_request *req)
{
	unsigned long best_diff = ULONG_MAX;
	unsigned int i;

	req->best_parent_hw = NULL;

	for (i = 0; i < clk_hw_get_num_parents(hw); i++) {
		struct clk_hw *parent = clk_hw_get_parent_by_index(hw, i);
		unsigned long parent_rate, cur;
		unsigned int div;

		if (!parent)
			continue;

		parent_rate = clk_hw_get_rate(parent);
		if (!parent_rate || !req->rate)
			continue;

		/* Never go above the requested rate */
		div = DIV_ROUND_UP(parent_rate, req->rate);
		if (div > X5_GEN_PREDIV_MAX * X5_GEN_POSTDIV_MAX)
			continue;

		cur = parent_rate / div;
		if (req->rate - cur < best_diff) {
			best_diff = req->rate - cur;
			req->best_parent_hw = parent;
			req->best_parent_rate = parent_rate;
		}
	}

	if (!req->best_parent_hw)
		return -EINVAL;

	req->rate -= best_diff;

	return 0;
}

static int x5_cpu_set_rate_and_parent(struct clk_hw *hw, unsigned long rate,
				      unsigned long parent_rate, u8 index)
{
	const struct x5_gen *gen = hw_to_x5_gen(hw);
	u32 mask = X5_GEN_MUX | X5_GEN_PREDIV | X5_GEN_POSTDIV;
	u32 mux = FIELD_PREP(X5_GEN_MUX, gen->desc->parents[index].sel);
	u32 core, peri, gic;
	unsigned int div, i;

	if (!rate)
		return -EINVAL;

	div = DIV_ROUND_CLOSEST(parent_rate, rate);
	for (i = 0; rate < x5_cpu_ratios[i].rate; i++)
		;

	if (!x5_cpu_calc_div(div, &core) ||
	    !x5_cpu_calc_div(div * x5_cpu_ratios[i].peri_div, &peri) ||
	    !x5_cpu_calc_div(div * x5_cpu_ratios[i].gic_div, &gic))
		return -EINVAL;

	x5_crm_update_bits(gen->crm, gen->desc->offset + X5_CPU_PERI_OFFSET,
			   mask, mux | peri);
	x5_crm_update_bits(gen->crm, gen->desc->offset + X5_CPU_GIC_OFFSET,
			   mask, mux | gic);
	for (i = 0; i < X5_CPU_CORES; i++)
		x5_crm_update_bits(gen->crm, gen->desc->offset + i * 0x20,
				   mask, mux | core);

	return 0;
}

static int x5_cpu_set_rate(struct clk_hw *hw, unsigned long rate,
			   unsigned long parent_rate)
{
	return x5_cpu_set_rate_and_parent(hw, rate, parent_rate,
					  x5_gen_get_parent(hw));
}

static int x5_cpu_set_parent(struct clk_hw *hw, u8 index)
{
	struct clk_hw *parent = clk_hw_get_parent_by_index(hw, index);

	return x5_cpu_set_rate_and_parent(hw, clk_hw_get_rate(hw),
					  clk_hw_get_rate(parent), index);
}

static const struct clk_ops x5_cpu_ops = {
	.is_enabled = x5_gen_is_enabled,
	.recalc_rate = x5_gen_recalc_rate,
	.determine_rate = x5_cpu_determine_rate,
	.set_rate = x5_cpu_set_rate,
	.set_rate_and_parent = x5_cpu_set_rate_and_parent,
	.get_parent = x5_gen_get_parent,
	.set_parent = x5_cpu_set_parent,
};

static const struct clk_ops x5_gen_ro_ops = {
	.is_enabled = x5_gen_is_enabled,
	.recalc_rate = x5_gen_recalc_rate,
	.get_parent = x5_gen_get_parent,
};

static int x5_gate_enable(struct clk_hw *hw)
{
	const struct x5_gate *gate = hw_to_x5_gate(hw);

	return x5_crm_enable(gate->crm, gate->desc->offset, BIT(gate->desc->bit),
			     gate->desc->noc_port, false);
}

static void x5_gate_disable(struct clk_hw *hw)
{
	const struct x5_gate *gate = hw_to_x5_gate(hw);

	x5_crm_disable(gate->crm, gate->desc->name, gate->desc->offset,
		       BIT(gate->desc->bit), gate->desc->noc_port, false);
}

static int x5_gate_is_enabled(struct clk_hw *hw)
{
	const struct x5_gate *gate = hw_to_x5_gate(hw);

	return !!(readl(gate->crm->base + gate->desc->offset) &
		  BIT(gate->desc->bit));
}

static const struct clk_ops x5_gate_ops = {
	.enable = x5_gate_enable,
	.disable = x5_gate_disable,
	.is_enabled = x5_gate_is_enabled,
};

#define X5_PLL(_id, _name, _offset, _r_out)				\
	{								\
		.id = _id,						\
		.name = _name,						\
		.offset = _offset,					\
		.r_out = _r_out,					\
	}

#define X5_GEN(_id, _name, _parents, _offset, ...)			\
	{								\
		.id = _id,						\
		.name = _name,						\
		.parents = _parents,					\
		.num_parents = ARRAY_SIZE(_parents),			\
		.offset = _offset,					\
		__VA_ARGS__						\
	}

#define X5_I2S_GEN(_id, _name, _offset, _i2s)				\
	X5_GEN(_id, _name, x5_dsp_parents, _offset,			\
	       .flags = CLK_SET_RATE_NO_REPARENT,			\
	       .mux_offset = X5_DSP_I2S_MUX,				\
	       .mux_mask = X5_DSP_I2S_GEN_MUX(_i2s))

#define X5_DIV(_id, _name, _parent, _offset)				\
	{								\
		.id = _id,						\
		.name = _name,						\
		.parent = _parent,					\
		.offset = _offset,					\
	}

#define X5_GATE(_id, _name, _parent, _offset, _bit, ...)		\
	{								\
		.id = _id,						\
		.name = _name,						\
		.parent = _parent,					\
		.offset = _offset,					\
		.bit = _bit,						\
		__VA_ARGS__						\
	}

/* Always-on CRM */

static const struct x5_parent x5_aon_parents[] = {
	{ X5_EXT_OSC, 0 }, { X5_EXT_DSP_PLL, 1 },
};

static const struct x5_parent x5_osc_parents[] = {
	{ X5_EXT_OSC, 0 },
};

/* The firmware and the PMU rely on these clocks, never turn them off */
static const struct x5_gen_desc x5_aon_gens[] = {
	X5_GEN(X5_AON_APB_CLK, "aon_apb_clk", x5_aon_parents,
	       X5_SUBSYS_GEN(0), .flags = CLK_IS_CRITICAL),
	X5_GEN(X5_AON_MEM_NOC_CLK, "aon_mem_noc_clk", x5_aon_parents,
	       X5_SUBSYS_GEN(1), .flags = CLK_IS_CRITICAL),
	X5_GEN(X5_AON_RTC_CLK, "aon_rtc_clk", x5_osc_parents,
	       X5_SUBSYS_GEN(2), .flags = CLK_IS_CRITICAL),
	X5_GEN(X5_AON_PMU_CNT_CLK, "aon_pmu_cnt_clk", x5_osc_parents,
	       X5_SUBSYS_GEN(3), .flags = CLK_IS_CRITICAL),
};

static const struct x5_gate_desc x5_aon_gates[] = {
	X5_GATE(X5_AON_PMU_PCLK, "aon_pmu_pclk", X5_AON_APB_CLK,
		X5_AON_GATE, 0, .flags = CLK_IS_CRITICAL),
	X5_GATE(X5_AON_SRAM_CLK, "aon_sram_clk", X5_AON_MEM_NOC_CLK,
		X5_AON_GATE, 2, .flags = CLK_IS_CRITICAL),
	X5_GATE(X5_AON_GPIO_PCLK, "aon_gpio_pclk", X5_AON_APB_CLK,
		X5_AON_GATE, 3),
	X5_GATE(X5_AON_RTC_PCLK, "aon_rtc_pclk", X5_AON_APB_CLK,
		X5_AON_GATE, 5, .flags = CLK_IS_CRITICAL),
	X5_GATE(X5_AON_SLCR_PCLK, "aon_slcr_pclk", X5_AON_APB_CLK,
		X5_AON_GATE, 6, .flags = CLK_IS_CRITICAL),
};

static const struct x5_crm_desc x5_aon_crm = {
	.gens = x5_aon_gens,
	.num_gens = ARRAY_SIZE(x5_aon_gens),
	.gates = x5_aon_gates,
	.num_gates = ARRAY_SIZE(x5_aon_gates),
	.num_clks = X5_AON_SLCR_PCLK + 1,
	.reset_name = "aon-reset",
};

/* DSP CRM */

static const struct x5_pll_desc x5_dsp_plls[] = {
	X5_PLL(X5_DSP_PLL_P, "dsp_pll_p", 0x0, false),
	X5_PLL(X5_DSP_PLL_R, "dsp_pll_r", 0x0, true),
};

static const struct x5_parent x5_dsp_parents[] = {
	{ X5_EXT_OSC, 0 }, { X5_DSP_PLL_P, 1 },
};

static const struct x5_parent x5_dsp_noc_parents[] = {
	{ X5_EXT_OSC, 0 }, { X5_DSP_PLL_P, 1 }, { X5_DSP_PLL_R, 2 },
};

static const struct x5_gen_desc x5_dsp_gens[] = {
	X5_GEN(X5_DSP_NOC_CLK, "dsp_noc_clk", x5_dsp_noc_parents,
	       X5_SUBSYS_GEN(0), .flags = CLK_IS_CRITICAL),
	X5_GEN(X5_DSP_APB_CLK, "dsp_apb_clk", x5_dsp_parents,
	       X5_SUBSYS_GEN(1), .flags = CLK_IS_CRITICAL),
	X5_GEN(X5_DSP_DMA_AXI_CLK, "dsp_dma_axi_clk", x5_dsp_parents,
	       X5_SUBSYS_GEN(4), .noc_port = X5_NOC_PORT_DSP_DMA),
	X5_I2S_GEN(X5_I2S0_BCLK_GEN, "dsp_i2s0_bclk_gen", X5_SUBSYS_GEN(6), 0),
	X5_I2S_GEN(X5_I2S0_MCLK_GEN, "dsp_i2s0_mclk_gen", X5_SUBSYS_GEN(7), 0),
	X5_I2S_GEN(X5_I2S1_BCLK_GEN, "dsp_i2s1_bclk_gen", X5_SUBSYS_GEN(8), 1),
	X5_I2S_GEN(X5_I2S1_MCLK_GEN, "dsp_i2s1_mclk_gen", X5_SUBSYS_GEN(9), 1),
};

/* Each I2S generator is followed by a divider, in the next register */
static const struct x5_div_desc x5_dsp_divs[] = {
	X5_DIV(X5_I2S0_BCLK_DIV, "dsp_i2s0_bclk_div", X5_I2S0_BCLK_GEN,
	       X5_SUBSYS_GEN(6) + 0x10),
	X5_DIV(X5_I2S0_MCLK_DIV, "dsp_i2s0_mclk_div", X5_I2S0_MCLK_GEN,
	       X5_SUBSYS_GEN(7) + 0x10),
	X5_DIV(X5_I2S1_BCLK_DIV, "dsp_i2s1_bclk_div", X5_I2S1_BCLK_GEN,
	       X5_SUBSYS_GEN(8) + 0x10),
	X5_DIV(X5_I2S1_MCLK_DIV, "dsp_i2s1_mclk_div", X5_I2S1_MCLK_GEN,
	       X5_SUBSYS_GEN(9) + 0x10),
};

static const struct x5_gate_desc x5_dsp_gates[] = {
	X5_GATE(X5_DSP_DMA_PCLK, "dsp_dma_pclk", X5_DSP_APB_CLK, X5_DSP_GATE, 6),
	X5_GATE(X5_DSP_GPIO_PCLK, "dsp_gpio_pclk", X5_DSP_APB_CLK, X5_DSP_GATE, 13),
	/* The secure firmware prints to this UART as well */
	X5_GATE(X5_DSP_UART_CLK, "dsp_uart_clk", X5_DSP_APB_CLK, X5_DSP_GATE, 14,
		.flags = CLK_IS_CRITICAL),
	X5_GATE(X5_I2S0_BCLK, "dsp_i2s0_bclk", X5_I2S0_BCLK_DIV,
		X5_DSP_GATE, 15, .flags = CLK_SET_RATE_PARENT),
	X5_GATE(X5_I2S0_MCLK, "dsp_i2s0_mclk", X5_I2S0_MCLK_DIV,
		X5_DSP_GATE, 16, .flags = CLK_SET_RATE_PARENT),
	X5_GATE(X5_I2S0_PCLK, "dsp_i2s0_pclk", X5_DSP_APB_CLK, X5_DSP_GATE, 17),
	X5_GATE(X5_I2S1_BCLK, "dsp_i2s1_bclk", X5_I2S1_BCLK_DIV,
		X5_DSP_GATE, 18, .flags = CLK_SET_RATE_PARENT),
	X5_GATE(X5_I2S1_MCLK, "dsp_i2s1_mclk", X5_I2S1_MCLK_DIV,
		X5_DSP_GATE, 19, .flags = CLK_SET_RATE_PARENT),
	X5_GATE(X5_I2S1_PCLK, "dsp_i2s1_pclk", X5_DSP_APB_CLK, X5_DSP_GATE, 20),
	X5_GATE(X5_DSP_I2C_PCLK, "dsp_i2c_pclk", X5_DSP_APB_CLK, X5_DSP_GATE, 21),
	X5_GATE(X5_DSP_SPI_PCLK, "dsp_spi_pclk", X5_DSP_APB_CLK, X5_DSP_GATE, 22),
};

static const struct x5_crm_desc x5_dsp_crm = {
	.plls = x5_dsp_plls,
	.num_plls = ARRAY_SIZE(x5_dsp_plls),
	.gens = x5_dsp_gens,
	.num_gens = ARRAY_SIZE(x5_dsp_gens),
	.gates = x5_dsp_gates,
	.num_gates = ARRAY_SIZE(x5_dsp_gates),
	.divs = x5_dsp_divs,
	.num_divs = ARRAY_SIZE(x5_dsp_divs),
	.num_clks = X5_DSP_DMA_PCLK + 1,
	.reset_name = "dsp-reset",
};

/* HPS CRM */

static const struct x5_pll_desc x5_hps_plls[] = {
	X5_PLL(X5_CPU_PLL_P, "cpu_pll_p", 0x00, false),
	X5_PLL(X5_CPU_PLL_R, "cpu_pll_r", 0x00, true),
	X5_PLL(X5_SYS0_PLL_P, "sys0_pll_p", 0x10, false),
	X5_PLL(X5_SYS0_PLL_R, "sys0_pll_r", 0x10, true),
	X5_PLL(X5_SYS1_PLL_P, "sys1_pll_p", 0x20, false),
	X5_PLL(X5_SYS1_PLL_R, "sys1_pll_r", 0x20, true),
	X5_PLL(X5_DISP_PLL_P, "disp_pll_p", 0x30, false),
	X5_PLL(X5_DISP_PLL_R, "disp_pll_r", 0x30, true),
	X5_PLL(X5_PIXEL_PLL_P, "pixel_pll_p", 0x40, false),
	X5_PLL(X5_PIXEL_PLL_R, "pixel_pll_r", 0x40, true),
};

static const struct x5_parent x5_hps_parents[] = {
	{ X5_EXT_OSC, 0 },
	{ X5_CPU_PLL_P, 1 }, { X5_CPU_PLL_R, 2 },
	{ X5_SYS0_PLL_P, 3 }, { X5_SYS0_PLL_R, 4 },
	{ X5_SYS1_PLL_P, 5 }, { X5_SYS1_PLL_R, 6 },
	{ X5_PIXEL_PLL_R, 7 },
};

/* Leave out the PLLs whose rate other users may change */
static const struct x5_parent x5_cpu_parents[] = {
	{ X5_EXT_OSC, 0 },
	{ X5_CPU_PLL_P, 1 }, { X5_CPU_PLL_R, 2 },
	{ X5_SYS0_PLL_P, 3 },
};

static const struct x5_parent x5_display_parents[] = {
	{ X5_EXT_OSC, 0 }, { X5_DISP_PLL_P, 1 }, { X5_PIXEL_PLL_P, 2 },
	{ X5_DISP_PLL_R, 3 }, { X5_PIXEL_PLL_R, 4 },
};

static const struct x5_parent x5_hsio_parents[] = {
	{ X5_EXT_OSC, 0 }, { X5_CPU_PLL_P, 1 },
};

static const struct x5_parent x5_apb_parents[] = {
	{ X5_EXT_OSC, 0 }, { X5_CPU_PLL_R, 2 },
};

static const struct x5_gen_desc x5_hps_gens[] = {
	X5_GEN(X5_TOP_NOC_CLK, "top_noc_clk", x5_hps_parents,
	       X5_HPS_GEN(0x00), .flags = CLK_IS_CRITICAL),
	X5_GEN(X5_GPU_NOC_CLK, "gpu_noc_clk", x5_hps_parents,
	       X5_HPS_GEN(0x03), .flags = CLK_IS_CRITICAL),
	X5_GEN(X5_TOP_APB_CLK, "top_apb_clk", x5_apb_parents,
	       X5_HPS_GEN(0x05), .flags = CLK_IS_CRITICAL),
	/* cpufreq changes the CPU core clock along with the CPU supply */
	X5_GEN(X5_CPU_CORE_CLK, "cpu_core_clk", x5_cpu_parents,
	       X5_HPS_GEN(0x06), .cpu = true),
	X5_GEN(X5_CPU_SCLK, "cpu_sclk", x5_hps_parents,
	       X5_HPS_GEN(0x0e), .read_only = true),
	X5_GEN(X5_CPU_PCLK, "cpu_pclk", x5_hps_parents,
	       X5_HPS_GEN(0x0f), .read_only = true),
	X5_GEN(X5_CPU_ATCLK, "cpu_atclk", x5_hps_parents,
	       X5_HPS_GEN(0x10), .read_only = true),
	X5_GEN(X5_CPU_NOC_CLK, "cpu_noc_clk", x5_hps_parents,
	       X5_HPS_GEN(0x17), .read_only = true),
	X5_GEN(X5_BT1120_PIXEL_CLK, "bt1120_pixel_clk", x5_display_parents,
	       X5_HPS_GEN(0x25)),
	X5_GEN(X5_DC8000_PIXEL_CLK, "dc8000_pixel_clk", x5_display_parents,
	       X5_HPS_GEN(0x26)),
	X5_GEN(X5_BT1120_ACLK, "bt1120_aclk", x5_hps_parents,
	       X5_HPS_GEN(0x28), .noc_port = X5_NOC_PORT_BT1120),
	X5_GEN(X5_DC8000_ACLK, "dc8000_aclk", x5_hps_parents,
	       X5_HPS_GEN(0x29), .noc_port = X5_NOC_PORT_DC8000),
	/* The ports of the GPU only respond while its power domain is on */
	X5_GEN(X5_GPU_GC820_CLK, "gpu_gc820_clk", x5_hps_parents,
	       X5_HPS_GEN(0x2a), .noc_port = X5_NOC_PORT_GPU2D, .noc_nowait = true),
	X5_GEN(X5_GPU_GC8000L_CLK, "gpu_gc8000l_clk", x5_hps_parents,
	       X5_HPS_GEN(0x2b), .noc_port = X5_NOC_PORT_GPU3D, .noc_nowait = true),
	X5_GEN(X5_GPU_GC820_ACLK, "gpu_gc820_aclk", x5_hps_parents,
	       X5_HPS_GEN(0x2c), .flags = CLK_IS_CRITICAL),
	X5_GEN(X5_GPU_GC8000L_ACLK, "gpu_gc8000l_aclk", x5_hps_parents,
	       X5_HPS_GEN(0x2d), .flags = CLK_IS_CRITICAL),
	X5_GEN(X5_HSIO_QSPI_BUS_CLK, "qspi_bus_clk", x5_hsio_parents,
	       X5_HPS_GEN(0x33), .noc_port = X5_NOC_PORT_QSPI),
	X5_GEN(X5_HSIO_QSPI_CORE_CLK, "qspi_core_clk", x5_hsio_parents,
	       X5_HPS_GEN(0x34)),
	X5_GEN(X5_HSIO_ENET_AXI_CLK, "enet_axi_clk", x5_hps_parents,
	       X5_HPS_GEN(0x35), .noc_port = X5_NOC_PORT_ENET),
	X5_GEN(X5_HSIO_ENET_RGMII_CLK, "enet_rgmii_clk", x5_hps_parents,
	       X5_HPS_GEN(0x36)),
	X5_GEN(X5_HSIO_ENET_PTP_REF_CLK, "enet_ptp_ref_clk", x5_hsio_parents,
	       X5_HPS_GEN(0x37)),
	X5_GEN(X5_HSIO_ENET_REF_CLK, "enet_ref_clk", x5_hps_parents,
	       X5_HPS_GEN(0x38)),
	X5_GEN(X5_HSIO_EMMC_AXI_CLK, "emmc_axi_clk", x5_hsio_parents,
	       X5_HPS_GEN(0x39)),
	X5_GEN(X5_HSIO_EMMC_CCLK, "emmc_cclk", x5_hsio_parents,
	       X5_HPS_GEN(0x3a)),
	X5_GEN(X5_HSIO_SD_AXI_CLK, "sd_axi_clk", x5_hsio_parents,
	       X5_HPS_GEN(0x3b)),
	X5_GEN(X5_HSIO_SD_CCLK, "sd_cclk", x5_hsio_parents,
	       X5_HPS_GEN(0x3c)),
	X5_GEN(X5_HSIO_SDIO_AXI_CLK, "sdio_axi_clk", x5_hsio_parents,
	       X5_HPS_GEN(0x3d)),
	X5_GEN(X5_HSIO_SDIO_CCLK, "sdio_cclk", x5_hsio_parents,
	       X5_HPS_GEN(0x3e)),
	X5_GEN(X5_HSIO_24M_CLK, "hsio_24m_clk", x5_hps_parents,
	       X5_HPS_GEN(0x3f), .flags = CLK_IS_CRITICAL),
	X5_GEN(X5_HSIO_USB2_AXI_CLK, "usb2_axi_clk", x5_hps_parents,
	       X5_HPS_GEN(0x40), .noc_port = X5_NOC_PORT_USB2),
	X5_GEN(X5_HSIO_USB3_AXI_CLK, "usb3_axi_clk", x5_hps_parents,
	       X5_HPS_GEN(0x41), .noc_port = X5_NOC_PORT_USB3),
	X5_GEN(X5_DMA_AXI_CLK, "dma_axi_clk", x5_hps_parents,
	       X5_HPS_GEN(0x46), .noc_port = X5_NOC_PORT_DMA),
	/* The secure firmware uses it too */
	X5_GEN(X5_SEC_APB_CLK, "sec_apb_clk", x5_hps_parents,
	       X5_HPS_GEN(0x43), .flags = CLK_IS_CRITICAL),
	X5_GEN(X5_LSIO_ADC_CLK, "adc_clk", x5_apb_parents, X5_HPS_GEN(0x4e)),
	X5_GEN(X5_VIDEO_CODEC_CORE_CLK, "codec_core_clk", x5_hps_parents,
	       X5_HPS_GEN(0x30)),
	X5_GEN(X5_VIDEO_CODEC_BCLK, "codec_bclk", x5_hps_parents,
	       X5_HPS_GEN(0x31), .noc_port = X5_NOC_PORT_VIDEO),
};

static const struct x5_gate_desc x5_hps_gates[] = {
	X5_GATE(X5_WDT_PCLK, "wdt_pclk", X5_TOP_APB_CLK, X5_TOP_GATE, 4),
	X5_GATE(X5_DMA_PCLK, "dma_pclk", X5_TOP_APB_CLK, X5_TOP_GATE, 5),
	X5_GATE(X5_PVT_PCLK, "pvt_pclk", X5_TOP_APB_CLK, X5_TOP_GATE, 11),
	X5_GATE(X5_HISPEED_CFG_PCLK, "hispeed_cfg_pclk", X5_TOP_APB_CLK,
		X5_TOP_GATE, 15, .flags = CLK_IS_CRITICAL),

	X5_GATE(X5_DC8000_PCLK, "dc8000_pclk", X5_TOP_APB_CLK, X5_MIX_GATE, 2),
	X5_GATE(X5_BT1120_PCLK, "bt1120_pclk", X5_TOP_APB_CLK, X5_MIX_GATE, 4),
	X5_GATE(X5_GPU_PCLK, "gpu_pclk", X5_TOP_APB_CLK, X5_MIX_GATE, 12),
	X5_GATE(X5_GPU_NOC_PCLK, "gpu_noc_pclk", X5_TOP_APB_CLK,
		X5_MIX_GATE, 16, .flags = CLK_IS_CRITICAL),
	X5_GATE(X5_VIDEO_CODEC_CCLK, "codec_cclk", X5_VIDEO_CODEC_CORE_CLK,
		X5_MIX_GATE, 26, .noc_port = X5_NOC_PORT_VIDEO),
	/* Never gated by the vendor kernel either */
	X5_GATE(X5_VIDEO_CODEC_ACLK, "codec_aclk", X5_VIDEO_CODEC_CORE_CLK,
		X5_MIX_GATE, 28, .flags = CLK_IS_CRITICAL),
	X5_GATE(X5_VIDEO_CODEC_PCLK, "codec_pclk", X5_TOP_APB_CLK, X5_MIX_GATE, 29),

	X5_GATE(X5_HSIO_ENET_PCLK, "enet_pclk", X5_TOP_APB_CLK, X5_HSIO_GATE, 4),
	X5_GATE(X5_HSIO_EMMC_ACLK, "emmc_aclk", X5_HSIO_EMMC_AXI_CLK,
		X5_HSIO_GATE, 8, .noc_port = X5_NOC_PORT_EMMC),
	X5_GATE(X5_HSIO_EMMC_HCLK, "emmc_hclk", X5_TOP_APB_CLK, X5_HSIO_GATE, 9),
	X5_GATE(X5_HSIO_EMMC_BCLK, "emmc_bclk", X5_HSIO_EMMC_AXI_CLK,
		X5_HSIO_GATE, 10),
	X5_GATE(X5_HSIO_EMMC_TCLK, "emmc_tclk", X5_HSIO_24M_CLK, X5_HSIO_GATE, 12),
	X5_GATE(X5_HSIO_SD_ACLK, "sd_aclk", X5_HSIO_SD_AXI_CLK,
		X5_HSIO_GATE, 13, .noc_port = X5_NOC_PORT_SD),
	X5_GATE(X5_HSIO_SD_HCLK, "sd_hclk", X5_TOP_APB_CLK, X5_HSIO_GATE, 14),
	X5_GATE(X5_HSIO_SD_BCLK, "sd_bclk", X5_HSIO_SD_AXI_CLK, X5_HSIO_GATE, 15),
	X5_GATE(X5_HSIO_SD_TCLK, "sd_tclk", X5_HSIO_24M_CLK, X5_HSIO_GATE, 17),
	X5_GATE(X5_HSIO_SDIO_ACLK, "sdio_aclk", X5_HSIO_SDIO_AXI_CLK,
		X5_HSIO_GATE, 18, .noc_port = X5_NOC_PORT_SDIO),
	X5_GATE(X5_HSIO_SDIO_HCLK, "sdio_hclk", X5_TOP_APB_CLK, X5_HSIO_GATE, 19),
	X5_GATE(X5_HSIO_SDIO_BCLK, "sdio_bclk", X5_HSIO_SDIO_AXI_CLK,
		X5_HSIO_GATE, 20),
	X5_GATE(X5_HSIO_SDIO_TCLK, "sdio_tclk", X5_HSIO_24M_CLK, X5_HSIO_GATE, 22),
	X5_GATE(X5_HSIO_USB2_PCLK, "usb2_pclk", X5_TOP_APB_CLK, X5_HSIO_GATE, 24),
	X5_GATE(X5_HSIO_USB3_PCLK, "usb3_pclk", X5_TOP_APB_CLK, X5_HSIO_GATE, 26),
	X5_GATE(X5_HSIO_USB2_REF_CLK, "usb2_ref_clk", X5_EXT_OSC, X5_HSIO_GATE, 27),
	X5_GATE(X5_HSIO_USB3_REF_CLK, "usb3_ref_clk", X5_EXT_OSC, X5_HSIO_GATE, 28),
	X5_GATE(X5_HSIO_USB3_SUSPEND_CLK, "usb3_suspend_clk", X5_EXT_OSC,
		X5_HSIO_GATE, 29),
	X5_GATE(X5_HSIO_GPIO0_PCLK, "hsio_gpio0_pclk", X5_TOP_APB_CLK,
		X5_HSIO_GATE, 30),
	X5_GATE(X5_HSIO_GPIO1_PCLK, "hsio_gpio1_pclk", X5_TOP_APB_CLK,
		X5_HSIO_GATE, 31),

	X5_GATE(X5_LSIO_UART7_CLK, "uart7_clk", X5_TOP_APB_CLK, X5_LSIO0_GATE, 0),
	X5_GATE(X5_LSIO_UART1_CLK, "uart1_clk", X5_TOP_APB_CLK, X5_LSIO0_GATE, 1),
	X5_GATE(X5_LSIO_UART2_CLK, "uart2_clk", X5_TOP_APB_CLK, X5_LSIO0_GATE, 2),
	X5_GATE(X5_LSIO_UART3_CLK, "uart3_clk", X5_TOP_APB_CLK, X5_LSIO0_GATE, 3),
	X5_GATE(X5_LSIO_UART4_CLK, "uart4_clk", X5_TOP_APB_CLK, X5_LSIO0_GATE, 4),
	X5_GATE(X5_LSIO_UART7_PCLK, "uart7_pclk", X5_TOP_APB_CLK, X5_LSIO0_GATE, 5),
	X5_GATE(X5_LSIO_UART1_PCLK, "uart1_pclk", X5_TOP_APB_CLK, X5_LSIO0_GATE, 6),
	X5_GATE(X5_LSIO_UART2_PCLK, "uart2_pclk", X5_TOP_APB_CLK, X5_LSIO0_GATE, 7),
	X5_GATE(X5_LSIO_UART3_PCLK, "uart3_pclk", X5_TOP_APB_CLK, X5_LSIO0_GATE, 8),
	X5_GATE(X5_LSIO_UART4_PCLK, "uart4_pclk", X5_TOP_APB_CLK, X5_LSIO0_GATE, 9),
	X5_GATE(X5_LSIO_SPI0_CLK, "spi0_clk", X5_TOP_APB_CLK, X5_LSIO0_GATE, 10),
	X5_GATE(X5_LSIO_SPI1_CLK, "spi1_clk", X5_TOP_APB_CLK, X5_LSIO0_GATE, 11),
	X5_GATE(X5_LSIO_SPI2_CLK, "spi2_clk", X5_TOP_APB_CLK, X5_LSIO0_GATE, 12),
	X5_GATE(X5_LSIO_SPI3_CLK, "spi3_clk", X5_TOP_APB_CLK, X5_LSIO0_GATE, 13),
	X5_GATE(X5_LSIO_SPI4_CLK, "spi4_clk", X5_TOP_APB_CLK, X5_LSIO0_GATE, 14),
	X5_GATE(X5_LSIO_SPI5_CLK, "spi5_clk", X5_TOP_APB_CLK, X5_LSIO0_GATE, 15),
	X5_GATE(X5_LSIO_GPIO0_PCLK, "lsio_gpio0_pclk", X5_TOP_APB_CLK,
		X5_LSIO0_GATE, 20),
	X5_GATE(X5_LSIO_GPIO1_PCLK, "lsio_gpio1_pclk", X5_TOP_APB_CLK,
		X5_LSIO0_GATE, 21),
	X5_GATE(X5_LSIO_I2C0_PCLK, "i2c0_pclk", X5_TOP_APB_CLK, X5_LSIO0_GATE, 22),
	X5_GATE(X5_LSIO_I2C1_PCLK, "i2c1_pclk", X5_TOP_APB_CLK, X5_LSIO0_GATE, 23),
	X5_GATE(X5_LSIO_I2C2_PCLK, "i2c2_pclk", X5_TOP_APB_CLK, X5_LSIO0_GATE, 24),
	X5_GATE(X5_LSIO_I2C3_PCLK, "i2c3_pclk", X5_TOP_APB_CLK, X5_LSIO0_GATE, 25),
	X5_GATE(X5_LSIO_I2C4_PCLK, "i2c4_pclk", X5_TOP_APB_CLK, X5_LSIO0_GATE, 26),
	X5_GATE(X5_LSIO_PWM0_PCLK, "pwm0_pclk", X5_TOP_APB_CLK, X5_LSIO0_GATE, 27),
	X5_GATE(X5_LSIO_PWM1_PCLK, "pwm1_pclk", X5_TOP_APB_CLK, X5_LSIO0_GATE, 28),
	X5_GATE(X5_LSIO_PWM2_PCLK, "pwm2_pclk", X5_TOP_APB_CLK, X5_LSIO0_GATE, 29),
	X5_GATE(X5_LSIO_PWM3_PCLK, "pwm3_pclk", X5_TOP_APB_CLK, X5_LSIO0_GATE, 30),
	X5_GATE(X5_LSIO_PCLK, "lsio_pclk", X5_TOP_APB_CLK, X5_LSIO0_GATE, 31,
		.flags = CLK_IS_CRITICAL),

	X5_GATE(X5_LSIO_ADC_PCLK, "adc_pclk", X5_TOP_APB_CLK, X5_LSIO1_GATE, 0),
	X5_GATE(X5_LSIO_UART5_CLK, "uart5_clk", X5_TOP_APB_CLK, X5_LSIO1_GATE, 2),
	X5_GATE(X5_LSIO_UART6_CLK, "uart6_clk", X5_TOP_APB_CLK, X5_LSIO1_GATE, 3),
	X5_GATE(X5_LSIO_UART5_PCLK, "uart5_pclk", X5_TOP_APB_CLK, X5_LSIO1_GATE, 4),
	X5_GATE(X5_LSIO_UART6_PCLK, "uart6_pclk", X5_TOP_APB_CLK, X5_LSIO1_GATE, 5),
	X5_GATE(X5_LSIO_I2C5_PCLK, "i2c5_pclk", X5_TOP_APB_CLK, X5_LSIO1_GATE, 6),
	X5_GATE(X5_LSIO_I2C6_PCLK, "i2c6_pclk", X5_TOP_APB_CLK, X5_LSIO1_GATE, 7),
};

static const struct x5_crm_desc x5_hps_crm = {
	.plls = x5_hps_plls,
	.num_plls = ARRAY_SIZE(x5_hps_plls),
	.gens = x5_hps_gens,
	.num_gens = ARRAY_SIZE(x5_hps_gens),
	.gates = x5_hps_gates,
	.num_gates = ARRAY_SIZE(x5_hps_gates),
	.num_clks = X5_VIDEO_CODEC_PCLK + 1,
	.reset_name = "hps-reset",
};

static void x5_crm_fill_parent(struct x5_crm *crm, s16 id,
			       struct clk_parent_data *pdata)
{
	if (id == X5_EXT_OSC)
		pdata->fw_name = "osc";
	else if (id == X5_EXT_DSP_PLL)
		pdata->fw_name = "dsp-pll";
	else
		pdata->hw = crm->data->hws[id];
}

static int x5_crm_register_pll(struct x5_crm *crm, const struct x5_pll_desc *desc)
{
	struct clk_parent_data pdata = { .fw_name = "osc" };
	struct clk_init_data init = {
		.name = desc->name,
		.ops = &x5_pll_ops,
		.parent_data = &pdata,
		.num_parents = 1,
	};
	struct x5_pll *pll;
	int ret;

	pll = devm_kzalloc_obj(crm->dev, *pll);
	if (!pll)
		return -ENOMEM;

	pll->reg = crm->base + desc->offset;
	pll->r_out = desc->r_out;
	pll->hw.init = &init;

	ret = devm_clk_hw_register(crm->dev, &pll->hw);
	if (ret)
		return ret;

	crm->data->hws[desc->id] = &pll->hw;

	return 0;
}

static int x5_crm_register_gen(struct x5_crm *crm, const struct x5_gen_desc *desc)
{
	struct clk_parent_data pdata[ARRAY_SIZE(x5_hps_parents)] = {};
	struct clk_init_data init = {
		.name = desc->name,
		.ops = desc->cpu ? &x5_cpu_ops :
		       desc->read_only ? &x5_gen_ro_ops : &x5_gen_ops,
		.parent_data = pdata,
		.num_parents = desc->num_parents,
		.flags = desc->flags,
	};
	struct x5_gen *gen;
	unsigned int i;
	int ret;

	gen = devm_kzalloc_obj(crm->dev, *gen);
	if (!gen)
		return -ENOMEM;

	for (i = 0; i < desc->num_parents; i++)
		x5_crm_fill_parent(crm, desc->parents[i].id, &pdata[i]);

	gen->crm = crm;
	gen->desc = desc;
	gen->hw.init = &init;

	ret = devm_clk_hw_register(crm->dev, &gen->hw);
	if (ret)
		return ret;

	crm->data->hws[desc->id] = &gen->hw;

	return 0;
}

static int x5_crm_register_div(struct x5_crm *crm, const struct x5_div_desc *desc)
{
	struct clk_hw *hw;

	hw = devm_clk_hw_register_divider_parent_hw(crm->dev, desc->name,
						    crm->data->hws[desc->parent],
						    CLK_SET_RATE_PARENT,
						    crm->base + desc->offset, 0,
						    X5_I2S_DIV_WIDTH,
						    CLK_DIVIDER_ROUND_CLOSEST,
						    &crm->lock);
	if (IS_ERR(hw))
		return PTR_ERR(hw);

	crm->data->hws[desc->id] = hw;

	return 0;
}

static int x5_crm_register_gate(struct x5_crm *crm, const struct x5_gate_desc *desc)
{
	struct clk_parent_data pdata = {};
	struct clk_init_data init = {
		.name = desc->name,
		.ops = &x5_gate_ops,
		.parent_data = &pdata,
		.num_parents = 1,
		.flags = desc->flags,
	};
	struct x5_gate *gate;
	int ret;

	gate = devm_kzalloc_obj(crm->dev, *gate);
	if (!gate)
		return -ENOMEM;

	x5_crm_fill_parent(crm, desc->parent, &pdata);

	gate->crm = crm;
	gate->desc = desc;
	gate->hw.init = &init;

	ret = devm_clk_hw_register(crm->dev, &gate->hw);
	if (ret)
		return ret;

	crm->data->hws[desc->id] = &gate->hw;

	return 0;
}

static int x5_crm_probe(struct platform_device *pdev)
{
	const struct x5_crm_desc *desc = device_get_match_data(&pdev->dev);
	struct device *dev = &pdev->dev;
	struct x5_crm *crm;
	unsigned int i;
	int ret;

	crm = devm_kzalloc_obj(dev, *crm);
	if (!crm)
		return -ENOMEM;

	crm->dev = dev;
	spin_lock_init(&crm->lock);

	crm->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(crm->base))
		return PTR_ERR(crm->base);

	crm->noc = syscon_regmap_lookup_by_phandle(dev->of_node, "d-robotics,noc");
	if (IS_ERR(crm->noc))
		return dev_err_probe(dev, PTR_ERR(crm->noc),
				     "failed to get the NoC syscon\n");

	crm->data = devm_kzalloc(dev, struct_size(crm->data, hws, desc->num_clks),
				 GFP_KERNEL);
	if (!crm->data)
		return -ENOMEM;

	crm->data->num = desc->num_clks;
	for (i = 0; i < desc->num_clks; i++)
		crm->data->hws[i] = ERR_PTR(-ENOENT);

	for (i = 0; i < desc->num_plls; i++) {
		ret = x5_crm_register_pll(crm, &desc->plls[i]);
		if (ret)
			return dev_err_probe(dev, ret, "failed to register %s\n",
					     desc->plls[i].name);
	}

	for (i = 0; i < desc->num_gens; i++) {
		ret = x5_crm_register_gen(crm, &desc->gens[i]);
		if (ret)
			return dev_err_probe(dev, ret, "failed to register %s\n",
					     desc->gens[i].name);
	}

	for (i = 0; i < desc->num_divs; i++) {
		ret = x5_crm_register_div(crm, &desc->divs[i]);
		if (ret)
			return dev_err_probe(dev, ret, "failed to register %s\n",
					     desc->divs[i].name);
	}

	/* The external bit clock inputs of the I2S controllers are not supported */
	if (desc == &x5_dsp_crm)
		x5_crm_update_bits(crm, X5_DSP_I2S_MUX, X5_DSP_I2S_SCLK_EXT(0) |
				   X5_DSP_I2S_SCLK_EXT(1), 0);

	for (i = 0; i < desc->num_gates; i++) {
		ret = x5_crm_register_gate(crm, &desc->gates[i]);
		if (ret)
			return dev_err_probe(dev, ret, "failed to register %s\n",
					     desc->gates[i].name);
	}

	/* The watchdog counts at half the rate of its bus clock */
	if (desc == &x5_hps_crm) {
		struct clk_hw *hw;

		hw = devm_clk_hw_register_fixed_factor_parent_hw(dev, "wdt_tclk",
								 crm->data->hws[X5_WDT_PCLK],
								 0, 1, 2);
		if (IS_ERR(hw))
			return PTR_ERR(hw);

		crm->data->hws[X5_WDT_TCLK] = hw;
	}

	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, crm->data);
	if (ret)
		return ret;

	if (!devm_auxiliary_device_create(dev, desc->reset_name,
					  (__force void *)crm->base))
		return dev_err_probe(dev, -ENODEV,
				     "failed to create the reset controller\n");

	return 0;
}

static const struct of_device_id x5_crm_of_match[] = {
	{ .compatible = "d-robotics,x5-aon-crm", .data = &x5_aon_crm },
	{ .compatible = "d-robotics,x5-dsp-crm", .data = &x5_dsp_crm },
	{ .compatible = "d-robotics,x5-hps-crm", .data = &x5_hps_crm },
	{ /* sentinel */ }
};

static struct platform_driver x5_crm_driver = {
	.probe = x5_crm_probe,
	.driver = {
		.name = "x5-crm",
		.of_match_table = x5_crm_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(x5_crm_driver);
