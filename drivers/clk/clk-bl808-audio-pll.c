// SPDX-License-Identifier: GPL-2.0
/*
 * Bouffalo Lab BL808 audio PLL
 *
 * VCO = crystal / REFDIV * SDMIN / 2048
 * output = VCO / POSTDIV
 *
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/platform_device.h>

#define AUPLL_CFG0			0x00
#define  AUPLL_PU			BIT(10)
#define  AUPLL_PU_SFREG			BIT(9)
#define  AUPLL_FBDV_RSTB		BIT(2)
#define  AUPLL_SDM_RSTB			BIT(0)
#define AUPLL_CFG1			0x04
#define  AUPLL_REFCLK_SEL		GENMASK(17, 16)
#define   AUPLL_REFCLK_SEL_XTAL		0
#define  AUPLL_REFDIV			GENMASK(11, 8)
#define  AUPLL_POSTDIV			GENMASK(6, 0)
#define AUPLL_CFG2			0x08
#define  AUPLL_INT_FRAC_SW		BIT(8)
#define  AUPLL_ICP_1U			GENMASK(7, 6)
#define  AUPLL_ICP_5U			GENMASK(5, 4)
#define AUPLL_CFG3			0x0c
#define  AUPLL_RZ			GENMASK(18, 16)
#define  AUPLL_CZ			GENMASK(15, 14)
#define  AUPLL_C3			GENMASK(13, 12)
#define  AUPLL_R4_SHORT			BIT(8)
#define  AUPLL_C4_EN			BIT(0)
#define AUPLL_CFG4			0x10
#define  AUPLL_SEL_SAMPLE_CLK		GENMASK(1, 0)
#define AUPLL_CFG5			0x14
#define  AUPLL_VCO_SPEED		GENMASK(2, 0)
#define AUPLL_CFG6			0x18
#define  AUPLL_SDM_BYPASS		BIT(24)
#define  AUPLL_SDMIN			GENMASK(18, 0)
#define AUPLL_CFG8			0x20
#define  AUPLL_EN_DIV6			BIT(6)
#define  AUPLL_EN_DIV5			BIT(5)
#define  AUPLL_EN_DIV2P5		BIT(2)
#define  AUPLL_EN_DIV2			BIT(1)
#define  AUPLL_EN_DIV1			BIT(0)

#define AUPLL_SDMIN_FRAC_BITS		11

struct bl808_aupll_cfg {
	unsigned long rate;
	unsigned int postdiv;
};

/* 512 times 48 kHz and 44.1 kHz, the VCO is at 442.368 and 451.584 MHz */
static const struct bl808_aupll_cfg bl808_aupll_cfgs[] = {
	{ 24576000, 18 },
	{ 22579200, 20 },
};

struct bl808_aupll {
	struct clk_hw hw;
	void __iomem *base;
	const struct bl808_aupll_cfg *cfg;
};

static struct bl808_aupll *to_bl808_aupll(struct clk_hw *hw)
{
	return container_of(hw, struct bl808_aupll, hw);
}

static void bl808_aupll_update(struct bl808_aupll *pll, unsigned int reg,
			       u32 mask, u32 val)
{
	u32 tmp = readl(pll->base + reg);

	writel((tmp & ~mask) | val, pll->base + reg);
}

/* Reset pulse, active low */
static void bl808_aupll_pulse(struct bl808_aupll *pll, u32 bit)
{
	bl808_aupll_update(pll, AUPLL_CFG0, bit, bit);
	udelay(2);
	bl808_aupll_update(pll, AUPLL_CFG0, bit, 0);
	udelay(2);
	bl808_aupll_update(pll, AUPLL_CFG0, bit, bit);
}

static unsigned int bl808_aupll_refdiv(unsigned long parent_rate)
{
	return parent_rate >= 32000000 ? 4 : 2;
}

static u32 bl808_aupll_sdmin(const struct bl808_aupll_cfg *cfg,
			     unsigned long parent_rate)
{
	unsigned int refdiv = bl808_aupll_refdiv(parent_rate);
	u64 vco = (u64)cfg->rate * cfg->postdiv;

	return DIV_ROUND_CLOSEST_ULL((vco * refdiv) << AUPLL_SDMIN_FRAC_BITS,
				     parent_rate);
}

/* The real rate, a few ppm away from the nominal one */
static unsigned long bl808_aupll_rate(const struct bl808_aupll_cfg *cfg,
				      unsigned long parent_rate)
{
	u64 rate = (u64)parent_rate * bl808_aupll_sdmin(cfg, parent_rate);
	u32 div = bl808_aupll_refdiv(parent_rate) * cfg->postdiv;

	return DIV_ROUND_CLOSEST_ULL(rate >> AUPLL_SDMIN_FRAC_BITS, div);
}

static const struct bl808_aupll_cfg *bl808_aupll_find(unsigned long rate)
{
	const struct bl808_aupll_cfg *best = &bl808_aupll_cfgs[0];
	unsigned int i;

	for (i = 1; i < ARRAY_SIZE(bl808_aupll_cfgs); i++) {
		if (abs_diff(bl808_aupll_cfgs[i].rate, rate) <
		    abs_diff(best->rate, rate))
			best = &bl808_aupll_cfgs[i];
	}

	return best;
}

static void bl808_aupll_unprepare(struct clk_hw *hw)
{
	struct bl808_aupll *pll = to_bl808_aupll(hw);

	bl808_aupll_update(pll, AUPLL_CFG0, AUPLL_PU, 0);
	bl808_aupll_update(pll, AUPLL_CFG0, AUPLL_PU_SFREG, 0);
}

static int bl808_aupll_prepare(struct clk_hw *hw)
{
	unsigned long parent_rate = clk_hw_get_rate(clk_hw_get_parent(hw));
	struct bl808_aupll *pll = to_bl808_aupll(hw);

	bl808_aupll_unprepare(hw);

	bl808_aupll_update(pll, AUPLL_CFG1, AUPLL_REFCLK_SEL | AUPLL_REFDIV,
			   FIELD_PREP(AUPLL_REFCLK_SEL, AUPLL_REFCLK_SEL_XTAL) |
			   FIELD_PREP(AUPLL_REFDIV, bl808_aupll_refdiv(parent_rate)));
	bl808_aupll_update(pll, AUPLL_CFG2,
			   AUPLL_INT_FRAC_SW | AUPLL_ICP_1U | AUPLL_ICP_5U,
			   AUPLL_INT_FRAC_SW | FIELD_PREP(AUPLL_ICP_1U, 1));
	bl808_aupll_update(pll, AUPLL_CFG3,
			   AUPLL_RZ | AUPLL_CZ | AUPLL_C3 | AUPLL_R4_SHORT |
			   AUPLL_C4_EN,
			   FIELD_PREP(AUPLL_RZ, 5) | FIELD_PREP(AUPLL_CZ, 2) |
			   FIELD_PREP(AUPLL_C3, 2) | AUPLL_C4_EN);
	bl808_aupll_update(pll, AUPLL_CFG4, AUPLL_SEL_SAMPLE_CLK,
			   FIELD_PREP(AUPLL_SEL_SAMPLE_CLK, 1));
	bl808_aupll_update(pll, AUPLL_CFG5, AUPLL_VCO_SPEED,
			   FIELD_PREP(AUPLL_VCO_SPEED, 3));
	bl808_aupll_update(pll, AUPLL_CFG6, AUPLL_SDM_BYPASS | AUPLL_SDMIN,
			   FIELD_PREP(AUPLL_SDMIN,
				      bl808_aupll_sdmin(pll->cfg, parent_rate)));

	/* The regulator first, then the PLL */
	bl808_aupll_update(pll, AUPLL_CFG0, AUPLL_PU_SFREG, AUPLL_PU_SFREG);
	udelay(3);
	bl808_aupll_update(pll, AUPLL_CFG0, AUPLL_PU, AUPLL_PU);
	udelay(3);

	bl808_aupll_pulse(pll, AUPLL_SDM_RSTB);
	bl808_aupll_pulse(pll, AUPLL_FBDV_RSTB);

	bl808_aupll_update(pll, AUPLL_CFG1, AUPLL_POSTDIV,
			   FIELD_PREP(AUPLL_POSTDIV, pll->cfg->postdiv));
	bl808_aupll_update(pll, AUPLL_CFG8, 0,
			   AUPLL_EN_DIV1 | AUPLL_EN_DIV2 | AUPLL_EN_DIV2P5 |
			   AUPLL_EN_DIV5 | AUPLL_EN_DIV6);

	/* There is no lock flag */
	usleep_range(75, 150);

	return 0;
}

static unsigned long bl808_aupll_recalc_rate(struct clk_hw *hw,
					     unsigned long parent_rate)
{
	return bl808_aupll_rate(to_bl808_aupll(hw)->cfg, parent_rate);
}

static int bl808_aupll_determine_rate(struct clk_hw *hw,
				      struct clk_rate_request *req)
{
	req->rate = bl808_aupll_rate(bl808_aupll_find(req->rate),
				     req->best_parent_rate);

	return 0;
}

/* CLK_SET_RATE_GATE ensures that the PLL is off, prepare writes the registers */
static int bl808_aupll_set_rate(struct clk_hw *hw, unsigned long rate,
				unsigned long parent_rate)
{
	to_bl808_aupll(hw)->cfg = bl808_aupll_find(rate);

	return 0;
}

/*
 * No is_prepared: the PLL could be on at boot because the boot ROM uses it for
 * the flash, and it must not be turned off as unused then.
 */
static const struct clk_ops bl808_aupll_ops = {
	.prepare	= bl808_aupll_prepare,
	.unprepare	= bl808_aupll_unprepare,
	.recalc_rate	= bl808_aupll_recalc_rate,
	.determine_rate	= bl808_aupll_determine_rate,
	.set_rate	= bl808_aupll_set_rate,
};

static int bl808_aupll_probe(struct platform_device *pdev)
{
	const struct clk_parent_data parent = { .index = 0 };
	const struct clk_init_data init = {
		.name		= "audio_pll",
		.ops		= &bl808_aupll_ops,
		.parent_data	= &parent,
		.num_parents	= 1,
		.flags		= CLK_SET_RATE_GATE,
	};
	struct device *dev = &pdev->dev;
	struct bl808_aupll *pll;
	int ret;

	pll = devm_kzalloc(dev, sizeof(*pll), GFP_KERNEL);
	if (!pll)
		return -ENOMEM;

	pll->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(pll->base))
		return PTR_ERR(pll->base);

	pll->cfg = &bl808_aupll_cfgs[0];
	pll->hw.init = &init;

	ret = devm_clk_hw_register(dev, &pll->hw);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register the PLL\n");

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &pll->hw);
}

static const struct of_device_id bl808_aupll_of_match[] = {
	{ .compatible = "bflb,bl808-audio-pll" },
	{ }
};

static struct platform_driver bl808_aupll_driver = {
	.probe = bl808_aupll_probe,
	.driver = {
		.name = "bl808-audio-pll",
		.of_match_table = bl808_aupll_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(bl808_aupll_driver);
