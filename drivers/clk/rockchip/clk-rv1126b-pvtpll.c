// SPDX-License-Identifier: GPL-2.0
/*
 * Rockchip RV1126B PVTPLL clock driver
 *
 * A PVTPLL is a ring oscillator built from the same cells as the logic it
 * clocks. Its frequency is set by the length of the ring and follows the
 * supply voltage, so the rates below are only reached at the voltage of
 * the matching operating point.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk-provider.h>
#include <linux/hw_bitfield.h>
#include <linux/io.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/nvmem-consumer.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/units.h>

#define PVTPLL_GCK_CFG			0x20
#define PVTPLL_GCK_START		BIT(0)
#define PVTPLL_GCK_EN			BIT(1)
#define PVTPLL_GCK_MODE			BIT(5)
#define PVTPLL_GCK_LEN			0x24
#define PVTPLL_GCK_RING_LEN		GENMASK(8, 0)
#define PVTPLL_GCK_RING_SEL		GENMASK(12, 10)
/* Measured frequency, in MHz */
#define PVTPLL_GCK_CNT_AVG		0x54

struct rv1126b_pvtpll_rate {
	unsigned long rate;
	u16 ring_sel;
	u16 length;
};

struct rv1126b_pvtpll_data {
	const char *name;
	const struct rv1126b_pvtpll_rate *rates;
	unsigned int num_rates;
};

struct rv1126b_pvtpll {
	struct clk_hw hw;
	void __iomem *base;
	struct rv1126b_pvtpll_rate *rates;
	unsigned int num_rates;
	/* Rate of the last setting made here, 0 before the first one */
	unsigned long rate;
};

/* Factory data: ring cells to add between two frequencies given in MHz */
struct rv1126b_pvtpll_otp {
	__le16 min_freq;
	__le16 max_freq;
	u8 volt;
	u8 length;
} __packed;

static inline struct rv1126b_pvtpll *to_rv1126b_pvtpll(struct clk_hw *hw)
{
	return container_of(hw, struct rv1126b_pvtpll, hw);
}

/* Highest rate first */
static const struct rv1126b_pvtpll_rate rv1126b_core_pvtpll_rates[] = {
	{ 1608000000, 0, 30 },
	{ 1512000000, 0, 30 },
	{ 1416000000, 0, 34 },
	{ 1296000000, 0, 38 },
	{ 1200000000, 0, 38 },
	{ 1008000000, 0, 52 },
	{  816000000, 0, 84 },
};

static const struct rv1126b_pvtpll_rate *
rv1126b_pvtpll_find_rate(struct rv1126b_pvtpll *pvtpll, unsigned long rate)
{
	unsigned int i;

	/* The highest rate that is not above the requested one */
	for (i = 0; i < pvtpll->num_rates; i++)
		if (pvtpll->rates[i].rate <= rate)
			return &pvtpll->rates[i];

	return &pvtpll->rates[pvtpll->num_rates - 1];
}

static unsigned long rv1126b_pvtpll_recalc_rate(struct clk_hw *hw,
						unsigned long parent_rate)
{
	struct rv1126b_pvtpll *pvtpll = to_rv1126b_pvtpll(hw);

	if (pvtpll->rate)
		return pvtpll->rate;

	/* Still as the boot code left it: report what the counter measures */
	return (unsigned long)readl(pvtpll->base + PVTPLL_GCK_CNT_AVG) *
	       HZ_PER_MHZ;
}

static int rv1126b_pvtpll_determine_rate(struct clk_hw *hw,
					 struct clk_rate_request *req)
{
	struct rv1126b_pvtpll *pvtpll = to_rv1126b_pvtpll(hw);

	req->rate = rv1126b_pvtpll_find_rate(pvtpll, req->rate)->rate;

	return 0;
}

static int rv1126b_pvtpll_set_rate(struct clk_hw *hw, unsigned long rate,
				   unsigned long parent_rate)
{
	struct rv1126b_pvtpll *pvtpll = to_rv1126b_pvtpll(hw);
	const struct rv1126b_pvtpll_rate *r;

	r = rv1126b_pvtpll_find_rate(pvtpll, rate);

	/* The upper half of each register is the write mask of the lower */
	writel(FIELD_PREP_WM16(PVTPLL_GCK_RING_SEL, r->ring_sel),
	       pvtpll->base + PVTPLL_GCK_LEN);
	writel(FIELD_PREP_WM16(PVTPLL_GCK_RING_LEN, r->length),
	       pvtpll->base + PVTPLL_GCK_LEN);
	writel(FIELD_PREP_WM16(PVTPLL_GCK_EN, 1) |
	       FIELD_PREP_WM16(PVTPLL_GCK_MODE, 1),
	       pvtpll->base + PVTPLL_GCK_CFG);
	writel(FIELD_PREP_WM16(PVTPLL_GCK_START, 1),
	       pvtpll->base + PVTPLL_GCK_CFG);

	pvtpll->rate = r->rate;

	return 0;
}

static const struct clk_ops rv1126b_pvtpll_ops = {
	.recalc_rate = rv1126b_pvtpll_recalc_rate,
	.determine_rate = rv1126b_pvtpll_determine_rate,
	.set_rate = rv1126b_pvtpll_set_rate,
};

static int rv1126b_pvtpll_apply_otp(struct device *dev,
				    struct rv1126b_pvtpll *pvtpll)
{
	struct rv1126b_pvtpll_otp otp;
	struct nvmem_cell *cell;
	unsigned long min, max;
	unsigned int i;
	size_t len;
	void *buf;

	cell = devm_nvmem_cell_get(dev, "opp-info");
	if (IS_ERR(cell)) {
		if (PTR_ERR(cell) == -ENOENT)
			return 0;
		return dev_err_probe(dev, PTR_ERR(cell),
				     "failed to get the opp-info cell\n");
	}

	buf = nvmem_cell_read(cell, &len);
	if (IS_ERR(buf))
		return dev_err_probe(dev, PTR_ERR(buf),
				     "failed to read the opp-info cell\n");

	if (len != sizeof(otp)) {
		kfree(buf);
		return dev_err_probe(dev, -EINVAL,
				     "opp-info cell of %zu bytes\n", len);
	}

	memcpy(&otp, buf, sizeof(otp));
	kfree(buf);

	if (!otp.length)
		return 0;

	min = (unsigned long)le16_to_cpu(otp.min_freq) * HZ_PER_MHZ;
	max = (unsigned long)le16_to_cpu(otp.max_freq) * HZ_PER_MHZ;

	for (i = 0; i < pvtpll->num_rates; i++) {
		struct rv1126b_pvtpll_rate *r = &pvtpll->rates[i];

		if (r->rate < min || r->rate > max)
			continue;

		r->length = min_t(unsigned int, r->length + otp.length,
				  FIELD_MAX(PVTPLL_GCK_RING_LEN));
	}

	dev_dbg(dev, "%u ring cells added from %lu to %lu Hz\n",
		otp.length, min, max);

	return 0;
}

static int rv1126b_pvtpll_probe(struct platform_device *pdev)
{
	const struct rv1126b_pvtpll_data *data;
	struct device *dev = &pdev->dev;
	struct clk_init_data init = {};
	struct rv1126b_pvtpll *pvtpll;
	int ret;

	data = device_get_match_data(dev);
	if (!data)
		return -EINVAL;

	pvtpll = devm_kzalloc(dev, sizeof(*pvtpll), GFP_KERNEL);
	if (!pvtpll)
		return -ENOMEM;

	pvtpll->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(pvtpll->base))
		return PTR_ERR(pvtpll->base);

	/* The factory data changes the table, so each device has its own */
	pvtpll->rates = devm_kmemdup_array(dev, data->rates, data->num_rates,
					   sizeof(*data->rates), GFP_KERNEL);
	if (!pvtpll->rates)
		return -ENOMEM;
	pvtpll->num_rates = data->num_rates;

	ret = rv1126b_pvtpll_apply_otp(dev, pvtpll);
	if (ret)
		return ret;

	/* The clock controller refers to this clock by its name */
	init.name = data->name;
	init.ops = &rv1126b_pvtpll_ops;
	pvtpll->hw.init = &init;

	ret = devm_clk_hw_register(dev, &pvtpll->hw);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register the clock\n");

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get,
					   &pvtpll->hw);
}

static const struct rv1126b_pvtpll_data rv1126b_core_pvtpll_data = {
	.name = "clk_core_pvtpll",
	.rates = rv1126b_core_pvtpll_rates,
	.num_rates = ARRAY_SIZE(rv1126b_core_pvtpll_rates),
};

static const struct of_device_id rv1126b_pvtpll_of_match[] = {
	{
		.compatible = "rockchip,rv1126b-core-pvtpll",
		.data = &rv1126b_core_pvtpll_data,
	},
	{ }
};

static struct platform_driver rv1126b_pvtpll_driver = {
	.probe = rv1126b_pvtpll_probe,
	.driver = {
		.name = "rv1126b-pvtpll",
		.of_match_table = rv1126b_pvtpll_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(rv1126b_pvtpll_driver);
