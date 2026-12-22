// SPDX-License-Identifier: GPL-2.0-only
/*
 * D-Robotics X5 power domain driver
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>

#include <linux/soc/d-robotics/x5-noc.h>

#include <dt-bindings/power/d-robotics,x5-power.h>

/* Power control unit (PCU), one for each domain */
#define X5_PCU_REQ			0x00
#define X5_PCU_REQ_OFF			(BIT(5) | BIT(0))
#define X5_PCU_REQ_ON			BIT(4)
#define X5_PCU_PUP_TIM			0x08
#define X5_PCU_PUP_TIM_VAL		0x19000000
#define X5_PCU_CNT_SCA_TIM		0x0c
#define X5_PCU_CNT_SCA_TIM_VAL		(0x4 << 20)
#define X5_PCU_CKT_TIM			0x10
#define X5_PCU_CKT_TIM_VAL		0x1919
#define X5_PCU_DONE_TIM			0x14
#define X5_PCU_DONE_TIM_VAL		0x36
#define X5_PCU_STATUS			0x18
#define X5_PCU_STATUS_OFF		BIT(1)
#define X5_PCU_STATUS_ON		BIT(0)

#define X5_PCU_GPU			0x780

#define X5_MEM_REPAIR			0x1020
#define X5_MEM_REPAIR_GO		BIT(19)
#define X5_MEM_REPAIR_ALL_DONE		BIT(18)
#define X5_MEM_REPAIR_GPU		BIT(16)

/* Low power interface (Q-channel) of the APB slave ports, in the NoC syscon */
#define X5_NOC_APB_QREQ			0x1000
#define X5_NOC_APB_QACCEPT		0x1004
#define X5_NOC_APB_GPU			GENMASK(4, 3)

#define X5_PD_POLL_US			10
#define X5_PD_TIMEOUT_US		3000

struct x5_pd {
	struct generic_pm_domain genpd;
	struct device *dev;
	void __iomem *base;
	struct regmap *noc;
	struct regulator *supply;
	struct clk_bulk_data clks[2];
};

static struct x5_pd *to_x5_pd(struct generic_pm_domain *genpd)
{
	return container_of(genpd, struct x5_pd, genpd);
}

static int x5_pd_pcu_switch(struct x5_pd *pd, bool on)
{
	void __iomem *pcu = pd->base + X5_PCU_GPU;
	u32 status = on ? X5_PCU_STATUS_ON : X5_PCU_STATUS_OFF;
	u32 val;

	/* Clear the sticky status bit of the previous transition */
	writel(status, pcu + X5_PCU_STATUS);
	writel(on ? X5_PCU_REQ_ON : X5_PCU_REQ_OFF, pcu + X5_PCU_REQ);

	return readl_poll_timeout(pcu + X5_PCU_STATUS, val, val & status,
				  X5_PD_POLL_US, X5_PD_TIMEOUT_US);
}

static int x5_pd_apb_connect(struct x5_pd *pd, bool connect)
{
	u32 target = connect ? X5_NOC_APB_GPU : 0;
	u32 val;
	int ret;

	ret = regmap_update_bits(pd->noc, X5_NOC_APB_QREQ, X5_NOC_APB_GPU, target);
	if (ret)
		return ret;

	return regmap_read_poll_timeout(pd->noc, X5_NOC_APB_QACCEPT, val,
					(val & X5_NOC_APB_GPU) == target,
					X5_PD_POLL_US, X5_PD_TIMEOUT_US);
}

static int x5_pd_wait_mem_repair(struct x5_pd *pd, bool on)
{
	u32 mask = X5_MEM_REPAIR_GPU;
	u32 target;
	u32 val;

	if (on)
		mask |= X5_MEM_REPAIR_GO | X5_MEM_REPAIR_ALL_DONE;
	target = on ? mask : 0;

	return readl_poll_timeout(pd->base + X5_MEM_REPAIR, val,
				  (val & mask) == target,
				  X5_PD_POLL_US, X5_PD_TIMEOUT_US);
}

static void x5_pd_set_timings(struct x5_pd *pd)
{
	void __iomem *pcu = pd->base + X5_PCU_GPU;

	writel(X5_PCU_CNT_SCA_TIM_VAL, pcu + X5_PCU_CNT_SCA_TIM);
	writel(readl(pcu + X5_PCU_PUP_TIM) | X5_PCU_PUP_TIM_VAL, pcu + X5_PCU_PUP_TIM);
	writel(readl(pcu + X5_PCU_CKT_TIM) | X5_PCU_CKT_TIM_VAL, pcu + X5_PCU_CKT_TIM);
	writel(readl(pcu + X5_PCU_DONE_TIM) | X5_PCU_DONE_TIM_VAL, pcu + X5_PCU_DONE_TIM);
}

static int x5_pd_power_on(struct generic_pm_domain *genpd)
{
	struct x5_pd *pd = to_x5_pd(genpd);
	int ret;

	ret = regulator_enable(pd->supply);
	if (ret)
		return ret;

	/* The clocks have to run while the domain changes state */
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(pd->clks), pd->clks);
	if (ret)
		goto err_regulator;

	x5_pd_set_timings(pd);

	ret = x5_pd_pcu_switch(pd, true);
	if (ret)
		goto err_clk;

	ret = x5_pd_apb_connect(pd, true);
	if (ret)
		goto err_pcu;

	ret = x5_noc_set_idle(pd->noc, X5_NOC_PORT_PD_GPU, false);
	if (ret)
		goto err_apb;

	ret = x5_pd_wait_mem_repair(pd, true);
	if (ret)
		goto err_noc;

	clk_bulk_disable_unprepare(ARRAY_SIZE(pd->clks), pd->clks);

	return 0;

err_noc:
	x5_noc_set_idle(pd->noc, X5_NOC_PORT_PD_GPU, true);
err_apb:
	x5_pd_apb_connect(pd, false);
err_pcu:
	x5_pd_pcu_switch(pd, false);
err_clk:
	clk_bulk_disable_unprepare(ARRAY_SIZE(pd->clks), pd->clks);
err_regulator:
	regulator_disable(pd->supply);
	dev_err(pd->dev, "failed to power on the %s domain: %d\n", genpd->name, ret);

	return ret;
}

static int x5_pd_power_off(struct generic_pm_domain *genpd)
{
	struct x5_pd *pd = to_x5_pd(genpd);
	int ret;

	ret = x5_noc_set_idle(pd->noc, X5_NOC_PORT_PD_GPU, true);
	if (ret)
		goto err_noc;

	ret = x5_pd_apb_connect(pd, false);
	if (ret)
		goto err_apb;

	ret = x5_pd_pcu_switch(pd, false);
	if (ret)
		goto err_pcu;

	/* Wait for the GPU memory status to clear before removing power. */
	ret = x5_pd_wait_mem_repair(pd, false);
	if (ret)
		goto err_pcu;

	ret = regulator_disable(pd->supply);
	if (ret)
		goto err_pcu;

	return 0;

err_pcu:
	x5_pd_pcu_switch(pd, true);
err_apb:
	x5_pd_apb_connect(pd, true);
err_noc:
	x5_noc_set_idle(pd->noc, X5_NOC_PORT_PD_GPU, false);
	dev_err(pd->dev, "failed to power off the %s domain: %d\n", genpd->name, ret);

	return ret;
}

static int x5_pd_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct genpd_onecell_data *data;
	struct x5_pd *pd;
	int ret;

	pd = devm_kzalloc_obj(dev, *pd);
	if (!pd)
		return -ENOMEM;

	data = devm_kzalloc_obj(dev, *data);
	if (!data)
		return -ENOMEM;

	data->num_domains = X5_PD_GPU + 1;
	data->domains = devm_kcalloc(dev, data->num_domains, sizeof(*data->domains),
				     GFP_KERNEL);
	if (!data->domains)
		return -ENOMEM;

	pd->dev = dev;
	pd->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(pd->base))
		return PTR_ERR(pd->base);

	pd->noc = syscon_regmap_lookup_by_phandle(dev->of_node, "d-robotics,noc");
	if (IS_ERR(pd->noc))
		return dev_err_probe(dev, PTR_ERR(pd->noc),
				     "failed to get the NoC syscon\n");

	pd->clks[0].id = "gpu-apb";
	pd->clks[1].id = "gpu-core";
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(pd->clks), pd->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get the clocks\n");

	pd->supply = devm_regulator_get(dev, "gpu");
	if (IS_ERR(pd->supply))
		return dev_err_probe(dev, PTR_ERR(pd->supply),
				     "failed to get the GPU supply\n");

	pd->genpd.name = "gpu";
	pd->genpd.power_on = x5_pd_power_on;
	pd->genpd.power_off = x5_pd_power_off;

	/* The boot firmware leaves the domain off */
	ret = pm_genpd_init(&pd->genpd, NULL, true);
	if (ret)
		return ret;

	data->domains[X5_PD_GPU] = &pd->genpd;

	ret = of_genpd_add_provider_onecell(dev->of_node, data);
	if (ret)
		pm_genpd_remove(&pd->genpd);

	return ret;
}

static const struct of_device_id x5_pd_of_match[] = {
	{ .compatible = "d-robotics,x5-power-controller" },
	{ /* sentinel */ }
};

static struct platform_driver x5_pd_driver = {
	.probe = x5_pd_probe,
	.driver = {
		.name = "x5-pm-domains",
		.of_match_table = x5_pd_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(x5_pd_driver);
