// SPDX-License-Identifier: GPL-2.0-only
/*
 * D-Robotics X5 DDR frequency scaling
 *
 * The DDR rate is switched by the trusted firmware, which also reports the
 * rates the board can use.
 */

#include <linux/arm-smccc.h>
#include <linux/cpu.h>
#include <linux/devfreq.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/units.h>

#define X5_SIP_DDR_DVFS_SET		0xc2000000
#define X5_SIP_DDR_DVFS_GET		0xc2000001
#define X5_SIP_DDR_DVFS_GET_FREQ_COUNT	0xc2000010
#define X5_SIP_DDR_DVFS_GET_FREQ_INFO	0xc2000011

#define X5_DDRC_MAX_FREQS		16

struct x5_ddrc {
	struct devfreq_dev_profile profile;
	struct devfreq *devfreq;
	unsigned long rate;
};

/* The firmware works in MT/s */
static unsigned long x5_ddrc_smc(unsigned long fid, unsigned long arg)
{
	struct arm_smccc_res res;

	arm_smccc_smc(fid, arg, 0, 0, 0, 0, 0, 0, &res);

	return res.a0;
}

static void x5_ddrc_set_rate(unsigned long rate)
{
	struct arm_smccc_res res;
	unsigned long flags;
	u32 online = 0;
	int cpu;

	/*
	 * The firmware holds the other online CPUs while it retrains the
	 * DDR, so keep the set of online CPUs stable during the switch.
	 */
	cpus_read_lock();
	for_each_online_cpu(cpu)
		online |= BIT(cpu);

	local_irq_save(flags);
	arm_smccc_smc(X5_SIP_DDR_DVFS_SET, rate / HZ_PER_MHZ, online,
		      0, 0, 0, 0, 0, &res);
	local_irq_restore(flags);
	cpus_read_unlock();
}

static int x5_ddrc_target(struct device *dev, unsigned long *freq, u32 flags)
{
	struct x5_ddrc *ddrc = dev_get_drvdata(dev);
	struct dev_pm_opp *opp;
	unsigned long rate;

	opp = devfreq_recommended_opp(dev, freq, flags);
	if (IS_ERR(opp))
		return PTR_ERR(opp);

	rate = dev_pm_opp_get_freq(opp);
	dev_pm_opp_put(opp);

	if (rate != ddrc->rate) {
		x5_ddrc_set_rate(rate);
		ddrc->rate = rate;
	}

	*freq = rate;

	return 0;
}

static int x5_ddrc_get_cur_freq(struct device *dev, unsigned long *freq)
{
	struct x5_ddrc *ddrc = dev_get_drvdata(dev);

	*freq = ddrc->rate;

	return 0;
}

static void x5_ddrc_exit(struct device *dev)
{
	dev_pm_opp_remove_all_dynamic(dev);
}

static int x5_ddrc_add_opps(struct device *dev)
{
	long count, mts;
	int i, ret;

	/* Firmware without DDR scaling answers SMCCC_RET_NOT_SUPPORTED */
	count = x5_ddrc_smc(X5_SIP_DDR_DVFS_GET_FREQ_COUNT, 0);
	if (count <= 0 || count > X5_DDRC_MAX_FREQS)
		return -ENODEV;

	for (i = 0; i < count; i++) {
		mts = x5_ddrc_smc(X5_SIP_DDR_DVFS_GET_FREQ_INFO, i);
		if (mts <= 0)
			return -ENODEV;

		ret = dev_pm_opp_add(dev, mts * HZ_PER_MHZ, 0);
		if (ret && ret != -EEXIST)
			return ret;
	}

	return 0;
}

static int x5_ddrc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct x5_ddrc *ddrc;
	long mts;
	int ret;

	ddrc = devm_kzalloc_obj(dev, *ddrc);
	if (!ddrc)
		return -ENOMEM;

	platform_set_drvdata(pdev, ddrc);

	ret = x5_ddrc_add_opps(dev);
	if (ret) {
		dev_pm_opp_remove_all_dynamic(dev);
		return dev_err_probe(dev, ret,
				     "firmware gives no DDR rates\n");
	}

	mts = x5_ddrc_smc(X5_SIP_DDR_DVFS_GET, 0);
	if (mts <= 0) {
		dev_pm_opp_remove_all_dynamic(dev);
		return dev_err_probe(dev, -ENODEV,
				     "firmware gives no current DDR rate\n");
	}
	ddrc->rate = mts * HZ_PER_MHZ;

	ddrc->profile.initial_freq = ddrc->rate;
	ddrc->profile.target = x5_ddrc_target;
	ddrc->profile.get_cur_freq = x5_ddrc_get_cur_freq;
	ddrc->profile.exit = x5_ddrc_exit;
	ddrc->profile.is_cooling_device = true;

	ddrc->devfreq = devm_devfreq_add_device(dev, &ddrc->profile,
						DEVFREQ_GOV_USERSPACE, NULL);
	if (IS_ERR(ddrc->devfreq)) {
		dev_pm_opp_remove_all_dynamic(dev);
		return dev_err_probe(dev, PTR_ERR(ddrc->devfreq),
				     "failed to add the devfreq device\n");
	}

	return 0;
}

static const struct of_device_id x5_ddrc_of_match[] = {
	{ .compatible = "d-robotics,x5-ddrc" },
	{ }
};
MODULE_DEVICE_TABLE(of, x5_ddrc_of_match);

static struct platform_driver x5_ddrc_driver = {
	.probe = x5_ddrc_probe,
	.driver = {
		.name = "x5-ddrc-devfreq",
		.of_match_table = x5_ddrc_of_match,
	},
};
module_platform_driver(x5_ddrc_driver);

MODULE_DESCRIPTION("D-Robotics X5 DDR frequency scaling");
MODULE_LICENSE("GPL");
