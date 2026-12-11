// SPDX-License-Identifier: GPL-2.0
/* Copyright 2019 Collabora ltd. */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/devfreq.h>
#include <linux/devfreq_cooling.h>
#include <linux/nvmem-consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>

#include <drm/drm_print.h>

#include "panfrost_device.h"
#include "panfrost_devfreq.h"

static void panfrost_devfreq_update_utilization(struct panfrost_devfreq *pfdevfreq)
{
	ktime_t now, last;

	now = ktime_get();
	last = pfdevfreq->time_last_update;

	if (pfdevfreq->busy_count > 0)
		pfdevfreq->busy_time += ktime_sub(now, last);
	else
		pfdevfreq->idle_time += ktime_sub(now, last);

	pfdevfreq->time_last_update = now;
}

static int panfrost_devfreq_target(struct device *dev, unsigned long *freq,
				   u32 flags)
{
	struct panfrost_device *pfdev = dev_get_drvdata(dev);
	struct dev_pm_opp *opp;
	int err;

	opp = devfreq_recommended_opp(dev, freq, flags);
	if (IS_ERR(opp))
		return PTR_ERR(opp);
	dev_pm_opp_put(opp);

	err = dev_pm_opp_set_rate(dev, *freq);
	if (!err)
		pfdev->pfdevfreq.current_frequency = *freq;

	return err;
}

static void panfrost_devfreq_reset(struct panfrost_devfreq *pfdevfreq)
{
	pfdevfreq->busy_time = 0;
	pfdevfreq->idle_time = 0;
	pfdevfreq->time_last_update = ktime_get();
}

static int panfrost_devfreq_get_dev_status(struct device *dev,
					   struct devfreq_dev_status *status)
{
	struct panfrost_device *pfdev = dev_get_drvdata(dev);
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;
	unsigned long irqflags;

	status->current_frequency = clk_get_rate(pfdev->clock);

	spin_lock_irqsave(&pfdevfreq->lock, irqflags);

	panfrost_devfreq_update_utilization(pfdevfreq);

	status->total_time = ktime_to_ns(ktime_add(pfdevfreq->busy_time,
						   pfdevfreq->idle_time));

	status->busy_time = ktime_to_ns(pfdevfreq->busy_time);

	panfrost_devfreq_reset(pfdevfreq);

	spin_unlock_irqrestore(&pfdevfreq->lock, irqflags);

	dev_dbg(pfdev->base.dev, "busy %lu total %lu %lu %% freq %lu MHz\n",
		status->busy_time, status->total_time,
		status->busy_time * 100 / MAX(status->total_time, 1),
		status->current_frequency / 1000 / 1000);

	return 0;
}

static struct devfreq_dev_profile panfrost_devfreq_profile = {
	.timer = DEVFREQ_TIMER_DELAYED,
	.polling_ms = 50, /* ~3 frames */
	.target = panfrost_devfreq_target,
	.get_dev_status = panfrost_devfreq_get_dev_status,
};

static int panfrost_read_speedbin(struct device *dev)
{
	u32 val;
	int ret;

	ret = nvmem_cell_read_variable_le_u32(dev, "speed-bin", &val);
	if (ret) {
		/*
		 * -ENOENT means that this platform doesn't support speedbins
		 * as it didn't declare any speed-bin nvmem: in this case, we
		 * keep going without it; any other error means that we are
		 * supposed to read the bin value, but we failed doing so.
		 */
		if (ret != -ENOENT && ret != -EOPNOTSUPP) {
			DRM_DEV_ERROR(dev, "Cannot read speed-bin (%d).", ret);
			return ret;
		}

		return 0;
	}
	DRM_DEV_DEBUG(dev, "Using speed-bin = 0x%x\n", val);

	return devm_pm_opp_set_supported_hw(dev, &val, 1);
}

/*
 * MT6893 with the GPU rails in DT (Retroid Pocket 4 Pro): two supplies per
 * OPP, "mali" (MT6315 VGPU buck) and "sram" (MT6359 vsram_others), and a
 * clock that may only be retuned with the GPU parked off mfgpll.
 *
 * Voltages follow the vendor gpufreq driver (mt6893 __mt_gpufreq_volt_switch):
 * rising = VSRAM first, then VGPU; falling = VGPU first, then VSRAM; the
 * settle time is delta / 12.5 mV/us (rising) or delta / 5 mV/us (falling)
 * + 9 us, and -100 mV <= VSRAM - VGPU <= +300 mV must hold in every OPP.
 * The OPP core sets the voltages before the clock when scaling up and after
 * it when scaling down.
 */
/*
 * rp4pro: log the first dvfs_log real GPU clock changes (time-stamps the
 * 350 -> 836 MHz ramp against the first fault in the live log).  0 = off.
 */
static int panfrost_dvfs_log = 200;
module_param_named(dvfs_log, panfrost_dvfs_log, int, 0644);
MODULE_PARM_DESC(dvfs_log, "Log this many more GPU clock changes (diagnostic)");

/*
 * rp4pro image 20 (research/gpu-bringup.md s12, H12d): extra VGPU margin.
 * The DT table is the stock signoff voltage (the stock kernel runs it minus
 * the aging margin, then PTPOD/EEM moves it per unit and temperature; none
 * of that runs here).  vgpu_boost_uv (0..50000, 6.25 mV steps) is added to
 * every OPP at or above vgpu_boost_min_mhz, capped by the rail constraint
 * (800 mV in the image 20 DT = the stock MT6893 886 MHz signoff); VSRAM
 * then follows the vendor rule vsram = max(table vsram, vgpu).  Takes
 * effect at the next OPP change.
 */
static unsigned int panfrost_vgpu_boost_uv;
module_param_named(vgpu_boost_uv, panfrost_vgpu_boost_uv, uint, 0644);
MODULE_PARM_DESC(vgpu_boost_uv, "MT6893: add this many uV (max 50000, 6250 steps) to VGPU at OPPs >= vgpu_boost_min_mhz (default 0)");
static unsigned int panfrost_vgpu_boost_min_mhz;
module_param_named(vgpu_boost_min_mhz, panfrost_vgpu_boost_min_mhz, uint, 0644);
MODULE_PARM_DESC(vgpu_boost_min_mhz, "MT6893: lowest OPP (MHz) that gets vgpu_boost_uv (default 0 = all)");

static void mt6893_boost(struct device *dev, struct regulator **regs,
			 unsigned long freq, struct dev_pm_opp_supply *new)
{
	unsigned int boost = min(READ_ONCE(panfrost_vgpu_boost_uv), 50000U);
	unsigned long v;

	boost -= boost % 6250;
	if (!boost ||
	    freq < (unsigned long)READ_ONCE(panfrost_vgpu_boost_min_mhz) * 1000000UL)
		return;

	v = new[0].u_volt + boost;
	if (!regulator_is_supported_voltage(regs[0], v, v)) {
		dev_warn_once(dev, "vgpu_boost_uv: %lu uV outside the VGPU constraints, not boosted\n", v);
		return;
	}
	new[0].u_volt = new[0].u_volt_min = new[0].u_volt_max = v;
	if (v > new[1].u_volt) {
		if (!regulator_is_supported_voltage(regs[1], v, v)) {
			dev_warn_once(dev, "vgpu_boost_uv: vsram %lu uV outside the VSRAM constraints, not boosted\n", v);
			new[0].u_volt = new[0].u_volt_min = new[0].u_volt_max = v - boost;
			return;
		}
		new[1].u_volt = new[1].u_volt_min = new[1].u_volt_max = v;
	}
}

static void mt6893_settle(int old_uv, int new_uv)
{
	int delta = abs(new_uv - old_uv);

	if (!delta)
		return;
	fsleep(new_uv > old_uv ? delta / 12500 + 9 : delta / 5000 + 9);
}

static int mt6893_set_supply(struct regulator *reg, int old_uv,
			     const struct dev_pm_opp_supply *s)
{
	int ret = regulator_set_voltage_triplet(reg, s->u_volt_min, s->u_volt,
						s->u_volt_max);

	if (!ret)
		mt6893_settle(old_uv, s->u_volt);
	return ret;
}

static int mt6893_opp_config_regulators(struct device *dev,
					struct dev_pm_opp *old_opp,
					struct dev_pm_opp *new_opp,
					struct regulator **regs,
					unsigned int count)
{
	struct panfrost_device *pfdev = dev_get_drvdata(dev);
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;
	struct dev_pm_opp_supply new[2];
	int vgpu_old, vsram_old, ret, i;

	if (count != 2)
		return -EINVAL;

	if (old_opp == new_opp && pfdevfreq->mt6893_regs_enabled)
		return 0;

	ret = dev_pm_opp_get_supplies(new_opp, new);
	if (ret)
		return ret;
	mt6893_boost(dev, regs, dev_pm_opp_get_freq(new_opp), new);

	if ((int)new[1].u_volt - (int)new[0].u_volt < -100000 ||
	    (int)new[1].u_volt - (int)new[0].u_volt > 300000) {
		dev_err(dev, "OPP %lu: vsram %lu - vgpu %lu outside -100..+300 mV\n",
			dev_pm_opp_get_freq(new_opp), new[1].u_volt,
			new[0].u_volt);
		return -EINVAL;
	}

	vgpu_old = regulator_get_voltage(regs[0]);
	vsram_old = regulator_get_voltage(regs[1]);
	if (vgpu_old < 0 || vsram_old < 0)
		return vgpu_old < 0 ? vgpu_old : vsram_old;

	if (new[0].u_volt >= vgpu_old) {
		ret = mt6893_set_supply(regs[1], vsram_old, &new[1]);
		if (!ret)
			ret = mt6893_set_supply(regs[0], vgpu_old, &new[0]);
	} else {
		ret = mt6893_set_supply(regs[0], vgpu_old, &new[0]);
		if (!ret)
			ret = mt6893_set_supply(regs[1], vsram_old, &new[1]);
	}
	if (ret) {
		dev_err(dev, "OPP %lu: set vgpu %lu / vsram %lu uV failed: %d\n",
			dev_pm_opp_get_freq(new_opp), new[0].u_volt,
			new[1].u_volt, ret);
		return ret;
	}

	/* Read back from the PMICs (MT6315 regmap is uncached). */
	if (pfdevfreq->mt6893_regs_enabled && READ_ONCE(panfrost_dvfs_log) > 0) {
		WRITE_ONCE(panfrost_dvfs_log, READ_ONCE(panfrost_dvfs_log) - 1);
		dev_info(dev, "dvfs volt for %lu MHz: vgpu %d -> %d uV, vsram %d -> %d uV\n",
			 dev_pm_opp_get_freq(new_opp) / 1000000, vgpu_old,
			 regulator_get_voltage(regs[0]), vsram_old,
			 regulator_get_voltage(regs[1]));
	}

	/*
	 * mt6893_gpu_dt_rails_on() already holds both rails on.  Enable the
	 * OPP core's handles too (VGPU first), so its put at remove is
	 * balanced; it never switches a rail off under the GPU.
	 */
	if (!pfdevfreq->mt6893_regs_enabled) {
		for (i = 0; i < 2; i++) {
			ret = regulator_enable(regs[i]);
			if (ret) {
				while (i--)
					regulator_disable(regs[i]);
				return ret;
			}
		}
		pfdevfreq->mt6893_regs_enabled = true;
		dev_info(dev, "GPU DVFS: vgpu %d uV, vsram %d uV\n",
			 regulator_get_voltage(regs[0]),
			 regulator_get_voltage(regs[1]));
	}

	return 0;
}

static int mt6893_opp_config_clks(struct device *dev,
				  struct opp_table *opp_table,
				  struct dev_pm_opp *opp, void *data,
				  bool scaling_down)
{
	struct panfrost_device *pfdev = dev_get_drvdata(dev);
	unsigned long freq = dev_pm_opp_get_freq(opp);
	unsigned long cur = panfrost_mt6893_pll_rate(pfdev);

	/* mfgpll lands within a few Hz of the OPP (26 MHz * pcw / postdiv). */
	if (cur && abs((long)cur - (long)freq) < 1000000)
		return 0;

	if (READ_ONCE(panfrost_dvfs_log) > 0) {
		WRITE_ONCE(panfrost_dvfs_log, READ_ONCE(panfrost_dvfs_log) - 1);
		dev_info(dev, "dvfs %lu -> %lu MHz (%s)\n", cur / 1000000,
			 freq / 1000000, scaling_down ? "down" : "up");
	}
	return panfrost_mt6893_set_rate(pfdev, freq);
}

static const char * const mt6893_opp_supplies[] = { "mali", "sram", NULL };
static const char * const mt6893_opp_clks[] = { NULL, NULL };

static bool mt6893_dvfs_wanted(struct panfrost_device *pfdev)
{
	struct device_node *np = pfdev->base.dev->of_node;

	return of_machine_is_compatible("mediatek,mt6893") &&
	       of_property_present(np, "mali-supply") &&
	       of_property_present(np, "sram-supply") &&
	       of_property_present(np, "operating-points-v2");
}

static int mt6893_opp_set_config(struct panfrost_device *pfdev)
{
	struct device *dev = pfdev->base.dev;
	struct dev_pm_opp_config config = {
		.clk_names = mt6893_opp_clks,
		.config_clks = mt6893_opp_config_clks,
		.regulator_names = mt6893_opp_supplies,
		.config_regulators = mt6893_opp_config_regulators,
	};
	int ret;

	if (!panfrost_mt6893_can_set_rate(pfdev)) {
		dev_err(dev, "GPU DVFS needs the core_pll and core_slow clocks\n");
		return -ENODEV;
	}

	ret = devm_pm_opp_set_config(dev, &config);
	return ret < 0 ? ret : 0;
}

int panfrost_devfreq_init(struct panfrost_device *pfdev)
{
	int ret;
	struct dev_pm_opp *opp;
	unsigned long cur_freq;
	struct device *dev = pfdev->base.dev;
	struct devfreq *devfreq;
	struct thermal_cooling_device *cooling;
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;
	unsigned long freq = ULONG_MAX;

	if (pfdev->comp->num_supplies > 1) {
		/*
		 * GPUs with more than 1 supply require platform-specific handling:
		 * continue without devfreq
		 */
		DRM_DEV_INFO(dev, "More than 1 supply is not supported yet\n");
		return 0;
	}

	ret = panfrost_read_speedbin(dev);
	if (ret)
		return ret;

	if (mt6893_dvfs_wanted(pfdev))
		ret = mt6893_opp_set_config(pfdev);
	else
		ret = devm_pm_opp_set_regulators(dev, pfdev->comp->supply_names);
	if (ret) {
		/* Continue if the optional regulator is missing */
		if (ret != -ENODEV) {
			if (ret != -EPROBE_DEFER)
				DRM_DEV_ERROR(dev, "Couldn't set OPP regulators\n");
			return ret;
		}
	}

	ret = devm_pm_opp_of_add_table(dev);
	if (ret) {
		/* Optional, continue without devfreq */
		if (ret == -ENODEV)
			ret = 0;
		return ret;
	}
	pfdevfreq->opp_of_table_added = true;

	spin_lock_init(&pfdevfreq->lock);

	panfrost_devfreq_reset(pfdevfreq);

	cur_freq = clk_get_rate(pfdev->clock);

	opp = devfreq_recommended_opp(dev, &cur_freq, 0);
	if (IS_ERR(opp))
		return PTR_ERR(opp);

	panfrost_devfreq_profile.initial_freq = cur_freq;

	/*
	 * We could wait until panfrost_devfreq_target() to set this value, but
	 * since the simple_ondemand governor works asynchronously, there's a
	 * chance by the time someone opens the device's fdinfo file, current
	 * frequency hasn't been updated yet, so let's just do an early set.
	 */
	pfdevfreq->current_frequency = cur_freq;

	/*
	 * Set the recommend OPP this will enable and configure the regulator
	 * if any and will avoid a switch off by regulator_late_cleanup()
	 */
	ret = dev_pm_opp_set_opp(dev, opp);
	dev_pm_opp_put(opp);
	if (ret) {
		DRM_DEV_ERROR(dev, "Couldn't set recommended OPP\n");
		return ret;
	}

	/* Find the fastest defined rate  */
	opp = dev_pm_opp_find_freq_floor(dev, &freq);
	if (IS_ERR(opp))
		return PTR_ERR(opp);
	pfdevfreq->fast_rate = freq;

	dev_pm_opp_put(opp);

	/*
	 * Setup default thresholds for the simple_ondemand governor.
	 * The values are chosen based on experiments.
	 */
	pfdevfreq->gov_data.upthreshold = 45;
	pfdevfreq->gov_data.downdifferential = 5;

	devfreq = devm_devfreq_add_device(dev, &panfrost_devfreq_profile,
					  DEVFREQ_GOV_SIMPLE_ONDEMAND,
					  &pfdevfreq->gov_data);
	if (IS_ERR(devfreq)) {
		DRM_DEV_ERROR(dev, "Couldn't initialize GPU devfreq\n");
		return PTR_ERR(devfreq);
	}
	pfdevfreq->devfreq = devfreq;

	cooling = devfreq_cooling_em_register(devfreq, NULL);
	if (IS_ERR(cooling))
		DRM_DEV_INFO(dev, "Failed to register cooling device\n");
	else
		pfdevfreq->cooling = cooling;

	return 0;
}

void panfrost_devfreq_fini(struct panfrost_device *pfdev)
{
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;

	if (pfdevfreq->cooling) {
		devfreq_cooling_unregister(pfdevfreq->cooling);
		pfdevfreq->cooling = NULL;
	}
}

void panfrost_devfreq_resume(struct panfrost_device *pfdev)
{
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;

	if (!pfdevfreq->devfreq)
		return;

	panfrost_devfreq_reset(pfdevfreq);

	devfreq_resume_device(pfdevfreq->devfreq);
}

void panfrost_devfreq_suspend(struct panfrost_device *pfdev)
{
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;

	if (!pfdevfreq->devfreq)
		return;

	devfreq_suspend_device(pfdevfreq->devfreq);
}

void panfrost_devfreq_record_busy(struct panfrost_devfreq *pfdevfreq)
{
	unsigned long irqflags;

	if (!pfdevfreq->devfreq)
		return;

	spin_lock_irqsave(&pfdevfreq->lock, irqflags);

	panfrost_devfreq_update_utilization(pfdevfreq);

	pfdevfreq->busy_count++;

	spin_unlock_irqrestore(&pfdevfreq->lock, irqflags);
}

void panfrost_devfreq_record_idle(struct panfrost_devfreq *pfdevfreq)
{
	unsigned long irqflags;

	if (!pfdevfreq->devfreq)
		return;

	spin_lock_irqsave(&pfdevfreq->lock, irqflags);

	panfrost_devfreq_update_utilization(pfdevfreq);

	WARN_ON(--pfdevfreq->busy_count < 0);

	spin_unlock_irqrestore(&pfdevfreq->lock, irqflags);
}
