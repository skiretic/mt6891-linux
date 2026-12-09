// SPDX-License-Identifier: GPL-2.0
/* Copyright 2019 Collabora ltd. */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/devfreq.h>
#include <linux/devfreq_cooling.h>
#include <linux/nvmem-consumer.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/pm_qos.h>
#include <linux/regulator/consumer.h>
#include <linux/sysfs.h>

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
 * rp4pro RP4-29 (research/gpu-overclock.md): GPU overclock and a user VGPU
 * offset.
 *
 * The DT table holds the stock steps (350..836 MHz, the MT6891 SKU maximum)
 * and, marked turbo-mode, the stock MT6893-SKU steps 848..886 MHz plus
 * experimental steps above 886 MHz.  The turbo steps are real OPPs (devfreq
 * lists them, the cooling device covers them), but at probe the devfreq
 * max_freq is set to the highest non-turbo OPP, so nothing changes until
 * userspace writes a higher max_freq.
 *
 * vgpu_offset_uv (sysfs, on the GPU device) is a signed VGPU offset in
 * 6.25 mV steps, -100..+50 mV, added to every OPP with
 * dev_pm_opp_adjust_voltage() and re-applied at once to the current OPP.
 * Each OPP's VGPU is clamped to [MT6893_VGPU_FLOOR_UV, MT6893_VGPU_CEIL_UV];
 * the ceiling is also the DT rail maximum, so no setting can exceed it.
 * VSRAM is always derived from VGPU with the vendor rule
 * vsram = max(750 mV, vgpu) (mt6893 __mt_gpufreq_get_vsram_volt_by_target_volt),
 * capped at MT6893_VSRAM_CEIL_UV.
 */
#define MT6893_VGPU_FLOOR_UV	550000	/* lowest stock signoff (350 MHz, table 1) */
#define MT6893_VGPU_CEIL_UV	850000	/* stock 886 MHz signoff 800 mV + 50 mV */
#define MT6893_VSRAM_MIN_UV	750000
#define MT6893_VSRAM_CEIL_UV	850000
#define MT6893_VSTEP_UV		6250	/* MT6315 buck and MT6359 LDO step */
#define MT6893_OFFSET_MIN_UV	(-100000)
#define MT6893_OFFSET_MAX_UV	50000

static unsigned long mt6893_vgpu_for(unsigned long base_uv, int offset_uv)
{
	long v = (long)base_uv + offset_uv;

	return clamp(v, (long)MT6893_VGPU_FLOOR_UV, (long)MT6893_VGPU_CEIL_UV);
}

static unsigned long mt6893_vsram_for(unsigned long vgpu_uv)
{
	return clamp(vgpu_uv, (unsigned long)MT6893_VSRAM_MIN_UV,
		     (unsigned long)MT6893_VSRAM_CEIL_UV);
}

static void mt6893_settle(int old_uv, int new_uv)
{
	int delta = abs(new_uv - old_uv);

	if (!delta)
		return;
	fsleep(new_uv > old_uv ? delta / 12500 + 9 : delta / 5000 + 9);
}

static int mt6893_set_supply(struct regulator *reg, int old_uv,
			     unsigned long uv)
{
	int ret = regulator_set_voltage_triplet(reg, uv, uv, uv);

	if (!ret)
		mt6893_settle(old_uv, uv);
	return ret;
}

/*
 * Put both rails at the voltages of @opp (its VGPU as adjusted by the user
 * offset, clamped again here; VSRAM from the vendor rule).  Rising: VSRAM
 * first, then VGPU; falling: VGPU first, then VSRAM.
 */
static int mt6893_apply_opp_volts(struct device *dev, struct regulator **regs,
				  struct dev_pm_opp *opp, bool log)
{
	struct dev_pm_opp_supply s[2];
	unsigned long vgpu, vsram, freq = dev_pm_opp_get_freq(opp);
	int vgpu_old, vsram_old, ret;

	ret = dev_pm_opp_get_supplies(opp, s);
	if (ret)
		return ret;
	vgpu = clamp(s[0].u_volt, (unsigned long)MT6893_VGPU_FLOOR_UV,
		     (unsigned long)MT6893_VGPU_CEIL_UV);
	vsram = mt6893_vsram_for(vgpu);

	if ((long)vsram - (long)vgpu < -100000 ||
	    (long)vsram - (long)vgpu > 300000) {
		dev_err(dev, "OPP %lu: vsram %lu - vgpu %lu outside -100..+300 mV\n",
			freq, vsram, vgpu);
		return -EINVAL;
	}

	vgpu_old = regulator_get_voltage(regs[0]);
	vsram_old = regulator_get_voltage(regs[1]);
	if (vgpu_old < 0 || vsram_old < 0)
		return vgpu_old < 0 ? vgpu_old : vsram_old;

	if (vgpu >= vgpu_old) {
		ret = mt6893_set_supply(regs[1], vsram_old, vsram);
		if (!ret)
			ret = mt6893_set_supply(regs[0], vgpu_old, vgpu);
	} else {
		ret = mt6893_set_supply(regs[0], vgpu_old, vgpu);
		if (!ret)
			ret = mt6893_set_supply(regs[1], vsram_old, vsram);
	}
	if (ret) {
		dev_err(dev, "OPP %lu: set vgpu %lu / vsram %lu uV failed: %d\n",
			freq, vgpu, vsram, ret);
		return ret;
	}

	/* Read back from the PMICs (MT6315 regmap is uncached). */
	if (log)
		dev_info(dev, "dvfs volt for %lu MHz: vgpu %d -> %d uV, vsram %d -> %d uV\n",
			 freq / 1000000, vgpu_old,
			 regulator_get_voltage(regs[0]), vsram_old,
			 regulator_get_voltage(regs[1]));
	return 0;
}

static int mt6893_opp_config_regulators(struct device *dev,
					struct dev_pm_opp *old_opp,
					struct dev_pm_opp *new_opp,
					struct regulator **regs,
					unsigned int count)
{
	struct panfrost_device *pfdev = dev_get_drvdata(dev);
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;
	bool log = false;
	int ret, i;

	if (count != 2)
		return -EINVAL;

	if (old_opp == new_opp && pfdevfreq->mt6893_regs_enabled)
		return 0;

	if (pfdevfreq->mt6893_regs_enabled && READ_ONCE(panfrost_dvfs_log) > 0) {
		WRITE_ONCE(panfrost_dvfs_log, READ_ONCE(panfrost_dvfs_log) - 1);
		log = true;
	}
	ret = mt6893_apply_opp_volts(dev, regs, new_opp, log);
	if (ret)
		return ret;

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
		pfdevfreq->mt6893_regs = regs;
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

/*
 * RP4-29: record every OPP's DT VGPU (the base the user offset is added to)
 * and whether it is a turbo (overclock) step; an OPP whose DT voltage is
 * outside [floor, ceiling] is disabled.  Returns the highest non-turbo rate
 * (the boot max_freq), 0 if there is none.
 */
static unsigned long mt6893_oc_scan(struct panfrost_device *pfdev)
{
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;
	struct device *dev = pfdev->base.dev;
	struct panfrost_mt6893_opp *opps;
	unsigned long freq, stock_max = 0;
	int count, n = 0;

	count = dev_pm_opp_get_opp_count(dev);
	if (count <= 0)
		return 0;
	opps = devm_kcalloc(dev, count, sizeof(*opps), GFP_KERNEL);
	if (!opps)
		return 0;

	for (freq = 0; n < count; freq++) {
		struct dev_pm_opp *opp = dev_pm_opp_find_freq_ceil(dev, &freq);
		unsigned long uv;
		bool turbo;

		if (IS_ERR(opp))
			break;
		uv = dev_pm_opp_get_voltage(opp);
		turbo = dev_pm_opp_is_turbo(opp);
		dev_pm_opp_put(opp);

		if (uv < MT6893_VGPU_FLOOR_UV || uv > MT6893_VGPU_CEIL_UV) {
			dev_warn(dev, "OPP %lu Hz: vgpu %lu uV outside %d..%d uV, disabled\n",
				 freq, uv, MT6893_VGPU_FLOOR_UV, MT6893_VGPU_CEIL_UV);
			dev_pm_opp_disable(dev, freq);
			count--;
			continue;
		}
		opps[n].hz = freq;
		opps[n].base_uv = uv;
		opps[n].turbo = turbo;
		if (!turbo)
			stock_max = freq;
		n++;
	}

	pfdevfreq->mt6893_opps = opps;
	pfdevfreq->mt6893_nr_opps = n;
	pfdevfreq->mt6893_stock_max = stock_max;
	return stock_max;
}

/* Called with the devfreq lock held. */
static int mt6893_oc_adjust_all(struct panfrost_device *pfdev, int offset_uv)
{
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;
	struct device *dev = pfdev->base.dev;
	unsigned int i;
	int ret;

	for (i = 0; i < pfdevfreq->mt6893_nr_opps; i++) {
		unsigned long v = mt6893_vgpu_for(pfdevfreq->mt6893_opps[i].base_uv,
						  offset_uv);

		ret = dev_pm_opp_adjust_voltage(dev, pfdevfreq->mt6893_opps[i].hz,
						v, v, v);
		if (ret)
			return ret;
	}
	return 0;
}

static int mt6893_oc_set_offset(struct panfrost_device *pfdev, int offset_uv)
{
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;
	struct device *dev = pfdev->base.dev;
	struct devfreq *df = pfdevfreq->devfreq;
	struct dev_pm_opp *opp;
	int old, ret;

	if (!df || !pfdevfreq->mt6893_regs || !pfdevfreq->mt6893_opps)
		return -ENODEV;

	/* Serializes with devfreq retunes, thermal limits and suspend. */
	mutex_lock(&df->lock);
	old = pfdevfreq->mt6893_offset_uv;
	ret = mt6893_oc_adjust_all(pfdev, offset_uv);
	if (ret)
		goto restore;

	opp = dev_pm_opp_find_freq_exact(dev, pfdevfreq->current_frequency, true);
	if (IS_ERR(opp)) {
		ret = PTR_ERR(opp);
		goto restore;
	}
	ret = mt6893_apply_opp_volts(dev, pfdevfreq->mt6893_regs, opp, true);
	dev_pm_opp_put(opp);
	if (ret)
		goto restore;

	pfdevfreq->mt6893_offset_uv = offset_uv;
	mutex_unlock(&df->lock);
	dev_info(dev, "vgpu offset %d -> %d uV (applied at %lu MHz)\n", old,
		 offset_uv, pfdevfreq->current_frequency / 1000000);
	return 0;

restore:
	dev_err(dev, "vgpu offset %d uV not applied (%d), keeping %d uV\n",
		offset_uv, ret, old);
	mt6893_oc_adjust_all(pfdev, old);
	opp = dev_pm_opp_find_freq_exact(dev, pfdevfreq->current_frequency, true);
	if (!IS_ERR(opp)) {
		mt6893_apply_opp_volts(dev, pfdevfreq->mt6893_regs, opp, true);
		dev_pm_opp_put(opp);
	}
	mutex_unlock(&df->lock);
	return ret;
}

static ssize_t vgpu_offset_uv_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct panfrost_device *pfdev = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", READ_ONCE(pfdev->pfdevfreq.mt6893_offset_uv));
}

static ssize_t vgpu_offset_uv_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t len)
{
	struct panfrost_device *pfdev = dev_get_drvdata(dev);
	int val, ret;

	ret = kstrtoint(buf, 0, &val);
	if (ret)
		return ret;
	if (val < MT6893_OFFSET_MIN_UV || val > MT6893_OFFSET_MAX_UV)
		return -ERANGE;
	/* Whole regulator steps, rounded towards 0. */
	val -= val % MT6893_VSTEP_UV;

	ret = mt6893_oc_set_offset(pfdev, val);
	return ret ? ret : len;
}
static DEVICE_ATTR_RW(vgpu_offset_uv);

static ssize_t stock_max_freq_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct panfrost_device *pfdev = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%lu\n", pfdev->pfdevfreq.mt6893_stock_max);
}
static DEVICE_ATTR_RO(stock_max_freq);

static ssize_t vgpu_table_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct panfrost_device *pfdev = dev_get_drvdata(dev);
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;
	int off = READ_ONCE(pfdevfreq->mt6893_offset_uv);
	unsigned int i;
	int len;

	len = sysfs_emit(buf, "# offset %d uV (%d..%d, step %d); vgpu %d..%d uV; vsram max(%d, vgpu) <= %d uV\n"
			 "# hz kind dt_vgpu_uv vgpu_uv vsram_uv\n",
			 off, MT6893_OFFSET_MIN_UV, MT6893_OFFSET_MAX_UV,
			 MT6893_VSTEP_UV, MT6893_VGPU_FLOOR_UV,
			 MT6893_VGPU_CEIL_UV, MT6893_VSRAM_MIN_UV,
			 MT6893_VSRAM_CEIL_UV);
	for (i = 0; i < pfdevfreq->mt6893_nr_opps; i++) {
		const struct panfrost_mt6893_opp *o = &pfdevfreq->mt6893_opps[i];
		unsigned long v = mt6893_vgpu_for(o->base_uv, off);

		len += sysfs_emit_at(buf, len, "%lu %s %lu %lu %lu\n", o->hz,
				     o->turbo ? "oc" : "stock", o->base_uv, v,
				     mt6893_vsram_for(v));
	}
	return len;
}
static DEVICE_ATTR_RO(vgpu_table);

static struct attribute *mt6893_oc_attrs[] = {
	&dev_attr_vgpu_offset_uv.attr,
	&dev_attr_stock_max_freq.attr,
	&dev_attr_vgpu_table.attr,
	NULL
};

static const struct attribute_group mt6893_oc_group = {
	.attrs = mt6893_oc_attrs,
};

/*
 * After devfreq is up: cap max_freq at the highest stock OPP through the
 * same user request that /sys/class/devfreq/.../max_freq writes (kHz), so
 * userspace can raise it to a turbo OPP and lower it again; then publish
 * the offset attributes.  Runs before the governor's first poll (50 ms).
 */
static void mt6893_oc_start(struct panfrost_device *pfdev,
			    unsigned long stock_max)
{
	struct panfrost_devfreq *pfdevfreq = &pfdev->pfdevfreq;
	struct device *dev = pfdev->base.dev;
	struct devfreq *df = pfdevfreq->devfreq;
	unsigned int i, nturbo = 0;
	int ret;

	for (i = 0; i < pfdevfreq->mt6893_nr_opps; i++)
		nturbo += pfdevfreq->mt6893_opps[i].turbo;

	if (stock_max && nturbo) {
		ret = dev_pm_qos_update_request(&df->user_max_freq_req,
						DIV_ROUND_UP(stock_max, 1000));
		if (ret < 0)
			dev_err(dev, "cannot cap max_freq at %lu Hz: %d\n",
				stock_max, ret);
	}

	ret = devm_device_add_group(dev, &mt6893_oc_group);
	if (ret)
		dev_warn(dev, "no vgpu_offset_uv attributes: %d\n", ret);

	dev_info(dev, "GPU OC: %u OPPs, %u turbo up to %lu MHz; max_freq %lu MHz; vgpu %d..%d uV\n",
		 pfdevfreq->mt6893_nr_opps, nturbo,
		 pfdevfreq->mt6893_nr_opps ?
		 pfdevfreq->mt6893_opps[pfdevfreq->mt6893_nr_opps - 1].hz / 1000000 : 0,
		 stock_max / 1000000, MT6893_VGPU_FLOOR_UV, MT6893_VGPU_CEIL_UV);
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
	unsigned long stock_max = 0;
	bool mt6893_oc = false;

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

	if (mt6893_dvfs_wanted(pfdev)) {
		ret = mt6893_opp_set_config(pfdev);
		mt6893_oc = !ret;
	} else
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

	if (mt6893_oc)
		stock_max = mt6893_oc_scan(pfdev);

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

	if (mt6893_oc)
		mt6893_oc_start(pfdev, stock_max);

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
