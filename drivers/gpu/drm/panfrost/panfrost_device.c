// SPDX-License-Identifier: GPL-2.0
/* Copyright 2018 Marty E. Plummer <hanetzer@startmail.com> */
/* Copyright 2019 Linaro, Ltd, Rob Herring <robh@kernel.org> */

#include <linux/debugfs.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/reset.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <drm/drm_drv.h>
#include <drm/drm_print.h>

#include "panfrost_device.h"
#include "panfrost_devfreq.h"
#include "panfrost_gem.h"
#include "panfrost_issues.h"
#include "panfrost_gpu.h"
#include "panfrost_job.h"
#include "panfrost_mmu.h"
#include "panfrost_perfcnt.h"
#include "panfrost_regs.h"

static int panfrost_reset_init(struct panfrost_device *pfdev)
{
	pfdev->rstc = devm_reset_control_array_get_optional_exclusive(pfdev->base.dev);
	if (IS_ERR(pfdev->rstc)) {
		dev_err(pfdev->base.dev, "get reset failed %ld\n", PTR_ERR(pfdev->rstc));
		return PTR_ERR(pfdev->rstc);
	}

	return reset_control_deassert(pfdev->rstc);
}

static void panfrost_reset_fini(struct panfrost_device *pfdev)
{
	reset_control_assert(pfdev->rstc);
}

/*
 * chopin: retune the GPU clock safely.
 *
 * The GPU takes its clock straight from mfgpll through the mfg_sel mux, so
 * calling clk_set_rate() on the mux makes the clock framework raise the PLL
 * *while the mux still points at it*.  The relock glitch stalls the GPU's AXI
 * bus and the next register access never returns - that is what hung the
 * machine twice (the DT OPP table at probe, and a raw clk_set_rate at runtime).
 *
 * The vendor gpufreq driver avoids this by moving the mux onto a slow parent
 * first.  mfg_sel's parents are clk26m, mfgpll, univpll_d6 and mainpll_d5_d2
 * ("clk_possible_parents" in debugfs), so do the same:
 *
 *   mfg_sel -> clk26m        (GPU drops to 26 MHz, PLL has no consumer)
 *   mfgpll  -> new rate      (safe to relock now)
 *   mfg_sel -> mfgpll        (back at the new rate)
 */
static struct panfrost_device *chopin_pfdev;
static struct clk *chopin_core_pll;
static struct clk *chopin_core_slow;

bool panfrost_mt6893_can_set_rate(struct panfrost_device *pfdev)
{
	return chopin_core_pll && chopin_core_slow && pfdev->clock;
}

/* mfgpll rate if mfg_sel runs on it, else 0 (parked or not described). */
unsigned long panfrost_mt6893_pll_rate(struct panfrost_device *pfdev)
{
	if (!panfrost_mt6893_can_set_rate(pfdev) ||
	    !clk_is_match(clk_get_parent(pfdev->clock), chopin_core_pll))
		return 0;
	return clk_get_rate(chopin_core_pll);
}

/*
 * rp4pro image 20 (research/gpu-bringup.md s12): how a retune reaches the
 * hardware.
 *
 * The mainline MT6893 topckgen registers a clock notifier on mfg_sel
 * (clk_mt6893_reg_mfg_mux_notifier, the upstream MT8183/MT8192 scheme): on
 * PRE_RATE_CHANGE it writes the mux to clk26m, on POST_RATE_CHANGE it
 * writes back the parent it found.  The clock core sends those two events
 * for clk_set_parent() as well, so the explicit park below (clk_switch=0,
 * images 12-19) does not park: PRE moves the mux to clk26m, the core
 * selects clk26m and drops mfg_sel's prepare/enable count on mfgpll, which
 * powers the PLL down (mtk_pll_unprepare: en=0, ISO, PWR_ON=0), and POST
 * puts the hardware mux straight back on mfgpll.  The GPU, jobs in flight,
 * then sits on a powered-off PLL while it is reprogrammed, and the next
 * clk_set_parent() powers the PLL up again (mtk_pll_prepare, 20 us lock).
 * The same mechanism froze the SoC with l2_slow_pwr=1 (GPU register
 * access right after the "park").
 *
 * clk_switch=1 (default): only clk_set_rate(mfgpll).  mfg_sel stays its
 * child, so the PLL stays powered, the notifier bypasses the GPU to 26 MHz
 * for the relock (pcw/postdiv write + 20 us) and returns it to mfgpll.
 * That is the upstream MediaTek path and, apart from the parking parent
 * (vendor: univpll 416 MHz, see clk_mt6893_topckgen.mfg_park_parent), the
 * vendor gpufreq __mt_gpufreq_clock_switch() sequence.
 * clk_switch=0: the images 12-19 behaviour, for A/B only.
 */
static int panfrost_clk_switch = 1;
module_param_named(clk_switch, panfrost_clk_switch, int, 0644);
MODULE_PARM_DESC(clk_switch, "MT6893 GPU retune: 1 = mfgpll rate change through the mfg_sel notifier (default), 0 = legacy explicit park (powers mfgpll down under the GPU; A/B only)");

/*
 * Diagnostic: log the hardware state of mfg_sel (topckgen CLK_CFG 0x060
 * [9:8] parent, bit 15 gate) and mfgpll (CON0 0x268 bit 0 enable, CON3
 * 0x274 bit 0 PWR_ON, bit 1 ISO) at the parked point of the first
 * clk_trace retunes.  Read-only.  0 = off.
 */
static int panfrost_clk_trace = 6;
module_param_named(clk_trace, panfrost_clk_trace, int, 0644);
MODULE_PARM_DESC(clk_trace, "Log mfg_sel/mfgpll hardware state at the parked point of this many more GPU retunes (diagnostic)");

#define MT6893_TOPCKGEN_PA	0x10000000
#define MT6893_APMIXED_PA	0x1000c000
static void __iomem *mt6893_topck_io;
static void __iomem *mt6893_apmixed_io;
static struct notifier_block mt6893_pll_nb;
static bool mt6893_pll_nb_on;

static void mt6893_clk_trace(struct panfrost_device *pfdev, const char *where)
{
	u32 cfg, con0, con1, con3;

	if (!mt6893_topck_io || !mt6893_apmixed_io ||
	    READ_ONCE(panfrost_clk_trace) <= 0)
		return;
	WRITE_ONCE(panfrost_clk_trace, READ_ONCE(panfrost_clk_trace) - 1);
	cfg = readl(mt6893_topck_io + 0x060);
	con0 = readl(mt6893_apmixed_io + 0x268);
	con1 = readl(mt6893_apmixed_io + 0x26c);
	con3 = readl(mt6893_apmixed_io + 0x274);
	dev_info(pfdev->base.dev,
		 "clk trace (%s, clk_switch=%d): mfg_sel hw parent %u gate %u (clk core: %s); mfgpll en %u pwr_on %u iso %u postdiv /%u pcw 0x%06x\n",
		 where, READ_ONCE(panfrost_clk_switch), (cfg >> 8) & 3,
		 (cfg >> 15) & 1,
		 __clk_get_name(clk_get_parent(pfdev->clock)), con0 & 1,
		 con3 & 1, (con3 >> 1) & 1, 1U << ((con1 >> 24) & 7),
		 con1 & 0x3fffff);
}

/* mfgpll's own POST notifier runs before mfg_sel's restores the mux. */
static int mt6893_pll_trace_cb(struct notifier_block *nb, unsigned long event,
			       void *data)
{
	if (event == POST_RATE_CHANGE && chopin_pfdev)
		mt6893_clk_trace(chopin_pfdev, "mfgpll relocked, before mux return");
	return NOTIFY_DONE;
}

static void mt6893_clk_trace_init(struct panfrost_device *pfdev)
{
	if (!of_machine_is_compatible("mediatek,mt6893") || !chopin_core_pll)
		return;
	mt6893_topck_io = devm_ioremap(pfdev->base.dev, MT6893_TOPCKGEN_PA, 0x100);
	mt6893_apmixed_io = devm_ioremap(pfdev->base.dev, MT6893_APMIXED_PA, 0x400);
	mt6893_pll_nb.notifier_call = mt6893_pll_trace_cb;
	mt6893_pll_nb_on = !clk_notifier_register(chopin_core_pll, &mt6893_pll_nb);
}

static void mt6893_clk_trace_fini(void)
{
	if (mt6893_pll_nb_on)
		clk_notifier_unregister(chopin_core_pll, &mt6893_pll_nb);
	mt6893_pll_nb_on = false;
}

/* Also the OPP config_clks path of the MT6893 devfreq (panfrost_devfreq.c). */
int panfrost_mt6893_set_rate(struct panfrost_device *pfdev, unsigned long hz)
{
	int ret;

	if (!panfrost_mt6893_can_set_rate(pfdev))
		return -ENODEV;

	if (READ_ONCE(panfrost_clk_switch)) {
		/* Never left on clk26m by either path; repair if it was. */
		if (!clk_is_match(clk_get_parent(pfdev->clock), chopin_core_pll)) {
			ret = clk_set_parent(pfdev->clock, chopin_core_pll);
			if (ret)
				return ret;
		}
		return clk_set_rate(chopin_core_pll, hz);
	}

	/* Legacy: "park" the GPU on 26 MHz (see above: it does not). */
	ret = clk_set_parent(pfdev->clock, chopin_core_slow);
	if (ret)
		return ret;
	mt6893_clk_trace(pfdev, "legacy park");

	ret = clk_set_rate(chopin_core_pll, hz);

	/* Switch back to the PLL even if the retune failed, otherwise the GPU
	 * would be left running at 26 MHz. */
	if (clk_set_parent(pfdev->clock, chopin_core_pll))
		return -EIO;

	return ret;
}

static ssize_t core_clk_rate_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	if (!chopin_pfdev || !chopin_pfdev->clock)
		return -ENODEV;
	return sprintf(buf, "%lu\n", clk_get_rate(chopin_pfdev->clock));
}

static ssize_t core_clk_rate_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	unsigned long rate;
	int ret;

	if (!chopin_pfdev)
		return -ENODEV;

	/* With GPU rails in DT (RP4 Pro) the clock may only move together with
	 * the voltage: that is the OPP/devfreq path, never this knob. */
	if (chopin_pfdev->pfdevfreq.devfreq ||
	    of_property_present(dev->of_node, "mali-supply"))
		return -EBUSY;

	ret = kstrtoul(buf, 0, &rate);
	if (ret)
		return ret;

	/* Below the boot rate is pointless; far above it is certainly unsafe
	 * without GPU voltage control (MT6315 is not reachable from Linux). */
	if (rate < 350000000UL || rate > 900000000UL)
		return -EINVAL;

	dev_info(dev, "chopin: GPU core %lu -> %lu Hz\n",
		 clk_get_rate(chopin_pfdev->clock), rate);

	ret = panfrost_mt6893_set_rate(chopin_pfdev, rate);
	if (ret)
		return ret;

	dev_info(dev, "chopin: GPU core clock is now %lu Hz\n",
		 clk_get_rate(chopin_pfdev->clock));
	return count;
}

static DEVICE_ATTR_RW(core_clk_rate);

/*
 * Undo the chopin globals of panfrost_clk_init() at unbind/remove or a
 * failed probe: the core_clk_rate file would otherwise outlive the driver
 * (after rmmod its show/store point into freed module text) and its
 * handlers would dereference the freed panfrost_device through
 * chopin_pfdev.  device_remove_file() waits for running handlers.
 */
static void chopin_clk_globals_fini(struct panfrost_device *pfdev)
{
	mt6893_clk_trace_fini();
	device_remove_file(pfdev->base.dev, &dev_attr_core_clk_rate);
	chopin_pfdev = NULL;
	chopin_core_pll = NULL;
	chopin_core_slow = NULL;
}

static int panfrost_clks_enable(struct panfrost_device *pfdev, bool on_resume)
{
	int err;

	err = clk_prepare_enable(pfdev->clock);
	if (err)
		return err;

	err = clk_prepare_enable(pfdev->bus_clock);
	if (err)
		goto disable_clock;

	if (on_resume) {
		err = clk_prepare_enable(pfdev->bus_ace_clock);
		if (err)
			goto disable_bus_clock;
	}

	return 0;

disable_bus_clock:
	clk_disable_unprepare(pfdev->bus_clock);
disable_clock:
	clk_disable_unprepare(pfdev->clock);

	return err;
}

static void panfrost_clks_disable(struct panfrost_device *pfdev, bool on_suspend)
{
	if (on_suspend)
		clk_disable_unprepare(pfdev->bus_ace_clock);
	clk_disable_unprepare(pfdev->bus_clock);
	clk_disable_unprepare(pfdev->clock);
}

static int panfrost_clk_init(struct panfrost_device *pfdev)
{
	unsigned long rate;
	int err;

	pfdev->clock = devm_clk_get(pfdev->base.dev, NULL);
	if (IS_ERR(pfdev->clock)) {
		dev_err(pfdev->base.dev, "get clock failed %ld\n", PTR_ERR(pfdev->clock));
		return PTR_ERR(pfdev->clock);
	}

	rate = clk_get_rate(pfdev->clock);
	dev_info(pfdev->base.dev, "clock rate = %lu\n", rate);

	err = clk_prepare(pfdev->clock);
	if (err)
		return err;

	chopin_core_pll = devm_clk_get_optional(pfdev->base.dev, "core_pll");
	if (IS_ERR(chopin_core_pll))
		chopin_core_pll = NULL;
	chopin_core_slow = devm_clk_get_optional(pfdev->base.dev, "core_slow");
	if (IS_ERR(chopin_core_slow))
		chopin_core_slow = NULL;
	chopin_pfdev = pfdev;
	mt6893_clk_trace_init(pfdev);
	if (device_create_file(pfdev->base.dev, &dev_attr_core_clk_rate))
		dev_warn(pfdev->base.dev, "chopin: no core_clk_rate knob\n");

	pfdev->bus_clock = devm_clk_get_optional(pfdev->base.dev, "bus");
	if (IS_ERR(pfdev->bus_clock)) {
		err = PTR_ERR(pfdev->bus_clock);
		dev_err(pfdev->base.dev, "get bus_clock failed %d\n", err);
		goto unprepare_clock;
	}

	if (pfdev->bus_clock) {
		rate = clk_get_rate(pfdev->bus_clock);
		dev_info(pfdev->base.dev, "bus_clock rate = %lu\n", rate);

		err = clk_prepare(pfdev->bus_clock);
		if (err)
			goto unprepare_clock;
	}

	pfdev->bus_ace_clock = devm_clk_get_optional(pfdev->base.dev, "bus_ace");
	if (IS_ERR(pfdev->bus_ace_clock)) {
		err = PTR_ERR(pfdev->bus_ace_clock);
		dev_err(pfdev->base.dev, "get bus_ace_clock failed %d\n", err);
		goto unprepare_bus_clock;
	}

	err = clk_prepare(pfdev->bus_ace_clock);
	if (err)
		goto unprepare_bus_clock;

	err = panfrost_clks_enable(pfdev, true);
	if (err)
		goto unprepare_bus_ace_clock;

	return 0;

unprepare_bus_ace_clock:
	clk_unprepare(pfdev->bus_ace_clock);
unprepare_bus_clock:
	clk_unprepare(pfdev->bus_clock);
unprepare_clock:
	chopin_clk_globals_fini(pfdev);
	clk_unprepare(pfdev->clock);

	return err;
}

static void panfrost_clk_fini(struct panfrost_device *pfdev)
{
	chopin_clk_globals_fini(pfdev);
	panfrost_clks_disable(pfdev, true);
	clk_unprepare(pfdev->bus_ace_clock);
	clk_unprepare(pfdev->bus_clock);
	clk_unprepare(pfdev->clock);
}

static int panfrost_regulator_init(struct panfrost_device *pfdev)
{
	int ret, i;

	pfdev->regulators = devm_kzalloc_objs(pfdev->base.dev,
					      *pfdev->regulators,
					      pfdev->comp->num_supplies);
	if (!pfdev->regulators)
		return -ENOMEM;

	for (i = 0; i < pfdev->comp->num_supplies; i++)
		pfdev->regulators[i].supply = pfdev->comp->supply_names[i];

	ret = devm_regulator_bulk_get(pfdev->base.dev,
				      pfdev->comp->num_supplies,
				      pfdev->regulators);
	if (ret < 0) {
		if (ret != -EPROBE_DEFER)
			dev_err(pfdev->base.dev, "failed to get regulators: %d\n",
				ret);
		return ret;
	}

	ret = regulator_bulk_enable(pfdev->comp->num_supplies,
				    pfdev->regulators);
	if (ret < 0) {
		dev_err(pfdev->base.dev, "failed to enable regulators: %d\n", ret);
		return ret;
	}

	return 0;
}

static void panfrost_regulator_fini(struct panfrost_device *pfdev)
{
	if (!pfdev->regulators)
		return;

	regulator_bulk_disable(pfdev->comp->num_supplies, pfdev->regulators);
}

static void panfrost_pm_domain_fini(struct panfrost_device *pfdev)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(pfdev->pm_domain_devs); i++) {
		if (!pfdev->pm_domain_devs[i])
			break;

		if (pfdev->pm_domain_links[i])
			device_link_del(pfdev->pm_domain_links[i]);

		dev_pm_domain_detach(pfdev->pm_domain_devs[i], true);
	}
}

static int panfrost_pm_domain_init(struct panfrost_device *pfdev)
{
	int err;
	int i, num_domains;

	num_domains = of_count_phandle_with_args(pfdev->base.dev->of_node,
						 "power-domains",
						 "#power-domain-cells");

	/*
	 * Single domain is handled by the core, and, if only a single power
	 * the power domain is requested, the property is optional.
	 */
	if (num_domains < 2 && pfdev->comp->num_pm_domains < 2)
		return 0;

	if (num_domains != pfdev->comp->num_pm_domains) {
		dev_err(pfdev->base.dev,
			"Incorrect number of power domains: %d provided, %d needed\n",
			num_domains, pfdev->comp->num_pm_domains);
		return -EINVAL;
	}

	if (WARN(num_domains > ARRAY_SIZE(pfdev->pm_domain_devs),
			"Too many supplies in compatible structure.\n"))
		return -EINVAL;

	for (i = 0; i < num_domains; i++) {
		pfdev->pm_domain_devs[i] =
			dev_pm_domain_attach_by_name(pfdev->base.dev,
						     pfdev->comp->pm_domain_names[i]);
		if (IS_ERR_OR_NULL(pfdev->pm_domain_devs[i])) {
			err = PTR_ERR(pfdev->pm_domain_devs[i]) ? : -ENODATA;
			pfdev->pm_domain_devs[i] = NULL;
			dev_err(pfdev->base.dev,
				"failed to get pm-domain %s(%d): %d\n",
				pfdev->comp->pm_domain_names[i], i, err);
			goto err;
		}
		pfdev->pm_domain_links[i] =
			device_link_add(pfdev->base.dev,
					pfdev->pm_domain_devs[i], DL_FLAG_PM_RUNTIME |
					DL_FLAG_STATELESS | DL_FLAG_RPM_ACTIVE);
		if (!pfdev->pm_domain_links[i]) {
			dev_err(pfdev->pm_domain_devs[i],
				"adding device link failed!\n");
			err = -ENODEV;
			goto err;
		}
	}

	return 0;

err:
	panfrost_pm_domain_fini(pfdev);
	return err;
}

static const char * const chopin_mtcmos_names[7] = {
	"mtcmos_mfg_async",
	"mtcmos_mfg",
	"mtcmos_mfg_core0",
	"mtcmos_mfg_core1_2",
	"mtcmos_mfg_core3_4",
	"mtcmos_mfg_core5_6",
	"mtcmos_mfg_core7_8",
};

static int chopin_mtcmos_get(struct panfrost_device *pfdev)
{
	struct device *dev = pfdev->base.dev;
	int i;

	if (!of_machine_is_compatible("mediatek,MT6893"))
		return 0;

	for (i = 0; i < ARRAY_SIZE(chopin_mtcmos_names); i++) {
		struct clk *clk;

		clk = devm_clk_get_optional(dev, chopin_mtcmos_names[i]);
		if (IS_ERR(clk))
			return dev_err_probe(dev, PTR_ERR(clk), "mtcmos %s\n",
					     chopin_mtcmos_names[i]);

		pfdev->mtcmos_clks[i] = clk;
	}

	return 0;
}

static void chopin_mtcmos_on(struct panfrost_device *pfdev)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(pfdev->mtcmos_clks); i++)
		if (pfdev->mtcmos_clks[i])
			clk_prepare_enable(pfdev->mtcmos_clks[i]);
}

/*
 * The rails stay on for good once enabled (see below), so their handles are
 * plain regulator_get() ones that are never put: with devm handles every
 * failed or deferred probe and every unbind put a handle that was still
 * enabled (WARN in _regulator_put(), and one more use count on the rail per
 * retry).  A later probe of the same module instance reuses them.
 */
static struct regulator *mt6893_vgpu, *mt6893_vsram;

/*
 * MT6893 boards that describe the GPU rails in DT (mali-supply = the MT6315
 * buck that feeds the GPU, sram-supply = its SRAM LDO), e.g. the Retroid
 * Pocket 4 Pro, where vgpu11 is not a GPU rail.  Order as the vendor gpufreq
 * driver's mt_gpufreq_buck_control(): VGPU first, then VSRAM_GPU.  The
 * voltages are whatever the regulator constraints applied; with an OPP
 * table, panfrost_devfreq.c then scales both through its own regulator
 * handles (regulator-min-microvolt must cover the boot clock's OPP, so the
 * rails come up at a safe level before the first OPP is set).  The rails are
 * left on at remove, like the MTCMOS islands, so they never drop under a
 * powered GPU.
 *
 * Returns 1 if the rails were taken from DT, 0 if not described, or an error
 * (-EPROBE_DEFER until the SPMI/MT6315 regulator has probed).
 */
static int mt6893_gpu_dt_rails_on(struct device *dev)
{
	struct regulator *vgpu, *vsram;
	int ret;

	if (!of_property_present(dev->of_node, "mali-supply"))
		return 0;

	if (mt6893_vgpu)
		return 1;

	vgpu = regulator_get(dev, "mali");
	if (IS_ERR(vgpu))
		return dev_err_probe(dev, PTR_ERR(vgpu), "mali-supply\n");

	vsram = regulator_get_optional(dev, "sram");
	if (IS_ERR(vsram)) {
		ret = PTR_ERR(vsram);
		if (ret != -ENODEV)
			goto err_put_vgpu;
		vsram = NULL;
	}

	dev_info(dev, "GPU rails before: vgpu %s %d uV, vsram %s %d uV\n",
		 regulator_is_enabled(vgpu) ? "on" : "off",
		 regulator_get_voltage(vgpu),
		 vsram && regulator_is_enabled(vsram) ? "on" : "off",
		 vsram ? regulator_get_voltage(vsram) : 0);

	ret = regulator_enable(vgpu);
	if (ret)
		goto err_put_vsram;

	if (vsram) {
		ret = regulator_enable(vsram);
		if (ret) {
			/* Nothing is powered from it yet (MTCMOS still off). */
			regulator_disable(vgpu);
			goto err_put_vsram;
		}
	}

	mt6893_vgpu = vgpu;
	mt6893_vsram = vsram;
	dev_info(dev, "GPU rails on: vgpu %d uV, vsram %d uV\n",
		 regulator_get_voltage(vgpu),
		 vsram ? regulator_get_voltage(vsram) : 0);
	return 1;

err_put_vsram:
	if (!IS_ERR_OR_NULL(vsram))
		regulator_put(vsram);
err_put_vgpu:
	regulator_put(vgpu);
	return dev_err_probe(dev, ret, "GPU rails\n");
}

static int chopin_gpu_rails_on(struct device *dev)
{
	struct regulator *vsram, *vgpu;
	int ret;

	if (!of_machine_is_compatible("mediatek,MT6893"))
		return 0;

	ret = mt6893_gpu_dt_rails_on(dev);
	if (ret)
		return ret < 0 ? ret : 0;

	/* Same order as the vendor gpufreq driver.  Going through the SPM
	 * domain-supply path instead hard-resets this board. */
	vsram = regulator_get(NULL, "vsram_others");
	if (!IS_ERR_OR_NULL(vsram) && regulator_enable(vsram))
		dev_warn(dev, "chopin: cannot enable vsram_others\n");

	vgpu = regulator_get(NULL, "vgpu11");
	if (!IS_ERR_OR_NULL(vgpu) && regulator_enable(vgpu))
		dev_warn(dev, "chopin: cannot enable vgpu11\n");

	return 0;
}

/*
 * MediaTek MFG AXI / clock-gating setup.
 *
 * The vendor gpufreq driver runs this right after the MFG MTCMOS islands
 * are powered on (mt_gpufreq_external_cg_control()): it enables the memory
 * port clock gating, stops the free-running clocks and turns on the SOC-in
 * AXI clock and the Q-channel.  Mainline never did this, so the GPU ran
 * with every MFG clock forced on; doing it matches the vendor power
 * sequence and lets the GPU gate its idle clocks.
 *
 * The registers live in g3d_config@13fbf000, which the board DT exposes as
 * "mediatek,mt6893-mfgcfg".  The "bus" clock (the g3d_config gate) is
 * already enabled by panfrost_clk_init() when this runs.
 */
static void __iomem *chopin_mfg;

/*
 * rp4pro diagnostics: one snapshot of the GPU, MMU and MFG wrapper state when
 * resets stop working.  All reads; the GPU block is powered (MTCMOS held on).
 */
void panfrost_device_dump_wedge_state(struct panfrost_device *pfdev,
				      const char *why)
{
	struct device *dev = pfdev->base.dev;
	u32 as_present = pfdev->features.as_present;
	int i;

	dev_err(dev, "wedge state (%s): gpu_status=0x%x gpu_rawstat=0x%x gpu_fault=0x%x l2_ready=0x%x l2_trans=0x%x shader_ready=0x%x shader_trans=0x%x tiler_ready=0x%x mmu_rawstat=0x%x job_rawstat=0x%x js_state=0x%x\n",
		why, gpu_read(pfdev, GPU_STATUS), gpu_read(pfdev, GPU_INT_RAWSTAT),
		gpu_read(pfdev, GPU_FAULT_STATUS),
		gpu_read(pfdev, L2_READY_LO), gpu_read(pfdev, L2_PWRTRANS_LO),
		gpu_read(pfdev, SHADER_READY_LO), gpu_read(pfdev, SHADER_PWRTRANS_LO),
		gpu_read(pfdev, TILER_READY_LO), gpu_read(pfdev, MMU_INT_RAWSTAT),
		gpu_read(pfdev, JOB_INT_RAWSTAT), gpu_read(pfdev, JOB_INT_JS_STATE));
	for (i = 0; i < 8; i++) {
		if (!(as_present & BIT(i)))
			continue;
		dev_err(dev, "wedge state: AS%d status=0x%x faultstatus=0x%x faultaddr=0x%08x%08x transcfg=0x%x\n",
			i, gpu_read(pfdev, AS_STATUS(i)), gpu_read(pfdev, AS_FAULTSTATUS(i)),
			gpu_read(pfdev, AS_FAULTADDRESS_HI(i)),
			gpu_read(pfdev, AS_FAULTADDRESS_LO(i)),
			gpu_read(pfdev, AS_TRANSCFG_LO(i)));
	}
	for (i = 0; i < 3; i++)
		dev_err(dev, "wedge state: JS%d status=0x%x head=0x%x command=0x%x\n", i,
			gpu_read(pfdev, JS_STATUS(i)), gpu_read(pfdev, JS_HEAD_LO(i)),
			gpu_read(pfdev, JS_COMMAND(i)));
	if (chopin_mfg)
		dev_err(dev, "wedge state: MFG cg_con=0x%x async_con=0x%x async_con1=0x%x async_con3=0x%x global_con=0x%x qchannel_con=0x%x\n",
			readl(chopin_mfg + 0x0000), readl(chopin_mfg + 0x0020),
			readl(chopin_mfg + 0x0024), readl(chopin_mfg + 0x002c),
			readl(chopin_mfg + 0x00b0), readl(chopin_mfg + 0x00b4));
	if (pfdev->clock)
		dev_err(dev, "wedge state: core clk %lu Hz\n", clk_get_rate(pfdev->clock));
}

/*
 * MFG_TIMESTAMP (g3d_config + 0x130): bit 0 enables the GPU timestamp input,
 * bit 1 selects the SoC system timer (0 = an internal MFG timer).  Until it
 * is set GPU_TIMESTAMP and WRITE_VALUE SYSTEM_TIMESTAMP jobs read 0 forever,
 * while the cycle counter ticks.  The vendor kernel writes 3 here on every
 * GPU power-on (mt_gpufreq_set_timestamp(), called from the kbase power-on
 * callback right after the MTCMOS/clock bring-up); stock fw167 Image
 * 0xffffff8008622750: dsb st; str #3, [g_mfg_base + 0x130].  With the SoC
 * timer selected the GPU timestamp runs at the arch timer frequency, which
 * is what DRM_PANFROST_PARAM_SYSTEM_TIMESTAMP_FREQUENCY reports.
 */
static void chopin_mfg_timestamp_enable(void)
{
	if (chopin_mfg)
		writel(0x3, chopin_mfg + 0x0130);
}

static void chopin_mfg_axi_config(struct device *dev)
{
	struct device_node *np;
	struct resource res;
	void __iomem *mfg;
	u32 val;

	if (!of_machine_is_compatible("mediatek,MT6893"))
		return;

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6893-mfgcfg");
	if (!np)
		return;
	if (of_address_to_resource(np, 0, &res)) {
		of_node_put(np);
		return;
	}
	mfg = devm_ioremap(dev, res.start, resource_size(&res));
	of_node_put(np);
	if (!mfg) {
		dev_warn(dev, "chopin: cannot map MFG config\n");
		return;
	}
	chopin_mfg = mfg;

	/* MFG_ASYNC_CON: MEM0/1 master+slave clock gating. */
	val = readl(mfg + 0x0020);
	val |= BIT(22) | BIT(23) | BIT(24) | BIT(25);
	writel(val, mfg + 0x0020);

	/* MFG_ASYNC_CON_3: MEM0_1/MEM1_1 clock gating. */
	val = readl(mfg + 0x002c);
	val |= BIT(12) | BIT(13) | BIT(14) | BIT(15);
	writel(val, mfg + 0x002c);

	/* MFG_GLOBAL_CON: stop GPU/SOC AXI and power-CG free-run clocks. */
	val = readl(mfg + 0x00b0);
	val &= ~(BIT(8) | BIT(9) | BIT(10) | BIT(19));
	writel(val, mfg + 0x00b0);

	/* MFG_QCHANNEL_CON: enable the Q-channel. */
	val = readl(mfg + 0x00b4);
	val |= BIT(4);
	writel(val, mfg + 0x00b4);

	/* MFG_ASYNC_CON_1: enable the SOC-in AXI clock. */
	val = readl(mfg + 0x0024);
	val |= BIT(0);
	writel(val, mfg + 0x0024);

	chopin_mfg_timestamp_enable();

	dev_info(dev, "chopin MFG AXI/CG configured, timestamp 0x%x\n",
		 readl(mfg + 0x0130));
}


int panfrost_device_init(struct panfrost_device *pfdev)
{
	bool device_initialised = false;
	int err;

	pfdev->comp = of_device_get_match_data(pfdev->base.dev);
	if (!pfdev->comp)
		return -ENODEV;
	err = chopin_mtcmos_get(pfdev);
	if (err)
		return err;

	err = chopin_gpu_rails_on(pfdev->base.dev);
	if (err)
		return err;
	chopin_mtcmos_on(pfdev);

	pfdev->coherent = device_get_dma_attr(pfdev->base.dev) == DEV_DMA_COHERENT;

#ifdef CONFIG_DEBUG_FS
	mutex_init(&pfdev->debugfs.gems_lock);
	INIT_LIST_HEAD(&pfdev->debugfs.gems_list);
#endif

	pfdev->iomem = devm_platform_ioremap_resource(to_platform_device(pfdev->base.dev), 0);
	if (IS_ERR(pfdev->iomem))
		return PTR_ERR(pfdev->iomem);

	err = panfrost_pm_domain_init(pfdev);
	if (err)
		return err;

	err = panfrost_reset_init(pfdev);
	if (err) {
		dev_err(pfdev->base.dev, "reset init failed %d\n", err);
		goto out_pm_domain;
	}

	err = panfrost_clk_init(pfdev);
	if (err) {
		dev_err(pfdev->base.dev, "clk init failed %d\n", err);
		goto out_reset;
	}

	chopin_mfg_axi_config(pfdev->base.dev);

	err = panfrost_devfreq_init(pfdev);
	if (err) {
		if (err != -EPROBE_DEFER)
			dev_err(pfdev->base.dev, "devfreq init failed %d\n", err);
		goto out_clk;
	}

	/* OPP will handle regulators */
	if (!pfdev->pfdevfreq.opp_of_table_added) {
		err = panfrost_regulator_init(pfdev);
		if (err)
			goto out_devfreq;
	}

	err = panfrost_gpu_init(pfdev);
	if (err)
		goto out_regulator;

	err = panfrost_mmu_init(pfdev);
	if (err)
		goto out_gpu;

	err = panfrost_jm_init(pfdev);
	if (err)
		goto out_mmu;

	err = panfrost_perfcnt_init(pfdev);
	if (err)
		goto out_job;

	/*
	 * MT6893: the first job submitted after probe is accepted by the JM
	 * but never executed (no interrupt, no fault, slot left idle), while
	 * the identical submission works after the timeout recovery's
	 * panfrost_device_reset().  Repeat that reset here now that the MMU
	 * and job manager are initialised, so the very first userspace job
	 * already runs in the recovered state.  It must come after
	 * panfrost_perfcnt_init(): since 7.4 the reset ends in
	 * panfrost_perfcnt_reset(), which WARNs on a NULL pfdev->perfcnt.
	 */
	panfrost_device_reset(pfdev, true);

	err = panfrost_gem_init(pfdev);
	if (err)
		goto out_perfcnt;

	device_initialised = true;

	/* The reason we must manually set the PM status and usage counter is
	 * we have just powered the device up but did not go through the PM
	 * runtime resume callback, so we need to update these ourselves.
	 */
	pm_runtime_get_noresume(pfdev->base.dev);
	pm_runtime_set_active(pfdev->base.dev);
	pm_runtime_mark_last_busy(pfdev->base.dev);
	pm_runtime_enable(pfdev->base.dev);
	pm_runtime_set_autosuspend_delay(pfdev->base.dev, 50); /* ~3 frames */
	pm_runtime_use_autosuspend(pfdev->base.dev);

	/*
	 * Register the DRM device with the core and the connectors with
	 * sysfs
	 */
	err = drm_dev_register(&pfdev->base, 0);
	if (err < 0)
		goto err_disable_rpm;

	pm_runtime_put_autosuspend(pfdev->base.dev);

	return 0;

err_disable_rpm:
	pm_runtime_dont_use_autosuspend(pfdev->base.dev);
	pm_runtime_disable(pfdev->base.dev);
	panfrost_gem_fini(pfdev);
out_perfcnt:
	panfrost_perfcnt_fini(pfdev);
out_job:
	panfrost_jm_fini(pfdev);
out_mmu:
	panfrost_mmu_fini(pfdev);
out_gpu:
	panfrost_gpu_fini(pfdev);
out_regulator:
	panfrost_regulator_fini(pfdev);
out_devfreq:
	panfrost_devfreq_fini(pfdev);
out_clk:
	panfrost_clk_fini(pfdev);
out_reset:
	panfrost_reset_fini(pfdev);
out_pm_domain:
	panfrost_pm_domain_fini(pfdev);

	if (device_initialised) {
		pm_runtime_set_suspended(pfdev->base.dev);
		pm_runtime_put_noidle(pfdev->base.dev);
	}

	return err;
}

void panfrost_device_fini(struct panfrost_device *pfdev)
{
	drm_WARN_ON(&pfdev->base, pm_runtime_get_sync(pfdev->base.dev) < 0);

	pm_runtime_dont_use_autosuspend(pfdev->base.dev);
	pm_runtime_disable(pfdev->base.dev);

	panfrost_gem_fini(pfdev);
	panfrost_perfcnt_fini(pfdev);
	panfrost_jm_fini(pfdev);
	panfrost_mmu_fini(pfdev);
	panfrost_gpu_fini(pfdev);
	panfrost_devfreq_fini(pfdev);
	panfrost_regulator_fini(pfdev);
	panfrost_clk_fini(pfdev);
	panfrost_reset_fini(pfdev);
	panfrost_pm_domain_fini(pfdev);

	pm_runtime_set_suspended(pfdev->base.dev);
	pm_runtime_put_noidle(pfdev->base.dev);
}

#define PANFROST_EXCEPTION(id) \
	[DRM_PANFROST_EXCEPTION_ ## id] = { \
		.name = #id, \
	}

struct panfrost_exception_info {
	const char *name;
};

static const struct panfrost_exception_info panfrost_exception_infos[] = {
	PANFROST_EXCEPTION(OK),
	PANFROST_EXCEPTION(DONE),
	PANFROST_EXCEPTION(INTERRUPTED),
	PANFROST_EXCEPTION(STOPPED),
	PANFROST_EXCEPTION(TERMINATED),
	PANFROST_EXCEPTION(KABOOM),
	PANFROST_EXCEPTION(EUREKA),
	PANFROST_EXCEPTION(ACTIVE),
	PANFROST_EXCEPTION(JOB_CONFIG_FAULT),
	PANFROST_EXCEPTION(JOB_POWER_FAULT),
	PANFROST_EXCEPTION(JOB_READ_FAULT),
	PANFROST_EXCEPTION(JOB_WRITE_FAULT),
	PANFROST_EXCEPTION(JOB_AFFINITY_FAULT),
	PANFROST_EXCEPTION(JOB_BUS_FAULT),
	PANFROST_EXCEPTION(INSTR_INVALID_PC),
	PANFROST_EXCEPTION(INSTR_INVALID_ENC),
	PANFROST_EXCEPTION(INSTR_TYPE_MISMATCH),
	PANFROST_EXCEPTION(INSTR_OPERAND_FAULT),
	PANFROST_EXCEPTION(INSTR_TLS_FAULT),
	PANFROST_EXCEPTION(INSTR_BARRIER_FAULT),
	PANFROST_EXCEPTION(INSTR_ALIGN_FAULT),
	PANFROST_EXCEPTION(DATA_INVALID_FAULT),
	PANFROST_EXCEPTION(TILE_RANGE_FAULT),
	PANFROST_EXCEPTION(ADDR_RANGE_FAULT),
	PANFROST_EXCEPTION(IMPRECISE_FAULT),
	PANFROST_EXCEPTION(OOM),
	PANFROST_EXCEPTION(OOM_AFBC),
	PANFROST_EXCEPTION(UNKNOWN),
	PANFROST_EXCEPTION(DELAYED_BUS_FAULT),
	PANFROST_EXCEPTION(GPU_SHAREABILITY_FAULT),
	PANFROST_EXCEPTION(SYS_SHAREABILITY_FAULT),
	PANFROST_EXCEPTION(GPU_CACHEABILITY_FAULT),
	PANFROST_EXCEPTION(TRANSLATION_FAULT_0),
	PANFROST_EXCEPTION(TRANSLATION_FAULT_1),
	PANFROST_EXCEPTION(TRANSLATION_FAULT_2),
	PANFROST_EXCEPTION(TRANSLATION_FAULT_3),
	PANFROST_EXCEPTION(TRANSLATION_FAULT_4),
	PANFROST_EXCEPTION(TRANSLATION_FAULT_IDENTITY),
	PANFROST_EXCEPTION(PERM_FAULT_0),
	PANFROST_EXCEPTION(PERM_FAULT_1),
	PANFROST_EXCEPTION(PERM_FAULT_2),
	PANFROST_EXCEPTION(PERM_FAULT_3),
	PANFROST_EXCEPTION(TRANSTAB_BUS_FAULT_0),
	PANFROST_EXCEPTION(TRANSTAB_BUS_FAULT_1),
	PANFROST_EXCEPTION(TRANSTAB_BUS_FAULT_2),
	PANFROST_EXCEPTION(TRANSTAB_BUS_FAULT_3),
	PANFROST_EXCEPTION(ACCESS_FLAG_0),
	PANFROST_EXCEPTION(ACCESS_FLAG_1),
	PANFROST_EXCEPTION(ACCESS_FLAG_2),
	PANFROST_EXCEPTION(ACCESS_FLAG_3),
	PANFROST_EXCEPTION(ADDR_SIZE_FAULT_IN0),
	PANFROST_EXCEPTION(ADDR_SIZE_FAULT_IN1),
	PANFROST_EXCEPTION(ADDR_SIZE_FAULT_IN2),
	PANFROST_EXCEPTION(ADDR_SIZE_FAULT_IN3),
	PANFROST_EXCEPTION(ADDR_SIZE_FAULT_OUT0),
	PANFROST_EXCEPTION(ADDR_SIZE_FAULT_OUT1),
	PANFROST_EXCEPTION(ADDR_SIZE_FAULT_OUT2),
	PANFROST_EXCEPTION(ADDR_SIZE_FAULT_OUT3),
	PANFROST_EXCEPTION(MEM_ATTR_FAULT_0),
	PANFROST_EXCEPTION(MEM_ATTR_FAULT_1),
	PANFROST_EXCEPTION(MEM_ATTR_FAULT_2),
	PANFROST_EXCEPTION(MEM_ATTR_FAULT_3),
	PANFROST_EXCEPTION(MEM_ATTR_NONCACHE_0),
	PANFROST_EXCEPTION(MEM_ATTR_NONCACHE_1),
	PANFROST_EXCEPTION(MEM_ATTR_NONCACHE_2),
	PANFROST_EXCEPTION(MEM_ATTR_NONCACHE_3),
};

const char *panfrost_exception_name(u32 exception_code)
{
	if (WARN_ON(exception_code >= ARRAY_SIZE(panfrost_exception_infos) ||
		    !panfrost_exception_infos[exception_code].name))
		return "Unknown exception type";

	return panfrost_exception_infos[exception_code].name;
}

bool panfrost_exception_needs_reset(const struct panfrost_device *pfdev,
				    u32 exception_code)
{
	/* If an occlusion query write causes a bus fault on affected GPUs,
	 * future fragment jobs may hang. Reset to workaround.
	 */
	if (exception_code == DRM_PANFROST_EXCEPTION_JOB_BUS_FAULT)
		return panfrost_has_hw_issue(pfdev, HW_ISSUE_TTRX_3076);

	/* No other GPUs we support need a reset */
	return false;
}

/*
 * GPU2017-1336 (Arm erratum 1485982, listed by the vendor kbase r32p1 for
 * this G77 r0p1): L2 power transitions are unsafe at the normal GPU clock.
 * kbase either keeps the L2 on while the GPU is powered (WA1, the stock
 * build) or slows the GPU clock around L2 transitions (WA3).  panfrost
 * powers the L2 down on every runtime suspend and up on every resume and
 * reset, so WA3 parks the core clock on the 26 MHz parent around them.
 *
 * Off by default (rp4pro image 17): with it on, the system froze solid at
 * probe right after "shader_present=0x660067 l2_present=0x1" on every boot
 * (images 15g/16, watchdog reset), while panfrost l2_slow_pwr=0 probes and
 * runs.  panfrost.l2_slow_pwr=1 (0644) still enables it for experiments;
 * expect the same freeze at the next L2 power transition.
 */
static bool panfrost_l2_slow_pwr;
module_param_named(l2_slow_pwr, panfrost_l2_slow_pwr, bool, 0644);
MODULE_PARM_DESC(l2_slow_pwr, "MT6893: park the GPU clock on 26 MHz around L2 power transitions (GPU2017-1336 WA3; default off, froze the SoC at probe)");

static bool chopin_l2_slow_begin(struct panfrost_device *pfdev)
{
	if (!READ_ONCE(panfrost_l2_slow_pwr) || !panfrost_mt6893_can_set_rate(pfdev))
		return false;
	/*
	 * Image 20: this explicit park is undone by the mfg_sel clock notifier
	 * and leaves the GPU on a powered-down mfgpll (see clk_switch above):
	 * that was the 15g/16 probe freeze.  Refuse instead of freezing.
	 */
	dev_warn_once(pfdev->base.dev,
		      "l2_slow_pwr ignored: a mfg_sel park through the clock core powers mfgpll down under the GPU (use l2_pwr_max_mhz)\n");
	return false;
}

static void chopin_l2_slow_end(struct panfrost_device *pfdev, bool parked)
{
	struct devfreq *df = pfdev->pfdevfreq.devfreq;

	if (!parked)
		return;
	if (clk_set_parent(pfdev->clock, chopin_core_pll))
		dev_err(pfdev->base.dev, "chopin: cannot return the core clock to mfgpll\n");
	if (df)
		mutex_unlock(&df->lock);
}

/*
 * GPU2017-1336, WA3 variant without the 26 MHz park (rp4pro image 17g):
 * when the mfgpll runs above l2_pwr_max_mhz, retune it to that rate (an OPP
 * rate, e.g. 350) through the same park/relock path devfreq uses, do the
 * L2 power transition (soft reset + power-on at resume/reset, power-off at
 * runtime suspend), then retune back.  The voltage stays at the current OPP
 * (higher than the low rate needs).  Under the devfreq lock so devfreq
 * cannot retune in between.  Does nothing while the GPU already runs at or
 * below the limit (boot/probe at 350 MHz), so it cannot repeat the probe
 * freeze of l2_slow_pwr.  0 = off.  l2_pwr_count counts the retunes.
 */
static unsigned int panfrost_l2_pwr_max_mhz;
module_param_named(l2_pwr_max_mhz, panfrost_l2_pwr_max_mhz, uint, 0644);
MODULE_PARM_DESC(l2_pwr_max_mhz, "MT6893: run L2 power transitions at most at this GPU clock (MHz, an OPP rate such as 350; retunes mfgpll around them; 0 = off)");
static int panfrost_l2_pwr_count;
module_param_named(l2_pwr_count, panfrost_l2_pwr_count, int, 0444);
MODULE_PARM_DESC(l2_pwr_count, "Number of L2 power transitions run at the l2_pwr_max_mhz rate (read-only)");

/* Returns the rate to restore (Hz), 0 if nothing was changed. */
static unsigned long chopin_l2_lowrate_begin(struct panfrost_device *pfdev)
{
	unsigned long max = (unsigned long)READ_ONCE(panfrost_l2_pwr_max_mhz) * 1000000UL;
	struct devfreq *df = pfdev->pfdevfreq.devfreq;
	unsigned long cur;

	if (!max || READ_ONCE(panfrost_l2_slow_pwr) ||
	    !panfrost_mt6893_can_set_rate(pfdev))
		return 0;
	if (df)
		mutex_lock(&df->lock);
	cur = panfrost_mt6893_pll_rate(pfdev);
	if (!cur || cur <= max + 1000000UL ||
	    panfrost_mt6893_set_rate(pfdev, max)) {
		if (df)
			mutex_unlock(&df->lock);
		return 0;
	}
	panfrost_l2_pwr_count++;
	if (panfrost_l2_pwr_count == 1)
		dev_info(pfdev->base.dev,
			 "L2 power transitions now at %lu Hz (core was %lu Hz)\n",
			 clk_get_rate(pfdev->clock), cur);
	return cur;
}

static void chopin_l2_lowrate_end(struct panfrost_device *pfdev,
				  unsigned long saved)
{
	struct devfreq *df = pfdev->pfdevfreq.devfreq;

	if (!saved)
		return;
	if (panfrost_mt6893_set_rate(pfdev, saved))
		dev_err(pfdev->base.dev, "cannot return the GPU clock to %lu Hz\n", saved);
	if (df)
		mutex_unlock(&df->lock);
}

void panfrost_device_reset(struct panfrost_device *pfdev, bool enable_job_int)
{
	guard(rwsem_write)(&pfdev->reset.lock);
	bool parked = chopin_l2_slow_begin(pfdev);
	unsigned long saved = chopin_l2_lowrate_begin(pfdev);

	/* Like the vendor, on every power-up (runtime/system resume, recovery). */
	chopin_mfg_timestamp_enable();
	panfrost_gpu_soft_reset(pfdev);

	panfrost_gpu_power_on(pfdev);
	chopin_l2_lowrate_end(pfdev, saved);
	chopin_l2_slow_end(pfdev, parked);
	panfrost_mmu_reset(pfdev);

	panfrost_jm_reset_interrupts(pfdev);
	if (enable_job_int)
		panfrost_jm_enable_interrupts(pfdev);

	panfrost_perfcnt_reset(pfdev);
}

static int panfrost_device_runtime_resume(struct device *dev)
{
	struct panfrost_device *pfdev = dev_get_drvdata(dev);
	int ret;

	if (pfdev->comp->pm_features & BIT(GPU_PM_RT)) {
		ret = reset_control_deassert(pfdev->rstc);
		if (ret)
			return ret;

		ret = panfrost_clks_enable(pfdev, true);
		if (ret) {
			reset_control_assert(pfdev->rstc);
			return ret;
		}
	}

	panfrost_device_reset(pfdev, true);
	panfrost_devfreq_resume(pfdev);

	return 0;
}

static int panfrost_device_runtime_suspend(struct device *dev)
{
	struct panfrost_device *pfdev = dev_get_drvdata(dev);

	if (!panfrost_jm_is_idle(pfdev))
		return -EBUSY;

	panfrost_devfreq_suspend(pfdev);
	panfrost_jm_suspend_irq(pfdev);
	panfrost_mmu_suspend_irq(pfdev);
	panfrost_gpu_suspend_irq(pfdev);
	/* rp4pro (RP4-59): jobs that skipped their end-of-job clean may have
	 * left dirty lines in the L2; write them back before it powers off. */
	if (READ_ONCE(pfdev->l2_dirty))
		panfrost_gpu_clean_caches(pfdev, 10000);
	{
		bool parked = chopin_l2_slow_begin(pfdev);
		unsigned long saved = chopin_l2_lowrate_begin(pfdev);

		panfrost_gpu_power_off(pfdev);
		chopin_l2_lowrate_end(pfdev, saved);
		chopin_l2_slow_end(pfdev, parked);
	}

	if (pfdev->comp->pm_features & BIT(GPU_PM_RT)) {
		panfrost_clks_disable(pfdev, true);
		reset_control_assert(pfdev->rstc);
	}

	return 0;
}

static int panfrost_device_resume(struct device *dev)
{
	struct panfrost_device *pfdev = dev_get_drvdata(dev);
	int ret;

	if (pfdev->comp->pm_features & BIT(GPU_PM_VREG_OFF)) {
		unsigned long freq = pfdev->pfdevfreq.fast_rate;
		struct dev_pm_opp *opp;

		opp = dev_pm_opp_find_freq_ceil(dev, &freq);
		if (IS_ERR(opp))
			return PTR_ERR(opp);
		dev_pm_opp_set_opp(dev, opp);
		dev_pm_opp_put(opp);
	}

	if (pfdev->comp->pm_features & BIT(GPU_PM_CLK_DIS)) {
		ret = panfrost_clks_enable(pfdev, false);
		if (ret)
			goto err_clk;
	}

	ret = pm_runtime_force_resume(dev);
	if (ret)
		goto err_resume;

	return 0;

err_resume:
	if (pfdev->comp->pm_features & BIT(GPU_PM_CLK_DIS))
		panfrost_clks_disable(pfdev, false);
err_clk:
	if (pfdev->comp->pm_features & BIT(GPU_PM_VREG_OFF))
		dev_pm_opp_set_opp(dev, NULL);
	return ret;
}

static int panfrost_device_suspend(struct device *dev)
{
	struct panfrost_device *pfdev = dev_get_drvdata(dev);
	int ret;

	ret = pm_runtime_force_suspend(dev);
	if (ret)
		return ret;

	if (pfdev->comp->pm_features & BIT(GPU_PM_CLK_DIS))
		panfrost_clks_disable(pfdev, false);

	if (pfdev->comp->pm_features & BIT(GPU_PM_VREG_OFF))
		dev_pm_opp_set_opp(dev, NULL);

	return 0;
}

EXPORT_GPL_DEV_PM_OPS(panfrost_pm_ops) = {
	RUNTIME_PM_OPS(panfrost_device_runtime_suspend, panfrost_device_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(panfrost_device_suspend, panfrost_device_resume)
};

#ifdef CONFIG_DEBUG_FS
static int reset_get(void *data, u64 *val)
{
	struct panfrost_device *pfdev =
		container_of(data, struct panfrost_device, base);

	*val = atomic_read(&pfdev->reset.pending);
	return 0;
}

static int reset_set(void *data, u64 val)
{
	struct panfrost_device *pfdev =
		container_of(data, struct panfrost_device, base);
	int ret;

	if (val != 1)
		return -EINVAL;

	ret = pm_runtime_get_if_active(pfdev->base.dev);
	if (!ret)
		return 0;

	panfrost_device_schedule_reset(pfdev);
	flush_work(&pfdev->reset.work);

	/* ret < 0 means runtime PM for the device is disabled, so we
	 * only need to return the PM reference in the opposite case
	 */
	if (ret > 0)
		pm_runtime_put(pfdev->base.dev);

	return 0;
}

DEFINE_DEBUGFS_ATTRIBUTE(panfrost_reset_debugfs_fops,
			 reset_get, reset_set,
			 "0x%08llx\n");

static void panfrost_reset_debugfs_init(struct drm_minor *minor)
{
	debugfs_create_file("reset", 0600, minor->debugfs_root,
			    minor->dev, &panfrost_reset_debugfs_fops);
}

void panfrost_device_debugfs_init(struct drm_minor *minor)
{
	panfrost_gem_debugfs_init(minor);
	panfrost_sched_debugfs_init(minor);
	panfrost_reset_debugfs_init(minor);
}
#endif // CONFIG_DEBUG_FS
