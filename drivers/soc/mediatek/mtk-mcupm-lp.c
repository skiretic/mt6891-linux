// SPDX-License-Identifier: GPL-2.0
/*
 * MT6893 (Retroid Pocket 4 Pro): MCUPM low-power boot handshake and the
 * default enable of the CPU-off idle states (rp4pro local).
 *
 * The MCUPM firmware (loaded by the boot loader) waits in TASK_STA = 1 (INIT)
 * until the AP tells it how MCUSYS-off may power the CPU side down.  The vendor
 * 4.19 kernel does this once at boot (lpm/modules/platform/mt6885:
 * mtk_lp_plat_apmcu_mbox.c mtk_wait_mbox_init_done() +
 * mtk_notify_subsys_ap_ready(), run from the mtk_lp_plat_wait_rdy thread of
 * mtk_lp_plat_apmcu.c); the vendor TF-A does not do it.  Mainline did nothing,
 * so MCUPM stayed in INIT.  Slots of the MCUPM mailbox 3 (4 bytes each, base =
 * the "mbox3_base" reg of the mediatek,mcupm node, 0x1031fec0):
 *   0 AP_READY, 4 PWR_CTRL_EN, 6 BUCK_MODE, 7 ARMPLL_MODE, 8 TASK_STA (ro).
 * Vendor order and values: ARMPLL_MODE = 2 (OFF), BUCK_MODE = 2 (OFF),
 * PWR_CTRL_EN = MCUSYS | BUCK | ARMPLL (1 | 2 | 4; CM 8 only with the
 * vendor's CM_MGR, which this kernel does not have), AP_READY = 1.  The
 * vendor's SSPM AP_READY write is a no-op in its own source (the SSPM mailbox
 * write is commented out), so only MCUPM is written here.  Nothing is written
 * unless TASK_STA reads 1.
 *
 * The vendor then blocks every CPU-off idle state (a 2 us CPU latency QoS
 * request) until MCUPM reports ready (TASK_STA 2 INIT_FINISH or 3 WAIT) AND
 * the boot time is past 60 s.  Here the rp4pro idle states start disabled
 * through the device tree (linux,cpuidle-default-off), which keeps them out
 * of runtime idle AND s2idle (a QoS request would not hold s2idle back), and
 * this driver enables cpuoff, clusteroff and mcusysoff on every CPU once the
 * same two conditions hold.
 *
 * The "s2idle" state (state 4, PSCI 0x1010100 = SPM suspend in TF-A) is the
 * suspend-to-idle default from then on, for suspend-to-idle ONLY: it stays
 * disabled for runtime idle (it was never tested there; only around
 * suspend-to-idle, research/suspend.md Z18, Z22 and the 1 h drain of image
 * 28), and the platform s2idle ops below clear its user-disable bit as the
 * last step before the s2idle loop (prepare_late, after the noirq suspend of
 * the devices) and set it again as the first step after it (restore_early).
 * Suspend-to-idle uses the deepest enabled state with ->enter_s2idle, so it
 * then sleeps in state 4 on every CPU without any user space step.  Only
 * CPUs whose state 4 was disabled by user (the device tree default) are
 * touched and restored; a state 4 enabled from user space stays enabled.
 * Before the gate (first 60 s, or MCUPM not ready) state 4 is never enabled:
 * without the handshake an SPM suspend does not wake (Z8, Z19).
 *
 * Parameters (built in: mtk_mcupm_lp.<name>):
 *   handshake=0  never write the mailbox (MCUPM stays in INIT, so the gate
 *                opens only if MCUPM already reports ready; otherwise the
 *                states stay as the device tree left them)
 *   deep_idle=0  leave the idle states disabled (image 27z behaviour); can
 *                also be written in /sys/module/mtk_mcupm_lp/parameters
 *                before the gate opens (60 s after boot); also keeps the
 *                s2idle state out of suspend-to-idle
 *   s2idle_spm=0 suspend-to-idle leaves the s2idle state as user space set
 *                it (image 28 behaviour: state 3 unless enabled by hand);
 *                writable at any time
 * research/suspend.md S23, S24, Z7, Z15-Z21.
 */

#define pr_fmt(fmt) "rp4pro-mcupm: " fmt

#include <linux/acpi.h>
#include <linux/cpu.h>
#include <linux/cpumask.h>
#include <linux/cpuidle.h>
#include <linux/delay.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kthread.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/string.h>
#include <linux/suspend.h>
#include <linux/timekeeping.h>

#define MBOX3_PHYS		0x1031fec0

#define SLOT_AP_READY		0
#define SLOT_PWR_CTRL_EN	4
#define SLOT_BUCK_MODE		6
#define SLOT_ARMPLL_MODE	7
#define SLOT_TASK_STA		8

#define MCUPM_MCUSYS_CTRL	BIT(0)
#define MCUPM_BUCK_CTRL		BIT(1)
#define MCUPM_ARMPLL_CTRL	BIT(2)
#define MCUPM_BUCK_OFF_MODE	2
#define MCUPM_ARMPLL_OFF	2

#define MCUPM_TASK_INIT		1
#define MCUPM_TASK_INIT_FINISH	2
#define MCUPM_TASK_WAIT		3

#define BOOT_TIME_LIMIT		60	/* s, vendor BOOT_TIME_LIMIT */
#define INIT_WAIT_S		60	/* how long to wait for TASK_STA == 1 */
#define READY_WAIT_S		60	/* how long to wait for ready after AP_READY */

static bool handshake = true;
module_param(handshake, bool, 0444);
MODULE_PARM_DESC(handshake, "do the MCUPM boot handshake (default 1)");

static bool deep_idle = true;
module_param(deep_idle, bool, 0644);
MODULE_PARM_DESC(deep_idle, "enable cpuoff/clusteroff/mcusysoff once MCUPM is ready and uptime > 60 s (default 1)");

static bool s2idle_spm = true;
module_param(s2idle_spm, bool, 0644);
MODULE_PARM_DESC(s2idle_spm, "suspend-to-idle uses the s2idle (SPM) state once the CPU-off states are on (default 1)");

static void __iomem *mbox3;

/* set once the gate enabled the CPU-off states: MCUPM ready, deep_idle=1 */
static bool spm_ok;
/* CPUs whose s2idle state prepare_late enabled for the current suspend */
static struct cpumask spm_cleared;

static u32 slot_rd(unsigned int slot)
{
	return readl(mbox3 + 4 * slot);
}

static void slot_wr(unsigned int slot, u32 val)
{
	writel(val, mbox3 + 4 * slot);
}

static void mbox3_log(const char *when)
{
	pr_info("%s: AP_READY %#x PWR_CTRL_EN %#x BUCK_MODE %#x ARMPLL_MODE %#x TASK_STA %#x\n",
		when, slot_rd(SLOT_AP_READY), slot_rd(SLOT_PWR_CTRL_EN),
		slot_rd(SLOT_BUCK_MODE), slot_rd(SLOT_ARMPLL_MODE),
		slot_rd(SLOT_TASK_STA));
}

static bool mcupm_ready(u32 sta)
{
	return sta == MCUPM_TASK_INIT_FINISH || sta == MCUPM_TASK_WAIT;
}

/* mtk_wait_mbox_init_done() + mtk_notify_subsys_ap_ready(), bounded wait */
static bool mcupm_handshake(void)
{
	u32 sta;
	int i;

	mbox3_log("before");
	for (i = 0; ; i++) {
		sta = slot_rd(SLOT_TASK_STA);
		if (sta == MCUPM_TASK_INIT)
			break;
		if (i >= INIT_WAIT_S) {
			pr_warn("TASK_STA %#x, not 1 (INIT) after %d s: nothing written\n",
				sta, i);
			return false;
		}
		msleep(1000);
	}

	slot_wr(SLOT_ARMPLL_MODE, MCUPM_ARMPLL_OFF);
	slot_wr(SLOT_BUCK_MODE, MCUPM_BUCK_OFF_MODE);
	slot_wr(SLOT_PWR_CTRL_EN,
		MCUPM_MCUSYS_CTRL | MCUPM_BUCK_CTRL | MCUPM_ARMPLL_CTRL);
	slot_wr(SLOT_AP_READY, 1);
	pr_info("wrote ARMPLL_MODE 2, BUCK_MODE 2, PWR_CTRL_EN 0x7, AP_READY 1 (TASK_STA was 1)\n");
	mbox3_log("after");
	return true;
}

static bool deep_state(const char *name)
{
	return !strcmp(name, "cpuoff_l") || !strcmp(name, "cpuoff_b") ||
	       !strcmp(name, "clusteroff_l") || !strcmp(name, "clusteroff_b") ||
	       !strcmp(name, "mcusysoff");
}

static void enable_deep_states(void)
{
	unsigned int cpu, ncpu = 0, nst = 0;
	int i;

	cpuidle_pause_and_lock();
	for_each_possible_cpu(cpu) {
		struct cpuidle_device *dev = per_cpu(cpuidle_devices, cpu);
		struct cpuidle_driver *drv = cpuidle_get_cpu_driver(dev);
		unsigned int n = 0;

		if (!dev || !drv)
			continue;
		for (i = 1; i < drv->state_count; i++) {
			if (!deep_state(drv->states[i].name))
				continue;
			dev->states_usage[i].disable &= ~CPUIDLE_STATE_DISABLED_BY_USER;
			n++;
		}
		nst += n;
		ncpu += n > 0;
	}
	cpuidle_resume_and_unlock();
	pr_info("cpuidle: enabled cpuoff/clusteroff/mcusysoff: %u states on %u CPUs (s2idle state left as it was)\n",
		nst, ncpu);
}

static int mcupm_lp_thread(void *unused)
{
	bool rdy = false;
	u32 sta = 0;
	int i;

	if (!handshake)
		pr_info("handshake=0: mailbox not written\n");
	else if (!mcupm_handshake())
		return 0;

	/* vendor mtk_lp_plat_wait_depd_condition(): 1 s steps until ready and > 60 s */
	for (i = 0; ; i++) {
		msleep(1000);
		if (!rdy) {
			sta = slot_rd(SLOT_TASK_STA);
			rdy = mcupm_ready(sta);
			if (rdy)
				pr_info("MCUPM ready: TASK_STA %#x, %d s after the handshake\n",
					sta, i + 1);
			else if (!handshake || i + 1 >= READY_WAIT_S)
				break;
		}
		if (rdy && ktime_get_boottime_seconds() > BOOT_TIME_LIMIT)
			break;
	}
	if (!rdy) {
		pr_warn("MCUPM not ready (TASK_STA %#x): CPU-off idle states left disabled\n",
			sta);
		return 0;
	}
	mbox3_log("gate");
	if (!READ_ONCE(deep_idle)) {
		pr_info("deep_idle=0: CPU-off idle states left disabled\n");
		return 0;
	}
	enable_deep_states();
	WRITE_ONCE(spm_ok, true);
	pr_info("s2idle: suspend-to-idle uses the s2idle (SPM) state from now on, runtime idle does not (s2idle_spm=%d)\n",
		READ_ONCE(s2idle_spm));
	return 0;
}

static int s2idle_state_index(struct cpuidle_driver *drv)
{
	int i;

	for (i = 1; i < drv->state_count; i++)
		if (!strcmp(drv->states[i].name, "s2idle") &&
		    drv->states[i].enter_s2idle)
			return i;
	return -1;
}

/*
 * Last step before the s2idle loop (after the noirq suspend of the devices):
 * enable the s2idle state where the user-disable bit (device tree default)
 * holds it off.  The writes are plain, as the sysfs "disable" file does them.
 */
static int mcupm_lp_s2idle_prepare_late(void)
{
	unsigned int cpu, n = 0;
	int i;

	cpumask_clear(&spm_cleared);
	if (!READ_ONCE(spm_ok) || !READ_ONCE(s2idle_spm))
		return 0;
	for_each_possible_cpu(cpu) {
		struct cpuidle_device *dev = per_cpu(cpuidle_devices, cpu);
		struct cpuidle_driver *drv = cpuidle_get_cpu_driver(dev);

		if (!dev || !drv)
			continue;
		i = s2idle_state_index(drv);
		if (i < 0 ||
		    !(dev->states_usage[i].disable & CPUIDLE_STATE_DISABLED_BY_USER))
			continue;
		dev->states_usage[i].disable &= ~CPUIDLE_STATE_DISABLED_BY_USER;
		cpumask_set_cpu(cpu, &spm_cleared);
		n++;
	}
	/* before s2idle_enter() wakes the CPUs into the s2idle path */
	smp_mb();
	if (n)
		pr_info("s2idle: s2idle state enabled for this suspend on %u CPUs\n", n);
	return 0;
}

/* First step after the s2idle loop: put back what prepare_late changed. */
static void mcupm_lp_s2idle_restore_early(void)
{
	unsigned int cpu, n = 0;
	int i;

	for_each_cpu(cpu, &spm_cleared) {
		struct cpuidle_device *dev = per_cpu(cpuidle_devices, cpu);
		struct cpuidle_driver *drv = cpuidle_get_cpu_driver(dev);

		if (!dev || !drv)
			continue;
		i = s2idle_state_index(drv);
		if (i < 0)
			continue;
		dev->states_usage[i].disable |= CPUIDLE_STATE_DISABLED_BY_USER;
		n++;
	}
	cpumask_clear(&spm_cleared);
	smp_mb();
	if (n)
		pr_info("s2idle: s2idle state disabled again on %u CPUs\n", n);
}

static const struct platform_s2idle_ops mcupm_lp_s2idle_ops = {
	.prepare_late = mcupm_lp_s2idle_prepare_late,
	.restore_early = mcupm_lp_s2idle_restore_early,
};

static int __init mcupm_lp_init(void)
{
	struct device_node *np;
	struct resource res;
	struct task_struct *t;
	int idx;

	if (!of_machine_is_compatible("mediatek,mt6893"))
		return 0;
	np = of_find_compatible_node(NULL, NULL, "mediatek,mcupm");
	if (!np)
		return 0;
	idx = of_property_match_string(np, "reg-names", "mbox3_base");
	if (idx < 0 || of_address_to_resource(np, idx, &res) ||
	    res.start != MBOX3_PHYS || resource_size(&res) < 4 * (SLOT_TASK_STA + 1)) {
		pr_err("no mbox3_base at %#x in %pOF\n", MBOX3_PHYS, np);
		of_node_put(np);
		return -ENODEV;
	}
	mbox3 = of_iomap(np, idx);
	of_node_put(np);
	if (!mbox3)
		return -ENOMEM;

	t = kthread_run(mcupm_lp_thread, NULL, "rp4pro_mcupm_lp");
	if (IS_ERR(t)) {
		iounmap(mbox3);
		return PTR_ERR(t);
	}
	/*
	 * The s2idle ops slot is global; only ACPI fills it otherwise, and
	 * this DT boot has ACPI disabled.  Never take it from ACPI.
	 */
	if (acpi_disabled)
		s2idle_set_ops(&mcupm_lp_s2idle_ops);
	else
		pr_warn("ACPI enabled: s2idle ops not registered\n");
	return 0;
}
late_initcall(mcupm_lp_init);
