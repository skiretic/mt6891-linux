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
 *   sleep26m=N   opt-in deeper suspend with the 26 MHz clock off, default 0
 *                (off: no firmware call, no register access, the suspend
 *                path is the one above).  See the sleep26m section below.
 * research/suspend.md S23, S24, Z7, Z15-Z21, section 10 (26 MHz off).
 */

#define pr_fmt(fmt) "rp4pro-mcupm: " fmt

#include <linux/acpi.h>
#include <linux/arm-smccc.h>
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
#include <linux/soc/mediatek/mtk_sip_svc.h>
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
 * sleep26m: opt-in deeper suspend with the 26 MHz clock off (rp4pro local).
 *
 * The s2idle state hands the SoC to the vendor TF-A, which picks the first
 * valid SPM "constraint" in the order bus26m (26 MHz, PLLs and infra off),
 * syspll, dram, cpu_buck_ldo and runs the SPM suspend firmware with it.  Read
 * from the handheld's BL31 (research/suspend.md section 10):
 *  - bus26m is valid only when its SW and FW bits are set and, while its
 *    condition check is on (default), no watched clock gate, MTCMOS or PLL
 *    was found on.  Mainline leaves many of them on (clk_ignore_unused,
 *    pd_ignore_unused), so a later constraint runs and 26 MHz stays on.
 *  - The SPM's own resource requests in the suspend and idle power-control
 *    tables default to DDR_EN = 1; stock's kernel clears all five (bus26m,
 *    infra, syspll, dram_s0, dram_s1 = 0) once at boot through the
 *    MTK_SIP_MTK_LPM_CONTROL "DOE resource-ctrl" call (live.dts mtk_lpm
 *    resource-ctrl-list), and the vendor logger names "SPM_SRC_REQ & 0x9b"
 *    as a blocker of the deepest sleep.
 * Levels (mtk_mcupm_lp.sleep26m, 0644, also on the command line):
 *   0 off (default): nothing below runs.
 *   1 observe: per suspend, read-only firmware queries (constraint valid,
 *     condition check, condition block, SPM resource requests, wake mask)
 *     and SPM / LPM-SRAM registers before and after; one log line each side
 *     and counters in sleep26m_stats.  No firmware state is changed.
 *   2 1 + stock's resource-ctrl requests (all five 0) and the stock
 *     constraint enable for a constraint that reads not valid, for the
 *     suspend window only: the old values are read back first and written
 *     back as the first step after the wake.
 *   3 2 + the bus26m condition check off for the suspend window, so the
 *     26 MHz-off constraint runs even with clocks left on (forced; the
 *     check is set again right after the wake).
 * Only when the gate is open (MCUPM ready, spm_ok) and the s2idle state is in
 * use (s2idle_spm=1).  Nothing changes if a query answers outside its range.
 */
#define SPM_PHYS		0x10006000
#define LPM_SYSRAM_PHYS		0x0011b500	/* stock DT mtk_lpm lpm_sysram */
#define LPM_SYSRAM_SIZE		0x20

#define SPM_SRC_REQ		0x0b8
#define SPM_SRC_REQ_STA_0	0x114
#define SPM_VTCXO_EVENT_CNT	0x17c	/* 15:0 26 MHz-off events of the last sleep */
#define SPM_BK_WAKE_EVENT	0x634
#define SPM_BK_VTCXO_DUR	0x638	/* 26 MHz-off time of the last sleep, 32 kHz ticks */
#define SPM_BK_PCM_TIMER	0x640
#define SPM_DEBUG_FLAG		0x84c	/* PCM_WDT_LATCH_SPARE_0 */

/* LPM SRAM words the TF-A constraint run writes (BL31 0x48c240f8 ff.) */
#define LPM_TS_HI		0x08
#define LPM_TS_LO		0x0c
#define LPM_RUN			0x10	/* cpu << 28 | state id << 16 | constraint id */
#define LPM_STEP		0x14
#define LPM_RC_FLAGS		0x18

#define MTK_SIP_MTK_LPM_CONTROL	MTK_SIP_SMC_CMD(0x507)
#define LPM_SMC_SPM_DBG(uid)	(0xda000000 | (1 << 16) | (uid))
#define LPM_ACT_SET		BIT(0)
#define LPM_ACT_CLR		BIT(1)
#define LPM_ACT_GET		BIT(2)

/* spm_dbg user ids (vendor mtk_lpm_module.h MT_SPM_DBG_SMC_UID_*) */
#define DBG_IDLE_PWR_CTRL	0
#define DBG_SUSPEND_PWR_CTRL	2
#define DBG_RC_SWITCH		5
#define DBG_COND_CHECK		7
#define DBG_COND_BLOCK		8
#define DBG_DOE_RESOURCE_CTRL	17
#define DBG_DOE_RC		18

#define PW_WAKE_SRC		12	/* pwr_ctrl field index */
#define RC_NUM			3	/* bus26m, syspll, dram */
#define RES_NUM			5

static const char * const rc_name[] = { "bus26m", "syspll", "dram", "cpu_buck_ldo" };
/* resource-ctrl id -> the pwr_ctrl field BL31 writes (table at 0x48c346f0) */
static const u8 res_field[RES_NUM] = {
	0x25,	/* bus26m:  reg_spm_f26m_req */
	0x26,	/* infra:   reg_spm_infra_req */
	0x27,	/* syspll:  reg_spm_vrf18_req */
	0x24,	/* dram_s0: reg_spm_apsrc_req */
	0x28,	/* dram_s1: reg_spm_ddr_en_req */
};

static int sleep26m;
static bool s26_inited;
static void __iomem *s26_spm;
static void __iomem *s26_sram;

struct s26_regs {
	u32 cnt, dur, wake, pcm, dbg, src_req, req_sta0;
	u32 sram[LPM_SYSRAM_SIZE / 4];
};

static struct {
	int level;		/* level of the current window, 0 = none */
	bool cond_off;		/* bus26m condition check cleared */
	bool res_set;		/* resource-ctrl requests written */
	u8 res_old[2][RES_NUM];	/* [0] idle, [1] suspend */
	u8 rc_set;		/* constraints whose SW bit was set */
	struct s26_regs before;
} s26;

static struct {
	unsigned int windows, spm_ran, rc_bus26m, off26m;
	u32 run, dur, cnt, wake;
} s26_stat;

static unsigned long lpm_dbg(u32 uid, u32 act, u32 v1, u32 v2)
{
	struct arm_smccc_res res;

	arm_smccc_smc(MTK_SIP_MTK_LPM_CONTROL, LPM_SMC_SPM_DBG(uid), act, v1,
		      v2, 0, 0, 0, &res);
	return res.a0;
}

static void s26_read(struct s26_regs *r)
{
	int i;

	r->cnt = readl(s26_spm + SPM_VTCXO_EVENT_CNT);
	r->dur = readl(s26_spm + SPM_BK_VTCXO_DUR);
	r->wake = readl(s26_spm + SPM_BK_WAKE_EVENT);
	r->pcm = readl(s26_spm + SPM_BK_PCM_TIMER);
	r->dbg = readl(s26_spm + SPM_DEBUG_FLAG);
	r->src_req = readl(s26_spm + SPM_SRC_REQ);
	r->req_sta0 = readl(s26_spm + SPM_SRC_REQ_STA_0);
	for (i = 0; i < LPM_SYSRAM_SIZE / 4; i++)
		r->sram[i] = readl(s26_sram + 4 * i);
}

/* resource fields of one power-control table as 5 bits, -1 if out of range */
static int s26_res_get(int table, u8 *v)
{
	u32 uid = table ? DBG_SUSPEND_PWR_CTRL : DBG_IDLE_PWR_CTRL;
	int i, bits = 0;

	for (i = 0; i < RES_NUM; i++) {
		unsigned long r = lpm_dbg(uid, LPM_ACT_GET, res_field[i], 0);

		if (r > 1)
			return -1;
		if (v)
			v[i] = r;
		bits |= r << i;
	}
	return bits;
}

static void s26_map(void)
{
	struct device_node *np;
	struct resource res;

	if (s26_spm)
		return;
	np = of_find_compatible_node(NULL, NULL, "mediatek,sleep");
	if (!np || of_address_to_resource(np, 0, &res) ||
	    res.start != SPM_PHYS || resource_size(&res) < 0x1000) {
		of_node_put(np);
		pr_err("sleep26m: no mediatek,sleep node at %#x: stays inactive\n",
		       SPM_PHYS);
		return;
	}
	of_node_put(np);
	s26_sram = ioremap(LPM_SYSRAM_PHYS, LPM_SYSRAM_SIZE);
	s26_spm = s26_sram ? ioremap(SPM_PHYS, 0x1000) : NULL;
	if (!s26_spm) {
		if (s26_sram)
			iounmap(s26_sram);
		s26_sram = NULL;
		pr_err("sleep26m: ioremap failed: stays inactive\n");
	}
}

static int sleep26m_set(const char *val, const struct kernel_param *kp)
{
	int n, ret = kstrtoint(val, 0, &n);

	if (ret)
		return ret;
	if (n < 0 || n > 3)
		return -EINVAL;
	WRITE_ONCE(sleep26m, n);
	if (n && READ_ONCE(s26_inited))
		s26_map();
	return 0;
}

static const struct kernel_param_ops sleep26m_ops = {
	.set = sleep26m_set,
	.get = param_get_int,
};
module_param_cb(sleep26m, &sleep26m_ops, &sleep26m, 0644);
MODULE_PARM_DESC(sleep26m, "deeper suspend, 26 MHz off: 0 off (default), 1 observe, 2 + stock resource requests, 3 + bus26m condition check off");

static int sleep26m_stats_get(char *buf, const struct kernel_param *kp)
{
	return sysfs_emit(buf, "level=%d windows=%u spm_ran=%u rc_bus26m=%u off26m=%u last_run=%#x last_vtcxo_dur=%u last_vtcxo_cnt=%u last_wake=%#x\n",
			  READ_ONCE(sleep26m), s26_stat.windows, s26_stat.spm_ran,
			  s26_stat.rc_bus26m, s26_stat.off26m, s26_stat.run,
			  s26_stat.dur, s26_stat.cnt, s26_stat.wake);
}

static const struct kernel_param_ops sleep26m_stats_ops = {
	.get = sleep26m_stats_get,
};
module_param_cb(sleep26m_stats, &sleep26m_stats_ops, NULL, 0444);
MODULE_PARM_DESC(sleep26m_stats, "sleep26m counters (read only)");

/* end of prepare_late: the s2idle state is enabled, the CPUs go next */
static void sleep26m_enter(void)
{
	unsigned long ok[RC_NUM], chk, blk, wsrc;
	int level = READ_ONCE(sleep26m), ri, rs, i;
	bool sane;

	s26.level = 0;
	if (!level || !s26_spm)
		return;
	s26.level = level;
	s26.cond_off = false;
	s26.res_set = false;
	s26.rc_set = 0;
	s26_stat.windows++;
	s26_read(&s26.before);

	for (i = 0; i < RC_NUM; i++)
		ok[i] = lpm_dbg(DBG_RC_SWITCH, LPM_ACT_GET, i, 0);
	chk = lpm_dbg(DBG_COND_CHECK, LPM_ACT_GET, 0, 0);
	blk = lpm_dbg(DBG_COND_BLOCK, LPM_ACT_GET, 0, 0);
	wsrc = lpm_dbg(DBG_SUSPEND_PWR_CTRL, LPM_ACT_GET, PW_WAKE_SRC, 0);
	ri = s26_res_get(0, s26.res_old[0]);
	rs = s26_res_get(1, s26.res_old[1]);
	sane = ok[0] <= 1 && ok[1] <= 1 && ok[2] <= 1 && chk <= 1 &&
	       wsrc && wsrc <= U32_MAX && ri >= 0 && rs >= 0;
	pr_info("sleep26m=%d enter: valid bus26m %lu syspll %lu dram %lu, bus26m cond_check %lu cond_block %#lx, spm res idle %#x suspend %#x, wake_src %#lx, src_req %#x req_sta0 %#x, vtcxo dur %u cnt %#x\n",
		level, ok[0], ok[1], ok[2], chk, blk, ri, rs, wsrc,
		s26.before.src_req, s26.before.req_sta0, s26.before.dur,
		s26.before.cnt);
	if (level < 2)
		return;
	if (!sane) {
		pr_warn("sleep26m: firmware answers out of range: nothing changed for this suspend\n");
		return;
	}

	/* stock mtk_lpm_resource_ctrl_parsing(): every resource-ctrl id, value 0 */
	for (i = 0; i < RES_NUM; i++)
		lpm_dbg(DBG_DOE_RESOURCE_CTRL, LPM_ACT_SET, i, 0);
	s26.res_set = true;
	/* stock mtk_lpm_rc_parsing() sets bus26m, syspll and dram; only where off */
	for (i = 0; i < RC_NUM; i++) {
		if (ok[i])
			continue;
		lpm_dbg(DBG_DOE_RC, LPM_ACT_SET, i, 0);
		if (lpm_dbg(DBG_RC_SWITCH, LPM_ACT_GET, i, 0) == 1)
			s26.rc_set |= BIT(i);
	}
	if (level >= 3 && chk == 1) {
		lpm_dbg(DBG_COND_CHECK, LPM_ACT_CLR, 0, 0);
		s26.cond_off = !lpm_dbg(DBG_COND_CHECK, LPM_ACT_GET, 0, 0);
	}
	pr_info("sleep26m: set for this suspend: spm res idle %#x suspend %#x (were %#x %#x), constraints enabled %#x, bus26m valid %lu, cond_check %s\n",
		s26_res_get(0, NULL), s26_res_get(1, NULL), ri, rs, s26.rc_set,
		lpm_dbg(DBG_RC_SWITCH, LPM_ACT_GET, 0, 0),
		s26.cond_off ? "off" : "unchanged");
}

/* first step after the s2idle loop: read what the sleep did, put back */
static void sleep26m_exit(void)
{
	struct s26_regs a;
	unsigned long blk[RC_NUM];
	u32 run, rc;
	bool ran, off;
	int i, t;

	if (!s26.level)
		return;
	s26_read(&a);
	for (i = 0; i < RC_NUM; i++)
		blk[i] = lpm_dbg(DBG_COND_BLOCK, LPM_ACT_GET, i, 0);

	if (s26.cond_off)
		lpm_dbg(DBG_COND_CHECK, LPM_ACT_SET, 0, 0);
	for (i = 0; i < RC_NUM; i++)
		if (s26.rc_set & BIT(i))
			lpm_dbg(DBG_DOE_RC, LPM_ACT_CLR, i, 0);
	if (s26.res_set)
		for (t = 0; t < 2; t++)
			for (i = 0; i < RES_NUM; i++)
				if (s26.res_old[t][i])
					lpm_dbg(t ? DBG_SUSPEND_PWR_CTRL : DBG_IDLE_PWR_CTRL,
						LPM_ACT_SET, res_field[i],
						s26.res_old[t][i]);

	run = a.sram[LPM_RUN / 4];
	rc = run & 0xf;
	ran = a.pcm != s26.before.pcm ||
	      a.sram[LPM_TS_HI / 4] != s26.before.sram[LPM_TS_HI / 4] ||
	      a.sram[LPM_TS_LO / 4] != s26.before.sram[LPM_TS_LO / 4];
	off = ran && (a.dur || (a.cnt & 0xffff));
	s26_stat.spm_ran += ran;
	s26_stat.rc_bus26m += ran && rc == 0;
	s26_stat.off26m += off;
	s26_stat.run = run;
	s26_stat.dur = a.dur;
	s26_stat.cnt = a.cnt & 0xffff;
	s26_stat.wake = a.wake;
	pr_info("sleep26m=%d exit: spm %s, constraint %s (run %#x step %u flags %#x), 26M %s: vtcxo dur %u cnt %#x, wake %#x, pcm %#x, debug %#x, req_sta0 %#x, cond_block bus26m %#lx syspll %#lx dram %#lx\n",
		s26.level, ran ? "ran" : "did not run",
		rc < ARRAY_SIZE(rc_name) ? rc_name[rc] : "?", run,
		a.sram[LPM_STEP / 4], a.sram[LPM_RC_FLAGS / 4],
		off ? "OFF" : "on", a.dur, a.cnt, a.wake, a.pcm, a.dbg,
		a.req_sta0, blk[0], blk[1], blk[2]);
	if (s26.res_set || s26.rc_set || s26.cond_off)
		pr_info("sleep26m: restored: spm res idle %#x suspend %#x, bus26m cond_check %lu\n",
			s26_res_get(0, NULL), s26_res_get(1, NULL),
			lpm_dbg(DBG_COND_CHECK, LPM_ACT_GET, 0, 0));
	s26.level = 0;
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
	sleep26m_enter();
	return 0;
}

/* First step after the s2idle loop: put back what prepare_late changed. */
static void mcupm_lp_s2idle_restore_early(void)
{
	unsigned int cpu, n = 0;
	int i;

	sleep26m_exit();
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
	/* sleep26m from the command line: map now; later writes map on demand */
	WRITE_ONCE(s26_inited, true);
	if (READ_ONCE(sleep26m)) {
		s26_map();
		pr_info("sleep26m=%d from the command line\n", READ_ONCE(sleep26m));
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
