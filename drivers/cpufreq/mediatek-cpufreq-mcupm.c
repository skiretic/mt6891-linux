// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6893 CPU DVFS through the MCUPM firmware ("CPU HVFS").
 *
 * On MT6893/MT6891 the vendor 4.19 kernel does not touch the CPU PLLs or the
 * CPU rails.  It hands an OPP table to the MCUPM co-processor through a shared
 * SRAM ("CSRAM", 0x0011bc00, 5 KiB), starts the firmware with mailbox
 * commands, and from then on only writes an OPP index per cluster.  The
 * firmware programs ARMPLL/CCIPLL and the MT6315/MT6359P CPU rails itself.
 * This driver speaks that protocol (vendor mtk_cpufreq_hybrid.c, cpufreq_v1,
 * mach/mt6893; CONFIG_MTK_CPU_MSSV=y numbering of the IPI commands).  The
 * MCUPM firmware itself is loaded and started by the preloader ("[BLDR] MCUPM
 * part. load & reset finished"); its DRAM (MCUPM-reserved, 0x7f500000) is
 * reserved in the board tree.
 *
 * Linux never writes a regulator.  To seed the firmware with the current rail
 * voltages (IPI_INIT_VOLT_SETTING) the driver READS the MT6315 VBUCK target
 * registers over SPMI and the MT6359P VSRAM_PROC LDO registers over PWRAP.
 *
 * Bring-up safety:
 *  - mode=0 (default): map, log CSRAM and the mailbox status, read the rails,
 *    register nothing, send nothing.
 *  - mode=1: refuse unless the rails are in the state the stock kernel hands
 *    the firmware and the OPP table is inside the vendor limits; liveness ping on the platform channel (the stock "mcupm_alive"
 *    query, cmd 0xDEAD); then the stock sequence.  Every IPI must be acked
 *    within 2 s.  Any failure before IPI_DVFS_INIT leaves the CPUs exactly as
 *    LK left them (the firmware has not taken over); a failure after it marks
 *    the clusters off again and registers no cpufreq driver.
 *  - mode=2: as mode=1 without the liveness ping (for a firmware that only
 *    answers it after the stock PLT_INIT handshake).
 *
 * Diagnostics (debugfs mtk-mcupm-cpufreq/): csram (raw), notify, state (what
 * cpufreq asked for, what was written, what the firmware reports, the rails as
 * the firmware and the PMICs report them), fwlog (the firmware's DVFS log ring
 * decoded).  trace=N lets a 250 ms monitor log up to N request/read-back
 * lines to dmesg.
 *
 * Copyright (C) 2026 rp4pro bring-up
 */

#include <linux/bits.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spmi.h>
#include <linux/workqueue.h>

#include "mediatek-cpufreq-mcupm-eem.h"

static int mode;
module_param(mode, int, 0444);
MODULE_PARM_DESC(mode, "0: read-only probe (default), 1: ping MCUPM, start DVFS, register cpufreq, 2: as 1 without the ping");

static int trace;
static int mcupm_trace_set(const char *val, const struct kernel_param *kp);
static const struct kernel_param_ops mcupm_trace_ops = {
	.set = mcupm_trace_set,
	.get = param_get_int,
};
module_param_cb(trace, &mcupm_trace_ops, &trace, 0644);
MODULE_PARM_DESC(trace, "request/read-back lines the monitor may still log to dmesg (0: monitor off); writable");

/*
 * Per-chip voltage calibration (SVS/EEM INIT02, mediatek-cpufreq-mcupm-eem.c).
 * eem=1 computes and logs only (image 28e).  eem=2 (image 28a) also hands the
 * calibrated table to the firmware, at INIT_PTBL, before DVFS starts, but
 * only if the EEM object's checks and mcupm_eem_apply()'s own checks pass;
 * anything else = the nominal FY_26G26G table, as eem=0/1.  Never stored: a
 * boot without eem=2 is the nominal table.
 */
static int eem;
module_param(eem, int, 0444);
MODULE_PARM_DESC(eem, "SVS/EEM: 0 nominal, not run (default), 1 compute and log, 2 compute and apply at DVFS start if every check passes");

/* ------------------------------------------------------------ CSRAM layout */
#define CSRAM_SIZE		0x1400
#define OFFS_TBL_S		0x0010	/* OPP table, 36 words per cluster */
#define OFFS_TBL_E		0x0250
#define OFFS_DATA_S		0x02a0
#define OFFS_TURBO_DIS		0x02b8
#define OFFS_SCHED_DIS		0x02bc
#define OFFS_STRESS_EN		0x02c0
/* vendor "EEM Update Flag" per DVFS domain: read for debugfs only, never written */
#define OFFS_EEM_S		0x0300
#define OFFS_PPM_LIMIT_S	0x0320	/* (max-perf idx << 16) | min-perf idx */
/* firmware's view of the rails, 10 uV: vproc2, vproc1, vsram2, vsram1 */
#define OFFS_CUR_VPROC_S	0x032c
#define OFFS_CUR_FREQ_S		0x0354	/* current OPP index per cluster */
#define OFFS_WFI_S		0x037c	/* requested OPP index per cluster */
/* firmware DVFS log ring: {time lo, time hi (ns), LL, L, B, CCI} per entry */
#define OFFS_LOG_S		0x03d0
#define DVFS_LOG_NUM		125
#define ENTRY_EACH_LOG		6
#define OFFS_CCI_TBL_S		0x0fa0	/* 32 x 16 bytes, CCI index map */
/* not in the vendor header; run 21t: kHz the firmware runs LL, L, B, CCI at */
#define OFFS_FW_KHZ_S		0x11e0
#define OFFS_CLUSTER_ONOFF_S	0x1224

#define REPO_GUARD0		0x55aa55aa
#define REPO_GUARD1		0xaa55aa55
#define CPUDVFS_CLUSTER_ON	0x43434f4e	/* "CCON" */
#define CPUDVFS_CLUSTER_OFF	0x43434f46	/* "CCOF" */

#define NR_FREQ			16
#define NR_DVFS			4	/* LL, L, B, CCI */
#define NR_CLUSTERS		3	/* cpufreq policies: LL, L, B */
#define TBL_WORDS_PER_DVFS	36

/*
 * ------------------------------------------------------------ MCUPM mailbox
 * Vendor mcupm_ipi_table.h (mt6893): 5 mailboxes of 40 slots; pin n of
 * mailbox n; send message at slot 0, the answer at slot 20 (+0x50).  The
 * doorbell/status registers are shared, one bit per mailbox.
 */
#define MBOX_SEND_OFFS		0x00
#define MBOX_RECV_OFFS		0x50
#define MBOX_REG_SEND_STA	0x150
#define MBOX_REG_SET		0x154
#define MBOX_REG_CLR		0x074
#define MBOX_REG_RECV_STA	0x078
#define PLATFORM_PIN		0	/* CH_S_PLATFORM, mailbox 0 */
#define CPU_DVFS_PIN		1	/* CH_S_CPU_DVFS, mailbox 1 */
#define IPI_TIMEOUT_US		2000000

#define MCUPM_PLT_ALIVE		0xdead	/* stock mcupm_alive_show() */

enum {
	IPI_DVFS_INIT_PTBL	= 0,
	IPI_DVFS_INIT		= 1,
	IPI_INIT_VOLT_SETTING	= 10,	/* with CONFIG_MTK_CPU_MSSV=y */
};

/* -------------------------------------------------------- PMIC (read only) */
#define MT6315_BUCK_TOP_ELR0	0x1449	/* vbuck1 vsel */
#define MT6315_BUCK_TOP_ELR4	0x144d	/* vbuck3 vsel */

#define MT6359P_HWCID		0x0008
#define MT6359P_CHIP_VER	0x5930
/* RG = requested selector (ELR), DA = selector the LDO is running at */
#define MT6359_VSRAM_PROC1_RG	0x1b40
#define MT6359_VSRAM_PROC2_RG	0x1b42
#define MT6359_VSRAM_PROC1_DA	0x1e8e
#define MT6359_VSRAM_PROC2_DA	0x1eac
#define MT6359P_VSRAM_PROC1_RG	0x1b44
#define MT6359P_VSRAM_PROC2_RG	0x1b46
#define MT6359P_VSRAM_PROC1_DA	0x1e90
#define MT6359P_VSRAM_PROC2_DA	0x1eb0
#define VSRAM_DA_SHIFT		8
#define VSRAM_VOSEL_MASK	0x7f

/* vendor mach/mt6893/mtk_cpufreq_platform.h, 10 uV units */
#define MIN_VPROC_VOLT		60000
#define MAX_VPROC_VOLT		112000
#define MAX_VSRAM_VOLT		112000
#define MAX_DIFF_VSRAM_VPROC	25000
/*
 * Lowest VSRAM_PROC the stock MCUPM setup is seen with.  The vendor
 * MIN_VSRAM_VOLT (850 mV) only clamps the AP-side voltage stepping
 * (mtk_cpufreq_main.c set_cur_volt_wrapper), which is compiled out with
 * CONFIG_HYBRID_CPU_DVFS (MCUPM owns the rails).  On this board the
 * preloader leaves vproc1 650 mV / vsram_proc1 750 mV ("vproc/vsram run as hw
 * default", expdb), the stock kernel passes those to IPI_INIT_VOLT_SETTING,
 * and stock Android runs with vsram_proc1 750 mV at vproc1 618.75 mV.
 * 750 mV = vendor VBOOT_VOLT / eem VBOOT_PMIC_VAL.
 */
#define MIN_VSRAM_BOOT_VOLT	75000

#define MON_PERIOD_MS		250
#define MON_LAG_MS		1000

/*
 * FY_26G26G, the table the stock kernel selects for CPU level 0 (efuse
 * segment 0x10).  {MHz, vproc in 6.25 mV steps, post_div, clk_div}, fastest
 * first, OPP index = row.  Byte-identical copy found in the fw 167 kernel.
 */
static const u16 fy_26g26g[NR_DVFS * NR_FREQ][4] = {
		{ 2000, 160, 1, 1 },
		{ 1800, 152, 1, 1 },
		{ 1725, 149, 1, 1 },
		{ 1625, 145, 1, 1 },
		{ 1525, 141, 2, 1 },
		{ 1450, 138, 2, 1 },
		{ 1350, 134, 2, 1 },
		{ 1250, 130, 2, 1 },
		{ 1075, 123, 2, 1 },
		{ 1000, 120, 2, 1 },
		{ 925, 117, 2, 1 },
		{ 850, 114, 2, 1 },
		{ 750, 110, 2, 1 },
		{ 675, 107, 4, 1 },
		{ 600, 104, 4, 1 },
		{ 500, 104, 4, 1 },
		{ 2600, 168, 1, 1 },
		{ 2507, 165, 1, 1 },
		{ 2354, 160, 1, 1 },
		{ 2200, 155, 1, 1 },
		{ 1985, 147, 1, 1 },
		{ 1855, 143, 1, 1 },
		{ 1740, 139, 1, 1 },
		{ 1624, 135, 1, 1 },
		{ 1537, 133, 2, 1 },
		{ 1451, 130, 2, 1 },
		{ 1335, 126, 2, 1 },
		{ 1162, 120, 2, 1 },
		{ 1046, 116, 2, 1 },
		{ 902, 111, 2, 1 },
		{ 700, 104, 4, 1 },
		{ 437, 104, 4, 1 },
		{ 2600, 168, 1, 1 },
		{ 2529, 165, 1, 1 },
		{ 2410, 161, 1, 1 },
		{ 2292, 157, 1, 1 },
		{ 2127, 151, 1, 1 },
		{ 2032, 148, 1, 1 },
		{ 1938, 144, 1, 1 },
		{ 1820, 140, 1, 1 },
		{ 1745, 137, 1, 1 },
		{ 1632, 133, 1, 1 },
		{ 1482, 128, 2, 1 },
		{ 1370, 124, 2, 1 },
		{ 1258, 120, 2, 1 },
		{ 1108, 116, 2, 1 },
		{ 921, 111, 2, 1 },
		{ 659, 104, 4, 1 },
		{ 1700, 160, 1, 1 },
		{ 1540, 160, 2, 1 },
		{ 1400, 160, 2, 1 },
		{ 1322, 155, 2, 1 },
		{ 1288, 152, 2, 1 },
		{ 1255, 150, 2, 1 },
		{ 1182, 145, 2, 1 },
		{ 1092, 139, 2, 1 },
		{ 1021, 134, 2, 1 },
		{ 949, 130, 2, 1 },
		{ 895, 126, 2, 1 },
		{ 824, 121, 2, 1 },
		{ 770, 118, 2, 1 },
		{ 716, 115, 4, 1 },
		{ 627, 110, 4, 1 },
		{ 520, 104, 4, 1 },
};

/*
 * The table handed to the firmware: fy_26g26g, or with eem=2 eem_tbl = a copy
 * of it whose vproc column holds the calibrated voltages (frequencies and
 * dividers unchanged), set once in probe before mcupm_start() and never
 * changed afterwards (mcupm_eem_apply()).
 */
static u16 eem_tbl[NR_DVFS * NR_FREQ][4];
static const u16 (*opp_tbl)[4] = fy_26g26g;
static char eem_apply_state[128] = "not requested (eem != 2)";

/*
 * the driver's own limits for a calibrated table (svs-eem.md s3.1.2); image
 * 31: 200 mV under nominal, a sanity bound against nonsense only (stock has
 * no such rule and runs this unit 106-181 mV under nominal, FINDINGS P46)
 */
#define EEM_MAX_DROP_STEPS	32	/* 200 mV under nominal */
#define EEM_FLOOR_VOLT		60000	/* 600 mV, 10 uV units */

/* CCI_26G26G: CCI OPP index for (LL/L/B max index, row), 2 modes x 16 rows */
static const u8 cci_26g26g[2 * NR_FREQ][NR_FREQ] = {
	{  4,  5,  6,  6,  7,  8,  8,  8,  8,  8,  8,  8,  8,  8,  8,  8 },
	{  4,  5,  6,  6,  7,  8,  9, 10, 10, 10, 10, 10, 10, 10, 10, 10 },
	{  4,  5,  6,  6,  7,  8,  9, 10, 10, 10, 10, 10, 10, 10, 10, 10 },
	{  4,  5,  6,  6,  7,  8,  9, 10, 10, 11, 11, 11, 11, 11, 11, 11 },
	{  4,  5,  6,  6,  7,  8,  9, 10, 10, 11, 12, 12, 12, 12, 12, 12 },
	{  4,  5,  6,  6,  7,  8,  9, 10, 10, 11, 13, 13, 13, 13, 13, 13 },
	{  4,  5,  6,  6,  7,  8,  9, 10, 10, 11, 13, 13, 13, 13, 13, 13 },
	{  4,  5,  6,  6,  7,  8,  9, 10, 10, 11, 13, 13, 14, 14, 14, 14 },
	{  4,  5,  6,  6,  7,  8,  9, 10, 10, 11, 13, 13, 14, 15, 15, 15 },
	{  4,  5,  6,  6,  7,  8,  9, 10, 10, 11, 13, 13, 14, 15, 15, 15 },
	{  4,  5,  6,  6,  7,  8,  9, 10, 10, 11, 13, 13, 14, 15, 15, 15 },
	{  4,  5,  6,  6,  7,  8,  9, 10, 10, 11, 13, 13, 14, 15, 15, 15 },
	{  4,  5,  6,  6,  7,  8,  9, 10, 10, 11, 13, 13, 14, 15, 15, 15 },
	{  4,  5,  6,  6,  7,  8,  9, 10, 10, 11, 13, 13, 14, 15, 15, 15 },
	{  4,  5,  6,  6,  7,  8,  9, 10, 10, 11, 13, 13, 14, 15, 15, 15 },
	{  4,  5,  6,  6,  7,  8,  9, 10, 10, 11, 13, 13, 14, 15, 15, 15 },
	{  0,  0,  0,  1,  1,  2,  2,  2,  2,  2,  2,  2,  2,  2,  2,  2 },
	{  0,  0,  0,  1,  1,  2,  3,  4,  5,  5,  5,  5,  5,  5,  5,  5 },
	{  0,  0,  0,  1,  1,  2,  3,  4,  5,  6,  6,  6,  6,  6,  6,  6 },
	{  0,  0,  0,  1,  1,  2,  3,  4,  5,  6,  6,  6,  6,  6,  6,  6 },
	{  0,  0,  0,  1,  1,  2,  3,  4,  5,  6,  7,  7,  7,  7,  7,  7 },
	{  0,  0,  0,  1,  1,  2,  3,  4,  5,  6,  8,  8,  8,  8,  8,  8 },
	{  0,  0,  0,  1,  1,  2,  3,  4,  5,  6,  8,  9,  9,  9,  9,  9 },
	{  0,  0,  0,  1,  1,  2,  3,  4,  5,  6,  8,  9, 10, 10, 10, 10 },
	{  0,  0,  0,  1,  1,  2,  3,  4,  5,  6,  8,  9, 10, 12, 12, 12 },
	{  0,  0,  0,  1,  1,  2,  3,  4,  5,  6,  8,  9, 10, 12, 13, 13 },
	{  0,  0,  0,  1,  1,  2,  3,  4,  5,  6,  8,  9, 10, 12, 14, 14 },
	{  0,  0,  0,  1,  1,  2,  3,  4,  5,  6,  8,  9, 10, 12, 14, 14 },
	{  0,  0,  0,  1,  1,  2,  3,  4,  5,  6,  8,  9, 10, 12, 14, 15 },
	{  0,  0,  0,  1,  1,  2,  3,  4,  5,  6,  8,  9, 10, 12, 14, 15 },
	{  0,  0,  0,  1,  1,  2,  3,  4,  5,  6,  8,  9, 10, 12, 14, 15 },
	{  0,  0,  0,  1,  1,  2,  3,  4,  5,  6,  8,  9, 10, 12, 14, 15 },
};

/* what cpufreq asked for, per cluster (diagnostics; written without a lock) */
struct mcupm_cluster_stat {
	unsigned long nr_fast;		/* ->fast_switch() calls */
	unsigned long nr_target;	/* ->target_index() calls */
	u32 asked_khz;			/* frequency of the last request */
	u32 wrote_idx;			/* OPP index it put in OFFS_WFI_S */
	/* monitor */
	u32 mon_wfi, mon_cur;
	bool mon_called;		/* first request already logged */
	unsigned long lag_since;	/* jiffies | 1; 0: the firmware follows */
	bool lag_warned;
};

struct mcupm_cpufreq {
	struct device *dev;
	void __iomem *csram;
	void __iomem *mbox0;		/* platform channel */
	void __iomem *mbox;		/* CPU DVFS channel (mailbox 1) */
	void __iomem *mbox_regs;
	struct regmap *pwrap;
	struct spmi_controller *spmi;
	bool mt6359p;
	/* 10 uV units; [0] = proc1/sram1 (L+B), [1] = proc2/sram2 (LL+CCI) */
	u32 vproc[2], vsram[2], vsram_rg[2];
	struct cpufreq_frequency_table table[NR_CLUSTERS][NR_FREQ + 1];
	struct mcupm_cluster_stat stat[NR_CLUSTERS];
	struct delayed_work mon;
	u32 notify[4];
	unsigned long notify_cnt;
	struct dentry *dbg;
	struct debugfs_regset32 regset;
	struct debugfs_reg32 *regs;
};

static struct mcupm_cpufreq *mcf;

static const u16 (*dvfs_row(int dvfs, int idx))[4]
{
	return &opp_tbl[dvfs * NR_FREQ + idx];
}

static int cpu_to_cluster(unsigned int cpu)
{
	if (cpu < 4)
		return 0;
	if (cpu < 7)
		return 1;
	return 2;
}

/* ---------------------------------------------------------------- PMIC reads */

static int spmi_read_u8(struct spmi_controller *ctrl, u8 usid, u16 reg, u8 *val)
{
	struct spmi_device *sdev;
	int ret;

	sdev = spmi_device_alloc(ctrl);
	if (!sdev)
		return -ENOMEM;
	sdev->usid = usid;
	ret = spmi_ext_register_readl(sdev, reg, val, 1);
	put_device(&sdev->dev);
	return ret;
}

static int mcupm_read_vsram(struct mcupm_cpufreq *m, int i)
{
	static const u16 rg_p[2] = { MT6359P_VSRAM_PROC1_RG, MT6359P_VSRAM_PROC2_RG };
	static const u16 da_p[2] = { MT6359P_VSRAM_PROC1_DA, MT6359P_VSRAM_PROC2_DA };
	static const u16 rg[2] = { MT6359_VSRAM_PROC1_RG, MT6359_VSRAM_PROC2_RG };
	static const u16 da[2] = { MT6359_VSRAM_PROC1_DA, MT6359_VSRAM_PROC2_DA };
	unsigned int r, d;
	int ret;

	ret = regmap_read(m->pwrap, m->mt6359p ? rg_p[i] : rg[i], &r);
	if (ret)
		return ret;
	ret = regmap_read(m->pwrap, m->mt6359p ? da_p[i] : da[i], &d);
	if (ret)
		return ret;
	/* LDO: 500 mV + 6.25 mV per step */
	m->vsram_rg[i] = 50000 + (r & VSRAM_VOSEL_MASK) * 625;
	m->vsram[i] = 50000 + ((d >> VSRAM_DA_SHIFT) & VSRAM_VOSEL_MASK) * 625;
	return 0;
}

static int mcupm_read_rails(struct mcupm_cpufreq *m)
{
	unsigned int hwcid;
	u8 sel;
	int ret, i;

	/* vproc1 = MT6315 usid 6 vbuck1 (L+B), vproc2 = usid 7 vbuck3 (LL+CCI) */
	ret = spmi_read_u8(m->spmi, 6, MT6315_BUCK_TOP_ELR0, &sel);
	if (ret)
		return ret;
	m->vproc[0] = sel * 625;
	ret = spmi_read_u8(m->spmi, 7, MT6315_BUCK_TOP_ELR4, &sel);
	if (ret)
		return ret;
	m->vproc[1] = sel * 625;

	/* MT6359P moved the VSRAM_PROC registers (mt6359-regulator.c) */
	ret = regmap_read(m->pwrap, MT6359P_HWCID, &hwcid);
	if (ret)
		return ret;
	m->mt6359p = hwcid >= MT6359P_CHIP_VER;
	for (i = 0; i < 2; i++) {
		ret = mcupm_read_vsram(m, i);
		if (ret)
			return ret;
	}

	dev_info(m->dev, "pmic hwcid 0x%04x (%s)\n", hwcid,
		 m->mt6359p ? "MT6359P" : "MT6359");
	dev_info(m->dev, "rails (read-only): vproc1 %u uV vsram1 %u uV (rg %u), vproc2 %u uV vsram2 %u uV (rg %u)\n",
		 m->vproc[0] * 10, m->vsram[0] * 10, m->vsram_rg[0] * 10,
		 m->vproc[1] * 10, m->vsram[1] * 10, m->vsram_rg[1] * 10);
	return 0;
}

/*
 * The rails must look like what the stock kernel hands MCUPM at
 * IPI_INIT_VOLT_SETTING: vproc inside the vendor range, vsram between the
 * boot floor (750 mV) and the vendor maximum, LDO settled (running selector
 * = requested selector), vproc <= vsram <= vproc + 250 mV.  Linux writes no
 * rail either way; these are the values the firmware starts from.
 */
static bool rails_sane(struct mcupm_cpufreq *m)
{
	bool ok = true;
	int i;

	for (i = 0; i < 2; i++) {
		u32 p = m->vproc[i], s = m->vsram[i], r = m->vsram_rg[i];

		if (p < MIN_VPROC_VOLT || p > MAX_VPROC_VOLT) {
			dev_err(m->dev, "vproc%d %u uV outside %u..%u\n", i + 1,
				p * 10, MIN_VPROC_VOLT * 10, MAX_VPROC_VOLT * 10);
			ok = false;
		}
		if (s < MIN_VSRAM_BOOT_VOLT || s > MAX_VSRAM_VOLT ||
		    r < MIN_VSRAM_BOOT_VOLT || r > MAX_VSRAM_VOLT) {
			dev_err(m->dev, "vsram%d %u uV (rg %u) outside %u..%u\n",
				i + 1, s * 10, r * 10, MIN_VSRAM_BOOT_VOLT * 10,
				MAX_VSRAM_VOLT * 10);
			ok = false;
		}
		if (s != r) {
			dev_err(m->dev, "vsram%d running %u uV but set to %u uV (not settled)\n",
				i + 1, s * 10, r * 10);
			ok = false;
		}
		if (s < p || s - p > MAX_DIFF_VSRAM_VPROC) {
			dev_err(m->dev, "vsram%d %u uV vs vproc%d %u uV: need 0..%u uV above\n",
				i + 1, s * 10, i + 1, p * 10,
				MAX_DIFF_VSRAM_VPROC * 10);
			ok = false;
		}
	}
	return ok;
}

/* every OPP voltage we hand the firmware must be inside the vendor limits */
static bool table_sane(struct mcupm_cpufreq *m)
{
	int d, i;

	for (d = 0; d < NR_DVFS; d++) {
		for (i = 0; i < NR_FREQ; i++) {
			const u16 *row = *dvfs_row(d, i);
			u32 v = row[1] * 625;

			if (v < MIN_VPROC_VOLT || v > MAX_VPROC_VOLT || !row[0] ||
			    (i && row[0] > (*dvfs_row(d, i - 1))[0])) {
				dev_err(m->dev, "OPP table dvfs %d row %d bad (%u MHz %u uV)\n",
					d, i, row[0], v * 10);
				return false;
			}
		}
	}
	return true;
}

/* ------------------------------------------------------------------- mailbox */

static void mbox_log_status(struct mcupm_cpufreq *m, const char *when)
{
	dev_info(m->dev, "mbox %s: send sta 0x%08x recv sta 0x%08x\n", when,
		 readl(m->mbox_regs + MBOX_REG_SEND_STA),
		 readl(m->mbox_regs + MBOX_REG_RECV_STA));
}

/*
 * One request/answer on mailbox @pin: the stock mtk_ipi_send_compl() in
 * IPI_SEND_POLLING mode (mtk_rpmsg_mbox.c mtk_mbox_send + mtk_mbox_polling).
 * A stale answer bit (an MCUPM message nobody consumed) is cleared first so
 * it cannot pass for the ack.
 */
static int mcupm_ipi(struct mcupm_cpufreq *m, void __iomem *mbox, int pin,
		     const u32 *msg, int len, u32 *ack)
{
	u32 sta, bit = BIT(pin);
	int ret, i;

	sta = readl(m->mbox_regs + MBOX_REG_RECV_STA);
	if (sta & bit) {
		dev_warn(m->dev, "pin %d: stale answer %08x, cleared\n", pin,
			 readl(mbox + MBOX_RECV_OFFS));
		writel(bit, m->mbox_regs + MBOX_REG_CLR);
	}

	ret = readl_poll_timeout(m->mbox_regs + MBOX_REG_SEND_STA, sta,
				 !(sta & bit), 100, IPI_TIMEOUT_US);
	if (ret) {
		dev_err(m->dev, "pin %d cmd 0x%x: send busy (0x%08x)\n",
			pin, msg[0], sta);
		return ret;
	}

	for (i = 0; i < len; i++)
		writel(msg[i], mbox + MBOX_SEND_OFFS + 4 * i);
	mb();	/* SRAM writes visible before the doorbell */
	writel(bit, m->mbox_regs + MBOX_REG_SET);

	ret = readl_poll_timeout(m->mbox_regs + MBOX_REG_RECV_STA, sta,
				 sta & bit, 100, IPI_TIMEOUT_US);
	if (ret) {
		dev_err(m->dev, "pin %d cmd 0x%x: no answer from MCUPM (send 0x%08x recv 0x%08x)\n",
			pin, msg[0], readl(m->mbox_regs + MBOX_REG_SEND_STA),
			sta);
		return ret;
	}
	writel(bit, m->mbox_regs + MBOX_REG_CLR);
	for (i = 0; i < 4; i++)
		ack[i] = readl(mbox + MBOX_RECV_OFFS + 4 * i);
	return 0;
}

static int mcupm_dvfs_ipi(struct mcupm_cpufreq *m, u32 cmd, u32 a0, u32 a1, u32 a2)
{
	u32 msg[4] = { cmd, a0, a1, a2 }, ack[4];
	int ret;

	ret = mcupm_ipi(m, m->mbox, CPU_DVFS_PIN, msg, 4, ack);
	if (ret)
		return ret;
	dev_info(m->dev, "ipi %u (%u %u %u) ack %08x %08x %08x %08x\n",
		 cmd, a0, a1, a2, ack[0], ack[1], ack[2], ack[3]);
	return 0;
}

/* stock mcupm_alive_show(): platform channel, answer word != 0 = alive */
static int mcupm_ping(struct mcupm_cpufreq *m)
{
	u32 msg[3] = { MCUPM_PLT_ALIVE, 0, 0 }, ack[4];
	int ret;

	ret = mcupm_ipi(m, m->mbox0, PLATFORM_PIN, msg, 3, ack);
	if (ret)
		return ret;
	dev_info(m->dev, "MCUPM alive query: answer %08x\n", ack[0]);
	return ack[0] ? 0 : -ENODEV;
}

/*
 * After IPI_DVFS_INIT MCUPM posts log notifications on the CPU DVFS answer
 * pin (stock Ripi_cpu_dvfs_thread consumes them).  Consume them too so the
 * firmware never waits on a full mailbox.
 */
static irqreturn_t mcupm_notify_irq(int irq, void *data)
{
	struct mcupm_cpufreq *m = data;
	int i;

	if (!(readl(m->mbox_regs + MBOX_REG_RECV_STA) & BIT(CPU_DVFS_PIN)))
		return IRQ_NONE;
	for (i = 0; i < 4; i++)
		m->notify[i] = readl(m->mbox + MBOX_RECV_OFFS + 4 * i);
	writel(BIT(CPU_DVFS_PIN), m->mbox_regs + MBOX_REG_CLR);
	m->notify_cnt++;
	return IRQ_HANDLED;
}

/* ---------------------------------------------------------- firmware start */

static void mcupm_write_tables(struct mcupm_cpufreq *m)
{
	void __iomem *c = m->csram;
	int d, i, r;

	/* init_cpuhvfs_debug_repo(): guards, clear data area, full PPM range */
	writel(REPO_GUARD0, c + 0x0);
	writel(REPO_GUARD1, c + 0x4);
	writel(REPO_GUARD0, c + 0x8);
	writel(REPO_GUARD1, c + 0xc);
	memset_io(c + OFFS_DATA_S, 0, CSRAM_SIZE - OFFS_DATA_S);
	writel(REPO_GUARD0, c + OFFS_DATA_S);
	for (i = 0; i < NR_CLUSTERS; i++)
		writel((0 << 16) | (NR_FREQ - 1), c + OFFS_PPM_LIMIT_S + 4 * i);
	/*
	 * Not in the stock order: request the slowest OPP until cpufreq asks
	 * for more (the cleared data area would otherwise request OPP 0, the
	 * fastest, the moment a cluster is marked on).
	 */
	for (i = 0; i < NR_CLUSTERS; i++)
		writel(NR_FREQ - 1, c + OFFS_WFI_S + 4 * i);

	/* cpuhvfs_pvt_tbl_create() */
	memset_io(c + OFFS_TBL_S, 0, OFFS_TBL_E - OFFS_TBL_S);
	for (d = 0; d < NR_DVFS; d++) {
		void __iomem *t = c + OFFS_TBL_S + 4 * TBL_WORDS_PER_DVFS * d;

		for (i = 0; i < NR_FREQ; i++) {
			const u16 *row = *dvfs_row(d, i);

			writel(((row[1] & 0xfff) << 16) | row[0], t + 4 * i);
			writel(((row[3] & 0xff) << 16) | (row[2] & 0xff),
			       t + 4 * (NR_FREQ + i));
		}
		writel(0xffffffff, t + 4 * 2 * NR_FREQ);
	}
	for (r = 0; r < 2 * NR_FREQ; r++)
		for (i = 0; i < NR_FREQ; i++)
			writeb(cci_26g26g[r][i], c + OFFS_CCI_TBL_S + r * NR_FREQ + i);
	mb();	/* SRAM writing */
}

/* the table and guards must read back exactly (no firmware scribbling) */
static bool csram_intact(struct mcupm_cpufreq *m)
{
	void __iomem *c = m->csram;
	int d, i;

	if (readl(c) != REPO_GUARD0 || readl(c + 4) != REPO_GUARD1 ||
	    readl(c + 8) != REPO_GUARD0 || readl(c + 0xc) != REPO_GUARD1)
		return false;
	for (d = 0; d < NR_DVFS; d++) {
		void __iomem *t = c + OFFS_TBL_S + 4 * TBL_WORDS_PER_DVFS * d;

		for (i = 0; i < NR_FREQ; i++) {
			const u16 *row = *dvfs_row(d, i);

			if (readl(t + 4 * i) != (((row[1] & 0xfff) << 16) | row[0]))
				return false;
		}
	}
	return true;
}

static void mcupm_mark_clusters(struct mcupm_cpufreq *m, u32 mark)
{
	int i;

	for (i = 0; i < NR_CLUSTERS; i++)
		writel(mark, m->csram + OFFS_CLUSTER_ONOFF_S + 4 * i);
}

/*
 * Returns 0 when the firmware runs, -EAGAIN when it refused before
 * IPI_DVFS_INIT (CPUs untouched), another error when it failed after.
 */
static int mcupm_start(struct mcupm_cpufreq *m)
{
	/* vproc/vsram rail per DVFS domain: LL, L, B, CCI */
	static const int rail[NR_DVFS] = { 1, 0, 0, 1 };
	int i, ret;

	if (!rails_sane(m) || !table_sane(m)) {
		dev_err(m->dev, "outside vendor limits, not starting MCUPM DVFS\n");
		return -EAGAIN;
	}

	mbox_log_status(m, "before start");
	if (mode != 2) {
		ret = mcupm_ping(m);
		if (ret) {
			dev_err(m->dev, "MCUPM does not answer the alive query (%d)\n", ret);
			return -EAGAIN;
		}
	}

	mcupm_write_tables(m);
	if (!csram_intact(m)) {
		dev_err(m->dev, "CSRAM does not read back\n");
		return -EAGAIN;
	}

	ret = mcupm_dvfs_ipi(m, IPI_DVFS_INIT_PTBL, 0, 0, 0);
	if (ret)
		return -EAGAIN;

	for (i = 0; i < NR_DVFS; i++) {
		ret = mcupm_dvfs_ipi(m, IPI_INIT_VOLT_SETTING, i,
				     m->vproc[rail[i]], m->vsram[rail[i]]);
		if (ret)
			return -EAGAIN;
	}

	if (!csram_intact(m)) {
		dev_err(m->dev, "CSRAM table changed after INIT_PTBL, not starting\n");
		return -EAGAIN;
	}

	/* point of no return: the firmware takes the PLLs and rails */
	ret = mcupm_dvfs_ipi(m, IPI_DVFS_INIT, 0, 0, 0);
	if (ret) {
		dev_err(m->dev, "IPI_DVFS_INIT unanswered: state of the firmware unknown\n");
		return -EIO;
	}

	/* vendor default: no scheduler-assist DVFS, requests via OFFS_WFI_S */
	writel(1, m->csram + OFFS_SCHED_DIS);

	if (!csram_intact(m)) {
		dev_err(m->dev, "CSRAM table changed after DVFS_INIT\n");
		return -EIO;
	}
	return 0;
}

/*
 * After the on-marks the firmware must act on the slowest-OPP request written
 * by mcupm_write_tables(): each cluster has to report OPP NR_FREQ - 1 as its
 * current one (the cleared data area reads 0 until the firmware writes it).
 */
static int mcupm_check_running(struct mcupm_cpufreq *m)
{
	u32 idx;
	int cl, ret;

	for (cl = 0; cl < NR_CLUSTERS; cl++) {
		ret = readl_poll_timeout(m->csram + OFFS_CUR_FREQ_S + 4 * cl, idx,
					 idx == NR_FREQ - 1, 1000, 500000);
		if (ret) {
			dev_err(m->dev, "cluster %d: current OPP 0x%08x, requested %u\n",
				cl, idx, NR_FREQ - 1);
			return ret;
		}
		dev_info(m->dev, "cluster %d: firmware at OPP %u (%u MHz)\n", cl,
			 idx, (*dvfs_row(cl, idx))[0]);
	}
	return 0;
}

/* ------------------------------------------------------------------ cpufreq */

/* cpuhvfs_set_dvfs(): the whole request is the OPP index in OFFS_WFI_S */
static void mcupm_set_idx(struct cpufreq_policy *policy, unsigned int index,
			  unsigned int asked_khz, bool fast)
{
	int cl = cpu_to_cluster(policy->cpu);
	struct mcupm_cluster_stat *st = &mcf->stat[cl];
	u32 idx = policy->freq_table[index].driver_data;

	writel(idx, mcf->csram + OFFS_WFI_S + 4 * cl);
	st->asked_khz = asked_khz;
	st->wrote_idx = idx;
	if (fast)
		st->nr_fast++;
	else
		st->nr_target++;
}

static int mcupm_target_index(struct cpufreq_policy *policy, unsigned int index)
{
	/*
	 * Process context (userspace/performance governors, schedutil without
	 * fast switching): log before the write, so that the console in pstore
	 * names the request if the system does not survive it.
	 */
	if (trace > 0) {
		trace--;
		dev_info(mcf->dev, "target policy%u: %u -> %u kHz, idx %u\n",
			 policy->cpu, policy->cur,
			 policy->freq_table[index].frequency,
			 policy->freq_table[index].driver_data);
	}
	mcupm_set_idx(policy, index, policy->freq_table[index].frequency, false);
	return 0;
}

static unsigned int mcupm_fast_switch(struct cpufreq_policy *policy,
				      unsigned int target_freq)
{
	/*
	 * The table is in ascending order (mcupm_build_tables()), so the
	 * lookup has to be the one for the order the core recorded.  Up to
	 * image 21 this was cpufreq_table_find_index_dl(), the lookup for
	 * descending tables: on an ascending table it stops at entry 0, so
	 * every schedutil request became the slowest OPP and policy->cur
	 * never moved (run 21t).
	 */
	int index = cpufreq_table_find_index_l(policy, target_freq, false);

	if (index < 0)
		return 0;
	mcupm_set_idx(policy, index, target_freq, true);
	return policy->freq_table[index].frequency;
}

static unsigned int mcupm_get(unsigned int cpu)
{
	int cl = cpu_to_cluster(cpu);
	u32 idx = readl_relaxed(mcf->csram + OFFS_CUR_FREQ_S + 4 * cl) & 0xf;

	return (*dvfs_row(cl, idx))[0] * 1000;
}

static void mcupm_cluster_mark(struct cpufreq_policy *policy, u32 mark)
{
	writel(mark, mcf->csram + OFFS_CLUSTER_ONOFF_S +
	       4 * cpu_to_cluster(policy->cpu));
}

static int mcupm_cpu_init(struct cpufreq_policy *policy)
{
	int cl = cpu_to_cluster(policy->cpu);
	unsigned int cpu;

	for_each_possible_cpu(cpu)
		if (cpu_to_cluster(cpu) == cl)
			cpumask_set_cpu(cpu, policy->cpus);

	policy->freq_table = mcf->table[cl];
	policy->cpuinfo.transition_latency = 1000 * NSEC_PER_USEC;
	policy->fast_switch_possible = true;

	/* cpuhvfs_set_cluster_on_off(cl, 1) */
	mcupm_cluster_mark(policy, CPUDVFS_CLUSTER_ON);
	return 0;
}

/* stock: cluster marked off when its last CPU goes down, on when back */
static int mcupm_cpu_online(struct cpufreq_policy *policy)
{
	mcupm_cluster_mark(policy, CPUDVFS_CLUSTER_ON);
	return 0;
}

static int mcupm_cpu_offline(struct cpufreq_policy *policy)
{
	mcupm_cluster_mark(policy, CPUDVFS_CLUSTER_OFF);
	return 0;
}

static struct cpufreq_driver mcupm_cpufreq_driver = {
	.flags		= CPUFREQ_NEED_INITIAL_FREQ_CHECK |
			  CPUFREQ_HAVE_GOVERNOR_PER_POLICY |
			  CPUFREQ_IS_COOLING_DEV,
	.verify		= cpufreq_generic_frequency_table_verify,
	.target_index	= mcupm_target_index,
	.fast_switch	= mcupm_fast_switch,
	.get		= mcupm_get,
	.init		= mcupm_cpu_init,
	.online		= mcupm_cpu_online,
	.offline	= mcupm_cpu_offline,
	.name		= "mtk-mcupm",
};

static void mcupm_build_tables(struct mcupm_cpufreq *m)
{
	int cl, i;

	for (cl = 0; cl < NR_CLUSTERS; cl++) {
		/* ascending frequency; driver_data = firmware OPP index */
		for (i = 0; i < NR_FREQ; i++) {
			int idx = NR_FREQ - 1 - i;

			m->table[cl][i].frequency = (*dvfs_row(cl, idx))[0] * 1000;
			m->table[cl][i].driver_data = idx;
		}
		m->table[cl][NR_FREQ].frequency = CPUFREQ_TABLE_END;
	}
}

/* -------------------------------------------------------------------- probe */

static void mcupm_log_csram(struct mcupm_cpufreq *m)
{
	void __iomem *c = m->csram;
	int i;

	dev_info(m->dev, "csram guard %08x %08x tbl[0] %08x data %08x sched_dis %u\n",
		 readl(c), readl(c + 4), readl(c + OFFS_TBL_S),
		 readl(c + OFFS_DATA_S), readl(c + OFFS_SCHED_DIS));
	for (i = 0; i < NR_CLUSTERS; i++)
		dev_info(m->dev, "cluster %d: cur idx %u req idx %u ppm %08x onoff %08x\n",
			 i, readl(c + OFFS_CUR_FREQ_S + 4 * i),
			 readl(c + OFFS_WFI_S + 4 * i),
			 readl(c + OFFS_PPM_LIMIT_S + 4 * i),
			 readl(c + OFFS_CLUSTER_ONOFF_S + 4 * i));
}

static int mcupm_notify_show(struct seq_file *s, void *unused)
{
	struct mcupm_cpufreq *m = s->private;

	seq_printf(s, "count %lu last %08x %08x %08x %08x\n", m->notify_cnt,
		   m->notify[0], m->notify[1], m->notify[2], m->notify[3]);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mcupm_notify);

/* --------------------------------------------------------------- diagnostics */

static const char * const dvfs_name[NR_DVFS] = { "LL", "L", "B", "CCI" };
/* OFFS_CUR_VPROC_S slot (vendor enum mt_cpu_dvfs_buck_id) per DVFS domain */
static const u8 vproc_slot[NR_DVFS] = { 0, 1, 1, 0 };
static const u8 vsram_slot[NR_DVFS] = { 2, 3, 3, 2 };

/* one DVFS domain as CSRAM shows it now; voltages in 10 uV */
struct mcupm_view {
	u32 wfi, cur, khz, vproc, vsram;
};

static void mcupm_view(struct mcupm_cpufreq *m, int d, struct mcupm_view *v)
{
	void __iomem *c = m->csram;

	v->wfi = d < NR_CLUSTERS ? readl(c + OFFS_WFI_S + 4 * d) : 0;
	v->cur = readl(c + OFFS_CUR_FREQ_S + 4 * d);
	v->khz = readl(c + OFFS_FW_KHZ_S + 4 * d);
	v->vproc = readl(c + OFFS_CUR_VPROC_S + 4 * vproc_slot[d]);
	v->vsram = readl(c + OFFS_CUR_VPROC_S + 4 * vsram_slot[d]);
}

static unsigned int idx_mhz(int d, u32 idx)
{
	return idx < NR_FREQ ? (*dvfs_row(d, idx))[0] : 0;
}

static void mcupm_trace_line(struct mcupm_cpufreq *m, int cl, const char *what)
{
	struct mcupm_cluster_stat *st = &m->stat[cl];
	struct mcupm_view v;

	mcupm_view(m, cl, &v);
	dev_info(m->dev, "%s %s: asked %u kHz idx %u; csram req %u cur %u (%u MHz, fw %u kHz) vproc %u vsram %u uV; calls fast %lu target %lu\n",
		 what, dvfs_name[cl], st->asked_khz, st->wrote_idx, v.wfi,
		 v.cur, idx_mhz(cl, v.cur), v.khz, v.vproc * 10, v.vsram * 10,
		 st->nr_fast, st->nr_target);
}

/*
 * Every MON_PERIOD_MS while the trace budget lasts: one line per cluster
 * whose requested or current OPP index changed since its last line (and for
 * its first request), and one warning when the firmware has not reached the
 * requested index for MON_LAG_MS.  The request path itself (scheduler
 * context under schedutil) only counts.
 */
static void mcupm_monitor(struct work_struct *work)
{
	struct mcupm_cpufreq *m = container_of(to_delayed_work(work),
					       struct mcupm_cpufreq, mon);
	int cl;

	for (cl = 0; cl < NR_CLUSTERS && trace > 0; cl++) {
		struct mcupm_cluster_stat *st = &m->stat[cl];
		u32 wfi = readl(m->csram + OFFS_WFI_S + 4 * cl);
		u32 cur = readl(m->csram + OFFS_CUR_FREQ_S + 4 * cl);
		bool called;

		if (wfi == cur) {
			st->lag_since = 0;
			st->lag_warned = false;
		} else if (!st->lag_since) {
			st->lag_since = jiffies | 1;
		} else if (!st->lag_warned &&
			   time_after(jiffies, st->lag_since +
				      msecs_to_jiffies(MON_LAG_MS))) {
			st->lag_warned = true;
			st->mon_wfi = wfi;
			st->mon_cur = cur;
			mcupm_trace_line(m, cl, "NOT FOLLOWED");
			trace--;
			continue;
		}
		called = st->nr_fast || st->nr_target;
		if (wfi == st->mon_wfi && cur == st->mon_cur &&
		    called == st->mon_called)
			continue;
		st->mon_wfi = wfi;
		st->mon_cur = cur;
		st->mon_called = called;
		mcupm_trace_line(m, cl, "trace");
		trace--;
	}

	if (trace > 0)
		schedule_delayed_work(&m->mon, msecs_to_jiffies(MON_PERIOD_MS));
	else
		dev_info(m->dev, "trace budget used up; echo N > /sys/module/mediatek_cpufreq_mcupm/parameters/trace for N more lines\n");
}

static int mcupm_trace_set(const char *val, const struct kernel_param *kp)
{
	int ret = param_set_int(val, kp);

	/* mcf is set once the cpufreq driver runs; the cmdline value is picked up there */
	if (!ret && trace > 0 && mcf)
		mod_delayed_work(system_wq, &mcf->mon, 0);
	return ret;
}

/* the rails as the PMICs report them now (read-only, as mcupm_read_rails()) */
static int mcupm_sample_rails(struct mcupm_cpufreq *m, u32 vproc[2], u32 vsram[2])
{
	static const u16 da_p[2] = { MT6359P_VSRAM_PROC1_DA, MT6359P_VSRAM_PROC2_DA };
	static const u16 da[2] = { MT6359_VSRAM_PROC1_DA, MT6359_VSRAM_PROC2_DA };
	unsigned int d;
	u8 sel;
	int ret, i;

	ret = spmi_read_u8(m->spmi, 6, MT6315_BUCK_TOP_ELR0, &sel);
	if (ret)
		return ret;
	vproc[0] = sel * 625;
	ret = spmi_read_u8(m->spmi, 7, MT6315_BUCK_TOP_ELR4, &sel);
	if (ret)
		return ret;
	vproc[1] = sel * 625;
	for (i = 0; i < 2; i++) {
		ret = regmap_read(m->pwrap, m->mt6359p ? da_p[i] : da[i], &d);
		if (ret)
			return ret;
		vsram[i] = 50000 + ((d >> VSRAM_DA_SHIFT) & VSRAM_VOSEL_MASK) * 625;
	}
	return 0;
}

static void mcupm_state_policy(struct seq_file *s, int cl)
{
	struct cpufreq_policy *policy = NULL;
	unsigned int cpu;

	for_each_online_cpu(cpu) {
		if (cpu_to_cluster(cpu) != cl)
			continue;
		policy = cpufreq_cpu_get(cpu);
		break;
	}
	if (!policy) {
		seq_puts(s, "    no cpufreq policy (cluster offline or driver not registered)\n");
		return;
	}
	seq_printf(s, "    policy%u: governor %s fast_switch %d cur %u min %u max %u kHz\n",
		   policy->cpu, policy->governor ? policy->governor->name : "-",
		   policy->fast_switch_enabled, policy->cur, policy->min,
		   policy->max);
	cpufreq_cpu_put(policy);
}

static int mcupm_state_show(struct seq_file *s, void *unused)
{
	struct mcupm_cpufreq *m = s->private;
	void __iomem *c = m->csram;
	u32 vproc[2], vsram[2];
	int d, i, ret;

	seq_printf(s, "mode %d cpufreq %s trace %d sched_dis %u turbo_dis %u stress %u\n",
		   mode, mcf == m ? "registered" : "not registered", trace,
		   readl(c + OFFS_SCHED_DIS), readl(c + OFFS_TURBO_DIS),
		   readl(c + OFFS_STRESS_EN));
	seq_printf(s, "notify count %lu last %08x %08x %08x %08x; mbox send sta 0x%08x recv sta 0x%08x\n",
		   m->notify_cnt, m->notify[0], m->notify[1], m->notify[2],
		   m->notify[3], readl(m->mbox_regs + MBOX_REG_SEND_STA),
		   readl(m->mbox_regs + MBOX_REG_RECV_STA));

	for (d = 0; d < NR_DVFS; d++) {
		struct mcupm_view v;

		mcupm_view(m, d, &v);
		if (d < NR_CLUSTERS) {
			struct mcupm_cluster_stat *st = &m->stat[d];
			u32 ppm = readl(c + OFFS_PPM_LIMIT_S + 4 * d);

			seq_printf(s, "%s: asked %u kHz idx %u; csram req %u cur %u (%u MHz, fw %u kHz) vproc %u vsram %u uV; ppm limit %u base %u onoff %08x; calls fast %lu target %lu\n",
				   dvfs_name[d], st->asked_khz, st->wrote_idx,
				   v.wfi, v.cur, idx_mhz(d, v.cur), v.khz,
				   v.vproc * 10, v.vsram * 10, ppm >> 16,
				   ppm & 0xffff,
				   readl(c + OFFS_CLUSTER_ONOFF_S + 4 * d),
				   st->nr_fast, st->nr_target);
			if (mcf == m)
				mcupm_state_policy(s, d);
		} else {
			seq_printf(s, "%s: csram cur %u (%u MHz, fw %u kHz) vproc %u vsram %u uV\n",
				   dvfs_name[d], v.cur, idx_mhz(d, v.cur), v.khz,
				   v.vproc * 10, v.vsram * 10);
		}
	}

	ret = mcupm_sample_rails(m, vproc, vsram);
	if (ret) {
		seq_printf(s, "pmic read failed: %d\n", ret);
		return 0;
	}
	seq_printf(s, "pmic (read-only): vproc1 %u uV vsram1 %u uV, vproc2 %u uV vsram2 %u uV\n",
		   vproc[0] * 10, vsram[0] * 10, vproc[1] * 10, vsram[1] * 10);
	for (i = 0; i < 2; i++)
		if (vproc[i] > MAX_VPROC_VOLT || vsram[i] > MAX_VSRAM_VOLT)
			seq_printf(s, "RAIL %d ABOVE THE VENDOR MAXIMUM (%u uV)\n",
				   i + 1, MAX_VPROC_VOLT * 10);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mcupm_state);

/* vendor struct cpu_dvfs_log: one word per DVFS domain after the time stamp */
static int mcupm_fwlog_show(struct seq_file *s, void *unused)
{
	struct mcupm_cpufreq *m = s->private;
	int e, d;

	seq_printf(s, "last notify: entries %04x..%04x (ring %04x..%04x, time in ns)\n",
		   m->notify[0], m->notify[1], OFFS_LOG_S,
		   OFFS_LOG_S + 4 * ENTRY_EACH_LOG * DVFS_LOG_NUM);
	for (e = 0; e < DVFS_LOG_NUM; e++) {
		unsigned int offs = OFFS_LOG_S + 4 * ENTRY_EACH_LOG * e;
		void __iomem *p = m->csram + offs;
		u64 ts = ((u64)readl(p + 4) << 32) | readl(p);
		u32 w[NR_DVFS];
		bool any = ts;

		for (d = 0; d < NR_DVFS; d++) {
			w[d] = readl(p + 8 + 4 * d);
			any |= w[d];
		}
		if (!any)
			continue;
		seq_printf(s, "%04x %llu", offs, ts);
		for (d = 0; d < NR_DVFS; d++)
			seq_printf(s, " | %s en %u lim %u base %u opp %u sch %u wfi %u",
				   dvfs_name[d], (w[d] >> 2) & 3,
				   (w[d] >> 4) & 15, (w[d] >> 8) & 15,
				   (w[d] >> 12) & 15, (w[d] >> 16) & 31,
				   (w[d] >> 21) & 15);
		seq_putc(s, '\n');
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mcupm_fwlog);

/* the EEM report, then which table the firmware got and whether CSRAM holds it */
static int mcupm_eem_dbg_show(struct seq_file *s, void *unused)
{
	struct mcupm_cpufreq *m = s->private;

	mcupm_eem_show(s);
	seq_printf(s, "apply: %s\n", eem_apply_state);
	seq_printf(s, "csram guards + OPP table == active table (%s): %s (mode %d, cpufreq %s)\n",
		   opp_tbl == fy_26g26g ? "nominal FY_26G26G" : "CALIBRATED",
		   csram_intact(m) ? "yes" : "NO", mode,
		   mcf == m ? "registered" : "not registered");
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mcupm_eem_dbg);

/*
 * 28a: per OPP the nominal voltage, the active one (what this driver handed
 * the firmware) and the voltage field of the CSRAM table word read now; the
 * EEM update flags are shown, never written.
 */
static int mcupm_eem_table_show(struct seq_file *s, void *unused)
{
	struct mcupm_cpufreq *m = s->private;
	void __iomem *c = m->csram;
	int d, i, lower = 0, bad = 0;

	seq_printf(s, "eem=%d mode=%d apply: %s\n", eem, mode, eem_apply_state);
	seq_printf(s, "active table %s; csram guards + OPP table == active table: %s (cpufreq %s)\n",
		   opp_tbl == fy_26g26g ? "nominal FY_26G26G" : "CALIBRATED",
		   csram_intact(m) ? "yes" : "NO",
		   mcf == m ? "registered" : "not registered");
	seq_printf(s, "eem update flags +0x300 (never written by this driver): %u %u %u %u\n",
		   readl(c + OFFS_EEM_S), readl(c + OFFS_EEM_S + 4),
		   readl(c + OFFS_EEM_S + 8), readl(c + OFFS_EEM_S + 12));
	for (d = 0; d < NR_DVFS; d++) {
		void __iomem *t = c + OFFS_TBL_S + 4 * TBL_WORDS_PER_DVFS * d;

		for (i = 0; i < NR_FREQ; i++) {
			const u16 *row = *dvfs_row(d, i);
			u32 nom = fy_26g26g[d * NR_FREQ + i][1];
			u32 w = readl(t + 4 * i), cv = (w >> 16) & 0xfff;
			bool mis = cv != row[1] || (w & 0xffff) != row[0];

			seq_printf(s, "%-3s OPP%02d %4u MHz: nominal %7u uV active %7u uV (%+d uV) csram %7u uV%s\n",
				   dvfs_name[d], i, row[0], nom * 6250,
				   row[1] * 6250, ((int)row[1] - (int)nom) * 6250,
				   cv * 6250, mis ? " MISMATCH" : "");
			lower += row[1] != nom;
			bad += mis;
		}
	}
	seq_printf(s, "%d of %d OPPs differ from nominal; %d csram words differ from the active table\n",
		   lower, NR_DVFS * NR_FREQ, bad);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mcupm_eem_table);

static void mcupm_debugfs(struct mcupm_cpufreq *m)
{
	int i, n = CSRAM_SIZE / 4;

	m->regs = devm_kcalloc(m->dev, n, sizeof(*m->regs), GFP_KERNEL);
	if (!m->regs)
		return;
	for (i = 0; i < n; i++) {
		m->regs[i].name = devm_kasprintf(m->dev, GFP_KERNEL, "%04x", i * 4);
		m->regs[i].offset = i * 4;
	}
	m->regset.regs = m->regs;
	m->regset.nregs = n;
	m->regset.base = m->csram;
	m->dbg = debugfs_create_dir("mtk-mcupm-cpufreq", NULL);
	debugfs_create_regset32("csram", 0400, m->dbg, &m->regset);
	debugfs_create_file("notify", 0400, m->dbg, m, &mcupm_notify_fops);
	debugfs_create_file("state", 0400, m->dbg, m, &mcupm_state_fops);
	debugfs_create_file("fwlog", 0400, m->dbg, m, &mcupm_fwlog_fops);
	debugfs_create_file("eem", 0400, m->dbg, m, &mcupm_eem_dbg_fops);
	debugfs_create_file("eem_table", 0400, m->dbg, m, &mcupm_eem_table_fops);
}

/* ------------------------------------------------------------ EEM apply (28a) */

/*
 * 28a: index (dvfs * NR_FREQ + opp) of the first calibrated vproc that breaks
 * a rule against fy_26g26g, -1 when all 64 pass: <= nominal, at most
 * EEM_MAX_DROP_STEPS (200 mV) under it, >= 600 mV, inside the vendor vproc range,
 * non-rising toward the faster OPPs within the domain.
 */
static int eem_tbl_check(const u16 *v)
{
	int d, i;

	for (d = 0; d < NR_DVFS; d++) {
		for (i = 0; i < NR_FREQ; i++) {
			int k = d * NR_FREQ + i;
			u32 nom = fy_26g26g[k][1], uv = v[k] * 625;

			if (v[k] > nom || v[k] + EEM_MAX_DROP_STEPS < nom ||
			    uv < EEM_FLOOR_VOLT || uv < MIN_VPROC_VOLT ||
			    uv > MAX_VPROC_VOLT || (i && v[k] > v[k - 1]))
				return k;
		}
	}
	return -1;
}

/*
 * eem=2: hand the firmware the calibrated table instead of fy_26g26g.  Called
 * once in probe, after mcupm_eem_run() and before mcupm_start(), so the
 * firmware never runs the nominal table first: it takes this table at
 * IPI_DVFS_INIT_PTBL like the nominal one (the start path proven on
 * hardware).  The vendor's run-time path (table words, then 1 to OFFS_EEM_S)
 * is not used: its firmware semantics are untested (svs-eem.md s2, s5 #1).
 * Any failed check leaves opp_tbl = fy_26g26g, i.e. image 28e's behaviour.
 */
static void mcupm_eem_apply(struct mcupm_cpufreq *m)
{
	u16 v[NR_DVFS * NR_FREQ];
	const char *why;
	int k, drop = 0;

	opp_tbl = fy_26g26g;
	if (eem != 2)
		return;
	if (mode != 1 && mode != 2) {
		why = "cpufreq mode is read-only: no table goes to the firmware";
		goto refuse;
	}
	why = mcupm_eem_effective(v);
	if (why)
		goto refuse;
	k = eem_tbl_check(v);
	if (k >= 0) {
		dev_err(m->dev, "eem: %s OPP%d calibrated %u uV vs nominal %u uV breaks the driver's rules\n",
			dvfs_name[k / NR_FREQ], k % NR_FREQ, v[k] * 6250,
			fy_26g26g[k][1] * 6250);
		why = "the driver's check of the calibrated table failed";
		goto refuse;
	}
	memcpy(eem_tbl, fy_26g26g, sizeof(eem_tbl));
	for (k = 0; k < NR_DVFS * NR_FREQ; k++) {
		eem_tbl[k][1] = v[k];
		drop = max_t(int, drop, fy_26g26g[k][1] - v[k]);
	}
	opp_tbl = eem_tbl;
	if (!table_sane(m)) {
		opp_tbl = fy_26g26g;
		why = "table_sane() refused the calibrated table";
		goto refuse;
	}
	snprintf(eem_apply_state, sizeof(eem_apply_state),
		 "APPLIED: calibrated table (4 domains, largest drop %d uV) handed to MCUPM at INIT_PTBL",
		 drop * 6250);
	dev_warn(m->dev, "eem: %s\n", eem_apply_state);
	return;
refuse:
	snprintf(eem_apply_state, sizeof(eem_apply_state),
		 "REFUSED (%s): nominal FY_26G26G table", why);
	dev_warn(m->dev, "eem: APPLY %s\n", eem_apply_state);
}

static int mcupm_get_pmics(struct mcupm_cpufreq *m)
{
	struct device_node *np;
	struct platform_device *pdev;
	struct spmi_device *sdev;

	np = of_parse_phandle(m->dev->of_node, "mediatek,spmi-pmic", 0);
	if (!np)
		return -ENODEV;
	sdev = spmi_find_device_by_of_node(np);
	of_node_put(np);
	if (!sdev)
		return -EPROBE_DEFER;
	m->spmi = sdev->ctrl;
	put_device(&sdev->dev);

	np = of_parse_phandle(m->dev->of_node, "mediatek,pwrap-pmic", 0);
	if (!np)
		return -ENODEV;
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return -EPROBE_DEFER;
	m->pwrap = pdev->dev.parent ? dev_get_regmap(pdev->dev.parent, NULL) : NULL;
	put_device(&pdev->dev);
	if (!m->pwrap)
		return -EPROBE_DEFER;
	return 0;
}

static void __iomem *map_named(struct platform_device *pdev, const char *name)
{
	struct resource *res;

	/* shared with nodes nothing binds (mcupm@10300000): no request_region */
	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, name);
	if (!res)
		return IOMEM_ERR_PTR(-ENODEV);
	return devm_ioremap(&pdev->dev, res->start, resource_size(res)) ?:
	       IOMEM_ERR_PTR(-ENOMEM);
}

static int mcupm_cpufreq_probe(struct platform_device *pdev)
{
	struct mcupm_cpufreq *m;
	u32 level = 0;
	int ret, irq, i;

	m = devm_kzalloc(&pdev->dev, sizeof(*m), GFP_KERNEL);
	if (!m)
		return -ENOMEM;
	m->dev = &pdev->dev;
	INIT_DELAYED_WORK(&m->mon, mcupm_monitor);

	of_property_read_u32(pdev->dev.of_node, "mediatek,cpu-level", &level);
	if (level != 0)
		return dev_err_probe(m->dev, -EINVAL, "only cpu level 0 (FY_26G26G) is known\n");

	m->csram = map_named(pdev, "csram");
	m->mbox0 = map_named(pdev, "mbox0");
	m->mbox = map_named(pdev, "mbox");
	m->mbox_regs = map_named(pdev, "mbox-regs");
	if (IS_ERR(m->csram) || IS_ERR(m->mbox0) || IS_ERR(m->mbox) ||
	    IS_ERR(m->mbox_regs))
		return -ENOMEM;

	ret = mcupm_get_pmics(m);
	if (ret)
		return dev_err_probe(m->dev, ret, "PMIC lookup\n");

	mcupm_log_csram(m);
	mbox_log_status(m, "at probe");
	mcupm_debugfs(m);
	ret = mcupm_read_rails(m);
	if (ret)
		return dev_err_probe(m->dev, ret, "reading rail voltages\n");

	/* reads fy_26g26g, writes neither it nor the CSRAM */
	mcupm_eem_run(m->dev, eem, mode, fy_26g26g);
	/* eem=2: the table mcupm_start() hands over (else fy_26g26g, as 28e) */
	mcupm_eem_apply(m);

	if (mode != 1 && mode != 2) {
		dev_info(m->dev, "read-only mode; mediatek_cpufreq_mcupm.mode=1 to start DVFS\n");
		return 0;
	}

	ret = mcupm_start(m);
	if (ret == -EAGAIN) {
		dev_err(m->dev, "MCUPM DVFS not started; CPUs stay at the boot loader's clocks\n");
		return 0;	/* keep debugfs */
	}
	if (ret) {
		mcupm_mark_clusters(m, CPUDVFS_CLUSTER_OFF);
		dev_err(m->dev, "MCUPM DVFS start failed after DVFS_INIT; clusters marked off\n");
		return 0;
	}

	irq = platform_get_irq_byname_optional(pdev, "mbox1");
	if (irq > 0) {
		ret = devm_request_irq(m->dev, irq, mcupm_notify_irq, 0,
				       "mcupm-cpu-dvfs", m);
		if (ret)
			dev_warn(m->dev, "mbox1 irq %d: %d\n", irq, ret);
	} else {
		dev_warn(m->dev, "no mbox1 irq: MCUPM notifications not consumed\n");
	}

	mcupm_mark_clusters(m, CPUDVFS_CLUSTER_ON);
	ret = mcupm_check_running(m);
	if (ret) {
		mcupm_mark_clusters(m, CPUDVFS_CLUSTER_OFF);
		mcupm_log_csram(m);
		dev_err(m->dev, "MCUPM DVFS not running; clusters marked off, no cpufreq\n");
		return 0;
	}
	mcupm_log_csram(m);
	mbox_log_status(m, "after start");

	mcupm_build_tables(m);
	for (i = 0; i < NR_CLUSTERS; i++) {
		/* never a valid index: the monitor logs a first line per cluster */
		m->stat[i].mon_wfi = ~0;
		m->stat[i].mon_cur = ~0;
	}
	mcf = m;
	ret = cpufreq_register_driver(&mcupm_cpufreq_driver);
	if (ret) {
		mcf = NULL;
		mcupm_mark_clusters(m, CPUDVFS_CLUSTER_OFF);
		dev_err(m->dev, "cpufreq_register_driver: %d\n", ret);
		return 0;
	}
	dev_info(m->dev, "MCUPM CPU DVFS running\n");
	if (opp_tbl != fy_26g26g)
		dev_warn(m->dev, "eem: firmware runs the CALIBRATED table (CSRAM equal to it after write, INIT_PTBL and DVFS_INIT); debugfs mtk-mcupm-cpufreq/eem_table\n");
	if (trace > 0)
		schedule_delayed_work(&m->mon, msecs_to_jiffies(MON_PERIOD_MS));
	return 0;
}

static const struct of_device_id mcupm_cpufreq_of_match[] = {
	{ .compatible = "mediatek,mt6893-cpufreq-mcupm" },
	{ }
};
MODULE_DEVICE_TABLE(of, mcupm_cpufreq_of_match);

static struct platform_driver mcupm_cpufreq_platdrv = {
	.probe = mcupm_cpufreq_probe,
	.driver = {
		.name = "mtk-mcupm-cpufreq",
		.of_match_table = mcupm_cpufreq_of_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(mcupm_cpufreq_platdrv);

MODULE_DESCRIPTION("MediaTek MT6893 CPU DVFS through MCUPM firmware");
MODULE_LICENSE("GPL");
