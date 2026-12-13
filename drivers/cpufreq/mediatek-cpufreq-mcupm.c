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
 * Image 35: with eem=2 the calibrated table follows the temperature at run
 * time (image 35s, stock-exact: +0 over the raw INIT02 code, +8 cold, +3 hot), written the
 * vendor way (table words, then the domain's EEM update flag); debugfs
 * eem_band shows the bands and tables, eem_band_force is a TEST AID.
 * research/svs-eem.md "Image 35".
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
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spmi.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>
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

/*
 * Image 35: run-time temperature bands on top of eem=2 (stock's EEM changes
 * the applied table with the temperature: +8 steps at <= 18 C, +3 at >= 85 C;
 * image 35s does the same, hot from 82 C).
 * 1 (default): after the DVFS start a 1 s poll of the domains' thermal zones
 * moves each domain between the cold (+8) and warm (+3) tables through the
 * vendor's update path (table words, then 1 to the domain's EEM update flag).
 * 0: the boot table stays for the whole boot (image 31/33 behaviour).
 */
static int eem_bands = 1;
module_param(eem_bands, int, 0444);
MODULE_PARM_DESC(eem_bands, "with eem=2: 1 run-time temperature bands (default), 0 keep the boot table");

/* ------------------------------------------------------------ CSRAM layout */
#define CSRAM_SIZE		0x1400
#define OFFS_TBL_S		0x0010	/* OPP table, 36 words per cluster */
#define OFFS_TBL_E		0x0250
#define OFFS_DATA_S		0x02a0
#define OFFS_TURBO_DIS		0x02b8
#define OFFS_SCHED_DIS		0x02bc
#define OFFS_STRESS_EN		0x02c0
/*
 * vendor "EEM Update Flag" per DVFS domain (cpuhvfs_update_volt()): written
 * only by the image-35 band switch, after the domain's new table words
 */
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
 * dividers unchanged), set in probe before mcupm_start() (mcupm_eem_apply()).
 * Image 35: afterwards only the band switch changes eem_tbl's vproc column,
 * one domain at a time, under eem_band_lock, together with the CSRAM words;
 * the MHz column never changes (mcupm_get() reads it without the lock).
 */
static u16 eem_tbl[NR_DVFS * NR_FREQ][4];
static const u16 (*opp_tbl)[4] = fy_26g26g;
static char eem_apply_state[128] = "not requested (eem != 2)";
static DEFINE_MUTEX(eem_band_lock);

/*
 * the driver's own limits for a calibrated table (svs-eem.md s3.1.2); image
 * 31: 200 mV under nominal, a sanity bound against nonsense only (stock has
 * no such rule and runs this unit 106-181 mV under nominal, FINDINGS P46)
 */
#define EEM_MAX_DROP_STEPS	32	/* 200 mV under nominal */
#define EEM_FLOOR_VOLT		55000	/* 35s: 550 mV = stock VMIN_VAL 0x18 (31-35: 600 mV), 10 uV */
/*
 * 35s: the lowest table voltage table_sane() accepts = the EEM floor.  The
 * vendor cpufreq MIN_VPROC_VOLT (600 mV) is not used by the stock hybrid
 * path, whose CSRAM held 550 mV at LL OPP14-15 (stock-eem/01-eemcap.txt);
 * MIN_VPROC_VOLT stays the boot-rail check.
 */
#define MIN_TABLE_VOLT		EEM_FLOOR_VOLT
#define EEM_VMAX_CLAMP		MCUPM_EEM_VMAX_CLAMP	/* stock CPU_PMIC_VMAX_CLAMP, steps */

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

	/*
	 * Name each PMIC access before it is made: both buses time out and
	 * return an error, so a failure prints which read it was; if the
	 * console stops after one of these lines, that access never returned.
	 */
	dev_info(m->dev, "pmic: reading vproc1 (spmi usid 6)\n");
	/* vproc1 = MT6315 usid 6 vbuck1 (L+B), vproc2 = usid 7 vbuck3 (LL+CCI) */
	ret = spmi_read_u8(m->spmi, 6, MT6315_BUCK_TOP_ELR0, &sel);
	if (ret) {
		dev_err(m->dev, "pmic: vproc1 read (spmi usid 6 reg 0x%x): %d\n",
			MT6315_BUCK_TOP_ELR0, ret);
		return ret;
	}
	m->vproc[0] = sel * 625;
	ret = spmi_read_u8(m->spmi, 7, MT6315_BUCK_TOP_ELR4, &sel);
	if (ret) {
		dev_err(m->dev, "pmic: vproc2 read (spmi usid 7 reg 0x%x): %d\n",
			MT6315_BUCK_TOP_ELR4, ret);
		return ret;
	}
	m->vproc[1] = sel * 625;

	dev_info(m->dev, "pmic: spmi ok, reading MT6359 (pwrap)\n");
	/* MT6359P moved the VSRAM_PROC registers (mt6359-regulator.c) */
	ret = regmap_read(m->pwrap, MT6359P_HWCID, &hwcid);
	if (ret) {
		dev_err(m->dev, "pmic: hwcid read (pwrap): %d\n", ret);
		return ret;
	}
	m->mt6359p = hwcid >= MT6359P_CHIP_VER;
	for (i = 0; i < 2; i++) {
		ret = mcupm_read_vsram(m, i);
		if (ret) {
			dev_err(m->dev, "pmic: vsram%d read (pwrap): %d\n", i + 1, ret);
			return ret;
		}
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

			if (v < MIN_TABLE_VOLT || v > MAX_VPROC_VOLT || !row[0] ||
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
	mutex_lock(&eem_band_lock);
	seq_printf(s, "apply: %s\n", eem_apply_state);
	seq_printf(s, "csram guards + OPP table == active table (%s): %s (mode %d, cpufreq %s)\n",
		   opp_tbl == fy_26g26g ? "nominal FY_26G26G" : "CALIBRATED",
		   csram_intact(m) ? "yes" : "NO", mode,
		   mcf == m ? "registered" : "not registered");
	mutex_unlock(&eem_band_lock);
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

	mutex_lock(&eem_band_lock);
	seq_printf(s, "eem=%d mode=%d apply: %s\n", eem, mode, eem_apply_state);
	seq_printf(s, "active table %s; csram guards + OPP table == active table: %s (cpufreq %s)\n",
		   opp_tbl == fy_26g26g ? "nominal FY_26G26G" : "CALIBRATED",
		   csram_intact(m) ? "yes" : "NO",
		   mcf == m ? "registered" : "not registered");
	seq_printf(s, "eem update flags +0x300 (written only by the image-35 band switch): %u %u %u %u\n",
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
	mutex_unlock(&eem_band_lock);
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

/* -------------------------------------------- run-time temperature bands (35) */

/*
 * Stock (vendor eem_v2/mt6893 get_volt_table_in_thread(), segment 0x10): per
 * detector the table handed to MCUPM is raw INIT02 + 8 steps at <= 18 C, + 0
 * between, + 3 at >= 85 C, re-evaluated at every EEM monitor interrupt and
 * written with cpuhvfs_update_volt() (16 table words, then 1 to the domain's
 * EEM update flag).  Image 35 keeps image 31's +3 above the cold band (never
 * less than the boot rules; so crossing 85 C needs no rewrite and cannot lag)
 * and polls the thermal zones instead of the monitor interrupt.  Hysteresis
 * 3 C on both edges (stock has none: it re-evaluates per interrupt).
 */
enum { EEM_BAND_COLD, EEM_BAND_MID, EEM_BAND_HOT, EEM_NR_BANDS };
static const char * const band_name[EEM_NR_BANDS] = { "cold", "mid", "hot" };
static const u8 band_guard[EEM_NR_BANDS] = {
	MCUPM_EEM_GUARD_COLD, MCUPM_EEM_GUARD_MID, MCUPM_EEM_GUARD_HOT,
};
#define BAND_COLD_ENTER_MC	MCUPM_EEM_COLD_MC	/* 18 C, coldest zone <= : cold (stock LOW_TEMP_VAL) */
#define BAND_COLD_LEAVE_MC	21000	/* coldest zone >= : leaves cold */
/*
 * 35s: hot from 82 C, not stock's 85 C: the hot edge now writes a table and
 * our trigger is a poll; 82 C is also the first passive trip of the big
 * zones (throttling starts there).  Entering early only adds voltage.
 */
#define BAND_HOT_ENTER_MC	MCUPM_EEM_HOT_MC	/* 82 C, hottest zone >= : hot */
#define BAND_HOT_LEAVE_MC	79000	/* hottest zone <= : leaves hot */
#define BAND_POLL_MS		1000
/*
 * 35s: 100 ms polls while any domain's hottest zone is >= 65 C (a load step
 * heats the die by ~25 C within a few seconds, run31/03-fansoak.txt 47 -> 71 C
 * in <= 5 s), so the hot table follows the 82 C edge within ~0.1 s.
 */
#define BAND_POLL_FAST_MS	100
#define BAND_FAST_MC		65000
#define BAND_FLAG_POLL_US	20000	/* how long a write waits to see the flag cleared */
/*
 * Switch logging: a domain's first switch at info, every later one at debug
 * (dynamic debug), plus at most one info summary per domain per
 * BAND_LOG_MS.  At the 82 C trip the big cluster flaps hot <-> mid every
 * 0.4-2 s; one info line per switch flooded the log (RP4-31).
 */
#define BAND_LOG_MS		600000

/* one band table per band, 64 vproc steps each, domain-major (set at probe) */
static u16 band_tbl[EEM_NR_BANDS][NR_DVFS * NR_FREQ];

struct eem_band_dom {
	int autob;		/* band from the temperatures (with hysteresis) */
	int band;		/* band whose table CSRAM and eem_tbl hold */
	int tmin, tmax, tret;	/* last zone read (mC) and its result */
	bool zone_warned;
	unsigned long switches;	/* table rewrites + same-table band changes */
	unsigned long writes;	/* rewrites with the flag */
	s64 last_ms;
	int last_from, last_to, last_dir;
	int flag_us;		/* after the last write: -1 still set after BAND_FLAG_POLL_US */
	unsigned long log_switches, log_writes;	/* at the last info line */
	s64 log_ms;		/* time of the last info line */
};

static struct {
	struct mcupm_cpufreq *m;
	struct delayed_work work;
	bool ready;		/* band tables accepted at probe (all-or-nothing) */
	bool running;
	char stopped[128];	/* "" or why the bands stopped */
	int force;		/* TEST AID: -1 auto, else EEM_BAND_* */
	unsigned long polls;
	struct eem_band_dom d[NR_DVFS];
} eb = { .force = -1 };

/*
 * Next auto band of a domain: an unreadable zone = cold (as the boot rule);
 * coldest <= 18 C = cold, kept until it is >= 21 C; else hottest >= 82 C =
 * hot (35s; stock 85 C), kept until it is <= 79 C; else mid.  Cold first: it
 * has the larger guard.
 */
static int eem_band_next(int cur, bool ok, int tmin, int tmax)
{
	if (!ok || tmin <= BAND_COLD_ENTER_MC)
		return EEM_BAND_COLD;
	if (cur == EEM_BAND_COLD && tmin < BAND_COLD_LEAVE_MC)
		return EEM_BAND_COLD;
	if (tmax >= BAND_HOT_ENTER_MC)
		return EEM_BAND_HOT;
	if (cur == EEM_BAND_HOT && tmax > BAND_HOT_LEAVE_MC)
		return EEM_BAND_HOT;
	return EEM_BAND_MID;
}

/* TEST AID force: taken only when its guard is >= the auto band's (it can never lower a table) */
static int eem_band_pick(int autob, int force)
{
	if (force < 0 || force >= EEM_NR_BANDS)
		return autob;
	return band_guard[force] >= band_guard[autob] ? force : autob;
}

/* +1 every OPP of @n >= @o (some >), -1 every OPP <= (some <), 0 equal, -2 mixed */
static int eem_band_dir(const u16 *o, const u16 *n)
{
	bool up = false, down = false;
	int i;

	for (i = 0; i < NR_FREQ; i++) {
		up |= n[i] > o[i];
		down |= n[i] < o[i];
	}
	if (up && down)
		return -2;
	return up ? 1 : down ? -1 : 0;
}

#define EEM_WORD(v, mhz)	((((u32)(v) & 0xfff) << 16) | ((mhz) & 0xffff))

/*
 * Move domain @d's 16 CSRAM table words from @o to @n (vproc steps; MHz from
 * fy_26g26g) the vendor way (cpuhvfs_update_volt(): the voltage fields, then 1
 * to the domain's EEM update flag), with these additions:
 *  - every word must hold @o and our MHz before anything is written, else
 *    -ESTALE and nothing written;
 *  - @n entirely >= @o (raise: the fastest OPP first) or entirely <= @o
 *    (lower: the slowest OPP first), else -EINVAL and nothing written; so
 *    every table the firmware can see meanwhile is non-rising and each OPP
 *    sits between its old and its new voltage;
 *  - the words are read back before the flag is set: a mismatch = -EIO, flag
 *    not set (the caller then writes the safe table, max(nominal, cold)).
 * Returns the direction (+1 / -1), 0 when @n == @o (nothing written).
 */
static int eem_band_write(void __iomem *c, int d, const u16 *o, const u16 *n)
{
	void __iomem *t = c + OFFS_TBL_S + 4 * TBL_WORDS_PER_DVFS * d;
	int dir = eem_band_dir(o, n), i, k;

	if (dir == -2)
		return -EINVAL;
	if (!dir)
		return 0;
	for (i = 0; i < NR_FREQ; i++)
		if (readl(t + 4 * i) != EEM_WORD(o[i], fy_26g26g[d * NR_FREQ + i][0]))
			return -ESTALE;
	for (k = 0; k < NR_FREQ; k++) {
		i = dir > 0 ? k : NR_FREQ - 1 - k;
		writel(EEM_WORD(n[i], fy_26g26g[d * NR_FREQ + i][0]), t + 4 * i);
	}
	mb();	/* table words visible before the read-back and the flag */
	for (i = 0; i < NR_FREQ; i++)
		if (readl(t + 4 * i) != EEM_WORD(n[i], fy_26g26g[d * NR_FREQ + i][0]))
			return -EIO;
	writel(1, c + OFFS_EEM_S + 4 * d);
	mb();
	return dir;
}

/*
 * After a failed read-back: domain @d to the safe table, per OPP
 * max(nominal FY_26G26G, cold band) (35s: the cold cap may be nominal + 8;
 * >= every band table's, so this only raises; non-rising as both are), then
 * the flag.  0 when the words read back.
 */
static u16 eem_band_safe(int k)
{
	return max_t(u16, fy_26g26g[k][1], band_tbl[EEM_BAND_COLD][k]);
}

static int eem_band_write_nominal(void __iomem *c, int d)
{
	void __iomem *t = c + OFFS_TBL_S + 4 * TBL_WORDS_PER_DVFS * d;
	int i;

	for (i = 0; i < NR_FREQ; i++)
		writel(EEM_WORD(eem_band_safe(d * NR_FREQ + i),
				fy_26g26g[d * NR_FREQ + i][0]), t + 4 * i);
	mb();
	for (i = 0; i < NR_FREQ; i++)
		if (readl(t + 4 * i) != EEM_WORD(eem_band_safe(d * NR_FREQ + i),
						  fy_26g26g[d * NR_FREQ + i][0]))
			return -EIO;
	writel(1, c + OFFS_EEM_S + 4 * d);
	mb();
	return 0;
}

static int eem_tbl_check(const u16 *v, const u8 *over);
/* 35s: steps a band's table may be above nominal (cold: stock t_clamp + 8) */
static const u8 band_over[EEM_NR_BANDS][NR_DVFS] = { { 8, 8, 8, 8 }, { 0 }, { 0 } };

/*
 * Probe, eem=2, after the boot table @v passed every check: the three band
 * tables (35s, stock-exact: cold +8 capped at nominal + 8, mid +0, hot +3) from the EEM object, each through the
 * driver's own check, and each domain's boot table must be its boot band's
 * table.  Any failure = the reason, and the caller refuses the calibrated
 * table altogether (all or nothing).  NULL = bands ready.
 */
static const char *mcupm_eem_bands_prepare(struct mcupm_cpufreq *m, const u16 *v)
{
	const char *why;
	int b, d, k;

	eb.ready = false;
	for (b = 0; b < EEM_NR_BANDS; b++) {
		why = mcupm_eem_band_table(band_guard[b], band_tbl[b]);
		if (why)
			return why;
		k = eem_tbl_check(band_tbl[b], band_over[b]);
		if (k >= 0) {
			dev_err(m->dev, "eem: band %s %s OPP%d %u uV breaks the driver's rules\n",
				band_name[b], dvfs_name[k / NR_FREQ], k % NR_FREQ,
				band_tbl[b][k] * 6250);
			return "the driver's check of a band table failed";
		}
	}
	for (d = 0; d < NR_DVFS; d++) {
		u32 g = mcupm_eem_guard(d);
		int bb = g == MCUPM_EEM_GUARD_COLD ? EEM_BAND_COLD :
			 g == MCUPM_EEM_GUARD_HOT ? EEM_BAND_HOT : EEM_BAND_MID;

		if (g != band_guard[bb] ||
		    memcmp(band_tbl[bb] + d * NR_FREQ, v + d * NR_FREQ,
			   NR_FREQ * sizeof(*v)))
			return "a boot table is not its band's table";
		for (k = 0; k < NR_FREQ; k++)
			if (band_tbl[EEM_BAND_COLD][d * NR_FREQ + k] <
			    band_tbl[EEM_BAND_MID][d * NR_FREQ + k] ||
			    band_tbl[EEM_BAND_HOT][d * NR_FREQ + k] <
			    band_tbl[EEM_BAND_MID][d * NR_FREQ + k])
				return "a band table is under the mid table";
		eb.d[d].band = eb.d[d].autob = bb;
	}
	eb.ready = true;
	return NULL;
}

/* 35s: the next poll: 100 ms while any domain's hottest zone is >= 65 C, else 1 s */
static int eem_band_poll_ms(int hottest)
{
	return hottest >= BAND_FAST_MC ? BAND_POLL_FAST_MS : BAND_POLL_MS;
}

static void eem_band_stop(struct mcupm_cpufreq *m, const char *why)
{
	snprintf(eb.stopped, sizeof(eb.stopped), "%s", why);
	dev_err(m->dev, "eem: run-time bands STOPPED: %s\n", why);
}

/*
 * Domain @d has just switched from table @o to @n (eem_band_lock held).
 * @first: its first switch since boot, logged at info; later switches go to
 * dev_dbg, and an info summary follows once BAND_LOG_MS has passed since the
 * domain's last info line.  debugfs eem_band keeps the counts and the last
 * switch either way.
 */
static void eem_band_log(struct mcupm_cpufreq *m, int d, const u16 *o,
			 const u16 *n, bool first)
{
	struct eem_band_dom *bd = &eb.d[d];
	char what[128];

	if (bd->last_dir)
		scnprintf(what, sizeof(what),
			  "table %s, OPP0 %u -> %u uV, OPP15 %u -> %u uV; flag %s",
			  bd->last_dir > 0 ? "raised" : "lowered",
			  o[0] * 6250, n[0] * 6250, o[NR_FREQ - 1] * 6250,
			  n[NR_FREQ - 1] * 6250,
			  bd->flag_us < 0 ? "still set after 20 ms" : "cleared by the firmware");
	else
		scnprintf(what, sizeof(what), "same table, nothing written");
	if (first)
		dev_info(m->dev, "eem: band %s %s -> %s (zones %d..%d mC%s): %s\n",
			 dvfs_name[d], band_name[bd->last_from], band_name[bd->last_to],
			 bd->tmin, bd->tmax, bd->tret ? ", a zone unreadable" : "", what);
	else
		dev_dbg(m->dev, "eem: band %s %s -> %s (zones %d..%d mC%s): %s\n",
			dvfs_name[d], band_name[bd->last_from], band_name[bd->last_to],
			bd->tmin, bd->tmax, bd->tret ? ", a zone unreadable" : "", what);

	if (first) {
		dev_info(m->dev, "eem: band %s: later switches at debug level, an info summary at most every %d s; counts in debugfs mtk-mcupm-cpufreq/eem_band\n",
			 dvfs_name[d], BAND_LOG_MS / 1000);
	} else if (bd->last_ms - bd->log_ms >= BAND_LOG_MS) {
		dev_info(m->dev, "eem: band %s: %lu switches (%lu table writes) in the last %lld s, now %s (zones %d..%d mC); %lu switches since boot\n",
			 dvfs_name[d], bd->switches - bd->log_switches,
			 bd->writes - bd->log_writes,
			 (bd->last_ms - bd->log_ms) / 1000,
			 band_name[bd->band], bd->tmin, bd->tmax, bd->switches);
	} else {
		return;
	}
	bd->log_ms = bd->last_ms;
	bd->log_switches = bd->switches;
	bd->log_writes = bd->writes;
}

/* one domain to band @want; eem_band_lock held; false = bands stopped */
static bool eem_band_switch(struct mcupm_cpufreq *m, int d, int want)
{
	struct eem_band_dom *bd = &eb.d[d];
	const u16 *o = band_tbl[bd->band] + d * NR_FREQ;
	const u16 *n = band_tbl[want] + d * NR_FREQ;
	void __iomem *flag = m->csram + OFFS_EEM_S + 4 * d;
	int from = bd->band, ret, i;
	ktime_t t0;
	u32 f;

	if (eem_tbl_check(band_tbl[want], band_over[want]) >= 0) {
		eem_band_stop(m, "a band table fails the driver's check at run time; nothing written");
		return false;
	}
	ret = eem_band_write(m->csram, d, o, n);
	if (ret == -EIO) {
		ret = eem_band_write_nominal(m->csram, d);
		if (!ret)
			for (i = 0; i < NR_FREQ; i++)
				eem_tbl[d * NR_FREQ + i][1] = eem_band_safe(d * NR_FREQ + i);
		eem_band_stop(m, ret ? "CSRAM table words do not read back, the max(nominal, cold) write-out failed too" :
			      "CSRAM table words did not read back: that domain set to max(nominal, cold)");
		return false;
	}
	if (ret == -ESTALE || ret == -EINVAL) {
		eem_band_stop(m, ret == -ESTALE ? "CSRAM table is not the active table before a band write; nothing written" :
			      "band tables neither all higher nor all lower; nothing written");
		return false;
	}
	if (ret) {
		t0 = ktime_get();
		bd->flag_us = readl_poll_timeout(flag, f, !f, 100, BAND_FLAG_POLL_US) ?
			      -1 : (int)ktime_us_delta(ktime_get(), t0);
		for (i = 0; i < NR_FREQ; i++)
			eem_tbl[d * NR_FREQ + i][1] = n[i];
		bd->writes++;
	}
	bd->band = want;
	bd->switches++;
	bd->last_ms = ktime_to_ms(ktime_get());
	bd->last_from = from;
	bd->last_to = want;
	bd->last_dir = ret;
	eem_band_log(m, d, o, n, bd->switches == 1);
	return true;
}

/* CSRAM table words of every domain == eem_tbl (eem_band_lock held) */
static bool eem_band_csram_ok(struct mcupm_cpufreq *m)
{
	int k;

	for (k = 0; k < NR_DVFS * NR_FREQ; k++)
		if (readl(m->csram + OFFS_TBL_S + 4 * (TBL_WORDS_PER_DVFS * (k / NR_FREQ) + k % NR_FREQ)) !=
		    EEM_WORD(eem_tbl[k][1], eem_tbl[k][0]))
			return false;
	return true;
}

static void mcupm_eem_band_work(struct work_struct *work)
{
	struct mcupm_cpufreq *m = eb.m;
	int d, hottest = INT_MIN;

	mutex_lock(&eem_band_lock);
	if (eb.stopped[0])
		goto out;
	eb.polls++;
	if (!eem_band_csram_ok(m)) {
		eem_band_stop(m, "CSRAM table no longer equals the active table (nothing written)");
		goto out;
	}
	for (d = 0; d < NR_DVFS; d++) {
		struct eem_band_dom *bd = &eb.d[d];
		int want;

		bd->tret = mcupm_eem_temps(d, &bd->tmin, &bd->tmax);
		if (bd->tret && !bd->zone_warned) {
			bd->zone_warned = true;
			dev_warn(m->dev, "eem: band %s: a thermal zone is unreadable (%d): cold band\n",
				 dvfs_name[d], bd->tret);
		}
		if (!bd->tret)
			hottest = max(hottest, bd->tmax);
		bd->autob = eem_band_next(bd->autob, !bd->tret, bd->tmin, bd->tmax);
		want = eem_band_pick(bd->autob, eb.force);
		if (want != bd->band && !eem_band_switch(m, d, want))
			goto out;
	}
out:
	if (eb.stopped[0])
		eb.running = false;
	else
		queue_delayed_work(system_freezable_wq, &eb.work,
				   msecs_to_jiffies(eem_band_poll_ms(hottest)));
	mutex_unlock(&eem_band_lock);
}

static void mcupm_eem_bands_start(struct mcupm_cpufreq *m)
{
	mutex_lock(&eem_band_lock);
	if (!eem_bands)
		snprintf(eb.stopped, sizeof(eb.stopped), "eem_bands=0: the boot table stays");
	else if (!eb.ready || opp_tbl != eem_tbl)
		snprintf(eb.stopped, sizeof(eb.stopped), "no calibrated table applied");
	if (!eb.stopped[0]) {
		eb.m = m;
		eb.running = true;
		queue_delayed_work(system_freezable_wq, &eb.work,
				   msecs_to_jiffies(BAND_POLL_MS));
		dev_info(m->dev, "eem: run-time bands running, stock-exact (raw +0; cold <= 18 C +8; hot >= 82 C +3; poll %d ms, %d ms from 65 C; boot bands LL %s L %s B %s CCI %s)\n",
			 BAND_POLL_MS, BAND_POLL_FAST_MS, band_name[eb.d[0].band], band_name[eb.d[1].band],
			 band_name[eb.d[2].band], band_name[eb.d[3].band]);
	} else {
		dev_info(m->dev, "eem: run-time bands not running: %s\n", eb.stopped);
	}
	mutex_unlock(&eem_band_lock);
}

static int mcupm_eem_band_show(struct seq_file *s, void *unused)
{
	struct mcupm_cpufreq *m = s->private;
	void __iomem *c = m->csram;
	int d, i;

	mutex_lock(&eem_band_lock);
	seq_printf(s, "run-time temperature bands (image 35): %s%s\n",
		   eb.running ? "running" : eb.stopped[0] ? "STOPPED/OFF: " : "not started",
		   eb.running ? "" : eb.stopped);
	seq_printf(s, "rules (stock-exact): cold if coldest zone <= %d mC (left at >= %d) +%u steps, cap nominal + %u; hot if hottest >= %d mC (left at <= %d) +%u; else mid +%u; unreadable zone = cold; floor %u uV; poll %d ms (%d ms from %d mC), polls %lu\n",
		   BAND_COLD_ENTER_MC, BAND_COLD_LEAVE_MC, band_guard[EEM_BAND_COLD],
		   MCUPM_EEM_COLD_CAP, BAND_HOT_ENTER_MC, BAND_HOT_LEAVE_MC,
		   band_guard[EEM_BAND_HOT], band_guard[EEM_BAND_MID],
		   EEM_FLOOR_VOLT * 10, BAND_POLL_MS, BAND_POLL_FAST_MS, BAND_FAST_MC,
		   eb.polls);
	seq_printf(s, "force (TEST AID, eem_band_force): %s\n",
		   eb.force < 0 ? "auto" : band_name[eb.force]);
	for (d = 0; d < NR_DVFS; d++) {
		struct eem_band_dom *bd = &eb.d[d];

		seq_printf(s, "%s: band %s (auto %s) zones %d..%d mC%s; switches %lu writes %lu; last %s -> %s at %lld ms (%s, flag %s); flag now %u\n",
			   dvfs_name[d], band_name[bd->band], band_name[bd->autob],
			   bd->tmin, bd->tmax, bd->tret ? " (a zone unreadable)" : "",
			   bd->switches, bd->writes,
			   bd->switches ? band_name[bd->last_from] : "-",
			   bd->switches ? band_name[bd->last_to] : "-", bd->last_ms,
			   !bd->switches ? "none" : bd->last_dir > 0 ? "raised" :
			   bd->last_dir < 0 ? "lowered" : "same table",
			   !bd->writes ? "never written" : bd->flag_us < 0 ?
			   "still set 20 ms after the last write" : "cleared",
			   readl(c + OFFS_EEM_S + 4 * d));
		if (bd->writes && bd->flag_us >= 0)
			seq_printf(s, "%s: flag cleared %d us after the last write\n",
				   dvfs_name[d], bd->flag_us);
	}
	for (d = 0; d < NR_DVFS; d++) {
		void __iomem *t = c + OFFS_TBL_S + 4 * TBL_WORDS_PER_DVFS * d;

		for (i = 0; i < NR_FREQ; i++) {
			int k = d * NR_FREQ + i;
			u32 w = readl(t + 4 * i);

			seq_printf(s, "%-3s OPP%02d %4u MHz: nominal %7u cold %7u mid %7u hot %7u active %7u csram %7u uV%s\n",
				   dvfs_name[d], i, fy_26g26g[k][0], fy_26g26g[k][1] * 6250,
				   band_tbl[EEM_BAND_COLD][k] * 6250,
				   band_tbl[EEM_BAND_MID][k] * 6250,
				   band_tbl[EEM_BAND_HOT][k] * 6250, opp_tbl[k][1] * 6250,
				   ((w >> 16) & 0xfff) * 6250,
				   w != EEM_WORD(opp_tbl[k][1], opp_tbl[k][0]) ? " MISMATCH" : "");
		}
	}
	mutex_unlock(&eem_band_lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(mcupm_eem_band);

/*
 * TEST AID (not for normal use): debugfs eem_band_force = auto | cold | mid |
 * hot for all four domains.  A forced band is taken only if its guard is at
 * least the auto band's, so forcing can raise a table (cold) or relabel it
 * (hot = mid's table) but never lower one below what the temperature asks.
 */
static int mcupm_eem_force_show(struct seq_file *s, void *unused)
{
	mutex_lock(&eem_band_lock);
	seq_printf(s, "%s (TEST AID; write auto, cold, mid or hot)\n",
		   eb.force < 0 ? "auto" : band_name[eb.force]);
	mutex_unlock(&eem_band_lock);
	return 0;
}

static int mcupm_eem_force_open(struct inode *inode, struct file *file)
{
	return single_open(file, mcupm_eem_force_show, inode->i_private);
}

static ssize_t mcupm_eem_force_write(struct file *file, const char __user *ubuf,
				     size_t len, loff_t *ppos)
{
	struct mcupm_cpufreq *m = ((struct seq_file *)file->private_data)->private;
	char buf[8];
	int f, b;

	if (len == 0 || len >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, len))
		return -EFAULT;
	buf[len] = 0;
	strim(buf);
	if (!strcmp(buf, "auto")) {
		f = -1;
	} else {
		for (f = -1, b = 0; b < EEM_NR_BANDS; b++)
			if (!strcmp(buf, band_name[b]))
				f = b;
		if (f < 0)
			return -EINVAL;
	}
	mutex_lock(&eem_band_lock);
	if (!eb.running) {
		mutex_unlock(&eem_band_lock);
		return -ENODEV;
	}
	eb.force = f;
	mod_delayed_work(system_freezable_wq, &eb.work, 0);
	mutex_unlock(&eem_band_lock);
	dev_warn(m->dev, "eem: TEST AID: band force set to %s by debugfs (not for normal use)\n",
		 f < 0 ? "auto" : band_name[f]);
	return len;
}

static const struct file_operations mcupm_eem_force_fops = {
	.owner = THIS_MODULE,
	.open = mcupm_eem_force_open,
	.read = seq_read,
	.write = mcupm_eem_force_write,
	.llseek = seq_lseek,
	.release = single_release,
};

static void mcupm_eem_band_debugfs(struct mcupm_cpufreq *m)
{
	if (IS_ERR_OR_NULL(m->dbg))
		return;
	debugfs_create_file("eem_band", 0400, m->dbg, m, &mcupm_eem_band_fops);
	debugfs_create_file("eem_band_force", 0600, m->dbg, m, &mcupm_eem_force_fops);
}

/* sysfs read-out: /sys/module/mediatek_cpufreq_mcupm/parameters/eem_band */
static int eem_band_param_get(char *buf, const struct kernel_param *kp)
{
	int n;

	mutex_lock(&eem_band_lock);
	if (eb.running)
		n = sysfs_emit(buf, "LL=%s L=%s B=%s CCI=%s force=%s running\n",
			       band_name[eb.d[0].band], band_name[eb.d[1].band],
			       band_name[eb.d[2].band], band_name[eb.d[3].band],
			       eb.force < 0 ? "auto" : band_name[eb.force]);
	else
		n = sysfs_emit(buf, "off: %s\n", eb.stopped[0] ? eb.stopped : "not started");
	mutex_unlock(&eem_band_lock);
	return n;
}

static int eem_band_param_set(const char *val, const struct kernel_param *kp)
{
	return -EPERM;
}

static const struct kernel_param_ops eem_band_param_ops = {
	.set = eem_band_param_set,
	.get = eem_band_param_get,
};
module_param_cb(eem_band, &eem_band_param_ops, NULL, 0444);
MODULE_PARM_DESC(eem_band, "read-only: the run-time band of each domain (image 35)");

/*
 * 28a: index (dvfs * NR_FREQ + opp) of the first calibrated vproc that breaks
 * a rule against fy_26g26g, -1 when all 64 pass: <= nominal + @over[domain]
 * (35s: 8 for a cold table, stock t_clamp; never above 1118.75 mV, stock
 * CPU_PMIC_VMAX_CLAMP), at most EEM_MAX_DROP_STEPS (200 mV) under nominal,
 * >= 550 mV (35s, stock VMIN), <= the vendor vproc maximum, non-rising toward
 * the faster OPPs within the domain.
 */
static int eem_tbl_check(const u16 *v, const u8 *over)
{
	int d, i;

	for (d = 0; d < NR_DVFS; d++) {
		for (i = 0; i < NR_FREQ; i++) {
			int k = d * NR_FREQ + i;
			u32 nom = fy_26g26g[k][1], uv = v[k] * 625;

			if (v[k] > nom + over[d] || v[k] > EEM_VMAX_CLAMP ||
			    v[k] + EEM_MAX_DROP_STEPS < nom ||
			    uv < EEM_FLOOR_VOLT || uv < MIN_TABLE_VOLT ||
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
 * is used only later, by the image-35 band switch, and only if the three band
 * tables pass here too (mcupm_eem_bands_prepare(): all or nothing).
 * Any failed check leaves opp_tbl = fy_26g26g, i.e. image 28e's behaviour.
 */
static void mcupm_eem_apply(struct mcupm_cpufreq *m)
{
	u16 v[NR_DVFS * NR_FREQ];
	const char *why;
	u8 over[NR_DVFS];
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
	for (k = 0; k < NR_DVFS; k++)	/* 35s: a cold boot table may reach nominal + 8 (stock) */
		over[k] = mcupm_eem_guard(k) == MCUPM_EEM_GUARD_COLD ? MCUPM_EEM_COLD_CAP : 0;
	k = eem_tbl_check(v, over);
	if (k >= 0) {
		dev_err(m->dev, "eem: %s OPP%d calibrated %u uV vs nominal %u uV breaks the driver's rules\n",
			dvfs_name[k / NR_FREQ], k % NR_FREQ, v[k] * 6250,
			fy_26g26g[k][1] * 6250);
		why = "the driver's check of the calibrated table failed";
		goto refuse;
	}
	why = mcupm_eem_bands_prepare(m, v);
	if (why)
		goto refuse;
	memcpy(eem_tbl, fy_26g26g, sizeof(eem_tbl));
	for (k = 0; k < NR_DVFS * NR_FREQ; k++) {
		eem_tbl[k][1] = v[k];
		drop = max_t(int, drop, fy_26g26g[k][1] - v[k]);
	}
	opp_tbl = eem_tbl;
	if (!table_sane(m)) {
		opp_tbl = fy_26g26g;
		eb.ready = false;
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
	INIT_DELAYED_WORK(&eb.work, mcupm_eem_band_work);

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
	mcupm_eem_band_debugfs(m);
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
	if (eem == 2)
		mcupm_eem_bands_start(m);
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
