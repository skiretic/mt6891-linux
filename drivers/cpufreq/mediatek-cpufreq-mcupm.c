// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6893 CPU DVFS through the MCUPM firmware ("CPU HVFS").
 *
 * On MT6893/MT6891 the vendor 4.19 kernel does not touch the CPU PLLs or the
 * CPU rails.  It hands an OPP table to the MCUPM co-processor through a shared
 * SRAM ("CSRAM", 0x0011bc00, 5 KiB), starts the firmware with three mailbox
 * commands, and from then on only writes an OPP index per cluster.  The
 * firmware programs ARMPLL/CCIPLL and the MT6315/MT6359 CPU rails itself.
 * This driver speaks that protocol (vendor mtk_cpufreq_hybrid.c, cpufreq_v1,
 * mach/mt6893; CONFIG_MTK_CPU_MSSV=y numbering of the IPI commands).  The
 * mainline mediatek-cpufreq-hw driver does not apply: this firmware has no
 * LUT/enable registers, it expects the kernel to provide the table.
 *
 * Linux never writes a regulator.  To seed the firmware with the current rail
 * voltages (IPI_INIT_VOLT_SETTING) the driver READS the MT6315 VBUCK target
 * registers over SPMI and the MT6359 VSRAM_PROC LDO registers over PWRAP.
 *
 * Bring-up safety: by default (mode=0) the driver only maps the SRAM, logs and
 * exposes it in debugfs, reads the rail voltages, and registers nothing.
 * mediatek_cpufreq_mcupm.mode=1 on the command line starts the firmware and
 * registers the cpufreq driver.
 *
 * Copyright (C) 2026 rp4pro bring-up
 */

#include <linux/bits.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/spmi.h>

static int mode;
module_param(mode, int, 0444);
MODULE_PARM_DESC(mode, "0: read-only probe (default), 1: start MCUPM DVFS and register cpufreq");

/* ------------------------------------------------------------ CSRAM layout */
#define CSRAM_SIZE		0x1400
#define OFFS_TBL_S		0x0010	/* OPP table, 36 words per cluster */
#define OFFS_TBL_E		0x0250
#define OFFS_DATA_S		0x02a0
#define OFFS_SCHED_DIS		0x02bc
#define OFFS_PPM_LIMIT_S	0x0320	/* (max-perf idx << 16) | min-perf idx */
#define OFFS_CUR_VPROC_S	0x032c
#define OFFS_CUR_FREQ_S		0x0354	/* current OPP index per cluster */
#define OFFS_WFI_S		0x037c	/* requested OPP index per cluster */
#define OFFS_CCI_TBL_S		0x0fa0	/* 32 x 16 bytes, CCI index map */
#define OFFS_CLUSTER_ONOFF_S	0x1224

#define REPO_GUARD0		0x55aa55aa
#define REPO_GUARD1		0xaa55aa55
#define CPUDVFS_CLUSTER_ON	0x43434f4e	/* "CCON" */

#define NR_FREQ			16
#define NR_DVFS			4	/* LL, L, B, CCI */
#define NR_CLUSTERS		3	/* cpufreq policies: LL, L, B */
#define TBL_WORDS_PER_DVFS	36

/* -------------------------------------------------- MCUPM mailbox, pin 1 */
#define MBOX_SEND_OFFS		0x00	/* slot 0 */
#define MBOX_RECV_OFFS		0x50	/* slot 20 */
#define MBOX_REG_SEND_STA	0x150
#define MBOX_REG_SET		0x154
#define MBOX_REG_CLR		0x074
#define MBOX_REG_RECV_STA	0x078
#define CPU_DVFS_PIN		BIT(1)	/* CH_S_CPU_DVFS */
#define IPI_TIMEOUT_US		2000000

enum {
	IPI_DVFS_INIT_PTBL	= 0,
	IPI_DVFS_INIT		= 1,
	IPI_INIT_VOLT_SETTING	= 10,	/* with CONFIG_MTK_CPU_MSSV=y */
};

/* -------------------------------------------------------- PMIC (read only) */
#define MT6315_BUCK_TOP_ELR0	0x1449	/* vbuck1 vsel */
#define MT6315_BUCK_TOP_ELR4	0x144d	/* vbuck3 vsel */
#define MT6359_VSRAM_PROC1_ELR	0x1b40
#define MT6359_VSRAM_PROC2_ELR	0x1b42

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

struct mcupm_cpufreq {
	struct device *dev;
	void __iomem *csram;
	void __iomem *mbox;
	void __iomem *mbox_regs;
	struct regmap *pwrap;
	struct spmi_controller *spmi;
	u32 vproc[2], vsram[2];		/* 10 uV units; [0] = proc1/sram1 (L+B), [1] = proc2/sram2 (LL+CCI) */
	struct cpufreq_frequency_table table[NR_CLUSTERS][NR_FREQ + 1];
	struct dentry *dbg;
	struct debugfs_regset32 regset;
	struct debugfs_reg32 *regs;
};

static struct mcupm_cpufreq *mcf;

static const u16 (*dvfs_row(int dvfs, int idx))[4]
{
	return &fy_26g26g[dvfs * NR_FREQ + idx];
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

static int mcupm_read_rails(struct mcupm_cpufreq *m)
{
	unsigned int v;
	u8 sel;
	int ret;

	/* vproc1 = MT6315 usid 6 vbuck1 (L+B), vproc2 = usid 7 vbuck3 (LL+CCI) */
	ret = spmi_read_u8(m->spmi, 6, MT6315_BUCK_TOP_ELR0, &sel);
	if (ret)
		return ret;
	m->vproc[0] = sel * 625;
	ret = spmi_read_u8(m->spmi, 7, MT6315_BUCK_TOP_ELR4, &sel);
	if (ret)
		return ret;
	m->vproc[1] = sel * 625;

	ret = regmap_read(m->pwrap, MT6359_VSRAM_PROC1_ELR, &v);
	if (ret)
		return ret;
	m->vsram[0] = 50000 + (v & 0x7f) * 625;
	ret = regmap_read(m->pwrap, MT6359_VSRAM_PROC2_ELR, &v);
	if (ret)
		return ret;
	m->vsram[1] = 50000 + (v & 0x7f) * 625;

	dev_info(m->dev, "rails (read-only): vproc1 %u uV vsram1 %u uV, vproc2 %u uV vsram2 %u uV\n",
		 m->vproc[0] * 10, m->vsram[0] * 10, m->vproc[1] * 10, m->vsram[1] * 10);
	return 0;
}

static bool rails_sane(struct mcupm_cpufreq *m)
{
	int i;

	for (i = 0; i < 2; i++) {
		/* vendor limits: vproc 600..1120 mV, vsram 850..1120 mV */
		if (m->vproc[i] < 55000 || m->vproc[i] > 112000)
			return false;
		if (m->vsram[i] < 80000 || m->vsram[i] > 112000)
			return false;
	}
	return true;
}

/* ------------------------------------------------------------------- mailbox */

static int mcupm_ipi(struct mcupm_cpufreq *m, u32 cmd, u32 a0, u32 a1, u32 a2)
{
	u32 sta, ack[4];
	int ret, i;

	ret = readl_poll_timeout(m->mbox_regs + MBOX_REG_SEND_STA, sta,
				 !(sta & CPU_DVFS_PIN), 100, IPI_TIMEOUT_US);
	if (ret) {
		dev_err(m->dev, "ipi %u: send pin busy (0x%08x)\n", cmd, sta);
		return ret;
	}

	writel(cmd, m->mbox + MBOX_SEND_OFFS + 0);
	writel(a0, m->mbox + MBOX_SEND_OFFS + 4);
	writel(a1, m->mbox + MBOX_SEND_OFFS + 8);
	writel(a2, m->mbox + MBOX_SEND_OFFS + 12);
	mb();	/* SRAM writes visible before the doorbell */
	writel(CPU_DVFS_PIN, m->mbox_regs + MBOX_REG_SET);

	ret = readl_poll_timeout(m->mbox_regs + MBOX_REG_RECV_STA, sta,
				 sta & CPU_DVFS_PIN, 100, IPI_TIMEOUT_US);
	if (ret) {
		dev_err(m->dev, "ipi %u: no ack from MCUPM (recv 0x%08x)\n", cmd, sta);
		return ret;
	}
	writel(CPU_DVFS_PIN, m->mbox_regs + MBOX_REG_CLR);
	for (i = 0; i < 4; i++)
		ack[i] = readl(m->mbox + MBOX_RECV_OFFS + 4 * i);

	dev_info(m->dev, "ipi %u (%u %u %u) ack %08x %08x %08x %08x\n",
		 cmd, a0, a1, a2, ack[0], ack[1], ack[2], ack[3]);
	return 0;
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

static int mcupm_start(struct mcupm_cpufreq *m)
{
	/* vproc/vsram rail per DVFS domain: LL, L, B, CCI */
	static const int rail[NR_DVFS] = { 1, 0, 0, 1 };
	int i, ret;

	if (!rails_sane(m)) {
		dev_err(m->dev, "rail readings out of range, not starting MCUPM DVFS\n");
		return -EINVAL;
	}

	mcupm_write_tables(m);

	ret = mcupm_ipi(m, IPI_DVFS_INIT_PTBL, 0, 0, 0);
	if (ret)
		return ret;

	for (i = 0; i < NR_DVFS; i++) {
		ret = mcupm_ipi(m, IPI_INIT_VOLT_SETTING, i,
				m->vproc[rail[i]], m->vsram[rail[i]]);
		if (ret)
			return ret;
	}

	/* cpu level 0 = FY_26G26G (stock: efuse segment 0x10) */
	ret = mcupm_ipi(m, IPI_DVFS_INIT, 0, 0, 0);
	if (ret)
		return ret;

	/* vendor default: no scheduler-assist DVFS, requests via OFFS_WFI_S */
	writel(1, m->csram + OFFS_SCHED_DIS);

	return 0;
}

/* ------------------------------------------------------------------ cpufreq */

static void mcupm_set_idx(int cl, unsigned int idx)
{
	writel_relaxed(idx, mcf->csram + OFFS_WFI_S + 4 * cl);
}

static int mcupm_target_index(struct cpufreq_policy *policy, unsigned int index)
{
	mcupm_set_idx(cpu_to_cluster(policy->cpu),
		      policy->freq_table[index].driver_data);
	return 0;
}

static unsigned int mcupm_fast_switch(struct cpufreq_policy *policy,
				      unsigned int target_freq)
{
	int index = cpufreq_table_find_index_dl(policy, target_freq, false);

	mcupm_set_idx(cpu_to_cluster(policy->cpu),
		      policy->freq_table[index].driver_data);
	return policy->freq_table[index].frequency;
}

static unsigned int mcupm_get(unsigned int cpu)
{
	int cl = cpu_to_cluster(cpu);
	u32 idx = readl_relaxed(mcf->csram + OFFS_CUR_FREQ_S + 4 * cl) & 0xf;

	return (*dvfs_row(cl, idx))[0] * 1000;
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
	writel(CPUDVFS_CLUSTER_ON, mcf->csram + OFFS_CLUSTER_ONOFF_S + 4 * cl);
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
	int ret;

	m = devm_kzalloc(&pdev->dev, sizeof(*m), GFP_KERNEL);
	if (!m)
		return -ENOMEM;
	m->dev = &pdev->dev;

	of_property_read_u32(pdev->dev.of_node, "mediatek,cpu-level", &level);
	if (level != 0)
		return dev_err_probe(m->dev, -EINVAL, "only cpu level 0 (FY_26G26G) is known\n");

	m->csram = map_named(pdev, "csram");
	m->mbox = map_named(pdev, "mbox");
	m->mbox_regs = map_named(pdev, "mbox-regs");
	if (IS_ERR(m->csram) || IS_ERR(m->mbox) || IS_ERR(m->mbox_regs))
		return -ENOMEM;

	ret = mcupm_get_pmics(m);
	if (ret)
		return dev_err_probe(m->dev, ret, "PMIC lookup\n");

	mcupm_log_csram(m);
	mcupm_debugfs(m);
	ret = mcupm_read_rails(m);
	if (ret)
		return dev_err_probe(m->dev, ret, "reading rail voltages\n");

	if (mode != 1) {
		dev_info(m->dev, "read-only mode; mediatek_cpufreq_mcupm.mode=1 to start DVFS\n");
		return 0;
	}

	ret = mcupm_start(m);
	if (ret)
		return dev_err_probe(m->dev, ret, "MCUPM DVFS start failed\n");
	mcupm_log_csram(m);

	mcupm_build_tables(m);
	mcf = m;
	ret = cpufreq_register_driver(&mcupm_cpufreq_driver);
	if (ret) {
		mcf = NULL;
		return dev_err_probe(m->dev, ret, "cpufreq_register_driver\n");
	}
	dev_info(m->dev, "MCUPM CPU DVFS running\n");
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
