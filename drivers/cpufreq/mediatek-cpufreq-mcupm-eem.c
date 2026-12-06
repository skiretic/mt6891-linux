// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6893 CPU SVS/EEM (per-chip voltage calibration) for the MCUPM cpufreq
 * driver: the INIT02 calculation (rp4pro image 28e: compute and log;
 * image 28a: with eem=2 the driver may also apply it, research/svs-eem.md
 * "v1", images A and B; image 31: the owner's vendor-like apply rules of
 * 2026-12-05, see "Apply rules" below).
 *
 * Stock (vendor 4.19 eem_v2/mt6893) runs four EEM detectors, one per DVFS
 * domain (LL, L, B, CCI), in the SVS block at 0x11278c00 (the "svs" node of
 * mt6893.dtsi, which stays disabled: mtk-svs never binds) and hands the result
 * to MCUPM.  This file runs the same INIT02 per detector and frequency
 * segment, interpolates the voltages per OPP of the FY_26G26G table the
 * driver hands the firmware, applies the design's clamp, and LOGS nominal,
 * raw and effective voltage per OPP (dmesg "eem:" lines and debugfs
 * mtk-mcupm-cpufreq/eem).  It has no pointer to the CSRAM and gets the
 * nominal table as a const pointer to the driver's static const array.  The
 * only way out is mcupm_eem_effective() (28a): with eem=2 it copies the
 * effective table into a buffer of the driver's, and only when every check
 * of eem_apply_refusal() passes; the driver checks that copy again against
 * its own nominal table before it hands it to the firmware.
 *
 * Register sequence and constants: the fork's mtk-svs.c MT6893 path
 * (svs_mt6893_run_subbank, svs_mt6893_isr), which match the vendor's
 * (mtk_eem.c eem_set_phase / handle_init02_isr, mtk_eem_config.h), except:
 *  - four detectors on their own domains' frequencies (as the vendor), not
 *    the fork's L+B merge on the L frequencies;
 *  - LIMITVALS.VMIN = the vendor's 0x18 (550 mV), not the fork's 0x20, so the
 *    raw result is the one stock sees; the floor is applied after (600 mV
 *    up to image 35, stock's 550 mV since 35s);
 *  - completion is polled (INTST bit low, then the ISR's exact test:
 *    INTSTS == F0_COMPLETE and SVSEN[2:0] == INIT02) instead of IRQ 0xa8;
 *  - interpolation is the vendor's interpolate() (mtk_eem.c).
 *
 * Every check that fails leaves the domain (or all) at nominal and says why.
 *
 * Apply rules (image 31, owner decision 2026-12-05; research/svs-eem.md
 * "Image 31 notes"): stock applies exactly these raw INIT02 codes with no
 * guard at normal temperature and +3 steps when hot (FINDINGS P46), so
 * effective = raw + guard with guard = +3 steps always (= stock's hot case)
 * and +8 when the coldest zone is <= 18 C or a zone is unreadable; floor
 * 600 mV (vendor 550), never above nominal, non-rising, all four domains or
 * none.  Image 35s replaces the guards, cap and floor with stock's (see
 * GUARD_MID below: +0 / +3 hot / +8 cold capped at nominal + 8, 550 mV).  The 28e/28a "no more than 100 mV under nominal" rule is gone: it was
 * ours, not the vendor's, and refused this unit's real values (106-181 mV
 * under).  In its place a wide sanity bound (MAX_DROP_STEPS, 200 mV) that
 * only catches nonsense (a wrong decode, a dead detector).  The "VDESIGN30 at
 * a LIMITVALS bound" line is now INFO (VDESIGN30 is not bounded by LIMITVALS,
 * svs-eem.md "Image 28a notes") and no longer blocks the apply.
 *
 * Copyright (C) 2026 rp4pro bring-up
 */

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/minmax.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/seq_file.h>
#include <linux/stdarg.h>
#include <linux/string.h>
#include <linux/thermal.h>
#include <linux/unaligned.h>

#include "mediatek-cpufreq-mcupm-eem.h"

#define EEM_NR_DVFS		4	/* LL, L, B, CCI */
#define EEM_NR_FREQ		16
#define EEM_MAX_SEGS		3

/* LK /chosen/atag,devinfo: word 0 = count, then the data words */
#define DEVINFO_HDR_WORDS	1
#define DEVINFO_SEG_IDX		30
#define DEVINFO_EEM_START	50
#define DEVINFO_EEM_WORDS	14	/* M_HW_RES0..13 */
#define DEVINFO_MIN_WORDS	(DEVINFO_EEM_START + DEVINFO_EEM_WORDS)
#define EEM_SEG_FY		0x10	/* FY_26G26G, cpu level 0 */

/* SVS block (mt6893.dtsi svs@11278c00; fork svs_regs_v2) */
#define SVS_PHYS		0x11278c00
#define SVS_SIZE		0x400
#define SVS_DESCHAR		0x00
#define SVS_TEMPCHAR		0x04
#define SVS_DETCHAR		0x08
#define SVS_DCCONFIG		0x10
#define SVS_AGECONFIG		0x14
#define SVS_FREQPCT30		0x18
#define SVS_FREQPCT74		0x1c
#define SVS_LIMITVALS		0x20
#define SVS_DETWINDOW		0x28
#define SVS_CONFIG		0x2c
#define SVS_RUNCONFIG		0x34
#define SVS_SVSEN		0x38
#define SVS_INIT2VALS		0x3c
#define SVS_VOP30		0x48
#define SVS_INTSTS		0x54
#define SVS_INTEN		0x5c
#define SVS_CHKSHIFT		0x64
#define SVS_VDESIGN30		0x6c
#define SVS_SMSTATE0		0x80
#define SVS_SMSTATE1		0x84
#define SVS_CTL0		0x88
#define SVS_CORESEL		0x300
#define SVS_INTST		0x308	/* per detector, bit low = pending */
#define SVS_SPARE0		0x320	/* vendor EEMSPARE0: Picachu DRAM base */

#define SVSEN_OFF		0x0
#define SVSEN_INIT02		0x5	/* INIT01 | INIT02 bits, SEC_MOD_SEL 0 */
#define INTSTS_F0_COMPLETE	BIT(0)
#define INTSTS_CLEAN		0xffffffff
#define INTEN_INIT0X		0x00005f01
#define RUNCONFIG_DEFAULT	0x80000000	/* AGEM 0 */
#define DET_WINDOW		0xa28
#define DET_MAX			0xffff
#define DTHI			0x01
#define DTLO			0xfe
#define VMAX_EEM		0x99
#define VMIN_EEM		0x18	/* vendor VMIN_VAL, 550 mV */
#define VCO			0x10
#define DVTFIXED		0x6
#define DCCONFIG		0x1
#define AGECONFIG		0x555555
#define CHKSHIFT		0x87
#define INIT02_TIMEOUT_US	5000000

/* voltage domains: EEM value e = 400 mV + e x 6.25 mV; PMIC step 6.25 mV from 0 */
#define EEM_TO_STEPS(e)		((e) + 64)
#define STEP_UV			6250
/*
 * Image 35s (stock-exact, my ruling 2026-12-05): stock's offsets for segment
 * 0x10 over the raw code (vendor mtk_eem.c get_volt_table_in_thread(),
 * mtk_eem_config.h): +0 between the bands, +8 when cold with the cap raised
 * to nominal + 8 (t_clamp; at most CPU_PMIC_VMAX_CLAMP 0xb3 = 1118.75 mV), +3
 * when hot; floor = the vendor VMIN_VAL 0x18 = 550 mV (every detector, no
 * segment condition; stock's CSRAM held 550 mV at LL OPP14-15).  Ours enters
 * hot at 82 C (stock 85 C: early only adds voltage) and takes an unreadable
 * zone as cold (stock: no offset).
 */
#define GUARD_MID		0	/* steps */
#define GUARD_HOT		3
#define GUARD_COLD		8	/* coldest zone <= 18 C or a zone not readable */
#define COLD_MC			18000
#define HOT_MC			82000	/* hottest zone >= : hot (stock 85000) */
#define COLD_CAP_STEPS		8	/* stock t_clamp: cold cap = nominal + 8 */
#define VMAX_CLAMP_STEPS	0xb3	/* stock CPU_PMIC_VMAX_CLAMP, 1118.75 mV */
#define FLOOR_STEPS		88	/* 550 mV, stock VMIN_VAL 0x18 */
#define MAX_DROP_STEPS		32	/* 200 mV: nonsense bound only (image 31) */

/* Picachu (vendor get_picachu_efuse): signature word at base + 0x60000 */
#define PICACHU_BASE		0x5ff00000	/* rp4pro.dts no-map reservation */
#define PICACHU_EFUSE_OFFS	0x60000
#define PICACHU_SIG		0xa5

struct eem_det_cfg {
	const char *name;
	u32 core_sel;
	u32 int_st;
	u32 ctl0;
	u32 base_mhz;			/* FREQPCT reference */
	u16 turn_mhz[EEM_MAX_SEGS + 1];
	u8 fuse[EEM_MAX_SEGS];		/* M_HW_RES word per segment */
	u8 nsegs;
	bool copy14;			/* !SUPPORT_BL_ULV: OPP15 = OPP14 */
	bool big;			/* zones cpu-big0..3, else cpu-little0..3 */
};

/* vendor eem_detectors[] with FT_PGM >= 2 (BL_MAX_FREQ_BASE_V2) */
static const struct eem_det_cfg eem_cfg[EEM_NR_DVFS] = {
	{ "LL",  0x0fff0100, BIT(0), 0xba98000f, 1000, { 2000, 1600, 0, 0 },
	  { 1, 2, 0 }, 2, false, false },
	{ "L",   0x0fff0101, BIT(1), 0x05400007, 2600, { 2800, 2600, 1740, 0 },
	  { 3, 4, 5 }, 3, true, true },
	{ "B",   0x0fff0102, BIT(2), 0x00010001, 2000, { 3000, 2600, 1820, 0 },
	  { 7, 8, 9 }, 3, false, true },
	{ "CCI", 0x0fff0103, BIT(3), 0xba98000f, 1000, { 1700, 1400, 1200, 0 },
	  { 10, 11, 12 }, 3, false, false },
};

static const char * const eem_zone[2][4] = {
	{ "cpu-little0-thermal", "cpu-little1-thermal", "cpu-little2-thermal",
	  "cpu-little3-thermal" },
	{ "cpu-big0-thermal", "cpu-big1-thermal", "cpu-big2-thermal",
	  "cpu-big3-thermal" },
};

struct eem_seg_res {
	bool used, ran;
	u8 str, end;
	u32 freqpct30, vdesign30, vop30, intsts, svsen;
};

struct eem_dom {
	bool tried;			/* INIT02 started */
	bool ok;			/* raw table complete and inside the clamp */
	int temp_mc;			/* coldest of the domain's zones */
	int temp_max;			/* hottest (35s: the hot band at boot) */
	bool temp_ok;
	u32 guard;			/* steps */
	struct eem_seg_res seg[EEM_MAX_SEGS];
	u16 mhz[EEM_NR_FREQ];
	u8 pct[EEM_NR_FREQ];
	u8 raw[EEM_NR_FREQ];		/* EEM units, 0 = none */
	u16 nom[EEM_NR_FREQ];		/* PMIC steps */
	u16 eff[EEM_NR_FREQ];		/* PMIC steps, = nom when !ok */
	char why[120];			/* domain fallback reason */
};

#define EEM_NOTES	24
#define EEM_INFOS	8
static struct {
	bool ran;
	int eem, dvfs_mode;
	bool devinfo_ok;
	u32 count, res[DEVINFO_EEM_WORDS], segword;
	bool hw_ok;			/* SVS block mapped, clocked, idle */
	u32 coresel0, spare0;
	char picachu[160];
	char why[120];			/* global fallback reason */
	s64 init02_us;
	struct eem_dom d[EEM_NR_DVFS];
	int nnotes;			/* FALLBACK / WARN lines: block the apply */
	char notes[EEM_NOTES][144];
	int ninfo;			/* INFO lines: logged, never block */
	char info[EEM_INFOS][144];
} E;

static void __printf(3, 4) eem_note(struct device *dev, bool fallback,
				    const char *fmt, ...)
{
	char buf[128];
	va_list ap;

	va_start(ap, fmt);
	vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	if (fallback)
		dev_warn(dev, "eem: FALLBACK %s\n", buf);
	else
		dev_warn(dev, "eem: WARN %s\n", buf);
	if (E.nnotes < EEM_NOTES)
		snprintf(E.notes[E.nnotes++], sizeof(E.notes[0]), "%s %s",
			 fallback ? "FALLBACK" : "WARN", buf);
}

/* informational line (image 31): logged and kept for debugfs, never blocks the apply */
static void __printf(2, 3) eem_info(struct device *dev, const char *fmt, ...)
{
	char buf[128];
	va_list ap;

	va_start(ap, fmt);
	vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	dev_info(dev, "eem: INFO %s\n", buf);
	if (E.ninfo < EEM_INFOS)
		snprintf(E.info[E.ninfo++], sizeof(E.info[0]), "INFO %s", buf);
}

/* global fallback: every domain nominal, hardware not (or no longer) used */
static void __printf(2, 3) eem_fail_all(struct device *dev, const char *fmt, ...)
{
	va_list ap;

	va_start(ap, fmt);
	vsnprintf(E.why, sizeof(E.why), fmt, ap);
	va_end(ap);
	eem_note(dev, true, "all domains nominal: %s", E.why);
}

static void __printf(3, 4) eem_fail_dom(struct device *dev, int d,
					const char *fmt, ...)
{
	struct eem_dom *dm = &E.d[d];
	va_list ap;

	va_start(ap, fmt);
	vsnprintf(dm->why, sizeof(dm->why), fmt, ap);
	va_end(ap);
	dm->ok = false;
	eem_note(dev, true, "%s nominal: %s", eem_cfg[d].name, dm->why);
}

/* ------------------------------------------------------------- eFuse words */

static int eem_read_devinfo(struct device *dev)
{
	struct device_node *chosen;
	const u8 *prop;
	int len = 0, i;

	chosen = of_find_node_by_path("/chosen");
	if (!chosen) {
		eem_fail_all(dev, "no /chosen node");
		return -ENODEV;
	}
	if (of_property_read_bool(chosen, "chopin,devinfo-static")) {
		of_node_put(chosen);
		eem_fail_all(dev, "static /chosen/atag,devinfo (chopin,devinfo-static): no live LK eFuse words");
		return -ENODEV;
	}
	prop = of_get_property(chosen, "atag,devinfo", &len);
	if (!prop || len < (DEVINFO_HDR_WORDS + DEVINFO_MIN_WORDS) * 4) {
		of_node_put(chosen);
		eem_fail_all(dev, "/chosen/atag,devinfo missing or short (%d bytes)",
			     prop ? len : -1);
		return -ENODATA;
	}
	E.count = get_unaligned_le32(prop);
	if (E.count < DEVINFO_MIN_WORDS) {
		of_node_put(chosen);
		eem_fail_all(dev, "atag,devinfo word count %u < %u", E.count,
			     DEVINFO_MIN_WORDS);
		return -EINVAL;
	}
	for (i = 0; i < DEVINFO_EEM_WORDS; i++)
		E.res[i] = get_unaligned_le32(prop + 4 *
				(DEVINFO_HDR_WORDS + DEVINFO_EEM_START + i));
	E.segword = get_unaligned_le32(prop + 4 *
				(DEVINFO_HDR_WORDS + DEVINFO_SEG_IDX));
	of_node_put(chosen);
	E.devinfo_ok = true;
	return 0;
}

/* -------------------------------------------------------------- SVS block */

static bool eem_lvts_mcu_bound(void)
{
	struct device_node *np;
	struct platform_device *pdev;
	bool bound;

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6893-lvts-mcu");
	if (!np)
		return false;
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return false;
	bound = READ_ONCE(pdev->dev.driver) != NULL;
	put_device(&pdev->dev);
	return bound;
}

static void eem_picachu(struct device *dev, void __iomem *svs)
{
	void __iomem *p;
	u32 w0, cnt, i, words[DEVINFO_EEM_WORDS];
	bool same = true;

	E.spare0 = readl(svs + SVS_SPARE0);
	if (!E.spare0) {
		snprintf(E.picachu, sizeof(E.picachu),
			 "EEMSPARE0 = 0: no Picachu base, devinfo words used (as stock)");
		return;
	}
	if (E.spare0 != PICACHU_BASE) {
		snprintf(E.picachu, sizeof(E.picachu),
			 "EEMSPARE0 = 0x%08x, not the reserved 0x%08x: not read",
			 E.spare0, PICACHU_BASE);
		eem_fail_all(dev, "Picachu base 0x%08x outside our reservation: state unknown",
			     E.spare0);
		return;
	}
	p = ioremap_wc(PICACHU_BASE + PICACHU_EFUSE_OFFS,
		       4 * (1 + DEVINFO_EEM_WORDS));
	if (!p) {
		snprintf(E.picachu, sizeof(E.picachu), "cannot map 0x%08x",
			 PICACHU_BASE + PICACHU_EFUSE_OFFS);
		eem_fail_all(dev, "Picachu area not mapped: state unknown");
		return;
	}
	w0 = readl(p);
	if (((w0 >> 24) & 0xff) != PICACHU_SIG) {
		snprintf(E.picachu, sizeof(E.picachu),
			 "base 0x%08x, word 0x%08x: no Picachu signature, devinfo words used (as stock)",
			 E.spare0, w0);
		iounmap(p);
		return;
	}
	cnt = min_t(u32, (w0 >> 8) & 0xff, DEVINFO_EEM_WORDS);
	for (i = 0; i < cnt; i++)
		words[i] = readl(p + 4 + 4 * i);
	iounmap(p);
	if (!cnt || !words[0]) {
		snprintf(E.picachu, sizeof(E.picachu),
			 "signature 0x%08x, %u words, first 0x%08x: stock ignores it (devinfo used)",
			 w0, cnt, cnt ? words[0] : 0);
		return;
	}
	for (i = 0; i < cnt; i++) {
		if (words[i] != E.res[i])
			same = false;
		dev_info(dev, "eem: picachu RES%u 0x%08x devinfo 0x%08x%s\n", i,
			 words[i], E.res[i], words[i] != E.res[i] ? " DIFFERS" : "");
	}
	snprintf(E.picachu, sizeof(E.picachu),
		 "signature 0x%08x, %u words, %s devinfo", w0, cnt,
		 same ? "equal to" : "DIFFERENT from");
	if (!same)
		eem_fail_all(dev, "Picachu words differ from devinfo (stock would use Picachu's)");
}

static void eem_temps(struct device *dev)
{
	int d;

	for (d = 0; d < EEM_NR_DVFS; d++) {
		struct eem_dom *dm = &E.d[d];

		dm->temp_ok = !mcupm_eem_temps(d, &dm->temp_mc, &dm->temp_max);
		dm->guard = (!dm->temp_ok || dm->temp_mc <= COLD_MC) ? GUARD_COLD :
			    dm->temp_max >= HOT_MC ? GUARD_HOT : GUARD_MID;
	}
}

/* 35s: the per-OPP cap: nominal, or nominal + 8 (at most 1118.75 mV) when cold (stock t_clamp) */
static u32 eem_cap(u32 nom, u32 guard)
{
	if (guard != GUARD_COLD)
		return nom;
	return min_t(u32, nom + COLD_CAP_STEPS, max_t(u32, nom, VMAX_CLAMP_STEPS));
}

/* vendor mtk_eem.c interpolate(): y = frequency %, x = voltage */
static u32 eem_interp(u32 y1, u32 y0, u32 x1, u32 x0, u32 ym)
{
	u32 ratio;

	if (x1 == x0)
		return x1;
	ratio = ((y1 - y0) * 100 + (x1 - x0 - 1)) / (x1 - x0);
	if (!ratio)
		return x1;
	return x1 - (((y1 - ym) * 10000 + ratio - 1) / ratio) / 100;
}

/* vendor get_freq_table_cpu(): segment of each OPP, FREQPCT per OPP */
static void eem_segments(int d)
{
	const struct eem_det_cfg *c = &eem_cfg[d];
	struct eem_dom *dm = &E.d[d];
	int i, s, last = 0;

	for (i = 0; i < EEM_NR_FREQ; i++) {
		u32 f = dm->mhz[i];

		dm->pct[i] = (f * 100 + c->base_mhz - 1) / c->base_mhz;
		for (s = 0; s < c->nsegs; s++) {
			if (f > c->turn_mhz[s] ||
			    (f > c->turn_mhz[s + 1] && f <= c->turn_mhz[s])) {
				if (!dm->seg[s].used) {
					dm->seg[s].used = true;
					dm->seg[s].str = i;
					if (s > 0 && dm->seg[s - 1].used)
						dm->seg[s - 1].end = i - 1;
				}
				break;
			}
		}
		if (s == c->nsegs) {	/* below the last turn point */
			s = c->nsegs - 1;
			if (!dm->seg[s].used) {
				dm->seg[s].used = true;
				dm->seg[s].str = i;
			}
		}
		last = s;
	}
	dm->seg[last].end = EEM_NR_FREQ - 1;
}

/* one INIT02 run of detector @d, segment @s; 0, -ETIMEDOUT or -EIO */
static int eem_init02_seg(struct device *dev, void __iomem *svs, int d, int s)
{
	const struct eem_det_cfg *c = &eem_cfg[d];
	struct eem_dom *dm = &E.d[d];
	struct eem_seg_res *r = &dm->seg[s];
	u32 fw = E.res[c->fuse[s]], dc = E.res[13];
	u32 mtdes = fw & 0xff, bdes = (fw >> 16) & 0xff, mdes = (fw >> 24) & 0xff;
	u32 dcbdet = (dc >> 16) & 0xff, dcmdet = (dc >> 24) & 0xff;
	u32 v, cs;
	int ret;

	r->freqpct30 = dm->pct[r->str] | (dm->pct[r->end] << 8);

	writel(c->core_sel, svs + SVS_CORESEL);
	cs = readl(svs + SVS_CORESEL);
	if ((cs & 7) != (c->core_sel & 7)) {
		dev_err(dev, "eem: %s seg%d CORESEL 0x%08x != 0x%08x\n",
			c->name, s, cs, c->core_sel);
		return -EIO;
	}
	writel((bdes << 8) | mdes, svs + SVS_DESCHAR);
	writel((VCO << 16) | (mtdes << 8) | DVTFIXED, svs + SVS_TEMPCHAR);
	writel((dcbdet << 8) | dcmdet, svs + SVS_DETCHAR);
	writel(DCCONFIG, svs + SVS_DCCONFIG);
	writel(AGECONFIG, svs + SVS_AGECONFIG);
	writel(RUNCONFIG_DEFAULT, svs + SVS_RUNCONFIG);
	writel(r->freqpct30, svs + SVS_FREQPCT30);
	writel(0, svs + SVS_FREQPCT74);
	writel((VMAX_EEM << 24) | (VMIN_EEM << 16) | (DTHI << 8) | DTLO,
	       svs + SVS_LIMITVALS);
	writel(DET_WINDOW, svs + SVS_DETWINDOW);
	writel(DET_MAX, svs + SVS_CONFIG);
	writel(CHKSHIFT, svs + SVS_CHKSHIFT);
	writel(c->ctl0, svs + SVS_CTL0);
	writel(INTSTS_CLEAN, svs + SVS_INTSTS);
	writel(0, svs + SVS_INIT2VALS);
	writel(INTEN_INIT0X, svs + SVS_INTEN);
	writel(SVSEN_INIT02, svs + SVS_SVSEN);
	r->ran = true;

	ret = readl_poll_timeout(svs + SVS_INTST, v, !(v & c->int_st), 20,
				 INIT02_TIMEOUT_US);
	writel(c->core_sel, svs + SVS_CORESEL);
	r->intsts = readl(svs + SVS_INTSTS);
	r->svsen = readl(svs + SVS_SVSEN);
	if (!ret && r->intsts == INTSTS_F0_COMPLETE &&
	    (r->svsen & 7) == SVSEN_INIT02) {
		r->vdesign30 = readl(svs + SVS_VDESIGN30);
		r->vop30 = readl(svs + SVS_VOP30);
	} else if (!ret) {
		dev_err(dev, "eem: %s seg%d INIT02 error: INTSTS 0x%08x SVSEN 0x%08x SM0 0x%08x SM1 0x%08x\n",
			c->name, s, r->intsts, r->svsen,
			readl(svs + SVS_SMSTATE0), readl(svs + SVS_SMSTATE1));
		ret = -EIO;
	} else {
		dev_err(dev, "eem: %s seg%d INIT02 timeout (INTST 0x%08x INTSTS 0x%08x SVSEN 0x%08x)\n",
			c->name, s, v, r->intsts, r->svsen);
	}
	writel(SVSEN_OFF, svs + SVS_SVSEN);
	writel(INTSTS_CLEAN, svs + SVS_INTSTS);
	return ret;
}

/* all segments of detector @d, slowest first (vendor init2_phase order) */
static int eem_init02_det(struct device *dev, void __iomem *svs, int d)
{
	const struct eem_det_cfg *c = &eem_cfg[d];
	struct eem_dom *dm = &E.d[d];
	int s, i, ret;

	dm->tried = true;
	for (s = c->nsegs - 1; s >= 0; s--) {
		struct eem_seg_res *r = &dm->seg[s];
		u32 v_hi, v_lo;

		if (!r->used)
			continue;
		ret = eem_init02_seg(dev, svs, d, s);
		if (ret) {
			eem_fail_dom(dev, d, "seg%d INIT02 %s", s,
				     ret == -ETIMEDOUT ? "timeout" : "error");
			return ret;
		}
		v_hi = r->vdesign30 & 0xff;
		v_lo = (r->vdesign30 >> 8) & 0xff;
		if (!v_hi || !v_lo) {
			eem_fail_dom(dev, d, "seg%d VDESIGN30 0x%08x has a zero voltage",
				     s, r->vdesign30);
			return -EINVAL;
		}
		if (v_hi < v_lo) {
			eem_note(dev, false, "%s seg%d v_hi 0x%02x < v_lo 0x%02x: v_hi raised (fork)",
				 c->name, s, v_hi, v_lo);
			v_hi = v_lo;
		}
		/* informational only: VDESIGN30 is not bounded by LIMITVALS */
		if (v_hi <= VMIN_EEM || v_lo <= VMIN_EEM || v_hi >= VMAX_EEM)
			eem_info(dev, "%s seg%d VDESIGN30 0x%08x byte at/past LIMITVALS VMIN/VMAX (not a bound, no effect on apply)",
				 c->name, s, r->vdesign30);
		dm->raw[r->str] = v_hi;
		dm->raw[r->end] = v_lo;
		for (i = r->str + 1; i < r->end; i++)
			dm->raw[i] = eem_interp(dm->pct[r->str], dm->pct[r->end],
						v_hi, v_lo, dm->pct[i]);
		usleep_range(200, 250);
	}
	if (c->copy14)
		dm->raw[15] = dm->raw[14];
	for (i = 0; i < EEM_NR_FREQ; i++) {
		if (!dm->raw[i]) {
			eem_fail_dom(dev, d, "OPP%d has no INIT02 voltage", i);
			return -EINVAL;
		}
	}
	dm->ok = true;
	return 0;
}

/*
 * v1 clamp (svs-eem.md s3.1.2 / s3.2), PMIC steps: cand = raw + guard; a cand
 * more than MAX_DROP (200 mV since image 31: nonsense only) under nominal is
 * a wrong decode -> domain nominal; otherwise eff = min(cap, max(cand,
 * floor)), then non-rising toward the faster OPPs.  35s: floor 550 mV, cap =
 * nominal (nominal + 8 steps, at most 1118.75 mV, when cold), stock-exact.
 */
static void eem_clamp(struct device *dev, int d)
{
	struct eem_dom *dm = &E.d[d];
	int i;

	for (i = 0; i < EEM_NR_FREQ; i++)
		dm->eff[i] = dm->nom[i];
	if (!dm->ok)
		return;
	for (i = 0; i < EEM_NR_FREQ; i++) {
		u32 cand = EEM_TO_STEPS(dm->raw[i]) + dm->guard;

		if (cand + MAX_DROP_STEPS < dm->nom[i]) {
			eem_fail_dom(dev, d, "OPP%d raw+guard %u uV is more than %u uV under nominal %u uV",
				     i, cand * STEP_UV, MAX_DROP_STEPS * STEP_UV,
				     dm->nom[i] * STEP_UV);
			return;
		}
	}
	for (i = 0; i < EEM_NR_FREQ; i++) {
		u32 cand = EEM_TO_STEPS(dm->raw[i]) + dm->guard;

		dm->eff[i] = min_t(u32, eem_cap(dm->nom[i], dm->guard),
				   max_t(u32, cand, FLOOR_STEPS));
	}
	for (i = EEM_NR_FREQ - 1; i > 0; i--)
		if (dm->eff[i] > dm->eff[i - 1])
			dm->eff[i - 1] = dm->eff[i];
	for (i = 0; i < EEM_NR_FREQ; i++) {
		if (dm->eff[i] > eem_cap(dm->nom[i], dm->guard) || dm->eff[i] < FLOOR_STEPS ||
		    dm->eff[i] + MAX_DROP_STEPS < dm->nom[i] ||
		    (i && dm->eff[i] > dm->eff[i - 1])) {
			eem_fail_dom(dev, d, "OPP%d effective %u steps fails the final check",
				     i, dm->eff[i]);
			for (i = 0; i < EEM_NR_FREQ; i++)
				dm->eff[i] = dm->nom[i];
			return;
		}
	}
}

static void eem_hw(struct device *dev)
{
	struct device_node *np;
	struct resource res;
	void __iomem *svs;
	u32 inten0[EEM_NR_DVFS];
	struct clk *clk;
	ktime_t t0;
	int d, ret;

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6893-svs");
	if (!np) {
		eem_fail_all(dev, "no mediatek,mt6893-svs node");
		return;
	}
	if (of_device_is_available(np)) {
		of_node_put(np);
		eem_fail_all(dev, "svs node is enabled: the block belongs to mtk-svs");
		return;
	}
	if (of_address_to_resource(np, 0, &res) || res.start != SVS_PHYS ||
	    resource_size(&res) != SVS_SIZE) {
		of_node_put(np);
		eem_fail_all(dev, "svs node reg is not 0x%08x/0x%x", SVS_PHYS, SVS_SIZE);
		return;
	}
	if (!eem_lvts_mcu_bound()) {
		of_node_put(np);
		eem_fail_all(dev, "lvts-mcu (thermal controller of the SVS block) not bound");
		return;
	}
	clk = of_clk_get_by_name(np, "main");
	of_node_put(np);
	if (IS_ERR(clk)) {
		eem_fail_all(dev, "svs clock 'main' (infra_ao_therm): %ld", PTR_ERR(clk));
		return;
	}
	ret = clk_prepare_enable(clk);
	if (ret) {
		clk_put(clk);
		eem_fail_all(dev, "svs clock enable: %d", ret);
		return;
	}
	svs = ioremap(SVS_PHYS, SVS_SIZE);
	if (!svs) {
		eem_fail_all(dev, "cannot map the SVS block");
		goto out_clk;
	}

	/* the block must be idle: no detector enabled by anyone before us */
	E.coresel0 = readl(svs + SVS_CORESEL);
	for (d = 0; d < EEM_NR_DVFS; d++) {
		u32 en;

		writel(eem_cfg[d].core_sel, svs + SVS_CORESEL);
		en = readl(svs + SVS_SVSEN);
		inten0[d] = readl(svs + SVS_INTEN);
		dev_info(dev, "eem: %s before: SVSEN 0x%08x INTEN 0x%08x INTSTS 0x%08x\n",
			 eem_cfg[d].name, en, inten0[d], readl(svs + SVS_INTSTS));
		if (en & 7) {
			writel(E.coresel0, svs + SVS_CORESEL);
			eem_fail_all(dev, "SVS detector %s already enabled (SVSEN 0x%08x)",
				     eem_cfg[d].name, en);
			goto out_unmap;
		}
	}
	writel(E.coresel0, svs + SVS_CORESEL);
	E.hw_ok = true;

	eem_picachu(dev, svs);
	if (E.why[0])
		goto out_restore;

	t0 = ktime_get();
	for (d = 0; d < EEM_NR_DVFS; d++) {
		ret = eem_init02_det(dev, svs, d);
		if (ret == -ETIMEDOUT) {
			/* bound the boot delay: one 5 s timeout, not four */
			int t = d;

			while (++d < EEM_NR_DVFS)
				eem_fail_dom(dev, d, "skipped after the INIT02 timeout of %s",
					     eem_cfg[t].name);
			break;
		}
	}
	E.init02_us = ktime_us_delta(ktime_get(), t0);

out_restore:
	/* back to disabled: every detector off, its INTEN as found, status clear */
	for (d = 0; d < EEM_NR_DVFS; d++) {
		writel(eem_cfg[d].core_sel, svs + SVS_CORESEL);
		writel(SVSEN_OFF, svs + SVS_SVSEN);
		writel(inten0[d], svs + SVS_INTEN);
		writel(INTSTS_CLEAN, svs + SVS_INTSTS);
	}
	writel(E.coresel0, svs + SVS_CORESEL);
out_unmap:
	iounmap(svs);
out_clk:
	clk_disable_unprepare(clk);
	clk_put(clk);
}

/* ------------------------------------------------------------ apply (28a, 31) */

/*
 * Why the computed result must NOT be applied; NULL = every check passes.
 * All or nothing (28a): one FALLBACK or WARN line anywhere, one domain not
 * calibrated or one OPP outside the clamp rules = the nominal table for all
 * four domains.  INFO lines (image 31: the LIMITVALS line) do not count.
 * The rules are the ones eem_clamp() applies, checked again on the final
 * numbers (35s, stock-exact): guard 0, 3 or 8 steps, nominal - MAX_DROP
 * (200 mV) <= effective <= cap (nominal; nominal + 8 when cold), effective
 * >= 550 mV, effective >= min(cap, raw + guard), non-rising toward the
 * faster OPPs.
 */
static const char *eem_apply_refusal(void)
{
	bool lower = false;
	int d, i;

	if (!E.ran)
		return "SVS not run";
	if (E.eem != 2)
		return "eem is not 2 (apply)";
	if (!E.devinfo_ok || !E.hw_ok)
		return "no eFuse words or no SVS block";
	if (E.why[0])
		return "a global FALLBACK (all domains nominal)";
	if (E.nnotes)
		return "a FALLBACK or WARN line";
	for (d = 0; d < EEM_NR_DVFS; d++) {
		const struct eem_dom *dm = &E.d[d];

		if (!dm->tried || !dm->ok || dm->why[0])
			return "a domain is not calibrated";
		if (dm->guard != GUARD_MID && dm->guard != GUARD_HOT &&
		    dm->guard != GUARD_COLD)
			return "guard is not 0, 3 or 8 steps";
		for (i = 0; i < EEM_NR_FREQ; i++) {
			u32 cand = EEM_TO_STEPS(dm->raw[i]) + dm->guard;

			if (!dm->raw[i])
				return "an OPP without an INIT02 voltage";
			if (dm->eff[i] > eem_cap(dm->nom[i], dm->guard))
				return "an effective voltage above the cap (nominal, + 8 steps when cold)";
			if (dm->eff[i] + MAX_DROP_STEPS < dm->nom[i])
				return "an effective voltage more than 200 mV under nominal";
			if (dm->eff[i] < FLOOR_STEPS)
				return "an effective voltage under 550 mV";
			if (dm->eff[i] < min_t(u32, eem_cap(dm->nom[i], dm->guard), cand))
				return "an effective voltage under raw + guard";
			if (i && dm->eff[i] > dm->eff[i - 1])
				return "an effective table rising toward the faster OPPs";
			lower |= dm->eff[i] != dm->nom[i];
		}
	}
	if (!lower)
		return "the effective table equals the nominal one";
	return NULL;
}

const char *mcupm_eem_effective(u16 *eff)
{
	const char *why = eem_apply_refusal();
	int d, i;

	if (why)
		return why;
	for (d = 0; d < EEM_NR_DVFS; d++)
		for (i = 0; i < EEM_NR_FREQ; i++)
			eff[d * EEM_NR_FREQ + i] = E.d[d].eff[i];
	return NULL;
}

/*
 * Image 35 (run-time temperature bands): the effective table of one domain
 * for @guard steps, from the same raw INIT02 codes and with the same rules as
 * eem_clamp(): cand = raw + guard; a cand more than MAX_DROP under nominal =
 * refused; eff = min(cap, max(cand, 550 mV)) (35s: cap = nominal, nominal + 8
 * when cold); non-rising toward the faster OPPs; then the final checks of
 * eem_apply_refusal().  -1 = every OPP passes, else the first failing OPP.
 */
static_assert(GUARD_MID == MCUPM_EEM_GUARD_MID && GUARD_HOT == MCUPM_EEM_GUARD_HOT &&
	      GUARD_COLD == MCUPM_EEM_GUARD_COLD && COLD_MC == MCUPM_EEM_COLD_MC &&
	      HOT_MC == MCUPM_EEM_HOT_MC && COLD_CAP_STEPS == MCUPM_EEM_COLD_CAP &&
	      VMAX_CLAMP_STEPS == MCUPM_EEM_VMAX_CLAMP);

static int eem_band_calc(const struct eem_dom *dm, u32 guard, u16 *out)
{
	int i;

	for (i = 0; i < EEM_NR_FREQ; i++) {
		u32 cand = EEM_TO_STEPS(dm->raw[i]) + guard;

		if (!dm->raw[i] || cand + MAX_DROP_STEPS < dm->nom[i])
			return i;
		out[i] = min_t(u32, eem_cap(dm->nom[i], guard),
			       max_t(u32, cand, FLOOR_STEPS));
	}
	for (i = EEM_NR_FREQ - 1; i > 0; i--)
		if (out[i] > out[i - 1])
			out[i - 1] = out[i];
	for (i = 0; i < EEM_NR_FREQ; i++) {
		u32 cand = EEM_TO_STEPS(dm->raw[i]) + guard;

		if (out[i] > eem_cap(dm->nom[i], guard) || out[i] < FLOOR_STEPS ||
		    out[i] + MAX_DROP_STEPS < dm->nom[i] ||
		    out[i] < min_t(u32, eem_cap(dm->nom[i], guard), cand) ||
		    (i && out[i] > out[i - 1]))
			return i;
	}
	return -1;
}

/*
 * Image 35: the whole 64-entry table for one guard (all four domains), only
 * if the boot result itself is accepted (eem_apply_refusal() == NULL), the
 * guard is one of the three the rules know (0, 3, 8 steps), every domain passes
 * eem_band_calc(), and the table for each domain's boot guard is exactly the
 * boot table (the same rules, computed twice).  Otherwise the reason, @eff
 * untouched.
 */
const char *mcupm_eem_band_table(u32 guard, u16 *eff)
{
	u16 t[EEM_NR_DVFS * EEM_NR_FREQ];
	const char *why = eem_apply_refusal();
	int d;

	if (why)
		return why;
	if (guard != GUARD_MID && guard != GUARD_HOT && guard != GUARD_COLD)
		return "band guard is not 0, 3 or 8 steps";
	for (d = 0; d < EEM_NR_DVFS; d++) {
		const struct eem_dom *dm = &E.d[d];
		u16 *o = t + d * EEM_NR_FREQ;

		if (eem_band_calc(dm, guard, o) >= 0)
			return "a band table breaks the clamp rules";
		if (guard == dm->guard && memcmp(o, dm->eff, sizeof(dm->eff)))
			return "the band table for the boot guard differs from the boot table";
	}
	memcpy(eff, t, sizeof(t));
	return NULL;
}

/* Image 35: the guard (steps) the boot table of domain @d was computed with; ~0 if @d is invalid */
u32 mcupm_eem_guard(int d)
{
	return d >= 0 && d < EEM_NR_DVFS ? E.d[d].guard : ~0u;
}

/*
 * Image 35: coldest and hottest zone of domain @d now (mC).  LL: cpu-little0..3,
 * L and B: cpu-big0..3 (as at boot), CCI: all eight (the vendor reads one "CCI
 * max temp" word whose sensor set is unknown; the union is the cautious
 * choice both ways).  0 when every zone read, -ENODEV when one did not
 * (@tmin/@tmax then cover the zones that did, INT_MAX/INT_MIN if none).
 */
int mcupm_eem_temps(int d, int *tmin, int *tmax)
{
	int g, z, ret = 0;

	*tmin = INT_MAX;
	*tmax = INT_MIN;
	if (d < 0 || d >= EEM_NR_DVFS)
		return -EINVAL;
	for (g = 0; g < 2; g++) {
		if (d != 3 && g != eem_cfg[d].big)
			continue;
		for (z = 0; z < 4; z++) {
			struct thermal_zone_device *tz;
			int t;

			tz = thermal_zone_get_zone_by_name(eem_zone[g][z]);
			if (IS_ERR_OR_NULL(tz) || thermal_zone_get_temp(tz, &t)) {
				ret = -ENODEV;
				continue;
			}
			*tmin = min(*tmin, t);
			*tmax = max(*tmax, t);
		}
	}
	return ret;
}

/* ----------------------------------------------------------------- report */

static void __printf(3, 4) eem_out(struct seq_file *s, struct device *dev,
				   const char *fmt, ...)
{
	char buf[256];
	va_list ap;

	va_start(ap, fmt);
	vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	if (s)
		seq_printf(s, "%s\n", buf);
	else
		dev_info(dev, "eem: %s\n", buf);
}

static void eem_report(struct seq_file *s, struct device *dev, bool notes)
{
	int d, i, sg;

	eem_out(s, dev, "mode eem=%d (%s), cpufreq mode=%d", E.eem,
		E.eem == 0 ? "nominal, SVS not run" :
		E.eem == 1 ? "compute and log" :
			     "compute, apply if every check passes",
		E.dvfs_mode);
	if (!E.eem)
		return;
	if (E.devinfo_ok) {
		eem_out(s, dev, "devinfo count %u seg word 0x%08x RES0-6 %08x %08x %08x %08x %08x %08x %08x",
			E.count, E.segword, E.res[0], E.res[1], E.res[2],
			E.res[3], E.res[4], E.res[5], E.res[6]);
		eem_out(s, dev, "devinfo RES7-13 %08x %08x %08x %08x %08x %08x %08x",
			E.res[7], E.res[8], E.res[9], E.res[10], E.res[11],
			E.res[12], E.res[13]);
		eem_out(s, dev, "efuse FT_PGM=%u FT_BIN=%u seg=0x%02x",
			E.res[0] & 0xff, (E.res[0] >> 8) & 0xf, E.segword & 0xff);
	}
	if (E.hw_ok)
		eem_out(s, dev, "svs CORESEL at start 0x%08x; picachu: %s",
			E.coresel0, E.picachu);
	if (notes) {
		for (i = 0; i < E.nnotes; i++)
			eem_out(s, dev, "%s", E.notes[i]);
		for (i = 0; i < E.ninfo; i++)
			eem_out(s, dev, "%s", E.info[i]);
	}
	if (E.why[0])
		eem_out(s, dev, "ALL DOMAINS NOMINAL: %s", E.why);
	if (E.hw_ok && !E.why[0])
		eem_out(s, dev, "INIT02 of all detectors took %lld us", E.init02_us);

	for (d = 0; d < EEM_NR_DVFS; d++) {
		const struct eem_det_cfg *c = &eem_cfg[d];
		struct eem_dom *dm = &E.d[d];

		eem_out(s, dev, "%s: INIT02 %s; zones %s coldest %d mC hottest %d mC%s, guard +%u steps (%u uV); %s",
			c->name, !dm->tried ? "not run" : dm->ok ? "ok" : "failed",
			d == 3 ? "cpu-little0..3 + cpu-big0..3" : c->big ? "cpu-big0..3" : "cpu-little0..3",
			dm->temp_ok ? dm->temp_mc : 0, dm->temp_ok ? dm->temp_max : 0,
			dm->temp_ok ? "" : " (a zone unreadable)", dm->guard,
			dm->guard * STEP_UV,
			dm->ok ? "effective = calibrated" : "effective = NOMINAL");
		if (dm->why[0])
			eem_out(s, dev, "%s nominal because: %s", c->name, dm->why);
		for (sg = EEM_MAX_SEGS - 1; sg >= 0; sg--) {
			struct eem_seg_res *r = &dm->seg[sg];

			if (!r->used)
				continue;
			eem_out(s, dev, "%s seg%d fuse RES%u OPP%u..%u (%u..%u MHz) FREQPCT30 0x%04x %s VDESIGN30 0x%08x VOP30 0x%08x INTSTS 0x%08x SVSEN 0x%08x v_hi %u uV v_lo %u uV",
				c->name, sg, c->fuse[sg], r->str, r->end,
				dm->mhz[r->str], dm->mhz[r->end], r->freqpct30,
				r->ran ? "ran" : "not run", r->vdesign30,
				r->vop30, r->intsts, r->svsen,
				(r->vdesign30 & 0xff) ? 400000 + (r->vdesign30 & 0xff) * STEP_UV : 0,
				((r->vdesign30 >> 8) & 0xff) ? 400000 + ((r->vdesign30 >> 8) & 0xff) * STEP_UV : 0);
		}
		for (i = 0; i < EEM_NR_FREQ; i++) {
			u32 raw_uv = dm->raw[i] ? EEM_TO_STEPS(dm->raw[i]) * STEP_UV : 0;

			eem_out(s, dev, "%s OPP%02d %4u MHz pct %3u: nominal %7u uV raw 0x%02x %7u uV +guard %7u uV -> effective %7u uV (%+d uV)",
				c->name, i, dm->mhz[i], dm->pct[i],
				dm->nom[i] * STEP_UV, dm->raw[i], raw_uv,
				raw_uv ? raw_uv + dm->guard * STEP_UV : 0,
				dm->eff[i] * STEP_UV,
				((int)dm->eff[i] - (int)dm->nom[i]) * STEP_UV);
		}
	}
	if (E.eem == 2) {
		const char *why = eem_apply_refusal();

		if (why)
			eem_out(s, dev, "result NOT applied (eem=2): %s; MCUPM gets the nominal FY_26G26G table",
				why);
		else
			eem_out(s, dev, "result passes every check (eem=2): offered to the driver, which checks it again (its 'eem: APPLY' line)");
	} else {
		eem_out(s, dev, "result NOT applied (eem=%d: compute and log only): MCUPM gets the nominal FY_26G26G table",
			E.eem);
	}
}

void mcupm_eem_show(struct seq_file *s)
{
	if (!E.ran) {
		seq_puts(s, "eem: not run yet\n");
		return;
	}
	eem_report(s, NULL, true);
}

void mcupm_eem_run(struct device *dev, int eem, int dvfs_mode,
		   const u16 (*nominal)[4])
{
	u32 seg;
	int d, i;

	memset(&E, 0, sizeof(E));
	E.eem = eem;
	E.dvfs_mode = dvfs_mode;
	for (d = 0; d < EEM_NR_DVFS; d++) {
		for (i = 0; i < EEM_NR_FREQ; i++) {
			const u16 *row = nominal[d * EEM_NR_FREQ + i];

			E.d[d].mhz[i] = row[0];
			E.d[d].nom[i] = row[1];
			E.d[d].eff[i] = row[1];
		}
	}
	if (eem != 1 && eem != 2) {
		E.eem = 0;
		E.ran = true;
		eem_report(NULL, dev, false);
		return;
	}
	if (eem_read_devinfo(dev))
		goto report;

	/* separate segment guard for the DVFS start (mode=1): only a warning (28e, 28a) */
	seg = E.segword & 0xff;
	if (seg != EEM_SEG_FY)
		eem_note(dev, false, "segment guard: devinfo segment 0x%02x != 0x%02x: FY_26G26G is not this chip's table (cpufreq mode=%d continues; only a warning)",
			 seg, EEM_SEG_FY, dvfs_mode);
	else
		dev_info(dev, "eem: segment guard: devinfo segment 0x%02x = FY_26G26G (cpu level 0)\n",
			 seg);

	if (!E.res[1]) {
		eem_fail_all(dev, "RES1 = 0 (uncalibrated eFuse)");
		goto report;
	}
	if ((E.res[0] & 0xff) < 2) {
		eem_fail_all(dev, "FT_PGM %u < 2", E.res[0] & 0xff);
		goto report;
	}
	if (seg != EEM_SEG_FY) {
		eem_fail_all(dev, "segment 0x%02x != 0x%02x: constants only known for FY_26G26G",
			     seg, EEM_SEG_FY);
		goto report;
	}

	for (d = 0; d < EEM_NR_DVFS; d++)
		eem_segments(d);
	eem_temps(dev);
	eem_hw(dev);
	for (d = 0; d < EEM_NR_DVFS; d++) {
		if (E.why[0])
			E.d[d].ok = false;
		eem_clamp(dev, d);
	}
report:
	E.ran = true;
	eem_report(NULL, dev, false);
}
