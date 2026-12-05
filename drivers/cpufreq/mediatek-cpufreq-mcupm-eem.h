/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT6893 SVS/EEM INIT02 for the MCUPM cpufreq driver (rp4pro image 28e:
 * compute and log; image 28a: eem=2 may apply; image 31: the vendor-like
 * apply rules, 200 mV sanity bound).  research/svs-eem.md.
 */
#ifndef __MEDIATEK_CPUFREQ_MCUPM_EEM_H
#define __MEDIATEK_CPUFREQ_MCUPM_EEM_H

#include <linux/types.h>

struct device;
struct seq_file;

/*
 * @eem: 0 nominal (nothing touched), 1 compute and log, 2 compute and offer
 * the result to the driver (mcupm_eem_effective()).  @dvfs_mode: the
 * driver's mode parameter (only logged by the segment guard).  @nominal: the
 * driver's FY_26G26G table, 4 domains (LL, L, B, CCI) x 16 rows of {MHz,
 * vproc steps of 6.25 mV, post_div, clk_div}.  Read only: nothing here can
 * write it or the CSRAM.
 */
void mcupm_eem_run(struct device *dev, int eem, int dvfs_mode,
		   const u16 (*nominal)[4]);
/*
 * 28a, after mcupm_eem_run(): NULL and @eff (64 vproc steps, domain-major,
 * OPP index = row) filled only if eem was 2 and every check passed (no
 * FALLBACK or WARN line - INFO lines do not count -, all four domains
 * calibrated, every OPP inside the clamp rules, at least one OPP under
 * nominal); otherwise the reason, @eff untouched.
 */
const char *mcupm_eem_effective(u16 *eff);
/* the same report as the boot log (debugfs mtk-mcupm-cpufreq/eem) */
void mcupm_eem_show(struct seq_file *s);

#endif
