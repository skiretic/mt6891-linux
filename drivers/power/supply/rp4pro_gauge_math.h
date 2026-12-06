/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Retroid Pocket 4 Pro: MT6359 fuel gauge arithmetic (rp4pro_battery.c).
 *
 * Pure integer code with no kernel dependencies other than the types and
 * div64 helpers, so the same file is compiled into a host test
 * (tools/gauge-test in the rp4pro repo).  Units: uV, uA, nAh (charge is kept
 * in nAh so that the 85 nAh counter LSB never loses a remainder), basis
 * points (bp, 1/100 %) for state of charge.
 *
 * Register scaling, from MediaTek's mt6359 gauge driver (mt6359-gauge.c) and
 * the stock 4.19 boot log ("Get default UNIT_FGCURRENT= 610352",
 * "car_tune_value from DT: 1000", "r_fg_value from DT: 50"):
 *   FG_CURRENT_OUT  s16, 610.352 uA per LSB with the 5 mOhm reference R_FG
 *   FG_CAR          s32, 0.085 uAh (85 nAh) per LSB, same reference
 *   both scaled by car_tune / 1000 and by 5 mOhm / R_FG.
 * Sign: positive = into the battery (charging), as the power_supply ABI.
 */
#ifndef RP4PRO_GAUGE_MATH_H
#define RP4PRO_GAUGE_MATH_H

#ifdef __KERNEL__
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/types.h>
#else
#include <stdbool.h>
#include <stdint.h>
typedef int16_t s16;
typedef int32_t s32;
typedef int64_t s64;
typedef uint32_t u32;
static inline s64 div_s64(s64 a, s32 b) { return a / b; }
static inline s64 div64_s64(s64 a, s64 b) { return a / b; }
#endif

#define RP4G_CUR_LSB_NUA	610352	/* nA per FG_CURRENT_OUT LSB */
#define RP4G_CAR_LSB_NAH	85	/* nAh per FG_CAR LSB */
#define RP4G_REF_RFG_UOHM	5000	/* R_FG the LSBs above refer to */

#define RP4G_BP_FULL		10000

/* rest: average current below this for RP4G_REST_S re-anchors on the OCV */
#define RP4G_REST_UA		30000
#define RP4G_REST_S		1800
/* low-voltage guard: OCV says below 5 % but the counter says more */
#define RP4G_LOW_BP		500
#define RP4G_LOW_STEP_BP	100

struct rp4g_cal {
	int car_tune;		/* 1000 = 1.0 (stock CAR_TUNE_VALUE 100 x 10) */
	int r_fg_uohm;		/* sense resistor (stock R_FG_VALUE 5 mOhm) */
};

/* raw FG_CURRENT_OUT -> uA, positive = charging */
static inline int rp4g_cur_ua(const struct rp4g_cal *c, u32 raw)
{
	s64 na = (s64)(s16)raw * RP4G_CUR_LSB_NUA;

	na = div_s64(na * c->car_tune, 1000);
	na = div_s64(na * RP4G_REF_RFG_UOHM, c->r_fg_uohm);
	return (int)div_s64(na, 1000);
}

/*
 * Difference of two raw FG_CAR readings -> nAh.  The counter is a 32-bit
 * two's complement value; the s32 subtraction handles a wrap.
 */
static inline s64 rp4g_car_delta_nah(const struct rp4g_cal *c, u32 now, u32 prev)
{
	s64 nah = (s64)(s32)(now - prev) * RP4G_CAR_LSB_NAH;

	nah = div_s64(nah * c->car_tune, 1000);
	return div_s64(nah * RP4G_REF_RFG_UOHM, c->r_fg_uohm);
}

/* open-circuit voltage from the terminal voltage: OCV = V - I * R */
static inline int rp4g_ocv_uv(int v_uv, int i_ua, int r_uohm)
{
	return v_uv - (int)div_s64((s64)i_ua * r_uohm, 1000000);
}

/*
 * OCV -> state of charge in bp, linear between the points of a
 * simple-battery ocv-capacity table (voltage descending, capacity in %).
 */
struct rp4g_ocv_pt {
	int uv;
	int pct;
};

static inline int rp4g_ocv2bp(const struct rp4g_ocv_pt *t, int n, int uv)
{
	int i;

	if (n <= 0)
		return -1;
	if (uv >= t[0].uv)
		return t[0].pct * 100;
	for (i = 1; i < n; i++) {
		if (uv >= t[i].uv) {
			s64 dv = t[i - 1].uv - t[i].uv;
			s64 dp = (t[i - 1].pct - t[i].pct) * 100;

			if (!dv)
				return t[i].pct * 100;
			return t[i].pct * 100 +
			       (int)div64_s64((s64)(uv - t[i].uv) * dp, dv);
		}
	}
	return t[n - 1].pct * 100;
}

/* charge (nAh) -> bp of q_full, rounded, clamped 0..10000 */
static inline int rp4g_charge2bp(s64 charge_nah, s64 q_full_nah)
{
	s64 bp;

	if (q_full_nah <= 0)
		return 0;
	bp = div64_s64(charge_nah * RP4G_BP_FULL + q_full_nah / 2, q_full_nah);
	if (bp < 0)
		bp = 0;
	if (bp > RP4G_BP_FULL)
		bp = RP4G_BP_FULL;
	return (int)bp;
}

enum rp4g_chg {
	RP4G_DISCHARGING,
	RP4G_CHARGING,
	RP4G_FULL,
	RP4G_OTHER,		/* online, not charging, or unknown */
};

/* coulomb counter state (one per battery) */
struct rp4g_state {
	s64 q_full_nah;		/* full charge (design capacity) */
	s64 charge_nah;		/* remaining charge, 0..q_full */
	s64 rest_s;		/* seconds of rest so far */
	u32 car_prev;
	bool anchored;		/* charge_nah has a starting point */
	int last_anchor;	/* RP4G_ANCHOR_*, for the log */
	int iavg_ua;		/* average current of the last interval */
};

enum {
	RP4G_ANCHOR_NONE,
	RP4G_ANCHOR_BOOT,	/* first OCV estimate */
	RP4G_ANCHOR_FULL,	/* charger reported done */
	RP4G_ANCHOR_REST,	/* OCV after RP4G_REST_S at rest */
	RP4G_ANCHOR_LOW,	/* low-voltage guard pulled the counter down */
};

/* one sample of the hardware */
struct rp4g_in {
	u32 car;		/* raw FG_CAR */
	int v_uv;		/* BATADC, averaged */
	int i_ua;		/* FG_CURRENT_OUT */
	int dt_s;		/* seconds since the previous sample */
	enum rp4g_chg chg;
};

static inline s64 rp4g_bp2nah(int bp, s64 q_full_nah)
{
	return div_s64(q_full_nah * bp, RP4G_BP_FULL);
}

/*
 * Advance the counter by one sample.  ocv_bp = OCV-table estimate for the
 * compensated voltage of this sample (rp4g_ocv2bp(rp4g_ocv_uv(...))).
 * Returns the anchor applied in this step (RP4G_ANCHOR_NONE if none).
 */
static inline int rp4g_step(struct rp4g_state *s, const struct rp4g_cal *c,
			    const struct rp4g_in *in, int ocv_bp)
{
	int anchor = RP4G_ANCHOR_NONE;
	s64 d;

	if (!s->anchored) {
		s->charge_nah = rp4g_bp2nah(ocv_bp, s->q_full_nah);
		s->car_prev = in->car;
		s->anchored = true;
		s->rest_s = 0;
		s->iavg_ua = in->i_ua;
		s->last_anchor = RP4G_ANCHOR_BOOT;
		return RP4G_ANCHOR_BOOT;
	}

	d = rp4g_car_delta_nah(c, in->car, s->car_prev);
	s->car_prev = in->car;
	s->charge_nah += d;
	/* nAh * 3600 / s = nA */
	if (in->dt_s > 0)
		s->iavg_ua = (int)div_s64(div_s64(d * 3600, in->dt_s), 1000);

	if (in->dt_s > 0 && s->iavg_ua < RP4G_REST_UA && s->iavg_ua > -RP4G_REST_UA)
		s->rest_s += in->dt_s;
	else
		s->rest_s = 0;

	if (in->chg == RP4G_FULL) {
		s->charge_nah = s->q_full_nah;
		anchor = RP4G_ANCHOR_FULL;
	} else if (s->rest_s >= RP4G_REST_S) {
		s->charge_nah = rp4g_bp2nah(ocv_bp, s->q_full_nah);
		s->rest_s = 0;
		anchor = RP4G_ANCHOR_REST;
	} else if (in->chg != RP4G_CHARGING && ocv_bp >= 0 && ocv_bp < RP4G_LOW_BP &&
		   rp4g_charge2bp(s->charge_nah, s->q_full_nah) > ocv_bp + RP4G_LOW_BP) {
		s->charge_nah -= rp4g_bp2nah(RP4G_LOW_STEP_BP, s->q_full_nah);
		anchor = RP4G_ANCHOR_LOW;
	}

	if (s->charge_nah < 0)
		s->charge_nah = 0;
	if (s->charge_nah > s->q_full_nah)
		s->charge_nah = s->q_full_nah;
	if (anchor != RP4G_ANCHOR_NONE)
		s->last_anchor = anchor;
	return anchor;
}

/*
 * Reported percent from the counter: rounded; 100 only once the charger has
 * said Full (stock KEEP_100_PERCENT behaviour: 99 until then while charging).
 */
static inline int rp4g_report_pct(const struct rp4g_state *s, enum rp4g_chg chg)
{
	int pct = (rp4g_charge2bp(s->charge_nah, s->q_full_nah) + 50) / 100;

	if (pct > 100)
		pct = 100;
	if (chg == RP4G_CHARGING && pct > 99)
		pct = 99;
	return pct;
}

#endif /* RP4PRO_GAUGE_MATH_H */
