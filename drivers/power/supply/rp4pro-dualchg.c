// SPDX-License-Identifier: GPL-2.0
/*
 * Retroid Pocket 4 Pro: dual-charger coordinator (rp4pro local, image 38c).
 *
 * The handheld has two chargers on one VBUS: the MT6360 (mt6360_charger,
 * which sets its own limits since image 37c: ICHG 1.5 A, CV 4.35 V, IEOC
 * 150 mA, AICR = min(USB-C contract, 1.5 A), 500 mA without a contract) and
 * an SGM41513 (rp4pro-sgm41513, safe at probe: charging off).  On stock a
 * vendor algorithm lets the SGM carry the bulk current and switches it off
 * near full.  This driver is the first, deliberately small version of that
 * (research/dual-charging-design.md s8 step 4, "image 38c"): the SGM adds a
 * little current in the bulk phase, everything below stock's values.
 *
 * The MT6360 is never written here: it does what it did on 37c.  The SGM
 * is programmed only through the capped API of rp4pro-sgm41513 and charges
 * only in state BULK, with:
 *   IINDPM 500 mA, ICHG at most 500 mA (480 mA step), VREG 4208 mV (the
 *   chip's power-on default, below the cell's 4.35 V), safety timer on
 *   (7 h), I2C watchdog 40 s, kicked by every poll (10 s).
 * BULK needs all of these, read every poll:
 *   - the TCPM source supply ("retroid,tcpm-psy") online with a fixed
 *     5 V contract (PPS / AVS / anything but 4.5-5.5 V: no);
 *   - input budget: SGM IINDPM + MT6360 AICR <= min(contract current,
 *     2000 mA), with the MT6360 AICR taken as the larger of its register
 *     and what 37c may still raise it to (min(contract, 1500 mA)); so a
 *     1.5 A source leaves no room and the MT6360 charges alone as on 37c;
 *   - charge current: SGM ICHG + MT6360 ICHG <= 2000 mA (stock's total
 *     charge target);
 *   - battery voltage (psy "battery", BATADC) 3.4 V or more and, to start,
 *     below 4.00 V;
 *   - board temperature (zone "board-thermal") within 10..45 C (3 C
 *     hysteresis once outside);
 *   - SGM: VBUS good and power good, no fault in REG09, still enabled, its
 *     ICHG / VREG / IINDPM read back within this driver's values, not in
 *     thermal regulation for 3 polls in a row.
 * Handover: battery voltage >= 4.10 V on 2 polls in a row (or >= 4.15 V
 * once), or the SGM reports charge done -> TAPER (SGM off, the MT6360
 * finishes as on 37c).  Back to BULK only below 4.00 V and after 5 minutes.
 * A fault (I2C error, REG09 fault, a limit that does not read back, SGM on
 * outside BULK) -> FAULT (SGM off), retry after 60 s; 3 faults within 10
 * minutes -> LOCKOUT until the cable is pulled.
 *
 * Leaving BULK for any reason (handover, unplug, budget, temperature,
 * fault, suspend, shutdown / reboot, remove, disable) is
 * rp4pro_sgm41513_make_safe(): watchdog off, CHG_CONFIG 0, VREG 4208 mV,
 * then the safety timer off again, i.e. exactly the probe's safe state.  If
 * this driver or the kernel stops while in BULK, the SGM's watchdog expires
 * within 40 s and the chip returns to its power-on defaults (VREG 4.208 V,
 * IINDPM kept); every poll outside BULK checks that the SGM is not charging
 * and switches it off again if it is.  Suspend: the SGM is switched off in
 * the PM notifier (before tasks freeze), the MT6360 keeps charging alone.
 *
 * Every transition is logged (rate limited); the state is readable from
 * /sys/bus/platform/devices/dual-charger/state (one line, read-only).  Module
 * parameter rp4pro_dualchg.enable (default Y): N switches the SGM off and
 * keeps it off.
 */

#include <linux/device.h>
#include <linux/err.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/power/rp4pro-sgm41513.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/ratelimit.h>
#include <linux/reboot.h>
#include <linux/suspend.h>
#include <linux/sysfs.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

/* what the SGM is programmed to in BULK (all below stock's chg2 values) */
#define DC_SGM_ICHG_UA		500000
#define DC_SGM_IINDPM_UA	500000
#define DC_SGM_VREG_UV		4208000
#define DC_SGM_WD_S		40
/* budget */
#define DC_INPUT_TOTAL_UA	2000000	/* SGM IINDPM + MT6360 AICR */
#define DC_ICHG_TOTAL_UA	2000000	/* SGM ICHG + MT6360 ICHG */
#define DC_MT_AICR_CAP_UA	1500000	/* 37c: the MT6360 follows min(contract, this) */
#define DC_VBUS_MIN_UV		4500000
#define DC_VBUS_MAX_UV		5500000
#define DC_TCPM_FIXED_ONLINE	1	/* tcpm.c TCPM_PSY_FIXED_ONLINE */
/* battery voltage */
#define DC_VBAT_MIN_UV		3400000
#define DC_VBAT_ENTER_UV	4000000
#define DC_VBAT_HANDOVER_UV	4100000
#define DC_VBAT_HANDOVER_NOW_UV	4150000
#define DC_HANDOVER_POLLS	2
/* board temperature, milli-degrees C */
#define DC_TEMP_MIN_MC		10000
#define DC_TEMP_MAX_MC		45000
#define DC_TEMP_HYST_MC		3000
/* timing */
#define DC_POLL_MS		10000
#define DC_TAPER_MIN_MS		300000
#define DC_FAULT_RETRY_MS	60000
#define DC_FAULT_WINDOW_MS	600000
#define DC_FAULT_MAX		3
#define DC_THERM_REG_POLLS	3
/* SGM41513 REG09 (datasheet register map; WD / BOOST / CHRG / BAT latched, NTC live) */
#define DC_R09_WD_FAULT		0x80
#define DC_R09_BOOST_FAULT	0x40
#define DC_R09_CHRG_FAULT	0x30
#define DC_R09_BAT_FAULT	0x08
#define DC_R09_NTC_FAULT	0x07
#define DC_R09_NTC_COLD		5
#define DC_R09_NTC_HOT		6

enum dc_state {
	DC_OFF,		/* no source */
	DC_WAIT,	/* source there, something blocks BULK (reason) */
	DC_BULK,	/* SGM charging */
	DC_TAPER,	/* after the handover: MT6360 alone */
	DC_FAULT,	/* SGM off, retry later */
	DC_LOCKOUT,	/* SGM off until unplug */
	DC_DISABLED,	/* enable=N */
	DC_STOPPED,	/* shutdown / reboot / remove */
};

static const char * const dc_state_name[] = {
	[DC_OFF] = "OFF", [DC_WAIT] = "WAIT", [DC_BULK] = "BULK",
	[DC_TAPER] = "TAPER", [DC_FAULT] = "FAULT", [DC_LOCKOUT] = "LOCKOUT",
	[DC_DISABLED] = "DISABLED", [DC_STOPPED] = "STOPPED",
};

struct dc_in {
	bool tcpm_ok, mt_ok, vbat_ok, temp_ok, st_ok, lim_ok;
	int tcpm_online, tcpm_ua, tcpm_uv;
	int mt_aicr_ua, mt_ichg_ua;
	int vbat_uv, temp_mc;
	int sgm_ichg_ua, sgm_vreg_uv, sgm_iindpm_ua;
	struct rp4pro_sgm41513_status st;
};

struct rp4pro_dualchg {
	struct device *dev;
	struct rp4pro_sgm41513 *sgm;
	struct power_supply *sgm_psy;
	struct fwnode_handle *tcpm_node, *mt_node;
	struct delayed_work work;
	struct mutex lock;	/* everything below */
	struct notifier_block psy_nb, pm_nb, reboot_nb;
	struct ratelimit_state rl;
	enum dc_state state;
	const char *reason;
	unsigned long since, retry_at;
	unsigned long fault_t[DC_FAULT_MAX];
	unsigned int fault_idx, faults, faults_total;
	unsigned int handover_polls, therm_polls;
	unsigned int kicks, transitions, polls;
	bool temp_out, safe_pending, suspended, stopped;
	u8 reg09;
	struct dc_in in;
};

static bool dc_enable = true;
static struct rp4pro_dualchg *dc_global;	/* one instance (param hook) */

/* ---- logging */

#define dc_log(dc, fmt, ...)						\
	do {								\
		if (__ratelimit(&(dc)->rl))				\
			dev_info((dc)->dev, "rp4pro-dualchg: " fmt "\n", ##__VA_ARGS__); \
	} while (0)

static void dc_set(struct rp4pro_dualchg *dc, enum dc_state to, const char *why)
{
	struct dc_in *in = &dc->in;

	/* a new reason is logged in WAIT and FAULT only (OFF stays quiet) */
	if (dc->state == to && (dc->reason == why || to == DC_OFF))
		return;
	if (dc->state != to) {
		dc->transitions++;
		dc->since = jiffies;
	}
	dc_log(dc, "%s -> %s (%s) vbat %d uV temp %d mC source %d/%d uA/%d uV mt6360 aicr %d ichg %d uA sgm reg01 %02x reg08 %02x reg09 %02x",
	       dc_state_name[dc->state], dc_state_name[to], why,
	       in->vbat_ok ? in->vbat_uv : -1, in->temp_ok ? in->temp_mc : -1,
	       in->tcpm_ok ? in->tcpm_online : -1, in->tcpm_ua, in->tcpm_uv,
	       in->mt_ok ? in->mt_aicr_ua : -1, in->mt_ichg_ua,
	       in->st.reg01, in->st.reg08, dc->reg09);
	dc->state = to;
	dc->reason = why;
}

/* ---- inputs (all read every poll; nothing is cached across polls) */

static int dc_psy_int(struct power_supply *psy, enum power_supply_property p,
		      int *v)
{
	union power_supply_propval val = {};
	int ret = power_supply_get_property(psy, p, &val);

	if (!ret)
		*v = val.intval;
	return ret;
}

static void dc_read(struct rp4pro_dualchg *dc)
{
	struct dc_in *in = &dc->in;
	struct thermal_zone_device *tz;
	struct power_supply *psy;

	memset(in, 0, sizeof(*in));

	psy = power_supply_get_by_reference(dev_fwnode(dc->dev), "retroid,tcpm-psy");
	if (!IS_ERR_OR_NULL(psy)) {
		in->tcpm_ok = !dc_psy_int(psy, POWER_SUPPLY_PROP_ONLINE, &in->tcpm_online) &&
			      !dc_psy_int(psy, POWER_SUPPLY_PROP_CURRENT_MAX, &in->tcpm_ua) &&
			      !dc_psy_int(psy, POWER_SUPPLY_PROP_VOLTAGE_MAX, &in->tcpm_uv);
		power_supply_put(psy);
	}

	psy = power_supply_get_by_reference(dev_fwnode(dc->dev), "retroid,charger");
	if (!IS_ERR_OR_NULL(psy)) {
		in->mt_ok = !dc_psy_int(psy, POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT, &in->mt_aicr_ua) &&
			    !dc_psy_int(psy, POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT, &in->mt_ichg_ua);
		power_supply_put(psy);
	}

	psy = power_supply_get_by_name("battery");
	if (psy) {
		in->vbat_ok = psy->desc->type == POWER_SUPPLY_TYPE_BATTERY &&
			      !dc_psy_int(psy, POWER_SUPPLY_PROP_VOLTAGE_NOW, &in->vbat_uv) &&
			      in->vbat_uv > 0;
		power_supply_put(psy);
	}

	tz = thermal_zone_get_zone_by_name("board-thermal");
	in->temp_ok = !IS_ERR_OR_NULL(tz) && !thermal_zone_get_temp(tz, &in->temp_mc);

	in->st_ok = !rp4pro_sgm41513_get_status(dc->sgm, &in->st);
	in->lim_ok = !dc_psy_int(dc->sgm_psy, POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT, &in->sgm_ichg_ua) &&
		     !dc_psy_int(dc->sgm_psy, POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE, &in->sgm_vreg_uv) &&
		     !dc_psy_int(dc->sgm_psy, POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT, &in->sgm_iindpm_ua);
}

static bool dc_source_present(struct dc_in *in)
{
	return (in->tcpm_ok && in->tcpm_online > 0) || (in->st_ok && in->st.vbus_good);
}

static const char dc_vbat_high[] = "vbat_high";

/*
 * NULL if BULK may run (start = true: may start), else the reason.  Called
 * once per poll: it updates the temperature hysteresis.
 */
static const char *dc_block(struct rp4pro_dualchg *dc, bool start)
{
	struct dc_in *in = &dc->in;
	int budget, mt_aicr, lo, hi;

	if (!READ_ONCE(dc_enable))
		return "disabled";
	if (dc->suspended)
		return "suspend";
	if (!in->tcpm_ok)
		return "no_tcpm";
	if (in->tcpm_online != DC_TCPM_FIXED_ONLINE)
		return in->tcpm_online ? "not_fixed_pdo" : "no_source";
	if (in->tcpm_uv < DC_VBUS_MIN_UV || in->tcpm_uv > DC_VBUS_MAX_UV)
		return "not_5v";
	if (!in->mt_ok)
		return "no_mt6360";
	budget = min(in->tcpm_ua, DC_INPUT_TOTAL_UA);
	mt_aicr = max(in->mt_aicr_ua, min(in->tcpm_ua, DC_MT_AICR_CAP_UA));
	if (budget - mt_aicr < DC_SGM_IINDPM_UA)
		return "no_budget";
	if (in->mt_ichg_ua < 0 || in->mt_ichg_ua + DC_SGM_ICHG_UA > DC_ICHG_TOTAL_UA)
		return "ichg_total";
	if (!in->vbat_ok)
		return "no_vbat";
	if (in->vbat_uv < DC_VBAT_MIN_UV)
		return "vbat_low";
	if (!in->temp_ok)
		return "no_temp";
	lo = DC_TEMP_MIN_MC + (dc->temp_out ? DC_TEMP_HYST_MC : 0);
	hi = DC_TEMP_MAX_MC - (dc->temp_out ? DC_TEMP_HYST_MC : 0);
	dc->temp_out = in->temp_mc < lo || in->temp_mc > hi;
	if (dc->temp_out)
		return "temp";
	if (!in->st_ok || !in->st.vbus_good || !in->st.power_good)
		return "sgm_no_vbus";
	if (start && in->vbat_uv >= DC_VBAT_ENTER_UV)
		return dc_vbat_high;
	return NULL;
}

/* ---- SGM on / off */

/* the probe's safe state, then the safety timer off; 0 = verified off */
static int dc_sgm_off(struct rp4pro_dualchg *dc)
{
	struct rp4pro_sgm41513_status st;
	int ret;

	ret = rp4pro_sgm41513_make_safe(dc->sgm);
	if (!ret)
		ret = rp4pro_sgm41513_set_safety_timer(dc->sgm, false);
	if (!ret)
		ret = rp4pro_sgm41513_get_status(dc->sgm, &st);
	if (!ret && st.charge_enabled)
		ret = -EIO;
	dc->safe_pending = ret != 0;
	if (ret)
		dev_crit(dc->dev, "rp4pro-dualchg: SGM41513 not verified off (%d), retried every poll\n", ret);
	return ret;
}

static const char *dc_sgm_on(struct rp4pro_dualchg *dc)
{
	struct rp4pro_sgm41513_status st;
	int ichg, vreg, iindpm;

	/* input limit first, all while CHG_CONFIG is 0 */
	if (rp4pro_sgm41513_set_iindpm(dc->sgm, DC_SGM_IINDPM_UA) < 0)
		return "start_iindpm";
	if (rp4pro_sgm41513_set_ichg(dc->sgm, DC_SGM_ICHG_UA) < 0)
		return "start_ichg";
	if (rp4pro_sgm41513_set_vreg(dc->sgm, DC_SGM_VREG_UV) < 0)
		return "start_vreg";
	if (rp4pro_sgm41513_set_safety_timer(dc->sgm, true))
		return "start_timer";
	if (rp4pro_sgm41513_set_watchdog(dc->sgm, DC_SGM_WD_S))
		return "start_watchdog";
	if (rp4pro_sgm41513_kick_watchdog(dc->sgm))
		return "start_kick";
	if (rp4pro_sgm41513_enable_charging(dc->sgm))
		return "start_enable";
	if (rp4pro_sgm41513_get_status(dc->sgm, &st) || !st.charge_enabled)
		return "start_not_on";
	if (dc_psy_int(dc->sgm_psy, POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT, &ichg) ||
	    dc_psy_int(dc->sgm_psy, POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE, &vreg) ||
	    dc_psy_int(dc->sgm_psy, POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT, &iindpm) ||
	    ichg > DC_SGM_ICHG_UA || vreg > DC_SGM_VREG_UV || iindpm > DC_SGM_IINDPM_UA)
		return "start_readback";
	return NULL;
}

/* ---- transitions */

static void dc_leave(struct rp4pro_dualchg *dc, enum dc_state to, const char *why)
{
	dc_sgm_off(dc);
	dc->handover_polls = dc->therm_polls = 0;
	dc_set(dc, to, why);
}

static void dc_fault(struct rp4pro_dualchg *dc, const char *why)
{
	unsigned long now = jiffies, oldest;

	dc_sgm_off(dc);
	dc->handover_polls = dc->therm_polls = 0;
	dc->faults_total++;
	if (dc->state == DC_LOCKOUT || dc->state == DC_DISABLED) {
		/* stays: lockout ends at unplug, disabled at enable=Y */
		dc_log(dc, "%s: SGM switched off again (%s)", dc_state_name[dc->state], why);
		return;
	}
	/* ring of the last DC_FAULT_MAX fault times; the slot written next is the oldest */
	dc->fault_t[dc->fault_idx] = now;
	dc->fault_idx = (dc->fault_idx + 1) % DC_FAULT_MAX;
	oldest = dc->fault_t[dc->fault_idx];
	if (dc->faults < DC_FAULT_MAX)
		dc->faults++;
	if (dc->faults >= DC_FAULT_MAX &&
	    time_before_eq(now, oldest + msecs_to_jiffies(DC_FAULT_WINDOW_MS))) {
		dc_set(dc, DC_LOCKOUT, why);
		return;
	}
	dc->retry_at = now + msecs_to_jiffies(DC_FAULT_RETRY_MS);
	dc_set(dc, DC_FAULT, why);
}

static void dc_start(struct rp4pro_dualchg *dc)
{
	const char *err = dc_sgm_on(dc);

	if (err) {
		dc_fault(dc, err);
		return;
	}
	dc->handover_polls = dc->therm_polls = 0;
	dc_set(dc, DC_BULK, "ok");
}

/* one poll in BULK: kick first, then every check */
static void dc_step_bulk(struct rp4pro_dualchg *dc)
{
	struct dc_in *in = &dc->in;
	const char *why;
	u8 ntc;

	if (rp4pro_sgm41513_kick_watchdog(dc->sgm)) {
		dc_read(dc);
		dc_fault(dc, "kick");
		return;
	}
	dc->kicks++;
	dc_read(dc);
	if (!in->st_ok) {
		dc_fault(dc, "status_read");
		return;
	}
	if (!dc_source_present(in) || !in->st.vbus_good) {
		dc_leave(dc, dc_source_present(in) ? DC_WAIT : DC_OFF, "unplug");
		return;
	}
	if (rp4pro_sgm41513_read_faults(dc->sgm, &dc->reg09)) {
		dc_fault(dc, "reg09_read");
		return;
	}
	ntc = dc->reg09 & DC_R09_NTC_FAULT;
	if (dc->reg09 & DC_R09_WD_FAULT)
		why = "sgm_watchdog_expired";
	else if (dc->reg09 & DC_R09_CHRG_FAULT)
		why = "sgm_charge_fault";
	else if (dc->reg09 & DC_R09_BAT_FAULT)
		why = "sgm_battery_ovp";
	else if (dc->reg09 & DC_R09_BOOST_FAULT)
		why = "sgm_boost_fault";
	else if (ntc == DC_R09_NTC_COLD || ntc == DC_R09_NTC_HOT)
		why = "sgm_ntc";
	else if (!in->st.charge_enabled)
		why = "sgm_disabled";
	else if (!in->lim_ok || in->sgm_ichg_ua > DC_SGM_ICHG_UA ||
		 in->sgm_vreg_uv > DC_SGM_VREG_UV ||
		 in->sgm_iindpm_ua > DC_SGM_IINDPM_UA)
		why = "sgm_limits";
	else if (in->st.thermal_regulation &&
		 ++dc->therm_polls >= DC_THERM_REG_POLLS)
		why = "sgm_thermal_regulation";
	else
		why = NULL;
	if (why) {
		dc_fault(dc, why);
		return;
	}
	if (!in->st.thermal_regulation)
		dc->therm_polls = 0;

	why = dc_block(dc, false);
	if (why) {
		dc_leave(dc, READ_ONCE(dc_enable) ? DC_WAIT : DC_DISABLED, why);
		return;
	}
	if (in->st.chrg_stat == 3) {
		dc_leave(dc, DC_TAPER, "sgm_done");
		return;
	}
	if (in->vbat_uv >= DC_VBAT_HANDOVER_NOW_UV) {
		dc_leave(dc, DC_TAPER, "handover_now");
		return;
	}
	if (in->vbat_uv >= DC_VBAT_HANDOVER_UV) {
		if (++dc->handover_polls >= DC_HANDOVER_POLLS) {
			dc_leave(dc, DC_TAPER, "handover");
			return;
		}
	} else {
		dc->handover_polls = 0;
	}
}

/* one poll outside BULK */
static void dc_step_idle(struct rp4pro_dualchg *dc)
{
	struct dc_in *in = &dc->in;
	unsigned long now = jiffies;
	bool present;
	const char *why;

	dc_read(dc);
	/* the SGM must be off here: an expired watchdog or anyone else */
	if (dc->safe_pending || !in->st_ok || in->st.charge_enabled) {
		bool was_on = in->st_ok && in->st.charge_enabled;

		if (dc_sgm_off(dc) || was_on) {
			dc_fault(dc, was_on ? "sgm_on_outside_bulk" : "sgm_unverified");
			return;
		}
		if (!in->st_ok)
			dc->in.st_ok = !rp4pro_sgm41513_get_status(dc->sgm, &in->st);
	}
	present = dc_source_present(in);

	switch (dc->state) {
	case DC_DISABLED:
		if (READ_ONCE(dc_enable))
			dc_set(dc, present ? DC_WAIT : DC_OFF, "enabled");
		return;
	case DC_LOCKOUT:	/* until unplug */
		if (present)
			return;
		break;
	case DC_FAULT:		/* until the retry time or unplug */
		if (present && time_before(now, dc->retry_at))
			return;
		break;
	default:
		break;
	}
	if (!READ_ONCE(dc_enable)) {
		dc_set(dc, DC_DISABLED, "disabled");
		return;
	}
	if (!present) {		/* unplug ends FAULT / LOCKOUT and the fault count */
		dc->faults = 0;
		dc->temp_out = false;
		dc_set(dc, DC_OFF, "no_source");
		return;
	}
	if (dc->state == DC_OFF) {
		/* first look after a plug: REG09 holds the history, log it */
		if (!rp4pro_sgm41513_read_faults(dc->sgm, &dc->reg09))
			dc_log(dc, "source attached, SGM REG09 history 0x%02x", dc->reg09);
	}
	why = dc_block(dc, true);
	/* TAPER: until the battery is below 4.00 V and for 5 min at least */
	if (dc->state == DC_TAPER &&
	    (why == dc_vbat_high ||
	     (!why && time_before(now, dc->since + msecs_to_jiffies(DC_TAPER_MIN_MS)))))
		return;
	if (why)
		dc_set(dc, DC_WAIT, why);
	else
		dc_start(dc);
}

static void dc_work(struct work_struct *work)
{
	struct rp4pro_dualchg *dc = container_of(to_delayed_work(work),
						 struct rp4pro_dualchg, work);

	mutex_lock(&dc->lock);
	if (dc->stopped || dc->suspended) {
		mutex_unlock(&dc->lock);
		return;
	}
	dc->polls++;
	if (dc->state == DC_BULK)
		dc_step_bulk(dc);
	else
		dc_step_idle(dc);
	queue_delayed_work(system_wq, &dc->work, msecs_to_jiffies(DC_POLL_MS));
	mutex_unlock(&dc->lock);
}

static void dc_kick_work(struct rp4pro_dualchg *dc)
{
	if (!READ_ONCE(dc->stopped) && !READ_ONCE(dc->suspended))
		mod_delayed_work(system_wq, &dc->work, 0);
}

/* switch the SGM off and stop polling for good (shutdown, reboot, remove) */
static void dc_stop(struct rp4pro_dualchg *dc, const char *why)
{
	mutex_lock(&dc->lock);
	if (!dc->stopped) {
		WRITE_ONCE(dc->stopped, true);
		dc_leave(dc, DC_STOPPED, why);
	}
	mutex_unlock(&dc->lock);
	cancel_delayed_work_sync(&dc->work);
}

/* ---- notifiers */

static int dc_psy_notifier(struct notifier_block *nb, unsigned long event, void *data)
{
	struct rp4pro_dualchg *dc = container_of(nb, struct rp4pro_dualchg, psy_nb);
	struct power_supply *psy = data;
	struct fwnode_handle *fw;

	if (event != PSY_EVENT_PROP_CHANGED || !psy->dev.parent)
		return NOTIFY_OK;
	fw = dev_fwnode(psy->dev.parent);
	if (fw && (fw == dc->tcpm_node || fw == dc->mt_node))
		dc_kick_work(dc);
	return NOTIFY_OK;
}

static void dc_suspend_enter(struct rp4pro_dualchg *dc)
{
	mutex_lock(&dc->lock);
	WRITE_ONCE(dc->suspended, true);
	if (!dc->stopped && dc->state == DC_BULK)
		dc_leave(dc, DC_WAIT, "suspend");
	mutex_unlock(&dc->lock);
	cancel_delayed_work_sync(&dc->work);
}

static void dc_suspend_exit(struct rp4pro_dualchg *dc)
{
	mutex_lock(&dc->lock);
	WRITE_ONCE(dc->suspended, false);
	mutex_unlock(&dc->lock);
	dc_kick_work(dc);
}

static int dc_pm_notifier(struct notifier_block *nb, unsigned long event, void *unused)
{
	struct rp4pro_dualchg *dc = container_of(nb, struct rp4pro_dualchg, pm_nb);

	switch (event) {
	case PM_SUSPEND_PREPARE:
	case PM_HIBERNATION_PREPARE:
	case PM_RESTORE_PREPARE:
		dc_suspend_enter(dc);
		break;
	case PM_POST_SUSPEND:
	case PM_POST_HIBERNATION:
	case PM_POST_RESTORE:
		dc_suspend_exit(dc);
		break;
	}
	return NOTIFY_OK;
}

static int dc_reboot_notifier(struct notifier_block *nb, unsigned long event, void *unused)
{
	dc_stop(container_of(nb, struct rp4pro_dualchg, reboot_nb), "reboot");
	return NOTIFY_DONE;
}

/* second line behind the PM notifier: never in BULK across a system sleep */
static int dc_pm_suspend(struct device *dev)
{
	struct rp4pro_dualchg *dc = dev_get_drvdata(dev);

	dc_suspend_enter(dc);
	return 0;
}

static int dc_pm_resume(struct device *dev)
{
	dc_suspend_exit(dev_get_drvdata(dev));
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(dc_pm_ops, dc_pm_suspend, dc_pm_resume);

/* ---- enable parameter (N: SGM off now and kept off) */

static int dc_enable_set(const char *val, const struct kernel_param *kp)
{
	int ret = param_set_bool(val, kp);

	if (!ret && dc_global)
		dc_kick_work(dc_global);
	return ret;
}

static const struct kernel_param_ops dc_enable_ops = {
	.set = dc_enable_set,
	.get = param_get_bool,
};
module_param_cb(enable, &dc_enable_ops, &dc_enable, 0644);
MODULE_PARM_DESC(enable, "Let the SGM41513 charge in the bulk phase (default Y); N switches it off");

/* ---- read-only state, one line */

static ssize_t state_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct rp4pro_dualchg *dc = dev_get_drvdata(dev);
	struct dc_in *in = &dc->in;
	ssize_t n;

	mutex_lock(&dc->lock);
	n = sysfs_emit(buf, "state=%s reason=%s for_s=%u enable=%d vbat_uv=%d temp_mc=%d tcpm_online=%d tcpm_ua=%d tcpm_uv=%d mt_aicr_ua=%d mt_ichg_ua=%d sgm_en=%d sgm_stat=%u sgm_pg=%d sgm_vbus=%d sgm_therm=%d sgm_ichg_ua=%d sgm_vreg_uv=%d sgm_iindpm_ua=%d reg01=%02x reg08=%02x reg09=%02x kicks=%u polls=%u transitions=%u faults=%u faults_total=%u safe_pending=%d\n",
		       dc_state_name[dc->state], dc->reason,
		       jiffies_to_msecs(jiffies - dc->since) / 1000, READ_ONCE(dc_enable),
		       in->vbat_ok ? in->vbat_uv : -1, in->temp_ok ? in->temp_mc : -1,
		       in->tcpm_ok ? in->tcpm_online : -1, in->tcpm_ua, in->tcpm_uv,
		       in->mt_ok ? in->mt_aicr_ua : -1, in->mt_ok ? in->mt_ichg_ua : -1,
		       in->st_ok ? in->st.charge_enabled : -1, in->st.chrg_stat,
		       in->st.power_good, in->st.vbus_good, in->st.thermal_regulation,
		       in->lim_ok ? in->sgm_ichg_ua : -1, in->lim_ok ? in->sgm_vreg_uv : -1,
		       in->lim_ok ? in->sgm_iindpm_ua : -1,
		       in->st.reg01, in->st.reg08, dc->reg09, dc->kicks, dc->polls,
		       dc->transitions, dc->faults, dc->faults_total, dc->safe_pending);
	mutex_unlock(&dc->lock);
	return n;
}
static DEVICE_ATTR_RO(state);

static struct attribute *dc_attrs[] = {
	&dev_attr_state.attr,
	NULL,
};
ATTRIBUTE_GROUPS(dc);

/* ---- probe / remove / shutdown */

static void dc_put_sgm(void *data)
{
	rp4pro_sgm41513_put(data);
}

static void dc_put_psy(void *data)
{
	power_supply_put(data);
}

static void dc_put_fwnode(void *data)
{
	fwnode_handle_put(data);
}

static void dc_unreg_psy_nb(void *data)
{
	power_supply_unreg_notifier(data);
}

static void dc_unreg_pm_nb(void *data)
{
	unregister_pm_notifier(data);
}

static void dc_unreg_reboot_nb(void *data)
{
	unregister_reboot_notifier(data);
}

/* last devm action to run: polling stopped, SGM off (probe errors too) */
static void dc_teardown(void *data)
{
	struct rp4pro_dualchg *dc = data;

	dc_stop(dc, "remove");
	dc_global = NULL;
}

static int dc_ref(struct device *dev, const char *prop, struct fwnode_handle **out)
{
	struct fwnode_handle *fw = fwnode_find_reference(dev_fwnode(dev), prop, 0);

	if (IS_ERR(fw))
		return dev_err_probe(dev, -ENODEV, "rp4pro-dualchg: no %s\n", prop);
	*out = fw;
	return devm_add_action_or_reset(dev, dc_put_fwnode, fw);
}

static int rp4pro_dualchg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct rp4pro_dualchg *dc;
	struct device_node *np;
	int ret;

	if (dc_global)
		return -EBUSY;
	dc = devm_kzalloc(dev, sizeof(*dc), GFP_KERNEL);
	if (!dc)
		return -ENOMEM;
	dc->dev = dev;
	mutex_init(&dc->lock);
	INIT_DELAYED_WORK(&dc->work, dc_work);
	ratelimit_state_init(&dc->rl, 60 * HZ, 30);
	dc->state = DC_OFF;
	dc->reason = "probe";
	dc->since = jiffies;

	np = of_parse_phandle(dev->of_node, "retroid,sgm41513", 0);
	if (!np)
		return dev_err_probe(dev, -ENODEV, "rp4pro-dualchg: no retroid,sgm41513\n");
	dc->sgm = rp4pro_sgm41513_get(np);
	of_node_put(np);
	if (IS_ERR(dc->sgm))	/* not probed (yet): the SGM stays as its driver left it */
		return PTR_ERR(dc->sgm);
	ret = devm_add_action_or_reset(dev, dc_put_sgm, dc->sgm);
	if (ret)
		return ret;
	dc->sgm_psy = power_supply_get_by_reference(dev_fwnode(dev), "retroid,sgm41513");
	if (IS_ERR_OR_NULL(dc->sgm_psy))
		return -EPROBE_DEFER;
	ret = devm_add_action_or_reset(dev, dc_put_psy, dc->sgm_psy);
	if (ret)
		return ret;
	ret = dc_ref(dev, "retroid,tcpm-psy", &dc->tcpm_node);
	if (!ret)
		ret = dc_ref(dev, "retroid,charger", &dc->mt_node);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, dc);
	dc_global = dc;
	ret = devm_add_action_or_reset(dev, dc_teardown, dc);
	if (ret)
		return ret;

	dc->psy_nb.notifier_call = dc_psy_notifier;
	ret = power_supply_reg_notifier(&dc->psy_nb);
	if (!ret)
		ret = devm_add_action_or_reset(dev, dc_unreg_psy_nb, &dc->psy_nb);
	if (ret)
		return ret;
	dc->pm_nb.notifier_call = dc_pm_notifier;
	ret = register_pm_notifier(&dc->pm_nb);
	if (!ret)
		ret = devm_add_action_or_reset(dev, dc_unreg_pm_nb, &dc->pm_nb);
	if (ret)
		return ret;
	dc->reboot_nb.notifier_call = dc_reboot_notifier;
	ret = register_reboot_notifier(&dc->reboot_nb);
	if (!ret)
		ret = devm_add_action_or_reset(dev, dc_unreg_reboot_nb, &dc->reboot_nb);
	if (ret)
		return ret;

	mutex_lock(&dc->lock);
	ret = dc_sgm_off(dc);	/* already the SGM probe's state: verifies it */
	mutex_unlock(&dc->lock);
	dev_info(dev, "rp4pro-dualchg: SGM41513 in bulk only: ICHG <= %d uA, IINDPM %d uA, VREG %d uV, watchdog %d s; input <= min(source, %d uA) with the MT6360, charge <= %d uA; start < %d uV, handover >= %d uV; board %d..%d mC; SGM %s\n",
		 DC_SGM_ICHG_UA, DC_SGM_IINDPM_UA, DC_SGM_VREG_UV, DC_SGM_WD_S,
		 DC_INPUT_TOTAL_UA, DC_ICHG_TOTAL_UA, DC_VBAT_ENTER_UV, DC_VBAT_HANDOVER_UV,
		 DC_TEMP_MIN_MC, DC_TEMP_MAX_MC, ret ? "NOT verified off" : "off");
	queue_delayed_work(system_wq, &dc->work, 0);
	return 0;
}

static void rp4pro_dualchg_shutdown(struct platform_device *pdev)
{
	struct rp4pro_dualchg *dc = platform_get_drvdata(pdev);

	if (dc)
		dc_stop(dc, "shutdown");
}

static void rp4pro_dualchg_remove(struct platform_device *pdev)
{
	rp4pro_dualchg_shutdown(pdev);	/* the devm teardown repeats it */
}

static const struct of_device_id rp4pro_dualchg_of_match[] = {
	{ .compatible = "retroid,rp4pro-dualchg" },
	{ }
};
MODULE_DEVICE_TABLE(of, rp4pro_dualchg_of_match);

static struct platform_driver rp4pro_dualchg_driver = {
	.driver = {
		.name = "rp4pro-dualchg",
		.of_match_table = rp4pro_dualchg_of_match,
		.dev_groups = dc_groups,
		.pm = pm_sleep_ptr(&dc_pm_ops),
		.suppress_bind_attrs = true,
	},
	.probe = rp4pro_dualchg_probe,
	.remove = rp4pro_dualchg_remove,
	.shutdown = rp4pro_dualchg_shutdown,
};
module_platform_driver(rp4pro_dualchg_driver);

MODULE_DESCRIPTION("Retroid Pocket 4 Pro: dual-charger coordinator (SGM41513 bulk below stock's values, MT6360 untouched)");
MODULE_LICENSE("GPL");
