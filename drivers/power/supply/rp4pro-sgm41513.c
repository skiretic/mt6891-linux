// SPDX-License-Identifier: GPL-2.0
/*
 * Retroid Pocket 4 Pro: driver for the second charger, an SGM41513 on i2c3
 * 0x1a (rp4pro local).
 *
 * The handheld has two chargers.  The MT6360 is charged by mainline (CV
 * 4.35 V).  The SGM41513 next to it is managed on stock by a vendor
 * dual-charger algorithm that programs it to 4.40 V and switches it off
 * near full.  Under mainline nothing managed it: it kept stock's last
 * settings (watchdog off, so they survive reboots while the battery stays
 * connected) and was seen FAST CHARGING toward 4.40 V with nobody to stop
 * it; the battery is rated 4.35 V (research/charging.md, LOG 2026-12-05
 * 12:14).  After a power-on reset it would charge at 1.98 A to 4.208 V
 * with a 160 s watchdog.
 *
 * Probe puts the chip into one fixed safe state, exactly as image 30 did,
 * in this order, every other bit written back as read:
 *   REG05 WATCHDOG = 00 (off): an expired watchdog returns the chip to its
 *         power-on defaults, which include CHG_CONFIG = 1.  Nobody kicks it,
 *         so it must be off for the next write to persist.
 *   REG01 CHG_CONFIG = 0: charging disabled by register.  The MT6360 does
 *         all charging.
 *   REG04 VREG = code 11 = 4208 mV (the chip's power-on default): should
 *         charging ever be re-enabled by hand, it stops below 4.35 V.
 * .shutdown and .remove write the same state again (nothing if it holds).
 *
 * On top of image 30 (research/dual-charging-design.md s2 piece 1):
 * - regmap (no cache: every read goes to the chip), writes allowed only to
 *   REG00/01/02/04/05 (never REG0B REG_RST), REG09 / REG0E precious;
 * - the datasheet's nonlinear ICHG / ITERM / IPRECHG tables and the VREG
 *   table (code 15 = 4350 mV);
 * - a power_supply "sgm41513-charger", read-only: status, charge_type,
 *   online, constant_charge_current(_max), constant_charge_voltage(_max),
 *   input_current_limit, charge_term_current, precharge_current, decoded
 *   from the registers on every read;
 * - an exported in-kernel setter API (include/linux/power/rp4pro-sgm41513.h)
 *   for the future coordinator; nothing calls it yet;
 * - hard caps here, not in DT: VREG <= 4350 mV, ICHG <= 1500 mA, IINDPM <=
 *   1500 mA; OTG is never set; charging can only be enabled with the
 *   watchdog running and the limits read back within the caps.
 * REG09 and REG0E are clear-on-read (fault history): probe and sysfs never
 * read them, so the history stays for a read-only check from userspace;
 * only rp4pro_sgm41513_read_faults() does.  The part number (REG0B PN,
 * bits 6:3) must be SGM41513 (0000) or SGM41513A/D (0001); any other part
 * is left untouched and reported.  Datasheet: SG Micro SGM41513/A/D, Rev.
 * Sept 2022, register map p.37-48.  No IRQ (GPIO5) and no nCE (GPIO127):
 * their board wiring is not known.
 *
 * The writes hold while the chip has power (the battery is connected), so
 * the state survives reboots, s2idle and cable changes; every boot of this
 * kernel writes it again.
 */

#include <linux/bitfield.h>
#include <linux/err.h>
#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/power/rp4pro-sgm41513.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>

#define SGM_REG00		0x00
#define SGM_IINDPM_MASK		GENMASK(4, 0)
#define SGM_REG01		0x01
#define SGM_WD_RST		BIT(6)
#define SGM_OTG_CONFIG		BIT(5)
#define SGM_CHG_CONFIG		BIT(4)
#define SGM_REG02		0x02
#define SGM_ICHG_MASK		GENMASK(5, 0)
#define SGM_REG03		0x03
#define SGM_IPRECHG_MASK	GENMASK(7, 4)
#define SGM_ITERM_MASK		GENMASK(3, 0)
#define SGM_REG04		0x04
#define SGM_VREG_MASK		GENMASK(7, 3)
#define SGM_VREG_CODE_4208MV	11	/* 3856 + 32 * 11 mV, power-on default */
#define SGM_REG05		0x05
#define SGM_WATCHDOG_MASK	GENMASK(5, 4)
#define SGM_EN_TIMER		BIT(3)
#define SGM_CHG_TIMER		BIT(2)
#define SGM_REG08		0x08
#define SGM_CHRG_STAT_MASK	GENMASK(4, 3)
#define SGM_PG_STAT		BIT(2)
#define SGM_THERM_STAT		BIT(1)
#define SGM_REG09		0x09
#define SGM_REG0A		0x0a
#define SGM_VBUS_GD		BIT(7)
#define SGM_REG0B		0x0b
#define SGM_PN_MASK		GENMASK(6, 3)
#define SGM_REG0D		0x0d
#define SGM_ITERM_AS_TABLE	BIT(0)
#define SGM_REG0E		0x0e
#define SGM_REG0F		0x0f
#define SGM_VREG_FT_MASK	GENMASK(7, 6)

/* hard caps (stock's own chg2 run-time values; VREG = the cell's 4.35 V) */
#define SGM_VREG_CAP_UV		4350000
#define SGM_ICHG_CAP_UA		1500000
#define SGM_IINDPM_CAP_UA	1500000

/* REG02 ICHG, mA, codes 0..63 (datasheet: 0-7 5n; 8-15 40 + 10(n-8);
 * 16-23 130 + 20(n-16); 24-31 300 + 30(n-24); 32-47 540 + 60(n-32);
 * 48-60 1500 + 120(n-48); 61-63 3000) */
static const u16 sgm_ichg_ma[64] = {
	   0,    5,   10,   15,   20,   25,   30,   35,
	  40,   50,   60,   70,   80,   90,  100,  110,
	 130,  150,  170,  190,  210,  230,  250,  270,
	 300,  330,  360,  390,  420,  450,  480,  510,
	 540,  600,  660,  720,  780,  840,  900,  960,
	1020, 1080, 1140, 1200, 1260, 1320, 1380, 1440,
	1500, 1620, 1740, 1860, 1980, 2100, 2220, 2340,
	2460, 2580, 2700, 2820, 2940, 3000, 3000, 3000,
};

/* REG03 IPRECHG (7:4) and ITERM (3:0), mA, codes 0..15 */
static const u16 sgm_iterm_ma[16] = {
	5, 10, 15, 20, 30, 40, 50, 60, 80, 100, 120, 140, 160, 180, 200, 240,
};

/* REG04 VREG, mV, codes 0..31 (3856 + 32n; n = 15: 4350; n > 24: 4624) */
static const u16 sgm_vreg_mv[32] = {
	3856, 3888, 3920, 3952, 3984, 4016, 4048, 4080,
	4112, 4144, 4176, 4208, 4240, 4272, 4304, 4350,
	4368, 4400, 4432, 4464, 4496, 4528, 4560, 4592,
	4624, 4624, 4624, 4624, 4624, 4624, 4624, 4624,
};

/* REG0F VREG_FT (7:6): none, +8, -8, -16 mV */
static const s8 sgm_vreg_ft_mv[4] = { 0, 8, -8, -16 };

/* REG05 WATCHDOG (5:4), s */
static const u16 sgm_wd_s[4] = { 0, 40, 80, 160 };

struct rp4pro_sgm41513 {
	struct i2c_client *client;
	struct regmap *regmap;
	struct power_supply *psy;
	struct mutex lock;	/* read-modify-write sequences */
	unsigned int pn;
};

/* registers logged; REG09 / REG0E (clear on read) left out on purpose */
static const u8 sgm_log_regs[] = { 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06,
				   0x07, 0x08, 0x0a, 0x0b };

static bool sgm_writeable_reg(struct device *dev, unsigned int reg)
{
	return reg == SGM_REG00 || reg == SGM_REG01 || reg == SGM_REG02 ||
	       reg == SGM_REG04 || reg == SGM_REG05;
}

static bool sgm_readable_reg(struct device *dev, unsigned int reg)
{
	return reg <= SGM_REG0F;
}

static bool sgm_precious_reg(struct device *dev, unsigned int reg)
{
	return reg == SGM_REG09 || reg == SGM_REG0E;
}

static const struct regmap_config sgm_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = SGM_REG0F,
	.writeable_reg = sgm_writeable_reg,
	.readable_reg = sgm_readable_reg,
	.precious_reg = sgm_precious_reg,
	.cache_type = REGCACHE_NONE,
};

static int sgm_read(struct rp4pro_sgm41513 *sgm, u8 reg, u8 *val)
{
	unsigned int v;
	int ret = regmap_read(sgm->regmap, reg, &v);

	if (ret < 0)
		return ret;
	*val = v;
	return 0;
}

static int sgm_update(struct rp4pro_sgm41513 *sgm, u8 reg, u8 mask, u8 bits)
{
	u8 old, new;
	int ret;

	ret = sgm_read(sgm, reg, &old);
	if (ret)
		return ret;
	new = (old & ~mask) | (bits & mask);
	if (new == old)
		return 0;
	return regmap_write(sgm->regmap, reg, new);
}

static void sgm_log(struct rp4pro_sgm41513 *sgm, const char *when)
{
	struct i2c_client *c = sgm->client;
	char buf[96];
	int i, n = 0;
	u8 v;

	for (i = 0; i < ARRAY_SIZE(sgm_log_regs); i++) {
		if (sgm_read(sgm, sgm_log_regs[i], &v))
			n += scnprintf(buf + n, sizeof(buf) - n, " %02x=??",
				       sgm_log_regs[i]);
		else
			n += scnprintf(buf + n, sizeof(buf) - n, " %02x=%02x",
				       sgm_log_regs[i], v);
	}
	dev_info(&c->dev, "rp4pro-sgm41513 %s:%s\n", when, buf);
}

/* image 30's safe state, image 30's order */
static int sgm_make_safe(struct rp4pro_sgm41513 *sgm)
{
	int ret;

	ret = sgm_update(sgm, SGM_REG05, SGM_WATCHDOG_MASK, 0);
	if (!ret)
		ret = sgm_update(sgm, SGM_REG01, SGM_CHG_CONFIG, 0);
	if (!ret)
		ret = sgm_update(sgm, SGM_REG04, SGM_VREG_MASK,
				 FIELD_PREP(SGM_VREG_MASK, SGM_VREG_CODE_4208MV));
	return ret;
}

static int sgm_verify(struct rp4pro_sgm41513 *sgm)
{
	u8 r1, r4, r5;

	if (sgm_read(sgm, SGM_REG01, &r1) || sgm_read(sgm, SGM_REG04, &r4) ||
	    sgm_read(sgm, SGM_REG05, &r5))
		return -EIO;
	if ((r1 & SGM_CHG_CONFIG) || (r5 & SGM_WATCHDOG_MASK) ||
	    FIELD_GET(SGM_VREG_MASK, r4) != SGM_VREG_CODE_4208MV)
		return -EIO;
	return 0;
}

/* make safe + verify, up to 3 tries; the caller holds the lock (or probes) */
static int sgm_safe(struct rp4pro_sgm41513 *sgm)
{
	int ret = -EIO, tries;

	for (tries = 0; tries < 3; tries++) {
		ret = sgm_make_safe(sgm);
		if (!ret)
			ret = sgm_verify(sgm);
		if (!ret)
			break;
	}
	return ret;
}

/* ---- decode (datasheet tables) */

static int sgm_ichg_ua(u8 r2)
{
	return sgm_ichg_ma[FIELD_GET(SGM_ICHG_MASK, r2)] * 1000;
}

static int sgm_vreg_uv(u8 r4, u8 r0f)
{
	return (sgm_vreg_mv[FIELD_GET(SGM_VREG_MASK, r4)] +
		sgm_vreg_ft_mv[FIELD_GET(SGM_VREG_FT_MASK, r0f)]) * 1000;
}

static int sgm_iindpm_ua(u8 r0)
{
	return (100 + 100 * FIELD_GET(SGM_IINDPM_MASK, r0)) * 1000;
}

/* ITERM: x6 when REG0D bit 0 = 0 and ICHG > 300 mA (datasheet REG03 note) */
static int sgm_iterm_ua(u8 r3, u8 r0d, u8 r2)
{
	int ma = sgm_iterm_ma[FIELD_GET(SGM_ITERM_MASK, r3)];

	if (!(r0d & SGM_ITERM_AS_TABLE) && sgm_ichg_ua(r2) > 300000)
		ma *= 6;
	return ma * 1000;
}

static int sgm_iprechg_ua(u8 r3)
{
	return sgm_iterm_ma[FIELD_GET(SGM_IPRECHG_MASK, r3)] * 1000;
}

/* ---- encode: the highest code whose value is at or below the request */

static int sgm_pick(const u16 *tbl, int n, int off_mv, int req_ua)
{
	int i, code = -1;

	for (i = 0; i < n; i++)
		if ((tbl[i] + off_mv) * 1000 <= req_ua)
			code = i;
	return code;
}

/* ---- power_supply (read-only) */

static const enum power_supply_property sgm_psy_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT,
	POWER_SUPPLY_PROP_PRECHARGE_CURRENT,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
};

static int sgm_psy_get_property(struct power_supply *psy,
				enum power_supply_property psp,
				union power_supply_propval *val)
{
	struct rp4pro_sgm41513 *sgm = power_supply_get_drvdata(psy);
	u8 a, b, c;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		ret = sgm_read(sgm, SGM_REG08, &a);
		if (ret)
			return ret;
		if (!(a & SGM_PG_STAT))
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
		else if (FIELD_GET(SGM_CHRG_STAT_MASK, a) == 0)
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		else if (FIELD_GET(SGM_CHRG_STAT_MASK, a) == 3)
			val->intval = POWER_SUPPLY_STATUS_FULL;
		else
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		ret = sgm_read(sgm, SGM_REG08, &a);
		if (ret)
			return ret;
		switch (FIELD_GET(SGM_CHRG_STAT_MASK, a)) {
		case 1:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
			break;
		case 2:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_FAST;
			break;
		default:
			val->intval = POWER_SUPPLY_CHARGE_TYPE_NONE;
			break;
		}
		return 0;
	case POWER_SUPPLY_PROP_ONLINE:
		ret = sgm_read(sgm, SGM_REG08, &a);
		if (ret)
			return ret;
		val->intval = !!(a & SGM_PG_STAT);
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = sgm_read(sgm, SGM_REG02, &a);
		if (ret)
			return ret;
		val->intval = sgm_ichg_ua(a);
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT_MAX:
		val->intval = SGM_ICHG_CAP_UA;
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = sgm_read(sgm, SGM_REG04, &a);
		if (!ret)
			ret = sgm_read(sgm, SGM_REG0F, &b);
		if (ret)
			return ret;
		val->intval = sgm_vreg_uv(a, b);
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE_MAX:
		val->intval = SGM_VREG_CAP_UV;
		return 0;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = sgm_read(sgm, SGM_REG00, &a);
		if (ret)
			return ret;
		val->intval = sgm_iindpm_ua(a);
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_TERM_CURRENT:
		ret = sgm_read(sgm, SGM_REG03, &a);
		if (!ret)
			ret = sgm_read(sgm, SGM_REG0D, &b);
		if (!ret)
			ret = sgm_read(sgm, SGM_REG02, &c);
		if (ret)
			return ret;
		val->intval = sgm_iterm_ua(a, b, c);
		return 0;
	case POWER_SUPPLY_PROP_PRECHARGE_CURRENT:
		ret = sgm_read(sgm, SGM_REG03, &a);
		if (ret)
			return ret;
		val->intval = sgm_iprechg_ua(a);
		return 0;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = sgm->pn ? "SGM41513A/D" : "SGM41513";
		return 0;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "SG Micro";
		return 0;
	default:
		return -EINVAL;
	}
}

/* no set_property / property_is_writeable: every sysfs file is read-only */
static const struct power_supply_desc sgm_psy_desc = {
	.name = "sgm41513-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = sgm_psy_props,
	.num_properties = ARRAY_SIZE(sgm_psy_props),
	.get_property = sgm_psy_get_property,
};

/* ---- in-kernel API for the future coordinator (no caller yet) */

struct rp4pro_sgm41513 *rp4pro_sgm41513_get(struct device_node *np)
{
	struct i2c_client *c = of_find_i2c_device_by_node(np);
	struct rp4pro_sgm41513 *sgm;

	if (!c)
		return ERR_PTR(-EPROBE_DEFER);
	sgm = i2c_get_clientdata(c);
	if (!sgm) {
		put_device(&c->dev);
		return ERR_PTR(-EPROBE_DEFER);
	}
	return sgm;
}
EXPORT_SYMBOL_GPL(rp4pro_sgm41513_get);

void rp4pro_sgm41513_put(struct rp4pro_sgm41513 *sgm)
{
	if (!IS_ERR_OR_NULL(sgm))
		put_device(&sgm->client->dev);
}
EXPORT_SYMBOL_GPL(rp4pro_sgm41513_put);

static int sgm_set_field(struct rp4pro_sgm41513 *sgm, u8 reg, u8 mask, u8 bits)
{
	int ret;

	mutex_lock(&sgm->lock);
	ret = sgm_update(sgm, reg, mask, bits);
	mutex_unlock(&sgm->lock);
	return ret;
}

int rp4pro_sgm41513_set_ichg(struct rp4pro_sgm41513 *sgm, int ua)
{
	int code, ret;

	if (ua < 0 || ua > SGM_ICHG_CAP_UA)
		return -EINVAL;
	code = sgm_pick(sgm_ichg_ma, ARRAY_SIZE(sgm_ichg_ma), 0, ua);
	if (code < 0)
		return -EINVAL;
	ret = sgm_set_field(sgm, SGM_REG02, SGM_ICHG_MASK,
			    FIELD_PREP(SGM_ICHG_MASK, code));
	return ret ? ret : sgm_ichg_ma[code] * 1000;
}
EXPORT_SYMBOL_GPL(rp4pro_sgm41513_set_ichg);

int rp4pro_sgm41513_set_vreg(struct rp4pro_sgm41513 *sgm, int uv)
{
	int code = 0, ft = 0, ret;
	u8 r0f;

	if (uv < 0 || uv > SGM_VREG_CAP_UV)
		return -EINVAL;
	mutex_lock(&sgm->lock);
	ret = sgm_read(sgm, SGM_REG0F, &r0f);
	if (!ret) {
		ft = sgm_vreg_ft_mv[FIELD_GET(SGM_VREG_FT_MASK, r0f)];
		code = sgm_pick(sgm_vreg_mv, ARRAY_SIZE(sgm_vreg_mv), ft, uv);
		if (code < 0)
			ret = -EINVAL;
		else
			ret = sgm_update(sgm, SGM_REG04, SGM_VREG_MASK,
					 FIELD_PREP(SGM_VREG_MASK, code));
	}
	mutex_unlock(&sgm->lock);
	return ret ? ret : (sgm_vreg_mv[code] + ft) * 1000;
}
EXPORT_SYMBOL_GPL(rp4pro_sgm41513_set_vreg);

int rp4pro_sgm41513_set_iindpm(struct rp4pro_sgm41513 *sgm, int ua)
{
	int code, ret;

	if (ua < 100000 || ua > SGM_IINDPM_CAP_UA)
		return -EINVAL;
	code = (ua / 1000 - 100) / 100;
	ret = sgm_set_field(sgm, SGM_REG00, SGM_IINDPM_MASK,
			    FIELD_PREP(SGM_IINDPM_MASK, code));
	return ret ? ret : (100 + 100 * code) * 1000;
}
EXPORT_SYMBOL_GPL(rp4pro_sgm41513_set_iindpm);

int rp4pro_sgm41513_set_watchdog(struct rp4pro_sgm41513 *sgm, unsigned int sec)
{
	int code, ret;
	u8 r1;

	for (code = 0; code < ARRAY_SIZE(sgm_wd_s); code++)
		if (sgm_wd_s[code] == sec)
			break;
	if (code == ARRAY_SIZE(sgm_wd_s))
		return -EINVAL;
	mutex_lock(&sgm->lock);
	ret = sgm_read(sgm, SGM_REG01, &r1);
	if (!ret && !code && (r1 & SGM_CHG_CONFIG))
		ret = -EPERM;	/* off only with charging disabled: make_safe */
	if (!ret)
		ret = sgm_update(sgm, SGM_REG05, SGM_WATCHDOG_MASK,
				 FIELD_PREP(SGM_WATCHDOG_MASK, code));
	mutex_unlock(&sgm->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(rp4pro_sgm41513_set_watchdog);

int rp4pro_sgm41513_kick_watchdog(struct rp4pro_sgm41513 *sgm)
{
	int ret;
	u8 r1;

	mutex_lock(&sgm->lock);
	ret = sgm_read(sgm, SGM_REG01, &r1);
	if (!ret)	/* WD_RST reads 0; the other bits are written back as read */
		ret = regmap_write(sgm->regmap, SGM_REG01, r1 | SGM_WD_RST);
	mutex_unlock(&sgm->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(rp4pro_sgm41513_kick_watchdog);

int rp4pro_sgm41513_set_safety_timer(struct rp4pro_sgm41513 *sgm, bool on)
{
	int ret;

	mutex_lock(&sgm->lock);
	ret = sgm_update(sgm, SGM_REG05, SGM_EN_TIMER | SGM_CHG_TIMER,
			 on ? SGM_EN_TIMER : 0);
	mutex_unlock(&sgm->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(rp4pro_sgm41513_set_safety_timer);

int rp4pro_sgm41513_enable_charging(struct rp4pro_sgm41513 *sgm)
{
	u8 r0, r1, r2, r4, r5, r0f;
	int ret;

	mutex_lock(&sgm->lock);
	ret = sgm_read(sgm, SGM_REG00, &r0);
	if (!ret)
		ret = sgm_read(sgm, SGM_REG01, &r1);
	if (!ret)
		ret = sgm_read(sgm, SGM_REG02, &r2);
	if (!ret)
		ret = sgm_read(sgm, SGM_REG04, &r4);
	if (!ret)
		ret = sgm_read(sgm, SGM_REG05, &r5);
	if (!ret)
		ret = sgm_read(sgm, SGM_REG0F, &r0f);
	if (!ret && (!FIELD_GET(SGM_WATCHDOG_MASK, r5) || (r1 & SGM_OTG_CONFIG) ||
		     sgm_vreg_uv(r4, r0f) > SGM_VREG_CAP_UV ||
		     sgm_ichg_ua(r2) > SGM_ICHG_CAP_UA ||
		     sgm_iindpm_ua(r0) > SGM_IINDPM_CAP_UA))
		ret = -EPERM;
	if (!ret)
		ret = sgm_update(sgm, SGM_REG01, SGM_CHG_CONFIG, SGM_CHG_CONFIG);
	mutex_unlock(&sgm->lock);
	return ret;
}
EXPORT_SYMBOL_GPL(rp4pro_sgm41513_enable_charging);

int rp4pro_sgm41513_make_safe(struct rp4pro_sgm41513 *sgm)
{
	int ret;

	mutex_lock(&sgm->lock);
	ret = sgm_safe(sgm);
	mutex_unlock(&sgm->lock);
	if (ret)
		dev_crit(&sgm->client->dev, "rp4pro-sgm41513: safe state NOT reached (%d): second charger may still charge\n",
			 ret);
	return ret;
}
EXPORT_SYMBOL_GPL(rp4pro_sgm41513_make_safe);

int rp4pro_sgm41513_get_status(struct rp4pro_sgm41513 *sgm,
			       struct rp4pro_sgm41513_status *st)
{
	int ret;

	ret = sgm_read(sgm, SGM_REG01, &st->reg01);
	if (!ret)
		ret = sgm_read(sgm, SGM_REG08, &st->reg08);
	if (!ret)
		ret = sgm_read(sgm, SGM_REG0A, &st->reg0a);
	if (ret)
		return ret;
	st->charge_enabled = st->reg01 & SGM_CHG_CONFIG;
	st->power_good = st->reg08 & SGM_PG_STAT;
	st->thermal_regulation = st->reg08 & SGM_THERM_STAT;
	st->vbus_good = st->reg0a & SGM_VBUS_GD;
	st->chrg_stat = FIELD_GET(SGM_CHRG_STAT_MASK, st->reg08);
	return 0;
}
EXPORT_SYMBOL_GPL(rp4pro_sgm41513_get_status);

int rp4pro_sgm41513_read_faults(struct rp4pro_sgm41513 *sgm, u8 *reg09)
{
	return sgm_read(sgm, SGM_REG09, reg09);
}
EXPORT_SYMBOL_GPL(rp4pro_sgm41513_read_faults);

/* ---- driver */

static int rp4pro_sgm41513_probe(struct i2c_client *c)
{
	struct power_supply_config cfg = {};
	struct rp4pro_sgm41513 *sgm;
	int ret;
	u8 pn, r8;

	sgm = devm_kzalloc(&c->dev, sizeof(*sgm), GFP_KERNEL);
	if (!sgm)
		return -ENOMEM;
	sgm->client = c;
	mutex_init(&sgm->lock);
	sgm->regmap = devm_regmap_init_i2c(c, &sgm_regmap_config);
	if (IS_ERR(sgm->regmap)) {
		dev_crit(&c->dev, "rp4pro-sgm41513: no regmap (%ld): second charger NOT made safe\n",
			 PTR_ERR(sgm->regmap));
		return -ENODEV;
	}

	ret = sgm_read(sgm, SGM_REG0B, &pn);
	if (ret) {
		dev_crit(&c->dev, "rp4pro-sgm41513: no answer at 0x%02x (%d): second charger NOT made safe\n",
			 c->addr, ret);
		return -ENODEV;
	}
	if (FIELD_GET(SGM_PN_MASK, pn) > 1) {
		dev_crit(&c->dev, "rp4pro-sgm41513: REG0B 0x%02x is not an SGM41513: left untouched, second charger NOT made safe\n",
			 pn);
		return -ENODEV;
	}
	sgm->pn = FIELD_GET(SGM_PN_MASK, pn);

	sgm_log(sgm, "before");
	ret = sgm_safe(sgm);
	sgm_log(sgm, "after");
	if (ret) {
		dev_crit(&c->dev, "rp4pro-sgm41513: safe state NOT reached (%d): second charger may still charge\n",
			 ret);
		return ret;
	}
	if (sgm_read(sgm, SGM_REG08, &r8))
		r8 = 0xff;
	dev_info(&c->dev, "rp4pro-sgm41513: charging off (CHG_CONFIG 0), watchdog off, VREG 4208 mV; REG08 0x%02x CHRG_STAT %u\n",
		 r8, (r8 >> 3) & 3);

	cfg.drv_data = sgm;
	cfg.fwnode = dev_fwnode(&c->dev);
	sgm->psy = devm_power_supply_register(&c->dev, &sgm_psy_desc, &cfg);
	if (IS_ERR(sgm->psy)) {
		dev_err(&c->dev, "rp4pro-sgm41513: power_supply not registered (%ld); the chip stays in the safe state\n",
			PTR_ERR(sgm->psy));
		return PTR_ERR(sgm->psy);
	}
	i2c_set_clientdata(c, sgm);
	return 0;
}

/* shutdown / remove: the probe's safe state again (no write if it holds) */
static void rp4pro_sgm41513_shutdown(struct i2c_client *c)
{
	struct rp4pro_sgm41513 *sgm = i2c_get_clientdata(c);

	if (sgm)
		rp4pro_sgm41513_make_safe(sgm);
}

static void rp4pro_sgm41513_remove(struct i2c_client *c)
{
	rp4pro_sgm41513_shutdown(c);
}

static const struct of_device_id rp4pro_sgm41513_of_match[] = {
	{ .compatible = "retroid,rp4pro-sgm41513" },
	{ }
};
MODULE_DEVICE_TABLE(of, rp4pro_sgm41513_of_match);

static struct i2c_driver rp4pro_sgm41513_driver = {
	.driver = {
		.name = "rp4pro-sgm41513",
		.of_match_table = rp4pro_sgm41513_of_match,
		.suppress_bind_attrs = true,
	},
	.probe = rp4pro_sgm41513_probe,
	.shutdown = rp4pro_sgm41513_shutdown,
	.remove = rp4pro_sgm41513_remove,
};
module_i2c_driver(rp4pro_sgm41513_driver);

MODULE_DESCRIPTION("Retroid Pocket 4 Pro: SGM41513 second charger (safe at probe, read-only power_supply, capped API)");
MODULE_LICENSE("GPL");
