// SPDX-License-Identifier: GPL-2.0
/*
 * Retroid Pocket 4 Pro: keep the second charger, an SGM41513 on i2c3 0x1a,
 * from charging (rp4pro local).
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
 * This driver puts the chip into one fixed safe state at probe and does
 * nothing else (no power_supply, no IRQ, no GPIO, no run-time writes):
 *   REG05 WATCHDOG = 00 (off): an expired watchdog returns the chip to its
 *         power-on defaults, which include CHG_CONFIG = 1.  Nobody kicks it,
 *         so it must be off for the next write to persist.
 *   REG01 CHG_CONFIG = 0: charging disabled by register.  The MT6360 does
 *         all charging.
 *   REG04 VREG = code 11 = 4208 mV (the chip's power-on default): should
 *         charging ever be re-enabled by hand, it stops below 4.35 V.
 * Every other bit is written back as read.  REG09 and REG0E are clear-on-
 * read (fault history) and are never read here, so the history stays for a
 * read-only check from userspace.  The part number (REG0B PN, bits 6:3)
 * must be SGM41513 (0000) or SGM41513A/D (0001); any other part is left
 * untouched and reported.  Datasheet: SG Micro SGM41513/A/D, Rev. Sept 2022,
 * register map p.37-48.  The nCE pin (GPIO127) and the IRQ (GPIO5) are not
 * touched: their board wiring is not known.
 *
 * The writes hold while the chip has power (the battery is connected), so
 * the state survives reboots, s2idle and cable changes; every boot of this
 * kernel writes it again.
 */

#include <linux/bitfield.h>
#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>

#define SGM_REG01		0x01
#define SGM_CHG_CONFIG		BIT(4)
#define SGM_REG04		0x04
#define SGM_VREG_MASK		GENMASK(7, 3)
#define SGM_VREG_CODE_4208MV	11	/* 3856 + 32 * 11 mV, power-on default */
#define SGM_REG05		0x05
#define SGM_WATCHDOG_MASK	GENMASK(5, 4)
#define SGM_REG08		0x08
#define SGM_REG0B		0x0b
#define SGM_PN_MASK		GENMASK(6, 3)

/* registers logged; REG09 / REG0E (clear on read) left out on purpose */
static const u8 sgm_log_regs[] = { 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06,
				   0x07, 0x08, 0x0a, 0x0b };

static int sgm_read(struct i2c_client *c, u8 reg, u8 *val)
{
	int ret = i2c_smbus_read_byte_data(c, reg);

	if (ret < 0)
		return ret;
	*val = ret;
	return 0;
}

static int sgm_update(struct i2c_client *c, u8 reg, u8 mask, u8 bits)
{
	u8 old, new;
	int ret;

	ret = sgm_read(c, reg, &old);
	if (ret)
		return ret;
	new = (old & ~mask) | (bits & mask);
	if (new == old)
		return 0;
	return i2c_smbus_write_byte_data(c, reg, new);
}

static void sgm_log(struct i2c_client *c, const char *when)
{
	char buf[96];
	int i, n = 0;
	u8 v;

	for (i = 0; i < ARRAY_SIZE(sgm_log_regs); i++) {
		if (sgm_read(c, sgm_log_regs[i], &v))
			n += scnprintf(buf + n, sizeof(buf) - n, " %02x=??",
				       sgm_log_regs[i]);
		else
			n += scnprintf(buf + n, sizeof(buf) - n, " %02x=%02x",
				       sgm_log_regs[i], v);
	}
	dev_info(&c->dev, "rp4pro-sgm41513 %s:%s\n", when, buf);
}

static int sgm_make_safe(struct i2c_client *c)
{
	int ret;

	ret = sgm_update(c, SGM_REG05, SGM_WATCHDOG_MASK, 0);
	if (!ret)
		ret = sgm_update(c, SGM_REG01, SGM_CHG_CONFIG, 0);
	if (!ret)
		ret = sgm_update(c, SGM_REG04, SGM_VREG_MASK,
				 FIELD_PREP(SGM_VREG_MASK, SGM_VREG_CODE_4208MV));
	return ret;
}

static int sgm_verify(struct i2c_client *c)
{
	u8 r1, r4, r5;

	if (sgm_read(c, SGM_REG01, &r1) || sgm_read(c, SGM_REG04, &r4) ||
	    sgm_read(c, SGM_REG05, &r5))
		return -EIO;
	if ((r1 & SGM_CHG_CONFIG) || (r5 & SGM_WATCHDOG_MASK) ||
	    FIELD_GET(SGM_VREG_MASK, r4) != SGM_VREG_CODE_4208MV)
		return -EIO;
	return 0;
}

static int rp4pro_sgm41513_probe(struct i2c_client *c)
{
	int ret, tries;
	u8 pn, r8;

	ret = sgm_read(c, SGM_REG0B, &pn);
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

	sgm_log(c, "before");
	for (tries = 0; tries < 3; tries++) {
		ret = sgm_make_safe(c);
		if (!ret)
			ret = sgm_verify(c);
		if (!ret)
			break;
	}
	sgm_log(c, "after");
	if (ret) {
		dev_crit(&c->dev, "rp4pro-sgm41513: safe state NOT reached (%d): second charger may still charge\n",
			 ret);
		return ret;
	}
	if (sgm_read(c, SGM_REG08, &r8))
		r8 = 0xff;
	dev_info(&c->dev, "rp4pro-sgm41513: charging off (CHG_CONFIG 0), watchdog off, VREG 4208 mV; REG08 0x%02x CHRG_STAT %u\n",
		 r8, (r8 >> 3) & 3);
	return 0;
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
};
module_i2c_driver(rp4pro_sgm41513_driver);

MODULE_DESCRIPTION("Retroid Pocket 4 Pro: SGM41513 second charger kept off");
MODULE_LICENSE("GPL");
