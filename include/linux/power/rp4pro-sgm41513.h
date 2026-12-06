/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Retroid Pocket 4 Pro: in-kernel API of the SGM41513 second charger driver
 * (drivers/power/supply/rp4pro-sgm41513.c, rp4pro local).
 *
 * For the future dual-charging coordinator only: its only intended caller is
 * that coordinator (research/dual-charging-design.md).  Every setter takes a
 * value in uA / uV, programs the highest datasheet step at or below it and
 * returns the programmed value, or a negative errno.  Requests above the
 * driver's hard caps (VREG 4350 mV, ICHG 1500 mA, IINDPM 1500 mA) are
 * refused with -EINVAL and change nothing.  There is no OTG call: the driver
 * never turns the boost on.  Charging can only be enabled with the I2C
 * watchdog running and every limit within the caps (read back from the chip);
 * rp4pro_sgm41513_make_safe() is the way back (the probe's safe state).
 */
#ifndef __LINUX_POWER_RP4PRO_SGM41513_H
#define __LINUX_POWER_RP4PRO_SGM41513_H

#include <linux/types.h>

struct device_node;
struct rp4pro_sgm41513;

struct rp4pro_sgm41513_status {
	u8 reg01, reg08, reg0a;		/* raw */
	bool charge_enabled;		/* REG01 CHG_CONFIG */
	bool power_good;		/* REG08 PG_STAT */
	bool thermal_regulation;	/* REG08 THERM_STAT */
	bool vbus_good;			/* REG0A VBUS_GD */
	unsigned int chrg_stat;		/* REG08 CHRG_STAT: 0 off, 1 pre, 2 fast, 3 done */
};

/* the device bound to @np; ERR_PTR(-EPROBE_DEFER) until it probed */
struct rp4pro_sgm41513 *rp4pro_sgm41513_get(struct device_node *np);
void rp4pro_sgm41513_put(struct rp4pro_sgm41513 *sgm);

int rp4pro_sgm41513_set_ichg(struct rp4pro_sgm41513 *sgm, int ua);
int rp4pro_sgm41513_set_vreg(struct rp4pro_sgm41513 *sgm, int uv);
int rp4pro_sgm41513_set_iindpm(struct rp4pro_sgm41513 *sgm, int ua);
/* 0 (off, only while charging is disabled), 40, 80 or 160 s */
int rp4pro_sgm41513_set_watchdog(struct rp4pro_sgm41513 *sgm, unsigned int sec);
int rp4pro_sgm41513_kick_watchdog(struct rp4pro_sgm41513 *sgm);
/* on: safety timer enabled, 7 h */
int rp4pro_sgm41513_set_safety_timer(struct rp4pro_sgm41513 *sgm, bool on);
int rp4pro_sgm41513_enable_charging(struct rp4pro_sgm41513 *sgm);
/* the probe's safe state: watchdog off, CHG_CONFIG 0, VREG 4208 mV */
int rp4pro_sgm41513_make_safe(struct rp4pro_sgm41513 *sgm);
int rp4pro_sgm41513_get_status(struct rp4pro_sgm41513 *sgm,
			       struct rp4pro_sgm41513_status *st);
/* REG09 is latched and cleared by this read: the coordinator's to read */
int rp4pro_sgm41513_read_faults(struct rp4pro_sgm41513 *sgm, u8 *reg09);

#endif
