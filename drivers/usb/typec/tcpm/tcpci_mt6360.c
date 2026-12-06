// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2020 MediaTek Inc.
 *
 * Author: ChiYuan Huang <cy_huang@richtek.com>
 */

#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power/rp4pro-dualchg.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/usb/role.h>
#include <linux/usb/tcpci.h>
#include <linux/usb/tcpm.h>

#define MT6360_REG_PHYCTRL1	0x80
#define MT6360_REG_PHYCTRL3	0x82
#define MT6360_REG_PHYCTRL7	0x86
#define MT6360_REG_VCONNCTRL1	0x8C
#define MT6360_REG_MODECTRL2	0x8F
#define MT6360_REG_SWRESET	0xA0
#define MT6360_REG_DEBCTRL1	0xA1
#define MT6360_REG_DRPCTRL1	0xA2
#define MT6360_REG_DRPCTRL2	0xA3
#define MT6360_REG_I2CTORST	0xBF
#define MT6360_REG_PHYCTRL11	0xCA
#define MT6360_REG_RXCTRL1	0xCE
#define MT6360_REG_RXCTRL2	0xCF
#define MT6360_REG_CTDCTRL2	0xEC

/* MT6360_REG_VCONNCTRL1 */
#define MT6360_VCONNCL_ENABLE	BIT(0)
/* MT6360_REG_RXCTRL2 */
#define MT6360_OPEN40M_ENABLE	BIT(7)
/* MT6360_REG_CTDCTRL2 */
#define MT6360_RPONESHOT_ENABLE	BIT(6)

/*
 * The alerts tcpci_init() puts in its private alert_mask for this chip
 * (controls_vbus is always set, no vbus_vsafe0v): 0x007f.  Keep in step
 * with tcpci_init().
 */
#define MT6360_ALERT_MASK	(TCPC_ALERT_TX_SUCCESS | TCPC_ALERT_TX_FAILED | \
				 TCPC_ALERT_TX_DISCARDED | TCPC_ALERT_RX_STATUS | \
				 TCPC_ALERT_RX_HARD_RST | TCPC_ALERT_CC_STATUS | \
				 TCPC_ALERT_POWER_STATUS)

struct mt6360_tcpc_info {
	struct tcpci_data tdata;
	struct tcpci *tcpci;
	struct device *dev;
	struct regulator *vbus;
	bool vbus_on;
	bool irq_ready;
	int irq;
	unsigned int rp4_events;	/* rp4pro 38u: diagnostic dumps so far */
};

static inline int mt6360_tcpc_write16(struct regmap *regmap,
				      unsigned int reg, u16 val)
{
	return regmap_raw_write(regmap, reg, &val, sizeof(u16));
}

static int mt6360_tcpc_init(struct tcpci *tcpci, struct tcpci_data *tdata)
{
	struct mt6360_tcpc_info *mti = container_of(tdata, struct mt6360_tcpc_info, tdata);
	struct regmap *regmap = tdata->regmap;
	int ret;

	/*
	 * rp4pro (34dp3, diagnostic): on a re-init (tcpci_irq() read
	 * POWER_STATUS_MASK = 0xff and called tcpm_tcpc_reset()) log the TCPC
	 * registers before the software reset below clears them: whether the
	 * chip really reset (ALERT_MASK 0x007f, POWER_CTRL 0x70, MODECTRL2 0x7a,
	 * I2CTORST 0x8f back at their defaults) and what CC, VBUS and the fault
	 * status showed.  Reads only.
	 */
	if (mti->irq_ready) {
		u8 r[16];
		unsigned int m2 = 0, to = 0;

		if (!regmap_raw_read(regmap, TCPC_ALERT, r, sizeof(r))) {
			regmap_read(regmap, MT6360_REG_MODECTRL2, &m2);
			regmap_read(regmap, MT6360_REG_I2CTORST, &to);
			dev_info(mti->dev, "TCPC re-init: before reset 10-1f %16ph, 8f %02x bf %02x\n",
				 r, m2, to);
		}
	}

	ret = regmap_write(regmap, MT6360_REG_SWRESET, 0x01);
	if (ret)
		return ret;

	/* after reset command, wait 1~2ms to wait IC action */
	usleep_range(1000, 2000);

	/* write all alert to masked */
	ret = mt6360_tcpc_write16(regmap, TCPC_ALERT_MASK, 0);
	if (ret)
		return ret;

	/* config I2C timeout reset enable , and timeout to 200ms */
	ret = regmap_write(regmap, MT6360_REG_I2CTORST, 0x8F);
	if (ret)
		return ret;

	/* config CC Detect Debounce : 26.7*val us */
	ret = regmap_write(regmap, MT6360_REG_DEBCTRL1, 0x10);
	if (ret)
		return ret;

	/* DRP Toggle Cycle : 51.2 + 6.4*val ms */
	ret = regmap_write(regmap, MT6360_REG_DRPCTRL1, 4);
	if (ret)
		return ret;

	/* DRP Duyt Ctrl : dcSRC: /1024 */
	ret = mt6360_tcpc_write16(regmap, MT6360_REG_DRPCTRL2, 330);
	if (ret)
		return ret;

	/* Enable VCONN Current Limit function */
	ret = regmap_update_bits(regmap, MT6360_REG_VCONNCTRL1, MT6360_VCONNCL_ENABLE,
				 MT6360_VCONNCL_ENABLE);
	if (ret)
		return ret;

	/* Enable cc open 40ms when pmic send vsysuv signal */
	ret = regmap_update_bits(regmap, MT6360_REG_RXCTRL2, MT6360_OPEN40M_ENABLE,
				 MT6360_OPEN40M_ENABLE);
	if (ret)
		return ret;

	/* Enable Rpdet oneshot detection */
	ret = regmap_update_bits(regmap, MT6360_REG_CTDCTRL2, MT6360_RPONESHOT_ENABLE,
				 MT6360_RPONESHOT_ENABLE);
	if (ret)
		return ret;

	/* BMC PHY */
	ret = mt6360_tcpc_write16(regmap, MT6360_REG_PHYCTRL1, 0x3A70);
	if (ret)
		return ret;

	ret = regmap_write(regmap, MT6360_REG_PHYCTRL3,  0x82);
	if (ret)
		return ret;

	ret = regmap_write(regmap, MT6360_REG_PHYCTRL7, 0x36);
	if (ret)
		return ret;

	ret = mt6360_tcpc_write16(regmap, MT6360_REG_PHYCTRL11, 0x3C60);
	if (ret)
		return ret;

	ret = regmap_write(regmap, MT6360_REG_RXCTRL1, 0xE8);
	if (ret)
		return ret;

	/*
	 * chopin: two writes the vendor TCPC driver does and this one did not.
	 *
	 * TCPC_POWER_CTRL defaults with the bleed discharge enabled, which keeps
	 * the CC pins loaded; the vendor sets 0x70 (bleed discharge off, auto
	 * discharge disconnect on).  Without it the port reports a connection
	 * (CC is detected, TCPM enters sink state) but no PD message ever
	 * arrives, so there is never a contract and VBUS stays at 5 V.
	 *
	 * The LOOK4CONNECTION alert is what tells TCPM the partner is there at
	 * all; the vendor unmasks it explicitly.
	 */
	ret = regmap_write(regmap, TCPC_POWER_CTRL, 0x70);
	if (ret)
		return ret;

	ret = regmap_set_bits(regmap, TCPC_TCPC_CTRL,
			      TCPC_TCPC_CTRL_EN_LK4CONN_ALRT);
	if (ret)
		return ret;

	/* Set shipping mode off, AUTOIDLE on */
	ret = regmap_write(regmap, MT6360_REG_MODECTRL2, 0x7A);
	if (ret)
		return ret;

	/*
	 * rp4pro: this hook also runs when tcpci_irq() sees the TCPC reset
	 * (POWER_STATUS_MASK reads 0xff -> tcpm_tcpc_reset() -> tcpci_init()).
	 * The software reset and the mask-0 write above then leave every alert
	 * masked and the probe-time unmask is not repeated: no PD_IRQB, no
	 * VBUS events, host attach flaps again (U4).  Once probe has wired up
	 * the IRQ, unmask here as well; on the first call (from
	 * tcpci_register_port(), before request_irq) stay masked.
	 */
	if (!mti->irq_ready)
		return 0;

	ret = mt6360_tcpc_write16(regmap, TCPC_ALERT_MASK, MT6360_ALERT_MASK);
	if (ret)
		return ret;

	dev_info(mti->dev, "TCPC re-init: alert mask 0x%04x restored\n",
		 (unsigned int)MT6360_ALERT_MASK);

	return 0;
}

/*
 * rp4pro: source VBUS.  The MT6360 TCPC has no VBUS switch of its own; on
 * this board the 5 V for a sink partner (OTG) is the MT6360 charger's boost
 * (stock live.dts otg_vbus "usb-otg-vbus" under mt6360_chg).  Follow the
 * tcpci_mt6370 pattern with an optional supply, but track our own enable
 * so a boost left on by the bootloader cannot unbalance the count.
 * Return 0 so tcpci still issues the TCPC VBUS commands as before.
 *
 * The supply is "otg-vbus" (otg-vbus-supply), NOT "vbus": the TCPC node
 * sits below an I2C bus node, and i2c-mt65xx asks for its own optional
 * "vbus" bus regulator, which the regulator core also searches for in
 * every descendant node (of_get_child_regulator).  A vbus-supply here is
 * taken for the bus supply, and the bus then defers on a regulator that
 * lives behind it (image 23u: no i2c5, no MT6360, no SD card).
 */
static int mt6360_tcpc_set_vbus(struct tcpci *tcpci, struct tcpci_data *tdata,
				bool source, bool sink)
{
	struct mt6360_tcpc_info *mti = container_of(tdata, struct mt6360_tcpc_info, tdata);
	int ret;

	if (source == mti->vbus_on)
		return 0;

	ret = source ? regulator_enable(mti->vbus) : regulator_disable(mti->vbus);
	if (ret) {
		dev_err(mti->dev, "VBUS source %s failed: %d\n", source ? "on" : "off", ret);
		return ret;
	}

	mti->vbus_on = source;
	dev_info(mti->dev, "VBUS source %s\n", source ? "on" : "off");

	return 0;
}

/*
 * rp4pro (38u, diagnostic, reads only): the USB-C loop with a monitor as the
 * source.  Each cycle tcpci_irq() finds TCPC_POWER_STATUS_MASK = 0xff, takes
 * it for a TCPC reset and calls tcpm_tcpc_reset() (port reset = detach).  The
 * 34dp3 log in mt6360_tcpc_init() comes too late to say why: tcpci_init()
 * has cleared FAULT_STATUS by then.  Here, before tcpci_irq() touches
 * anything, the TCPC is read once per such event (and once at probe as the
 * baseline): ALERT, FAULT_STATUS (bit 7 = "all registers reset to default"),
 * POWER_STATUS, CC_STATUS, the standard block 0x10-0x2f, the vendor block
 * 0x80-0xff and the MT6360 PMU charger event / status registers
 * 0x3d0-0x3ef (through the shared MT6360 regmap).  Nothing is written.
 */
static void mt6360_rp4_dump(struct mt6360_tcpc_info *mti, const char *why,
			    unsigned int alert)
{
	struct regmap *regmap = mti->tdata.regmap;
	u8 std[32], ven[128], pmu[32];
	int rs, rv, rp;

	rs = regmap_raw_read(regmap, TCPC_ALERT, std, sizeof(std));
	rv = regmap_raw_read(regmap, 0x80, ven, sizeof(ven));
	rp = regmap_raw_read(regmap, 0x3d0, pmu, sizeof(pmu));

	mti->rp4_events++;
	dev_info(mti->dev, "rp4pro: TCPC %s #%u: ALERT %04x PS_MASK %02x FAULT_STATUS %02x POWER_STATUS %02x CC_STATUS %02x (read %d/%d/%d)\n",
		 why, mti->rp4_events, alert, rs ? 0 : std[4], rs ? 0 : std[15],
		 rs ? 0 : std[14], rs ? 0 : std[13], rs, rv, rp);
	if (!rs)
		dev_info(mti->dev, "rp4pro: TCPC #%u 10-2f %32ph\n", mti->rp4_events, std);
	if (!rv) {
		dev_info(mti->dev, "rp4pro: TCPC #%u 80-bf %64ph\n", mti->rp4_events, ven);
		dev_info(mti->dev, "rp4pro: TCPC #%u c0-ff %64ph\n", mti->rp4_events, ven + 64);
	}
	if (!rp)
		dev_info(mti->dev, "rp4pro: PMU #%u 3d0-3ef %32ph\n", mti->rp4_events, pmu);
}

static void mt6360_rp4_check(struct mt6360_tcpc_info *mti)
{
	struct regmap *regmap = mti->tdata.regmap;
	unsigned int psm;
	u8 a[2];
	u16 alert;

	if (regmap_raw_read(regmap, TCPC_ALERT, a, sizeof(a)))
		return;
	alert = a[0] | a[1] << 8;
	if (!(alert & (TCPC_ALERT_POWER_STATUS | TCPC_ALERT_FAULT)))
		return;
	if (regmap_read(regmap, TCPC_POWER_STATUS_MASK, &psm))
		return;
	if (psm == 0xff || (alert & TCPC_ALERT_FAULT))
		mt6360_rp4_dump(mti, psm == 0xff ? "reset seen" : "fault alert", alert);
}

static irqreturn_t mt6360_irq(int irq, void *dev_id)
{
	struct mt6360_tcpc_info *mti = dev_id;

	mt6360_rp4_check(mti);

	return tcpci_irq(mti->tcpci);
}

/*
 * rp4pro PD 9 V: the hook the charging coordinator (rp4pro-dualchg) uses to
 * limit the sink to 5 V on a fault and to allow 9 V again after an unplug.
 */
static int mt6360_rp4_pd_5v(void *ctx, bool only_5v)
{
	struct mt6360_tcpc_info *mti = ctx;

	return tcpm_rp4pro_sink_5v_only(tcpci_get_tcpm_port(mti->tcpci), only_5v);
}

static int mt6360_tcpc_probe(struct platform_device *pdev)
{
	struct mt6360_tcpc_info *mti;
	int ret;

	mti = devm_kzalloc(&pdev->dev, sizeof(*mti), GFP_KERNEL);
	if (!mti)
		return -ENOMEM;

	mti->dev = &pdev->dev;

	mti->tdata.regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!mti->tdata.regmap) {
		dev_err(&pdev->dev, "Failed to get parent regmap\n");
		return -ENODEV;
	}

	mti->irq = platform_get_irq_byname(pdev, "PD_IRQB");
	if (mti->irq < 0)
		return mti->irq;

	mti->tdata.init = mt6360_tcpc_init;

	mti->vbus = devm_regulator_get_optional(&pdev->dev, "otg-vbus");
	if (IS_ERR(mti->vbus)) {
		ret = PTR_ERR(mti->vbus);
		if (ret != -ENODEV)
			return dev_err_probe(&pdev->dev, ret, "Failed to get otg-vbus supply\n");
		mti->vbus = NULL;
	} else {
		mti->tdata.set_vbus = mt6360_tcpc_set_vbus;
	}

	mti->tcpci = tcpci_register_port(&pdev->dev, &mti->tdata);
	if (IS_ERR(mti->tcpci)) {
		dev_err(&pdev->dev, "Failed to register tcpci port\n");
		return PTR_ERR(mti->tcpci);
	}

	/*
	 * rp4pro PD 9 V: before any PD message can arrive (no IRQ yet), the
	 * coordinator sets the sink to what it allows (5 V only until it has
	 * looked at the chargers).  Without it nothing would watch a 9 V
	 * contract, so the sink stays at 5 V.
	 */
	ret = rp4pro_dualchg_register_pd(dev_fwnode(&pdev->dev), mt6360_rp4_pd_5v, mti);
	if (ret) {
		tcpm_rp4pro_sink_5v_only(tcpci_get_tcpm_port(mti->tcpci), true);
		dev_info(mti->dev, "rp4pro: no charging coordinator (%d): PD sink 5 V only\n", ret);
	}

	ret = devm_request_threaded_irq(mti->dev, mti->irq, NULL, mt6360_irq, IRQF_ONESHOT,
					dev_name(&pdev->dev), mti);
	if (ret) {
		dev_err(mti->dev, "Failed to register irq\n");
		rp4pro_dualchg_unregister_pd(mti);
		tcpci_unregister_port(mti->tcpci);
		return ret;
	}

	/*
	 * chopin: tcpci_i2c_probe() unmasks the alerts it registered after wiring
	 * the IRQ up; this platform driver never did.  mt6360_tcpc_init() writes
	 * TCPC_ALERT_MASK = 0 ("write all alert to masked"), so the mask stayed at
	 * 0 and the TCPC never asserted PD_IRQB - which is exactly what the
	 * hardware showed: ALERT = 0x01 pending, ALERT_MASK = 0x00, and zero
	 * interrupts for the whole uptime.  Without alerts TCPM can do CC
	 * detection (it polls) but never sees a PD Source_Capabilities, so
	 * VBUS stays at 5 V.
	 *
	 * Unmask what tcpci_init() asks for.
	 *
	 * rp4pro: that includes TCPC_ALERT_POWER_STATUS.  tcpci_init() keeps
	 * its mask in the private tcpci->alert_mask, so the list is repeated
	 * here, and the chopin copy left out the bit tcpci_init() adds because
	 * tcpci_parse_config() always sets controls_vbus.  tcpci_init() also
	 * programs TCPC_POWER_STATUS_MASK = VBUS_PRES, so the TCPC raised the
	 * VBUS alert but never pulled PD_IRQB for it (ALERT_MASK 0x007d).
	 * tcpci_irq() handles a pending power-status bit whenever some other
	 * alert fires, which is enough next to a PD source (CC and RX alerts
	 * keep coming) but not when this port is the source of a plain USB
	 * device: after the OTG boost comes up nothing else interrupts, TCPM
	 * never sees VBUS, SRC_ATTACHED times out after tPSSourceOn and the
	 * port flaps; a stale "VBUS on" can then hold SRC_ATTACH_WAIT, which
	 * waits for vSafe0V.  This one alert carries both edges: VBUS
	 * present, and VBUS gone, which TCPM takes for vSafe0V on a TCPC
	 * without vbus_vsafe0v.
	 *
	 * Set irq_ready first: a TCPC reset handled from here on re-applies
	 * the mask in mt6360_tcpc_init(); one that raced this write is
	 * covered by the write itself.
	 */
	mti->irq_ready = true;
	ret = mt6360_tcpc_write16(mti->tdata.regmap, TCPC_ALERT_MASK,
				  MT6360_ALERT_MASK);
	if (ret) {
		dev_err(mti->dev, "Failed to unmask alerts\n");
		rp4pro_dualchg_unregister_pd(mti);
		tcpci_unregister_port(mti->tcpci);
		return ret;
	}
	dev_info(mti->dev, "alert mask 0x%04x (power status on)\n",
		 (unsigned int)MT6360_ALERT_MASK);
	mt6360_rp4_dump(mti, "baseline", 0);

	device_init_wakeup(&pdev->dev, true);
	platform_set_drvdata(pdev, mti);

	return 0;
}

static void mt6360_tcpc_remove(struct platform_device *pdev)
{
	struct mt6360_tcpc_info *mti = platform_get_drvdata(pdev);

	disable_irq(mti->irq);
	rp4pro_dualchg_unregister_pd(mti);
	tcpci_unregister_port(mti->tcpci);
	if (mti->vbus_on)
		regulator_disable(mti->vbus);
}

static int __maybe_unused mt6360_tcpc_suspend(struct device *dev)
{
	struct mt6360_tcpc_info *mti = dev_get_drvdata(dev);

	if (device_may_wakeup(dev))
		enable_irq_wake(mti->irq);

	return 0;
}

static int __maybe_unused mt6360_tcpc_resume(struct device *dev)
{
	struct mt6360_tcpc_info *mti = dev_get_drvdata(dev);

	if (device_may_wakeup(dev))
		disable_irq_wake(mti->irq);

	return 0;
}

static SIMPLE_DEV_PM_OPS(mt6360_tcpc_pm_ops, mt6360_tcpc_suspend, mt6360_tcpc_resume);

static const struct of_device_id __maybe_unused mt6360_tcpc_of_id[] = {
	{ .compatible = "mediatek,mt6360-tcpc", },
	{},
};
/* rp4pro bring-up: no modalias, loaded by hand (rp4pro_usb.config) */
/* MODULE_DEVICE_TABLE(of, mt6360_tcpc_of_id); */

static struct platform_driver mt6360_tcpc_driver = {
	.driver = {
		.name = "mt6360-tcpc",
		.pm = &mt6360_tcpc_pm_ops,
		.of_match_table = mt6360_tcpc_of_id,
	},
	.probe = mt6360_tcpc_probe,
	.remove = mt6360_tcpc_remove,
};
module_platform_driver(mt6360_tcpc_driver);

MODULE_AUTHOR("ChiYuan Huang <cy_huang@richtek.com>");
MODULE_DESCRIPTION("MT6360 USB Type-C Port Controller Interface Driver");
MODULE_LICENSE("GPL v2");
