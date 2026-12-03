// SPDX-License-Identifier: GPL-2.0
/*
 * Power off through the MediaTek MT6359 PMIC power-hold bit.
 *
 * Retroid Pocket 4 Pro (MT6893): the stock 4.19 kernel powers off from
 * mt6358_power_off(), pm_power_off set by mt6358_probe(), which only clears
 * RG_PWRHOLD (PPCCTL0 bit 0, PMIC address 0xa08) through the PMIC wrapper.
 * The RTC/BBPU path (mt_power_off) is only installed with the DT property
 * "apply-lpsd-solution", which the RP4 tree does not have. ATF's PSCI
 * SYSTEM_OFF clears the same bit (after clearing two smart-reset bits).
 *
 * This handler does what the stock kernel does, from the kernel, ahead of the
 * PSCI fallback, and logs the PMIC power-on/off status registers at probe so
 * the reason for an unwanted restart (charger, power key) can be read on the
 * next boot. If the power key is still held it waits, bounded, for its
 * release: the PMIC powers back on when PWRHOLD drops with the key pressed.
 */

#include <linux/delay.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/reboot.h>
#include <linux/regmap.h>

#define MT6359_PONSTS		0x00c	/* power-on reason (preloader log name) */
#define MT6359_POFFSTS		0x00e	/* power-off reason (preloader log name) */
#define MT6359_TOPSTATUS	0x02a	/* bit 1: PWRKEY debounced, 0 = pressed */
#define MT6359_TOPSTATUS_PWRKEY	BIT(1)
#define MT6359_PPCCTL0		0xa08
#define MT6359_RG_PWRHOLD	BIT(0)
#define MT6359_STRUP_A12	0xa12	/* ATF clears bits 9/10 (smart reset) */

#define PWRKEY_WAIT_MS		8000

struct mt6359_pwrc {
	struct device *dev;
	struct regmap *regmap;
};

static bool mt6359_pwrkey_pressed(struct mt6359_pwrc *pwrc)
{
	unsigned int val;

	if (regmap_read(pwrc->regmap, MT6359_TOPSTATUS, &val))
		return false;
	return !(val & MT6359_TOPSTATUS_PWRKEY);
}

static int mt6359_do_pwroff(struct sys_off_data *data)
{
	struct mt6359_pwrc *pwrc = data->cb_data;
	unsigned int val = 0;
	int waited = 0;
	int ret;

	while (mt6359_pwrkey_pressed(pwrc) && waited < PWRKEY_WAIT_MS) {
		if (!waited)
			dev_emerg(pwrc->dev, "power key held, waiting for release\n");
		mdelay(20);
		waited += 20;
	}
	if (waited)
		dev_emerg(pwrc->dev, "power key %s after %d ms\n",
			  mt6359_pwrkey_pressed(pwrc) ? "still held" : "released",
			  waited);

	dev_emerg(pwrc->dev, "clearing RG_PWRHOLD\n");
	ret = regmap_update_bits(pwrc->regmap, MT6359_PPCCTL0,
				 MT6359_RG_PWRHOLD, 0);
	if (ret)
		dev_emerg(pwrc->dev, "PWRHOLD write failed: %d\n", ret);

	/* The PMIC cuts the rails within a few ms. Still here: say why. */
	mdelay(1000);

	regmap_read(pwrc->regmap, MT6359_PPCCTL0, &val);
	dev_emerg(pwrc->dev, "still powered 1 s after PWRHOLD clear: PPCCTL0=0x%x pwrkey=%d; trying next handler\n",
		  val, mt6359_pwrkey_pressed(pwrc));

	return NOTIFY_DONE;
}

static void mt6359_log_status(struct mt6359_pwrc *pwrc)
{
	unsigned int pon = 0, poff = 0, ppc = 0, strup = 0, top = 0;

	regmap_read(pwrc->regmap, MT6359_PONSTS, &pon);
	regmap_read(pwrc->regmap, MT6359_POFFSTS, &poff);
	regmap_read(pwrc->regmap, MT6359_PPCCTL0, &ppc);
	regmap_read(pwrc->regmap, MT6359_STRUP_A12, &strup);
	regmap_read(pwrc->regmap, MT6359_TOPSTATUS, &top);
	dev_info(pwrc->dev,
		 "PONSTS=0x%x POFFSTS=0x%x PPCCTL0=0x%x [0xa12]=0x%x TOPSTATUS=0x%x\n",
		 pon, poff, ppc, strup, top);
}

static int mt6359_pwrc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct platform_device *pmic;
	struct mt6359_pwrc *pwrc;
	struct device_node *np;
	int ret;

	pwrc = devm_kzalloc(dev, sizeof(*pwrc), GFP_KERNEL);
	if (!pwrc)
		return -ENOMEM;
	pwrc->dev = dev;

	np = of_parse_phandle(dev->of_node, "mediatek,pwrap-pmic", 0);
	if (!np)
		return dev_err_probe(dev, -ENODEV, "no mediatek,pwrap-pmic\n");
	pmic = of_find_device_by_node(np);
	of_node_put(np);
	if (!pmic)
		return -EPROBE_DEFER;
	/* The MT6359 MFD uses its parent's (pwrap) regmap, as mt6397-core. */
	pwrc->regmap = pmic->dev.parent ?
		       dev_get_regmap(pmic->dev.parent, NULL) : NULL;
	put_device(&pmic->dev);
	if (!pwrc->regmap)
		return -EPROBE_DEFER;

	mt6359_log_status(pwrc);

	/*
	 * Default priority: registered at probe, so it runs before the legacy
	 * pm_power_off (PSCI SYSTEM_OFF) that do_kernel_power_off() appends at
	 * the same priority, which stays as the fallback.
	 */
	ret = devm_register_sys_off_handler(dev, SYS_OFF_MODE_POWER_OFF,
					    SYS_OFF_PRIO_DEFAULT,
					    mt6359_do_pwroff, pwrc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register power-off handler\n");

	return 0;
}

static const struct of_device_id mt6359_pwrc_dt_match[] = {
	{ .compatible = "mediatek,mt6359-pwrc" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6359_pwrc_dt_match);

static struct platform_driver mt6359_pwrc_driver = {
	.probe = mt6359_pwrc_probe,
	.driver = {
		.name = "mt6359-pwrc",
		.of_match_table = mt6359_pwrc_dt_match,
	},
};
module_platform_driver(mt6359_pwrc_driver);

MODULE_DESCRIPTION("Power-off driver for the MT6359 PMIC (RG_PWRHOLD)");
MODULE_LICENSE("GPL");
