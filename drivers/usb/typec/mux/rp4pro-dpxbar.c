// SPDX-License-Identifier: GPL-2.0-only
/*
 * Retroid Pocket 4 Pro: USB-C SuperSpeed lane crossbar at i2c6 0x50 as a
 * Type-C orientation switch + mode switch (rp4pro local).
 *
 * Stock Android (research/dp-altmode.md "Stage 0 results", FINDINGS D16):
 * - The chip answers on i2c6 0x50 only while GPIO112 ("dp-en") is high; with
 *   GPIO112 low every access NACKs (that is why stock's probe fails: it runs
 *   before the first attach).  Stock drives GPIO112 high while any partner
 *   is attached and low when detached; GPIO113 ("dp_pwr") is high from boot,
 *   never changed.
 * - The register file has no pointer: a read returns bytes 0.. from byte 0,
 *   a write stores its bytes from byte 0 on.  Stock (MediaTek usb_dp.c,
 *   PI3DPX1205A reference driver) reads 13 bytes with an SMBus I2C-block read
 *   at command 0 and writes bytes 0..N back with the changed ones.
 * - Power-on state, every attach (Mac or monitor, either polarity):
 *   13 12 20 02 00 07 07 07 07 e0 fc fc 71.  After DP Configure, pin C:
 *   polarity 0: 13 12 20 22 06 25 25 25 25 e0 fc fc 71 (CONF 2);
 *   polarity 1: 13 12 20 32 06 25 25 25 25 f3 fc fc 71 (CONF 3, B9 0xf3);
 *   a picture in both (stock flip capture).  Stock writes bytes 0..12 with
 *   CONF cleared and the lane bytes set, then bytes 0..3 with CONF; whether
 *   B9 = 0xf3 comes from that write or from the chip is not known, so this
 *   driver writes it (same end state either way).  The chip is INFERRED to
 *   be a PI3DPX1205A or register compatible (B0..B2 = 13 12 20).
 *
 * What this driver does (and nothing else):
 * - probe: GPIO113 output high (static, as stock), GPIO112 output low (the
 *   stock detached level), register the switch and the mux.  The chip is not
 *   addressed at probe, so probe never depends on it answering.
 * - orientation NORMAL / REVERSE (TCPM: a partner attached): GPIO112 high;
 *   the chip comes up at its power-on defaults.  Orientation NONE (detached):
 *   GPIO112 low.  GPIO112 is never toggled while a partner stays attached.
 * - mode DP pin C (or E, same lane map in the reference driver): normal =
 *   B3 CONF 2, B4 0x06, B5..B8 0x25, B9 0xe0; reverse = CONF 3, the same
 *   lane bytes, B9 0xf3 (both stock).
 * - mode SAFE / USB / anything else: the power-on defaults (B3 CONF 0,
 *   B4 0x00, B5..B8 0x07, B9 0xe0); nothing is written while the chip is
 *   known to be at its power-on defaults (stock writes nothing on a plain
 *   attach either).
 * - Writes as stock orders them: bytes 0..9 with CONF cleared and B4..B9
 *   set, then (DP only) bytes 0..3 with CONF; B0..B2 and the low nibble of
 *   B3 are written back as read, B10..B12 are never written; read back and
 *   compared.
 * - GPIO110/111 and the fusb304 / ptn36241g are not touched; nothing else on
 *   i2c6 is addressed.
 * - Errors are logged and never returned to the Type-C core: a crossbar
 *   problem must not abort a USB-C attach (charging, gadget, host).
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/string.h>
#include <linux/sysfs.h>
#include <linux/usb/typec_dp.h>
#include <linux/usb/typec_mux.h>

#define XBAR_NREGS		13	/* bytes 0..12, as stock reads them */
#define XBAR_NWRITE		10	/* bytes 0..9: B3 (CONF) and B4..B9 */
#define XBAR_NCONF		4	/* bytes 0..3: B3 (CONF) */
#define XBAR_B3			3
#define XBAR_B4			4
#define XBAR_CONF_SHIFT		4
#define XBAR_CONF_SAFE		0	/* power-on default */
#define XBAR_CONF_DP4		2	/* 4-lane DP + AUX, normal (stock, pin C) */
#define XBAR_CONF_DP4_FLIP	3	/* 4-lane DP + AUX, flipped (stock, pin C) */
#define XBAR_SETTLE_MS		20	/* after GPIO112 high, before any access */
#define XBAR_TRIES		3
#define XBAR_RETRY_MS		10

/* B4..B9 */
#define XBAR_NEQ		6
static const u8 xbar_eq_default[XBAR_NEQ] = { 0x00, 0x07, 0x07, 0x07, 0x07, 0xe0 };
static const u8 xbar_eq_dp[XBAR_NEQ] = { 0x06, 0x25, 0x25, 0x25, 0x25, 0xe0 };
static const u8 xbar_eq_dp_flip[XBAR_NEQ] = { 0x06, 0x25, 0x25, 0x25, 0x25, 0xf3 };

struct rp4pro_dpxbar {
	struct i2c_client *client;
	struct gpio_desc *enable;	/* GPIO112 */
	struct gpio_desc *power;	/* GPIO113 */
	struct typec_switch_dev *sw;
	struct typec_mux_dev *mux;
	struct mutex lock;		/* everything below + the chip */
	bool on;			/* GPIO112 driven high */
	bool at_default;		/* chip known to hold the power-on defaults */
	unsigned long on_jiffies;
	enum typec_orientation orientation;
	unsigned long mode;		/* last typec_mux_state mode */
	u8 conf;			/* CONF last written (0 = defaults) */
};

static const char *xbar_orient_name(enum typec_orientation o)
{
	switch (o) {
	case TYPEC_ORIENTATION_NORMAL:
		return "normal";
	case TYPEC_ORIENTATION_REVERSE:
		return "reverse";
	default:
		return "none";
	}
}

static const char *xbar_mode_name(bool dp, unsigned long mode)
{
	if (mode == TYPEC_STATE_SAFE)
		return "safe";
	if (mode == TYPEC_STATE_USB)
		return "usb";
	if (!dp)
		return "usb/other";
	switch (mode) {
	case TYPEC_DP_STATE_C:
		return "dp-c";
	case TYPEC_DP_STATE_D:
		return "dp-d";
	case TYPEC_DP_STATE_E:
		return "dp-e";
	default:
		return "dp-other";
	}
}

static void xbar_fmt(const u8 *b, int n, char *s, size_t len)
{
	int i, p = 0;

	s[0] = 0;
	for (i = 0; i < n; i++)
		p += scnprintf(s + p, len - p, i ? " %02x" : "%02x", b[i]);
}

/* the stock access: SMBus I2C-block read at command 0, 13 bytes */
static int xbar_read(struct rp4pro_dpxbar *x, u8 *b)
{
	int ret = i2c_smbus_read_i2c_block_data(x->client, 0, XBAR_NREGS, b);

	if (ret < 0)
		return ret;
	return ret == XBAR_NREGS ? 0 : -EIO;
}

static void xbar_settle(struct rp4pro_dpxbar *x)
{
	unsigned long ready = x->on_jiffies + msecs_to_jiffies(XBAR_SETTLE_MS);

	if (time_before(jiffies, ready))
		msleep(jiffies_to_msecs(ready - jiffies) + 1);
}

/* lock held, x->on: one read - write bytes 0..9 (CONF cleared) - write bytes 0..3 (CONF) - read back cycle */
static int xbar_program_once(struct rp4pro_dpxbar *x, u8 conf, const u8 *eq,
			     const char *why)
{
	struct device *dev = &x->client->dev;
	u8 b[XBAR_NREGS], w[XBAR_NWRITE], r[XBAR_NREGS];
	char s1[48], s2[48];
	int ret;

	ret = xbar_read(x, b);
	if (ret) {
		dev_err(dev, "%s: read failed (%d), nothing written\n", why, ret);
		return ret;
	}

	memcpy(w, b, XBAR_NWRITE);
	w[XBAR_B3] = (conf << XBAR_CONF_SHIFT) | (b[XBAR_B3] & 0x0f);
	memcpy(&w[XBAR_B4], eq, XBAR_NEQ);

	xbar_fmt(b, XBAR_NREGS, s1, sizeof(s1));
	if (!memcmp(w, b, XBAR_NWRITE)) {
		dev_info(dev, "%s: CONF %u already set, nothing written (%s)\n",
			 why, conf, s1);
		return 0;
	}

	/* 1: bytes 0..9 with CONF cleared (safe) and the lane bytes */
	w[XBAR_B3] &= 0x0f;
	ret = i2c_master_send(x->client, (const char *)w, XBAR_NWRITE);
	if (ret != XBAR_NWRITE) {
		dev_err(dev, "%s: write failed (%d), chip was %s\n", why, ret, s1);
		return ret < 0 ? ret : -EIO;
	}
	/* 2: bytes 0..3 with CONF */
	w[XBAR_B3] |= conf << XBAR_CONF_SHIFT;
	if (conf != XBAR_CONF_SAFE) {
		ret = i2c_master_send(x->client, (const char *)w, XBAR_NCONF);
		if (ret != XBAR_NCONF) {
			dev_err(dev, "%s: CONF write failed (%d)\n", why, ret);
			return ret < 0 ? ret : -EIO;
		}
	}

	ret = xbar_read(x, r);
	if (ret) {
		dev_err(dev, "%s: written, read-back failed (%d)\n", why, ret);
		return ret;
	}

	xbar_fmt(r, XBAR_NREGS, s2, sizeof(s2));
	if (memcmp(&r[XBAR_B3], &w[XBAR_B3], XBAR_NWRITE - XBAR_B3)) {
		dev_err(dev, "%s: read-back differs from the write: was %s, now %s\n",
			why, s1, s2);
		return -EIO;
	}

	dev_info(dev, "%s: CONF %u, B3..B9 = %02x %02x %02x %02x %02x %02x %02x written; was %s, now %s\n",
		 why, conf, w[3], w[4], w[5], w[6], w[7], w[8], w[9], s1, s2);
	return 0;
}

static int xbar_program(struct rp4pro_dpxbar *x, u8 conf, const u8 *eq,
			const char *why)
{
	int i, ret = -EIO;

	xbar_settle(x);
	for (i = 0; i < XBAR_TRIES; i++) {
		if (i)
			msleep(XBAR_RETRY_MS);
		ret = xbar_program_once(x, conf, eq, why);
		if (!ret) {
			x->conf = conf;
			x->at_default = conf == XBAR_CONF_SAFE;
			return 0;
		}
	}
	dev_err(&x->client->dev, "%s: CONF %u NOT set after %d tries (%d)\n",
		why, conf, XBAR_TRIES, ret);
	return ret;
}

static int xbar_sw_set(struct typec_switch_dev *sw,
		       enum typec_orientation orientation)
{
	struct rp4pro_dpxbar *x = typec_switch_get_drvdata(sw);
	struct device *dev = &x->client->dev;

	mutex_lock(&x->lock);
	if (orientation == TYPEC_ORIENTATION_NONE) {
		if (x->on) {
			gpiod_set_value_cansleep(x->enable, 0);
			dev_info(dev, "detached: GPIO112 low, crossbar off\n");
		}
		x->on = false;
		x->at_default = false;
		x->conf = XBAR_CONF_SAFE;
	} else if (!x->on) {
		gpiod_set_value_cansleep(x->enable, 1);
		x->on = true;
		x->on_jiffies = jiffies;
		x->at_default = true;
		x->conf = XBAR_CONF_SAFE;
		dev_info(dev, "attached, orientation %s: GPIO112 high, crossbar on (power-on defaults)\n",
			 xbar_orient_name(orientation));
	} else if (orientation != x->orientation) {
		dev_warn(dev, "orientation %s -> %s while attached (GPIO112 stays high)\n",
			 xbar_orient_name(x->orientation),
			 xbar_orient_name(orientation));
	}
	x->orientation = orientation;
	mutex_unlock(&x->lock);

	return 0;
}

static int xbar_mux_set(struct typec_mux_dev *mux, struct typec_mux_state *state)
{
	struct rp4pro_dpxbar *x = typec_mux_get_drvdata(mux);
	struct device *dev = &x->client->dev;
	bool dp = state->alt && state->alt->svid == USB_TYPEC_DP_SID;
	unsigned long mode = state->mode;
	const char *name = xbar_mode_name(dp, mode);

	mutex_lock(&x->lock);
	x->mode = mode;

	if (!x->on) {
		dev_dbg(dev, "mode %s while detached: nothing written\n", name);
		goto out;
	}

	if (dp && (mode == TYPEC_DP_STATE_C || mode == TYPEC_DP_STATE_E)) {
		if (x->orientation == TYPEC_ORIENTATION_REVERSE) {
			dev_info(dev, "%s, orientation reverse: CONF 3, B9 0xf3 (stock flip capture)\n",
				 name);
			xbar_program(x, XBAR_CONF_DP4_FLIP, xbar_eq_dp_flip, name);
		} else {
			xbar_program(x, XBAR_CONF_DP4, xbar_eq_dp, name);
		}
		goto out;
	}

	if (dp && mode >= TYPEC_STATE_MODAL)
		dev_warn(dev, "%s: no stock crossbar setting for this pin assignment, keeping the power-on defaults (no DP lanes)\n",
			 name);

	if (x->at_default)
		dev_info(dev, "mode %s: crossbar at its power-on defaults, nothing written\n",
			 name);
	else
		xbar_program(x, XBAR_CONF_SAFE, xbar_eq_default, name);
out:
	mutex_unlock(&x->lock);

	return 0;
}

static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct rp4pro_dpxbar *x = dev_get_drvdata(dev);
	ssize_t n;

	mutex_lock(&x->lock);
	n = sysfs_emit(buf, "enable(GPIO112)=%d power(GPIO113)=%d orientation=%s mode=%lu conf=%u at_default=%d\n",
		       x->on, x->power ? 1 : -1, xbar_orient_name(x->orientation),
		       x->mode, x->conf, x->at_default);
	mutex_unlock(&x->lock);

	return n;
}
static DEVICE_ATTR_RO(state);

/* the stock read (I2C-block read at command 0, 13 bytes), only while on */
static ssize_t regs_show(struct device *dev, struct device_attribute *attr,
			 char *buf)
{
	struct rp4pro_dpxbar *x = dev_get_drvdata(dev);
	u8 b[XBAR_NREGS];
	char s[48];
	ssize_t n;
	int ret;

	mutex_lock(&x->lock);
	if (!x->on) {
		n = sysfs_emit(buf, "off (GPIO112 low, chip not addressed)\n");
	} else {
		xbar_settle(x);
		ret = xbar_read(x, b);
		if (ret) {
			n = sysfs_emit(buf, "read error %d\n", ret);
		} else {
			xbar_fmt(b, XBAR_NREGS, s, sizeof(s));
			n = sysfs_emit(buf, "%s\n", s);
		}
	}
	mutex_unlock(&x->lock);

	return n;
}
static DEVICE_ATTR_ADMIN_RO(regs);

static struct attribute *rp4pro_dpxbar_attrs[] = {
	&dev_attr_state.attr,
	&dev_attr_regs.attr,
	NULL
};
ATTRIBUTE_GROUPS(rp4pro_dpxbar);

/* -EPROBE_DEFER is passed up; any other error leaves that GPIO unused */
static int xbar_get_gpio(struct device *dev, const char *con, int level,
			 struct gpio_desc **out)
{
	struct gpio_desc *d = devm_gpiod_get(dev, con, GPIOD_ASIS);
	int dir, val, ret;

	*out = NULL;
	if (IS_ERR(d)) {
		if (PTR_ERR(d) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		dev_err(dev, "%s-gpios: %ld, crossbar %s NOT driven\n", con,
			PTR_ERR(d), con);
		return 0;
	}
	dir = gpiod_get_direction(d);
	val = gpiod_get_value_cansleep(d);
	ret = gpiod_direction_output(d, level);
	dev_info(dev, "%s-gpios: boot state %s %d -> output %d (%d)\n", con,
		 dir == 0 ? "output" : dir == 1 ? "input" : "unknown", val,
		 level, ret);
	if (ret)
		return 0;
	*out = d;
	return 0;
}

static int rp4pro_dpxbar_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct typec_switch_desc sw_desc = { };
	struct typec_mux_desc mux_desc = { };
	struct rp4pro_dpxbar *x;
	int ret;

	x = devm_kzalloc(dev, sizeof(*x), GFP_KERNEL);
	if (!x)
		return -ENOMEM;
	x->client = client;
	mutex_init(&x->lock);
	x->orientation = TYPEC_ORIENTATION_NONE;
	i2c_set_clientdata(client, x);

	/* GPIO113 first (stock: high from boot), then GPIO112 low (detached) */
	ret = xbar_get_gpio(dev, "power", 1, &x->power);
	if (ret)
		return ret;
	ret = xbar_get_gpio(dev, "enable", 0, &x->enable);
	if (ret)
		return ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C |
				     I2C_FUNC_SMBUS_READ_I2C_BLOCK))
		dev_err(dev, "adapter lacks I2C / I2C-block read: chip accesses will fail\n");

	sw_desc.drvdata = x;
	sw_desc.fwnode = dev_fwnode(dev);
	sw_desc.set = xbar_sw_set;
	x->sw = typec_switch_register(dev, &sw_desc);
	if (IS_ERR(x->sw))
		return dev_err_probe(dev, PTR_ERR(x->sw), "typec switch\n");

	mux_desc.drvdata = x;
	mux_desc.fwnode = dev_fwnode(dev);
	mux_desc.set = xbar_mux_set;
	x->mux = typec_mux_register(dev, &mux_desc);
	if (IS_ERR(x->mux)) {
		typec_switch_unregister(x->sw);
		return dev_err_probe(dev, PTR_ERR(x->mux), "typec mux\n");
	}

	dev_info(dev, "ready: orientation switch + mode switch; chip not addressed until a partner attaches (GPIO112 high)\n");
	return 0;
}

static void rp4pro_dpxbar_remove(struct i2c_client *client)
{
	struct rp4pro_dpxbar *x = i2c_get_clientdata(client);

	typec_mux_unregister(x->mux);
	typec_switch_unregister(x->sw);
	gpiod_set_value_cansleep(x->enable, 0);
}

static const struct of_device_id rp4pro_dpxbar_of_match[] = {
	{ .compatible = "retroid,rp4pro-dpxbar" },
	{ }
};
MODULE_DEVICE_TABLE(of, rp4pro_dpxbar_of_match);

static struct i2c_driver rp4pro_dpxbar_driver = {
	.driver = {
		.name = "rp4pro-dpxbar",
		.of_match_table = rp4pro_dpxbar_of_match,
		.dev_groups = rp4pro_dpxbar_groups,
		.suppress_bind_attrs = true,
	},
	.probe = rp4pro_dpxbar_probe,
	.remove = rp4pro_dpxbar_remove,
};
module_i2c_driver(rp4pro_dpxbar_driver);

MODULE_DESCRIPTION("Retroid Pocket 4 Pro USB-C DP crossbar (i2c6 0x50) switch + mux");
MODULE_LICENSE("GPL");
