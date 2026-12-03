// SPDX-License-Identifier: GPL-2.0-only
/*
 * Retroid Pocket 4 Pro built-in gamepad (MCU on a UART).
 *
 * The controls are scanned by a small MCU that talks to the SoC over a UART at
 * 115200 8N1 with no flow control. Every frame in both directions is
 *
 *   A5 D3 5A 3D | seq | cmd | len (u16 LE) | payload[len] | xor
 *
 * where xor covers seq through the end of the payload.
 *
 * MCU -> host:
 *   cmd 0x02, len 14: input report. u16 BE button bitmap, then six s16 LE axes
 *                     (L2, R2, LX, LY, RX, RY). Triggers rest high and drop when
 *                     pressed.
 *   cmd 0x01:         control. payload[0] = 0x01 ready (repeated until the host
 *                     sends the report config), 0x02 version string, 0x06 app
 *                     flash size (host acks with 0x02), 0x07 asks screen state.
 *
 * Host -> MCU (cmd 0x01, payload[0] = command):
 *   05 01 <u32 BE 5> <u32 BE interval>  report config
 *   06                                  get version
 *   07 01 / 07 02                       screen on / off
 *   02                                  ack flash-size message
 *
 * Protocol recovered from the vendor userspace driver for interoperability.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/input.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>
#include <linux/serdev.h>
#include <linux/unaligned.h>

#define RPG_BAUD		115200
#define RPG_HDR_LEN		8	/* magic(4) seq cmd len(2) */
#define RPG_MAX_PAYLOAD		299
#define RPG_BUF_LEN		(RPG_HDR_LEN + RPG_MAX_PAYLOAD + 1)

#define RPG_CMD_CTRL		0x01
#define RPG_CMD_INPUT		0x02
#define RPG_INPUT_LEN		14

#define RPG_CTRL_READY		0x01
#define RPG_CTRL_VERSION	0x02
#define RPG_CTRL_FLASH_SIZE	0x06
#define RPG_CTRL_SCREEN_REQ	0x07

#define RPG_REQ_ACK		0x02
#define RPG_REQ_CONFIG		0x05
#define RPG_REQ_VERSION		0x06
#define RPG_REQ_SCREEN		0x07

/* Raw ranges observed on the device. */
#define RPG_STICK_MAX		1400
#define RPG_STICK_FUZZ		4
#define RPG_STICK_FLAT		0	/* the driver applies the deadzone itself */
#define RPG_RECENTER_STILL	16	/* "nearly unchanged": max drift in the window */
#define RPG_RECENTER_MS		3000	/* stillness needed before adopting a center */
#define RPG_RECENTER_LIMIT	400	/* never move a center further than this */
#define RPG_TRIG_REST		1830	/* raw value with the trigger released */
#define RPG_TRIG_RANGE		1500	/* rest - fully pressed, rounded up */
#define RPG_TRIG_FLAT		40

/*
 * Software stick calibration.  Both sticks of the unit under test rest off
 * center (the right one drifts mechanically), so the driver subtracts a
 * per-stick center and applies a radial deadzone, rescaling the rest of the
 * travel to the full range.  All three parameters are writable at runtime
 * under /sys/module/retroid_pocket_gamepad/parameters/.
 */
static unsigned int deadzone_left = 64;
module_param(deadzone_left, uint, 0644);
MODULE_PARM_DESC(deadzone_left, "Left stick radial deadzone, raw units of 1400 (default 64)");

static unsigned int deadzone_right = 96;
module_param(deadzone_right, uint, 0644);
MODULE_PARM_DESC(deadzone_right, "Right stick radial deadzone, raw units of 1400 (default 96)");

static bool auto_recenter = true;
module_param(auto_recenter, bool, 0644);
MODULE_PARM_DESC(auto_recenter,
		 "Adopt a stick's resting position as its center after 3 s of stillness within 2x deadzone");

static const u8 rpg_magic[4] = { 0xa5, 0xd3, 0x5a, 0x3d };

static unsigned int report_interval = 4;
module_param(report_interval, uint, 0444);
MODULE_PARM_DESC(report_interval, "Report interval sent to the MCU (vendor default 4)");

static bool invert_y = true;
module_param(invert_y, bool, 0444);
MODULE_PARM_DESC(invert_y, "Invert stick Y axes (vendor driver negates them)");

/*
 * Left stick X comes from the MCU reversed on the RP4 Pro (measured: left =
 * +1323, right = -1184).  The right stick X has not been measured yet; it
 * gets its own switch with the same default.
 */
static bool invert_x = true;
module_param(invert_x, bool, 0444);
MODULE_PARM_DESC(invert_x, "Invert left stick X axis (MCU reports it reversed)");

static bool invert_rx = true;
module_param(invert_rx, bool, 0444);
MODULE_PARM_DESC(invert_rx, "Invert right stick X axis (default as invert_x; unverified on hardware)");

/*
 * Button bitmap, bit 15 first.  The bit names are the printed labels; the
 * face buttons are in Nintendo layout (A right, B bottom, X top, Y left), and
 * the codes are positional per the Linux gamepad spec
 * (Documentation/input/gamepad.rst): B -> SOUTH, A -> EAST, Y -> WEST,
 * X -> NORTH.  (The vendor table mapped B -> EAST, A -> SOUTH.)
 */
static const unsigned int rpg_buttons[16] = {
	BTN_SOUTH,	/* 15  B (bottom) */
	BTN_EAST,	/* 14  A (right) */
	BTN_WEST,	/* 13  Y (left) */
	BTN_NORTH,	/* 12  X (top) */
	BTN_DPAD_RIGHT,	/* 11 */
	BTN_DPAD_LEFT,	/* 10 */
	BTN_DPAD_DOWN,	/*  9 */
	BTN_DPAD_UP,	/*  8 */
	KEY_BACK,	/*  7  Back */
	BTN_MODE,	/*  6  Home */
	BTN_THUMBR,	/*  5  R3 */
	BTN_THUMBL,	/*  4  L3 */
	BTN_START,	/*  3 */
	BTN_SELECT,	/*  2 */
	BTN_TR,		/*  1  R1 */
	BTN_TL,		/*  0  L1 */
};

struct rpg_stick {
	const char *name;
	int cx, cy;		/* adopted center, report coordinates */
	int rx, ry;		/* reference sample of the current still window */
	long sx, sy;		/* sums over the still window */
	unsigned int n;
	unsigned long t0;	/* jiffies at the start of the still window */
};

struct rpg {
	struct serdev_device *serdev;
	struct input_dev *input;
	struct gpio_desc *power_gpio;
	struct regulator *vcc;

	struct mutex tx_lock;	/* serialises frame building and writes */
	u8 tx_seq;

	u8 rx_buf[RPG_BUF_LEN];
	size_t rx_len;
	bool configured;
	struct rpg_stick left, right;
};

static int rpg_send(struct rpg *rpg, const u8 *payload, u16 len)
{
	u8 frame[RPG_HDR_LEN + 16 + 1];
	u8 x = 0;
	size_t i, total = RPG_HDR_LEN + len + 1;
	int ret;

	if (len > 16)
		return -EINVAL;

	mutex_lock(&rpg->tx_lock);
	if (++rpg->tx_seq == 0)
		rpg->tx_seq = 1;	/* vendor host seq runs 1..255 */

	memcpy(frame, rpg_magic, sizeof(rpg_magic));
	frame[4] = rpg->tx_seq;
	frame[5] = RPG_CMD_CTRL;
	put_unaligned_le16(len, &frame[6]);
	memcpy(&frame[RPG_HDR_LEN], payload, len);
	for (i = 4; i < RPG_HDR_LEN + len; i++)
		x ^= frame[i];
	frame[RPG_HDR_LEN + len] = x;

	ret = serdev_device_write(rpg->serdev, frame, total, HZ);
	mutex_unlock(&rpg->tx_lock);

	return ret < 0 ? ret : 0;
}

static void rpg_configure(struct rpg *rpg)
{
	/* "05 01 <u32 BE 5> <u32 BE interval>", 10 bytes, as the vendor sends it. */
	u8 cfg[10] = { RPG_REQ_CONFIG, 0x01 };
	static const u8 ver[1] = { RPG_REQ_VERSION };
	static const u8 scr[2] = { RPG_REQ_SCREEN, 0x01 };

	put_unaligned_be32(5, &cfg[2]);
	put_unaligned_be32(report_interval, &cfg[6]);

	rpg_send(rpg, cfg, sizeof(cfg));
	rpg_send(rpg, ver, sizeof(ver));
	rpg_send(rpg, scr, sizeof(scr));
	rpg->configured = true;
}

static void rpg_handle_ctrl(struct rpg *rpg, const u8 *p, u16 len)
{
	static const u8 ack[1] = { RPG_REQ_ACK };
	static const u8 scr[2] = { RPG_REQ_SCREEN, 0x01 };

	if (!len)
		return;

	switch (p[0]) {
	case RPG_CTRL_READY:
		if (!rpg->configured)
			dev_dbg(&rpg->serdev->dev, "MCU ready, configuring\n");
		rpg_configure(rpg);
		break;
	case RPG_CTRL_VERSION:
		dev_info(&rpg->serdev->dev, "MCU firmware %.*s\n",
			 (int)min_t(u16, len - 1, 64), p + 1);
		break;
	case RPG_CTRL_FLASH_SIZE:
		rpg_send(rpg, ack, sizeof(ack));
		break;
	case RPG_CTRL_SCREEN_REQ:
		rpg_send(rpg, scr, sizeof(scr));
		break;
	default:
		dev_dbg(&rpg->serdev->dev, "ctrl 0x%02x len %u\n", p[0], len);
		break;
	}
}

static void rpg_stick_window_reset(struct rpg_stick *st, int x, int y)
{
	st->rx = x;
	st->ry = y;
	st->sx = 0;
	st->sy = 0;
	st->n = 0;
	st->t0 = jiffies;
}

/*
 * Slow auto-recenter: while the stick stays within 2x deadzone of its center
 * and moves less than RPG_RECENTER_STILL for RPG_RECENTER_MS, adopt the mean
 * position of that window as the new center.  Any larger movement restarts
 * the window.
 */
static void rpg_stick_track(struct rpg *rpg, struct rpg_stick *st, int x, int y,
			    unsigned int dz)
{
	long dx = x - st->cx, dy = y - st->cy;
	long lim = 2L * dz;
	int nx, ny;

	if (!READ_ONCE(auto_recenter) || !dz ||
	    dx * dx + dy * dy > lim * lim ||
	    abs(x - st->rx) > RPG_RECENTER_STILL ||
	    abs(y - st->ry) > RPG_RECENTER_STILL) {
		rpg_stick_window_reset(st, x, y);
		return;
	}

	st->sx += x;
	st->sy += y;
	st->n++;
	if (time_before(jiffies, st->t0 + msecs_to_jiffies(RPG_RECENTER_MS)) || !st->n)
		return;

	nx = clamp_t(int, st->sx / (long)st->n, -RPG_RECENTER_LIMIT, RPG_RECENTER_LIMIT);
	ny = clamp_t(int, st->sy / (long)st->n, -RPG_RECENTER_LIMIT, RPG_RECENTER_LIMIT);
	if (abs(nx - st->cx) > 2 || abs(ny - st->cy) > 2) {
		dev_info_ratelimited(&rpg->serdev->dev,
				     "%s stick center (%d,%d) -> (%d,%d)\n",
				     st->name, st->cx, st->cy, nx, ny);
		st->cx = nx;
		st->cy = ny;
	}
	rpg_stick_window_reset(st, x, y);
}

/* Center, radial deadzone, rescale to the full range. */
static void rpg_stick_report(struct rpg *rpg, struct rpg_stick *st,
			     unsigned int code_x, unsigned int code_y,
			     int x, int y, unsigned int dz)
{
	long dx, dy, mag, span;

	dz = min_t(unsigned int, dz, RPG_STICK_MAX - 1);
	rpg_stick_track(rpg, st, x, y, dz);

	dx = x - st->cx;
	dy = y - st->cy;
	mag = int_sqrt(dx * dx + dy * dy);
	if (mag <= dz) {
		dx = 0;
		dy = 0;
	} else {
		span = RPG_STICK_MAX - dz;
		dx = dx * min_t(long, mag - dz, span) * RPG_STICK_MAX / (span * mag);
		dy = dy * min_t(long, mag - dz, span) * RPG_STICK_MAX / (span * mag);
	}
	input_report_abs(rpg->input, code_x, clamp_t(int, dx, -RPG_STICK_MAX, RPG_STICK_MAX));
	input_report_abs(rpg->input, code_y, clamp_t(int, dy, -RPG_STICK_MAX, RPG_STICK_MAX));
}

static void rpg_handle_input(struct rpg *rpg, const u8 *p)
{
	struct input_dev *input = rpg->input;
	u16 bits = get_unaligned_be16(p);
	s16 l2 = get_unaligned_le16(p + 2);
	s16 r2 = get_unaligned_le16(p + 4);
	s16 lx = get_unaligned_le16(p + 6);
	s16 ly = get_unaligned_le16(p + 8);
	s16 rx = get_unaligned_le16(p + 10);
	s16 ry = get_unaligned_le16(p + 12);
	int i;

	for (i = 0; i < 16; i++)
		input_report_key(input, rpg_buttons[i], bits & BIT(15 - i));

	rpg_stick_report(rpg, &rpg->left, ABS_X, ABS_Y, invert_x ? -lx : lx,
			 invert_y ? -ly : ly,
			 READ_ONCE(deadzone_left));
	rpg_stick_report(rpg, &rpg->right, ABS_RX, ABS_RY, invert_rx ? -rx : rx,
			 invert_y ? -ry : ry,
			 READ_ONCE(deadzone_right));
	input_report_abs(input, ABS_Z, clamp_t(int, RPG_TRIG_REST - l2, 0, RPG_TRIG_RANGE));
	input_report_abs(input, ABS_RZ, clamp_t(int, RPG_TRIG_REST - r2, 0, RPG_TRIG_RANGE));
	input_sync(input);
}

static void rpg_handle_frame(struct rpg *rpg, u8 cmd, const u8 *p, u16 len)
{
	switch (cmd) {
	case RPG_CMD_INPUT:
		if (len >= RPG_INPUT_LEN)
			rpg_handle_input(rpg, p);
		break;
	case RPG_CMD_CTRL:
		rpg_handle_ctrl(rpg, p, len);
		break;
	default:
		break;
	}
}

/* Drop bytes up to the next possible frame start. */
static void rpg_resync(struct rpg *rpg, size_t from)
{
	size_t i;

	for (i = from; i < rpg->rx_len; i++)
		if (rpg->rx_buf[i] == rpg_magic[0])
			break;
	memmove(rpg->rx_buf, rpg->rx_buf + i, rpg->rx_len - i);
	rpg->rx_len -= i;
}

static size_t rpg_receive(struct serdev_device *serdev, const u8 *data,
			  size_t count)
{
	struct rpg *rpg = serdev_device_get_drvdata(serdev);
	size_t used = 0;

	while (used < count) {
		size_t n = min(count - used, sizeof(rpg->rx_buf) - rpg->rx_len);

		memcpy(rpg->rx_buf + rpg->rx_len, data + used, n);
		rpg->rx_len += n;
		used += n;

		for (;;) {
			u16 len;
			size_t total, i;
			u8 x = 0;

			if (rpg->rx_len < sizeof(rpg_magic))
				break;
			if (memcmp(rpg->rx_buf, rpg_magic, sizeof(rpg_magic))) {
				rpg_resync(rpg, 1);
				continue;
			}
			if (rpg->rx_len < RPG_HDR_LEN)
				break;
			len = get_unaligned_le16(&rpg->rx_buf[6]);
			if (len > RPG_MAX_PAYLOAD) {
				rpg_resync(rpg, 1);
				continue;
			}
			total = RPG_HDR_LEN + len + 1;
			if (rpg->rx_len < total)
				break;

			for (i = 4; i < total - 1; i++)
				x ^= rpg->rx_buf[i];
			if (x == rpg->rx_buf[total - 1]) {
				rpg_handle_frame(rpg, rpg->rx_buf[5],
						 &rpg->rx_buf[RPG_HDR_LEN], len);
				rpg_resync(rpg, total);
			} else {
				dev_dbg(&serdev->dev, "bad checksum\n");
				rpg_resync(rpg, 1);
			}
		}

		/* Buffer full of garbage that never synced: start over. */
		if (rpg->rx_len == sizeof(rpg->rx_buf))
			rpg->rx_len = 0;
	}

	return count;
}

static const struct serdev_device_ops rpg_serdev_ops = {
	.receive_buf = rpg_receive,
	.write_wakeup = serdev_device_write_wakeup,
};

static void rpg_power_off(void *data)
{
	struct rpg *rpg = data;

	gpiod_set_value_cansleep(rpg->power_gpio, 0);
	if (rpg->vcc)
		regulator_disable(rpg->vcc);
}

static int rpg_probe(struct serdev_device *serdev)
{
	struct device *dev = &serdev->dev;
	struct input_dev *input;
	struct rpg *rpg;
	int i, ret;

	rpg = devm_kzalloc(dev, sizeof(*rpg), GFP_KERNEL);
	if (!rpg)
		return -ENOMEM;

	rpg->serdev = serdev;
	rpg->left.name = "left";
	rpg->right.name = "right";
	rpg->left.t0 = jiffies;
	rpg->right.t0 = jiffies;
	mutex_init(&rpg->tx_lock);
	serdev_device_set_drvdata(serdev, rpg);

	rpg->vcc = devm_regulator_get_optional(dev, "vcc");
	if (IS_ERR(rpg->vcc)) {
		if (PTR_ERR(rpg->vcc) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(rpg->vcc), "vcc\n");
		rpg->vcc = NULL;
	}
	rpg->power_gpio = devm_gpiod_get_optional(dev, "power", GPIOD_OUT_LOW);
	if (IS_ERR(rpg->power_gpio))
		return dev_err_probe(dev, PTR_ERR(rpg->power_gpio), "power gpio\n");

	if (rpg->vcc) {
		ret = regulator_enable(rpg->vcc);
		if (ret)
			return ret;
	}
	gpiod_set_value_cansleep(rpg->power_gpio, 1);
	ret = devm_add_action_or_reset(dev, rpg_power_off, rpg);
	if (ret)
		return ret;

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;
	rpg->input = input;

	input->name = "Retroid Pocket Controller";
	input->phys = "serial0/input0";
	input->id.bustype = BUS_HOST;
	input->id.vendor = 0x2022;
	input->id.product = 0x3001;
	input->id.version = 1;

	for (i = 0; i < ARRAY_SIZE(rpg_buttons); i++)
		input_set_capability(input, EV_KEY, rpg_buttons[i]);
	input_set_abs_params(input, ABS_X, -RPG_STICK_MAX, RPG_STICK_MAX,
			     RPG_STICK_FUZZ, RPG_STICK_FLAT);
	input_set_abs_params(input, ABS_Y, -RPG_STICK_MAX, RPG_STICK_MAX,
			     RPG_STICK_FUZZ, RPG_STICK_FLAT);
	input_set_abs_params(input, ABS_RX, -RPG_STICK_MAX, RPG_STICK_MAX,
			     RPG_STICK_FUZZ, RPG_STICK_FLAT);
	input_set_abs_params(input, ABS_RY, -RPG_STICK_MAX, RPG_STICK_MAX,
			     RPG_STICK_FUZZ, RPG_STICK_FLAT);
	input_set_abs_params(input, ABS_Z, 0, RPG_TRIG_RANGE, 2, RPG_TRIG_FLAT);
	input_set_abs_params(input, ABS_RZ, 0, RPG_TRIG_RANGE, 2, RPG_TRIG_FLAT);

	serdev_device_set_client_ops(serdev, &rpg_serdev_ops);
	ret = devm_serdev_device_open(dev, serdev);
	if (ret)
		return dev_err_probe(dev, ret, "open uart\n");

	serdev_device_set_baudrate(serdev, RPG_BAUD);
	serdev_device_set_flow_control(serdev, false);
	ret = serdev_device_set_parity(serdev, SERDEV_PARITY_NONE);
	if (ret)
		return dev_err_probe(dev, ret, "set parity\n");

	ret = input_register_device(input);
	if (ret)
		return ret;

	/* The MCU also keeps announcing "ready" until configured. */
	rpg_configure(rpg);

	return 0;
}

static const struct of_device_id rpg_of_match[] = {
	{ .compatible = "retroid,rp4pro-gamepad" },
	{ }
};
MODULE_DEVICE_TABLE(of, rpg_of_match);

static struct serdev_device_driver rpg_driver = {
	.probe = rpg_probe,
	.driver = {
		.name = "retroid-pocket-gamepad",
		.of_match_table = rpg_of_match,
	},
};
module_serdev_device_driver(rpg_driver);

MODULE_DESCRIPTION("Retroid Pocket 4 Pro built-in gamepad (UART MCU)");
MODULE_LICENSE("GPL");
