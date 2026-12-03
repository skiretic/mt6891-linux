// SPDX-License-Identifier: GPL-2.0-only
/*
 * Retroid Pocket 4 Pro 750x1334 MIPI-DSI video mode panel.
 *
 * The controller is unidentified: it answers DCS 0x04 with 68 52 02 and pages
 * its registers with "FF 30 / FF 52 / FF 0n".  The stock kernel names its
 * driver "nt36672a,rt4801" but that name is a reused template - the command
 * set is not Novatek's.  The bootloader calls the same table fc11339_wuxga_7.
 *
 * Everything below was recovered from the stock 4.19 kernel and LK of firmware
 * V1.0.0.167 (init table, delays, DSI mode, timings, GPIO order); see
 * research/panel-nt36672a.md in the rp4pro project.
 *
 * Device tree (binding sketch, no schema yet):
 *
 *   panel@0 {
 *       compatible = "retroid,rp4pro-panel";
 *       reg = <0>;
 *       reset-gpios = <&pio 42 GPIO_ACTIVE_LOW>;
 *       vddi-supply = <&lcm_vdd18>;   1.8 V logic, GPIO14 switched
 *       vsp-supply = <&lcm_vsp>;      bias ENP, GPIO27 (OCP2131)
 *       vsn-supply = <&lcm_vsn>;      bias ENN, GPIO28 (OCP2131)
 *       vci-supply = <&lcm_vdd28>;    optional, GPIO13, never switched by stock
 *       backlight = <&backlight>;     pwm-backlight on disp_pwm0
 *       rotation = <90>;              optional; 90 = fbcon=rotate:1 landscape
 *       port { endpoint { remote-endpoint = <&dsi_out>; }; };
 *   };
 *
 * GPIO22 is NOT a panel line: stock toggles it from the panel driver, but it
 * powers the gamepad MCU and belongs to that driver.
 *
 * Bootloader handoff: LK initialises the panel and leaves it scanning out.  If
 * the reset line is found driven and deasserted at probe, the panel is taken
 * over as prepared and enabled, so the first modeset does not run the reset +
 * init sequence on a live panel and the first blank really powers it down.
 * The adopted state holds no regulator reference (the rails are boot-on and
 * the forced cmdline carries regulator_ignore_unused): the first unprepare
 * takes them just before releasing them, and a remove() before that (the DSI
 * host deferring and unregistering) leaves the panel exactly as LK left it,
 * so the next probe adopts it again.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <drm/drm_connector.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_of.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

#include <video/mipi_display.h>

#if IS_ENABLED(CONFIG_DRM_MEDIATEK_V2)
#include "mtk_panel_ext.h"
#endif

/* order matters: power on in this order, off in reverse */
static const char * const rp4pro_supply_names[] = {
	"vci",		/* 2.8 V, GPIO13 (stock leaves it as LK set it) */
	"vddi",		/* 1.8 V, GPIO14 */
	"vsp",		/* OCP2131 ENP, GPIO27 */
	"vsn",		/* OCP2131 ENN, GPIO28 */
};

enum { RP4PRO_VCI, RP4PRO_VDDI, RP4PRO_VSP, RP4PRO_VSN, RP4PRO_NUM_SUPPLIES };

struct rp4pro_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct regulator_bulk_data supplies[RP4PRO_NUM_SUPPLIES];
	struct gpio_desc *reset_gpio;
	enum drm_panel_orientation orientation;
	bool adopted;	/* lit by LK, no regulator reference held */
	bool powered;	/* our regulator references are held */
};

static inline struct rp4pro_panel *to_rp4pro_panel(struct drm_panel *panel)
{
	return container_of(panel, struct rp4pro_panel, panel);
}

/*
 * Stock lcm_panel_init(): 137 two-byte writes.  Register addresses up to 0xaf
 * go out as DCS long writes, higher ones as generic writes - the stock
 * lcm_dcs_write() split, kept because it is what the controller is known to
 * accept.  The page selects ("FF 30", "FF 52", "FF 0n") are three separate
 * writes in both the stock kernel and LK.
 */
static void rp4pro_init_sequence(struct mipi_dsi_multi_context *ctx)
{
	/* page 01 */
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0x30);
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0x52);
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0x01);
	mipi_dsi_generic_write_seq_multi(ctx, 0xe3, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x20, 0xa0);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x25, 0x07);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x28, 0x4f);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x29, 0xc5);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x2a, 0x35);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x37, 0x9c);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x38, 0xa7);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x39, 0x2c);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x44, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x49, 0x7c);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x59, 0xfe);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x5c, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x80, 0x20);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x91, 0x67);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x92, 0x67);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xa0, 0x55);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xa1, 0x50);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xa3, 0x58);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xa4, 0x9c);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xa7, 0x02);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xa8, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xa9, 0x61);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xaa, 0xfc);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xab, 0x28);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xac, 0x06);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xad, 0x06);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xae, 0x06);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xaf, 0x03);
	mipi_dsi_generic_write_seq_multi(ctx, 0xb0, 0x08);
	mipi_dsi_generic_write_seq_multi(ctx, 0xb1, 0x26);
	mipi_dsi_generic_write_seq_multi(ctx, 0xb2, 0x28);
	mipi_dsi_generic_write_seq_multi(ctx, 0xb3, 0x28);
	mipi_dsi_generic_write_seq_multi(ctx, 0xb4, 0x03);
	mipi_dsi_generic_write_seq_multi(ctx, 0xb5, 0x08);
	mipi_dsi_generic_write_seq_multi(ctx, 0xb6, 0x26);
	mipi_dsi_generic_write_seq_multi(ctx, 0xb7, 0x08);
	mipi_dsi_generic_write_seq_multi(ctx, 0xb8, 0x26);

	/* page 02: gamma */
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0x30);
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0x52);
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0x02);
	mipi_dsi_generic_write_seq_multi(ctx, 0xb0, 0x02);
	mipi_dsi_generic_write_seq_multi(ctx, 0xb1, 0x0a);
	mipi_dsi_generic_write_seq_multi(ctx, 0xb2, 0x0a);
	mipi_dsi_generic_write_seq_multi(ctx, 0xb3, 0x1c);
	mipi_dsi_generic_write_seq_multi(ctx, 0xb4, 0x1f);
	mipi_dsi_generic_write_seq_multi(ctx, 0xb5, 0x37);
	mipi_dsi_generic_write_seq_multi(ctx, 0xb6, 0x12);
	mipi_dsi_generic_write_seq_multi(ctx, 0xb7, 0x29);
	mipi_dsi_generic_write_seq_multi(ctx, 0xb8, 0x0c);
	mipi_dsi_generic_write_seq_multi(ctx, 0xb9, 0x03);
	mipi_dsi_generic_write_seq_multi(ctx, 0xba, 0x11);
	mipi_dsi_generic_write_seq_multi(ctx, 0xbb, 0x10);
	mipi_dsi_generic_write_seq_multi(ctx, 0xbc, 0x12);
	mipi_dsi_generic_write_seq_multi(ctx, 0xbd, 0x14);
	mipi_dsi_generic_write_seq_multi(ctx, 0xbe, 0x17);
	mipi_dsi_generic_write_seq_multi(ctx, 0xbf, 0x0e);
	mipi_dsi_generic_write_seq_multi(ctx, 0xc0, 0x16);
	mipi_dsi_generic_write_seq_multi(ctx, 0xc1, 0x05);
	mipi_dsi_generic_write_seq_multi(ctx, 0xd0, 0x05);
	mipi_dsi_generic_write_seq_multi(ctx, 0xd1, 0x0a);
	mipi_dsi_generic_write_seq_multi(ctx, 0xd2, 0x0a);
	mipi_dsi_generic_write_seq_multi(ctx, 0xd3, 0x20);
	mipi_dsi_generic_write_seq_multi(ctx, 0xd4, 0x23);
	mipi_dsi_generic_write_seq_multi(ctx, 0xd5, 0x32);
	mipi_dsi_generic_write_seq_multi(ctx, 0xd6, 0x16);
	mipi_dsi_generic_write_seq_multi(ctx, 0xd7, 0x2d);
	mipi_dsi_generic_write_seq_multi(ctx, 0xd8, 0x0e);
	mipi_dsi_generic_write_seq_multi(ctx, 0xd9, 0x03);
	mipi_dsi_generic_write_seq_multi(ctx, 0xda, 0x11);
	mipi_dsi_generic_write_seq_multi(ctx, 0xdb, 0x10);
	mipi_dsi_generic_write_seq_multi(ctx, 0xdc, 0x12);
	mipi_dsi_generic_write_seq_multi(ctx, 0xdd, 0x14);
	mipi_dsi_generic_write_seq_multi(ctx, 0xde, 0x17);
	mipi_dsi_generic_write_seq_multi(ctx, 0xdf, 0x0e);
	mipi_dsi_generic_write_seq_multi(ctx, 0xe0, 0x16);
	mipi_dsi_generic_write_seq_multi(ctx, 0xe1, 0x07);

	/* page 03: GOA timing */
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0x30);
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0x52);
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0x03);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x04, 0xa1);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x05, 0x07);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x06, 0x07);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x07, 0x06);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x08, 0x86);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x09, 0x87);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x24, 0xa1);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x25, 0x07);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x26, 0x07);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x2a, 0x36);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x2b, 0x36);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x34, 0xa1);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x35, 0x07);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x36, 0x60);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x40, 0x82);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x41, 0x83);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x42, 0x80);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x43, 0x81);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x45, 0x32);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x46, 0x33);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x48, 0x34);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x49, 0x35);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x50, 0x02);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x51, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x52, 0x04);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x53, 0x03);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x55, 0x36);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x56, 0x37);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x58, 0x38);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x59, 0x39);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x80, 0x0e);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x81, 0x02);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x82, 0x0f);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x83, 0x0f);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x84, 0x07);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x85, 0x06);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x86, 0x05);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x87, 0x04);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x88, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x96, 0x0e);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x97, 0x02);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x98, 0x0f);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x99, 0x0f);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x9a, 0x07);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x9b, 0x06);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x9c, 0x05);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x9d, 0x04);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x9e, 0x00);
	mipi_dsi_generic_write_seq_multi(ctx, 0xe0, 0x02);
	mipi_dsi_generic_write_seq_multi(ctx, 0xe1, 0x52);

	/* back to page 00 */
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0x30);
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0x52);
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, MIPI_DCS_SET_ADDRESS_MODE, 0x02);

	mipi_dsi_dcs_exit_sleep_mode_multi(ctx);
	mipi_dsi_msleep(ctx, 120);
	mipi_dsi_dcs_set_display_on_multi(ctx);
	mipi_dsi_msleep(ctx, 20);	/* stock kernel 20 ms, LK 100 ms */
}

static void rp4pro_reset(struct rp4pro_panel *ctx)
{
	/* stock lcm_panel_init(): high 20 ms, low 50 ms, high 20 ms */
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	msleep(20);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	msleep(50);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	msleep(20);
}

static int rp4pro_power_on(struct rp4pro_panel *ctx)
{
	struct regulator_bulk_data *s = ctx->supplies;
	int ret;

	ret = regulator_enable(s[RP4PRO_VCI].consumer);
	if (ret)
		return ret;

	ret = regulator_enable(s[RP4PRO_VDDI].consumer);
	if (ret)
		goto err_vci;
	msleep(20);

	ret = regulator_enable(s[RP4PRO_VSP].consumer);
	if (ret)
		goto err_vddi;
	ret = regulator_enable(s[RP4PRO_VSN].consumer);
	if (ret)
		goto err_vsp;
	msleep(20);

	ctx->powered = true;
	return 0;

err_vsp:
	regulator_disable(s[RP4PRO_VSP].consumer);
err_vddi:
	regulator_disable(s[RP4PRO_VDDI].consumer);
err_vci:
	regulator_disable(s[RP4PRO_VCI].consumer);
	return ret;
}

static void rp4pro_power_off(struct rp4pro_panel *ctx)
{
	struct regulator_bulk_data *s = ctx->supplies;

	/* stock lcm_unprepare(): reset low, 20 ms, ENN, ENP, vdd18 */
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	msleep(20);
	regulator_disable(s[RP4PRO_VSN].consumer);
	regulator_disable(s[RP4PRO_VSP].consumer);
	regulator_disable(s[RP4PRO_VDDI].consumer);
	regulator_disable(s[RP4PRO_VCI].consumer);
	ctx->powered = false;
}

static int rp4pro_prepare(struct drm_panel *panel)
{
	struct rp4pro_panel *ctx = to_rp4pro_panel(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	int ret;

	ret = rp4pro_power_on(ctx);
	if (ret) {
		dev_err(panel->dev, "failed to enable supplies: %d\n", ret);
		return ret;
	}

	rp4pro_reset(ctx);

	rp4pro_init_sequence(&dsi_ctx);
	if (dsi_ctx.accum_err) {
		rp4pro_power_off(ctx);
		return dsi_ctx.accum_err;
	}

	return 0;
}

static int rp4pro_unprepare(struct drm_panel *panel)
{
	struct rp4pro_panel *ctx = to_rp4pro_panel(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	int ret;

	if (ctx->adopted) {
		/* rails are on since LK; this only makes the counts match */
		ret = regulator_bulk_enable(RP4PRO_NUM_SUPPLIES, ctx->supplies);
		if (ret)
			dev_err(panel->dev, "failed to take supplies: %d\n", ret);
		else
			ctx->powered = true;
		ctx->adopted = false;
	}

	/* stock: display off, 50 ms, sleep in, 50 ms; errors are not fatal */
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 50);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 50);

	if (ctx->powered)
		rp4pro_power_off(ctx);
	else
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);

	return 0;
}

/*
 * Stock lcm_get_modes(): 74927 kHz, h 750/824/827/901, v 1334/1363/1367/1384
 * (60.09 Hz).  LK's own copy differs slightly (hbp 72, vfp 23); these are the
 * values the stock kernel runs after the handoff.
 */
static const struct drm_display_mode rp4pro_mode = {
	.clock = 74927,
	.hdisplay = 750,
	.hsync_start = 750 + 74,
	.hsync_end = 750 + 74 + 3,
	.htotal = 750 + 74 + 3 + 74,
	.vdisplay = 1334,
	.vsync_start = 1334 + 29,
	.vsync_end = 1334 + 29 + 4,
	.vtotal = 1334 + 29 + 4 + 17,
	/*
	 * Stock reports 64 x 129 mm, which is a vendor placeholder (5.7").
	 * A 4.7" 750x1334 panel has a ~58.5 x 103.9 mm active area.
	 */
	.width_mm = 59,
	.height_mm = 104,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static int rp4pro_get_modes(struct drm_panel *panel,
			    struct drm_connector *connector)
{
	struct rp4pro_panel *ctx = to_rp4pro_panel(panel);
	int count;

	count = drm_connector_helper_get_modes_fixed(connector, &rp4pro_mode);

	/* rotation is a property, not a mode; the probe helper sets it later */
	drm_connector_set_panel_orientation(connector, ctx->orientation);

	return count;
}

static enum drm_panel_orientation rp4pro_get_orientation(struct drm_panel *panel)
{
	return to_rp4pro_panel(panel)->orientation;
}

static const struct drm_panel_funcs rp4pro_panel_funcs = {
	.prepare = rp4pro_prepare,
	.unprepare = rp4pro_unprepare,
	.get_modes = rp4pro_get_modes,
	.get_orientation = rp4pro_get_orientation,
};

#if IS_ENABLED(CONFIG_DRM_MEDIATEK_V2)
/*
 * The vendor mediatek_v2 DSI host takes its link parameters from here, not
 * from the mode.  Stock mtk_panel_params has only pll_clk = 312 (MHz) set,
 * i.e. 624 Mbps per lane; the mode needs 74.927 MHz * 24 / 3 = 599 Mbps.
 */
static struct mtk_panel_params rp4pro_ext_params = {
	.pll_clk = 312,
	.physical_width_um = 58500,
	.physical_height_um = 103900,
};

static struct mtk_panel_funcs rp4pro_ext_funcs;

static void rp4pro_mtk_ext_unregister(void *data)
{
	struct mtk_panel_ctx *ext_ctx = find_panel_ctx(data);

	/*
	 * mtk_panel_ext_create() puts a devm-allocated entry on a global list
	 * and nothing takes it off: after a remove the DSI host's next
	 * find_panel_ext() walked freed memory (run 8a oops).
	 */
	if (ext_ctx) {
		mtk_panel_remove(ext_ctx);
		mtk_panel_detach(ext_ctx);
	}
}

static int rp4pro_mtk_ext_register(struct rp4pro_panel *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	int ret;

	ret = mtk_panel_ext_create(dev, &rp4pro_ext_params,
				   &rp4pro_ext_funcs, &ctx->panel);
	if (ret)
		return ret;

	return devm_add_action_or_reset(dev, rp4pro_mtk_ext_unregister,
					&ctx->panel);
}
#else
static inline int rp4pro_mtk_ext_register(struct rp4pro_panel *ctx)
{
	return 0;
}
#endif

/*
 * LK leaves the panel initialised and the reset line driven high (deasserted).
 * Adopt that state: tell the DRM panel core the panel is up.  No regulator
 * reference is taken here (see the header comment).
 */
static void rp4pro_adopt_bootloader_state(struct rp4pro_panel *ctx)
{
	if (gpiod_get_direction(ctx->reset_gpio) != GPIO_LINE_DIRECTION_OUT)
		return;

	if (gpiod_get_value_cansleep(ctx->reset_gpio) != 0)
		return;

	ctx->adopted = true;
	ctx->panel.prepared = true;
	ctx->panel.enabled = true;
	dev_info(&ctx->dsi->dev, "panel left on by the bootloader, adopted\n");
}

static int rp4pro_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct rp4pro_panel *ctx;
	unsigned int i;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct rp4pro_panel, panel,
				   &rp4pro_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	for (i = 0; i < RP4PRO_NUM_SUPPLIES; i++)
		ctx->supplies[i].supply = rp4pro_supply_names[i];
	ret = devm_regulator_bulk_get(dev, RP4PRO_NUM_SUPPLIES, ctx->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	/* ASIS: a panel LK left running must not see a reset glitch here */
	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset gpio\n");

	ret = drm_of_get_panel_orientation(dev->of_node, &ctx->orientation);
	if (ret)
		return dev_err_probe(dev, ret, "invalid rotation\n");

	/* stock lcm_probe(): 3 lanes, RGB888, mode_flags 0xa01 (4.19 bits) */
	dsi->lanes = 3;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_NO_EOT_PACKET |
			  MIPI_DSI_MODE_LPM;

	ctx->panel.prepare_prev_first = true;

	ret = drm_panel_of_backlight(&ctx->panel);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get backlight\n");

	rp4pro_adopt_bootloader_state(ctx);

	drm_panel_add(&ctx->panel);

	ret = rp4pro_mtk_ext_register(ctx);
	if (ret) {
		dev_err(dev, "failed to register MTK panel params: %d\n", ret);
		goto err_remove;
	}

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		dev_err_probe(dev, ret, "failed to attach to DSI host\n");
		goto err_remove;
	}

	return 0;

err_remove:
	drm_panel_remove(&ctx->panel);
	return ret;
}

static void rp4pro_remove(struct mipi_dsi_device *dsi)
{
	struct rp4pro_panel *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	/*
	 * mipi_dsi_host_unregister() detaches before it unregisters us; a
	 * second detach only WARNs.
	 */
	if (dsi->attached) {
		ret = mipi_dsi_detach(dsi);
		if (ret < 0)
			dev_err(&dsi->dev, "failed to detach from DSI host: %d\n",
				ret);
	}

	drm_panel_remove(&ctx->panel);

	/* drop only references we took; an adopted panel stays as LK left it */
	if (ctx->powered)
		rp4pro_power_off(ctx);
}

static const struct of_device_id rp4pro_of_match[] = {
	{ .compatible = "retroid,rp4pro-panel" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, rp4pro_of_match);

static struct mipi_dsi_driver rp4pro_driver = {
	.probe = rp4pro_probe,
	.remove = rp4pro_remove,
	.driver = {
		.name = "panel-retroid-rp4pro",
		.of_match_table = rp4pro_of_match,
	},
};
module_mipi_dsi_driver(rp4pro_driver);

MODULE_DESCRIPTION("Retroid Pocket 4 Pro 750x1334 DSI panel driver");
MODULE_LICENSE("GPL");
