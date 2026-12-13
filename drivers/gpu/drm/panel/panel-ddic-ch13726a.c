// SPDX-License-Identifier: GPL-2.0-only
/*
 * DDIC CH13726A MIPI-DSI panel driver
 * Copyright (c) 2024, Teguh Sobirin <teguh@sobir.in>.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_of.h>
#include <drm/drm_panel.h>

#include <video/mipi_display.h>

#include "panel-ch13726a-gamma.h"

struct ch13726a_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct regulator_bulk_data supplies[4];
	struct gpio_desc *reset_gpio;
	const struct drm_display_mode *display_mode;
	enum drm_panel_orientation orientation;
	struct drm_connector *connector;
	/* The panel's own gamma (F0 52), read once after a reset; [colour][tap] */
	unsigned short gamma[3][CH13726A_GAMMA_TAPS];
	bool gamma_read;
	bool prepared;
};

/*
 * The Thor runs the panel with its frame RAM bypassed (F0 50, B9 00), the only way to a real
 * 120 Hz scanout, but the factory gamma is tuned for 60 Hz: at 120 Hz the picture comes out
 * about 1.8x brighter with half the saturation. So at 120 Hz the driver writes the panel's own
 * curve scaled by ch13726a_gamma120_ratio (DarkLucario's tuning), then by these: permille
 * factors at taps 1, 17 and 33 for red, green and blue, and a master. Writable for calibration;
 * a change applies at the panel's next power-up (a refresh switch or a wake).
 */
static int gamma120[9] = { 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000 };
static int gamma120_count = 9;
module_param_array(gamma120, int, &gamma120_count, 0644);
MODULE_PARM_DESC(gamma120, "Thor 120 Hz gamma tuning: permille at taps 1,17,33 for R, G, B");

static int gamma120_master = 1000;
module_param(gamma120_master, int, 0644);
MODULE_PARM_DESC(gamma120_master, "Thor 120 Hz gamma tuning: permille over all colours");

/* Per-tap factors for calibrating with a colorimeter: 34 red, 34 green, 34 blue, permille, on top of the above. */
static int gamma120_taps[3 * CH13726A_GAMMA_TAPS] = { [0 ... 3 * CH13726A_GAMMA_TAPS - 1] = 1000 };
static int gamma120_taps_count = 3 * CH13726A_GAMMA_TAPS;
module_param_array(gamma120_taps, int, &gamma120_taps_count, 0644);
MODULE_PARM_DESC(gamma120_taps, "Thor 120 Hz gamma tuning: permille per tap, 34 for R, then G, then B");

static bool gamma120_enable = true;
module_param(gamma120_enable, bool, 0644);
MODULE_PARM_DESC(gamma120_enable, "Thor: correct the gamma at 120 Hz");

static inline struct ch13726a_panel *to_ch13726a_panel(struct drm_panel *panel)
{
	return container_of(panel, struct ch13726a_panel, panel);
}

static void ch13726a_reset(struct ch13726a_panel *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(10000, 11000);
}

static const struct drm_display_mode thor_display_mode;

/* The refresh rate the connector is being set to, or 60 before there's a state. */
static int ch13726a_vrefresh(struct ch13726a_panel *ctx)
{
	struct drm_connector *connector = ctx->connector;

	if (!connector || !connector->state || !connector->state->crtc)
		return 60;
	return drm_mode_vrefresh(&connector->state->crtc->state->mode);
}

/* Reads the gamma bank (F0 52 must be selected); keeps it only if every colour is sane. */
static void ch13726a_read_gamma(struct ch13726a_panel *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	unsigned short taps[3][CH13726A_GAMMA_TAPS];
	u8 buf[15];
	int c, r, n, ret;

	for (c = 0; c < 3; c++) {
		n = 0;
		for (r = 0; r < 3; r++) {
			int len = ch13726a_gamma_reg_len[r];

			ret = mipi_dsi_dcs_read(ctx->dsi, 0xb2 + 3 * c + r, buf, len);
			if (ret != len) {
				dev_warn(dev, "gamma: reading %#x gave %d\n", 0xb2 + 3 * c + r, ret);
				return;
			}
			n += ch13726a_gamma_unpack(buf, len, &taps[c][n]);
		}
		if (n != CH13726A_GAMMA_TAPS || !ch13726a_gamma_valid(taps[c])) {
			dev_warn(dev, "gamma: colour %d readback unusable (%*ph)\n", c, 15, buf);
			return;
		}
	}
	memcpy(ctx->gamma, taps, sizeof(taps));
	ctx->gamma_read = true;
	dev_info(dev, "gamma: panel curve R %u..%u..%u G %u..%u..%u B %u..%u..%u\n",
		 taps[0][1], taps[0][17], taps[0][33], taps[1][1], taps[1][17], taps[1][33],
		 taps[2][1], taps[2][17], taps[2][33]);
}

/* Writes the scaled curve for 120 Hz (F0 52 must be selected). */
static void ch13726a_write_gamma120(struct ch13726a_panel *ctx,
				    struct mipi_dsi_multi_context *dsi_ctx)
{
	unsigned short out[CH13726A_GAMMA_TAPS];
	u8 buf[1 + 15];
	int c, r, first;

	for (c = 0; c < 3; c++) {
		ch13726a_gamma_scale(ctx->gamma[c], c, &gamma120[3 * c], gamma120_master,
				     &gamma120_taps[CH13726A_GAMMA_TAPS * c], out);
		first = 0;
		for (r = 0; r < 3; r++) {
			buf[0] = 0xb2 + 3 * c + r;
			ch13726a_gamma_pack(&out[first], ch13726a_gamma_reg_taps[r], &buf[1]);
			mipi_dsi_dcs_write_buffer_multi(dsi_ctx, buf, 1 + ch13726a_gamma_reg_len[r]);
			first += ch13726a_gamma_reg_taps[r];
		}
	}
	dev_info(&ctx->dsi->dev, "gamma: 120 Hz curve written (master %d)\n", gamma120_master);
}

static int ch13726a_on(struct ch13726a_panel *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf0, 0x50);
	mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xb9, 0x00);

	if (ctx->display_mode == &thor_display_mode && !dsi_ctx.accum_err) {
		bool at120 = ch13726a_vrefresh(ctx) == 120;

		if (!ctx->gamma_read || (at120 && gamma120_enable)) {
			mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf0, 0x52);
			/* Read before any write: after the reset the bank holds the factory curve. */
			if (!ctx->gamma_read && !dsi_ctx.accum_err)
				ch13726a_read_gamma(ctx);
			if (at120 && gamma120_enable && ctx->gamma_read)
				ch13726a_write_gamma120(ctx, &dsi_ctx);
			/* Back to the page the rest of the sequence has always run on */
			mipi_dsi_generic_write_seq_multi(&dsi_ctx, 0xf0, 0x50);
		}
	}

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	/* DCS: 120 ms after sleep-out before display-on (Android's on-command waits 0x78 ms too). */
	mipi_dsi_msleep(&dsi_ctx, 120);

	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);

	return dsi_ctx.accum_err;
}

static int ch13726a_disable(struct drm_panel *panel)
{
	struct ch13726a_panel *ctx = to_ch13726a_panel(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 50);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);

	return dsi_ctx.accum_err;
}

static int ch13726a_prepare(struct drm_panel *panel)
{
	struct ch13726a_panel *ctx = to_ch13726a_panel(panel);
	struct device *dev = &ctx->dsi->dev;
	int ret;

	if (ctx->prepared)
		return 0;

	ret = regulator_bulk_enable(ARRAY_SIZE(ctx->supplies), ctx->supplies);
	if (ret < 0) {
		dev_err(dev, "Failed to enable regulators: %d\n", ret);
		return ret;
	}

	ch13726a_reset(ctx);

	ret = ch13726a_on(ctx);
	if (ret < 0) {
		dev_err(dev, "Failed to initialize panel: %d\n", ret);
		gpiod_set_value_cansleep(ctx->reset_gpio, 0);
		regulator_bulk_disable(ARRAY_SIZE(ctx->supplies), ctx->supplies);
		return ret;
	}

	msleep(28);

	ctx->prepared = true;

	return 0;
}

static int ch13726a_unprepare(struct drm_panel *panel)
{
	struct ch13726a_panel *ctx = to_ch13726a_panel(panel);

	if (!ctx->prepared)
		return 0;

	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	regulator_bulk_disable(ARRAY_SIZE(ctx->supplies), ctx->supplies);

	ctx->prepared = false;
	return 0;
}

static const struct drm_display_mode rp5_display_mode = {
	.clock = (1080 + 12 + 4 + 12) * (1920 + 12 + 4 + 12) * 60 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 12,
	.hsync_end = 1080 + 12 + 4,
	.htotal = 1080 + 12 + 4 + 12,
	.vdisplay = 1920,
	.vsync_start = 1920 + 12,
	.vsync_end = 1920 + 12 + 4,
	.vtotal = 1920 + 12 + 4 + 12,
	.width_mm = 68,
	.height_mm = 121,
};

static const struct drm_display_mode rpmini_display_mode = {
	.clock = (960 + 28 + 4 + 36) * (1280 + 16 + 4 + 8) * 60 / 1000,
	.hdisplay = 960,
	.hsync_start = 960 + 28,
	.hsync_end = 960 + 28 + 4,
	.htotal = 960 + 28 + 4 + 36,
	.vdisplay = 1280,
	.vsync_start = 1280 + 16,
	.vsync_end = 1280 + 16 + 4,
	.vtotal = 1280 + 16 + 4 + 8,
	.width_mm = 65,
	.height_mm = 75,
};

static const struct drm_display_mode rpminiv2_display_mode = {
	.clock = (1080 + 28 + 4 + 36) * (1240 + 16 + 4 + 8) * 60 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 28,
	.hsync_end = 1080 + 28 + 4,
	.htotal = 1080 + 28 + 4 + 36,
	.vdisplay = 1240,
	.vsync_start = 1240 + 16,
	.vsync_end = 1240 + 16 + 4,
	.vtotal = 1240 + 16 + 4 + 8,
	.width_mm = 65,
	.height_mm = 75,
};

/*
 * AYN Thor bottom panel: the timings of its Android DT (qcom,mdss_dsi_ch13726a_amoled_video:
 * h/v front porch 12, pulse 4, back porch 12, 60 Hz; dyn-clk 1011/505 MHz). It borrowed the
 * RP Mini V2 mode (h 28/4/36, v 16/4/8), and the whole bottom screen flickered under games.
 */
static const struct drm_display_mode thor_display_mode = {
	.clock = (1080 + 12 + 4 + 12) * (1240 + 12 + 4 + 12) * 60 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 12,
	.hsync_end = 1080 + 12 + 4,
	.htotal = 1080 + 12 + 4 + 12,
	.vdisplay = 1240,
	.vsync_start = 1240 + 12,
	.vsync_end = 1240 + 12 + 4,
	.vtotal = 1240 + 12 + 4 + 12,
	.width_mm = 65,
	.height_mm = 75,
};

/*
 * The same timings at 120 Hz: Android lists dfps 120/60 for this panel, and its 1011 Mbps
 * dyn-clk is exactly this mode's lane rate (505 Mbps is the 60 Hz one). Video mode: the switch
 * itself needs no command, but the gamma does (gamma120 above). 60 Hz stays preferred.
 */
static const struct drm_display_mode thor_display_mode_120 = {
	.clock = (1080 + 12 + 4 + 12) * (1240 + 12 + 4 + 12) * 120 / 1000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 12,
	.hsync_end = 1080 + 12 + 4,
	.htotal = 1080 + 12 + 4 + 12,
	.vdisplay = 1240,
	.vsync_start = 1240 + 12,
	.vsync_end = 1240 + 12 + 4,
	.vtotal = 1240 + 12 + 4 + 12,
	.width_mm = 65,
	.height_mm = 75,
};

static int ch13726a_get_modes(struct drm_panel *panel,
					struct drm_connector *connector)
{
	struct ch13726a_panel *ctx = to_ch13726a_panel(panel);
	struct drm_display_mode *mode;

	ctx->connector = connector;

	mode = drm_mode_duplicate(connector->dev, ctx->display_mode);
	if (!mode)
		return -ENOMEM;

	drm_mode_set_name(mode);

	mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	connector->display_info.width_mm = mode->width_mm;
	connector->display_info.height_mm = mode->height_mm;
	drm_mode_probed_add(connector, mode);

	if (ctx->display_mode != &thor_display_mode)
		return 1;

	mode = drm_mode_duplicate(connector->dev, &thor_display_mode_120);
	if (!mode)
		return -ENOMEM;
	drm_mode_set_name(mode);
	mode->type = DRM_MODE_TYPE_DRIVER;
	drm_mode_probed_add(connector, mode);

	return 2;
}

static enum drm_panel_orientation ch13726a_get_orientation(struct drm_panel *panel)
{
	struct ch13726a_panel *ctx = to_ch13726a_panel(panel);

	return ctx->orientation;
}

static const struct drm_panel_funcs ch13726a_panel_funcs = {
	.prepare = ch13726a_prepare,
	.unprepare = ch13726a_unprepare,
	.disable = ch13726a_disable,
	.get_modes = ch13726a_get_modes,
	.get_orientation = ch13726a_get_orientation,
};

static int ch13726a_bl_update_status(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	u16 brightness = backlight_get_brightness(bl);
	int ret;

	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	ret = mipi_dsi_dcs_set_display_brightness(dsi, brightness);
	if (ret < 0)
		return ret;

	dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	return 0;
}

static const struct backlight_ops ch13726a_bl_ops = {
	.update_status = ch13726a_bl_update_status,
};

static struct backlight_device *
ch13726a_create_backlight(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = 255,
		.max_brightness = 255,
	};

	return devm_backlight_device_register(dev, dev_name(dev), dev, dsi,
					      &ch13726a_bl_ops, &props);
}

static int ch13726a_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct ch13726a_panel *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct ch13726a_panel, panel,
				   &ch13726a_panel_funcs, DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->display_mode = of_device_get_match_data(dev);

	ctx->supplies[0].supply = "vdd1v2";
	ctx->supplies[1].supply = "vddio";
	ctx->supplies[2].supply = "vdd";
	ctx->supplies[3].supply = "avdd";

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ctx->supplies),
				      ctx->supplies);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Failed to get regulators\n");

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	ret = drm_of_get_panel_orientation(dev->of_node, &ctx->orientation);
	if (ret < 0) {
		dev_err(dev, "%pOF: failed to get orientation %d\n", dev->of_node, ret);
		return ret;
	}

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO |
			  MIPI_DSI_CLOCK_NON_CONTINUOUS;

	ctx->panel.prepare_prev_first = true;

	ctx->panel.backlight = ch13726a_create_backlight(dsi);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "Failed to create backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		dev_err(dev, "Failed to attach to DSI host: %d\n", ret);
		drm_panel_remove(&ctx->panel);
		return ret;
	}

	return 0;
}

static void ch13726a_remove(struct mipi_dsi_device *dsi)
{
	struct ch13726a_panel *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "Failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id ch13726a_of_match[] = {
	{ .compatible = "ch13726a,rp5", .data = &rp5_display_mode },
	{ .compatible = "ch13726a,rpmini", .data = &rpmini_display_mode },
	{ .compatible = "ch13726a,rpminiv2", .data = &rpminiv2_display_mode },
	{ .compatible = "ch13726a,thor", .data = &thor_display_mode },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ch13726a_of_match);

static struct mipi_dsi_driver ch13726a_driver = {
	.probe = ch13726a_probe,
	.remove = ch13726a_remove,
	.driver = {
		.name = "panel-ch13726a-amoled",
		.of_match_table = ch13726a_of_match,
	},
};
module_mipi_dsi_driver(ch13726a_driver);

MODULE_DESCRIPTION("DRM driver for CH13726A DSI panels");
MODULE_LICENSE("GPL");
