// SPDX-License-Identifier: GPL-2.0-only
/*
 * Driver for the Samsung ANA6705 panels used in the Samsung Galaxy
 * A71 (SM-A715F): AMS670TD01 (board rev r00) and AMS667UK01 (r01),
 * selected by DT compatible. 1080x2400, command mode, fixed
 * 1.2 Gbps link (no dynamic MIPI clock, no FFC in either DTS).
 *
 * Init sequences are taken from the downstream A71 device tree
 * (ss_dsi_panel_ANA6705_AMS670TD01_FHD and
 * ss_dsi_panel_ANA6705_AMS667UK01_FHD on-command/off-command;
 * on- and off-command-state are both dsi_hs_mode). Modeled on
 * panel-samsung-s6e3fa9.c.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/init.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_gpio.h>
#include <linux/regulator/consumer.h>
#include <linux/string.h>
#include <linux/timekeeping.h>
#include <linux/workqueue.h>
#include <linux/gpio.h>

#include <video/mipi_display.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

struct ana6705_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[2];
	u16 brightness;
	bool is_ana_uk01;
	bool wait_disp_on;
};

static inline struct ana6705_panel *to_ana6705_panel(struct drm_panel *panel)
{
	return container_of(panel, struct ana6705_panel, panel);
}

/*
 * Tick-independent replacement for msleep(ms): sleep in <=10ms
 * hrtimer (usleep_range) chunks against a monotonic ktime
 * deadline (s6sy761_ktime_msleep landed pattern), so a stalled
 * jiffies tick cannot park prepare/enable and the total sleep stays
 * >= ms even if a chunk returns early.
 */
static void ana6705_ktime_msleep(unsigned int ms)
{
	u64 deadline, now, remain_us;

	deadline = ktime_get_mono_fast_ns() + (u64)ms * NSEC_PER_MSEC;
	now = ktime_get_mono_fast_ns();
	while ((s64)(deadline - now) > 0) {
		remain_us = DIV_ROUND_UP(deadline - now, NSEC_PER_USEC);
		usleep_range(min_t(u64, remain_us, 10000),
			     min_t(u64, remain_us, 10000));
		now = ktime_get_mono_fast_ns();
	}
}

static void ana6705_panel_reset(struct ana6705_panel *ctx)
{
	/* Stock reset sequence: low 10 ms, high, wait 10 ms. */
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	ana6705_ktime_msleep(10);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	ana6705_ktime_msleep(10);
}

static int ana6705_panel_on(struct mipi_dsi_device *dsi, bool is_ana_uk01)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };

	/* Init sequence in HS mode (on-command-state dsi_hs_mode).
	 * disable() also stays HS for these panels, so clear LPM here
	 * or a failed prepare/resume would run the init in LP.
	 */
	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	/* Sleep out, wait 10 ms (on-blob delay 0x0A). */
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	if (!dsi_ctx.accum_err)
		ana6705_ktime_msleep(10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	mipi_dsi_dcs_set_tear_on_multi(&dsi_ctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	/* ANA-UK01 only: CASET/PASET plus TSP-Vsync (D7) block.
	 * TD01's on-blob has neither block.
	 */
	if (is_ana_uk01) {
		mipi_dsi_dcs_set_column_address_multi(&dsi_ctx, 0, 0x0437);
		mipi_dsi_dcs_set_page_address_multi(&dsi_ctx, 0, 0x095f);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd7, 0x00, 0x00, 0x0d,
					     0x0a, 0x0c, 0x01);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);
	}

	/* The on-blob inline brightness block (53 20, short B7,
	 * 51 03 FF) is not sent here: the .enable gamma-mode2
	 * brightness packet supersedes it, as in s6e3fa9. Display-on
	 * (0x29) is likewise sent from .enable, after brightness.
	 */

	/* Warn-only link sanity check: panel status must read back
	 * in LP, as in s6e3fa9 (an HS readback risks an SoT error).
	 */
	if (!dsi_ctx.accum_err) {
		u8 status = 0;
		int ret;

		dsi->mode_flags |= MIPI_DSI_MODE_LPM;
		ret = mipi_dsi_dcs_read(dsi, MIPI_DCS_GET_POWER_MODE,
					&status, 1);
		dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

		if (ret < 0)
			dev_warn(&dsi->dev, "panel status readback failed: %d\n",
				 ret);
		else
			dev_info(&dsi->dev, "panel status: 0x%02x\n", status);
	}

	return dsi_ctx.accum_err;
}

static int ana6705_panel_prepare(struct drm_panel *panel)
{
	struct ana6705_panel *ctx = to_ana6705_panel(panel);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(ctx->supplies), ctx->supplies);
	if (ret < 0) {
		dev_err(&ctx->dsi->dev, "panel regulators failed: %d\n", ret);
		return ret;
	}

	ana6705_panel_reset(ctx);

	ret = ana6705_panel_on(ctx->dsi, ctx->is_ana_uk01);
	if (ret < 0) {
		/* One bounded retry: covers OCTA rail ramp > reset window. */
		ana6705_panel_reset(ctx);
		ret = ana6705_panel_on(ctx->dsi, ctx->is_ana_uk01);
	}
	if (ret < 0) {
		dev_err(&ctx->dsi->dev, "panel init sequence failed: %d\n", ret);
		usleep_range(1000, 1100);
		gpiod_set_value_cansleep(ctx->reset_gpio, 0);
		regulator_bulk_disable(ARRAY_SIZE(ctx->supplies), ctx->supplies);
	}

	return ret;
}

static int ana6705_panel_unprepare(struct drm_panel *panel)
{
	struct ana6705_panel *ctx = to_ana6705_panel(panel);

	ctx->wait_disp_on = false;

	/* Stock off-reset delay (usleep 1000) before reset-low. */
	usleep_range(1000, 1100);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	regulator_bulk_disable(ARRAY_SIZE(ctx->supplies), ctx->supplies);

	return 0;
}

static int ana6705_panel_disable(struct drm_panel *panel)
{
	struct ana6705_panel *ctx = to_ana6705_panel(panel);
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };

	/* A still-armed keep-flag display-on dies with this cycle. */
	ctx->wait_disp_on = false;

	/* Both ANA6705 off-command-states are dsi_hs_mode: no LP here. */
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	if (!dsi_ctx.accum_err)
		ana6705_ktime_msleep(20);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	if (!dsi_ctx.accum_err)
		ana6705_ktime_msleep(120);

	/* Stock swallows display-off errors and always marks off. */
	if (dsi_ctx.accum_err)
		dev_warn(&dsi->dev, "display-off sequence failed: %d\n",
			 dsi_ctx.accum_err);

	return 0;
}

/*
 * Fixed 1.2 Gbps link in both DTSs: pixel clock 200000 kHz *
 * 24 bpp / 4 lanes = 1.2 Gbps. Horizontal totals are shrunk so
 * clock * 1000 / (htotal * vtotal) still equals the panel's
 * 60 Hz TE rate, as in s6e3fa9 (cmd mode: only hdisplay/vdisplay
 * carry real meaning; the DPU tearcheck derives from vrefresh()).
 */
static const struct drm_display_mode ana6705_td01_panel_mode = {
	/* TD01: v pulse 2, back 2, front 16 -> vtotal 2420.
	 * htotal = 200000000 / (60 * 2420) = 1377.4, so 1377.
	 */
	.clock = 200000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 120,
	.hsync_end = 1080 + 120 + 1,
	.htotal = 1377,
	.vdisplay = 2400,
	.vsync_start = 2400 + 16,
	.vsync_end = 2400 + 16 + 2,
	.vtotal = 2400 + 16 + 2 + 2,
	.width_mm = 70,
	.height_mm = 155,
};

static const struct drm_display_mode ana6705_uk01_panel_mode = {
	/* ANA-UK01: v pulse 2, back 16, front 248 -> vtotal 2666.
	 * htotal = 200000000 / (60 * 2666) = 1250.3, so 1250.
	 */
	.clock = 200000,
	.hdisplay = 1080,
	.hsync_start = 1080 + 120,
	.hsync_end = 1080 + 120 + 1,
	.htotal = 1250,
	.vdisplay = 2400,
	.vsync_start = 2400 + 248,
	.vsync_end = 2400 + 248 + 2,
	.vtotal = 2400 + 248 + 2 + 16,
	.width_mm = 67,
	.height_mm = 149,
};

static int ana6705_panel_get_modes(struct drm_panel *panel,
				  struct drm_connector *connector)
{
	struct ana6705_panel *ctx = to_ana6705_panel(panel);
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev,
				  ctx->is_ana_uk01 ? &ana6705_uk01_panel_mode :
						   &ana6705_td01_panel_mode);
	if (!mode)
		return -ENOMEM;

	drm_mode_set_name(mode);

	mode->type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED;
	connector->display_info.width_mm = mode->width_mm;
	connector->display_info.height_mm = mode->height_mm;
	drm_mode_probed_add(connector, mode);

	return 1;
}

static int ana6705_panel_bl_update_status(struct backlight_device *bl);

/* Candela per backlight level 0..255 (downstream DTS
 * samsung,candela_map_table_revA scaled_level column; identical
 * in both ANA6705 DTSs). Levels above 255 are never mapped here:
 * see the normal-mode NOTE in bl_update_status.
 */
static const u16 ana6705_cd_by_level[256] = {
	3, 6, 9, 12, 15, 18, 21, 24, 27, 30, 33, 36,
	39, 42, 45, 48, 53, 56, 60, 63, 67, 70, 74, 77,
	81, 84, 88, 91, 95, 98, 102, 105, 109, 112, 116, 120,
	123, 127, 130, 134, 137, 141, 144, 148, 151, 155, 158, 162,
	165, 169, 172, 176, 179, 183, 186, 190, 193, 197, 200, 204,
	207, 211, 214, 218, 221, 225, 228, 232, 235, 239, 242, 246,
	249, 253, 257, 260, 264, 267, 271, 274, 278, 281, 285, 288,
	292, 295, 299, 302, 306, 309, 313, 316, 320, 323, 327, 330,
	334, 337, 341, 344, 348, 351, 355, 358, 362, 365, 369, 372,
	376, 379, 383, 387, 390, 394, 397, 401, 404, 408, 411, 415,
	418, 422, 425, 429, 432, 436, 439, 443, 445, 451, 456, 460,
	465, 470, 474, 479, 483, 488, 492, 497, 500, 506, 510, 515,
	520, 524, 529, 533, 538, 542, 547, 551, 556, 561, 565, 570,
	574, 579, 583, 588, 592, 597, 601, 606, 611, 615, 620, 624,
	629, 633, 638, 642, 647, 652, 656, 661, 665, 670, 674, 679,
	683, 688, 693, 697, 702, 706, 711, 715, 720, 724, 729, 733,
	738, 743, 747, 752, 756, 761, 765, 770, 774, 779, 784, 788,
	793, 797, 802, 806, 811, 815, 820, 825, 829, 834, 838, 843,
	847, 852, 856, 861, 865, 870, 875, 879, 884, 888, 893, 897,
	902, 906, 911, 916, 920, 925, 929, 934, 938, 943, 947, 952,
	956, 961, 966, 970, 975, 979, 984, 988, 993, 997, 1002, 1007,
	1011, 1016, 1020, 1023,
};

static const u8 ana6705_td01_b7_gamma[] = {
	0xb7, 0x01, 0x1b, 0x28, 0x0d, 0x80, 0x00, 0x04,
	0x00, 0x00, 0x1d, 0x00, 0x00, 0x01, 0x01, 0x02,
	0x02, 0x42, 0x43, 0x43, 0x43, 0x43, 0x43, 0x83,
	0xc3, 0x83, 0xc3, 0x83, 0xc3, 0x03, 0x03, 0x03,
	0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

static const u8 ana6705_uk01_b7_gamma[] = {
	0xb7, 0x01, 0x1b, 0x28, 0x0d, 0xc0, 0x00, 0x04,
	0x00, 0x00, 0x1d, 0x00, 0x00, 0x01, 0x01, 0x02,
	0x02, 0x42, 0x43, 0x43, 0x43, 0x43, 0x43, 0x83,
	0xc3, 0x83, 0xc3, 0x83, 0xc3, 0x03, 0x03, 0x03,
	0x03, 0x03, 0x03, 0x03, 0x03, 0x03, 0x00, 0x00,
	0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
};

static int ana6705_dcs_write(struct mipi_dsi_device *dsi, const u8 *data,
			     size_t len)
{
	ssize_t ret = mipi_dsi_dcs_write_buffer(dsi, data, len);

	return ret < 0 ? ret : 0;
}

static int ana6705_panel_bl_update_status(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	struct ana6705_panel *ctx = mipi_dsi_get_drvdata(dsi);
	unsigned int brightness = backlight_get_brightness(bl);
	unsigned int cd_index;
	u16 cd;
	u8 b7[47];
	u8 acl[2] = {0x55, 0x03};
	u8 p51[3] = {0x51};
	int ret;

	/* Stock sends no brightness packet on the off path. */
	if (backlight_is_blank(bl))
		return 0;

	/* Keep-flag display-on net: armed only when all .enable
	 * attempts failed. Retried x3 here, cleared only on success
	 * and retained on failure for the next brightness event;
	 * dies at .disable/.unprepare. Blank returns above and
	 * never fires it. Synchronous in this update, immediately
	 * before the gamma packet below -- same context as routine
	 * brightness writes, no timer/workqueue (the removed
	 * 50 ms work hazard in s6e3fa9).
	 */
	if (ctx->wait_disp_on && ctx->panel.enabled) {
		int attempt;
		int on_ret = -EIO;

		for (attempt = 0; attempt < 3; attempt++) {
			on_ret = mipi_dsi_dcs_set_display_on(dsi);
			if (on_ret >= 0)
				break;
		}
		if (on_ret >= 0)
			ctx->wait_disp_on = false;
		else
			dev_warn(&dsi->dev, "keep-flag display-on retry failed: %d (retained)\n", on_ret);
	}

	/* ponytail: ACL on-byte is 0x03 at every level here. Downstream
	 * ANA-UK01 uses 0x01 above level 255, paired with its HBM gamma
	 * (53 e8), which ML does not send yet (levels >255 clamp to the
	 * normal gamma below); switch to 0x01 when HBM gamma lands.
	 * TD01 downstream sends 0x03 unconditionally.
	 */
	if (brightness > 365)
		brightness = 365;

	/* NOTE(v1): normal-mode brightness only. Levels above 255
	 * are clamped to the 255 candela entry and keep the normal
	 * 53/B7 values below. HBM ELVSS (ANA-UK01 elvss_table),
	 * AOD/ALPM packets (53 22/BB/D1 in its DTS, aod_candela_map)
	 * and the B7 OTP elvss bytes 8/9 + temperature byte 46 read
	 * (left at the DTS template 0x00) are all skipped in v1.
	 */
	cd_index = brightness > 255 ? 255 : brightness;
	cd = ana6705_cd_by_level[cd_index];

	/* Gamma-mode2 B7 template from the DTS blob; byte 6 is the
	 * normal-mode ELVSS value (TD01 0x10, ANA-UK01 0x16, as in
	 * their on-blobs and downstream gamma_mode2 handlers).
	 */
	memcpy(b7, ctx->is_ana_uk01 ? ana6705_uk01_b7_gamma :
				      ana6705_td01_b7_gamma, sizeof(b7));
	b7[6] = ctx->is_ana_uk01 ? 0x16 : 0x10;
	p51[1] = (cd >> 8) & 3;
	p51[2] = cd & 0xff;

	/* LEVEL1-wrapped packet: ACL on (55 03), then gamma-mode2
	 * 53 28 (normal smooth transition), B7, then 51 carrying the
	 * candela cd value. Matches downstream ss_brightness_dcs order
	 * (acl_on before gamma_mode2) and s6e3fa9 above.
	 */
	ret = ana6705_dcs_write(dsi, (const u8[]){0xf0, 0x5a, 0x5a}, 3);
	if (ret < 0)
		return ret;
	ret = ana6705_dcs_write(dsi, acl, sizeof(acl));
	if (ret < 0)
		return ret;
	ret = ana6705_dcs_write(dsi, (const u8[]){0xf0, 0xa5, 0xa5}, 3);
	if (ret < 0)
		return ret;
	ret = ana6705_dcs_write(dsi, (const u8[]){0xf0, 0x5a, 0x5a}, 3);
	if (ret < 0)
		return ret;
	ret = ana6705_dcs_write(dsi, (const u8[]){0x53, 0x28}, 2);
	if (ret < 0)
		return ret;
	ret = ana6705_dcs_write(dsi, b7, sizeof(b7));
	if (ret < 0)
		return ret;
	ret = ana6705_dcs_write(dsi, p51, sizeof(p51));
	if (ret < 0)
		return ret;
	ret = ana6705_dcs_write(dsi, (const u8[]){0xf0, 0xa5, 0xa5}, 3);
	if (ret < 0)
		return ret;

	ctx->brightness = brightness;

	return 0;
}

static int ana6705_panel_bl_get_brightness(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	struct ana6705_panel *ctx = mipi_dsi_get_drvdata(dsi);

	/* ponytail: 0x51 now carries candela cd values (non-unique per
	 * level), so readback cannot recover the level. Return the
	 * last level sent; add reverse mapping only if a reader ever
	 * needs the panel-side value.
	 */
	return ctx->brightness;
}

static const struct backlight_ops ana6705_panel_bl_ops = {
	.update_status = ana6705_panel_bl_update_status,
	.get_brightness = ana6705_panel_bl_get_brightness,
};

static struct backlight_device *
ana6705_panel_create_backlight(struct ana6705_panel *ctx)
{
	struct mipi_dsi_device *dsi = ctx->dsi;
	struct device *dev = &dsi->dev;
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = 255,
		.max_brightness = 365,
	};

	return devm_backlight_device_register(dev, dev_name(dev), dev, dsi,
					      &ana6705_panel_bl_ops, &props);
}

static int ana6705_panel_enable(struct drm_panel *panel)
{
	struct ana6705_panel *ctx = to_ana6705_panel(panel);
	int ret;

	/* A failed prepare leaves the link in LP; stock modes are HS. */
	ctx->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	/* Stock order: brightness packet, then display-on. No FFC
	 * (fixed 1.2 Gbps, no dynamic clock) and no self-mask image
	 * for ANA6705. drm_panel_enable replays the backlight update
	 * afterwards; the duplicate packet is idempotent.
	 */
	if (ctx->panel.backlight) {
		int attempt;

		/* Bounded gamma retry (P3 residual): the sequential
		 * packet aborts on its first NACK, consuming one burst
		 * token per attempt, so a burst of 2+ kills both this
		 * inner replay and the outer drm_panel_enable()
		 * replay, leaving the panel enabled but dark until
		 * the next brightness event. Three attempts here plus
		 * the outer replay rescue bursts up to 3 tokens;
		 * persistent failure stays non-fatal (P3). Safe here:
		 * backlight update_lock is released between attempts.
		 * Mirror of s6e3fa9_panel_enable().
		 */
		for (attempt = 0; attempt < 3; attempt++) {
			ret = backlight_enable(ctx->panel.backlight);
			if (ret >= 0)
				break;
		}
		if (ret < 0)
			dev_warn(&ctx->dsi->dev, "brightness gamma failed: %d (continuing)\n",
				 ret);
	}

	/* Display-on (0x29) synchronously here, still in HS: in the
	 * DRM modeset path .enable runs before the first kickoff, so
	 * no frame DMA can be in flight yet (see s6e3fa9).
	 */
	{
		int attempt;
		/* Bounded retry x3 (was x2): display-on is idempotent; a
		 * NACK burst covering all attempts otherwise aborts
		 * .enable (outer gamma replay never runs, panel->enabled
		 * stays false; the commit still completes via the void
		 * bridge .atomic_enable, DMAing to a dark panel). Mirrors
		 * the gamma x3 retry above and s6e3fa9_panel_enable().
		 * Persistent failure arms the keep-flag net below when a
		 * backlight exists.
		 */
		for (attempt = 0; attempt < 3; attempt++) {
			ret = mipi_dsi_dcs_set_display_on(ctx->dsi);
			if (ret >= 0)
				break;
		}
	}
	if (ret < 0 && ctx->panel.backlight) {
		/* Keep-flag safety net (followup to retry-x3): every
		 * .enable attempt failed, but a backlight event source
		 * exists. Arm instead of failing .enable: retried (x3,
		 * cleared only on success) from bl_update_status on the
		 * outer replay and each later brightness event until
		 * .disable/.unprepare. No backlight => no event can ever
		 * fire it => fatal below, unchanged. Persistent failure
		 * now leaves panel->enabled true with the panel still
		 * dark (the fatal path likewise DMAed to a dark panel
		 * via the void bridge); this warn keeps the mask visible.
		 */
		dev_warn(&ctx->dsi->dev,
			 "display-on failed: %d (keep-flag retry armed)\n", ret);
		ctx->wait_disp_on = true;
		ret = 0;
	}
	if (ret < 0) {
		dev_err(&ctx->dsi->dev, "display-on failed: %d\n", ret);
		return ret;
	}

	return 0;
}

static const struct drm_panel_funcs ana6705_panel_funcs = {
	.prepare = ana6705_panel_prepare,
	.enable = ana6705_panel_enable,
	.unprepare = ana6705_panel_unprepare,
	.disable = ana6705_panel_disable,
	.get_modes = ana6705_panel_get_modes,
};

static int ana6705_panel_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct ana6705_panel *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct ana6705_panel, panel,
				   &ana6705_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->supplies[0].supply = "vddi";
	ctx->supplies[1].supply = "vddr";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ctx->supplies),
				      ctx->supplies);
	if (ret < 0)
		return dev_err_probe(dev, ret, "Failed to get regulators\n");

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	/* Both DTSs set rx-eot-ignore (and tx-eot-append, the host
	 * default), matching s6e3fa9's mode flags.
	 */
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS |
			  MIPI_DSI_MODE_RX_EOT_IGNORE;

	ctx->panel.prepare_prev_first = true;

	ctx->is_ana_uk01 = (bool)(uintptr_t)of_device_get_match_data(dev);
	/* Stock bootloader reports the fitted panel on the cmdline;
	 * prefer the full ANA6705 names over DT. Never test the bare
	 * "AMS667UK01" substring here: it also matches the S6E3FA9
	 * panel, which panel-samsung-s6e3fa9 handles (its probe now
	 * guards the reverse direction too).
	 */
	if (saved_command_line && strstr(saved_command_line, "ANA6705_AMS667UK01"))
		ctx->is_ana_uk01 = true;
	else if (saved_command_line && strstr(saved_command_line, "ANA6705_AMS670TD01"))
		ctx->is_ana_uk01 = false;
	dev_info(dev, "panel variant is_ana_uk01=%d\n", ctx->is_ana_uk01);

	ctx->brightness = 255;
	ctx->panel.backlight = ana6705_panel_create_backlight(ctx);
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

static void ana6705_panel_remove(struct mipi_dsi_device *dsi)
{
	struct ana6705_panel *ctx = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "Failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id ana6705_panel_of_match[] = {
	{ .compatible = "samsung,ana6705-ams670td01" },
	{ .compatible = "samsung,ana6705-ams667uk01", .data = (void *)1 },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ana6705_panel_of_match);

static struct mipi_dsi_driver ana6705_panel_driver = {
	.probe = ana6705_panel_probe,
	.remove = ana6705_panel_remove,
	.driver = {
		.name = "panel-samsung-ana6705",
		.of_match_table = ana6705_panel_of_match,
	},
};
module_mipi_dsi_driver(ana6705_panel_driver);

MODULE_DESCRIPTION("DRM driver for Samsung ANA6705 AMS670TD01/AMS667UK01 panels");
MODULE_LICENSE("GPL");
