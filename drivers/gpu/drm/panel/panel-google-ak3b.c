// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google AK3B DSI command-mode AMOLED panel (Google Pixel 8a)
 *
 * Command sequences from Google's GPL-2.0 panel driver
 * (kernel/devices/google/akita, display/panel-google-ak3b.c, at
 * android-16.0.0_r0.10).
 *
 * The bootloader powers the panel on, initialises it and leaves it running
 * at 60 Hz. The driver takes it over as it is and never resets it or
 * touches its supplies: it puts it to sleep and wakes it (sleep in/out,
 * the panel keeps its registers), switches it between 60 and 120 Hz in
 * high-speed (HS) mode and sets its brightness in the normal range. A panel
 * without the bootloader's initialisation is not handled.
 *
 * The Pixel 8a comes with one of two panels (AK3A and AK3B), so the driver
 * reads the panel's ID before its first command, and sends nothing to a
 * panel whose ID1 and ID3 are not the AK3B's. Only the AK3B has been
 * tested.
 */

#include <linux/backlight.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>

#include <video/mipi_display.h>

#include <drm/drm_connector.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

/*
 * Google's normal range, 2 to 800 nits; the levels above it (to 4095) are
 * high brightness mode and are left alone.
 */
#define AK3B_MIN_BRIGHTNESS	209
#define AK3B_MAX_BRIGHTNESS	3175
#define AK3B_DEFAULT_BRIGHTNESS	1023	/* Google's */

/*
 * The panel's ID: MIPI DCS ID1, ID2 and ID3, read as 1e 80 80 on a retail
 * Pixel 8a. Google's panel library takes the three bytes, ID1 lowest, as
 * the module ID it picks command revisions by (0x0080801e for PVT/MP, the
 * suffix "80801e" the bootloader puts on exynos_drm.panel_name). ID1 and ID3
 * name the panel (prototypes read ID1 0x0e, and get other commands); ID2 is
 * its build and is not checked.
 */
static const u8 ak3b_id_regs[] = { 0xda, 0xdb, 0xdc };
#define AK3B_ID1		0x1e
#define AK3B_ID3		0x80

enum ak3b_id {
	AK3B_ID_UNREAD,
	AK3B_ID_AK3B,
	AK3B_ID_OTHER,
};

struct ak3b {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	/* serialises commands from the panel and backlight paths */
	struct mutex lock;
	/* out of sleep: commands and frames reach the panel */
	bool awake;
	u16 brightness;
	enum ak3b_id id;
};

static inline struct ak3b *to_ak3b(struct drm_panel *panel)
{
	return container_of(panel, struct ak3b, panel);
}

/*
 * Lock held. The ID is read before the first command rather than at probe,
 * because gs-dsim-cmd refuses reads as well as writes (-EPERM) until its
 * allow_tx parameter is set, which can come after the panel has probed.
 * Until then nothing is sent anyway. If the read fails otherwise, the panel
 * gets no commands either, since a panel whose ID is unknown may not be an
 * AK3B.
 *
 * Return: false if the panel is not known to be an AK3B.
 */
static bool ak3b_check_id(struct ak3b *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	u8 id[ARRAY_SIZE(ak3b_id_regs)];
	unsigned int i;
	ssize_t ret;

	if (ctx->id != AK3B_ID_UNREAD)
		return ctx->id == AK3B_ID_AK3B;

	for (i = 0; i < ARRAY_SIZE(ak3b_id_regs); i++) {
		ret = mipi_dsi_dcs_read(ctx->dsi, ak3b_id_regs[i], &id[i], 1);
		if (ret == -EPERM)
			return false;
		if (ret != 1) {
			dev_err(dev, "panel ID not read (%zd): sending it no commands\n", ret);
			ctx->id = AK3B_ID_OTHER;
			return false;
		}
	}

	if (id[0] != AK3B_ID1 || id[2] != AK3B_ID3) {
		dev_err(dev, "panel ID %*ph is not an AK3B's: sending it no commands\n",
			(int)sizeof(id), id);
		ctx->id = AK3B_ID_OTHER;
		return false;
	}

	dev_info(dev, "panel ID %*ph\n", (int)sizeof(id), id);
	ctx->id = AK3B_ID_AK3B;
	return true;
}

#define ak3b_test_key_on(ctx)	mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0x5a, 0x5a)
#define ak3b_test_key_off(ctx)	mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0xa5, 0xa5)

/*
 * Google's ak3b_change_frequency() for a panel running in HS mode (the
 * bootloader's HS 60 Hz): HS 120 or HS 60 Hz, and the TE select to match.
 * The frequency update (0xf7) applies both at once.
 */
static void ak3b_write_rate(struct mipi_dsi_multi_context *ctx, unsigned int hz)
{
	ak3b_test_key_on(ctx);
	if (hz == 120) {
		mipi_dsi_dcs_write_seq_multi(ctx, 0x60, 0x00, 0x00);
		mipi_dsi_dcs_write_seq_multi(ctx, 0xb9, 0x31);
	} else {
		mipi_dsi_dcs_write_seq_multi(ctx, 0x60, 0x08, 0x00);
		mipi_dsi_dcs_write_seq_multi(ctx, 0xb9, 0x30);
	}
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf7, 0x0f);
	ak3b_test_key_off(ctx);
}

/* lock held; 16 bits, big endian, as Google's ak3b_set_brightness() */
static void ak3b_write_brightness(struct ak3b *ctx, struct mipi_dsi_multi_context *dsi_ctx)
{
	u8 dbv[] = { MIPI_DCS_SET_DISPLAY_BRIGHTNESS, ctx->brightness >> 8,
		     ctx->brightness & 0xff };

	mipi_dsi_dcs_write_buffer_multi(dsi_ctx, dbv, sizeof(dbv));
}

static int ak3b_prepare(struct drm_panel *panel)
{
	struct ak3b *ctx = to_ak3b(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	guard(mutex)(&ctx->lock);
	if (ctx->awake)
		return 0;
	if (!ak3b_check_id(ctx))
		return -ENODEV;
	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	/* the DSI host wakes the link at 60 Hz */
	ak3b_write_rate(&dsi_ctx, 60);
	if (!dsi_ctx.accum_err)
		ctx->awake = true;
	ak3b_write_brightness(ctx, &dsi_ctx);

	return dsi_ctx.accum_err;
}

static int ak3b_enable(struct drm_panel *panel)
{
	struct ak3b *ctx = to_ak3b(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	guard(mutex)(&ctx->lock);
	if (!ak3b_check_id(ctx))
		return -ENODEV;
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);

	return dsi_ctx.accum_err;
}

/* the first of Google's ak3b_off_cmds; unprepare sends the sleep in */
static int ak3b_disable(struct drm_panel *panel)
{
	struct ak3b *ctx = to_ak3b(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	guard(mutex)(&ctx->lock);
	if (!ak3b_check_id(ctx))
		return -ENODEV;
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);

	return dsi_ctx.accum_err;
}

static int ak3b_unprepare(struct drm_panel *panel)
{
	struct ak3b *ctx = to_ak3b(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	guard(mutex)(&ctx->lock);
	if (!ak3b_check_id(ctx))
		return -ENODEV;
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	if (!dsi_ctx.accum_err)
		ctx->awake = false;

	return dsi_ctx.accum_err;
}

static int ak3b_set_refresh_rate(struct drm_panel *panel, unsigned int hz)
{
	struct ak3b *ctx = to_ak3b(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	if (hz != 60 && hz != 120)
		return -EINVAL;

	guard(mutex)(&ctx->lock);
	if (!ctx->awake || !ak3b_check_id(ctx))
		return -ENODEV;
	ak3b_write_rate(&dsi_ctx, hz);

	return dsi_ctx.accum_err;
}

/*
 * Google's ak3b modes, from panel-google-ak3b.c, with the size from the
 * Pixel 8a's board file (64x141 mm) rather than the driver's 70x149.
 */
#define AK3B_MODE(hz, flags) {						\
	.clock = (1080 + 32 + 12 + 26) * (2400 + 12 + 4 + 26) * (hz) / 1000, \
	.hdisplay = 1080,						\
	.hsync_start = 1080 + 32,					\
	.hsync_end = 1080 + 32 + 12,					\
	.htotal = 1080 + 32 + 12 + 26,					\
	.vdisplay = 2400,						\
	.vsync_start = 2400 + 12,					\
	.vsync_end = 2400 + 12 + 4,					\
	.vtotal = 2400 + 12 + 4 + 26,					\
	.width_mm = 64,							\
	.height_mm = 141,						\
	.type = DRM_MODE_TYPE_DRIVER | (flags),				\
}

/* 60 Hz (preferred, the bootloader's) and 120 Hz */
static const struct drm_display_mode ak3b_modes[] = {
	AK3B_MODE(60, DRM_MODE_TYPE_PREFERRED),
	AK3B_MODE(120, 0),
};

static int ak3b_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(ak3b_modes); i++) {
		struct drm_display_mode *mode;

		mode = drm_mode_duplicate(connector->dev, &ak3b_modes[i]);
		if (!mode)
			return i;
		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}

	return i;
}

static const struct drm_panel_funcs ak3b_panel_funcs = {
	.prepare = ak3b_prepare,
	.enable = ak3b_enable,
	.disable = ak3b_disable,
	.unprepare = ak3b_unprepare,
	.get_modes = ak3b_get_modes,
	.set_refresh_rate = ak3b_set_refresh_rate,
};

static int ak3b_bl_update_status(struct backlight_device *bl)
{
	struct ak3b *ctx = bl_get_data(bl);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	u16 brightness = backlight_get_brightness(bl);

	/* below Google's normal range, but above 0: its lowest level */
	if (brightness && brightness < AK3B_MIN_BRIGHTNESS)
		brightness = AK3B_MIN_BRIGHTNESS;

	guard(mutex)(&ctx->lock);
	ctx->brightness = brightness;
	/* asleep: the level is kept and sent on wake */
	if (!ctx->awake)
		return 0;
	/*
	 * The DSI host does not take commands yet (gs-dsim-cmd's allow_tx), so
	 * the ID is still unread: the level is kept, as when asleep, and sent
	 * with the next write.
	 */
	if (!ak3b_check_id(ctx))
		return ctx->id == AK3B_ID_UNREAD ? 0 : -ENODEV;
	ak3b_write_brightness(ctx, &dsi_ctx);
	if (dsi_ctx.accum_err == -EPERM)
		return 0;

	return dsi_ctx.accum_err;
}

static const struct backlight_ops ak3b_bl_ops = {
	.update_status = ak3b_bl_update_status,
};

static int ak3b_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = AK3B_DEFAULT_BRIGHTNESS,
		.max_brightness = AK3B_MAX_BRIGHTNESS,
		.scale = BACKLIGHT_SCALE_NON_LINEAR,
	};
	struct backlight_device *bl;
	struct ak3b *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct ak3b, panel, &ak3b_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ret = devm_mutex_init(dev, &ctx->lock);
	if (ret)
		return ret;

	ctx->dsi = dsi;
	ctx->brightness = AK3B_DEFAULT_BRIGHTNESS;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS;

	/* the bootloader left it out of sleep with the display on */
	ctx->awake = true;
	ctx->panel.prepared = true;
	ctx->panel.enabled = true;
	ctx->panel.prepare_prev_first = true;

	/* the ID now, before any command, if the host allows reads yet */
	scoped_guard(mutex, &ctx->lock)
		ak3b_check_id(ctx);

	bl = devm_backlight_device_register(dev, dev_name(dev), dev, ctx,
					    &ak3b_bl_ops, &props);
	if (IS_ERR(bl))
		return dev_err_probe(dev, PTR_ERR(bl), "failed to register backlight\n");
	ctx->panel.backlight = bl;

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "failed to attach to DSI host\n");
	}

	return 0;
}

static void ak3b_remove(struct mipi_dsi_device *dsi)
{
	struct ak3b *ctx = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id ak3b_of_match[] = {
	{ .compatible = "google,ak3b" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, ak3b_of_match);

static struct mipi_dsi_driver ak3b_driver = {
	.probe = ak3b_probe,
	.remove = ak3b_remove,
	.driver = {
		.name = "panel-google-ak3b",
		.of_match_table = ak3b_of_match,
	},
};
module_mipi_dsi_driver(ak3b_driver);

MODULE_DESCRIPTION("Google AK3B DSI command mode panel");
MODULE_LICENSE("GPL");
