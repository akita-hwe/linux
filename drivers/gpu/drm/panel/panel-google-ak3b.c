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
#include <linux/workqueue.h>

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

#define AK3B_LHBM_TIMEOUT_MS	3000

/* local high brightness mode (the fingerprint circle): off unless allowed */
static bool allow_lhbm;
module_param(allow_lhbm, bool, 0644);
MODULE_PARM_DESC(allow_lhbm, "Allow local high brightness mode (the fingerprint circle); default off");

/*
 * Google's LHBM brightness parameters. The index commands select the global
 * parameter block for the current frequency; the brightness registers are
 * read from the panel and written back unchanged (the factory/user tune).
 * Frequencies: HS120 (index 0), HS60 (1), NS60 (2).
 */
#define AK3B_LHBM_FREQS		3
#define AK3B_LHBM_BRT_LEN	4
#define AK3B_LHBM_GAMMA_LEN	6
static const u8 ak3b_lhbm_read_index[AK3B_LHBM_FREQS][4] = {
	{ 0xb0, 0x00, 0x22, 0xd8 }, /* HS120 */
	{ 0xb0, 0x00, 0x18, 0xd8 }, /* HS60 */
	{ 0xb0, 0x00, 0x1d, 0xd8 }, /* NS60 */
};
static const u8 ak3b_lhbm_write_index[AK3B_LHBM_FREQS][4] = {
	{ 0xb0, 0x03, 0xd7, 0x66 }, /* HS120 */
	{ 0xb0, 0x03, 0xdc, 0x66 }, /* HS60 */
	{ 0xb0, 0x03, 0xe6, 0x66 }, /* NS60 */
};
static const u8 ak3b_lhbm_gamma_index[AK3B_LHBM_FREQS] = {
	0x22, /* HS120 */
	0x18, /* HS60 */
	0x1d, /* NS60 */
};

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
	bool display_on;
	unsigned int hz;	/* rate last set: 60 (HS60) or 120 */
	bool lhbm;
	bool lhbm_ready;
	u8 lhbm_brt[AK3B_LHBM_FREQS][AK3B_LHBM_BRT_LEN];
	u8 lhbm_gamma[AK3B_LHBM_FREQS][AK3B_LHBM_GAMMA_LEN];
	struct delayed_work lhbm_off;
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

static unsigned int ak3b_lhbm_freq(struct ak3b *ctx)
{
	/* 120 Hz is HS120; 60 Hz is the HS60 mode this driver selects */
	return ctx->hz == 120 ? 0 : 1;
}

/*
 * Google's ak3b_lhbm_brightness_init() and ak3b_lhbm_gamma_read(): read the
 * panel's own LHBM brightness parameters and gamma tables. Runs under lock,
 * when the panel is awake and the panel ID is known (DSI reads work).
 */
static int ak3b_read_lhbm_params(struct ak3b *ctx)
{
	struct device *dev = &ctx->dsi->dev;
	unsigned int i;
	ssize_t ret;

	for (i = 0; i < AK3B_LHBM_FREQS; i++) {
		struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

		ak3b_test_key_on(&dsi_ctx);
		mipi_dsi_dcs_write_buffer_multi(&dsi_ctx,
						ak3b_lhbm_read_index[i], 4);
		if (dsi_ctx.accum_err)
			return dsi_ctx.accum_err;
		ret = mipi_dsi_dcs_read(ctx->dsi, 0xd8, ctx->lhbm_brt[i],
					AK3B_LHBM_BRT_LEN);
		ak3b_test_key_off(&dsi_ctx);
		if (ret != AK3B_LHBM_BRT_LEN) {
			dev_err(dev, "LHBM brightness %u not read (%zd)\n", i, ret);
			return ret < 0 ? ret : -EIO;
		}
		if (dsi_ctx.accum_err)
			return dsi_ctx.accum_err;
		dev_info(dev, "LHBM brightness[%u]: %*ph\n", i,
			 AK3B_LHBM_BRT_LEN, ctx->lhbm_brt[i]);
	}

	for (i = 0; i < AK3B_LHBM_FREQS; i++) {
		struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
		u8 *cmd = ctx->lhbm_gamma[i];

		ak3b_test_key_on(&dsi_ctx);
		mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, 0xb0, 0x00,
						 ak3b_lhbm_gamma_index[i], 0xd8);
		if (dsi_ctx.accum_err)
			return dsi_ctx.accum_err;
		ret = mipi_dsi_dcs_read(ctx->dsi, 0xd8, cmd + 1,
					AK3B_LHBM_GAMMA_LEN - 1);
		ak3b_test_key_off(&dsi_ctx);
		if (ret == AK3B_LHBM_GAMMA_LEN - 1) {
			cmd[0] = 0x66;
			dev_info(dev, "LHBM gamma[%u]: %*ph\n", i,
				 AK3B_LHBM_GAMMA_LEN, cmd);
		} else {
			dev_warn(dev, "LHBM gamma %u not read (%zd)\n", i, ret);
			cmd[0] = 0;
		}
		if (dsi_ctx.accum_err)
			return dsi_ctx.accum_err;
	}
	return 0;
}

/* Google's ak3b_lhbm_gamma_write(): write the panel's own LHBM gammas back */
static int ak3b_write_lhbm_gamma(struct ak3b *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	unsigned int i;
	bool any = false;

	for (i = 0; i < AK3B_LHBM_FREQS; i++)
		if (ctx->lhbm_gamma[i][0] == 0x66)
			any = true;
	if (!any)
		return 0;

	ak3b_test_key_on(&dsi_ctx);
	for (i = 0; i < AK3B_LHBM_FREQS; i++) {
		if (ctx->lhbm_gamma[i][0] != 0x66)
			continue;
		mipi_dsi_dcs_write_buffer_multi(&dsi_ctx,
						ak3b_lhbm_write_index[i], 4);
		mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, ctx->lhbm_gamma[i],
						AK3B_LHBM_GAMMA_LEN);
	}
	ak3b_test_key_off(&dsi_ctx);
	return dsi_ctx.accum_err;
}

/* Google's ak3b_lhbm_location_cmd_set: circle centred on the UDFPS sensor */
static int ak3b_write_lhbm_location(struct ak3b *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ak3b_test_key_on(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf1, 0x5a, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x07, 0x6d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6d, 0xcc);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x08, 0x6d);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x6d, 0x21, 0xc6, 0xb9, 0x63);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf1, 0xa5, 0xa5);
	ak3b_test_key_off(&dsi_ctx);
	return dsi_ctx.accum_err;
}

/* Google's ak3b_update_wrctrld(): pulse settings and the LHBM control bit */
static int ak3b_write_wrctrld(struct ak3b *ctx, bool local_hbm)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	bool hs60 = ctx->hz != 120;
	u8 val = 0x20;		/* AK3B_WRCTRLD_BCTRL_BIT */

	if (local_hbm)
		val |= 0x10;	/* AK3B_WRCTRLD_LOCAL_HBM_BIT */

	ak3b_test_key_on(&dsi_ctx);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x0b, 0xf2);
	if (local_hbm && hs60)
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x0c, 0x09, 0xb4);
	else
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x0c, 0x00, 0x24);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x01, 0xbd);
	if (local_hbm) {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbd, 0x00, 0x01, 0x01, 0x01);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x2f, 0xbd);
		if (hs60)
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbd, 0x00);
		else
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbd, 0x02);
	} else {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbd, 0x81, 0x01, 0x03, 0x03);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x2f, 0xbd);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbd, 0x02);
		if (hs60)
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x08, 0x00);
		else
			mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0x00, 0x00);
	}
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x0f);
	ak3b_test_key_off(&dsi_ctx);
	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx,
					 MIPI_DCS_WRITE_CONTROL_DISPLAY, val);
	return dsi_ctx.accum_err;
}

/* Google's ak3b_set_local_hbm_brightness(): the normal LHBM bands */
static int ak3b_write_lhbm_brightness(struct ak3b *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	unsigned int freq = ak3b_lhbm_freq(ctx);
	u8 cmd[1 + AK3B_LHBM_BRT_LEN];
	unsigned int i;

	cmd[0] = 0x66;
	for (i = 0; i < AK3B_LHBM_BRT_LEN; i++)
		cmd[1 + i] = ctx->lhbm_brt[freq][i];

	ak3b_test_key_on(&dsi_ctx);
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, ak3b_lhbm_write_index[freq], 4);
	mipi_dsi_dcs_write_buffer_multi(&dsi_ctx, cmd, sizeof(cmd));
	ak3b_test_key_off(&dsi_ctx);
	return dsi_ctx.accum_err;
}

/* lock held */
static int ak3b_lhbm_init(struct ak3b *ctx)
{
	int ret;

	if (ctx->lhbm_ready)
		return 0;
	ret = ak3b_read_lhbm_params(ctx);
	if (ret)
		return ret;
	ret = ak3b_write_lhbm_gamma(ctx);
	if (ret)
		return ret;
	ret = ak3b_write_lhbm_location(ctx);
	if (ret)
		return ret;
	ctx->lhbm_ready = true;
	return 0;
}

/* lock held */
static int ak3b_lhbm_set(struct ak3b *ctx, bool on)
{
	int ret;

	if (on == ctx->lhbm)
		return 0;
	if (on && (!ctx->awake || !ctx->display_on || !ctx->brightness))
		return -EBUSY;
	if (!ak3b_check_id(ctx))
		return -ENODEV;

	if (on) {
		ret = ak3b_lhbm_init(ctx);
		if (ret)
			return ret;
		ret = ak3b_write_wrctrld(ctx, true);
		if (ret)
			return ret;
		ret = ak3b_write_lhbm_brightness(ctx);
		if (ret) {
			ak3b_write_wrctrld(ctx, false);
			return ret;
		}
	} else {
		ret = ak3b_write_wrctrld(ctx, false);
		if (ret)
			return ret;
	}

	ctx->lhbm = on;
	/* the timer is the current circle's: an earlier one must not end it */
	if (on)
		mod_delayed_work(system_percpu_wq, &ctx->lhbm_off,
				 msecs_to_jiffies(AK3B_LHBM_TIMEOUT_MS));
	else
		cancel_delayed_work(&ctx->lhbm_off);
	return 0;
}

static void ak3b_lhbm_timeout(struct work_struct *work)
{
	struct ak3b *ctx = container_of(to_delayed_work(work), struct ak3b, lhbm_off);

	guard(mutex)(&ctx->lock);
	if (ctx->awake && ctx->display_on)
		ak3b_lhbm_set(ctx, false);
	else
		ctx->lhbm = false;
}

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
	if (!dsi_ctx.accum_err) {
		ctx->awake = true;
		ctx->display_on = false;
		ctx->hz = 60;
		ctx->lhbm = false;
	}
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
	if (!dsi_ctx.accum_err)
		ctx->display_on = true;

	return dsi_ctx.accum_err;
}

/* the first of Google's ak3b_off_cmds; unprepare sends the sleep in */
static int ak3b_disable(struct drm_panel *panel)
{
	struct ak3b *ctx = to_ak3b(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	int ret;

	guard(mutex)(&ctx->lock);
	if (!ak3b_check_id(ctx))
		return -ENODEV;
	if (ctx->lhbm) {
		ret = ak3b_lhbm_set(ctx, false);
		if (ret)
			return ret;
	}
	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	if (!dsi_ctx.accum_err)
		ctx->display_on = false;

	return dsi_ctx.accum_err;
}

static int ak3b_unprepare(struct drm_panel *panel)
{
	struct ak3b *ctx = to_ak3b(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	guard(mutex)(&ctx->lock);
	if (!ak3b_check_id(ctx))
		return -ENODEV;
	cancel_delayed_work(&ctx->lhbm_off);
	ctx->lhbm = false;	/* sleep ends it */
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);
	if (!dsi_ctx.accum_err) {
		ctx->awake = false;
		ctx->display_on = false;
	}

	return dsi_ctx.accum_err;
}

static int ak3b_set_refresh_rate(struct drm_panel *panel, unsigned int hz)
{
	struct ak3b *ctx = to_ak3b(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };
	int ret;

	if (hz != 60 && hz != 120)
		return -EINVAL;

	guard(mutex)(&ctx->lock);
	if (!ctx->awake || !ak3b_check_id(ctx))
		return -ENODEV;
	/* the LHBM settings depend on the frequency: end the circle first */
	if (ctx->lhbm) {
		ret = ak3b_lhbm_set(ctx, false);
		if (ret)
			return ret;
	}
	ak3b_write_rate(&dsi_ctx, hz);
	if (!dsi_ctx.accum_err)
		ctx->hz = hz;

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
	if (!brightness && ctx->lhbm) {
		int ret = ak3b_lhbm_set(ctx, false);
		if (ret)
			return ret;
	}
	ak3b_write_brightness(ctx, &dsi_ctx);
	if (dsi_ctx.accum_err == -EPERM)
		return 0;

	return dsi_ctx.accum_err;
}

static const struct backlight_ops ak3b_bl_ops = {
	.update_status = ak3b_bl_update_status,
};

static ssize_t local_hbm_mode_show(struct device *dev, struct device_attribute *attr,
				   char *buf)
{
	struct ak3b *ctx = bl_get_data(to_backlight_device(dev));

	return sysfs_emit(buf, "%d\n", ctx->lhbm);
}

static ssize_t local_hbm_mode_store(struct device *dev, struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct backlight_device *bl = to_backlight_device(dev);
	struct ak3b *ctx = bl_get_data(bl);
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;
	if (on && (!READ_ONCE(allow_lhbm) || !backlight_get_brightness(bl)))
		return -EPERM;

	guard(mutex)(&ctx->lock);
	ret = ak3b_lhbm_set(ctx, on);
	return ret ?: count;
}
static DEVICE_ATTR_RW(local_hbm_mode);

/* the circle turns itself off after this long (ms), as Google's panels report */
static ssize_t local_hbm_max_timeout_show(struct device *dev, struct device_attribute *attr,
					  char *buf)
{
	return sysfs_emit(buf, "%d\n", AK3B_LHBM_TIMEOUT_MS);
}
static DEVICE_ATTR_RO(local_hbm_max_timeout);

static struct attribute *ak3b_bl_attrs[] = {
	&dev_attr_local_hbm_mode.attr,
	&dev_attr_local_hbm_max_timeout.attr,
	NULL
};
ATTRIBUTE_GROUPS(ak3b_bl);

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
	ctx->hz = 60;
	ctx->brightness = AK3B_DEFAULT_BRIGHTNESS;
	INIT_DELAYED_WORK(&ctx->lhbm_off, ak3b_lhbm_timeout);
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS;

	/* the bootloader left it out of sleep with the display on */
	ctx->awake = true;
	ctx->display_on = true;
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
	ret = sysfs_create_groups(&bl->dev.kobj, ak3b_bl_groups);
	if (ret)
		return dev_err_probe(dev, ret, "LHBM attribute\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		sysfs_remove_groups(&bl->dev.kobj, ak3b_bl_groups);
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "failed to attach to DSI host\n");
	}

	return 0;
}

static void ak3b_remove(struct mipi_dsi_device *dsi)
{
	struct ak3b *ctx = mipi_dsi_get_drvdata(dsi);

	/* no new writes, then the circle off, then nothing can queue its timer */
	sysfs_remove_groups(&ctx->panel.backlight->dev.kobj, ak3b_bl_groups);
	scoped_guard(mutex, &ctx->lock)
		ak3b_lhbm_set(ctx, false);
	cancel_delayed_work_sync(&ctx->lhbm_off);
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
