// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2024 map220v <map220v300@gmail.com>
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/drm_connector.h>
#include <drm/drm_crtc.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

struct panel_info {
	struct drm_panel panel;
	struct drm_connector *connector;
	struct mipi_dsi_device *dsi;
	const struct panel_desc *desc;

	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[2];

	bool enabled;
	/* fingerprint HBM level, 0 = normal; under the backlight's update_lock */
	unsigned int mask_brightness;
	int vrefresh;
};

struct panel_desc {
	unsigned int width_mm;
	unsigned int height_mm;

	unsigned int bpc;
	unsigned int lanes;
	unsigned long mode_flags;
	enum mipi_dsi_pixel_format format;

	const struct drm_display_mode *modes;
	unsigned int num_modes;
	const struct mipi_dsi_device_info dsi_info;
	void (*init_sequence)(struct mipi_dsi_multi_context *dsi_ctx,
			      u16 brightness, int vrefresh);
};

static inline struct panel_info *to_panel_info(struct drm_panel *panel)
{
	return container_of(panel, struct panel_info, panel);
}

static void ams646yd04_init_sequence(struct mipi_dsi_multi_context *dsi_ctx,
				     u16 brightness, int vrefresh)
{
	bool hz90 = vrefresh == 90;

	mipi_dsi_dcs_exit_sleep_mode_multi(dsi_ctx);
	mipi_dsi_msleep(dsi_ctx, 30);

	/* Unlock Level 1 Key */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x5a, 0x5a);

	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf2,
				     0x00, 0x05, 0x0e, 0x58, 0x54, 0x01, 0x0c, 0x00,
				     0xb4, 0x26, 0xe4, 0x2f, 0xb0, 0x0c, 0x09, 0x74,
				     0x26, 0xe4, 0x0c, 0x00, 0x04, 0x10, 0x00, 0x10,
				     0x26, 0xa8, 0x10, 0x00, 0x10, 0x10, 0x34, 0x10,
				     0x00, 0x40, 0x30, 0xc8, 0x00, 0xc8, 0x00, 0x00,
				     0xce);

	mipi_dsi_dcs_set_tear_on_multi(dsi_ctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);

	/* Set Column Address to 1079 */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, MIPI_DCS_SET_COLUMN_ADDRESS, 0x00, 0x00, 0x04, 0x37);
	/* Set Page Address to 2399 */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, MIPI_DCS_SET_PAGE_ADDRESS, 0x00, 0x00, 0x09, 0x5f);

	/* Partial update limitation */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc2,
				     0x1b, 0x41, 0xb0, 0x0e, 0x00, 0x3c, 0x5a, 0x00,
				     0x00);

	/* Unlock Level 2 Key */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfc, 0x5a, 0x5a);

	/*
	 * FFC for the DSI lane rate (REV D). The vendor kernel writes 0x3641
	 * for 1711 Mbps, 0x35a8 for 1730 and 0x3741 for 1680 Mbps: word * rate
	 * is constant. The 90 Hz mode runs the lanes at 1740 Mbps and gets the
	 * word for that rate; with 0x3641 it scans at 91.5 Hz. The 60 Hz mode
	 * (1160 Mbps, outside the vendor table) keeps 0x3641.
	 */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x2a, 0xc5);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xc5, 0x0d, 0x10, 0x80, 0x45);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x2e, 0xc5);
	mipi_dsi_dcs_write_var_seq_multi(dsi_ctx, 0xc5, hz90 ? 0x35 : 0x36, hz90 ? 0x5a : 0x41);

	/* Lock Level 2 Key */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfc, 0xa5, 0xa5);

	/* ERR_FG Setting */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xe5, 0x15);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xed, 0x44, 0x4c, 0x20);

	/* PCD Setting */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xcc, 0x5c, 0x51);

	/* Frequency setting */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x27, 0xf2);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf2, 0x00);

	/* 90 FPS */
	mipi_dsi_usleep_range(dsi_ctx, 17000, 18000);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb0, 0x01, 0xb4, 0x65);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0x65,
					 0x0c, 0x94, 0x0c, 0x5a, 0x0c, 0x30, 0x0b,
					 0xb8, 0x0b, 0x46, 0x0a, 0xf6, 0x09, 0xea,
					 0x09, 0x08, 0x08, 0x1a, 0x07, 0x12, 0x06,
					 0x2a, 0x05, 0x12, 0x03, 0x82, 0x02, 0x08,
					 0x02, 0x08, 0x00, 0x18);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x2a, 0x6a);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0x6a, 0x07, 0x00, 0xc0);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xf7, 0x0f);
	mipi_dsi_usleep_range(dsi_ctx, 17000, 18000);
	/* Frequency setting 1-4: 90 or 60 Hz scan rate (REV D and later) */
	mipi_dsi_generic_write_var_seq_multi(dsi_ctx, 0x60, 0x00, hz90 ? 0x04 : 0x00);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x08, 0xf2);
	mipi_dsi_generic_write_var_seq_multi(dsi_ctx, 0xf2, hz90 ? 0xb4 : 0x04);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x2c, 0x6a);
	mipi_dsi_generic_write_var_seq_multi(dsi_ctx, 0x6a, hz90 ? 0xc0 : 0x80);
	mipi_dsi_generic_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x28, 0x68);
	mipi_dsi_generic_write_var_seq_multi(dsi_ctx, 0x68, hz90 ? 0x02 : 0x22);

	/* Smooth Dimming 4 frame */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x92, 0x63);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x63, 0x04);

	/* Gamma mode 2 Normal (REV A) */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x02, 0x90);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x90, 0x1c);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x53, 0x20);
	mipi_dsi_dcs_write_var_seq_multi(dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
					 brightness >> 8, brightness & 0xff);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb5, 0x14);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xb0, 0x00, 0x76, 0x63);
	/* AOR: stock uses 00 00 18 for every normal-mode brightness level */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x63, 0x00, 0x00, 0x18);

	/* Frequency update */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf7, 0x0f);
	/* Lock Level 1 Key */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0xa5, 0xa5);
	mipi_dsi_msleep(dsi_ctx, 90);

	mipi_dsi_dcs_set_display_on_multi(dsi_ctx);
}

static const struct drm_display_mode ams646yd04_modes[] = {
	{	/* 90 Hz */
		.clock = (1080 + 80 + 84 + 88) * (2400 + 15 + 2 + 2) * 90 / 1000,
		.hdisplay = 1080,
		.hsync_start = 1080 + 80,
		.hsync_end = 1080 + 80 + 84,
		.htotal = 1080 + 80 + 84 + 88,
		.vdisplay = 2400,
		.vsync_start = 2400 + 15,
		.vsync_end = 2400 + 15 + 2,
		.vtotal = 2400 + 15 + 2 + 2,
	},
	{	/* 60 Hz */
		.clock = (1080 + 80 + 84 + 88) * (2400 + 16 + 2 + 2) * 60 / 1000,
		.hdisplay = 1080,
		.hsync_start = 1080 + 80,
		.hsync_end = 1080 + 80 + 84,
		.htotal = 1080 + 80 + 84 + 88,
		.vdisplay = 2400,
		.vsync_start = 2400 + 16,
		.vsync_end = 2400 + 16 + 2,
		.vtotal = 2400 + 16 + 2 + 2,
	},
};

static const struct panel_desc ams646yd04_desc = {
	.modes = ams646yd04_modes,
	.num_modes = ARRAY_SIZE(ams646yd04_modes),
	.dsi_info = {
		.type = "s6e3fc3-ams646yd04",
		.channel = 0,
		.node = NULL,
	},
	.width_mm = 67,
	.height_mm = 150,
	.bpc = 8,
	.lanes = 4,
	.format = MIPI_DSI_FMT_RGB888,
	.mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS | MIPI_DSI_MODE_LPM,
	.init_sequence = ams646yd04_init_sequence,
};

/*
 * High brightness mode for the under-display fingerprint sensor, for REV G
 * panels, as the vendor driver does it (ss_brightness_gamma_mode2_hbm and
 * gamma_mode2_{hbm,normal}_tx_cmds_revG). Levels are the vendor's
 * mask_brightness units, 256 (425 nits) to 486 (800 nits).
 */
#define S6E3FC3_HBM_MIN		256
#define S6E3FC3_HBM_MAX		486

/* vendor hbm_candela_map_table_revG: DBV for index 0..230 */
static u16 s6e3fc3_hbm_dbv(unsigned int i)
{
	if (i <= 18)
		return 2 * i;
	if (i <= 74)
		return i + 18;
	if (i <= 104)
		return 2 * i - 57;
	if (i <= 109)
		return 3 * i - 161;
	return 3 * i - 162;
}

static int s6e3fc3_hbm_set(struct panel_info *pinfo, unsigned int level,
			   u16 brightness)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = pinfo->dsi };
	unsigned int frame = pinfo->vrefresh > 60 ? 12 : 17;
	unsigned int delay = pinfo->vrefresh > 60 ? 12 : 9;
	unsigned int i = level - S6E3FC3_HBM_MIN;
	u16 dbv = level ? s6e3fc3_hbm_dbv(i) : brightness;
	/* vendor hbm_aor_manual[] */
	u16 aor = !level ? 0x18 : i <= 74 ? 400 - 5 * i : 0x18;

	pinfo->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x5a, 0x5a);
	if (level) {
		/* smooth dimming off first */
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x91, 0x63);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x63, 0x20);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x20);
		mipi_dsi_msleep(&dsi_ctx, frame);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x0f);
	}
	/* ACL off */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x55, 0x00);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x91, 0x63);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x63, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x02, 0x03, 0x63);
	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, 0x63, 0xf1, level ? 0x00 : 0x07);
	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, 0x53, level ? 0xe0 : 0x20);
	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
					 dbv >> 8, dbv & 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb5, 0x14);
	/* panel limitation: the AOR setting must follow a little later */
	mipi_dsi_msleep(&dsi_ctx, delay);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x02, 0x03, 0x63);
	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, 0x63, 0xf0, level ? 0x07 : 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x76, 0x63);
	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, 0x63, level ? 0x01 : 0x00,
					 aor >> 8, aor & 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x0f);
	if (!level) {
		/* smooth dimming back on, as the next stock brightness write does */
		mipi_dsi_msleep(&dsi_ctx, frame);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb0, 0x00, 0x91, 0x63);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x63, 0x60);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf7, 0x0f);
	}
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xa5, 0xa5);

	pinfo->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	return dsi_ctx.accum_err;
}

/* The sequences above are only known to be right for REV G (ID 80 00 0a) */
static int s6e3fc3_hbm_check_panel(struct panel_info *pinfo)
{
	u8 id;
	int ret;

	pinfo->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;
	ret = mipi_dsi_dcs_read(pinfo->dsi, 0xdc, &id, sizeof(id));
	pinfo->dsi->mode_flags |= MIPI_DSI_MODE_LPM;
	if (ret < 0)
		return ret;
	if (ret != sizeof(id) || (id & 0x0f) < 0x0a)
		return -EOPNOTSUPP;

	return 0;
}

static ssize_t mask_brightness_show(struct device *dev,
				    struct device_attribute *attr, char *buf)
{
	struct mipi_dsi_device *dsi = bl_get_data(to_backlight_device(dev));
	struct panel_info *pinfo = mipi_dsi_get_drvdata(dsi);

	return sysfs_emit(buf, "%u\n", pinfo->mask_brightness);
}

static ssize_t mask_brightness_store(struct device *dev,
				     struct device_attribute *attr,
				     const char *buf, size_t count)
{
	struct backlight_device *bl = to_backlight_device(dev);
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	struct panel_info *pinfo = mipi_dsi_get_drvdata(dsi);
	unsigned int level;
	int ret;

	ret = kstrtouint(buf, 0, &level);
	if (ret)
		return ret;
	if (level && (level < S6E3FC3_HBM_MIN || level > S6E3FC3_HBM_MAX))
		return -EINVAL;

	mutex_lock(&bl->update_lock);
	if (level && (!pinfo->enabled || backlight_is_blank(bl))) {
		ret = -ENXIO;
	} else if (level) {
		ret = s6e3fc3_hbm_check_panel(pinfo);
		if (!ret) {
			/* set even if a write fails, so that 0 undoes it */
			pinfo->mask_brightness = level;
			ret = s6e3fc3_hbm_set(pinfo, level, 0);
		}
	} else if (pinfo->mask_brightness) {
		ret = s6e3fc3_hbm_set(pinfo, 0, backlight_get_brightness(bl));
		if (!ret)
			pinfo->mask_brightness = 0;
	}
	mutex_unlock(&bl->update_lock);

	return ret ?: count;
}
static DEVICE_ATTR_RW(mask_brightness);

static void s6e3fc3_reset(struct panel_info *pinfo)
{
	gpiod_set_value_cansleep(pinfo->reset_gpio, 1);
	usleep_range(12000, 13000);
	gpiod_set_value_cansleep(pinfo->reset_gpio, 0);
	usleep_range(12000, 13000);
}

/* Refresh rate of the mode being enabled; the first mode until there is a state */
static int s6e3fc3_vrefresh(struct panel_info *pinfo)
{
	struct drm_connector *connector = pinfo->connector;

	if (!connector || !connector->state || !connector->state->crtc)
		return drm_mode_vrefresh(&pinfo->desc->modes[0]);

	return drm_mode_vrefresh(&connector->state->crtc->state->mode);
}

static int s6e3fc3_enable(struct drm_panel *panel)
{
	struct panel_info *pinfo = to_panel_info(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = pinfo->dsi };

	/*
	 * Pass the stored level: backlight_get_brightness() reads 0 here, the
	 * backlight is un-blanked only after this op, in drm_panel_enable().
	 */
	pinfo->vrefresh = s6e3fc3_vrefresh(pinfo);
	pinfo->desc->init_sequence(&dsi_ctx, panel->backlight->props.brightness,
				   pinfo->vrefresh);
	if (dsi_ctx.accum_err) {
		gpiod_set_value_cansleep(pinfo->reset_gpio, 1);
		regulator_bulk_disable(ARRAY_SIZE(pinfo->supplies), pinfo->supplies);
	} else {
		pinfo->enabled = true;
	}

	return dsi_ctx.accum_err;
}

static int s6e3fc3_prepare(struct drm_panel *panel)
{
	struct panel_info *pinfo = to_panel_info(panel);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(pinfo->supplies), pinfo->supplies);
	if (ret < 0) {
		dev_err(panel->dev, "failed to enable regulators: %d\n", ret);
		return ret;
	}

	s6e3fc3_reset(pinfo);

	return 0;
}

static int s6e3fc3_disable(struct drm_panel *panel)
{
	struct panel_info *pinfo = to_panel_info(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = pinfo->dsi };

	mutex_lock(&panel->backlight->update_lock);
	pinfo->enabled = false;
	pinfo->mask_brightness = 0;
	mutex_unlock(&panel->backlight->update_lock);

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 70);

	return dsi_ctx.accum_err;
}

static int s6e3fc3_unprepare(struct drm_panel *panel)
{
	struct panel_info *pinfo = to_panel_info(panel);

	gpiod_set_value_cansleep(pinfo->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(pinfo->supplies), pinfo->supplies);

	return 0;
}

static int s6e3fc3_get_modes(struct drm_panel *panel,
			     struct drm_connector *connector)
{
	struct panel_info *pinfo = to_panel_info(panel);
	int i;

	for (i = 0; i < pinfo->desc->num_modes; i++) {
		const struct drm_display_mode *m = &pinfo->desc->modes[i];
		struct drm_display_mode *mode;

		mode = drm_mode_duplicate(connector->dev, m);
		if (!mode) {
			dev_err(panel->dev, "failed to add mode %ux%u@%u\n",
				m->hdisplay, m->vdisplay, drm_mode_vrefresh(m));
			return -ENOMEM;
		}

		mode->type = DRM_MODE_TYPE_DRIVER;
		if (i == 0)
			mode->type |= DRM_MODE_TYPE_PREFERRED;

		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}

	connector->display_info.width_mm = pinfo->desc->width_mm;
	connector->display_info.height_mm = pinfo->desc->height_mm;
	connector->display_info.bpc = pinfo->desc->bpc;
	pinfo->connector = connector;

	return pinfo->desc->num_modes;
}

static const struct drm_panel_funcs s6e3fc3_panel_funcs = {
	.disable = s6e3fc3_disable,
	.enable = s6e3fc3_enable,
	.prepare = s6e3fc3_prepare,
	.unprepare = s6e3fc3_unprepare,
	.get_modes = s6e3fc3_get_modes,
};

static int s6e3fc3_bl_update_status(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	struct panel_info *pinfo = mipi_dsi_get_drvdata(dsi);
	u16 brightness = backlight_get_brightness(bl);
	int ret;

	if (!pinfo->enabled)
		return 0;

	/* In HBM the new level is only stored, until HBM ends or a blank ends it */
	if (pinfo->mask_brightness) {
		if (!backlight_is_blank(bl))
			return 0;
		pinfo->mask_brightness = 0;
		return s6e3fc3_hbm_set(pinfo, 0, brightness);
	}

	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	ret = mipi_dsi_dcs_set_display_brightness_large(dsi, brightness);
	if (ret < 0)
		return ret;

	dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	return 0;
}

static int s6e3fc3_bl_get_brightness(struct backlight_device *bl)
{
	struct mipi_dsi_device *dsi = bl_get_data(bl);
	struct panel_info *pinfo = mipi_dsi_get_drvdata(dsi);
	u16 brightness;
	int ret;

	if (!pinfo->enabled)
		return 0;

	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	ret = mipi_dsi_dcs_get_display_brightness_large(dsi, &brightness);
	if (ret < 0)
		return ret;

	dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	return brightness;
}

static const struct backlight_ops s6e3fc3_bl_ops = {
	.update_status = s6e3fc3_bl_update_status,
	.get_brightness = s6e3fc3_bl_get_brightness,
};

static struct backlight_device *s6e3fc3_create_backlight(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = 1023,
		.max_brightness = 1023,
		.scale = BACKLIGHT_SCALE_LINEAR,
	};

	struct backlight_device *bl;
	int ret;

	bl = devm_backlight_device_register(dev, dev_name(dev), dev, dsi,
					    &s6e3fc3_bl_ops, &props);
	if (IS_ERR(bl))
		return bl;

	/* removed with the backlight device */
	ret = device_create_file(&bl->dev, &dev_attr_mask_brightness);

	return ret ? ERR_PTR(ret) : bl;
}

static int s6e3fc3_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct panel_info *pinfo;
	int ret;

	pinfo = devm_drm_panel_alloc(dev, struct panel_info, panel,
				     &s6e3fc3_panel_funcs, DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(pinfo))
		return PTR_ERR(pinfo);

	pinfo->supplies[0].supply = "vddio";
	pinfo->supplies[1].supply = "vci";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(pinfo->supplies),
				      pinfo->supplies);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	pinfo->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(pinfo->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(pinfo->reset_gpio), "failed to get reset gpio\n");

	pinfo->desc = of_device_get_match_data(dev);
	if (!pinfo->desc)
		return -ENODEV;

	pinfo->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, pinfo);

	pinfo->panel.prepare_prev_first = true;

	pinfo->panel.backlight = s6e3fc3_create_backlight(dsi);
	if (IS_ERR(pinfo->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(pinfo->panel.backlight),
				     "failed to create backlight\n");

	drm_panel_add(&pinfo->panel);

	dsi->lanes = pinfo->desc->lanes;
	dsi->format = pinfo->desc->format;
	dsi->mode_flags = pinfo->desc->mode_flags;

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&pinfo->panel);
		return dev_err_probe(dev, ret, "cannot attach to DSI host\n");
	}

	return 0;
}

static void s6e3fc3_remove(struct mipi_dsi_device *dsi)
{
	struct panel_info *pinfo = mipi_dsi_get_drvdata(dsi);
	int ret;

	ret = mipi_dsi_detach(dsi);
	if (ret < 0)
		dev_err(&dsi->dev, "failed to detach from DSI host: %d\n", ret);

	drm_panel_remove(&pinfo->panel);
}

static const struct of_device_id s6e3fc3_of_match[] = {
	{
		.compatible = "samsung,s6e3fc3-ams646yd04",
		.data = &ams646yd04_desc,
	},
	{}
};
MODULE_DEVICE_TABLE(of, s6e3fc3_of_match);

static struct mipi_dsi_driver s6e3fc3_driver = {
	.probe = s6e3fc3_probe,
	.remove = s6e3fc3_remove,
	.driver = {
		.name = "panel-samsung-s6e3fc3",
		.of_match_table = s6e3fc3_of_match,
	},
};
module_mipi_dsi_driver(s6e3fc3_driver);

MODULE_AUTHOR("map220v <map220v300@gmail.com>");
MODULE_DESCRIPTION("DRM driver for Samsung S6E3FC3 based MIPI DSI panels");
MODULE_LICENSE("GPL");
