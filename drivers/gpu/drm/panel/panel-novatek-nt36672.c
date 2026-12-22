// SPDX-License-Identifier: GPL-2.0-only
/*
 * Novatek NT36672 DSI panel of the Planet Computers Gemini PDA
 *
 * There is no public datasheet. The power-up sequence, the initialisation
 * commands, the delays and the mode timings come from the LCM driver
 * aeon_nt36672_fhd_dsi_vdo_x600_xinli in the vendor's 3.18 kernel. That driver
 * does not describe the registers, so their meaning is not known.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <drm/drm_connector.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_of.h>
#include <drm/drm_panel.h>

struct nt36672_panel {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data supplies[2];
	enum drm_panel_orientation orientation;
};

static inline struct nt36672_panel *to_nt36672_panel(struct drm_panel *panel)
{
	return container_of(panel, struct nt36672_panel, panel);
}

static void nt36672_write(struct mipi_dsi_multi_context *ctx, const u8 *data,
			  size_t len)
{
	/* The vendor kernel sends commands from 0xb0 up as generic writes. */
	if (data[0] >= 0xb0)
		mipi_dsi_generic_write_multi(ctx, data, len);
	else
		mipi_dsi_dcs_write_buffer_multi(ctx, data, len);
}

#define nt36672_write_seq(ctx, seq...)				\
	do {							\
		static const u8 d[] = { seq };			\
		nt36672_write(ctx, d, ARRAY_SIZE(d));		\
	} while (0)

static void nt36672_select_page(struct mipi_dsi_multi_context *ctx, u8 page)
{
	const u8 cmd[] = { 0xff, page };

	nt36672_write(ctx, cmd, ARRAY_SIZE(cmd));
	nt36672_write_seq(ctx, 0xfb, 0x01);
}

/*
 * Rising 10-bit curves for R, G and B, marked "MCR" in the vendor driver. Pages
 * 0x20 (positive) and 0x21 (negative) get the same values.
 */
static void nt36672_write_gamma(struct mipi_dsi_multi_context *ctx)
{
	nt36672_write_seq(ctx, 0xb0,
			  0x00, 0xaa, 0x00, 0xb6, 0x00, 0xc8, 0x00, 0xd9,
			  0x00, 0xea, 0x00, 0xf6, 0x01, 0x07, 0x01, 0x11);
	nt36672_write_seq(ctx, 0xb1,
			  0x01, 0x1c, 0x01, 0x40, 0x01, 0x60, 0x01, 0x90,
			  0x01, 0xb6, 0x01, 0xf1, 0x02, 0x1b, 0x02, 0x1d);
	nt36672_write_seq(ctx, 0xb2,
			  0x02, 0x46, 0x02, 0x75, 0x02, 0x93, 0x02, 0xbe,
			  0x02, 0xdc, 0x03, 0x08, 0x03, 0x16, 0x03, 0x24);
	nt36672_write_seq(ctx, 0xb3,
			  0x03, 0x35, 0x03, 0x49, 0x03, 0x62, 0x03, 0x84,
			  0x03, 0xb3, 0x03, 0xff);
	nt36672_write_seq(ctx, 0xb4,
			  0x01, 0x03, 0x01, 0x09, 0x01, 0x15, 0x01, 0x20,
			  0x01, 0x2a, 0x01, 0x34, 0x01, 0x3c, 0x01, 0x45);
	nt36672_write_seq(ctx, 0xb5,
			  0x01, 0x4d, 0x01, 0x6a, 0x01, 0x82, 0x01, 0xaa,
			  0x01, 0xca, 0x01, 0xfe, 0x02, 0x25, 0x02, 0x26);
	nt36672_write_seq(ctx, 0xb6,
			  0x02, 0x4d, 0x02, 0x7a, 0x02, 0x9a, 0x02, 0xc3,
			  0x02, 0xe1, 0x03, 0x0e, 0x03, 0x1c, 0x03, 0x2a);
	nt36672_write_seq(ctx, 0xb7,
			  0x03, 0x3a, 0x03, 0x4e, 0x03, 0x66, 0x03, 0x88,
			  0x03, 0xb5, 0x03, 0xff);
	nt36672_write_seq(ctx, 0xb8,
			  0x00, 0x00, 0x00, 0x34, 0x00, 0x6c, 0x00, 0x92,
			  0x00, 0xad, 0x00, 0xc4, 0x00, 0xdc, 0x00, 0xeb);
	nt36672_write_seq(ctx, 0xb9,
			  0x00, 0xfc, 0x01, 0x2d, 0x01, 0x53, 0x01, 0x8a,
			  0x01, 0xb3, 0x01, 0xf1, 0x02, 0x1c, 0x02, 0x1d);
	nt36672_write_seq(ctx, 0xba,
			  0x02, 0x46, 0x02, 0x75, 0x02, 0x94, 0x02, 0xbf,
			  0x02, 0xdd, 0x03, 0x0a, 0x03, 0x16, 0x03, 0x25);
	nt36672_write_seq(ctx, 0xbb,
			  0x03, 0x35, 0x03, 0x49, 0x03, 0x61, 0x03, 0x7d,
			  0x03, 0xb1, 0x03, 0xff);
}

static void nt36672_init_sequence(struct mipi_dsi_multi_context *ctx)
{
	nt36672_select_page(ctx, 0x20);
	nt36672_write_seq(ctx, 0x01, 0x33);
	nt36672_write_seq(ctx, 0x06, 0x99);
	nt36672_write_seq(ctx, 0x07, 0x9e);
	nt36672_write_seq(ctx, 0x0e, 0x30);
	nt36672_write_seq(ctx, 0x0f, 0x2e);
	nt36672_write_seq(ctx, 0x1d, 0x33);
	nt36672_write_seq(ctx, 0x6d, 0x66);
	nt36672_write_seq(ctx, 0x68, 0x03);
	nt36672_write_seq(ctx, 0x69, 0x99);
	nt36672_write_seq(ctx, 0x89, 0x0f);
	nt36672_write_seq(ctx, 0x95, 0xcd);
	nt36672_write_seq(ctx, 0x96, 0xcd);

	nt36672_select_page(ctx, 0x24);
	nt36672_write_seq(ctx, 0x00, 0x01);
	nt36672_write_seq(ctx, 0x01, 0x1c);
	nt36672_write_seq(ctx, 0x02, 0x0b);
	nt36672_write_seq(ctx, 0x03, 0x0c);
	nt36672_write_seq(ctx, 0x04, 0x29);
	nt36672_write_seq(ctx, 0x05, 0x0f);
	nt36672_write_seq(ctx, 0x06, 0x0f);
	nt36672_write_seq(ctx, 0x07, 0x03);
	nt36672_write_seq(ctx, 0x08, 0x05);
	nt36672_write_seq(ctx, 0x09, 0x22);
	nt36672_write_seq(ctx, 0x0a, 0x00);
	nt36672_write_seq(ctx, 0x0b, 0x24);
	nt36672_write_seq(ctx, 0x0c, 0x13);
	nt36672_write_seq(ctx, 0x0d, 0x13);
	nt36672_write_seq(ctx, 0x0e, 0x15);
	nt36672_write_seq(ctx, 0x0f, 0x15);
	nt36672_write_seq(ctx, 0x10, 0x17);
	nt36672_write_seq(ctx, 0x11, 0x17);
	nt36672_write_seq(ctx, 0x12, 0x01);
	nt36672_write_seq(ctx, 0x13, 0x1c);
	nt36672_write_seq(ctx, 0x14, 0x0b);
	nt36672_write_seq(ctx, 0x15, 0x0c);
	nt36672_write_seq(ctx, 0x16, 0x29);
	nt36672_write_seq(ctx, 0x17, 0x0f);
	nt36672_write_seq(ctx, 0x18, 0x0f);
	nt36672_write_seq(ctx, 0x19, 0x04);
	nt36672_write_seq(ctx, 0x1a, 0x06);
	nt36672_write_seq(ctx, 0x1b, 0x23);
	nt36672_write_seq(ctx, 0x1c, 0x0f);
	nt36672_write_seq(ctx, 0x1d, 0x24);
	nt36672_write_seq(ctx, 0x1e, 0x13);
	nt36672_write_seq(ctx, 0x1f, 0x13);
	nt36672_write_seq(ctx, 0x20, 0x15);
	nt36672_write_seq(ctx, 0x21, 0x15);
	nt36672_write_seq(ctx, 0x22, 0x17);
	nt36672_write_seq(ctx, 0x23, 0x17);
	nt36672_write_seq(ctx, 0x2f, 0x04);
	nt36672_write_seq(ctx, 0x30, 0x08);
	nt36672_write_seq(ctx, 0x31, 0x04);
	nt36672_write_seq(ctx, 0x32, 0x08);
	nt36672_write_seq(ctx, 0x33, 0x04);
	nt36672_write_seq(ctx, 0x34, 0x04);
	nt36672_write_seq(ctx, 0x35, 0x00);
	nt36672_write_seq(ctx, 0x37, 0x09);
	nt36672_write_seq(ctx, 0x38, 0x75);
	nt36672_write_seq(ctx, 0x39, 0x75);
	nt36672_write_seq(ctx, 0x3b, 0xc0);
	nt36672_write_seq(ctx, 0x3f, 0x75);
	nt36672_write_seq(ctx, 0x60, 0x10);
	nt36672_write_seq(ctx, 0x61, 0x00);
	nt36672_write_seq(ctx, 0x68, 0xc2);
	nt36672_write_seq(ctx, 0x78, 0x80);
	nt36672_write_seq(ctx, 0x79, 0x23);
	nt36672_write_seq(ctx, 0x7a, 0x10);
	nt36672_write_seq(ctx, 0x7b, 0x9b);
	nt36672_write_seq(ctx, 0x7c, 0x80);
	nt36672_write_seq(ctx, 0x7d, 0x06);
	nt36672_write_seq(ctx, 0x7e, 0x02);
	nt36672_write_seq(ctx, 0x8e, 0xf0);
	nt36672_write_seq(ctx, 0x92, 0x76);
	nt36672_write_seq(ctx, 0x93, 0x0a);
	nt36672_write_seq(ctx, 0x94, 0x0a);
	nt36672_write_seq(ctx, 0x99, 0x33);
	nt36672_write_seq(ctx, 0x9b, 0xff);
	nt36672_write_seq(ctx, 0x9f, 0x00);
	nt36672_write_seq(ctx, 0xa3, 0x91);
	nt36672_write_seq(ctx, 0xb3, 0x00);
	nt36672_write_seq(ctx, 0xb4, 0x00);
	nt36672_write_seq(ctx, 0xb5, 0x04);
	nt36672_write_seq(ctx, 0xdc, 0x40);
	nt36672_write_seq(ctx, 0xdd, 0x03);
	nt36672_write_seq(ctx, 0xde, 0x01);
	nt36672_write_seq(ctx, 0xdf, 0x3d);
	nt36672_write_seq(ctx, 0xe0, 0x3d);
	nt36672_write_seq(ctx, 0xe1, 0x22);
	nt36672_write_seq(ctx, 0xe2, 0x24);
	nt36672_write_seq(ctx, 0xe3, 0x0a);
	nt36672_write_seq(ctx, 0xe4, 0x0a);
	nt36672_write_seq(ctx, 0xe8, 0x01);
	nt36672_write_seq(ctx, 0xe9, 0x10);
	nt36672_write_seq(ctx, 0xed, 0x40);

	nt36672_select_page(ctx, 0x25);
	nt36672_write_seq(ctx, 0x0a, 0x81);
	nt36672_write_seq(ctx, 0x0b, 0xcd);
	nt36672_write_seq(ctx, 0x0c, 0x01);
	nt36672_write_seq(ctx, 0x17, 0x82);
	nt36672_write_seq(ctx, 0x21, 0x1b);
	nt36672_write_seq(ctx, 0x22, 0x1b);
	nt36672_write_seq(ctx, 0x24, 0x76);
	nt36672_write_seq(ctx, 0x25, 0x76);
	nt36672_write_seq(ctx, 0x30, 0x2a);
	nt36672_write_seq(ctx, 0x31, 0x2a);
	nt36672_write_seq(ctx, 0x38, 0x2a);
	nt36672_write_seq(ctx, 0x3f, 0x11);
	nt36672_write_seq(ctx, 0x40, 0x3a);
	nt36672_write_seq(ctx, 0x4b, 0x31);
	nt36672_write_seq(ctx, 0x4c, 0x3a);
	nt36672_write_seq(ctx, 0x58, 0x22);
	nt36672_write_seq(ctx, 0x59, 0x05);
	nt36672_write_seq(ctx, 0x5a, 0x0a);
	nt36672_write_seq(ctx, 0x5b, 0x0a);
	nt36672_write_seq(ctx, 0x5c, 0x25);
	nt36672_write_seq(ctx, 0x5d, 0x80);
	nt36672_write_seq(ctx, 0x5e, 0x80);
	nt36672_write_seq(ctx, 0x5f, 0x28);
	nt36672_write_seq(ctx, 0x62, 0x3f);
	nt36672_write_seq(ctx, 0x63, 0x82);
	nt36672_write_seq(ctx, 0x65, 0x00);
	nt36672_write_seq(ctx, 0x66, 0xdd);
	nt36672_write_seq(ctx, 0x6c, 0x6d);
	nt36672_write_seq(ctx, 0x71, 0x6d);
	nt36672_write_seq(ctx, 0x78, 0x25);
	nt36672_write_seq(ctx, 0xc3, 0x00);

	nt36672_select_page(ctx, 0x26);
	nt36672_write_seq(ctx, 0x06, 0xc8);
	nt36672_write_seq(ctx, 0x12, 0x5a);
	nt36672_write_seq(ctx, 0x19, 0x09);
	nt36672_write_seq(ctx, 0x1a, 0x84);
	nt36672_write_seq(ctx, 0x1c, 0xfa);
	nt36672_write_seq(ctx, 0x1d, 0x09);
	nt36672_write_seq(ctx, 0x1e, 0x0b);
	nt36672_write_seq(ctx, 0x99, 0x20);

	nt36672_select_page(ctx, 0x27);
	nt36672_write_seq(ctx, 0x13, 0x08);
	nt36672_write_seq(ctx, 0x14, 0x43);
	nt36672_write_seq(ctx, 0x16, 0xb8);
	nt36672_write_seq(ctx, 0x17, 0xb8);
	nt36672_write_seq(ctx, 0x7a, 0x02);

	nt36672_select_page(ctx, 0x20);
	nt36672_write_gamma(ctx);

	nt36672_select_page(ctx, 0x21);
	nt36672_write_gamma(ctx);

	nt36672_select_page(ctx, 0x10);
	nt36672_write_seq(ctx, 0x51, 0xff);
	nt36672_write_seq(ctx, 0x53, 0x24);
	nt36672_write_seq(ctx, 0x55, 0x00);
	nt36672_write_seq(ctx, 0x36, 0x03);
}

static int nt36672_prepare(struct drm_panel *panel)
{
	struct nt36672_panel *nt = to_nt36672_panel(panel);
	struct mipi_dsi_multi_context ctx = { .dsi = nt->dsi };
	int ret;

	gpiod_set_value_cansleep(nt->reset_gpio, 1);

	ret = regulator_bulk_enable(ARRAY_SIZE(nt->supplies), nt->supplies);
	if (ret)
		return ret;

	msleep(20);

	gpiod_set_value_cansleep(nt->reset_gpio, 0);
	usleep_range(10000, 20000);
	gpiod_set_value_cansleep(nt->reset_gpio, 1);
	usleep_range(10000, 20000);
	gpiod_set_value_cansleep(nt->reset_gpio, 0);
	usleep_range(20000, 30000);

	nt->dsi->mode_flags |= MIPI_DSI_MODE_LPM;

	nt36672_init_sequence(&ctx);

	mipi_dsi_dcs_exit_sleep_mode_multi(&ctx);
	mipi_dsi_msleep(&ctx, 120);
	mipi_dsi_dcs_set_display_on_multi(&ctx);
	mipi_dsi_msleep(&ctx, 10);

	if (ctx.accum_err) {
		gpiod_set_value_cansleep(nt->reset_gpio, 1);
		regulator_bulk_disable(ARRAY_SIZE(nt->supplies), nt->supplies);
	}

	return ctx.accum_err;
}

static int nt36672_unprepare(struct drm_panel *panel)
{
	struct nt36672_panel *nt = to_nt36672_panel(panel);
	struct mipi_dsi_multi_context ctx = { .dsi = nt->dsi };

	nt->dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	mipi_dsi_dcs_set_display_off_multi(&ctx);
	mipi_dsi_msleep(&ctx, 50);
	mipi_dsi_dcs_enter_sleep_mode_multi(&ctx);
	mipi_dsi_msleep(&ctx, 120);

	gpiod_set_value_cansleep(nt->reset_gpio, 1);
	regulator_bulk_disable(ARRAY_SIZE(nt->supplies), nt->supplies);

	return 0;
}

static const struct drm_display_mode nt36672_gemini_mode = {
	/*
	 * The vendor kernel runs the four lanes at 880 Mbps, which is a
	 * 146.667 MHz pixel clock at 24 bpp.
	 *
	 * The touch controller in the same chip scans during the horizontal
	 * blanking, and its firmware crashes when that is shortened. The
	 * vendor writes its porches of 42 pixels to the DSI host in full, the
	 * low-power transitions make the line longer and the panel runs at
	 * 54 Hz. The horizontal porches here include that time: 72 and 78
	 * pixels, from which the DSI host takes it off again.
	 */
	.clock = 146667,
	.hdisplay = 1080,
	.hsync_start = 1080 + 72,
	.hsync_end = 1080 + 72 + 10,
	.htotal = 1080 + 72 + 10 + 78,
	.vdisplay = 2160,
	.vsync_start = 2160 + 10,
	.vsync_end = 2160 + 10 + 3,
	.vtotal = 2160 + 10 + 3 + 15,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static int nt36672_get_modes(struct drm_panel *panel,
			     struct drm_connector *connector)
{
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &nt36672_gemini_mode);
	if (!mode)
		return -ENOMEM;

	drm_mode_set_name(mode);

	/* Computed from the 5.99" diagonal and the 2:1 active area. */
	connector->display_info.width_mm = 68;
	connector->display_info.height_mm = 136;
	drm_mode_probed_add(connector, mode);

	return 1;
}

static enum drm_panel_orientation
nt36672_get_orientation(struct drm_panel *panel)
{
	return to_nt36672_panel(panel)->orientation;
}

static const struct drm_panel_funcs nt36672_panel_funcs = {
	.prepare = nt36672_prepare,
	.unprepare = nt36672_unprepare,
	.get_modes = nt36672_get_modes,
	.get_orientation = nt36672_get_orientation,
};

static int nt36672_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct nt36672_panel *nt;
	int ret;

	nt = devm_drm_panel_alloc(dev, struct nt36672_panel, panel,
				  &nt36672_panel_funcs, DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(nt))
		return PTR_ERR(nt);

	nt->supplies[0].supply = "avdd";
	nt->supplies[1].supply = "avee";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(nt->supplies),
				      nt->supplies);
	if (ret)
		return ret;

	nt->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(nt->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(nt->reset_gpio),
				     "Failed to get reset GPIO\n");

	nt->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, nt);

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_BURST |
			  MIPI_DSI_MODE_LPM | MIPI_DSI_CLOCK_NON_CONTINUOUS;

	ret = drm_of_get_panel_orientation(dev->of_node, &nt->orientation);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get orientation\n");

	ret = drm_panel_of_backlight(&nt->panel);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get backlight\n");

	nt->panel.prepare_prev_first = true;

	drm_panel_add(&nt->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret) {
		drm_panel_remove(&nt->panel);
		return dev_err_probe(dev, ret, "Failed to attach to DSI host\n");
	}

	return 0;
}

static void nt36672_remove(struct mipi_dsi_device *dsi)
{
	struct nt36672_panel *nt = mipi_dsi_get_drvdata(dsi);

	/* The host detaches the device itself when it is unregistered first. */
	if (dsi->attached)
		mipi_dsi_detach(dsi);
	drm_panel_remove(&nt->panel);
}

static const struct of_device_id nt36672_of_match[] = {
	{ .compatible = "planet,gemini-pda-nt36672" },
	{ }
};
MODULE_DEVICE_TABLE(of, nt36672_of_match);

static struct mipi_dsi_driver nt36672_driver = {
	.probe = nt36672_probe,
	.remove = nt36672_remove,
	.driver = {
		.name = "panel-novatek-nt36672",
		.of_match_table = nt36672_of_match,
	},
};
module_mipi_dsi_driver(nt36672_driver);

MODULE_AUTHOR("Julien Etienne <julien.etienne@gmail.com>");
MODULE_DESCRIPTION("Novatek NT36672 DSI panel driver (Planet Gemini PDA)");
MODULE_LICENSE("GPL");
