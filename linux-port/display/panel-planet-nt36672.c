// SPDX-License-Identifier: GPL-2.0
/*
 * Command data from Planet's Cosmo vendor LCM driver, packaging commit
 * 5ba79b000e56509dae238a647114ebbe1e32e3a2,
 * drivers/misc/mediatek/lcm/aeon_nt36672_fhd_dsi_vdo_x600_xinli/
 * aeon_nt36672_fhd_dsi_vdo_x600_xinli.c (init_setting).
 * The vendor names this panel aeon_nt36672_fhd_dsi_vdo_x800_datong.
 */

#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>

#include <video/mipi_display.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

struct nt36672 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct gpio_desc *reset;
	enum drm_panel_orientation orientation;
	bool prepared;
};

static inline struct nt36672 *to_nt36672(struct drm_panel *panel)
{
	return container_of(panel, struct nt36672, panel);
}

struct nt36672_cmd {
	u8 cmd;
	u8 len;
	const u8 *data;
	u16 delay_ms;
};

#define CMD(c, ...) { (c), sizeof((const u8[]){ __VA_ARGS__ }), (const u8[]){ __VA_ARGS__ } }

#define DELAY(ms) { .delay_ms = (ms) }
static const struct nt36672_cmd nt36672_init[] = {
#include "nt36672-init.h"
};

static int nt36672_write(struct nt36672 *ctx, u8 cmd, const u8 *data, size_t len)
{
	int ret = mipi_dsi_dcs_write(ctx->dsi, cmd, data, len);

	if (ret < 0) {
		dev_err(&ctx->dsi->dev, "command 0x%02x failed: %d\n", cmd, ret);
		return ret;
	}
	return 0;
}

static void nt36672_reset(struct nt36672 *ctx)
{
	/* logical values: 1 = held in reset */
	gpiod_set_value_cansleep(ctx->reset, 1);
	msleep(20);
	gpiod_set_value_cansleep(ctx->reset, 0);
	msleep(10);
	gpiod_set_value_cansleep(ctx->reset, 1);
	msleep(10);
	gpiod_set_value_cansleep(ctx->reset, 0);
	msleep(20);
}

static int nt36672_prepare(struct drm_panel *panel)
{
	struct nt36672 *ctx = to_nt36672(panel);
	unsigned int i;
	int ret;

	if (ctx->prepared)
		return 0;

	nt36672_reset(ctx);

	for (i = 0; i < ARRAY_SIZE(nt36672_init); i++) {
		if (nt36672_init[i].delay_ms) {
			msleep(nt36672_init[i].delay_ms);
			continue;
		}
		ret = nt36672_write(ctx, nt36672_init[i].cmd, nt36672_init[i].data,
				    nt36672_init[i].len);
		if (ret)
			goto fail;
	}

	ctx->prepared = true;

	return 0;

fail:
	gpiod_set_value_cansleep(ctx->reset, 1);
	return ret;
}

static int nt36672_unprepare(struct drm_panel *panel)
{
	struct nt36672 *ctx = to_nt36672(panel);

	if (!ctx->prepared)
		return 0;

	/* Assert reset after the display-off and sleep commands. */
	nt36672_write(ctx, MIPI_DCS_SET_DISPLAY_OFF, NULL, 0);
	msleep(50);
	nt36672_write(ctx, MIPI_DCS_ENTER_SLEEP_MODE, NULL, 0);
	msleep(130);
	gpiod_set_value_cansleep(ctx->reset, 1);

	ctx->prepared = false;
	return 0;
}

static const struct drm_display_mode nt36672_mode = {
	.clock = 160439, /* Vendor porch totals at nominal 60 Hz. */
	.hdisplay = 1080,
	.hsync_start = 1080 + 80,
	.hsync_end = 1080 + 80 + 16,
	.htotal = 1080 + 80 + 16 + 40,
	.vdisplay = 2160,
	.vsync_start = 2160 + 4,
	.vsync_end = 2160 + 4 + 2,
	.vtotal = 2160 + 4 + 2 + 33,
	.width_mm = 68,
	.height_mm = 136,
	.flags = DRM_MODE_FLAG_NHSYNC | DRM_MODE_FLAG_NVSYNC,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static int nt36672_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	struct nt36672 *ctx = to_nt36672(panel);
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &nt36672_mode);
	if (!mode)
		return -ENOMEM;

	drm_mode_set_name(mode);
	drm_mode_probed_add(connector, mode);

	connector->display_info.width_mm = mode->width_mm;
	connector->display_info.height_mm = mode->height_mm;
	connector->display_info.bpc = 8;
	drm_connector_set_panel_orientation(connector, ctx->orientation);

	return 1;
}

static enum drm_panel_orientation nt36672_get_orientation(struct drm_panel *panel)
{
	return to_nt36672(panel)->orientation;
}

static const struct drm_panel_funcs nt36672_funcs = {
	.prepare = nt36672_prepare,
	.unprepare = nt36672_unprepare,
	.get_modes = nt36672_get_modes,
	.get_orientation = nt36672_get_orientation,
};

static int nt36672_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct nt36672 *ctx;
	int ret;

	ctx = devm_kzalloc(dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	/* Preserve the panel state left by the bootloader. */
	ctx->reset = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset))
		return dev_err_probe(dev, PTR_ERR(ctx->reset), "no reset GPIO\n");
	gpiod_direction_output(ctx->reset, 0);

	ret = of_drm_get_panel_orientation(dev->of_node, &ctx->orientation);
	if (ret)
		return dev_err_probe(dev, ret, "bad rotation property\n");

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_BURST |
			  MIPI_DSI_CLOCK_NON_CONTINUOUS | MIPI_DSI_MODE_LPM;

	drm_panel_init(&ctx->panel, dev, &nt36672_funcs, DRM_MODE_CONNECTOR_DSI);
	/* commands need the DSI host powered and in LP-11 before prepare() */
	ctx->panel.prepare_prev_first = true;

	ret = drm_panel_of_backlight(&ctx->panel);
	if (ret)
		return dev_err_probe(dev, ret, "no backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "DSI attach failed\n");
	}

	return 0;
}

static void nt36672_remove(struct mipi_dsi_device *dsi)
{
	struct nt36672 *ctx = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id nt36672_of_match[] = {
	{ .compatible = "planet,cosmocom-nt36672" },
	{ }
};
MODULE_DEVICE_TABLE(of, nt36672_of_match);

static struct mipi_dsi_driver nt36672_driver = {
	.probe = nt36672_probe,
	.remove = nt36672_remove,
	.driver = {
		.name = "panel-planet-nt36672",
		.of_match_table = nt36672_of_match,
	},
};
module_mipi_dsi_driver(nt36672_driver);

MODULE_DESCRIPTION("Planet Cosmo Communicator NT36672 DSI panel");
MODULE_LICENSE("GPL");
