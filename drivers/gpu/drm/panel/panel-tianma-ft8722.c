// SPDX-License-Identifier: GPL-2.0-only
/*
 * Tianma 1080x2400 panel with a FocalTech FT8722 controller, as fitted to the
 * Xiaomi Redmi Note 10 5G (camellia)
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>

#include <video/mipi_display.h>

#include <drm/drm_connector.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>

/* Manufacturer commands: the command in the high byte, the offset in the low */
#define FT8722_ADDRESS_SHIFT	0x00
#define FT8722_UNKNOWN_1C	0x1c
#define FT8722_UNKNOWN_CE50	0xce50
#define FT8722_UNKNOWN_CE68	0xce68
#define FT8722_UNKNOWN_CE82	0xce82
#define FT8722_UNKNOWN_CFE0	0xcfe0
#define FT8722_DEEP_STANDBY	0xf700
#define FT8722_CMD2_ENABLE1	0xff00
#define FT8722_CMD2_ENABLE2	0xff80

#define ft8722_write_seq_multi(dsi_ctx, addr, seq...)				\
	do {									\
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, FT8722_ADDRESS_SHIFT,	\
					     (addr) & 0xff);			\
		mipi_dsi_generic_write_seq_multi(dsi_ctx, (addr) >> 8, seq);	\
	} while (0)

struct tianma_ft8722 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct regulator *vddpos;
	struct regulator *vddneg;
	struct gpio_desc *reset_gpio;
};

static inline struct tianma_ft8722 *to_tianma_ft8722(struct drm_panel *panel)
{
	return container_of(panel, struct tianma_ft8722, panel);
}

static void tianma_ft8722_reset(struct tianma_ft8722 *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(2000, 3000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(12000, 13000);
}

static int tianma_ft8722_on(struct tianma_ft8722 *ctx)
{
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	ft8722_write_seq_multi(&dsi_ctx, FT8722_CMD2_ENABLE1, 0x87, 0x22, 0x01);
	ft8722_write_seq_multi(&dsi_ctx, FT8722_CMD2_ENABLE2, 0x87, 0x22);
	ft8722_write_seq_multi(&dsi_ctx, FT8722_UNKNOWN_CFE0, 0x34);
	ft8722_write_seq_multi(&dsi_ctx, FT8722_UNKNOWN_CE50, 0x8c, 0x8d);
	ft8722_write_seq_multi(&dsi_ctx, FT8722_UNKNOWN_CE68, 0x01, 0x34, 0x00, 0xc8);
	ft8722_write_seq_multi(&dsi_ctx, FT8722_UNKNOWN_CE82, 0x23);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, FT8722_UNKNOWN_1C, 0x02);
	/* Disable the manufacturer commands again */
	ft8722_write_seq_multi(&dsi_ctx, FT8722_CMD2_ENABLE1, 0xff, 0xff, 0xff);

	mipi_dsi_dcs_set_tear_on_multi(&dsi_ctx, MIPI_DSI_DCS_TEAR_MODE_VBLANK);

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 105);
	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 45);

	return dsi_ctx.accum_err;
}

static int tianma_ft8722_disable(struct drm_panel *panel)
{
	struct tianma_ft8722 *ctx = to_tianma_ft8722(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 20);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 140);
	ft8722_write_seq_multi(&dsi_ctx, FT8722_DEEP_STANDBY, 0x5a, 0xa5, 0x95, 0x27);

	return dsi_ctx.accum_err;
}

static void tianma_ft8722_power_off(struct tianma_ft8722 *ctx)
{
	regulator_disable(ctx->vddneg);
	usleep_range(2000, 3000);
	regulator_disable(ctx->vddpos);
}

static int tianma_ft8722_prepare(struct drm_panel *panel)
{
	struct tianma_ft8722 *ctx = to_tianma_ft8722(panel);
	int ret;

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(3000, 4000);

	ret = regulator_enable(ctx->vddpos);
	if (ret)
		return ret;
	usleep_range(4000, 5000);

	ret = regulator_enable(ctx->vddneg);
	if (ret) {
		regulator_disable(ctx->vddpos);
		return ret;
	}
	usleep_range(2000, 3000);

	tianma_ft8722_reset(ctx);

	ret = tianma_ft8722_on(ctx);
	if (ret)
		tianma_ft8722_power_off(ctx);

	return ret;
}

static int tianma_ft8722_unprepare(struct drm_panel *panel)
{
	tianma_ft8722_power_off(to_tianma_ft8722(panel));

	return 0;
}

static const struct drm_display_mode tianma_ft8722_modes[] = {
	{
		.clock = (1080 + 254 + 20 + 22) * (2400 + 1290 + 4 + 20) * 60 / 1000,
		.hdisplay = 1080,
		.hsync_start = 1080 + 254,
		.hsync_end = 1080 + 254 + 20,
		.htotal = 1080 + 254 + 20 + 22,
		.vdisplay = 2400,
		.vsync_start = 2400 + 1290,
		.vsync_end = 2400 + 1290 + 4,
		.vtotal = 2400 + 1290 + 4 + 20,
		.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
	}, {
		.clock = (1080 + 254 + 20 + 22) * (2400 + 54 + 4 + 20) * 90 / 1000,
		.hdisplay = 1080,
		.hsync_start = 1080 + 254,
		.hsync_end = 1080 + 254 + 20,
		.htotal = 1080 + 254 + 20 + 22,
		.vdisplay = 2400,
		.vsync_start = 2400 + 54,
		.vsync_end = 2400 + 54 + 4,
		.vtotal = 2400 + 54 + 4 + 20,
		.type = DRM_MODE_TYPE_DRIVER,
	},
};

static int tianma_ft8722_get_modes(struct drm_panel *panel,
				   struct drm_connector *connector)
{
	struct drm_display_mode *mode;
	int i;

	for (i = 0; i < ARRAY_SIZE(tianma_ft8722_modes); i++) {
		mode = drm_mode_duplicate(connector->dev, &tianma_ft8722_modes[i]);
		if (!mode)
			return -ENOMEM;

		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
	}

	connector->display_info.bpc = 8;
	connector->display_info.width_mm = 68;
	connector->display_info.height_mm = 150;

	return i;
}

static const struct drm_panel_funcs tianma_ft8722_panel_funcs = {
	.prepare = tianma_ft8722_prepare,
	.disable = tianma_ft8722_disable,
	.unprepare = tianma_ft8722_unprepare,
	.get_modes = tianma_ft8722_get_modes,
};

static int tianma_ft8722_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct tianma_ft8722 *ctx;
	int ret;

	/*
	 * Workaround for mtk_dsi_probe(), which registers the DSI host
	 * before it requests its interrupt. If this driver is already loaded,
	 * attaching from there starts the display with no interrupt handler:
	 * the first command times out, and the handler then hangs the CPU.
	 * Wait until the host has finished probing instead.
	 *
	 * Remove this once upstream mtk_dsi_probe() requests the interrupt
	 * before it calls mipi_dsi_host_register().
	 */
	if (!device_is_bound(dsi->host->dev))
		return -EPROBE_DEFER;

	ctx = devm_drm_panel_alloc(dev, struct tianma_ft8722, panel,
				   &tianma_ft8722_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->vddpos = devm_regulator_get(dev, "vddpos");
	if (IS_ERR(ctx->vddpos))
		return dev_err_probe(dev, PTR_ERR(ctx->vddpos),
				     "Failed to get vddpos\n");

	ctx->vddneg = devm_regulator_get(dev, "vddneg");
	if (IS_ERR(ctx->vddneg))
		return dev_err_probe(dev, PTR_ERR(ctx->vddneg),
				     "Failed to get vddneg\n");

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	dsi->lanes = 3;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_SYNC_PULSE |
			  MIPI_DSI_MODE_LPM | MIPI_DSI_CLOCK_NON_CONTINUOUS;

	ctx->panel.prepare_prev_first = true;

	ret = drm_panel_of_backlight(&ctx->panel);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to get backlight\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "Failed to attach to DSI host\n");
	}

	return 0;
}

static void tianma_ft8722_remove(struct mipi_dsi_device *dsi)
{
	struct tianma_ft8722 *ctx = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id tianma_ft8722_of_match[] = {
	{ .compatible = "xiaomi,camellia-tianma-ft8722" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, tianma_ft8722_of_match);

static struct mipi_dsi_driver tianma_ft8722_driver = {
	.probe = tianma_ft8722_probe,
	.remove = tianma_ft8722_remove,
	.driver = {
		.name = "panel-tianma-ft8722",
		.of_match_table = tianma_ft8722_of_match,
	},
};
module_mipi_dsi_driver(tianma_ft8722_driver);

MODULE_DESCRIPTION("DRM driver for the Tianma FT8722 video mode panel");
MODULE_LICENSE("GPL");
