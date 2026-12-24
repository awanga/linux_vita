// SPDX-License-Identifier: GPL-2.0-only
/*
 * The LCD of the PlayStation Vita PCH-2000
 *
 * Its video comes over DSI and its commands as 9-bit MIPI DBI words over
 * SPI, like the PCH-1000's OLED; its brightness is a backlight of its own.
 * The commands are those the PSVitaAOSP kernel's display driver sends,
 * which have run only in an emulator.
 */

#include <linux/delay.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/regulator/consumer.h>
#include <linux/spi/spi.h>

#include <drm/drm_mipi_dbi.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_of.h>
#include <drm/drm_panel.h>

#include <video/mipi_display.h>

/* One frame at 59.94 Hz, the unit of the panel's waits */
#define PCH2000_FRAME_US 16683

struct pch2000_lcd {
	struct drm_panel panel;
	struct mipi_dbi dbi;
	struct regulator_bulk_data supplies[2];
};

static inline struct pch2000_lcd *to_pch2000_lcd(struct drm_panel *panel)
{
	return container_of(panel, struct pch2000_lcd, panel);
}

static void pch2000_lcd_wait_frames(unsigned int frames)
{
	msleep(DIV_ROUND_UP(frames * PCH2000_FRAME_US, 1000));
}

static int pch2000_lcd_prepare(struct drm_panel *panel)
{
	struct pch2000_lcd *lcd = to_pch2000_lcd(panel);
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(lcd->supplies), lcd->supplies);
	if (ret)
		return ret;
	msleep(20);
	return 0;
}

static int pch2000_lcd_enable(struct drm_panel *panel)
{
	struct mipi_dbi *dbi = &to_pch2000_lcd(panel)->dbi;

	pch2000_lcd_wait_frames(4);
	mipi_dbi_command(dbi, MIPI_DCS_EXIT_SLEEP_MODE);
	pch2000_lcd_wait_frames(13);

	/* Register pages 0, 4 and 0 again, each closed with page 3 */
	mipi_dbi_command(dbi, 0xb0, 0x00);
	mipi_dbi_command(dbi, 0xc0, 0x03, 0x1f, 0x02, 0x23, 0x02, 0x07, 0x07);
	mipi_dbi_command(dbi, 0xb0, 0x03);
	mipi_dbi_command(dbi, 0xb0, 0x04);
	mipi_dbi_command(dbi, 0xc9, 0x00);
	mipi_dbi_command(dbi, 0xb0, 0x03);
	mipi_dbi_command(dbi, 0xb0, 0x00);
	mipi_dbi_command(dbi, 0xb8, 0x00, 0x1a, 0x18, 0x02, 0x40);
	mipi_dbi_command(dbi, 0xb0, 0x03);

	mipi_dbi_command(dbi, MIPI_DCS_SET_DISPLAY_ON);
	pch2000_lcd_wait_frames(1);
	return 0;
}

static int pch2000_lcd_disable(struct drm_panel *panel)
{
	struct mipi_dbi *dbi = &to_pch2000_lcd(panel)->dbi;

	mipi_dbi_command(dbi, MIPI_DCS_SET_DISPLAY_OFF);
	pch2000_lcd_wait_frames(8);
	mipi_dbi_command(dbi, MIPI_DCS_ENTER_SLEEP_MODE);
	pch2000_lcd_wait_frames(6);
	return 0;
}

static int pch2000_lcd_unprepare(struct drm_panel *panel)
{
	struct pch2000_lcd *lcd = to_pch2000_lcd(panel);

	return regulator_bulk_disable(ARRAY_SIZE(lcd->supplies), lcd->supplies);
}

/* 1120 x 585 at 59.94 Hz */
static const struct drm_display_mode pch2000_lcd_mode = {
	.clock = 39273,
	.hdisplay = 960,
	.hsync_start = 960 + 136,
	.hsync_end = 960 + 136 + 4,
	.htotal = 1120,
	.vdisplay = 544,
	.vsync_start = 544 + 4,
	.vsync_end = 544 + 4 + 4,
	.vtotal = 585,
	.width_mm = 111,
	.height_mm = 63,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
};

static int pch2000_lcd_get_modes(struct drm_panel *panel, struct drm_connector *connector)
{
	struct drm_display_mode *mode;

	mode = drm_mode_duplicate(connector->dev, &pch2000_lcd_mode);
	if (!mode)
		return -ENOMEM;

	drm_mode_set_name(mode);
	drm_mode_probed_add(connector, mode);
	connector->display_info.width_mm = mode->width_mm;
	connector->display_info.height_mm = mode->height_mm;
	return 1;
}

static const struct drm_panel_funcs pch2000_lcd_funcs = {
	.prepare = pch2000_lcd_prepare,
	.enable = pch2000_lcd_enable,
	.disable = pch2000_lcd_disable,
	.unprepare = pch2000_lcd_unprepare,
	.get_modes = pch2000_lcd_get_modes,
};

static int pch2000_lcd_probe(struct spi_device *spi)
{
	struct mipi_dsi_device_info info = { .type = "pch2000-lcd" };
	struct device *dev = &spi->dev;
	struct mipi_dsi_device *dsi;
	struct mipi_dsi_host *host;
	struct pch2000_lcd *lcd;
	int ret;

	lcd = devm_kzalloc(dev, sizeof(*lcd), GFP_KERNEL);
	if (!lcd)
		return -ENOMEM;

	lcd->supplies[0].supply = "vdd";
	lcd->supplies[1].supply = "vci";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(lcd->supplies), lcd->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "no supplies\n");

	ret = mipi_dbi_spi_init(spi, &lcd->dbi, NULL);
	if (ret)
		return dev_err_probe(dev, ret, "MIPI DBI init failed\n");

	host = drm_of_get_dsi_bus(dev);
	if (IS_ERR(host))
		return dev_err_probe(dev, PTR_ERR(host), "no DSI host\n");

	dsi = devm_mipi_dsi_device_register_full(dev, host, &info);
	if (IS_ERR(dsi))
		return dev_err_probe(dev, PTR_ERR(dsi), "cannot register the DSI device\n");
	dsi->lanes = 2;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_LPM;

	drm_panel_init(&lcd->panel, dev, &pch2000_lcd_funcs, DRM_MODE_CONNECTOR_DSI);
	ret = drm_panel_of_backlight(&lcd->panel);
	if (ret)
		return dev_err_probe(dev, ret, "no backlight\n");

	spi_set_drvdata(spi, lcd);
	drm_panel_add(&lcd->panel);

	ret = devm_mipi_dsi_attach(dev, dsi);
	if (ret) {
		drm_panel_remove(&lcd->panel);
		return dev_err_probe(dev, ret, "cannot attach to the DSI host\n");
	}
	return 0;
}

static void pch2000_lcd_remove(struct spi_device *spi)
{
	struct pch2000_lcd *lcd = spi_get_drvdata(spi);

	drm_panel_remove(&lcd->panel);
}

static const struct of_device_id pch2000_lcd_of_match[] = {
	{ .compatible = "sony,pch-2000-lcd" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, pch2000_lcd_of_match);

static const struct spi_device_id pch2000_lcd_ids[] = {
	{ "pch-2000-lcd" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(spi, pch2000_lcd_ids);

static struct spi_driver pch2000_lcd_driver = {
	.driver = {
		.name = "panel-sony-pch2000-lcd",
		.of_match_table = pch2000_lcd_of_match,
	},
	.id_table = pch2000_lcd_ids,
	.probe = pch2000_lcd_probe,
	.remove = pch2000_lcd_remove,
};
module_spi_driver(pch2000_lcd_driver);

MODULE_DESCRIPTION("PlayStation Vita PCH-2000 LCD panel");
MODULE_LICENSE("GPL");
