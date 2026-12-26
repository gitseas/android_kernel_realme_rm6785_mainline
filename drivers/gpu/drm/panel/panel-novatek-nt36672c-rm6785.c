// SPDX-License-Identifier: GPL-2.0-only
/*
 * Realme RM6785 (RMX2161L1 / 20682) Novatek NT36672C Tianma panel on
 * Little Kernel's running 3-lane C-PHY DSI video link.
 *
 * Brightness and blank/unblank sequences match vendor
 * nt36672c_fhdp_dsi_vdo_tianma_zal1878.c (11-bit DBV 0..2047, min 10,
 * 3-byte DCS 0x51 payload).
 */
#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/of.h>

#include <drm/drm_mipi_dsi.h>
#include <video/mipi_display.h>

#define NT36672C_MAX_BRIGHTNESS	2047
#define NT36672C_MIN_BRIGHTNESS	10
#define NT36672C_BCTRL_VAL	0x24

struct nt36672c_rm6785 {
	struct mipi_dsi_device *dsi;
	bool resume_needed;
};

static int nt36672c_write_bctrl(struct mipi_dsi_device *dsi)
{
	const u8 ctrl = NT36672C_BCTRL_VAL;

	return mipi_dsi_dcs_write(dsi, MIPI_DCS_WRITE_CONTROL_DISPLAY,
				  &ctrl, sizeof(ctrl));
}

static int nt36672c_write_brightness(struct mipi_dsi_device *dsi, u16 level)
{
	const u8 buf[3] = {
		(level >> 8) & 0x07,
		level & 0xff,
		0x00,
	};

	return mipi_dsi_dcs_write(dsi, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
				  buf, sizeof(buf));
}

/*
 * Keep rails, reset, C-PHY lanes, and LK's panel initialization untouched.
 * On keep-boot-video we only inject VFP VM commands, so avoid Sleep In (0x10)
 * which powers down the panel state and requires a full LP re-init.
 */
static int nt36672c_rm6785_update(struct backlight_device *bl)
{
	struct nt36672c_rm6785 *ctx = bl_get_data(bl);
	struct mipi_dsi_device *dsi = ctx->dsi;
	u16 level = bl->props.brightness;
	int ret;

	if (backlight_is_blank(bl)) {
		if (ctx->resume_needed)
			return 0;

		ctx->resume_needed = true;
		ret = nt36672c_write_bctrl(dsi);
		if (ret < 0)
			return ret;
		ret = nt36672c_write_brightness(dsi, 0);
		if (ret < 0)
			return ret;
		ret = mipi_dsi_dcs_set_display_off(dsi);
		if (ret < 0)
			return ret;
		msleep(20);
		dev_info(&dsi->dev, "panel display-off sent\n");
		return 0;
	}

	if (level)
		level = clamp_t(u16, level, NT36672C_MIN_BRIGHTNESS,
				NT36672C_MAX_BRIGHTNESS);

	if (ctx->resume_needed) {
		ret = nt36672c_write_bctrl(dsi);
		if (ret < 0) {
			dev_err(&dsi->dev, "wake BCTRL write failed: %d\n", ret);
			return ret;
		}
		ret = nt36672c_write_brightness(dsi, level);
		if (ret < 0) {
			dev_err(&dsi->dev, "wake brightness write failed: %d\n", ret);
			return ret;
		}
		msleep(20);
		ret = mipi_dsi_dcs_set_display_on(dsi);
		if (ret < 0) {
			dev_err(&dsi->dev, "wake Display On failed: %d\n", ret);
			return ret;
		}
		ctx->resume_needed = false;
		dev_info(&dsi->dev, "panel wake sent (brightness=%u)\n", level);
		return 0;
	}

	return nt36672c_write_brightness(dsi, level);
}

static const struct backlight_ops nt36672c_rm6785_bl_ops = {
	.update_status = nt36672c_rm6785_update,
};

static int nt36672c_rm6785_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties props = {
		.type = BACKLIGHT_RAW,
		.brightness = 512,
		.max_brightness = NT36672C_MAX_BRIGHTNESS,
	};
	struct nt36672c_rm6785 *ctx;
	struct backlight_device *bl;
	int ret;

	if (!of_property_read_bool(dsi->host->dev->of_node,
				   "mediatek,keep-boot-video"))
		return -ENODEV;

	ctx = devm_kzalloc(dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->dsi = dsi;
	dsi->lanes = 3;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_SYNC_PULSE;

	ret = devm_mipi_dsi_attach(dev, dsi);
	if (ret)
		return dev_err_probe(dev, ret, "cannot attach to boot video\n");

	bl = devm_backlight_device_register(dev, "nt36672c-rm6785", dev, ctx,
					    &nt36672c_rm6785_bl_ops, &props);
	if (IS_ERR(bl))
		return PTR_ERR(bl);

	dev_info(dev, "attached NT36672C boot-video backlight (3-lane C-PHY)\n");
	return 0;
}

static const struct of_device_id nt36672c_rm6785_of_match[] = {
	{ .compatible = "novatek,nt36672c-rm6785" },
	{ }
};
MODULE_DEVICE_TABLE(of, nt36672c_rm6785_of_match);

static struct mipi_dsi_driver nt36672c_rm6785_driver = {
	.probe = nt36672c_rm6785_probe,
	.driver = {
		.name = "panel-novatek-nt36672c-rm6785",
		.of_match_table = nt36672c_rm6785_of_match,
	},
};
module_mipi_dsi_driver(nt36672c_rm6785_driver);

MODULE_DESCRIPTION("Novatek NT36672C RM6785 DSI boot video panel");
MODULE_LICENSE("GPL");
