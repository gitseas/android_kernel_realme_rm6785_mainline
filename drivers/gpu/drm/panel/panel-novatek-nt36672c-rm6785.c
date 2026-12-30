// SPDX-License-Identifier: GPL-2.0-only
/*
 * Realme RM6785 (RMX2161L1 / 20682) Novatek NT36672C Tianma LCD panel driver.
 *
 * Supports two modes:
 *   1. Full DRM panel mode (3-lane C-PHY, 1080x2400 @ 60 Hz / 90 Hz) using
 *      the vendor nt36672c_fhdp_dsi_vdo_tianma_zal1878.c init sequence,
 *      enp (GPIO 23) / enn (GPIO 202) bias GPIOs, reset (GPIO 44), and
 *      3-byte DCS 0x51 11-bit backlight (0..2047, min 10).
 *   2. Boot-video backlight fallback when DSI host has mediatek,keep-boot-video.
 */
#include <linux/backlight.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <video/mipi_display.h>

#define NT36672C_MAX_BRIGHTNESS	2047
#define NT36672C_MIN_BRIGHTNESS	10
#define NT36672C_BCTRL_VAL	0x24

struct nt36672c_rm6785 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *enp_gpio;
	struct gpio_desc *enn_gpio;
	struct led_classdev lcd_led;
	struct platform_device *led_pdev;
	bool keep_boot_video;
	bool resume_needed;
	bool disp_blanked;
};

static struct nt36672c_rm6785 *g_rm6785_panel;
extern void begonia_disp_set_screen(bool on);

int rm6785_panel_set_bl_blank(bool blank);
int rm6785_panel_set_bl_blank(bool blank)
{
	if (!g_rm6785_panel || !g_rm6785_panel->panel.backlight)
		return -ENODEV;
	return backlight_device_set_brightness(g_rm6785_panel->panel.backlight,
					     blank ? 0 : 768);
}
EXPORT_SYMBOL_GPL(rm6785_panel_set_bl_blank);

static inline struct nt36672c_rm6785 *to_nt36672c(struct drm_panel *panel)
{
	return container_of(panel, struct nt36672c_rm6785, panel);
}

/*
 * Vendor zal1878 timings: identical pixel clock (306,825 kHz) for 60 Hz and
 * 90 Hz; refresh rate switches purely via VFP (1291 vs 54), matching LK/4.19
 * DynFPS and yielding ~538 MHz PLL (1076 Msps/lane on 3-lane C-PHY).
 */
static const struct drm_display_mode nt36672c_mode_60 = {
	.clock = 306825,
	.hdisplay = 1080,
	.hsync_start = 1080 + 256,
	.hsync_end = 1080 + 256 + 20,
	.htotal = 1080 + 256 + 20 + 22,
	.vdisplay = 2400,
	.vsync_start = 2400 + 1291,
	.vsync_end = 2400 + 1291 + 10,
	.vtotal = 2400 + 1291 + 10 + 10,
	.width_mm = 68,
	.height_mm = 150,
	.type = DRM_MODE_TYPE_DRIVER,
};

static const struct drm_display_mode nt36672c_mode_90 = {
	.clock = 306825,
	.hdisplay = 1080,
	.hsync_start = 1080 + 256,
	.hsync_end = 1080 + 256 + 20,
	.htotal = 1080 + 256 + 20 + 22,
	.vdisplay = 2400,
	.vsync_start = 2400 + 54,
	.vsync_end = 2400 + 54 + 10,
	.vtotal = 2400 + 54 + 10 + 10,
	.width_mm = 68,
	.height_mm = 150,
	.type = DRM_MODE_TYPE_DRIVER | DRM_MODE_TYPE_PREFERRED,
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

static void nt36672c_send_init_seq(struct mipi_dsi_multi_context *ctx)
{
	/* vdd_tp_early_setting */
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0xc0);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4b, 0x1f);
	mipi_dsi_msleep(ctx, 10);

	/* vdd_tp_setting */
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0xc0);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4b, 0x0e);
	mipi_dsi_msleep(ctx, 10);

	/* init_setting_vdo (nt36672c_fhdp_dsi_vdo_tianma_zal1878.c) */
	/* Vendor 4.19 DSI_send_cmd_cmd() uses generic short 0x23 for cmd >= 0xB0. */
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0x25);
	mipi_dsi_generic_write_seq_multi(ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x18, 0x20);
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0xf0);
	mipi_dsi_generic_write_seq_multi(ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x5a, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xa0, 0x08);
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0x23);
	mipi_dsi_generic_write_seq_multi(ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x00, 0x68);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x07, 0x20);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x08, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x09, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x05, 0x33);

	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0x23);
	mipi_dsi_generic_write_seq_multi(ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0a, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0b, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0c, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x0d, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x11, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x12, 0x95);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x15, 0x68);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x16, 0x0b);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x30, 0xf6);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x31, 0xf4);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x32, 0xf4);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x33, 0xf4);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x34, 0xf4);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x35, 0xf4);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x36, 0xf3);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x37, 0xf2);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x38, 0xf1);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x39, 0xf0);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x3a, 0xee);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x3b, 0xec);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x3d, 0xea);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x3f, 0xe8);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x40, 0xe6);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x41, 0xe4);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x45, 0xea);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x46, 0xe8);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x47, 0xe8);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x48, 0xe8);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x49, 0xe8);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4a, 0xe8);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4b, 0xe7);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4c, 0xe6);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4d, 0xe5);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4e, 0xe4);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x4f, 0xe2);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x50, 0xe0);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x51, 0xde);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x52, 0xdc);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x53, 0xda);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x54, 0xd8);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x58, 0xd6);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x59, 0xd4);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x5a, 0xd0);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x5b, 0xcf);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x5c, 0xca);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x5d, 0xc0);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x5e, 0xae);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x5f, 0xab);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x60, 0xa9);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x61, 0xa5);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x62, 0xa0);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x63, 0x98);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x64, 0x94);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x65, 0x92);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x66, 0x90);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x67, 0x8f);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x6f, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x70, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x71, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0xa0, 0x11);
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0xf0);
	mipi_dsi_generic_write_seq_multi(ctx, 0xfb, 0x01);
	mipi_dsi_generic_write_seq_multi(ctx, 0xd2, 0x52);

	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0x24);
	mipi_dsi_generic_write_seq_multi(ctx, 0xfb, 0x01);
	mipi_dsi_generic_write_seq_multi(ctx, 0xe3, 0x03);
	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0xd0);
	mipi_dsi_generic_write_seq_multi(ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x53, 0x22);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x54, 0x02);

	mipi_dsi_generic_write_seq_multi(ctx, 0xff, 0x10);
	mipi_dsi_generic_write_seq_multi(ctx, 0xfb, 0x01);
	/* Vendor table has count=1 for 0x3b, so only 0x03 is sent on wire. */
	mipi_dsi_dcs_write_seq_multi(ctx, 0x3b, 0x03);
	mipi_dsi_generic_write_seq_multi(ctx, 0xb0, 0x01);
	mipi_dsi_generic_write_seq_multi(ctx, 0xc0, 0x00);

	mipi_dsi_dcs_write_seq_multi(ctx, 0x35, 0x00);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x55, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x68, 0x04, 0x01);
	mipi_dsi_dcs_write_seq_multi(ctx, 0x53, NT36672C_BCTRL_VAL);
	mipi_dsi_dcs_exit_sleep_mode_multi(ctx);
	mipi_dsi_msleep(ctx, 70);
	mipi_dsi_dcs_set_display_on_multi(ctx);
}

static int nt36672c_rm6785_prepare(struct drm_panel *panel)
{
	struct nt36672c_rm6785 *ctx = to_nt36672c(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	if (ctx->enp_gpio) {
		usleep_range(1000, 2000);
		gpiod_set_value_cansleep(ctx->enp_gpio, 1);
	}
	if (ctx->enn_gpio) {
		usleep_range(3000, 4000);
		gpiod_set_value_cansleep(ctx->enn_gpio, 1);
		msleep(10);
	}

	if (ctx->reset_gpio) {
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		msleep(10);
		gpiod_set_value_cansleep(ctx->reset_gpio, 0);
		usleep_range(3000, 4000);
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		msleep(10);
		gpiod_set_value_cansleep(ctx->reset_gpio, 0);
		msleep(10);
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		usleep_range(2000, 3000);
	}

	nt36672c_send_init_seq(&dsi_ctx);
	if (dsi_ctx.accum_err)
		dev_err(&ctx->dsi->dev, "NT36672C init failed: %d\n",
			dsi_ctx.accum_err);
	else
		dev_info(&ctx->dsi->dev, "NT36672C panel initialized (3-lane C-PHY)\n");

	return dsi_ctx.accum_err;
}

static int nt36672c_rm6785_unprepare(struct drm_panel *panel)
{
	struct nt36672c_rm6785 *ctx = to_nt36672c(panel);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = ctx->dsi };

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 10);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 60);

	if (ctx->enn_gpio) {
		msleep(8);
		gpiod_set_value_cansleep(ctx->enn_gpio, 0);
	}
	if (ctx->enp_gpio) {
		usleep_range(1000, 2000);
		gpiod_set_value_cansleep(ctx->enp_gpio, 0);
		msleep(10);
	}

	return dsi_ctx.accum_err;
}

static int nt36672c_rm6785_get_modes(struct drm_panel *panel,
				     struct drm_connector *connector)
{
	struct drm_display_mode *m60, *m90;

	m60 = drm_mode_duplicate(connector->dev, &nt36672c_mode_60);
	if (!m60)
		return -ENOMEM;
	drm_mode_set_name(m60);
	drm_mode_probed_add(connector, m60);

	m90 = drm_mode_duplicate(connector->dev, &nt36672c_mode_90);
	if (!m90)
		return 1;
	drm_mode_set_name(m90);
	drm_mode_probed_add(connector, m90);

	connector->display_info.width_mm = 68;
	connector->display_info.height_mm = 150;
	return 2;
}

static const struct drm_panel_funcs nt36672c_rm6785_panel_funcs = {
	.prepare = nt36672c_rm6785_prepare,
	.unprepare = nt36672c_rm6785_unprepare,
	.get_modes = nt36672c_rm6785_get_modes,
};

static int nt36672c_rm6785_bl_update(struct backlight_device *bl)
{
	struct nt36672c_rm6785 *ctx = bl_get_data(bl);
	struct mipi_dsi_device *dsi = ctx->dsi;
	u16 level = bl->props.brightness;
	int ret;

	if (ctx->keep_boot_video) {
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
			return 0;
		}
		if (level)
			level = clamp_t(u16, level, NT36672C_MIN_BRIGHTNESS,
					NT36672C_MAX_BRIGHTNESS);
		if (ctx->resume_needed) {
			ret = nt36672c_write_bctrl(dsi);
			if (ret < 0)
				return ret;
			ret = nt36672c_write_brightness(dsi, level);
			if (ret < 0)
				return ret;
			msleep(20);
			ret = mipi_dsi_dcs_set_display_on(dsi);
			if (ret < 0)
				return ret;
			ctx->resume_needed = false;
			return 0;
		}
		return nt36672c_write_brightness(dsi, level);
	}

	if (backlight_is_blank(bl) || level == 0) {
		if (!ctx->disp_blanked) {
			ctx->disp_blanked = true;
			begonia_disp_set_screen(false);
		}
		ret = nt36672c_write_bctrl(dsi);
		if (ret < 0)
			return ret;
		return nt36672c_write_brightness(dsi, 0);
	}

	if (ctx->disp_blanked) {
		ctx->disp_blanked = false;
		begonia_disp_set_screen(true);
	}
	level = clamp_t(u16, level, NT36672C_MIN_BRIGHTNESS,
			NT36672C_MAX_BRIGHTNESS);
	return nt36672c_write_brightness(dsi, level);
}

static const struct backlight_ops nt36672c_rm6785_bl_ops = {
	.update_status = nt36672c_rm6785_bl_update,
};

static int nt36672c_rm6785_led_set(struct led_classdev *cdev,
				   enum led_brightness val)
{
	struct nt36672c_rm6785 *ctx = container_of(cdev,
						   struct nt36672c_rm6785,
						   lcd_led);
	u16 level = clamp_t(u16, (u16)val, 0, NT36672C_MAX_BRIGHTNESS);

	if (ctx->panel.backlight)
		return backlight_device_set_brightness(ctx->panel.backlight,
						       level);
	return nt36672c_write_brightness(ctx->dsi, level);
}

static int nt36672c_rm6785_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	const struct backlight_properties bl_props = {
		.type = BACKLIGHT_RAW,
		.brightness = 768,
		.max_brightness = NT36672C_MAX_BRIGHTNESS,
	};
	struct nt36672c_rm6785 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct nt36672c_rm6785, panel,
				   &nt36672c_rm6785_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->dsi = dsi;
	ctx->keep_boot_video = of_property_read_bool(dsi->host->dev->of_node,
						     "mediatek,keep-boot-video");
	mipi_dsi_set_drvdata(dsi, ctx);
	g_rm6785_panel = ctx;

	dsi->lanes = 3;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_SYNC_PULSE |
			  MIPI_DSI_MODE_LPM | MIPI_DSI_MODE_NO_EOT_PACKET;

	if (ctx->keep_boot_video) {
		struct backlight_device *bl;

		ret = devm_mipi_dsi_attach(dev, dsi);
		if (ret)
			return dev_err_probe(dev, ret,
					     "cannot attach to boot video\n");
		bl = devm_backlight_device_register(dev, "nt36672c-rm6785", dev,
						    ctx, &nt36672c_rm6785_bl_ops,
						    &bl_props);
		if (IS_ERR(bl))
			return PTR_ERR(bl);
		dev_info(dev, "attached NT36672C boot-video backlight (3-lane C-PHY)\n");
		return 0;
	}

	ctx->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get reset gpio\n");

	ctx->enp_gpio = devm_gpiod_get_optional(dev, "enp", GPIOD_ASIS);
	if (IS_ERR(ctx->enp_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->enp_gpio),
				     "failed to get enp gpio\n");

	ctx->enn_gpio = devm_gpiod_get_optional(dev, "enn", GPIOD_ASIS);
	if (IS_ERR(ctx->enn_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->enn_gpio),
				     "failed to get enn gpio\n");

	ctx->panel.backlight = devm_backlight_device_register(dev,
							      "nt36672c-rm6785",
							      dev, ctx,
							      &nt36672c_rm6785_bl_ops,
							      &bl_props);
	if (IS_ERR(ctx->panel.backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->panel.backlight),
				     "failed to register backlight\n");

	/*
	 * Expose /sys/class/leds/lcd-backlight under platform device
	 * "leds-mt65xx" so vendor genfs_contexts labels brightness and
	 * max_brightness as u:object_r:sysfs_leds:s0 for hal_light_default.
	 */
	ctx->lcd_led.name = "lcd-backlight";
	ctx->lcd_led.max_brightness = NT36672C_MAX_BRIGHTNESS;
	ctx->lcd_led.brightness = 768;
	ctx->lcd_led.brightness_set_blocking = nt36672c_rm6785_led_set;
	ctx->led_pdev = platform_device_register_simple("leds-mt65xx", -1,
							NULL, 0);
	if (IS_ERR(ctx->led_pdev)) {
		dev_warn(dev, "failed to create leds-mt65xx platform device: %pe\n",
			 ctx->led_pdev);
		ctx->led_pdev = NULL;
	}
	if (devm_led_classdev_register(ctx->led_pdev ? &ctx->led_pdev->dev : dev,
				       &ctx->lcd_led))
		dev_warn(dev, "failed to register lcd-backlight LED class\n");

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret < 0) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "failed to attach DSI panel\n");
	}

	dev_info(dev, "NT36672C DRM panel probed (3-lane C-PHY, 60/90 Hz)\n");
	return 0;
}

static void nt36672c_rm6785_remove(struct mipi_dsi_device *dsi)
{
	struct nt36672c_rm6785 *ctx = mipi_dsi_get_drvdata(dsi);

	if (ctx->keep_boot_video)
		return;

	if (ctx->led_pdev) {
		platform_device_unregister(ctx->led_pdev);
		ctx->led_pdev = NULL;
	}
	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id nt36672c_rm6785_of_match[] = {
	{ .compatible = "novatek,nt36672c-rm6785" },
	{ }
};
MODULE_DEVICE_TABLE(of, nt36672c_rm6785_of_match);

static struct mipi_dsi_driver nt36672c_rm6785_driver = {
	.probe = nt36672c_rm6785_probe,
	.remove = nt36672c_rm6785_remove,
	.driver = {
		.name = "panel-novatek-nt36672c-rm6785",
		.of_match_table = nt36672c_rm6785_of_match,
	},
};
module_mipi_dsi_driver(nt36672c_rm6785_driver);

MODULE_DESCRIPTION("Novatek NT36672C RM6785 3-lane C-PHY DSI panel");
MODULE_LICENSE("GPL");
