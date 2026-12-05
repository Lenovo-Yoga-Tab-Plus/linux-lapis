// SPDX-License-Identifier: GPL-2.0-only
/*
 * Novatek NT36532 DriverIC Dual-DSI + DSC panels driver
 *
 * Supports:
 * - OnePlus Pad Pro / Pad 2 ("csot,ppc100hb1-1", 3000x2120)
 * - Lenovo Yoga Tab Plus TB520FU Tianma ("lenovo,tb520fu-tianma-nt36532", 2944x1840)
 * - Lenovo Yoga Tab Plus TB520FU BOE ("lenovo,tb520fu-boe-nt36532", 2944x1840)
 *
 * Based on Osilvfe/linux caihong-v7.3 panel-novatek-nt36532.c
 * Copyright (c) 2025, 2026 Junjie Cao <caojunjie650@gmail.com>
 * Lenovo TB520FU (lapis) support translated from ZUI_18.5.10.037_260929_ROW DTBO
 */

#include <linux/align.h>
#include <linux/backlight.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/hdmi.h>
#include <linux/device-id/of.h>
#include <linux/devm-helpers.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/suspend.h>
#include <linux/of_graph.h>
#include <linux/regulator/consumer.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_atomic.h>
#include <drm/drm_connector.h>
#include <drm/drm_edid.h>
#include <drm/drm_crtc.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_modeset_lock.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_vblank.h>
#include <drm/panel-novatek-nt36532.h>

struct nt36532 {
	struct drm_panel panel;
	struct drm_connector *connector;
	struct drm_crtc *backlight_crtc;
	struct backlight_device *backlight;
	struct work_struct backlight_work;
	bool backlight_pending;
	struct delayed_work pen_work;
	bool pen_present;
	struct mipi_dsi_device *dsi[2];
	const struct panel_info *panel_info;
	struct drm_dsc_config dsc;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data *supplies;
	struct mutex lock;
	bool prepared;
	/* Mode last programmed into the DDIC. -1 until the first init. */
	int programmed_index;
	/* Mode chosen by atomic check for the commit that is about to land. */
	int pending_index;
	/* CRTC was disabled while the system stayed running. The link is up. */
	bool link_held;
	/* The following unprepare must power the panel off. */
	bool force_reset;
	/* DCS 0x55. Stock boot value is UI (1). */
	u8 cabc_mode;
	bool hdr_props;
};

struct nt36532_panel_mode {
	const struct drm_display_mode mode;
	u8 refresh_b2;
	u8 refresh_b3;
	/* Non-zero: refresh to publish. The stored clock stays the PHY clock. */
	u16 list_refresh;
};

struct panel_info {
	unsigned int lanes;
	enum mipi_dsi_pixel_format format;
	unsigned long mode_flags;

	const struct regulator_bulk_data *supplies;
	unsigned int num_supplies;

	const struct nt36532_panel_mode *modes;
	unsigned int num_modes;

	const struct drm_dsc_config *dsc_cfg;

	void (*reset)(struct nt36532 *ctx);
	int (*init_sequence)(struct nt36532 *ctx);

	bool is_dual_dsi;
	bool lock_cmd_page;
	/* Page-0x10 register 0x90. Non-zero on lapis; the 144 page reloads DSC. */
	u8 dsc_ctrl;
};

#define CSOT_BASE_CLOCK_KHZ \
	((1500 + 118 + 20 + 100) * 2 * (2120 + 26 + 2 + 208) * 120 / 1000)

/*
 * Lenovo TB520FU (lapis) 2944x1840 Dual-DSI timing groups:
 * Downstream dtbo_37.dts defines one 120 Hz timing (per-DSI hfp = 139) and a
 * DFPS list (0x90 is 144). dsi_display.c (CONFIG_ARCH_LAPIS) then sets
 * combined h_front_porch = 74 (per-DSI hfp = 37) without changing the DSI
 * bit clock (dsi0 VCO stays ~1.13 GHz). Keeping the 120 Hz DRM clock while
 * shrinking HFP drops that bit clock to ~1.00 GHz, and the 0x80 page then
 * draws a line at each DSC slice. LAPIS_CLOCK_144_KHZ is the short-porch
 * clock whose compressed pclk matches the 120 Hz pclk, so the PLL does not
 * move and the frame is actually 144 Hz.
 */
#define LAPIS_CLOCK_KHZ \
	((1472 + 139 + 16 + 64) * 2 * (1840 + 26 + 2 + 182) * 120 / 1000)
#define LAPIS_CLOCK_144_KHZ \
	(((1472 + 37 + 16 + 64) * 2 * (1840 + 26 + 2 + 182) * 144 + 500) / 1000)

static const struct regulator_bulk_data csot_supplies[] = {
	{ .supply = "vddio" }, /* 1.8 V */
};

static const struct regulator_bulk_data lapis_supplies[] = {
	{ .supply = "vddio", .init_load_uA = 220000 }, /* L12B: 1.80 V */
	{ .supply = "vdd", .init_load_uA = 200000 },   /* L11B: 1.20 V */
	{ .supply = "vci", .init_load_uA = 10000 },    /* L13B: 3.00 V */
};

static inline struct nt36532 *to_nt36532(struct drm_panel *panel)
{
	return container_of(panel, struct nt36532, panel);
}

/* Userspace turning the CRTC off is not suspend. Keep the link up. */
static bool nt36532_session_hold(struct nt36532 *ctx)
{
	return !ctx->force_reset &&
	       READ_ONCE(pm_suspend_target_state) == PM_SUSPEND_ON;
}

static unsigned int nt36532_get_current_mode(struct nt36532 *ctx);
static int nt36532_write_refresh(struct nt36532 *ctx, int old_index,
				 int new_index);

static inline struct mipi_dsi_device *to_primary_dsi(struct nt36532 *ctx)
{
	/* Sync on DSI1 for dual dsi */
	return ctx->panel_info->is_dual_dsi ? ctx->dsi[1] : ctx->dsi[0];
}

static void csot_reset(struct nt36532 *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 10100);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(5000, 5100);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(15000, 15100);
}

/*
 * Lenovo lapis reset sequence from dtbo_37.dts:
 * qcom,mdss-dsi-reset-sequence = <0x00 0x0b 0x01 0x01 0x00 0x03 0x01 0x0a>;
 * With GPIO_ACTIVE_LOW: logical 1 = physical LOW, logical 0 = physical HIGH.
 */
static void lapis_reset(struct nt36532 *ctx)
{
	usleep_range(2000, 2100); /* vddio post-on sleep */
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(11000, 11100);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(1000, 1100);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(3000, 3100);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 10100);
}

static struct nt36532 *nt36532_cabc_ctx;

static int nt36532_apply_cabc(struct nt36532 *ctx)
{
	struct mipi_dsi_device *dsi = to_primary_dsi(ctx);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };
	u8 mode = ctx->cabc_mode;

	/*
	 * Stock qcom,mdss-dsi-cabc-mode-*-commands, sent in LP mode.
	 * 0 off, 1 UI, 2 still, 3 moving. The page stays 0x10.
	 */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xaa);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf1, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x99);
	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_POWER_SAVE, mode);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf1, 0xaa);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x66);

	return dsi_ctx.accum_err;
}

static ssize_t cabc_mode_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct nt36532 *ctx = nt36532_cabc_ctx;
	ssize_t len;

	if (!ctx)
		return -ENODEV;
	mutex_lock(&ctx->lock);
	len = sysfs_emit(buf, "%u\n", ctx->cabc_mode);
	mutex_unlock(&ctx->lock);
	return len;
}

static ssize_t cabc_mode_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct nt36532 *ctx = nt36532_cabc_ctx;
	unsigned int mode;
	int ret = 0;

	if (!ctx)
		return -ENODEV;
	ret = kstrtouint(buf, 0, &mode);
	if (ret)
		return ret;
	if (mode > 3)
		return -EINVAL;

	mutex_lock(&ctx->lock);
	if (mode != ctx->cabc_mode) {
		u8 previous = ctx->cabc_mode;

		ctx->cabc_mode = mode;
		if (ctx->prepared)
			ret = nt36532_apply_cabc(ctx);
		if (ret)
			ctx->cabc_mode = previous;
	}
	mutex_unlock(&ctx->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(cabc_mode);

static void nt36532_cabc_remove(void *data)
{
	struct nt36532 *ctx = data;

	if (ctx->backlight)
		device_remove_file(&ctx->backlight->dev, &dev_attr_cabc_mode);
	if (nt36532_cabc_ctx == ctx)
		nt36532_cabc_ctx = NULL;
}

static int nt36532_prepare(struct drm_panel *panel)
{
	struct nt36532 *ctx = to_nt36532(panel);
	unsigned int nsupplies = ctx->panel_info->num_supplies;
	int index, ret;

	if (ctx->link_held) {
		struct mipi_dsi_multi_context dsi_ctx = {
			.dsi = to_primary_dsi(ctx),
		};

		ctx->link_held = false;
		index = ctx->pending_index;
		if (index < 0)
			index = nt36532_get_current_mode(ctx);
		/*
		 * Same page as the mode that is already up. Display-on
		 * brings the panel back if the video gap made it blank
		 * itself. A different page resets in place below.
		 */
		if (!ctx->force_reset && index == ctx->programmed_index) {
			if (ctx->panel_info->lock_cmd_page) {
				mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x10);
				mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
				mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xaa);
				mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf1, 0x55);
				mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x99);
			}
			mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
			if (ctx->panel_info->lock_cmd_page) {
				mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x55);
				mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf1, 0xaa);
				mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x66);
			}
			return 0;
		}

		/*
		 * The other refresh page. The host kept the PHY. Reset the
		 * panel and run that page's init. Dropping the supplies or
		 * the backlight here is the logout black screen.
		 */
		ctx->force_reset = false;
		ctx->panel_info->reset(ctx);
		mutex_lock(&ctx->lock);
		ret = ctx->panel_info->init_sequence(ctx);
		if (!ret) {
			ctx->prepared = true;
			ctx->programmed_index = index;
		}
		mutex_unlock(&ctx->lock);
		if (ret < 0)
			dev_err(&ctx->dsi[0]->dev,
				"Failed to reinit panel for refresh change: %d\n",
				ret);
		return ret;
	}

	ctx->force_reset = false;

	ret = backlight_disable(ctx->backlight);
	if (ret)
		return ret;

	ret = regulator_bulk_enable(nsupplies, ctx->supplies);
	if (ret < 0)
		return ret;

	ctx->panel_info->reset(ctx);

	mutex_lock(&ctx->lock);
	ret = ctx->panel_info->init_sequence(ctx);
	if (!ret) {
		ctx->prepared = true;
		ctx->programmed_index = ctx->pending_index >= 0 ?
					ctx->pending_index :
					nt36532_get_current_mode(ctx);
	}
	mutex_unlock(&ctx->lock);
	if (ret < 0) {
		gpiod_set_value_cansleep(ctx->reset_gpio, 1);
		regulator_bulk_disable(nsupplies, ctx->supplies);
		return ret;
	}

	return 0;
}

static void nt36532_backlight_work(struct work_struct *work)
{
	struct nt36532 *ctx = container_of(work, struct nt36532, backlight_work);
	struct drm_crtc *crtc = ctx->backlight_crtc;
	struct device *dev = &ctx->dsi[0]->dev;
	u64 first_vblank;
	long completed;
	int ret;

	ret = drm_crtc_vblank_get(crtc);
	if (ret)
		goto error;

	first_vblank = drm_crtc_vblank_count(crtc);
	completed = wait_event_timeout(*drm_crtc_vblank_waitqueue(crtc),
			!READ_ONCE(ctx->backlight_pending) ||
			drm_crtc_vblank_count(crtc) - first_vblank >= 2,
			msecs_to_jiffies(250));
	drm_crtc_vblank_put(crtc);

	if (!READ_ONCE(ctx->backlight_pending))
		return;
	if (!completed) {
		ret = -ETIMEDOUT;
		goto error;
	}

	ret = backlight_enable(ctx->backlight);
	if (!ret)
		return;

	backlight_disable(ctx->backlight);
error:
	dev_err(dev, "Failed to enable backlight after first frame: %d\n", ret);
}

static int nt36532_enable(struct drm_panel *panel)
{
	struct nt36532 *ctx = to_nt36532(panel);

	if (!ctx->backlight)
		return 0;
	if (!ctx->connector || !ctx->connector->state ||
	    !ctx->connector->state->crtc)
		return -ENODEV;

	ctx->backlight_crtc = ctx->connector->state->crtc;
	WRITE_ONCE(ctx->backlight_pending, true);
	schedule_work(&ctx->backlight_work);

	return 0;
}

static int nt36532_disable(struct drm_panel *panel)
{
	struct nt36532 *ctx = to_nt36532(panel);
	int ret;

	/* Logout disables the CRTC. Leave the backlight on; the greeter
	 * reuses this link instead of powering the panel down.
	 */
	if (nt36532_session_hold(ctx))
		return 0;

	WRITE_ONCE(ctx->backlight_pending, false);
	if (ctx->backlight_crtc)
		wake_up_all(drm_crtc_vblank_waitqueue(ctx->backlight_crtc));
	cancel_work_sync(&ctx->backlight_work);

	ret = backlight_disable(ctx->backlight);
	if (ret)
		dev_err(&ctx->dsi[0]->dev, "Failed to disable backlight: %d\n", ret);

	return 0;
}

static int nt36532_off(struct nt36532 *ctx)
{
	struct mipi_dsi_device *dsi = to_primary_dsi(ctx);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };

	if (ctx->panel_info->lock_cmd_page) {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x10);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xaa);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf1, 0x55);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x99);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x28);
	}

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_usleep_range(&dsi_ctx, 10000, 10100);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 100);

	if (ctx->panel_info->lock_cmd_page) {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x10);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x55);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf1, 0xaa);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x66);
	}

	return dsi_ctx.accum_err;
}

static int nt36532_unprepare(struct drm_panel *panel)
{
	struct nt36532 *ctx = to_nt36532(panel);
	struct device *dev = &ctx->dsi[0]->dev;
	int ret;

	if (nt36532_session_hold(ctx)) {
		ctx->link_held = true;
		return 0;
	}

	ctx->force_reset = false;
	ctx->link_held = false;
	mutex_lock(&ctx->lock);
	ctx->prepared = false;
	ret = nt36532_off(ctx);
	mutex_unlock(&ctx->lock);
	if (ret < 0)
		dev_err(dev, "Failed to un-initialize panel: %d\n", ret);

	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	regulator_bulk_disable(ctx->panel_info->num_supplies, ctx->supplies);

	return 0;
}

/*
 * Stock ZUI marks both the Tianma and BOE NT36532 nodes HDR-capable:
 *   qcom,mdss-dsi-panel-peak-brightness = <0x401640>  (419.8 cd/m2)
 *   qcom,mdss-dsi-panel-blackness-level = <0xc9e>     (0.323 cd/m2)
 *   qcom,mdss-dsi-panel-hdr-color-primaries, units of 1/50000:
 *     white 0.290,0.310  red 0.640,0.340  green 0.310,0.600  blue 0.160,0.060
 * There is no panel DCS "enter HDR" command. The link stays 10-bit DSC.
 * CTA coded value 98 is 50*2^(98/32) = 417.7 cd/m2, and min value 71 is
 * 417.7*((71/255)^2)/100 = 0.324 cd/m2. Max frame-average is not in the
 * DT; coded value 64 is 200 cd/m2. Primaries are near sRGB/BT.709.
 */
static void lapis_edid_checksum(u8 *block)
{
	u8 sum = 0;
	int i;

	for (i = 0; i < EDID_LENGTH - 1; i++)
		sum += block[i];
	block[EDID_LENGTH - 1] = -sum;
}

static void lapis_build_edid(u8 *edid)
{
	static const u8 header[8] = {
		0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00
	};
	/* white, red, green, blue, in CTA 1/50000 units. */
	static const u16 primaries[8] = {
		0x38a4, 0x3c8c, 0x7d00, 0x4268,
		0x3c8c, 0x7530, 0x1f40, 0x0bb8,
	};
	static const char name[13] = "Yoga Tab Plus";
	u16 wx, wy, rx, ry, gx, gy, bx, by;
	u8 *cta;
	int i;

	memset(edid, 0, EDID_LENGTH * 2);
	memcpy(edid, header, sizeof(header));
	/* Manufacturer LNV (A=1), product 0x520f (TB520FU). */
	edid[8] = 0x31;
	edid[9] = 0xd6;
	edid[10] = 0x0f;
	edid[11] = 0x52;
	edid[16] = 1;
	edid[17] = 2025 - 1990;
	edid[18] = 1;
	edid[19] = 4;
	edid[20] = DRM_EDID_INPUT_DIGITAL | DRM_EDID_DIGITAL_DEPTH_10;
	edid[21] = 27;
	edid[22] = 17;
	edid[23] = 120; /* gamma 2.2 */
	edid[24] = 0;

	wx = DIV_ROUND_CLOSEST((u32)primaries[0] * 1024, 50000);
	wy = DIV_ROUND_CLOSEST((u32)primaries[1] * 1024, 50000);
	rx = DIV_ROUND_CLOSEST((u32)primaries[2] * 1024, 50000);
	ry = DIV_ROUND_CLOSEST((u32)primaries[3] * 1024, 50000);
	gx = DIV_ROUND_CLOSEST((u32)primaries[4] * 1024, 50000);
	gy = DIV_ROUND_CLOSEST((u32)primaries[5] * 1024, 50000);
	bx = DIV_ROUND_CLOSEST((u32)primaries[6] * 1024, 50000);
	by = DIV_ROUND_CLOSEST((u32)primaries[7] * 1024, 50000);
	edid[25] = ((rx & 3) << 6) | ((ry & 3) << 4) |
		   ((gx & 3) << 2) | (gy & 3);
	edid[26] = ((bx & 3) << 6) | ((by & 3) << 4) |
		   ((wx & 3) << 2) | (wy & 3);
	edid[27] = rx >> 2;
	edid[28] = ry >> 2;
	edid[29] = gx >> 2;
	edid[30] = gy >> 2;
	edid[31] = bx >> 2;
	edid[32] = by >> 2;
	edid[33] = wx >> 2;
	edid[34] = wy >> 2;

	for (i = 38; i < 54; i += 2) {
		edid[i] = 0x01;
		edid[i + 1] = 0x01;
	}

	edid[57] = 0xfc;
	memcpy(&edid[59], name, sizeof(name));
	edid[75] = 0x10;
	edid[93] = 0x10;
	edid[111] = 0x10;
	edid[126] = 1;
	lapis_edid_checksum(edid);

	cta = edid + EDID_LENGTH;
	cta[0] = 0x02;
	cta[1] = 0x03;
	cta[2] = 15;
	cta[3] = 0;
	/*
	 * Colorimetry data block, extended tag 0x05. Bit 7 is BT.2020 RGB.
	 * Mutter offers the HDR switch only when the EDID claims BT.2020 and
	 * the connector lists the BT2020_RGB colorspace.
	 */
	cta[4] = 0xe3;
	cta[5] = 0x05;
	cta[6] = BIT(7);
	cta[7] = 0x00;
	cta[8] = 0xe6;
	cta[9] = 0x06;
	cta[10] = BIT(HDMI_EOTF_TRADITIONAL_GAMMA_SDR) |
		  BIT(HDMI_EOTF_SMPTE_ST2084);
	cta[11] = BIT(HDMI_STATIC_METADATA_TYPE1);
	cta[12] = 98;
	cta[13] = 64;
	cta[14] = 71;
	lapis_edid_checksum(cta);
}

static void lapis_publish_hdr(struct nt36532 *ctx, struct drm_connector *connector)
{
	struct drm_device *dev = connector->dev;
	const struct drm_edid *drm_edid;
	u8 raw[EDID_LENGTH * 2];
	u32 bpc = connector->display_info.bpc;
	unsigned int width_mm = connector->display_info.width_mm;
	unsigned int height_mm = connector->display_info.height_mm;

	if (ctx->dsc.bits_per_component < 10)
		return;

	lapis_build_edid(raw);
	drm_edid = drm_edid_alloc(raw, sizeof(raw));
	if (!drm_edid)
		return;

	if (!drm_edid_valid(drm_edid)) {
		dev_warn(dev->dev, "lapis HDR EDID failed validation\n");
		drm_edid_free(drm_edid);
		return;
	}

	drm_edid_connector_update(connector, drm_edid);
	drm_edid_free(drm_edid);

	/* The EDID stores centimetres. Keep the panel's millimetre size. */
	connector->display_info.bpc = bpc;
	connector->display_info.width_mm = width_mm;
	connector->display_info.height_mm = height_mm;

	if (ctx->hdr_props || !connector->state ||
	    !dev->mode_config.hdr_output_metadata_property)
		return;

	drm_connector_attach_hdr_output_metadata_property(connector);
	drm_connector_attach_max_bpc_property(connector, 8, bpc);
	if (!drm_mode_create_dp_colorspace_property(connector,
						    BIT(DRM_MODE_COLORIMETRY_BT2020_RGB)))
		drm_connector_attach_colorspace_property(connector);
	ctx->hdr_props = true;
	dev_info(dev->dev,
		 "NT36532 HDR: 418 cd/m2 peak, 0.32 cd/m2 black, PQ + SDR gamma\n");
}

static int nt36532_get_modes(struct drm_panel *panel,
			     struct drm_connector *connector)
{
	struct nt36532 *ctx = to_nt36532(panel);
	const struct panel_info *panel_info = ctx->panel_info;
	struct drm_display_mode *mode;
	unsigned int i;
	int count = 0;

	ctx->connector = connector;

	for (i = 0; i < panel_info->num_modes; i++) {
		mode = drm_mode_duplicate(connector->dev,
					  &panel_info->modes[i].mode);
		if (!mode)
			return -ENOMEM;

		mode->type = DRM_MODE_TYPE_DRIVER;
		if (!i)
			mode->type |= DRM_MODE_TYPE_PREFERRED;

		/*
		 * The stored 144 clock already rounds to 144. Keep the
		 * explicit rate so the mode name does not follow a porch tweak.
		 */
		if (panel_info->modes[i].list_refresh) {
			u16 hz = panel_info->modes[i].list_refresh;

			mode->clock = DIV_ROUND_CLOSEST_ULL((u64)hz * mode->htotal *
							    mode->vtotal, 1000);
		}

		drm_mode_set_name(mode);
		drm_mode_probed_add(connector, mode);
		count++;
	}

	connector->display_info.bpc = ctx->dsc.bits_per_component;
	connector->display_info.width_mm = panel_info->modes[0].mode.width_mm;
	connector->display_info.height_mm = panel_info->modes[0].mode.height_mm;

	lapis_publish_hdr(ctx, connector);

	return count;
}

static int nt36532_find_mode(struct nt36532 *ctx,
			     const struct drm_display_mode *mode)
{
	unsigned int i;

	for (i = 0; i < ctx->panel_info->num_modes; i++) {
		/* Clock is the PHY rate in the table and 144 in the mode list. */
		if (drm_mode_match(mode, &ctx->panel_info->modes[i].mode,
				   DRM_MODE_MATCH_TIMINGS))
			return i;
	}

	return -EINVAL;
}

static unsigned int nt36532_get_current_mode(struct nt36532 *ctx)
{
	struct drm_crtc_state *crtc_state;
	int mode;

	if (!ctx->connector || !ctx->connector->state ||
	    !ctx->connector->state->crtc)
		return 0;

	crtc_state = ctx->connector->state->crtc->state;
	mode = nt36532_find_mode(ctx, &crtc_state->adjusted_mode);

	return mode < 0 ? 0 : mode;
}

static bool nt36532_mode_switch_is_seamless(
		struct drm_panel *panel,
		const struct drm_display_mode *old_mode,
		const struct drm_display_mode *new_mode)
{
	struct nt36532 *ctx = to_nt36532(panel);
	int old_index, new_index;

	old_index = nt36532_find_mode(ctx, old_mode);
	new_index = nt36532_find_mode(ctx, new_mode);
	if (old_index < 0 || new_index < 0 || old_index == new_index)
		return false;

	/*
	 * Same DSI bit clock is a porch change the host can do without a
	 * PLL relock. 120 and 144 Hz do not share a DRM clock: that switch
	 * is a full panel init, not a command written into the old porch.
	 */
	return old_mode->clock == new_mode->clock;
}

static bool nt36532_mode_allows_pen(const struct nt36532_panel_mode *mode)
{
	/* 0x91 is the 120/60/30 Hz page. 144/90 use 0x80 and need the
	 * pen gate (page 0x27 register 0x78 = 0x80) instead.
	 */
	return mode->refresh_b2 == 0x91;
}

static int nt36532_pen_rate_index(struct nt36532 *ctx)
{
	const struct panel_info *info = ctx->panel_info;
	int best = -1;
	unsigned int best_hz = 0;
	unsigned int i;

	for (i = 0; i < info->num_modes; i++) {
		unsigned int hz;

		if (!nt36532_mode_allows_pen(&info->modes[i]))
			continue;
		hz = drm_mode_vrefresh(&info->modes[i].mode);
		if (hz >= best_hz) {
			best = i;
			best_hz = hz;
		}
	}

	return best;
}

static void nt36532_write_dsc(struct nt36532 *ctx,
			     struct mipi_dsi_multi_context *dsi_ctx)
{
	struct drm_dsc_picture_parameter_set pps;

	mipi_dsi_dcs_write_var_seq_multi(dsi_ctx, 0x90, ctx->panel_info->dsc_ctrl);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x91,
				     0xab, 0x28, 0x00, 0x14, 0xf2, 0x00, 0x02,
				     0xce, 0x01, 0xb0, 0x00, 0x0a, 0x06, 0x51,
				     0x03, 0xc0);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x92, 0x11, 0x00);
	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);
	mipi_dsi_picture_parameter_set_multi(dsi_ctx, &pps);
	mipi_dsi_compression_mode_ext_multi(dsi_ctx, true,
					    MIPI_DSI_COMPRESSION_DSC, 0);
	/*
	 * Stock pen-enable-touch. The 144 Hz page leaves the touch block
	 * returning 0xfd until page 0x27 register 0x78 is 0x80. 0x00 is the
	 * off command and drops the digitizer.
	 */
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0x27);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x78, 0x80);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0x10);
}

/*
 * Stock pen-enable-touch. Sleep-out and display-on clear the gate written
 * during DSC setup, so this runs once the panel is on. 0x00 is the off
 * value and is not part of this command. fb is the BOE blob; Tianma omits it.
 */
static void nt36532_pen_enable_touch(struct mipi_dsi_multi_context *dsi_ctx,
				     bool fb)
{
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0x10);
	if (fb)
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0xaa);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf1, 0x55);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf2, 0x99);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0x27);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0x78, 0x80);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0x10);
	if (fb) {
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xff, 0x10);
		mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xfb, 0x01);
	}
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf0, 0x55);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf1, 0xaa);
	mipi_dsi_dcs_write_seq_multi(dsi_ctx, 0xf2, 0x66);
}

static int nt36532_write_refresh(struct nt36532 *ctx, int old_index,
				 int new_index)
{
	struct mipi_dsi_device *dsi = to_primary_dsi(ctx);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };
	const struct nt36532_panel_mode *mode;
	bool same_page;

	if (new_index < 0 || new_index >= ctx->panel_info->num_modes)
		return -EINVAL;

	mode = &ctx->panel_info->modes[new_index];
	same_page = old_index >= 0 &&
		    ctx->panel_info->modes[old_index].refresh_b2 == mode->refresh_b2;

	if (ctx->panel_info->lock_cmd_page) {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x10);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xaa);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf1, 0x55);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x99);
	}

	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, 0xb2, mode->refresh_b2);
	/*
	 * VFP switches stay on one page and the panel wants the gap before
	 * 0xb3. An HFP page change must not sit on the previous porch, so
	 * 0xb3 follows immediately and the host latches the new porch after.
	 */
	if (same_page)
		mipi_dsi_msleep(&dsi_ctx, 64);
	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, 0xb3, mode->refresh_b3);

	/*
	 * 144/90 leave the touch block idle until 0x78 is 0x80. Do not send
	 * that, or a new PPS, while selecting the 120 page: the pen switch
	 * is live video and the extra commands blank the panel. 0x00 is the
	 * touch-off value and must not be sent.
	 */
	if (ctx->panel_info->dsc_ctrl && !nt36532_mode_allows_pen(mode)) {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x27);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x78, 0x80);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x10);
	}

	if (ctx->panel_info->lock_cmd_page) {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x55);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf1, 0xaa);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x66);
	}

	if (!dsi_ctx.accum_err)
		ctx->programmed_index = new_index;

	return dsi_ctx.accum_err;
}

static bool nt36532_hw_needs_update(struct nt36532 *ctx, struct drm_crtc *crtc)
{
	bool present = READ_ONCE(ctx->pen_present);
	int user_index = nt36532_find_mode(ctx, &crtc->state->mode);
	int hw_index = nt36532_find_mode(ctx, &crtc->state->adjusted_mode);
	int pen_index = nt36532_pen_rate_index(ctx);

	if (user_index < 0 || hw_index < 0 || pen_index < 0)
		return false;

	if (present &&
	    !nt36532_mode_allows_pen(&ctx->panel_info->modes[user_index]))
		return hw_index != pen_index;

	if (!present)
		return hw_index != user_index;

	return false;
}

static int nt36532_kick_modeset(struct nt36532 *ctx)
{
	struct drm_device *dev;
	struct drm_modeset_acquire_ctx acquire;
	struct drm_atomic_commit *state;
	struct drm_crtc *crtc;
	struct drm_crtc_state *crtc_state;
	bool present;
	int ret = 0;

	if (!ctx->connector)
		return 0;

	dev = ctx->connector->dev;
	present = READ_ONCE(ctx->pen_present);
	drm_modeset_acquire_init(&acquire, 0);

	state = drm_atomic_commit_alloc(dev);
	if (!state) {
		ret = -ENOMEM;
		goto out_drop;
	}

retry:
	state->acquire_ctx = &acquire;

	ret = drm_modeset_lock(&dev->mode_config.connection_mutex, &acquire);
	if (ret)
		goto out;

	crtc = ctx->connector->state ? ctx->connector->state->crtc : NULL;
	if (!crtc)
		goto out;

	crtc_state = drm_atomic_get_crtc_state(state, crtc);
	if (IS_ERR(crtc_state)) {
		ret = PTR_ERR(crtc_state);
		goto out;
	}

	if (!crtc_state->active || !nt36532_hw_needs_update(ctx, crtc))
		goto out;

	crtc_state->mode_changed = true;
	ret = drm_atomic_commit(state);
	if (!ret)
		dev_info(&ctx->dsi[0]->dev, "pen %s, link timing %s\n",
			 present ? "near" : "away",
			 present ? "120 Hz" : "restored");

out:
	if (ret == -EDEADLK) {
		drm_atomic_commit_clear(state);
		ret = drm_modeset_backoff(&acquire);
		if (!ret)
			goto retry;
	}

	drm_atomic_commit_put(state);

out_drop:
	drm_modeset_drop_locks(&acquire);
	drm_modeset_acquire_fini(&acquire);
	return ret;
}

static void nt36532_pen_work(struct work_struct *work)
{
	struct nt36532 *ctx = container_of(work, struct nt36532, pen_work.work);
	int ret;

	ret = nt36532_kick_modeset(ctx);
	if (ret)
		dev_err(&ctx->dsi[0]->dev, "pen timing update failed: %d\n", ret);
}

static int nt36532_mode_switch(struct drm_panel *panel,
			       const struct drm_display_mode *old_mode,
			       const struct drm_display_mode *new_mode)
{
	struct nt36532 *ctx = to_nt36532(panel);
	int old_index, new_index;

	old_index = nt36532_find_mode(ctx, old_mode);
	new_index = nt36532_find_mode(ctx, new_mode);
	if (old_index < 0 || new_index < 0)
		return -EINVAL;
	if (old_index == new_index)
		return 0;

	if (nt36532_write_refresh(ctx, old_index, new_index)) {
		ctx->force_reset = true;
		return -EIO;
	}

	return 0;
}

static const struct drm_panel_funcs nt36532_panel_funcs = {
	.prepare = nt36532_prepare,
	.enable = nt36532_enable,
	.disable = nt36532_disable,
	.unprepare = nt36532_unprepare,
	.get_modes = nt36532_get_modes,
	.mode_switch_is_seamless = nt36532_mode_switch_is_seamless,
	.mode_switch = nt36532_mode_switch,
};

const struct drm_display_mode *
nt36532_pen_link_mode(struct drm_panel *panel,
		      const struct drm_display_mode *requested)
{
	/* Android keeps the selected refresh rate when the pen is undocked.
	 * The 144 Hz page arms the pen with register 0x78 = 0x80.
	 */
	return NULL;
}

const struct drm_display_mode *
nt36532_link_mode(struct drm_panel *panel,
		  const struct drm_display_mode *requested)
{
	struct nt36532 *ctx;
	int index;

	if (!panel || panel->funcs != &nt36532_panel_funcs || !requested)
		return NULL;

	ctx = to_nt36532(panel);
	index = nt36532_find_mode(ctx, requested);
	if (index < 0)
		return NULL;

	return &ctx->panel_info->modes[index].mode;
}
EXPORT_SYMBOL_GPL(nt36532_link_mode);
EXPORT_SYMBOL_GPL(nt36532_pen_link_mode);

void nt36532_commit_mode(struct drm_panel *panel,
			 const struct drm_display_mode *mode)
{
	struct nt36532 *ctx;
	int index;

	if (!panel || panel->funcs != &nt36532_panel_funcs || !mode)
		return;

	ctx = to_nt36532(panel);
	index = nt36532_find_mode(ctx, mode);
	if (index >= 0)
		ctx->pending_index = index;
}
EXPORT_SYMBOL_GPL(nt36532_commit_mode);

void nt36532_pen_set_present(struct drm_panel *panel, bool present)
{
	/* Undocking the pen must not change the refresh rate. */
}
EXPORT_SYMBOL_GPL(nt36532_pen_set_present);

void nt36532_require_reset(struct drm_panel *panel)
{
	if (!panel || panel->funcs != &nt36532_panel_funcs)
		return;

	to_nt36532(panel)->force_reset = true;
}
EXPORT_SYMBOL_GPL(nt36532_require_reset);

static int csot_init_sequence(struct nt36532 *ctx)
{
	struct mipi_dsi_device *dsi = to_primary_dsi(ctx);
	const struct nt36532_panel_mode *mode;
	struct drm_dsc_picture_parameter_set pps;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };
	unsigned int mode_index;

	mode_index = ctx->pending_index >= 0 ?
		     ctx->pending_index : nt36532_get_current_mode(ctx);
	mode = &ctx->panel_info->modes[mode_index];

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x22);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2d, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x24);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbc,
				     0x00, 0x00, 0x03, 0x22, 0x00, 0x41);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x23);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x00, 0x60);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x07, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x08, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x09, 0x5a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x10, 0x0c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x11, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x12, 0xe1);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x15, 0xa9);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x16, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x0a, 0x8e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x0b, 0x8e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x0c, 0x8e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x0d, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x19, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1a, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1b, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1c, 0x0c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1d, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1e, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1f, 0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x20, 0x1c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x21, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x22, 0x24);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x23, 0x28);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x24, 0x2c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x25, 0x30);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x26, 0x34);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x27, 0x38);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x28, 0x3c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2a, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2b, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x30, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x31, 0xfd);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x32, 0xfc);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x33, 0xfa);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x34, 0xf8);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x35, 0xf6);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x36, 0xf4);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x37, 0xf2);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x38, 0xf0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x39, 0xee);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3a, 0xec);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3b, 0xea);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3d, 0xe9);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3f, 0xe8);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x40, 0xe7);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x41, 0xe6);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x45, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x46, 0xf9);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x47, 0xf6);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x48, 0xf2);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x49, 0xf0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x4a, 0xec);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x4b, 0xe8);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x4c, 0xe4);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x4d, 0xe0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x4e, 0xde);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x4f, 0xd9);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x50, 0xd6);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x51, 0xd4);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x52, 0xc2);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0xd0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x54, 0xcd);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x58, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x59, 0xf6);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5a, 0xf0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5b, 0xeb);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5c, 0xe8);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5d, 0xe5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5e, 0xe3);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5f, 0xe0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0xde);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x61, 0xda);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x62, 0xd7);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x63, 0xd4);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x64, 0xd2);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0xd0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x66, 0xcc);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x67, 0xc8);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x27);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x30, 0xf0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x31, 0x2a, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd0, 0x31);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd1, 0x54);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xde, 0x40);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xdf, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x2a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xc4, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0xf0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfa, 0x05);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x76, 0x16);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x23);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xba, 0xaa, 0x2a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbb, 0xa0, 0x2a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x27);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x01, 0x8c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
				     0x07, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
				     0x2c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb9, 0x00);
	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_POWER_SAVE,
					 ctx->cabc_mode);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb9, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3b,
				     0x03, 0xd2, 0x1a, 0x04, 0x04, 0x00);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x90, 0x03);
	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);
	mipi_dsi_picture_parameter_set_multi(&dsi_ctx, &pps);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x9d, 0x01);

	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, 0xb2, mode->refresh_b2);
	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, 0xb3, mode->refresh_b3);

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 120);

	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_usleep_range(&dsi_ctx, 10000, 10100);

	return dsi_ctx.accum_err;
}

/*
 * Lenovo TB520FU Tianma NT36532 2944x1840 init sequence
 * Decoded byte-for-byte from dtbo_37.dts lines 15015 & 14997-15002.
 */
static int lapis_tianma_init_sequence(struct nt36532 *ctx)
{
	struct mipi_dsi_device *dsi = to_primary_dsi(ctx);
	const struct nt36532_panel_mode *mode;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };
	unsigned int mode_index;

	mode_index = ctx->pending_index >= 0 ?
		     ctx->pending_index : nt36532_get_current_mode(ctx);
	mode = &ctx->panel_info->modes[mode_index];

	/* Unlock extended register pages */
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xaa);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf1, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x99);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x0d, 0x43);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x32, 0x72);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x69, 0xdd);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x23);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xba, 0x1f, 0x97);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbb, 0x1d, 0x97);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb1, 0x1c, 0x97);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xbc, 0x0d, 0x00, 0x00);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x24);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xda, 0x06);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x25);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x0f, 0x20);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x27);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x13, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x7d, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x7e, 0x0a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x7f, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd0, 0x71);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd1, 0x84);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd2, 0x38);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xde, 0x43);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xdf, 0x02);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x2a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xb1, 0x00, 0x01);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x23);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x00, 0x60);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x05, 0x24);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x07, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x08, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x09, 0xc2);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x10, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x11, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x12, 0x41);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x15, 0x64);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x16, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x30, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x31, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x32, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x33, 0xfc);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x34, 0xf9);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x35, 0xf5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x36, 0xf2);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x37, 0xf0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x38, 0xed);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x39, 0xeb);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3a, 0xe8);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3b, 0xe5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3d, 0xe3);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3f, 0xe0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x40, 0xde);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x41, 0xdb);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x58, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x59, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5a, 0xfa);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5b, 0xf7);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5c, 0xf2);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5d, 0xeb);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5e, 0xe3);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5f, 0xd9);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0xd1);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x61, 0xcc);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x62, 0xc7);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x63, 0xbf);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x64, 0xba);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0xb5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x66, 0xb0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x67, 0xab);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x19, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1a, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1b, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1c, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1d, 0x0e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1e, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1f, 0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x20, 0x1e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x21, 0x22);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x22, 0x26);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x23, 0x2a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x24, 0x30);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x25, 0x34);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x26, 0x38);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x27, 0x3c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x28, 0x3f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x29, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2b, 0x28);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3b,
				     0x03, 0xb8, 0x1a, 0x0a, 0x0a, 0x00);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
				     0x07, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
				     0x2c);
	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_POWER_SAVE,
					 ctx->cabc_mode);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x81,
				     0x02, 0x02, 0x22, 0x00, 0x2a, 0x40, 0x2a,
				     0xbe, 0x3a, 0xfc, 0x3a, 0xfa, 0x3a, 0xf8,
				     0x3b, 0x38);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x82,
				     0x3b, 0x78, 0x3b, 0xb6, 0x4b, 0xb6, 0x4b,
				     0xf4, 0x4b, 0xf4, 0x6c, 0x34, 0x84, 0x74);

	/* Rate page first. It reloads the decoder, so DSC follows it. */
	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, 0xb2, mode->refresh_b2);
	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, 0xb3, mode->refresh_b3);
	nt36532_write_dsc(ctx, &dsi_ctx);

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 105);

	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 40);

	if (!nt36532_mode_allows_pen(mode)) {
		nt36532_pen_enable_touch(&dsi_ctx, false);
	} else {
		/* Relock extended register pages */
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x10);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x55);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf1, 0xaa);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x66);
	}

	return dsi_ctx.accum_err;
}

/*
 * Lenovo TB520FU BOE NT36532 2944x1840 second-source init sequence
 * Decoded byte-for-byte from dtbo_37.dts line 15126.
 */
static int lapis_boe_init_sequence(struct nt36532 *ctx)
{
	struct mipi_dsi_device *dsi = to_primary_dsi(ctx);
	const struct nt36532_panel_mode *mode;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };
	unsigned int mode_index;

	mode_index = ctx->pending_index >= 0 ?
		     ctx->pending_index : nt36532_get_current_mode(ctx);
	mode = &ctx->panel_info->modes[mode_index];

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xaa);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf1, 0x55);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x99);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x32, 0x72);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3b,
				     0x03, 0xb8, 0x1a, 0x0a, 0x0a, 0x00);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x27);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd0, 0x71);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd1, 0x84);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xd2, 0x38);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xde, 0x43);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xdf, 0x02);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x25);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x0f, 0x20);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x26);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x13, 0xb5);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x23);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x00, 0x60);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x07, 0x20);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x08, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x09, 0xc2);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x10, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x11, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x12, 0x41);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x15, 0x64);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x16, 0x15);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x30, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x31, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x32, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x33, 0xfc);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x34, 0xf9);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x35, 0xf5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x36, 0xf2);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x37, 0xf0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x38, 0xed);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x39, 0xeb);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3a, 0xe8);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3b, 0xe5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3d, 0xe3);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x3f, 0xe0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x40, 0xde);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x41, 0xdb);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x58, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x59, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5a, 0xfa);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5b, 0xf7);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5c, 0xf2);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5d, 0xeb);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5e, 0xe3);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x5f, 0xd9);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x60, 0xd1);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x61, 0xcc);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x62, 0xc7);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x63, 0xbf);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x64, 0xba);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x65, 0xb5);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x66, 0xb0);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x67, 0xab);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x19, 0x00);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1a, 0x02);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1b, 0x04);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1c, 0x08);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1d, 0x0e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1e, 0x14);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x1f, 0x18);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x20, 0x1e);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x21, 0x22);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x22, 0x26);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x23, 0x2a);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x24, 0x30);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x25, 0x34);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x26, 0x38);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x27, 0x3c);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x28, 0x3f);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x29, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x2b, 0x28);

	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x10);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_SET_DISPLAY_BRIGHTNESS,
				     0x07, 0xff);
	mipi_dsi_dcs_write_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_CONTROL_DISPLAY,
				     0x2c);
	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, MIPI_DCS_WRITE_POWER_SAVE,
					 ctx->cabc_mode);

	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, 0xb2, mode->refresh_b2);
	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, 0xb3, mode->refresh_b3);
	nt36532_write_dsc(ctx, &dsi_ctx);

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 105);

	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 40);

	if (!nt36532_mode_allows_pen(mode)) {
		nt36532_pen_enable_touch(&dsi_ctx, true);
	} else {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x10);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x55);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf1, 0xaa);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x66);
	}

	return dsi_ctx.accum_err;
}

#define CSOT_DISPLAY_MODE(_clock, _hfront, _hback, _vfront, _b2, _b3) \
	{ \
		.mode = { \
			.clock = (_clock), \
			.hdisplay = 1500 * 2, \
			.hsync_start = (1500 + (_hfront)) * 2, \
			.hsync_end = (1500 + (_hfront) + 20) * 2, \
			.htotal = (1500 + (_hfront) + 20 + (_hback)) * 2, \
			.vdisplay = 2120, \
			.vsync_start = 2120 + (_vfront), \
			.vsync_end = 2120 + (_vfront) + 2, \
			.vtotal = 2120 + (_vfront) + 2 + 208, \
			.width_mm = 250, \
			.height_mm = 177, \
		}, \
		.refresh_b2 = (_b2), \
		.refresh_b3 = (_b3), \
	}

#define LAPIS_DISPLAY_MODE(_clock, _hfront, _vfront, _b2, _b3) \
	LAPIS_DISPLAY_MODE_HZ(_clock, _hfront, _vfront, _b2, _b3, 0)

#define LAPIS_DISPLAY_MODE_HZ(_clock, _hfront, _vfront, _b2, _b3, _hz) \
	{ \
		.mode = { \
			.clock = (_clock), \
			.hdisplay = 1472 * 2, \
			.hsync_start = (1472 + (_hfront)) * 2, \
			.hsync_end = (1472 + (_hfront) + 16) * 2, \
			.htotal = (1472 + (_hfront) + 16 + 64) * 2, \
			.vdisplay = 1840, \
			.vsync_start = 1840 + (_vfront), \
			.vsync_end = 1840 + (_vfront) + 2, \
			.vtotal = 1840 + (_vfront) + 2 + 182, \
			.width_mm = 274, \
			.height_mm = 171, \
		}, \
		.refresh_b2 = (_b2), \
		.refresh_b3 = (_b3), \
		.list_refresh = (_hz), \
	}

static const struct nt36532_panel_mode csot_modes[] = {
	CSOT_DISPLAY_MODE(CSOT_BASE_CLOCK_KHZ, 118, 100, 26, 0x91, 0x40),
	CSOT_DISPLAY_MODE(CSOT_BASE_CLOCK_KHZ, 118, 100, 811, 0x00, 0x80),
	CSOT_DISPLAY_MODE(CSOT_BASE_CLOCK_KHZ, 118, 100, 2382, 0x91, 0x40),
	CSOT_DISPLAY_MODE(CSOT_BASE_CLOCK_KHZ, 118, 100, 3324, 0x00, 0x80),
	CSOT_DISPLAY_MODE(CSOT_BASE_CLOCK_KHZ, 118, 100, 3560, 0x00, 0x80),
	CSOT_DISPLAY_MODE(CSOT_BASE_CLOCK_KHZ, 118, 100, 7094, 0x91, 0x40),
};

/*
 * 120 Hz is first and preferred. 144/90 Hz use the short HFP and the DRM
 * clock whose compressed pclk matches 120 Hz, so the PLL does not move.
 * 60/30 Hz only stretch VFP and stay on LAPIS_CLOCK_KHZ.
 */
static const struct nt36532_panel_mode lapis_modes[] = {
	/* 120 Hz */
	LAPIS_DISPLAY_MODE(LAPIS_CLOCK_KHZ, 139, 26, 0x91, 0x40),
	/* 144 Hz panel page. Same bit clock as 120 Hz, shorter line. */
	LAPIS_DISPLAY_MODE_HZ(LAPIS_CLOCK_144_KHZ, 37, 26, 0x80, 0x00, 144),
	/* 90 Hz panel mode. Same bit clock, short HFP, long VFP. */
	LAPIS_DISPLAY_MODE(LAPIS_CLOCK_144_KHZ, 37, 1256, 0x80, 0x00),
	/* 60 Hz */
	LAPIS_DISPLAY_MODE(LAPIS_CLOCK_KHZ, 139, 2076, 0x91, 0x40),
	/* 30 Hz */
	LAPIS_DISPLAY_MODE(LAPIS_CLOCK_KHZ, 139, 6176, 0x91, 0x40),
};

static const struct drm_dsc_config csot_dsc_cfg = {
	.dsc_version_major = 1,
	.dsc_version_minor = 2,
	.slice_height = 20,
	.slice_width = 750,
	.slice_count = 2,
	.bits_per_component = 8,
	.bits_per_pixel = 8 << 4,
	.block_pred_enable = true,
	.pic_width = 3000,
	.pic_height = 2120,
};

static const struct drm_dsc_config lapis_dsc_cfg = {
	.dsc_version_major = 1,
	.dsc_version_minor = 1,
	.slice_height = 20,
	.slice_width = 736,
	.slice_count = 2,
	.bits_per_component = 10,
	.bits_per_pixel = 8 << 4,
	.block_pred_enable = true,
	/*
	 * Stock panel 0x91 blob matches first_line_bpg_offset=15
	 * (nfl=0x0651, init_dec=0x02ce, scale_inc=0x01b0, slice_bpg=0x03c0).
	 * Stock declares mdss-dsc-scr-version = 1, see MIPI_DSI_MODE_DSC_1_1_SCR.
	 */
	.first_line_bpg_offset = 15,
	/* 1472 x 2 DSI links by 1840 (LAPIS_DISPLAY_MODE). */
	.pic_width = 2944,
	.pic_height = 1840,
};

static const struct panel_info *nt36532_lapis_from_id_gpio(struct device *dev);

static int nt36532_probe(struct mipi_dsi_device *dsi)
{
	struct mipi_dsi_device_info dsi_info = {"nt36532-secondary", 0, NULL};
	const struct panel_info *panel_info;
	struct mipi_dsi_host *dsi1_host;
	struct device *dev = &dsi->dev;
	struct device_node *dsi1;
	struct nt36532 *ctx;
	int num_dsi = 1;
	int ret, i;

	ctx = devm_drm_panel_alloc(dev, struct nt36532, panel,
				   &nt36532_panel_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);
	ctx->programmed_index = -1;
	ctx->pending_index = -1;

	mutex_init(&ctx->lock);
	ctx->cabc_mode = 1;

	ctx->panel_info = of_device_get_match_data(dev);
	if (!ctx->panel_info)
		return -ENODEV;

	/*
	 * Stock lapis reads TLMM GPIO 125 (DISP_ID_DET): high is Tianma,
	 * low is the BOE second source. Explicit tianma/boe compatibles
	 * stay as a force-select.
	 */
	if (of_device_is_compatible(dev->of_node, "lenovo,tb520fu-nt36532")) {
		const struct panel_info *selected;

		selected = nt36532_lapis_from_id_gpio(dev);
		if (IS_ERR(selected))
			return PTR_ERR(selected);
		ctx->panel_info = selected;
	}

	panel_info = ctx->panel_info;

	ret = devm_regulator_bulk_get_const(&dsi->dev,
					    panel_info->num_supplies,
					    panel_info->supplies,
					    &ctx->supplies);
	if (ret < 0)
		return ret;

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "Failed to get reset-gpios\n");

	ctx->dsc = *panel_info->dsc_cfg;

	if (panel_info->is_dual_dsi) {
		num_dsi = 2;
		dsi1 = of_graph_get_remote_node(dsi->dev.of_node, 1, -1);
		if (!dsi1) {
			dev_err(dev, "cannot get secondary DSI node.\n");
			return -ENODEV;
		}

		dsi1_host = of_find_mipi_dsi_host_by_node(dsi1);
		of_node_put(dsi1);
		if (!dsi1_host)
			return dev_err_probe(dev, -EPROBE_DEFER,
					     "cannot get secondary DSI host\n");

		ctx->dsi[1] = devm_mipi_dsi_device_register_full(dev, dsi1_host,
								 &dsi_info);
		if (IS_ERR(ctx->dsi[1])) {
			dev_err(dev, "cannot get secondary DSI device\n");
			return PTR_ERR(ctx->dsi[1]);
		}

		mipi_dsi_set_drvdata(ctx->dsi[1], ctx);
	}

	ctx->dsi[0] = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	ctx->panel.prepare_prev_first = true;

	ctx->backlight = devm_of_find_backlight(dev);
	if (IS_ERR(ctx->backlight))
		return dev_err_probe(dev, PTR_ERR(ctx->backlight),
				     "Failed to get backlight\n");

	ret = backlight_disable(ctx->backlight);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to disable backlight\n");

	if (panel_info->lock_cmd_page && ctx->backlight) {
		ret = device_create_file(&ctx->backlight->dev, &dev_attr_cabc_mode);
		if (ret)
			return dev_err_probe(dev, ret, "cabc_mode\n");
		nt36532_cabc_ctx = ctx;
		ret = devm_add_action_or_reset(dev, nt36532_cabc_remove, ctx);
		if (ret)
			return ret;
	}

	ret = devm_work_autocancel(dev, &ctx->backlight_work,
				  nt36532_backlight_work);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(dev, &ctx->pen_work, nt36532_pen_work);
	if (ret)
		return ret;

	ret = devm_drm_panel_add(dev, &ctx->panel);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to add panel\n");

	for (i = 0; i < num_dsi; i++) {
		ctx->dsi[i]->lanes = panel_info->lanes;
		ctx->dsi[i]->format = panel_info->format;
		ctx->dsi[i]->mode_flags = panel_info->mode_flags;
		ctx->dsi[i]->dsc = &ctx->dsc;
		ret = devm_mipi_dsi_attach(dev, ctx->dsi[i]);
		if (ret < 0) {
			return dev_err_probe(dev, ret,
					     "Failed to attach to DSI host\n");
		}
	}

	return 0;
}

static void nt36532_remove(struct mipi_dsi_device *dsi)
{
	struct nt36532 *ctx = mipi_dsi_get_drvdata(dsi);

	drm_panel_disable(&ctx->panel);
	drm_panel_unprepare(&ctx->panel);
}

static const struct panel_info csot_panel_info = {
	.lanes = 4,
	.format = MIPI_DSI_FMT_RGB888,
	.mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_CLOCK_NON_CONTINUOUS |
		      MIPI_DSI_MODE_LPM | MIPI_DSI_MODE_DSC_ALL_SLICES_IN_PKT,
	.supplies = csot_supplies,
	.num_supplies = ARRAY_SIZE(csot_supplies),
	.modes = csot_modes,
	.num_modes = ARRAY_SIZE(csot_modes),
	.dsc_cfg = &csot_dsc_cfg,
	.reset = csot_reset,
	.init_sequence = csot_init_sequence,
	.is_dual_dsi = true,
	.lock_cmd_page = false,
};

static const struct panel_info lapis_tianma_panel_info = {
	.lanes = 4,
	/* Stock qcom,mdss-dsi-bpp = 0x1e (30-bit / RGB101010). */
	.format = MIPI_DSI_FMT_RGB101010,
	.mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_BURST |
		      MIPI_DSI_CLOCK_NON_CONTINUOUS | MIPI_DSI_MODE_LPM |
		      MIPI_DSI_MODE_DSC_ALL_SLICES_IN_PKT |
		      MIPI_DSI_MODE_DSC_1_1_SCR,
	.supplies = lapis_supplies,
	.num_supplies = ARRAY_SIZE(lapis_supplies),
	.modes = lapis_modes,
	.num_modes = ARRAY_SIZE(lapis_modes),
	.dsc_cfg = &lapis_dsc_cfg,
	.reset = lapis_reset,
	.init_sequence = lapis_tianma_init_sequence,
	.is_dual_dsi = true,
	.lock_cmd_page = true,
	.dsc_ctrl = 0x83,
};

static const struct panel_info lapis_boe_panel_info = {
	.lanes = 4,
	/* Same 10-bit DSC path as Tianma; stock BOE uses bpp 0x1e. */
	.format = MIPI_DSI_FMT_RGB101010,
	.mode_flags = MIPI_DSI_MODE_VIDEO | MIPI_DSI_MODE_VIDEO_BURST |
		      MIPI_DSI_CLOCK_NON_CONTINUOUS | MIPI_DSI_MODE_LPM |
		      MIPI_DSI_MODE_DSC_ALL_SLICES_IN_PKT |
		      MIPI_DSI_MODE_DSC_1_1_SCR,
	.supplies = lapis_supplies,
	.num_supplies = ARRAY_SIZE(lapis_supplies),
	.modes = lapis_modes,
	.num_modes = ARRAY_SIZE(lapis_modes),
	.dsc_cfg = &lapis_dsc_cfg,
	.reset = lapis_reset,
	.init_sequence = lapis_boe_init_sequence,
	.is_dual_dsi = true,
	.lock_cmd_page = true,
	.dsc_ctrl = 0x03,
};

static const struct panel_info *nt36532_lapis_from_id_gpio(struct device *dev)
{
	struct gpio_desc *id;
	int val;

	id = gpiod_get_optional(dev, "id", GPIOD_IN);
	if (!id)
		return &lapis_tianma_panel_info;
	if (IS_ERR(id)) {
		if (PTR_ERR(id) == -EBUSY)
			return ERR_PTR(-EPROBE_DEFER);
		return ERR_CAST(id);
	}

	val = gpiod_get_value_cansleep(id);
	gpiod_put(id);
	if (val < 0)
		return ERR_PTR(val);

	dev_info(dev, "DISP_ID_DET=%d (%s NT36532)\n",
		 val, val ? "Tianma" : "BOE");
	return val ? &lapis_tianma_panel_info : &lapis_boe_panel_info;
}

static const struct of_device_id nt36532_of_match[] = {
	{ .compatible = "csot,ppc100hb1-1", .data = &csot_panel_info },
	{ .compatible = "lenovo,tb520fu-nt36532", .data = &lapis_tianma_panel_info },
	{ .compatible = "lenovo,tb520fu-tianma-nt36532", .data = &lapis_tianma_panel_info },
	{ .compatible = "lenovo,tb520fu-boe-nt36532", .data = &lapis_boe_panel_info },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, nt36532_of_match);

static struct mipi_dsi_driver nt36532_driver = {
	.probe = nt36532_probe,
	.remove = nt36532_remove,
	.driver = {
		.name = "panel-novatek-nt36532",
		.of_match_table = nt36532_of_match,
	},
};
module_mipi_dsi_driver(nt36532_driver);

MODULE_AUTHOR("Junjie Cao <junjie.cao@linux.dev>");
MODULE_DESCRIPTION("DRM driver for Novatek NT36532 based MIPI DSI panels");
MODULE_LICENSE("GPL");
