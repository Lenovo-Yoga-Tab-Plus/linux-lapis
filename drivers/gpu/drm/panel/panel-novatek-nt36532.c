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
#include <linux/kernel.h>
#include <linux/ktz8866.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/timekeeping.h>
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
	bool avr_fault;
	bool avr_fault_reported;
	u8 avr_retries;
	struct mipi_dsi_device *dsi[2];
	const struct panel_info *panel_info;
	struct drm_dsc_config dsc;
	struct gpio_desc *reset_gpio;
	struct regulator_bulk_data *supplies;
	struct mutex lock;
	bool prepared;
	bool touch_wake_power;
	bool enabled;
	/* Mode last programmed into the DDIC. -1 until the first init. */
	int programmed_index;
	/* Mode chosen by a non-test atomic check. Fallback for cold init. */
	int pending_index;
	int post_kickoff_mode_plus_one;
	/* After DFPS flush: wait one vblank then send pen-enable-touch (78=80). */
	bool post_kickoff_enable_touch;
	/*
	 * Android LAPIS VRR: stage1 is sent at kickoff (after wait-active),
	 * not in mode_set. 2 = to-144 pen-disable. To-120 sends no stage 1.
	 */
	u8 pre_kickoff_stage1;
	/* A failed seamless switch must power the panel off on the next cycle. */
	bool force_reset;
	/* DCS 0x55. Stock boot value is UI (1). */
	u8 cabc_mode;
	bool hdr_props;
	/* Last value this driver sent to page 0x27 register 0x78. 0 means clear. */
	u8 gate_believed;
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
	bool stage_120_after_kickoff;
	/* Page-0x10 register 0x90. Non-zero on lapis; the 144 page reloads DSC. */
	u8 dsc_ctrl;
	/* Stock DFPS tables. NULL on panels that do not switch 144 <-> 120. */
	const u8 (*to_120)[2];
	unsigned int to_120_len;
	const u8 (*to_144)[2];
	unsigned int to_144_len;
	const u8 (*enable_touch)[2];
	unsigned int enable_touch_len;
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

static void nt36532_trace_ctx(struct nt36532 *ctx, const char *step)
{
	if (!ctx || !ctx->dsi[0] || !step)
		return;

	dev_dbg(&ctx->dsi[0]->dev,
		"lapis-sw: %lld %s prog=%d pend=%d gate=0x%02x\n",
		ktime_to_ms(ktime_get_boottime()), step,
		ctx->programmed_index, ctx->pending_index,
		ctx->gate_believed);
}

static const struct drm_panel_funcs nt36532_panel_funcs;

static void nt36532_clear_staged(struct nt36532 *ctx)
{
	ctx->pre_kickoff_stage1 = 0;
	ctx->post_kickoff_enable_touch = false;
	ctx->post_kickoff_mode_plus_one = 0;
}

static int nt36532_target_index(struct nt36532 *ctx);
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
	unsigned long saved_flags = dsi->mode_flags;
	u8 mode = ctx->cabc_mode;

	/*
	 * Stock qcom,mdss-dsi-cabc-mode-*-commands.
	 * 0 off, 1 UI, 2 still, 3 moving. The page stays 0x10.
	 * Live video takes these in HS. LP over a scanning link stalls.
	 */
	if (ctx->enabled)
		dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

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

	dsi->mode_flags = saved_flags;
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

static void nt36532_power_off(struct nt36532 *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	regulator_bulk_disable(ctx->panel_info->num_supplies, ctx->supplies);
	/* ENN, 5 ms, ENP, 5 ms, after reset is asserted and the rails are off. */
	ktz8866_bias_disable();
}

/* The panel follower lock serializes requests with prepare and unprepare.
 * The digitizer shares the Lapis panel's rails and loses firmware on reset.
 */
bool nt36532_touch_wake_power(struct drm_panel *panel, bool hold)
{
	struct nt36532 *ctx;
	bool prepared, force_reset;

	if (!panel || panel->funcs != &nt36532_panel_funcs)
		return false;

	lockdep_assert_held(&panel->follower_lock);
	ctx = to_nt36532(panel);
	if (ctx->panel_info->supplies != lapis_supplies)
		return false;

	mutex_lock(&ctx->lock);
	prepared = ctx->prepared;
	force_reset = ctx->force_reset;
	mutex_unlock(&ctx->lock);

	if (hold && (!prepared || force_reset))
		return false;
	if (!hold && ctx->touch_wake_power && !prepared)
		nt36532_power_off(ctx);
	ctx->touch_wake_power = hold;
	return true;
}
EXPORT_SYMBOL_GPL(nt36532_touch_wake_power);

static int nt36532_prepare(struct drm_panel *panel)
{
	struct nt36532 *ctx = to_nt36532(panel);
	unsigned int nsupplies = ctx->panel_info->num_supplies;
	int ret;

	mutex_lock(&ctx->lock);
	ctx->force_reset = false;
	mutex_unlock(&ctx->lock);
	/* Reuse the existing regulator votes exactly once. */
	if (ctx->touch_wake_power) {
		ctx->touch_wake_power = false;
		goto powered;
	}

	/*
	 * Probe leaves reset released, and the first init (the boot
	 * greeter) powers the rails in that state, then pulses reset.
	 * Unprepare holds reset asserted across the power cut. Raising
	 * the rails while it is still asserted does not match boot, and
	 * the 120 Hz init that follows leaves the glass dark. Release it
	 * before the rails come back so the pulse below is the one the
	 * panel sees.
	 */
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);

	ret = regulator_bulk_enable(nsupplies, ctx->supplies);
	if (ret < 0)
		return ret;

	/*
	 * ENP, 5 ms, ENN, after VDDIO/VDD/VCI and before the reset pulse.
	 * bias_disable() also drops HWEN. The chip NACKs until this raises
	 * it, so the backlight write cannot come first or prepare aborts
	 * and resume leaves the glass dark.
	 */
	ktz8866_bias_enable();

powered:
	ret = backlight_disable(ctx->backlight);
	if (ret) {
		nt36532_power_off(ctx);
		return ret;
	}

	ctx->panel_info->reset(ctx);

	mutex_lock(&ctx->lock);
	ret = ctx->panel_info->init_sequence(ctx);
	if (!ret) {
		u8 power = 0;
		int read = mipi_dsi_dcs_read(to_primary_dsi(ctx),
					     MIPI_DCS_GET_POWER_MODE,
					     &power, 1);
		char step[40];

		ctx->prepared = true;
		/* Unprepare can cancel the watchdog's pending modeset. Reconcile
		 * the fault after the enabling commit releases the modeset locks.
		 */
		if (READ_ONCE(ctx->avr_fault)) {
			ctx->avr_retries = 0;
			mod_delayed_work(system_wq, &ctx->pen_work, 0);
		}
		ctx->programmed_index = nt36532_target_index(ctx);
		snprintf(step, sizeof(step), "power mode 0x%02x ret=%d",
			 power, read);
		nt36532_trace_ctx(ctx, step);
	}
	mutex_unlock(&ctx->lock);
	if (ret < 0) {
		nt36532_power_off(ctx);
		return ret;
	}

	return 0;
}

static void nt36532_backlight_work(struct work_struct *work)
{
	struct nt36532 *ctx = container_of(work, struct nt36532, backlight_work);
	struct drm_crtc *crtc = ctx->backlight_crtc;
	struct device *dev = &ctx->dsi[0]->dev;
	bool lapis = ctx->panel_info->supplies == lapis_supplies;
	u64 first_vblank;
	long completed;
	int ret;

	if (!READ_ONCE(ctx->backlight_pending))
		return;

	ret = drm_crtc_vblank_get(crtc);
	if (!ret) {
		first_vblank = drm_crtc_vblank_count(crtc);
		completed = wait_event_timeout(*drm_crtc_vblank_waitqueue(crtc),
				!READ_ONCE(ctx->backlight_pending) ||
				drm_crtc_vblank_count(crtc) - first_vblank >= 2,
				msecs_to_jiffies(250));
		drm_crtc_vblank_put(crtc);
		if (!completed)
			ret = -ETIMEDOUT;
	} else if (lapis) {
		/* Give scanout the same settling time if vblank is unavailable. */
		msleep(250);
	}

	/*
	 * On Lapis, resume can leave the CRTC scanning without two reported
	 * vblanks. Init has already sent sleep-out and display-on. Do not
	 * leave the backlight blanked for the rest of this enable cycle.
	 * Disable clears pending and drains this worker before panel power-off.
	 */
	if (!READ_ONCE(ctx->backlight_pending))
		return;
	if (ret && !lapis)
		goto error;
	if (ret)
		dev_dbg_ratelimited(dev, "Vblank wait failed (%d), using settled panel\n", ret);

	ret = backlight_enable(ctx->backlight);
	if (lapis && ret == -ETIMEDOUT) {
		msleep(50);
		if (!READ_ONCE(ctx->backlight_pending))
			return;
		ret = backlight_enable(ctx->backlight);
	}
	if (!ret) {
		WRITE_ONCE(ctx->backlight_pending, false);
		return;
	}

	backlight_disable(ctx->backlight);
error:
	WRITE_ONCE(ctx->backlight_pending, false);
	dev_err(dev, "Backlight enable failed: %d\n", ret);
}

static int nt36532_enable(struct drm_panel *panel)
{
	struct nt36532 *ctx = to_nt36532(panel);
	int staged_mode = 0;

	nt36532_trace_ctx(ctx, "enable");
	if (!ctx->backlight) {
		mutex_lock(&ctx->lock);
		ctx->enabled = true;
		mutex_unlock(&ctx->lock);
		return 0;
	}
	if (!ctx->connector || !ctx->connector->state ||
	    !ctx->connector->state->crtc)
		return -ENODEV;

	mutex_lock(&ctx->lock);
	ctx->enabled = true;
	staged_mode = ctx->post_kickoff_mode_plus_one;
	mutex_unlock(&ctx->lock);

	ctx->backlight_crtc = ctx->connector->state->crtc;
	WRITE_ONCE(ctx->backlight_pending, true);
	if (!staged_mode)
		schedule_work(&ctx->backlight_work);

	return 0;
}

static int nt36532_off(struct nt36532 *ctx)
{
	struct mipi_dsi_device *dsi = to_primary_dsi(ctx);
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };
	unsigned long saved_flags = dsi->mode_flags;

	/* HS while the video engine is still scanning. */
	dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	if (ctx->panel_info->lock_cmd_page) {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x10);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xaa);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf1, 0x55);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x99);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x53, 0x28);
	}

	mipi_dsi_dcs_set_display_off_multi(&dsi_ctx);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 100);

	if (ctx->panel_info->lock_cmd_page) {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x10);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xfb, 0x01);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x55);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf1, 0xaa);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x66);
	}

	dsi->mode_flags = saved_flags;
	return dsi_ctx.accum_err;
}

static int nt36532_disable(struct drm_panel *panel)
{
	struct nt36532 *ctx = to_nt36532(panel);
	int ret;

	WRITE_ONCE(ctx->backlight_pending, false);
	if (ctx->backlight_crtc)
		wake_up_all(drm_crtc_vblank_waitqueue(ctx->backlight_crtc));
	cancel_work_sync(&ctx->backlight_work);

	ret = backlight_disable(ctx->backlight);
	if (ret)
		dev_err(&ctx->dsi[0]->dev, "Failed to disable backlight: %d\n", ret);

	mutex_lock(&ctx->lock);
	ctx->enabled = false;
	nt36532_clear_staged(ctx);
	if (ctx->prepared)
		ret = nt36532_off(ctx);
	else
		ret = 0;
	mutex_unlock(&ctx->lock);
	if (ret < 0)
		dev_err(&ctx->dsi[0]->dev, "Failed to turn panel off: %d\n", ret);

	return 0;
}

static int nt36532_unprepare(struct drm_panel *panel)
{
	struct nt36532 *ctx = to_nt36532(panel);

	/*
	 * pen_work takes the modeset locks this unprepare already holds,
	 * so cancel without waiting. The work bails out once prepared is clear.
	 */
	mutex_lock(&ctx->lock);
	ctx->prepared = false;
	ctx->enabled = false;
	ctx->force_reset = false;
	WRITE_ONCE(ctx->pen_present, false);
	mutex_unlock(&ctx->lock);
	cancel_delayed_work(&ctx->pen_work);

	if (!ctx->touch_wake_power)
		nt36532_power_off(ctx);

	return 0;
}


/*
 * Stock ZUI marks both the Tianma and BOE NT36532 nodes HDR-capable, and the
 * factory Lenovo QDCM HDR calibration (PostBlendHdrBlob + PostBlendGamut)
 * measures a native DCI-P3, gamma-2.2 panel with 678.3 cd/m2 peak luminance
 * and 400 cd/m2 SDR full-frame luminance. There is no panel DCS "enter HDR"
 * command; the link stays 10-bit DSC and DPU DSPP PCC + GC convert BT.2020
 * ST 2084 PQ into DCI-P3 gamma 2.2.
 *
 * CTA-861-G HDR static metadata coded values:
 *   max luminance:     120 -> 50 * 2^(120/32) = 672.7 cd/m2
 *   max frame-average:  96 -> 50 * 2^(96/32)  = 400.0 cd/m2
 *   min luminance:       7 -> 672.7 * ((7/255)^2) / 100 = 0.0051 cd/m2
 * Using the standard 0.005 cd/m2 HDR10 mastering floor (rather than the LCD's
 * 0.32-0.57 cd/m2 backlight bleed, which is already physical at pixel code 0)
 * keeps Mutter from lifting black pixels to a milky gray haze.
 */
static void lapis_edid_checksum(u8 *block)
{
	u8 sum = 0;
	int i;

	for (i = 0; i < EDID_LENGTH - 1; i++)
		sum += block[i];
	block[EDID_LENGTH - 1] = -sum;
}

/* Allow a boot-time opt-out for panels with unstable touch timing. */
static bool native_vrr = true;
module_param(native_vrr, bool, 0444);
MODULE_PARM_DESC(native_vrr, "Tianma 120-144 Hz continuous AVR on the 144 Hz page");
static const struct panel_info lapis_tianma_panel_info;

static bool lapis_avr_allowed(struct nt36532 *ctx)
{
	return native_vrr && ctx->panel_info == &lapis_tianma_panel_info &&
	       !READ_ONCE(ctx->avr_fault);
}

static void lapis_build_edid(u8 *edid, bool avr)
{
	static const u8 header[8] = {
		0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff, 0x00
	};
	/* DCI-P3 (D65) white, red, green, blue, in CTA 1/50000 units. */
	static const u16 primaries[8] = {
		0x3d13, 0x4042, 0x84d0, 0x3e80,
		0x33c2, 0x86c4, 0x1d4c, 0x0bb8,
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
	edid[24] = 0x01; /* EDID 1.4 Continuous Frequency (VRR range limits valid) */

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
	/*
	 * EDID 1.4 Display Range Limits (0xfd): 120-144 Hz V on trial, 30-300 kHz H
	 * (byte 76 bit 3 = +255 kHz max H offset), 940 MHz max pixel clock.
	 */
	edid[75] = 0xfd;
	edid[76] = 0x08;
	edid[77] = avr ? 120 : 48;
	edid[78] = 144;
	edid[79] = 30;
	edid[80] = 45;
	edid[81] = 94;
	edid[82] = 0x01;
	edid[83] = 0x0a;
	memset(&edid[84], 0x20, 6);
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
	cta[12] = 120;
	cta[13] = 96;
	cta[14] = 7;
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

	lapis_build_edid(raw, lapis_avr_allowed(ctx));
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
		/* The first mode listed is the preferred one. */
		if (!count)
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


/*
 * Mode a cold init programs. Prepare runs after the atomic state has been
 * swapped, so the CRTC state is the mode this commit is bringing up and the
 * one the DSI host was just programmed with. pending_index is the fallback
 * when that CRTC state has no mode. Test-only checks do not write it.
 */
static int nt36532_target_index(struct nt36532 *ctx)
{
	struct drm_connector *connector = ctx->connector;
	int index = -EINVAL;

	if (connector && connector->state && connector->state->crtc &&
	    connector->state->crtc->state)
		index = nt36532_find_mode(ctx,
				&connector->state->crtc->state->adjusted_mode);
	if (index < 0)
		index = ctx->pending_index;

	return index < 0 ? 0 : index;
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
	 * Same-page VFP changes (120/60/30 or 144/90) use the caihong path.
	 * On lapis, 144/90 <-> 120/60/30 also shares the DSI byte/pixel clock
	 * and follows stock Android DFPS: keep DPU INTF and DSI video running,
	 * flush the new porch on the kickoff frame, and send the stock HS page
	 * sequence (stage 1 before kickoff toward 144, stage 2/3 after kickoff).
	 */
	if (ctx->panel_info->modes[old_index].refresh_b2 ==
	    ctx->panel_info->modes[new_index].refresh_b2)
		return true;

	return ctx->panel_info->stage_120_after_kickoff;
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
	ctx->gate_believed = 0x80;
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
	unsigned long saved_flags;
	bool same_page;

	if (new_index < 0 || new_index >= ctx->panel_info->num_modes)
		return -EINVAL;

	mode = &ctx->panel_info->modes[new_index];
	same_page = old_index >= 0 &&
		    ctx->panel_info->modes[old_index].refresh_b2 == mode->refresh_b2;

	/*
	 * Hold ctx->lock across the entire command-page unlock, 0xb2 write,
	 * 64 ms same-page VFP gap, 0xb3 write, and relock so cabc_mode_store()
	 * cannot interleave and relock the command page before 0xb3 is sent.
	 */
	mutex_lock(&ctx->lock);
	/*
	 * A page change is sent in HS while the old porch is still running.
	 * LP during that burst is what timed out and left the glass black.
	 */
	saved_flags = dsi->mode_flags;
	if (!same_page)
		dsi->mode_flags &= ~MIPI_DSI_MODE_LPM;

	if (ctx->panel_info->lock_cmd_page) {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x10);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0xaa);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf1, 0x55);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x99);
	}

	mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, 0xb2, mode->refresh_b2);
	if (same_page && !dsi_ctx.accum_err)
		msleep(64);

	/*
	 * VFP switches stay on one page and the panel wants the gap before
	 * 0xb3. An HFP page change must not sit on the previous porch, so
	 * 0xb3 follows immediately and the host latches the new porch after.
	 */
	if (!dsi_ctx.accum_err)
		mipi_dsi_dcs_write_var_seq_multi(&dsi_ctx, 0xb3, mode->refresh_b3);

	/*
	 * 144/90 leave the touch block idle until 0x78 is 0x80. Do not send
	 * that, or a new PPS, while selecting the 120 page: the pen switch
	 * is live video and the extra commands blank the panel. 0x00 is the
	 * touch-off value and must not be sent.
	 */
	if (!dsi_ctx.accum_err && ctx->panel_info->dsc_ctrl &&
	    !nt36532_mode_allows_pen(mode) && ctx->gate_believed != 0x80) {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x27);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0x78, 0x80);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xff, 0x10);
		ctx->gate_believed = 0x80;
	}

	if (ctx->panel_info->lock_cmd_page) {
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf0, 0x55);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf1, 0xaa);
		mipi_dsi_dcs_write_seq_multi(&dsi_ctx, 0xf2, 0x66);
	}

	dsi->mode_flags = saved_flags;

	if (!dsi_ctx.accum_err) {
		ctx->programmed_index = new_index;
		nt36532_trace_ctx(ctx, "page written");
	}

	mutex_unlock(&ctx->lock);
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

	if (!ctx->connector || !READ_ONCE(ctx->prepared))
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

	if (!ctx->prepared || !crtc_state->active)
		goto out;

	if (nt36532_hw_needs_update(ctx, crtc))
		crtc_state->mode_changed = true;
	if (READ_ONCE(ctx->avr_fault) && crtc_state->vrr_enabled)
		crtc_state->vrr_enabled = false;
	else if (!crtc_state->mode_changed)
		goto out;

	ret = drm_atomic_commit(state);
	if (!ret && crtc_state->mode_changed)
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

	mutex_lock(&ctx->lock);
	if (!ctx->prepared) {
		mutex_unlock(&ctx->lock);
		return;
	}
	mutex_unlock(&ctx->lock);

	ret = nt36532_kick_modeset(ctx);
	if (READ_ONCE(ctx->avr_fault) && !ctx->avr_fault_reported && ctx->connector) {
		ctx->avr_fault_reported = true;
		drm_connector_set_vrr_capable_property(ctx->connector, false);
		drm_kms_helper_connector_hotplug_event(ctx->connector);
	}
	if (ret) {
		dev_err(&ctx->dsi[0]->dev, "panel timing update failed: %d\n", ret);
		mutex_lock(&ctx->lock);
		if (ctx->prepared && READ_ONCE(ctx->avr_fault) && ctx->avr_retries < 3) {
			ctx->avr_retries++;
			queue_delayed_work(system_wq, &ctx->pen_work,
					   msecs_to_jiffies(100 * ctx->avr_retries));
		}
		mutex_unlock(&ctx->lock);
	}
}

/*
 * Lapis Android DFPS command sets. Stage 1 (to 144) runs before TIMING_FLUSH;
 * stage 2/3 run from nt36532_post_kickoff after CTL flush.
 * pen-disable switches to the 144 Hz page and keeps the touch gate at 0x80;
 * pen-enable-touch restores 0x80 after kickoff. 0x78=0x00 is never sent.
 * Stock stage 1 toward 120 is a no-op and is not sent.
 * BOE is the Tianma sequence plus the 0xfb,0x01 page unlock its init uses.
 */
static const u8 tianma_others_switch[][2] = {
	{ 0xff, 0x10 }, { 0xf0, 0xaa }, { 0xf1, 0x55 }, { 0xf2, 0x99 },
	{ 0xb2, 0x91 }, { 0xb3, 0x40 },
	{ 0xf0, 0x55 }, { 0xf1, 0xaa }, { 0xf2, 0x66 },
};

static const u8 tianma_pen_disable_control[][2] = {
	{ 0xff, 0x10 }, { 0xf0, 0xaa }, { 0xf1, 0x55 }, { 0xf2, 0x99 },
	{ 0xb2, 0x80 }, { 0xb3, 0x00 },
	{ 0xff, 0x27 }, { 0x78, 0x80 },
	{ 0xff, 0x10 }, { 0xf0, 0x55 }, { 0xf1, 0xaa }, { 0xf2, 0x66 },
};

static const u8 tianma_pen_enable_touch_cmd[][2] = {
	{ 0xff, 0x10 }, { 0xf0, 0xaa }, { 0xf1, 0x55 }, { 0xf2, 0x99 },
	{ 0xff, 0x27 }, { 0x78, 0x80 },
	{ 0xff, 0x10 }, { 0xf0, 0x55 }, { 0xf1, 0xaa }, { 0xf2, 0x66 },
};

static const u8 boe_others_switch[][2] = {
	{ 0xff, 0x10 }, { 0xfb, 0x01 },
	{ 0xf0, 0xaa }, { 0xf1, 0x55 }, { 0xf2, 0x99 },
	{ 0xb2, 0x91 }, { 0xb3, 0x40 },
	{ 0xff, 0x10 }, { 0xfb, 0x01 },
	{ 0xf0, 0x55 }, { 0xf1, 0xaa }, { 0xf2, 0x66 },
};

static const u8 boe_pen_disable_control[][2] = {
	{ 0xff, 0x10 }, { 0xfb, 0x01 },
	{ 0xf0, 0xaa }, { 0xf1, 0x55 }, { 0xf2, 0x99 },
	{ 0xb2, 0x80 }, { 0xb3, 0x00 },
	{ 0xff, 0x27 }, { 0xfb, 0x01 }, { 0x78, 0x80 },
	{ 0xff, 0x10 }, { 0xfb, 0x01 },
	{ 0xf0, 0x55 }, { 0xf1, 0xaa }, { 0xf2, 0x66 },
};

static const u8 boe_pen_enable_touch_cmd[][2] = {
	{ 0xff, 0x10 }, { 0xfb, 0x01 },
	{ 0xf0, 0xaa }, { 0xf1, 0x55 }, { 0xf2, 0x99 },
	{ 0xff, 0x27 }, { 0xfb, 0x01 }, { 0x78, 0x80 },
	{ 0xff, 0x10 }, { 0xfb, 0x01 },
	{ 0xf0, 0x55 }, { 0xf1, 0xaa }, { 0xf2, 0x66 },
};

static int nt36532_mode_switch(struct drm_panel *panel,
			       const struct drm_display_mode *old_mode,
			       const struct drm_display_mode *new_mode)
{
	struct nt36532 *ctx = to_nt36532(panel);
	int old_index, new_index;
	int ret = 0;

	old_index = nt36532_find_mode(ctx, old_mode);
	new_index = nt36532_find_mode(ctx, new_mode);
	if (old_index < 0 || new_index < 0)
		return -EINVAL;
	if (old_index == new_index)
		return 0;

	/*
	 * Stock lapis 144/90 <-> 120/60/30 DFPS: video and DPU INTF stay up,
	 * the kickoff flushes the new porch on both DPU INTF and DSI together:
	 *   -> 120: no stage 1 on Tianma; stage 2 (0xb2=0x91 0xb3=0x40) in
	 *           post_kickoff.
	 *   -> 144: stage 1 (pen-disable-control with 0x78=0x80) before
	 *           TIMING_FLUSH; stage 3 (pen-enable-touch 0x78=0x80) one
	 *           vblank after kickoff.
	 */
	if (ctx->panel_info->modes[old_index].refresh_b2 !=
	    ctx->panel_info->modes[new_index].refresh_b2) {
		bool to_120 = nt36532_mode_allows_pen(
			&ctx->panel_info->modes[new_index]);

		mutex_lock(&ctx->lock);
		ctx->pre_kickoff_stage1 = to_120 ? 0 : 2;
		ctx->post_kickoff_enable_touch = !to_120;
		ctx->post_kickoff_mode_plus_one = new_index + 1;
		nt36532_trace_ctx(ctx, to_120 ? "seamless arm 144 to 120" :
						"seamless arm 120 to 144");
		mutex_unlock(&ctx->lock);
		return 0;
	}

	/*
	 * Caihong nt36532_mode_switch: 0xb2, 64 ms, 0xb3, while video stays up.
	 * This only runs for a same-page VFP change. 144 arms 0x78=0x80 inside
	 * write_refresh; the pen page does not touch the gate.
	 * write_refresh takes ctx->lock itself, so clear the staged flags
	 * first and do not hold the lock across that call.
	 */
	mutex_lock(&ctx->lock);
	nt36532_clear_staged(ctx);
	mutex_unlock(&ctx->lock);
	ret = nt36532_write_refresh(ctx, old_index, new_index);

	if (ret) {
		mutex_lock(&ctx->lock);
		ctx->force_reset = true;
		mutex_unlock(&ctx->lock);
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
	struct nt36532 *ctx;
	const struct drm_display_mode *pen_mode;
	int requested_index, pen_index;

	if (!panel || panel->funcs != &nt36532_panel_funcs || !requested)
		return NULL;
	if (!READ_ONCE(to_nt36532(panel)->pen_present))
		return NULL;

	ctx = to_nt36532(panel);
	requested_index = nt36532_find_mode(ctx, requested);
	if (requested_index < 0 ||
	    nt36532_mode_allows_pen(&ctx->panel_info->modes[requested_index]))
		return NULL;

	pen_index = nt36532_pen_rate_index(ctx);
	if (pen_index < 0)
		return NULL;

	pen_mode = &ctx->panel_info->modes[pen_index].mode;
	if (!ctx->panel_info->stage_120_after_kickoff &&
	    pen_mode->clock != requested->clock)
		return NULL;

	return pen_mode;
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

/*
 * HDR connector properties for the 10-bit panels: HDR output metadata, max
 * bpc and the BT.2020 colorspace. The EDID that goes with them is built in
 * get_modes.
 *
 * The DSI host calls this once the connector has its reset state and before
 * the DRM device is registered. Properties cannot be created or attached
 * after registration, and max bpc stores its default in the connector state.
 */
void nt36532_connector_init(struct drm_panel *panel,
			    struct drm_connector *connector)
{
	struct drm_device *dev;
	struct nt36532 *ctx;

	if (IS_ERR_OR_NULL(panel) || panel->funcs != &nt36532_panel_funcs ||
	    !connector)
		return;

	ctx = to_nt36532(panel);
	dev = connector->dev;
	if (ctx->hdr_props || ctx->dsc.bits_per_component < 10 ||
	    !connector->state || !dev->mode_config.hdr_output_metadata_property)
		return;

	drm_connector_attach_hdr_output_metadata_property(connector);
	drm_connector_attach_max_bpc_property(connector, 8,
					      ctx->dsc.bits_per_component);
	if (!drm_mode_create_dp_colorspace_property(connector,
						    BIT(DRM_MODE_COLORIMETRY_BT2020_RGB)))
		drm_connector_attach_colorspace_property(connector);
	if (lapis_avr_allowed(ctx)) {
		drm_connector_attach_vrr_capable_property(connector);
		drm_connector_set_vrr_capable_property(connector, true);
	}
	ctx->hdr_props = true;
	dev_info(dev->dev,
		 "NT36532 HDR: 673 cd/m2 peak, 400 cd/m2 avg, DCI-P3, PQ + SDR gamma\n");
}
EXPORT_SYMBOL_GPL(nt36532_connector_init);

unsigned int nt36532_vrr_min_fps(struct drm_panel *panel,
				 const struct drm_display_mode *mode)
{
	struct nt36532 *ctx;
	int index;

	if (IS_ERR_OR_NULL(panel) || panel->funcs != &nt36532_panel_funcs || !mode)
		return 0;

	ctx = to_nt36532(panel);
	if (!lapis_avr_allowed(ctx) || READ_ONCE(ctx->pen_present))
		return 0;

	/* Cap VFP extension at 410 lines. Never enter AVR on the pen page. */
	index = nt36532_find_mode(ctx, mode);
	if (index < 0 || ctx->panel_info->modes[index].refresh_b2 != 0x80 ||
	    drm_mode_vrefresh(mode) != 144)
		return 0;

	return 120;
}
EXPORT_SYMBOL_GPL(nt36532_vrr_min_fps);

/* Called under the input lock. Defer all KMS work to the panel worker. */
void nt36532_touch_watchdog(struct drm_panel *panel)
{
	struct nt36532 *ctx;

	if (IS_ERR_OR_NULL(panel) || panel->funcs != &nt36532_panel_funcs)
		return;

	ctx = to_nt36532(panel);
	if (!lapis_avr_allowed(ctx))
		return;

	WRITE_ONCE(ctx->avr_fault, true);
	dev_warn(&ctx->dsi[0]->dev, "touch watchdog: disabling AVR until reboot\n");
	mod_delayed_work(system_wq, &ctx->pen_work, 0);
}
EXPORT_SYMBOL_GPL(nt36532_touch_watchdog);

void nt36532_pen_set_present(struct drm_panel *panel, bool present)
{
	struct nt36532 *ctx;

	if (!panel || panel->funcs != &nt36532_panel_funcs)
		return;

	ctx = to_nt36532(panel);
	mutex_lock(&ctx->lock);
	if (!ctx->prepared) {
		mutex_unlock(&ctx->lock);
		return;
	}
	WRITE_ONCE(ctx->pen_present, present);
	mutex_unlock(&ctx->lock);
	/*
	 * The NT36532E digitizer only scans the stylus on the 120/60/30 Hz
	 * page. Drop link timing to 120 Hz immediately on detect and delay
	 * leave slightly so a brief hover gap does not bounce back to 144 Hz.
	 */
	mod_delayed_work(system_wq, &ctx->pen_work,
			 present ? 0 : msecs_to_jiffies(400));
}
EXPORT_SYMBOL_GPL(nt36532_pen_set_present);

void nt36532_require_reset(struct drm_panel *panel)
{
	struct nt36532 *ctx;

	if (!panel || panel->funcs != &nt36532_panel_funcs)
		return;

	ctx = to_nt36532(panel);
	mutex_lock(&ctx->lock);
	ctx->force_reset = true;
	nt36532_clear_staged(ctx);
	mutex_unlock(&ctx->lock);
}
EXPORT_SYMBOL_GPL(nt36532_require_reset);

static int nt36532_send_dfps(struct nt36532 *ctx, nt36532_write_set_fn *write_set,
			    const u8 (*table)[2], unsigned int len)
{
	if (!write_set || !table || !len)
		return -EINVAL;

	return write_set(to_primary_dsi(ctx), table, len, false);
}

void nt36532_pre_kickoff(struct drm_panel *panel, nt36532_write_set_fn *write_set)
{
	struct nt36532 *ctx;
	struct drm_crtc *crtc = NULL;
	u8 stage1;
	int ret;

	if (IS_ERR_OR_NULL(panel) || panel->funcs != &nt36532_panel_funcs)
		return;
	ctx = to_nt36532(panel);
	mutex_lock(&ctx->lock);
	stage1 = ctx->pre_kickoff_stage1;
	ctx->pre_kickoff_stage1 = 0;
	mutex_unlock(&ctx->lock);
	/* To-120 stage 1 is a stock no-op. Only pen-disable (2) is sent. */
	if (stage1 != 2)
		return;

	if (ctx->connector && ctx->connector->state)
		crtc = ctx->connector->state->crtc;

	/*
	 * Android CONFIG_ARCH_LAPIS kickoff:
	 *   wait-active -> stage1 -> wait-vblank -> wait-active -> CTL flush
	 * msm_dsi_manager_pre_kickoff() performs the wait-vblank + 500 us
	 * immediately after this returns, right before TIMING_FLUSH.
	 */
	if (crtc) {
		drm_crtc_wait_one_vblank(crtc);
		usleep_range(500, 550);
	}

	mutex_lock(&ctx->lock);
	nt36532_trace_ctx(ctx, "pre-kickoff stage1 to-144");
	ret = nt36532_send_dfps(ctx, write_set, ctx->panel_info->to_144,
				ctx->panel_info->to_144_len);
	/* pen_disable keeps 0x78=0x80 (never 0x00). */
	if (!ret)
		ctx->gate_believed = 0x80;
	mutex_unlock(&ctx->lock);

	if (ret) {
		/*
		 * Keep post_kickoff_enable_touch so stage3 can still try to
		 * re-arm the gate. Clear only the mode commit index.
		 */
		mutex_lock(&ctx->lock);
		ctx->post_kickoff_mode_plus_one = 0;
		ctx->programmed_index = -1;
		ctx->force_reset = true;
		mutex_unlock(&ctx->lock);
		dev_err(&ctx->dsi[0]->dev, "Pre-kickoff stage1 failed: %d\n", ret);
	}
}
EXPORT_SYMBOL_GPL(nt36532_pre_kickoff);

void nt36532_post_kickoff(struct drm_panel *panel, nt36532_write_set_fn *write_set)
{
	struct nt36532 *ctx;
	int index, ret = 0;
	bool enable_touch;
	bool to_120 = false;

	if (IS_ERR_OR_NULL(panel) || panel->funcs != &nt36532_panel_funcs)
		return;
	ctx = to_nt36532(panel);
	mutex_lock(&ctx->lock);
	if (!ctx->post_kickoff_mode_plus_one && !ctx->post_kickoff_enable_touch) {
		mutex_unlock(&ctx->lock);
		return;
	}

	index = ctx->post_kickoff_mode_plus_one ?
		ctx->post_kickoff_mode_plus_one - 1 : ctx->programmed_index;
	enable_touch = ctx->post_kickoff_enable_touch;
	ctx->post_kickoff_mode_plus_one = 0;
	ctx->post_kickoff_enable_touch = false;

	if (index >= 0 && index < ctx->panel_info->num_modes)
		to_120 = nt36532_mode_allows_pen(&ctx->panel_info->modes[index]);

	/*
	 * 144->120 sends others-switch (b2=0x91 b3=0x40). Toward 144 the
	 * gate is armed one vblank later.
	 */
	if (to_120) {
		nt36532_trace_ctx(ctx, "post-kickoff 120 commit");
		ret = nt36532_send_dfps(ctx, write_set, ctx->panel_info->to_120,
					ctx->panel_info->to_120_len);
		if (!ret) {
			ctx->programmed_index = index;
			nt36532_trace_ctx(ctx, "seamless stage2 b3=0x40");
		}
	}
	mutex_unlock(&ctx->lock);

	if (!ret && enable_touch && !to_120 &&
	    ctx->connector && ctx->connector->state &&
	    ctx->connector->state->crtc) {
		drm_crtc_wait_one_vblank(ctx->connector->state->crtc);
		usleep_range(500, 550);
	}

	if (!ret && enable_touch) {
		mutex_lock(&ctx->lock);
		nt36532_trace_ctx(ctx, "post-kickoff enable-touch");
		ret = nt36532_send_dfps(ctx, write_set,
					ctx->panel_info->enable_touch,
					ctx->panel_info->enable_touch_len);
		if (!ret) {
			ctx->gate_believed = 0x80;
			if (index >= 0)
				ctx->programmed_index = index;
			nt36532_trace_ctx(ctx, "seamless stage3 gate 0x80");
		}
		mutex_unlock(&ctx->lock);
	}
	if (ret) {
		mutex_lock(&ctx->lock);
		ctx->programmed_index = -1;
		ctx->force_reset = true;
		mutex_unlock(&ctx->lock);
		dev_err(&ctx->dsi[0]->dev, "Post-kickoff refresh failed: %d\n", ret);
		return;
	}

	if (READ_ONCE(ctx->backlight_pending))
		schedule_work(&ctx->backlight_work);
}
EXPORT_SYMBOL_GPL(nt36532_post_kickoff);



static int csot_init_sequence(struct nt36532 *ctx)
{
	struct mipi_dsi_device *dsi = to_primary_dsi(ctx);
	const struct nt36532_panel_mode *mode;
	struct drm_dsc_picture_parameter_set pps;
	struct mipi_dsi_multi_context dsi_ctx = { .dsi = dsi };
	unsigned int mode_index;

	mode_index = nt36532_target_index(ctx);
	mode = &ctx->panel_info->modes[mode_index];
	ctx->gate_believed = 0;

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
	ctx->gate_believed = 0;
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

	mode_index = nt36532_target_index(ctx);
	mode = &ctx->panel_info->modes[mode_index];
	ctx->gate_believed = 0;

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
	ctx->gate_believed = 0;
	mipi_dsi_msleep(&dsi_ctx, 105);

	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 40);

	if (!nt36532_mode_allows_pen(mode)) {
		nt36532_pen_enable_touch(&dsi_ctx, false);
		ctx->gate_believed = 0x80;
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

	mode_index = nt36532_target_index(ctx);
	mode = &ctx->panel_info->modes[mode_index];
	ctx->gate_believed = 0;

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
	ctx->gate_believed = 0;
	mipi_dsi_msleep(&dsi_ctx, 105);

	mipi_dsi_dcs_set_display_on_multi(&dsi_ctx);
	mipi_dsi_msleep(&dsi_ctx, 40);

	if (!nt36532_mode_allows_pen(mode)) {
		nt36532_pen_enable_touch(&dsi_ctx, true);
		ctx->gate_believed = 0x80;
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
 * 120 Hz stays first and preferred, on the pen page, so the greeter keeps
 * touch. 60 and 30 only stretch VFP on that page. 144 and 90 are the short
 * porch (HFP 37, page 0x80). Same-page changes are the caihong VFP switch.
 * A page change is not seamless.
 */
static const struct nt36532_panel_mode lapis_modes[] = {
	/* 120 Hz, preferred */
	LAPIS_DISPLAY_MODE(LAPIS_CLOCK_KHZ, 139, 26, 0x91, 0x40),
	/* 144 Hz */
	LAPIS_DISPLAY_MODE_HZ(LAPIS_CLOCK_144_KHZ, 37, 26, 0x80, 0x00, 144),
	/* 90 Hz */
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
	mutex_lock(&ctx->panel.follower_lock);
	nt36532_touch_wake_power(&ctx->panel, false);
	mutex_unlock(&ctx->panel.follower_lock);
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
	.stage_120_after_kickoff = true,
	.is_dual_dsi = true,
	.lock_cmd_page = true,
	.dsc_ctrl = 0x83,
	.to_120 = tianma_others_switch,
	.to_120_len = ARRAY_SIZE(tianma_others_switch),
	.to_144 = tianma_pen_disable_control,
	.to_144_len = ARRAY_SIZE(tianma_pen_disable_control),
	.enable_touch = tianma_pen_enable_touch_cmd,
	.enable_touch_len = ARRAY_SIZE(tianma_pen_enable_touch_cmd),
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
	.stage_120_after_kickoff = true,
	.is_dual_dsi = true,
	.lock_cmd_page = true,
	.dsc_ctrl = 0x03,
	.to_120 = boe_others_switch,
	.to_120_len = ARRAY_SIZE(boe_others_switch),
	.to_144 = boe_pen_disable_control,
	.to_144_len = ARRAY_SIZE(boe_pen_disable_control),
	.enable_touch = boe_pen_enable_touch_cmd,
	.enable_touch_len = ARRAY_SIZE(boe_pen_enable_touch_cmd),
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
