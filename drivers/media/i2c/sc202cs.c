// SPDX-License-Identifier: GPL-2.0-only
/*
 * SmartSens SC202CS 2 MP macro sensor — minimal binder for TB520FU.
 *
 * Wiring (CamX dump plus a live probe): CCI0 master 1, 7-bit 0x36,
 * chip id 0xeb52, MCLK1 (GPIO101), reset GPIO15, CSIPHY1. Rails are
 * WL2868C LDO7 1.8 V, LDO2 1.2 V and LDO6 2.8 V. One MIPI lane,
 * 1600x1200 RAW10. Stock CamX runs the sensor at 19.2 MHz MCLK with a
 * 72 MHz pixel clock (360 MHz MIPI link clock, ~30.3 fps).
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pinctrl/consumer.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#include "sc202cs_mode_tables.inc"

#define SC202CS_REG_CHIP_ID	CCI_REG16(0x3107)
#define SC202CS_CHIP_ID		0xeb52
#define SC202CS_WIDTH		1600
#define SC202CS_HEIGHT		1200
#define SC202CS_MBUS_CODE	MEDIA_BUS_FMT_SGRBG10_1X10
/* Line and frame length from the CamX table, registers 0x320c and 0x320e. */
#define SC202CS_HTS		0x0778
#define SC202CS_VTS		0x04da
#define SC202CS_VTS_MAX		0x7fff
#define SC202CS_REG_VTS		CCI_REG16(0x320e)
#define SC202CS_LINK_FREQ	360000000ULL
/* One RAW10 lane (matches CamX vt_pixel_clk = 72 MHz and live 30.3 fps timing). */
#define SC202CS_PIXEL_RATE	(SC202CS_LINK_FREQ * 2 / 10)
#define SC202CS_EXPOSURE_MIN	1
#define SC202CS_EXPOSURE_MARGIN	8
#define SC202CS_EXPOSURE_MAX	(SC202CS_VTS - SC202CS_EXPOSURE_MARGIN)
/* 30.0 ms at 72 MHz pixel clock / 1912 HTS (3 x 10 ms for 50 Hz anti-banding). */
#define SC202CS_EXPOSURE_DEFAULT 1130
/*
 * Gain in 1024 = 1x linear units (matching libcamera CameraSensorHelper).
 * Coarse analogue gain is in 0x3e09 (1x..16x) and fine gain is in 0x3e07
 * (0x80..0xff = 1.0x..1.992x), recovered from stock CamX
 * com.qti.sensor.lapis_lce_sc202cs_macro.so.
 */
#define SC202CS_GAIN_MIN	1024
#define SC202CS_GAIN_MAX	32640
#define SC202CS_GAIN_DEFAULT	(8 * SC202CS_GAIN_MIN)

struct sc202cs_gain_step {
	u32 gain;
	u8 coarse;
};

static const struct sc202cs_gain_step sc202cs_gain_steps[] = {
	{ 1024, 0x00 },
	{ 2048, 0x01 },
	{ 4096, 0x03 },
	{ 8192, 0x07 },
	{ 16384, 0x0f },
};

static const s64 sc202cs_link_freq_menu[] = {
	SC202CS_LINK_FREQ,
};

/* DOVDD, then DVDD, then AVDD. The bulk helper enables them in this order. */
static const char *const sc202cs_supply_name[] = {
	"dovdd",
	"dvdd",
	"avdd",
};

struct sc202cs {
	struct device *dev;
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct clk *xclk;
	struct regulator_bulk_data supplies[3];
	struct gpio_desc *reset_gpio;
	struct regmap *regmap;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *gain;
	struct v4l2_ctrl *vblank;
	struct mutex mutex;
	bool streaming;
};

static inline struct sc202cs *to_sc202cs(struct v4l2_subdev *sd)
{
	return container_of(sd, struct sc202cs, sd);
}

static int sc202cs_power_on(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc202cs *sc = to_sc202cs(sd);
	int ret;

	pinctrl_pm_select_default_state(dev);

	ret = regulator_bulk_enable(3, sc->supplies);
	if (ret) {
		pinctrl_pm_select_sleep_state(dev);
		return ret;
	}
	ret = clk_prepare_enable(sc->xclk);
	if (ret) {
		regulator_bulk_disable(3, sc->supplies);
		pinctrl_pm_select_sleep_state(dev);
		return ret;
	}
	fsleep(2000);
	gpiod_set_value_cansleep(sc->reset_gpio, 0);
	fsleep(10000);
	return 0;
}

static int sc202cs_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc202cs *sc = to_sc202cs(sd);

	gpiod_set_value_cansleep(sc->reset_gpio, 1);
	clk_disable_unprepare(sc->xclk);
	regulator_bulk_disable(3, sc->supplies);
	pinctrl_pm_select_sleep_state(dev);
	return 0;
}

static void sc202cs_fill_format(struct v4l2_mbus_framefmt *format)
{
	format->width = SC202CS_WIDTH;
	format->height = SC202CS_HEIGHT;
	format->code = SC202CS_MBUS_CODE;
	format->field = V4L2_FIELD_NONE;
	format->colorspace = V4L2_COLORSPACE_RAW;
}

static int sc202cs_get_selection(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_selection *sel)
{
	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_NATIVE_SIZE:
		sel->r.top = 0;
		sel->r.left = 0;
		sel->r.width = SC202CS_WIDTH;
		sel->r.height = SC202CS_HEIGHT;
		return 0;
	default:
		return -EINVAL;
	}
}

static int sc202cs_write_exposure(struct sc202cs *sc, unsigned int exposure)
{
	/*
	 * Stock CamX com.qti.sensor.lapis_lce_sc202cs_macro.so writes lineCount
	 * directly into 0x3e00..0x3e02 shifted left by 4 bits (full-line units,
	 * not half-lines).
	 */
	const struct cci_reg_sequence regs[] = {
		{ CCI_REG8(0x3e00), (exposure >> 12) & 0x0f },
		{ CCI_REG8(0x3e01), (exposure >> 4) & 0xff },
		{ CCI_REG8(0x3e02), (exposure & 0x0f) << 4 },
	};

	return cci_multi_reg_write(sc->regmap, regs, ARRAY_SIZE(regs), NULL);
}

static int sc202cs_write_gain(struct sc202cs *sc, unsigned int gain)
{
	const struct sc202cs_gain_step *step = &sc202cs_gain_steps[0];
	struct cci_reg_sequence regs[2];
	unsigned int fine;
	unsigned int i;

	for (i = 1; i < ARRAY_SIZE(sc202cs_gain_steps); i++) {
		if (gain < sc202cs_gain_steps[i].gain)
			break;
		step = &sc202cs_gain_steps[i];
	}

	fine = (gain * 128 + step->gain / 2) / step->gain;
	regs[0].reg = CCI_REG8(0x3e09);
	regs[0].val = step->coarse;
	regs[1].reg = CCI_REG8(0x3e07);
	regs[1].val = clamp_val(fine, 0x80, 0xff);

	return cci_multi_reg_write(sc->regmap, regs, ARRAY_SIZE(regs), NULL);
}

static int sc202cs_write_vblank(struct sc202cs *sc, unsigned int vblank)
{
	return cci_write(sc->regmap, SC202CS_REG_VTS,
			 SC202CS_HEIGHT + vblank, NULL);
}

static int sc202cs_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sc202cs *sc = container_of(ctrl->handler, struct sc202cs, ctrls);
	int ret;

	if (ctrl->id == V4L2_CID_VBLANK) {
		s64 exp_max = SC202CS_HEIGHT + ctrl->val - SC202CS_EXPOSURE_MARGIN;

		ret = __v4l2_ctrl_modify_range(sc->exposure,
					       SC202CS_EXPOSURE_MIN, exp_max, 1,
					       min_t(s64, exp_max,
						     SC202CS_EXPOSURE_DEFAULT));
		if (ret)
			return ret;
	}

	/* The cached value is written once streaming has powered the sensor. */
	if (!pm_runtime_get_if_active(sc->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		ret = sc202cs_write_vblank(sc, ctrl->val);
		break;
	case V4L2_CID_EXPOSURE:
		ret = sc202cs_write_exposure(sc, ctrl->val);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = sc202cs_write_gain(sc, ctrl->val);
		break;
	default:
		ret = 0;
		break;
	}

	pm_runtime_put(sc->dev);
	return ret;
}

static const struct v4l2_ctrl_ops sc202cs_ctrl_ops = {
	.s_ctrl = sc202cs_set_ctrl,
};

static int sc202cs_init_controls(struct sc202cs *sc)
{
	struct v4l2_fwnode_device_properties props;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *hblank;
	int ret;

	ret = v4l2_ctrl_handler_init(&sc->ctrls, 9);
	if (ret)
		return ret;

	sc->ctrls.lock = &sc->mutex;
	link_freq = v4l2_ctrl_new_int_menu(&sc->ctrls, NULL,
					   V4L2_CID_LINK_FREQ,
					   ARRAY_SIZE(sc202cs_link_freq_menu) - 1,
					   0, sc202cs_link_freq_menu);
	pixel_rate = v4l2_ctrl_new_std(&sc->ctrls, NULL, V4L2_CID_PIXEL_RATE,
				       SC202CS_PIXEL_RATE, SC202CS_PIXEL_RATE, 1,
				       SC202CS_PIXEL_RATE);
	hblank = v4l2_ctrl_new_std(&sc->ctrls, NULL, V4L2_CID_HBLANK,
				   SC202CS_HTS - SC202CS_WIDTH,
				   SC202CS_HTS - SC202CS_WIDTH, 1,
				   SC202CS_HTS - SC202CS_WIDTH);
	sc->vblank = v4l2_ctrl_new_std(&sc->ctrls, &sc202cs_ctrl_ops,
				       V4L2_CID_VBLANK,
				       SC202CS_VTS - SC202CS_HEIGHT,
				       SC202CS_VTS_MAX - SC202CS_HEIGHT, 1,
				       SC202CS_VTS - SC202CS_HEIGHT);
	sc->exposure = v4l2_ctrl_new_std(&sc->ctrls, &sc202cs_ctrl_ops,
					 V4L2_CID_EXPOSURE, SC202CS_EXPOSURE_MIN,
					 SC202CS_EXPOSURE_MAX, 1,
					 SC202CS_EXPOSURE_DEFAULT);
	sc->gain = v4l2_ctrl_new_std(&sc->ctrls, &sc202cs_ctrl_ops,
				     V4L2_CID_ANALOGUE_GAIN, SC202CS_GAIN_MIN,
				     SC202CS_GAIN_MAX, 1, SC202CS_GAIN_DEFAULT);
	ret = v4l2_fwnode_device_parse(sc->dev, &props);
	if (ret)
		goto free_ctrls;
	ret = v4l2_ctrl_new_fwnode_properties(&sc->ctrls, &sc202cs_ctrl_ops,
					      &props);
	if (ret)
		goto free_ctrls;
	if (sc->ctrls.error) {
		ret = sc->ctrls.error;
		goto free_ctrls;
	}

	if (link_freq)
		link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	if (pixel_rate)
		pixel_rate->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	if (hblank)
		hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	return 0;

free_ctrls:
	v4l2_ctrl_handler_free(&sc->ctrls);
	return ret;
}

static int sc202cs_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = SC202CS_MBUS_CODE;
	return 0;
}

static int sc202cs_enum_frame_size(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state,
				   struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index || fse->code != SC202CS_MBUS_CODE)
		return -EINVAL;

	fse->min_width = SC202CS_WIDTH;
	fse->max_width = SC202CS_WIDTH;
	fse->min_height = SC202CS_HEIGHT;
	fse->max_height = SC202CS_HEIGHT;
	return 0;
}

static int sc202cs_set_format(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state,
			      struct v4l2_subdev_format *fmt)
{
	struct v4l2_mbus_framefmt *format;

	format = v4l2_subdev_state_get_format(state, fmt->pad);
	sc202cs_fill_format(format);
	fmt->format = *format;
	return 0;
}

static int sc202cs_init_state(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state)
{
	struct v4l2_mbus_framefmt *format;

	format = v4l2_subdev_state_get_format(state, 0);
	sc202cs_fill_format(format);
	return 0;
}

static int sc202cs_set_stream(struct v4l2_subdev *sd, int enable)
{
	struct sc202cs *sc = to_sc202cs(sd);
	struct v4l2_subdev_state *state;
	int ret = 0;

	/* Same lock as sc202cs_set_ctrl(), via state_lock == ctrls.lock. */
	state = v4l2_subdev_lock_and_get_active_state(sd);

	if (!enable) {
		if (!sc->streaming)
			goto out;
		cci_write(sc->regmap, CCI_REG8(0x0100), 0x00, NULL);
		fsleep(10000);
		sc->streaming = false;
		pm_runtime_put(sc->dev);
		goto out;
	}

	if (sc->streaming)
		goto out;

	ret = pm_runtime_resume_and_get(sc->dev);
	if (ret)
		goto out;

	ret = cci_write(sc->regmap, sc202cs_mode_common[0].reg,
			sc202cs_mode_common[0].val, NULL);
	if (ret)
		goto err;
	/* Soft reset (0x0103) needs about 1 ms before the rest of the table. */
	fsleep(1024);

	ret = cci_multi_reg_write(sc->regmap, sc202cs_mode_common + 1,
				  ARRAY_SIZE(sc202cs_mode_common) - 1, NULL);
	if (ret)
		goto err;

	/* Apply any cached vblank, exposure and gain before streaming starts. */
	ret = sc202cs_write_vblank(sc, sc->vblank->val);
	if (ret)
		goto err;

	ret = sc202cs_write_exposure(sc, sc->exposure->val);
	if (ret)
		goto err;

	ret = sc202cs_write_gain(sc, sc->gain->val);
	if (ret)
		goto err;

	ret = cci_multi_reg_write(sc->regmap, sc202cs_stream_on,
				  ARRAY_SIZE(sc202cs_stream_on), NULL);
	if (ret)
		goto err;

	sc->streaming = true;
	goto out;

err:
	pm_runtime_put(sc->dev);
out:
	v4l2_subdev_unlock_state(state);
	return ret;
}

static const struct v4l2_subdev_video_ops sc202cs_video_ops = {
	.s_stream = sc202cs_set_stream,
};

static const struct v4l2_subdev_pad_ops sc202cs_pad_ops = {
	.enum_mbus_code = sc202cs_enum_mbus_code,
	.enum_frame_size = sc202cs_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = sc202cs_set_format,
	.get_selection = sc202cs_get_selection,
};

static const struct v4l2_subdev_ops sc202cs_subdev_ops = {
	.video = &sc202cs_video_ops,
	.pad = &sc202cs_pad_ops,
};

static const struct v4l2_subdev_internal_ops sc202cs_internal_ops = {
	.init_state = sc202cs_init_state,
};

static int sc202cs_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sc202cs *sc;
	unsigned int i;
	u64 val;
	int ret;

	sc = devm_kzalloc(dev, sizeof(*sc), GFP_KERNEL);
	if (!sc)
		return -ENOMEM;
	sc->dev = dev;

	sc->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sc->regmap))
		return PTR_ERR(sc->regmap);

	sc->xclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(sc->xclk))
		return dev_err_probe(dev, PTR_ERR(sc->xclk), "failed to get xclk\n");

	for (i = 0; i < 3; i++)
		sc->supplies[i].supply = sc202cs_supply_name[i];
	ret = devm_regulator_bulk_get(dev, 3, sc->supplies);
	if (ret)
		return ret;

	sc->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sc->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(sc->reset_gpio), "reset gpio\n");

	v4l2_i2c_subdev_init(&sc->sd, client, &sc202cs_subdev_ops);
	v4l2_i2c_subdev_set_name(&sc->sd, client, "sc202cs", NULL);
	sc->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sc->sd.internal_ops = &sc202cs_internal_ops;
	mutex_init(&sc->mutex);
	ret = sc202cs_init_controls(sc);
	if (ret) {
		mutex_destroy(&sc->mutex);
		return ret;
	}
	sc->sd.ctrl_handler = &sc->ctrls;
	sc->sd.state_lock = &sc->mutex;
	sc->pad.flags = MEDIA_PAD_FL_SOURCE;
	sc->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ret = media_entity_pads_init(&sc->sd.entity, 1, &sc->pad);
	if (ret)
		goto err_ctrls;
	ret = v4l2_subdev_init_finalize(&sc->sd);
	if (ret)
		goto err_entity;

	ret = sc202cs_power_on(dev);
	if (ret)
		goto err_subdev;
	ret = cci_read(sc->regmap, SC202CS_REG_CHIP_ID, &val, NULL);
	if (ret)
		goto err_power;
	if (val != SC202CS_CHIP_ID) {
		dev_err(dev, "chip id mismatch: 0x%llx\n", val);
		ret = -ENXIO;
		goto err_power;
	}
	dev_info(dev, "SmartSens SC202CS detected (0x%llx)\n", val);

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_idle(dev);
	ret = v4l2_async_register_subdev_sensor(&sc->sd);
	if (ret)
		goto err_rpm;
	return 0;

err_rpm:
	pm_runtime_disable(dev);
	if (!pm_runtime_status_suspended(dev))
		sc202cs_power_off(dev);
	pm_runtime_set_suspended(dev);
	goto err_subdev;
err_power:
	sc202cs_power_off(dev);
err_subdev:
	v4l2_subdev_cleanup(&sc->sd);
err_entity:
	media_entity_cleanup(&sc->sd.entity);
err_ctrls:
	v4l2_ctrl_handler_free(&sc->ctrls);
	mutex_destroy(&sc->mutex);
	return ret;
}

static void sc202cs_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc202cs *sc = to_sc202cs(sd);

	v4l2_async_unregister_subdev(sd);
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&sc->ctrls);
	mutex_destroy(&sc->mutex);
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		sc202cs_power_off(&client->dev);
	pm_runtime_set_suspended(&client->dev);
}

static DEFINE_RUNTIME_DEV_PM_OPS(sc202cs_pm_ops, sc202cs_power_off,
				 sc202cs_power_on, NULL);

static const struct of_device_id sc202cs_of_match[] = {
	{ .compatible = "smartsens,sc202cs" },
	{ }
};
MODULE_DEVICE_TABLE(of, sc202cs_of_match);

static struct i2c_driver sc202cs_i2c_driver = {
	.driver = {
		.name = "sc202cs",
		.pm = pm_ptr(&sc202cs_pm_ops),
		.of_match_table = sc202cs_of_match,
	},
	.probe = sc202cs_probe,
	.remove = sc202cs_remove,
};
module_i2c_driver(sc202cs_i2c_driver);

MODULE_DESCRIPTION("SmartSens SC202CS 2 MP macro sensor");
MODULE_LICENSE("GPL");
