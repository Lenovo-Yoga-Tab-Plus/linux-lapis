// SPDX-License-Identifier: GPL-2.0-only
/*
 * SmartSens SC202CS 2 MP macro sensor — minimal binder for TB520FU.
 *
 * Wiring (CamX dump): CCI0 master 1, 7-bit 0x36, MCLK1 (GPIO101),
 * reset GPIO15, CSIPHY1, WL2868C rails. Full mode tables are not
 * decoded yet, so this driver only powers the sensor, verifies the
 * chip ID, and registers the V4L2 subdev. Streaming returns
 * -EOPNOTSUPP until CamX tables are ported (same path GC13A0 took).
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>

#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-subdev.h>

#define SC202CS_REG_CHIP_ID	CCI_REG16(0x3107)
#define SC202CS_CHIP_ID		0xcb64

static const char *const sc202cs_supply_name[] = {
	"avdd",
	"dvdd",
	"dovdd",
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

	ret = regulator_bulk_enable(3, sc->supplies);
	if (ret)
		return ret;
	ret = clk_prepare_enable(sc->xclk);
	if (ret) {
		regulator_bulk_disable(3, sc->supplies);
		return ret;
	}
	fsleep(2000);
	gpiod_set_value_cansleep(sc->reset_gpio, 0);
	fsleep(2000);
	return 0;
}

static int sc202cs_power_off(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct sc202cs *sc = to_sc202cs(sd);

	gpiod_set_value_cansleep(sc->reset_gpio, 1);
	clk_disable_unprepare(sc->xclk);
	regulator_bulk_disable(3, sc->supplies);
	return 0;
}

static int sc202cs_set_format(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state,
			      struct v4l2_subdev_format *fmt)
{
	/* Tables not ported yet; report the native size, refuse to stream. */
	fmt->format.width = 1920;
	fmt->format.height = 1080;
	fmt->format.code = MEDIA_BUS_FMT_SGRBG10_1X10;
	fmt->format.field = V4L2_FIELD_NONE;
	return 0;
}

static int sc202cs_set_stream(struct v4l2_subdev *sd, int enable)
{
	if (enable)
		return -EOPNOTSUPP;
	return 0;
}

static const struct v4l2_subdev_video_ops sc202cs_video_ops = {
	.s_stream = sc202cs_set_stream,
};

static const struct v4l2_subdev_pad_ops sc202cs_pad_ops = {
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = sc202cs_set_format,
};

static const struct v4l2_subdev_ops sc202cs_subdev_ops = {
	.video = &sc202cs_video_ops,
	.pad = &sc202cs_pad_ops,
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
	sc->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sc->pad.flags = MEDIA_PAD_FL_SOURCE;
	sc->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ret = media_entity_pads_init(&sc->sd.entity, 1, &sc->pad);
	if (ret)
		return ret;

	ret = sc202cs_power_on(dev);
	if (ret)
		goto err_entity;
	ret = cci_read(sc->regmap, SC202CS_REG_CHIP_ID, &val, NULL);
	if (ret)
		goto err_power;
	if (val != SC202CS_CHIP_ID) {
		dev_err(dev, "chip id mismatch: 0x%llx\n", val);
		ret = -ENXIO;
		goto err_power;
	}
	dev_info(dev, "SmartSens SC202CS detected (0x%llx), streaming TODO\n", val);

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	pm_runtime_idle(dev);
	ret = v4l2_async_register_subdev_sensor(&sc->sd);
	if (ret)
		goto err_rpm;
	return 0;

err_rpm:
	pm_runtime_disable(dev);
err_power:
	sc202cs_power_off(dev);
err_entity:
	media_entity_cleanup(&sc->sd.entity);
	return ret;
}

static void sc202cs_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);

	v4l2_async_unregister_subdev(sd);
	media_entity_cleanup(&sd->entity);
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

MODULE_DESCRIPTION("SmartSens SC202CS macro sensor binder (streaming TODO)");
MODULE_LICENSE("GPL");
