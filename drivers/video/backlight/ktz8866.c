// SPDX-License-Identifier: GPL-2.0-only
/*
 * Backlight driver for the Kinetic KTZ8866
 *
 * Copyright (C) 2022, 2023 Jianhua Lu <lujianhua000@gmail.com>
 */

#include <linux/backlight.h>
#include <linux/ktz8866.h>
#include <linux/bitfield.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/regmap.h>
#include <linux/thermal.h>

#define DEFAULT_BRIGHTNESS 1500
#define MAX_BRIGHTNESS 2047
#define REG_MAX 0x15

/* reg */
#define DEVICE_ID 0x01
#define BL_CFG1 0x02
#define BL_CFG2 0x03
#define BL_BRT_LSB 0x04
#define BL_BRT_MSB 0x05
#define BL_EN 0x08
#define LCD_BIAS_CFG1 0x09
#define LCD_BIAS_CFG2 0x0A
#define LCD_BIAS_CFG3 0x0B
#define LCD_BOOST_CFG 0x0C
#define OUTP_CFG 0x0D
#define OUTN_CFG 0x0E
#define FLAG 0x0F
#define BL_OPTION1 0x10
#define BL_OPTION2 0x11
#define PWM2DIG_LSBs 0x12
#define PWM2DIG_MSBs 0x13
#define BL_DIMMING 0x14
#define PWM_RAMP_TIME 0x15

/* definition */
#define BL_EN_BIT BIT(6)
#define LCD_BIAS_EN 0x9F
#define PWM_HYST 0x5

#define CURRENT_SINKS_MASK GENMASK(5, 0)
#define LOWER_BYTE GENMASK(2, 0)
#define HIGHER_BYTE GENMASK(10, 3)

struct ktz8866_slave {
	struct i2c_client *client;
	struct regmap *regmap;
};

struct ktz8866 {
	struct i2c_client *client;
	struct regmap *regmap;
	struct gpio_desc *enable_gpio;
	struct gpio_desc *enp_gpio;
	struct gpio_desc *enn_gpio;
	struct ktz8866_slave *slave;
	bool led_on;
	bool led_state_valid;

	/* Board tuning, see ktz8866_parse_dt(). Negative means "leave as is". */
	u32 bl_cfg1;
	int bl_cfg2;
	int bl_dimming;
	int pwm_ramp_time;
	u32 sinks;
	u32 boost_cfg;
	u32 outp_cfg;
	u32 outn_cfg;
	bool bias_primary_only;
	/*
	 * Stock hbm-levels (e.g. 0x9d/0xcd/0xed) are written to reg 0x15
	 * on both ICs. Index is exposed as hbm_level; thermal cooling
	 * clamps the effective index downward when the skin zone trips.
	 */
	u32 hbm_levels[8];
	int num_hbm_levels;
	unsigned int hbm_level;
	unsigned long hbm_cool_state;
	struct mutex hbm_lock;
	struct thermal_cooling_device *cdev;
};

/* For debug purpose */
static struct ktz8866 *priv;

static const struct regmap_config ktz8866_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = REG_MAX,
};

static inline void ktz8866_read(struct ktz8866 *ktz, unsigned int reg,
				unsigned int *val)
{
	regmap_read(ktz->regmap, reg, val);
}

static int ktz8866_write(struct ktz8866 *ktz, unsigned int reg,
			  unsigned int val)
{
	int ret, slave_ret = 0;

	ret = regmap_write(ktz->regmap, reg, val);

	if (ktz->slave)
		slave_ret = regmap_write(ktz->slave->regmap, reg, val);

	return ret ?: slave_ret;
}

static void ktz8866_ic_write_byte_dual(unsigned int reg,
				       unsigned int val)
{
	regmap_write(priv->regmap, reg, val);

	if (priv->slave)
		regmap_write(priv->slave->regmap, reg, val);
}

static void ktz8866_ic_write_byte_single(unsigned int reg,
					 unsigned int val)
{
	regmap_write(priv->regmap, reg, val);
}

static int ktz8866_update_bits(struct ktz8866 *ktz, unsigned int reg,
				unsigned int mask, unsigned int val)
{
	int ret, slave_ret = 0;

	ret = regmap_update_bits(ktz->regmap, reg, mask, val);

	if (ktz->slave)
		slave_ret = regmap_update_bits(ktz->slave->regmap, reg, mask, val);

	return ret ?: slave_ret;
}

static inline void
ktz8866_update_bits_single(struct ktz8866 *ktz,unsigned int reg,
			   unsigned int mask, unsigned int val)
{
	regmap_update_bits(ktz->regmap, reg, mask, val);
}

static void bl_ic_ktz8866_hw_en(bool enable)
{
	/* hw_en */
	gpiod_set_value_cansleep(priv->enable_gpio, enable ? 1 : 0);
	mdelay(1);
}

static void ktz8866_bias_program(struct ktz8866 *ktz)
{
	void (*wr)(unsigned int reg, unsigned int val) =
		ktz->bias_primary_only ? ktz8866_ic_write_byte_single :
					 ktz8866_ic_write_byte_dual;

	wr(LCD_BOOST_CFG, ktz->boost_cfg);
	wr(OUTP_CFG, ktz->outp_cfg);
	wr(OUTN_CFG, ktz->outn_cfg);
	wr(LCD_BIAS_CFG1, LCD_BIAS_EN);
}

/*
 * Stock lapis: ENP, 5 ms, ENN on the way up. ENN, 5 ms, ENP, 5 ms on the
 * way down. A missing device leaves the rails alone so other panels probe.
 */
void ktz8866_bias_enable(void)
{
	if (!priv)
		return;

	bl_ic_ktz8866_hw_en(true);
	ktz8866_bias_program(priv);
	gpiod_set_value_cansleep(priv->enp_gpio, 1);
	msleep(5);
	gpiod_set_value_cansleep(priv->enn_gpio, 1);
}
EXPORT_SYMBOL_GPL(ktz8866_bias_enable);

void ktz8866_bias_disable(void)
{
	if (!priv)
		return;

	gpiod_set_value_cansleep(priv->enn_gpio, 0);
	msleep(5);
	gpiod_set_value_cansleep(priv->enp_gpio, 0);
	msleep(5);
	bl_ic_ktz8866_hw_en(false);
	priv->led_state_valid = false;
}
EXPORT_SYMBOL_GPL(ktz8866_bias_disable);

static unsigned int ktz8866_hbm_effective(struct ktz8866 *ktz)
{
	unsigned int max_idx;
	unsigned int cool;

	if (ktz->num_hbm_levels <= 0)
		return 0;

	max_idx = ktz->num_hbm_levels - 1;
	cool = min_t(unsigned long, ktz->hbm_cool_state, max_idx);
	return min(ktz->hbm_level, max_idx - cool);
}

static int ktz8866_hbm_apply(struct ktz8866 *ktz)
{
	unsigned int idx;

	if (ktz->num_hbm_levels <= 0)
		return 0;

	idx = ktz8866_hbm_effective(ktz);
	return ktz8866_write(ktz, PWM_RAMP_TIME, ktz->hbm_levels[idx]);
}

static int bl_ic_ktz8866_enable(struct ktz8866 *ktz, bool enable)
{
	int ret;

	if (ktz->led_state_valid && ktz->led_on == enable)
		return 0;

	/*
	 * TODO: take hw_en and bias en into account here, so we can fully shut
	 * down the device when backlight off
	 */
	if (enable) {
		/* LED Backlight Driver regisers */
		if (ktz->bl_cfg2 >= 0) {
			ret = ktz8866_write(ktz, BL_CFG2, ktz->bl_cfg2);
			if (ret)
				goto error;
		}
		/* BL_CFG1: OVP, BLED mapping, PWM input enable */
		ret = ktz8866_write(ktz, BL_CFG1, ktz->bl_cfg1);
		if (ret)
			goto error;
		if (ktz->bl_dimming >= 0) {
			ret = ktz8866_write(ktz, BL_DIMMING, ktz->bl_dimming);
			if (ret)
				goto error;
		}
		/* BL_OPTION2: inductance 4.7uH, BL_CURRENT_LIMIT 2.5A */
		ret = ktz8866_write(ktz, BL_OPTION2, 0x37);
		if (ret)
			goto error;
		/* Reg 0x15: HBM current limit (stock) or DT pwm-ramp fallback */
		if (ktz->num_hbm_levels > 0) {
			mutex_lock(&ktz->hbm_lock);
			ret = ktz8866_hbm_apply(ktz);
			mutex_unlock(&ktz->hbm_lock);
			if (ret)
				goto error;
		} else if (ktz->pwm_ramp_time >= 0) {
			ret = ktz8866_write(ktz, PWM_RAMP_TIME, ktz->pwm_ramp_time);
			if (ret)
				goto error;
		}
		/* enable backlight and the populated current sinks */
		ret = ktz8866_update_bits(ktz, BL_EN,
					  BL_EN_BIT | CURRENT_SINKS_MASK,
					  BL_EN_BIT | ktz->sinks);
	} else {
		ret = ktz8866_write(ktz, BL_EN, 0);
	}

	if (ret)
		goto error;

	ktz->led_on = enable;
	ktz->led_state_valid = true;

	return 0;

error:
	ktz->led_state_valid = false;
	return ret;
}

static int ktz8866_backlight_update_status(struct backlight_device *backlight_dev)
{
	struct ktz8866 *ktz = bl_get_data(backlight_dev);
	unsigned int brightness = backlight_get_brightness(backlight_dev);
	int ret;

	if (!brightness) {
		ret = bl_ic_ktz8866_enable(ktz, false);
		if (ret)
			return ret;
	}

	ret = ktz8866_write(ktz, BL_BRT_LSB, FIELD_GET(LOWER_BYTE, brightness));
	if (ret)
		goto error;
	ret = ktz8866_write(ktz, BL_BRT_MSB, FIELD_GET(HIGHER_BYTE, brightness));
	if (ret)
		goto error;

	if (brightness) {
		ret = bl_ic_ktz8866_enable(ktz, true);
		if (ret)
			goto error;
	}

	return 0;

error:
	bl_ic_ktz8866_enable(ktz, false);
	return ret;
}

static const struct backlight_ops ktz8866_backlight_ops = {
	.options = BL_CORE_SUSPENDRESUME,
	.update_status = ktz8866_backlight_update_status,
};

static void ktz8866_priv_drop(void *data)
{
	if (priv == data)
		priv = NULL;
}

static void ktz8866_init(void)
{
	bl_ic_ktz8866_hw_en(true);
	ktz8866_bias_enable();
}

static void ktz8866_slave_drop(void *data)
{
	struct ktz8866_slave *slave = data;

	regmap_exit(slave->regmap);
	put_device(&slave->client->dev);
}

static int ktz8866_slave_register(struct ktz8866 *ktz)
{
	struct device *dev = &ktz->client->dev;
	struct ktz8866_slave *slave;
	struct i2c_client *client;
	struct device_node *np;
	int ret;

	np = of_parse_phandle(dev->of_node, "secondary", 0);
	if (!np)
		return 0;

	client = of_find_i2c_device_by_node(np);
	of_node_put(np);
	/*
	 * The secondary IC sits on another I2C bus which may not have probed
	 * yet. Running without it leaves half of the LED strings in whatever
	 * state the bootloader left them, so wait for it instead.
	 */
	if (!client)
		return -EPROBE_DEFER;

	slave = devm_kzalloc(dev, sizeof(*slave), GFP_KERNEL);
	if (!slave) {
		put_device(&client->dev);
		return -ENOMEM;
	}

	slave->client = client;
	slave->regmap = regmap_init_i2c(client, &ktz8866_regmap_config);
	if (IS_ERR(slave->regmap)) {
		int err = PTR_ERR(slave->regmap);

		put_device(&client->dev);
		return dev_err_probe(&client->dev, err,
				     "failed to init regmap\n");
	}

	/*
	 * Registered before the backlight and the cooling device, so devm
	 * drops the regmap after those unregister.
	 */
	ret = devm_add_action_or_reset(dev, ktz8866_slave_drop, slave);
	if (ret)
		return ret;

	ktz->slave = slave;

	return 0;
}

static void ktz8866_parse_dt(struct ktz8866 *ktz)
{
	struct device *dev = &ktz->client->dev;
	u32 val;

	/* Defaults match the values this driver used to hardcode. */
	ktz->bl_cfg1 = 0xda;
	ktz->bl_cfg2 = -1;
	ktz->bl_dimming = -1;
	ktz->pwm_ramp_time = -1;
	ktz->sinks = GENMASK(3, 0);
	ktz->boost_cfg = 0x30;
	ktz->outp_cfg = 0x28;	/* 6.0 V */
	ktz->outn_cfg = 0x28;	/* -6.0 V */

	if (!device_property_read_u32(dev, "kinetic,bl-cfg1", &val))
		ktz->bl_cfg1 = val & 0xff;
	if (!device_property_read_u32(dev, "kinetic,bl-cfg2", &val))
		ktz->bl_cfg2 = val & 0xff;
	if (!device_property_read_u32(dev, "kinetic,bl-dimming", &val))
		ktz->bl_dimming = val & 0xff;
	if (!device_property_read_u32(dev, "kinetic,pwm-ramp-time", &val))
		ktz->pwm_ramp_time = val & 0xff;
	if (!device_property_read_u32(dev, "kinetic,lcd-boost-cfg", &val))
		ktz->boost_cfg = val & 0xff;
	if (!device_property_read_u32(dev, "current-num-sinks", &val) &&
	    val >= 1 && val <= 6)
		ktz->sinks = GENMASK(val - 1, 0);
	/* OUTP/OUTN: 4.0 V + 50 mV per step */
	if (!device_property_read_u32(dev, "vddpos-microvolt", &val) &&
	    val >= 4000000 && val <= 6500000)
		ktz->outp_cfg = (val - 4000000) / 50000;
	if (!device_property_read_u32(dev, "vddneg-microvolt", &val) &&
	    val >= 4000000 && val <= 6500000)
		ktz->outn_cfg = (val - 4000000) / 50000;
	/* HBM current limits from downstream (optional, max 8). */
	ktz->num_hbm_levels = 0;
	{
		int n = device_property_count_u32(dev, "hbm-levels");

		if (n > 0) {
			n = min(n, (int)ARRAY_SIZE(ktz->hbm_levels));
			if (!device_property_read_u32_array(dev, "hbm-levels",
							    ktz->hbm_levels, n))
				ktz->num_hbm_levels = n;
		}
	}
	ktz->bias_primary_only =
		device_property_read_bool(dev, "kinetic,lcd-bias-primary-only");
}

static ssize_t reg_dump_show(struct device *dev, /* &i2c_client->dev */
			     struct device_attribute *attr,
			     char *buf)
{
	struct backlight_device *bd = dev_get_drvdata(dev);
	struct ktz8866 *ktz = bl_get_data(bd);
	unsigned int val;
	int i, len = 0;

	for (i = 0; i <= REG_MAX; ++i) {
		val = 0;
		regmap_read(ktz->regmap, i, &val);
		len += sysfs_emit_at(buf, len, "master[%02x]: %02x", i, val);
		if (ktz->slave) {
			val = 0;
			regmap_read(ktz->slave->regmap, i, &val);
			len += sysfs_emit_at(buf, len, ", slave[%02x]: %02x",
					     i, val);
		}
		len += sysfs_emit_at(buf, len, "\n");
	}

	return len;
}

static DEVICE_ATTR_RO(reg_dump);

static ssize_t hbm_level_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct backlight_device *bd = dev_get_drvdata(dev);
	struct ktz8866 *ktz = bl_get_data(bd);
	unsigned int req, eff;

	mutex_lock(&ktz->hbm_lock);
	req = ktz->hbm_level;
	eff = ktz8866_hbm_effective(ktz);
	mutex_unlock(&ktz->hbm_lock);

	return sysfs_emit(buf, "%u %u\n", req, eff);
}

static ssize_t hbm_level_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t size)
{
	struct backlight_device *bd = dev_get_drvdata(dev);
	struct ktz8866 *ktz = bl_get_data(bd);
	unsigned int level;
	int ret;

	if (ktz->num_hbm_levels <= 0)
		return -ENODEV;

	ret = kstrtouint(buf, 0, &level);
	if (ret)
		return ret;
	if (level >= (unsigned int)ktz->num_hbm_levels)
		return -EINVAL;

	mutex_lock(&ktz->hbm_lock);
	ktz->hbm_level = level;
	ret = ktz8866_hbm_apply(ktz);
	mutex_unlock(&ktz->hbm_lock);

	return ret ? ret : size;
}

static DEVICE_ATTR_RW(hbm_level);

static ssize_t hbm_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct backlight_device *bd = to_backlight_device(dev);
	struct ktz8866 *ktz = bl_get_data(bd);
	unsigned int level;

	if (ktz->num_hbm_levels <= 0)
		return -ENODEV;

	mutex_lock(&ktz->hbm_lock);
	level = ktz->hbm_level;
	mutex_unlock(&ktz->hbm_lock);

	return sysfs_emit(buf, "%u\n", level);
}

static ssize_t hbm_store(struct device *dev, struct device_attribute *attr,
			 const char *buf, size_t size)
{
	struct backlight_device *bd = to_backlight_device(dev);
	struct ktz8866 *ktz = bl_get_data(bd);
	unsigned int level;
	int ret;

	if (ktz->num_hbm_levels <= 0)
		return -ENODEV;

	ret = kstrtouint(buf, 0, &level);
	if (ret)
		return ret;
	if (level >= (unsigned int)ktz->num_hbm_levels)
		return -EINVAL;

	mutex_lock(&ktz->hbm_lock);
	ktz->hbm_level = level;
	ret = ktz8866_hbm_apply(ktz);
	mutex_unlock(&ktz->hbm_lock);

	return ret ? ret : size;
}
static DEVICE_ATTR_RW(hbm);

static struct attribute *ktz8866_bl_attrs[] = {
	&dev_attr_hbm.attr,
	NULL,
};

static const struct attribute_group ktz8866_bl_group = {
	.attrs = ktz8866_bl_attrs,
};

static void ktz8866_bl_group_remove(void *data)
{
	struct backlight_device *bd = data;

	sysfs_remove_group(&bd->dev.kobj, &ktz8866_bl_group);
}

static struct attribute *ktz8866_reg_attrs[] = {
	&dev_attr_reg_dump.attr,
	&dev_attr_hbm_level.attr,
	NULL,
};
ATTRIBUTE_GROUPS(ktz8866_reg);

static int ktz8866_get_max_state(struct thermal_cooling_device *cdev,
				 unsigned long *state)
{
	struct ktz8866 *ktz = cdev->devdata;

	*state = ktz->num_hbm_levels > 0 ? ktz->num_hbm_levels - 1 : 0;
	return 0;
}

static int ktz8866_get_cur_state(struct thermal_cooling_device *cdev,
				 unsigned long *state)
{
	struct ktz8866 *ktz = cdev->devdata;

	mutex_lock(&ktz->hbm_lock);
	*state = ktz->hbm_cool_state;
	mutex_unlock(&ktz->hbm_lock);
	return 0;
}

static int ktz8866_set_cur_state(struct thermal_cooling_device *cdev,
				 unsigned long state)
{
	struct ktz8866 *ktz = cdev->devdata;
	unsigned long max_state;
	int ret;

	max_state = ktz->num_hbm_levels > 0 ? ktz->num_hbm_levels - 1 : 0;
	if (state > max_state)
		return -EINVAL;

	mutex_lock(&ktz->hbm_lock);
	ktz->hbm_cool_state = state;
	ret = ktz8866_hbm_apply(ktz);
	mutex_unlock(&ktz->hbm_lock);

	return ret;
}

static const struct thermal_cooling_device_ops ktz8866_cooling_ops = {
	.get_max_state = ktz8866_get_max_state,
	.get_cur_state = ktz8866_get_cur_state,
	.set_cur_state = ktz8866_set_cur_state,
};

static void ktz8866_hbm_init_from_hw(struct ktz8866 *ktz)
{
	unsigned int val = 0;
	int i;

	if (ktz->num_hbm_levels <= 0)
		return;

	mutex_lock(&ktz->hbm_lock);
	regmap_read(ktz->regmap, PWM_RAMP_TIME, &val);
	for (i = 0; i < ktz->num_hbm_levels; i++) {
		if (ktz->hbm_levels[i] == val) {
			ktz->hbm_level = i;
			mutex_unlock(&ktz->hbm_lock);
			return;
		}
	}
	/* No match: keep level 0 and program it so both ICs agree. */
	ktz->hbm_level = 0;
	ktz8866_hbm_apply(ktz);
	mutex_unlock(&ktz->hbm_lock);
}

static int ktz8866_probe(struct i2c_client *client)
{
	struct backlight_device *backlight_dev;
	struct backlight_properties props = {};
	struct ktz8866 *ktz;
	int ret = 0;

	ktz = devm_kzalloc(&client->dev, sizeof(*ktz), GFP_KERNEL);
	if (!ktz)
		return -ENOMEM;

	ktz->client = client;
	mutex_init(&ktz->hbm_lock);
	ktz->regmap = devm_regmap_init_i2c(client, &ktz8866_regmap_config);
	if (IS_ERR(ktz->regmap))
		return dev_err_probe(&client->dev, PTR_ERR(ktz->regmap), "failed to init regmap\n");

	ktz8866_parse_dt(ktz);

	/* May defer; do it before touching GPIOs or registering anything. */
	ret = ktz8866_slave_register(ktz);
	if (ret)
		return dev_err_probe(&client->dev, ret,
				     "failed to register slave\n");

	ktz->enable_gpio = devm_gpiod_get_optional(&client->dev, "enable", GPIOD_OUT_HIGH);
	if (IS_ERR(ktz->enable_gpio))
		return PTR_ERR(ktz->enable_gpio);

	ktz->enp_gpio = devm_gpiod_get_optional(&client->dev, "enp", GPIOD_OUT_HIGH);
	if (IS_ERR(ktz->enp_gpio))
		return PTR_ERR(ktz->enp_gpio);

	ktz->enn_gpio = devm_gpiod_get_optional(&client->dev, "enn", GPIOD_OUT_HIGH);
	if (IS_ERR(ktz->enn_gpio))
		return PTR_ERR(ktz->enn_gpio);

	props.type = BACKLIGHT_RAW;
	props.max_brightness = MAX_BRIGHTNESS;
	props.brightness = DEFAULT_BRIGHTNESS;
	props.scale = BACKLIGHT_SCALE_LINEAR;

	backlight_dev = devm_backlight_device_register(&client->dev, "ktz8866-backlight",
					&client->dev, ktz, &ktz8866_backlight_ops, &props);
	if (IS_ERR(backlight_dev))
		return dev_err_probe(&client->dev, PTR_ERR(backlight_dev),
				"failed to register backlight device\n");

	i2c_set_clientdata(client, backlight_dev);

	ret = sysfs_create_group(&backlight_dev->dev.kobj, &ktz8866_bl_group);
	if (ret)
		return dev_err_probe(&client->dev, ret, "hbm attribute\n");
	ret = devm_add_action_or_reset(&client->dev, ktz8866_bl_group_remove,
				       backlight_dev);
	if (ret)
		return ret;

	priv = ktz;
	ret = devm_add_action_or_reset(&client->dev, ktz8866_priv_drop, ktz);
	if (ret)
		return ret;
	ktz8866_init();
	ktz8866_hbm_init_from_hw(ktz);

	if (ktz->num_hbm_levels > 0) {
		ktz->cdev = devm_thermal_of_cooling_device_register(
			&client->dev, 0, "ktz8866-hbm", ktz,
			&ktz8866_cooling_ops);
		if (IS_ERR(ktz->cdev))
			return dev_err_probe(&client->dev, PTR_ERR(ktz->cdev),
					     "hbm cooling device\n");
	}

	dev_info(&client->dev,
		 "initialized, secondary %s, sinks 0x%02x, cfg1 0x%02x, hbm %u/%d\n",
		 ktz->slave ? "present" : "absent", ktz->sinks, ktz->bl_cfg1,
		 ktz->hbm_level, ktz->num_hbm_levels);

	return 0;
}

static void ktz8866_remove(struct i2c_client *client)
{
	struct backlight_device *bd = i2c_get_clientdata(client);

	bd->props.brightness = 0;
	backlight_update_status(bd);
}

static const struct i2c_device_id ktz8866_ids[] = {
	{ "ktz8866" },
	{}
};
MODULE_DEVICE_TABLE(i2c, ktz8866_ids);

static const struct of_device_id ktz8866_match_table[] = {
	{
		.compatible = "kinetic,ktz8866",
	},
	{},
};
MODULE_DEVICE_TABLE(of, ktz8866_match_table);

static struct i2c_driver ktz8866_driver = {
	.driver = {
		.name = "ktz8866",
		.of_match_table = ktz8866_match_table,
		.dev_groups = ktz8866_reg_groups,
	},
	.probe = ktz8866_probe,
	.remove = ktz8866_remove,
	.id_table = ktz8866_ids,
};

module_i2c_driver(ktz8866_driver);

MODULE_DESCRIPTION("Kinetic KTZ8866 Backlight Driver");
MODULE_AUTHOR("Jianhua Lu <lujianhua000@gmail.com>");
MODULE_LICENSE("GPL");
