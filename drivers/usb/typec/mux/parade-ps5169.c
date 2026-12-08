// SPDX-License-Identifier: GPL-2.0-only
/*
 * Parade PS5169 USB 3.2 / DisplayPort linear redriver
 *
 * EQ and mode tables come from the stock Lenovo usb_redriver driver for
 * lapis (CONFIG_ARCH_LAPIS sequences). Registers as a Type-C orientation
 * switch and mode mux so pmic_glink can flip the lanes with the plug.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>
#include <linux/usb/typec_dp.h>
#include <linux/usb/typec_mux.h>
#include <linux/usb/typec_altmode.h>

#define PS5169_REG_CHIP_ID1	0x00
#define PS5169_REG_CHIP_ID2	0x01
#define PS5169_REG_REV1		0x02
#define PS5169_REG_REV2		0x03

struct ps5169_seq {
	u8 reg;
	u8 val;
	u8 delay_ms;
};

struct ps5169 {
	struct i2c_client *client;
	struct regmap *regmap;
	struct typec_switch_dev *sw;
	struct typec_mux_dev *mux;
	struct mutex lock;
	enum typec_orientation orientation;
	unsigned long mode;
};

/* Lapis EQ bring-up from the vendor driver. */
static const struct ps5169_seq ps5169_default_seq[] = {
	{ 0x9d, 0x80, 0 },
	{ 0x00, 0x00, 10 },
	{ 0x9d, 0x00, 0 },
	{ 0x40, 0x80, 0 },
	{ 0x04, 0x44, 0 },
	{ 0xa0, 0x02, 0 },
	{ 0x51, 0x87, 0 },
	{ 0x50, 0x10, 0 },
	{ 0x54, 0x11, 0 },
	{ 0x5d, 0x65, 0 },
	{ 0x52, 0x50, 0 },
	{ 0x55, 0x00, 0 },
	{ 0x56, 0x00, 0 },
	{ 0x57, 0x00, 0 },
	{ 0x58, 0x00, 0 },
	{ 0x59, 0x00, 0 },
	{ 0x5a, 0x00, 0 },
	{ 0x5b, 0x00, 0 },
	{ 0x5e, 0x06, 0 },
	{ 0x5f, 0x00, 0 },
	{ 0x60, 0x00, 0 },
	{ 0x61, 0x03, 0 },
	{ 0x65, 0x40, 0 },
	{ 0x66, 0x00, 0 },
	{ 0x67, 0x03, 0 },
	{ 0x75, 0x0c, 0 },
	{ 0x77, 0x00, 0 },
	{ 0x78, 0x7c, 0 },
};

static const struct ps5169_seq ps5169_usb_seq[] = {
	{ 0x40, 0xc0, 0 },
	{ 0x8d, 0x01, 0 },
	{ 0x90, 0x01, 0 },
	{ 0xa0, 0x02, 0 },
	{ 0xa1, 0x00, 0 },
};

static const struct ps5169_seq ps5169_usb_flip_seq[] = {
	{ 0x40, 0xd0, 0 },
	{ 0x8d, 0x01, 0 },
	{ 0x90, 0x01, 0 },
	{ 0xa0, 0x02, 0 },
	{ 0xa1, 0x00, 0 },
};

static const struct ps5169_seq ps5169_usb_remove_seq[] = {
	{ 0x40, 0x80, 0 },
	{ 0x8d, 0x00, 0 },
	{ 0x90, 0x00, 0 },
	{ 0xa0, 0x02, 0 },
	{ 0xa1, 0x00, 0 },
};

static const struct ps5169_seq ps5169_dp_seq[] = {
	{ 0x40, 0xa0, 0 },
	{ 0xa0, 0x00, 0 },
	{ 0xa1, 0x04, 0 },
};

static const struct ps5169_seq ps5169_dp_flip_seq[] = {
	{ 0x40, 0xb0, 0 },
	{ 0xa0, 0x00, 0 },
	{ 0xa1, 0x04, 0 },
};

static const struct ps5169_seq ps5169_usb_dp_seq[] = {
	{ 0x40, 0xe0, 0 },
	{ 0x8d, 0x01, 0 },
	{ 0x90, 0x01, 0 },
	{ 0xa0, 0x00, 0 },
	{ 0xa1, 0x04, 0 },
};

static const struct ps5169_seq ps5169_usb_dp_flip_seq[] = {
	{ 0x40, 0xf0, 0 },
	{ 0x8d, 0x01, 0 },
	{ 0x90, 0x01, 0 },
	{ 0xa0, 0x00, 0 },
	{ 0xa1, 0x04, 0 },
};

static int ps5169_apply(struct ps5169 *ps, const struct ps5169_seq *seq, size_t n)
{
	size_t i;
	int ret;

	for (i = 0; i < n; i++) {
		if (seq[i].reg == 0 && seq[i].delay_ms) {
			msleep(seq[i].delay_ms);
			continue;
		}
		ret = regmap_write(ps->regmap, seq[i].reg, seq[i].val);
		if (ret)
			return ret;
		if (seq[i].delay_ms)
			msleep(seq[i].delay_ms);
	}
	return 0;
}

static int ps5169_configure(struct ps5169 *ps)
{
	bool flip = ps->orientation == TYPEC_ORIENTATION_REVERSE;

	if (ps->mode == TYPEC_STATE_SAFE ||
	    ps->orientation == TYPEC_ORIENTATION_NONE)
		return ps5169_apply(ps, ps5169_usb_remove_seq,
				    ARRAY_SIZE(ps5169_usb_remove_seq));

	switch (ps->mode) {
	case TYPEC_STATE_USB:
		return ps5169_apply(ps,
				    flip ? ps5169_usb_flip_seq : ps5169_usb_seq,
				    flip ? ARRAY_SIZE(ps5169_usb_flip_seq)
					 : ARRAY_SIZE(ps5169_usb_seq));
	case TYPEC_DP_STATE_C:
	case TYPEC_DP_STATE_E:
		return ps5169_apply(ps,
				    flip ? ps5169_dp_flip_seq : ps5169_dp_seq,
				    flip ? ARRAY_SIZE(ps5169_dp_flip_seq)
					 : ARRAY_SIZE(ps5169_dp_seq));
	case TYPEC_DP_STATE_D:
		return ps5169_apply(ps,
				    flip ? ps5169_usb_dp_flip_seq
					 : ps5169_usb_dp_seq,
				    flip ? ARRAY_SIZE(ps5169_usb_dp_flip_seq)
					 : ARRAY_SIZE(ps5169_usb_dp_seq));
	default:
		return -EOPNOTSUPP;
	}
}

static int ps5169_switch_set(struct typec_switch_dev *sw,
			     enum typec_orientation orientation)
{
	struct ps5169 *ps = typec_switch_get_drvdata(sw);
	int ret = 0;

	mutex_lock(&ps->lock);
	if (ps->orientation != orientation) {
		ps->orientation = orientation;
		ret = ps5169_configure(ps);
	}
	mutex_unlock(&ps->lock);
	return ret;
}

static int ps5169_mux_set(struct typec_mux_dev *mux, struct typec_mux_state *state)
{
	struct ps5169 *ps = typec_mux_get_drvdata(mux);
	int ret = 0;

	if (state->mode >= TYPEC_STATE_MODAL &&
	    (!state->alt || state->alt->svid != USB_TYPEC_DP_SID))
		return -EINVAL;

	mutex_lock(&ps->lock);
	if (ps->mode != state->mode) {
		ps->mode = state->mode;
		ret = ps5169_configure(ps);
	}
	mutex_unlock(&ps->lock);
	return ret;
}

static const struct regmap_config ps5169_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
};

static int ps5169_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct typec_switch_desc sw_desc = { };
	struct typec_mux_desc mux_desc = { };
	struct ps5169 *ps;
	unsigned int id1, id2, rev1, rev2;
	int ret;

	ps = devm_kzalloc(dev, sizeof(*ps), GFP_KERNEL);
	if (!ps)
		return -ENOMEM;

	ps->client = client;
	ps->orientation = TYPEC_ORIENTATION_NONE;
	ps->mode = TYPEC_STATE_SAFE;
	mutex_init(&ps->lock);

	ps->regmap = devm_regmap_init_i2c(client, &ps5169_regmap_config);
	if (IS_ERR(ps->regmap))
		return PTR_ERR(ps->regmap);

	ret = regmap_read(ps->regmap, PS5169_REG_CHIP_ID1, &id1);
	if (!ret)
		ret = regmap_read(ps->regmap, PS5169_REG_CHIP_ID2, &id2);
	if (!ret)
		ret = regmap_read(ps->regmap, PS5169_REG_REV1, &rev1);
	if (!ret)
		ret = regmap_read(ps->regmap, PS5169_REG_REV2, &rev2);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read chip id\n");

	ret = ps5169_apply(ps, ps5169_default_seq, ARRAY_SIZE(ps5169_default_seq));
	if (ret)
		return dev_err_probe(dev, ret, "failed to apply default EQ\n");

	sw_desc.drvdata = ps;
	sw_desc.fwnode = dev_fwnode(dev);
	sw_desc.set = ps5169_switch_set;
	ps->sw = typec_switch_register(dev, &sw_desc);
	if (IS_ERR(ps->sw))
		return dev_err_probe(dev, PTR_ERR(ps->sw), "typec switch\n");

	mux_desc.drvdata = ps;
	mux_desc.fwnode = dev_fwnode(dev);
	mux_desc.set = ps5169_mux_set;
	ps->mux = typec_mux_register(dev, &mux_desc);
	if (IS_ERR(ps->mux)) {
		typec_switch_unregister(ps->sw);
		return dev_err_probe(dev, PTR_ERR(ps->mux), "typec mux\n");
	}

	i2c_set_clientdata(client, ps);
	dev_info(dev, "PS5169 id %02x%02x rev %02x%02x\n", id1, id2, rev1, rev2);
	return 0;
}

static void ps5169_remove(struct i2c_client *client)
{
	struct ps5169 *ps = i2c_get_clientdata(client);

	typec_mux_unregister(ps->mux);
	typec_switch_unregister(ps->sw);
}

static const struct of_device_id ps5169_of_match[] = {
	{ .compatible = "parade,ps5169" },
	{ }
};
MODULE_DEVICE_TABLE(of, ps5169_of_match);

static const struct i2c_device_id ps5169_i2c_id[] = {
	{ "ps5169" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ps5169_i2c_id);

static struct i2c_driver ps5169_driver = {
	.driver = {
		.name = "ps5169",
		.of_match_table = ps5169_of_match,
	},
	.probe = ps5169_probe,
	.remove = ps5169_remove,
};
module_i2c_driver(ps5169_driver);

MODULE_DESCRIPTION("Parade PS5169 USB/DP redriver Type-C switch");
MODULE_LICENSE("GPL");
