// SPDX-License-Identifier: GPL-2.0-only
/*
 * Lenovo skin-temperature estimate for the TB520FU (lapis).
 *
 * Coefficients are the non-Kirby path of the stock lenovo_sys_temp driver,
 * which is the one built for lapis (CONFIG_ARCH_LAPIS, MODEL_VERSION 6).
 * Listener temperatures are millidegrees. Products are evaluated in 64-bit
 * so the stock 32-bit multiply does not wrap.
 */

#include <linux/err.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

#define LENOVO_SYS_TEMP_NAME_LENGTH 20

struct lenovo_sys_temp_dev;

struct lenovo_sys_temp_sensor {
	struct lenovo_sys_temp_dev *sys;
	struct thermal_zone_device *tz_dev;
	const char *name;
	int temp;
};

struct lenovo_sys_temp_dev {
	struct device *dev;
	struct mutex lock;
	int num_sensors;
	int num_listeners;
	struct lenovo_sys_temp_sensor *sensor;
	struct lenovo_sys_temp_sensor *listener;
	struct delayed_work work;
	bool missing_warned;
	bool valid;
};

static int lenovo_sys_temp_get(struct thermal_zone_device *tz, int *temp)
{
	struct lenovo_sys_temp_sensor *sensor = thermal_zone_device_priv(tz);
	struct lenovo_sys_temp_dev *sys;
	int ret = 0;

	if (!sensor || !sensor->sys)
		return -EINVAL;

	sys = sensor->sys;
	mutex_lock(&sys->lock);
	if (!sys->valid)
		ret = -EAGAIN;
	else
		*temp = sensor->temp;
	mutex_unlock(&sys->lock);

	return ret;
}

static const struct thermal_zone_device_ops lenovo_sys_temp_ops = {
	.get_temp = lenovo_sys_temp_get,
};

/*
 * Lapis formula. Index order is the stock listener list:
 * 0 quiet, 1 batt1, 2 rear-tof, 3 ufs, 4 cam-flash, 5 fast-chg,
 * 6 wlan, 7 skin-msm, 8 usb1-conn, 9 top-chg, 10 back-chg.
 */
static void lenovo_sys_temp_compute(struct lenovo_sys_temp_dev *sys)
{
	s64 t[11];
	s64 front, back, user_front, user_backleft, user_backright;
	s64 edge, max_temp, user_max, hbm = 0;
	int i;

	for (i = 0; i < sys->num_listeners && i < 11; i++)
		t[i] = sys->listener[i].temp;
	for (; i < 11; i++)
		t[i] = 0;

	front = (t[0] * 779 + t[1] * 230 + t[2] * -644 + t[3] * 1023 +
		 t[4] * 688 + t[7] * -1188 + t[8] * 256 + t[9] * -960 +
		 t[10] * 690 + 4258164) / 1000;
	front -= 1500;

	back = (t[0] * 582 + t[1] * 131 + t[2] * -242 + t[3] * 67 +
		t[6] * -130 + t[7] * 249 + t[9] * 619 + t[10] * -522 +
		6650193) / 1000;
	back -= 800;

	user_front = (t[0] * 478 + t[1] * 537 + t[2] * 308 + t[3] * 1904 +
		      t[4] * -355 + t[7] * -1872 + t[8] * 446 + t[9] * -2737 +
		      t[10] * 2230 + 3433539) / 1000;

	user_backleft = (t[0] * 278 + t[1] * 288 + t[2] * 572 + t[4] * -791 +
			 t[5] * 196 + t[6] * 127 + t[8] * 287 + t[9] * -248 +
			 8375643) / 1000;

	user_backright = (t[0] * 403 + t[1] * 294 + t[2] * -116 + t[3] * 523 +
			  t[4] * 129 + t[7] * -697 + t[8] * 406 + t[9] * -738 +
			  t[10] * 493 + 8498575) / 1000;

	edge = (t[0] * 219 + t[1] * 90 + t[2] * 237 + t[4] * 147 +
		t[5] * -32 + t[6] * -61 + t[8] * -69 + t[9] * 204 +
		6908150) / 1000;
	edge -= 1000;

	max_temp = max3(front, back, edge);
	user_max = max3(user_front, user_backleft, user_backright) - 1550;

	for (i = 0; i < sys->num_listeners; i++) {
		if (!strncasecmp(sys->listener[i].name, "quiet-therm",
				 LENOVO_SYS_TEMP_NAME_LENGTH))
			hbm = sys->listener[i].temp;
	}

	mutex_lock(&sys->lock);
	for (i = 0; i < sys->num_sensors; i++) {
		const char *name = sys->sensor[i].name;

		if (!strncasecmp(name, "front_temp", LENOVO_SYS_TEMP_NAME_LENGTH))
			sys->sensor[i].temp = front;
		else if (!strncasecmp(name, "back_temp", LENOVO_SYS_TEMP_NAME_LENGTH))
			sys->sensor[i].temp = max_temp;
		else if (!strncasecmp(name, "user_temp", LENOVO_SYS_TEMP_NAME_LENGTH))
			sys->sensor[i].temp = user_max;
		else if (!strncasecmp(name, "user_front_temp", LENOVO_SYS_TEMP_NAME_LENGTH))
			sys->sensor[i].temp = user_front;
		else if (!strncasecmp(name, "user_back_temp", LENOVO_SYS_TEMP_NAME_LENGTH))
			sys->sensor[i].temp = max(user_backright, user_backleft);
		else if (!strncasecmp(name, "hbm_temp", LENOVO_SYS_TEMP_NAME_LENGTH))
			sys->sensor[i].temp = max(user_backright, hbm);
	}
	sys->valid = true;
	mutex_unlock(&sys->lock);
}

static void lenovo_sys_temp_work(struct work_struct *work)
{
	struct lenovo_sys_temp_dev *sys =
		container_of(work, struct lenovo_sys_temp_dev, work.work);
	int i, ret;

	/*
	 * thermal_zone_get_zone_by_name() does not take a reference, so the
	 * pointer is used only for this read and is not cached.
	 */
	for (i = 0; i < sys->num_listeners; i++) {
		struct thermal_zone_device *tz;

		tz = thermal_zone_get_zone_by_name(sys->listener[i].name);
		if (IS_ERR(tz)) {
			if (!sys->missing_warned)
				dev_warn(sys->dev,
					 "thermal zone %s is not registered yet\n",
					 sys->listener[i].name);
			sys->missing_warned = true;
			goto out;
		}

		ret = thermal_zone_get_temp(tz, &sys->listener[i].temp);
		if (ret) {
			dev_dbg(sys->dev, "failed to read %s: %d\n",
				sys->listener[i].name, ret);
			goto out;
		}
	}
	sys->missing_warned = false;

	lenovo_sys_temp_compute(sys);

out:
	schedule_delayed_work(&sys->work, msecs_to_jiffies(5000));
}

static int lenovo_sys_temp_probe(struct platform_device *pdev)
{
	struct lenovo_sys_temp_dev *sys;
	struct device_node *node = pdev->dev.of_node;
	int num_sensors, num_listeners, i, ret, registered = 0;

	num_sensors = of_property_count_strings(node, "lenovo,temperature-names");
	if (num_sensors <= 0)
		return dev_err_probe(&pdev->dev, -EINVAL,
				     "lenovo,temperature-names is missing\n");

	num_listeners = of_property_count_strings(node,
						  "lenovo,sensor-listener-names");
	if (num_listeners <= 0)
		return dev_err_probe(&pdev->dev, -EINVAL,
				     "lenovo,sensor-listener-names is missing\n");

	sys = devm_kzalloc(&pdev->dev, sizeof(*sys), GFP_KERNEL);
	if (!sys)
		return -ENOMEM;

	sys->dev = &pdev->dev;
	mutex_init(&sys->lock);
	sys->num_sensors = num_sensors;
	sys->num_listeners = num_listeners;
	sys->sensor = devm_kcalloc(&pdev->dev, num_sensors, sizeof(*sys->sensor),
				   GFP_KERNEL);
	sys->listener = devm_kcalloc(&pdev->dev, num_listeners,
				     sizeof(*sys->listener), GFP_KERNEL);
	if (!sys->sensor || !sys->listener)
		return -ENOMEM;

	for (i = 0; i < num_listeners; i++) {
		ret = of_property_read_string_index(node,
						    "lenovo,sensor-listener-names",
						    i, &sys->listener[i].name);
		if (ret)
			return dev_err_probe(&pdev->dev, ret,
					     "failed to read listener %d\n", i);
	}

	for (i = 0; i < num_sensors; i++) {
		struct thermal_zone_device *tz;

		ret = of_property_read_string_index(node,
						    "lenovo,temperature-names",
						    i, &sys->sensor[i].name);
		if (ret)
			goto err_unregister;

		sys->sensor[i].sys = sys;
		tz = thermal_zone_device_register_with_trips(sys->sensor[i].name,
							     NULL, 0,
							     &sys->sensor[i],
							     &lenovo_sys_temp_ops,
							     NULL, 0, 0);
		if (IS_ERR(tz)) {
			ret = PTR_ERR(tz);
			dev_err(&pdev->dev, "failed to register %s: %d\n",
				sys->sensor[i].name, ret);
			goto err_unregister;
		}

		ret = thermal_zone_device_enable(tz);
		if (ret) {
			thermal_zone_device_unregister(tz);
			dev_err(&pdev->dev, "failed to enable %s: %d\n",
				sys->sensor[i].name, ret);
			goto err_unregister;
		}

		sys->sensor[i].tz_dev = tz;
		registered++;
	}

	platform_set_drvdata(pdev, sys);
	INIT_DELAYED_WORK(&sys->work, lenovo_sys_temp_work);
	schedule_delayed_work(&sys->work, HZ);
	return 0;

err_unregister:
	for (i = 0; i < registered; i++)
		thermal_zone_device_unregister(sys->sensor[i].tz_dev);
	return ret;
}

static void lenovo_sys_temp_remove(struct platform_device *pdev)
{
	struct lenovo_sys_temp_dev *sys = platform_get_drvdata(pdev);
	int i;

	disable_delayed_work_sync(&sys->work);
	for (i = 0; i < sys->num_sensors; i++)
		thermal_zone_device_unregister(sys->sensor[i].tz_dev);
}

static const struct of_device_id lenovo_sys_temp_match[] = {
	{ .compatible = "lenovo,sys-temp" },
	{ }
};
MODULE_DEVICE_TABLE(of, lenovo_sys_temp_match);

static struct platform_driver lenovo_sys_temp_driver = {
	.probe = lenovo_sys_temp_probe,
	.remove = lenovo_sys_temp_remove,
	.driver = {
		.name = "lenovo_sys_temp",
		.of_match_table = lenovo_sys_temp_match,
	},
};
module_platform_driver(lenovo_sys_temp_driver);

MODULE_DESCRIPTION("Lenovo TB520FU skin temperature estimate");
MODULE_LICENSE("GPL");
