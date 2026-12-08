// SPDX-License-Identifier: GPL-2.0-only
/*
 * Stock Lenovo thermal-control sysfs node.
 *
 * Userspace on the tablet writes a control string and reads it back from
 * /sys/devices/system/cpu/cpu0/thermal/control. The node does not itself
 * change cooling; it is the interface the stock userspace already uses.
 */

#include <linux/cpu.h>
#include <linux/kobject.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysfs.h>

#define LENOVO_THERMAL_CONTROL_MAX 128

struct lenovo_thermal_control {
	struct mutex lock;
	char control[LENOVO_THERMAL_CONTROL_MAX];
	struct kobject *kobj;
};

static struct lenovo_thermal_control *control_info;

static ssize_t control_show(struct kobject *kobj, struct kobj_attribute *attr,
			    char *buf)
{
	ssize_t len;

	mutex_lock(&control_info->lock);
	len = sysfs_emit(buf, "%s\n", control_info->control);
	mutex_unlock(&control_info->lock);

	return len;
}

static ssize_t control_store(struct kobject *kobj, struct kobj_attribute *attr,
			     const char *buf, size_t count)
{
	size_t len = min(count, sizeof(control_info->control) - 1);

	mutex_lock(&control_info->lock);
	memcpy(control_info->control, buf, len);
	control_info->control[len] = '\0';
	if (len && control_info->control[len - 1] == '\n')
		control_info->control[len - 1] = '\0';
	mutex_unlock(&control_info->lock);

	sysfs_notify(control_info->kobj, NULL, "control");
	return count;
}

static struct kobj_attribute control_attr =
	__ATTR(control, 0600, control_show, control_store);

static struct attribute *control_attrs[] = {
	&control_attr.attr,
	NULL,
};
ATTRIBUTE_GROUPS(control);

static int __init lenovo_thermal_control_init(void)
{
	struct device *cpu;
	int ret;

	cpu = get_cpu_device(0);
	if (!cpu)
		return -ENODEV;

	control_info = kzalloc(sizeof(*control_info), GFP_KERNEL);
	if (!control_info)
		return -ENOMEM;

	mutex_init(&control_info->lock);

	control_info->kobj = kobject_create_and_add("thermal", &cpu->kobj);
	if (!control_info->kobj) {
		kfree(control_info);
		return -ENOMEM;
	}

	ret = sysfs_create_group(control_info->kobj, &control_group);
	if (ret) {
		kobject_put(control_info->kobj);
		kfree(control_info);
		control_info = NULL;
	}

	return ret;
}

static void __exit lenovo_thermal_control_exit(void)
{
	if (!control_info)
		return;

	sysfs_remove_group(control_info->kobj, &control_group);
	kobject_put(control_info->kobj);
	kfree(control_info);
}

module_init(lenovo_thermal_control_init);
module_exit(lenovo_thermal_control_exit);

MODULE_DESCRIPTION("Lenovo thermal control sysfs node");
MODULE_LICENSE("GPL");
