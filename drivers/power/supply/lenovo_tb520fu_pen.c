// SPDX-License-Identifier: GPL-2.0-only
/*
 * Lenovo Yoga Tab Plus (TB520FU) pen dock.
 *
 * The pen charges wirelessly while it sits on the tablet edge. The ADSP
 * charger firmware owns the Qi transmitter and talks to the pen; the kernel
 * tells it when a Hall switch sees the pen, raises the transmitter enable
 * line, and reads the pen's level, charging state and Bluetooth address back
 * through the vendor "HQ" property opcodes of the battery manager service.
 */
#define pr_fmt(fmt) KBUILD_MODNAME ": " fmt

#include <linux/completion.h>
#include <linux/etherdevice.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/input.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/power_supply.h>
#include <linux/slab.h>
#include <linux/soc/qcom/pdr.h>
#include <linux/soc/qcom/pmic_glink.h>
#include <linux/spinlock.h>
#include <linux/string_choices.h>
#include <linux/workqueue.h>

#define PEN_NAME		"tb520fu-pen"
#define PEN_ACK_MS		1000
#define PEN_SETTLE_MS		1500
#define PEN_SEARCH_MS		2000
#define PEN_QUIET_MS		30000
#define PEN_POLL_MS		60000
#define PEN_MISSES		3

#define BATTMGR_NOTIFICATION	0x07
#define HQ_PROPERTY_GET		0x60
#define HQ_PROPERTY_SET		0x61
#define HQ_NOTIFY_PEN		0x65

#define HQ_PEN_CHARGE_STATE	0x2b
#define HQ_PEN_LEVEL		0x2c
#define HQ_PEN_TX_ENABLE	0x2d
#define HQ_PEN_TX_IIN		0x2f
#define HQ_PEN_MAC_LOW		0x30
#define HQ_PEN_MAC_HIGH		0x31

#define PEN_HALL_1		BIT(0)
#define PEN_HALL_2		BIT(1)

enum pen_charge_state {
	PEN_NOT_CHARGING,
	PEN_CHARGING,
	PEN_FULL,
	PEN_HOT,
	PEN_COLD,
	PEN_BATTERY_LOW,
	PEN_UNKNOWN,
};

static const char * const pen_charge_names[] = {
	"not-charging", "charging", "full", "hot", "cold", "battery-low",
	"unknown",
};

struct pen_request {
	struct pmic_glink_hdr hdr;
	__le32 battery;
	__le32 property;
	__le32 value;
};

struct pen_response {
	struct pmic_glink_hdr hdr;
	__le32 property;
	__le32 value;
	__le32 result;
};

struct pen_notification {
	struct pmic_glink_hdr hdr;
	__le32 notification;
};

struct tb_pen {
	struct device *dev;
	struct pmic_glink_client *glink;
	struct power_supply *psy;
	struct input_dev *idev;
	struct gpio_desc *enable;
	struct gpio_descs *hall_gpios;
	int *hall_irqs;
	unsigned int num_hall_irqs;

	struct mutex lock;		/* serialises requests and pen state */
	struct mutex hall_lock;		/* serialises Hall GPIO scans and SW_PEN_INSERTED */
	spinlock_t ack_lock;		/* protects the fields up to "halls" */
	struct completion ack;
	bool up, stopping, waiting;
	u32 wait_opcode, wait_property;
	u32 reply_value, reply_result;
	unsigned long halls;
	unsigned long quiet_until;

	struct work_struct dock_work;
	struct delayed_work refresh_work;

	bool docked, tx_on, present;
	u32 level, charge_state, tx_iin;
	u32 raw_level, raw_state;
	u8 mac[ETH_ALEN];
	char serial[18];
	u32 notifications, refreshes, misses;
	int last_error;
};

static DEFINE_MUTEX(pen_instance_lock);
static struct tb_pen *pen_instance;

static bool charge = true;

static void pen_kick(struct tb_pen *pen)
{
	unsigned long flags;

	spin_lock_irqsave(&pen->ack_lock, flags);
	if (!pen->stopping)
		queue_work(system_dfl_wq, &pen->dock_work);
	spin_unlock_irqrestore(&pen->ack_lock, flags);
}

static int pen_charge_set(const char *val, const struct kernel_param *kp)
{
	int ret;

	mutex_lock(&pen_instance_lock);
	ret = param_set_bool(val, kp);
	if (!ret && pen_instance)
		pen_kick(pen_instance);
	mutex_unlock(&pen_instance_lock);
	return ret;
}

static const struct kernel_param_ops pen_charge_ops = {
	.set = pen_charge_set,
	.get = param_get_bool,
};
module_param_cb(charge, &pen_charge_ops, &charge, 0644);
MODULE_PARM_DESC(charge, "Charge the pen while it is docked (default on)");

static void pen_callback(const void *data, size_t len, void *priv)
{
	const struct pen_notification *notification = data;
	const struct pen_response *resp = data;
	struct tb_pen *pen = priv;
	unsigned long flags;
	u32 opcode;

	if (len < sizeof(resp->hdr))
		return;
	opcode = le32_to_cpu(resp->hdr.opcode);

	spin_lock_irqsave(&pen->ack_lock, flags);
	if (opcode == BATTMGR_NOTIFICATION) {
		if (len == sizeof(*notification) && !pen->stopping &&
		    (le32_to_cpu(notification->notification) & 0xff) == HQ_NOTIFY_PEN) {
			unsigned long delay = 0;

			/* The firmware repeats this about once a second. */
			if (time_before(jiffies, pen->quiet_until))
				delay = pen->quiet_until - jiffies;
			pen->notifications++;
			mod_delayed_work(system_dfl_wq, &pen->refresh_work,
					 delay);
		}
	} else if ((opcode == HQ_PROPERTY_GET || opcode == HQ_PROPERTY_SET) &&
		   len == sizeof(*resp) && pen->waiting &&
		   pen->wait_opcode == opcode &&
		   pen->wait_property == le32_to_cpu(resp->property)) {
		pen->reply_value = le32_to_cpu(resp->value);
		pen->reply_result = le32_to_cpu(resp->result);
		pen->waiting = false;
		complete(&pen->ack);
	}
	spin_unlock_irqrestore(&pen->ack_lock, flags);
}

static void pen_transport(void *priv, int state)
{
	struct tb_pen *pen = priv;
	unsigned long flags;

	spin_lock_irqsave(&pen->ack_lock, flags);
	pen->up = state == SERVREG_SERVICE_STATE_UP;
	if (!pen->stopping)
		queue_work(system_dfl_wq, &pen->dock_work);
	spin_unlock_irqrestore(&pen->ack_lock, flags);
}

static int pen_request(struct tb_pen *pen, u32 opcode, u32 property, u32 value,
		       u32 *out)
{
	struct pen_request req = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(opcode),
		.property = cpu_to_le32(property),
		.value = cpu_to_le32(value),
	};
	unsigned long flags;
	int ret;

	lockdep_assert_held(&pen->lock);

	spin_lock_irqsave(&pen->ack_lock, flags);
	if (!pen->up) {
		spin_unlock_irqrestore(&pen->ack_lock, flags);
		return -ENOTCONN;
	}
	reinit_completion(&pen->ack);
	pen->wait_opcode = opcode;
	pen->wait_property = property;
	pen->waiting = true;
	spin_unlock_irqrestore(&pen->ack_lock, flags);

	ret = pmic_glink_send(pen->glink, &req, sizeof(req));
	if (!ret && !wait_for_completion_timeout(&pen->ack,
						 msecs_to_jiffies(PEN_ACK_MS)))
		ret = -ETIMEDOUT;

	spin_lock_irqsave(&pen->ack_lock, flags);
	pen->waiting = false;
	if (!ret && pen->reply_result)
		ret = -EIO;
	if (!ret && out)
		*out = pen->reply_value;
	spin_unlock_irqrestore(&pen->ack_lock, flags);

	return ret;
}

static void pen_forget(struct tb_pen *pen)
{
	pen->present = false;
	pen->level = 0;
	pen->charge_state = PEN_NOT_CHARGING;
	pen->tx_iin = 0;
	memset(pen->mac, 0, sizeof(pen->mac));
	pen->serial[0] = '\0';
}

static void pen_dock_work(struct work_struct *work)
{
	struct tb_pen *pen = container_of(work, struct tb_pen, dock_work);
	unsigned long flags;
	bool docked, up, want;
	int ret;

	spin_lock_irqsave(&pen->ack_lock, flags);
	docked = pen->halls;
	up = pen->up;
	spin_unlock_irqrestore(&pen->ack_lock, flags);

	mutex_lock(&pen->lock);
	pen->docked = docked;
	want = docked && up && charge;
	if (!up) {
		/* The charger firmware restarted and forgot the transmitter. */
		gpiod_set_value_cansleep(pen->enable, 0);
		pen->tx_on = false;
	} else if (want != pen->tx_on) {
		gpiod_set_value_cansleep(pen->enable, want);
		ret = pen_request(pen, HQ_PROPERTY_SET, HQ_PEN_TX_ENABLE, want,
				  NULL);
		if (ret) {
			dev_warn(pen->dev, "transmitter %s request failed: %d\n",
				 str_on_off(want), ret);
			pen->last_error = ret;
			gpiod_set_value_cansleep(pen->enable, 0);
			want = false;
		}
		pen->tx_on = want;
	}
	mutex_unlock(&pen->lock);

	spin_lock_irqsave(&pen->ack_lock, flags);
	if (!pen->stopping)
		mod_delayed_work(system_dfl_wq, &pen->refresh_work,
				 docked ? msecs_to_jiffies(PEN_SETTLE_MS) : 0);
	spin_unlock_irqrestore(&pen->ack_lock, flags);
}

static const struct power_supply_desc pen_psy_desc;

/*
 * The supply exists only while a pen is on the dock, so userspace sees it
 * appear with valid data and disappear when the pen is taken away. It carries
 * no serial number on purpose: UPower merges supplies whose serial equals a
 * Bluetooth address with the BlueZ battery of that device and then loses the
 * BlueZ one, which would hide the pen's battery level while it is undocked.
 */
static void pen_publish(struct tb_pen *pen, bool present, bool changed)
{
	struct power_supply_config cfg = { .drv_data = pen };
	struct power_supply *psy;

	if (present && !pen->psy) {
		psy = power_supply_register(pen->dev, &pen_psy_desc, &cfg);
		if (IS_ERR(psy)) {
			dev_warn(pen->dev, "power supply: %pe\n", psy);
			return;
		}
		pen->psy = psy;
	} else if (!present && pen->psy) {
		power_supply_unregister(pen->psy);
		pen->psy = NULL;
	} else if (pen->psy && changed) {
		power_supply_changed(pen->psy);
	}
}

static int pen_read(struct tb_pen *pen)
{
	u32 low, high, level, state, iin;
	u8 mac[ETH_ALEN];
	int ret;

	ret = pen_request(pen, HQ_PROPERTY_GET, HQ_PEN_LEVEL, 0, &level);
	if (ret)
		return ret;
	ret = pen_request(pen, HQ_PROPERTY_GET, HQ_PEN_CHARGE_STATE, 0, &state);
	if (ret)
		return ret;
	ret = pen_request(pen, HQ_PROPERTY_GET, HQ_PEN_TX_IIN, 0, &iin);
	if (ret)
		return ret;

	if (!pen->present) {
		ret = pen_request(pen, HQ_PROPERTY_GET, HQ_PEN_MAC_LOW, 0, &low);
		if (ret)
			return ret;
		ret = pen_request(pen, HQ_PROPERTY_GET, HQ_PEN_MAC_HIGH, 0,
				  &high);
		if (ret)
			return ret;

		/* Three address bytes per property. */
		mac[0] = high >> 16;
		mac[1] = high >> 8;
		mac[2] = high;
		mac[3] = low >> 16;
		mac[4] = low >> 8;
		mac[5] = low;
		if (is_zero_ether_addr(mac))
			return -ENODEV;
		ether_addr_copy(pen->mac, mac);
		snprintf(pen->serial, sizeof(pen->serial), "%pM", pen->mac);
		pen->present = true;
	}

	pen->raw_level = level;
	pen->raw_state = state;
	pen->level = min(level, 100U);
	pen->charge_state = state < PEN_UNKNOWN ? state : PEN_UNKNOWN;
	pen->tx_iin = iin;
	return 0;
}

static void pen_refresh_work(struct work_struct *work)
{
	struct tb_pen *pen = container_of(to_delayed_work(work), struct tb_pen,
					  refresh_work);
	bool docked, present, changed;
	u32 level, state;
	unsigned long flags, next;
	int ret;

	mutex_lock(&pen->lock);
	docked = pen->docked;
	level = pen->level;
	state = pen->charge_state;
	pen->refreshes++;
	if (!docked) {
		pen->misses = 0;
		pen_forget(pen);
	} else {
		ret = pen_read(pen);
		if (!ret) {
			pen->misses = 0;
		} else {
			if (ret != -ENODEV)
				pen->last_error = ret;
			if (++pen->misses >= PEN_MISSES)
				pen_forget(pen);
		}
	}
	present = pen->present;
	changed = level != pen->level || state != pen->charge_state;
	mutex_unlock(&pen->lock);

	pen_publish(pen, present, changed);

	next = msecs_to_jiffies(present ? PEN_POLL_MS : PEN_SEARCH_MS);
	spin_lock_irqsave(&pen->ack_lock, flags);
	pen->quiet_until = jiffies +
		msecs_to_jiffies(present ? PEN_QUIET_MS : PEN_SEARCH_MS / 4);
	if (docked && !pen->stopping)
		mod_delayed_work(system_dfl_wq, &pen->refresh_work, next);
	spin_unlock_irqrestore(&pen->ack_lock, flags);
}

static enum power_supply_property pen_props[] = {
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_SCOPE,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
};

static int pen_get_property(struct power_supply *psy,
			    enum power_supply_property psp,
			    union power_supply_propval *val)
{
	struct tb_pen *pen = power_supply_get_drvdata(psy);
	int ret = 0;

	mutex_lock(&pen->lock);
	switch (psp) {
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = pen->present;
		break;
	case POWER_SUPPLY_PROP_STATUS:
		if (!pen->present)
			val->intval = POWER_SUPPLY_STATUS_UNKNOWN;
		else if (pen->charge_state == PEN_CHARGING)
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		else if (pen->charge_state == PEN_FULL)
			val->intval = POWER_SUPPLY_STATUS_FULL;
		else if (pen->charge_state == PEN_UNKNOWN)
			val->intval = POWER_SUPPLY_STATUS_UNKNOWN;
		else
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	case POWER_SUPPLY_PROP_CAPACITY:
		if (pen->present)
			val->intval = pen->level;
		else
			ret = -ENODATA;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		if (!pen->present)
			val->intval = POWER_SUPPLY_HEALTH_UNKNOWN;
		else if (pen->charge_state == PEN_HOT)
			val->intval = POWER_SUPPLY_HEALTH_OVERHEAT;
		else if (pen->charge_state == PEN_COLD)
			val->intval = POWER_SUPPLY_HEALTH_COLD;
		else
			val->intval = POWER_SUPPLY_HEALTH_GOOD;
		break;
	case POWER_SUPPLY_PROP_SCOPE:
		val->intval = POWER_SUPPLY_SCOPE_DEVICE;
		break;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = "Tab Pen Pro";
		break;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "Lenovo";
		break;
	default:
		ret = -EINVAL;
		break;
	}
	mutex_unlock(&pen->lock);
	return ret;
}

static const struct power_supply_desc pen_psy_desc = {
	.name = PEN_NAME,
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = pen_props,
	.num_properties = ARRAY_SIZE(pen_props),
	.get_property = pen_get_property,
};

static ssize_t status_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct tb_pen *pen = dev_get_drvdata(dev);
	unsigned long flags, halls;
	ssize_t count;
	bool up;

	spin_lock_irqsave(&pen->ack_lock, flags);
	halls = pen->halls;
	up = pen->up;
	spin_unlock_irqrestore(&pen->ack_lock, flags);

	mutex_lock(&pen->lock);
	count = sysfs_emit(buf,
		"transport_up=%u hall1=%u hall2=%u docked=%u charge=%u transmitter=%u enable_gpio=%d\n"
		"present=%u level=%u charge_state=%s tx_iin=%u address=%s\n"
		"raw_level=%u raw_state=%u notifications=%u refreshes=%u last_error=%d\n",
		up, !!(halls & PEN_HALL_1), !!(halls & PEN_HALL_2), pen->docked,
		charge, pen->tx_on, gpiod_get_value_cansleep(pen->enable),
		pen->present, pen->level, pen_charge_names[pen->charge_state],
		pen->tx_iin, pen->serial[0] ? pen->serial : "none",
		pen->raw_level, pen->raw_state, pen->notifications,
		pen->refreshes, pen->last_error);
	mutex_unlock(&pen->lock);
	return count;
}
static DEVICE_ATTR(status, 0400, status_show, NULL);

static struct attribute *pen_attrs[] = {
	&dev_attr_status.attr,
	NULL,
};
ATTRIBUTE_GROUPS(pen);

/*
 * Hall magnets are owned by this driver (hall-gpios). Either asserted
 * line means the pen is on the dock. gpio-keys keeps SW_LID for the
 * keyboard cover on TLMM 200 and must not steal these pins.
 */
static void pen_hall_scan(struct tb_pen *pen)
{
	unsigned long halls = 0, flags;
	unsigned int i;
	int value;
	bool err = false;

	if (!pen->hall_gpios)
		return;

	mutex_lock(&pen->hall_lock);
	for (i = 0; i < pen->hall_gpios->ndescs; i++) {
		value = gpiod_get_value_cansleep(pen->hall_gpios->desc[i]);
		if (value < 0) {
			dev_err_ratelimited(pen->dev,
					    "hall%d read failed: %d\n",
					    i, value);
			err = true;
			break;
		}
		if (value)
			halls |= BIT(i);
	}

	/* Keep the previous mask if any GPIO read failed. */
	if (err) {
		mutex_unlock(&pen->hall_lock);
		return;
	}

	spin_lock_irqsave(&pen->ack_lock, flags);
	pen->halls = halls;
	if (!pen->stopping)
		queue_work(system_dfl_wq, &pen->dock_work);
	spin_unlock_irqrestore(&pen->ack_lock, flags);

	if (pen->idev) {
		input_report_switch(pen->idev, SW_PEN_INSERTED, !!halls);
		input_sync(pen->idev);
	}
	mutex_unlock(&pen->hall_lock);
}

static irqreturn_t pen_hall_irq(int irq, void *data)
{
	pen_hall_scan(data);
	return IRQ_HANDLED;
}

static void pen_quiesce(struct tb_pen *pen)
{
	unsigned long flags;

	spin_lock_irqsave(&pen->ack_lock, flags);
	pen->stopping = true;
	spin_unlock_irqrestore(&pen->ack_lock, flags);
	cancel_work_sync(&pen->dock_work);
	cancel_delayed_work_sync(&pen->refresh_work);

	mutex_lock(&pen->lock);
	if (pen->tx_on) {
		gpiod_set_value_cansleep(pen->enable, 0);
		pen_request(pen, HQ_PROPERTY_SET, HQ_PEN_TX_ENABLE, 0, NULL);
		pen->tx_on = false;
	}
	pen_forget(pen);
	mutex_unlock(&pen->lock);
	pen_publish(pen, false, false);
}

static void pen_devm_stop(void *data)
{
	pen_quiesce(data);
}

static int pen_setup_input(struct tb_pen *pen)
{
	struct device *dev = pen->dev;
	struct input_dev *idev;
	int ret;

	idev = devm_input_allocate_device(dev);
	if (!idev)
		return -ENOMEM;
	idev->name = "Lenovo Tab Pen Dock";
	idev->phys = "tb520fu-pen/input0";
	idev->id.bustype = BUS_HOST;
	idev->id.vendor = 0x17ef;
	idev->id.product = 0x520f;
	input_set_capability(idev, EV_SW, SW_PEN_INSERTED);
	ret = input_register_device(idev);
	if (ret)
		return ret;
	pen->idev = idev;
	return 0;
}

static int pen_request_hall_irqs(struct tb_pen *pen)
{
	struct device *dev = pen->dev;
	struct gpio_descs *halls = pen->hall_gpios;
	int i, irq, ret;

	pen->hall_irqs = devm_kcalloc(dev, halls->ndescs,
				      sizeof(*pen->hall_irqs), GFP_KERNEL);
	if (!pen->hall_irqs)
		return -ENOMEM;

	for (i = 0; i < halls->ndescs; i++) {
		irq = gpiod_to_irq(halls->desc[i]);
		if (irq < 0)
			return dev_err_probe(dev, irq, "hall%d irq\n", i);
		ret = devm_request_threaded_irq(dev, irq, NULL, pen_hall_irq,
						IRQF_ONESHOT |
						IRQF_TRIGGER_RISING |
						IRQF_TRIGGER_FALLING,
						"tb520fu-pen-hall", pen);
		if (ret)
			return dev_err_probe(dev, ret, "hall%d request\n", i);
		pen->hall_irqs[i] = irq;
		pen->num_hall_irqs = i + 1;
	}
	return 0;
}

static int pen_suspend(struct device *dev)
{
	struct tb_pen *pen = dev_get_drvdata(dev);
	unsigned int i;

	if (device_may_wakeup(dev)) {
		for (i = 0; i < pen->num_hall_irqs; i++)
			enable_irq_wake(pen->hall_irqs[i]);
	}

	return 0;
}

static int pen_resume(struct device *dev)
{
	struct tb_pen *pen = dev_get_drvdata(dev);
	unsigned int i;

	if (device_may_wakeup(dev)) {
		for (i = 0; i < pen->num_hall_irqs; i++)
			disable_irq_wake(pen->hall_irqs[i]);
	}

	pen_hall_scan(pen);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(pen_pm_ops, pen_suspend, pen_resume);

static int pen_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct tb_pen *pen;
	int ret;

	pen = devm_kzalloc(dev, sizeof(*pen), GFP_KERNEL);
	if (!pen)
		return -ENOMEM;
	pen->dev = dev;
	mutex_init(&pen->lock);
	mutex_init(&pen->hall_lock);
	spin_lock_init(&pen->ack_lock);
	init_completion(&pen->ack);
	INIT_WORK(&pen->dock_work, pen_dock_work);
	INIT_DELAYED_WORK(&pen->refresh_work, pen_refresh_work);
	platform_set_drvdata(pdev, pen);

	pen->enable = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(pen->enable))
		return dev_err_probe(dev, PTR_ERR(pen->enable), "enable GPIO\n");

	pen->hall_gpios = devm_gpiod_get_array(dev, "hall", GPIOD_IN);
	if (IS_ERR(pen->hall_gpios))
		return dev_err_probe(dev, PTR_ERR(pen->hall_gpios), "hall GPIOs\n");

	ret = pen_setup_input(pen);
	if (ret)
		return ret;

	pen->glink = devm_pmic_glink_client_alloc(dev, PMIC_GLINK_OWNER_BATTMGR,
						  pen_callback, pen_transport,
						  pen);
	if (IS_ERR(pen->glink))
		return PTR_ERR(pen->glink);

	/*
	 * Register teardown before enabling glink callbacks or Hall IRQs:
	 * devm unwinds in LIFO order, so Hall IRQs are freed first, then
	 * pen_devm_stop() sets stopping and cancels all works while glink
	 * and idev are still live, before glink/idev/GPIOs/pen are released.
	 */
	ret = devm_add_action_or_reset(dev, pen_devm_stop, pen);
	if (ret)
		return ret;

	pmic_glink_client_register(pen->glink);

	ret = pen_request_hall_irqs(pen);
	if (ret)
		return ret;

	device_init_wakeup(dev, true);
	pen_hall_scan(pen);

	mutex_lock(&pen_instance_lock);
	pen_instance = pen;
	mutex_unlock(&pen_instance_lock);

	dev_info(dev, "pen dock ready\n");
	return 0;
}

static void pen_shutdown(struct platform_device *pdev)
{
	struct tb_pen *pen = platform_get_drvdata(pdev);

	pen_quiesce(pen);
}

static void pen_remove(struct platform_device *pdev)
{
	struct tb_pen *pen = platform_get_drvdata(pdev);

	mutex_lock(&pen_instance_lock);
	if (pen_instance == pen)
		pen_instance = NULL;
	mutex_unlock(&pen_instance_lock);
}

static const struct of_device_id pen_of_match[] = {
	{ .compatible = "lenovo,tb520fu-pen-charger" },
	{ }
};
MODULE_DEVICE_TABLE(of, pen_of_match);

static struct platform_driver pen_driver = {
	.probe = pen_probe,
	.remove = pen_remove,
	.shutdown = pen_shutdown,
	.driver = {
		.name = PEN_NAME,
		.of_match_table = pen_of_match,
		.dev_groups = pen_groups,
		.pm = pm_sleep_ptr(&pen_pm_ops),
	},
};
module_platform_driver(pen_driver);

MODULE_DESCRIPTION("Lenovo Yoga Tab Plus (TB520FU) pen dock charger");
MODULE_LICENSE("GPL");
