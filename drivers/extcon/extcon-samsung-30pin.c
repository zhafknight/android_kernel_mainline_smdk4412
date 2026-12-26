// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung 30-pin connector: dock, HDTV adapter, line out and USB host adapter
 * detection
 */

#include <linux/delay.h>
#include <linux/devm-helpers.h>
#include <linux/extcon-provider.h>
#include <linux/extcon/extcon-samsung-30pin.h>
#include <linux/gpio/consumer.h>
#include <linux/iio/consumer.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/workqueue.h>

#define DEBOUNCE_MS		200
#define ADC_SAMPLES		5
#define ADC_INTERVAL_MS		20
#define ADC_JACK_3POLE_MIN	1100
#define ADC_JACK_3POLE_MAX	1400
#define ADC_JACK_4POLE_MIN	1600
#define ADC_JACK_4POLE_MAX	2350
#define ADC_OTG_MIN		2450
#define ADC_OTG_MAX		2850
#define KEYBOARD_POWER_MS	200
#define VBUS_RETRIES		10

struct sec30pin {
	struct device *dev;
	struct extcon_dev *edev;
	struct input_dev *input;
	struct sec30pin_keyboard *kbd;
	struct gpio_desc *acc_gpio;
	struct gpio_desc *dock_gpio;
	struct gpio_desc *vbus_en_gpio;
	struct gpio_desc *vbus_ok_gpio;
	struct iio_channel *adc;
	struct delayed_work work;
	struct mutex lock;
	int acc_irq;
	int dock_irq;
	bool acc;
	bool dock;
	bool vbus;
	bool host;
	bool otg;
	bool force_host;
	bool kbd_dock;
	bool kbd_host;
};

static const unsigned int sec30pin_cables[] = {
	EXTCON_USB_HOST,
	EXTCON_DISP_MHL,
	EXTCON_DOCK,
	EXTCON_NONE,
};

static void sec30pin_vbus(struct sec30pin *con, bool on)
{
	int i;

	if (con->vbus == on)
		return;

	con->vbus = on;
	gpiod_set_value_cansleep(con->vbus_en_gpio, on);
	if (!on)
		return;

	/* an inrush trip latches the load switch off until it is cycled */
	for (i = 0; i < VBUS_RETRIES; i++) {
		usleep_range(2000, 3000);
		if (gpiod_get_value_cansleep(con->vbus_ok_gpio))
			return;
		gpiod_set_value_cansleep(con->vbus_en_gpio, 0);
		msleep(20);
		gpiod_set_value_cansleep(con->vbus_en_gpio, 1);
	}

	msleep(20);
	if (!gpiod_get_value_cansleep(con->vbus_ok_gpio)) {
		dev_err(con->dev, "accessory 5V overcurrent, switched off\n");
		gpiod_set_value_cansleep(con->vbus_en_gpio, 0);
		con->vbus = false;
	}
}

static void sec30pin_set_host(struct sec30pin *con, bool on)
{
	if (con->host == on)
		return;

	con->host = on;
	dev_info(con->dev, "USB host %s\n", on ? "on" : "off");

	if (!on)
		sec30pin_vbus(con, con->kbd_dock);
	extcon_set_state_sync(con->edev, EXTCON_USB_HOST, on);
	if (on)
		sec30pin_vbus(con, true);
}

static int sec30pin_read_id(struct sec30pin *con)
{
	int i, ret, val = 0;

	if (!con->adc)
		return -ENODEV;

	for (i = 0; i < ADC_SAMPLES; i++) {
		msleep(ADC_INTERVAL_MS);
		ret = iio_read_channel_raw(con->adc, &val);
		if (ret < 0)
			return ret;
	}

	return val;
}

static bool sec30pin_id_is_jack(int id)
{
	return (id > ADC_JACK_3POLE_MIN && id < ADC_JACK_3POLE_MAX) ||
	       (id > ADC_JACK_4POLE_MIN && id < ADC_JACK_4POLE_MAX);
}

static void sec30pin_update_accessory(struct sec30pin *con, bool acc)
{
	bool jack = false;
	int id;

	con->acc = acc;
	con->otg = false;

	if (acc) {
		id = sec30pin_read_id(con);
		dev_info(con->dev, "accessory attached, id %d\n", id);
		con->otg = id >= ADC_OTG_MIN && id <= ADC_OTG_MAX;
		jack = sec30pin_id_is_jack(id);
	} else {
		dev_info(con->dev, "accessory detached\n");
	}

	input_report_switch(con->input, SW_LINEOUT_INSERT, jack);
	input_sync(con->input);
}

/* A keyboard dock introduces itself on the UART when it is powered up */
static bool sec30pin_probe_keyboard(struct sec30pin *con)
{
	if (!con->kbd)
		return false;

	WRITE_ONCE(con->kbd_host, false);
	sec30pin_vbus(con, false);
	if (con->kbd->open(con->kbd))
		goto out;

	msleep(KEYBOARD_POWER_MS);
	sec30pin_vbus(con, true);
	if (con->kbd->identify(con->kbd))
		return true;

	con->kbd->close(con->kbd);
out:
	sec30pin_vbus(con, con->host);
	return false;
}

static void sec30pin_update_dock(struct sec30pin *con, bool dock)
{
	bool desk;

	con->dock = dock;

	if (dock) {
		con->kbd_dock = sec30pin_probe_keyboard(con);
		if (con->kbd_dock) {
			input_report_key(con->input, KEY_WAKEUP, 1);
			input_sync(con->input);
			input_report_key(con->input, KEY_WAKEUP, 0);
			input_sync(con->input);
		}
	} else if (con->kbd_dock) {
		con->kbd->close(con->kbd);
		con->kbd_dock = false;
		con->kbd_host = false;
		sec30pin_vbus(con, con->host);
	}

	desk = dock && !con->kbd_dock;
	dev_info(con->dev, "%s\n", con->kbd_dock ? "keyboard dock attached" :
		 desk ? "dock attached" : "dock detached");
	extcon_set_state_sync(con->edev, EXTCON_DISP_MHL, desk);
	extcon_set_state_sync(con->edev, EXTCON_DOCK, desk);
}

static void sec30pin_work(struct work_struct *work)
{
	struct sec30pin *con = container_of(to_delayed_work(work),
					    struct sec30pin, work);
	bool acc, dock;

	mutex_lock(&con->lock);

	acc = gpiod_get_value_cansleep(con->acc_gpio) > 0;
	dock = gpiod_get_value_cansleep(con->dock_gpio) > 0;

	if (acc != con->acc)
		sec30pin_update_accessory(con, acc);

	if (dock != con->dock)
		sec30pin_update_dock(con, dock);

	sec30pin_set_host(con, con->otg || con->force_host ||
			  (con->kbd_dock && READ_ONCE(con->kbd_host)));

	mutex_unlock(&con->lock);
}

int sec30pin_register_keyboard(struct device_node *np,
			       struct sec30pin_keyboard *kbd)
{
	struct platform_device *pdev = of_find_device_by_node(np);
	struct sec30pin *con;

	if (!pdev)
		return -EPROBE_DEFER;

	con = platform_get_drvdata(pdev);
	if (!con) {
		put_device(&pdev->dev);
		return -EPROBE_DEFER;
	}

	mutex_lock(&con->lock);
	kbd->con = con;
	con->kbd = kbd;
	/* look again at a dock that was found before the keyboard driver */
	con->dock = false;
	mutex_unlock(&con->lock);
	mod_delayed_work(system_freezable_wq, &con->work, 3 * HZ);

	return 0;
}
EXPORT_SYMBOL_GPL(sec30pin_register_keyboard);

void sec30pin_unregister_keyboard(struct sec30pin_keyboard *kbd)
{
	struct sec30pin *con = kbd->con;

	mutex_lock(&con->lock);
	if (con->kbd_dock) {
		kbd->close(kbd);
		con->kbd_dock = false;
		con->kbd_host = false;
		sec30pin_vbus(con, con->host);
	}
	con->kbd = NULL;
	mutex_unlock(&con->lock);
	put_device(con->dev);
}
EXPORT_SYMBOL_GPL(sec30pin_unregister_keyboard);

/* Called from the receive path, must not wait for the connector */
void sec30pin_keyboard_set_host(struct sec30pin_keyboard *kbd, bool on)
{
	struct sec30pin *con = kbd->con;

	WRITE_ONCE(con->kbd_host, on);
	mod_delayed_work(system_freezable_wq, &con->work, 0);
}
EXPORT_SYMBOL_GPL(sec30pin_keyboard_set_host);

static irqreturn_t sec30pin_irq(int irq, void *data)
{
	struct sec30pin *con = data;

	pm_wakeup_event(con->dev, DEBOUNCE_MS * 2);
	mod_delayed_work(system_freezable_wq, &con->work,
			 msecs_to_jiffies(DEBOUNCE_MS));

	return IRQ_HANDLED;
}

static ssize_t force_host_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct sec30pin *con = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", con->force_host);
}

static ssize_t force_host_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct sec30pin *con = dev_get_drvdata(dev);
	bool on;
	int ret;

	ret = kstrtobool(buf, &on);
	if (ret)
		return ret;

	mutex_lock(&con->lock);
	if (con->force_host != on) {
		con->force_host = on;
		/* re-read the accessory id when going back to automatic */
		if (!on) {
			con->acc = false;
			sec30pin_set_host(con, false);
		}
	}
	mutex_unlock(&con->lock);
	mod_delayed_work(system_freezable_wq, &con->work, 0);

	return count;
}
static DEVICE_ATTR_RW(force_host);

static struct attribute *sec30pin_attrs[] = {
	&dev_attr_force_host.attr,
	NULL,
};
ATTRIBUTE_GROUPS(sec30pin);

static int sec30pin_request_irq(struct sec30pin *con, struct gpio_desc *gpio,
				const char *name)
{
	int irq = gpiod_to_irq(gpio);
	int ret;

	if (irq < 0)
		return irq;

	ret = devm_request_threaded_irq(con->dev, irq, NULL, sec30pin_irq,
					IRQF_TRIGGER_RISING |
					IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					name, con);

	return ret ? ret : irq;
}

static int sec30pin_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct sec30pin *con;
	int ret;

	con = devm_kzalloc(dev, sizeof(*con), GFP_KERNEL);
	if (!con)
		return -ENOMEM;

	con->dev = dev;
	mutex_init(&con->lock);

	con->acc_gpio = devm_gpiod_get(dev, "accessory", GPIOD_IN);
	if (IS_ERR(con->acc_gpio))
		return dev_err_probe(dev, PTR_ERR(con->acc_gpio), "accessory gpio\n");

	con->dock_gpio = devm_gpiod_get(dev, "dock", GPIOD_IN);
	if (IS_ERR(con->dock_gpio))
		return dev_err_probe(dev, PTR_ERR(con->dock_gpio), "dock gpio\n");

	con->vbus_en_gpio = devm_gpiod_get(dev, "vbus-en", GPIOD_OUT_LOW);
	if (IS_ERR(con->vbus_en_gpio))
		return dev_err_probe(dev, PTR_ERR(con->vbus_en_gpio), "vbus-en gpio\n");

	con->vbus_ok_gpio = devm_gpiod_get(dev, "vbus-ok", GPIOD_IN);
	if (IS_ERR(con->vbus_ok_gpio))
		return dev_err_probe(dev, PTR_ERR(con->vbus_ok_gpio), "vbus-ok gpio\n");

	/* the USB PHY waits for this driver, keep going without the id */
	con->adc = devm_iio_channel_get(dev, NULL);
	if (IS_ERR(con->adc)) {
		if (PTR_ERR(con->adc) == -EPROBE_DEFER)
			return -EPROBE_DEFER;
		dev_err(dev, "no id adc: %pe\n", con->adc);
		con->adc = NULL;
	}

	con->input = devm_input_allocate_device(dev);
	if (!con->input)
		return -ENOMEM;

	con->input->name = "30-pin Connector";
	con->input->id.bustype = BUS_HOST;
	input_set_capability(con->input, EV_SW, SW_LINEOUT_INSERT);
	input_set_capability(con->input, EV_KEY, KEY_WAKEUP);
	ret = input_register_device(con->input);
	if (ret)
		return ret;

	con->edev = devm_extcon_dev_allocate(dev, sec30pin_cables);
	if (IS_ERR(con->edev))
		return PTR_ERR(con->edev);

	ret = devm_extcon_dev_register(dev, con->edev);
	if (ret)
		return ret;

	ret = devm_delayed_work_autocancel(dev, &con->work, sec30pin_work);
	if (ret)
		return ret;

	con->acc_irq = sec30pin_request_irq(con, con->acc_gpio, "30pin-accessory");
	if (con->acc_irq < 0)
		return con->acc_irq;

	con->dock_irq = sec30pin_request_irq(con, con->dock_gpio, "30pin-dock");
	if (con->dock_irq < 0)
		return con->dock_irq;

	device_init_wakeup(dev, true);
	platform_set_drvdata(pdev, con);
	mod_delayed_work(system_freezable_wq, &con->work, 3 * HZ);

	return 0;
}

static void sec30pin_shutdown(struct platform_device *pdev)
{
	struct sec30pin *con = platform_get_drvdata(pdev);

	cancel_delayed_work_sync(&con->work);
	gpiod_set_value_cansleep(con->vbus_en_gpio, 0);
}

static int sec30pin_suspend(struct device *dev)
{
	struct sec30pin *con = dev_get_drvdata(dev);

	if (device_may_wakeup(dev)) {
		enable_irq_wake(con->acc_irq);
		enable_irq_wake(con->dock_irq);
	}

	return 0;
}

static int sec30pin_resume(struct device *dev)
{
	struct sec30pin *con = dev_get_drvdata(dev);

	if (device_may_wakeup(dev)) {
		disable_irq_wake(con->acc_irq);
		disable_irq_wake(con->dock_irq);
	}
	mod_delayed_work(system_freezable_wq, &con->work,
			 msecs_to_jiffies(DEBOUNCE_MS));

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(sec30pin_pm_ops, sec30pin_suspend,
				sec30pin_resume);

static const struct of_device_id sec30pin_of_match[] = {
	{ .compatible = "samsung,30pin-connector" },
	{ }
};
MODULE_DEVICE_TABLE(of, sec30pin_of_match);

static struct platform_driver sec30pin_driver = {
	.probe		= sec30pin_probe,
	.shutdown	= sec30pin_shutdown,
	.driver		= {
		.name		= "samsung-30pin",
		.of_match_table	= sec30pin_of_match,
		.pm		= pm_sleep_ptr(&sec30pin_pm_ops),
		.dev_groups	= sec30pin_groups,
	},
};
module_platform_driver(sec30pin_driver);

MODULE_DESCRIPTION("Samsung 30-pin connector extcon driver");
MODULE_LICENSE("GPL");
