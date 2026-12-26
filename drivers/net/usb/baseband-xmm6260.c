// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2011 NVIDIA Corporation
 * Copyright (C) 2023 Svyatoslav Ryhel <clamor95@gmail.com>
 */

#include <linux/array_size.h>
#include <linux/clk.h>
#include <linux/devm-helpers.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/export.h>
#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/rfkill.h>
#include <linux/usb.h>
#include <linux/usb/baseband-xmm6260.h>

#define BASEBAND_XMM_INIT_DELAY		5000
#define BASEBAND_XMM_BOOT_DELAY		2500
#define BASEBAND_XMM_MAX_RETRIES	3

#define BASEBAND_VENDOR_ID_INFINEON	0x058b
#define BASEBAND_PRODUCT_ID_XMM6260_BOOT 0x0041

#define BASEBAND_PRODUCT_ID_XMM6260	0x0020
#define BASEBAND_VENDOR_ID_COMNEON	0x1519

enum ipc_ap_wake_state {
	IPC_AP_WAKE_IRQ_READY,
	IPC_AP_WAKE_INIT1,
	IPC_AP_WAKE_INIT2,
	IPC_AP_WAKE_L,
	IPC_AP_WAKE_H,
	IPC_AP_WAKE_UNINIT,
};

struct baseband_xmm_data {
	struct device *dev;
	struct rfkill *rfkill_dev;
	struct phy *mphy;

	struct gpio_desc *reset_gpio;
	struct gpio_desc *reset_req_gpio;
	struct gpio_desc *enable_gpio;
	struct gpio_desc *pda_active_gpio;
	struct gpio_desc *active_state_gpio;

	struct gpio_desc *ipc_cp_gpio;
	struct gpio_desc *ipc_ap_gpio;
	struct gpio_desc *phone_active_gpio;
	struct gpio_desc *cp_dump_gpio;

	struct regulator *vbat_supply;

	struct delayed_work modem_work;
	struct delayed_work boot_work;
	struct notifier_block nb;

	enum ipc_ap_wake_state ap_state;

	int irq;
	unsigned int reset_delay_ms;
	unsigned int boot_retries;
	bool vbat_enabled;
	bool powered;
	bool inited;
	bool link_suspended;
	bool slave_wake_pending;
	bool irq_wake;
};

static struct baseband_xmm_data *xmm_link;

void baseband_xmm_link_suspend(void)
{
	struct baseband_xmm_data *priv = READ_ONCE(xmm_link);

	if (!priv || !priv->inited)
		return;

	gpiod_set_value_cansleep(priv->active_state_gpio, 0);
	gpiod_set_value_cansleep(priv->pda_active_gpio, 0);
	priv->link_suspended = true;
}
EXPORT_SYMBOL_GPL(baseband_xmm_link_suspend);

/* Must run before the HSIC PHY is powered up */
void baseband_xmm_link_prepare_resume(void)
{
	struct baseband_xmm_data *priv = READ_ONCE(xmm_link);

	if (!priv || !priv->link_suspended)
		return;

	gpiod_set_value_cansleep(priv->pda_active_gpio, 1);

	/* hostwake low means the modem already asked for the link */
	if (!gpiod_get_value_cansleep(priv->ipc_ap_gpio))
		return;

	if (gpiod_get_value_cansleep(priv->ipc_cp_gpio)) {
		gpiod_set_value_cansleep(priv->ipc_cp_gpio, 0);
		usleep_range(10000, 11000);
	}
	WRITE_ONCE(priv->slave_wake_pending, true);
	gpiod_set_value_cansleep(priv->ipc_cp_gpio, 1);
}
EXPORT_SYMBOL_GPL(baseband_xmm_link_prepare_resume);

/* Tells the modem that the host controller is running again */
void baseband_xmm_link_resume(void)
{
	struct baseband_xmm_data *priv = READ_ONCE(xmm_link);

	if (!priv || !priv->link_suspended)
		return;

	gpiod_set_value_cansleep(priv->active_state_gpio, 1);
	priv->link_suspended = false;
}
EXPORT_SYMBOL_GPL(baseband_xmm_link_resume);

bool baseband_xmm_link_alive(void)
{
	struct baseband_xmm_data *priv = READ_ONCE(xmm_link);

	return priv && priv->inited &&
	       gpiod_get_value_cansleep(priv->phone_active_gpio) > 0;
}
EXPORT_SYMBOL_GPL(baseband_xmm_link_alive);

static int baseband_xmm_usb_notifier_call(struct notifier_block *nb,
					  unsigned long action, void *data)
{
	struct baseband_xmm_data *priv =
		container_of(nb, struct baseband_xmm_data, nb);
	struct usb_device *udev = data;
	u16 product = le16_to_cpu(udev->descriptor.idProduct);
	u16 vendor = le16_to_cpu(udev->descriptor.idVendor);

	switch (action) {
	case USB_DEVICE_ADD:
		/* Infineon XMM6260 boot (058b:0041) or main (1519:0020) */
		if ((vendor == BASEBAND_VENDOR_ID_COMNEON &&
		     product == BASEBAND_PRODUCT_ID_XMM6260) ||
		    (vendor == BASEBAND_VENDOR_ID_INFINEON &&
		     product == BASEBAND_PRODUCT_ID_XMM6260_BOOT)) {
			dev_info(priv->dev, "XMM6260 modem enumerated (%04x:%04x)\n",
				 vendor, product);
			priv->inited = true;
			cancel_delayed_work(&priv->modem_work);
			cancel_delayed_work(&priv->boot_work);
		}
		break;
	}

	return NOTIFY_OK;
}

static void baseband_xmm_reset(struct baseband_xmm_data *priv)
{
	int ret;

	priv->link_suspended = false;
	WRITE_ONCE(priv->slave_wake_pending, false);

	if (!priv->vbat_enabled) {
		ret = regulator_enable(priv->vbat_supply);
		if (ret)
			dev_err(priv->dev, "failed to enable vbat power supply\n");
		else
			priv->vbat_enabled = true;
	}

	gpiod_set_value_cansleep(priv->enable_gpio, 0);
	gpiod_set_value_cansleep(priv->pda_active_gpio, 0);
	gpiod_set_value_cansleep(priv->active_state_gpio, 0);
	gpiod_set_value_cansleep(priv->reset_gpio, 1);
	gpiod_set_value_cansleep(priv->reset_req_gpio, 1);
	msleep(500);

	gpiod_set_value_cansleep(priv->reset_gpio, 0);
	if (priv->reset_delay_ms)
		msleep(priv->reset_delay_ms);
	else
		udelay(160);
	gpiod_set_value_cansleep(priv->reset_req_gpio, 0);
	udelay(160);

	/* falling edge trigger to CP */
	gpiod_set_value_cansleep(priv->enable_gpio, 1);
	usleep_range(60, 100);
	gpiod_set_value_cansleep(priv->enable_gpio, 0);
	msleep(20);

	gpiod_set_value_cansleep(priv->pda_active_gpio, 1);
	gpiod_set_value_cansleep(priv->active_state_gpio, 1);
}

static void baseband_xmm_boot_work(struct work_struct *work)
{
	struct baseband_xmm_data *priv =
		container_of(work, struct baseband_xmm_data, boot_work.work);

	if (priv->inited)
		return;

	dev_info(priv->dev, "resetting XMM6260 modem (attempt %u/%u)\n",
		 priv->boot_retries + 1, BASEBAND_XMM_MAX_RETRIES);
	baseband_xmm_reset(priv);
	priv->boot_retries++;

	if (priv->boot_retries < BASEBAND_XMM_MAX_RETRIES)
		schedule_delayed_work(&priv->boot_work,
				      msecs_to_jiffies(BASEBAND_XMM_INIT_DELAY));
}

static int baseband_xmm_set_block(void *data, bool blocked)
{
	struct baseband_xmm_data *priv = data;

	if (blocked) {
		if (priv->inited && priv->powered) {
			phy_power_off(priv->mphy);

			msleep(500);

			gpiod_set_value_cansleep(priv->pda_active_gpio, 0);
			gpiod_set_value_cansleep(priv->active_state_gpio, 0);
			gpiod_set_value_cansleep(priv->reset_req_gpio, 1);
			gpiod_set_value_cansleep(priv->reset_gpio, 1);
			if (priv->vbat_enabled) {
				regulator_disable(priv->vbat_supply);
				priv->vbat_enabled = false;
			}

			priv->powered = false;
			priv->inited = false;
		}
	} else {
		if (priv->inited)
			return 0;

		priv->ap_state = IPC_AP_WAKE_IRQ_READY;
		baseband_xmm_reset(priv);

		priv->powered = false;
		priv->inited = false;
	}

	return 0;
}

static const struct rfkill_ops baseband_xmm_rfkill_ops = {
	.set_block = baseband_xmm_set_block,
};

static ssize_t active_state_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct baseband_xmm_data *priv = dev_get_drvdata(dev);
	int val = priv->active_state_gpio ?
		  gpiod_get_value_cansleep(priv->active_state_gpio) : -1;

	return sysfs_emit(buf, "%d\n", val);
}

static ssize_t active_state_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct baseband_xmm_data *priv = dev_get_drvdata(dev);
	unsigned int val;

	if (kstrtouint(buf, 0, &val))
		return -EINVAL;

	if (priv->active_state_gpio)
		gpiod_set_value_cansleep(priv->active_state_gpio, !!val);

	return count;
}
static DEVICE_ATTR(active_state, 0664, active_state_show, active_state_store);

static ssize_t ap_wake_show(struct device *dev,
			    struct device_attribute *attr, char *buf)
{
	struct baseband_xmm_data *priv = dev_get_drvdata(dev);
	int val = priv->ipc_ap_gpio ?
		  gpiod_get_value_cansleep(priv->ipc_ap_gpio) : -1;

	return sysfs_emit(buf, "%d\n", val);
}
static DEVICE_ATTR_RO(ap_wake);

static ssize_t phone_active_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct baseband_xmm_data *priv = dev_get_drvdata(dev);
	int val = priv->phone_active_gpio ?
		  gpiod_get_value_cansleep(priv->phone_active_gpio) : -1;

	return sysfs_emit(buf, "%d\n", val);
}
static DEVICE_ATTR_RO(phone_active);

static ssize_t cp_dump_show(struct device *dev,
			    struct device_attribute *attr, char *buf)
{
	struct baseband_xmm_data *priv = dev_get_drvdata(dev);
	int val = priv->cp_dump_gpio ?
		  gpiod_get_value_cansleep(priv->cp_dump_gpio) : -1;

	return sysfs_emit(buf, "%d\n", val);
}
static DEVICE_ATTR_RO(cp_dump);

static ssize_t cp_wake_show(struct device *dev,
			    struct device_attribute *attr, char *buf)
{
	struct baseband_xmm_data *priv = dev_get_drvdata(dev);
	int val = priv->ipc_cp_gpio ?
		  gpiod_get_value_cansleep(priv->ipc_cp_gpio) : -1;

	return sysfs_emit(buf, "%d\n", val);
}

static ssize_t cp_wake_store(struct device *dev,
			     struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct baseband_xmm_data *priv = dev_get_drvdata(dev);
	unsigned int val;

	if (kstrtouint(buf, 0, &val))
		return -EINVAL;

	if (priv->ipc_cp_gpio)
		gpiod_set_value_cansleep(priv->ipc_cp_gpio, !!val);

	return count;
}
static DEVICE_ATTR(cp_wake, 0664, cp_wake_show, cp_wake_store);

static ssize_t reset_store(struct device *dev,
			   struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct baseband_xmm_data *priv = dev_get_drvdata(dev);
	unsigned int val;

	if (kstrtouint(buf, 0, &val))
		return -EINVAL;

	if (val) {
		cancel_delayed_work_sync(&priv->boot_work);
		priv->inited = false;
		priv->powered = false;
		baseband_xmm_reset(priv);
	}

	return count;
}
static DEVICE_ATTR(reset, 0220, NULL, reset_store);

static struct attribute *baseband_xmm_attrs[] = {
	&dev_attr_active_state.attr,
	&dev_attr_ap_wake.attr,
	&dev_attr_cp_wake.attr,
	&dev_attr_phone_active.attr,
	&dev_attr_cp_dump.attr,
	&dev_attr_reset.attr,
	NULL,
};
ATTRIBUTE_GROUPS(baseband_xmm);

static void baseband_xmm_work(struct work_struct *work)
{
	struct baseband_xmm_data *priv =
		container_of(work, struct baseband_xmm_data, modem_work.work);

	switch (priv->ap_state) {
	case IPC_AP_WAKE_INIT1:
		if (priv->powered)
			return;

		phy_power_on(priv->mphy);
		priv->powered = true;
		break;

	case IPC_AP_WAKE_INIT2:
		priv->ap_state = IPC_AP_WAKE_IRQ_READY;

		phy_power_off(priv->mphy);

		priv->powered = false;
		priv->inited = false;

		msleep(500);
		break;

	default:
		break;
	}
};

static irqreturn_t baseband_hostwake_interrupt(int irq, void *dev_id)
{
	struct baseband_xmm_data *priv = dev_id;
	int state = gpiod_get_value(priv->ipc_ap_gpio);

	if (state && READ_ONCE(priv->slave_wake_pending)) {
		WRITE_ONCE(priv->slave_wake_pending, false);
		gpiod_set_value_cansleep(priv->ipc_cp_gpio, 0);
	}

	switch (priv->ap_state) {
	case IPC_AP_WAKE_IRQ_READY:
		if (!state) {
			priv->ap_state = IPC_AP_WAKE_INIT1;
			schedule_delayed_work(&priv->modem_work, 0);
		}

		break;

	case IPC_AP_WAKE_INIT1:
		if (state) {
			priv->ap_state = IPC_AP_WAKE_INIT2;
			schedule_delayed_work(&priv->modem_work,
					      msecs_to_jiffies(BASEBAND_XMM_INIT_DELAY));
		}

		break;

	default:
		break;
	}

	return IRQ_HANDLED;
}

static int baseband_xmm_probe(struct platform_device *pdev)
{
	struct baseband_xmm_data *priv;
	struct device *dev = &pdev->dev;
	struct clk *clk;
	unsigned long irqflags;
	int irq, ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->reset_delay_ms = (uintptr_t)device_get_match_data(dev);
	platform_set_drvdata(pdev, priv);

	clk = devm_clk_get_optional_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "failed to get clock\n");

	priv->vbat_supply = devm_regulator_get(dev, "vbat");
	if (IS_ERR(priv->vbat_supply))
		return dev_err_probe(dev, PTR_ERR(priv->vbat_supply),
				     "failed to get vbat regulator\n");

	/* Own modem gpios */
	priv->reset_gpio = devm_gpiod_get_optional(dev, "reset",
						   GPIOD_OUT_LOW);
	if (IS_ERR(priv->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(priv->reset_gpio),
				     "failed to get reset GPIO\n");

	priv->reset_req_gpio = devm_gpiod_get_optional(dev, "reset-req",
						       GPIOD_OUT_LOW);
	if (IS_ERR(priv->reset_req_gpio))
		return dev_err_probe(dev, PTR_ERR(priv->reset_req_gpio),
				     "failed to get reset-req GPIO\n");

	priv->enable_gpio = devm_gpiod_get_optional(dev, "enable",
						    GPIOD_OUT_LOW);
	if (IS_ERR(priv->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(priv->enable_gpio),
				     "failed to get enable GPIO\n");

	priv->pda_active_gpio = devm_gpiod_get_optional(dev, "pda-active",
							GPIOD_OUT_LOW);
	if (IS_ERR(priv->pda_active_gpio))
		return dev_err_probe(dev, PTR_ERR(priv->pda_active_gpio),
				     "failed to get pda-active GPIO\n");

	priv->active_state_gpio = devm_gpiod_get_optional(dev, "active-state",
							  GPIOD_OUT_LOW);
	if (IS_ERR(priv->active_state_gpio))
		return dev_err_probe(dev, PTR_ERR(priv->active_state_gpio),
				     "failed to get active-state GPIO\n");

	/* CP - AP connections */
	priv->ipc_cp_gpio = devm_gpiod_get_optional(dev, "cp-wake",
						    GPIOD_OUT_LOW);
	if (IS_ERR(priv->ipc_cp_gpio))
		return dev_err_probe(dev, PTR_ERR(priv->ipc_cp_gpio),
				     "failed to get CP wake GPIO\n");

	priv->ipc_ap_gpio = devm_gpiod_get_optional(dev, "ap-wake", GPIOD_IN);
	if (IS_ERR(priv->ipc_ap_gpio))
		return dev_err_probe(dev, PTR_ERR(priv->ipc_ap_gpio),
				     "failed to get AP wake GPIO\n");

	priv->phone_active_gpio = devm_gpiod_get_optional(dev, "phone-active",
							  GPIOD_IN);
	if (IS_ERR(priv->phone_active_gpio))
		return dev_err_probe(dev, PTR_ERR(priv->phone_active_gpio),
				     "failed to get phone-active GPIO\n");

	priv->cp_dump_gpio = devm_gpiod_get_optional(dev, "cp-dump", GPIOD_IN);
	if (IS_ERR(priv->cp_dump_gpio))
		return dev_err_probe(dev, PTR_ERR(priv->cp_dump_gpio),
				     "failed to get cp-dump GPIO\n");

	/* Modem PHY */
	priv->mphy = devm_phy_optional_get(dev, NULL);
	if (IS_ERR(priv->mphy))
		return dev_err_probe(dev, PTR_ERR(priv->mphy),
				     "failed to get modem PHY");

	/*
	 * Strting from ver 1145 modem starts in READY state. AP wake
	 * interrupt keeps low util CP starts to initiate HSIC hw. AP
	 * wake interrupt goes up during CP HSIC init and then it goes
	 * down when CP HSIC is ready.
	 */
	priv->ap_state = IPC_AP_WAKE_IRQ_READY;
	priv->inited = false;

	devm_delayed_work_autocancel(dev, &priv->modem_work, baseband_xmm_work);
	devm_delayed_work_autocancel(dev, &priv->boot_work, baseband_xmm_boot_work);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return dev_err_probe(dev, irq, "failed to get IRQ\n");
	priv->irq = irq;

	/*
	 * Systems using device tree should set up interrupt via DT,
	 * the rest will use the default edge both interrupt.
	 */
	irqflags = dev->of_node ? 0 : IRQF_TRIGGER_RISING | IRQF_TRIGGER_FALLING;

	ret = devm_request_threaded_irq(dev, irq, NULL,
					&baseband_hostwake_interrupt,
					IRQF_ONESHOT | irqflags,
					"modem-hostwake", priv);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register IRQ %d\n", irq);

	priv->rfkill_dev = rfkill_alloc("xmm-modem", dev, RFKILL_TYPE_WWAN,
					&baseband_xmm_rfkill_ops, priv);
	if (priv->rfkill_dev) {
		ret = rfkill_register(priv->rfkill_dev);
		if (ret < 0) {
			rfkill_destroy(priv->rfkill_dev);
			return dev_err_probe(dev, ret,
					     "failed to register WWAN rfkill\n");
		}
	} else {
		return dev_err_probe(dev, PTR_ERR(priv->rfkill_dev),
				     "failed to allocate WWAN rfkill\n");
	}

	priv->nb.notifier_call = baseband_xmm_usb_notifier_call;
	usb_register_notify(&priv->nb);

	priv->powered = false;
	priv->boot_retries = 0;

	device_init_wakeup(dev, true);
	WRITE_ONCE(xmm_link, priv);

	return 0;
}

static int baseband_xmm_suspend(struct device *dev)
{
	struct baseband_xmm_data *priv = dev_get_drvdata(dev);

	if (device_may_wakeup(dev) && priv->inited)
		priv->irq_wake = !enable_irq_wake(priv->irq);

	return 0;
}

static int baseband_xmm_resume(struct device *dev)
{
	struct baseband_xmm_data *priv = dev_get_drvdata(dev);

	if (priv->irq_wake) {
		disable_irq_wake(priv->irq);
		priv->irq_wake = false;
	}

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(baseband_xmm_pm_ops,
				baseband_xmm_suspend, baseband_xmm_resume);

static void baseband_xmm_remove(struct platform_device *pdev)
{
	struct baseband_xmm_data *priv = platform_get_drvdata(pdev);

	WRITE_ONCE(xmm_link, NULL);
	rfkill_unregister(priv->rfkill_dev);
	rfkill_destroy(priv->rfkill_dev);

	usb_unregister_notify(&priv->nb);
	phy_power_off(priv->mphy);

	gpiod_set_value_cansleep(priv->pda_active_gpio, 0);
	gpiod_set_value_cansleep(priv->active_state_gpio, 0);
	gpiod_set_value_cansleep(priv->reset_req_gpio, 1);
	gpiod_set_value_cansleep(priv->reset_gpio, 1);
	if (priv->vbat_enabled) {
		regulator_disable(priv->vbat_supply);
		priv->vbat_enabled = false;
	}
}

static const struct of_device_id baseband_xmm_match[] = {
	{ .compatible = "infineon,xmm6260", .data = (void *)0 },
	{ .compatible = "infineon,xmm6262", .data = (void *)50 },
	{ }
};
MODULE_DEVICE_TABLE(of, baseband_xmm_match);

static struct platform_driver baseband_xmm_driver = {
	.driver = {
		.name = "baseband-xmm6260",
		.of_match_table = baseband_xmm_match,
		.dev_groups = baseband_xmm_groups,
		.pm = pm_sleep_ptr(&baseband_xmm_pm_ops),
	},
	.probe = baseband_xmm_probe,
	.remove = baseband_xmm_remove,
};
module_platform_driver(baseband_xmm_driver);

MODULE_AUTHOR("Svyatolsav Ryhel <clamor95@gmail.com>");
MODULE_DESCRIPTION("Baseband Infineon XMM6260 driver");
MODULE_LICENSE("GPL");
