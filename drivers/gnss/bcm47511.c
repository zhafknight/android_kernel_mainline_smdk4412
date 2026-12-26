// SPDX-License-Identifier: GPL-2.0-only
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gnss.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/serdev.h>

#include "serial.h"

struct bcm47511 {
	struct gpio_desc *enable;
	struct gpio_desc *reset;
	struct clk *lpo;
	bool powered;
};

static int bcm47511_power(struct gnss_serial *serial,
			  enum gnss_serial_pm_state state)
{
	struct bcm47511 *gps = gnss_serial_get_drvdata(serial);
	bool active = state == GNSS_SERIAL_ACTIVE;
	int ret;

	if (active == gps->powered)
		return 0;

	if (active) {
		ret = clk_prepare_enable(gps->lpo);
		if (ret)
			return ret;
		gpiod_set_value_cansleep(gps->enable, 1);
		msleep(250);
		gpiod_set_value_cansleep(gps->reset, 0);
		msleep(250);
	} else {
		gpiod_set_value_cansleep(gps->reset, 1);
		gpiod_set_value_cansleep(gps->enable, 0);
		clk_disable_unprepare(gps->lpo);
	}
	gps->powered = active;
	return 0;
}

static const struct gnss_serial_ops bcm47511_ops = {
	.set_power = bcm47511_power,
};

static int bcm47511_probe(struct serdev_device *serdev)
{
	struct device *dev = &serdev->dev;
	struct gnss_serial *serial;
	struct bcm47511 *gps;
	int ret;

	serial = gnss_serial_allocate(serdev, sizeof(*gps));
	if (IS_ERR(serial))
		return PTR_ERR(serial);

	gps = gnss_serial_get_drvdata(serial);
	gps->lpo = devm_clk_get_optional(dev, NULL);
	if (IS_ERR(gps->lpo)) {
		ret = dev_err_probe(dev, PTR_ERR(gps->lpo), "reference clock\n");
		goto free;
	}
	gps->enable = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(gps->enable)) {
		ret = dev_err_probe(dev, PTR_ERR(gps->enable), "enable GPIO\n");
		goto free;
	}
	gps->reset = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(gps->reset)) {
		ret = dev_err_probe(dev, PTR_ERR(gps->reset), "reset GPIO\n");
		goto free;
	}
	serial->flow_control = true;
	serial->ops = &bcm47511_ops;
	serial->gdev->type = GNSS_TYPE_MEIF;
	ret = gnss_serial_register(serial);
	if (!ret)
		return 0;
free:
	gnss_serial_free(serial);
	return ret;
}

static void bcm47511_remove(struct serdev_device *serdev)
{
	struct gnss_serial *serial = serdev_device_get_drvdata(serdev);

	gnss_serial_deregister(serial);
	bcm47511_power(serial, GNSS_SERIAL_OFF);
	gnss_serial_free(serial);
}

static const struct of_device_id bcm47511_match[] = {
	{ .compatible = "brcm,bcm47511" },
	{}
};
MODULE_DEVICE_TABLE(of, bcm47511_match);

static struct serdev_device_driver bcm47511_driver = {
	.probe = bcm47511_probe,
	.remove = bcm47511_remove,
	.driver = {
		.name = "gnss-bcm47511",
		.of_match_table = bcm47511_match,
		.pm = &gnss_serial_pm_ops,
	},
};
module_serdev_device_driver(bcm47511_driver);

MODULE_DESCRIPTION("Broadcom BCM47511 serial GNSS receiver");
MODULE_LICENSE("GPL");
