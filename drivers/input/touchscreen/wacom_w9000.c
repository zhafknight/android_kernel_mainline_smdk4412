// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Wacom W9000-series penabled I2C touchscreen driver
 *
 * Copyright (c) 2025 Hendrik Noack <hendrik-noack@gmx.de>
 *
 * Partially based on vendor driver:
 *	Copyright (C) 2012, Samsung Electronics Co. Ltd.
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/touchscreen.h>
#include <linux/input/wacom_w9000.h>
#include <linux/ktime.h>
#include <linux/mutex.h>
#include <linux/pm_wakeup.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

/* Message length */
#define CMD_QUERY_NUM_MAX	9
#define MSG_COORD_NUM_MAX	12

/* Commands */
#define CMD_QUERY		0x2a

/* S-Pen side-button gestures */
#define KEY_PEN_DTU		0x2f1
#define KEY_PEN_UTD		0x2f2
#define KEY_PEN_RTL		0x2f3
#define KEY_PEN_LTR		0x2f4
#define KEY_PEN_LP		0x2f5
#define KEY_PEN_SP		0x2f6
#define WACOM_GESTURE_MIN_DIST	3000
#define WACOM_GESTURE_SP_MS	200
#define WACOM_GESTURE_DOUBLE_MS	200
#define WACOM_GESTURE_LP_MS	1000

#define WACOM_INSERT_DEBOUNCE_MS	50
#define WACOM_RELEASE_DELAY_MS		100
#define WACOM_RELEASE_RETRIES		3
#define WACOM_WAKE_MS			1000

struct wacom_w9000_variant {
	const unsigned int cmd_query_num;
	const unsigned int msg_coord_num;
	const char *name;
	/* active area, when smaller than the queried range */
	u16 min_x, min_y;
	u16 max_x, max_y;
};

struct wacom_w9000_data {
	struct i2c_client *client;
	struct input_dev *input_dev;
	const struct wacom_w9000_variant *variant;
	unsigned int fw_version;

	struct touchscreen_properties prop;
	unsigned int max_pressure;

	struct regulator *regulator;

	struct gpio_desc *flash_mode_gpio;
	struct gpio_desc *pen_inserted_gpio;
	struct gpio_desc *pen_detect_gpio;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *sleep_gpio;

	unsigned int irq;
	unsigned int pen_insert_irq;

	struct mutex power_lock;	/* power and pen insert state */
	struct mutex event_lock;	/* pen event state */
	struct delayed_work insert_work;
	struct delayed_work release_work;
	int release_retries;

	bool opened;
	bool suspended;
	bool powered;
	bool pen_inserted;
	bool pen_proximity;

	bool side_pressed;
	u32 enabled_gestures;
	int gesture_start_x;
	int gesture_start_y;
	ktime_t gesture_start_time;
	ktime_t gesture_end_time;
};

static atomic64_t wacom_pen_seen = ATOMIC64_INIT(0);

bool wacom_w9000_pen_near(unsigned int hold_ms)
{
	s64 seen = atomic64_read(&wacom_pen_seen);

	return seen && ktime_get_ns() - seen < (u64)hold_ms * NSEC_PER_MSEC;
}
EXPORT_SYMBOL_GPL(wacom_w9000_pen_near);

static int wacom_w9000_read(struct i2c_client *client, u8 command, int len, char *data)
{
	int error, res;
	struct i2c_msg msg[] = {
		{
			.addr = client->addr,
			.flags = 0,
			.buf = &command,
			.len = sizeof(command),
		}, {
			.addr = client->addr,
			.flags = I2C_M_RD,
			.buf = data,
			.len = len,
		}
	};

	res = i2c_transfer(client->adapter, msg, ARRAY_SIZE(msg));
	if (res != ARRAY_SIZE(msg)) {
		error = res < 0 ? res : -EIO;
		dev_err(&client->dev, "%s: i2c transfer failed: %d (%d)\n", __func__, error, res);
		return error;
	}

	return 0;
}

static int wacom_w9000_query(struct wacom_w9000_data *wacom_data)
{
	struct i2c_client *client = wacom_data->client;
	struct device *dev = &wacom_data->client->dev;
	bool retried = false;
	int error;
	u8 cmd = CMD_QUERY;
	u8 data[CMD_QUERY_NUM_MAX] = { 0 };

retry:
	error = wacom_w9000_read(client, CMD_QUERY, wacom_data->variant->cmd_query_num, data);

	if (error || (data[0] != 0x0f)) {
		/* Older Wacom G5/W8501 digitizers need separate write + delay + read */
		int ret = i2c_master_send(client, &cmd, 1);
		if (ret == 1) {
			msleep(50);
			ret = i2c_master_recv(client, data, wacom_data->variant->cmd_query_num);
			error = (ret == wacom_data->variant->cmd_query_num) ? 0 : (ret < 0 ? ret : -EIO);
		} else {
			error = ret < 0 ? ret : -EIO;
		}
	}

	if (error || (data[0] != 0x0f)) {
		if (!retried) {
			retried = true;
			msleep(100);
			goto retry;
		} else {
			dev_err(dev, "query failed (err=%d, data=%*ph)\n",
				error, wacom_data->variant->cmd_query_num, data);
			return error ? error : -EIO;
		}
	}

	dev_dbg(dev, "query: %*ph, %d\n", CMD_QUERY_NUM_MAX, data, retried);

	wacom_data->prop.max_x = get_unaligned_be16(&data[1]);
	wacom_data->prop.max_y = get_unaligned_be16(&data[3]);
	wacom_data->max_pressure = get_unaligned_be16(&data[5]);
	wacom_data->fw_version = get_unaligned_be16(&data[7]);

	dev_info(dev, "queried max_x:%u max_y:%u max_pressure:%u fw:%#x\n",
		 wacom_data->prop.max_x, wacom_data->prop.max_y,
		 wacom_data->max_pressure, wacom_data->fw_version);

	return 0;
}

static void wacom_w9000_lift_pen(struct wacom_w9000_data *wacom_data)
{
	input_report_abs(wacom_data->input_dev, ABS_PRESSURE, 0);
	input_report_key(wacom_data->input_dev, BTN_STYLUS, 0);
	input_report_key(wacom_data->input_dev, BTN_TOUCH, 0);
	input_sync(wacom_data->input_dev);

	wacom_data->side_pressed = false;
}

static void wacom_w9000_release_pen(struct wacom_w9000_data *wacom_data)
{
	if (!wacom_data->pen_proximity)
		return;

	wacom_w9000_lift_pen(wacom_data);
	input_report_abs(wacom_data->input_dev, ABS_DISTANCE, 0);
	input_report_key(wacom_data->input_dev, BTN_TOOL_PEN, 0);
	input_report_key(wacom_data->input_dev, BTN_TOOL_RUBBER, 0);
	input_sync(wacom_data->input_dev);

	wacom_data->pen_proximity = false;
}

static void wacom_w9000_release_work(struct work_struct *work)
{
	struct wacom_w9000_data *wacom_data =
		container_of(work, struct wacom_w9000_data, release_work.work);

	guard(mutex)(&wacom_data->event_lock);

	/* a new pen event cleared the pending release */
	if (!wacom_data->release_retries)
		return;

	if (--wacom_data->release_retries &&
	    gpiod_get_value_cansleep(wacom_data->pen_detect_gpio) > 0) {
		schedule_delayed_work(&wacom_data->release_work,
				      msecs_to_jiffies(WACOM_RELEASE_DELAY_MS));
		return;
	}

	wacom_data->release_retries = 0;
	wacom_w9000_release_pen(wacom_data);
}

static int wacom_w9000_power_on(struct wacom_w9000_data *wacom_data)
{
	int error;

	if (wacom_data->powered)
		return 0;

	error = regulator_enable(wacom_data->regulator);
	if (error) {
		dev_err(&wacom_data->client->dev, "Failed to enable regulators: %d\n", error);
		return error;
	}

	gpiod_set_value_cansleep(wacom_data->sleep_gpio, 0);
	gpiod_set_value_cansleep(wacom_data->reset_gpio, 0);
	msleep(200);

	wacom_data->powered = true;
	enable_irq(wacom_data->irq);

	return 0;
}

static void wacom_w9000_power_off(struct wacom_w9000_data *wacom_data)
{
	if (!wacom_data->powered)
		return;

	disable_irq(wacom_data->irq);
	cancel_delayed_work_sync(&wacom_data->release_work);

	scoped_guard(mutex, &wacom_data->event_lock) {
		wacom_data->release_retries = 0;
		wacom_w9000_release_pen(wacom_data);
	}

	gpiod_set_value_cansleep(wacom_data->sleep_gpio, 1);
	gpiod_set_value_cansleep(wacom_data->reset_gpio, 1);
	regulator_disable(wacom_data->regulator);
	wacom_data->powered = false;
}

/* Called with power_lock held. */
static int wacom_w9000_update_power(struct wacom_w9000_data *wacom_data)
{
	if (wacom_data->opened && !wacom_data->suspended && !wacom_data->pen_inserted)
		return wacom_w9000_power_on(wacom_data);

	wacom_w9000_power_off(wacom_data);
	return 0;
}

static void wacom_w9000_read_insert(struct wacom_w9000_data *wacom_data)
{
	if (!wacom_data->pen_inserted_gpio)
		return;

	wacom_data->pen_inserted =
		gpiod_get_value_cansleep(wacom_data->pen_inserted_gpio) > 0;
	input_report_switch(wacom_data->input_dev, SW_PEN_INSERTED,
			    wacom_data->pen_inserted);
	input_sync(wacom_data->input_dev);
}

static void wacom_w9000_insert_work(struct work_struct *work)
{
	struct wacom_w9000_data *wacom_data =
		container_of(work, struct wacom_w9000_data, insert_work.work);
	bool was_inserted;

	guard(mutex)(&wacom_data->power_lock);

	was_inserted = wacom_data->pen_inserted;
	wacom_w9000_read_insert(wacom_data);

	if (was_inserted && !wacom_data->pen_inserted) {
		input_report_key(wacom_data->input_dev, KEY_WAKEUP, 1);
		input_sync(wacom_data->input_dev);
		input_report_key(wacom_data->input_dev, KEY_WAKEUP, 0);
		input_sync(wacom_data->input_dev);
	}

	wacom_w9000_update_power(wacom_data);
}

static void wacom_w9000_handle_gesture(struct wacom_w9000_data *wacom_data,
				       int x, int y, ktime_t end)
{
	int dx = x - wacom_data->gesture_start_x;
	int dy = y - wacom_data->gesture_start_y;
	s64 dt = ktime_ms_delta(end, wacom_data->gesture_start_time);
	s64 gap = ktime_ms_delta(wacom_data->gesture_start_time,
				 wacom_data->gesture_end_time);
	int key = -1;

	wacom_data->gesture_end_time = end;

	if (abs(dy) > abs(dx)) {
		if (abs(dy) > WACOM_GESTURE_MIN_DIST)
			key = dy < 0 ? KEY_PEN_DTU : KEY_PEN_UTD;
	} else if (abs(dx) > WACOM_GESTURE_MIN_DIST) {
		key = dx < 0 ? KEY_PEN_RTL : KEY_PEN_LTR;
	} else if (dt >= WACOM_GESTURE_LP_MS) {
		key = KEY_PEN_LP;
	} else if (dt >= WACOM_GESTURE_SP_MS) {
		key = KEY_PEN_SP;
	} else if (gap <= WACOM_GESTURE_DOUBLE_MS) {
		key = KEY_BACK;
	}

	if (key == KEY_BACK ||
	    (key >= KEY_PEN_DTU &&
	     (wacom_data->enabled_gestures & BIT(key - KEY_PEN_DTU)))) {
		input_report_key(wacom_data->input_dev, key, 1);
		input_sync(wacom_data->input_dev);
		input_report_key(wacom_data->input_dev, key, 0);
		input_sync(wacom_data->input_dev);
	}
}

static ssize_t epen_gestures_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct wacom_w9000_data *wacom_data = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", wacom_data->enabled_gestures);
}

static ssize_t epen_gestures_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct wacom_w9000_data *wacom_data = dev_get_drvdata(dev);
	u32 val;
	int ret;

	ret = kstrtou32(buf, 0, &val);
	if (ret)
		return ret;

	wacom_data->enabled_gestures = val;
	return count;
}
static DEVICE_ATTR_RW(epen_gestures);

static struct attribute *wacom_w9000_attrs[] = {
	&dev_attr_epen_gestures.attr,
	NULL,
};
ATTRIBUTE_GROUPS(wacom_w9000);

static void wacom_w9000_coord(struct wacom_w9000_data *wacom_data)
{
	struct i2c_client *client = wacom_data->client;
	struct device *dev = &wacom_data->client->dev;
	int error;
	u8 data[MSG_COORD_NUM_MAX];
	bool touch, rubber, side_button;
	u16 x, y, pressure;
	u8 distance;

	error = i2c_master_recv(client, data, wacom_data->variant->msg_coord_num);
	if (error != wacom_data->variant->msg_coord_num) {
		if (error >= 0)
			error = -EIO;
		dev_err(dev, "%s: i2c receive failed (%d)\n", __func__, error);
		return;
	}

	dev_dbg(dev, "data: %*ph", MSG_COORD_NUM_MAX, data);

	guard(mutex)(&wacom_data->event_lock);

	if (data[0] & BIT(7)) {
		wacom_data->release_retries = 0;
		wacom_data->pen_proximity = true;
		atomic64_set(&wacom_pen_seen, ktime_get_ns());

		touch = !!(data[0] & BIT(4));
		side_button = !!(data[0] & BIT(5));
		rubber = !!(data[0] & BIT(6));

		x = get_unaligned_be16(&data[1]);
		y = get_unaligned_be16(&data[3]);
		pressure = get_unaligned_be16(&data[5]);
		distance = (wacom_data->variant->msg_coord_num >= 8) ? data[7] : 0;

		x = clamp_t(u16, x, wacom_data->variant->min_x, wacom_data->prop.max_x);
		y = clamp_t(u16, y, wacom_data->variant->min_y, wacom_data->prop.max_y);

		touchscreen_report_pos(wacom_data->input_dev, &wacom_data->prop, x, y, false);
		input_report_abs(wacom_data->input_dev, ABS_PRESSURE, pressure);
		input_report_abs(wacom_data->input_dev, ABS_DISTANCE, distance);
		input_report_key(wacom_data->input_dev, BTN_STYLUS, side_button);
		input_report_key(wacom_data->input_dev, BTN_TOUCH, touch);
		input_report_key(wacom_data->input_dev, BTN_TOOL_PEN, !rubber);
		input_report_key(wacom_data->input_dev, BTN_TOOL_RUBBER, rubber);
		input_sync(wacom_data->input_dev);

		if (side_button && !wacom_data->side_pressed) {
			wacom_data->gesture_start_x = x;
			wacom_data->gesture_start_y = y;
			wacom_data->gesture_start_time = ktime_get();
		} else if (!side_button && wacom_data->side_pressed) {
			wacom_w9000_handle_gesture(wacom_data, x, y, ktime_get());
		}
		wacom_data->side_pressed = side_button;
	} else if (wacom_data->pen_proximity && !wacom_data->release_retries) {
		wacom_w9000_lift_pen(wacom_data);

		if (wacom_data->pen_detect_gpio) {
			wacom_data->release_retries = WACOM_RELEASE_RETRIES;
			mod_delayed_work(system_percpu_wq, &wacom_data->release_work,
					 msecs_to_jiffies(WACOM_RELEASE_DELAY_MS));
		} else {
			wacom_w9000_release_pen(wacom_data);
		}
	}
}

static irqreturn_t wacom_w9000_interrupt(int irq, void *dev_id)
{
	struct wacom_w9000_data *wacom_data = dev_id;

	wacom_w9000_coord(wacom_data);

	return IRQ_HANDLED;
}

static irqreturn_t wacom_w9000_interrupt_pen_insert(int irq, void *dev_id)
{
	struct wacom_w9000_data *wacom_data = dev_id;

	pm_wakeup_event(&wacom_data->client->dev, WACOM_WAKE_MS);
	mod_delayed_work(system_freezable_wq, &wacom_data->insert_work,
			 msecs_to_jiffies(WACOM_INSERT_DEBOUNCE_MS));

	return IRQ_HANDLED;
}

static int wacom_w9000_open(struct input_dev *dev)
{
	struct wacom_w9000_data *wacom_data = input_get_drvdata(dev);
	int error;

	scoped_guard(mutex, &wacom_data->power_lock) {
		wacom_data->opened = true;
		wacom_w9000_read_insert(wacom_data);
		error = wacom_w9000_update_power(wacom_data);
		if (error) {
			wacom_data->opened = false;
			return error;
		}
	}

	if (wacom_data->pen_inserted_gpio)
		enable_irq(wacom_data->pen_insert_irq);

	return 0;
}

static void wacom_w9000_close(struct input_dev *dev)
{
	struct wacom_w9000_data *wacom_data = input_get_drvdata(dev);

	if (wacom_data->pen_inserted_gpio) {
		disable_irq(wacom_data->pen_insert_irq);
		cancel_delayed_work_sync(&wacom_data->insert_work);
	}

	guard(mutex)(&wacom_data->power_lock);
	wacom_data->opened = false;
	wacom_w9000_update_power(wacom_data);
}

static int wacom_w9000_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct wacom_w9000_data *wacom_data;
	struct input_dev *input_dev;
	int error;
	u32 val;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C)) {
		dev_err(dev, "i2c_check_functionality error\n");
		return -EIO;
	}

	wacom_data = devm_kzalloc(dev, sizeof(*wacom_data), GFP_KERNEL);
	if (!wacom_data)
		return -ENOMEM;

	wacom_data->variant = i2c_get_match_data(client);

	if (wacom_data->variant->cmd_query_num > CMD_QUERY_NUM_MAX ||
	    wacom_data->variant->msg_coord_num > MSG_COORD_NUM_MAX) {
		dev_err(dev, "Length of message for %s exceeds the maximum\n",
			wacom_data->variant->name);
		return -EINVAL;
	}

	wacom_data->client = client;
	INIT_DELAYED_WORK(&wacom_data->insert_work, wacom_w9000_insert_work);
	INIT_DELAYED_WORK(&wacom_data->release_work, wacom_w9000_release_work);

	error = devm_mutex_init(dev, &wacom_data->power_lock);
	if (error)
		return error;

	error = devm_mutex_init(dev, &wacom_data->event_lock);
	if (error)
		return error;

	input_dev = devm_input_allocate_device(dev);
	if (!input_dev)
		return -ENOMEM;

	wacom_data->input_dev = input_dev;
	input_set_drvdata(input_dev, wacom_data);

	wacom_data->irq = client->irq;
	i2c_set_clientdata(client, wacom_data);

	wacom_data->regulator = devm_regulator_get(dev, "vdd");
	if (IS_ERR(wacom_data->regulator))
		return dev_err_probe(dev, PTR_ERR(wacom_data->regulator),
				     "Failed to get regulators\n");

	wacom_data->flash_mode_gpio = devm_gpiod_get_optional(dev, "flash-mode", GPIOD_OUT_LOW);
	if (IS_ERR(wacom_data->flash_mode_gpio))
		return dev_err_probe(dev, PTR_ERR(wacom_data->flash_mode_gpio),
				     "Failed to get flash-mode gpio\n");

	wacom_data->pen_inserted_gpio = devm_gpiod_get_optional(dev, "pen-inserted", GPIOD_IN);
	if (IS_ERR(wacom_data->pen_inserted_gpio))
		return dev_err_probe(dev, PTR_ERR(wacom_data->pen_inserted_gpio),
				     "Failed to get pen-insert gpio\n");

	wacom_data->pen_detect_gpio = devm_gpiod_get_optional(dev, "pen-detect", GPIOD_IN);
	if (IS_ERR(wacom_data->pen_detect_gpio))
		return dev_err_probe(dev, PTR_ERR(wacom_data->pen_detect_gpio),
				     "Failed to get pen-detect gpio\n");

	wacom_data->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(wacom_data->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(wacom_data->reset_gpio),
				     "Failed to get reset gpio\n");

	wacom_data->sleep_gpio = devm_gpiod_get_optional(dev, "sleep", GPIOD_OUT_LOW);
	if (IS_ERR(wacom_data->sleep_gpio))
		return dev_err_probe(dev, PTR_ERR(wacom_data->sleep_gpio),
				     "Failed to get sleep gpio\n");

	error = regulator_enable(wacom_data->regulator);
	if (error)
		return dev_err_probe(dev, error, "Failed to enable regulators\n");

	gpiod_set_value_cansleep(wacom_data->sleep_gpio, 0);
	gpiod_set_value_cansleep(wacom_data->reset_gpio, 0);
	msleep(200);

	error = wacom_w9000_query(wacom_data);

	gpiod_set_value_cansleep(wacom_data->sleep_gpio, 1);
	gpiod_set_value_cansleep(wacom_data->reset_gpio, 1);
	regulator_disable(wacom_data->regulator);

	if (error)
		return dev_err_probe(dev, error, "Failed to query\n");

	if (wacom_data->variant->max_x)
		wacom_data->prop.max_x = wacom_data->variant->max_x;
	if (wacom_data->variant->max_y)
		wacom_data->prop.max_y = wacom_data->variant->max_y;

	input_dev->name = wacom_data->variant->name;
	input_dev->id.bustype = BUS_I2C;
	input_dev->dev.parent = dev;
	input_dev->id.vendor = 0x56a;
	input_dev->id.version = wacom_data->fw_version;
	input_dev->open = wacom_w9000_open;
	input_dev->close = wacom_w9000_close;

	__set_bit(INPUT_PROP_DIRECT, input_dev->propbit);

	input_set_capability(input_dev, EV_KEY, BTN_TOUCH);
	input_set_capability(input_dev, EV_KEY, BTN_TOOL_PEN);
	input_set_capability(input_dev, EV_KEY, BTN_TOOL_RUBBER);
	input_set_capability(input_dev, EV_KEY, BTN_STYLUS);
	input_set_capability(input_dev, EV_KEY, KEY_PEN_DTU);
	input_set_capability(input_dev, EV_KEY, KEY_PEN_UTD);
	input_set_capability(input_dev, EV_KEY, KEY_PEN_RTL);
	input_set_capability(input_dev, EV_KEY, KEY_PEN_LTR);
	input_set_capability(input_dev, EV_KEY, KEY_PEN_LP);
	input_set_capability(input_dev, EV_KEY, KEY_PEN_SP);
	input_set_capability(input_dev, EV_KEY, KEY_BACK);

	input_set_abs_params(input_dev, ABS_X, wacom_data->variant->min_x,
			     wacom_data->prop.max_x, 4, 0);
	input_set_abs_params(input_dev, ABS_Y, wacom_data->variant->min_y,
			     wacom_data->prop.max_y, 4, 0);
	input_set_abs_params(input_dev, ABS_PRESSURE, 0, wacom_data->max_pressure, 0, 0);
	input_set_abs_params(input_dev, ABS_DISTANCE, 0, 255, 0, 0);

	touchscreen_parse_properties(input_dev, false, &wacom_data->prop);

	dev_info(dev, "%s size X%uY%u\n", wacom_data->variant->name,
		 wacom_data->prop.max_x, wacom_data->prop.max_y);

	error = device_property_read_u32(dev, "touchscreen-x-mm", &val);
	if (!error && val)
		input_abs_set_res(input_dev, ABS_X,
				  (input_abs_get_max(input_dev, ABS_X) -
				   input_abs_get_min(input_dev, ABS_X)) / val);
	error = device_property_read_u32(dev, "touchscreen-y-mm", &val);
	if (!error && val)
		input_abs_set_res(input_dev, ABS_Y,
				  (input_abs_get_max(input_dev, ABS_Y) -
				   input_abs_get_min(input_dev, ABS_Y)) / val);

	error = devm_request_threaded_irq(dev, wacom_data->irq, NULL, wacom_w9000_interrupt,
					IRQF_ONESHOT | IRQF_NO_AUTOEN, client->name, wacom_data);
	if (error) {
		return dev_err_probe(dev, error, "Failed to register interrupt\n");
	}

	if (wacom_data->pen_inserted_gpio) {
		wacom_data->pen_insert_irq = gpiod_to_irq(wacom_data->pen_inserted_gpio);
		error = devm_request_threaded_irq(dev, wacom_data->pen_insert_irq, NULL,
						wacom_w9000_interrupt_pen_insert, IRQF_ONESHOT |
						IRQF_NO_AUTOEN | IRQF_TRIGGER_RISING |
						IRQF_TRIGGER_FALLING, "wacom_pen_insert",
						wacom_data);
		if (error) {
			return dev_err_probe(dev, error,
					     "Failed to register pen-insert interrupt\n");
		}

		input_set_capability(input_dev, EV_SW, SW_PEN_INSERTED);
		input_set_capability(input_dev, EV_KEY, KEY_WAKEUP);

		error = devm_device_init_wakeup(dev);
		if (error)
			return dev_err_probe(dev, error, "Failed to init wakeup\n");
	}

	error = input_register_device(wacom_data->input_dev);
	if (error) {
		return dev_err_probe(dev, error, "Failed to register input device\n");
	}

	return 0;
}

static int wacom_w9000_suspend(struct device *dev)
{
	struct wacom_w9000_data *wacom_data = dev_get_drvdata(dev);

	scoped_guard(mutex, &wacom_data->power_lock) {
		wacom_data->suspended = true;
		wacom_w9000_update_power(wacom_data);
	}

	if (wacom_data->pen_inserted_gpio && device_may_wakeup(dev))
		enable_irq_wake(wacom_data->pen_insert_irq);

	return 0;
}

static int wacom_w9000_resume(struct device *dev)
{
	struct wacom_w9000_data *wacom_data = dev_get_drvdata(dev);

	if (wacom_data->pen_inserted_gpio && device_may_wakeup(dev))
		disable_irq_wake(wacom_data->pen_insert_irq);

	scoped_guard(mutex, &wacom_data->power_lock)
		wacom_data->suspended = false;

	/* powers the digitizer up, and catches a pen moved during suspend */
	mod_delayed_work(system_freezable_wq, &wacom_data->insert_work, 0);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(wacom_w9000_pm, wacom_w9000_suspend, wacom_w9000_resume);

static const struct wacom_w9000_variant w9007a_lt03 = {
	.cmd_query_num	= 9,
	.msg_coord_num	= 8,
	.name = "Wacom W9007 LT03 Digitizer",
};

static const struct wacom_w9000_variant w9007a_v1 = {
	.cmd_query_num	= 9,
	.msg_coord_num	= 12,
	.name = "Wacom W9007 V1 Digitizer",
};

static const struct wacom_w9000_variant w9002_kona = {
	.cmd_query_num  = 9,
	.msg_coord_num  = 7,
	.name = "Wacom W9002 KONA Digitizer",
};

static const struct wacom_w9000_variant w8501_q1 = {
	.cmd_query_num  = 9,
	.msg_coord_num  = 7,
	.name = "Wacom W8501 Q1 Digitizer",
};

static const struct wacom_w9000_variant g5sp_p4note = {
	.cmd_query_num  = 9,
	.msg_coord_num  = 7,
	.name = "sec_e-pen",
	.min_x = 170,
	.min_y = 170,
	.max_x = 21866,
	.max_y = 13730,
};

static const struct of_device_id wacom_w9000_of_match[] = {
	{ .compatible = "wacom,w9007a-lt03", .data = &w9007a_lt03, },
	{ .compatible = "wacom,w9007a-v1", .data = &w9007a_v1, },
	{ .compatible = "wacom,w9002-kona", .data = &w9002_kona, },
	{ .compatible = "wacom,w8501-q1", .data = &w8501_q1, },
	{ .compatible = "wacom,g5sp-p4note", .data = &g5sp_p4note, },
	{ }
};
MODULE_DEVICE_TABLE(of, wacom_w9000_of_match);

static const struct i2c_device_id wacom_w9000_id[] = {
	{ .name = "w9007a-lt03", .driver_data = (kernel_ulong_t)&w9007a_lt03 },
	{ .name = "w9007a-v1", .driver_data = (kernel_ulong_t)&w9007a_v1 },
	{ .name = "w9002-kona", .driver_data = (kernel_ulong_t)&w9002_kona },
	{ .name = "w8501-q1", .driver_data = (kernel_ulong_t)&w8501_q1 },
	{ .name = "g5sp-p4note", .driver_data = (kernel_ulong_t)&g5sp_p4note },
	{ }
};
MODULE_DEVICE_TABLE(i2c, wacom_w9000_id);

static struct i2c_driver wacom_w9000_driver = {
	.driver = {
		.name	= "wacom_w9000",
		.of_match_table = wacom_w9000_of_match,
		.pm	= pm_sleep_ptr(&wacom_w9000_pm),
		.dev_groups = wacom_w9000_groups,
	},
	.probe		= wacom_w9000_probe,
	.id_table	= wacom_w9000_id,
};
module_i2c_driver(wacom_w9000_driver);

/* Module information */
MODULE_AUTHOR("Hendrik Noack <hendrik-noack@gmx.de>");
MODULE_DESCRIPTION("Wacom W9000-series penabled touchscreen driver");
MODULE_LICENSE("GPL");
