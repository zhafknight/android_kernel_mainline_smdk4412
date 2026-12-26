// SPDX-License-Identifier: GPL-2.0-only

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/iio/iio.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>

#define AL3201_REG_POWER	0x00
#define AL3201_REG_RANGE	0x01
#define AL3201_REG_RT		0x02
#define AL3201_REG_ADC_LSB	0x0c
#define AL3201_REG_ADC_MSB	0x0d

#define AL3201_POWER_DOWN	0x00
#define AL3201_POWER_UP		0x03
#define AL3201_RANGE_LOW	0x01
#define AL3201_RT_DEFAULT	0x02
#define AL3201_DARK_COUNT	5

struct al3201_data {
	struct i2c_client *client;
	struct mutex lock;
};

static const struct iio_chan_spec al3201_channels[] = {
	{
		.type = IIO_LIGHT,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW) |
				      BIT(IIO_CHAN_INFO_SCALE),
	},
};

static int al3201_set_power(struct i2c_client *client, bool on)
{
	return i2c_smbus_write_byte_data(client, AL3201_REG_POWER,
					 on ? AL3201_POWER_UP : AL3201_POWER_DOWN);
}

static void al3201_power_off_action(void *data)
{
	struct i2c_client *client = data;

	al3201_set_power(client, false);
}

static int al3201_read_raw(struct iio_dev *indio_dev,
			   struct iio_chan_spec const *chan,
			   int *val, int *val2, long mask)
{
	struct al3201_data *data = iio_priv(indio_dev);
	int lsb, msb;
	u16 raw;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		mutex_lock(&data->lock);
		lsb = i2c_smbus_read_byte_data(data->client, AL3201_REG_ADC_LSB);
		if (lsb >= 0)
			msb = i2c_smbus_read_byte_data(data->client, AL3201_REG_ADC_MSB);
		else
			msb = lsb;
		mutex_unlock(&data->lock);
		if (msb < 0)
			return msb;

		raw = (u16)((msb << 8) | lsb);
		*val = raw <= AL3201_DARK_COUNT ? 0 : raw;
		return IIO_VAL_INT;

	case IIO_CHAN_INFO_SCALE:
		*val = 0;
		*val2 = 125000;
		return IIO_VAL_INT_PLUS_MICRO;

	default:
		return -EINVAL;
	}
}

static const struct iio_info al3201_info = {
	.read_raw = al3201_read_raw,
};

static int al3201_init_hw(struct i2c_client *client)
{
	int ret;

	ret = i2c_smbus_write_byte_data(client, AL3201_REG_RANGE, AL3201_RANGE_LOW);
	if (ret < 0)
		return ret;

	ret = i2c_smbus_write_byte_data(client, AL3201_REG_RT, AL3201_RT_DEFAULT);
	if (ret < 0)
		return ret;

	return al3201_set_power(client, true);
}

static int al3201_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct iio_dev *indio_dev;
	struct al3201_data *data;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	data->client = client;
	mutex_init(&data->lock);
	i2c_set_clientdata(client, data);

	ret = al3201_init_hw(client);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to initialize AL3201\n");

	ret = devm_add_action_or_reset(dev, al3201_power_off_action, client);
	if (ret)
		return ret;

	indio_dev->name = "al3201";
	indio_dev->info = &al3201_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = al3201_channels;
	indio_dev->num_channels = ARRAY_SIZE(al3201_channels);

	return devm_iio_device_register(dev, indio_dev);
}

static int al3201_suspend(struct device *dev)
{
	struct al3201_data *data = i2c_get_clientdata(to_i2c_client(dev));
	int ret;

	mutex_lock(&data->lock);
	ret = al3201_set_power(data->client, false);
	mutex_unlock(&data->lock);

	return ret;
}

static int al3201_resume(struct device *dev)
{
	struct al3201_data *data = i2c_get_clientdata(to_i2c_client(dev));
	int ret;

	mutex_lock(&data->lock);
	ret = al3201_init_hw(data->client);
	mutex_unlock(&data->lock);

	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(al3201_pm_ops, al3201_suspend, al3201_resume);

static const struct of_device_id al3201_of_match[] = {
	{ .compatible = "dynaimage,al3201" },
	{ }
};
MODULE_DEVICE_TABLE(of, al3201_of_match);

static const struct i2c_device_id al3201_id[] = {
	{ "al3201" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, al3201_id);

static struct i2c_driver al3201_driver = {
	.driver = {
		.name = "al3201",
		.of_match_table = al3201_of_match,
		.pm = pm_sleep_ptr(&al3201_pm_ops),
	},
	.probe = al3201_probe,
	.id_table = al3201_id,
};
module_i2c_driver(al3201_driver);

MODULE_DESCRIPTION("Dyna-Image AL3201 ambient light sensor driver");
MODULE_LICENSE("GPL");
