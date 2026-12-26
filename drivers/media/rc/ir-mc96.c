// SPDX-License-Identifier: GPL-2.0-only

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <media/rc-core.h>

#define MC96_MAX_PACKET		2048
#define MC96_HDR_LEN		5
#define MC96_CSUM_LEN		2
#define MC96_MIN_CARRIER	20000
#define MC96_MAX_CARRIER	60000
#define MC96_DEFAULT_CARRIER	38000

struct mc96_ir {
	struct i2c_client *client;
	struct rc_dev *rcdev;
	struct regulator *vdd;
	struct regulator *vled;
	struct gpio_desc *wake_gpio;
	struct gpio_desc *ack_gpio;
	struct mutex lock;
	u32 carrier;
};

static int mc96_power_on(struct mc96_ir *ir)
{
	int ret;

	ret = regulator_enable(ir->vdd);
	if (ret)
		return ret;

	ret = regulator_enable(ir->vled);
	if (ret) {
		regulator_disable(ir->vdd);
		return ret;
	}

	gpiod_set_value_cansleep(ir->wake_gpio, 1);
	msleep(60);

	return 0;
}

static void mc96_power_off(struct mc96_ir *ir)
{
	gpiod_set_value_cansleep(ir->wake_gpio, 0);
	regulator_disable(ir->vled);
	regulator_disable(ir->vdd);
}

static int mc96_set_carrier(struct rc_dev *rcdev, u32 carrier)
{
	struct mc96_ir *ir = rcdev->priv;

	if (carrier < MC96_MIN_CARRIER || carrier > MC96_MAX_CARRIER)
		return -EINVAL;

	ir->carrier = carrier;
	return 0;
}

static int mc96_tx_raw(struct mc96_ir *ir, u32 carrier,
		       const unsigned int *txbuf, unsigned int count)
{
	struct device *dev = &ir->client->dev;
	u8 *pkt;
	size_t payload_len, pkt_len;
	u32 total_us = 0;
	u16 csum = 0;
	unsigned int i;
	int ret;

	if (!count)
		return 0;

	if (carrier < MC96_MIN_CARRIER || carrier > MC96_MAX_CARRIER)
		return -EINVAL;

	payload_len = MC96_HDR_LEN + count * 2;
	pkt_len = payload_len + MC96_CSUM_LEN;
	if (pkt_len > MC96_MAX_PACKET)
		return -EMSGSIZE;

	pkt = kmalloc(pkt_len, GFP_KERNEL);
	if (!pkt)
		return -ENOMEM;

	mutex_lock(&ir->lock);

	pkt[0] = (payload_len >> 8) & 0xff;
	pkt[1] = payload_len & 0xff;
	pkt[2] = (carrier >> 16) & 0xff;
	pkt[3] = (carrier >> 8) & 0xff;
	pkt[4] = carrier & 0xff;

	for (i = 0; i < count; i++) {
		u64 cycles = div_u64((u64)txbuf[i] * carrier + 500000ULL, 1000000ULL);
		u16 val = clamp_t(u64, cycles, 1, 0xffff);

		pkt[MC96_HDR_LEN + i * 2] = (val >> 8) & 0xff;
		pkt[MC96_HDR_LEN + i * 2 + 1] = val & 0xff;
		total_us += txbuf[i];
	}

	for (i = 0; i < payload_len; i++)
		csum += pkt[i];

	pkt[payload_len] = (csum >> 8) & 0xff;
	pkt[payload_len + 1] = csum & 0xff;

	ret = mc96_power_on(ir);
	if (ret)
		goto out_unlock;

	ret = i2c_master_send(ir->client, pkt, pkt_len);
	if (ret < 0)
		ret = i2c_master_send(ir->client, pkt, pkt_len);
	if (ret < 0) {
		dev_err(dev, "IR transmit failed: %d\n", ret);
		mc96_power_off(ir);
		goto out_unlock;
	}

	msleep(10);
	if (ir->ack_gpio && gpiod_get_value_cansleep(ir->ack_gpio)) {
		dev_warn(dev, "MC96 checksum NACK\n");
		ret = -EIO;
		mc96_power_off(ir);
		goto out_unlock;
	}

	msleep(DIV_ROUND_UP(total_us, 1000) + 50);
	mc96_power_off(ir);
	ret = count;

out_unlock:
	mutex_unlock(&ir->lock);
	kfree(pkt);
	return ret;
}

static int mc96_tx_ir(struct rc_dev *rcdev, unsigned int *txbuf,
		      unsigned int count)
{
	struct mc96_ir *ir = rcdev->priv;

	return mc96_tx_raw(ir, ir->carrier, txbuf, count);
}

static ssize_t ir_send_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct mc96_ir *ir = dev_get_drvdata(dev);
	const size_t max_elems = (MC96_MAX_PACKET - MC96_HDR_LEN - MC96_CSUM_LEN) / 2;
	unsigned int *txbuf;
	unsigned int n = 0;
	u32 carrier = 0;
	char *copy, *p, *tok;
	int ret;

	copy = kstrndup(buf, count, GFP_KERNEL);
	if (!copy)
		return -ENOMEM;

	txbuf = kmalloc_array(max_elems, sizeof(*txbuf), GFP_KERNEL);
	if (!txbuf) {
		kfree(copy);
		return -ENOMEM;
	}

	p = copy;
	tok = strsep(&p, ", \t\r\n");
	if (!tok || !*tok || kstrtou32(tok, 10, &carrier)) {
		ret = -EINVAL;
		goto out_free;
	}

	while ((tok = strsep(&p, ", \t\r\n")) != NULL) {
		u32 val;

		if (!*tok)
			continue;
		if (n >= max_elems) {
			ret = -EMSGSIZE;
			goto out_free;
		}
		if (kstrtou32(tok, 10, &val)) {
			ret = -EINVAL;
			goto out_free;
		}
		txbuf[n++] = val;
	}

	ret = mc96_tx_raw(ir, carrier, txbuf, n);
	if (ret >= 0)
		ret = count;

out_free:
	kfree(txbuf);
	kfree(copy);
	return ret;
}
static DEVICE_ATTR_WO(ir_send);

static struct attribute *mc96_attrs[] = {
	&dev_attr_ir_send.attr,
	NULL,
};
ATTRIBUTE_GROUPS(mc96);

static int mc96_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct mc96_ir *ir;
	struct rc_dev *rcdev;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EIO;

	ir = devm_kzalloc(dev, sizeof(*ir), GFP_KERNEL);
	if (!ir)
		return -ENOMEM;

	ir->client = client;
	ir->carrier = MC96_DEFAULT_CARRIER;
	mutex_init(&ir->lock);

	ir->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(ir->vdd))
		return dev_err_probe(dev, PTR_ERR(ir->vdd), "failed to get vdd\n");

	ir->vled = devm_regulator_get(dev, "vled");
	if (IS_ERR(ir->vled))
		return dev_err_probe(dev, PTR_ERR(ir->vled), "failed to get vled\n");

	ir->wake_gpio = devm_gpiod_get(dev, "wake", GPIOD_OUT_LOW);
	if (IS_ERR(ir->wake_gpio))
		return dev_err_probe(dev, PTR_ERR(ir->wake_gpio), "failed to get wake gpio\n");

	ir->ack_gpio = devm_gpiod_get_optional(dev, "ack", GPIOD_IN);
	if (IS_ERR(ir->ack_gpio))
		return dev_err_probe(dev, PTR_ERR(ir->ack_gpio), "failed to get ack gpio\n");

	rcdev = devm_rc_allocate_device(dev, RC_DRIVER_IR_RAW_TX);
	if (!rcdev)
		return -ENOMEM;

	rcdev->priv = ir;
	rcdev->driver_name = "ir-mc96";
	rcdev->device_name = "ABOV MC96 IR Transmitter";
	rcdev->tx_ir = mc96_tx_ir;
	rcdev->s_tx_carrier = mc96_set_carrier;
	ir->rcdev = rcdev;

	i2c_set_clientdata(client, ir);

	ret = devm_rc_register_device(dev, rcdev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register rc device\n");

	return 0;
}

static const struct of_device_id mc96_of_match[] = {
	{ .compatible = "abov,mc96-ir" },
	{ }
};
MODULE_DEVICE_TABLE(of, mc96_of_match);

static const struct i2c_device_id mc96_id[] = {
	{ "mc96-ir" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, mc96_id);

static struct i2c_driver mc96_driver = {
	.driver = {
		.name = "ir-mc96",
		.of_match_table = mc96_of_match,
		.dev_groups = mc96_groups,
	},
	.probe = mc96_probe,
	.id_table = mc96_id,
};
module_i2c_driver(mc96_driver);

MODULE_DESCRIPTION("ABOV MC96 I2C IR transmitter driver");
MODULE_LICENSE("GPL");
