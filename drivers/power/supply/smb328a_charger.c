// SPDX-License-Identifier: GPL-2.0+
/*
 * Summit Microelectronics SMB328A Battery Charger driver
 * (Samsung Galaxy Note GT-N7000 / Q1)
 */

#include <linux/devm-helpers.h>
#include <linux/extcon.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/power_supply.h>

#define SMB328A_INPUT_AND_CHARGE_CURRENTS	0x00
#define SMB328A_CURRENT_TERMINATION		0x01
#define SMB328A_FLOAT_VOLTAGE			0x02
#define SMB328A_FUNCTION_CONTROL_A1		0x03
#define SMB328A_FUNCTION_CONTROL_A2		0x04
#define SMB328A_FUNCTION_CONTROL_B		0x05
#define SMB328A_OTG_PWR_AND_LDO_CONTROL		0x06
#define SMB328A_VARIOUS_CONTROL_FUNCTION_A	0x07
#define SMB328A_CELL_TEMPERATURE_MONITOR	0x08
#define SMB328A_INTERRUPT_SIGNAL_SELECTION	0x09

#define SMB328A_CLEAR_IRQ			0x30
#define SMB328A_COMMAND				0x31
#define SMB328A_BATTERY_CHARGING_STATUS_A	0x33
#define SMB328A_BATTERY_CHARGING_STATUS_B	0x35
#define SMB328A_BATTERY_CHARGING_STATUS_C	0x36

enum smb328a_cable_mode {
	SMB328A_CABLE_NONE = 0,
	SMB328A_CABLE_USB,
	SMB328A_CABLE_AC,
};

struct smb328a_charger {
	struct i2c_client *client;
	struct power_supply_desc psy_desc;
	struct power_supply *psy;
	struct extcon_dev *edev;
	struct notifier_block extcon_nb;
	struct work_struct extcon_work;
	enum smb328a_cable_mode mode;
	int current_limit;
};

static char *smb328a_supplied_to[] = {
	"max170xx_battery",
};

static enum power_supply_property smb328a_props[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
};

static void smb328a_write_if_diff(struct i2c_client *client, u8 reg, u8 val)
{
	int cur = i2c_smbus_read_byte_data(client, reg);

	if (cur >= 0 && (u8)cur == val)
		return;
	if (i2c_smbus_write_byte_data(client, reg, val) < 0)
		dev_err(&client->dev, "failed to write reg 0x%02x=0x%02x\n",
			reg, val);
}

static void smb328a_configure(struct smb328a_charger *chg,
			      enum smb328a_cable_mode mode)
{
	struct i2c_client *client = chg->client;
	int cmd;

	/* Allow volatile writes (COMMAND bit 7) */
	cmd = i2c_smbus_read_byte_data(client, SMB328A_COMMAND);
	if (cmd >= 0 && !(cmd & 0x80))
		i2c_smbus_write_byte_data(client, SMB328A_COMMAND,
					  (u8)cmd | 0x80);

	if (mode == SMB328A_CABLE_NONE) {
		smb328a_write_if_diff(client, SMB328A_FUNCTION_CONTROL_B, 0x00);
		i2c_smbus_write_byte_data(client, SMB328A_COMMAND, 0x98);
		return;
	}

	/* Clear latched IRQs / safety timer */
	i2c_smbus_write_byte_data(client, SMB328A_CLEAR_IRQ, 0xaa);

	if (mode == SMB328A_CABLE_AC) {
		/* Fast charge 1000mA / term 200mA, input limit 1000mA + AICL */
		smb328a_write_if_diff(client, SMB328A_INPUT_AND_CHARGE_CURRENTS,
				      0xb7);
		smb328a_write_if_diff(client, SMB328A_CURRENT_TERMINATION,
				      0xb0);
		smb328a_write_if_diff(client, SMB328A_OTG_PWR_AND_LDO_CONTROL,
				      0xf5);
	} else {
		/* USB SDP: fast charge 500mA / term 200mA, input 450mA */
		smb328a_write_if_diff(client, SMB328A_INPUT_AND_CHARGE_CURRENTS,
				      0x17);
		smb328a_write_if_diff(client, SMB328A_CURRENT_TERMINATION,
				      0x14);
		smb328a_write_if_diff(client, SMB328A_OTG_PWR_AND_LDO_CONTROL,
				      0xcd);
	}

	/* 4.20V float voltage, hardware auto top-off enabled, watchdog off */
	smb328a_write_if_diff(client, SMB328A_FLOAT_VOLTAGE, 0xca);
	smb328a_write_if_diff(client, SMB328A_FUNCTION_CONTROL_A1, 0x9a);
	smb328a_write_if_diff(client, SMB328A_FUNCTION_CONTROL_A2, 0x4c);
	smb328a_write_if_diff(client, SMB328A_FUNCTION_CONTROL_B, 0x00);
	smb328a_write_if_diff(client, SMB328A_VARIOUS_CONTROL_FUNCTION_A, 0xf6);
	smb328a_write_if_diff(client, SMB328A_CELL_TEMPERATURE_MONITOR, 0x00);
	smb328a_write_if_diff(client, SMB328A_INTERRUPT_SIGNAL_SELECTION, 0x00);

	/* Enable charging: 0x8c for AC (fast), 0x88 for USB */
	i2c_smbus_write_byte_data(client, SMB328A_COMMAND,
				  mode == SMB328A_CABLE_AC ? 0x8c : 0x88);
}

static void smb328a_extcon_worker(struct work_struct *work)
{
	struct smb328a_charger *chg =
		container_of(work, struct smb328a_charger, extcon_work);
	struct extcon_dev *edev = chg->edev;
	enum smb328a_cable_mode mode = SMB328A_CABLE_NONE;
	enum power_supply_type psy_type = POWER_SUPPLY_TYPE_USB;
	int current_limit = 0;

	if (extcon_get_state(edev, EXTCON_CHG_USB_DCP) > 0 ||
	    extcon_get_state(edev, EXTCON_CHG_USB_FAST) > 0 ||
	    extcon_get_state(edev, EXTCON_CHG_USB_SLOW) > 0) {
		mode = SMB328A_CABLE_AC;
		psy_type = POWER_SUPPLY_TYPE_MAINS;
		current_limit = 1000000;
	} else if (extcon_get_state(edev, EXTCON_CHG_USB_CDP) > 0) {
		mode = SMB328A_CABLE_AC;
		psy_type = POWER_SUPPLY_TYPE_USB;
		current_limit = 1000000;
	} else if (extcon_get_state(edev, EXTCON_CHG_USB_SDP) > 0) {
		mode = SMB328A_CABLE_USB;
		psy_type = POWER_SUPPLY_TYPE_USB;
		current_limit = 500000;
	}

	chg->mode = mode;
	chg->psy_desc.type = psy_type;
	chg->current_limit = current_limit;

	smb328a_configure(chg, mode);
	dev_info(&chg->client->dev, "charger mode=%d limit=%duA\n",
		 mode, current_limit);

	power_supply_changed(chg->psy);
}

static int smb328a_extcon_evt(struct notifier_block *nb,
			      unsigned long event, void *param)
{
	struct smb328a_charger *chg =
		container_of(nb, struct smb328a_charger, extcon_nb);

	schedule_work(&chg->extcon_work);
	return NOTIFY_OK;
}

static int smb328a_get_property(struct power_supply *psy,
				enum power_supply_property psp,
				union power_supply_propval *val)
{
	struct smb328a_charger *chg = power_supply_get_drvdata(psy);
	int st_a, st_c;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		if (chg->mode == SMB328A_CABLE_NONE) {
			val->intval = POWER_SUPPLY_STATUS_DISCHARGING;
			break;
		}
		st_c = i2c_smbus_read_byte_data(chg->client,
						SMB328A_BATTERY_CHARGING_STATUS_C);
		if (st_c < 0)
			return st_c;
		if ((st_c & 0xc0) == 0xc0)
			val->intval = POWER_SUPPLY_STATUS_FULL;
		else if ((st_c & 0x01) && (st_c & 0x06) && !(st_c & 0x30))
			val->intval = POWER_SUPPLY_STATUS_CHARGING;
		else
			val->intval = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	case POWER_SUPPLY_PROP_HEALTH:
		st_a = i2c_smbus_read_byte_data(chg->client,
						SMB328A_BATTERY_CHARGING_STATUS_A);
		st_c = i2c_smbus_read_byte_data(chg->client,
						SMB328A_BATTERY_CHARGING_STATUS_C);
		if (st_a < 0 || st_c < 0)
			return -EIO;
		if ((st_c & 0x01) && !(st_a & 0x02))
			val->intval = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
		else
			val->intval = POWER_SUPPLY_HEALTH_GOOD;
		break;
	case POWER_SUPPLY_PROP_PRESENT:
		val->intval = 1;
		break;
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = (chg->mode != SMB328A_CABLE_NONE) ? 1 : 0;
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = chg->current_limit;
		break;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
		val->intval = chg->current_limit > 0 ? 5000000 : 0;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const struct power_supply_desc smb328a_psy_desc_template = {
	.name		= "smb328a_charger",
	.type		= POWER_SUPPLY_TYPE_USB,
	.get_property	= smb328a_get_property,
	.properties	= smb328a_props,
	.num_properties	= ARRAY_SIZE(smb328a_props),
};

static int smb328a_probe(struct i2c_client *client)
{
	struct smb328a_charger *chg;
	struct power_supply_config psy_cfg = {};
	int st_a, st_c, ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_BYTE_DATA))
		return -EIO;

	st_c = i2c_smbus_read_byte_data(client, SMB328A_BATTERY_CHARGING_STATUS_C);
	if (st_c < 0)
		return dev_err_probe(&client->dev, -ENODEV,
				     "SMB328A not responding at 0x%02x\n",
				     client->addr);
	st_a = i2c_smbus_read_byte_data(client, SMB328A_BATTERY_CHARGING_STATUS_A);

	chg = devm_kzalloc(&client->dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;

	chg->client = client;
	chg->psy_desc = smb328a_psy_desc_template;
	i2c_set_clientdata(client, chg);

	chg->edev = extcon_get_extcon_dev("max8997-muic");
	if (IS_ERR_OR_NULL(chg->edev))
		return -EPROBE_DEFER;

	psy_cfg.drv_data = chg;
	psy_cfg.supplied_to = smb328a_supplied_to;
	psy_cfg.num_supplicants = ARRAY_SIZE(smb328a_supplied_to);

	chg->psy = devm_power_supply_register(&client->dev, &chg->psy_desc,
					      &psy_cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(&client->dev, PTR_ERR(chg->psy),
				     "failed to register smb328a power supply\n");

	ret = devm_work_autocancel(&client->dev, &chg->extcon_work,
				   smb328a_extcon_worker);
	if (ret)
		return ret;

	chg->extcon_nb.notifier_call = smb328a_extcon_evt;
	ret = devm_extcon_register_notifier_all(&client->dev, chg->edev,
						&chg->extcon_nb);
	if (ret)
		return dev_err_probe(&client->dev, ret,
				     "failed to register extcon notifier\n");

	dev_info(&client->dev, "SMB328A detected (stA=0x%02x stC=0x%02x)\n",
		 st_a >= 0 ? st_a : 0, st_c);
	schedule_work(&chg->extcon_work);

	return 0;
}

static const struct of_device_id smb328a_of_match[] = {
	{ .compatible = "summit,smb328a" },
	{ }
};
MODULE_DEVICE_TABLE(of, smb328a_of_match);

static const struct i2c_device_id smb328a_id[] = {
	{ "smb328a" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, smb328a_id);

static struct i2c_driver smb328a_driver = {
	.driver = {
		.name = "smb328a-charger",
		.of_match_table = smb328a_of_match,
	},
	.probe = smb328a_probe,
	.id_table = smb328a_id,
};
module_i2c_driver(smb328a_driver);

MODULE_DESCRIPTION("Summit SMB328A Battery Charger driver");
MODULE_LICENSE("GPL");
