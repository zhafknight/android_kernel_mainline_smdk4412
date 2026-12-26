// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Galaxy Note 10.1 keyboard dock, connected to the UART of the 30-pin
 * connector
 */

#include <linux/completion.h>
#include <linux/console.h>
#include <linux/delay.h>
#include <linux/extcon/extcon-samsung-30pin.h>
#include <linux/input.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/serdev.h>
#include <linux/workqueue.h>

#define KBD_BAUD		9600
#define CONSOLE_BAUD		115200
#define HANDSHAKE_MS		700
#define LONG_PRESS_MS		333
#define ACK_DELAY_MS		5
#define TX_TIMEOUT_MS		50

#define KBD_RELEASE		BIT(7)
#define KBD_CODES		128

#define CODE_RELEASE_ALL	0x00
#define CODE_IDLE		0x10
#define CODE_PREV		0x45
#define CODE_NEXT		0x48
#define CODE_ISO		0x31
#define CODE_UNIV_DOCK		0x68
#define CODE_UNIV_CHG_USB	0x69
#define CODE_UNIV_USB_IN	0x6a
#define CODE_UNIV_CHG_TA	0x6b
#define CODE_UNIV_USB_OUT	0x6c
#define CODE_CAPS_ON		0xca
#define CODE_CAPS_OFF		0xcb
#define CODE_LAYOUT_US		0xeb
#define CODE_LAYOUT_UK		0xec

struct p4kbd {
	struct serdev_device *serdev;
	struct sec30pin_keyboard con;
	struct console *console;
	struct input_dev *input;
	struct completion handshake;
	struct delayed_work long_press_work;
	struct work_struct ack_work;
	struct work_struct led_work;
	/* protects opened, the works may still run when the dock is gone */
	struct mutex tx_lock;
	unsigned short keycode[KBD_CODES];
	u8 layout;
	u8 ack;
	u8 held;
	bool long_press;
	bool universal;
	bool caps_led;
	bool opened;
};

static const unsigned short p4kbd_keycodes[KBD_CODES] = {
	[0x04] = KEY_A,
	[0x05] = KEY_B,
	[0x06] = KEY_C,
	[0x07] = KEY_D,
	[0x08] = KEY_E,
	[0x09] = KEY_F,
	[0x0a] = KEY_G,
	[0x0b] = KEY_H,
	[0x0c] = KEY_I,
	[0x0d] = KEY_J,
	[0x0e] = KEY_K,
	[0x0f] = KEY_L,
	[0x10] = KEY_M,
	[0x11] = KEY_N,
	[0x12] = KEY_O,
	[0x13] = KEY_P,
	[0x14] = KEY_Q,
	[0x15] = KEY_R,
	[0x16] = KEY_S,
	[0x17] = KEY_T,
	[0x18] = KEY_U,
	[0x19] = KEY_V,
	[0x1a] = KEY_W,
	[0x1b] = KEY_X,
	[0x1c] = KEY_Y,
	[0x1d] = KEY_Z,
	[0x1e] = KEY_1,
	[0x1f] = KEY_2,
	[0x20] = KEY_3,
	[0x21] = KEY_4,
	[0x22] = KEY_5,
	[0x23] = KEY_6,
	[0x24] = KEY_7,
	[0x25] = KEY_8,
	[0x26] = KEY_9,
	[0x27] = KEY_0,
	[0x28] = KEY_ENTER,
	[0x29] = KEY_BACK,
	[0x2a] = KEY_BACKSPACE,
	[0x2b] = KEY_TAB,
	[0x2c] = KEY_SPACE,
	[0x2d] = KEY_MINUS,
	[0x2e] = KEY_EQUAL,
	[0x2f] = KEY_LEFTBRACE,
	[0x30] = KEY_RIGHTBRACE,
	[0x31] = KEY_HOME,
	[0x33] = KEY_SEMICOLON,
	[0x34] = KEY_APOSTROPHE,
	[0x35] = KEY_GRAVE,
	[0x36] = KEY_COMMA,
	[0x37] = KEY_DOT,
	[0x38] = KEY_SLASH,
	[0x39] = KEY_CAPSLOCK,
	[0x3a] = KEY_TIME,
	[0x3b] = KEY_F3,
	[0x3c] = KEY_WWW,
	[0x3d] = KEY_EMAIL,
	[0x3e] = KEY_SCREENLOCK,
	[0x3f] = KEY_BRIGHTNESSDOWN,
	[0x40] = KEY_BRIGHTNESSUP,
	[0x41] = KEY_MUTE,
	[0x42] = KEY_VOLUMEDOWN,
	[0x43] = KEY_VOLUMEUP,
	[0x44] = KEY_PLAY,
	[0x45] = KEY_REWIND,
	[0x46] = KEY_F15,
	[0x48] = KEY_FASTFORWARD,
	[0x49] = KEY_MENU,
	[0x4c] = KEY_DELETE,
	[0x4f] = KEY_RIGHT,
	[0x50] = KEY_LEFT,
	[0x51] = KEY_DOWN,
	[0x52] = KEY_UP,
	[0x53] = KEY_NUMLOCK,
	[0x54] = KEY_KPSLASH,
	[0x55] = KEY_APOSTROPHE,
	[0x56] = KEY_KPMINUS,
	[0x57] = KEY_KPPLUS,
	[0x58] = KEY_KPENTER,
	[0x59] = KEY_KP1,
	[0x5a] = KEY_KP2,
	[0x5b] = KEY_KP3,
	[0x5c] = KEY_KP4,
	[0x5d] = KEY_KP5,
	[0x5e] = KEY_KP6,
	[0x5f] = KEY_KP7,
	[0x60] = KEY_KP8,
	[0x61] = KEY_KP9,
	[0x62] = KEY_KPDOT,
	[0x64] = KEY_BACKSLASH,
	[0x65] = KEY_F22,
	[0x70] = KEY_HANGEUL,
	[0x71] = KEY_HANJA,
	[0x72] = KEY_LEFTCTRL,
	[0x73] = KEY_LEFTSHIFT,
	[0x74] = KEY_F20,
	[0x75] = KEY_SEARCH,
	[0x76] = KEY_RIGHTALT,
	[0x77] = KEY_RIGHTSHIFT,
	[0x78] = KEY_F21,
	[0x7f] = KEY_F17,
};

static void p4kbd_send(struct p4kbd *kbd, u8 code)
{
	mutex_lock(&kbd->tx_lock);
	if (kbd->opened)
		serdev_device_write_buf(kbd->serdev, &code, 1);
	mutex_unlock(&kbd->tx_lock);
}

static void p4kbd_report(struct p4kbd *kbd, unsigned int key, bool press)
{
	if (key == KEY_RESERVED)
		return;

	input_report_key(kbd->input, key, press);
	input_sync(kbd->input);
}

static void p4kbd_release_all(struct p4kbd *kbd)
{
	int i;

	for (i = 0; i < KBD_CODES; i++)
		if (kbd->keycode[i] != KEY_RESERVED)
			input_report_key(kbd->input, kbd->keycode[i], 0);
	input_sync(kbd->input);
}

/* The two track keys seek when they are held */
static void p4kbd_long_press_work(struct work_struct *work)
{
	struct p4kbd *kbd = container_of(to_delayed_work(work), struct p4kbd,
					 long_press_work);

	kbd->long_press = true;
	p4kbd_report(kbd, kbd->keycode[kbd->held], true);
}

static void p4kbd_track_key(struct p4kbd *kbd, u8 code, bool press)
{
	unsigned int key = code == CODE_NEXT ? KEY_NEXTSONG : KEY_PREVIOUSSONG;

	cancel_delayed_work_sync(&kbd->long_press_work);

	if (press) {
		kbd->held = code;
		kbd->long_press = false;
		schedule_delayed_work(&kbd->long_press_work,
				      msecs_to_jiffies(LONG_PRESS_MS));
	} else if (kbd->long_press) {
		kbd->long_press = false;
		p4kbd_report(kbd, kbd->keycode[code], false);
	} else {
		p4kbd_report(kbd, key, true);
		p4kbd_report(kbd, key, false);
	}
}

/* The universal dock has a USB port and wants its messages repeated */
static void p4kbd_ack_work(struct work_struct *work)
{
	struct p4kbd *kbd = container_of(work, struct p4kbd, ack_work);
	u8 code = READ_ONCE(kbd->ack);

	msleep(ACK_DELAY_MS);
	p4kbd_send(kbd, code);

	switch (code) {
	case CODE_UNIV_DOCK:
		kbd->universal = true;
		fallthrough;
	case CODE_UNIV_USB_OUT:
		sec30pin_keyboard_set_host(&kbd->con, true);
		break;
	case CODE_UNIV_USB_IN:
		sec30pin_keyboard_set_host(&kbd->con, false);
		break;
	}
}

static void p4kbd_led_work(struct work_struct *work)
{
	struct p4kbd *kbd = container_of(work, struct p4kbd, led_work);

	p4kbd_send(kbd, READ_ONCE(kbd->caps_led) ? CODE_CAPS_ON : CODE_CAPS_OFF);
}

static int p4kbd_event(struct input_dev *input, unsigned int type,
		       unsigned int code, int value)
{
	struct p4kbd *kbd = input_get_drvdata(input);

	if (type != EV_LED || code != LED_CAPSL)
		return -EINVAL;

	WRITE_ONCE(kbd->caps_led, value);
	schedule_work(&kbd->led_work);

	return 0;
}

static void p4kbd_process(struct p4kbd *kbd, u8 code)
{
	if (!kbd->layout) {
		if (code == CODE_LAYOUT_US || code == CODE_LAYOUT_UK) {
			kbd->layout = code;
			complete(&kbd->handshake);
		}
		return;
	}

	if (code >= CODE_UNIV_DOCK && code <= CODE_UNIV_USB_OUT) {
		WRITE_ONCE(kbd->ack, code);
		schedule_work(&kbd->ack_work);
		return;
	}

	/* nothing to report to until identify() has seen the handshake */
	if (!smp_load_acquire(&kbd->input))
		return;

	switch (code) {
	case CODE_RELEASE_ALL:
		p4kbd_release_all(kbd);
		break;
	case CODE_CAPS_ON:
	case CODE_CAPS_OFF:
	case CODE_LAYOUT_US:
	case CODE_LAYOUT_UK:
		break;
	case CODE_PREV:
	case CODE_NEXT:
	case CODE_PREV | KBD_RELEASE:
	case CODE_NEXT | KBD_RELEASE:
		p4kbd_track_key(kbd, code & ~KBD_RELEASE,
				!(code & KBD_RELEASE));
		break;
	default:
		p4kbd_report(kbd, kbd->keycode[code & ~KBD_RELEASE],
			     !(code & KBD_RELEASE));
		break;
	}
}

static size_t p4kbd_receive(struct serdev_device *serdev, const u8 *buf,
			    size_t count)
{
	struct p4kbd *kbd = serdev_device_get_drvdata(serdev);
	size_t i;

	for (i = 0; i < count; i++)
		p4kbd_process(kbd, buf[i]);

	return count;
}

static const struct serdev_device_ops p4kbd_serdev_ops = {
	.receive_buf = p4kbd_receive,
	.write_wakeup = serdev_device_write_wakeup,
};

static int p4kbd_open(struct sec30pin_keyboard *con)
{
	struct p4kbd *kbd = container_of(con, struct p4kbd, con);
	int ret;

	kbd->layout = 0;
	kbd->universal = false;
	kbd->long_press = false;
	reinit_completion(&kbd->handshake);

	/* kernel messages would be typed into the dock */
	if (kbd->console)
		console_suspend(kbd->console);

	ret = serdev_device_open(kbd->serdev);
	if (ret) {
		dev_err(&kbd->serdev->dev, "failed to open UART: %d\n", ret);
		if (kbd->console)
			console_resume(kbd->console);
		return ret;
	}

	serdev_device_set_flow_control(kbd->serdev, false);
	serdev_device_set_baudrate(kbd->serdev, KBD_BAUD);

	mutex_lock(&kbd->tx_lock);
	kbd->opened = true;
	mutex_unlock(&kbd->tx_lock);

	return 0;
}

static bool p4kbd_identify(struct sec30pin_keyboard *con)
{
	struct p4kbd *kbd = container_of(con, struct p4kbd, con);
	struct device *dev = &kbd->serdev->dev;
	struct input_dev *input;
	int i, ret;

	if (!wait_for_completion_timeout(&kbd->handshake,
					 msecs_to_jiffies(HANDSHAKE_MS)))
		return false;

	input = input_allocate_device();
	if (!input)
		return false;

	memcpy(kbd->keycode, p4kbd_keycodes, sizeof(kbd->keycode));
	kbd->keycode[CODE_ISO] = kbd->layout == CODE_LAYOUT_UK ?
				 KEY_NUMERIC_POUND : KEY_BACKSLASH;

	input->name = "sec_keyboard";
	input->phys = "30pin/input0";
	input->id.bustype = BUS_RS232;
	input->dev.parent = dev;
	input->event = p4kbd_event;
	input->keycode = kbd->keycode;
	input->keycodesize = sizeof(kbd->keycode[0]);
	input->keycodemax = KBD_CODES;
	input_set_drvdata(input, kbd);

	for (i = 0; i < KBD_CODES; i++)
		if (kbd->keycode[i] != KEY_RESERVED)
			input_set_capability(input, EV_KEY, kbd->keycode[i]);
	input_set_capability(input, EV_KEY, KEY_NEXTSONG);
	input_set_capability(input, EV_KEY, KEY_PREVIOUSSONG);
	input_set_capability(input, EV_LED, LED_CAPSL);

	ret = input_register_device(input);
	if (ret) {
		dev_err(dev, "failed to register keyboard: %d\n", ret);
		input_free_device(input);
		return false;
	}

	smp_store_release(&kbd->input, input);
	dev_info(dev, "%s keyboard\n",
		 kbd->layout == CODE_LAYOUT_UK ? "UK" : "US");

	return true;
}

static void p4kbd_close(struct sec30pin_keyboard *con)
{
	struct p4kbd *kbd = container_of(con, struct p4kbd, con);

	mutex_lock(&kbd->tx_lock);
	kbd->opened = false;
	mutex_unlock(&kbd->tx_lock);

	/* the console takes over the settings of the closed port */
	serdev_device_set_baudrate(kbd->serdev, CONSOLE_BAUD);
	serdev_device_close(kbd->serdev);

	cancel_delayed_work_sync(&kbd->long_press_work);
	cancel_work_sync(&kbd->ack_work);
	if (kbd->input)
		input_unregister_device(kbd->input);
	kbd->input = NULL;
	cancel_work_sync(&kbd->led_work);

	if (kbd->console)
		console_resume(kbd->console);
}

static struct console *p4kbd_find_console(struct device_node *np)
{
	struct device_node *uart = of_get_parent(np);
	int line = of_alias_get_id(uart, "serial");
	struct console *con, *found = NULL;

	of_node_put(uart);

	console_list_lock();
	for_each_console(con)
		if (!strcmp(con->name, "ttySAC") && con->index == line)
			found = con;
	console_list_unlock();

	return found;
}

static int p4kbd_probe(struct serdev_device *serdev)
{
	struct device *dev = &serdev->dev;
	struct device_node *np;
	struct p4kbd *kbd;
	int ret;

	kbd = devm_kzalloc(dev, sizeof(*kbd), GFP_KERNEL);
	if (!kbd)
		return -ENOMEM;

	kbd->serdev = serdev;
	kbd->con.open = p4kbd_open;
	kbd->con.identify = p4kbd_identify;
	kbd->con.close = p4kbd_close;
	kbd->console = p4kbd_find_console(dev->of_node);
	mutex_init(&kbd->tx_lock);
	init_completion(&kbd->handshake);
	INIT_DELAYED_WORK(&kbd->long_press_work, p4kbd_long_press_work);
	INIT_WORK(&kbd->ack_work, p4kbd_ack_work);
	INIT_WORK(&kbd->led_work, p4kbd_led_work);

	serdev_device_set_drvdata(serdev, kbd);
	serdev_device_set_client_ops(serdev, &p4kbd_serdev_ops);

	np = of_parse_phandle(dev->of_node, "samsung,connector", 0);
	if (!np)
		return dev_err_probe(dev, -EINVAL, "no connector\n");

	ret = sec30pin_register_keyboard(np, &kbd->con);
	of_node_put(np);

	return dev_err_probe(dev, ret, "connector not ready\n");
}

static void p4kbd_remove(struct serdev_device *serdev)
{
	struct p4kbd *kbd = serdev_device_get_drvdata(serdev);

	sec30pin_unregister_keyboard(&kbd->con);
}

static int p4kbd_suspend(struct device *dev)
{
	struct p4kbd *kbd = dev_get_drvdata(dev);

	if (!kbd->input)
		return 0;

	p4kbd_release_all(kbd);
	if (!kbd->universal) {
		p4kbd_send(kbd, CODE_IDLE);
		serdev_device_wait_until_sent(kbd->serdev,
					      msecs_to_jiffies(TX_TIMEOUT_MS));
	}

	return 0;
}

static int p4kbd_resume(struct device *dev)
{
	struct p4kbd *kbd = dev_get_drvdata(dev);

	/* the UART driver has just restarted the console */
	if (kbd->opened && kbd->console)
		console_suspend(kbd->console);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(p4kbd_pm_ops, p4kbd_suspend, p4kbd_resume);

static const struct of_device_id p4kbd_of_match[] = {
	{ .compatible = "samsung,p4note-keyboard-dock" },
	{ }
};
MODULE_DEVICE_TABLE(of, p4kbd_of_match);

static struct serdev_device_driver p4kbd_driver = {
	.probe	= p4kbd_probe,
	.remove	= p4kbd_remove,
	.driver	= {
		.name		= "p4note-keyboard-dock",
		.of_match_table	= p4kbd_of_match,
		.pm		= pm_sleep_ptr(&p4kbd_pm_ops),
	},
};
module_serdev_device_driver(p4kbd_driver);

MODULE_DESCRIPTION("Samsung Galaxy Note 10.1 keyboard dock driver");
MODULE_LICENSE("GPL");
