/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __EXTCON_SAMSUNG_30PIN_H
#define __EXTCON_SAMSUNG_30PIN_H

#include <linux/types.h>

struct device_node;
struct sec30pin;

/**
 * struct sec30pin_keyboard - keyboard dock behind the connector UART
 * @open: get ready to receive, the dock is powered up afterwards
 * @identify: wait for the handshake, true if this is a keyboard dock
 * @close: the dock is gone or did not answer
 * @con: set by sec30pin_register_keyboard()
 */
struct sec30pin_keyboard {
	int (*open)(struct sec30pin_keyboard *kbd);
	bool (*identify)(struct sec30pin_keyboard *kbd);
	void (*close)(struct sec30pin_keyboard *kbd);
	struct sec30pin *con;
};

int sec30pin_register_keyboard(struct device_node *np,
			       struct sec30pin_keyboard *kbd);
void sec30pin_unregister_keyboard(struct sec30pin_keyboard *kbd);
void sec30pin_keyboard_set_host(struct sec30pin_keyboard *kbd, bool on);

#endif
