/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef _LINUX_INPUT_WACOM_W9000_H
#define _LINUX_INPUT_WACOM_W9000_H

#include <linux/types.h>

#if IS_REACHABLE(CONFIG_TOUCHSCREEN_WACOM_W9000)
bool wacom_w9000_pen_near(unsigned int hold_ms);
#else
static inline bool wacom_w9000_pen_near(unsigned int hold_ms)
{
	return false;
}
#endif

#endif
