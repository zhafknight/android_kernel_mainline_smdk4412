/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __LINUX_USB_BASEBAND_XMM6260_H
#define __LINUX_USB_BASEBAND_XMM6260_H

#include <linux/kconfig.h>
#include <linux/types.h>

#if IS_REACHABLE(CONFIG_USB_NET_XMM6260)
void baseband_xmm_link_suspend(void);
void baseband_xmm_link_prepare_resume(void);
void baseband_xmm_link_resume(void);
bool baseband_xmm_link_alive(void);
#else
static inline void baseband_xmm_link_suspend(void) { }
static inline void baseband_xmm_link_prepare_resume(void) { }
static inline void baseband_xmm_link_resume(void) { }
static inline bool baseband_xmm_link_alive(void) { return false; }
#endif

#endif
