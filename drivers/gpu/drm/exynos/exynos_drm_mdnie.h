/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Exynos4412 mDNIe and IELCD, the image enhancer between FIMD0 and the LCD.
 */

#ifndef _EXYNOS_DRM_MDNIE_H_
#define _EXYNOS_DRM_MDNIE_H_

#include <linux/err.h>
#include <linux/types.h>

struct device;
struct exynos_mdnie;

#ifdef CONFIG_DRM_EXYNOS_MDNIE
struct exynos_mdnie *exynos_mdnie_get(struct device *dev);
void exynos_mdnie_put(struct exynos_mdnie *mdnie);
void exynos_mdnie_enable(struct exynos_mdnie *mdnie, void __iomem *fimd,
			 u32 vidcon0, unsigned long rate);
void exynos_mdnie_disable(struct exynos_mdnie *mdnie);
#else
static inline struct exynos_mdnie *exynos_mdnie_get(struct device *dev)
{
	return NULL;
}
static inline void exynos_mdnie_put(struct exynos_mdnie *mdnie) {}
static inline void exynos_mdnie_enable(struct exynos_mdnie *mdnie,
				       void __iomem *fimd, u32 vidcon0,
				       unsigned long rate) {}
static inline void exynos_mdnie_disable(struct exynos_mdnie *mdnie) {}
#endif

#endif
