/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Copyright (C) 2015 Samsung Electronics Co.Ltd
 * Authors: Marek Szyprowski <m.szyprowski@samsung.com>
 */

#ifndef S5P_MFC_IOMMU_H_
#define S5P_MFC_IOMMU_H_

#define S5P_MFC_IOMMU_DMA_BASE	0x20000000lu
#define S5P_MFC_IOMMU_DMA_SIZE	SZ_256M

#if defined(CONFIG_EXYNOS_IOMMU)

#include <linux/iommu.h>

static inline bool exynos_is_iommu_available(struct device *dev)
{
	return dev_iommu_priv_get(dev) != NULL;
}

#else

static inline bool exynos_is_iommu_available(struct device *dev)
{
	return false;
}

#endif

#if defined(CONFIG_EXYNOS_IOMMU) && defined(CONFIG_ARM_DMA_USE_IOMMU)

#include <asm/dma-iommu.h>

static inline void exynos_unconfigure_iommu(struct device *dev)
{
	struct dma_iommu_mapping *mapping = to_dma_iommu_mapping(dev);

	if (!mapping)
		return;
	arm_iommu_detach_device(dev);
	arm_iommu_release_mapping(mapping);
}

/* MFC v5 addresses at most 256 MiB above its base */
static inline int exynos_configure_iommu(struct device *dev,
					 dma_addr_t base, size_t size)
{
	struct dma_iommu_mapping *mapping;
	int ret;

	exynos_unconfigure_iommu(dev);

	mapping = arm_iommu_create_mapping(dev, base, size);
	if (IS_ERR(mapping))
		return PTR_ERR(mapping);

	ret = arm_iommu_attach_device(dev, mapping);
	if (ret)
		arm_iommu_release_mapping(mapping);
	return ret;
}

#else

static inline void exynos_unconfigure_iommu(struct device *dev) { }
static inline int exynos_configure_iommu(struct device *dev,
					 dma_addr_t base, size_t size)
{
	return 0;
}

#endif

#endif /* S5P_MFC_IOMMU_H_ */
