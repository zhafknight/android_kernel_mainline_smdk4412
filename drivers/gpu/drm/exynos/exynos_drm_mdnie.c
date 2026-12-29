// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos4412 mDNIe (mobile Digital Natural image engine) and IELCD.
 *
 * With the mDNIe path selected, FIMD0 feeds its output into the mDNIe
 * through the local path and IELCD, a reduced FIMD, drives the RGB pads
 * with a copy of the FIMD timings.
 *
 * Based on Samsung's 3.4 driver (drivers/video/samsung/mdnie.c,
 * s3cfb_mdnie.c, s3cfb_ielcd.c) and the CyanogenMod RGB adjustment.
 *
 * Copyright (c) 2009-2012 Samsung Electronics
 * Copyright (c) 2016 The CyanogenMod Project
 */

#include <linux/clk.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/slab.h>
#include <linux/sysfs.h>

#include <video/samsung_fimd.h>

#include "exynos_drm_mdnie.h"

#define END_SEQ			0xffff

#define MDNIE_BANK_SEL		0x0000
#define MDNIE_R1		0x0001
#define MDNIE_R1_INPUT_MASK	BIT(10)
#define MDNIE_WIDTH		0x0003
#define MDNIE_HEIGHT		0x0004
#define MDNIE_EFFECT		0x0008
#define MDNIE_SCR_FIRST		0x00e1
#define MDNIE_SCR_RGB_LAST	0x00e9
#define MDNIE_SCR_LAST		0x00ec
#define MDNIE_MASK		0x00ff
#define MDNIE_MASK_ALL		0x9fff
#define MDNIE_SIZE_MASK		0x7ff

#define EFFECT_CC		BIT(7)
#define EFFECT_SCR		BIT(5)
#define EFFECT_CS		BIT(3)
#define EFFECT_DE		BIT(2)

#define IELCD_VIDCON0		0x0000
#define IELCD_VIDCON1		0x0004
#define IELCD_VIDTCON0		0x0010
#define IELCD_VIDTCON1		0x0014
#define IELCD_VIDTCON2		0x0018
#define IELCD_WINCON0		0x0020
#define IELCD_SHADOWCON		0x0034
#define IELCD_VIDOSD0A		0x0040
#define IELCD_VIDOSD0B		0x0044
#define IELCD_VIDOSD0C		0x0048
#define IELCD_GPOUTCON0		0x0278
#define IELCD_MAGIC_KEY		0x2ff47

#define IELCD_POLARITY		(VIDCON1_INV_VCLK | VIDCON1_INV_HSYNC | \
				 VIDCON1_INV_VSYNC | VIDCON1_INV_VDEN)
#define IELCD_VCLKEN		BIT(5)
#define IELCD_BPP_ARGB8888	(0xd << 2)

enum mdnie_mode {
	MDNIE_DYNAMIC,
	MDNIE_STANDARD,
	MDNIE_NATURAL,
	MDNIE_MOVIE,
	MDNIE_AUTO,
	MDNIE_MODE_MAX,
};

enum mdnie_scenario {
	UI_MODE,
	VIDEO_MODE,
	VIDEO_WARM_MODE,
	VIDEO_COLD_MODE,
	CAMERA_MODE,
	NAVI_MODE,
	GALLERY_MODE,
	VT_MODE,
	BROWSER_MODE,
	EBOOK_MODE,
	EMAIL_MODE,
	SCENARIO_MAX,
};

enum mdnie_accessibility {
	ACCESSIBILITY_OFF,
	NEGATIVE,
	COLOR_BLIND,
	SCREEN_CURTAIN,
	GRAYSCALE,
	GRAYSCALE_NEGATIVE,
	ACCESSIBILITY_MAX,
};

enum mdnie_cabc {
	CABC_OFF,
	CABC_ON,
	CABC_MAX,
};

struct mdnie_table {
	const char *name;
	const u16 *seq;
};

#include "exynos_drm_mdnie_p4note.h"

/* SCR corner outputs RrCr..KbWb for the accessibility modes not in tables */
static const u16 scr_screen_curtain[12];

static const u16 scr_grayscale[12] = {
	0x4cb3, 0x4cb3, 0x4cb3,
	0x9669, 0x9669, 0x9669,
	0x1de2, 0x1de2, 0x1de2,
	0x00ff, 0x00ff, 0x00ff,
};

static const u16 scr_grayscale_negative[12] = {
	0xb34c, 0xb34c, 0xb34c,
	0x6996, 0x6996, 0x6996,
	0xe21d, 0xe21d, 0xe21d,
	0xff00, 0xff00, 0xff00,
};

static const u16 scr_identity[12] = {
	0xff00, 0x00ff, 0x00ff,
	0x00ff, 0xff00, 0x00ff,
	0x00ff, 0x00ff, 0xff00,
	0x00ff, 0x00ff, 0x00ff,
};

struct exynos_mdnie {
	struct device *dev;
	struct device *sdev;
	void __iomem *regs;
	void __iomem *ielcd;
	struct clk *clk;
	struct clk *sclk;
	struct mutex lock;
	bool enabled;
	u32 timing[4];

	enum mdnie_mode mode;
	enum mdnie_scenario scenario;
	enum mdnie_accessibility accessibility;
	bool bypass;
	u16 color_blind[9];
	bool color_blind_set;
	u8 r_adj, g_adj, b_adj;
	bool rgb_adj_enable;
};

static struct class *mdnie_class;

static inline void mdnie_write(struct exynos_mdnie *m, u32 reg, u32 val)
{
	writel(val, m->regs + reg * 4);
}

static inline u32 mdnie_read(struct exynos_mdnie *m, u32 reg)
{
	return readl(m->regs + reg * 4);
}

static u8 rgb_scale(u8 val, u8 adj)
{
	return val * adj / 255;
}

static u16 mdnie_rgb_adjust(struct exynos_mdnie *m, u32 reg, u16 val)
{
	u8 adj;

	if (!m->rgb_adj_enable)
		return val;

	switch (reg % 3) {
	case 0:
		adj = m->r_adj;
		break;
	case 1:
		adj = m->g_adj;
		break;
	default:
		adj = m->b_adj;
		break;
	}

	return rgb_scale(val >> 8, adj) << 8 | rgb_scale(val & 0xff, adj);
}

static bool mdnie_rgb_adjusted(struct exynos_mdnie *m)
{
	return m->rgb_adj_enable &&
	       (m->r_adj != 255 || m->g_adj != 255 || m->b_adj != 255);
}

static const struct mdnie_table *mdnie_pick(struct exynos_mdnie *m,
					     const u16 **scr)
{
	*scr = NULL;

	if (m->bypass) {
		*scr = scr_identity;
		return &p4note_negative[CABC_OFF];
	}

	switch (m->accessibility) {
	case NEGATIVE:
		return &p4note_negative[CABC_OFF];
	case COLOR_BLIND:
		return &p4note_color_blind[CABC_OFF];
	case SCREEN_CURTAIN:
		*scr = scr_screen_curtain;
		return &p4note_negative[CABC_OFF];
	case GRAYSCALE:
		*scr = scr_grayscale;
		return &p4note_negative[CABC_OFF];
	case GRAYSCALE_NEGATIVE:
		*scr = scr_grayscale_negative;
		return &p4note_negative[CABC_OFF];
	default:
		break;
	}

	return &p4note_tuning[CABC_OFF][m->mode][m->scenario];
}

static void mdnie_apply(struct exynos_mdnie *m)
{
	const struct mdnie_table *t;
	const u16 *scr, *seq;
	u32 bank = 0;
	int i;

	lockdep_assert_held(&m->lock);

	if (!m->enabled)
		return;

	t = mdnie_pick(m, &scr);
	seq = t->seq;

	mdnie_write(m, MDNIE_MASK, MDNIE_MASK_ALL);

	for (i = 0; seq[i] != END_SEQ; i += 2) {
		u32 reg = seq[i];
		u16 val = seq[i + 1];

		if (reg == MDNIE_BANK_SEL)
			bank = val;

		if (bank == 0 && reg == MDNIE_EFFECT) {
			if (m->bypass)
				val = EFFECT_SCR;
			else if (m->mode == MDNIE_NATURAL && !m->accessibility)
				val &= ~(EFFECT_CC | EFFECT_CS | EFFECT_DE);
			if (mdnie_rgb_adjusted(m))
				val |= EFFECT_SCR;
		} else if (bank == 0 && reg >= MDNIE_SCR_FIRST &&
			   reg <= MDNIE_SCR_LAST) {
			if (scr)
				val = scr[reg - MDNIE_SCR_FIRST];
			else if (m->accessibility == COLOR_BLIND &&
				 m->color_blind_set && reg <= MDNIE_SCR_RGB_LAST)
				val = m->color_blind[reg - MDNIE_SCR_FIRST];
			if (m->accessibility != SCREEN_CURTAIN && !m->bypass)
				val = mdnie_rgb_adjust(m, reg, val);
		}

		mdnie_write(m, reg, val);
	}

	mdnie_write(m, MDNIE_MASK, 0);

	dev_dbg(m->dev, "mdnie: %s%s\n", t->name,
		m->mode == MDNIE_NATURAL ? " (natural)" : "");
}

static void ielcd_start(struct exynos_mdnie *m, void __iomem *fimd,
			u32 vidcon0)
{
	u32 size = readl(fimd + VIDTCON2);
	u32 xres = (size & 0x7ff) + 1;
	u32 yres = ((size >> 11) & 0x7ff) + 1;

	mdnie_write(m, MDNIE_BANK_SEL, 0);
	mdnie_write(m, MDNIE_R1, mdnie_read(m, MDNIE_R1) & ~MDNIE_R1_INPUT_MASK);
	mdnie_write(m, MDNIE_WIDTH, xres & MDNIE_SIZE_MASK);
	mdnie_write(m, MDNIE_HEIGHT, yres & MDNIE_SIZE_MASK);
	mdnie_write(m, MDNIE_MASK, 0);

	writel(IELCD_MAGIC_KEY, m->ielcd + IELCD_GPOUTCON0);
	writel(readl(fimd + VIDCON1) & IELCD_POLARITY, m->ielcd + IELCD_VIDCON1);
	writel(readl(fimd + VIDTCON0), m->ielcd + IELCD_VIDTCON0);
	writel(readl(fimd + VIDTCON1), m->ielcd + IELCD_VIDTCON1);
	writel(size, m->ielcd + IELCD_VIDTCON2);

	vidcon0 &= ~(VIDCON0_VIDOUT_MASK | IELCD_VCLKEN | VIDCON0_ENVID |
		     VIDCON0_ENVID_F);
	writel(vidcon0, m->ielcd + IELCD_VIDCON0);

	writel(0, m->ielcd + IELCD_VIDOSD0A);
	writel(VIDOSDxB_BOTRIGHT_X(xres - 1) | VIDOSDxB_BOTRIGHT_Y(yres - 1),
	       m->ielcd + IELCD_VIDOSD0B);
	writel(xres * yres, m->ielcd + IELCD_VIDOSD0C);
	writel(WINCONx_ENLOCAL | IELCD_BPP_ARGB8888, m->ielcd + IELCD_WINCON0);

	writel(readl(m->ielcd + IELCD_SHADOWCON) | SHADOWCON_CHx_ENABLE(0),
	       m->ielcd + IELCD_SHADOWCON);
	writel(readl(m->ielcd + IELCD_WINCON0) | WINCONx_ENWIN,
	       m->ielcd + IELCD_WINCON0);

	writel(vidcon0 | VIDCON0_ENVID | VIDCON0_ENVID_F,
	       m->ielcd + IELCD_VIDCON0);
}

static void ielcd_stop(struct exynos_mdnie *m)
{
	u32 val = readl(m->ielcd + IELCD_VIDCON0);

	writel((val | VIDCON0_ENVID) & ~VIDCON0_ENVID_F,
	       m->ielcd + IELCD_VIDCON0);

	if (readl_poll_timeout(m->ielcd + IELCD_VIDCON1, val,
			       !(val & VIDCON1_LINECNT_MASK), 10, 50000))
		dev_warn(m->dev, "mdnie: IELCD did not stop (vidcon0=%#x vidcon1=%#x)\n",
			 readl(m->ielcd + IELCD_VIDCON0), val);
}

void exynos_mdnie_enable(struct exynos_mdnie *m, void __iomem *fimd,
			 u32 vidcon0, unsigned long rate)
{
	u32 timing[4];
	int ret;

	if (!m)
		return;

	timing[0] = readl(fimd + VIDTCON0);
	timing[1] = readl(fimd + VIDTCON1);
	timing[2] = readl(fimd + VIDTCON2);
	timing[3] = vidcon0 & VIDCON0_CLKVAL_F_MASK;

	mutex_lock(&m->lock);

	if (m->enabled && !memcmp(timing, m->timing, sizeof(timing)))
		goto out;

	if (!m->enabled) {
		if (rate && clk_get_rate(m->sclk) != rate)
			clk_set_rate(m->sclk, rate);

		ret = clk_prepare_enable(m->clk);
		if (ret)
			goto err;
		ret = clk_prepare_enable(m->sclk);
		if (ret) {
			clk_disable_unprepare(m->clk);
			goto err;
		}
	} else {
		ielcd_stop(m);
	}

	ielcd_start(m, fimd, vidcon0);
	memcpy(m->timing, timing, sizeof(timing));
	m->enabled = true;
	mdnie_apply(m);
out:
	mutex_unlock(&m->lock);
	return;
err:
	mutex_unlock(&m->lock);
	dev_err(m->dev, "mdnie: failed to enable clocks: %d\n", ret);
}

void exynos_mdnie_disable(struct exynos_mdnie *m)
{
	if (!m)
		return;

	mutex_lock(&m->lock);
	if (m->enabled) {
		ielcd_stop(m);
		clk_disable_unprepare(m->sclk);
		clk_disable_unprepare(m->clk);
		m->enabled = false;
	}
	mutex_unlock(&m->lock);
}

static int mdnie_store_uint(struct exynos_mdnie *m, const char *buf,
			    unsigned int max, unsigned int *out)
{
	unsigned int val;
	int ret;

	ret = kstrtouint(buf, 0, &val);
	if (ret)
		return ret;
	if (val >= max)
		return -EINVAL;

	*out = val;
	return 0;
}

#define MDNIE_ENUM_ATTR(_name, _max)					\
static ssize_t _name##_show(struct device *dev,				\
			    struct device_attribute *attr, char *buf)	\
{									\
	struct exynos_mdnie *m = dev_get_drvdata(dev);			\
									\
	return sysfs_emit(buf, "%u\n", (unsigned int)m->_name);	\
}									\
static ssize_t _name##_store(struct device *dev,			\
			     struct device_attribute *attr,		\
			     const char *buf, size_t count)		\
{									\
	struct exynos_mdnie *m = dev_get_drvdata(dev);			\
	unsigned int val;						\
	int ret;							\
									\
	ret = mdnie_store_uint(m, buf, _max, &val);			\
	if (ret)							\
		return ret;						\
									\
	mutex_lock(&m->lock);						\
	m->_name = val;							\
	mdnie_apply(m);							\
	mutex_unlock(&m->lock);						\
									\
	return count;							\
}									\
static DEVICE_ATTR_RW(_name)

MDNIE_ENUM_ATTR(mode, MDNIE_MODE_MAX);
MDNIE_ENUM_ATTR(scenario, SCENARIO_MAX);
MDNIE_ENUM_ATTR(bypass, 2);
MDNIE_ENUM_ATTR(rgb_adj_enable, 2);

static ssize_t mode_max_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", MDNIE_MODE_MAX);
}
static DEVICE_ATTR_RO(mode_max);

static ssize_t accessibility_show(struct device *dev,
				  struct device_attribute *attr, char *buf)
{
	struct exynos_mdnie *m = dev_get_drvdata(dev);
	int len, i;

	len = sysfs_emit(buf, "%u", m->accessibility);
	if (m->accessibility == COLOR_BLIND && m->color_blind_set)
		for (i = 0; i < ARRAY_SIZE(m->color_blind); i++)
			len += sysfs_emit_at(buf, len, " 0x%04x",
					     m->color_blind[i]);

	return len + sysfs_emit_at(buf, len, "\n");
}

static ssize_t accessibility_store(struct device *dev,
				   struct device_attribute *attr,
				   const char *buf, size_t count)
{
	struct exynos_mdnie *m = dev_get_drvdata(dev);
	unsigned int val, s[9];
	int ret, i;

	ret = sscanf(buf, "%u %x %x %x %x %x %x %x %x %x", &val,
		     &s[0], &s[1], &s[2], &s[3], &s[4], &s[5], &s[6], &s[7],
		     &s[8]);
	if (ret < 1)
		return -EINVAL;
	if (val >= ACCESSIBILITY_MAX)
		val = ACCESSIBILITY_OFF;
	if (val == COLOR_BLIND && ret != 1 && ret != 10)
		return -EINVAL;

	mutex_lock(&m->lock);
	m->accessibility = val;
	if (val == COLOR_BLIND && ret == 10) {
		for (i = 0; i < ARRAY_SIZE(s); i++)
			m->color_blind[i] = s[i];
		m->color_blind_set = true;
	}
	mdnie_apply(m);
	mutex_unlock(&m->lock);

	return count;
}
static DEVICE_ATTR_RW(accessibility);

static ssize_t accessibility_max_show(struct device *dev,
				      struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", ACCESSIBILITY_MAX);
}
static DEVICE_ATTR_RO(accessibility_max);

#define MDNIE_ADJ_ATTR(_name)						\
static ssize_t _name##_show(struct device *dev,				\
			    struct device_attribute *attr, char *buf)	\
{									\
	struct exynos_mdnie *m = dev_get_drvdata(dev);			\
									\
	return sysfs_emit(buf, "%u\n", (unsigned int)m->_name);	\
}									\
static ssize_t _name##_store(struct device *dev,			\
			     struct device_attribute *attr,		\
			     const char *buf, size_t count)		\
{									\
	struct exynos_mdnie *m = dev_get_drvdata(dev);			\
	u8 val;								\
	int ret;							\
									\
	ret = kstrtou8(buf, 0, &val);					\
	if (ret)							\
		return ret;						\
									\
	mutex_lock(&m->lock);						\
	m->_name = max_t(u8, val, 1);					\
	mdnie_apply(m);							\
	mutex_unlock(&m->lock);						\
									\
	return count;							\
}									\
static DEVICE_ATTR_RW(_name)

MDNIE_ADJ_ATTR(r_adj);
MDNIE_ADJ_ATTR(g_adj);
MDNIE_ADJ_ATTR(b_adj);

static ssize_t sensorRGB_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct exynos_mdnie *m = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u %u %u\n", m->r_adj, m->g_adj, m->b_adj);
}

static ssize_t sensorRGB_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct exynos_mdnie *m = dev_get_drvdata(dev);
	unsigned int r, g, b;

	if (sscanf(buf, "%u %u %u", &r, &g, &b) != 3)
		return -EINVAL;

	mutex_lock(&m->lock);
	m->r_adj = clamp(r, 1U, 255U);
	m->g_adj = clamp(g, 1U, 255U);
	m->b_adj = clamp(b, 1U, 255U);
	mdnie_apply(m);
	mutex_unlock(&m->lock);

	return count;
}
static DEVICE_ATTR_RW(sensorRGB);

static struct attribute *mdnie_attrs[] = {
	&dev_attr_mode.attr,
	&dev_attr_mode_max.attr,
	&dev_attr_scenario.attr,
	&dev_attr_bypass.attr,
	&dev_attr_accessibility.attr,
	&dev_attr_accessibility_max.attr,
	&dev_attr_r_adj.attr,
	&dev_attr_g_adj.attr,
	&dev_attr_b_adj.attr,
	&dev_attr_rgb_adj_enable.attr,
	&dev_attr_sensorRGB.attr,
	NULL,
};
ATTRIBUTE_GROUPS(mdnie);

struct exynos_mdnie *exynos_mdnie_get(struct device *dev)
{
	struct device_node *np;
	struct exynos_mdnie *m;
	struct clk *mux, *parent;
	int ret;

	np = of_parse_phandle(dev->of_node, "samsung,mdnie", 0);
	if (!np)
		return NULL;
	if (!of_device_is_available(np)) {
		of_node_put(np);
		return NULL;
	}

	m = kzalloc(sizeof(*m), GFP_KERNEL);
	if (!m) {
		ret = -ENOMEM;
		goto err_node;
	}

	m->dev = dev;
	mutex_init(&m->lock);
	m->mode = MDNIE_STANDARD;
	m->r_adj = m->g_adj = m->b_adj = 255;
	m->rgb_adj_enable = true;

	m->regs = of_iomap(np, 0);
	m->ielcd = of_iomap(np, 1);
	if (!m->regs || !m->ielcd) {
		ret = -ENOMEM;
		goto err_iomap;
	}

	m->clk = of_clk_get_by_name(np, "mdnie");
	if (IS_ERR(m->clk)) {
		ret = PTR_ERR(m->clk);
		goto err_iomap;
	}
	m->sclk = of_clk_get_by_name(np, "sclk_mdnie");
	if (IS_ERR(m->sclk)) {
		ret = PTR_ERR(m->sclk);
		goto err_clk;
	}

	parent = of_clk_get_by_name(np, "mpll");
	mux = clk_get_parent(clk_get_parent(m->sclk));
	if (!IS_ERR(parent)) {
		if (mux)
			clk_set_parent(mux, parent);
		clk_put(parent);
	}

	if (!mdnie_class) {
		mdnie_class = class_create("mdnie");
		if (IS_ERR(mdnie_class)) {
			ret = PTR_ERR(mdnie_class);
			mdnie_class = NULL;
			goto err_sclk;
		}
	}

	m->sdev = device_create_with_groups(mdnie_class, dev, 0, m,
					    mdnie_groups, "mdnie");
	if (IS_ERR(m->sdev)) {
		ret = PTR_ERR(m->sdev);
		goto err_sclk;
	}

	of_node_put(np);
	dev_info(dev, "mDNIe enabled\n");
	return m;

err_sclk:
	clk_put(m->sclk);
err_clk:
	clk_put(m->clk);
err_iomap:
	if (m->ielcd)
		iounmap(m->ielcd);
	if (m->regs)
		iounmap(m->regs);
	kfree(m);
err_node:
	of_node_put(np);
	return ERR_PTR(ret);
}

void exynos_mdnie_put(struct exynos_mdnie *m)
{
	if (IS_ERR_OR_NULL(m))
		return;

	exynos_mdnie_disable(m);
	device_unregister(m->sdev);
	clk_put(m->sclk);
	clk_put(m->clk);
	iounmap(m->ielcd);
	iounmap(m->regs);
	kfree(m);
}
