// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Sony ISX012 5MP camera SoC driver
 *
 * Register sequences and power-up timing from the Samsung GT-N8000
 * kernel driver.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/timer.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include <media/media-entity.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

struct isx012_reg {
	u16 addr;
	u32 val;
	u8 len;
};

#include "isx012_regs.h"

#define ISX012_REG_INTSTS		0x000e
#define ISX012_REG_INTCLR		0x0012
#define ISX012_REG_MODESEL		0x0081
#define ISX012_REG_HSIZE_MONI		0x0090
#define ISX012_REG_HSIZE_CAP		0x0092
#define ISX012_REG_VSIZE_MONI		0x0096
#define ISX012_REG_VSIZE_CAP		0x0098
#define ISX012_REG_SLEEP		0x00bf
#define ISX012_REG_STREAMSTS		0x00dc
#define ISX012_REG_ISOSENS_OUT		0x019a
#define ISX012_REG_SHT_TIME_OUT_L	0x019c
#define ISX012_REG_SHT_TIME_OUT_H	0x019e
#define ISX012_REG_CPUEXT		0x5000
#define ISX012_REG_ENDIAN_SEL		0x5008
#define ISX012_REG_AF_STATE		0x8b8a
#define ISX012_REG_AF_RESULT		0x8b8b

#define ISX012_INT_OM			BIT(0)
#define ISX012_INT_CM			BIT(1)
#define ISX012_INT_AF			BIT(4)
#define ISX012_CPUEXT_AE_HOLD		BIT(1)
#define ISX012_CPUEXT_AWB_HOLD		BIT(2)

#define ISX012_CNT_OM			30
#define ISX012_CNT_CM			280
#define ISX012_CNT_STREAMOFF		300
#define ISX012_CNT_AF			550

#define ISX012_MCLK_FREQ		24000000
#define ISX012_BURST_LEN		256

#define ISX012_PREVIEW_MAX_W		1280
#define ISX012_PREVIEW_MAX_H		720

static const char * const isx012_supply_names[] = {
	"vdd-core", "vddio", "vdd-af",
};

#define ISX012_NUM_SUPPLIES ARRAY_SIZE(isx012_supply_names)

struct isx012_size {
	u16 width;
	u16 height;
	bool capture;
};

static const struct isx012_size isx012_sizes[] = {
	{  176,  144, false },
	{  320,  240, false },
	{  352,  288, false },
	{  528,  432, false },
	{  640,  480, false },
	{  720,  480, false },
	{  880,  720, false },
	{ 1024,  576, false },
	{ 1024,  768, false },
	{ 1280,  720, false },
	{  960,  720, true },
	{ 1536,  864, true },
	{ 1600, 1200, true },
	{ 2048, 1152, true },
	{ 2048, 1536, true },
	{ 2560, 1440, true },
	{ 2560, 1920, true },
};

struct isx012_table {
	const struct isx012_reg *regs;
	unsigned int num;
};

#define T(x) { isx012_##x, ARRAY_SIZE(isx012_##x) }

static const struct isx012_table isx012_ev[] = {
	T(expsetting_m4step), T(expsetting_m3step), T(expsetting_m2step),
	T(expsetting_m1step), T(expsetting_default), T(expsetting_p1step),
	T(expsetting_p2step), T(expsetting_p3step), T(expsetting_p4step),
};

static const struct isx012_table isx012_metering[] = {
	[V4L2_EXPOSURE_METERING_AVERAGE] = T(metering_matrix),
	[V4L2_EXPOSURE_METERING_CENTER_WEIGHTED] = T(metering_center),
	[V4L2_EXPOSURE_METERING_SPOT] = T(metering_spot),
};

static const s64 isx012_iso_qmenu[] = { 50, 100, 200, 400 };

static const struct isx012_table isx012_iso[] = {
	T(iso_50), T(iso_100), T(iso_200), T(iso_400),
};

static const struct isx012_table isx012_iso_auto_tbl = T(iso_auto);

static const struct isx012_table isx012_colorfx[] = {
	[V4L2_COLORFX_NONE] = T(effect_normal),
	[V4L2_COLORFX_BW] = T(effect_black_white),
	[V4L2_COLORFX_SEPIA] = T(effect_sepia),
	[V4L2_COLORFX_NEGATIVE] = T(effect_negative),
	[V4L2_COLORFX_SKETCH] = T(effect_sketch),
	[V4L2_COLORFX_ANTIQUE] = T(effect_pastel),
	[V4L2_COLORFX_SOLARIZATION] = T(effect_solar),
};

static const struct isx012_table isx012_wb[] = {
	[V4L2_WHITE_BALANCE_AUTO] = T(wb_auto),
	[V4L2_WHITE_BALANCE_INCANDESCENT] = T(wb_tungsten),
	[V4L2_WHITE_BALANCE_FLUORESCENT] = T(wb_fluorescent),
	[V4L2_WHITE_BALANCE_DAYLIGHT] = T(wb_sunny),
	[V4L2_WHITE_BALANCE_CLOUDY] = T(wb_cloudy),
};

static const struct isx012_table isx012_scene[] = {
	[V4L2_SCENE_MODE_NONE] = T(scene_default),
	[V4L2_SCENE_MODE_BACKLIGHT] = T(scene_backlight),
	[V4L2_SCENE_MODE_BEACH_SNOW] = T(scene_beach_snow),
	[V4L2_SCENE_MODE_CANDLE_LIGHT] = T(scene_candle_light),
	[V4L2_SCENE_MODE_DAWN_DUSK] = T(scene_duskdawn),
	[V4L2_SCENE_MODE_FALL_COLORS] = T(scene_fall_color),
	[V4L2_SCENE_MODE_FIREWORKS] = T(scene_fireworks),
	[V4L2_SCENE_MODE_LANDSCAPE] = T(scene_landscape),
	[V4L2_SCENE_MODE_NIGHT] = T(scene_nightshot),
	[V4L2_SCENE_MODE_PARTY_INDOOR] = T(scene_party_indoor),
	[V4L2_SCENE_MODE_PORTRAIT] = T(scene_portrait),
	[V4L2_SCENE_MODE_SPORTS] = T(scene_sports),
	[V4L2_SCENE_MODE_SUNSET] = T(scene_sunset),
	[V4L2_SCENE_MODE_TEXT] = T(scene_text),
};

static const struct isx012_table isx012_saturation[] = {
	T(saturation_minus_2), T(saturation_minus_1), T(saturation_default),
	T(saturation_plus_1), T(saturation_plus_2),
};

static const struct isx012_table isx012_contrast[] = {
	T(contrast_minus_2), T(contrast_minus_1), T(contrast_default),
	T(contrast_plus_1), T(contrast_plus_2),
};

static const struct isx012_table isx012_sharpness[] = {
	T(sharpness_minus_2), T(sharpness_minus_1), T(sharpness_default),
	T(sharpness_plus_1), T(sharpness_plus_2),
};

static const struct {
	u32 fps;
	struct isx012_table tbl;
} isx012_fps[] = {
	{  0, T(fps_auto) },
	{  7, T(fps_7fix) },
	{ 15, T(fps_15fix) },
	{ 25, T(fps_25fix) },
	{ 30, T(fps_30fix) },
};

enum isx012_af_state {
	ISX012_AF_IDLE,
	ISX012_AF_BUSY,
	ISX012_AF_REACHED,
	ISX012_AF_FAILED,
};

struct isx012 {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler hdl;
	struct {
		struct v4l2_ctrl *iso_auto;
		struct v4l2_ctrl *iso;
	};
	struct v4l2_ctrl *wb;
	struct v4l2_ctrl *af_range;
	struct v4l2_ctrl *af_status;
	struct v4l2_ctrl *lock_3a;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *flash_mode;
	struct v4l2_ctrl *flash_timeout;

	struct regulator_bulk_data supplies[ISX012_NUM_SUPPLIES];
	struct gpio_desc *reset;
	struct gpio_desc *standby;
	struct gpio_desc *enable;
	struct gpio_desc *flash;
	struct gpio_desc *torch;
	struct clk *mclk;
	u32 mclk_freq;

	struct mutex lock;
	struct v4l2_mbus_framefmt fmt;
	const struct isx012_size *size;
	u32 fps;
	int power;
	bool streaming;
	bool apply_size;
	bool af_locked;

	enum isx012_af_state af_state;
	bool af_cancel;
	struct work_struct af_work;
	struct timer_list flash_timer;

	u8 burst[ISX012_BURST_LEN + 2];
};

static inline struct isx012 *to_isx012(struct v4l2_subdev *sd)
{
	return container_of(sd, struct isx012, sd);
}

static inline struct v4l2_subdev *ctrl_to_sd(struct v4l2_ctrl *ctrl)
{
	return &container_of(ctrl->handler, struct isx012, hdl)->sd;
}

static int isx012_write(struct isx012 *st, u16 addr, u32 val, u8 len)
{
	struct i2c_client *c = v4l2_get_subdevdata(&st->sd);
	u8 buf[6];
	int i, ret, retry = 5;

	buf[0] = addr >> 8;
	buf[1] = addr & 0xff;
	for (i = 0; i < len; i++)
		buf[2 + i] = val >> (8 * i);

	do {
		ret = i2c_master_send(c, buf, len + 2);
		if (ret == len + 2)
			return 0;
		usleep_range(1000, 2000);
	} while (--retry);

	dev_err(&c->dev, "write %04x failed: %d\n", addr, ret);
	return ret < 0 ? ret : -EIO;
}

static int isx012_read(struct isx012 *st, u16 addr, u32 *val, u8 len)
{
	struct i2c_client *c = v4l2_get_subdevdata(&st->sd);
	u8 a[2] = { addr >> 8, addr & 0xff };
	u8 buf[4] = { 0 };
	struct i2c_msg msg[2] = {
		{ .addr = c->addr, .flags = 0, .len = 2, .buf = a },
		{ .addr = c->addr, .flags = I2C_M_RD, .len = len, .buf = buf },
	};
	int ret, retry = 5;

	do {
		ret = i2c_transfer(c->adapter, msg, 2);
		if (ret == 2) {
			*val = get_unaligned_le32(buf);
			return 0;
		}
		usleep_range(1000, 2000);
	} while (--retry);

	dev_err(&c->dev, "read %04x failed: %d\n", addr, ret);
	return ret < 0 ? ret : -EIO;
}

static inline int isx012_writeb(struct isx012 *st, u16 addr, u8 val)
{
	return isx012_write(st, addr, val, 1);
}

static inline int isx012_writew(struct isx012 *st, u16 addr, u16 val)
{
	return isx012_write(st, addr, val, 2);
}

static inline int isx012_readb(struct isx012 *st, u16 addr, u32 *val)
{
	return isx012_read(st, addr, val, 1);
}

static inline int isx012_readw(struct isx012 *st, u16 addr, u32 *val)
{
	return isx012_read(st, addr, val, 2);
}

static int isx012_flush_burst(struct isx012 *st, unsigned int len)
{
	struct i2c_client *c = v4l2_get_subdevdata(&st->sd);
	int ret, retry = 5;

	if (len <= 2)
		return 0;

	do {
		ret = i2c_master_send(c, st->burst, len);
		if (ret == len)
			return 0;
		usleep_range(1000, 2000);
	} while (--retry);

	dev_err(&c->dev, "burst write %02x%02x failed: %d\n",
		st->burst[0], st->burst[1], ret);
	return ret < 0 ? ret : -EIO;
}

static int isx012_write_table(struct isx012 *st, const struct isx012_reg *r,
			      unsigned int n, bool burst)
{
	unsigned int i, j, pos = 0;
	u16 next = 0;
	int ret;

	for (i = 0; i < n; i++) {
		if (r[i].addr == 0xffff) {
			ret = isx012_flush_burst(st, pos);
			if (ret)
				return ret;
			pos = 0;
			msleep(r[i].val);
			continue;
		}

		if (!burst) {
			ret = isx012_write(st, r[i].addr, r[i].val, r[i].len);
			if (ret)
				return ret;
			continue;
		}

		if (pos && (r[i].addr != next ||
			    pos + r[i].len > sizeof(st->burst))) {
			ret = isx012_flush_burst(st, pos);
			if (ret)
				return ret;
			pos = 0;
		}
		if (!pos) {
			st->burst[0] = r[i].addr >> 8;
			st->burst[1] = r[i].addr & 0xff;
			pos = 2;
		}
		for (j = 0; j < r[i].len; j++)
			st->burst[pos++] = r[i].val >> (8 * j);
		next = r[i].addr + r[i].len;
	}

	return isx012_flush_burst(st, pos);
}

#define isx012_apply(st, tbl, burst) \
	isx012_write_table(st, isx012_##tbl, ARRAY_SIZE(isx012_##tbl), burst)

static int isx012_apply_tbl(struct isx012 *st, const struct isx012_table *t)
{
	return isx012_write_table(st, t->regs, t->num, false);
}

static int isx012_wait_int(struct isx012 *st, u8 bit, int count)
{
	u32 val = 0;
	int i, ret;

	for (i = 0; i < count; i++) {
		ret = isx012_readb(st, ISX012_REG_INTSTS, &val);
		if (ret)
			return ret;
		if (val & bit)
			break;
		usleep_range(5000, 6000);
	}
	if (i == count)
		goto timeout;

	for (i = 0; i < count; i++) {
		ret = isx012_writeb(st, ISX012_REG_INTCLR, bit);
		ret |= isx012_readb(st, ISX012_REG_INTSTS, &val);
		if (ret)
			return -EIO;
		if (!(val & bit))
			return 0;
		usleep_range(5000, 6000);
	}

timeout:
	v4l2_err(&st->sd, "mode change %#x timed out\n", bit);
	return -ETIMEDOUT;
}

static void isx012_calibrate(struct isx012 *st)
{
	static const u16 otp1[] = { 0x005c, 0x0054, 0x0056, 0x005a, 0x005b };
	static const u16 otp0[] = { 0x004d, 0x0045, 0x0047, 0x004b, 0x004c };
	const u16 *otp = NULL;
	u32 val = 0;

	isx012_readw(st, 0x004f, &val);
	if (val & 0x10) {
		otp = otp1;
	} else {
		isx012_readw(st, 0x0040, &val);
		if (val & 0x10)
			otp = otp0;
	}

	if (!otp) {
		isx012_apply(st, shading_nocal, true);
		return;
	}

	isx012_readw(st, otp[0], &val);
	switch ((val & 0x03c0) >> 6) {
	case 0:
		isx012_apply(st, shading_0, true);
		break;
	case 1:
		isx012_apply(st, shading_1, true);
		break;
	case 2:
		isx012_apply(st, shading_2, true);
		break;
	}

	isx012_readw(st, otp[1], &val);
	isx012_writew(st, 0x6804, val & 0x3fff);
	isx012_readw(st, otp[2], &val);
	isx012_writew(st, 0x6806, val & 0x3fff);
	isx012_readw(st, otp[3], &val);
	isx012_writew(st, 0x6808, (val & 0x0ffc) >> 2);
	isx012_readw(st, otp[4], &val);
	isx012_writew(st, 0x680a, (val & 0x3ff0) >> 4);
}

static void isx012_hw_off(struct isx012 *st)
{
	regulator_disable(st->supplies[2].consumer);
	udelay(10);
	gpiod_set_value_cansleep(st->standby, 1);
	udelay(10);
	gpiod_set_value_cansleep(st->reset, 1);
	udelay(50);
	clk_disable_unprepare(st->mclk);
	udelay(10);
	gpiod_set_value_cansleep(st->enable, 0);
	udelay(10);
	regulator_disable(st->supplies[1].consumer);
	udelay(10);
	regulator_disable(st->supplies[0].consumer);
}

static int isx012_hw_on(struct isx012 *st)
{
	int ret;

	ret = regulator_enable(st->supplies[0].consumer);
	if (ret)
		return ret;
	udelay(10);
	ret = regulator_enable(st->supplies[1].consumer);
	if (ret)
		goto err_core;
	udelay(10);
	gpiod_set_value_cansleep(st->enable, 1);
	udelay(200);
	ret = clk_prepare_enable(st->mclk);
	if (ret)
		goto err_io;
	udelay(10);
	gpiod_set_value_cansleep(st->reset, 0);
	udelay(10);
	ret = regulator_enable(st->supplies[2].consumer);
	if (ret)
		goto err_clk;
	usleep_range(6000, 7000);
	return 0;

err_clk:
	gpiod_set_value_cansleep(st->reset, 1);
	clk_disable_unprepare(st->mclk);
err_io:
	gpiod_set_value_cansleep(st->enable, 0);
	regulator_disable(st->supplies[1].consumer);
err_core:
	regulator_disable(st->supplies[0].consumer);
	return ret;
}

static int isx012_init(struct isx012 *st)
{
	u32 val;
	int ret;

	ret = isx012_readw(st, 0x0000, &val);
	if (ret)
		return ret;

	usleep_range(10000, 11000);
	ret = isx012_wait_int(st, ISX012_INT_OM, ISX012_CNT_OM);
	if (ret)
		return ret;

	ret = isx012_apply(st, pll_setting_4, true);
	if (ret)
		return ret;
	usleep_range(10000, 11000);
	ret = isx012_wait_int(st, ISX012_INT_OM, ISX012_CNT_OM);
	if (ret)
		return ret;

	isx012_writeb(st, ISX012_REG_SLEEP, 0x01);
	gpiod_set_value_cansleep(st->standby, 0);
	msleep(50);
	ret = isx012_wait_int(st, ISX012_INT_OM, ISX012_CNT_OM);
	if (ret)
		return ret;
	ret = isx012_wait_int(st, ISX012_INT_CM, ISX012_CNT_CM);
	if (ret)
		return ret;

	isx012_writeb(st, ISX012_REG_ENDIAN_SEL, 0x00);
	isx012_calibrate(st);

	ret = isx012_apply(st, init_reg, true);
	if (ret)
		return ret;

	st->apply_size = true;
	st->af_locked = false;
	st->af_state = ISX012_AF_IDLE;
	return 0;
}

static int isx012_set_fps(struct isx012 *st)
{
	unsigned int i;
	int ret;

	ret = st->fps ? isx012_apply(st, camcorder_mode_on, true)
		      : isx012_apply(st, camcorder_mode_off, true);
	if (ret)
		return ret;
	for (i = 0; i < ARRAY_SIZE(isx012_fps); i++)
		if (isx012_fps[i].fps == st->fps)
			return isx012_apply_tbl(st, &isx012_fps[i].tbl);
	return 0;
}

static int isx012_s_power(struct v4l2_subdev *sd, int on)
{
	struct isx012 *st = to_isx012(sd);
	int ret = 0;

	mutex_lock(&st->lock);

	if (on) {
		if (st->power++)
			goto out;
		ret = isx012_hw_on(st);
		if (!ret)
			ret = isx012_init(st);
		if (!ret)
			ret = isx012_set_fps(st);
		if (ret) {
			isx012_hw_off(st);
			st->power--;
			goto out;
		}
		mutex_unlock(&st->lock);
		return v4l2_ctrl_handler_setup(&st->hdl);
	}

	if (WARN_ON(!st->power))
		goto out;
	if (--st->power)
		goto out;

	st->af_cancel = true;
	mutex_unlock(&st->lock);
	cancel_work_sync(&st->af_work);
	timer_delete_sync(&st->flash_timer);
	mutex_lock(&st->lock);

	gpiod_set_value_cansleep(st->flash, 0);
	gpiod_set_value_cansleep(st->torch, 0);
	isx012_apply(st, sensor_off_vcm, false);
	isx012_hw_off(st);
	st->streaming = false;
out:
	mutex_unlock(&st->lock);
	return ret;
}

static void isx012_wait_streamoff(struct isx012 *st)
{
	u32 val = 0;
	int i;

	for (i = 0; i < ISX012_CNT_STREAMOFF; i++) {
		if (isx012_readb(st, ISX012_REG_STREAMSTS, &val) ||
		    !(val & 0x04))
			return;
		usleep_range(2000, 3000);
	}
	v4l2_warn(&st->sd, "stream off timed out\n");
}

static int isx012_stream_on(struct isx012 *st)
{
	const struct isx012_size *sz = st->size;
	int ret;

	if (sz->capture) {
		isx012_writew(st, ISX012_REG_HSIZE_CAP, sz->width);
		isx012_writew(st, ISX012_REG_VSIZE_CAP, sz->height);
		ret = isx012_apply(st, capture_mode, false);
	} else {
		if (st->apply_size) {
			isx012_writew(st, ISX012_REG_HSIZE_MONI, sz->width);
			isx012_writew(st, ISX012_REG_VSIZE_MONI, sz->height);
			st->apply_size = false;
		}
		ret = isx012_apply(st, preview_mode, false);
	}
	if (ret)
		return ret;

	ret = isx012_wait_int(st, ISX012_INT_CM, ISX012_CNT_CM);
	if (ret)
		return ret;

	return isx012_writeb(st, ISX012_REG_SLEEP, 0x00);
}

static int isx012_s_stream(struct v4l2_subdev *sd, int on)
{
	struct isx012 *st = to_isx012(sd);
	int ret = 0;

	mutex_lock(&st->lock);
	if (st->streaming == !!on || !st->power)
		goto out;

	if (on) {
		ret = isx012_stream_on(st);
		if (!ret)
			st->streaming = true;
	} else {
		isx012_writeb(st, ISX012_REG_SLEEP, 0x01);
		isx012_wait_streamoff(st);
		st->streaming = false;
		if (st->size->capture)
			st->apply_size = true;
	}
out:
	mutex_unlock(&st->lock);
	return ret;
}

static const struct isx012_size *isx012_find_size(u32 w, u32 h)
{
	const struct isx012_size *best = &isx012_sizes[0];
	unsigned int i;
	u32 err, best_err = UINT_MAX;

	for (i = 0; i < ARRAY_SIZE(isx012_sizes); i++) {
		err = abs((int)isx012_sizes[i].width - (int)w) +
		      abs((int)isx012_sizes[i].height - (int)h);
		if (err < best_err) {
			best_err = err;
			best = &isx012_sizes[i];
		}
	}
	return best;
}

static void isx012_fill_fmt(struct v4l2_mbus_framefmt *mf,
			    const struct isx012_size *sz)
{
	mf->width = sz->width;
	mf->height = sz->height;
	mf->code = MEDIA_BUS_FMT_UYVY8_2X8;
	mf->field = V4L2_FIELD_NONE;
	mf->colorspace = V4L2_COLORSPACE_JPEG;
	mf->ycbcr_enc = V4L2_YCBCR_ENC_601;
	mf->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	mf->xfer_func = V4L2_XFER_FUNC_SRGB;
}

static int isx012_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	code->code = MEDIA_BUS_FMT_UYVY8_2X8;
	return 0;
}

static int isx012_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(isx012_sizes) ||
	    fse->code != MEDIA_BUS_FMT_UYVY8_2X8)
		return -EINVAL;

	fse->min_width = fse->max_width = isx012_sizes[fse->index].width;
	fse->min_height = fse->max_height = isx012_sizes[fse->index].height;
	return 0;
}

static int isx012_enum_frame_interval(struct v4l2_subdev *sd,
				      struct v4l2_subdev_state *state,
				      struct v4l2_subdev_frame_interval_enum *fie)
{
	const struct isx012_size *sz;

	if (fie->code != MEDIA_BUS_FMT_UYVY8_2X8)
		return -EINVAL;

	sz = isx012_find_size(fie->width, fie->height);
	if (sz->width != fie->width || sz->height != fie->height)
		return -EINVAL;

	if (sz->capture) {
		if (fie->index)
			return -EINVAL;
		fie->interval.numerator = 2;
		fie->interval.denominator = 15;
		return 0;
	}

	if (fie->index >= ARRAY_SIZE(isx012_fps) - 1)
		return -EINVAL;
	fie->interval.numerator = 1;
	fie->interval.denominator = isx012_fps[fie->index + 1].fps;
	return 0;
}

static int isx012_get_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	struct isx012 *st = to_isx012(sd);

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY) {
		fmt->format = *v4l2_subdev_state_get_format(state, fmt->pad);
		return 0;
	}

	mutex_lock(&st->lock);
	fmt->format = st->fmt;
	mutex_unlock(&st->lock);
	return 0;
}

static int isx012_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	struct isx012 *st = to_isx012(sd);
	const struct isx012_size *sz;
	int ret = 0;

	sz = isx012_find_size(fmt->format.width, fmt->format.height);
	isx012_fill_fmt(&fmt->format, sz);

	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY) {
		*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;
		return 0;
	}

	mutex_lock(&st->lock);
	if (st->streaming) {
		ret = -EBUSY;
	} else {
		if (st->size != sz)
			st->apply_size = true;
		st->size = sz;
		st->fmt = fmt->format;
	}
	mutex_unlock(&st->lock);
	return ret;
}

static int isx012_get_frame_interval(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *state,
				     struct v4l2_subdev_frame_interval *fi)
{
	struct isx012 *st = to_isx012(sd);

	if (fi->which != V4L2_SUBDEV_FORMAT_ACTIVE)
		return -EINVAL;

	mutex_lock(&st->lock);
	fi->interval.numerator = 1;
	fi->interval.denominator = st->fps ? st->fps : 30;
	mutex_unlock(&st->lock);
	return 0;
}

static int isx012_set_frame_interval(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *state,
				     struct v4l2_subdev_frame_interval *fi)
{
	struct isx012 *st = to_isx012(sd);
	u32 fps = 30, best = 0, d, bestd = UINT_MAX;
	unsigned int i;
	int ret = 0;

	if (fi->which != V4L2_SUBDEV_FORMAT_ACTIVE)
		return -EINVAL;

	if (fi->interval.numerator && fi->interval.denominator)
		fps = DIV_ROUND_CLOSEST(fi->interval.denominator,
					fi->interval.numerator);
	else if (!fi->interval.numerator)
		fps = 0;

	for (i = fps ? 1 : 0; i < ARRAY_SIZE(isx012_fps); i++) {
		d = abs((int)isx012_fps[i].fps - (int)fps);
		if (d < bestd) {
			bestd = d;
			best = isx012_fps[i].fps;
		}
	}

	mutex_lock(&st->lock);
	st->fps = best;
	if (st->power)
		ret = isx012_set_fps(st);
	mutex_unlock(&st->lock);

	fi->interval.numerator = best ? 1 : 0;
	fi->interval.denominator = best;
	return ret;
}

static void isx012_af_work(struct work_struct *work)
{
	struct isx012 *st = container_of(work, struct isx012, af_work);
	enum isx012_af_state result = ISX012_AF_FAILED;
	u32 val = 0;
	bool movie;
	int i;

	mutex_lock(&st->lock);
	if (!st->power || st->af_cancel) {
		result = ISX012_AF_IDLE;
		goto out;
	}

	movie = st->fps != 0;
	if (st->af_locked) {
		isx012_writeb(st, ISX012_REG_MODESEL, 0x00);
		msleep(200);
		st->af_locked = false;
	}
	isx012_apply(st, af_window_reset, true);
	if (movie)
		isx012_apply(st, camcorder_saf_start, false);
	else
		isx012_apply(st, halfrelease_mode, false);
	mutex_unlock(&st->lock);
	msleep(40);

	for (i = 0; i < ISX012_CNT_AF; i++) {
		if (READ_ONCE(st->af_cancel))
			break;
		mutex_lock(&st->lock);
		isx012_readb(st, ISX012_REG_AF_STATE, &val);
		mutex_unlock(&st->lock);
		if ((u8)val == 8)
			break;
		usleep_range(10000, 11000);
	}

	mutex_lock(&st->lock);
	if (!st->power)
		goto out;
	isx012_writeb(st, ISX012_REG_INTCLR, ISX012_INT_AF);

	if (st->af_cancel) {
		if (st->af_range->val == V4L2_AUTO_FOCUS_RANGE_MACRO)
			isx012_apply(st, af_cancel_macro_on, false);
		else
			isx012_apply(st, af_cancel_macro_off, false);
		result = ISX012_AF_IDLE;
		goto out;
	}

	if (i < ISX012_CNT_AF) {
		isx012_readb(st, ISX012_REG_AF_RESULT, &val);
		if ((u8)val == 0x01)
			result = ISX012_AF_REACHED;
	}
	isx012_apply(st, af_saf_off, false);
	if (movie) {
		if (st->af_range->val == V4L2_AUTO_FOCUS_RANGE_MACRO)
			isx012_apply(st, af_macro_on, false);
		else
			isx012_apply(st, af_macro_off, false);
	} else {
		st->af_locked = true;
	}
out:
	st->af_state = result;
	mutex_unlock(&st->lock);
}

static void isx012_af_stop(struct isx012 *st)
{
	if (st->af_state == ISX012_AF_BUSY) {
		st->af_cancel = true;
		return;
	}
	if (st->af_locked) {
		if (st->af_range->val == V4L2_AUTO_FOCUS_RANGE_MACRO)
			isx012_apply(st, af_cancel_macro_on, false);
		else
			isx012_apply(st, af_cancel_macro_off, false);
		st->af_locked = false;
	}
	st->af_state = ISX012_AF_IDLE;
}

static void isx012_flash_timeout(struct timer_list *t)
{
	struct isx012 *st = timer_container_of(st, t, flash_timer);

	gpiod_set_value(st->flash, 0);
}

static int isx012_set_lock(struct isx012 *st, u32 lock)
{
	u32 val = 0;
	int ret;

	ret = isx012_readb(st, ISX012_REG_CPUEXT, &val);
	if (ret)
		return ret;

	val &= ~(ISX012_CPUEXT_AE_HOLD | ISX012_CPUEXT_AWB_HOLD);
	if (lock & V4L2_LOCK_EXPOSURE)
		val |= ISX012_CPUEXT_AE_HOLD;
	if ((lock & V4L2_LOCK_WHITE_BALANCE) &&
	    st->wb->val == V4L2_WHITE_BALANCE_AUTO)
		val |= ISX012_CPUEXT_AWB_HOLD;

	return isx012_writeb(st, ISX012_REG_CPUEXT, val);
}

static int isx012_g_volatile_ctrl(struct v4l2_ctrl *ctrl)
{
	static const u16 iso_tbl[] = { 0, 25, 32, 40, 50, 64, 80, 100, 125,
		160, 200, 250, 320, 400, 500, 640, 800, 1000, 1250, 1600 };
	struct isx012 *st = to_isx012(ctrl_to_sd(ctrl));
	u32 lo = 0, hi = 0, iso;
	unsigned int i;

	switch (ctrl->id) {
	case V4L2_CID_AUTO_FOCUS_STATUS:
		switch (st->af_state) {
		case ISX012_AF_BUSY:
			ctrl->val = V4L2_AUTO_FOCUS_STATUS_BUSY;
			break;
		case ISX012_AF_REACHED:
			ctrl->val = V4L2_AUTO_FOCUS_STATUS_REACHED;
			break;
		case ISX012_AF_FAILED:
			ctrl->val = V4L2_AUTO_FOCUS_STATUS_FAILED;
			break;
		default:
			ctrl->val = V4L2_AUTO_FOCUS_STATUS_IDLE;
		}
		return 0;

	case V4L2_CID_EXPOSURE_ABSOLUTE:
		if (!st->power)
			return 0;
		isx012_readw(st, ISX012_REG_SHT_TIME_OUT_L, &lo);
		isx012_readw(st, ISX012_REG_SHT_TIME_OUT_H, &hi);
		ctrl->val = clamp_t(u32, ((hi << 16) | (lo & 0xffff)) / 100,
				    1, 10000);
		return 0;

	case V4L2_CID_ISO_SENSITIVITY_AUTO:
		if (!st->power || ctrl->val != V4L2_ISO_SENSITIVITY_AUTO)
			return 0;
		isx012_readb(st, ISX012_REG_ISOSENS_OUT, &lo);
		iso = iso_tbl[clamp_t(u32, lo, 1, ARRAY_SIZE(iso_tbl) - 1)];
		for (i = 0; i < ARRAY_SIZE(isx012_iso_qmenu) - 1; i++)
			if (iso < (isx012_iso_qmenu[i] + isx012_iso_qmenu[i + 1]) / 2)
				break;
		st->iso->val = i;
		return 0;
	}

	return -EINVAL;
}

static int isx012_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct isx012 *st = to_isx012(ctrl_to_sd(ctrl));
	int ret = 0;

	if (ctrl->id == V4L2_CID_FLASH_LED_MODE) {
		gpiod_set_value_cansleep(st->torch,
					 ctrl->val == V4L2_FLASH_LED_MODE_TORCH);
		return 0;
	}
	if (ctrl->id == V4L2_CID_FLASH_TIMEOUT)
		return 0;

	mutex_lock(&st->lock);

	if (!st->power) {
		if (ctrl->id == V4L2_CID_AUTO_FOCUS_START)
			ret = -EBUSY;
		goto out;
	}

	switch (ctrl->id) {
	case V4L2_CID_AUTO_EXPOSURE_BIAS:
		ret = isx012_apply_tbl(st, &isx012_ev[ctrl->val]);
		break;
	case V4L2_CID_EXPOSURE_METERING:
		ret = isx012_apply_tbl(st, &isx012_metering[ctrl->val]);
		break;
	case V4L2_CID_ISO_SENSITIVITY_AUTO:
		if (ctrl->val == V4L2_ISO_SENSITIVITY_AUTO)
			ret = isx012_apply_tbl(st, &isx012_iso_auto_tbl);
		else
			ret = isx012_apply_tbl(st, &isx012_iso[st->iso->val]);
		break;
	case V4L2_CID_AUTO_N_PRESET_WHITE_BALANCE:
		ret = isx012_apply_tbl(st, &isx012_wb[ctrl->val]);
		break;
	case V4L2_CID_COLORFX:
		if (!isx012_colorfx[ctrl->val].regs)
			ret = -EINVAL;
		else
			ret = isx012_apply_tbl(st, &isx012_colorfx[ctrl->val]);
		break;
	case V4L2_CID_SCENE_MODE:
		ret = isx012_apply_tbl(st, &isx012_scene[ctrl->val]);
		break;
	case V4L2_CID_SATURATION:
		ret = isx012_apply_tbl(st, &isx012_saturation[ctrl->val + 2]);
		break;
	case V4L2_CID_CONTRAST:
		ret = isx012_apply_tbl(st, &isx012_contrast[ctrl->val + 2]);
		break;
	case V4L2_CID_SHARPNESS:
		ret = isx012_apply_tbl(st, &isx012_sharpness[ctrl->val + 2]);
		break;
	case V4L2_CID_3A_LOCK:
		ret = isx012_set_lock(st, ctrl->val);
		break;
	case V4L2_CID_AUTO_FOCUS_RANGE:
		if (st->af_state == ISX012_AF_BUSY)
			break;
		if (ctrl->val == V4L2_AUTO_FOCUS_RANGE_MACRO)
			ret = isx012_apply(st, af_macro_on, false);
		else
			ret = isx012_apply(st, af_macro_off, false);
		if (!ret)
			ret = isx012_apply(st, af_restart, false);
		st->af_locked = false;
		break;
	case V4L2_CID_AUTO_FOCUS_START:
		if (!st->streaming) {
			ret = -EBUSY;
			break;
		}
		if (st->af_state == ISX012_AF_BUSY)
			break;
		st->af_cancel = false;
		st->af_state = ISX012_AF_BUSY;
		schedule_work(&st->af_work);
		break;
	case V4L2_CID_AUTO_FOCUS_STOP:
		isx012_af_stop(st);
		break;
	case V4L2_CID_FLASH_STROBE:
		ret = isx012_apply(st, flash_on, true);
		gpiod_set_value_cansleep(st->flash, 1);
		mod_timer(&st->flash_timer, jiffies +
			  usecs_to_jiffies(st->flash_timeout->val));
		break;
	case V4L2_CID_FLASH_STROBE_STOP:
		timer_delete_sync(&st->flash_timer);
		gpiod_set_value_cansleep(st->flash, 0);
		ret = isx012_apply(st, flash_off, true);
		break;
	}
out:
	mutex_unlock(&st->lock);
	return ret;
}

static const struct v4l2_ctrl_ops isx012_ctrl_ops = {
	.g_volatile_ctrl = isx012_g_volatile_ctrl,
	.s_ctrl = isx012_s_ctrl,
};

static int isx012_init_controls(struct isx012 *st)
{
	const struct v4l2_ctrl_ops *ops = &isx012_ctrl_ops;
	struct v4l2_ctrl_handler *hdl = &st->hdl;
	u64 fx_skip = ~(BIT_ULL(V4L2_COLORFX_NONE) | BIT_ULL(V4L2_COLORFX_BW) |
			BIT_ULL(V4L2_COLORFX_SEPIA) |
			BIT_ULL(V4L2_COLORFX_NEGATIVE) |
			BIT_ULL(V4L2_COLORFX_SKETCH) |
			BIT_ULL(V4L2_COLORFX_ANTIQUE) |
			BIT_ULL(V4L2_COLORFX_SOLARIZATION));
	u64 wb_skip = ~(BIT_ULL(V4L2_WHITE_BALANCE_AUTO) |
			BIT_ULL(V4L2_WHITE_BALANCE_INCANDESCENT) |
			BIT_ULL(V4L2_WHITE_BALANCE_FLUORESCENT) |
			BIT_ULL(V4L2_WHITE_BALANCE_DAYLIGHT) |
			BIT_ULL(V4L2_WHITE_BALANCE_CLOUDY));
	u64 scene_skip = 0;
	v4l2_ctrl_handler_init(hdl, 24);

	v4l2_ctrl_new_int_menu(hdl, ops, V4L2_CID_AUTO_EXPOSURE_BIAS, 8, 4,
			       (const s64[]){ -2000, -1500, -1000, -500, 0,
					      500, 1000, 1500, 2000 });
	v4l2_ctrl_new_std_menu(hdl, ops, V4L2_CID_EXPOSURE_METERING,
			       V4L2_EXPOSURE_METERING_SPOT, 0,
			       V4L2_EXPOSURE_METERING_CENTER_WEIGHTED);
	st->iso_auto = v4l2_ctrl_new_std_menu(hdl, ops,
			V4L2_CID_ISO_SENSITIVITY_AUTO, V4L2_ISO_SENSITIVITY_AUTO,
			0, V4L2_ISO_SENSITIVITY_AUTO);
	st->iso = v4l2_ctrl_new_int_menu(hdl, ops, V4L2_CID_ISO_SENSITIVITY,
					 ARRAY_SIZE(isx012_iso_qmenu) - 1, 1,
					 isx012_iso_qmenu);
	st->wb = v4l2_ctrl_new_std_menu(hdl, ops,
			V4L2_CID_AUTO_N_PRESET_WHITE_BALANCE,
			V4L2_WHITE_BALANCE_CLOUDY, wb_skip,
			V4L2_WHITE_BALANCE_AUTO);
	v4l2_ctrl_new_std_menu(hdl, ops, V4L2_CID_COLORFX,
			       V4L2_COLORFX_SOLARIZATION, fx_skip,
			       V4L2_COLORFX_NONE);
	v4l2_ctrl_new_std_menu(hdl, ops, V4L2_CID_SCENE_MODE,
			       V4L2_SCENE_MODE_TEXT, scene_skip,
			       V4L2_SCENE_MODE_NONE);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_SATURATION, -2, 2, 1, 0);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_CONTRAST, -2, 2, 1, 0);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_SHARPNESS, -2, 2, 1, 0);
	st->lock_3a = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_3A_LOCK, 0,
					V4L2_LOCK_EXPOSURE |
					V4L2_LOCK_WHITE_BALANCE, 0, 0);
	st->af_range = v4l2_ctrl_new_std_menu(hdl, ops,
			V4L2_CID_AUTO_FOCUS_RANGE, V4L2_AUTO_FOCUS_RANGE_MACRO,
			~(BIT_ULL(V4L2_AUTO_FOCUS_RANGE_NORMAL) |
			  BIT_ULL(V4L2_AUTO_FOCUS_RANGE_MACRO)),
			V4L2_AUTO_FOCUS_RANGE_NORMAL);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_AUTO_FOCUS_START, 0, 0, 0, 0);
	v4l2_ctrl_new_std(hdl, ops, V4L2_CID_AUTO_FOCUS_STOP, 0, 0, 0, 0);
	st->af_status = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_AUTO_FOCUS_STATUS,
					  0, 7, 0, 0);
	st->exposure = v4l2_ctrl_new_std(hdl, ops, V4L2_CID_EXPOSURE_ABSOLUTE,
					 1, 10000, 1, 333);

	if (st->flash || st->torch) {
		st->flash_mode = v4l2_ctrl_new_std_menu(hdl, ops,
				V4L2_CID_FLASH_LED_MODE,
				V4L2_FLASH_LED_MODE_TORCH, 0,
				V4L2_FLASH_LED_MODE_NONE);
		v4l2_ctrl_new_std(hdl, ops, V4L2_CID_FLASH_STROBE, 0, 0, 0, 0);
		v4l2_ctrl_new_std(hdl, ops, V4L2_CID_FLASH_STROBE_STOP,
				  0, 0, 0, 0);
		st->flash_timeout = v4l2_ctrl_new_std(hdl, ops,
				V4L2_CID_FLASH_TIMEOUT, 50000, 1000000, 50000,
				1000000);
	}

	if (hdl->error) {
		int err = hdl->error;

		v4l2_ctrl_handler_free(hdl);
		return err;
	}

	st->af_status->flags |= V4L2_CTRL_FLAG_VOLATILE |
				V4L2_CTRL_FLAG_READ_ONLY;
	st->exposure->flags |= V4L2_CTRL_FLAG_VOLATILE |
			       V4L2_CTRL_FLAG_READ_ONLY;
	v4l2_ctrl_auto_cluster(2, &st->iso_auto, 0, true);

	st->sd.ctrl_handler = hdl;
	return 0;
}

static int isx012_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	struct v4l2_mbus_framefmt *mf;

	mf = v4l2_subdev_state_get_format(fh->state, 0);
	isx012_fill_fmt(mf, &isx012_sizes[8]);
	return 0;
}

static const struct v4l2_subdev_core_ops isx012_core_ops = {
	.s_power = isx012_s_power,
	.log_status = v4l2_ctrl_subdev_log_status,
	.subscribe_event = v4l2_ctrl_subdev_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
};

static const struct v4l2_subdev_video_ops isx012_video_ops = {
	.s_stream = isx012_s_stream,
};

static const struct v4l2_subdev_pad_ops isx012_pad_ops = {
	.enum_mbus_code = isx012_enum_mbus_code,
	.enum_frame_size = isx012_enum_frame_size,
	.enum_frame_interval = isx012_enum_frame_interval,
	.get_fmt = isx012_get_fmt,
	.set_fmt = isx012_set_fmt,
	.get_frame_interval = isx012_get_frame_interval,
	.set_frame_interval = isx012_set_frame_interval,
};

static const struct v4l2_subdev_ops isx012_ops = {
	.core = &isx012_core_ops,
	.video = &isx012_video_ops,
	.pad = &isx012_pad_ops,
};

static const struct v4l2_subdev_internal_ops isx012_internal_ops = {
	.open = isx012_open,
};

static int isx012_parse_dt(struct isx012 *st, struct device *dev)
{
	struct v4l2_fwnode_endpoint ep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct fwnode_handle *fw;
	int ret;

	fw = fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	if (!fw)
		return dev_err_probe(dev, -EINVAL, "no endpoint\n");

	ret = v4l2_fwnode_endpoint_parse(fw, &ep);
	fwnode_handle_put(fw);
	if (ret)
		return dev_err_probe(dev, ret, "bad endpoint\n");

	if (device_property_read_u32(dev, "clock-frequency", &st->mclk_freq))
		st->mclk_freq = ISX012_MCLK_FREQ;

	return 0;
}

static int isx012_probe(struct i2c_client *c)
{
	struct device *dev = &c->dev;
	struct isx012 *st;
	unsigned int i;
	u32 val;
	int ret;

	st = devm_kzalloc(dev, sizeof(*st), GFP_KERNEL);
	if (!st)
		return -ENOMEM;

	mutex_init(&st->lock);
	INIT_WORK(&st->af_work, isx012_af_work);
	timer_setup(&st->flash_timer, isx012_flash_timeout, 0);
	st->size = &isx012_sizes[8];
	st->fps = 0;
	isx012_fill_fmt(&st->fmt, st->size);

	ret = isx012_parse_dt(st, dev);
	if (ret)
		return ret;

	for (i = 0; i < ISX012_NUM_SUPPLIES; i++)
		st->supplies[i].supply = isx012_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ISX012_NUM_SUPPLIES, st->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "regulators\n");

	st->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(st->reset))
		return dev_err_probe(dev, PTR_ERR(st->reset), "reset gpio\n");
	st->standby = devm_gpiod_get(dev, "standby", GPIOD_OUT_HIGH);
	if (IS_ERR(st->standby))
		return dev_err_probe(dev, PTR_ERR(st->standby), "standby gpio\n");
	st->enable = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(st->enable))
		return dev_err_probe(dev, PTR_ERR(st->enable), "enable gpio\n");
	st->flash = devm_gpiod_get_optional(dev, "flash", GPIOD_OUT_LOW);
	if (IS_ERR(st->flash))
		return dev_err_probe(dev, PTR_ERR(st->flash), "flash gpio\n");
	st->torch = devm_gpiod_get_optional(dev, "torch", GPIOD_OUT_LOW);
	if (IS_ERR(st->torch))
		return dev_err_probe(dev, PTR_ERR(st->torch), "torch gpio\n");

	st->mclk = devm_clk_get(dev, NULL);
	if (IS_ERR(st->mclk))
		return dev_err_probe(dev, PTR_ERR(st->mclk), "mclk\n");
	if (clk_set_rate(st->mclk, st->mclk_freq))
		dev_warn(dev, "mclk rate %u not set\n", st->mclk_freq);

	v4l2_i2c_subdev_init(&st->sd, c, &isx012_ops);
	st->sd.internal_ops = &isx012_internal_ops;
	st->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS;
	st->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
	st->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&st->sd.entity, 1, &st->pad);
	if (ret)
		return ret;

	ret = isx012_hw_on(st);
	if (ret) {
		ret = dev_err_probe(dev, -EPROBE_DEFER, "power on\n");
		goto err_me;
	}
	ret = isx012_readw(st, 0x0000, &val);
	isx012_hw_off(st);
	if (ret) {
		dev_err(dev, "sensor not responding\n");
		goto err_me;
	}

	ret = isx012_init_controls(st);
	if (ret)
		goto err_me;

	ret = v4l2_async_register_subdev(&st->sd);
	if (ret)
		goto err_ctrl;

	dev_info(dev, "ISX012 found, id %04x\n", val & 0xffff);
	return 0;

err_ctrl:
	v4l2_ctrl_handler_free(&st->hdl);
err_me:
	media_entity_cleanup(&st->sd.entity);
	return ret;
}

static void isx012_remove(struct i2c_client *c)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(c);
	struct isx012 *st = to_isx012(sd);

	v4l2_async_unregister_subdev(sd);
	cancel_work_sync(&st->af_work);
	timer_delete_sync(&st->flash_timer);
	v4l2_ctrl_handler_free(&st->hdl);
	media_entity_cleanup(&sd->entity);
	mutex_destroy(&st->lock);
}

static const struct of_device_id isx012_of_match[] = {
	{ .compatible = "sony,isx012" },
	{ }
};
MODULE_DEVICE_TABLE(of, isx012_of_match);

static struct i2c_driver isx012_i2c_driver = {
	.driver = {
		.name = "isx012",
		.of_match_table = isx012_of_match,
	},
	.probe = isx012_probe,
	.remove = isx012_remove,
};
module_i2c_driver(isx012_i2c_driver);

MODULE_DESCRIPTION("Sony ISX012 camera driver");
MODULE_LICENSE("GPL");
