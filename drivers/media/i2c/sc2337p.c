// SPDX-License-Identifier: GPL-2.0
/*
 * sc2337p driver
 *
 * Copyright (C) 2024 Rockchip Electronics Co., Ltd.
 *
 * V0.0X01.0X01 first version
 * V0.0X01.0X02 add support thunder boot
 * V0.0X01.0X03 add support sync mode
 */

#include <linux/clk.h>
#include <linux/device.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/version.h>
#include <linux/rk-camera-module.h>
#include <media/media-entity.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-subdev.h>
#include <linux/pinctrl/consumer.h>
#include "../platform/rockchip/isp/rkisp_tb_helper.h"
#include "light_ctl.h"

#define DRIVER_VERSION KERNEL_VERSION(0, 0x01, 0x03)

/*
 * Optional shared pwdn/reset GPIOs with refcounting for multi-sensor
 * modules that share the same lines. Disabled by default; set to 1 when
 * a customer product needs it.
 */
#define ENABLE_SHARE_IO 0

#define SC2337P_LANES 2
#define SC2337P_BITS_PER_SAMPLE 10
#define SC2337P_LINK_FREQ_405 202500000

#define PIXEL_RATE_WITH_405M_10BIT                                             \
	(SC2337P_LINK_FREQ_405 * 2 * SC2337P_LANES / SC2337P_BITS_PER_SAMPLE)

#define CHIP_ID 0x9b3a
#define SC2337P_REG_CHIP_ID 0x3107

/*
 * According to sensor FAE: the chip id can only be read out after the
 * sensor has been put into streaming, 0x301a must be preset to 0xf8
 * before streaming on.
 */
#define SC2337P_REG_ID_SETUP 0x301a

#define SC2337P_REG_CTRL_MODE 0x0100
#define SC2337P_MODE_SW_STANDBY 0x0
#define SC2337P_MODE_STREAMING BIT(0)

#define SC2337P_REG_EXPOSURE_H 0x3e00
#define SC2337P_REG_EXPOSURE_M 0x3e01
#define SC2337P_REG_EXPOSURE_L 0x3e02
#define SC2337P_EXPOSURE_MIN 1
#define SC2337P_EXPOSURE_STEP 1
#define SC2337P_VTS_MAX 0x7fff

#define SC2337P_REG_DIG_GAIN 0x3e06
#define SC2337P_REG_DIG_FINE_GAIN 0x3e07
#define SC2337P_REG_ANA_GAIN 0x3e09
#define SC2337P_GAIN_MIN 0x0020
#define SC2337P_GAIN_MAX (4096) /* 32 * 4 * 32 */
#define SC2337P_GAIN_STEP 1
#define SC2337P_GAIN_DEFAULT 0x80

#define SC2337P_REG_GROUP_HOLD 0x3812
#define SC2337P_GROUP_HOLD_START 0x00
#define SC2337P_GROUP_HOLD_END 0x30

#define SC2337P_REG_TEST_PATTERN 0x4501
#define SC2337P_TEST_PATTERN_BIT_MASK BIT(3)

#define SC2337P_REG_VTS_H 0x320e
#define SC2337P_REG_VTS_L 0x320f

#define SC2337P_FLIP_MIRROR_REG 0x3221

#define SC2337P_FETCH_EXP_H(VAL) (((VAL) >> 12) & 0xF)
#define SC2337P_FETCH_EXP_M(VAL) (((VAL) >> 4) & 0xFF)
#define SC2337P_FETCH_EXP_L(VAL) (((VAL)&0xF) << 4)

#define SC2337P_FETCH_AGAIN_H(VAL) (((VAL) >> 8) & 0x03)
#define SC2337P_FETCH_AGAIN_L(VAL) ((VAL)&0xFF)

#define SC2337P_FETCH_MIRROR(VAL, ENABLE) (ENABLE ? VAL | 0x06 : VAL & 0xf9)
#define SC2337P_FETCH_FLIP(VAL, ENABLE) (ENABLE ? VAL | 0x60 : VAL & 0x9f)

#define REG_DELAY 0xFFFE
#define REG_NULL 0xFFFF

#define SC2337P_REG_VALUE_08BIT 1
#define SC2337P_REG_VALUE_16BIT 2
#define SC2337P_REG_VALUE_24BIT 3

#define OF_CAMERA_PINCTRL_STATE_DEFAULT "rockchip,camera_default"
#define OF_CAMERA_PINCTRL_STATE_SLEEP "rockchip,camera_sleep"
#define SC2337P_NAME "sc2337p"

static const char *const sc2337p_supply_names[] = {
	"avdd", /* Analog power */
	"dovdd", /* Digital I/O power */
	"dvdd", /* Digital core power */
};

#define SC2337P_NUM_SUPPLIES ARRAY_SIZE(sc2337p_supply_names)

struct regval {
	u16 addr;
	u8 val;
};

struct sc2337p_mode {
	u32 bus_fmt;
	u32 width;
	u32 height;
	struct v4l2_fract max_fps;
	u32 hts_def;
	u32 vts_def;
	u32 exp_def;
	const struct regval *reg_list;
	u32 hdr_mode;
	u32 xvclk_freq;
	u32 link_freq_idx;
	u32 vc[PAD_MAX];
};

struct sc2337p {
	struct i2c_client *client;
	struct clk *xvclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[SC2337P_NUM_SUPPLIES];

	struct pinctrl *pinctrl;
	struct pinctrl_state *pins_default;
	struct pinctrl_state *pins_sleep;

	struct v4l2_subdev subdev;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *anal_gain;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *link_freq;
	struct v4l2_ctrl *test_pattern;
	struct mutex mutex;
	bool streaming;
	bool power_on;
	const struct sc2337p_mode *cur_mode;
	u32 module_index;
	const char *module_facing;
	const char *module_name;
	const char *len_name;
	bool is_thunderboot;
	bool is_thunderboot_ng;
	bool is_tb_ref_held;
	bool is_regulators_enabled;
	bool is_first_streamoff;
	enum rkmodule_sync_mode	sync_mode;
	bool enable_light_ctl;
	struct rk_light_param light_param;
	bool			is_standby;
};

#define to_sc2337p(sd) container_of(sd, struct sc2337p, subdev)

#if ENABLE_SHARE_IO
static struct gpio_desc *share_pwdn_gpio;
static struct gpio_desc *share_reset_gpio;
static DEFINE_MUTEX(share_io_mutex);
static u32 share_pwdn_refcnt;
static u32 share_reset_refcnt;
static u32 share_io_users;

/*
 * Drop the caller's share_io_users reference; when the last user is gone,
 * release the shared GPIO descriptors (obtained with non-devm gpiod_get)
 * and reset the state so that a later probe can take fresh ones.
 */
static void sc2337p_share_io_put(void)
{
	mutex_lock(&share_io_mutex);
	if (share_io_users > 0)
		share_io_users--;
	if (share_io_users == 0) {
		if (!IS_ERR_OR_NULL(share_reset_gpio)) {
			gpiod_put(share_reset_gpio);
			share_reset_gpio = NULL;
		}
		share_reset_refcnt = 0;
		if (!IS_ERR_OR_NULL(share_pwdn_gpio)) {
			gpiod_put(share_pwdn_gpio);
			share_pwdn_gpio = NULL;
		}
		share_pwdn_refcnt = 0;
	}
	mutex_unlock(&share_io_mutex);
}
#endif

/*
 * Xclk 27Mhz
 */
static const struct regval sc2337p_global_regs[] = {
	{ REG_NULL, 0x00 },
};

/*
 * Xclk 27Mhz
 * max_framerate 30fps
 * mipi_datarate per lane 405Mbps, 2lane
 */
static const struct regval sc2337p_linear_10_1920x1080_30fps_regs[] = {
	{ 0x0103, 0x01 },
	{ 0x0100, 0x00 },
	{ 0x36e9, 0x80 },
	{ 0x37f9, 0x80 },
	{ 0x301f, 0x02 },
	{ 0x3106, 0x05 },
	{ 0x3248, 0x04 },
	{ 0x3249, 0x0b },
	{ 0x3253, 0x08 },
	{ 0x3301, 0x09 },
	{ 0x3302, 0xff },
	{ 0x3303, 0x10 },
	{ 0x3306, 0x80 },
	{ 0x3307, 0x02 },
	{ 0x3309, 0xc8 },
	{ 0x330a, 0x01 },
	{ 0x330b, 0x30 },
	{ 0x330c, 0x16 },
	{ 0x330d, 0xff },
	{ 0x3318, 0x02 },
	{ 0x331f, 0xb9 },
	{ 0x3321, 0x0a },
	{ 0x3327, 0x0e },
	{ 0x332b, 0x12 },
	{ 0x3333, 0x10 },
	{ 0x3334, 0x40 },
	{ 0x335e, 0x06 },
	{ 0x335f, 0x0a },
	{ 0x3364, 0x1f },
	{ 0x337c, 0x02 },
	{ 0x337d, 0x0e },
	{ 0x3390, 0x09 },
	{ 0x3391, 0x0f },
	{ 0x3392, 0x1f },
	{ 0x3393, 0x20 },
	{ 0x3394, 0x20 },
	{ 0x3395, 0xe0 },
	{ 0x33a2, 0x04 },
	{ 0x33b1, 0x80 },
	{ 0x33b2, 0x68 },
	{ 0x33b3, 0x42 },
	{ 0x33f9, 0x90 },
	{ 0x33fb, 0xd0 },
	{ 0x33fc, 0x0f },
	{ 0x33fd, 0x1f },
	{ 0x349f, 0x03 },
	{ 0x34a6, 0x0f },
	{ 0x34a7, 0x1f },
	{ 0x34a8, 0x42 },
	{ 0x34a9, 0x18 },
	{ 0x34aa, 0x01 },
	{ 0x34ab, 0x43 },
	{ 0x34ac, 0x01 },
	{ 0x34ad, 0x80 },
	{ 0x3630, 0xf4 },
	{ 0x3632, 0x44 },
	{ 0x3633, 0x22 },
	{ 0x3639, 0xf4 },
	{ 0x363c, 0x47 },
	{ 0x3670, 0x09 },
	{ 0x3674, 0xf4 },
	{ 0x3675, 0xfb },
	{ 0x3676, 0xed },
	{ 0x367c, 0x09 },
	{ 0x367d, 0x0f },
	{ 0x3690, 0x22 },
	{ 0x3691, 0x22 },
	{ 0x3692, 0x22 },
	{ 0x3698, 0x89 },
	{ 0x3699, 0x96 },
	{ 0x369a, 0xd0 },
	{ 0x369b, 0xd0 },
	{ 0x369c, 0x09 },
	{ 0x369d, 0x0f },
	{ 0x36a2, 0x09 },
	{ 0x36a3, 0x0f },
	{ 0x36a4, 0x1f },
	{ 0x36d0, 0x01 },
	{ 0x3722, 0xc1 },
	{ 0x3724, 0x41 },
	{ 0x3725, 0xc1 },
	{ 0x3728, 0x20 },
	{ 0x3900, 0x0d },
	{ 0x3905, 0x98 },
	{ 0x3919, 0x04 },
	{ 0x391b, 0x81 },
	{ 0x391c, 0x10 },
	{ 0x3933, 0x81 },
	{ 0x3934, 0xd0 },
	{ 0x3940, 0x75 },
	{ 0x3941, 0x00 },
	{ 0x3942, 0x01 },
	{ 0x3943, 0xd1 },
	{ 0x3952, 0x02 },
	{ 0x3953, 0x0f },
	{ 0x3e01, 0x45 },
	{ 0x3e02, 0xf0 },
	{ 0x3e08, 0x1f },
	{ 0x3e1b, 0x14 },
	{ 0x4509, 0x38 },
	{ 0x5799, 0x06 },
	{ 0x5ae0, 0xfe },
	{ 0x5ae1, 0x40 },
	{ 0x5ae2, 0x30 },
	{ 0x5ae3, 0x28 },
	{ 0x5ae4, 0x20 },
	{ 0x5ae5, 0x30 },
	{ 0x5ae6, 0x28 },
	{ 0x5ae7, 0x20 },
	{ 0x5ae8, 0x3c },
	{ 0x5ae9, 0x30 },
	{ 0x5aea, 0x28 },
	{ 0x5aeb, 0x3c },
	{ 0x5aec, 0x30 },
	{ 0x5aed, 0x28 },
	{ 0x5aee, 0xfe },
	{ 0x5aef, 0x40 },
	{ 0x5af4, 0x30 },
	{ 0x5af5, 0x28 },
	{ 0x5af6, 0x20 },
	{ 0x5af7, 0x30 },
	{ 0x5af8, 0x28 },
	{ 0x5af9, 0x20 },
	{ 0x5afa, 0x3c },
	{ 0x5afb, 0x30 },
	{ 0x5afc, 0x28 },
	{ 0x5afd, 0x3c },
	{ 0x5afe, 0x30 },
	{ 0x5aff, 0x28 },
	{ 0x3028, 0x04 }, /* Power on delay(0.6ms) before exposure */
	{ 0x36e9, 0x20 },
	{ 0x37f9, 0x27 },
	{ REG_NULL, 0x00 },
};

/* sync mode regs */
static __maybe_unused const struct regval sc2337p_internal_sync_master_start_regs[] = {
	{0x300a, 0x24}, /* sync as output PAD */
	{0x3032, 0xa0},
	{0x3222, 0x00}, /* master mode */
	{0x3216, 0x00},
	{0x3217, 0x04},
	{0x3224, 0x92}, /* fsync trigger */
	{REG_NULL, 0x00},
};

static __maybe_unused const struct regval sc2337p_internal_sync_master_stop_regs[] = {
	{REG_NULL, 0x00},
};

static __maybe_unused const struct regval sc2337p_internal_sync_slave_start_regs[] = {
	{0x3222, 0x02}, /* slave mode */
	{0x3230, 0x00},
	{0x3231, 0x04}, /* Rows Before Read */
	{0x3224, 0x92}, /* fsync trigger */
	{REG_NULL, 0x00},
};

static __maybe_unused const struct regval sc2337p_internal_sync_slave_stop_regs[] = {
	{REG_NULL, 0x00},
};

static const struct sc2337p_mode supported_modes[] = {
	{
		.width = 1920,
		.height = 1080,
		.max_fps = {
			.numerator = 10000,
			.denominator = 300000,
		},
		.exp_def = 0x080,
		.hts_def = 0x08ca,
		.vts_def = 0x0465,
		.bus_fmt = MEDIA_BUS_FMT_SBGGR10_1X10,
		.reg_list = sc2337p_linear_10_1920x1080_30fps_regs,
		.hdr_mode = NO_HDR,
		.xvclk_freq = 27000000,
		.link_freq_idx = 0,
		.vc[PAD0] = V4L2_MBUS_CSI2_CHANNEL_0,
	},
};

static const s64 link_freq_menu_items[] = {
	SC2337P_LINK_FREQ_405,
};

/*
 * Only a global color bar pattern is supported, toggled via BIT(3)
 * of SC2337P_REG_TEST_PATTERN.
 */
static const char *const sc2337p_test_pattern_menu[] = {
	"Disabled",
	"Enabled",
};

static int sc2337p_read_reg(struct i2c_client *client, u16 reg,
			    unsigned int len, u32 *val);
/* Write registers up to 4 at a time */
static int sc2337p_write_reg(struct i2c_client *client, u16 reg, u32 len,
			     u32 val)
{
	u32 buf_i, val_i;
	u8 buf[6];
	u8 *val_p;
	__be32 val_be;

	if (len > 4)
		return -EINVAL;

	buf[0] = reg >> 8;
	buf[1] = reg & 0xff;

	val_be = cpu_to_be32(val);
	val_p = (u8 *)&val_be;
	buf_i = 2;
	val_i = 4 - len;

	while (val_i < 4)
		buf[buf_i++] = val_p[val_i++];

	if (i2c_master_send(client, buf, len + 2) != len + 2) {
		u32 _u32_val = 0;

		sc2337p_read_reg(client, reg, len, &_u32_val);
		dev_err(&client->dev, "w reg:0x%x failed, cur_val:%u, need_val:%u\n",
			reg, _u32_val, val);
		return -EIO;
	}
	return 0;
}

static int sc2337p_write_array(struct i2c_client *client,
			       const struct regval *regs)
{
	u32 i;
	int ret = 0;

	for (i = 0; ret == 0 && regs[i].addr != REG_NULL; i++)
		ret = sc2337p_write_reg(client, regs[i].addr,
					SC2337P_REG_VALUE_08BIT, regs[i].val);

	return ret;
}

/* Read registers up to 4 at a time */
static int sc2337p_read_reg(struct i2c_client *client, u16 reg,
			    unsigned int len, u32 *val)
{
	struct i2c_msg msgs[2];
	u8 *data_be_p;
	__be32 data_be = 0;
	__be16 reg_addr_be = cpu_to_be16(reg);
	int ret;

	if (len > 4 || !len)
		return -EINVAL;

	data_be_p = (u8 *)&data_be;
	/* Write register address */
	msgs[0].addr = client->addr;
	msgs[0].flags = 0;
	msgs[0].len = 2;
	msgs[0].buf = (u8 *)&reg_addr_be;

	/* Read data from register */
	msgs[1].addr = client->addr;
	msgs[1].flags = I2C_M_RD;
	msgs[1].len = len;
	msgs[1].buf = &data_be_p[4 - len];

	ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret != ARRAY_SIZE(msgs))
		return -EIO;

	*val = be32_to_cpu(data_be);

	return 0;
}

static int sc2337p_set_gain_reg(struct sc2337p *sc2337p, u32 gain)
{
	u32 coarse_again = 0, coarse_dgain = 0, fine_dgain = 0;
	u32 gain_factor;
	int ret = 0;

	gain_factor = gain * 1000 / 32;
	if (gain_factor < 1000) {
		coarse_again = 0x00;
		coarse_dgain = 0x00;
		fine_dgain = 0x80;
	} else if (gain_factor < 1000 * 2) { /*1x ~ 2x gain*/
		coarse_again = 0x00;
		coarse_dgain = 0x00;
		fine_dgain = gain_factor * 128 / 1000;
	} else if (gain_factor < 1000 * 4) { /*2x ~ 4x gain*/
		coarse_again = 0x08;
		coarse_dgain = 0x00;
		fine_dgain = gain_factor * 128 / 1000 / 2;
	} else if (gain_factor < 1000 * 8) { /*4x ~ 8x gain*/
		coarse_again = 0x09;
		coarse_dgain = 0x00;
		fine_dgain = gain_factor * 128 / 1000 / 4;
	} else if (gain_factor < 1000 * 16) { /*8x ~ 16x gain*/
		coarse_again = 0x0b;
		coarse_dgain = 0x00;
		fine_dgain = gain_factor * 128 / 1000 / 8;
	} else if (gain_factor < 1000 * 32) { /*16x ~ 32x gain*/
		coarse_again = 0x0f;
		coarse_dgain = 0x00;
		fine_dgain = gain_factor * 128 / 1000 / 16;
		/* open dgain begin, max digital gain 4X */
	} else if (gain_factor < 1000 * 64) { /*32x ~ 64x gain*/
		coarse_again = 0x1f;
		coarse_dgain = 0x00;
		fine_dgain = gain_factor * 128 / 1000 / 32;
	} else if (gain_factor < 1000 * 128) { /*64x ~ 128x gain*/
		coarse_again = 0x1f;
		coarse_dgain = 0x01;
		fine_dgain = gain_factor * 128 / 1000 / 64;
	} else { /*max 128x gain*/
		coarse_again = 0x1f;
		coarse_dgain = 0x03;
		fine_dgain = 0x80;
	}
	fine_dgain = fine_dgain / 4 * 4;
	dev_dbg(&sc2337p->client->dev,
		"total_gain: 0x%x, d_gain: 0x%x, d_fine_gain: 0x%x, c_gain: 0x%x\n",
		gain, coarse_dgain, fine_dgain, coarse_again);

	ret = sc2337p_write_reg(sc2337p->client, SC2337P_REG_DIG_GAIN,
				SC2337P_REG_VALUE_08BIT, coarse_dgain);
	ret |= sc2337p_write_reg(sc2337p->client, SC2337P_REG_DIG_FINE_GAIN,
				 SC2337P_REG_VALUE_08BIT, fine_dgain);
	ret |= sc2337p_write_reg(sc2337p->client, SC2337P_REG_ANA_GAIN,
				 SC2337P_REG_VALUE_08BIT, coarse_again);

	return ret;
}

static int sc2337p_get_reso_dist(const struct sc2337p_mode *mode,
				 struct v4l2_mbus_framefmt *framefmt)
{
	return abs(mode->width - framefmt->width) +
	       abs(mode->height - framefmt->height);
}

static const struct sc2337p_mode *
sc2337p_find_best_fit(struct v4l2_subdev_format *fmt)
{
	struct v4l2_mbus_framefmt *framefmt = &fmt->format;
	int dist;
	int cur_best_fit = 0;
	int cur_best_fit_dist = -1;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(supported_modes); i++) {
		dist = sc2337p_get_reso_dist(&supported_modes[i], framefmt);
		if (cur_best_fit_dist == -1 || dist < cur_best_fit_dist) {
			cur_best_fit_dist = dist;
			cur_best_fit = i;
		} else if (dist == cur_best_fit_dist &&
			   framefmt->code == supported_modes[i].bus_fmt) {
			cur_best_fit = i;
			break;
		}
	}

	return &supported_modes[cur_best_fit];
}

static int sc2337p_set_fmt(struct v4l2_subdev *sd,
			   struct v4l2_subdev_pad_config *cfg,
			   struct v4l2_subdev_format *fmt)
{
	struct sc2337p *sc2337p = to_sc2337p(sd);
	const struct sc2337p_mode *mode;
	s64 h_blank, vblank_def;
	u64 dst_link_freq = 0;
	u64 dst_pixel_rate = 0;

	mutex_lock(&sc2337p->mutex);

	mode = sc2337p_find_best_fit(fmt);
	fmt->format.code = mode->bus_fmt;
	fmt->format.width = mode->width;
	fmt->format.height = mode->height;
	fmt->format.field = V4L2_FIELD_NONE;
	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY) {
#ifdef CONFIG_VIDEO_V4L2_SUBDEV_API
		*v4l2_subdev_get_try_format(sd, cfg, fmt->pad) = fmt->format;
#else
		mutex_unlock(&sc2337p->mutex);
		return -ENOTTY;
#endif
	} else {
		sc2337p->cur_mode = mode;
		h_blank = mode->hts_def - mode->width;
		__v4l2_ctrl_modify_range(sc2337p->hblank, h_blank, h_blank, 1,
					 h_blank);
		vblank_def = mode->vts_def - mode->height;
		__v4l2_ctrl_modify_range(sc2337p->vblank, vblank_def,
					 SC2337P_VTS_MAX - mode->height, 1,
					 vblank_def);
		dst_link_freq = mode->link_freq_idx;
		dst_pixel_rate =
			(u32)link_freq_menu_items[mode->link_freq_idx] /
			SC2337P_BITS_PER_SAMPLE * 2 * SC2337P_LANES;
		__v4l2_ctrl_s_ctrl_int64(sc2337p->pixel_rate, dst_pixel_rate);
		__v4l2_ctrl_s_ctrl(sc2337p->link_freq, dst_link_freq);
	}

	mutex_unlock(&sc2337p->mutex);

	return 0;
}

static int sc2337p_get_fmt(struct v4l2_subdev *sd,
			   struct v4l2_subdev_pad_config *cfg,
			   struct v4l2_subdev_format *fmt)
{
	struct sc2337p *sc2337p = to_sc2337p(sd);
	const struct sc2337p_mode *mode;

	mutex_lock(&sc2337p->mutex);
	mode = sc2337p->cur_mode;
	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY) {
#ifdef CONFIG_VIDEO_V4L2_SUBDEV_API
		fmt->format = *v4l2_subdev_get_try_format(sd, cfg, fmt->pad);
#else
		mutex_unlock(&sc2337p->mutex);
		return -ENOTTY;
#endif
	} else {
		fmt->format.width = mode->width;
		fmt->format.height = mode->height;
		fmt->format.code = mode->bus_fmt;
		fmt->format.field = V4L2_FIELD_NONE;
		/* format info: width/height/data type/virctual channel */
		if (fmt->pad < PAD_MAX && mode->hdr_mode != NO_HDR)
			fmt->reserved[0] = mode->vc[fmt->pad];
		else
			fmt->reserved[0] = mode->vc[PAD0];
	}
	mutex_unlock(&sc2337p->mutex);

	return 0;
}

static int sc2337p_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_pad_config *cfg,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	struct sc2337p *sc2337p = to_sc2337p(sd);

	if (code->index != 0)
		return -EINVAL;
	code->code = sc2337p->cur_mode->bus_fmt;

	return 0;
}

static int sc2337p_enum_frame_sizes(struct v4l2_subdev *sd,
				    struct v4l2_subdev_pad_config *cfg,
				    struct v4l2_subdev_frame_size_enum *fse)
{
	if (fse->index >= ARRAY_SIZE(supported_modes))
		return -EINVAL;

	if (fse->code != supported_modes[0].bus_fmt)
		return -EINVAL;

	fse->min_width = supported_modes[fse->index].width;
	fse->max_width = supported_modes[fse->index].width;
	fse->max_height = supported_modes[fse->index].height;
	fse->min_height = supported_modes[fse->index].height;

	return 0;
}

static int sc2337p_enable_test_pattern(struct sc2337p *sc2337p, u32 pattern)
{
	u32 val = 0;
	int ret = 0;

	ret = sc2337p_read_reg(sc2337p->client, SC2337P_REG_TEST_PATTERN,
			       SC2337P_REG_VALUE_08BIT, &val);
	if (ret)
		return ret;

	if (pattern)
		val |= SC2337P_TEST_PATTERN_BIT_MASK;
	else
		val &= ~SC2337P_TEST_PATTERN_BIT_MASK;

	ret |= sc2337p_write_reg(sc2337p->client, SC2337P_REG_TEST_PATTERN,
				 SC2337P_REG_VALUE_08BIT, val);
	return ret;
}

static int sc2337p_g_frame_interval(struct v4l2_subdev *sd,
				    struct v4l2_subdev_frame_interval *fi)
{
	struct sc2337p *sc2337p = to_sc2337p(sd);
	const struct sc2337p_mode *mode = sc2337p->cur_mode;

	fi->interval = mode->max_fps;

	return 0;
}

static int sc2337p_g_mbus_config(struct v4l2_subdev *sd, unsigned int pad_id,
				 struct v4l2_mbus_config *config)
{
	struct sc2337p *sc2337p = to_sc2337p(sd);
	const struct sc2337p_mode *mode = sc2337p->cur_mode;

	u32 val = 1 << (SC2337P_LANES - 1) | V4L2_MBUS_CSI2_CHANNEL_0 |
		  V4L2_MBUS_CSI2_CONTINUOUS_CLOCK;

	if (mode->hdr_mode != NO_HDR)
		val |= V4L2_MBUS_CSI2_CHANNEL_1;
	if (mode->hdr_mode == HDR_X3)
		val |= V4L2_MBUS_CSI2_CHANNEL_2;

	config->type = V4L2_MBUS_CSI2_DPHY;
	config->flags = val;

	return 0;
}

static void sc2337p_get_module_inf(struct sc2337p *sc2337p,
				   struct rkmodule_inf *inf)
{
	memset(inf, 0, sizeof(*inf));
	strscpy(inf->base.sensor, SC2337P_NAME, sizeof(inf->base.sensor));
	strscpy(inf->base.module, sc2337p->module_name,
		sizeof(inf->base.module));
	strscpy(inf->base.lens, sc2337p->len_name, sizeof(inf->base.lens));
}

static long sc2337p_ioctl(struct v4l2_subdev *sd, unsigned int cmd, void *arg)
{
	struct sc2337p *sc2337p = to_sc2337p(sd);
	struct rkmodule_hdr_cfg *hdr;
	u32 i, h, w;
	long ret = 0;
	u32 stream = 0;
	int cur_best_fit = -1;
	int cur_best_fit_dist = -1;
	int cur_dist, cur_fps, dst_fps;
	u32 *sync_mode = NULL;
	struct rk_light_param *light_param;

	switch (cmd) {
	case RKMODULE_GET_MODULE_INFO:
		sc2337p_get_module_inf(sc2337p, (struct rkmodule_inf *)arg);
		break;
	case RKMODULE_GET_HDR_CFG:
		hdr = (struct rkmodule_hdr_cfg *)arg;
		hdr->esp.mode = HDR_NORMAL_VC;
		hdr->hdr_mode = sc2337p->cur_mode->hdr_mode;
		break;
	case RKMODULE_SET_HDR_CFG:
		hdr = (struct rkmodule_hdr_cfg *)arg;
		mutex_lock(&sc2337p->mutex);
		if (hdr->hdr_mode == sc2337p->cur_mode->hdr_mode) {
			mutex_unlock(&sc2337p->mutex);
			return 0;
		}
		w = sc2337p->cur_mode->width;
		h = sc2337p->cur_mode->height;
		dst_fps = DIV_ROUND_CLOSEST(sc2337p->cur_mode->max_fps.denominator,
					    sc2337p->cur_mode->max_fps.numerator);
		for (i = 0; i < ARRAY_SIZE(supported_modes); i++) {
			if (w == supported_modes[i].width &&
			    h == supported_modes[i].height &&
			    supported_modes[i].hdr_mode == hdr->hdr_mode) {
				cur_fps = DIV_ROUND_CLOSEST(supported_modes[i].max_fps.denominator,
							    supported_modes[i].max_fps.numerator);
				cur_dist = abs(cur_fps - dst_fps);
				if (cur_best_fit_dist == -1 || cur_dist < cur_best_fit_dist) {
					cur_best_fit_dist = cur_dist;
					cur_best_fit = i;
				} else if (cur_dist == cur_best_fit_dist) {
					cur_best_fit = i;
					break;
				}
			}
		}
		if (cur_best_fit == -1) {
			dev_err(&sc2337p->client->dev,
				"not find hdr mode:%d %dx%d config\n",
				hdr->hdr_mode, w, h);
			ret = -EINVAL;
		} else {
			sc2337p->cur_mode = &supported_modes[cur_best_fit];
			w = sc2337p->cur_mode->hts_def -
			    sc2337p->cur_mode->width;
			h = sc2337p->cur_mode->vts_def -
			    sc2337p->cur_mode->height;
			__v4l2_ctrl_modify_range(sc2337p->hblank, w, w, 1, w);
			__v4l2_ctrl_modify_range(
				sc2337p->vblank, h,
				SC2337P_VTS_MAX - sc2337p->cur_mode->height, 1,
				h);
		}
		mutex_unlock(&sc2337p->mutex);
		break;
	case RKMODULE_SET_QUICK_STREAM:

		stream = *((u32 *)arg);
		dev_info(&sc2337p->client->dev, "quick stream, state %s -> %s\n",
			 sc2337p->streaming ? "on" : "off",
			 stream ? "on" : "off");

		mutex_lock(&sc2337p->mutex);
		/*
		 * Maybe stream off is missed, which leads to no stream
		 * when exiting AOV.
		 */
		if (stream == sc2337p->streaming)
			goto quick_stream_unlock;

		if (sc2337p->enable_light_ctl) {
			sc2337p->light_param.light_enable = stream;
			ret = light_ctl_write(sc2337p->module_index,
					      &sc2337p->light_param);
			if (ret)
				dev_err(&sc2337p->client->dev,
					"light ctl write failed(%ld)\n", ret);
		}

		if (stream) {
#if ENABLE_SHARE_IO
			if (!IS_ERR(share_pwdn_gpio)) {
				mutex_lock(&share_io_mutex);
				if (share_pwdn_refcnt == 0) {
					gpiod_set_value_cansleep(share_pwdn_gpio, 1);
					usleep_range(4000, 5000);
				}
				++share_pwdn_refcnt;
				dev_info(&sc2337p->client->dev,
					 "stream on, pwdn ref cnt %d\n",
					 share_pwdn_refcnt);
				mutex_unlock(&share_io_mutex);
			}
#else
			if (!IS_ERR(sc2337p->pwdn_gpio))
				gpiod_set_value_cansleep(sc2337p->pwdn_gpio, 1);
#endif
			sc2337p->is_standby = false;
			/*
			 * Use the unlocked variant: the control handler lock
			 * is sc2337p->mutex itself, which is held here.
			 * streaming is only reported once the sensor really
			 * starts streaming.
			 */
			ret = __v4l2_ctrl_handler_setup(&sc2337p->ctrl_handler);
			if (ret) {
				dev_err(&sc2337p->client->dev,
					"__v4l2_ctrl_handler_setup fail(%ld)\n",
					ret);
				goto quick_stream_on_fail;
			}
			ret = sc2337p_write_reg(sc2337p->client,
						SC2337P_REG_CTRL_MODE,
						SC2337P_REG_VALUE_08BIT,
						SC2337P_MODE_STREAMING);
			if (ret)
				goto quick_stream_on_fail;
			sc2337p->streaming = stream;
		} else {
			ret = sc2337p_write_reg(sc2337p->client,
						SC2337P_REG_CTRL_MODE,
						SC2337P_REG_VALUE_08BIT,
						SC2337P_MODE_SW_STANDBY);
			if (ret) {
				dev_err(&sc2337p->client->dev,
					"quick stream standby write fail(%ld)\n",
					ret);
				goto quick_stream_unlock;
			}
			sc2337p->is_standby = true;
#if ENABLE_SHARE_IO
			if (!IS_ERR(share_pwdn_gpio)) {
				mutex_lock(&share_io_mutex);
				if (share_pwdn_refcnt > 0) {
					--share_pwdn_refcnt;
					if (share_pwdn_refcnt == 0)
						gpiod_set_value_cansleep(share_pwdn_gpio, 0);
				}
				dev_info(&sc2337p->client->dev,
					 "stream off, pwdn ref cnt %d\n",
					 share_pwdn_refcnt);
				mutex_unlock(&share_io_mutex);
			}
#else
			if (!IS_ERR(sc2337p->pwdn_gpio))
				gpiod_set_value_cansleep(sc2337p->pwdn_gpio, 0);
#endif
			sc2337p->streaming = stream;
		}
		goto quick_stream_unlock;

quick_stream_on_fail:
		sc2337p->is_standby = true;
#if ENABLE_SHARE_IO
		if (!IS_ERR_OR_NULL(share_pwdn_gpio)) {
			mutex_lock(&share_io_mutex);
			if (share_pwdn_refcnt > 0) {
				--share_pwdn_refcnt;
				if (share_pwdn_refcnt == 0)
					gpiod_set_value_cansleep(share_pwdn_gpio, 0);
			}
			mutex_unlock(&share_io_mutex);
		}
#else
		if (!IS_ERR(sc2337p->pwdn_gpio))
			gpiod_set_value_cansleep(sc2337p->pwdn_gpio, 0);
#endif
quick_stream_unlock:
		mutex_unlock(&sc2337p->mutex);
		break;
	case RKMODULE_GET_SYNC_MODE:
		sync_mode = (u32 *)arg;
		*sync_mode = sc2337p->sync_mode;
		break;
	case RKMODULE_SET_SYNC_MODE:
		sync_mode = (u32 *)arg;
		if (sync_mode) {
			sc2337p->sync_mode = *sync_mode;
			dev_info(&sc2337p->client->dev, "set sync mode is: %s\n",
				 ((*sync_mode == EXTERNAL_MASTER_MODE) ||
				  (*sync_mode == SLAVE_MODE)) ? "secondary" : "primary");
		} else {
			dev_info(&sc2337p->client->dev, "set sync mode is: NO_SYNC_MODE\n");
		}
		break;
	case RKCIS_CMD_FLASH_LIGHT_CTRL:
		dev_info(&sc2337p->client->dev, "set flash light param\n");
		light_param = (struct rk_light_param *)arg;
		if (light_param->light_enable) {
			memcpy(&sc2337p->light_param, light_param, sizeof(struct rk_light_param));
			sc2337p->enable_light_ctl = true;
		} else {
			sc2337p->enable_light_ctl = false;
		}
		break;
	default:
		ret = -ENOIOCTLCMD;
		break;
	}

	return ret;
}

#ifdef CONFIG_COMPAT
static long sc2337p_compat_ioctl32(struct v4l2_subdev *sd, unsigned int cmd,
				   unsigned long arg)
{
	void __user *up = compat_ptr(arg);
	struct rkmodule_inf *inf;
	struct rkmodule_hdr_cfg *hdr;
	struct rk_light_param *light_param;
	long ret;
	u32 stream = 0;
	u32 sync_mode;

	switch (cmd) {
	case RKMODULE_GET_MODULE_INFO:
		inf = kzalloc(sizeof(*inf), GFP_KERNEL);
		if (!inf) {
			ret = -ENOMEM;
			return ret;
		}

		ret = sc2337p_ioctl(sd, cmd, inf);
		if (!ret) {
			if (copy_to_user(up, inf, sizeof(*inf)))
				ret = -EFAULT;
		}
		kfree(inf);
		break;
	case RKMODULE_GET_HDR_CFG:
		hdr = kzalloc(sizeof(*hdr), GFP_KERNEL);
		if (!hdr) {
			ret = -ENOMEM;
			return ret;
		}

		ret = sc2337p_ioctl(sd, cmd, hdr);
		if (!ret) {
			if (copy_to_user(up, hdr, sizeof(*hdr)))
				ret = -EFAULT;
		}
		kfree(hdr);
		break;
	case RKMODULE_SET_HDR_CFG:
		hdr = kzalloc(sizeof(*hdr), GFP_KERNEL);
		if (!hdr) {
			ret = -ENOMEM;
			return ret;
		}

		ret = copy_from_user(hdr, up, sizeof(*hdr));
		if (!ret)
			ret = sc2337p_ioctl(sd, cmd, hdr);
		else
			ret = -EFAULT;
		kfree(hdr);
		break;
	case RKMODULE_SET_QUICK_STREAM:
		ret = copy_from_user(&stream, up, sizeof(u32));
		if (!ret)
			ret = sc2337p_ioctl(sd, cmd, &stream);
		else
			ret = -EFAULT;
		break;
	case RKMODULE_GET_SYNC_MODE:
		ret = sc2337p_ioctl(sd, cmd, &sync_mode);
		if (!ret) {
			ret = copy_to_user(up, &sync_mode, sizeof(u32));
			if (ret)
				ret = -EFAULT;
		}
		break;
	case RKMODULE_SET_SYNC_MODE:
		ret = copy_from_user(&sync_mode, up, sizeof(u32));
		if (!ret)
			ret = sc2337p_ioctl(sd, cmd, &sync_mode);
		else
			ret = -EFAULT;
		break;
	case RKCIS_CMD_FLASH_LIGHT_CTRL:
		light_param = kzalloc(sizeof(*light_param), GFP_KERNEL);
		if (!light_param) {
			ret = -ENOMEM;
			return ret;
		}
		ret = copy_from_user(light_param, up, sizeof(*light_param));
		if (!ret)
			ret = sc2337p_ioctl(sd, cmd, light_param);
		else
			ret = -EFAULT;
		kfree(light_param);
		break;
	default:
		ret = -ENOIOCTLCMD;
		break;
	}

	return ret;
}
#endif

static int __sc2337p_start_stream(struct sc2337p *sc2337p)
{
	int ret = 0;

	sc2337p->is_standby = false;
	if (!sc2337p->is_thunderboot) {
		ret = sc2337p_write_array(sc2337p->client,
					  sc2337p->cur_mode->reg_list);
		if (ret)
			return ret;
		/* In case these controls are set before streaming */
		ret = __v4l2_ctrl_handler_setup(&sc2337p->ctrl_handler);
		if (ret)
			return ret;

		if (sc2337p->sync_mode == INTERNAL_MASTER_MODE ||
		    sc2337p->sync_mode == SOFT_SYNC_MODE) {
			ret |= sc2337p_write_array(sc2337p->client,
						   sc2337p_internal_sync_master_start_regs);
		} else if (sc2337p->sync_mode == EXTERNAL_MASTER_MODE) {
			ret |= sc2337p_write_array(sc2337p->client,
						   sc2337p_internal_sync_slave_start_regs);
		} else if (sc2337p->sync_mode == SLAVE_MODE) {
			ret |= sc2337p_write_array(sc2337p->client,
						   sc2337p_internal_sync_slave_start_regs);
		}
		if (ret) {
			dev_err(&sc2337p->client->dev,
				"write sync regs failed\n");
			return ret;
		}
	}

	if (sc2337p->sync_mode == NO_SYNC_MODE)
		ret |= sc2337p_write_reg(sc2337p->client, SC2337P_REG_CTRL_MODE,
					 SC2337P_REG_VALUE_08BIT,
					 SC2337P_MODE_STREAMING);
	return ret;
}

static int __sc2337p_stop_stream(struct sc2337p *sc2337p)
{
	/*
	 * Drop the runtime PM reference grabbed at probe() time for
	 * thunderboot, it must be released exactly once at the first
	 * stream off, no matter whether thunderboot worked or not.
	 */
	if (sc2337p->is_tb_ref_held) {
		sc2337p->is_tb_ref_held = false;
		pm_runtime_put(&sc2337p->client->dev);
	}
	if (sc2337p->is_thunderboot)
		sc2337p->is_first_streamoff = true;
	sc2337p->enable_light_ctl = false;
	return sc2337p_write_reg(sc2337p->client, SC2337P_REG_CTRL_MODE,
				 SC2337P_REG_VALUE_08BIT,
				 SC2337P_MODE_SW_STANDBY);
}

static int __sc2337p_power_on(struct sc2337p *sc2337p);
static void __sc2337p_power_off(struct sc2337p *sc2337p);

/*
 * Undo NG manual power_on only. Probe still holds one xvclk enable via
 * runtime PM; do not run the full power_off path.
 */
static void __sc2337p_undo_thunderboot_ng(struct sc2337p *sc2337p)
{
	if (!sc2337p->is_thunderboot_ng)
		return;

	sc2337p->is_thunderboot_ng = false;
	sc2337p->is_thunderboot = true;
	clk_disable_unprepare(sc2337p->xvclk);
#if ENABLE_SHARE_IO
	if (!IS_ERR_OR_NULL(share_pwdn_gpio)) {
		mutex_lock(&share_io_mutex);
		if (share_pwdn_refcnt > 0 && --share_pwdn_refcnt == 0)
			gpiod_set_value_cansleep(share_pwdn_gpio, 0);
		mutex_unlock(&share_io_mutex);
	}
	if (!IS_ERR_OR_NULL(share_reset_gpio)) {
		mutex_lock(&share_io_mutex);
		if (share_reset_refcnt > 0 && --share_reset_refcnt == 0)
			gpiod_set_value_cansleep(share_reset_gpio, 0);
		mutex_unlock(&share_io_mutex);
	}
#else
	if (!IS_ERR(sc2337p->pwdn_gpio))
		gpiod_set_value_cansleep(sc2337p->pwdn_gpio, 0);
	if (!IS_ERR(sc2337p->reset_gpio))
		gpiod_set_value_cansleep(sc2337p->reset_gpio, 0);
#endif
	if (!IS_ERR_OR_NULL(sc2337p->pins_sleep))
		pinctrl_select_state(sc2337p->pinctrl, sc2337p->pins_sleep);
	if (sc2337p->is_regulators_enabled) {
		regulator_bulk_disable(SC2337P_NUM_SUPPLIES, sc2337p->supplies);
		sc2337p->is_regulators_enabled = false;
	}
}

static int sc2337p_s_stream(struct v4l2_subdev *sd, int on)
{
	struct sc2337p *sc2337p = to_sc2337p(sd);
	struct i2c_client *client = sc2337p->client;
	int ret = 0;

	mutex_lock(&sc2337p->mutex);
	on = !!on;
	if (on == sc2337p->streaming)
		goto unlock_and_return;
	if (on) {
		if (sc2337p->is_thunderboot &&
		    rkisp_tb_get_state() == RKISP_TB_NG) {
			sc2337p->is_thunderboot = false;
			ret = __sc2337p_power_on(sc2337p);
			if (ret) {
				sc2337p->is_thunderboot = true;
				goto unlock_and_return;
			}
			/*
			 * The power on above is done outside of runtime PM
			 * accounting, note it so that the extra clock and
			 * regulator enables are compensated at power off.
			 */
			sc2337p->is_thunderboot_ng = true;
		}
		ret = pm_runtime_get_sync(&client->dev);
		if (ret < 0) {
			pm_runtime_put_noidle(&client->dev);
			__sc2337p_undo_thunderboot_ng(sc2337p);
			goto unlock_and_return;
		}
		ret = __sc2337p_start_stream(sc2337p);
		if (ret) {
			v4l2_err(sd, "start stream failed while write regs\n");
			pm_runtime_put(&client->dev);
			goto unlock_and_return;
		}
	} else {
		__sc2337p_stop_stream(sc2337p);
		pm_runtime_put(&client->dev);
	}

	sc2337p->streaming = on;
unlock_and_return:
	mutex_unlock(&sc2337p->mutex);
	return ret;
}

static int sc2337p_s_power(struct v4l2_subdev *sd, int on)
{
	struct sc2337p *sc2337p = to_sc2337p(sd);
	struct i2c_client *client = sc2337p->client;
	int ret = 0;

	mutex_lock(&sc2337p->mutex);

	/* If the power state is not modified - no work to do. */
	if (sc2337p->power_on == !!on)
		goto unlock_and_return;

	if (on) {
		ret = pm_runtime_get_sync(&client->dev);
		if (ret < 0) {
			pm_runtime_put_noidle(&client->dev);
			goto unlock_and_return;
		}

		if (!sc2337p->is_thunderboot) {
			ret = sc2337p_write_array(sc2337p->client,
						  sc2337p_global_regs);
			if (ret) {
				v4l2_err(sd, "could not set init registers\n");
				pm_runtime_put_noidle(&client->dev);
				goto unlock_and_return;
			}
		}

		sc2337p->power_on = true;
	} else {
		pm_runtime_put(&client->dev);
		sc2337p->power_on = false;
	}

unlock_and_return:
	mutex_unlock(&sc2337p->mutex);

	return ret;
}

/* Calculate the delay in us by clock rate and clock cycles */
static inline u32 sc2337p_cal_delay(u32 cycles, struct sc2337p *sc2337p)
{
	return DIV_ROUND_UP(cycles,
			    sc2337p->cur_mode->xvclk_freq / 1000 / 1000);
}

static int __sc2337p_power_on(struct sc2337p *sc2337p)
{
	int ret;
	u32 delay_us;
	struct device *dev = &sc2337p->client->dev;

	if (!IS_ERR_OR_NULL(sc2337p->pins_default)) {
		ret = pinctrl_select_state(sc2337p->pinctrl,
					   sc2337p->pins_default);
		if (ret < 0)
			dev_err(dev, "could not set pins\n");
	}
	ret = clk_set_rate(sc2337p->xvclk, sc2337p->cur_mode->xvclk_freq);
	if (ret < 0)
		dev_warn(dev, "Failed to set xvclk rate (%uHz)\n",
			 sc2337p->cur_mode->xvclk_freq);
	if (clk_get_rate(sc2337p->xvclk) != sc2337p->cur_mode->xvclk_freq)
		dev_warn(dev, "xvclk mismatched, modes are based on %uHz\n",
			 sc2337p->cur_mode->xvclk_freq);
	ret = clk_prepare_enable(sc2337p->xvclk);
	if (ret < 0) {
		dev_err(dev, "Failed to enable xvclk\n");
		return ret;
	}

	if (sc2337p->is_thunderboot)
		return 0;

#if ENABLE_SHARE_IO
	mutex_lock(&share_io_mutex);
	if (!IS_ERR(share_reset_gpio)) {
		if (share_reset_refcnt == 0)
			gpiod_set_value_cansleep(share_reset_gpio, 0);
	}
	ret = regulator_bulk_enable(SC2337P_NUM_SUPPLIES, sc2337p->supplies);
	if (ret < 0) {
		dev_err(dev, "Failed to enable regulators\n");
		mutex_unlock(&share_io_mutex);
		goto disable_clk;
	}
	usleep_range(500, 1000);
	if (!IS_ERR(share_reset_gpio)) {
		if (share_reset_refcnt == 0)
			gpiod_set_value_cansleep(share_reset_gpio, 1);
		++share_reset_refcnt;
		dev_info(dev, "power on, reset ref cnt %d\n",
			 share_reset_refcnt);
	}
	if (!IS_ERR(share_pwdn_gpio)) {
		if (share_pwdn_refcnt == 0)
			gpiod_set_value_cansleep(share_pwdn_gpio, 1);
		++share_pwdn_refcnt;
		dev_info(dev, "power on, pwdn ref cnt %d\n",
			 share_pwdn_refcnt);
	}
	mutex_unlock(&share_io_mutex);

	if (!IS_ERR(share_reset_gpio))
		usleep_range(6000, 8000);
	else
		usleep_range(12000, 16000);
#else
	if (!IS_ERR(sc2337p->reset_gpio))
		gpiod_set_value_cansleep(sc2337p->reset_gpio, 0);

	ret = regulator_bulk_enable(SC2337P_NUM_SUPPLIES, sc2337p->supplies);
	if (ret < 0) {
		dev_err(dev, "Failed to enable regulators\n");
		goto disable_clk;
	}

	if (!IS_ERR(sc2337p->reset_gpio))
		gpiod_set_value_cansleep(sc2337p->reset_gpio, 1);

	usleep_range(500, 1000);
	if (!IS_ERR(sc2337p->pwdn_gpio))
		gpiod_set_value_cansleep(sc2337p->pwdn_gpio, 1);

	if (!IS_ERR(sc2337p->reset_gpio))
		usleep_range(6000, 8000);
	else
		usleep_range(12000, 16000);
#endif

	/* 8192 cycles prior to first SCCB transaction */
	delay_us = sc2337p_cal_delay(8192, sc2337p);
	usleep_range(delay_us, delay_us * 2);

	sc2337p->is_regulators_enabled = true;
	return 0;

disable_clk:
	clk_disable_unprepare(sc2337p->xvclk);

	return ret;
}

static void __sc2337p_power_off(struct sc2337p *sc2337p)
{
	int ret;
	struct device *dev = &sc2337p->client->dev;

	clk_disable_unprepare(sc2337p->xvclk);
	if (sc2337p->is_thunderboot_ng) {
		sc2337p->is_thunderboot_ng = false;
		/* Extra clk from NG manual power_on; regulator pairs below. */
		clk_disable_unprepare(sc2337p->xvclk);
	}
	if (sc2337p->is_thunderboot) {
		if (sc2337p->is_first_streamoff) {
			sc2337p->is_thunderboot = false;
			sc2337p->is_first_streamoff = false;
		} else {
			return;
		}
	}

#if ENABLE_SHARE_IO
	if (!IS_ERR(share_pwdn_gpio)) {
		mutex_lock(&share_io_mutex);
		if (share_pwdn_refcnt > 0) {
			--share_pwdn_refcnt;
			if (share_pwdn_refcnt == 0)
				gpiod_set_value_cansleep(share_pwdn_gpio, 0);
		}
		dev_info(dev, "power off, pwdn ref cnt %d\n",
			 share_pwdn_refcnt);
		mutex_unlock(&share_io_mutex);
	}
	if (!IS_ERR(share_reset_gpio)) {
		mutex_lock(&share_io_mutex);
		if (share_reset_refcnt > 0) {
			--share_reset_refcnt;
			if (share_reset_refcnt == 0)
				gpiod_set_value_cansleep(share_reset_gpio, 0);
		}
		dev_info(dev, "power off, reset ref cnt %d\n",
			 share_reset_refcnt);
		mutex_unlock(&share_io_mutex);
	}
#else
	if (!IS_ERR(sc2337p->pwdn_gpio))
		gpiod_set_value_cansleep(sc2337p->pwdn_gpio, 0);
	if (!IS_ERR(sc2337p->reset_gpio))
		gpiod_set_value_cansleep(sc2337p->reset_gpio, 0);
#endif

	if (!IS_ERR_OR_NULL(sc2337p->pins_sleep)) {
		ret = pinctrl_select_state(sc2337p->pinctrl,
					   sc2337p->pins_sleep);
		if (ret < 0)
			dev_dbg(dev, "could not set pins\n");
	}
	if (sc2337p->is_regulators_enabled) {
		regulator_bulk_disable(SC2337P_NUM_SUPPLIES, sc2337p->supplies);
		sc2337p->is_regulators_enabled = false;
	}
}

static int sc2337p_runtime_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc2337p *sc2337p = to_sc2337p(sd);

	return __sc2337p_power_on(sc2337p);
}

static int sc2337p_runtime_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc2337p *sc2337p = to_sc2337p(sd);

	__sc2337p_power_off(sc2337p);

	return 0;
}

#ifdef CONFIG_VIDEO_V4L2_SUBDEV_API
static int sc2337p_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	struct sc2337p *sc2337p = to_sc2337p(sd);
	struct v4l2_mbus_framefmt *try_fmt =
		v4l2_subdev_get_try_format(sd, fh->pad, 0);
	const struct sc2337p_mode *def_mode = &supported_modes[0];

	mutex_lock(&sc2337p->mutex);
	/* Initialize try_fmt */
	try_fmt->width = def_mode->width;
	try_fmt->height = def_mode->height;
	try_fmt->code = def_mode->bus_fmt;
	try_fmt->field = V4L2_FIELD_NONE;

	mutex_unlock(&sc2337p->mutex);
	/* No crop or compose */

	return 0;
}
#endif

static int
sc2337p_enum_frame_interval(struct v4l2_subdev *sd,
			    struct v4l2_subdev_pad_config *cfg,
			    struct v4l2_subdev_frame_interval_enum *fie)
{
	if (fie->index >= ARRAY_SIZE(supported_modes))
		return -EINVAL;

	fie->code = supported_modes[fie->index].bus_fmt;
	fie->width = supported_modes[fie->index].width;
	fie->height = supported_modes[fie->index].height;
	fie->interval = supported_modes[fie->index].max_fps;
	fie->reserved[0] = supported_modes[fie->index].hdr_mode;
	return 0;
}

static const struct dev_pm_ops sc2337p_pm_ops = { SET_RUNTIME_PM_OPS(
	sc2337p_runtime_suspend, sc2337p_runtime_resume, NULL)
};

#ifdef CONFIG_VIDEO_V4L2_SUBDEV_API
static const struct v4l2_subdev_internal_ops sc2337p_internal_ops = {
	.open = sc2337p_open,
};
#endif

static const struct v4l2_subdev_core_ops sc2337p_core_ops = {
	.s_power = sc2337p_s_power,
	.ioctl = sc2337p_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = sc2337p_compat_ioctl32,
#endif
};

static const struct v4l2_subdev_video_ops sc2337p_video_ops = {
	.s_stream = sc2337p_s_stream,
	.g_frame_interval = sc2337p_g_frame_interval,
};

static const struct v4l2_subdev_pad_ops sc2337p_pad_ops = {
	.enum_mbus_code = sc2337p_enum_mbus_code,
	.enum_frame_size = sc2337p_enum_frame_sizes,
	.enum_frame_interval = sc2337p_enum_frame_interval,
	.get_fmt = sc2337p_get_fmt,
	.set_fmt = sc2337p_set_fmt,
	.get_mbus_config = sc2337p_g_mbus_config,
};

static const struct v4l2_subdev_ops sc2337p_subdev_ops = {
	.core = &sc2337p_core_ops,
	.video = &sc2337p_video_ops,
	.pad = &sc2337p_pad_ops,
};

static int sc2337p_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sc2337p *sc2337p =
		container_of(ctrl->handler, struct sc2337p, ctrl_handler);
	struct i2c_client *client = sc2337p->client;
	s64 max;
	int ret = 0;
	u32 val = 0;

	/* Propagate change of current control to all related controls */
	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		/* Update max exposure while meeting expected vblanking */
		max = sc2337p->cur_mode->height + ctrl->val - 6;
		__v4l2_ctrl_modify_range(sc2337p->exposure,
					 sc2337p->exposure->minimum, max,
					 sc2337p->exposure->step,
					 sc2337p->exposure->default_value);
		break;
	}

	if (sc2337p->is_standby) {
		dev_dbg(&client->dev, "%s: is_standby = true, will return\n", __func__);
		return 0;
	}
	ret = pm_runtime_get_if_in_use(&client->dev);
	if (ret <= 0)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		dev_dbg(&client->dev, "set exposure 0x%x\n", ctrl->val);
		if (sc2337p->cur_mode->hdr_mode == NO_HDR) {
			val = ctrl->val;
			/* 4 least significant bits of expsoure are fractional part */
			ret = sc2337p_write_reg(sc2337p->client,
						SC2337P_REG_EXPOSURE_H,
						SC2337P_REG_VALUE_08BIT,
						SC2337P_FETCH_EXP_H(val));
			ret |= sc2337p_write_reg(sc2337p->client,
						 SC2337P_REG_EXPOSURE_M,
						 SC2337P_REG_VALUE_08BIT,
						 SC2337P_FETCH_EXP_M(val));
			ret |= sc2337p_write_reg(sc2337p->client,
						 SC2337P_REG_EXPOSURE_L,
						 SC2337P_REG_VALUE_08BIT,
						 SC2337P_FETCH_EXP_L(val));
		}
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		dev_dbg(&client->dev, "set gain 0x%x\n", ctrl->val);
		if (sc2337p->cur_mode->hdr_mode == NO_HDR)
			ret = sc2337p_set_gain_reg(sc2337p, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		dev_dbg(&client->dev, "set vblank 0x%x\n", ctrl->val);
		ret = sc2337p_write_reg(sc2337p->client, SC2337P_REG_VTS_H,
					SC2337P_REG_VALUE_08BIT,
					(ctrl->val + sc2337p->cur_mode->height) >> 8);
		ret |= sc2337p_write_reg(sc2337p->client, SC2337P_REG_VTS_L,
					 SC2337P_REG_VALUE_08BIT,
					 (ctrl->val + sc2337p->cur_mode->height) & 0xff);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = sc2337p_enable_test_pattern(sc2337p, ctrl->val);
		break;
	case V4L2_CID_HFLIP:
		ret = sc2337p_read_reg(sc2337p->client, SC2337P_FLIP_MIRROR_REG,
				       SC2337P_REG_VALUE_08BIT, &val);
		ret |= sc2337p_write_reg(sc2337p->client,
					 SC2337P_FLIP_MIRROR_REG,
					 SC2337P_REG_VALUE_08BIT,
					 SC2337P_FETCH_MIRROR(val, ctrl->val));
		break;
	case V4L2_CID_VFLIP:
		ret = sc2337p_read_reg(sc2337p->client, SC2337P_FLIP_MIRROR_REG,
				       SC2337P_REG_VALUE_08BIT, &val);
		ret |= sc2337p_write_reg(sc2337p->client,
					 SC2337P_FLIP_MIRROR_REG,
					 SC2337P_REG_VALUE_08BIT,
					 SC2337P_FETCH_FLIP(val, ctrl->val));
		break;
	default:
		dev_warn(&client->dev, "%s Unhandled id:0x%x, val:0x%x\n",
			 __func__, ctrl->id, ctrl->val);
		break;
	}

	pm_runtime_put(&client->dev);

	return ret;
}

static const struct v4l2_ctrl_ops sc2337p_ctrl_ops = {
	.s_ctrl = sc2337p_set_ctrl,
};

static int sc2337p_initialize_controls(struct sc2337p *sc2337p)
{
	const struct sc2337p_mode *mode;
	struct v4l2_ctrl_handler *handler;
	s64 exposure_max, vblank_def;
	u32 h_blank;
	int ret;
	u64 dst_link_freq = 0;
	u64 dst_pixel_rate = 0;

	handler = &sc2337p->ctrl_handler;
	mode = sc2337p->cur_mode;
	ret = v4l2_ctrl_handler_init(handler, 9);
	if (ret)
		return ret;
	handler->lock = &sc2337p->mutex;

	sc2337p->link_freq =
		v4l2_ctrl_new_int_menu(handler, NULL, V4L2_CID_LINK_FREQ,
				       ARRAY_SIZE(link_freq_menu_items) - 1, 0,
				       link_freq_menu_items);
	if (sc2337p->link_freq)
		sc2337p->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	dst_link_freq = mode->link_freq_idx;
	dst_pixel_rate = (u32)link_freq_menu_items[mode->link_freq_idx] /
			 SC2337P_BITS_PER_SAMPLE * 2 * SC2337P_LANES;
	sc2337p->pixel_rate =
		v4l2_ctrl_new_std(handler, NULL, V4L2_CID_PIXEL_RATE, 0,
				  PIXEL_RATE_WITH_405M_10BIT, 1,
				  dst_pixel_rate);

	h_blank = mode->hts_def - mode->width;
	sc2337p->hblank = v4l2_ctrl_new_std(handler, NULL, V4L2_CID_HBLANK,
					    h_blank, h_blank, 1, h_blank);
	if (sc2337p->hblank)
		sc2337p->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	vblank_def = mode->vts_def - mode->height;
	sc2337p->vblank =
		v4l2_ctrl_new_std(handler, &sc2337p_ctrl_ops, V4L2_CID_VBLANK,
				  vblank_def, SC2337P_VTS_MAX - mode->height, 1,
				  vblank_def);
	exposure_max = mode->vts_def - 6;
	sc2337p->exposure =
		v4l2_ctrl_new_std(handler, &sc2337p_ctrl_ops, V4L2_CID_EXPOSURE,
				  SC2337P_EXPOSURE_MIN, exposure_max,
				  SC2337P_EXPOSURE_STEP, mode->exp_def);
	sc2337p->anal_gain =
		v4l2_ctrl_new_std(handler, &sc2337p_ctrl_ops,
				  V4L2_CID_ANALOGUE_GAIN, SC2337P_GAIN_MIN,
				  SC2337P_GAIN_MAX, SC2337P_GAIN_STEP,
				  SC2337P_GAIN_DEFAULT);
	sc2337p->test_pattern = v4l2_ctrl_new_std_menu_items(
					handler, &sc2337p_ctrl_ops, V4L2_CID_TEST_PATTERN,
					ARRAY_SIZE(sc2337p_test_pattern_menu) - 1, 0, 0,
					sc2337p_test_pattern_menu);
	v4l2_ctrl_new_std(handler, &sc2337p_ctrl_ops, V4L2_CID_HFLIP, 0, 1, 1,
			  0);
	v4l2_ctrl_new_std(handler, &sc2337p_ctrl_ops, V4L2_CID_VFLIP, 0, 1, 1,
			  0);
	if (handler->error) {
		ret = handler->error;
		dev_err(&sc2337p->client->dev, "Failed to init controls(%d)\n",
			ret);
		goto err_free_handler;
	}

	sc2337p->subdev.ctrl_handler = handler;
	__v4l2_ctrl_s_ctrl(sc2337p->link_freq, dst_link_freq);
	sc2337p->is_standby = false;

	return 0;

err_free_handler:
	v4l2_ctrl_handler_free(handler);

	return ret;
}

static int sc2337p_check_sensor_id(struct sc2337p *sc2337p,
				   struct i2c_client *client)
{
	struct device *dev = &sc2337p->client->dev;
	u32 id = 0;
	int ret;

	if (sc2337p->is_thunderboot) {
		dev_info(dev,
			 "Enable thunderboot mode, skip sensor id check\n");
		return 0;
	}

	/* According to sensor FAE: need to start stream before read id */
	ret = sc2337p_write_reg(sc2337p->client, SC2337P_REG_ID_SETUP,
				SC2337P_REG_VALUE_08BIT, 0xF8);
	if (ret)
		return ret;
	ret = sc2337p_write_reg(sc2337p->client, SC2337P_REG_CTRL_MODE,
				SC2337P_REG_VALUE_08BIT,
				SC2337P_MODE_STREAMING);
	if (ret)
		goto err_standby;
	usleep_range(5000, 6000);
	ret = sc2337p_read_reg(client, SC2337P_REG_CHIP_ID,
			       SC2337P_REG_VALUE_16BIT, &id);
	if (ret) {
		dev_err(dev, "Failed to read sensor id, ret(%d)\n", ret);
		goto err_standby;
	}
	if (id != CHIP_ID) {
		dev_err(dev, "Unexpected sensor id(%06x)\n", id);
		ret = -ENODEV;
		goto err_standby;
	}

	dev_info(dev, "Detected SC%06x sensor\n", id);
	ret = 0;

err_standby:
	/* Best-effort return to standby after the ID-read stream on. */
	if (sc2337p_write_reg(sc2337p->client, SC2337P_REG_CTRL_MODE,
			      SC2337P_REG_VALUE_08BIT,
			      SC2337P_MODE_SW_STANDBY) && !ret)
		dev_warn(dev, "Write SW_STANDBY failed\n");
	return ret;
}

static int sc2337p_configure_regulators(struct sc2337p *sc2337p)
{
	unsigned int i;

	for (i = 0; i < SC2337P_NUM_SUPPLIES; i++)
		sc2337p->supplies[i].supply = sc2337p_supply_names[i];

	return devm_regulator_bulk_get(&sc2337p->client->dev,
				       SC2337P_NUM_SUPPLIES, sc2337p->supplies);
}

static int sc2337p_probe(struct i2c_client *client,
			 const struct i2c_device_id *id)
{
	struct device *dev = &client->dev;
	struct device_node *node = dev->of_node;
	struct sc2337p *sc2337p;
	struct v4l2_subdev *sd;
	char facing[2];
	int ret;
	const char *sync_mode_name = NULL;

	dev_info(dev, "driver sc2337p version: %02x.%02x.%02x\n",
		 DRIVER_VERSION >> 16, (DRIVER_VERSION & 0xff00) >> 8,
		 DRIVER_VERSION & 0x00ff);

	sc2337p = devm_kzalloc(dev, sizeof(*sc2337p), GFP_KERNEL);
	if (!sc2337p)
		return -ENOMEM;

	ret = of_property_read_u32(node, RKMODULE_CAMERA_MODULE_INDEX,
				   &sc2337p->module_index);
	ret |= of_property_read_string(node, RKMODULE_CAMERA_MODULE_FACING,
				       &sc2337p->module_facing);
	ret |= of_property_read_string(node, RKMODULE_CAMERA_MODULE_NAME,
				       &sc2337p->module_name);
	ret |= of_property_read_string(node, RKMODULE_CAMERA_LENS_NAME,
				       &sc2337p->len_name);
	if (ret) {
		dev_err(dev, "could not get module information!\n");
		return -EINVAL;
	}

	ret = of_property_read_string(node, RKMODULE_CAMERA_SYNC_MODE,
				      &sync_mode_name);
	if (ret) {
		sc2337p->sync_mode = NO_SYNC_MODE;
		dev_dbg(dev, "could not get sync mode, using NO_SYNC_MODE\n");
	} else if (strcmp(sync_mode_name, RKMODULE_EXTERNAL_MASTER_MODE) == 0) {
		sc2337p->sync_mode = EXTERNAL_MASTER_MODE;
		dev_info(dev, "sync_mode = [EXTERNAL_MASTER_MODE]\n");
	} else if (strcmp(sync_mode_name, RKMODULE_INTERNAL_MASTER_MODE) == 0) {
		sc2337p->sync_mode = INTERNAL_MASTER_MODE;
		dev_info(dev, "sync_mode = [INTERNAL_MASTER_MODE]\n");
	} else if (strcmp(sync_mode_name, RKMODULE_SLAVE_MODE) == 0) {
		sc2337p->sync_mode = SLAVE_MODE;
		dev_info(dev, "sync_mode = [SLAVE_MODE]\n");
	} else if (strcmp(sync_mode_name, RKMODULE_SOFT_SYNC_MODE) == 0) {
		sc2337p->sync_mode = SOFT_SYNC_MODE;
		dev_info(dev, "sync_mode = [SOFT_SYNC_MODE]\n");
	} else {
		sc2337p->sync_mode = NO_SYNC_MODE;
		dev_info(dev, "sync_mode = [NO_SYNC_MODE]\n");
	}

	sc2337p->is_thunderboot =
		IS_ENABLED(CONFIG_VIDEO_ROCKCHIP_THUNDER_BOOT_ISP);

	sc2337p->client = client;
	sc2337p->cur_mode = &supported_modes[0];

	sc2337p->xvclk = devm_clk_get(dev, "xvclk");
	if (IS_ERR(sc2337p->xvclk)) {
		dev_err(dev, "Failed to get xvclk\n");
		return -EINVAL;
	}

#if ENABLE_SHARE_IO
	/*
	 * Take the shared GPIOs with a plain (non-devm) gpiod_get() so that
	 * their lifetime is not tied to whichever instance probed first.
	 * Every instance registers itself as a share_io_users reference and
	 * releases it again on remove/probe failure via sc2337p_share_io_put();
	 * the descriptors are only put once the last user is gone.
	 */
	mutex_lock(&share_io_mutex);
	if (IS_ERR_OR_NULL(share_reset_gpio)) {
		share_reset_gpio =
			gpiod_get(dev, "reset",
				  sc2337p->is_thunderboot ? GPIOD_ASIS : GPIOD_OUT_LOW);
		if (!IS_ERR(share_reset_gpio))
			share_reset_refcnt = 0;
	}
	if (IS_ERR(share_reset_gpio))
		dev_warn(dev, "Failed to get share reset-gpios\n");

	if (IS_ERR_OR_NULL(share_pwdn_gpio)) {
		share_pwdn_gpio =
			gpiod_get(dev, "pwdn",
				  sc2337p->is_thunderboot ? GPIOD_ASIS : GPIOD_OUT_LOW);
		if (!IS_ERR(share_pwdn_gpio))
			share_pwdn_refcnt = 0;
	}
	if (IS_ERR(share_pwdn_gpio))
		dev_warn(dev, "Failed to get share pwdn-gpios\n");
	share_io_users++;
	mutex_unlock(&share_io_mutex);
#else
	if (sc2337p->is_thunderboot) {
		sc2337p->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
		if (IS_ERR(sc2337p->reset_gpio))
			dev_warn(dev, "Failed to get reset-gpios\n");
		sc2337p->pwdn_gpio = devm_gpiod_get(dev, "pwdn", GPIOD_ASIS);
		if (IS_ERR(sc2337p->pwdn_gpio))
			dev_warn(dev, "Failed to get pwdn-gpios\n");
	} else {
		sc2337p->reset_gpio =
			devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
		if (IS_ERR(sc2337p->reset_gpio))
			dev_warn(dev, "Failed to get reset-gpios\n");
		sc2337p->pwdn_gpio = devm_gpiod_get(dev, "pwdn", GPIOD_OUT_LOW);
		if (IS_ERR(sc2337p->pwdn_gpio))
			dev_warn(dev, "Failed to get pwdn-gpios\n");
	}
#endif

	sc2337p->pinctrl = devm_pinctrl_get(dev);
	if (!IS_ERR(sc2337p->pinctrl)) {
		sc2337p->pins_default = pinctrl_lookup_state(
			sc2337p->pinctrl, OF_CAMERA_PINCTRL_STATE_DEFAULT);
		if (IS_ERR(sc2337p->pins_default))
			dev_err(dev, "could not get default pinstate\n");

		sc2337p->pins_sleep = pinctrl_lookup_state(
			sc2337p->pinctrl, OF_CAMERA_PINCTRL_STATE_SLEEP);
		if (IS_ERR(sc2337p->pins_sleep))
			dev_err(dev, "could not get sleep pinstate\n");
	} else {
		dev_err(dev, "no pinctrl\n");
	}

	ret = sc2337p_configure_regulators(sc2337p);
	if (ret) {
		dev_err(dev, "Failed to get power regulators\n");
#if ENABLE_SHARE_IO
		sc2337p_share_io_put();
#endif
		return ret;
	}

	mutex_init(&sc2337p->mutex);

	sd = &sc2337p->subdev;
	v4l2_i2c_subdev_init(sd, client, &sc2337p_subdev_ops);
	ret = sc2337p_initialize_controls(sc2337p);
	if (ret)
		goto err_destroy_mutex;

	ret = __sc2337p_power_on(sc2337p);
	if (ret)
		goto err_free_handler;

	ret = sc2337p_check_sensor_id(sc2337p, client);
	if (ret)
		goto err_power_off;

#ifdef CONFIG_VIDEO_V4L2_SUBDEV_API
	sd->internal_ops = &sc2337p_internal_ops;
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS;
#endif
#if defined(CONFIG_MEDIA_CONTROLLER)
	sc2337p->pad.flags = MEDIA_PAD_FL_SOURCE;
	sd->entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ret = media_entity_pads_init(&sd->entity, 1, &sc2337p->pad);
	if (ret < 0)
		goto err_power_off;
#endif

	memset(facing, 0, sizeof(facing));
	if (strcmp(sc2337p->module_facing, "back") == 0)
		facing[0] = 'b';
	else
		facing[0] = 'f';

	snprintf(sd->name, sizeof(sd->name), "m%02d_%s_%s %s",
		 sc2337p->module_index, facing, SC2337P_NAME,
		 dev_name(sd->dev));
	ret = v4l2_async_register_subdev_sensor_common(sd);
	if (ret) {
		dev_err(dev, "v4l2 async register subdev failed\n");
		goto err_clean_entity;
	}

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	if (sc2337p->is_thunderboot) {
		ret = pm_runtime_get_sync(dev);
		if (ret < 0) {
			pm_runtime_put_noidle(dev);
			dev_err(dev, "pm_runtime_get_sync failed(%d)\n", ret);
			goto err_unregister;
		}
		sc2337p->is_tb_ref_held = true;
	} else {
		pm_runtime_idle(dev);
	}

	return 0;

err_unregister:
	v4l2_async_unregister_subdev(sd);
	pm_runtime_disable(dev);
err_clean_entity:
#if defined(CONFIG_MEDIA_CONTROLLER)
	media_entity_cleanup(&sd->entity);
#endif
err_power_off:
	__sc2337p_power_off(sc2337p);
err_free_handler:
	v4l2_ctrl_handler_free(&sc2337p->ctrl_handler);
err_destroy_mutex:
	mutex_destroy(&sc2337p->mutex);
#if ENABLE_SHARE_IO
	sc2337p_share_io_put();
#endif

	return ret;
}

static int sc2337p_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc2337p *sc2337p = to_sc2337p(sd);

	v4l2_async_unregister_subdev(sd);
#if defined(CONFIG_MEDIA_CONTROLLER)
	media_entity_cleanup(&sd->entity);
#endif
	v4l2_ctrl_handler_free(&sc2337p->ctrl_handler);
	mutex_destroy(&sc2337p->mutex);

	if (sc2337p->is_tb_ref_held) {
		sc2337p->is_tb_ref_held = false;
		/* Allow __sc2337p_power_off() to run the full teardown. */
		sc2337p->is_thunderboot = false;
		pm_runtime_put_sync(&client->dev);
	}

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		__sc2337p_power_off(sc2337p);
	pm_runtime_set_suspended(&client->dev);

#if ENABLE_SHARE_IO
	sc2337p_share_io_put();
#endif

	return 0;
}

#if IS_ENABLED(CONFIG_OF)
static const struct of_device_id sc2337p_of_match[] = {
	{ .compatible = "smartsens,sc2337p" },
	{},
};
MODULE_DEVICE_TABLE(of, sc2337p_of_match);
#endif

static const struct i2c_device_id sc2337p_match_id[] = {
	{ "smartsens,sc2337p", 0 },
	{},
};

static struct i2c_driver sc2337p_i2c_driver = {
	.driver = {
		.name = SC2337P_NAME,
		.pm = &sc2337p_pm_ops,
		.of_match_table = of_match_ptr(sc2337p_of_match),
	},
	.probe		= sc2337p_probe,
	.remove		= sc2337p_remove,
	.id_table	= sc2337p_match_id,
};

static int __init sensor_mod_init(void)
{
	return i2c_add_driver(&sc2337p_i2c_driver);
}

static void __exit sensor_mod_exit(void)
{
	i2c_del_driver(&sc2337p_i2c_driver);
}

#if defined(CONFIG_VIDEO_ROCKCHIP_THUNDER_BOOT_ISP) &&                         \
	!defined(CONFIG_INITCALL_ASYNC)
subsys_initcall(sensor_mod_init);
#else
device_initcall_sync(sensor_mod_init);
#endif
module_exit(sensor_mod_exit);

MODULE_DESCRIPTION("smartsens sc2337p sensor driver");
MODULE_LICENSE("GPL");
