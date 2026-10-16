// SPDX-License-Identifier: GPL-2.0
/*
 * sc855sl driver
 *
 * Copyright (C) 2026 Rockchip Electronics Co., Ltd.
 *
 * V0.0X01.0X01 first version
 * V0.0X01.0X02 change power_gpio to pwdn_gpio
 * V0.0X01.0X03 support thunder boot
 * V0.0X01.0X04 support sleep/wake up
 * V0.0X01.0X05 unified standby hw mode
 *
 */

// #define DEBUG
#include <linux/clk.h>
#include <linux/device.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/sysfs.h>
#include <linux/math64.h>
#include <linux/slab.h>
#include <linux/version.h>
#include <linux/rk-camera-module.h>
#include <media/media-entity.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-subdev.h>
#include <linux/pinctrl/consumer.h>
#include <linux/rk-preisp.h>
#include "../platform/rockchip/isp/rkisp_tb_helper.h"
#include "cam-sleep-wakeup.h"

#define DRIVER_VERSION KERNEL_VERSION(0, 0x01, 0x05)


#define MIPI_FREQ_348M			348000000	/* 696Mbps per lane */
#define SC855SL_MAX_LINK_FREQ MIPI_FREQ_348M

#define SC855SL_MAX_PIXEL_RATE \
	(SC855SL_MAX_LINK_FREQ / 10 * 2 * SC855SL_4LANES)

#define SC855SL_XVCLK_FREQ_24M 24000000

/* TODO: Get the real chip id from reg */
#define CHIP_ID 0xB19F
#define SC855SL_REG_CHIP_ID 0x3107

#define SC855SL_REG_CTRL_MODE 0x0100
#define SC855SL_MODE_SW_STANDBY 0x0
#define SC855SL_MODE_STREAMING BIT(0)

/*expo*/
#define SC855SL_EXPOSURE_MIN 1
#define SC855SL_EXPOSURE_STEP 1
#define SC855SL_VTS_MAX 0xffff


/*gain*/
//long frame and normal gain reg
#define SC855SL_REG_DGAIN 0x3e06
#define SC855SL_REG_AGAIN_H 0x3e08
#define SC855SL_REG_AGAIN_L 0x3e09
#define SC855SL_REG_DGAIN_FINE 0x3e07


#define SC855SL_FETCH_AGAIN_H(VAL) (((VAL) >> 8) & 0xFF)
#define SC855SL_FETCH_AGAIN_L(VAL) ((VAL) & 0xFF)

#define SC855SL_GAIN_MIN 0x10 /* real gain 1x */
#define SC855SL_GAIN_MAX (16 * 1207) /* read gain 1207x */
#define SC855SL_GAIN_STEP 1
#define SC855SL_GAIN_DEFAULT 0x10

/* VTS (Vertical Total Size) registers */
#define SC855SL_REG_VTS_H 0x326d //[5:0]
#define SC855SL_REG_VTS_M 0x320e //[7:0]
#define SC855SL_REG_VTS_L 0x320f //[7:0]

#define SC855SL_FETCH_VTS_H(VAL) (((VAL) >> 16) & 0x3F)
#define SC855SL_FETCH_VTS_M(VAL) (((VAL) >> 8) & 0xFF)
#define SC855SL_FETCH_VTS_L(VAL) ((VAL) & 0xFF)

/* Exposure registers (20-bit value across 4 registers) */
#define SC855SL_REG_EXP_0 0x3e20 //[23:20]
#define SC855SL_REG_EXP_1 0x3e00 //[19:12]
#define SC855SL_REG_EXP_2 0x3e01 //[11:4]
#define SC855SL_REG_EXP_3 0x3e02 //[3:0]

#define SC855SL_FETCH_EXP_0(VAL) (((VAL) >> 20) & 0x0F)
#define SC855SL_FETCH_EXP_1(VAL) (((VAL) >> 12) & 0xFF)
#define SC855SL_FETCH_EXP_2(VAL) (((VAL) >> 4) & 0xFF)
#define SC855SL_FETCH_EXP_3(VAL) (((VAL) & 0x0F) << 4)


#define SC855SL_SOFTWARE_RESET_REG 0x0103
#define SC855SL_REG_TEST_PATTERN 0x4501
#define SC855SL_TEST_PATTERN_ENABLE 0x08

#define SC855SL_FLIP_REG 0x3221
#define SC855SL_FLIP_MASK 0x60
#define SC855SL_MIRROR_MASK 0x06

#define REG_NULL 0xFFFF

#define SC855SL_REG_VALUE_08BIT 1
#define SC855SL_REG_VALUE_16BIT 2

#define SC855SL_4LANES 4

#define OF_CAMERA_PINCTRL_STATE_DEFAULT "rockchip,camera_default"
#define OF_CAMERA_PINCTRL_STATE_SLEEP "rockchip,camera_sleep"
#define OF_CAMERA_HDR_MODE "rockchip,camera-hdr-mode"
#define SC855SL_NAME "sc855sl"

static const char *const sc855sl_supply_names[] = {
	"dvdd", // Digital core power
	"dovdd", // Digital I/O power
	"avdd", // Analog power
};

#define SC855SL_NUM_SUPPLIES ARRAY_SIZE(sc855sl_supply_names)


struct regval {
	u16 addr;
	u8 val;
};

struct sc855sl_mode {
	u32 bus_fmt;
	u32 width;
	u32 height;
	struct v4l2_fract max_fps;
	u32 hts_def;
	u32 vts_def;
	u32 exp_def;
	u32 mipi_freq_idx;
	u32 xvclk_freq;
	u32 bpp;
	const struct regval *reg_list;
	u32 hdr_mode;
	u32 vc[PAD_MAX];
};

struct sc855sl {
	struct i2c_client *client;
	struct clk *xvclk;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *pwdn_gpio;
	struct regulator_bulk_data supplies[SC855SL_NUM_SUPPLIES];

	struct pinctrl *pinctrl;
	struct pinctrl_state *pins_default;
	struct pinctrl_state *pins_sleep;

	struct v4l2_subdev subdev;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl *exposure;
	struct v4l2_ctrl *anal_a_gain;
	struct v4l2_ctrl *hblank;
	struct v4l2_ctrl *vblank;
	struct v4l2_ctrl *test_pattern;
	struct v4l2_ctrl *pixel_rate;
	struct v4l2_ctrl *link_freq;
	struct mutex mutex;
	struct v4l2_fract cur_fps;
	bool streaming;
	bool power_on;
	const struct sc855sl_mode *cur_mode;
	u32 module_index;
	u32 cfg_num;
	const char *module_facing;
	const char *module_name;
	const char *len_name;
	u32 standby_hw;
	u32 cur_vts;
	bool has_init_exp;
	bool is_thunderboot;
	bool is_thunderboot_ng;
	bool is_tb_ref_held;
	bool is_regulators_enabled;
	bool is_first_streamoff;
	bool is_standby;
	struct preisp_hdrae_exp_s init_hdrae_exp;
	struct cam_sw_info *cam_sw_info;
};

#define to_sc855sl(sd) container_of(sd, struct sc855sl, subdev)

/*
 * Xclk 24Mhz
 * max_framerate 30fps
 * mipi_datarate per lane 696Mbps, 4lane
 * linear: 3840x2160
 * Cleaned_0x0e_SC855SL_raw_24Minput_mipi_phy8_4Lane_10bit_696Mbps_3840x2160_30fps_realgain_dvdd1v2
 */
static const struct regval sc855sl_linear10bit_3840x2160_30fps_regs[] = {
	{0x0103, 0x01},
	{0x0100, 0x00},
	{0x36e9, 0x80},
	{0x37f9, 0x80},
	{0x1d00, 0x00},
	{0x231d, 0x03},
	{0x236b, 0x04},
	{0x236c, 0x78},
	{0x2386, 0x08},
	{0x23b0, 0x00},
	{0x23b1, 0x08},
	{0x23b2, 0x00},
	{0x23b3, 0x18},
	{0x23b4, 0x00},
	{0x23b5, 0x38},
	{0x23b6, 0x04},
	{0x23b7, 0x08},
	{0x23b8, 0x04},
	{0x23b9, 0x38},
	{0x23ba, 0x04},
	{0x23bb, 0x78},
	{0x23bc, 0x04},
	{0x23bd, 0x08},
	{0x23be, 0x04},
	{0x23bf, 0x38},
	{0x23c0, 0x04},
	{0x23c1, 0x00},
	{0x23c2, 0x04},
	{0x23c3, 0x38},
	{0x23c4, 0x04},
	{0x23c5, 0x78},
	{0x23c6, 0x04},
	{0x23c7, 0x08},
	{0x23c8, 0x04},
	{0x23c9, 0x38},
	{0x2448, 0x04},
	{0x2449, 0x78},
	{0x244e, 0x00},
	{0x244f, 0x48},
	{0x24ad, 0x04},
	{0x3018, 0x72},
	{0x3019, 0xf0},
	{0x301a, 0x70},
	{0x301c, 0x40},
	{0x301e, 0x34},
	{0x301f, 0x0e},
	{0x302b, 0x2f},
	{0x3037, 0x00},
	{0x3208, 0x0f},
	{0x3209, 0x00},
	{0x320a, 0x08},
	{0x320b, 0x70},
	{0x320c, 0x02},
	{0x320d, 0x58},
	{0x320e, 0x08},
	{0x320f, 0xca},
	{0x3211, 0x10},
	{0x3213, 0x10},
	{0x3214, 0x11},
	{0x3215, 0x11},
	{0x3220, 0x00},
	{0x3223, 0xc0},
	{0x3236, 0x21},
	{0x3253, 0x30},
	{0x325f, 0x88},
	{0x32d1, 0x40},
	{0x32dd, 0x00},
	{0x32e0, 0x00},
	{0x32f7, 0x30},
	{0x3301, 0x06},
	{0x3302, 0x10},
	{0x3304, 0x40},
	{0x3305, 0x00},
	{0x3306, 0x40},
	{0x3307, 0x04},
	{0x3308, 0x10},
	{0x3309, 0x58},
	{0x330a, 0x00},
	{0x330b, 0x90},
	{0x330d, 0x08},
	{0x330e, 0x20},
	{0x331c, 0x01},
	{0x331e, 0x29},
	{0x331f, 0x41},
	{0x3320, 0x0c},
	{0x3326, 0x14},
	{0x3333, 0x10},
	{0x3334, 0x40},
	{0x334a, 0x1f},
	{0x3364, 0x5e},
	{0x3367, 0x0e},
	{0x3393, 0x10},
	{0x3394, 0x10},
	{0x3395, 0x18},
	{0x3399, 0x0c},
	{0x339a, 0x14},
	{0x339b, 0x1c},
	{0x339c, 0x24},
	{0x33ac, 0x10},
	{0x33ad, 0x1c},
	{0x33ae, 0x28},
	{0x33af, 0x42},
	{0x33b0, 0x0f},
	{0x33b1, 0x80},
	{0x33b2, 0x40},
	{0x33b3, 0x18},
	{0x33f8, 0x00},
	{0x33f9, 0x48},
	{0x33fa, 0x00},
	{0x33fb, 0x48},
	{0x3428, 0x08},
	{0x3429, 0x02},
	{0x342a, 0x04},
	{0x349d, 0x00},
	{0x349f, 0x03},
	{0x34a8, 0x10},
	{0x34a9, 0x08},
	{0x34aa, 0x00},
	{0x34ab, 0x98},
	{0x34ac, 0x00},
	{0x34ad, 0x98},
	{0x34b3, 0x00},
	{0x34b4, 0x98},
	{0x34ba, 0x02},
	{0x34bb, 0x15},
	{0x34f9, 0x00},
	{0x3604, 0x80},
	{0x3605, 0x80},
	{0x3606, 0x04},
	{0x3607, 0x08},
	{0x3608, 0x04},
	{0x3609, 0x18},
	{0x360a, 0x04},
	{0x360b, 0x78},
	{0x360d, 0x04},
	{0x360e, 0x08},
	{0x360f, 0x04},
	{0x3610, 0x78},
	{0x3611, 0x08},
	{0x3612, 0x08},
	{0x3613, 0x07},
	{0x3616, 0x0a},
	{0x3617, 0x04},
	{0x3618, 0x78},
	{0x3620, 0x04},
	{0x3621, 0x18},
	{0x3624, 0x04},
	{0x3625, 0x78},
	{0x3626, 0x04},
	{0x3627, 0x78},
	{0x362f, 0x04},
	{0x3633, 0x44},
	{0x3635, 0x40},
	{0x3637, 0x16},
	{0x363c, 0x40},
	{0x363d, 0x40},
	{0x3646, 0x07},
	{0x364a, 0x0c},
	{0x364b, 0x04},
	{0x3654, 0x00},
	{0x365d, 0x00},
	{0x3662, 0x80},
	{0x3663, 0x80},
	{0x366c, 0x00},
	{0x366d, 0x08},
	{0x366e, 0x04},
	{0x366f, 0x38},
	{0x3670, 0x81},
	{0x3671, 0x81},
	{0x3672, 0x62},
	{0x3673, 0x04},
	{0x3674, 0x08},
	{0x3675, 0x04},
	{0x3676, 0x18},
	{0x3679, 0x04},
	{0x367a, 0x78},
	{0x3685, 0x03},
	{0x3686, 0x03},
	{0x3687, 0x03},
	{0x3688, 0x03},
	{0x3689, 0x03},
	{0x368a, 0x03},
	{0x368b, 0x03},
	{0x368c, 0x03},
	{0x368d, 0x00},
	{0x368e, 0x08},
	{0x368f, 0x00},
	{0x3690, 0x18},
	{0x3691, 0x04},
	{0x3692, 0x00},
	{0x3693, 0x04},
	{0x3694, 0x08},
	{0x3695, 0x04},
	{0x3696, 0x18},
	{0x3697, 0x04},
	{0x3698, 0x38},
	{0x3699, 0x04},
	{0x369a, 0x78},
	{0x36bc, 0x04},
	{0x36bd, 0x08},
	{0x36be, 0x04},
	{0x36bf, 0x18},
	{0x36d0, 0x0f},
	{0x36d1, 0x30},
	{0x36d2, 0x25},
	{0x36d3, 0x25},
	{0x36d4, 0x25},
	{0x36d5, 0x04},
	{0x36d6, 0x00},
	{0x36d7, 0x04},
	{0x36d8, 0x38},
	{0x36e0, 0x64},
	{0x36e1, 0x75},
	{0x36ea, 0x1d},
	{0x36eb, 0x0d},
	{0x36ec, 0x4a},
	{0x36ed, 0x09},
	{0x36ef, 0x0c},
	{0x36fd, 0x00},
	{0x36fe, 0x04},
	{0x36ff, 0x04},
	{0x370f, 0xe3},
	{0x3710, 0x01},
	{0x3722, 0x3f},
	{0x3728, 0x00},
	{0x372a, 0x84},
	{0x372c, 0x03},
	{0x3784, 0x1f},
	{0x3790, 0x00},
	{0x3791, 0x12},
	{0x3792, 0x12},
	{0x3793, 0x84},
	{0x3794, 0x84},
	{0x3795, 0x84},
	{0x3796, 0x04},
	{0x3797, 0x08},
	{0x3798, 0x04},
	{0x3799, 0x78},
	{0x379a, 0x04},
	{0x379b, 0x08},
	{0x379c, 0x04},
	{0x379d, 0x18},
	{0x379e, 0x04},
	{0x379f, 0x08},
	{0x37a0, 0x04},
	{0x37a1, 0x78},
	{0x37a2, 0x03},
	{0x37a3, 0x03},
	{0x37a4, 0x0b},
	{0x37b0, 0x3f},
	{0x37b1, 0x3f},
	{0x37b2, 0xbf},
	{0x37b3, 0x04},
	{0x37b4, 0x08},
	{0x37b5, 0x04},
	{0x37b6, 0x78},
	{0x37ba, 0x2d},
	{0x37bb, 0x2d},
	{0x37bc, 0x2d},
	{0x37c1, 0x00},
	{0x37c2, 0x08},
	{0x37c3, 0x00},
	{0x37c4, 0x18},
	{0x37c5, 0x00},
	{0x37c6, 0x08},
	{0x37c7, 0x00},
	{0x37c8, 0x18},
	{0x37c9, 0x2d},
	{0x37ca, 0x2d},
	{0x37cb, 0x2d},
	{0x37cc, 0x2d},
	{0x37cd, 0x2d},
	{0x37ce, 0x2d},
	{0x37cf, 0x2d},
	{0x37d6, 0x2d},
	{0x37d7, 0x04},
	{0x37d8, 0x00},
	{0x37d9, 0x04},
	{0x37da, 0x08},
	{0x37db, 0x04},
	{0x37dc, 0x18},
	{0x37dd, 0x04},
	{0x37de, 0x38},
	{0x37df, 0x04},
	{0x37e0, 0x78},
	{0x37e1, 0x2d},
	{0x37e2, 0x2d},
	{0x37e3, 0x2d},
	{0x37e4, 0x2d},
	{0x37e5, 0x2d},
	{0x37e6, 0x04},
	{0x37e7, 0x00},
	{0x37e8, 0x04},
	{0x37e9, 0x08},
	{0x37ea, 0x04},
	{0x37eb, 0x18},
	{0x37ec, 0x04},
	{0x37ed, 0x38},
	{0x37ee, 0x04},
	{0x37ef, 0x78},
	{0x37fa, 0x5b},
	{0x37fb, 0x58},
	{0x37fc, 0x10},
	{0x37fd, 0x04},
	{0x3900, 0x05},
	{0x3903, 0x60},
	{0x3907, 0x01},
	{0x3908, 0x00},
	{0x391a, 0x40},
	{0x391b, 0x20},
	{0x391c, 0x10},
	{0x391d, 0x00},
	{0x391f, 0x61},
	{0x3926, 0xf2},
	{0x3929, 0x18},
	{0x3933, 0x80},
	{0x3934, 0x1e},
	{0x3935, 0x01},
	{0x3936, 0x7e},
	{0x3937, 0x79},
	{0x3938, 0x7d},
	{0x3939, 0x00},
	{0x393a, 0x00},
	{0x393b, 0x00},
	{0x393c, 0x00},
	{0x393f, 0x80},
	{0x3940, 0x09},
	{0x3941, 0x00},
	{0x3942, 0x09},
	{0x3943, 0x77},
	{0x3944, 0x76},
	{0x3945, 0x76},
	{0x3946, 0x76},
	{0x39c9, 0x10},
	{0x39dd, 0x00},
	{0x39de, 0x10},
	{0x39e7, 0x08},
	{0x39e8, 0x08},
	{0x39e9, 0x80},
	{0x39f0, 0x00},
	{0x39f1, 0x00},
	{0x39f2, 0x00},
	{0x39f3, 0x09},
	{0x39f4, 0x00},
	{0x39f5, 0x00},
	{0x39f6, 0x09},
	{0x39f7, 0x00},
	{0x39f8, 0x00},
	{0x39f9, 0x09},
	{0x39fa, 0x00},
	{0x3b0a, 0x00},
	{0x3b0b, 0x00},
	{0x3e00, 0x00},
	{0x3e01, 0x8c},
	{0x3e02, 0x20},
	{0x3e03, 0x03},
	{0x3e06, 0x01},
	{0x3e07, 0x00},
	{0x3e08, 0x00},
	{0x3e09, 0x10},
	{0x3e16, 0x09},
	{0x3e17, 0x90},
	{0x3e18, 0x02},
	{0x3e19, 0x64},
	{0x3e1b, 0x72},
	{0x3e1d, 0x0f},
	{0x41f9, 0x46},
	{0x41fa, 0x8b},
	{0x41fb, 0x60},
	{0x41fc, 0xdf},
	{0x41fd, 0x12},
	{0x41fe, 0x90},
	{0x4402, 0x01},
	{0x4403, 0x05},
	{0x4404, 0x0d},
	{0x4405, 0x10},
	{0x4406, 0x00},
	{0x4407, 0x88},
	{0x440c, 0x15},
	{0x440d, 0x15},
	{0x440e, 0x10},
	{0x440f, 0x1b},
	{0x4412, 0x01},
	{0x4424, 0x02},
	{0x4501, 0x00},
	{0x4504, 0x05},
	{0x4509, 0x1c},
	{0x450d, 0x0b},
	{0x4800, 0x24},
	{0x480f, 0x03},
	{0x481b, 0x3e},
	{0x4837, 0x16},
	{0x4937, 0x16},
	{0x5000, 0x2e},
	{0x5002, 0x06},
	{0x5010, 0x0f},
	{0x550e, 0x06},
	{0x550f, 0x34},
	{0x5780, 0x56},
	{0x5784, 0x10},
	{0x5785, 0x08},
	{0x5787, 0x0a},
	{0x5788, 0x0a},
	{0x5789, 0x08},
	{0x578a, 0x0a},
	{0x578b, 0x0a},
	{0x578c, 0x08},
	{0x578d, 0x41},
	{0x5790, 0x08},
	{0x5791, 0x04},
	{0x5792, 0x04},
	{0x5793, 0x08},
	{0x5794, 0x04},
	{0x5795, 0x04},
	{0x5799, 0x46},
	{0x579a, 0x77},
	{0x57a1, 0x04},
	{0x57a8, 0xd0},
	{0x57aa, 0x2a},
	{0x57ab, 0x7f},
	{0x57ac, 0x00},
	{0x57ad, 0x00},
	{0x58c0, 0x00},
	{0x58c1, 0x00},
	{0x58c2, 0x00},
	{0x58c3, 0x00},
	{0x58c4, 0x00},
	{0x58c5, 0x00},
	{0x58c6, 0x00},
	{0x58c7, 0x00},
	{0x58c8, 0x00},
	{0x58c9, 0x00},
	{0x58ca, 0x00},
	{0x58cb, 0x00},
	{0x36e9, 0x24},
	{0x37f9, 0x53},
	{REG_NULL, 0x00},
};

/*
 * Xclk 27Mhz
 * max_framerate 60fps
 * linear: 2560x1536
 */
static const struct regval sc855sl_linear10bit_2560x1536_60fps_regs[] = {
	{0x0103, 0x01},
	{0x0100, 0x00},
	{0x36e9, 0x80},
	{0x37f9, 0x80},
	{REG_NULL, 0x00},
};

/*
 * The width and height must be configured to be
 * the same as the current output resolution of the sensor.
 * The input width of the isp needs to be 16 aligned.
 * The input height of the isp needs to be 8 aligned.
 * If the width or height does not meet the alignment rules,
 * you can configure the cropping parameters with the following function to
 * crop out the appropriate resolution.
 * struct v4l2_subdev_pad_ops {
 *	.get_selection
 * }
 */
static const struct sc855sl_mode supported_modes[] = {
	{
		.bus_fmt = MEDIA_BUS_FMT_SBGGR10_1X10,
		.width = 3840,
		.height = 2160,
		.max_fps = {
			.numerator = 10000,
			.denominator = 300000,
		},
		.exp_def = 0x08c2,
		.hts_def = 0x101c,
		.vts_def = 0x08ca,
		.reg_list = sc855sl_linear10bit_3840x2160_30fps_regs,
		.hdr_mode = NO_HDR,
		.xvclk_freq = 24000000,
		.mipi_freq_idx = 0,
		.bpp = 10,
		.vc[PAD0] = 0,
	},
	{
		.bus_fmt = MEDIA_BUS_FMT_SBGGR10_1X10,
		.width = 2560,
		.height = 1536,
		.max_fps = {
			.numerator = 10000,
			.denominator = 600000,
		},
		.exp_def = 0x0640 - 8,
		.hts_def = 0x02ee * 5 - 0x180,
		.vts_def = 0x0640,
		.reg_list = sc855sl_linear10bit_2560x1536_60fps_regs,
		.hdr_mode = NO_HDR,
		.xvclk_freq = 27000000,
		.mipi_freq_idx = 0,
		.bpp = 10,
		.vc[PAD0] = 0,
	},
};

static const u32 bus_code[] = {
	MEDIA_BUS_FMT_SBGGR10_1X10,
};

static const char *const sc855sl_test_pattern_menu[] = {
	"Disabled", "Vertical Color Bar Type 1", "Vertical Color Bar Type 2",
	"Vertical Color Bar Type 3", "Vertical Color Bar Type 4"
};

static const s64 link_freq_items[] = {
	MIPI_FREQ_348M,
};

/* Write registers up to 4 at a time */
static int sc855sl_write_reg(struct i2c_client *client, u16 reg, u32 len,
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

	if (i2c_master_send(client, buf, len + 2) != len + 2)
		return -EIO;

	return 0;
}

static int sc855sl_write_array(struct i2c_client *client,
				const struct regval *regs)
{
	u32 i;
	int ret = 0;

	for (i = 0; ret == 0 && regs[i].addr != REG_NULL; i++) {
		ret = sc855sl_write_reg(client, regs[i].addr,
					 SC855SL_REG_VALUE_08BIT, regs[i].val);
	}
	return ret;
}

static int __maybe_unused sc855sl_write_array_wrapper(struct i2c_client *client,
						       void *buf)
{
	const struct regval *table = buf;

	return sc855sl_write_array(client, table);
}

/* Read registers up to 4 at a time */
static int sc855sl_read_reg(struct i2c_client *client, u16 reg,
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

static int sc855sl_get_reso_dist(const struct sc855sl_mode *mode,
				  struct v4l2_mbus_framefmt *framefmt)
{
	return abs(mode->width - framefmt->width) +
	       abs(mode->height - framefmt->height);
}

static const struct sc855sl_mode *
sc855sl_find_best_fit(struct sc855sl *sc855sl,
		       struct v4l2_subdev_format *fmt)
{
	struct v4l2_mbus_framefmt *framefmt = &fmt->format;
	int dist;
	int cur_best_fit = 0;
	int cur_best_fit_dist = -1;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(supported_modes); i++) {
		dist = sc855sl_get_reso_dist(&supported_modes[i], framefmt);
		if (cur_best_fit_dist == -1 || dist < cur_best_fit_dist) {
			cur_best_fit_dist = dist;
			cur_best_fit = i;
		} else if (dist == cur_best_fit_dist &&
			   framefmt->code == supported_modes[i].bus_fmt) {
			cur_best_fit = i;
			break;
		}
	}
	dev_info(&sc855sl->client->dev, "%s: cur_best_fit(%d)", __func__,
		 cur_best_fit);

	return &supported_modes[cur_best_fit];
}

static void sc855sl_change_mode(struct sc855sl *sc855sl,
				 const struct sc855sl_mode *mode)
{
	sc855sl->cur_mode = mode;
	sc855sl->cur_vts = sc855sl->cur_mode->vts_def;
	dev_info(&sc855sl->client->dev, "set fmt: cur_mode: %dx%d, hdr: %d\n",
		 mode->width, mode->height, mode->hdr_mode);
}

static int sc855sl_set_fmt(struct v4l2_subdev *sd,
			    struct v4l2_subdev_pad_config *cfg,
			    struct v4l2_subdev_format *fmt)
{
	struct sc855sl *sc855sl = to_sc855sl(sd);
	const struct sc855sl_mode *mode;
	s64 h_blank, vblank_def;
	u64 pixel_rate = 0;

	mutex_lock(&sc855sl->mutex);

	mode = sc855sl_find_best_fit(sc855sl, fmt);
	fmt->format.code = mode->bus_fmt;
	fmt->format.width = mode->width;
	fmt->format.height = mode->height;
	fmt->format.field = V4L2_FIELD_NONE;
	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY) {
#ifdef CONFIG_VIDEO_V4L2_SUBDEV_API
		*v4l2_subdev_get_try_format(sd, cfg, fmt->pad) =
			fmt->format;
#else
		mutex_unlock(&sc855sl->mutex);
		return -ENOTTY;
#endif
	} else {
		sc855sl_change_mode(sc855sl, mode);
		h_blank = mode->hts_def - mode->width;
		__v4l2_ctrl_modify_range(sc855sl->hblank, h_blank, h_blank, 1,
					 h_blank);
		vblank_def = mode->vts_def - mode->height;
		__v4l2_ctrl_modify_range(sc855sl->vblank, vblank_def,
					 SC855SL_VTS_MAX - mode->height, 1,
					 vblank_def);
		__v4l2_ctrl_s_ctrl(sc855sl->link_freq, mode->mipi_freq_idx);
		pixel_rate = (u32)link_freq_items[mode->mipi_freq_idx] /
			     mode->bpp * 2 * SC855SL_4LANES;
		__v4l2_ctrl_s_ctrl_int64(sc855sl->pixel_rate, pixel_rate);
		sc855sl->cur_fps = mode->max_fps;
		sc855sl->cur_vts = mode->vts_def;
	}

	mutex_unlock(&sc855sl->mutex);

	return 0;
}

static int sc855sl_get_fmt(struct v4l2_subdev *sd,
			    struct v4l2_subdev_pad_config *cfg,
			    struct v4l2_subdev_format *fmt)
{
	struct sc855sl *sc855sl = to_sc855sl(sd);
	const struct sc855sl_mode *mode;

	mutex_lock(&sc855sl->mutex);
	mode = sc855sl->cur_mode;
	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY) {
#ifdef CONFIG_VIDEO_V4L2_SUBDEV_API
		fmt->format =
			*v4l2_subdev_get_try_format(sd, cfg, fmt->pad);
#else
		mutex_unlock(&sc855sl->mutex);
		return -ENOTTY;
#endif
	} else {
		fmt->format.width = mode->width;
		fmt->format.height = mode->height;
		fmt->format.code = mode->bus_fmt;
		fmt->format.field = V4L2_FIELD_NONE;
		if (fmt->pad < PAD_MAX && mode->hdr_mode != NO_HDR)
			fmt->reserved[0] = mode->vc[fmt->pad];
		else
			fmt->reserved[0] = mode->vc[PAD0];
	}
	mutex_unlock(&sc855sl->mutex);

	return 0;
}

static int sc855sl_enum_mbus_code(struct v4l2_subdev *sd,
				   struct v4l2_subdev_pad_config *cfg,
				   struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index >= ARRAY_SIZE(bus_code))
		return -EINVAL;
	code->code = bus_code[code->index];

	return 0;
}

static int sc855sl_enum_frame_sizes(struct v4l2_subdev *sd,
				     struct v4l2_subdev_pad_config *cfg,
				     struct v4l2_subdev_frame_size_enum *fse)
{
	struct sc855sl *sc855sl = to_sc855sl(sd);

	if (fse->index >= sc855sl->cfg_num)
		return -EINVAL;

	if (fse->code != supported_modes[fse->index].bus_fmt)
		return -EINVAL;

	fse->min_width = supported_modes[fse->index].width;
	fse->max_width = supported_modes[fse->index].width;
	fse->max_height = supported_modes[fse->index].height;
	fse->min_height = supported_modes[fse->index].height;

	return 0;
}

static int sc855sl_enable_test_pattern(struct sc855sl *sc855sl, u32 pattern)
{
	u32 val = 0;
	int ret = 0;

	ret = sc855sl_read_reg(sc855sl->client, SC855SL_REG_TEST_PATTERN,
				SC855SL_REG_VALUE_08BIT, &val);
	if (pattern)
		val |= SC855SL_TEST_PATTERN_ENABLE;
	else
		val &= ~SC855SL_TEST_PATTERN_ENABLE;
	ret |= sc855sl_write_reg(sc855sl->client, SC855SL_REG_TEST_PATTERN,
				  SC855SL_REG_VALUE_08BIT, val);
	return ret;
}

static int sc855sl_g_frame_interval(struct v4l2_subdev *sd,
				     struct v4l2_subdev_frame_interval *fi)
{
	struct sc855sl *sc855sl = to_sc855sl(sd);
	const struct sc855sl_mode *mode = sc855sl->cur_mode;

	if (sc855sl->streaming)
		fi->interval = sc855sl->cur_fps;
	else
		fi->interval = mode->max_fps;

	return 0;
}

static const struct sc855sl_mode *sc855sl_find_mode(struct sc855sl *sc855sl,
						      int fps)
{
	const struct sc855sl_mode *mode = NULL;
	const struct sc855sl_mode *match = NULL;
	int cur_fps = 0;
	int i = 0;

	for (i = 0; i < sc855sl->cfg_num; i++) {
		mode = &supported_modes[i];
		if (mode->width == sc855sl->cur_mode->width &&
		    mode->height == sc855sl->cur_mode->height &&
		    mode->hdr_mode == sc855sl->cur_mode->hdr_mode &&
		    mode->bus_fmt == sc855sl->cur_mode->bus_fmt) {
			cur_fps = DIV_ROUND_CLOSEST(mode->max_fps.denominator,
						    mode->max_fps.numerator);
			if (cur_fps == fps) {
				match = mode;
				break;
			}
		}
	}
	return match;
}

static int sc855sl_s_frame_interval(struct v4l2_subdev *sd,
				     struct v4l2_subdev_frame_interval *fi)
{
	struct sc855sl *sc855sl = to_sc855sl(sd);
	const struct sc855sl_mode *mode = NULL;
	struct v4l2_fract *fract = &fi->interval;
	s64 h_blank, vblank_def;
	u64 pixel_rate = 0;
	int fps;

	if (sc855sl->streaming)
		return -EBUSY;

	if (fi->pad != 0)
		return -EINVAL;

	if (fract->numerator == 0) {
		v4l2_err(sd, "error param, check interval param\n");
		return -EINVAL;
	}
	fps = DIV_ROUND_CLOSEST(fract->denominator, fract->numerator);
	mode = sc855sl_find_mode(sc855sl, fps);
	if (mode == NULL) {
		v4l2_err(sd, "couldn't match fi\n");
		return -EINVAL;
	}

	sc855sl->cur_mode = mode;

	h_blank = mode->hts_def - mode->width;
	__v4l2_ctrl_modify_range(sc855sl->hblank, h_blank, h_blank, 1,
				 h_blank);
	vblank_def = mode->vts_def - mode->height;
	__v4l2_ctrl_modify_range(sc855sl->vblank, vblank_def,
				 SC855SL_VTS_MAX - mode->height, 1,
				 vblank_def);
	__v4l2_ctrl_s_ctrl(sc855sl->link_freq, mode->mipi_freq_idx);
	pixel_rate = (u32)link_freq_items[mode->mipi_freq_idx] / mode->bpp * 2 *
		     SC855SL_4LANES;
	__v4l2_ctrl_s_ctrl_int64(sc855sl->pixel_rate, pixel_rate);
	sc855sl->cur_fps = mode->max_fps;
	sc855sl->cur_vts = mode->vts_def;

	return 0;
}

static int sc855sl_g_mbus_config(struct v4l2_subdev *sd, unsigned int pad_id,
				  struct v4l2_mbus_config *config)
{
	u32 val = 1 << (SC855SL_4LANES - 1) |
		  V4L2_MBUS_CSI2_CHANNEL_0 |
		  V4L2_MBUS_CSI2_CONTINUOUS_CLOCK;

	config->type = V4L2_MBUS_CSI2_DPHY;
	config->flags = val;

	return 0;
}

static void sc855sl_get_module_inf(struct sc855sl *sc855sl,
				    struct rkmodule_inf *inf)
{
	memset(inf, 0, sizeof(*inf));
	strscpy(inf->base.sensor, SC855SL_NAME, sizeof(inf->base.sensor));
	strscpy(inf->base.module, sc855sl->module_name,
		sizeof(inf->base.module));
	strscpy(inf->base.lens, sc855sl->len_name, sizeof(inf->base.lens));
}

static int sc855sl_get_channel_info(struct sc855sl *sc855sl,
				     struct rkmodule_channel_info *ch_info)
{
	if (ch_info->index < PAD0 || ch_info->index >= PAD_MAX)
		return -EINVAL;
	ch_info->vc = sc855sl->cur_mode->vc[ch_info->index];
	ch_info->width = sc855sl->cur_mode->width;
	ch_info->height = sc855sl->cur_mode->height;
	ch_info->bus_fmt = sc855sl->cur_mode->bus_fmt;
	return 0;
}

static int sc855sl_get_selection(struct v4l2_subdev *sd,
				 struct v4l2_subdev_pad_config *cfg,
				 struct v4l2_subdev_selection *sel)
{
	struct sc855sl *sc855sl = to_sc855sl(sd);

	if (sel->target == V4L2_SEL_TGT_CROP_BOUNDS) {
		sel->r.left = 0;
		sel->r.width = sc855sl->cur_mode->width;
		sel->r.top = 0;
		sel->r.height = sc855sl->cur_mode->height;
		return 0;
	}
	return -EINVAL;
}

static long sc855sl_ioctl(struct v4l2_subdev *sd, unsigned int cmd, void *arg)
{
	struct sc855sl *sc855sl = to_sc855sl(sd);
	struct rkmodule_hdr_cfg *hdr_cfg;
	const struct sc855sl_mode *mode;
	struct rkmodule_channel_info *ch_info;
	long ret = 0;
	u64 pixel_rate = 0;
	u32 i, h, w, stream;
	int cur_best_fit = -1;
	int cur_best_fit_dist = -1;
	int cur_dist, cur_fps, dst_fps;

	switch (cmd) {
	case PREISP_CMD_SET_HDRAE_EXP:
		/*
		 * ret = sc855sl_set_hdrae(sc855sl, arg);
		 */
		if (sc855sl->cam_sw_info)
			memcpy(&sc855sl->cam_sw_info->hdr_ae,
			       (struct preisp_hdrae_exp_s *)(arg),
			       sizeof(struct preisp_hdrae_exp_s));
		break;

	case RKMODULE_SET_HDR_CFG:
		hdr_cfg = (struct rkmodule_hdr_cfg *)arg;
		mutex_lock(&sc855sl->mutex);
		if (hdr_cfg->hdr_mode == sc855sl->cur_mode->hdr_mode) {
			mutex_unlock(&sc855sl->mutex);
			return 0;
		}
		w = sc855sl->cur_mode->width;
		h = sc855sl->cur_mode->height;
		dst_fps = DIV_ROUND_CLOSEST(
			sc855sl->cur_mode->max_fps.denominator,
			sc855sl->cur_mode->max_fps.numerator);
		for (i = 0; i < sc855sl->cfg_num; i++) {
			if (w == supported_modes[i].width &&
			    h == supported_modes[i].height &&
			    supported_modes[i].hdr_mode == hdr_cfg->hdr_mode &&
			    supported_modes[i].bus_fmt ==
				    sc855sl->cur_mode->bus_fmt) {
				cur_fps = DIV_ROUND_CLOSEST(
					supported_modes[i].max_fps.denominator,
					supported_modes[i].max_fps.numerator);
				cur_dist = abs(cur_fps - dst_fps);
				if (cur_best_fit_dist == -1 ||
				    cur_dist < cur_best_fit_dist) {
					cur_best_fit_dist = cur_dist;
					cur_best_fit = i;
				} else if (cur_dist == cur_best_fit_dist) {
					cur_best_fit = i;
					break;
				}
			}
		}
		if (cur_best_fit == -1) {
			dev_err(&sc855sl->client->dev,
				"not find hdr mode:%d %dx%d config\n",
				hdr_cfg->hdr_mode, w, h);
			ret = -EINVAL;
		} else {
			sc855sl_change_mode(sc855sl,
					     &supported_modes[cur_best_fit]);
			mode = sc855sl->cur_mode;
			w = mode->hts_def - mode->width;
			h = mode->vts_def - mode->height;
			__v4l2_ctrl_modify_range(sc855sl->hblank, w, w, 1, w);
			__v4l2_ctrl_modify_range(
				sc855sl->vblank, h,
				SC855SL_VTS_MAX - mode->height, 1, h);
			__v4l2_ctrl_s_ctrl(sc855sl->link_freq,
					   mode->mipi_freq_idx);
			pixel_rate = (u32)link_freq_items[mode->mipi_freq_idx] /
				     mode->bpp * 2 * SC855SL_4LANES;
			__v4l2_ctrl_s_ctrl_int64(sc855sl->pixel_rate,
						 pixel_rate);
			sc855sl->cur_fps = mode->max_fps;
			sc855sl->cur_vts = mode->vts_def;
			dev_info(&sc855sl->client->dev, "sensor mode: %d\n",
				 mode->hdr_mode);
		}
		mutex_unlock(&sc855sl->mutex);
		break;
	case RKMODULE_GET_MODULE_INFO:
		sc855sl_get_module_inf(sc855sl, (struct rkmodule_inf *)arg);
		break;

	case RKMODULE_GET_HDR_CFG:
		hdr_cfg = (struct rkmodule_hdr_cfg *)arg;
		hdr_cfg->esp.mode = HDR_NORMAL_VC;
		hdr_cfg->hdr_mode = sc855sl->cur_mode->hdr_mode;
		break;

	case RKMODULE_SET_QUICK_STREAM:
		stream = *((u32 *)arg);
		dev_info(&sc855sl->client->dev, "stream: %d\n", stream);

		if (stream) {
			ret |= sc855sl_write_reg(sc855sl->client, 0x3019,
						  SC855SL_REG_VALUE_08BIT,
						  0xf0);
			ret |= sc855sl_write_reg(sc855sl->client, 0x3018,
						  SC855SL_REG_VALUE_08BIT,
						  0x7a);
			ret |= sc855sl_write_reg(sc855sl->client, 0x302c,
						  SC855SL_REG_VALUE_08BIT,
						  0x00);
			ret |= sc855sl_write_reg(sc855sl->client,
						  SC855SL_REG_CTRL_MODE,
						  SC855SL_REG_VALUE_08BIT,
						  SC855SL_MODE_STREAMING);
		} else {
			ret |= sc855sl_write_reg(sc855sl->client, 0x3018,
						  SC855SL_REG_VALUE_08BIT,
						  0x7f);
			ret |= sc855sl_write_reg(sc855sl->client, 0x3019,
						  SC855SL_REG_VALUE_08BIT,
						  0xff);
			ret |= sc855sl_write_reg(sc855sl->client,
						  SC855SL_REG_CTRL_MODE,
						  SC855SL_REG_VALUE_08BIT,
						  SC855SL_MODE_SW_STANDBY);
			ret |= sc855sl_write_reg(sc855sl->client, 0x302c,
						  SC855SL_REG_VALUE_08BIT,
						  0x0f);
		}
		break;
	case RKMODULE_GET_CHANNEL_INFO:
		ch_info = (struct rkmodule_channel_info *)arg;
		ret = sc855sl_get_channel_info(sc855sl, ch_info);
		break;
	default:
		ret = -ENOIOCTLCMD;
		break;
	}

	return ret;
}

#ifdef CONFIG_COMPAT
static long sc855sl_compat_ioctl32(struct v4l2_subdev *sd, unsigned int cmd,
				    unsigned long arg)
{
	void __user *up = compat_ptr(arg);
	struct rkmodule_inf *inf;
	struct rkmodule_hdr_cfg *hdr;
	struct preisp_hdrae_exp_s *hdrae;
	struct rkmodule_channel_info *ch_info;
	long ret;
	u32 stream;

	switch (cmd) {
	case RKMODULE_GET_MODULE_INFO:
		inf = kzalloc(sizeof(*inf), GFP_KERNEL);
		if (!inf) {
			ret = -ENOMEM;
			return ret;
		}

		ret = sc855sl_ioctl(sd, cmd, inf);
		if (!ret) {
			if (copy_to_user(up, inf, sizeof(*inf))) {
				kfree(inf);
				return -EFAULT;
			}
		}
		kfree(inf);
		break;
	case RKMODULE_GET_HDR_CFG:
		hdr = kzalloc(sizeof(*hdr), GFP_KERNEL);
		if (!hdr) {
			ret = -ENOMEM;
			return ret;
		}

		ret = sc855sl_ioctl(sd, cmd, hdr);
		if (!ret) {
			if (copy_to_user(up, hdr, sizeof(*hdr))) {
				kfree(hdr);
				return -EFAULT;
			}
		}
		kfree(hdr);
		break;
	case RKMODULE_SET_HDR_CFG:
		hdr = kzalloc(sizeof(*hdr), GFP_KERNEL);
		if (!hdr) {
			ret = -ENOMEM;
			return ret;
		}

		if (copy_from_user(hdr, up, sizeof(*hdr))) {
			kfree(hdr);
			return -EFAULT;
		}
		ret = sc855sl_ioctl(sd, cmd, hdr);
		kfree(hdr);
		break;
	case PREISP_CMD_SET_HDRAE_EXP:
		hdrae = kzalloc(sizeof(*hdrae), GFP_KERNEL);
		if (!hdrae) {
			ret = -ENOMEM;
			return ret;
		}

		if (copy_from_user(hdrae, up, sizeof(*hdrae))) {
			kfree(hdrae);
			return -EFAULT;
		}
		ret = sc855sl_ioctl(sd, cmd, hdrae);
		kfree(hdrae);
		break;
	case RKMODULE_SET_QUICK_STREAM:
		if (copy_from_user(&stream, up, sizeof(u32)))
			return -EFAULT;
		ret = sc855sl_ioctl(sd, cmd, &stream);
		break;
	case RKMODULE_GET_CHANNEL_INFO:
		ch_info = kzalloc(sizeof(*ch_info), GFP_KERNEL);
		if (!ch_info) {
			ret = -ENOMEM;
			return ret;
		}

		if (copy_from_user(ch_info, up, sizeof(*ch_info))) {
			kfree(ch_info);
			return -EFAULT;
		}

		ret = sc855sl_ioctl(sd, cmd, ch_info);
		if (!ret) {
			ret = copy_to_user(up, ch_info, sizeof(*ch_info));
			if (ret)
				ret = -EFAULT;
		}
		kfree(ch_info);
		break;

	default:
		ret = -ENOIOCTLCMD;
		break;
	}

	return ret;
}
#endif

static int __sc855sl_start_stream(struct sc855sl *sc855sl)
{
	int ret;

	dev_info(&sc855sl->client->dev, "%dx%d@%d, mode %d, vts 0x%x\n",
		 sc855sl->cur_mode->width, sc855sl->cur_mode->height,
		 sc855sl->cur_fps.denominator / sc855sl->cur_fps.numerator,
		 sc855sl->cur_mode->hdr_mode, sc855sl->cur_vts);

	if (!sc855sl->is_thunderboot) {
		ret = sc855sl_write_array(sc855sl->client,
					   sc855sl->cur_mode->reg_list);
		if (ret)
			return ret;

		ret = __v4l2_ctrl_handler_setup(&sc855sl->ctrl_handler);
		if (ret)
			return ret;
		/* In case these controls are set before streaming */
		if (sc855sl->has_init_exp &&
		    sc855sl->cur_mode->hdr_mode != NO_HDR) {
			ret = sc855sl_ioctl(&sc855sl->subdev,
					     PREISP_CMD_SET_HDRAE_EXP,
					     &sc855sl->init_hdrae_exp);
			if (ret) {
				dev_err(&sc855sl->client->dev,
					"init exp fail in hdr mode\n");
				return ret;
			}
		}
	}
	return sc855sl_write_reg(sc855sl->client, SC855SL_REG_CTRL_MODE,
				  SC855SL_REG_VALUE_08BIT,
				  SC855SL_MODE_STREAMING);
}

static int __sc855sl_stop_stream(struct sc855sl *sc855sl)
{
	sc855sl->has_init_exp = false;
	if (sc855sl->is_tb_ref_held) {
		sc855sl->is_tb_ref_held = false;
		pm_runtime_put(&sc855sl->client->dev);
	}
	if (sc855sl->is_thunderboot)
		sc855sl->is_first_streamoff = true;
	return sc855sl_write_reg(sc855sl->client, SC855SL_REG_CTRL_MODE,
				  SC855SL_REG_VALUE_08BIT,
				  SC855SL_MODE_SW_STANDBY);
}

static int __sc855sl_power_on(struct sc855sl *sc855sl);
static int sc855sl_s_stream(struct v4l2_subdev *sd, int on)
{
	struct sc855sl *sc855sl = to_sc855sl(sd);
	struct i2c_client *client = sc855sl->client;
	int ret = 0;

	dev_info(&sc855sl->client->dev,
		 "s_stream: %d. %dx%d, hdr: %d, bpp: %d\n", on,
		 sc855sl->cur_mode->width, sc855sl->cur_mode->height,
		 sc855sl->cur_mode->hdr_mode, sc855sl->cur_mode->bpp);

	mutex_lock(&sc855sl->mutex);
	on = !!on;
	if (on == sc855sl->streaming)
		goto unlock_and_return;

	if (on) {
		if (sc855sl->is_thunderboot &&
		    rkisp_tb_get_state() == RKISP_TB_NG) {
			sc855sl->is_thunderboot = false;
			ret = __sc855sl_power_on(sc855sl);
			if (ret) {
				sc855sl->is_thunderboot = true;
				goto unlock_and_return;
			}
			sc855sl->is_thunderboot_ng = true;
		}
		ret = pm_runtime_get_sync(&client->dev);
		if (ret < 0) {
			pm_runtime_put_noidle(&client->dev);
			if (sc855sl->is_thunderboot_ng) {
				sc855sl->is_thunderboot_ng = false;
				sc855sl->is_thunderboot = true;
				clk_disable_unprepare(sc855sl->xvclk);
				if (!IS_ERR(sc855sl->pwdn_gpio))
					gpiod_set_value_cansleep(sc855sl->pwdn_gpio, 0);
				if (!IS_ERR(sc855sl->reset_gpio))
					gpiod_set_value_cansleep(sc855sl->reset_gpio, 0);
				if (!IS_ERR_OR_NULL(sc855sl->pins_sleep))
					pinctrl_select_state(sc855sl->pinctrl,
							     sc855sl->pins_sleep);
				if (sc855sl->is_regulators_enabled) {
					regulator_bulk_disable(SC855SL_NUM_SUPPLIES,
							       sc855sl->supplies);
					sc855sl->is_regulators_enabled = false;
				}
			}
			goto unlock_and_return;
		}
		ret = __sc855sl_start_stream(sc855sl);
		if (ret) {
			v4l2_err(sd, "start stream failed while write regs\n");
			pm_runtime_put(&client->dev);
			goto unlock_and_return;
		}
	} else {
		__sc855sl_stop_stream(sc855sl);
		pm_runtime_put(&client->dev);
	}

	sc855sl->streaming = on;

unlock_and_return:
	mutex_unlock(&sc855sl->mutex);
	return ret;
}

static int sc855sl_s_power(struct v4l2_subdev *sd, int on)
{
	struct sc855sl *sc855sl = to_sc855sl(sd);
	struct i2c_client *client = sc855sl->client;
	int ret = 0;

	mutex_lock(&sc855sl->mutex);

	/* If the power state is not modified - no work to do. */
	if (sc855sl->power_on == !!on)
		goto unlock_and_return;

	if (on) {
		ret = pm_runtime_get_sync(&client->dev);
		if (ret < 0) {
			pm_runtime_put_noidle(&client->dev);
			goto unlock_and_return;
		}
		if (!sc855sl->is_thunderboot) {
			ret |= sc855sl_write_reg(sc855sl->client,
						  SC855SL_SOFTWARE_RESET_REG,
						  SC855SL_REG_VALUE_08BIT,
						  0x01);
			if (ret) {
				v4l2_err(sd, "could not set init registers\n");
				pm_runtime_put_noidle(&client->dev);
				goto unlock_and_return;
			}
			udelay(100);
		}

		sc855sl->power_on = true;
	} else {
		pm_runtime_put(&client->dev);
		sc855sl->power_on = false;
	}

unlock_and_return:
	mutex_unlock(&sc855sl->mutex);

	return ret;
}

static int __sc855sl_power_on(struct sc855sl *sc855sl)
{
	int ret;
	struct device *dev = &sc855sl->client->dev;

	if (!IS_ERR_OR_NULL(sc855sl->pins_default)) {
		ret = pinctrl_select_state(sc855sl->pinctrl,
					   sc855sl->pins_default);
		if (ret < 0)
			dev_err(dev, "could not set pins\n");
	}
	ret = clk_set_rate(sc855sl->xvclk, sc855sl->cur_mode->xvclk_freq);
	if (ret < 0)
		dev_warn(dev, "Failed to set xvclk rate 24MHz\n");
	if (clk_get_rate(sc855sl->xvclk) != sc855sl->cur_mode->xvclk_freq)
		dev_warn(dev, "xvclk mismatched\n");
	ret = clk_prepare_enable(sc855sl->xvclk);
	if (ret < 0) {
		dev_err(dev, "Failed to enable xvclk\n");
		goto err_clk;
	}

	cam_sw_regulator_bulk_init(sc855sl->cam_sw_info, SC855SL_NUM_SUPPLIES,
				   sc855sl->supplies);

	if (sc855sl->is_thunderboot)
		return 0;

	if (!IS_ERR(sc855sl->pwdn_gpio))
		gpiod_set_value_cansleep(sc855sl->pwdn_gpio, 1);

	usleep_range(4000, 6000);
	if (!IS_ERR(sc855sl->reset_gpio))
		gpiod_set_value_cansleep(sc855sl->reset_gpio, 1);

	usleep_range(4000, 6000);

	ret = regulator_bulk_enable(SC855SL_NUM_SUPPLIES, sc855sl->supplies);
	if (ret < 0) {
		dev_err(dev, "Failed to enable regulators\n");
		goto disable_clk;
	}
	sc855sl->is_regulators_enabled = true;

	if (!IS_ERR(sc855sl->reset_gpio))
		gpiod_set_value_cansleep(sc855sl->reset_gpio, 0);

	usleep_range(4000, 6000);

	if (!IS_ERR(sc855sl->pwdn_gpio))
		gpiod_set_value_cansleep(sc855sl->pwdn_gpio, 1);
	return 0;
err_clk:
	if (!IS_ERR(sc855sl->reset_gpio))
		gpiod_direction_output(sc855sl->reset_gpio, 0);
disable_clk:
	clk_disable_unprepare(sc855sl->xvclk);

	return ret;
}

static void __sc855sl_power_off(struct sc855sl *sc855sl)
{
	int ret;
	struct device *dev = &sc855sl->client->dev;

	clk_disable_unprepare(sc855sl->xvclk);
	if (sc855sl->is_thunderboot_ng) {
		sc855sl->is_thunderboot_ng = false;
		/* Extra clk from NG manual power_on; regulator pairs below. */
		clk_disable_unprepare(sc855sl->xvclk);
	}
	if (sc855sl->is_thunderboot) {
		if (sc855sl->is_first_streamoff) {
			sc855sl->is_thunderboot = false;
			sc855sl->is_first_streamoff = false;
		} else {
			return;
		}
	}

	if (!IS_ERR(sc855sl->pwdn_gpio))
		gpiod_set_value_cansleep(sc855sl->pwdn_gpio, 0);
	if (!IS_ERR(sc855sl->reset_gpio))
		gpiod_set_value_cansleep(sc855sl->reset_gpio, 0);
	if (!IS_ERR_OR_NULL(sc855sl->pins_sleep)) {
		ret = pinctrl_select_state(sc855sl->pinctrl,
					   sc855sl->pins_sleep);
		if (ret < 0)
			dev_dbg(dev, "could not set pins\n");
	}
	if (sc855sl->is_regulators_enabled) {
		regulator_bulk_disable(SC855SL_NUM_SUPPLIES, sc855sl->supplies);
		sc855sl->is_regulators_enabled = false;
	}
}

#if IS_REACHABLE(CONFIG_VIDEO_CAM_SLEEP_WAKEUP)
static int sc855sl_resume(struct device *dev)
{
	int ret;
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc855sl *sc855sl = to_sc855sl(sd);

	if (sc855sl->standby_hw) {
		dev_info(dev, "resume standby!");
		return 0;
	}

	cam_sw_prepare_wakeup(sc855sl->cam_sw_info, dev);

	usleep_range(4000, 5000);
	cam_sw_write_array(sc855sl->cam_sw_info);

	if (__v4l2_ctrl_handler_setup(&sc855sl->ctrl_handler))
		dev_err(dev, "__v4l2_ctrl_handler_setup fail!");

	if (sc855sl->has_init_exp &&
	    sc855sl->cur_mode->hdr_mode != NO_HDR) { // hdr mode
		ret = sc855sl_ioctl(&sc855sl->subdev,
				     PREISP_CMD_SET_HDRAE_EXP,
				     &sc855sl->cam_sw_info->hdr_ae);
		if (ret) {
			dev_err(&sc855sl->client->dev,
				"set exp fail in hdr mode\n");
			return ret;
		}
	}
	return 0;
}

static int sc855sl_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc855sl *sc855sl = to_sc855sl(sd);

	if (sc855sl->standby_hw) {
		dev_info(dev, "suspend standby!");
		return 0;
	}

	cam_sw_write_array_cb_init(sc855sl->cam_sw_info, client,
				   (void *)sc855sl->cur_mode->reg_list,
				   sc855sl_write_array_wrapper);
	cam_sw_prepare_sleep(sc855sl->cam_sw_info);

	return 0;
}
#else
#define sc855sl_resume NULL
#define sc855sl_suspend NULL
#endif

static int sc855sl_runtime_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc855sl *sc855sl = to_sc855sl(sd);

	return __sc855sl_power_on(sc855sl);
}

static int sc855sl_runtime_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc855sl *sc855sl = to_sc855sl(sd);

	__sc855sl_power_off(sc855sl);

	return 0;
}

#ifdef CONFIG_VIDEO_V4L2_SUBDEV_API
static int sc855sl_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	struct sc855sl *sc855sl = to_sc855sl(sd);
	struct v4l2_mbus_framefmt *try_fmt =
		v4l2_subdev_get_try_format(sd, fh->pad, 0);
	const struct sc855sl_mode *def_mode = &supported_modes[0];

	mutex_lock(&sc855sl->mutex);
	/* Initialize try_fmt */
	try_fmt->width = def_mode->width;
	try_fmt->height = def_mode->height;
	try_fmt->code = def_mode->bus_fmt;
	try_fmt->field = V4L2_FIELD_NONE;

	mutex_unlock(&sc855sl->mutex);
	/* No crop or compose */

	return 0;
}
#endif

static int
sc855sl_enum_frame_interval(struct v4l2_subdev *sd,
			     struct v4l2_subdev_pad_config *cfg,
			     struct v4l2_subdev_frame_interval_enum *fie)
{
	struct sc855sl *sc855sl = to_sc855sl(sd);

	if (fie->index >= sc855sl->cfg_num)
		return -EINVAL;

	fie->code = supported_modes[fie->index].bus_fmt;
	fie->width = supported_modes[fie->index].width;
	fie->height = supported_modes[fie->index].height;
	fie->interval = supported_modes[fie->index].max_fps;
	fie->reserved[0] = supported_modes[fie->index].hdr_mode;
	return 0;
}

static const struct dev_pm_ops sc855sl_pm_ops = { SET_RUNTIME_PM_OPS(
	sc855sl_runtime_suspend, sc855sl_runtime_resume,
	NULL) SET_LATE_SYSTEM_SLEEP_PM_OPS(sc855sl_suspend, sc855sl_resume) };

#ifdef CONFIG_VIDEO_V4L2_SUBDEV_API
static const struct v4l2_subdev_internal_ops sc855sl_internal_ops = {
	.open = sc855sl_open,
};
#endif

static const struct v4l2_subdev_core_ops sc855sl_core_ops = {
	.s_power = sc855sl_s_power,
	.ioctl = sc855sl_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = sc855sl_compat_ioctl32,
#endif
};

static const struct v4l2_subdev_video_ops sc855sl_video_ops = {
	.s_stream = sc855sl_s_stream,
	.g_frame_interval = sc855sl_g_frame_interval,
	.s_frame_interval = sc855sl_s_frame_interval,
};

static const struct v4l2_subdev_pad_ops sc855sl_pad_ops = {
	.enum_mbus_code = sc855sl_enum_mbus_code,
	.enum_frame_size = sc855sl_enum_frame_sizes,
	.enum_frame_interval = sc855sl_enum_frame_interval,
	.get_fmt = sc855sl_get_fmt,
	.set_fmt = sc855sl_set_fmt,
	.get_mbus_config = sc855sl_g_mbus_config,
	.get_selection = sc855sl_get_selection,
};

static const struct v4l2_subdev_ops sc855sl_subdev_ops = {
	.core = &sc855sl_core_ops,
	.video = &sc855sl_video_ops,
	.pad = &sc855sl_pad_ops,
};

static void sc855sl_modify_fps_info(struct sc855sl *sc855sl)
{
	const struct sc855sl_mode *mode = sc855sl->cur_mode;
	u64 new_denominator = (u64)mode->max_fps.denominator * mode->vts_def;

	/* fps = denominator / numerator; larger VTS -> lower fps */
	sc855sl->cur_fps.denominator = div_u64(new_denominator, sc855sl->cur_vts);
}

static int sc855sl_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sc855sl *sc855sl =
		container_of(ctrl->handler, struct sc855sl, ctrl_handler);
	struct i2c_client *client = sc855sl->client;
	s64 max;
	int ret = 0;
	int pm_ret;
	u32 val;

	/* Propagate change of current control to all related controls */
	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		/* Update max exposure while meeting expected vblanking */
		max = sc855sl->cur_mode->height + ctrl->val - 8;
		__v4l2_ctrl_modify_range(sc855sl->exposure,
					 sc855sl->exposure->minimum, max,
					 sc855sl->exposure->step,
					 sc855sl->exposure->default_value);
		break;
	}

	if (sc855sl->standby_hw && sc855sl->is_standby) {
		dev_dbg(&client->dev, "%s: is_standby=true, will return\n",
			__func__);
		return 0;
	}

	pm_ret = pm_runtime_get_if_in_use(&client->dev);
	if (pm_ret <= 0)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		if (sc855sl->cur_mode->hdr_mode != NO_HDR)
			goto out_ctrl;
		/* Set exposure: 20-bit value split across 4 registers */
		ret = sc855sl_write_reg(sc855sl->client, SC855SL_REG_EXP_0,
					 SC855SL_REG_VALUE_08BIT,
					 SC855SL_FETCH_EXP_0(ctrl->val));
		ret |= sc855sl_write_reg(sc855sl->client, SC855SL_REG_EXP_1,
					  SC855SL_REG_VALUE_08BIT,
					  SC855SL_FETCH_EXP_1(ctrl->val));
		ret |= sc855sl_write_reg(sc855sl->client, SC855SL_REG_EXP_2,
					  SC855SL_REG_VALUE_08BIT,
					  SC855SL_FETCH_EXP_2(ctrl->val));
		ret |= sc855sl_write_reg(sc855sl->client, SC855SL_REG_EXP_3,
					  SC855SL_REG_VALUE_08BIT,
					  SC855SL_FETCH_EXP_3(ctrl->val));

		dev_dbg(&client->dev, "set exposure 0x%x\n", ctrl->val);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		if (sc855sl->cur_mode->hdr_mode != NO_HDR)
			goto out_ctrl;
		/* Set analogue gain: 16-bit value split across 2 registers */
		ret = sc855sl_write_reg(sc855sl->client, SC855SL_REG_AGAIN_H,
					 SC855SL_REG_VALUE_08BIT,
					 SC855SL_FETCH_AGAIN_H(ctrl->val));
		ret |= sc855sl_write_reg(sc855sl->client,
					  SC855SL_REG_AGAIN_L,
					  SC855SL_REG_VALUE_08BIT,
					  SC855SL_FETCH_AGAIN_L(ctrl->val));

		dev_dbg(&client->dev, "set analogue gain 0x%x\n", ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		/* Set VTS: 20-bit value split across 3 registers */
		val = ctrl->val + sc855sl->cur_mode->height;
		/* High 6 bits [21:16] */
		ret = sc855sl_write_reg(sc855sl->client, SC855SL_REG_VTS_H,
					 SC855SL_REG_VALUE_08BIT,
					 SC855SL_FETCH_VTS_H(val));
		/* Middle 8 bits [15:8] */
		ret |= sc855sl_write_reg(sc855sl->client, SC855SL_REG_VTS_M,
					  SC855SL_REG_VALUE_08BIT,
					  SC855SL_FETCH_VTS_M(val));
		/* Low 8 bits [7:0] */
		ret |= sc855sl_write_reg(sc855sl->client, SC855SL_REG_VTS_L,
					  SC855SL_REG_VALUE_08BIT,
					  SC855SL_FETCH_VTS_L(val));
		if (!ret)
			sc855sl->cur_vts = val;
		sc855sl_modify_fps_info(sc855sl);
		dev_dbg(&client->dev, "set vblank 0x%x, vts 0x%x\n", ctrl->val,
			val);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = sc855sl_enable_test_pattern(sc855sl, ctrl->val);
		break;
	case V4L2_CID_HFLIP:
		ret = sc855sl_read_reg(sc855sl->client, SC855SL_FLIP_REG,
					SC855SL_REG_VALUE_08BIT, &val);
		if (ret)
			break;
		if (ctrl->val)
			val |= SC855SL_MIRROR_MASK;
		else
			val &= ~SC855SL_MIRROR_MASK;
		ret |= sc855sl_write_reg(sc855sl->client, SC855SL_FLIP_REG,
					  SC855SL_REG_VALUE_08BIT, val);
		break;
	case V4L2_CID_VFLIP:
		ret = sc855sl_read_reg(sc855sl->client, SC855SL_FLIP_REG,
					SC855SL_REG_VALUE_08BIT, &val);
		if (ret)
			break;
		if (ctrl->val)
			val |= SC855SL_FLIP_MASK;
		else
			val &= ~SC855SL_FLIP_MASK;
		ret |= sc855sl_write_reg(sc855sl->client, SC855SL_FLIP_REG,
					  SC855SL_REG_VALUE_08BIT, val);
		break;
	default:
		dev_warn(&client->dev, "%s Unhandled id:0x%x, val:0x%x\n",
			 __func__, ctrl->id, ctrl->val);
		break;
	}

out_ctrl:
	if (pm_ret > 0)
		pm_runtime_put(&client->dev);

	return ret;
}

static const struct v4l2_ctrl_ops sc855sl_ctrl_ops = {
	.s_ctrl = sc855sl_set_ctrl,
};

static int sc855sl_initialize_controls(struct sc855sl *sc855sl)
{
	const struct sc855sl_mode *mode;
	struct v4l2_ctrl_handler *handler;
	s64 exposure_max, vblank_def;
	u64 pixel_rate = 0;
	u32 h_blank;
	int ret;

	handler = &sc855sl->ctrl_handler;
	mode = sc855sl->cur_mode;
	ret = v4l2_ctrl_handler_init(handler, 9);
	if (ret)
		return ret;
	handler->lock = &sc855sl->mutex;

	sc855sl->link_freq = v4l2_ctrl_new_int_menu(
		handler, NULL, V4L2_CID_LINK_FREQ, 0, 0, link_freq_items);
	if (handler->error) {
		ret = handler->error;
		dev_err(&sc855sl->client->dev, "Failed to init controls(%d)\n",
			ret);
		goto err_free_handler;
	}
	v4l2_ctrl_s_ctrl(sc855sl->link_freq, mode->mipi_freq_idx);

	/* pixel rate = link frequency * 2 * lanes / BITS_PER_SAMPLE */
	pixel_rate = (u32)link_freq_items[mode->mipi_freq_idx] / mode->bpp * 2 *
		     SC855SL_4LANES;
	sc855sl->pixel_rate =
		v4l2_ctrl_new_std(handler, NULL, V4L2_CID_PIXEL_RATE, 0,
				  SC855SL_MAX_PIXEL_RATE, 1, pixel_rate);

	h_blank = mode->hts_def - mode->width;
	sc855sl->hblank = v4l2_ctrl_new_std(handler, NULL, V4L2_CID_HBLANK,
					     h_blank, h_blank, 1, h_blank);
	if (sc855sl->hblank)
		sc855sl->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank_def = mode->vts_def - mode->height;
	sc855sl->vblank = v4l2_ctrl_new_std(handler, &sc855sl_ctrl_ops,
					     V4L2_CID_VBLANK, vblank_def,
					     SC855SL_VTS_MAX - mode->height, 1,
					     vblank_def);

	exposure_max = mode->vts_def - 8; /*vts_def  0x08ca=2250*/
	sc855sl->exposure = v4l2_ctrl_new_std(
		handler, &sc855sl_ctrl_ops, V4L2_CID_EXPOSURE,
		SC855SL_EXPOSURE_MIN, exposure_max, SC855SL_EXPOSURE_STEP,
		mode->exp_def); /*exp_def 0x08c0=2240*/

	sc855sl->anal_a_gain = v4l2_ctrl_new_std(
		handler, &sc855sl_ctrl_ops, V4L2_CID_ANALOGUE_GAIN,
		SC855SL_GAIN_MIN, SC855SL_GAIN_MAX, SC855SL_GAIN_STEP,
		SC855SL_GAIN_DEFAULT);

	sc855sl->test_pattern = v4l2_ctrl_new_std_menu_items(
		handler, &sc855sl_ctrl_ops, V4L2_CID_TEST_PATTERN,
		ARRAY_SIZE(sc855sl_test_pattern_menu) - 1, 0, 0,
		sc855sl_test_pattern_menu);

	v4l2_ctrl_new_std(handler, &sc855sl_ctrl_ops, V4L2_CID_HFLIP, 0, 1, 1,
			  0);
	v4l2_ctrl_new_std(handler, &sc855sl_ctrl_ops, V4L2_CID_VFLIP, 0, 1, 1,
			  0);

	if (handler->error) {
		ret = handler->error;
		dev_err(&sc855sl->client->dev, "Failed to init controls(%d)\n",
			ret);
		goto err_free_handler;
	}

	sc855sl->subdev.ctrl_handler = handler;
	sc855sl->has_init_exp = false;
	sc855sl->is_standby = false;
	sc855sl->cur_fps = mode->max_fps;
	sc855sl->cur_vts = mode->vts_def;

	return 0;

err_free_handler:
	v4l2_ctrl_handler_free(handler);

	return ret;
}

static int sc855sl_check_sensor_id(struct sc855sl *sc855sl,
				    struct i2c_client *client)
{
	struct device *dev = &sc855sl->client->dev;
	u32 id = 0;
	int ret;

	if (sc855sl->is_thunderboot) {
		dev_info(dev,
			 "Enable thunderboot mode, skip sensor id check\n");
		return 0;
	}
	ret = sc855sl_read_reg(client, SC855SL_REG_CHIP_ID,
				SC855SL_REG_VALUE_16BIT, &id);
	if (ret || id != CHIP_ID) {
		dev_err(dev, "Unexpected sensor id(%06x), ret(%d)\n", id, ret);
		return -ENODEV;
	}

	dev_info(dev, "Detected sc855sl id(%06x)\n", CHIP_ID);

	return 0;
}

static int sc855sl_configure_regulators(struct sc855sl *sc855sl)
{
	unsigned int i;

	for (i = 0; i < SC855SL_NUM_SUPPLIES; i++)
		sc855sl->supplies[i].supply = sc855sl_supply_names[i];

	return devm_regulator_bulk_get(&sc855sl->client->dev,
				       SC855SL_NUM_SUPPLIES,
				       sc855sl->supplies);
}

static int sc855sl_probe(struct i2c_client *client,
			 const struct i2c_device_id *id)
{
	struct device *dev = &client->dev;
	struct device_node *node = dev->of_node;
	struct sc855sl *sc855sl;
	struct v4l2_subdev *sd;
	char facing[2];
	int ret;
	u32 i, hdr_mode = 0;

	dev_info(dev, "driver version: %02x.%02x.%02x\n", DRIVER_VERSION >> 16,
		 (DRIVER_VERSION & 0xff00) >> 8, DRIVER_VERSION & 0x00ff);

	sc855sl = devm_kzalloc(dev, sizeof(*sc855sl), GFP_KERNEL);
	if (!sc855sl)
		return -ENOMEM;

	ret = of_property_read_u32(node, RKMODULE_CAMERA_MODULE_INDEX,
				   &sc855sl->module_index);
	ret |= of_property_read_string(node, RKMODULE_CAMERA_MODULE_FACING,
				       &sc855sl->module_facing);
	ret |= of_property_read_string(node, RKMODULE_CAMERA_MODULE_NAME,
				       &sc855sl->module_name);
	ret |= of_property_read_string(node, RKMODULE_CAMERA_LENS_NAME,
				       &sc855sl->len_name);
	if (ret) {
		dev_err(dev, "could not get module information!\n");
		return -EINVAL;
	}

	/* Compatible with non-standby mode if this attribute is not configured in dts*/
	of_property_read_u32(node, RKMODULE_CAMERA_STANDBY_HW,
			     &sc855sl->standby_hw);

	ret = of_property_read_u32(node, OF_CAMERA_HDR_MODE, &hdr_mode);
	if (ret) {
		hdr_mode = NO_HDR;
		dev_warn(dev, " Get hdr mode failed! no hdr default\n");
	}

	sc855sl->is_thunderboot =
		IS_ENABLED(CONFIG_VIDEO_ROCKCHIP_THUNDER_BOOT_ISP);
	sc855sl->client = client;
	sc855sl->cfg_num = ARRAY_SIZE(supported_modes);
	for (i = 0; i < sc855sl->cfg_num; i++) {
		if (hdr_mode == supported_modes[i].hdr_mode) {
			sc855sl->cur_mode = &supported_modes[i];
			break;
		}
	}
	if (!sc855sl->cur_mode) {
		dev_err(dev, "failed to find mode for hdr_mode %d\n", hdr_mode);
		return -EINVAL;
	}

	sc855sl->xvclk = devm_clk_get(dev, "xvclk");
	if (IS_ERR(sc855sl->xvclk)) {
		dev_err(dev, "Failed to get xvclk\n");
		return -EINVAL;
	}

	sc855sl->reset_gpio = devm_gpiod_get(
		dev, "reset",
		sc855sl->is_thunderboot ? GPIOD_ASIS : GPIOD_OUT_LOW);
	if (IS_ERR(sc855sl->reset_gpio))
		dev_warn(dev, "Failed to get reset-gpios\n");

	sc855sl->pwdn_gpio = devm_gpiod_get(
		dev, "pwdn",
		sc855sl->is_thunderboot ? GPIOD_ASIS : GPIOD_OUT_LOW);
	if (IS_ERR(sc855sl->pwdn_gpio))
		dev_warn(dev, "Failed to get pwdn_gpio\n");

	sc855sl->pinctrl = devm_pinctrl_get(dev);
	if (!IS_ERR(sc855sl->pinctrl)) {
		sc855sl->pins_default = pinctrl_lookup_state(
			sc855sl->pinctrl, OF_CAMERA_PINCTRL_STATE_DEFAULT);
		if (IS_ERR(sc855sl->pins_default))
			dev_info(dev, "could not get default pinstate\n");

		sc855sl->pins_sleep = pinctrl_lookup_state(
			sc855sl->pinctrl, OF_CAMERA_PINCTRL_STATE_SLEEP);
		if (IS_ERR(sc855sl->pins_sleep))
			dev_info(dev, "could not get sleep pinstate\n");
	} else {
		dev_info(dev, "no pinctrl\n");
	}

	ret = sc855sl_configure_regulators(sc855sl);
	if (ret) {
		dev_err(dev, "Failed to get power regulators\n");
		return ret;
	}

	mutex_init(&sc855sl->mutex);

	sd = &sc855sl->subdev;
	v4l2_i2c_subdev_init(sd, client, &sc855sl_subdev_ops);
	ret = sc855sl_initialize_controls(sc855sl);
	if (ret)
		goto err_destroy_mutex;

	ret = __sc855sl_power_on(sc855sl);
	if (ret)
		goto err_free_handler;

	ret = sc855sl_check_sensor_id(sc855sl, client);
	if (ret)
		goto err_power_off;
#ifdef CONFIG_VIDEO_V4L2_SUBDEV_API
	sd->internal_ops = &sc855sl_internal_ops;
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS;
#endif
#if defined(CONFIG_MEDIA_CONTROLLER)
	sc855sl->pad.flags = MEDIA_PAD_FL_SOURCE;
	sd->entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ret = media_entity_pads_init(&sd->entity, 1, &sc855sl->pad);
	if (ret < 0)
		goto err_power_off;
#endif
	if (!sc855sl->cam_sw_info) {
		sc855sl->cam_sw_info = cam_sw_init();
		cam_sw_clk_init(sc855sl->cam_sw_info, sc855sl->xvclk,
				sc855sl->cur_mode->xvclk_freq);
		cam_sw_reset_pin_init(sc855sl->cam_sw_info,
				      sc855sl->reset_gpio, 0);
		cam_sw_pwdn_pin_init(sc855sl->cam_sw_info, sc855sl->pwdn_gpio,
				     1);
	}

	memset(facing, 0, sizeof(facing));
	if (strcmp(sc855sl->module_facing, "back") == 0)
		facing[0] = 'b';
	else
		facing[0] = 'f';
	snprintf(sd->name, sizeof(sd->name), "m%02d_%s_%s %s",
		 sc855sl->module_index, facing, SC855SL_NAME,
		 dev_name(sd->dev));

	ret = v4l2_async_register_subdev_sensor_common(sd);
	if (ret) {
		dev_err(dev, "v4l2 async register subdev failed\n");
		goto err_clean_entity;
	}

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	if (sc855sl->is_thunderboot) {
		ret = pm_runtime_get_sync(dev);
		if (ret < 0) {
			pm_runtime_put_noidle(dev);
			dev_err(dev, "pm_runtime_get_sync failed(%d)\n", ret);
			goto err_pm;
		}
		sc855sl->is_tb_ref_held = true;
	} else {
		pm_runtime_idle(dev);
	}

	return 0;

err_pm:
	v4l2_async_unregister_subdev(sd);
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
err_clean_entity:
#if defined(CONFIG_MEDIA_CONTROLLER)
	media_entity_cleanup(&sd->entity);
#endif
err_power_off:
	__sc855sl_power_off(sc855sl);
err_free_handler:
	v4l2_ctrl_handler_free(&sc855sl->ctrl_handler);
err_destroy_mutex:
	mutex_destroy(&sc855sl->mutex);

	return ret;
}

static int sc855sl_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc855sl *sc855sl = to_sc855sl(sd);

	v4l2_async_unregister_subdev(sd);
#if defined(CONFIG_MEDIA_CONTROLLER)
	media_entity_cleanup(&sd->entity);
#endif
	v4l2_ctrl_handler_free(&sc855sl->ctrl_handler);
	mutex_destroy(&sc855sl->mutex);

	cam_sw_deinit(sc855sl->cam_sw_info);

	if (sc855sl->is_tb_ref_held) {
		sc855sl->is_tb_ref_held = false;
		sc855sl->is_thunderboot = false;
		/* Allow __sc855sl_power_off() to run the full teardown. */
		pm_runtime_put_sync(&client->dev);
	}
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		__sc855sl_power_off(sc855sl);
	pm_runtime_set_suspended(&client->dev);

	return 0;
}

#if IS_ENABLED(CONFIG_OF)
static const struct of_device_id sc855sl_of_match[] = {
	{ .compatible = "smartsens,sc855sl" },
	{},
};
MODULE_DEVICE_TABLE(of, sc855sl_of_match);
#endif

static const struct i2c_device_id sc855sl_match_id[] = {
	{ "smartsens,sc855sl", 0 },
	{},
};

static struct i2c_driver sc855sl_i2c_driver = {
	.driver = {
		.name = SC855SL_NAME,
		.pm = &sc855sl_pm_ops,
		.of_match_table = of_match_ptr(sc855sl_of_match),
	},
	.probe		= sc855sl_probe,
	.remove		= sc855sl_remove,
	.id_table	= sc855sl_match_id,
};

static int __init sensor_mod_init(void)
{
	return i2c_add_driver(&sc855sl_i2c_driver);
}

static void __exit sensor_mod_exit(void)
{
	i2c_del_driver(&sc855sl_i2c_driver);
}

device_initcall_sync(sensor_mod_init);
module_exit(sensor_mod_exit);

MODULE_DESCRIPTION("smartsens,sc855sl sensor driver");
MODULE_LICENSE("GPL");
