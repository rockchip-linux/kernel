// SPDX-License-Identifier: GPL-2.0
/*
 * GC4053 driver
 *
 * Copyright (C) 2026 Rockchip Electronics Co., Ltd.
 *
 * V0.0X01.0X01 add poweron function.
 * V0.0X01.0X02 fix mclk issue when probe multiple camera.
 * V0.0X01.0X03 fix gain range.
 * V0.0X01.0X04 add enum_frame_interval function.
 * V0.0X01.0X05 support enum sensor fmt
 * V0.0X01.0X06 support mirror and flip
 * V0.0X01.0X07 add quick stream on/off
 * V0.0X01.0X08 add support thunder boot
 * V0.0X01.0X09 modify default mode to 15fps_27M
 * V0.0X01.0X0A fix review issues: quick stream state, locking,
 *               sensor id check, timing docs, style cleanups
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
#include <linux/slab.h>
#include <linux/version.h>
#include <linux/rk-camera-module.h>
#include <linux/rk-preisp.h>
#include <media/media-entity.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-subdev.h>
#include <linux/pinctrl/consumer.h>
#include "../platform/rockchip/isp/rkisp_tb_helper.h"
#include "cam-tb-setup.h"

#define DRIVER_VERSION			KERNEL_VERSION(0, 0x01, 0x0A)

#define GC4053_LANES			2
#define GC4053_BITS_PER_SAMPLE		10
#define GC4053_LINK_FREQ_LINEAR		486000000   //2560*1440
#define GC4053_LINK_FREQ_243M		243000000   //1280*720@60fps

#define GC4053_PIXEL_RATE_LINEAR	(GC4053_LINK_FREQ_LINEAR * 2 / 10 * 2)

#define GC4053_XVCLK_FREQ		27000000

#define CHIP_ID				0x4053
#define GC4053_REG_CHIP_ID_H		0x03f0
#define GC4053_REG_CHIP_ID_L		0x03f1

#define GC4053_REG_CTRL_MODE		0x0100
#define GC4053_MODE_SW_STANDBY		0x00
#define GC4053_MODE_STREAMING		0x03

#define GC4053_REG_EXPOSURE_H		0x0202
#define GC4053_REG_EXPOSURE_L		0x0203
#define GC4053_EXPOSURE_MIN		4
#define GC4053_EXPOSURE_STEP		1
#define GC4053_VTS_MAX			0x7fff

#define GC4053_GAIN_MIN			64
#define GC4053_GAIN_MAX			0xffff
#define GC4053_GAIN_STEP		1
#define GC4053_GAIN_DEFAULT		256

#define GC4053_REG_TEST_PATTERN		0x008c
#define GC4053_TEST_PATTERN_ENABLE	0x11
#define GC4053_TEST_PATTERN_DISABLE	0x0

#define GC4053_REG_VTS_H		0x0340
#define GC4053_REG_VTS_L		0x0341

#define GC4053_FLIP_MIRROR_REG		0x022c
#define GC4053_MIRROR_BIT_MASK		BIT(0)
#define GC4053_FLIP_BIT_MASK		BIT(1)


#define REG_NULL			0xFFFF

#define GC4053_REG_VALUE_08BIT		1
#define GC4053_REG_VALUE_16BIT		2
#define GC4053_REG_VALUE_24BIT		3

#define OF_CAMERA_PINCTRL_STATE_DEFAULT	"rockchip,camera_default"
#define OF_CAMERA_PINCTRL_STATE_SLEEP	"rockchip,camera_sleep"
#define OF_CAMERA_HDR_MODE		"rockchip,camera-hdr-mode"
#define GC4053_NAME			"gc4053"

static const char * const gc4053_supply_names[] = {
	"dovdd",	/* Digital I/O power */
	"dvdd",		/* Digital core power */
	"avdd",		/* Analog power */
};

#define GC4053_NUM_SUPPLIES ARRAY_SIZE(gc4053_supply_names)

struct regval {
	u16 addr;
	u8 val;
};

struct gc4053_mode {
	u32 bus_fmt;
	u32 width;
	u32 height;
	struct v4l2_fract max_fps;
	u32 hts_def;
	u32 vts_def;
	u32 exp_def;
	u32 link_freq_idx;
	u32 pixel_rate;
	const struct regval *reg_list;
	u32 hdr_mode;
	u32 vc[PAD_MAX];
};

struct gc4053 {
	struct i2c_client	*client;
	struct clk		*xvclk;
	struct gpio_desc	*reset_gpio;
	struct gpio_desc	*pwdn_gpio;
	struct gpio_desc	*pwren_gpio;
	struct regulator_bulk_data supplies[GC4053_NUM_SUPPLIES];

	struct pinctrl		*pinctrl;
	struct pinctrl_state	*pins_default;
	struct pinctrl_state	*pins_sleep;

	struct v4l2_subdev	subdev;
	struct media_pad	pad;
	struct v4l2_ctrl_handler ctrl_handler;
	struct v4l2_ctrl	*exposure;
	struct v4l2_ctrl	*anal_gain;
	struct v4l2_ctrl	*hblank;
	struct v4l2_ctrl	*vblank;
	struct v4l2_ctrl	*pixel_rate;
	struct v4l2_ctrl	*link_freq;
	struct v4l2_ctrl	*h_flip;
	struct v4l2_ctrl	*v_flip;
	struct v4l2_ctrl	*test_pattern;
	struct mutex		mutex;
	struct v4l2_fract	cur_fps;
	bool			streaming;
	bool			power_on;
	const struct gc4053_mode *cur_mode;
	u32			cfg_num;
	u32			module_index;
	u32			cur_vts;
	u32			cur_pixel_rate;
	u32			cur_link_freq;
	u8			flip;
	struct preisp_hdrae_exp_s init_hdrae_exp;
	const char		*module_facing;
	const char		*module_name;
	const char		*len_name;
	bool			has_init_exp;
	bool			is_thunderboot;
	bool			is_first_streamoff;
	bool			is_standby;
	enum rkmodule_sync_mode	sync_mode;
};

#define to_gc4053(sd) container_of(sd, struct gc4053, subdev)

/*
 * Xclk 27Mhz
 */
static const struct regval gc4053_global_regs[] = {
	{REG_NULL, 0x00},
};

/* sync mode regs - TODO: fill in register sequences */
static __maybe_unused const struct regval gc4053_internal_sync_master_start_regs[] = {
	{REG_NULL, 0x00},
};

static __maybe_unused const struct regval gc4053_internal_sync_slaver_start_regs[] = {
	{REG_NULL, 0x00},
};

static const struct regval gc4053_linear10bit_2560x1440_regs[] = {
//version:70a1d1
//<MODE_1 type="GC4053_MIPI_2L_raw10_2560*1440_30fps_27M">
//<RESOLUTION width="2560" height="1440">
//45fps撑FL至30fps,开启VB及HB_gating
//Mclk=27 MHz
//mipi_rate = 972 Mbps/lane  Fvco=972 Mbps
//wpclk = 162 MHz
//rpclk = 194.4 MHz
//FL(vts) = 2250
//hts = 2880 (rpclk / fps / vts)
//HB = 600
//rowtime = 1 * 1000 * 1000 / 30 / 2250 = 14.81 μs
//new_hb = new_rowtime * hb / old_rowtime
//v260723-01:
//	fps=15, hts=5400, vts=2400
//	rowtime = 1 * 1000 * 1000 / 15 / 2400 = 27.78 μs
//	new_hb = new_rowtime * hb / old_rowtime = 27.78 * 600 / 14.81 = 1152 = 0x465
	{0x03fe, 0xff},
	{0x03fe, 0x00},
	{0x03fe, 0x10},
	{0x03b0, 0x06},
	{0x0b4d, 0x02},
	{0x0d40, 0x01},
	{0x031c, 0x17},
	{0x03be, 0xff},
	{0x0d12, 0x05},
	{0x0d15, 0x03},
	{0x0d17, 0x6c},
	{0x0d18, 0x22},
	{0x0d19, 0x28},
	{0x03bb, 0xff},
	{0x0d10, 0x06},
	{0x0d10, 0x07},
	{0x0d38, 0x37},
	{0x0d39, 0x06},
	{0x0b4e, 0x77},
	{0x0e0b, 0xe0},
	{0x0e4d, 0x80},
	{0x0e4c, 0x85},
	{0x0e0c, 0x00},
	{0x0e0f, 0x00},
	{0x0b40, 0x68},
	{0x0b43, 0xff},
	{0x0b41, 0x11},
	{0x0d31, 0x05},
	{0x0e34, 0xc3},
	{0x0e35, 0xce},
	{0x0e38, 0x04},
	{0x0b42, 0x01},
	{0x0e49, 0x0c},
	{0x0e50, 0x80},
	{0x0e15, 0x20},
	{0x0e3f, 0x26},
	{0x0e1a, 0x12},
	{0x0e4e, 0x5a},
	{0x0e4f, 0x52},
	{0x0e51, 0x21},
	{0x0e52, 0x21},
	{0x0e53, 0x21},
	{0x0e54, 0x21},
	{0x0e40, 0x1c},
	{0x03bf, 0x08},
	{0x0d30, 0x38},
	{0x030e, 0x00},
	{0x0218, 0x00},
	{0x0d2f, 0x05},
	{0x0e3d, 0x1f},
	{0x0e55, 0x16},
	{0x0e56, 0xc9},
	{0x0c23, 0x40},
	{0x0e1d, 0x1d},
	{0x0e1f, 0x01},
	{0x0e19, 0x0f},
	{0x0e23, 0x0f},
	{0x0e3b, 0x1c},
	{0x0e3e, 0x1c},
	{0x0485, 0x5a},
	{0x0e37, 0x00},
	{0x0e39, 0x00},
	{0x0b47, 0x01},
	{0x0e72, 0x0e},
	{0x0e73, 0x12},
	{0x0e74, 0x0e},
	{0x0e33, 0x0a},
	{0x0e2f, 0x0b},
	{0x0b45, 0x06},
	{0x03bd, 0x47},
	{0x0151, 0x0a},
	{0x03bf, 0x00},
	{0x0121, 0x01},
	{0x0219, 0xc2},
	{0x0217, 0x82},
	{0x0259, 0x05},
	{0x025a, 0xbc},
	{0x0340, 0x09},
	{0x0341, 0x60},
	{0x0342, 0x04},
	{0x0343, 0x65},
	{0x0212, 0x1c},
	{0x0213, 0x04},
	{0x0350, 0x1e},
	{0x0346, 0x00},
	{0x0347, 0x00},
	{0x0348, 0x0a},
	{0x0349, 0x08},
	{0x034e, 0x0a},
	{0x034f, 0x28},
	{0x0b0c, 0x00},
	{0x0b0d, 0x03},
	{0x0c14, 0x03},
	{0x0b0e, 0x05},
	{0x0b0f, 0x05},
	{0x0094, 0x0a},
	{0x0095, 0x00},
	{0x0099, 0x04},
	{0x009b, 0x04},
	{0x0002, 0xd0},
	{0x0004, 0x0f},
	{0x0080, 0x02},
	{0x05be, 0x01},
	{0x0038, 0x00},
	{0x0039, 0x00},
	{0x003a, 0x00},
	{0x003b, 0x00},
	{0x0070, 0x40},
	{0x0d04, 0x00},
	{0x0d05, 0x02},
	{0x0202, 0x00},
	{0x0203, 0x10},
	{0x0800, 0x01},
	{0x0810, 0x01},
	{0x0810, 0x00},
	{0x0801, 0xdd},
	{0x0803, 0xc0},
	{0x080b, 0x9a},
	{0x0880, 0x00},
	{0x0881, 0x00},
	{0x0885, 0x00},
	{0x0886, 0x40},
	{0x0885, 0x00},
	{0x0886, 0x59},
	{0x0885, 0x00},
	{0x0886, 0x80},
	{0x0885, 0x00},
	{0x0886, 0xb3},
	{0x0885, 0x01},
	{0x0886, 0x00},
	{0x0885, 0x01},
	{0x0886, 0x66},
	{0x0885, 0x01},
	{0x0886, 0xf4},
	{0x0885, 0x02},
	{0x0886, 0xc8},
	{0x0885, 0x03},
	{0x0886, 0xdf},
	{0x0885, 0x05},
	{0x0886, 0x7a},
	{0x0885, 0x07},
	{0x0886, 0xaa},
	{0x0885, 0x0a},
	{0x0886, 0xd7},
	{0x0885, 0x0e},
	{0x0886, 0xe0},
	{0x0880, 0x00},
	{0x0881, 0x0d},
	{0x0885, 0x0d},
	{0x0886, 0x04},
	{0x0885, 0x0d},
	{0x0886, 0x05},
	{0x0885, 0x0e},
	{0x0886, 0x3b},
	{0x0885, 0x0e},
	{0x0886, 0x3e},
	{0x0885, 0x04},
	{0x0886, 0x36},
	{0x0885, 0x00},
	{0x0886, 0x70},
	{0x0885, 0x00},
	{0x0886, 0x53},
	{0x0885, 0x00},
	{0x0886, 0x52},
	{0x0885, 0x0e},
	{0x0886, 0x0c},
	{0x0885, 0x00},
	{0x0886, 0x52},
	{0x0880, 0x00},
	{0x0881, 0x17},
	{0x0885, 0x02},
	{0x0886, 0x00},
	{0x0885, 0x1c},
	{0x0886, 0x1c},
	{0x0885, 0x40},
	{0x0886, 0x20},
	{0x0885, 0x00},
	{0x0886, 0x50},
	{0x0885, 0x00},
	{0x0886, 0x00},
	{0x0880, 0x00},
	{0x0881, 0x1c},
	{0x0885, 0x03},
	{0x0886, 0x00},
	{0x0885, 0x1d},
	{0x0886, 0x1d},
	{0x0885, 0x40},
	{0x0886, 0x20},
	{0x0885, 0x00},
	{0x0886, 0x50},
	{0x0885, 0x00},
	{0x0886, 0x00},
	{0x0880, 0x00},
	{0x0881, 0x21},
	{0x0885, 0x04},
	{0x0886, 0x00},
	{0x0885, 0x1e},
	{0x0886, 0x1e},
	{0x0885, 0x40},
	{0x0886, 0x20},
	{0x0885, 0x00},
	{0x0886, 0x40},
	{0x0885, 0x00},
	{0x0886, 0x00},
	{0x0880, 0x00},
	{0x0881, 0x26},
	{0x0885, 0x05},
	{0x0886, 0x00},
	{0x0885, 0x1f},
	{0x0886, 0x1f},
	{0x0885, 0x40},
	{0x0886, 0x20},
	{0x0885, 0x00},
	{0x0886, 0x64},
	{0x0885, 0x00},
	{0x0886, 0x80},
	{0x0880, 0x00},
	{0x0881, 0x2b},
	{0x0885, 0x06},
	{0x0886, 0x00},
	{0x0885, 0x20},
	{0x0886, 0x20},
	{0x0885, 0x40},
	{0x0886, 0x20},
	{0x0885, 0x00},
	{0x0886, 0x64},
	{0x0885, 0x00},
	{0x0886, 0x80},
	{0x0880, 0x00},
	{0x0881, 0x30},
	{0x0885, 0x07},
	{0x0886, 0x00},
	{0x0885, 0x20},
	{0x0886, 0x20},
	{0x0885, 0x40},
	{0x0886, 0x20},
	{0x0885, 0x00},
	{0x0886, 0x59},
	{0x0885, 0x00},
	{0x0886, 0x80},
	{0x0880, 0x00},
	{0x0881, 0x35},
	{0x0885, 0x97},
	{0x0886, 0x04},
	{0x0885, 0x21},
	{0x0886, 0x21},
	{0x0885, 0x40},
	{0x0886, 0x20},
	{0x0885, 0x00},
	{0x0886, 0x6b},
	{0x0885, 0x00},
	{0x0886, 0x80},
	{0x0880, 0x00},
	{0x0881, 0x3a},
	{0x0885, 0x07},
	{0x0886, 0x08},
	{0x0885, 0x22},
	{0x0886, 0x22},
	{0x0885, 0x40},
	{0x0886, 0x20},
	{0x0885, 0x00},
	{0x0886, 0x43},
	{0x0885, 0x00},
	{0x0886, 0x80},
	{0x0880, 0x00},
	{0x0881, 0x3f},
	{0x0885, 0x4f},
	{0x0886, 0x0a},
	{0x0885, 0x22},
	{0x0886, 0x22},
	{0x0885, 0x40},
	{0x0886, 0x20},
	{0x0885, 0x00},
	{0x0886, 0x44},
	{0x0885, 0x00},
	{0x0886, 0x80},
	{0x0880, 0x00},
	{0x0881, 0x44},
	{0x0885, 0x07},
	{0x0886, 0x0c},
	{0x0885, 0x23},
	{0x0886, 0x23},
	{0x0885, 0x40},
	{0x0886, 0x30},
	{0x0885, 0x00},
	{0x0886, 0x48},
	{0x0885, 0x00},
	{0x0886, 0x80},
	{0x0880, 0x00},
	{0x0881, 0x49},
	{0x0885, 0x2f},
	{0x0886, 0x0d},
	{0x0885, 0x24},
	{0x0886, 0x24},
	{0x0885, 0x3f},
	{0x0886, 0x30},
	{0x0885, 0x00},
	{0x0886, 0x4a},
	{0x0885, 0x00},
	{0x0886, 0x80},
	{0x0880, 0x00},
	{0x0881, 0x4e},
	{0x0885, 0x07},
	{0x0886, 0x0e},
	{0x0885, 0x24},
	{0x0886, 0x24},
	{0x0885, 0x3f},
	{0x0886, 0x40},
	{0x0885, 0x00},
	{0x0886, 0x30},
	{0x0885, 0x00},
	{0x0886, 0x80},
	{0x0880, 0x00},
	{0x0881, 0x53},
	{0x0885, 0x97},
	{0x0886, 0x0e},
	{0x0885, 0x24},
	{0x0886, 0x24},
	{0x0885, 0x3e},
	{0x0886, 0x60},
	{0x0885, 0x10},
	{0x0886, 0x30},
	{0x0885, 0x10},
	{0x0886, 0x80},
	{0x080c, 0x41},
	{0x0803, 0xc1},
	{0x0807, 0x00},
	{0x0808, 0x40},
	{0x021a, 0x10},
	{0x0476, 0x01},
	{0x0438, 0x3c},
	{0x0439, 0x3c},
	{0x044c, 0x7c},
	{0x044d, 0x7c},
	{0x044e, 0x7c},
	{0x044f, 0x7c},
	{0x0443, 0x02},
	{0x0448, 0x04},
	{0x0449, 0x04},
	{0x044a, 0x04},
	{0x044b, 0x04},
	{0x0436, 0x70},
	{0x043a, 0x03},
	{0x043b, 0x03},
	{0x0434, 0x40},
	{0x0437, 0x03},
	{0x0431, 0xa0},
	{0x045c, 0x08},
	{0x0004, 0x0f},
	{0x0052, 0x00},
	{0x0053, 0x50},
	{0x0055, 0x24},
	{0x0040, 0x24},
	{0x0043, 0x76},
	{0x0044, 0x69},
	{0x0045, 0x58},
	{0x0046, 0x57},
	{0x0047, 0x36},
	{0x0049, 0xc1},
	{0x0072, 0x89},
	{0x0073, 0x85},
	{0x0c20, 0x05},
	{0x0c1d, 0x02},
	{0x0c1e, 0xa5},
	{0x0c1f, 0xb4},
	{0x0c1b, 0x00},
	{0x0c1c, 0x80},
	{0x0a67, 0x80},
	{0x0a58, 0x0c},
	{0x0a59, 0x0c},
	{0x0a53, 0x04},
	{0x0a74, 0x0c},
	{0x0a68, 0x08},
	{0x0a6f, 0x08},
	{0x0a4e, 0x00},
	{0x0a4f, 0x00},
	{0x031c, 0x1f},
	{0x05be, 0x00},
	{0x05a9, 0x01},
	{0x002e, 0x00},
	{0x0a90, 0x83},
	{0x0aac, 0x00},
	{0x0aad, 0xe0},
	{0x0ac3, 0x02},
	{0x0028, 0x0a},
	{0x0029, 0x08},
	{0x002a, 0x05},
	{0x002b, 0xa8},
	{0x0a94, 0x80},

	{0xfffe, 0x20},

	{0x05be, 0x01},
	{0x0080, 0x02},
	{0x0020, 0xc0},
	{0x0261, 0x13},
	{0x0100, 0x03},
	{0x010a, 0x01},
	{0x010b, 0x01},
	{0x010c, 0x2b},
	{0x010d, 0x0c},
	{0x010e, 0x80},
	{0x0102, 0x10},
	{0x0141, 0x07},
	{0x0142, 0x09},
	{0x0143, 0x20},
	{0x0144, 0x02},
	{0x0145, 0x1d},
	{0x0146, 0x0a},
	{0x0147, 0x08},
	{0x0149, 0x09},
	{0x014a, 0x0f},
	{0x014b, 0x0a},
	{0x0320, 0x13},
	{0x0327, 0x46},
	{0x0336, 0x01},
	{0x0336, 0x00},
	{0x03fe, 0x00},

	{REG_NULL, 0x00},
};
/*
 * Mclk 27MHz, 2lane, mipi 486Mbps/lane (link freq 243MHz)
 * 1280x720@60fps, raw10, FL = 1000 (hts 675 / vts 1000)
 * from release_0004_liner_v2.4.1_GC4053_MIPI_2L_raw10_1280_720_60fps_27mhz
 * (vendor "sleep 20" delay line omitted: write_array has no delay support)
 */
static const struct regval gc4053_linear10bit_1280x720_60fps_regs[] = {
	{0x03fe, 0xff},
	{0x03fe, 0x00},
	{0x03fe, 0x10},
	{0x03b0, 0x06},
	{0x0b4d, 0x02},
	{0x0d40, 0x01},
	{0x031c, 0x17},
	{0x03be, 0xff},
	{0x0d12, 0x05},
	{0x0d15, 0x03},
	{0x0d17, 0x6c},
	{0x0d18, 0x22},
	{0x0d19, 0x68},
	{0x03bb, 0xff},
	{0x0d10, 0x06},
	{0x0d10, 0x07},
	{0x0d38, 0x37},
	{0x0d39, 0x06},
	{0x0b4e, 0x77},
	{0x0e0b, 0xe0},
	{0x0e4d, 0x80},
	{0x0e4c, 0x85},
	{0x0e0c, 0x00},
	{0x0e0f, 0x00},
	{0x0b40, 0x68},
	{0x0b43, 0xff},
	{0x0b41, 0x11},
	{0x0d31, 0x05},
	{0x0e34, 0xc3},
	{0x0e35, 0xce},
	{0x0e38, 0x04},
	{0x0b42, 0x01},
	{0x0e49, 0x0c},
	{0x0e50, 0x80},
	{0x0e15, 0x20},
	{0x0e3f, 0x26},
	{0x0e1a, 0x12},
	{0x0e4e, 0x5a},
	{0x0e4f, 0x52},
	{0x0e51, 0x21},
	{0x0e52, 0x21},
	{0x0e53, 0x21},
	{0x0e54, 0x21},
	{0x0e40, 0x1c},
	{0x03bf, 0x08},
	{0x0d30, 0x39},
	{0x030e, 0x01},
	{0x0218, 0x14},
	{0x0d2f, 0x05},
	{0x0e3d, 0x1f},
	{0x0e55, 0x16},
	{0x0e56, 0xc9},
	{0x0c23, 0x40},
	{0x0e1d, 0x1d},
	{0x0e1f, 0x01},
	{0x0e19, 0x0f},
	{0x0e23, 0x0f},
	{0x0e3b, 0x1c},
	{0x0e3e, 0x1c},
	{0x0485, 0x5a},
	{0x0e37, 0x00},
	{0x0e39, 0x00},
	{0x0b47, 0x01},
	{0x0e72, 0x0e},
	{0x0e73, 0x12},
	{0x0e74, 0x0e},
	{0x0e33, 0x0a},
	{0x0e2f, 0x0b},
	{0x0b45, 0x06},
	{0x03bd, 0x47},
	{0x0151, 0x0a},
	{0x03bf, 0x00},
	{0x0121, 0x01},
	{0x0219, 0xc2},
	{0x0217, 0x82},
	{0x0259, 0x02},
	{0x025a, 0xde},
	{0x03c9, 0x7f},
	{0x0222, 0x41},
	{0x023a, 0x50},
	{0x023b, 0x00},
	{0x023c, 0x08},
	{0x0201, 0x04},
	{0x0216, 0x36},
	{0x0340, 0x03},
	{0x0341, 0xe8},
	{0x0342, 0x02},
	{0x0343, 0xa3},
	{0x0212, 0x1c},
	{0x0213, 0x04},
	{0x0350, 0x1e},
	{0x0346, 0x00},
	{0x0347, 0x00},
	{0x0348, 0x0a},
	{0x0349, 0x08},
	{0x034e, 0x0a},
	{0x034f, 0x28},
	{0x0b0c, 0x00},
	{0x0b0d, 0x03},
	{0x0c14, 0x03},
	{0x0b0e, 0x05},
	{0x0b0f, 0x05},
	{0x0094, 0x05},
	{0x0095, 0x00},
	{0x0096, 0x02},
	{0x0097, 0xd0},
	{0x0099, 0x02},
	{0x009b, 0x02},
	{0x0002, 0xd0},
	{0x0004, 0x0f},
	{0x0080, 0x02},
	{0x05be, 0x01},
	{0x0038, 0x00},
	{0x0039, 0x00},
	{0x003a, 0x00},
	{0x003b, 0x00},
	{0x0070, 0x40},
	{0x0d04, 0x00},
	{0x0d05, 0x02},
	{0x0202, 0x00},
	{0x0203, 0x10},
	{0x0800, 0x01},
	{0x0810, 0x01},
	{0x0810, 0x00},
	{0x0801, 0xdd},
	{0x0803, 0xc0},
	{0x080b, 0x78},
	{0x0880, 0x00},
	{0x0881, 0x00},
	{0x0885, 0x00},
	{0x0886, 0x40},
	{0x0885, 0x00},
	{0x0886, 0x59},
	{0x0885, 0x00},
	{0x0886, 0x80},
	{0x0885, 0x00},
	{0x0886, 0xb3},
	{0x0885, 0x01},
	{0x0886, 0x00},
	{0x0885, 0x01},
	{0x0886, 0x66},
	{0x0885, 0x01},
	{0x0886, 0xf3},
	{0x0885, 0x02},
	{0x0886, 0xc8},
	{0x0885, 0x03},
	{0x0886, 0xdf},
	{0x0885, 0x05},
	{0x0886, 0x7a},
	{0x0885, 0x07},
	{0x0886, 0xab},
	{0x0885, 0x0a},
	{0x0886, 0xd7},
	{0x0885, 0x0e},
	{0x0886, 0xe0},
	{0x0880, 0x00},
	{0x0881, 0x0d},
	{0x0885, 0x0d},
	{0x0886, 0x04},
	{0x0885, 0x0d},
	{0x0886, 0x05},
	{0x0885, 0x0e},
	{0x0886, 0x3b},
	{0x0885, 0x0e},
	{0x0886, 0x3e},
	{0x0885, 0x00},
	{0x0886, 0x52},
	{0x0885, 0x00},
	{0x0886, 0x53},
	{0x0885, 0x00},
	{0x0886, 0x52},
	{0x0885, 0x0e},
	{0x0886, 0x0c},
	{0x0880, 0x00},
	{0x0881, 0x15},
	{0x0885, 0x02},
	{0x0886, 0x00},
	{0x0885, 0x1c},
	{0x0886, 0x1c},
	{0x0885, 0x50},
	{0x0886, 0x00},
	{0x0885, 0x00},
	{0x0886, 0x00},
	{0x0880, 0x00},
	{0x0881, 0x19},
	{0x0885, 0x03},
	{0x0886, 0x00},
	{0x0885, 0x1d},
	{0x0886, 0x1d},
	{0x0885, 0x50},
	{0x0886, 0x00},
	{0x0885, 0x00},
	{0x0886, 0x00},
	{0x0880, 0x00},
	{0x0881, 0x1d},
	{0x0885, 0x04},
	{0x0886, 0x00},
	{0x0885, 0x1e},
	{0x0886, 0x1e},
	{0x0885, 0x40},
	{0x0886, 0x00},
	{0x0885, 0x00},
	{0x0886, 0x00},
	{0x0880, 0x00},
	{0x0881, 0x21},
	{0x0885, 0x05},
	{0x0886, 0x00},
	{0x0885, 0x1f},
	{0x0886, 0x1f},
	{0x0885, 0x64},
	{0x0886, 0x00},
	{0x0885, 0x80},
	{0x0886, 0x00},
	{0x0880, 0x00},
	{0x0881, 0x25},
	{0x0885, 0x06},
	{0x0886, 0x00},
	{0x0885, 0x20},
	{0x0886, 0x20},
	{0x0885, 0x64},
	{0x0886, 0x00},
	{0x0885, 0x80},
	{0x0886, 0x00},
	{0x0880, 0x00},
	{0x0881, 0x29},
	{0x0885, 0x07},
	{0x0886, 0x00},
	{0x0885, 0x20},
	{0x0886, 0x20},
	{0x0885, 0x59},
	{0x0886, 0x00},
	{0x0885, 0x80},
	{0x0886, 0x00},
	{0x0880, 0x00},
	{0x0881, 0x2d},
	{0x0885, 0x97},
	{0x0886, 0x04},
	{0x0885, 0x21},
	{0x0886, 0x21},
	{0x0885, 0x6b},
	{0x0886, 0x00},
	{0x0885, 0x80},
	{0x0886, 0x00},
	{0x0880, 0x00},
	{0x0881, 0x31},
	{0x0885, 0x07},
	{0x0886, 0x08},
	{0x0885, 0x22},
	{0x0886, 0x22},
	{0x0885, 0x43},
	{0x0886, 0x00},
	{0x0885, 0x80},
	{0x0886, 0x00},
	{0x0880, 0x00},
	{0x0881, 0x35},
	{0x0885, 0x4f},
	{0x0886, 0x0a},
	{0x0885, 0x22},
	{0x0886, 0x22},
	{0x0885, 0x44},
	{0x0886, 0x00},
	{0x0885, 0x80},
	{0x0886, 0x00},
	{0x0880, 0x00},
	{0x0881, 0x39},
	{0x0885, 0x07},
	{0x0886, 0x0c},
	{0x0885, 0x23},
	{0x0886, 0x23},
	{0x0885, 0x48},
	{0x0886, 0x00},
	{0x0885, 0x80},
	{0x0886, 0x00},
	{0x0880, 0x00},
	{0x0881, 0x3d},
	{0x0885, 0x2f},
	{0x0886, 0x0d},
	{0x0885, 0x24},
	{0x0886, 0x24},
	{0x0885, 0x4a},
	{0x0886, 0x00},
	{0x0885, 0x80},
	{0x0886, 0x00},
	{0x0880, 0x00},
	{0x0881, 0x41},
	{0x0885, 0x07},
	{0x0886, 0x0e},
	{0x0885, 0x24},
	{0x0886, 0x24},
	{0x0885, 0x30},
	{0x0886, 0x00},
	{0x0885, 0x80},
	{0x0886, 0x00},
	{0x0880, 0x00},
	{0x0881, 0x45},
	{0x0885, 0x97},
	{0x0886, 0x0e},
	{0x0885, 0x24},
	{0x0886, 0x24},
	{0x0885, 0x30},
	{0x0886, 0x10},
	{0x0885, 0x80},
	{0x0886, 0x10},
	{0x080c, 0x41},
	{0x0803, 0xc1},
	{0x0807, 0x00},
	{0x0808, 0x40},
	{0x021a, 0x10},
	{0x0476, 0x01},
	{0x0438, 0x0f},
	{0x0439, 0x36},
	{0x044c, 0x7a},
	{0x044d, 0x7a},
	{0x044e, 0x7a},
	{0x044f, 0x7a},
	{0x0443, 0x02},
	{0x0448, 0x08},
	{0x0449, 0x08},
	{0x044a, 0x08},
	{0x044b, 0x08},
	{0x0436, 0x80},
	{0x043a, 0x03},
	{0x043b, 0x03},
	{0x0434, 0x40},
	{0x0437, 0x03},
	{0x0431, 0xa0},
	{0x045c, 0x08},
	{0x0004, 0x0f},
	{0x0052, 0x00},
	{0x0053, 0x50},
	{0x0055, 0x24},
	{0x0040, 0x24},
	{0x0043, 0x76},
	{0x0044, 0x69},
	{0x0045, 0x58},
	{0x0046, 0x57},
	{0x0047, 0x36},
	{0x0049, 0xc1},
	{0x0072, 0x89},
	{0x0073, 0x85},
	{0x0c20, 0x05},
	{0x0c1d, 0x02},
	{0x0c1e, 0xa5},
	{0x0c1f, 0xb4},
	{0x0c1b, 0x00},
	{0x0c1c, 0x80},
	{0x0a67, 0x80},
	{0x0a58, 0x0c},
	{0x0a59, 0x0c},
	{0x0a53, 0x04},
	{0x0a74, 0x0c},
	{0x0a68, 0x08},
	{0x0a6f, 0x08},
	{0x0a4e, 0x00},
	{0x0a4f, 0x00},
	{0x031c, 0x1f},
	{0x05be, 0x00},
	{0x05a9, 0x01},
	{0x002e, 0x00},
	{0x0a90, 0x83},
	{0x0aac, 0x00},
	{0x0aad, 0xe0},
	{0x0ac3, 0x02},
	{0x0028, 0x0a},
	{0x0029, 0x08},
	{0x002a, 0x05},
	{0x002b, 0xa8},
	{0x0a94, 0x80},
	{0x05be, 0x01},
	{0x0080, 0x02},
	{0x0020, 0xc0},
	{0x0100, 0x03},
	{0x010a, 0x01},
	{0x010b, 0x01},
	{0x010c, 0x2b},
	{0x010d, 0x06},
	{0x010e, 0x40},
	{0x0102, 0x10},
	{0x0141, 0x04},
	{0x0142, 0x03},
	{0x0143, 0x12},
	{0x0144, 0x02},
	{0x0145, 0x1e},
	{0x0146, 0x05},
	{0x0147, 0x08},
	{0x0149, 0x04},
	{0x014a, 0x06},
	{0x014b, 0x05},
	{0x0236, 0x01},
	{0x0236, 0x00},
	{0x0320, 0x13},
	{0x0327, 0x46},
	{0x0336, 0x01},
	{0x0336, 0x00},
	{0x03fe, 0x00},
	{REG_NULL, 0x00},
};

static __maybe_unused const struct gc4053_mode gc4053_mode_1280x720_60fps = {
	.width = 1280,
	.height = 720,
	.max_fps = {
		.numerator = 10000,
		.denominator = 600000,
	},
	.exp_def = 0x10,
	.hts_def = 675,
	.vts_def = 1000,
	.bus_fmt = MEDIA_BUS_FMT_SGRBG10_1X10,
	.link_freq_idx = 1,
	.reg_list = gc4053_linear10bit_1280x720_60fps_regs,
	.hdr_mode = NO_HDR,
	.vc[PAD0] = V4L2_MBUS_CSI2_CHANNEL_0,
};

/* streaming on: enable mipi gating then set 0x0100=0x03 (streaming) */
static const struct regval gc4053_stream_on_regs[] = {
	{0x031c, 0x18},
	{0x03fe, 0x30},
	{0x0b4d, 0x02},
	{0x0d40, 0x01},
	{0x03bb, 0xff},
	{0x03be, 0x7f},
	{0x0d10, 0x06},
	{0x0d11, 0x0b},
	{0x0d10, 0x07},
	{0x031c, 0x1f},
	{0x0336, 0x01},
	{0x0336, 0x00},
	{0x0100, 0x03},
	{0x03fe, 0x00},
	{REG_NULL, 0x00},
};

/* streaming off: set 0x0100=0x00 (standby) then disable mipi gating */
static const struct regval gc4053_stream_off_regs[] = {
	{0x0100, 0x00},
	{0x031c, 0x10},
	{0x03bb, 0x07},
	{0x03be, 0x00},
	{0x0d10, 0x04},
	{0x0b4d, 0x00},
	{0x0d40, 0x00},
	{REG_NULL, 0x00},
};

static const struct gc4053_mode supported_modes[] = {
	{
		.width = 2560,
		.height = 1440,
		.max_fps = {
			.numerator = 10000,
			.denominator = 150000,
		},
		.exp_def = 0x0100,
		.hts_def = 5400,
		.vts_def = 2400,
		.bus_fmt = MEDIA_BUS_FMT_SGRBG10_1X10,
		.link_freq_idx = 0,
		.pixel_rate = GC4053_PIXEL_RATE_LINEAR,
		.reg_list = gc4053_linear10bit_2560x1440_regs,
		.hdr_mode = NO_HDR,
		.vc[PAD0] = V4L2_MBUS_CSI2_CHANNEL_0,
	},
	{
		.width = 1280,
		.height = 720,
		.max_fps = {
			.numerator = 10000,
			.denominator = 600000,
		},
		.exp_def = 0x10,
		.hts_def = 675,
		.vts_def = 1000,
		.bus_fmt = MEDIA_BUS_FMT_SGRBG10_1X10,
		.link_freq_idx = 1,
		.pixel_rate = GC4053_LINK_FREQ_243M * 2 / 10 * 2,
		.reg_list = gc4053_linear10bit_1280x720_60fps_regs,
		.hdr_mode = NO_HDR,
		.vc[PAD0] = V4L2_MBUS_CSI2_CHANNEL_0,
	},
};

static const u32 bus_code[] = {
	MEDIA_BUS_FMT_SGRBG10_1X10,
};

static const s64 link_freq_menu_items[] = {
	GC4053_LINK_FREQ_LINEAR,
	GC4053_LINK_FREQ_243M,
};

static const char * const gc4053_test_pattern_menu[] = {
	"Disabled",
	"Vertical Color Bar Type 1",
	"Vertical Color Bar Type 2",
	"Vertical Color Bar Type 3",
	"Vertical Color Bar Type 4"
};

/* Write registers up to 4 at a time */
static int gc4053_write_reg(struct i2c_client *client, u16 reg,
			    u32 len, u32 val)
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

static int gc4053_write_array(struct i2c_client *client,
			      const struct regval *regs)
{
	u32 i;
	int ret = 0;

	for (i = 0; ret == 0 && regs[i].addr != REG_NULL; i++) {
		if (regs[i].addr == 0xfffe) {
			/* pseudo entry: delay val ms */
			usleep_range(regs[i].val * 1000,
				     regs[i].val * 2 * 1000);
		} else {
			ret = gc4053_write_reg(client, regs[i].addr,
					       GC4053_REG_VALUE_08BIT,
					       regs[i].val);
		}
	}

	return ret;
}

/* Read registers up to 4 at a time */
static int gc4053_read_reg(struct i2c_client *client, u16 reg,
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

static int gc4053_get_reso_dist(const struct gc4053_mode *mode,
				struct v4l2_mbus_framefmt *framefmt)
{
	return abs(mode->width - framefmt->width) +
			abs(mode->height - framefmt->height);
}

static const struct gc4053_mode *
gc4053_find_best_fit(struct gc4053 *gc4053, struct v4l2_subdev_format *fmt)
{
	struct v4l2_mbus_framefmt *framefmt = &fmt->format;
	int dist;
	int cur_best_fit = 0;
	int cur_best_fit_dist = -1;
	unsigned int i;

	for (i = 0; i < gc4053->cfg_num; i++) {
		dist = gc4053_get_reso_dist(&supported_modes[i], framefmt);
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

/* caller must hold gc4053->mutex (ctrl handler lock) */
static void gc4053_apply_mode(struct gc4053 *gc4053,
			      const struct gc4053_mode *mode)
{
	s64 h_blank = mode->hts_def - mode->width;
	s64 vblank_def = mode->vts_def - mode->height;

	gc4053->cur_mode = mode;
	gc4053->cur_link_freq = mode->link_freq_idx;
	gc4053->cur_pixel_rate = mode->pixel_rate;
	gc4053->cur_vts = mode->vts_def;
	gc4053->cur_fps = mode->max_fps;

	__v4l2_ctrl_modify_range(gc4053->hblank, h_blank,
				 h_blank, 1, h_blank);
	__v4l2_ctrl_modify_range(gc4053->vblank, vblank_def,
				 GC4053_VTS_MAX - mode->height,
				 1, vblank_def);
	/*
	 * Reset vblank to the new default on mode switch, otherwise the
	 * stored value of the previous mode (e.g. 960 for the 4M mode)
	 * yields VTS = height + 960 (1680 at 720p).
	 */
	__v4l2_ctrl_s_ctrl(gc4053->vblank, vblank_def);
	__v4l2_ctrl_modify_range(gc4053->exposure,
				 gc4053->exposure->minimum,
				 mode->vts_def - 4,
				 gc4053->exposure->step,
				 mode->exp_def);
	__v4l2_ctrl_s_ctrl_int64(gc4053->pixel_rate, gc4053->cur_pixel_rate);
	__v4l2_ctrl_s_ctrl(gc4053->link_freq, gc4053->cur_link_freq);
}

static int gc4053_set_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_pad_config *cfg,
			  struct v4l2_subdev_format *fmt)
{
	struct gc4053 *gc4053 = to_gc4053(sd);
	const struct gc4053_mode *mode;

	mutex_lock(&gc4053->mutex);

	mode = gc4053_find_best_fit(gc4053, fmt);
	fmt->format.code = mode->bus_fmt;
	fmt->format.width = mode->width;
	fmt->format.height = mode->height;
	fmt->format.field = V4L2_FIELD_NONE;
	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY) {
#ifdef CONFIG_VIDEO_V4L2_SUBDEV_API
		*v4l2_subdev_get_try_format(sd, cfg, fmt->pad) = fmt->format;
#else
		mutex_unlock(&gc4053->mutex);
		return -ENOTTY;
#endif
	} else {
		if (gc4053->streaming) {
			mutex_unlock(&gc4053->mutex);
			return -EBUSY;
		}
		gc4053_apply_mode(gc4053, mode);
		dev_info(&gc4053->client->dev,
			 "set_fmt: %ux%u, link_freq_idx %u, pixel_rate %u\n",
			 mode->width, mode->height,
			 gc4053->cur_link_freq, gc4053->cur_pixel_rate);
	}
	mutex_unlock(&gc4053->mutex);

	return 0;
}

static int gc4053_get_fmt(struct v4l2_subdev *sd,
			  struct v4l2_subdev_pad_config *cfg,
			  struct v4l2_subdev_format *fmt)
{
	struct gc4053 *gc4053 = to_gc4053(sd);
	const struct gc4053_mode *mode = gc4053->cur_mode;

	mutex_lock(&gc4053->mutex);
	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY) {
#ifdef CONFIG_VIDEO_V4L2_SUBDEV_API
		fmt->format = *v4l2_subdev_get_try_format(sd, cfg, fmt->pad);
#else
		mutex_unlock(&gc4053->mutex);
		return -ENOTTY;
#endif
	} else {
		fmt->format.width = mode->width;
		fmt->format.height = mode->height;
		fmt->format.code = mode->bus_fmt;
		fmt->format.field = V4L2_FIELD_NONE;
	}
	mutex_unlock(&gc4053->mutex);

	return 0;
}

static int gc4053_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_pad_config *cfg,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index >= ARRAY_SIZE(bus_code))
		return -EINVAL;
	code->code = bus_code[code->index];

	return 0;
}

static int gc4053_enum_frame_sizes(struct v4l2_subdev *sd,
				   struct v4l2_subdev_pad_config *cfg,
				   struct v4l2_subdev_frame_size_enum *fse)
{
	struct gc4053 *gc4053 = to_gc4053(sd);

	if (fse->index >= gc4053->cfg_num)
		return -EINVAL;

	if (fse->code != supported_modes[0].bus_fmt)
		return -EINVAL;

	fse->min_width = supported_modes[fse->index].width;
	fse->max_width = supported_modes[fse->index].width;
	fse->max_height = supported_modes[fse->index].height;
	fse->min_height = supported_modes[fse->index].height;

	return 0;
}

static int gc4053_enable_test_pattern(struct gc4053 *gc4053, u32 pattern)
{
	u32 val;

	if (pattern)
		val = GC4053_TEST_PATTERN_ENABLE;
	else
		val = GC4053_TEST_PATTERN_DISABLE;

	return gc4053_write_reg(gc4053->client, GC4053_REG_TEST_PATTERN,
				GC4053_REG_VALUE_08BIT, val);
}

static int gc4053_set_gain_reg(struct gc4053 *gc4053, u32 gain)
{
	int ret;

	if (gain < 64)
		gain = 64;

	ret = gc4053_write_reg(gc4053->client, 0x0807,
			       GC4053_REG_VALUE_08BIT, gain >> 8);
	if (!ret)
		ret = gc4053_write_reg(gc4053->client, 0x0808,
				       GC4053_REG_VALUE_08BIT, gain & 0xff);

	return ret;
}

static int gc4053_set_flip(struct gc4053 *gc4053, u8 mode)
{
	u32 match_reg = 0;
	u32 readback_reg = 0;
	int ret;

	ret = gc4053_read_reg(gc4053->client, GC4053_FLIP_MIRROR_REG,
			      GC4053_REG_VALUE_08BIT, &match_reg);
	if (ret)
		return ret;

	if (mode == GC4053_FLIP_BIT_MASK) {
		match_reg |= GC4053_FLIP_BIT_MASK;
		match_reg &= ~GC4053_MIRROR_BIT_MASK;
	} else if (mode == GC4053_MIRROR_BIT_MASK) {
		match_reg |= GC4053_MIRROR_BIT_MASK;
		match_reg &= ~GC4053_FLIP_BIT_MASK;
	} else if (mode == (GC4053_MIRROR_BIT_MASK | GC4053_FLIP_BIT_MASK)) {
		match_reg |= GC4053_FLIP_BIT_MASK;
		match_reg |= GC4053_MIRROR_BIT_MASK;
	} else {
		match_reg &= ~GC4053_FLIP_BIT_MASK;
		match_reg &= ~GC4053_MIRROR_BIT_MASK;
	}

	ret = gc4053_write_reg(gc4053->client, GC4053_FLIP_MIRROR_REG,
			       GC4053_REG_VALUE_08BIT, match_reg);
	dev_dbg(&gc4053->client->dev, "%s: match_reg 0x%x\n",
		__func__, match_reg);

	if (ret)
		return ret;

	ret = gc4053_read_reg(gc4053->client, GC4053_FLIP_MIRROR_REG,
			      GC4053_REG_VALUE_08BIT, &readback_reg);
	if (ret) {
		dev_err(&gc4053->client->dev, "%s: readback failed: %d\n",
			__func__, ret);
		return ret;
	}

	dev_dbg(&gc4053->client->dev, "%s: readback_reg 0x%x\n",
		__func__, readback_reg);
	return ret;
}

static int gc4053_g_frame_interval(struct v4l2_subdev *sd,
				   struct v4l2_subdev_frame_interval *fi)
{
	struct gc4053 *gc4053 = to_gc4053(sd);
	const struct gc4053_mode *mode = gc4053->cur_mode;

	if (gc4053->streaming)
		fi->interval = gc4053->cur_fps;
	else
		fi->interval = mode->max_fps;

	return 0;
}

static const struct gc4053_mode *gc4053_find_mode(struct gc4053 *gc4053, int fps)
{
	const struct gc4053_mode *mode = NULL;
	const struct gc4053_mode *match = NULL;
	int cur_fps = 0;
	int i = 0;

	for (i = 0; i < gc4053->cfg_num; i++) {
		mode = &supported_modes[i];
		if (mode->width == gc4053->cur_mode->width &&
		    mode->height == gc4053->cur_mode->height &&
		    mode->hdr_mode == gc4053->cur_mode->hdr_mode &&
		    mode->bus_fmt == gc4053->cur_mode->bus_fmt) {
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

static int gc4053_s_frame_interval(struct v4l2_subdev *sd,
				   struct v4l2_subdev_frame_interval *fi)
{
	struct gc4053 *gc4053 = to_gc4053(sd);
	const struct gc4053_mode *mode = NULL;
	struct v4l2_fract *fract = &fi->interval;
	int fps;

	if (fi->pad != 0)
		return -EINVAL;

	if (fract->numerator == 0) {
		v4l2_err(sd, "error param, check interval param\n");
		return -EINVAL;
	}

	mutex_lock(&gc4053->mutex);
	if (gc4053->streaming) {
		mutex_unlock(&gc4053->mutex);
		return -EBUSY;
	}

	fps = DIV_ROUND_CLOSEST(fract->denominator, fract->numerator);
	mode = gc4053_find_mode(gc4053, fps);
	if (!mode) {
		mutex_unlock(&gc4053->mutex);
		v4l2_err(sd, "couldn't match fi\n");
		return -EINVAL;
	}

	gc4053_apply_mode(gc4053, mode);
	mutex_unlock(&gc4053->mutex);

	return 0;
}

static int gc4053_g_mbus_config(struct v4l2_subdev *sd, unsigned int pad_id,
				struct v4l2_mbus_config *config)
{
	struct gc4053 *gc4053 = to_gc4053(sd);
	const struct gc4053_mode *mode = gc4053->cur_mode;
	u32 val = 0;

	if (mode->hdr_mode == NO_HDR)
		val = 1 << (GC4053_LANES - 1) |
		V4L2_MBUS_CSI2_CHANNEL_0 |
		V4L2_MBUS_CSI2_CONTINUOUS_CLOCK;

	config->type = V4L2_MBUS_CSI2_DPHY;
	config->flags = val;

	return 0;
}

static void gc4053_get_module_inf(struct gc4053 *gc4053,
				  struct rkmodule_inf *inf)
{
	memset(inf, 0, sizeof(*inf));
	strscpy(inf->base.sensor, GC4053_NAME, sizeof(inf->base.sensor));
	strscpy(inf->base.module, gc4053->module_name,
		sizeof(inf->base.module));
	strscpy(inf->base.lens, gc4053->len_name, sizeof(inf->base.lens));
}

static int gc4053_get_channel_info(struct gc4053 *gc4053, struct rkmodule_channel_info *ch_info)
{
	if (ch_info->index < PAD0 || ch_info->index >= PAD_MAX)
		return -EINVAL;
	ch_info->vc = gc4053->cur_mode->vc[ch_info->index];
	ch_info->width = gc4053->cur_mode->width;
	ch_info->height = gc4053->cur_mode->height;
	ch_info->bus_fmt = gc4053->cur_mode->bus_fmt;
	return 0;
}

static long gc4053_ioctl(struct v4l2_subdev *sd, unsigned int cmd, void *arg)
{
	struct gc4053 *gc4053 = to_gc4053(sd);
	struct rkmodule_hdr_cfg *hdr;
	u32 i, h, w;
	long ret = 0;
	u32 stream = 0;
	struct rkmodule_channel_info *ch_info;
	int cur_best_fit = -1;
	int cur_best_fit_dist = -1;
	int cur_dist, cur_fps, dst_fps;
	u32 *sync_mode = NULL;

	switch (cmd) {
	case RKMODULE_GET_MODULE_INFO:
		gc4053_get_module_inf(gc4053, (struct rkmodule_inf *)arg);
		break;
	case RKMODULE_GET_HDR_CFG:
		hdr = (struct rkmodule_hdr_cfg *)arg;
		hdr->esp.mode = HDR_NORMAL_VC;
		hdr->hdr_mode = gc4053->cur_mode->hdr_mode;
		break;
	case RKMODULE_SET_HDR_CFG:
		hdr = (struct rkmodule_hdr_cfg *)arg;
		mutex_lock(&gc4053->mutex);
		if (hdr->hdr_mode == gc4053->cur_mode->hdr_mode) {
			mutex_unlock(&gc4053->mutex);
			return 0;
		}
		w = gc4053->cur_mode->width;
		h = gc4053->cur_mode->height;
		dst_fps = DIV_ROUND_CLOSEST(gc4053->cur_mode->max_fps.denominator,
			gc4053->cur_mode->max_fps.numerator);
		for (i = 0; i < gc4053->cfg_num; i++) {
			if (w == supported_modes[i].width &&
			    h == supported_modes[i].height &&
			    supported_modes[i].hdr_mode == hdr->hdr_mode &&
			    supported_modes[i].bus_fmt == gc4053->cur_mode->bus_fmt) {
				cur_fps = DIV_ROUND_CLOSEST(supported_modes[i].max_fps.denominator,
					supported_modes[i].max_fps.numerator);
				cur_dist = abs(cur_fps - dst_fps);
				if (cur_best_fit_dist == -1 ||
				    cur_dist < cur_best_fit_dist) {
					cur_best_fit_dist = cur_dist;
					cur_best_fit = i;
				}
			}
		}
		if (cur_best_fit == -1) {
			dev_err(&gc4053->client->dev,
				"not find hdr mode:%d %dx%d config\n",
				hdr->hdr_mode, w, h);
			ret = -EINVAL;
		} else {
			gc4053_apply_mode(gc4053, &supported_modes[cur_best_fit]);
		}
		mutex_unlock(&gc4053->mutex);
		break;
	case PREISP_CMD_SET_HDRAE_EXP:
		break;
	case RKMODULE_SET_QUICK_STREAM:
		stream = *((u32 *)arg);

		mutex_lock(&gc4053->mutex);
		if (stream)
			ret = gc4053_write_array(gc4053->client,
						 gc4053_stream_on_regs);
		else
			ret = gc4053_write_array(gc4053->client,
						 gc4053_stream_off_regs);
		if (ret)
			dev_err(&gc4053->client->dev,
				"quick stream %d failed: %ld\n", stream, ret);
		mutex_unlock(&gc4053->mutex);
		break;
	case RKMODULE_GET_CHANNEL_INFO:
		ch_info = (struct rkmodule_channel_info *)arg;
		ret = gc4053_get_channel_info(gc4053, ch_info);
		break;
	case RKMODULE_GET_SYNC_MODE:
		sync_mode = (u32 *)arg;
		*sync_mode = gc4053->sync_mode;
		break;
	case RKMODULE_SET_SYNC_MODE:
		sync_mode = (u32 *)arg;
		if (sync_mode) {
			gc4053->sync_mode = *sync_mode;
			dev_info(&gc4053->client->dev, "set sync mode is: %s\n",
				 ((*sync_mode == EXTERNAL_MASTER_MODE) ||
				  (*sync_mode == SLAVE_MODE)) ? "secondary" : "primary");
		} else {
			dev_info(&gc4053->client->dev, "set sync mode is: NO_SYNC_MODE\n");
		}
		break;
	default:
		ret = -ENOIOCTLCMD;
		break;
	}

	return ret;
}

#ifdef CONFIG_COMPAT
static long gc4053_compat_ioctl32(struct v4l2_subdev *sd,
				  unsigned int cmd, unsigned long arg)
{
	void __user *up = compat_ptr(arg);
	struct rkmodule_inf *inf;
	struct rkmodule_hdr_cfg *hdr;
	struct preisp_hdrae_exp_s *hdrae;
	long ret;
	u32 stream = 0;
	u32 sync_mode;
	struct rkmodule_channel_info *ch_info;

	switch (cmd) {
	case RKMODULE_GET_MODULE_INFO:
		inf = kzalloc(sizeof(*inf), GFP_KERNEL);
		if (!inf) {
			ret = -ENOMEM;
			return ret;
		}

		ret = gc4053_ioctl(sd, cmd, inf);
		if (!ret) {
			ret = copy_to_user(up, inf, sizeof(*inf));
			if (ret)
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

		ret = gc4053_ioctl(sd, cmd, hdr);
		if (!ret) {
			ret = copy_to_user(up, hdr, sizeof(*hdr));
			if (ret)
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
			ret = gc4053_ioctl(sd, cmd, hdr);
		else
			ret = -EFAULT;
		kfree(hdr);
		break;
	case PREISP_CMD_SET_HDRAE_EXP:
		hdrae = kzalloc(sizeof(*hdrae), GFP_KERNEL);
		if (!hdrae) {
			ret = -ENOMEM;
			return ret;
		}

		ret = copy_from_user(hdrae, up, sizeof(*hdrae));
		if (!ret)
			ret = gc4053_ioctl(sd, cmd, hdrae);
		else
			ret = -EFAULT;
		kfree(hdrae);
		break;
	case RKMODULE_SET_QUICK_STREAM:
		ret = copy_from_user(&stream, up, sizeof(u32));
		if (!ret)
			ret = gc4053_ioctl(sd, cmd, &stream);
		else
			ret = -EFAULT;
		break;
	case RKMODULE_GET_CHANNEL_INFO:
		ch_info = kzalloc(sizeof(*ch_info), GFP_KERNEL);
		if (!ch_info) {
			ret = -ENOMEM;
			return ret;
		}

		ret = gc4053_ioctl(sd, cmd, ch_info);
		if (!ret) {
			ret = copy_to_user(up, ch_info, sizeof(*ch_info));
			if (ret)
				ret = -EFAULT;
		}
		kfree(ch_info);
		break;
	case RKMODULE_GET_SYNC_MODE:
		ret = gc4053_ioctl(sd, cmd, &sync_mode);
		if (!ret) {
			ret = copy_to_user(up, &sync_mode, sizeof(u32));
			if (ret)
				ret = -EFAULT;
		}
		break;
	case RKMODULE_SET_SYNC_MODE:
		ret = copy_from_user(&sync_mode, up, sizeof(u32));
		if (!ret)
			ret = gc4053_ioctl(sd, cmd, &sync_mode);
		else
			ret = -EFAULT;
		break;
	default:
		ret = -ENOIOCTLCMD;
		break;
	}

	return ret;
}
#endif

static int __gc4053_start_stream(struct gc4053 *gc4053)
{
	int ret = 0;

	dev_info(&gc4053->client->dev,
		 "%ux%u@%u, mode %d, vts 0x%x, link_freq_idx %u, pixel_rate %u\n",
		 gc4053->cur_mode->width,
		 gc4053->cur_mode->height,
		 gc4053->cur_fps.denominator / gc4053->cur_fps.numerator,
		 gc4053->cur_mode->hdr_mode,
		 gc4053->cur_vts,
		 gc4053->cur_link_freq,
		 gc4053->cur_pixel_rate);
	if (!gc4053->is_thunderboot) {
		ret = gc4053_write_array(gc4053->client, gc4053->cur_mode->reg_list);
		dev_info(&gc4053->client->dev, "write regs ret %d\n", ret);
		if (ret)
			return ret;

		/* In case these controls are set before streaming */
		ret = __v4l2_ctrl_handler_setup(&gc4053->ctrl_handler);
		dev_info(&gc4053->client->dev, "__v4l2_ctrl_handler_setup ret %d\n", ret);
		if (ret)
			return ret;

		/*
		 * For modes switched via paths other than set_fmt (RKMODULE
		 * ioctls) only the vblank range is updated and its stored
		 * value still carries over from the previous mode; force the
		 * VTS registers to the current mode default here.
		 */
		gc4053->cur_vts = gc4053->cur_mode->vts_def;
		ret = gc4053_write_reg(gc4053->client, GC4053_REG_VTS_H,
				       GC4053_REG_VALUE_08BIT,
				       (gc4053->cur_vts >> 8) & 0xff);
		if (!ret)
			ret = gc4053_write_reg(gc4053->client, GC4053_REG_VTS_L,
					       GC4053_REG_VALUE_08BIT,
					       gc4053->cur_vts & 0xff);
		if (ret)
			return ret;

		ret = gc4053_set_flip(gc4053, gc4053->flip);
		if (ret) {
			dev_err(&gc4053->client->dev, "set flip fail\n");
			return ret;
		}
		if (gc4053->has_init_exp && gc4053->cur_mode->hdr_mode != NO_HDR) {
			ret = gc4053_ioctl(&gc4053->subdev, PREISP_CMD_SET_HDRAE_EXP,
					&gc4053->init_hdrae_exp);
			if (ret) {
				dev_err(&gc4053->client->dev,
					"init exp fail in hdr mode\n");
				return ret;
			}
		}
		if (gc4053->sync_mode == INTERNAL_MASTER_MODE ||
		    gc4053->sync_mode == SOFT_SYNC_MODE) {
			/* TODO: write master sync register sequence */
		} else if (gc4053->sync_mode == EXTERNAL_MASTER_MODE ||
			   gc4053->sync_mode == SLAVE_MODE) {
			/* TODO: write slave sync register sequence */
		}
	}

	dev_info(&gc4053->client->dev, "is_tb: %d\n", gc4053->is_thunderboot);
	ret = gc4053_write_array(gc4053->client, gc4053_stream_on_regs);
	if (ret)
		dev_err(&gc4053->client->dev, "stream on failed: %d\n", ret);

	return ret;
}

static int __gc4053_stop_stream(struct gc4053 *gc4053)
{
	int ret;

	gc4053->has_init_exp = false;

	if (gc4053->is_thunderboot) {
		gc4053->is_first_streamoff = true;
		pm_runtime_put(&gc4053->client->dev);
	}

	ret = gc4053_write_array(gc4053->client, gc4053_stream_off_regs);
	if (ret)
		dev_err(&gc4053->client->dev, "stream off failed: %d\n", ret);

	return ret;
}

static int __gc4053_power_on(struct gc4053 *gc4053);
static int gc4053_s_stream(struct v4l2_subdev *sd, int on)
{
	struct gc4053 *gc4053 = to_gc4053(sd);
	struct i2c_client *client = gc4053->client;
	int ret = 0;

	mutex_lock(&gc4053->mutex);
	on = !!on;
	if (on == gc4053->streaming)
		goto unlock_and_return;

	if (on) {
		if (gc4053->is_thunderboot && rkisp_tb_get_state() == RKISP_TB_NG) {
			gc4053->is_thunderboot = false;
			__gc4053_power_on(gc4053);
		}
		ret = pm_runtime_get_sync(&client->dev);
		if (ret < 0) {
			pm_runtime_put_noidle(&client->dev);
			goto unlock_and_return;
		}

		ret = __gc4053_start_stream(gc4053);
		if (ret) {
			v4l2_err(sd, "start stream failed while write regs\n");
			pm_runtime_put(&client->dev);
			goto unlock_and_return;
		}
	} else {
		__gc4053_stop_stream(gc4053);
		pm_runtime_put(&client->dev);
	}

	gc4053->streaming = on;

unlock_and_return:
	mutex_unlock(&gc4053->mutex);

	return ret;
}

static int gc4053_s_power(struct v4l2_subdev *sd, int on)
{
	struct gc4053 *gc4053 = to_gc4053(sd);
	struct i2c_client *client = gc4053->client;
	int ret = 0;

	mutex_lock(&gc4053->mutex);

	/* If the power state is not modified - no work to do. */
	if (gc4053->power_on == !!on)
		goto unlock_and_return;

	if (on) {
		ret = pm_runtime_get_sync(&client->dev);
		if (ret < 0) {
			pm_runtime_put_noidle(&client->dev);
			goto unlock_and_return;
		}

		ret = gc4053_write_array(gc4053->client, gc4053_global_regs);
		if (ret) {
			v4l2_err(sd, "could not set init registers\n");
			pm_runtime_put_noidle(&client->dev);
			goto unlock_and_return;
		}

		gc4053->power_on = true;
	} else {
		pm_runtime_put(&client->dev);
		gc4053->power_on = false;
	}

unlock_and_return:
	mutex_unlock(&gc4053->mutex);

	return ret;
}

/* Calculate the delay in us by clock rate and clock cycles */
static inline u32 gc4053_cal_delay(u32 cycles)
{
	return DIV_ROUND_UP(cycles, GC4053_XVCLK_FREQ / 1000 / 1000);
}

static int __gc4053_power_on(struct gc4053 *gc4053)
{
	int ret;
	u32 delay_us;
	struct device *dev = &gc4053->client->dev;

	if (!IS_ERR_OR_NULL(gc4053->pins_default)) {
		ret = pinctrl_select_state(gc4053->pinctrl,
					   gc4053->pins_default);
		if (ret < 0)
			dev_err(dev, "could not set pins\n");
	}
	ret = clk_set_rate(gc4053->xvclk, GC4053_XVCLK_FREQ);
	if (ret < 0)
		dev_warn(dev, "Failed to set xvclk rate (27MHz)\n");
	if (clk_get_rate(gc4053->xvclk) != GC4053_XVCLK_FREQ)
		dev_warn(dev, "xvclk mismatched, modes are based on 27MHz\n");
	ret = clk_prepare_enable(gc4053->xvclk);
	if (ret < 0) {
		dev_err(dev, "Failed to enable xvclk\n");
		return ret;
	}

	if (gc4053->is_thunderboot)
		return 0;

	if (!IS_ERR(gc4053->reset_gpio))
		gpiod_set_value_cansleep(gc4053->reset_gpio, 0);

	if (!IS_ERR(gc4053->pwdn_gpio))
		gpiod_set_value_cansleep(gc4053->pwdn_gpio, 0);

	usleep_range(500, 1000);
	ret = regulator_bulk_enable(GC4053_NUM_SUPPLIES, gc4053->supplies);

	if (ret < 0) {
		dev_err(dev, "Failed to enable regulators\n");
		goto disable_clk;
	}

	if (!IS_ERR(gc4053->pwren_gpio))
		gpiod_set_value_cansleep(gc4053->pwren_gpio, 1);

	usleep_range(1000, 1100);
	if (!IS_ERR(gc4053->pwdn_gpio))
		gpiod_set_value_cansleep(gc4053->pwdn_gpio, 1);
	/* PDN has 100K series R on board, wait for stable wake-up */
	//usleep_range(5000, 10000);
	if (!IS_ERR(gc4053->reset_gpio))
		gpiod_set_value_cansleep(gc4053->reset_gpio, 1);

	if (!IS_ERR(gc4053->reset_gpio))
		usleep_range(6000, 8000);
	else
		usleep_range(12000, 16000);

	/* 8192 cycles prior to first SCCB transaction */
	delay_us = gc4053_cal_delay(8192);
	usleep_range(delay_us, delay_us * 2);

	return 0;

disable_clk:
	clk_disable_unprepare(gc4053->xvclk);

	return ret;
}

static void __gc4053_power_off(struct gc4053 *gc4053)
{
	int ret;
	struct device *dev = &gc4053->client->dev;

	clk_disable_unprepare(gc4053->xvclk);
	if (gc4053->is_thunderboot) {
		if (gc4053->is_first_streamoff) {
			gc4053->is_thunderboot = false;
			gc4053->is_first_streamoff = false;
		} else {
			return;
		}
	}

	if (!IS_ERR(gc4053->pwdn_gpio))
		gpiod_set_value_cansleep(gc4053->pwdn_gpio, 0);
	if (!IS_ERR(gc4053->reset_gpio))
		gpiod_set_value_cansleep(gc4053->reset_gpio, 0);
	if (!IS_ERR_OR_NULL(gc4053->pins_sleep)) {
		ret = pinctrl_select_state(gc4053->pinctrl,
					   gc4053->pins_sleep);
		if (ret < 0)
			dev_dbg(dev, "could not set pins\n");
	}
	regulator_bulk_disable(GC4053_NUM_SUPPLIES, gc4053->supplies);
	if (!IS_ERR(gc4053->pwren_gpio))
		gpiod_set_value_cansleep(gc4053->pwren_gpio, 0);
}

static int gc4053_runtime_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc4053 *gc4053 = to_gc4053(sd);

	return __gc4053_power_on(gc4053);
}

static int gc4053_runtime_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc4053 *gc4053 = to_gc4053(sd);

	__gc4053_power_off(gc4053);

	return 0;
}

#ifdef CONFIG_VIDEO_V4L2_SUBDEV_API
static int gc4053_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	struct gc4053 *gc4053 = to_gc4053(sd);
	struct v4l2_mbus_framefmt *try_fmt =
				v4l2_subdev_get_try_format(sd, fh->pad, 0);
	const struct gc4053_mode *def_mode = &supported_modes[0];

	mutex_lock(&gc4053->mutex);
	/* Initialize try_fmt */
	try_fmt->width = def_mode->width;
	try_fmt->height = def_mode->height;
	try_fmt->code = def_mode->bus_fmt;
	try_fmt->field = V4L2_FIELD_NONE;

	mutex_unlock(&gc4053->mutex);
	/* No crop or compose */

	return 0;
}
#endif

static int gc4053_enum_frame_interval(struct v4l2_subdev *sd,
				      struct v4l2_subdev_pad_config *cfg,
				struct v4l2_subdev_frame_interval_enum *fie)
{
	struct gc4053 *gc4053 = to_gc4053(sd);

	if (fie->index >= gc4053->cfg_num)
		return -EINVAL;

	fie->code = supported_modes[fie->index].bus_fmt;
	fie->width = supported_modes[fie->index].width;
	fie->height = supported_modes[fie->index].height;
	fie->interval = supported_modes[fie->index].max_fps;
	fie->reserved[0] = supported_modes[fie->index].hdr_mode;
	return 0;
}

static const struct dev_pm_ops gc4053_pm_ops = {
	SET_RUNTIME_PM_OPS(gc4053_runtime_suspend,
			   gc4053_runtime_resume, NULL)
};

#ifdef CONFIG_VIDEO_V4L2_SUBDEV_API
static const struct v4l2_subdev_internal_ops gc4053_internal_ops = {
	.open = gc4053_open,
};
#endif

static const struct v4l2_subdev_core_ops gc4053_core_ops = {
	.s_power = gc4053_s_power,
	.ioctl = gc4053_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = gc4053_compat_ioctl32,
#endif
};

static const struct v4l2_subdev_video_ops gc4053_video_ops = {
	.s_stream = gc4053_s_stream,
	.g_frame_interval = gc4053_g_frame_interval,
	.s_frame_interval = gc4053_s_frame_interval,
};

static const struct v4l2_subdev_pad_ops gc4053_pad_ops = {
	.enum_mbus_code = gc4053_enum_mbus_code,
	.enum_frame_size = gc4053_enum_frame_sizes,
	.enum_frame_interval = gc4053_enum_frame_interval,
	.get_fmt = gc4053_get_fmt,
	.set_fmt = gc4053_set_fmt,
	.get_mbus_config = gc4053_g_mbus_config,
};

static const struct v4l2_subdev_ops gc4053_subdev_ops = {
	.core	= &gc4053_core_ops,
	.video	= &gc4053_video_ops,
	.pad	= &gc4053_pad_ops,
};

static int gc4053_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct gc4053 *gc4053 = container_of(ctrl->handler,
					     struct gc4053, ctrl_handler);
	struct i2c_client *client = gc4053->client;
	s64 max;
	int ret = 0;
	//int val = 0;

	/*Propagate change of current control to all related controls*/
	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		/*Update max exposure while meeting expected vblanking*/
		max = gc4053->cur_mode->height + ctrl->val - 4;
		__v4l2_ctrl_modify_range(gc4053->exposure,
					 gc4053->exposure->minimum,
					 max,
					 gc4053->exposure->step,
					 gc4053->exposure->default_value);
		break;
	}

	if (!pm_runtime_get_if_in_use(&client->dev))
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		/* 4 least significant bits of expsoure are fractional part */
		ret = gc4053_write_reg(gc4053->client, GC4053_REG_EXPOSURE_H,
				       GC4053_REG_VALUE_08BIT,
				       ctrl->val >> 8);
		ret |= gc4053_write_reg(gc4053->client, GC4053_REG_EXPOSURE_L,
					GC4053_REG_VALUE_08BIT,
					ctrl->val & 0xfe);
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		ret = gc4053_set_gain_reg(gc4053, ctrl->val);
		break;
	case V4L2_CID_VBLANK:
		gc4053->cur_vts = ctrl->val + gc4053->cur_mode->height;
		ret = gc4053_write_reg(gc4053->client, GC4053_REG_VTS_H,
				       GC4053_REG_VALUE_08BIT,
				       gc4053->cur_vts >> 8);
		ret |= gc4053_write_reg(gc4053->client, GC4053_REG_VTS_L,
					GC4053_REG_VALUE_08BIT,
					gc4053->cur_vts & 0xff);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = gc4053_enable_test_pattern(gc4053, ctrl->val);
		break;
	case V4L2_CID_HFLIP:
		if (ctrl->val)
			gc4053->flip |= GC4053_MIRROR_BIT_MASK;
		else
			gc4053->flip &= ~GC4053_MIRROR_BIT_MASK;
		ret = gc4053_set_flip(gc4053, gc4053->flip);
		break;
	case V4L2_CID_VFLIP:
		if (ctrl->val)
			gc4053->flip |= GC4053_FLIP_BIT_MASK;
		else
			gc4053->flip &= ~GC4053_FLIP_BIT_MASK;
		ret = gc4053_set_flip(gc4053, gc4053->flip);
		break;
	default:
		dev_warn(&client->dev, "%s Unhandled id:0x%x, val:0x%x\n",
			 __func__, ctrl->id, ctrl->val);
		break;
	}

	pm_runtime_put(&client->dev);

	return ret;
}

static const struct v4l2_ctrl_ops gc4053_ctrl_ops = {
	.s_ctrl = gc4053_set_ctrl,
};

static int gc4053_initialize_controls(struct gc4053 *gc4053)
{
	const struct gc4053_mode *mode;
	struct v4l2_ctrl_handler *handler;
	s64 exposure_max, vblank_def;
	u32 h_blank;
	int ret;

	handler = &gc4053->ctrl_handler;
	mode = gc4053->cur_mode;
	ret = v4l2_ctrl_handler_init(handler, 9);
	if (ret)
		return ret;
	handler->lock = &gc4053->mutex;

	gc4053->cur_link_freq = mode->link_freq_idx;
	gc4053->cur_pixel_rate = mode->pixel_rate;
	gc4053->cur_vts = mode->vts_def;

	mutex_lock(&gc4053->mutex);
	gc4053->link_freq = v4l2_ctrl_new_int_menu(handler, NULL, V4L2_CID_LINK_FREQ,
						   ARRAY_SIZE(link_freq_menu_items) - 1, 0,
						   link_freq_menu_items);
	__v4l2_ctrl_s_ctrl(gc4053->link_freq,
			   gc4053->cur_link_freq);

	gc4053->pixel_rate = v4l2_ctrl_new_std(handler, NULL, V4L2_CID_PIXEL_RATE,
			  0, GC4053_PIXEL_RATE_LINEAR, 1, GC4053_PIXEL_RATE_LINEAR);

	h_blank = mode->hts_def - mode->width;
	gc4053->hblank = v4l2_ctrl_new_std(handler, NULL, V4L2_CID_HBLANK,
					   h_blank, h_blank, 1, h_blank);
	if (gc4053->hblank)
		gc4053->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	vblank_def = mode->vts_def - mode->height;
	gc4053->vblank = v4l2_ctrl_new_std(handler, &gc4053_ctrl_ops,
					   V4L2_CID_VBLANK, vblank_def,
					   GC4053_VTS_MAX - mode->height,
					    1, vblank_def);

	exposure_max = mode->vts_def - 4;
	gc4053->exposure = v4l2_ctrl_new_std(handler, &gc4053_ctrl_ops,
					     V4L2_CID_EXPOSURE,
					     GC4053_EXPOSURE_MIN,
					     exposure_max,
					     GC4053_EXPOSURE_STEP,
					     mode->exp_def);

	gc4053->anal_gain = v4l2_ctrl_new_std(handler, &gc4053_ctrl_ops,
					      V4L2_CID_ANALOGUE_GAIN,
					      GC4053_GAIN_MIN,
					      GC4053_GAIN_MAX,
					      GC4053_GAIN_STEP,
					      GC4053_GAIN_DEFAULT);

	gc4053->test_pattern =
		v4l2_ctrl_new_std_menu_items(handler,
					     &gc4053_ctrl_ops,
				V4L2_CID_TEST_PATTERN,
				ARRAY_SIZE(gc4053_test_pattern_menu) - 1,
				0, 0, gc4053_test_pattern_menu);

	gc4053->h_flip = v4l2_ctrl_new_std(handler, &gc4053_ctrl_ops,
				V4L2_CID_HFLIP, 0, 1, 1, 0);

	gc4053->v_flip = v4l2_ctrl_new_std(handler, &gc4053_ctrl_ops,
				V4L2_CID_VFLIP, 0, 1, 1, 0);
	gc4053->flip = 0;
	if (handler->error) {
		ret = handler->error;
		dev_err(&gc4053->client->dev,
			"Failed to init controls(%d)\n", ret);
		goto err_free_handler;
	}

	gc4053->subdev.ctrl_handler = handler;
	gc4053->has_init_exp = false;
	mutex_unlock(&gc4053->mutex);

	return 0;

err_free_handler:
	mutex_unlock(&gc4053->mutex);
	v4l2_ctrl_handler_free(handler);

	return ret;
}

static int gc4053_check_sensor_id(struct gc4053 *gc4053,
				  struct i2c_client *client)
{
	struct device *dev = &gc4053->client->dev;
	u16 id = 0;
	u32 reg_H = 0;
	u32 reg_L = 0;
	int ret;

	if (gc4053->is_thunderboot) {
		dev_info(dev, "Enable thunderboot mode, skip sensor id check\n");
		return 0;
	}

	ret = gc4053_read_reg(client, GC4053_REG_CHIP_ID_H,
			      GC4053_REG_VALUE_08BIT, &reg_H);
	if (!ret)
		ret = gc4053_read_reg(client, GC4053_REG_CHIP_ID_L,
				      GC4053_REG_VALUE_08BIT, &reg_L);
	if (ret) {
		dev_err(dev, "read chip id failed: %d\n", ret);
		return ret;
	}

	id = ((reg_H << 8) & 0xff00) | (reg_L & 0xff);
	if (reg_H != (CHIP_ID >> 8) || reg_L != (CHIP_ID & 0xff)) {
		dev_err(dev, "Unexpected sensor id(%04x), ret(%d)\n", id, ret);
		return -ENODEV;
	}
	dev_info(dev, "detected gc%04x sensor\n", id);
	return 0;
}

static int gc4053_configure_regulators(struct gc4053 *gc4053)
{
	unsigned int i;

	for (i = 0; i < GC4053_NUM_SUPPLIES; i++)
		gc4053->supplies[i].supply = gc4053_supply_names[i];

	return devm_regulator_bulk_get(&gc4053->client->dev,
				       GC4053_NUM_SUPPLIES,
				       gc4053->supplies);
}

static int gc4053_probe(struct i2c_client *client,
			const struct i2c_device_id *id)
{
	struct device *dev = &client->dev;
	struct device_node *node = dev->of_node;
	struct gc4053 *gc4053;
	struct v4l2_subdev *sd;
	char facing[2];
	int ret;
	const char *sync_mode_name = NULL;

	dev_info(dev, "driver version: %02x.%02x.%02x\n",
		 DRIVER_VERSION >> 16,
		 (DRIVER_VERSION & 0xff00) >> 8,
		 DRIVER_VERSION & 0x00ff);

	gc4053 = devm_kzalloc(dev, sizeof(*gc4053), GFP_KERNEL);
	if (!gc4053)
		return -ENOMEM;

	ret = of_property_read_u32(node, RKMODULE_CAMERA_MODULE_INDEX,
				   &gc4053->module_index);
	if (ret) {
		dev_err(dev, "could not get module index!\n");
		return ret;
	}

	ret = of_property_read_string(node, RKMODULE_CAMERA_MODULE_FACING,
				      &gc4053->module_facing);
	if (ret) {
		dev_err(dev, "could not get module facing!\n");
		return ret;
	}

	ret = of_property_read_string(node, RKMODULE_CAMERA_MODULE_NAME,
				      &gc4053->module_name);
	if (ret) {
		dev_err(dev, "could not get module name!\n");
		return ret;
	}

	ret = of_property_read_string(node, RKMODULE_CAMERA_LENS_NAME,
				      &gc4053->len_name);
	if (ret) {
		dev_err(dev, "could not get lens name!\n");
		return ret;
	}

	ret = of_property_read_string(node, RKMODULE_CAMERA_SYNC_MODE,
				      &sync_mode_name);
	if (ret) {
		gc4053->sync_mode = NO_SYNC_MODE;
		dev_err(dev, "could not get sync mode!\n");
	} else {
		if (strcmp(sync_mode_name, RKMODULE_EXTERNAL_MASTER_MODE) == 0) {
			gc4053->sync_mode = EXTERNAL_MASTER_MODE;
			dev_info(dev, "sync_mode = [EXTERNAL_MASTER_MODE]\n");
		} else if (strcmp(sync_mode_name, RKMODULE_INTERNAL_MASTER_MODE) == 0) {
			gc4053->sync_mode = INTERNAL_MASTER_MODE;
			dev_info(dev, "sync_mode = [INTERNAL_MASTER_MODE]\n");
		} else if (strcmp(sync_mode_name, RKMODULE_SLAVE_MODE) == 0) {
			gc4053->sync_mode = SLAVE_MODE;
			dev_info(dev, "sync_mode = [SLAVE_MODE]\n");
		} else if (strcmp(sync_mode_name, RKMODULE_SOFT_SYNC_MODE) == 0) {
			gc4053->sync_mode = SOFT_SYNC_MODE;
			dev_info(dev, "sync_mode = [SOFT_SYNC_MODE]\n");
		} else {
			gc4053->sync_mode = NO_SYNC_MODE;
			dev_info(dev, "sync_mode = [NO_SYNC_MODE]\n");
		}
	}

	gc4053->is_thunderboot = IS_ENABLED(CONFIG_VIDEO_ROCKCHIP_THUNDER_BOOT_ISP);

	gc4053->client = client;
	gc4053->cfg_num = ARRAY_SIZE(supported_modes);
	gc4053->cur_mode = &supported_modes[0];

	gc4053->xvclk = devm_clk_get(dev, "xvclk");
	if (IS_ERR(gc4053->xvclk)) {
		dev_err(dev, "Failed to get xvclk\n");
		return -EINVAL;
	}

	gc4053->pwren_gpio = devm_gpiod_get(dev, "pwren",
			gc4053->is_thunderboot ? GPIOD_ASIS : GPIOD_OUT_LOW);
	if (IS_ERR(gc4053->pwren_gpio))
		dev_warn(dev, "Failed to get pwren-gpios\n");

	gc4053->reset_gpio = devm_gpiod_get(dev, "reset",
			gc4053->is_thunderboot ? GPIOD_ASIS : GPIOD_OUT_LOW);
	if (IS_ERR(gc4053->reset_gpio))
		dev_warn(dev, "Failed to get reset-gpios\n");

	gc4053->pwdn_gpio = devm_gpiod_get(dev, "pwdn",
			gc4053->is_thunderboot ? GPIOD_ASIS : GPIOD_OUT_LOW);
	if (IS_ERR(gc4053->pwdn_gpio))
		dev_warn(dev, "Failed to get pwdn-gpios\n");

	gc4053->pinctrl = devm_pinctrl_get(dev);
	if (!IS_ERR(gc4053->pinctrl)) {
		gc4053->pins_default =
			pinctrl_lookup_state(gc4053->pinctrl,
					     OF_CAMERA_PINCTRL_STATE_DEFAULT);
		if (IS_ERR(gc4053->pins_default))
			dev_err(dev, "could not get default pinstate\n");

		gc4053->pins_sleep =
			pinctrl_lookup_state(gc4053->pinctrl,
					     OF_CAMERA_PINCTRL_STATE_SLEEP);
		if (IS_ERR(gc4053->pins_sleep))
			dev_err(dev, "could not get sleep pinstate\n");
	} else {
		dev_err(dev, "no pinctrl\n");
	}

	ret = gc4053_configure_regulators(gc4053);
	if (ret) {
		dev_err(dev, "Failed to get power regulators\n");
		return ret;
	}

	mutex_init(&gc4053->mutex);

	sd = &gc4053->subdev;
	v4l2_i2c_subdev_init(sd, client, &gc4053_subdev_ops);
	ret = gc4053_initialize_controls(gc4053);
	if (ret)
		goto err_destroy_mutex;

	ret = __gc4053_power_on(gc4053);
	if (ret)
		goto err_free_handler;

	usleep_range(3000, 4000);

	ret = gc4053_check_sensor_id(gc4053, client);
	if (ret)
		goto err_power_off;

#ifdef CONFIG_VIDEO_V4L2_SUBDEV_API
	sd->internal_ops = &gc4053_internal_ops;
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE |
		     V4L2_SUBDEV_FL_HAS_EVENTS;
#endif
#if defined(CONFIG_MEDIA_CONTROLLER)
	gc4053->pad.flags = MEDIA_PAD_FL_SOURCE;
	sd->entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ret = media_entity_pads_init(&sd->entity, 1, &gc4053->pad);
	if (ret < 0)
		goto err_power_off;
#endif

	memset(facing, 0, sizeof(facing));
	if (strcmp(gc4053->module_facing, "back") == 0)
		facing[0] = 'b';
	else
		facing[0] = 'f';

	snprintf(sd->name, sizeof(sd->name), "m%02d_%s_%s %s",
		 gc4053->module_index, facing,
		 GC4053_NAME, dev_name(sd->dev));
	ret = v4l2_async_register_subdev_sensor_common(sd);
	if (ret) {
		dev_err(dev, "v4l2 async register subdev failed\n");
		goto err_clean_entity;
	}

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	if (gc4053->is_thunderboot)
		pm_runtime_get_sync(dev);
	else
		pm_runtime_idle(dev);

	return 0;

err_clean_entity:
#if defined(CONFIG_MEDIA_CONTROLLER)
	media_entity_cleanup(&sd->entity);
#endif
err_power_off:
	__gc4053_power_off(gc4053);
err_free_handler:
	v4l2_ctrl_handler_free(&gc4053->ctrl_handler);
err_destroy_mutex:
	mutex_destroy(&gc4053->mutex);

	return ret;
}

static int gc4053_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct gc4053 *gc4053 = to_gc4053(sd);

	v4l2_async_unregister_subdev(sd);
#if defined(CONFIG_MEDIA_CONTROLLER)
	media_entity_cleanup(&sd->entity);
#endif
	v4l2_ctrl_handler_free(&gc4053->ctrl_handler);
	mutex_destroy(&gc4053->mutex);

	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		__gc4053_power_off(gc4053);
	pm_runtime_set_suspended(&client->dev);

	return 0;
}

#if IS_ENABLED(CONFIG_OF)
static const struct of_device_id gc4053_of_match[] = {
	{ .compatible = "galaxycore,gc4053" },
	{},
};
MODULE_DEVICE_TABLE(of, gc4053_of_match);
#endif

static const struct i2c_device_id gc4053_match_id[] = {
	{ "gc4053", 0 },
	{ },
};

static struct i2c_driver gc4053_i2c_driver = {
	.driver = {
		.name = GC4053_NAME,
		.pm = &gc4053_pm_ops,
		.of_match_table = of_match_ptr(gc4053_of_match),
	},
	.probe		= &gc4053_probe,
	.remove		= &gc4053_remove,
	.id_table	= gc4053_match_id,
};

static int __init sensor_mod_init(void)
{
	return i2c_add_driver(&gc4053_i2c_driver);
}

static void __exit sensor_mod_exit(void)
{
	i2c_del_driver(&gc4053_i2c_driver);
}

#if defined(CONFIG_VIDEO_ROCKCHIP_THUNDER_BOOT_ISP) && !defined(CONFIG_INITCALL_ASYNC)
subsys_initcall(sensor_mod_init);
#else
device_initcall_sync(sensor_mod_init);
#endif
module_exit(sensor_mod_exit);

MODULE_DESCRIPTION("galaxycore gc4053 sensor driver");
MODULE_AUTHOR("chad.ma <chad.ma@rock-chips.com>");
MODULE_LICENSE("GPL");
