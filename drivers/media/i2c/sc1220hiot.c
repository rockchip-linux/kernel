// SPDX-License-Identifier: GPL-2.0
/*
 * sc1220hiot driver
 *
 * Copyright (C) 2026 Rockchip Electronics Co., Ltd.
 *
 * V0.0X01.0X01 first version

 */

//#define DEBUG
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
#include <media/v4l2-fwnode.h>
#include <linux/of_graph.h>
#include <linux/pinctrl/consumer.h>
#include "../platform/rockchip/isp/rkisp_tb_helper.h"
#include "cam-tb-setup.h"
#include "cam-sleep-wakeup.h"

#define DRIVER_VERSION			KERNEL_VERSION(0, 0x01, 0x00)

#ifndef V4L2_CID_DIGITAL_GAIN
#define V4L2_CID_DIGITAL_GAIN		V4L2_CID_GAIN
#endif

#define SC1220HIOT_BITS_PER_SAMPLE	10
#define SC1220HIOT_LINK_FREQ_720		720000000	/* 1440Mbps per lane*/
#define SC1220HIOT_LINK_FREQ_1128		1128000000	/* 2256Mbps per lane*/

#define SC1220HIOT_MAX_LINK_FREQ		SC1220HIOT_LINK_FREQ_1128

#define OF_CAMERA_HDR_MODE		"rockchip,camera-hdr-mode"

#define SC1220HIOT_XVCLK_FREQ		24000000

#define CHIP_ID				    0xb787
#define SC1220HIOT_REG_CHIP_ID		0x3107

#define SC1220HIOT_REG_MIPI_CTRL		0x3019
#define SC1220HIOT_MIPI_CTRL_ON		0x00
#define SC1220HIOT_MIPI_CTRL_OFF		0xff
#define SC1220HIOT_REG_CTRL_MODE		0x0100
#define SC1220HIOT_MODE_SW_STANDBY		0x0
#define SC1220HIOT_MODE_STREAMING		BIT(0)

#define SC1220HIOT_REG_EXPOSURE_H		0x3e00
#define SC1220HIOT_REG_EXPOSURE_M		0x3e01
#define SC1220HIOT_REG_EXPOSURE_L		0x3e02
#define SC1220HIOT_REG_SEXPOSURE_H		0x3e22
#define SC1220HIOT_REG_SEXPOSURE_M		0x3e04
#define SC1220HIOT_REG_SEXPOSURE_L		0x3e05
#define	SC1220HIOT_EXPOSURE_MIN		    4
#define	SC1220HIOT_EXPOSURE_STEP		1
#define SC1220HIOT_VTS_MAX			    0xfffff0

#define SC1220HIOT_REG_DIG_GAIN		    0x3e06
#define SC1220HIOT_REG_DIG_FINE_GAIN	0x3e07
#define SC1220HIOT_REG_DIG_FINE_GAIN_L	0x3e2c

#define SC1220HIOT_REG_ANA_GAIN		    0x3e08
#define SC1220HIOT_REG_ANA_FINE_GAIN	0x3e09

#define SC1220HIOT_REG_SDIG_GAIN		0x3e10
#define SC1220HIOT_REG_SDIG_FINE_GAIN	0x3e11
#define SC1220HIOT_REG_SDIG_FINE_GAIN_L	0x3e3c

#define SC1220HIOT_REG_SANA_GAIN		0x3e12
#define SC1220HIOT_REG_SANA_FINE_GAIN	0x3e13

#define SC1220HIOT_GAIN_MIN		    0x80
#define SC1220HIOT_GAIN_MAX		    131072   //64 * 16 * 128	 (131072)
#define SC1220HIOT_GAIN_STEP		    1
#define SC1220HIOT_GAIN_DEFAULT		0x80
#define SC1220HIOT_LGAIN			    0
#define SC1220HIOT_SGAIN			    1

#define SC1220HIOT_REG_GROUP_HOLD		0x3800
#define SC1220HIOT_GROUP_HOLD_START	0x00
#define SC1220HIOT_GROUP_HOLD_END		0x30

#define SC1220HIOT_REG_PLL1        0x36e9
#define SC1220HIOT_REG_PLL2        0x37f9
#define SC1220HIOT_PLL_BIT_MASK	   BIT(7)

#define SC1220HIOT_REG_VTS_H		0x326d
#define SC1220HIOT_REG_VTS_M		0x320e
#define SC1220HIOT_REG_VTS_L		0x320f

#define SC1220HIOT_FLIP_MIRROR_REG		0x3221
#define SC1220HIOT_FLIP_MIRROR_REG1		0x3227

#define SC1220HIOT_FETCH_EXP_H(VAL)	(((VAL) >> 16) & 0xFF)
#define SC1220HIOT_FETCH_EXP_M(VAL)	(((VAL) >> 8) & 0xFF)
#define SC1220HIOT_FETCH_EXP_L(VAL)	((VAL) & 0xFF)

#define SC1220HIOT_FETCH_MIRROR(VAL, ENABLE)	(ENABLE ? VAL | 0x06 : VAL & 0xf9)
#define SC1220HIOT_FETCH_FLIP(VAL, ENABLE)		(ENABLE ? VAL | 0x60 : VAL & 0x9f)

#define SC1220HIOT_FETCH_BIT0(VAL, ENABLE)    (ENABLE ? (VAL | 0x01) : (VAL & 0xFE))
#define SC1220HIOT_FETCH_BIT1(VAL, ENABLE)    (ENABLE ? (VAL | 0x02) : (VAL & 0xFD))

#define REG_DELAY			0xFFFE
#define REG_NULL			0xFFFF

#define SC1220HIOT_REG_VALUE_08BIT		1
#define SC1220HIOT_REG_VALUE_16BIT		2
#define SC1220HIOT_REG_VALUE_24BIT		3

#define OF_CAMERA_PINCTRL_STATE_DEFAULT	"rockchip,camera_default"
#define OF_CAMERA_PINCTRL_STATE_SLEEP	"rockchip,camera_sleep"
#define SC1220HIOT_NAME			"sc1220hiot"

static const char * const sc1220hiot_supply_names[] = {
	"avdd",		/* Analog power */
	"dovdd",	/* Digital I/O power */
	"dvdd",		/* Digital core power */
};

#define SC1220HIOT_NUM_SUPPLIES ARRAY_SIZE(sc1220hiot_supply_names)

struct regval {
	u16 addr;
	u8 val;
};

struct sc1220hiot_mode {
	u32 bus_fmt;
	u32 width;
	u32 height;
	struct v4l2_fract max_fps;
	u32 hts_def;
	u32 vts_def;
	u32 exp_def;
	const struct regval *global_reg_list;
	const struct regval *reg_list;
	u32 hdr_mode;
	u32 mclk;
	u32 link_freq_idx;
	u32 vc[PAD_MAX];
	u8 bpp;
	u32 lanes;
};

struct sc1220hiot {
	struct i2c_client	*client;
	struct clk		*xvclk;
	struct gpio_desc	*reset_gpio;
	struct gpio_desc	*pwdn_gpio;
	struct regulator_bulk_data supplies[SC1220HIOT_NUM_SUPPLIES];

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
	struct v4l2_ctrl	*test_pattern;
	struct mutex		mutex;
	struct v4l2_fract	cur_fps;
	bool			streaming;
	bool			power_on;
	const struct sc1220hiot_mode *supported_modes;
	const struct sc1220hiot_mode *cur_mode;
	u32			cfg_num;
	u32			module_index;
	const char		*module_facing;
	const char		*module_name;
	const char		*lens_name;
	u32			standby_hw;
	u32			cur_vts;
	bool			has_init_exp;
	bool			is_thunderboot;
	bool			is_thunderboot_ng;
	bool			is_tb_ref_held;
	bool			is_regulators_enabled;
	bool			is_first_streamoff;
	bool			is_standby;
	struct preisp_hdrae_exp_s init_hdrae_exp;
	struct cam_sw_info *cam_sw_inf;
	struct v4l2_fwnode_endpoint bus_cfg;
	enum rkmodule_sync_mode	sync_mode;
};

#define to_sc1220hiot(sd) container_of(sd, struct sc1220hiot, subdev)

static const struct regval sc1220hiot_global_4lane_regs[] = {
	{REG_NULL, 0x00},
};

/*
 * Xclk 24Mhz
 * max_framerate 30fps
 * mipi_datarate per lane 1440Mbps, 4lane
 * linear: 4096x3072
 * Cleaned_0x01_FT_SC1220HIoT_Summing_24Mclk_4096x3072_1440Mbps_30.001fps_dphy_4lane_10bit
 */
static const struct regval sc1220hiot_linear_10_4096x3072_30fps_4lane_regs[] = {
	{0x0103, 0x01},
	{0x0100, 0x00},
	{0x36e9, 0x80},
	{0x37f9, 0x80},
	{0x1d00, 0x5c},
	{0x1d80, 0x48},
	{0x1de8, 0x04},
	{0x1de9, 0x2b},
	{0x1dea, 0x04},
	{0x1deb, 0x2b},
	{0x1dec, 0x11},
	{0x1ded, 0xbb},
	{0x1dee, 0x11},
	{0x1def, 0xbb},
	{0x1e01, 0x13},
	{0x1e02, 0x39},
	{0x1e03, 0x27},
	{0x1e04, 0x5a},
	{0x1e05, 0x4e},
	{0x1e06, 0x49},
	{0x1e07, 0x46},
	{0x1e08, 0x44},
	{0x1e09, 0x44},
	{0x1e0a, 0x44},
	{0x1e0b, 0x08},
	{0x1e0c, 0x00},
	{0x1e0d, 0x08},
	{0x1e0e, 0x18},
	{0x1e0f, 0x38},
	{0x1e10, 0x78},
	{0x1e11, 0x7a},
	{0x1e12, 0x7c},
	{0x1e13, 0x7f},
	{0x1e14, 0x40},
	{0x1e15, 0x44},
	{0x1e16, 0x44},
	{0x1e17, 0x44},
	{0x1e18, 0x04},
	{0x1e1a, 0x13},
	{0x1e1b, 0x47},
	{0x1e1c, 0x1f},
	{0x1e1d, 0x5c},
	{0x1e1e, 0x4e},
	{0x1e1f, 0x49},
	{0x1e20, 0x46},
	{0x1e21, 0x44},
	{0x1e22, 0x44},
	{0x1e23, 0x44},
	{0x1e24, 0x08},
	{0x1e25, 0x00},
	{0x1e26, 0x08},
	{0x1e27, 0x18},
	{0x1e28, 0x38},
	{0x1e29, 0x78},
	{0x1e2a, 0x7a},
	{0x1e2b, 0x7c},
	{0x1e2c, 0x7f},
	{0x1e2d, 0x40},
	{0x1e2e, 0x44},
	{0x1e2f, 0x44},
	{0x1e30, 0x44},
	{0x1e31, 0x04},
	{0x1e33, 0x13},
	{0x1e34, 0x39},
	{0x1e35, 0x27},
	{0x1e36, 0x5a},
	{0x1e37, 0x4e},
	{0x1e38, 0x49},
	{0x1e39, 0x46},
	{0x1e3a, 0x44},
	{0x1e3b, 0x44},
	{0x1e3c, 0x44},
	{0x1e3d, 0x08},
	{0x1e3e, 0x00},
	{0x1e3f, 0x08},
	{0x1e40, 0x18},
	{0x1e41, 0x38},
	{0x1e42, 0x78},
	{0x1e43, 0x7a},
	{0x1e44, 0x7c},
	{0x1e45, 0x7f},
	{0x1e46, 0x40},
	{0x1e47, 0x44},
	{0x1e48, 0x44},
	{0x1e49, 0x44},
	{0x1e4a, 0x04},
	{0x1e4c, 0x13},
	{0x1e4d, 0x47},
	{0x1e4e, 0x1f},
	{0x1e4f, 0x5c},
	{0x1e50, 0x4e},
	{0x1e51, 0x49},
	{0x1e52, 0x46},
	{0x1e53, 0x44},
	{0x1e54, 0x44},
	{0x1e55, 0x44},
	{0x1e56, 0x08},
	{0x1e57, 0x00},
	{0x1e58, 0x08},
	{0x1e59, 0x18},
	{0x1e5a, 0x38},
	{0x1e5b, 0x78},
	{0x1e5c, 0x7a},
	{0x1e5d, 0x7c},
	{0x1e5e, 0x7f},
	{0x1e5f, 0x40},
	{0x1e60, 0x44},
	{0x1e61, 0x44},
	{0x1e62, 0x44},
	{0x1e63, 0x04},
	{0x1e65, 0x13},
	{0x1e66, 0x39},
	{0x1e67, 0x27},
	{0x1e68, 0x5a},
	{0x1e69, 0x4e},
	{0x1e6a, 0x49},
	{0x1e6b, 0x46},
	{0x1e6c, 0x44},
	{0x1e6d, 0x44},
	{0x1e6e, 0x44},
	{0x1e6f, 0x08},
	{0x1e70, 0x00},
	{0x1e71, 0x08},
	{0x1e72, 0x18},
	{0x1e73, 0x38},
	{0x1e74, 0x78},
	{0x1e75, 0x7a},
	{0x1e76, 0x7c},
	{0x1e77, 0x7f},
	{0x1e78, 0x40},
	{0x1e79, 0x44},
	{0x1e7a, 0x44},
	{0x1e7b, 0x44},
	{0x1e7c, 0x04},
	{0x1e7e, 0x13},
	{0x1e7f, 0x47},
	{0x1e80, 0x1f},
	{0x1e81, 0x5c},
	{0x1e82, 0x4e},
	{0x1e83, 0x49},
	{0x1e84, 0x46},
	{0x1e85, 0x44},
	{0x1e86, 0x44},
	{0x1e87, 0x44},
	{0x1e88, 0x08},
	{0x1e89, 0x00},
	{0x1e8a, 0x08},
	{0x1e8b, 0x18},
	{0x1e8c, 0x38},
	{0x1e8d, 0x78},
	{0x1e8e, 0x7a},
	{0x1e8f, 0x7c},
	{0x1e90, 0x7f},
	{0x1e91, 0x40},
	{0x1e92, 0x44},
	{0x1e93, 0x44},
	{0x1e94, 0x44},
	{0x1e95, 0x04},
	{0x1e97, 0x13},
	{0x1e98, 0x39},
	{0x1e99, 0x27},
	{0x1e9a, 0x5a},
	{0x1e9b, 0x4e},
	{0x1e9c, 0x49},
	{0x1e9d, 0x46},
	{0x1e9e, 0x44},
	{0x1e9f, 0x44},
	{0x1ea0, 0x44},
	{0x1ea1, 0x08},
	{0x1ea2, 0x00},
	{0x1ea3, 0x08},
	{0x1ea4, 0x18},
	{0x1ea5, 0x38},
	{0x1ea6, 0x78},
	{0x1ea7, 0x7a},
	{0x1ea8, 0x7c},
	{0x1ea9, 0x7f},
	{0x1eaa, 0x40},
	{0x1eab, 0x44},
	{0x1eac, 0x44},
	{0x1ead, 0x44},
	{0x1eae, 0x04},
	{0x1eb0, 0x13},
	{0x1eb1, 0x47},
	{0x1eb2, 0x1f},
	{0x1eb3, 0x5c},
	{0x1eb4, 0x4e},
	{0x1eb5, 0x49},
	{0x1eb6, 0x46},
	{0x1eb7, 0x44},
	{0x1eb8, 0x44},
	{0x1eb9, 0x44},
	{0x1eba, 0x08},
	{0x1ebb, 0x00},
	{0x1ebc, 0x08},
	{0x1ebd, 0x18},
	{0x1ebe, 0x38},
	{0x1ebf, 0x78},
	{0x1ec0, 0x7a},
	{0x1ec1, 0x7c},
	{0x1ec2, 0x7f},
	{0x1ec3, 0x40},
	{0x1ec4, 0x44},
	{0x1ec5, 0x44},
	{0x1ec6, 0x44},
	{0x1ec7, 0x04},
	{0x1ec9, 0x00},
	{0x1eca, 0x00},
	{0x1ecb, 0x00},
	{0x1ecc, 0x00},
	{0x1ecd, 0x00},
	{0x1ece, 0x00},
	{0x1ecf, 0x00},
	{0x1ed0, 0x00},
	{0x1ed1, 0x00},
	{0x1ed2, 0x00},
	{0x1ed3, 0x08},
	{0x1ed4, 0x00},
	{0x1ed5, 0x08},
	{0x1ed6, 0x18},
	{0x1ed7, 0x38},
	{0x1ed8, 0x78},
	{0x1ed9, 0x7a},
	{0x1eda, 0x7c},
	{0x1edb, 0x7f},
	{0x1edc, 0x40},
	{0x1edd, 0x44},
	{0x1ede, 0x44},
	{0x1edf, 0x44},
	{0x1ee0, 0x04},
	{0x1ee2, 0x40},
	{0x1ee3, 0x40},
	{0x1ee4, 0x40},
	{0x1ee5, 0x40},
	{0x1ee6, 0x40},
	{0x1ee7, 0x40},
	{0x1ee8, 0x40},
	{0x1ee9, 0x40},
	{0x1eea, 0x40},
	{0x1eeb, 0x40},
	{0x1eec, 0x08},
	{0x1eed, 0x00},
	{0x1eee, 0x08},
	{0x1eef, 0x18},
	{0x1ef0, 0x38},
	{0x1ef1, 0x78},
	{0x1ef2, 0x7f},
	{0x1ef3, 0x7f},
	{0x1ef4, 0x7f},
	{0x1ef5, 0x40},
	{0x1ef6, 0x44},
	{0x1ef7, 0x44},
	{0x1ef8, 0x44},
	{0x1ef9, 0x04},
	{0x2089, 0x00},
	{0x220a, 0x0f},
	{0x2284, 0x08},
	{0x2285, 0x04},
	{0x22a9, 0x01},
	{0x22aa, 0x04},
	{0x22ab, 0x08},
	{0x2330, 0x24},
	{0x2384, 0x08},
	{0x2385, 0x04},
	{0x23a0, 0x01},
	{0x23a1, 0x04},
	{0x23a2, 0x08},
	{0x2420, 0x00},
	{0x2421, 0xff},
	{0x242e, 0x00},
	{0x242f, 0xff},
	{0x2530, 0x00},
	{0x2531, 0xff},
	{0x253e, 0x00},
	{0x253f, 0xff},
	{0x2c00, 0x92},
	{0x2c02, 0x00},
	{0x2c03, 0x01},
	{0x2c04, 0x01},
	{0x2c05, 0x01},
	{0x2c06, 0x01},
	{0x2c07, 0x02},
	{0x2c08, 0x02},
	{0x2c09, 0x00},
	{0x2c0a, 0x03},
	{0x2c0b, 0x04},
	{0x2c0c, 0x04},
	{0x2c0d, 0x06},
	{0x2c0e, 0x07},
	{0x2c0f, 0x08},
	{0x2c10, 0x01},
	{0x2c11, 0x05},
	{0x2c12, 0x07},
	{0x2c13, 0x09},
	{0x2c14, 0x0b},
	{0x2c15, 0x0d},
	{0x2c16, 0x11},
	{0x2c17, 0x01},
	{0x2c18, 0x07},
	{0x2c19, 0x0a},
	{0x2c1a, 0x0d},
	{0x2c1b, 0x10},
	{0x2c1c, 0x13},
	{0x2c1d, 0x18},
	{0x2c1e, 0x02},
	{0x2c1f, 0x09},
	{0x2c20, 0x0d},
	{0x2c21, 0x10},
	{0x2c22, 0x14},
	{0x2c23, 0x18},
	{0x2c24, 0x1e},
	{0x2c25, 0x02},
	{0x2c26, 0x0a},
	{0x2c27, 0x0e},
	{0x2c28, 0x11},
	{0x2c29, 0x16},
	{0x2c2a, 0x1a},
	{0x2c2b, 0x21},
	{0x2c2c, 0x02},
	{0x2c2d, 0x0b},
	{0x2c2e, 0x0f},
	{0x2c2f, 0x12},
	{0x2c30, 0x17},
	{0x2c31, 0x1b},
	{0x2c32, 0x22},
	{0x2c33, 0x1c},
	{0x2c34, 0x1b},
	{0x2c35, 0x0c},
	{0x2c36, 0x16},
	{0x2c37, 0x16},
	{0x2c38, 0x16},
	{0x2c39, 0x16},
	{0x2c3a, 0x11},
	{0x2c3b, 0x1a},
	{0x2c3c, 0x16},
	{0x2c3d, 0x14},
	{0x2c3e, 0x14},
	{0x2c3f, 0x14},
	{0x2c40, 0x14},
	{0x2c41, 0x16},
	{0x2c42, 0x11},
	{0x2c43, 0x0d},
	{0x2c44, 0x0e},
	{0x2c45, 0x0e},
	{0x2c46, 0x0e},
	{0x2c47, 0x0e},
	{0x2c48, 0x1a},
	{0x2c49, 0x1a},
	{0x2c4a, 0x15},
	{0x2c4b, 0x14},
	{0x2c4c, 0x14},
	{0x2c4d, 0x14},
	{0x2c4e, 0x14},
	{0x2c63, 0xfc},
	{0x2f01, 0xa0},
	{0x2f02, 0x90},
	{0x2f03, 0xa0},
	{0x2f04, 0xa0},
	{0x2f05, 0x00},
	{0x2f06, 0x18},
	{0x2f07, 0x78},
	{0x2f08, 0x44},
	{0x2f09, 0x04},
	{0x2f0b, 0x80},
	{0x2f0c, 0x80},
	{0x2f0d, 0x80},
	{0x2f0e, 0x80},
	{0x2f0f, 0x00},
	{0x2f10, 0x18},
	{0x2f11, 0x78},
	{0x2f12, 0x44},
	{0x2f13, 0x04},
	{0x2f15, 0x80},
	{0x2f16, 0x80},
	{0x2f17, 0x80},
	{0x2f18, 0x80},
	{0x2f19, 0x00},
	{0x2f1a, 0x18},
	{0x2f1b, 0x78},
	{0x2f1c, 0x44},
	{0x2f1d, 0x04},
	{0x2f29, 0x37},
	{0x2f2a, 0x37},
	{0x2f2b, 0x37},
	{0x2f2c, 0x58},
	{0x2f2d, 0x00},
	{0x2f3a, 0x18},
	{0x2f3b, 0x78},
	{0x2f3c, 0x44},
	{0x2f3d, 0x04},
	{0x2fb6, 0x0a},
	{0x2fb7, 0x0a},
	{0x2fb8, 0x0a},
	{0x2fb9, 0x0a},
	{0x2fba, 0x0c},
	{0x2fbb, 0x12},
	{0x2fbc, 0x18},
	{0x2fbd, 0x18},
	{0x2fbe, 0x18},
	{0x2fbf, 0x18},
	{0x2fc0, 0x08},
	{0x2fc1, 0x00},
	{0x2fc2, 0x08},
	{0x2fc3, 0x0c},
	{0x2fc4, 0x38},
	{0x2fc5, 0x7a},
	{0x2fc6, 0x7c},
	{0x2fc7, 0x7e},
	{0x2fc8, 0x7f},
	{0x2fc9, 0x40},
	{0x2fca, 0x44},
	{0x2fcb, 0x44},
	{0x2fcc, 0x44},
	{0x2fcd, 0x04},
	{0x2fcf, 0x00},
	{0x2fd0, 0x00},
	{0x2fd1, 0x00},
	{0x2fd2, 0x00},
	{0x2fd3, 0x00},
	{0x2fd4, 0x00},
	{0x2fd5, 0x00},
	{0x2fd6, 0x00},
	{0x2fd7, 0x00},
	{0x2fd8, 0x00},
	{0x2fd9, 0x08},
	{0x2fda, 0x18},
	{0x2fdb, 0x38},
	{0x2fdc, 0x78},
	{0x2fdd, 0x00},
	{0x2fde, 0x08},
	{0x2fdf, 0x18},
	{0x2fe0, 0x38},
	{0x2fe1, 0x78},
	{0x2fe2, 0x00},
	{0x2fe3, 0x00},
	{0x2fe4, 0x44},
	{0x2fe5, 0x44},
	{0x2fe6, 0x04},
	{0x2fe8, 0x10},
	{0x2fe9, 0x10},
	{0x2fea, 0x10},
	{0x2feb, 0x10},
	{0x2fec, 0x10},
	{0x2fed, 0x10},
	{0x2fee, 0x10},
	{0x2fef, 0x10},
	{0x2ff0, 0x10},
	{0x2ff1, 0x10},
	{0x2ff2, 0x08},
	{0x2ff3, 0x18},
	{0x2ff4, 0x38},
	{0x2ff5, 0x78},
	{0x2ff6, 0x00},
	{0x2ff7, 0x08},
	{0x2ff8, 0x18},
	{0x2ff9, 0x38},
	{0x2ffa, 0x78},
	{0x2ffb, 0x00},
	{0x2ffc, 0x00},
	{0x2ffd, 0x44},
	{0x2ffe, 0x44},
	{0x2fff, 0x04},
	{0x3018, 0x7a},
	{0x301f, 0x01},
	{0x302b, 0xb0},
	{0x302d, 0xfb},
	{0x3031, 0x0a},
	{0x3036, 0x3e},
	{0x3037, 0x60},
	{0x3039, 0x00},
	{0x3208, 0x10},
	{0x3209, 0x00},
	{0x320a, 0x0c},
	{0x320b, 0x00},
	{0x320c, 0x02},
	{0x320d, 0x32},
	{0x320e, 0x0c},
	{0x320f, 0x80},
	{0x3211, 0x10},
	{0x3213, 0x10},
	{0x3214, 0x22},
	{0x3215, 0x22},
	{0x3220, 0x22},
	{0x3223, 0xd4},
	{0x3225, 0x00},
	{0x3240, 0x00},
	{0x3241, 0x60},
	{0x3242, 0x00},
	{0x3243, 0x6f},
	{0x3248, 0x00},
	{0x3249, 0x5f},
	{0x3250, 0xc0},
	{0x3253, 0x48},
	{0x325b, 0x40},
	{0x325f, 0x60},
	{0x3270, 0x18},
	{0x3271, 0x90},
	{0x3272, 0x18},
	{0x3273, 0x9f},
	{0x3280, 0x00},
	{0x3285, 0x00},
	{0x329d, 0x88},
	{0x32c0, 0x8f},
	{0x32d1, 0x50},
	{0x3301, 0x0a},
	{0x3302, 0x38},
	{0x3304, 0x38},
	{0x3306, 0x48},
	{0x3307, 0x04},
	{0x3309, 0x50},
	{0x330b, 0x98},
	{0x330e, 0x24},
	{0x330f, 0x01},
	{0x3310, 0x01},
	{0x3317, 0x04},
	{0x3318, 0x02},
	{0x331e, 0x29},
	{0x331f, 0x41},
	{0x3328, 0x08},
	{0x3329, 0x10},
	{0x332e, 0x00},
	{0x3333, 0x12},
	{0x3334, 0x40},
	{0x3347, 0x05},
	{0x334c, 0x10},
	{0x335d, 0x64},
	{0x3362, 0xf2},
	{0x336d, 0x03},
	{0x33a6, 0x00},
	{0x33af, 0x24},
	{0x33b2, 0x60},
	{0x33b3, 0x40},
	{0x341b, 0x04},
	{0x3428, 0x04},
	{0x3433, 0x41},
	{0x3471, 0x10},
	{0x3473, 0x26},
	{0x3484, 0x10},
	{0x34ba, 0x16},
	{0x34c6, 0x04},
	{0x34cb, 0xc1},
	{0x3556, 0xa7},
	{0x35d5, 0x80},
	{0x35d6, 0x3f},
	{0x35e6, 0x40},
	{0x35e8, 0xff},
	{0x3600, 0xd2},
	{0x3601, 0x13},
	{0x3602, 0x01},
	{0x3616, 0x0c},
	{0x3632, 0x4a},
	{0x3635, 0x20},
	{0x363b, 0x03},
	{0x363c, 0x0f},
	{0x363d, 0x0f},
	{0x363e, 0x11},
	{0x363f, 0x08},
	{0x3648, 0x5e},
	{0x3650, 0x1f},
	{0x3654, 0x50},
	{0x3659, 0x41},
	{0x365a, 0xd1},
	{0x367e, 0x01},
	{0x367f, 0x01},
	{0x3680, 0x01},
	{0x3681, 0x01},
	{0x3682, 0x01},
	{0x3683, 0x01},
	{0x3684, 0x00},
	{0x3685, 0x08},
	{0x3686, 0x18},
	{0x3687, 0x38},
	{0x3688, 0x78},
	{0x3689, 0x44},
	{0x368a, 0x44},
	{0x368b, 0x04},
	{0x368d, 0x0a},
	{0x368e, 0x09},
	{0x368f, 0x09},
	{0x3690, 0x0a},
	{0x3691, 0x0a},
	{0x3692, 0x0a},
	{0x3693, 0x00},
	{0x3694, 0x08},
	{0x3695, 0x18},
	{0x3696, 0x38},
	{0x3697, 0x78},
	{0x3698, 0x44},
	{0x3699, 0x44},
	{0x369a, 0x04},
	{0x36e8, 0x01},
	{0x36ea, 0x1e},
	{0x36eb, 0x1f},
	{0x36ec, 0xcb},
	{0x36ed, 0x18},
	{0x3720, 0xa4},
	{0x3723, 0x81},
	{0x372e, 0x90},
	{0x372f, 0x03},
	{0x3730, 0x83},
	{0x373c, 0x00},
	{0x373d, 0x40},
	{0x3742, 0x67},
	{0x3743, 0xef},
	{0x3744, 0xf0},
	{0x375b, 0xd1},
	{0x375c, 0xd0},
	{0x375d, 0x90},
	{0x375e, 0x90},
	{0x375f, 0x00},
	{0x3760, 0x0c},
	{0x3761, 0x78},
	{0x3762, 0x44},
	{0x3763, 0x04},
	{0x3765, 0x03},
	{0x3766, 0x13},
	{0x3767, 0x1b},
	{0x3768, 0x1b},
	{0x3769, 0x00},
	{0x376a, 0x0c},
	{0x376b, 0x78},
	{0x376c, 0x44},
	{0x376d, 0x04},
	{0x3791, 0x7e},
	{0x3792, 0x7e},
	{0x3793, 0x7e},
	{0x3794, 0x7e},
	{0x3795, 0x7e},
	{0x3796, 0x08},
	{0x3797, 0x00},
	{0x3798, 0x08},
	{0x3799, 0x78},
	{0x379a, 0x40},
	{0x379b, 0x44},
	{0x379d, 0x0c},
	{0x379e, 0x0c},
	{0x379f, 0x0c},
	{0x37a0, 0x0c},
	{0x37a1, 0x0c},
	{0x37a2, 0x00},
	{0x37a3, 0x18},
	{0x37a4, 0x38},
	{0x37a5, 0x78},
	{0x37a6, 0x44},
	{0x37a7, 0x44},
	{0x37c1, 0xb4},
	{0x37c2, 0x84},
	{0x37c3, 0x84},
	{0x37c4, 0xa4},
	{0x37c5, 0x8c},
	{0x37c6, 0x00},
	{0x37c7, 0x18},
	{0x37c8, 0x38},
	{0x37c9, 0x78},
	{0x37ca, 0x44},
	{0x37cb, 0x44},
	{0x37ce, 0x00},
	{0x37cf, 0x00},
	{0x37d0, 0x00},
	{0x37d1, 0x00},
	{0x37d2, 0x00},
	{0x37d3, 0x00},
	{0x37d4, 0x18},
	{0x37d5, 0x38},
	{0x37d6, 0x7a},
	{0x37d7, 0x44},
	{0x37d8, 0x44},
	{0x37f6, 0x02},
	{0x37f7, 0x07},
	{0x37f8, 0x68},
	{0x37fa, 0x18},
	{0x37fb, 0xe7},
	{0x37fc, 0xb4},
	{0x37fd, 0x04},
	{0x3901, 0x08},
	{0x3903, 0x44},
	{0x3904, 0x50},
	{0x3905, 0x0d},
	{0x391a, 0xb4},
	{0x391b, 0x5a},
	{0x391c, 0x2d},
	{0x391d, 0x00},
	{0x391e, 0x09},
	{0x391f, 0x61},
	{0x3921, 0x10},
	{0x3922, 0x02},
	{0x3924, 0x02},
	{0x3926, 0xe6},
	{0x3927, 0x3b},
	{0x3929, 0x18},
	{0x3933, 0x80},
	{0x3934, 0x06},
	{0x3935, 0x00},
	{0x3936, 0x4f},
	{0x3937, 0x85},
	{0x3938, 0x89},
	{0x3939, 0x00},
	{0x393a, 0x00},
	{0x393b, 0x3f},
	{0x393c, 0xdc},
	{0x39c8, 0x00},
	{0x39c9, 0x70},
	{0x39dd, 0x00},
	{0x39de, 0x08},
	{0x39e7, 0x04},
	{0x39e8, 0x04},
	{0x39e9, 0x80},
	{0x39f0, 0x40},
	{0x39fa, 0x40},
	{0x39fe, 0x43},
	{0x3b00, 0x00},
	{0x3b01, 0x10},
	{0x3b02, 0x00},
	{0x3b03, 0x10},
	{0x3b04, 0x20},
	{0x3b05, 0x30},
	{0x3b06, 0x20},
	{0x3b07, 0x30},
	{0x3b08, 0x00},
	{0x3b09, 0x10},
	{0x3b0a, 0x00},
	{0x3b0b, 0x10},
	{0x3b0c, 0x21},
	{0x3b0d, 0x31},
	{0x3b0e, 0x21},
	{0x3b0f, 0x31},
	{0x3b10, 0x00},
	{0x3b11, 0x10},
	{0x3b12, 0x00},
	{0x3b13, 0x10},
	{0x3b14, 0x22},
	{0x3b15, 0x32},
	{0x3b16, 0x22},
	{0x3b17, 0x32},
	{0x3b18, 0x00},
	{0x3b19, 0x10},
	{0x3b1a, 0x00},
	{0x3b1b, 0x10},
	{0x3b1c, 0x23},
	{0x3b1d, 0x33},
	{0x3b1e, 0x23},
	{0x3b1f, 0x33},
	{0x3b20, 0x00},
	{0x3b21, 0x10},
	{0x3b22, 0x00},
	{0x3b23, 0x10},
	{0x3b24, 0x20},
	{0x3b25, 0x30},
	{0x3b26, 0x20},
	{0x3b27, 0x30},
	{0x3b28, 0x00},
	{0x3b29, 0x10},
	{0x3b2a, 0x00},
	{0x3b2b, 0x10},
	{0x3b2c, 0x21},
	{0x3b2d, 0x31},
	{0x3b2e, 0x21},
	{0x3b2f, 0x31},
	{0x3b30, 0x00},
	{0x3b31, 0x10},
	{0x3b32, 0x00},
	{0x3b33, 0x10},
	{0x3b34, 0x22},
	{0x3b35, 0x32},
	{0x3b36, 0x22},
	{0x3b37, 0x32},
	{0x3b38, 0x00},
	{0x3b39, 0x10},
	{0x3b3a, 0x00},
	{0x3b3b, 0x10},
	{0x3b3c, 0x23},
	{0x3b3d, 0x33},
	{0x3b3e, 0x23},
	{0x3b3f, 0x33},
	{0x3be0, 0x14},
	{0x3be2, 0xba},
	{0x3c01, 0x4c},
	{0x3c08, 0x00},
	{0x3c09, 0x00},
	{0x3c0a, 0x7e},
	{0x3c0b, 0x00},
	{0x3c0c, 0x00},
	{0x3c0d, 0x80},
	{0x3c0e, 0x00},
	{0x3c0f, 0x00},
	{0x3c10, 0x70},
	{0x3c11, 0x00},
	{0x3c12, 0x00},
	{0x3c13, 0x70},
	{0x3c14, 0x18},
	{0x3c15, 0x38},
	{0x3c16, 0x78},
	{0x3c17, 0x44},
	{0x3c18, 0x04},
	{0x3c6b, 0x9f},
	{0x3c7e, 0x8c},
	{0x3c8d, 0x01},
	{0x3cbe, 0x06},
	{0x3e00, 0x00},
	{0x3e01, 0x06},
	{0x3e02, 0x40},
	{0x3e03, 0x03},
	{0x3e08, 0x00},
	{0x3e09, 0x80},
	{0x3e0c, 0x01},
	{0x3e16, 0x0a},
	{0x3e17, 0xcc},
	{0x3e18, 0x02},
	{0x3e19, 0xb3},
	{0x3e1f, 0x05},
	{0x4200, 0x0c},
	{0x4201, 0x01},
	{0x4208, 0x00},
	{0x4209, 0x08},
	{0x420a, 0x00},
	{0x420b, 0x18},
	{0x420c, 0x00},
	{0x420d, 0x38},
	{0x420e, 0x04},
	{0x420f, 0x00},
	{0x4210, 0x0c},
	{0x4211, 0x20},
	{0x4212, 0x20},
	{0x4213, 0x0e},
	{0x4214, 0x04},
	{0x4215, 0x08},
	{0x4216, 0x04},
	{0x4217, 0x18},
	{0x4218, 0x04},
	{0x4219, 0x38},
	{0x421a, 0x04},
	{0x421b, 0x78},
	{0x421c, 0x10},
	{0x421d, 0x14},
	{0x421e, 0x18},
	{0x421f, 0x1a},
	{0x4226, 0x20},
	{0x422e, 0x04},
	{0x422f, 0x7c},
	{0x4238, 0x34},
	{0x4239, 0x0c},
	{0x424a, 0x0c},
	{0x424b, 0x30},
	{0x425c, 0x2c},
	{0x425d, 0x24},
	{0x4268, 0x04},
	{0x4269, 0x00},
	{0x426a, 0x04},
	{0x426b, 0x18},
	{0x426c, 0x04},
	{0x426d, 0x38},
	{0x426e, 0x04},
	{0x426f, 0x78},
	{0x4270, 0x1c},
	{0x4271, 0x18},
	{0x4272, 0x20},
	{0x4273, 0x18},
	{0x4274, 0x18},
	{0x4275, 0x18},
	{0x4276, 0x0c},
	{0x4278, 0x04},
	{0x4279, 0x00},
	{0x427a, 0x04},
	{0x427b, 0x18},
	{0x427c, 0x04},
	{0x427d, 0x38},
	{0x427e, 0x04},
	{0x427f, 0x78},
	{0x4282, 0x20},
	{0x4283, 0x18},
	{0x4284, 0x18},
	{0x4285, 0x18},
	{0x4298, 0x04},
	{0x4299, 0x00},
	{0x429a, 0x04},
	{0x429b, 0x18},
	{0x429c, 0x04},
	{0x429d, 0x38},
	{0x429e, 0x04},
	{0x429f, 0x78},
	{0x42a2, 0x60},
	{0x42a3, 0x60},
	{0x42a4, 0x60},
	{0x42a5, 0x60},
	{0x4313, 0x87},
	{0x4360, 0x60},
	{0x4361, 0x40},
	{0x4406, 0x00},
	{0x4424, 0x02},
	{0x4501, 0xb4},
	{0x4503, 0x30},
	{0x4506, 0x00},
	{0x4507, 0x6c},
	{0x450f, 0x1e},
	{0x453b, 0x28},
	{0x4560, 0x01},
	{0x4561, 0x50},
	{0x4562, 0x01},
	{0x4563, 0x50},
	{0x4564, 0x01},
	{0x4565, 0x70},
	{0x4566, 0x04},
	{0x4567, 0x00},
	{0x4568, 0x04},
	{0x4569, 0x18},
	{0x456a, 0x04},
	{0x456b, 0x78},
	{0x45fa, 0x00},
	{0x4600, 0xfe},
	{0x480c, 0x00},
	{0x4816, 0x00},
	{0x4837, 0x16},
	{0x4879, 0x40},
	{0x487f, 0x04},
	{0x4c00, 0x2a},
	{0x4d00, 0x02},
	{0x4d01, 0x88},
	{0x4e24, 0x18},
	{0x4e59, 0x04},
	{0x4ea0, 0x03},
	{0x5000, 0x0e},
	{0x5001, 0x84},
	{0x5003, 0xe0},
	{0x5006, 0x0c},
	{0x5009, 0x1f},
	{0x500e, 0x00},
	{0x5015, 0x01},
	{0x5016, 0xff},
	{0x5017, 0xff},
	{0x5018, 0x00},
	{0x5019, 0x01},
	{0x501a, 0x10},
	{0x501b, 0x20},
	{0x501c, 0x00},
	{0x501d, 0x00},
	{0x501e, 0x0c},
	{0x501f, 0x8f},
	{0x5020, 0x60},
	{0x503c, 0x78},
	{0x5087, 0x11},
	{0x50ec, 0x00},
	{0x50fd, 0x8f},
	{0x5236, 0x05},
	{0x5237, 0x44},
	{0x5238, 0x1b},
	{0x5239, 0x34},
	{0x523a, 0x2b},
	{0x523b, 0xac},
	{0x52fc, 0x01},
	{0x52fd, 0x40},
	{0x52fe, 0x01},
	{0x52ff, 0x40},
	{0x5706, 0x0c},
	{0x5707, 0x0e},
	{0x5708, 0x10},
	{0x5709, 0x12},
	{0x570a, 0x14},
	{0x570b, 0x0c},
	{0x570c, 0x0e},
	{0x570d, 0x10},
	{0x570e, 0x12},
	{0x570f, 0x14},
	{0x5712, 0x0a},
	{0x5713, 0x0a},
	{0x5714, 0x0a},
	{0x5717, 0x0a},
	{0x5718, 0x0a},
	{0x5719, 0x0a},
	{0x573e, 0x11},
	{0x573f, 0x11},
	{0x578c, 0x07},
	{0x57aa, 0xeb},
	{0x5800, 0xc1},
	{0x5989, 0x02},
	{0x5a20, 0x00},
	{0x5a21, 0xff},
	{0x5a2e, 0x00},
	{0x5a2f, 0xff},
	{0x5a41, 0x1c},
	{0x5a43, 0x1c},
	{0x5a45, 0x22},
	{0x5a47, 0x22},
	{0x5a49, 0x1c},
	{0x5a4b, 0x1c},
	{0x5a4d, 0x22},
	{0x5a4f, 0x22},
	{0x5a78, 0x04},
	{0x5c00, 0x00},
	{0x5e42, 0x00},
	{0x5e43, 0x00},
	{0x5f8e, 0x03},
	{0x5f8f, 0xac},
	{0x5fdd, 0x13},
	{0x5fde, 0x5c},
	{0x5fdf, 0x2a},
	{0x5fe0, 0xdc},
	{0x6000, 0x80},
	{0x6001, 0x04},
	{0x602a, 0x10},
	{0x621e, 0x47},
	{0x62f5, 0xc0},
	{0x6b01, 0x04},
	{0x6b20, 0x58},
	{0x6b21, 0x00},
	{0x6b22, 0x58},
	{0x6b23, 0x00},
	{0x6b24, 0x58},
	{0x6b25, 0x00},
	{0x6b26, 0x58},
	{0x6b27, 0x00},
	{0x6b28, 0x58},
	{0x6b29, 0x00},
	{0x6b58, 0x0a},
	{0x6b59, 0x06},
	{0x6b5a, 0x00},
	{0x6b5b, 0xb0},
	{0x6b6c, 0x27},
	{0x6b6d, 0xb0},
	{0x6b6e, 0x1f},
	{0x6b6f, 0xab},
	{0x6bc1, 0x00},
	{0x6bc2, 0x01},
	{0x6bc3, 0x10},
	{0x6bc4, 0x20},
	{0x6bc5, 0x00},
	{0x6bc6, 0x00},
	{0x6bc7, 0x0c},
	{0x6bc8, 0x1f},
	{0x6be0, 0x00},
	{0x6be1, 0x00},
	{0x6be2, 0x00},
	{0x6be3, 0x27},
	{0x6be4, 0x00},
	{0x6be5, 0x4e},
	{0x6be6, 0x00},
	{0x6be7, 0x75},
	{0x6be8, 0x00},
	{0x6be9, 0x9c},
	{0x6bea, 0x00},
	{0x6beb, 0xc3},
	{0x6bec, 0x00},
	{0x6bed, 0xea},
	{0x6bee, 0x01},
	{0x6bef, 0x11},
	{0x36e9, 0x0c},
	{0x37f9, 0x0f},
	{REG_NULL, 0x00},
};

/*
 * Xclk 24Mhz
 * max_framerate 30fps
 * mipi_datarate per lane 2256Mbps, 4lane
 * hdr2: 3072x3072
 * Cleaned_0x08_SC1220HIoT_Summing_24Mclk_4096x3072_2256Mbps_30.0267fps_dphy_4lane_10bit_SHDR_VC.ini
 */

static const struct regval sc1220hiot_hdr2_10_3072x3072_30fps_4lane_regs[] = {
	{0x0103, 0x01},
	{0x0100, 0x00},
	{0x36e9, 0x80},
	{0x37f9, 0x80},
	{0x1d00, 0x5c},
	{0x1d80, 0x48},
	{0x1de8, 0x04},
	{0x1de9, 0x2b},
	{0x1dea, 0x04},
	{0x1deb, 0x2b},
	{0x1dec, 0x11},
	{0x1ded, 0xbb},
	{0x1dee, 0x11},
	{0x1def, 0xbb},
	{0x1e01, 0x44},
	{0x1e02, 0x44},
	{0x1e03, 0x44},
	{0x1e04, 0x44},
	{0x1e05, 0x44},
	{0x1e06, 0x44},
	{0x1e07, 0x44},
	{0x1e08, 0x44},
	{0x1e09, 0x44},
	{0x1e0a, 0x44},
	{0x1e0b, 0x08},
	{0x1e0c, 0x00},
	{0x1e0d, 0x08},
	{0x1e0e, 0x18},
	{0x1e0f, 0x38},
	{0x1e10, 0x78},
	{0x1e11, 0x7a},
	{0x1e12, 0x7c},
	{0x1e13, 0x7f},
	{0x1e14, 0x40},
	{0x1e15, 0x44},
	{0x1e16, 0x44},
	{0x1e17, 0x44},
	{0x1e18, 0x04},
	{0x1e1a, 0x44},
	{0x1e1b, 0x44},
	{0x1e1c, 0x44},
	{0x1e1d, 0x44},
	{0x1e1e, 0x44},
	{0x1e1f, 0x44},
	{0x1e20, 0x44},
	{0x1e21, 0x44},
	{0x1e22, 0x44},
	{0x1e23, 0x44},
	{0x1e24, 0x08},
	{0x1e25, 0x00},
	{0x1e26, 0x08},
	{0x1e27, 0x18},
	{0x1e28, 0x38},
	{0x1e29, 0x78},
	{0x1e2a, 0x7a},
	{0x1e2b, 0x7c},
	{0x1e2c, 0x7f},
	{0x1e2d, 0x40},
	{0x1e2e, 0x44},
	{0x1e2f, 0x44},
	{0x1e30, 0x44},
	{0x1e31, 0x04},
	{0x1e33, 0x44},
	{0x1e34, 0x44},
	{0x1e35, 0x44},
	{0x1e36, 0x44},
	{0x1e37, 0x44},
	{0x1e38, 0x44},
	{0x1e39, 0x44},
	{0x1e3a, 0x44},
	{0x1e3b, 0x44},
	{0x1e3c, 0x44},
	{0x1e3d, 0x08},
	{0x1e3e, 0x00},
	{0x1e3f, 0x08},
	{0x1e40, 0x18},
	{0x1e41, 0x38},
	{0x1e42, 0x78},
	{0x1e43, 0x7a},
	{0x1e44, 0x7c},
	{0x1e45, 0x7f},
	{0x1e46, 0x40},
	{0x1e47, 0x44},
	{0x1e48, 0x44},
	{0x1e49, 0x44},
	{0x1e4a, 0x04},
	{0x1e4c, 0x44},
	{0x1e4d, 0x44},
	{0x1e4e, 0x44},
	{0x1e4f, 0x44},
	{0x1e50, 0x44},
	{0x1e51, 0x44},
	{0x1e52, 0x44},
	{0x1e53, 0x44},
	{0x1e54, 0x44},
	{0x1e55, 0x44},
	{0x1e56, 0x08},
	{0x1e57, 0x00},
	{0x1e58, 0x08},
	{0x1e59, 0x18},
	{0x1e5a, 0x38},
	{0x1e5b, 0x78},
	{0x1e5c, 0x7a},
	{0x1e5d, 0x7c},
	{0x1e5e, 0x7f},
	{0x1e5f, 0x40},
	{0x1e60, 0x44},
	{0x1e61, 0x44},
	{0x1e62, 0x44},
	{0x1e63, 0x04},
	{0x1e65, 0x44},
	{0x1e66, 0x44},
	{0x1e67, 0x44},
	{0x1e68, 0x44},
	{0x1e69, 0x44},
	{0x1e6a, 0x44},
	{0x1e6b, 0x44},
	{0x1e6c, 0x44},
	{0x1e6d, 0x44},
	{0x1e6e, 0x44},
	{0x1e6f, 0x08},
	{0x1e70, 0x00},
	{0x1e71, 0x08},
	{0x1e72, 0x18},
	{0x1e73, 0x38},
	{0x1e74, 0x78},
	{0x1e75, 0x7a},
	{0x1e76, 0x7c},
	{0x1e77, 0x7f},
	{0x1e78, 0x40},
	{0x1e79, 0x44},
	{0x1e7a, 0x44},
	{0x1e7b, 0x44},
	{0x1e7c, 0x04},
	{0x1e7e, 0x44},
	{0x1e7f, 0x44},
	{0x1e80, 0x44},
	{0x1e81, 0x44},
	{0x1e82, 0x44},
	{0x1e83, 0x44},
	{0x1e84, 0x44},
	{0x1e85, 0x44},
	{0x1e86, 0x44},
	{0x1e87, 0x44},
	{0x1e88, 0x08},
	{0x1e89, 0x00},
	{0x1e8a, 0x08},
	{0x1e8b, 0x18},
	{0x1e8c, 0x38},
	{0x1e8d, 0x78},
	{0x1e8e, 0x7a},
	{0x1e8f, 0x7c},
	{0x1e90, 0x7f},
	{0x1e91, 0x40},
	{0x1e92, 0x44},
	{0x1e93, 0x44},
	{0x1e94, 0x44},
	{0x1e95, 0x04},
	{0x1e97, 0x44},
	{0x1e98, 0x44},
	{0x1e99, 0x44},
	{0x1e9a, 0x44},
	{0x1e9b, 0x44},
	{0x1e9c, 0x44},
	{0x1e9d, 0x44},
	{0x1e9e, 0x44},
	{0x1e9f, 0x44},
	{0x1ea0, 0x44},
	{0x1ea1, 0x08},
	{0x1ea2, 0x00},
	{0x1ea3, 0x08},
	{0x1ea4, 0x18},
	{0x1ea5, 0x38},
	{0x1ea6, 0x78},
	{0x1ea7, 0x7a},
	{0x1ea8, 0x7c},
	{0x1ea9, 0x7f},
	{0x1eaa, 0x40},
	{0x1eab, 0x44},
	{0x1eac, 0x44},
	{0x1ead, 0x44},
	{0x1eae, 0x04},
	{0x1eb0, 0x44},
	{0x1eb1, 0x44},
	{0x1eb2, 0x44},
	{0x1eb3, 0x44},
	{0x1eb4, 0x44},
	{0x1eb5, 0x44},
	{0x1eb6, 0x44},
	{0x1eb7, 0x44},
	{0x1eb8, 0x44},
	{0x1eb9, 0x44},
	{0x1eba, 0x08},
	{0x1ebb, 0x00},
	{0x1ebc, 0x08},
	{0x1ebd, 0x18},
	{0x1ebe, 0x38},
	{0x1ebf, 0x78},
	{0x1ec0, 0x7a},
	{0x1ec1, 0x7c},
	{0x1ec2, 0x7f},
	{0x1ec3, 0x40},
	{0x1ec4, 0x44},
	{0x1ec5, 0x44},
	{0x1ec6, 0x44},
	{0x1ec7, 0x04},
	{0x1ec9, 0x00},
	{0x1eca, 0x00},
	{0x1ecb, 0x00},
	{0x1ecc, 0x00},
	{0x1ecd, 0x00},
	{0x1ece, 0x00},
	{0x1ecf, 0x00},
	{0x1ed0, 0x00},
	{0x1ed1, 0x00},
	{0x1ed2, 0x00},
	{0x1ed3, 0x08},
	{0x1ed4, 0x00},
	{0x1ed5, 0x08},
	{0x1ed6, 0x18},
	{0x1ed7, 0x38},
	{0x1ed8, 0x78},
	{0x1ed9, 0x7a},
	{0x1eda, 0x7c},
	{0x1edb, 0x7f},
	{0x1edc, 0x40},
	{0x1edd, 0x44},
	{0x1ede, 0x44},
	{0x1edf, 0x44},
	{0x1ee0, 0x04},
	{0x1ee2, 0x40},
	{0x1ee3, 0x40},
	{0x1ee4, 0x40},
	{0x1ee5, 0x40},
	{0x1ee6, 0x40},
	{0x1ee7, 0x40},
	{0x1ee8, 0x40},
	{0x1ee9, 0x40},
	{0x1eea, 0x40},
	{0x1eeb, 0x40},
	{0x1eec, 0x08},
	{0x1eed, 0x00},
	{0x1eee, 0x08},
	{0x1eef, 0x18},
	{0x1ef0, 0x38},
	{0x1ef1, 0x78},
	{0x1ef2, 0x7f},
	{0x1ef3, 0x7f},
	{0x1ef4, 0x7f},
	{0x1ef5, 0x40},
	{0x1ef6, 0x44},
	{0x1ef7, 0x44},
	{0x1ef8, 0x44},
	{0x1ef9, 0x04},
	{0x2089, 0x00},
	{0x220a, 0x0f},
	{0x2284, 0x08},
	{0x2285, 0x04},
	{0x22a9, 0x01},
	{0x22aa, 0x04},
	{0x22ab, 0x08},
	{0x2330, 0x24},
	{0x2384, 0x08},
	{0x2385, 0x04},
	{0x23a0, 0x01},
	{0x23a1, 0x04},
	{0x23a2, 0x08},
	{0x2420, 0x00},
	{0x2421, 0xff},
	{0x242e, 0x00},
	{0x242f, 0xff},
	{0x2530, 0x00},
	{0x2531, 0xff},
	{0x253e, 0x00},
	{0x253f, 0xff},
	{0x2c00, 0x92},
	{0x2c02, 0x00},
	{0x2c03, 0x01},
	{0x2c04, 0x01},
	{0x2c05, 0x01},
	{0x2c06, 0x01},
	{0x2c07, 0x02},
	{0x2c08, 0x02},
	{0x2c09, 0x00},
	{0x2c0a, 0x03},
	{0x2c0b, 0x04},
	{0x2c0c, 0x04},
	{0x2c0d, 0x06},
	{0x2c0e, 0x07},
	{0x2c0f, 0x08},
	{0x2c10, 0x01},
	{0x2c11, 0x05},
	{0x2c12, 0x07},
	{0x2c13, 0x09},
	{0x2c14, 0x0b},
	{0x2c15, 0x0d},
	{0x2c16, 0x11},
	{0x2c17, 0x01},
	{0x2c18, 0x07},
	{0x2c19, 0x0a},
	{0x2c1a, 0x0d},
	{0x2c1b, 0x10},
	{0x2c1c, 0x13},
	{0x2c1d, 0x18},
	{0x2c1e, 0x02},
	{0x2c1f, 0x09},
	{0x2c20, 0x0d},
	{0x2c21, 0x10},
	{0x2c22, 0x14},
	{0x2c23, 0x18},
	{0x2c24, 0x1e},
	{0x2c25, 0x02},
	{0x2c26, 0x0a},
	{0x2c27, 0x0e},
	{0x2c28, 0x11},
	{0x2c29, 0x16},
	{0x2c2a, 0x1a},
	{0x2c2b, 0x21},
	{0x2c2c, 0x02},
	{0x2c2d, 0x0b},
	{0x2c2e, 0x0f},
	{0x2c2f, 0x12},
	{0x2c30, 0x17},
	{0x2c31, 0x1b},
	{0x2c32, 0x22},
	{0x2c33, 0x1c},
	{0x2c34, 0x1b},
	{0x2c35, 0x0c},
	{0x2c36, 0x16},
	{0x2c37, 0x16},
	{0x2c38, 0x16},
	{0x2c39, 0x16},
	{0x2c3a, 0x11},
	{0x2c3b, 0x1a},
	{0x2c3c, 0x16},
	{0x2c3d, 0x14},
	{0x2c3e, 0x14},
	{0x2c3f, 0x14},
	{0x2c40, 0x14},
	{0x2c41, 0x16},
	{0x2c42, 0x11},
	{0x2c43, 0x0d},
	{0x2c44, 0x0e},
	{0x2c45, 0x0e},
	{0x2c46, 0x0e},
	{0x2c47, 0x0e},
	{0x2c48, 0x1a},
	{0x2c49, 0x1a},
	{0x2c4a, 0x15},
	{0x2c4b, 0x14},
	{0x2c4c, 0x14},
	{0x2c4d, 0x14},
	{0x2c4e, 0x14},
	{0x2c63, 0xfc},
	{0x2f01, 0xa0},
	{0x2f02, 0xa0},
	{0x2f03, 0x80},
	{0x2f04, 0x80},
	{0x2f05, 0x00},
	{0x2f06, 0x18},
	{0x2f07, 0x78},
	{0x2f08, 0x44},
	{0x2f09, 0x04},
	{0x2f0b, 0x80},
	{0x2f0c, 0x80},
	{0x2f0d, 0x80},
	{0x2f0e, 0x80},
	{0x2f0f, 0x00},
	{0x2f10, 0x18},
	{0x2f11, 0x78},
	{0x2f12, 0x44},
	{0x2f13, 0x04},
	{0x2f15, 0x80},
	{0x2f16, 0x80},
	{0x2f17, 0x80},
	{0x2f18, 0x80},
	{0x2f19, 0x00},
	{0x2f1a, 0x18},
	{0x2f1b, 0x78},
	{0x2f1c, 0x44},
	{0x2f1d, 0x04},
	{0x2f29, 0x37},
	{0x2f2a, 0x37},
	{0x2f2b, 0x37},
	{0x2f2c, 0x58},
	{0x2f2d, 0x00},
	{0x2f3a, 0x18},
	{0x2f3b, 0x78},
	{0x2f3c, 0x44},
	{0x2f3d, 0x04},
	{0x2fb6, 0x0a},
	{0x2fb7, 0x0a},
	{0x2fb8, 0x0a},
	{0x2fb9, 0x0a},
	{0x2fba, 0x10},
	{0x2fbb, 0x14},
	{0x2fbc, 0x18},
	{0x2fbd, 0x18},
	{0x2fbe, 0x18},
	{0x2fbf, 0x18},
	{0x2fc0, 0x08},
	{0x2fc1, 0x00},
	{0x2fc2, 0x08},
	{0x2fc3, 0x0c},
	{0x2fc4, 0x38},
	{0x2fc5, 0x7a},
	{0x2fc6, 0x7c},
	{0x2fc7, 0x7e},
	{0x2fc8, 0x7f},
	{0x2fc9, 0x40},
	{0x2fca, 0x44},
	{0x2fcb, 0x44},
	{0x2fcc, 0x44},
	{0x2fcd, 0x04},
	{0x2fcf, 0x00},
	{0x2fd0, 0x00},
	{0x2fd1, 0x00},
	{0x2fd2, 0x00},
	{0x2fd3, 0x00},
	{0x2fd4, 0x00},
	{0x2fd5, 0x00},
	{0x2fd6, 0x00},
	{0x2fd7, 0x00},
	{0x2fd8, 0x00},
	{0x2fd9, 0x08},
	{0x2fda, 0x18},
	{0x2fdb, 0x38},
	{0x2fdc, 0x78},
	{0x2fdd, 0x00},
	{0x2fde, 0x08},
	{0x2fdf, 0x18},
	{0x2fe0, 0x38},
	{0x2fe1, 0x78},
	{0x2fe2, 0x00},
	{0x2fe3, 0x00},
	{0x2fe4, 0x44},
	{0x2fe5, 0x44},
	{0x2fe6, 0x04},
	{0x2fe8, 0x10},
	{0x2fe9, 0x10},
	{0x2fea, 0x10},
	{0x2feb, 0x10},
	{0x2fec, 0x10},
	{0x2fed, 0x10},
	{0x2fee, 0x10},
	{0x2fef, 0x10},
	{0x2ff0, 0x10},
	{0x2ff1, 0x10},
	{0x2ff2, 0x08},
	{0x2ff3, 0x18},
	{0x2ff4, 0x38},
	{0x2ff5, 0x78},
	{0x2ff6, 0x00},
	{0x2ff7, 0x08},
	{0x2ff8, 0x18},
	{0x2ff9, 0x38},
	{0x2ffa, 0x78},
	{0x2ffb, 0x00},
	{0x2ffc, 0x00},
	{0x2ffd, 0x44},
	{0x2ffe, 0x44},
	{0x2fff, 0x04},
	{0x3018, 0x7a},
	{0x301f, 0x08},
	{0x302b, 0xb0},
	{0x302d, 0xfb},
	{0x3031, 0x0a},
	{0x3036, 0x3e},
	{0x3037, 0x60},
	{0x3039, 0x00},
	{0x3208, 0x10},
	{0x3209, 0x00},
	{0x320a, 0x0c},
	{0x320b, 0x00},
	{0x320c, 0x02},
	{0x320d, 0x32},
	{0x320e, 0x19},
	{0x320f, 0x00},
	{0x3211, 0x10},
	{0x3213, 0x10},
	{0x3214, 0x22},
	{0x3215, 0x22},
	{0x3220, 0x22},
	{0x3223, 0xd4},
	{0x3225, 0x00},
	{0x3240, 0x00},
	{0x3241, 0x60},
	{0x3242, 0x00},
	{0x3243, 0x6f},
	{0x3248, 0x00},
	{0x3249, 0x5f},
	{0x3250, 0xc0},
	{0x3253, 0x48},
	{0x325b, 0x40},
	{0x325f, 0x60},
	{0x3270, 0x18},
	{0x3271, 0x90},
	{0x3272, 0x18},
	{0x3273, 0x9f},
	{0x3280, 0x00},
	{0x3281, 0x01},
	{0x3285, 0x00},
	{0x329d, 0x88},
	{0x32c0, 0x8f},
	{0x32d1, 0x50},
	{0x3301, 0x0a},
	{0x3302, 0x38},
	{0x3304, 0x38},
	{0x3306, 0x58},
	{0x3307, 0x04},
	{0x3309, 0x50},
	{0x330b, 0xa8},
	{0x330c, 0x10},
	{0x330e, 0x24},
	{0x330f, 0x01},
	{0x3310, 0x01},
	{0x3317, 0x04},
	{0x3318, 0x02},
	{0x331e, 0x29},
	{0x331f, 0x41},
	{0x3328, 0x08},
	{0x3329, 0x10},
	{0x332e, 0x00},
	{0x3333, 0x12},
	{0x3334, 0x40},
	{0x3347, 0x05},
	{0x334c, 0x10},
	{0x335d, 0x64},
	{0x3362, 0xf2},
	{0x336d, 0x03},
	{0x33a6, 0x00},
	{0x33af, 0x24},
	{0x33b2, 0x60},
	{0x33b3, 0x40},
	{0x341b, 0x04},
	{0x3428, 0x04},
	{0x3433, 0x41},
	{0x3471, 0x10},
	{0x3473, 0x26},
	{0x3484, 0x10},
	{0x34ba, 0x16},
	{0x34c6, 0x04},
	{0x34cb, 0xc1},
	{0x3556, 0xa7},
	{0x35d5, 0x80},
	{0x35d6, 0x3f},
	{0x35e6, 0x40},
	{0x35e8, 0xff},
	{0x3600, 0xd2},
	{0x3601, 0x13},
	{0x3602, 0x01},
	{0x3616, 0x0c},
	{0x3632, 0x4a},
	{0x3635, 0x20},
	{0x363b, 0x03},
	{0x363c, 0x0f},
	{0x363d, 0x0f},
	{0x363e, 0x11},
	{0x363f, 0x08},
	{0x3648, 0x5e},
	{0x3650, 0x1f},
	{0x3654, 0x50},
	{0x3659, 0x41},
	{0x365a, 0xd1},
	{0x367e, 0x01},
	{0x367f, 0x01},
	{0x3680, 0x01},
	{0x3681, 0x01},
	{0x3682, 0x01},
	{0x3683, 0x01},
	{0x3684, 0x00},
	{0x3685, 0x08},
	{0x3686, 0x18},
	{0x3687, 0x38},
	{0x3688, 0x78},
	{0x3689, 0x44},
	{0x368a, 0x44},
	{0x368b, 0x04},
	{0x368d, 0x08},
	{0x368e, 0x08},
	{0x368f, 0x08},
	{0x3690, 0x08},
	{0x3691, 0x08},
	{0x3692, 0x08},
	{0x3693, 0x00},
	{0x3694, 0x08},
	{0x3695, 0x18},
	{0x3696, 0x38},
	{0x3697, 0x78},
	{0x3698, 0x44},
	{0x3699, 0x44},
	{0x369a, 0x04},
	{0x36e8, 0x01},
	{0x36ea, 0x2f},
	{0x36eb, 0x1e},
	{0x36ec, 0xcb},
	{0x36ed, 0x18},
	{0x3720, 0xa4},
	{0x3723, 0x81},
	{0x372e, 0x90},
	{0x372f, 0x03},
	{0x3730, 0x83},
	{0x373c, 0x00},
	{0x373d, 0x40},
	{0x3742, 0x67},
	{0x3743, 0xef},
	{0x3744, 0xf0},
	{0x375b, 0xd1},
	{0x375c, 0xd0},
	{0x375d, 0x90},
	{0x375e, 0x90},
	{0x375f, 0x00},
	{0x3760, 0x0c},
	{0x3761, 0x78},
	{0x3762, 0x44},
	{0x3763, 0x04},
	{0x3765, 0x03},
	{0x3766, 0x13},
	{0x3767, 0x1b},
	{0x3768, 0x1b},
	{0x3769, 0x00},
	{0x376a, 0x0c},
	{0x376b, 0x78},
	{0x376c, 0x44},
	{0x376d, 0x04},
	{0x3791, 0x7e},
	{0x3792, 0x7e},
	{0x3793, 0x7e},
	{0x3794, 0x7e},
	{0x3795, 0x7e},
	{0x3796, 0x08},
	{0x3797, 0x00},
	{0x3798, 0x08},
	{0x3799, 0x78},
	{0x379a, 0x40},
	{0x379b, 0x44},
	{0x379d, 0x0c},
	{0x379e, 0x0c},
	{0x379f, 0x0c},
	{0x37a0, 0x0c},
	{0x37a1, 0x0c},
	{0x37a2, 0x00},
	{0x37a3, 0x18},
	{0x37a4, 0x38},
	{0x37a5, 0x78},
	{0x37a6, 0x44},
	{0x37a7, 0x44},
	{0x37c1, 0xb4},
	{0x37c2, 0x84},
	{0x37c3, 0x84},
	{0x37c4, 0xa4},
	{0x37c5, 0x8c},
	{0x37c6, 0x00},
	{0x37c7, 0x18},
	{0x37c8, 0x38},
	{0x37c9, 0x78},
	{0x37ca, 0x44},
	{0x37cb, 0x44},
	{0x37ce, 0x00},
	{0x37cf, 0x00},
	{0x37d0, 0x00},
	{0x37d1, 0x00},
	{0x37d2, 0x00},
	{0x37d3, 0x00},
	{0x37d4, 0x18},
	{0x37d5, 0x38},
	{0x37d6, 0x7a},
	{0x37d7, 0x44},
	{0x37d8, 0x44},
	{0x37f6, 0x02},
	{0x37f7, 0x07},
	{0x37f8, 0x68},
	{0x37fa, 0x18},
	{0x37fb, 0xe7},
	{0x37fc, 0x94},
	{0x37fd, 0x04},
	{0x3901, 0x08},
	{0x3903, 0x44},
	{0x3904, 0x50},
	{0x3905, 0x0d},
	{0x391a, 0xb4},
	{0x391b, 0x5a},
	{0x391c, 0x2d},
	{0x391d, 0x00},
	{0x391e, 0x09},
	{0x391f, 0x61},
	{0x3921, 0x10},
	{0x3922, 0x02},
	{0x3924, 0x02},
	{0x3926, 0xe6},
	{0x3927, 0x3b},
	{0x3929, 0x18},
	{0x3933, 0x80},
	{0x3934, 0x06},
	{0x3935, 0x00},
	{0x3936, 0x4f},
	{0x3937, 0x85},
	{0x3938, 0x89},
	{0x3939, 0x00},
	{0x393a, 0x00},
	{0x393b, 0x3f},
	{0x393c, 0xdc},
	{0x39c8, 0x00},
	{0x39c9, 0x70},
	{0x39dd, 0x00},
	{0x39de, 0x08},
	{0x39e7, 0x04},
	{0x39e8, 0x04},
	{0x39e9, 0x80},
	{0x39f0, 0x40},
	{0x39fa, 0x40},
	{0x39fe, 0x43},
	{0x3b00, 0x00},
	{0x3b01, 0x10},
	{0x3b02, 0x00},
	{0x3b03, 0x10},
	{0x3b04, 0x20},
	{0x3b05, 0x30},
	{0x3b06, 0x20},
	{0x3b07, 0x30},
	{0x3b08, 0x00},
	{0x3b09, 0x10},
	{0x3b0a, 0x00},
	{0x3b0b, 0x10},
	{0x3b0c, 0x21},
	{0x3b0d, 0x31},
	{0x3b0e, 0x21},
	{0x3b0f, 0x31},
	{0x3b10, 0x00},
	{0x3b11, 0x10},
	{0x3b12, 0x00},
	{0x3b13, 0x10},
	{0x3b14, 0x22},
	{0x3b15, 0x32},
	{0x3b16, 0x22},
	{0x3b17, 0x32},
	{0x3b18, 0x00},
	{0x3b19, 0x10},
	{0x3b1a, 0x00},
	{0x3b1b, 0x10},
	{0x3b1c, 0x23},
	{0x3b1d, 0x33},
	{0x3b1e, 0x23},
	{0x3b1f, 0x33},
	{0x3b20, 0x00},
	{0x3b21, 0x10},
	{0x3b22, 0x00},
	{0x3b23, 0x10},
	{0x3b24, 0x20},
	{0x3b25, 0x30},
	{0x3b26, 0x20},
	{0x3b27, 0x30},
	{0x3b28, 0x00},
	{0x3b29, 0x10},
	{0x3b2a, 0x00},
	{0x3b2b, 0x10},
	{0x3b2c, 0x21},
	{0x3b2d, 0x31},
	{0x3b2e, 0x21},
	{0x3b2f, 0x31},
	{0x3b30, 0x00},
	{0x3b31, 0x10},
	{0x3b32, 0x00},
	{0x3b33, 0x10},
	{0x3b34, 0x22},
	{0x3b35, 0x32},
	{0x3b36, 0x22},
	{0x3b37, 0x32},
	{0x3b38, 0x00},
	{0x3b39, 0x10},
	{0x3b3a, 0x00},
	{0x3b3b, 0x10},
	{0x3b3c, 0x23},
	{0x3b3d, 0x33},
	{0x3b3e, 0x23},
	{0x3b3f, 0x33},
	{0x3be0, 0x14},
	{0x3be2, 0xba},
	{0x3c01, 0x4c},
	{0x3c08, 0x00},
	{0x3c09, 0x00},
	{0x3c0a, 0x7e},
	{0x3c0b, 0x00},
	{0x3c0c, 0x00},
	{0x3c0d, 0x80},
	{0x3c0e, 0x00},
	{0x3c0f, 0x00},
	{0x3c10, 0x70},
	{0x3c11, 0x00},
	{0x3c12, 0x00},
	{0x3c13, 0x70},
	{0x3c14, 0x18},
	{0x3c15, 0x38},
	{0x3c16, 0x78},
	{0x3c17, 0x44},
	{0x3c18, 0x04},
	{0x3c6b, 0x9f},
	{0x3c7e, 0x8c},
	{0x3c8d, 0x01},
	{0x3cbe, 0x06},
	{0x3e00, 0x00},
	{0x3e01, 0x17},
	{0x3e02, 0x60},
	{0x3e03, 0x03},
	{0x3e04, 0x01},
	{0x3e05, 0x76},
	{0x3e08, 0x00},
	{0x3e09, 0x80},
	{0x3e0c, 0x01},
	{0x3e12, 0x00},
	{0x3e13, 0x80},
	{0x3e16, 0x0a},
	{0x3e17, 0xcc},
	{0x3e18, 0x02},
	{0x3e19, 0xb3},
	{0x3e1f, 0x05},
	{0x3e22, 0x00},
	{0x4200, 0x0c},
	{0x4201, 0x01},
	{0x4208, 0x00},
	{0x4209, 0x08},
	{0x420a, 0x00},
	{0x420b, 0x18},
	{0x420c, 0x00},
	{0x420d, 0x38},
	{0x420e, 0x04},
	{0x420f, 0x00},
	{0x4210, 0x0c},
	{0x4211, 0x20},
	{0x4212, 0x20},
	{0x4213, 0x0e},
	{0x4214, 0x04},
	{0x4215, 0x08},
	{0x4216, 0x04},
	{0x4217, 0x18},
	{0x4218, 0x04},
	{0x4219, 0x38},
	{0x421a, 0x04},
	{0x421b, 0x78},
	{0x421c, 0x10},
	{0x421d, 0x14},
	{0x421e, 0x18},
	{0x421f, 0x1a},
	{0x4226, 0x20},
	{0x422e, 0x04},
	{0x422f, 0x7c},
	{0x4238, 0x34},
	{0x4239, 0x0c},
	{0x424a, 0x0c},
	{0x424b, 0x30},
	{0x425c, 0x2c},
	{0x425d, 0x24},
	{0x4268, 0x04},
	{0x4269, 0x00},
	{0x426a, 0x04},
	{0x426b, 0x18},
	{0x426c, 0x04},
	{0x426d, 0x38},
	{0x426e, 0x04},
	{0x426f, 0x78},
	{0x4270, 0x1c},
	{0x4271, 0x18},
	{0x4272, 0x20},
	{0x4273, 0x18},
	{0x4274, 0x18},
	{0x4275, 0x18},
	{0x4276, 0x0c},
	{0x4278, 0x04},
	{0x4279, 0x00},
	{0x427a, 0x04},
	{0x427b, 0x18},
	{0x427c, 0x04},
	{0x427d, 0x38},
	{0x427e, 0x04},
	{0x427f, 0x78},
	{0x4282, 0x20},
	{0x4283, 0x18},
	{0x4284, 0x18},
	{0x4285, 0x18},
	{0x4298, 0x04},
	{0x4299, 0x00},
	{0x429a, 0x04},
	{0x429b, 0x18},
	{0x429c, 0x04},
	{0x429d, 0x38},
	{0x429e, 0x04},
	{0x429f, 0x78},
	{0x42a2, 0x60},
	{0x42a3, 0x60},
	{0x42a4, 0x60},
	{0x42a5, 0x60},
	{0x4313, 0x87},
	{0x4354, 0x45},
	{0x4360, 0x60},
	{0x4361, 0x40},
	{0x4406, 0x00},
	{0x4424, 0x02},
	{0x4501, 0xb4},
	{0x4503, 0x30},
	{0x4506, 0x00},
	{0x4507, 0x6c},
	{0x450f, 0x1e},
	{0x453b, 0x28},
	{0x4560, 0x01},
	{0x4561, 0x50},
	{0x4562, 0x01},
	{0x4563, 0x50},
	{0x4564, 0x01},
	{0x4565, 0x70},
	{0x4566, 0x04},
	{0x4567, 0x00},
	{0x4568, 0x04},
	{0x4569, 0x18},
	{0x456a, 0x04},
	{0x456b, 0x78},
	{0x45fa, 0x00},
	{0x4600, 0xfe},
	{0x480c, 0x00},
	{0x4816, 0x00},
	{0x4837, 0x10},
	{0x4879, 0x40},
	{0x487f, 0x04},
	{0x4c00, 0x2a},
	{0x4d00, 0x02},
	{0x4d01, 0x88},
	{0x4e24, 0x18},
	{0x4e59, 0x04},
	{0x4ea0, 0x03},
	{0x5000, 0x0e},
	{0x5001, 0x84},
	{0x5003, 0xe0},
	{0x5006, 0x0c},
	{0x5009, 0x1f},
	{0x500e, 0x00},
	{0x5015, 0x01},
	{0x5016, 0xff},
	{0x5017, 0xff},
	{0x5018, 0x00},
	{0x5019, 0x01},
	{0x501a, 0x10},
	{0x501b, 0x20},
	{0x501c, 0x00},
	{0x501d, 0x00},
	{0x501e, 0x0c},
	{0x501f, 0x8f},
	{0x5020, 0x60},
	{0x503c, 0x78},
	{0x5087, 0x11},
	{0x50ec, 0x00},
	{0x50fd, 0x8f},
	{0x5236, 0x05},
	{0x5237, 0x44},
	{0x5238, 0x1b},
	{0x5239, 0x34},
	{0x523a, 0x2b},
	{0x523b, 0xac},
	{0x52fc, 0x01},
	{0x52fd, 0x40},
	{0x52fe, 0x01},
	{0x52ff, 0x40},
	{0x5706, 0x0c},
	{0x5707, 0x0e},
	{0x5708, 0x10},
	{0x5709, 0x12},
	{0x570a, 0x14},
	{0x570b, 0x0c},
	{0x570c, 0x0e},
	{0x570d, 0x10},
	{0x570e, 0x12},
	{0x570f, 0x14},
	{0x5712, 0x0a},
	{0x5713, 0x0a},
	{0x5714, 0x0a},
	{0x5717, 0x0a},
	{0x5718, 0x0a},
	{0x5719, 0x0a},
	{0x573e, 0x11},
	{0x573f, 0x11},
	{0x578c, 0x07},
	{0x57aa, 0xeb},
	{0x5800, 0xc1},
	{0x5989, 0x02},
	{0x5a20, 0x00},
	{0x5a21, 0xff},
	{0x5a2e, 0x00},
	{0x5a2f, 0xff},
	{0x5a41, 0x1c},
	{0x5a43, 0x1c},
	{0x5a45, 0x22},
	{0x5a47, 0x22},
	{0x5a49, 0x1c},
	{0x5a4b, 0x1c},
	{0x5a4d, 0x22},
	{0x5a4f, 0x22},
	{0x5a78, 0x04},
	{0x5c00, 0x00},
	{0x5e42, 0x00},
	{0x5e43, 0x00},
	{0x5f8e, 0x03},
	{0x5f8f, 0xac},
	{0x5fdd, 0x13},
	{0x5fde, 0x5c},
	{0x5fdf, 0x2a},
	{0x5fe0, 0xdc},
	{0x6000, 0x80},
	{0x6001, 0x04},
	{0x602a, 0x10},
	{0x621e, 0x47},
	{0x62f5, 0xc0},
	{0x6b01, 0x04},
	{0x6b20, 0x58},
	{0x6b21, 0x00},
	{0x6b22, 0x58},
	{0x6b23, 0x00},
	{0x6b24, 0x58},
	{0x6b25, 0x00},
	{0x6b26, 0x58},
	{0x6b27, 0x00},
	{0x6b28, 0x58},
	{0x6b29, 0x00},
	{0x6b58, 0x0a},
	{0x6b59, 0x06},
	{0x6b5a, 0x00},
	{0x6b5b, 0xb0},
	{0x6b6c, 0x27},
	{0x6b6d, 0xb0},
	{0x6b6e, 0x1f},
	{0x6b6f, 0xab},
	{0x6bc1, 0x00},
	{0x6bc2, 0x01},
	{0x6bc3, 0x10},
	{0x6bc4, 0x20},
	{0x6bc5, 0x00},
	{0x6bc6, 0x00},
	{0x6bc7, 0x0c},
	{0x6bc8, 0x1f},
	{0x6be0, 0x00},
	{0x6be1, 0x00},
	{0x6be2, 0x00},
	{0x6be3, 0x27},
	{0x6be4, 0x00},
	{0x6be5, 0x4e},
	{0x6be6, 0x00},
	{0x6be7, 0x75},
	{0x6be8, 0x00},
	{0x6be9, 0x9c},
	{0x6bea, 0x00},
	{0x6beb, 0xc3},
	{0x6bec, 0x00},
	{0x6bed, 0xea},
	{0x6bee, 0x01},
	{0x6bef, 0x11},
	{0x3200, 0x00}, /* 3072x3072 */
	{0x3201, 0x00},
	{0x3202, 0x00},
	{0x3203, 0x00},
	{0x3204, 0x20},
	{0x3205, 0x3f},
	{0x3206, 0x18},
	{0x3207, 0x3f},
	{0x3208, 0x0c},
	{0x3209, 0x00},
	{0x320a, 0x0c},
	{0x320b, 0x00},
	{0x3210, 0x02},
	{0x3211, 0x10},
	{0x3212, 0x00},
	{0x3213, 0x10},
	{0x36e9, 0x0c},
	{0x37f9, 0x0f},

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

static const struct sc1220hiot_mode supported_modes_4lane[] = {
	/* linear 30fps */
	{
		.width = 4096,
		.height = 3072,
		.max_fps = {
			.numerator = 10000,
			.denominator = 300000,
		},
		.exp_def = 0x640,
		.hts_def = 0x232 * 8,
		.vts_def = 0xc80,
		.bus_fmt = MEDIA_BUS_FMT_SBGGR10_1X10,
		.global_reg_list = sc1220hiot_global_4lane_regs,
		.reg_list = sc1220hiot_linear_10_4096x3072_30fps_4lane_regs,
		.hdr_mode = NO_HDR,
		.mclk = 24000000,
		.link_freq_idx = 0,
		.bpp = 10,
		.vc[PAD0] = 0,
		.lanes = 4,
	},
	/* hdr 30fps */
	{
		.width = 3072,
		.height = 3072,
		.max_fps = {
			.numerator = 10000,
			.denominator = 300000,
		},
		.exp_def = 0x640,
		.hts_def = 0x232 * 6,
		.vts_def = 0x1900,
		.bus_fmt = MEDIA_BUS_FMT_SBGGR10_1X10,
		.global_reg_list = sc1220hiot_global_4lane_regs,
		.reg_list = sc1220hiot_hdr2_10_3072x3072_30fps_4lane_regs,
		.hdr_mode = HDR_X2,
		.mclk = 24000000,
		.link_freq_idx = 1,
		.bpp = 10,
		.vc[PAD0] = 1,
		.vc[PAD1] = 0,//L->CSI_WR0
		.vc[PAD2] = 1,
		.vc[PAD3] = 1,//M->CSI_WR2
		.lanes = 4,
	},
};

static const u32 bus_code[] = {
	MEDIA_BUS_FMT_SBGGR10_1X10,
};

static const s64 link_freq_menu_items[] = {
	SC1220HIOT_LINK_FREQ_720,
	SC1220HIOT_LINK_FREQ_1128,
};

static const char *const sc1220hiot_test_pattern_menu[] = {
	"Disabled",
	"Vertical Color Bar Type 1",
	"Vertical Color Bar Type 2",
	"Vertical Color Bar Type 3",
	"Vertical Color Bar Type 4",
	"Vertical Color Bar Type 5",
	"Vertical Color Bar Type 6",
};

/* Write registers up to 4 at a time */
static int sc1220hiot_write_reg(struct i2c_client *client, u16 reg,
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

static int sc1220hiot_write_array(struct i2c_client *client,
			       const struct regval *regs)
{
	u32 i;
	int ret = 0;

	for (i = 0; ret == 0 && regs[i].addr != REG_NULL; i++) {
		if (regs[i].addr == REG_DELAY) {
			mdelay(regs[i].val);
		} else {
			ret = sc1220hiot_write_reg(client, regs[i].addr,
						   SC1220HIOT_REG_VALUE_08BIT,
						   regs[i].val);
		}
		if (ret)
			dev_err(&client->dev,
				"i2c_write failed reg=0x%x value=0x%x\n",
				regs[i].addr, regs[i].val);
	}

	return ret;
}

static int __maybe_unused sc1220hiot_write_array_wrapper(struct i2c_client *client,
						     void *buf)
{
	const struct regval *table = buf;

	return sc1220hiot_write_array(client, table);
}

/* Read registers up to 4 at a time */
static int sc1220hiot_read_reg(struct i2c_client *client, u16 reg, unsigned int len,
			    u32 *val)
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

/* mode: 0 = lgain  1 = sgain */
static int sc1220hiot_set_gain_reg(struct sc1220hiot *sc1220hiot, u32 gain, int mode)
{
	struct i2c_client *client = sc1220hiot->client;
	u32 again = 0, dgain = 0;
	int ret = 0;

	if (gain <= SC1220HIOT_GAIN_MIN)
		gain = SC1220HIOT_GAIN_MIN;
	else if (gain > SC1220HIOT_GAIN_MAX)
		gain = SC1220HIOT_GAIN_MAX;

	if (gain < 8192) {		/* start again,  1.0x - 64.0x, 64 * 128 = 8192 */
		again = gain;
		dgain = 1024;
	} else { /* start dgain max digital gain 15.99x */
		again = 8192;
		dgain = gain / 8 ;  // dgain= gain * 0x400 / 0x2000
		if (dgain > 0x3fff)
			dgain = 0x3fff;
	}
	dev_dbg(&client->dev, "gain: 0x%x, again: 0x%x, dgain: 0x%x\n",
		gain, again, dgain);

	if (mode == SC1220HIOT_LGAIN) {
		ret = sc1220hiot_write_reg(sc1220hiot->client,
					 SC1220HIOT_REG_DIG_GAIN,
					 SC1220HIOT_REG_VALUE_08BIT,
					 (dgain >> 10) & 0x0f);
		ret |= sc1220hiot_write_reg(sc1220hiot->client,
					  SC1220HIOT_REG_DIG_FINE_GAIN,
					  SC1220HIOT_REG_VALUE_08BIT,
					  dgain >> 2);
		ret |= sc1220hiot_write_reg(sc1220hiot->client,
					  SC1220HIOT_REG_DIG_FINE_GAIN_L,
					  SC1220HIOT_REG_VALUE_08BIT,
					  dgain & 0x03);
		ret |= sc1220hiot_write_reg(sc1220hiot->client,
					  SC1220HIOT_REG_ANA_GAIN,
					  SC1220HIOT_REG_VALUE_08BIT,
					  again >> 8);
		ret |= sc1220hiot_write_reg(sc1220hiot->client,
					  SC1220HIOT_REG_ANA_FINE_GAIN,
					  SC1220HIOT_REG_VALUE_08BIT,
					  again & 0xff);
	} else {
		ret = sc1220hiot_write_reg(sc1220hiot->client,
					 SC1220HIOT_REG_SDIG_GAIN,
					 SC1220HIOT_REG_VALUE_08BIT,
					 (dgain >> 10) & 0x0f);
		ret |= sc1220hiot_write_reg(sc1220hiot->client,
					  SC1220HIOT_REG_SDIG_FINE_GAIN,
					  SC1220HIOT_REG_VALUE_08BIT,
					  dgain >> 2);
		ret |= sc1220hiot_write_reg(sc1220hiot->client,
					  SC1220HIOT_REG_SDIG_FINE_GAIN_L,
					  SC1220HIOT_REG_VALUE_08BIT,
					  dgain & 0x03);
		ret |= sc1220hiot_write_reg(sc1220hiot->client,
					  SC1220HIOT_REG_SANA_GAIN,
					  SC1220HIOT_REG_VALUE_08BIT,
					  again >> 8);
		ret |= sc1220hiot_write_reg(sc1220hiot->client,
					  SC1220HIOT_REG_SANA_FINE_GAIN,
					  SC1220HIOT_REG_VALUE_08BIT,
					  again & 0xff);
	}
	return ret;
}

static int sc1220hiot_set_hdrae(struct sc1220hiot *sc1220hiot,
			     struct preisp_hdrae_exp_s *ae)
{
	int ret = 0;
	u32 l_exp_time, m_exp_time, s_exp_time;
	u32 l_a_gain, m_a_gain, s_a_gain;
	u32 max_exp;

	if (!sc1220hiot->has_init_exp && !sc1220hiot->streaming) {
		sc1220hiot->init_hdrae_exp = *ae;
		sc1220hiot->has_init_exp = true;
		dev_dbg(&sc1220hiot->client->dev, "sc1220hiot don't stream, record exp for hdr!\n");
		return ret;
	}
	max_exp = sc1220hiot->cur_vts > (SC1220HIOT_EXPOSURE_MIN + 16) ?
		  sc1220hiot->cur_vts - 16 : SC1220HIOT_EXPOSURE_MIN;
	l_exp_time = clamp_t(u32, ae->long_exp_reg,
			     SC1220HIOT_EXPOSURE_MIN, max_exp);
	m_exp_time = clamp_t(u32, ae->middle_exp_reg,
			     SC1220HIOT_EXPOSURE_MIN, max_exp);
	s_exp_time = clamp_t(u32, ae->short_exp_reg,
			     SC1220HIOT_EXPOSURE_MIN, max_exp);
	l_a_gain = ae->long_gain_reg;
	m_a_gain = ae->middle_gain_reg;
	s_a_gain = ae->short_gain_reg;

	dev_dbg(&sc1220hiot->client->dev,
		"rev exp req: L_exp: 0x%x, M_exp: 0x%x, S_exp: 0x%x, L_gain 0x%x, M_gain: 0x%x, S_gain 0x%x\n",
		l_exp_time, m_exp_time, s_exp_time,
		l_a_gain, m_a_gain, s_a_gain);

	if (sc1220hiot->cur_mode->hdr_mode == HDR_X2) {
		//2 stagger
		l_a_gain = m_a_gain;
		l_exp_time = m_exp_time;
	}

	//set exposure

	ret = sc1220hiot_write_reg(sc1220hiot->client,
				SC1220HIOT_REG_EXPOSURE_H,
				SC1220HIOT_REG_VALUE_08BIT,
				SC1220HIOT_FETCH_EXP_H(l_exp_time));
	ret |= sc1220hiot_write_reg(sc1220hiot->client,
				 SC1220HIOT_REG_EXPOSURE_M,
				 SC1220HIOT_REG_VALUE_08BIT,
				 SC1220HIOT_FETCH_EXP_M(l_exp_time));
	ret |= sc1220hiot_write_reg(sc1220hiot->client,
				 SC1220HIOT_REG_EXPOSURE_L,
				 SC1220HIOT_REG_VALUE_08BIT,
				 SC1220HIOT_FETCH_EXP_L(l_exp_time));
	ret |= sc1220hiot_write_reg(sc1220hiot->client,
				 SC1220HIOT_REG_SEXPOSURE_H,
				 SC1220HIOT_REG_VALUE_08BIT,
				 SC1220HIOT_FETCH_EXP_H(s_exp_time));
	ret |= sc1220hiot_write_reg(sc1220hiot->client,
				 SC1220HIOT_REG_SEXPOSURE_M,
				 SC1220HIOT_REG_VALUE_08BIT,
				 SC1220HIOT_FETCH_EXP_M(s_exp_time));
	ret |= sc1220hiot_write_reg(sc1220hiot->client,
				 SC1220HIOT_REG_SEXPOSURE_L,
				 SC1220HIOT_REG_VALUE_08BIT,
				 SC1220HIOT_FETCH_EXP_L(s_exp_time));

	ret |= sc1220hiot_set_gain_reg(sc1220hiot, l_a_gain, SC1220HIOT_LGAIN);
	ret |= sc1220hiot_set_gain_reg(sc1220hiot, s_a_gain, SC1220HIOT_SGAIN);
	return ret;
}

static int sc1220hiot_get_reso_dist(const struct sc1220hiot_mode *mode,
				 struct v4l2_mbus_framefmt *framefmt)
{
	return abs((int)mode->width - (int)framefmt->width) +
	       abs((int)mode->height - (int)framefmt->height);
}

static const struct sc1220hiot_mode *
sc1220hiot_find_best_fit(struct sc1220hiot *sc1220hiot, struct v4l2_subdev_format *fmt)
{
	struct v4l2_mbus_framefmt *framefmt = &fmt->format;
	int dist;
	int cur_best_fit = 0;
	int cur_best_fit_dist = -1;
	unsigned int i;

	for (i = 0; i < sc1220hiot->cfg_num; i++) {
		dist = sc1220hiot_get_reso_dist(&sc1220hiot->supported_modes[i], framefmt);
		if (cur_best_fit_dist == -1 || dist < cur_best_fit_dist) {
			cur_best_fit_dist = dist;
			cur_best_fit = i;
		} else if (dist == cur_best_fit_dist &&
			   framefmt->code == sc1220hiot->supported_modes[i].bus_fmt) {
			cur_best_fit = i;
			break;
		}
	}
	return &sc1220hiot->supported_modes[cur_best_fit];
}

static int sc1220hiot_set_fmt(struct v4l2_subdev *sd,
			   struct v4l2_subdev_pad_config *cfg,
			   struct v4l2_subdev_format *fmt)
{
	struct sc1220hiot *sc1220hiot = to_sc1220hiot(sd);
	const struct sc1220hiot_mode *mode;
	s64 h_blank, vblank_def;
	u32 dst_link_freq = 0;
	u64 dst_pixel_rate = 0;
	u8 lanes = sc1220hiot->bus_cfg.bus.mipi_csi2.num_data_lanes;

	mutex_lock(&sc1220hiot->mutex);

	mode = sc1220hiot_find_best_fit(sc1220hiot, fmt);
	fmt->format.code = mode->bus_fmt;
	fmt->format.width = mode->width;
	fmt->format.height = mode->height;
	fmt->format.field = V4L2_FIELD_NONE;
	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY) {
#ifdef CONFIG_VIDEO_V4L2_SUBDEV_API
		*v4l2_subdev_get_try_format(sd, cfg, fmt->pad) = fmt->format;
#else
		mutex_unlock(&sc1220hiot->mutex);
		return -ENOTTY;
#endif
	} else {
		sc1220hiot->cur_mode = mode;
		h_blank = mode->hts_def - mode->width;
		__v4l2_ctrl_modify_range(sc1220hiot->hblank, h_blank,
					 h_blank, 1, h_blank);
		vblank_def = mode->vts_def - mode->height;
		__v4l2_ctrl_modify_range(sc1220hiot->vblank, vblank_def,
					 SC1220HIOT_VTS_MAX - mode->height,
					 1, vblank_def);
		dst_link_freq = mode->link_freq_idx;
		dst_pixel_rate = (u32)link_freq_menu_items[mode->link_freq_idx] /
						 mode->bpp * 2 * lanes;
		__v4l2_ctrl_s_ctrl_int64(sc1220hiot->pixel_rate,
					 dst_pixel_rate);
		__v4l2_ctrl_s_ctrl(sc1220hiot->link_freq,
				   dst_link_freq);
		sc1220hiot->cur_fps = mode->max_fps;
	}
	mutex_unlock(&sc1220hiot->mutex);

	return 0;
}

static int sc1220hiot_get_fmt(struct v4l2_subdev *sd,
			   struct v4l2_subdev_pad_config *cfg,
			   struct v4l2_subdev_format *fmt)
{
	struct sc1220hiot *sc1220hiot = to_sc1220hiot(sd);
	const struct sc1220hiot_mode *mode;

	mutex_lock(&sc1220hiot->mutex);
	mode = sc1220hiot->cur_mode;
	if (fmt->which == V4L2_SUBDEV_FORMAT_TRY) {
#ifdef CONFIG_VIDEO_V4L2_SUBDEV_API
		fmt->format = *v4l2_subdev_get_try_format(sd, cfg, fmt->pad);
#else
		mutex_unlock(&sc1220hiot->mutex);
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
	mutex_unlock(&sc1220hiot->mutex);
	return 0;
}

static int sc1220hiot_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_pad_config *cfg,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index >= ARRAY_SIZE(bus_code))
		return -EINVAL;
	code->code = bus_code[code->index];

	return 0;
}

static int sc1220hiot_enum_frame_sizes(struct v4l2_subdev *sd,
				    struct v4l2_subdev_pad_config *cfg,
				    struct v4l2_subdev_frame_size_enum *fse)
{
	struct sc1220hiot *sc1220hiot = to_sc1220hiot(sd);

	if (fse->index >= sc1220hiot->cfg_num)
		return -EINVAL;

	if (fse->code != sc1220hiot->supported_modes[fse->index].bus_fmt)
		return -EINVAL;

	fse->min_width  = sc1220hiot->supported_modes[fse->index].width;
	fse->max_width  = sc1220hiot->supported_modes[fse->index].width;
	fse->max_height = sc1220hiot->supported_modes[fse->index].height;
	fse->min_height = sc1220hiot->supported_modes[fse->index].height;

	return 0;
}

static int sc1220hiot_enable_test_pattern(struct sc1220hiot *sc1220hiot, u32 pattern)
{
	struct device *dev = &sc1220hiot->client->dev;
	int ret = 0;

	dev_dbg(dev, "set pattern 0x%x\n", pattern);
	switch (pattern) {
	case 0:
		ret = sc1220hiot_write_reg(sc1220hiot->client, 0x206b,
				 SC1220HIOT_REG_VALUE_08BIT, 0x00);
		ret |= sc1220hiot_write_reg(sc1220hiot->client, 0x206c,
				 SC1220HIOT_REG_VALUE_08BIT, 0x00);
		ret |= sc1220hiot_write_reg(sc1220hiot->client, 0x206d,
				 SC1220HIOT_REG_VALUE_08BIT, 0x00);
		ret |= sc1220hiot_write_reg(sc1220hiot->client, 0x2080,
				 SC1220HIOT_REG_VALUE_08BIT, 0x07);
		break;

	case 1:
		ret = sc1220hiot_write_reg(sc1220hiot->client, 0x206b,
				 SC1220HIOT_REG_VALUE_08BIT, 0xa0);
		ret |= sc1220hiot_write_reg(sc1220hiot->client, 0x206c,
				 SC1220HIOT_REG_VALUE_08BIT, 0xff);
		ret |= sc1220hiot_write_reg(sc1220hiot->client, 0x206d,
				 SC1220HIOT_REG_VALUE_08BIT, 0xff);
		ret |= sc1220hiot_write_reg(sc1220hiot->client, 0x2080,
				 SC1220HIOT_REG_VALUE_08BIT, 0x17);
		break;

	case 2:
		ret = sc1220hiot_write_reg(sc1220hiot->client, 0x206b,
				 SC1220HIOT_REG_VALUE_08BIT, 0x80);
		ret |= sc1220hiot_write_reg(sc1220hiot->client, 0x206c,
				 SC1220HIOT_REG_VALUE_08BIT, 0x00);
		ret |= sc1220hiot_write_reg(sc1220hiot->client, 0x206d,
				 SC1220HIOT_REG_VALUE_08BIT, 0x10);
		ret |= sc1220hiot_write_reg(sc1220hiot->client, 0x2080,
				 SC1220HIOT_REG_VALUE_08BIT, 0x17);
		break;

	case 3:
		ret = sc1220hiot_write_reg(sc1220hiot->client, 0x206b,
				 SC1220HIOT_REG_VALUE_08BIT, 0xb7);
		ret |= sc1220hiot_write_reg(sc1220hiot->client, 0x206c,
				 SC1220HIOT_REG_VALUE_08BIT, 0xff);
		ret |= sc1220hiot_write_reg(sc1220hiot->client, 0x206d,
				 SC1220HIOT_REG_VALUE_08BIT, 0xff);
		ret |= sc1220hiot_write_reg(sc1220hiot->client, 0x2080,
				 SC1220HIOT_REG_VALUE_08BIT, 0x17);
		break;

	case 4:
		ret = sc1220hiot_write_reg(sc1220hiot->client, 0x206b,
				 SC1220HIOT_REG_VALUE_08BIT, 0xb6);
		ret |= sc1220hiot_write_reg(sc1220hiot->client, 0x206c,
				 SC1220HIOT_REG_VALUE_08BIT, 0xff);
		ret |= sc1220hiot_write_reg(sc1220hiot->client, 0x206d,
				 SC1220HIOT_REG_VALUE_08BIT, 0xff);
		ret |= sc1220hiot_write_reg(sc1220hiot->client, 0x2080,
				 SC1220HIOT_REG_VALUE_08BIT, 0x17);
		break;

	case 5:
		ret = sc1220hiot_write_reg(sc1220hiot->client, 0x206b,
				 SC1220HIOT_REG_VALUE_08BIT, 0xb5);
		ret |= sc1220hiot_write_reg(sc1220hiot->client, 0x206c,
				 SC1220HIOT_REG_VALUE_08BIT, 0xff);
		ret |= sc1220hiot_write_reg(sc1220hiot->client, 0x206d,
				 SC1220HIOT_REG_VALUE_08BIT, 0xff);
		ret |= sc1220hiot_write_reg(sc1220hiot->client, 0x2080,
				 SC1220HIOT_REG_VALUE_08BIT, 0x17);
		break;

	case 6:
		ret = sc1220hiot_write_reg(sc1220hiot->client, 0x206b,
				 SC1220HIOT_REG_VALUE_08BIT, 0xb3);
		ret |= sc1220hiot_write_reg(sc1220hiot->client, 0x206c,
				 SC1220HIOT_REG_VALUE_08BIT, 0xff);
		ret |= sc1220hiot_write_reg(sc1220hiot->client, 0x206d,
				 SC1220HIOT_REG_VALUE_08BIT, 0xff);
		ret |= sc1220hiot_write_reg(sc1220hiot->client, 0x2080,
				 SC1220HIOT_REG_VALUE_08BIT, 0x17);
		break;

	default:
		dev_warn(dev, "%s Unhandled pattern:0x%x\n",
			 __func__, pattern);
		break;
	}

	return ret;
}

static int sc1220hiot_g_frame_interval(struct v4l2_subdev *sd,
				    struct v4l2_subdev_frame_interval *fi)
{
	struct sc1220hiot *sc1220hiot = to_sc1220hiot(sd);
	const struct sc1220hiot_mode *mode = sc1220hiot->cur_mode;

	if (sc1220hiot->streaming)
		fi->interval = sc1220hiot->cur_fps;
	else
		fi->interval = mode->max_fps;
	return 0;
}

static const struct sc1220hiot_mode *sc1220hiot_find_mode(struct sc1220hiot *sc1220hiot, int fps)
{
	const struct sc1220hiot_mode *mode = NULL;
	const struct sc1220hiot_mode *match = NULL;
	int cur_fps = 0;
	int i = 0;

	for (i = 0; i < sc1220hiot->cfg_num; i++) {
		mode = &sc1220hiot->supported_modes[i];
		if (mode->width == sc1220hiot->cur_mode->width &&
		    mode->height == sc1220hiot->cur_mode->height &&
		    mode->hdr_mode == sc1220hiot->cur_mode->hdr_mode &&
		    mode->bus_fmt == sc1220hiot->cur_mode->bus_fmt) {
			cur_fps = DIV_ROUND_CLOSEST(mode->max_fps.denominator, mode->max_fps.numerator);
			if (cur_fps == fps) {
				match = mode;
				break;
			}
		}
	}

	return match;
}

static int sc1220hiot_s_frame_interval(struct v4l2_subdev *sd,
				   struct v4l2_subdev_frame_interval *fi)
{
	struct sc1220hiot *sc1220hiot = to_sc1220hiot(sd);
	const struct sc1220hiot_mode *mode = NULL;
	struct v4l2_fract *fract = &fi->interval;
	s64 h_blank, vblank_def;
	u64 pixel_rate = 0;
	int fps;

	if (sc1220hiot->streaming)
		return -EBUSY;

	if (fi->pad != 0)
		return -EINVAL;

	if (fract->numerator == 0) {
		v4l2_err(sd, "error param, check interval param\n");
		return -EINVAL;
	}
	fps = DIV_ROUND_CLOSEST(fract->denominator, fract->numerator);
	mode = sc1220hiot_find_mode(sc1220hiot, fps);
	if (mode == NULL) {
		v4l2_err(sd, "couldn't match fi\n");
		return -EINVAL;
	}

	sc1220hiot->cur_mode = mode;

	h_blank = mode->hts_def - mode->width;
	__v4l2_ctrl_modify_range(sc1220hiot->hblank, h_blank,
				 h_blank, 1, h_blank);
	vblank_def = mode->vts_def - mode->height;
	__v4l2_ctrl_modify_range(sc1220hiot->vblank, vblank_def,
				 SC1220HIOT_VTS_MAX - mode->height,
				 1, vblank_def);
	pixel_rate = (u32)link_freq_menu_items[mode->link_freq_idx] /
		     mode->bpp * 2 * mode->lanes;

	__v4l2_ctrl_s_ctrl_int64(sc1220hiot->pixel_rate,
				 pixel_rate);
	__v4l2_ctrl_s_ctrl(sc1220hiot->link_freq,
			   mode->link_freq_idx);
	sc1220hiot->cur_fps = mode->max_fps;

	return 0;
}

static int sc1220hiot_g_mbus_config(struct v4l2_subdev *sd,
				unsigned int pad_id,
				struct v4l2_mbus_config *config)
{
	struct sc1220hiot *sc1220hiot = to_sc1220hiot(sd);
	u8 lanes = sc1220hiot->cur_mode->lanes;
	u32 val = 1 << (lanes - 1) |
		  V4L2_MBUS_CSI2_CHANNEL_0 |
		  V4L2_MBUS_CSI2_CONTINUOUS_CLOCK;

	if (sc1220hiot->cur_mode->hdr_mode != NO_HDR)
		val |= V4L2_MBUS_CSI2_CHANNEL_1;
	if (sc1220hiot->cur_mode->hdr_mode == HDR_X3)
		val |= V4L2_MBUS_CSI2_CHANNEL_2;

	config->type = V4L2_MBUS_CSI2_DPHY;
	config->flags = val;

	return 0;
}

static void sc1220hiot_get_module_inf(struct sc1220hiot *sc1220hiot,
				   struct rkmodule_inf *inf)
{
	memset(inf, 0, sizeof(*inf));
	strscpy(inf->base.sensor, SC1220HIOT_NAME, sizeof(inf->base.sensor));
	strscpy(inf->base.module, sc1220hiot->module_name,
		sizeof(inf->base.module));
	strscpy(inf->base.lens, sc1220hiot->lens_name, sizeof(inf->base.lens));
}

static int sc1220hiot_set_setting(struct sc1220hiot *sc1220hiot, struct rk_sensor_setting *setting)
{
	int i = 0;
	int cur_fps = 0;
	s64 h_blank, vblank_def;
	u64 pixel_rate = 0;
	const struct sc1220hiot_mode *mode = NULL;
	const struct sc1220hiot_mode *match = NULL;
	u8 lane = sc1220hiot->bus_cfg.bus.mipi_csi2.num_data_lanes;

	dev_info(&sc1220hiot->client->dev,
		"sensor setting: %d x %d, fps:%d fmt:%d, mode:%d\n",
		setting->width, setting->height,
		setting->fps, setting->fmt, setting->mode);

	for (i = 0; i < sc1220hiot->cfg_num; i++) {
		mode = &sc1220hiot->supported_modes[i];
		if (mode->width == setting->width &&
		    mode->height == setting->height &&
		    mode->hdr_mode == setting->mode &&
		    mode->bus_fmt == setting->fmt) {
			cur_fps = DIV_ROUND_CLOSEST(mode->max_fps.denominator, mode->max_fps.numerator);
			if (cur_fps == setting->fps) {
				match = mode;
				break;
			}
		}
	}

	if (match) {
		dev_dbg(&sc1220hiot->client->dev, "%s: match the support mode, idx:%d\n",
			__func__, i);
		sc1220hiot->cur_mode = match;

		h_blank = match->hts_def - match->width;
		__v4l2_ctrl_modify_range(sc1220hiot->hblank, h_blank,
					 h_blank, 1, h_blank);
		vblank_def = match->vts_def - match->height;
		__v4l2_ctrl_modify_range(sc1220hiot->vblank, vblank_def,
					 SC1220HIOT_VTS_MAX - match->height,
					 1, vblank_def);

		__v4l2_ctrl_s_ctrl(sc1220hiot->link_freq, match->link_freq_idx);
		pixel_rate = (u32)link_freq_menu_items[match->link_freq_idx] /
			     match->bpp * 2 * lane;
		__v4l2_ctrl_s_ctrl_int64(sc1220hiot->pixel_rate, pixel_rate);
		dev_info(&sc1220hiot->client->dev, "freq_idx:%d pixel_rate:%lld\n",
			match->link_freq_idx, pixel_rate);

		sc1220hiot->cur_vts = match->vts_def;
		sc1220hiot->cur_fps = match->max_fps;

		dev_info(&sc1220hiot->client->dev, "hts_def:%d cur_vts:%d cur_fps:%d\n",
			match->hts_def, match->vts_def,
			sc1220hiot->cur_fps.denominator / sc1220hiot->cur_fps.numerator);
	} else {
		dev_err(&sc1220hiot->client->dev, "couldn't match the support modes\n");
		return -EINVAL;
	}

	return 0;
}

static long sc1220hiot_ioctl(struct v4l2_subdev *sd, unsigned int cmd, void *arg)
{
	struct sc1220hiot *sc1220hiot = to_sc1220hiot(sd);
	struct rkmodule_hdr_cfg *hdr;
	struct rk_sensor_setting *setting;
	u32 i, h, w;
	long ret = 0;
	u32 stream = 0;
	u32 dst_link_freq = 0;
	u64 dst_pixel_rate = 0;
	u8 lanes = sc1220hiot->bus_cfg.bus.mipi_csi2.num_data_lanes;
	const struct sc1220hiot_mode *mode;
	int cur_best_fit = -1;
	int cur_best_fit_dist = -1;
	int cur_dist, cur_fps, dst_fps;
	u32 *sync_mode = NULL;

	switch (cmd) {
	case RKMODULE_GET_MODULE_INFO:
		sc1220hiot_get_module_inf(sc1220hiot, (struct rkmodule_inf *)arg);
		break;
	case RKMODULE_GET_HDR_CFG:
		hdr = (struct rkmodule_hdr_cfg *)arg;
		hdr->esp.mode = HDR_NORMAL_VC;
		hdr->hdr_mode = sc1220hiot->cur_mode->hdr_mode;
		break;

	case RKMODULE_SET_HDR_CFG:
		hdr = (struct rkmodule_hdr_cfg *)arg;
		mutex_lock(&sc1220hiot->mutex);
		if (hdr->hdr_mode == sc1220hiot->cur_mode->hdr_mode) {
			mutex_unlock(&sc1220hiot->mutex);
			return 0;
		}
		w = sc1220hiot->cur_mode->width;
		h = sc1220hiot->cur_mode->height;
		dst_fps = DIV_ROUND_CLOSEST(sc1220hiot->cur_mode->max_fps.denominator,
			sc1220hiot->cur_mode->max_fps.numerator);
		for (i = 0; i < sc1220hiot->cfg_num; i++) {
			if (w == sc1220hiot->supported_modes[i].width &&
			    h == sc1220hiot->supported_modes[i].height &&
			    sc1220hiot->supported_modes[i].hdr_mode == hdr->hdr_mode &&
			    sc1220hiot->supported_modes[i].bus_fmt == sc1220hiot->cur_mode->bus_fmt) {
				cur_fps = DIV_ROUND_CLOSEST(sc1220hiot->supported_modes[i].max_fps.denominator,
					sc1220hiot->supported_modes[i].max_fps.numerator);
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
			dev_err(&sc1220hiot->client->dev,
				"not find hdr mode:%d %dx%d config\n",
				hdr->hdr_mode, w, h);
			ret = -EINVAL;
		} else {
			sc1220hiot->cur_mode = &sc1220hiot->supported_modes[cur_best_fit];
			mode = sc1220hiot->cur_mode;
			w = mode->hts_def - mode->width;
			h = mode->vts_def - mode->height;
			__v4l2_ctrl_modify_range(sc1220hiot->hblank, w, w, 1, w);
			__v4l2_ctrl_modify_range(sc1220hiot->vblank, h,
						 SC1220HIOT_VTS_MAX - sc1220hiot->cur_mode->height, 1, h);
			sc1220hiot->cur_fps = sc1220hiot->cur_mode->max_fps;

			dst_link_freq = mode->link_freq_idx;
			dst_pixel_rate = (u32)link_freq_menu_items[mode->link_freq_idx] /
						mode->bpp * 2 * lanes;
			__v4l2_ctrl_s_ctrl_int64(sc1220hiot->pixel_rate,
						 dst_pixel_rate);
			__v4l2_ctrl_s_ctrl(sc1220hiot->link_freq,
					   dst_link_freq);
		}
		mutex_unlock(&sc1220hiot->mutex);
		break;
	case PREISP_CMD_SET_HDRAE_EXP:
		sc1220hiot_set_hdrae(sc1220hiot, arg);
		if (sc1220hiot->cam_sw_inf)
			memcpy(&sc1220hiot->cam_sw_inf->hdr_ae, (struct preisp_hdrae_exp_s *)(arg),
				sizeof(struct preisp_hdrae_exp_s));
		break;
	case RKMODULE_SET_QUICK_STREAM:

		stream = *((u32 *)arg);


		if (sc1220hiot->standby_hw) {	/* hardware standby */
			if (stream) {
				u32 val;

				/* pwdn gpio pull up */
				if (!IS_ERR(sc1220hiot->pwdn_gpio))
					gpiod_set_value_cansleep(sc1220hiot->pwdn_gpio, 1);
				// Make sure __v4l2_ctrl_handler_setup can be called correctly
				sc1220hiot->is_standby = false;
				/* mipi clk on */
				ret |= sc1220hiot_write_reg(sc1220hiot->client, SC1220HIOT_REG_MIPI_CTRL,
							 SC1220HIOT_REG_VALUE_08BIT,
							 SC1220HIOT_MIPI_CTRL_ON);
				/* adjust timing */
				ret |= sc1220hiot_read_reg(sc1220hiot->client, SC1220HIOT_REG_PLL1,
							SC1220HIOT_REG_VALUE_08BIT, &val);
				val &= ~SC1220HIOT_PLL_BIT_MASK;
				ret |= sc1220hiot_write_reg(sc1220hiot->client, SC1220HIOT_REG_PLL1,
							 SC1220HIOT_REG_VALUE_08BIT,
							 val);
				ret |= sc1220hiot_read_reg(sc1220hiot->client, SC1220HIOT_REG_PLL2,
							SC1220HIOT_REG_VALUE_08BIT, &val);
				val &= ~SC1220HIOT_PLL_BIT_MASK;
				ret |= sc1220hiot_write_reg(sc1220hiot->client, SC1220HIOT_REG_PLL2,
							 SC1220HIOT_REG_VALUE_08BIT,
							 val);

				#if IS_REACHABLE(CONFIG_VIDEO_CAM_SLEEP_WAKEUP)
				if (__v4l2_ctrl_handler_setup(&sc1220hiot->ctrl_handler))
					dev_err(&sc1220hiot->client->dev, "__v4l2_ctrl_handler_setup fail!");
				if (sc1220hiot->cur_mode->hdr_mode != NO_HDR &&
				    sc1220hiot->cam_sw_inf) {
					ret |= sc1220hiot_set_hdrae(sc1220hiot,
								    &sc1220hiot->cam_sw_inf->hdr_ae);
					if (ret)
						dev_err(&sc1220hiot->client->dev,
							"init exp fail in hdr mode\n");
				}
				#endif

				/* stream on */
				ret |= sc1220hiot_write_reg(sc1220hiot->client, SC1220HIOT_REG_CTRL_MODE,
							 SC1220HIOT_REG_VALUE_08BIT,
							 SC1220HIOT_MODE_STREAMING);
				usleep_range(1000, 2000);
				dev_info(&sc1220hiot->client->dev,
					"quickstream, streaming on: exit hw standby mode\n");
			} else {
				u32 val;

				/* adjust timing */
				ret |= sc1220hiot_read_reg(sc1220hiot->client, SC1220HIOT_REG_PLL1,
							SC1220HIOT_REG_VALUE_08BIT, &val);
				val |= SC1220HIOT_PLL_BIT_MASK;
				ret |= sc1220hiot_write_reg(sc1220hiot->client, SC1220HIOT_REG_PLL1,
							 SC1220HIOT_REG_VALUE_08BIT,
							 val);
				ret |= sc1220hiot_read_reg(sc1220hiot->client, SC1220HIOT_REG_PLL2,
							SC1220HIOT_REG_VALUE_08BIT, &val);
				val |= SC1220HIOT_PLL_BIT_MASK;
				ret |= sc1220hiot_write_reg(sc1220hiot->client, SC1220HIOT_REG_PLL2,
							 SC1220HIOT_REG_VALUE_08BIT,
							 val);
				/* stream off */
				ret |= sc1220hiot_write_reg(sc1220hiot->client, SC1220HIOT_REG_CTRL_MODE,
							 SC1220HIOT_REG_VALUE_08BIT,
							 SC1220HIOT_MODE_SW_STANDBY);
				/* mipi clk off */
				ret |= sc1220hiot_write_reg(sc1220hiot->client, SC1220HIOT_REG_MIPI_CTRL,
							 SC1220HIOT_REG_VALUE_08BIT,
							 SC1220HIOT_MIPI_CTRL_OFF);
				/* pwnd gpio pull down */
				if (!IS_ERR(sc1220hiot->pwdn_gpio))
					gpiod_set_value_cansleep(sc1220hiot->pwdn_gpio, 0);
				dev_info(&sc1220hiot->client->dev,
					"quickstream, streaming off: enter hw standby mode\n");
				sc1220hiot->is_standby = true;
			}
		} else {	/* software standby */
			if (stream) {
				ret |= sc1220hiot_write_reg(sc1220hiot->client, SC1220HIOT_REG_MIPI_CTRL,
							 SC1220HIOT_REG_VALUE_08BIT,
							 SC1220HIOT_MIPI_CTRL_ON);
				ret |= sc1220hiot_write_reg(sc1220hiot->client, SC1220HIOT_REG_CTRL_MODE,
							 SC1220HIOT_REG_VALUE_08BIT,
							 SC1220HIOT_MODE_STREAMING);
				dev_info(&sc1220hiot->client->dev,
					"quickstream, streaming on: exit soft standby mode\n");
			} else {
				ret |= sc1220hiot_write_reg(sc1220hiot->client, SC1220HIOT_REG_CTRL_MODE,
							SC1220HIOT_REG_VALUE_08BIT,
							SC1220HIOT_MODE_SW_STANDBY);
				ret |= sc1220hiot_write_reg(sc1220hiot->client, SC1220HIOT_REG_MIPI_CTRL,
							 SC1220HIOT_REG_VALUE_08BIT,
							 SC1220HIOT_MIPI_CTRL_OFF);
				dev_info(&sc1220hiot->client->dev,
					"quickstream, streaming off: enter soft standby mode\n");
			}
		}
		break;
	case RKCIS_CMD_SELECT_SETTING:
		setting = (struct rk_sensor_setting *)arg;
		mutex_lock(&sc1220hiot->mutex);
		ret = sc1220hiot_set_setting(sc1220hiot, setting);
		mutex_unlock(&sc1220hiot->mutex);
		break;
	case RKMODULE_GET_SYNC_MODE:
		sync_mode = (u32 *)arg;
		*sync_mode = sc1220hiot->sync_mode;
		break;
	case RKMODULE_SET_SYNC_MODE:
		sync_mode = (u32 *)arg;
		sc1220hiot->sync_mode = *sync_mode;
		break;
	default:
		ret = -ENOIOCTLCMD;
		break;
	}

	return ret;
}

#ifdef CONFIG_COMPAT
static long sc1220hiot_compat_ioctl32(struct v4l2_subdev *sd,
				   unsigned int cmd, unsigned long arg)
{
	void __user *up = compat_ptr(arg);
	struct rkmodule_inf *inf;
	struct rkmodule_hdr_cfg *hdr;
	struct preisp_hdrae_exp_s *hdrae;
	struct rk_sensor_setting *setting;
	long ret;
	u32 stream = 0;
	u32 sync_mode_val = 0;

	switch (cmd) {
	case RKMODULE_GET_MODULE_INFO:
		inf = kzalloc(sizeof(*inf), GFP_KERNEL);
		if (!inf) {
			ret = -ENOMEM;
			return ret;
		}

		ret = sc1220hiot_ioctl(sd, cmd, inf);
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

		ret = sc1220hiot_ioctl(sd, cmd, hdr);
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
			ret = sc1220hiot_ioctl(sd, cmd, hdr);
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
			ret = sc1220hiot_ioctl(sd, cmd, hdrae);
		else
			ret = -EFAULT;
		kfree(hdrae);
		break;
	case RKMODULE_SET_QUICK_STREAM:
		ret = copy_from_user(&stream, up, sizeof(u32));
		if (!ret)
			ret = sc1220hiot_ioctl(sd, cmd, &stream);
		else
			ret = -EFAULT;
		break;
	case RKCIS_CMD_SELECT_SETTING:
		setting = kzalloc(sizeof(*setting), GFP_KERNEL);
		if (!setting) {
			ret = -ENOMEM;
			return ret;
		}

		ret = copy_from_user(setting, up, sizeof(*setting));
		if (!ret)
			ret = sc1220hiot_ioctl(sd, cmd, setting);
		else
			ret = -EFAULT;
		kfree(setting);
		break;
	case RKMODULE_GET_SYNC_MODE:
		ret = sc1220hiot_ioctl(sd, cmd, &sync_mode_val);
		if (!ret) {
			ret = copy_to_user(up, &sync_mode_val, sizeof(u32));
			if (ret)
				ret = -EFAULT;
		}
		break;
	case RKMODULE_SET_SYNC_MODE:
		ret = copy_from_user(&sync_mode_val, up, sizeof(u32));
		if (!ret)
			ret = sc1220hiot_ioctl(sd, cmd, &sync_mode_val);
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

static int __sc1220hiot_start_stream(struct sc1220hiot *sc1220hiot)
{
	int ret = 0;

	if (!sc1220hiot->is_thunderboot) {
		ret = sc1220hiot_write_array(sc1220hiot->client, sc1220hiot->cur_mode->reg_list);
		if (ret)
			return ret;
		/* In case these controls are set before streaming */
		ret = __v4l2_ctrl_handler_setup(&sc1220hiot->ctrl_handler);
		if (ret)
			return ret;
		if (sc1220hiot->has_init_exp && sc1220hiot->cur_mode->hdr_mode != NO_HDR) {
			ret = sc1220hiot_ioctl(&sc1220hiot->subdev, PREISP_CMD_SET_HDRAE_EXP,
				&sc1220hiot->init_hdrae_exp);
			if (ret) {
				dev_err(&sc1220hiot->client->dev,
					"init exp fail in hdr mode\n");
				return ret;
			}
		}
	}
	ret |= sc1220hiot_write_reg(sc1220hiot->client, SC1220HIOT_REG_CTRL_MODE,
		SC1220HIOT_REG_VALUE_08BIT, SC1220HIOT_MODE_STREAMING);
	usleep_range(1000, 2000);
	return ret;
}

static int __sc1220hiot_stop_stream(struct sc1220hiot *sc1220hiot)
{
	sc1220hiot->has_init_exp = false;
	if (sc1220hiot->is_tb_ref_held) {
		sc1220hiot->is_tb_ref_held = false;
		pm_runtime_put(&sc1220hiot->client->dev);
	}
	if (sc1220hiot->is_thunderboot)
		sc1220hiot->is_first_streamoff = true;
	return sc1220hiot_write_reg(sc1220hiot->client, SC1220HIOT_REG_CTRL_MODE,
				 SC1220HIOT_REG_VALUE_08BIT, SC1220HIOT_MODE_SW_STANDBY);
}

static int __sc1220hiot_power_on(struct sc1220hiot *sc1220hiot);
static int sc1220hiot_s_stream(struct v4l2_subdev *sd, int on)
{
	struct sc1220hiot *sc1220hiot = to_sc1220hiot(sd);
	struct i2c_client *client = sc1220hiot->client;
	int ret = 0;

	mutex_lock(&sc1220hiot->mutex);
	on = !!on;
	if (on == sc1220hiot->streaming)
		goto unlock_and_return;
	if (on) {
		if (sc1220hiot->is_thunderboot && rkisp_tb_get_state() == RKISP_TB_NG) {
			sc1220hiot->is_thunderboot = false;
			ret = __sc1220hiot_power_on(sc1220hiot);
			if (ret) {
				sc1220hiot->is_thunderboot = true;
				goto unlock_and_return;
			}
			sc1220hiot->is_thunderboot_ng = true;
		}
		ret = pm_runtime_get_sync(&client->dev);
		if (ret < 0) {
			pm_runtime_put_noidle(&client->dev);
			if (sc1220hiot->is_thunderboot_ng) {
				sc1220hiot->is_thunderboot_ng = false;
				sc1220hiot->is_thunderboot = true;
				clk_disable_unprepare(sc1220hiot->xvclk);
				if (!IS_ERR(sc1220hiot->pwdn_gpio))
					gpiod_set_value_cansleep(sc1220hiot->pwdn_gpio, 0);
				if (!IS_ERR(sc1220hiot->reset_gpio))
					gpiod_set_value_cansleep(sc1220hiot->reset_gpio, 0);
				if (!IS_ERR_OR_NULL(sc1220hiot->pins_sleep))
					pinctrl_select_state(sc1220hiot->pinctrl,
							     sc1220hiot->pins_sleep);
				if (sc1220hiot->is_regulators_enabled) {
					regulator_bulk_disable(SC1220HIOT_NUM_SUPPLIES,
							       sc1220hiot->supplies);
					sc1220hiot->is_regulators_enabled = false;
				}
			}
			goto unlock_and_return;
		}
		ret = __sc1220hiot_start_stream(sc1220hiot);
		if (ret) {
			v4l2_err(sd, "start stream failed while write regs\n");
			pm_runtime_put(&client->dev);
			goto unlock_and_return;
		}
	} else {
		__sc1220hiot_stop_stream(sc1220hiot);
		pm_runtime_put(&client->dev);
	}

	sc1220hiot->streaming = on;
unlock_and_return:
	mutex_unlock(&sc1220hiot->mutex);
	return ret;
}

static int sc1220hiot_s_power(struct v4l2_subdev *sd, int on)
{
	struct sc1220hiot *sc1220hiot = to_sc1220hiot(sd);
	struct i2c_client *client = sc1220hiot->client;
	int ret = 0;

	mutex_lock(&sc1220hiot->mutex);

	/* If the power state is not modified - no work to do. */
	if (sc1220hiot->power_on == !!on)
		goto unlock_and_return;

	if (on) {
		ret = pm_runtime_get_sync(&client->dev);
		if (ret < 0) {
			pm_runtime_put_noidle(&client->dev);
			goto unlock_and_return;
		}

		if (!sc1220hiot->is_thunderboot) {
			ret = sc1220hiot_write_array(sc1220hiot->client,
				sc1220hiot->cur_mode->global_reg_list);
			if (ret) {
				v4l2_err(sd, "could not set init registers\n");
				pm_runtime_put_noidle(&client->dev);
				goto unlock_and_return;
			}
		}

		sc1220hiot->power_on = true;
	} else {
		pm_runtime_put(&client->dev);
		sc1220hiot->power_on = false;
	}

unlock_and_return:
	mutex_unlock(&sc1220hiot->mutex);

	return ret;
}

/* Calculate the delay in us by clock rate and clock cycles */
static inline u32 sc1220hiot_cal_delay(u32 cycles, struct sc1220hiot *sc1220hiot)
{
	return DIV_ROUND_UP(cycles, sc1220hiot->cur_mode->mclk / 1000 / 1000);
}

static int __sc1220hiot_power_on(struct sc1220hiot *sc1220hiot)
{
	int ret;
	u32 delay_us;
	struct device *dev = &sc1220hiot->client->dev;

	if (!IS_ERR_OR_NULL(sc1220hiot->pins_default)) {
		ret = pinctrl_select_state(sc1220hiot->pinctrl,
					   sc1220hiot->pins_default);
		if (ret < 0)
			dev_err(dev, "could not set pins\n");
	}
	ret = clk_set_rate(sc1220hiot->xvclk, sc1220hiot->cur_mode->mclk);
	if (ret < 0)
		dev_warn(dev, "Failed to set xvclk rate (%dHz)\n", sc1220hiot->cur_mode->mclk);
	if (clk_get_rate(sc1220hiot->xvclk) != sc1220hiot->cur_mode->mclk)
		dev_warn(dev, "xvclk mismatched, modes are based on %dHz\n",
			 sc1220hiot->cur_mode->mclk);
	ret = clk_prepare_enable(sc1220hiot->xvclk);
	if (ret < 0) {
		dev_err(dev, "Failed to enable xvclk\n");
		return ret;
	}

	cam_sw_regulator_bulk_init(sc1220hiot->cam_sw_inf, SC1220HIOT_NUM_SUPPLIES, sc1220hiot->supplies);

	if (sc1220hiot->is_thunderboot)
		return 0;


	if (!IS_ERR(sc1220hiot->reset_gpio))
		gpiod_set_value_cansleep(sc1220hiot->reset_gpio, 0);

	ret = regulator_bulk_enable(SC1220HIOT_NUM_SUPPLIES, sc1220hiot->supplies);
	if (ret < 0) {
		dev_err(dev, "Failed to enable regulators\n");
		goto disable_clk;
	}
	sc1220hiot->is_regulators_enabled = true;

	usleep_range(1000, 2000);

	if (!IS_ERR(sc1220hiot->reset_gpio))
		gpiod_set_value_cansleep(sc1220hiot->reset_gpio, 1);

	usleep_range(500, 1000);
	if (!IS_ERR(sc1220hiot->pwdn_gpio))
		gpiod_set_value_cansleep(sc1220hiot->pwdn_gpio, 1);
	usleep_range(4500, 5000);

	if (!IS_ERR(sc1220hiot->reset_gpio))
		usleep_range(6000, 8000);
	else
		usleep_range(12000, 16000);

	/* 8192 cycles prior to first SCCB transaction */
	delay_us = sc1220hiot_cal_delay(8192, sc1220hiot);
	usleep_range(delay_us, delay_us * 2);

	return 0;

disable_clk:
	clk_disable_unprepare(sc1220hiot->xvclk);

	return ret;
}

static void __sc1220hiot_power_off(struct sc1220hiot *sc1220hiot)
{
	int ret;
	struct device *dev = &sc1220hiot->client->dev;

	clk_disable_unprepare(sc1220hiot->xvclk);
	if (sc1220hiot->is_thunderboot_ng) {
		sc1220hiot->is_thunderboot_ng = false;
		/* Extra clk from NG manual power_on; regulator pairs below. */
		clk_disable_unprepare(sc1220hiot->xvclk);
	}
	if (sc1220hiot->is_thunderboot) {
		if (sc1220hiot->is_first_streamoff) {
			sc1220hiot->is_thunderboot = false;
			sc1220hiot->is_first_streamoff = false;
		} else {
			return;
		}
	}

	if (!IS_ERR(sc1220hiot->pwdn_gpio))
		gpiod_set_value_cansleep(sc1220hiot->pwdn_gpio, 0);
	if (!IS_ERR(sc1220hiot->reset_gpio))
		gpiod_set_value_cansleep(sc1220hiot->reset_gpio, 0);
	if (!IS_ERR_OR_NULL(sc1220hiot->pins_sleep)) {
		ret = pinctrl_select_state(sc1220hiot->pinctrl,
					   sc1220hiot->pins_sleep);
		if (ret < 0)
			dev_dbg(dev, "could not set pins\n");
	}
	if (sc1220hiot->is_regulators_enabled) {
		regulator_bulk_disable(SC1220HIOT_NUM_SUPPLIES, sc1220hiot->supplies);
		sc1220hiot->is_regulators_enabled = false;
	}
}

#if IS_REACHABLE(CONFIG_VIDEO_CAM_SLEEP_WAKEUP)
static int __maybe_unused sc1220hiot_resume(struct device *dev)
{
	int ret;
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc1220hiot *sc1220hiot = to_sc1220hiot(sd);

	if (sc1220hiot->standby_hw) {
		dev_info(dev, "resume standby!");
		return 0;
	}

	cam_sw_prepare_wakeup(sc1220hiot->cam_sw_inf, dev);

	usleep_range(4000, 5000);
	cam_sw_write_array(sc1220hiot->cam_sw_inf);

	if (__v4l2_ctrl_handler_setup(&sc1220hiot->ctrl_handler))
		dev_err(dev, "__v4l2_ctrl_handler_setup fail!");

	if (sc1220hiot->has_init_exp && sc1220hiot->cur_mode->hdr_mode != NO_HDR) {	// hdr mode
		ret = sc1220hiot_ioctl(&sc1220hiot->subdev, PREISP_CMD_SET_HDRAE_EXP,
				&sc1220hiot->cam_sw_inf->hdr_ae);
		if (ret) {
			dev_err(&sc1220hiot->client->dev, "set exp fail in hdr mode\n");
			return ret;
		}
	}

	return 0;
}

static int __maybe_unused sc1220hiot_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc1220hiot *sc1220hiot = to_sc1220hiot(sd);

	if (sc1220hiot->standby_hw) {
		dev_info(dev, "suspend standby!");
		return 0;
	}

	cam_sw_write_array_cb_init(sc1220hiot->cam_sw_inf, client,
				   (void *)sc1220hiot->cur_mode->reg_list,
				   sc1220hiot_write_array_wrapper);
	cam_sw_prepare_sleep(sc1220hiot->cam_sw_inf);

	return 0;
}
#else
#define sc1220hiot_resume NULL
#define sc1220hiot_suspend NULL
#endif

static int __maybe_unused sc1220hiot_runtime_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc1220hiot *sc1220hiot = to_sc1220hiot(sd);

	return __sc1220hiot_power_on(sc1220hiot);
}

static int __maybe_unused sc1220hiot_runtime_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc1220hiot *sc1220hiot = to_sc1220hiot(sd);

	__sc1220hiot_power_off(sc1220hiot);

	return 0;
}

#ifdef CONFIG_VIDEO_V4L2_SUBDEV_API
static int sc1220hiot_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	struct sc1220hiot *sc1220hiot = to_sc1220hiot(sd);
	struct v4l2_mbus_framefmt *try_fmt =
				v4l2_subdev_get_try_format(sd, fh->pad, 0);
	const struct sc1220hiot_mode *def_mode = &sc1220hiot->supported_modes[0];

	mutex_lock(&sc1220hiot->mutex);
	/* Initialize try_fmt */
	try_fmt->width = def_mode->width;
	try_fmt->height = def_mode->height;
	try_fmt->code = def_mode->bus_fmt;
	try_fmt->field = V4L2_FIELD_NONE;

	mutex_unlock(&sc1220hiot->mutex);
	/* No crop or compose */

	return 0;
}
#endif

static int sc1220hiot_enum_frame_interval(struct v4l2_subdev *sd,
				       struct v4l2_subdev_pad_config *cfg,
				       struct v4l2_subdev_frame_interval_enum *fie)
{
	struct sc1220hiot *sc1220hiot = to_sc1220hiot(sd);

	if (fie->index >= sc1220hiot->cfg_num)
		return -EINVAL;

	fie->code = sc1220hiot->supported_modes[fie->index].bus_fmt;
	fie->width = sc1220hiot->supported_modes[fie->index].width;
	fie->height = sc1220hiot->supported_modes[fie->index].height;
	fie->interval = sc1220hiot->supported_modes[fie->index].max_fps;
	fie->reserved[0] = sc1220hiot->supported_modes[fie->index].hdr_mode;

	return 0;
}

#define CROP_START(SRC, DST) (((SRC) - (DST)) / 2 / 4 * 4)
#define CROP_SC1220HIOT_4K   0
#define DST_WIDTH_3840       3840
#define DST_HEIGHT_2160      2160

/*
 * The resolution of the driver configuration needs to be exactly
 * the same as the current output resolution of the sensor,
 * the input width of the isp needs to be 16 aligned,
 * the input height of the isp needs to be 8 aligned.
 * Can be cropped to standard resolution by this function,
 * otherwise it will crop out strange resolution according
 * to the alignment rules.
 */
static int sc1220hiot_get_selection(struct v4l2_subdev *sd,
				struct v4l2_subdev_pad_config *cfg,
				struct v4l2_subdev_selection *sel)
{
	struct sc1220hiot *sc1220hiot = to_sc1220hiot(sd);

	if (sel->target == V4L2_SEL_TGT_CROP_BOUNDS) {
		if (CROP_SC1220HIOT_4K) {
			sel->r.left = CROP_START(sc1220hiot->cur_mode->width, DST_WIDTH_3840);
			sel->r.width = DST_WIDTH_3840;
			sel->r.top = CROP_START(sc1220hiot->cur_mode->height, DST_HEIGHT_2160);
			sel->r.height = DST_HEIGHT_2160;
		} else {
			sel->r.left = CROP_START(sc1220hiot->cur_mode->width, sc1220hiot->cur_mode->width);
			sel->r.width = sc1220hiot->cur_mode->width;
			sel->r.top = CROP_START(sc1220hiot->cur_mode->height, sc1220hiot->cur_mode->height);
			sel->r.height = sc1220hiot->cur_mode->height;
		}
		return 0;
	}
	return -EINVAL;
}

static const struct dev_pm_ops sc1220hiot_pm_ops = {
	SET_RUNTIME_PM_OPS(sc1220hiot_runtime_suspend,
			   sc1220hiot_runtime_resume, NULL)
#ifdef CONFIG_VIDEO_CAM_SLEEP_WAKEUP
	SET_LATE_SYSTEM_SLEEP_PM_OPS(sc1220hiot_suspend, sc1220hiot_resume)
#endif
};

#ifdef CONFIG_VIDEO_V4L2_SUBDEV_API
static const struct v4l2_subdev_internal_ops sc1220hiot_internal_ops = {
	.open = sc1220hiot_open,
};
#endif

static const struct v4l2_subdev_core_ops sc1220hiot_core_ops = {
	.s_power = sc1220hiot_s_power,
	.ioctl = sc1220hiot_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl32 = sc1220hiot_compat_ioctl32,
#endif
};

static const struct v4l2_subdev_video_ops sc1220hiot_video_ops = {
	.s_stream = sc1220hiot_s_stream,
	.g_frame_interval = sc1220hiot_g_frame_interval,
	.s_frame_interval = sc1220hiot_s_frame_interval,
};

static const struct v4l2_subdev_pad_ops sc1220hiot_pad_ops = {
	.enum_mbus_code = sc1220hiot_enum_mbus_code,
	.enum_frame_size = sc1220hiot_enum_frame_sizes,
	.enum_frame_interval = sc1220hiot_enum_frame_interval,
	.get_fmt = sc1220hiot_get_fmt,
	.set_fmt = sc1220hiot_set_fmt,
	.get_selection = sc1220hiot_get_selection,
	.get_mbus_config = sc1220hiot_g_mbus_config,
};

static const struct v4l2_subdev_ops sc1220hiot_subdev_ops = {
	.core	= &sc1220hiot_core_ops,
	.video	= &sc1220hiot_video_ops,
	.pad	= &sc1220hiot_pad_ops,
};

static void sc1220hiot_modify_fps_info(struct sc1220hiot *sc1220hiot)
{
	const struct sc1220hiot_mode *mode = sc1220hiot->cur_mode;

	sc1220hiot->cur_fps.denominator = mode->max_fps.denominator * mode->vts_def /
				      sc1220hiot->cur_vts;
}

static int sc1220hiot_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct sc1220hiot *sc1220hiot = container_of(ctrl->handler,
					       struct sc1220hiot, ctrl_handler);
	struct i2c_client *client = sc1220hiot->client;
	s64 max;
	int ret = 0;
	int pm_ret;
	u32 val = 0, vts = 0, val_0x3227 = 0;

	/* Propagate change of current control to all related controls */
	switch (ctrl->id) {
	case V4L2_CID_VBLANK:
		if (sc1220hiot->cur_mode->hdr_mode == NO_HDR) {
			/* Update max exposure while meeting expected vblanking */
			max = sc1220hiot->cur_mode->height + ctrl->val - 16;
			__v4l2_ctrl_modify_range(sc1220hiot->exposure,
						sc1220hiot->exposure->minimum, max,
						sc1220hiot->exposure->step,
						sc1220hiot->exposure->default_value);
			break;
		}
	}

	if (sc1220hiot->standby_hw && sc1220hiot->is_standby) {
		dev_dbg(&client->dev, "%s: is_standby = true, will return\n", __func__);
		return 0;
	}

	pm_ret = pm_runtime_get_if_in_use(&client->dev);
	if (pm_ret <= 0)
		return 0;

	switch (ctrl->id) {
	case V4L2_CID_EXPOSURE:
		dev_dbg(&client->dev, "set exposure 0x%x\n", ctrl->val);
		if (sc1220hiot->cur_mode->hdr_mode == NO_HDR) {
			/* 4 least significant bits of expsoure are fractional part */
			ret = sc1220hiot_write_reg(sc1220hiot->client,
						SC1220HIOT_REG_EXPOSURE_H,
						SC1220HIOT_REG_VALUE_08BIT,
						SC1220HIOT_FETCH_EXP_H(ctrl->val));
			ret |= sc1220hiot_write_reg(sc1220hiot->client,
						 SC1220HIOT_REG_EXPOSURE_M,
						 SC1220HIOT_REG_VALUE_08BIT,
						 SC1220HIOT_FETCH_EXP_M(ctrl->val));
			ret |= sc1220hiot_write_reg(sc1220hiot->client,
						 SC1220HIOT_REG_EXPOSURE_L,
						 SC1220HIOT_REG_VALUE_08BIT,
						 SC1220HIOT_FETCH_EXP_L(ctrl->val));
		}
		break;
	case V4L2_CID_ANALOGUE_GAIN:
		dev_dbg(&client->dev, "set gain 0x%x\n", ctrl->val);
		if (sc1220hiot->cur_mode->hdr_mode == NO_HDR)
			ret = sc1220hiot_set_gain_reg(sc1220hiot, ctrl->val, SC1220HIOT_LGAIN);
		break;
	case V4L2_CID_VBLANK:
		dev_dbg(&client->dev, "set vblank 0x%x\n", ctrl->val);

		vts = (ctrl->val + sc1220hiot->cur_mode->height + 7) & 0xfffff8;
		ret = sc1220hiot_write_reg(sc1220hiot->client,
					SC1220HIOT_REG_VTS_H,
					SC1220HIOT_REG_VALUE_08BIT,
					vts >> 16);
		ret |= sc1220hiot_write_reg(sc1220hiot->client,
					 SC1220HIOT_REG_VTS_M,
					 SC1220HIOT_REG_VALUE_08BIT,
					 vts >> 8);
		ret |= sc1220hiot_write_reg(sc1220hiot->client,
					 SC1220HIOT_REG_VTS_L,
					 SC1220HIOT_REG_VALUE_08BIT,
					 vts & 0xff);
		sc1220hiot->cur_vts = vts;
		if (sc1220hiot->cur_vts != sc1220hiot->cur_mode->vts_def)
			sc1220hiot_modify_fps_info(sc1220hiot);
		break;
	case V4L2_CID_TEST_PATTERN:
		ret = sc1220hiot_enable_test_pattern(sc1220hiot, ctrl->val);
		break;
	case V4L2_CID_HFLIP:
		ret = sc1220hiot_read_reg(sc1220hiot->client, SC1220HIOT_FLIP_MIRROR_REG,
				       SC1220HIOT_REG_VALUE_08BIT, &val);
		ret |= sc1220hiot_write_reg(sc1220hiot->client, SC1220HIOT_FLIP_MIRROR_REG,
					 SC1220HIOT_REG_VALUE_08BIT,
					 SC1220HIOT_FETCH_MIRROR(val, ctrl->val));

		ret |= sc1220hiot_read_reg(sc1220hiot->client, SC1220HIOT_FLIP_MIRROR_REG1,
				       SC1220HIOT_REG_VALUE_08BIT, &val_0x3227);
		ret |= sc1220hiot_write_reg(sc1220hiot->client, SC1220HIOT_FLIP_MIRROR_REG1,
					 SC1220HIOT_REG_VALUE_08BIT,
					 SC1220HIOT_FETCH_BIT0(val_0x3227, ctrl->val));
		break;
	case V4L2_CID_VFLIP:
		ret = sc1220hiot_read_reg(sc1220hiot->client, SC1220HIOT_FLIP_MIRROR_REG,
				       SC1220HIOT_REG_VALUE_08BIT, &val);
		ret |= sc1220hiot_write_reg(sc1220hiot->client, SC1220HIOT_FLIP_MIRROR_REG,
					 SC1220HIOT_REG_VALUE_08BIT,
					 SC1220HIOT_FETCH_FLIP(val, ctrl->val));

		ret |= sc1220hiot_read_reg(sc1220hiot->client, SC1220HIOT_FLIP_MIRROR_REG1,
				       SC1220HIOT_REG_VALUE_08BIT, &val_0x3227);
		ret |= sc1220hiot_write_reg(sc1220hiot->client, SC1220HIOT_FLIP_MIRROR_REG1,
					 SC1220HIOT_REG_VALUE_08BIT,
					 SC1220HIOT_FETCH_BIT1(val_0x3227, ctrl->val));
		break;
	default:
		dev_warn(&client->dev, "%s Unhandled id:0x%x, val:0x%x\n",
			 __func__, ctrl->id, ctrl->val);
		break;
	}

	if (pm_ret > 0)
		pm_runtime_put(&client->dev);

	return ret;
}

static const struct v4l2_ctrl_ops sc1220hiot_ctrl_ops = {
	.s_ctrl = sc1220hiot_set_ctrl,
};

static int sc1220hiot_initialize_controls(struct sc1220hiot *sc1220hiot)
{
	const struct sc1220hiot_mode *mode;
	struct v4l2_ctrl_handler *handler;
	s64 exposure_max, vblank_def;
	u32 h_blank;
	int ret;
	u32 dst_link_freq = 0;
	u64 dst_pixel_rate = 0, max_dst_pixel_rate = 0;
	u8 lanes = sc1220hiot->bus_cfg.bus.mipi_csi2.num_data_lanes;

	handler = &sc1220hiot->ctrl_handler;
	mode = sc1220hiot->cur_mode;
	ret = v4l2_ctrl_handler_init(handler, 9);
	if (ret)
		return ret;
	handler->lock = &sc1220hiot->mutex;

	sc1220hiot->link_freq = v4l2_ctrl_new_int_menu(handler, NULL,
			V4L2_CID_LINK_FREQ,
			ARRAY_SIZE(link_freq_menu_items) - 1, 0, link_freq_menu_items);
	if (sc1220hiot->link_freq)
		sc1220hiot->link_freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	if (handler->error) {
		ret = handler->error;
		dev_err(&sc1220hiot->client->dev,
			"Failed to init controls(%d)\n", ret);
		goto err_free_handler;
	}

	dst_link_freq = mode->link_freq_idx;
	max_dst_pixel_rate = SC1220HIOT_MAX_LINK_FREQ / mode->bpp * 2 * lanes;
	dst_pixel_rate = (u32)link_freq_menu_items[mode->link_freq_idx] /
					 mode->bpp * 2 * lanes;
	sc1220hiot->pixel_rate = v4l2_ctrl_new_std(handler, NULL, V4L2_CID_PIXEL_RATE,
			  0, max_dst_pixel_rate, 1, dst_pixel_rate);

	__v4l2_ctrl_s_ctrl(sc1220hiot->link_freq, dst_link_freq);

	h_blank = mode->hts_def - mode->width;
	sc1220hiot->hblank = v4l2_ctrl_new_std(handler, NULL, V4L2_CID_HBLANK,
					    h_blank, h_blank, 1, h_blank);
	if (sc1220hiot->hblank)
		sc1220hiot->hblank->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	vblank_def = mode->vts_def - mode->height;
	sc1220hiot->vblank = v4l2_ctrl_new_std(handler, &sc1220hiot_ctrl_ops,
					    V4L2_CID_VBLANK, vblank_def,
					    SC1220HIOT_VTS_MAX - mode->height,
					    1, vblank_def);
	exposure_max = mode->vts_def - 16;
	sc1220hiot->exposure = v4l2_ctrl_new_std(handler, &sc1220hiot_ctrl_ops,
					      V4L2_CID_EXPOSURE, SC1220HIOT_EXPOSURE_MIN,
					      exposure_max, SC1220HIOT_EXPOSURE_STEP,
					      mode->exp_def);
	sc1220hiot->anal_gain = v4l2_ctrl_new_std(handler, &sc1220hiot_ctrl_ops,
					       V4L2_CID_ANALOGUE_GAIN, SC1220HIOT_GAIN_MIN,
					       SC1220HIOT_GAIN_MAX, SC1220HIOT_GAIN_STEP,
					       SC1220HIOT_GAIN_DEFAULT);
	sc1220hiot->test_pattern = v4l2_ctrl_new_std_menu_items(handler,
							    &sc1220hiot_ctrl_ops,
					V4L2_CID_TEST_PATTERN,
					ARRAY_SIZE(sc1220hiot_test_pattern_menu) - 1,
					0, 0, sc1220hiot_test_pattern_menu);
	v4l2_ctrl_new_std(handler, &sc1220hiot_ctrl_ops,
				V4L2_CID_HFLIP, 0, 1, 1, 0);
	v4l2_ctrl_new_std(handler, &sc1220hiot_ctrl_ops,
				V4L2_CID_VFLIP, 0, 1, 1, 0);
	if (handler->error) {
		ret = handler->error;
		dev_err(&sc1220hiot->client->dev,
			"Failed to init controls(%d)\n", ret);
		goto err_free_handler;
	}

	sc1220hiot->subdev.ctrl_handler = handler;
	sc1220hiot->has_init_exp = false;
	sc1220hiot->cur_fps = mode->max_fps;
	sc1220hiot->is_standby = false;

	return 0;

err_free_handler:
	v4l2_ctrl_handler_free(handler);

	return ret;
}

static int sc1220hiot_check_sensor_id(struct sc1220hiot *sc1220hiot,
				   struct i2c_client *client)
{
	struct device *dev = &sc1220hiot->client->dev;
	u32 id = 0;
	int ret;

	if (sc1220hiot->is_thunderboot) {
		dev_info(dev, "Enable thunderboot mode, skip sensor id check\n");
		return 0;
	}

	ret = sc1220hiot_read_reg(client, SC1220HIOT_REG_CHIP_ID,
			       SC1220HIOT_REG_VALUE_16BIT, &id);
	if (ret || id != CHIP_ID) {
		dev_err(dev, "Unexpected sensor id(%06x), ret(%d)\n", id, ret);
		return -ENODEV;
	}

	dev_info(dev, "Detected SC1220HIOT (0x%04x) sensor\n", CHIP_ID);

	return 0;
}

static int sc1220hiot_configure_regulators(struct sc1220hiot *sc1220hiot)
{
	unsigned int i;

	for (i = 0; i < SC1220HIOT_NUM_SUPPLIES; i++)
		sc1220hiot->supplies[i].supply = sc1220hiot_supply_names[i];

	return devm_regulator_bulk_get(&sc1220hiot->client->dev,
				       SC1220HIOT_NUM_SUPPLIES,
				       sc1220hiot->supplies);
}

static int sc1220hiot_probe(struct i2c_client *client,
			 const struct i2c_device_id *id)
{
	struct device *dev = &client->dev;
	struct device_node *node = dev->of_node;
	struct sc1220hiot *sc1220hiot;
	struct v4l2_subdev *sd;
	char facing[2];
	int ret;
	int i, hdr_mode = 0;
	struct device_node *endpoint;
	const char *sync_mode_name = NULL;

	dev_info(dev, "driver version: %02x.%02x.%02x\n",
		 DRIVER_VERSION >> 16,
		 (DRIVER_VERSION & 0xff00) >> 8,
		 DRIVER_VERSION & 0x00ff);

	sc1220hiot = devm_kzalloc(dev, sizeof(*sc1220hiot), GFP_KERNEL);
	if (!sc1220hiot)
		return -ENOMEM;

	ret = of_property_read_u32(node, RKMODULE_CAMERA_MODULE_INDEX,
				   &sc1220hiot->module_index);
	ret |= of_property_read_string(node, RKMODULE_CAMERA_MODULE_FACING,
				       &sc1220hiot->module_facing);
	ret |= of_property_read_string(node, RKMODULE_CAMERA_MODULE_NAME,
				       &sc1220hiot->module_name);
	ret |= of_property_read_string(node, RKMODULE_CAMERA_LENS_NAME,
				       &sc1220hiot->lens_name);
	if (ret) {
		dev_err(dev, "could not get module information!\n");
		return -EINVAL;
	}

	/* Compatible with non-standby mode if this attribute is not configured in dts*/
	of_property_read_u32(node, RKMODULE_CAMERA_STANDBY_HW,
			     &sc1220hiot->standby_hw);
	dev_info(dev, "sc1220hiot->standby_hw = %d\n", sc1220hiot->standby_hw);
	ret = of_property_read_string(node, RKMODULE_CAMERA_SYNC_MODE,
				      &sync_mode_name);
	if (ret) {
		sc1220hiot->sync_mode = NO_SYNC_MODE;
		dev_err(dev, "could not get sync mode!\n");
	} else {
		if (strcmp(sync_mode_name, RKMODULE_EXTERNAL_MASTER_MODE) == 0) {
			sc1220hiot->sync_mode = EXTERNAL_MASTER_MODE;
			dev_info(dev, "external master mode\n");
		} else if (strcmp(sync_mode_name, RKMODULE_INTERNAL_MASTER_MODE) == 0) {
			sc1220hiot->sync_mode = INTERNAL_MASTER_MODE;
			dev_info(dev, "internal master mode\n");
		} else if (strcmp(sync_mode_name, RKMODULE_SOFT_SYNC_MODE) == 0) {
			sc1220hiot->sync_mode = SOFT_SYNC_MODE;
			dev_info(dev, "soft sync mode\n");
		}
	}

	sc1220hiot->is_thunderboot = IS_ENABLED(CONFIG_VIDEO_ROCKCHIP_THUNDER_BOOT_ISP);

	ret = of_property_read_u32(node, OF_CAMERA_HDR_MODE, &hdr_mode);
	if (ret) {
		hdr_mode = NO_HDR;
		dev_warn(dev, " Get hdr mode failed! no hdr default\n");
	}

	endpoint = of_graph_get_next_endpoint(dev->of_node, NULL);
	if (!endpoint) {
		dev_err(dev, "Failed to get endpoint\n");
		return -EINVAL;
	}

	ret = v4l2_fwnode_endpoint_parse(of_fwnode_handle(endpoint),
		&sc1220hiot->bus_cfg);
	of_node_put(endpoint);
	if (ret) {
		dev_err(dev, "Failed to get bus config\n");
		return -EINVAL;
	}

	if (sc1220hiot->bus_cfg.bus.mipi_csi2.num_data_lanes != 4) {
		dev_err(dev, "unsupported lane: %d\n",
			sc1220hiot->bus_cfg.bus.mipi_csi2.num_data_lanes);
		return -EINVAL;
	}

	sc1220hiot->supported_modes = supported_modes_4lane;
	sc1220hiot->cfg_num = ARRAY_SIZE(supported_modes_4lane);
	dev_info(dev, "detect sc1220hiot lane: %d\n",
		 sc1220hiot->bus_cfg.bus.mipi_csi2.num_data_lanes);

	sc1220hiot->client = client;
	for (i = 0; i < sc1220hiot->cfg_num; i++) {
		if (hdr_mode == sc1220hiot->supported_modes[i].hdr_mode) {
			sc1220hiot->cur_mode = &sc1220hiot->supported_modes[i];
			break;
		}
	}

	if (i == sc1220hiot->cfg_num)
		sc1220hiot->cur_mode = &sc1220hiot->supported_modes[0];

	dev_dbg(dev, "SC1220HIOT Info hdr_mode %d lanes %d vts 0x%04x fps %d\n",
		sc1220hiot->cur_mode->hdr_mode, sc1220hiot->cur_mode->lanes, sc1220hiot->cur_mode->vts_def,
		sc1220hiot->cur_mode->max_fps.denominator / sc1220hiot->cur_mode->max_fps.numerator);

	sc1220hiot->xvclk = devm_clk_get(dev, "xvclk");
	if (IS_ERR(sc1220hiot->xvclk)) {
		dev_err(dev, "Failed to get xvclk\n");
		return -EINVAL;
	}

	if (!sc1220hiot->is_thunderboot)
		sc1220hiot->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_LOW);
	else
		sc1220hiot->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(sc1220hiot->reset_gpio))
		dev_warn(dev, "Failed to get reset-gpios\n");

	if (!sc1220hiot->is_thunderboot)
		sc1220hiot->pwdn_gpio = devm_gpiod_get(dev, "pwdn", GPIOD_OUT_HIGH);
	else
		sc1220hiot->pwdn_gpio = devm_gpiod_get(dev, "pwdn", GPIOD_ASIS);
	if (IS_ERR(sc1220hiot->pwdn_gpio))
		dev_warn(dev, "Failed to get pwdn-gpios\n");

	sc1220hiot->pinctrl = devm_pinctrl_get(dev);
	if (!IS_ERR(sc1220hiot->pinctrl)) {
		sc1220hiot->pins_default =
			pinctrl_lookup_state(sc1220hiot->pinctrl,
					     OF_CAMERA_PINCTRL_STATE_DEFAULT);
		if (IS_ERR(sc1220hiot->pins_default))
			dev_err(dev, "could not get default pinstate\n");

		sc1220hiot->pins_sleep =
			pinctrl_lookup_state(sc1220hiot->pinctrl,
					     OF_CAMERA_PINCTRL_STATE_SLEEP);
		if (IS_ERR(sc1220hiot->pins_sleep))
			dev_err(dev, "could not get sleep pinstate\n");
	} else {
		dev_err(dev, "no pinctrl\n");
	}

	ret = sc1220hiot_configure_regulators(sc1220hiot);
	if (ret) {
		dev_err(dev, "Failed to get power regulators\n");
		return ret;
	}

	mutex_init(&sc1220hiot->mutex);

	sd = &sc1220hiot->subdev;
	v4l2_i2c_subdev_init(sd, client, &sc1220hiot_subdev_ops);
	ret = sc1220hiot_initialize_controls(sc1220hiot);
	if (ret)
		goto err_destroy_mutex;

	ret = __sc1220hiot_power_on(sc1220hiot);
	if (ret)
		goto err_free_handler;

	ret = sc1220hiot_check_sensor_id(sc1220hiot, client);
	if (ret)
		goto err_power_off;

#ifdef CONFIG_VIDEO_V4L2_SUBDEV_API
	sd->internal_ops = &sc1220hiot_internal_ops;
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE |
		     V4L2_SUBDEV_FL_HAS_EVENTS;
#endif
#if defined(CONFIG_MEDIA_CONTROLLER)
	sc1220hiot->pad.flags = MEDIA_PAD_FL_SOURCE;
	sd->entity.function = MEDIA_ENT_F_CAM_SENSOR;
	ret = media_entity_pads_init(&sd->entity, 1, &sc1220hiot->pad);
	if (ret < 0)
		goto err_power_off;
#endif

	if (!sc1220hiot->cam_sw_inf) {
		sc1220hiot->cam_sw_inf = cam_sw_init();
		cam_sw_clk_init(sc1220hiot->cam_sw_inf, sc1220hiot->xvclk,
			sc1220hiot->cur_mode->mclk);
		cam_sw_reset_pin_init(sc1220hiot->cam_sw_inf, sc1220hiot->reset_gpio, 0);
		cam_sw_pwdn_pin_init(sc1220hiot->cam_sw_inf, sc1220hiot->pwdn_gpio, 1);
	}

	memset(facing, 0, sizeof(facing));
	if (strcmp(sc1220hiot->module_facing, "back") == 0)
		facing[0] = 'b';
	else
		facing[0] = 'f';

	snprintf(sd->name, sizeof(sd->name), "m%02d_%s_%s %s",
		 sc1220hiot->module_index, facing,
		 SC1220HIOT_NAME, dev_name(sd->dev));
	ret = v4l2_async_register_subdev_sensor_common(sd);
	if (ret) {
		dev_err(dev, "v4l2 async register subdev failed\n");
		goto err_clean_entity;
	}

	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);
	if (sc1220hiot->is_thunderboot) {
		ret = pm_runtime_get_sync(dev);
		if (ret < 0) {
			pm_runtime_put_noidle(dev);
			dev_err(dev, "pm_runtime_get_sync failed(%d)\n", ret);
			goto err_pm;
		}
		sc1220hiot->is_tb_ref_held = true;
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
	__sc1220hiot_power_off(sc1220hiot);
err_free_handler:
	v4l2_ctrl_handler_free(&sc1220hiot->ctrl_handler);
err_destroy_mutex:
	mutex_destroy(&sc1220hiot->mutex);

	return ret;
}

static int sc1220hiot_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct sc1220hiot *sc1220hiot = to_sc1220hiot(sd);

	v4l2_async_unregister_subdev(sd);
#if defined(CONFIG_MEDIA_CONTROLLER)
	media_entity_cleanup(&sd->entity);
#endif
	v4l2_ctrl_handler_free(&sc1220hiot->ctrl_handler);
	mutex_destroy(&sc1220hiot->mutex);

	cam_sw_deinit(sc1220hiot->cam_sw_inf);

	if (sc1220hiot->is_tb_ref_held) {
		sc1220hiot->is_tb_ref_held = false;
		sc1220hiot->is_thunderboot = false;
		/* Allow __sc1220hiot_power_off() to run the full teardown. */
		pm_runtime_put_sync(&client->dev);
	}
	pm_runtime_disable(&client->dev);
	if (!pm_runtime_status_suspended(&client->dev))
		__sc1220hiot_power_off(sc1220hiot);
	pm_runtime_set_suspended(&client->dev);


	return 0;
}

#if IS_ENABLED(CONFIG_OF)
static const struct of_device_id sc1220hiot_of_match[] = {
	{ .compatible = "smartsens,sc1220hiot" },
	{},
};
MODULE_DEVICE_TABLE(of, sc1220hiot_of_match);
#endif

static const struct i2c_device_id sc1220hiot_match_id[] = {
	{ "smartsens,sc1220hiot", 0 },
	{ },
};
MODULE_DEVICE_TABLE(i2c, sc1220hiot_match_id);

static struct i2c_driver sc1220hiot_i2c_driver = {
	.driver = {
		.name = SC1220HIOT_NAME,
		.pm = &sc1220hiot_pm_ops,
		.of_match_table = of_match_ptr(sc1220hiot_of_match),
	},
	.probe		= sc1220hiot_probe,
	.remove		= sc1220hiot_remove,
	.id_table	= sc1220hiot_match_id,
};

static int __init sensor_mod_init(void)
{
	return i2c_add_driver(&sc1220hiot_i2c_driver);
}

static void __exit sensor_mod_exit(void)
{
	i2c_del_driver(&sc1220hiot_i2c_driver);
}

#if defined(CONFIG_VIDEO_ROCKCHIP_THUNDER_BOOT_ISP)
subsys_initcall(sensor_mod_init);
#else
device_initcall_sync(sensor_mod_init);
#endif
module_exit(sensor_mod_exit);

MODULE_DESCRIPTION("smartsens sc1220hiot sensor driver");
MODULE_LICENSE("GPL");
