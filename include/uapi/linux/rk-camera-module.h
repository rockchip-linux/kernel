/* SPDX-License-Identifier: ((GPL-2.0+ WITH Linux-syscall-note) OR MIT) */
/*
 * Rockchip module information
 * Copyright (C) 2018-2019 Rockchip Electronics Co., Ltd.
 */

#ifndef _UAPI_RKMODULE_CAMERA_H
#define _UAPI_RKMODULE_CAMERA_H

#include <linux/types.h>
#include <linux/rk-video-format.h>

#define RKMODULE_API_VERSION		KERNEL_VERSION(0, 1, 0x2)

/* using for rv1109 and rv1126 */
#define RKMODULE_EXTEND_LINE		24

#define RKMODULE_NAME_LEN		32
#define RKMODULE_LSCDATA_LEN		289

#define RKMODULE_MAX_VC_CH		4

#define RKMODULE_PADF_GAINMAP_LEN	1024
#define RKMODULE_PDAF_DCCMAP_LEN	256
#define RKMODULE_AF_OTP_MAX_LEN		3

#define RKMODULE_MAX_SENSOR_NUM		8

#define RKMODULE_CAMERA_MODULE_INDEX	"rockchip,camera-module-index"
#define RKMODULE_CAMERA_MODULE_FACING	"rockchip,camera-module-facing"
#define RKMODULE_CAMERA_MODULE_NAME	"rockchip,camera-module-name"
#define RKMODULE_CAMERA_LENS_NAME	"rockchip,camera-module-lens-name"

#define RKMODULE_CAMERA_SYNC_MODE	"rockchip,camera-module-sync-mode"
#define RKMODULE_INTERNAL_MASTER_MODE	"internal_master"
#define RKMODULE_EXTERNAL_MASTER_MODE	"external_master"
#define RKMODULE_SLAVE_MODE		"slave"
#define RKMODULE_SOFT_SYNC_MODE		"soft_sync"

#define RKMODULE_CAMERA_STANDBY_HW	"rockchip,camera-module-stb"

/* BT.656 & BT.1120 multi channel
 * On which channels it can send video data
 * related with struct rkmodule_bt656_mbus_info
 */
#define RKMODULE_CAMERA_BT656_ID_EN_BITS_1		(0x1)
#define RKMODULE_CAMERA_BT656_ID_EN_BITS_2		(0x3)
#define RKMODULE_CAMERA_BT656_ID_EN_BITS_3		(0x7)
#define RKMODULE_CAMERA_BT656_ID_EN_BITS_4		(0xf)
#define RKMODULE_CAMERA_BT656_PARSE_ID_LSB		BIT(0)
#define RKMODULE_CAMERA_BT656_PARSE_ID_MSB		BIT(1)
#define RKMODULE_CAMERA_BT656_CHANNEL_0			BIT(2)
#define RKMODULE_CAMERA_BT656_CHANNEL_1			BIT(3)
#define RKMODULE_CAMERA_BT656_CHANNEL_2			BIT(4)
#define RKMODULE_CAMERA_BT656_CHANNEL_3			BIT(5)
#define RKMODULE_CAMERA_BT656_CHANNELS			(RKMODULE_CAMERA_BT656_CHANNEL_0 | \
							 RKMODULE_CAMERA_BT656_CHANNEL_1 | \
							 RKMODULE_CAMERA_BT656_CHANNEL_2 | \
							 RKMODULE_CAMERA_BT656_CHANNEL_3)

#define DPHY_MAX_LANE					4
#define RKMODULE_MULTI_DEV_NUM				4

#define RKMODULE_GET_MODULE_INFO	\
	_IOR('V', BASE_VIDIOC_PRIVATE + 0, struct rkmodule_inf)

#define RKMODULE_AWB_CFG	\
	_IOW('V', BASE_VIDIOC_PRIVATE + 1, struct rkmodule_awb_cfg)

#define RKMODULE_AF_CFG	\
	_IOW('V', BASE_VIDIOC_PRIVATE + 2, struct rkmodule_af_cfg)

#define RKMODULE_LSC_CFG	\
	_IOW('V', BASE_VIDIOC_PRIVATE + 3, struct rkmodule_lsc_cfg)

#define RKMODULE_GET_HDR_CFG	\
	_IOR('V', BASE_VIDIOC_PRIVATE + 4, struct rkmodule_hdr_cfg)

#define RKMODULE_SET_HDR_CFG	\
	_IOW('V', BASE_VIDIOC_PRIVATE + 5, struct rkmodule_hdr_cfg)

#define RKMODULE_SET_CONVERSION_GAIN	\
	_IOW('V', BASE_VIDIOC_PRIVATE + 6, __u32)

#define RKMODULE_GET_LVDS_CFG	\
	_IOR('V', BASE_VIDIOC_PRIVATE + 7, struct rkmodule_lvds_cfg)

#define RKMODULE_SET_DPCC_CFG	\
	_IOW('V', BASE_VIDIOC_PRIVATE + 8, struct rkmodule_dpcc_cfg)

#define RKMODULE_GET_NR_SWITCH_THRESHOLD	\
	_IOR('V', BASE_VIDIOC_PRIVATE + 9, struct rkmodule_nr_switch_threshold)

#define RKMODULE_SET_QUICK_STREAM	\
	_IOW('V', BASE_VIDIOC_PRIVATE + 10, __u32)

#define RKMODULE_GET_BT656_INTF_TYPE	\
	_IOR('V', BASE_VIDIOC_PRIVATE + 11, __u32)

#define RKMODULE_GET_VC_FMT_INFO \
    _IOR('V', BASE_VIDIOC_PRIVATE + 12, struct rkmodule_vc_fmt_info)

#define RKMODULE_GET_VC_HOTPLUG_INFO \
    _IOR('V', BASE_VIDIOC_PRIVATE + 13, struct rkmodule_vc_hotplug_info)

#define RKMODULE_GET_START_STREAM_SEQ	\
	_IOR('V', BASE_VIDIOC_PRIVATE + 14, __u32)

#define RKMODULE_GET_VICAP_RST_INFO	\
	_IOR('V', BASE_VIDIOC_PRIVATE + 15, struct rkmodule_vicap_reset_info)

#define RKMODULE_SET_VICAP_RST_INFO	\
	_IOW('V', BASE_VIDIOC_PRIVATE + 16, struct rkmodule_vicap_reset_info)

#define RKMODULE_GET_BT656_MBUS_INFO	\
	_IOR('V', BASE_VIDIOC_PRIVATE + 17, struct rkmodule_bt656_mbus_info)

#define RKMODULE_GET_DCG_RATIO	\
	_IOR('V', BASE_VIDIOC_PRIVATE + 18, struct rkmodule_dcg_ratio)

#define RKMODULE_GET_SONY_BRL	\
	_IOR('V', BASE_VIDIOC_PRIVATE + 19, __u32)

#define RKMODULE_GET_CHANNEL_INFO	\
	_IOWR('V', BASE_VIDIOC_PRIVATE + 20, struct rkmodule_channel_info)

#define RKMODULE_GET_SYNC_MODE       \
	_IOR('V', BASE_VIDIOC_PRIVATE + 21, __u32)

#define RKMODULE_SET_SYNC_MODE       \
	_IOW('V', BASE_VIDIOC_PRIVATE + 22, __u32)

#define RKMODULE_SET_MCLK       \
	_IOW('V', BASE_VIDIOC_PRIVATE + 23, struct rkmodule_mclk_data)

#define RKMODULE_SET_LINK_FREQ       \
	_IOW('V', BASE_VIDIOC_PRIVATE + 24, __s64)

#define RKMODULE_SET_BUS_CONFIG       \
	_IOW('V', BASE_VIDIOC_PRIVATE + 25, struct rkmodule_bus_config)

#define RKMODULE_GET_BUS_CONFIG       \
	_IOR('V', BASE_VIDIOC_PRIVATE + 26, struct rkmodule_bus_config)

#define RKMODULE_SET_REGISTER       \
	_IOW('V', BASE_VIDIOC_PRIVATE + 27, struct rkmodule_reg)

#define RKMODULE_SYNC_I2CDEV       \
	_IOW('V', BASE_VIDIOC_PRIVATE + 28, __u8)

#define RKMODULE_SYNC_I2CDEV_COMPLETE       \
	_IOW('V', BASE_VIDIOC_PRIVATE + 29, __u8)

#define RKMODULE_SET_DEV_INFO       \
	_IOW('V', BASE_VIDIOC_PRIVATE + 30, struct rkmodule_dev_info)

#define RKMODULE_SET_CSI_DPHY_PARAM       \
	_IOW('V', BASE_VIDIOC_PRIVATE + 31, struct rkmodule_csi_dphy_param)

#define RKMODULE_GET_CSI_DPHY_PARAM       \
	_IOWR('V', BASE_VIDIOC_PRIVATE + 32, struct rkmodule_csi_dphy_param)

#define RKMODULE_GET_CSI_DSI_INFO       \
	_IOWR('V', BASE_VIDIOC_PRIVATE + 33, __u32)

#define RKMODULE_GET_HDMI_MODE       \
	_IOR('V', BASE_VIDIOC_PRIVATE + 34, __u32)

#define RKMODULE_SET_SENSOR_INFOS       \
	_IOWR('V', BASE_VIDIOC_PRIVATE + 35, struct rkmodule_sensor_infos)

#define RKMODULE_GET_READOUT_LINE_CNT_PER_LINE  \
	_IOR('V', BASE_VIDIOC_PRIVATE + 36, __u32)

#define RKMODULE_GET_GROUP_ID       \
	_IOR('V', BASE_VIDIOC_PRIVATE + 37, __u32)

#define RKMODULE_SET_GROUP_ID       \
	_IOW('V', BASE_VIDIOC_PRIVATE + 38, __u32)

#define RKMODULE_GET_CAPTURE_MODE  \
	_IOR('V', BASE_VIDIOC_PRIVATE + 39, struct rkmodule_capture_info)

#define RKMODULE_SET_CAPTURE_MODE  \
	_IOW('V', BASE_VIDIOC_PRIVATE + 40, struct rkmodule_capture_info)

#define RKMODULE_GET_SKIP_FRAME  \
	_IOR('V', BASE_VIDIOC_PRIVATE + 41, __u32)

#define RKMODULE_GET_DSI_MODE       \
	_IOR('V', BASE_VIDIOC_PRIVATE + 42, __u32)

#define RKCIS_CMD_FLASH_LIGHT_CTRL  \
	_IOW('V', BASE_VIDIOC_PRIVATE + 43, struct rk_light_param)

#define RKCIS_CMD_SELECT_SETTING  \
	_IOW('V', BASE_VIDIOC_PRIVATE + 44, struct rk_sensor_setting)

#define RKMODULE_GET_EXP_DELAY       \
	_IOR('V', BASE_VIDIOC_PRIVATE + 45, struct rkmodule_exp_delay)

#define RKMODULE_GET_EXP_INFO       \
	_IOR('V', BASE_VIDIOC_PRIVATE + 46, struct rkmodule_exp_info)

#define RKMODULE_SET_WB_GAIN  \
	_IOW('V', BASE_VIDIOC_PRIVATE + 47, struct rkmodule_wb_gain_group)

#define RKMODULE_SET_BLC  \
	_IOW('V', BASE_VIDIOC_PRIVATE + 48, struct rkmodule_blc_group)

#define RKMODULE_GET_SPD_RATIO	\
	_IOR('V', BASE_VIDIOC_PRIVATE + 49, struct rkmodule_dcg_ratio)

#define RKMODULE_GET_EXP_MODE       \
	_IOR('V', BASE_VIDIOC_PRIVATE + 50, __u32)

#define RKMODULE_SET_EXP_MODE       \
	_IOW('V', BASE_VIDIOC_PRIVATE + 51, __u32)

#define RKMODULE_GET_BAYER_MODE       \
	_IOR('V', BASE_VIDIOC_PRIVATE + 52, __u32)

#define RKMODULE_GET_WB_GAIN_INFO  \
	_IOR('V', BASE_VIDIOC_PRIVATE + 53, struct rkmodule_wb_gain_info)

#define RKMODULE_GET_BLC_INFO  \
	_IOR('V', BASE_VIDIOC_PRIVATE + 54, struct rkmodule_blc_info)

#define RKMODULE_SET_CMPS_MODE       \
	_IOW('V', BASE_VIDIOC_PRIVATE + 55, __u32)

#define RKMODULE_GET_ERROR_INFO       \
	_IOR('V', BASE_VIDIOC_PRIVATE + 56, struct rkmodule_error_info)

#define RKMODULE_SET_EXPAND_SINGLE_MODE       \
	_IOW('V', BASE_VIDIOC_PRIVATE + 57, __u32)

#define RKMODULE_SET_LENC  \
	_IOW('V', BASE_VIDIOC_PRIVATE + 58, struct rkmodule_lenc_gain)

#define RKMODULE_GET_LENC_INFO  \
	_IOR('V', BASE_VIDIOC_PRIVATE + 59, struct rkmodule_lenc_info)

#define RKMODULE_SET_REG_SETTING  \
	_IOW('V', BASE_VIDIOC_PRIVATE + 60, struct rkmodule_reg_setting)

#define RKMODULE_SET_BAYER_MODE       \
	_IOW('V', BASE_VIDIOC_PRIVATE + 61, struct rkmodule_bayer_param)

#define RKMODULE_GET_HDR_COMPR_SINGLE_FRAME_INFO  \
	_IOR('V', BASE_VIDIOC_PRIVATE + 62, struct rkmodule_hdr_compr_single_frame_info)

#define RKMODULE_SET_CHANNEL_POWER	\
	_IOW('V', BASE_VIDIOC_PRIVATE + 63, struct rkmodule_channel_power)

#define RKMODULE_SET_CHANNEL_STREAM	\
	_IOW('x', 0, struct rkmodule_channel_stream)

#define RKMODULE_SET_DES_LINK	\
	_IOW('x', 1, __u32)

#define RKMODULE_GET_MATCH_ID	\
	_IOR('x', 2, __u32)

#define RKMODULE_GET_IRFPA_INFO	\
	_IOR('x', 3, struct rkmodule_irfpa_info)

#define RKMODULE_GET_HDR_COMPR_PARAM	\
	_IOR('x', 4, struct rkmodule_hdr_compr)

#define RKMODULE_SET_REGISTER_GROUP       \
	_IOW('x', 5, struct rkmodule_reg_group)

#define RKMODULE_GET_MERGE_WGT_CURVE       \
	_IOR('x', 6, struct rkmodule_mge_oewgt)

#define RKMODULE_GET_LCG_LOFIC_RATIO	\
	_IOR('x', 7, struct rkmodule_dcg_ratio)

#define RKMODULE_GET_LOFIC_VS_RATIO	\
	_IOR('x', 8, struct rkmodule_dcg_ratio)

#define RKMODULE_SET_SWITCH_MODE	\
	_IOW('x', 9, __u32)

#define RKCIS_CMD_SET_AOV_MODE  \
	_IOW('x', 10, __u32)

#define RKCIS_CMD_SET_STREAM_MODE  \
	_IOW('x', 11, __u32)

#define RKCIS_CMD_SET_DELAY_STREAM  \
	_IOW('x', 12, __u32)

#define RKMODULE_GET_EXP_OFFSET	\
	_IOR('x', 13, struct rkmodule_exp_offset)

/* tell the sensor driver to switch its active mipi output dev
 * (arg: int, 0/1 selects which sensor behind the external switch)
 */
#define RKCIS_CMD_SET_MIPI_SWITCH  \
	_IOW('x', 14, __u32)

#define RKMODULE_REG_LIST_MAX (16)
struct rkmodule_reg_struct {
	__u32 reg_addr;
	__u32 reg_val;
};

struct rkmodule_i2cdev_info {
	__u8 slave_addr;
} __attribute__ ((packed));

struct rkmodule_dev_info {
	union {
		struct rkmodule_i2cdev_info i2c_dev;
		__u32 reserved[8];
	};
} __attribute__ ((packed));

/* csi0/csi1 phy support full/split mode */
enum rkmodule_phy_mode {
	PHY_FULL_MODE,
	PHY_SPLIT_01,
	PHY_SPLIT_23,
};

struct rkmodule_mipi_lvds_bus {
	__u32 bus_type;
	__u32 lanes;
	__u32 phy_mode; /* data type enum rkmodule_phy_mode */
};

struct rkmodule_bus_config {
	union {
		struct rkmodule_mipi_lvds_bus bus;
		__u32 reserved[32];
	};
} __attribute__ ((packed));

struct rkmodule_reg {
	__u64 num_regs;
	__u64 preg_addr;
	__u64 preg_value;
	__u64 preg_addr_bytes;
	__u64 preg_value_bytes;
} __attribute__ ((packed));

enum rkmodule_reg_group_type {
	RKMODULE_REG_GROUP_MERGE,
};

struct rkmodule_reg_group {
	__u32 type;
	struct rkmodule_reg reg_group;
} __attribute__ ((packed));

/**
 * struct rkmodule_base_inf - module base information
 *
 */
struct rkmodule_base_inf {
	char sensor[RKMODULE_NAME_LEN];
	char module[RKMODULE_NAME_LEN];
	char lens[RKMODULE_NAME_LEN];
} __attribute__ ((packed));

/**
 * struct rkmodule_fac_inf - module factory information
 *
 */
struct rkmodule_fac_inf {
	__u32 flag;

	char module[RKMODULE_NAME_LEN];
	char lens[RKMODULE_NAME_LEN];
	__u32 year;
	__u32 month;
	__u32 day;
} __attribute__ ((packed));

/**
 * struct rkmodule_awb_inf - module awb information
 *
 */
struct rkmodule_awb_inf {
	__u32 flag;

	__u32 r_value;
	__u32 b_value;
	__u32 gr_value;
	__u32 gb_value;

	__u32 golden_r_value;
	__u32 golden_b_value;
	__u32 golden_gr_value;
	__u32 golden_gb_value;
} __attribute__ ((packed));

/**
 * struct rkmodule_lsc_inf - module lsc information
 *
 */
struct rkmodule_lsc_inf {
	__u32 flag;

	__u16 lsc_w;
	__u16 lsc_h;
	__u16 decimal_bits;

	__u16 lsc_r[RKMODULE_LSCDATA_LEN];
	__u16 lsc_b[RKMODULE_LSCDATA_LEN];
	__u16 lsc_gr[RKMODULE_LSCDATA_LEN];
	__u16 lsc_gb[RKMODULE_LSCDATA_LEN];

	__u16 width;
	__u16 height;
	__u16 table_size;
} __attribute__ ((packed));

/**
 * enum rkmodule_af_dir - enum of module af otp direction
 */
enum rkmodele_af_otp_dir {
	AF_OTP_DIR_HORIZONTAL = 0,
	AF_OTP_DIR_UP = 1,
	AF_OTP_DIR_DOWN = 2,
};

/**
 * struct rkmodule_af_otp - module af otp in one direction
 */
struct rkmodule_af_otp {
	__u32 vcm_start;
	__u32 vcm_end;
	__u32 vcm_dir;
};

/**
 * struct rkmodule_af_inf - module af information
 *
 */
struct rkmodule_af_inf {
	__u32 flag;
	__u32 dir_cnt;
	struct rkmodule_af_otp af_otp[RKMODULE_AF_OTP_MAX_LEN];
} __attribute__ ((packed));

/**
 * struct rkmodule_pdaf_inf - module pdaf information
 *
 */
struct rkmodule_pdaf_inf {
	__u32 flag;

	__u32 gainmap_width;
	__u32 gainmap_height;
	__u32 dccmap_width;
	__u32 dccmap_height;
	__u32 dcc_mode;
	__u32 dcc_dir;
	__u32 pd_offset;
	__u16 gainmap[RKMODULE_PADF_GAINMAP_LEN];
	__u16 dccmap[RKMODULE_PDAF_DCCMAP_LEN];
} __attribute__ ((packed));

/**
 * struct rkmodule_otp_module_inf - otp module info
 *
 */
struct rkmodule_otp_module_inf {
	__u32 flag;
	__u8 vendor[8];
	__u32 module_id;
	__u16 version;
	__u16 full_width;
	__u16 full_height;
	__u8 supplier_id;
	__u8 year;
	__u8 mouth;
	__u8 day;
	__u8 sensor_id;
	__u8 lens_id;
	__u8 vcm_id;
	__u8 drv_id;
	__u8 flip;
} __attribute__ ((packed));

/**
 * struct rkmodule_inf - module information
 *
 */
struct rkmodule_inf {
	struct rkmodule_base_inf base;
	struct rkmodule_fac_inf fac;
	struct rkmodule_awb_inf awb;
	struct rkmodule_lsc_inf lsc;
	struct rkmodule_af_inf af;
	struct rkmodule_pdaf_inf pdaf;
	struct rkmodule_otp_module_inf module_inf;
} __attribute__ ((packed));

/**
 * struct rkmodule_awb_inf - module awb information
 *
 */
struct rkmodule_awb_cfg {
	__u32 enable;
	__u32 golden_r_value;
	__u32 golden_b_value;
	__u32 golden_gr_value;
	__u32 golden_gb_value;
} __attribute__ ((packed));

/**
 * struct rkmodule_af_cfg
 *
 */
struct rkmodule_af_cfg {
	__u32 enable;
	__u32 vcm_start;
	__u32 vcm_end;
	__u32 vcm_dir;
} __attribute__ ((packed));

/**
 * struct rkmodule_lsc_cfg
 *
 */
struct rkmodule_lsc_cfg {
	__u32 enable;
} __attribute__ ((packed));

/**
 * NO_HDR: linear mode
 * HDR_X2: hdr two frame or line mode
 * HDR_X3: hdr three or line mode
 * HDR_COMPR: linearised and compressed data for hdr
 */
enum rkmodule_hdr_mode {
	NO_HDR = 0,
	HDR_X2 = 5,
	HDR_X3 = 6,
	HDR_COMPR,
};

#define HDR_COMPR_POINT_MAX 32

/* rkmodule_hdr_compr
 * linearised and compressed data for hdr: data_src = K * data_compr + XX
 *
 * src_bit: bit of src data, max 20 bit.
 * point: linear point number, max 32 for rk3576.
 * k_shift: left shift bit of slop amplification factor, 2^k_shift, [0 15].
 * slope_k: K * 2^k_shift.
 * data_src: source data.
 * data_compr: compressed data.
 */
struct rkmodule_hdr_compr {
	__u8 point;
	__u8 src_bit;
	__u8 k_shift;
	__u16 data_compr[HDR_COMPR_POINT_MAX];
	__u32 data_src[HDR_COMPR_POINT_MAX];
	__u32 slope_k[HDR_COMPR_POINT_MAX];
};

/**
 * HDR_NORMAL_VC: hdr frame with diff virtual channels
 * HDR_LINE_CNT: hdr frame with line counter
 * HDR_ID_CODE: hdr frame with identification code
 */
enum hdr_esp_mode {
	HDR_NORMAL_VC = 0,
	HDR_LINE_CNT,
	HDR_ID_CODE,
};

/*
 * CSI/DSI input select IOCTL
 */
enum rkmodule_csi_dsi_seq {
	RKMODULE_CSI_INPUT = 0,
	RKMODULE_DSI_INPUT,
};

/*
 * DSI input mode
 */
enum rkmodule_dsi_mode {
	RKMODULE_DSI_VIDEO = 0,
	RKMODULE_DSI_COMMAND,
};

/**
 * lcnt: line counter
 *     padnum: the pixels of padding row
 *     padpix: the payload of padding
 * idcd: identification code
 *     efpix: identification code of Effective line
 *     obpix: identification code of OB line
 */
struct rkmodule_hdr_esp {
	enum hdr_esp_mode mode;
	union {
		struct {
			__u32 padnum;
			__u32 padpix;
		} lcnt;
		struct {
			__u32 efpix;
			__u32 obpix;
		} idcd;
	} val;
};

enum exp_mode_e {
	EXP_NORMAL = 0,
	EXP_HDR2_STA,
	EXP_HDR2_DCG,
	EXP_HDR3_DCG_VS,
	EXP_HDR3_DCG_SPD,
	EXP_HDR3_STA,
	EXP_HDR3_DCG_LOFIC,
	EXP_HDR3_LCG_LOFIC_VS,
};

struct rkmodule_hdr_cfg {
	__u32 hdr_mode;
	struct rkmodule_hdr_esp esp;
	struct rkmodule_hdr_compr compr;
} __attribute__ ((packed));

/* sensor lvds sync code
 * sav: start of active video codes
 * eav: end of active video codes
 */
struct rkmodule_sync_code {
	__u16 sav;
	__u16 eav;
};

/* sensor lvds difference sync code mode
 * LS_FIRST: valid line ls-le or sav-eav
 *	   invalid line fs-fe or sav-eav
 * FS_FIRST: valid line fs-le
 *	   invalid line ls-fe
 * ls: line start
 * le: line end
 * fs: frame start
 * fe: frame end
 * SONY_DOL_HDR_1: sony dol hdr pattern 1
 * SONY_DOL_HDR_2: sony dol hdr pattern 2
 */
enum rkmodule_lvds_mode {
	LS_FIRST = 0,
	FS_FIRST,
	SONY_DOL_HDR_1,
	SONY_DOL_HDR_2
};

/* sync code of different frame type (hdr or linear) for lvds
 * act: valid line sync code
 * blk: invalid line sync code
 */
struct rkmodule_lvds_frm_sync_code {
	struct rkmodule_sync_code act;
	struct rkmodule_sync_code blk;
};

/* sync code for lvds of sensor
 * odd_sync_code: sync code of odd frame id for lvds of sony sensor
 * even_sync_code: sync code of even frame id for lvds of sony sensor
 */
struct rkmodule_lvds_frame_sync_code {
	struct rkmodule_lvds_frm_sync_code odd_sync_code;
	struct rkmodule_lvds_frm_sync_code even_sync_code;
};

/* lvds sync code category of sensor for different operation */
enum rkmodule_lvds_sync_code_group {
	LVDS_CODE_GRP_LINEAR = 0x0,
	LVDS_CODE_GRP_LONG,
	LVDS_CODE_GRP_MEDIUM,
	LVDS_CODE_GRP_SHORT,
	LVDS_CODE_GRP_MAX
};

/* struct rkmodule_lvds_cfg
 * frm_sync_code[index]:
 *  index == LVDS_CODE_GRP_LONG:
 *    sync code for frame of linear mode or for long frame of hdr mode
 *  index == LVDS_CODE_GRP_MEDIUM:
 *    sync code for medium long frame of hdr mode
 *  index == LVDS_CODE_GRP_SHOR:
 *    sync code for short long frame of hdr mode
 */
struct rkmodule_lvds_cfg {
	enum rkmodule_lvds_mode mode;
	struct rkmodule_lvds_frame_sync_code frm_sync_code[LVDS_CODE_GRP_MAX];
} __attribute__ ((packed));

/**
 * struct rkmodule_dpcc_cfg
 * enable: 0 -> disable dpcc, 1 -> enable multiple,
 *         2 -> enable single, 3 -> enable all;
 * cur_single_dpcc: the strength of single dpcc;
 * cur_multiple_dpcc: the strength of multiple dpcc;
 * total_dpcc: the max strength;
 */
struct rkmodule_dpcc_cfg {
	__u32 enable;
	__u32 cur_single_dpcc;
	__u32 cur_multiple_dpcc;
	__u32 total_dpcc;
} __attribute__ ((packed));

/**
 * nr switch by gain
 * direct: 0 -> up_thres LSNR to HSNR, 1 -> up_thres HSNR to LSNR
 * up_thres: threshold of nr change from low gain to high gain
 * down_thres: threshold of nr change from high gain to low gain;
 * div_coeff: Coefficients converted from float to int
 */
struct rkmodule_nr_switch_threshold {
	__u32 direct;
	__u32 up_thres;
	__u32 down_thres;
	__u32 div_coeff;
} __attribute__ ((packed));

/**
 * enum rkmodule_bt656_intf_type
 * to support sony bt656 raw
 */
enum rkmodule_bt656_intf_type {
	BT656_STD_RAW = 0,
	BT656_SONY_RAW,
};

/**
 * struct rkmodule_vc_fmt_info - virtual channels fmt info
 *
 */
struct rkmodule_vc_fmt_info {
	__u32 width[RKMODULE_MAX_VC_CH];
	__u32 height[RKMODULE_MAX_VC_CH];
	__u32 fps[RKMODULE_MAX_VC_CH];
} __attribute__ ((packed));

/**
 * struct rkmodule_vc_hotplug_info - virtual channels hotplug status info
 * detect_status: hotplug status
 *     bit 0~3 means channels id, value : 0 -> plug out, 1 -> plug in.
 */
struct rkmodule_vc_hotplug_info {
	__u8 detect_status;
} __attribute__ ((packed));


/* sensor start stream sequence
 * RKMODULE_START_STREAM_DEFAULT: by default
 * RKMODULE_START_STREAM_BEHIND : sensor start stream should be behind the controller
 * RKMODULE_START_STREAM_FRONT  : sensor start stream should be in front of the controller
 */
enum rkmodule_start_stream_seq {
	RKMODULE_START_STREAM_DEFAULT = 0,
	RKMODULE_START_STREAM_BEHIND,
	RKMODULE_START_STREAM_FRONT,
};

/*
 * HDMI to MIPI-CSI MODE IOCTL
 */
enum rkmodule_hdmiin_mode_seq {
	RKMODULE_HDMIIN_DEFAULT = 0,
	RKMODULE_HDMIIN_MODE,
};
/*
 * the causation to do cif reset work
 */
enum rkmodule_reset_src {
	RKCIF_RESET_SRC_NON = 0x0,
	RKCIF_RESET_SRC_ERR_CSI2,
	RKCIF_RESET_SRC_ERR_LVDS,
	RKICF_RESET_SRC_ERR_CUTOFF,
	RKCIF_RESET_SRC_ERR_HOTPLUG,
	RKCIF_RESET_SRC_ERR_APP,
	RKCIF_RESET_SRC_ERR_ISP,
};

struct rkmodule_vicap_reset_info {
	__u32 is_reset;
	enum rkmodule_reset_src src;
} __attribute__ ((packed));

struct rkmodule_bt656_mbus_info {
	__u32 flags;
	__u32 id_en_bits;
} __attribute__ ((packed));

/* DCG ratio (float) = integer + decimal / div_coeff */
struct rkmodule_dcg_ratio {
	__u32 integer;
	__u32 decimal;
	__u32 div_coeff;
};

/* Exposure offset (float) = integer + decimal / div_coeff */
struct rkmodule_exp_offset {
	__u32 exp_cnt;
	__u32 integer[8];
	__u32 decimal[8];
	__u32 div_coeff[8];
};

struct rkmodule_channel_info {
	__u32 index;
	__u32 vc;
	__u32 width;
	__u32 height;
	__u32 bus_fmt;
	__u32 data_type;
	__u32 data_bit;
	__u32 field;
} __attribute__ ((packed));

/*
 * link to vicap
 * linear mode: pad0~pad3 for id0~id3;
 *
 * HDR_X2: id0 fiexd to vc0 for long frame
 *         id1 fixed to vc1 for short frame;
 *         id2~id3 reserved, can config by PAD2~PAD3
 *
 * HDR_X3: id0 fiexd to vc0 for long frame
 *         id1 fixed to vc1 for middle frame
 *         id2 fixed to vc2 for short frame;
 *         id3 reserved, can config by PAD3
 *
 * link to isp, the connection relationship is as follows
 * PAD0 link to isp
 * PAD1 link to csi rawwr0                             | hdr x2:L x3:M
 * PAD2 link to csi rawwr1 if rv1126, rawwr3 if rk3568 | hdr      x3:L
 * PAD3 link to csi rawwr2                             | hdr x2:M x3:S
 */
enum rkmodule_max_pad {
	PAD0,
	PAD1,
	PAD2,
	PAD3,
	PAD_MAX,
};

/*
 * sensor exposure sync mode
 */
enum rkmodule_sync_mode {
	NO_SYNC_MODE = 0,
	EXTERNAL_MASTER_MODE,
	INTERNAL_MASTER_MODE,
	SLAVE_MODE,
	SOFT_SYNC_MODE,
};

struct rkmodule_mclk_data {
	__u32 enable;
	__u32 mclk_index;
	__u32 mclk_rate;
	__u32 reserved[8];
};

/*
 * csi dphy param
 * lp_vol_ref -> Reference voltage-645mV for LP  Function control pin
 * for rk3588 dcphy
 * 3'b000 : 605mV
 * 3'b001 : 625mV
 * 3'b010 : 635mV
 * 3'b011 : 645mV
 * 3'b100 : 655mV
 * 3'b101 : 665mV
 * 3'b110 : 685mV
 * 3'b111 : 725mV
 *
 * lp_hys_sw -> LP-RX Hysteresis Level Control
 * for rk3588 dcphy
 * 2'b00=45mV
 * 2'b01=65mV
 * 2'b10=85mV
 * 2'b11=100mV
 *
 * lp_escclk_pol_sel -> LP ESCCLK Polarity sel
 * for rk3588 dcphy
 * 1'b0: normal
 * 1'b1: swap ,Increase 1ns delay
 *
 * skew_data_cal_clk -> Skew Calibration Manual Data Fine Delay Control Register
 * for rk3588 dcphy
 * BIT[4:0] 30ps a step
 *
 * clk_hs_term_sel/data_hs_term_sel -> HS-RX Termination Impedance Control
 * for rk3588 dcphy
 * 3b'000 : 102Ω
 * 3b'001 : 99.1Ω
 * 3b'010 : 96.6Ω (default)
 * 3b'011 : 94.1Ω
 * 3b'100 : 113Ω
 * 3b'101 : 110Ω
 * 3b'110 : 107Ω
 * 3b'111 : 104Ω
 */

enum csi2_dphy_vendor {
	PHY_VENDOR_INNO = 0x0,
	PHY_VENDOR_SAMSUNG = 0x01,
};

struct rkmodule_csi_dphy_param {
	__u32 vendor;
	__u32 lp_vol_ref;
	__u32 lp_hys_sw[DPHY_MAX_LANE];
	__u32 lp_escclk_pol_sel[DPHY_MAX_LANE];
	__u32 skew_data_cal_clk[DPHY_MAX_LANE];
	__u32 clk_hs_term_sel;
	__u32 data_hs_term_sel[DPHY_MAX_LANE];
	__u32 reserved[32];
};

struct rkmodule_sensor_fmt {
	__u32 sensor_index;
	__u32 sensor_width;
	__u32 sensor_height;
};

struct rkmodule_sensor_infos {
	struct rkmodule_sensor_fmt sensor_fmt[RKMODULE_MAX_SENSOR_NUM];
};

enum rkmodule_capture_mode {
	RKMODULE_CAPTURE_MODE_NONE = 0,
	RKMODULE_MULTI_DEV_COMBINE_ONE,
	RKMODULE_ONE_CH_TO_MULTI_ISP,
	RKMODULE_MULTI_CH_TO_MULTI_ISP,
	RKMODULE_MULTI_CH_COMBINE_SQUARE,
};

struct rkmodule_multi_dev_info {
	__u32 dev_idx[RKMODULE_MULTI_DEV_NUM];
	__u32 combine_idx[RKMODULE_MULTI_DEV_NUM];
	__u32 pixel_offset;
	__u32 dev_num;
	__u32 reserved[8];
};

struct rkmodule_one_to_multi_info {
	__u32 isp_num;
	__u32 frame_pattern[RKMODULE_MULTI_DEV_NUM];
};

struct rkmodule_multi_combine_info {
	__u32 combine_num;
	__u32 combine_index[RKMODULE_MULTI_DEV_NUM];
};

struct rkmodule_capture_info {
	__u32 mode;
	union {
		struct rkmodule_multi_dev_info multi_dev;
		struct rkmodule_one_to_multi_info one_to_multi;
		struct rkmodule_multi_combine_info multi_combine_info;
	};
};

enum rk_light_type {
	LIGHT_PWM,
	LIGHT_GPIO,
};

struct rk_light_param {
	__u8 light_type;
	__u8 light_enable;
	__u64 duty_cycle;
	__u64 period;
	__u32 polarity;
} __attribute__ ((packed));

struct rk_sensor_setting {
	__u32 width;
	__u32 height;
	__u32 fps;
	__u32 fmt;
	__u32 mode;
} __attribute__ ((packed));

struct rkmodule_exp_delay {
	__u32 exp_delay;
	__u32 gain_delay;
	__u32 vts_delay;
	__u32 dcg_delay;
	__u32 reserved[2];
} __attribute__ ((packed));

enum rkmodule_gain_mode_e {
	RKMODULE_GAIN_MODE_LINEAR,
	RKMODULE_GAIN_MODE_DB,
};

struct rkmodule_gain_mode {
	__u32 gain_mode;
	__u32 factor;
} __attribute__ ((packed));

struct rkmodule_exp_info {
	__u32 exp[3];
	__u32 gain[3];
	__u32 exp_reg[3];
	__u32 gain_reg[3];
	__u32 hts;
	__u32 vts;
	__u32 pclk;
	__u32 dcg_used;
	__u32 dcg_val[3];
	struct rkmodule_dcg_ratio dcg_ratio;
	struct rkmodule_gain_mode gain_mode;
	__u32 reserved[6];
} __attribute__ ((packed));

#define RKMODULE_MAX_WB_GAIN_GROUP (4)

enum rkmodule_wb_type {
	RKMODULE_HCG_WB_GAIN,
	RKMODULE_LCG_WB_GAIN,
	RKMODULE_SPD_WB_GAIN,
	RKMODULE_VS_WB_GAIN,
	RKMODULE_LFC_WB_GAIN,
};

struct rkmodule_wb_gain {
	__u32 b_gain;
	__u32 gb_gain;
	__u32 gr_gain;
	__u32 r_gain;
};

struct rkmodule_wb_gain_group {
	__u32 group_num;
	enum rkmodule_wb_type wb_gain_type[RKMODULE_MAX_WB_GAIN_GROUP];
	struct rkmodule_wb_gain wb_gain[RKMODULE_MAX_WB_GAIN_GROUP];
};

#define RKMODULE_MAX_BLC_GROUP (4)

enum rkmodule_blc_type {
	RKMODULE_HCG_BLC,
	RKMODULE_LCG_BLC,
	RKMODULE_SPD_BLC,
	RKMODULE_VS_BLC,
	RKMODULE_LOFIC_BLC,
};

struct rkmodule_blc_group {
	__u32 enable;
	__u32 group_num;
	enum rkmodule_blc_type blc_type[RKMODULE_MAX_BLC_GROUP];
	__u32 blc[RKMODULE_MAX_BLC_GROUP];
	__u32 bkdg_sw_en;
	__u32 dgbk2bkdg_thred;
	__u32 bkdg2dgbk_thred;
	__u32 reg_num;
	struct rkmodule_reg_struct reg_list[RKMODULE_REG_LIST_MAX];
};

enum rkmodule_bayer_mode {
	RKMODULE_NORMAL_BAYER,
	RKMODULE_QUARD_BAYER,
};

struct rkmodule_wb_gain_info {
	__u32 coarse_bit;
	__u32 fine_bit;
	__u32 reserved[8];
};

struct rkmodule_blc_info {
	__u32 bit_width;
	__u32 reserved[8];
};

enum rkmodule_cmps_mode {
	CMPS_LOW_BIT_WIDTH_MODE,
	CMPS_HIGH_BIT_WIDTH_MODE,
};

struct rkmodule_error_info {
	__u32 err_code;
	__u8 detail[256];
};

enum rkmodule_expand_single_mode {
	EXPAND_SINGLE_LCG,
	EXPAND_SINGLE_HCG,
	EXPAND_SINGLE_VS,
	EXPAND_SINGLE_SPD,
	EXPAND_SINGLE_LOFIC,
};

#define RKMODULE_MAX_LENC_GROUP (4)

struct rkmodule_lenc_gain {
	__u32 g[RKMODULE_LSCDATA_LEN];
	__u32 b[RKMODULE_LSCDATA_LEN];
	__u32 r[RKMODULE_LSCDATA_LEN];
};

struct rkmodule_lenc_data {
	__u16 rgain;
	__u16 bgain;
	struct rkmodule_lenc_gain lenc_gain;
};

struct rkmodule_lenc_inf {
	__u32 flag;
	__u32 group_num;
	__u32 lenc_gain_len;
	struct rkmodule_lenc_data lenc_data[RKMODULE_MAX_LENC_GROUP];
};

struct rkmodule_lenc_info {
	__u32 bit_width;
	__u32 grid_num;
	__u32 reserved[8];
};

enum rkmodule_binning_mode {
	BAYER_BINNING_2X2,
	BAYER_SKIP_2X2,
	QBC_BINNING_2X2,
};

struct rkmodule_reg_setting {
	__u32 setting_id;
	__u32 binning_mode;
	__u32 reg_num;
	struct rkmodule_reg_struct reg_list[RKMODULE_REG_LIST_MAX];
};

struct rkmodule_bayer_param {
	__u32 bayer_mode;
	__u32 reg_num;
	struct rkmodule_reg_struct reg_list[RKMODULE_REG_LIST_MAX];
};

struct rkmodule_hdr_compr_single_frame_info {
	__u32 single_bitwidth;
	__u32 reserved[8];
};

struct rkmodule_channel_power {
	__u32 channel;
	__u32 enable;
};

struct rkmodule_channel_stream {
	__u32 channel;
	__u32 enable;
};

enum rkmodule_irfpa_raw_mode {
	IRFPA_RAW_14BITS_IO,
	IRFPA_RAW_8BITS_IO,
	IRFPA_RAW_7BITS_IO,
};

struct rkmodule_irfpa_info {
	__u32 irfpa_en;
	__u32 gray_dec_en;
	__u32 raw14_mode;
	__u32 reserved[8];
};

#define RKMODULE_MAX_WGT_CURVE_NUM (2)

struct rkmodule_mge_wgtcurve {
	__u16 idx[17];
	__u16 val[17];
};

struct rkmodule_mge_oewgt {
	__u16 wgtcurve_num;
	struct rkmodule_mge_wgtcurve wgtcurve[RKMODULE_MAX_WGT_CURVE_NUM];
};

#endif /* _UAPI_RKMODULE_CAMERA_H */
