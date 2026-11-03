// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2026 Rockchip Electronics Co., Ltd.
 *
 * Authors:
 *	Dingqiang Lin <jon.lin@rock-chips.com>
 */

#include <linux/device.h>
#include <linux/kernel.h>
#include <linux/mtd/spinand.h>

#define SPINAND_MFR_PUYA		0x85

#define PUYA_STATUS_ECC_MASK		GENMASK(6, 4)
#define PUYA_STATUS_ECC_NO_BITFLIPS	(0 << 4)
#define PUYA_STATUS_ECC_1TO4_BITFLIPS	(1 << 4)
#define PUYA_STATUS_ECC_UNCOR_ERROR	(2 << 4)
#define PUYA_STATUS_ECC_5TO8_BITFLIPS	(3 << 4)
#define PUYA_STATUS_ECC_9TO13_BITFLIPS	(5 << 4)

static SPINAND_OP_VARIANTS(read_cache_variants,
		SPINAND_PAGE_READ_FROM_CACHE_X4_OP(0, 1, NULL, 0),
		SPINAND_PAGE_READ_FROM_CACHE_X2_OP(0, 1, NULL, 0),
		SPINAND_PAGE_READ_FROM_CACHE_OP(true, 0, 1, NULL, 0),
		SPINAND_PAGE_READ_FROM_CACHE_OP(false, 0, 1, NULL, 0));

static SPINAND_OP_VARIANTS(write_cache_variants,
		SPINAND_PROG_LOAD_X4(true, 0, NULL, 0),
		SPINAND_PROG_LOAD(true, 0, NULL, 0));

static SPINAND_OP_VARIANTS(update_cache_variants,
		SPINAND_PROG_LOAD_X4(false, 0, NULL, 0),
		SPINAND_PROG_LOAD(false, 0, NULL, 0));

static int p25n01gha_ooblayout_ecc(struct mtd_info *mtd, int section,
				   struct mtd_oob_region *region)
{
	if (section)
		return -ERANGE;

	region->offset = 64;
	region->length = 64;

	return 0;
}

static int p25n01gha_ooblayout_free(struct mtd_info *mtd, int section,
				    struct mtd_oob_region *region)
{
	if (section)
		return -ERANGE;

	/* Reserve 2 bytes for the BBM. */
	region->offset = 2;
	region->length = 62;

	return 0;
}

static const struct mtd_ooblayout_ops p25n01gha_ooblayout = {
	.ecc = p25n01gha_ooblayout_ecc,
	.free = p25n01gha_ooblayout_free,
};

static int p25n01gha_ecc_get_status(struct spinand_device *spinand,
				    u8 status)
{
	struct nand_device *nand = spinand_to_nand(spinand);

	switch (status & PUYA_STATUS_ECC_MASK) {
	case PUYA_STATUS_ECC_NO_BITFLIPS:
		return 0;

	case PUYA_STATUS_ECC_1TO4_BITFLIPS:
		return 4;

	case PUYA_STATUS_ECC_5TO8_BITFLIPS:
		return 8;

	case PUYA_STATUS_ECC_9TO13_BITFLIPS:
		return nanddev_get_ecc_requirements(nand)->strength;

	case PUYA_STATUS_ECC_UNCOR_ERROR:
		return -EBADMSG;

	default:
		break;
	}

	return -EINVAL;
}

static const struct spinand_info puya_spinand_table[] = {
	SPINAND_INFO("P25N01GHA",
		     SPINAND_ID(SPINAND_READID_METHOD_OPCODE_DUMMY, 0x2A),
		     NAND_MEMORG(1, 2048, 128, 64, 1024, 20, 1, 1, 1),
		     NAND_ECCREQ(0xd, 512),
		     SPINAND_INFO_OP_VARIANTS(&read_cache_variants,
					      &write_cache_variants,
					      &update_cache_variants),
		     SPINAND_HAS_QE_BIT,
		     SPINAND_ECCINFO(&p25n01gha_ooblayout, p25n01gha_ecc_get_status)),
};

static const struct spinand_manufacturer_ops puya_spinand_manuf_ops = {
};

const struct spinand_manufacturer puya_spinand_manufacturer = {
	.id = SPINAND_MFR_PUYA,
	.name = "PUYA",
	.chips = puya_spinand_table,
	.nchips = ARRAY_SIZE(puya_spinand_table),
	.ops = &puya_spinand_manuf_ops,
};
