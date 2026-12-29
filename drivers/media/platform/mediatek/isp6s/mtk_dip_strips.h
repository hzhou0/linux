/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Strip tables of the MediaTek MT6833 second image processor stage (DIP)
 */

#ifndef __MTK_DIP_STRIPS_H__
#define __MTK_DIP_STRIPS_H__

#include <linux/bits.h>
#include <linux/types.h>

/* Optional blocks. The ones that every picture needs are always on. */
#define DIP_BLOCK_YNR			BIT(0)
#define DIP_BLOCK_LCE			BIT(1)
#define DIP_BLOCK_EE			BIT(2)
#define DIP_BLOCK_CNR			BIT(3)
#define DIP_BLOCK_COLOR			BIT(4)
#define DIP_BLOCK_NR3D			BIT(5)
/* Chroma goes to two planes instead of one */
#define DIP_OUTPUT_3_PLANES		BIT(6)
/* For raw pictures that the first stage did not correct */
#define DIP_BLOCK_OBC			BIT(7)
#define DIP_BLOCK_WB			BIT(8)

#define DIP_STRIP_MAX_WORDS		128
#define DIP_STRIP_MAX_INPUT		704
/* Chroma is wrong in the columns after this */
#define DIP_STRIP_MAX_OUTPUT		576
/* What fits in NR3D's line memory */
#define DIP_STRIP_MAX_NR3D		576
#define DIP_MAX_STRIPS			16
/* The noise grain covers whole tiles of this size */
#define DIP_NDG_ALIGN			16

/* The first and the last column */
struct mtk_dip_range {
	int start;
	int end;
};

struct mtk_dip_strip {
	struct mtk_dip_range in;
	struct mtk_dip_range out;
};

struct mtk_dip_picture {
	unsigned int width;
	unsigned int height;
	/* Of the packed raw input */
	unsigned int bits_per_pixel;
	/* The first pixel's color */
	unsigned int pixel_id;
	/* DIP_BLOCK_* and DIP_OUTPUT_* */
	u32 blocks;
};

int mtk_dip_cut_strips(const struct mtk_dip_picture *pic,
		       struct mtk_dip_strip *strips, unsigned int max_strips);
int mtk_dip_fill_strip(const struct mtk_dip_picture *pic,
		       const struct mtk_dip_strip *strip, u32 *words);

#endif /* __MTK_DIP_STRIPS_H__ */
