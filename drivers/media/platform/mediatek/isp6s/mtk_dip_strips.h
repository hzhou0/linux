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
#define DIP_BLOCK_LSC			BIT(9)
#define DIP_BLOCK_DCE			BIT(10)
#define DIP_BLOCK_DCES			BIT(11)

/* Lens shading: cells in both directions, and bytes of a cell */
#define DIP_LSC_CELLS			16
#define DIP_LSC_CELL_BYTES		96

#define DIP_STRIP_MAX_WORDS		128
#define DIP_STRIP_MAX_INPUT		704
/* Chroma is wrong in the columns after this */
#define DIP_STRIP_MAX_OUTPUT		576
/* What fits in NR3D's line memory */
#define DIP_STRIP_MAX_NR3D		576
#define DIP_MAX_STRIPS			16
/* Positions in the tone map */
#define DIP_LCE_FRAC_BITS		15
/* Bytes of the histograms of a strip */
#define DIP_DCES_BYTES			512
/* Positions of the units that measure the distance from the center */
#define DIP_SLK_FRAC_BITS		11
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

/* Where the picture is in the tone map */
struct mtk_dip_tone_map {
	unsigned int width;
	unsigned int height;
	u32 x;
	u32 y;
	u32 step_x;
	u32 step_y;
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
	/* With DIP_BLOCK_LCE */
	struct mtk_dip_tone_map tone_map;
};

int mtk_dip_cut_strips(const struct mtk_dip_picture *pic,
		       struct mtk_dip_strip *strips, unsigned int max_strips);
/* In units of two pixels. The last cell is larger, as it gets the rest. */
static inline unsigned int mtk_dip_lsc_cell_size(unsigned int size)
{
	return size / 2 / DIP_LSC_CELLS;
}

static inline unsigned int mtk_dip_lsc_last_cell_size(unsigned int size)
{
	return size / 2 - (DIP_LSC_CELLS - 1) * mtk_dip_lsc_cell_size(size);
}

int mtk_dip_fill_strip(const struct mtk_dip_picture *pic,
		       const struct mtk_dip_strip *strip, unsigned int index,
		       u32 *words);

#endif /* __MTK_DIP_STRIPS_H__ */
