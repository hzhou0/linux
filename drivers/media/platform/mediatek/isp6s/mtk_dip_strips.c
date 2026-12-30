// SPDX-License-Identifier: GPL-2.0-only
/*
 * Strip tables of the MediaTek MT6833 second image processor stage (DIP)
 *
 * The DIP's line buffers are narrower than a picture, so it works in vertical
 * strips. Blocks that look at neighboring pixels lose some columns at every
 * side of a strip that is not a side of the picture. A strip therefore reads
 * more than it writes, and its table tells each block which part it sees.
 */

#include <linux/align.h>
#include <linux/bitfield.h>
#include <linux/errno.h>
#include <linux/minmax.h>

#include "mtk_dip_strips.h"

/* Header words: one bit per block that is on */
#define TDR0_LAST_IRQ			BIT(5)
#define TDR0_PIXEL_ID			GENMASK(7, 6)
#define TDR0_LOAD_SIZE			GENMASK(20, 12)
#define TDR0_C02			BIT(25)
#define TDR0_C24D3			BIT(29)
#define TDR0_C2G			BIT(30)
#define TDR0_C42			BIT(31)
#define TDR1_C42D2			BIT(0)
#define TDR1_CCM			BIT(1)
#define TDR1_CNR			BIT(4)
#define TDR1_COLOR			BIT(5)
#define TDR1_CRP			BIT(12)
#define TDR1_CRSP			BIT(16)
#define TDR1_DCE			BIT(20)
#define TDR1_DCES			BIT(21)
#define TDR1_DCESO			BIT(22)
#define TDR1_DM				BIT(26)
#define TDR1_EE				BIT(28)
#define TDR2_G2C			BIT(0)
#define TDR2_G2CX			BIT(1)
#define TDR2_GGM			BIT(3)
#define TDR2_GGM3			BIT(5)
#define TDR2_IGGM			BIT(7)
#define TDR2_IMG3BO			BIT(8)
#define TDR2_IMG3CO			BIT(9)
#define TDR2_IMG3O			BIT(10)
#define TDR2_IMGCI			BIT(12)
#define TDR2_IMGI			BIT(13)
#define TDR2_LCE			BIT(14)
#define TDR2_LCEI			BIT(15)
#define TDR2_LSC			BIT(17)
#define TDR2_NDG			BIT(24)
#define TDR2_NDG2			BIT(25)
#define TDR2_NR3D			BIT(26)
#define TDR2_OBC			BIT(27)
#define TDR3_PAK6			BIT(2)
#define TDR3_PAK7			BIT(3)
#define TDR3_PAK8			BIT(4)
#define TDR3_PLNW1			BIT(8)
#define TDR3_SLK1			BIT(10)
#define TDR3_SLK2			BIT(11)
#define TDR3_SLK3			BIT(12)
#define TDR3_SLK4			BIT(13)
#define TDR3_SLK5			BIT(14)
#define TDR4_UNP			BIT(10)
#define TDR4_UNP10			BIT(11)
#define TDR4_UNP11			BIT(12)
#define TDR4_UNP9			BIT(21)
#define TDR4_VIPBI			BIT(22)
#define TDR4_VIPCI			BIT(23)
#define TDR4_VIPI			BIT(24)
#define TDR4_WB				BIT(25)
#define TDR4_YNR			BIT(28)
#define TDR5_TDRSVP			BIT(1)
#define TDR5_TDRSVP2			BIT(2)
#define TDR_HEADER_WORDS		6

#define TDR_LOW				GENMASK(15, 0)
#define TDR_HIGH			GENMASK(31, 16)

/* Strips cover the full height, so the top and bottom are always picture edges */
#define TDR_EDGE_LEFT			BIT(0)
#define TDR_EDGE_RIGHT			BIT(1)
#define TDR_EDGE_TOP_BOTTOM		GENMASK(3, 2)

#define DIP_OUT_ALIGN			16
/* The unpacker does not skip bits, so strips start on whole words */
#define DIP_IN_ALIGN			16
/* DMA starts and ends on whole words; unpackers skip the rest */
#define DIP_DMA_ALIGN			4
/* What LCE reads of the tone map: aligned, with some values more at the end */
#define DIP_LCE_START_ALIGN		8
#define DIP_LCE_END_ALIGN		4
#define DIP_LCE_MARGIN			4

enum mtk_dip_stage {
	DIP_OBC,
	DIP_DM,
	DIP_C42,
	DIP_YNR,
	DIP_C24D3,
	DIP_LCE,
	DIP_C42D2,
	DIP_EE,
	DIP_CNR,
	DIP_COLOR,
	DIP_NR3D,
	DIP_NUM_STAGES,
};

/* Columns lost at each side, in processing order */
static const struct {
	u32 block;
	u8 left;
	u8 right;
} mtk_dip_stages[DIP_NUM_STAGES] = {
	[DIP_OBC] = { DIP_BLOCK_OBC, 6, 6 },
	[DIP_DM] = { 0, 4, 4 },
	[DIP_C42] = { 0, 2, 0 },
	[DIP_YNR] = { DIP_BLOCK_YNR, 20, 20 },
	[DIP_C24D3] = { 0, 0, 2 },
	[DIP_LCE] = { DIP_BLOCK_LCE, 2, 2 },
	[DIP_C42D2] = { 0, 2, 0 },
	[DIP_EE] = { DIP_BLOCK_EE, 6, 6 },
	[DIP_CNR] = { DIP_BLOCK_CNR, 40, 40 },
	[DIP_COLOR] = { DIP_BLOCK_COLOR, 2, 2 },
	[DIP_NR3D] = { DIP_BLOCK_NR3D, 6, 6 },
};

struct mtk_dip_table {
	u32 *words;
	unsigned int count;
};

static bool mtk_dip_stage_on(const struct mtk_dip_picture *pic, unsigned int stage)
{
	u32 block = mtk_dip_stages[stage].block;

	return !block || (pic->blocks & block);
}

static int mtk_dip_width(const struct mtk_dip_range *r)
{
	return r->end - r->start + 1;
}

static void mtk_dip_add(struct mtk_dip_table *t, u32 word)
{
	t->words[t->count++] = word;
}

static void mtk_dip_add_pair(struct mtk_dip_table *t, u32 low, u32 high)
{
	mtk_dip_add(t, FIELD_PREP(TDR_LOW, low) | FIELD_PREP(TDR_HIGH, high));
}

static void mtk_dip_add_crop(struct mtk_dip_table *t, int start, int end,
			     unsigned int height)
{
	mtk_dip_add_pair(t, start, end);
	mtk_dip_add_pair(t, 0, height - 1);
}

static void mtk_dip_add_slk(struct mtk_dip_table *t, const struct mtk_dip_range *r,
			    unsigned int height)
{
	mtk_dip_add(t, r->start << DIP_SLK_FRAC_BITS);
	mtk_dip_add(t, 0);
	mtk_dip_add_pair(t, mtk_dip_width(r), height);
}

static void mtk_dip_add_output(struct mtk_dip_table *t, unsigned int offset,
			       unsigned int width, unsigned int height)
{
	mtk_dip_add(t, offset);
	mtk_dip_add_pair(t, width - 1, height - 1);
	mtk_dip_add(t, 0);
}

static void mtk_dip_add_input(struct mtk_dip_table *t, const struct mtk_dip_range *r,
			      unsigned int bits, unsigned int height)
{
	unsigned int offset = ALIGN_DOWN(r->start * bits / 8, DIP_DMA_ALIGN);
	unsigned int end = ALIGN((r->end + 1) * bits, DIP_DMA_ALIGN * 8) / 8;

	mtk_dip_add(t, offset);
	mtk_dip_add_pair(t, end - offset - 1, height - 1);
}

static void mtk_dip_add_unpacker(struct mtk_dip_table *t,
				 const struct mtk_dip_range *r, unsigned int bits)
{
	mtk_dip_add_pair(t, r->start * bits % (DIP_DMA_ALIGN * 8),
			 (r->end + 1) * bits % (DIP_DMA_ALIGN * 8));
}

static void mtk_dip_add_noise(struct mtk_dip_table *t, const struct mtk_dip_range *r,
			      unsigned int height)
{
	int offset = ALIGN_DOWN(r->start, DIP_NDG_ALIGN);

	mtk_dip_add_pair(t, offset, 0);
	mtk_dip_add_pair(t, ALIGN(r->end + 1, DIP_NDG_ALIGN) - offset, height);
	mtk_dip_add_crop(t, r->start - offset, r->end - offset, height);
}

/* The cells that a strip starts and ends in */
static void mtk_dip_lsc_cells(const struct mtk_dip_picture *pic,
			      const struct mtk_dip_range *r, int *first, int *last)
{
	int width = 2 * mtk_dip_lsc_cell_size(pic->width);

	*first = min(r->start / width, DIP_LSC_CELLS - 1);
	*last = min(r->end / width, DIP_LSC_CELLS - 1);
}

static void mtk_dip_add_lsc_table(struct mtk_dip_table *t, int first, int last)
{
	mtk_dip_add(t, first * DIP_LSC_CELL_BYTES);
	mtk_dip_add_pair(t, (last - first + 1) * DIP_LSC_CELL_BYTES - 1,
			 DIP_LSC_CELLS - 1);
}

static void mtk_dip_add_lsc(struct mtk_dip_table *t, const struct mtk_dip_picture *pic,
			    const struct mtk_dip_range *r, int first, int last)
{
	unsigned int width = mtk_dip_lsc_cell_size(pic->width);

	mtk_dip_add_pair(t, width, mtk_dip_lsc_cell_size(pic->height));
	mtk_dip_add_pair(t, r->start / 2 - first * width, 0);
	mtk_dip_add_pair(t, last - first, DIP_LSC_CELLS - 1);
	mtk_dip_add_pair(t, last == DIP_LSC_CELLS - 1 ?
			 mtk_dip_lsc_last_cell_size(pic->width) : width,
			 mtk_dip_lsc_last_cell_size(pic->height));
}

/* The part of the tone map for a strip, and the first pixel's position */
static u32 mtk_dip_lce_window(const struct mtk_dip_tone_map *map,
			      const struct mtk_dip_range *r, struct mtk_dip_range *window)
{
	u32 pos = map->x + r->start * map->step_x;
	u32 end = (map->x + r->end * map->step_x) >> DIP_LCE_FRAC_BITS;

	window->start = ALIGN_DOWN(pos >> DIP_LCE_FRAC_BITS, DIP_LCE_START_ALIGN);
	window->end = min(ALIGN(end + DIP_LCE_MARGIN, DIP_LCE_END_ALIGN),
			  map->width) - 1;

	return pos - (window->start << DIP_LCE_FRAC_BITS);
}

static void mtk_dip_add_position(struct mtk_dip_table *t, u32 pos)
{
	mtk_dip_add_pair(t, pos & GENMASK(DIP_LCE_FRAC_BITS - 1, 0),
			 pos >> DIP_LCE_FRAC_BITS);
}

/**
 * mtk_dip_fill_strip - Write the table of one strip
 * @pic: the picture
 * @strip: the columns that the strip reads and writes
 * @index: the number of the strip
 * @words: the table, with room for DIP_STRIP_MAX_WORDS
 *
 * Return: the number of words, or -EINVAL if the strip reads too little.
 */
int mtk_dip_fill_strip(const struct mtk_dip_picture *pic,
		       const struct mtk_dip_strip *strip, unsigned int index,
		       u32 *words)
{
	/* What each stage gets and what it passes on */
	struct mtk_dip_range in[DIP_NUM_STAGES], out[DIP_NUM_STAGES];
	struct mtk_dip_range r = strip->in, chroma;
	struct mtk_dip_table t = { .words = words };
	const struct mtk_dip_range *last = &out[DIP_NR3D];
	bool ynr = pic->blocks & DIP_BLOCK_YNR;
	bool ee = pic->blocks & DIP_BLOCK_EE;
	bool cnr = pic->blocks & DIP_BLOCK_CNR;
	bool color = pic->blocks & DIP_BLOCK_COLOR;
	bool nr3d = pic->blocks & DIP_BLOCK_NR3D;
	bool obc = pic->blocks & DIP_BLOCK_OBC;
	bool wb = pic->blocks & DIP_BLOCK_WB;
	bool lsc = pic->blocks & DIP_BLOCK_LSC;
	bool planes = pic->blocks & DIP_OUTPUT_3_PLANES;
	bool lce = pic->blocks & DIP_BLOCK_LCE;
	bool dces = pic->blocks & DIP_BLOCK_DCES;
	unsigned int out_width = mtk_dip_width(&strip->out);
	unsigned int height = pic->height;
	u32 edge = TDR_EDGE_TOP_BOTTOM;
	int first_cell, last_cell;

	if (!strip->in.start)
		edge |= TDR_EDGE_LEFT;
	if (strip->in.end == pic->width - 1)
		edge |= TDR_EDGE_RIGHT;

	for (unsigned int i = 0; i < DIP_NUM_STAGES; i++) {
		in[i] = r;
		if (mtk_dip_stage_on(pic, i)) {
			if (!(edge & TDR_EDGE_LEFT))
				r.start += mtk_dip_stages[i].left;
			if (!(edge & TDR_EDGE_RIGHT))
				r.end -= mtk_dip_stages[i].right;
		}
		out[i] = r;
	}
	if (last->start > strip->out.start || last->end < strip->out.end)
		return -EINVAL;
	mtk_dip_lsc_cells(pic, &out[DIP_OBC], &first_cell, &last_cell);

	words[0] = TDR0_LAST_IRQ | FIELD_PREP(TDR0_PIXEL_ID, pic->pixel_id) |
		   TDR0_C24D3 | TDR0_C2G | TDR0_C42 |
		   (nr3d ? TDR0_C02 : 0);
	words[1] = TDR1_C42D2 | TDR1_CCM | TDR1_CRP | TDR1_CRSP | TDR1_DM |
		   (cnr ? TDR1_CNR : 0) | (color ? TDR1_COLOR : 0) |
		   (ee ? TDR1_EE : 0) | (dces ? TDR1_DCES | TDR1_DCESO : 0) |
		   (pic->blocks & DIP_BLOCK_DCE ? TDR1_DCE : 0);
	words[2] = TDR2_G2C | TDR2_G2CX | TDR2_GGM | TDR2_GGM3 | TDR2_IGGM |
		   TDR2_IMG3BO | (planes ? TDR2_IMG3CO : 0) | TDR2_IMG3O |
		   TDR2_IMGI | (ynr ? TDR2_NDG : 0) |
		   (cnr ? TDR2_NDG2 : 0) | (nr3d ? TDR2_NR3D : 0) |
		   (obc ? TDR2_OBC : 0) | (lsc ? TDR2_IMGCI | TDR2_LSC : 0) |
		   (lce ? TDR2_LCE | TDR2_LCEI : 0);
	words[3] = TDR3_PAK6 | TDR3_PAK7 | (planes ? TDR3_PAK8 : 0) |
		   TDR3_PLNW1 | TDR3_SLK1 | (ynr ? TDR3_SLK2 : 0) |
		   (cnr ? TDR3_SLK3 : 0) | (ee ? TDR3_SLK4 : 0) |
		   (nr3d ? TDR3_SLK5 : 0);
	words[4] = TDR4_UNP | (wb ? TDR4_WB : 0) | (ynr ? TDR4_YNR : 0) |
		   (nr3d ? TDR4_UNP9 | TDR4_UNP10 | TDR4_VIPI | TDR4_VIPBI : 0) |
		   (nr3d && planes ? TDR4_UNP11 | TDR4_VIPCI : 0);
	words[5] = TDR5_TDRSVP | TDR5_TDRSVP2;
	t.count = TDR_HEADER_WORDS;

	/* The hardware expects the blocks in this order */
	if (nr3d) {
		mtk_dip_add(&t, edge);
		mtk_dip_add_crop(&t, 0, mtk_dip_width(&in[DIP_NR3D]) - 1, height);
	}
	mtk_dip_add(&t, edge);	/* C24D3 */
	mtk_dip_add(&t, edge);	/* C42 */
	mtk_dip_add(&t, edge);	/* C42D2 */
	if (cnr)
		mtk_dip_add(&t, edge);
	if (color) {
		mtk_dip_add(&t, edge);
		mtk_dip_add_pair(&t, mtk_dip_width(&in[DIP_COLOR]), height);
	}
	mtk_dip_add_crop(&t, strip->out.start - last->start,
			 strip->out.end - last->start, height);
	/* CRSP: chroma is taken from the odd lines */
	mtk_dip_add(&t, BIT(4) | FIELD_PREP(TDR_HIGH, out_width));
	mtk_dip_add_pair(&t, height, 0);
	mtk_dip_add_pair(&t, out_width - 1, 0);
	mtk_dip_add(&t, height - 1);
	if (dces) {
		/* Count each pixel in the strip that writes it */
		mtk_dip_add_crop(&t, strip->out.start - out[DIP_LCE].start,
				 strip->out.end - out[DIP_LCE].start, height);
		mtk_dip_add_pair(&t, mtk_dip_width(&out[DIP_LCE]), height);
		mtk_dip_add(&t, 1);
		mtk_dip_add_output(&t, index * DIP_DCES_BYTES, DIP_DCES_BYTES, 1);
	}
	mtk_dip_add(&t, edge);	/* DM */
	if (ee)
		mtk_dip_add(&t, edge);
	for (unsigned int i = 0; i < 3; i++)
		mtk_dip_add(&t, 0);	/* G2CX: no shading */
	if (planes) {
		mtk_dip_add_output(&t, strip->out.start / 2, out_width / 2, height / 2);
		mtk_dip_add_output(&t, strip->out.start / 2, out_width / 2, height / 2);
	} else {
		mtk_dip_add_output(&t, strip->out.start, out_width, height / 2);
	}
	mtk_dip_add_output(&t, strip->out.start, out_width, height);
	if (lsc)
		mtk_dip_add_lsc_table(&t, first_cell, last_cell);
	mtk_dip_add_input(&t, &strip->in, pic->bits_per_pixel, height);
	if (lce) {
		struct mtk_dip_range window;
		u32 pos = mtk_dip_lce_window(&pic->tone_map, &in[DIP_LCE], &window);

		mtk_dip_add_position(&t, pos);
		mtk_dip_add_position(&t, pic->tone_map.y);
		mtk_dip_add_pair(&t, mtk_dip_width(&in[DIP_LCE]), height);
		mtk_dip_add_pair(&t, mtk_dip_width(&window), pic->tone_map.height);
		mtk_dip_add(&t, edge);
		mtk_dip_add_input(&t, &window, 16, pic->tone_map.height);
	}
	if (lsc)
		mtk_dip_add_lsc(&t, pic, &out[DIP_OBC], first_cell, last_cell);
	if (ynr)
		mtk_dip_add_noise(&t, &out[DIP_YNR], height);
	if (cnr)
		mtk_dip_add_noise(&t, &out[DIP_CNR], height);
	if (nr3d) {
		mtk_dip_add(&t, 0);
		mtk_dip_add_pair(&t, mtk_dip_width(&in[DIP_NR3D]), height);
		mtk_dip_add(&t, edge);
		mtk_dip_add_pair(&t, mtk_dip_width(&in[DIP_NR3D]), height);
		mtk_dip_add_pair(&t, in[DIP_NR3D].start, 0);
	}
	if (obc)
		mtk_dip_add_pair(&t, 0, edge);
	mtk_dip_add_slk(&t, &out[DIP_DM], height);
	if (ynr)
		mtk_dip_add_slk(&t, &in[DIP_YNR], height);
	if (cnr)
		mtk_dip_add_slk(&t, &in[DIP_CNR], height);
	if (ee) {
		/* EE takes the distance from the center for two columns more */
		struct mtk_dip_range wide = out[DIP_EE];

		if (!(edge & TDR_EDGE_LEFT))
			wide.start -= 2;
		if (!(edge & TDR_EDGE_RIGHT))
			wide.end += 2;
		mtk_dip_add_slk(&t, &wide, height);
	}
	if (nr3d)
		mtk_dip_add_slk(&t, &in[DIP_NR3D], height);
	mtk_dip_add_unpacker(&t, &strip->in, pic->bits_per_pixel);
	if (nr3d) {
		/* The previous picture has the same planes as the output */
		chroma = in[DIP_NR3D];
		if (planes) {
			chroma.start /= 2;
			chroma.end /= 2;
			mtk_dip_add_unpacker(&t, &chroma, 8);
		}
		mtk_dip_add_unpacker(&t, &chroma, 8);
		mtk_dip_add_unpacker(&t, &in[DIP_NR3D], 8);
		mtk_dip_add_input(&t, &chroma, 8, height / 2);
		if (planes)
			mtk_dip_add_input(&t, &chroma, 8, height / 2);
		mtk_dip_add_input(&t, &in[DIP_NR3D], 8, height);
	}
	if (ynr)
		mtk_dip_add(&t, edge);
	for (unsigned int i = 0; i < 4; i++)
		mtk_dip_add_pair(&t, 1, 1);	/* TDRSVP, TDRSVP2 */

	words[0] |= FIELD_PREP(TDR0_LOAD_SIZE, t.count - 1);

	return t.count;
}

/**
 * mtk_dip_cut_strips - Divide a picture into strips
 * @pic: the picture
 * @strips: the result
 * @max_strips: the size of @strips
 *
 * Return: the number of strips, or -EINVAL if there are not enough.
 */
int mtk_dip_cut_strips(const struct mtk_dip_picture *pic,
		       struct mtk_dip_strip *strips, unsigned int max_strips)
{
	unsigned int left = 0, right = 0, align = DIP_IN_ALIGN;
	int next = 0, width = pic->width;

	/* The unpacker can't start inside a unit of the memory channel */
	while (align * pic->bits_per_pixel % (DIP_DMA_ALIGN * 8))
		align *= 2;

	for (unsigned int i = 0; i < DIP_NUM_STAGES; i++) {
		if (!mtk_dip_stage_on(pic, i))
			continue;
		left += mtk_dip_stages[i].left;
		right += mtk_dip_stages[i].right;
	}

	for (unsigned int i = 0; i < max_strips; i++) {
		struct mtk_dip_strip *strip = &strips[i];
		int max_input = DIP_STRIP_MAX_INPUT;

		if (pic->blocks & DIP_BLOCK_NR3D) {
			max_input = DIP_STRIP_MAX_NR3D;
			if (next)
				max_input += left - mtk_dip_stages[DIP_NR3D].left;
			max_input = min(ALIGN_DOWN(max_input, DIP_IN_ALIGN),
					DIP_STRIP_MAX_INPUT);
		}

		strip->out.start = next;
		strip->in.start = next ? ALIGN_DOWN(next - (int)left, (int)align) : 0;
		if (width - strip->in.start <= max_input &&
		    width - next <= DIP_STRIP_MAX_OUTPUT) {
			strip->in.end = width - 1;
			strip->out.end = width - 1;
			return i + 1;
		}

		strip->in.end = min(strip->in.start + max_input, width) - 1;
		next = ALIGN_DOWN(strip->in.end + 1 - (int)right, DIP_OUT_ALIGN);
		next = min(next, strip->out.start + DIP_STRIP_MAX_OUTPUT);
		strip->out.end = next - 1;
		/* Reaching the picture's edge would leave no margin to drop */
		strip->in.end = min(ALIGN(next + (int)right, DIP_IN_ALIGN), width) - 1;
	}

	return -EINVAL;
}
