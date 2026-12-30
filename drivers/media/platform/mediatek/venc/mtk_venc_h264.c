// SPDX-License-Identifier: GPL-2.0-only
/*
 * H.264 parameter sets for the MediaTek MT6833 video encoder
 *
 * The hardware writes the slices. What it puts into their headers is fixed, and
 * the parameter sets have to match it.
 */

#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/log2.h>
#include <linux/math.h>

#include "mtk_venc_h264.h"

#define NAL_SPS				7
#define NAL_PPS				8
#define NAL_REF_IDC			3
#define PROFILE_HIGH			100

struct bit_writer {
	u8 *buf;
	size_t len;
	/* Bits that don't fill a byte yet */
	unsigned int bits;
	unsigned int num_bits;
	unsigned int num_zeros;
};

static void put_byte(struct bit_writer *w, u8 byte)
{
	/* No start codes inside */
	if (w->num_zeros == 2 && byte <= 3) {
		w->buf[w->len++] = 3;
		w->num_zeros = 0;
	}
	w->buf[w->len++] = byte;
	w->num_zeros = byte ? 0 : w->num_zeros + 1;
}

static void put_bits(struct bit_writer *w, unsigned int num, u32 val)
{
	while (num--) {
		w->bits = w->bits << 1 | (val >> num & 1);
		if (++w->num_bits == 8) {
			put_byte(w, w->bits);
			w->bits = 0;
			w->num_bits = 0;
		}
	}
}

static void put_ue(struct bit_writer *w, u32 val)
{
	unsigned int num = ilog2(val + 1);

	put_bits(w, num, 0);
	put_bits(w, num + 1, val + 1);
}

static void start_nal(struct bit_writer *w, u8 type)
{
	static const u8 start_code[] = { 0, 0, 0, 1 };

	for (unsigned int i = 0; i < ARRAY_SIZE(start_code); i++)
		w->buf[w->len++] = start_code[i];
	w->num_zeros = 0;
	put_bits(w, 8, NAL_REF_IDC << 5 | type);
}

static void end_nal(struct bit_writer *w)
{
	put_bits(w, 1, 1);
	while (w->num_bits)
		put_bits(w, 1, 0);
}

static void put_sps(struct bit_writer *w, const struct mtk_venc_h264_info *info)
{
	unsigned int right = (info->width - info->crop_width) / 2;
	unsigned int bottom = (info->height - info->crop_height) / 2;

	start_nal(w, NAL_SPS);
	put_bits(w, 8, PROFILE_HIGH);
	put_bits(w, 8, 0);		/* constraint flags */
	put_bits(w, 8, info->level);
	put_ue(w, 0);			/* seq_parameter_set_id */
	put_ue(w, 1);			/* chroma_format_idc, 4:2:0 */
	put_ue(w, 0);			/* bit_depth_luma_minus8 */
	put_ue(w, 0);			/* bit_depth_chroma_minus8 */
	put_bits(w, 1, 0);		/* qpprime_y_zero_transform_bypass_flag */
	put_bits(w, 1, 0);		/* seq_scaling_matrix_present_flag */
	put_ue(w, 12);			/* log2_max_frame_num_minus4 */
	put_ue(w, 0);			/* pic_order_cnt_type */
	put_ue(w, 12);			/* log2_max_pic_order_cnt_lsb_minus4 */
	put_ue(w, 1);			/* max_num_ref_frames */
	put_bits(w, 1, 0);		/* gaps_in_frame_num_value_allowed_flag */
	put_ue(w, info->width / 16 - 1);
	put_ue(w, info->height / 16 - 1);
	put_bits(w, 1, 1);		/* frame_mbs_only_flag */
	put_bits(w, 1, 1);		/* direct_8x8_inference_flag */
	put_bits(w, 1, right || bottom);
	if (right || bottom) {
		put_ue(w, 0);
		put_ue(w, right);
		put_ue(w, 0);
		put_ue(w, bottom);
	}

	put_bits(w, 1, 1);		/* vui_parameters_present_flag */
	put_bits(w, 1, 0);		/* aspect_ratio_info_present_flag */
	put_bits(w, 1, 0);		/* overscan_info_present_flag */
	put_bits(w, 1, 1);		/* video_signal_type_present_flag */
	put_bits(w, 3, 5);		/* video_format, unspecified */
	put_bits(w, 1, info->full_range);
	put_bits(w, 1, 1);		/* colour_description_present_flag */
	put_bits(w, 8, info->primaries);
	put_bits(w, 8, info->transfer);
	put_bits(w, 8, info->matrix);
	put_bits(w, 1, 0);		/* chroma_loc_info_present_flag */
	put_bits(w, 1, 0);		/* timing_info_present_flag */
	put_bits(w, 1, 0);		/* nal_hrd_parameters_present_flag */
	put_bits(w, 1, 0);		/* vcl_hrd_parameters_present_flag */
	put_bits(w, 1, 0);		/* pic_struct_present_flag */
	/* Tells decoders that they need not wait for reordered pictures */
	put_bits(w, 1, 1);		/* bitstream_restriction_flag */
	put_bits(w, 1, 1);		/* motion_vectors_over_pic_boundaries_flag */
	put_ue(w, 0);			/* max_bytes_per_pic_denom */
	put_ue(w, 0);			/* max_bits_per_mb_denom */
	put_ue(w, 16);			/* log2_max_mv_length_horizontal */
	put_ue(w, 16);			/* log2_max_mv_length_vertical */
	put_ue(w, 0);			/* max_num_reorder_frames */
	put_ue(w, 1);			/* max_dec_frame_buffering */
	end_nal(w);
}

static void put_pps(struct bit_writer *w)
{
	start_nal(w, NAL_PPS);
	put_ue(w, 0);			/* pic_parameter_set_id */
	put_ue(w, 0);			/* seq_parameter_set_id */
	put_bits(w, 1, 1);		/* entropy_coding_mode_flag, CABAC */
	put_bits(w, 1, 0);		/* bottom_field_pic_order_in_frame_present_flag */
	put_ue(w, 0);			/* num_slice_groups_minus1 */
	put_ue(w, 1);			/* num_ref_idx_l0_default_active_minus1 */
	put_ue(w, 1);			/* num_ref_idx_l1_default_active_minus1 */
	put_bits(w, 1, 0);		/* weighted_pred_flag */
	put_bits(w, 2, 0);		/* weighted_bipred_idc */
	put_ue(w, 0);			/* pic_init_qp_minus26 */
	put_ue(w, 0);			/* pic_init_qs_minus26 */
	put_ue(w, 0);			/* chroma_qp_index_offset */
	put_bits(w, 1, 1);		/* deblocking_filter_control_present_flag */
	put_bits(w, 1, 0);		/* constrained_intra_pred_flag */
	put_bits(w, 1, 0);		/* redundant_pic_cnt_present_flag */
	put_bits(w, 1, 1);		/* transform_8x8_mode_flag */
	put_bits(w, 1, 0);		/* pic_scaling_matrix_present_flag */
	put_ue(w, 0);			/* second_chroma_qp_index_offset */
	end_nal(w);
}

/* Returns the length */
size_t mtk_venc_h264_write_headers(const struct mtk_venc_h264_info *info, u8 *buf)
{
	struct bit_writer w = { .buf = buf };

	put_sps(&w, info);
	put_pps(&w);

	return w.len;
}

/* The lowest level that allows the stream, or the highest one */
unsigned int mtk_venc_h264_level(unsigned int width, unsigned int height,
				 unsigned int fps, unsigned int bitrate)
{
	static const struct {
		u8 level;
		/* Macroblocks */
		u32 per_second;
		u32 per_picture;
		/* kbit/s in the high profile */
		u32 bitrate;
	} levels[] = {
		{ 10, 1485, 99, 80 },
		{ 11, 3000, 396, 240 },
		{ 12, 6000, 396, 480 },
		{ 13, 11880, 396, 960 },
		{ 20, 11880, 396, 2500 },
		{ 21, 19800, 792, 5000 },
		{ 22, 20250, 1620, 5000 },
		{ 30, 40500, 1620, 12500 },
		{ 31, 108000, 3600, 17500 },
		{ 32, 216000, 5120, 25000 },
		{ 40, 245760, 8192, 25000 },
		{ 41, 245760, 8192, 62500 },
		{ 42, 522240, 8704, 62500 },
		{ 50, 589824, 22080, 168750 },
		{ 51, 983040, 36864, 300000 },
	};
	unsigned int mbs = DIV_ROUND_UP(width, 16) * DIV_ROUND_UP(height, 16);
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(levels) - 1; i++)
		if (mbs <= levels[i].per_picture &&
		    mbs * fps <= levels[i].per_second &&
		    bitrate / 1000 <= levels[i].bitrate)
			break;

	return levels[i].level;
}
