/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MTK_VENC_H264_H__
#define __MTK_VENC_H264_H__

#include <linux/types.h>

/* Enough for both parameter sets */
#define MTK_VENC_H264_HEADER_SIZE	128

struct mtk_venc_h264_info {
	/* Multiples of 16 */
	unsigned int width;
	unsigned int height;
	unsigned int crop_width;
	unsigned int crop_height;
	/* As in the stream, 10 times the level */
	unsigned int level;
	/* Values of the standard, 2 is unspecified */
	u8 primaries;
	u8 transfer;
	u8 matrix;
	bool full_range;
};

unsigned int mtk_venc_h264_level(unsigned int width, unsigned int height,
				 unsigned int fps, unsigned int bitrate);
size_t mtk_venc_h264_write_headers(const struct mtk_venc_h264_info *info, u8 *buf);

#endif /* __MTK_VENC_H264_H__ */
