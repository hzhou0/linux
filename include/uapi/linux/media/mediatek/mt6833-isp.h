/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * Userspace interface of the MediaTek MT6833 image processor
 *
 * The raw unit takes the sensor's picture, corrects and scales it and gathers
 * statistics. The DIP turns its raw pictures into YUV. Both take parameters in
 * the generic V4L2 ISP format, one buffer per frame. Blocks that a buffer does
 * not mention keep their settings.
 */

#ifndef _UAPI_MT6833_ISP_H_
#define _UAPI_MT6833_ISP_H_

#include <linux/types.h>
#include <linux/videodev2.h>

#include <linux/media/v4l2-isp.h>

/* Packed 10-bit Bayer, four pixels in five bytes, least significant bits first */
#define V4L2_PIX_FMT_MTISP_SBGGR10	v4l2_fourcc('M', 'B', 'B', 'A')
#define V4L2_PIX_FMT_MTISP_SGBRG10	v4l2_fourcc('M', 'B', 'G', 'A')
#define V4L2_PIX_FMT_MTISP_SGRBG10	v4l2_fourcc('M', 'B', 'g', 'A')
#define V4L2_PIX_FMT_MTISP_SRGGB10	v4l2_fourcc('M', 'B', 'R', 'A')

/*
 * Packed 10-bit Bayer with a green value for every pixel, eight pixels in 15
 * bytes. Two pixels of a blue row are blue, green, green, of a red row green,
 * red, green. The raw unit's scaler writes it.
 */
#define V4L2_PIX_FMT_MTISP_SBGGR10F	v4l2_fourcc('M', 'F', 'B', 'A')
#define V4L2_PIX_FMT_MTISP_SGBRG10F	v4l2_fourcc('M', 'F', 'G', 'A')
#define V4L2_PIX_FMT_MTISP_SGRBG10F	v4l2_fourcc('M', 'F', 'g', 'A')
#define V4L2_PIX_FMT_MTISP_SRGGB10F	v4l2_fourcc('M', 'F', 'R', 'A')

#define V4L2_META_FMT_MT6833_RAW_PARAMS	v4l2_fourcc('M', '8', 'R', 'P')
#define V4L2_META_FMT_MT6833_RAW_STATS	v4l2_fourcc('M', '8', 'R', 'S')
#define V4L2_META_FMT_MT6833_TONE_MAP	v4l2_fourcc('M', '8', 'T', 'M')
#define V4L2_META_FMT_MT6833_DIP_PARAMS	v4l2_fourcc('M', '8', 'D', 'P')
#define V4L2_META_FMT_MT6833_DIP_STATS	v4l2_fourcc('M', '8', 'D', 'S')

/* Raw unit: parameters */

enum mt6833_raw_params_type {
	MT6833_RAW_PARAMS_BLC,
	MT6833_RAW_PARAMS_DGN,
	MT6833_RAW_PARAMS_LSC,
	MT6833_RAW_PARAMS_WB,
	MT6833_RAW_PARAMS_TONE_MAP,
};

/**
 * struct mt6833_raw_params_blc - Black level, subtracted from every pixel
 * @header: block header, type MT6833_RAW_PARAMS_BLC
 * @r: red level on a 12-bit scale, below 4096
 * @gr: level of the green pixels in red lines
 * @gb: level of the green pixels in blue lines
 * @b: blue level
 *
 * The remaining range is stretched back to 12 bits.
 */
struct mt6833_raw_params_blc {
	struct v4l2_isp_block_header header;
	__u16 r;
	__u16 gr;
	__u16 gb;
	__u16 b;
};

/**
 * struct mt6833_raw_params_dgn - Digital gain
 * @header: block header, type MT6833_RAW_PARAMS_DGN
 * @gain: gain, 4096 is 1.0
 * @reserved: set to 0
 */
struct mt6833_raw_params_dgn {
	struct v4l2_isp_block_header header;
	__u16 gain;
	__u16 reserved[3];
};

/**
 * struct mt6833_raw_params_wb - White balance
 * @header: block header, type MT6833_RAW_PARAMS_WB
 * @r: red gain, 512 is 1.0
 * @gr: gain of the green pixels in red lines
 * @gb: gain of the green pixels in blue lines
 * @b: blue gain
 */
struct mt6833_raw_params_wb {
	struct v4l2_isp_block_header header;
	__u16 r;
	__u16 gr;
	__u16 gb;
	__u16 b;
};

#define MT6833_RAW_LSC_CELLS		16

/**
 * struct mt6833_raw_lsc_color - Shading gain of one color in one cell
 * @coef: the terms, see below
 *
 * With x and y from 0 to 1 inside the cell, the gain is the last term plus twice
 * the sum of the others, 4096 is 1.0. In the order of @coef the terms belong to:
 * x^3 y, x y^3, x^3, x^2 y, x y^2, y^3, x^2, x y, y^2, x, y, 1. Values have their
 * sign in bit 15 and their size in the bits below.
 */
struct mt6833_raw_lsc_color {
	__u16 coef[12];
};

/**
 * struct mt6833_raw_params_lsc - Lens shading correction
 * @header: block header, type MT6833_RAW_PARAMS_LSC
 * @cells: the gains by row, column and color, the colors in the order in which
 *	   the sensor sends them
 */
struct mt6833_raw_params_lsc {
	struct v4l2_isp_block_header header;
	struct mt6833_raw_lsc_color cells[MT6833_RAW_LSC_CELLS][MT6833_RAW_LSC_CELLS][4];
};

/**
 * struct mt6833_raw_params_tone_map - What the tone map calls bright
 * @header: block header, type MT6833_RAW_PARAMS_TONE_MAP
 * @coef: the color matrix that the picture gets later. Rows for red, green and
 *	  blue output, columns for the input. 512 is 1.0, the range is -4096 to
 *	  4095.
 * @reserved: set to 0
 */
struct mt6833_raw_params_tone_map {
	struct v4l2_isp_block_header header;
	__s16 coef[3][3];
	__u16 reserved[3];
};

#define MT6833_RAW_PARAMS_MAX_SIZE			\
	(sizeof(struct mt6833_raw_params_blc) +		\
	 sizeof(struct mt6833_raw_params_dgn) +		\
	 sizeof(struct mt6833_raw_params_lsc) +		\
	 sizeof(struct mt6833_raw_params_wb) +		\
	 sizeof(struct mt6833_raw_params_tone_map))

/* Raw unit: statistics */

#define MT6833_RAW_WINDOWS_H		120
#define MT6833_RAW_WINDOWS_V		90
#define MT6833_RAW_HISTOGRAMS_SIZE	23040
#define MT6833_RAW_FOCUS_WINDOWS_H	46
#define MT6833_RAW_FOCUS_WINDOWS_V	34

/**
 * struct mt6833_raw_window - Means of one window
 * @mean: red, green and blue after digital gain and shading correction, before
 *	  the white balance.
 *	  Bits 15 to 0 are the mean of the pixels that are not clipped, on a
 *	  12-bit scale. Bits 31 to 24 tell how many these are, in units of 4 red
 *	  or blue and 8 green pixels.
 * @sum: sum of all red pixels, half the sum of the green and sum of the blue
 *	 ones, 24 bits each
 * @luma: bits 11 to 0 are the brightness
 * @reserved: unknown
 *
 * Pictures wider than 3280 pixels are halved in both directions first. Windows
 * are as large as the picture allows, in steps of 4 columns and 2 rows, and lie
 * in the center.
 */
struct mt6833_raw_window {
	__u32 mean[3];
	__u32 sum[3];
	__u32 luma;
	__u32 reserved;
};

/**
 * struct mt6833_raw_focus_window - Sharpness of one window
 * @reserved0: not understood
 * @narrow: sum of the edges that a narrow filter finds
 * @reserved1: not understood
 * @wide: sum of the edges that a wide filter finds
 * @g: sum of the green pixels
 * @rb: sums of the red and blue pixels, in unknown order
 * @reserved2: not understood
 */
struct mt6833_raw_focus_window {
	__u32 reserved0;
	__u32 narrow;
	__u32 reserved1;
	__u32 wide;
	__u32 g;
	__u32 rb[2];
	__u32 reserved2[5];
};

/**
 * struct mt6833_raw_stats - Statistics of one frame
 * @windows: the means, the windows cover the picture's center in rows
 * @histograms: seven histograms of 1024 bins with three bytes each, least
 *		significant first: all colors, red, green, blue, brightness,
 *		brightness of the center, and one that is not understood. The
 *		rest is not understood either.
 * @focus: the windows for focusing, by row and column. They cover the center.
 */
struct mt6833_raw_stats {
	struct mt6833_raw_window windows[MT6833_RAW_WINDOWS_V][MT6833_RAW_WINDOWS_H];
	__u8 histograms[MT6833_RAW_HISTOGRAMS_SIZE];
	struct mt6833_raw_focus_window focus[MT6833_RAW_FOCUS_WINDOWS_V][MT6833_RAW_FOCUS_WINDOWS_H];
};

#define MT6833_TONE_MAP_WIDTH		400
#define MT6833_TONE_MAP_HEIGHT		300
#define MT6833_TONE_MAP_HISTOGRAMS	4
#define MT6833_TONE_MAP_BINS		128

/**
 * struct mt6833_tone_map - Small picture of the brightness
 * @log: 1024 * log10 of the brightness on a 12-bit scale, by row and column.
 *	 Each value stands for 10 x 10 pixels of the sensor's picture. What is
 *	 left over in a row is not written.
 * @histograms: 24-bit counts, most significant byte first, by brightness in
 *		steps of 32. The first one is for all values. The second and the
 *		third are for values that differ from their neighbors, the fourth
 *		is for the differences.
 *
 * The DIP takes the same buffer to brighten dark areas.
 */
struct mt6833_tone_map {
	__u16 log[MT6833_TONE_MAP_HEIGHT][MT6833_TONE_MAP_WIDTH];
	__u8 histograms[MT6833_TONE_MAP_HISTOGRAMS][MT6833_TONE_MAP_BINS][3];
};

/* DIP: parameters. A block that is disabled goes back to its default. */

enum mt6833_dip_params_type {
	MT6833_DIP_PARAMS_DM,
	MT6833_DIP_PARAMS_CCM,
	MT6833_DIP_PARAMS_GGM,
	MT6833_DIP_PARAMS_YNR,
	MT6833_DIP_PARAMS_EE,
	MT6833_DIP_PARAMS_CNR,
	MT6833_DIP_PARAMS_COLOR,
	MT6833_DIP_PARAMS_NR3D,
	MT6833_DIP_PARAMS_BLC,
	MT6833_DIP_PARAMS_WB,
	MT6833_DIP_PARAMS_LSC,
	MT6833_DIP_PARAMS_IGGM,
	MT6833_DIP_PARAMS_LCE,
	MT6833_DIP_PARAMS_GGM3,
	MT6833_DIP_PARAMS_DCE,
};

#define MT6833_DIP_DM_WORDS		26
#define MT6833_DIP_GGM_POINTS		192
#define MT6833_DIP_YNR_WORDS		333
#define MT6833_DIP_EE_WORDS		41
#define MT6833_DIP_CNR_WORDS		60
#define MT6833_DIP_COLOR_WORDS		157
#define MT6833_DIP_NR3D_WORDS		150

/**
 * struct mt6833_dip_params_dm - Demosaic
 * @header: block header, type MT6833_DIP_PARAMS_DM
 * @regs: the block's registers. Their fields are not understood.
 */
struct mt6833_dip_params_dm {
	struct v4l2_isp_block_header header;
	__u32 regs[MT6833_DIP_DM_WORDS];
};

/**
 * struct mt6833_dip_params_ccm - Color matrix, before the gamma
 * @header: block header, type MT6833_DIP_PARAMS_CCM
 * @coef: rows for red, green and blue output, columns for the input. 512 is
 *	  1.0, the range is -4096 to 4095.
 * @reserved: set to 0
 */
struct mt6833_dip_params_ccm {
	struct v4l2_isp_block_header header;
	__s16 coef[3][3];
	__u16 reserved[3];
};

/**
 * struct mt6833_dip_params_ggm - Gamma
 * @header: block header, type MT6833_DIP_PARAMS_GGM, or MT6833_DIP_PARAMS_GGM3
 *	    for the one behind the LCE
 * @r: red output, 0 to 1023, by input
 * @g: green output
 * @b: blue output
 */
struct mt6833_dip_params_ggm {
	struct v4l2_isp_block_header header;
	__u16 r[MT6833_DIP_GGM_POINTS];
	__u16 g[MT6833_DIP_GGM_POINTS];
	__u16 b[MT6833_DIP_GGM_POINTS];
};

/*
 * The settings of the following blocks are their registers, as most fields are
 * not understood. The blocks are off by default.
 */

/**
 * struct mt6833_dip_params_ynr - Noise reduction of the brightness
 * @header: block header, type MT6833_DIP_PARAMS_YNR
 * @regs: the block's registers
 * @reserved: set to 0
 */
struct mt6833_dip_params_ynr {
	struct v4l2_isp_block_header header;
	__u32 regs[MT6833_DIP_YNR_WORDS];
	__u32 reserved;
};

/**
 * struct mt6833_dip_params_ee - Sharpening
 * @header: block header, type MT6833_DIP_PARAMS_EE
 * @regs: the block's registers
 * @reserved: set to 0
 */
struct mt6833_dip_params_ee {
	struct v4l2_isp_block_header header;
	__u32 regs[MT6833_DIP_EE_WORDS];
	__u32 reserved;
};

/**
 * struct mt6833_dip_params_cnr - Noise reduction of the color
 * @header: block header, type MT6833_DIP_PARAMS_CNR
 * @regs: the block's registers
 */
struct mt6833_dip_params_cnr {
	struct v4l2_isp_block_header header;
	__u32 regs[MT6833_DIP_CNR_WORDS];
};

/**
 * struct mt6833_dip_params_color - Saturation by hue
 * @header: block header, type MT6833_DIP_PARAMS_COLOR
 * @regs: the block's registers
 * @reserved: set to 0
 */
struct mt6833_dip_params_color {
	struct v4l2_isp_block_header header;
	__u32 regs[MT6833_DIP_COLOR_WORDS];
	__u32 reserved;
};

/**
 * struct mt6833_dip_params_nr3d - Noise reduction with the previous picture
 * @header: block header, type MT6833_DIP_PARAMS_NR3D
 * @regs: the block's registers. The driver fills in the ones that depend on the
 *	  picture: 0x0c bit 20, 0x14 and 0x6c.
 *
 * Unlike the other blocks this one only applies to the picture that it comes
 * with, which then also takes a buffer from the node for the previous picture.
 */
struct mt6833_dip_params_nr3d {
	struct v4l2_isp_block_header header;
	__u32 regs[MT6833_DIP_NR3D_WORDS];
};

#define MT6833_DIP_LCE_POINTS		8
#define MT6833_DIP_DCE_POINTS		64

/**
 * struct mt6833_dip_params_iggm - Inverse of the gamma, in front of the tone map
 * @header: block header, type MT6833_DIP_PARAMS_IGGM
 * @r: red output, 0 to 4095, by input. The input is 0 to 1022 in steps of 8 up
 *     to 768, steps of 4 up to 896, and steps of 2 above.
 * @g: green output
 * @b: blue output
 */
struct mt6833_dip_params_iggm {
	struct v4l2_isp_block_header header;
	__u16 r[MT6833_DIP_GGM_POINTS];
	__u16 g[MT6833_DIP_GGM_POINTS];
	__u16 b[MT6833_DIP_GGM_POINTS];
};

/**
 * struct mt6833_dip_params_lce - Tone curve that keeps the local contrast
 * @header: block header, type MT6833_DIP_PARAMS_LCE
 * @in: brightness, in the units of the tone map
 * @mid: what the brightness of an area becomes. Its details move along.
 * @out: what @mid becomes, for each pixel
 * @max_slope: limit for the details' contrast, 64 is 1.0
 * @min_slope: lower limit
 * @width: the tone map's size
 * @height: the tone map's size
 * @reserved: set to 0
 * @x: position of the picture's first pixel in the tone map, 32768 is one value
 * @y: position of the first line
 * @step_x: distance of the pixels in the tone map, less than 32768
 * @step_y: distance of the lines
 *
 * Like NR3D this only applies to the picture that it comes with, which then also
 * takes a buffer from the node for the tone map. The gamma has to be off here:
 * MT6833_DIP_PARAMS_IGGM takes it back, and MT6833_DIP_PARAMS_GGM3 puts it on again.
 */
struct mt6833_dip_params_lce {
	struct v4l2_isp_block_header header;
	__u16 in[MT6833_DIP_LCE_POINTS];
	__u16 mid[MT6833_DIP_LCE_POINTS];
	__u16 out[MT6833_DIP_LCE_POINTS];
	__u8 max_slope;
	__u8 min_slope;
	__u16 width;
	__u16 height;
	__u16 reserved;
	__u32 x;
	__u32 y;
	__u16 step_x;
	__u16 step_y;
	__u32 reserved2;
};

/**
 * struct mt6833_dip_params_dce - Tone curve after the gamma
 * @header: block header, type MT6833_DIP_PARAMS_DCE
 * @curve: output, 0 to 1024, for inputs of 16, 32 and so on up to 1024
 */
struct mt6833_dip_params_dce {
	struct v4l2_isp_block_header header;
	__u16 curve[MT6833_DIP_DCE_POINTS];
};

/* DIP: statistics */

#define MT6833_DIP_MAX_STRIPS		16
#define MT6833_DIP_STATS_BINS		64

/**
 * struct mt6833_dip_stats - Histograms in front of the DCE curve
 * @detail: how much the pixels differ from their neighbors, by brightness
 * @luma: number of pixels, by brightness
 *
 * The DIP divides a picture into strips. The buffer holds one of these for each
 * strip, up to MT6833_DIP_MAX_STRIPS.
 */
struct mt6833_dip_stats {
	__u32 detail[MT6833_DIP_STATS_BINS];
	__u32 luma[MT6833_DIP_STATS_BINS];
};

#define MT6833_DIP_PARAMS_MAX_SIZE			\
	(sizeof(struct mt6833_dip_params_dm) +		\
	 sizeof(struct mt6833_dip_params_ccm) +		\
	 sizeof(struct mt6833_dip_params_ggm) +		\
	 sizeof(struct mt6833_dip_params_ynr) +		\
	 sizeof(struct mt6833_dip_params_ee) +		\
	 sizeof(struct mt6833_dip_params_cnr) +		\
	 sizeof(struct mt6833_dip_params_color) +	\
	 sizeof(struct mt6833_dip_params_nr3d) +	\
	 sizeof(struct mt6833_raw_params_blc) +		\
	 sizeof(struct mt6833_raw_params_wb) +		\
	 sizeof(struct mt6833_raw_params_lsc) +		\
	 sizeof(struct mt6833_dip_params_iggm) +	\
	 sizeof(struct mt6833_dip_params_lce) +		\
	 sizeof(struct mt6833_dip_params_ggm) +		\
	 sizeof(struct mt6833_dip_params_dce))

#endif /* _UAPI_MT6833_ISP_H_ */
