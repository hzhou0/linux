/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Registers of the MediaTek MT6833 second image processor stage (DIP), as
 * offsets from the image system's 64 KiB region
 */

#ifndef __MTK_DIP_REGS_H__
#define __MTK_DIP_REGS_H__

#include <linux/bits.h>

/* Image system */
#define IMG_CLOCK_GATE			0x004c
#define IMG_CLOCK_GATE_DIP		BIT(9)
#define IMG_FIFO_RESET			0x0210
#define IMG_FIFO_RESET_ALL		GENMASK(3, 0)

#define DIP_BASE			0x1000
#define DIP_REG(offset)			(DIP_BASE + (offset))

/* Loads the strip table and starts the picture, from the end of the queue */
#define DIP_PICTURE_START		0x0000
#define DIP_PICTURE_START_EN		BIT(0)
#define DIP_TDR_ADDR			DIP_REG(0x0004)
#define DIP_FRAME_HEADER_EN(n)		DIP_REG((n) ? 0x001c : 0x0010)

/* Memory channels */
#define DIP_IMGI			DIP_REG(0x0200)
#define DIP_IMGCI			DIP_REG(0x0330)
#define DIP_LCEI			DIP_REG(0x04d0)
#define DIP_DCESO			DIP_REG(0x0500)
#define DIP_VIPI			DIP_REG(0x0800)
#define DIP_VIPBI			DIP_REG(0x0830)
#define DIP_IMG3O			DIP_REG(0x0890)
#define DIP_IMG3BO			DIP_REG(0x0900)
#define DIP_DMA_ADDR			0x00
#define DIP_DMA_OFFSET			0x04
#define DIP_DMA_XSIZE			0x0c
#define DIP_DMA_YSIZE			0x10
#define DIP_DMA_STRIDE			0x14
#define DIP_DMA_CON(n)			(0x18 + 4 * (n))
#define DIP_DMA_OUT_CROP		0x24

/* Control */
#define DIP_START			DIP_REG(0x1000)
#define DIP_START_QUEUE0		BIT(0)
#define DIP_RGB_EN1			DIP_REG(0x1010)
#define DIP_RGB_EN1_UNPACK		BIT(0)
#define DIP_RGB_EN1_OBC			BIT(5)
#define DIP_RGB_EN1_LSC			BIT(8)
#define DIP_RGB_EN1_WB			BIT(9)
#define DIP_RGB_EN1_DM			BIT(12)
#define DIP_RGB_EN1_SLK1		BIT(20)
#define DIP_RGB_EN2			DIP_REG(0x1014)
#define DIP_RGB_EN2_CCM			BIT(1)
#define DIP_RGB_EN2_GGM			BIT(2)
#define DIP_YUV_EN1			DIP_REG(0x1018)
#define DIP_YUV_EN1_G2CX		BIT(0)
#define DIP_YUV_EN1_C42			BIT(1)
#define DIP_YUV_EN1_YNR			BIT(3)
#define DIP_YUV_EN1_NDG1		BIT(4)
#define DIP_YUV_EN1_C24D3		BIT(6)
#define DIP_YUV_EN1_C2G			BIT(7)
#define DIP_YUV_EN1_IGGM		BIT(8)
#define DIP_YUV_EN1_LCE			BIT(10)
#define DIP_YUV_EN1_GGM3		BIT(11)
#define DIP_YUV_EN1_DCE			BIT(12)
#define DIP_YUV_EN1_DCES		BIT(13)
#define DIP_YUV_EN1_G2C			BIT(14)
#define DIP_YUV_EN1_C42D2		BIT(15)
#define DIP_YUV_EN1_EE			BIT(16)
#define DIP_YUV_EN1_CNR			BIT(20)
#define DIP_YUV_EN1_NDG2		BIT(21)
#define DIP_YUV_EN1_COLOR		BIT(25)
#define DIP_YUV_EN1_CRP			BIT(28)
#define DIP_YUV_EN2			DIP_REG(0x101c)
#define DIP_YUV_EN2_NR3D		BIT(0)
#define DIP_YUV_EN2_CRSP		BIT(1)
/* Three blocks behind CRSP without a known name */
#define DIP_YUV_EN2_OUTPUT		GENMASK(4, 2)
/* The unpackers of the previous picture */
#define DIP_YUV_EN2_UNPACK_PREV		GENMASK(20, 19)
#define DIP_YUV_EN2_C02D1		BIT(23)
#define DIP_YUV_EN2_SLK2		BIT(24)
#define DIP_YUV_EN2_SLK3		BIT(25)
#define DIP_YUV_EN2_SLK4		BIT(26)
#define DIP_YUV_EN2_SLK5		BIT(27)
#define DIP_YUV_EN3			DIP_REG(0x1020)
#define DIP_DMA_EN1			DIP_REG(0x1024)
#define DIP_DMA_EN1_IMGI		BIT(0)
#define DIP_DMA_EN1_IMGCI		BIT(2)
#define DIP_DMA_EN1_LCEI		BIT(19)
#define DIP_DMA_EN1_DCESO		BIT(20)
#define DIP_DMA_EN1_ALWAYS		BIT(29)
#define DIP_DMA_EN2			DIP_REG(0x1028)
#define DIP_DMA_EN2_VIPI		BIT(0)
#define DIP_DMA_EN2_VIPBI		BIT(1)
#define DIP_DMA_EN2_IMG3O		BIT(3)
#define DIP_DMA_EN2_IMG3BO		BIT(4)
#define DIP_MUX_SEL1			DIP_REG(0x1040)
/* For raw input with one color per pixel */
#define DIP_MUX_SEL1_BAYER		0x4000
#define DIP_MUX_SEL2			DIP_REG(0x1044)
#define DIP_MUX_SEL2_NO_NR3D		0x14000
#define DIP_MUX_SEL2_NR3D		0x14500
#define DIP_FMT_SEL1			DIP_REG(0x1050)
#define DIP_FMT_SEL1_RAW10		9
#define DIP_FMT_SEL1_PREV		GENMASK(16, 12)
#define DIP_FMT_SEL1_PREV_2_PLANES	3
#define DIP_FMT_SEL2			DIP_REG(0x1054)
#define DIP_FMT_SEL2_UNUSED		9
#define DIP_FMT_SEL2_OUT		GENMASK(16, 12)
#define DIP_FMT_SEL2_OUT_2_PLANES	3
#define DIP_MISC_SEL			DIP_REG(0x1058)
#define DIP_MISC_SEL_FULL_G		(BIT(2) | BIT(14))
#define DIP_MISC_SEL_RAW		BIT(4)
#define DIP_MISC_SEL_LCE		BIT(10)
#define DIP_MISC_SEL_ALWAYS		GENMASK(29, 28)
#define DIP_TDR_CTL			DIP_REG(0x1060)
#define DIP_TDR_CTL_EN			BIT(0)
#define DIP_TDR_SEL			DIP_REG(0x1064)
/* Words of the strip table to load before the picture starts, in the low bits */
#define DIP_TDR_SEL_DEFAULT		0x14
/* Copies of RGB_EN1, RGB_EN2, YUV_EN1, YUV_EN2, DMA_EN1 and DMA_EN2 */
#define DIP_TDR_BLOCKS(n)		DIP_REG(0x1068 + 4 * (n))
#define DIP_IRQ_CTL			DIP_REG(0x10a0)
#define DIP_IRQ_CTL_WRITE_CLEAR		BIT(31)
#define DIP_CLOCK_GATING_OFF(n)		DIP_REG(0x1110 + 4 * (n))
#define DIP_NUM_CLOCK_GATING		8
/* Loads the two reserved groups at the end of a strip table */
#define DIP_TDR_RESERVED		DIP_REG(0x11ac)
#define DIP_TDR_RESERVED_EN		GENMASK(11, 10)
#define DIP_QUEUE_CTL			DIP_REG(0x1204)
#define DIP_QUEUE_CTL_EN		BIT(0)
#define DIP_QUEUE_CTL_MODE		BIT(4)
#define DIP_QUEUE_ADDR			DIP_REG(0x1208)
#define DIP_QUEUE_SIZE			DIP_REG(0x1210)

/* Blocks */
#define DIP_UNPACK_CTL			DIP_REG(0x2000)
#define DIP_UNPACK_OFFSET		DIP_REG(0x2004)
/* Black level. The registers are the same as in the raw unit. */
#define DIP_OBC				0x2200
#define DIP_OBC_WORDS			28
#define DIP_OBC_DBS			1
#define DIP_OBC_GRAY_BLEND(n)		(2 + (n))
/* Copies of the white balance, and the inverse */
#define DIP_OBC_WB(n)			(17 + (n))
#define DIP_OBC_WB_ONE			0x200
#define DIP_OBC_GAIN_RB			21
#define DIP_OBC_GAIN_G			22
#define DIP_OBC_GAIN_ONE		512
#define DIP_OBC_OFFSET(n)		(23 + (n))
#define DIP_OBC_OFFSET_MASK		GENMASK(21, 0)
#define DIP_LSC				0x2340
#define DIP_LSC_WORDS			9
#define DIP_LSC_CTL			0
#define DIP_LSC_CTL_DEFAULT		0x70400000
#define DIP_LSC_CELLS_H			1
#define DIP_LSC_CELLS_V			2
#define DIP_LSC_CELLS_NUM		GENMASK(20, 12)
#define DIP_LSC_CELLS_SIZE		GENMASK(11, 0)
#define DIP_LSC_LAST_CELL		3
#define DIP_LSC_RATIO(n)		((n) ? 8 : 4)
#define DIP_LSC_RATIO_FULL		0x20202020
#define DIP_WB				0x2380
#define DIP_WB_WORDS			3
#define DIP_DM				0x25c0
#define DIP_DM_INPUT			13
#define DIP_DM_INPUT_FULL_G		BIT(10)
#define DIP_SLK1			0x2640
#define DIP_SLK_WORDS			12
#define DIP_SLK_CENTER			0
#define DIP_SLK_RADIUS(n)		(1 + (n))
#define DIP_SLK_MAX_RADIUS		0x4000
#define DIP_SLK_GAIN			3
#define DIP_SLK_STEP			4
#define DIP_SLK_SLOPE(n)		(7 + (n))
#define DIP_CCM				0x3040
/* Of a matrix: two coefficients per word, the third of a row alone */
#define DIP_MATRIX_LOW			GENMASK(12, 0)
#define DIP_MATRIX_HIGH			GENMASK(28, 16)
#define DIP_GGM				0x30c0
#define DIP_GGM_R			GENMASK(9, 0)
#define DIP_GGM_G			GENMASK(19, 10)
#define DIP_GGM_B			GENMASK(29, 20)
#define DIP_IMGI_CTL(n)			DIP_REG(0x4000 + 4 * (n))
#define DIP_G2CX			0x4180
#define DIP_C42_CTL(n)			DIP_REG(0x41c0 + 4 * (n))
#define DIP_SLK2			0x4240
#define DIP_NDG1			0x4280
#define DIP_NDG_WORDS			6
#define DIP_YNR				0x4300
/* The word after the tables */
#define DIP_YNR_CTL			256
#define DIP_YNR_CTL_TONE_MAP		BIT(20)
#define DIP_C02D1_CTL(n)		DIP_REG(0x4900 + 4 * (n))
#define DIP_C02D1_CTL_EN		BIT(0)
#define DIP_C02D1_CROP_X		DIP_REG(0x4908)
#define DIP_C02D1_CROP_Y		DIP_REG(0x490c)
/* Of the previous picture, for luma and chroma */
#define DIP_UNPACK_PREV_CTL(n)		DIP_REG(0x4940 + 0x40 * (n))
#define DIP_UNPACK_PREV_OFFSET(n)	DIP_REG(0x4944 + 0x40 * (n))
#define DIP_C24D3_CTL			DIP_REG(0x5040)
#define DIP_C2G				0x5080
#define DIP_IGGM			0x50c0
/* Red and green of all points in one word, then blue */
#define DIP_IGGM_LOW			GENMASK(12, 0)
#define DIP_IGGM_HIGH			GENMASK(28, 16)
#define DIP_IGGM_BLUE			256
#define DIP_IGGM_CTL			512
#define DIP_LCE				0x5a00
#define DIP_LCE_WORDS			31
#define DIP_LCE_STEP			1
#define DIP_LCE_SIZE			2
#define DIP_LCE_SLOPE			8
/* Four words each: the brightness, both halves' middle, and the result */
#define DIP_LCE_CURVE(n)		(12 + 4 * (n))
#define DIP_GGM3			0x5a80
#define DIP_DCE				0x6000
#define DIP_DCES			0x6140
#define DIP_G2C				0x6180
#define DIP_C42D2_CTL			DIP_REG(0x61c0)
#define DIP_CHROMA_EDGES		GENMASK(3, 0)
#define DIP_EE				0x6200
#define DIP_SLK4			0x62c0
#define DIP_CNR				0x63c0
#define DIP_SLK3			0x64c0
#define DIP_NDG2			0x6500
#define DIP_COLOR			0x6640
#define DIP_NR3D			0x7000
/* Words of NR3D that depend on the picture */
#define DIP_NR3D_SL2			3
#define DIP_NR3D_SL2_OFF		BIT(20)
#define DIP_NR3D_SIZE			5
#define DIP_NR3D_LIMITS			25
#define DIP_NR3D_COUNTERS		27
#define DIP_NR3D_COUNTER(n)		(26 - 6 * (n))
#define DIP_NR3D_COUNTER_LIMIT(n)	(20 - 6 * (n))
#define DIP_NR3D_COUNTER_MASK		GENMASK(5, 0)
#define DIP_NR3D_NUM_COUNTERS		4
#define DIP_SLK5			0x7600
#define DIP_CRSP_CTL			DIP_REG(0x7680)
#define DIP_CRSP_CTL_DEFAULT		0x80000002
#define DIP_CRSP_OUT_IMG		DIP_REG(0x7684)
#define DIP_CRSP_STEP			DIP_REG(0x7688)
#define DIP_CRSP_STEP_DEFAULT		0x01040004
#define DIP_CRSP_CROP_X			DIP_REG(0x768c)
#define DIP_CRSP_CROP_Y			DIP_REG(0x7690)
#define DIP_CRSP_CROP_NONE		GENMASK(31, 16)
/* Output packers, for luma and chroma */
#define DIP_PACK_CTL(n)			DIP_REG(0x7980 + 0x40 * (n))
#define DIP_PACK_CTL_8_BIT		0x000a0000
#define DIP_CRP_X			DIP_REG(0x7a80)
#define DIP_CRP_Y			DIP_REG(0x7a84)

/* Size of the block registers that a queue can load */
#define DIP_NUM_REG_BYTES		0xc000

/*
 * Queue: a table of register ranges to load before a strip. Each entry has a
 * fixed place. The hardware reads from the address of unused entries too.
 */
#define DIP_QUEUE_ENTRIES		0x97
#define DIP_QUEUE_UNUSED		0x04004184
#define DIP_QUEUE_REG_LOW		GENMASK(15, 0)
#define DIP_QUEUE_WORDS			GENMASK(25, 16)
#define DIP_QUEUE_REG_HIGH		GENMASK(31, 29)
/* The hardware counts registers from here */
#define DIP_QUEUE_REG_BASE		0x21000

#endif /* __MTK_DIP_REGS_H__ */
