/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Registers of the MediaTek MT6833 raw units. Writes go to the outer copy and
 * take effect at the next frame start.
 */

#ifndef __MTK_RAW_REGS_H__
#define __MTK_RAW_REGS_H__

#include <linux/bits.h>

#define RAW_EN				0x0004
#define RAW_EN_TG			BIT(0)
#define RAW_EN_SEP			BIT(1)
#define RAW_EN_BPC			BIT(2)
#define RAW_EN_OBC			BIT(3)
#define RAW_EN_DGN			BIT(5)
#define RAW_EN_LSC			BIT(6)
#define RAW_EN_WB			BIT(7)
#define RAW_EN_MRG_R7			BIT(9)
#define RAW_EN_FG			BIT(10)
#define RAW_EN_MRG_R5			BIT(11)
#define RAW_EN_LCES			BIT(12)
#define RAW_EN_AA			BIT(17)
#define RAW_EN_CRP_R3			BIT(19)
#define RAW_EN_TOP			BIT(20)
#define RAW_EN_SEP_R2			BIT(26)
#define RAW_EN2				0x0008
#define RAW_EN2_BIN			BIT(1)
#define RAW_EN2_CRP_R5			BIT(3)
#define RAW_EN2_RRZ			BIT(8)
#define RAW_EN2_MRG_R5			BIT(10)
#define RAW_EN2_CRP_R1			BIT(16)
#define RAW_EN2_AF			BIT(17)
#define RAW_EN2_QBN_R1			BIT(18)
#define RAW_EN2_RLB			BIT(25)
#define RAW_EN2_CRP_R6			BIT(27)
/* Always on in the vendor's setup, function unknown */
#define RAW_EN2_RESERVED		(BIT(11) | BIT(13))
#define RAW_EN3				0x000c
#define RAW_EN3_MRG_R3			BIT(17)
#define RAW_DMA_EN			0x0014
#define RAW_DMA2_EN			0x0018
#define RAW_DMA_IMGO			BIT(0)
#define RAW_DMA_RRZO			BIT(2)
#define RAW_DMA_AAO			BIT(8)
#define RAW_DMA_AAHO			BIT(9)
#define RAW_DMA_AFO			BIT(10)
#define RAW_DMA_LCESO			BIT(13)
#define RAW_DMA_LCESHO			BIT(14)
#define RAW_DMA2_LSCI			BIT(3)
#define RAW_DB_EN(n)			(0x0020 + 4 * (n))
#define RAW_DCM_DIS(n)			(0x0030 + 4 * (n))
#define RAW_SEL				0x0040
#define RAW_SEL_FRONT			GENMASK(11, 9)
#define RAW_SEL_FRONT_SEP		6
#define RAW_SEL_CRP_R3			GENMASK(13, 12)
#define RAW_SEL_CRP_R3_MRG_R3		2
#define RAW_SEL_DEFAULT			0x06070190
#define RAW_SEL2			0x0044
#define RAW_SEL2_DEFAULT		3
#define RAW_FMT_SEL			0x0048
#define RAW_FMT_SEL_PIXEL_ID		GENMASK(1, 0)
#define RAW_FMT_SEL_IMGO		GENMASK(8, 4)
#define RAW_FMT_SEL_IMGO_PACKED10	9
#define RAW_FMT_SEL_IMGO_UNPACKED10	13
#define RAW_FMT_SEL_TG			GENMASK(14, 12)
#define RAW_FMT_SEL_TG_RAW10		1
#define RAW_FMT_SEL_TG_PIXEL_MODE	GENMASK(19, 18)
#define RAW_FMT_SEL_BIN			(BIT(10) | BIT(22))
#define RAW_FMT2_SEL			0x004c
#define RAW_FMT2_SEL_DEFAULT		0xfc000928
#define RAW_MISC			0x0054
#define RAW_MISC_ONE_UNIT		0x00120074
#define RAW_DONE_SEL2			0x005c
#define RAW_DONE_SEL2_DEFAULT		0x40000000
#define RAW_FBC_EN			0x0060
#define RAW_FBC_INC			0x0064
#define RAW_SW_CTL			0x007c
#define RAW_SW_CTL_RESET_TRIGGER	BIT(0)
#define RAW_SW_CTL_RESET_DONE		BIT(1)
#define RAW_SW_CTL_RESET		BIT(2)
#define RAW_DCM_DIS_RAW			0x00b0
#define RAW_INT_EN			0x0100
#define RAW_INT_STATUS			0x0104
#define RAW_INT_TG_ERR			BIT(4)
#define RAW_INT_TG_GRAB_ERR		BIT(5)
#define RAW_INT_SOF			BIT(6)
#define RAW_INT_FRAME_DONE		BIT(16)
#define RAW_INT_DMA_ERR			BIT(23)
#define RAW_CQ_EN			0x0200

#define RAW_SEP_CTL			0x0380
#define RAW_SEP_CTL_DEFAULT		0x000f0208
#define RAW_SEP_CROP			0x0384
#define RAW_SEP_LINES			0x0388
#define RAW_CRP_R3_X			0x0c80
#define RAW_CRP_R3_Y			0x0c84
#define RAW_MRG_R3_CTL			0x2740
#define RAW_MRG_R3_CTL_DEFAULT		0x001f0008
#define RAW_MRG_R3_CROP			0x2744
#define RAW_MRG_R3_LINES		0x2748

#define RAW_BPC_BASE			0x03c0
#define RAW_OBC_DBS			0x04c4
#define RAW_OBC_GRAY_BLEND(n)		(0x04c8 + 4 * (n))
#define RAW_OBC_WB_RB			0x0504
#define RAW_OBC_WB_G			0x0508
#define RAW_OBC_WB_INV_RB		0x050c
#define RAW_OBC_WB_INV_G		0x0510
#define RAW_OBC_WB_ONE			0x200
#define RAW_OBC_GAIN_RB			0x0514
#define RAW_OBC_GAIN_G			0x0518
#define RAW_OBC_GAIN_ONE		512
#define RAW_OBC_OFFSET(n)		(0x051c + 4 * (n))
#define RAW_OBC_OFFSET_MASK		GENMASK(21, 0)
#define RAW_CRP_R5_X			0x0540
#define RAW_CRP_R5_Y			0x0544
#define RAW_DGN_GAIN(n)			(0x0580 + 4 * (n))
#define RAW_LSC_CTL			0x05c0
#define RAW_LSC_CTL_DEFAULT		0x70400000
#define RAW_LSC_CELLS_H			0x05c4
#define RAW_LSC_CELLS_V			0x05c8
#define RAW_LSC_CELLS_NUM		GENMASK(20, 12)
#define RAW_LSC_CELLS_SIZE		GENMASK(11, 0)
#define RAW_LSC_LAST_CELL		0x05cc
#define RAW_LSC_RATIO(n)		((n) ? 0x05e0 : 0x05d0)
#define RAW_LSC_RATIO_FULL		0x20202020
#define RAW_WB_GAIN(n)			(0x0600 + 4 * (n))
#define RAW_MRG_R7_CTL			0x0740
#define RAW_MRG_R7_CTL_DEFAULT		0x001f0118
#define RAW_MRG_R7_CROP			0x0744
#define RAW_MRG_R7_LINES		0x0748
#define RAW_MRG_R5_CTL			0x07c0
#define RAW_MRG_R5_CTL_DEFAULT		0x001f0110
#define RAW_MRG_R5_CROP			0x07c4
#define RAW_MRG_R5_LINES		0x07c8
/* The small picture of the brightness */
#define RAW_LCES_IN			0x0804
#define RAW_LCES_OUT			0x0808
#define RAW_LCES_EN			0x080c
#define RAW_LCES_STEP_H			0x0810
#define RAW_LCES_STEP_V			0x0814
#define RAW_LCES_STEP_BITS		21
#define RAW_LCES_WB(n)			(0x0824 + 4 * (n))
#define RAW_LCES_WB_ONE			0x200
#define RAW_LCES_CCM(n)			(0x082c + 4 * (n))
#define RAW_LCES_CCM_LOW		GENMASK(12, 0)
#define RAW_LCES_CCM_HIGH		GENMASK(28, 16)
#define RAW_LCES_CCM_BITS		9
/* How much a value has to differ from its neighbors to count as detail */
#define RAW_LCES_DETAIL			0x0840
#define RAW_LCES_DETAIL_DEFAULT		0x0001012c
#define RAW_LCES_BLEND			0x0844
#define RAW_LCES_BLEND_DEFAULT		0x80050640
/* Bit 0 is for halved pictures */
#define RAW_LCES_CTL			0x0880
#define RAW_LCES_CTL_DEFAULT		0x30
/* Pixels of the sensor per value */
#define RAW_LCES_SCALE			10
#define RAW_BIN_CTL			0x0d80
#define RAW_BIN_CTL_DEFAULT		2
#define RAW_MRG_R5_CTL2			0x11c0
#define RAW_MRG_R5_CTL2_DEFAULT		0x10
#define RAW_CRP_R1_X			0x1340
#define RAW_CRP_R1_Y			0x1344
/* The width of the autofocus block, which everything passes even if it is off */
#define RAW_AF_CON			0x1380
#define RAW_AF_CON2			0x1384
#define RAW_AF_WIDTH			0x1390
#define RAW_AF_WINDOW_START		0x1394
#define RAW_AF_WINDOW_SIZE		0x1398
#define RAW_AF_WINDOW_PITCH		0x139c
#define RAW_AF_WINDOW_NUM		0x13a0
/* Six filters of 12 signed bytes, at every 16 bytes */
#define RAW_AF_FILTER(n)		(0x13b0 + 4 * (n))
#define RAW_AF_THRESHOLD(n)		(0x1430 + 4 * (n))
/* Two gamma curves in front of the filters */
#define RAW_AF_GAMMA(set, n)		(((set) ? 0x1470 : 0x1450) + 4 * (n))
#define RAW_SEP_R2_CTL			0x1d80
#define RAW_SEP_R2_CTL_DEFAULT		0x000f0148
#define RAW_SEP_R2_CROP			0x1d84
#define RAW_SEP_R2_LINES		0x1d88
#define RAW_CRP_R6_X			0x2640
#define RAW_CRP_R6_Y			0x2644

/* Window statistics */
#define RAW_AA_WINDOW_EN		0x0a00
#define RAW_AA_WINDOW_START		0x0a04
#define RAW_AA_WINDOW_SIZE		0x0a08
#define RAW_AA_WINDOW_PITCH		0x0a0c
#define RAW_AA_WINDOW_NUM		0x0a10
#define RAW_AA_WINDOW_COUNT_R		0x0a54
#define RAW_AA_WINDOW_COUNT_G		0x0a58
#define RAW_AA_WINDOW_COUNT_B		0x0a5c
#define RAW_AA_HIST_KIND(set)		((set) ? 0x0b48 : 0x0b10)
#define RAW_AA_HIST_WINDOW(set, n)	(((set) ? 0x0b50 : 0x0b18) + 4 * (n))
#define RAW_AA_HIST_BINNING		0x0b84
#define RAW_AA_HIST_BINNING_DEFAULT	0x295
#define RAW_AA_HIST_SIZE		0x0b88

/* Resizer */
#define RAW_RRZ_CTL			0x1100
#define RAW_RRZ_CTL_DEFAULT		0x00000183
#define RAW_RRZ_CTL_TABLE_H		GENMASK(21, 16)
#define RAW_RRZ_CTL_TABLE_V		GENMASK(29, 24)
#define RAW_RRZ_IN			0x1104
#define RAW_RRZ_OUT			0x1108
#define RAW_RRZ_STEP_H			0x110c
#define RAW_RRZ_STEP_V			0x1110
#define RAW_RRZ_STEP_ONE		32768
#define RAW_RRZ_START_H		0x1114
#define RAW_RRZ_START_H_SUB		0x1118
#define RAW_RRZ_START_V		0x111c
#define RAW_RRZ_START_V_SUB		0x1120
#define RAW_RRZ_TABLE_G			0x1134

/* Buffer counters, one pair of registers per output */
#define RAW_FBC_IMGO			0x0e00
#define RAW_FBC_RRZO			0x0e08
#define RAW_FBC_AAO			0x0e38
#define RAW_FBC_AAHO			0x0ea8
#define RAW_FBC_AFO			0x0e30
#define RAW_FBC_LCESO			0x0e20
#define RAW_FBC_LCESHO			0x0e28
#define RAW_FBC_CTL1_MODE		BIT(11)
#define RAW_FBC_CTL1_EN			BIT(15)
#define RAW_FBC_CTL2			0x0004
#define RAW_FBC_CTL2_BUFFERS		GENMASK(23, 16)

/* Timing generator */
#define RAW_TG_SEN_MODE			0x1f00
#define RAW_TG_SEN_MODE_EN		BIT(0)
#define RAW_TG_SEN_MODE_FOUR_PIXEL	GENMASK(14, 13)
#define RAW_TG_SEN_MODE_TIMESTAMP	BIT(16)
#define RAW_TG_VF_CON			0x1f04
#define RAW_TG_VF_CON_EN		BIT(0)
#define RAW_TG_GRAB_PXL			0x1f08
#define RAW_TG_GRAB_LIN			0x1f0c
#define RAW_TG_RECEIVED			0x1f38
#define RAW_TG_STATE			0x1f3c

#define RAW_DMA_ERR_IMGO		0x4068
#define RAW_DMA_FRAME_HEADER_EN		0x40bc

/* DMA ports */
#define RAW_LSCI_BASE			0x4390
#define RAW_AAHO_BASE			0x4430
#define RAW_AAO_BASE			0x44a0
#define RAW_AFO_BASE			0x4510
#define RAW_LCESO_BASE			0x4660
#define RAW_LCESHO_BASE			0x46d0
#define RAW_IMGO_BASE			0x4820
#define RAW_RRZO_BASE			0x4900
#define RAW_PORT_ADDR			0x00
#define RAW_PORT_OFFSET			0x04
#define RAW_PORT_DRS			0x08
#define RAW_PORT_XSIZE			0x0c
#define RAW_PORT_YSIZE			0x10
#define RAW_PORT_STRIDE			0x14
#define RAW_PORT_CON			0x18
#define RAW_PORT_CON2			0x1c
#define RAW_PORT_CON3			0x20
#define RAW_PORT_CROP			0x24

/* First and last position of a crop, inclusive */
#define RAW_RANGE_END			GENMASK(31, 16)

/* Pairs of values, such as width and height */
#define RAW_LOW				GENMASK(15, 0)
#define RAW_HIGH			GENMASK(31, 16)

#endif /* __MTK_RAW_REGS_H__ */
