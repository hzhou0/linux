/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Registers of the MediaTek MT6833 video encoder
 *
 * There is no public documentation. Names and meanings come from the values
 * that the vendor's encoder writes, and from trying them.
 */
#ifndef __MTK_VENC_REGS_H__
#define __MTK_VENC_REGS_H__

#include <linux/bitfield.h>
#include <linux/bits.h>

#define VENC_MODE			0x0000
#define   VENC_MODE_FIRST		0x0f60bf60
#define   VENC_MODE_NEXT		0x0fa0bf60
#define VENC_KEY_CONFIG			0x0004
#define   VENC_KEY_QP			GENMASK(31, 26)
#define   VENC_KEY_CONFIG_DEFAULT	0x00078000
#define   VENC_KEY_DISTANCE		GENMASK(11, 0)
#define VENC_INTER_CONFIG		0x0008
#define   VENC_INTER_CONFIG_DEFAULT	0x626e03af
#define   VENC_INTER_QP			GENMASK(15, 10)
#define VENC_SEARCH			0x000c
#define   VENC_SEARCH_SMALL		0x912f8000
#define   VENC_SEARCH_LARGE		0x924f8000
#define VENC_PICTURE			0x0010
#define   VENC_PICTURE_SMALL		(0x0332 << 16)
#define   VENC_PICTURE_LARGE		(0x0312 << 16)
#define   VENC_PICTURE_KEY		0xb406
#define   VENC_PICTURE_KEY_ID		BIT(3)
#define   VENC_PICTURE_AFTER_KEY	0x8400
#define   VENC_PICTURE_INTER		0x8500
/* Pictures since the key frame, both */
#define VENC_FRAME_NUM			0x0014
#define VENC_FRAME_ORDER		0x0018
#define VENC_SIZE			0x0024
#define   VENC_SIZE_HEIGHT		GENMASK(31, 16)
#define   VENC_SIZE_WIDTH		GENMASK(15, 0)
#define VENC_INPUT			0x0028
#define   VENC_INPUT_NV12		0
#define   VENC_INPUT_FORMAT		GENMASK(31, 28)
#define   VENC_INPUT_LUMA_STRIDE	GENMASK(27, 20)
#define   VENC_INPUT_CHROMA_STRIDE	GENMASK(19, 11)
/* Lines missing in the last row of macroblocks */
#define   VENC_INPUT_PADDING		GENMASK(3, 0)
#define VENC_NUM_MBS			0x002c
#define VENC_START			0x0058
#define   VENC_START_FRAME		BIT(2)
#define VENC_IRQ_STATUS			0x005c
#define VENC_IRQ_ACK			0x0060
#define   VENC_IRQ_BUFFER_FULL		BIT(3)
/* Addresses are the lower 32 bits, in units of 16 bytes */
#define VENC_ADDR(addr)			(lower_32_bits(addr) >> 4)
#define VENC_STREAM_ADDR		0x0064
#define VENC_STREAM_SIZE		0x0068
#define   VENC_STREAM_SIZE_SHIFT	7
#define VENC_INPUT_LUMA_ADDR		0x006c
#define VENC_INPUT_CHROMA_ADDR		0x0070
#define VENC_REC_LUMA_ADDR		0x0074
#define VENC_REC_CHROMA_ADDR		0x0078
#define VENC_REF_LUMA_ADDR		0x007c
#define VENC_REF_CHROMA_ADDR		0x0080
#define VENC_MV_WRITE_ADDR		0x0084
#define VENC_MV_READ_ADDR		0x0088
#define VENC_STREAM_LEN			0x0098
#define VENC_RESET			0x00a8
#define VENC_ENABLE			0x00ec
/* Lower half: when to ask for bus priority, grows with the width */
#define VENC_BUS_PRIORITY		0x01c4

#endif /* __MTK_VENC_REGS_H__ */
