// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6833 second image processor stage (DIP): reads raw pictures from
 * memory and writes YUV
 *
 * The command engine (GCE) sets up the DIP, starts it once per strip and waits
 * for its event.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/mailbox/mtk-cmdq-mailbox.h>
#include <linux/mailbox_client.h>
#include <linux/mailbox_controller.h>
#include <linux/media/mediatek/mt6833-isp.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/sizes.h>
#include <linux/soc/mediatek/mtk-cmdq.h>
#include <linux/workqueue.h>

#include <media/media-device.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-isp.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-vmalloc.h>

#include "mtk_dip_regs.h"
#include "mtk_dip_strips.h"

#define MTK_DIP_MIN_SIZE		64
#define MTK_DIP_MAX_WIDTH		4096
#define MTK_DIP_MAX_HEIGHT		4096
#define MTK_DIP_STRIDE_ALIGN		16
#define MTK_DIP_CONFIG_ALIGN		16
#define MTK_DIP_PACKET_SIZE		SZ_8K
#define MTK_DIP_TIMEOUT_MS		500
#define MTK_DIP_AUTOSUSPEND_MS		100

enum mtk_dip_node_id {
	MTK_DIP_NODE_INPUT,
	MTK_DIP_NODE_OUTPUT,
	MTK_DIP_NODE_PARAMS,
	MTK_DIP_NUM_NODES,
};

struct mtk_dip;

struct mtk_dip_format {
	u32 fourcc;
	/* Raw only: the color of the first pixel, and the bits of eight pixels */
	u8 pixel_id;
	u8 bits;
	bool full_green;
	const char *description;
};

struct mtk_dip_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
	/* Of a parameter buffer, out of userspace's reach */
	struct v4l2_isp_buffer *params;
};

struct mtk_dip_node {
	struct mtk_dip *dip;
	unsigned int id;
	struct video_device vdev;
	struct media_pad pad;
	struct vb2_queue queue;
	/* Serializes the node's ioctls and its queue */
	struct mutex lock;
	struct v4l2_pix_format pix;
	const struct mtk_dip_format *format;
	struct v4l2_meta_format meta;
	/* Under the device's lock */
	struct list_head buffers;
	bool streaming;
};

/* Everything that the hardware reads besides the picture */
struct mtk_dip_config {
	__le32 queue[DIP_QUEUE_ENTRIES][2];
	__le32 unused;
	__le32 regs[DIP_NUM_REG_BYTES / 4] __aligned(MTK_DIP_CONFIG_ALIGN);
	__le32 strips[DIP_MAX_STRIPS][DIP_STRIP_MAX_WORDS] __aligned(MTK_DIP_CONFIG_ALIGN);
};

struct mtk_dip {
	struct device *dev;
	void __iomem *base;
	struct clk_bulk_data *clks;
	int num_clks;

	struct cmdq_client *cmdq;
	struct cmdq_client_reg cmdq_reg;
	struct cmdq_pkt pkt;
	u32 event;
	struct completion done;
	int status;

	struct mtk_dip_config *config;
	dma_addr_t config_addr;

	struct media_device mdev;
	struct v4l2_device v4l2_dev;
	struct media_entity entity;
	struct media_pad pads[MTK_DIP_NUM_NODES];
	struct mtk_dip_node nodes[MTK_DIP_NUM_NODES];

	struct workqueue_struct *wq;
	struct work_struct work;
	/* Protects the nodes' buffer lists and streaming flags */
	spinlock_t lock;
	u32 sequence;
};

static const struct mtk_dip_format mtk_dip_raw_formats[] = {
	{ V4L2_PIX_FMT_MTISP_SBGGR10, 0, 80, false,
	  "10-bit Bayer BGGR (MTK packed)" },
	{ V4L2_PIX_FMT_MTISP_SGBRG10, 1, 80, false,
	  "10-bit Bayer GBRG (MTK packed)" },
	{ V4L2_PIX_FMT_MTISP_SGRBG10, 2, 80, false,
	  "10-bit Bayer GRBG (MTK packed)" },
	{ V4L2_PIX_FMT_MTISP_SRGGB10, 3, 80, false,
	  "10-bit Bayer RGGB (MTK packed)" },
	{ V4L2_PIX_FMT_MTISP_SBGGR10F, 0, 120, true,
	  "10-bit Bayer BGGR (MTK full G)" },
	{ V4L2_PIX_FMT_MTISP_SGBRG10F, 1, 120, true,
	  "10-bit Bayer GBRG (MTK full G)" },
	{ V4L2_PIX_FMT_MTISP_SGRBG10F, 2, 120, true,
	  "10-bit Bayer GRBG (MTK full G)" },
	{ V4L2_PIX_FMT_MTISP_SRGGB10F, 3, 120, true,
	  "10-bit Bayer RGGB (MTK full G)" },
};

static const struct mtk_dip_format mtk_dip_yuv_formats[] = {
	{ V4L2_PIX_FMT_NV12 },
};

/* -----------------------------------------------------------------------------
 * Block settings
 */

/* What the demosaic has after power on */
static const u32 mtk_dip_dm[MT6833_DIP_DM_WORDS] = {
	0x00010144, 0x00300600, 0x00600600, 0x07ff0100, 0x02008020, 0x003fffe0,
	0x08420000, 0x81028000, 0x00000050, 0x00000000, 0x145034dc, 0x0034ff55,
	0x00df2064, 0x00000000, 0x0000000f, 0x00005555, 0x0000000f, 0x00000410,
	0x00000000, 0x00000000, 0x00000000, 0x00000053, 0x00000210, 0x00000000,
	0x00017894, 0x000000c0,
};

/* No dependence on the distance from the picture's center */
static const u32 mtk_dip_slk[12];

/* Q9. The last three words are the control and chroma fading. */
static const u32 mtk_dip_ccm_identity[] = {
	0x00000200, 0x00000000, 0x02000000, 0x00000000, 0x00000000, 0x00000200,
	0x00000009, 0x0fdf0020, 0x1ce729ce,
};

/* BT.601, full range, Q9. G2CX has lens shading behind the matrix, left off. */
static const u32 mtk_dip_rgb_to_yuv[13] = {
	0x012d0099, 0x0000003a, 0x075607aa, 0x00000100, 0x072a0100, 0x000007d6,
};

static const u32 mtk_dip_yuv_to_rgb[] = {
	0x00000200, 0x000002ce, 0x07500200, 0x00000692, 0x038b0200, 0x00000000,
};

/* The control word behind a matrix that is not 1:1 */
#define DIP_CCM_CTL_COLOR		0x00000049

/* The gamma tables' control words. Bit 0 leaves the values as they are. */
#define DIP_GGM_CTL_ON			0x000f07fe
#define DIP_GGM_CTL_OFF			0x000f07ff
#define DIP_IGGM_CTL_OFF		0x00001fff

/* A block that the queue loads. @index is its place in the queue. */
struct mtk_dip_block {
	u8 index;
	u16 offset;
	u16 words;
	const u32 *values;
	/* For tables: only the last word before the end is set */
	u16 ctl_word;
	u32 ctl;
};

static const u32 mtk_dip_picture_start[] = { DIP_PICTURE_START_EN };

static const struct mtk_dip_block mtk_dip_blocks[] = {
	{ 0x41, DIP_DM, ARRAY_SIZE(mtk_dip_dm), mtk_dip_dm },
	{ 0x42, DIP_SLK1, ARRAY_SIZE(mtk_dip_slk), mtk_dip_slk },
	{ 0x47, DIP_CCM, ARRAY_SIZE(mtk_dip_ccm_identity), mtk_dip_ccm_identity },
	{ 0x49, DIP_GGM, 194, NULL, 192, DIP_GGM_CTL_OFF },
	{ 0x52, DIP_G2CX, 13, mtk_dip_rgb_to_yuv },
	{ 0x69, DIP_C2G, 6, mtk_dip_yuv_to_rgb },
	{ 0x6a, DIP_IGGM, 513, NULL, 512, DIP_IGGM_CTL_OFF },
	{ 0x6d, DIP_GGM3, 194, NULL, 192, DIP_GGM_CTL_OFF },
	{ 0x70, DIP_G2C, 6, mtk_dip_rgb_to_yuv },
	{ 0x96, DIP_PICTURE_START, ARRAY_SIZE(mtk_dip_picture_start),
	  mtk_dip_picture_start },
};

/* Writes the queue and the default settings */
static void mtk_dip_init_config(struct mtk_dip *dip)
{
	struct mtk_dip_config *config = dip->config;

	for (unsigned int i = 0; i < DIP_QUEUE_ENTRIES; i++) {
		config->queue[i][0] = cpu_to_le32(DIP_QUEUE_UNUSED);
		config->queue[i][1] =
			cpu_to_le32(lower_32_bits(dip->config_addr +
						  offsetof(struct mtk_dip_config, unused)));
	}

	for (unsigned int i = 0; i < ARRAY_SIZE(mtk_dip_blocks); i++) {
		const struct mtk_dip_block *block = &mtk_dip_blocks[i];
		u32 reg = DIP_QUEUE_REG_BASE + block->offset;
		dma_addr_t addr = dip->config_addr +
				  offsetof(struct mtk_dip_config, regs) +
				  block->offset;
		__le32 *regs = &config->regs[block->offset / 4];

		config->queue[block->index][0] =
			cpu_to_le32(FIELD_PREP(DIP_QUEUE_REG_LOW, reg & 0xffff) |
				    FIELD_PREP(DIP_QUEUE_WORDS, block->words - 1) |
				    FIELD_PREP(DIP_QUEUE_REG_HIGH, reg >> 16));
		config->queue[block->index][1] = cpu_to_le32(lower_32_bits(addr));

		if (block->values)
			for (unsigned int j = 0; j < block->words; j++)
				regs[j] = cpu_to_le32(block->values[j]);
		else
			regs[block->ctl_word] = cpu_to_le32(block->ctl);
	}
}

static void mtk_dip_set_block(struct mtk_dip *dip, u16 offset, unsigned int word,
			      u32 val)
{
	dip->config->regs[offset / 4 + word] = cpu_to_le32(val);
}

static void mtk_dip_set_dm(struct mtk_dip *dip, const u32 *regs)
{
	for (unsigned int i = 0; i < MT6833_DIP_DM_WORDS; i++)
		mtk_dip_set_block(dip, DIP_DM, i, regs[i]);
}

static void mtk_dip_set_ccm(struct mtk_dip *dip, const struct mt6833_dip_params_ccm *ccm)
{
	if (!ccm) {
		for (unsigned int i = 0; i < ARRAY_SIZE(mtk_dip_ccm_identity); i++)
			mtk_dip_set_block(dip, DIP_CCM, i, mtk_dip_ccm_identity[i]);
		return;
	}

	for (unsigned int i = 0; i < 3; i++) {
		const s16 *row = ccm->coef[i];

		mtk_dip_set_block(dip, DIP_CCM, 2 * i,
				  FIELD_PREP(DIP_MATRIX_LOW, row[0]) |
				  FIELD_PREP(DIP_MATRIX_HIGH, row[1]));
		mtk_dip_set_block(dip, DIP_CCM, 2 * i + 1,
				  FIELD_PREP(DIP_MATRIX_LOW, row[2]));
	}
	mtk_dip_set_block(dip, DIP_CCM, 6, DIP_CCM_CTL_COLOR);
}

static void mtk_dip_set_ggm(struct mtk_dip *dip, const struct mt6833_dip_params_ggm *ggm)
{
	if (ggm)
		for (unsigned int i = 0; i < MT6833_DIP_GGM_POINTS; i++)
			mtk_dip_set_block(dip, DIP_GGM, i,
					  FIELD_PREP(DIP_GGM_R, ggm->r[i]) |
					  FIELD_PREP(DIP_GGM_G, ggm->g[i]) |
					  FIELD_PREP(DIP_GGM_B, ggm->b[i]));
	mtk_dip_set_block(dip, DIP_GGM, MT6833_DIP_GGM_POINTS,
			  ggm ? DIP_GGM_CTL_ON : DIP_GGM_CTL_OFF);
}

static void mtk_dip_apply_params(struct mtk_dip *dip, const struct v4l2_isp_buffer *params)
{
	unsigned int offset = 0;

	while (offset < params->data_size) {
		const struct v4l2_isp_block_header *header =
			(const void *)&params->data[offset];
		const void *block = header;

		if (header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE)
			block = NULL;

		switch (header->type) {
		case MT6833_DIP_PARAMS_DM:
			mtk_dip_set_dm(dip, block ?
				       ((const struct mt6833_dip_params_dm *)block)->regs :
				       mtk_dip_dm);
			break;
		case MT6833_DIP_PARAMS_CCM:
			mtk_dip_set_ccm(dip, block);
			break;
		case MT6833_DIP_PARAMS_GGM:
			mtk_dip_set_ggm(dip, block);
			break;
		}
		offset += header->size;
	}
}

/* -----------------------------------------------------------------------------
 * Jobs
 */

static void mtk_dip_write(struct mtk_dip *dip, u16 reg, u32 val)
{
	cmdq_pkt_write(&dip->pkt, dip->cmdq_reg.subsys, reg, val);
}

static void mtk_dip_write_mask(struct mtk_dip *dip, u16 reg, u32 mask, u32 val)
{
	cmdq_pkt_write_mask(&dip->pkt, dip->cmdq_reg.subsys, reg, val, mask);
}

static void mtk_dip_write_channel(struct mtk_dip *dip, u16 base, dma_addr_t addr,
				  u32 bytes, u32 lines, u32 stride)
{
	mtk_dip_write(dip, base + DIP_DMA_ADDR, lower_32_bits(addr));
	mtk_dip_write(dip, base + DIP_DMA_OFFSET, 0);
	mtk_dip_write(dip, base + DIP_DMA_XSIZE, bytes - 1);
	mtk_dip_write(dip, base + DIP_DMA_YSIZE, lines - 1);
	mtk_dip_write(dip, base + DIP_DMA_STRIDE, stride);
}

static void mtk_dip_write_frame(struct mtk_dip *dip, dma_addr_t in, dma_addr_t out)
{
	const struct v4l2_pix_format *raw = &dip->nodes[MTK_DIP_NODE_INPUT].pix;
	const struct v4l2_pix_format *yuv = &dip->nodes[MTK_DIP_NODE_OUTPUT].pix;
	const struct mtk_dip_format *format = dip->nodes[MTK_DIP_NODE_INPUT].format;
	const u32 en[] = {
		DIP_RGB_EN1_UNPACK | DIP_RGB_EN1_DM | DIP_RGB_EN1_SLK1,
		DIP_RGB_EN2_CCM | DIP_RGB_EN2_GGM,
		DIP_YUV_EN1_G2CX | DIP_YUV_EN1_C42 | DIP_YUV_EN1_C24D3 |
		DIP_YUV_EN1_C2G | DIP_YUV_EN1_IGGM | DIP_YUV_EN1_GGM3 |
		DIP_YUV_EN1_G2C | DIP_YUV_EN1_C42D2 | DIP_YUV_EN1_CRP,
		DIP_YUV_EN2_CRSP | DIP_YUV_EN2_OUTPUT,
		DIP_DMA_EN1_IMGI | DIP_DMA_EN1_ALWAYS,
		DIP_DMA_EN2_IMG3O | DIP_DMA_EN2_IMG3BO,
	};

	mtk_dip_write(dip, DIP_UNPACK_CTL, 0);
	mtk_dip_write(dip, DIP_UNPACK_OFFSET, 0);

	mtk_dip_write(dip, DIP_TDR_CTL, DIP_TDR_CTL_EN);
	mtk_dip_write(dip, DIP_TDR_SEL, DIP_TDR_SEL_DEFAULT);
	mtk_dip_write_mask(dip, DIP_TDR_RESERVED, DIP_TDR_RESERVED_EN,
			   DIP_TDR_RESERVED_EN);
	for (unsigned int i = 0; i < ARRAY_SIZE(en); i++)
		mtk_dip_write(dip, DIP_TDR_BLOCKS(i), en[i]);

	mtk_dip_write(dip, DIP_RGB_EN1, en[0]);
	mtk_dip_write(dip, DIP_RGB_EN2, en[1]);
	mtk_dip_write(dip, DIP_YUV_EN1, en[2]);
	mtk_dip_write(dip, DIP_YUV_EN2, en[3]);
	mtk_dip_write(dip, DIP_YUV_EN3, 0);
	mtk_dip_write(dip, DIP_DMA_EN1, en[4]);
	mtk_dip_write(dip, DIP_DMA_EN2, en[5]);
	mtk_dip_write(dip, DIP_MUX_SEL1, format->full_green ? 0 : DIP_MUX_SEL1_BAYER);
	mtk_dip_write(dip, DIP_MUX_SEL2, DIP_MUX_SEL2_NO_NR3D);
	mtk_dip_write(dip, DIP_FMT_SEL1, DIP_FMT_SEL1_RAW10);
	mtk_dip_write(dip, DIP_FMT_SEL2, DIP_FMT_SEL2_UNUSED |
		      FIELD_PREP(DIP_FMT_SEL2_OUT, DIP_FMT_SEL2_OUT_2_PLANES));
	mtk_dip_write(dip, DIP_MISC_SEL, DIP_MISC_SEL_ALWAYS | DIP_MISC_SEL_RAW |
		      (format->full_green ? DIP_MISC_SEL_FULL_G : 0));

	mtk_dip_write(dip, DIP_C42_CTL(0), 0);
	mtk_dip_write(dip, DIP_C42_CTL(1), DIP_CHROMA_EDGES);
	mtk_dip_write(dip, DIP_C24D3_CTL, DIP_CHROMA_EDGES);
	mtk_dip_write(dip, DIP_C42D2_CTL, DIP_CHROMA_EDGES);
	mtk_dip_write(dip, DIP_CRP_X, 0);
	mtk_dip_write(dip, DIP_CRP_Y, 0);
	mtk_dip_write(dip, DIP_CRSP_CTL, DIP_CRSP_CTL_DEFAULT);
	mtk_dip_write(dip, DIP_CRSP_STEP, DIP_CRSP_STEP_DEFAULT);
	mtk_dip_write(dip, DIP_CRSP_OUT_IMG, 0);
	mtk_dip_write(dip, DIP_CRSP_CROP_X, DIP_CRSP_CROP_NONE);
	mtk_dip_write(dip, DIP_CRSP_CROP_Y, DIP_CRSP_CROP_NONE);

	mtk_dip_write(dip, DIP_FRAME_HEADER_EN(0), 0);
	mtk_dip_write(dip, DIP_FRAME_HEADER_EN(1), 0);
	mtk_dip_write(dip, DIP_CLOCK_GATING_OFF(4), 0);

	mtk_dip_write_channel(dip, DIP_IMGI, in, raw->width * format->bits / 64,
			      raw->height, raw->bytesperline);
	mtk_dip_write(dip, DIP_IMGI_CTL(0), 0);
	mtk_dip_write(dip, DIP_IMGI_CTL(1), 0);
	mtk_dip_write_channel(dip, DIP_IMG3O, out, yuv->width, yuv->height,
			      yuv->bytesperline);
	mtk_dip_write(dip, DIP_IMG3O + DIP_DMA_OUT_CROP, 0);
	mtk_dip_write(dip, DIP_PACK_CTL(0), DIP_PACK_CTL_8_BIT);
	mtk_dip_write_channel(dip, DIP_IMG3BO,
			      out + yuv->bytesperline * yuv->height,
			      yuv->width, yuv->height / 2, yuv->bytesperline);
	mtk_dip_write(dip, DIP_IMG3BO + DIP_DMA_OUT_CROP, 0);
	mtk_dip_write(dip, DIP_PACK_CTL(1), DIP_PACK_CTL_8_BIT);

	mtk_dip_write(dip, DIP_QUEUE_ADDR,
		      lower_32_bits(dip->config_addr +
				    offsetof(struct mtk_dip_config, queue)));
}

static void mtk_dip_write_strip(struct mtk_dip *dip, unsigned int index)
{
	static const struct {
		u16 reg;
		u32 val;
	} irq_clear[] = {
		{ DIP_REG(0x10a8), 0x16ffffff }, { DIP_REG(0x10b8), 0x000003ff },
		{ DIP_REG(0x10c8), 0xfe0000ff }, { DIP_REG(0x10d8), 0xf807ffff },
		{ DIP_REG(0x10e8), 0x0007ffff }, { DIP_REG(0x10f8), 0x0007ffff },
	};

	mtk_dip_write(dip, DIP_TDR_ADDR,
		      lower_32_bits(dip->config_addr +
				    offsetof(struct mtk_dip_config, strips[index])));
	for (unsigned int i = 0; i < ARRAY_SIZE(irq_clear); i++)
		mtk_dip_write(dip, irq_clear[i].reg, irq_clear[i].val);
	mtk_dip_write_mask(dip, IMG_FIFO_RESET, IMG_FIFO_RESET_ALL,
			   IMG_FIFO_RESET_ALL);
	mtk_dip_write_mask(dip, IMG_FIFO_RESET, IMG_FIFO_RESET_ALL, 0);
	mtk_dip_write_mask(dip, IMG_CLOCK_GATE, IMG_CLOCK_GATE_DIP, 0);
	mtk_dip_write(dip, DIP_START, DIP_START_QUEUE0);
	cmdq_pkt_wfe(&dip->pkt, dip->event, true);
}

static int mtk_dip_build(struct mtk_dip *dip, dma_addr_t in, dma_addr_t out)
{
	const struct mtk_dip_node *input = &dip->nodes[MTK_DIP_NODE_INPUT];
	const struct mtk_dip_picture pic = {
		.width = input->pix.width,
		.height = input->pix.height,
		.bits_per_pixel = input->format->bits / 8,
		.pixel_id = input->format->pixel_id,
	};
	struct mtk_dip_strip strips[DIP_MAX_STRIPS];
	u32 words[DIP_STRIP_MAX_WORDS];
	int num_strips;

	num_strips = mtk_dip_cut_strips(&pic, strips, DIP_MAX_STRIPS);
	if (num_strips < 0)
		return num_strips;

	for (unsigned int i = 0; i < num_strips; i++) {
		int count = mtk_dip_fill_strip(&pic, &strips[i], words);

		if (count < 0)
			return count;
		for (unsigned int j = 0; j < count; j++)
			dip->config->strips[i][j] = cpu_to_le32(words[j]);
	}

	dip->pkt.cmd_buf_size = 0;
	cmdq_pkt_clear_event(&dip->pkt, dip->event);
	mtk_dip_write_frame(dip, in, out);
	for (unsigned int i = 0; i < num_strips; i++)
		mtk_dip_write_strip(dip, i);

	return cmdq_pkt_eoc(&dip->pkt);
}

static void mtk_dip_cmdq_callback(struct mbox_client *client, void *msg)
{
	struct mtk_dip *dip = dev_get_drvdata(client->dev);
	struct cmdq_cb_data *data = msg;

	dip->status = data->sta;
	complete(&dip->done);
}

static int mtk_dip_run(struct mtk_dip *dip)
{
	struct device *mbox_dev = dip->cmdq->chan->mbox->dev;
	int ret;

	reinit_completion(&dip->done);
	dma_sync_single_for_device(mbox_dev, dip->pkt.pa_base,
				   dip->pkt.cmd_buf_size, DMA_TO_DEVICE);
	ret = mbox_send_message(dip->cmdq->chan, &dip->pkt);
	if (ret < 0)
		return ret;
	mbox_client_txdone(dip->cmdq->chan, 0);

	if (!wait_for_completion_timeout(&dip->done,
					 msecs_to_jiffies(MTK_DIP_TIMEOUT_MS))) {
		dev_err(dip->dev, "job timed out\n");
		mbox_flush(dip->cmdq->chan, USEC_PER_MSEC);
		return -ETIMEDOUT;
	}

	return dip->status;
}

static struct mtk_dip_buffer *mtk_dip_next_buffer(struct mtk_dip_node *node)
{
	struct mtk_dip_buffer *buf;

	buf = list_first_entry(&node->buffers, struct mtk_dip_buffer, list);
	list_del(&buf->list);

	return buf;
}

static bool mtk_dip_get_job(struct mtk_dip *dip, struct mtk_dip_buffer *bufs[])
{
	guard(spinlock_irq)(&dip->lock);

	/* Parameters are optional */
	for (unsigned int i = 0; i < MTK_DIP_NUM_NODES; i++)
		if (dip->nodes[i].streaming ? list_empty(&dip->nodes[i].buffers) :
					      i != MTK_DIP_NODE_PARAMS)
			return false;

	for (unsigned int i = 0; i < MTK_DIP_NUM_NODES; i++)
		bufs[i] = dip->nodes[i].streaming ?
			  mtk_dip_next_buffer(&dip->nodes[i]) : NULL;

	return true;
}

static void mtk_dip_work(struct work_struct *work)
{
	struct mtk_dip *dip = container_of(work, struct mtk_dip, work);
	struct mtk_dip_buffer *bufs[MTK_DIP_NUM_NODES];
	int ret;

	while (mtk_dip_get_job(dip, bufs)) {
		struct vb2_v4l2_buffer *in = &bufs[MTK_DIP_NODE_INPUT]->vb;
		struct vb2_v4l2_buffer *out = &bufs[MTK_DIP_NODE_OUTPUT]->vb;

		if (bufs[MTK_DIP_NODE_PARAMS])
			mtk_dip_apply_params(dip, bufs[MTK_DIP_NODE_PARAMS]->params);

		ret = pm_runtime_resume_and_get(dip->dev);
		if (!ret) {
			ret = mtk_dip_build(dip,
					    vb2_dma_contig_plane_dma_addr(&in->vb2_buf, 0),
					    vb2_dma_contig_plane_dma_addr(&out->vb2_buf, 0));
			if (!ret)
				ret = mtk_dip_run(dip);
			/* Only losing power resets everything after an error */
			if (ret)
				pm_runtime_put_sync_suspend(dip->dev);
			else
				pm_runtime_put_autosuspend(dip->dev);
		}

		out->vb2_buf.timestamp = in->vb2_buf.timestamp;
		out->field = V4L2_FIELD_NONE;
		for (unsigned int i = 0; i < MTK_DIP_NUM_NODES; i++) {
			if (!bufs[i])
				continue;
			bufs[i]->vb.sequence = dip->sequence;
			vb2_buffer_done(&bufs[i]->vb.vb2_buf,
					ret ? VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
		}
		dip->sequence++;
	}
}

/* -----------------------------------------------------------------------------
 * Video nodes
 */

static struct mtk_dip_buffer *to_mtk_dip_buffer(struct vb2_buffer *vb)
{
	return container_of(to_vb2_v4l2_buffer(vb), struct mtk_dip_buffer, vb);
}

static u32 mtk_dip_node_size(const struct mtk_dip_node *node)
{
	return node->id == MTK_DIP_NODE_PARAMS ? node->meta.buffersize :
						 node->pix.sizeimage;
}

static int mtk_dip_validate_ccm(struct device *dev,
				const struct v4l2_isp_block_header *block)
{
	const struct mt6833_dip_params_ccm *ccm = (const void *)block;

	if (block->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE)
		return 0;

	for (unsigned int i = 0; i < 9; i++)
		if (ccm->coef[i / 3][i % 3] < -4096 || ccm->coef[i / 3][i % 3] > 4095)
			return -EINVAL;

	return 0;
}

static const struct v4l2_isp_params_block_type_info mtk_dip_params_info[] = {
	[MT6833_DIP_PARAMS_DM] = { .size = sizeof(struct mt6833_dip_params_dm) },
	[MT6833_DIP_PARAMS_CCM] = {
		.size = sizeof(struct mt6833_dip_params_ccm),
		.block_validate = mtk_dip_validate_ccm,
	},
	[MT6833_DIP_PARAMS_GGM] = { .size = sizeof(struct mt6833_dip_params_ggm) },
};

static int mtk_dip_queue_setup(struct vb2_queue *vq, unsigned int *num_buffers,
			       unsigned int *num_planes, unsigned int sizes[],
			       struct device *alloc_devs[])
{
	struct mtk_dip_node *node = vb2_get_drv_priv(vq);

	if (*num_planes)
		return sizes[0] < mtk_dip_node_size(node) ? -EINVAL : 0;

	*num_planes = 1;
	sizes[0] = mtk_dip_node_size(node);

	return 0;
}

static int mtk_dip_buf_init(struct vb2_buffer *vb)
{
	struct mtk_dip_node *node = vb2_get_drv_priv(vb->vb2_queue);
	struct mtk_dip_buffer *buf = to_mtk_dip_buffer(vb);

	if (node->id != MTK_DIP_NODE_PARAMS)
		return 0;

	buf->params = kvmalloc(node->meta.buffersize, GFP_KERNEL);

	return buf->params ? 0 : -ENOMEM;
}

static void mtk_dip_buf_cleanup(struct vb2_buffer *vb)
{
	struct mtk_dip_buffer *buf = to_mtk_dip_buffer(vb);

	kvfree(buf->params);
	buf->params = NULL;
}

static int mtk_dip_params_prepare(struct mtk_dip_node *node, struct vb2_buffer *vb)
{
	struct mtk_dip_buffer *buf = to_mtk_dip_buffer(vb);
	struct device *dev = node->dip->dev;
	int ret;

	ret = v4l2_isp_params_validate_buffer_size(dev, vb, node->meta.buffersize);
	if (ret)
		return ret;

	memcpy(buf->params, vb2_plane_vaddr(vb, 0), vb2_get_plane_payload(vb, 0));

	return v4l2_isp_params_validate_buffer(dev, vb, buf->params, mtk_dip_params_info,
					       ARRAY_SIZE(mtk_dip_params_info));
}

static int mtk_dip_buf_prepare(struct vb2_buffer *vb)
{
	struct mtk_dip_node *node = vb2_get_drv_priv(vb->vb2_queue);

	if (node->id == MTK_DIP_NODE_PARAMS)
		return mtk_dip_params_prepare(node, vb);

	if (vb2_plane_size(vb, 0) < node->pix.sizeimage)
		return -EINVAL;

	if (V4L2_TYPE_IS_CAPTURE(vb->type))
		vb2_set_plane_payload(vb, 0, node->pix.sizeimage);

	return 0;
}

static void mtk_dip_buf_queue(struct vb2_buffer *vb)
{
	struct mtk_dip_node *node = vb2_get_drv_priv(vb->vb2_queue);
	struct mtk_dip *dip = node->dip;

	scoped_guard(spinlock_irqsave, &dip->lock)
		list_add_tail(&to_mtk_dip_buffer(vb)->list, &node->buffers);
	queue_work(dip->wq, &dip->work);
}

static int mtk_dip_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct mtk_dip_node *node = vb2_get_drv_priv(vq);
	struct mtk_dip *dip = node->dip;
	const struct v4l2_pix_format *in = &dip->nodes[MTK_DIP_NODE_INPUT].pix;
	const struct v4l2_pix_format *out = &dip->nodes[MTK_DIP_NODE_OUTPUT].pix;
	bool sizes_match = in->width == out->width && in->height == out->height;
	struct mtk_dip_buffer *buf, *tmp;
	bool other_streaming;

	guard(spinlock_irqsave)(&dip->lock);

	other_streaming = (node->id == MTK_DIP_NODE_INPUT &&
			   dip->nodes[MTK_DIP_NODE_OUTPUT].streaming) ||
			  (node->id == MTK_DIP_NODE_OUTPUT &&
			   dip->nodes[MTK_DIP_NODE_INPUT].streaming);

	/* Whichever picture node starts second sees both formats fixed */
	if (other_streaming && !sizes_match) {
		list_for_each_entry_safe(buf, tmp, &node->buffers, list) {
			list_del(&buf->list);
			vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_QUEUED);
		}
		return -EPIPE;
	}

	node->streaming = true;
	queue_work(dip->wq, &dip->work);

	return 0;
}

static void mtk_dip_stop_streaming(struct vb2_queue *vq)
{
	struct mtk_dip_node *node = vb2_get_drv_priv(vq);
	struct mtk_dip *dip = node->dip;
	struct mtk_dip_buffer *buf, *tmp;

	scoped_guard(spinlock_irq, &dip->lock)
		node->streaming = false;
	flush_work(&dip->work);

	/* The next user starts from the defaults */
	if (node->id == MTK_DIP_NODE_PARAMS)
		mtk_dip_init_config(dip);

	guard(spinlock_irq)(&dip->lock);
	list_for_each_entry_safe(buf, tmp, &node->buffers, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
	}
}

static const struct vb2_ops mtk_dip_vb2_ops = {
	.queue_setup = mtk_dip_queue_setup,
	.buf_init = mtk_dip_buf_init,
	.buf_cleanup = mtk_dip_buf_cleanup,
	.buf_prepare = mtk_dip_buf_prepare,
	.buf_queue = mtk_dip_buf_queue,
	.start_streaming = mtk_dip_start_streaming,
	.stop_streaming = mtk_dip_stop_streaming,
};

static const struct mtk_dip_format *mtk_dip_formats(struct mtk_dip_node *node,
						    unsigned int *count)
{
	if (node->queue.is_output) {
		*count = ARRAY_SIZE(mtk_dip_raw_formats);
		return mtk_dip_raw_formats;
	}

	*count = ARRAY_SIZE(mtk_dip_yuv_formats);
	return mtk_dip_yuv_formats;
}

static const struct mtk_dip_format *mtk_dip_adjust(struct mtk_dip_node *node,
						   struct v4l2_pix_format *pix)
{
	const struct mtk_dip_format *formats, *format;
	unsigned int count, stride;

	formats = mtk_dip_formats(node, &count);
	format = &formats[0];
	for (unsigned int i = 0; i < count; i++)
		if (formats[i].fourcc == pix->pixelformat)
			format = &formats[i];

	pix->pixelformat = format->fourcc;
	/* Strips are cut in steps of 16 pixels, raw is packed by 4 */
	v4l_bound_align_image(&pix->width, MTK_DIP_MIN_SIZE, MTK_DIP_MAX_WIDTH, 3,
			      &pix->height, MTK_DIP_MIN_SIZE, MTK_DIP_MAX_HEIGHT,
			      1, 0);
	stride = node->queue.is_output ? pix->width * format->bits / 64 : pix->width;
	pix->bytesperline = ALIGN(clamp(pix->bytesperline, stride,
					2 * MTK_DIP_MAX_WIDTH),
				  MTK_DIP_STRIDE_ALIGN);
	pix->sizeimage = pix->bytesperline * pix->height;
	if (!node->queue.is_output)
		pix->sizeimage += pix->sizeimage / 2;
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = node->queue.is_output ? V4L2_COLORSPACE_RAW :
						  V4L2_COLORSPACE_SRGB;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_601;
	pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	pix->xfer_func = V4L2_XFER_FUNC_DEFAULT;

	return format;
}

static int mtk_dip_querycap(struct file *file, void *fh,
			    struct v4l2_capability *cap)
{
	strscpy(cap->driver, "mtk-dip", sizeof(cap->driver));
	strscpy(cap->card, "MediaTek MT6833 DIP", sizeof(cap->card));

	return 0;
}

static int mtk_dip_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	struct mtk_dip_node *node = video_drvdata(file);
	const struct mtk_dip_format *formats;
	unsigned int count;

	formats = mtk_dip_formats(node, &count);
	if (f->index >= count)
		return -EINVAL;

	f->pixelformat = formats[f->index].fourcc;
	if (formats[f->index].description)
		strscpy(f->description, formats[f->index].description,
			sizeof(f->description));

	return 0;
}

static int mtk_dip_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct mtk_dip_node *node = video_drvdata(file);

	f->fmt.pix = node->pix;

	return 0;
}

static int mtk_dip_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	mtk_dip_adjust(video_drvdata(file), &f->fmt.pix);

	return 0;
}

static int mtk_dip_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct mtk_dip_node *node = video_drvdata(file);

	if (vb2_is_busy(&node->queue))
		return -EBUSY;

	node->format = mtk_dip_adjust(node, &f->fmt.pix);
	node->pix = f->fmt.pix;

	return 0;
}

static int mtk_dip_enum_meta(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	struct mtk_dip_node *node = video_drvdata(file);

	if (f->index)
		return -EINVAL;

	f->pixelformat = node->meta.dataformat;
	strscpy(f->description, "MT6833 DIP Parameters", sizeof(f->description));

	return 0;
}

static int mtk_dip_g_meta(struct file *file, void *fh, struct v4l2_format *f)
{
	struct mtk_dip_node *node = video_drvdata(file);

	f->fmt.meta = node->meta;

	return 0;
}

static const struct v4l2_ioctl_ops mtk_dip_ioctl_ops = {
	.vidioc_querycap = mtk_dip_querycap,
	.vidioc_enum_fmt_vid_cap = mtk_dip_enum_fmt,
	.vidioc_g_fmt_vid_cap = mtk_dip_g_fmt,
	.vidioc_s_fmt_vid_cap = mtk_dip_s_fmt,
	.vidioc_try_fmt_vid_cap = mtk_dip_try_fmt,
	.vidioc_enum_fmt_vid_out = mtk_dip_enum_fmt,
	.vidioc_g_fmt_vid_out = mtk_dip_g_fmt,
	.vidioc_s_fmt_vid_out = mtk_dip_s_fmt,
	.vidioc_try_fmt_vid_out = mtk_dip_try_fmt,
	.vidioc_enum_fmt_meta_out = mtk_dip_enum_meta,
	.vidioc_g_fmt_meta_out = mtk_dip_g_meta,
	.vidioc_s_fmt_meta_out = mtk_dip_g_meta,
	.vidioc_try_fmt_meta_out = mtk_dip_g_meta,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
};

static const struct v4l2_file_operations mtk_dip_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.unlocked_ioctl = video_ioctl2,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
};

static const struct {
	const char *name;
	enum v4l2_buf_type type;
	u32 caps;
} mtk_dip_node_info[MTK_DIP_NUM_NODES] = {
	[MTK_DIP_NODE_INPUT] = {
		.name = "mtk-dip input",
		.type = V4L2_BUF_TYPE_VIDEO_OUTPUT,
		.caps = V4L2_CAP_VIDEO_OUTPUT,
	},
	[MTK_DIP_NODE_OUTPUT] = {
		.name = "mtk-dip output",
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
		.caps = V4L2_CAP_VIDEO_CAPTURE,
	},
	[MTK_DIP_NODE_PARAMS] = {
		.name = "mtk-dip params",
		.type = V4L2_BUF_TYPE_META_OUTPUT,
		.caps = V4L2_CAP_META_OUTPUT,
	},
};

static int mtk_dip_register_node(struct mtk_dip *dip, unsigned int id)
{
	struct v4l2_pix_format pix = { .width = 1920, .height = 1080 };
	struct mtk_dip_node *node = &dip->nodes[id];
	bool to_dip = id != MTK_DIP_NODE_OUTPUT;
	struct video_device *vdev = &node->vdev;
	struct vb2_queue *q = &node->queue;
	int ret;

	node->dip = dip;
	node->id = id;
	INIT_LIST_HEAD(&node->buffers);
	ret = devm_mutex_init(dip->dev, &node->lock);
	if (ret)
		return ret;

	q->type = mtk_dip_node_info[id].type;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->drv_priv = node;
	q->ops = &mtk_dip_vb2_ops;
	q->mem_ops = id == MTK_DIP_NODE_PARAMS ? &vb2_vmalloc_memops :
						 &vb2_dma_contig_memops;
	q->buf_struct_size = sizeof(struct mtk_dip_buffer);
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	q->lock = &node->lock;
	q->dev = dip->dev;
	ret = vb2_queue_init(q);
	if (ret)
		return ret;

	node->format = mtk_dip_adjust(node, &pix);
	node->pix = pix;
	node->meta.dataformat = V4L2_META_FMT_MT6833_DIP_PARAMS;
	node->meta.buffersize = v4l2_isp_buffer_size(MT6833_DIP_PARAMS_MAX_SIZE);

	strscpy(vdev->name, mtk_dip_node_info[id].name, sizeof(vdev->name));
	vdev->fops = &mtk_dip_fops;
	vdev->ioctl_ops = &mtk_dip_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->lock = &node->lock;
	vdev->v4l2_dev = &dip->v4l2_dev;
	vdev->queue = q;
	vdev->vfl_dir = to_dip ? VFL_DIR_TX : VFL_DIR_RX;
	vdev->device_caps = V4L2_CAP_STREAMING | V4L2_CAP_IO_MC |
			    mtk_dip_node_info[id].caps;
	video_set_drvdata(vdev, node);

	node->pad.flags = to_dip ? MEDIA_PAD_FL_SOURCE : MEDIA_PAD_FL_SINK;
	ret = media_entity_pads_init(&vdev->entity, 1, &node->pad);
	if (ret)
		return ret;

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		return ret;

	if (to_dip)
		return media_create_pad_link(&vdev->entity, 0, &dip->entity, id,
					     MEDIA_LNK_FL_ENABLED |
					     MEDIA_LNK_FL_IMMUTABLE);

	return media_create_pad_link(&dip->entity, id, &vdev->entity, 0,
				     MEDIA_LNK_FL_ENABLED | MEDIA_LNK_FL_IMMUTABLE);
}

/* -----------------------------------------------------------------------------
 * Probe
 */

static int mtk_dip_runtime_suspend(struct device *dev)
{
	struct mtk_dip *dip = dev_get_drvdata(dev);

	clk_bulk_disable_unprepare(dip->num_clks, dip->clks);

	return 0;
}

static void mtk_dip_init_hw(struct mtk_dip *dip)
{
	/* FIFO size, and the levels at which a channel asks for priority */
	static const struct {
		u16 base;
		u32 con[3];
	} channels[] = {
		{ DIP_IMGI, { 0x80000100, 0x01000100, 0x00ab008b } },
		{ DIP_IMG3O, { 0x80000080, 0x00800080, 0x00550045 } },
		{ DIP_IMG3BO, { 0x80000040, 0x00400040, 0x002b0023 } },
	};
	void __iomem *base = dip->base - DIP_BASE;

	for (unsigned int i = 0; i < DIP_NUM_CLOCK_GATING; i++)
		writel(~0, base + DIP_CLOCK_GATING_OFF(i));

	writel(DIP_IRQ_CTL_WRITE_CLEAR, base + DIP_IRQ_CTL);
	writel(DIP_QUEUE_CTL_EN | DIP_QUEUE_CTL_MODE, base + DIP_QUEUE_CTL);
	writel(sizeof(dip->config->queue), base + DIP_QUEUE_SIZE);

	for (unsigned int i = 0; i < ARRAY_SIZE(channels); i++)
		for (unsigned int j = 0; j < 3; j++)
			writel(channels[i].con[j],
			       base + channels[i].base + DIP_DMA_CON(j));
}

static int mtk_dip_runtime_resume(struct device *dev)
{
	struct mtk_dip *dip = dev_get_drvdata(dev);
	int ret;

	ret = clk_bulk_prepare_enable(dip->num_clks, dip->clks);
	if (ret)
		return ret;

	mtk_dip_init_hw(dip);

	return 0;
}

static void mtk_dip_unregister(struct mtk_dip *dip)
{
	for (unsigned int i = 0; i < MTK_DIP_NUM_NODES; i++)
		vb2_video_unregister_device(&dip->nodes[i].vdev);
	media_device_unregister(&dip->mdev);
	media_device_unregister_entity(&dip->entity);
	v4l2_device_unregister(&dip->v4l2_dev);
	media_device_cleanup(&dip->mdev);
}

static int mtk_dip_register(struct mtk_dip *dip)
{
	int ret;

	dip->mdev.dev = dip->dev;
	strscpy(dip->mdev.model, "mtk-dip", sizeof(dip->mdev.model));
	media_device_init(&dip->mdev);
	dip->v4l2_dev.mdev = &dip->mdev;
	ret = v4l2_device_register(dip->dev, &dip->v4l2_dev);
	if (ret) {
		media_device_cleanup(&dip->mdev);
		return ret;
	}

	dip->entity.name = "mtk-dip";
	dip->entity.obj_type = MEDIA_ENTITY_TYPE_BASE;
	dip->entity.function = MEDIA_ENT_F_PROC_VIDEO_ISP;
	dip->pads[MTK_DIP_NODE_INPUT].flags = MEDIA_PAD_FL_SINK;
	dip->pads[MTK_DIP_NODE_OUTPUT].flags = MEDIA_PAD_FL_SOURCE;
	dip->pads[MTK_DIP_NODE_PARAMS].flags = MEDIA_PAD_FL_SINK;
	ret = media_entity_pads_init(&dip->entity, MTK_DIP_NUM_NODES, dip->pads);
	if (ret)
		goto err_unregister;
	ret = media_device_register_entity(&dip->mdev, &dip->entity);
	if (ret)
		goto err_unregister;

	for (unsigned int i = 0; i < MTK_DIP_NUM_NODES; i++) {
		ret = mtk_dip_register_node(dip, i);
		if (ret)
			goto err_unregister;
	}

	ret = media_device_register(&dip->mdev);
	if (ret)
		goto err_unregister;

	return 0;

err_unregister:
	mtk_dip_unregister(dip);
	return ret;
}

static int mtk_dip_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_dip *dip;
	int ret;

	dip = devm_kzalloc_obj(dev, *dip);
	if (!dip)
		return -ENOMEM;
	dip->dev = dev;
	platform_set_drvdata(pdev, dip);
	spin_lock_init(&dip->lock);
	init_completion(&dip->done);
	INIT_WORK(&dip->work, mtk_dip_work);

	dip->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dip->base))
		return PTR_ERR(dip->base);

	dip->num_clks = devm_clk_bulk_get_all(dev, &dip->clks);
	if (dip->num_clks < 0)
		return dev_err_probe(dev, dip->num_clks,
				     "failed to get the clocks\n");

	ret = cmdq_dev_get_client_reg(dev, &dip->cmdq_reg, 0);
	if (ret)
		return ret;
	ret = device_property_read_u32(dev, "mediatek,gce-events", &dip->event);
	if (ret)
		return dev_err_probe(dev, ret, "no done event\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(34));
	if (ret)
		return ret;
	vb2_dma_contig_set_max_seg_size(dev, UINT_MAX);

	dip->config = dmam_alloc_coherent(dev, sizeof(*dip->config),
					  &dip->config_addr, GFP_KERNEL);
	if (!dip->config)
		return -ENOMEM;
	mtk_dip_init_config(dip);

	pm_runtime_set_autosuspend_delay(dev, MTK_DIP_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	dip->wq = devm_alloc_ordered_workqueue(dev, "mtk-dip", WQ_HIGHPRI);
	if (!dip->wq)
		return -ENOMEM;

	dip->cmdq = cmdq_mbox_create(dev, 0);
	if (IS_ERR(dip->cmdq))
		return dev_err_probe(dev, PTR_ERR(dip->cmdq),
				     "failed to get the command engine\n");
	dip->cmdq->client.rx_callback = mtk_dip_cmdq_callback;

	ret = cmdq_pkt_create(dip->cmdq, &dip->pkt, MTK_DIP_PACKET_SIZE);
	if (ret)
		goto err_mbox_destroy;

	ret = mtk_dip_register(dip);
	if (ret)
		goto err_pkt_destroy;

	return 0;

err_pkt_destroy:
	cmdq_pkt_destroy(dip->cmdq, &dip->pkt);
err_mbox_destroy:
	cmdq_mbox_destroy(dip->cmdq);
	return ret;
}

static void mtk_dip_remove(struct platform_device *pdev)
{
	struct mtk_dip *dip = platform_get_drvdata(pdev);

	mtk_dip_unregister(dip);
	cancel_work_sync(&dip->work);
	cmdq_pkt_destroy(dip->cmdq, &dip->pkt);
	cmdq_mbox_destroy(dip->cmdq);
}

static DEFINE_RUNTIME_DEV_PM_OPS(mtk_dip_pm_ops, mtk_dip_runtime_suspend,
				 mtk_dip_runtime_resume, NULL);

static const struct of_device_id mtk_dip_of_match[] = {
	{ .compatible = "mediatek,mt6833-dip" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_dip_of_match);

static struct platform_driver mtk_dip_driver = {
	.probe = mtk_dip_probe,
	.remove = mtk_dip_remove,
	.driver = {
		.name = "mtk-dip",
		.of_match_table = mtk_dip_of_match,
		.pm = pm_ptr(&mtk_dip_pm_ops),
	},
};
module_platform_driver(mtk_dip_driver);

MODULE_DESCRIPTION("MediaTek MT6833 second image processor stage driver");
MODULE_LICENSE("GPL");
