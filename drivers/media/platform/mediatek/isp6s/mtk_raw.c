// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6833 raw unit, the first stage of the image processor: takes the
 * picture from the sensor interface, writes it to memory in full and scaled down,
 * and gathers statistics
 *
 * Settings go to the outer copy of the registers and take effect at the next
 * frame start.
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/media/mediatek/mt6833-isp.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>

#include <media/media-device.h>
#include <media/v4l2-async.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-isp.h>
#include <media/v4l2-mc.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-vmalloc.h>

#include "mtk_raw_regs.h"

#define MTK_RAW_MIN_SIZE		64
#define MTK_RAW_MAX_WIDTH		4096
#define MTK_RAW_MAX_HEIGHT		4096
#define MTK_RAW_STRIDE_ALIGN		16
/* Wider pictures are halved before the scaler and the statistics */
#define MTK_RAW_MAX_WHOLE_WIDTH		3280

#define MTK_RAW_INT_MASK		(RAW_INT_TG_ERR | RAW_INT_TG_GRAB_ERR | \
					 RAW_INT_SOF | RAW_INT_FRAME_DONE | \
					 RAW_INT_DMA_ERR)

/* Every pad but the sink belongs to the node with the same number less one */
enum mtk_raw_pad {
	MTK_RAW_PAD_SINK,
	MTK_RAW_PAD_RAW,
	MTK_RAW_PAD_SCALED,
	MTK_RAW_PAD_STATS,
	MTK_RAW_PAD_TONE_MAP,
	MTK_RAW_PAD_PARAMS,
	MTK_RAW_NUM_PADS,
};

enum mtk_raw_node_id {
	MTK_RAW_NODE_RAW,
	MTK_RAW_NODE_SCALED,
	MTK_RAW_NODE_STATS,
	MTK_RAW_NODE_TONE_MAP,
	MTK_RAW_NODE_PARAMS,
	MTK_RAW_NUM_NODES,
};

/* The nodes that get their data from behind the correction blocks */
#define MTK_RAW_NODES_PROCESSED		(BIT(MTK_RAW_NODE_SCALED) | BIT(MTK_RAW_NODE_STATS) | \
					 BIT(MTK_RAW_NODE_TONE_MAP))

struct mtk_raw_format {
	u32 fourcc;
	u32 code;
	/* The color of the first pixel, as the hardware counts them */
	u8 pixel_id;
	/* Bits of eight pixels */
	u8 bits;
	/* Of the full picture in memory */
	u8 hw_format;
	const char *description;
};

struct mtk_raw_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
	dma_addr_t addr;
	/* Of a parameter buffer, out of userspace's reach */
	struct v4l2_isp_buffer *params;
};

struct mtk_raw_node {
	struct mtk_raw *raw;
	unsigned int id;
	struct video_device vdev;
	struct media_pad pad;
	struct vb2_queue queue;
	/* Serializes the node's ioctls and its queue */
	struct mutex lock;
	struct v4l2_pix_format pix;
	struct v4l2_meta_format meta;

	/* Under the unit's irq_lock */
	struct list_head buffers;
	/* Handed to the hardware, used from the next frame start on */
	struct mtk_raw_buffer *next;
	/* Being written */
	struct mtk_raw_buffer *active;
};

struct mtk_raw {
	struct device *dev;
	void __iomem *base;
	struct clk_bulk_data *clks;
	int num_clks;
	int irq;

	struct media_device mdev;
	struct v4l2_device v4l2_dev;
	struct v4l2_async_notifier notifier;
	struct v4l2_subdev *seninf;
	/* Takes the stream for phase detection */
	struct v4l2_async_connection *camsv_asc;
	struct v4l2_subdev *camsv;
	struct media_pipeline pipe;

	struct v4l2_subdev sd;
	struct media_pad pads[MTK_RAW_NUM_PADS];
	struct mtk_raw_node nodes[MTK_RAW_NUM_NODES];

	/* Protects nodes_streaming and starting and stopping */
	struct mutex lock;
	unsigned long nodes_streaming;
	/* The source pad that stands for all while the unit runs */
	u32 stream_pad;

	/* One shading table in use, one to fill */
	struct mt6833_raw_lsc_color *lsc_table[2];
	dma_addr_t lsc_addr[2];
	unsigned int lsc_next;

	/* Protects the nodes' buffers and the fields below */
	spinlock_t irq_lock;
	unsigned long nodes_active;
	u32 en;
	u32 sequence;
	bool in_frame;
};

static const struct mtk_raw_format mtk_raw_formats[] = {
	{ V4L2_PIX_FMT_SBGGR10, MEDIA_BUS_FMT_SBGGR10_1X10, 0, 128,
	  RAW_FMT_SEL_IMGO_UNPACKED10 },
	{ V4L2_PIX_FMT_SGBRG10, MEDIA_BUS_FMT_SGBRG10_1X10, 1, 128,
	  RAW_FMT_SEL_IMGO_UNPACKED10 },
	{ V4L2_PIX_FMT_SGRBG10, MEDIA_BUS_FMT_SGRBG10_1X10, 2, 128,
	  RAW_FMT_SEL_IMGO_UNPACKED10 },
	{ V4L2_PIX_FMT_SRGGB10, MEDIA_BUS_FMT_SRGGB10_1X10, 3, 128,
	  RAW_FMT_SEL_IMGO_UNPACKED10 },
	{ V4L2_PIX_FMT_MTISP_SBGGR10, MEDIA_BUS_FMT_SBGGR10_1X10, 0, 80,
	  RAW_FMT_SEL_IMGO_PACKED10, "10-bit Bayer BGGR (MTK packed)" },
	{ V4L2_PIX_FMT_MTISP_SGBRG10, MEDIA_BUS_FMT_SGBRG10_1X10, 1, 80,
	  RAW_FMT_SEL_IMGO_PACKED10, "10-bit Bayer GBRG (MTK packed)" },
	{ V4L2_PIX_FMT_MTISP_SGRBG10, MEDIA_BUS_FMT_SGRBG10_1X10, 2, 80,
	  RAW_FMT_SEL_IMGO_PACKED10, "10-bit Bayer GRBG (MTK packed)" },
	{ V4L2_PIX_FMT_MTISP_SRGGB10, MEDIA_BUS_FMT_SRGGB10_1X10, 3, 80,
	  RAW_FMT_SEL_IMGO_PACKED10, "10-bit Bayer RGGB (MTK packed)" },
};

static const struct mtk_raw_format mtk_raw_scaled_formats[] = {
	{ V4L2_PIX_FMT_MTISP_SBGGR10F, MEDIA_BUS_FMT_SBGGR10_1X10, 0, 120, 0,
	  "10-bit Bayer BGGR (MTK full G)" },
	{ V4L2_PIX_FMT_MTISP_SGBRG10F, MEDIA_BUS_FMT_SGBRG10_1X10, 1, 120, 0,
	  "10-bit Bayer GBRG (MTK full G)" },
	{ V4L2_PIX_FMT_MTISP_SGRBG10F, MEDIA_BUS_FMT_SGRBG10_1X10, 2, 120, 0,
	  "10-bit Bayer GRBG (MTK full G)" },
	{ V4L2_PIX_FMT_MTISP_SRGGB10F, MEDIA_BUS_FMT_SRGGB10_1X10, 3, 120, 0,
	  "10-bit Bayer RGGB (MTK full G)" },
};

/* The formats list every code twice, unpacked and packed */
#define MTK_RAW_NUM_CODES		(ARRAY_SIZE(mtk_raw_formats) / 2)

static const struct mtk_raw_format *mtk_raw_find_code(u32 code)
{
	for (unsigned int i = 0; i < MTK_RAW_NUM_CODES; i++)
		if (mtk_raw_formats[i].code == code)
			return &mtk_raw_formats[i];

	return NULL;
}

static const struct mtk_raw_format *mtk_raw_node_formats(const struct mtk_raw_node *node,
							 unsigned int *count)
{
	if (node->id == MTK_RAW_NODE_SCALED) {
		*count = ARRAY_SIZE(mtk_raw_scaled_formats);
		return mtk_raw_scaled_formats;
	}

	*count = ARRAY_SIZE(mtk_raw_formats);
	return mtk_raw_formats;
}

static const struct mtk_raw_format *mtk_raw_find_fourcc(const struct mtk_raw_node *node,
							u32 fourcc)
{
	const struct mtk_raw_format *formats;
	unsigned int count;

	formats = mtk_raw_node_formats(node, &count);
	for (unsigned int i = 0; i < count; i++)
		if (formats[i].fourcc == fourcc)
			return &formats[i];

	return NULL;
}

/* -----------------------------------------------------------------------------
 * Hardware
 */

struct mtk_raw_port {
	u32 dma;
	u16 base;
	u16 fbc;
	/* FIFO size, and the levels at which the port asks for priority */
	u32 con[3];
	u32 drs;
};

static const struct mtk_raw_port mtk_raw_imgo = {
	.dma = RAW_DMA_IMGO,
	.base = RAW_IMGO_BASE,
	.fbc = RAW_FBC_IMGO,
	.con = { 0x80000600, 0x03000300, 0x01800180 },
	.drs = 0x84000400,
};

static const struct mtk_raw_port mtk_raw_rrzo = {
	.dma = RAW_DMA_RRZO,
	.base = RAW_RRZO_BASE,
	.fbc = RAW_FBC_RRZO,
	.con = { 0x80000300, 0x01800180, 0x00c000c0 },
	.drs = 0x82000200,
};

static const struct mtk_raw_port mtk_raw_aao = {
	.dma = RAW_DMA_AAO,
	.base = RAW_AAO_BASE,
	.fbc = RAW_FBC_AAO,
	.con = { 0x80000100, 0x00800060, 0x00400020 },
	.drs = 0x80aa008a,
};

static const struct mtk_raw_port mtk_raw_aaho = {
	.dma = RAW_DMA_AAHO,
	.base = RAW_AAHO_BASE,
	.fbc = RAW_FBC_AAHO,
	.con = { 0x80000080 },
	.drs = 0x80550045,
};

static const struct mtk_raw_port mtk_raw_afo = {
	.dma = RAW_DMA_AFO,
	.base = RAW_AFO_BASE,
	.fbc = RAW_FBC_AFO,
	.con = { 0x80000180, 0x00c00090, 0x00600030 },
	.drs = 0x809000d0,
};

static const struct mtk_raw_port mtk_raw_lceso = {
	.dma = RAW_DMA_LCESO,
	.base = RAW_LCESO_BASE,
	.fbc = RAW_FBC_LCESO,
	.con = { 0x80000040, 0x00200018, 0x00100008 },
	.drs = 0x802a0022,
};

static const struct mtk_raw_port mtk_raw_lcesho = {
	.dma = RAW_DMA_LCESHO,
	.base = RAW_LCESHO_BASE,
	.fbc = RAW_FBC_LCESHO,
	.con = { 0x80000040, 0x00200018, 0x00100008 },
	.drs = 0x802a0022,
};

/* The picture's size after the optional halving */
struct mtk_raw_size {
	u32 width;
	u32 height;
	bool half;
};

static u32 mtk_raw_read(struct mtk_raw *raw, u32 reg)
{
	return readl(raw->base + reg);
}

static void mtk_raw_write(struct mtk_raw *raw, u32 reg, u32 val)
{
	writel(val, raw->base + reg);
}

static void mtk_raw_write_pair(struct mtk_raw *raw, u32 reg, u32 low, u32 high)
{
	mtk_raw_write(raw, reg, FIELD_PREP(RAW_LOW, low) | FIELD_PREP(RAW_HIGH, high));
}

static bool mtk_raw_node_active(const struct mtk_raw *raw, unsigned int id)
{
	return raw->nodes_active & BIT(id);
}

static struct mtk_raw_size mtk_raw_get_size(const struct v4l2_mbus_framefmt *sink)
{
	struct mtk_raw_size size = { .width = sink->width, .height = sink->height };

	size.half = sink->width > MTK_RAW_MAX_WHOLE_WIDTH;
	if (size.half) {
		size.width /= 2;
		size.height /= 2;
	}

	return size;
}

static int mtk_raw_reset(struct mtk_raw *raw)
{
	u32 val;
	int ret;

	mtk_raw_write(raw, RAW_SW_CTL, 0);
	mtk_raw_write(raw, RAW_SW_CTL, RAW_SW_CTL_RESET_TRIGGER);
	ret = readl_poll_timeout(raw->base + RAW_SW_CTL, val,
				 val & RAW_SW_CTL_RESET_DONE, 10, 100000);
	mtk_raw_write(raw, RAW_SW_CTL, RAW_SW_CTL_RESET);
	mtk_raw_write(raw, RAW_SW_CTL, 0);
	if (ret)
		dev_err(raw->dev, "reset timed out\n");

	return ret;
}

static void mtk_raw_setup_port(struct mtk_raw *raw, const struct mtk_raw_port *port,
			       u32 bytes, u32 lines, u32 stride)
{
	mtk_raw_write(raw, port->base + RAW_PORT_XSIZE, bytes - 1);
	mtk_raw_write(raw, port->base + RAW_PORT_YSIZE, lines - 1);
	mtk_raw_write(raw, port->base + RAW_PORT_STRIDE, stride);
	mtk_raw_write(raw, port->base + RAW_PORT_OFFSET, 0);
	mtk_raw_write(raw, port->base + RAW_PORT_CROP, 0);
	mtk_raw_write(raw, port->base + RAW_PORT_CON, port->con[0]);
	mtk_raw_write(raw, port->base + RAW_PORT_CON2, port->con[1]);
	mtk_raw_write(raw, port->base + RAW_PORT_CON3, port->con[2]);
	mtk_raw_write(raw, port->base + RAW_PORT_DRS, port->drs);

	mtk_raw_write(raw, port->fbc, 0);
	mtk_raw_write(raw, port->fbc, RAW_FBC_CTL1_EN | RAW_FBC_CTL1_MODE);
}

static u32 mtk_raw_scaler_step(u32 in, u32 out)
{
	return div_u64((u64)(in - 1) * RAW_RRZ_STEP_ONE, out - 1);
}

/* The filter gets softer the more is scaled away */
static u32 mtk_raw_scaler_table(u32 in, u32 out)
{
	if (in == out)
		return 31;

	return min(39 - 2 * (out * 100 / in) / 5, 30);
}

static void mtk_raw_setup_scaler(struct mtk_raw *raw, const struct mtk_raw_size *size,
				 const struct v4l2_rect *crop)
{
	const struct mtk_raw_node *node = &raw->nodes[MTK_RAW_NODE_SCALED];
	const struct mtk_raw_format *format = mtk_raw_find_fourcc(node, node->pix.pixelformat);
	unsigned int div = size->half ? 2 : 1;
	u32 left = crop->left / div, top = crop->top / div;
	u32 in_w = crop->width / div, in_h = crop->height / div;
	u32 out_w = node->pix.width, out_h = node->pix.height;
	u32 table_h = mtk_raw_scaler_table(in_w, out_w);
	u32 table_v = mtk_raw_scaler_table(in_h, out_h);

	mtk_raw_write_pair(raw, RAW_CRP_R1_X, 0, size->width - 1);
	mtk_raw_write_pair(raw, RAW_CRP_R1_Y, 0, size->height - 1);

	mtk_raw_write(raw, RAW_RRZ_CTL, RAW_RRZ_CTL_DEFAULT |
		      FIELD_PREP(RAW_RRZ_CTL_TABLE_H, table_h) |
		      FIELD_PREP(RAW_RRZ_CTL_TABLE_V, table_v));
	mtk_raw_write_pair(raw, RAW_RRZ_IN, size->width, size->height);
	mtk_raw_write_pair(raw, RAW_RRZ_OUT, out_w, out_h);
	mtk_raw_write(raw, RAW_RRZ_STEP_H, mtk_raw_scaler_step(in_w, out_w));
	mtk_raw_write(raw, RAW_RRZ_STEP_V, mtk_raw_scaler_step(in_h, out_h));
	mtk_raw_write(raw, RAW_RRZ_START_H, left);
	mtk_raw_write(raw, RAW_RRZ_START_H_SUB, 0);
	mtk_raw_write(raw, RAW_RRZ_START_V, top);
	mtk_raw_write(raw, RAW_RRZ_START_V_SUB, 0);
	/* Green has a second set of filters, but not for 1:1 */
	table_h += table_h == 31 ? 0 : 32;
	table_v += table_v == 31 ? 0 : 32;
	mtk_raw_write(raw, RAW_RRZ_TABLE_G, table_v << 8 | table_h);

	mtk_raw_write(raw, RAW_MRG_R7_CTL, RAW_MRG_R7_CTL_DEFAULT);
	mtk_raw_write_pair(raw, RAW_MRG_R7_CROP, 0, out_w - 1);
	mtk_raw_write(raw, RAW_MRG_R7_LINES, out_h);

	/* The unit hangs without this rounding */
	mtk_raw_setup_port(raw, &mtk_raw_rrzo,
			   ALIGN(DIV_ROUND_UP(out_w * format->bits, 64), 4),
			   out_h, node->pix.bytesperline);
}

/* The statistics that are not settable, with all gains at 1.0 and no limits */
static const struct {
	u16 reg;
	u32 val;
} mtk_raw_aa_defaults[] = {
	{ 0x0a14, 0x02000200 }, { 0x0a18, 0x00000200 }, { 0x0a1c, 0x00000fff },
	{ 0x0a20, 0x0000ffff }, { 0x0a24, 0x0000ffff }, { 0x0a28, 0x0000ffff },
	{ 0x0acc, 0x00000200 }, { 0x0ad4, 0x00000200 }, { 0x0adc, 0x00090200 },
	{ 0x0ae4, 0x02000200 }, { 0x0ae8, 0x00000200 }, { 0x0aec, 0x0fff0fff },
	{ 0x0af0, 0x00000fff }, { 0x0af4, 0x00000200 }, { 0x0afc, 0x00000200 },
	{ 0x0b04, 0x00090200 }, { 0x0b0c, 0x00003f3f }, { 0x0b80, 0x00000007 },
	{ 0x0b90, 0x00000001 }, { 0x0b94, 0x00000001 }, { 0x0b98, 0x00040000 },
	/* What each histogram counts */
	{ RAW_AA_HIST_KIND(0), 0x21034444 }, { RAW_AA_HIST_KIND(0) + 4, 0x4444 },
	{ RAW_AA_HIST_KIND(1), 0x21031111 }, { RAW_AA_HIST_KIND(1) + 4, 0x4411 },
};

/* The focus statistics that are not settable */
static const struct {
	u16 reg;
	u32 val;
} mtk_raw_af_defaults[] = {
	{ RAW_AF_CON, 0x00301731 }, { RAW_AF_CON2, 0x00001f80 },
	{ RAW_AF_FILTER(0), 0x242b240f }, { RAW_AF_FILTER(1), 0x00020a16 },
	{ RAW_AF_FILTER(2), 0x00000000 },
	{ RAW_AF_FILTER(4), 0x22251d0a }, { RAW_AF_FILTER(5), 0xf4fb0817 },
	{ RAW_AF_FILTER(6), 0xfefaf6f3 },
	{ RAW_AF_FILTER(8), 0x18150d04 }, { RAW_AF_FILTER(9), 0x16171b1b },
	{ RAW_AF_FILTER(10), 0x04080910 },
	{ RAW_AF_FILTER(12), 0xd5dceaf6 }, { RAW_AF_FILTER(13), 0x240ff1dc },
	{ RAW_AF_FILTER(14), 0x0a16242b },
	{ RAW_AF_FILTER(20), 0x22251d0a }, { RAW_AF_FILTER(21), 0xf4fb0817 },
	{ RAW_AF_FILTER(22), 0xfefaf6f3 }, { RAW_AF_FILTER(24), 0x0101ffff },
	{ RAW_AF_FILTER(25), 0x00000000 }, { RAW_AF_FILTER(26), 0x00000000 },
	{ RAW_AF_THRESHOLD(0), 0x00040004 }, { RAW_AF_THRESHOLD(1), 0x00030005 },
	{ RAW_AF_THRESHOLD(3), 0x00f000f0 }, { RAW_AF_THRESHOLD(4), 0x000000f0 },
	{ RAW_AF_GAMMA(0, 0), 0x00000200 }, { RAW_AF_GAMMA(0, 1), 0x80604020 },
	{ RAW_AF_GAMMA(0, 2), 0xffe0c0a0 },
	{ RAW_AF_GAMMA(1, 0), 0x00000200 }, { RAW_AF_GAMMA(1, 1), 0x80604020 },
	{ RAW_AF_GAMMA(1, 2), 0xffe0c0a0 },
};

#define MTK_RAW_FOCUS_WINDOW_SIZE	16

static void mtk_raw_setup_focus(struct mtk_raw *raw, const struct mtk_raw_size *size)
{
	u32 left = (size->width - MT6833_RAW_FOCUS_WINDOWS_H * MTK_RAW_FOCUS_WINDOW_SIZE) / 2;
	u32 top = (size->height - MT6833_RAW_FOCUS_WINDOWS_V * MTK_RAW_FOCUS_WINDOW_SIZE) / 2;

	for (unsigned int i = 0; i < ARRAY_SIZE(mtk_raw_af_defaults); i++)
		mtk_raw_write(raw, mtk_raw_af_defaults[i].reg, mtk_raw_af_defaults[i].val);

	mtk_raw_write(raw, RAW_AF_WIDTH, size->width);
	mtk_raw_write_pair(raw, RAW_AF_WINDOW_START, ALIGN_DOWN(left, 2),
			   ALIGN_DOWN(top, 2));
	mtk_raw_write_pair(raw, RAW_AF_WINDOW_SIZE, MTK_RAW_FOCUS_WINDOW_SIZE,
			   MTK_RAW_FOCUS_WINDOW_SIZE);
	mtk_raw_write_pair(raw, RAW_AF_WINDOW_PITCH, MTK_RAW_FOCUS_WINDOW_SIZE,
			   MTK_RAW_FOCUS_WINDOW_SIZE);
	mtk_raw_write_pair(raw, RAW_AF_WINDOW_NUM, MT6833_RAW_FOCUS_WINDOWS_H,
			   MT6833_RAW_FOCUS_WINDOWS_V);

	mtk_raw_setup_port(raw, &mtk_raw_afo,
			   sizeof(struct mt6833_raw_focus_window) * MT6833_RAW_FOCUS_WINDOWS_H,
			   MT6833_RAW_FOCUS_WINDOWS_V,
			   sizeof(struct mt6833_raw_focus_window) * MT6833_RAW_FOCUS_WINDOWS_H);
}

#define MTK_RAW_NUM_HIST_WINDOWS	6
#define MTK_RAW_WINDOW_COUNT_ONE	BIT(24)

static void mtk_raw_setup_stats(struct mtk_raw *raw, const struct mtk_raw_size *size)
{
	u32 win_w = ALIGN_DOWN(size->width / MT6833_RAW_WINDOWS_H, 4);
	u32 win_h = ALIGN_DOWN(size->height / MT6833_RAW_WINDOWS_V, 2);
	u32 left = ALIGN_DOWN((size->width - win_w * MT6833_RAW_WINDOWS_H) / 2, 2);
	u32 top = ALIGN_DOWN((size->height - win_h * MT6833_RAW_WINDOWS_V) / 2, 2);
	u32 count = win_w * win_h / 4;
	/* Histogram windows count in blocks of 4x2 pixels */
	u32 blocks_h = size->width / 4, blocks_v = size->height / 2;

	for (unsigned int i = 0; i < ARRAY_SIZE(mtk_raw_aa_defaults); i++)
		mtk_raw_write(raw, mtk_raw_aa_defaults[i].reg, mtk_raw_aa_defaults[i].val);

	mtk_raw_write_pair(raw, RAW_AA_WINDOW_START, left, top);
	mtk_raw_write_pair(raw, RAW_AA_WINDOW_SIZE, win_w, win_h);
	mtk_raw_write_pair(raw, RAW_AA_WINDOW_PITCH, win_w, win_h);
	mtk_raw_write_pair(raw, RAW_AA_WINDOW_NUM, MT6833_RAW_WINDOWS_H,
			   MT6833_RAW_WINDOWS_V);
	mtk_raw_write(raw, RAW_AA_WINDOW_COUNT_R, MTK_RAW_WINDOW_COUNT_ONE / count);
	mtk_raw_write(raw, RAW_AA_WINDOW_COUNT_G, MTK_RAW_WINDOW_COUNT_ONE / (2 * count));
	mtk_raw_write(raw, RAW_AA_WINDOW_COUNT_B, MTK_RAW_WINDOW_COUNT_ONE / count);
	mtk_raw_write(raw, RAW_AA_WINDOW_EN, 1);

	mtk_raw_write(raw, RAW_AA_HIST_BINNING, RAW_AA_HIST_BINNING_DEFAULT);
	mtk_raw_write_pair(raw, RAW_AA_HIST_SIZE, blocks_h - 1, blocks_v - 1);
	/* All histograms cover the whole picture, the last one its center */
	for (unsigned int i = 0; i < MTK_RAW_NUM_HIST_WINDOWS; i++) {
		bool center = i == MTK_RAW_NUM_HIST_WINDOWS - 1;
		u32 x0 = center ? blocks_h / 4 : 0, y0 = center ? blocks_v / 4 : 0;

		for (unsigned int set = 0; set < 2; set++) {
			mtk_raw_write_pair(raw, RAW_AA_HIST_WINDOW(set, 2 * i), y0,
					   blocks_v - y0 - 1);
			mtk_raw_write_pair(raw, RAW_AA_HIST_WINDOW(set, 2 * i + 1), x0,
					   blocks_h - x0 - 1);
		}
	}

	mtk_raw_write_pair(raw, RAW_CRP_R6_X, 0, size->width - 1);
	mtk_raw_write_pair(raw, RAW_CRP_R6_Y, 0, size->height - 1);

	mtk_raw_setup_port(raw, &mtk_raw_aao,
			   sizeof(struct mt6833_raw_window) * MT6833_RAW_WINDOWS_H,
			   MT6833_RAW_WINDOWS_V,
			   sizeof(struct mt6833_raw_window) * MT6833_RAW_WINDOWS_H);
	mtk_raw_setup_port(raw, &mtk_raw_aaho, MT6833_RAW_HISTOGRAMS_SIZE, 1,
			   MT6833_RAW_HISTOGRAMS_SIZE);
}

/* Removes single pixels that stand out. The fields are not understood. */
static const u32 mtk_raw_bpc[] = {
	0xc0000000, 0x005c01f4, 0x03c60588, 0x053b0600, 0x051a0e94, 0x93000000,
	0x00b40324, 0x02f00658, 0x0720e600, 0x530a2400, 0x01414640, 0x24800000,
	0x06402800, 0x80000000, 0x00000000, 0x20040090, 0x00000000, 0x08400000,
	0x20000000, 0x02860007, 0x78000000, 0x05000000, 0x01ffe000, 0x01fffffe,
	0x01fffffe, 0x01ffe000, 0x01fffffe, 0x01fffffe, 0x01ffe000, 0x01fffffe,
	0x01fffffe, 0x01ffe000, 0x01fffffe, 0x01fffffe, 0x00000078, 0x40040000,
	0x40040000, 0x50000000, 0xf8000000, 0x05000000, 0x00000000, 0x00000000,
	0x00000000, 0x00000000, 0x00000000, 0xfffc0000, 0xfffc0000, 0xfffc0000,
	0xfffc0000, 0xf0800000,
};

static void mtk_raw_setup_lsc(struct mtk_raw *raw, const struct mtk_raw_size *size)
{
	/* The table is laid over pairs of pixels, the last cell takes the rest */
	u32 width = size->width / 2, height = size->height / 2;
	u32 cell_w = width / MT6833_RAW_LSC_CELLS, cell_h = height / MT6833_RAW_LSC_CELLS;
	u32 row = sizeof(struct mt6833_raw_lsc_color) * 4 * MT6833_RAW_LSC_CELLS;
	u32 num = FIELD_PREP(RAW_LSC_CELLS_NUM, 2 * (MT6833_RAW_LSC_CELLS - 1));

	mtk_raw_write(raw, RAW_LSC_CTL, RAW_LSC_CTL_DEFAULT);
	mtk_raw_write(raw, RAW_LSC_CELLS_H, num | FIELD_PREP(RAW_LSC_CELLS_SIZE, cell_w));
	mtk_raw_write(raw, RAW_LSC_CELLS_V, num | FIELD_PREP(RAW_LSC_CELLS_SIZE, cell_h));
	mtk_raw_write_pair(raw, RAW_LSC_LAST_CELL,
			   height - (MT6833_RAW_LSC_CELLS - 1) * cell_h,
			   width - (MT6833_RAW_LSC_CELLS - 1) * cell_w);
	mtk_raw_write(raw, RAW_LSC_RATIO(0), RAW_LSC_RATIO_FULL);
	mtk_raw_write(raw, RAW_LSC_RATIO(1), RAW_LSC_RATIO_FULL);

	mtk_raw_write(raw, RAW_LSCI_BASE + RAW_PORT_OFFSET, 0);
	mtk_raw_write(raw, RAW_LSCI_BASE + RAW_PORT_XSIZE, row - 1);
	mtk_raw_write(raw, RAW_LSCI_BASE + RAW_PORT_YSIZE, MT6833_RAW_LSC_CELLS - 1);
	mtk_raw_write(raw, RAW_LSCI_BASE + RAW_PORT_STRIDE, row);
	mtk_raw_write(raw, RAW_LSCI_BASE + RAW_PORT_CON, 0x80000080);
	mtk_raw_write(raw, RAW_LSCI_BASE + RAW_PORT_CON2, 0x00400030);
	mtk_raw_write(raw, RAW_LSCI_BASE + RAW_PORT_CON3, 0x00200010);
}

static void mtk_raw_apply_tone_map(struct mtk_raw *raw, const s16 coef[3][3])
{
	u32 val[9];

	for (unsigned int i = 0; i < ARRAY_SIZE(val); i++)
		val[i] = coef[i / 3][i % 3];

	/* The halves are the other way round than in the DIP's matrix */
	for (unsigned int i = 0; i < 5; i++)
		mtk_raw_write(raw, RAW_LCES_CCM(i),
			      FIELD_PREP(RAW_LCES_CCM_HIGH, val[2 * i] & RAW_LCES_CCM_LOW) |
			      FIELD_PREP(RAW_LCES_CCM_LOW, i < 4 ?
					 val[2 * i + 1] & RAW_LCES_CCM_LOW :
					 RAW_LCES_CCM_BITS));
}

static u32 mtk_raw_tone_map_step(u32 in, u32 out)
{
	return ((out - 1) << RAW_LCES_STEP_BITS) / in;
}

static void mtk_raw_setup_tone_map(struct mtk_raw *raw, const struct mtk_raw_size *size,
				   const struct v4l2_mbus_framefmt *sink)
{
	static const s16 identity[3][3] = { { 512, 0, 0 }, { 0, 512, 0 }, { 0, 0, 512 } };
	u32 width = min(ALIGN_DOWN(sink->width / RAW_LCES_SCALE, 2), MT6833_TONE_MAP_WIDTH);
	u32 height = min(ALIGN_DOWN(sink->height / RAW_LCES_SCALE, 2), MT6833_TONE_MAP_HEIGHT);
	u32 stride = MT6833_TONE_MAP_WIDTH * sizeof(u16);
	u32 histograms = sizeof_field(struct mt6833_tone_map, histograms);

	mtk_raw_write_pair(raw, RAW_LCES_IN, size->height, size->width);
	mtk_raw_write_pair(raw, RAW_LCES_OUT, height, width);
	mtk_raw_write(raw, RAW_LCES_EN, 1);
	mtk_raw_write(raw, RAW_LCES_STEP_H, mtk_raw_tone_map_step(size->width, width));
	mtk_raw_write(raw, RAW_LCES_STEP_V, mtk_raw_tone_map_step(size->height, height));
	mtk_raw_write(raw, RAW_LCES_WB(0), RAW_LCES_WB_ONE);
	mtk_raw_write_pair(raw, RAW_LCES_WB(1), RAW_LCES_WB_ONE, RAW_LCES_WB_ONE);
	mtk_raw_write(raw, RAW_LCES_DETAIL, RAW_LCES_DETAIL_DEFAULT);
	mtk_raw_write(raw, RAW_LCES_BLEND, RAW_LCES_BLEND_DEFAULT);
	mtk_raw_write(raw, RAW_LCES_CTL, RAW_LCES_CTL_DEFAULT | (size->half ? 1 : 0));
	mtk_raw_apply_tone_map(raw, identity);

	mtk_raw_setup_port(raw, &mtk_raw_lceso, width * sizeof(u16), height, stride);
	mtk_raw_setup_port(raw, &mtk_raw_lcesho, histograms, 1, histograms);
}

static void mtk_raw_setup(struct mtk_raw *raw, struct v4l2_subdev_state *state)
{
	const struct v4l2_mbus_framefmt *sink =
		v4l2_subdev_state_get_format(state, MTK_RAW_PAD_SINK);
	const struct mtk_raw_format *input = mtk_raw_find_code(sink->code);
	const struct mtk_raw_node *node = &raw->nodes[MTK_RAW_NODE_RAW];
	const struct mtk_raw_format *format = mtk_raw_find_fourcc(node, node->pix.pixelformat);
	/* Only the scaler and the statistics need halving */
	struct mtk_raw_size size = raw->nodes_active & MTK_RAW_NODES_PROCESSED ?
				   mtk_raw_get_size(sink) :
				   (struct mtk_raw_size) { sink->width, sink->height };
	u32 last_x = FIELD_PREP(RAW_RANGE_END, sink->width - 1);
	u32 last_y = FIELD_PREP(RAW_RANGE_END, sink->height - 1);
	/* Halving starts with the columns, in front of these blocks */
	u32 last_half_x = FIELD_PREP(RAW_RANGE_END, size.width - 1);
	u32 en2 = RAW_EN2_RESERVED, dma = 0;

	mtk_raw_write(raw, RAW_INT_EN, 0);
	mtk_raw_write(raw, RAW_CQ_EN, 0);
	mtk_raw_write(raw, RAW_DMA_FRAME_HEADER_EN, 0);

	mtk_raw_write(raw, RAW_TG_SEN_MODE,
		      RAW_TG_SEN_MODE_TIMESTAMP | RAW_TG_SEN_MODE_FOUR_PIXEL);
	mtk_raw_write(raw, RAW_TG_GRAB_PXL, FIELD_PREP(RAW_HIGH, sink->width));
	mtk_raw_write(raw, RAW_TG_GRAB_LIN, FIELD_PREP(RAW_HIGH, sink->height));

	mtk_raw_write(raw, RAW_SEP_CTL, RAW_SEP_CTL_DEFAULT);
	mtk_raw_write(raw, RAW_SEP_CROP, last_x);
	mtk_raw_write(raw, RAW_SEP_LINES, sink->height);
	mtk_raw_write(raw, RAW_MRG_R3_CTL, RAW_MRG_R3_CTL_DEFAULT);
	mtk_raw_write(raw, RAW_MRG_R3_CROP, last_x);
	mtk_raw_write(raw, RAW_MRG_R3_LINES, sink->height);
	mtk_raw_write(raw, RAW_CRP_R3_X, last_half_x);
	mtk_raw_write(raw, RAW_CRP_R3_Y, last_y);
	mtk_raw_write(raw, RAW_CRP_R5_X, last_half_x);
	mtk_raw_write(raw, RAW_CRP_R5_Y, last_y);
	mtk_raw_write(raw, RAW_BIN_CTL, RAW_BIN_CTL_DEFAULT);
	mtk_raw_write(raw, RAW_SEP_R2_CTL, RAW_SEP_R2_CTL_DEFAULT);
	mtk_raw_write(raw, RAW_SEP_R2_CROP, last_half_x);
	mtk_raw_write(raw, RAW_SEP_R2_LINES, size.height);
	mtk_raw_write(raw, RAW_MRG_R5_CTL, RAW_MRG_R5_CTL_DEFAULT);
	mtk_raw_write(raw, RAW_MRG_R5_CROP, last_half_x);
	mtk_raw_write(raw, RAW_MRG_R5_LINES, size.height);
	mtk_raw_write(raw, RAW_MRG_R5_CTL2, RAW_MRG_R5_CTL2_DEFAULT);

	raw->en = RAW_EN_TG | RAW_EN_SEP | RAW_EN_CRP_R3 | RAW_EN_TOP;
	if (mtk_raw_node_active(raw, MTK_RAW_NODE_RAW)) {
		mtk_raw_setup_port(raw, &mtk_raw_imgo, sink->width * format->bits / 64,
				   sink->height, node->pix.bytesperline);
		dma |= mtk_raw_imgo.dma;
	}
	if (mtk_raw_node_active(raw, MTK_RAW_NODE_SCALED)) {
		mtk_raw_setup_scaler(raw, &size,
				     v4l2_subdev_state_get_crop(state, MTK_RAW_PAD_SINK));
		raw->en |= RAW_EN_MRG_R7 | RAW_EN_FG;
		en2 |= RAW_EN2_RRZ | RAW_EN2_RLB | RAW_EN2_CRP_R1;
		dma |= mtk_raw_rrzo.dma;
	}
	if (mtk_raw_node_active(raw, MTK_RAW_NODE_STATS)) {
		mtk_raw_setup_stats(raw, &size);
		mtk_raw_setup_focus(raw, &size);
		raw->en |= RAW_EN_AA;
		en2 |= RAW_EN2_QBN_R1 | RAW_EN2_CRP_R6 | RAW_EN2_AF;
		dma |= mtk_raw_aao.dma | mtk_raw_aaho.dma | mtk_raw_afo.dma;
	}
	if (mtk_raw_node_active(raw, MTK_RAW_NODE_TONE_MAP)) {
		mtk_raw_setup_tone_map(raw, &size, sink);
		raw->en |= RAW_EN_LCES;
		dma |= mtk_raw_lceso.dma | mtk_raw_lcesho.dma;
	}
	if (raw->nodes_active & MTK_RAW_NODES_PROCESSED) {
		raw->en |= RAW_EN_BPC | RAW_EN_SEP_R2 | RAW_EN_MRG_R5;
		en2 |= RAW_EN2_CRP_R5 | RAW_EN2_MRG_R5 | (size.half ? RAW_EN2_BIN : 0);
	}
	mtk_raw_setup_lsc(raw, &size);
	for (unsigned int i = 0; i < ARRAY_SIZE(mtk_raw_bpc); i++)
		mtk_raw_write(raw, RAW_BPC_BASE + 4 * i, mtk_raw_bpc[i]);

	mtk_raw_write(raw, RAW_EN, raw->en);
	mtk_raw_write(raw, RAW_EN2, en2);
	mtk_raw_write(raw, RAW_EN3, RAW_EN3_MRG_R3);
	mtk_raw_write(raw, RAW_SEL, RAW_SEL_DEFAULT |
		      FIELD_PREP(RAW_SEL_FRONT, RAW_SEL_FRONT_SEP) |
		      FIELD_PREP(RAW_SEL_CRP_R3, RAW_SEL_CRP_R3_MRG_R3));
	mtk_raw_write(raw, RAW_SEL2, RAW_SEL2_DEFAULT);
	mtk_raw_write(raw, RAW_FMT_SEL,
		      FIELD_PREP(RAW_FMT_SEL_PIXEL_ID, input->pixel_id) |
		      FIELD_PREP(RAW_FMT_SEL_IMGO, format->hw_format) |
		      FIELD_PREP(RAW_FMT_SEL_TG, RAW_FMT_SEL_TG_RAW10) |
		      FIELD_PREP(RAW_FMT_SEL_TG_PIXEL_MODE, 2) |
		      (size.half ? RAW_FMT_SEL_BIN : 0));
	mtk_raw_write(raw, RAW_FMT2_SEL, RAW_FMT2_SEL_DEFAULT);
	mtk_raw_write(raw, RAW_MISC, RAW_MISC_ONE_UNIT);
	mtk_raw_write(raw, RAW_DONE_SEL2, RAW_DONE_SEL2_DEFAULT);

	for (unsigned int i = 0; i < 3; i++)
		mtk_raw_write(raw, RAW_DB_EN(i), ~0);
	for (unsigned int i = 0; i < 2; i++)
		mtk_raw_write(raw, RAW_DCM_DIS(i), ~0);
	mtk_raw_write(raw, RAW_DCM_DIS_RAW, 1);

	mtk_raw_write(raw, RAW_DMA2_EN, 0);
	mtk_raw_write(raw, RAW_FBC_EN, dma);
}

static void mtk_raw_apply_blc(struct mtk_raw *raw, const struct mt6833_raw_params_blc *blc)
{
	const u16 level[] = { blc->r, blc->gr, blc->gb, blc->b };
	u32 gain[ARRAY_SIZE(level)];

	for (unsigned int i = 0; i < ARRAY_SIZE(level); i++) {
		mtk_raw_write(raw, RAW_OBC_OFFSET(i), -(s32)level[i] & RAW_OBC_OFFSET_MASK);
		gain[i] = DIV_ROUND_CLOSEST(RAW_OBC_GAIN_ONE * 4095, 4095 - level[i]);
	}
	mtk_raw_write(raw, RAW_OBC_DBS, 0x110);
	mtk_raw_write(raw, RAW_OBC_GRAY_BLEND(0), 0x64);
	mtk_raw_write(raw, RAW_OBC_GRAY_BLEND(1), 0x2ab10d00);
	/* White balance has a block of its own */
	mtk_raw_write_pair(raw, RAW_OBC_WB_RB, RAW_OBC_WB_ONE, RAW_OBC_WB_ONE);
	mtk_raw_write(raw, RAW_OBC_WB_G, RAW_OBC_WB_ONE);
	mtk_raw_write_pair(raw, RAW_OBC_WB_INV_RB, RAW_OBC_WB_ONE, RAW_OBC_WB_ONE);
	mtk_raw_write(raw, RAW_OBC_WB_INV_G, RAW_OBC_WB_ONE);
	mtk_raw_write_pair(raw, RAW_OBC_GAIN_RB, gain[0], gain[3]);
	mtk_raw_write_pair(raw, RAW_OBC_GAIN_G, gain[1], gain[2]);
}

static void mtk_raw_apply_lsc(struct mtk_raw *raw, const struct mt6833_raw_params_lsc *lsc)
{
	memcpy(raw->lsc_table[raw->lsc_next], lsc->cells, sizeof(lsc->cells));
	mtk_raw_write(raw, RAW_LSCI_BASE + RAW_PORT_ADDR,
		      lower_32_bits(raw->lsc_addr[raw->lsc_next]));
	raw->lsc_next ^= 1;
}

/* Blocks take effect at the next frame start. Call with irq_lock held. */
static void mtk_raw_apply_params(struct mtk_raw *raw, const struct v4l2_isp_buffer *params)
{
	static const u32 enable[] = {
		[MT6833_RAW_PARAMS_BLC] = RAW_EN_OBC,
		[MT6833_RAW_PARAMS_DGN] = RAW_EN_DGN,
		[MT6833_RAW_PARAMS_LSC] = RAW_EN_LSC,
		[MT6833_RAW_PARAMS_WB] = RAW_EN_WB,
		/* On with its node */
		[MT6833_RAW_PARAMS_TONE_MAP] = 0,
	};
	unsigned int offset = 0;

	while (offset < params->data_size) {
		const struct v4l2_isp_block_header *header =
			(const void *)&params->data[offset];
		const struct mt6833_raw_params_dgn *dgn = (const void *)header;
		const struct mt6833_raw_params_wb *wb = (const void *)header;
		const struct mt6833_raw_params_tone_map *tone_map = (const void *)header;

		offset += header->size;
		if (header->flags & V4L2_ISP_PARAMS_FL_BLOCK_DISABLE) {
			raw->en &= ~enable[header->type];
			continue;
		}
		if (header->flags & V4L2_ISP_PARAMS_FL_BLOCK_ENABLE)
			raw->en |= enable[header->type];

		switch (header->type) {
		case MT6833_RAW_PARAMS_BLC:
			mtk_raw_apply_blc(raw, (const void *)header);
			break;
		case MT6833_RAW_PARAMS_DGN:
			for (unsigned int i = 0; i < 4; i++)
				mtk_raw_write(raw, RAW_DGN_GAIN(i), dgn->gain);
			break;
		case MT6833_RAW_PARAMS_LSC:
			mtk_raw_apply_lsc(raw, (const void *)header);
			break;
		case MT6833_RAW_PARAMS_WB:
			mtk_raw_write_pair(raw, RAW_WB_GAIN(0), wb->b, wb->gb);
			mtk_raw_write_pair(raw, RAW_WB_GAIN(1), wb->gr, wb->r);
			break;
		case MT6833_RAW_PARAMS_TONE_MAP:
			mtk_raw_apply_tone_map(raw, tone_map->coef);
			break;
		}
	}

	mtk_raw_write(raw, RAW_DMA2_EN, raw->en & RAW_EN_LSC ? RAW_DMA2_LSCI : 0);
	mtk_raw_write(raw, RAW_EN, raw->en);
}

static struct mtk_raw_buffer *mtk_raw_take_buffer(struct mtk_raw_node *node)
{
	struct mtk_raw_buffer *buf;

	buf = list_first_entry_or_null(&node->buffers, struct mtk_raw_buffer, list);
	if (buf)
		list_del(&buf->list);

	return buf;
}

/*
 * Takes back what the stopped hardware did not finish. Nodes that still stream
 * keep their buffers for the next start.
 */
static void mtk_raw_reclaim_buffers(struct mtk_raw *raw)
{
	guard(spinlock_irq)(&raw->irq_lock);

	raw->nodes_active = 0;
	for (unsigned int i = 0; i < MTK_RAW_NUM_NODES; i++) {
		struct mtk_raw_node *node = &raw->nodes[i];

		if (node->next)
			list_add(&node->next->list, &node->buffers);
		if (node->active)
			list_add(&node->active->list, &node->buffers);
		node->next = NULL;
		node->active = NULL;
	}
}

static void mtk_raw_finish_buffer(struct mtk_raw_buffer *buf, u32 sequence, u64 timestamp,
				  enum vb2_buffer_state state)
{
	buf->vb.sequence = sequence;
	buf->vb.field = V4L2_FIELD_NONE;
	buf->vb.vb2_buf.timestamp = timestamp;
	vb2_buffer_done(&buf->vb.vb2_buf, state);
}

/* The settings for @sequence. Call with irq_lock held. */
static void mtk_raw_next_params(struct mtk_raw *raw, u32 sequence)
{
	struct mtk_raw_buffer *buf;

	buf = mtk_raw_take_buffer(&raw->nodes[MTK_RAW_NODE_PARAMS]);
	if (!buf)
		return;

	mtk_raw_apply_params(raw, buf->params);
	mtk_raw_finish_buffer(buf, sequence, ktime_get_ns(), VB2_BUF_STATE_DONE);
}

/*
 * Tops up the buffer counters for this frame and the next. Each finished frame
 * takes one from every counter, even if the output was off, and no frame
 * finishes while a counter is at zero.
 */
static void mtk_raw_fill_counters(struct mtk_raw *raw, u32 dma)
{
	static const struct mtk_raw_port *const ports[] = {
		&mtk_raw_imgo, &mtk_raw_rrzo, &mtk_raw_aao, &mtk_raw_aaho,
		&mtk_raw_afo, &mtk_raw_lceso, &mtk_raw_lcesho,
	};
	u32 low = 0;

	for (unsigned int i = 0; i < ARRAY_SIZE(ports); i++) {
		u32 ctl2;

		if (!(dma & ports[i]->dma))
			continue;
		ctl2 = mtk_raw_read(raw, ports[i]->fbc + RAW_FBC_CTL2);
		if (FIELD_GET(RAW_FBC_CTL2_BUFFERS, ctl2) < 2)
			low |= ports[i]->dma;
	}

	if (low)
		mtk_raw_write(raw, RAW_FBC_INC, low);
}

/* Gives the hardware the buffers for the next frame. Call with irq_lock held. */
static void mtk_raw_queue_next(struct mtk_raw *raw)
{
	u32 enable = 0, active = 0;

	for (unsigned int i = 0; i < MTK_RAW_NODE_PARAMS; i++) {
		struct mtk_raw_node *node = &raw->nodes[i];
		u32 addr, dma = 0;

		if (!mtk_raw_node_active(raw, i))
			continue;
		node->next = mtk_raw_take_buffer(node);
		addr = node->next ? lower_32_bits(node->next->addr) : 0;

		switch (i) {
		case MTK_RAW_NODE_RAW:
			mtk_raw_write(raw, RAW_IMGO_BASE + RAW_PORT_ADDR, addr);
			dma = mtk_raw_imgo.dma;
			break;
		case MTK_RAW_NODE_SCALED:
			mtk_raw_write(raw, RAW_RRZO_BASE + RAW_PORT_ADDR, addr);
			dma = mtk_raw_rrzo.dma;
			break;
		case MTK_RAW_NODE_STATS:
			mtk_raw_write(raw, RAW_AAO_BASE + RAW_PORT_ADDR, addr);
			mtk_raw_write(raw, RAW_AAHO_BASE + RAW_PORT_ADDR,
				      addr + offsetof(struct mt6833_raw_stats, histograms));
			mtk_raw_write(raw, RAW_AFO_BASE + RAW_PORT_ADDR,
				      addr + offsetof(struct mt6833_raw_stats, focus));
			dma = mtk_raw_aao.dma | mtk_raw_aaho.dma | mtk_raw_afo.dma;
			break;
		case MTK_RAW_NODE_TONE_MAP:
			mtk_raw_write(raw, RAW_LCESO_BASE + RAW_PORT_ADDR, addr);
			mtk_raw_write(raw, RAW_LCESHO_BASE + RAW_PORT_ADDR,
				      addr + offsetof(struct mt6833_tone_map, histograms));
			dma = mtk_raw_lceso.dma | mtk_raw_lcesho.dma;
			break;
		}
		active |= dma;
		if (node->next)
			enable |= dma;
	}

	mtk_raw_fill_counters(raw, active);
	mtk_raw_write(raw, RAW_DMA_EN, enable);
}

static void mtk_raw_frame_done(struct mtk_raw *raw, enum vb2_buffer_state state)
{
	u64 now = ktime_get_ns();

	for (unsigned int i = 0; i < MTK_RAW_NODE_PARAMS; i++) {
		struct mtk_raw_node *node = &raw->nodes[i];

		if (node->active)
			mtk_raw_finish_buffer(node->active, raw->sequence, now, state);
		node->active = NULL;
	}
	raw->sequence++;
	raw->in_frame = false;
}

static void mtk_raw_frame_start(struct mtk_raw *raw)
{
	struct v4l2_event event = {
		.type = V4L2_EVENT_FRAME_SYNC,
	};

	/*
	 * After a late interrupt, a frame can start without buffers and never
	 * finish. Move on, or driver and hardware stay a frame apart.
	 */
	if (raw->in_frame) {
		dev_warn_ratelimited(raw->dev, "frame %u did not finish\n", raw->sequence);
		mtk_raw_frame_done(raw, VB2_BUF_STATE_ERROR);
	}
	raw->in_frame = true;

	event.u.frame_sync.frame_sequence = raw->sequence;
	v4l2_event_queue(raw->sd.devnode, &event);

	for (unsigned int i = 0; i < MTK_RAW_NODE_PARAMS; i++) {
		struct mtk_raw_node *node = &raw->nodes[i];

		node->active = node->next;
		node->next = NULL;
	}
	mtk_raw_next_params(raw, raw->sequence + 1);
	mtk_raw_queue_next(raw);
}

static irqreturn_t mtk_raw_irq(int irq, void *data)
{
	struct mtk_raw *raw = data;
	u32 status;

	/* Reading clears it */
	status = mtk_raw_read(raw, RAW_INT_STATUS);
	if (!status)
		return IRQ_NONE;

	if (status & (RAW_INT_TG_ERR | RAW_INT_TG_GRAB_ERR | RAW_INT_DMA_ERR))
		dev_err_ratelimited(raw->dev,
				    "error: status %#x, received %#x, state %#x, dma %#x\n",
				    status, mtk_raw_read(raw, RAW_TG_RECEIVED),
				    mtk_raw_read(raw, RAW_TG_STATE),
				    mtk_raw_read(raw, RAW_DMA_ERR_IMGO));

	guard(spinlock)(&raw->irq_lock);

	/* Both at once: the last frame's end and a new start, or all of a frame */
	if (status & RAW_INT_FRAME_DONE && raw->in_frame) {
		mtk_raw_frame_done(raw, VB2_BUF_STATE_DONE);
		status &= ~RAW_INT_FRAME_DONE;
	}
	if (status & RAW_INT_SOF)
		mtk_raw_frame_start(raw);
	if (status & RAW_INT_FRAME_DONE && raw->in_frame)
		mtk_raw_frame_done(raw, VB2_BUF_STATE_DONE);

	return IRQ_HANDLED;
}

/* -----------------------------------------------------------------------------
 * Subdevice
 */

static int mtk_raw_enable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct mtk_raw *raw = container_of_const(sd, struct mtk_raw, sd);
	struct v4l2_subdev *source;
	struct media_pad *remote;
	int ret;

	remote = media_pad_remote_pad_first(&raw->pads[MTK_RAW_PAD_SINK]);
	if (!remote)
		return -ENOLINK;
	source = media_entity_to_v4l2_subdev(remote->entity);

	ret = mtk_raw_reset(raw);
	if (ret)
		return ret;

	mtk_raw_setup(raw, state);
	scoped_guard(spinlock_irq, &raw->irq_lock) {
		raw->sequence = 0;
		raw->in_frame = false;
		mtk_raw_next_params(raw, 0);
		mtk_raw_queue_next(raw);
	}

	mtk_raw_write(raw, RAW_INT_EN, MTK_RAW_INT_MASK);
	mtk_raw_write(raw, RAW_TG_SEN_MODE,
		      mtk_raw_read(raw, RAW_TG_SEN_MODE) | RAW_TG_SEN_MODE_EN);
	mtk_raw_write(raw, RAW_TG_VF_CON, RAW_TG_VF_CON_EN);

	ret = v4l2_subdev_enable_streams(source, remote->index, BIT(0));
	if (ret) {
		mtk_raw_write(raw, RAW_INT_EN, 0);
		mtk_raw_reset(raw);
	}

	return ret;
}

static int mtk_raw_disable_streams(struct v4l2_subdev *sd,
				   struct v4l2_subdev_state *state, u32 pad,
				   u64 streams_mask)
{
	struct mtk_raw *raw = container_of_const(sd, struct mtk_raw, sd);
	struct media_pad *remote;

	mtk_raw_write(raw, RAW_TG_VF_CON, 0);
	mtk_raw_write(raw, RAW_TG_SEN_MODE,
		      mtk_raw_read(raw, RAW_TG_SEN_MODE) & ~RAW_TG_SEN_MODE_EN);
	mtk_raw_write(raw, RAW_INT_EN, 0);
	mtk_raw_write(raw, RAW_DMA_EN, 0);
	mtk_raw_reset(raw);

	remote = media_pad_remote_pad_first(&raw->pads[MTK_RAW_PAD_SINK]);
	if (!remote)
		return -ENOLINK;

	return v4l2_subdev_disable_streams(media_entity_to_v4l2_subdev(remote->entity),
					   remote->index, BIT(0));
}

static bool mtk_raw_is_meta_pad(unsigned int pad)
{
	return pad >= MTK_RAW_PAD_STATS;
}

static int mtk_raw_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	if (mtk_raw_is_meta_pad(code->pad)) {
		if (code->index)
			return -EINVAL;
		code->code = MEDIA_BUS_FMT_METADATA_FIXED;
		return 0;
	}

	if (code->index >= MTK_RAW_NUM_CODES)
		return -EINVAL;

	code->code = mtk_raw_formats[code->index].code;

	return 0;
}

/* Keeps the scaled output within what the scaler's input allows */
static void mtk_raw_adjust_scaled(struct v4l2_subdev_state *state, u32 width, u32 height)
{
	const struct v4l2_mbus_framefmt *sink =
		v4l2_subdev_state_get_format(state, MTK_RAW_PAD_SINK);
	const struct v4l2_rect *crop = v4l2_subdev_state_get_crop(state, MTK_RAW_PAD_SINK);
	struct v4l2_mbus_framefmt *fmt = v4l2_subdev_state_get_format(state, MTK_RAW_PAD_SCALED);
	unsigned int div = mtk_raw_get_size(sink).half ? 2 : 1;

	*fmt = *sink;
	v4l_bound_align_image(&width, MTK_RAW_MIN_SIZE, crop->width / div, 3,
			      &height, MTK_RAW_MIN_SIZE, crop->height / div, 1, 0);
	fmt->width = width;
	fmt->height = height;
}

static int mtk_raw_set_pad_fmt(struct v4l2_subdev *sd,
			       const struct v4l2_subdev_client_info *ci,
			       struct v4l2_subdev_state *state,
			       struct v4l2_subdev_format *fmt)
{
	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	switch (fmt->pad) {
	case MTK_RAW_PAD_SINK:
		break;
	case MTK_RAW_PAD_SCALED:
		mtk_raw_adjust_scaled(state, fmt->format.width, fmt->format.height);
		fallthrough;
	default:
		/* The full raw picture has the format of the input */
		return v4l2_subdev_get_fmt(sd, state, fmt);
	}

	if (!mtk_raw_find_code(fmt->format.code))
		fmt->format.code = mtk_raw_formats[0].code;
	v4l_bound_align_image(&fmt->format.width, 2 * MTK_RAW_MIN_SIZE,
			      MTK_RAW_MAX_WIDTH, 3, &fmt->format.height,
			      2 * MTK_RAW_MIN_SIZE, MTK_RAW_MAX_HEIGHT, 2, 0);
	fmt->format.field = V4L2_FIELD_NONE;

	*v4l2_subdev_state_get_format(state, MTK_RAW_PAD_SINK) = fmt->format;
	*v4l2_subdev_state_get_format(state, MTK_RAW_PAD_RAW) = fmt->format;
	*v4l2_subdev_state_get_crop(state, MTK_RAW_PAD_SINK) = (struct v4l2_rect) {
		.width = fmt->format.width,
		.height = fmt->format.height,
	};
	mtk_raw_adjust_scaled(state, fmt->format.width, fmt->format.height);

	return 0;
}

static int mtk_raw_get_selection(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_selection *sel)
{
	const struct v4l2_mbus_framefmt *sink;

	if (sel->pad != MTK_RAW_PAD_SINK)
		return -EINVAL;

	switch (sel->target) {
	case V4L2_SEL_TGT_CROP:
		sel->r = *v4l2_subdev_state_get_crop(state, MTK_RAW_PAD_SINK);
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		sink = v4l2_subdev_state_get_format(state, MTK_RAW_PAD_SINK);
		sel->r = (struct v4l2_rect) {
			.width = sink->width,
			.height = sink->height,
		};
		return 0;
	default:
		return -EINVAL;
	}
}

/* The part of the picture that goes to the scaler */
static int mtk_raw_set_selection(struct v4l2_subdev *sd,
				 const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_selection *sel)
{
	const struct v4l2_mbus_framefmt *sink, *scaled;

	if (sel->pad != MTK_RAW_PAD_SINK || sel->target != V4L2_SEL_TGT_CROP)
		return -EINVAL;
	if (sel->which == V4L2_SUBDEV_FORMAT_ACTIVE && v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	/* Steps of whole Bayer blocks after halving */
	sink = v4l2_subdev_state_get_format(state, MTK_RAW_PAD_SINK);
	v4l_bound_align_image(&sel->r.width, 2 * MTK_RAW_MIN_SIZE, sink->width, 4,
			      &sel->r.height, 2 * MTK_RAW_MIN_SIZE, sink->height, 2, 0);
	sel->r.left = ALIGN_DOWN(clamp_t(s32, sel->r.left, 0,
					 sink->width - sel->r.width), 4);
	sel->r.top = ALIGN_DOWN(clamp_t(s32, sel->r.top, 0,
					sink->height - sel->r.height), 4);
	*v4l2_subdev_state_get_crop(state, MTK_RAW_PAD_SINK) = sel->r;

	scaled = v4l2_subdev_state_get_format(state, MTK_RAW_PAD_SCALED);
	mtk_raw_adjust_scaled(state, scaled->width, scaled->height);

	return 0;
}

static int mtk_raw_init_state(struct v4l2_subdev *sd,
			      struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format fmt = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.pad = MTK_RAW_PAD_SINK,
		.format = {
			.width = 1920,
			.height = 1080,
			.colorspace = V4L2_COLORSPACE_RAW,
		},
	};

	for (unsigned int i = MTK_RAW_PAD_STATS; i <= MTK_RAW_PAD_PARAMS; i++)
		v4l2_subdev_state_get_format(state, i)->code = MEDIA_BUS_FMT_METADATA_FIXED;

	return mtk_raw_set_pad_fmt(sd, NULL, state, &fmt);
}

static int mtk_raw_subscribe_event(struct v4l2_subdev *sd, struct v4l2_fh *fh,
				   struct v4l2_event_subscription *sub)
{
	if (sub->type != V4L2_EVENT_FRAME_SYNC || sub->id)
		return -EINVAL;

	return v4l2_event_subscribe(fh, sub, 0, NULL);
}

static const struct v4l2_subdev_core_ops mtk_raw_core_ops = {
	.subscribe_event = mtk_raw_subscribe_event,
	.unsubscribe_event = v4l2_event_subdev_unsubscribe,
};

static const struct v4l2_subdev_pad_ops mtk_raw_pad_ops = {
	.enum_mbus_code = mtk_raw_enum_mbus_code,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = mtk_raw_set_pad_fmt,
	.get_selection = mtk_raw_get_selection,
	.set_selection = mtk_raw_set_selection,
	.link_validate = v4l2_subdev_link_validate_default,
	.enable_streams = mtk_raw_enable_streams,
	.disable_streams = mtk_raw_disable_streams,
};

static const struct v4l2_subdev_ops mtk_raw_subdev_ops = {
	.core = &mtk_raw_core_ops,
	.pad = &mtk_raw_pad_ops,
};

static const struct v4l2_subdev_internal_ops mtk_raw_subdev_internal_ops = {
	.init_state = mtk_raw_init_state,
};

static const struct media_entity_operations mtk_raw_subdev_media_ops = {
	.get_fwnode_pad = v4l2_subdev_get_fwnode_pad_1_to_1,
	.link_validate = v4l2_subdev_link_validate,
};

/* -----------------------------------------------------------------------------
 * Video nodes
 */

static struct mtk_raw_buffer *to_mtk_raw_buffer(struct vb2_buffer *vb)
{
	return container_of(to_vb2_v4l2_buffer(vb), struct mtk_raw_buffer, vb);
}

static bool mtk_raw_node_is_meta(const struct mtk_raw_node *node)
{
	return node->id >= MTK_RAW_NODE_STATS;
}

static unsigned int mtk_raw_node_pad(const struct mtk_raw_node *node)
{
	return node->id + 1;
}

static u32 mtk_raw_node_size(const struct mtk_raw_node *node)
{
	return mtk_raw_node_is_meta(node) ? node->meta.buffersize : node->pix.sizeimage;
}

static const struct v4l2_isp_params_block_type_info mtk_raw_params_info[] = {
	[MT6833_RAW_PARAMS_BLC] = { .size = sizeof(struct mt6833_raw_params_blc) },
	[MT6833_RAW_PARAMS_DGN] = { .size = sizeof(struct mt6833_raw_params_dgn) },
	[MT6833_RAW_PARAMS_LSC] = { .size = sizeof(struct mt6833_raw_params_lsc) },
	[MT6833_RAW_PARAMS_WB] = { .size = sizeof(struct mt6833_raw_params_wb) },
	[MT6833_RAW_PARAMS_TONE_MAP] = { .size = sizeof(struct mt6833_raw_params_tone_map) },
};

static int mtk_raw_queue_setup(struct vb2_queue *vq, unsigned int *num_buffers,
			       unsigned int *num_planes, unsigned int sizes[],
			       struct device *alloc_devs[])
{
	struct mtk_raw_node *node = vb2_get_drv_priv(vq);
	u32 size = mtk_raw_node_size(node);

	if (*num_planes)
		return sizes[0] < size ? -EINVAL : 0;

	*num_planes = 1;
	sizes[0] = size;

	return 0;
}

static int mtk_raw_buf_init(struct vb2_buffer *vb)
{
	struct mtk_raw_node *node = vb2_get_drv_priv(vb->vb2_queue);
	struct mtk_raw_buffer *buf = to_mtk_raw_buffer(vb);

	if (node->id != MTK_RAW_NODE_PARAMS)
		return 0;

	buf->params = kvmalloc(node->meta.buffersize, GFP_KERNEL);

	return buf->params ? 0 : -ENOMEM;
}

static void mtk_raw_buf_cleanup(struct vb2_buffer *vb)
{
	struct mtk_raw_buffer *buf = to_mtk_raw_buffer(vb);

	kvfree(buf->params);
	buf->params = NULL;
}

static int mtk_raw_buf_prepare(struct vb2_buffer *vb)
{
	struct mtk_raw_node *node = vb2_get_drv_priv(vb->vb2_queue);
	struct mtk_raw_buffer *buf = to_mtk_raw_buffer(vb);
	u32 size = mtk_raw_node_size(node);
	int ret;

	if (node->id != MTK_RAW_NODE_PARAMS) {
		if (vb2_plane_size(vb, 0) < size)
			return -EINVAL;

		vb2_set_plane_payload(vb, 0, size);
		buf->addr = vb2_dma_contig_plane_dma_addr(vb, 0);
		return 0;
	}

	ret = v4l2_isp_params_validate_buffer_size(node->raw->dev, vb, size);
	if (ret)
		return ret;

	memcpy(buf->params, vb2_plane_vaddr(vb, 0), vb2_get_plane_payload(vb, 0));

	return v4l2_isp_params_validate_buffer(node->raw->dev, vb, buf->params,
					       mtk_raw_params_info,
					       ARRAY_SIZE(mtk_raw_params_info));
}

static void mtk_raw_buf_queue(struct vb2_buffer *vb)
{
	struct mtk_raw_node *node = vb2_get_drv_priv(vb->vb2_queue);

	guard(spinlock_irqsave)(&node->raw->irq_lock);
	list_add_tail(&to_mtk_raw_buffer(vb)->list, &node->buffers);
}

static void mtk_raw_return_buffers(struct mtk_raw_node *node, enum vb2_buffer_state state)
{
	struct mtk_raw_buffer *buf, *tmp;

	guard(spinlock_irqsave)(&node->raw->irq_lock);

	list_for_each_entry_safe(buf, tmp, &node->buffers, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
}

/* The nodes that take part, by their links */
static unsigned long mtk_raw_linked_nodes(struct mtk_raw *raw)
{
	unsigned long nodes = 0;

	for (unsigned int i = 0; i < MTK_RAW_NUM_NODES; i++)
		if (media_pad_remote_pad_first(&raw->nodes[i].pad))
			nodes |= BIT(i);

	return nodes;
}

/* The unit runs while all linked nodes stream. Call with lock held. */
static int mtk_raw_start(struct mtk_raw *raw, unsigned long nodes)
{
	int ret;

	ret = pm_runtime_resume_and_get(raw->dev);
	if (ret)
		return ret;

	scoped_guard(spinlock_irq, &raw->irq_lock)
		raw->nodes_active = nodes;

	raw->stream_pad = __ffs(nodes) + 1;
	ret = v4l2_subdev_enable_streams(&raw->sd, raw->stream_pad, BIT(0));
	if (ret) {
		mtk_raw_reclaim_buffers(raw);
		pm_runtime_put(raw->dev);
	}

	return ret;
}

static void mtk_raw_stop(struct mtk_raw *raw)
{
	v4l2_subdev_disable_streams(&raw->sd, raw->stream_pad, BIT(0));
	synchronize_irq(raw->irq);
	mtk_raw_reclaim_buffers(raw);
	pm_runtime_put(raw->dev);
}

static int mtk_raw_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct mtk_raw_node *node = vb2_get_drv_priv(vq);
	struct mtk_raw *raw = node->raw;
	unsigned long nodes;
	int ret;

	guard(mutex)(&raw->lock);

	ret = video_device_pipeline_start(&node->vdev, &raw->pipe);
	if (ret)
		goto err_return_buffers;

	nodes = mtk_raw_linked_nodes(raw);
	if ((raw->nodes_streaming | BIT(node->id)) == nodes) {
		ret = mtk_raw_start(raw, nodes);
		if (ret)
			goto err_pipeline_stop;
	}
	raw->nodes_streaming |= BIT(node->id);

	return 0;

err_pipeline_stop:
	video_device_pipeline_stop(&node->vdev);
err_return_buffers:
	mtk_raw_return_buffers(node, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void mtk_raw_stop_streaming(struct vb2_queue *vq)
{
	struct mtk_raw_node *node = vb2_get_drv_priv(vq);
	struct mtk_raw *raw = node->raw;

	guard(mutex)(&raw->lock);

	if (raw->nodes_active)
		mtk_raw_stop(raw);
	raw->nodes_streaming &= ~BIT(node->id);

	video_device_pipeline_stop(&node->vdev);
	mtk_raw_return_buffers(node, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops mtk_raw_vb2_ops = {
	.queue_setup = mtk_raw_queue_setup,
	.buf_init = mtk_raw_buf_init,
	.buf_cleanup = mtk_raw_buf_cleanup,
	.buf_prepare = mtk_raw_buf_prepare,
	.buf_queue = mtk_raw_buf_queue,
	.start_streaming = mtk_raw_start_streaming,
	.stop_streaming = mtk_raw_stop_streaming,
};

static int mtk_raw_querycap(struct file *file, void *fh,
			    struct v4l2_capability *cap)
{
	strscpy(cap->driver, "mtk-raw", sizeof(cap->driver));
	strscpy(cap->card, "MediaTek MT6833 camera", sizeof(cap->card));

	return 0;
}

static int mtk_raw_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	struct mtk_raw_node *node = video_drvdata(file);
	const struct mtk_raw_format *formats;
	unsigned int index = f->index;
	unsigned int count;

	formats = mtk_raw_node_formats(node, &count);
	for (unsigned int i = 0; i < count; i++) {
		if (f->mbus_code && f->mbus_code != formats[i].code)
			continue;
		if (index--)
			continue;

		f->pixelformat = formats[i].fourcc;
		if (formats[i].description)
			strscpy(f->description, formats[i].description,
				sizeof(f->description));
		return 0;
	}

	return -EINVAL;
}

static int mtk_raw_enum_framesizes(struct file *file, void *fh,
				   struct v4l2_frmsizeenum *fsize)
{
	struct mtk_raw_node *node = video_drvdata(file);

	if (fsize->index || !mtk_raw_find_fourcc(node, fsize->pixel_format))
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = MTK_RAW_MIN_SIZE;
	fsize->stepwise.max_width = MTK_RAW_MAX_WIDTH;
	fsize->stepwise.step_width = 8;
	fsize->stepwise.min_height = MTK_RAW_MIN_SIZE;
	fsize->stepwise.max_height = MTK_RAW_MAX_HEIGHT;
	fsize->stepwise.step_height = 2;

	return 0;
}

static int mtk_raw_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct mtk_raw_node *node = video_drvdata(file);

	f->fmt.pix = node->pix;

	return 0;
}

static void mtk_raw_adjust_pix(const struct mtk_raw_node *node, struct v4l2_pix_format *pix)
{
	const struct mtk_raw_format *format = mtk_raw_find_fourcc(node, pix->pixelformat);
	unsigned int count;

	if (!format)
		format = mtk_raw_node_formats(node, &count);
	pix->pixelformat = format->fourcc;
	v4l_bound_align_image(&pix->width, MTK_RAW_MIN_SIZE, MTK_RAW_MAX_WIDTH, 3,
			      &pix->height, MTK_RAW_MIN_SIZE, MTK_RAW_MAX_HEIGHT,
			      1, 0);
	pix->bytesperline = ALIGN(pix->width * format->bits / 64,
				  MTK_RAW_STRIDE_ALIGN);
	pix->sizeimage = pix->bytesperline * pix->height;
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = V4L2_COLORSPACE_RAW;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_601;
	pix->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	pix->xfer_func = V4L2_XFER_FUNC_NONE;
}

static int mtk_raw_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	mtk_raw_adjust_pix(video_drvdata(file), &f->fmt.pix);

	return 0;
}

static int mtk_raw_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct mtk_raw_node *node = video_drvdata(file);

	if (vb2_is_busy(&node->queue) || media_pad_is_streaming(&node->pad))
		return -EBUSY;

	mtk_raw_adjust_pix(node, &f->fmt.pix);
	node->pix = f->fmt.pix;

	return 0;
}

static int mtk_raw_enum_meta(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	struct mtk_raw_node *node = video_drvdata(file);

	if (f->index || (f->mbus_code && f->mbus_code != MEDIA_BUS_FMT_METADATA_FIXED))
		return -EINVAL;

	f->pixelformat = node->meta.dataformat;
	switch (node->id) {
	case MTK_RAW_NODE_STATS:
		strscpy(f->description, "MT6833 Raw Statistics");
		break;
	case MTK_RAW_NODE_TONE_MAP:
		strscpy(f->description, "MT6833 Tone Map");
		break;
	default:
		strscpy(f->description, "MT6833 Raw Parameters");
		break;
	}

	return 0;
}

static int mtk_raw_g_meta(struct file *file, void *fh, struct v4l2_format *f)
{
	struct mtk_raw_node *node = video_drvdata(file);

	f->fmt.meta = node->meta;

	return 0;
}

#define MTK_RAW_QUEUE_IOCTLS					\
	.vidioc_reqbufs = vb2_ioctl_reqbufs,			\
	.vidioc_create_bufs = vb2_ioctl_create_bufs,		\
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,		\
	.vidioc_querybuf = vb2_ioctl_querybuf,			\
	.vidioc_qbuf = vb2_ioctl_qbuf,				\
	.vidioc_dqbuf = vb2_ioctl_dqbuf,			\
	.vidioc_expbuf = vb2_ioctl_expbuf,			\
	.vidioc_streamon = vb2_ioctl_streamon,			\
	.vidioc_streamoff = vb2_ioctl_streamoff

static const struct v4l2_ioctl_ops mtk_raw_video_ioctl_ops = {
	.vidioc_querycap = mtk_raw_querycap,
	.vidioc_enum_fmt_vid_cap = mtk_raw_enum_fmt,
	.vidioc_enum_framesizes = mtk_raw_enum_framesizes,
	.vidioc_g_fmt_vid_cap = mtk_raw_g_fmt,
	.vidioc_s_fmt_vid_cap = mtk_raw_s_fmt,
	.vidioc_try_fmt_vid_cap = mtk_raw_try_fmt,
	MTK_RAW_QUEUE_IOCTLS,
};

static const struct v4l2_ioctl_ops mtk_raw_stats_ioctl_ops = {
	.vidioc_querycap = mtk_raw_querycap,
	.vidioc_enum_fmt_meta_cap = mtk_raw_enum_meta,
	.vidioc_g_fmt_meta_cap = mtk_raw_g_meta,
	.vidioc_s_fmt_meta_cap = mtk_raw_g_meta,
	.vidioc_try_fmt_meta_cap = mtk_raw_g_meta,
	MTK_RAW_QUEUE_IOCTLS,
};

static const struct v4l2_ioctl_ops mtk_raw_params_ioctl_ops = {
	.vidioc_querycap = mtk_raw_querycap,
	.vidioc_enum_fmt_meta_out = mtk_raw_enum_meta,
	.vidioc_g_fmt_meta_out = mtk_raw_g_meta,
	.vidioc_s_fmt_meta_out = mtk_raw_g_meta,
	.vidioc_try_fmt_meta_out = mtk_raw_g_meta,
	MTK_RAW_QUEUE_IOCTLS,
};

static const struct v4l2_file_operations mtk_raw_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.unlocked_ioctl = video_ioctl2,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
};

static int mtk_raw_vdev_link_validate(struct media_link *link)
{
	struct media_entity *entity = is_media_entity_v4l2_video_device(link->sink->entity) ?
				      link->sink->entity : link->source->entity;
	struct mtk_raw_node *node = video_get_drvdata(media_entity_to_video_device(entity));
	const struct v4l2_mbus_framefmt *fmt;
	const struct mtk_raw_format *format;
	struct v4l2_subdev_state *state;
	int ret = 0;

	if (mtk_raw_node_is_meta(node))
		return 0;

	format = mtk_raw_find_fourcc(node, node->pix.pixelformat);
	state = v4l2_subdev_lock_and_get_active_state(&node->raw->sd);
	fmt = v4l2_subdev_state_get_format(state, mtk_raw_node_pad(node));
	if (fmt->width != node->pix.width || fmt->height != node->pix.height ||
	    fmt->code != format->code)
		ret = -EPIPE;
	v4l2_subdev_unlock_state(state);

	return ret;
}

static const struct media_entity_operations mtk_raw_vdev_media_ops = {
	.link_validate = mtk_raw_vdev_link_validate,
};

static const struct {
	const char *name;
	const struct v4l2_ioctl_ops *ioctl_ops;
	enum v4l2_buf_type type;
	u32 caps;
	struct v4l2_meta_format meta;
	u32 link_flags;
} mtk_raw_node_info[MTK_RAW_NUM_NODES] = {
	[MTK_RAW_NODE_RAW] = {
		.name = "mtk-raw raw",
		.ioctl_ops = &mtk_raw_video_ioctl_ops,
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
		.caps = V4L2_CAP_VIDEO_CAPTURE,
		.link_flags = MEDIA_LNK_FL_ENABLED,
	},
	[MTK_RAW_NODE_SCALED] = {
		.name = "mtk-raw scaled",
		.ioctl_ops = &mtk_raw_video_ioctl_ops,
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
		.caps = V4L2_CAP_VIDEO_CAPTURE,
	},
	[MTK_RAW_NODE_STATS] = {
		.name = "mtk-raw stats",
		.ioctl_ops = &mtk_raw_stats_ioctl_ops,
		.type = V4L2_BUF_TYPE_META_CAPTURE,
		.caps = V4L2_CAP_META_CAPTURE,
		.meta = {
			.dataformat = V4L2_META_FMT_MT6833_RAW_STATS,
			.buffersize = sizeof(struct mt6833_raw_stats),
		},
	},
	[MTK_RAW_NODE_TONE_MAP] = {
		.name = "mtk-raw tone map",
		.ioctl_ops = &mtk_raw_stats_ioctl_ops,
		.type = V4L2_BUF_TYPE_META_CAPTURE,
		.caps = V4L2_CAP_META_CAPTURE,
		.meta = {
			.dataformat = V4L2_META_FMT_MT6833_TONE_MAP,
			.buffersize = sizeof(struct mt6833_tone_map),
		},
	},
	[MTK_RAW_NODE_PARAMS] = {
		.name = "mtk-raw params",
		.ioctl_ops = &mtk_raw_params_ioctl_ops,
		.type = V4L2_BUF_TYPE_META_OUTPUT,
		.caps = V4L2_CAP_META_OUTPUT,
		.meta = {
			.dataformat = V4L2_META_FMT_MT6833_RAW_PARAMS,
			.buffersize = v4l2_isp_buffer_size(MT6833_RAW_PARAMS_MAX_SIZE),
		},
	},
};

static int mtk_raw_register_node(struct mtk_raw *raw, unsigned int id)
{
	struct mtk_raw_node *node = &raw->nodes[id];
	struct video_device *vdev = &node->vdev;
	struct vb2_queue *q = &node->queue;
	bool params = id == MTK_RAW_NODE_PARAMS;
	int ret;

	node->pix.width = 1920;
	node->pix.height = 1080;
	mtk_raw_adjust_pix(node, &node->pix);
	node->meta = mtk_raw_node_info[id].meta;

	q->type = mtk_raw_node_info[id].type;
	q->io_modes = VB2_MMAP | VB2_DMABUF;
	q->drv_priv = node;
	q->ops = &mtk_raw_vb2_ops;
	q->mem_ops = params ? &vb2_vmalloc_memops : &vb2_dma_contig_memops;
	q->buf_struct_size = sizeof(struct mtk_raw_buffer);
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	/* The full picture may be for photos only, which come later or never */
	q->min_queued_buffers = params || id == MTK_RAW_NODE_RAW ? 0 : 2;
	q->lock = &node->lock;
	q->dev = raw->dev;
	ret = vb2_queue_init(q);
	if (ret)
		return ret;

	strscpy(vdev->name, mtk_raw_node_info[id].name, sizeof(vdev->name));
	vdev->fops = &mtk_raw_fops;
	vdev->ioctl_ops = mtk_raw_node_info[id].ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->lock = &node->lock;
	vdev->v4l2_dev = &raw->v4l2_dev;
	vdev->queue = q;
	vdev->vfl_dir = params ? VFL_DIR_TX : VFL_DIR_RX;
	vdev->device_caps = mtk_raw_node_info[id].caps | V4L2_CAP_STREAMING |
			    V4L2_CAP_IO_MC;
	vdev->entity.ops = &mtk_raw_vdev_media_ops;
	video_set_drvdata(vdev, node);

	node->pad.flags = params ? MEDIA_PAD_FL_SOURCE : MEDIA_PAD_FL_SINK;
	ret = media_entity_pads_init(&vdev->entity, 1, &node->pad);
	if (ret)
		return ret;

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		return ret;

	if (params)
		return media_create_pad_link(&vdev->entity, 0, &raw->sd.entity,
					     mtk_raw_node_pad(node),
					     mtk_raw_node_info[id].link_flags);

	return media_create_pad_link(&raw->sd.entity, mtk_raw_node_pad(node),
				     &vdev->entity, 0,
				     mtk_raw_node_info[id].link_flags);
}

/* -----------------------------------------------------------------------------
 * Probe
 */

static int mtk_raw_notifier_bound(struct v4l2_async_notifier *notifier,
				  struct v4l2_subdev *sd,
				  struct v4l2_async_connection *asc)
{
	struct mtk_raw *raw = container_of(notifier, struct mtk_raw, notifier);

	if (asc == raw->camsv_asc) {
		raw->camsv = sd;
		return 0;
	}
	raw->seninf = sd;

	return v4l2_create_fwnode_links_to_pad(sd, &raw->pads[MTK_RAW_PAD_SINK],
					       MEDIA_LNK_FL_ENABLED |
					       MEDIA_LNK_FL_IMMUTABLE);
}

static int mtk_raw_notifier_complete(struct v4l2_async_notifier *notifier)
{
	struct mtk_raw *raw = container_of(notifier, struct mtk_raw, notifier);
	int ret;

	if (raw->camsv) {
		ret = v4l2_create_fwnode_links_to_pad(raw->seninf, &raw->camsv->entity.pads[0],
						      MEDIA_LNK_FL_ENABLED |
						      MEDIA_LNK_FL_IMMUTABLE);
		if (ret)
			return ret;
	}

	return v4l2_device_register_subdev_nodes(&raw->v4l2_dev);
}

static const struct v4l2_async_notifier_operations mtk_raw_notifier_ops = {
	.bound = mtk_raw_notifier_bound,
	.complete = mtk_raw_notifier_complete,
};

#define MTK_RAW_SENINF_PORT_CAMSV	5

/* The CAMSV unit hangs on another port of the receiver, if there is one */
static int mtk_raw_add_camsv(struct mtk_raw *raw, struct fwnode_handle *ep)
{
	struct fwnode_handle *seninf __free(fwnode_handle) =
		fwnode_graph_get_remote_port_parent(ep);
	struct fwnode_handle *camsv_ep __free(fwnode_handle) =
		fwnode_graph_get_endpoint_by_id(seninf, MTK_RAW_SENINF_PORT_CAMSV, 0, 0);

	if (!camsv_ep)
		return 0;

	raw->camsv_asc = v4l2_async_nf_add_fwnode_remote(&raw->notifier, camsv_ep,
							 struct v4l2_async_connection);

	return PTR_ERR_OR_ZERO(raw->camsv_asc);
}

static int mtk_raw_register_notifier(struct mtk_raw *raw)
{
	struct v4l2_async_connection *asc;
	struct fwnode_handle *ep;
	int ret;

	v4l2_async_nf_init(&raw->notifier, &raw->v4l2_dev);
	raw->notifier.ops = &mtk_raw_notifier_ops;

	ep = fwnode_graph_get_endpoint_by_id(dev_fwnode(raw->dev), 0, 0, 0);
	if (!ep)
		return dev_err_probe(raw->dev, -ENXIO, "no endpoint\n");

	asc = v4l2_async_nf_add_fwnode_remote(&raw->notifier, ep,
					      struct v4l2_async_connection);
	ret = PTR_ERR_OR_ZERO(asc);
	if (!ret)
		ret = mtk_raw_add_camsv(raw, ep);
	fwnode_handle_put(ep);
	if (!ret)
		ret = v4l2_async_nf_register(&raw->notifier);
	if (ret)
		v4l2_async_nf_cleanup(&raw->notifier);

	return ret;
}

static int mtk_raw_register_subdev(struct mtk_raw *raw)
{
	struct v4l2_subdev *sd = &raw->sd;
	int ret;

	v4l2_subdev_init(sd, &mtk_raw_subdev_ops);
	sd->internal_ops = &mtk_raw_subdev_internal_ops;
	sd->dev = raw->dev;
	sd->owner = THIS_MODULE;
	sd->flags = V4L2_SUBDEV_FL_HAS_DEVNODE | V4L2_SUBDEV_FL_HAS_EVENTS;
	sd->entity.function = MEDIA_ENT_F_PROC_VIDEO_ISP;
	sd->entity.ops = &mtk_raw_subdev_media_ops;
	strscpy(sd->name, "mtk-raw", sizeof(sd->name));

	raw->pads[MTK_RAW_PAD_SINK].flags = MEDIA_PAD_FL_SINK |
					    MEDIA_PAD_FL_MUST_CONNECT;
	raw->pads[MTK_RAW_PAD_RAW].flags = MEDIA_PAD_FL_SOURCE;
	raw->pads[MTK_RAW_PAD_SCALED].flags = MEDIA_PAD_FL_SOURCE;
	raw->pads[MTK_RAW_PAD_STATS].flags = MEDIA_PAD_FL_SOURCE;
	raw->pads[MTK_RAW_PAD_TONE_MAP].flags = MEDIA_PAD_FL_SOURCE;
	raw->pads[MTK_RAW_PAD_PARAMS].flags = MEDIA_PAD_FL_SINK;
	ret = media_entity_pads_init(&sd->entity, MTK_RAW_NUM_PADS, raw->pads);
	if (ret)
		return ret;

	ret = v4l2_subdev_init_finalize(sd);
	if (ret)
		return ret;

	return v4l2_device_register_subdev(&raw->v4l2_dev, sd);
}

static int mtk_raw_runtime_suspend(struct device *dev)
{
	struct mtk_raw *raw = dev_get_drvdata(dev);

	clk_bulk_disable_unprepare(raw->num_clks, raw->clks);

	return 0;
}

static int mtk_raw_runtime_resume(struct device *dev)
{
	struct mtk_raw *raw = dev_get_drvdata(dev);

	return clk_bulk_prepare_enable(raw->num_clks, raw->clks);
}

static void mtk_raw_cleanup(struct mtk_raw *raw)
{
	for (unsigned int i = 0; i < MTK_RAW_NUM_NODES; i++)
		vb2_video_unregister_device(&raw->nodes[i].vdev);
	v4l2_device_unregister_subdev(&raw->sd);
	v4l2_subdev_cleanup(&raw->sd);
	media_entity_cleanup(&raw->sd.entity);
	media_device_unregister(&raw->mdev);
	v4l2_device_unregister(&raw->v4l2_dev);
	media_device_cleanup(&raw->mdev);
}

static int mtk_raw_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_raw *raw;
	int ret;

	raw = devm_kzalloc_obj(dev, *raw);
	if (!raw)
		return -ENOMEM;
	raw->dev = dev;
	platform_set_drvdata(pdev, raw);
	spin_lock_init(&raw->irq_lock);
	ret = devm_mutex_init(dev, &raw->lock);
	if (ret)
		return ret;
	for (unsigned int i = 0; i < MTK_RAW_NUM_NODES; i++) {
		raw->nodes[i].raw = raw;
		raw->nodes[i].id = i;
		INIT_LIST_HEAD(&raw->nodes[i].buffers);
		ret = devm_mutex_init(dev, &raw->nodes[i].lock);
		if (ret)
			return ret;
	}

	raw->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(raw->base))
		return PTR_ERR(raw->base);

	raw->num_clks = devm_clk_bulk_get_all(dev, &raw->clks);
	if (raw->num_clks < 0)
		return dev_err_probe(dev, raw->num_clks,
				     "failed to get the clocks\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(34));
	if (ret)
		return ret;
	vb2_dma_contig_set_max_seg_size(dev, UINT_MAX);

	for (unsigned int i = 0; i < ARRAY_SIZE(raw->lsc_table); i++) {
		raw->lsc_table[i] =
			dmam_alloc_coherent(dev, sizeof_field(struct mt6833_raw_params_lsc, cells),
					    &raw->lsc_addr[i], GFP_KERNEL);
		if (!raw->lsc_table[i])
			return -ENOMEM;
	}

	raw->irq = platform_get_irq(pdev, 0);
	if (raw->irq < 0)
		return raw->irq;
	ret = devm_request_irq(dev, raw->irq, mtk_raw_irq, 0, dev_name(dev), raw);
	if (ret)
		return ret;

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	raw->mdev.dev = dev;
	strscpy(raw->mdev.model, "mtk-raw", sizeof(raw->mdev.model));
	media_device_init(&raw->mdev);
	raw->v4l2_dev.mdev = &raw->mdev;
	ret = v4l2_device_register(dev, &raw->v4l2_dev);
	if (ret) {
		media_device_cleanup(&raw->mdev);
		return ret;
	}

	ret = media_device_register(&raw->mdev);
	if (ret)
		goto err_cleanup;

	ret = mtk_raw_register_subdev(raw);
	if (ret)
		goto err_cleanup;

	for (unsigned int i = 0; i < MTK_RAW_NUM_NODES; i++) {
		ret = mtk_raw_register_node(raw, i);
		if (ret)
			goto err_cleanup;
	}

	ret = mtk_raw_register_notifier(raw);
	if (ret)
		goto err_cleanup;

	return 0;

err_cleanup:
	mtk_raw_cleanup(raw);
	return ret;
}

static void mtk_raw_remove(struct platform_device *pdev)
{
	struct mtk_raw *raw = platform_get_drvdata(pdev);

	v4l2_async_nf_unregister(&raw->notifier);
	v4l2_async_nf_cleanup(&raw->notifier);
	mtk_raw_cleanup(raw);
}

static DEFINE_RUNTIME_DEV_PM_OPS(mtk_raw_pm_ops, mtk_raw_runtime_suspend,
				 mtk_raw_runtime_resume, NULL);

static const struct of_device_id mtk_raw_of_match[] = {
	{ .compatible = "mediatek,mt6833-raw" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_raw_of_match);

static struct platform_driver mtk_raw_driver = {
	.probe = mtk_raw_probe,
	.remove = mtk_raw_remove,
	.driver = {
		.name = "mtk-raw",
		.of_match_table = mtk_raw_of_match,
		.pm = pm_ptr(&mtk_raw_pm_ops),
	},
};
module_platform_driver(mtk_raw_driver);

MODULE_DESCRIPTION("MediaTek MT6833 raw unit driver");
MODULE_LICENSE("GPL");
