// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6833 H.264 encoder driver
 *
 * Unlike other MediaTek chips, this one has no firmware for the encoder. The
 * driver programs the hardware itself, writes the stream headers and chooses the
 * QP.
 */

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/mailbox_client.h>
#include <linux/mailbox_controller.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/soc/mediatek/mtk-cmdq.h>
#include <linux/workqueue.h>

#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "mtk_venc_h264.h"
#include "mtk_venc_rc.h"
#include "mtk_venc_regs.h"

#define MTK_VENC_MIN_WIDTH		176
#define MTK_VENC_MIN_HEIGHT		144
#define MTK_VENC_MAX_SIZE		1920
#define MTK_VENC_MB_SIZE		16
#define MTK_VENC_STRIDE_ALIGN		16
#define MTK_VENC_MAX_STRIDE		4080
#define MTK_VENC_DEFAULT_FPS		30
#define MTK_VENC_MAX_FPS		240
#define MTK_VENC_DEFAULT_BITRATE	8000000
#define MTK_VENC_MAX_BITRATE		100000000
#define MTK_VENC_DEFAULT_GOP		30
/* The stream counts two per picture, with 16 bits */
#define MTK_VENC_MAX_GOP		32768
/* The slice follows the parameter sets at an address that the hardware can use */
#define MTK_VENC_STREAM_ALIGN		128
/* From this many macroblocks on, the search settings for large pictures */
#define MTK_VENC_LARGE_MBS		2040
#define MTK_VENC_TIMEOUT_MS		200
#define MTK_VENC_AUTOSUSPEND_MS		100
/* Four instructions and the two that end a packet */
#define MTK_VENC_PACKET_SIZE		(8 * CMDQ_INST_SIZE)

struct mtk_venc {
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

	struct v4l2_device v4l2_dev;
	struct video_device vdev;
	struct v4l2_m2m_dev *m2m_dev;
	/* Serializes the ioctls */
	struct mutex lock;
	struct workqueue_struct *wq;
};

struct mtk_venc_buf {
	void *cookie;
	dma_addr_t addr;
	size_t size;
};

/* What the encoder keeps of a picture for the next one */
struct mtk_venc_ref {
	struct mtk_venc_buf luma;
	struct mtk_venc_buf chroma;
	struct mtk_venc_buf mv;
};

struct mtk_venc_ctx {
	struct v4l2_fh fh;
	struct mtk_venc *venc;
	struct work_struct work;
	struct v4l2_ctrl_handler ctrls;

	struct v4l2_pix_format input;
	struct v4l2_pix_format stream;
	struct v4l2_rect crop;
	struct v4l2_fract interval;
	u32 sequence[2];

	struct mtk_venc_ref refs[2];
	unsigned int cur_ref;
	struct mtk_venc_rc rc;
	struct mtk_venc_rc_config rc_config;
	unsigned int gop_size;
	unsigned int level;
	bool prepend_headers;
	bool force_key;

	bool first;
	bool key_id;
	unsigned int frame_num;
};

static struct mtk_venc_ctx *file_to_ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct mtk_venc_ctx, fh);
}

static struct v4l2_pix_format *mtk_venc_get_format(struct mtk_venc_ctx *ctx, u32 type)
{
	return V4L2_TYPE_IS_OUTPUT(type) ? &ctx->input : &ctx->stream;
}

/* -----------------------------------------------------------------------------
 * Hardware
 */

static void mtk_venc_free_buf(struct mtk_venc *venc, struct mtk_venc_buf *buf)
{
	if (buf->cookie)
		dma_free_attrs(venc->dev, buf->size, buf->cookie, buf->addr,
			       DMA_ATTR_NO_KERNEL_MAPPING);
	buf->cookie = NULL;
}

static int mtk_venc_alloc_buf(struct mtk_venc *venc, struct mtk_venc_buf *buf, size_t size)
{
	buf->size = PAGE_ALIGN(size);
	buf->cookie = dma_alloc_attrs(venc->dev, buf->size, &buf->addr, GFP_KERNEL,
				      DMA_ATTR_NO_KERNEL_MAPPING);

	return buf->cookie ? 0 : -ENOMEM;
}

static void mtk_venc_free_refs(struct mtk_venc_ctx *ctx)
{
	for (unsigned int i = 0; i < ARRAY_SIZE(ctx->refs); i++) {
		mtk_venc_free_buf(ctx->venc, &ctx->refs[i].luma);
		mtk_venc_free_buf(ctx->venc, &ctx->refs[i].chroma);
		mtk_venc_free_buf(ctx->venc, &ctx->refs[i].mv);
	}
}

static int mtk_venc_alloc_refs(struct mtk_venc_ctx *ctx)
{
	size_t pixels = ctx->input.width * ALIGN(ctx->input.height, MTK_VENC_MB_SIZE);
	size_t mbs = pixels / (MTK_VENC_MB_SIZE * MTK_VENC_MB_SIZE);

	for (unsigned int i = 0; i < ARRAY_SIZE(ctx->refs); i++) {
		struct mtk_venc_ref *ref = &ctx->refs[i];

		/* At least as much as the vendor's encoder uses */
		if (mtk_venc_alloc_buf(ctx->venc, &ref->luma, pixels * 3 / 2 + SZ_64K) ||
		    mtk_venc_alloc_buf(ctx->venc, &ref->chroma, pixels / 2 + SZ_16K) ||
		    mtk_venc_alloc_buf(ctx->venc, &ref->mv, mbs * 8)) {
			mtk_venc_free_refs(ctx);
			return -ENOMEM;
		}
	}

	return 0;
}

static void mtk_venc_reset(struct mtk_venc *venc)
{
	writel(0, venc->base + VENC_RESET);
	readl(venc->base + VENC_RESET);
	writel(1, venc->base + VENC_RESET);
	readl(venc->base + VENC_RESET);
}

static void mtk_venc_write_constants(struct mtk_venc *venc)
{
	static const struct {
		u16 reg;
		u32 val;
	} constants[] = {
		{ 0x001c, 0 },		{ 0x0020, 0x000000ff },
		{ 0x0030, 0xc2a00000 },	{ 0x0048, 0x00040000 },
		{ 0x004c, 0x00000503 },	{ 0x0050, 0x03003300 },
		{ 0x0054, 0x00000808 },	{ 0x00a4, 0 },
		{ 0x0124, 0 },		{ 0x0128, 0 },
		{ 0x012c, 0x00000200 },	{ 0x0130, 0x0000000f },
		{ 0x016c, 0 },		{ 0x01c0, 0x00000011 },
		{ 0x1030, 0 },		{ 0x11c8, 0x00000006 },
		{ 0x1204, 0 },		{ 0x1268, 0 },
	};

	for (unsigned int i = 0; i < ARRAY_SIZE(constants); i++)
		writel(constants[i].val, venc->base + constants[i].reg);
}

static void mtk_venc_write_size(struct mtk_venc_ctx *ctx)
{
	const struct v4l2_pix_format *input = &ctx->input;
	unsigned int width = input->width / MTK_VENC_MB_SIZE;
	unsigned int height = DIV_ROUND_UP(input->height, MTK_VENC_MB_SIZE);
	unsigned int priority = input->width * 37 / 260 + 1;
	void __iomem *base = ctx->venc->base;

	writel(FIELD_PREP(VENC_SIZE_HEIGHT, height) | FIELD_PREP(VENC_SIZE_WIDTH, width),
	       base + VENC_SIZE);
	writel(width * height, base + VENC_NUM_MBS);
	writel(FIELD_PREP(VENC_INPUT_FORMAT, VENC_INPUT_NV12) |
	       FIELD_PREP(VENC_INPUT_LUMA_STRIDE, input->bytesperline / 16) |
	       FIELD_PREP(VENC_INPUT_CHROMA_STRIDE, input->bytesperline / 16) |
	       FIELD_PREP(VENC_INPUT_PADDING, height * MTK_VENC_MB_SIZE - input->height),
	       base + VENC_INPUT);
	writel(DIV_ROUND_UP(priority * 4, 3) << 16 | priority, base + VENC_BUS_PRIORITY);
	writel(width * height < MTK_VENC_LARGE_MBS ? VENC_SEARCH_SMALL : VENC_SEARCH_LARGE,
	       base + VENC_SEARCH);
}

static void mtk_venc_write_picture(struct mtk_venc_ctx *ctx, u8 qp)
{
	unsigned int mbs = ctx->input.width * ALIGN(ctx->input.height, MTK_VENC_MB_SIZE) /
			   (MTK_VENC_MB_SIZE * MTK_VENC_MB_SIZE);
	void __iomem *base = ctx->venc->base;
	u32 picture;

	if (!ctx->frame_num)
		picture = VENC_PICTURE_KEY | (ctx->key_id ? VENC_PICTURE_KEY_ID : 0);
	else if (ctx->frame_num == 1)
		picture = VENC_PICTURE_AFTER_KEY;
	else
		picture = VENC_PICTURE_INTER;
	picture |= mbs < MTK_VENC_LARGE_MBS ? VENC_PICTURE_SMALL : VENC_PICTURE_LARGE;

	writel(VENC_KEY_CONFIG_DEFAULT | FIELD_PREP(VENC_KEY_QP, qp) |
	       FIELD_PREP(VENC_KEY_DISTANCE, MTK_VENC_DEFAULT_GOP), base + VENC_KEY_CONFIG);
	writel(VENC_INTER_CONFIG_DEFAULT | FIELD_PREP(VENC_INTER_QP, qp),
	       base + VENC_INTER_CONFIG);
	writel(picture, base + VENC_PICTURE);
	writel(ctx->frame_num, base + VENC_FRAME_NUM);
	writel(ctx->frame_num, base + VENC_FRAME_ORDER);
	writel(ctx->first ? VENC_MODE_FIRST : VENC_MODE_NEXT, base + VENC_MODE);
}

static void mtk_venc_write_buffers(struct mtk_venc_ctx *ctx, dma_addr_t in, dma_addr_t out,
				   size_t out_size)
{
	const struct mtk_venc_ref *cur = &ctx->refs[ctx->cur_ref];
	const struct mtk_venc_ref *last = &ctx->refs[!ctx->cur_ref];
	void __iomem *base = ctx->venc->base;

	writel(VENC_ADDR(out), base + VENC_STREAM_ADDR);
	writel(out_size >> VENC_STREAM_SIZE_SHIFT, base + VENC_STREAM_SIZE);
	writel(VENC_ADDR(in), base + VENC_INPUT_LUMA_ADDR);
	writel(VENC_ADDR(in + ctx->input.bytesperline * ctx->input.height),
	       base + VENC_INPUT_CHROMA_ADDR);
	writel(VENC_ADDR(cur->luma.addr), base + VENC_REC_LUMA_ADDR);
	writel(VENC_ADDR(cur->chroma.addr), base + VENC_REC_CHROMA_ADDR);
	writel(VENC_ADDR(last->luma.addr), base + VENC_REF_LUMA_ADDR);
	writel(VENC_ADDR(last->chroma.addr), base + VENC_REF_CHROMA_ADDR);
	writel(VENC_ADDR(cur->mv.addr), base + VENC_MV_WRITE_ADDR);
	writel(VENC_ADDR(last->mv.addr), base + VENC_MV_READ_ADDR);
}

static void mtk_venc_cmdq_callback(struct mbox_client *client, void *msg)
{
	struct mtk_venc *venc = dev_get_drvdata(client->dev);
	struct cmdq_cb_data *data = msg;

	venc->status = data->sta;
	complete(&venc->done);
}

/* The encoder has no working interrupt, only an event for the command engine */
static int mtk_venc_build_packet(struct mtk_venc *venc)
{
	cmdq_pkt_clear_event(&venc->pkt, venc->event);
	cmdq_pkt_write(&venc->pkt, venc->cmdq_reg.subsys, venc->cmdq_reg.offset + VENC_START,
		       VENC_START_FRAME);
	cmdq_pkt_wfe(&venc->pkt, venc->event, true);

	return cmdq_pkt_eoc(&venc->pkt);
}

/* Returns the length of the slice */
static int mtk_venc_run(struct mtk_venc *venc)
{
	int ret;

	writel(1, venc->base + VENC_ENABLE);
	readl(venc->base + VENC_ENABLE);

	reinit_completion(&venc->done);
	dma_sync_single_for_device(venc->cmdq->chan->mbox->dev, venc->pkt.pa_base,
				   venc->pkt.cmd_buf_size, DMA_TO_DEVICE);
	ret = mbox_send_message(venc->cmdq->chan, &venc->pkt);
	if (ret < 0)
		return ret;
	mbox_client_txdone(venc->cmdq->chan, 0);

	if (!wait_for_completion_timeout(&venc->done,
					 msecs_to_jiffies(MTK_VENC_TIMEOUT_MS))) {
		u32 status = readl(venc->base + VENC_IRQ_STATUS);

		mbox_flush(venc->cmdq->chan, USEC_PER_MSEC);
		if (status & VENC_IRQ_BUFFER_FULL) {
			dev_err(venc->dev, "the stream does not fit into the buffer\n");
			return -ENOSPC;
		}
		dev_err(venc->dev, "picture timed out, status %#x\n", status);
		return -ETIMEDOUT;
	}
	if (venc->status)
		return venc->status;

	ret = readl(venc->base + VENC_STREAM_LEN);
	writel(readl(venc->base + VENC_IRQ_STATUS), venc->base + VENC_IRQ_ACK);
	writel(0, venc->base + VENC_ENABLE);

	return ret;
}

/* -----------------------------------------------------------------------------
 * Jobs
 */

static size_t mtk_venc_write_headers(struct mtk_venc_ctx *ctx, u8 *buf)
{
	const struct v4l2_pix_format *input = &ctx->input;
	u32 ycbcr_enc = input->ycbcr_enc ?: V4L2_MAP_YCBCR_ENC_DEFAULT(input->colorspace);
	u32 xfer_func = input->xfer_func ?: V4L2_MAP_XFER_FUNC_DEFAULT(input->colorspace);
	struct mtk_venc_h264_info info = {
		.width = input->width,
		.height = ALIGN(input->height, MTK_VENC_MB_SIZE),
		.crop_width = ctx->crop.width,
		.crop_height = ctx->crop.height,
		.primaries = 2,
		.transfer = 2,
		.matrix = 2,
		.full_range = input->quantization == V4L2_QUANTIZATION_FULL_RANGE,
	};
	size_t len;

	switch (input->colorspace) {
	case V4L2_COLORSPACE_REC709:
	case V4L2_COLORSPACE_SRGB:
	case V4L2_COLORSPACE_JPEG:
		info.primaries = 1;
		break;
	case V4L2_COLORSPACE_SMPTE170M:
		info.primaries = 6;
		break;
	case V4L2_COLORSPACE_BT2020:
		info.primaries = 9;
		break;
	}
	if (xfer_func == V4L2_XFER_FUNC_709)
		info.transfer = 1;
	else if (xfer_func == V4L2_XFER_FUNC_SRGB)
		info.transfer = 13;
	if (ycbcr_enc == V4L2_YCBCR_ENC_709)
		info.matrix = 1;
	else if (ycbcr_enc == V4L2_YCBCR_ENC_601)
		info.matrix = 6;
	else if (ycbcr_enc == V4L2_YCBCR_ENC_BT2020)
		info.matrix = 9;

	info.level = max(ctx->level,
			 mtk_venc_h264_level(input->width, input->height, ctx->rc_config.fps,
					     ctx->rc_config.bitrate));

	/* Zeros are allowed between the units of the stream */
	len = mtk_venc_h264_write_headers(&info, buf);
	memset(buf + len, 0, ALIGN(len, MTK_VENC_STREAM_ALIGN) - len);

	return ALIGN(len, MTK_VENC_STREAM_ALIGN);
}

static int mtk_venc_encode(struct mtk_venc_ctx *ctx, struct vb2_v4l2_buffer *src,
			   struct vb2_v4l2_buffer *dst)
{
	dma_addr_t in = vb2_dma_contig_plane_dma_addr(&src->vb2_buf, 0);
	dma_addr_t out = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);
	size_t out_size = vb2_plane_size(&dst->vb2_buf, 0);
	struct mtk_venc *venc = ctx->venc;
	size_t header_len = 0;
	bool key;
	int ret;
	u8 qp;

	if (xchg(&ctx->force_key, false) || ctx->frame_num >= ctx->gop_size)
		ctx->frame_num = 0;
	key = !ctx->frame_num;

	if (ctx->first || (key && ctx->prepend_headers))
		header_len = mtk_venc_write_headers(ctx, vb2_plane_vaddr(&dst->vb2_buf, 0));
	qp = mtk_venc_rc_start(&ctx->rc, &ctx->rc_config, key,
			       ctx->input.width * ctx->input.height);

	ret = pm_runtime_resume_and_get(venc->dev);
	if (ret)
		return ret;

	mtk_venc_reset(venc);
	mtk_venc_write_constants(venc);
	mtk_venc_write_size(ctx);
	mtk_venc_write_buffers(ctx, in, out + header_len, out_size - header_len);
	mtk_venc_write_picture(ctx, qp);
	ret = mtk_venc_run(venc);
	pm_runtime_put_autosuspend(venc->dev);
	if (ret < 0)
		return ret;

	mtk_venc_rc_done(&ctx->rc, &ctx->rc_config, ret);
	vb2_set_plane_payload(&dst->vb2_buf, 0, header_len + ret);
	dst->flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME);
	dst->flags |= key ? V4L2_BUF_FLAG_KEYFRAME : V4L2_BUF_FLAG_PFRAME;

	if (key)
		ctx->key_id = !ctx->key_id;
	ctx->first = false;
	ctx->cur_ref = !ctx->cur_ref;
	ctx->frame_num++;

	return 0;
}

static void mtk_venc_work(struct work_struct *work)
{
	static const struct v4l2_event eos = { .type = V4L2_EVENT_EOS };
	struct mtk_venc_ctx *ctx = container_of(work, struct mtk_venc_ctx, work);
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;
	struct vb2_v4l2_buffer *src = v4l2_m2m_next_src_buf(m2m_ctx);
	struct vb2_v4l2_buffer *dst = v4l2_m2m_next_dst_buf(m2m_ctx);
	enum vb2_buffer_state state = VB2_BUF_STATE_DONE;

	v4l2_m2m_buf_copy_metadata(src, dst);
	src->sequence = ctx->sequence[0]++;
	dst->sequence = ctx->sequence[1]++;

	if (mtk_venc_encode(ctx, src, dst)) {
		/* The next picture can't build on this one */
		ctx->force_key = true;
		vb2_set_plane_payload(&dst->vb2_buf, 0, 0);
		state = VB2_BUF_STATE_ERROR;
	}

	if (v4l2_m2m_is_last_draining_src_buf(m2m_ctx, src)) {
		dst->flags |= V4L2_BUF_FLAG_LAST;
		v4l2_m2m_mark_stopped(m2m_ctx);
		v4l2_event_queue_fh(&ctx->fh, &eos);
	}

	v4l2_m2m_buf_done_and_job_finish(ctx->venc->m2m_dev, m2m_ctx, state);
}

static void mtk_venc_device_run(void *priv)
{
	struct mtk_venc_ctx *ctx = priv;

	queue_work(ctx->venc->wq, &ctx->work);
}

static const struct v4l2_m2m_ops mtk_venc_m2m_ops = {
	.device_run = mtk_venc_device_run,
};

/* -----------------------------------------------------------------------------
 * Buffer queues
 */

static int mtk_venc_queue_setup(struct vb2_queue *vq, unsigned int *num_buffers,
				unsigned int *num_planes, unsigned int sizes[],
				struct device *alloc_devs[])
{
	const struct v4l2_pix_format *pix = mtk_venc_get_format(vb2_get_drv_priv(vq), vq->type);

	if (*num_planes)
		return sizes[0] < pix->sizeimage ? -EINVAL : 0;

	*num_planes = 1;
	sizes[0] = pix->sizeimage;

	return 0;
}

static int mtk_venc_buf_out_validate(struct vb2_buffer *vb)
{
	to_vb2_v4l2_buffer(vb)->field = V4L2_FIELD_NONE;

	return 0;
}

static int mtk_venc_buf_prepare(struct vb2_buffer *vb)
{
	struct mtk_venc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	const struct v4l2_pix_format *pix = mtk_venc_get_format(ctx, vb->type);

	return vb2_plane_size(vb, 0) < pix->sizeimage ? -EINVAL : 0;
}

static void mtk_venc_buf_queue(struct vb2_buffer *vb)
{
	struct mtk_venc_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);

	if (V4L2_TYPE_IS_CAPTURE(vb->type) && vb2_is_streaming(vb->vb2_queue) &&
	    v4l2_m2m_dst_buf_is_last(ctx->fh.m2m_ctx)) {
		vb2_set_plane_payload(vb, 0, 0);
		vbuf->field = V4L2_FIELD_NONE;
		vbuf->sequence = ctx->sequence[1]++;
		v4l2_m2m_last_buffer_done(ctx->fh.m2m_ctx, vbuf);
		return;
	}

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static void mtk_venc_return_buffers(struct mtk_venc_ctx *ctx, u32 type,
				    enum vb2_buffer_state state)
{
	struct vb2_v4l2_buffer *vbuf;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(type))
			vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vbuf)
			break;
		v4l2_m2m_buf_done(vbuf, state);
	}
}

static int mtk_venc_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct mtk_venc_ctx *ctx = vb2_get_drv_priv(vq);
	int ret;

	v4l2_m2m_update_start_streaming_state(ctx->fh.m2m_ctx, vq);
	ctx->sequence[V4L2_TYPE_IS_CAPTURE(vq->type)] = 0;

	/* A new stream, whichever queue was restarted */
	ctx->first = true;
	ctx->force_key = true;
	mtk_venc_rc_init(&ctx->rc);

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		ret = mtk_venc_alloc_refs(ctx);
		if (ret) {
			mtk_venc_return_buffers(ctx, vq->type, VB2_BUF_STATE_QUEUED);
			return ret;
		}
	}

	return 0;
}

static void mtk_venc_stop_streaming(struct vb2_queue *vq)
{
	static const struct v4l2_event eos = { .type = V4L2_EVENT_EOS };
	struct mtk_venc_ctx *ctx = vb2_get_drv_priv(vq);

	mtk_venc_return_buffers(ctx, vq->type, VB2_BUF_STATE_ERROR);
	v4l2_m2m_update_stop_streaming_state(ctx->fh.m2m_ctx, vq);

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		if (v4l2_m2m_has_stopped(ctx->fh.m2m_ctx))
			v4l2_event_queue_fh(&ctx->fh, &eos);
		mtk_venc_free_refs(ctx);
	}
}

static const struct vb2_ops mtk_venc_vb2_ops = {
	.queue_setup = mtk_venc_queue_setup,
	.buf_out_validate = mtk_venc_buf_out_validate,
	.buf_prepare = mtk_venc_buf_prepare,
	.buf_queue = mtk_venc_buf_queue,
	.start_streaming = mtk_venc_start_streaming,
	.stop_streaming = mtk_venc_stop_streaming,
};

static int mtk_venc_init_queues(void *priv, struct vb2_queue *src_vq, struct vb2_queue *dst_vq)
{
	struct mtk_venc_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	/* No DMABUF: the CPU writes the parameter sets */
	dst_vq->io_modes = VB2_MMAP;

	for (unsigned int i = 0; i < 2; i++) {
		struct vb2_queue *vq = i ? dst_vq : src_vq;

		vq->drv_priv = ctx;
		vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
		vq->ops = &mtk_venc_vb2_ops;
		vq->mem_ops = &vb2_dma_contig_memops;
		vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
		vq->lock = &ctx->venc->lock;
		vq->dev = ctx->venc->dev;
		ret = vb2_queue_init(vq);
		if (ret)
			return ret;
	}

	return 0;
}

/* -----------------------------------------------------------------------------
 * Controls
 */

static int mtk_venc_s_ctrl(struct v4l2_ctrl *ctrl)
{
	/* In the order of the menu */
	static const u8 levels[] = {
		10, 9, 11, 12, 13, 20, 21, 22, 30, 31, 32, 40, 41, 42, 50, 51,
	};
	struct mtk_venc_ctx *ctx = container_of(ctrl->handler, struct mtk_venc_ctx, ctrls);

	switch (ctrl->id) {
	case V4L2_CID_MPEG_VIDEO_BITRATE:
		ctx->rc_config.bitrate = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_BITRATE_MODE:
		ctx->rc_config.constant = ctrl->val == V4L2_MPEG_VIDEO_BITRATE_MODE_CBR;
		break;
	case V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE:
		ctx->rc_config.enable = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP:
		ctx->rc_config.qp_key = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP:
		ctx->rc_config.qp_inter = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_MIN_QP:
		ctx->rc_config.qp_min = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_MAX_QP:
		ctx->rc_config.qp_max = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_GOP_SIZE:
		ctx->gop_size = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME:
		ctx->force_key = true;
		break;
	case V4L2_CID_MPEG_VIDEO_PREPEND_SPSPPS_TO_IDR:
		ctx->prepend_headers = ctrl->val;
		break;
	case V4L2_CID_MPEG_VIDEO_H264_LEVEL:
		ctx->level = levels[ctrl->val];
		break;
	}

	return 0;
}

static const struct v4l2_ctrl_ops mtk_venc_ctrl_ops = {
	.s_ctrl = mtk_venc_s_ctrl,
};

static int mtk_venc_init_ctrls(struct mtk_venc_ctx *ctx)
{
	static const struct {
		u32 id;
		s32 min;
		s32 max;
		s32 def;
	} ctrls[] = {
		{ V4L2_CID_MPEG_VIDEO_BITRATE, 10000, MTK_VENC_MAX_BITRATE,
		  MTK_VENC_DEFAULT_BITRATE },
		{ V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE, 0, 1, 1 },
		{ V4L2_CID_MPEG_VIDEO_H264_I_FRAME_QP, 0, MTK_VENC_QP_MAX, 28 },
		{ V4L2_CID_MPEG_VIDEO_H264_P_FRAME_QP, 0, MTK_VENC_QP_MAX, 30 },
		{ V4L2_CID_MPEG_VIDEO_H264_MIN_QP, 0, MTK_VENC_QP_MAX, 10 },
		{ V4L2_CID_MPEG_VIDEO_H264_MAX_QP, 0, MTK_VENC_QP_MAX, MTK_VENC_QP_MAX },
		{ V4L2_CID_MPEG_VIDEO_GOP_SIZE, 1, MTK_VENC_MAX_GOP, MTK_VENC_DEFAULT_GOP },
		{ V4L2_CID_MPEG_VIDEO_B_FRAMES, 0, 0, 0 },
		{ V4L2_CID_MPEG_VIDEO_PREPEND_SPSPPS_TO_IDR, 0, 1, 1 },
		{ V4L2_CID_MIN_BUFFERS_FOR_OUTPUT, 1, 1, 1 },
	};
	struct v4l2_ctrl_handler *hdl = &ctx->ctrls;

	v4l2_ctrl_handler_init(hdl, ARRAY_SIZE(ctrls) + 5);

	for (unsigned int i = 0; i < ARRAY_SIZE(ctrls); i++)
		v4l2_ctrl_new_std(hdl, &mtk_venc_ctrl_ops, ctrls[i].id, ctrls[i].min,
				  ctrls[i].max, 1, ctrls[i].def);
	v4l2_ctrl_new_std(hdl, &mtk_venc_ctrl_ops, V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME,
			  0, 0, 0, 0);
	v4l2_ctrl_new_std_menu(hdl, &mtk_venc_ctrl_ops, V4L2_CID_MPEG_VIDEO_BITRATE_MODE,
			       V4L2_MPEG_VIDEO_BITRATE_MODE_CBR, 0,
			       V4L2_MPEG_VIDEO_BITRATE_MODE_VBR);
	v4l2_ctrl_new_std_menu(hdl, &mtk_venc_ctrl_ops, V4L2_CID_MPEG_VIDEO_HEADER_MODE,
			       V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME,
			       ~BIT(V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME),
			       V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME);
	v4l2_ctrl_new_std_menu(hdl, &mtk_venc_ctrl_ops, V4L2_CID_MPEG_VIDEO_H264_PROFILE,
			       V4L2_MPEG_VIDEO_H264_PROFILE_HIGH,
			       ~BIT(V4L2_MPEG_VIDEO_H264_PROFILE_HIGH),
			       V4L2_MPEG_VIDEO_H264_PROFILE_HIGH);
	/* The lowest level to declare. It is raised if the stream needs more. */
	v4l2_ctrl_new_std_menu(hdl, &mtk_venc_ctrl_ops, V4L2_CID_MPEG_VIDEO_H264_LEVEL,
			       V4L2_MPEG_VIDEO_H264_LEVEL_5_1,
			       BIT(V4L2_MPEG_VIDEO_H264_LEVEL_1B),
			       V4L2_MPEG_VIDEO_H264_LEVEL_1_0);

	if (hdl->error)
		return hdl->error;
	ctx->fh.ctrl_handler = hdl;

	return v4l2_ctrl_handler_setup(hdl);
}

/* -----------------------------------------------------------------------------
 * Ioctls
 */

static void mtk_venc_try_input(struct v4l2_pix_format *pix)
{
	pix->pixelformat = V4L2_PIX_FMT_NV12;
	pix->width = clamp(ALIGN(pix->width, MTK_VENC_MB_SIZE), MTK_VENC_MIN_WIDTH,
			   MTK_VENC_MAX_SIZE);
	pix->height = clamp(ALIGN(pix->height, 2), MTK_VENC_MIN_HEIGHT, MTK_VENC_MAX_SIZE);
	pix->bytesperline = clamp(ALIGN(pix->bytesperline, MTK_VENC_STRIDE_ALIGN),
				  ALIGN(pix->width, MTK_VENC_STRIDE_ALIGN),
				  MTK_VENC_MAX_STRIDE);
	pix->sizeimage = pix->bytesperline * pix->height * 3 / 2;
	pix->field = V4L2_FIELD_NONE;
	if (pix->colorspace == V4L2_COLORSPACE_DEFAULT) {
		pix->colorspace = V4L2_COLORSPACE_REC709;
		pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
		pix->quantization = V4L2_QUANTIZATION_DEFAULT;
		pix->xfer_func = V4L2_XFER_FUNC_DEFAULT;
	}
}

/* The stream has the size and colours of the input */
static void mtk_venc_try_stream(struct mtk_venc_ctx *ctx, struct v4l2_pix_format *pix)
{
	const struct v4l2_pix_format *input = &ctx->input;
	u32 min_size = PAGE_ALIGN(input->width * ALIGN(input->height, MTK_VENC_MB_SIZE) * 3 / 2);

	pix->pixelformat = V4L2_PIX_FMT_H264;
	pix->width = input->width;
	pix->height = ALIGN(input->height, MTK_VENC_MB_SIZE);
	pix->bytesperline = 0;
	pix->sizeimage = clamp(pix->sizeimage, min_size, SZ_16M);
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = input->colorspace;
	pix->ycbcr_enc = input->ycbcr_enc;
	pix->quantization = input->quantization;
	pix->xfer_func = input->xfer_func;
}

static int mtk_venc_querycap(struct file *file, void *priv, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "mtk-venc", sizeof(cap->driver));
	strscpy(cap->card, "MediaTek video encoder", sizeof(cap->card));

	return 0;
}

static int mtk_venc_enum_input(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_NV12;

	return 0;
}

static int mtk_venc_enum_stream(struct file *file, void *priv, struct v4l2_fmtdesc *f)
{
	if (f->index)
		return -EINVAL;
	f->pixelformat = V4L2_PIX_FMT_H264;

	return 0;
}

static int mtk_venc_enum_framesizes(struct file *file, void *priv,
				    struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index || (fsize->pixel_format != V4L2_PIX_FMT_NV12 &&
			     fsize->pixel_format != V4L2_PIX_FMT_H264))
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = MTK_VENC_MIN_WIDTH;
	fsize->stepwise.max_width = MTK_VENC_MAX_SIZE;
	fsize->stepwise.step_width = 2;
	fsize->stepwise.min_height = MTK_VENC_MIN_HEIGHT;
	fsize->stepwise.max_height = MTK_VENC_MAX_SIZE;
	fsize->stepwise.step_height = 2;

	return 0;
}

static int mtk_venc_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	f->fmt.pix = *mtk_venc_get_format(file_to_ctx(file), f->type);

	return 0;
}

static int mtk_venc_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	if (V4L2_TYPE_IS_OUTPUT(f->type))
		mtk_venc_try_input(&f->fmt.pix);
	else
		mtk_venc_try_stream(file_to_ctx(file), &f->fmt.pix);

	return 0;
}

static int mtk_venc_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct mtk_venc_ctx *ctx = file_to_ctx(file);
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;
	u32 width = f->fmt.pix.width;

	if (vb2_is_busy(v4l2_m2m_get_vq(m2m_ctx, f->type)))
		return -EBUSY;
	/* The size of the input is the size of the stream */
	if (V4L2_TYPE_IS_OUTPUT(f->type) && vb2_is_busy(v4l2_m2m_get_dst_vq(m2m_ctx)))
		return -EBUSY;

	mtk_venc_try_fmt(file, priv, f);
	*mtk_venc_get_format(ctx, f->type) = f->fmt.pix;

	if (V4L2_TYPE_IS_OUTPUT(f->type)) {
		ctx->crop = (struct v4l2_rect){
			.width = clamp(ALIGN(width, 2), MTK_VENC_MIN_WIDTH, f->fmt.pix.width),
			.height = f->fmt.pix.height,
		};
		mtk_venc_try_stream(ctx, &ctx->stream);
	}

	return 0;
}

static int mtk_venc_g_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct mtk_venc_ctx *ctx = file_to_ctx(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;

	switch (s->target) {
	case V4L2_SEL_TGT_CROP:
		s->r = ctx->crop;
		return 0;
	case V4L2_SEL_TGT_CROP_DEFAULT:
	case V4L2_SEL_TGT_CROP_BOUNDS:
		s->r = (struct v4l2_rect){
			.width = ctx->input.width,
			.height = ctx->input.height,
		};
		return 0;
	}

	return -EINVAL;
}

static int mtk_venc_s_selection(struct file *file, void *priv, struct v4l2_selection *s)
{
	struct mtk_venc_ctx *ctx = file_to_ctx(file);

	if (s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT || s->target != V4L2_SEL_TGT_CROP)
		return -EINVAL;
	if (vb2_is_streaming(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;

	/* Only at the right and the bottom, and less than a macroblock */
	s->r.left = 0;
	s->r.top = 0;
	s->r.width = clamp(ALIGN(s->r.width, 2), ctx->input.width - MTK_VENC_MB_SIZE + 2,
			   ctx->input.width);
	s->r.height = clamp(ALIGN(s->r.height, 2), ctx->input.height - MTK_VENC_MB_SIZE + 2,
			    ctx->input.height);
	ctx->crop = s->r;

	return 0;
}

static int mtk_venc_g_parm(struct file *file, void *priv, struct v4l2_streamparm *parm)
{
	struct mtk_venc_ctx *ctx = file_to_ctx(file);

	if (parm->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;

	parm->parm.output.capability = V4L2_CAP_TIMEPERFRAME;
	parm->parm.output.timeperframe = ctx->interval;

	return 0;
}

static int mtk_venc_s_parm(struct file *file, void *priv, struct v4l2_streamparm *parm)
{
	struct v4l2_fract *interval = &parm->parm.output.timeperframe;
	struct mtk_venc_ctx *ctx = file_to_ctx(file);

	if (parm->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;

	if (!interval->numerator || !interval->denominator)
		*interval = (struct v4l2_fract){ 1, MTK_VENC_DEFAULT_FPS };
	ctx->interval = *interval;
	ctx->rc_config.fps = clamp(DIV_ROUND_CLOSEST(interval->denominator, interval->numerator),
				   1U, MTK_VENC_MAX_FPS);

	return mtk_venc_g_parm(file, priv, parm);
}

static int mtk_venc_subscribe_event(struct v4l2_fh *fh, const struct v4l2_event_subscription *sub)
{
	if (sub->type == V4L2_EVENT_EOS)
		return v4l2_event_subscribe(fh, sub, 0, NULL);

	return v4l2_ctrl_subscribe_event(fh, sub);
}

static int mtk_venc_encoder_cmd(struct file *file, void *priv, struct v4l2_encoder_cmd *ec)
{
	static const struct v4l2_event eos = { .type = V4L2_EVENT_EOS };
	struct mtk_venc_ctx *ctx = file_to_ctx(file);
	struct v4l2_m2m_ctx *m2m_ctx = ctx->fh.m2m_ctx;
	int ret;

	ret = v4l2_m2m_ioctl_try_encoder_cmd(file, priv, ec);
	if (ret)
		return ret;
	if (!vb2_is_streaming(v4l2_m2m_get_src_vq(m2m_ctx)) ||
	    !vb2_is_streaming(v4l2_m2m_get_dst_vq(m2m_ctx)))
		return 0;

	ret = v4l2_m2m_ioctl_encoder_cmd(file, priv, ec);
	if (ret)
		return ret;

	if (ec->cmd == V4L2_ENC_CMD_STOP && v4l2_m2m_has_stopped(m2m_ctx))
		v4l2_event_queue_fh(&ctx->fh, &eos);
	if (ec->cmd == V4L2_ENC_CMD_START && v4l2_m2m_has_stopped(m2m_ctx))
		vb2_clear_last_buffer_dequeued(v4l2_m2m_get_dst_vq(m2m_ctx));

	return 0;
}

static const struct v4l2_ioctl_ops mtk_venc_ioctl_ops = {
	.vidioc_querycap = mtk_venc_querycap,
	.vidioc_enum_fmt_vid_out = mtk_venc_enum_input,
	.vidioc_enum_fmt_vid_cap = mtk_venc_enum_stream,
	.vidioc_enum_framesizes = mtk_venc_enum_framesizes,
	.vidioc_g_fmt_vid_out = mtk_venc_g_fmt,
	.vidioc_g_fmt_vid_cap = mtk_venc_g_fmt,
	.vidioc_try_fmt_vid_out = mtk_venc_try_fmt,
	.vidioc_try_fmt_vid_cap = mtk_venc_try_fmt,
	.vidioc_s_fmt_vid_out = mtk_venc_s_fmt,
	.vidioc_s_fmt_vid_cap = mtk_venc_s_fmt,
	.vidioc_g_selection = mtk_venc_g_selection,
	.vidioc_s_selection = mtk_venc_s_selection,
	.vidioc_g_parm = mtk_venc_g_parm,
	.vidioc_s_parm = mtk_venc_s_parm,

	.vidioc_reqbufs = v4l2_m2m_ioctl_reqbufs,
	.vidioc_create_bufs = v4l2_m2m_ioctl_create_bufs,
	.vidioc_querybuf = v4l2_m2m_ioctl_querybuf,
	.vidioc_prepare_buf = v4l2_m2m_ioctl_prepare_buf,
	.vidioc_qbuf = v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf = v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf = v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon = v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff = v4l2_m2m_ioctl_streamoff,
	.vidioc_try_encoder_cmd = v4l2_m2m_ioctl_try_encoder_cmd,
	.vidioc_encoder_cmd = mtk_venc_encoder_cmd,

	.vidioc_subscribe_event = mtk_venc_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static int mtk_venc_open(struct file *file)
{
	struct mtk_venc *venc = video_drvdata(file);
	struct mtk_venc_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;
	ctx->venc = venc;
	INIT_WORK(&ctx->work, mtk_venc_work);
	v4l2_fh_init(&ctx->fh, &venc->vdev);

	ctx->interval = (struct v4l2_fract){ 1, MTK_VENC_DEFAULT_FPS };
	ctx->rc_config.fps = MTK_VENC_DEFAULT_FPS;
	mtk_venc_try_input(&ctx->input);
	mtk_venc_try_stream(ctx, &ctx->stream);
	ctx->crop.width = ctx->input.width;
	ctx->crop.height = ctx->input.height;

	ret = mtk_venc_init_ctrls(ctx);
	if (ret)
		goto err_free;

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(venc->m2m_dev, ctx, mtk_venc_init_queues);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_free;
	}
	v4l2_fh_add(&ctx->fh, file);

	return 0;

err_free:
	v4l2_ctrl_handler_free(&ctx->ctrls);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);
	return ret;
}

static int mtk_venc_release(struct file *file)
{
	struct mtk_venc_ctx *ctx = file_to_ctx(file);

	scoped_guard(mutex, &ctx->venc->lock)
		v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	v4l2_ctrl_handler_free(&ctx->ctrls);
	v4l2_fh_del(&ctx->fh, file);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);

	return 0;
}

static const struct v4l2_file_operations mtk_venc_fops = {
	.owner = THIS_MODULE,
	.open = mtk_venc_open,
	.release = mtk_venc_release,
	.poll = v4l2_m2m_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = v4l2_m2m_fop_mmap,
};

/* -----------------------------------------------------------------------------
 * Driver
 */

static int mtk_venc_runtime_suspend(struct device *dev)
{
	struct mtk_venc *venc = dev_get_drvdata(dev);

	clk_bulk_disable_unprepare(venc->num_clks, venc->clks);

	return 0;
}

static int mtk_venc_runtime_resume(struct device *dev)
{
	struct mtk_venc *venc = dev_get_drvdata(dev);

	return clk_bulk_prepare_enable(venc->num_clks, venc->clks);
}

static int mtk_venc_register(struct mtk_venc *venc)
{
	struct video_device *vdev = &venc->vdev;
	int ret;

	ret = v4l2_device_register(venc->dev, &venc->v4l2_dev);
	if (ret)
		return ret;

	venc->m2m_dev = v4l2_m2m_init(&mtk_venc_m2m_ops);
	if (IS_ERR(venc->m2m_dev)) {
		ret = PTR_ERR(venc->m2m_dev);
		goto err_unregister;
	}

	strscpy(vdev->name, "mtk-venc", sizeof(vdev->name));
	vdev->fops = &mtk_venc_fops;
	vdev->ioctl_ops = &mtk_venc_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->lock = &venc->lock;
	vdev->v4l2_dev = &venc->v4l2_dev;
	vdev->vfl_dir = VFL_DIR_M2M;
	vdev->device_caps = V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING;
	video_set_drvdata(vdev, venc);
	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_release;

	return 0;

err_release:
	v4l2_m2m_release(venc->m2m_dev);
err_unregister:
	v4l2_device_unregister(&venc->v4l2_dev);
	return ret;
}

static int mtk_venc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_venc *venc;
	int ret;

	venc = devm_kzalloc_obj(dev, *venc);
	if (!venc)
		return -ENOMEM;
	venc->dev = dev;
	platform_set_drvdata(pdev, venc);
	init_completion(&venc->done);
	ret = devm_mutex_init(dev, &venc->lock);
	if (ret)
		return ret;

	venc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(venc->base))
		return PTR_ERR(venc->base);

	venc->num_clks = devm_clk_bulk_get_all(dev, &venc->clks);
	if (venc->num_clks < 0)
		return dev_err_probe(dev, venc->num_clks, "failed to get the clocks\n");

	ret = cmdq_dev_get_client_reg(dev, &venc->cmdq_reg, 0);
	if (ret)
		return ret;
	ret = device_property_read_u32(dev, "mediatek,gce-events", &venc->event);
	if (ret)
		return dev_err_probe(dev, ret, "no done event\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(34));
	if (ret)
		return ret;
	vb2_dma_contig_set_max_seg_size(dev, UINT_MAX);

	pm_runtime_set_autosuspend_delay(dev, MTK_VENC_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	venc->wq = devm_alloc_ordered_workqueue(dev, "mtk-venc", WQ_HIGHPRI);
	if (!venc->wq)
		return -ENOMEM;

	venc->cmdq = cmdq_mbox_create(dev, 0);
	if (IS_ERR(venc->cmdq))
		return dev_err_probe(dev, PTR_ERR(venc->cmdq),
				     "failed to get the command engine\n");
	venc->cmdq->client.rx_callback = mtk_venc_cmdq_callback;

	ret = cmdq_pkt_create(venc->cmdq, &venc->pkt, MTK_VENC_PACKET_SIZE);
	if (ret)
		goto err_mbox_destroy;
	ret = mtk_venc_build_packet(venc);
	if (ret)
		goto err_pkt_destroy;

	ret = mtk_venc_register(venc);
	if (ret)
		goto err_pkt_destroy;

	return 0;

err_pkt_destroy:
	cmdq_pkt_destroy(venc->cmdq, &venc->pkt);
err_mbox_destroy:
	cmdq_mbox_destroy(venc->cmdq);
	return ret;
}

static void mtk_venc_remove(struct platform_device *pdev)
{
	struct mtk_venc *venc = platform_get_drvdata(pdev);

	video_unregister_device(&venc->vdev);
	v4l2_m2m_release(venc->m2m_dev);
	v4l2_device_unregister(&venc->v4l2_dev);
	cmdq_pkt_destroy(venc->cmdq, &venc->pkt);
	cmdq_mbox_destroy(venc->cmdq);
}

static DEFINE_RUNTIME_DEV_PM_OPS(mtk_venc_pm_ops, mtk_venc_runtime_suspend,
				 mtk_venc_runtime_resume, NULL);

static const struct of_device_id mtk_venc_of_match[] = {
	{ .compatible = "mediatek,mt6833-venc" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_venc_of_match);

static struct platform_driver mtk_venc_driver = {
	.probe = mtk_venc_probe,
	.remove = mtk_venc_remove,
	.driver = {
		.name = "mtk-venc",
		.of_match_table = mtk_venc_of_match,
		.pm = pm_ptr(&mtk_venc_pm_ops),
	},
};
module_platform_driver(mtk_venc_driver);

MODULE_DESCRIPTION("MediaTek MT6833 H.264 encoder driver");
MODULE_LICENSE("GPL");
