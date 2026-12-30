// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6833 CAMSV driver
 *
 * A CAMSV unit writes one of the receiver's streams to memory as it is. The
 * rear camera's sensor sends the pixels of its phase detection in a stream of
 * their own.
 */

#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>

#include <media/media-entity.h>
#include <media/v4l2-async.h>
#include <media/v4l2-dev.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#define CAMSV_MODULE_EN			0x0010
#define CAMSV_MODULE_EN_ALL		(BIT(0) | BIT(2) | BIT(4))	/* TG, PACK, IMGO */
#define CAMSV_FMT_SEL			0x0014
#define CAMSV_FMT_SEL_RAW10		1
#define CAMSV_INT_EN			0x0018
#define CAMSV_INT_STATUS		0x001c
#define CAMSV_INT_TG_ERR		BIT(4)
#define CAMSV_INT_TG_GRAB_ERR		BIT(5)
#define CAMSV_INT_SOF			BIT(6)
#define CAMSV_INT_FRAME_DONE		BIT(12)
#define CAMSV_INT_DMA_ERR		GENMASK(17, 16)
#define CAMSV_SW_CTL			0x0020
#define CAMSV_SW_CTL_RESET_TRIGGER	BIT(0)
#define CAMSV_SW_CTL_RESET_DONE		BIT(1)
#define CAMSV_SW_CTL_RESET		BIT(2)
#define CAMSV_CLK_EN			0x0030
#define CAMSV_CLK_EN_ALL		(BIT(15) | GENMASK(2, 0))
#define CAMSV_PACK_CFG			0x004c
#define CAMSV_PACK_CFG_MODE		GENMASK(4, 0)
#define CAMSV_PACK_CFG_RAW10_16BIT	13
#define CAMSV_TG_SEN_MODE		0x0130
#define CAMSV_TG_SEN_MODE_EN		BIT(0)
#define CAMSV_TG_VF_CON			0x0134
#define CAMSV_TG_VF_CON_EN		BIT(0)
#define CAMSV_TG_GRAB_PXL		0x0138
#define CAMSV_TG_GRAB_LIN		0x013c
#define CAMSV_TG_GRAB_END		GENMASK(31, 16)
#define CAMSV_TG_PATH_CFG		0x0148
#define CAMSV_TG_PATH_CFG_DEFAULT	0x1000
#define CAMSV_TG_STATE			0x016c
#define CAMSV_IMGO_BASE			0x0420
#define CAMSV_IMGO_OFFSET		0x0428
#define CAMSV_IMGO_XSIZE		0x0430
#define CAMSV_IMGO_YSIZE		0x0434
#define CAMSV_IMGO_STRIDE		0x0438
/* The bytes per write, minus one. A pixel has two and comes alone. */
#define CAMSV_IMGO_STRIDE_BUS		(BIT(27) | FIELD_PREP(GENMASK(18, 16), 1))
#define CAMSV_IMGO_CON			0x043c
#define CAMSV_IMGO_CON2			0x0440
#define CAMSV_IMGO_CON3			0x0444
#define CAMSV_IMGO_CROP			0x0448
#define CAMSV_DMA_EN			0x0800
#define CAMSV_DMA_EN_IMGO		BIT(0)
#define CAMSV_IMGO_HEADER_BASE		0x0804
#define CAMSV_FBC_IMGO_CTL1		0x0a00

#define CAMSV_WIDTH_ALIGN		16
#define CAMSV_MAX_WIDTH			4096
#define CAMSV_MAX_HEIGHT		4096

enum {
	MTK_CAMSV_PAD_SINK,
	MTK_CAMSV_PAD_SOURCE,
	MTK_CAMSV_NUM_PADS,
};

struct mtk_camsv_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
	dma_addr_t addr;
};

struct mtk_camsv {
	struct device *dev;
	void __iomem *base;
	struct clk_bulk_data *clks;
	int num_clks;
	int irq;

	struct v4l2_subdev sd;
	struct media_pad pads[MTK_CAMSV_NUM_PADS];

	struct video_device vdev;
	struct media_pad vdev_pad;
	struct v4l2_pix_format pix;
	struct vb2_queue queue;
	struct mutex lock;	/* Protects the queue and the video device */

	spinlock_t irq_lock;	/* Protects the fields below */
	struct list_head buffers;
	struct mtk_camsv_buffer *active;
	struct mtk_camsv_buffer *next;
	u32 sequence;

	/* For frames without a buffer */
	void *spare;
	dma_addr_t spare_addr;
};

static u32 mtk_camsv_read(struct mtk_camsv *camsv, u32 reg)
{
	return readl(camsv->base + reg);
}

static void mtk_camsv_write(struct mtk_camsv *camsv, u32 reg, u32 val)
{
	writel(val, camsv->base + reg);
}

/* -----------------------------------------------------------------------------
 * Hardware
 */

static int mtk_camsv_reset(struct mtk_camsv *camsv)
{
	u32 val;
	int ret;

	mtk_camsv_write(camsv, CAMSV_SW_CTL, 0);
	mtk_camsv_write(camsv, CAMSV_SW_CTL, CAMSV_SW_CTL_RESET_TRIGGER);
	ret = readl_poll_timeout(camsv->base + CAMSV_SW_CTL, val,
				 val & CAMSV_SW_CTL_RESET_DONE, 10, 10000);
	mtk_camsv_write(camsv, CAMSV_SW_CTL, CAMSV_SW_CTL_RESET);
	mtk_camsv_write(camsv, CAMSV_SW_CTL, 0);
	if (ret)
		dev_err(camsv->dev, "reset timed out\n");

	return ret;
}

static void mtk_camsv_setup(struct mtk_camsv *camsv, const struct v4l2_mbus_framefmt *fmt)
{
	const struct v4l2_pix_format *pix = &camsv->pix;

	mtk_camsv_write(camsv, CAMSV_CLK_EN, CAMSV_CLK_EN_ALL);
	/* The double buffering stays off, it loses the buffer's address */
	mtk_camsv_write(camsv, CAMSV_MODULE_EN, CAMSV_MODULE_EN_ALL);
	mtk_camsv_write(camsv, CAMSV_FMT_SEL, CAMSV_FMT_SEL_RAW10);
	mtk_camsv_write(camsv, CAMSV_PACK_CFG,
			FIELD_PREP(CAMSV_PACK_CFG_MODE, CAMSV_PACK_CFG_RAW10_16BIT));

	mtk_camsv_write(camsv, CAMSV_TG_SEN_MODE, 0);
	mtk_camsv_write(camsv, CAMSV_TG_GRAB_PXL, FIELD_PREP(CAMSV_TG_GRAB_END, fmt->width));
	mtk_camsv_write(camsv, CAMSV_TG_GRAB_LIN, FIELD_PREP(CAMSV_TG_GRAB_END, fmt->height));
	mtk_camsv_write(camsv, CAMSV_TG_PATH_CFG, CAMSV_TG_PATH_CFG_DEFAULT);

	mtk_camsv_write(camsv, CAMSV_IMGO_OFFSET, 0);
	mtk_camsv_write(camsv, CAMSV_IMGO_XSIZE, pix->width * 2 - 1);
	mtk_camsv_write(camsv, CAMSV_IMGO_YSIZE, pix->height - 1);
	mtk_camsv_write(camsv, CAMSV_IMGO_STRIDE, CAMSV_IMGO_STRIDE_BUS | pix->bytesperline);
	mtk_camsv_write(camsv, CAMSV_IMGO_CON, 0x80000080);
	mtk_camsv_write(camsv, CAMSV_IMGO_CON2, 0x00400030);
	mtk_camsv_write(camsv, CAMSV_IMGO_CON3, 0x00200010);
	mtk_camsv_write(camsv, CAMSV_IMGO_CROP, 0);
	/* A record per frame that nobody reads */
	mtk_camsv_write(camsv, CAMSV_IMGO_HEADER_BASE, lower_32_bits(camsv->spare_addr));
	mtk_camsv_write(camsv, CAMSV_FBC_IMGO_CTL1, 0);
	mtk_camsv_write(camsv, CAMSV_DMA_EN, CAMSV_DMA_EN_IMGO);
}

/* The address counts from the next frame on. Call with irq_lock held. */
static void mtk_camsv_queue_next(struct mtk_camsv *camsv)
{
	camsv->next = list_first_entry_or_null(&camsv->buffers, struct mtk_camsv_buffer, list);
	if (camsv->next)
		list_del(&camsv->next->list);

	mtk_camsv_write(camsv, CAMSV_IMGO_BASE,
			lower_32_bits(camsv->next ? camsv->next->addr : camsv->spare_addr));
}

static void mtk_camsv_frame_done(struct mtk_camsv *camsv)
{
	struct mtk_camsv_buffer *buf = camsv->active;

	if (buf) {
		buf->vb.sequence = camsv->sequence;
		buf->vb.field = V4L2_FIELD_NONE;
		buf->vb.vb2_buf.timestamp = ktime_get_ns();
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_DONE);
		camsv->active = NULL;
	}
	camsv->sequence++;
}

static irqreturn_t mtk_camsv_irq(int irq, void *data)
{
	struct mtk_camsv *camsv = data;
	u32 status;

	/* Reading clears it */
	status = mtk_camsv_read(camsv, CAMSV_INT_STATUS);
	if (!status)
		return IRQ_NONE;

	if (status & (CAMSV_INT_TG_ERR | CAMSV_INT_TG_GRAB_ERR | CAMSV_INT_DMA_ERR))
		dev_err_ratelimited(camsv->dev, "error: status %#x, state %#x\n",
				    status, mtk_camsv_read(camsv, CAMSV_TG_STATE));

	guard(spinlock)(&camsv->irq_lock);

	if (status & CAMSV_INT_FRAME_DONE)
		mtk_camsv_frame_done(camsv);
	if (status & CAMSV_INT_SOF) {
		/* The last frame did not finish */
		if (camsv->active)
			list_add(&camsv->active->list, &camsv->buffers);
		camsv->active = camsv->next;
		mtk_camsv_queue_next(camsv);
	}

	return IRQ_HANDLED;
}

/* -----------------------------------------------------------------------------
 * Subdevice
 */

static struct mtk_camsv *sd_to_mtk_camsv(struct v4l2_subdev *sd)
{
	return container_of(sd, struct mtk_camsv, sd);
}

static int mtk_camsv_enable_streams(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				    u32 pad, u64 streams_mask)
{
	struct mtk_camsv *camsv = sd_to_mtk_camsv(sd);
	struct media_pad *remote;
	int ret;

	remote = media_pad_remote_pad_first(&camsv->pads[MTK_CAMSV_PAD_SINK]);
	if (!remote)
		return -ENOLINK;

	ret = mtk_camsv_reset(camsv);
	if (ret)
		return ret;

	mtk_camsv_setup(camsv, v4l2_subdev_state_get_format(state, MTK_CAMSV_PAD_SINK));
	scoped_guard(spinlock_irq, &camsv->irq_lock) {
		camsv->sequence = 0;
		mtk_camsv_queue_next(camsv);
	}

	mtk_camsv_read(camsv, CAMSV_INT_STATUS);
	mtk_camsv_write(camsv, CAMSV_INT_EN,
			CAMSV_INT_SOF | CAMSV_INT_FRAME_DONE | CAMSV_INT_TG_ERR |
			CAMSV_INT_TG_GRAB_ERR | CAMSV_INT_DMA_ERR);
	mtk_camsv_write(camsv, CAMSV_TG_SEN_MODE, CAMSV_TG_SEN_MODE_EN);
	mtk_camsv_write(camsv, CAMSV_TG_VF_CON, CAMSV_TG_VF_CON_EN);

	ret = v4l2_subdev_enable_streams(media_entity_to_v4l2_subdev(remote->entity),
					 remote->index, BIT(0));
	if (ret) {
		mtk_camsv_write(camsv, CAMSV_TG_VF_CON, 0);
		mtk_camsv_write(camsv, CAMSV_INT_EN, 0);
	}

	return ret;
}

static int mtk_camsv_disable_streams(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				     u32 pad, u64 streams_mask)
{
	struct mtk_camsv *camsv = sd_to_mtk_camsv(sd);
	struct media_pad *remote;

	mtk_camsv_write(camsv, CAMSV_TG_VF_CON, 0);
	mtk_camsv_write(camsv, CAMSV_TG_SEN_MODE, 0);
	mtk_camsv_write(camsv, CAMSV_INT_EN, 0);
	mtk_camsv_write(camsv, CAMSV_DMA_EN, 0);
	mtk_camsv_reset(camsv);

	remote = media_pad_remote_pad_first(&camsv->pads[MTK_CAMSV_PAD_SINK]);
	if (!remote)
		return 0;

	return v4l2_subdev_disable_streams(media_entity_to_v4l2_subdev(remote->entity),
					   remote->index, BIT(0));
}

static int mtk_camsv_enum_mbus_code(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				    struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;

	code->code = MEDIA_BUS_FMT_Y10_1X10;

	return 0;
}

static int mtk_camsv_set_pad_fmt(struct v4l2_subdev *sd, const struct v4l2_subdev_client_info *ci,
				 struct v4l2_subdev_state *state, struct v4l2_subdev_format *format)
{
	struct v4l2_mbus_framefmt *fmt = &format->format;

	if (format->pad == MTK_CAMSV_PAD_SOURCE)
		return v4l2_subdev_get_fmt(sd, state, format);

	if (format->which == V4L2_SUBDEV_FORMAT_ACTIVE && v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	*fmt = (struct v4l2_mbus_framefmt) {
		.width = clamp(ALIGN(fmt->width, CAMSV_WIDTH_ALIGN), CAMSV_WIDTH_ALIGN,
			       CAMSV_MAX_WIDTH),
		.height = clamp(fmt->height, 1, CAMSV_MAX_HEIGHT),
		.code = MEDIA_BUS_FMT_Y10_1X10,
		.field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_RAW,
	};
	*v4l2_subdev_state_get_format(state, MTK_CAMSV_PAD_SINK) = *fmt;
	*v4l2_subdev_state_get_format(state, MTK_CAMSV_PAD_SOURCE) = *fmt;

	return 0;
}

static int mtk_camsv_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
	struct v4l2_subdev_format format = {
		.which = V4L2_SUBDEV_FORMAT_TRY,
		.format = { .width = 496, .height = 1496 },
	};

	return mtk_camsv_set_pad_fmt(sd, NULL, state, &format);
}

static const struct v4l2_subdev_pad_ops mtk_camsv_pad_ops = {
	.enum_mbus_code = mtk_camsv_enum_mbus_code,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = mtk_camsv_set_pad_fmt,
	.link_validate = v4l2_subdev_link_validate_default,
	.enable_streams = mtk_camsv_enable_streams,
	.disable_streams = mtk_camsv_disable_streams,
};

static const struct v4l2_subdev_ops mtk_camsv_subdev_ops = {
	.pad = &mtk_camsv_pad_ops,
};

static const struct media_entity_operations mtk_camsv_subdev_media_ops = {
	.link_validate = v4l2_subdev_link_validate,
	.get_fwnode_pad = v4l2_subdev_get_fwnode_pad_1_to_1,
};

/* -----------------------------------------------------------------------------
 * Video device
 */

static struct mtk_camsv_buffer *to_mtk_camsv_buffer(struct vb2_buffer *vb)
{
	return container_of(to_vb2_v4l2_buffer(vb), struct mtk_camsv_buffer, vb);
}

static int mtk_camsv_queue_setup(struct vb2_queue *vq, unsigned int *num_buffers,
				 unsigned int *num_planes, unsigned int sizes[],
				 struct device *alloc_devs[])
{
	struct mtk_camsv *camsv = vb2_get_drv_priv(vq);

	if (*num_planes)
		return sizes[0] < camsv->pix.sizeimage ? -EINVAL : 0;

	*num_planes = 1;
	sizes[0] = camsv->pix.sizeimage;

	return 0;
}

static int mtk_camsv_buf_prepare(struct vb2_buffer *vb)
{
	struct mtk_camsv *camsv = vb2_get_drv_priv(vb->vb2_queue);

	if (vb2_plane_size(vb, 0) < camsv->pix.sizeimage)
		return -EINVAL;

	vb2_set_plane_payload(vb, 0, camsv->pix.sizeimage);
	to_mtk_camsv_buffer(vb)->addr = vb2_dma_contig_plane_dma_addr(vb, 0);

	return 0;
}

static void mtk_camsv_buf_queue(struct vb2_buffer *vb)
{
	struct mtk_camsv *camsv = vb2_get_drv_priv(vb->vb2_queue);

	guard(spinlock_irqsave)(&camsv->irq_lock);
	list_add_tail(&to_mtk_camsv_buffer(vb)->list, &camsv->buffers);
}

static void mtk_camsv_return_buffers(struct mtk_camsv *camsv, enum vb2_buffer_state state)
{
	struct mtk_camsv_buffer *buf, *tmp;

	guard(spinlock_irqsave)(&camsv->irq_lock);

	if (camsv->active)
		list_add(&camsv->active->list, &camsv->buffers);
	if (camsv->next)
		list_add(&camsv->next->list, &camsv->buffers);
	camsv->active = NULL;
	camsv->next = NULL;

	list_for_each_entry_safe(buf, tmp, &camsv->buffers, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
}

static int mtk_camsv_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct mtk_camsv *camsv = vb2_get_drv_priv(vq);
	struct media_pipeline *pipe;
	int ret;

	/* The stream comes along with the picture's, which has to run already */
	pipe = video_device_pipeline(&camsv->vdev);
	if (!pipe) {
		ret = -EPIPE;
		goto err_return_buffers;
	}

	ret = video_device_pipeline_start(&camsv->vdev, pipe);
	if (ret)
		goto err_return_buffers;

	camsv->spare = dma_alloc_coherent(camsv->dev, camsv->pix.sizeimage,
					  &camsv->spare_addr, GFP_KERNEL);
	if (!camsv->spare) {
		ret = -ENOMEM;
		goto err_pipeline_stop;
	}

	ret = pm_runtime_resume_and_get(camsv->dev);
	if (ret)
		goto err_free_spare;

	ret = v4l2_subdev_enable_streams(&camsv->sd, MTK_CAMSV_PAD_SOURCE, BIT(0));
	if (ret)
		goto err_rpm_put;

	return 0;

err_rpm_put:
	pm_runtime_put(camsv->dev);
err_free_spare:
	dma_free_coherent(camsv->dev, camsv->pix.sizeimage, camsv->spare, camsv->spare_addr);
err_pipeline_stop:
	video_device_pipeline_stop(&camsv->vdev);
err_return_buffers:
	mtk_camsv_return_buffers(camsv, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void mtk_camsv_stop_streaming(struct vb2_queue *vq)
{
	struct mtk_camsv *camsv = vb2_get_drv_priv(vq);

	v4l2_subdev_disable_streams(&camsv->sd, MTK_CAMSV_PAD_SOURCE, BIT(0));
	synchronize_irq(camsv->irq);
	pm_runtime_put(camsv->dev);
	dma_free_coherent(camsv->dev, camsv->pix.sizeimage, camsv->spare, camsv->spare_addr);
	video_device_pipeline_stop(&camsv->vdev);
	mtk_camsv_return_buffers(camsv, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops mtk_camsv_vb2_ops = {
	.queue_setup = mtk_camsv_queue_setup,
	.buf_prepare = mtk_camsv_buf_prepare,
	.buf_queue = mtk_camsv_buf_queue,
	.start_streaming = mtk_camsv_start_streaming,
	.stop_streaming = mtk_camsv_stop_streaming,
};

static int mtk_camsv_querycap(struct file *file, void *fh, struct v4l2_capability *cap)
{
	strscpy(cap->driver, "mtk-camsv", sizeof(cap->driver));
	strscpy(cap->card, "MediaTek CAMSV", sizeof(cap->card));

	return 0;
}

static int mtk_camsv_enum_fmt(struct file *file, void *fh, struct v4l2_fmtdesc *f)
{
	if (f->index || (f->mbus_code && f->mbus_code != MEDIA_BUS_FMT_Y10_1X10))
		return -EINVAL;

	f->pixelformat = V4L2_PIX_FMT_Y10;

	return 0;
}

static int mtk_camsv_enum_framesizes(struct file *file, void *fh, struct v4l2_frmsizeenum *f)
{
	if (f->index || f->pixel_format != V4L2_PIX_FMT_Y10)
		return -EINVAL;

	f->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	f->stepwise = (struct v4l2_frmsize_stepwise) {
		.min_width = CAMSV_WIDTH_ALIGN,
		.max_width = CAMSV_MAX_WIDTH,
		.step_width = CAMSV_WIDTH_ALIGN,
		.min_height = 1,
		.max_height = CAMSV_MAX_HEIGHT,
		.step_height = 1,
	};

	return 0;
}

static int mtk_camsv_g_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct mtk_camsv *camsv = video_drvdata(file);

	f->fmt.pix = camsv->pix;

	return 0;
}

static int mtk_camsv_try_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct v4l2_pix_format *pix = &f->fmt.pix;

	*pix = (struct v4l2_pix_format) {
		.width = clamp(ALIGN(pix->width, CAMSV_WIDTH_ALIGN), CAMSV_WIDTH_ALIGN,
			       CAMSV_MAX_WIDTH),
		.height = clamp(pix->height, 1, CAMSV_MAX_HEIGHT),
		.pixelformat = V4L2_PIX_FMT_Y10,
		.field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_RAW,
	};
	pix->bytesperline = pix->width * 2;
	pix->sizeimage = pix->bytesperline * pix->height;

	return 0;
}

static int mtk_camsv_s_fmt(struct file *file, void *fh, struct v4l2_format *f)
{
	struct mtk_camsv *camsv = video_drvdata(file);

	if (vb2_is_busy(&camsv->queue))
		return -EBUSY;

	mtk_camsv_try_fmt(file, fh, f);
	camsv->pix = f->fmt.pix;

	return 0;
}

static const struct v4l2_ioctl_ops mtk_camsv_ioctl_ops = {
	.vidioc_querycap = mtk_camsv_querycap,
	.vidioc_enum_fmt_vid_cap = mtk_camsv_enum_fmt,
	.vidioc_enum_framesizes = mtk_camsv_enum_framesizes,
	.vidioc_g_fmt_vid_cap = mtk_camsv_g_fmt,
	.vidioc_s_fmt_vid_cap = mtk_camsv_s_fmt,
	.vidioc_try_fmt_vid_cap = mtk_camsv_try_fmt,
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

static const struct v4l2_file_operations mtk_camsv_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.poll = vb2_fop_poll,
	.unlocked_ioctl = video_ioctl2,
	.mmap = vb2_fop_mmap,
};

static int mtk_camsv_vdev_link_validate(struct media_link *link)
{
	struct video_device *vdev = media_entity_to_video_device(link->sink->entity);
	struct mtk_camsv *camsv = video_get_drvdata(vdev);
	const struct v4l2_mbus_framefmt *fmt;
	struct v4l2_subdev_state *state;
	int ret = 0;

	state = v4l2_subdev_lock_and_get_active_state(&camsv->sd);
	fmt = v4l2_subdev_state_get_format(state, MTK_CAMSV_PAD_SOURCE);
	if (fmt->width != camsv->pix.width || fmt->height != camsv->pix.height)
		ret = -EPIPE;
	v4l2_subdev_unlock_state(state);

	return ret;
}

static const struct media_entity_operations mtk_camsv_vdev_media_ops = {
	.link_validate = mtk_camsv_vdev_link_validate,
};

static int mtk_camsv_registered(struct v4l2_subdev *sd)
{
	struct mtk_camsv *camsv = sd_to_mtk_camsv(sd);
	struct video_device *vdev = &camsv->vdev;
	struct v4l2_format f = { .fmt.pix = { .width = 496, .height = 1496 } };
	struct vb2_queue *q = &camsv->queue;
	int ret;

	mtk_camsv_try_fmt(NULL, NULL, &f);
	camsv->pix = f.fmt.pix;

	*q = (struct vb2_queue) {
		.type = V4L2_BUF_TYPE_VIDEO_CAPTURE,
		.io_modes = VB2_MMAP | VB2_DMABUF,
		.drv_priv = camsv,
		.ops = &mtk_camsv_vb2_ops,
		.mem_ops = &vb2_dma_contig_memops,
		.buf_struct_size = sizeof(struct mtk_camsv_buffer),
		.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC,
		.lock = &camsv->lock,
		.dev = camsv->dev,
	};
	ret = vb2_queue_init(q);
	if (ret)
		return ret;

	*vdev = (struct video_device) {
		.name = "mtk-camsv capture",
		.fops = &mtk_camsv_fops,
		.ioctl_ops = &mtk_camsv_ioctl_ops,
		.release = video_device_release_empty,
		.lock = &camsv->lock,
		.v4l2_dev = sd->v4l2_dev,
		.queue = q,
		.vfl_dir = VFL_DIR_RX,
		.device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING | V4L2_CAP_IO_MC,
		.entity.ops = &mtk_camsv_vdev_media_ops,
	};
	video_set_drvdata(vdev, camsv);

	camsv->vdev_pad.flags = MEDIA_PAD_FL_SINK;
	ret = media_entity_pads_init(&vdev->entity, 1, &camsv->vdev_pad);
	if (ret)
		return ret;

	ret = video_register_device(vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		return ret;

	ret = media_create_pad_link(&sd->entity, MTK_CAMSV_PAD_SOURCE, &vdev->entity, 0,
				    MEDIA_LNK_FL_ENABLED | MEDIA_LNK_FL_IMMUTABLE);
	if (ret)
		vb2_video_unregister_device(vdev);

	return ret;
}

static void mtk_camsv_unregistered(struct v4l2_subdev *sd)
{
	vb2_video_unregister_device(&sd_to_mtk_camsv(sd)->vdev);
}

static const struct v4l2_subdev_internal_ops mtk_camsv_internal_ops = {
	.init_state = mtk_camsv_init_state,
	.registered = mtk_camsv_registered,
	.unregistered = mtk_camsv_unregistered,
};

/* -----------------------------------------------------------------------------
 * Probe
 */

static int mtk_camsv_runtime_suspend(struct device *dev)
{
	struct mtk_camsv *camsv = dev_get_drvdata(dev);

	clk_bulk_disable_unprepare(camsv->num_clks, camsv->clks);

	return 0;
}

static int mtk_camsv_runtime_resume(struct device *dev)
{
	struct mtk_camsv *camsv = dev_get_drvdata(dev);

	return clk_bulk_prepare_enable(camsv->num_clks, camsv->clks);
}

static int mtk_camsv_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_camsv *camsv;
	int ret;

	camsv = devm_kzalloc_obj(dev, *camsv);
	if (!camsv)
		return -ENOMEM;
	camsv->dev = dev;
	platform_set_drvdata(pdev, camsv);
	spin_lock_init(&camsv->irq_lock);
	INIT_LIST_HEAD(&camsv->buffers);
	ret = devm_mutex_init(dev, &camsv->lock);
	if (ret)
		return ret;

	camsv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(camsv->base))
		return PTR_ERR(camsv->base);

	camsv->num_clks = devm_clk_bulk_get_all(dev, &camsv->clks);
	if (camsv->num_clks < 0)
		return dev_err_probe(dev, camsv->num_clks, "failed to get the clocks\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(34));
	if (ret)
		return ret;
	vb2_dma_contig_set_max_seg_size(dev, UINT_MAX);

	camsv->irq = platform_get_irq(pdev, 0);
	if (camsv->irq < 0)
		return camsv->irq;
	ret = devm_request_irq(dev, camsv->irq, mtk_camsv_irq, 0, dev_name(dev), camsv);
	if (ret)
		return ret;

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	v4l2_subdev_init(&camsv->sd, &mtk_camsv_subdev_ops);
	camsv->sd.internal_ops = &mtk_camsv_internal_ops;
	camsv->sd.dev = dev;
	camsv->sd.owner = THIS_MODULE;
	camsv->sd.flags = V4L2_SUBDEV_FL_HAS_DEVNODE;
	camsv->sd.entity.function = MEDIA_ENT_F_VID_IF_BRIDGE;
	camsv->sd.entity.ops = &mtk_camsv_subdev_media_ops;
	strscpy(camsv->sd.name, "mtk-camsv", sizeof(camsv->sd.name));

	camsv->pads[MTK_CAMSV_PAD_SINK].flags = MEDIA_PAD_FL_SINK;
	camsv->pads[MTK_CAMSV_PAD_SOURCE].flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&camsv->sd.entity, MTK_CAMSV_NUM_PADS, camsv->pads);
	if (ret)
		return ret;

	ret = v4l2_subdev_init_finalize(&camsv->sd);
	if (ret)
		goto err_entity_cleanup;

	ret = v4l2_async_register_subdev(&camsv->sd);
	if (ret)
		goto err_subdev_cleanup;

	return 0;

err_subdev_cleanup:
	v4l2_subdev_cleanup(&camsv->sd);
err_entity_cleanup:
	media_entity_cleanup(&camsv->sd.entity);
	return ret;
}

static void mtk_camsv_remove(struct platform_device *pdev)
{
	struct mtk_camsv *camsv = platform_get_drvdata(pdev);

	v4l2_async_unregister_subdev(&camsv->sd);
	v4l2_subdev_cleanup(&camsv->sd);
	media_entity_cleanup(&camsv->sd.entity);
}

static DEFINE_RUNTIME_DEV_PM_OPS(mtk_camsv_pm_ops, mtk_camsv_runtime_suspend,
				 mtk_camsv_runtime_resume, NULL);

static const struct of_device_id mtk_camsv_of_match[] = {
	{ .compatible = "mediatek,mt6833-camsv" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_camsv_of_match);

static struct platform_driver mtk_camsv_driver = {
	.probe = mtk_camsv_probe,
	.remove = mtk_camsv_remove,
	.driver = {
		.name = "mtk-camsv",
		.of_match_table = mtk_camsv_of_match,
		.pm = pm_ptr(&mtk_camsv_pm_ops),
	},
};
module_platform_driver(mtk_camsv_driver);

MODULE_DESCRIPTION("MediaTek MT6833 CAMSV driver");
MODULE_LICENSE("GPL");
