// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6833 sensor interface (SENINF): CSI-2 receivers and the muxes that
 * connect them to the camera units
 */

#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>

#include <media/mipi-csi2.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

/* Top */
#define SENINF_TOP_MUX_SRC(mux)		(0x0010 + 4 * ((mux) / 4))
#define SENINF_TOP_PHY_CTRL(port)	(0x0060 + 4 * (port))
#define TOP_PHY_CTRL_DPHY_EN		BIT(0)
#define TOP_PHY_CTRL_CPHY_EN		BIT(1)

/* Camera muxes: the outputs to the camera units */
#define SENINF_CAM_MUX_SRC(cam)		(0x0400 + 4 * ((cam) / 4))
#define SENINF_CAM_MUX_EN		0x0410
#define SENINF_CAM_MUX_OPT(cam)		(0x0420 + 4 * (cam))
#define CAM_MUX_OPT_VC_EN		BIT(0)
#define CAM_MUX_OPT_DT_EN		BIT(1)
#define CAM_MUX_OPT_VC			GENMASK(12, 8)
#define CAM_MUX_OPT_DT			GENMASK(21, 16)
#define SENINF_CAM_MUX_IRQ_STATUS	0x04a8
#define CAM_MUX_IRQ_SIZE_ERROR(cam)	(GENMASK(1, 0) << (2 * (cam)))
#define SENINF_CAM_MUX_CHK_CTL(cam)	(0x0500 + 16 * (cam))
#define CAM_MUX_CHK_PIXEL_MODE		GENMASK(1, 0)
#define SENINF_CAM_MUX_CHK_EXP(cam)	(0x0504 + 16 * (cam))
#define SENINF_CAM_MUX_CHK_RCV(cam)	(0x0508 + 16 * (cam))
#define SENINF_SIZE_WIDTH		GENMASK(15, 0)
#define SENINF_SIZE_HEIGHT		GENMASK(31, 16)

/* One byte per mux or camera mux in the source registers */
#define SENINF_SRC_SHIFT(n)		(8 * ((n) % 4))
#define SENINF_SRC_MASK(n)		(0xf << SENINF_SRC_SHIFT(n))

/* Receiver instances */
#define SENINF_INSTANCE_OFFSET		0x1000
#define SENINF_CTRL			0x0200
#define SENINF_CTRL_EN			BIT(0)
#define SENINF_CSI2_CTRL		0x0210
#define SENINF_CSI2_CTRL_EN		BIT(0)
#define SENINF_CSI2_LANE_EN		0x0a00
#define SENINF_CSI2_OPT			0x0a04
#define CSI2_OPT_CPHY_SEL		BIT(0)
#define SENINF_CSI2_RESYNC		0x0a08
#define CSI2_RESYNC_DMY_CYCLE		GENMASK(10, 0)
#define SENINF_CSI2_HDR_MODE		0x0a10
#define CSI2_HDR_MODE_ECC_EN		BIT(8)
#define SENINF_CSI2_STREAM(n)		(0x0a20 + 4 * (n))
#define CSI2_STREAM_VC_EN		BIT(0)
#define CSI2_STREAM_DT_EN		BIT(4)
#define CSI2_STREAM_VC			GENMASK(12, 8)
#define CSI2_STREAM_DT			GENMASK(21, 16)
#define SENINF_CSI2_NUM_STREAMS		8
#define SENINF_CSI2_GROUP(n)		(0x0a60 + 4 * (n))
#define CSI2_GROUP_STREAM(n)		BIT(8 + (n))
#define SENINF_CSI2_NUM_GROUPS		4
#define SENINF_CSI2_IRQ_STATUS		0x0ac8
#define SENINF_CSI2_PACKET_COUNT	0x0adc
#define SENINF_CSI2_DBG_CTRL		0x0ae0
#define CSI2_DBG_CTRL_PACKET_COUNT_EN	BIT(17)

/* Muxes, on the same pages as the instances */
#define SENINF_MUX_CTRL0		0x0d00
#define MUX_CTRL0_EN			BIT(0)
#define MUX_CTRL0_RESET			GENMASK(2, 1)
#define SENINF_MUX_CTRL1		0x0d04
#define MUX_CTRL1_SRC			GENMASK(3, 0)
#define MUX_CTRL1_SRC_CSI2_GROUP(n)	(8 + (n))
#define MUX_CTRL1_PIXEL_MODE		GENMASK(9, 8)
#define SENINF_MUX_OPT			0x0d08
#define MUX_OPT_SYNC_POL		GENMASK(17, 16)
#define SENINF_MUX_SIZE			0x0d30

#define SENINF_NUM_PORTS		4
#define SENINF_PAD_SOURCE		SENINF_NUM_PORTS
#define SENINF_PAD_SOURCE_PHASE		(SENINF_NUM_PORTS + 1)
#define SENINF_NUM_PADS			(SENINF_NUM_PORTS + 2)

/* The sensor's stream with the pixels for phase detection */
#define SENINF_PHASE_STREAM		1

/* From a stream of the sensor to a camera unit */
struct mtk_seninf_path {
	u8 group;
	u8 mux;
	u8 cam_mux;
	u8 pixel_mode;		/* Pixels per clock, as a power of two */
};

/* To the first raw unit */
static const struct mtk_seninf_path mtk_seninf_picture = {
	.group = 0, .mux = 0, .cam_mux = 0, .pixel_mode = 2,
};

/* To CAMSV4 */
static const struct mtk_seninf_path mtk_seninf_phase = {
	.group = 1, .mux = 1, .cam_mux = 6, .pixel_mode = 0,
};

struct mtk_seninf_port {
	struct phy *phy;
	struct v4l2_mbus_config_mipi_csi2 bus;
	struct v4l2_subdev *sensor;
	u16 sensor_pad;
};

struct mtk_seninf_async {
	struct v4l2_async_connection asc;
	unsigned int port;
};

struct mtk_seninf {
	struct device *dev;
	void __iomem *base;
	struct clk_bulk_data *clks;
	int num_clks;

	struct v4l2_subdev sd;
	struct media_pad pads[SENINF_NUM_PADS];
	struct v4l2_async_notifier notifier;
	struct mtk_seninf_port ports[SENINF_NUM_PORTS];

	int active_port;
	bool streaming;
};

struct mtk_seninf_format {
	u32 code;
	u8 bpp;
	u8 data_type;
};

static const struct mtk_seninf_format mtk_seninf_formats[] = {
	{ MEDIA_BUS_FMT_SBGGR10_1X10, 10, MIPI_CSI2_DT_RAW10 },
	{ MEDIA_BUS_FMT_SGBRG10_1X10, 10, MIPI_CSI2_DT_RAW10 },
	{ MEDIA_BUS_FMT_SGRBG10_1X10, 10, MIPI_CSI2_DT_RAW10 },
	{ MEDIA_BUS_FMT_SRGGB10_1X10, 10, MIPI_CSI2_DT_RAW10 },
};

static inline struct mtk_seninf *to_mtk_seninf(struct v4l2_subdev *sd)
{
	return container_of_const(sd, struct mtk_seninf, sd);
}

static const struct mtk_seninf_format *mtk_seninf_find_format(u32 code)
{
	for (unsigned int i = 0; i < ARRAY_SIZE(mtk_seninf_formats); i++)
		if (mtk_seninf_formats[i].code == code)
			return &mtk_seninf_formats[i];

	return NULL;
}

static void mtk_seninf_update(void __iomem *reg, u32 mask, u32 val)
{
	writel((readl(reg) & ~mask) | val, reg);
}

/* A port that uses both halves of its PHY goes to instances 1, 3 and 5 */
static void __iomem *mtk_seninf_instance(struct mtk_seninf *priv,
					 unsigned int port)
{
	return priv->base + 2 * port * SENINF_INSTANCE_OFFSET;
}

static void mtk_seninf_setup_receiver(struct mtk_seninf *priv, unsigned int port)
{
	unsigned int lanes = priv->ports[port].bus.num_data_lanes;
	void __iomem *inst = mtk_seninf_instance(priv, port);

	mtk_seninf_update(inst + SENINF_CSI2_DBG_CTRL, 0,
			  CSI2_DBG_CTRL_PACKET_COUNT_EN);
	mtk_seninf_update(inst + SENINF_CSI2_HDR_MODE, 0, CSI2_HDR_MODE_ECC_EN);
	mtk_seninf_update(inst + SENINF_CSI2_OPT, CSI2_OPT_CPHY_SEL, 0);
	writel(GENMASK(lanes - 1, 0), inst + SENINF_CSI2_LANE_EN);
	mtk_seninf_update(inst + SENINF_CSI2_RESYNC, CSI2_RESYNC_DMY_CYCLE, 0);
	mtk_seninf_update(inst + SENINF_CSI2_CTRL, 0, SENINF_CSI2_CTRL_EN);
	mtk_seninf_update(inst + SENINF_CTRL, 0, SENINF_CTRL_EN);

	mtk_seninf_update(priv->base + SENINF_TOP_PHY_CTRL(port),
			  TOP_PHY_CTRL_CPHY_EN, TOP_PHY_CTRL_DPHY_EN);

	for (unsigned int i = 0; i < SENINF_CSI2_NUM_GROUPS; i++)
		writel(0, inst + SENINF_CSI2_GROUP(i));
	for (unsigned int i = 0; i < SENINF_CSI2_NUM_STREAMS; i++)
		writel(0, inst + SENINF_CSI2_STREAM(i));
}

static void mtk_seninf_enable_path(struct mtk_seninf *priv, unsigned int port,
				   const struct mtk_seninf_path *path,
				   u8 vc, u8 data_type,
				   const struct v4l2_mbus_framefmt *fmt)
{
	void __iomem *mux = priv->base + path->mux * SENINF_INSTANCE_OFFSET;
	void __iomem *inst = mtk_seninf_instance(priv, port);
	void __iomem *top = priv->base;

	/* Each group takes the stream of the same number */
	writel(FIELD_PREP(CSI2_STREAM_VC, vc) |
	       FIELD_PREP(CSI2_STREAM_DT, data_type) |
	       CSI2_STREAM_DT_EN | CSI2_STREAM_VC_EN,
	       inst + SENINF_CSI2_STREAM(path->group));
	writel(CSI2_GROUP_STREAM(path->group), inst + SENINF_CSI2_GROUP(path->group));

	mtk_seninf_update(mux + SENINF_MUX_CTRL1,
			  MUX_CTRL1_SRC | MUX_CTRL1_PIXEL_MODE,
			  FIELD_PREP(MUX_CTRL1_SRC, MUX_CTRL1_SRC_CSI2_GROUP(path->group)) |
			  FIELD_PREP(MUX_CTRL1_PIXEL_MODE, path->pixel_mode));
	mtk_seninf_update(mux + SENINF_MUX_OPT, MUX_OPT_SYNC_POL, 0);
	mtk_seninf_update(mux + SENINF_MUX_CTRL0, 0, MUX_CTRL0_RESET);
	mtk_seninf_update(mux + SENINF_MUX_CTRL0, MUX_CTRL0_RESET, 0);
	mtk_seninf_update(mux + SENINF_MUX_CTRL0, 0, MUX_CTRL0_EN);

	mtk_seninf_update(top + SENINF_TOP_MUX_SRC(path->mux),
			  SENINF_SRC_MASK(path->mux),
			  (2 * port) << SENINF_SRC_SHIFT(path->mux));

	mtk_seninf_update(top + SENINF_CAM_MUX_SRC(path->cam_mux),
			  SENINF_SRC_MASK(path->cam_mux),
			  path->mux << SENINF_SRC_SHIFT(path->cam_mux));
	writel(FIELD_PREP(CAM_MUX_OPT_VC, vc) |
	       FIELD_PREP(CAM_MUX_OPT_DT, data_type) |
	       CAM_MUX_OPT_DT_EN | CAM_MUX_OPT_VC_EN,
	       top + SENINF_CAM_MUX_OPT(path->cam_mux));
	mtk_seninf_update(top + SENINF_CAM_MUX_CHK_CTL(path->cam_mux),
			  CAM_MUX_CHK_PIXEL_MODE, path->pixel_mode);
	writel(FIELD_PREP(SENINF_SIZE_HEIGHT, fmt->height) |
	       FIELD_PREP(SENINF_SIZE_WIDTH, fmt->width),
	       top + SENINF_CAM_MUX_CHK_EXP(path->cam_mux));
	mtk_seninf_update(top + SENINF_CAM_MUX_EN, 0, BIT(path->cam_mux));
	writel(CAM_MUX_IRQ_SIZE_ERROR(path->cam_mux),
	       top + SENINF_CAM_MUX_IRQ_STATUS);
}

static void mtk_seninf_disable_path(struct mtk_seninf *priv,
				    const struct mtk_seninf_path *path)
{
	mtk_seninf_update(priv->base + SENINF_CAM_MUX_EN, BIT(path->cam_mux), 0);
	mtk_seninf_update(priv->base + path->mux * SENINF_INSTANCE_OFFSET +
			  SENINF_MUX_CTRL0, MUX_CTRL0_EN, 0);
}

static void mtk_seninf_disable(struct mtk_seninf *priv, unsigned int port)
{
	void __iomem *inst = mtk_seninf_instance(priv, port);

	writel(0, inst + SENINF_CSI2_LANE_EN);
	phy_power_off(priv->ports[port].phy);
	mtk_seninf_disable_path(priv, &mtk_seninf_picture);
	mtk_seninf_disable_path(priv, &mtk_seninf_phase);
	mtk_seninf_update(inst + SENINF_CSI2_CTRL, SENINF_CSI2_CTRL_EN, 0);
	mtk_seninf_update(inst + SENINF_CTRL, SENINF_CTRL_EN, 0);
}

static int mtk_seninf_find_active_port(struct mtk_seninf *priv)
{
	for (unsigned int i = 0; i < SENINF_NUM_PORTS; i++)
		if (media_pad_remote_pad_first(&priv->pads[i]))
			return i;

	return -ENOLINK;
}

/* The phase stream joins the picture's, which runs already */
static int mtk_seninf_enable_phase(struct mtk_seninf *priv,
				   struct v4l2_subdev_state *state)
{
	struct mtk_seninf_port *port = &priv->ports[priv->active_port];
	struct v4l2_mbus_frame_desc desc = {};
	int ret;

	if (!priv->streaming)
		return -EPIPE;

	ret = v4l2_subdev_call(port->sensor, pad, get_frame_desc,
			       port->sensor_pad, &desc);
	if (ret)
		return ret == -ENOIOCTLCMD ? -EOPNOTSUPP : ret;

	for (unsigned int i = 0; i < desc.num_entries; i++) {
		if (desc.entry[i].stream != SENINF_PHASE_STREAM)
			continue;

		mtk_seninf_enable_path(priv, priv->active_port, &mtk_seninf_phase,
				       desc.entry[i].bus.csi2.vc,
				       desc.entry[i].bus.csi2.dt,
				       v4l2_subdev_state_get_format(state,
								    SENINF_PAD_SOURCE_PHASE));
		return 0;
	}

	return -EOPNOTSUPP;
}

static int mtk_seninf_enable_streams(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *state, u32 pad,
				     u64 streams_mask)
{
	struct mtk_seninf *priv = to_mtk_seninf(sd);
	union phy_configure_opts opts = {};
	const struct mtk_seninf_format *format;
	const struct v4l2_mbus_framefmt *fmt;
	struct mtk_seninf_port *port;
	s64 link_freq;
	int index, ret;

	if (pad == SENINF_PAD_SOURCE_PHASE)
		return mtk_seninf_enable_phase(priv, state);

	index = mtk_seninf_find_active_port(priv);
	if (index < 0)
		return index;
	port = &priv->ports[index];

	fmt = v4l2_subdev_state_get_format(state, index);
	format = mtk_seninf_find_format(fmt->code);
	if (!format)
		return -EINVAL;

	link_freq = v4l2_get_link_freq(&port->sensor->entity.pads[port->sensor_pad],
				       format->bpp, 2 * port->bus.num_data_lanes);
	if (link_freq < 0)
		return link_freq;

	opts.mipi_dphy.hs_clk_rate = 2 * link_freq;
	opts.mipi_dphy.lanes = port->bus.num_data_lanes;
	ret = phy_configure(port->phy, &opts);
	if (ret)
		return ret;

	ret = pm_runtime_resume_and_get(priv->dev);
	if (ret)
		return ret;

	mtk_seninf_setup_receiver(priv, index);
	ret = phy_power_on(port->phy);
	if (ret)
		goto err_rpm_put;
	mtk_seninf_enable_path(priv, index, &mtk_seninf_picture, 0, format->data_type, fmt);

	ret = v4l2_subdev_enable_streams(port->sensor, port->sensor_pad, BIT(0));
	if (ret)
		goto err_disable;

	priv->active_port = index;
	priv->streaming = true;

	return 0;

err_disable:
	mtk_seninf_disable(priv, index);
err_rpm_put:
	pm_runtime_put(priv->dev);
	return ret;
}

static int mtk_seninf_disable_streams(struct v4l2_subdev *sd,
				      struct v4l2_subdev_state *state, u32 pad,
				      u64 streams_mask)
{
	struct mtk_seninf *priv = to_mtk_seninf(sd);
	struct mtk_seninf_port *port = &priv->ports[priv->active_port];
	int ret;

	if (pad == SENINF_PAD_SOURCE_PHASE) {
		/* Off already, and without power, if the picture stopped first */
		if (priv->streaming)
			mtk_seninf_disable_path(priv, &mtk_seninf_phase);
		return 0;
	}

	priv->streaming = false;
	ret = v4l2_subdev_disable_streams(port->sensor, port->sensor_pad, BIT(0));
	mtk_seninf_disable(priv, priv->active_port);
	pm_runtime_put(priv->dev);

	return ret;
}

static void mtk_seninf_log_path(struct mtk_seninf *priv, const char *name,
				const struct mtk_seninf_path *path)
{
	dev_info(priv->dev, "%s: size at mux %#x, at camera mux %#x, size errors %#x\n", name,
		 readl(priv->base + path->mux * SENINF_INSTANCE_OFFSET + SENINF_MUX_SIZE),
		 readl(priv->base + SENINF_CAM_MUX_CHK_RCV(path->cam_mux)),
		 (u32)(readl(priv->base + SENINF_CAM_MUX_IRQ_STATUS) &
		       CAM_MUX_IRQ_SIZE_ERROR(path->cam_mux)));
}

static int mtk_seninf_log_status(struct v4l2_subdev *sd)
{
	struct mtk_seninf *priv = to_mtk_seninf(sd);
	void __iomem *inst = mtk_seninf_instance(priv, priv->active_port);

	if (!pm_runtime_get_if_in_use(priv->dev)) {
		dev_info(priv->dev, "not streaming\n");
		return 0;
	}

	dev_info(priv->dev, "port %d: packets %#x, irq status %#x\n",
		 priv->active_port, readl(inst + SENINF_CSI2_PACKET_COUNT),
		 readl(inst + SENINF_CSI2_IRQ_STATUS));
	mtk_seninf_log_path(priv, "picture", &mtk_seninf_picture);
	mtk_seninf_log_path(priv, "phase", &mtk_seninf_phase);

	pm_runtime_put(priv->dev);

	return 0;
}

static int mtk_seninf_enum_mbus_code(struct v4l2_subdev *sd,
				     struct v4l2_subdev_state *state,
				     struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->pad == SENINF_PAD_SOURCE_PHASE) {
		if (code->index)
			return -EINVAL;
		code->code = MEDIA_BUS_FMT_Y10_1X10;
		return 0;
	}

	if (code->index >= ARRAY_SIZE(mtk_seninf_formats))
		return -EINVAL;

	code->code = mtk_seninf_formats[code->index].code;

	return 0;
}

static int mtk_seninf_set_fmt(struct v4l2_subdev *sd,
			      const struct v4l2_subdev_client_info *ci,
			      struct v4l2_subdev_state *state,
			      struct v4l2_subdev_format *fmt)
{
	/* The output is what the active input receives */
	if (fmt->pad == SENINF_PAD_SOURCE)
		return v4l2_subdev_get_fmt(sd, state, fmt);

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE && v4l2_subdev_is_streaming(sd))
		return -EBUSY;

	if (fmt->pad == SENINF_PAD_SOURCE_PHASE)
		fmt->format.code = MEDIA_BUS_FMT_Y10_1X10;
	else if (!mtk_seninf_find_format(fmt->format.code))
		fmt->format.code = mtk_seninf_formats[0].code;
	fmt->format.width = clamp(fmt->format.width, 16, 8192);
	fmt->format.height = clamp(fmt->format.height, 16, 8192);
	fmt->format.field = V4L2_FIELD_NONE;

	*v4l2_subdev_state_get_format(state, fmt->pad) = fmt->format;
	if (fmt->pad != SENINF_PAD_SOURCE_PHASE)
		*v4l2_subdev_state_get_format(state, SENINF_PAD_SOURCE) = fmt->format;

	return 0;
}

static int mtk_seninf_init_state(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state)
{
	static const struct v4l2_mbus_framefmt default_fmt = {
		.width = 1920,
		.height = 1080,
		.code = MEDIA_BUS_FMT_SBGGR10_1X10,
		.field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_RAW,
	};
	static const struct v4l2_mbus_framefmt default_phase_fmt = {
		.width = 496,
		.height = 1496,
		.code = MEDIA_BUS_FMT_Y10_1X10,
		.field = V4L2_FIELD_NONE,
		.colorspace = V4L2_COLORSPACE_RAW,
	};

	for (unsigned int i = 0; i < SENINF_NUM_PADS; i++)
		*v4l2_subdev_state_get_format(state, i) = default_fmt;
	*v4l2_subdev_state_get_format(state, SENINF_PAD_SOURCE_PHASE) = default_phase_fmt;

	return 0;
}

static const struct v4l2_subdev_core_ops mtk_seninf_core_ops = {
	.log_status = mtk_seninf_log_status,
};

static const struct v4l2_subdev_pad_ops mtk_seninf_pad_ops = {
	.enum_mbus_code = mtk_seninf_enum_mbus_code,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = mtk_seninf_set_fmt,
	.link_validate = v4l2_subdev_link_validate_default,
	.enable_streams = mtk_seninf_enable_streams,
	.disable_streams = mtk_seninf_disable_streams,
};

static const struct v4l2_subdev_ops mtk_seninf_subdev_ops = {
	.core = &mtk_seninf_core_ops,
	.pad = &mtk_seninf_pad_ops,
};

static const struct v4l2_subdev_internal_ops mtk_seninf_internal_ops = {
	.init_state = mtk_seninf_init_state,
};

static const struct media_entity_operations mtk_seninf_media_ops = {
	.link_validate = v4l2_subdev_link_validate,
	.get_fwnode_pad = v4l2_subdev_get_fwnode_pad_1_to_1,
};

static int mtk_seninf_notifier_bound(struct v4l2_async_notifier *notifier,
				     struct v4l2_subdev *sensor,
				     struct v4l2_async_connection *asc)
{
	struct mtk_seninf *priv = container_of(notifier, struct mtk_seninf,
					       notifier);
	struct mtk_seninf_async *async = container_of(asc, struct mtk_seninf_async,
						      asc);
	struct mtk_seninf_port *port = &priv->ports[async->port];
	bool first = true;
	int pad;

	pad = media_entity_get_fwnode_pad(&sensor->entity, asc->match.fwnode,
					  MEDIA_PAD_FL_SOURCE);
	if (pad < 0)
		return pad;

	port->sensor = sensor;
	port->sensor_pad = pad;

	/* Only one camera at a time: enable the first one's link */
	for (unsigned int i = 0; i < SENINF_NUM_PORTS; i++)
		if (media_pad_remote_pad_first(&priv->pads[i]))
			first = false;

	return media_create_pad_link(&sensor->entity, pad, &priv->sd.entity,
				     async->port, first ? MEDIA_LNK_FL_ENABLED : 0);
}

static const struct v4l2_async_notifier_operations mtk_seninf_notifier_ops = {
	.bound = mtk_seninf_notifier_bound,
};

static int mtk_seninf_parse_port(struct mtk_seninf *priv, unsigned int index)
{
	struct v4l2_fwnode_endpoint vep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct mtk_seninf_port *port = &priv->ports[index];
	struct mtk_seninf_async *async;
	struct fwnode_handle *ep;
	char name[8];
	int ret;

	ep = fwnode_graph_get_endpoint_by_id(dev_fwnode(priv->dev), index, 0, 0);
	if (!ep)
		return 0;

	ret = v4l2_fwnode_endpoint_parse(ep, &vep);
	if (ret)
		goto out;
	port->bus = vep.bus.mipi_csi2;

	snprintf(name, sizeof(name), "csi%u", index);
	port->phy = devm_phy_get(priv->dev, name);
	if (IS_ERR(port->phy)) {
		ret = PTR_ERR(port->phy);
		goto out;
	}

	async = v4l2_async_nf_add_fwnode_remote(&priv->notifier, ep,
						struct mtk_seninf_async);
	if (IS_ERR(async)) {
		ret = PTR_ERR(async);
		goto out;
	}
	async->port = index;

out:
	fwnode_handle_put(ep);
	return ret;
}

static int mtk_seninf_runtime_suspend(struct device *dev)
{
	struct mtk_seninf *priv = dev_get_drvdata(dev);

	clk_bulk_disable_unprepare(priv->num_clks, priv->clks);

	return 0;
}

static int mtk_seninf_runtime_resume(struct device *dev)
{
	struct mtk_seninf *priv = dev_get_drvdata(dev);

	return clk_bulk_prepare_enable(priv->num_clks, priv->clks);
}

static int mtk_seninf_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mtk_seninf *priv;
	int ret;

	priv = devm_kzalloc_obj(dev, *priv);
	if (!priv)
		return -ENOMEM;
	priv->dev = dev;

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	priv->num_clks = devm_clk_bulk_get_all(dev, &priv->clks);
	if (priv->num_clks < 0)
		return dev_err_probe(dev, priv->num_clks,
				     "failed to get the clocks\n");

	v4l2_subdev_init(&priv->sd, &mtk_seninf_subdev_ops);
	priv->sd.internal_ops = &mtk_seninf_internal_ops;
	priv->sd.dev = dev;
	priv->sd.owner = THIS_MODULE;
	priv->sd.flags = V4L2_SUBDEV_FL_HAS_DEVNODE;
	priv->sd.entity.function = MEDIA_ENT_F_VID_IF_BRIDGE;
	priv->sd.entity.ops = &mtk_seninf_media_ops;
	strscpy(priv->sd.name, "mtk-seninf", sizeof(priv->sd.name));
	v4l2_set_subdevdata(&priv->sd, priv);
	platform_set_drvdata(pdev, priv);

	for (unsigned int i = 0; i < SENINF_NUM_PORTS; i++)
		priv->pads[i].flags = MEDIA_PAD_FL_SINK;
	priv->pads[SENINF_PAD_SOURCE].flags = MEDIA_PAD_FL_SOURCE;
	priv->pads[SENINF_PAD_SOURCE_PHASE].flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&priv->sd.entity, SENINF_NUM_PADS,
				     priv->pads);
	if (ret)
		return ret;

	ret = v4l2_subdev_init_finalize(&priv->sd);
	if (ret)
		goto err_entity_cleanup;

	v4l2_async_subdev_nf_init(&priv->notifier, &priv->sd);
	priv->notifier.ops = &mtk_seninf_notifier_ops;
	for (unsigned int i = 0; i < SENINF_NUM_PORTS; i++) {
		ret = mtk_seninf_parse_port(priv, i);
		if (ret) {
			dev_err_probe(dev, ret, "failed to set up port %u\n", i);
			goto err_nf_cleanup;
		}
	}

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		goto err_nf_cleanup;

	ret = v4l2_async_nf_register(&priv->notifier);
	if (ret)
		goto err_nf_cleanup;

	ret = v4l2_async_register_subdev(&priv->sd);
	if (ret)
		goto err_nf_unregister;

	return 0;

err_nf_unregister:
	v4l2_async_nf_unregister(&priv->notifier);
err_nf_cleanup:
	v4l2_async_nf_cleanup(&priv->notifier);
	v4l2_subdev_cleanup(&priv->sd);
err_entity_cleanup:
	media_entity_cleanup(&priv->sd.entity);
	return ret;
}

static void mtk_seninf_remove(struct platform_device *pdev)
{
	struct mtk_seninf *priv = platform_get_drvdata(pdev);

	v4l2_async_unregister_subdev(&priv->sd);
	v4l2_async_nf_unregister(&priv->notifier);
	v4l2_async_nf_cleanup(&priv->notifier);
	v4l2_subdev_cleanup(&priv->sd);
	media_entity_cleanup(&priv->sd.entity);
}

static DEFINE_RUNTIME_DEV_PM_OPS(mtk_seninf_pm_ops, mtk_seninf_runtime_suspend,
				 mtk_seninf_runtime_resume, NULL);

static const struct of_device_id mtk_seninf_of_match[] = {
	{ .compatible = "mediatek,mt6833-seninf" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_seninf_of_match);

static struct platform_driver mtk_seninf_driver = {
	.probe = mtk_seninf_probe,
	.remove = mtk_seninf_remove,
	.driver = {
		.name = "mtk-seninf",
		.of_match_table = mtk_seninf_of_match,
		.pm = pm_ptr(&mtk_seninf_pm_ops),
	},
};
module_platform_driver(mtk_seninf_driver);

MODULE_DESCRIPTION("MediaTek MT6833 sensor interface driver");
MODULE_LICENSE("GPL");
