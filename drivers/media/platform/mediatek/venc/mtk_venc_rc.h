/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MTK_VENC_RC_H__
#define __MTK_VENC_RC_H__

#include <linux/types.h>

#define MTK_VENC_QP_MAX			51

struct mtk_venc_rc_config {
	bool enable;
	bool constant;
	u32 bitrate;
	/* Pictures per second */
	u32 fps;
	/* Without rate control */
	u8 qp_key;
	u8 qp_inter;
	u8 qp_min;
	u8 qp_max;
};

struct mtk_venc_rc {
	/* The last QP and size of key frames and of others, size 0 if none yet */
	struct {
		u8 qp;
		u32 bits;
	} last[2];
	/* Bits spent over the budget */
	s64 debt;
	bool key;
	u8 qp;
};

void mtk_venc_rc_init(struct mtk_venc_rc *rc);
u8 mtk_venc_rc_start(struct mtk_venc_rc *rc, const struct mtk_venc_rc_config *config,
		     bool key, unsigned int num_pixels);
void mtk_venc_rc_done(struct mtk_venc_rc *rc, const struct mtk_venc_rc_config *config,
		      u32 bytes);

#endif /* __MTK_VENC_RC_H__ */
