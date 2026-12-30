// SPDX-License-Identifier: GPL-2.0-only
/*
 * Rate control for the MediaTek MT6833 video encoder
 *
 * Each QP step changes the size of a picture by about 1/8. From the last
 * picture's size this gives the QP for the size that the next one may have.
 */

#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/string.h>

#include "mtk_venc_rc.h"

/* One QP step, 2^(1/6) */
#define STEP_NUM			55
#define STEP_DEN			49
/* How fast the QP may fall. It may rise as fast as needed. */
#define MAX_STEP_DOWN			2
/* Key frames get this many times the size of the others */
#define KEY_WEIGHT			4
/* A second of pictures pays back what was spent too much */
#define DEBT_SECONDS			1
#define QP_START			30

void mtk_venc_rc_init(struct mtk_venc_rc *rc)
{
	memset(rc, 0, sizeof(*rc));
}

static u32 bits_per_picture(const struct mtk_venc_rc_config *config)
{
	return max(config->bitrate / max(config->fps, 1U), 1U);
}

/* The QP that turns @bits at @qp into about @target */
static int scale_qp(int qp, u64 bits, u64 target)
{
	while (bits > target && qp < MTK_VENC_QP_MAX) {
		bits = div_u64(bits * STEP_DEN, STEP_NUM);
		qp++;
	}
	while (qp > 0 && bits * STEP_NUM <= target * STEP_DEN) {
		bits = div_u64(bits * STEP_NUM, STEP_DEN) + 1;
		qp--;
	}

	return qp;
}

/* Returns the QP for the next picture */
u8 mtk_venc_rc_start(struct mtk_venc_rc *rc, const struct mtk_venc_rc_config *config,
		     bool key, unsigned int num_pixels)
{
	u32 budget = bits_per_picture(config);
	s64 target = budget;
	int qp;

	rc->key = key;
	if (!config->enable) {
		rc->qp = key ? config->qp_key : config->qp_inter;
		return rc->qp;
	}

	target -= div_s64(rc->debt, max(config->fps * DEBT_SECONDS, 1U));
	target = clamp_t(s64, target, budget / 4, (s64)budget * 2);
	if (key)
		target *= KEY_WEIGHT;

	if (rc->last[key].bits) {
		qp = scale_qp(rc->last[key].qp, rc->last[key].bits, target);
		if (!key)
			qp = max(qp, rc->last[key].qp - MAX_STEP_DOWN);
	} else if (rc->last[!key].bits) {
		qp = rc->last[!key].qp;
	} else {
		/* About a bit for 8 pixels at the start value */
		qp = scale_qp(QP_START, num_pixels / 8, target);
	}

	rc->qp = clamp_t(int, qp, config->qp_min, config->qp_max);

	return rc->qp;
}

void mtk_venc_rc_done(struct mtk_venc_rc *rc, const struct mtk_venc_rc_config *config,
		      u32 bytes)
{
	u32 budget = bits_per_picture(config);
	u32 bits = bytes * 8;

	rc->last[rc->key].qp = rc->qp;
	rc->last[rc->key].bits = max(bits, 1U);

	/* A still scene may save up a second, with constant bitrate much less */
	rc->debt += (s64)bits - budget;
	rc->debt = max(rc->debt, -(s64)(config->constant ? config->bitrate / 8 :
							   config->bitrate));
}
