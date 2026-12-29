// SPDX-License-Identifier: GPL-2.0-only

#include <linux/clk-provider.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#include "clk-mtk.h"
#include "clk-gate.h"

#include <dt-bindings/clock/mediatek,mt6833-clk.h>

static const struct mtk_gate_regs cam_cg_regs = {
	.set_ofs = 0x4,
	.clr_ofs = 0x8,
	.sta_ofs = 0x0,
};

#define GATE_CAM(_id, _name, _parent, _shift)			\
	GATE_MTK(_id, _name, _parent, &cam_cg_regs, _shift, &mtk_clk_gate_ops_setclr)

static const struct mtk_gate cam_m_clks[] = {
	GATE_CAM(CLK_CAM_M_LARB13, "cam_m_larb13", "cam_sel", 0),
	GATE_CAM(CLK_CAM_M_LARB14, "cam_m_larb14", "cam_sel", 2),
	GATE_CAM(CLK_CAM_M_CAM, "cam_m_cam", "cam_sel", 6),
	GATE_CAM(CLK_CAM_M_CAMTG, "cam_m_camtg", "cam_sel", 7),
	GATE_CAM(CLK_CAM_M_SENINF, "cam_m_seninf", "cam_sel", 8),
	GATE_CAM(CLK_CAM_M_CAMSV1, "cam_m_camsv1", "cam_sel", 10),
	GATE_CAM(CLK_CAM_M_CAMSV2, "cam_m_camsv2", "cam_sel", 11),
	GATE_CAM(CLK_CAM_M_CAMSV3, "cam_m_camsv3", "cam_sel", 12),
	GATE_CAM(CLK_CAM_M_CCU0, "cam_m_ccu0", "cam_sel", 13),
	GATE_CAM(CLK_CAM_M_CCU1, "cam_m_ccu1", "cam_sel", 14),
	GATE_CAM(CLK_CAM_M_MRAW0, "cam_m_mraw0", "cam_sel", 15),
	GATE_CAM(CLK_CAM_M_FAKE_ENG, "cam_m_fake_eng", "cam_sel", 17),
	GATE_CAM(CLK_CAM_M_CCU_GALS, "cam_m_ccu_gals", "cam_sel", 18),
	GATE_CAM(CLK_CAM_M_CAM2MM_GALS, "cam_m_cam2mm_gals", "cam_sel", 19),
};

static const struct mtk_gate cam_ra_clks[] = {
	GATE_CAM(CLK_CAM_RA_LARBX, "cam_ra_larbx", "cam_sel", 0),
	GATE_CAM(CLK_CAM_RA_CAM, "cam_ra_cam", "cam_sel", 1),
	GATE_CAM(CLK_CAM_RA_CAMTG, "cam_ra_camtg", "cam_sel", 2),
};

static const struct mtk_clk_desc cam_m_desc = {
	.clks = cam_m_clks,
	.num_clks = ARRAY_SIZE(cam_m_clks),
};

static const struct mtk_clk_desc cam_ra_desc = {
	.clks = cam_ra_clks,
	.num_clks = ARRAY_SIZE(cam_ra_clks),
};

static const struct of_device_id of_match_clk_mt6833_cam[] = {
	{ .compatible = "mediatek,mt6833-camsys", .data = &cam_m_desc },
	{ .compatible = "mediatek,mt6833-camsys-rawa", .data = &cam_ra_desc },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6833_cam);

static struct platform_driver clk_mt6833_cam_drv = {
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6833-cam",
		.of_match_table = of_match_clk_mt6833_cam,
	},
};
module_platform_driver(clk_mt6833_cam_drv);

MODULE_DESCRIPTION("MediaTek MT6833 camera clocks driver");
MODULE_LICENSE("GPL");
