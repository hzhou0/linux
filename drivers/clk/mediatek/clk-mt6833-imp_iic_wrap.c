// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2020 MediaTek Inc.
 */

#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#include "clk-mtk.h"
#include "clk-gate.h"

#include <dt-bindings/clock/mediatek,mt6833-clk.h>

static const struct mtk_gate_regs imp_iic_wrap_cg_regs = {
	.set_ofs = 0xe08,
	.clr_ofs = 0xe04,
	.sta_ofs = 0xe00,
};

#define GATE_IMP_IIC_WRAP(_id, _name, _parent, _shift)			\
	GATE_MTK_FLAGS(_id, _name, _parent, &imp_iic_wrap_cg_regs, _shift,	\
		&mtk_clk_gate_ops_setclr, CLK_OPS_PARENT_ENABLE)

static const struct mtk_gate imp_iic_wrap_n_clks[] = {
	GATE_IMP_IIC_WRAP(CLK_IMPN_AP_CLOCK_RO_I2C6, "impn_ap_i2c6", "i2c_pseudo", 0),
};

static const struct mtk_gate imp_iic_wrap_w_clks[] = {
	GATE_IMP_IIC_WRAP(CLK_IMPW_AP_CLOCK_RO_I2C0, "impw_ap_i2c0", "i2c_pseudo", 0),
	GATE_IMP_IIC_WRAP(CLK_IMPW_AP_CLOCK_RO_I2C5, "impw_ap_i2c5", "i2c_pseudo", 1),
	GATE_IMP_IIC_WRAP(CLK_IMPW_AP_CLOCK_RO_I2C7, "impw_ap_i2c7", "i2c_pseudo", 2),
};

static const struct mtk_gate imp_iic_wrap_ws_clks[] = {
	GATE_IMP_IIC_WRAP(CLK_IMPWS_AP_CLOCK_RO_I2C1, "impws_ap_i2c1", "i2c_pseudo", 0),
	GATE_IMP_IIC_WRAP(CLK_IMPWS_AP_CLOCK_RO_I2C2, "impws_ap_i2c2", "i2c_pseudo", 1),
	GATE_IMP_IIC_WRAP(CLK_IMPWS_AP_CLOCK_RO_I2C4, "impws_ap_i2c4", "i2c_pseudo", 2),
};

static const struct mtk_clk_desc imp_iic_wrap_n_desc = {
	.clks = imp_iic_wrap_n_clks,
	.num_clks = ARRAY_SIZE(imp_iic_wrap_n_clks),
};

static const struct mtk_clk_desc imp_iic_wrap_w_desc = {
	.clks = imp_iic_wrap_w_clks,
	.num_clks = ARRAY_SIZE(imp_iic_wrap_w_clks),
};

static const struct mtk_clk_desc imp_iic_wrap_ws_desc = {
	.clks = imp_iic_wrap_ws_clks,
	.num_clks = ARRAY_SIZE(imp_iic_wrap_ws_clks),
};

static const struct of_device_id of_match_clk_mt6833_imp_iic_wrap[] = {
	{
		.compatible = "mediatek,mt6833-imp-iic-wrap-n",
		.data = &imp_iic_wrap_n_desc,
	}, {
		.compatible = "mediatek,mt6833-imp-iic-wrap-w",
		.data = &imp_iic_wrap_w_desc,
	}, {
		.compatible = "mediatek,mt6833-imp-iic-wrap-ws",
		.data = &imp_iic_wrap_ws_desc,
	}, {
		/* sentinel */
	}
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6833_imp_iic_wrap);

static struct platform_driver clk_mt6833_imp_iic_wrap_drv = {
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6833-imp_iic_wrap",
		.of_match_table = of_match_clk_mt6833_imp_iic_wrap,
	},
};
module_platform_driver(clk_mt6833_imp_iic_wrap_drv);

MODULE_DESCRIPTION("MediaTek MT6833 I2C Wrapper clocks driver");
MODULE_LICENSE("GPL");
