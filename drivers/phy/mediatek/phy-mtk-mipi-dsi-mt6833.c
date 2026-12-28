// SPDX-License-Identifier: GPL-2.0
/*
 * MT6833 MIPI TX in C-PHY mode
 *
 * Copyright (c) 2020 MediaTek Inc.
 */

#include "phy-mtk-io.h"
#include "phy-mtk-mipi-dsi.h"

#define MIPITX_LANE_CON		0x000c
#define RG_DSI_CPHY_EN			BIT(3)
#define RG_DSI_BG_LPF_EN		BIT(6)
#define RG_DSI_BG_CORE_EN		BIT(7)
#define MIPITX_VOLTAGE_SEL	0x0010
#define MIPITX_PRESERVED	0x0014
#define MIPITX_PLL_PWR		0x0028
#define AD_DSI_PLL_SDM_PWR_ON		BIT(0)
#define AD_DSI_PLL_SDM_ISO_EN		BIT(1)
#define MIPITX_PLL_CON0		0x002c
#define MIPITX_PLL_CON1		0x0030
#define RG_DSI_PLL_EN			BIT(4)
#define RG_DSI_PLL_POSDIV		GENMASK(10, 8)
#define MIPITX_PLL_CON4		0x003c
#define MIPITX_PHY_SEL0		0x0040
#define MIPITX_PHY_SEL1		0x0044
#define MIPITX_PHY_SEL2		0x0048
#define MIPITX_PHY_SEL3		0x004c

static int mtk_mipi_tx_cphy_pll_enable(struct clk_hw *hw)
{
	struct mtk_mipi_tx *mipi_tx = mtk_mipi_tx_from_clk_hw(hw);
	void __iomem *base = mipi_tx->regs;
	unsigned int posdiv;
	u64 pcw;

	dev_dbg(mipi_tx->dev, "enable: %u symbols/s\n", mipi_tx->data_rate);

	if (mipi_tx->data_rate >= 2000000000)
		posdiv = 0;
	else if (mipi_tx->data_rate >= 1000000000)
		posdiv = 1;
	else if (mipi_tx->data_rate >= 500000000)
		posdiv = 2;
	else if (mipi_tx->data_rate > 250000000)
		posdiv = 3;
	else if (mipi_tx->data_rate >= 125000000)
		posdiv = 4;
	else
		return -EINVAL;

	writel(0x4444236a, base + MIPITX_VOLTAGE_SEL);
	writel(0, base + MIPITX_PRESERVED);
	writel(0x00ff12e0, base + MIPITX_PLL_CON4);

	writel(RG_DSI_BG_CORE_EN | RG_DSI_CPHY_EN, base + MIPITX_LANE_CON);
	writel(RG_DSI_BG_CORE_EN | RG_DSI_BG_LPF_EN | RG_DSI_CPHY_EN,
	       base + MIPITX_LANE_CON);

	mtk_phy_set_bits(base + MIPITX_PLL_PWR, AD_DSI_PLL_SDM_PWR_ON);
	mtk_phy_clear_bits(base + MIPITX_PLL_CON1, RG_DSI_PLL_EN);
	udelay(30);
	mtk_phy_clear_bits(base + MIPITX_PLL_PWR, AD_DSI_PLL_SDM_ISO_EN);
	pcw = div_u64((u64)mipi_tx->data_rate << (24 + posdiv), 26000000);
	writel(pcw, base + MIPITX_PLL_CON0);
	mtk_phy_update_field(base + MIPITX_PLL_CON1, RG_DSI_PLL_POSDIV, posdiv);
	mtk_phy_set_bits(base + MIPITX_PLL_CON1, RG_DSI_PLL_EN);
	udelay(50);

	return 0;
}

static void mtk_mipi_tx_cphy_pll_disable(struct clk_hw *hw)
{
	struct mtk_mipi_tx *mipi_tx = mtk_mipi_tx_from_clk_hw(hw);
	void __iomem *base = mipi_tx->regs;

	mtk_phy_clear_bits(base + MIPITX_PLL_CON1, RG_DSI_PLL_EN);

	mtk_phy_set_bits(base + MIPITX_PLL_PWR, AD_DSI_PLL_SDM_ISO_EN);
	mtk_phy_clear_bits(base + MIPITX_PLL_PWR, AD_DSI_PLL_SDM_PWR_ON);

	writel(RG_DSI_BG_CORE_EN, base + MIPITX_LANE_CON);
	writel(0, base + MIPITX_LANE_CON);
}

static int mtk_mipi_tx_cphy_pll_determine_rate(struct clk_hw *hw,
					       struct clk_rate_request *req)
{
	req->rate = clamp_val(req->rate, 125000000, 2500000000UL);

	return 0;
}

static const struct clk_ops mtk_mipi_tx_cphy_pll_ops = {
	.enable = mtk_mipi_tx_cphy_pll_enable,
	.disable = mtk_mipi_tx_cphy_pll_disable,
	.determine_rate = mtk_mipi_tx_cphy_pll_determine_rate,
	.set_rate = mtk_mipi_tx_pll_set_rate,
	.recalc_rate = mtk_mipi_tx_pll_recalc_rate,
};

static void mtk_mipi_tx_cphy_power_on_signal(struct phy *phy)
{
	struct mtk_mipi_tx *mipi_tx = phy_get_drvdata(phy);
	void __iomem *base = mipi_tx->regs;

	/* Map the pads to three trios in their default order */
	writel(0x65432101, base + MIPITX_PHY_SEL0);
	writel(0x24210987, base + MIPITX_PHY_SEL1);
	writel(0x68543102, base + MIPITX_PHY_SEL2);
	writel(0x00000007, base + MIPITX_PHY_SEL3);
}

static void mtk_mipi_tx_cphy_power_off_signal(struct phy *phy)
{
	/* Disabling the PLL also turns off the pads */
}

const struct mtk_mipitx_data mt6833_mipitx_data = {
	.mipi_tx_clk_ops = &mtk_mipi_tx_cphy_pll_ops,
	.mipi_tx_enable_signal = mtk_mipi_tx_cphy_power_on_signal,
	.mipi_tx_disable_signal = mtk_mipi_tx_cphy_power_off_signal,
};
