// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6833 MIPI CSI-2 receiver PHY, D-PHY mode
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/units.h>

#include "phy-mtk-io.h"

#define MT6833_CSI_NUM_PORTS		4

/* Each port has an analog page for each of its halves, then a digital page */
#define CSI_PORT_OFFSET			0x4000
#define CSI_HALF_OFFSET			0x1000
#define CSI_DIG_OFFSET			0x2000

/* Analog part, once per half */
#define CSI_ANA00			0x00
#define ANA00_BG_CORE_EN		BIT(0)
#define ANA00_BG_LPF_EN			BIT(1)
#define ANA00_L0_CKSEL			BIT(8)
#define ANA00_L1_CKSEL			BIT(9)
#define ANA00_L2_CKSEL			BIT(10)
#define ANA00_CKSEL			GENMASK(10, 8)
#define ANA00_CKMODE			GENMASK(14, 12)
#define ANA00_CKMODE_NONE		0
#define ANA00_CKMODE_L2			4
#define ANA00_CPHY_EN			BIT(20)
#define ANA00_RESERVED			GENMASK(22, 21)

#define CSI_ANA04			0x04
#define ANA04_VREF_SEL			GENMASK(2, 0)
#define ANA04_VCM_SEL			GENMASK(6, 4)
#define ANA04_CDR_DELAY			GENMASK(11, 8)
#define ANA04_CDR_WIDTH			GENMASK(18, 16)

#define CSI_ANA08			0x08
#define ANA08_L0P_TRIM			GENMASK(4, 0)
#define ANA08_L0N_TRIM			GENMASK(12, 8)
#define ANA08_RESERVED			GENMASK(17, 16)
#define ANA08_BIAS_LO			GENMASK(26, 24)
#define ANA08_BIAS_HI			GENMASK(30, 28)

/* The trims of lanes 1 and 2, with the layout of ANA08 */
#define CSI_ANA0C			0x0c
#define CSI_ANA10			0x10

#define CSI_ANA14			0x14
#define ANA14_EQ_IS			GENMASK(1, 0)
#define ANA14_EQ_BW			GENMASK(3, 2)
#define ANA14_EQ_EN			GENMASK(5, 4)
#define ANA14_EQ_MODE			BIT(6)
#define ANA14_EQ_SR0			GENMASK(11, 8)
#define ANA14_EQ_SR1			GENMASK(15, 12)

/* Offset calibration, four fields in each register */
#define CSI_ANA18			0x18
#define CSI_ANA1C			0x1c
#define ANA18_OS_CAL			(GENMASK(5, 0) | GENMASK(13, 8) | \
					 GENMASK(21, 16) | GENMASK(29, 24))
#define ANA18_OS_CAL_DEFAULT		0x00090909

#define CSI_ANA20			0x20
#define ANA20_OS_CAL_EN			GENMASK(21, 16)

#define CSI_ANA24			0x24
#define ANA24_RESERVED			GENMASK(31, 16)
#define ANA24_RESERVED_DEFAULT		0x3003

#define CSI_ANAF0			0xf0
#define ANAF0_RESERVED			GENMASK(17, 16)

/* Digital part */
#define CSI_DIG_LANE_EN			0x00
#define DIG_LANE_EN_DATA		GENMASK(3, 0)
#define DIG_LANE_EN_CLK			BIT(8)
#define DIG_LANE_EN_LINK		GENMASK(11, 8)

#define CSI_DIG_LANE_SEL		0x04
#define DIG_LANE_SEL			GENMASK(22, 0)
#define DIG_LANE_SEL_BOTH_HALVES	0x00403102
#define DIG_LANE_SEL_CK_EN		BIT(31)

#define CSI_DIG_CLK_LANE_PARAM(n)	(0x10 + 4 * (n))
#define DIG_CLK_LANE_SETTLE		GENMASK(23, 16)

#define CSI_DIG_DATA_LANE_PARAM(n)	(0x20 + 4 * (n))
#define DIG_DATA_LANE_PREPARE		GENMASK(7, 0)
#define DIG_DATA_LANE_TRAIL		GENMASK(15, 8)
#define DIG_DATA_LANE_SETTLE		GENMASK(23, 16)
#define DIG_DATA_LANE_SLOW		BIT(29)

#define CSI_TRIM_DEFAULT		0x10
#define CSI_EQ_FAST_RATE		(2900UL * HZ_PER_MHZ)
#define CSI_SLOW_RATE			(800UL * HZ_PER_MHZ)

struct mt6833_csi_port {
	void __iomem *base;
	struct phy *phy;
	unsigned long lane_rate;
	unsigned int num_lanes;
	u32 trim;
};

struct mt6833_csi_phy {
	struct mt6833_csi_port ports[MT6833_CSI_NUM_PORTS];
};

static void mt6833_csi_set_trim(void __iomem *reg, u32 trim)
{
	mtk_phy_update_bits(reg, ANA08_L0P_TRIM | ANA08_L0N_TRIM,
			    FIELD_PREP(ANA08_L0P_TRIM, trim) |
			    FIELD_PREP(ANA08_L0N_TRIM, trim));
}

static void mt6833_csi_half_init(struct mt6833_csi_port *port, unsigned int half)
{
	void __iomem *base = port->base + half * CSI_HALF_OFFSET;
	bool fast = port->lane_rate >= CSI_EQ_FAST_RATE;
	/* The fuses hold six trims of five bits, half A first, from bit 31 */
	u32 trims = port->trim >> (half ? 2 : 17);
	/* The clock is on the last lane of half A */
	u32 ckmode = half ? ANA00_CKMODE_NONE : ANA00_CKMODE_L2;

	mtk_phy_update_bits(base + CSI_ANA04,
			    ANA04_VREF_SEL | ANA04_VCM_SEL |
			    ANA04_CDR_DELAY | ANA04_CDR_WIDTH,
			    FIELD_PREP(ANA04_VREF_SEL, 4) |
			    FIELD_PREP(ANA04_VCM_SEL, 4) |
			    FIELD_PREP(ANA04_CDR_DELAY, 8) |
			    FIELD_PREP(ANA04_CDR_WIDTH, 2));
	mtk_phy_update_bits(base + CSI_ANA08,
			    ANA08_BIAS_HI | ANA08_BIAS_LO | ANA08_RESERVED,
			    FIELD_PREP(ANA08_BIAS_HI, 4) |
			    FIELD_PREP(ANA08_BIAS_LO, 4));
	mtk_phy_update_field(base + CSI_ANA24, ANA24_RESERVED,
			     ANA24_RESERVED_DEFAULT);
	mtk_phy_update_field(base + CSI_ANAF0, ANAF0_RESERVED, 2);

	if (port->trim) {
		mt6833_csi_set_trim(base + CSI_ANA08, (trims >> 10) & 0x1f);
		mt6833_csi_set_trim(base + CSI_ANA0C, (trims >> 5) & 0x1f);
		mt6833_csi_set_trim(base + CSI_ANA10, trims & 0x1f);
	} else {
		mt6833_csi_set_trim(base + CSI_ANA08, CSI_TRIM_DEFAULT);
		mt6833_csi_set_trim(base + CSI_ANA0C, CSI_TRIM_DEFAULT);
		mt6833_csi_set_trim(base + CSI_ANA10, CSI_TRIM_DEFAULT);
	}

	mtk_phy_update_bits(base + CSI_ANA18, ANA18_OS_CAL, ANA18_OS_CAL_DEFAULT);
	mtk_phy_update_bits(base + CSI_ANA1C, ANA18_OS_CAL, ANA18_OS_CAL_DEFAULT);

	mtk_phy_update_bits(base + CSI_ANA00,
			    ANA00_CPHY_EN | ANA00_RESERVED | ANA00_CKSEL |
			    ANA00_CKMODE,
			    ANA00_L0_CKSEL | ANA00_L1_CKSEL | ANA00_L2_CKSEL |
			    FIELD_PREP(ANA00_CKMODE, ckmode));

	mtk_phy_update_bits(base + CSI_ANA14,
			    ANA14_EQ_IS | ANA14_EQ_BW | ANA14_EQ_EN |
			    ANA14_EQ_MODE | ANA14_EQ_SR0 | ANA14_EQ_SR1,
			    FIELD_PREP(ANA14_EQ_IS, fast ? 3 : 1) |
			    FIELD_PREP(ANA14_EQ_BW, 1) |
			    FIELD_PREP(ANA14_EQ_EN, fast ? 3 : 0) |
			    ANA14_EQ_MODE |
			    FIELD_PREP(ANA14_EQ_SR0, fast ? 1 : 0));
}

static void mt6833_csi_half_power_off(void __iomem *base)
{
	mtk_phy_clear_bits(base + CSI_ANA20, ANA20_OS_CAL_EN);
	mtk_phy_clear_bits(base + CSI_ANA00, ANA00_BG_CORE_EN | ANA00_BG_LPF_EN);
}

static int mt6833_csi_power_off(struct phy *phy)
{
	struct mt6833_csi_port *port = phy_get_drvdata(phy);

	mtk_phy_clear_bits(port->base + CSI_DIG_OFFSET + CSI_DIG_LANE_EN,
			   DIG_LANE_EN_LINK | DIG_LANE_EN_DATA);
	mt6833_csi_half_power_off(port->base);
	mt6833_csi_half_power_off(port->base + CSI_HALF_OFFSET);

	return 0;
}

static int mt6833_csi_power_on(struct phy *phy)
{
	struct mt6833_csi_port *port = phy_get_drvdata(phy);
	void __iomem *half_a = port->base;
	void __iomem *half_b = port->base + CSI_HALF_OFFSET;
	void __iomem *dig = port->base + CSI_DIG_OFFSET;

	if (!port->lane_rate)
		return -EINVAL;

	mt6833_csi_half_init(port, 0);
	mt6833_csi_half_init(port, 1);

	for (unsigned int i = 0; i < 4; i++)
		mtk_phy_update_bits(dig + CSI_DIG_DATA_LANE_PARAM(i),
				    DIG_DATA_LANE_SETTLE | DIG_DATA_LANE_TRAIL |
				    DIG_DATA_LANE_PREPARE | DIG_DATA_LANE_SLOW,
				    FIELD_PREP(DIG_DATA_LANE_SETTLE, 0x20) |
				    FIELD_PREP(DIG_DATA_LANE_TRAIL, 0x17) |
				    FIELD_PREP(DIG_DATA_LANE_PREPARE, 2) |
				    FIELD_PREP(DIG_DATA_LANE_SLOW,
					       port->lane_rate < CSI_SLOW_RATE));
	mtk_phy_clear_bits(dig + CSI_DIG_CLK_LANE_PARAM(0), DIG_CLK_LANE_SETTLE);
	mtk_phy_clear_bits(dig + CSI_DIG_CLK_LANE_PARAM(1), DIG_CLK_LANE_SETTLE);

	mt6833_csi_half_power_off(half_a);
	mt6833_csi_half_power_off(half_b);
	fsleep(200);
	mtk_phy_set_bits(half_a + CSI_ANA00, ANA00_BG_CORE_EN);
	mtk_phy_set_bits(half_b + CSI_ANA00, ANA00_BG_CORE_EN);
	fsleep(30);
	mtk_phy_set_bits(half_a + CSI_ANA00, ANA00_BG_LPF_EN);
	mtk_phy_set_bits(half_b + CSI_ANA00, ANA00_BG_LPF_EN);
	udelay(1);
	mtk_phy_set_bits(half_a + CSI_ANA20, ANA20_OS_CAL_EN);
	mtk_phy_set_bits(half_b + CSI_ANA20, ANA20_OS_CAL_EN);
	udelay(1);

	mtk_phy_update_field(dig + CSI_DIG_LANE_SEL, DIG_LANE_SEL,
			     DIG_LANE_SEL_BOTH_HALVES);
	mtk_phy_set_bits(dig + CSI_DIG_LANE_EN, DIG_LANE_EN_LINK | BIT(0));
	mtk_phy_set_bits(dig + CSI_DIG_LANE_SEL, DIG_LANE_SEL_CK_EN);

	return 0;
}

static int mt6833_csi_configure(struct phy *phy, union phy_configure_opts *opts)
{
	struct mt6833_csi_port *port = phy_get_drvdata(phy);
	struct phy_configure_opts_mipi_dphy *cfg = &opts->mipi_dphy;

	if (!cfg->hs_clk_rate || !cfg->lanes || cfg->lanes > 4)
		return -EINVAL;

	port->lane_rate = cfg->hs_clk_rate;
	port->num_lanes = cfg->lanes;

	return 0;
}

static const struct phy_ops mt6833_csi_phy_ops = {
	.configure = mt6833_csi_configure,
	.power_on = mt6833_csi_power_on,
	.power_off = mt6833_csi_power_off,
	.owner = THIS_MODULE,
};

static struct phy *mt6833_csi_xlate(struct device *dev,
				    const struct of_phandle_args *args)
{
	struct mt6833_csi_phy *priv = dev_get_drvdata(dev);

	if (args->args_count != 1 || args->args[0] >= MT6833_CSI_NUM_PORTS)
		return ERR_PTR(-EINVAL);

	return priv->ports[args->args[0]].phy;
}

static int mt6833_csi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct phy_provider *provider;
	struct mt6833_csi_phy *priv;
	void __iomem *base;
	int ret;

	priv = devm_kzalloc_obj(dev, *priv);
	if (!priv)
		return -ENOMEM;
	dev_set_drvdata(dev, priv);

	base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base))
		return PTR_ERR(base);

	for (unsigned int i = 0; i < MT6833_CSI_NUM_PORTS; i++) {
		struct mt6833_csi_port *port = &priv->ports[i];
		char name[8];

		snprintf(name, sizeof(name), "trim%u", i);
		ret = nvmem_cell_read_u32(dev, name, &port->trim);
		if (ret)
			return dev_err_probe(dev, ret, "failed to read %s\n", name);

		port->base = base + i * CSI_PORT_OFFSET;
		port->phy = devm_phy_create(dev, NULL, &mt6833_csi_phy_ops);
		if (IS_ERR(port->phy))
			return dev_err_probe(dev, PTR_ERR(port->phy),
					     "failed to create the PHY\n");
		phy_set_drvdata(port->phy, port);
	}

	provider = devm_of_phy_provider_register(dev, mt6833_csi_xlate);

	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id mt6833_csi_of_match[] = {
	{ .compatible = "mediatek,mt6833-csi-rx" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mt6833_csi_of_match);

static struct platform_driver mt6833_csi_driver = {
	.probe = mt6833_csi_probe,
	.driver = {
		.name = "mt6833-csi-phy",
		.of_match_table = mt6833_csi_of_match,
	},
};
module_platform_driver(mt6833_csi_driver);

MODULE_DESCRIPTION("MediaTek MT6833 MIPI CSI-2 receiver PHY driver");
MODULE_LICENSE("GPL");
