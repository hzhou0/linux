/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __SOC_MEDIATEK_MT6833_PM_DOMAINS_H
#define __SOC_MEDIATEK_MT6833_PM_DOMAINS_H

#include <dt-bindings/power/mediatek,mt6833-power.h>

/*
 * The GPU's bus ways, in infracfg_nao. Opened before the bus protection is
 * released and closed before it is applied, so it is listed at both ends.
 */
#define MT6833_MFG1_WAY_EN		0x004c
#define MT6833_MFG1_WAY_EN_GPU		BIT(11)
#define MT6833_MFG1_WAY_EN_MASK		GENMASK(12, 11)
#define MT6833_BUS_PROT_MFG1_WAY					\
		_BUS_PROT(INFRA_NAO, MT6833_MFG1_WAY_EN_GPU,		\
			  MT6833_MFG1_WAY_EN, MT6833_MFG1_WAY_EN,	\
			  MT6833_MFG1_WAY_EN_MASK, MT6833_MFG1_WAY_EN,	\
			  BUS_PROT_INVERTED | BUS_PROT_REG_UPDATE |	\
			  BUS_PROT_IGNORE_CLR_ACK)

#define MT6833_TOP_AXI_PROT_EN_MM_DISP		(BIT(0) | BIT(2) |	\
						 BIT(10) | BIT(12) |	\
						 BIT(16) | BIT(24) |	\
						 BIT(26))
#define MT6833_TOP_AXI_PROT_EN_MM_DISP_2ND	(BIT(1) | BIT(3) |	\
						 BIT(17) | BIT(25) |	\
						 BIT(27))
#define MT6833_TOP_AXI_PROT_EN_MM_2_DISP	BIT(8)
#define MT6833_TOP_AXI_PROT_EN_MM_2_DISP_2ND	BIT(9)
#define MT6833_TOP_AXI_PROT_EN_VDNR_CAM		BIT(15)
#define MT6833_TOP_AXI_PROT_EN_MD		BIT(7)
#define MT6833_TOP_AXI_PROT_EN_VDNR_MD		(BIT(0) | BIT(10) |	\
						 BIT(16))

static enum scpsys_bus_prot_block scpsys_bus_prot_blocks_mt6833[] = {
	BUS_PROT_BLOCK_INFRA,
};

static const struct scpsys_domain_data scpsys_domain_data_mt6833[] = {
	[MT6833_POWER_DOMAIN_AUDIO] = {
		.name = "audio",
		.sta_mask = BIT(22),
		.ctl_offs = 0x0358,
		.pwr_sta_offs = 0x016c,
		.pwr_sta2nd_offs = 0x0170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR(INFRA,
				    MT8192_TOP_AXI_PROT_EN_2_AUDIO,
				    MT8192_TOP_AXI_PROT_EN_2_SET,
				    MT8192_TOP_AXI_PROT_EN_2_CLR,
				    MT8192_TOP_AXI_PROT_EN_2_STA1),
		},
	},
	[MT6833_POWER_DOMAIN_CONN] = {
		.name = "conn",
		.sta_mask = PWR_STATUS_CONN,
		.ctl_offs = 0x0304,
		.pwr_sta_offs = 0x016c,
		.pwr_sta2nd_offs = 0x0170,
		.bp_cfg = {
			BUS_PROT_WR(INFRA,
				    MT8192_TOP_AXI_PROT_EN_CONN,
				    MT8192_TOP_AXI_PROT_EN_SET,
				    MT8192_TOP_AXI_PROT_EN_CLR,
				    MT8192_TOP_AXI_PROT_EN_STA1),
			BUS_PROT_WR(INFRA,
				    MT8192_TOP_AXI_PROT_EN_CONN_2ND,
				    MT8192_TOP_AXI_PROT_EN_SET,
				    MT8192_TOP_AXI_PROT_EN_CLR,
				    MT8192_TOP_AXI_PROT_EN_STA1),
			BUS_PROT_WR(INFRA,
				    MT8192_TOP_AXI_PROT_EN_1_CONN,
				    MT8192_TOP_AXI_PROT_EN_1_SET,
				    MT8192_TOP_AXI_PROT_EN_1_CLR,
				    MT8192_TOP_AXI_PROT_EN_1_STA1),
		},
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6833_POWER_DOMAIN_MFG0] = {
		.name = "mfg0",
		.sta_mask = BIT(2),
		.ctl_offs = 0x0308,
		.pwr_sta_offs = 0x016c,
		.pwr_sta2nd_offs = 0x0170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF | MTK_SCPD_DOMAIN_SUPPLY,
	},
	[MT6833_POWER_DOMAIN_MFG1] = {
		.name = "mfg1",
		.sta_mask = BIT(3),
		.ctl_offs = 0x030c,
		.pwr_sta_offs = 0x016c,
		.pwr_sta2nd_offs = 0x0170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			MT6833_BUS_PROT_MFG1_WAY,
			BUS_PROT_WR_IGN(INFRA, MT8192_TOP_AXI_PROT_EN_1_MFG1,
					MT8192_TOP_AXI_PROT_EN_1_SET,
					MT8192_TOP_AXI_PROT_EN_1_CLR,
					MT8192_TOP_AXI_PROT_EN_1_STA1),
			BUS_PROT_WR_IGN(INFRA, MT8192_TOP_AXI_PROT_EN_2_MFG1,
					MT8192_TOP_AXI_PROT_EN_2_SET,
					MT8192_TOP_AXI_PROT_EN_2_CLR,
					MT8192_TOP_AXI_PROT_EN_2_STA1),
			BUS_PROT_WR_IGN(INFRA, MT8192_TOP_AXI_PROT_EN_MFG1,
					MT8192_TOP_AXI_PROT_EN_SET,
					MT8192_TOP_AXI_PROT_EN_CLR,
					MT8192_TOP_AXI_PROT_EN_STA1),
			BUS_PROT_WR_IGN(INFRA, MT8192_TOP_AXI_PROT_EN_2_MFG1_2ND,
					MT8192_TOP_AXI_PROT_EN_2_SET,
					MT8192_TOP_AXI_PROT_EN_2_CLR,
					MT8192_TOP_AXI_PROT_EN_2_STA1),
			MT6833_BUS_PROT_MFG1_WAY,
		},
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF | MTK_SCPD_DOMAIN_SUPPLY,
	},
	[MT6833_POWER_DOMAIN_MFG2] = {
		.name = "mfg2",
		.sta_mask = BIT(4),
		.ctl_offs = 0x0310,
		.pwr_sta_offs = 0x016c,
		.pwr_sta2nd_offs = 0x0170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6833_POWER_DOMAIN_MFG3] = {
		.name = "mfg3",
		.sta_mask = BIT(5),
		.ctl_offs = 0x0314,
		.pwr_sta_offs = 0x016c,
		.pwr_sta2nd_offs = 0x0170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6833_POWER_DOMAIN_DISP] = {
		.name = "disp",
		.sta_mask = BIT(21),
		.ctl_offs = 0x0354,
		.pwr_sta_offs = 0x016c,
		.pwr_sta2nd_offs = 0x0170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, MT6833_TOP_AXI_PROT_EN_MM_DISP,
					MT8192_TOP_AXI_PROT_EN_MM_SET,
					MT8192_TOP_AXI_PROT_EN_MM_CLR,
					MT8192_TOP_AXI_PROT_EN_MM_STA1),
			BUS_PROT_WR_IGN(INFRA, MT6833_TOP_AXI_PROT_EN_MM_2_DISP,
					MT8192_TOP_AXI_PROT_EN_MM_2_SET,
					MT8192_TOP_AXI_PROT_EN_MM_2_CLR,
					MT8192_TOP_AXI_PROT_EN_MM_2_STA1),
			BUS_PROT_WR_IGN(INFRA, MT8192_TOP_AXI_PROT_EN_DISP,
					MT8192_TOP_AXI_PROT_EN_SET,
					MT8192_TOP_AXI_PROT_EN_CLR,
					MT8192_TOP_AXI_PROT_EN_STA1),
			BUS_PROT_WR_IGN(INFRA, MT6833_TOP_AXI_PROT_EN_MM_DISP_2ND,
					MT8192_TOP_AXI_PROT_EN_MM_SET,
					MT8192_TOP_AXI_PROT_EN_MM_CLR,
					MT8192_TOP_AXI_PROT_EN_MM_STA1),
			BUS_PROT_WR_IGN(INFRA, MT6833_TOP_AXI_PROT_EN_MM_2_DISP_2ND,
					MT8192_TOP_AXI_PROT_EN_MM_2_SET,
					MT8192_TOP_AXI_PROT_EN_MM_2_CLR,
					MT8192_TOP_AXI_PROT_EN_MM_2_STA1),
		},
	},
	[MT6833_POWER_DOMAIN_ISP] = {
		.name = "isp",
		.sta_mask = BIT(13),
		.ctl_offs = 0x0334,
		.pwr_sta_offs = 0x016c,
		.pwr_sta2nd_offs = 0x0170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR(INFRA,
				    MT8192_TOP_AXI_PROT_EN_MM_2_ISP,
				    MT8192_TOP_AXI_PROT_EN_MM_2_SET,
				    MT8192_TOP_AXI_PROT_EN_MM_2_CLR,
				    MT8192_TOP_AXI_PROT_EN_MM_2_STA1),
			BUS_PROT_WR(INFRA,
				    MT8192_TOP_AXI_PROT_EN_MM_2_ISP_2ND,
				    MT8192_TOP_AXI_PROT_EN_MM_2_SET,
				    MT8192_TOP_AXI_PROT_EN_MM_2_CLR,
				    MT8192_TOP_AXI_PROT_EN_MM_2_STA1),
		},
	},
	[MT6833_POWER_DOMAIN_CAM] = {
		.name = "cam",
		.sta_mask = BIT(23),
		.ctl_offs = 0x035c,
		.pwr_sta_offs = 0x016c,
		.pwr_sta2nd_offs = 0x0170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR(INFRA,
				    MT8192_TOP_AXI_PROT_EN_2_CAM,
				    MT8192_TOP_AXI_PROT_EN_2_SET,
				    MT8192_TOP_AXI_PROT_EN_2_CLR,
				    MT8192_TOP_AXI_PROT_EN_2_STA1),
			BUS_PROT_WR(INFRA,
				    MT8192_TOP_AXI_PROT_EN_MM_CAM,
				    MT8192_TOP_AXI_PROT_EN_MM_SET,
				    MT8192_TOP_AXI_PROT_EN_MM_CLR,
				    MT8192_TOP_AXI_PROT_EN_MM_STA1),
			BUS_PROT_WR(INFRA,
				    MT8192_TOP_AXI_PROT_EN_1_CAM,
				    MT8192_TOP_AXI_PROT_EN_1_SET,
				    MT8192_TOP_AXI_PROT_EN_1_CLR,
				    MT8192_TOP_AXI_PROT_EN_1_STA1),
			BUS_PROT_WR(INFRA,
				    MT8192_TOP_AXI_PROT_EN_MM_CAM_2ND,
				    MT8192_TOP_AXI_PROT_EN_MM_SET,
				    MT8192_TOP_AXI_PROT_EN_MM_CLR,
				    MT8192_TOP_AXI_PROT_EN_MM_STA1),
			BUS_PROT_WR(INFRA,
				    MT6833_TOP_AXI_PROT_EN_VDNR_CAM,
				    MT8192_TOP_AXI_PROT_EN_VDNR_SET,
				    MT8192_TOP_AXI_PROT_EN_VDNR_CLR,
				    MT8192_TOP_AXI_PROT_EN_VDNR_STA1),
		},
	},
	[MT6833_POWER_DOMAIN_CAM_RAWA] = {
		.name = "cam_rawa",
		.sta_mask = BIT(24),
		.ctl_offs = 0x0360,
		.pwr_sta_offs = 0x016c,
		.pwr_sta2nd_offs = 0x0170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
	},
	[MT6833_POWER_DOMAIN_VENC] = {
		.name = "venc",
		.sta_mask = BIT(18),
		.ctl_offs = 0x0348,
		.pwr_sta_offs = 0x016c,
		.pwr_sta2nd_offs = 0x0170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR(INFRA,
				    MT8192_TOP_AXI_PROT_EN_MM_VENC,
				    MT8192_TOP_AXI_PROT_EN_MM_SET,
				    MT8192_TOP_AXI_PROT_EN_MM_CLR,
				    MT8192_TOP_AXI_PROT_EN_MM_STA1),
			BUS_PROT_WR(INFRA,
				    MT8192_TOP_AXI_PROT_EN_MM_VENC_2ND,
				    MT8192_TOP_AXI_PROT_EN_MM_SET,
				    MT8192_TOP_AXI_PROT_EN_MM_CLR,
				    MT8192_TOP_AXI_PROT_EN_MM_STA1),
		},
	},
	[MT6833_POWER_DOMAIN_MD] = {
		.name = "md",
		.sta_mask = BIT(0),
		.ctl_offs = 0x0300,
		.pwr_sta_offs = 0x016c,
		/* The modem has no second status bit. */
		.pwr_sta2nd_offs = 0x016c,
		.ext_buck_iso_offs = 0x0398,
		.ext_buck_iso_mask = GENMASK(1, 0),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, MT6833_TOP_AXI_PROT_EN_MD,
					MT8192_TOP_AXI_PROT_EN_SET,
					MT8192_TOP_AXI_PROT_EN_CLR,
					MT8192_TOP_AXI_PROT_EN_STA1),
			BUS_PROT_WR_IGN(INFRA, MT6833_TOP_AXI_PROT_EN_VDNR_MD,
					MT8192_TOP_AXI_PROT_EN_VDNR_SET,
					MT8192_TOP_AXI_PROT_EN_VDNR_CLR,
					MT8192_TOP_AXI_PROT_EN_VDNR_STA1),
		},
		.caps = MTK_SCPD_MODEM_PWRSEQ | MTK_SCPD_EXT_BUCK_ISO,
	},
};

static const struct scpsys_soc_data mt6833_scpsys_data = {
	.domains_data = scpsys_domain_data_mt6833,
	.num_domains = ARRAY_SIZE(scpsys_domain_data_mt6833),
	.bus_prot_blocks = scpsys_bus_prot_blocks_mt6833,
	.num_bus_prot_blocks = ARRAY_SIZE(scpsys_bus_prot_blocks_mt6833),
};

#endif
