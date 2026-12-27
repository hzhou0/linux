# SPDX-License-Identifier: GPL-2.0-only
# MediaTek vendor connectivity stack (MT6833 CONSYS + MT6631)
subdir-ccflags-y += -I$(src)/compat/include -include $(src)/compat/include/mtk_compat.h
subdir-ccflags-y += -DBTIF_DBG_SUPPORT=0 -Wno-error -Wno-strict-prototypes -Wno-error=strict-prototypes
subdir-ccflags-y += -Wno-null-pointer-subtraction -Wno-cast-function-type-strict -Wno-array-bounds -Wno-missing-prototypes -Wno-incompatible-pointer-types-discards-qualifiers -Wno-visibility -Wno-unused-but-set-variable -Wno-unused-variable -Wno-unused-function -ferror-limit=0
subdir-ccflags-y += -I$(src)/common/common_main/include -I$(src)/common/common_main/linux/include -DMTK_WCN_WMT_STP_EXP_SYMBOL_ABSTRACT
obj-$(CONFIG_MTK_CONNSYS_BTIF) += btif/common/
obj-$(CONFIG_MTK_CONNSYS_WMT) += common/
obj-$(CONFIG_MTK_CONNSYS_BT) += bt/hci/
obj-$(CONFIG_MTK_CONNSYS_WIFI) += wlan/adaptor/
obj-$(CONFIG_MTK_CONNSYS_WIFI) += wlan/core/gen4m/
