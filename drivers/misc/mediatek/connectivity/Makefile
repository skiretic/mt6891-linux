# SPDX-License-Identifier: GPL-2.0
#
# MT6893 connectivity stack (downstream CONNAC2X2 SOC3_0 fullmac port).
# MTK_COMBO=y: built in (conninfra starts the sub-drivers at late_initcall).
# MTK_COMBO=m: one module per directory, as the stock Android build
# (connadp.ko, conninfra.ko, connfem.ko, wmt_chrdev_wifi.ko,
# wlan_drv_gen4m_6893.ko, bt_drv_6893.ko); each has its own module_init.

obj-$(CONFIG_MTK_COMBO) += connadp/
obj-$(CONFIG_MTK_COMBO) += conninfra/
obj-$(CONFIG_MTK_COMBO) += connfem/
obj-$(CONFIG_MTK_COMBO_BT) += bt/mt66xx/btif/
obj-$(CONFIG_MTK_COMBO_WIFI) += wlan_adaptor/
obj-$(CONFIG_MTK_COMBO_WIFI) += wlan_drv_gen4m/

export CONFIG_MTK_COMBO_WIFI_HIF := axi
export CONNAC_VER := 2_0
export MTK_COMBO_CHIP := CONNAC2X2_SOC3_0
export WLAN_CHIP_ID := 6893
export MTK_ANDROID_WMT := y
export MTK_ANDROID_EMI := y
export WIFI_IP_SET := 1
export MTK_WLAN_SERVICE := yes
# Match the stock Android user build; mode 0 is invalid for the downstream
# conninfra firmware interface and was being written into CONN SYSRAM.
export TARGET_BUILD_VARIANT := user
export MODULE_NAME := wlan_drv_gen4m_6893
export CONFIG_MTK_CONNSYS_DEDICATED_LOG_PATH := y
# Tell the downstream wlan Makefile this is a built-in driver so it does not
# define symbols that mainline cfg80211 already provides (e.g. is_world_regdom).
# Module builds must not set it: it selects the built-in init chain
# (conninfra -> do_connectivity_driver_init -> mtk_wcn_wlan_gen4_init).
ifeq ($(CONFIG_MTK_COMBO),y)
export KBUILD_SUBDIR_CCFLAGS += MTK_WCN_REMOVE_KERNEL_MODULE
endif
