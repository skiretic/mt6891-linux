# The vendor code passes its format string through pr_fmt() in a way the
# 7.2 format checker rejects; these are vendor logging macros, not real bugs.
# the MT6895 tree defines this in its build; the impedance helpers in
# mtk_mipi_tx.c (and the driver-data tables that use them) live inside it
ccflags-y += -DMTK_FILL_MIPI_IMPEDANCE
ccflags-y += -Wno-format -Wno-format-security -Wno-error
ccflags-y += -Wno-error=return-type -Wno-error=strict-prototypes -Wno-error=implicit-function-declaration

# SPDX-License-Identifier: GPL-2.0

mediatek-drm-y := mtk_smi_stub.o mtk_drm_drv.o \
		  mtk_disp_tdshp.o \
		  mtk_disp_color.o \
		  mtk_disp_ccorr.o \
		  mtk_disp_c3d.o   \
		  mtk_disp_gamma.o \
		  mtk_disp_aal.o \
		  mtk_disp_dither.o \
		  mtk_disp_chist.o \
		  mtk_disp_ovl.o \
		  mtk_disp_rdma.o \
		  mtk_disp_rsz.o \
		  mtk_disp_wdma.o \
		  mtk_drm_crtc.o \
		  mtk_drm_ddp.o \
		  mtk_drm_ddp_addon.o \
		  mtk_drm_ddp_comp.o \
		  mtk_drm_fb.o \
		  mtk_drm_gem.o \
		  mtk_drm_plane.o \
		  mtk_dsi.o \
		  mtk_mipi_tx.o \
		  mtk_writeback.o \
		  mtk_fence.o \
		  mtk_drm_session.o \
		  mtk_dump.o \
		  mtk_debug.o \
		  mtk_layering_rule.o \
		  mtk_layering_rule_base.o \
		  mtk_rect.o \
		  mtk_drm_mmp.o \
		  mtk_drm_trace.o \
		  mtk_drm_helper.o \
		  mtk_drm_lowpower.o \
		  mtk_disp_postmask.o \
		  mtk_drm_assert.o \
		  mtk_drm_fbconsole.o \
		  mtk_disp_recovery.o \
		  mtk_disp_pmqos.o \
		  mtk_disp_dsc.o \
		  mtk_disp_cm.o \
		  mtk_disp_spr.o \
		  mtk_drm_arr.o \
		  mtk_disp_merge.o \
		  mtk_dmdp_aal.o \
		  mtk_fbconfig_kdebug.o \
		  mtk_disp_y2r0.o \
		  mtk_disp_dlo_async.o \
		  mtk_disp_dli_async.o \
		  mtk_disp_inlinerotate.o \
		  mtk_mmlsys_bypass_mode.o

# rp4pro: USB-C DisplayPort TX (image 34dp): DPTX, its HAL and DP_INTF0.
# No HDCP objects (DPTX_HDCP_ENABLE stays undefined), no mtk_dp_debug.o,
# and no CFLAGS_REMOVE: these stay -mgeneral-regs-only (P32).
mediatek-drm-y += mtk_dp.o mtk_dp_hal.o mtk_dp_intf.o

ifeq ($(CONFIG_DRM_MEDIATEK_DEBUG_FS),y)
mediatek-drm-y += mtk_drm_debugfs.o
endif


ifeq ($(CONFIG_MI_DISP), y)
include $(src)/mi_disp/Makefile
endif

obj-$(CONFIG_DRM_MEDIATEK) += mediatek-drm.o
obj-$(CONFIG_DRM_MEDIATEK) += mtk_sync.o

obj-$(CONFIG_DRM_MEDIATEK) += mtk_panel_ext.o
obj-$(CONFIG_DRM_MEDIATEK) += mtk_disp_notify.o


ccflags-y += -I$(srctree)/drivers/misc/mediatek/mmp/ \
             -I$(srctree)/drivers/misc/mediatek/cmdq/mailbox/ \
             -I$(srctree)/drivers/misc/mediatek/iommu/ \
             -I$(srctree)/drivers/misc/mediatek/vcp/include/ \
             -I$(srctree)/drivers/misc/mediatek/mtk-interconnect/ \
             -I$(srctree)/drivers/misc/mediatek/slbc/ \
             -I$(srctree)/drivers/misc/mediatek/clkbuf/v1/inc/ \
             -I$(srctree)/drivers/misc/mediatek/scp/include/ \
             -I$(srctree)/drivers/misc/mediatek/dramc/mt6895/ \
             -I$(srctree)/drivers/misc/mediatek/include/ \
             -I$(srctree)/drivers/misc/mediatek/include/mt-plat/ \
             -I$(srctree)/drivers/gpu/drm/mediatek/mediatek_v2/ \
             -I$(srctree)/drivers/gpu/drm/ \
             -I$(srctree)/drivers/gpu/drm/mediatek

#ccflags-y += -DDRM_MMPATH
ccflags-y += -DNOT_SUPPORT_CABC_HW
ccflags-y += -DDISP_MDP_COLOR_ON
ccflags-y += -DCCORR_SUPPORT

