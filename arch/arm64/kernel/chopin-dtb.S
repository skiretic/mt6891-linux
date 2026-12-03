/*
 * The board device tree, linked into the kernel image itself.
 *
 * setup_arch() replaces the FDT the bootloader handed over with this one.
 * That is not a stylistic choice: MTK's LK applies the dtbo partition on top of
 * the base tree it is given, and refusing/corrupting that step makes LK give up
 * before it ever starts the kernel.  So we hand LK a tree it is happy with
 * (the stock one) and swap in ours a moment later, inside the kernel.
 */
	.section .rodata, "a"
	.balign 8
	.global _binary_chopin_board_dtb_start
	.global _binary_chopin_board_dtb_end
_binary_chopin_board_dtb_start:
#if defined(CONFIG_MT6893_EMBEDDED_DTB_RP4PRO_DRM_GPU_AUDIO)
	.incbin "arch/arm64/kernel/rp4pro-drm-gpu-audio-board.dtb"
#elif defined(CONFIG_MT6893_EMBEDDED_DTB_RP4PRO_DRM_GPU)
	.incbin "arch/arm64/kernel/rp4pro-drm-gpu-board.dtb"
#elif defined(CONFIG_MT6893_EMBEDDED_DTB_RP4PRO_DRM)
	.incbin "arch/arm64/kernel/rp4pro-drm-board.dtb"
#elif defined(CONFIG_MT6893_EMBEDDED_DTB_RP4PRO_GPU)
	.incbin "arch/arm64/kernel/rp4pro-gpu-board.dtb"
#elif defined(CONFIG_MT6893_EMBEDDED_DTB_RP4PRO_AUDIO)
	.incbin "arch/arm64/kernel/rp4pro-audio-board.dtb"
#elif defined(CONFIG_MT6893_EMBEDDED_DTB_RP4PRO)
	.incbin "arch/arm64/kernel/rp4pro-board.dtb"
#else
	.incbin "arch/arm64/kernel/chopin-board.dtb"
#endif
_binary_chopin_board_dtb_end:
