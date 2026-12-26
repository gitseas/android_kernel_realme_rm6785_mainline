/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MTK_PLATFORM_COMMON_H_
#define _MTK_PLATFORM_COMMON_H_
struct platform_device;
struct kbase_device;
static inline int mtk_platform_init(struct platform_device *pdev, struct kbase_device *kbdev) { return 0; }
static inline int mtk_common_init(struct platform_device *pdev, struct kbase_device *kbdev) { return 0; }
static inline int mtk_common_deinit(struct platform_device *pdev, struct kbase_device *kbdev) { return 0; }
static inline void proc_mali_register(void) {}
static inline int mtk_kbase_gpu_debug_log(void) { return 0; }
#endif
