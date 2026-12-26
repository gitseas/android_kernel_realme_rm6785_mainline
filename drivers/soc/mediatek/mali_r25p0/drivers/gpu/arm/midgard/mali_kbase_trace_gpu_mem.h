/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _KBASE_TRACE_GPU_MEM_H_
#define _KBASE_TRACE_GPU_MEM_H_

#include <mali_kbase.h>

static inline void kbase_trace_gpu_mem_usage_dec(struct kbase_device *kbdev,
		struct kbase_context *kctx, size_t pages) {}
static inline void kbase_trace_gpu_mem_usage_inc(struct kbase_device *kbdev,
		struct kbase_context *kctx, size_t pages) {}
static inline void kbase_trace_gpu_mem_usage(struct kbase_device *kbdev,
		struct kbase_context *kctx, s64 pages) {}
static inline void kbase_add_dma_buf_usage(struct kbase_context *kctx,
		struct kbase_mem_phy_alloc *alloc) {}
static inline void kbase_remove_dma_buf_usage(struct kbase_context *kctx,
		struct kbase_mem_phy_alloc *alloc) {}

#endif /* _KBASE_TRACE_GPU_MEM_H_ */
