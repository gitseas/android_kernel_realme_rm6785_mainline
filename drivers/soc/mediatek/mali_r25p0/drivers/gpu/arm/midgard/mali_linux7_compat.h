/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MALI_LINUX7_COMPAT_H_
#define _MALI_LINUX7_COMPAT_H_

#include <linux/version.h>
#include <linux/mm.h>
#include <linux/mmap_lock.h>
#include <linux/sched/mm.h>
#include <linux/timer.h>
#include <linux/dma-resv.h>
#include <linux/dma-buf.h>
#include <linux/iosys-map.h>
#include <linux/slab.h>
#include <linux/string.h>

/* Linux 5.8+ mmap_lock compatibility */
#ifndef down_read_mmap_lock
static inline void mali_down_read_mmap(struct mm_struct *mm) { mmap_read_lock(mm); }
#endif

/* Linux 6.x strlcpy removal -> strscpy */
#ifndef strlcpy
#define strlcpy(dst, src, size) strscpy((dst), (src), (size))
#endif

/* Linux 6.15+ del_timer_sync / from_timer removal */
#ifndef del_timer_sync
#define del_timer_sync(t) timer_delete_sync(t)
#endif
#ifndef del_timer
#define del_timer(t) timer_delete(t)
#endif
#ifndef from_timer
#define from_timer(var, callback_timer, timer_fieldname) \
	timer_container_of(var, callback_timer, timer_fieldname)
#endif

/* Linux 5.x+ dma_resv rename (reservation_object -> dma_resv) */
#define reservation_object dma_resv
#define reservation_object_lock dma_resv_lock
#define reservation_object_unlock dma_resv_unlock
#define reservation_object_trylock dma_resv_trylock
#define reservation_object_lock_interruptible dma_resv_lock_interruptible
#define reservation_object_held dma_resv_held
#define reservation_object_reserve_shared(o) dma_resv_reserve_fences((o), 1)
#define reservation_object_add_excl_fence(o, f) dma_resv_add_fence((o), (f), DMA_RESV_USAGE_WRITE)
#define reservation_object_add_shared_fence(o, f) dma_resv_add_fence((o), (f), DMA_RESV_USAGE_READ)

/* Linux 5.9+ get_user_pages_remote / pin_user_pages compat handled per-site if needed */

/* Linux 6.1+ shrinker/vm_flags/ioremap_nocache */
#ifndef ioremap_nocache
#define ioremap_nocache ioremap
#endif
#ifndef ioremap_wc
#define ioremap_wc ioremap_wc
#endif

/* Linux 5.6+ proc_ops vs file_operations handled where needed */

#endif /* _MALI_LINUX7_COMPAT_H_ */
