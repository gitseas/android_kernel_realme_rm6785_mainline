/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MALI_KBASE_CONFIG_PLATFORM_H_
#define _MALI_KBASE_CONFIG_PLATFORM_H_

#define POWER_MANAGEMENT_CALLBACKS (&pm_callbacks)
#define PLATFORM_FUNCS (NULL)
#define CPU_SPEED_FUNC (NULL)
#define GPU_SPEED_FUNC (NULL)

#define GPU_FREQ_KHZ_MAX 800000
#define GPU_FREQ_KHZ_MIN 250000

extern struct kbase_pm_callback_conf pm_callbacks;

#endif /* _MALI_KBASE_CONFIG_PLATFORM_H_ */
