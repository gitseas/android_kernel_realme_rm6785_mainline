// SPDX-License-Identifier: GPL-2.0-only
#include <linux/ioport.h>
#include <mali_kbase.h>
#include <mali_kbase_defs.h>
#include <mali_kbase_config.h>
#include "mali_kbase_config_platform.h"

extern int rm6785_mfg_power_on(struct device *dev);
extern void rm6785_mfg_power_off(void);

static bool bg_gpu_powered;

static int pm_callback_power_on(struct kbase_device *kbdev)
{
	int ret;

	if (bg_gpu_powered)
		return 0;

	ret = rm6785_mfg_power_on(kbdev->dev);
	if (ret) {
		dev_err(kbdev->dev, "RM6785 MFG power on failed (%d)\n", ret);
		return 0;
	}
	bg_gpu_powered = true;
	return 1;
}

static void pm_callback_power_off(struct kbase_device *kbdev)
{
	if (!bg_gpu_powered)
		return;
	rm6785_mfg_power_off();
	bg_gpu_powered = false;
}

static void pm_callback_power_suspend(struct kbase_device *kbdev)
{
	pm_callback_power_off(kbdev);
}

static void pm_callback_power_resume(struct kbase_device *kbdev)
{
	pm_callback_power_on(kbdev);
}

struct kbase_pm_callback_conf pm_callbacks = {
	.power_on_callback = pm_callback_power_on,
	.power_off_callback = pm_callback_power_off,
	.power_suspend_callback = pm_callback_power_suspend,
	.power_resume_callback = pm_callback_power_resume,
};

static struct kbase_platform_config begonia_platform_config;

struct kbase_platform_config *kbase_get_platform_config(void)
{
	return &begonia_platform_config;
}

int kbase_platform_early_init(void)
{
	return 0;
}
