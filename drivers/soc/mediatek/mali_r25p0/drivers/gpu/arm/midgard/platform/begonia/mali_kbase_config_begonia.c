// SPDX-License-Identifier: GPL-2.0-only
#include <linux/clk.h>
#include <linux/ioport.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <mali_kbase.h>
#include <mali_kbase_defs.h>
#include <mali_kbase_config.h>
#include "mali_kbase_config_platform.h"

extern int rm6785_mfg_power_on(struct device *dev);
extern void rm6785_mfg_power_off(void);

static bool bg_gpu_powered;
static bool bg_clk_released;
static struct device *g_mfgcfg_dev;

static struct device *bg_get_mfgcfg_dev(void)
{
	struct device_node *np;
	struct platform_device *pdev;

	if (g_mfgcfg_dev)
		return g_mfgcfg_dev;

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6785-mfgcfg");
	if (!np)
		return NULL;
	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (pdev)
		g_mfgcfg_dev = &pdev->dev;
	return g_mfgcfg_dev;
}

static int pm_callback_power_on(struct kbase_device *kbdev)
{
	struct device *mfgcfg = bg_get_mfgcfg_dev();
	int ret;

	if (bg_gpu_powered)
		return 0;

	/*
	 * Resume mfgcfg OUTSIDE clk prepare_lock to avoid AB-BA deadlock
	 * between clk_prepare_lock and genpd->mlock (scpsys holds genpd->mlock
	 * while preparing/unpreparing domain and subsys clocks).
	 */
	if (bg_clk_released && kbdev->clocks[0]) {
		int rpm_ret = 0;

		if (mfgcfg)
			rpm_ret = pm_runtime_resume_and_get(mfgcfg);
		if (rpm_ret < 0) {
			dev_warn(kbdev->dev, "mfgcfg rpm get failed (%d)\n", rpm_ret);
		} else {
			ret = clk_prepare_enable(kbdev->clocks[0]);
			if (ret)
				dev_warn(kbdev->dev, "mfg_bg3d enable failed (%d)\n", ret);
			else
				bg_clk_released = false;
			if (mfgcfg) {
				if (ret)
					pm_runtime_put_sync(mfgcfg);
				else
					pm_runtime_put_noidle(mfgcfg);
			}
		}
	}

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
	struct device *mfgcfg = bg_get_mfgcfg_dev();

	if (!bg_gpu_powered)
		return;
	rm6785_mfg_power_off();
	/*
	 * Drop mfg_bg3d's CCF refcount so clk-mt6785-mfg runtime-suspends,
	 * letting mfg/mfg_async genpds and vgpu11/vpu bucks power off when idle.
	 * Pin mfgcfg across clk_disable_unprepare() so genpd_runtime_suspend()
	 * runs outside clk_prepare_lock.
	 */
	if (!bg_clk_released && kbdev->clocks[0]) {
		if (mfgcfg)
			pm_runtime_get_noresume(mfgcfg);
		clk_disable_unprepare(kbdev->clocks[0]);
		bg_clk_released = true;
		if (mfgcfg)
			pm_runtime_put_sync(mfgcfg);
	}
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
