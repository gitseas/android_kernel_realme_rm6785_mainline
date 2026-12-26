// SPDX-License-Identifier: GPL-2.0-only
/*
 * Vendor thermal zone and cooling device aliases for realme RM6785 (MT6785)
 * on Linux 7.3.4.
 *
 * VoltageOS's android.hardware.thermal-service.mediatek aborts on boot
 * ("ThermalHAL could not be initialized properly.") unless all four sensor
 * zones (mtktscpu, mtktsbattery, mtktsAP, mtktsbtsmdpa) and all cooling
 * devices declared in thermal_info_config.json exist under /sys/class/thermal.
 *
 * mtktscpu forwards to the mainline LVTS cpu-big0-thermal zone; mtktsbattery
 * forwards to the "battery" power_supply when present. mtktsAP, mtktsbtsmdpa,
 * and the cooling device stubs are temporary bring-up shims until AUXADC NTC
 * zones and real cooling bindings are wired.
 */
#include <linux/init.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/thermal.h>

struct rm6785_tz_alias {
	const char *name;
	const char *source_tz;
	bool is_battery;
	int fallback_mc;
};

static const struct rm6785_tz_alias tz_aliases[] = {
	{ "mtktscpu",     "cpu-big0-thermal", false, 40000 },
	{ "mtktsbattery", NULL,               true,  33000 },
	{ "mtktsAP",      NULL,               false, 36000 },
	{ "mtktsbtsmdpa", NULL,               false, 38000 },
};

static const char * const cdev_aliases[] = {
	"mtk-cl-bcct00",
	"mtk-cl-bcct01",
	"mtk-cl-bcct02",
	"abcct_lcmoff",
	"abcct",
	"mtktsbattery-sysrst",
	"mtk-cl-backlight01",
	"mtk-cl-backlight02",
	"mtk-cl-backlight03",
	"mtk-cl-cam00",
	"mtk-cl-cam01",
	"mtk-cl-cam02",
	"mtk-cl-cam-urgent",
	"mtk-cl-kshutdown00",
	"mtk-cl-kshutdown01",
	"mtk-cl-kshutdown02",
	"mtk-cl-kshutdown03",
	"mtk-cl-kshutdown04",
	"mtk-cl-kshutdown05",
	"mtk-cl-kshutdown06",
	"mtk-cl-kshutdown07",
	"mtk-cl-shutdown00",
	"mtk-cl-shutdown01",
	"mtk-cl-shutdown02",
	"mtktsbuck-sysrst",
	"mtktsAP-sysrst",
	"mt6359dcxo-sysrst",
	"mt6359tsx-sysrst",
	"mt6359vcore-sysrst",
	"mt6359vgpu-sysrst",
	"mt6359vproc-sysrst",
	"mtktscharger-sysrst",
	"tzimgs0-sysrst",
	"tzimgs1-sysrst",
	"tzimgs2-sysrst",
	"tzimgs3-sysrst",
	"tzimgs4-sysrst",
	"tzimgs5-sysrst",
	"mtktspmic-sysrst",
	"mtktswmt-sysrst",
	"mtktswmt-pa1",
	"mtktswmt-pa2",
	"mtkclVR_FPS",
	"cpu_adaptive_0",
	"cpu_adaptive_1",
	"cpu_adaptive_2",
	"cpu00",
	"cpu01",
	"cpu02",
	"cpu03",
	"cpu04",
	"cpu05",
	"cpu06",
	"cpu07",
	"cpu08",
	"cpu09",
	"cpu10",
	"cpu11",
	"cpu12",
	"cpu13",
	"cpu14",
	"cpu15",
	"cpu16",
	"cpu17",
	"cpu18",
	"cpu19",
	"cpu20",
	"cpu21",
	"cpu22",
	"cpu23",
	"cpu24",
	"cpu25",
	"cpu26",
	"cpu27",
	"cpu28",
	"cpu29",
	"cpu30",
	"cpu31",
	"cpu32",
	"cpu33",
	"mtktscpu-sysrst",
	"mtk-cl-mutt00",
	"mtk-cl-mutt01",
	"mtk-cl-mutt02",
	"mtk-cl-mutt03",
	"mtk-cl-noIMS",
	"mtk-cl-mdoff",
	"mtk-cl-adp-mutt",
	"mtktspa-sysrst",
};

static int rm6785_tz_get_temp(struct thermal_zone_device *tz, int *temp)
{
	const struct rm6785_tz_alias *a = thermal_zone_device_priv(tz);

	if (a->source_tz) {
		struct thermal_zone_device *src;

		src = thermal_zone_get_zone_by_name(a->source_tz);
		if (!IS_ERR(src) && !thermal_zone_get_temp(src, temp))
			return 0;
	}

	if (a->is_battery) {
		struct power_supply *psy = power_supply_get_by_name("battery");

		if (psy) {
			union power_supply_propval val;
			int ret = power_supply_get_property(psy,
							    POWER_SUPPLY_PROP_TEMP,
							    &val);
			power_supply_put(psy);
			if (!ret) {
				*temp = val.intval * 100;
				return 0;
			}
		}
	}

	*temp = a->fallback_mc;
	return 0;
}

static const struct thermal_zone_device_ops rm6785_tz_ops = {
	.get_temp = rm6785_tz_get_temp,
};

static int rm6785_cdev_get_max_state(struct thermal_cooling_device *cdev,
				     unsigned long *state)
{
	*state = 1;
	return 0;
}

static int rm6785_cdev_get_cur_state(struct thermal_cooling_device *cdev,
				     unsigned long *state)
{
	*state = 0;
	return 0;
}

static int rm6785_cdev_set_cur_state(struct thermal_cooling_device *cdev,
				     unsigned long state)
{
	return 0;
}

static const struct thermal_cooling_device_ops rm6785_cdev_ops = {
	.get_max_state = rm6785_cdev_get_max_state,
	.get_cur_state = rm6785_cdev_get_cur_state,
	.set_cur_state = rm6785_cdev_set_cur_state,
};

static int __init rm6785_thermal_compat_init(void)
{
	static struct thermal_zone_params tzp = {
		.no_hwmon = true,
	};
	size_t i, ok_cdev = 0;

	if (!of_machine_is_compatible("realme,rm6785"))
		return 0;

	for (i = 0; i < ARRAY_SIZE(tz_aliases); i++) {
		struct thermal_zone_device *tz;

		tz = thermal_tripless_zone_device_register(tz_aliases[i].name,
							   (void *)&tz_aliases[i],
							   &rm6785_tz_ops,
							   &tzp);
		if (IS_ERR(tz)) {
			pr_warn("rm6785-tz: failed to register %s (%ld)\n",
				tz_aliases[i].name, PTR_ERR(tz));
			continue;
		}
		thermal_zone_device_enable(tz);
	}

	for (i = 0; i < ARRAY_SIZE(cdev_aliases); i++) {
		struct thermal_cooling_device *cdev;

		cdev = thermal_cooling_device_register(cdev_aliases[i], NULL,
						       &rm6785_cdev_ops);
		if (!IS_ERR(cdev))
			ok_cdev++;
	}

	pr_info("rm6785-tz: registered %zu zones and %zu/%zu cooling device aliases\n",
		ARRAY_SIZE(tz_aliases), ok_cdev, ARRAY_SIZE(cdev_aliases));
	return 0;
}
late_initcall(rm6785_thermal_compat_init);
