// SPDX-License-Identifier: GPL-2.0-only
/*
 * Vendor thermal zone name aliases for realme RM6785 (MT6785) on Linux 7.3.4.
 *
 * VoltageOS's android.hardware.thermal-service.mediatek aborts on boot
 * ("ThermalHAL could not be initialized properly.") unless the four sensor
 * zones declared in thermal_info_config.json exist under /sys/class/thermal:
 *   mtktscpu, mtktsbattery, mtktsAP, mtktsbtsmdpa.
 *
 * mtktscpu forwards to the mainline LVTS cpu-big0-thermal zone; mtktsbattery
 * forwards to the "battery" power_supply when present. mtktsAP and
 * mtktsbtsmdpa return safe placeholder temperatures until AUXADC NTC zones
 * are wired.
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

static int __init rm6785_thermal_compat_init(void)
{
	static struct thermal_zone_params tzp = {
		.no_hwmon = true,
	};
	size_t i;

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

	pr_info("rm6785-tz: registered %zu vendor thermal zone aliases\n",
		ARRAY_SIZE(tz_aliases));
	return 0;
}
late_initcall(rm6785_thermal_compat_init);
