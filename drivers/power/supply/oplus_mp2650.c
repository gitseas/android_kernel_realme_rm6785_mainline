// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal I2C driver for the MPS MP2650 2-cell buck-boost charger (0x5c on i2c7)
 * used on Realme RM6785 / Narzo 20 Pro (20684 battery pack).
 *
 * LK initializes MP2650 to safe 2-cell settings (VREG=4.3625 V/cell, WDT off,
 * CHG_EN=1) but leaves IINLIM=500 mA and ICHG=300 mA, which cannot keep up
 * with active system load. This driver guards VREG/OVP/termination/thermal
 * limits and adjusts IINLIM, ICHG, and CHG_EN based on USB BC1.2 (MT6360),
 * USB-C/PD (TCPM), and BQ28Z610 battery voltage/temperature.
 *
 * Uses standard Linux power_supply ABI (uA / uV).
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/workqueue.h>

#include "oplus_bq27541_ro.h"

#define MP2650_REG_IINLIM1	0x00
#define MP2650_REG_VINDPM	0x01
#define MP2650_REG_ICHG		0x02
#define MP2650_REG_VREG		0x04
#define MP2650_REG_CTRL		0x08
#define MP2650_REG_TIMER	0x09
#define MP2650_REG_IINLIM2	0x0f
#define MP2650_REG_IINLIM2_T	0x10
#define MP2650_REG_IINLIM_TOT	0x11
#define MP2650_REG_STATUS	0x13
#define MP2650_REG_FAULT	0x14
#define MP2650_REG_VBUS_L	0x1c
#define MP2650_REG_VBUS_H	0x1d
#define MP2650_REG_IBUS_L	0x1e
#define MP2650_REG_IBUS_H	0x1f

#define MP2650_IINLIM_MASK	0x7f
#define MP2650_IINLIM_STEP_MA	50
#define MP2650_ICHG_STEP_MA	50
#define MP2650_VREG_MASK	GENMASK(6, 1)
#define MP2650_VREG_SHIFT	1
#define MP2650_VREG_OFFSET_DMV	37125	/* 0.1 mV units */
#define MP2650_VREG_STEP_DMV	125	/* 12.5 mV / step */
#define MP2650_VREG_SAFE_RAW	0x68	/* 4362.5 mV/cell, -100 mV recharge */
#define MP2650_VREG_MAX_MV	4435	/* vendor temp_normal_vfloat_mv */
#define MP2650_CELL_OVP_MV	4400	/* hard SW overvoltage cutoff */
#define MP2650_CELL_WARM_MV	4120	/* vendor temp_warm_vfloat_mv */
#define MP2650_CELL_RECHG_MV	4250	/* recharge hysteresis floor */
#define MP2650_CHG_EN		BIT(4)
#define MP2650_FAST_CHG_MASK	GENMASK(2, 1)
#define MP2650_FAST_CHG_12H	BIT(2)
#define MP2650_CHG_TIMER_EN	BIT(3)
#define MP2650_WDT_MASK		GENMASK(5, 4)
#define MP2650_TERM_EN		BIT(6)
#define MP2650_STAT_CHG_MASK	GENMASK(3, 2)
#define MP2650_STAT_CHG_TERM	GENMASK(3, 2)
#define MP2650_FAULT_OVP	BIT(3)

#define MP2650_POLL_MS		5000

struct oplus_mp2650 {
	struct i2c_client *client;
	struct delayed_work work;
	struct notifier_block psy_nb;
	struct power_supply *usb_psy;
	struct power_supply *pd_psy;
	struct power_supply *fg_psy;
	struct platform_device *chg_pdev;
	struct power_supply *ac_mirror;
	struct power_supply *usb_mirror;
	int online;
	int usb_type;
	int pd_online;
	int pd_type;
	int vbus_max_uv;
	int ibus_max_ua;
	bool is_ac;
	int last_iin_ma;
	int last_ichg_ma;
	int last_en;
	bool chg_full;
	int full_cnt;
	bool fast_chg;
	bool suspended;
};

static enum power_supply_property mp2650_mirror_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_MAX,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
};

static int mp2650_ac_get_prop(struct power_supply *psy,
			      enum power_supply_property psp,
			      union power_supply_propval *val)
{
	struct oplus_mp2650 *mp = power_supply_get_drvdata(psy);
	bool is_ac = READ_ONCE(mp->online) && READ_ONCE(mp->is_ac);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = is_ac ? 1 : 0;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = is_ac ? READ_ONCE(mp->ibus_max_ua) : 0;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = is_ac ? READ_ONCE(mp->vbus_max_uv) : 0;
		return 0;
	default:
		return -EINVAL;
	}
}

static int mp2650_usb_get_prop(struct power_supply *psy,
			       enum power_supply_property psp,
			       union power_supply_propval *val)
{
	struct oplus_mp2650 *mp = power_supply_get_drvdata(psy);
	bool is_usb = READ_ONCE(mp->online) && !READ_ONCE(mp->is_ac);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = is_usb ? 1 : 0;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		val->intval = is_usb ? READ_ONCE(mp->ibus_max_ua) : 0;
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_MAX:
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		val->intval = is_usb ? READ_ONCE(mp->vbus_max_uv) : 0;
		return 0;
	default:
		return -EINVAL;
	}
}

static const struct power_supply_desc mp2650_ac_desc = {
	.name = "ac",
	.type = POWER_SUPPLY_TYPE_MAINS,
	.properties = mp2650_mirror_props,
	.num_properties = ARRAY_SIZE(mp2650_mirror_props),
	.get_property = mp2650_ac_get_prop,
};

static const struct power_supply_desc mp2650_usb_desc = {
	.name = "usb",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = mp2650_mirror_props,
	.num_properties = ARRAY_SIZE(mp2650_mirror_props),
	.get_property = mp2650_usb_get_prop,
};

static void mp2650_register_mirrors(struct oplus_mp2650 *mp)
{
	struct power_supply_config cfg = { .drv_data = mp };
	struct platform_device *pdev;

	pdev = platform_device_register_simple("charger", -1, NULL, 0);
	if (IS_ERR(pdev)) {
		dev_warn(&mp->client->dev,
			 "failed to create charger platform device: %pe\n",
			 pdev);
		return;
	}
	mp->chg_pdev = pdev;
	mp->ac_mirror = power_supply_register(&pdev->dev, &mp2650_ac_desc,
					      &cfg);
	if (IS_ERR(mp->ac_mirror)) {
		dev_warn(&mp->client->dev, "failed to register ac supply: %pe\n",
			 mp->ac_mirror);
		mp->ac_mirror = NULL;
	}
	mp->usb_mirror = power_supply_register(&pdev->dev, &mp2650_usb_desc,
					       &cfg);
	if (IS_ERR(mp->usb_mirror)) {
		dev_warn(&mp->client->dev, "failed to register usb supply: %pe\n",
			 mp->usb_mirror);
		mp->usb_mirror = NULL;
	}
}

static void mp2650_unregister_mirrors(struct oplus_mp2650 *mp)
{
	if (mp->usb_mirror) {
		power_supply_unregister(mp->usb_mirror);
		mp->usb_mirror = NULL;
	}
	if (mp->ac_mirror) {
		power_supply_unregister(mp->ac_mirror);
		mp->ac_mirror = NULL;
	}
	if (mp->chg_pdev) {
		platform_device_unregister(mp->chg_pdev);
		mp->chg_pdev = NULL;
	}
}

static int mp2650_update_bits(struct i2c_client *client, u8 reg, u8 mask, u8 val)
{
	int cur, next;

	cur = i2c_smbus_read_byte_data(client, reg);
	if (cur < 0)
		return cur;
	next = (cur & ~mask) | (val & mask);
	if (next == cur)
		return 0;
	return i2c_smbus_write_byte_data(client, reg, next);
}

static int mp2650_set_iin_ramp(struct oplus_mp2650 *mp, int target_ma)
{
	int cur_reg, cur_ma, step_ma, ret = 0;

	cur_reg = i2c_smbus_read_byte_data(mp->client, MP2650_REG_IINLIM1);
	if (cur_reg < 0)
		return cur_reg;
	cur_ma = (cur_reg & MP2650_IINLIM_MASK) * MP2650_IINLIM_STEP_MA;

	if (target_ma > cur_ma) {
		for (step_ma = max(cur_ma + 500, 1000); step_ma < target_ma;
		     step_ma += 500) {
			u8 reg = step_ma / MP2650_IINLIM_STEP_MA;

			ret = mp2650_update_bits(mp->client, MP2650_REG_IINLIM1,
						 MP2650_IINLIM_MASK, reg);
			if (!ret)
				ret = mp2650_update_bits(mp->client,
							 MP2650_REG_IINLIM2,
							 MP2650_IINLIM_MASK,
							 reg);
			if (ret)
				return ret;
			msleep(25);
		}
	}

	{
		u8 reg = target_ma / MP2650_IINLIM_STEP_MA;

		ret = mp2650_update_bits(mp->client, MP2650_REG_IINLIM1,
					 MP2650_IINLIM_MASK, reg);
		if (!ret)
			ret = mp2650_update_bits(mp->client, MP2650_REG_IINLIM2,
						 MP2650_IINLIM_MASK, reg);
	}
	return ret;
}

static bool mp2650_is_pd_type(int type)
{
	switch (type) {
	case POWER_SUPPLY_USB_TYPE_PD:
	case POWER_SUPPLY_USB_TYPE_PD_DRP:
	case POWER_SUPPLY_USB_TYPE_PD_PPS:
		return true;
	default:
		return false;
	}
}

static int mp2650_round_50(int ma)
{
	return (ma / 50) * 50;
}

static void mp2650_select_limits(struct oplus_mp2650 *mp,
				 int *iin_ma, int *ichg_ma, int *chg_en)
{
	struct oplus_bq27541_data bq;
	union power_supply_propval val;
	int usb_online = 0, usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	int pd_online = 0, pd_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	int pd_vmax_uv = 0, pd_imax_ua = 0;
	int online, vbus_max_uv = 0, ibus_max_ua = 0;
	int pack_mv = 7600, cell_mv = 3800;
	int st, flt, vreg_raw;
	bool bq_ok, is_ac = false, is_pd_src = false;
	bool prev_full = mp->chg_full;
	int budget_ma, max_ichg_ma;

	*iin_ma = 500;
	*ichg_ma = 500;
	*chg_en = 1;

	if (!mp->usb_psy) {
		struct power_supply *psy = power_supply_get_by_reference(
			dev_fwnode(&mp->client->dev), "oplus,usb-supply");
		if (!IS_ERR_OR_NULL(psy))
			mp->usb_psy = psy;
	}

	if (!mp->pd_psy) {
		struct power_supply *psy = power_supply_get_by_reference(
			dev_fwnode(&mp->client->dev), "oplus,pd-supply");
		if (IS_ERR_OR_NULL(psy))
			psy = power_supply_get_by_name("tcpm-source-psy-mt6360-tcpc.7.auto");
		if (!IS_ERR_OR_NULL(psy))
			mp->pd_psy = psy;
	}

	if (mp->usb_psy) {
		if (!power_supply_get_property(mp->usb_psy,
					       POWER_SUPPLY_PROP_ONLINE, &val))
			usb_online = val.intval;
		if (!power_supply_get_property(mp->usb_psy,
					       POWER_SUPPLY_PROP_USB_TYPE, &val))
			usb_type = val.intval;
	}

	if (mp->pd_psy) {
		if (!power_supply_get_property(mp->pd_psy,
					       POWER_SUPPLY_PROP_ONLINE, &val))
			pd_online = val.intval;
		if (!power_supply_get_property(mp->pd_psy,
					       POWER_SUPPLY_PROP_USB_TYPE, &val))
			pd_type = val.intval;
		if (!power_supply_get_property(mp->pd_psy,
					       POWER_SUPPLY_PROP_VOLTAGE_MAX, &val))
			pd_vmax_uv = val.intval;
		if (!power_supply_get_property(mp->pd_psy,
					       POWER_SUPPLY_PROP_CURRENT_MAX, &val))
			pd_imax_ua = val.intval;
	}

	online = usb_online || pd_online;

	if (pd_online && (mp2650_is_pd_type(pd_type) ||
			  (pd_type == POWER_SUPPLY_USB_TYPE_C &&
			   pd_imax_ua >= 1500000))) {
		is_pd_src = mp2650_is_pd_type(pd_type);
		vbus_max_uv = max(pd_vmax_uv, 5000000);
		ibus_max_ua = (pd_imax_ua > 0) ? pd_imax_ua : 500000;
		is_ac = is_pd_src || ibus_max_ua >= 2000000 ||
			usb_type == POWER_SUPPLY_USB_TYPE_DCP;
	} else if (online) {
		vbus_max_uv = 5000000;
		switch (usb_type) {
		case POWER_SUPPLY_USB_TYPE_DCP:
			ibus_max_ua = 2000000;
			is_ac = true;
			break;
		case POWER_SUPPLY_USB_TYPE_CDP:
			ibus_max_ua = 1500000;
			break;
		case POWER_SUPPLY_USB_TYPE_SDP:
		default:
			ibus_max_ua = 500000;
			break;
		}
	}

	if (online != READ_ONCE(mp->online) ||
	    usb_type != READ_ONCE(mp->usb_type) ||
	    pd_online != READ_ONCE(mp->pd_online) ||
	    pd_type != READ_ONCE(mp->pd_type) ||
	    vbus_max_uv != READ_ONCE(mp->vbus_max_uv) ||
	    ibus_max_ua != READ_ONCE(mp->ibus_max_ua) ||
	    is_ac != READ_ONCE(mp->is_ac)) {
		WRITE_ONCE(mp->online, online);
		WRITE_ONCE(mp->usb_type, usb_type);
		WRITE_ONCE(mp->pd_online, pd_online);
		WRITE_ONCE(mp->pd_type, pd_type);
		WRITE_ONCE(mp->vbus_max_uv, vbus_max_uv);
		WRITE_ONCE(mp->ibus_max_ua, ibus_max_ua);
		WRITE_ONCE(mp->is_ac, is_ac);
		if (mp->ac_mirror)
			power_supply_changed(mp->ac_mirror);
		if (mp->usb_mirror)
			power_supply_changed(mp->usb_mirror);
		if (!mp->fg_psy) {
			struct power_supply *fg = power_supply_get_by_name("mt6359_fg");

			if (!IS_ERR_OR_NULL(fg))
				mp->fg_psy = fg;
		}
		if (mp->fg_psy)
			power_supply_changed(mp->fg_psy);
	}

	bq_ok = !oplus_bq27541_ro_read(&bq);
	if (bq_ok && bq.volt_uv > 0) {
		cell_mv = bq.volt_uv / 1000;
		pack_mv = clamp(cell_mv * 2, 7000, 8800);
	}

	/* Guard VREG against accidental over-programming above 4435 mV/cell. */
	vreg_raw = i2c_smbus_read_byte_data(mp->client, MP2650_REG_VREG);
	if (vreg_raw >= 0) {
		int vreg_mv = (MP2650_VREG_OFFSET_DMV +
			       ((vreg_raw & MP2650_VREG_MASK) >> MP2650_VREG_SHIFT) *
			       MP2650_VREG_STEP_DMV) / 10;

		if (vreg_mv > MP2650_VREG_MAX_MV) {
			dev_warn(&mp->client->dev,
				 "mp2650 VREG too high (%dmV), clamping to 4362mV\n",
				 vreg_mv);
			mp2650_update_bits(mp->client, MP2650_REG_VREG, 0xff,
					   MP2650_VREG_SAFE_RAW);
		}
	}

	st = i2c_smbus_read_byte_data(mp->client, MP2650_REG_STATUS);
	flt = i2c_smbus_read_byte_data(mp->client, MP2650_REG_FAULT);

	if (!online) {
		mp->chg_full = false;
		mp->full_cnt = 0;
		mp->fast_chg = true;
	} else {
		bool hw_term = (st >= 0 &&
				(st & MP2650_STAT_CHG_MASK) == MP2650_STAT_CHG_TERM &&
				((bq_ok && bq.soc >= 95) || cell_mv >= 4300));
		bool sw_full = (bq_ok && bq.soc >= 100 && cell_mv >= 4300 &&
				bq.curr_ua <= 250000);

		if (sw_full) {
			if (mp->full_cnt < 5)
				mp->full_cnt++;
		} else {
			mp->full_cnt = 0;
		}

		if (hw_term || mp->full_cnt >= 2)
			mp->chg_full = true;
		else if (mp->chg_full && bq_ok &&
			 (bq.soc <= 97 || cell_mv <= MP2650_CELL_RECHG_MV))
			mp->chg_full = false;
	}

	if (mp->chg_full != prev_full) {
		dev_info(&mp->client->dev,
			 "mp2650 charge_full=%d (soc=%d cell=%dmV st=%02x)\n",
			 mp->chg_full, bq_ok ? bq.soc : -1, cell_mv, st);
		if (mp->fg_psy)
			power_supply_changed(mp->fg_psy);
	}

	/* Hard cell/hardware overvoltage cutoff. */
	if ((bq_ok && cell_mv >= MP2650_CELL_OVP_MV) ||
	    (flt >= 0 && (flt & MP2650_FAULT_OVP))) {
		*chg_en = 0;
		*ichg_ma = 300;
		*iin_ma = 500;
		return;
	}

	/* Stop charging cleanly once full until SOC/voltage drops below hysteresis. */
	if (mp->chg_full) {
		*chg_en = 0;
		*ichg_ma = 300;
		*iin_ma = mp2650_round_50(clamp(ibus_max_ua / 1000, 500, 2000));
		return;
	}

	if (bq_ok && bq.temp_valid) {
		if (bq.temp_dc < 0 || bq.temp_dc > 520) {
			*chg_en = 0;
			*ichg_ma = 300;
			*iin_ma = 500;
			return;
		}
		if (bq.temp_dc < 50) {
			*iin_ma = 500;
			*ichg_ma = 300;
			return;
		}
		if (bq.temp_dc >= 440) {
			*iin_ma = min(max(ibus_max_ua / 1000, 500), 1000);
			*ichg_ma = 550;
			/* Vendor temp_warm_vfloat_mv = 4120 mV/cell */
			if (cell_mv >= MP2650_CELL_WARM_MV)
				*chg_en = 0;
			return;
		}
	}

	if (!online) {
		*iin_ma = 500;
		*ichg_ma = 500;
		return;
	}

	/* Cap input current at vendor 20684 PD/QC limit (2000 mA). */
	*iin_ma = mp2650_round_50(clamp(ibus_max_ua / 1000, 500, 2000));

	/* Match vendor oppo6785_20684_charger.dtsi with hysteresis to stop
	 * 1000 <-> 1750 mA oscillation and PD VBUS renegotiation loops:
	 *   9V PD: stay up to 2000 mA until soc >= 75% or cell >= 4300 mV;
	 *          only re-enter 2000 mA once soc <= 70% and cell <= 4150 mV.
	 */
	if (vbus_max_uv >= 8500000) {
		if (!bq_ok) {
			mp->fast_chg = true;
		} else if (mp->fast_chg && (bq.soc >= 75 || cell_mv >= 4300)) {
			mp->fast_chg = false;
		} else if (!mp->fast_chg && bq.soc <= 70 && cell_mv <= 4150) {
			mp->fast_chg = true;
		}
		max_ichg_ma = mp->fast_chg ? 2000 : 1000;
	} else {
		mp->fast_chg = false;
		max_ichg_ma = 1000;
	}

	/* Estimate safe 2S charge current at ~85% buck-boost efficiency. */
	budget_ma = (((vbus_max_uv / 1000) * (*iin_ma)) / 100 * 85) / pack_mv;
	*ichg_ma = mp2650_round_50(clamp(min(budget_ma, max_ichg_ma), 500, max_ichg_ma));
}

static void mp2650_work(struct work_struct *work)
{
	struct oplus_mp2650 *mp = container_of(to_delayed_work(work),
					       struct oplus_mp2650, work);
	int iin_ma, ichg_ma, chg_en;
	int ret;

	if (READ_ONCE(mp->suspended))
		return;

	mp2650_select_limits(mp, &iin_ma, &ichg_ma, &chg_en);

	if (iin_ma != mp->last_iin_ma || ichg_ma != mp->last_ichg_ma ||
	    chg_en != mp->last_en) {
		u8 ichg_reg = ichg_ma / MP2650_ICHG_STEP_MA;

		ret = mp2650_update_bits(mp->client, MP2650_REG_TIMER,
					 MP2650_WDT_MASK | MP2650_TERM_EN |
					 MP2650_CHG_TIMER_EN | MP2650_FAST_CHG_MASK,
					 MP2650_TERM_EN | MP2650_CHG_TIMER_EN |
					 MP2650_FAST_CHG_12H);
		if (!ret)
			ret = mp2650_set_iin_ramp(mp, iin_ma);
		if (!ret)
			ret = mp2650_update_bits(mp->client, MP2650_REG_ICHG,
						 0xff, ichg_reg);
		if (!ret)
			ret = mp2650_update_bits(mp->client, MP2650_REG_CTRL,
						 MP2650_CHG_EN,
						 chg_en ? MP2650_CHG_EN : 0);
		if (ret) {
			dev_warn(&mp->client->dev,
				 "mp2650 update failed (%d)\n", ret);
		} else {
			mp->last_iin_ma = iin_ma;
			mp->last_ichg_ma = ichg_ma;
			mp->last_en = chg_en;
			dev_info(&mp->client->dev,
				 "mp2650 set iin=%dmA ichg=%dmA chg_en=%d ac=%d vbus=%dmV ibus=%dmA st=%02x flt=%02x\n",
				 iin_ma, ichg_ma, chg_en, READ_ONCE(mp->is_ac),
				 READ_ONCE(mp->vbus_max_uv) / 1000,
				 READ_ONCE(mp->ibus_max_ua) / 1000,
				 i2c_smbus_read_byte_data(mp->client, MP2650_REG_STATUS),
				 i2c_smbus_read_byte_data(mp->client, MP2650_REG_FAULT));
		}
	}

	if (!READ_ONCE(mp->suspended))
		schedule_delayed_work(&mp->work, msecs_to_jiffies(MP2650_POLL_MS));
}

static ssize_t debug_info_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct oplus_mp2650 *mp = dev_get_drvdata(dev);
	struct i2c_client *c = mp->client;
	int vl = i2c_smbus_read_byte_data(c, MP2650_REG_VBUS_L);
	int vh = i2c_smbus_read_byte_data(c, MP2650_REG_VBUS_H);
	int il = i2c_smbus_read_byte_data(c, MP2650_REG_IBUS_L);
	int ih = i2c_smbus_read_byte_data(c, MP2650_REG_IBUS_H);
	int vbus_adc = (vl >= 0 && vh >= 0) ? (vh * 100 + (vl >> 6) * 25) : -1;
	int ibus_adc = (il >= 0 && ih >= 0) ? (ih * 25 + ((il >> 6) * 25) / 4) : -1;
	int vreg_raw = i2c_smbus_read_byte_data(c, MP2650_REG_VREG);
	int vreg_mv = (vreg_raw >= 0) ?
		(MP2650_VREG_OFFSET_DMV +
		 ((vreg_raw & MP2650_VREG_MASK) >> MP2650_VREG_SHIFT) *
		 MP2650_VREG_STEP_DMV) / 10 : -1;

	return sysfs_emit(buf,
		"online=%d ac=%d usb_type=%d pd_online=%d pd_type=%d vmax=%dmV imax=%dmA "
		"iin=%dmA ichg=%dmA en=%d full=%d vreg=%dmV vbus_adc=%dmV ibus_adc=%dmA "
		"r00=%02x r01=%02x r02=%02x r04=%02x r08=%02x r09=%02x r0f=%02x r13=%02x r14=%02x\n",
		READ_ONCE(mp->online), READ_ONCE(mp->is_ac),
		READ_ONCE(mp->usb_type), READ_ONCE(mp->pd_online),
		READ_ONCE(mp->pd_type), READ_ONCE(mp->vbus_max_uv) / 1000,
		READ_ONCE(mp->ibus_max_ua) / 1000, mp->last_iin_ma,
		mp->last_ichg_ma, mp->last_en, mp->chg_full, vreg_mv, vbus_adc, ibus_adc,
		i2c_smbus_read_byte_data(c, MP2650_REG_IINLIM1),
		i2c_smbus_read_byte_data(c, MP2650_REG_VINDPM),
		i2c_smbus_read_byte_data(c, MP2650_REG_ICHG),
		vreg_raw,
		i2c_smbus_read_byte_data(c, MP2650_REG_CTRL),
		i2c_smbus_read_byte_data(c, MP2650_REG_TIMER),
		i2c_smbus_read_byte_data(c, MP2650_REG_IINLIM2),
		i2c_smbus_read_byte_data(c, MP2650_REG_STATUS),
		i2c_smbus_read_byte_data(c, MP2650_REG_FAULT));
}
static DEVICE_ATTR_RO(debug_info);

static struct attribute *mp2650_attrs[] = {
	&dev_attr_debug_info.attr,
	NULL,
};
ATTRIBUTE_GROUPS(mp2650);

static int mp2650_psy_notifier(struct notifier_block *nb,
			       unsigned long event, void *data)
{
	struct oplus_mp2650 *mp = container_of(nb, struct oplus_mp2650, psy_nb);
	struct power_supply *psy = data;

	if (event != PSY_EVENT_PROP_CHANGED || !psy || READ_ONCE(mp->suspended))
		return NOTIFY_DONE;
	if (psy == mp->usb_psy || psy == mp->pd_psy ||
	    (psy->desc && psy->desc->name &&
	     (!strcmp(psy->desc->name, "mt6360-chg.4.auto") ||
	      !strcmp(psy->desc->name, "tcpm-source-psy-mt6360-tcpc.7.auto"))))
		mod_delayed_work(system_wq, &mp->work, msecs_to_jiffies(20));
	return NOTIFY_OK;
}

static int oplus_mp2650_probe(struct i2c_client *client)
{
	struct oplus_mp2650 *mp;
	int st, flt;

	st = i2c_smbus_read_byte_data(client, MP2650_REG_STATUS);
	if (st < 0)
		return dev_err_probe(&client->dev, st,
				     "mp2650 not responding\n");
	flt = i2c_smbus_read_byte_data(client, MP2650_REG_FAULT);

	mp = devm_kzalloc(&client->dev, sizeof(*mp), GFP_KERNEL);
	if (!mp)
		return -ENOMEM;

	mp->client = client;
	mp->last_iin_ma = -1;
	mp->last_ichg_ma = -1;
	mp->last_en = -1;
	mp->online = -1;
	mp->usb_type = -1;
	mp->pd_online = -1;
	mp->pd_type = -1;
	i2c_set_clientdata(client, mp);
	INIT_DELAYED_WORK(&mp->work, mp2650_work);
	mp2650_register_mirrors(mp);
	mp->psy_nb.notifier_call = mp2650_psy_notifier;
	power_supply_reg_notifier(&mp->psy_nb);

	dev_info(&client->dev, "mp2650 ready (st=%02x flt=%02x)\n", st, flt);
	schedule_delayed_work(&mp->work, msecs_to_jiffies(200));
	return 0;
}

static void oplus_mp2650_remove(struct i2c_client *client)
{
	struct oplus_mp2650 *mp = i2c_get_clientdata(client);

	power_supply_unreg_notifier(&mp->psy_nb);
	cancel_delayed_work_sync(&mp->work);
	mp2650_unregister_mirrors(mp);
	if (mp->fg_psy)
		power_supply_put(mp->fg_psy);
	if (mp->pd_psy)
		power_supply_put(mp->pd_psy);
	if (mp->usb_psy)
		power_supply_put(mp->usb_psy);
}

static const struct of_device_id oplus_mp2650_of_match[] = {
	{ .compatible = "oplus,mp2650-charger" },
	{ }
};
MODULE_DEVICE_TABLE(of, oplus_mp2650_of_match);

static const struct i2c_device_id oplus_mp2650_id[] = {
	{ "mp2650-charger", 0 },
	{ }
};
MODULE_DEVICE_TABLE(i2c, oplus_mp2650_id);

static int oplus_mp2650_suspend(struct device *dev)
{
	struct oplus_mp2650 *mp = dev_get_drvdata(dev);

	WRITE_ONCE(mp->suspended, true);
	cancel_delayed_work_sync(&mp->work);
	return 0;
}

static int oplus_mp2650_resume(struct device *dev)
{
	struct oplus_mp2650 *mp = dev_get_drvdata(dev);

	WRITE_ONCE(mp->suspended, false);
	schedule_delayed_work(&mp->work, msecs_to_jiffies(200));
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(oplus_mp2650_pm_ops,
				oplus_mp2650_suspend, oplus_mp2650_resume);

static struct i2c_driver oplus_mp2650_driver = {
	.driver = {
		.name = "oplus-mp2650",
		.of_match_table = oplus_mp2650_of_match,
		.dev_groups = mp2650_groups,
		.pm = pm_sleep_ptr(&oplus_mp2650_pm_ops),
	},
	.probe = oplus_mp2650_probe,
	.remove = oplus_mp2650_remove,
	.id_table = oplus_mp2650_id,
};
module_i2c_driver(oplus_mp2650_driver);

MODULE_DESCRIPTION("Minimal MPS MP2650 2-cell charger driver for Oplus/RM6785");
MODULE_LICENSE("GPL");
