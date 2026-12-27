// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal I2C driver for the MPS MP2650 2-cell buck-boost charger (0x5c on i2c7)
 * used on Realme RM6785 / Narzo 20 Pro (20684 battery pack).
 *
 * LK initializes MP2650 to safe 2-cell settings (VREG=4.3625 V/cell, WDT off,
 * CHG_EN=1) but leaves IINLIM=500 mA and ICHG=300 mA, which cannot keep up
 * with active system load. This driver leaves voltage/cell/protection registers
 * untouched and only adjusts IINLIM, ICHG, and CHG_EN based on the USB supply
 * type (from MT6360 BC1.2) and BQ28Z610 battery temperature.
 */

#include <linux/i2c.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/power_supply.h>
#include <linux/workqueue.h>

#include "oplus_bq27541_ro.h"

#define MP2650_REG_IINLIM1	0x00
#define MP2650_REG_ICHG		0x02
#define MP2650_REG_CTRL		0x08
#define MP2650_REG_TIMER	0x09
#define MP2650_REG_IINLIM2	0x0f
#define MP2650_REG_STATUS	0x13
#define MP2650_REG_FAULT	0x14

#define MP2650_IINLIM_MASK	0x7f
#define MP2650_IINLIM_STEP_MA	50
#define MP2650_ICHG_STEP_MA	50
#define MP2650_CHG_EN		BIT(4)
#define MP2650_WDT_MASK		GENMASK(5, 4)

#define MP2650_POLL_MS		5000

struct oplus_mp2650 {
	struct i2c_client *client;
	struct delayed_work work;
	struct power_supply *usb_psy;
	int last_iin_ma;
	int last_ichg_ma;
	int last_en;
};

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

static void mp2650_select_limits(struct oplus_mp2650 *mp,
				 int *iin_ma, int *ichg_ma, int *chg_en)
{
	struct oplus_bq27541_data bq;
	union power_supply_propval val;
	int usb_type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
	int online = 0;

	*iin_ma = 500;
	*ichg_ma = 500;
	*chg_en = 1;

	if (!mp->usb_psy) {
		struct power_supply *psy = power_supply_get_by_reference(
			dev_fwnode(&mp->client->dev), "oplus,usb-supply");
		if (!IS_ERR_OR_NULL(psy))
			mp->usb_psy = psy;
	}

	if (mp->usb_psy) {
		if (!power_supply_get_property(mp->usb_psy,
					       POWER_SUPPLY_PROP_ONLINE, &val))
			online = val.intval;
		if (!power_supply_get_property(mp->usb_psy,
					       POWER_SUPPLY_PROP_USB_TYPE, &val))
			usb_type = val.intval;
	}

	if (!oplus_bq27541_ro_read(&bq) && bq.temp_valid) {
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
			*iin_ma = 1000;
			*ichg_ma = 550;
			return;
		}
	}

	if (!online) {
		*iin_ma = 500;
		*ichg_ma = 500;
		return;
	}

	switch (usb_type) {
	case POWER_SUPPLY_USB_TYPE_DCP:
		*iin_ma = 2000;
		*ichg_ma = 1000;
		break;
	case POWER_SUPPLY_USB_TYPE_CDP:
		*iin_ma = 1500;
		*ichg_ma = 1000;
		break;
	case POWER_SUPPLY_USB_TYPE_SDP:
	default:
		*iin_ma = 500;
		*ichg_ma = 500;
		break;
	}
}

static void mp2650_work(struct work_struct *work)
{
	struct oplus_mp2650 *mp = container_of(to_delayed_work(work),
					       struct oplus_mp2650, work);
	int iin_ma, ichg_ma, chg_en;
	int ret;

	mp2650_select_limits(mp, &iin_ma, &ichg_ma, &chg_en);

	if (iin_ma != mp->last_iin_ma || ichg_ma != mp->last_ichg_ma ||
	    chg_en != mp->last_en) {
		u8 iin_reg = iin_ma / MP2650_IINLIM_STEP_MA;
		u8 ichg_reg = ichg_ma / MP2650_ICHG_STEP_MA;

		ret = mp2650_update_bits(mp->client, MP2650_REG_TIMER,
					 MP2650_WDT_MASK, 0);
		if (!ret)
			ret = mp2650_update_bits(mp->client, MP2650_REG_IINLIM1,
						 MP2650_IINLIM_MASK, iin_reg);
		if (!ret)
			ret = mp2650_update_bits(mp->client, MP2650_REG_IINLIM2,
						 MP2650_IINLIM_MASK, iin_reg);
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
				 "mp2650 set iin=%dmA ichg=%dmA chg_en=%d st=%02x flt=%02x\n",
				 iin_ma, ichg_ma, chg_en,
				 i2c_smbus_read_byte_data(mp->client, MP2650_REG_STATUS),
				 i2c_smbus_read_byte_data(mp->client, MP2650_REG_FAULT));
		}
	}

	schedule_delayed_work(&mp->work, msecs_to_jiffies(MP2650_POLL_MS));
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
	i2c_set_clientdata(client, mp);
	INIT_DELAYED_WORK(&mp->work, mp2650_work);

	dev_info(&client->dev, "mp2650 ready (st=%02x flt=%02x)\n", st, flt);
	schedule_delayed_work(&mp->work, msecs_to_jiffies(2000));
	return 0;
}

static void oplus_mp2650_remove(struct i2c_client *client)
{
	struct oplus_mp2650 *mp = i2c_get_clientdata(client);

	cancel_delayed_work_sync(&mp->work);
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

static struct i2c_driver oplus_mp2650_driver = {
	.driver = {
		.name = "oplus-mp2650",
		.of_match_table = oplus_mp2650_of_match,
	},
	.probe = oplus_mp2650_probe,
	.remove = oplus_mp2650_remove,
	.id_table = oplus_mp2650_id,
};
module_i2c_driver(oplus_mp2650_driver);

MODULE_DESCRIPTION("Minimal MPS MP2650 2-cell charger driver for Oplus/RM6785");
MODULE_LICENSE("GPL");
