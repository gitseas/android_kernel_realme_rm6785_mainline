/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __OPLUS_BQ27541_RO_H__
#define __OPLUS_BQ27541_RO_H__

struct oplus_bq27541_data {
	int soc;	/* 0..100 % */
	int volt_uv;	/* uV */
	int curr_ua;	/* uA, positive = charging */
	int avg_curr_ua;/* uA, positive = charging */
	int temp_dc;	/* 0.1 deg C */
	int rm_uah;	/* uAh */
	int fcc_uah;	/* uAh */
	int dcap_uah;	/* uAh */
	int cycle_count;
	bool temp_valid;
	bool avg_curr_valid;
	bool rm_valid;
	bool fcc_valid;
	bool dcap_valid;
	bool cycle_valid;
};

int oplus_bq27541_ro_read(struct oplus_bq27541_data *out);

#endif /* __OPLUS_BQ27541_RO_H__ */
