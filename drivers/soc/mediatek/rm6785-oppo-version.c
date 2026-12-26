// SPDX-License-Identifier: GPL-2.0-only
/*
 * Minimal /proc/oppoVersion/* compatibility nodes for realme RM6785 (20682)
 * vendor blobs on mainline Linux 7.3.4.
 *
 * libaudio_param_parser-vnd.so opens /proc/oppoVersion/{prjVersion,prjName,
 * engVersion} at HAL startup; without them, audio.primary.mt6785.so crashes
 * with SIGSEGV inside setNumSpkSupport(), blocking audioserver and
 * system_server (waiting on IAudioPolicyService).
 */
#include <linux/init.h>
#include <linux/of.h>
#include <linux/proc_fs.h>
#include <linux/seq_file.h>

struct oppo_ver_entry {
	const char *name;
	const char *val;
};

static const struct oppo_ver_entry oppo_ver_entries[] = {
	{ "engVersion",   "0"     },
	{ "prjVersion",   "20682" },
	{ "prjName",      "20682" },
	{ "operatorName", "143"   },
	{ "pcbVersion",   "10"    },
};

static int oppo_ver_show(struct seq_file *m, void *v)
{
	const char *val = m->private;

	seq_puts(m, val);
	return 0;
}

static int __init rm6785_oppo_version_init(void)
{
	struct proc_dir_entry *dir;
	size_t i;

	if (!of_machine_is_compatible("realme,rm6785"))
		return 0;

	dir = proc_mkdir("oppoVersion", NULL);
	if (!dir)
		return -ENOMEM;

	for (i = 0; i < ARRAY_SIZE(oppo_ver_entries); i++)
		proc_create_single_data(oppo_ver_entries[i].name, 0444, dir,
					oppo_ver_show,
					(void *)oppo_ver_entries[i].val);

	pr_info("rm6785: registered /proc/oppoVersion/* (prjVersion=20682)\n");
	return 0;
}
fs_initcall(rm6785_oppo_version_init);
