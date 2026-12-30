// SPDX-License-Identifier: GPL-2.0
/*
 * MT6785 SPM firmware kick
 *
 * Why this exists, in the vendor's own terms: the SPM's PCM firmware is what makes the
 * modem's 26 MHz request and the AP's own MD source request observable. PCM_REG13_DATA is
 * a PCM-block data register (SPM 0x110, vendor drivers/misc/mediatek/base/power/spm/mt6785/
 * mtk_spm_reg.h:88) and the vendor decides "MD1 is asleep" from its bit 2
 * (spm_is_md1_sleep(), mtk_spm_utils.c:36-39, bit R13_MD_SRCCLKENA_0, pcm_def.h:148); the
 * AP's MD source request is acknowledged from the same block (AP_MDSMSRC_REQ bit 0 /
 * AP_MDSMSRC_ACK bit 4, mtk_spm_reg.h:1847-1852, waited for in check_ap_mdsrc_ack(),
 * mtk_spm_utils.c:59-72).
 *
 * The image itself is the loader's: LK reads the spmfw partition and hands it to the secure
 * monitor in one SMC (our LK log: "[spmfw] before smc call" / "after smc call", 1 ms,
 * poco-m5s/evidence/try-safe1/pl_lk.txt:2293-2304; GPT entries at :1051 and :1071). What
 * the vendor kernel adds afterwards is the *kick*, and it is a plain SMC:
 *
 *	late_initcall(mtk_sleep_init)                    spm/common/mtk_sleep_init.c:19-30
 *	  -> mtk_spm_init()                              mt6785/mtk_spm.c:415-421
 *	    -> spm_module_init()                         mt6785/mtk_spm.c:330
 *	      -> SMC_CALL(ARGS, SPM_ARGS_SPMFW_IDX_KICK, spm_get_spmfw_idx(),
 *	                  dram_steps_freq(0))            mt6785/mtk_spm.c:405-408
 *
 * with, on this SoC: MTK_SIP_KERNEL_SPM_ARGS = 0x8200022A | AARCH_BIT
 * (mt-plat/mtk_secure_api.h:90-91), SPM_ARGS_SPMFW_IDX_KICK = 0
 * (mt6785/mtk_spm_internal.h:143-146), the firmware index from spm_get_spmfw_idx()
 * (mt6785/mtk_spm_dram.c:41-47, 0 unless the DRAM type selects another) and
 * dram_steps_freq(0), 4266 when CONFIG_MTK_DRAMC is absent (mt6785/mtk_spm.c:31-36).
 *
 * The status call that reports the result is MTK_SIP_KERNEL_SPM_FIRMWARE_STATUS
 * (0x82000221 | AARCH_BIT, mt-plat/mtk_secure_api.h:66), whose return value the vendor's
 * comment fixes: -1 not initialised, 0 not loaded, 1 loaded, 2 loaded and kicked
 * (mt6785/mtk_spm_utils.c:29-36).
 *
 * What this driver deliberately does NOT do: none of the SPM register programming that
 * precedes the kick in the vendor's spm_module_init() (wakeup masks, PCM timers, power-on
 * values). Whether the secure monitor needs any of it is not knowable from the sources we
 * have -- ATF is not among them -- which is exactly what this build measures: it kicks,
 * then reads the status back and says what happened.
 */

#include <linux/arm-smccc.h>
#include <linux/cpu_pm.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/psci.h>
#include <linux/suspend.h>

#define MTK_SIP_KERNEL_SPM_SUSPEND_ARGS		0xc2000220	/* 0x82000220 | AARCH_BIT */
#define MTK_SIP_KERNEL_SPM_FIRMWARE_STATUS	0xc2000221	/* 0x82000221 | AARCH_BIT */
#define MTK_SIP_KERNEL_SPM_PWR_CTRL_ARGS	0xc2000224	/* 0x82000224 | AARCH_BIT */
#define MTK_SIP_KERNEL_SPM_LEGACY_SLEEP		0xc2000225	/* 0x82000225 | AARCH_BIT */
#define MTK_SIP_KERNEL_SPM_ARGS			0xc200022a	/* 0x8200022A | AARCH_BIT */
#define MTK_SIP_KERNEL_SPM_GET_PWR_CTRL_ARGS	0xc200022b	/* 0x8200022B | AARCH_BIT */

#define SPM_ARGS_SPMFW_IDX_KICK			0
#define SPM_ARGS_SUSPEND			2
#define SPM_ARGS_SUSPEND_FINISH			3
#define SPM_ARGS_PCM_WDT			8

#define SPM_PWR_CTRL_SUSPEND			17
#define PW_WAKE_SRC				12

#define SPMFW_IDX_DEFAULT			0
#define DRAM_STEPS_FREQ_DEFAULT			4266		/* mt6785/mtk_spm.c:31-36 */

/* mt6785/sleep_def.h */
#define SPM_FLAG_DISABLE_CPU_PDN		BIT(0)
#define SPM_FLAG_DISABLE_INFRA_PDN		BIT(1)
#define SPM_FLAG_DISABLE_VCORE_DVS		BIT(3)
#define SPM_FLAG_DISABLE_VCORE_DFS		BIT(4)
#define SPM_FLAG_DISABLE_SSPM_SRAM_SLEEP	BIT(17)

#define SPM_FLAG1_ENABLE_BIG_BUCK_OFF		BIT(7)
#define SPM_FLAG1_ENABLE_BIG_BUCK_ON		BIT(8)
#define SPM_FLAG1_FORCE_CPU_BUCK_OFF		BIT(9)
#define SPM_FLAG1_DISABLE_VS1_VOTER		BIT(22)
#define SPM_FLAG1_DISABLE_VS2_VOTER		BIT(23)

/* mt6785/mtk_spm_reg.h */
#define MT6785_SPM_BASE_PHYS			0x10006000
#define SPM_PCM_REG13_DATA			0x0110
#define SPM_PCM_TIMER_OUT			0x0128
#define SPM_IRQ_STA				0x0130
#define MD32PCM_WAKEUP_STA			0x0138
#define SPM_WAKEUP_STA				0x0140
#define GIC_WAKEUP_STA				0x01b0
#define SPM_SW_RSV_0				0x0608
#define SPM_SW_RSV_5				0x061c
#define SPM_SW_RSV_6				0x0620

#define PCM_32K_TICKS_PER_SEC			32768

static struct platform_device *mt6785_spm_kick_pdev;
static void __iomem *mt6785_spm_base;

static bool rm6785_spm_deep_en = true;
module_param(rm6785_spm_deep_en, bool, 0644);
MODULE_PARM_DESC(rm6785_spm_deep_en, "Enable MTK_SIP_KERNEL_SPM_LEGACY_SLEEP on deep suspend");

static bool rm6785_spm_use_wdt;
module_param(rm6785_spm_use_wdt, bool, 0644);

static unsigned int rm6785_spm_wake_sec;
module_param(rm6785_spm_wake_sec, uint, 0644);
MODULE_PARM_DESC(rm6785_spm_wake_sec, "SPM PCM timer wakeup in seconds (0 = disabled)");

static unsigned int rm6785_spm_flags =
	SPM_FLAG_DISABLE_CPU_PDN |
	SPM_FLAG_DISABLE_INFRA_PDN |
	SPM_FLAG_DISABLE_VCORE_DVS |
	SPM_FLAG_DISABLE_VCORE_DFS |
	SPM_FLAG_DISABLE_SSPM_SRAM_SLEEP;
module_param(rm6785_spm_flags, uint, 0644);

static unsigned int rm6785_spm_flags1 =
	SPM_FLAG1_ENABLE_BIG_BUCK_OFF |
	SPM_FLAG1_ENABLE_BIG_BUCK_ON |
	SPM_FLAG1_FORCE_CPU_BUCK_OFF |
	SPM_FLAG1_DISABLE_VS1_VOTER |
	SPM_FLAG1_DISABLE_VS2_VOTER;
module_param(rm6785_spm_flags1, uint, 0644);

static unsigned int rm6785_spm_wake_src_clear;
module_param(rm6785_spm_wake_src_clear, uint, 0644);
MODULE_PARM_DESC(rm6785_spm_wake_src_clear, "Temporarily clear bits from PW_WAKE_SRC during legacy sleep");

static bool rm6785_spm_use_psci = true;
module_param(rm6785_spm_use_psci, bool, 0644);
MODULE_PARM_DESC(rm6785_spm_use_psci, "Use vendor MTK_SUSPEND_MODE via psci_cpu_suspend_enter() instead of LEGACY_SLEEP");

static unsigned int rm6785_spm_psci_state = 0x01010005;
module_param(rm6785_spm_psci_state, uint, 0644);
MODULE_PARM_DESC(rm6785_spm_psci_state, "PSCI CPU_SUSPEND state ID for MTK_SUSPEND_MODE (default 0x01010005)");

static u32 rm6785_spm_sleep_cnt;
static u32 rm6785_spm_last_wake_sta;
static u32 rm6785_spm_last_timer_out;
static long rm6785_spm_last_fw_status = -1;
static unsigned long rm6785_spm_last_wake_src;

static int rm6785_spm_suspend_valid(suspend_state_t state)
{
	return state == PM_SUSPEND_MEM;
}

static int rm6785_spm_suspend_enter(suspend_state_t state)
{
	struct arm_smccc_res res, r_args, r_susp, r_sleep, r_fin, r_wsrc;
	u32 timer_val = rm6785_spm_wake_sec * PCM_32K_TICKS_PER_SEC;
	u32 wake_sta = 0, timer_out = 0, r12 = 0, r13 = 0, wake_misc = 0;
	u32 irq_sta = 0, gic_sta = 0, md32_sta = 0, rsv6 = 0;
	u32 orig_wsrc = 0, eff_wsrc = 0, eff_flags = rm6785_spm_flags;
	int psci_ret = 0, pm_ret = 0;

	if (state != PM_SUSPEND_MEM)
		return -EINVAL;
	if (!rm6785_spm_deep_en)
		return -EOPNOTSUPP;

	if (rm6785_spm_use_psci)
		eff_flags &= ~SPM_FLAG_DISABLE_CPU_PDN;

	arm_smccc_smc(MTK_SIP_KERNEL_SPM_GET_PWR_CTRL_ARGS,
		      SPM_PWR_CTRL_SUSPEND, PW_WAKE_SRC, 0, 0, 0, 0, 0, &r_wsrc);
	orig_wsrc = (u32)r_wsrc.a0;
	eff_wsrc = orig_wsrc & ~rm6785_spm_wake_src_clear;
	if (rm6785_spm_wake_src_clear && eff_wsrc != orig_wsrc)
		arm_smccc_smc(MTK_SIP_KERNEL_SPM_PWR_CTRL_ARGS,
			      SPM_PWR_CTRL_SUSPEND, PW_WAKE_SRC, eff_wsrc,
			      0, 0, 0, 0, &res);

	if (rm6785_spm_use_wdt)
		arm_smccc_smc(MTK_SIP_KERNEL_SPM_ARGS, SPM_ARGS_PCM_WDT,
			      1, 30, 0, 0, 0, 0, &res);

	arm_smccc_smc(MTK_SIP_KERNEL_SPM_SUSPEND_ARGS,
		      eff_flags, rm6785_spm_flags1,
		      timer_val, 0, 0, 0, 0, &r_args);
	if (rm6785_spm_use_psci) {
		r_susp.a0 = 0;
		r_fin.a0 = 0;
		pm_ret = cpu_pm_enter();
		if (!pm_ret) {
			psci_ret = psci_cpu_suspend_enter(rm6785_spm_psci_state);
			cpu_pm_exit();
		}
		r_sleep.a0 = pm_ret ? pm_ret : psci_ret;
	} else {
		arm_smccc_smc(MTK_SIP_KERNEL_SPM_ARGS, SPM_ARGS_SUSPEND,
			      0, 0, 0, 0, 0, 0, &r_susp);
		arm_smccc_smc(MTK_SIP_KERNEL_SPM_LEGACY_SLEEP,
			      0, 0, 0, 0, 0, 0, 0, &r_sleep);
		arm_smccc_smc(MTK_SIP_KERNEL_SPM_ARGS, SPM_ARGS_SUSPEND_FINISH,
			      0, 0, 0, 0, 0, 0, &r_fin);
	}

	if (rm6785_spm_use_wdt)
		arm_smccc_smc(MTK_SIP_KERNEL_SPM_ARGS, SPM_ARGS_PCM_WDT,
			      0, 0, 0, 0, 0, 0, &res);

	if (rm6785_spm_wake_src_clear && eff_wsrc != orig_wsrc)
		arm_smccc_smc(MTK_SIP_KERNEL_SPM_PWR_CTRL_ARGS,
			      SPM_PWR_CTRL_SUSPEND, PW_WAKE_SRC, orig_wsrc,
			      0, 0, 0, 0, &res);

	if (mt6785_spm_base) {
		r13 = readl(mt6785_spm_base + SPM_PCM_REG13_DATA);
		timer_out = readl(mt6785_spm_base + SPM_PCM_TIMER_OUT);
		irq_sta = readl(mt6785_spm_base + SPM_IRQ_STA);
		md32_sta = readl(mt6785_spm_base + MD32PCM_WAKEUP_STA);
		wake_sta = readl(mt6785_spm_base + SPM_WAKEUP_STA);
		gic_sta = readl(mt6785_spm_base + GIC_WAKEUP_STA);
		r12 = readl(mt6785_spm_base + SPM_SW_RSV_0);
		wake_misc = readl(mt6785_spm_base + SPM_SW_RSV_5);
		rsv6 = readl(mt6785_spm_base + SPM_SW_RSV_6);
	}
	rm6785_spm_last_wake_sta = r12 ? r12 : wake_sta;
	rm6785_spm_last_timer_out = rsv6 ? rsv6 : timer_out;
	rm6785_spm_sleep_cnt++;

	pr_info_ratelimited("spm %s #%u done: flags=%#x/%#x wsrc=%#x->%#x timer=%u r12=%#x raw=%#x misc=%#x r13=%#x irq=%#x gic=%#x md32=%#x rsv6=%u (%u.%03us) tout=%u smc=%ld/%ld/%ld/%ld\n",
		rm6785_spm_use_psci ? "psci sleep" : "legacy sleep",
		rm6785_spm_sleep_cnt, eff_flags, rm6785_spm_flags1,
		orig_wsrc, eff_wsrc, timer_val, r12, wake_sta, wake_misc, r13,
		irq_sta, gic_sta, md32_sta, rsv6,
		rsv6 / PCM_32K_TICKS_PER_SEC,
		((rsv6 % PCM_32K_TICKS_PER_SEC) * 1000) / PCM_32K_TICKS_PER_SEC,
		timer_out, (long)r_args.a0, (long)r_susp.a0,
		(long)r_sleep.a0, (long)r_fin.a0);
	return 0;
}

static const struct platform_suspend_ops rm6785_spm_suspend_ops = {
	.valid = rm6785_spm_suspend_valid,
	.enter = rm6785_spm_suspend_enter,
};

static ssize_t spm_info_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct arm_smccc_res status, wsrc;
	u32 reg13 = 0, wake_sta = 0, timer_out = 0;

	arm_smccc_smc(MTK_SIP_KERNEL_SPM_FIRMWARE_STATUS, 0, 0, 0, 0, 0, 0, 0, &status);
	arm_smccc_smc(MTK_SIP_KERNEL_SPM_GET_PWR_CTRL_ARGS,
		      SPM_PWR_CTRL_SUSPEND, PW_WAKE_SRC, 0, 0, 0, 0, 0, &wsrc);
	if (mt6785_spm_base) {
		reg13 = readl(mt6785_spm_base + SPM_PCM_REG13_DATA);
		timer_out = readl(mt6785_spm_base + SPM_PCM_TIMER_OUT);
		wake_sta = readl(mt6785_spm_base + SPM_WAKEUP_STA);
	}
	return sysfs_emit(buf,
			  "fw_status=%ld kick_fw_status=%ld wake_src=%#lx init_wake_src=%#lx "
			  "reg13=%#x wake_sta=%#x timer_out=%u "
			  "sleep_cnt=%u last_wake_sta=%#x last_timer_out=%u\n",
			  (long)status.a0, rm6785_spm_last_fw_status,
			  wsrc.a0, rm6785_spm_last_wake_src,
			  reg13, wake_sta, timer_out,
			  rm6785_spm_sleep_cnt, rm6785_spm_last_wake_sta,
			  rm6785_spm_last_timer_out);
}
static DEVICE_ATTR_RO(spm_info);

/*
 * The kick runs from a late_initcall, not from probe, because that is when the vendor runs it:
 * late_initcall(mtk_sleep_init) -> mtk_spm_init() -> spm_module_init() -> the kick
 * (spm/common/mtk_sleep_init.c:19-30, mt6785/mtk_spm.c:415-421, :330, :405-408). Probe only
 * remembers the device, so the SMC lands at the same point in the boot as on stock.
 */
static void mt6785_spm_kick_run(struct platform_device *pdev)
{
	struct arm_smccc_res status, kick;

	arm_smccc_smc(MTK_SIP_KERNEL_SPM_FIRMWARE_STATUS, 0, 0, 0, 0, 0, 0, 0, &status);
	dev_info(&pdev->dev, "spm firmware before the kick: %ld (%s)\n", (long)status.a0,
		 status.a0 == 2 ? "loaded and kicked" :
		 status.a0 == 1 ? "loaded" : status.a0 == 0 ? "NOT loaded" : "not init / refused");

	/*
	 * The vendor's kick, argument for argument: (ARGS, SPMFW_IDX_KICK, firmware index,
	 * DRAM step frequency).
	 */
	arm_smccc_smc(MTK_SIP_KERNEL_SPM_ARGS, SPM_ARGS_SPMFW_IDX_KICK,
		      SPMFW_IDX_DEFAULT, DRAM_STEPS_FREQ_DEFAULT, 0, 0, 0, 0, &kick);
	/*
	 * Logged unconditionally, and the failure is named: a monitor that does not handle
	 * this call answers with an error in a0, and "the kick did nothing" has to be
	 * distinguishable from "the driver never ran".
	 */
	if (kick.a0)
		dev_warn(&pdev->dev,
			 "spm kick: SMC %#x REFUSED, returned %ld (a1 %ld a2 %ld a3 %ld)\n",
			 MTK_SIP_KERNEL_SPM_ARGS, (long)kick.a0, (long)kick.a1,
			 (long)kick.a2, (long)kick.a3);
	else
		dev_info(&pdev->dev,
			 "spm kick: SMC %#x args %u/%u/%u accepted, returned %ld (a1 %ld a2 %ld a3 %ld)\n",
			 MTK_SIP_KERNEL_SPM_ARGS, SPM_ARGS_SPMFW_IDX_KICK, SPMFW_IDX_DEFAULT,
			 DRAM_STEPS_FREQ_DEFAULT, (long)kick.a0, (long)kick.a1, (long)kick.a2,
			 (long)kick.a3);

	arm_smccc_smc(MTK_SIP_KERNEL_SPM_FIRMWARE_STATUS, 0, 0, 0, 0, 0, 0, 0, &status);
	rm6785_spm_last_fw_status = (long)status.a0;
	dev_info(&pdev->dev, "spm firmware after the kick: %ld (%s)\n", (long)status.a0,
		 status.a0 == 2 ? "loaded and kicked" :
		 status.a0 == 1 ? "still only loaded" :
		 status.a0 == 0 ? "NOT loaded" : "not init / refused");

	arm_smccc_smc(MTK_SIP_KERNEL_SPM_GET_PWR_CTRL_ARGS,
		      SPM_PWR_CTRL_SUSPEND, PW_WAKE_SRC, 0, 0, 0, 0, 0, &kick);
	rm6785_spm_last_wake_src = kick.a0;
	dev_info(&pdev->dev, "spm suspend wake_src: %#lx\n", kick.a0);

	if (of_machine_is_compatible("realme,rm6785")) {
		suspend_set_ops(&rm6785_spm_suspend_ops);
		dev_info(&pdev->dev, "spm: installed gated legacy-sleep suspend_ops (replacing raw PSCI deep)\n");
	}
}

static int __init mt6785_spm_kick_late_init(void)
{
	if (mt6785_spm_kick_pdev)
		mt6785_spm_kick_run(mt6785_spm_kick_pdev);
	return 0;
}
late_initcall(mt6785_spm_kick_late_init);

static int mt6785_spm_kick_probe(struct platform_device *pdev)
{
	mt6785_spm_kick_pdev = pdev;
	mt6785_spm_base = devm_ioremap(&pdev->dev, MT6785_SPM_BASE_PHYS, 0x1000);
	if (device_create_file(&pdev->dev, &dev_attr_spm_info))
		dev_warn(&pdev->dev, "failed to create spm_info sysfs attr\n");
	dev_info(&pdev->dev, "spm kick: bound, the SMC sequence runs at late_initcall (as on stock)\n");
	return 0;
}

static const struct of_device_id mt6785_spm_kick_of_match[] = {
	/*
	 * The board's own node (mt6785-xiaomi-rosemary.dts): a reg-less platform device, so
	 * it collides with nothing. The syscon container is kept as a fallback for trees that
	 * only have that one, but a memory-mapped virtio-free node like this one is the honest
	 * shape for a driver that reads no register.
	 */
	{ .compatible = "mediatek,mt6785-spm-kick" },
	{ .compatible = "mediatek,mt6785-scpsys" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6785_spm_kick_of_match);

static struct platform_driver mt6785_spm_kick_driver = {
	.probe = mt6785_spm_kick_probe,
	.driver = {
		.name = "mtk-spm-mt6785-kick",
		.of_match_table = mt6785_spm_kick_of_match,
	},
};
builtin_platform_driver(mt6785_spm_kick_driver);

MODULE_DESCRIPTION("MT6785 SPM firmware kick (PROBE: does the PCM firmware run without the vendor's register setup?)");
MODULE_LICENSE("GPL");
