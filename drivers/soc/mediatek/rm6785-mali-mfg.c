// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6785 Mali-G76 MC4 (MFG) power & clock bring-up for realme RM6785 on Linux 7.3.4.
 *
 * Adapted from Berkcan-1's begonia-mfg.c (Linux 7.3.10), using mainline
 * regulator_get() for MT6359 VPU (VSRAM_GPU = 0.90 V) and VGPU11 (VGPU = 0.80 V)
 * instead of direct PMIC-wrap register access:
 *   1. MT6359 VPU (0.90 V) then VGPU11 (0.80 V).
 *   2. APMIXEDSYS MFGPLL (832 MHz, POSDIV=1, VCO=1664 MHz) & TOP_MUX_MFG.
 *   3. SPM MTCMOS MFG0..MFG5 + INFRACFG_AO MFG1 bus protect release.
 *   4. MFGCFG BG3D clock gate clear, HWCG DCM setup, and timestamp enable.
 */
#define pr_fmt(fmt) "rm6785-mfg: " fmt

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>

/* APMIXEDSYS @ 0x1000c000 */
#define MFGPLL_CON0			0x0250
#define MFGPLL_CON1			0x0254
#define MFGPLL_PWR_CON0			0x025c
#define PLL_EN				BIT(0)
#define PLL_PWR_ON			BIT(0)
#define PLL_ISO_EN			BIT(1)
/* 832 MHz = (26 MHz * 0x100000 / 2^14) / 2 (POSDIV=1, VCO=1664 MHz) */
#define MFGPLL_832MHZ_CON1		0x81100000U

/* TOPCKGEN @ 0x10000000 */
#define CLK_CFG_UPDATE			0x0004
#define CK_CFG_3_SET			0x0054
#define CK_CFG_3_CLR			0x0058

/* INFRACFG_AO @ 0x10001000 */
#define INFRA_TOPAXI_PROTECTEN_STA1	0x0228
#define INFRA_TOPAXI_PROTECTEN_1_STA1	0x0258
#define INFRA_TOPAXI_PROTECTEN_SET	0x02a0
#define INFRA_TOPAXI_PROTECTEN_CLR	0x02a4
#define INFRA_TOPAXI_PROTECTEN_1_SET	0x02a8
#define INFRA_TOPAXI_PROTECTEN_1_CLR	0x02ac
#define MFG1_PROT_STEP1_0_MASK		(BIT(19) | BIT(20) | BIT(21))
#define MFG1_PROT_STEP2_0_MASK		(BIT(21) | BIT(22))

/* SPM @ 0x10006000 */
#define SPM_POWERON_CONFIG_EN		0x0000
#define SPM_PROJECT_CODE_EN		0x0b160001U
#define SPM_PWR_STATUS			0x0160
#define SPM_PWR_STATUS_2ND		0x0164
#define MFG0_PWR_CON			0x0328
#define MFG1_PWR_CON			0x032c
#define MFG2_PWR_CON			0x0330
#define MFG3_PWR_CON			0x0334
#define MFG4_PWR_CON			0x0338
#define MFG5_PWR_CON			0x0350

#define PWR_RST_B			BIT(0)
#define PWR_ISO				BIT(1)
#define PWR_ON				BIT(2)
#define PWR_ON_2ND			BIT(3)
#define PWR_CLK_DIS			BIT(4)

struct mfg_domain {
	const char *name;
	u32 con_ofs;
	u32 sta_mask;
	u32 sram_bits;
	bool release_prot;
};

static const struct mfg_domain mfg_domains[] = {
	{ "MFG0", MFG0_PWR_CON, BIT(4),  0, false },
	{ "MFG1", MFG1_PWR_CON, BIT(7),  2, true  },
	{ "MFG2", MFG2_PWR_CON, BIT(20), 1, false },
	{ "MFG3", MFG3_PWR_CON, BIT(22), 1, false },
	{ "MFG4", MFG4_PWR_CON, BIT(23), 1, false },
	{ "MFG5", MFG5_PWR_CON, BIT(13), 1, false },
};

static DEFINE_MUTEX(mfg_lock);
static bool mfg_on;
static bool mfg_pds_attached;
static bool mfg_used_genpd;
static bool rm6785_mfg_poweroff_en = true;
module_param(rm6785_mfg_poweroff_en, bool, 0644);
static void __iomem *g_spm, *g_infra, *g_top, *g_apmixed, *g_mfgcfg;
static struct regulator *g_vpu, *g_vgpu;
static struct device *g_core_pds[4];
static const char * const mfg_core_names[4] = {
	"core0", "core1", "core2", "core3",
};

static int mfg_domain_off(const struct mfg_domain *d)
{
	void __iomem *con = g_spm + d->con_ofs;
	u32 v;
	int ret;

	if (d->release_prot) {
		writel(MFG1_PROT_STEP1_0_MASK, g_infra + INFRA_TOPAXI_PROTECTEN_1_SET);
		readl_poll_timeout_atomic(g_infra + INFRA_TOPAXI_PROTECTEN_1_STA1, v,
					  (v & MFG1_PROT_STEP1_0_MASK) == MFG1_PROT_STEP1_0_MASK,
					  5, 5000);
		writel(MFG1_PROT_STEP2_0_MASK, g_infra + INFRA_TOPAXI_PROTECTEN_SET);
		readl_poll_timeout_atomic(g_infra + INFRA_TOPAXI_PROTECTEN_STA1, v,
					  (v & MFG1_PROT_STEP2_0_MASK) == MFG1_PROT_STEP2_0_MASK,
					  5, 5000);
	}

	if (d->sram_bits >= 2) {
		writel(readl(con) | BIT(9), con);
		readl_poll_timeout_atomic(con, v, (v & BIT(13)), 5, 5000);
	}
	if (d->sram_bits >= 1) {
		writel(readl(con) | BIT(8), con);
		readl_poll_timeout_atomic(con, v, (v & BIT(12)), 5, 5000);
	}

	writel(readl(con) | PWR_ISO, con);
	writel(readl(con) | PWR_CLK_DIS, con);
	writel(readl(con) & ~PWR_RST_B, con);
	writel(readl(con) & ~(PWR_ON | PWR_ON_2ND), con);

	ret = readl_poll_timeout_atomic(g_spm + SPM_PWR_STATUS, v,
					!(v & d->sta_mask), 5, 5000);
	if (ret)
		pr_warn("%s off PWR_STATUS timeout (%#x)\n", d->name, v);
	readl_poll_timeout_atomic(g_spm + SPM_PWR_STATUS_2ND, v,
				  !(v & d->sta_mask), 5, 5000);
	return ret;
}

static int mfg_domain_on(const struct mfg_domain *d)
{
	void __iomem *con = g_spm + d->con_ofs;
	u32 v;
	int ret;

	writel(readl(con) | PWR_ON, con);
	writel(readl(con) | PWR_ON_2ND, con);

	ret = readl_poll_timeout_atomic(g_spm + SPM_PWR_STATUS, v,
					(v & d->sta_mask) == d->sta_mask,
					5, 5000);
	if (ret) {
		pr_err("%s PWR_STATUS timeout (%#x)\n", d->name, v);
		return ret;
	}
	ret = readl_poll_timeout_atomic(g_spm + SPM_PWR_STATUS_2ND, v,
					(v & d->sta_mask) == d->sta_mask,
					5, 5000);
	if (ret) {
		pr_err("%s PWR_STATUS_2ND timeout (%#x)\n", d->name, v);
		return ret;
	}

	writel(readl(con) & ~PWR_CLK_DIS, con);
	writel(readl(con) & ~PWR_ISO, con);
	writel(readl(con) | PWR_RST_B, con);

	if (d->sram_bits >= 1) {
		writel(readl(con) & ~BIT(8), con);
		ret = readl_poll_timeout_atomic(con, v, !(v & BIT(12)), 5, 5000);
		if (ret) {
			pr_err("%s SRAM0 ack timeout (%#x)\n", d->name, v);
			return ret;
		}
	}
	if (d->sram_bits >= 2) {
		writel(readl(con) & ~BIT(9), con);
		ret = readl_poll_timeout_atomic(con, v, !(v & BIT(13)), 5, 5000);
		if (ret) {
			pr_err("%s SRAM1 ack timeout (%#x)\n", d->name, v);
			return ret;
		}
	}

	if (d->release_prot) {
		writel(MFG1_PROT_STEP2_0_MASK, g_infra + INFRA_TOPAXI_PROTECTEN_CLR);
		writel(MFG1_PROT_STEP1_0_MASK, g_infra + INFRA_TOPAXI_PROTECTEN_1_CLR);
	}
	return 0;
}

int rm6785_mfg_power_on(struct device *dev);
void rm6785_mfg_power_off(void);

int rm6785_mfg_power_on(struct device *dev)
{
	int ret, i;
	u32 val;

	if (!of_machine_is_compatible("mediatek,mt6785"))
		return 0;

	guard(mutex)(&mfg_lock);
	if (mfg_on)
		return 0;

	if (!g_spm)
		g_spm = ioremap(0x10006000, 0x1000);
	if (!g_infra)
		g_infra = ioremap(0x10001000, 0x1000);
	if (!g_top)
		g_top = ioremap(0x10000000, 0x1000);
	if (!g_apmixed)
		g_apmixed = ioremap(0x1000c000, 0x1000);
	if (!g_mfgcfg)
		g_mfgcfg = ioremap(0x13fbf000, 0x1000);

	if (!g_spm || !g_infra || !g_top || !g_apmixed || !g_mfgcfg) {
		pr_err("missing MMIO bank spm=%d infra=%d top=%d apm=%d mfg=%d\n",
		       !!g_spm, !!g_infra, !!g_top, !!g_apmixed, !!g_mfgcfg);
		return -ENODEV;
	}

	/* 1. Power on VSRAM_GPU (VPU = 0.90 V) first, then VGPU (VGPU11 = 0.80 V).
	 *    Matches MT6785 OPP envelope (VSRAM = VGPU + 100 mV, opp-850000000).
	 */
	if (!g_vpu && dev) {
		g_vpu = devm_regulator_get_optional(dev, "vpu");
		if (IS_ERR(g_vpu)) {
			ret = PTR_ERR(g_vpu);
			g_vpu = NULL;
			if (ret == -EPROBE_DEFER)
				return ret;
			pr_warn("vpu regulator unavailable (%d), assuming bootloader/genpd state\n", ret);
		}
	}
	if (g_vpu) {
		ret = regulator_set_voltage(g_vpu, 900000, 900000);
		if (ret)
			pr_warn("vpu set_voltage 900mV failed (%d)\n", ret);
		ret = regulator_enable(g_vpu);
		if (ret) {
			pr_err("vpu enable failed (%d)\n", ret);
			return ret;
		}
		usleep_range(300, 500);
	}

	if (!g_vgpu && dev) {
		g_vgpu = devm_regulator_get_optional(dev, "vgpu");
		if (IS_ERR(g_vgpu)) {
			ret = PTR_ERR(g_vgpu);
			g_vgpu = NULL;
			if (ret == -EPROBE_DEFER)
				return ret;
			pr_warn("vgpu regulator unavailable (%d), assuming bootloader/genpd state\n", ret);
		}
	}
	if (g_vgpu) {
		ret = regulator_set_voltage(g_vgpu, 800000, 800000);
		if (ret)
			pr_warn("vgpu set_voltage 800mV failed (%d)\n", ret);
		ret = regulator_enable(g_vgpu);
		if (ret) {
			pr_err("vgpu enable failed (%d)\n", ret);
			return ret;
		}
		usleep_range(300, 500);
	}

	/* 2. Enable MFGPLL @ 832 MHz and switch TOP_MUX_MFG to mfgpll_ck (parent 1). */
	writel(readl(g_apmixed + MFGPLL_PWR_CON0) | PLL_PWR_ON, g_apmixed + MFGPLL_PWR_CON0);
	udelay(2);
	writel(readl(g_apmixed + MFGPLL_PWR_CON0) & ~PLL_ISO_EN, g_apmixed + MFGPLL_PWR_CON0);
	udelay(2);
	writel(MFGPLL_832MHZ_CON1, g_apmixed + MFGPLL_CON1);
	writel(readl(g_apmixed + MFGPLL_CON0) | PLL_EN, g_apmixed + MFGPLL_CON0);
	udelay(30);

	writel(BIT(23) | (3U << 16), g_top + CK_CFG_3_CLR);
	writel(1U << 16, g_top + CK_CFG_3_SET);
	writel(BIT(14), g_top + CLK_CFG_UPDATE);
	udelay(5);

	/* 3. Power on MFG0..MFG5 MTCMOS domains.
	 *    Attach and hold the DT power-domains (core0..core3, whose parents
	 *    are mfg and mfg_async) via genpd/runtime PM so genpd_sync_state()
	 *    never powers off the four Mali shader cores after probe.
	 */
	if (dev && of_property_present(dev->of_node, "power-domains")) {
		int pds_ok = 0;

		if (!mfg_pds_attached) {
			for (i = 0; i < ARRAY_SIZE(mfg_core_names); i++) {
				struct device *pd_dev =
					dev_pm_domain_attach_by_name(dev, mfg_core_names[i]);

				if (IS_ERR_OR_NULL(pd_dev)) {
					pr_warn("attach %s failed (%ld)\n",
						mfg_core_names[i], PTR_ERR(pd_dev));
					continue;
				}
				g_core_pds[i] = pd_dev;
			}
			mfg_pds_attached = true;
		}
		for (i = 0; i < ARRAY_SIZE(mfg_core_names); i++) {
			if (!g_core_pds[i])
				continue;
			ret = pm_runtime_get_sync(g_core_pds[i]);
			if (ret < 0) {
				pr_warn("pm_runtime_get_sync %s failed (%d)\n",
					mfg_core_names[i], ret);
				pm_runtime_put_noidle(g_core_pds[i]);
				continue;
			}
			pds_ok++;
		}
		mfg_used_genpd = (pds_ok == ARRAY_SIZE(mfg_core_names));
		if (!mfg_used_genpd) {
			pr_warn("only %d/%zu core genpds active, falling back to direct SPM writes\n",
				pds_ok, ARRAY_SIZE(mfg_core_names));
			writel(SPM_PROJECT_CODE_EN, g_spm + SPM_POWERON_CONFIG_EN);
			for (i = 0; i < ARRAY_SIZE(mfg_domains); i++) {
				ret = mfg_domain_on(&mfg_domains[i]);
				if (ret)
					return ret;
			}
		}
	} else {
		mfg_used_genpd = false;
		writel(SPM_PROJECT_CODE_EN, g_spm + SPM_POWERON_CONFIG_EN);
		for (i = 0; i < ARRAY_SIZE(mfg_domains); i++) {
			ret = mfg_domain_on(&mfg_domains[i]);
			if (ret)
				return ret;
		}
	}

	/* 4. Ungate BG3D clock, set MFG HWCG DCM, enable timestamp register. */
	writel(BIT(0), g_mfgcfg + 0x08);
	val = readl(g_mfgcfg + 0xb0);
	val &= ~(BIT(8) | BIT(10));
	writel(val, g_mfgcfg + 0xb0);
	val = readl(g_mfgcfg + 0x20);
	val |= BIT(23) | BIT(25);
	writel(val, g_mfgcfg + 0x20);
	writel(readl(g_mfgcfg + 0x24) | BIT(0), g_mfgcfg + 0x24);
	writel(BIT(0), g_mfgcfg + 0x130);

	mfg_on = true;
	pr_info_once("MFG0..5 + MFGPLL(832MHz) + VGPU(0.80V)/VSRAM(0.90V) powered on (cg=%#x spm=%#x/%#x)\n",
		     readl(g_mfgcfg + 0x00), readl(g_spm + SPM_PWR_STATUS),
		     readl(g_spm + SPM_PWR_STATUS_2ND));
	return 0;
}
EXPORT_SYMBOL(rm6785_mfg_power_on);

void rm6785_mfg_power_off(void)
{
	int i;

	if (!of_machine_is_compatible("mediatek,mt6785"))
		return;

	guard(mutex)(&mfg_lock);
	if (!mfg_on || !rm6785_mfg_poweroff_en)
		return;

	/* 1. Gate BG3D clock in MFGCFG (SET = 0x04). */
	if (g_mfgcfg)
		writel(BIT(0), g_mfgcfg + 0x04);

	/* 2. Power down MFG5..MFG0 (genpd preferred, SPM fallback). */
	if (mfg_used_genpd) {
		for (i = ARRAY_SIZE(g_core_pds) - 1; i >= 0; i--) {
			if (g_core_pds[i])
				pm_runtime_put_sync(g_core_pds[i]);
		}
	} else if (g_spm && g_infra) {
		writel(SPM_PROJECT_CODE_EN, g_spm + SPM_POWERON_CONFIG_EN);
		for (i = ARRAY_SIZE(mfg_domains) - 1; i >= 0; i--)
			mfg_domain_off(&mfg_domains[i]);
	}

	/* 3. Switch TOP_MUX_MFG back to 26 MHz XTAL and disable MFGPLL. */
	if (g_top) {
		writel(BIT(23) | (3U << 16), g_top + CK_CFG_3_CLR);
		writel(BIT(14), g_top + CLK_CFG_UPDATE);
		udelay(5);
	}
	if (g_apmixed) {
		writel(readl(g_apmixed + MFGPLL_CON0) & ~PLL_EN,
		       g_apmixed + MFGPLL_CON0);
		udelay(2);
		writel(readl(g_apmixed + MFGPLL_PWR_CON0) | PLL_ISO_EN,
		       g_apmixed + MFGPLL_PWR_CON0);
		udelay(2);
		writel(readl(g_apmixed + MFGPLL_PWR_CON0) & ~PLL_PWR_ON,
		       g_apmixed + MFGPLL_PWR_CON0);
	}

	/* 4. Power down VGPU11 first, then VSRAM_GPU (VPU). */
	if (g_vgpu)
		regulator_disable(g_vgpu);
	if (g_vpu)
		regulator_disable(g_vpu);

	mfg_on = false;
	pr_info_once("MFG powered off cleanly\n");
}
EXPORT_SYMBOL(rm6785_mfg_power_off);
