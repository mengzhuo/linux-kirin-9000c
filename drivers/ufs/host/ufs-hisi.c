// SPDX-License-Identifier: GPL-2.0-only
/*
 * HiSilicon Hixxxx UFS Driver
 *
 * Copyright (c) 2016-2017 Linaro Ltd.
 * Copyright (c) 2016-2017 HiSilicon Technologies Co., Ltd.
 */

#include <linux/time.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/dma-mapping.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/io.h>

#define UFS_SYSCTRL_MEMORY_CTRL_TP	0x280
#define UFS_SYSCTRL_MEMORY_CTRL		0x288
#define ACTRL_ISO_EN_GROUP0_PERI_OFFSET	0x000

#include <ufs/ufshcd.h>
#include "ufshcd-pltfrm.h"
#include <ufs/unipro.h>
#include "ufs-hisi.h"
#include <ufs/ufshci.h>
#include <ufs/ufs_quirks.h>
#include <linux/arm-smccc.h>

void ufs_crg_init_once(void);
static int ufs_hisi_mphy_init(struct ufs_hisi_host *host);

/*
 * Kirin 9000C has 5 CRG (Clock & Reset Generator) controllers.
 * Vendor kernel initializes all of them via clk-extreme-* drivers.
 * Without those drivers, hardware clock gates default to unknown state.
 * We brute-force enable all separated-gate registers in every CRG
 * so that downstream IP blocks (UFS, SDHCI, etc.) can be accessed.
 */
static const struct {
	u32		base;
	u32		size;
	const char	*name;
} kirin9000c_crgs[] = {
	/* hsdt (0xEE262000) is safe to access.
	 * main CRG (0xFFB85000) is also accessible — vendor
	 * ufs_sub_sys_crg_reset_release writes it directly.
	 * AGENTS.md pitfall #23 confirms the old "SError-locked"
	 * conclusion was wrong (9000S offsets were used by mistake).
	 * hsdt1/sctrl/pctrl: not yet re-verified after pitfall #23.
	 */
	{ 0xEE262000, 0x1000, "hsdt" },
};

static const u32 hsdt_known_offsets[] = { 0x000, 0x060 };

static void crg_enable_gates(void __iomem *crg, const char *name)
{
	int i;
	u32 offset;

	for (i = 0; i < ARRAY_SIZE(hsdt_known_offsets); i++) {
		offset = hsdt_known_offsets[i];
		writel(0xffffffff, crg + offset + 0x0);
		pr_info("ufs-hisi: %s CRG +0x%03x: enabled\n", name, offset);
	}
}

void ufs_crg_init_once(void)
{
	static bool inited;
	int i;

	if (inited)
		return;
	inited = true;

		for (i = 0; i < ARRAY_SIZE(kirin9000c_crgs); i++) {
		void __iomem *crg;

		crg = ioremap(kirin9000c_crgs[i].base, kirin9000c_crgs[i].size);
		if (crg) {
			crg_enable_gates(crg, kirin9000c_crgs[i].name);
			iounmap(crg);
		}
	}
}

/* Release UFS subsystem reset via main CRG (crgctrl @ 0xFFB85000).
 * Vendor ufs_sub_sys_crg_reset_release (0x15babf8): write SCPERRSTDIS1
 * (0x210) bit19 = IP_RST_UFS_SUBSYS_CRG, poll SCPERRSTSTAT1 (0x214)
 * bit19 until released. Without this the UniPro block stays in reset
 * and link startup never progresses (unipro_state stays 0x0).
 */
static void ufs_hisi_crg_ufs_reset_release(struct ufs_hisi_host *host)
{
	void __iomem *crg;
	u32 reg;
	int retries = 2000;

	crg = ioremap(0xFFB85000, 0x1000);
	if (!crg)
		return;

	writel(BIT(IP_RST_UFS_SUBSYS_CRG), crg + SOC_SCTRL_SCPERRSTDIS1);
	do {
		reg = readl(crg + SCTRL_SCPERRSTSTAT1_OFFSET);
		if (!(reg & BIT(IP_RST_UFS_SUBSYS_CRG)))
			break;
		udelay(1);
	} while (retries--);

	iounmap(crg);
	if (retries <= 0)
		dev_warn(host->hba->dev,
			 "UFS subsystem reset release timeout, stat=0x%x\n", reg);
	else
		dev_info(host->hba->dev, "UFS subsystem reset released\n");
}



static void ufs_hisi_clk_init(struct ufs_hba *hba)
{
	struct ufs_hisi_host *host = ufshcd_get_variant(hba);

	ufs_sys_ctrl_clr_bits(host, BIT_SYSCTRL_REF_CLOCK_EN, PHY_CLK_CTRL);
	if (ufs_sys_ctrl_readl(host, PHY_CLK_CTRL) & BIT_SYSCTRL_REF_CLOCK_EN)
		mdelay(1);
	/* use abb clk */
	ufs_sys_ctrl_clr_bits(host, BIT_UFS_REFCLK_SRC_SEl, UFS_SYSCTRL);
	ufs_sys_ctrl_clr_bits(host, BIT_UFS_REFCLK_ISO_EN, PHY_ISO_EN);
	/* open mphy ref clk */
	ufs_sys_ctrl_set_bits(host, BIT_SYSCTRL_REF_CLOCK_EN, PHY_CLK_CTRL);

	/* copy vendor working-state main CRG div/mux config (0x0a8-0x11c),
	 * enables UFS clocks (clk_ufsio_ref/clk_ufsphy_ref) + aligns others
	 */
	{
		static const struct { u32 off; u32 val; } mcrg_cfg[] = {
			/* vendor working-state div/mux region (0x0a8-0x11c, 只写 div/mux,
			 * 不碰 gate SET-only 寄存器 — gate 全 1 写会置位不该置的位导致挂) */
			{ 0x0a8, 0x2506 }, { 0x0ac, 0x6119 }, { 0x0b0, 0x1232 },
			{ 0x0b4, 0x5040 }, { 0x0b8, 0x4100 }, { 0x0bc, 0xff8f },
			{ 0x0c0, 0x3f3f }, { 0x0c4, 0xc60f }, { 0x0c8, 0x3fa5 },
			{ 0x0cc, 0xf0ef }, { 0x0d0, 0x2111 }, { 0x0d4, 0xe2bf },
			{ 0x0d8, 0x2f03 }, { 0x0dc, 0x800d }, { 0x0e0, 0xb3af },
			{ 0x0e4, 0x3e6f }, { 0x0e8, 0x42f }, { 0x0ec, 0xc4d5 },
			{ 0x0f0, 0xffff }, { 0x0f4, 0xf7ef }, { 0x0f8, 0xffff },
			{ 0x0fc, 0xffff }, { 0x100, 0x8519 }, { 0x104, 0xefe0 },
			{ 0x108, 0x3425 }, { 0x10c, 0x4800 }, { 0x110, 0xa0280a0 },
			{ 0x114, 0x0d }, { 0x118, 0xdffffeff }, { 0x11c, 0x6afd8447 },
		};
		void __iomem *mcrg = ioremap(0xFFB85000, 0x1000);
		int i;

		if (mcrg) {
			for (i = 0; i < ARRAY_SIZE(mcrg_cfg); i++)
				writel(mcrg_cfg[i].val, mcrg + mcrg_cfg[i].off);
			dev_info(hba->dev,
				"UFS main CRG div/mux config copied (vendor values)\n");
			iounmap(mcrg);
		}
	}
}

static void ufs_hisi_soc_init(struct ufs_hba *hba)
{
	struct ufs_hisi_host *host = ufshcd_get_variant(hba);
	u32 reg;

	if (!IS_ERR(host->rst))
		reset_control_assert(host->rst);

	/* HC_PSW powerup */
	ufs_sys_ctrl_set_bits(host, BIT_UFS_PSW_MTCMOS_EN, PSW_POWER_CTRL);
	udelay(10);
	/* notify PWR ready */
	ufs_sys_ctrl_set_bits(host, BIT_SYSCTRL_PWR_READY, HC_LP_CTRL);
	/* [DEC/RT] vendor 9000C ufs_soc_init (0x17896d8) does NOT touch
	 * UFS_DEVICE_RESET_CTRL (0x60) — mainline's 0x60 sequence (from
	 * hi3660) may reset the device into a bad state. Skipped. */

	reg = ufs_sys_ctrl_readl(host, PHY_CLK_CTRL);
	reg = (reg & ~MASK_SYSCTRL_CFG_CLOCK_FREQ) | UFS_FREQ_CFG_CLK;
	/* set cfg clk freq */
	ufs_sys_ctrl_writel(host, reg, PHY_CLK_CTRL);
	/* set ref clk freq */
	ufs_sys_ctrl_clr_bits(host, MASK_SYSCTRL_REF_CLOCK_SEL, PHY_CLK_CTRL);
	/* bypass ufs clk gate */
	ufs_sys_ctrl_set_bits(host, MASK_UFS_CLK_GATE_BYPASS,
						 CLOCK_GATE_BYPASS);
	ufs_sys_ctrl_set_bits(host, MASK_UFS_SYSCRTL_BYPASS, UFS_SYSCTRL);

	/* open psw clk */
	ufs_sys_ctrl_set_bits(host, BIT_SYSCTRL_PSW_CLK_EN, PSW_CLK_CTRL);
	/* disable ufshc iso */
	ufs_sys_ctrl_clr_bits(host, BIT_UFS_PSW_ISO_CTRL, PSW_POWER_CTRL);
	/* disable phy iso */
	ufs_sys_ctrl_clr_bits(host, BIT_UFS_PHY_ISO_CTRL, PHY_ISO_EN);
	/* notice iso disable */
	ufs_sys_ctrl_clr_bits(host, BIT_SYSCTRL_LP_ISOL_EN, HC_LP_CTRL);

	/* disable lp_reset_n */
	ufs_sys_ctrl_set_bits(host, BIT_SYSCTRL_LP_RESET_N, RESET_CTRL_EN);
	mdelay(1);

	/* [DEC/RT] vendor 9000C soc_init skips the 0x60 device-reset
	 * toggle entirely (hi3660 legacy). Skipped to avoid resetting
	 * the device into a bad state. */

	/* Release UFS subsystem reset via main CRG (crgctrl @ 0xFFB85000),
	 * vendor ufs_sub_sys_crg_reset_release — see function below.
	 */
	ufs_hisi_crg_ufs_reset_release(host);

	/* Memory TRA config — vendor ufs_soc_init().
	 * Sets memory timing registers for UFS controller RAM.
	 */
	{
		u32 reg;

		reg = ufs_sys_ctrl_readl(host, UFS_SYSCTRL_MEMORY_CTRL_TP);
		reg |= BIT(11);
		reg &= ~BIT(12);
		ufs_sys_ctrl_writel(host, reg, UFS_SYSCTRL_MEMORY_CTRL_TP);

		reg = ufs_sys_ctrl_readl(host, UFS_SYSCTRL_MEMORY_CTRL);
		reg |= BIT(16);
		reg &= ~BIT(17);
		ufs_sys_ctrl_writel(host, reg, UFS_SYSCTRL_MEMORY_CTRL);
	}

	/* Release MPHY ISO — vendor ufs_soc_init() step 10.
	 * Without this, the UFS PHY stays in isolation and UIC commands timeout.
	 */
	if (host->actrl)
		ufs_actrl_writel(host, 0x00210000, ACTRL_ISO_EN_GROUP0_PERI_OFFSET);

	/*
	 * [DEC/RT] vendor hufs_set_buck_voltage (0x16a2e78) sets UFS VCCQ
	 * to 1.31-1.35V via PMIC buck2 (SPMI). Mainline uses fixed vccq
	 * 1.2V and never reads the real PMIC value. Probe buck2 (slave 0,
	 * ext-reg 0xd101) through the SPMI controller (0xFB210000, ch2)
	 * to check the real supply.
	 */
	{
		void __iomem *spmi = ioremap(0xFB210000, 0x1000);
		u32 cmd, data = 0;
		int si;

		if (spmi) {
			/* [RT] buck2 vset-table: 档 0x32(50)=1.37V is the
			 * firmware default (correct for this UFS). Vendor
			 * hufs_set_buck_voltage targets 1.31V (0x2c) but
			 * changing it did not help link startup. Read-only
			 * probe to confirm supply state. */
			cmd = BIT(31) | (6 << 24) | (3 << 20) | (0xd101 & 0xffff);
			writel(cmd, spmi + 0x600 + 0x100);
			for (si = 0; si < 1000; si++) {
				if (!(readl(spmi + 0x600 + 0x100) & BIT(31)))
					break;
				udelay(10);
			}
			data = readl(spmi + 0x600 + 0x104);
			dev_info(hba->dev, "PMIC buck2 SPMI read: cmd=0x%08x data=0x%08x (0x32=1.37V fw default)\n",
				 cmd, data);
			/*
			 * [EXPERIMENT DISABLED build371] SPMI PMIC rail write
			 * (reg 0x17 |= 0x80, [DEC] vendor hufs_regulator_init
			 * 0x16a2dc8) caused on-target async SError panic in
			 * ufs_hisi_soc_init+0x700 (SPMI write command
			 * 0x6200017 = slave2 reg0x17 aborted). The SPMI domain
			 * is only partially alive in mainline boot. This code
			 * was NEVER in build363-369 images — it was committed
			 * during the build364 cleanup and only reached hardware
			 * in build370. Disabled; PCIe does NOT depend on it
			 * (build370 proved DBI 0x36b019e5 without the rail). */
			(void)si;
			iounmap(spmi);
		}
	}

	/*
	 * [DEC 2026-08-14, KASLR off] vendor ufs_soc_init (0x17896d8)
	 * writes SCCLKDIV9 (0x274 = UFS_SYS_CLK_DIV_224M) and SCPEREN4
	 * (0x1b0 = 0x4000) to SCTRL (hisilicon,sysctrl = 0xFB21B000) —
	 * NOT ufs_sys_ctrl (0xfa3fd000). Mainline wrote the wrong base.
	 */
	if (host->sysctrl) {
		/* [RT debug] does the sctrl clock write change 0xD053?
		 * build315 (no sctrl write) saw 0xa0 (link up), now 0x102. */
		u32 d_before = 0, d_after = 0;

		if (host->ufs_unipro_base)
			ufs_hisi_unipro_read(host, DME_UNIPRO_STATE, &d_before);
		ufs_sctrl_writel(host, UFS_SYS_CLK_DIV_224M, SCTRL_SCCLKDIV9_OFFSET);
		ufs_sctrl_writel(host, 0x4000, SCTRL_SCPEREN4_OFFSET);
		dmb(oshst);
		usleep_range(100, 200);
		if (host->ufs_unipro_base)
			ufs_hisi_unipro_read(host, DME_UNIPRO_STATE, &d_after);
		dev_info(hba->dev, "UFS sctrl clk: +0x274=0x%08x +0x1b0=0x%08x 0xD053: 0x%x->0x%x\n",
			 ufs_sctrl_readl(host, SCTRL_SCCLKDIV9_OFFSET),
			 ufs_sctrl_readl(host, SCTRL_SCPEREN4_OFFSET),
			 d_before, d_after);
	}

	if (!IS_ERR(host->rst))
		reset_control_deassert(host->rst);

	/*
	 * [DEC/RT 2026-08-14] vendor hufs engine enable (0x169ca08):
	 * HCI+0x20=0x400, +0x94/+0x9c, +0x90=0x2, poll +0x20 bit10.
	 * [RT] running this BEFORE framework HCE raised HCS 0x8→0x10f
	 * (UCRDY+UTRLRDY+UTMRLRDY all set); framework HCE write then
	 * reset it to 0x8 and later re-writes were ignored. Complete
	 * the vendor sequence here: enable engine, then set HCE and
	 * wait — matching vendor's soc_init → hba_enable order.
	 */
	{
		int i;
		u32 pre_d053 = 0;

		if (host->ufs_unipro_base)
			ufs_hisi_unipro_read(host, DME_UNIPRO_STATE, &pre_d053);
		dev_info(hba->dev, "soc_init pre-engine: HCS=0x%x 0xD053=0x%x (firmware link state)\n",
			 ufshcd_readl(hba, REG_CONTROLLER_STATUS), pre_d053);

		/* [RT build317r] engine is ALREADY ready (HCS=0x10f) from
		 * firmware — the engine-enable sequence + UTRL/UTMRL writes
		 * may disturb the firmware link state (0xD053 0xa0->0x102).
		 * Test: skip them and see if 0xD053 stays 0xa0. */
		if (0) {
		ufshcd_writel(hba, 0x400, 0x20);
		ufshcd_writel(hba, 0x0, 0x94);
		ufshcd_writel(hba, 0x0, 0x9c);
		ufshcd_writel(hba, 0x2, 0x90);
		dmb(oshst);
		for (i = 0; i < 1000; i++) {
			if (ufshcd_readl(hba, 0x20) & BIT(10))
				break;
			udelay(10);
		}
		dev_info(hba->dev, "soc_init engine-enable: HCS=0x%x (after %d polls)\n",
			 ufshcd_readl(hba, REG_CONTROLLER_STATUS), i);

		ufshcd_writel(hba, lower_32_bits(hba->utrdl_dma_addr), 0x50);
		ufshcd_writel(hba, upper_32_bits(hba->utrdl_dma_addr), 0x54);
		ufshcd_writel(hba, lower_32_bits(hba->utmrdl_dma_addr), 0x70);
		ufshcd_writel(hba, upper_32_bits(hba->utmrdl_dma_addr), 0x74);
		ufshcd_writel(hba, 0x1, 0x60);	/* UTRL run-stop */
		ufshcd_writel(hba, 0x1, 0x90);	/* UTMRL run-stop */
		dmb(oshst);
		usleep_range(100, 200);
		dev_info(hba->dev, "soc_init UTRL/UTMRL base+run-stop: HCS=0x%x\n",
			 ufshcd_readl(hba, REG_CONTROLLER_STATUS));
		}
		{
			u32 post_d053 = 0;

			if (host->ufs_unipro_base)
				ufs_hisi_unipro_read(host, DME_UNIPRO_STATE, &post_d053);
			dev_info(hba->dev, "soc_init skip-engine: HCS=0x%x 0xD053=0x%x\n",
				 ufshcd_readl(hba, REG_CONTROLLER_STATUS), post_d053);
		}
	}

	/* [RT debug] track when HCS ready bits decay after soc_init —
	 * 0x10f (ready) observed here, but framework HCE PRE sees 0x0.
	 * Sample at 1ms/10ms/100ms to find the decay point. */
	{
		int i;
		u32 h;

		for (i = 0; i < 10; i++) {
			usleep_range(1000, 1100);
			h = ufshcd_readl(hba, REG_CONTROLLER_STATUS);
			dev_info(hba->dev, "soc_init HCS decay t+%dms: 0x%x\n",
				 (i + 1), h);
			if (!(h & 0xf))
				break;
		}
		dev_info(hba->dev, "soc_init end: HCS=0x%x HCE=0x%x\n",
			 ufshcd_readl(hba, REG_CONTROLLER_STATUS),
			 ufshcd_readl(hba, REG_CONTROLLER_ENABLE));
	}
}

/*
 * [DEC 2026-08-14, KASLR off] vendor hufs_hce_enable_notify (0x169c9e0):
 * PRE (before HCE write): wait HCS(0x30) bit3, then HCI+0x20=0x400,
 * HCI+0x94/0x9c, HCI+0x90=0x2, poll HCI+0x20 bit10. Registered via
 * ufs_hba_variant_ops.hce_enable_notify so the framework calls it at
 * the vendor-identical PRE/POST timing. [RT] pre-HCE run in soc_init
 * raised HCS 0x8 -> 0x10f (UCRDY+UTRLRDY+UTMRLRDY all set); the
 * framework's HCE write then cleared them — POST must re-assert.
 */
static int ufs_hisi_hce_enable_notify(struct ufs_hba *hba,
				      enum ufs_notify_change_status status)
{
	int i;

	if (status != PRE_CHANGE)
		return 0;

	/* [DEC 0x169ca08] hufs engine enable: HCI+0x20=0x400, +0x94/+0x9c,
	 * +0x90=0x2, poll +0x20 bit10. [RT] raises HCS 0x8→0x10f
	 * (UCRDY+UTRLRDY+UTMRLRDY). Runs at PRE (before framework would
	 * write HCE; SKIP_HCE_START quirk prevents that write). */
	ufshcd_writel(hba, 0x400, 0x20);
	ufshcd_writel(hba, 0x0, 0x94);
	ufshcd_writel(hba, 0x0, 0x9c);
	ufshcd_writel(hba, 0x2, 0x90);
	dmb(oshst);
	for (i = 0; i < 1000; i++) {
		if (ufshcd_readl(hba, 0x20) & BIT(10))
			break;
		udelay(10);
	}
	dev_info(hba->dev, "HCE PRE: HCS=0x%x +0x20=0x%x +0x90=0x%x (after %d polls)\n",
		 ufshcd_readl(hba, REG_CONTROLLER_STATUS),
		 ufshcd_readl(hba, 0x20), ufshcd_readl(hba, 0x90), i);
	return 0;
}

static int ufs_hisi_link_startup_pre_change(struct ufs_hba *hba)
{
	struct ufs_hisi_host *host = ufshcd_get_variant(hba);

	/* Configure MPHY physical layer (CDR/equalizer/PLL) before link startup */
	ufs_hisi_mphy_init(host);

	/* build330 崩溃回退: pre_change 恢复 build319 版 (unipro_base 属性写)。
	 * build330 用 0xfa3fd000 base 写 DME 触发 panic — 基址实验证据已记录
	 * (0xfa3fd000+attr<<2 越界入 unipro 区, 0xfa431020 STICKS vs 0xfa434020
	 * rejected, 但触发无效)。恢复稳定版本, 等待 vendor 实测。 */
	{
		u32 v;

		ufs_hisi_dme_set(host, UIC_ARG_MIB_SEL(0x7C, 0x0), 0xF);
		ufs_hisi_dme_set(host, UIC_ARG_MIB_SEL(0x7C, 0x1), 0xF);
		if (!ufs_hisi_dme_get(host, UIC_ARG_MIB_SEL(0x14, 0x4), &v)) {
			ufs_hisi_dme_set(host, UIC_ARG_MIB_SEL(0x14, 0x4), v | 4);
			ufs_hisi_dme_set(host, UIC_ARG_MIB_SEL(0x14, 0x5), v | 4);
		}
		if (!ufs_hisi_dme_get(host, UIC_ARG_MIB_SEL(0x56, 0x0), &v))
			ufs_hisi_dme_set(host, UIC_ARG_MIB_SEL(0x56, 0x1), v | 1);
		ufs_hisi_dme_set(host, UIC_ARG_MIB_SEL(0x1564, 0x0), 0xFA);
		ufs_hisi_dme_set(host, UIC_ARG_MIB_SEL(0x9529, 0x0), 0x4);

		dev_info(hba->dev, "hufs self uic config: vendor DME attrs set, "
			 "trigger 0xD014=1\n");
		ufs_hisi_dme_set(host, UIC_ARG_MIB_SEL(0xD014, 0x0), 0x1);
	}

	return 0;
}

static int ufs_hisi_link_startup_post_change(struct ufs_hba *hba)
{
	struct ufs_hisi_host *host = ufshcd_get_variant(hba);

	/* Unipro DL_AFC0CreditThreshold */
	ufs_hisi_dme_set(host, UIC_ARG_MIB(0x2044), 0x0);
	/* Unipro DL_TC0OutAckThreshold */
	ufs_hisi_dme_set(host, UIC_ARG_MIB(0x2045), 0x0);
	/* Unipro DL_TC0TXFCThreshold */
	ufs_hisi_dme_set(host, UIC_ARG_MIB(0x2040), 0x9);

	/* not bypass ufs clk gate */
	ufs_sys_ctrl_clr_bits(host, MASK_UFS_CLK_GATE_BYPASS,
						CLOCK_GATE_BYPASS);
	ufs_sys_ctrl_clr_bits(host, MASK_UFS_SYSCRTL_BYPASS,
						UFS_SYSCTRL);

	/* select received symbol cnt */
	ufs_hisi_dme_set(host, UIC_ARG_MIB(0xd09a), 0x80000000);
	 /* reset counter0 and enable */
	ufs_hisi_dme_set(host, UIC_ARG_MIB(0xd09c), 0x00000005);

	return 0;
}

/* MPHY v300 pre-link attributes — from vendor ufs_scorpio.c.
 * These configure the physical layer (CDR, equalizer, PLL) before
 * UniPro link startup. Without them the link stays down (0x80).
 */
static const struct ufs_attr_cfg hufs_mphy_v300_pre_link_attr[] = {
	{ 0x000000DF, 0x00000002 }, /* VCO_AUTO_CHG */
	{ 0x00020003, 0x0000000A }, /* AD_DIF_P_LS_TIMEOUT_VAL, lane0 */
	{ 0x00030003, 0x0000000A }, /* AD_DIF_P_LS_TIMEOUT_VAL, lane1 */
	{ 0x00020004, 0x00000064 }, /* AD_DIF_N_LS_TIMEOUT_VAL, lane0 */
	{ 0x00030004, 0x00000064 }, /* AD_DIF_N_LS_TIMEOUT_VAL, lane1 */
	{ 0x00020017, 0x00000084 }, /* RX_AFE_CTRL lane0, HW cal bits */
	{ 0x00030017, 0x00000084 }, /* RX_AFE_CTRL lane1, HW cal bits */
	{ 0x00000057, 0x00000000 }, /* AFE_CONFIG_IX lane0 */
	{ 0x00010057, 0x00000000 }, /* AFE_CONFIG_IX lane1 */
	{ 0x00000059, 0x00000022 }, /* AFE_CONFIG_XII lane0 */
	{ 0x00010059, 0x00000022 }, /* AFE_CONFIG_XII lane1 */
	{ 0x0000007B, 0x00000023 }, /* TX_AFE_CONFIG_II lane0 */
	{ 0x0001007B, 0x00000023 }, /* TX_AFE_CONFIG_II lane1 */
	{ 0x000200F0, 0x00000001 }, /* RX enable, lane0 */
	{ 0x000300F0, 0x00000001 }, /* RX enable, lane1 */
	{ 0x000200C7, 0x1 }, /* enable override */
	{ 0x000300C7, 0x1 },
	{ 0x00020092, 0x1 }, /* RX_HIBERN8TIME_CAPABILITY lane0 */
	{ 0x00030092, 0x1 },
	{ 0x0002009D, 0x1 }, /* RX_HS_Equalizer_Setting_Capability */
	{ 0x0003009D, 0x1 },
	{ 0x000200C7, 0x0 }, /* disable override */
	{ 0x000300C7, 0x0 },
	{ 0x000200E9, 0x00000040 }, /* RX_HS_DATA_VALID_TIMER_VAL0 */
	{ 0x000300E9, 0x00000040 },
	{ 0x000200EA, 0x0000001F }, /* RX_HS_DATA_VALID_TIMER_VAL1 */
	{ 0x000300EA, 0x0000001F },
	{ 0x000000C1, 0x00000003 }, /* TX_RG_PLL_CP */
	{ 0x000100C1, 0x00000003 },
	{ 0x000000D2, 0x0000000F }, /* TX_RG_PLL_LPF_R */
	{ 0x000100D2, 0x0000000F },
};

static void ufs_hisi_mphy_cfg_attr(struct ufs_hisi_host *host,
				   const struct ufs_attr_cfg *cfg, int n)
{
	int i;

	for (i = 0; i < n; i++)
		ufs_hisi_unipro_write(host, cfg[i].addr, cfg[i].val);
}

static void ufs_hisi_cdr_reset(struct ufs_hisi_host *host)
{
	u32 val = 0;

	ufs_hisi_unipro_read(host, ATTR_MRX0(RX_AFE_CTRL_IV), &val);
	val |= CDR_RESET_EN;
	ufs_hisi_unipro_write(host, ATTR_MRX0(RX_AFE_CTRL_IV), val);
	ufs_hisi_unipro_write(host, ATTR_MRX1(RX_AFE_CTRL_IV), val);
}

static void ufs_hisi_ana_eq_slicer_en(struct ufs_hisi_host *host)
{
	u32 val = 0;

	ufs_hisi_unipro_read(host, ATTR_MTX0(AFE_CONFIG_VIII), &val);
	val |= BIT(0);
	ufs_hisi_unipro_write(host, ATTR_MTX0(AFE_CONFIG_VIII), val);
	ufs_hisi_unipro_write(host, ATTR_MTX1(AFE_CONFIG_VIII), val);
}

static void ufs_hisi_trailing_clocks_config(struct ufs_hisi_host *host)
{
	ufs_hisi_unipro_write(host, TX_TRAILING_CLOCKS_REG,
			      TX_TRAILING_CLK_NUMS);
}

static void ufs_hisi_tx_rx_r_calc(struct ufs_hisi_host *host)
{
	u32 val = 0;

	ufs_hisi_unipro_read(host, ATTR_MTX0(TX_DMY1), &val);
	val = val & MAX_TX_R;
	val = (val + TX_LEVEL) * R_MULTIPLIER;
	val = (val % R_DIVISOR) ? (val / R_DIVISOR + MIN_TX_R) :
				  (val / R_DIVISOR);
	val -= TX_LEVEL;
	if (val > MAX_TX_R)
		val = MAX_TX_R;
	ufs_hisi_unipro_write(host, ATTR_MTX0(TX_DMY1), val);
	ufs_hisi_unipro_write(host, ATTR_MTX1(TX_DMY1), val);
	ufs_hisi_unipro_write(host, DME_MPHYCFGUPDT, DME_MPHYCFGUPDT_EN);

	ufs_hisi_unipro_read(host, ATTR_MRX0(RX_R_CAL), &val);
	val = val & MAX_RX_R;
	val = (val + RX_LEVEL) * R_MULTIPLIER;
	val = (val % R_DIVISOR > HALF_R_DIVISOR) ?
		      (val / R_DIVISOR + MIN_RX_R) :
		      (val / R_DIVISOR);
	val -= RX_LEVEL;
	if (val > MAX_RX_R)
		val = MAX_RX_R;
	ufs_hisi_unipro_write(host, ATTR_MRX0(RX_R_CAL), val);
	ufs_hisi_unipro_write(host, ATTR_MRX1(RX_R_CAL), val);
}

static int ufs_hisi_mphy_init(struct ufs_hisi_host *host)
{
	if (!host->ufs_unipro_base)
		return 0;

	/* Save config time 62.5us */
	ufs_hisi_unipro_write(host, VS_DDBUG_SAVE_CONFIG_TIME, SAVECFG_250NS);
	/* pre-link MPHY attributes */
	ufs_hisi_mphy_cfg_attr(host, hufs_mphy_v300_pre_link_attr,
			       ARRAY_SIZE(hufs_mphy_v300_pre_link_attr));
	/* TX VCM VREF to 237.5mV */
	ufs_hisi_unipro_write(host, ATTR_MTX0(TX_AFE_CONFIG_III),
			      TX_VCM_VREF_237);
	ufs_hisi_unipro_write(host, ATTR_MTX1(TX_AFE_CONFIG_III),
			      TX_VCM_VREF_237);

	ufs_hisi_cdr_reset(host);
	ufs_hisi_ana_eq_slicer_en(host);
	ufs_hisi_trailing_clocks_config(host);
	ufs_hisi_tx_rx_r_calc(host);

	return 0;
}

/* build306: vendor-faithful Device-Present wait (Oracle round11).
 * Vendor hufs_dme_link_startup: wait_for_completion(63 jiffies) signaled by
 * the unipro link-startup-done interrupt, THEN check HCS.DP; on DP=0 it
 * falls back to wait_for_register(IS, UIC_LINK_STARTUP, 1ms, 50ms) and
 * retries the whole link startup 3x. Mainline's ~15ms DP poll was too
 * short. Our IRQ path isn't wired, so poll the same HW signals. */
static int ufs_hisi_wait_device_present(struct ufs_hba *hba,
					struct ufs_hisi_host *host)
{
	u32 is = 0, cs = 0, us = 0, clr, d071 = 0;
	int retry, i;

	for (retry = 3; retry; retry--) {
		for (i = 0; i < 2500; i++) {	/* ~500ms budget */
			is = ufshcd_readl(hba, REG_INTERRUPT_STATUS);
			if (is & UIC_LINK_STARTUP)
				break;
			usleep_range(100, 200);
		}
		ufshcd_writel(hba, 0x104, REG_INTERRUPT_STATUS);

		if (!ufs_hisi_unipro_read(host, HUFS_DME_UNIPRO_INTR_STATUS, &us) &&
		    us) {
			ufs_hisi_unipro_read(host, HUFS_DME_UNIPRO_INTR_CLEAR, &clr);
			ufs_hisi_unipro_write(host, HUFS_DME_UNIPRO_INTR_CLEAR,
					      clr | us);
		}
		ufs_hisi_unipro_read(host, DME_UNIPRO_STATE, &d071);

		for (i = 0; i < 500; i++) {	/* ~75ms */
			cs = ufshcd_readl(hba, REG_CONTROLLER_STATUS);
			if (cs & DEVICE_PRESENT) {
				dev_info(hba->dev,
					 "dme_link_startup: DP set (HCS=0x%x IS=0x%x retry=%d)\n",
					 cs, is, 3 - retry);
				return 0;
			}
			usleep_range(100, 200);
		}
		dev_info(hba->dev,
			 "dme_link_startup: DP=0 HCS=0x%x IS=0x%x 0xD052=0x%x, retries left %d\n",
			 cs, ufshcd_readl(hba, REG_INTERRUPT_STATUS), us,
			 retry - 1);
		ufs_hisi_unipro_write(host, DME_LINKSTARTUPREQ, 0x1);
	}
	return 0;	/* let core's DP check report -ENXIO with full logs */
}

static int ufs_hisi_dme_link_startup(struct ufs_hba *hba)
{
	struct ufs_hisi_host *host = ufshcd_get_variant(hba);
	unsigned long timeout = jiffies + msecs_to_jiffies(5000);
	u32 value = 0;
	int err;
	int poll_count = 0;

	/* HCI-DIAG: controller state after soc_init, before link startup.
	 * HCS=0x8 (DP only, ready bits 0) observed with UniPro writes working —
	 * distinguish UIC-not-ready (UCRDY=0) vs controller-not-enabled (HCE=0). */
	{
		u32 hcs, hce, is, ver, cap;
		hcs = ufshcd_readl(hba, REG_CONTROLLER_STATUS);
		hce = ufshcd_readl(hba, REG_CONTROLLER_ENABLE);
		is = ufshcd_readl(hba, REG_INTERRUPT_STATUS);
		ver = ufshcd_readl(hba, REG_UFS_VERSION);
		cap = ufshcd_readl(hba, REG_CONTROLLER_CAPABILITIES);
		dev_info(hba->dev, "HCI-DIAG: HCS=0x%x HCE=0x%x IS=0x%x VER=0x%x CAP=0x%x\n",
			 hcs, hce, is, ver, cap);
		dev_info(hba->dev, "HCI-DIAG: UCRDY=%d UTRLRDY=%d UTMRLRDY=%d DP=%d\n",
			 !!(hcs & BIT(2)), !!(hcs & BIT(0)), !!(hcs & BIT(1)), !!(hcs & BIT(7)));
		dev_info(hba->dev, "HCI-DIAG bits: b0=%d b1=%d b2=%d b3=%d b4=%d b5=%d b6=%d b7=%d b8=%d b9=%d b10=%d\n",
			 !!(hcs & BIT(0)), !!(hcs & BIT(1)), !!(hcs & BIT(2)),
			 !!(hcs & BIT(3)), !!(hcs & BIT(4)), !!(hcs & BIT(5)),
			 !!(hcs & BIT(6)), !!(hcs & BIT(7)), !!(hcs & BIT(8)),
			 !!(hcs & BIT(9)), !!(hcs & BIT(10)));
	}

	if (!host->ufs_unipro_base)
		return -ENODEV;

	/* vendor hufs: read 0xD053 pre-check before LINKSTARTUPREQ */
	err = ufs_hisi_unipro_read(host, DME_UNIPRO_STATE, &value);
	dev_info(hba->dev, "dme_link_startup: pre-check 0xD053=0x%x (err=%d)\n",
		 value, err);

	/* build320 [DEC hufs_link_startup_notify 0x15b4f90]: vendor reads
	 * attr 0xD030 (not 0xD053!) as link state — w1=0xD030<<16 passed to
	 * the attr-read fn at 0xa606f8. hufs_dme_link_startup entry's
	 * (val&0x3F80)==0x80 check operates on this 0xD030 value. */
	{
		u32 d030;
		err = ufs_hisi_unipro_read(host, 0xD030, &d030);
		dev_info(hba->dev, "dme_link_startup: 0xD030=0x%x (err=%d, "
			 "linkup=(val&0x3F80)==0x80? %s)\n",
			 d030, err, ((d030 & 0x3F80) == 0x80) ? "YES" : "no");
	}

	/* [RT debug] UniPro OPC state + link startup ack check — if OPC
	 * stuck at 0x9 (busy), writes are dropped (VS_mphy_disable 0x0). */
	{
		u32 opc, d008, d051, wtest, h130;

		opc = readl(host->ufs_unipro_base +
			    (DME_LOCAL_OPC_STATE << HUFS_UNIPRO_BIT_SHIFT));
		d008 = readl(host->ufs_unipro_base +
			     (DME_LINKSTARTUPREQ << HUFS_UNIPRO_BIT_SHIFT));
		d051 = readl(host->ufs_unipro_base +
			     (HUFS_DME_UNIPRO_INTR_CLEAR << HUFS_UNIPRO_BIT_SHIFT));
		h130 = ufshcd_readl(hba, 0x130);
		dev_info(hba->dev, "UniPro diag: OPC(0xD066)=0x%x LINKSTARTUPREQ(0xD008)=0x%x INTR(0xD051)=0x%x HCI+0x130=0x%x\n",
			 opc, d008, d051, h130);
		/* write-readback probe: does a UniPro attr write stick at all? */
		writel(0x1, host->ufs_unipro_base + (0xDF << HUFS_UNIPRO_BIT_SHIFT));
		wtest = readl(host->ufs_unipro_base +
			      (0xDF << HUFS_UNIPRO_BIT_SHIFT));
		dev_info(hba->dev, "UniPro write probe 0xDF: readback=0x%x (1=write sticks)\n",
			 wtest);
		/* DME-region probe: 0xD053 (state) readable; can we write
		 * a scratch DME attr and read it back? */
		writel(0x5a5a, host->ufs_unipro_base +
		       (0xD0FF << HUFS_UNIPRO_BIT_SHIFT));
		wtest = readl(host->ufs_unipro_base +
			      (0xD0FF << HUFS_UNIPRO_BIT_SHIFT));
		dev_info(hba->dev, "UniPro write probe 0xD0FF: readback=0x%x (5a5a=writable)\n",
			 wtest);
		/* HCI-base probe: is the DME attr at HCI+attr<<2 instead?
		 * (probe skipped — HCI high region access is unsafe) */
		/* reg[3]/reg[4] probe: DME attrs may live in the unused
		 * register regions (0xfa58a000 / 0xfb8c3000). */
		{
			void __iomem *r3 = ioremap(0xfa58a000, 0x1000);
			void __iomem *r4 = ioremap(0xfb8c3000, 0x1000);

			if (r3) {
				int ri;

				for (ri = 0; ri < 16; ri++)
					dev_info(hba->dev, "reg3 +0x%03x = 0x%08x\n",
						 ri * 4, readl(r3 + ri * 4));
				writel(0x5a5c, r3 + (0xD0FF << 2));
				wtest = readl(r3 + (0xD0FF << 2));
				dev_info(hba->dev, "reg3 probe 0xD0FF: readback=0x%x\n", wtest);
				writel(0x5a5c, r3 + (0xD008 << 2));
				dev_info(hba->dev, "reg3 0xD008 after write: readback=0x%x\n",
					 readl(r3 + (0xD008 << 2)));
				iounmap(r3);
			}
			if (r4) {
				writel(0x5a5d, r4 + (0xD0FF << 2));
				wtest = readl(r4 + (0xD0FF << 2));
				dev_info(hba->dev, "reg4 probe 0xD0FF: readback=0x%x\n", wtest);
				iounmap(r4);
			}
		}
	}

	/* clear pending UniPro link-startup interrupt (vendor acks
	 * 0xD051/0xD052 before/when the completion fires) */
	ufs_hisi_unipro_write(host, HUFS_DME_UNIPRO_INTR_CLEAR, 0x1);
	ufs_hisi_unipro_write(host, HUFS_DME_UNIPRO_INTR_CLEAR, 0x2);
	ufs_hisi_unipro_write(host, HUFS_DME_UNIPRO_INTR_CLEAR, 0x4);

	/* [RT] engine ready (UCRDY=1) — try the STANDARD UIC command path
	 * for link startup (previously timed out with UCRDY=0). If the
	 * standard HCI UIC command engine works now, DME writes should
	 * succeed where direct UniPro writes had no effect. */
	{
		struct uic_command uic_cmd = {
			.command = UIC_CMD_DME_LINK_STARTUP,
		};
		int uic_ret;

		uic_ret = ufshcd_send_uic_cmd(hba, &uic_cmd);
		dev_info(hba->dev, "standard UIC link-startup: ret=%d\n", uic_ret);
		if (!uic_ret)
			value = 0;
	}

	/* [DEC 0xaedaa0] vendor __ufshcd_send_uic_cmd uses HUAWEI UIC
	 * command offsets: HCI+0x90=cmd, +0x94/0x98/0x9c=args (standard
	 * UFS is 0x80/0x84/0x88/0x8c — mainline used those and timed out).
	 * Issue DME_LINK_STARTUP (0x16) via the Huawei layout. */
	{
		int i;

		ufshcd_writel(hba, 0x0, 0x94);	/* arg1 */
		ufshcd_writel(hba, 0x0, 0x98);	/* arg2 */
		ufshcd_writel(hba, 0x0, 0x9c);	/* arg3 */
		ufshcd_writel(hba, UIC_CMD_DME_LINK_STARTUP, 0x90); /* cmd */
		dmb(oshst);
		for (i = 0; i < 1000; i++) {
			if (ufshcd_readl(hba, 0x90) == 0)
				break;
			udelay(10);
		}
		dev_info(hba->dev, "hufs UIC DME_LINK_STARTUP: cmd@0x90=0x%x (after %d polls) IS=0x%x ISR_EN=0x%x\n",
			 ufshcd_readl(hba, 0x90), i,
			 ufshcd_readl(hba, 0x20), ufshcd_readl(hba, 0x24));
		dev_info(hba->dev, "UIC err: PHY=0x%x DL=0x%x NL=0x%x TL=0x%x DME=0x%x\n",
			 ufshcd_readl(hba, 0x38), ufshcd_readl(hba, 0x3c),
			 ufshcd_readl(hba, 0x40), ufshcd_readl(hba, 0x44),
			 ufshcd_readl(hba, 0x48));
		/* poll 0xD053 after UIC cmd — does the Huawei link state move? */
		for (i = 0; i < 500; i++) {
			value = 0;
			ufs_hisi_unipro_read(host, DME_UNIPRO_STATE, &value);
			if ((value & 0x3F80) == 0x80)
				break;
			usleep_range(1000, 2000);
		}
		dev_info(hba->dev, "post-UIC 0xD053=0x%x (after %d x 1ms)\n",
			 value, i);
	}

	/* vendor hufs: write DME_LINKSTARTUPREQ directly to UniPro block.
	 * [RT] engine-ready (UCRDY=1) but 0xD053=0x102 (link not up);
	 * try edge-trigger: clear then set LINKSTARTUPREQ. */
	ufs_hisi_unipro_write(host, DME_LINKSTARTUPREQ, 0x0);
	usleep_range(100, 200);
	ufs_hisi_unipro_write(host, DME_LINKSTARTUPREQ, 0x1);
	/* [DEC 0x169ca08] HUAWEI MPHY/DME attr write mechanism:
	 * HCI+0x20=0x400, +0x94=attr, +0x9c=val, +0x90=0x2, poll +0x20
	 * bit10. Direct UniPro (attr<<2) writes are ignored by the
	 * hardware. Issue DME_LINK_STARTUP (0xD008) this way. */
	{
		int i;

		ufshcd_writel(hba, 0x400, 0x20);
		ufshcd_writel(hba, DME_LINKSTARTUPREQ, 0x94);
		ufshcd_writel(hba, 0x1, 0x9c);
		ufshcd_writel(hba, 0x2, 0x90);
		dmb(oshst);
		for (i = 0; i < 1000; i++) {
			if (ufshcd_readl(hba, 0x20) & BIT(10))
				break;
			udelay(10);
		}
		dev_info(hba->dev, "hufs attr-write DME_LINK_STARTUP: HCI+0x20=0x%x (after %d polls)\n",
			 ufshcd_readl(hba, 0x20), i);
	}
	/* [RT] if vendor mmio_base is HCI (0xfa500000), DME attrs live
	 * there too — probe 0xD008 at HCI+attr<<2 as well. */
	{
		u32 d;

		ufshcd_writel(hba, 0x1, DME_LINKSTARTUPREQ << HUFS_UNIPRO_BIT_SHIFT);
		usleep_range(100, 200);
		d = ufshcd_readl(hba, DME_LINKSTARTUPREQ << HUFS_UNIPRO_BIT_SHIFT);
		dev_info(hba->dev, "HCI-base 0xD008 write: readback=0x%x\n", d);
	}

	/* Poll DME_UNIPRO_STATE (0xD053) until LINK_UP.
	 * Vendor hufs_dme_link_startup checks (val & 0x3F80) == 0x80:
	 * bit 7 = LINK_UP, bits 8-13 clear = no error.
	 * The vendor uses interrupt + completion (63 jiffies); we poll
	 * because the interrupt path isn't wired up yet.
	 */
	do {
		u32 intr;

		err = ufs_hisi_unipro_read(host, DME_UNIPRO_STATE, &value);
		if (err) {
			dev_err(hba->dev, "dme_link_startup: read 0xD053 err=%d\n",
				err);
			return err;
		}
		/* [RT] vendor is interrupt-driven (wait_for_completion 63j);
		 * poll path must consume the link-startup-done interrupt
		 * (0xD051 clear / 0xD052 status) or the state machine
		 * stalls at 0x102. Ack any pending bit every poll. */
		intr = readl(host->ufs_unipro_base +
			     (HUFS_DME_UNIPRO_INTR_STATUS << HUFS_UNIPRO_BIT_SHIFT));
		if (intr) {
			writel(intr, host->ufs_unipro_base +
			       (HUFS_DME_UNIPRO_INTR_CLEAR << HUFS_UNIPRO_BIT_SHIFT));
			if (poll_count < 3)
				dev_info(hba->dev, "unipro intr ack: 0x%x (0xD053=0x%x)\n",
					 intr, value);
		}
		if ((value & 0x3F80) == 0x80) {
			dev_info(hba->dev,
				 "dme_link_startup: LINK_UP after %d polls, 0xD053=0x%x\n",
				 poll_count, value);
			/* build306: vendor waits completion (63 jiffies) BEFORE
			 * checking HCS.DP; mainline polled DP ~15ms = too early.
			 * Oracle round11: vendor waits IS.UIC_LINK_STARTUP event,
			 * acks unipro intr 0xD051/0xD052, then DP, 3 retries. */
			return ufs_hisi_wait_device_present(hba, host);
		}
		poll_count++;
		if (poll_count <= 5 || !(poll_count % 100))
			dev_dbg(hba->dev,
				"dme_link_startup: poll #%d 0xD053=0x%x\n",
				poll_count, value);
		usleep_range(100, 200);
	} while (time_before(jiffies, timeout));

	dev_err(hba->dev, "%s: link startup timeout after %d polls, unipro_state=0x%x\n",
		__func__, poll_count, value);
	return -ETIMEDOUT;
}

static int ufs_hisi_link_startup_notify(struct ufs_hba *hba,
					  enum ufs_notify_change_status status)
{
	int err = 0;

	switch (status) {
	case PRE_CHANGE:
		err = ufs_hisi_link_startup_pre_change(hba);
		break;
	case POST_CHANGE:
		err = ufs_hisi_link_startup_post_change(hba);
		break;
	default:
		break;
	}

	return err;
}

static void ufs_hisi_set_dev_cap(struct ufs_host_params *host_params)
{
	ufshcd_init_host_params(host_params);
}

static int ufs_hisi_negotiate_pwr_mode(struct ufs_hba *hba,
				       const struct ufs_pa_layer_attr *dev_max_params,
				       struct ufs_pa_layer_attr *dev_req_params)
{
	struct ufs_host_params host_params;

	ufs_hisi_set_dev_cap(&host_params);

	return ufshcd_negotiate_pwr_params(&host_params, dev_max_params, dev_req_params);
}

static void ufs_hisi_pwr_change_pre_change(struct ufs_hba *hba)
{
	struct ufs_hisi_host *host = ufshcd_get_variant(hba);

	if (host->caps & UFS_HISI_CAP_PHY10nm) {
		/*
		 * Boston platform need to set SaveConfigTime to 0x13,
		 * and change sync length to maximum value
		 */
		/* VS_DebugSaveConfigTime */
		ufs_hisi_dme_set(host, UIC_ARG_MIB((u32)0xD0A0), 0x13);
		/* g1 sync length */
		ufs_hisi_dme_set(host, UIC_ARG_MIB((u32)0x1552), 0x4f);
		/* g2 sync length */
		ufs_hisi_dme_set(host, UIC_ARG_MIB((u32)0x1554), 0x4f);
		/* g3 sync length */
		ufs_hisi_dme_set(host, UIC_ARG_MIB((u32)0x1556), 0x4f);
		/* PA_Hibern8Time */
		ufs_hisi_dme_set(host, UIC_ARG_MIB((u32)0x15a7), 0xA);
		/* PA_Tactivate */
		ufs_hisi_dme_set(host, UIC_ARG_MIB((u32)0x15a8), 0xA);
		ufs_hisi_dme_set(host, UIC_ARG_MIB_SEL(0xd085, 0x0), 0x01);
	}

	if (hba->dev_quirks & UFS_DEVICE_QUIRK_HOST_VS_DEBUGSAVECONFIGTIME) {
		pr_info("ufs flash device must set VS_DebugSaveConfigTime 0x10\n");
		/* VS_DebugSaveConfigTime */
		ufs_hisi_dme_set(host, UIC_ARG_MIB(0xD0A0), 0x10);
		/* sync length */
		ufs_hisi_dme_set(host, UIC_ARG_MIB(0x1556), 0x48);
	}

	/* update */
	ufs_hisi_dme_set(host, UIC_ARG_MIB(0x15A8), 0x1);
	/* PA_TxSkip */
	ufs_hisi_dme_set(host, UIC_ARG_MIB(0x155c), 0x0);
	/*PA_PWRModeUserData0 = 8191, default is 0*/
	ufs_hisi_dme_set(host, UIC_ARG_MIB(0x15b0), SZ_8K - 1);
	/*PA_PWRModeUserData1 = 65535, default is 0*/
	ufs_hisi_dme_set(host, UIC_ARG_MIB(0x15b1), SZ_64K - 1);
	/*PA_PWRModeUserData2 = 32767, default is 0*/
	ufs_hisi_dme_set(host, UIC_ARG_MIB(0x15b2), SZ_32K - 1);
	/*DME_FC0ProtectionTimeOutVal = 8191, default is 0*/
	ufs_hisi_dme_set(host, UIC_ARG_MIB(0xd041), SZ_8K - 1);
	/*DME_TC0ReplayTimeOutVal = 65535, default is 0*/
	ufs_hisi_dme_set(host, UIC_ARG_MIB(0xd042), SZ_64K - 1);
	/*DME_AFC0ReqTimeOutVal = 32767, default is 0*/
	ufs_hisi_dme_set(host, UIC_ARG_MIB(0xd043), SZ_32K - 1);
	/*PA_PWRModeUserData3 = 8191, default is 0*/
	ufs_hisi_dme_set(host, UIC_ARG_MIB(0x15b3), SZ_8K - 1);
	/*PA_PWRModeUserData4 = 65535, default is 0*/
	ufs_hisi_dme_set(host, UIC_ARG_MIB(0x15b4), SZ_64K - 1);
	/*PA_PWRModeUserData5 = 32767, default is 0*/
	ufs_hisi_dme_set(host, UIC_ARG_MIB(0x15b5), SZ_32K - 1);
	/*DME_FC1ProtectionTimeOutVal = 8191, default is 0*/
	ufs_hisi_dme_set(host, UIC_ARG_MIB(0xd044), SZ_8K - 1);
	/*DME_TC1ReplayTimeOutVal = 65535, default is 0*/
	ufs_hisi_dme_set(host, UIC_ARG_MIB(0xd045), SZ_64K - 1);
	/*DME_AFC1ReqTimeOutVal = 32767, default is 0*/
	ufs_hisi_dme_set(host, UIC_ARG_MIB(0xd046), SZ_32K - 1);
}

static int ufs_hisi_pwr_change_notify(struct ufs_hba *hba,
				enum ufs_notify_change_status status,
				struct ufs_pa_layer_attr *dev_req_params)
{
	int ret = 0;

	if (!dev_req_params) {
		dev_err(hba->dev,
			    "%s: incoming dev_req_params is NULL\n", __func__);
		ret = -EINVAL;
		goto out;
	}

	switch (status) {
	case PRE_CHANGE:
		ufs_hisi_pwr_change_pre_change(hba);
		break;
	case POST_CHANGE:
		break;
	default:
		ret = -EINVAL;
		break;
	}
out:
	return ret;
}

static int ufs_hisi_suspend_prepare(struct device *dev)
{
	/* RPM and SPM are different. Refer ufs_hisi_suspend() */
	return __ufshcd_suspend_prepare(dev, false);
}

static int ufs_hisi_suspend(struct ufs_hba *hba, enum ufs_pm_op pm_op,
	enum ufs_notify_change_status status)
{
	struct ufs_hisi_host *host = ufshcd_get_variant(hba);

	if (status == PRE_CHANGE)
		return 0;

	if (pm_op == UFS_RUNTIME_PM)
		return 0;

	if (host->in_suspend) {
		WARN_ON(1);
		return 0;
	}

	ufs_sys_ctrl_clr_bits(host, BIT_SYSCTRL_REF_CLOCK_EN, PHY_CLK_CTRL);
	udelay(10);
	/* set ref_dig_clk override of PHY PCS to 0 */
	ufs_sys_ctrl_writel(host, 0x00100000, UFS_DEVICE_RESET_CTRL);

	host->in_suspend = true;

	return 0;
}

static int ufs_hisi_resume(struct ufs_hba *hba, enum ufs_pm_op pm_op)
{
	struct ufs_hisi_host *host = ufshcd_get_variant(hba);

	if (!host->in_suspend)
		return 0;

	/* set ref_dig_clk override of PHY PCS to 1 */
	ufs_sys_ctrl_writel(host, 0x00100010, UFS_DEVICE_RESET_CTRL);
	udelay(10);
	ufs_sys_ctrl_set_bits(host, BIT_SYSCTRL_REF_CLOCK_EN, PHY_CLK_CTRL);

	host->in_suspend = false;
	return 0;
}

static int ufs_hisi_get_resource(struct ufs_hisi_host *host)
{
	struct device *dev = host->hba->dev;
	struct platform_device *pdev = to_platform_device(dev);
	struct device_node *np;

	/* get resource of ufs sys ctrl */
	host->ufs_sys_ctrl = devm_platform_ioremap_resource(pdev, 1);

	/* vendor hufs: map actrl for MPHY ISO release + memory ctrl.
	 * If actrl is locked (SError), skip — MPHY ISO release is best-effort.
	 */
	np = of_find_compatible_node(NULL, NULL, "hisilicon,actrl");
	if (np) {
		host->actrl = of_iomap(np, 0);
		of_node_put(np);
		if (!host->actrl)
			dev_warn(dev, "actrl ioremap failed\n");
	}

	/* vendor hufs: map sysctrl for UFS subsystem clock/reset control.
	 * Same 4KB page as actrl — both must be accessible.
	 */
	np = of_find_compatible_node(NULL, NULL, "hisilicon,sysctrl");
	if (np) {
		host->sysctrl = of_iomap(np, 0);
		of_node_put(np);
		if (!host->sysctrl)
			dev_warn(dev, "sysctrl ioremap failed\n");
	}

	/* vendor hufs: map ufs_unipro_base for UniPro/UIC commands.
	 * UIC commands must go to unipro register block (0xfa400000),
	 * not the UFS host controller block (0xfa500000).
	 */
	host->ufs_unipro_base = devm_platform_ioremap_resource(pdev, 2);
	if (IS_ERR(host->ufs_unipro_base))
		host->ufs_unipro_base = NULL;

	return PTR_ERR_OR_ZERO(host->ufs_sys_ctrl);
}

static void ufs_hisi_set_pm_lvl(struct ufs_hba *hba)
{
	hba->rpm_lvl = UFS_PM_LVL_1;
	hba->spm_lvl = UFS_PM_LVL_3;
}

/**
 * ufs_hisi_init_common
 * @hba: host controller instance
 */
static int ufs_hisi_init_common(struct ufs_hba *hba)
{
	int err = 0;
	struct device *dev = hba->dev;
	struct ufs_hisi_host *host;

	ufs_crg_init_once();

	host = devm_kzalloc(dev, sizeof(*host), GFP_KERNEL);
	if (!host)
		return -ENOMEM;

	host->hba = hba;
	ufshcd_set_variant(hba, host);

	host->rst = devm_reset_control_get_optional(dev, "rst");
	if (IS_ERR(host->rst)) {
		dev_err(dev, "%s: failed to get reset control\n", __func__);
		err = PTR_ERR(host->rst);
		goto error;
	}

	ufs_hisi_set_pm_lvl(hba);

	err = ufs_hisi_get_resource(host);
	if (err)
		goto error;

	return 0;

error:
	ufshcd_set_variant(hba, NULL);
	return err;
}

static int ufs_hi3660_init(struct ufs_hba *hba)
{
	int ret = 0;
	struct device *dev = hba->dev;

	ret = ufs_hisi_init_common(hba);
	if (ret) {
		dev_err(dev, "%s: ufs common init fail\n", __func__);
		return ret;
	}

	ufs_hisi_clk_init(hba);

	ufs_hisi_soc_init(hba);

	return 0;
}

static int ufs_hi3670_init(struct ufs_hba *hba)
{
	int ret = 0;
	struct device *dev = hba->dev;
	struct ufs_hisi_host *host;

	ret = ufs_hisi_init_common(hba);
	if (ret) {
		dev_err(dev, "%s: ufs common init fail\n", __func__);
		return ret;
	}

	ufs_hisi_clk_init(hba);

	ufs_hisi_soc_init(hba);

	/* Add cap for 10nm PHY variant on HI3670 SoC */
	host = ufshcd_get_variant(hba);
	host->caps |= UFS_HISI_CAP_PHY10nm;

	return 0;
}

static int ufs_hufs_init(struct ufs_hba *hba)
{
	struct device *dev = hba->dev;
	int ret;

	/* [RT build315x] soc_init fully enables engine (HCS 0x10f, HCE=1,
	 * base programmed). Framework stop→start HCE resets it (HCS 0x8).
	 * Skip ufshcd_hba_execute_hce entirely. */
	hba->quirks |= UFSHCI_QUIRK_SKIP_HCE_START;

	ret = ufs_hisi_init_common(hba);
	if (ret) {
		dev_err(dev, "%s: ufs common init fail\n", __func__);
		return ret;
	}

	ufs_hisi_clk_init(hba);
	ufs_hisi_soc_init(hba);

	return 0;
}

static const struct ufs_hba_variant_ops ufs_hba_hi3660_vops = {
	.name = "hi3660",
	.init = ufs_hi3660_init,
	.link_startup_notify = ufs_hisi_link_startup_notify,
	.negotiate_pwr_mode = ufs_hisi_negotiate_pwr_mode,
	.pwr_change_notify = ufs_hisi_pwr_change_notify,
	.suspend = ufs_hisi_suspend,
	.resume = ufs_hisi_resume,
};

static const struct ufs_hba_variant_ops ufs_hba_hi3670_vops = {
	.name = "hi3670",
	.init = ufs_hi3670_init,
	.link_startup_notify = ufs_hisi_link_startup_notify,
	.negotiate_pwr_mode = ufs_hisi_negotiate_pwr_mode,
	.pwr_change_notify = ufs_hisi_pwr_change_notify,
	.suspend = ufs_hisi_suspend,
	.resume = ufs_hisi_resume,
};

static const struct ufs_hba_variant_ops ufs_hba_hufs_vops = {
	.name = "hufs",
	.init = ufs_hufs_init,
	.link_startup_notify = ufs_hisi_link_startup_notify,
	.dme_link_startup = ufs_hisi_dme_link_startup,
	.hce_enable_notify = ufs_hisi_hce_enable_notify,
	.pwr_change_notify = ufs_hisi_pwr_change_notify,
	.suspend = ufs_hisi_suspend,
	.resume = ufs_hisi_resume,
};

static const struct of_device_id ufs_hisi_of_match[] = {
	{ .compatible = "hisilicon,hi3660-ufs", .data = &ufs_hba_hi3660_vops },
	{ .compatible = "hisilicon,hi3670-ufs", .data = &ufs_hba_hi3670_vops },
	{ .compatible = "hisilicon,hufs", .data = &ufs_hba_hufs_vops },
	{},
};

MODULE_DEVICE_TABLE(of, ufs_hisi_of_match);

static int ufs_hisi_probe(struct platform_device *pdev)
{
	const struct of_device_id *of_id;

	of_id = of_match_node(ufs_hisi_of_match, pdev->dev.of_node);

	return ufshcd_pltfrm_init(pdev, of_id->data);
}

static void ufs_hisi_remove(struct platform_device *pdev)
{
	ufshcd_pltfrm_remove(pdev);
}

static const struct dev_pm_ops ufs_hisi_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(ufshcd_system_suspend, ufshcd_system_resume)
	SET_RUNTIME_PM_OPS(ufshcd_runtime_suspend, ufshcd_runtime_resume, NULL)
	.prepare	 = ufs_hisi_suspend_prepare,
	.complete	 = ufshcd_resume_complete,
};

static struct platform_driver ufs_hisi_pltform = {
	.probe	= ufs_hisi_probe,
	.remove = ufs_hisi_remove,
	.driver	= {
		.name	= "ufshcd-hisi",
		.pm	= &ufs_hisi_pm_ops,
		.of_match_table = ufs_hisi_of_match,
	},
};
module_platform_driver(ufs_hisi_pltform);

MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:ufshcd-hisi");
MODULE_DESCRIPTION("HiSilicon Hixxxx UFS Driver");
