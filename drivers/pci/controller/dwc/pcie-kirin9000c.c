// SPDX-License-Identifier: GPL-2.0
/*
 * PCIe host controller driver for HiSilicon Kirin 9000C (DWC-based)
 *
 * Based on pcie-kirin.c (Kirin 960) PHY init pattern.
 */

#include <linux/clk.h>
#include <linux/gpio/consumer.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/pci.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/arm-smccc.h>
#include <linux/sched/clock.h>
#include <linux/io.h>

#include "pcie-designware.h"
#include "../../pci.h"			/* PCIE_TLP_TYPE_MEM_RDWR */

#define KIRIN9000C_NUM_CLKS	7

/* APB control registers */
#define PCIE_APB_CTRL0			0x000
#define PCIE_APB_CTRL1			0x004
#define PCIE_APB_DBI_ENABLE		BIT(21)

/* LTSSM enable (in APB register space) */
#define PCIE_APP_LTSSM_ENABLE		0x01c
#define PCIE_LTSSM_ENABLE_BIT		BIT(11)

/* PHY registers (offset from phy_base = "phy" reg 0xee0a0000) */
#define PCIE_APB_PHY_CTRL0		0x000
#define PCIE_APB_PHY_CTRL1		0x004
#define PCIE_APB_PHY_STATUS0		0x400

#define PHY_REF_PAD_BIT			BIT(8)
#define PHY_PWR_DOWN_BIT		BIT(22)
#define PHY_RST_ACK_BIT			BIT(16)
#define PIPE_CLK_STABLE			BIT(19)

/* PCIe Capability registers (DBI space) */
#define PCIE_LINK_CTRL			0x80
#define PCIE_L1SS_CTRL1			0x158
#define PCIE_L1SS_CTRL2			0x15c
#define PCIE_LINK_CTRL_ASPM_L0S		BIT(0)
#define PCIE_LINK_CTRL_ASPM_L1		BIT(1)

struct kirin9000c_pcie_phy {
	void __iomem	*base;		/* PHY control regs (0xee0a0000) */
	struct clk	*clk_mcu_19p2;
	struct clk	*clk_mcu;
	struct clk	*clk_mcu_bus;
	struct clk	*clk_mcu_32k;
};

struct kirin9000c_pcie {
	struct dw_pcie			pci;
	void __iomem			*apb_base;
	void __iomem			*phy_base;
	void __iomem			*sctrl_base;
	void __iomem			*pmctrl_base;
	void __iomem			*crg_base;	/* hsdt0 0xEE262000 */
	void __iomem			*pll_base;	/* fnpll 0xEE263000 */
	struct clk_bulk_data		clks[KIRIN9000C_NUM_CLKS];
	struct reset_control		*reset;
	struct gpio_desc		*reset_gpio;
	struct kirin9000c_pcie_phy	*phy;
	struct delayed_work		rescan_work;
	bool				dbi_sb_read;
	u32				rc_id;

	/* [build392] per-RC parameters (9000S pcie-jun.c rc_id branches).
	 * rc0 values = the proven PCIe0 constants (unchanged behavior);
	 * rc1 values from the vendor source table. Gates are shared
	 * (vendor STAT 0x2fc6/0x0d3e already opens both RCs' gates). */
	u32				rst_mask;	/* reset_ctrl crg+0x64/0x60 */
	u32				asyncbrg_bit;	/* reset_asyncbrg */
	u32				por_n_bit;	/* ctrl_por_n_rst */
	u32				noc_mask;	/* noc_power_jun doorbell */
	u32				noc_val;	/* noc_power_jun poll bit */
	u32				pciectrl_off;	/* 0x300 rc0 / 0x304 rc1 */
	u32				refgate_reg;	/* refclk gates: 0x14 rc0 / 0x04 rc1 */
	u32				phyref_bit;	/* 0x40 rc0 / 0x10 rc1 */
	u32				iogate_bit;	/* 0x80 rc0 / 0x20 rc1 */
	u32				hpdeb_reg;	/* hp+debounce: 0x10 rc0 / 0x00 rc1 */
	u32				hpdeb_val;	/* 0x6 rc0 / 0xC0 rc1 */
	resource_size_t			tbu_phys;	/* 0xEE080000 rc0 / 0xEE180000 rc1 */
	u32				pll_state_off;	/* 0x204 rc0 / 0x208 rc1 */
	bool				splt_set;	/* DBI_EP_SPLT: rc0 clr / rc1 set */
	/* [build392] per-RC ATU windows (DTS reg/ranges + vendor ATU dump):
	 * config region1 TGT 0x01000000 is shared; MEM region0 TGT = base. */
	u32				cfg_atu_base, cfg_atu_limit;
	u32				mem_atu_base, mem_atu_limit, mem_atu_tgt;
	u32				type1_mem;	/* DBI+0x20 bridge mem window */
};

/*
 * [9000S src pcie-kport.c:647-678] DBI sideband access: reads need
 * pcie_sideband_dbi_r_mode (apb CTRL1+0x04 |= bit21), writes need
 * pcie_sideband_dbi_w_mode (apb CTRL0+0x00 |= bit21). Old mainline
 * always toggled CTRL0 only and left both set at phy_init tail —
 * CTRL1 was never touched (reads went through a closed sideband).
 */
static void kirin9000c_dbi_enable(struct kirin9000c_pcie *kpcie, bool on)
{
	u32 off = PCIE_APB_CTRL0;
	u32 val;

	if (kpcie->dbi_sb_read)
		off = PCIE_APB_CTRL1;
	val = readl(kpcie->apb_base + off);

	if (on)
		val |= PCIE_APB_DBI_ENABLE;
	else
		val &= ~PCIE_APB_DBI_ENABLE;

	writel(val, kpcie->apb_base + off);
}

static u32 kirin9000c_read_dbi(struct dw_pcie *pci, void __iomem *base,
			       u32 reg, size_t size)
{
	struct kirin9000c_pcie *kpcie =
		container_of(pci, struct kirin9000c_pcie, pci);
	u32 val;

	/* [9000S src pcie-kport.c:950-965] sideband gates EVERY DBI/ATU
	 * access (base-independent). build337 restricted it to dbi_base —
	 * 0x300000 (iATU) reads/writes ran with sideband closed -> all-FF. */
	kpcie->dbi_sb_read = true;
	kirin9000c_dbi_enable(kpcie, true);
	dw_pcie_read(base + reg, size, &val);
	kirin9000c_dbi_enable(kpcie, false);
	kpcie->dbi_sb_read = false;

	return val;
}

static void kirin9000c_write_dbi(struct dw_pcie *pci, void __iomem *base,
				 u32 reg, size_t size, u32 val)
{
	struct kirin9000c_pcie *kpcie =
		container_of(pci, struct kirin9000c_pcie, pci);

	kpcie->dbi_sb_read = false;
	kirin9000c_dbi_enable(kpcie, true);
	dw_pcie_write(base + reg, size, val);
	kirin9000c_dbi_enable(kpcie, false);
}

/*
 * [9000S src pcie-jun.c / pcie-kport.c / pcie-kport-common.c]
 * Vendor turn_on helper functions — ported to mainline with 9000C
 * register values (verified against 9000C vendor disasm + runtime dumps).
 * These implement the official pcie_turn_on sequence order instead of
 * the ad-hoc pokes of older builds.
 */

/* Official pcie_apb_ctrl_readl/writel: apb_base + reg (0xEE0A3000) */
static u32 kirin9000c_apb_ctrl_readl(struct kirin9000c_pcie *kpcie, u32 reg)
{
	return readl(kpcie->apb_base + reg);
}
static void kirin9000c_apb_ctrl_writel(struct kirin9000c_pcie *kpcie,
				       u32 val, u32 reg)
{
	writel(val, kpcie->apb_base + reg);
}

/* Official pcie_apb_phy_readl/writel: phy_base + apb_phy_offset(0x2000) + reg */
static u32 kirin9000c_apb_phy_readl(struct kirin9000c_pcie *kpcie, u32 reg)
{
	return readl(kpcie->phy_base + 0x2000 + reg);
}
static void kirin9000c_apb_phy_writel(struct kirin9000c_pcie *kpcie,
				      u32 val, u32 reg)
{
	writel(val, kpcie->phy_base + 0x2000 + reg);
}

/* Official hsdt_crg_reg_write: crg_base (0xEE262000) + reg */
static void kirin9000c_hsdt_crg_write(struct kirin9000c_pcie *kpcie,
				      u32 val, u32 reg)
{
	writel(val, kpcie->crg_base + reg);
}

/*
 * Official pcie_reset_ctrl (pcie-kport.c): assert_info = <0x60 0x300>
 * (9000C DTS). RST_DISABLE writes assert_info[1] to crg+assert_info[0]+4
 * (HSDTCRG_PERRSTDIS0 = 0x64). Mainline 0x02e003fe releases ALL vendor
 * resets (superset incl. POR_N bit7 + asyncbrg bit4 + tcu bit3 + tbu bit5).
 */
static void kirin9000c_reset_ctrl(struct kirin9000c_pcie *kpcie, bool disable)
{
	if (disable)
		kirin9000c_hsdt_crg_write(kpcie, kpcie->rst_mask, 0x64);
	else
		kirin9000c_hsdt_crg_write(kpcie, kpcie->rst_mask, 0x60);
}

/*
 * Official pcie_reset_asyncbrg (pcie-jun.c): HSDTCRG_PERRSTDIS0 (+0x64)
 * PCIE_RST_PCIE0_ASYNCBRG (bit4) deassert. Included in 0x02e003fe.
 */
static void kirin9000c_reset_asyncbrg(struct kirin9000c_pcie *kpcie, bool disable)
{
	if (disable)
		kirin9000c_hsdt_crg_write(kpcie, kpcie->asyncbrg_bit, 0x64);
	else
		kirin9000c_hsdt_crg_write(kpcie, kpcie->asyncbrg_bit, 0x60);
}

/*
 * Official pcie_config_axi_timeout (pcie-kport-common.c): apb CTRL25
 * (+0x64) &= ~0x7E | 0x6C (48ms timeout). Verified 9000C disasm.
 */
static void kirin9000c_config_axi_timeout(struct kirin9000c_pcie *kpcie)
{
	u32 val = kirin9000c_apb_ctrl_readl(kpcie, 0x64);

	kirin9000c_apb_ctrl_writel(kpcie, (val & ~0x7e) | 0x6c, 0x64);
}

/*
 * Official pcie_phy_por_n (pcie-jun.c): apb_phy CTRL1 (+0x04) bit1
 * (PCIEPHY_POR_N_RESET_BIT).
 */
static void kirin9000c_phy_por_n(struct kirin9000c_pcie *kpcie)
{
	u32 val = kirin9000c_apb_phy_readl(kpcie, 0x04);

	kirin9000c_apb_phy_writel(kpcie, val | 0x2, 0x04);
}

/*
 * Official pcie_natural_cfg (pcie-kport-common.c) — RC path:
 *   CTRL22 (+0x58) clr bit0 (clkreq low, disable l1ss)
 *   CTRL7  (+0x1c) set bit10 (sys_aux_pwr_det)
 *   CTRL0  (+0x00) TYPE=RC (4<<28)
 *   CTRL12 (+0x30) clr bits0,2,3; set bit1 (perst OE, pull down)
 *   apb_phy CTRL1 (+0x04) set bit17, clr bit19 (phy_reset to HW)
 */
static void kirin9000c_natural_cfg(struct kirin9000c_pcie *kpcie)
{
	u32 val;

	val = kirin9000c_apb_ctrl_readl(kpcie, 0x58);
	kirin9000c_apb_ctrl_writel(kpcie, val & ~1, 0x58);
	val = kirin9000c_apb_ctrl_readl(kpcie, 0x1c);
	kirin9000c_apb_ctrl_writel(kpcie, val | (1 << 10), 0x1c);
	val = kirin9000c_apb_ctrl_readl(kpcie, 0x00);
	kirin9000c_apb_ctrl_writel(kpcie,
		(val & 0x0fffffff) | (4u << 28), 0x00);
	val = kirin9000c_apb_ctrl_readl(kpcie, 0x30);
	kirin9000c_apb_ctrl_writel(kpcie, (val & ~0xd) | 0x2, 0x30);
	val = kirin9000c_apb_phy_readl(kpcie, 0x04);
	kirin9000c_apb_phy_writel(kpcie,
		(val & 0xfff7ffff) | 0x20000, 0x04);
}

static atomic_t kirin9000c_fnpll_cnt = ATOMIC_INIT(0);

/*
 * Official pcie_refclk_ctrl ENABLE (pcie-jun.c L573-600):
 *   fnpll_param: pcie_fnpll_cfg_init_set (23 FNPLL regs @0xEE263000) +
 *     crg+0x190 = 0x2 (EN=0,BYPASS=1 fsm trigger), crg+0x194 = 0x2EE00000
 *     (100MHz FCW). 9000C: 0x190 write 0x1 (build349 proved 0x2 breaks
 *     PIPE on 9000C — fsm self-cleans leaving 0x1).
 *   apb_phy CTRL0 (+0x00) clr bit14 (PHY_REF_USE_CIO_PAD, RC internal)
 *   crg+0x10 = 0x6 (hp+debounce gates)
 *   crg+0x300 &= ~2 (phyref_hw_bypass), crg+0x14 = 0x40 (phyref gate)
 *   apb CTRL21 (+0x54) clr bits17,18 (IO_CLK_FROM_CIO)
 *   crg+0x300 &= ~1 (phyio_hw_bypass), crg+0x14 = 0x80 (io gate)
 *   oe/ie config (build335): crg+0x300 OE_POLAR(9)/OE_EN_SOFT(6) clear,
 *     IE_POLAR(29)/IE_EN_SOFT(28) clear + IE_EN_HARD_BYPASS(27) set
 */
static int kirin9000c_refclk_ctrl(struct kirin9000c_pcie *kpcie,
				  struct device *dev)
{
	static const u32 fnpll_tbl[][2] = {
		{0x08, 0x0000008a}, {0x0c, 0x0000000c},
		{0x10, 0x000002be}, {0x14, 0x00000000},
		{0x18, 0x00300000}, {0x1c, 0x026020a0},
		{0x24, 0x00012abc}, {0x28, 0x03666e1f},
		{0x2c, 0x6420030a}, {0x30, 0x5620153f},
		{0x34, 0x2005b08e}, {0x38, 0x00003543},
		{0x3c, 0x00000000}, {0x40, 0x00010000},
		{0x44, 0x00000003}, {0x48, 0x000120ff},
		{0x4c, 0x0080103f}, {0x50, 0x80800a0a},
		{0x54, 0x8848d00f}, {0x5c, 0x00000000},
		{0x60, 0x00100010}, {0x64, 0x0020a420},
		{0x68, 0x01fe1fff}, {0x6c, 0x000ff102},
		{0x70, 0x00000000},
	};
	u32 val;
	int i;

	if (!kpcie->pll_base)
		return -ENOMEM;
	for (i = 0; i < ARRAY_SIZE(fnpll_tbl); i++)
		writel(fnpll_tbl[i][1], kpcie->pll_base + fnpll_tbl[i][0]);
	udelay(1);
	/* [build392] FNPLL is SHARED between both RCs — vendor refcounts it
	 * (pcie-jun.c fnpll_param + fnpll_cnt): every RC writes the config
	 * table, but only the FIRST RC writes the PLL trigger (CTRL0) + FCW.
	 * Re-triggering on the 2nd RC glitches the shared refclk -> PCIe1
	 * LTSSM never trains at cold boot (a later re-probe works because
	 * the PLL is long settled). Gate the trigger to the first caller. */
	if (atomic_inc_return(&kirin9000c_fnpll_cnt) == 1) {
		/* [build349] 9000C: 0x190=0x1 (en), NOT 0x2 (fsm trigger breaks PIPE) */
		writel(0x1, kpcie->crg_base + 0x190);
		writel(0x2ee00000, kpcie->crg_base + 0x194);
	}
	udelay(30);

	val = kirin9000c_apb_phy_readl(kpcie, 0x00);
	kirin9000c_apb_phy_writel(kpcie, val & ~0x4000, 0x00);
	/* [build392] per-RC: hp/debounce gate reg+val, PCIECTRL offset,
	 * phyref/io gate reg+bit (9000S pcie-jun.c rc_id branches). */
	writel(kpcie->hpdeb_val, kpcie->crg_base + kpcie->hpdeb_reg);
	val = readl(kpcie->crg_base + kpcie->pciectrl_off);
	writel(val & ~2, kpcie->crg_base + kpcie->pciectrl_off);
	writel(kpcie->phyref_bit, kpcie->crg_base + kpcie->refgate_reg);
	val = kirin9000c_apb_ctrl_readl(kpcie, 0x54);
	kirin9000c_apb_ctrl_writel(kpcie, val & 0xfff9ffff, 0x54);
	val = readl(kpcie->crg_base + kpcie->pciectrl_off);
	writel(val & ~1, kpcie->crg_base + kpcie->pciectrl_off);
	writel(kpcie->iogate_bit, kpcie->crg_base + kpcie->refgate_reg);
	/* [build335] oe/ie config (9000S ioref_gt tail) */
	val = readl(kpcie->crg_base + kpcie->pciectrl_off);
	writel(val & ~(0x200 | 0x40 | 0x800), kpcie->crg_base + kpcie->pciectrl_off);
	val = readl(kpcie->crg_base + kpcie->pciectrl_off);
	writel((val & ~(0x20000000 | 0x10000000)) | 0x8000000,
	       kpcie->crg_base + kpcie->pciectrl_off);
	dmb(oshst);
	dev_info(dev, "refclk: PLL +0x190=0x%08x +0x194=0x%08x gates +0x%x=0x%08x\n",
		 readl(kpcie->crg_base + 0x190),
		 readl(kpcie->crg_base + 0x194),
		 kpcie->pciectrl_off,
		 readl(kpcie->crg_base + kpcie->pciectrl_off));
	return 0;
}

/*
 * Official pcie_ctrl_por_n_rst DISABLE (pcie-jun.c): HSDTCRG_PERRSTDIS0
 * (+0x64) bit7 (PCIE_CTRL_POR_N, RC0). Also in 0x02e003fe; explicit
 * here per vendor sequence (build215: +0x64 = 0x80).
 */
static void kirin9000c_ctrl_por_n_rst(struct kirin9000c_pcie *kpcie, bool disable)
{
	if (disable)
		kirin9000c_hsdt_crg_write(kpcie, kpcie->por_n_bit, 0x64);
	else
		kirin9000c_hsdt_crg_write(kpcie, kpcie->por_n_bit, 0x60);
}

/*
 * Official pcie_tcu_tbu_rst_gt DISABLE (pcie-jun.c): PERRSTDIS0 (+0x64)
 * tcu_urst bit3 + tbu urst bit5 (refcounted tcu_urst_cnt in vendor).
 */
static void kirin9000c_tcu_tbu_rst_gt(struct kirin9000c_pcie *kpcie, bool disable)
{
	if (disable) {
		kirin9000c_hsdt_crg_write(kpcie, 0x8, 0x64);	/* tcu */
		kirin9000c_hsdt_crg_write(kpcie, 0x20, 0x64);	/* tbu */
	} else {
		kirin9000c_hsdt_crg_write(kpcie, 0x8, 0x60);
		kirin9000c_hsdt_crg_write(kpcie, 0x20, 0x60);
	}
}

/*
 * Official pcie_en_rx_term (pcie-jun.c): apb_phy CTRL39 (+0x9c) bit10
 * (PCIEPHY_RX_TERMINATION_BIT).
 */
static void kirin9000c_en_rx_term(struct kirin9000c_pcie *kpcie)
{
	u32 val = kirin9000c_apb_phy_readl(kpcie, 0x9c);

	kirin9000c_apb_phy_writel(kpcie, val | 0x400, 0x9c);
}

/*
 * Official pcie_en_dbi_ep_splt (pcie-jun.c): apb CTRL30 (+0x78) &= ~1
 * (RC0 clears DBI_EP_SPLT_BIT). [build335] fixed polarity + base.
 */
static void kirin9000c_en_dbi_ep_splt(struct kirin9000c_pcie *kpcie)
{
	u32 val = kirin9000c_apb_ctrl_readl(kpcie, 0x78);

	/* [build392] polarity differs per RC (9000S pcie-jun.c
	 * pcie_en_dbi_ep_splt): rc0 clears DBI_EP_SPLT_BIT, rc1 SETS it. */
	if (kpcie->splt_set)
		kirin9000c_apb_ctrl_writel(kpcie, val | 1u, 0x78);
	else
		kirin9000c_apb_ctrl_writel(kpcie, val & ~1u, 0x78);
}

/*
 * Official pcie_noc_power_jun (pcie-jun.c L244-289): exit NOC idle =
 * write mask_bits (RC0: NOC_PCIE0_POWER_MASK = bit25 = 0x02000000) to
 * pmctrl+0x380 (IDLEREQ), poll +0x384 (IDLE) until bit9 (0x200) clears.
 * [RT build294] verified 9000C. [9000S/9000 src] identical.
 */
static int kirin9000c_noc_power_jun(struct kirin9000c_pcie *kpcie,
				    bool exit_idle, struct device *dev)
{
	u32 val_bits = kpcie->noc_val;
	u32 mask_bits = kpcie->noc_mask;
	u32 val;
	int time = 1000;

	if (!kpcie->pmctrl_base)
		return -ENOMEM;

	if (exit_idle) {
		writel(mask_bits, kpcie->pmctrl_base + 0x380);
		val = readl(kpcie->pmctrl_base + 0x384);
		while (val & val_bits) {
			udelay(1);
			if (!time) {
				dev_err(dev, "NOC exit failed: 0x%x\n", val);
				return -1;
			}
			time--;
			val = readl(kpcie->pmctrl_base + 0x384);
		}
	} else {
		writel(mask_bits | val_bits, kpcie->pmctrl_base + 0x380);
		val = readl(kpcie->pmctrl_base + 0x384);
		while ((val & val_bits) != val_bits) {
			udelay(1);
			if (!time) {
				dev_err(dev, "NOC enter failed: 0x%x\n", val);
				return -1;
			}
			time--;
			val = readl(kpcie->pmctrl_base + 0x384);
		}
	}
	dev_info(dev, "NOC power %s: +0x384=0x%08x\n",
		 exit_idle ? "ON" : "idle", readl(kpcie->pmctrl_base + 0x384));
	return 0;
}

/*
 * Official pcie_sp_mem_tra / pcie_tp_mem_tra (pcie-jun.c): MEM ctrl TRA
 * b'01 when dual-rail mem as single-rail (yield rate). apb CTRL23 (+0x5c)
 * bit16, CTRL20 (+0x50) bit27.
 */
static void kirin9000c_sp_tp_mem_tra(struct kirin9000c_pcie *kpcie)
{
	u32 val;

	val = kirin9000c_apb_ctrl_readl(kpcie, 0x5c);
	kirin9000c_apb_ctrl_writel(kpcie, (val & ~0x30000) | 0x10000, 0x5c);
	val = kirin9000c_apb_ctrl_readl(kpcie, 0x50);
	kirin9000c_apb_ctrl_writel(kpcie, (val & ~0x18000000) | 0x08000000, 0x50);
}

/*
 * Official pcie_l1ss_fixup (pcie-jun.c): DBI GEN3_RELATED_OFF (0x890)
 * &= ~1. Runs after NOC power, via sideband write mode.
 */
static void kirin9000c_l1ss_fixup(struct kirin9000c_pcie *kpcie)
{
	u32 val;

	kpcie->dbi_sb_read = false;
	kirin9000c_dbi_enable(kpcie, true);
	val = readl(kpcie->pci.dbi_base + 0x890);
	writel(val & ~1u, kpcie->pci.dbi_base + 0x890);
	dmb(oshst);
	kirin9000c_dbi_enable(kpcie, false);
}

#define PCIE_MCORE_TCM_PROP	"mcore_tcm"

/* HSDT0 CRG @ 0xEE262000 — PCIe clocks (clk-extreme-hsdt-crg).
 *
 * Separated-gate triplet (proven by on-target test build135):
 *   Group A: reg_base=+0x00 -> SET=+0x00, CLEAR=+0x04, STAT=+0x08
 *   Group B: reg_base=+0x10 -> SET=+0x10, CLEAR=+0x14, STAT=+0x18
 * Vendor clkgate_separated_enable @0x8f6a68 writes (1<<bit) to reg_base+0
 * (NOT reg_base+4 — that is the DISABLE/CLEAR path). Writing to the CLEAR
 * register does nothing visible (bits already 0) — old builds wrote CLEAR.
 *
 * Gate table: hsdtctrl_gate_clks @ System.map 0xffffffc011aceb60, 20x112B,
 * fields: id@+0x38 (=DTS hsdt0 idx), reg_off@+0x50, gate_bit@+0x54.
 * Ghidra-reversed (2026-08): clkgate_separated_enable @0x8f6a30 writes
 * (1<<bit) to [hw+24]+0 (SET=base+0), polls [hw+24]+8 (STAT=base+8).
 * Correct PCIe0 gate bits (NOT the old wrong 0x3E300 guess):
 *   reg_off=0x00 group (SET=CRG+0x00, STAT=CRG+0x08):
 *     idx 0x01 clk_hsdt0_pcie0_mcu     bit 0x00020000
 *   reg_off=0x10 group (SET=CRG+0x10, STAT=CRG+0x18):
 *     idx 0x03 mcu_bus     bit 0x00010000
 *     idx 0x05 mcu_32k     bit 0x00004000
 *     idx 0x07 mcu_19p2    bit 0x00008000
 *     idx 0x0b pclk_pcie_sys  bit 0x00000010
 *     idx 0x0d pclk_pcie_phy  bit 0x00000008
 *     idx 0x0f aclk_pcie      bit 0x00000020
 *     idx 0x10 clk_hsdt_tcu   bit 0x00000400
 *     idx 0x11 clk_hsdt_tbu   bit 0x00000800
 * (build136/150 poked 0x3E300+0xC00 = wrong bits, gates never opened.)
 * PLL must be enabled explicitly (see fsm_ppll_enable below). */
#define PCIE_HSDT0_CRG_BASE	0xEE262000
#define PCIE_HSDT0_CRG_SIZE	0x1000
/* Group A (reg_base=0x0000): SET=CRG+0x00, CLEAR=CRG+0x04, STAT=CRG+0x08 */
#define PCIE_HSDT0_GATEA_SET	0x00
#define PCIE_HSDT0_GATEA_STAT	0x08
/*
 * hsdtctrl_gate_clks table (file 0x1aceb28, 112B/entry: idx@+0x00,
 * reg_off@+0x18, bit@+0x1c) — build174 CORRECTED bit assignment:
 *
 *   idx 0x01 pcie0_mcu       Group B (CRG+0x10) bit 0x20000  <- was
 *   idx 0x02 pcie1_mcu       Group A (CRG+0x00) bit 0x20000    written
 *   idx 0x03 pcie0_mcu_bus   Group B             bit 0x10000    to A!
 *   idx 0x04 pcie1_mcu_bus   Group A             bit 0x10000
 *   idx 0x05 pcie0_mcu_32k   Group B             bit 0x4000
 *   idx 0x06 pcie1_mcu_32k   Group A             bit 0x4000
 *   idx 0x07 pcie0_mcu_19p2  Group B             bit 0x8000
 *   idx 0x08 pcie1_mcu_19p2  Group A             bit 0x8000
 *   idx 0x09 clk_pciephy_ref Group B             bit 0x40
 *   idx 0x0a/0x0c/0x0e/0x12  Group A             0x10/0x200/0x100/0x2000
 *   idx 0x13                 Group A             0x400
 *   idx 0x0b/0x0d/0x0f/0x10/0x11 Group B         0x10/0x8/0x20/0x400/0x800
 *
 * PCIe0 MCU clocks are ALL in Group B. AGENTS.md #43 claim
 * "MCU 4 clocks in Group A" was WRONG (hex-parse artifact). Since
 * build136 we wrote pcie0_mcu (0x20000) to Group A = pcie1's mcu,
 * so pcie0 MCU main clock was NEVER enabled -> MCU domain dead ->
 * mcore_tcm SErrors + PHY never initializes -> PIPE clk never stable.
 */
#define PCIE_GATEA_ALL		(0x00020000 | 0x00000010 | 0x00000200 | \
				 0x00000100 | 0x00002000 | 0x00000400)
#define PCIE_GATEB_ALL		(0x00020000 | 0x00010000 | 0x00004000 | \
				 0x00008000 | 0x00000040 | 0x00000010 | \
				 0x00000008 | 0x00000020 | 0x00000400 | \
				 0x00000800)
/* Group A (reg_base=0x0): SET=CRG+0x00, CLEAR=CRG+0x04, STAT=CRG+0x08 */
#define PCIE_HSDT0_GATEA_SET	0x00
#define PCIE_HSDT0_GATEA_STAT	0x08
/* Group B (reg_base=0x0010): SET=CRG+0x10, CLEAR=CRG+0x14, STAT=CRG+0x18 */
#define PCIE_HSDT0_GATEB_SET	0x10
#define PCIE_HSDT0_GATEB_STAT	0x18


static int kirin9000c_pcie_enable_hsdt0_gates(struct kirin9000c_pcie *kpcie)
{
	struct device *dev = kpcie->pci.dev;
	void __iomem *crg;

	crg = ioremap(PCIE_HSDT0_CRG_BASE, PCIE_HSDT0_CRG_SIZE);
	if (!crg)
		return -ENOMEM;

	/*
	 * Enable PCIe0 PLL (clk_ap_pcie0pll, hsdt idx 0). Vendor
	 * fsm_ppll_enable (0x154dd68): writes (1<<(bit+16))|(1<<bit) to
	 * crg_base+reg_offset (0x10001 to +0x00, build137 verified).
	 */
	/*
	 * build220: live vendor kernel (5.10.97-38) register dump = ground
	 * truth. Working hsdt0 gate STAT: A=0x2fc6, B=0xd3e. The old pokes
	 * (0x10001 to +0x00 + GATEA_ALL/GATEB_ALL) set WRONG bits (STAT was
	 * 0x32f17/0x3cd78) - the PCIe core gates were never opened correctly.
	 * Clear the old wrong bits, then SET the vendor working values.
	 */
	writel(0x10001 | PCIE_GATEA_ALL, crg + 0x04);	/* A CLEAR old */
	writel(PCIE_GATEB_ALL, crg + 0x14);		/* B CLEAR old */
	writel(0x2fc6, crg + PCIE_HSDT0_GATEA_SET);	/* vendor A */
	writel(0x0d3e, crg + PCIE_HSDT0_GATEB_SET);	/* vendor B */
	dev_info(dev, "HSDT0 CRG gate STAT: A(+0x08)=0x%08x B(+0x18)=0x%08x\n",
		 readl(crg + PCIE_HSDT0_GATEA_STAT),
		 readl(crg + PCIE_HSDT0_GATEB_STAT));

	/*
	 * pcie_aux gate in sctrl (0xFB21B170, bit 0x80000, idx 0x1f).
	 * Separated-gate: SET=+0x170, CLEAR=+0x174, STAT=+0x178.
	 * Proven on-target (build150): STAT 0x537f50f -> 0x53ff50f.
	 * build235: vendor working STAT = 0x0d3ff51f (vendor-sys2/sctrl.txt),
	 * diff = 0x08000010 (bit27 + bit4) - SET them to align.
	 */
	{
		void __iomem *sctrl = ioremap(0xFB21B000, 0x1000);
		if (sctrl) {
			writel(0x00080000, sctrl + 0x170);
			writel(0x08000010, sctrl + 0x170);
			/* [build392] pcie1_aux gate (sctrl+0x170 bit20 =
			 * 0x100000) — vendor working STAT 0x0d3ff51f has
			 * BOTH aux bits; PCIe1 needs its own. */
			writel(0x00100000, sctrl + 0x170);
			dmb(oshst);
			dev_info(dev, "SCTRL pcie_aux STAT(+0x178): 0x%08x\n",
				 readl(sctrl + 0x178));
			/* build262: full pcie_aux clock chain (Oracle decode of
			 * vendor pcie_turn_on clk_set_rate(pcie_aux, 19MHz)):
			 *  clkgt_32kpll_pcieaux SCGT (idx 0x1b): sctrl+0x200
			 *    SET bit0 - never poked before
			 *  div_32kpll_pcieaux DIV (idx 0x1c): sctrl+0x298 =
			 *    0x03f000a0 (div 11 + bitmask 0x3f0<<16 gate)
			 *  clkmux_pcieaux MUX (idx 0x1d): sctrl+0x288 bit14
			 *    (select 32kpll-derived path)
			 * Vendor explicitly programs these via clk framework;
			 * mainline fixed-clock never writes them -> pcie_aux
			 * dead/wrong rate -> DWC core regs (DBI) all-FF. */
			writel(0x1, sctrl + 0x200);
			dmb(oshst);
			writel(0x03f000a0, sctrl + 0x298);
			dmb(oshst);
			writel(0x4000, sctrl + 0x288);
			dmb(oshst);
			/* build274: Oracle round3 - clk mux uses HIWORD_MASK
			 * write-enable semantics (upper 16 bits = write enable,
			 * like AGENTS #34 div bitmask<<16). build262 wrote plain
			 * 0x4000 = no-op, so sctrl+0x288 bit14 (clkmux_pcieaux
			 * select) never stuck. Write 0x40004000 = (0x4000<<16) |
			 * (parent 1 << 14). */
			writel(0x40004000, sctrl + 0x288);
			dmb(oshst);
			usleep_range(1000, 2000);
			dev_info(dev, "SCTRL aux chain: +0x200=0x%08x +0x208=0x%08x +0x288=0x%08x +0x298=0x%08x\n",
				 readl(sctrl + 0x200), readl(sctrl + 0x208),
				 readl(sctrl + 0x288), readl(sctrl + 0x298));
			/* build264: vendor live sctrl 0x280-0x2b0 (measured
			 * 2026-08-12 on vendor Kylin via /dev/mem) - Oracle's
			 * table-decode of div/mux (0x298=0x03f000a0) proved
			 * wrong: 0x298 reads back 0xa4a4 unchanged (status,
			 * not writable). Write the actual vendor working values
			 * and check which regs are writable. */
			{
				static const struct { u32 off; u32 val; } sc_hi[] = {
					{0x280, 0x0000f841}, {0x284, 0x0000ff21},
					{0x288, 0x000077df}, {0x28c, 0x00008000},
					{0x290, 0x0000df44}, {0x294, 0x0000ff10},
					{0x298, 0x0000a4a4}, {0x29c, 0x00003842},
					{0x2a0, 0x000098f0}, {0x2a4, 0x0000134c},
					{0x2a8, 0x000089ff}, {0x2ac, 0x00000003},
					{0x2b0, 0x00000064},
				};
				int si;

				for (si = 0; si < ARRAY_SIZE(sc_hi); si++) {
					writel(sc_hi[si].val, sctrl + sc_hi[si].off);
					dmb(oshst);
				}
				usleep_range(1000, 2000);
				dev_info(dev, "SCTRL hi write: +0x280=0x%08x +0x288=0x%08x +0x290=0x%08x +0x298=0x%08x +0x2a0=0x%08x +0x2a8=0x%08x\n",
					 readl(sctrl + 0x280), readl(sctrl + 0x288),
					 readl(sctrl + 0x290), readl(sctrl + 0x298),
					 readl(sctrl + 0x2a0), readl(sctrl + 0x2a8));
			}
			iounmap(sctrl);
		}
	}
	usleep_range(100, 200);

	/*
	 * NOC power-on for PCIe0 target (noc_target_id 0x21). build154
	 * wrote main CRG 0xFFB85000+0x380 and read back 0x0 — WRONG base.
	 * pcie_noc_power_jun (0x1694c70) base = ctx[+0x20] = of_iomap(
	 * of_find_compatible_node(..., "hisilicon,pmctrl")) = pmctrl
	 * (DTS pmctrl@0xFFB81000). Kirin 970 NOC_POWER_IDLEREQ_1=0x38c,
	 * IDLE_1=0x394; 9000C decompile shows +0x380/+0x384 (900=0x384).
	 * ON (param_3=1): write 0x2000000, poll until bit 0x200 CLEARS.
	 */
	{
		void __iomem *pmc = ioremap(0xFFB81000, 0x1000);
		u32 v;
		int i;

		if (pmc) {
			dev_info(dev, "PMC NOC +0x380=0x%08x +0x384=0x%08x\n",
				 readl(pmc + 0x380), readl(pmc + 0x384));
			dev_info(dev, "PMC NOC +0x38c=0x%08x +0x394=0x%08x\n",
				 readl(pmc + 0x38c), readl(pmc + 0x394));
			/*
			 * build234: vendor pmctrl working-state diff (vendor-sys2/
			 * pmctrl.txt vs mainline): vendor-only bits mainline never
			 * sets = missing power/enable settings. Set them before the
			 * NOC/doorbell ops. +0x000 bit1, +0x008 bit0, +0x020 bit0,
			 * +0x058 bit8, +0x060 bit10.
			 */
			v = readl(pmc + 0x000);
			writel(v | 0x2, pmc + 0x000);
			v = readl(pmc + 0x008);
			writel(v | 0x1, pmc + 0x008);
			v = readl(pmc + 0x020);
			writel(v | 0x1, pmc + 0x020);
			v = readl(pmc + 0x058);
			writel(v | 0x100, pmc + 0x058);
			v = readl(pmc + 0x060);
			writel(v | 0x400, pmc + 0x060);
			dmb(oshst);
			usleep_range(1000, 2000);
			dev_info(dev, "PMC vendor bits set: +0x000=0x%08x +0x008=0x%08x +0x020=0x%08x +0x058=0x%08x +0x060=0x%08x\n",
				 readl(pmc + 0x000), readl(pmc + 0x008),
				 readl(pmc + 0x020), readl(pmc + 0x058),
				 readl(pmc + 0x060));
			/* [build370] PMC vendor seq RMW (pmctrl+0x30/+0x5c/+0x50/
			 * +0x9c) REMOVED: on-target readback shows ONLY +0x30
			 * actually writes (0x0->0x4) while vendor working state is
			 * +0x30=0x0 (vendor-sys2/pmctrl.txt). The pattern was
			 * lifted from the APB CTRL (0xEE0A30xx) context; writing
			 * pmctrl+0x30=0x4 is the one live pmctrl data-register
			 * change correlating with the DBI-read SError. build350
			 * (DBI-OK) never touches pmctrl data regs. */
			writel(kpcie->noc_mask, pmc + 0x380);
			dmb(oshst);
			for (i = 0; i < 1000; i++) {
				v = readl(pmc + 0x384);
				if (!(v & kpcie->noc_val))
					break;
				udelay(10);
			}
			dev_info(dev, "PMC NOC ON: +0x384=0x%08x after %d\n", v, i);
			{
				/* build260: vendor pmctrl high region (0x1c0-0x2f0)
				 * holds nonzero values mainline never pokes
				 * (vendor-sys2/pmctrl.txt: +0x200=0x7fff0005,
				 * +0x230=0xc7d7fff, +0x250=0x1a20000 ...). These
				 * may be LPM3/NOC domain config that gates the
				 * core-power-OK bits (+0x000 bit1/+0x008 bit0).
				 * Write vendor values, then check if +0x000/+0x008
				 * finally set. */
				static const struct { u32 off; u32 val; } pmc_hi[] = {
					{0x1c0, 0x02000000}, {0x200, 0x7fff0005},
					{0x210, 0x7fff0006}, {0x220, 0x7fff0005},
					{0x230, 0x0c7d7fff}, {0x250, 0x01a20000},
					{0x270, 0x000002ed}, {0x290, 0x00000137},
					{0x2c0, 0x00000001}, {0x2e0, 0x00000004},
					{0x2f0, 0x00000c7d},
				};
				int hi;

				for (hi = 0; hi < ARRAY_SIZE(pmc_hi); hi++) {
					writel(pmc_hi[hi].val, pmc + pmc_hi[hi].off);
					dmb(oshst);
				}
				usleep_range(2000, 3000);
				dev_info(dev, "PMC high poke: +0x000=0x%08x +0x008=0x%08x +0x1c0=0x%08x +0x200=0x%08x +0x210=0x%08x +0x230=0x%08x +0x250=0x%08x +0x270=0x%08x\n",
					 readl(pmc + 0x000), readl(pmc + 0x008),
					 readl(pmc + 0x1c0), readl(pmc + 0x200),
					 readl(pmc + 0x210), readl(pmc + 0x230),
					 readl(pmc + 0x250), readl(pmc + 0x270));
			}
			iounmap(pmc);
		}
	}
	usleep_range(100, 200);

	/*
	 * build160 (25-min ctx+16 analysis): vendor iso/reset/power sequence
	 * base = ctx+16 = of_iomap("hisilicon,hsdt_crg") = 0xEE262000!
	 * NOT sctrl, NOT APB, NOT 0xee0a4000 (that was an out-of-bounds
	 * artifact of our own offset math). pcie_reset_ctrl (file 0x1596d48)
	 * uses ctx+16+assert_info; pcie_iso_ctrl (file 0x1596d08) uses
	 * ctx+24(sysctrl 0xFB21B000)+iso_info. pcie_turn_on (0x16952f8)
	 * sequence on hsdt_crg 0xEE262000 (RC0), in vendor order:
	 *   +0x64 = 0x300 (reset deassert!), +0x64 = 0x10, +0x190 = 2,
	 *   +0x194 = 0x2ee00000, +0x10 = 6, +0x300 &= ~2, +0x14 = 0x40,
	 *   +0x64 = 0x80
	 * iso (sysctrl) sctrl+0x00=0x08 NOT done [build370]: vendor runtime
	 * sctrl STAT +0x08=0x04400000 has bit3 clear (iso inactive) and
	 * vendor +0x00=0x0. build350 (DBI-OK) never wrote sctrl+0x00.
	 * hsdt_crg 0xEE262000 is already proven accessible (gate pokes).
	 */
	{
		void __iomem *hsdt = ioremap(0xEE262000, 0x1000);

		if (hsdt) {
			/*
			 * build162: pcie_reset_ctrl(ctx, 2) decoded from vendor
			 * (file 0x1596d48): assert_info <0x60 0x300> is a separated
			 * reset — +0x60=SET(assert), +0x64=CLEAR(deassert),
			 * +0x68=STATUS. turn_on's FIRST crg write deasserts:
			 * writel(0x300, +0x64). This was the missing step.
			 * FNPLL + full turn_on CRG sequence moved to phy_init
			 * (build167: vendor order = FNPLL table -> crg+0x190/
			 * 0x194 enable -> crg+0x00=6 -> crg+0x300 RMWs -> ...).
			 */
			writel(kpcie->rst_mask, hsdt + 0x64);	/* vendor-released resets (per-RC) */
			dmb(oshst);
			udelay(10);
			writel(kpcie->rst_mask, hsdt + 0x64);
			dmb(oshst);
			usleep_range(100, 200);
			dev_info(dev, "HSDT rst STATUS +0x68=0x%08x (want bits 0x300 clear)\n",
				 readl(hsdt + 0x68));
			/* build175: hsdt0 CRG state dump — PLL enable bit retained?
			 * fsm_ppll status? 0x300 reset status after deassert. */
			{
				int i;
				dev_info(dev, "HSDT0 CRG @0xEE262000:");
				for (i = 0; i <= 0x30; i += 4)
					dev_info(dev, "  +0x%03x: 0x%08x\n", i,
						 readl(hsdt + i));
				dev_info(dev, "HSDT0 +0x190=0x%08x +0x194=0x%08x\n",
					 readl(hsdt + 0x190), readl(hsdt + 0x194));
				dev_info(dev, "HSDT0 +0x300=0x%08x +0x304=0x%08x\n",
					 readl(hsdt + 0x300), readl(hsdt + 0x304));
			}
			iounmap(hsdt);
		}
	}
	usleep_range(100, 200);

	/*
	 * build162: corrected from vendor disasm. mem_unsec is SMC
	 * 0xc3002702 (pcie_mem_unsec @0x1694b60); 0xc3002700 is
	 * tbu_bypass (@0x1694be8), called later. Neither gates APB —
	 * vendor does APB RMWs before both SMCs. The APB gate was the
	 * missing +0x64=0x300 deassert above. NOTE: never write 0x300
	 * to +0x60 — that is the ASSERT (SET) register.
	 *
	 * build310-ffa: vendor wraps hisi fn in FFA direct message
	 * (not raw SiP). Frame [DEC]: x0=0xC400006F
	 * (FFA_MSG_SEND_DIRECT_REQ_64), x1=(src<<16)|dst, x3=hisi_fn,
	 * x4=arg. Mainline putting 0xc3002702 in x0 = protocol error
	 * -> ATF echo. dst_id not located (vendor rodata zeroed by
	 * KASLR) — try 0 first; on-flash fallback: enumerate ATF hisi
	 * platdrv endpoint via FFA_PARTITION_INFO_GET.
	 *
	 * build311: [RT] kexec 实测定案 — dst=0x8004 是 hisi platdrv
	 * endpoint: 返回 FFA_MSG_SEND_DIRECT_RESP (a0=0x84000070) 且
	 * a2=0x0 (hisi fn 返回值 0=成功); dst=1/2/3 均 FFA_ERROR (-2).
	 * 成功判据: a0==0x84000070 && a2==0, 而非 a0==0.
	 */
	{
#define KIRIN_FFA_DST_ID 0x8004	/* [RT] kexec 实测: hisi platdrv endpoint */
		struct arm_smccc_res res;

		arm_smccc_smc(0xC400006F, (0 << 16) | KIRIN_FFA_DST_ID, 0,
			      0xc3002702, kpcie->rc_id, 0, 0, 0, &res); /* mem_unsec */
		dev_info(dev, "mem_unsec FFA: a0=0x%lx a1=0x%lx a2=0x%lx\n",
			 res.a0, res.a1, res.a2);
		arm_smccc_smc(0xC400006F, (0 << 16) | KIRIN_FFA_DST_ID, 0,
			      0xc3002700, kpcie->rc_id, 0, 0, 0, &res); /* tbu_bypass */
		dev_info(dev, "tbu_bypass FFA: a0=0x%lx\n", res.a0);
		/* [build390] tcuctl(0xc3001e00) REMOVED: 9000S pcie-jun.c
		 * is_smmu_bypass()=true here (vendor cfg MM_IOMMU_DMA=y but
		 * W515X DTS has no iommus prop) -> vendor calls ONLY
		 * mem_unsec + tbu_bypass. tcuctl is the connect-mode branch
		 * and fights the bypass. */
	}
	usleep_range(100, 200);

	/*
	 * Real PCIeCTRL APB (0xee0a3000): vendor does only 4 RMWs here
	 * (after the sctrl iso/power sequence above).
	 */
	{
		void __iomem *apb = ioremap(0xEE0A3000, 0x1000);
		u32 v;

		if (apb) {
			v = readl(apb + 0x30);
			writel((v & ~8) | 4, apb + 0x30);
			v = readl(apb + 0x5c);
			writel((v & 0xfffcffff) | 0x10000, apb + 0x5c);
			v = readl(apb + 0x50);
			writel((v & 0xe7ffffff) | 0x8000000, apb + 0x50);
			v = readl(apb + 0x78);
			/* [9000S src + vendor 0x1783b00] pcie_en_dbi_ep_splt:
			 * apb_ctrl+0x78 &= ~1 (CTRL30, RC0 clears DBI_EP_SPLT_BIT).
			 * build294-era code OR'd bit0 (polarity inverted) — DBI
			 * stayed in EP-split mode. 9000S pcie-jun.c:988-993. */
			writel(v & ~1u, apb + 0x78);
			dmb(oshst);
			usleep_range(100, 200);
			dev_info(dev, "PCIe APB probe after sctrl seq + 4 RMWs:\n");
			dev_info(dev, "  +0x00: 0x%08x\n", readl(apb + 0));
			dev_info(dev, "  +0x30: 0x%08x\n", readl(apb + 0x30));
			dev_info(dev, "  +0x50: 0x%08x\n", readl(apb + 0x50));
			dev_info(dev, "  +0x5c: 0x%08x\n", readl(apb + 0x5c));
			dev_info(dev, "  +0x78: 0x%08x\n", readl(apb + 0x78));
			iounmap(apb);
		}
	}

	iounmap(crg);
	return 0;
}

static void kirin9000c_pcie_ltssm_enable(struct kirin9000c_pcie *kpcie)
{
	u32 val;

	val = readl(kpcie->apb_base + PCIE_APP_LTSSM_ENABLE);
	val |= PCIE_LTSSM_ENABLE_BIT;
	writel(val, kpcie->apb_base + PCIE_APP_LTSSM_ENABLE);
}

/*
 * Vendor iATU base offset from DTS "iatu_base_offset" property.
 * The DWC framework auto-detects unroll mode via dw_pcie_iatu_detect(),
 * but the iATU register base may differ from the DWC default (0x300000).
 * Setting pci->atu_base before dw_pcie_host_init() ensures the framework
 * uses the correct base for unrolled iATU register access.
 */
static void kirin9000c_pcie_setup_outbound_atu(struct dw_pcie *pci)
{
	struct dw_pcie_ob_atu_cfg atu = { };
	struct pci_host_bridge *bridge = pci->pp.bridge;
	struct resource_entry *entry;
	int idx = 1; /* region 0 reserved for config space */
	int ret;

	resource_list_for_each_entry(entry, &bridge->windows) {
		if (resource_type(entry->res) != IORESOURCE_MEM)
			continue;

		atu.index = idx;
		atu.type = PCIE_TLP_TYPE_MEM_RDWR;
		atu.parent_bus_addr = entry->res->start - pci->parent_bus_offset;
		atu.pci_addr = entry->res->start - entry->offset;
		atu.size = resource_size(entry->res);

		ret = dw_pcie_prog_outbound_atu(pci, &atu);
		if (ret) {
			dev_warn(pci->dev, "outbound ATU[%d] failed: %d\n",
				 idx, ret);
			return;
		}
		idx++;
	}
}

static void kirin9000c_pcie_setup_inbound_atu(struct dw_pcie *pci)
{
	int ret;

	/*
	 * BAR0 inbound: map PCIe → CPU for MSI delivery or doorbell.
	 * Region 0 inbound, MEM type, PCIe addr 0 → CPU phys 0.
	 * The DWC framework sets RC BAR0 to disabled (0x4) in
	 * dw_pcie_setup_rc(), so inbound ATU catches writes to the
	 * BAR0-mapped range and translates to CPU address space.
	 */
	ret = dw_pcie_prog_inbound_atu(pci, 0, PCIE_TLP_TYPE_MEM_RDWR,
				       0, 0, SZ_4K);
	if (ret)
		dev_dbg(pci->dev, "inbound ATU BAR0 not configured: %d\n",
			ret);
}

static void kirin9000c_pcie_aspm_init(struct kirin9000c_pcie *kpcie)
{
	struct dw_pcie *pci = &kpcie->pci;
	u32 aspm_state = 0;
	u32 val;

	of_property_read_u32(pci->dev->of_node, "aspm_state", &aspm_state);

	val = dw_pcie_readl_dbi(pci, PCIE_LINK_CTRL);
	val &= ~(PCIE_LINK_CTRL_ASPM_L0S | PCIE_LINK_CTRL_ASPM_L1);
	if (aspm_state >= 1)
		val |= PCIE_LINK_CTRL_ASPM_L0S;
	if (aspm_state >= 2)
		val |= PCIE_LINK_CTRL_ASPM_L1;
	dw_pcie_writel_dbi(pci, PCIE_LINK_CTRL, val);

	dev_info(pci->dev, "ASPM: state=%u (L0s=%s L1=%s)\n", aspm_state,
		 (val & PCIE_LINK_CTRL_ASPM_L0S) ? "on" : "off",
		 (val & PCIE_LINK_CTRL_ASPM_L1) ? "on" : "off");
}

static void kirin9000c_pcie_l1ss_init(struct kirin9000c_pcie *kpcie)
{
	struct dw_pcie *pci = &kpcie->pci;
	struct device *dev = pci->dev;
	u32 l1ss_ctrl1 = 0, ep_l1ss_ctrl2 = 0;

	of_property_read_u32(dev->of_node, "l1ss_ctrl1", &l1ss_ctrl1);
	of_property_read_u32(dev->of_node, "ep_l1ss_ctrl2", &ep_l1ss_ctrl2);

	if (!l1ss_ctrl1)
		return;

	dw_pcie_writel_dbi(pci, PCIE_L1SS_CTRL1, l1ss_ctrl1);
	if (ep_l1ss_ctrl2)
		dw_pcie_writel_dbi(pci, PCIE_L1SS_CTRL2, ep_l1ss_ctrl2);

	dev_info(dev, "L1SS: ctrl1=0x%08x ctrl2=0x%08x\n",
		 l1ss_ctrl1, ep_l1ss_ctrl2);
}

/* [build392] The MAXIO NVMe endpoint boots its controller firmware after
 * link-up and won't answer BAR0 MMIO for several seconds; the in-scan
 * nvme probe fails ENODEV and won't retry on its own. Rescan the bus once
 * a few seconds after probe (rescan only re-probes unbound devices). */
static void kirin9000c_rescan_work(struct work_struct *work)
{
	struct kirin9000c_pcie *kpcie = container_of(to_delayed_work(work),
						       struct kirin9000c_pcie, rescan_work);
	struct pci_host_bridge *bridge = kpcie->pci.pp.bridge;
	struct pci_bus *bus = bridge ? bridge->bus : NULL;

	if (!bus)
		return;
	pci_lock_rescan_remove();
	pci_rescan_bus(bus);
	pci_unlock_rescan_remove();
}

static void kirin9000c_pcie_post_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct kirin9000c_pcie *kpcie =
		container_of(pci, struct kirin9000c_pcie, pci);

	kirin9000c_pcie_aspm_init(kpcie);
	kirin9000c_pcie_l1ss_init(kpcie);

	/* [build392] setup_outbound_atu moved to host_init (before scan);
	 * only the inbound (MSI/doorbell) ATU stays post-scan. */
	kirin9000c_pcie_setup_inbound_atu(pci);

	/* [build392] removed the build382 post-scan BAR0-write diagnostic:
	 * it wrote 0xf9500000 (a PCIe0 address) into the child endpoint's
	 * BAR0 register via va_cfg0_base+0x10 — on PCIe1 that CLOBBERS the
	 * NVMe's BAR assignment, breaking it until a rescan re-assigns. */

	/* [build392] endpoint (NVMe) needs a few seconds after link-up before
	 * its BAR0 answers; rescan once to re-probe it when ready. */
	if (kpcie->rc_id == 1)
		schedule_delayed_work(&kpcie->rescan_work, msecs_to_jiffies(5000));
}

/*
 * build177: PCIe pre-init moved OUT of host_ops->init into probe.
 * dw_pcie_host_init() calls dw_pcie_iatu_detect() BEFORE host_ops->init,
 * so DBI (0xf8000000) must already be clocked/reset when the framework
 * probes iATU — otherwise "No iATU regions found" (-EINVAL).
 */
static int kirin9000c_pcie_turn_on(struct kirin9000c_pcie *kpcie)
{
	struct dw_pcie *pci = &kpcie->pci;
	struct device *dev = pci->dev;
	int ret;

	dev_info(dev, "turn_on: clk + reset + phy + refclk + noc (vendor order)\n");

	/* 0a. [build388] pin14 (PERST) pad config — vendor gpio014_pmx_func
	 * pad=<0x38 0x00> (pad reg 0xff801838 = 0). GPIO data/dir writes
	 * (0x00/0x04/0x40) all stuck on build384-387 while IRQ regs (0x88)
	 * wrote fine — pad unlock is the remaining suspect for why pin14
	 * output never drives. Read-modify-write only if value differs.
	 * rc0-only: PCIe1 PERST is pin9 on gpio@ee267000 (different pad,
	 * hsdt pinctrl 0xEE266000) — nothing to do here for rc1. */
	if (kpcie->rc_id == 0) {
		void __iomem *pad = ioremap(0xff801800, 0x1000);
		u32 p14;

		if (pad) {
			p14 = readl(pad + 0x38);
			dev_info(dev, "GPIO pad pin14 (0xff801838) = 0x%08x\n", p14);
			if (p14 != 0x00) {
				writel(0x00, pad + 0x38);
				dev_info(dev, "GPIO pad pin14 write 0x00 -> 0x%08x\n",
					 readl(pad + 0x38));
			}
			iounmap(pad);
		}
	}

	/* 0. board power rail FIRST — [build266] W515X desktop needs GPIO
	 * powered before ANY poke (phone firmware pre-powers; desktop UEFI
	 * does not). Vendor pcie_misc_probe does this first + 400ms settle.
	 * This is the 9000C-specific deviation from the phone turn_on order. */
	{
		void __iomem *gpio1 = ioremap(0xff806000, 0x1000);
		u32 v;

		if (gpio1) {
			v = readl(gpio1 + 0x40);
			writel(v & ~0x00100000, gpio1 + 0x40);
			v = readl(gpio1 + 0x04);
			writel(v | 0x401c, gpio1 + 0x04);
			writel(0x10, gpio1 + 0x40);
			dmb(oshst);
			msleep(400);
			dev_info(dev, "GPIO1 power (first): +0x04=0x%08x +0x40=0x%08x\n",
				 readl(gpio1 + 0x04), readl(gpio1 + 0x40));
			iounmap(gpio1);
		}
	}

	/* 1. clocks: apb_phy + apb_sys (pclk) + aux/aclk/tcu/tbu/refclk */
	ret = clk_bulk_prepare_enable(KIRIN9000C_NUM_CLKS, kpcie->clks);
	if (ret)
		return ret;
	/* 0b. [build377 diag] pmctrl full dump (0xFFB81000, EL1) + main CRG
	 * PLL — vendor peri_dvfs@0xFFB81000 driver sets pmctrl regs
	 * (bit1 core-power OK); mainline has no peri_dvfs node. Dump all
	 * to find which regs differ from vendor working state (pmctrl.txt:
	 * +0x000=0x2 +0x004=0x4004 +0x008=0xc001 +0x01c=0xffff +0x020=0x5d
	 * +0x024=0x211f +0x044=0x4184454 +0x048=0x406506 +0x04c=0x1e ...). */
	{
		void __iomem *pmc = ioremap(0xFFB81000, 0x1000);
		void __iomem *mcrg = ioremap(0xFFB85000, 0x1000);
		int oi;

		if (pmc) {
			for (oi = 0x000; oi <= 0x0ff; oi += 4)
				dev_info(dev, "pmctrl +0x%03x = 0x%08x\n", oi,
					 readl(pmc + oi));
			for (oi = 0x500; oi <= 0x540; oi += 4)
				dev_info(dev, "pmctrl +0x%03x = 0x%08x\n", oi,
					 readl(pmc + oi));
			iounmap(pmc);
		}
		if (mcrg) {
			for (oi = 0x940; oi <= 0x960; oi += 4)
				dev_info(dev, "mainCRG +0x%03x = 0x%08x\n", oi,
					 readl(mcrg + oi));
			iounmap(mcrg);
		}
	}

	/* 1b. HSDT0 CRG gates — [build294 anchor] MUST open before any
	 * hsdt MMIO (AGENTS #32: unclocked peripheral access = SError).
	 * Vendor working STAT A=0x2fc6 B=0x0d3e (live-dump). */
	ret = kirin9000c_pcie_enable_hsdt0_gates(kpcie);
	if (ret)
		goto err;

	/* 1c. main CRG gates (0xEBFFFFFF/0x8F9F1C9F) + sctrl pcie_aux */
	{
		void __iomem *mcrg = ioremap(0xFFB85000, 0x1000);

		if (mcrg) {
			writel(0xebffffff, mcrg + 0x10);
			writel(0x8f9f1c9f, mcrg + 0x20);
			writel(0xc000, mcrg + 0x24);
			dmb(oshst);
			dev_info(dev, "main CRG gates: +0x18=0x%08x +0x28=0x%08x\n",
				 readl(mcrg + 0x18), readl(mcrg + 0x28));
			iounmap(mcrg);
		}
		if (kpcie->sctrl_base) {
			writel(0x08000010, kpcie->sctrl_base + 0x170);
			dmb(oshst);
		}
	}

	/* 2. reset deassert (ALL vendor resets: POR_N/asyncbrg/tcu/tbu/mcu) */
	kirin9000c_reset_ctrl(kpcie, true);
	/* 3. asyncbrg */
	kirin9000c_reset_asyncbrg(kpcie, true);
	/* 4. io_adjust: no-op (no io_driver in 9000C DTS) */
	/* 5. axi timeout (48ms) */
	kirin9000c_config_axi_timeout(kpcie);
	/* 6. PHY POR_N release */
	kirin9000c_phy_por_n(kpcie);
	/* 7. natural cfg (RC type + perst + aux_pwr + clkreq) */
	kirin9000c_natural_cfg(kpcie);
	/* 8. refclk (FNPLL + hp/debounce + phyref + ioref + oe/ie) */
	ret = kirin9000c_refclk_ctrl(kpcie, dev);
	if (ret)
		goto err;
	/* 8b. hsdt1_crg (0xEFB02000) PLL/reset — build350 phy_init had
	 * this; the turn_on port dropped it. Vendor order: +0x64=0x10,
	 * +0x190=2/+0x194=0x2ee00000 (PLL), +0x10=6, +0x300 &= ~2,
	 * +0x14=0x40, +0x64=0x80/0x8/0x20. */
	{
		void __iomem *hsdt1 = ioremap(0xEFB02000, 0x1000);

		if (hsdt1) {
			u32 hv;

			writel(0x10, hsdt1 + 0x64);
			writel(0x2, hsdt1 + 0x190);
			dmb(oshst);
			writel(0x2ee00000, hsdt1 + 0x194);
			dmb(oshst);
			writel(0x6, hsdt1 + 0x10);
			dmb(oshst);
			hv = readl(hsdt1 + 0x300);
			writel(hv & ~2u, hsdt1 + 0x300);
			dmb(oshst);
			writel(0x40, hsdt1 + 0x14);
			dmb(oshst);
			writel(0x80, hsdt1 + 0x64);
			dmb(oshst);
			writel(0x8, hsdt1 + 0x64);
			dmb(oshst);
			writel(0x20, hsdt1 + 0x64);
			dmb(oshst);
			usleep_range(1000, 2000);
			dev_info(dev, "HSDT1 CRG: +0x64=0x%08x +0x190=0x%08x +0x194=0x%08x +0x300=0x%08x\n",
				 readl(hsdt1 + 0x64), readl(hsdt1 + 0x190),
				 readl(hsdt1 + 0x194), readl(hsdt1 + 0x300));
			iounmap(hsdt1);
		}
	}
	/* 8c. kphy SerDes table (27 entries, raw PHY 0xEE0A0000) — build350
	 * phy_init had it; turn_on dropped it. */
	{
		static const u32 kphy_tbl[][2] = {
			{0x00010000, 0x0ac8}, {0x800400ff, 0x0b0c},
			{0x00000000, 0x0b78}, {0x00001000, 0x1540},
			{0x022201ff, 0x1a1c}, {0x04440000, 0x1a18},
			{0x20180010, 0x1534},
			{0x00410018, 0x1a14}, {0x40410439, 0x1580},
			{0x00000557, 0x1588}, {0x26100030, 0x1530},
			{0x00000025, 0x1a10}, {0x0030a354, 0x1a04},
			{0xee001b7f, 0x152c}, {0x00011295, 0x1a20},
			{0x25a09104, 0x1564}, {0x00010053, 0x1548},
			{0x00002010, 0x1c04}, {0x0004e150, 0x15a0},
			{0x00e66177, 0x0a70}, {0x000136e1, 0x0a84},
			{0x26200780, 0x0a40}, {0x000000bb, 0x0a9c},
			{0x00000006, 0x1b10}, {0x0000000f, 0x1b18},
			{0x00000000, 0x1b54}, {0x00000600, 0x1b5c},
		};
		int ki;

		for (ki = 0; ki < ARRAY_SIZE(kphy_tbl); ki++)
			writel(kphy_tbl[ki][0], kpcie->phy_base + kphy_tbl[ki][1]);
		dmb(oshst);
		usleep_range(100, 200);
	}
	/* 9. ctrl POR_N deassert (bit7) */
	kirin9000c_ctrl_por_n_rst(kpcie, true);

	/* 9b. t_ref2perst: wait refclk stable before PERST release (vendor
	 * DTS t_ref2perst=<0xa410 0xb3b0> = 42-46ms). */
	usleep_range(42000, 46000);

	/* 10. PERST deassert (gpio1 pin14) — [build383] via GPIO API:
	 * gpiod_set_value routes through gpiochip (hiv500) + gpio-ranges
	 * (pinctrl) which muxes pin14 as GPIO, then sets DIR+DATA. Manual
	 * ioremap writes (build350-382) never muxed pin14, so ASM1064
	 * stayed in reset. */
	if (kpcie->reset_gpio)
		gpiod_set_value_cansleep(kpcie->reset_gpio, 1);
	dev_info(dev, "PERST deassert (gpio API)\n");

	/* 12. tcu/tbu reset deassert */
	kirin9000c_tcu_tbu_rst_gt(kpcie, true);
	/* 13. mem TRA (sp/tp) */
	kirin9000c_sp_tp_mem_tra(kpcie);
	/* 13b. port_phy_init tail: apb_CTRL+0x30 |= 0x4 (build350 did this;
	 * turn_on natural_cfg leaves bit2 clear). */
	{
		u32 tv = kirin9000c_apb_ctrl_readl(kpcie, 0x30);

		kirin9000c_apb_ctrl_writel(kpcie, (tv & ~8) | 4, 0x30);
		dmb(oshst);
	}

	/* 14. PIPE clk stable check (apb_phy STATE0 bit19) */
	{
		int i;
		u32 s0;

		for (i = 0; i < 100; i++) {
			s0 = kirin9000c_apb_phy_readl(kpcie, 0x400);
			if (!(s0 & BIT(19)))
				break;
			mdelay(1);
		}
		dev_info(dev, "PIPE clk stable: 0x%08x (%d)\n", s0, i);
		if (i >= 100) {
			dev_err(dev, "PIPE clk not stable\n");
			ret = -ETIMEDOUT;
			goto err;
		}
	}

	/* 14b. kphy FFE/TX equalizer cfg (9000S pcie-kport-phy-kphy.c
	 * kphy_phy_ffe_cfg) — Gen3 link needs TX deemphasis + FS/LF.
	 * Mainline port never had this; LTSSM stalls at Config.
	 * Lanenum.Wait (STATE0=0x8) without it. rtermk_v48 decides
	 * 6dB path vs V48 FS/LF. */
	{
		void __iomem *rphy = kpcie->phy_base;
		u32 rtermk;

		udelay(350);
		rtermk = (readl(rphy + 0x0a78) >> 8) & 1;
		if (rtermk) {
			writel(0x10002f00, rphy + 0x1550);
			writel(0x0b003400, rphy + 0x1554);
			writel(0x3f00, rphy + 0x1558);
			writel(0x76000, rphy + 0x1b44);
			writel(0xf3f, rphy + 0x1408);
		} else {
			writel(0xc2f, rphy + 0x1408);
		}
		dmb(oshst);
		dev_info(dev, "PHY FFE: rtermk=%d TXDEEMPH 0x1550=0x%08x LF_FS=0x%08x\n",
			 rtermk, readl(rphy + 0x1550), readl(rphy + 0x1408));
	}

	/* 15. PHY ready (PCS poweron bit7 + PLL lock) */
	{
		void __iomem *rphy = kpcie->phy_base;

		dev_info(dev, "PHY PCS: 0x1400=0x%08x (bit7 poweron %s) PLL 0xb70=0x%08x\n",
			 readl(rphy + 0x1400),
			 (readl(rphy + 0x1400) & BIT(7)) ? "SET" : "clear",
			 readl(rphy + 0xb70));
		dev_info(dev, "PHY stat0=0x%08x stat32=0x%08x MPLL=0x%08x\n",
			 readl(rphy + 0x2000 + 0x400),
			 readl(rphy + 0x2000 + 0x480),
			 readl(rphy + 0x2000 + 0x488));
	}

	/* 15b. sram doorbell (pmctrl+0x38c=0x10001, poll +0x394 bit0) —
	 * build350 phy_init had it after PIPE stable; powers PHY MCU SRAM
	 * domain (0xFA300000) and provides ~4.3s settle. */
	{
		void __iomem *pmc = ioremap(0xFFB81000, 0x1000);
		u32 sv = 0;
		int si;

		if (pmc) {
			writel(0x10001, pmc + 0x38c);
			dmb(oshst);
			for (si = 0; si < 100; si++) {
				sv = readl(pmc + 0x394);
				if (sv & 1)
					break;
				usleep_range(43000, 44000);
			}
			dev_info(dev, "phy0 sram_init_done: +0x394=0x%08x after %d polls\n",
				 sv, si);
			iounmap(pmc);
		}
	}
	usleep_range(1000, 2000);

	/* 16. rx term */
	kirin9000c_en_rx_term(kpcie);

	/* 17. NOC power exit idle (pmctrl doorbell, [RT build294]) */
	/* 17c. hsdt0 vendor-diff (build269: +0x0c=0x3fd6, +0x204=0x30) */
	{
		u32 hv;

		hv = readl(kpcie->crg_base + 0x0c);
		writel(0x3fd6, kpcie->crg_base + 0x0c);
		hv = readl(kpcie->crg_base + kpcie->pll_state_off);
		writel(0x30, kpcie->crg_base + kpcie->pll_state_off);
		dmb(oshst);
	}
	ret = kirin9000c_noc_power_jun(kpcie, true, dev);
	if (ret)
		goto err;
	/* 17b. [build378] peri_dvfs himask vote — pmctrl+0x000 bit1
	 * (core power OK) is a MASKED-write reg: bits[31:16] = write
	 * mask for bits[15:0]. Mainline writel(0x2) had mask=0 -> hw
	 * rejected. Vendor hw-peri-dvs.c chan_vote_flow (9000S/Hi36C0
	 * source, CONFIG_HW_PERI_DVS=y): himask_volt = 0x30000|volt to
	 * +0x000, himask_enable 0x10001 to +0x008, request BIT0 to
	 * +0x00c, poll +0x018 bit0, clear +0x014. chan0 = pvp_edc0,
	 * vote width 2, max level 3; vendor runtime +0x000=0x2 (volt2),
	 * +0x008=0xc001. */
	{
		void __iomem *pmc = kpcie->pmctrl_base;
		u32 pv;
		int pi;

		writel(0x30002, pmc + 0x000);	/* himask_volt(volt=2, shift 0) */
		dmb(oshst);
		writel(0x10001, pmc + 0x008);	/* himask_enable(chan0 valid) */
		dmb(oshst);
		writel(0x10001, pmc + 0x024);	/* irq_cpt_bp bypass enable */
		dmb(oshst);
		writel(0x1, pmc + 0x00c);	/* request BIT0 */
		dmb(oshst);
		for (pi = 0; pi < 1000; pi++) {
			pv = readl(pmc + 0x018);
			if (pv & 0x1)
				break;
			udelay(1);
		}
		writel(0x1, pmc + 0x014);	/* clear irq */
		dmb(oshst);
		dev_info(dev, "peri_dvfs vote: +0x000=0x%08x +0x008=0x%08x +0x018=0x%08x (irq@%d)\n",
			 readl(pmc + 0x000), readl(pmc + 0x008),
			 readl(pmc + 0x018), pi);
	}

	/* 18. DBI EP split clear — [build354] moved AFTER TBU connect:
	 * build353 put it before TBU -> DBI not mapped -> SError on first
	 * DBI read. build350 (working) does dbi_ep_splt after TBU. */
	/* (see step 19c below) */

	/* 19. SMMU init: mem_unsec + tbu_bypass ONLY (bypass path, see 19b) */
	{
		struct arm_smccc_res res;

		arm_smccc_smc(0xC400006F, (0 << 16) | KIRIN_FFA_DST_ID, 0,
			      0xc3002702, kpcie->rc_id, 0, 0, 0, &res);
		arm_smccc_smc(0xC400006F, (0 << 16) | KIRIN_FFA_DST_ID, 0,
			      0xc3002700, kpcie->rc_id, 0, 0, 0, &res);
		dev_info(dev, "SMMU FFA: mem_unsec/tbu_bypass done (bypass)\n");
	}

	/* 19a. vendor turn_on step 25: apb_phy+0x9c |= 0x400, then NOC
	 * re-poke (step 26). [build367] step 25 was LOST in the turn_on
	 * port (build351+): build350's comment "without it DBI stays
	 * tie-off all-FF" — every build351-366 SError traced to this
	 * missing APB PHY enable. build350 (on-target DBI 0x36b019e5)
	 * order: 0x209c|=0x400 -> re-poke -> dbi_ep_splt -> TCU -> TBU
	 * -> DBI. */
	{
		u32 pv = readl(kpcie->phy_base + 0x2000 + 0x9c);

		writel(pv | 0x400, kpcie->phy_base + 0x2000 + 0x9c);
		dmb(oshst);
	}
	ret = kirin9000c_noc_power_jun(kpcie, true, dev);
	if (ret)
		goto err;
	/* vendor turn_on step 27: apb_phy+0x78 &= ~1 (dbi_ep_splt),
	 * before TBU connect (build350 position). */
	kirin9000c_en_dbi_ep_splt(kpcie);
	{
		u32 pv = kirin9000c_apb_phy_readl(kpcie, 0x78);

		kirin9000c_apb_phy_writel(kpcie, pv & ~1u, 0x78);
	}

	/* 19b. [build390] W515X = SMMU BYPASS path: 9000S pcie-jun.c
	 * is_smmu_bypass() = !(CONFIG_MM_IOMMU_DMA && dts iommus) = true
	 * (vendor cfg has MM_IOMMU_DMA=y, W515X DTS has no iommus prop).
	 * Vendor does mem_unsec + tbu_bypass FFA and NOTHING else — no
	 * tcuctl, no TCU power, no TBU EN_REQ handshake. The old connect
	 * block here left the TBU half-connected ("TBU connect: +0x04=0x0
	 * after 101" = EN_ACK never set) -> endpoint DMA/MSI dropped ->
	 * AHCI IDENTIFY timeout. Bypass mode: no TBU/TCU writes at all. */
	{
		void __iomem *tbu = ioremap(kpcie->tbu_phys, 0x2000);

		if (tbu) {
			dev_info(dev, "TBU bypass (read-only): +0x00=0x%08x +0x04=0x%08x\n",
				 readl(tbu), readl(tbu + 4));
			iounmap(tbu);
		}
	}

	/* 19c. DBI read path — [build361] 50ms settle after TBU, NOC
	 * re-poke (drift fix, AGENTS #74), then config_enable_dbi hold
	 * (build359) and raw DBI read. dbi_ep_splt moved to 19a (vendor
	 * step 27 before TBU, build350 position). */
	msleep(50);
	/* [build357] NOC re-poke right before DBI access — build236:
	 * +0x384 (IDLE) drifts back (bit9 re-set) after TCU/TBU, NOC goes
	 * idle and DBI reads SError. Vendor re-pokes pmctrl+0x380 before
	 * DBI (AGENTS #74). This was the missing piece in 355/356. */
	ret = kirin9000c_noc_power_jun(kpcie, true, dev);
	if (ret)
		goto err;
	/* [build356] restore APP_DBI_RO_WR_DISABLE (CTRL1 bit22) clear —
	 * build354 dropped it with the build273 block; without it DBI
	 * reads/writes are blocked -> SError (build340: RO_WR_DISABLE
	 * gates DBI region access). */
	{
		u32 c1 = kirin9000c_apb_ctrl_readl(kpcie, 0x04);

		kirin9000c_apb_ctrl_writel(kpcie, c1 & ~(1u << 22), 0x04);
		dmb(oshst);
	}
	{
		void __iomem *dbi = pci->dbi_base;
		u32 dv;

		/* [build368] build350 exact DBI-read path: dbi_sb_read=true ->
		 * dbi_enable(true) sets ONLY CTRL1 bit21 (read sideband), raw
		 * read, then toggle off. build359's config_enable_dbi wrote
		 * CTRL0+CTRL1 (WRITE+read sideband) — build350 never set
		 * CTRL0 bit21; the extra write sideband was never on-target
		 * verified and correlates with the SError. */
		kpcie->dbi_sb_read = true;
		kirin9000c_dbi_enable(kpcie, true);
		usleep_range(10, 20);
		dv = readl(dbi + 0x00);
		dev_info(dev, "DBI after TBU+splt: +0x00=0x%08x (want 0x36b019e5)\n", dv);
		kirin9000c_dbi_enable(kpcie, false);
		kpcie->dbi_sb_read = false;
	}
	/* [build392] build413 manual config ATU removed — framework
	 * (dw_child_pcie_ops) handles config ATU per-access. */
	/* 19d. [build379 diag] DBI PCIe cap region (0x70-0xb0) + LNKCTL2
	 * writeback — core power (pmctrl bit1) now set via himask vote;
	 * check if cap regs initialized (was 0xffffffff in build374). */
	{
		void __iomem *dbi = pci->dbi_base;
		int ci;
		u32 lc2;

		kpcie->dbi_sb_read = true;
		kirin9000c_dbi_enable(kpcie, true);
		for (ci = 0x70; ci <= 0xb0; ci += 4)
			dev_info(dev, "DBI cap +0x%03x = 0x%08x\n", ci,
				 kirin9000c_read_dbi(pci, dbi, ci, 4));
		lc2 = kirin9000c_read_dbi(pci, dbi, 0xa0, 4);
		dev_info(dev, "LNKCTL2 before=0x%08x (speed=%u)\n", lc2, lc2 & 0x3);
		kirin9000c_write_dbi(pci, dbi, 0xa0, 4, (lc2 & ~0x3) | 3);
		lc2 = kirin9000c_read_dbi(pci, dbi, 0xa0, 4);
		dev_info(dev, "LNKCTL2 after=0x%08x (speed=%u)\n", lc2, lc2 & 0x3);
		kirin9000c_dbi_enable(kpcie, false);
		kpcie->dbi_sb_read = false;
	}

	/* 19e. [build380 diag] endpoint presence: PERST gpio state.
	 * [build420] ECAM bus1 read (0xf8400000 bare readl) REMOVED —
	 * build419 proved ANY bare config-domain read kills DBI: DBI cap
	 * reads live through 7.97, LNKCTL2 cur all-FF right after the
	 * ECAM bus1 read at 8.03. Same killer as the ECAM direct read. */
	{
		void __iomem *gpio1 = ioremap(0xff806000, 0x1000);
		void __iomem *dbi = pci->dbi_base;
		u32 lc2;

		if (gpio1) {
			dev_info(dev, "PERST gpio1 +0x40=0x%08x +0x04=0x%08x\n",
				 readl(gpio1 + 0x40), readl(gpio1 + 0x04));
			iounmap(gpio1);
		}
		kpcie->dbi_sb_read = true;
		kirin9000c_dbi_enable(kpcie, true);
		lc2 = kirin9000c_read_dbi(pci, dbi, 0xa0, 4);
		dev_info(dev, "LNKCTL2 cur=0x%08x (vendor 0x1e0043) diff=0x%08x\n",
			 lc2, lc2 ^ 0x001e0043);
		/* [build417] LNKCTL2 write (0xa0 vendor bits 0x1e0000) is the
		 * prime suspect for killing DBI: build416 shows DBI live at
		 * ATU cfg0 (7.843) and all-FF at LNKCTL2 cur (8.052) inside
		 * turn_on. Disable the write to test. */
		kirin9000c_dbi_enable(kpcie, false);
		kpcie->dbi_sb_read = false;
	}

	/* 20. l1ss fixup + ctrl ffe (DBI cfg) */
	kirin9000c_l1ss_fixup(kpcie);
	{
		void __iomem *dbi = pci->dbi_base;
		u32 v;
		int di;

		kpcie->dbi_sb_read = false;
		kirin9000c_dbi_enable(kpcie, true);
		writel(0xfcf, dbi + 0x894);
		for (di = 0; di < 0xb; di++) {
			writel(di, dbi + 0x89c);
			dmb(oshst);
			(void)readl(dbi + 0x898);
		}
		v = readl(dbi + 0x164);
		writel((v & ~0xf) | 0x4, dbi + 0x164);
		dmb(oshst);
		dev_info(dev, "DBI cfg: +0x894=0x%08x +0x898=0x%08x +0x164=0x%08x\n",
			 readl(dbi + 0x894), readl(dbi + 0x898),
			 readl(dbi + 0x164));
		kirin9000c_dbi_enable(kpcie, false);
	}

	usleep_range(1000, 2000);
	return 0;

err:
	clk_bulk_disable_unprepare(KIRIN9000C_NUM_CLKS, kpcie->clks);
	return ret;
}

/* [build427] minimal safe map_bus — config TLP routing is done by
 * region 1 (0x300200) programmed in host_init tail (vendor layout).
 * build426 had restore/dump blocks here: config reads corrupted the
 * static `tried` flag -> infinite re-run loop. Keep it clean. */
static void __iomem *kirin9000c_pci_map_bus(struct pci_bus *bus,
					    unsigned int devfn, int where)
{
	struct dw_pcie_rp *pp = bus->sysdata;

	struct dw_pcie *pci;

	if (!pp)
		return NULL;
	pci = to_dw_pcie_from_pp(pp);

	/* [build387] ref pcie-al.c / dw_pcie_own_conf_map_bus: DWC core
	 * does NOT filter root-bus dev>0, and root config must come from
	 * DBI (not the ATU window). Root: dev0 -> DBI, dev>0 -> NULL.
	 * Child (bus1): config ATU region 1 (TGT bus1 dev0), devfn offset
	 * so dev1+ miss (no phantom ASM1064). */
	if (bus->number == 0) {
		if (PCI_SLOT(devfn) > 0)
			return NULL;
		return pci->dbi_base + where;
	}
	if (!pp->va_cfg0_base)
		return NULL;

	return pp->va_cfg0_base + (devfn << 12) + where;
}

static int kirin9000c_pci_read_cfg(struct pci_bus *bus, unsigned int devfn,
				   int where, int size, u32 *val)
{
	struct dw_pcie_rp *pp = bus->sysdata;
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	int ret = pci_generic_config_read(bus, devfn, where, size, val);

	if (where < 0x10) {
		static int kc_cnt;
		if (kc_cnt < 6)
			dev_info(pci->dev, "cfg rd bus%d dev%u fn%u off0x%x = 0x%08x\n",
				 bus->number, PCI_SLOT(devfn), PCI_FUNC(devfn),
				 where, *val);
		kc_cnt++;
	}

	return ret;
}

static int kirin9000c_pci_write_cfg(struct pci_bus *bus, unsigned int devfn,
				    int where, int size, u32 val)
{
	return pci_generic_config_write(bus, devfn, where, size, val);
}

static struct pci_ops kirin9000c_pci_ops = {
	.map_bus = kirin9000c_pci_map_bus,
	.read = kirin9000c_pci_read_cfg,
	.write = kirin9000c_pci_write_cfg,
};

static int kirin9000c_pcie_host_init(struct dw_pcie_rp *pp)
{
	/* [build401] ECAM + per-access ATU (DWC child ops pattern).
	 * [build402] ensure bridge->sysdata = pp (map_bus relies on it;
	 * build401 NULL-deref at pp->va_cfg0_base suggests sysdata was
	 * lost between DWC's host_get_resources and scan). */
	pp->bridge->ops = &kirin9000c_pci_ops;
	pp->bridge->sysdata = pp;
	/* [build392] do NOT override child_ops — the framework's
	 * dw_child_pcie_ops handles child config via per-access ATU and
	 * enables dw_pcie_iatu_setup (mem windows from ranges). This is the
	 * vendor (9000S pcie-kport) architecture: vendor never overrides
	 * child_ops. The custom static-ECAM child path broke PCIe1. */
	dev_info(to_dw_pcie_from_pp(pp)->dev,
		 "host_init: bridge->sysdata=%px va_cfg0=%px cfg0_base=0x%llx\n",
		 pp->bridge->sysdata, pp->va_cfg0_base, (u64)pp->cfg0_base);

	/* [build392] arm the MEM outbound ATU window BEFORE the pci scan
	 * (post_init runs after the scan — nvme probes during the scan and
	 * failed ENODEV on BAR0; needed a rescan after post_init armed it). */
	kirin9000c_pcie_setup_outbound_atu(to_dw_pcie_from_pp(pp));

	/* [build392] endpoint (MAXIO NVMe) needs a few seconds after link-up
	 * for its controller to boot before BAR0 answers. On the deferred
	 * retry path the link is already up when host_init runs (start_link
	 * gets skipped), so the settle must live here, not only in
	 * start_link. */
	if (dw_pcie_link_up(to_dw_pcie_from_pp(pp)))
		msleep(3000);
	return 0;
}

/* [build345] 7.2 framework start_link ops — runs after dw_pcie_setup_rc
 * (host.c:651), same position as 9000S establish_link's LTSSM enable. */
static int kirin9000c_pcie_start_link(struct dw_pcie *pci)
{
	struct kirin9000c_pcie *kpcie =
		container_of(pci, struct kirin9000c_pcie, pci);

	/* [9000S src pcie-kport-common.c:795-803 + 9000C disasm 0x1692d74]
	 * establish_link calls pcie_set_clkreq_high: apb CTRL22 (0x58)
	 * |= 0x1 (CLKREQ# out high, enable link clock request) before
	 * LTSSM enable. natural_cfg cleared it earlier — restore here. */
	{
		u32 v = readl(kpcie->apb_base + 0x58);

		writel(v | 0x1, kpcie->apb_base + 0x58);
		dmb(oshst);
	}
	/* [build347] diag: LTSSM enable (CTRL7 bit11) write + readback.
	 * STATE4=0x00880000 & 0x3F = 0 (LTSSM_PWROFF) means training never
	 * started — check the enable bit sticks. */
	{
		u32 c7 = readl(kpcie->apb_base + 0x1c);

		dev_info(pci->dev, "CTRL7(0x1c) before LTSSM: 0x%08x\n", c7);
		kirin9000c_pcie_ltssm_enable(kpcie);
		usleep_range(1000, 2000);
		dev_info(pci->dev, "CTRL7(0x1c) after LTSSM:  0x%08x\n",
			 readl(kpcie->apb_base + 0x1c));
	}
	usleep_range(100000, 110000);
	/* [build348] diag: STATE4 sampled over 1s — detect if LTSSM is
	 * progressing (0x00880000 might be a mid-training state, not PWROFF) */
	{
		int si;
		u32 s4 = 0;

		for (si = 0; si < 10; si++) {
			s4 = readl(kpcie->apb_base + 0x410);
			dev_info(pci->dev, "STATE4[%d]=0x%08x (mask 0x3f=0x%x)\n",
				 si, s4, s4 & 0x3f);
			usleep_range(100000, 110000);
		}
	}
	dev_info(pci->dev, "STATE0(0x400)=0x%08x (linkup bits 0x8020 %s)\n",
		 readl(kpcie->apb_base + 0x400),
		 (readl(kpcie->apb_base + 0x400) & 0x8020) == 0x8020 ?
		 "SET" : "clear");
	/* [build374 diag] STATE0 time series (100ms) — confirm the
	 * Config.Lanenum.Wait stall is real and static, not transient.
	 * Also LNKCTL2 writeback test + PHY stat0. */
	{
		int si;
		u32 lc2;

		for (si = 0; si < 5; si++) {
			dev_info(pci->dev, "LTSSM t%d: STATE0=0x%08x STATE4=0x%08x\n",
				 si, readl(kpcie->apb_base + 0x400),
				 readl(kpcie->apb_base + 0x410));
			usleep_range(100000, 110000);
		}
		lc2 = kirin9000c_read_dbi(pci, pci->dbi_base, 0x70 + 0x30, 4);
		dev_info(pci->dev, "LNKCTL2 before=0x%08x (speed=%u)\n", lc2, lc2 & 0x3);
		kirin9000c_write_dbi(pci, pci->dbi_base, 0x70 + 0x30, 4, (lc2 & ~0x3) | 3);
		lc2 = kirin9000c_read_dbi(pci, pci->dbi_base, 0x70 + 0x30, 4);
		dev_info(pci->dev, "LNKCTL2 after=0x%08x (speed=%u)\n", lc2, lc2 & 0x3);
		dev_info(pci->dev, "PHY stat0=0x%08x stat32=0x%08x PIPE=0x%08x\n",
			 readl(kpcie->phy_base + 0x2400),
			 readl(kpcie->phy_base + 0x2480),
			 readl(kpcie->phy_base + 0x2000 + 0x400));
	}
	/* [build393] keep DBI/config sideband open for the ECAM scan that
	 * follows start_link: config reads (0xf8400000) need apb CTRL0+CTRL1
	 * 0x200000 held (build359 lesson, AGENTS #372). host_init closed it
	 * at the L1SS fixup tail; build392 scanned with sideband closed and
	 * every config read returned 0xffffffff (bus0 root port never
	 * enumerated, no devices). */
	{
		u32 c0 = readl(kpcie->apb_base + PCIE_APB_CTRL0);
		u32 c1 = readl(kpcie->apb_base + PCIE_APB_CTRL1);

		/* [build421] vendor kernel (5.10.97-38, USB boot, PCIe working:
		 * 0x19e5:0x36b0 root + 0x1b21:0x1064 ASM1064 + SATA up) has
		 * apb CTRL1 = 0x00a00000 = bit21 + bit23 (0x800000), mainline
		 * only bit21. bit23 is the config-domain enable candidate. */
		writel(c0 | PCIE_APB_DBI_ENABLE, kpcie->apb_base + PCIE_APB_CTRL0);
		writel(c1 | PCIE_APB_DBI_ENABLE | 0x800000,
		       kpcie->apb_base + PCIE_APB_CTRL1);
		dmb(oshst);
		dev_info(pci->dev, "sideband CTRL0=0x%08x CTRL1=0x%08x (kept for scan)\n",
			 readl(kpcie->apb_base + PCIE_APB_CTRL0),
			 readl(kpcie->apb_base + PCIE_APB_CTRL1));
	}
	/* [build392] manual config/mem ATU blocks REMOVED — with framework
	 * child_ops (dw_child_pcie_ops) the framework's dw_pcie_iatu_setup
	 * programs the ATU from bridge windows (vendor architecture). The
	 * hand-rolled static regions broke PCIe1's child config. */
	/* [build384] Type1 MEM_BASE/MEM_LIMIT (0x20) — dw_pcie_setup_rc
	 * leaves it 0 when child_ops is custom (no dw_pcie_iatu_setup), so
	 * the RC bridge rejects CPU MEM TLPs (0xffffffff). Vendor UEFI set
	 * it (config-*.bin cmd=0x0507 + mem window). Window f8500000-
	 * fa1fffff: low16=0xf850, high16=0xfa1f. */
	{
		void __iomem *dbi = pci->dbi_base;
		u32 v = readl(dbi + 0x20);

		writel((v & 0xff000000) | kpcie->type1_mem,
		       dbi + 0x20);
		dmb(oshst);
		dev_info(pci->dev, "Type1 0x20: 0x%08x -> 0x%08x (mem_base 0x%08x limit 0x%08x)\n",
			 v, readl(dbi + 0x20), kpcie->mem_atu_base,
			 kpcie->mem_atu_limit);
	}
	/* [build392] cold-boot PCIe1 LTSSM stalls on the first attempt
	 * (PHY/endpoint still settling); the link trains on a later re-arm
	 * (manual bind after boot worked). Re-arm LTSSM + poll here so the
	 * framework's dw_pcie_wait_for_link() sees the link up. */
	{
		int lk;

		for (lk = 0; lk < 20; lk++) {
			if (dw_pcie_link_up(pci))
				break;
			kirin9000c_pcie_ltssm_enable(kpcie);
			msleep(500);
		}
		/* [build392] endpoint needs settle time after link-up before
		 * its BAR0 answers (MAXIO NVMe boots its firmware); probing
		 * ~100ms after link-up failed ENODEV, a later rescan works. */
		if (dw_pcie_link_up(pci))
			msleep(3000);
		dev_info(pci->dev, "start_link: link_up=%d after %d re-arms\n",
			 dw_pcie_link_up(pci), lk);
	}
	return 0;
}

static bool kirin9000c_pcie_link_up(struct dw_pcie *pci)
{
	struct kirin9000c_pcie *kpcie =
		container_of(pci, struct kirin9000c_pcie, pci);
	u32 val;

	/* [9000S src pcie-kport.c:1076-1090] link-up = apb CTRL STATE0
	 * (0x400) PCIE_LINKUP_ENABLE (0x8020 = bit15|bit5), NOT the DBI
	 * LTSSM reg (0x70) — 9000C reports LTSSM UNKNOWN via DBI. */
	val = readl(kpcie->apb_base + 0x400);
	return (val & 0x8020) == 0x8020;
}

static const struct dw_pcie_ops kirin9000c_dw_pcie_ops = {
	.read_dbi = kirin9000c_read_dbi,
	.write_dbi = kirin9000c_write_dbi,
	.link_up = kirin9000c_pcie_link_up,
	.start_link = kirin9000c_pcie_start_link,
};

static const struct dw_pcie_host_ops kirin9000c_pcie_host_ops = {
	.init = kirin9000c_pcie_host_init,
	.post_init = kirin9000c_pcie_post_init,
};

static int kirin9000c_pcie_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct kirin9000c_pcie *kpcie;
	struct dw_pcie *pci;
	int ret;

	kpcie = devm_kzalloc(dev, sizeof(*kpcie), GFP_KERNEL);
	if (!kpcie)
		return -ENOMEM;

	pci = &kpcie->pci;
	pci->dev = dev;
	pci->ops = &kirin9000c_dw_pcie_ops;
	pci->pp.ops = &kirin9000c_pcie_host_ops;

	pci->dbi_base = devm_platform_ioremap_resource_byname(pdev, "dbi");
	if (IS_ERR(pci->dbi_base))
		return PTR_ERR(pci->dbi_base);

	/* [build383] PERST via GPIO API (pcie-kirin.c / 9000S perst_from_gpio
	 * mode): gpiod routes through gpio-ranges to pinctrl, muxing pin14
	 * as GPIO. Manual ioremap writes failed (pin14 mux unconfigured). */
	kpcie->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_LOW);
	if (IS_ERR(kpcie->reset_gpio))
		return PTR_ERR(kpcie->reset_gpio);

	{
		u32 iatu_offset;

		/*
		 * [9000S src pcie-designware.c:562] DWC default atu_base =
		 * dbi_base + DEFAULT_DBI_ATU_OFFSET (0x300000). The DTS
		 * "iatu_base_offset" (0x2ffffc) is the oal_pcie (non-DWC)
		 * ATU offset — using it here made dw_pcie_iatu_detect read
		 * the unpowered 0x2ffffc region (SError). Let the framework
		 * keep its 0x300000 default.
		 */
		if (!of_property_read_u32(dev->of_node, "iatu_base_offset",
					  &iatu_offset))
			dev_info(dev, "DTS iatu_base_offset=0x%x (ignored, DWC uses 0x300000)\n",
				 iatu_offset);
		pci->atu_size = SZ_4K;
	}

	kpcie->apb_base = devm_platform_ioremap_resource_byname(pdev, "apb");
	if (IS_ERR(kpcie->apb_base))
		return PTR_ERR(kpcie->apb_base);

	kpcie->phy_base = devm_platform_ioremap_resource_byname(pdev, "phy");
	if (IS_ERR(kpcie->phy_base))
		return PTR_ERR(kpcie->phy_base);

	kpcie->clks[0].id = "pcie_aux";
	kpcie->clks[1].id = "pcie_apb_phy";
	kpcie->clks[2].id = "pcie_apb_sys";
	kpcie->clks[3].id = "pcie_aclk";
	kpcie->clks[4].id = "pcie_tcu_clk";
	kpcie->clks[5].id = "pcie_tbu_clk";
	kpcie->clks[6].id = "pcie_refclk";

	ret = devm_clk_bulk_get(dev, KIRIN9000C_NUM_CLKS, kpcie->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get clocks\n");

	kpcie->reset = devm_reset_control_get_optional_exclusive(dev, NULL);
	if (IS_ERR(kpcie->reset))
		return dev_err_probe(dev, PTR_ERR(kpcie->reset),
				     "failed to get reset\n");

	platform_set_drvdata(pdev, kpcie);
	INIT_DELAYED_WORK(&kpcie->rescan_work, kirin9000c_rescan_work);

	/*
	 * [build351] Vendor-style base maps for the official turn_on
	 * helpers: crg (hsdt0 0xEE262000), pll (fnpll 0xEE263000),
	 * sctrl (0xFB21B000), pmctrl (0xFFB81000). pmctrl is read-only
	 * status for NOC power (0x380/0x384); core-power OK (+0x000)
	 * stays firmware-set ([RT] #84).
	 */
	kpcie->crg_base = ioremap(0xEE262000, 0x1000);
	kpcie->pll_base = ioremap(0xEE263000, 0x1000);
	kpcie->sctrl_base = ioremap(0xFB21B000, 0x1000);
	kpcie->pmctrl_base = ioremap(0xFFB81000, 0x1000);

	/* [build392] rc-id from DTS (both nodes carry it); per-RC params
	 * from 9000S pcie-jun.c rc_id branches. rc0 = unchanged PCIe0
	 * constants; rc1 = PCIe1 (NVMe on pci@edc00000). */
	if (of_property_read_u32(dev->of_node, "rc-id", &kpcie->rc_id))
		kpcie->rc_id = 0;
	if (kpcie->rc_id == 1) {
		kpcie->rst_mask = 0x22f000a;	/* POR_N bit21|asyncbrg bit1|tcu bit3|tbu bit25|MCU 0xF0000 */
		kpcie->asyncbrg_bit = 0x2;
		kpcie->por_n_bit = 0x200000;
		kpcie->noc_mask = 0x04000000;	/* NOC_PCIE1_POWER_MASK bit26 */
		kpcie->noc_val = 0x400;		/* NOC_PCIE1_POWER bit10 */
		kpcie->pciectrl_off = 0x304;
		kpcie->refgate_reg = 0x04;
		kpcie->phyref_bit = 0x10;
		kpcie->iogate_bit = 0x20;
		kpcie->hpdeb_reg = 0x00;
		kpcie->hpdeb_val = 0xc0;
		kpcie->tbu_phys = 0xEE180000;
		kpcie->pll_state_off = 0x208;
		kpcie->splt_set = true;		/* rc1 SETS DBI_EP_SPLT bit0 */
		kpcie->cfg_atu_base = 0xea000000;
		kpcie->cfg_atu_limit = 0xea00ffff;
		kpcie->mem_atu_base = 0xea100000;
		kpcie->mem_atu_limit = 0xedbfffff;
		kpcie->mem_atu_tgt = 0xea100000;
		kpcie->type1_mem = 0xedbfea10;
	} else {
		kpcie->rst_mask = 0x02e003fe;
		kpcie->asyncbrg_bit = 0x10;
		kpcie->por_n_bit = 0x80;
		kpcie->noc_mask = 0x02000000;
		kpcie->noc_val = 0x200;
		kpcie->pciectrl_off = 0x300;
		kpcie->refgate_reg = 0x14;
		kpcie->phyref_bit = 0x40;
		kpcie->iogate_bit = 0x80;
		kpcie->hpdeb_reg = 0x10;
		kpcie->hpdeb_val = 0x6;
		kpcie->tbu_phys = 0xEE080000;
		kpcie->pll_state_off = 0x204;
		kpcie->splt_set = false;
		kpcie->cfg_atu_base = 0xf8400000;
		kpcie->cfg_atu_limit = 0xf840ffff;
		kpcie->mem_atu_base = 0xf8500000;
		kpcie->mem_atu_limit = 0xfa1fffff;
		kpcie->mem_atu_tgt = 0xf8500000;
		kpcie->type1_mem = 0xfa1ff850;
	}
	if (!kpcie->crg_base || !kpcie->pll_base || !kpcie->sctrl_base ||
	    !kpcie->pmctrl_base) {
		dev_err(dev, "failed to ioremap vendor bases\n");
		return -ENOMEM;
	}

	/*
	 * [build341] Preset iATU windows: 9000C iATU regs (dbi+0x300000)
	 * only map after link-up; dw_pcie_iatu_detect reads all-FF pre-link
	 * and would report 0 regions. 9000S (5.10) never detects — it
	 * configures ATU directly after power-on. 8 ob + 8 ib windows is
	 * the DWC default (pcie-designware.c:987 sets both from detect;
	 * DEFAULT region_align = SZ_1M via min from LIMIT write).
	 */
	pci->num_ob_windows = 8;
	pci->num_ib_windows = 8;
	pci->region_align = SZ_1M;
	pci->region_limit = (SZ_4G - 1) | (0xfULL << 32);

	/* [build351] official vendor turn_on sequence (replaces pre_init) */
	ret = kirin9000c_pcie_turn_on(kpcie);
	if (ret)
		return ret;

	/*
	 * [build354] build273 DBI cfg block removed — turn_on step 20 does
	 * the same (0x890 &= ~1, 0x894 = 0xfcf, 0x89c/0x898 loop, 0x164
	 * TX_PRESET). The old block's ATU diag (readl dbi+0x300000) fired
	 * an async SError in the build353 timing (0x300000 unmapped before
	 * link-up) — removed to avoid the duplicate/unsafe access.
	 */
	/* [build390] MSI chained IRQ on vendor's line: pcie-kport uses
	 * platform_get_irq(pdev, IRQ_MSI=1) = interrupts index 1 (INTb,
	 * SPI 94). Framework fallback picks index 0 (INTa) — wrong line,
	 * and it would also occupy the legacy INTa line. */
	ret = platform_get_irq(pdev, 1);
	if (ret > 0)
		pci->pp.msi_irq[0] = ret;
	else
		dev_warn(dev, "MSI irq index 1 unavailable (%d)\n", ret);

	/* [build392] PCIe1 PHY not ready at cold boot -> link never trains
	 * on the first attempt, but a later re-probe works. Convert the
	 * framework's link-up timeout into EPROBE_DEFER so the driver core
	 * retries automatically once the PHY has settled (same effect as a
	 * manual bind). */
	ret = dw_pcie_host_init(&pci->pp);
	if (ret == -ETIMEDOUT)
		return -EPROBE_DEFER;
	return ret;
}

static void kirin9000c_pcie_remove(struct platform_device *pdev)
{
	struct kirin9000c_pcie *kpcie = platform_get_drvdata(pdev);

	dw_pcie_host_deinit(&kpcie->pci.pp);
	reset_control_assert(kpcie->reset);
	clk_bulk_disable_unprepare(KIRIN9000C_NUM_CLKS, kpcie->clks);
}

static const struct of_device_id kirin9000c_pcie_of_match[] = {
	{ .compatible = "pcie-kport,rc" },
	{ /* sentinel */ }
};

static struct platform_driver kirin9000c_pcie_driver = {
	.probe  = kirin9000c_pcie_probe,
	.remove = kirin9000c_pcie_remove,
	.driver = {
		.name = "kirin9000c-pcie",
		.of_match_table = kirin9000c_pcie_of_match,
	},
};
builtin_platform_driver(kirin9000c_pcie_driver);

/*
 * [RT 2026-08-17] EBS 时序诊断: pmctrl (0xFFB81000) +0x000/+0x008
 * (PCIe 核心电源 OK, LPM3/ATF 设置) 在 probe (2.8s) 读到 0x0 —
 * vendor boot 是 0x2/0xc001。本 initcall 在最早期 (EBS 后 ~1s)
 * 读 + 尝试写, 确认掉电是 EBS 瞬间还是渐进, 以及早期写是否有效。
 */
static int __init kirin9000c_pcie_early_pmctrl_probe(void)
{
	void __iomem *pmc;
	u32 v0, v8, w0, w8;

	pr_emerg("kirin9000c EBS-early: entering (t=%llu)\n",
		(unsigned long long)local_clock());
	pmc = early_ioremap(0xFFB81000, 0x1000);	if (!pmc) {
		pr_emerg("kirin9000c EBS-early: ioremap FAILED\n");
		return 0;
	}
	v0 = readl(pmc + 0x000);
	v8 = readl(pmc + 0x008);
	pr_emerg("kirin9000c EBS-early: pmctrl +0x000=0x%08x +0x008=0x%08x (vendor 0x2/0xc001)\n",
		v0, v8);
	writel(v0 | 0x2, pmc + 0x000);
	writel(v8 | 0x1, pmc + 0x008);
	dmb(oshst);
	usleep_range(1000, 2000);
	w0 = readl(pmc + 0x000);
	w8 = readl(pmc + 0x008);
	pr_emerg("kirin9000c EBS-early: after write +0x000=0x%08x +0x008=0x%08x\n",
		w0, w8);
	/* doorbell: 写 bit25 + 轮询 bit9 (build294 语义), 早期时序 */
	writel(0x02000000, pmc + 0x380);
	dmb(oshst);
	usleep_range(1000, 2000);
	pr_emerg("kirin9000c EBS-early: +0x380=0x%08x +0x384=0x%08x\n",
		readl(pmc + 0x380), readl(pmc + 0x384));
	early_iounmap(pmc, 0x1000);
	return 0;
}
early_initcall(kirin9000c_pcie_early_pmctrl_probe);
