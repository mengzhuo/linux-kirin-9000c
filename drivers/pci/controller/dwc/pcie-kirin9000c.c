// SPDX-License-Identifier: GPL-2.0
/*
 * PCIe host controller driver for HiSilicon Kirin 9000C (DWC-based)
 *
 * Based on pcie-kirin.c (Kirin 960) PHY init pattern.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/pci.h>
#include <linux/platform_device.h>
#include <linux/reset.h>
#include <linux/arm-smccc.h>

#include "pcie-designware.h"
#include "../../pci.h"			/* PCIE_TLP_TYPE_MEM_RDWR */

#define KIRIN9000C_NUM_CLKS	7

/* APB control registers */
#define PCIE_APB_CTRL0			0x000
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
	struct clk_bulk_data		clks[KIRIN9000C_NUM_CLKS];
	struct reset_control		*reset;
	struct kirin9000c_pcie_phy	*phy;
};

static void kirin9000c_dbi_enable(struct kirin9000c_pcie *kpcie, bool on)
{
	u32 val = readl(kpcie->apb_base + PCIE_APB_CTRL0);

	if (on)
		val |= PCIE_APB_DBI_ENABLE;
	else
		val &= ~PCIE_APB_DBI_ENABLE;

	writel(val, kpcie->apb_base + PCIE_APB_CTRL0);
}

static u32 kirin9000c_read_dbi(struct dw_pcie *pci, void __iomem *base,
			       u32 reg, size_t size)
{
	struct kirin9000c_pcie *kpcie =
		container_of(pci, struct kirin9000c_pcie, pci);
	u32 val;

	kirin9000c_dbi_enable(kpcie, true);
	dw_pcie_read(base + reg, size, &val);
	kirin9000c_dbi_enable(kpcie, false);

	return val;
}

static void kirin9000c_write_dbi(struct dw_pcie *pci, void __iomem *base,
				 u32 reg, size_t size, u32 val)
{
	struct kirin9000c_pcie *kpcie =
		container_of(pci, struct kirin9000c_pcie, pci);

	kirin9000c_dbi_enable(kpcie, true);
	dw_pcie_write(base + reg, size, val);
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

/*
 * -------------------------------------------------------------------------
 * Shared vendor-verified poke helpers (build309-doc).
 *
 * Each helper encapsulates a register sequence whose VALUES come from
 * vendor runtime ground truth ([RT] = live dump / on-target build), NOT
 * from decompile guesses. The inline pokes in the probe path below are
 * authoritative today (known-good anchor build294); these helpers are the
 * documented reference copies for consolidation. DO NOT change values
 * without a new [RT] measurement — see AGENTS.md "证据层级规则".
 * -------------------------------------------------------------------------
 */

/*
 * [RT] vendor-kernel/live-dump/hsdt0.txt (build220, vendor 5.10.97-38):
 * working gate STAT A(+0x08)=0x2fc6, B(+0x18)=0x0d3e. The old reversed
 * values 0x3E300/0xC00 (build136-219) set WRONG bits (STAT read back
 * 0x32f17/0x3cd78) — PCIe core gates never opened.
 * Separated-gate layout proven on-target build135: SET=reg_base+0,
 * CLEAR=+4, STAT=+8. Group A reg_base=0x00, Group B reg_base=0x10.
 * NOTE: probe path currently performs this sequence inline in
 * kirin9000c_pcie_enable_hsdt0_gates() (build294 anchor) — this helper is
 * the named reference copy; names deliberately differ to avoid collision.
 */
static void __maybe_unused kirin9000c_pcie_hsdt0_vendor_gates(struct device *dev)
{
	void __iomem *crg;

	crg = ioremap(PCIE_HSDT0_CRG_BASE, PCIE_HSDT0_CRG_SIZE);
	if (!crg)
		return;

	writel(0x10001 | PCIE_GATEA_ALL, crg + 0x04);	/* A CLEAR old */
	writel(PCIE_GATEB_ALL, crg + 0x14);		/* B CLEAR old */
	writel(0x2fc6, crg + PCIE_HSDT0_GATEA_SET);	/* [RT] vendor A */
	writel(0x0d3e, crg + PCIE_HSDT0_GATEB_SET);	/* [RT] vendor B */
	dmb(oshst);
	dev_info(dev, "HSDT0 gates: STAT A=0x%08x B=0x%08x (want 0x2fc6/0x0d3e)\n",
		 readl(crg + PCIE_HSDT0_GATEA_STAT),
		 readl(crg + PCIE_HSDT0_GATEB_STAT));
	iounmap(crg);
}

/*
 * [RT] build294 on-target: pmctrl (0xFFB81000) NOC doorbell — vendor
 * pcie_noc_power_jun (0x1694c70) ON path: write 0x02000000 to +0x380,
 * poll +0x384 until bit9 (0x200) SETS. This is the REAL doorbell;
 * the older "sram doorbell" 0x10001→+0x38c poll +0x394 bit0 was wrong
 * (see notepad learnings.md #74 correction). pmctrl is driven by LPM3;
 * +0x384 may drift back (bit9 re-set) so vendor re-pokes before DBI.
 */
static void __maybe_unused kirin9000c_pcie_pmc_doorbell(struct device *dev)
{
	void __iomem *pmc;
	u32 v = 0;
	int i;

	pmc = ioremap(0xFFB81000, 0x1000);
	if (!pmc)
		return;

	writel(0x02000000, pmc + 0x380);
	dmb(oshst);
	for (i = 0; i < 1000; i++) {
		v = readl(pmc + 0x384);
		if (!(v & 0x200))
			break;
		udelay(10);
	}
	dev_info(dev, "PMC NOC ON: +0x384=0x%08x after %d (want bit9 clear)\n",
		 v, i);
	iounmap(pmc);
}

/*
 * [RT] build162/294: vendor pcie_reset_ctrl (file 0x1596d48) separated
 * reset on hsdt_crg 0xEE262000: +0x60=SET(assert), +0x64=CLEAR(deassert),
 * +0x68=STATUS. turn_on's first CRG write deasserts ALL vendor-released
 * resets: writel(0x02e003fe, +0x64). NEVER write 0x300 to +0x60 (that is
 * the ASSERT register). STATUS +0x68 vendor working = 0xfd1ffc01
 * (live-dump/hsdt0.txt).
 */
static void __maybe_unused kirin9000c_pcie_hsdt_reset_release(struct device *dev)
{
	void __iomem *hsdt;

	hsdt = ioremap(0xEE262000, 0x1000);
	if (!hsdt)
		return;

	writel(0x02e003fe, hsdt + 0x64);	/* ALL vendor-released resets */
	dmb(oshst);
	udelay(10);
	writel(0x02e003fe, hsdt + 0x64);
	dmb(oshst);
	usleep_range(100, 200);
	dev_info(dev, "HSDT rst STATUS +0x68=0x%08x (want bits 0x300 clear)\n",
		 readl(hsdt + 0x68));
	iounmap(hsdt);
}

/*
 * [RT] sctrl (0xFB21B000) pcie_aux gate, separated layout SET=+0x170,
 * CLEAR=+0x174, STAT=+0x178. Proven on-target build150 (STAT 0x537f50f →
 * 0x53ff50f with 0x80000). [RT] build235: vendor working STAT =
 * 0x0d3ff51f (vendor-kernel/vendor-sys2/sctrl.txt), diff = 0x08000010
 * (bit27 + bit4) — SET them to align with vendor.
 */
static void __maybe_unused kirin9000c_pcie_sctrl_aux(struct device *dev)
{
	void __iomem *sctrl;

	sctrl = ioremap(0xFB21B000, 0x1000);
	if (!sctrl)
		return;

	writel(0x00080000, sctrl + 0x170);	/* [RT] build150 pcie_aux gate */
	writel(0x08000010, sctrl + 0x170);	/* [RT] build235 vendor diff */
	dmb(oshst);
	dev_info(dev, "SCTRL pcie_aux STAT(+0x178): 0x%08x (want 0x0d3ff51f)\n",
		 readl(sctrl + 0x178));
	iounmap(sctrl);
}

static int kirin9000c_pcie_enable_hsdt0_gates(struct device *dev)
{
	void __iomem *crg;

	crg = ioremap(PCIE_HSDT0_CRG_BASE, PCIE_HSDT0_CRG_SIZE);
	if (!crg)
		return -ENOMEM;

	/*
	 * Enable PCIe0 PLL (clk_ap_pcie0pll, hsdt idx 0). Vendor
	 * fsm_ppll_enable (0x154dd68): writes (1<<(bit+16))|(1<<bit) to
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
			/* build294: vendor pcie_turn_on (0x16952f8) real pmctrl power
			 * sequence (not Kirin970 +0x380 doorbell): pcie_noc_power
			 * (0x1599128) pmctrl+0x30 |= 0xc (iso_info[1]=8); turn_on
			 * success path: hsdt+0x64=0x80 (rc-id=0), pmctrl+0x30
			 * |=0x4 &~0x8, +0x5c |=0x10000 &~0x30000, +0x50
			 * &=~0x18000000 |0x8000000, +0x9c |=0x400. These gate the
			 * core-power-OK bits (+0x000 bit1/+0x008 bit0). */
			{
				void __iomem *hsdt = ioremap(0xEE262000, 0x1000);

				if (hsdt) {
					writel(0x80, hsdt + 0x64);
					dmb(oshst);
					iounmap(hsdt);
				}
				v = readl(pmc + 0x30);
				writel(v | 0xc, pmc + 0x30);
				dmb(oshst);
				v = readl(pmc + 0x30);
				writel((v & ~0x8) | 0x4, pmc + 0x30);
				dmb(oshst);
				v = readl(pmc + 0x5c);
				writel((v & ~0x30000) | 0x10000, pmc + 0x5c);
				dmb(oshst);
				v = readl(pmc + 0x50);
				writel((v & ~0x18000000) | 0x8000000, pmc + 0x50);
				dmb(oshst);
				v = readl(pmc + 0x9c);
				writel(v | 0x400, pmc + 0x9c);
				dmb(oshst);
				usleep_range(1000, 2000);
				dev_info(dev, "PMC vendor seq: +0x30=0x%08x +0x5c=0x%08x +0x50=0x%08x +0x9c=0x%08x +0x000=0x%08x +0x008=0x%08x\n",
					 readl(pmc + 0x30), readl(pmc + 0x5c),
					 readl(pmc + 0x50), readl(pmc + 0x9c),
					 readl(pmc + 0x000), readl(pmc + 0x008));
			}
			writel(0x02000000, pmc + 0x380);
			dmb(oshst);
			for (i = 0; i < 1000; i++) {
				v = readl(pmc + 0x384);
				if (!(v & 0x200))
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
	 * iso (sysctrl): sctrl+0x00 = 0x08 (iso_info <0x00 0x08>).
	 * hsdt_crg 0xEE262000 is already proven accessible (gate pokes).
	 */
	{
		void __iomem *hsdt = ioremap(0xEE262000, 0x1000);
		void __iomem *sctrl = ioremap(0xFB21B000, 0x1000);

		if (sctrl) {
			writel(0x08, sctrl + 0x00);	/* iso SET (iso_info) */
			dmb(oshst);
			iounmap(sctrl);
		}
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
			writel(0x02e003fe, hsdt + 0x64);	/* ALL vendor-released resets */
			dmb(oshst);
			udelay(10);
			writel(0x02e003fe, hsdt + 0x64);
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
			      0xc3002702, 0, 0, 0, 0, &res); /* mem_unsec, rc_id=0 */
		dev_info(dev, "mem_unsec FFA: a0=0x%lx a1=0x%lx a2=0x%lx\n",
			 res.a0, res.a1, res.a2);
		arm_smccc_smc(0xC400006F, (0 << 16) | KIRIN_FFA_DST_ID, 0,
			      0xc3002700, 0, 0, 0, 0, &res); /* tbu_bypass, rc_id=0 */
		dev_info(dev, "tbu_bypass FFA: a0=0x%lx\n", res.a0);
		/* tcuctl op0 fn 0xc3001e00, arg=tbu_id=3 (vendor pcie_turn_on
		 * [port+799]!=0 branch — mark HSDT0 TCU NS-accessible) */
		arm_smccc_smc(0xC400006F, (0 << 16) | KIRIN_FFA_DST_ID, 0,
			      0xc3001e00, 3, 0, 0, 0, &res);
		dev_info(dev, "tcuctl FFA: a0=0x%lx\n", res.a0);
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
			writel(v | 1, apb + 0x78);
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

static int kirin9000c_pcie_phy_init(struct kirin9000c_pcie *kpcie)
{
	struct kirin9000c_pcie_phy *phy = kpcie->phy;
	struct device *dev = kpcie->pci.dev;
	struct device_node *phy_node;
	struct resource res;
	u32 reg_val;
	int ret;

	phy = devm_kzalloc(dev, sizeof(*phy), GFP_KERNEL);
	if (!phy)
		return -ENOMEM;
	kpcie->phy = phy;

	/* Parse PHY sub-node */
	phy_node = of_get_child_by_name(dev->of_node, "pcie_kport_phy");
	if (!phy_node)
		return dev_err_probe(dev, -ENODEV,
				     "pcie_kport_phy node not found\n");

	/*
	 * PHY control registers: vendor DTS reg-names "phy" = 0xee0a0000
	 * (parent pci node), NOT mcore_tcm (0xfa300000 = MCU firmware SRAM).
	 * Accessing mcore_tcm before the MCU is initialized faults (SError).
	 */
	phy->base = kpcie->phy_base;

	/* Map mcore_tcm (MCU SRAM) for later firmware load - do NOT access */
	{
		u32 tcm[4];

		ret = of_property_read_u32_array(phy_node, "mcore_tcm", tcm, 4);
		of_node_put(phy_node);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to get mcore_tcm resource\n");
		res.start = ((u64)tcm[0] << 32) | tcm[1];
		res.end = res.start + ((u64)tcm[2] << 32 | tcm[3]) - 1;
		res.flags = IORESOURCE_MEM;
	}

	devm_ioremap_resource(dev, &res);

	/* Get 4 MCU clocks from PHY sub-node */
	phy->clk_mcu_19p2 = devm_clk_get_optional(dev, "pcie_mcu_19p2");
	phy->clk_mcu = devm_clk_get_optional(dev, "pcie_mcu");
	phy->clk_mcu_bus = devm_clk_get_optional(dev, "pcie_mcu_bus");
	phy->clk_mcu_32k = devm_clk_get_optional(dev, "pcie_mcu_32k");

	/* Enable MCU clocks */
	ret = clk_prepare_enable(phy->clk_mcu_19p2);
	if (ret)
		return ret;
	ret = clk_prepare_enable(phy->clk_mcu);
	if (ret)
		goto disable_19p2;
	ret = clk_prepare_enable(phy->clk_mcu_bus);
	if (ret)
		goto disable_mcu;
	ret = clk_prepare_enable(phy->clk_mcu_32k);
	if (ret)
		goto disable_bus;

	/*
	 * build167: full vendor turn_on PHY sequence (report
	 * /tmp/pcie-phy-init-report.md, file 0x16952c0/0x1599128).
	 * ctx map: [0]=apb 0xee0a3000 (ctrl), [8]=phy 0xee0a0000 (raw
	 * SerDes, kphy table), APB PHY = phy + phy_layout_info[2]=0x2000
	 * = 0xee0a2000, [16]=hsdt_crg 0xee262000, [48]=fnpll 0xee263000.
	 */
	{
		void __iomem *fnpll, *crg;
		void __iomem *apb_phy = phy->base + 0x2000;
		void __iomem *ctrl = kpcie->apb_base;
		int i;

		/* FNPLL config: 25 writes to 0xEE263000 (skips 0x20/0x58) */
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

		fnpll = ioremap(0xEE263000, 0x1000);
		if (!fnpll)
			return -ENOMEM;
		for (i = 0; i < ARRAY_SIZE(fnpll_tbl); i++) {
			dmb(oshst);
			writel(fnpll_tbl[i][1], fnpll + fnpll_tbl[i][0]);
		}
		dmb(oshst);
		/* vendor __const_udelay(4295): arg = usecs*4295 => 1µs */
		udelay(1);
		iounmap(fnpll);

		crg = ioremap(PCIE_HSDT0_CRG_BASE, PCIE_HSDT0_CRG_SIZE);
		if (!crg)
			return -ENOMEM;

		/*
		 * build220: live vendor kernel register dump: hsdt0 PLL +0x190
		 * working state = 0x1 (the fsm command bit 0x10000 self-clears).
		 * Writing 0x10003 left the cmd bits stuck -> PLL never settled.
		 */
		writel(0x1, crg + 0x190); /* build252: 0x2 breaks PIPE on hsdt0 (stat0 bit19), vendor 0x2 goes to hsdt1_crg */
		dmb(oshst);
		writel(0x2ee00000, crg + 0x194);
		dmb(oshst);
		/* fsm_ppll_enable settle: ~30µs (0x1f752/4295) */
		udelay(30);
		dev_info(dev, "HSDT0 PLL +0x190=0x%08x +0x194=0x%08x\n",
			 readl(crg + 0x190), readl(crg + 0x194));
		/*
		 * build249: build247 FNPLL 0x2 broke PIPE clk (stat0 bit19=1, probe
	 * -110 ETIMEDOUT) - 0x2 is a timing-sensitive cmd bit, not a plain
	 * enable; reverted to 0x1. Oracle RE of vendor pcie_turn_on:
		 * is +0x190 = 0x2 (w25=2), NOT 0x1. build220 changed to 0x1
		 * based on the READBACK (working state shows 0x1 after cmd
		 * bits self-clear), but the WRITE value is 0x2. Also: vendor
		 * tcu_tbu_rst_gt writes tbu_base(0xEE080000)+0x604 |= 0x100e00
		 * and +0x608 |= 0x100f00 (rc0) - mainline never maps tbu_base.
		 * Do both here.
		 *
		 * build251: WRONG TARGETS above (build247-250). Vendor
		 * pcie_tbu_req (0x1694550, called from pcie_turn_on with
		 * flag=1) port0 writes go to [x19+56] = of_iomap(
		 * "hisilicon,hsdt_sysctrl") = 0xEE264000, offsets +0x610
		 * and +0x614 (0x604/0x608 are the PCIe1 offsets!), value
		 * 0x01000e00 for both (0x01000f00 is PCIe1). Only then
		 * tbu_base+0x00 / +0x04 handshake.
		 */
		{
			void __iomem *hssc = ioremap(0xEE264000, 0x1000);
			void __iomem *tbu = ioremap(0xEE080000, 0x2000);

			if (hssc) {
				u32 sv;

				sv = readl(hssc + 0x610);
				writel(sv | 0x01000e00, hssc + 0x610);
				sv = readl(hssc + 0x614);
				writel(sv | 0x01000e00, hssc + 0x614);
				dmb(oshst);
				dev_info(dev, "hsdt_sysctrl tbu req: +0x610=0x%08x +0x614=0x%08x\n",
					 readl(hssc + 0x610),
					 readl(hssc + 0x614));
				iounmap(hssc);
			}
			if (tbu) {
				u32 tv, hv;
				int hi;

				dmb(oshst);
				/*
				 * build250: vendor tcu_tbu_rst_gt flag=1 path
				 * (0x1694550) handshake: RMW tbu_base+0x00 =
				 * (val & 0xffff00ff) | 0x40f01, then poll
				 * tbu_base+0x04 bit0 == 1 (101 x 10us, timeout
				 * returns -1 = "Failed to ..."). Mainline never
				 * did this handshake (build246: +0x04=0x0).
				 */
				tv = readl(tbu);
				writel((tv & 0xffff00ff) | 0x40f01, tbu);
				dmb(oshst);
				for (hi = 0; hi < 101; hi++) {
					hv = readl(tbu + 4);
					if (hv & 1)
						break;
					udelay(10);
				}
				dev_info(dev, "tbu handshake: +0x00=0x%08x +0x04=0x%08x after %d polls\n",
					 tv, hv, hi);
				iounmap(tbu);
			}
		}

		/* ctrl natural_cfg + axi timeout */
		reg_val = readl(ctrl + 0x64);
		writel((reg_val & 0xffffff81) | 0x6c, ctrl + 0x64);
		reg_val = readl(ctrl + 0x58);
		writel(reg_val & ~1, ctrl + 0x58);
		reg_val = readl(ctrl + 0x1c);
		writel(reg_val | 0x400, ctrl + 0x1c);
		reg_val = readl(ctrl + 0x00);
		writel((reg_val & 0x0fffffff) | 0x40000000, ctrl + 0x00);
		reg_val = readl(ctrl + 0x30);
		writel((reg_val & ~0xdu) | 0x2, ctrl + 0x30);

		/* apb_phy early (0xee0a2000, NOT phy_base) */
		reg_val = readl(apb_phy + 0x04);
		writel(reg_val | 0x2, apb_phy + 0x04);
		reg_val = readl(apb_phy + 0x04);
		writel((reg_val & 0xfff7ffff) | 0x20000, apb_phy + 0x04);

		/* post-PLL */
		reg_val = readl(apb_phy + 0x00);
		/* vendor: [ep_flag(692)]==0 (W515X) -> CLEAR bit14, not set */
		writel(reg_val & ~0x4000, apb_phy + 0x00);
		writel(0x6, crg + 0x10);
		reg_val = readl(crg + 0x300);
		writel(reg_val & ~2, crg + 0x300);
		writel(0x40, crg + 0x14);
		dmb(oshst);
		reg_val = readl(ctrl + 0x54);
		writel(reg_val & 0xfff9ffff, ctrl + 0x54);
		reg_val = readl(crg + 0x300);
		writel(reg_val & ~1, crg + 0x300);
		writel(0x80, crg + 0x14);
		dmb(oshst);
		/* build215: vendor turn_on step 8 is +0x64 = 0x80 (reset CLEAR),
		 * not +0x14. The 0x80 reset bit was never deasserted -> PCIe
		 * core stuck in reset -> DBI reads 0xffffffff. */
		writel(0x80, crg + 0x64);
		dmb(oshst);
		dev_info(dev, "HSDT rst STATUS after full turn_on: +0x68=0x%08x\n",
			 readl(crg + 0x68));
		/*
		 * build225: vendor 0x1694e80 (turn_on tail) only clears bit0/
		 * bit1 of +0x300 - it never SETS bit11. The (| 0x800) and
		 * (& 0xc7ffffff) RMWs (added e4e95071) dirty bit11 vs the
		 * vendor working state 0xfce0400 (live-dump/hsdt0.txt). Drop
		 * them; print the post-sequence value to see if bit0/bit1
		 * actually clear (R/W) or stay 1 (status bits = core power).
		 */
		usleep_range(100, 200);
		dev_info(dev, "HSDT0 +0x300 after vendor seq: 0x%08x\n",
			 readl(crg + 0x300));
		/*
		 * build226: bit11 (0x800) is the only remaining delta vs the
		 * vendor working state 0xfce0400 - and +0x300 proved R/W
		 * (bit0/bit1 cleared by the vendor sequence). Hardware default
		 * has bit11 set; vendor must clear it somewhere outside turn_on.
		 * Try writing it to 0 (vendor value) then check DBI liveness.
		 */
		reg_val = readl(crg + 0x300);
		writel(reg_val & ~0x800, crg + 0x300);
		dmb(oshst);
		usleep_range(100, 200);
		dev_info(dev, "HSDT0 +0x300 after bit11 clear: 0x%08x\n",
			 readl(crg + 0x300));
		/*
		 * build239: aligned +0x108 (0x48c->0x483: writing 0x48f
		 * CLEARED bits 2+3 - +0x108 is a status/mixed reg, do not
		 * write it) and +0x304 bit11 (cleared OK, no effect). DBI
		 * still dead. +0x108 bits 0+1 (vendor 0x48f) are hardware
		 * status - they only set when the core power condition is
		 * met. Reverted the +0x108 write in build240.
		 */
		reg_val = readl(crg + 0x304);
		writel(reg_val & ~0x800, crg + 0x304);
		dmb(oshst);
		usleep_range(100, 200);
		/*
		 * build252: hsdt0+0x190=0x2 breaks PIPE (stat0 bit19=1, probe
		 * -110) - the vendor's 0x2 PLL write goes to hsdt1_crg
		 * (0xEFB02000), NOT hsdt0 (0xEE262000) nor FNPLL (0xEE263000).
		 * Oracle 2 decoded vendor turn_on [x19+16] = of_iomap(
		 * "hisilicon,hsdt1_crg") = 0xEFB02000; the PLL pokes at
		 * +0x190=2/+0x194=0x2ee00000 target that base. Mainline never
		 * poked hsdt1_crg PLL (devmem shows +0x190=0x0 = alive, not
		 * enabled). Try it: write 0x2/0x2ee00000 to hsdt1_crg+0x190/
		 * 0x194.
		 */
		{
			void __iomem *hsdt1 = ioremap(0xEFB02000, 0x1000);

			if (hsdt1) {
				u32 hv;
				int hi;

				/*
				 * build255: complete vendor turn_on sequence on
				 * hsdt1_crg (0xEFB02000), [x19+16] per Oracle 2.
				 * All prior builds poked hsdt0 (0xEE262000) only.
				 * Vendor order: +0x64=0x10 (reset CLEAR), +0x190=2/
				 * +0x194=0x2ee00000 (PLL), +0x10=6, +0x300 &= ~2,
				 * +0x14=0x40, +0x64=0x80, +0x64=8, +0x64=0x20.
				 */
				dev_info(dev, "HSDT1 CRG before: +0x64=0x%08x +0x10=0x%08x +0x14=0x%08x\n",
					 readl(hsdt1 + 0x64), readl(hsdt1 + 0x10),
					 readl(hsdt1 + 0x14));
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
				dev_info(dev, "HSDT1 CRG after: +0x64=0x%08x +0x10=0x%08x +0x14=0x%08x +0x190=0x%08x +0x194=0x%08x +0x300=0x%08x\n",
					 readl(hsdt1 + 0x64), readl(hsdt1 + 0x10),
					 readl(hsdt1 + 0x14), readl(hsdt1 + 0x190),
					 readl(hsdt1 + 0x194), readl(hsdt1 + 0x300));
				iounmap(hsdt1);
			}
		}

		/*
		 * kphy_phy_init table ("kphy_phy_init_v2", phy version=1):
		 * 27 entries to raw PHY 0xee0a0000. build164 had the last
		 * 20; the first 7 were missing.
		 */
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

			for (i = 0; i < ARRAY_SIZE(kphy_tbl); i++)
				writel(kphy_tbl[i][0], phy->base + kphy_tbl[i][1]);
			dmb(oshst);
			usleep_range(100, 200);
		}

		/* port_phy_init tail: apb_CTRL+0x30 |= 0x4 (0xee0a3000, not
		 * apb_phy!) via pcie_apb_ctrl_readl/writel; 10µs delay */
		reg_val = readl(ctrl + 0x30);
		writel(reg_val | 0x4, ctrl + 0x30);
		udelay(10);

		/* pre-check CRG writes */
		writel(0x80, crg + 0x64);
		dmb(oshst);
		reg_val = readl(ctrl + 0x30);
		writel((reg_val & ~8) | 4, ctrl + 0x30);
		reg_val = readl(ctrl + 0x5c);
		writel((reg_val & 0xfffcffff) | 0x10000, ctrl + 0x5c);
		reg_val = readl(ctrl + 0x50);
		writel((reg_val & 0xe7ffffff) | 0x08000000, ctrl + 0x50);
		dmb(oshst);
		writel(0x8, crg + 0x64);
		dmb(oshst);
		writel(0x20, crg + 0x64);
		dmb(oshst);
		usleep_range(100, 200);
		iounmap(crg);
	}

	/*
	 * build244: SMC 0xc3002702/0xc3002700 must run INSIDE turn_on
	 * (vendor pcie_turn_on @ 0x169598c, after the CRG/reset pokes) -
	 * mainline had them in pre_init (build162) BEFORE the gates, so ATF
	 * rejected them (res.a0 echoed the fn id = FAILURE; vendor success
	 * criterion is res.a0 == 0, from pcie_turn_on error check). These
	 * SMCs are ATF-side power-domain control - failure means the PCIe
	 * power domain never turns on -> DBI all-FF. Moved here, right
	 * after the turn_on CRG sequence, before PIPE clk check. Also print
	 * pmctrl status bits to see if +0x000 bit1 / +0x008 bit0 set.
	 */
	{
		struct arm_smccc_res res;
		void __iomem *pmc;
		void __iomem *tbu;
		int ti;

		/* build289: RXTX_MAP with 2d00's phys (0x10944000) got FFA_DENIED
		 * (-6) - that's the atf_shmem SLOT region, not the FFA RX/TX
		 * buffer. Correct phys comes from smc(0xc3002d01) (vendor ffa_init
		 * order: 2d00 first? no - 2d01 alone). build287's 2d01 hung, but
		 * that was WITHOUT 2d00 first; try 2d00 then 2d01 then RXTX_MAP. */
		arm_smccc_smc(0x84000063, 0x10000, 0, 0, 0, 0, 0, 0, &res);
		dev_info(dev, "FFA_VERSION: a0=0x%lx a1=0x%lx\n", res.a0, res.a1);
		arm_smccc_smc(0x84000069, 0, 0, 0, 0, 0, 0, 0, &res);
		dev_info(dev, "FFA_ID_GET: a0=0x%lx a1=0x%lx\n", res.a0, res.a1);
		dev_info(dev, "FFA_ID_GET: a2=0x%lx a3=0x%lx (src endpoint ID in a2)\n",
			 res.a2, res.a3);
		arm_smccc_smc(0x84000064, 0xC400006F, 0, 0, 0, 0, 0, 0, &res);
		dev_info(dev, "FFA_FEATURES(SEND_DIRECT_REQ_64): a0=0x%lx a2=0x%lx\n",
			 res.a0, res.a2);
		{
			u64 dsts[] = {1, 2, 3, 0x8004};
			int di;

			for (di = 0; di < 4; di++) {
				arm_smccc_smc(0xC400006F, (0 << 16) | dsts[di], 0,
					      0xc3002702, 0, 0, 0, 0, &res);
				dev_info(dev, "FFA dst=0x%llx: a0=0x%lx a2=0x%lx a3=0x%lx\n",
					 dsts[di], res.a0, res.a2, res.a3);
			}
		}
		arm_smccc_smc(0xc3002d00, 0, 0, 0, 0, 0, 0, 0, &res);
		dev_info(dev, "atf_shmem(2d00): a0=0x%lx a1=0x%lx a2=0x%lx\n",
			 res.a0, res.a1, res.a2);
		arm_smccc_smc(0xc3002d01, 0, 0, 0, 0, 0, 0, 0, &res);
		dev_info(dev, "ffa buf(2d01): a0=0x%lx a1=0x%lx a2=0x%lx\n",
			 res.a0, res.a1, res.a2);
		if (res.a0 && res.a1) {
			arm_smccc_smc(0xc4000066, res.a0 + (res.a1 >> 1), res.a0,
				      1, 0, 0, 0, 0, &res);
			dev_info(dev, "RXTX_MAP: a0=0x%lx a1=0x%lx a2=0x%lx\n",
				 res.a0, res.a1, res.a2);
		}
		/* build291: build290 (cold boot) showed RXTX_MAP SUCCESS but
		 * mem_unsec still FFA_ERROR -> SP not yet discovered. vendor
		 * ffa_init step 8 = ffa_partition_probe: FFA_PARTITION_INFO_GET
		 * (0x84000068, uuid all-zero = enumerate) discovers the platdrv
		 * partition (0x8004) BEFORE direct req works. */
		arm_smccc_smc(0x84000068, 0, 0, 0, 0, 0, 0, 0, &res);
		dev_info(dev, "FFA_PARTITION_INFO_GET: a0=0x%lx a1=0x%lx a2=0x%lx a3=0x%lx\n",
			 res.a0, res.a1, res.a2, res.a3);
		arm_smccc_smc(0x8400006f, 0x8004, 0xc3002702, 0, 0, 0, 0, 0, &res);
		dev_info(dev, "FFA mem_unsec: a0=0x%lx a1=0x%lx a2=0x%lx a3=0x%lx\n",
			 res.a0, res.a1, res.a2, res.a3);
		arm_smccc_smc(0x8400006f, 0x8004, 0xc3002700, 0, 0, 0, 0, 0, &res);
		dev_info(dev, "FFA tbu_bypass: a0=0x%lx a1=0x%lx a2=0x%lx a3=0x%lx\n",
			 res.a0, res.a1, res.a2, res.a3);
		/*
		 * build246: vendor pcie_plat_init (0x159a518) ioremaps
		 * 0xEE080000 (tbu_base, error "Failed to iomap tbu_base")
		 * - mainline NEVER maps it. This is the HSDT TBU /
		 * functional-domain control. Dump it (mainline domain state)
		 * for comparison with vendor.
		 */
		tbu = ioremap(0xEE080000, 0x1000);
		if (tbu) {
			u32 nonzero = 0;

			for (ti = 0; ti < 0x200; ti += 4) {
				if (readl(tbu + ti))
					nonzero++;
			}
			dev_info(dev, "tbu_base 0xEE080000: +0x00=0x%08x +0x04=0x%08x +0x08=0x%08x +0x0c=0x%08x (nonzero=%d/128)\n",
				 readl(tbu), readl(tbu + 4), readl(tbu + 8),
				 readl(tbu + 0xc), nonzero);
			iounmap(tbu);
		}
		pmc = ioremap(0xFFB81000, 0x1000);
		if (pmc) {
			dev_info(dev, "pmctrl after SMC: +0x000=0x%08x +0x008=0x%08x +0x020=0x%08x\n",
				 readl(pmc), readl(pmc + 0x8), readl(pmc + 0x20));
			iounmap(pmc);
		}
	}
	usleep_range(1000, 2000);

	/*
	 * build167: is_pipe_clk_stable (file 0x1598fb8): APB PHY + 0x400
	 * = 0xee0a2400 (NOT phy_base+0x400). Polarity INVERTED vs
	 * build164: bit19 == 0 => STABLE. Poll up to ~400ms for clear.
	 *
	 * build172 diagnostics: APB PHY write-readback test + PHY stat32/
	 * MPLL status. (mcore_tcm dump REMOVED in build173 — accessing
	 * 0xfa300000 SErrors: MCU domain is not powered, see AGENTS #44.)
	 */
	{
		u32 stat0 = readl(phy->base + 0x2000 + 0x400);
		u32 stat32 = readl(phy->base + 0x2000 + 0x480);
		u32 mpll = readl(phy->base + 0x2000 + 0x488);

		dev_info(dev, "PHY stat0=0x%08x stat32=0x%08x MPLL=0x%08x\n",
			 stat0, stat32, mpll);
		/* APB PHY write test: write 0xa5a55a5a to scratch reg 0x100 */
		writel(0xa5a55a5a, phy->base + 0x2000 + 0x100);
		dmb(oshst);
		dev_info(dev, "APB PHY 0x100 write-back: 0x%08x\n",
			 readl(phy->base + 0x2000 + 0x100));
		/* also test raw SerDes (kphy table target) write */
		writel(0x5aa55aa5, phy->base + 0x100);
		dmb(oshst);
		dev_info(dev, "SerDes 0x100 write-back: 0x%08x\n",
			 readl(phy->base + 0x100));
	}

	reg_val = readl(phy->base + 0x2000 + 0x400);
	if (reg_val & PIPE_CLK_STABLE) {
		int tries = 100;

		while (--tries) {
			usleep_range(4000, 5000);
			reg_val = readl(phy->base + 0x2000 + 0x400);
			if (!(reg_val & PIPE_CLK_STABLE))
				break;
		}
	}
	if (reg_val & PIPE_CLK_STABLE)
		return dev_err_probe(dev, -ETIMEDOUT,
				     "PIPE clk not stable (0xee0a2400=0x%x)\n",
				     reg_val);
	dev_info(dev, "PIPE clk stable (0xee0a2400=0x%x)\n", reg_val);

	/*
	 * build233: phy0 SRAM-init doorbell, moved AFTER turn_on+PIPE
	 * stable (build231 had it in pre_init, before the PHY was
	 * configured - vendor pcie_power_ctrl->ops[+8] power_on runs in
	 * the PHY init chain, not before it). Vendor 0x1599058: write
	 * 0x10000|on to pmctrl(0xFFB81000)+0x38c, poll +0x394 bit0
	 * (100 x ~43ms). Powers the PHY MCU SRAM domain (0xFA300000).
	 */
	{
		void __iomem *pmc = ioremap(0xFFB81000, 0x1000);
		u32 v = 0;
		int i;

		if (pmc) {
			dev_info(dev, "sram doorbell: +0x38c=0x%08x +0x394=0x%08x before\n",
				 readl(pmc + 0x38c), readl(pmc + 0x394));
			writel(0x10001, pmc + 0x38c);
			dmb(oshst);
			for (i = 0; i < 100; i++) {
				v = readl(pmc + 0x394);
				if (v & 1)
					break;
				usleep_range(43000, 44000);
			}
			dev_info(dev, "phy0 sram_init_done: +0x394=0x%08x after %d polls\n",
				 v, i);
			iounmap(pmc);
		}
	}
	usleep_range(1000, 2000);

	/*
	 * build251: vendor turn_on steps 25-29 (0x16958f8..0x1695a40),
	 * decoded from pcie_turn_on with all struct bases resolved:
	 *   [x19+8]=phy 0xEE0A0000, [x19+68]=phy_layout_info[2]=0x2000
	 *     -> apb_phy = 0xEE0A2000
	 *   step 25: apb_phy+0x9c |= 0x400          (before doorbell)
	 *   step 26: pmctrl doorbell (below, was already there)
	 *   step 27: apb_phy+0x78 &= ~1           (port0, after doorbell)
	 *   step 29: tbu_req(1) "TBU connect" - hsdt_sysctrl(0xEE264000)
	 *     +0x610/+0x614 |= 0x01000e00, then tbu_base+0x00 =
	 *     (v & 0xffff00ff) | 0x400f01, poll tbu_base+0x04 bit0.
	 * Vendor error strings: "TBU connecting failed" / "TBU req(en/dis)
	 * not been ack" - the connect ack opens the fabric path to the
	 * core; without it DBI stays tie-off all-FF.
	 */
	reg_val = readl(phy->base + 0x2000 + 0x9c);
	writel(reg_val | 0x400, phy->base + 0x2000 + 0x9c);
	dmb(oshst);

	/*
	 * build236: NOC re-poke right before DBI access. pcie_noc_power_jun
	 * (0x1694c70, w2=0): write 0x02000000 to pmctrl+0x380, poll +0x384
	 * bit 0x200 CLEAR. The pre_init poke clears it, but +0x384 drifts
	 * back to 0x688 (bit9 re-set = PCIe NOC idle request pending) by
	 * the time phy_init runs 5s later - NOC in idle blocks DBI. Re-poke
	 * here so the NOC is awake when DBI is read.
	 */
	{
		void __iomem *pmc = ioremap(0xFFB81000, 0x1000);
		u32 nv;
		int ni;

		if (pmc) {
			writel(0x02000000, pmc + 0x380);
			dmb(oshst);
			for (ni = 0; ni < 100; ni++) {
				nv = readl(pmc + 0x384);
				if (!(nv & 0x200))
					break;
				usleep_range(100, 200);
			}
			dev_info(dev, "NOC re-poke: +0x384=0x%08x after %d\n", nv, ni);
			iounmap(pmc);
		}
	}
	usleep_range(100, 200);

	/* build251 step 27: apb_phy+0x78 &= ~1 (port0) */
	reg_val = readl(phy->base + 0x2000 + 0x78);
	writel(reg_val & ~1u, phy->base + 0x2000 + 0x78);
	dmb(oshst);

	/* build251 step 29: tbu_req(1) "TBU connect", vendor position */
	{
		void __iomem *hssc = ioremap(0xEE264000, 0x1000);
		void __iomem *tbu = ioremap(0xEE080000, 0x2000);

		/* build263: TCU power-on (Oracle: vendor arm_smmu_tcu_poweron
		 * @0x958278 writes 0xffffffff to smmu_base+0x30070/+0x3007c
		 * = 0xEE230070/0xEE23007C). Mainline has no smmuv3_hsdt0
		 * (0xEE200000) DTS node -> TCU never powered -> TBU connect
		 * ack stays 0 -> fabric path to core never opens -> DBI FF.
		 * Power TCU right before the TBU connect handshake. */
		{
			void __iomem *smmu = ioremap(0xEE200000, 0x40000);

			if (smmu) {
				u32 tpw = readl(smmu + 0x30070);

				writel(0xffffffff, smmu + 0x30070);
				dmb(oshst);
				writel(0xffffffff, smmu + 0x3007c);
				dmb(oshst);
				usleep_range(1000, 2000);
				dev_info(dev, "TCU power: +0x30070=0x%08x -> 0x%08x +0x3007c=0x%08x\n",
					 tpw, readl(smmu + 0x30070),
					 readl(smmu + 0x3007c));
				iounmap(smmu);
			}
		}
		if (hssc) {
			writel(readl(hssc + 0x610) | 0x01000e00, hssc + 0x610);
			writel(readl(hssc + 0x614) | 0x01000e00, hssc + 0x614);
			dmb(oshst);
			iounmap(hssc);
		}
		if (tbu) {
			u32 tv, hv = 0;
			int hi;

			tv = readl(tbu);
			writel((tv & 0xffff00ff) | 0x400f01, tbu);
			dmb(oshst);
			/*
			 * build253: vendor polls 101 x delay(4295) = ~4.3us each
			 * (~435us total). Mainline used udelay(1) = 101us - too
			 * short, ack=0. Match vendor timing.
			 */
			for (hi = 0; hi < 101; hi++) {
				hv = readl(tbu + 4);
				if (hv & 1)
					break;
				udelay(4);
			}
			dev_info(dev, "TBU connect: +0x00=0x%08x +0x04=0x%08x after %d polls (ack=%d)\n",
				 readl(tbu), hv, hi, !!(hv & 1));
			iounmap(tbu);
		}
	}
	usleep_range(100, 200);

	/*
	 * build179/180/181: config_enable_dbi (vendor @0x598888): ctrl
	 * 0x00 + 0x04 |= 0x200000. DBI 0x900 STILL 0xffffffff — the whole
	 * DBI domain (0xf8000000) may be unreachable. Dump DBI offsets +
	 * config reg (0xf8400000) to diagnose.
	 */
	reg_val = readl(kpcie->apb_base + 0x00);
	writel(reg_val | 0x200000, kpcie->apb_base + 0x00);
	reg_val = readl(kpcie->apb_base + 0x04);
	writel(reg_val | 0x200000, kpcie->apb_base + 0x04);
	dmb(oshst);
	usleep_range(10, 20);
	{
		void __iomem *dbi = kpcie->pci.dbi_base;
		void __iomem *cfg = ioremap(0xf8400000, 0x1000);

		dev_info(dev, "DBI: +0x00=0x%08x +0x04=0x%08x +0x08=0x%08x\n",
			 readl(dbi + 0x00), readl(dbi + 0x04),
			 readl(dbi + 0x08));
		dev_info(dev, "DBI: +0x890=0x%08x +0x900=0x%08x +0xa00=0x%08x\n",
			 readl(dbi + 0x890), readl(dbi + 0x900),
			 readl(dbi + 0xa00));
		if (cfg) {
			dev_info(dev, "CONFIG(0xf8400000): +0x00=0x%08x +0x04=0x%08x\n",
				 readl(cfg + 0x00), readl(cfg + 0x04));
			iounmap(cfg);
		}
	}

	return 0;

disable_bus:
	clk_disable_unprepare(phy->clk_mcu_bus);
disable_mcu:
	clk_disable_unprepare(phy->clk_mcu);
disable_19p2:
	clk_disable_unprepare(phy->clk_mcu_19p2);
	return ret;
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

static void kirin9000c_pcie_post_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct kirin9000c_pcie *kpcie =
		container_of(pci, struct kirin9000c_pcie, pci);

	kirin9000c_pcie_aspm_init(kpcie);
	kirin9000c_pcie_l1ss_init(kpcie);

	kirin9000c_pcie_setup_outbound_atu(pci);
	kirin9000c_pcie_setup_inbound_atu(pci);
}

/*
 * build177: PCIe pre-init moved OUT of host_ops->init into probe.
 * dw_pcie_host_init() calls dw_pcie_iatu_detect() BEFORE host_ops->init,
 * so DBI (0xf8000000) must already be clocked/reset when the framework
 * probes iATU — otherwise "No iATU regions found" (-EINVAL).
 */
static int kirin9000c_pcie_pre_init(struct kirin9000c_pcie *kpcie)
{
	struct dw_pcie *pci = &kpcie->pci;
	struct device *dev = pci->dev;
	int ret;

	/* E0 anchor: pmctrl core-power-OK read BEFORE any poke. Pure read.
	 * Vendor [RT]: +0x000=0x2 (bit1), +0x008=0xc001 (bit0), set by
	 * LPM3/ATF at boot (#84). 0x2/0xc001 -> firmware powered, problem
	 * not power; 0 -> E3 LPM3 mailbox needed. */
	{
		void __iomem *pmc = ioremap(0xFFB81000, 0x1000);

		if (pmc) {
			dev_info(dev, "E0 pmctrl pre-poke: +0x000=0x%08x +0x008=0x%08x (vendor: 0x2/0xc001, bit1+bit0 = core power OK [RT])\n",
				 readl(pmc + 0x000), readl(pmc + 0x008));
			iounmap(pmc);
		}
	}

	ret = clk_bulk_prepare_enable(KIRIN9000C_NUM_CLKS, kpcie->clks);
	if (ret)
		return ret;

	/*
	 * build266: board PCIe power rail FIRST, before ANY poke.
	 * build265 had it at PERST position (mid pre_init) - all earlier
	 * pokes ran on the unpowered domain, then powering up mid-stream
	 * crashed. Vendor powers gpio1 pins 2/3/4 in pcie_misc_probe
	 * (first thing, live value 0x401c). Move it here. */
	{
		void __iomem *gpio1 = ioremap(0xff806000, 0x1000);
		u32 v;

		if (gpio1) {
			v = readl(gpio1 + 0x40);
			writel(v & ~0x00100000, gpio1 + 0x40);
			v = readl(gpio1 + 0x04);
			writel(v | 0x401c, gpio1 + 0x04);
			dmb(oshst);
			/* build274: vendor pcie_misc_probe settles 401ms after GPIO
			 * power (0x191 x __const_udelay(0x418958) = 401ms); mainline
			 * used 10-20ms (20x short). Align to vendor timing. */
			msleep(400);
			dev_info(dev, "GPIO1 power (early): +0x04=0x%08x\n",
				 readl(gpio1 + 0x04));
			iounmap(gpio1);
		}
	}

	/* build278: atf_shmem mem_unsec moved to turn_on (correct vendor
	 * position, after CRG/PLL/reset sequence). Duplicate here removed. */

	/* build268: after board power, dump non-DBI state only (build267's
	 * pre-poke DBI read = SError panic: GPIO power alone insufficient,
	 * domain still dead until poke sequence gates it accessible). Dump
	 * clk_spll (main CRG+0x950) + hsdt0 PLL/reset to verify what the
	 * poke sequence actually achieves post-power. */
	{
		void __iomem *mcrg = ioremap(0xFFB85000, 0x1000);
		void __iomem *hsdt = ioremap(0xEE262000, 0x1000);

		if (mcrg) {
			dev_info(dev, "post-power: mainCRG +0x950=0x%08x +0x958=0x%08x +0x28=0x%08x\n",
				 readl(mcrg + 0x950), readl(mcrg + 0x958),
				 readl(mcrg + 0x28));
			iounmap(mcrg);
		}
		if (hsdt) {
			dev_info(dev, "post-power: hsdt0 +0x190=0x%08x +0x68=0x%08x +0x08=0x%08x +0x18=0x%08x\n",
				 readl(hsdt + 0x190), readl(hsdt + 0x68),
				 readl(hsdt + 0x08), readl(hsdt + 0x18));
			iounmap(hsdt);
		}
	}

	/* build269: vendor live hsdt0 dump (2026-08-12) reveals two regs
	 * mainline never poked: +0x0c=0x3fd6 (mainline 0x3f16, missing
	 * bits 6,7 = 0xc0) and +0x204=0x30 (mainline 0). Write vendor
	 * values, verify writability, then check DBI. */
	{
		void __iomem *hsdt = ioremap(0xEE262000, 0x1000);
		u32 v0c, v204;

		if (hsdt) {
			v0c = readl(hsdt + 0x0c);
			writel(0x3fd6, hsdt + 0x0c);
			dmb(oshst);
			v204 = readl(hsdt + 0x204);
			writel(0x30, hsdt + 0x204);
			dmb(oshst);
			usleep_range(1000, 2000);
			dev_info(dev, "hsdt0 vendor-diff: +0x0c=0x%08x->0x%08x +0x204=0x%08x->0x%08x\n",
				 v0c, readl(hsdt + 0x0c), v204, readl(hsdt + 0x204));
			iounmap(hsdt);
		}
	}

	ret = kirin9000c_pcie_enable_hsdt0_gates(dev);
	if (ret) {
		clk_bulk_disable_unprepare(KIRIN9000C_NUM_CLKS, kpcie->clks);
		return ret;
	}

	ret = reset_control_deassert(kpcie->reset);
	if (ret) {
		clk_bulk_disable_unprepare(KIRIN9000C_NUM_CLKS, kpcie->clks);
		return ret;
	}

	/*
	 * build170: PERST. Vendor DTS reset-gpio = <&gpio1(0xff806000)
	 * 14 GPIO_ACTIVE_HIGH>; our DTS lacks it so PERST is never
	 * released. Direct hiv500 poke: pin14 cfg -> output, data -> high.
	 */
	{
		void __iomem *gpio1 = ioremap(0xff806000, 0x1000);
		u32 v;

		if (gpio1) {
			v = readl(gpio1 + 0x40);
			writel(v & ~0x00100000, gpio1 + 0x40);
			v = readl(gpio1 + 0x04);
			writel(v | (1 << 14), gpio1 + 0x04);
			dev_info(dev, "PERST deassert (gpio1 pin14=high)\n");
			iounmap(gpio1);
		}
	}

	/*
	 * build171: clk_ppll_pcie (main CRG 0xFFB85000 idx 0x10) is the
	 * parent of the PHY refclk chain (ppll_pcie -> ap_pcie0pll ->
	 * pciephy_ref). Dump main CRG gate area + try ATF SMC
	 * 0xc3003b00 (atfd_ppll_clk_smc) to enable it.
	 */
	{
		void __iomem *mcrg = ioremap(0xFFB85000, 0x1000);
		struct arm_smccc_res res;
		int i;

		if (mcrg) {
			dev_info(dev, "main CRG gate area:");
			for (i = 0; i <= 0x30; i += 4) {
				if (!(i % 16))
					dev_info(dev, "  +0x%03x:", i);
				dev_info(dev, " %08x", readl(mcrg + i));
			}
			dev_info(dev, "main CRG SCGT +0x200-0x20d: %08x %08x %08x %08x\n",
				 readl(mcrg + 0x200), readl(mcrg + 0x204),
				 readl(mcrg + 0x208), readl(mcrg + 0x20c));
			/*
			 * build222: live vendor working main CRG gate STAT:
			 * group1 (+0x18) = 0xebffffff, group2 (+0x28) = 0x8f9f1c9f.
			 * Mainline firmware baseline was 0x6bffffff/0x879fdc9d -
			 * the vendor driver enables more main-CRG gates that feed
			 * the PCIe clocks. OR the full vendor values into SET
			 * (group1 SET=+0x10, group2 SET=+0x20).
			 */
			writel(0xebffffff, mcrg + 0x10);
			writel(0x8f9f1c9f, mcrg + 0x20);
			/*
			 * build227: SET +0x20 = 0x8f9f1c9f leaves STAT +0x28 =
			 * 0x8f9fdc9f - bits 14/15 (0xC000) stay set from the
			 * firmware baseline. Vendor working STAT = 0x8f9f1c9f
			 * (live-dump/mcrg.txt) - clear them via the CLEAR reg
			 * (+0x24, separated gate layout SET/+0 CLEAR/+4 STAT/+8).
			 */
			writel(0xc000, mcrg + 0x24);
			dmb(oshst);
			dev_info(dev, "main CRG gates after vendor poke: +0x18=0x%08x +0x28=0x%08x\n",
				 readl(mcrg + 0x18), readl(mcrg + 0x28));
			iounmap(mcrg);
		}
		arm_smccc_smc(0xc3003b00, 0x10, 0, 1, 0, 0, 0, 0, &res);
		dev_info(dev, "ppll SMC(0xc3003b00,0x10,0,1): a0=0x%lx a1=0x%lx\n",
			 res.a0, res.a1);
	}
	usleep_range(100, 200);

	/* Initialize SerDes PHY (PIPE clk stable) */
	ret = kirin9000c_pcie_phy_init(kpcie);
	if (ret) {
		reset_control_assert(kpcie->reset);
		clk_bulk_disable_unprepare(KIRIN9000C_NUM_CLKS, kpcie->clks);
		return ret;
	}

	/*
	 * build222: vendor pcie-kport enables LTSSM before enumerating - the
	 * DWC core's DBI may be gated on the core being started. Mainline only
	 * enabled LTSSM in host_init (never reached when the probe fails at
	 * iATU detect). Enable it here, before dw_pcie_host_init reads DBI.
	 */
	kirin9000c_pcie_ltssm_enable(kpcie);
	usleep_range(1000, 2000);

	return 0;
}

static int kirin9000c_pcie_host_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct kirin9000c_pcie *kpcie =
		container_of(pci, struct kirin9000c_pcie, pci);

	kirin9000c_pcie_ltssm_enable(kpcie);

	return 0;
}

static bool kirin9000c_pcie_link_up(struct dw_pcie *pci)
{
	enum dw_pcie_ltssm ltssm;

	ltssm = dw_pcie_get_ltssm(pci);
	return ltssm == DW_PCIE_LTSSM_L0;
}

static const struct dw_pcie_ops kirin9000c_dw_pcie_ops = {
	.read_dbi = kirin9000c_read_dbi,
	.write_dbi = kirin9000c_write_dbi,
	.link_up = kirin9000c_pcie_link_up,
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

	{
		u32 iatu_offset;

		if (!of_property_read_u32(dev->of_node, "iatu_base_offset",
					  &iatu_offset)) {
			pci->atu_base = pci->dbi_base + iatu_offset;
			pci->atu_size = SZ_4K;
		}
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

	/* build177: pre-init (clk/gates/reset/PERST/PHY) BEFORE
	 * dw_pcie_host_init so DBI is ready when iATU is probed. */
	ret = kirin9000c_pcie_pre_init(kpcie);
	if (ret)
		return ret;

	/* build273: vendor pcie_turn_on (Ghidra) final step - DBI config
	 * writes mainline never does (all DBI reads = all-FF before
	 * dw_pcie_host_init): 0x890 &= ~1, 0x894 = 0xfcf (or 0xbcc if
	 * [x19+0x358]+0x30==0), then 11x { 0x89c = i, read 0x898 }.
	 * Vendor does these right after TBU connect, before returning to
	 * the DWC framework. If the core is merely unconfigured (not
	 * dead), these writes wake DBI. */
	{
		void __iomem *dbi = pci->dbi_base;
		u32 v;
		int di;

		v = readl(dbi + 0x890);
		writel(v & ~1u, dbi + 0x890);
		dmb(oshst);
		writel(0xfcf, dbi + 0x894);
		dmb(oshst);
		for (di = 0; di < 0xb; di++) {
			writel(di, dbi + 0x89c);
			dmb(oshst);
			(void)readl(dbi + 0x898);
		}
		dev_info(dev, "DBI cfg write: +0x890=0x%08x +0x894=0x%08x +0x898=0x%08x\n",
			 readl(dbi + 0x890), readl(dbi + 0x894),
			 readl(dbi + 0x898));
	}

	return dw_pcie_host_init(&pci->pp);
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
