// SPDX-License-Identifier: GPL-2.0+
/*
 * Combophy PHY driver for Kirin 9000C (Charlotte)
 *
 * Full reverse-engineering of vendor chip_combophy driver
 * (5.10.97-29-9000c). See reverse-kernel-report/combophy.md.
 *
 * Vendor priv layout (get_of_res @ 0x1680c48):
 *   [x19,#112]  clk_apb     "clk_usb31phy_apb"
 *   [x19,#120]  clk_eusb    "clk_hsdt1_eusb"
 *   [x19,#128]  clk_mcu     "clk_usbdp_mcubus" (v2 only)
 *   [x19,#136]  phy base    0xefa40000
 *   [x19,#144]  misc base   0xefa02000 (usb_misc_ctrl)
 *   [x19,#152]  dp base     0xefa70000 (usb_dp_ctrl)
 *   [x19,#168]..[#208] DT tuning values
 *
 * Init sequence (combophy_init @ 0x16809b0):
 *   1. mutex_lock; misc_ctrl_is_ready check
 *   2. is_v2 ([x19,#218]) -> _combophy_v2_init or _combophy_init
 *   3. write tuning values to PHY+0x2314.. (MPHY regs)
 *   4. [x19,#213] MCU present -> combophy_mcu_init (W515X: disabled)
 *
 * _combophy_init (V1, 0x1680380):
 *   1. clk_prepare_enable(apb, eusb)  [clk-extreme opens CRG gates]
 *   2. usleep_range(1000, 2000)
 *   3. dp_ctrl+0x54: clear bit1
 *   4. dp_ctrl+0x10: set bit19 (0x80000)
 *   5. check ready (stub 0x1604820 returns 0)
 *   6. dp_ctrl+0x54: set bit1
 *   7. PHY+0x10: write mode table value
 *   8. mode==2 (DP): extra DP config
 *   9. PHY+0xa80: ssc ? set bit1 : clear bit1
 *   10. misc+0xa0: clear bit1
 *
 * _combophy_v2_init (0x16805d0):
 *   1. chip_usb_reg_write(init_regcfgs array)
 *   2. clk_prepare_enable(apb, eusb, mcu)
 *   3. usleep_range(1000, 2000)
 *   4. [x19,#219] == 0: misc+0x484 set bit0
 *   5. PHY+0x10: write mode table value
 *   6. mode==2: misc+0x380/0x378 DP config, delay
 *   7. PHY+0xa80: ssc config
 *   8. PHY+0x2c: bits[2:0]=7, bits[6:3]=7
 *   9. chip_usb_reg_write(another array)
 *
 * The clk-extreme driver normally opens the CRG gates during
 * clk_prepare_enable. Mainline has no clk-extreme, so we poke the
 * gates directly: combophy-pre-unreset writes hsdt1crg+0x24.
 *
 * Copyright (c) 2025 W515X Porting Team
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/slab.h>

/* PHY registers (base = 0xefa40000) — vendor _combophy_init/_v2_init */
#define COMBOPHY_MODE_SEL		0x0010	/* mode table value */
#define COMBOPHY_MPHY_0			0x002c	/* bits[2:0]=7, bits[6:3]=7 (v2) */
#define COMBOPHY_STATUS_CTRL		0x00a0	/* bit1 clear (misc, not phy!) */
#define COMBOPHY_SSC_CTRL		0x0a80	/* bit1 ssc; ssc: bits[9:8]=0x200, bits[11:10]=0xc00 */

/* MPHY tuning registers (PHY+0x2000+) — vendor combophy_init */
#define COMBOPHY_TXEQ_0			0x2314
#define COMBOPHY_TXEQ_1			0x2714
#define COMBOPHY_TXEQ2_0		0x2318
#define COMBOPHY_TXEQ2_1			0x2718
#define COMBOPHY_RXEQ_0			0x2330
#define COMBOPHY_RXEQ_1			0x2730
#define COMBOPHY_RXCTRL_0		0x2334
#define COMBOPHY_RXCTRL_1		0x2734
#define COMBOPHY_RXCTRL0_0		0x2340
#define COMBOPHY_RXCTRL0_1		0x2740
#define COMBOPHY_RXLOS_0		0x2344
#define COMBOPHY_RXLOS_1			0x2744
#define COMBOPHY_RXGSA_0		0x2348
#define COMBOPHY_RXGSA_1			0x2748
#define COMBOPHY_PLL0_0			0x2380	/* v2 only */
#define COMBOPHY_PLL0_1			0x2780	/* v2 only */
#define COMBOPHY_PLLCK			0x0a14
#define COMBOPHY_TXVCM			0x0a88

/* DP control registers (base = 0xefa70000) — vendor V1 init */
#define DPCTRL_RST_CFG			0x0054	/* bit1 */
#define DPCTRL_MODE			0x0010	/* bit19 (0x80000) */

/* USB misc ctrl registers (base = 0xefa02000) — vendor V2 init */
#define MISC_CTRL_0xA0			0x00a0	/* bit1 clear (V1) */
#define MISC_CTRL_0x380			0x0380	/* bit0 set (V2 DP) */
#define MISC_CTRL_0x378			0x0378	/* clear low 4 bits (V2 DP) */
#define MISC_CTRL_0x484			0x0484	/* bit0 set (V2) */

/* HSDT1 CRG (0xefb02000) — combophy clock gates.
 * vendor combophy-pre-unreset = <hsdt1crg 0 0x24 0x400020 0>
 *                        post-unreset = <hsdt1crg 0 0x24 0x100000 0>
 * 0x24 is the CLEAR reg (clkgate_separated: SET=+0x20, CLEAR=+0x24). */
#define HSDT1_CRG_ADDR			0xefb02000
#define HSDT1_CRG_RESET			0x20	/* SET (assert reset) */
#define HSDT1_CRG_UNRESET		0x24	/* CLEAR (release reset) */

/* USB misc ctrl prerequisites (vendor chip_usb_misc_ctrl DT props):
 * misc_ctrl_unreset = hsdt1crg+0x24 <- 0x20000000
 * exit_noc_power_idle = pmc+0x380 set bit6, poll +0x384 bit6 clear */
#define PMC_FOR_USB_ADDR		0xffb81000
#define PMC_NOC_CTRL			0x380
#define PMC_NOC_ACK			0x384
#define PMC_NOC_BIT			BIT(6)
#define MISC_UNRESET_VAL			0x20000000

/* Mode table values — written to PHY+0x10. From vendor lookup table
 * (combophy_init ldp w3,w0,[x19,#104]; idx = mode + lane*4).
 * placeholder: hardware validation pending, USB3 path. */
static const u32 combophy_mode_table[] = {
	/* mode0 (idle): lane0..3 */
	0x00000000, 0x00000000, 0x00000000, 0x00000000,
	/* mode1 (USB2): lane0..3 */
	0x00000001, 0x00000000, 0x00000000, 0x00000000,
	/* mode2 (USB3): lane0..3 */
	0x00000002, 0x00000000, 0x00000000, 0x00000000,
	/* mode3 (DP): lane0..3 */
	0x00000003, 0x00000000, 0x00000000, 0x00000000,
};

struct charlotte_combophy_priv {
	struct device *dev;
	struct phy_provider *provider;
	struct phy *phy_usb2;	/* args[0]=0 */
	struct phy *phy_usb3;	/* args[0]=1 */

	void __iomem *base;	/* PHY 0xefa40000 */
	void __iomem *misc;	/* usb_misc_ctrl 0xefa02000 */
	void __iomem *dp;	/* usb_dp_ctrl 0xefa70000 */
	void __iomem *hsdt1;	/* hsdt1 CRG 0xefb02000 */

	struct clk *clk_apb;	/* "clk_usb31phy_apb" */
	struct clk *clk_eusb;	/* "clk_hsdt1_eusb" */
	struct clk *clk_mcu;	/* "clk_usbdp_mcubus" */

	u32 mode_type;		/* 0=idle, 1=USB2, 2=USB3, 3=DP */
	u32 lane_index;
	u32 pre_unreset;	/* hsdt1crg+0x24 value (combophy-pre-unreset) */
	u32 post_unreset;	/* combophy-post-unreset */
	bool hiusbc;	/* "is-hiusbc" -> V2 path; absent -> V1 */
	bool ssc_enabled;
	bool quirk_device;
	bool mcu_present;

	/* MPHY tuning values from DT (vendor [x19,#168..208]) */
	u32 tuning[10];
};

static inline void phy_w32(void __iomem *base, u32 off, u32 val)
{
	dmb(oshst);
	writel(val, base + off);
}

static inline u32 phy_r32(void __iomem *base, u32 off)
{
	u32 v = readl(base + off);

	dmb(oshld);
	return v;
}

/* ---- clk-extreme replacement: open hsdt1 CRG gates ---- */

static void combophy_open_hsdt1_gates(struct charlotte_combophy_priv *priv)
{
	/* vendor combophy-pre-unreset: write CLEAR reg with 0x400020,
	 * then post-unreset: write 0x100000. These release the PHY
	 * reset. Poke directly since clk-extreme is absent. */
	if (priv->pre_unreset)
		writel(priv->pre_unreset, priv->hsdt1 + HSDT1_CRG_UNRESET);
	if (priv->post_unreset)
		writel(priv->post_unreset, priv->hsdt1 + HSDT1_CRG_UNRESET);

	/* usb31phy_apb clock gate: hsdt1 CRG idx 0x0e, reg_off 0x0,
	 * gate bit 0x4000000 (bit26). SET reg = CRG+0x00 (AGENTS #42:
	 * clkgate_separated SET=reg_base+0). Without this the APB clock
	 * to the PHY is gated and MPHY regs (PHY+0x2000+) raise SError. */
	writel(0x4000000, priv->hsdt1 + 0x00);
	dmb(oshst);
	usleep_range(1000, 2000);
}

/* ---- usb_misc_ctrl prerequisites (vendor chip_usb_misc_ctrl) ---- */

static void combophy_misc_prereq(struct charlotte_combophy_priv *priv)
{
	void __iomem *pmc;

	/* misc_ctrl_unreset: hsdt1crg+0x24 <- 0x20000000 */
	writel(MISC_UNRESET_VAL, priv->hsdt1 + HSDT1_CRG_UNRESET);

	/* exit_noc_power_idle: pmc+0x380 set bit6, poll +0x384 bit6 */
	pmc = ioremap(PMC_FOR_USB_ADDR, 0x1000);
	if (!pmc)
		return;
	writel(readl(pmc + PMC_NOC_CTRL) | PMC_NOC_BIT, pmc + PMC_NOC_CTRL);
	dmb(oshst);
	/* poll until ack bit6 clears */
	{
		int i;

		for (i = 0; i < 1000; i++) {
			if (!(readl(pmc + PMC_NOC_ACK) & PMC_NOC_BIT))
				break;
			udelay(10);
		}
	}
	iounmap(pmc);
}

/* ---- Vendor V1 init (_combophy_init @ 0x1680380) ---- */

static int combophy_init_v1(struct charlotte_combophy_priv *priv)
{
	void __iomem *phy = priv->base;
	void __iomem *dp = priv->dp;
	u32 reg;

	/* 1-2. clock enable done by caller (opens gates first) */

	/* 3. dp_ctrl+0x54: clear bit1 */
	reg = phy_r32(dp, DPCTRL_RST_CFG);
	phy_w32(dp, DPCTRL_RST_CFG, reg & ~BIT(1));

	/* 4. dp_ctrl+0x10: set bit19 */
	reg = phy_r32(dp, DPCTRL_MODE);
	phy_w32(dp, DPCTRL_MODE, reg | BIT(19));

	/* 6. dp_ctrl+0x54: set bit1 */
	reg = phy_r32(dp, DPCTRL_RST_CFG);
	phy_w32(dp, DPCTRL_RST_CFG, reg | BIT(1));

	/* 7. PHY+0x10: mode table value */
	reg = priv->mode_type * 4 + priv->lane_index;
	if (reg < ARRAY_SIZE(combophy_mode_table))
		phy_w32(phy, COMBOPHY_MODE_SEL, combophy_mode_table[reg]);

	/* 9. PHY+0xa80: ssc ? set bit1 : clear bit1 */
	reg = phy_r32(phy, COMBOPHY_SSC_CTRL);
	if (priv->ssc_enabled) {
		reg |= BIT(1);
		/* SSC: clear bits[9:8], set 0x200; clear bits[11:10], set 0xc00 */
		reg &= ~GENMASK(9, 8);
		reg |= 0x200;
		reg &= ~GENMASK(11, 10);
		reg |= 0xc00;
	} else {
		reg &= ~BIT(1);
	}
	phy_w32(phy, COMBOPHY_SSC_CTRL, reg);

	/* 10. misc+0xa0: clear bit1 */
	if (priv->misc) {
		reg = phy_r32(priv->misc, MISC_CTRL_0xA0);
		phy_w32(priv->misc, MISC_CTRL_0xA0, reg & ~BIT(1));
	}

	return 0;
}

/* ---- Vendor V2 init (_combophy_v2_init @ 0x16805d0) ---- */

static int combophy_init_v2(struct charlotte_combophy_priv *priv)
{
	void __iomem *phy = priv->base;
	u32 reg;

	/* 4. [x19,#219]==0: misc+0x484 set bit0 */
	if (priv->misc && !priv->quirk_device) {
		reg = phy_r32(priv->misc, MISC_CTRL_0x484);
		phy_w32(priv->misc, MISC_CTRL_0x484, reg | BIT(0));
	}

	/* 5. PHY+0x10: mode table value */
	reg = priv->mode_type * 4 + priv->lane_index;
	if (reg < ARRAY_SIZE(combophy_mode_table))
		phy_w32(phy, COMBOPHY_MODE_SEL, combophy_mode_table[reg]);

	/* 6. mode==2 (USB3): misc DP config */
	if (priv->mode_type == 2 && priv->misc) {
		if (priv->quirk_device) {
			reg = phy_r32(phy, 0x20);
			phy_w32(phy, 0x20, reg | BIT(9));
		} else {
			reg = phy_r32(priv->misc, MISC_CTRL_0x380);
			phy_w32(priv->misc, MISC_CTRL_0x380, reg | BIT(0));
			reg = phy_r32(priv->misc, MISC_CTRL_0x378);
			phy_w32(priv->misc, MISC_CTRL_0x378, reg & ~GENMASK(3, 0));
			/* vendor: delay 0x68dbc (~36ms) */
			usleep_range(36000, 37000);
		}
	}

	/* 7. PHY+0xa80: ssc */
	reg = phy_r32(phy, COMBOPHY_SSC_CTRL);
	if (priv->ssc_enabled) {
		reg &= ~BIT(1);
		reg &= ~GENMASK(9, 8);
		reg |= 0x200;
		reg &= ~GENMASK(11, 10);
		reg |= 0xc00;
	} else {
		reg &= ~BIT(1);
	}
	phy_w32(phy, COMBOPHY_SSC_CTRL, reg);

	/* 8. PHY+0x2c: bits[2:0]=7, bits[6:3]=7 */
	reg = phy_r32(phy, COMBOPHY_MPHY_0);
	reg = (reg & ~GENMASK(2, 0)) | 0x7;
	phy_w32(phy, COMBOPHY_MPHY_0, reg);
	reg = phy_r32(phy, COMBOPHY_MPHY_0);
	reg = (reg & ~GENMASK(6, 3)) | (0x7 << 3);
	phy_w32(phy, COMBOPHY_MPHY_0, reg);

	return 0;
}

/* ---- Common: write MPHY tuning values (vendor combophy_init) ---- */

static void combophy_write_tuning(struct charlotte_combophy_priv *priv)
{
	void __iomem *phy = priv->base;

	/* vendor: PHY+0x2314/0x2714 <- priv+168, +0x2318/0x2718 <- +172, ... */
	phy_w32(phy, COMBOPHY_TXEQ_0, priv->tuning[0]);
	phy_w32(phy, COMBOPHY_TXEQ_1, priv->tuning[0]);
	phy_w32(phy, COMBOPHY_TXEQ2_0, priv->tuning[1]);
	phy_w32(phy, COMBOPHY_TXEQ2_1, priv->tuning[1]);
	phy_w32(phy, COMBOPHY_RXEQ_0, priv->tuning[2]);
	phy_w32(phy, COMBOPHY_RXEQ_1, priv->tuning[2]);
	phy_w32(phy, COMBOPHY_RXCTRL_0, priv->tuning[3]);
	phy_w32(phy, COMBOPHY_RXCTRL_1, priv->tuning[3]);
	phy_w32(phy, COMBOPHY_RXCTRL0_0, priv->tuning[4]);
	phy_w32(phy, COMBOPHY_RXCTRL0_1, priv->tuning[4]);
	phy_w32(phy, COMBOPHY_RXLOS_0, priv->tuning[5]);
	phy_w32(phy, COMBOPHY_RXLOS_1, priv->tuning[5]);
	phy_w32(phy, COMBOPHY_RXGSA_0, priv->tuning[6]);
	phy_w32(phy, COMBOPHY_RXGSA_1, priv->tuning[6]);
	phy_w32(phy, COMBOPHY_PLLCK, priv->tuning[7]);
	phy_w32(phy, COMBOPHY_TXVCM, priv->tuning[8]);
	if (priv->hiusbc) {
		phy_w32(phy, COMBOPHY_PLL0_0, priv->tuning[9]);
		phy_w32(phy, COMBOPHY_PLL0_1, priv->tuning[9]);
	}
}

/* ---- PHY ops ---- */

static int charlotte_combophy_init(struct phy *phy)
{
	struct charlotte_combophy_priv *priv = phy_get_drvdata(phy);
	int ret;

	/* vendor combophy_init @ 0x16809cc: [x19,#215] (DT "config-ssc")
	 * set → PHY is pre-configured by firmware (SSC spread-spectrum
	 * enabled), skip V1/V2 init AND MPHY tuning entirely. W515X DTS
	 * has config-ssc → this path (build197 ran full init and SErrored
	 * on MPHY regs because PHY config is firmware's job). */
	if (priv->ssc_enabled) {
		/* still release resets + open gates so DWC3 can talk to
		 * the firmware-configured PHY */
		combophy_open_hsdt1_gates(priv);
		combophy_misc_prereq(priv);
		dev_info(priv->dev, "config-ssc: PHY pre-configured, skip init\n");
		return 0;
	}

	/* Open hsdt1 CRG clock gates FIRST — without this, any PHY
	 * MMIO access raises async SError (0xbe000011, build195 panic).
	 * This replaces clk-extreme's clk_prepare_enable gate opening. */
	combophy_open_hsdt1_gates(priv);
	combophy_misc_prereq(priv);

	ret = clk_prepare_enable(priv->clk_apb);
	if (ret) {
		dev_err(priv->dev, "failed to enable APB clock: %d\n", ret);
		return ret;
	}
	ret = clk_prepare_enable(priv->clk_eusb);
	if (ret) {
		dev_err(priv->dev, "failed to enable eUSB clock: %d\n", ret);
		clk_disable_unprepare(priv->clk_apb);
		return ret;
	}
	if (priv->clk_mcu) {
		ret = clk_prepare_enable(priv->clk_mcu);
		if (ret)
			dev_warn(priv->dev, "MCU bus clock failed: %d\n", ret);
	}

	usleep_range(1000, 2000);

	if (priv->hiusbc)
		ret = combophy_init_v2(priv);
	else
		ret = combophy_init_v1(priv);

	/* MPHY tuning values after PHY clock is up */
	if (!ret)
		combophy_write_tuning(priv);

	clk_disable_unprepare(priv->clk_mcu);
	clk_disable_unprepare(priv->clk_eusb);
	clk_disable_unprepare(priv->clk_apb);

	return ret;
}

static int charlotte_combophy_exit(struct phy *phy)
{
	return 0;
}

static const struct phy_ops charlotte_combophy_ops = {
	.init		= charlotte_combophy_init,
	.exit		= charlotte_combophy_exit,
	.owner		= THIS_MODULE,
};

/* ---- of_xlate: select PHY by args[0] ---- */

static struct phy *charlotte_combophy_xlate(struct device *dev,
					    const struct of_phandle_args *args)
{
	struct charlotte_combophy_priv *priv = dev_get_drvdata(dev);

	if (args->args_count < 1)
		return ERR_PTR(-EINVAL);

	switch (args->args[0]) {
	case 0:
		return priv->phy_usb2;
	case 1:
		return priv->phy_usb3;
	default:
		return ERR_PTR(-EINVAL);
	}
}

/* ---- DT property parsing ---- */

static const char *const tuning_props[] = {
	"txdrvctrl", "txeqcoeff", "rxeqactrl", "rxctrl", "rxctrl0",
	"rxlosctrl", "rxgsactrl", "pll0ckgctrlr0", "txvcmctrl",
	"pll0sscgcntr0",
};

static int combophy_parse_dt(struct charlotte_combophy_priv *priv)
{
	struct device_node *np = priv->dev->of_node;
	u32 val;
	int i;

	priv->hiusbc = of_property_read_bool(np, "is-hiusbc");
	priv->ssc_enabled = of_property_read_bool(np, "config-ssc");
	priv->quirk_device = of_property_read_bool(np, "config-quirk-device");

	for (i = 0; i < ARRAY_SIZE(tuning_props); i++)
		if (!of_property_read_u32(np, tuning_props[i], &val))
			priv->tuning[i] = val;

	/* combophy-pre-unreset = <phandle op reg value mask>; value at idx 3 */
	if (!of_property_read_u32_index(np, "combophy-pre-unreset", 3, &val))
		priv->pre_unreset = val;
	if (!of_property_read_u32_index(np, "combophy-post-unreset", 3, &val))
		priv->post_unreset = val;

	return 0;
}

/* ---- Probe ---- */

static int charlotte_combophy_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct charlotte_combophy_priv *priv;
	struct phy_provider *provider;
	struct resource *res;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	platform_set_drvdata(pdev, priv);

	ret = combophy_parse_dt(priv);
	if (ret)
		return ret;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -ENODEV;
	priv->base = devm_ioremap_resource(dev, res);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	/* hsdt1 CRG — poke clock gates directly (no clk-extreme driver) */
	priv->hsdt1 = ioremap(HSDT1_CRG_ADDR, 0x1000);
	if (!priv->hsdt1)
		return -ENOMEM;

	/* usb_misc_ctrl + usb_dp_ctrl — of_parse_phandle like vendor */
	priv->misc = ioremap(0xefa02000, 0x1000);
	priv->dp = ioremap(0xefa70000, 0x1000);

	priv->clk_apb = devm_clk_get(dev, "clk_usb31phy_apb");
	if (IS_ERR(priv->clk_apb))
		return PTR_ERR(priv->clk_apb);
	priv->clk_eusb = devm_clk_get(dev, "clk_hsdt1_eusb");
	if (IS_ERR(priv->clk_eusb))
		return PTR_ERR(priv->clk_eusb);
	priv->clk_mcu = devm_clk_get_optional(dev, "clk_usbdp_mcubus");
	if (IS_ERR(priv->clk_mcu))
		priv->clk_mcu = NULL;

	priv->phy_usb2 = devm_phy_create(dev, NULL, &charlotte_combophy_ops);
	if (IS_ERR(priv->phy_usb2))
		return PTR_ERR(priv->phy_usb2);
	phy_set_drvdata(priv->phy_usb2, priv);

	priv->phy_usb3 = devm_phy_create(dev, NULL, &charlotte_combophy_ops);
	if (IS_ERR(priv->phy_usb3))
		return PTR_ERR(priv->phy_usb3);
	phy_set_drvdata(priv->phy_usb3, priv);

	provider = devm_of_phy_provider_register(dev, charlotte_combophy_xlate);
	if (IS_ERR(provider))
		return PTR_ERR(provider);
	priv->provider = provider;

	dev_info(dev, "combophy PHY registered (v2=%d, ssc=%d)\n",
		 priv->hiusbc, priv->ssc_enabled);

	return 0;
}

static const struct of_device_id charlotte_combophy_match[] = {
	{ .compatible = "hisilicon,combophy-phy" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, charlotte_combophy_match);

static struct platform_driver charlotte_combophy_driver = {
	.probe	= charlotte_combophy_probe,
	.driver	= {
		.name		= "charlotte-combophy",
		.of_match_table	= charlotte_combophy_match,
	},
};
module_platform_driver(charlotte_combophy_driver);

MODULE_AUTHOR("W515X Porting Team");
MODULE_DESCRIPTION("Kirin 9000C combophy PHY driver (USB3/DP combo PHY)");
MODULE_LICENSE("GPL");
