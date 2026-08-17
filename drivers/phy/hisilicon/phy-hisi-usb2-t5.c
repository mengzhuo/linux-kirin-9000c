// SPDX-License-Identifier: GPL-2.0
/*
 * USB2 PHY for Kirin 9000C (W515X) — minimal port of vendor usb2-phy-t5.
 *
 * vendor DTS (w515x-vendor.dts, usb2_phy node):
 *   phy-reset   = <hsdt1crg 0 0x20 0x8080 0>
 *   phy-unreset = <hsdt1crg 0 0x24 0x80 0>
 *                 <hsdt1crg 0 0x24 0x8000 0>
 *   clocks      = clk_usb2phy_ref, pclk_usb2phy
 *
 * hsdt1crg = 0xefb02000 (same CRG as SDHCI clk_sd). The vendor driver
 * writes reset/clear registers at CRG+0x20 (SET) / CRG+0x24 (CLEAR).
 * Per clkgate_separated semantics (AGENTS #42): SET=reg_base+0, CLEAR=+4.
 * Here reg_base=0x20 => SET=0x20, CLEAR=0x24. Writes to +0x24 release
 * the bits (write 0x80 then 0x8000).
 */
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/phy/phy.h>
#include <linux/of.h>
#include <linux/io.h>
#include <linux/of_address.h>
#include <linux/delay.h>
#include <linux/clk.h>

#define USB2PHY_HSDT1CRG_ADDR	0xefb02000
#define USB2PHY_CRG_UNRESET	0x24	/* CLEAR reg (release reset) */

/* USB2 PHY syscon (vendor hsdt1crg_usb20_phy@efab0000, phandle 0x15e).
 * calibrate-para: <0x15e 2 0x30 0x37df 0x3fff> — reg 0x30, value 0x37df,
 * mask 0x3fff, op 2 (RMW). HS enumeration needs this calibration. */
#define USB2PHY_SYSCON_ADDR	0xefab0000
#define USB2PHY_CALIBRATE_REG	0x30
#define USB2PHY_CALIBRATE_VAL	0x37df
#define USB2PHY_CALIBRATE_MASK	0x3fff

struct usb2phy_t5_priv {
	void __iomem *crg;
	void __iomem *syscon;
};

static int usb2phy_t5_init(struct phy *phy)
{
	struct usb2phy_t5_priv *priv = phy_get_drvdata(phy);
	u32 reg;

	writel(0x80, priv->crg + USB2PHY_CRG_UNRESET);
	writel(0x8000, priv->crg + USB2PHY_CRG_UNRESET);
	dmb(oshst);
	usleep_range(1000, 2000);

	/* vendor calibrate-para: RMW syscon+0x30: (val & ~0x3fff) | 0x37df */
	reg = readl(priv->syscon + USB2PHY_CALIBRATE_REG);
	dmb(oshld);
	reg = (reg & ~USB2PHY_CALIBRATE_MASK) | USB2PHY_CALIBRATE_VAL;
	dmb(oshst);
	writel(reg, priv->syscon + USB2PHY_CALIBRATE_REG);

	return 0;
}

static int usb2phy_t5_exit(struct phy *phy)
{
	return 0;
}

static const struct phy_ops usb2phy_t5_ops = {
	.init		= usb2phy_t5_init,
	.exit		= usb2phy_t5_exit,
	.owner		= THIS_MODULE,
};

static int usb2phy_t5_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct usb2phy_t5_priv *priv;
	struct phy_provider *provider;
	struct phy *phy;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	/* vendor usb2_phy node has no reg; unreset targets hsdt1crg 0xefb02000 */
	priv->crg = ioremap(USB2PHY_HSDT1CRG_ADDR, 0x1000);
	if (!priv->crg)
		return -ENOMEM;

	priv->syscon = ioremap(USB2PHY_SYSCON_ADDR, 0x1000);
	if (!priv->syscon) {
		iounmap(priv->crg);
		return -ENOMEM;
	}

	phy = devm_phy_create(dev, NULL, &usb2phy_t5_ops);
	if (IS_ERR(phy)) {
		iounmap(priv->crg);
		return PTR_ERR(phy);
	}

	phy_set_drvdata(phy, priv);
	provider = devm_of_phy_provider_register(dev, of_phy_simple_xlate);

	dev_info(dev, "usb2-phy-t5: hsdt1crg unreset ready\n");
	return PTR_ERR_OR_ZERO(provider);
}

static const struct of_device_id usb2phy_t5_of_match[] = {
	{ .compatible = "hisilicon,usb2-phy-t5" },
	{ }
};
MODULE_DEVICE_TABLE(of, usb2phy_t5_of_match);

static struct platform_driver usb2phy_t5_driver = {
	.probe	= usb2phy_t5_probe,
	.driver	= {
		.name	= "usb2-phy-t5",
		.of_match_table = usb2phy_t5_of_match,
	},
};
module_platform_driver(usb2phy_t5_driver);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("Kirin 9000C USB2 PHY (t5) minimal driver");
