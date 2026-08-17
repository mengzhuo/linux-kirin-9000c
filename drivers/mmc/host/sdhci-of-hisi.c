// SPDX-License-Identifier: GPL-2.0
/*
 * SDHCI driver for HiSilicon Kirin 9000C (Scorpio/Zodiac) SDHCI controller
 *
 * Register layout (vendor-reversed from sdhci_zodiac.c):
 *   +0x2C  SDHCI_CLOCK_CONTROL  — standard SDHCI enable/disable
 *   +0x80  private clock config  — bits[12:8] divider, vendor-specific
 *   +0x24  private reset/status  — write 3 = assert reset, bit20 = ready
 *   +0x400 private signaling     — write 0x100000 for 1.8V mode
 *
 * Clock: clk_sd fixed-clock at 120.375 MHz (from vendor clk_summary.txt).
 * The vendor calls clk_set_rate() + clk_prepare_enable() but with a
 * fixed-clock these are no-ops; the +0x80 divider controls output freq.
 *
 * Reset at +0x24: traced from sdhci_zodiac_hardware_reset.
 * The ioremap'd SDHCI base (reg property) is loaded from priv+64 via
 * get_resource, then +0x24 is the controller's private reset register
 * (NOT GPIO, NOT CRG — see reverse-kernel-report/sdhci-zodiac.md §移植更新).
 */

#include <linux/clk.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>

#include "sdhci-pltfm.h"

/* Scorpio private register offsets (vendor, not standard SDHCI) */
#define SDHCI_SCORPIO_CLK_CFG	0x80	/* clock divider config */
#define  SCORPIO_CLK_DIV_MASK	GENMASK(12, 8)
#define  SCORPIO_CLK_DIV_SHIFT	8

#define SDHCI_SCORPIO_HW_RST	0x24	/* private reset/status register */
#define  SCORPIO_RST_ASSERT	0x3
#define  SCORPIO_RST_READY	BIT(20)

#define SDHCI_SCORPIO_SIGNAL	0x400	/* 1.8V signaling register */
#define  SCORPIO_SIGNAL_1V8	0x100000

/* HSDT1 CRG @ 0xEFB02000 — reverse-traced from vendor clk-extreme binary.
 * clk_sd (DIV[2]): +0x04, mask 0xB40000 always OR'd in by set_rate.
 * hclk_sd (MUX[0]): +0xAC, mask 0x60 tentative.  See sdhci-zodiac.md. */
#define HSDT1_CRG_BASE		0xEFB02000
#define HSDT1_CRG_SIZE		0x1000
#define HSDT1_CRG_SD_PLL_REG	0x00	/* clk_sdpll fsm PLL (reg_off=0, bit=0) */
#define HSDT1_CRG_SD_CLK_REG	0x04
#define  HSDT1_SD_CLK_MASK	0x00B40000
#define  HSDT1_SD_CLK_DIV_SHIFT	1
#define HSDT1_CRG_SD_HCLK_REG	0xAC
#define  HSDT1_SD_HCLK_MASK	0x00000060

struct sdhci_scorpio_priv {
	struct clk *clk;
	void __iomem *crg_base;
};

static int sdhci_scorpio_enable_hsdt1_crg_gates(struct device *dev,
						struct sdhci_scorpio_priv *priv)
{
	u32 val;

	priv->crg_base = devm_ioremap(dev, HSDT1_CRG_BASE, HSDT1_CRG_SIZE);
	if (!priv->crg_base)
		return -ENOMEM;

	val = readl(priv->crg_base);
	dev_info(dev, "HSDT1 CRG read test: 0x%08x\n", val);

	/* [DEC] clk_sdpll = hsdt1 fsm PLL (reg_off=0, bit=0). Enable before
	 * touching clk_sd gate — missing parent (AGENTS #72). */
	writel(0x10001, priv->crg_base + HSDT1_CRG_SD_PLL_REG);
	dmb(oshst);

	val = readl(priv->crg_base + HSDT1_CRG_SD_CLK_REG);
	val |= HSDT1_SD_CLK_MASK;
	val &= ~(GENMASK(HSDT1_SD_CLK_DIV_SHIFT + 5, HSDT1_SD_CLK_DIV_SHIFT));
	val |= (8 << HSDT1_SD_CLK_DIV_SHIFT);
	writel(val, priv->crg_base + HSDT1_CRG_SD_CLK_REG);

	val = readl(priv->crg_base + HSDT1_CRG_SD_HCLK_REG);
	val |= HSDT1_SD_HCLK_MASK;
	writel(val, priv->crg_base + HSDT1_CRG_SD_HCLK_REG);

	return 0;
}

static void sdhci_scorpio_set_clock(struct sdhci_host *host, unsigned int clock)
{
	struct sdhci_pltfm_host *pltfm = sdhci_priv(host);
	u32 val;

	/* Standard SDHCI clock control at +0x2C (enable/disable/divider) */
	sdhci_set_clock(host, clock);

	/*
	 * Vendor +0x80 register: clear and re-set the clock divider field.
	 * The vendor mask is 0xF0E0E0FF (clears bits 8-12, 16-20, 24-28).
	 * For now we only touch the primary divider (bits 12:8); secondary
	 * and tertiary divider fields (16:20, 24:28) left at reset default.
	 * TODO: write secondary/tertiary dividers once clock table reverse
	 * is complete (sdhci-zodiac.md 附录: 时钟配置表).
	 */
	val = sdhci_readl(host, SDHCI_SCORPIO_CLK_CFG);
	val &= ~SCORPIO_CLK_DIV_MASK;
	/* ponytail: divider=0 means use the SDHCI-level divider at +0x2C.
	 * Full clock-table lookup (vendor's 40-byte entries) deferred until
	 * tuning/SDFREQ is needed. */
	sdhci_writel(host, val, SDHCI_SCORPIO_CLK_CFG);

	clk_prepare_enable(pltfm->clk);
}

static void sdhci_scorpio_set_uhs_signaling(struct sdhci_host *host,
					     unsigned int timing)
{
	/* Standard UHS signaling in HOST_CONTROL2 (+0x3E) */
	sdhci_set_uhs_signaling(host, timing);

	/*
	 * Vendor also writes to +0x400 for 1.8V signaling.
	 * Traced from sdhci_zodiac_voltage_switch: when signaling
	 * at 1.8V, write 0x100000 to ioaddr + 0x400.
	 */
	if (timing >= MMC_TIMING_UHS_SDR50)
		sdhci_writel(host, SCORPIO_SIGNAL_1V8,
			     SDHCI_SCORPIO_SIGNAL);
}

static const struct sdhci_ops sdhci_scorpio_ops = {
	.set_clock		= sdhci_scorpio_set_clock,
	.set_bus_width		= sdhci_set_bus_width,
	.reset			= sdhci_reset,
	.set_uhs_signaling	= sdhci_scorpio_set_uhs_signaling,
};

static const struct sdhci_pltfm_data sdhci_scorpio_pdata = {
	.quirks  = SDHCI_QUIRK_BROKEN_CARD_DETECTION,
	.quirks2 = SDHCI_QUIRK2_PRESET_VALUE_BROKEN,
	.ops = &sdhci_scorpio_ops,
};

static int sdhci_scorpio_probe(struct platform_device *pdev)
{
	struct sdhci_host *host;
	struct sdhci_pltfm_host *pltfm;
	struct sdhci_scorpio_priv *priv;
	int ret;
	u32 val;

	host = sdhci_pltfm_init(pdev, &sdhci_scorpio_pdata,
				sizeof(*priv));
	if (IS_ERR(host))
		return PTR_ERR(host);

	pltfm = sdhci_priv(host);
	priv = sdhci_pltfm_priv(pltfm);

	priv->clk = devm_clk_get_optional(&pdev->dev, "ciu");
	if (IS_ERR(priv->clk)) {
		ret = PTR_ERR(priv->clk);
		dev_err(&pdev->dev, "failed to get ciu clock: %d\n", ret);
		return ret;
	}

	pltfm->clk = priv->clk;

	ret = clk_prepare_enable(priv->clk);
	if (ret) {
		dev_err(&pdev->dev, "failed to enable ciu clock: %d\n", ret);
		return ret;
	}

	ret = sdhci_scorpio_enable_hsdt1_crg_gates(&pdev->dev, priv);
	if (ret) {
		dev_err(&pdev->dev,
			"HSDT1 CRG gate enable failed (%d)\n", ret);
		return ret;
	}

	/*
	 * Vendor hardware reset: write 3 to the controller's private
	 * reset register at ioaddr + 0x24, then wait for ready (bit 20).
	 * Traced from sdhci_zodiac_hardware_reset (0x15c8a38):
	 *   writel(0x3, base + 0x24); __const_udelay(429500);
	 * __const_udelay(429500) ≈ udelay(100) (429500 = 100 * 0x10C7).
	 * +0x24 is within the SDHCI controller reg space (0xEFB01000+0x24),
	 * not GPIO, not CRG — confirmed by get_resource storing ioremap
	 * result at priv+64 and hardware_reset loading from that same offset.
	 */
	sdhci_writel(host, SCORPIO_RST_ASSERT, SDHCI_SCORPIO_HW_RST);
	usleep_range(100, 200);

	ret = readl_poll_timeout(host->ioaddr + SDHCI_SCORPIO_HW_RST,
				 val, val & SCORPIO_RST_READY,
				 1000, 100000);
	if (ret)
		dev_warn(&pdev->dev,
			 "timeout waiting for controller ready (+0x24=0x%x)\n",
			 val);

	sdhci_get_of_property(pdev);

	ret = sdhci_add_host(host);
	if (ret) {
		dev_err(&pdev->dev, "sdhci_add_host failed: %d\n", ret);
		clk_disable_unprepare(priv->clk);
		return ret;
	}

	return 0;
}

static const struct of_device_id sdhci_scorpio_of_match[] = {
	{ .compatible = "hisilicon,scorpio-sdhci" },
	{ }
};
MODULE_DEVICE_TABLE(of, sdhci_scorpio_of_match);

static struct platform_driver sdhci_scorpio_driver = {
	.driver = {
		.name		= "sdhci-scorpio",
		.probe_type	= 0,
		.of_match_table	= sdhci_scorpio_of_match,
		.pm		= &sdhci_pltfm_pmops,
	},
	.probe	= sdhci_scorpio_probe,
	.remove	= sdhci_pltfm_remove,
};

module_platform_driver(sdhci_scorpio_driver);

MODULE_DESCRIPTION("HiSilicon Kirin 9000C SDHCI OF driver");
MODULE_LICENSE("GPL v2");
