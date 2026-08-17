// SPDX-License-Identifier: GPL-2.0-only
/*
 * RTC driver for HiSilicon V500 SoC RTC (Kirin 9000C)
 *
 * Register map (6 registers):
 *   0x04 W  SET_TIME       - write seconds since epoch to set time
 *   0x08 W  SET_ALARM      - write seconds since epoch to set alarm
 *   0x10 W  INT_CLR        - write to clear alarm interrupt
 *   0x14 RW ALM_EN         - bit 0: alarm enable
 *   0x18 R  READ_ALARM     - read alarm time (seconds)
 *   0x20 R  READ_TIME      - read current time (seconds)
 *
 * Supports dual IRQ: SOC RTC + PMU RTC.
 * Software time delta compensation for hardware clock drift.
 *
 * Based on reverse engineering of vendor kernel 5.10.97-29-9000c.
 */

#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/rtc.h>
#include <linux/io.h>
#include <linux/interrupt.h>
#include <linux/of.h>

#define SOC_RTC_SET_TIME	0x04
#define SOC_RTC_SET_ALARM	0x08
#define SOC_RTC_INT_CLR		0x10
#define SOC_RTC_ALM_EN		0x14
#define SOC_RTC_READ_ALARM	0x18
#define SOC_RTC_READ_TIME	0x20

#define SOC_RTC_ALM_EN_BIT	BIT(0)

struct hisi_v500_rtc {
	struct rtc_device *rtc;
	void __iomem *base;
	int soc_irq;
	int pmu_irq;
	u32 hw_time_snapshot;
	s64 delta;
};

static irqreturn_t hisi_v500_rtc_interrupt(int irq, void *data)
{
	struct hisi_v500_rtc *priv = data;

	writel(1, priv->base + SOC_RTC_INT_CLR);
	rtc_update_irq(priv->rtc, 1, RTC_AF | RTC_IRQF);

	return IRQ_HANDLED;
}

static int hisi_v500_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct hisi_v500_rtc *priv = dev_get_drvdata(dev);
	u32 hw_time;
	time64_t time;

	hw_time = readl(priv->base + SOC_RTC_READ_TIME);
	priv->hw_time_snapshot = hw_time;
	time = (time64_t)hw_time + priv->delta;

	rtc_time64_to_tm(time, tm);

	return 0;
}

static int hisi_v500_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct hisi_v500_rtc *priv = dev_get_drvdata(dev);
	time64_t time;

	time = rtc_tm_to_time64(tm);

	/* vendor order (soc_rtc_set_time 0x1573a68): write SET_TIME FIRST,
	 * then read the counter; delta = time - counter (≈0 because SET_TIME
	 * programs the counter directly). Reading BEFORE the write made
	 * delta = time - old_counter, then read = counter + delta double-
	 * counts → reads came out decades off (2083/2013). */
	writel((u32)time, priv->base + SOC_RTC_SET_TIME);
	priv->hw_time_snapshot = readl(priv->base + SOC_RTC_READ_TIME);
	priv->delta = time - (time64_t)priv->hw_time_snapshot;

	return 0;
}

static int hisi_v500_rtc_read_alarm(struct device *dev, struct rtc_wkalrm *alrm)
{
	struct hisi_v500_rtc *priv = dev_get_drvdata(dev);
	u32 alm_en;
	u32 alm_time;

	alm_time = readl(priv->base + SOC_RTC_READ_ALARM);
	rtc_time64_to_tm((time64_t)alm_time + priv->delta, &alrm->time);

	alm_en = readl(priv->base + SOC_RTC_ALM_EN);
	alrm->enabled = !!(alm_en & SOC_RTC_ALM_EN_BIT);

	return 0;
}

static int hisi_v500_rtc_set_alarm(struct device *dev, struct rtc_wkalrm *alrm)
{
	struct hisi_v500_rtc *priv = dev_get_drvdata(dev);
	time64_t time;

	time = rtc_tm_to_time64(&alrm->time) - priv->delta;
	writel((u32)time, priv->base + SOC_RTC_SET_ALARM);

	if (alrm->enabled)
		writel(readl(priv->base + SOC_RTC_ALM_EN) | SOC_RTC_ALM_EN_BIT,
		       priv->base + SOC_RTC_ALM_EN);
	else
		writel(readl(priv->base + SOC_RTC_ALM_EN) & ~SOC_RTC_ALM_EN_BIT,
		       priv->base + SOC_RTC_ALM_EN);

	return 0;
}

static int hisi_v500_rtc_alarm_irq_enable(struct device *dev, unsigned int enabled)
{
	struct hisi_v500_rtc *priv = dev_get_drvdata(dev);
	u32 val;

	val = readl(priv->base + SOC_RTC_ALM_EN);
	if (enabled)
		val |= SOC_RTC_ALM_EN_BIT;
	else
		val &= ~SOC_RTC_ALM_EN_BIT;
	writel(val, priv->base + SOC_RTC_ALM_EN);

	return 0;
}

static const struct rtc_class_ops hisi_v500_rtc_ops = {
	.read_time	= hisi_v500_rtc_read_time,
	.set_time	= hisi_v500_rtc_set_time,
	.read_alarm	= hisi_v500_rtc_read_alarm,
	.set_alarm	= hisi_v500_rtc_set_alarm,
	.alarm_irq_enable = hisi_v500_rtc_alarm_irq_enable,
};

static int hisi_v500_rtc_probe(struct platform_device *pdev)
{
	struct hisi_v500_rtc *priv;
	struct device *dev = &pdev->dev;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	priv->soc_irq = platform_get_irq(pdev, 0);
	if (priv->soc_irq < 0)
		return priv->soc_irq;

	priv->pmu_irq = platform_get_irq_optional(pdev, 1);

	priv->rtc = devm_rtc_allocate_device(dev);
	if (IS_ERR(priv->rtc))
		return PTR_ERR(priv->rtc);

	priv->rtc->ops = &hisi_v500_rtc_ops;
	priv->rtc->range_max = U32_MAX;

	platform_set_drvdata(pdev, priv);

	ret = devm_request_irq(dev, priv->soc_irq, hisi_v500_rtc_interrupt,
			       IRQF_SHARED, "hisi-v500-rtc-soc", priv);
	if (ret) {
		dev_err(dev, "failed to request SOC RTC IRQ %d: %d\n",
			priv->soc_irq, ret);
		return ret;
	}

	if (priv->pmu_irq > 0) {
		ret = devm_request_irq(dev, priv->pmu_irq,
				       hisi_v500_rtc_interrupt,
				       IRQF_SHARED, "hisi-v500-rtc-pmu", priv);
		if (ret)
			dev_warn(dev, "failed to request PMU RTC IRQ %d: %d\n",
				 priv->pmu_irq, ret);
	}

	return devm_rtc_register_device(priv->rtc);
}

static const struct of_device_id hisi_v500_rtc_of_match[] = {
	{ .compatible = "hisilicon,soc-rtc", },
	{ }
};
MODULE_DEVICE_TABLE(of, hisi_v500_rtc_of_match);

static struct platform_driver hisi_v500_rtc_driver = {
	.probe	= hisi_v500_rtc_probe,
	.driver	= {
		.name = "hisi-v500-rtc",
		.of_match_table = hisi_v500_rtc_of_match,
	},
};
module_platform_driver(hisi_v500_rtc_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Huawei W515X Mainline Port");
MODULE_DESCRIPTION("HiSilicon V500 SoC RTC driver");
