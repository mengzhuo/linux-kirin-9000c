// SPDX-License-Identifier: GPL-2.0-only
/*
 * PMIC RTC driver for HiSilicon Kirin 9000C (W515X)
 *
 * Compatible "rtc-spmi": battery-backed free-running counter on the SPMI
 * PMIC (base 0x6000). Registers are raw 32-bit little-endian seconds,
 * NOT BCD. No regmap/nvmem/uefi logic - direct spmi_ext_register_readl/writel.
 *
 * Register map (see .sisyphus/notepads/9000c-soc-port/pmic-rtc-regmap.md):
 *   +0x00  R  RTC counter  (free-running seconds, battery-backed)
 *   +0x04  W  Alarm match  (write 0 = disarm)
 *   +0x08  W  Time load    (absolute time64 seconds)
 */
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/rtc.h>
#include <linux/spmi.h>
#include <linux/unaligned.h>

#define PMIC_RTC_BASE_DEFAULT	0x6000
#define PMIC_RTC_OFF_COUNTER	0x00
#define PMIC_RTC_OFF_ALARM	0x04
#define PMIC_RTC_OFF_TIME_LOAD	0x08

struct spmi_rtc {
	struct device		*dev;
	struct rtc_device	*rtc;
	u16			base;
};

static int spmi_rtc_read_time(struct device *dev, struct rtc_time *tm)
{
	struct spmi_rtc *rtc = dev_get_drvdata(dev);
	u8 buf[4];
	int rc;

	rc = spmi_ext_register_readl(to_spmi_device(dev), rtc->base +
				     PMIC_RTC_OFF_COUNTER, buf, sizeof(buf));
	if (rc)
		return rc;

	rtc_time64_to_tm(get_unaligned_le32(buf), tm);
	return 0;
}

static int spmi_rtc_set_time(struct device *dev, struct rtc_time *tm)
{
	struct spmi_rtc *rtc = dev_get_drvdata(dev);
	u8 buf[4];

	put_unaligned_le32(rtc_tm_to_time64(tm), buf);
	return spmi_ext_register_writel(to_spmi_device(dev), rtc->base +
					PMIC_RTC_OFF_TIME_LOAD, buf,
					sizeof(buf));
}

/* Alarm needs NVE partition id + FFA-wrapped SMC 0xc3000600 (TODO) */
static int spmi_rtc_read_alarm(struct device *dev, struct rtc_wkalrm *alrm)
{
	return -EINVAL;
}

static int spmi_rtc_set_alarm(struct device *dev, struct rtc_wkalrm *alrm)
{
	return -EINVAL;
}

static int spmi_rtc_alarm_irq_enable(struct device *dev, unsigned int enabled)
{
	return -EINVAL;
}

static const struct rtc_class_ops spmi_rtc_ops = {
	.read_time	= spmi_rtc_read_time,
	.set_time	= spmi_rtc_set_time,
	.read_alarm	= spmi_rtc_read_alarm,
	.set_alarm	= spmi_rtc_set_alarm,
	.alarm_irq_enable = spmi_rtc_alarm_irq_enable,
};

static int spmi_rtc_probe(struct spmi_device *sdev)
{
	struct device *dev = &sdev->dev;
	struct spmi_rtc *rtc;
	u32 base = PMIC_RTC_BASE_DEFAULT;

	of_property_read_u32(dev->of_node, "pmic-rtc-base", &base);

	rtc = devm_kzalloc(dev, sizeof(*rtc), GFP_KERNEL);
	if (!rtc)
		return -ENOMEM;

	rtc->dev = dev;
	rtc->base = base;
	dev_set_drvdata(dev, rtc);

	rtc->rtc = devm_rtc_allocate_device(dev);
	if (IS_ERR(rtc->rtc))
		return PTR_ERR(rtc->rtc);

	rtc->rtc->ops = &spmi_rtc_ops;
	rtc->rtc->range_max = U32_MAX;

	return devm_rtc_register_device(rtc->rtc);
}

static const struct of_device_id spmi_rtc_of_match[] = {
	{ .compatible = "rtc-spmi" },
	{}
};
MODULE_DEVICE_TABLE(of, spmi_rtc_of_match);

static struct spmi_driver spmi_rtc_driver = {
	.driver = {
		.name	= "rtc-spmi",
		.of_match_table = spmi_rtc_of_match,
	},
	.probe	= spmi_rtc_probe,
};
module_spmi_driver(spmi_rtc_driver);

MODULE_DESCRIPTION("HiSilicon Kirin 9000C PMIC SPMI RTC driver");
MODULE_LICENSE("GPL");
