// SPDX-License-Identifier: GPL-2.0-only
/*
 * HiSilicon V500 Watchdog Timer (WDTv500) driver
 *
 * Based on ARM SP805 watchdog register layout with HiSilicon extensions.
 * Compatible: "hisilicon,wdtv500" @ 0xFF4E1000 on Kirin 9000C.
 */
#include <linux/clk.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/watchdog.h>

/*
 * WDTv500 register layout (from vendor hiv500_wdt reverse engineering,
 * reverse-kernel-report/watchdog-rtc-gpio-pwm-rng.md — NOT SP805 compatible).
 * Base 0xFF4E1000; all accesses must follow the unlock sequence in
 * wdtv500_config() first.
 */
#define WDTV500_UNLOCK		0x000	/* write 0x1AAEE533 to unlock */
#define WDTV500_CTRL		0x004	/* write 1 = enable counter */
#define WDTV500_LOAD		0x00C	/* counter reload value */
#define WDTV500_PRESCALE		0x010	/* timeout load / prescale */
#define WDTV500_IRQ_EN		0x014	/* write 1 = enable IRQ */
#define WDTV500_IRQ_CLR		0x018	/* write 1 = clear pending IRQ */
#define WDTV500_CFG2		0x01C	/* write 1 */
#define WDTV500_DISABLE1		0x020	/* write 1 = stop */
#define WDTV500_DISABLE2		0x024	/* write 1 = stop */
#define WDTV500_STATUS		0x02C	/* read: overflow/status flag */
#define WDTV500_COUNTER		0x030	/* read: current countdown */

#define WDTV500_UNLOCK_MAGIC	0x1AAEE533

struct wdtv500 {
	struct watchdog_device	wdd;
	void __iomem		*base;
	struct clk		*clk;
	unsigned long		rate;
};

static void wdtv500_config(struct wdtv500 *wdt, u32 load_val, u32 timeout)
{
	/* Vendor wdt_config unlock + load sequence */
	writel(WDTV500_UNLOCK_MAGIC, wdt->base + WDTV500_UNLOCK);
	writel(load_val, wdt->base + WDTV500_LOAD);
	writel(timeout, wdt->base + WDTV500_PRESCALE);
	writel(1, wdt->base + WDTV500_IRQ_EN);
	writel(1, wdt->base + WDTV500_IRQ_CLR);
	writel(1, wdt->base + WDTV500_CFG2);
	writel(0, wdt->base + WDTV500_DISABLE1);
	writel(0, wdt->base + WDTV500_DISABLE2);
	writel(1, wdt->base + WDTV500_CTRL);
	readl(wdt->base + WDTV500_UNLOCK);	/* barrier reads */
	readl(wdt->base + WDTV500_CTRL);
}

static int wdtv500_start(struct watchdog_device *wdd)
{
	struct wdtv500 *wdt = watchdog_get_drvdata(wdd);

	wdtv500_config(wdt, wdd->timeout * wdt->rate,
		       wdd->timeout * wdt->rate);

	return 0;
}

static int wdtv500_stop(struct watchdog_device *wdd)
{
	struct wdtv500 *wdt = watchdog_get_drvdata(wdd);

	writel(WDTV500_UNLOCK_MAGIC, wdt->base + WDTV500_UNLOCK);
	writel(1, wdt->base + WDTV500_DISABLE1);
	writel(1, wdt->base + WDTV500_DISABLE2);
	writel(0, wdt->base + WDTV500_IRQ_EN);
	writel(0, wdt->base + WDTV500_CTRL);

	return 0;
}

static int wdtv500_ping(struct watchdog_device *wdd)
{
	struct wdtv500 *wdt = watchdog_get_drvdata(wdd);

	writel(WDTV500_UNLOCK_MAGIC, wdt->base + WDTV500_UNLOCK);
	writel(wdd->timeout * wdt->rate, wdt->base + WDTV500_LOAD);
	writel(1, wdt->base + WDTV500_IRQ_CLR);

	return 0;
}

static unsigned int wdtv500_get_timeleft(struct watchdog_device *wdd)
{
	struct wdtv500 *wdt = watchdog_get_drvdata(wdd);

	return readl(wdt->base + WDTV500_COUNTER) / wdt->rate;
}

static irqreturn_t wdtv500_irq(int irq, void *data)
{
	struct wdtv500 *wdt = data;

	writel(WDTV500_UNLOCK_MAGIC, wdt->base + WDTV500_UNLOCK);
	writel(1, wdt->base + WDTV500_IRQ_CLR);

	return IRQ_HANDLED;
}

static const struct watchdog_info wdtv500_info = {
	.identity	= "HiSilicon WDTv500",
	.options	= WDIOF_SETTIMEOUT | WDIOF_KEEPALIVEPING |
			  WDIOF_MAGICCLOSE | WDIOF_CARDRESET,
};

static const struct watchdog_ops wdtv500_ops = {
	.owner		= THIS_MODULE,
	.start		= wdtv500_start,
	.stop		= wdtv500_stop,
	.ping		= wdtv500_ping,
	.get_timeleft	= wdtv500_get_timeleft,
};

static int wdtv500_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct wdtv500 *wdt;
	int irq, ret;

	wdt = devm_kzalloc(dev, sizeof(*wdt), GFP_KERNEL);
	if (!wdt)
		return -ENOMEM;

	wdt->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(wdt->base))
		return PTR_ERR(wdt->base);

	wdt->clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(wdt->clk))
		return dev_err_probe(dev, PTR_ERR(wdt->clk),
				     "failed to get clock\n");

	wdt->rate = clk_get_rate(wdt->clk);
	if (!wdt->rate)
		return dev_err_probe(dev, -EINVAL, "invalid clock rate\n");

	irq = platform_get_irq_optional(pdev, 0);
	if (irq > 0) {
		ret = devm_request_irq(dev, irq, wdtv500_irq, 0,
				       "wdtv500", wdt);
		if (ret)
			return ret;
	}

	wdt->wdd.info		= &wdtv500_info;
	wdt->wdd.ops		= &wdtv500_ops;
	wdt->wdd.parent		= dev;
	wdt->wdd.min_timeout	= 1;
	wdt->wdd.max_timeout	= U32_MAX / wdt->rate;
	wdt->wdd.timeout	= min_t(unsigned int, 24, wdt->wdd.max_timeout);

	watchdog_set_drvdata(&wdt->wdd, wdt);
	watchdog_init_timeout(&wdt->wdd, 0, dev);

	/* Disable hardware watchdog on probe — userspace enables it */
	wdtv500_stop(&wdt->wdd);

	watchdog_stop_on_reboot(&wdt->wdd);
	watchdog_stop_on_unregister(&wdt->wdd);

	return devm_watchdog_register_device(dev, &wdt->wdd);
}

static const struct of_device_id wdtv500_of_match[] = {
	{ .compatible = "hisilicon,wdtv500" },
	{ }
};
MODULE_DEVICE_TABLE(of, wdtv500_of_match);

static struct platform_driver wdtv500_driver = {
	.probe	= wdtv500_probe,
	.driver	= {
		.name		= "wdtv500",
		.of_match_table	= wdtv500_of_match,
	},
};
module_platform_driver(wdtv500_driver);

MODULE_DESCRIPTION("HiSilicon V500 Watchdog Timer driver");
MODULE_LICENSE("GPL");
