// SPDX-License-Identifier: GPL-2.0
/*
 * PWM driver for HiSilicon Kirin 9000C (Charlotte) SoC
 *
 * Supports two PWM controller variants found in the vendor kernel:
 *   "hisilicon,pwm"  — general-purpose PWM (hisi_pwm)
 *   "hisilicon,blpwm" — backlight PWM with capture support (blpwm)
 *
 * Register layout reverse-engineered from vendor kernel 5.10.97-29-9000c
 * disassembly (hisi_pwm_probe, hisi_pwm_apply_state, hisi_pwm_get_state,
 * blpwm_probe, blpwm_apply_state, blpwm_get_state, blpwm_capture).
 */

#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pwm.h>

/* hisi_pwm registers (vendor RE: hisi_pwm_probe/apply_state/get_state) */
#define HISI_PWM_CTRL		0x00
#define HISI_PWM_ENABLE		0x04	/* bit0=enable, bit1=polarity, 2 bits/ch */
#define HISI_PWM_POLARITY	0x08
#define HISI_PWM_PERIOD		0x0C
#define HISI_PWM_DUTY		0x10

#define HISI_PWM_UNLOCK		0x1ACCE551
#define HISI_PWM_LOCK		0x1ACCE550

/* blpwm registers (vendor RE: blpwm_probe/apply_state/get_state/capture) */
#define BLPWM_CTRL		0x00
#define BLPWM_PRESCALE		0x04
#define BLPWM_PERIOD_DUTY	0x08	/* [31:16]=period, [15:0]=duty (raw) */
#define BLPWM_ENABLE		0x0C
#define BLPWM_CAPTURE_DATA	0x10
#define BLPWM_CAPTURE_START	0x14

enum hisi_pwm_variant {
	VAR_HISI_PWM,
	VAR_BLPWM,
};

struct hisi_pwm_priv {
	struct clk		*clk;
	void __iomem		*base;
	struct mutex		lock;
	enum hisi_pwm_variant	variant;
};

static void hisi_pwm_rmw(void __iomem *reg, u32 shift, u32 width, u32 val)
{
	u32 mask = GENMASK(shift + width - 1, shift);
	u32 tmp;

	tmp = readl(reg);
	tmp = (tmp & ~mask) | ((val << shift) & mask);
	writel(tmp, reg);
}

static void hisi_pwm_set_config(struct hisi_pwm_priv *priv,
				unsigned long clk_rate,
				u64 period_ns, u64 duty_ns)
{
	u32 period_c, duty_c;

	/*
	 * Vendor conversion (from disassembly of hisi_pwm_apply_state):
	 *   cycles = ns * clk_rate / 10^9
	 * The vendor code rounds (adds divisor/2 before dividing).
	 */
	period_c = DIV_ROUND_CLOSEST_ULL((u64)period_ns * clk_rate, 1000000000ULL);
	duty_c   = DIV_ROUND_CLOSEST_ULL((u64)duty_ns   * clk_rate, 1000000000ULL);

	writel(period_c, priv->base + HISI_PWM_PERIOD);
	writel(duty_c,   priv->base + HISI_PWM_DUTY);
}

static void hisi_pwm_set_polarity(struct hisi_pwm_priv *priv,
				  enum pwm_polarity polarity)
{
	hisi_pwm_rmw(priv->base + HISI_PWM_POLARITY, 0, 1,
		     polarity == PWM_POLARITY_INVERSED ? 1 : 0);
}

static void hisi_pwm_enable(struct hisi_pwm_priv *priv, bool enable)
{
	hisi_pwm_rmw(priv->base + HISI_PWM_ENABLE, 0, 1, enable ? 1 : 0);
}

static int hisi_pwm_apply(struct pwm_chip *chip, struct pwm_device *pwm,
			   const struct pwm_state *state)
{
	struct hisi_pwm_priv *priv = pwmchip_get_drvdata(chip);
	unsigned long clk_rate = clk_get_rate(priv->clk);

	mutex_lock(&priv->lock);

	writel(HISI_PWM_UNLOCK, priv->base + HISI_PWM_CTRL);

	if (state->enabled) {
		hisi_pwm_enable(priv, false);
		hisi_pwm_set_polarity(priv, state->polarity);
		hisi_pwm_set_config(priv, clk_rate,
				    state->period, state->duty_cycle);
		hisi_pwm_enable(priv, true);
	} else {
		hisi_pwm_enable(priv, false);
	}

	writel(HISI_PWM_LOCK, priv->base + HISI_PWM_CTRL);

	mutex_unlock(&priv->lock);
	return 0;
}

static int hisi_pwm_get_state(struct pwm_chip *chip, struct pwm_device *pwm,
			      struct pwm_state *state)
{
	struct hisi_pwm_priv *priv = pwmchip_get_drvdata(chip);
	unsigned long clk_rate = clk_get_rate(priv->clk);
	u32 period_c, duty_c, ctrl;

	mutex_lock(&priv->lock);

	period_c = readl(priv->base + HISI_PWM_PERIOD);
	duty_c   = readl(priv->base + HISI_PWM_DUTY);
	ctrl     = readl(priv->base + HISI_PWM_ENABLE);

	state->period     = DIV_ROUND_CLOSEST_ULL((u64)period_c * 1000000000ULL,
						  clk_rate);
	state->duty_cycle = DIV_ROUND_CLOSEST_ULL((u64)duty_c   * 1000000000ULL,
						  clk_rate);
	state->enabled    = !!(ctrl & BIT(0));
	state->polarity   = (ctrl & BIT(1)) ? PWM_POLARITY_INVERSED
					    : PWM_POLARITY_NORMAL;

	mutex_unlock(&priv->lock);
	return 0;
}

static void blpwm_set_state(struct hisi_pwm_priv *priv,
			    unsigned long clk_rate, u32 prescaler,
			    u64 period_ns, u64 duty_ns, bool enable)
{
	u32 period_raw, duty_raw, val;

	/*
	 * Vendor conversion (from blpwm_apply_state disassembly):
	 *   raw = ns / (5 * prescaler)   [effective formula]
	 *   period_raw = ns_period * clk_rate / (prescaler * 10^9)
	 * The vendor uses magic-constant reciprocal multiplication;
	 * we use the equivalent direct formula for clarity.
	 *
	 * Clamped to 16-bit range (the register is [31:16]=period, [15:0]=duty).
	 */
	period_raw = DIV_ROUND_CLOSEST_ULL((u64)period_ns * clk_rate,
					   (u64)prescaler * 1000000000ULL);
	duty_raw   = DIV_ROUND_CLOSEST_ULL((u64)duty_ns   * clk_rate,
					   (u64)prescaler * 1000000000ULL);

	period_raw = min_t(u32, period_raw, 0xFFFF);
	duty_raw   = min_t(u32, duty_raw,   0xFFFF);

	writel(HISI_PWM_UNLOCK, priv->base + BLPWM_CTRL);

	val = (period_raw << 16) | duty_raw;
	writel(val, priv->base + BLPWM_PERIOD_DUTY);

	if (enable)
		writel(1, priv->base + BLPWM_ENABLE);
	else
		writel(0, priv->base + BLPWM_ENABLE);

	writel(HISI_PWM_LOCK, priv->base + BLPWM_CTRL);
}

static int blpwm_apply(struct pwm_chip *chip, struct pwm_device *pwm,
			const struct pwm_state *state)
{
	struct hisi_pwm_priv *priv = pwmchip_get_drvdata(chip);
	unsigned long clk_rate = clk_get_rate(priv->clk);
	u32 prescaler;

	mutex_lock(&priv->lock);

	prescaler = readl(priv->base + BLPWM_PRESCALE);
	if (!prescaler)
		prescaler = 1;

	blpwm_set_state(priv, clk_rate, prescaler,
			state->period, state->duty_cycle, state->enabled);

	mutex_unlock(&priv->lock);
	return 0;
}

static int blpwm_get_state(struct pwm_chip *chip, struct pwm_device *pwm,
			   struct pwm_state *state)
{
	struct hisi_pwm_priv *priv = pwmchip_get_drvdata(chip);
	unsigned long clk_rate = clk_get_rate(priv->clk);
	u32 prescaler, combined, period_raw, duty_raw, enable;

	mutex_lock(&priv->lock);

	prescaler = readl(priv->base + BLPWM_PRESCALE);
	combined  = readl(priv->base + BLPWM_PERIOD_DUTY);
	enable    = readl(priv->base + BLPWM_ENABLE);

	period_raw = combined >> 16;
	duty_raw   = combined & 0xFFFF;

	if (!prescaler)
		prescaler = 1;

	/*
	 * Inverse of the apply conversion:
	 *   ns = raw * prescaler * 10^9 / clk_rate
	 */
	state->period     = DIV_ROUND_CLOSEST_ULL((u64)period_raw * prescaler
						  * 1000000000ULL, clk_rate);
	state->duty_cycle = DIV_ROUND_CLOSEST_ULL((u64)duty_raw   * prescaler
						  * 1000000000ULL, clk_rate);
	state->enabled    = !!(enable & BIT(0));
	state->polarity   = PWM_POLARITY_NORMAL;

	mutex_unlock(&priv->lock);
	return 0;
}

static int blpwm_capture(struct pwm_chip *chip, struct pwm_device *pwm,
			 struct pwm_capture *result, unsigned long timeout)
{
	struct hisi_pwm_priv *priv = pwmchip_get_drvdata(chip);
	unsigned long clk_rate = clk_get_rate(priv->clk);
	u32 prescaler, raw, period_raw, duty_raw;
	unsigned long timeout_us;
	int ret = 0;

	mutex_lock(&priv->lock);

	prescaler = readl(priv->base + BLPWM_PRESCALE);
	if (!prescaler) {
		ret = -EINVAL;
		goto out;
	}

	writel(1, priv->base + BLPWM_CAPTURE_START);

	timeout_us = timeout * 1000;
	usleep_range(10000, 12000);

	writel(0, priv->base + BLPWM_CAPTURE_START);

	raw = readl(priv->base + BLPWM_CAPTURE_DATA);
	period_raw = raw >> 16;
	duty_raw   = raw & 0xFFFF;

	/*
	 * Vendor conversion (from blpwm_capture disassembly):
	 *   ns = raw * 10^9 / (prescaler * clk_rate)
	 * The vendor reads from BLPWM_CAPTURE_DATA (0x10), uses prescaler
	 * from priv[88] (= offset 0x04 read), converts via 10^9 constant.
	 */
	result->period     = DIV_ROUND_CLOSEST_ULL((u64)period_raw * 1000000000ULL,
						   (u64)prescaler * clk_rate);
	result->duty_cycle = DIV_ROUND_CLOSEST_ULL((u64)duty_raw   * 1000000000ULL,
						   (u64)prescaler * clk_rate);

out:
	mutex_unlock(&priv->lock);
	return ret;
}

static const struct pwm_ops hisi_pwm_ops = {
	.apply     = hisi_pwm_apply,
	.get_state = hisi_pwm_get_state,
};

static const struct pwm_ops blpwm_ops = {
	.apply     = blpwm_apply,
	.get_state = blpwm_get_state,
	.capture   = blpwm_capture,
};

static int hisi_pwm_probe(struct platform_device *pdev)
{
	struct pwm_chip *chip;
	struct hisi_pwm_priv *priv;
	int ret;

	chip = devm_pwmchip_alloc(&pdev->dev, 1, sizeof(*priv));
	if (IS_ERR(chip))
		return PTR_ERR(chip);

	priv = pwmchip_get_drvdata(chip);
	mutex_init(&priv->lock);

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	priv->clk = devm_clk_get(&pdev->dev, NULL);
	if (IS_ERR(priv->clk))
		return dev_err_probe(&pdev->dev, PTR_ERR(priv->clk),
				     "failed to get clock\n");

	ret = clk_prepare_enable(priv->clk);
	if (ret)
		return ret;

	if (of_device_is_compatible(pdev->dev.of_node, "hisilicon,blpwm")) {
		priv->variant = VAR_BLPWM;
		chip->ops = &blpwm_ops;
	} else {
		priv->variant = VAR_HISI_PWM;
		chip->ops = &hisi_pwm_ops;
	}

	ret = pwmchip_add(chip);
	if (ret) {
		clk_disable_unprepare(priv->clk);
		return ret;
	}

	return 0;
}

static void hisi_pwm_remove(struct platform_device *pdev)
{
	struct pwm_chip *chip = platform_get_drvdata(pdev);
	struct hisi_pwm_priv *priv = pwmchip_get_drvdata(chip);

	pwmchip_remove(chip);
	clk_disable_unprepare(priv->clk);
}

static const struct of_device_id hisi_pwm_of_match[] = {
	{ .compatible = "hisilicon,pwm" },
	{ .compatible = "hisilicon,blpwm" },
	{ }
};
MODULE_DEVICE_TABLE(of, hisi_pwm_of_match);

static struct platform_driver hisi_pwm_driver = {
	.driver = {
		.name		= "hisi-pwm",
		.of_match_table = hisi_pwm_of_match,
	},
	.probe  = hisi_pwm_probe,
	.remove = hisi_pwm_remove,
};
module_platform_driver(hisi_pwm_driver);

MODULE_DESCRIPTION("HiSilicon Kirin 9000C PWM/BLPWM driver");
MODULE_LICENSE("GPL");
