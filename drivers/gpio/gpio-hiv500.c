// SPDX-License-Identifier: GPL-2.0-only
/*
 * GPIO driver for HiSilicon HIV500 (Kirin 9000C)
 *
 * Register map per bank (32 pins):
 *   0x04 RW  direction/data output pins 0-15
 *   0x08+pin*4  per-pin config (pins 0-15): bits[3:0]=IRQ type, bit4=input value
 *   0x10 RW  direction/data output pins 16-31
 *   0x88 RW  IRQ mask (bitmask, 1=masked)
 *   0xA8 W   IRQ ack (write-to-clear)
 *   0xB0 R   raw IRQ status (bitmask)
 *
 * Per-pin IRQ type (bits[3:0]):
 *   1=rising, 2=falling, 3=both, 0=high-level, 4=low-level
 * Per-pin input value (bit4): XOR 0x10 polarity inversion
 *
 * Based on reverse engineering of vendor kernel 5.10.97-29-9000c.
 */

#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/gpio/driver.h>
#include <linux/io.h>
#include <linux/interrupt.h>
#include <linux/of.h>
#include <linux/spinlock.h>

#define HIV500_GPIO_MAX_PINS	32
#define HIV500_GPIO_DIR_DATA_LO	0x04
#define HIV500_GPIO_DIR_DATA_HI	0x10
#define HIV500_GPIO_SOURCE_DATA	0x0DC
#define HIV500_GPIO_IRQ_MASK	0x88
#define HIV500_GPIO_IRQ_ACK	0xA8
#define HIV500_GPIO_IRQ_STATUS	0xB0
#define HIV500_GPIO_PIN_CFG_BASE 0x08
#define HIV500_GPIO_PIN_CFG_STRIDE 4

#define HIV500_IRQ_TYPE_MASK	0x0f
#define HIV500_INPUT_XOR_POLARITY 0x10

struct hiv500_gpio {
	struct gpio_chip gc;
	void __iomem *base;
	raw_spinlock_t lock;
};

static inline u32 hiv500_pin_cfg_off(unsigned int pin)
{
	return HIV500_GPIO_PIN_CFG_BASE + pin * HIV500_GPIO_PIN_CFG_STRIDE;
}

static int hiv500_gpio_get_direction(struct gpio_chip *gc, unsigned int pin)
{
	struct hiv500_gpio *priv = gpiochip_get_data(gc);
	u32 val;

	/* [build399] official Hi36C0 hiv500_get_direction: read per-pin cfg
	 * 0x08+pin*4, return !(bit4). bit4=1 → output, bit4=0 → input. */
	val = readl(priv->base + hiv500_pin_cfg_off(pin));
	return !(val & BIT(4));
}

static int hiv500_gpio_direction_input(struct gpio_chip *gc, unsigned int pin)
{
	struct hiv500_gpio *priv = gpiochip_get_data(gc);
	unsigned long flags;

	/* [build399] official hiv500_direction_input: write 0x08+pin*4 =
	 * BIT(20) (HW_SW_SEL_MASK = HW-controlled input). */
	raw_spin_lock_irqsave(&priv->lock, flags);
	writel(0x00100000, priv->base + hiv500_pin_cfg_off(pin));
	raw_spin_unlock_irqrestore(&priv->lock, flags);

	return 0;
}

static int hiv500_gpio_direction_output(struct gpio_chip *gc,
				       unsigned int pin, int value)
{
	struct hiv500_gpio *priv = gpiochip_get_data(gc);
	unsigned long flags;
	u32 data;

	/* [build399] official hiv500_direction_output: write 0x04 =
	 * BIT(pin+16) | (value<<pin) (dir high16 + data low16), then
	 * 0x08+pin*4 = (0x00010001 << 4) = 0x00100010 (HW_SW_SEL bit4 +
	 * HW_SW_SEL_MASK bit20 = SW-controlled output). */
	data = (value ? BIT(pin) : 0) | BIT(pin + 16);
	raw_spin_lock_irqsave(&priv->lock, flags);
	writel(data, priv->base + HIV500_GPIO_DIR_DATA_LO);
	writel(0x00100010, priv->base + hiv500_pin_cfg_off(pin));
	raw_spin_unlock_irqrestore(&priv->lock, flags);

	if (pin == 14)
		pr_info("hiv500 dir_out pin14: +0x04=%08x +0x40=%08x\n",
			readl(priv->base + 0x04), readl(priv->base + 0x40));

	return 0;
}

static int hiv500_gpio_get(struct gpio_chip *gc, unsigned int pin)
{
	struct hiv500_gpio *priv = gpiochip_get_data(gc);

	/* [build399] official hiv500_get_value: read SOURCE_DATA 0x0DC. */
	return !!(readl(priv->base + HIV500_GPIO_SOURCE_DATA) & BIT(pin));
}

static int hiv500_gpio_set(struct gpio_chip *gc, unsigned int pin, int value)
{
	struct hiv500_gpio *priv = gpiochip_get_data(gc);
	unsigned long flags;
	u32 data;

	/* [build399] official hiv500_set_value: write 0x04 = BIT(pin+16) |
	 * (value<<pin) (direction + data, 0xA8 is GPIOIC IRQ clear not a
	 * data register — old code wrote 0xA8 and probe 0xffffffff). */
	data = (value ? BIT(pin) : 0) | BIT(pin + 16);
	raw_spin_lock_irqsave(&priv->lock, flags);
	writel(data, priv->base + HIV500_GPIO_DIR_DATA_LO);
	raw_spin_unlock_irqrestore(&priv->lock, flags);

	if (pin == 14)
		pr_info("hiv500 set pin14=%d: +0x04=%08x +0x40=%08x\n",
			value, readl(priv->base + 0x04),
			readl(priv->base + 0x40));

	return 0;
}

static void hiv500_irq_ack(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct hiv500_gpio *priv = gpiochip_get_data(gc);

	/* [build399] official: GPIOIC 0xA8 = IRQ clear (write 1). */
	writel(BIT(irqd_to_hwirq(d)), priv->base + HIV500_GPIO_IRQ_ACK);
}

static void hiv500_irq_mask(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct hiv500_gpio *priv = gpiochip_get_data(gc);
	unsigned long flags;
	u32 val;

	raw_spin_lock_irqsave(&priv->lock, flags);
	val = readl(priv->base + HIV500_GPIO_IRQ_MASK);
	val |= BIT(irqd_to_hwirq(d));
	writel(val, priv->base + HIV500_GPIO_IRQ_MASK);
	raw_spin_unlock_irqrestore(&priv->lock, flags);

	gpiochip_disable_irq(gc, irqd_to_hwirq(d));
}

static void hiv500_irq_unmask(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct hiv500_gpio *priv = gpiochip_get_data(gc);
	unsigned long flags;
	u32 val;

	gpiochip_enable_irq(gc, irqd_to_hwirq(d));

	raw_spin_lock_irqsave(&priv->lock, flags);
	val = readl(priv->base + HIV500_GPIO_IRQ_MASK);
	val &= ~BIT(irqd_to_hwirq(d));
	writel(val, priv->base + HIV500_GPIO_IRQ_MASK);
	raw_spin_unlock_irqrestore(&priv->lock, flags);
}

static int hiv500_irq_type(struct irq_data *d, unsigned int type)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct hiv500_gpio *priv = gpiochip_get_data(gc);
	unsigned int pin = irqd_to_hwirq(d);
	u32 irq_type;
	unsigned long flags;
	u32 val;

	switch (type & IRQ_TYPE_SENSE_MASK) {
	case IRQ_TYPE_EDGE_RISING:
		irq_type = 1;
		break;
	case IRQ_TYPE_EDGE_FALLING:
		irq_type = 2;
		break;
	case IRQ_TYPE_EDGE_BOTH:
		irq_type = 3;
		break;
	case IRQ_TYPE_LEVEL_HIGH:
		irq_type = 0;
		break;
	case IRQ_TYPE_LEVEL_LOW:
		irq_type = 4;
		break;
	default:
		return -EINVAL;
	}

	raw_spin_lock_irqsave(&priv->lock, flags);
	val = readl(priv->base + hiv500_pin_cfg_off(pin));
	val &= ~HIV500_IRQ_TYPE_MASK;
	val |= irq_type;
	writel(val, priv->base + hiv500_pin_cfg_off(pin));
	raw_spin_unlock_irqrestore(&priv->lock, flags);

	if (type & IRQ_TYPE_LEVEL_MASK)
		irq_set_handler_locked(d, handle_level_irq);
	else if (type & IRQ_TYPE_EDGE_BOTH)
		irq_set_handler_locked(d, handle_edge_irq);

	return 0;
}

static void hiv500_irq_handler(struct irq_desc *desc)
{
	struct gpio_chip *gc = irq_desc_get_handler_data(desc);
	struct hiv500_gpio *priv = gpiochip_get_data(gc);
	struct irq_chip *irqc = irq_desc_get_chip(desc);
	unsigned long status;
	int hwirq;

	chained_irq_enter(irqc, desc);
	status = readl(priv->base + HIV500_GPIO_IRQ_STATUS);
	for_each_set_bit(hwirq, &status, HIV500_GPIO_MAX_PINS)
		generic_handle_domain_irq(gc->irq.domain, hwirq);
	chained_irq_exit(irqc, desc);
}

static const struct irq_chip hiv500_irq_chip = {
	.name		= "HIV500-GPIO",
	.irq_ack	= hiv500_irq_ack,
	.irq_mask	= hiv500_irq_mask,
	.irq_unmask	= hiv500_irq_unmask,
	.irq_set_type	= hiv500_irq_type,
	.flags		= IRQCHIP_IMMUTABLE,
	GPIOCHIP_IRQ_RESOURCE_HELPERS,
};

static int hiv500_gpio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct hiv500_gpio *priv;
	struct gpio_irq_chip *girq;
	struct resource *res;
	u32 ngpios;
	int irq;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	raw_spin_lock_init(&priv->lock);

	if (of_property_read_u32(dev->of_node, "ngpios", &ngpios))
		ngpios = HIV500_GPIO_MAX_PINS;

	if (ngpios > HIV500_GPIO_MAX_PINS)
		ngpios = HIV500_GPIO_MAX_PINS;

	priv->gc.label = "hiv500-gpio";
	priv->gc.parent = dev;
	priv->gc.owner = THIS_MODULE;
	priv->gc.base = -1;
	priv->gc.ngpio = ngpios;
	priv->gc.get_direction = hiv500_gpio_get_direction;
	priv->gc.direction_input = hiv500_gpio_direction_input;
	priv->gc.direction_output = hiv500_gpio_direction_output;
	priv->gc.get = hiv500_gpio_get;
	priv->gc.set = hiv500_gpio_set;
	priv->gc.request = gpiochip_generic_request;

	/* [build389] no 0xffffffff writes to 0xA8/0x88 — vendor
	 * hiv500_set_value writes 0xA8 (data reg) and 0x88 is not a
	 * mask. Old probe forced every pin high via 0xA8=0xffffffff. */

	irq = platform_get_irq_optional(pdev, 0);
	if (irq > 0) {
		girq = &priv->gc.irq;
		gpio_irq_chip_set_chip(girq, &hiv500_irq_chip);
		girq->default_type = IRQ_TYPE_NONE;
		girq->num_parents = 1;
		girq->parents = devm_kcalloc(dev, 1, sizeof(*girq->parents),
					     GFP_KERNEL);
		if (!girq->parents)
			return -ENOMEM;
		girq->parents[0] = irq;
		girq->parent_handler = hiv500_irq_handler;
		girq->parent_handler_data = priv;
	}

	ret = devm_gpiochip_add_data(dev, &priv->gc, priv);
	if (ret) {
		dev_err(dev, "failed to add gpiochip: %d\n", ret);
		return ret;
	}

	/* [build386] dump gpio1 regs to pin down DIR/DATA semantics:
	 * build384/385 could not drive PERST pin14 (0x04/0x40 writes
	 * never stuck). Values here + PCIe probe prints decide which
	 * of +0x00/+0x04 is the real direction/data register. */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (res && res->start == 0xff806000UL) {
		dev_info(dev, "regs: +0x00=%08x +0x04=%08x +0x08=%08x +0x40=%08x +0x44=%08x +0x88=%08x +0xb0=%08x\n",
			 readl(priv->base + 0x00), readl(priv->base + 0x04),
			 readl(priv->base + 0x08), readl(priv->base + 0x40),
			 readl(priv->base + 0x44), readl(priv->base + 0x88),
			 readl(priv->base + 0xb0));
	}

	return 0;
}

static const struct of_device_id hiv500_gpio_of_match[] = {
	{ .compatible = "arm,hiv500", },
	{ }
};
MODULE_DEVICE_TABLE(of, hiv500_gpio_of_match);

static struct platform_driver hiv500_gpio_driver = {
	.probe	= hiv500_gpio_probe,
	.driver	= {
		.name = "gpio-hiv500",
		.of_match_table = hiv500_gpio_of_match,
	},
};
module_platform_driver(hiv500_gpio_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Huawei W515X Mainline Port");
MODULE_DESCRIPTION("HiSilicon HIV500 GPIO controller driver");
