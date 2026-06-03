// SPDX-License-Identifier: GPL-2.0
/*
 * GPIO and interrupt-controller driver for the Qualcomm MSM7x30 TLMM.
 *
 * The MSM7x30 TLMM does not match the layout assumed by drivers/pinctrl/qcom/
 * pinctrl-msm.c (which expects one configuration register per pin at a uniform
 * 0x1000 stride). MSM7x30 is a bank-bitmap design: each register holds one
 * bit per GPIO inside a bank of 12 to 31 GPIOs, and the per-bank offsets are
 * irregular.
 *
 * Pin mux / pull / drive-strength configuration is owned by the modem firmware
 * over PCOM RPC in the downstream 2.6.35 HTC tree, so we do not have register
 * specifications for those. This driver therefore implements GPIO direction,
 * input/output, and the interrupt controller only. Bootloaders (HBOOT on HTC
 * Vision / Speedy) pre-configure the muxes the device tree references, so
 * first boot does not need runtime mux changes.
 *
 * Register layout taken from the downstream HTC 2.6.35 kernel,
 * arch/arm/mach-msm/gpio_hw.h and gpio.c.
 */

#include <linux/bitops.h>
#include <linux/gpio/driver.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqchip/chained_irq.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>

#define MSM7X30_NGPIO		182

/*
 * Each bank lives in one of two MMIO regions. region == 0 is TLMM1
 * (downstream's GPIO1 block at 0xac001000); region == 1 is TLMM2 (GPIO2 at
 * 0xac101000). The downstream code routes some banks through TLMM2 because
 * those GPIOs are accessible to the modem side independently.
 */
struct msm7x30_bank {
	u16 start;
	u16 end;
	u8  region;
	u16 out;
	u16 in;
	u16 oe;
	u16 int_status;
	u16 int_clear;
	u16 int_en;
	u16 int_edge;
	u16 int_pos;
};

static const struct msm7x30_bank msm7x30_banks[] = {
	/* bank 0: GPIO 0..15 (TLMM1) */
	{ 0,   15,  0, 0x00, 0x34, 0x10, 0xA0, 0x90, 0x80, 0x60, 0x70 },
	/* bank 1: GPIO 16..43 (TLMM2) */
	{ 16,  43,  1, 0x00, 0x20, 0x08, 0x70, 0x68, 0x60, 0x50, 0x58 },
	/* bank 2: GPIO 44..67 (TLMM1) */
	{ 44,  67,  0, 0x04, 0x38, 0x14, 0xA4, 0x94, 0x84, 0x64, 0x74 },
	/* bank 3: GPIO 68..94 (TLMM1) */
	{ 68,  94,  0, 0x08, 0x3C, 0x18, 0xA8, 0x98, 0x88, 0x68, 0x78 },
	/* bank 4: GPIO 95..106 (TLMM1) */
	{ 95,  106, 0, 0x0C, 0x40, 0x1C, 0xAC, 0x9C, 0x8C, 0x6C, 0x7C },
	/* bank 5: GPIO 107..133 (TLMM1) */
	{ 107, 133, 0, 0x50, 0x44, 0x54, 0xB0, 0xB4, 0xB8, 0xC0, 0xBC },
	/* bank 6: GPIO 134..150 (TLMM1) */
	{ 134, 150, 0, 0xC4, 0xCC, 0xC8, 0xE0, 0xDC, 0xD8, 0xD0, 0xD4 },
	/* bank 7: GPIO 151..181 (TLMM1) */
	{ 151, 181, 0, 0x214, 0x21C, 0x218, 0x234, 0x230, 0x22C, 0x240, 0x228 },
};

#define MSM7X30_NBANKS ARRAY_SIZE(msm7x30_banks)

struct msm7x30_gpio {
	struct gpio_chip gc;
	void __iomem *base[2];
	raw_spinlock_t lock;
	/* Cached masks for software both-edge emulation, one bit per GPIO. */
	u32 both_edge[MSM7X30_NBANKS];
	/* Cached interrupt enable masks (for mask/unmask without RMW). */
	u32 int_en[MSM7X30_NBANKS];
};

static const struct msm7x30_bank *msm7x30_find_bank(unsigned int gpio,
						    unsigned int *bit,
						    unsigned int *bank_idx)
{
	unsigned int i;

	for (i = 0; i < MSM7X30_NBANKS; i++) {
		if (gpio >= msm7x30_banks[i].start &&
		    gpio <= msm7x30_banks[i].end) {
			*bit = gpio - msm7x30_banks[i].start;
			*bank_idx = i;
			return &msm7x30_banks[i];
		}
	}
	return NULL;
}

static void __iomem *msm7x30_reg(struct msm7x30_gpio *g,
				 const struct msm7x30_bank *b, u16 off)
{
	/*
	 * MSM7x30 TLMM2's actual register window starts at 0x400 past the
	 * page-aligned 0xAC101000 base (downstream GPIO2_REG(off) =
	 * MSM_GPIO2_BASE + 0x400 + off). TLMM1 (region 0) has no such offset.
	 * The bank table offsets are relative to the first register of each
	 * window, so we add the +0x400 here for region 1 only.
	 */
	return g->base[b->region] + (b->region ? 0x400 : 0) + off;
}

static int msm7x30_get_direction(struct gpio_chip *gc, unsigned int offset)
{
	struct msm7x30_gpio *g = gpiochip_get_data(gc);
	const struct msm7x30_bank *b;
	unsigned int bit, idx;

	b = msm7x30_find_bank(offset, &bit, &idx);
	if (!b)
		return -EINVAL;

	if (readl(msm7x30_reg(g, b, b->oe)) & BIT(bit))
		return GPIO_LINE_DIRECTION_OUT;
	return GPIO_LINE_DIRECTION_IN;
}

static int msm7x30_direction_input(struct gpio_chip *gc, unsigned int offset)
{
	struct msm7x30_gpio *g = gpiochip_get_data(gc);
	const struct msm7x30_bank *b;
	unsigned int bit, idx;
	unsigned long flags;
	u32 v;

	b = msm7x30_find_bank(offset, &bit, &idx);
	if (!b)
		return -EINVAL;

	raw_spin_lock_irqsave(&g->lock, flags);
	v = readl(msm7x30_reg(g, b, b->oe));
	writel(v & ~BIT(bit), msm7x30_reg(g, b, b->oe));
	raw_spin_unlock_irqrestore(&g->lock, flags);
	return 0;
}

static int msm7x30_direction_output(struct gpio_chip *gc, unsigned int offset,
				    int value)
{
	struct msm7x30_gpio *g = gpiochip_get_data(gc);
	const struct msm7x30_bank *b;
	unsigned int bit, idx;
	unsigned long flags;
	u32 v;

	b = msm7x30_find_bank(offset, &bit, &idx);
	if (!b)
		return -EINVAL;

	raw_spin_lock_irqsave(&g->lock, flags);
	v = readl(msm7x30_reg(g, b, b->out));
	if (value)
		writel(v | BIT(bit), msm7x30_reg(g, b, b->out));
	else
		writel(v & ~BIT(bit), msm7x30_reg(g, b, b->out));

	v = readl(msm7x30_reg(g, b, b->oe));
	writel(v | BIT(bit), msm7x30_reg(g, b, b->oe));
	raw_spin_unlock_irqrestore(&g->lock, flags);
	return 0;
}

static int msm7x30_get(struct gpio_chip *gc, unsigned int offset)
{
	struct msm7x30_gpio *g = gpiochip_get_data(gc);
	const struct msm7x30_bank *b;
	unsigned int bit, idx;

	b = msm7x30_find_bank(offset, &bit, &idx);
	if (!b)
		return -EINVAL;
	return !!(readl(msm7x30_reg(g, b, b->in)) & BIT(bit));
}

static void msm7x30_set(struct gpio_chip *gc, unsigned int offset, int value)
{
	struct msm7x30_gpio *g = gpiochip_get_data(gc);
	const struct msm7x30_bank *b;
	unsigned int bit, idx;
	unsigned long flags;
	u32 v;

	b = msm7x30_find_bank(offset, &bit, &idx);
	if (!b)
		return;

	raw_spin_lock_irqsave(&g->lock, flags);
	v = readl(msm7x30_reg(g, b, b->out));
	if (value)
		writel(v | BIT(bit), msm7x30_reg(g, b, b->out));
	else
		writel(v & ~BIT(bit), msm7x30_reg(g, b, b->out));
	raw_spin_unlock_irqrestore(&g->lock, flags);
}

/*
 * Software both-edge emulation. The hardware has only single-edge or level
 * detection (selected by int_pos), so for IRQ_TYPE_EDGE_BOTH we re-program
 * int_pos to be the opposite of the current input level on every refresh, so
 * the next transition fires regardless of direction. The loop ensures we
 * latch a stable state even if the line is toggling.
 */
static void msm7x30_update_both_edge(struct msm7x30_gpio *g,
				     const struct msm7x30_bank *b,
				     unsigned int idx)
{
	int loop = 100;
	u32 mask = g->both_edge[idx];
	u32 in, pol, in2, stat;

	if (!mask)
		return;

	do {
		in   = readl(msm7x30_reg(g, b, b->in));
		pol  = readl(msm7x30_reg(g, b, b->int_pos));
		pol  = (pol & ~mask) | (~in & mask);
		writel(pol, msm7x30_reg(g, b, b->int_pos));
		stat = readl(msm7x30_reg(g, b, b->int_status));
		in2  = readl(msm7x30_reg(g, b, b->in));
		if (((in ^ in2) & mask & ~stat) == 0)
			return;
	} while (loop-- > 0);
}

static void msm7x30_irq_ack(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct msm7x30_gpio *g = gpiochip_get_data(gc);
	const struct msm7x30_bank *b;
	unsigned int bit, idx;
	unsigned long flags;

	b = msm7x30_find_bank(irqd_to_hwirq(d), &bit, &idx);
	if (!b)
		return;

	raw_spin_lock_irqsave(&g->lock, flags);
	writel(BIT(bit), msm7x30_reg(g, b, b->int_clear));
	msm7x30_update_both_edge(g, b, idx);
	raw_spin_unlock_irqrestore(&g->lock, flags);
}

static void msm7x30_irq_mask(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct msm7x30_gpio *g = gpiochip_get_data(gc);
	const struct msm7x30_bank *b;
	unsigned int bit, idx;
	unsigned long flags;

	b = msm7x30_find_bank(irqd_to_hwirq(d), &bit, &idx);
	if (!b)
		return;

	raw_spin_lock_irqsave(&g->lock, flags);
	g->int_en[idx] &= ~BIT(bit);
	writel(g->int_en[idx], msm7x30_reg(g, b, b->int_en));
	raw_spin_unlock_irqrestore(&g->lock, flags);

	gpiochip_disable_irq(gc, irqd_to_hwirq(d));
}

static void msm7x30_irq_unmask(struct irq_data *d)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct msm7x30_gpio *g = gpiochip_get_data(gc);
	const struct msm7x30_bank *b;
	unsigned int bit, idx;
	unsigned long flags;

	b = msm7x30_find_bank(irqd_to_hwirq(d), &bit, &idx);
	if (!b)
		return;

	gpiochip_enable_irq(gc, irqd_to_hwirq(d));

	raw_spin_lock_irqsave(&g->lock, flags);
	g->int_en[idx] |= BIT(bit);
	writel(g->int_en[idx], msm7x30_reg(g, b, b->int_en));
	raw_spin_unlock_irqrestore(&g->lock, flags);
}

static int msm7x30_irq_set_type(struct irq_data *d, unsigned int type)
{
	struct gpio_chip *gc = irq_data_get_irq_chip_data(d);
	struct msm7x30_gpio *g = gpiochip_get_data(gc);
	const struct msm7x30_bank *b;
	unsigned int bit, idx;
	unsigned long flags;
	u32 edge, pos;

	b = msm7x30_find_bank(irqd_to_hwirq(d), &bit, &idx);
	if (!b)
		return -EINVAL;

	raw_spin_lock_irqsave(&g->lock, flags);

	edge = readl(msm7x30_reg(g, b, b->int_edge));
	pos  = readl(msm7x30_reg(g, b, b->int_pos));

	if (type & (IRQ_TYPE_EDGE_RISING | IRQ_TYPE_EDGE_FALLING)) {
		edge |= BIT(bit);
		irq_set_handler_locked(d, handle_edge_irq);
	} else {
		edge &= ~BIT(bit);
		irq_set_handler_locked(d, handle_level_irq);
	}

	if ((type & IRQ_TYPE_EDGE_BOTH) == IRQ_TYPE_EDGE_BOTH) {
		g->both_edge[idx] |= BIT(bit);
	} else {
		g->both_edge[idx] &= ~BIT(bit);
		if (type & (IRQ_TYPE_EDGE_RISING | IRQ_TYPE_LEVEL_HIGH))
			pos |= BIT(bit);
		else
			pos &= ~BIT(bit);
	}

	writel(edge, msm7x30_reg(g, b, b->int_edge));
	writel(pos,  msm7x30_reg(g, b, b->int_pos));
	msm7x30_update_both_edge(g, b, idx);

	raw_spin_unlock_irqrestore(&g->lock, flags);
	return 0;
}

static const struct irq_chip msm7x30_irq_chip = {
	.name		= "msm7x30-gpio",
	.irq_ack	= msm7x30_irq_ack,
	.irq_mask	= msm7x30_irq_mask,
	.irq_unmask	= msm7x30_irq_unmask,
	.irq_set_type	= msm7x30_irq_set_type,
	.flags		= IRQCHIP_IMMUTABLE | IRQCHIP_MASK_ON_SUSPEND,
	GPIOCHIP_IRQ_RESOURCE_HELPERS,
};

/*
 * Both VIC summary IRQs (group1 on vic0, group2 on vic1) deliver the same
 * aggregated GPIO interrupt: each ISR pass walks every bank. So a single
 * handler suffices for both parents.
 */
static void msm7x30_irq_handler(struct irq_desc *desc)
{
	struct gpio_chip *gc = irq_desc_get_handler_data(desc);
	struct msm7x30_gpio *g = gpiochip_get_data(gc);
	struct irq_chip *ic = irq_desc_get_chip(desc);
	unsigned int i, bit;

	chained_irq_enter(ic, desc);

	for (i = 0; i < MSM7X30_NBANKS; i++) {
		const struct msm7x30_bank *b = &msm7x30_banks[i];
		u32 pending = readl(msm7x30_reg(g, b, b->int_status));

		pending &= g->int_en[i];
		while (pending) {
			bit = __ffs(pending);
			pending &= ~BIT(bit);
			generic_handle_domain_irq(gc->irq.domain,
						  b->start + bit);
		}
	}

	chained_irq_exit(ic, desc);
}

static int msm7x30_gpio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct msm7x30_gpio *g;
	struct gpio_irq_chip *girq;
	unsigned int i;
	int irq0, irq1, ret;

	g = devm_kzalloc(dev, sizeof(*g), GFP_KERNEL);
	if (!g)
		return -ENOMEM;

	raw_spin_lock_init(&g->lock);

	g->base[0] = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(g->base[0]))
		return PTR_ERR(g->base[0]);
	g->base[1] = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(g->base[1]))
		return PTR_ERR(g->base[1]);

	irq0 = platform_get_irq(pdev, 0);
	if (irq0 < 0)
		return irq0;
	irq1 = platform_get_irq(pdev, 1);
	if (irq1 < 0)
		return irq1;

	/*
	 * Mask everything AND clear any HBOOT-latched int_status before wiring
	 * up the chained parents. If a bank still has int_status bits set when
	 * the parent VIC line is unmasked, the bank-summary output is asserted;
	 * our chained handler reads pending = int_status & int_en = 0, dispatches
	 * nothing, returns -- and the level-high VIC parent re-fires immediately.
	 * That is an interrupt storm: the CPU never leaves the handler and the
	 * init thread starves inside devm_gpiochip_add_data().
	 */
	for (i = 0; i < MSM7X30_NBANKS; i++) {
		writel(0, msm7x30_reg(g, &msm7x30_banks[i],
				      msm7x30_banks[i].int_en));
		writel(~0u, msm7x30_reg(g, &msm7x30_banks[i],
					msm7x30_banks[i].int_clear));
	}

	g->gc.label		= dev_name(dev);
	g->gc.parent		= dev;
	g->gc.owner		= THIS_MODULE;
	g->gc.base		= -1;
	g->gc.ngpio		= MSM7X30_NGPIO;
	g->gc.get_direction	= msm7x30_get_direction;
	g->gc.direction_input	= msm7x30_direction_input;
	g->gc.direction_output	= msm7x30_direction_output;
	g->gc.get		= msm7x30_get;
	g->gc.set		= msm7x30_set;
	g->gc.request		= gpiochip_generic_request;
	g->gc.free		= gpiochip_generic_free;

	girq = &g->gc.irq;
	gpio_irq_chip_set_chip(girq, &msm7x30_irq_chip);
	girq->parent_handler	= msm7x30_irq_handler;
	girq->num_parents	= 2;
	girq->parents = devm_kcalloc(dev, 2, sizeof(*girq->parents), GFP_KERNEL);
	if (!girq->parents)
		return -ENOMEM;
	girq->parents[0]	= irq0;
	girq->parents[1]	= irq1;
	girq->default_type	= IRQ_TYPE_NONE;
	girq->handler		= handle_bad_irq;

	ret = devm_gpiochip_add_data(dev, &g->gc, g);
	if (ret)
		return ret;

	dev_info(dev, "MSM7x30 TLMM: %u GPIOs, parents %d/%d\n",
		 MSM7X30_NGPIO, irq0, irq1);

	/*
	 * Diagnostic dump of every bank's INT_EN / INT_STATUS / IN / OE
	 * so the PM8058 IRQ-line state (TLMM gpio 27, bank 1 bit 11 =
	 * mask 0x800) is visible without remembering devmem offsets.
	 *
	 * IMPORTANT: must go through msm7x30_reg() so the +0x400 offset
	 * for region 1 (TLMM2) is honoured. Reading raw base+offset for a
	 * region-1 bank lands in a reserved part of the TLMM2 window and
	 * faults the bus -> immediate reboot.
	 */
	{
		const struct msm7x30_bank *b;
		unsigned int i;

		for (i = 0; i < MSM7X30_NBANKS; i++) {
			b = &msm7x30_banks[i];
			dev_info(dev,
				 "  bank%u gpio[%u..%u] r=%u  IN=0x%08x OE=0x%08x INT_EN=0x%08x INT_STAT=0x%08x INT_EDGE=0x%08x INT_POS=0x%08x\n",
				 i, b->start, b->end, b->region,
				 readl(msm7x30_reg(g, b, b->in)),
				 readl(msm7x30_reg(g, b, b->oe)),
				 readl(msm7x30_reg(g, b, b->int_en)),
				 readl(msm7x30_reg(g, b, b->int_status)),
				 readl(msm7x30_reg(g, b, b->int_edge)),
				 readl(msm7x30_reg(g, b, b->int_pos)));
		}
	}
	return 0;
}

static const struct of_device_id msm7x30_gpio_of_match[] = {
	{ .compatible = "qcom,msm7x30-tlmm" },
	{ }
};
MODULE_DEVICE_TABLE(of, msm7x30_gpio_of_match);

static struct platform_driver msm7x30_gpio_driver = {
	.probe	= msm7x30_gpio_probe,
	.driver	= {
		.name		= "msm7x30-tlmm",
		.of_match_table	= msm7x30_gpio_of_match,
	},
};
module_platform_driver(msm7x30_gpio_driver);

MODULE_DESCRIPTION("Qualcomm MSM7x30 TLMM GPIO and IRQ controller");
MODULE_LICENSE("GPL");
