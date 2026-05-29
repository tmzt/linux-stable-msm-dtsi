// SPDX-License-Identifier: GPL-2.0
/*
 * Qualcomm MSM Vectored Interrupt Controller (VIC).
 *
 * The pre-MSM8x60 Qualcomm SoCs (e.g. MSM7x30 / QSD8x50, Scorpion) use a
 * Qualcomm-specific VIC. Despite a superficial resemblance it is NOT an ARM
 * PrimeCell PL190/PL192: it lays its registers out as up to four 32-bit banks
 * (128 interrupts), has dedicated per-line TYPE (edge/level) and POLARITY
 * registers, separate ENSET/ENCLEAR/CLEAR registers, and a different
 * pending-status layout. The generic PL192 driver mis-programs this hardware
 * and never delivers an interrupt, so this dedicated driver is required.
 *
 * Copyright (C) 2025 Timothy Meade <zt.tmzt@gmail.com>
 * Register layout and init sequence from the downstream msm kernel
 * (arch/arm/mach-msm/irq.c).
 */

#include <linux/bits.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqchip.h>
#include <linux/irqdomain.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include <asm/exception.h>

#define VIC_INT_SELECT0		0x0000	/* 1: FIQ, 0: IRQ */
#define VIC_INT_EN0		0x0010
#define VIC_INT_ENCLEAR0	0x0020	/* write 1 to mask */
#define VIC_INT_ENSET0		0x0030	/* write 1 to unmask */
#define VIC_INT_TYPE0		0x0040	/* 1: EDGE, 0: LEVEL */
#define VIC_INT_POLARITY0	0x0050	/* 1: neg/falling/low, 0: pos/rising/high */
#define VIC_INT_MASTEREN	0x0068	/* bit0: IRQ, bit1: FIQ (Scorpion offset) */
#define VIC_CONFIG		0x006c	/* 0: simple (non-vectored) mode */
#define VIC_IRQ_STATUS0		0x0080
#define VIC_INT_CLEAR0		0x00b0	/* write 1 to ack/clear */

#define VIC_NUM_BANKS		4
#define VIC_NUM_IRQS		(VIC_NUM_BANKS * 32)

/* Per-bank register address for hwirq @hw, and its bit within that bank. */
#define VIC_BANK_REG(reg, hw)	((reg) + ((hw) / 32) * 4)
#define VIC_BANK_BIT(hw)	BIT((hw) % 32)

struct qcom_vic {
	void __iomem		*base;
	struct irq_domain	*domain;
	raw_spinlock_t		lock;	/* guards RMW of TYPE/POLARITY banks */
};

/* Single root controller per system. */
static struct qcom_vic *qcom_vic;

static void qcom_vic_mask(struct irq_data *d)
{
	struct qcom_vic *vic = irq_data_get_irq_chip_data(d);
	irq_hw_number_t hw = irqd_to_hwirq(d);

	writel_relaxed(VIC_BANK_BIT(hw),
		       vic->base + VIC_BANK_REG(VIC_INT_ENCLEAR0, hw));
}

static void qcom_vic_unmask(struct irq_data *d)
{
	struct qcom_vic *vic = irq_data_get_irq_chip_data(d);
	irq_hw_number_t hw = irqd_to_hwirq(d);

	writel_relaxed(VIC_BANK_BIT(hw),
		       vic->base + VIC_BANK_REG(VIC_INT_ENSET0, hw));
}

static void qcom_vic_ack(struct irq_data *d)
{
	struct qcom_vic *vic = irq_data_get_irq_chip_data(d);
	irq_hw_number_t hw = irqd_to_hwirq(d);

	writel_relaxed(VIC_BANK_BIT(hw),
		       vic->base + VIC_BANK_REG(VIC_INT_CLEAR0, hw));
}

static int qcom_vic_set_type(struct irq_data *d, unsigned int flow_type)
{
	struct qcom_vic *vic = irq_data_get_irq_chip_data(d);
	irq_hw_number_t hw = irqd_to_hwirq(d);
	void __iomem *treg = vic->base + VIC_BANK_REG(VIC_INT_TYPE0, hw);
	void __iomem *preg = vic->base + VIC_BANK_REG(VIC_INT_POLARITY0, hw);
	u32 bit = VIC_BANK_BIT(hw);
	unsigned long flags;
	u32 type, pol;

	raw_spin_lock_irqsave(&vic->lock, flags);

	pol = readl_relaxed(preg);
	if (flow_type & (IRQ_TYPE_EDGE_FALLING | IRQ_TYPE_LEVEL_LOW))
		pol |= bit;
	else
		pol &= ~bit;
	writel_relaxed(pol, preg);

	type = readl_relaxed(treg);
	if (flow_type & IRQ_TYPE_EDGE_BOTH) {
		type |= bit;
		irq_set_handler_locked(d, handle_edge_irq);
	} else {
		type &= ~bit;
		irq_set_handler_locked(d, handle_level_irq);
	}
	writel_relaxed(type, treg);

	raw_spin_unlock_irqrestore(&vic->lock, flags);

	return 0;
}

static struct irq_chip qcom_vic_chip = {
	.name		= "qcom-vic",
	.irq_mask	= qcom_vic_mask,
	.irq_disable	= qcom_vic_mask,
	.irq_unmask	= qcom_vic_unmask,
	.irq_ack	= qcom_vic_ack,
	.irq_set_type	= qcom_vic_set_type,
	.flags		= IRQCHIP_SET_TYPE_MASKED | IRQCHIP_SKIP_SET_WAKE,
};

static void __exception_irq_entry qcom_vic_handle_irq(struct pt_regs *regs)
{
	struct qcom_vic *vic = qcom_vic;
	int bank;

	for (bank = 0; bank < VIC_NUM_BANKS; bank++) {
		u32 status = readl_relaxed(vic->base +
					   VIC_IRQ_STATUS0 + bank * 4);

		while (status) {
			int bit = __ffs(status);

			status &= ~BIT(bit);
			generic_handle_domain_irq(vic->domain, bank * 32 + bit);
		}
	}
}

static int qcom_vic_domain_map(struct irq_domain *d, unsigned int virq,
			       irq_hw_number_t hw)
{
	irq_set_chip_and_handler(virq, &qcom_vic_chip, handle_level_irq);
	irq_set_chip_data(virq, d->host_data);
	irq_set_probe(virq);

	return 0;
}

static const struct irq_domain_ops qcom_vic_domain_ops = {
	.map	= qcom_vic_domain_map,
	.xlate	= irq_domain_xlate_onecell,
};

static int __init qcom_vic_of_init(struct device_node *node,
				   struct device_node *parent)
{
	struct qcom_vic *vic;
	int i, ret;

	vic = kzalloc(sizeof(*vic), GFP_KERNEL);
	if (!vic)
		return -ENOMEM;

	raw_spin_lock_init(&vic->lock);

	vic->base = of_iomap(node, 0);
	if (!vic->base) {
		ret = -ENXIO;
		goto err_free;
	}

	/* Bring every line to a known state: IRQ (not FIQ), level/high,
	 * masked, and any latched edge cleared.
	 */
	for (i = 0; i < VIC_NUM_BANKS; i++) {
		writel_relaxed(0, vic->base + VIC_INT_SELECT0 + i * 4);
		writel_relaxed(0, vic->base + VIC_INT_TYPE0 + i * 4);
		writel_relaxed(0, vic->base + VIC_INT_POLARITY0 + i * 4);
		writel_relaxed(0, vic->base + VIC_INT_EN0 + i * 4);
		writel_relaxed(~0u, vic->base + VIC_INT_CLEAR0 + i * 4);
	}

	/* Simple (non-vectored) mode, then enable the IRQ and FIQ masters. */
	writel_relaxed(0, vic->base + VIC_CONFIG);
	writel_relaxed(3, vic->base + VIC_INT_MASTEREN);

	vic->domain = irq_domain_add_linear(node, VIC_NUM_IRQS,
					    &qcom_vic_domain_ops, vic);
	if (!vic->domain) {
		ret = -ENOMEM;
		goto err_unmap;
	}

	qcom_vic = vic;
	set_handle_irq(qcom_vic_handle_irq);

	pr_info("qcom-vic: %u interrupts at %pOF\n", VIC_NUM_IRQS, node);

	return 0;

err_unmap:
	iounmap(vic->base);
err_free:
	kfree(vic);

	return ret;
}

IRQCHIP_DECLARE(qcom_msm7x30_vic, "qcom,msm7x30-vic", qcom_vic_of_init);
