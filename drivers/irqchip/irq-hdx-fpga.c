// SPDX-License-Identifier: GPL-2.0
/*
 * Interrupt controller of the control FPGA of the Polycom HDX.
 *
 * The control FPGA (PCI 0123:0001) collects the interrupts of the blocks
 * it implements (the RS-232 ports of the cameras and of the room, the IR
 * receiver, ...) and drives a single line into the SoC: external
 * interrupt 1 of the MPC8343 IPIC.  Its BAR0 holds, for the PowerPC,
 *
 *   0x2800..0x280c  four status words, one bit per source (read only)
 *   0x2900..0x290c  four enable words, one bit per source
 *
 * Source n lives in word n / 32, and the bits are numbered from the most
 * significant one: source n is BIT(31 - n % 32).  A source stays pending
 * while its condition holds (a receive FIFO that is not empty, ...) and
 * goes away when the block is serviced, so the sources are level
 * triggered and there is nothing to acknowledge.  The status words show
 * the sources whether they are enabled or not.
 *
 * This is what the vendor's fpga.ko did (InitFPGAInterrupts,
 * EnableFPGAInterrupt and FPGAInterruptHandler); source 0x60 cascades the
 * interrupts of the Brio FPGA, which this driver does not handle.
 *
 * Copyright (C) 2026 Polycom HDX clean-room reimplementation
 */

#include <linux/bits.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/irq.h>
#include <linux/irqchip.h>
#include <linux/irqchip/chained_irq.h>
#include <linux/irqdomain.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_irq.h>
#include <linux/platform_device.h>
#include <linux/spinlock.h>

#define HDX_FPGA_INTC_STATUS	0x000
#define HDX_FPGA_INTC_ENABLE	0x100
#define HDX_FPGA_INTC_WORDS	4
#define HDX_FPGA_INTC_NR_IRQS	(HDX_FPGA_INTC_WORDS * 32)

struct hdx_fpga_intc {
	void __iomem *base;
	struct irq_domain *domain;
	int parent_irq;
	raw_spinlock_t lock;
	u32 enabled[HDX_FPGA_INTC_WORDS];
};

static inline unsigned int hdx_fpga_intc_word(irq_hw_number_t hwirq)
{
	return hwirq / 32;
}

static inline u32 hdx_fpga_intc_bit(irq_hw_number_t hwirq)
{
	return BIT(31 - hwirq % 32);
}

static void hdx_fpga_intc_update(struct irq_data *d, bool enable)
{
	struct hdx_fpga_intc *intc = irq_data_get_irq_chip_data(d);
	unsigned int word = hdx_fpga_intc_word(d->hwirq);
	unsigned long flags;

	raw_spin_lock_irqsave(&intc->lock, flags);
	if (enable)
		intc->enabled[word] |= hdx_fpga_intc_bit(d->hwirq);
	else
		intc->enabled[word] &= ~hdx_fpga_intc_bit(d->hwirq);
	/* the registers are little endian, like everything on the PCI bus */
	writel(intc->enabled[word],
	       intc->base + HDX_FPGA_INTC_ENABLE + 4 * word);
	raw_spin_unlock_irqrestore(&intc->lock, flags);
}

static void hdx_fpga_intc_mask(struct irq_data *d)
{
	hdx_fpga_intc_update(d, false);
}

static void hdx_fpga_intc_unmask(struct irq_data *d)
{
	hdx_fpga_intc_update(d, true);
}

static int hdx_fpga_intc_set_type(struct irq_data *d, unsigned int type)
{
	return type == IRQ_TYPE_LEVEL_HIGH ? 0 : -EINVAL;
}

static struct irq_chip hdx_fpga_intc_chip = {
	.name		= "hdx-fpga",
	.irq_mask	= hdx_fpga_intc_mask,
	.irq_unmask	= hdx_fpga_intc_unmask,
	.irq_set_type	= hdx_fpga_intc_set_type,
	.flags		= IRQCHIP_SKIP_SET_WAKE,
};

static int hdx_fpga_intc_map(struct irq_domain *d, unsigned int irq,
			     irq_hw_number_t hwirq)
{
	irq_set_chip_data(irq, d->host_data);
	irq_set_chip_and_handler(irq, &hdx_fpga_intc_chip, handle_level_irq);
	irq_set_noprobe(irq);

	return 0;
}

static const struct irq_domain_ops hdx_fpga_intc_domain_ops = {
	.map	= hdx_fpga_intc_map,
	.xlate	= irq_domain_xlate_onetwocell,
};

static void hdx_fpga_intc_handler(struct irq_desc *desc)
{
	struct hdx_fpga_intc *intc = irq_desc_get_handler_data(desc);
	struct irq_chip *chip = irq_desc_get_chip(desc);
	bool handled = false;
	unsigned int word;

	chained_irq_enter(chip, desc);

	for (word = 0; word < HDX_FPGA_INTC_WORDS; word++) {
		unsigned long pending;
		unsigned int bit;

		pending = readl(intc->base + HDX_FPGA_INTC_STATUS + 4 * word) &
			  READ_ONCE(intc->enabled[word]);

		for_each_set_bit(bit, &pending, 32) {
			generic_handle_domain_irq(intc->domain,
						  word * 32 + 31 - bit);
			handled = true;
		}
	}

	if (!handled)
		handle_bad_irq(desc);

	chained_irq_exit(chip, desc);
}

static int hdx_fpga_intc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct hdx_fpga_intc *intc;
	unsigned int word;

	intc = devm_kzalloc(dev, sizeof(*intc), GFP_KERNEL);
	if (!intc)
		return -ENOMEM;

	raw_spin_lock_init(&intc->lock);

	intc->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(intc->base))
		return PTR_ERR(intc->base);

	/* Nothing is enabled until somebody asks for it. */
	for (word = 0; word < HDX_FPGA_INTC_WORDS; word++)
		writel(0, intc->base + HDX_FPGA_INTC_ENABLE + 4 * word);

	intc->parent_irq = platform_get_irq(pdev, 0);
	if (intc->parent_irq < 0)
		return intc->parent_irq;

	intc->domain = irq_domain_add_linear(dev->of_node,
					     HDX_FPGA_INTC_NR_IRQS,
					     &hdx_fpga_intc_domain_ops, intc);
	if (!intc->domain)
		return -ENOMEM;

	irq_set_chained_handler_and_data(intc->parent_irq,
					 hdx_fpga_intc_handler, intc);

	platform_set_drvdata(pdev, intc);

	return 0;
}

static void hdx_fpga_intc_remove(struct platform_device *pdev)
{
	struct hdx_fpga_intc *intc = platform_get_drvdata(pdev);
	irq_hw_number_t hwirq;

	irq_set_chained_handler_and_data(intc->parent_irq, NULL, NULL);

	for (hwirq = 0; hwirq < HDX_FPGA_INTC_NR_IRQS; hwirq++)
		irq_dispose_mapping(irq_find_mapping(intc->domain, hwirq));

	irq_domain_remove(intc->domain);
}

static const struct of_device_id hdx_fpga_intc_of_match[] = {
	{ .compatible = "polycom,hdx-fpga-intc" },
	{ }
};
MODULE_DEVICE_TABLE(of, hdx_fpga_intc_of_match);

static struct platform_driver hdx_fpga_intc_driver = {
	.probe		= hdx_fpga_intc_probe,
	.remove_new	= hdx_fpga_intc_remove,
	.driver = {
		.name		= "hdx-fpga-intc",
		.of_match_table	= hdx_fpga_intc_of_match,
	},
};
module_platform_driver(hdx_fpga_intc_driver);

MODULE_DESCRIPTION("Polycom HDX control FPGA interrupt controller");
MODULE_LICENSE("GPL");
