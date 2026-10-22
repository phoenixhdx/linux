/* SPDX-License-Identifier: GPL-2.0 */
/*
 * The TI DM6467 ("DaVinci HD") of the Polycom HDX: the in-kernel interface
 * of its remoteproc driver (drivers/remoteproc/dm6467_rproc.c) for the
 * function drivers that sit on top of it.
 *
 * When a DM6467 runs TI's standard software stack (the "ti" stack: TI's
 * U-Boot and Linux 2.6.18 with an initramfs of ours), dm6467_rproc creates
 * the auxiliary device "dm6467_rproc.hdxpci", which the IP-over-PCI network
 * driver (drivers/net/hdxpci.c) binds to.  See
 * docs/hdx-fisico/diseno-drivers/30 and 33 of the HDX project.
 */
#ifndef __LINUX_REMOTEPROC_DM6467_H
#define __LINUX_REMOTEPROC_DM6467_H

#include <linux/auxiliary_bus.h>
#include <linux/types.h>

struct pci_dev;

/* The part of the DaVinci's DDR reserved for the link (ARM addresses) */
#define DM6467_LINK_BASE	0x87810000u
#define DM6467_LINK_SIZE	0x000F0000u	/* up to the CMEM, 0x87900000 */

/* The DM6467's PCI module (0x01C1A000, SPRUER2B section 3.2) */
#define DM6467_PCISTATSET	0x10
#define DM6467_PCISTATCLR	0x14
#define DM6467_PCIHINTSET	0x20
#define DM6467_PCIHINTCLR	0x24
#define DM6467_SOFT_INT(n)	(BIT(24) << (n))

/**
 * struct dm6467_link - what a function driver gets from dm6467_rproc
 * @adev: the auxiliary device ("dm6467_rproc.hdxpci")
 * @pdev: the DM6467 on the PCI bus; DMA allocations are made for it
 * @idx: the number of the DM6467 in the HDX (0..2)
 * @irq: its INTA, or 0 if there is none (then the driver polls)
 * @pci_regs: the DM6467's PCI module, mapped through BAR2
 * @link: DM6467_LINK_SIZE bytes of its DDR from DM6467_LINK_BASE, mapped
 *	through BAR4
 */
struct dm6467_link {
	struct auxiliary_device adev;
	struct pci_dev *pdev;
	int idx;
	int irq;
	void __iomem *pci_regs;
	void __iomem *link;
};

static inline struct dm6467_link *to_dm6467_link(struct auxiliary_device *adev)
{
	return container_of(adev, struct dm6467_link, adev);
}

#endif /* __LINUX_REMOTEPROC_DM6467_H */
