/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * The private interface of the driver of the PCI link of the TMS320DM642
 * of the Polycom HDX.
 *
 * It is shared by the driver itself and by the layer of compatibility
 * with the factory firmware (ti_dm642_link_compat.c), which publishes the
 * names of the devices that the ipc.ko and the vload of the factory
 * expect (/dev/dsp/sdramN and /dev/dsp/mmioN).
 */
#ifndef _TI_DM642_LINK_H
#define _TI_DM642_LINK_H

#include <linux/cdev.h>
#include <linux/fs.h>
#include <linux/notifier.h>
#include <linux/pci.h>
#include <linux/types.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

/* The number of instances of the processor in the HDX 7000. */
#define TI_DM642_LINK_MAX_INSTANCES	4

/* The type of the processor in the table of the ipc.ko of the factory. */
#define TI_DM642_LINK_DSP_TYPE	2

/* The events of the notifier of the links. */
#define TI_DM642_LINK_ADD	0
#define TI_DM642_LINK_REMOVE	1

/**
 * struct ti_dm642_link - the state of one link
 * @pdev: the PCI device
 * @dev: the device of the kernel
 * @index: the instance (0 to 3), the order of the bus
 * @regs: BAR1, the window of the registers (8 MiB)
 * @has_irq: the PCI core gave the link an interrupt and it is requested
 * @poll_work: without an interrupt, the work that looks at the HSR
 * @mailbox: the RAM that the processor sees, with the handshake register
 * @mailbox_dma: the address of the mailbox, for the DMA
 * @handshake: the register of the handshake (in the mailbox)
 * @events: the events that are pending, for the user space
 * @event_seq: the number of events that have been served
 * @lock: the lock of the state
 * @wait: the wait queue of the user space
 * @xfer_lock: the lock of the motor (one transfer at a time)
 * @configured: the configuration of the processor has been programmed
 * @cdev: the character device
 * @node: the node of the character device
 * @devt: the device number of the character device
 */
struct ti_dm642_link {
	struct pci_dev *pdev;
	struct device *dev;
	int index;

	void __iomem *regs_emif;	/* BAR1 + 0x00000000: the EMIFA */
	void __iomem *regs_ccfg;	/* BAR1 + 0x00040000: the cache */
	void __iomem *regs_pci;		/* BAR1 + 0x00400000: the PCI module */
	void __iomem *regs_io;		/* BAR1 + 0x0041F000: the HSR/HDCR/DSPP */
	void __iomem *dspmem;		/* BAR0: the memory of the processor */
	bool has_irq;
	struct delayed_work poll_work;

	void *mailbox;
	dma_addr_t mailbox_dma;
	u32 *handshake;

	u32 events;
	u32 event_seq;

	/*
	 * The counters of the common interface (no cpu_bytes: no path of the
	 * driver copies data with the CPU).
	 */
	u64 xfer_bytes;
	u64 xfer_count;

	spinlock_t lock;
	wait_queue_head_t wait;
	struct mutex xfer_lock;

	bool configured;

	/* an in-kernel client told of every request of the processor */
	void (*client_cb)(void *data);
	void *client_data;

	struct cdev cdev;
	struct device *node;
	dev_t devt;

	/*
	 * El sondeo del HSR en reposo (al final: los campos de arriba no se
	 * mueven, los módulos que usan la estructura no cambian).
	 */
	unsigned long poll_event;	/* jiffies del último pedido del DSP */
	bool poll_idle;			/* el sondeo está en el ritmo lento */
};

/**
 * ti_dm642_link_get - the instance of a link
 * @index: the number of the instance
 *
 * The answer is NULL if there is no such link.
 */
struct ti_dm642_link *ti_dm642_link_get(u32 index);

/**
 * ti_dm642_mmap_bar - map one of the windows of the processor
 * @ln: the link
 * @vma: the area to map
 * @bar: the BAR to map (0 is the memory of the processor, 1 the registers)
 */
int ti_dm642_mmap_bar(struct ti_dm642_link *ln, struct vm_area_struct *vma,
		      int bar);

/**
 * ti_dm642_link_run - release the processor from reset
 * @ln: the link
 */
void ti_dm642_link_run(struct ti_dm642_link *ln);

/**
 * ti_dm642_link_reset - put the processor in reset
 * @ln: the link
 */
void ti_dm642_link_reset(struct ti_dm642_link *ln);

/**
 * ti_dm642_link_configure - warm reset and the configuration of the factory
 * @ln: the link
 */
void ti_dm642_link_configure(struct ti_dm642_link *ln);

/**
 * ti_dm642_link_set_page - point the window of BAR0 at a page of 4 MiB
 * @ln: the link
 * @page: the address of the processor >> 22
 */
int ti_dm642_link_set_page(struct ti_dm642_link *ln, u32 page);

/**
 * ti_dm642_link_set_client - be told of the interrupt requests of the DSP
 * @ln: the link
 * @cb: called (from the interrupt or the poll of the HSR, atomic context)
 *	after each request of the processor (RSTSRC.INTREQ); NULL to stop
 * @data: its argument
 */
void ti_dm642_link_set_client(struct ti_dm642_link *ln, void (*cb)(void *data),
			      void *data);

/**
 * ti_dm642_link_notify_register - be told of the links
 * @nb: the notifier
 *
 * The answer is zero if the notifier is registered.
 */
int ti_dm642_link_notify_register(struct notifier_block *nb);

/**
 * ti_dm642_link_notify_unregister - do not tell of the links anymore
 * @nb: the notifier
 */
void ti_dm642_link_notify_unregister(struct notifier_block *nb);

#endif /* _TI_DM642_LINK_H */
