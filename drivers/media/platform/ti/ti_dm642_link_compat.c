// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * The layer of compatibility with the factory firmware of the Polycom HDX.
 *
 * The ipc.ko of the factory (the 2.6.33 of the HDX) and the vload of TI
 * open two devices per processor:
 *
 *	/dev/dsp/sdramN	the memory of the processor (BAR0, 4 MiB)
 *	/dev/dsp/mmioN	the window of the registers (BAR1, 8 MiB)
 *
 * and they talk to them with the raw ioctl numbers of the factory:
 *
 *	0	the physical base of the memory
 *	1	the type of the processor (2 is this one)
 *	2	the address that the processor sees of the mproc_info
 *	3	the address that the processor sees of the semaphore
 *	4	the reset of the semaphore
 *	5	the destination of the next transfer
 *	6	the release from reset
 *
 * [re/out/ipc.c:1407-1439; re/out/vload.c:595-640]
 *
 * This module publishes those names so that the firmware of the factory
 * runs on the guest without being modified.  It is a compatibility layer
 * and nothing more: the API of the driver is the one of /dev/dm642N (see
 * include/uapi/linux/ti_dm642_link.h) and this layer can be left out of
 * the build.
 *
 * Copyright (C) 2026 Polycom HDX clean-room reimplementation
 */

#include <linux/capability.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include "ti_dm642_link.h"

/* The ioctls of the factory (the numbers, and nothing else). */
#define TI_DM642_LEGACY_IOCTL_BASE	0
#define TI_DM642_LEGACY_IOCTL_TYPE	1
#define TI_DM642_LEGACY_IOCTL_MPROC	2
#define TI_DM642_LEGACY_IOCTL_SEMAPHORE	3
#define TI_DM642_LEGACY_IOCTL_RESET_SEM	4
#define TI_DM642_LEGACY_IOCTL_DEST	5
#define TI_DM642_LEGACY_IOCTL_RELEASE	6

/**
 * struct ti_dm642_legacy - the state of one legacy node
 * @link: the link
 * @window: it is the window of the registers (and not the memory)
 */
struct ti_dm642_legacy {
	struct ti_dm642_link *link;
	bool window;
	struct cdev cdev;
};

static struct class *ti_dm642_legacy_class;
static dev_t ti_dm642_legacy_devt;
static struct ti_dm642_legacy *ti_dm642_legacy_nodes[TI_DM642_LINK_MAX_INSTANCES * 2];

static long ti_dm642_legacy_ioctl(struct file *file, unsigned int cmd,
				  unsigned long arg)
{
	struct ti_dm642_legacy *leg = file->private_data;
	struct ti_dm642_link *ln = leg->link;

	switch (cmd) {
	case TI_DM642_LEGACY_IOCTL_BASE:
		/* the physical base of the memory of the processor */
		return pci_resource_start(ln->pdev, 0);
	case TI_DM642_LEGACY_IOCTL_TYPE:
		/* the type of the processor: 2 is this one */
		return TI_DM642_LINK_DSP_TYPE;
	case TI_DM642_LEGACY_IOCTL_MPROC:
		/* the address that the processor sees of the mproc_info */
		return (unsigned long)(ln->mailbox_dma + 0x40000000ULL);
	case TI_DM642_LEGACY_IOCTL_SEMAPHORE:
		/* the address that the processor sees of the semaphore */
		return (unsigned long)(ln->mailbox_dma + 0x40000000ULL);
	case TI_DM642_LEGACY_IOCTL_RESET_SEM:
		WRITE_ONCE(*ln->handshake, 0);
		return 0;
	case TI_DM642_LEGACY_IOCTL_DEST:
		/* the destination of the next transfer */
		return (unsigned long)arg;
	case TI_DM642_LEGACY_IOCTL_RELEASE:
		/* the release from reset of the processor */
		if (!capable(CAP_SYS_RAWIO))
			return -EPERM;
		ti_dm642_link_run(ln);
		return 0;
	}

	return -ENOTTY;
}

static int ti_dm642_legacy_open(struct inode *inode, struct file *file)
{
	struct ti_dm642_legacy *leg;

	/* the cdev va embebido en el nodo, así que se llega a él */
	leg = container_of(inode->i_cdev, struct ti_dm642_legacy, cdev);
	if (!leg->link)
		return -ENODEV;
	file->private_data = leg;

	return nonseekable_open(inode, file);
}

static int ti_dm642_legacy_release(struct inode *inode, struct file *file)
{
	struct ti_dm642_legacy *leg = file->private_data;

	kfree(leg);

	return 0;
}

/**
 * ti_dm642_legacy_mmap - map the window of the legacy node
 * @file: the file
 * @vma: the area
 *
 * The factory maps the whole window of the node with the offset zero: the
 * 4 MiB of the memory for the sdram node and the 8 MiB of the registers
 * for the mmio node.
 */
static int ti_dm642_legacy_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct ti_dm642_legacy *leg = file->private_data;

	return ti_dm642_mmap_bar(leg->link, vma, leg->window ? 1 : 0);
}

static const struct file_operations ti_dm642_legacy_fops = {
	.owner		= THIS_MODULE,
	.open		= ti_dm642_legacy_open,
	.release	= ti_dm642_legacy_release,
	.unlocked_ioctl	= ti_dm642_legacy_ioctl,
	.compat_ioctl	= compat_ptr_ioctl,
	.mmap		= ti_dm642_legacy_mmap,
	.llseek		= noop_llseek,
};

/**
 * ti_dm642_legacy_add - publish the legacy nodes of one link
 * @ln: the link
 *
 * The answer is zero if the nodes are there.
 */
static int ti_dm642_legacy_add(struct ti_dm642_link *ln)
{
	unsigned int i;
	int err;

	for (i = 0; i < 2; i++) {
		struct ti_dm642_legacy *leg;
		struct device *node;
		bool window = i == 1;
		dev_t devt = MKDEV(MAJOR(ti_dm642_legacy_devt), ln->index * 2 + i);

		leg = kzalloc(sizeof(*leg), GFP_KERNEL);
		if (!leg)
			return -ENOMEM;

		leg->link = ln;
		leg->window = window;

		cdev_init(&leg->cdev, &ti_dm642_legacy_fops);
		leg->cdev.owner = THIS_MODULE;
		err = cdev_add(&leg->cdev, devt, 1);
		if (err) {
			kfree(leg);
			return err;
		}

		/*
		 * The '!' of the name becomes a '/', so the node of the
		 * factory ends up in /dev/dsp
		 * [drivers/base/core.c: device_get_devnode()].
		 */
		node = device_create(ti_dm642_legacy_class, ln->dev, devt, leg,
				     window ? "dsp!mmio%u" : "dsp!sdram%u",
				     ln->index);
		if (IS_ERR(node)) {
			cdev_del(&leg->cdev);
			kfree(leg);
			return PTR_ERR(node);
		}

		ti_dm642_legacy_nodes[ln->index * 2 + i] = leg;
	}

	return 0;
}

/**
 * ti_dm642_legacy_del - remove the legacy nodes of one link
 * @ln: the link
 */
static void ti_dm642_legacy_del(struct ti_dm642_link *ln)
{
	unsigned int i;

	for (i = 0; i < 2; i++) {
		struct ti_dm642_legacy *leg =
			ti_dm642_legacy_nodes[ln->index * 2 + i];

		if (!leg)
			continue;

		device_destroy(ti_dm642_legacy_class,
			       MKDEV(MAJOR(ti_dm642_legacy_devt),
				     ln->index * 2 + i));
		cdev_del(&leg->cdev);
		kfree(leg);
		ti_dm642_legacy_nodes[ln->index * 2 + i] = NULL;
	}
}

/**
 * ti_dm642_legacy_notify - the links that come and go
 * @nb: the notifier
 * @action: the event
 * @data: the link
 */
static int ti_dm642_legacy_notify(struct notifier_block *nb,
				  unsigned long action, void *data)
{
	struct ti_dm642_link *ln = data;

	switch (action) {
	case TI_DM642_LINK_ADD:
		ti_dm642_legacy_add(ln);
		break;
	case TI_DM642_LINK_REMOVE:
		ti_dm642_legacy_del(ln);
		break;
	}

	return NOTIFY_DONE;
}

static struct notifier_block ti_dm642_legacy_notifier = {
	.notifier_call = ti_dm642_legacy_notify,
};

static int __init ti_dm642_legacy_init(void)
{
	unsigned int i;
	int err;

	err = alloc_chrdev_region(&ti_dm642_legacy_devt, 0,
				  TI_DM642_LINK_MAX_INSTANCES * 2,
				  "ti_dm642_legacy");
	if (err)
		return err;

	ti_dm642_legacy_class = class_create("dsp");
	if (IS_ERR(ti_dm642_legacy_class)) {
		err = PTR_ERR(ti_dm642_legacy_class);
		unregister_chrdev_region(ti_dm642_legacy_devt,
					 TI_DM642_LINK_MAX_INSTANCES * 2);
		return err;
	}

	err = ti_dm642_link_notify_register(&ti_dm642_legacy_notifier);
	if (err) {
		class_destroy(ti_dm642_legacy_class);
		unregister_chrdev_region(ti_dm642_legacy_devt,
					 TI_DM642_LINK_MAX_INSTANCES * 2);
		return err;
	}

	/* the links that were already there when the layer arrived */
	for (i = 0; i < TI_DM642_LINK_MAX_INSTANCES; i++) {
		struct ti_dm642_link *ln = ti_dm642_link_get(i);

		if (ln)
			ti_dm642_legacy_add(ln);
	}

	return 0;
}

static void __exit ti_dm642_legacy_exit(void)
{
	unsigned int i;

	ti_dm642_link_notify_unregister(&ti_dm642_legacy_notifier);

	for (i = 0; i < TI_DM642_LINK_MAX_INSTANCES; i++) {
		struct ti_dm642_link *ln = ti_dm642_link_get(i);

		if (ln)
			ti_dm642_legacy_del(ln);
	}

	class_destroy(ti_dm642_legacy_class);
	unregister_chrdev_region(ti_dm642_legacy_devt,
				 TI_DM642_LINK_MAX_INSTANCES * 2);
}

module_init(ti_dm642_legacy_init);
module_exit(ti_dm642_legacy_exit);

MODULE_DESCRIPTION("Legacy nodes (/dev/dsp) of the PCI link of the TMS320DM642");
MODULE_LICENSE("GPL");
