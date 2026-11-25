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

/*
 * The IPC of Polycom's stack for an in-kernel client (what /dev/dhdN gives
 * to user space: tools/dhd-boot/dhdcam.c), e.g. the H.264 encoder as a V4L2
 * device (drivers/media/platform/hdx/hdx-dm6467-enc.c).  One client per
 * DM6467; while it is attached it gets every control message and every
 * record of the data ring, and owns the host pool (DHD_IOC_RXPOOL,
 * DHD_IOC_RXDATA and mmap() of /dev/dhdN fail with EBUSY; write() and
 * read() keep working, e.g. for dvsh).
 */
struct dm6467;

/**
 * struct dm6467_client_ops - the callbacks of the in-kernel client
 * @msg: a control message of the DaVinci (text, NUL-terminated, without it
 *	in @len): "RETN" answers and "CALL"s to the host's modules
 * @data: a record of the host's data ring: the DaVinci filled @len bytes of
 *	the host pool at @phys (e.g. "CALL Input" + BufT + the data)
 *
 * @reset: optional: the chip is about to be reset (@up false: whatever ran
 *	on it is lost) or the safe reset ended (@up true; it may have failed,
 *	see dm6467_rproc_ipc_up()).  Called from the task doing the reset,
 *	which may be the client's own (dm6467_rproc_reboot()): it must not take
 *	a lock held around that call nor wait for the DaVinci.
 *
 * @msg and @data are called from the work that polls the rings (process
 * context, one at a time).  They may send, but must not wait for an answer.
 */
struct dm6467_client_ops {
	void (*msg)(void *priv, const char *msg, size_t len);
	void (*data)(void *priv, u32 phys, u32 len);
	void (*reset)(void *priv, bool up);
};

struct dm6467 *dm6467_rproc_get(int idx);
void dm6467_rproc_put(struct dm6467 *d);
int dm6467_rproc_attach(struct dm6467 *d, const struct dm6467_client_ops *ops, void *priv);
void dm6467_rproc_detach(struct dm6467 *d);
void dm6467_rproc_set_fast(struct dm6467 *d, bool fast);
bool dm6467_rproc_ipc_up(struct dm6467 *d);
unsigned int dm6467_rproc_proc(struct dm6467 *d);
unsigned int dm6467_rproc_mods(struct dm6467 *d);
unsigned int dm6467_rproc_boots(struct dm6467 *d);
int dm6467_rproc_send(struct dm6467 *d, const char *msg);
int dm6467_rproc_send_data(struct dm6467 *d, u32 phys, const void *buf, size_t len);
int dm6467_rproc_send_data_ring(struct dm6467 *d, const u32 *bufs, unsigned int nbufs,
				const void *buf, size_t len);
void *dm6467_rproc_rxpool(struct dm6467 *d, u32 *phys, size_t *size);
void *dm6467_rproc_rxpool_seg(struct dm6467 *d, int seg, u32 *phys, size_t *size);
int dm6467_rproc_rxpool_alloc(struct dm6467 *d, int seg);
size_t dm6467_rproc_rxpool_size(struct dm6467 *d, int seg);
size_t dm6467_rproc_log_pos(struct dm6467 *d);
bool dm6467_rproc_log_find(struct dm6467 *d, size_t pos, const char *pat);
int dm6467_rproc_reboot(struct dm6467 *d);
int dm6467_rproc_safe_reset(struct dm6467 *d, const char *why);
void dm6467_rproc_fault(struct dm6467 *d, const char *why);
int dm6467_rproc_windows(struct dm6467 *d, u32 *win, int n);
int dm6467_rproc_addr_owner(u32 addr);

#endif /* __LINUX_REMOTEPROC_DM6467_H */
