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

/*
 * Peer DMA (doc 60 of the HDX project): another PCI master (a DM642) writes
 * straight into the DDR of a DM6467 that runs the ti stack.  Off by default
 * (peer_dma=0).  The master never gets a permission that outlives one
 * bounded transfer: the caller brackets each one with peer_begin() and
 * peer_end(), and everything that can reset, park, stop or reload the
 * DM6467 withdraws the permission and waits for the transfer in flight to
 * be over before it starts.  The caller must guarantee that its master
 * stops by itself at a deadline.
 *
 * Where: only in the payload of the buffer that a program of the DaVinci
 * reserved in its CMEM and leased in the page at DM6467_PEER_LEASE.  All
 * the words are little-endian.  The first half is written by the DaVinci,
 * the second one by the host:
 */
#define DM6467_PEER_LEASE	0x878D0000u	/* free page of the link area */
#define DM6467_PEER_CMEM_LO	0x87900000u	/* loadmodules.sh: phys_start */
#define DM6467_PEER_CMEM_HI	0x8BA00000u	/* loadmodules.sh: phys_end */
#define DM6467_PEER_MAX		0x00800000u
#define DM6467_PEER_GUARD_MIN	0x1000u
#define DM6467_PEER_MAGIC	0x4C503248u	/* "H2PL", written last */
#define DM6467_PEER_VERSION	1u
#define DM6467_PEER_O_MAGIC	0x00
#define DM6467_PEER_O_VERSION	0x04
#define DM6467_PEER_O_PHYS	0x08
#define DM6467_PEER_O_LEN	0x0c
#define DM6467_PEER_O_GUARD	0x10	/* bytes at each end, never written */
#define DM6467_PEER_O_CHECK	0x14	/* phys ^ len ^ guard ^ nonce ^ magic */
#define DM6467_PEER_O_STATE	0x18	/* 1 open, 2 closing, 3 closed */
#define DM6467_PEER_O_BEAT	0x1c
#define DM6467_PEER_O_NONCE	0x20
#define DM6467_PEER_O_RES	0x40	/* 8 words: the answer to a job, ack first */
#define DM6467_PEER_NRES	8
#define DM6467_PEER_O_BUSY	0x800	/* host: a transfer may be in flight */
#define DM6467_PEER_O_JOB	0x810	/* host: seq (last), offset, length, seed */

/**
 * struct dm6467_peer - a lease, as checked by dm6467_rproc_peer_open()
 * @bus: PCI bus address of the payload (after the first guard)
 * @len: its length
 * @nonce: the run of the DaVinci's program that leased it
 * @boot: the boot of the DM6467
 */
struct dm6467_peer {
	u32 bus;
	u32 len;
	u32 nonce;
	u32 boot;
};

struct pci_dev *dm6467_rproc_pdev(struct dm6467 *d);
int dm6467_rproc_peer_open(struct dm6467 *d, struct dm6467_peer *p);
int dm6467_rproc_peer_begin(struct dm6467 *d, const struct dm6467_peer *p, u32 off, u32 len);
void dm6467_rproc_peer_end(struct dm6467 *d, int err);
int dm6467_rproc_peer_job(struct dm6467 *d, const struct dm6467_peer *p, u32 seq, u32 off,
			  u32 len, u32 seed);
int dm6467_rproc_peer_result(struct dm6467 *d, const struct dm6467_peer *p, u32 *res);

/*
 * The same, with the ring of frames of media/hdx-peer-ring.h (the version 2
 * of the lease, doc 63): the page says where the buffers are and
 * peer_ring_begin() gives the address of a free one, with the permission
 * held.  These addresses never leave the kernel.
 */
#define DM6467_PEER_NPATH	4

/**
 * struct dm6467_peer_path - the devices that a write goes through
 * @dev: the master, its bridge, the bridge of the DM6467 and the DM6467
 * @serr: what 0x68 of the PI7C8150 had when the stream started
 * @note: what went wrong
 */
struct dm6467_peer_path {
	struct pci_dev *dev[DM6467_PEER_NPATH];
	u32 serr[DM6467_PEER_NPATH];
	char note[120];
};

struct hpr_meta;

/**
 * struct dm6467_ring - a ring, as checked by ring_open()
 * @width: of the frames
 * @height: of the frames
 * @frame: bytes of a frame (NV12, no padding)
 * @nbuf: how many buffers
 * @bus_lo: the lowest bus address of a payload
 * @bus_hi: the end of the highest one
 * @priv: of dm6467_rproc
 */
struct dm6467_ring {
	u32 width, height, frame, nbuf;
	u32 bus_lo, bus_hi;
	u32 priv[32];
};

/**
 * struct dm6467_peer_ops - the ring, for a module that may be loaded without
 * dm6467_rproc (symbol_get(dm6467_rproc_peer_ops))
 * @get: the DM6467 #idx, or NULL
 * @put: give it back
 * @ring_open: finds and checks the ring for frames of @w x @h (waits half a
 *	second to see it beat) and the path from @master to it, whose old
 *	errors are logged and cleared.  It gives no permission to write.
 *	-ENOENT: no ring of that size (yet)
 * @ring_begin: may the peer write a frame?  0: yes, in *@bus, the buffer *@buf;
 *	no reset of any DM6467 starts until ring_end(), from the same thread,
 *	a fraction of a second later at most.  -ENOBUFS: none free,
 *	-EBUSY: a reset is going on or about to; nothing may be written
 * @ring_drain: after the master stopped and something was read from it: what
 *	was posted got to the DM6467, and did anything of the path see an error?
 * @ring_end: the end.  @err == 0 and @m: the frame is published.  @err == 0
 *	and no @m: it was cut, the buffer is free again.  @err: as in
 *	dm6467_rproc_peer_end(): closed until the next boot of the DM6467
 */
struct dm6467_peer_ops {
	struct dm6467 *(*get)(int idx);
	void (*put)(struct dm6467 *d);
	int (*ring_open)(struct dm6467 *d, struct pci_dev *master, u32 w, u32 h,
			 struct dm6467_ring *r, struct dm6467_peer_path *path);
	int (*ring_begin)(struct dm6467 *d, struct dm6467_ring *r, u32 *buf, u32 *bus);
	int (*ring_drain)(struct dm6467 *d, struct dm6467_peer_path *path);
	void (*ring_end)(struct dm6467 *d, struct dm6467_ring *r, u32 buf,
			 struct hpr_meta *m, int err);
};

const struct dm6467_peer_ops *dm6467_rproc_peer_ops(void);

#endif /* __LINUX_REMOTEPROC_DM6467_H */
