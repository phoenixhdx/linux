/* SPDX-License-Identifier: GPL-2.0 */
/*
 * The ABI of the PCI link of the TMS320DM642 of the Polycom HDX.
 *
 * This header is the only definition of the contract between the kernel
 * driver (linux/drivers/media/platform/ti/ti_dm642_link.c) and the user
 * space.  The driver includes it from the tree of the kernel and the user
 * space includes the very same file, so there is only one copy of the
 * numbers, of the structures and of the layout.
 *
 * The rules are the rules of the uapi of Linux:
 *
 *  - only types of fixed width (__u8, __u32, __u64) and never a pointer,
 *    so that the layout is the same in the 32 bit PowerPC guest and in a
 *    64 bit host;
 *  - never a bare "int" and never a "long": their size depends on the
 *    architecture;
 *  - the structures only grow: a field is never moved, never removed and
 *    never changes its type.
 */
#ifndef _UAPI_LINUX_TI_DM642_LINK_H
#define _UAPI_LINUX_TI_DM642_LINK_H

#include <linux/types.h>

#ifdef __KERNEL__
#include <linux/ioctl.h>
#else
#include <sys/ioctl.h>
#endif

/* The magic of the ioctls of this driver. */
#define TI_DM642_LINK_IOC_MAGIC	'D'

/*
 * The number of instances of the DM642 of the HDX 7000 (the bus 1, from
 * 01:00.0 to 01:03.0).
 */
#define TI_DM642_LINK_MAX_INSTANCES	4

/*
 * The size of the window of the memory of the processor (BAR0) and of the
 * window of the registers (BAR1).
 */
#define TI_DM642_LINK_MEM_WINDOW	0x400000	/* 4 MiB */
#define TI_DM642_LINK_REG_WINDOW	0x800000	/* 8 MiB */

/*
 * The transfer count of the master of the processor is 16 bits, so a
 * transfer is 64 KiB - 1 bytes at most [SPRU581, Table 44].
 */
#define TI_DM642_LINK_MAX_XFER	0xffff

/* The flags of a transfer. */
#define TI_DM642_LINK_DMA_WRITE	(1u << 0)	/* the processor writes to the bus */
#define TI_DM642_LINK_DMA_READ	(1u << 1)	/* the processor reads from the bus */
#define TI_DM642_LINK_DMA_BLOCK	(1u << 2)	/* wait for the end of the transfer */

/**
 * struct ti_dm642_link_info - the state of one DM642
 * @index: the instance: 0 to 3
 * @irq: the IRQ of the PCI (the vector of the IPIC)
 * @bar0: the physical base of BAR0 (the memory of the processor)
 * @bar1: the physical base of BAR1 (the registers of the processor)
 * @bar2: the physical base of BAR2 (the space of the I/O ports)
 * @bar0_size: the size of BAR0, in bytes
 * @bar1_size: the size of BAR1, in bytes
 * @bar2_size: the size of BAR2, in bytes
 * @state: the value of the HSR (the status of the host)
 * @events: the events that are pending
 * @configured: the configuration of the processor is programmed
 * @page: the page of the processor that is visible in BAR0 (the DSPP)
 * @dma_done: the transfers that have finished
 * @dma_error: the transfers that have failed
 * @last_dsp_addr: the source of the last transfer (in the space of the DSP)
 * @last_pci_addr: the target of the last transfer (in the space of the PCI)
 * @last_len: the length of the last transfer, in bytes
 * @reserved: always zero
 */
struct ti_dm642_link_info {
	__u32 index;
	__u32 irq;
	__u64 bar0;
	__u64 bar1;
	__u64 bar2;
	__u32 bar0_size;
	__u32 bar1_size;
	__u32 bar2_size;
	__u32 state;
	__u32 events;
	__u32 configured;
	__u32 page;
	__u32 dma_done;
	__u32 dma_error;
	__u64 last_dsp_addr;
	__u64 last_pci_addr;
	__u32 last_len;
	__u32 reserved;
};

/**
 * struct ti_dm642_link_dma - one transfer of the master of the processor
 * @pci_addr: the address in the bus of the PCI
 * @dsp_addr: the address in the space of the processor
 * @len: the length, in bytes (64 KiB - 1 at most)
 * @flags: TI_DM642_LINK_DMA_*
 * @timeout_ms: how long to wait for the end, in milliseconds
 * @reserved: always zero
 *
 * The address of the bus of the PCI can be the memory of the video of the
 * control FPGA (0123:0001, BAR2, 0x70000000): the transfer happens in the
 * card and not a single byte goes through the CPU.
 */
struct ti_dm642_link_dma {
	__u64 pci_addr;
	__u64 dsp_addr;
	__u32 len;
	__u32 flags;
	__u32 timeout_ms;
	__u32 reserved;
};

/**
 * struct ti_dm642_link_page - the page of the processor in BAR0
 * @page: the page (the address of the window divided by 4 MiB)
 * @offset: the offset of the handshake inside the page
 * @value: the value that the host publishes in the handshake
 * @reserved: always zero
 *
 * The page is the DSPP register of the processor: it says which 4 MiB
 * window of the address space of the processor is the one that the host
 * sees in BAR0 [SPRU581, Table 36].  The handshake is a word of the
 * memory of the processor: the host publishes it there and the processor
 * reads it.
 */
struct ti_dm642_link_page {
	__u32 page;
	__u32 offset;
	__u32 value;
	__u32 reserved;
};

/**
 * struct ti_dm642_link_reg - one register of the window of the registers
 * @reg: the address of the register in the space of the processor
 * @val: the value of the register
 *
 * The window of BAR1 is the address space of the processor from
 * 0x01800000, so the address of a register is the one of the data sheet.
 */
struct ti_dm642_link_reg {
	__u32 reg;
	__u32 val;
};

/* The events of the link. */
#define TI_DM642_LINK_EV_INTA	(1u << 0)	/* the processor asked for an interrupt */
#define TI_DM642_LINK_EV_ERROR	(1u << 1)	/* a transfer was aborted */
#define TI_DM642_LINK_EV_DONE	(1u << 2)	/* a transfer finished */

#define TI_DM642_LINK_IOC_INFO		_IOR(TI_DM642_LINK_IOC_MAGIC, 1, \
					     struct ti_dm642_link_info)
#define TI_DM642_LINK_IOC_DMA		_IOWR(TI_DM642_LINK_IOC_MAGIC, 2, \
					     struct ti_dm642_link_dma)
#define TI_DM642_LINK_IOC_SET_PAGE	_IOW(TI_DM642_LINK_IOC_MAGIC, 3, \
					    struct ti_dm642_link_page)
#define TI_DM642_LINK_IOC_GET_PAGE	_IOR(TI_DM642_LINK_IOC_MAGIC, 4, \
					     struct ti_dm642_link_page)
#define TI_DM642_LINK_IOC_RESET		_IOW(TI_DM642_LINK_IOC_MAGIC, 5, \
					    __u32)
#define TI_DM642_LINK_IOC_RUN		_IOW(TI_DM642_LINK_IOC_MAGIC, 6, \
					    __u32)
#define TI_DM642_LINK_IOC_REG		_IOWR(TI_DM642_LINK_IOC_MAGIC, 7, \
					     struct ti_dm642_link_reg)
#define TI_DM642_LINK_IOC_ACK		_IOW(TI_DM642_LINK_IOC_MAGIC, 8, \
					    __u32)

#endif /* _UAPI_LINUX_TI_DM642_LINK_H */
