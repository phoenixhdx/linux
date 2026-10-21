/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * The common interface of the media devices of the Polycom HDX.
 *
 * ⚠️ THIS IS **NOT** A LINUX STANDARD INTERFACE.  It is a private
 * extension of this project, and it exists only for the two things the
 * standard interfaces do not cover:
 *
 *   1) the mailbox of the DM642 video DSPs, whose firmware is the one of
 *      the factory and whose protocol has no equivalent in the kernel;
 *   2) the counters that say how many bytes moved through each engine and,
 *      above all, **how many went through the CPU** (cpu_bytes), which is
 *      the metric of the "video path without CPU" objective.
 *
 * The standard path, the one that makes ffmpeg work out of the box, is:
 *
 *   - **V4L2 mem2mem** for the codec accelerators (the DaVinci-HD): the
 *     node is a normal /dev/videoN and ffmpeg drives it with the
 *     v4l2m2m wrapper (h264_v4l2m2m and friends);
 *   - **DRM with PRIME** for the display: the scanout buffer is a
 *     drm_gem object and it is exported/imported with dma-buf, so that
 *     the codec writes into it and the display reads it without a copy;
 *   - **ALSA** for the audio.
 *
 * A driver of this project implements this header as an *addition*: the
 * user space that only speaks V4L2 and DRM never sees it, and nothing
 * here is required to use the accelerators with ffmpeg.
 *
 * What this header is for
 * -----------------------
 *
 * The HDX has four kinds of devices that move video bytes, and until now
 * each one had its own private way of doing it:
 *
 *   - the control FPGA (0123:0001): its BAR2 and BAR3 are the video memory
 *     that the 9450 scaler scans;
 *   - the DM642 video DSPs (104c:9065, four of them): they decode into
 *     their own SDRAM and their own DMA engine moves the result
 *     (PCIMA is a PCI bus address, so it can target the FPGA directly);
 *   - the DaVinci-HD cores (104c:b002, three of them): the VPDMA decodes
 *     into their BAR4 (256 MiB);
 *   - the SoC itself (MPC8343E): the eLo DMA engine is the bus master of
 *     the root complex and can reach any device on the bus.
 *
 * Each of them has a *different* DMA engine with a *different* reach, so
 * the route of a frame is a decision, not a constant.  This header
 * defines the vocabulary of that decision, so that a user space program
 * (the router of the media engine, or the API of configuration) can ask
 * every device the same three questions:
 *
 *   1) which memory spaces do you expose?      (HDX_MEDIA_IOC_GET_EP)
 *   2) which of them can your engine reach?     (the caps of the endpoint)
 *   3) move these bytes from here to there.     (HDX_MEDIA_IOC_XFER)
 *
 * The rules of the uapi of Linux:
 *
 *   - only types of fixed width (__u8, __u32, __u64) and never a pointer,
 *     so that the layout is the same in the 32 bit PowerPC guest and in a
 *     64 bit host;
 *   - never a bare "int" and never a "long": their size depends on the
 *     architecture;
 *   - the structures only grow: a field is never moved, never removed and
 *     never changes its type;
 *   - every ioctl has its own number and its own magic, and the numbers
 *     of a driver never change.
 */
#ifndef _UAPI_LINUX_HDX_MEDIA_H_
#define _UAPI_LINUX_HDX_MEDIA_H_

#include <linux/types.h>

#ifdef __KERNEL__
#include <linux/ioctl.h>
#else
#include <sys/ioctl.h>
#endif

/* The magic of the ioctls of the common interface. */
#define HDX_MEDIA_IOC_MAGIC	'H'

/*
 * The kinds of memory an endpoint can point at.
 *
 * The kind is not decoration: the engines use it to decide whether a
 * transfer makes sense (a frame decoder does not write to a register
 * window), and the router of the media engine uses it to pick the route
 * that keeps the CPU out of the data path.
 */
#define HDX_EP_HOST_RAM		0	/* the DDR of the SoC */
#define HDX_EP_FPGA_VIDEO	1	/* the video memory of the FPGA (BAR2/OSD0, BAR3/OSD1) */
#define HDX_EP_FPGA_REGS	2	/* the register windows of the FPGA (BAR0, BAR1) */
#define HDX_EP_DM642_SDRAM	3	/* the SDRAM of a DM642, through its 4 MiB window */
#define HDX_EP_DM642_REGS	4	/* the register window of a DM642 (BAR1, BAR2) */
#define HDX_EP_DAVINCI_SDRAM	5	/* the SDRAM of a DaVinci-HD (BAR4, 256 MiB) */
#define HDX_EP_DAVINCI_REGS	6	/* the register windows of a DaVinci-HD (BAR0..BAR3) */
#define HDX_EP_TRIMEDIA_MEM	7	/* the memory of the TriMedia codec */
#define HDX_EP_PCI_IO		8	/* the I/O space of a device on the bus */
#define HDX_EP_TYPE_NUM		9

/* The capabilities of an endpoint: what an engine may do with it. */
#define HDX_EP_C_DMA_SRC	(1u << 0)	/* an engine may read from it */
#define HDX_EP_C_DMA_DST	(1u << 1)	/* an engine may write to it */
#define HDX_EP_C_MMAP		(1u << 2)	/* the host may map it */
#define HDX_EP_C_PEER		(1u << 3)	/* a device other than the host may reach it */
#define HDX_EP_C_SCANOUT	(1u << 4)	/* it is the frame buffer of a display */
#define HDX_EP_C_CMA		(1u << 5)	/* it comes from the CMA pool */
#define HDX_EP_C_DMABUF		(1u << 6)	/* it can be exported as a dma-buf */

/*
 * The ways a transfer can be done.
 *
 * The flags are a *request*: the engine tells the caller what it did in
 * the "engine" field of struct hdx_xfer, so a program can always find
 * out whether the CPU ended up in the data path.
 */
#define HDX_XFER_F_ENGINE	(1u << 0)	/* the engine of the device does it */
#define HDX_XFER_F_CPU		(1u << 1)	/* the CPU copies (the last resort) */
#define HDX_XFER_F_PEER		(1u << 2)	/* a peer engine does it, the host is not involved */
#define HDX_XFER_F_SYNC		(1u << 3)	/* wait for the end of the transfer */

/* The engines that can do a transfer, as reported in hdx_xfer.engine. */
#define HDX_ENGINE_NONE		0	/* the CPU did it (and the caller asked for it) */
#define HDX_ENGINE_ELO		1	/* the eLo DMA of the SoC */
#define HDX_ENGINE_DM642	2	/* the DMA engine of a DM642 */
#define HDX_ENGINE_DAVINCI	3	/* the VPDMA of a DaVinci-HD */
#define HDX_ENGINE_TRIMEDIA	4	/* the engine of the TriMedia */
#define HDX_ENGINE_NUM		5

/*
 * The mask of the engines of a device (the field "engines" of
 * struct hdx_dev_info): the bit N-1 means the engine N, so the mask of
 * the eLo DMA is 1, the one of the DM642 is 2, the one of the DaVinci
 * is 4 and the one of the TriMedia is 8.  A device with more than one
 * engine ORs the masks of its engines.
 */
#define HDX_ENGINE_MASK(e)	(1u << ((e) - 1))

/**
 * struct hdx_endpoint - a piece of memory a device exposes
 * @type:	HDX_EP_*: the kind of memory
 * @instance:	which device of that kind: 0 is the first one enumerated
 * @addr:	the address in the bus (a PCI address for the devices on the
 *		bus, a physical address for the DDR of the SoC)
 * @size:	the size of the window, in bytes
 * @offset:	the offset of the buffer inside the window
 * @length:	the size of the buffer, in bytes
 * @caps:	HDX_EP_C_*: what may be done with it
 * @dma_addr:	the address the DMA engines have to use (it may be
 *		different from @addr: the DDR of the SoC is at a different
 *		address in the map of the bus)
 * @flags:	HDX_EP_F_*: reserved for the future, always zero
 *
 * The address of a window is what the engines need; the @type and the
 * @caps are what the router needs to decide the route.  A buffer that
 * lives in the DDR of the SoC is reached by the eLo DMA with its
 * physical address, and by the devices of the bus with the address of
 * the bus: that is why there are two addresses.
 */
struct hdx_endpoint {
	__u32 type;
	__u32 instance;
	__u64 addr;
	__u64 size;
	__u64 offset;
	__u64 length;
	__u32 caps;
	__u32 flags;
	__u64 dma_addr;
};

/**
 * struct hdx_xfer - move bytes from one endpoint to another
 * @src:	where the bytes come from
 * @dst:	where they go
 * @length:	how many bytes
 * @flags:	HDX_XFER_F_*: how it has to be done
 * @timeout_ms:how long to wait for the end of the transfer, in
 *		milliseconds; 0 means the default of the driver
 * @bytes:	output: the bytes that were really moved
 * @engine:	output: the engine that did it (HDX_ENGINE_*)
 * @status:	output: 0 if it went well, a negative errno if not
 * @reserved:	reserved, always zero
 *
 * The ioctl is refused with -EOPNOTSUPP when the engine cannot reach one
 * of the two endpoints: that is the honest answer, and it is what lets
 * the router try the next engine instead of silently copying with the
 * CPU.
 */
struct hdx_xfer {
	struct hdx_endpoint src;
	struct hdx_endpoint dst;
	__u64 length;
	__u32 flags;
	__u32 timeout_ms;
	__u64 bytes;
	__u32 engine;
	__s32 status;
	__u32 reserved[2];
};

/**
 * struct hdx_dev_info - what a device is and what it can do
 * @vendor:	the PCI vendor id, or 0 for a device that is not on the bus
 * @device:	the PCI device id
 * @instance:	which one of the devices of that kind
 * @irq:	the interrupt line of the device
 * @node:	the number of the character device (the minor)
 * @engines:	a bit mask of the engines of the device: the bit N-1
 *		means the engine N (HDX_ENGINE_MASK()), so the mask of
 *		the eLo DMA is 1, the one of the DM642 is 2, the one of
 *		the DaVinci is 4 and the one of the TriMedia is 8
 * @endpoints:	how many endpoints the device exposes
 * @xfer_bytes:	output: the bytes that have moved through this device
 * @xfer_count:	output: the transfers that have finished
 * @cpu_bytes:	output: the bytes that the CPU copied (the honest measure
 *		of how much of the video path still goes through the host)
 * @flags:	reserved, always zero
 */
struct hdx_dev_info {
	__u32 vendor;
	__u32 device;
	__u32 instance;
	__u32 irq;
	__u32 node;
	__u32 engines;
	__u32 endpoints;
	__u64 xfer_bytes;
	__u64 xfer_count;
	__u64 cpu_bytes;
	__u32 flags;
	__u32 reserved[3];
};

/*
 * The ioctls.  Every driver that implements the common interface answers
 * to all of them: the ones that do not apply to it fail with
 * -EOPNOTSUPP, never with a wrong answer.
 */
#define HDX_MEDIA_IOC_GET_INFO		_IOR(HDX_MEDIA_IOC_MAGIC, 1, \
					     struct hdx_dev_info)
#define HDX_MEDIA_IOC_NUM_EP		_IOR(HDX_MEDIA_IOC_MAGIC, 2, __u32)
#define HDX_MEDIA_IOC_GET_EP		_IOWR(HDX_MEDIA_IOC_MAGIC, 3, \
					      struct hdx_endpoint)
#define HDX_MEDIA_IOC_XFER		_IOWR(HDX_MEDIA_IOC_MAGIC, 4, \
					      struct hdx_xfer)
#define HDX_MEDIA_IOC_STATS		_IOWR(HDX_MEDIA_IOC_MAGIC, 5, \
					      struct hdx_dev_info)

#endif /* _UAPI_LINUX_HDX_MEDIA_H_ */
