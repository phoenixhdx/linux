/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * The TI DaVinci-HD video accelerator of the Polycom HDX (PCI ID 104c:b002).
 *
 * The driver is a port of the mainline TI DaVinci VPE driver
 * (linux/drivers/media/platform/ti/vpe) to the PCI based DaVinci-HD of the
 * HDX 7000.  The VPE block (the m2m of V4L2) is in vpe.c, the VPDMA engine
 * is in vpdma.c, the scaler is in sc.c and the colour space converter is in
 * csc.c.  This header has the things that the two halves of the driver
 * share: the device and the buffer of scanout.
 *
 * Copyright (c) 2013 Texas Instruments Inc.
 * David Griego, <dagriego@biglakesoftware.com>
 * Dale Farnsworth, <dale@farnsworth.org>
 * Archit Taneja, <archit@ti.com>
 */

#ifndef TI_DAVINCI_HD_H
#define TI_DAVINCI_HD_H

#include <linux/cdev.h>
#include <linux/dma-mapping.h>
#include <linux/kref.h>
#include <linux/mutex.h>
#include <linux/pci.h>
#include <linux/scatterlist.h>
#include <linux/types.h>
#include <linux/wait.h>

#include <media/v4l2-device.h>
#include <media/videobuf2-v4l2.h>

#include "csc.h"
#include "sc.h"
#include "vpdma.h"

struct hdx_vcap;

/**
 * struct ti_davinci_hd_buffer - the buffer of scanout
 * @lock:	protects the fields below
 * @vaddr:	the address of the buffer for the CPU
 * @dma_addr:	the address of the buffer in the DDR of the SoC
 * @size:	the size of the buffer
 * @default_size: the size that the buffer has when it is allocated
 * @width:	the width of the frames that land in the buffer
 * @height:	the height of the frames that land in the buffer
 * @pitch:	the distance between two lines of the buffer
 * @format:	the fourcc of the frames that land in the buffer
 * @seq:	the number of the frames that have been published
 * @bytes:	the bytes that have been delivered
 * @external:	1 = the buffer belongs to somebody else (the DRM of the
 *		board): the driver only writes in it, it does not own it
 * @dmabuf:	the dma-buf that exports the buffer, if it is exported
 * @attach:	the attachment of an imported dma-buf (the buffer of the DRM)
 * @sgt:	the scatter list of the imported dma-buf
 * @wait:	the wait queue of the readers of the buffer
 *
 * The buffer of scanout is the memory of the DDR of the SoC where the
 * decoded frames land.  It is physically contiguous (it comes from the
 * coherent allocator of the DMA API) so that the address of it can be
 * programmed in the window of translation of the bridge (104c:9065) and the
 * frame can reach the memory of video of the FPGA without passing through
 * the CPU.
 *
 * The buffer can also be the one of somebody else: the user imports a
 * dma-buf (the framebuffer of the DRM, por ejemplo) with
 * TI_DAVINCI_HD_IOC_SET_SCANOUT and the engine of the codec writes the
 * decoded frames in it, sin copias.
 */
struct ti_davinci_hd_buffer {
	struct mutex		lock;	/* protects the fields below */
	struct device		*dev;		/* the PCI device */
	void			*vaddr;
	dma_addr_t		dma_addr;
	size_t			size;
	u32			default_size;
	u32			width;
	u32			height;
	u32			pitch;
	u32			format;
	u64			seq;
	u64			bytes;
	bool			external;
	struct dma_buf		*dmabuf;
	struct dma_buf_attachment *attach;
	struct sg_table		*sgt;
	wait_queue_head_t	wait;
};

/*
 * there is one vpe_dev structure per instance of the device, it is shared
 * by all the contexts of the m2m.
 */
struct vpe_dev {
	struct v4l2_device	v4l2_dev;
	struct video_device	vfd;
	struct v4l2_m2m_dev	*m2m_dev;

	atomic_t		num_instances;	/* count of driver instances */
	dma_addr_t		loaded_mmrs;	/* shadow mmrs in device */
	struct mutex		dev_mutex;
	spinlock_t		lock;		/* protects the state of the engine */

	int			irq;
	u32			irqst0;		/* the status saved by the hard IRQ */
	u32			irqst1;
	/*
	 * The bus delivers the values of the registers byte swapped (the
	 * PCI bus of the emulator is little endian and the DaVinci-HD is
	 * big endian).  See hdx_pid_is_swapped().
	 */
	bool			swap;
	struct pci_dev		*pci_dev;
	void __iomem		*base;		/* BAR0: the VPE registers */
	void __iomem		*vpe1;		/* BAR1: the rest of the VPE file */
	void __iomem		*host;		/* BAR2: the host interface */
	void __iomem		*vpdma_base;	/* BAR3: the VPDMA registers */

	struct vpdma_data	vpdma_data;
	struct vpdma_data	*vpdma;		/* vpdma data handle */
	struct sc_data		*sc;		/* scaler data handle */
	struct csc_data		*csc;		/* csc data handle */

	/*
	 * The capture node of the cameras: the frames that the codec
	 * decodes are the frames of the cameras (the DSP is what takes
	 * them out of the FPGA), so they are published there.  The node
	 * may not be there (the module of the capture node may not be
	 * loaded yet), so the pointer is taken when the streaming starts.
	 */
	struct hdx_vcap		*vcap;

	/*
	 * The capture of the cameras: the job that reads the video of the
	 * camera from the input port of the DaVinci and leaves it in the
	 * SDRAM of the DSP, from where it is copied to the buffer of the
	 * capture node.  It runs in its own work (and in its own list of
	 * the VPDMA) because it does not belong to any m2m context: the
	 * one that asks for the frames is the capture node of V4L2.
	 */
	struct work_struct	capture_work;
	struct workqueue_struct	*capture_wq;
	struct mutex		capture_lock;	/* the capture of the cameras */
	wait_queue_head_t	capture_wait;
	bool			capture_running;	/* the work is running */
	bool			capture_done;		/* the job has finished */
	u32			capture_width;
	u32			capture_height;
	u32			capture_lstride;
	u32			capture_cstride;
	u32			capture_size;
	struct vpdma_desc_list	capture_list;

	/*
	 * The half of the driver that is not the VPE: the character device
	 * (/dev/davinci_hdN), the buffer of scanout and the counters of
	 * the traffic.
	 */
	struct cdev		cdev;
	struct device		*char_dev;	/* the class device */
	dev_t			devt;		/* the device node */
	int			instance;	/* 0, 1 or 2 */
	struct ti_davinci_hd_buffer scanout;

	/* the counters of the traffic (the pixels never go through the CPU) */
	atomic64_t		bytes_dma;
	atomic64_t		bytes_cpu;
	atomic64_t		frames;
	atomic64_t		xfer_count;	/* the transfers of the common API */
	atomic_t		errors;
};

/*
 * Each VPE context can need up to 3 config descriptors, 7 input
 * descriptors, 3 output descriptors and 10 control descriptors.
 */
#define VPE_DESC_LIST_SIZE	(10 * VPDMA_DTD_DESC_SIZE +	\
				13 * VPDMA_CFD_CTD_DESC_SIZE)

/* The VPE half of the driver (vpe.c). */
int ti_davinci_hd_vpe_init(struct vpe_dev *dev);
void ti_davinci_hd_vpe_exit(struct vpe_dev *dev);
void ti_davinci_hd_vpe_shutdown(struct vpe_dev *dev);
void ti_davinci_hd_vpe_frame(struct vpe_dev *dev, dma_addr_t dst, u32 size,
			     u32 width, u32 height, u32 format);
bool ti_davinci_hd_pid_is_swapped(u32 pid);

#endif /* TI_DAVINCI_HD_H */
