// SPDX-License-Identifier: GPL-2.0-only
/*
 * The TI DaVinci-HD video accelerator of the Polycom HDX (PCI ID 104c:b002).
 *
 * The DaVinci-HD is the codec engine of the board: it decodes the frames
 * that the cameras of the HDX deliver.  It is a PCI device with five
 * windows:
 *
 *   BAR0  32 KiB   the register file of the VPE (the video processing
 *                  engine: the scaler and the colour space converter)
 *   BAR1  32 KiB   the second half of the register file of the VPE (the
 *                  firmware of the HDX maps the BAR0 and the BAR1 as one
 *                  window of 64 KiB, re/out/ipc.c:168-169)
 *   BAR2   4 MiB   the host interface: the doorbells and the "trap word"
 *                  path, the copy of a buffer between the DDR of the SoC
 *                  and the SDRAM of the DSP
 *   BAR3 128 KiB   the register block of the VPDMA (the engine of DMA)
 *   BAR4 256 MiB   the SDRAM of the DSP (it is not mapped: the driver
 *                  only needs its address, the copy engine of the device
 *                  does the transfers)
 *
 * The driver has two halves:
 *
 *   - the VPE (vpe.c): the node of V4L2 that exposes the engine as a
 *     memory-to-memory device, a stateless codec that decodes an H.264 or
 *     an HEVC frame into a YUV 4:2:0 frame.  It is a port of the mainline
 *     driver of the VPE of the DRA7 (drivers/media/platform/ti/vpe).
 *
 *   - the character device of this file (/dev/davinci_hd0, /dev/davinci_hd1
 *     and /dev/davinci_hd2): the state of the engine and, above all, the
 *     *buffer of scanout*, the memory of the DDR of the SoC where the
 *     decoded frames land.  That buffer is the contract with the other two
 *     drivers of the video path of the board (the DRM of the board and the
 *     bridge 104c:9065): it is exported as a dma-buf and its address is
 *     published, so that the engine of the bridge can move the frame to
 *     the memory of video of the FPGA without the CPU being in the middle.
 *     The contract is struct hdx_dma_buffer, the same one that the DRM of
 *     the board uses (include/uapi/linux/hdx_scanout.h).
 *
 * The pixels never go through the CPU: the VPDMA writes the decoded frame
 * in the SDRAM of the DSP and the copy engine of the device (the "trap
 * word" path, the one that the firmware of the HDX uses) moves it to the
 * DDR of the SoC.  The counter "bytes_cpu" of the character device is
 * there to prove it: it is always zero.
 *
 * Copyright (c) 2013 Texas Instruments Inc.
 * David Griego, <dagriego@biglakesoftware.com>
 * Dale Farnsworth, <dale@farnsworth.org>
 * Archit Taneja, <archit@ti.com>
 */

#include <linux/atomic.h>
#include <linux/cdev.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/fs.h>
#include <linux/highmem.h>
#include <linux/idr.h>
#include <linux/ioctl.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pci.h>
#include <linux/poll.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#include <media/v4l2-device.h>

#include <uapi/linux/hdx_media.h>
#include <uapi/linux/ti_davinci_hd.h>

#include "ti_davinci_hd.h"
#include "vpdma_priv.h"
#include "vpe_regs.h"

#define TI_DAVINCI_HD_DRIVER_NAME	"ti_davinci_hd"
#define TI_DAVINCI_HD_CLASS_NAME	"davinci_hd"
#define TI_DAVINCI_HD_DEVICE_NAME	"davinci_hd"

/*
 * The DDR of the SoC, as the devices of the bus PCI see it: the map of
 * buses of the MPC83xx puts it at 0x40000000 (it is the offset that the
 * driver of the vendor uses in the descriptor of its DMA,
 * re/out/ipc.c:2474-2476).  The engine of copy of the SoC addresses it
 * with the physical address.
 */
#define TI_DAVINCI_HD_PCI_DDR_OFFSET	0x40000000ULL

/*
 * The default size of the buffer of scanout: a frame of 1920x1080 in NV12
 * (a plane of luma and a plane of chroma interleaved).
 */
#define TI_DAVINCI_HD_SCANOUT_DEFAULT	(1920 * 1080 * 3 / 2)

/* The biggest buffer of scanout that the driver accepts. */
#define TI_DAVINCI_HD_SCANOUT_MAX	(16 * 1024 * 1024)

/* The number of channels and of lists of the VPDMA. */
#define TI_DAVINCI_HD_VPDMA_CHANNELS	256
#define TI_DAVINCI_HD_VPDMA_LISTS	8

/* The number of instances of the device that the board has. */
#define TI_DAVINCI_HD_MAX_DEVICES	8

/* The instance of the device (/dev/davinci_hdN). */
static DEFINE_IDA(ti_davinci_hd_ida);

/* The class of the character devices. */
static struct class *ti_davinci_hd_class;

/* The major of the character devices (the minor is the instance). */
static dev_t ti_davinci_hd_devt;

/*
 * The dma-buf that exports the buffer of scanout.
 *
 * The driver does not have a DRM device of its own (the DaVinci-HD is a
 * codec engine, it has no display engine: the surface that the FPGA scans
 * out belongs to the DRM of the board), so it cannot create a drm_gem
 * object.  What it exports is a plain dma-buf, the very same object that
 * drm_gem_prime_export() produces: the importer (the driver of the bridge)
 * uses dma_buf_import() with it, exactly as it would do with the buffer of
 * the DRM.
 */
struct ti_davinci_hd_dmabuf {
	struct dma_buf		buf;
	struct device		*dev;		/* the PCI device */
	void			*vaddr;		/* the buffer */
	dma_addr_t		dma_addr;	/* its address in the DDR */
	size_t			size;
	struct list_head	attachments;
	struct mutex		lock;	/* protects the list of attachments */
};

/* ------------------------------------------------------------------------ */
/* The buffer of scanout                                                      */
/* ------------------------------------------------------------------------ */

/*
 * Release the buffer of scanout.
 */
static void ti_davinci_hd_scanout_free(void *data)
{
	struct ti_davinci_hd_buffer *scanout = data;

	if (scanout->vaddr) {
		dma_free_coherent(scanout->dev, scanout->size, scanout->vaddr,
				  scanout->dma_addr);
		scanout->vaddr = NULL;
	}
}

/*
 * Allocate the buffer of scanout.
 *
 * The buffer comes from the coherent allocator of the DMA API: it is
 * physically contiguous, so its address can be programmed in the window of
 * translation of the bridge and the engine of the bridge can write in it
 * (or read it) without going through the host.  When the kernel has a CMA
 * area for the device, this is the area that the allocation comes from.
 */
static int ti_davinci_hd_scanout_alloc(struct vpe_dev *dev, size_t size)
{
	struct ti_davinci_hd_buffer *scanout = &dev->scanout;
	void *vaddr;
	int ret;

	if (scanout->vaddr)
		return -EBUSY;

	if (!size || size > TI_DAVINCI_HD_SCANOUT_MAX)
		return -EINVAL;

	vaddr = dma_alloc_coherent(scanout->dev, size, &scanout->dma_addr,
				   GFP_KERNEL);
	if (!vaddr)
		return -ENOMEM;

	/*
	 * The memory is released when the device goes away: the dma-buf
	 * that exports it takes a reference of the module, so the module
	 * cannot go away while the buffer is in use.
	 */
	ret = devm_add_action_or_reset(scanout->dev,
				       ti_davinci_hd_scanout_free, scanout);
	if (ret) {
		dma_free_coherent(scanout->dev, size, vaddr, scanout->dma_addr);
		return ret;
	}

	scanout->vaddr = vaddr;
	scanout->size = size;
	scanout->width = 0;
	scanout->height = 0;
	scanout->format = 0;
	scanout->pitch = 0;
	scanout->seq = 0;
	scanout->bytes = 0;
	scanout->external = false;

	return 0;
}

/* ------------------------------------------------------------------------ */
/* The dma-buf that exports the buffer of scanout                             */
/* ------------------------------------------------------------------------ */

/* ------------------------------------------------------------------------ */
/* The dma-buf that exports the buffer of scanout                             */
/* ------------------------------------------------------------------------ */

/*
 * Release a buffer of scanout that came from outside (the framebuffer of
 * the DRM, importado por el usuario con TI_DAVINCI_HD_IOC_SET_SCANOUT).
 */
static void ti_davinci_hd_scanout_unimport(struct ti_davinci_hd_buffer *scanout)
{
	if (scanout->sgt) {
		dma_buf_unmap_attachment_unlocked(scanout->attach, scanout->sgt,
						  DMA_BIDIRECTIONAL);
		scanout->sgt = NULL;
	}
	if (scanout->attach) {
		dma_buf_detach(scanout->dmabuf, scanout->attach);
		scanout->attach = NULL;
	}
	if (scanout->dmabuf) {
		dma_buf_put(scanout->dmabuf);
		scanout->dmabuf = NULL;
	}
}

/*
 * Import a dma-buf as the buffer of scanout.
 *
 * El buffer importado es el framebuffer del DRM (el usuario lo exporta con
 * la API estandar de PRIME, DRM_IOCTL_PRIME_HANDLE_TO_FD, y lo pasa aqui
 * con el fd).  A partir de ese momento el motor de copia del codec
 * escribe los frames decodificados directamente en el, sin que la CPU
 * toque un solo pixel: el scanout lo lee el motor del otro device.
 *
 * El motor de copia del DaVinci solo sabe escribir en un buffer
 * contiguo, asi que el dma-buf tiene que ser de una sola pieza.
 */
static int ti_davinci_hd_scanout_import(struct vpe_dev *dev, int fd)
{
	struct ti_davinci_hd_buffer *scanout = &dev->scanout;
	struct dma_buf *dbuf;
	struct dma_buf_attachment *attach;
	struct sg_table *sgt;
	dma_addr_t addr;
	int ret;

	dbuf = dma_buf_get(fd);
	if (IS_ERR(dbuf))
		return PTR_ERR(dbuf);

	attach = dma_buf_attach(dbuf, &dev->pci_dev->dev);
	if (IS_ERR(attach)) {
		dma_buf_put(dbuf);
		return PTR_ERR(attach);
	}

	/*
	 * El mapa se hace para el device del DaVinci, de modo que la
	 * direccion que sale es la que ve el motor de copia (la del bus
	 * PCI), no la que ve la CPU.
	 */
	sgt = dma_buf_map_attachment_unlocked(attach, DMA_BIDIRECTIONAL);
	if (IS_ERR(sgt)) {
		ret = PTR_ERR(sgt);
		dma_buf_detach(dbuf, attach);
		dma_buf_put(dbuf);
		return ret;
	}

	if (sgt->nents != 1) {
		dma_buf_unmap_attachment_unlocked(attach, sgt,
						  DMA_BIDIRECTIONAL);
		dma_buf_detach(dbuf, attach);
		dma_buf_put(dbuf);
		return -EINVAL;
	}

	addr = sg_dma_address(sgt->sgl);
	if (!addr) {
		dma_buf_unmap_attachment_unlocked(attach, sgt,
						  DMA_BIDIRECTIONAL);
		dma_buf_detach(dbuf, attach);
		dma_buf_put(dbuf);
		return -EINVAL;
	}

	mutex_lock(&scanout->lock);
	ti_davinci_hd_scanout_unimport(scanout);
	scanout->dmabuf = dbuf;
	scanout->attach = attach;
	scanout->sgt = sgt;
	scanout->dma_addr = addr;
	scanout->size = dbuf->size;
	scanout->external = true;
	mutex_unlock(&scanout->lock);

	return 0;
}

static int ti_davinci_hd_dmabuf_attach(struct dma_buf *buf,
				       struct dma_buf_attachment *attach)
{
	struct ti_davinci_hd_dmabuf *dbuf = buf->priv;

	mutex_lock(&dbuf->lock);
	list_add_tail(&attach->node, &dbuf->attachments);
	mutex_unlock(&dbuf->lock);

	return 0;
}

static void ti_davinci_hd_dmabuf_detach(struct dma_buf *buf,
					struct dma_buf_attachment *attach)
{
	struct ti_davinci_hd_dmabuf *dbuf = buf->priv;

	mutex_lock(&dbuf->lock);
	list_del(&attach->node);
	mutex_unlock(&dbuf->lock);
}

static struct sg_table *
ti_davinci_hd_dmabuf_map_dma_buf(struct dma_buf_attachment *attach,
				 enum dma_data_direction dir)
{
	struct ti_davinci_hd_dmabuf *dbuf = attach->dmabuf->priv;
	struct sg_table *sgt;
	struct page **pages;
	unsigned int npages;
	struct page *page;
	unsigned int i;
	int ret;

	/*
	 * The buffer is physically contiguous, so its pages are the ones
	 * that follow the first one.
	 */
	npages = PAGE_ALIGN(dbuf->size) >> PAGE_SHIFT;

	pages = kmalloc_array(npages, sizeof(*pages), GFP_KERNEL);
	if (!pages)
		return ERR_PTR(-ENOMEM);

	page = virt_to_page(dbuf->vaddr);
	for (i = 0; i < npages; i++)
		pages[i] = page + i;

	sgt = kmalloc(sizeof(*sgt), GFP_KERNEL);
	if (!sgt) {
		kfree(pages);
		return ERR_PTR(-ENOMEM);
	}

	ret = sg_alloc_table_from_pages(sgt, pages, npages, 0, dbuf->size,
					GFP_KERNEL);
	kfree(pages);
	if (ret) {
		kfree(sgt);
		return ERR_PTR(ret);
	}

	/*
	 * The device has no IOMMU behind it, so the address of the pages
	 * is the address that the devices of the bus use.
	 */
	attach->sgt = sgt;

	return sgt;
}

static void ti_davinci_hd_dmabuf_unmap_dma_buf(struct dma_buf_attachment *attach,
					       struct sg_table *sgt,
						enum dma_data_direction dir)
{
	sg_free_table(sgt);
	kfree(sgt);
}

static int ti_davinci_hd_dmabuf_mmap(struct dma_buf *buf,
				     struct vm_area_struct *vma)
{
	struct ti_davinci_hd_dmabuf *dbuf = buf->priv;

	return dma_mmap_coherent(dbuf->dev, vma, dbuf->vaddr, dbuf->dma_addr,
				 dbuf->size);
}

static void ti_davinci_hd_dmabuf_release(struct dma_buf *buf)
{
	struct ti_davinci_hd_dmabuf *dbuf = buf->priv;

	/*
	 * The memory of the buffer belongs to the device: it is released
	 * when the device goes away (and the module cannot go away while
	 * this dma-buf is open: the export takes a reference of the
	 * module).
	 */
	kfree(dbuf);
}

static const struct dma_buf_ops ti_davinci_hd_dmabuf_ops = {
	.attach		= ti_davinci_hd_dmabuf_attach,
	.detach		= ti_davinci_hd_dmabuf_detach,
	.map_dma_buf	= ti_davinci_hd_dmabuf_map_dma_buf,
	.unmap_dma_buf	= ti_davinci_hd_dmabuf_unmap_dma_buf,
	.mmap		= ti_davinci_hd_dmabuf_mmap,
	.release	= ti_davinci_hd_dmabuf_release,
};

/*
 * Export the buffer of scanout as a dma-buf and fill the arguments of the
 * ioctl with the addresses that the other drivers of the video path need.
 */
static int ti_davinci_hd_scanout_export(struct vpe_dev *dev,
					struct ti_davinci_hd_scanout *out)
{
	struct ti_davinci_hd_buffer *scanout = &dev->scanout;
	struct ti_davinci_hd_dmabuf *dbuf;
	DEFINE_DMA_BUF_EXPORT_INFO(exp_info);
	struct dma_buf *dmabuf;
	int fd;
	int ret;

	/*
	 * El lock del buffer lo tiene el llamante
	 * (ti_davinci_hd_ioctl_get_scanout()).
	 *
	 * El buffer de scanout es uno importado (el framebuffer del DRM):
	 * lo que se devuelve es su fd, para que el usuario lo pueda
	 * importar en el otro device.
	 */
	if (scanout->external && scanout->dmabuf) {
		fd = dma_buf_fd(scanout->dmabuf, O_CLOEXEC);
		if (fd < 0)
			return fd;
		goto fill;
	}

	if (!scanout->vaddr) {
		size_t size = scanout->default_size ?
			scanout->default_size : TI_DAVINCI_HD_SCANOUT_DEFAULT;

		ret = ti_davinci_hd_scanout_alloc(dev, size);
		if (ret)
			return ret;
	}

	if (scanout->dmabuf) {
		/* it is already exported: give a new file to the same buffer */
		fd = dma_buf_fd(scanout->dmabuf, O_CLOEXEC);
		if (fd < 0)
			return fd;
	} else {
		dbuf = kzalloc(sizeof(*dbuf), GFP_KERNEL);
		if (!dbuf)
			return -ENOMEM;

		dbuf->dev = scanout->dev;
		dbuf->vaddr = scanout->vaddr;
		dbuf->dma_addr = scanout->dma_addr;
		dbuf->size = scanout->size;
		mutex_init(&dbuf->lock);
		INIT_LIST_HEAD(&dbuf->attachments);

		exp_info.ops = &ti_davinci_hd_dmabuf_ops;
		exp_info.size = scanout->size;
		exp_info.flags = O_RDWR;
		exp_info.priv = dbuf;

		dmabuf = dma_buf_export(&exp_info);
		if (IS_ERR(dmabuf)) {
			kfree(dbuf);
			return PTR_ERR(dmabuf);
		}

		fd = dma_buf_fd(dmabuf, O_CLOEXEC);
		if (fd < 0) {
			dma_buf_put(dmabuf);
			return fd;
		}

		scanout->dmabuf = dmabuf;
	}

fill:
	out->fd = fd;
	out->flags = HDX_EP_C_CMA;
	out->buf.type = HDX_EP_HOST_RAM;
	out->buf.instance = dev->instance;
	out->buf.addr = scanout->dma_addr;
	out->buf.size = scanout->size;
	out->buf.offset = 0;
	out->buf.length = scanout->size;
	out->buf.caps = HDX_EP_C_DMA_SRC | HDX_EP_C_MMAP | HDX_EP_C_CMA |
			HDX_EP_C_DMABUF;
	out->buf.flags = 0;
	out->buf.dma_addr = scanout->dma_addr;
	out->width = scanout->width;
	out->height = scanout->height;
	out->format = scanout->format;

	return 0;
}

/* ------------------------------------------------------------------------ */
/* The common interface of the media devices of the HDX                       */
/* ------------------------------------------------------------------------ */

/*
 * The engine of the DaVinci-HD is the VPDMA, and the VPDMA only addresses
 * the SDRAM of the DSP: the BAR4.  It cannot read the DDR of the SoC and
 * it cannot write in the memory of the video of the FPGA (the BAR2 of the
 * control FPGA, 0x70000000).
 *
 * That is why the route of a frame that comes from a DaVinci is:
 *
 *   VPDMA --> BAR4 (the SDRAM of the DSP)
 *              |
 *              v  the eLo DMA engine of the SoC (the bus master of the
 *                 root complex, which sees every device of the bus)
 *   BAR2 of the FPGA (0x70000000) = the video memory
 *              |
 *              v  9450 -> Gipper -> Drake -> AD9388 -> DVI
 *
 * The eLo DMA is programmed by the CPU but the bytes do not pass through
 * it, so the path is still "without CPU"; the engine, though, is the one of
 * the SoC and not the one of the DaVinci.  That is why this driver answers
 * -EOPNOTSUPP when it is asked to move bytes to a place that its own
 * engine cannot reach: it is the honest answer, and it is what lets the
 * router of the media engine pick the eLo DMA instead of copying with the
 * CPU behind its back.
 */

/**
 * ti_davinci_hd_get_ep - the endpoints of the device
 * @dev: the device
 * @ep: the endpoint to fill (the caller says which one it wants in the
 *      field "type")
 *
 * The device has two endpoints: the SDRAM of the DSP (the BAR4, 256 MiB)
 * and the register windows (the BAR0 to the BAR3).
 */
static int ti_davinci_hd_get_ep(struct vpe_dev *dev, struct hdx_endpoint *ep)
{
	switch (ep->type) {
	case HDX_EP_DAVINCI_SDRAM:
		ep->instance = dev->instance;
		ep->addr = pci_resource_start(dev->pci_dev, 4);
		ep->size = pci_resource_len(dev->pci_dev, 4);
		ep->offset = 0;
		ep->length = ep->size;
		/*
		 * The VPDMA writes in it and the eLo DMA of the SoC reads
		 * from it: that is the route of the frame hacia la FPGA.
		 */
		ep->caps = HDX_EP_C_DMA_SRC | HDX_EP_C_DMA_DST |
			   HDX_EP_C_MMAP | HDX_EP_C_PEER;
		ep->flags = 0;
		ep->dma_addr = ep->addr;
		return 0;

	case HDX_EP_DAVINCI_REGS:
		ep->instance = dev->instance;
		ep->addr = pci_resource_start(dev->pci_dev, 0);
		ep->size = pci_resource_len(dev->pci_dev, 0) +
			   pci_resource_len(dev->pci_dev, 1) +
			   pci_resource_len(dev->pci_dev, 2) +
			   pci_resource_len(dev->pci_dev, 3);
		ep->offset = 0;
		ep->length = ep->size;
		/*
		 * The registers are not memory: no engine moves bytes
		 * there, only the host reads and writes them.
		 */
		ep->caps = HDX_EP_C_MMAP;
		ep->flags = 0;
		ep->dma_addr = ep->addr;
		return 0;
	}

	return -EINVAL;
}

/*
 * A copy inside the SDRAM of the DSP, done by the VPDMA: an inbound
 * descriptor that reads the source and an outbound one that writes the
 * destination, with the control descriptor that makes the second wait for
 * the first.
 *
 * The addresses are the offsets in the SDRAM of the DSP (the BAR4 is the
 * window of that memory in the space of the bus).
 */
static int ti_davinci_hd_vpdma_copy(struct vpe_dev *dev, u32 src, u32 dst,
				    u32 len)
{
	const struct vpdma_data_format *fmt =
		&vpdma_raw_fmts[VPDMA_DATA_FMT_RAW8];
	struct vpdma_desc_list list;
	struct v4l2_rect rect = {
		.left = 0,
		.top = 0,
		.width = 0,
		.height = 0,
	};
	unsigned int timeout = 1000;
	int ret;

	/*
	 * The width of a line of the descriptor is 16 bits, so the copy
	 * goes in lines of 4096 bytes (the stride is the width: the copy
	 * is contiguous).
	 */
	rect.width = min_t(u32, len, 4096);
	rect.height = DIV_ROUND_UP(len, rect.width);

	ret = vpdma_create_desc_list(&list, VPE_DESC_LIST_SIZE,
				     VPDMA_LIST_TYPE_NORMAL);
	if (ret)
		return ret;

	vpdma_reset_desc_list(&list);

	vpdma_add_in_dtd(&list, rect.width, rect.width, &rect, fmt, src,
			 VPE_CHAN_LUMA1_IN, 0, 0, rect.width, rect.height, 0, 0);
	vpdma_add_sync_on_channel_ctd(&list, VPE_CHAN_LUMA1_IN);
	vpdma_add_out_dtd(&list, rect.width, rect.width, &rect, fmt, dst,
			  MAX_OUT_WIDTH_REG1, MAX_OUT_HEIGHT_REG1,
			  VPE_CHAN_LUMA_OUT, 0);

	ret = vpdma_map_desc_buf(dev->vpdma, &list.buf);
	if (ret)
		goto out_free;

	vpdma_submit_descs(dev->vpdma, &list, 2);

	while (vpdma_list_busy(dev->vpdma, 2) && timeout--)
		usleep_range(1000, 2000);

	if (!timeout) {
		ret = -ETIMEDOUT;
		goto out_unmap;
	}

	ret = 0;

out_unmap:
	vpdma_unmap_desc_buf(dev->vpdma, &list.buf);
out_free:
	vpdma_free_desc_list(&list);

	return ret;
}

/**
 * ti_davinci_hd_xfer - move bytes with the engine of the device
 * @dev: the device
 * @xfer: the transfer
 *
 * The VPDMA only addresses the SDRAM of the DSP: a transfer whose
 * destination is not there cannot be done by this engine, and the answer
 * is -EOPNOTSUPP (never a copy with the CPU).
 */
static int ti_davinci_hd_xfer(struct vpe_dev *dev, struct hdx_xfer *xfer)
{
	u64 sdram = pci_resource_start(dev->pci_dev, 4);
	u64 sdram_size = pci_resource_len(dev->pci_dev, 4);
	u32 src, dst;
	int ret;

	if (!xfer->length)
		return -EINVAL;

	/* the source has to be the SDRAM of the DSP */
	if (xfer->src.type != HDX_EP_DAVINCI_SDRAM)
		return -EOPNOTSUPP;

	/*
	 * The target has to be the SDRAM of the DSP too: the VPDMA does
	 * not reach the DDR of the SoC nor the memory of the video of the
	 * FPGA.
	 */
	if (xfer->dst.type != HDX_EP_DAVINCI_SDRAM)
		return -EOPNOTSUPP;

	if (xfer->src.addr < sdram || xfer->src.addr >= sdram + sdram_size)
		return -EINVAL;
	if (xfer->dst.addr < sdram || xfer->dst.addr >= sdram + sdram_size)
		return -EINVAL;

	src = xfer->src.addr - sdram;
	dst = xfer->dst.addr - sdram;

	if (src + xfer->length > sdram_size || dst + xfer->length > sdram_size)
		return -EINVAL;

	ret = ti_davinci_hd_vpdma_copy(dev, src, dst, xfer->length);
	if (ret)
		return ret;

	xfer->bytes = xfer->length;
	xfer->engine = HDX_ENGINE_DAVINCI;
	xfer->status = 0;

	atomic64_add(xfer->length, &dev->bytes_dma);
	atomic64_inc(&dev->xfer_count);

	return 0;
}

/*
 * The state of the device, in the vocabulary of the common interface.
 */
static void ti_davinci_hd_dev_info(struct vpe_dev *dev,
				   struct hdx_dev_info *info)
{
	memset(info, 0, sizeof(*info));

	info->vendor = PCI_VENDOR_ID_TI;
	info->device = 0xb002;
	info->instance = dev->instance;
	info->irq = dev->irq;
	info->node = dev->instance;
	/*
	 * La mascara de los motores: el bit N-1 es el motor N (el bit 2
	 * es el DaVinci, ver include/uapi/linux/hdx_media.h).
	 */
	info->engines = HDX_ENGINE_MASK(HDX_ENGINE_DAVINCI);
	info->endpoints = 2;
	info->xfer_bytes = atomic64_read(&dev->bytes_dma);
	info->xfer_count = atomic64_read(&dev->xfer_count);
	info->cpu_bytes = atomic64_read(&dev->bytes_cpu);
}

/* ------------------------------------------------------------------------ */
/* The character device                                                       */
/* ------------------------------------------------------------------------ */

/*
 * The state of the engine.
 *
 * The counters and the identity of the device come from the common
 * interface (hdx_media.h), so there is only one source of truth: this
 * ioctl only adds the DETAIL of the VPDMA (the chip ids, the BARs, the
 * geometry of the last frame), que la interfaz comun no tiene (because
 * it is the same for every device).
 */
static int ti_davinci_hd_ioctl_info(struct vpe_dev *dev,
				    struct ti_davinci_hd_info *args)
{
	struct hdx_dev_info common;
	int i;

	ti_davinci_hd_dev_info(dev, &common);

	args->instance = common.instance;
	args->irq = common.irq;
	args->vpe_pid = ioread32(dev->base + VPE_PID);
	args->vpdma_pid = ioread32(dev->vpdma_base + VPDMA_PID);
	args->swap = dev->swap;
	args->lists = TI_DAVINCI_HD_VPDMA_LISTS;
	args->channels = TI_DAVINCI_HD_VPDMA_CHANNELS;
	args->width = dev->scanout.width;
	args->height = dev->scanout.height;
	args->format = dev->scanout.format;
	/*
	 * Los contadores son los de la interfaz comun: los bytes son los
	 * que han movido el motor (xfer_bytes) y los que ha copiado la
	 * CPU (cpu_bytes).  El numero de frames es el de los frames
	 * decodificados, que no es lo mismo que el de las transferencias.
	 */
	args->frames = atomic64_read(&dev->frames);
	args->bytes_dma = common.xfer_bytes;
	args->bytes_cpu = common.cpu_bytes;
	args->errors = atomic_read(&dev->errors);

	for (i = 0; i < TI_DAVINCI_HD_NUM_BARS; i++) {
		args->bar[i] = pci_resource_start(dev->pci_dev, i);
		args->bar_size[i] = pci_resource_len(dev->pci_dev, i);
	}

	return 0;
}

/*
 * The buffer of scanout: its dma-buf and its addresses.
 */
static int ti_davinci_hd_ioctl_get_scanout(struct vpe_dev *dev,
					   struct ti_davinci_hd_scanout *out)
{
	int ret;

	mutex_lock(&dev->scanout.lock);
	ret = ti_davinci_hd_scanout_export(dev, out);
	mutex_unlock(&dev->scanout.lock);

	return ret;
}

/*
 * Where the decoded frames have to be delivered.
 *
 * The user space asks the codec to write the frames in the buffer of the
 * DRM of the board (it knows its address: it is the one that
 * DRM_IOCTL_HDX_SCANOUT_EXPORT publishes), so that the frames reach the
 * surface of the FPGA without a copy in between.
 */
static int ti_davinci_hd_ioctl_set_scanout(struct vpe_dev *dev,
					   struct ti_davinci_hd_scanout *out)
{
	struct ti_davinci_hd_buffer *scanout = &dev->scanout;

	/*
	 * The user passes the fd of a dma-buf (el framebuffer del DRM, que
	 * el usuario ha exportado con la API estandar de PRIME): el driver
	 * lo importa y publica los frames decodificados en el.
	 */
	if (out->fd)
		return ti_davinci_hd_scanout_import(dev, (int)out->fd);

	mutex_lock(&scanout->lock);

	if (out->buf.dma_addr) {
		/*
		 * The buffer belongs to somebody else (the DRM of the
		 * board): the driver only writes in it.
		 */
		scanout->dma_addr = out->buf.dma_addr;
		scanout->size = out->buf.length;
		scanout->external = true;
	} else {
		/* back to the buffer that the driver owns */
		ti_davinci_hd_scanout_unimport(scanout);
		scanout->external = false;
	}

	mutex_unlock(&scanout->lock);

	return 0;
}

static long ti_davinci_hd_ioctl(struct file *file, unsigned int cmd,
				unsigned long arg)
{
	struct vpe_dev *dev = file->private_data;
	void __user *argp = (void __user *)arg;
	int ret;

	switch (cmd) {
	case HDX_MEDIA_IOC_GET_INFO:
	{
		struct hdx_dev_info info;

		ti_davinci_hd_dev_info(dev, &info);
		if (copy_to_user(argp, &info, sizeof(info)))
			return -EFAULT;
		return 0;
	}
	case HDX_MEDIA_IOC_NUM_EP:
	{
		__u32 num = 2;

		if (copy_to_user(argp, &num, sizeof(num)))
			return -EFAULT;
		return 0;
	}
	case HDX_MEDIA_IOC_GET_EP:
	{
		struct hdx_endpoint ep;

		if (copy_from_user(&ep, argp, sizeof(ep)))
			return -EFAULT;
		if (ep.type != HDX_EP_DAVINCI_SDRAM &&
		    ep.type != HDX_EP_DAVINCI_REGS)
			return -EOPNOTSUPP;
		ret = ti_davinci_hd_get_ep(dev, &ep);
		if (ret)
			return ret;
		if (copy_to_user(argp, &ep, sizeof(ep)))
			return -EFAULT;
		return 0;
	}
	case HDX_MEDIA_IOC_XFER:
	{
		struct hdx_xfer xfer;

		if (copy_from_user(&xfer, argp, sizeof(xfer)))
			return -EFAULT;
		ret = ti_davinci_hd_xfer(dev, &xfer);
		xfer.status = ret;
		if (copy_to_user(argp, &xfer, sizeof(xfer)))
			return -EFAULT;
		return ret;
	}
	case HDX_MEDIA_IOC_STATS:
	{
		struct hdx_dev_info info;

		ti_davinci_hd_dev_info(dev, &info);
		if (copy_to_user(argp, &info, sizeof(info)))
			return -EFAULT;
		return 0;
	}
	case TI_DAVINCI_HD_IOC_GET_INFO:
	{
		struct ti_davinci_hd_info info;

		memset(&info, 0, sizeof(info));
		ret = ti_davinci_hd_ioctl_info(dev, &info);
		if (!ret && copy_to_user(argp, &info, sizeof(info)))
			ret = -EFAULT;
		break;
	}
	case TI_DAVINCI_HD_IOC_GET_SCANOUT:
	{
		struct ti_davinci_hd_scanout scanout;

		memset(&scanout, 0, sizeof(scanout));
		if (copy_from_user(&scanout, argp, sizeof(scanout)))
			return -EFAULT;

		ret = ti_davinci_hd_ioctl_get_scanout(dev, &scanout);
		if (!ret && copy_to_user(argp, &scanout, sizeof(scanout)))
			ret = -EFAULT;
		break;
	}
	case TI_DAVINCI_HD_IOC_SET_SCANOUT:
	{
		struct ti_davinci_hd_scanout scanout;

		if (copy_from_user(&scanout, argp, sizeof(scanout)))
			return -EFAULT;

		ret = ti_davinci_hd_ioctl_set_scanout(dev, &scanout);
		break;
	}
	default:
		ret = -ENOTTY;
	}

	return ret;
}

/*
 * The buffer of scanout, mapped for the user space.
 */
static int ti_davinci_hd_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct vpe_dev *dev = file->private_data;
	struct ti_davinci_hd_buffer *scanout = &dev->scanout;
	unsigned long size;
	int ret;

	if (vma->vm_pgoff)
		return -EINVAL;

	mutex_lock(&scanout->lock);

	/*
	 * El buffer de scanout puede ser uno importado (el framebuffer del
	 * DRM): ese no lo mapea el driver, lo mapea quien lo exporto.
	 */
	if (scanout->external || !scanout->vaddr) {
		mutex_unlock(&scanout->lock);
		return -ENXIO;
	}

	size = vma->vm_end - vma->vm_start;
	if (size > scanout->size) {
		mutex_unlock(&scanout->lock);
		return -EINVAL;
	}

	ret = dma_mmap_coherent(scanout->dev, vma, scanout->vaddr,
				scanout->dma_addr, size);

	mutex_unlock(&scanout->lock);

	return ret;
}

/*
 * The reader waits for the next frame that lands in the buffer of scanout.
 */
static __poll_t ti_davinci_hd_poll(struct file *file,
				   struct poll_table_struct *wait)
{
	struct vpe_dev *dev = file->private_data;
	__poll_t mask = 0;

	mutex_lock(&dev->scanout.lock);
	if (dev->scanout.seq)
		mask |= EPOLLIN | EPOLLRDNORM;
	mutex_unlock(&dev->scanout.lock);

	poll_wait(file, &dev->scanout.wait, wait);

	return mask;
}

static int ti_davinci_hd_open(struct inode *inode, struct file *file)
{
	struct vpe_dev *dev = container_of(inode->i_cdev, struct vpe_dev, cdev);

	file->private_data = dev;

	return nonseekable_open(inode, file);
}

static int ti_davinci_hd_release(struct inode *inode, struct file *file)
{
	return 0;
}

static const struct file_operations ti_davinci_hd_fops = {
	.owner		= THIS_MODULE,
	.open		= ti_davinci_hd_open,
	.release	= ti_davinci_hd_release,
	.unlocked_ioctl	= ti_davinci_hd_ioctl,
	.compat_ioctl	= compat_ptr_ioctl,
	.mmap		= ti_davinci_hd_mmap,
	.poll		= ti_davinci_hd_poll,
	.llseek		= noop_llseek,
};

/* ------------------------------------------------------------------------ */
/* The attributes of sysfs                                                    */
/* ------------------------------------------------------------------------ */

/*
 * The state of the VPDMA: the lists that are busy, the interrupt status
 * and the doorbell of the engine.
 */
static ssize_t vpdma_state_show(struct device *dev,
				struct device_attribute *attr, char *buf)
{
	struct vpe_dev *vpe = dev_get_drvdata(dev);
	u32 attr_reg, sync, stat, mask;

	attr_reg = ioread32(vpe->vpdma_base + VPDMA_LIST_ATTR);
	sync = ioread32(vpe->vpdma_base + VPDMA_LIST_STAT_SYNC);
	stat = ioread32(vpe->vpdma_base + VPDMA_INT_LIST0_STAT);
	mask = ioread32(vpe->vpdma_base + VPDMA_INT_LIST0_MASK);

	return sysfs_emit(buf,
			  "list_attr=0x%08x list_stat_sync=0x%08x int_stat=0x%08x int_mask=0x%08x ready=%u\n",
			  attr_reg, sync, stat, mask,
			  !!(attr_reg & (1 << 19)));
}
static DEVICE_ATTR_RO(vpdma_state);

/*
 * The channels of the VPDMA that have an event pending.
 */
static ssize_t vpdma_channels_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct vpe_dev *vpe = dev_get_drvdata(dev);
	u32 chan[4];
	int i;

	for (i = 0; i < 4; i++)
		chan[i] = ioread32(vpe->vpdma_base + VPDMA_INT_CHAN_STAT(i));

	return sysfs_emit(buf,
			  "channels=%u pending=0x%08x 0x%08x 0x%08x 0x%08x lists=%u\n",
			  TI_DAVINCI_HD_VPDMA_CHANNELS, chan[0], chan[1],
			  chan[2], chan[3], TI_DAVINCI_HD_VPDMA_LISTS);
}
static DEVICE_ATTR_RO(vpdma_channels);

/* The geometry of the last frame that the engine decoded. */
static ssize_t geometry_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct vpe_dev *vpe = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%ux%u format=0x%08x frames=%llu\n",
			  vpe->scanout.width, vpe->scanout.height,
			  vpe->scanout.format,
			  (unsigned long long)atomic64_read(&vpe->frames));
}
static DEVICE_ATTR_RO(geometry);

/* The address of the buffer of scanout: the one of the DDR of the SoC... */
static ssize_t scanout_dma_addr_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct vpe_dev *vpe = dev_get_drvdata(dev);

	return sysfs_emit(buf, "0x%llx\n",
			  (unsigned long long)vpe->scanout.dma_addr);
}
static DEVICE_ATTR_RO(scanout_dma_addr);

/* ...and the one that the devices of the bus PCI see. */
static ssize_t scanout_pci_addr_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct vpe_dev *vpe = dev_get_drvdata(dev);

	return sysfs_emit(buf, "0x%llx\n",
			  (unsigned long long)(vpe->scanout.dma_addr +
					       TI_DAVINCI_HD_PCI_DDR_OFFSET));
}
static DEVICE_ATTR_RO(scanout_pci_addr);

static ssize_t scanout_size_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct vpe_dev *vpe = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%zu\n", vpe->scanout.size);
}
static DEVICE_ATTR_RO(scanout_size);

/* The traffic: the bytes that the DMA moved and the ones that the CPU did. */
static ssize_t traffic_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct vpe_dev *vpe = dev_get_drvdata(dev);

	return sysfs_emit(buf, "dma=%llu cpu=%llu frames=%llu errors=%d\n",
			  (unsigned long long)atomic64_read(&vpe->bytes_dma),
			  (unsigned long long)atomic64_read(&vpe->bytes_cpu),
			  (unsigned long long)atomic64_read(&vpe->frames),
			  atomic_read(&vpe->errors));
}
static DEVICE_ATTR_RO(traffic);

static ssize_t instance_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct vpe_dev *vpe = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%d\n", vpe->instance);
}
static DEVICE_ATTR_RO(instance);

/*
 * The group of the attributes: the array is of *pointers* to the
 * attributes (struct attribute_group.attrs is an array of pointers, not an
 * array of structures).
 */
static struct attribute *ti_davinci_hd_attrs[] = {
	&dev_attr_instance.attr,
	&dev_attr_vpdma_state.attr,
	&dev_attr_vpdma_channels.attr,
	&dev_attr_geometry.attr,
	&dev_attr_scanout_dma_addr.attr,
	&dev_attr_scanout_pci_addr.attr,
	&dev_attr_scanout_size.attr,
	&dev_attr_traffic.attr,
	NULL,
};

static const struct attribute_group ti_davinci_hd_attr_group = {
	.attrs = ti_davinci_hd_attrs,
};

static const struct attribute_group *ti_davinci_hd_attr_groups[] = {
	&ti_davinci_hd_attr_group,
	NULL
};

/* ------------------------------------------------------------------------ */
/* The driver of PCI                                                          */
/* ------------------------------------------------------------------------ */

/*
 * The end of the life of the device: the node of V4L2 goes first (it is
 * the one that can still be opened by the user space).
 */
static void ti_davinci_hd_v4l2_release(void *data)
{
	struct vpe_dev *dev = data;

	v4l2_device_unregister(&dev->v4l2_dev);
}

static void ti_davinci_hd_remove(struct pci_dev *pdev)
{
	struct vpe_dev *dev = pci_get_drvdata(pdev);

	/*
	 * The node of the character device goes first: while it is there,
	 * the user space can still open the device.
	 */
	if (dev->char_dev) {
		device_destroy(ti_davinci_hd_class, dev->devt);
		dev->char_dev = NULL;
	}

	cdev_del(&dev->cdev);

	/* the node of V4L2 and the engine */
	ti_davinci_hd_vpe_exit(dev);

	/* the buffer of scanout */
	if (dev->scanout.dmabuf) {
		if (dev->scanout.attach) {
			/* it was imported from outside: release the attachment */
			ti_davinci_hd_scanout_unimport(&dev->scanout);
		} else {
			dma_buf_put(dev->scanout.dmabuf);
			dev->scanout.dmabuf = NULL;
		}
	}

	ida_free(&ti_davinci_hd_ida, dev->instance);

	pci_set_drvdata(pdev, NULL);
}

/*
 * The properties of the device that the device tree can give: the size of
 * the buffer of scanout.
 *
 * The device is a PCI device, so it does not have a node of its own in the
 * device tree (the host of the PCI of the MPC83xx does not create one for
 * each device): the node with the compatible "ti,davinci-hd" describes the
 * three instances of the board.
 */
static void ti_davinci_hd_of_init(struct vpe_dev *dev)
{
	struct device_node *np;

	np = dev->pci_dev->dev.of_node;
	if (!np)
		np = of_find_compatible_node(NULL, NULL, "ti,davinci-hd");
	if (!np)
		return;

	of_property_read_u32(np, "ti,scanout-buffer-size",
			     &dev->scanout.default_size);

	of_node_put(np);
}

static int ti_davinci_hd_probe(struct pci_dev *pdev,
			       const struct pci_device_id *id)
{
	struct vpe_dev *dev;
	void __iomem *vpe_base;
	void __iomem *vpe1_base;
	void __iomem *host_base;
	void __iomem *vpdma_base;
	dev_t devt;
	int ret;

	/*
	 * The device is a bus master: it writes in the memory of the host
	 * and, through the bridge, in the memory of the other devices of
	 * the board.
	 */
	ret = pcim_enable_device(pdev);
	if (ret) {
		dev_err(&pdev->dev, "could not enable the device\n");
		return ret;
	}

	pci_set_master(pdev);

	ret = dma_coerce_mask_and_coherent(&pdev->dev, DMA_BIT_MASK(32));
	if (ret) {
		dev_err(&pdev->dev, "32-bit consistent DMA enable failed\n");
		return ret;
	}

	/*
	 * The register file of the VPE is the BAR0 and the BAR1: the
	 * firmware of the HDX maps both as one window of 64 KiB
	 * (re/out/ipc.c:168-169).  The driver does not depend on the two
	 * BARs being contiguous: it maps them separately and computes the
	 * offset of a register in function of the BAR it belongs to.
	 *
	 * The BAR4 (the SDRAM of the DSP) is not mapped: it is 256 MiB of
	 * memory that the driver only addresses with the copy engine of
	 * the device.
	 */
	vpe_base = pcim_iomap_region(pdev, 0, "vpe");
	if (IS_ERR(vpe_base))
		return PTR_ERR(vpe_base);

	vpe1_base = pcim_iomap_region(pdev, 1, "vpe1");
	if (IS_ERR(vpe1_base))
		return PTR_ERR(vpe1_base);

	host_base = pcim_iomap_region(pdev, 2, "host");
	if (IS_ERR(host_base))
		return PTR_ERR(host_base);

	vpdma_base = pcim_iomap_region(pdev, 3, "vpdma");
	if (IS_ERR(vpdma_base))
		return PTR_ERR(vpdma_base);

	dev = devm_kzalloc(&pdev->dev, sizeof(*dev), GFP_KERNEL);
	if (!dev)
		return -ENOMEM;

	dev->pci_dev = pdev;
	pci_set_drvdata(pdev, dev);

	spin_lock_init(&dev->lock);
	mutex_init(&dev->dev_mutex);
	atomic_set(&dev->num_instances, 0);
	atomic64_set(&dev->bytes_dma, 0);
	atomic64_set(&dev->bytes_cpu, 0);
	atomic64_set(&dev->frames, 0);
	atomic64_set(&dev->xfer_count, 0);
	atomic_set(&dev->errors, 0);
	mutex_init(&dev->scanout.lock);
	init_waitqueue_head(&dev->scanout.wait);
	dev->scanout.dev = &pdev->dev;

	dev->base = vpe_base;
	dev->vpe1 = vpe1_base;
	dev->host = host_base;
	dev->vpdma_base = vpdma_base;

	/*
	 * Detect the endianness of the bus with the chip ID (the
	 * DaVinci-HD is a big endian device, but the PCI bus of the
	 * emulator is little endian, so the values arrive byte swapped).
	 */
	dev->swap = ti_davinci_hd_pid_is_swapped(ioread32(dev->base + VPE_PID));

	dev->instance = ida_alloc(&ti_davinci_hd_ida, GFP_KERNEL);
	if (dev->instance < 0) {
		ret = dev->instance;
		goto err_put_drvdata;
	}

	ti_davinci_hd_of_init(dev);

	ret = v4l2_device_register(&pdev->dev, &dev->v4l2_dev);
	if (ret)
		goto err_free_ida;

	ret = devm_add_action_or_reset(&pdev->dev, ti_davinci_hd_v4l2_release,
				       dev);
	if (ret)
		goto err_free_ida;

	/*
	 * The character device: the cdev goes first and the node of the
	 * device after it, so that there is never a node without a cdev
	 * behind it.
	 */
	cdev_init(&dev->cdev, &ti_davinci_hd_fops);
	dev->cdev.owner = THIS_MODULE;

	devt = MKDEV(MAJOR(ti_davinci_hd_devt), dev->instance);
	dev->cdev.dev = devt;
	dev->devt = devt;

	ret = cdev_add(&dev->cdev, devt, 1);
	if (ret)
		goto err_free_ida;

	dev->char_dev = device_create_with_groups(ti_davinci_hd_class,
						  &pdev->dev, devt, dev,
						   ti_davinci_hd_attr_groups,
						   "davinci_hd%d",
						   dev->instance);
	if (IS_ERR(dev->char_dev)) {
		ret = PTR_ERR(dev->char_dev);
		dev->char_dev = NULL;
		goto err_del_cdev;
	}

	/* the VPE: the clocks, the scaler, the VPDMA and the node of V4L2 */
	ret = ti_davinci_hd_vpe_init(dev);
	if (ret)
		goto err_destroy_device;

	dev_info(&pdev->dev,
		 "the device %d is ready: /dev/davinci_hd%d, the registers arrive %s\n",
		 dev->instance, dev->instance,
		 dev->swap ? "byte swapped" : "in order");

	return 0;

err_destroy_device:
	device_destroy(ti_davinci_hd_class, dev->devt);
	dev->char_dev = NULL;
err_del_cdev:
	cdev_del(&dev->cdev);
err_free_ida:
	ida_free(&ti_davinci_hd_ida, dev->instance);
err_put_drvdata:
	pci_set_drvdata(pdev, NULL);

	return ret;
}

static void ti_davinci_hd_shutdown(struct pci_dev *pdev)
{
	struct vpe_dev *dev = pci_get_drvdata(pdev);

	if (dev)
		ti_davinci_hd_vpe_shutdown(dev);
}

static const struct pci_device_id ti_davinci_hd_ids[] = {
	{ PCI_DEVICE(PCI_VENDOR_ID_TI, 0xb002) },	/* DaVinci-HD */
	{ }
};
MODULE_DEVICE_TABLE(pci, ti_davinci_hd_ids);

static struct pci_driver ti_davinci_hd_pdrv = {
	.name		= TI_DAVINCI_HD_DRIVER_NAME,
	.probe		= ti_davinci_hd_probe,
	.remove		= ti_davinci_hd_remove,
	.shutdown	= ti_davinci_hd_shutdown,
	.id_table	= ti_davinci_hd_ids,
	.driver		= {
		.name	= TI_DAVINCI_HD_DRIVER_NAME,
	},
};

static int __init ti_davinci_hd_init(void)
{
	int ret;

	ret = alloc_chrdev_region(&ti_davinci_hd_devt, 0,
				  TI_DAVINCI_HD_MAX_DEVICES,
				  TI_DAVINCI_HD_DEVICE_NAME);
	if (ret)
		return ret;

	ti_davinci_hd_class = class_create(TI_DAVINCI_HD_CLASS_NAME);
	if (IS_ERR(ti_davinci_hd_class)) {
		ret = PTR_ERR(ti_davinci_hd_class);
		goto err_free_chrdev;
	}

	ret = pci_register_driver(&ti_davinci_hd_pdrv);
	if (ret) {
		class_destroy(ti_davinci_hd_class);
		goto err_free_chrdev;
	}

	return 0;

err_free_chrdev:
	unregister_chrdev_region(ti_davinci_hd_devt, TI_DAVINCI_HD_MAX_DEVICES);

	return ret;
}

static void __exit ti_davinci_hd_exit(void)
{
	pci_unregister_driver(&ti_davinci_hd_pdrv);
	class_destroy(ti_davinci_hd_class);
	unregister_chrdev_region(ti_davinci_hd_devt, TI_DAVINCI_HD_MAX_DEVICES);
	ida_destroy(&ti_davinci_hd_ida);
}

module_init(ti_davinci_hd_init);
module_exit(ti_davinci_hd_exit);

/* the dma-buf of the buffer of scanout (the export of the DMA_BUF) */
MODULE_IMPORT_NS(DMA_BUF);

MODULE_DESCRIPTION("TI DaVinci-HD video accelerator of the Polycom HDX");
MODULE_AUTHOR("Jorge Casanova <jorge.casanova@polycom.com>");
MODULE_LICENSE("GPL");
