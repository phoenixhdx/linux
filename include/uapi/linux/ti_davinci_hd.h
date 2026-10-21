/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * The ABI of the TI DaVinci-HD video accelerator of the Polycom HDX
 * (PCI ID 104c:b002), the driver of which is
 * linux/drivers/media/platform/ti/ti_davinci_hd/.
 *
 * The driver publishes two things:
 *
 *  - the state of the engine (the registers of the VPDMA, the geometry of
 *    the last frame, the counters of the traffic), with
 *    TI_DAVINCI_HD_IOC_GET_INFO;
 *
 *  - the buffer of scanout, that is, the memory of the DDR of the SoC where
 *    the decoded frames land, with TI_DAVINCI_HD_IOC_GET_SCANOUT and
 *    TI_DAVINCI_HD_IOC_SET_SCANOUT.
 *
 * The buffer of scanout uses the *same* structure as the one of the DRM of
 * the board (the "ofdrm" of drivers/gpu/drm/tiny): struct hdx_dma_buffer
 * (include/uapi/linux/hdx_scanout.h).  That is the contract between the
 * three drivers of the video path of the HDX:
 *
 *   the codec (this driver)	publishes the buffer
 *   the DRM (ofdrm)		owns the surface that the FPGA scans out
 *   the bridge (ti_6515_bridge)	programs the window of translation
 *
 * The user space of the bridge (or of the DRM) asks the codec for the
 * buffer, gets its dma-buf and its addresses, and programs the window of
 * the bridge with them.  No pixel passes through the CPU.
 *
 * The rules of the uapi of Linux:
 *
 *  - only types of fixed width (__u8, __u32, __u64) and never a pointer;
 *  - never a bare "int" and never a "long";
 *  - the structures only grow.
 */

#ifndef _UAPI_LINUX_TI_DAVINCI_HD_H
#define _UAPI_LINUX_TI_DAVINCI_HD_H

#include <linux/types.h>

#ifdef __KERNEL__
#include <linux/ioctl.h>
#else
#include <sys/ioctl.h>
#endif

#include <linux/hdx_media.h>

/* The magic of the ioctls of this driver. */
#define TI_DAVINCI_HD_IOC_MAGIC	'D'

/* The number of windows (BARs) of the device. */
#define TI_DAVINCI_HD_NUM_BARS	5

/**
 * struct ti_davinci_hd_info - the state of the engine
 * @instance:		the instance of the device (0, 1 or 2)
 * @irq:			the vector of the interrupt (the one of the IPIC)
 * @vpe_pid:		the chip ID of the VPE
 * @vpdma_pid:		the chip ID of the VPDMA
 * @swap:		1 = the bus delivers the registers byte swapped
 * @bar:		the physical base of each one of the BARs
 * @bar_size:		the size of each one of the BARs
 * @lists:		the number of lists of the VPDMA
 * @channels:		the number of channels of the VPDMA
 * @width:		the width of the last decoded frame
 * @height:		the height of the last decoded frame
 * @format:		the fourcc of the last decoded frame
 * @frames:		the frames that the engine has decoded
 * @bytes_dma:		the bytes that the copy engine of the device has moved
 * @bytes_cpu:		the bytes that the CPU has copied (always zero: the
 *			pixels never go through the CPU)
 * @errors:		the errors of the engine
 * @reserved:		always zero
 */
struct ti_davinci_hd_info {
	__u32	instance;
	__u32	irq;
	__u32	vpe_pid;
	__u32	vpdma_pid;
	__u32	swap;
	__u64	bar[TI_DAVINCI_HD_NUM_BARS];
	__u32	bar_size[TI_DAVINCI_HD_NUM_BARS];
	__u32	lists;
	__u32	channels;
	__u32	width;
	__u32	height;
	__u32	format;
	__u64	frames;
	__u64	bytes_dma;
	__u64	bytes_cpu;
	__u32	errors;
	__u32	reserved[3];
};

/**
 * struct ti_davinci_hd_scanout - the buffer of scanout of the codec
 * @fd:		salida: el dma-buf que exporta el buffer (lo cierra quien
 *		lo recibe)
 * @flags:	las capacidades del buffer (las de HDX_EP_C_*)
 * @buf:	la descripción del buffer (un struct hdx_endpoint de tipo
 *		HDX_EP_HOST_RAM, con su dirección en la DDR y la que usa el
 *		motor de DMA)
 * @fpga_addr:	la ventana de la FPGA donde el motor puede escribir el
 *		frame (0 si el motor no lo sabe)
 * @fpga_size:	el tamaño de esa ventana
 * @width:	el ancho de los frames que caen en el buffer
 * @height:	el alto de los frames que caen en el buffer
 * @format:	el fourcc de los frames que caen en el buffer
 * @pad:	relleno
 */
struct ti_davinci_hd_scanout {
	__u32	fd;
	__u32	flags;
	struct hdx_endpoint buf;
	__u64	fpga_addr;
	__u64	fpga_size;
	__u32	width;
	__u32	height;
	__u32	format;
	__u32	pad;
};

#define TI_DAVINCI_HD_IOC_GET_INFO	\
	_IOR(TI_DAVINCI_HD_IOC_MAGIC, 1, struct ti_davinci_hd_info)
#define TI_DAVINCI_HD_IOC_GET_SCANOUT	\
	_IOWR(TI_DAVINCI_HD_IOC_MAGIC, 2, struct ti_davinci_hd_scanout)
#define TI_DAVINCI_HD_IOC_SET_SCANOUT	\
	_IOW(TI_DAVINCI_HD_IOC_MAGIC, 3, struct ti_davinci_hd_scanout)

#endif /* _UAPI_LINUX_TI_DAVINCI_HD_H */
