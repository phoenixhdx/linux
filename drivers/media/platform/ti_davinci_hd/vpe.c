// SPDX-License-Identifier: GPL-2.0-only
/*
 * TI VPE mem2mem driver for the Polycom HDX DaVinci-HD video accelerator.
 *
 * Port of the mainline TI DaVinci VPE driver
 * (linux/drivers/media/platform/ti/vpe/vpe.c) to the PCI based DaVinci-HD
 * of the Polycom HDX 7000 (PCI ID 104c:b002).
 *
 * Copyright (c) 2013 Texas Instruments Inc.
 * David Griego, <dagriego@biglakesoftware.com>
 * Dale Farnsworth, <dale@farnsworth.org>
 * Archit Taneja, <archit@ti.com>
 *
 * Copyright (c) 2009-2010 Samsung Electronics Co., Ltd.
 * Pawel Osciak, <pawel@osciak.com>
 * Marek Szyprowski, <m.szyprowski@samsung.com>
 *
 * Based on the virtual v4l2-mem2mem example device
 *
 * ---------------------------------------------------------------------------
 * What changes with respect to the upstream TI VPE:
 *
 *  - The device is a PCI device (104c:b002) and not a platform device.  The
 *    five windows of the DaVinci-HD are:
 *
 *      BAR0 + BAR1  64 KiB  the register file of the VPE (the firmware maps
 *                           both BARs as one window, re/out/ipc.c:168-169)
 *      BAR2          4 MiB  the host interface window: the doorbells and the
 *                           "trap word" copy path to the SDRAM of the DSP
 *      BAR3        128 KiB  the register block of the VPDMA
 *      BAR4        256 MiB  the SDRAM of the DSP
 *
 *  - The VPDMA of the DaVinci-HD only addresses the SDRAM of the DSP (BAR4),
 *    not the DDR of the SoC.  A frame therefore has to be copied to the SDRAM
 *    of the DSP before the engine can work on it, and the result has to be
 *    copied back.  That is what the "trap word" path of the host interface
 *    window is for (the same mechanism the firmware of the HDX uses, see
 *    re/out/ipc.c:remote_buffer_write()).
 *
 *  - The m2m is a *stateless* codec: the source queue carries a compressed
 *    frame (H.264 or HEVC) and the capture queue carries the decoded frame
 *    (YUV 4:2:0).  The scaler (SC) and the colour space converter (CSC) are
 *    still programmed, exactly as upstream does, but through the address data
 *    block (ADB) of the VPE: on this hardware they are driven by the DSP
 *    firmware, not by the host.
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ioctl.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/pm_runtime.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/videodev2.h>
#include <linux/log2.h>
#include <linux/sizes.h>

#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-dma-contig.h>

#include "vpdma.h"
#include "vpdma_priv.h"
#include "vpe_regs.h"
#include "sc.h"
#include "csc.h"
#include "ti_davinci_hd.h"
#include "../hdx/hdx-vcap.h"

/*
 * The name of the driver of the node of V4L2.
 *
 * It is NOT the name of the module (ti_davinci_hd.ko): it is the string
 * that the user space sees in VIDIOC_QUERYCAP, and the tools that ya
 * exist (tools/api/src/hw_sys.c, moonlight) lo buscan por ese nombre.  El
 * contrato de compatibilidad (docs/hdx-fisico/diseno-drivers/19-compatibilidad-
 * drm-v4l2.md §3) lo fija: se queda "hdxvpe".
 */
#define VPE_MODULE_NAME "hdxvpe"

/*
 * The host interface window (BAR2) of the DaVinci-HD.  The first two
 * registers are the ones the firmware of the HDX uses
 * (re/ipc.dis, set_remote_interrupt @0x1170 and sdram_ioctl @0x2654).
 * The four registers below are the "trap word" path: the copy of a buffer
 * between the DDR of the SoC and the SDRAM of the DSP.
 */
#define HDX_DAVINCI_HOST_BELL		0x1a010
#define HDX_DAVINCI_HOST_RESET		0x40010
#define HDX_DAVINCI_XFER_SRC		0x30000
#define HDX_DAVINCI_XFER_DST		0x30004
#define HDX_DAVINCI_XFER_LEN		0x30008
#define HDX_DAVINCI_XFER_CMD		0x3000c

/* the bits of HDX_DAVINCI_XFER_CMD */
#define HDX_XFER_TO_DSP			0x00000001
#define HDX_XFER_RING_BELL		0x00000002

/*
 * The VPE register window of the DaVinci-HD: the top block, the scaler and
 * the colour space converter live in the same 64 KiB window.  The offsets
 * are the ones of the DRA7 VPE, which uses the same VPE core
 * (arch/arm/boot/dts/ti/omap/dra7-l4.dtsi:4210-4213).  The documentation of
 * the DaVinci-HD that is available does not give the layout of its own
 * register file, so the same core is used as the reference.
 */
#define HDX_VPE_SC_OFFSET		0x0700
#define HDX_VPE_CSC_OFFSET		0x5700

/*
 * The SDRAM of the DSP (BAR4) is 256 MiB.  The driver carves out of it:
 *
 *   0x00000000  the input buffer of the codec engine (the compressed frame)
 *   0x00200000  the output buffer of the codec engine (the decoded frame)
 *   0x00400000  the "trap word" mailbox
 */
#define HDX_DSP_RAM_INPUT_BASE		0x00000000
#define HDX_DSP_RAM_OUTPUT_BASE		0x00200000
#define HDX_DSP_RAM_TRAP_WORD		0x00400000
#define HDX_DSP_RAM_SIZE		0x10000000

/* the maximum size of a compressed frame the driver accepts */
#define HDX_CODEC_MAX_FRAME_SIZE	(4 * 1024 * 1024)

/* minimum and maximum frame sizes */
#define MIN_W		32
#define MIN_H		32
#define MAX_W		2048
#define MAX_H		2048

/* required alignments */
#define S_ALIGN		0	/* multiple of 1 */
#define H_ALIGN		1	/* multiple of 2 */

/* flags that indicate a format can be used for capture/output */
#define VPE_FMT_TYPE_CAPTURE	BIT(0)
#define VPE_FMT_TYPE_OUTPUT	BIT(1)

/* used as plane indices */
#define VPE_MAX_PLANES	2
#define VPE_LUMA	0
#define VPE_CHROMA	1

/* per m2m context info */
#define VPE_MAX_SRC_BUFS	3	/* need 3 src fields to de-interlace */

#define VPE_DEF_BUFS_PER_JOB	1	/* default one buffer per batch job */

#define vpe_dbg(vpedev, fmt, arg...)	\
		dev_dbg((vpedev)->v4l2_dev.dev, fmt, ##arg)
#define vpe_err(vpedev, fmt, arg...)	\
		dev_err((vpedev)->v4l2_dev.dev, fmt, ##arg)

struct vpe_us_coeffs {
	unsigned short	anchor_fid0_c0;
	unsigned short	anchor_fid0_c1;
	unsigned short	anchor_fid0_c2;
	unsigned short	anchor_fid0_c3;
	unsigned short	interp_fid0_c0;
	unsigned short	interp_fid0_c1;
	unsigned short	interp_fid0_c2;
	unsigned short	interp_fid0_c3;
	unsigned short	anchor_fid1_c0;
	unsigned short	anchor_fid1_c1;
	unsigned short	anchor_fid1_c2;
	unsigned short	anchor_fid1_c3;
	unsigned short	interp_fid1_c0;
	unsigned short	interp_fid1_c1;
	unsigned short	interp_fid1_c2;
	unsigned short	interp_fid1_c3;
};

/*
 * Default upsampler coefficients
 */
static const struct vpe_us_coeffs us_coeffs[] = {
	{
		/* Coefficients for progressive input */
		0x00C8, 0x0348, 0x0018, 0x3FD8, 0x3FB8, 0x0378, 0x00E8, 0x3FE8,
		0x00C8, 0x0348, 0x0018, 0x3FD8, 0x3FB8, 0x0378, 0x00E8, 0x3FE8,
	},
	{
		/* Coefficients for Top Field Interlaced input */
		0x0051, 0x03D5, 0x3FE3, 0x3FF7, 0x3FB5, 0x02E9, 0x018F, 0x3FD3,
		/* Coefficients for Bottom Field Interlaced input */
		0x016B, 0x0247, 0x00B1, 0x3F9D, 0x3FCF, 0x03DB, 0x005D, 0x3FF9,
	},
};

/*
 * the following registers are for configuring some of the parameters of the
 * motion and edge detection blocks inside DEI, these generally remain the same,
 * these could be passed later via userspace if some one needs to tweak these.
 */
struct vpe_dei_regs {
	unsigned long mdt_spacial_freq_thr_reg;		/* VPE_DEI_REG2 */
	unsigned long edi_config_reg;			/* VPE_DEI_REG3 */
	unsigned long edi_lut_reg0;			/* VPE_DEI_REG4 */
	unsigned long edi_lut_reg1;			/* VPE_DEI_REG5 */
	unsigned long edi_lut_reg2;			/* VPE_DEI_REG6 */
	unsigned long edi_lut_reg3;			/* VPE_DEI_REG7 */
};

/*
 * default expert DEI register values, unlikely to be modified.
 */
static const struct vpe_dei_regs dei_regs = {
	.mdt_spacial_freq_thr_reg = 0x020C0804u,
	.edi_config_reg = 0x0118100Cu,
	.edi_lut_reg0 = 0x08040200u,
	.edi_lut_reg1 = 0x1010100Cu,
	.edi_lut_reg2 = 0x10101010u,
	.edi_lut_reg3 = 0x10101010u,
};

/*
 * The port_data structure contains per-port data.
 */
struct vpe_port_data {
	enum vpdma_channel channel;	/* VPDMA channel */
	u8	vb_index;		/* input frame f, f-1, f-2 index */
	u8	vb_part;		/* plane index for co-panar formats */
};

/*
 * Define indices into the port_data tables
 */
#define VPE_PORT_LUMA1_IN	0
#define VPE_PORT_CHROMA1_IN	1
#define VPE_PORT_LUMA2_IN	2
#define VPE_PORT_CHROMA2_IN	3
#define VPE_PORT_LUMA3_IN	4
#define VPE_PORT_CHROMA3_IN	5
#define VPE_PORT_MV_IN		6
#define VPE_PORT_MV_OUT		7
#define VPE_PORT_LUMA_OUT	8
#define VPE_PORT_CHROMA_OUT	9
#define VPE_PORT_RGB_OUT	10

static const struct vpe_port_data port_data[11] = {
	[VPE_PORT_LUMA1_IN] = {
		.channel	= VPE_CHAN_LUMA1_IN,
		.vb_index	= 0,
		.vb_part	= VPE_LUMA,
	},
	[VPE_PORT_CHROMA1_IN] = {
		.channel	= VPE_CHAN_CHROMA1_IN,
		.vb_index	= 0,
		.vb_part	= VPE_CHROMA,
	},
	[VPE_PORT_LUMA2_IN] = {
		.channel	= VPE_CHAN_LUMA2_IN,
		.vb_index	= 1,
		.vb_part	= VPE_LUMA,
	},
	[VPE_PORT_CHROMA2_IN] = {
		.channel	= VPE_CHAN_CHROMA2_IN,
		.vb_index	= 1,
		.vb_part	= VPE_CHROMA,
	},
	[VPE_PORT_LUMA3_IN] = {
		.channel	= VPE_CHAN_LUMA3_IN,
		.vb_index	= 2,
		.vb_part	= VPE_LUMA,
	},
	[VPE_PORT_CHROMA3_IN] = {
		.channel	= VPE_CHAN_CHROMA3_IN,
		.vb_index	= 2,
		.vb_part	= VPE_CHROMA,
	},
	[VPE_PORT_MV_IN] = {
		.channel	= VPE_CHAN_MV_IN,
	},
	[VPE_PORT_MV_OUT] = {
		.channel	= VPE_CHAN_MV_OUT,
	},
	[VPE_PORT_LUMA_OUT] = {
		.channel	= VPE_CHAN_LUMA_OUT,
		.vb_part	= VPE_LUMA,
	},
	[VPE_PORT_CHROMA_OUT] = {
		.channel	= VPE_CHAN_CHROMA_OUT,
		.vb_part	= VPE_CHROMA,
	},
	[VPE_PORT_RGB_OUT] = {
		.channel	= VPE_CHAN_RGB_OUT,
		.vb_part	= VPE_LUMA,
	},
};

/* driver info for each of the supported video formats */
struct vpe_fmt {
	u32	fourcc;			/* standard format identifier */
	u8	types;			/* CAPTURE and/or OUTPUT */
	u8	coplanar;		/* set for unpacked Luma and Chroma */
	/* vpdma format info for each plane */
	struct vpdma_data_format const *vpdma_fmt[VPE_MAX_PLANES];
};

static struct vpe_fmt vpe_formats[] = {
	{
		.fourcc		= V4L2_PIX_FMT_NV16,
		.types		= VPE_FMT_TYPE_CAPTURE | VPE_FMT_TYPE_OUTPUT,
		.coplanar	= 1,
		.vpdma_fmt	= { &vpdma_yuv_fmts[VPDMA_DATA_FMT_Y444],
				    &vpdma_yuv_fmts[VPDMA_DATA_FMT_C444],
				  },
	},
	{
		.fourcc		= V4L2_PIX_FMT_NV12,
		.types		= VPE_FMT_TYPE_CAPTURE | VPE_FMT_TYPE_OUTPUT,
		.coplanar	= 1,
		.vpdma_fmt	= { &vpdma_yuv_fmts[VPDMA_DATA_FMT_Y420],
				    &vpdma_yuv_fmts[VPDMA_DATA_FMT_C420],
				  },
	},
	{
		.fourcc		= V4L2_PIX_FMT_NV21,
		.types		= VPE_FMT_TYPE_CAPTURE | VPE_FMT_TYPE_OUTPUT,
		.coplanar	= 1,
		.vpdma_fmt	= { &vpdma_yuv_fmts[VPDMA_DATA_FMT_Y420],
				    &vpdma_yuv_fmts[VPDMA_DATA_FMT_CB420],
				  },
	},
	{
		.fourcc		= V4L2_PIX_FMT_YUYV,
		.types		= VPE_FMT_TYPE_CAPTURE | VPE_FMT_TYPE_OUTPUT,
		.coplanar	= 0,
		.vpdma_fmt	= { &vpdma_yuv_fmts[VPDMA_DATA_FMT_YCB422],
				  },
	},
	{
		.fourcc		= V4L2_PIX_FMT_UYVY,
		.types		= VPE_FMT_TYPE_CAPTURE | VPE_FMT_TYPE_OUTPUT,
		.coplanar	= 0,
		.vpdma_fmt	= { &vpdma_yuv_fmts[VPDMA_DATA_FMT_CBY422],
				  },
	},
	{
		.fourcc		= V4L2_PIX_FMT_RGB24,
		.types		= VPE_FMT_TYPE_CAPTURE,
		.coplanar	= 0,
		.vpdma_fmt	= { &vpdma_rgb_fmts[VPDMA_DATA_FMT_RGB24],
				  },
	},
	{
		.fourcc		= V4L2_PIX_FMT_RGB32,
		.types		= VPE_FMT_TYPE_CAPTURE,
		.coplanar	= 0,
		.vpdma_fmt	= { &vpdma_rgb_fmts[VPDMA_DATA_FMT_ARGB32],
				  },
	},
	{
		.fourcc		= V4L2_PIX_FMT_BGR24,
		.types		= VPE_FMT_TYPE_CAPTURE,
		.coplanar	= 0,
		.vpdma_fmt	= { &vpdma_rgb_fmts[VPDMA_DATA_FMT_BGR24],
				  },
	},
	{
		.fourcc		= V4L2_PIX_FMT_BGR32,
		.types		= VPE_FMT_TYPE_CAPTURE,
		.coplanar	= 0,
		.vpdma_fmt	= { &vpdma_rgb_fmts[VPDMA_DATA_FMT_ABGR32],
				  },
	},
	{
		.fourcc		= V4L2_PIX_FMT_RGB565,
		.types		= VPE_FMT_TYPE_CAPTURE,
		.coplanar	= 0,
		.vpdma_fmt	= { &vpdma_rgb_fmts[VPDMA_DATA_FMT_RGB565],
				  },
	},
	{
		.fourcc		= V4L2_PIX_FMT_RGB555,
		.types		= VPE_FMT_TYPE_CAPTURE,
		.coplanar	= 0,
		.vpdma_fmt	= { &vpdma_rgb_fmts[VPDMA_DATA_FMT_RGBA16_5551],
				  },
	},
	/*
	 * The compressed formats of the codec engine of the DaVinci-HD.  They
	 * are an extension of this port: the upstream VPE only scales raw
	 * frames, the codec engine of the DaVinci-HD decodes.
	 */
	{
		.fourcc		= V4L2_PIX_FMT_H264,
		.types		= VPE_FMT_TYPE_OUTPUT,
		.coplanar	= 0,
		.vpdma_fmt	= { &vpdma_compressed_fmts[VPDMA_DATA_FMT_H264],
				  },
	},
	{
		.fourcc		= V4L2_PIX_FMT_HEVC,
		.types		= VPE_FMT_TYPE_OUTPUT,
		.coplanar	= 0,
		.vpdma_fmt	= { &vpdma_compressed_fmts[VPDMA_DATA_FMT_HEVC],
				  },
	},
};

/*
 * Is this one of the compressed formats of the codec engine?
 */
static bool vpe_is_compressed(const struct vpe_fmt *fmt)
{
	return fmt && fmt->vpdma_fmt[0] &&
	       fmt->vpdma_fmt[0]->type == VPDMA_DATA_FMT_TYPE_COMPRESSED;
}

/*
 * per-queue, driver-specific private data.
 * there is one source queue and one destination queue for each m2m context.
 */
struct vpe_q_data {
	/* current v4l2 format info */
	struct v4l2_format	format;
	unsigned int		flags;
	struct v4l2_rect	c_rect;				/* crop/compose rectangle */
	struct vpe_fmt		*fmt;				/* format info */
};

/* vpe_q_data flag bits */
#define	Q_DATA_FRAME_1D			BIT(0)
#define	Q_DATA_MODE_TILED		BIT(1)
#define	Q_DATA_INTERLACED_ALTERNATE	BIT(2)
#define	Q_DATA_INTERLACED_SEQ_TB	BIT(3)
#define	Q_DATA_INTERLACED_SEQ_BT	BIT(4)

#define Q_IS_SEQ_XX		(Q_DATA_INTERLACED_SEQ_TB | \
				Q_DATA_INTERLACED_SEQ_BT)

#define Q_IS_INTERLACED		(Q_DATA_INTERLACED_ALTERNATE | \
				Q_DATA_INTERLACED_SEQ_TB | \
				Q_DATA_INTERLACED_SEQ_BT)

enum {
	Q_DATA_SRC = 0,
	Q_DATA_DST = 1,
};

/* find our format description corresponding to the passed v4l2_format */
static struct vpe_fmt *__find_format(u32 fourcc)
{
	struct vpe_fmt *fmt;
	unsigned int k;

	for (k = 0; k < ARRAY_SIZE(vpe_formats); k++) {
		fmt = &vpe_formats[k];
		if (fmt->fourcc == fourcc)
			return fmt;
	}

	return NULL;
}

static struct vpe_fmt *find_format(struct v4l2_format *f)
{
	return __find_format(f->fmt.pix.pixelformat);
}

/*
 * The codec (stateless) state of an m2m context.  The parameters of the
 * compressed stream come from the standard stateless controls of V4L2.
 */
struct vpe_codec_ctx {
	/* the compressed format of the source queue */
	u32			fourcc;
	/* the geometry of the decoded frame */
	u32			width;
	u32			height;
	u32			lstride;
	u32			cstride;
	u32			lsize;	/* the bytes of the plane of luma */
	u32			csize;	/* the bytes of the plane of chroma */
	u32			size;	/* the bytes of the frame (luma + chroma) */
	/* the size of the last frame that was decoded */
	size_t			coded_size;
	/* the number of frames the codec engine has decoded */
	u32			frames;
	/* set when the user has pushed the codec parameters */
	bool			params_set;
};

/*
 * There is one vpe_ctx structure for each m2m context.
 */
struct vpe_ctx {
	struct v4l2_fh		fh;
	struct vpe_dev		*dev;
	struct v4l2_ctrl_handler hdl;

	unsigned int		field;			/* current field */
	unsigned int		sequence;		/* current frame/field seq */
	unsigned int		aborting;		/* abort after next irq */

	unsigned int		bufs_per_job;		/* input buffers per batch */
	unsigned int		bufs_completed;		/* bufs done in this batch */

	/*
	 * The end of the stream: the user has to know that there are no more
	 * frames, and V4L2 has an event for that (V4L2_EVENT_EOS).  The end
	 * of the stream is known when the user stops the decoding
	 * (VIDIOC_DECODER_CMD with V4L2_DEC_CMD_STOP, which is what the
	 * wrapper of the m2m of ffmpeg does when the file ends) or when it
	 * marks the last buffer of the bitstream with V4L2_BUF_FLAG_LAST.
	 */
	bool			eos;		/* the end of the stream is known */
	bool			eos_sent;	/* the event has already been sent */

	struct vpe_q_data	q_data[2];		/* src & dst queue data */
	struct vb2_v4l2_buffer	*src_vbs[VPE_MAX_SRC_BUFS];
	struct vb2_v4l2_buffer	*dst_vb;

	dma_addr_t		mv_buf_dma[2];		/* dma addrs of motion vector in/out bufs */
	void			*mv_buf[2];		/* virtual addrs of motion vector bufs */
	size_t			mv_buf_size;		/* current motion vector buffer size */
	struct vpdma_buf	mmr_adb;		/* shadow reg addr/data block */
	struct vpdma_buf	sc_coeff_h;		/* h coeff buffer */
	struct vpdma_buf	sc_coeff_v;		/* v coeff buffer */
	struct vpdma_desc_list	desc_list;		/* DMA descriptor list */

	/* the codec (stateless) state */
	struct vpe_codec_ctx	codec;

	bool			deinterlacing;		/* using de-interlacer */
	bool			load_mmrs;		/* have new shadow reg values */

	unsigned int		src_mv_buf_selector;
};

/*
 * M2M devices get 2 queues.
 * Return the queue given the type.
 */
static struct vpe_q_data *get_q_data(struct vpe_ctx *ctx,
				     enum v4l2_buf_type type)
{
	switch (type) {
	case V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE:
	case V4L2_BUF_TYPE_VIDEO_OUTPUT:
		return &ctx->q_data[Q_DATA_SRC];
	case V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE:
	case V4L2_BUF_TYPE_VIDEO_CAPTURE:
		return &ctx->q_data[Q_DATA_DST];
	default:
		return NULL;
	}
	return NULL;
}

static u32 read_reg(struct vpe_dev *dev, int offset)
{
	u32 val = ioread32(dev->base + offset);

	return dev->swap ? swab32(val) : val;
}

static void write_reg(struct vpe_dev *dev, int offset, u32 value)
{
	iowrite32(dev->swap ? swab32(value) : value, dev->base + offset);
}

/*
 * The endianness of the bus.
 *
 * The DaVinci-HD is a big endian device, and so is the board of the HDX.
 * The PCI bus of the emulator, on the other hand, is little endian (the
 * bus of the real 83xx is big endian), so the values that the driver
 * writes to the registers of the device arrive byte swapped, and the
 * values that it reads are byte swapped too.
 *
 * The driver detects it at probe time with the chip ID: the function field
 * of the PID (bits 27:16) is 0x1xx for the VPE, and the byte reversal of
 * the ID moves that field somewhere else.  With the detection, the same
 * driver works on the real board and on the emulator.
 */
#define HDX_VPE_PID_FUNC_MIN	0x100
#define HDX_VPE_PID_FUNC_MAX	0x1ff

static bool hdx_pid_is_swapped(u32 pid)
{
	u32 func = (pid >> VPE_PID_FUNC_SHIFT) & VPE_PID_FUNC_MASK;
	u32 rev_func = (swab32(pid) >> VPE_PID_FUNC_SHIFT) & VPE_PID_FUNC_MASK;

	if (func >= HDX_VPE_PID_FUNC_MIN && func <= HDX_VPE_PID_FUNC_MAX)
		return false;
	if (rev_func >= HDX_VPE_PID_FUNC_MIN && rev_func <= HDX_VPE_PID_FUNC_MAX)
		return true;

	return false;
}

/*
 * The same, for the half of the driver that is not the VPE (the PCI half
 * detects the endianness of the bus at probe time).
 */
bool ti_davinci_hd_pid_is_swapped(u32 pid)
{
	return hdx_pid_is_swapped(pid);
}

/*
 * The "trap word" path: the copy of a buffer between the DDR of the SoC and
 * the SDRAM of the DSP.
 *
 * The VPDMA of the DaVinci-HD only addresses the SDRAM of the DSP, so a
 * frame has to be copied there before the engine can work on it.  The host
 * cannot write that SDRAM with a plain store: it is the memory of the DSP,
 * behind the DSP.  The firmware of the HDX does the copy with the DMA
 * controller of the SoC, as the bus master, and then tells the DSP that
 * there is something new for it by writing the "trap word", a mailbox word
 * at the end of the window of the DSP
 * (re/out/ipc.c:remote_buffer_write(), the write to
 * ipc_info[proc].+0x3C + 0x41fff8).
 *
 * The host interface window of the device (BAR2) offers the same service:
 * the driver writes the address, the length and the direction, and the
 * device performs the copy and rings the bell of the codec engine.  The
 * same driver therefore works on the real board and on the emulator.
 */
static void hdx_write_host(struct vpe_dev *dev, u32 offset, u32 value)
{
	iowrite32(dev->swap ? swab32(value) : value, dev->host + offset);
}

/*
 * Copy @len bytes from the DDR of the SoC (@src, a physical address) to the
 * SDRAM of the DSP (@dst, an offset inside the SDRAM of the DSP).
 */
static void hdx_dsp_write(struct vpe_dev *dev, dma_addr_t src, u32 dst,
			  u32 len)
{
	hdx_write_host(dev, HDX_DAVINCI_XFER_SRC, (u32)src);
	hdx_write_host(dev, HDX_DAVINCI_XFER_DST, dst);
	hdx_write_host(dev, HDX_DAVINCI_XFER_LEN, len);
	hdx_write_host(dev, HDX_DAVINCI_XFER_CMD,
		       HDX_XFER_TO_DSP | HDX_XFER_RING_BELL);
}

/*
 * Copy @len bytes from the SDRAM of the DSP (@src) to the DDR of the SoC
 * (@dst, a physical address).
 */
static void hdx_dsp_read(struct vpe_dev *dev, u32 src, dma_addr_t dst, u32 len)
{
	hdx_write_host(dev, HDX_DAVINCI_XFER_SRC, src);
	hdx_write_host(dev, HDX_DAVINCI_XFER_DST, (u32)dst);
	hdx_write_host(dev, HDX_DAVINCI_XFER_LEN, len);
	hdx_write_host(dev, HDX_DAVINCI_XFER_CMD, 0);
}

/*
 * Deliver a decoded frame to the buffer of scanout.
 *
 * The copy is done by the engine of the device (the "trap word" path), not
 * by the CPU: the pixels go from the SDRAM of the DSP to the DDR of the SoC
 * without the CPU touching a single byte of them.  That is the whole point
 * of the buffer of scanout: it is the memory that the engine of the bridge
 * (104c:9065) can move to the memory of video of the FPGA without the host
 * being in the middle.
 *
 * @dst is the address of the buffer: 0 means the buffer that the driver
 * owns (see struct ti_davinci_hd_buffer).
 */
void ti_davinci_hd_vpe_frame(struct vpe_dev *dev, dma_addr_t dst, u32 size,
			     u32 width, u32 height, u32 format)
{
	struct ti_davinci_hd_buffer *scanout = &dev->scanout;
	dma_addr_t addr;

	mutex_lock(&scanout->lock);

	addr = dst ? dst : scanout->dma_addr;
	if (!addr || !size) {
		mutex_unlock(&scanout->lock);
		return;
	}

	/*
	 * The frame has to fit in the buffer: the engine of the device
	 * would write past its end.
	 */
	if (!scanout->external && size > scanout->size) {
		atomic_inc(&dev->errors);
		dev_warn(&dev->pci_dev->dev,
			 "the frame of %u bytes does not fit in the buffer of scanout (%zu bytes)\n",
			 size, scanout->size);
		mutex_unlock(&scanout->lock);
		return;
	}

	mutex_unlock(&scanout->lock);

	hdx_dsp_read(dev, HDX_DSP_RAM_OUTPUT_BASE, addr, size);

	atomic64_add(size, &dev->bytes_dma);
	atomic64_inc(&dev->frames);

	mutex_lock(&scanout->lock);
	scanout->width = width;
	scanout->height = height;
	scanout->format = format;
	scanout->seq++;
	scanout->bytes += size;
	mutex_unlock(&scanout->lock);

	wake_up_interruptible(&scanout->wait);
}

/* register field read/write helpers */
static int get_field(u32 value, u32 mask, int shift)
{
	return (value & (mask << shift)) >> shift;
}

static int read_field_reg(struct vpe_dev *dev, int offset, u32 mask, int shift)
{
	return get_field(read_reg(dev, offset), mask, shift);
}

static void write_field(u32 *valp, u32 field, u32 mask, int shift)
{
	u32 val = *valp;

	val &= ~(mask << shift);
	val |= (field & mask) << shift;
	*valp = val;
}

static void write_field_reg(struct vpe_dev *dev, int offset, u32 field,
			    u32 mask, int shift)
{
	u32 val = read_reg(dev, offset);

	write_field(&val, field, mask, shift);

	write_reg(dev, offset, val);
}

/*
 * DMA address/data block for the shadow registers
 */
struct vpe_mmr_adb {
	struct vpdma_adb_hdr	out_fmt_hdr;
	u32			out_fmt_reg[1];
	u32			out_fmt_pad[3];
	struct vpdma_adb_hdr	us1_hdr;
	u32			us1_regs[8];
	struct vpdma_adb_hdr	us2_hdr;
	u32			us2_regs[8];
	struct vpdma_adb_hdr	us3_hdr;
	u32			us3_regs[8];
	struct vpdma_adb_hdr	dei_hdr;
	u32			dei_regs[8];
	struct vpdma_adb_hdr	sc_hdr0;
	u32			sc_regs0[7];
	u32			sc_pad0[1];
	struct vpdma_adb_hdr	sc_hdr8;
	u32			sc_regs8[6];
	u32			sc_pad8[2];
	struct vpdma_adb_hdr	sc_hdr17;
	u32			sc_regs17[9];
	u32			sc_pad17[3];
	struct vpdma_adb_hdr	csc_hdr;
	u32			csc_regs[6];
	u32			csc_pad[2];
};

/*
 * The offset of a register of a sub block (the scaler, the colour space
 * converter) inside the register window of the VPE.  On the upstream VPE the
 * sub blocks are separate resources of the platform device; on the
 * DaVinci-HD they are all inside the same 64 KiB window, so the offset is
 * the one of the block itself.
 */
#define GET_OFFSET_TOP(obj, reg)	\
	((obj)->offset + (reg))

#define VPE_SET_MMR_ADB_HDR(ctx, hdr, offset_a, num_words)	\
	VPDMA_SET_MMR_ADB_HDR((ctx)->mmr_adb, vpe_mmr_adb, hdr, offset_a,	\
			      num_words)
/*
 * Set the headers for all of the address/data block structures.
 */
static void init_adb_hdrs(struct vpe_ctx *ctx)
{
	VPE_SET_MMR_ADB_HDR(ctx, out_fmt_hdr, VPE_CLK_FORMAT_SELECT,
			    sizeof(((struct vpe_mmr_adb *)0)->out_fmt_reg) / sizeof(u32));
	VPE_SET_MMR_ADB_HDR(ctx, us1_hdr, VPE_US1_R0,
			    sizeof(((struct vpe_mmr_adb *)0)->us1_regs) / sizeof(u32));
	VPE_SET_MMR_ADB_HDR(ctx, us2_hdr, VPE_US2_R0,
			    sizeof(((struct vpe_mmr_adb *)0)->us2_regs) / sizeof(u32));
	VPE_SET_MMR_ADB_HDR(ctx, us3_hdr, VPE_US3_R0,
			    sizeof(((struct vpe_mmr_adb *)0)->us3_regs) / sizeof(u32));
	VPE_SET_MMR_ADB_HDR(ctx, dei_hdr, VPE_DEI_FRAME_SIZE,
			    sizeof(((struct vpe_mmr_adb *)0)->dei_regs) / sizeof(u32));
	VPE_SET_MMR_ADB_HDR(ctx, sc_hdr0, GET_OFFSET_TOP(ctx->dev->sc, CFG_SC0),
			    sizeof(((struct vpe_mmr_adb *)0)->sc_regs0) / sizeof(u32));
	VPE_SET_MMR_ADB_HDR(ctx, sc_hdr8, GET_OFFSET_TOP(ctx->dev->sc, CFG_SC8),
			    sizeof(((struct vpe_mmr_adb *)0)->sc_regs8) / sizeof(u32));
	VPE_SET_MMR_ADB_HDR(ctx, sc_hdr17,
			    GET_OFFSET_TOP(ctx->dev->sc, CFG_SC17),
			    sizeof(((struct vpe_mmr_adb *)0)->sc_regs17) / sizeof(u32));
	VPE_SET_MMR_ADB_HDR(ctx, csc_hdr,
			    GET_OFFSET_TOP(ctx->dev->csc, CSC_CSC00),
			    sizeof(((struct vpe_mmr_adb *)0)->csc_regs) / sizeof(u32));
};

/*
 * Allocate or re-allocate the motion vector DMA buffers
 * There are two buffers, one for input and one for output.
 * However, the roles are reversed after each field is processed.
 * In other words, after each field is processed, the previous
 * output (dst) MV buffer becomes the new input (src) MV buffer.
 */
static int realloc_mv_buffers(struct vpe_ctx *ctx, size_t size)
{
	struct device *dev = ctx->dev->v4l2_dev.dev;

	if (ctx->mv_buf_size == size)
		return 0;

	if (ctx->mv_buf[0])
		dma_free_coherent(dev, ctx->mv_buf_size, ctx->mv_buf[0],
				  ctx->mv_buf_dma[0]);

	if (ctx->mv_buf[1])
		dma_free_coherent(dev, ctx->mv_buf_size, ctx->mv_buf[1],
				  ctx->mv_buf_dma[1]);

	if (size == 0)
		return 0;

	ctx->mv_buf[0] = dma_alloc_coherent(dev, size, &ctx->mv_buf_dma[0],
					    GFP_KERNEL);
	if (!ctx->mv_buf[0])
		return -ENOMEM;

	ctx->mv_buf[1] = dma_alloc_coherent(dev, size, &ctx->mv_buf_dma[1],
					    GFP_KERNEL);
	if (!ctx->mv_buf[1]) {
		dma_free_coherent(dev, size, ctx->mv_buf[0],
				  ctx->mv_buf_dma[0]);
		return -ENOMEM;
	}

	ctx->mv_buf_size = size;
	ctx->src_mv_buf_selector = 0;

	return 0;
}

static void free_mv_buffers(struct vpe_ctx *ctx)
{
	realloc_mv_buffers(ctx, 0);
}

/*
 * While de-interlacing, we keep the two most recent input buffers
 * around.  This function frees those two buffers when we have
 * finished processing the current stream.
 */
static void free_vbs(struct vpe_ctx *ctx)
{
	struct vpe_dev *dev = ctx->dev;
	unsigned long flags;

	if (!ctx->src_vbs[2])
		return;

	spin_lock_irqsave(&dev->lock, flags);
	if (ctx->src_vbs[2]) {
		v4l2_m2m_buf_done(ctx->src_vbs[2], VB2_BUF_STATE_DONE);
		if (ctx->src_vbs[1] && ctx->src_vbs[1] != ctx->src_vbs[2])
			v4l2_m2m_buf_done(ctx->src_vbs[1], VB2_BUF_STATE_DONE);
		ctx->src_vbs[2] = NULL;
		ctx->src_vbs[1] = NULL;
	}
	spin_unlock_irqrestore(&dev->lock, flags);
}

/*
 * Enable or disable the VPE clocks
 */
static void vpe_set_clock_enable(struct vpe_dev *dev, bool on)
{
	u32 val = 0;

	if (on)
		val = VPE_DATA_PATH_CLK_ENABLE | VPE_VPEDMA_CLK_ENABLE;
	write_reg(dev, VPE_CLK_ENABLE, val);
}

static void vpe_top_reset(struct vpe_dev *dev)
{
	write_field_reg(dev, VPE_CLK_RESET, 1, VPE_DATA_PATH_CLK_RESET_MASK,
			VPE_DATA_PATH_CLK_RESET_SHIFT);

	usleep_range(100, 150);

	write_field_reg(dev, VPE_CLK_RESET, 0, VPE_DATA_PATH_CLK_RESET_MASK,
			VPE_DATA_PATH_CLK_RESET_SHIFT);
}

static void vpe_top_vpdma_reset(struct vpe_dev *dev)
{
	write_field_reg(dev, VPE_CLK_RESET, 1, VPE_VPDMA_CLK_RESET_MASK,
			VPE_VPDMA_CLK_RESET_SHIFT);

	usleep_range(100, 150);

	write_field_reg(dev, VPE_CLK_RESET, 0, VPE_VPDMA_CLK_RESET_MASK,
			VPE_VPDMA_CLK_RESET_SHIFT);
}

/*
 * Load the correct of upsampler coefficients into the shadow MMRs
 */
static void set_us_coefficients(struct vpe_ctx *ctx)
{
	struct vpe_mmr_adb *mmr_adb = ctx->mmr_adb.addr;
	struct vpe_q_data *s_q_data = &ctx->q_data[Q_DATA_SRC];
	u32 *us1_reg = &mmr_adb->us1_regs[0];
	u32 *us2_reg = &mmr_adb->us2_regs[0];
	u32 *us3_reg = &mmr_adb->us3_regs[0];
	const unsigned short *cp, *end_cp;

	cp = &us_coeffs[0].anchor_fid0_c0;

	if (s_q_data->flags & Q_IS_INTERLACED)		/* interlaced */
		cp += sizeof(us_coeffs[0]) / sizeof(*cp);

	end_cp = cp + sizeof(us_coeffs[0]) / sizeof(*cp);

	while (cp < end_cp) {
		write_field(us1_reg, *cp++, VPE_US_C0_MASK, VPE_US_C0_SHIFT);
		write_field(us1_reg, *cp++, VPE_US_C1_MASK, VPE_US_C1_SHIFT);
		*us2_reg++ = *us1_reg;
		*us3_reg++ = *us1_reg++;
	}
	ctx->load_mmrs = true;
}

/*
 * Set the upsampler config mode and the VPDMA line mode in the shadow MMRs.
 */
static void set_cfg_modes(struct vpe_ctx *ctx)
{
	struct vpe_fmt *fmt = ctx->q_data[Q_DATA_SRC].fmt;
	struct vpe_mmr_adb *mmr_adb = ctx->mmr_adb.addr;
	u32 *us1_reg0 = &mmr_adb->us1_regs[0];
	u32 *us2_reg0 = &mmr_adb->us2_regs[0];
	u32 *us3_reg0 = &mmr_adb->us3_regs[0];
	int cfg_mode = 1;

	/*
	 * Cfg Mode 0: YUV420 source, enable upsampler, DEI is de-interlacing.
	 * Cfg Mode 1: YUV422 source, disable upsampler, DEI is de-interlacing.
	 */

	if (fmt->fourcc == V4L2_PIX_FMT_NV12 ||
	    fmt->fourcc == V4L2_PIX_FMT_NV21)
		cfg_mode = 0;

	write_field(us1_reg0, cfg_mode, VPE_US_MODE_MASK, VPE_US_MODE_SHIFT);
	write_field(us2_reg0, cfg_mode, VPE_US_MODE_MASK, VPE_US_MODE_SHIFT);
	write_field(us3_reg0, cfg_mode, VPE_US_MODE_MASK, VPE_US_MODE_SHIFT);

	ctx->load_mmrs = true;
}

static void set_line_modes(struct vpe_ctx *ctx)
{
	struct vpe_fmt *fmt = ctx->q_data[Q_DATA_SRC].fmt;
	int line_mode = 1;

	if (fmt->fourcc == V4L2_PIX_FMT_NV12 ||
	    fmt->fourcc == V4L2_PIX_FMT_NV21)
		line_mode = 0;		/* double lines to line buffer */

	/* regs for now */
	vpdma_set_line_mode(ctx->dev->vpdma, line_mode, VPE_CHAN_CHROMA1_IN);
	vpdma_set_line_mode(ctx->dev->vpdma, line_mode, VPE_CHAN_CHROMA2_IN);
	vpdma_set_line_mode(ctx->dev->vpdma, line_mode, VPE_CHAN_CHROMA3_IN);

	/* frame start for input luma */
	vpdma_set_frame_start_event(ctx->dev->vpdma, VPDMA_FSEVENT_CHANNEL_ACTIVE,
				    VPE_CHAN_LUMA1_IN);
	vpdma_set_frame_start_event(ctx->dev->vpdma, VPDMA_FSEVENT_CHANNEL_ACTIVE,
				    VPE_CHAN_LUMA2_IN);
	vpdma_set_frame_start_event(ctx->dev->vpdma, VPDMA_FSEVENT_CHANNEL_ACTIVE,
				    VPE_CHAN_LUMA3_IN);

	/* frame start for input chroma */
	vpdma_set_frame_start_event(ctx->dev->vpdma, VPDMA_FSEVENT_CHANNEL_ACTIVE,
				    VPE_CHAN_CHROMA1_IN);
	vpdma_set_frame_start_event(ctx->dev->vpdma, VPDMA_FSEVENT_CHANNEL_ACTIVE,
				    VPE_CHAN_CHROMA2_IN);
	vpdma_set_frame_start_event(ctx->dev->vpdma, VPDMA_FSEVENT_CHANNEL_ACTIVE,
				    VPE_CHAN_CHROMA3_IN);

	/* frame start for MV in client */
	vpdma_set_frame_start_event(ctx->dev->vpdma, VPDMA_FSEVENT_CHANNEL_ACTIVE,
				    VPE_CHAN_MV_IN);
}

/*
 * Set the shadow registers that are modified when the source
 * format changes.
 */
static void set_src_registers(struct vpe_ctx *ctx)
{
	set_us_coefficients(ctx);
}

/*
 * Set the shadow registers that are modified when the destination
 * format changes.
 */
static void set_dst_registers(struct vpe_ctx *ctx)
{
	struct vpe_mmr_adb *mmr_adb = ctx->mmr_adb.addr;
	struct vpe_fmt *fmt = ctx->q_data[Q_DATA_DST].fmt;
	const struct v4l2_format_info *finfo;
	u32 val = 0;

	finfo = v4l2_format_info(fmt->fourcc);
	if (v4l2_is_format_rgb(finfo)) {
		val |= VPE_RGB_OUT_SELECT;
		vpdma_set_bg_color(ctx->dev->vpdma,
				   (struct vpdma_data_format *)fmt->vpdma_fmt[0], 0xff);
	} else if (fmt->fourcc == V4L2_PIX_FMT_NV16) {
		val |= VPE_COLOR_SEPARATE_422;
	}

	/*
	 * the source of CHR_DS and CSC is always the scaler, irrespective of
	 * whether it's used or not
	 */
	val |= VPE_DS_SRC_DEI_SCALER | VPE_CSC_SRC_DEI_SCALER;

	if (fmt->fourcc != V4L2_PIX_FMT_NV12 &&
	    fmt->fourcc != V4L2_PIX_FMT_NV21)
		val |= VPE_DS_BYPASS;

	mmr_adb->out_fmt_reg[0] = val;

	ctx->load_mmrs = true;
}

/*
 * Set the de-interlacer shadow register values
 */
static void set_dei_regs(struct vpe_ctx *ctx)
{
	struct vpe_mmr_adb *mmr_adb = ctx->mmr_adb.addr;
	struct vpe_q_data *s_q_data = &ctx->q_data[Q_DATA_SRC];
	unsigned int src_h = s_q_data->c_rect.height;
	unsigned int src_w = s_q_data->c_rect.width;
	u32 *dei_mmr0 = &mmr_adb->dei_regs[0];
	bool deinterlace = true;
	u32 val = 0;

	/*
	 * according to TRM, we should set DEI in progressive bypass mode when
	 * the input content is progressive, however, DEI is bypassed correctly
	 * for both progressive and interlace content in interlace bypass mode.
	 * It has been recommended not to use progressive bypass mode.
	 */
	if (!(s_q_data->flags & Q_IS_INTERLACED) || !ctx->deinterlacing) {
		deinterlace = false;
		val = VPE_DEI_INTERLACE_BYPASS;
	}

	src_h = deinterlace ? src_h * 2 : src_h;

	val |= (src_h << VPE_DEI_HEIGHT_SHIFT) |
		(src_w << VPE_DEI_WIDTH_SHIFT) |
		VPE_DEI_FIELD_FLUSH;

	*dei_mmr0 = val;

	ctx->load_mmrs = true;
}

static void set_dei_shadow_registers(struct vpe_ctx *ctx)
{
	struct vpe_mmr_adb *mmr_adb = ctx->mmr_adb.addr;
	u32 *dei_mmr = &mmr_adb->dei_regs[0];
	const struct vpe_dei_regs *cur = &dei_regs;

	dei_mmr[2]  = cur->mdt_spacial_freq_thr_reg;
	dei_mmr[3]  = cur->edi_config_reg;
	dei_mmr[4]  = cur->edi_lut_reg0;
	dei_mmr[5]  = cur->edi_lut_reg1;
	dei_mmr[6]  = cur->edi_lut_reg2;
	dei_mmr[7]  = cur->edi_lut_reg3;

	ctx->load_mmrs = true;
}

static void config_edi_input_mode(struct vpe_ctx *ctx, int mode)
{
	struct vpe_mmr_adb *mmr_adb = ctx->mmr_adb.addr;
	u32 *edi_config_reg = &mmr_adb->dei_regs[3];

	if (mode & 0x2)
		write_field(edi_config_reg, 1, 1, 2);	/* EDI_ENABLE_3D */

	if (mode & 0x3)
		write_field(edi_config_reg, 1, 1, 3);	/* EDI_CHROMA_3D  */

	write_field(edi_config_reg, mode, VPE_EDI_INP_MODE_MASK,
		    VPE_EDI_INP_MODE_SHIFT);

	ctx->load_mmrs = true;
}

/*
 * Set the shadow registers whose values are modified when either the
 * source or destination format is changed.
 */
static int set_srcdst_params(struct vpe_ctx *ctx)
{
	struct vpe_q_data *s_q_data =  &ctx->q_data[Q_DATA_SRC];
	struct vpe_q_data *d_q_data =  &ctx->q_data[Q_DATA_DST];
	struct vpe_mmr_adb *mmr_adb = ctx->mmr_adb.addr;
	unsigned int src_w = s_q_data->c_rect.width;
	unsigned int src_h = s_q_data->c_rect.height;
	unsigned int dst_w = d_q_data->c_rect.width;
	unsigned int dst_h = d_q_data->c_rect.height;
	struct v4l2_pix_format_mplane *spix;
	size_t mv_buf_size;
	int ret;

	ctx->sequence = 0;
	ctx->field = V4L2_FIELD_TOP;
	spix = &s_q_data->format.fmt.pix_mp;

	if ((s_q_data->flags & Q_IS_INTERLACED) &&
	    !(d_q_data->flags & Q_IS_INTERLACED)) {
		int bytes_per_line;
		const struct vpdma_data_format *mv =
			&vpdma_misc_fmts[VPDMA_DATA_FMT_MV];

		/*
		 * we make sure that the source image has a 16 byte aligned
		 * stride, we need to do the same for the motion vector buffer
		 * by aligning it's stride to the next 16 byte boundary. this
		 * extra space will not be used by the de-interlacer, but will
		 * ensure that vpdma operates correctly
		 */
		bytes_per_line = ALIGN((spix->width * mv->depth) >> 3,
				       VPDMA_STRIDE_ALIGN);
		mv_buf_size = bytes_per_line * spix->height;

		ctx->deinterlacing = true;
		src_h <<= 1;
	} else {
		ctx->deinterlacing = false;
		mv_buf_size = 0;
	}

	free_vbs(ctx);
	ctx->src_vbs[0] = NULL;
	ctx->src_vbs[1] = NULL;
	ctx->src_vbs[2] = NULL;

	ret = realloc_mv_buffers(ctx, mv_buf_size);
	if (ret)
		return ret;

	set_cfg_modes(ctx);
	set_dei_regs(ctx);

	csc_set_coeff(ctx->dev->csc, &mmr_adb->csc_regs[0],
		      &s_q_data->format, &d_q_data->format);

	sc_set_hs_coeffs(ctx->dev->sc, ctx->sc_coeff_h.addr, src_w, dst_w);
	sc_set_vs_coeffs(ctx->dev->sc, ctx->sc_coeff_v.addr, src_h, dst_h);

	sc_config_scaler(ctx->dev->sc, &mmr_adb->sc_regs0[0],
			 &mmr_adb->sc_regs8[0], &mmr_adb->sc_regs17[0],
		src_w, src_h, dst_w, dst_h);

	return 0;
}

/*
 * mem2mem callbacks
 */

/*
 * job_ready() - check whether an instance is ready to be scheduled to run
 */
static int job_ready(void *priv)
{
	struct vpe_ctx *ctx = priv;

	/*
	 * This check is needed as this might be called directly from driver
	 * When called by m2m framework, this will always satisfy, but when
	 * called from vpe_irq, this might fail. (src stream with zero buffers)
	 */
	if (v4l2_m2m_num_src_bufs_ready(ctx->fh.m2m_ctx) <= 0 ||
	    v4l2_m2m_num_dst_bufs_ready(ctx->fh.m2m_ctx) <= 0)
		return 0;

	return 1;
}

static void job_abort(void *priv)
{
	struct vpe_ctx *ctx = priv;

	/* Will cancel the transaction in the next interrupt handler */
	ctx->aborting = 1;
}

static void vpe_dump_regs(struct vpe_dev *dev)
{
#define DUMPREG(r) vpe_dbg(dev, "%-35s %08x\n", #r, read_reg(dev, VPE_##r))

	vpe_dbg(dev, "VPE Registers:\n");

	DUMPREG(PID);
	DUMPREG(SYSCONFIG);
	DUMPREG(INT0_STATUS0_RAW);
	DUMPREG(INT0_STATUS0);
	DUMPREG(INT0_ENABLE0);
	DUMPREG(INT0_STATUS1_RAW);
	DUMPREG(INT0_STATUS1);
	DUMPREG(INT0_ENABLE1);
	DUMPREG(CLK_ENABLE);
	DUMPREG(CLK_RESET);
	DUMPREG(CLK_FORMAT_SELECT);
	DUMPREG(CLK_RANGE_MAP);
	DUMPREG(US1_R0);
	DUMPREG(US1_R1);
	DUMPREG(US1_R2);
	DUMPREG(US1_R3);
	DUMPREG(US1_R4);
	DUMPREG(US1_R5);
	DUMPREG(US1_R6);
	DUMPREG(US1_R7);
	DUMPREG(US2_R0);
	DUMPREG(US2_R1);
	DUMPREG(US2_R2);
	DUMPREG(US2_R3);
	DUMPREG(US2_R4);
	DUMPREG(US2_R5);
	DUMPREG(US2_R6);
	DUMPREG(US2_R7);
	DUMPREG(US3_R0);
	DUMPREG(US3_R1);
	DUMPREG(US3_R2);
	DUMPREG(US3_R3);
	DUMPREG(US3_R4);
	DUMPREG(US3_R5);
	DUMPREG(US3_R6);
	DUMPREG(US3_R7);
	DUMPREG(DEI_FRAME_SIZE);
	DUMPREG(MDT_BYPASS);
	DUMPREG(MDT_SF_THRESHOLD);
	DUMPREG(EDI_CONFIG);
	DUMPREG(DEI_EDI_LUT_R0);
	DUMPREG(DEI_EDI_LUT_R1);
	DUMPREG(DEI_EDI_LUT_R2);
	DUMPREG(DEI_EDI_LUT_R3);
	DUMPREG(DEI_FMD_WINDOW_R0);
	DUMPREG(DEI_FMD_WINDOW_R1);
	DUMPREG(DEI_FMD_CONTROL_R0);
	DUMPREG(DEI_FMD_CONTROL_R1);
	DUMPREG(DEI_FMD_STATUS_R0);
	DUMPREG(DEI_FMD_STATUS_R1);
	DUMPREG(DEI_FMD_STATUS_R2);
#undef DUMPREG

	sc_dump_regs(dev->sc);
	csc_dump_regs(dev->csc);
}

static void add_out_dtd(struct vpe_ctx *ctx, int port)
{
	struct vpe_q_data *q_data = &ctx->q_data[Q_DATA_DST];
	const struct vpe_port_data *p_data = &port_data[port];
	struct vb2_buffer *vb = &ctx->dst_vb->vb2_buf;
	struct vpe_fmt *fmt = q_data->fmt;
	const struct vpdma_data_format *vpdma_fmt;
	int mv_buf_selector = !ctx->src_mv_buf_selector;
	struct v4l2_pix_format_mplane *pix;
	dma_addr_t dma_addr;
	u32 flags = 0;
	u32 offset = 0;
	u32 stride;

	if (port == VPE_PORT_MV_OUT) {
		vpdma_fmt = &vpdma_misc_fmts[VPDMA_DATA_FMT_MV];
		dma_addr = ctx->mv_buf_dma[mv_buf_selector];
		q_data = &ctx->q_data[Q_DATA_SRC];
		pix = &q_data->format.fmt.pix_mp;
		stride = ALIGN((pix->width * vpdma_fmt->depth) >> 3,
			       VPDMA_STRIDE_ALIGN);
	} else {
		/* to incorporate interleaved formats */
		int plane = fmt->coplanar ? p_data->vb_part : 0;

		pix = &q_data->format.fmt.pix_mp;
		vpdma_fmt = fmt->vpdma_fmt[plane];
		/*
		 * If we are using a single plane buffer and
		 * we need to set a separate vpdma chroma channel.
		 */
		if (pix->num_planes == 1 && plane) {
			dma_addr = vb2_dma_contig_plane_dma_addr(vb, 0);
			/* Compute required offset */
			offset = pix->plane_fmt[0].bytesperline * pix->height;
		} else {
			dma_addr = vb2_dma_contig_plane_dma_addr(vb, plane);
			/* Use address as is, no offset */
			offset = 0;
		}
		if (!dma_addr) {
			vpe_err(ctx->dev,
				"acquiring output buffer(%d) dma_addr failed\n",
				port);
			return;
		}
		/* Apply the offset */
		dma_addr += offset;
		stride = pix->plane_fmt[VPE_LUMA].bytesperline;
	}

	if (q_data->flags & Q_DATA_FRAME_1D)
		flags |= VPDMA_DATA_FRAME_1D;
	if (q_data->flags & Q_DATA_MODE_TILED)
		flags |= VPDMA_DATA_MODE_TILED;

	vpdma_set_max_size(ctx->dev->vpdma, VPDMA_MAX_SIZE1,
			   MAX_W, MAX_H);

	vpdma_add_out_dtd(&ctx->desc_list, pix->width,
			  stride, &q_data->c_rect,
			  vpdma_fmt, dma_addr, MAX_OUT_WIDTH_REG1,
			  MAX_OUT_HEIGHT_REG1, p_data->channel, flags);
}

static void add_in_dtd(struct vpe_ctx *ctx, int port)
{
	struct vpe_q_data *q_data = &ctx->q_data[Q_DATA_SRC];
	const struct vpe_port_data *p_data = &port_data[port];
	struct vb2_buffer *vb = &ctx->src_vbs[p_data->vb_index]->vb2_buf;
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct vpe_fmt *fmt = q_data->fmt;
	struct v4l2_pix_format_mplane *pix;
	const struct vpdma_data_format *vpdma_fmt;
	int mv_buf_selector = ctx->src_mv_buf_selector;
	int field = vbuf->field == V4L2_FIELD_BOTTOM;
	int frame_width, frame_height;
	dma_addr_t dma_addr;
	u32 flags = 0;
	u32 offset = 0;
	u32 stride;

	pix = &q_data->format.fmt.pix_mp;
	if (port == VPE_PORT_MV_IN) {
		vpdma_fmt = &vpdma_misc_fmts[VPDMA_DATA_FMT_MV];
		dma_addr = ctx->mv_buf_dma[mv_buf_selector];
		stride = ALIGN((pix->width * vpdma_fmt->depth) >> 3,
			       VPDMA_STRIDE_ALIGN);
	} else {
		/* to incorporate interleaved formats */
		int plane = fmt->coplanar ? p_data->vb_part : 0;

		vpdma_fmt = fmt->vpdma_fmt[plane];
		/*
		 * If we are using a single plane buffer and
		 * we need to set a separate vpdma chroma channel.
		 */
		if (pix->num_planes == 1 && plane) {
			dma_addr = vb2_dma_contig_plane_dma_addr(vb, 0);
			/* Compute required offset */
			offset = pix->plane_fmt[0].bytesperline * pix->height;
		} else {
			dma_addr = vb2_dma_contig_plane_dma_addr(vb, plane);
			/* Use address as is, no offset */
			offset = 0;
		}
		if (!dma_addr) {
			vpe_err(ctx->dev,
				"acquiring output buffer(%d) dma_addr failed\n",
				port);
			return;
		}
		/* Apply the offset */
		dma_addr += offset;
		stride = pix->plane_fmt[VPE_LUMA].bytesperline;

		/*
		 * field used in VPDMA desc  = 0 (top) / 1 (bottom)
		 * Use top or bottom field from same vb alternately
		 * For each de-interlacing operation, f,f-1,f-2 should be one
		 * of TBT or BTB
		 */
		if (q_data->flags & Q_DATA_INTERLACED_SEQ_TB ||
		    q_data->flags & Q_DATA_INTERLACED_SEQ_BT) {
			/* Select initial value based on format */
			if (q_data->flags & Q_DATA_INTERLACED_SEQ_BT)
				field = 1;
			else
				field = 0;

			/* Toggle for each vb_index and each operation */
			field = (field + p_data->vb_index + ctx->sequence) % 2;

			if (field) {
				int height = pix->height / 2;
				int bpp;

				if (fmt->fourcc == V4L2_PIX_FMT_NV12 ||
				    fmt->fourcc == V4L2_PIX_FMT_NV21)
					bpp = 1;
				else
					bpp = vpdma_fmt->depth >> 3;

				if (plane)
					height /= 2;

				dma_addr += pix->width * height * bpp;
			}
		}
	}

	if (q_data->flags & Q_DATA_FRAME_1D)
		flags |= VPDMA_DATA_FRAME_1D;
	if (q_data->flags & Q_DATA_MODE_TILED)
		flags |= VPDMA_DATA_MODE_TILED;

	frame_width = q_data->c_rect.width;
	frame_height = q_data->c_rect.height;

	if (p_data->vb_part && (fmt->fourcc == V4L2_PIX_FMT_NV12 ||
				fmt->fourcc == V4L2_PIX_FMT_NV21))
		frame_height /= 2;

	vpdma_add_in_dtd(&ctx->desc_list, pix->width, stride,
			 &q_data->c_rect, vpdma_fmt, dma_addr,
			 p_data->channel, field, flags, frame_width,
			 frame_height, 0, 0);
}

/*
 * Enable the expected IRQ sources
 */
static void enable_irqs(struct vpe_ctx *ctx)
{
	write_reg(ctx->dev, VPE_INT0_ENABLE0_SET, VPE_INT0_LIST0_COMPLETE);
	write_reg(ctx->dev, VPE_INT0_ENABLE1_SET, VPE_DEI_ERROR_INT |
				VPE_DS1_UV_ERROR_INT);

	vpdma_enable_list_complete_irq(ctx->dev->vpdma, 0, 0, true);
}

static void disable_irqs(struct vpe_ctx *ctx)
{
	/*
	 * Only the interrupts of the list 0 are cleared: the capture of the
	 * cameras uses the list 1 and its own interrupts, and the two can
	 * run at the same time.
	 */
	write_reg(ctx->dev, VPE_INT0_ENABLE0_CLR,
		  VPE_INT0_LIST0_COMPLETE | VPE_INT0_LIST0_NOTIFY);
	write_reg(ctx->dev, VPE_INT0_ENABLE1_CLR, 0xffffffff);

	vpdma_enable_list_complete_irq(ctx->dev->vpdma, 0, 0, false);
}

/* ---------------------------------------------------------------------- */
/* The codec (stateless) path                                             */
/* ---------------------------------------------------------------------- */

/*
 * The codec engine of the DaVinci-HD decodes a compressed frame that lives
 * in the SDRAM of the DSP and writes the decoded frame there too.  The
 * driver never lets the VPDMA touch the DDR of the SoC: the copy of the
 * compressed frame to the SDRAM of the DSP, and the copy of the decoded
 * frame back, go through the "trap word" path of the host interface window.
 */

/*
 * The geometry of the decoded frame: it is the size of the capture queue,
 * which is what the user asked for with S_FMT on the capture queue.
 *
 * The frame travels through the SDRAM of the DSP as a single buffer: the
 * luma plane followed by the chroma plane, each one with its own stride.
 */
static void vpe_codec_layout(struct vpe_ctx *ctx, u32 *width, u32 *height,
			     u32 *lstride, u32 *cstride, u32 *size)
{
	struct v4l2_pix_format_mplane *pix =
		&ctx->q_data[Q_DATA_DST].format.fmt.pix_mp;

	*width = pix->width;
	*height = pix->height;
	*lstride = ALIGN(pix->width, VPDMA_STRIDE_ALIGN);
	/* NV12: una linea de croma son W bytes (W/2 pares U,V) */
	*cstride = ALIGN(pix->width, VPDMA_STRIDE_ALIGN);
	*size = *lstride * *height + *cstride * (*height / 2);
}

/*
 * The format of the queue of capture in the mode codec: el frame decodificado
 * es un NV12 (un plano de luma y un plano de croma intercalado) y se
 * anuncia con sus DOS planos, como pide la convencion de V4L2 para un
 * formato multiplanar:
 *
 *   plano 0 (Y):  bytesperline = ALIGN(W, 16),  sizeimage = lstride * H
 *   plano 1 (UV): bytesperline = ALIGN(W, 16),   sizeimage = cstride * H/2
 *                 (W/2 pares U,V intercalados = W bytes por linea)
 *
 * El por que de dos planos y no de uno: el wrapper del m2m de ffmpeg
 * (third_party/ffmpeg/libavcodec/v4l2_context.c) tiene un caso especial
 * para el NV12 de un solo plano: asume que el croma tiene el stride y la
 * altura del plano de luma, o sea que lee 4 veces mas croma del que hay, y
 * se sale del buffer (SIGSEGV) en cuanto un filtro toca el croma.  Con los
 * dos planos, cada uno con su stride, el ffmpeg escala y convierte los
 * pixeles sin leer fuera.
 *
 * Los dos planos son dos asignaciones distintas del vb2 (una por plano, que
 * es lo que hace la convencion multiplanar), asi que el desplazamiento del
 * plano de croma dentro del buffer del plano es cero.  El uapi de V4L2 de
 * este kernel (6.12) no tiene el campo data_offset en el formato del plano,
 * de modo que el offset se deduce de los dos planos.
 */
static void vpe_codec_nv12_mplane(struct v4l2_pix_format_mplane *pix)
{
	u32 lstride = ALIGN(pix->width, VPDMA_STRIDE_ALIGN);
	u32 cstride = ALIGN(pix->width, VPDMA_STRIDE_ALIGN);

	pix->num_planes = 2;
	pix->pixelformat = V4L2_PIX_FMT_NV12;
	pix->plane_fmt[VPE_LUMA].bytesperline = lstride;
	pix->plane_fmt[VPE_LUMA].sizeimage = lstride * pix->height;
	pix->plane_fmt[VPE_CHROMA].bytesperline = cstride;
	pix->plane_fmt[VPE_CHROMA].sizeimage = cstride * (pix->height / 2);
}

/*
 * Program the descriptor list of a decode job.
 *
 * The list has three data descriptors:
 *
 *  - an inbound one that reads the compressed frame from the SDRAM of the
 *    DSP (the codec channel),
 *  - an outbound one for the luma plane of the decoded frame,
 *  - an outbound one for the chroma plane of the decoded frame.
 *
 * The geometry of the decoded frame does not fit in the fields of the
 * outbound descriptor (the upstream scaler takes it from the registers of
 * the scaler), so it travels in the client attributes of the descriptor.
 * That is an extension of this port; the upstream scaler does not use them.
 */
static void vpe_codec_add_out_dtd(struct vpe_ctx *ctx, int plane, u32 addr,
				  u32 width, u32 height, u32 stride)
{
	const struct vpdma_data_format *fmt =
		&vpdma_yuv_fmts[plane ? VPDMA_DATA_FMT_C420 :
					   VPDMA_DATA_FMT_Y420];
	struct v4l2_rect rect = {
		.left = 0,
		.top = 0,
		.width = width,
		.height = height,
	};
	struct vpdma_desc_list *list = &ctx->desc_list;
	struct vpdma_dtd *dtd;

	vpdma_set_max_size(ctx->dev->vpdma, VPDMA_MAX_SIZE1, MAX_W, MAX_H);

	vpdma_add_out_dtd(list, width, stride, &rect, fmt, addr,
			  MAX_OUT_WIDTH_REG1, MAX_OUT_HEIGHT_REG1,
			      plane ? VPE_CHAN_CHROMA_OUT : VPE_CHAN_LUMA_OUT, 0);

	/* the geometry of the decoded frame, for the codec engine */
	dtd = (struct vpdma_dtd *)list->next - 1;
	dtd->client_attr0 = width;
	dtd->client_attr1 = height;
}

static void vpe_codec_run(struct vpe_ctx *ctx)
{
	struct vpe_dev *dev = ctx->dev;
	struct vb2_v4l2_buffer *src_vb;
	struct vb2_buffer *vb;
	struct vpdma_desc_list *list = &ctx->desc_list;
	dma_addr_t src_dma, dst_dma;
	u32 width, height, lstride, cstride, size, coded_size;

	src_vb = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	if (!src_vb) {
		vpe_err(dev, "no source buffer for the codec\n");
		goto err;
	}
	ctx->src_vbs[0] = src_vb;

	/*
	 * The user marks the last buffer of the bitstream with
	 * V4L2_BUF_FLAG_LAST: when this frame comes out, the stream has
	 * ended and the user has to be told (see vpe_maybe_eos()).
	 */
	if (src_vb->flags & V4L2_BUF_FLAG_LAST)
		ctx->eos = true;

	ctx->dst_vb = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	if (!ctx->dst_vb) {
		vpe_err(dev, "no destination buffer for the codec\n");
		goto err;
	}

	vb = &src_vb->vb2_buf;
	coded_size = vb2_get_plane_payload(vb, 0);
	if (!coded_size || coded_size > HDX_CODEC_MAX_FRAME_SIZE) {
		vpe_err(dev, "bad size of the compressed frame: %u\n",
			coded_size);
		goto err;
	}

	src_dma = vb2_dma_contig_plane_dma_addr(vb, 0);
	if (!src_dma) {
		vpe_err(dev, "no DMA address for the compressed frame\n");
		goto err;
	}

	vb = &ctx->dst_vb->vb2_buf;
	dst_dma = vb2_dma_contig_plane_dma_addr(vb, VPE_LUMA);
	if (!dst_dma) {
		vpe_err(dev, "no DMA address for the decoded frame\n");
		goto err;
	}

	vpe_codec_layout(ctx, &width, &height, &lstride, &cstride, &size);

	/*
	 * The queue of capture announces the NV12 con sus dos planos (vease
	 * vpe_codec_nv12_mplane()): cada plano tiene su propia asignacion y
	 * su propio stride, asi que el frame se copia del SDRAM del DSP a
	 * los dos planos por separado.
	 */
	if (vb->num_planes != 2 ||
	    lstride * height > vb2_plane_size(vb, VPE_LUMA) ||
	    cstride * (height / 2) > vb2_plane_size(vb, VPE_CHROMA)) {
		vpe_err(dev, "the decoded frame does not fit in the buffer\n");
		goto err;
	}

	/*
	 * 1. copy the compressed frame to the SDRAM of the DSP (the "trap
	 *    word" path: the host cannot write that memory with a plain
	 *    store, it is the memory of the DSP).
	 */
	hdx_dsp_write(dev, src_dma, HDX_DSP_RAM_INPUT_BASE, coded_size);

	/* 2. program the descriptor list of the decode job */
	vpdma_reset_desc_list(list);

	vpdma_add_codec_in_dtd(list, ctx->q_data[Q_DATA_SRC].fmt->vpdma_fmt[0],
			       HDX_DSP_RAM_INPUT_BASE, coded_size,
				   VPE_CHAN_CODEC_IN);

	vpe_codec_add_out_dtd(ctx, 0, HDX_DSP_RAM_OUTPUT_BASE,
			      width, height, lstride);
	vpe_codec_add_out_dtd(ctx, 1, HDX_DSP_RAM_OUTPUT_BASE + lstride * height,
			      width, height / 2, cstride);

	vpdma_add_sync_on_channel_ctd(list, VPE_CHAN_CODEC_IN);
	vpdma_add_sync_on_channel_ctd(list, VPE_CHAN_LUMA_OUT);
	vpdma_add_sync_on_channel_ctd(list, VPE_CHAN_CHROMA_OUT);

	/*
	 * The geometry of the decoded frame has to be known before the
	 * doorbell: the interrupt of the device can arrive as soon as the
	 * list is submitted.
	 */
	ctx->codec.coded_size = coded_size;
	ctx->codec.width = width;
	ctx->codec.height = height;
	ctx->codec.lstride = lstride;
	ctx->codec.cstride = cstride;
	ctx->codec.lsize = lstride * height;
	ctx->codec.csize = cstride * (height / 2);
	ctx->codec.size = size;

	enable_irqs(ctx);

	/* 3. ring the doorbell of the VPDMA: the engine starts the job */
	vpdma_map_desc_buf(dev->vpdma, &list->buf);
	vpdma_submit_descs(dev->vpdma, list, 0);

	return;

err:
	if (ctx->dst_vb) {
		v4l2_m2m_buf_done(ctx->dst_vb, VB2_BUF_STATE_ERROR);
		ctx->dst_vb = NULL;
	}
	if (ctx->src_vbs[0]) {
		v4l2_m2m_buf_done(ctx->src_vbs[0], VB2_BUF_STATE_ERROR);
		ctx->src_vbs[0] = NULL;
	}
	v4l2_m2m_job_finish(dev->m2m_dev, ctx->fh.m2m_ctx);
}

/*
 * Deliver the decoded frame to the capture node of the cameras.
 *
 * The frames that the codec produces are the frames of the cameras: in the
 * real hardware the DSP takes them out of the FPGA (the crossbar of the
 * Knute) and the VPDMA writes them in the memory of the SoC, which is
 * where the capture node of V4L2 picks them up.  The node owns the memory
 * and publishes the frames to the user, so the codec only has to write the
 * image in the buffer that the node gives it.
 *
 * The call is made from the handler of the interrupt of the device, so it
 * cannot sleep: the interface of the capture node is prepared for that
 * (drivers/media/platform/hdx/hdx-vcap.h).
 */
static void vpe_codec_deliver(struct vpe_ctx *ctx)
{
	struct vpe_dev *dev = ctx->dev;
	struct hdx_vcap_frame *frame;
	u32 size = ctx->codec.size;

	/* there is no capture node (its module may not be loaded) */
	if (!dev->vcap)
		return;

	frame = hdx_vcap_frame_acquire(dev->vcap);
	if (!frame)
		return;		/* no free buffer: the frame is dropped */

	/* the frame does not fit in the buffer of the capture node */
	if (size > frame->size) {
		dev_warn(dev->v4l2_dev.dev,
			 "the frame of %u bytes does not fit in the buffer of the capture node (%u bytes)\n",
			 size, frame->size);
		hdx_vcap_frame_error(frame);
		return;
	}

	/*
	 * The copy from the SDRAM of the DSP to the buffer of the capture
	 * node, with the "trap word" path: in the real hardware it is the
	 * VPDMA that writes the frame in the memory of the SoC.
	 */
	hdx_dsp_read(dev, HDX_DSP_RAM_OUTPUT_BASE, frame->addr, size);

	frame->width = ctx->codec.width;
	frame->height = ctx->codec.height;
	frame->bytes = size;

	hdx_vcap_frame_done(frame);
}

/*
 * The codec engine has finished: copy the decoded frame from the SDRAM of
 * the DSP to the buffer of the user and complete both buffers.
 */
static void vpe_codec_complete(struct vpe_ctx *ctx)
{
	struct vpe_dev *dev = ctx->dev;
	struct vb2_buffer *vb = &ctx->dst_vb->vb2_buf;
	dma_addr_t dst_dma;

	/*
	 * The copy back, through the "trap word" path: el motor de copia del
	 * dispositivo mueve los bytes, la CPU no toca ninguno.  El frame
	 * decoded esta en el SDRAM del DSP con el plano de luma seguido del
	 * de croma, y el buffer del usuario tiene un plano por cada uno.
	 */
	dst_dma = vb2_dma_contig_plane_dma_addr(vb, VPE_LUMA);
	if (dst_dma) {
		hdx_dsp_read(dev, HDX_DSP_RAM_OUTPUT_BASE, dst_dma,
			     ctx->codec.lsize);
		vb2_set_plane_payload(vb, VPE_LUMA, ctx->codec.lsize);
	}

	dst_dma = vb2_dma_contig_plane_dma_addr(vb, VPE_CHROMA);
	if (dst_dma) {
		hdx_dsp_read(dev,
			     HDX_DSP_RAM_OUTPUT_BASE + ctx->codec.lsize,
			     dst_dma, ctx->codec.csize);
		vb2_set_plane_payload(vb, VPE_CHROMA, ctx->codec.csize);
	}

	/*
	 * The same frame, delivered to the buffer of scanout: the copy is
	 * done by the engine of the device too, so the pixels never go
	 * through the CPU.
	 */
	ti_davinci_hd_vpe_frame(dev, 0, ctx->codec.size, ctx->codec.width,
				ctx->codec.height,
				 ctx->q_data[Q_DATA_DST].fmt->fourcc);

	vpe_codec_deliver(ctx);
}

/* ---------------------------------------------------------------------- */
/* The capture of the cameras                                              */
/* ---------------------------------------------------------------------- */

/*
 * The frames of the cameras do not pass through the CPU in the real
 * hardware: the signal goes from the camera to the THS7303, to the
 * ADV7401, to the crossbar of the Knute and from there to the input port
 * of the DaVinci, whose VPDMA writes the frame in the memory of the SoC,
 * which is where the capture node of V4L2 picks it up.
 *
 * The VPDMA of this DaVinci only addresses the SDRAM of the DSP, so the
 * frame travels in two steps: the VPDMA leaves it in the SDRAM of the DSP
 * and the driver copies it to the buffer of the capture node with the
 * "trap word" path (the same one that the codec uses).
 *
 * The job is programmed in the list 1 of the VPDMA (the m2m uses the list
 * 0), so the capture of the cameras and the m2m do not step on each other.
 */

/* The list of the VPDMA that the capture of the cameras uses. */
#define HDX_VPE_CAPTURE_LIST	1

/* How long the driver waits for the interrupt of the device, in ms. */
#define HDX_VPE_CAPTURE_TIMEOUT	1000

/* The period of the frames of the cameras, in milliseconds (25 fps). */
#define HDX_VPE_CAPTURE_PERIOD	40

/* The geometry of the frame of the camera. */
static void vpe_capture_layout(struct vpe_dev *dev, u32 width, u32 height)
{
	dev->capture_width = width;
	dev->capture_height = height;
	dev->capture_lstride = ALIGN(width, VPDMA_STRIDE_ALIGN);
	/*
	 * The chroma is interleaved (the image of the node is NV12): a
	 * chroma line is as long as a luma line.
	 */
	dev->capture_cstride = ALIGN(width, VPDMA_STRIDE_ALIGN);
	dev->capture_size = dev->capture_lstride * height +
			    dev->capture_cstride * (height / 2);
}

/*
 * Program the list of descriptors of the capture job: the video of the
 * camera comes in through the input port of the DaVinci and the VPDMA
 * writes it in the SDRAM of the DSP.
 */
static void vpe_capture_program(struct vpe_dev *dev)
{
	struct vpdma_desc_list *list = &dev->capture_list;
	struct v4l2_rect rect = {
		.left = 0,
		.top = 0,
		.width = dev->capture_width,
		.height = dev->capture_height,
	};
	u32 width = dev->capture_width;
	u32 height = dev->capture_height;
	struct vpdma_dtd *dtd;

	vpdma_reset_desc_list(list);

	vpdma_set_max_size(dev->vpdma, VPDMA_MAX_SIZE1, MAX_W, MAX_H);

	/*
	 * The camera: the input port of the DaVinci.  The geometry of the
	 * video travels in the client attributes of the descriptor (an
	 * extension of this port, the same one that the codec path uses
	 * for the geometry of the decoded frame).
	 */
	vpdma_add_in_dtd(list, width, dev->capture_lstride, &rect,
			 &vpdma_yuv_fmts[VPDMA_DATA_FMT_Y420],
			     HDX_DSP_RAM_INPUT_BASE, VPE_CHAN_LUMA1_IN, 0, 0,
			     width, height, 0, 0);
	dtd = (struct vpdma_dtd *)list->next - 1;
	dtd->client_attr0 = width;
	dtd->client_attr1 = height;

	/* the luma plane of the frame */
	vpdma_add_out_dtd(list, width, dev->capture_lstride, &rect,
			  &vpdma_yuv_fmts[VPDMA_DATA_FMT_Y420],
			      HDX_DSP_RAM_OUTPUT_BASE,
			      MAX_OUT_WIDTH_REG1, MAX_OUT_HEIGHT_REG1,
			      VPE_CHAN_LUMA_OUT, 0);
	dtd = (struct vpdma_dtd *)list->next - 1;
	dtd->client_attr0 = width;
	dtd->client_attr1 = height;

	/*
	 * The chroma plane of the frame.  The format "C420" is the
	 * interleaved one, and the descriptor halves the height by itself.
	 */
	vpdma_add_out_dtd(list, width, dev->capture_cstride, &rect,
			  &vpdma_yuv_fmts[VPDMA_DATA_FMT_C420],
			      HDX_DSP_RAM_OUTPUT_BASE +
			      dev->capture_lstride * height,
			      MAX_OUT_WIDTH_REG1, MAX_OUT_HEIGHT_REG1,
			      VPE_CHAN_CHROMA_OUT, 0);
	dtd = (struct vpdma_dtd *)list->next - 1;
	dtd->client_attr0 = width;
	dtd->client_attr1 = height / 2;

	vpdma_add_sync_on_channel_ctd(list, VPE_CHAN_LUMA1_IN);
	vpdma_add_sync_on_channel_ctd(list, VPE_CHAN_LUMA_OUT);
	vpdma_add_sync_on_channel_ctd(list, VPE_CHAN_CHROMA_OUT);
}

/* The interrupts of the device for the capture of the cameras. */
static void vpe_capture_enable_irqs(struct vpe_dev *dev)
{
	write_reg(dev, VPE_INT0_ENABLE0_SET, VPE_INT0_LIST1_COMPLETE);
	vpdma_enable_list_complete_irq(dev->vpdma, 0,
				       HDX_VPE_CAPTURE_LIST, true);
}

static void vpe_capture_disable_irqs(struct vpe_dev *dev)
{
	write_reg(dev, VPE_INT0_ENABLE0_CLR, VPE_INT0_LIST1_COMPLETE);
	vpdma_enable_list_complete_irq(dev->vpdma, 0,
				       HDX_VPE_CAPTURE_LIST, false);
}

/*
 * Copy the frame that the VPDMA left in the SDRAM of the DSP to the
 * buffer of the capture node and publish it.
 */
static void vpe_capture_publish(struct vpe_dev *dev)
{
	struct hdx_vcap_frame *frame;

	if (!dev->vcap)
		return;

	frame = hdx_vcap_frame_acquire(dev->vcap);
	if (!frame)
		return;		/* no free buffer: the frame is dropped */

	if (dev->capture_size > frame->size) {
		dev_warn(dev->v4l2_dev.dev,
			 "the frame of %u bytes does not fit in the buffer of the capture node (%u bytes)\n",
			 dev->capture_size, frame->size);
		hdx_vcap_frame_error(frame);
		return;
	}

	/* the copy from the SDRAM of the DSP, with the "trap word" path */
	hdx_dsp_read(dev, HDX_DSP_RAM_OUTPUT_BASE, frame->addr,
		     dev->capture_size);

	frame->width = dev->capture_width;
	frame->height = dev->capture_height;
	frame->bytes = dev->capture_size;

	hdx_vcap_frame_done(frame);
}

/*
 * The work of the capture: it programs a job, waits for the interrupt of
 * the device, hands the frame to the capture node and starts the next
 * one.
 */
static void vpe_capture_work(struct work_struct *work)
{
	struct vpe_dev *dev = container_of(work, struct vpe_dev, capture_work);

	while (READ_ONCE(dev->capture_running)) {
		int ret;

		WRITE_ONCE(dev->capture_done, false);

		vpe_capture_program(dev);

		ret = vpdma_map_desc_buf(dev->vpdma, &dev->capture_list.buf);
		if (ret)
			break;

		vpe_capture_enable_irqs(dev);
		ret = vpdma_submit_descs(dev->vpdma, &dev->capture_list,
					 HDX_VPE_CAPTURE_LIST);
		if (ret) {
			vpdma_unmap_desc_buf(dev->vpdma,
					     &dev->capture_list.buf);
			dev_warn(dev->v4l2_dev.dev,
				 "the VPDMA did not take the list of the capture: %d\n",
				 ret);
			break;
		}

		/* wait for the interrupt of the device */
		ret = wait_event_interruptible_timeout(dev->capture_wait,
						       READ_ONCE(dev->capture_done) ||
			!READ_ONCE(dev->capture_running),
			msecs_to_jiffies(HDX_VPE_CAPTURE_TIMEOUT));
		if (!READ_ONCE(dev->capture_running))
			break;
		if (!ret || !READ_ONCE(dev->capture_done)) {
			dev_warn(dev->v4l2_dev.dev,
				 "the device did not answer the capture of the cameras\n");
			break;
		}

		vpe_capture_disable_irqs(dev);
		vpdma_unmap_desc_buf(dev->vpdma, &dev->capture_list.buf);
		vpdma_reset_desc_list(&dev->capture_list);

		vpe_capture_publish(dev);

		/* the cameras send 25 frames per second */
		msleep(HDX_VPE_CAPTURE_PERIOD);
	}

	vpe_capture_disable_irqs(dev);
	if (dev->capture_list.buf.mapped)
		vpdma_unmap_desc_buf(dev->vpdma, &dev->capture_list.buf);
}

/*
 * The producer of the frames of the capture node: the node of V4L2 tells
 * the codec when the user starts and stops the stream.
 */
static void vpe_capture_start(void *priv, u32 width, u32 height)
{
	struct vpe_dev *dev = priv;

	mutex_lock(&dev->capture_lock);
	if (!dev->capture_running) {
		vpe_capture_layout(dev, width, height);
		WRITE_ONCE(dev->capture_running, true);
		queue_work(dev->capture_wq, &dev->capture_work);
	}
	mutex_unlock(&dev->capture_lock);
}

static void vpe_capture_stop(void *priv)
{
	struct vpe_dev *dev = priv;

	mutex_lock(&dev->capture_lock);
	WRITE_ONCE(dev->capture_running, false);
	mutex_unlock(&dev->capture_lock);

	/* the work may be waiting for the interrupt of the device */
	wake_up(&dev->capture_wait);
	cancel_work_sync(&dev->capture_work);
}

/* The producer of the capture node of the cameras. */
static const struct hdx_vcap_producer vpe_capture_producer = {
	.start = vpe_capture_start,
	.stop = vpe_capture_stop,
};

/* device_run() - prepares and starts the device
 *
 * This function is only called when both the source and destination
 * buffers are in place.
 */
static void device_run(void *priv)
{
	struct vpe_ctx *ctx = priv;
	struct sc_data *sc = ctx->dev->sc;
	struct vpe_q_data *d_q_data = &ctx->q_data[Q_DATA_DST];
	struct vpe_q_data *s_q_data = &ctx->q_data[Q_DATA_SRC];
	const struct v4l2_format_info *d_finfo;

	/*
	 * The codec path: the source is a compressed frame, the engine of
	 * the DaVinci-HD decodes it.  It does not go through the scaler.
	 */
	if (vpe_is_compressed(s_q_data->fmt)) {
		vpe_codec_run(ctx);
		return;
	}

	d_finfo = v4l2_format_info(d_q_data->fmt->fourcc);

	if (ctx->deinterlacing && s_q_data->flags & Q_IS_SEQ_XX &&
	    ctx->sequence % 2 == 0) {
		/* When using SEQ_XX type buffers, each buffer has two fields
		 * each buffer has two fields (top & bottom)
		 * Removing one buffer is actually getting two fields
		 * Alternate between two operations:-
		 * Even : consume one field but DO NOT REMOVE from queue
		 * Odd : consume other field and REMOVE from queue
		 */
		ctx->src_vbs[0] = v4l2_m2m_next_src_buf(ctx->fh.m2m_ctx);
		WARN_ON(!ctx->src_vbs[0]);
	} else {
		ctx->src_vbs[0] = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		WARN_ON(!ctx->src_vbs[0]);
	}

	ctx->dst_vb = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	WARN_ON(!ctx->dst_vb);

	if (ctx->deinterlacing) {
		if (!ctx->src_vbs[2]) {
			ctx->src_vbs[2] = ctx->src_vbs[0];
			WARN_ON(!ctx->src_vbs[2]);
			ctx->src_vbs[1] = ctx->src_vbs[0];
			WARN_ON(!ctx->src_vbs[1]);
		}

		/*
		 * we have output the first 2 frames through line average, we
		 * now switch to EDI de-interlacer
		 */
		if (ctx->sequence == 2)
			config_edi_input_mode(ctx, 0x3); /* EDI (Y + UV) */
	}

	/* config descriptors */
	if (ctx->dev->loaded_mmrs != ctx->mmr_adb.dma_addr || ctx->load_mmrs) {
		vpdma_map_desc_buf(ctx->dev->vpdma, &ctx->mmr_adb);
		vpdma_add_cfd_adb(&ctx->desc_list, CFD_MMR_CLIENT, &ctx->mmr_adb);

		set_line_modes(ctx);

		ctx->dev->loaded_mmrs = ctx->mmr_adb.dma_addr;
		ctx->load_mmrs = false;
	}

	if (sc->loaded_coeff_h != ctx->sc_coeff_h.dma_addr ||
	    sc->load_coeff_h) {
		vpdma_map_desc_buf(ctx->dev->vpdma, &ctx->sc_coeff_h);
		vpdma_add_cfd_block(&ctx->desc_list, CFD_SC_CLIENT,
				    &ctx->sc_coeff_h, 0);

		sc->loaded_coeff_h = ctx->sc_coeff_h.dma_addr;
		sc->load_coeff_h = false;
	}

	if (sc->loaded_coeff_v != ctx->sc_coeff_v.dma_addr ||
	    sc->load_coeff_v) {
		vpdma_map_desc_buf(ctx->dev->vpdma, &ctx->sc_coeff_v);
		vpdma_add_cfd_block(&ctx->desc_list, CFD_SC_CLIENT,
				    &ctx->sc_coeff_v, SC_COEF_SRAM_SIZE >> 4);

		sc->loaded_coeff_v = ctx->sc_coeff_v.dma_addr;
		sc->load_coeff_v = false;
	}

	/* output data descriptors */
	if (ctx->deinterlacing)
		add_out_dtd(ctx, VPE_PORT_MV_OUT);

	if (v4l2_is_format_rgb(d_finfo)) {
		add_out_dtd(ctx, VPE_PORT_RGB_OUT);
	} else {
		add_out_dtd(ctx, VPE_PORT_LUMA_OUT);
		if (d_q_data->fmt->coplanar)
			add_out_dtd(ctx, VPE_PORT_CHROMA_OUT);
	}

	/* input data descriptors */
	if (ctx->deinterlacing) {
		add_in_dtd(ctx, VPE_PORT_LUMA3_IN);
		add_in_dtd(ctx, VPE_PORT_CHROMA3_IN);

		add_in_dtd(ctx, VPE_PORT_LUMA2_IN);
		add_in_dtd(ctx, VPE_PORT_CHROMA2_IN);
	}

	add_in_dtd(ctx, VPE_PORT_LUMA1_IN);
	add_in_dtd(ctx, VPE_PORT_CHROMA1_IN);

	if (ctx->deinterlacing)
		add_in_dtd(ctx, VPE_PORT_MV_IN);

	/* sync on channel control descriptors for input ports */
	vpdma_add_sync_on_channel_ctd(&ctx->desc_list, VPE_CHAN_LUMA1_IN);
	vpdma_add_sync_on_channel_ctd(&ctx->desc_list, VPE_CHAN_CHROMA1_IN);

	if (ctx->deinterlacing) {
		vpdma_add_sync_on_channel_ctd(&ctx->desc_list,
					      VPE_CHAN_LUMA2_IN);
		vpdma_add_sync_on_channel_ctd(&ctx->desc_list,
					      VPE_CHAN_CHROMA2_IN);

		vpdma_add_sync_on_channel_ctd(&ctx->desc_list,
					      VPE_CHAN_LUMA3_IN);
		vpdma_add_sync_on_channel_ctd(&ctx->desc_list,
					      VPE_CHAN_CHROMA3_IN);

		vpdma_add_sync_on_channel_ctd(&ctx->desc_list, VPE_CHAN_MV_IN);
	}

	/* sync on channel control descriptors for output ports */
	if (v4l2_is_format_rgb(d_finfo)) {
		vpdma_add_sync_on_channel_ctd(&ctx->desc_list,
					      VPE_CHAN_RGB_OUT);
	} else {
		vpdma_add_sync_on_channel_ctd(&ctx->desc_list,
					      VPE_CHAN_LUMA_OUT);
		if (d_q_data->fmt->coplanar)
			vpdma_add_sync_on_channel_ctd(&ctx->desc_list,
						      VPE_CHAN_CHROMA_OUT);
	}

	if (ctx->deinterlacing)
		vpdma_add_sync_on_channel_ctd(&ctx->desc_list, VPE_CHAN_MV_OUT);

	enable_irqs(ctx);

	vpdma_map_desc_buf(ctx->dev->vpdma, &ctx->desc_list.buf);
	vpdma_submit_descs(ctx->dev->vpdma, &ctx->desc_list, 0);
}

static void dei_error(struct vpe_ctx *ctx)
{
	dev_warn(ctx->dev->v4l2_dev.dev,
		 "received DEI error interrupt\n");
}

static void ds1_uv_error(struct vpe_ctx *ctx)
{
	dev_warn(ctx->dev->v4l2_dev.dev,
		 "received downsampler error interrupt\n");
}

/*
 * The end of the stream.
 *
 * The user has to know that there are no more frames, and V4L2 has an event
 * for that: V4L2_EVENT_EOS.  Without it the user waits for a frame that is
 * never going to arrive (that is what happened with the wrapper of the m2m
 * of ffmpeg: it decoded all the frames and then hung, waiting for the last
 * one).
 *
 * The event is sent when the driver has no more work:
 *
 *  - the user has stopped the decoding (VIDIOC_DECODER_CMD with
 *    V4L2_DEC_CMD_STOP: that is what the wrapper of ffmpeg does when the
 *    file ends) or has marked the last buffer of the bitstream with
 *    V4L2_BUF_FLAG_LAST, and
 *  - the last frame has been delivered to the user, and
 *  - there is no more bitstream queued.
 */
static void vpe_maybe_eos(struct vpe_ctx *ctx)
{
	struct v4l2_event event = { .type = V4L2_EVENT_EOS };

	if (!ctx->eos || ctx->eos_sent)
		return;

	/* there is a frame in flight: the event goes when it comes out */
	if (ctx->dst_vb)
		return;

	/* there is more bitstream queued: it has to be decoded first */
	if (v4l2_m2m_num_src_bufs_ready(ctx->fh.m2m_ctx))
		return;

	ctx->eos_sent = true;
	v4l2_event_queue_fh(&ctx->fh, &event);
}

/*
 * The interrupt line of the DaVinci-HD is a level triggered INTx of the
 * PCI bus, and on the board of the HDX all the INTx lines of the PCI
 * hierarchy end up in the same vector of the IPIC (22).  The line is
 * therefore shared with the other PCI devices of the board and the driver
 * has to acknowledge the interrupt *before* doing the work: if the status
 * registers are not cleared, the level never goes down, the board resets
 * by watchdog (docs/hdx-fisico/catalogo/09-interrupciones-qemu.md §6) and
 * the line storms.
 *
 * The work is done in the hard handler (and not in the thread of a
 * threaded interrupt) because the driver of the IPIC of the MPC83xx only
 * calls the hard handler of a vector.  The interrupt has already been
 * acknowledged when the work starts, so the level of the line is low
 * meanwhile and there is no storm.
 */
static irqreturn_t vpe_irq(int irq_vpe, void *data)
{
	struct vpe_dev *dev = (struct vpe_dev *)data;
	struct vpe_ctx *ctx;
	struct vpe_q_data *d_q_data;
	struct vb2_v4l2_buffer *s_vb, *d_vb;
	unsigned long flags;
	u32 irqst0, irqst1;
	bool list_complete = false;

	irqst0 = read_reg(dev, VPE_INT0_STATUS0);
	irqst1 = read_reg(dev, VPE_INT0_STATUS1);

	if (!irqst0 && !irqst1)
		return IRQ_NONE;	/* not for us: the line is shared */

	/* acknowledge: clear the status of the VPE ... */
	if (irqst0)
		write_reg(dev, VPE_INT0_STATUS0_CLR, irqst0);
	if (irqst1)
		write_reg(dev, VPE_INT0_STATUS1_CLR, irqst1);

	/* ... and the status of the list of the VPDMA ... */
	if (irqst0 & VPE_INT0_LIST1_COMPLETE)
		vpdma_clear_list_stat(dev->vpdma, 0, HDX_VPE_CAPTURE_LIST);
	else
		vpdma_clear_list_stat(dev->vpdma, 0, 0);

	/* ... and tell the hardware that we are done with the interrupt */
	write_reg(dev, VPE_INTC_EOI, 1);

	/*
	 * The capture of the cameras is not tied to an m2m context: the
	 * one that asks for the frames is the capture node of V4L2.  Its
	 * work is waiting for this interrupt.
	 */
	if (irqst0 & VPE_INT0_LIST1_COMPLETE) {
		WRITE_ONCE(dev->capture_done, true);
		wake_up(&dev->capture_wait);
		goto handled;
	}

	ctx = v4l2_m2m_get_curr_priv(dev->m2m_dev);
	if (!ctx) {
		vpe_err(dev, "instance released before end of transaction\n");
		goto handled;
	}

	if (irqst1) {
		if (irqst1 & VPE_DEI_ERROR_INT) {
			irqst1 &= ~VPE_DEI_ERROR_INT;
			dei_error(ctx);
		}
		if (irqst1 & VPE_DS1_UV_ERROR_INT) {
			irqst1 &= ~VPE_DS1_UV_ERROR_INT;
			ds1_uv_error(ctx);
		}
	}

	if (irqst0) {
		if (irqst0 & VPE_INT0_LIST0_COMPLETE)
			list_complete = true;
		/*
		 * The "notify" bit of the list is raised by the hardware
		 * with every descriptor that asks for it (the upstream
		 * driver always sets it); it is not an error.
		 */
		irqst0 &= ~(VPE_INT0_LIST0_COMPLETE | VPE_INT0_LIST0_NOTIFY);
	}

	if (irqst0 | irqst1) {
		dev_warn(dev->v4l2_dev.dev, "Unexpected interrupt: INT0_STATUS0 = 0x%08x, INT0_STATUS1 = 0x%08x\n",
			 irqst0, irqst1);
	}

	/*
	 * Setup next operation only when list complete IRQ occurs
	 * otherwise, skip the following code
	 */
	if (!list_complete)
		goto handled;

	disable_irqs(ctx);

	vpdma_unmap_desc_buf(dev->vpdma, &ctx->desc_list.buf);
	vpdma_unmap_desc_buf(dev->vpdma, &ctx->mmr_adb);
	vpdma_unmap_desc_buf(dev->vpdma, &ctx->sc_coeff_h);
	vpdma_unmap_desc_buf(dev->vpdma, &ctx->sc_coeff_v);

	vpdma_reset_desc_list(&ctx->desc_list);

	/* the previous dst mv buffer becomes the next src mv buffer */
	ctx->src_mv_buf_selector = !ctx->src_mv_buf_selector;

	s_vb = ctx->src_vbs[0];
	d_vb = ctx->dst_vb;

	/*
	 * The codec path: the decoded frame is in the SDRAM of the DSP, it
	 * has to be copied to the buffer of the user.
	 */
	if (vpe_is_compressed(ctx->q_data[Q_DATA_SRC].fmt))
		vpe_codec_complete(ctx);

	d_vb->flags = s_vb->flags;

	/*
	 * The timestamp of the frame: the one of the bitstream, que es lo que
	 * dice V4L2_BUF_FLAG_TIMESTAMP_COPY.  Si el usuario no ha puesto
	 * ninguno (un stream sin timestamps, como un H.264 elemental, que es
	 * lo que da el demultiplexador en bruto), se pone el del reloj
	 * monotonico: si no, todos los frames salen con el mismo timestamp
	 * y el usuario los descarta como duplicados (el sincronizador de
	 * ffmpeg los deja pasar solo el primero).
	 */
	if (s_vb->vb2_buf.timestamp)
		d_vb->vb2_buf.timestamp = s_vb->vb2_buf.timestamp;
	else
		d_vb->vb2_buf.timestamp = ktime_get_ns();

	if (s_vb->flags & V4L2_BUF_FLAG_TIMECODE)
		d_vb->timecode = s_vb->timecode;

	d_vb->sequence = ctx->sequence;
	s_vb->sequence = ctx->sequence;

	d_q_data = &ctx->q_data[Q_DATA_DST];
	if (d_q_data->flags & Q_IS_INTERLACED) {
		d_vb->field = ctx->field;
		if (ctx->field == V4L2_FIELD_BOTTOM) {
			ctx->sequence++;
			ctx->field = V4L2_FIELD_TOP;
		} else {
			WARN_ON(ctx->field != V4L2_FIELD_TOP);
			ctx->field = V4L2_FIELD_BOTTOM;
		}
	} else {
		d_vb->field = V4L2_FIELD_NONE;
		ctx->sequence++;
	}

	if (ctx->deinterlacing) {
		/*
		 * Allow source buffer to be dequeued only if it won't be used
		 * in the next iteration. All vbs are initialized to first
		 * buffer and we are shifting buffers every iteration, for the
		 * first two iterations, no buffer will be dequeued.
		 * This ensures that driver will keep (n-2)th (n-1)th and (n)th
		 * field when deinterlacing is enabled
		 */
		if (ctx->src_vbs[2] != ctx->src_vbs[1])
			s_vb = ctx->src_vbs[2];
		else
			s_vb = NULL;
	}

	spin_lock_irqsave(&dev->lock, flags);

	if (s_vb)
		v4l2_m2m_buf_done(s_vb, VB2_BUF_STATE_DONE);

	v4l2_m2m_buf_done(d_vb, VB2_BUF_STATE_DONE);

	spin_unlock_irqrestore(&dev->lock, flags);

	if (ctx->deinterlacing) {
		ctx->src_vbs[2] = ctx->src_vbs[1];
		ctx->src_vbs[1] = ctx->src_vbs[0];
	}

	/*
	 * Since the vb2_buf_done has already been called for these
	 * buffers we can now NULL them out so that we won't try to clean
	 * out stray pointers later on.
	 */
	ctx->src_vbs[0] = NULL;
	ctx->dst_vb = NULL;

	if (ctx->aborting)
		goto finished;

	/*
	 * The codec path is stateless: one compressed frame in, one decoded
	 * frame out.  There is no batching.
	 */
	if (vpe_is_compressed(ctx->q_data[Q_DATA_SRC].fmt))
		goto finished;

	ctx->bufs_completed++;
	if (ctx->bufs_completed < ctx->bufs_per_job && job_ready(ctx)) {
		device_run(ctx);
		goto handled;
	}

finished:
	vpe_dbg(ctx->dev, "finishing transaction\n");
	ctx->bufs_completed = 0;
	v4l2_m2m_job_finish(dev->m2m_dev, ctx->fh.m2m_ctx);

	/*
	 * If the stream has ended, the user is waiting for the event that
	 * says so (see vpe_maybe_eos()).
	 */
	vpe_maybe_eos(ctx);
handled:
	return IRQ_HANDLED;
}

/*
 * video ioctls
 */
static int vpe_querycap(struct file *file, void *priv,
			struct v4l2_capability *cap)
{
	struct vpe_dev *dev = video_drvdata(file);

	strscpy(cap->driver, VPE_MODULE_NAME, sizeof(cap->driver));
	strscpy(cap->card, "DaVinci-HD video accelerator", sizeof(cap->card));
	snprintf(cap->bus_info, sizeof(cap->bus_info), "PCI:%s",
		 pci_name(dev->pci_dev));

	/*
	 * The node has the two queues of a memory-to-memory codec: the
	 * output queue carries the compressed frames and the capture queue
	 * the decoded ones.  Announcing the capabilities of both queues is
	 * what the user space (the wrapper of ffmpeg, v4l2-ctl) looks at
	 * before it touches anything.
	 */
	cap->capabilities |= V4L2_CAP_VIDEO_CAPTURE_MPLANE |
			     V4L2_CAP_VIDEO_OUTPUT_MPLANE;

	return 0;
}

/*
 * The stateless codec: the user space tells the driver when the stream
 * starts, stops or is flushed.
 *
 * The generic implementation of the framework
 * (v4l2_m2m_ioctl_stateless_decoder_cmd) only answers V4L2_DEC_CMD_FLUSH,
 * but the wrapper of ffmpeg for the H.264 (h264_v4l2m2m) starts and stops
 * the decoding with VIDIOC_DECODER_CMD, so the driver has to answer those
 * two commands as well.
 *
 * The STOP is also the way the user space says "there are no more frames":
 * when the driver has delivered the last one it sends the event of the end
 * of the stream (V4L2_EVENT_EOS), so that the user does not wait for a
 * frame that is never going to arrive.
 */
static int vpe_decoder_cmd(struct file *file, void *priv,
			   struct v4l2_decoder_cmd *cmd)
{
	struct vpe_ctx *ctx = file->private_data;

	switch (cmd->cmd) {
	case V4L2_DEC_CMD_START:
		/* a new stream starts: the end of the previous one is over */
		ctx->eos = false;
		ctx->eos_sent = false;
		break;
	case V4L2_DEC_CMD_STOP:
		ctx->eos = true;
		vpe_maybe_eos(ctx);
		break;
	case V4L2_DEC_CMD_FLUSH:
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int vpe_try_decoder_cmd(struct file *file, void *priv,
			       struct v4l2_decoder_cmd *cmd)
{
	switch (cmd->cmd) {
	case V4L2_DEC_CMD_START:
	case V4L2_DEC_CMD_STOP:
	case V4L2_DEC_CMD_FLUSH:
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static int __enum_fmt(struct v4l2_fmtdesc *f, u32 type)
{
	int i, index;
	struct vpe_fmt *fmt = NULL;

	index = 0;
	for (i = 0; i < ARRAY_SIZE(vpe_formats); ++i) {
		if (vpe_formats[i].types & type) {
			if (index == f->index) {
				fmt = &vpe_formats[i];
				break;
			}
			index++;
		}
	}

	if (!fmt)
		return -EINVAL;

	f->pixelformat = fmt->fourcc;
	if (vpe_is_compressed(fmt))
		f->flags = V4L2_FMT_FLAG_COMPRESSED;
	return 0;
}

static int vpe_enum_fmt(struct file *file, void *priv,
			struct v4l2_fmtdesc *f)
{
	if (V4L2_TYPE_IS_OUTPUT(f->type))
		return __enum_fmt(f, VPE_FMT_TYPE_OUTPUT);

	return __enum_fmt(f, VPE_FMT_TYPE_CAPTURE);
}

static int vpe_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	struct vpe_ctx *ctx = file->private_data;
	struct vb2_queue *vq;
	struct vpe_q_data *q_data;

	vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	if (!vq)
		return -EINVAL;

	q_data = get_q_data(ctx, f->type);
	if (!q_data)
		return -EINVAL;

	*f = q_data->format;

	if (V4L2_TYPE_IS_CAPTURE(f->type)) {
		struct vpe_q_data *s_q_data;
		struct v4l2_pix_format_mplane *spix;

		/* get colorimetry from the source queue */
		s_q_data = get_q_data(ctx, V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE);
		spix = &s_q_data->format.fmt.pix_mp;

		pix->colorspace = spix->colorspace;
		pix->xfer_func = spix->xfer_func;
		pix->ycbcr_enc = spix->ycbcr_enc;
		pix->quantization = spix->quantization;
	}

	return 0;
}

static int __vpe_try_fmt(struct vpe_ctx *ctx, struct v4l2_format *f,
			 struct vpe_fmt *fmt, int type)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	struct v4l2_plane_pix_format *plane_fmt;
	unsigned int w_align;
	int i, depth, depth_bytes, height;
	unsigned int stride = 0;
	const struct v4l2_format_info *finfo;

	if (!fmt || !(fmt->types & type)) {
		vpe_dbg(ctx->dev, "Fourcc format (0x%08x) invalid.\n",
			pix->pixelformat);
		fmt = __find_format(V4L2_PIX_FMT_YUYV);
	}

	/*
	 * The compressed formats: the size of the frame is not known in
	 * advance (it is the size of the coded frame that the user puts in
	 * the buffer), so the size of the buffer is a fixed maximum and the
	 * geometry is the coded geometry of the stream.
	 */
	if (vpe_is_compressed(fmt)) {
		pix->field = V4L2_FIELD_NONE;
		pix->num_planes = 1;
		pix->pixelformat = fmt->fourcc;
		pix->width = clamp(pix->width, MIN_W, MAX_W);
		pix->height = clamp(pix->height, MIN_H, MAX_H);
		pix->colorspace = V4L2_COLORSPACE_REC709;
		pix->xfer_func = V4L2_XFER_FUNC_DEFAULT;
		pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
		pix->quantization = V4L2_QUANTIZATION_DEFAULT;
		pix->plane_fmt[0].bytesperline = 0;
		pix->plane_fmt[0].sizeimage = HDX_CODEC_MAX_FRAME_SIZE;
		return 0;
	}

	if (pix->field != V4L2_FIELD_NONE &&
	    pix->field != V4L2_FIELD_ALTERNATE &&
	    pix->field != V4L2_FIELD_SEQ_TB &&
	    pix->field != V4L2_FIELD_SEQ_BT)
		pix->field = V4L2_FIELD_NONE;

	depth = fmt->vpdma_fmt[VPE_LUMA]->depth;

	/*
	 * the line stride should 16 byte aligned for VPDMA to work, based on
	 * the bytes per pixel, figure out how much the width should be aligned
	 * to make sure line stride is 16 byte aligned
	 */
	depth_bytes = depth >> 3;

	if (depth_bytes == 3) {
		/*
		 * if bpp is 3(as in some RGB formats), the pixel width doesn't
		 * really help in ensuring line stride is 16 byte aligned
		 */
		w_align = 4;
	} else {
		/*
		 * for the remainder bpp(4, 2 and 1), the pixel width alignment
		 * can ensure a line stride alignment of 16 bytes. For example,
		 * if bpp is 2, then the line stride can be 16 byte aligned if
		 * the width is 8 byte aligned
		 */

		/*
		 * HACK: using order_base_2() here causes lots of asm output
		 * errors with smatch, on i386:
		 * ./arch/x86/include/asm/bitops.h:457:22:
		 *		 warning: asm output is not an lvalue
		 * Perhaps some gcc optimization is doing the wrong thing
		 * there.
		 * Let's get rid of them by doing the calculus on two steps
		 */
		w_align = roundup_pow_of_two(VPDMA_DESC_ALIGN / depth_bytes);
		w_align = ilog2(w_align);
	}

	v4l_bound_align_image(&pix->width, MIN_W, MAX_W, w_align,
			      &pix->height, MIN_H, MAX_H, H_ALIGN,
			      S_ALIGN);

	if (!pix->num_planes || pix->num_planes > 2)
		pix->num_planes = fmt->coplanar ? 2 : 1;
	else if (pix->num_planes > 1 && !fmt->coplanar)
		pix->num_planes = 1;

	/*
	 * In the codec mode the decoded frame is one single buffer: the luma
	 * plane followed by the chroma plane.  The reason is that the frame
	 * travels through the SDRAM of the DSP, where the two planes are
	 * contiguous.  It is announced with its two planes, each one with its
	 * own stride (see vpe_codec_nv12_mplane()).
	 */
	if (type == VPE_FMT_TYPE_CAPTURE &&
	    vpe_is_compressed(ctx->q_data[Q_DATA_SRC].fmt)) {
		vpe_codec_nv12_mplane(pix);
		return 0;
	}
	pix->pixelformat = fmt->fourcc;
	finfo = v4l2_format_info(fmt->fourcc);

	/*
	 * For the actual image parameters, we need to consider the field
	 * height of the image for SEQ_XX buffers.
	 */
	if (pix->field == V4L2_FIELD_SEQ_TB || pix->field == V4L2_FIELD_SEQ_BT)
		height = pix->height / 2;
	else
		height = pix->height;

	if (!pix->colorspace) {
		if (v4l2_is_format_rgb(finfo)) {
			pix->colorspace = V4L2_COLORSPACE_SRGB;
		} else {
			if (height > 1280)	/* HD */
				pix->colorspace = V4L2_COLORSPACE_REC709;
			else			/* SD */
				pix->colorspace = V4L2_COLORSPACE_SMPTE170M;
		}
	}

	for (i = 0; i < pix->num_planes; i++) {
		plane_fmt = &pix->plane_fmt[i];
		depth = fmt->vpdma_fmt[i]->depth;

		stride = (pix->width * fmt->vpdma_fmt[VPE_LUMA]->depth) >> 3;
		if (stride > plane_fmt->bytesperline)
			plane_fmt->bytesperline = stride;

		plane_fmt->bytesperline = clamp_t(u32, plane_fmt->bytesperline,
						  stride,
						  VPDMA_MAX_STRIDE);

		plane_fmt->bytesperline = ALIGN(plane_fmt->bytesperline,
						VPDMA_STRIDE_ALIGN);

		if (i == VPE_LUMA) {
			plane_fmt->sizeimage = pix->height *
					       plane_fmt->bytesperline;

			if (pix->num_planes == 1 && fmt->coplanar)
				plane_fmt->sizeimage += pix->height *
					plane_fmt->bytesperline *
					fmt->vpdma_fmt[VPE_CHROMA]->depth >> 3;

		} else { /* i == VIP_CHROMA */
			plane_fmt->sizeimage = (pix->height *
					       plane_fmt->bytesperline *
					       depth) >> 3;
		}
	}

	return 0;
}

static int vpe_try_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct vpe_ctx *ctx = file->private_data;
	struct vpe_fmt *fmt = find_format(f);

	if (V4L2_TYPE_IS_OUTPUT(f->type))
		return __vpe_try_fmt(ctx, f, fmt, VPE_FMT_TYPE_OUTPUT);
	else
		return __vpe_try_fmt(ctx, f, fmt, VPE_FMT_TYPE_CAPTURE);
}

static int __vpe_s_fmt(struct vpe_ctx *ctx, struct v4l2_format *f)
{
	struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;
	struct v4l2_pix_format_mplane *qpix;
	struct vpe_q_data *q_data;
	struct vb2_queue *vq;

	vq = v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type);
	if (!vq)
		return -EINVAL;

	if (vb2_is_busy(vq)) {
		vpe_err(ctx->dev, "queue busy\n");
		return -EBUSY;
	}

	q_data = get_q_data(ctx, f->type);
	if (!q_data)
		return -EINVAL;

	qpix = &q_data->format.fmt.pix_mp;
	q_data->fmt		= find_format(f);
	q_data->format = *f;

	q_data->c_rect.left	= 0;
	q_data->c_rect.top	= 0;
	q_data->c_rect.width	= pix->width;
	q_data->c_rect.height	= pix->height;

	if (qpix->field == V4L2_FIELD_ALTERNATE)
		q_data->flags |= Q_DATA_INTERLACED_ALTERNATE;
	else if (qpix->field == V4L2_FIELD_SEQ_TB)
		q_data->flags |= Q_DATA_INTERLACED_SEQ_TB;
	else if (qpix->field == V4L2_FIELD_SEQ_BT)
		q_data->flags |= Q_DATA_INTERLACED_SEQ_BT;
	else
		q_data->flags &= ~Q_IS_INTERLACED;

	/* the crop height is halved for the case of SEQ_XX buffers */
	if (q_data->flags & Q_IS_SEQ_XX)
		q_data->c_rect.height /= 2;

	vpe_dbg(ctx->dev, "Setting format for type %d, wxh: %dx%d, fmt: %d bpl_y %d",
		f->type, pix->width, pix->height, pix->pixelformat,
		pix->plane_fmt[0].bytesperline);
	if (pix->num_planes == 2)
		vpe_dbg(ctx->dev, " bpl_uv %d\n",
			pix->plane_fmt[1].bytesperline);

	return 0;
}

/*
 * Normalize the format of the capture queue when the m2m works as a codec:
 * the decoded frame is one single buffer (the luma plane followed by the
 * chroma plane), because it travels through the SDRAM of the DSP.
 */
static void vpe_codec_fix_capture(struct vpe_ctx *ctx)
{
	struct vpe_q_data *d_q_data = &ctx->q_data[Q_DATA_DST];
	struct v4l2_pix_format_mplane *pix = &d_q_data->format.fmt.pix_mp;

	if (!d_q_data->fmt ||
	    d_q_data->fmt->fourcc != V4L2_PIX_FMT_NV12) {
		return;
	}

	vpe_codec_nv12_mplane(pix);
}

static int vpe_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	int ret;
	struct vpe_ctx *ctx = file->private_data;

	ret = vpe_try_fmt(file, priv, f);
	if (ret)
		return ret;

	ret = __vpe_s_fmt(ctx, f);
	if (ret)
		return ret;

	/*
	 * The codec mode: the source of the m2m is a coded frame, so there
	 * is no image to scale and no de-interlacer to program.  The
	 * scaler and the colour space converter of the DaVinci-HD are driven
	 * by the firmware of the DSP, not by the host driver.
	 */
	if (vpe_is_compressed(ctx->q_data[Q_DATA_SRC].fmt)) {
		ctx->codec.fourcc = ctx->q_data[Q_DATA_SRC].fmt->fourcc;

		if (V4L2_TYPE_IS_CAPTURE(f->type)) {
			struct v4l2_pix_format_mplane *pix = &f->fmt.pix_mp;

			vpe_codec_nv12_mplane(pix);
			ctx->q_data[Q_DATA_DST].format = *f;
		} else {
			/*
			 * The user set the source format after the capture
			 * one: the capture has to be normalized too.
			 */
			vpe_codec_fix_capture(ctx);
		}
		return 0;
	}

	if (V4L2_TYPE_IS_OUTPUT(f->type))
		set_src_registers(ctx);
	else
		set_dst_registers(ctx);

	return set_srcdst_params(ctx);
}

static int __vpe_try_selection(struct vpe_ctx *ctx, struct v4l2_selection *s)
{
	struct vpe_q_data *q_data;
	struct v4l2_pix_format_mplane *pix;
	int height;

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE &&
	    s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;

	q_data = get_q_data(ctx, s->type);
	if (!q_data)
		return -EINVAL;

	pix = &q_data->format.fmt.pix_mp;

	switch (s->target) {
	case V4L2_SEL_TGT_COMPOSE:
		/*
		 * COMPOSE target is only valid for capture buffer type, return
		 * error for output buffer type
		 */
		if (s->type == V4L2_BUF_TYPE_VIDEO_OUTPUT)
			return -EINVAL;
		break;
	case V4L2_SEL_TGT_CROP:
		/*
		 * CROP target is only valid for output buffer type, return
		 * error for capture buffer type
		 */
		if (s->type == V4L2_BUF_TYPE_VIDEO_CAPTURE)
			return -EINVAL;
		break;
	/*
	 * bound and default crop/compose targets are invalid targets to
	 * try/set
	 */
	default:
		return -EINVAL;
	}

	/*
	 * For SEQ_XX buffers, crop height should be less than the height of
	 * the field height, not the buffer height
	 */
	if (q_data->flags & Q_IS_SEQ_XX)
		height = pix->height / 2;
	else
		height = pix->height;

	if (s->r.top < 0 || s->r.left < 0) {
		vpe_err(ctx->dev, "negative values for top and left\n");
		s->r.left = 0;
		s->r.top = 0;
	}

	v4l_bound_align_image(&s->r.width, MIN_W, pix->width, 1,
			      &s->r.height, MIN_H, height, H_ALIGN, S_ALIGN);

	/* adjust left/top if cropping rectangle is out of bounds */
	if (s->r.left + s->r.width > pix->width)
		s->r.left = pix->width - s->r.width;
	if (s->r.top + s->r.height > pix->height)
		s->r.top = pix->height - s->r.height;

	return 0;
}

static int vpe_g_selection(struct file *file, void *fh,
			   struct v4l2_selection *s)
{
	struct vpe_ctx *ctx = file->private_data;
	struct vpe_q_data *q_data;
	struct v4l2_pix_format_mplane *pix;
	bool use_c_rect = false;

	if (s->type != V4L2_BUF_TYPE_VIDEO_CAPTURE &&
	    s->type != V4L2_BUF_TYPE_VIDEO_OUTPUT)
		return -EINVAL;

	q_data = get_q_data(ctx, s->type);
	if (!q_data)
		return -EINVAL;

	pix = &q_data->format.fmt.pix_mp;

	switch (s->target) {
	case V4L2_SEL_TGT_COMPOSE_DEFAULT:
	case V4L2_SEL_TGT_COMPOSE_BOUNDS:
		if (s->type == V4L2_BUF_TYPE_VIDEO_OUTPUT)
			return -EINVAL;
		break;
	case V4L2_SEL_TGT_CROP_BOUNDS:
	case V4L2_SEL_TGT_CROP_DEFAULT:
		if (s->type == V4L2_BUF_TYPE_VIDEO_CAPTURE)
			return -EINVAL;
		break;
	case V4L2_SEL_TGT_COMPOSE:
		if (s->type == V4L2_BUF_TYPE_VIDEO_OUTPUT)
			return -EINVAL;
		use_c_rect = true;
		break;
	case V4L2_SEL_TGT_CROP:
		if (s->type == V4L2_BUF_TYPE_VIDEO_CAPTURE)
			return -EINVAL;
		use_c_rect = true;
		break;
	default:
		return -EINVAL;
	}

	if (use_c_rect) {
		/*
		 * for CROP/COMPOSE target type, return c_rect params from the
		 * respective buffer type
		 */
		s->r = q_data->c_rect;
	} else {
		/*
		 * for DEFAULT/BOUNDS target type, return width and height from
		 * S_FMT of the respective buffer type
		 */
		s->r.left = 0;
		s->r.top = 0;
		s->r.width = pix->width;
		s->r.height = pix->height;
	}

	return 0;
}

static int vpe_s_selection(struct file *file, void *fh,
			   struct v4l2_selection *s)
{
	struct vpe_ctx *ctx = file->private_data;
	struct vpe_q_data *q_data;
	struct v4l2_selection sel = *s;
	int ret;

	ret = __vpe_try_selection(ctx, &sel);
	if (ret)
		return ret;

	q_data = get_q_data(ctx, sel.type);
	if (!q_data)
		return -EINVAL;

	if (q_data->c_rect.left == sel.r.left &&
	    q_data->c_rect.top == sel.r.top &&
			q_data->c_rect.width == sel.r.width &&
			q_data->c_rect.height == sel.r.height) {
		vpe_dbg(ctx->dev,
			"requested crop/compose values are already set\n");
		return 0;
	}

	q_data->c_rect = sel.r;

	return set_srcdst_params(ctx);
}

/*
 * defines number of buffers/frames a context can process with VPE before
 * switching to a different context. default value is 1 buffer per context
 */
#define V4L2_CID_VPE_BUFS_PER_JOB		(V4L2_CID_USER_TI_VPE_BASE + 0)

/*
 * The controls of the stateless codec.  They are the standard ones of the
 * "codec stateless" class of V4L2:
 *
 *   V4L2_CID_CODEC_STATELESS_CLASS	the class of the controls
 *   V4L2_CID_STATELESS_H264_SPS		the sequence parameter set
 *   V4L2_CID_STATELESS_H264_PPS		the picture parameter set
 *   V4L2_CID_STATELESS_H264_DECODE_PARAMS	the parameters of the frame
 *   V4L2_CID_STATELESS_H264_START_CODE	the prefix of the slices
 *   V4L2_CID_STATELESS_H264_DECODE_MODE	frame based or slice based
 *   V4L2_CID_STATELESS_HEVC_SPS		the sequence parameter set
 *   V4L2_CID_STATELESS_HEVC_PPS		the picture parameter set
 *   V4L2_CID_STATELESS_HEVC_DECODE_PARAMS	the parameters of the frame
 *
 * The codec engine of the DaVinci-HD takes the whole coded frame (with its
 * start codes) in one buffer, so the mode is always "frame based".
 */
static const struct v4l2_ctrl_config vpe_codec_class = {
	.id = V4L2_CID_CODEC_STATELESS_CLASS,
	.name = "Codec Stateless",
};

/*
 * The class of the device.  The node is a codec, but it is also the
 * source of the frames of the pipeline de video del HDX, asi que se
 * marca tambien con la clase de camara (que es la que buscan las
 * aplicaciones).
 */
static const struct v4l2_ctrl_config vpe_camera_class = {
	.id = V4L2_CID_CAMERA_CLASS,
	.name = "Camera",
};

static const struct v4l2_ctrl_config vpe_h264_sps = {
	.id = V4L2_CID_STATELESS_H264_SPS,
	.name = "H.264 Sequence Parameter Set",
};

static const struct v4l2_ctrl_config vpe_h264_pps = {
	.id = V4L2_CID_STATELESS_H264_PPS,
	.name = "H.264 Picture Parameter Set",
};

static const struct v4l2_ctrl_config vpe_h264_decode_params = {
	.id = V4L2_CID_STATELESS_H264_DECODE_PARAMS,
	.name = "H.264 Decode Parameters",
};

static const struct v4l2_ctrl_config vpe_h264_start_code = {
	.id = V4L2_CID_STATELESS_H264_START_CODE,
	.name = "H.264 Start Code",
	.min = V4L2_STATELESS_H264_START_CODE_NONE,
	.def = V4L2_STATELESS_H264_START_CODE_ANNEX_B,
	.max = V4L2_STATELESS_H264_START_CODE_ANNEX_B,
};

static const struct v4l2_ctrl_config vpe_h264_decode_mode = {
	.id = V4L2_CID_STATELESS_H264_DECODE_MODE,
	.name = "H.264 Decode Mode",
	.min = V4L2_STATELESS_H264_DECODE_MODE_FRAME_BASED,
	.def = V4L2_STATELESS_H264_DECODE_MODE_FRAME_BASED,
	.max = V4L2_STATELESS_H264_DECODE_MODE_FRAME_BASED,
};

static const struct v4l2_ctrl_config vpe_hevc_sps = {
	.id = V4L2_CID_STATELESS_HEVC_SPS,
	.name = "HEVC Sequence Parameter Set",
};

static const struct v4l2_ctrl_config vpe_hevc_pps = {
	.id = V4L2_CID_STATELESS_HEVC_PPS,
	.name = "HEVC Picture Parameter Set",
};

static const struct v4l2_ctrl_config vpe_hevc_decode_params = {
	.id = V4L2_CID_STATELESS_HEVC_DECODE_PARAMS,
	.name = "HEVC Decode Parameters",
};

static int vpe_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct vpe_ctx *ctx =
		container_of(ctrl->handler, struct vpe_ctx, hdl);

	switch (ctrl->id) {
	case V4L2_CID_VPE_BUFS_PER_JOB:
		ctx->bufs_per_job = ctrl->val;
		break;

	case V4L2_CID_STATELESS_H264_SPS:
	case V4L2_CID_STATELESS_H264_PPS:
	case V4L2_CID_STATELESS_H264_DECODE_PARAMS:
	case V4L2_CID_STATELESS_H264_START_CODE:
	case V4L2_CID_STATELESS_H264_DECODE_MODE:
	case V4L2_CID_STATELESS_HEVC_SPS:
	case V4L2_CID_STATELESS_HEVC_PPS:
	case V4L2_CID_STATELESS_HEVC_DECODE_PARAMS:
		ctx->codec.params_set = true;
		break;

	default:
		vpe_err(ctx->dev, "Invalid control\n");
		return -EINVAL;
	}

	return 0;
}

static const struct v4l2_ctrl_ops vpe_ctrl_ops = {
	.s_ctrl = vpe_s_ctrl,
};

/*
 * The events of the node: the ones of the controls (that is what
 * v4l2_ctrl_subscribe_event knows about) and the one of the end of the
 * stream, which is the only way the user has to know that there are no
 * more frames.
 */
static int vpe_subscribe_event(struct v4l2_fh *fh,
			       const struct v4l2_event_subscription *sub)
{
	switch (sub->type) {
	case V4L2_EVENT_EOS:
		return v4l2_event_subscribe(fh, sub, 0, NULL);
	default:
		return v4l2_ctrl_subscribe_event(fh, sub);
	}
}

static const struct v4l2_ioctl_ops vpe_ioctl_ops = {
	.vidioc_querycap		= vpe_querycap,

	.vidioc_enum_fmt_vid_cap	= vpe_enum_fmt,
	.vidioc_g_fmt_vid_cap_mplane	= vpe_g_fmt,
	.vidioc_try_fmt_vid_cap_mplane	= vpe_try_fmt,
	.vidioc_s_fmt_vid_cap_mplane	= vpe_s_fmt,

	.vidioc_enum_fmt_vid_out	= vpe_enum_fmt,
	.vidioc_g_fmt_vid_out_mplane	= vpe_g_fmt,
	.vidioc_try_fmt_vid_out_mplane	= vpe_try_fmt,
	.vidioc_s_fmt_vid_out_mplane	= vpe_s_fmt,

	.vidioc_g_selection		= vpe_g_selection,
	.vidioc_s_selection		= vpe_s_selection,

	.vidioc_reqbufs			= v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf		= v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf			= v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf			= v4l2_m2m_ioctl_dqbuf,
	.vidioc_expbuf			= v4l2_m2m_ioctl_expbuf,
	.vidioc_streamon		= v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff		= v4l2_m2m_ioctl_streamoff,

	.vidioc_decoder_cmd		= vpe_decoder_cmd,
	/*
	 * VIDIOC_TRY_DECODER_CMD is how the userspace detects a stateless
	 * codec: it is the ioctl that the mainline codecs answer (cedrus,
	 * rkvdec, hantro) and the only one that does not need a bit of our
	 * own in the uapi of V4L2.
	 */
	.vidioc_try_decoder_cmd	= vpe_try_decoder_cmd,

	.vidioc_subscribe_event		= vpe_subscribe_event,
	.vidioc_unsubscribe_event	= v4l2_event_unsubscribe,
};

/*
 * Queue operations
 */
static int vpe_queue_setup(struct vb2_queue *vq,
			   unsigned int *nbuffers, unsigned int *nplanes,
			   unsigned int sizes[], struct device *alloc_devs[])
{
	int i;
	struct vpe_ctx *ctx = vb2_get_drv_priv(vq);
	struct vpe_q_data *q_data;
	struct v4l2_pix_format_mplane *pix;

	q_data = get_q_data(ctx, vq->type);
	if (!q_data)
		return -EINVAL;

	pix = &q_data->format.fmt.pix_mp;
	*nplanes = pix->num_planes;

	for (i = 0; i < *nplanes; i++)
		sizes[i] = pix->plane_fmt[i].sizeimage;

	vpe_dbg(ctx->dev, "get %d buffer(s) of size %d", *nbuffers,
		sizes[VPE_LUMA]);
	if (*nplanes == 2)
		vpe_dbg(ctx->dev, " and %d\n", sizes[VPE_CHROMA]);

	return 0;
}

static int vpe_buf_prepare(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct vpe_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);
	struct vpe_q_data *q_data;
	struct v4l2_pix_format_mplane *pix;
	int i;

	vpe_dbg(ctx->dev, "type: %d\n", vb->vb2_queue->type);

	q_data = get_q_data(ctx, vb->vb2_queue->type);
	if (!q_data)
		return -EINVAL;

	pix = &q_data->format.fmt.pix_mp;

	if (vb->vb2_queue->type == V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE) {
		if (!(q_data->flags & Q_IS_INTERLACED)) {
			vbuf->field = V4L2_FIELD_NONE;
		} else {
			if (vbuf->field != V4L2_FIELD_TOP &&
			    vbuf->field != V4L2_FIELD_BOTTOM &&
			    vbuf->field != V4L2_FIELD_SEQ_TB &&
			    vbuf->field != V4L2_FIELD_SEQ_BT)
				return -EINVAL;
		}
	}

	for (i = 0; i < pix->num_planes; i++) {
		if (vb2_plane_size(vb, i) < pix->plane_fmt[i].sizeimage) {
			vpe_err(ctx->dev,
				"data will not fit into plane (%lu < %lu)\n",
				vb2_plane_size(vb, i),
				(long)pix->plane_fmt[i].sizeimage);
			return -EINVAL;
		}
	}

	/*
	 * The compressed source: the payload is the size of the coded frame
	 * that the user has put in the buffer, so it must not be touched
	 * here (the vb2 core has already copied the bytesused of the user
	 * into the buffer).
	 */
	if (vpe_is_compressed(q_data->fmt))
		return 0;

	for (i = 0; i < pix->num_planes; i++)
		vb2_set_plane_payload(vb, i, pix->plane_fmt[i].sizeimage);

	return 0;
}

static void vpe_buf_queue(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *vbuf = to_vb2_v4l2_buffer(vb);
	struct vpe_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, vbuf);
}

static int check_srcdst_sizes(struct vpe_ctx *ctx)
{
	struct vpe_q_data *s_q_data =  &ctx->q_data[Q_DATA_SRC];
	struct vpe_q_data *d_q_data =  &ctx->q_data[Q_DATA_DST];
	unsigned int src_w = s_q_data->c_rect.width;
	unsigned int src_h = s_q_data->c_rect.height;
	unsigned int dst_w = d_q_data->c_rect.width;
	unsigned int dst_h = d_q_data->c_rect.height;

	if (src_w == dst_w && src_h == dst_h)
		return 0;

	if (src_h <= SC_MAX_PIXEL_HEIGHT &&
	    src_w <= SC_MAX_PIXEL_WIDTH &&
	    dst_h <= SC_MAX_PIXEL_HEIGHT &&
	    dst_w <= SC_MAX_PIXEL_WIDTH)
		return 0;

	return -1;
}

static void vpe_return_all_buffers(struct vpe_ctx *ctx,  struct vb2_queue *q,
				   enum vb2_buffer_state state)
{
	struct vb2_v4l2_buffer *vb;
	unsigned long flags;

	for (;;) {
		if (V4L2_TYPE_IS_OUTPUT(q->type))
			vb = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
		else
			vb = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
		if (!vb)
			break;
		spin_lock_irqsave(&ctx->dev->lock, flags);
		v4l2_m2m_buf_done(vb, state);
		spin_unlock_irqrestore(&ctx->dev->lock, flags);
	}

	/*
	 * Cleanup the in-transit vb2 buffers that have been
	 * removed from their respective queue already but for
	 * which procecessing has not been completed yet.
	 */
	if (V4L2_TYPE_IS_OUTPUT(q->type)) {
		spin_lock_irqsave(&ctx->dev->lock, flags);

		if (ctx->src_vbs[2])
			v4l2_m2m_buf_done(ctx->src_vbs[2], state);

		if (ctx->src_vbs[1] && ctx->src_vbs[1] != ctx->src_vbs[2])
			v4l2_m2m_buf_done(ctx->src_vbs[1], state);

		if (ctx->src_vbs[0] &&
		    ctx->src_vbs[0] != ctx->src_vbs[1] &&
		    ctx->src_vbs[0] != ctx->src_vbs[2])
			v4l2_m2m_buf_done(ctx->src_vbs[0], state);

		ctx->src_vbs[2] = NULL;
		ctx->src_vbs[1] = NULL;
		ctx->src_vbs[0] = NULL;

		spin_unlock_irqrestore(&ctx->dev->lock, flags);
	} else {
		if (ctx->dst_vb) {
			spin_lock_irqsave(&ctx->dev->lock, flags);

			v4l2_m2m_buf_done(ctx->dst_vb, state);
			ctx->dst_vb = NULL;
			spin_unlock_irqrestore(&ctx->dev->lock, flags);
		}
	}
}

/*
 * The capture node of the cameras: the frames that the codec decodes are
 * the frames of the cameras, so they are published there (the node owns
 * the memory of the frames and wakes up the user that waits for them).
 *
 * The node is asked for when the streaming of the capture queue starts and
 * not in the probe: the module of the capture node may not be loaded yet,
 * or its probe may still be waiting for the subdevs of the chain.
 */
static void vpe_vcap_attach(struct vpe_dev *dev)
{
	struct hdx_vcap_producer producer = vpe_capture_producer;

	if (dev->vcap)
		return;

	dev->vcap = hdx_vcap_get();
	if (!dev->vcap) {
		dev_info(dev->v4l2_dev.dev,
			 "there is no capture node of the cameras: the frames are not published\n");
		return;
	}

	/* The codec is the producer of the frames of the node. */
	producer.priv = dev;
	if (hdx_vcap_set_producer(dev->vcap, &producer))
		return;

	dev_info(dev->v4l2_dev.dev,
		 "the frames are published in the capture node of the cameras\n");
}

static int vpe_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct vpe_ctx *ctx = vb2_get_drv_priv(q);

	/* Check any of the size exceed maximum scaling sizes */
	if (check_srcdst_sizes(ctx)) {
		vpe_err(ctx->dev,
			"Conversion setup failed, check source and destination parameters\n"
			);
		vpe_return_all_buffers(ctx, q, VB2_BUF_STATE_QUEUED);
		return -EINVAL;
	}

	/*
	 * The capture queue of the codec is the one that produces the
	 * frames: the node of the cameras is asked for here (and not in the
	 * probe) because its module may not be loaded yet, or its probe
	 * may still be waiting for the subdevs of the chain.
	 */
	if (q->type == V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE)
		vpe_vcap_attach(ctx->dev);

	if (ctx->deinterlacing)
		config_edi_input_mode(ctx, 0x0);

	if (ctx->sequence != 0)
		set_srcdst_params(ctx);

	return 0;
}

static void vpe_stop_streaming(struct vb2_queue *q)
{
	struct vpe_ctx *ctx = vb2_get_drv_priv(q);

	vpe_dump_regs(ctx->dev);
	vpdma_dump_regs(ctx->dev->vpdma);

	vpe_return_all_buffers(ctx, q, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops vpe_qops = {
	.queue_setup	 = vpe_queue_setup,
	.buf_prepare	 = vpe_buf_prepare,
	.buf_queue	 = vpe_buf_queue,
	.wait_prepare	 = vb2_ops_wait_prepare,
	.wait_finish	 = vb2_ops_wait_finish,
	.start_streaming = vpe_start_streaming,
	.stop_streaming  = vpe_stop_streaming,
};

static int queue_init(void *priv, struct vb2_queue *src_vq,
		      struct vb2_queue *dst_vq)
{
	struct vpe_ctx *ctx = priv;
	struct vpe_dev *dev = ctx->dev;
	int ret;

	memset(src_vq, 0, sizeof(*src_vq));
	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	src_vq->ops = &vpe_qops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &dev->dev_mutex;
	src_vq->dev = dev->v4l2_dev.dev;

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	memset(dst_vq, 0, sizeof(*dst_vq));
	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->ops = &vpe_qops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &dev->dev_mutex;
	dst_vq->dev = dev->v4l2_dev.dev;

	return vb2_queue_init(dst_vq);
}

static const struct v4l2_ctrl_config vpe_bufs_per_job = {
	.ops = &vpe_ctrl_ops,
	.id = V4L2_CID_VPE_BUFS_PER_JOB,
	.name = "Buffers Per Transaction",
	.type = V4L2_CTRL_TYPE_INTEGER,
	.def = VPE_DEF_BUFS_PER_JOB,
	.min = 1,
	.max = VIDEO_MAX_FRAME,
	.step = 1,
};

/*
 * File operations
 */
static int vpe_open(struct file *file)
{
	struct vpe_dev *dev = video_drvdata(file);
	struct vpe_q_data *s_q_data;
	struct v4l2_ctrl_handler *hdl;
	struct vpe_ctx *ctx;
	struct v4l2_pix_format_mplane *pix;
	int ret;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = dev;

	if (mutex_lock_interruptible(&dev->dev_mutex)) {
		ret = -ERESTARTSYS;
		goto free_ctx;
	}

	ret = vpdma_create_desc_list(&ctx->desc_list, VPE_DESC_LIST_SIZE,
				     VPDMA_LIST_TYPE_NORMAL);
	if (ret != 0)
		goto unlock;

	ret = vpdma_alloc_desc_buf(&ctx->mmr_adb, sizeof(struct vpe_mmr_adb));
	if (ret != 0)
		goto free_desc_list;

	ret = vpdma_alloc_desc_buf(&ctx->sc_coeff_h, SC_COEF_SRAM_SIZE);
	if (ret != 0)
		goto free_mmr_adb;

	ret = vpdma_alloc_desc_buf(&ctx->sc_coeff_v, SC_COEF_SRAM_SIZE);
	if (ret != 0)
		goto free_sc_h;

	init_adb_hdrs(ctx);

	v4l2_fh_init(&ctx->fh, video_devdata(file));
	file->private_data = ctx;

	hdl = &ctx->hdl;
	v4l2_ctrl_handler_init(hdl, 1);
	v4l2_ctrl_new_custom(hdl, &vpe_bufs_per_job, NULL);
	/*
	 * The controls of the stateless codec.  They are the standard ones
	 * of the class "codec stateless" of V4L2; the driver only needs them
	 * so that the user can push the parameters of the coded stream.
	 */
	v4l2_ctrl_new_custom(hdl, &vpe_camera_class, NULL);
	v4l2_ctrl_new_custom(hdl, &vpe_codec_class, NULL);
	v4l2_ctrl_new_custom(hdl, &vpe_h264_sps, NULL);
	v4l2_ctrl_new_custom(hdl, &vpe_h264_pps, NULL);
	v4l2_ctrl_new_custom(hdl, &vpe_h264_decode_params, NULL);
	v4l2_ctrl_new_custom(hdl, &vpe_h264_start_code, NULL);
	v4l2_ctrl_new_custom(hdl, &vpe_h264_decode_mode, NULL);
	v4l2_ctrl_new_custom(hdl, &vpe_hevc_sps, NULL);
	v4l2_ctrl_new_custom(hdl, &vpe_hevc_pps, NULL);
	v4l2_ctrl_new_custom(hdl, &vpe_hevc_decode_params, NULL);
	if (hdl->error) {
		ret = hdl->error;
		goto exit_fh;
	}
	ctx->fh.ctrl_handler = hdl;
	v4l2_ctrl_handler_setup(hdl);

	s_q_data = &ctx->q_data[Q_DATA_SRC];
	pix = &s_q_data->format.fmt.pix_mp;
	s_q_data->fmt = __find_format(V4L2_PIX_FMT_YUYV);
	pix->pixelformat = s_q_data->fmt->fourcc;
	s_q_data->format.type = V4L2_BUF_TYPE_VIDEO_OUTPUT_MPLANE;
	pix->width = 1920;
	pix->height = 1080;
	pix->num_planes = 1;
	pix->plane_fmt[VPE_LUMA].bytesperline = (pix->width *
			s_q_data->fmt->vpdma_fmt[VPE_LUMA]->depth) >> 3;
	pix->plane_fmt[VPE_LUMA].sizeimage =
			pix->plane_fmt[VPE_LUMA].bytesperline *
			pix->height;
	pix->colorspace = V4L2_COLORSPACE_REC709;
	pix->xfer_func = V4L2_XFER_FUNC_DEFAULT;
	pix->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	pix->quantization = V4L2_QUANTIZATION_DEFAULT;
	pix->field = V4L2_FIELD_NONE;
	s_q_data->c_rect.left = 0;
	s_q_data->c_rect.top = 0;
	s_q_data->c_rect.width = pix->width;
	s_q_data->c_rect.height = pix->height;
	s_q_data->flags = 0;

	ctx->q_data[Q_DATA_DST] = *s_q_data;
	ctx->q_data[Q_DATA_DST].format.type =
			V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;

	set_dei_shadow_registers(ctx);
	set_src_registers(ctx);
	set_dst_registers(ctx);
	ret = set_srcdst_params(ctx);
	if (ret)
		goto exit_fh;

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(dev->m2m_dev, ctx, &queue_init);

	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto exit_fh;
	}

	v4l2_fh_add(&ctx->fh);

	/*
	 * for now, just report the creation of the first instance, we can later
	 * optimize the driver to enable or disable clocks when the first
	 * instance is created or the last instance released
	 */
	if (atomic_inc_return(&dev->num_instances) == 1)
		vpe_dbg(dev, "first instance created\n");

	ctx->bufs_per_job = VPE_DEF_BUFS_PER_JOB;

	ctx->load_mmrs = true;

	vpe_dbg(dev, "created instance %p, m2m_ctx: %p\n",
		ctx, ctx->fh.m2m_ctx);

	mutex_unlock(&dev->dev_mutex);

	return 0;
exit_fh:
	v4l2_ctrl_handler_free(hdl);
	v4l2_fh_exit(&ctx->fh);
	vpdma_free_desc_buf(&ctx->sc_coeff_v);
free_sc_h:
	vpdma_free_desc_buf(&ctx->sc_coeff_h);
free_mmr_adb:
	vpdma_free_desc_buf(&ctx->mmr_adb);
free_desc_list:
	vpdma_free_desc_list(&ctx->desc_list);
unlock:
	mutex_unlock(&dev->dev_mutex);
free_ctx:
	kfree(ctx);
	return ret;
}

static int vpe_release(struct file *file)
{
	struct vpe_dev *dev = video_drvdata(file);
	struct vpe_ctx *ctx = file->private_data;

	vpe_dbg(dev, "releasing instance %p\n", ctx);

	mutex_lock(&dev->dev_mutex);
	free_mv_buffers(ctx);

	vpdma_unmap_desc_buf(dev->vpdma, &ctx->desc_list.buf);
	vpdma_unmap_desc_buf(dev->vpdma, &ctx->mmr_adb);
	vpdma_unmap_desc_buf(dev->vpdma, &ctx->sc_coeff_h);
	vpdma_unmap_desc_buf(dev->vpdma, &ctx->sc_coeff_v);

	vpdma_free_desc_list(&ctx->desc_list);
	vpdma_free_desc_buf(&ctx->mmr_adb);

	vpdma_free_desc_buf(&ctx->sc_coeff_v);
	vpdma_free_desc_buf(&ctx->sc_coeff_h);

	v4l2_fh_del(&ctx->fh);
	v4l2_fh_exit(&ctx->fh);
	v4l2_ctrl_handler_free(&ctx->hdl);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);

	kfree(ctx);

	/*
	 * for now, just report the release of the last instance, we can later
	 * optimize the driver to enable or disable clocks when the first
	 * instance is created or the last instance released
	 */
	if (atomic_dec_return(&dev->num_instances) == 0)
		vpe_dbg(dev, "last instance released\n");

	mutex_unlock(&dev->dev_mutex);

	return 0;
}

static const struct v4l2_file_operations vpe_fops = {
	.owner		= THIS_MODULE,
	.open		= vpe_open,
	.release	= vpe_release,
	.poll		= v4l2_m2m_fop_poll,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= v4l2_m2m_fop_mmap,
};

static const struct video_device vpe_videodev = {
	.name		= VPE_MODULE_NAME,
	.fops		= &vpe_fops,
	.ioctl_ops	= &vpe_ioctl_ops,
	.minor		= -1,
	.release	= video_device_release_empty,
	.vfl_dir	= VFL_DIR_M2M,
	/*
	 * There is no bit of "codec" in the uapi of V4L2: a stateless codec
	 * is a m2m device that implements VIDIOC_DECODER_CMD (and the
	 * controls of the class V4L2_CTRL_CLASS_CODEC_STATELESS), and that
	 * is how the userspace detects it
	 * (v4l2_m2m_ioctl_stateless_decoder_cmd() answers
	 * VIDIOC_TRY_DECODER_CMD).  Announcing a bit of our own in
	 * include/uapi/linux/videodev2.h would be a change of the uapi of
	 * mainline, which is not ours to make.
	 */
	.device_caps	= V4L2_CAP_VIDEO_M2M_MPLANE | V4L2_CAP_STREAMING |
			  V4L2_CAP_EXT_PIX_FORMAT,
};

static const struct v4l2_m2m_ops m2m_ops = {
	.device_run	= device_run,
	.job_ready	= job_ready,
	.job_abort	= job_abort,
};

/*
 * The callback of the VPDMA engine: the device is ready and the video node
 * can be registered.
 */
static void vpe_fw_cb(struct pci_dev *pdev)
{
	struct vpe_dev *dev = pci_get_drvdata(pdev);
	struct video_device *vfd;
	int ret;

	vfd = &dev->vfd;
	*vfd = vpe_videodev;
	vfd->lock = &dev->dev_mutex;
	vfd->v4l2_dev = &dev->v4l2_dev;

	ret = video_register_device(vfd, VFL_TYPE_VIDEO, 0);
	if (ret) {
		vpe_err(dev, "Failed to register video device\n");

		vpe_set_clock_enable(dev, 0);
		v4l2_m2m_release(dev->m2m_dev);
		v4l2_device_unregister(&dev->v4l2_dev);

		return;
	}

	video_set_drvdata(vfd, dev);
	dev_info(dev->v4l2_dev.dev, "Device registered as /dev/video%d\n",
		 vfd->num);
}

/*
 * The VPE half of the driver: the clocks, the scaler, the colour space
 * converter, the VPDMA and the node of V4L2.
 *
 * The PCI half of the driver (ti_davinci_hd.c) enables the device, maps the
 * windows and asks for the interrupt before calling this.
 */
int ti_davinci_hd_vpe_init(struct vpe_dev *dev)
{
	struct pci_dev *pdev = dev->pci_dev;
	int ret, func;

	/*
	 * The interrupt of the DaVinci-HD is the INTx of the PCI device.
	 * On the board of the HDX all the INTx lines of the PCI hierarchy
	 * end up in the vector 22 of the IPIC, so the line is shared with
	 * the other PCI devices of the board.
	 */
	dev->irq = pdev->irq;
	ret = devm_request_irq(&pdev->dev, dev->irq, vpe_irq, IRQF_SHARED,
			       VPE_MODULE_NAME, dev);
	if (ret) {
		dev_err(&pdev->dev, "could not request irq %d\n", dev->irq);
		return ret;
	}

	dev->m2m_dev = v4l2_m2m_init(&m2m_ops);
	if (IS_ERR(dev->m2m_dev)) {
		vpe_err(dev, "Failed to init mem2mem device\n");
		return PTR_ERR(dev->m2m_dev);
	}

	/* Perform clk enable followed by reset */
	vpe_set_clock_enable(dev, 1);

	vpe_top_reset(dev);

	func = read_field_reg(dev, VPE_PID, VPE_PID_FUNC_MASK,
			      VPE_PID_FUNC_SHIFT);
	vpe_dbg(dev, "VPE PID function %x\n", func);

	vpe_top_vpdma_reset(dev);

	/*
	 * The scaler and the colour space converter are blocks of the same
	 * register file of the VPE.
	 */
	dev->sc = sc_create(pdev, dev->base + HDX_VPE_SC_OFFSET,
			    HDX_VPE_SC_OFFSET);
	if (IS_ERR(dev->sc)) {
		ret = PTR_ERR(dev->sc);
		goto rel_m2m;
	}

	dev->csc = csc_create(pdev, dev->base + HDX_VPE_CSC_OFFSET,
			      HDX_VPE_CSC_OFFSET);
	if (IS_ERR(dev->csc)) {
		ret = PTR_ERR(dev->csc);
		goto rel_m2m;
	}

	dev->vpdma = &dev->vpdma_data;
	dev->vpdma->swap = dev->swap;
	ret = vpdma_create(pdev, dev->vpdma, dev->vpdma_base, vpe_fw_cb);
	if (ret)
		goto rel_m2m;

	/*
	 * The capture of the cameras: the work that drives the hardware
	 * that brings the frames of the cameras, and the list of the VPDMA
	 * that it uses (the list 1: the m2m uses the list 0).
	 */
	mutex_init(&dev->capture_lock);
	init_waitqueue_head(&dev->capture_wait);
	INIT_WORK(&dev->capture_work, vpe_capture_work);

	dev->capture_wq = alloc_workqueue("ti_davinci_hd", WQ_MEM_RECLAIM, 0);
	if (!dev->capture_wq) {
		ret = -ENOMEM;
		goto rel_m2m;
	}

	ret = vpdma_create_desc_list(&dev->capture_list,
				     VPE_DESC_LIST_SIZE,
					  VPDMA_LIST_TYPE_NORMAL);
	if (ret)
		goto rel_capture_wq;

	/*
	 * The capture node of the cameras: the codec is its producer, the
	 * node tells it when the user starts and stops the stream.
	 */
	dev->vcap = hdx_vcap_get();
	if (!dev->vcap) {
		dev_info(&pdev->dev,
			 "there is no capture node of the cameras: the frames are not published\n");
	} else {
		struct hdx_vcap_producer producer = vpe_capture_producer;

		producer.priv = dev;
		if (hdx_vcap_set_producer(dev->vcap, &producer)) {
			/*
			 * There is only one producer: the hardware that
			 * brings the frames is one, and two producers
			 * would fight for it.
			 */
			dev_info(&pdev->dev,
				 "another instance of the codec is already the producer of the capture node\n");
		} else {
			dev_info(&pdev->dev,
				 "the frames of the cameras are published in the capture node\n");
		}
	}

	return 0;

rel_capture_wq:
	destroy_workqueue(dev->capture_wq);
	dev->capture_wq = NULL;
rel_m2m:
	v4l2_m2m_release(dev->m2m_dev);
	dev->m2m_dev = NULL;

	return ret;
}

/*
 * The teardown of the VPE half of the driver, in the reverse order of
 * ti_davinci_hd_vpe_init().
 */
void ti_davinci_hd_vpe_exit(struct vpe_dev *dev)
{
	/* the capture node of the cameras */
	if (dev->vcap) {
		/*
		 * The capture stops first (it may be in the middle of a
		 * frame) and then the node forgets the producer: the codec
		 * is going away.
		 */
		vpe_capture_stop(dev);
		hdx_vcap_set_producer(dev->vcap, NULL);
		hdx_vcap_put(dev->vcap);
		dev->vcap = NULL;
	}

	if (dev->capture_wq) {
		vpdma_free_desc_list(&dev->capture_list);
		destroy_workqueue(dev->capture_wq);
		dev->capture_wq = NULL;
	}

	if (dev->m2m_dev) {
		v4l2_m2m_release(dev->m2m_dev);
		dev->m2m_dev = NULL;
	}
	video_unregister_device(&dev->vfd);

	vpe_set_clock_enable(dev, 0);
}

/*
 * The machine is going down: the clock of the data path goes off, so the
 * engine does not try to move anything with the interrupts off.
 */
void ti_davinci_hd_vpe_shutdown(struct vpe_dev *dev)
{
	vpe_set_clock_enable(dev, 0);
}

