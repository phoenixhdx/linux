// SPDX-License-Identifier: GPL-2.0
/*
 * The capture node of the cameras of the Polycom HDX.
 *
 * The HDX 7000 has up to four cameras, in two technology-distinct routes:
 *
 *   - the two cameras HDCI/BNC (the "component" ones): their signal goes
 *     through a THS7303 (the amplifier and the filter of the analogue
 *     signal) and an ADV7401 (the decoder, analogue to digital) before it
 *     reaches the input crossbar of the Knute;
 *
 *   - the camera 4, whose signal is RGB/DVI: it is digitized by a
 *     PixelWorks, which the firmware drives through the RS-232 port of the
 *     FPGA (there is no kernel driver for it, see
 *     docs/hdx-fisico/diseno-drivers/02-v4l2-entrada.md), and it reaches
 *     the Knute through its NEPV input.
 *
 * The frames do not pass through the CPU in the real hardware: the DSP (the
 * DaVinci) decodes them and the VPDMA of the codec writes them in the
 * memory of the SoC.  This driver is the V4L2 face of that path: it owns
 * the buffers, the user maps them with mmap() and it is the driver of the
 * codec the one that fills them.  The two talk through the interface of
 * hdx-vcap.h.
 *
 * The media controller shows the topology of the chain:
 *
 *	ths7303 --> adv7401 --> knute --> hdx-vcap
 *	(camera 1)  (camera 1)  (the crossbar of the input)
 *
 * and the second chain (the camera 2) hangs from the second input of the
 * crossbar.  The NEPV input of the crossbar (the camera 4) has no source
 * in the graph, because the PixelWorks has no kernel driver.
 *
 * The detection of the signal is the one of the firmware: the Knute counts
 * the lines of every input channel and the counter only advances when
 * there is a signal.  The driver samples the counter and publishes the
 * result in the standard control V4L2_CID_POWER_LINE_FREQUENCY (zero
 * means "no signal"), the same way the design document
 * docs/hdx-fisico/diseno-drivers/02-v4l2-entrada.md decided.
 *
 * Copyright (C) 2026 Polycom HDX clean-room reimplementation
 */

#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/fwnode.h>
#include <linux/kernel.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/videodev2.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/i2c/hdx-video.h>
#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mediabus.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-core.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#include "hdx-vcap.h"

#define HDX_VCAP_DRIVER_NAME	"hdx-vcap"
#define HDX_VCAP_VIDEO_NAME	"HDX Camera"
#define HDX_VCAP_MEDIA_NAME	"HDX Video"

/* The number of front ends (the chains ths7303 -> adv7401) of the HDX */
#define HDX_VCAP_MAX_CHAINS	2

/* The number of buffers que se pueden pedir */
#define HDX_VCAP_MAX_BUFFERS	8

/*
 * The controls of the driver (HDX_CID_CAMERA and HDX_CID_CABLE) are in
 * <media/i2c/hdx-video.h>, with the other private controls of the HDX.
 */

/**
 * enum hdx_vcap_camera - the cameras that the capture node can capture
 * @HDX_VCAP_CAMERA_HDCI_1: the first camera HDCI/BNC
 * @HDX_VCAP_CAMERA_HDCI_2: the second camera HDCI/BNC
 * @HDX_VCAP_CAMERA_RGB: the camera 4, the one of RGB/DVI
 *
 * The two first ones have a front end (the THS7303 and the ADV7401); the
 * third one enters the crossbar by its NEPV input, the fourth channel.
 */
enum hdx_vcap_camera {
	HDX_VCAP_CAMERA_HDCI_1 = 0,
	HDX_VCAP_CAMERA_HDCI_2,
	HDX_VCAP_CAMERA_RGB,
	HDX_VCAP_CAMERA_COUNT,
};

/* The names of the menu of the cameras and of the cables */
static const char * const hdx_vcap_camera_menu[HDX_VCAP_CAMERA_COUNT + 1] = {
	"Camera 1 (HDCI/BNC)",
	"Camera 2 (HDCI/BNC)",
	"Camera 4 (RGB/DVI)",
	NULL,
};

static const char * const hdx_vcap_cable_menu[HDX_VIDEO_INPUT_COUNT + 1] = {
	"Component",
	"S-Video",
	"Composite",
	"VGA (RGB)",
	NULL,
};

/* The formats of the capture node: the DSP delivers NV12 (4:2:0) */
static const u32 hdx_vcap_formats[] = {
	V4L2_PIX_FMT_NV12,
};

/* The resolutions that the DSP of the HDX delivers */
static const struct v4l2_frmsizeenum hdx_vcap_framesizes[] = {
	{
		.type = V4L2_FRMSIZE_TYPE_DISCRETE,
		.discrete.width = 1280,
		.discrete.height = 720,
	},
	{
		.type = V4L2_FRMSIZE_TYPE_DISCRETE,
		.discrete.width = 1920,
		.discrete.height = 1080,
	},
};

/* The size of the biggest image that the node supports (the NV12 one) */
static u32 hdx_vcap_max_size(void)
{
	u32 max = 0;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(hdx_vcap_framesizes); i++) {
		const struct v4l2_frmsizeenum *f = &hdx_vcap_framesizes[i];
		u32 size = f->discrete.width * f->discrete.height * 3 / 2;

		if (size > max)
			max = size;
	}

	return max;
}

/**
 * struct hdx_vcap_chain - one of the front ends of the cameras
 * @ths7303: the amplifier of the camera
 * @adv7401: the decoder of the camera
 * @channel: the channel of the crossbar where the camera arrives
 */
struct hdx_vcap_chain {
	struct v4l2_subdev *ths7303;
	struct v4l2_subdev *adv7401;
	unsigned int channel;
};

/**
 * struct hdx_vcap_buffer - the state of one of the buffers of the queue
 * @v4l2_buffer: the buffer of the layer of V4L2
 * @frame: the frame that the codec fills
 * @vcap: the capture node
 * @entry: the entry of the lists of the buffers
 * @queued: the buffer is in the list of the buffers that are free
 * @in_flight: the codec has the buffer and it is writing the frame
 */
struct hdx_vcap_buffer {
	struct vb2_v4l2_buffer v4l2_buffer;
	struct hdx_vcap_frame frame;
	struct hdx_vcap *vcap;
	struct list_head entry;
	bool queued;
	bool in_flight;
};

/**
 * struct hdx_vcap - the state of the capture node
 * @dev: the platform device
 * @v4l2_dev: the device of V4L2
 * @mdev: the media controller
 * @vdev: the node of video
 * @ctrl_handler: the controls of the node
 * @lock: the lock of the node
 * @queue: the queue of the buffers
 * @qc: the quality of the queue
 * @fmt: the format of the images
 * @chains: the front ends of the cameras
 * @knute: the crossbar of the input
 * @notifier: the notifier that binds the subdevs
 * @free: the buffers that the codec can fill
 * @pending: the buffers that the codec is filling
 * @streaming: the stream is on
 * @signal: there is signal in the selected input
 * @frames: the number of frames that arrived since the stream started
 * @sequence: the number of the last frame that was published
 * @detect_work: the work that samples the counter of the crossbar
 * @test_source: the driver generates the frames itself
 * @node: the entry of the list of the capture nodes
 * @stop: the node is going away: the works must not rearm themselves
 * @dead: the node is gone: it does not accept frames any more
 * @test_running: the work of the test source has to run
 * @inflight: the number of frames that the codec is filling
 * @drain: the wait queue of the frames in flight
 * @producer: the driver of the codec, the one that produces the frames
 */
struct hdx_vcap {
	struct device *dev;
	struct v4l2_device v4l2_dev;
	struct media_device mdev;
	struct video_device vdev;
	struct media_pad pad;
	struct v4l2_ctrl_handler ctrl_handler;
	/*
	 * The lock of the queue: the core of V4L2 takes it in the ioctls
	 * (the ones of the queue), so the callbacks of videobuf2 are
	 * called with it held and they must not take it again.
	 */
	struct mutex lock;
	/*
	 * The lock of the lists of buffers and of the state.  It is a
	 * spinlock (and not a mutex) because the codec delivers the frames
	 * from the handler of its interrupt: the lists have to be
	 * reachable from an interrupt.
	 */
	spinlock_t list_lock;
	struct vb2_queue queue;
	struct v4l2_format fmt;
	struct hdx_vcap_chain chains[HDX_VCAP_MAX_CHAINS];
	struct v4l2_subdev *knute;
	struct v4l2_async_notifier notifier;
	struct list_head free;
	struct list_head pending;
	unsigned int camera;
	unsigned int cable;
	bool streaming;
	bool signal;
	u32 frames;
	u32 sequence;
	struct delayed_work detect_work;
	struct delayed_work test_work;
	bool test_source;
	struct list_head node;
	bool stop;
	bool dead;
	bool test_running;
	atomic_t inflight;
	wait_queue_head_t drain;
	struct hdx_vcap_producer producer;
	bool has_producer;
};

/* The list of the capture nodes of the system (there is only one) */
static LIST_HEAD(hdx_vcap_list);
static DEFINE_MUTEX(hdx_vcap_list_lock);

/*
 * The source of the frames: the driver of the codec (the DaVinci) is the
 * one that produces them.  When it is not there (which is the case in the
 * emulator until the driver of the codec is written) the driver can
 * generate the frames itself, which is the only way of proving that the
 * capture path works.  It is off by default.
 */
static bool hdx_vcap_test_source_param;
module_param_named(test_source, hdx_vcap_test_source_param, bool, 0444);

/*
 * El control de señal copia el del Knute (que por omisión ya no muestrea, ver
 * hdx-knute detect_ms) o dice "hay" cuando llegan cuadros.  Con un flujo se
 * sigue mirando cada 250 ms; sin flujo no hay cuadros que contar y alcanza
 * con idle_detect_ms.
 */
static unsigned int idle_detect_ms = 1000;
module_param(idle_detect_ms, uint, 0644);
MODULE_PARM_DESC(idle_detect_ms, "sin flujo, cada cuánto se actualiza el control de señal, en ms (250: como antes)");
MODULE_PARM_DESC(test_source,
		 "generate the frames in the driver instead of taking them from the codec");

/* ------------------------------------------------------------------ */
/* The formats                                                         */
/* ------------------------------------------------------------------ */

static const struct v4l2_frmsizeenum *
hdx_vcap_find_framesize(u32 width, u32 height)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(hdx_vcap_framesizes); i++) {
		const struct v4l2_frmsizeenum *f = &hdx_vcap_framesizes[i];

		if (f->discrete.width == width && f->discrete.height == height)
			return f;
	}

	return NULL;
}

static void hdx_vcap_prepare_format(struct v4l2_format *fmt)
{
	fmt->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;

	if (!hdx_vcap_find_framesize(fmt->fmt.pix.width, fmt->fmt.pix.height)) {
		/* the first one that fits */
		fmt->fmt.pix.width = hdx_vcap_framesizes[0].discrete.width;
		fmt->fmt.pix.height = hdx_vcap_framesizes[0].discrete.height;
	}

	fmt->fmt.pix.pixelformat = hdx_vcap_formats[0];
	fmt->fmt.pix.field = V4L2_FIELD_NONE;
	fmt->fmt.pix.bytesperline = fmt->fmt.pix.width;
	fmt->fmt.pix.sizeimage = fmt->fmt.pix.width * fmt->fmt.pix.height * 3 / 2;
	fmt->fmt.pix.colorspace = V4L2_COLORSPACE_SMPTE170M;
}

/* ------------------------------------------------------------------ */
/* The queue of the buffers                                            */
/* ------------------------------------------------------------------ */

static struct hdx_vcap_buffer *
hdx_vcap_buffer_from_vb2(struct vb2_buffer *vb)
{
	struct vb2_v4l2_buffer *v4l2_buf =
		container_of(vb, struct vb2_v4l2_buffer, vb2_buf);

	return container_of(v4l2_buf, struct hdx_vcap_buffer, v4l2_buffer);
}

static int hdx_vcap_queue_setup(struct vb2_queue *q,
				unsigned int *num_buffers,
				unsigned int *num_planes, unsigned int sizes[],
				struct device *alloc_devs[])
{
	*num_planes = 1;
	*num_buffers = min_t(unsigned int, *num_buffers, HDX_VCAP_MAX_BUFFERS);
	/*
	 * The buffers are allocated for the biggest image that the node
	 * supports: the codec is the one that decides the geometry of the
	 * frames it delivers, and the node does not know it until the first
	 * frame arrives.
	 */
	sizes[0] = hdx_vcap_max_size();

	return 0;
}

/*
 * The initialization of a buffer: the vb2 core allocates the memory (la
 * capa de V4L2 y la del driver) y llama aquí, que es donde el driver
 * puede dejar su estado.
 */
static int hdx_vcap_buf_init(struct vb2_buffer *vb)
{
	struct hdx_vcap_buffer *hbuf = hdx_vcap_buffer_from_vb2(vb);
	struct hdx_vcap *vcap = vb->vb2_queue->drv_priv;

	hbuf->vcap = vcap;
	INIT_LIST_HEAD(&hbuf->entry);
	hbuf->queued = false;
	hbuf->in_flight = false;

	return 0;
}

static int hdx_vcap_buf_prepare(struct vb2_buffer *vb)
{
	struct hdx_vcap_buffer *hbuf = hdx_vcap_buffer_from_vb2(vb);
	struct hdx_vcap *vcap = hbuf->vcap;

	hbuf->frame.addr = vb2_dma_contig_plane_dma_addr(vb, 0);
	hbuf->frame.vaddr = vb2_plane_vaddr(vb, 0);
	hbuf->frame.size = vb2_plane_size(vb, 0);
	hbuf->frame.width = vcap->fmt.fmt.pix.width;
	hbuf->frame.height = vcap->fmt.fmt.pix.height;
	/* the number of the frame is assigned when it is published */
	hbuf->frame.sequence = 0;
	hbuf->frame.timestamp = 0;
	hbuf->frame.flags = 0;
	hbuf->frame.priv = hbuf;
	hbuf->in_flight = false;

	return 0;
}

static void hdx_vcap_buf_queue(struct vb2_buffer *vb)
{
	struct hdx_vcap_buffer *hbuf = hdx_vcap_buffer_from_vb2(vb);
	struct hdx_vcap *vcap = hbuf->vcap;
	unsigned long flags;

	spin_lock_irqsave(&vcap->list_lock, flags);
	if (!hbuf->queued) {
		/* the buffer comes from the user: it is free for the codec */
		list_add_tail(&hbuf->entry, &vcap->free);
		hbuf->queued = true;
	}
	spin_unlock_irqrestore(&vcap->list_lock, flags);
}

static int hdx_vcap_start_streaming(struct vb2_queue *q, unsigned int count);
static void hdx_vcap_stop_streaming(struct vb2_queue *q);

static const struct vb2_ops hdx_vcap_vb2_ops = {
	.queue_setup = hdx_vcap_queue_setup,
	.buf_init = hdx_vcap_buf_init,
	.buf_prepare = hdx_vcap_buf_prepare,
	.buf_queue = hdx_vcap_buf_queue,
	.start_streaming = hdx_vcap_start_streaming,
	.stop_streaming = hdx_vcap_stop_streaming,
};

/* ------------------------------------------------------------------ */
/* The video device                                                    */
/* ------------------------------------------------------------------ */

static int hdx_vcap_querycap(struct file *file, void *private,
			      struct v4l2_capability *capability)
{
	struct hdx_vcap *vcap = video_drvdata(file);

	strscpy(capability->driver, HDX_VCAP_DRIVER_NAME,
		sizeof(capability->driver));
	strscpy(capability->card, vcap->vdev.name, sizeof(capability->card));
	snprintf(capability->bus_info, sizeof(capability->bus_info),
		 "platform:%s", dev_name(vcap->dev));

	return 0;
}

static int hdx_vcap_enum_fmt(struct file *file, void *private,
			     struct v4l2_fmtdesc *fmtdesc)
{
	if (fmtdesc->index >= ARRAY_SIZE(hdx_vcap_formats))
		return -EINVAL;

	fmtdesc->pixelformat = hdx_vcap_formats[fmtdesc->index];

	return 0;
}

static int hdx_vcap_enum_framesizes(struct file *file, void *private,
				    struct v4l2_frmsizeenum *fsm)
{
	if (fsm->index >= ARRAY_SIZE(hdx_vcap_framesizes))
		return -EINVAL;

	*fsm = hdx_vcap_framesizes[fsm->index];

	return 0;
}

static int hdx_vcap_g_fmt(struct file *file, void *private,
			  struct v4l2_format *format)
{
	struct hdx_vcap *vcap = video_drvdata(file);

	/*
	 * The lock of the node is already held by the core of V4L2 (it is
	 * the lock of the queue), so it must not be taken here.
	 */
	*format = vcap->fmt;

	return 0;
}

static int hdx_vcap_try_fmt(struct file *file, void *private,
			    struct v4l2_format *format)
{
	hdx_vcap_prepare_format(format);

	return 0;
}

static int hdx_vcap_s_fmt(struct file *file, void *private,
			  struct v4l2_format *format)
{
	struct hdx_vcap *vcap = video_drvdata(file);
	int ret;

	if (vb2_is_busy(&vcap->queue))
		return -EBUSY;

	ret = hdx_vcap_try_fmt(file, private, format);
	if (ret)
		return ret;

	vcap->fmt = *format;

	return 0;
}

static const struct v4l2_ioctl_ops hdx_vcap_ioctl_ops = {
	.vidioc_querycap		= hdx_vcap_querycap,
	.vidioc_enum_fmt_vid_cap	= hdx_vcap_enum_fmt,
	.vidioc_g_fmt_vid_cap		= hdx_vcap_g_fmt,
	.vidioc_s_fmt_vid_cap		= hdx_vcap_s_fmt,
	.vidioc_try_fmt_vid_cap		= hdx_vcap_try_fmt,
	.vidioc_enum_framesizes		= hdx_vcap_enum_framesizes,
	.vidioc_reqbufs			= vb2_ioctl_reqbufs,
	.vidioc_querybuf		= vb2_ioctl_querybuf,
	.vidioc_qbuf			= vb2_ioctl_qbuf,
	.vidioc_dqbuf			= vb2_ioctl_dqbuf,
	.vidioc_streamon		= vb2_ioctl_streamon,
	.vidioc_streamoff		= vb2_ioctl_streamoff,
};

static int hdx_vcap_open(struct file *file)
{
	struct hdx_vcap *vcap = video_drvdata(file);
	int ret;

	if (mutex_lock_interruptible(&vcap->lock))
		return -ERESTARTSYS;

	ret = v4l2_fh_open(file);
	if (ret)
		goto error;

	mutex_unlock(&vcap->lock);

	return 0;

error:
	mutex_unlock(&vcap->lock);

	return ret;
}

static int hdx_vcap_close(struct file *file)
{
	struct hdx_vcap *vcap = video_drvdata(file);

	mutex_lock(&vcap->lock);
	_vb2_fop_release(file, NULL);
	mutex_unlock(&vcap->lock);

	return 0;
}

static const struct v4l2_file_operations hdx_vcap_fops = {
	.owner = THIS_MODULE,
	.open = hdx_vcap_open,
	.release = hdx_vcap_close,
	.unlocked_ioctl = video_ioctl2,
	.mmap = vb2_fop_mmap,
	.poll = vb2_fop_poll,
	.read = vb2_fop_read,
};

/* ------------------------------------------------------------------ */
/* The chain of the cameras                                            */
/* ------------------------------------------------------------------ */

/*
 * The timings of the video that the DSP of the HDX delivers.  They are
 * the standard ones of 720p and of 1080p, the two resolutions that the
 * decoder of the HDX can deliver.
 */
static void hdx_vcap_dv_timings(u32 width, u32 height,
				struct v4l2_dv_timings *dv)
{
	memset(dv, 0, sizeof(*dv));

	dv->type = V4L2_DV_BT_656_1120;
	dv->bt.width = width;
	dv->bt.height = height;
	dv->bt.interlaced = V4L2_DV_PROGRESSIVE;
	dv->bt.polarities = V4L2_DV_HSYNC_POS_POL | V4L2_DV_VSYNC_POS_POL;

	if (width >= 1920)
		dv->bt.pixelclock = 148500000;
	else
		dv->bt.pixelclock = 74250000;
}

/*
 * The configuration of the chain, the one of the firmware
 * (VIOP_adv7401SetMode and friends, see
 * docs/hdx-fisico/catalogo/02-transmisores-salida.md):
 *
 *   1. the amplifier (the THS7303) in the mode of the cable;
 *   2. the decoder (the ADV7401) in the mode of the cable and of the
 *      resolution;
 *   3. the crossbar (the Knute) with the timings and the counter of
 *      lines, which is the detector of the signal.
 *
 * The reset of the decoder (which the firmware does with a pulse of a
 * GPIO of the FPGA) is not done here: that GPIO is not modelled and the
 * driver of the FPGA does not expose it yet.
 */
/*
 * The value of one of the controls of a chip of the front end.  The chips
 * expose the type of the cable (HDX_CID_INPUT) and the channel of the
 * crossbar (HDX_CID_CHANNEL) as standard controls, so the capture node
 * pushes them the same way that the user would.
 */
static int hdx_vcap_set_ctrl(struct hdx_vcap *vcap, struct v4l2_subdev *sd,
			     u32 id, u32 value)
{
	struct v4l2_ctrl *ctrl;

	if (!sd || !sd->ctrl_handler)
		return 0;

	ctrl = v4l2_ctrl_find(sd->ctrl_handler, id);
	if (!ctrl)
		return 0;

	return v4l2_ctrl_s_ctrl(ctrl, value);
}

static int hdx_vcap_configure_chain(struct hdx_vcap *vcap)
{
	struct hdx_vcap_chain *chain;
	struct v4l2_dv_timings dv;
	int ret;

	chain = &vcap->chains[vcap->camera];

	hdx_vcap_dv_timings(vcap->fmt.fmt.pix.width,
			    vcap->fmt.fmt.pix.height, &dv);

	/*
	 * 1. the amplifier (the THS7303): the mode of the filter depends on
	 * the cable of the camera.
	 */
	if (chain->ths7303) {
		ret = hdx_vcap_set_ctrl(vcap, chain->ths7303, HDX_CID_INPUT,
					vcap->cable);
		if (ret)
			return ret;

		/*
		 * The timings are pushed too because the mode of the
		 * amplifier is applied when they arrive (and because the
		 * control only fires when its value changes).
		 */
		ret = v4l2_subdev_call(chain->ths7303, pad, s_dv_timings, 0,
				       &dv);
		if (ret && ret != -ENOTTY)
			return ret;
	}

	/*
	 * 2. the decoder (the ADV7401): the mode depends on the cable and
	 * on the resolution.
	 */
	if (chain->adv7401) {
		ret = hdx_vcap_set_ctrl(vcap, chain->adv7401, HDX_CID_INPUT,
					vcap->cable);
		if (ret)
			return ret;

		ret = v4l2_subdev_call(chain->adv7401, pad, s_dv_timings, 0,
				       &dv);
		if (ret && ret != -ENOTTY)
			return ret;
	}

	/*
	 * 3. the crossbar (the Knute): the timings, the channel that is
	 * routed and the counter of líneas, which is the detector de la
	 * señal.
	 */
	if (vcap->knute) {
		ret = hdx_vcap_set_ctrl(vcap, vcap->knute, HDX_CID_CHANNEL,
					chain->channel);
		if (ret)
			return ret;

		ret = v4l2_subdev_call(vcap->knute, pad, s_dv_timings, 0, &dv);
		if (ret && ret != -ENOTTY)
			return ret;
	}

	return 0;
}

/*
 * The state of the detector of the signal of the crossbar.  The Knute has
 * its own control (V4L2_CID_POWER_LINE_FREQUENCY) that it keeps updated
 * with the counter of lines of the selected channel.
 */
static bool hdx_vcap_hw_signal(struct hdx_vcap *vcap)
{
	struct v4l2_ctrl_handler *hdl;
	struct v4l2_ctrl *ctrl;

	if (!vcap->knute)
		return false;

	hdl = vcap->knute->ctrl_handler;
	if (!hdl)
		return false;

	ctrl = v4l2_ctrl_find(hdl, V4L2_CID_POWER_LINE_FREQUENCY);
	if (!ctrl)
		return false;

	return v4l2_ctrl_g_ctrl(ctrl) != V4L2_CID_POWER_LINE_FREQUENCY_DISABLED;
}

/* ------------------------------------------------------------------ */
/* The detection of the signal                                         */
/* ------------------------------------------------------------------ */

static void hdx_vcap_set_signal(struct hdx_vcap *vcap, bool signal)
{
	struct v4l2_ctrl *ctrl;
	unsigned long flags;

	spin_lock_irqsave(&vcap->list_lock, flags);
	if (vcap->signal == signal) {
		spin_unlock_irqrestore(&vcap->list_lock, flags);
		return;
	}
	vcap->signal = signal;
	spin_unlock_irqrestore(&vcap->list_lock, flags);

	/*
	 * The control is only for reading, so the "current" value (the one
	 * that the user reads) is set directly.  The handler of the
	 * controls is not touched with the lock of the node held: it can
	 * sleep, and this is not the context of an interrupt.
	 */
	ctrl = v4l2_ctrl_find(&vcap->ctrl_handler,
			      V4L2_CID_POWER_LINE_FREQUENCY);
	if (!ctrl)
		return;

	ctrl->cur.val = signal ? V4L2_CID_POWER_LINE_FREQUENCY_50HZ :
				 V4L2_CID_POWER_LINE_FREQUENCY_DISABLED;
}

static void hdx_vcap_detect_work(struct work_struct *work)
{
	struct hdx_vcap *vcap = container_of(to_delayed_work(work),
					     struct hdx_vcap, detect_work);
	unsigned long flags;
	bool signal;

	/*
	 * The counter of the crossbar is read with I2C: it cannot be read
	 * with the lock of the node held, or the delivery of the frames
	 * would have to wait for the transfer.
	 */
	signal = hdx_vcap_hw_signal(vcap);

	spin_lock_irqsave(&vcap->list_lock, flags);
	if (!signal && vcap->streaming && vcap->frames) {
		/*
		 * The counter of the crossbar does not move in the
		 * emulator (the FPGA does not model it), but the frames
		 * that the codec delivers are the proof that there is
		 * signal.
		 */
		signal = true;
	}

	/*
	 * The work rearms itself, so it must not do it when the node is
	 * going away: the cancel of the remove would not see the timer
	 * that is armed after it, and the work would write on memory that
	 * is already freed.  The flag is set with the same lock that the
	 * rearm takes, so the two can not cross.
	 */
	if (!vcap->stop)
		schedule_delayed_work(&vcap->detect_work,
				      msecs_to_jiffies(vcap->streaming ? 250 :
						       max(READ_ONCE(idle_detect_ms), 20U)));
	spin_unlock_irqrestore(&vcap->list_lock, flags);

	hdx_vcap_set_signal(vcap, signal);
}

/* ------------------------------------------------------------------ */
/* The interface with the driver of the codec                          */
/* ------------------------------------------------------------------ */

struct hdx_vcap *hdx_vcap_get(void)
{
	struct hdx_vcap *vcap = NULL;

	mutex_lock(&hdx_vcap_list_lock);
	if (!list_empty(&hdx_vcap_list)) {
		vcap = list_first_entry(&hdx_vcap_list, struct hdx_vcap, node);
		/*
		 * The reference keeps the module loaded *and* the device
		 * alive: the producer can keep the node while the platform
		 * device is unbound (the memory of the node would not be
		 * freed until the reference is released).
		 */
		if (vcap->dead || !try_module_get(THIS_MODULE))
			vcap = NULL;
		else
			get_device(vcap->dev);
	}
	mutex_unlock(&hdx_vcap_list_lock);

	return vcap;
}
EXPORT_SYMBOL_GPL(hdx_vcap_get);

void hdx_vcap_put(struct hdx_vcap *vcap)
{
	if (!vcap)
		return;

	put_device(vcap->dev);
	module_put(THIS_MODULE);
}
EXPORT_SYMBOL_GPL(hdx_vcap_put);

/**
 * hdx_vcap_set_producer - set (or clear) the producer of the frames
 * @vcap: the capture node
 * @producer: the producer, or NULL to clear it
 *
 * The producer is the driver of the codec: it is the one that drives the
 * hardware that brings the frames.  The node tells it when the stream of
 * the user starts and stops.
 *
 * There is only one producer: the hardware that brings the frames is one,
 * and two producers would fight for it.  A second one gets -EBUSY.
 *
 * Return: zero on success, a negative error otherwise.
 */
int hdx_vcap_set_producer(struct hdx_vcap *vcap,
			  const struct hdx_vcap_producer *producer)
{
	unsigned long flags;
	int ret = 0;

	if (!vcap)
		return -EINVAL;

	spin_lock_irqsave(&vcap->list_lock, flags);
	if (producer) {
		if (vcap->has_producer) {
			ret = -EBUSY;
		} else {
			vcap->producer = *producer;
			vcap->has_producer = true;
		}
	} else {
		memset(&vcap->producer, 0, sizeof(vcap->producer));
		vcap->has_producer = false;
	}
	spin_unlock_irqrestore(&vcap->list_lock, flags);

	return ret;
}
EXPORT_SYMBOL_GPL(hdx_vcap_set_producer);

/*
 * The producer is called with the lock of the node NOT held (the lock of
 * the queue of V4L2 is held, but that one is not the lock of the lists):
 * the producer starts a work that fills the buffers, and that work takes
 * the lock of the lists.
 */
static void hdx_vcap_producer_start(struct hdx_vcap *vcap)
{
	struct hdx_vcap_producer producer;
	unsigned long flags;

	spin_lock_irqsave(&vcap->list_lock, flags);
	producer = vcap->producer;
	spin_unlock_irqrestore(&vcap->list_lock, flags);

	if (!producer.start)
		return;

	producer.start(producer.priv, vcap->fmt.fmt.pix.width,
		       vcap->fmt.fmt.pix.height);
}

static void hdx_vcap_producer_stop(struct hdx_vcap *vcap)
{
	struct hdx_vcap_producer producer;
	unsigned long flags;

	spin_lock_irqsave(&vcap->list_lock, flags);
	producer = vcap->producer;
	spin_unlock_irqrestore(&vcap->list_lock, flags);

	if (!producer.stop)
		return;

	producer.stop(producer.priv);
}

/**
 * hdx_vcap_sync_buffer - keep the caches in sync with the DMA
 * @vcap: the capture node
 * @vb: the buffer
 * @dir: the direction of the transfer
 *
 * The e300 (the SoC del HDX) no tiene zonas de memoria coherente: el
 * códec escribe en la SDRAM con el DMA y la CPU tiene que invalidar la
 * caché para verlo (y al revés, antes de que el DMA escriba).
 */
static void hdx_vcap_sync_buffer(struct hdx_vcap *vcap,
				 struct vb2_buffer *vb,
				 enum dma_data_direction dir)
{
	dma_addr_t addr;
	unsigned int len;

	if (!vcap->dev)
		return;

	addr = vb2_dma_contig_plane_dma_addr(vb, 0);
	len = vb2_plane_size(vb, 0);

	if (!addr || !len)
		return;

	if (dir == DMA_TO_DEVICE)
		dma_sync_single_for_device(vcap->dev, addr, len, dir);
	else
		dma_sync_single_for_cpu(vcap->dev, addr, len, dir);
}

struct hdx_vcap_frame *hdx_vcap_frame_acquire(struct hdx_vcap *vcap)
{
	struct hdx_vcap_buffer *hbuf;
	unsigned long flags;

	if (!vcap)
		return NULL;

	spin_lock_irqsave(&vcap->list_lock, flags);
	/*
	 * The node is going away: there is no buffer to give and the
	 * memory of the node may be freed as soon as the producer releases
	 * it.
	 */
	if (vcap->dead) {
		spin_unlock_irqrestore(&vcap->list_lock, flags);
		return NULL;
	}

	if (list_empty(&vcap->free)) {
		spin_unlock_irqrestore(&vcap->list_lock, flags);
		return NULL;
	}

	hbuf = list_first_entry(&vcap->free, struct hdx_vcap_buffer, entry);
	list_move_tail(&hbuf->entry, &vcap->pending);
	hbuf->queued = false;
	hbuf->in_flight = true;
	atomic_inc(&vcap->inflight);
	spin_unlock_irqrestore(&vcap->list_lock, flags);

	/* the codec is going to write in the buffer */
	hdx_vcap_sync_buffer(vcap, &hbuf->v4l2_buffer.vb2_buf, DMA_TO_DEVICE);

	return &hbuf->frame;
}
EXPORT_SYMBOL_GPL(hdx_vcap_frame_acquire);

static void hdx_vcap_frame_finish(struct hdx_vcap_frame *frame, bool error)
{
	struct hdx_vcap_buffer *hbuf =
		container_of(frame, struct hdx_vcap_buffer, frame);
	struct hdx_vcap *vcap = hbuf->vcap;
	struct vb2_buffer *vb = &hbuf->v4l2_buffer.vb2_buf;
	unsigned long flags;
	bool changed = false;

	spin_lock_irqsave(&vcap->list_lock, flags);
	if (!hbuf->in_flight) {
		/*
		 * The stream was stopped while the codec was filling the
		 * buffer: it already went back to the queue of the user and
		 * it must not be completed twice.
		 */
		spin_unlock_irqrestore(&vcap->list_lock, flags);
		return;
	}
	hbuf->in_flight = false;
	list_del(&hbuf->entry);
	if (!error) {
		vcap->frames++;
		/*
		 * The number of the frame: the API of V4L2 uses it to
		 * detect the frames that are lost, so it has to grow with
		 * every frame that is published.
		 */
		hbuf->frame.sequence = vcap->sequence++;
		/*
		 * The codec is the master of the geometry: if it delivers a
		 * frame of a different size than the one that was
		 * negotiated, the node adopts it (the user can read the new
		 * geometry with VIDIOC_G_FMT).
		 */
		if (frame->width && frame->height &&
		    (frame->width != vcap->fmt.fmt.pix.width ||
		     frame->height != vcap->fmt.fmt.pix.height)) {
			vcap->fmt.fmt.pix.width = frame->width;
			vcap->fmt.fmt.pix.height = frame->height;
			vcap->fmt.fmt.pix.sizeimage =
				frame->width * frame->height * 3 / 2;
			changed = true;
		}
	}
	spin_unlock_irqrestore(&vcap->list_lock, flags);

	if (atomic_dec_and_test(&vcap->inflight))
		wake_up(&vcap->drain);

	if (changed)
		dev_info(vcap->dev, "the codec delivers %ux%u frames\n",
			 frame->width, frame->height);

	/* the CPU has to see what the codec wrote */
	hdx_vcap_sync_buffer(vcap, vb, DMA_FROM_DEVICE);

	if (error) {
		hbuf->v4l2_buffer.flags |= V4L2_BUF_FLAG_ERROR;
		vb2_buffer_done(vb, VB2_BUF_STATE_ERROR);
	} else {
		vb2_set_plane_payload(vb, 0,
				      min_t(unsigned long, frame->bytes,
					    vb2_plane_size(vb, 0)));
		vb->timestamp = ktime_get_ns();
		hbuf->v4l2_buffer.sequence = frame->sequence;
		vb2_buffer_done(vb, VB2_BUF_STATE_DONE);
	}
}

void hdx_vcap_frame_done(struct hdx_vcap_frame *frame)
{
	if (!frame)
		return;

	hdx_vcap_frame_finish(frame, false);
}
EXPORT_SYMBOL_GPL(hdx_vcap_frame_done);

void hdx_vcap_frame_error(struct hdx_vcap_frame *frame)
{
	if (!frame)
		return;

	hdx_vcap_frame_finish(frame, true);
}
EXPORT_SYMBOL_GPL(hdx_vcap_frame_error);

/* ------------------------------------------------------------------ */
/* The source of test                                                  */
/* ------------------------------------------------------------------ */

/*
 * The bars of colour of the ITU-R BT.601, the pattern that the design
 * document docs/hdx-fisico/diseno-drivers/02-v4l2-entrada.md proposes for
 * the emulator: the position of the bar encodes the channel of the origin,
 * so that the routing of the crossbar can be checked with a capture.
 */
static const u8 hdx_vcap_bars[8][3] = {
	{ 235, 128, 128 },	/* white */
	{ 210,  16, 146 },	/* yellow */
	{ 170, 166,  16 },	/* cyan */
	{   0, 128,  16 },	/* green */
	{  81,  90, 240 },	/* magenta */
	{  65, 240,  16 },	/* red */
	{  41,  16, 240 },	/* blue */
	{  16, 128, 128 },	/* black */
};

static void hdx_vcap_fill_pattern(struct hdx_vcap_buffer *hbuf)
{
	struct hdx_vcap_frame *frame = &hbuf->frame;
	struct vb2_buffer *vb = &hbuf->v4l2_buffer.vb2_buf;
	u8 *data = vb2_plane_vaddr(vb, 0);
	u32 width = frame->width;
	u32 height = frame->height;
	u32 x, y, bar, i;

	if (!data)
		return;

	for (y = 0; y < height; y++) {
		u8 *line = data + (size_t)y * width;

		for (x = 0; x < width; x++) {
			bar = (x * 8) / width;

			/* the luma of the bar, with a gradient inside it */
			line[x] = hdx_vcap_bars[bar][0];
		}
	}

	/* the plane of chroma */
	for (y = 0; y < height / 2; y++) {
		u8 *line = data + (size_t)width * height + (size_t)y * width;

		for (x = 0; x < width; x += 2) {
			bar = (x * 8) / width;

			line[x] = hdx_vcap_bars[bar][1];
			line[x + 1] = hdx_vcap_bars[bar][2];
		}
	}

	/* the number of the bar at the top, to identify the channel */
	for (i = 0; i < 8; i++) {
		u32 x0 = (width * i) / 8;
		u32 x1 = (width * (i + 1)) / 8;

		for (y = 0; y < height && y < 16; y++)
			memset(data + (size_t)y * width + x0, 0xff, x1 - x0);
	}

	/* the bytes that the pattern occupies in the buffer */
	frame->bytes = width * height * 3 / 2;
}

static void hdx_vcap_test_work(struct work_struct *work)
{
	struct hdx_vcap *vcap = container_of(to_delayed_work(work),
					     struct hdx_vcap, test_work);
	struct hdx_vcap_frame *frame;
	unsigned long flags;

	frame = hdx_vcap_frame_acquire(vcap);
	if (frame) {
		struct hdx_vcap_buffer *hbuf =
			container_of(frame, struct hdx_vcap_buffer, frame);

		hdx_vcap_fill_pattern(hbuf);
		hdx_vcap_frame_done(frame);
	}

	/*
	 * The same as in the work of the detector: the rearm happens with
	 * the lock of the node held, so that the stop of the stream (which
	 * takes the same lock before cancelling the work) can not miss the
	 * timer that is armed.
	 */
	spin_lock_irqsave(&vcap->list_lock, flags);
	if (vcap->test_running && !vcap->stop)
		schedule_delayed_work(&vcap->test_work, msecs_to_jiffies(40));
	spin_unlock_irqrestore(&vcap->list_lock, flags);
}

/* ------------------------------------------------------------------ */
/* The controls                                                        */
/* ------------------------------------------------------------------ */

static int hdx_vcap_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct hdx_vcap *vcap = container_of(ctrl->handler, struct hdx_vcap,
					     ctrl_handler);
	int ret = 0;

	switch (ctrl->id) {
	case HDX_CID_CAMERA:
		vcap->camera = ctrl->val;
		break;
	case HDX_CID_CABLE:
		vcap->cable = ctrl->val;
		break;
	default:
		return -EINVAL;
	}

	if (vcap->streaming)
		ret = hdx_vcap_configure_chain(vcap);

	return ret;
}

static const struct v4l2_ctrl_ops hdx_vcap_ctrl_ops = {
	.s_ctrl = hdx_vcap_s_ctrl,
};

static int hdx_vcap_ctrl_init(struct hdx_vcap *vcap)
{
	struct v4l2_ctrl_config cfg = {
		.id = HDX_CID_CAMERA,
		.name = "Camera",
		.type = V4L2_CTRL_TYPE_MENU,
		.min = 0,
		.max = HDX_VCAP_CAMERA_COUNT - 1,
		.def = HDX_VCAP_CAMERA_HDCI_1,
		.qmenu = hdx_vcap_camera_menu,
		.ops = &hdx_vcap_ctrl_ops,
	};
	struct v4l2_ctrl *ctrl;

	v4l2_ctrl_handler_init(&vcap->ctrl_handler, 4);

	if (!v4l2_ctrl_new_custom(&vcap->ctrl_handler, &cfg, NULL))
		return -EINVAL;

	cfg.id = HDX_CID_CABLE;
	cfg.name = "Cable";
	cfg.max = HDX_VIDEO_INPUT_COUNT - 1;
	cfg.def = HDX_VIDEO_INPUT_COMPONENT;
	cfg.qmenu = hdx_vcap_cable_menu;

	if (!v4l2_ctrl_new_custom(&vcap->ctrl_handler, &cfg, NULL))
		return -EINVAL;

	/*
	 * The state of the signal: the standard control of the frequency
	 * of the line, which is zero when there is no signal at all.
	 */
	ctrl = v4l2_ctrl_new_std_menu(&vcap->ctrl_handler, NULL,
				      V4L2_CID_POWER_LINE_FREQUENCY,
				      V4L2_CID_POWER_LINE_FREQUENCY_AUTO, 0,
				      V4L2_CID_POWER_LINE_FREQUENCY_DISABLED);
	if (!ctrl)
		return -EINVAL;

	/* The user can read it but not change it: it is the state. */
	ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	return 0;
}

/* ------------------------------------------------------------------ */
/* The binding of the subdevs                                          */
/* ------------------------------------------------------------------ */

/* The slots of the subdevs of the chain */
enum hdx_vcap_slot {
	HDX_VCAP_SLOT_THS7303_0,
	HDX_VCAP_SLOT_ADV7401_0,
	HDX_VCAP_SLOT_THS7303_1,
	HDX_VCAP_SLOT_ADV7401_1,
	HDX_VCAP_SLOT_KNUTE,
};

/**
 * struct hdx_vcap_async - the connection of one of the subdevs
 * @asc: the connection of the notifier of V4L2
 * @vcap: the capture node
 * @slot: which subdev of the chain is this one
 */
struct hdx_vcap_async {
	struct v4l2_async_connection asc;
	struct hdx_vcap *vcap;
	unsigned int slot;
};

static int hdx_vcap_async_bound(struct v4l2_async_notifier *notifier,
				struct v4l2_subdev *sd,
				struct v4l2_async_connection *asc)
{
	struct hdx_vcap_async *async = container_of(asc, struct hdx_vcap_async,
						    asc);
	struct hdx_vcap *vcap = async->vcap;

	switch (async->slot) {
	case HDX_VCAP_SLOT_THS7303_0:
		vcap->chains[0].ths7303 = sd;
		break;
	case HDX_VCAP_SLOT_ADV7401_0:
		vcap->chains[0].adv7401 = sd;
		break;
	case HDX_VCAP_SLOT_THS7303_1:
		vcap->chains[1].ths7303 = sd;
		break;
	case HDX_VCAP_SLOT_ADV7401_1:
		vcap->chains[1].adv7401 = sd;
		break;
	case HDX_VCAP_SLOT_KNUTE:
		vcap->knute = sd;
		break;
	default:
		return -EINVAL;
	}

	dev_dbg(vcap->dev, "bound %s\n", sd->name);

	return 0;
}

static void hdx_vcap_async_unbind(struct v4l2_async_notifier *notifier,
				   struct v4l2_subdev *sd,
				   struct v4l2_async_connection *asc)
{
	struct hdx_vcap_async *async = container_of(asc, struct hdx_vcap_async,
						    asc);
	struct hdx_vcap *vcap = async->vcap;

	switch (async->slot) {
	case HDX_VCAP_SLOT_THS7303_0:
		vcap->chains[0].ths7303 = NULL;
		break;
	case HDX_VCAP_SLOT_ADV7401_0:
		vcap->chains[0].adv7401 = NULL;
		break;
	case HDX_VCAP_SLOT_THS7303_1:
		vcap->chains[1].ths7303 = NULL;
		break;
	case HDX_VCAP_SLOT_ADV7401_1:
		vcap->chains[1].adv7401 = NULL;
		break;
	case HDX_VCAP_SLOT_KNUTE:
		vcap->knute = NULL;
		break;
	default:
		break;
	}
}

/*
 * The links of the graph:
 *
 *	ths7303[0] -> adv7401[0] -> knute[0] -+
 *	ths7303[1] -> adv7401[1] -> knute[1] -+
 *	                                       +-> knute[4] -> hdx-vcap[0]
 */
static int hdx_vcap_link(struct hdx_vcap *vcap)
{
	struct hdx_vcap_chain *chain;
	unsigned int i;
	int ret;

	for (i = 0; i < HDX_VCAP_MAX_CHAINS; i++) {
		chain = &vcap->chains[i];

		if (!chain->ths7303 || !chain->adv7401)
			continue;

		ret = media_create_pad_link(&chain->ths7303->entity, 0,
					    &chain->adv7401->entity, 0,
					    MEDIA_LNK_FL_ENABLED);
		if (ret)
			return ret;

		ret = media_create_pad_link(&chain->adv7401->entity, 1,
					    &vcap->knute->entity,
					    chain->channel,
					    MEDIA_LNK_FL_ENABLED);
		if (ret)
			return ret;
	}

	return media_create_pad_link(&vcap->knute->entity,
				    vcap->knute->entity.num_pads - 1,
				    &vcap->vdev.entity, 0,
				    MEDIA_LNK_FL_ENABLED);
}

static int hdx_vcap_async_complete(struct v4l2_async_notifier *notifier)
{
	struct hdx_vcap *vcap = container_of(notifier, struct hdx_vcap,
					     notifier);
	int ret;

	if (!vcap->knute)
		return -ENODEV;

	ret = hdx_vcap_link(vcap);
	if (ret)
		return ret;

	/* The nodes of the subdevs (/dev/v4l-subdevN) */
	return v4l2_device_register_subdev_nodes(&vcap->v4l2_dev);
}

static const struct v4l2_async_notifier_operations hdx_vcap_async_ops = {
	.bound = hdx_vcap_async_bound,
	.unbind = hdx_vcap_async_unbind,
	.complete = hdx_vcap_async_complete,
};

/*
 * The subdevs of the chain are named in the device tree, with a phandle
 * to each one of them.
 */
static int hdx_vcap_add_subdev(struct hdx_vcap *vcap, const char *property,
			       unsigned int slot)
{
	struct hdx_vcap_async *async;
	struct device_node *node;
	struct fwnode_handle *fwnode;
	u32 phandle;

	if (of_property_read_u32(vcap->dev->of_node, property, &phandle))
		return 0;

	node = of_find_node_by_phandle(phandle);
	if (!node)
		return -ENODEV;

	fwnode = of_fwnode_handle(of_node_get(node));
	of_node_put(node);

	async = v4l2_async_nf_add_fwnode(&vcap->notifier, fwnode,
					 struct hdx_vcap_async);
	if (IS_ERR(async))
		return PTR_ERR(async);

	async->vcap = vcap;
	async->slot = slot;

	return 0;
}

/* ------------------------------------------------------------------ */
/* The streaming                                                       */
/* ------------------------------------------------------------------ */

static int hdx_vcap_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct hdx_vcap *vcap = q->drv_priv;
	struct hdx_vcap_buffer *hbuf, *tmp;
	unsigned long flags;
	int ret;

	ret = hdx_vcap_configure_chain(vcap);
	if (ret) {
		/*
		 * The buffers that the user queued go back to vb2 in the
		 * state "queued", and they leave the lists of the driver.
		 */
		spin_lock_irqsave(&vcap->list_lock, flags);
		list_for_each_entry_safe(hbuf, tmp, &vcap->free, entry) {
			hbuf->queued = false;
			list_del_init(&hbuf->entry);
			vb2_buffer_done(&hbuf->v4l2_buffer.vb2_buf,
					VB2_BUF_STATE_QUEUED);
		}
		spin_unlock_irqrestore(&vcap->list_lock, flags);
		return ret;
	}

	spin_lock_irqsave(&vcap->list_lock, flags);
	vcap->streaming = true;
	vcap->frames = 0;
	vcap->sequence = 0;
	vcap->test_running = vcap->test_source;
	if (vcap->test_running)
		schedule_delayed_work(&vcap->test_work, 0);
	/* el detector puede estar en el ritmo sin flujo: como antes, a los 250 ms */
	if (!vcap->stop)
		mod_delayed_work(system_wq, &vcap->detect_work, msecs_to_jiffies(250));
	spin_unlock_irqrestore(&vcap->list_lock, flags);

	/*
	 * The producer (the driver of the codec) is told that the stream
	 * starts: from now on it drives the hardware that brings the
	 * frames and it fills the buffers of the node.
	 */
	hdx_vcap_producer_start(vcap);

	return 0;
}

static void hdx_vcap_stop_streaming(struct vb2_queue *q)
{
	struct hdx_vcap *vcap = q->drv_priv;
	struct hdx_vcap_buffer *hbuf, *tmp;
	unsigned long flags;

	/*
	 * The producer stops first: it may be in the middle of a frame, and
	 * that frame has to go back to the queue before the buffers are
	 * released.
	 */
	hdx_vcap_producer_stop(vcap);

	spin_lock_irqsave(&vcap->list_lock, flags);
	vcap->streaming = false;
	vcap->test_running = false;

	/*
	 * All the buffers that the driver had go back to the queue: the
	 * ones that the codec was filling and the ones that nobody filled.
	 */
	list_for_each_entry_safe(hbuf, tmp, &vcap->pending, entry) {
		struct vb2_buffer *vb = &hbuf->v4l2_buffer.vb2_buf;

		hbuf->in_flight = false;
		list_del(&hbuf->entry);
		if (atomic_dec_and_test(&vcap->inflight))
			wake_up(&vcap->drain);
		vb2_buffer_done(vb, VB2_BUF_STATE_QUEUED);
	}

	list_for_each_entry_safe(hbuf, tmp, &vcap->free, entry) {
		struct vb2_buffer *vb = &hbuf->v4l2_buffer.vb2_buf;

		hbuf->queued = false;
		list_del(&hbuf->entry);
		vb2_buffer_done(vb, VB2_BUF_STATE_QUEUED);
	}

	spin_unlock_irqrestore(&vcap->list_lock, flags);

	/*
	 * The work of the test source rearms itself, but it takes the lock
	 * of the node to do it and the flag has already been cleared with
	 * that lock, so the cancel can not miss the timer.
	 */
	cancel_delayed_work_sync(&vcap->test_work);
}

/* ------------------------------------------------------------------ */
/* The module                                                          */
/* ------------------------------------------------------------------ */

static int hdx_vcap_probe(struct platform_device *pdev)
{
	struct hdx_vcap *vcap;
	int ret;

	vcap = devm_kzalloc(&pdev->dev, sizeof(*vcap), GFP_KERNEL);
	if (!vcap)
		return -ENOMEM;

	vcap->dev = &pdev->dev;
	mutex_init(&vcap->lock);
	spin_lock_init(&vcap->list_lock);
	INIT_LIST_HEAD(&vcap->free);
	INIT_LIST_HEAD(&vcap->pending);
	INIT_LIST_HEAD(&vcap->node);
	atomic_set(&vcap->inflight, 0);
	init_waitqueue_head(&vcap->drain);
	vcap->camera = HDX_VCAP_CAMERA_HDCI_1;
	vcap->cable = HDX_VIDEO_INPUT_COMPONENT;

	/* The channel of the crossbar of every front end */
	vcap->chains[0].channel = 0;
	vcap->chains[1].channel = 1;

	strscpy(vcap->v4l2_dev.name, HDX_VCAP_DRIVER_NAME,
		sizeof(vcap->v4l2_dev.name));

	/* The media controller */
	strscpy(vcap->mdev.model, HDX_VCAP_MEDIA_NAME,
		sizeof(vcap->mdev.model));
	vcap->mdev.dev = &pdev->dev;

	media_device_init(&vcap->mdev);

	ret = media_device_register(&vcap->mdev);
	if (ret)
		return ret;

	/*
	 * The media controller has to be in the device of V4L2 before it is
	 * registered: that is what makes the subdevs that the framework of
	 * V4L2 adds later end up in the media controller.
	 */
	vcap->v4l2_dev.mdev = &vcap->mdev;

	ret = v4l2_device_register(&pdev->dev, &vcap->v4l2_dev);
	if (ret)
		goto err_media;

	/* The controls */
	ret = hdx_vcap_ctrl_init(vcap);
	if (ret)
		goto err_ctrl;

	vcap->vdev.ctrl_handler = &vcap->ctrl_handler;

	/* The queue of the buffers */
	vcap->queue.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	vcap->queue.io_modes = VB2_MMAP | VB2_DMABUF;
	vcap->queue.buf_struct_size = sizeof(struct hdx_vcap_buffer);
	vcap->queue.ops = &hdx_vcap_vb2_ops;
	vcap->queue.mem_ops = &vb2_dma_contig_memops;
	vcap->queue.min_queued_buffers = 2;
	vcap->queue.timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	vcap->queue.lock = &vcap->lock;
	vcap->queue.dev = &pdev->dev;
	vcap->queue.drv_priv = vcap;

	ret = vb2_queue_init(&vcap->queue);
	if (ret)
		goto err_ctrl;

	/* The format */
	hdx_vcap_prepare_format(&vcap->fmt);

	/* The node of video */
	strscpy(vcap->vdev.name, HDX_VCAP_VIDEO_NAME,
		sizeof(vcap->vdev.name));
	vcap->vdev.device_caps = V4L2_CAP_VIDEO_CAPTURE |
				 V4L2_CAP_STREAMING | V4L2_CAP_READWRITE;
	vcap->vdev.vfl_dir = VFL_DIR_RX;
	vcap->vdev.release = video_device_release_empty;
	vcap->vdev.fops = &hdx_vcap_fops;
	vcap->vdev.ioctl_ops = &hdx_vcap_ioctl_ops;
	vcap->vdev.v4l2_dev = &vcap->v4l2_dev;
	vcap->vdev.queue = &vcap->queue;
	vcap->vdev.lock = &vcap->lock;

	video_set_drvdata(&vcap->vdev, vcap);

	/*
	 * The pad of the node: it is the sink of the frames.  It has to be
	 * in place before the node is registered, because the registration
	 * adds the entity (and its pads) to the media controller.
	 */
	vcap->pad.flags = MEDIA_PAD_FL_SINK;
	ret = media_entity_pads_init(&vcap->vdev.entity, 1, &vcap->pad);
	if (ret)
		goto err_queue;

	ret = video_register_device(&vcap->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_pads;

	/* The subdevs of la cadena */
	v4l2_async_nf_init(&vcap->notifier, &vcap->v4l2_dev);
	vcap->notifier.ops = &hdx_vcap_async_ops;

	ret = hdx_vcap_add_subdev(vcap, "polycom,ths7303-0",
				  HDX_VCAP_SLOT_THS7303_0);
	if (ret)
		goto err_notifier;

	ret = hdx_vcap_add_subdev(vcap, "polycom,adv7401-0",
				  HDX_VCAP_SLOT_ADV7401_0);
	if (ret)
		goto err_notifier;

	ret = hdx_vcap_add_subdev(vcap, "polycom,ths7303-1",
				  HDX_VCAP_SLOT_THS7303_1);
	if (ret)
		goto err_notifier;

	ret = hdx_vcap_add_subdev(vcap, "polycom,adv7401-1",
				  HDX_VCAP_SLOT_ADV7401_1);
	if (ret)
		goto err_notifier;

	ret = hdx_vcap_add_subdev(vcap, "polycom,knute", HDX_VCAP_SLOT_KNUTE);
	if (ret)
		goto err_notifier;

	ret = v4l2_async_nf_register(&vcap->notifier);
	if (ret)
		goto err_notifier;

	/* The detector of the signal */
	INIT_DELAYED_WORK(&vcap->detect_work, hdx_vcap_detect_work);
	INIT_DELAYED_WORK(&vcap->test_work, hdx_vcap_test_work);
	schedule_delayed_work(&vcap->detect_work, msecs_to_jiffies(500));

	/* The source of test */
	vcap->test_source = hdx_vcap_test_source_param;
	if (vcap->test_source)
		dev_info(&pdev->dev,
			 "the frames are generated by the driver (test source)\n");

	/* The node is published for the driver of the codec */
	mutex_lock(&hdx_vcap_list_lock);
	list_add_tail(&vcap->node, &hdx_vcap_list);
	mutex_unlock(&hdx_vcap_list_lock);

	platform_set_drvdata(pdev, vcap);

	return 0;

err_notifier:
	v4l2_async_nf_unregister(&vcap->notifier);
	v4l2_async_nf_cleanup(&vcap->notifier);
	video_unregister_device(&vcap->vdev);
err_pads:
	media_entity_cleanup(&vcap->vdev.entity);
err_queue:
	vb2_queue_release(&vcap->queue);
err_ctrl:
	v4l2_ctrl_handler_free(&vcap->ctrl_handler);
	v4l2_device_unregister(&vcap->v4l2_dev);
err_media:
	media_device_unregister(&vcap->mdev);

	return ret;
}

static void hdx_vcap_remove(struct platform_device *pdev)
{
	struct hdx_vcap *vcap = platform_get_drvdata(pdev);
	unsigned long flags;

	/*
	 * The node is going away: with the lock of the node held, so that
	 * the works (which take the same lock to rearm themselves) can not
	 * cross with this, and so that the codec stops asking for frames.
	 */
	spin_lock_irqsave(&vcap->list_lock, flags);
	vcap->stop = true;
	vcap->test_running = false;
	vcap->dead = true;
	spin_unlock_irqrestore(&vcap->list_lock, flags);

	mutex_lock(&hdx_vcap_list_lock);
	list_del(&vcap->node);
	mutex_unlock(&hdx_vcap_list_lock);

	/*
	 * The producer (the driver of the codec) must not be called any
	 * more: the node is going away.  It is stopped first (it may be in
	 * the middle of a frame) and then forgotten.
	 */
	hdx_vcap_producer_stop(vcap);
	hdx_vcap_set_producer(vcap, NULL);

	/*
	 * The works rearm themselves, so the cancel has to come after the
	 * flag: with it, the timer that the work arms is always visible to
	 * the cancel, and the work can not write on memory that is already
	 * freed.
	 */
	cancel_delayed_work_sync(&vcap->detect_work);
	cancel_delayed_work_sync(&vcap->test_work);

	/*
	 * The frames that the codec was filling: the codec has to finish
	 * them before the queue of the buffers is released.
	 */
	wait_event(vcap->drain, atomic_read(&vcap->inflight) == 0);

	v4l2_async_nf_unregister(&vcap->notifier);
	v4l2_async_nf_cleanup(&vcap->notifier);

	video_unregister_device(&vcap->vdev);
	vb2_queue_release(&vcap->queue);
	v4l2_ctrl_handler_free(&vcap->ctrl_handler);
	media_device_unregister(&vcap->mdev);
	v4l2_device_unregister(&vcap->v4l2_dev);
}

static const struct of_device_id hdx_vcap_of_match[] = {
	{ .compatible = "polycom,hdx-video" },
	{ }
};

static struct platform_driver hdx_vcap_pdrv = {
	.probe = hdx_vcap_probe,
	.remove = hdx_vcap_remove,
	.driver = {
		.name = HDX_VCAP_DRIVER_NAME,
		.of_match_table = hdx_vcap_of_match,
	},
};

module_platform_driver(hdx_vcap_pdrv);

MODULE_DESCRIPTION("Capture node of the cameras of the Polycom HDX");
MODULE_AUTHOR("Polycom HDX clean-room reimplementation");
MODULE_LICENSE("GPL");
