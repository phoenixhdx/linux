// SPDX-License-Identifier: GPL-2.0
/*
 * The cameras of the Polycom HDX as standard V4L2 capture devices, served by
 * the DM642 DSPs with the camera firmware (hdx/dm642-cam.out).
 *
 * The hardware is a pool: the driver registers "nodes" video devices and
 * keeps the DM642s of "dsps" as units.  A stream takes a free unit when it
 * starts (STREAMON): it boots the camera firmware on it (remoteproc), routes
 * the selected camera to it on the Knute (its output N is the DM642 #N),
 * configures the format and starts the capture.  It gives the unit back
 * (firmware stopped, Knute output off) when it stops.  With no free unit
 * STREAMON fails with EBUSY: every stream runs on its own DSP, until the
 * hardware runs out.
 *
 * Formats (the DSP produces them): MJPEG (JFIF, quality and 4:2:0/4:2:2 by
 * the standard JPEG controls), YUYV, UYVY, NV12, NV16, YUV420 and YUV422P;
 * sizes: the one of the source (the active size the Knute generates for the
 * input) or its half and, only for NV12 from a 1920x1080 source and when asked
 * for exactly, 1536x864 and 1280x720 (scaled by the DSP; the firmware says in
 * caps that it can, or STREAMON fails with EOPNOTSUPP); frame rate: the source divided by an integer
 * (S_PARM).
 *
 * The protocol with the firmware is include/media/hdx-dm642-cam-proto.h:
 * a control block in the memory of the DSP (read and written through
 * dm642_rproc, which owns the BAR0 window), a ring of host buffers that the
 * DSP fills with its PCI master, and a ring of done entries.  The DSP asks
 * for an interrupt after each frame (ti_dm642_link tells this driver); the
 * driver also polls, the interrupt of the board is not wired.
 *
 * See docs/hdx-fisico/diseno-drivers/39-camara-v4l2-dm642.md.
 */

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/remoteproc.h>
#include <linux/remoteproc/dm642.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <media/hdx-dm642-cam-proto.h>
#include <media/i2c/hdx-video.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#include "../ti/ti_dm642_link.h"

#define DRV_NAME		"hdx-dm642-cam"
#define HDXCAM_MAX_UNITS	4
#define HDXCAM_MAX_NODES	8
#define HDXCAM_NUM_INPUTS	3		/* the three PixelWorks */

static int dsps[HDXCAM_MAX_UNITS] = { 0, 2, 3 };
static int num_dsps = 3;
module_param_array(dsps, int, &num_dsps, 0444);
MODULE_PARM_DESC(dsps, "the DM642s of the pool (0..3; the #1 drives DVI 2)");

static unsigned int nodes = 3;
module_param(nodes, uint, 0444);
MODULE_PARM_DESC(nodes, "how many video devices (simultaneous streams)");

static char *firmware = "hdx/dm642-cam.out";
module_param(firmware, charp, 0444);
MODULE_PARM_DESC(firmware, "the camera firmware of the DM642");

static unsigned int poll_ms = 5;
module_param(poll_ms, uint, 0644);
MODULE_PARM_DESC(poll_ms, "how often the done ring is looked at, in milliseconds");

/*
 * How the DSP uses the PCI bus; read at STREAMON, for all the streams.  All 0
 * (the default): whole transfers back to back, as always.  If any is set, a
 * firmware that can not do it is refused: going on at full speed is just what
 * these are meant to avoid.
 */
static unsigned int xfer_chunk;
module_param(xfer_chunk, uint, 0644);
MODULE_PARM_DESC(xfer_chunk, "PCI: bytes per piece, 1024..61440, a multiple of 4 (0: no limit)");

static unsigned int xfer_gap_us;
module_param(xfer_gap_us, uint, 0644);
MODULE_PARM_DESC(xfer_gap_us, "PCI: pause after each piece, in microseconds (0..2000)");

static unsigned int deadline_us;
module_param(deadline_us, uint, 0644);
MODULE_PARM_DESC(deadline_us, "drop a frame that is not out this long after the DSP took it, in microseconds (0: never)");

/* ------------------------------------------------------------------ */
/* the formats                                                         */

struct hdxcam_fmt {
	u32 fourcc;
	bool compressed;
	u8 bpl_num, bpl_den;	/* luma bytes per line = width * num / den */
	u8 sz_num, sz_den;	/* sizeimage = bytesperline * height * num / den */
};

static const struct hdxcam_fmt hdxcam_fmts[] = {
	{ V4L2_PIX_FMT_MJPEG, true, 0, 1, 0, 1 },
	{ V4L2_PIX_FMT_YUYV, false, 2, 1, 1, 1 },
	{ V4L2_PIX_FMT_UYVY, false, 2, 1, 1, 1 },
	{ V4L2_PIX_FMT_NV12, false, 1, 1, 3, 2 },
	{ V4L2_PIX_FMT_NV16, false, 1, 1, 2, 1 },
	{ V4L2_PIX_FMT_YUV420, false, 1, 1, 3, 2 },
	{ V4L2_PIX_FMT_YUV422P, false, 1, 1, 2, 1 },
};

static const struct hdxcam_fmt *hdxcam_find_fmt(u32 fourcc)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(hdxcam_fmts); i++)
		if (hdxcam_fmts[i].fourcc == fourcc)
			return &hdxcam_fmts[i];
	return NULL;
}

/* ------------------------------------------------------------------ */
/* the pool                                                            */

struct hdxcam_unit {
	int idx;			/* DM642 #idx, Knute output idx */
	struct rproc *rproc;
	struct ti_dm642_link *ln;
	struct hdxcam_dev *owner;	/* NULL: free */
	char prev_fw[64];		/* the firmware name it had, to give it back */
};

struct hdxcam_buf {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

struct hdxcam_dev {
	struct video_device vdev;
	struct vb2_queue queue;
	struct mutex lock;		/* the ioctls and the queue */
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *ctrl_quality;
	struct v4l2_ctrl *ctrl_chroma;

	struct v4l2_pix_format pix;
	unsigned int input;
	struct v4l2_fract tpf;		/* the frame interval asked for */

	/* while streaming */
	struct hdxcam_unit *unit;
	spinlock_t slock;		/* pending */
	struct list_head pending;	/* queued by the user, not given to the DSP yet */
	struct mutex ring_lock;		/* the rings in the DSP and bufs[] */
	struct hdxcam_buf *bufs[VB2_MAX_FRAME];	/* given to the DSP, by cookie */
	u32 q_head, d_tail;
	bool streaming;
	struct work_struct work;
	struct delayed_work poll;
	u32 last_sequence;
	__le32 stats[sizeof(struct hdxcam_ctl) / 4];	/* under ring_lock; 0: no stream yet */
	int stats_unit;
};

static struct platform_device *hdxcam_pdev;
static struct v4l2_device hdxcam_v4l2;
static struct hdxcam_unit hdxcam_units[HDXCAM_MAX_UNITS];
static unsigned int hdxcam_nunits;
static DEFINE_MUTEX(hdxcam_pool_lock);
static struct hdxcam_dev *hdxcam_devs[HDXCAM_MAX_NODES];
static struct device *hdxcam_dma_dev;	/* the PCI device that maps the buffers */

/* ------------------------------------------------------------------ */
/* the control block in the DSP                                        */

static int ctl_rd(struct hdxcam_unit *u, u32 off, u32 *v)
{
	__le32 le;
	int ret = dm642_rproc_mem_read(u->rproc, HDXCAM_CTL_ADDR + off, &le, 4);

	*v = le32_to_cpu(le);
	return ret;
}

static int ctl_wr(struct hdxcam_unit *u, u32 off, u32 v)
{
	__le32 le = cpu_to_le32(v);

	return dm642_rproc_mem_write(u->rproc, HDXCAM_CTL_ADDR + off, &le, 4);
}

static int ctl_wait(struct hdxcam_unit *u, u32 off, u32 want, unsigned int ms)
{
	u32 v = ~want;

	while (ms) {
		if (!ctl_rd(u, off, &v) && v == want)
			return 0;
		msleep(10);
		ms = ms > 10 ? ms - 10 : 0;
	}
	return -ETIMEDOUT;
}

/*
 * The statistics: a copy of the control block, taken when debugfs is read
 * and at the end of the stream.  Called with ring_lock held.
 */
static void hdxcam_snapshot(struct hdxcam_dev *cam, struct hdxcam_unit *u)
{
	if (!dm642_rproc_mem_read(u->rproc, HDXCAM_CTL_ADDR, cam->stats, sizeof(cam->stats)))
		cam->stats_unit = u->idx;
}

static u32 hdxcam_stat(struct hdxcam_dev *cam, u32 off)
{
	return le32_to_cpu(cam->stats[off / 4]);
}

/* ------------------------------------------------------------------ */
/* the format arithmetic                                               */

static void hdxcam_src_size(struct hdxcam_dev *cam, unsigned int *w, unsigned int *h)
{
	if (hdx_knute_get_input_size(cam->input, w, h) || *w < 64 || *h < 64 ||
	    *w > 1920 || *h > 1080) {
		*w = 1280;
		*h = 720;
	}
}

/* the sizes the DSP scales a 1920x1080 source to, besides the half */
static const struct {
	unsigned int w, h;
} hdxcam_scaled[] = {
	{ 1536, 864 },
	{ 1280, 720 },
};

static bool hdxcam_is_scaled(u32 fourcc, unsigned int w, unsigned int h,
			     unsigned int sw, unsigned int sh)
{
	unsigned int i;

	if (fourcc != V4L2_PIX_FMT_NV12 || sw != 1920 || sh != 1080)
		return false;
	for (i = 0; i < ARRAY_SIZE(hdxcam_scaled); i++)
		if (hdxcam_scaled[i].w == w && hdxcam_scaled[i].h == h)
			return true;
	return false;
}

static void hdxcam_fill_pix(struct hdxcam_dev *cam, struct v4l2_pix_format *p)
{
	const struct hdxcam_fmt *f = hdxcam_find_fmt(p->pixelformat);
	unsigned int sw, sh;

	if (!f) {
		f = &hdxcam_fmts[0];
		p->pixelformat = f->fourcc;
	}
	hdxcam_src_size(cam, &sw, &sh);
	/* a scaled size asked for exactly, or the source or its half, whichever is nearer */
	if (hdxcam_is_scaled(p->pixelformat, p->width, p->height, sw, sh)) {
		;
	} else if (p->width && p->width <= (sw * 3) / 4) {
		p->width = sw / 2;
		p->height = sh / 2;
	} else {
		p->width = sw;
		p->height = sh;
	}
	p->field = V4L2_FIELD_NONE;
	if (f->compressed) {
		p->bytesperline = 0;
		/*
		 * One byte per pixel: a q75 720p frame is ~90 KB, q100 4:2:2 stays
		 * under it; the CMA is small (64 MiB shared with the mixer and the
		 * DSP pools) and 2 bytes per pixel ran it out with three streams.
		 */
		p->sizeimage = p->width * p->height;
		p->colorspace = V4L2_COLORSPACE_JPEG;
		p->quantization = V4L2_QUANTIZATION_FULL_RANGE;
	} else {
		p->bytesperline = p->width * f->bpl_num / f->bpl_den;
		p->sizeimage = p->bytesperline * p->height * f->sz_num / f->sz_den;
		p->colorspace = p->height >= 720 ? V4L2_COLORSPACE_REC709 :
						   V4L2_COLORSPACE_SMPTE170M;
		p->quantization = V4L2_QUANTIZATION_LIM_RANGE;
	}
	p->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	p->xfer_func = V4L2_XFER_FUNC_DEFAULT;
}

/* ------------------------------------------------------------------ */
/* the rings                                                           */

/* the user's buffers to the DSP, while there is room in its ring */
static void hdxcam_push(struct hdxcam_dev *cam)
{
	struct hdxcam_unit *u = cam->unit;
	u32 q_tail;

	if (!u || ctl_rd(u, HDXCAM_OFF(q_tail), &q_tail))
		return;
	while (cam->q_head - q_tail < HDXCAM_NQ) {
		struct hdxcam_buf *b;
		unsigned long flags;
		struct hdxcam_qent e;
		dma_addr_t a;
		u32 slot;

		spin_lock_irqsave(&cam->slock, flags);
		b = list_first_entry_or_null(&cam->pending, struct hdxcam_buf, list);
		if (b)
			list_del(&b->list);
		spin_unlock_irqrestore(&cam->slock, flags);
		if (!b)
			break;
		a = vb2_dma_contig_plane_dma_addr(&b->vb.vb2_buf, 0);
		e.addr = cpu_to_le32((u32)a);
		e.length = cpu_to_le32(vb2_plane_size(&b->vb.vb2_buf, 0));
		e.cookie = cpu_to_le32(b->vb.vb2_buf.index);
		e.rsvd = 0;
		cam->bufs[b->vb.vb2_buf.index] = b;
		slot = HDXCAM_OFF(q) + (cam->q_head % HDXCAM_NQ) * sizeof(e);
		if (dm642_rproc_mem_write(u->rproc, HDXCAM_CTL_ADDR + slot, &e, sizeof(e)))
			break;
		cam->q_head++;
		ctl_wr(u, HDXCAM_OFF(q_head), cam->q_head);	/* after the entry */
	}
}

/* the done entries back to the user */
static void hdxcam_reap(struct hdxcam_dev *cam)
{
	struct hdxcam_unit *u = cam->unit;
	u32 d_head;

	if (!u || ctl_rd(u, HDXCAM_OFF(d_head), &d_head))
		return;
	while (cam->d_tail != d_head) {
		struct hdxcam_dent e;
		struct hdxcam_buf *b;
		u32 slot = HDXCAM_OFF(d) + (cam->d_tail % HDXCAM_ND) * sizeof(e);
		u32 cookie, used, flags;

		if (dm642_rproc_mem_read(u->rproc, HDXCAM_CTL_ADDR + slot, &e, sizeof(e)))
			break;
		cookie = le32_to_cpu(e.cookie);
		used = le32_to_cpu(e.bytesused);
		flags = le32_to_cpu(e.flags);
		cam->d_tail++;
		ctl_wr(u, HDXCAM_OFF(d_tail), cam->d_tail);
		if (cookie >= VB2_MAX_FRAME || !(b = cam->bufs[cookie])) {
			dev_warn_ratelimited(&cam->vdev.dev, "done entry with a bad cookie %u\n", cookie);
			continue;
		}
		cam->bufs[cookie] = NULL;
		b->vb.sequence = le32_to_cpu(e.sequence);
		b->vb.field = V4L2_FIELD_NONE;
		b->vb.vb2_buf.timestamp = ktime_get_ns();
		vb2_set_plane_payload(&b->vb.vb2_buf, 0,
				      min_t(u32, used, vb2_plane_size(&b->vb.vb2_buf, 0)));
		vb2_buffer_done(&b->vb.vb2_buf, (flags & HDXCAM_DONE_ERROR) || !used ?
				VB2_BUF_STATE_ERROR : VB2_BUF_STATE_DONE);
	}
}

static void hdxcam_work(struct work_struct *w)
{
	struct hdxcam_dev *cam = container_of(w, struct hdxcam_dev, work);

	mutex_lock(&cam->ring_lock);
	if (cam->streaming) {
		hdxcam_reap(cam);
		hdxcam_push(cam);
	}
	mutex_unlock(&cam->ring_lock);
}

static void hdxcam_poll(struct work_struct *w)
{
	struct hdxcam_dev *cam = container_of(to_delayed_work(w), struct hdxcam_dev, poll);

	hdxcam_work(&cam->work);
	if (READ_ONCE(cam->streaming))
		schedule_delayed_work(&cam->poll, msecs_to_jiffies(poll_ms ?: 1));
}

/* the DSP asked for an interrupt (atomic context) */
static void hdxcam_irq(void *data)
{
	struct hdxcam_dev *cam = data;

	if (READ_ONCE(cam->streaming))
		schedule_work(&cam->work);
}

/* ------------------------------------------------------------------ */
/* the units                                                           */

static struct hdxcam_unit *hdxcam_take_unit(struct hdxcam_dev *cam)
{
	struct hdxcam_unit *u = NULL;
	unsigned int i;

	mutex_lock(&hdxcam_pool_lock);
	for (i = 0; i < hdxcam_nunits; i++) {
		struct hdxcam_unit *c = &hdxcam_units[i];

		if (c->owner)
			continue;
		/* a DSP that runs something else (the DVI 2, a test) is not free */
		if (c->rproc->state == RPROC_RUNNING)
			continue;
		c->owner = cam;
		u = c;
		break;
	}
	mutex_unlock(&hdxcam_pool_lock);
	return u;
}

static void hdxcam_give_unit(struct hdxcam_unit *u)
{
	mutex_lock(&hdxcam_pool_lock);
	u->owner = NULL;
	mutex_unlock(&hdxcam_pool_lock);
}

static int hdxcam_unit_start(struct hdxcam_dev *cam, struct hdxcam_unit *u)
{
	struct device *dev = &cam->vdev.dev;
	unsigned int sw, sh, dec = 1;
	u32 pace_chunk = READ_ONCE(xfer_chunk), pace_gap = READ_ONCE(xfer_gap_us);
	u32 pace_dl = READ_ONCE(deadline_us);
	u32 v, fps, caps, need = 0;
	int ret;

	hdxcam_src_size(cam, &sw, &sh);
	if (cam->pix.pixelformat == V4L2_PIX_FMT_NV12 &&
	    hdxcam_is_scaled(V4L2_PIX_FMT_NV12, cam->pix.width, cam->pix.height, 1920, 1080)) {
		/* with a 1280x720 source, that size is the source itself */
		if (sw == 1920 && sh == 1080)
			need |= HDXCAM_CAP_SCALE;
		else if (cam->pix.width != sw || cam->pix.height != sh)
			return -EINVAL;		/* the source changed since S_FMT */
	}
	if (pace_chunk || pace_gap || pace_dl) {
		if ((pace_chunk && (pace_chunk < HDXCAM_XFER_CHUNK_MIN ||
				    pace_chunk > HDXCAM_XFER_CHUNK_MAX || (pace_chunk & 3))) ||
		    pace_gap > HDXCAM_XFER_GAP_MAX || pace_dl > 1000000) {
			dev_err(dev, "bad xfer_chunk, xfer_gap_us or deadline_us\n");
			return -EINVAL;
		}
		need |= HDXCAM_CAP_PACE;
	}

	strscpy(u->prev_fw, u->rproc->firmware ?: "", sizeof(u->prev_fw));
	ret = rproc_set_firmware(u->rproc, firmware);
	if (!ret)
		ret = rproc_boot(u->rproc);
	if (ret) {
		dev_err(dev, "DM642 #%d: the camera firmware did not boot (%d)\n", u->idx, ret);
		return ret;
	}
	if (ctl_wait(u, HDXCAM_OFF(magic), HDXCAM_MAGIC, 2000) ||
	    ctl_wait(u, HDXCAM_OFF(state), HDXCAM_ST_IDLE, 2000)) {
		dev_err(dev, "DM642 #%d: the firmware is not a camera firmware\n", u->idx);
		ret = -ENODEV;
		goto err_boot;
	}
	/* an older firmware has 0 there (it clears the block when it boots) */
	ret = ctl_rd(u, HDXCAM_OFF(caps), &caps);
	if (!ret && (caps & need) != need) {
		dev_err(dev, "DM642 #%d: the firmware can not do this (caps %#x, needed %#x)\n",
			u->idx, caps, need);
		ret = -EOPNOTSUPP;
	}
	if (ret)
		goto err_boot;
	ret = hdx_knute_route(u->idx, cam->input);
	if (ret) {
		dev_err(dev, "DM642 #%d: the Knute route failed (%d)\n", u->idx, ret);
		goto err_boot;
	}

	/* the decimation from the frame rate of the source (once it is seen) */
	fps = 30000;
	ctl_wait(u, HDXCAM_OFF(src_width), sw, 500);
	if (!ctl_rd(u, HDXCAM_OFF(src_fps_x1000), &v) && v > 1000)
		fps = v;
	if (cam->tpf.numerator && cam->tpf.denominator)
		dec = DIV_ROUND_CLOSEST(fps * cam->tpf.numerator,
					cam->tpf.denominator * 1000);
	dec = clamp(dec, 1u, 60u);

	cam->q_head = 0;
	cam->d_tail = 0;
	cam->last_sequence = 0;
	ret = ctl_wr(u, HDXCAM_OFF(q_head), 0);
	ret |= ctl_wr(u, HDXCAM_OFF(d_tail), 0);
	ret |= ctl_wr(u, HDXCAM_OFF(cfg_src_width), sw);	/* v1.1: the Knute knows the active size */
	ret |= ctl_wr(u, HDXCAM_OFF(cfg_src_height), sh);
	ret |= ctl_wr(u, HDXCAM_OFF(cfg_format), cam->pix.pixelformat);
	ret |= ctl_wr(u, HDXCAM_OFF(cfg_width), cam->pix.width);
	ret |= ctl_wr(u, HDXCAM_OFF(cfg_height), cam->pix.height);
	ret |= ctl_wr(u, HDXCAM_OFF(cfg_bytesperline), cam->pix.bytesperline);
	ret |= ctl_wr(u, HDXCAM_OFF(cfg_sizeimage), cam->pix.sizeimage);
	ret |= ctl_wr(u, HDXCAM_OFF(cfg_decimation), dec);
	ret |= ctl_wr(u, HDXCAM_OFF(cfg_quality), v4l2_ctrl_g_ctrl(cam->ctrl_quality));
	ret |= ctl_wr(u, HDXCAM_OFF(cfg_flags),
		      v4l2_ctrl_g_ctrl(cam->ctrl_chroma) == V4L2_JPEG_CHROMA_SUBSAMPLING_422 ?
		      HDXCAM_CFG_JPEG422 : 0);
	if (caps & HDXCAM_CAP_PACE) {
		ret |= ctl_wr(u, HDXCAM_OFF(cfg_xfer_chunk), pace_chunk);
		ret |= ctl_wr(u, HDXCAM_OFF(cfg_xfer_gap_us), pace_gap);
		ret |= ctl_wr(u, HDXCAM_OFF(cfg_deadline_us), pace_dl);
	}
	if (ret) {
		ret = -EIO;
		goto err_route;
	}

	cam->unit = u;
	cam->streaming = true;
	mutex_lock(&cam->ring_lock);
	hdxcam_push(cam);
	mutex_unlock(&cam->ring_lock);

	if (!ctl_rd(u, HDXCAM_OFF(cmd_ack), &v)) {
		ctl_wr(u, HDXCAM_OFF(cmd), HDXCAM_CMD_START);
		ctl_wr(u, HDXCAM_OFF(cmd_seq), v + 1);
		if (ctl_wait(u, HDXCAM_OFF(cmd_ack), v + 1, 1000) ||
		    ctl_rd(u, HDXCAM_OFF(state), &v) || v != HDXCAM_ST_STREAMING) {
			u32 err = 0;

			ctl_rd(u, HDXCAM_OFF(err), &err);
			dev_err(dev, "DM642 #%d: START refused (state %u, err %u)\n", u->idx, v, err);
			ret = err == HDXCAM_ERR_FORMAT ? -EINVAL : -EIO;
			goto err_stream;
		}
	}
	ti_dm642_link_set_client(u->ln, hdxcam_irq, cam);
	schedule_delayed_work(&cam->poll, msecs_to_jiffies(poll_ms ?: 1));
	dev_info(dev, "streaming %.4s %ux%u (1/%u of %u.%03u Hz) on the DM642 #%d, camera %u\n",
		 (char *)&cam->pix.pixelformat, cam->pix.width, cam->pix.height, dec,
		 fps / 1000, fps % 1000, u->idx, cam->input + 1);
	return 0;

err_stream:
	mutex_lock(&cam->ring_lock);	/* nobody is reading the DSP from here on */
	cam->streaming = false;
	cam->unit = NULL;
	mutex_unlock(&cam->ring_lock);
err_route:
	hdx_knute_route(u->idx, -1);
err_boot:
	rproc_shutdown(u->rproc);
	if (u->prev_fw[0])
		rproc_set_firmware(u->rproc, u->prev_fw);
	return ret;
}

static void hdxcam_unit_stop(struct hdxcam_dev *cam)
{
	struct hdxcam_unit *u = cam->unit;
	u32 v;

	if (!u)
		return;
	ti_dm642_link_set_client(u->ln, NULL, NULL);
	WRITE_ONCE(cam->streaming, false);
	cancel_delayed_work_sync(&cam->poll);
	cancel_work_sync(&cam->work);
	if (!ctl_rd(u, HDXCAM_OFF(cmd_ack), &v)) {
		ctl_wr(u, HDXCAM_OFF(cmd), HDXCAM_CMD_STOP);
		ctl_wr(u, HDXCAM_OFF(cmd_seq), v + 1);
		ctl_wait(u, HDXCAM_OFF(cmd_ack), v + 1, 500);
	}
	mutex_lock(&cam->ring_lock);	/* and nobody is reading the DSP from here on */
	hdxcam_snapshot(cam, u);
	cam->unit = NULL;
	mutex_unlock(&cam->ring_lock);
	hdx_knute_route(u->idx, -1);
	rproc_shutdown(u->rproc);
	if (u->prev_fw[0])
		rproc_set_firmware(u->rproc, u->prev_fw);
}

/* ------------------------------------------------------------------ */
/* debugfs: hdx-dm642-cam/stats                                        */

static struct dentry *hdxcam_debugfs;

static int stats_show(struct seq_file *s, void *unused)
{
	static const struct {
		const char *name;
		u32 off;
	} f[] = {
		{ "frames", HDXCAM_OFF(st_frames) },
		{ "posted", HDXCAM_OFF(st_posted) },
		{ "late", HDXCAM_OFF(st_late) },
		{ "nobuf", HDXCAM_OFF(st_nobuf) },
		{ "skipped", HDXCAM_OFF(st_skipped) },
		{ "deadline", HDXCAM_OFF(st_deadline) },
		{ "vp_err", HDXCAM_OFF(st_vp_err) },
		{ "overrun", HDXCAM_OFF(st_overrun) },
		{ "restarts", HDXCAM_OFF(st_restarts) },
		{ "xfer_err", HDXCAM_OFF(st_xfer_err) },
		{ "proc_us", HDXCAM_OFF(st_last_proc_us) },
		{ "proc_max_us", HDXCAM_OFF(st_proc_max_us) },
		{ "luma_us", HDXCAM_OFF(st_luma_us) },
		{ "chroma_us", HDXCAM_OFF(st_chroma_us) },
		{ "fetch_wait_us", HDXCAM_OFF(st_fetch_wait_us) },
		{ "xfer_wait_us", HDXCAM_OFF(st_last_xfer_us) },
		{ "pieces", HDXCAM_OFF(st_pieces) },
		{ "piece_us", HDXCAM_OFF(st_piece_us) },
		{ "piece_max_us", HDXCAM_OFF(st_piece_max_us) },
		{ "selftest", HDXCAM_OFF(st_selftest) },
	};
	unsigned int n, i;

	for (n = 0; n < HDXCAM_MAX_NODES; n++) {
		struct hdxcam_dev *cam = hdxcam_devs[n];
		u32 fcc;

		if (!cam)
			continue;
		mutex_lock(&cam->ring_lock);
		if (cam->streaming && cam->unit)
			hdxcam_snapshot(cam, cam->unit);
		fcc = hdxcam_stat(cam, HDXCAM_OFF(cfg_format));
		if (hdxcam_stat(cam, HDXCAM_OFF(magic)) == HDXCAM_MAGIC) {
			seq_printf(s, "%s: %s, DM642 #%d, fw %08x, caps %#x, %p4cc %ux%u, source %ux%u at %u mHz, chunk %u, gap %u us, deadline %u us\n",
				   video_device_node_name(&cam->vdev),
				   cam->streaming ? "streaming" : "stopped", cam->stats_unit,
				   hdxcam_stat(cam, HDXCAM_OFF(fw_build)),
				   hdxcam_stat(cam, HDXCAM_OFF(caps)), &fcc,
				   hdxcam_stat(cam, HDXCAM_OFF(cfg_width)),
				   hdxcam_stat(cam, HDXCAM_OFF(cfg_height)),
				   hdxcam_stat(cam, HDXCAM_OFF(src_width)),
				   hdxcam_stat(cam, HDXCAM_OFF(src_height)),
				   hdxcam_stat(cam, HDXCAM_OFF(src_fps_x1000)),
				   hdxcam_stat(cam, HDXCAM_OFF(cfg_xfer_chunk)),
				   hdxcam_stat(cam, HDXCAM_OFF(cfg_xfer_gap_us)),
				   hdxcam_stat(cam, HDXCAM_OFF(cfg_deadline_us)));
			for (i = 0; i < ARRAY_SIZE(f); i++)
				seq_printf(s, " %s=%u", f[i].name, hdxcam_stat(cam, f[i].off));
			seq_putc(s, '\n');
		}
		mutex_unlock(&cam->ring_lock);
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(stats);

/* ------------------------------------------------------------------ */
/* vb2                                                                 */

static int hdxcam_queue_setup(struct vb2_queue *q, unsigned int *nbufs,
			      unsigned int *nplanes, unsigned int sizes[],
			      struct device *alloc_devs[])
{
	struct hdxcam_dev *cam = vb2_get_drv_priv(q);

	if (*nplanes)
		return sizes[0] < cam->pix.sizeimage ? -EINVAL : 0;
	*nplanes = 1;
	sizes[0] = cam->pix.sizeimage;
	if (*nbufs < 3)
		*nbufs = 3;
	return 0;
}

static int hdxcam_buf_prepare(struct vb2_buffer *vb)
{
	struct hdxcam_dev *cam = vb2_get_drv_priv(vb->vb2_queue);

	if (vb2_plane_size(vb, 0) < cam->pix.sizeimage)
		return -EINVAL;
	return 0;
}

static void hdxcam_buf_queue(struct vb2_buffer *vb)
{
	struct hdxcam_dev *cam = vb2_get_drv_priv(vb->vb2_queue);
	struct hdxcam_buf *b = container_of(to_vb2_v4l2_buffer(vb), struct hdxcam_buf, vb);
	unsigned long flags;

	spin_lock_irqsave(&cam->slock, flags);
	list_add_tail(&b->list, &cam->pending);
	spin_unlock_irqrestore(&cam->slock, flags);
	if (READ_ONCE(cam->streaming))
		schedule_work(&cam->work);
}

static void hdxcam_return_all(struct hdxcam_dev *cam, enum vb2_buffer_state st)
{
	struct hdxcam_buf *b, *n;
	unsigned long flags;
	unsigned int i;

	spin_lock_irqsave(&cam->slock, flags);
	list_for_each_entry_safe(b, n, &cam->pending, list) {
		list_del(&b->list);
		vb2_buffer_done(&b->vb.vb2_buf, st);
	}
	spin_unlock_irqrestore(&cam->slock, flags);
	for (i = 0; i < VB2_MAX_FRAME; i++) {
		if (cam->bufs[i]) {
			vb2_buffer_done(&cam->bufs[i]->vb.vb2_buf, st);
			cam->bufs[i] = NULL;
		}
	}
}

static int hdxcam_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct hdxcam_dev *cam = vb2_get_drv_priv(q);
	struct hdxcam_unit *u;
	int ret;

	u = hdxcam_take_unit(cam);
	if (!u) {
		dev_info(&cam->vdev.dev, "no free DSP for another stream\n");
		ret = -EBUSY;
		goto err;
	}
	ret = hdxcam_unit_start(cam, u);
	if (ret) {
		hdxcam_give_unit(u);
		goto err;
	}
	return 0;
err:
	hdxcam_return_all(cam, VB2_BUF_STATE_QUEUED);
	return ret;
}

static void hdxcam_stop_streaming(struct vb2_queue *q)
{
	struct hdxcam_dev *cam = vb2_get_drv_priv(q);
	struct hdxcam_unit *u = cam->unit;

	hdxcam_unit_stop(cam);
	if (u)
		hdxcam_give_unit(u);
	hdxcam_return_all(cam, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops hdxcam_vb2_ops = {
	.queue_setup = hdxcam_queue_setup,
	.buf_prepare = hdxcam_buf_prepare,
	.buf_queue = hdxcam_buf_queue,
	.start_streaming = hdxcam_start_streaming,
	.stop_streaming = hdxcam_stop_streaming,
	.wait_prepare = vb2_ops_wait_prepare,
	.wait_finish = vb2_ops_wait_finish,
};

/* ------------------------------------------------------------------ */
/* the ioctls                                                          */

static int hdxcam_querycap(struct file *f, void *fh, struct v4l2_capability *cap)
{
	struct hdxcam_dev *cam = video_drvdata(f);

	strscpy(cap->driver, DRV_NAME, sizeof(cap->driver));
	snprintf(cap->card, sizeof(cap->card), "HDX camera stream %d", cam->vdev.num);
	strscpy(cap->bus_info, "platform:" DRV_NAME, sizeof(cap->bus_info));
	return 0;
}

static int hdxcam_enum_fmt(struct file *f, void *fh, struct v4l2_fmtdesc *d)
{
	if (d->index >= ARRAY_SIZE(hdxcam_fmts))
		return -EINVAL;
	d->pixelformat = hdxcam_fmts[d->index].fourcc;
	if (hdxcam_fmts[d->index].compressed)
		d->flags = V4L2_FMT_FLAG_COMPRESSED;
	return 0;
}

static int hdxcam_g_fmt(struct file *f, void *fh, struct v4l2_format *fmt)
{
	struct hdxcam_dev *cam = video_drvdata(f);

	fmt->fmt.pix = cam->pix;
	return 0;
}

static int hdxcam_try_fmt(struct file *f, void *fh, struct v4l2_format *fmt)
{
	hdxcam_fill_pix(video_drvdata(f), &fmt->fmt.pix);
	return 0;
}

static int hdxcam_s_fmt(struct file *f, void *fh, struct v4l2_format *fmt)
{
	struct hdxcam_dev *cam = video_drvdata(f);

	if (vb2_is_busy(&cam->queue))
		return -EBUSY;
	hdxcam_fill_pix(cam, &fmt->fmt.pix);
	cam->pix = fmt->fmt.pix;
	return 0;
}

static int hdxcam_enum_framesizes(struct file *f, void *fh, struct v4l2_frmsizeenum *fs)
{
	unsigned int sw, sh;

	if (!hdxcam_find_fmt(fs->pixel_format))
		return -EINVAL;
	hdxcam_src_size(video_drvdata(f), &sw, &sh);
	fs->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	if (fs->index > 1) {
		unsigned int i = fs->index - 2;

		if (i >= ARRAY_SIZE(hdxcam_scaled) ||
		    !hdxcam_is_scaled(fs->pixel_format, hdxcam_scaled[i].w,
				      hdxcam_scaled[i].h, sw, sh))
			return -EINVAL;
		fs->discrete.width = hdxcam_scaled[i].w;
		fs->discrete.height = hdxcam_scaled[i].h;
		return 0;
	}
	fs->discrete.width = fs->index ? sw / 2 : sw;
	fs->discrete.height = fs->index ? sh / 2 : sh;
	return 0;
}

/* the source rate (30 Hz unless the camera firmware measured another) / N */
static int hdxcam_enum_frameintervals(struct file *f, void *fh, struct v4l2_frmivalenum *fi)
{
	static const unsigned int div[] = { 1, 2, 3, 6, 15, 30 };

	if (!hdxcam_find_fmt(fi->pixel_format) || fi->index >= ARRAY_SIZE(div))
		return -EINVAL;
	fi->type = V4L2_FRMIVAL_TYPE_DISCRETE;
	fi->discrete.numerator = div[fi->index];
	fi->discrete.denominator = 30;
	return 0;
}

static int hdxcam_g_parm(struct file *f, void *fh, struct v4l2_streamparm *a)
{
	struct hdxcam_dev *cam = video_drvdata(f);

	if (a->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	a->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
	a->parm.capture.timeperframe = cam->tpf;
	a->parm.capture.readbuffers = 0;
	return 0;
}

static int hdxcam_s_parm(struct file *f, void *fh, struct v4l2_streamparm *a)
{
	struct hdxcam_dev *cam = video_drvdata(f);
	struct v4l2_fract *t = &a->parm.capture.timeperframe;

	if (a->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	if (vb2_is_streaming(&cam->queue))
		return -EBUSY;
	if (!t->numerator || !t->denominator) {
		t->numerator = 1;
		t->denominator = 30;
	}
	/* a whole fraction of 30 Hz */
	{
		unsigned int n = DIV_ROUND_CLOSEST(30 * t->numerator, t->denominator);

		n = clamp(n, 1u, 30u);
		cam->tpf.numerator = n;
		cam->tpf.denominator = 30;
	}
	return hdxcam_g_parm(f, fh, a);
}

static int hdxcam_enum_input(struct file *f, void *fh, struct v4l2_input *in)
{
	if (in->index >= HDXCAM_NUM_INPUTS)
		return -EINVAL;
	in->type = V4L2_INPUT_TYPE_CAMERA;
	snprintf(in->name, sizeof(in->name), "Camera %u", in->index + 1);
	in->capabilities = 0;
	return 0;
}

static int hdxcam_g_input(struct file *f, void *fh, unsigned int *i)
{
	*i = ((struct hdxcam_dev *)video_drvdata(f))->input;
	return 0;
}

static int hdxcam_s_input(struct file *f, void *fh, unsigned int i)
{
	struct hdxcam_dev *cam = video_drvdata(f);

	if (i >= HDXCAM_NUM_INPUTS)
		return -EINVAL;
	if (vb2_is_busy(&cam->queue))
		return -EBUSY;
	cam->input = i;
	hdxcam_fill_pix(cam, &cam->pix);	/* the size may change with the input */
	return 0;
}

static const struct v4l2_ioctl_ops hdxcam_ioctl_ops = {
	.vidioc_querycap = hdxcam_querycap,
	.vidioc_enum_fmt_vid_cap = hdxcam_enum_fmt,
	.vidioc_g_fmt_vid_cap = hdxcam_g_fmt,
	.vidioc_try_fmt_vid_cap = hdxcam_try_fmt,
	.vidioc_s_fmt_vid_cap = hdxcam_s_fmt,
	.vidioc_enum_framesizes = hdxcam_enum_framesizes,
	.vidioc_enum_frameintervals = hdxcam_enum_frameintervals,
	.vidioc_g_parm = hdxcam_g_parm,
	.vidioc_s_parm = hdxcam_s_parm,
	.vidioc_enum_input = hdxcam_enum_input,
	.vidioc_g_input = hdxcam_g_input,
	.vidioc_s_input = hdxcam_s_input,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
	.vidioc_log_status = v4l2_ctrl_log_status,
	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static const struct v4l2_file_operations hdxcam_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.read = vb2_fop_read,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
	.unlocked_ioctl = video_ioctl2,
};

/* ------------------------------------------------------------------ */
/* the module                                                          */

static int hdxcam_add_node(unsigned int n)
{
	struct hdxcam_dev *cam;
	struct vb2_queue *q;
	int ret;

	cam = kzalloc(sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;
	mutex_init(&cam->lock);
	mutex_init(&cam->ring_lock);
	spin_lock_init(&cam->slock);
	INIT_LIST_HEAD(&cam->pending);
	INIT_WORK(&cam->work, hdxcam_work);
	INIT_DELAYED_WORK(&cam->poll, hdxcam_poll);
	cam->tpf.numerator = 1;
	cam->tpf.denominator = 30;

	v4l2_ctrl_handler_init(&cam->ctrls, 2);
	cam->ctrl_quality = v4l2_ctrl_new_std(&cam->ctrls, NULL,
					      V4L2_CID_JPEG_COMPRESSION_QUALITY, 1, 100, 1, 75);
	cam->ctrl_chroma = v4l2_ctrl_new_std_menu(&cam->ctrls, NULL,
				V4L2_CID_JPEG_CHROMA_SUBSAMPLING,
				V4L2_JPEG_CHROMA_SUBSAMPLING_420,	/* 444 = 0, 422 = 1, 420 = 2 */
				~(BIT(V4L2_JPEG_CHROMA_SUBSAMPLING_420) |
				  BIT(V4L2_JPEG_CHROMA_SUBSAMPLING_422)),
				V4L2_JPEG_CHROMA_SUBSAMPLING_420);
	if (cam->ctrls.error) {
		ret = cam->ctrls.error;
		goto err_ctrl;
	}

	cam->pix.pixelformat = V4L2_PIX_FMT_MJPEG;
	hdxcam_fill_pix(cam, &cam->pix);

	q = &cam->queue;
	q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	q->io_modes = VB2_MMAP | VB2_DMABUF | VB2_READ;
	q->drv_priv = cam;
	q->buf_struct_size = sizeof(struct hdxcam_buf);
	q->ops = &hdxcam_vb2_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->lock = &cam->lock;
	q->dev = hdxcam_dma_dev;
	q->min_queued_buffers = 1;
	ret = vb2_queue_init(q);
	if (ret)
		goto err_ctrl;

	snprintf(cam->vdev.name, sizeof(cam->vdev.name), "hdx-cam-%u", n);
	cam->vdev.fops = &hdxcam_fops;
	cam->vdev.ioctl_ops = &hdxcam_ioctl_ops;
	cam->vdev.release = video_device_release_empty;
	cam->vdev.v4l2_dev = &hdxcam_v4l2;
	cam->vdev.lock = &cam->lock;
	cam->vdev.queue = q;
	cam->vdev.ctrl_handler = &cam->ctrls;
	cam->vdev.device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING |
				V4L2_CAP_READWRITE;
	video_set_drvdata(&cam->vdev, cam);
	ret = video_register_device(&cam->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_ctrl;
	hdxcam_devs[n] = cam;
	return 0;

err_ctrl:
	v4l2_ctrl_handler_free(&cam->ctrls);
	kfree(cam);
	return ret;
}

static void hdxcam_remove_nodes(void)
{
	unsigned int n;

	for (n = 0; n < HDXCAM_MAX_NODES; n++) {
		struct hdxcam_dev *cam = hdxcam_devs[n];

		if (!cam)
			continue;
		video_unregister_device(&cam->vdev);
		v4l2_ctrl_handler_free(&cam->ctrls);
		kfree(cam);
		hdxcam_devs[n] = NULL;
	}
}

static void hdxcam_put_units(void)
{
	unsigned int i;

	for (i = 0; i < hdxcam_nunits; i++)
		dm642_rproc_put(hdxcam_units[i].rproc);
	hdxcam_nunits = 0;
}

static int __init hdxcam_init(void)
{
	unsigned int i;
	int ret;

	for (i = 0; i < num_dsps && hdxcam_nunits < HDXCAM_MAX_UNITS; i++) {
		struct rproc *r = dm642_rproc_get(dsps[i]);

		if (!r) {
			pr_warn(DRV_NAME ": DM642 #%d not there\n", dsps[i]);
			continue;
		}
		hdxcam_units[hdxcam_nunits].idx = dsps[i];
		hdxcam_units[hdxcam_nunits].rproc = r;
		hdxcam_units[hdxcam_nunits].ln = dm642_rproc_link(r);
		if (!hdxcam_dma_dev)
			hdxcam_dma_dev = &hdxcam_units[hdxcam_nunits].ln->pdev->dev;
		hdxcam_nunits++;
	}
	if (!hdxcam_nunits) {
		pr_err(DRV_NAME ": no DM642 for the pool\n");
		return -ENODEV;
	}

	hdxcam_pdev = platform_device_register_simple(DRV_NAME, PLATFORM_DEVID_AUTO, NULL, 0);
	if (IS_ERR(hdxcam_pdev)) {
		ret = PTR_ERR(hdxcam_pdev);
		goto err_units;
	}
	/* the platform device has no driver: the name can not come from it */
	strscpy(hdxcam_v4l2.name, DRV_NAME, sizeof(hdxcam_v4l2.name));
	ret = v4l2_device_register(&hdxcam_pdev->dev, &hdxcam_v4l2);
	if (ret)
		goto err_pdev;
	nodes = clamp(nodes, 1u, (unsigned int)HDXCAM_MAX_NODES);
	for (i = 0; i < nodes; i++) {
		ret = hdxcam_add_node(i);
		if (ret)
			goto err_nodes;
	}
	hdxcam_debugfs = debugfs_create_dir(DRV_NAME, NULL);
	debugfs_create_file("stats", 0444, hdxcam_debugfs, NULL, &stats_fops);
	pr_info(DRV_NAME ": %u streams over %u DM642 (firmware %s)\n", nodes, hdxcam_nunits,
		firmware);
	return 0;

err_nodes:
	hdxcam_remove_nodes();
	v4l2_device_unregister(&hdxcam_v4l2);
err_pdev:
	platform_device_unregister(hdxcam_pdev);
err_units:
	hdxcam_put_units();
	return ret;
}

static void __exit hdxcam_exit(void)
{
	debugfs_remove_recursive(hdxcam_debugfs);
	hdxcam_remove_nodes();
	v4l2_device_unregister(&hdxcam_v4l2);
	platform_device_unregister(hdxcam_pdev);
	hdxcam_put_units();
}

module_init(hdxcam_init);
module_exit(hdxcam_exit);

MODULE_DESCRIPTION("Polycom HDX cameras through the DM642 DSPs (V4L2 capture)");
MODULE_AUTHOR("Polycom HDX clean-room reimplementation");
MODULE_LICENSE("GPL");
