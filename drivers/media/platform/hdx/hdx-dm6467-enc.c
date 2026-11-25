// SPDX-License-Identifier: GPL-2.0
/*
 * The H.264 encoders of the DM6467 ("DaVinci HD") of the Polycom HDX as
 * standard V4L2 capture devices (V4L2_PIX_FMT_H264, Annex B, one access
 * unit per buffer, SPS and PPS in front of every IDR).
 *
 * What runs on the DaVinci is Polycom's chain of armavc (the factory's
 * "IkeDI" chain, catálogo 21 §8): VideoInChannel -> HwFormatConverter ->
 * ImageProc -> VideoChannel[7], and behind it up to two encoder branches
 * VideoChannel[100|200] -> ImageProc[101|201] -> H26xEncoder[106|206]
 * whose output comes to the host ("Unpacker"): the DaVinci asks the host
 * for a buffer (CALL ProxyAllocMem), fills it by DMA (CALL Input + BufT +
 * packets of RFC 6184 payloads) and leaves {address, length} in the host's
 * data ring; the host gives it back with ProxyReturnBuf by the data
 * channel.  All of it through Polycom's text RPC, which dm6467_rproc
 * offers to in-kernel clients (include/linux/remoteproc/dm6467.h).  This
 * driver is tools/dhd-boot/dhdcam.c (and split-merge.py) in the kernel.
 *
 * The hardware is a pool of units, as in hdx-dm642-cam: "nodes" video
 * devices, and a stream takes a unit when it starts (STREAMON), or fails
 * with EBUSY:
 *   - an encoder of the DM6467 #0 or #1: the first one (instance 100) at
 *     the size of the source (720p30, or 1080p at up to 15 frames/s), the
 *     second one (instance 200) scaled by the DSP to a smaller size
 *     (640x368, 512x288...); both together in one chip (catálogo 21 §8.37);
 *   - the pair #0 + #1 with the factory's split encoder (§8.35): 1080p30 or
 *     720p60; the driver joins the two sections of each picture by (IDR,
 *     frame_num), like the factory's BitsMuxer.
 *
 * A chain of armavc can only be built once per boot of the DaVinci (§8.22):
 * the driver builds it at the first STREAMON that needs it and keeps it
 * while the module is loaded (stopping the capture while nobody streams);
 * when a stream needs a chain that is different (another source size,
 * another split, another profile or size of an encoder) and nobody uses
 * that chip, the chip is reset by its watchdog and booted again
 * (dm6467_rproc_reboot(), ~20-30 s) and the chain built anew.
 *
 * The source is the HDAM output of the Knute (the camera input selected by
 * S_INPUT), whose size the driver reads (hdx_knute_get_input_size()).  Its
 * mode (PixelWorks 720p30, 720p60 or 1080p30) is set by user space
 * (hdx-pixelworks); its refresh is the parameter source_hz.
 *
 * See docs/hdx-fisico/diseno-drivers/40-h264-davinci-v4l2.md.
 */

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/random.h>
#include <linux/remoteproc/dm6467.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <media/i2c/hdx-video.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-ioctl.h>
#include <media/videobuf2-v4l2.h>
#include <media/videobuf2-vmalloc.h>

#define DRV_NAME		"hdx-dm6467-enc"
#define ENC_NCHIPS		2		/* the DM6467 #0 and #1 see the HDAM */
#define ENC_NSLOTS		2		/* encoders per chip (§8.37) */
#define ENC_MAX_NODES		6
#define ENC_NUM_INPUTS		3		/* the three PixelWorks */
#define KNUTE_OUT_HDAM		4

/* the host's modules on the DaVinci: its CALLs to them carry these */
#define COOKIE_BASE		0xcb00
#define COOKIE_REMMSG		(COOKIE_BASE + 0xfe)
#define COOKIE_UNPACK0		(COOKIE_BASE + 0xff)	/* the output of H26xEncoder[106] */
#define COOKIE_UNPACK1		(COOKIE_BASE + 0xfd)	/* the output of H26xEncoder[206] */

#define POOL_PAGE		4096
#define POOL_SEGS		2	/* the pieces of the host pool */
#define NDBUF			64	/* one per slot of the DaVinci's data ring */
#define AU_MAX			(4 << 20)
/*
 * A NAL longer than this comes in pieces of this size (with the header):
 * the packetizer of Polycom sends each piece as if it were a NAL of its
 * own (an FU-A that starts again, whose "header" is the first byte of the
 * piece).  Measured 2026-11-06: big IDR and P slices at 12-15 Mb/s, cut at
 * 65531 bytes; with a start code in between, FFmpeg sees a truncated slice
 * and a NAL of a random type (the errors of catálogo 21 §8.41 at 16 Mb/s).
 */
#define NAL_PIECE		65531
#define PAIR_Q			4

/* VideoChanFormatT formats */
#define kBitstream		14
#define kYUV420NV12		16
#define kYUV422NV12		17

enum { MODE_NONE, MODE_SINGLE, MODE_SPLIT };

static unsigned int nodes = 3;
module_param(nodes, uint, 0444);
MODULE_PARM_DESC(nodes, "how many video devices (simultaneous streams)");

static unsigned int source_hz = 30;
module_param(source_hz, uint, 0644);
MODULE_PARM_DESC(source_hz, "refresh of the source (the PixelWorks mode set by hdx-pixelworks): 30 or 60");

static unsigned int max_bitrate = 15000000;
module_param(max_bitrate, uint, 0444);
MODULE_PARM_DESC(max_bitrate, "the highest bit rate offered (dhd_filesys-dvterm with maxBitRate 18 M: 15 M)");

static bool idle_stop = true;
module_param(idle_stop, bool, 0644);
MODULE_PARM_DESC(idle_stop, "stop the capture and the encoders of a chip while nobody streams (on resuming, the rate control spends the pause: pictures of 100+ KB for a while)");

static unsigned int vin_bufs = 6;
module_param(vin_bufs, uint, 0644);
MODULE_PARM_DESC(vin_bufs, "VPIF buffers of the capture of a chip alone (the pair uses 4)");

static unsigned int proxy_bufs = 16;
module_param(proxy_bufs, uint, 0644);
MODULE_PARM_DESC(proxy_bufs, "SetProxyBufLimit of the encoders (output buffers in flight)");

static char *small_size = "640x368";
module_param(small_size, charp, 0644);
MODULE_PARM_DESC(small_size, "size of the second encoder of a chip built for a full-size stream");

static unsigned int second = 2;
module_param(second, uint, 0644);
MODULE_PARM_DESC(second, "the second encoder of a chip: 0 none, 1 built with the first, 2 built once the first one runs");

static unsigned int pause_mode = 1;
module_param(pause_mode, uint, 0644);
MODULE_PARM_DESC(pause_mode, "an encoder without a stream: 0 keeps coding, 1 its VideoChannel stops feeding it, 2 the whole branch disabled");

static bool reset_alone;
module_param(reset_alone, bool, 0644);
MODULE_PARM_DESC(reset_alone, "reset a DM6467 while the other one streams (else: EBUSY; a reset with the other chip alive hung the PPC once)");

/*
 * What is done so that an encoder that was stopped does not spend the pause
 * (pictures of 100+ KB for a while, catálogo/doc 40 §3): bits, for measuring.
 *   1  SetRate low (64 kb/s) before stopping it
 *   2  SetRate again once it runs
 *   4  EncSetFrameRate again once it runs
 */
static unsigned int resume_fix = 3;
module_param(resume_fix, uint, 0644);
MODULE_PARM_DESC(resume_fix, "against the burst after a pause: 1 SetRate low before stopping, 2 SetRate after resuming, 4 EncSetFrameRate after resuming");

/*
 * After a pause the encoder makes 4-5 pictures of 100-220 KB (720p at 4 Mb/s,
 * measured 2026-11-10 with any of resume_fix): those are thrown away and the
 * stream starts at an IDR asked for right after them.
 */
static unsigned int resume_skip = 8;
module_param(resume_skip, uint, 0644);
MODULE_PARM_DESC(resume_skip, "after a pause, at least this many pictures are thrown away, and until the sizes calm down (then an IDR); 0: none");

static bool idle_keep_enc;
module_param(idle_keep_enc, bool, 0644);
MODULE_PARM_DESC(idle_keep_enc, "idle: stop only the capture, the encoders stay enabled (without input)");

static bool teardown;
module_param(teardown, bool, 0644);
MODULE_PARM_DESC(teardown, "another chain on a chip by taking the old one apart (ChangeState 3, DeleteOutput, ProxyFreeMod) instead of resetting it (to measure)");

static bool rebranch = true;
module_param(rebranch, bool, 0644);
MODULE_PARM_DESC(rebranch, "change an encoder (size, profile, alone <-> split with the same source) by taking apart only its branch, the capture stays (no reset)");

/*
 * The order of the modules of an encoder branch in their task (funcOrder of
 * SetWorkTask).  armavc's ChanWorkTask runs, at each event, the work function
 * of every channel of the task once, in the order of its list; a buffer passed
 * to a channel of the same task is only queued (no event).  With funcOrder 0
 * for all, the list is the order of the SetWorkTask calls (encoder, ImageProc,
 * VideoChannel): each picture went one stage per picture of the capture, two
 * pictures (67 ms at 30 Hz) waiting in VideoChannel[x00] and ImageProc[x01]
 * ("queued:1" in channel dump).  1/2/3 puts them in the order of the data.
 * Measured 2026-11-24 (720p30, DM6467 #1): VPIF -> V4L2 129 -> 66 ms.
 */
static bool task_order = true;
module_param(task_order, bool, 0644);
MODULE_PARM_DESC(task_order, "the modules of an encoder branch in the order of the data in their task (else 2 pictures more of latency); for new chains");

static unsigned int rpc_timeout_ms = 20000;
module_param(rpc_timeout_ms, uint, 0644);
MODULE_PARM_DESC(rpc_timeout_ms, "how long an answer of armavc is waited for");

static unsigned int debug;
module_param(debug, uint, 0644);
MODULE_PARM_DESC(debug, "to the kernel log: 1 the RPC, 2 the CALLs of the DaVinci, 4 each access unit, 8 each packet (slow: the host must keep up or armavc aborts)");

/* ------------------------------------------------------------------ */
/* sizes                                                               */

/* eH26xCodingRes of armavc (DWARF), the sizes the encoder knows */
static const struct enc_size {
	u16 w, h;
	u8 code;
} enc_sizes[] = {
	{ 1920, 1080, 34 }, { 1280, 720, 33 }, { 1024, 576, 32 }, { 848, 480, 31 },
	{ 640, 368, 28 }, { 512, 288, 27 }, { 432, 240, 26 },
};

static int coding_res(unsigned int w, unsigned int h)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(enc_sizes); i++)
		if (enc_sizes[i].w == w && enc_sizes[i].h == h)
			return enc_sizes[i].code;
	return 37;	/* kExtendedRes */
}

/* ------------------------------------------------------------------ */
/* the structures                                                      */

struct enc_node;

struct enc_slot {
	bool created;
	bool paused;			/* its branch disabled: nobody streams from it */
	bool hooked_vch2;		/* fed through its VideoChannel[x00] (else straight) */
	bool detached;			/* kept but off the capture (the chip is in the split) */
	unsigned int w, h, profile, fps, bitrate;
	u32 vch2, img2, enc;
	u32 cookie;
	struct enc_node *owner;		/* chip->lock */
	/* the access unit being assembled (only the chip's callback) */
	u8 *au;
	size_t au_len, au_cap;
	bool au_bad;
	size_t nal_len;			/* of the NAL being assembled */
	unsigned int au_bufs, au_pkts;
	unsigned long joins;		/* NALs joined from pieces */
	unsigned long aus, bytes;
};

struct enc_chip {
	int idx;
	struct dm6467 *dm;
	unsigned int proc;
	bool attached;

	/* the RPC: one call at a time */
	struct mutex rpc_lock;
	spinlock_t lock;		/* rpc_*, the pool, the owners */
	u32 rpc_tag;
	bool rpc_done;
	char rpc_out[160];
	wait_queue_head_t rpc_wq;
	int rpc_prio;
	u32 tagbase;
	atomic_t tagseq;
	bool broken;			/* an RPC was not answered */
	bool self_reset;		/* chip_reboot() is resetting it */
	bool ext_reset;			/* reset by somebody else (dm6467_rproc's safe reset) */
	bool building;			/* a chain is being built: each RPC to the log */
	u32 dbuf_owner;			/* the encoder the dbufs were asked for */

	/*
	 * The host pool (ProxyAllocMem): its pieces, the pages numbered across
	 * them.  They come when they are needed (enc_pool_up()): the first one
	 * with the first chain of the chip, the second one with its second
	 * encoder or when the first one is filling up.
	 */
	struct {
		u8 *va;
		u32 phys, pages, first;
	} seg[POOL_SEGS];
	unsigned int nseg;		/* grows, under lock (read with acquire) */
	u32 pool_pages;			/* the pages of the pieces that are there */
	u32 pool_max;			/* the pages of all of them: pg_len, pg_busy */
	struct mutex pool_lock;		/* enc_pool_up() */
	struct work_struct pool_work;	/* the second piece, the pool filling up */
	unsigned long pool_t;		/* jiffies of the last time it was asked for */
	u32 discard;			/* phys of the discard block (start of piece 0) */
	unsigned long discards;		/* ProxyAllocMem answered with it */
	u16 *pg_len;			/* the length in pages of a block that starts */
	u8 *pg_busy;
	u32 pg_used, pg_peak;		/* pages given to the DaVinci, and the most */
	unsigned long pool_full;	/* ProxyAllocMem that found no room */
	/* buffers of the DaVinci for ProxyReturnBuf */
	u32 dbuf[NDBUF];
	unsigned int ndbuf, dbuf_i;

	/* the chain */
	int mode;
	int section;			/* split: 1 (top, the #0) or 2 (bottom, the #1) */
	unsigned int src_w, src_h, src_hz;
	u32 remmsg, vin, fc, img, vch;
	struct enc_slot slot[ENC_NSLOTS];
	bool built, capturing;
	unsigned int users;
	unsigned int mods_built;	/* dm6467_rproc_mods() after we built */

	/* split: the sections */
	unsigned int idr_count;
	bool wait_idr;

	unsigned long n_in, n_bad;
	unsigned long t_data;		/* jiffies of the last data record */
	bool torn;			/* the chain was taken apart (the remmsg stays) */
	u32 win[32];			/* its PCI windows when the module came */
};

struct enc_section {
	u8 *data;
	size_t len;
	u32 key;
};

/* the two sections of the split encoder, joined by (IDR count, frame_num) */
struct enc_pair {
	spinlock_t lock;
	struct enc_node *owner;
	struct enc_section q[ENC_NCHIPS][PAIR_Q];
	unsigned int qn[ENC_NCHIPS];
	int log2_mfn;			/* from the SPS of the section 1 (0: not seen) */
	unsigned int unmatched;
	unsigned long joined, dropped;
};

struct enc_buf {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

struct enc_node {
	struct video_device vdev;
	struct vb2_queue queue;
	struct mutex lock;		/* the ioctls and the queue */
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *c_level;

	struct v4l2_pix_format pix;
	unsigned int input;
	struct v4l2_fract tpf;

	/* the controls, as s_ctrl left them (read without the control lock) */
	int bitrate, gop, iperiod, profile_idc;

	/* while streaming */
	spinlock_t qlock;
	struct list_head queued;
	bool streaming;
	int mode;			/* MODE_SINGLE: chip/slot; MODE_SPLIT: the pair */
	struct enc_chip *chip;
	int slot;
	u32 sequence;
	unsigned int since_idr;
	unsigned int skip;		/* pictures to throw away (after a pause) */
	unsigned int skipped, calm;	/* thrown away so far; calm ones in a row */
	unsigned int fps;		/* the cadence of the stream */
	bool need_idr;
	unsigned long t_keyreq;
	u8 sps[96], pps[48];
	unsigned int sps_len, pps_len;
	int level_idc;
	unsigned long frames, bytes, drops;
	struct work_struct level_work;
	struct work_struct rate_work;
};

static struct platform_device *enc_pdev;
static struct v4l2_device enc_v4l2;
static struct enc_chip enc_chips[ENC_NCHIPS];
static struct enc_pair enc_pair;
static struct enc_node *enc_nodes[ENC_MAX_NODES];
static DEFINE_MUTEX(enc_lock);		/* the units: STREAMON/OFF, the chains */
static int enc_cur_input = -1;		/* the camera on the HDAM while streaming */
static struct dentry *enc_dbg;

/* ------------------------------------------------------------------ */
/* the RPC                                                             */

static u32 chip_tag(struct enc_chip *c)
{
	return c->tagbase + (atomic_inc_return(&c->tagseq) & 0xfffff);
}

/* A message without waiting for its answer (its RETN is ignored) */
static void chip_post(struct enc_chip *c, const char *fmt, ...)
{
	char m[192];
	va_list ap;
	int n;

	n = snprintf(m, sizeof(m), "%8.8x 0 CALL ", chip_tag(c));
	va_start(ap, fmt);
	vsnprintf(m + n, sizeof(m) - n, fmt, ap);
	va_end(ap);
	if (debug & 1)
		pr_info(DRV_NAME ": #%d -> %s\n", c->idx, m);
	dm6467_rproc_send(c->dm, m);
}

/*
 * The streams that come from c get an error (vb2_queue_error: POLLERR,
 * DQBUF -EIO): the user (hdx-rtsp) stops and starts again, and the next
 * STREAMON builds a new chain on a chip that is up again, IDR first.
 */
static void chip_error_streams(struct enc_chip *c)
{
	unsigned int i;

	for (i = 0; i < ENC_MAX_NODES; i++) {
		struct enc_node *n = READ_ONCE(enc_nodes[i]);

		if (n && READ_ONCE(n->streaming) &&
		    (READ_ONCE(n->chip) == c || READ_ONCE(n->mode) == MODE_SPLIT)) {
			pr_info(DRV_NAME ": %s: the DM6467 #%d is gone: stream error\n",
				video_device_node_name(&n->vdev), c->idx);
			vb2_queue_error(&n->queue);
		}
	}
}

/* armavc does not answer: dm6467_rproc's health says so (doc 33 section 11) */
static void chip_dead(struct enc_chip *c, const char *func)
{
	char why[64];

	snprintf(why, sizeof(why), "enc: armavc does not answer (%s)", func);
	dm6467_rproc_fault(c->dm, why);
	chip_error_streams(c);
}

/* A call to a module of armavc: 0 and its answer in out, or an error */
static int chip_rpc(struct enc_chip *c, const char *func, u32 h, char *out, size_t outlen,
		    const char *fmt, ...)
{
	char args[400], *m;
	va_list ap;
	long left;
	u32 tag;
	int ret;

	if (c->broken)
		return -EIO;
	m = kmalloc(512, GFP_KERNEL);
	if (!m)
		return -ENOMEM;
	va_start(ap, fmt);
	vsnprintf(args, sizeof(args), fmt, ap);
	va_end(ap);

	mutex_lock(&c->rpc_lock);
	dm6467_rproc_set_fast(c->dm, true);	/* the answers without waiting 20 ms */
	tag = chip_tag(c);
	snprintf(m, 512, "%8.8x %d CALL %s %x %s", tag, c->rpc_prio, func, h, args);
	spin_lock(&c->lock);
	c->rpc_tag = tag;
	c->rpc_done = false;
	spin_unlock(&c->lock);
	if ((debug & 1) || c->building)	/* while building: where it stops, if it does */
		pr_info(DRV_NAME ": #%d -> %s\n", c->idx, m);
	ret = dm6467_rproc_send(c->dm, m);
	if (!ret) {
		left = wait_event_timeout(c->rpc_wq, READ_ONCE(c->rpc_done),
					  msecs_to_jiffies(rpc_timeout_ms));
		if (!left)
			ret = -ETIMEDOUT;
	}
	spin_lock(&c->lock);
	c->rpc_tag = 0;
	if (!ret && out)
		strscpy(out, c->rpc_out, outlen);
	spin_unlock(&c->lock);
	mutex_unlock(&c->rpc_lock);
	if (ret) {
		pr_err(DRV_NAME ": DM6467 #%d: %s %x: no answer (%d): armavc hung?\n",
		       c->idx, func, h, ret);
		c->broken = true;
		chip_dead(c, func);
	}
	kfree(m);
	return ret;
}

/* A call that should answer "0" (it goes on if not, as the factory) */
static int chk(struct enc_chip *c, int *err, const char *func, u32 h, const char *fmt, ...)
{
	char args[400], out[64];
	va_list ap;

	if (*err)
		return *err;
	if (!h) {	/* never to a handle 0: armavc dereferences it */
		pr_err(DRV_NAME ": #%d: %s without a handle\n", c->idx, func);
		return *err = -EINVAL;
	}
	va_start(ap, fmt);
	vsnprintf(args, sizeof(args), fmt, ap);
	va_end(ap);
	*err = chip_rpc(c, func, h, out, sizeof(out), "%s", args);
	if (!*err && strcmp(out, "0"))
		pr_info(DRV_NAME ": #%d: %s %x %s -> %s\n", c->idx, func, h, args, out);
	return *err;
}

/* A module of armavc (ProxyAllocMod + Init) */
static u32 mk(struct enc_chip *c, int *err, const char *name, u32 cookie, int inst)
{
	char out[64];
	unsigned long h;

	if (*err)
		return 0;
	*err = chip_rpc(c, "ProxyAllocMod", 0, out, sizeof(out), "%x %s %d", cookie, name, inst);
	if (*err)
		return 0;
	if (kstrtoul(out, 16, &h) || !h) {
		pr_err(DRV_NAME ": #%d: ProxyAllocMod %s: [%s]\n", c->idx, name, out);
		*err = -EIO;
		return 0;
	}
	*err = chip_rpc(c, "Init", h, out, sizeof(out), "%s %d 0", name, inst);
	if (!*err && strcmp(out, "0")) {
		pr_err(DRV_NAME ": #%d: Init %s: [%s]\n", c->idx, name, out);
		*err = -EIO;
	}
	return *err ? 0 : h;
}

/*
 * A module of armavc closed and freed as the factory does (doc 23 §8 F,
 * doc 24 §8 C): ChangeState 3 (Closing) already sent; wait until GetState
 * says Closed (0), then Exit, then ProxyFreeMod.  Freeing it while it was
 * still closing left armavc without answer to the next Init (§12).
 */
/* wait until a module that was sent ChangeState 3 says Closed (0) */
static void mod_wait_closed(struct enc_chip *c, int *err, u32 h)
{
	char out[32];
	int i, a = -1, b = -1, st = -1;

	if (*err || !h)
		return;
	for (i = 0; i < 40; i++) {	/* up to 2 s */
		if (chip_rpc(c, "GetState", h, out, sizeof(out), "%s", "")) {
			*err = -EIO;
			return;
		}
		/* "<err> <state>" or "<state>" */
		switch (sscanf(out, "%d %d", &a, &b)) {
		case 2:
			st = a < 0 ? -1 : b;
			break;
		case 1:
			st = a;
			break;
		default:
			st = -1;
		}
		if (!st)
			break;
		msleep(50);
	}
	if (st)
		pr_warn(DRV_NAME ": #%d: module %x not Closed (GetState \"%s\")\n", c->idx, h, out);
}

static void mod_free(struct enc_chip *c, int *err, u32 h)
{
	mod_wait_closed(c, err, h);
	chk(c, err, "Exit", h, "%s", "");
	chk(c, err, "ProxyFreeMod", h, "%s", "");
}

/* ------------------------------------------------------------------ */
/* the host pool                                                       */

/*
 * The discard block: the first DISCARD_PAGES of piece 0, never lent.  When
 * the pool is full, ProxyAllocMem gets it instead of 0: for the DaVinci 0
 * is a valid PCI address, the RAM of the PPC at 0 (its exception vectors),
 * and a DMA there kills the PPC without an oops.  What arrives in it is
 * thrown away (and given back).  A request longer than the block spills
 * into the rest of the pool, never out of it.
 */
#define DISCARD_PAGES		32	/* 128 KiB; the encoder asks 76224 bytes */

/*
 * What the pieces are sized for.  An encoder has at most proxy_bufs (16)
 * buffers of 76224 bytes (19 pages) in flight: 304 pages, and 608 for the
 * two encoders of a chip, plus the discard block.  The first piece (512
 * pages) holds one encoder, the two pieces (768) hold two.  The most seen
 * is 323 pages (a conference with the PPC at 100 %, doc 40 §7b).
 */
#define POOL_GROW_NUM		3	/* the second piece from 3/4 of the first */
#define POOL_GROW_DEN		4

/* the global page of a host address (-1: not in the pool) */
static int pool_page(struct enc_chip *c, u32 phys)
{
	unsigned int k, nseg = smp_load_acquire(&c->nseg);

	for (k = 0; k < nseg; k++)
		if (phys >= c->seg[k].phys &&
		    phys - c->seg[k].phys < c->seg[k].pages * POOL_PAGE)
			return c->seg[k].first + (phys - c->seg[k].phys) / POOL_PAGE;
	return -1;
}

/* the kernel address of [phys, phys + len) if it is all in one piece */
static u8 *pool_va(struct enc_chip *c, u32 phys, u32 len)
{
	unsigned int k, nseg = smp_load_acquire(&c->nseg);

	for (k = 0; k < nseg; k++)
		if (phys >= c->seg[k].phys &&
		    (u64)phys - c->seg[k].phys + len <= (u64)c->seg[k].pages * POOL_PAGE)
			return c->seg[k].va + (phys - c->seg[k].phys);
	return NULL;
}

static u32 pool_alloc(struct enc_chip *c, u32 size)
{
	u32 n = DIV_ROUND_UP(size, POOL_PAGE), i, j, k;

	if (!n || n > 0xffff)
		return 0;
	for (k = 0; k < c->nseg; k++) {
		u32 lo = c->seg[k].first, hi = lo + c->seg[k].pages;

		for (i = lo; i + n <= hi; i++) {
			for (j = 0; j < n && !c->pg_busy[i + j]; j++)
				;
			if (j == n) {
				memset(c->pg_busy + i, 1, n);
				c->pg_len[i] = n;
				c->pg_used += n;
				c->pg_peak = max(c->pg_peak, c->pg_used);
				return c->seg[k].phys + (i - lo) * POOL_PAGE;
			}
			i += j;
		}
	}
	return 0;
}

static void pool_free(struct enc_chip *c, u32 phys)
{
	int i = pool_page(c, phys);

	if (i < 0 || !c->pg_len[i])
		return;		/* not ours, or the discard block */
	memset(c->pg_busy + i, 0, min_t(u32, c->pg_len[i], c->pool_pages - i));
	c->pg_used -= min(c->pg_used, (u32)c->pg_len[i]);
	c->pg_len[i] = 0;
}

/*
 * The pieces of the pool that @pieces asks for, and whatever piece is
 * already there (a chain from before this load of the module).  The pages
 * of a new piece are added to a running pool.  Sleeps.
 *
 * Return: 0 if there is a pool at all: a chip that did not get its second
 * piece works with the first one, and says so.
 */
static int enc_pool_up(struct enc_chip *c, unsigned int pieces)
{
	unsigned int k;
	int ret = 0;

	mutex_lock(&c->pool_lock);
	for (k = c->nseg; k < POOL_SEGS; k++) {
		size_t size = 0;
		u32 phys = 0;
		u8 *va;

		if (k < pieces) {
			ret = dm6467_rproc_rxpool_alloc(c->dm, k);
			if (ret)
				break;
		}
		va = dm6467_rproc_rxpool_seg(c->dm, k, &phys, &size);
		if (!va || size < POOL_PAGE || c->pool_pages + size / POOL_PAGE > c->pool_max)
			break;
		spin_lock(&c->lock);
		c->seg[k].va = va;
		c->seg[k].phys = phys;
		c->seg[k].pages = size / POOL_PAGE;
		c->seg[k].first = c->pool_pages;
		if (!k)
			c->discard = phys;
		c->pool_pages += size / POOL_PAGE;
		smp_store_release(&c->nseg, k + 1);
		spin_unlock(&c->lock);
		pr_info(DRV_NAME ": DM6467 #%d: piece %u of the pool, %zu KiB (%u KiB in all)\n",
			c->idx, k, size / SZ_1K, c->pool_pages * (POOL_PAGE / 1024));
	}
	k = c->nseg;
	mutex_unlock(&c->pool_lock);
	return k ? 0 : ret ?: -ENOMEM;
}

static void enc_pool_work(struct work_struct *w)
{
	enc_pool_up(container_of(w, struct enc_chip, pool_work), POOL_SEGS);
}

/* Under c->lock: the first piece is filling up, or was not enough */
static void enc_pool_check(struct enc_chip *c, bool full)
{
	if (c->nseg >= POOL_SEGS || !dm6467_rproc_rxpool_size(c->dm, c->nseg))
		return;
	if (!full && (c->pg_used + DISCARD_PAGES) * POOL_GROW_DEN < c->pool_pages * POOL_GROW_NUM)
		return;
	if (c->pool_t && time_before(jiffies, c->pool_t + 5 * HZ))
		return;
	c->pool_t = jiffies;
	queue_work(system_long_wq, &c->pool_work);
}

/* a block that the DaVinci fills: if it is not ours yet (a reuse), now it is */
static void pool_claim(struct enc_chip *c, u32 phys, u32 len)
{
	int i = pool_page(c, phys);
	u32 n = DIV_ROUND_UP(len, POOL_PAGE);

	if (i < 0 || i < DISCARD_PAGES || i + n > c->pool_pages || c->pg_len[i] || c->pg_busy[i])
		return;
	memset(c->pg_busy + i, 1, n);
	c->pg_len[i] = n;
	c->pg_used += n;
}

static void pool_reset(struct enc_chip *c)
{
	spin_lock(&c->lock);
	memset(c->pg_busy, 0, c->pool_max);
	memset(c->pg_len, 0, c->pool_max * sizeof(*c->pg_len));
	memset(c->pg_busy, 1, DISCARD_PAGES);	/* never lent */
	c->ndbuf = 0;
	c->dbuf_i = 0;
	c->pg_used = 0;
	spin_unlock(&c->lock);
}

/* ------------------------------------------------------------------ */
/* H.264 bits                                                          */

struct bits {
	const u8 *p;
	unsigned int len, pos;	/* in bits */
	u8 rbsp[48];
};

/* the first bytes of a NAL without its emulation bytes (00 00 03) */
static void bits_init(struct bits *b, const u8 *nal, size_t n)
{
	unsigned int i, k = 0, zeros = 0;

	for (i = 0; i < n && k < sizeof(b->rbsp); i++) {
		if (zeros >= 2 && nal[i] == 3) {
			zeros = 0;
			continue;
		}
		zeros = nal[i] ? 0 : zeros + 1;
		b->rbsp[k++] = nal[i];
	}
	b->p = b->rbsp;
	b->len = k * 8;
	b->pos = 8;		/* after the NAL header */
}

static u32 bits_u(struct bits *b, unsigned int n)
{
	u32 v = 0;

	while (n--) {
		v <<= 1;
		if (b->pos < b->len)
			v |= (b->p[b->pos >> 3] >> (7 - (b->pos & 7))) & 1;
		b->pos++;
	}
	return v;
}

static u32 bits_ue(struct bits *b)
{
	unsigned int z = 0;

	while (b->pos < b->len && !bits_u(b, 1))
		z++;
	if (z > 31)
		return 0;
	return (1u << z) - 1 + bits_u(b, z);
}

/* log2_max_frame_num of an SPS (0 if it cannot be read) */
static int sps_log2_mfn(const u8 *nal, size_t n)
{
	struct bits b;
	u32 prof;

	bits_init(&b, nal, n);
	prof = bits_u(&b, 8);
	bits_u(&b, 16);
	bits_ue(&b);
	if (prof == 100 || prof == 110 || prof == 122 || prof == 244 || prof == 44 ||
	    prof == 83 || prof == 86 || prof == 118 || prof == 128) {
		if (bits_ue(&b) == 3)
			bits_u(&b, 1);
		bits_ue(&b);
		bits_ue(&b);
		bits_u(&b, 1);
		if (bits_u(&b, 1))
			return 0;	/* scaling matrices: not ours */
	}
	return bits_ue(&b) + 4;
}

/* Walk the NALs of an Annex B buffer: fn(nal, len) for each */
#define for_each_nal(buf, n, nal, nlen, i)					\
	for (i = 0; (nal = next_nal(buf, n, &i, &nlen)); )

static const u8 *next_nal(const u8 *b, size_t n, size_t *i, size_t *nlen)
{
	size_t s, e;

	for (s = *i; s + 3 <= n; s++)
		if (!b[s] && !b[s + 1] && b[s + 2] == 1)
			break;
	if (s + 3 > n)
		return NULL;
	s += 3;
	for (e = s; e + 3 <= n; e++)
		if (!b[e] && !b[e + 1] && (b[e + 2] == 1 || (b[e + 2] == 0 && e + 3 < n && b[e + 3] == 1)))
			break;
	if (e + 3 > n)
		e = n;
	*i = e;
	*nlen = e - s;
	return *nlen ? b + s : NULL;
}

/* ------------------------------------------------------------------ */
/* delivery to the user                                                */

static void enc_level_work(struct work_struct *w)
{
	struct enc_node *n = container_of(w, struct enc_node, level_work);
	static const u8 lv[][2] = {
		{ 10, V4L2_MPEG_VIDEO_H264_LEVEL_1_0 }, { 11, V4L2_MPEG_VIDEO_H264_LEVEL_1_1 },
		{ 12, V4L2_MPEG_VIDEO_H264_LEVEL_1_2 }, { 13, V4L2_MPEG_VIDEO_H264_LEVEL_1_3 },
		{ 20, V4L2_MPEG_VIDEO_H264_LEVEL_2_0 }, { 21, V4L2_MPEG_VIDEO_H264_LEVEL_2_1 },
		{ 22, V4L2_MPEG_VIDEO_H264_LEVEL_2_2 }, { 30, V4L2_MPEG_VIDEO_H264_LEVEL_3_0 },
		{ 31, V4L2_MPEG_VIDEO_H264_LEVEL_3_1 }, { 32, V4L2_MPEG_VIDEO_H264_LEVEL_3_2 },
		{ 40, V4L2_MPEG_VIDEO_H264_LEVEL_4_0 }, { 41, V4L2_MPEG_VIDEO_H264_LEVEL_4_1 },
		{ 42, V4L2_MPEG_VIDEO_H264_LEVEL_4_2 }, { 50, V4L2_MPEG_VIDEO_H264_LEVEL_5_0 },
		{ 51, V4L2_MPEG_VIDEO_H264_LEVEL_5_1 },
	};
	int idc = READ_ONCE(n->level_idc);
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(lv); i++)
		if (lv[i][0] == idc)
			v4l2_ctrl_s_ctrl(n->c_level, lv[i][1]);
}

/*
 * One access unit (a, plus b: the second section of the split encoder) to
 * the next buffer of the node.  Called with the lock of the producer
 * (chip->lock or pair->lock): no sleeping.  Returns the fast update to ask
 * for (-1: none, 0: an IDR, 2: intra).
 */
static int node_deliver(struct enc_node *n, const u8 *a, size_t alen, const u8 *b, size_t blen)
{
	bool idr = false, has_sps = false;
	const u8 *nal;
	size_t i, nlen, total;
	struct enc_buf *buf;
	unsigned int period;
	int fu = -1;
	u8 *dst;

	for_each_nal(a, alen, nal, nlen, i) {
		switch (nal[0] & 0x1f) {
		case 5:
			idr = true;
			break;
		case 7:
			has_sps = true;
			if (nlen <= sizeof(n->sps)) {
				memcpy(n->sps, nal, nlen);
				n->sps_len = nlen;
			}
			if (nlen > 3 && nal[3] != n->level_idc) {
				WRITE_ONCE(n->level_idc, nal[3]);
				schedule_work(&n->level_work);
			}
			break;
		case 8:
			if (nlen <= sizeof(n->pps)) {
				memcpy(n->pps, nal, nlen);
				n->pps_len = nlen;
			}
			break;
		}
	}

	if (n->skip) {
		/*
		 * The burst after a pause: away (at least resume_skip pictures and
		 * until 3 in a row are under twice the size the rate gives, at most
		 * 3 s), then an IDR.
		 */
		size_t expected = n->bitrate / 8 / max(n->fps, 1u);

		n->skipped++;
		n->drops++;
		n->calm = alen + blen < 2 * expected ? n->calm + 1 : 0;
		if ((n->skipped >= n->skip && n->calm >= 3) || n->skipped >= 90) {
			n->skip = 0;
			n->need_idr = true;
			n->t_keyreq = jiffies;
			return 2;
		}
		return -1;
	}
	if (n->need_idr && !idr) {
		n->drops++;
		if (time_after(jiffies, n->t_keyreq + HZ / 2)) {
			n->t_keyreq = jiffies;
			fu = 2;
		}
		return fu;
	}

	spin_lock(&n->qlock);
	buf = list_first_entry_or_null(&n->queued, struct enc_buf, list);
	if (buf)
		list_del(&buf->list);
	spin_unlock(&n->qlock);
	if (!buf) {
		/* the user does not read: the next one has to be an IDR */
		n->drops++;
		n->need_idr = true;
		n->t_keyreq = jiffies;
		return 2;
	}

	total = alen + blen;
	if (idr && !has_sps && n->sps_len && n->pps_len)
		total += 8 + n->sps_len + n->pps_len;
	if (total > vb2_plane_size(&buf->vb.vb2_buf, 0)) {
		vb2_set_plane_payload(&buf->vb.vb2_buf, 0, 0);
		vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_ERROR);
		n->drops++;
		n->need_idr = true;
		n->t_keyreq = jiffies;
		return 0;
	}
	dst = vb2_plane_vaddr(&buf->vb.vb2_buf, 0);
	if (idr && !has_sps && n->sps_len && n->pps_len) {
		static const u8 sc[4] = { 0, 0, 0, 1 };

		memcpy(dst, sc, 4);
		memcpy(dst + 4, n->sps, n->sps_len);
		dst += 4 + n->sps_len;
		memcpy(dst, sc, 4);
		memcpy(dst + 4, n->pps, n->pps_len);
		dst += 4 + n->pps_len;
	}
	memcpy(dst, a, alen);
	if (blen)
		memcpy(dst + alen, b, blen);
	vb2_set_plane_payload(&buf->vb.vb2_buf, 0, total);
	buf->vb.field = V4L2_FIELD_NONE;
	buf->vb.sequence = n->sequence++;
	buf->vb.flags &= ~(V4L2_BUF_FLAG_KEYFRAME | V4L2_BUF_FLAG_PFRAME);
	buf->vb.flags |= idr ? V4L2_BUF_FLAG_KEYFRAME : V4L2_BUF_FLAG_PFRAME;
	buf->vb.vb2_buf.timestamp = ktime_get_ns();
	vb2_buffer_done(&buf->vb.vb2_buf, VB2_BUF_STATE_DONE);
	n->frames++;
	n->bytes += total;

	/* the GOP: the encoder only makes an IDR when it is asked for one */
	n->need_idr = false;
	n->since_idr = idr ? 0 : n->since_idr + 1;
	period = n->iperiod ?: n->gop;
	if (period == 1)
		fu = 2;
	else if (period > 1 && (n->since_idr + 1) % period == 0)
		fu = 0;
	return fu;
}

/* ------------------------------------------------------------------ */
/* the access units of the encoders                                    */

static void fast_update(struct enc_chip *c, struct enc_slot *s, int type)
{
	if (type >= 0 && s->enc)
		chip_post(c, "SendFastUpdate %x %d", s->enc, type);
}

static void pair_fast_update(int type)
{
	unsigned int k;

	for (k = 0; k < ENC_NCHIPS; k++)
		fast_update(&enc_chips[k], &enc_chips[k].slot[0], type);
}

static void pair_flush(struct enc_pair *p, struct enc_section *drop, unsigned int *nd)
{
	unsigned int k, i;

	for (k = 0; k < ENC_NCHIPS; k++) {
		for (i = 0; i < p->qn[k]; i++)
			drop[(*nd)++] = p->q[k][i];
		p->qn[k] = 0;
	}
}

/* A section of the split encoder: join it with the other one's */
static void pair_section(struct enc_chip *c, const u8 *au, size_t len)
{
	struct enc_section drop[2 * PAIR_Q + 2], sec;
	struct enc_pair *p = &enc_pair;
	unsigned int me = c->section - 1, other = !me, nd = 0, i, j;
	const u8 *nal, *slice = NULL;
	size_t k, nlen, slen = 0;
	bool idr = false;
	int fu = -1, log2;

	for_each_nal(au, len, nal, nlen, k) {
		u8 t = nal[0] & 0x1f;

		if (t == 7 && me == 0) {
			log2 = sps_log2_mfn(nal, nlen);
			if (log2 >= 4 && log2 <= 16)
				WRITE_ONCE(p->log2_mfn, log2);
		}
		if (t == 5)
			idr = true;
		if ((t == 1 || t == 5) && !slice) {
			slice = nal;
			slen = nlen;
		}
	}
	if (!slice)
		return;
	if (c->wait_idr) {
		if (!idr)
			return;
		c->wait_idr = false;
		c->idr_count = 0;
	}
	c->idr_count += idr;
	log2 = READ_ONCE(p->log2_mfn);
	if (!log2 || !READ_ONCE(p->owner))
		return;
	{
		struct bits b;

		bits_init(&b, slice, slen);
		bits_ue(&b);		/* first_mb_in_slice */
		bits_ue(&b);		/* slice_type */
		bits_ue(&b);		/* pic_parameter_set_id */
		sec.key = (c->idr_count << 16) | bits_u(&b, log2);
	}
	sec.data = kvmemdup(au, len, GFP_KERNEL);
	if (!sec.data)
		return;
	sec.len = len;

	spin_lock(&p->lock);
	for (j = 0; j < p->qn[other]; j++)
		if (p->q[other][j].key == sec.key)
			break;
	if (j < p->qn[other]) {
		struct enc_section o = p->q[other][j];

		/* what is older on either side has lost its pair */
		for (i = 0; i < j; i++)
			drop[nd++] = p->q[other][i];
		for (i = j + 1; i < p->qn[other]; i++)
			p->q[other][i - j - 1] = p->q[other][i];
		p->qn[other] -= j + 1;
		for (i = 0; i < p->qn[me]; i++)
			drop[nd++] = p->q[me][i];
		p->qn[me] = 0;
		p->unmatched = 0;
		p->joined++;
		p->dropped += nd;
		if (p->owner)
			fu = me == 0 ? node_deliver(p->owner, sec.data, sec.len, o.data, o.len) :
				       node_deliver(p->owner, o.data, o.len, sec.data, sec.len);
		drop[nd++] = sec;
		drop[nd++] = o;
	} else {
		if (p->qn[me] == PAIR_Q) {
			p->dropped++;
			drop[nd++] = p->q[me][0];
			for (i = 1; i < PAIR_Q; i++)
				p->q[me][i - 1] = p->q[me][i];
			p->qn[me]--;
		}
		p->q[me][p->qn[me]++] = sec;
		if (++p->unmatched > 60) {
			/* the IDR counts drifted apart: count again from the next IDR */
			pair_flush(p, drop, &nd);
			p->unmatched = 0;
			for (i = 0; i < ENC_NCHIPS; i++)
				enc_chips[i].wait_idr = true;
			fu = 0;
			pr_warn(DRV_NAME ": the split sections do not pair: resynchronizing\n");
		}
	}
	spin_unlock(&p->lock);
	for (i = 0; i < nd; i++)
		kvfree(drop[i].data);
	if (fu >= 0)
		pair_fast_update(fu);
}

/* the marker of the last packet: the access unit (or the section) is complete */
static void au_complete(struct enc_chip *c, int k)
{
	struct enc_slot *s = &c->slot[k];
	size_t len = s->au_len, tail = 0, i, nlen;
	struct enc_node *n;
	const u8 *nal;
	int fu = -1;

	if (debug & 4)
		pr_info(DRV_NAME ": #%d/%d AU %zu bytes, %u packets in %u buffers%s\n", c->idx, k,
			s->au_len, s->au_pkts, s->au_bufs, s->au_bad ? " BAD" : "");
	if (!s->au_len || s->au_bad) {
		len = 0;
		goto out;
	}
	/*
	 * SPS/PPS/SEI after the last slice belong to the next picture (the
	 * packetizer puts the parameter sets of an IDR before the marker of
	 * the picture before it): they stay for the next access unit.
	 */
	for_each_nal(s->au, s->au_len, nal, nlen, i) {
		u8 t = nal[0] & 0x1f;

		if (t >= 1 && t <= 5)
			tail = 0;
		else if (!tail && (t == 6 || t == 7 || t == 8 || t == 9) && nal - s->au >= 4)
			tail = nal - 4 - s->au;
	}
	if (tail)
		len = tail;
	s->aus++;
	s->bytes += len;
	if (c->mode == MODE_SPLIT) {
		pair_section(c, s->au, len);
		goto out;
	}
	spin_lock(&c->lock);
	n = s->owner;
	if (n)
		fu = node_deliver(n, s->au, len, NULL, 0);
	spin_unlock(&c->lock);
	fast_update(c, s, fu);
out:
	if (tail && !s->au_bad) {
		memmove(s->au, s->au + tail, s->au_len - tail);
		s->au_len -= tail;
	} else {
		s->au_len = 0;
	}
	s->au_bad = false;
	s->au_bufs = 0;
	s->au_pkts = 0;
	s->nal_len = 0;
}

static void au_append(struct enc_slot *s, const void *p, size_t n)
{
	if (s->au_bad)
		return;
	if (s->au_len + n > s->au_cap) {
		size_t cap = max(s->au_cap * 2, s->au_len + n + 65536);
		u8 *a;

		if (cap > AU_MAX) {
			s->au_bad = true;
			return;
		}
		a = kvmalloc(cap, GFP_KERNEL);
		if (!a) {
			s->au_bad = true;
			return;
		}
		if (s->au_len)
			memcpy(a, s->au, s->au_len);
		kvfree(s->au);
		s->au = a;
		s->au_cap = cap;
	}
	memcpy(s->au + s->au_len, p, n);
	s->au_len += n;
}

/* A NAL starts: a start code, unless it is the next piece of a long one */
static void nal_start(struct enc_slot *s)
{
	static const u8 sc[4] = { 0, 0, 0, 1 };

	if (s->nal_len && s->nal_len % NAL_PIECE == 0) {
		s->joins++;
		return;
	}
	au_append(s, sc, 4);
	s->nal_len = 0;
}

static void nal_append(struct enc_slot *s, const void *p, size_t n)
{
	au_append(s, p, n);
	s->nal_len += n;
}

/* An RFC 6184 payload of the packetizer of Polycom, as Annex B */
static void depacketize(struct enc_slot *s, const u8 *p, size_t n)
{
	unsigned int type;

	if (!n)
		return;
	type = p[0] & 0x1f;
	if (type >= 1 && type <= 23) {
		nal_start(s);
		nal_append(s, p, n);
	} else if (type == 24) {		/* STAP-A */
		size_t i = 1;

		while (i + 2 <= n) {
			size_t l = p[i] << 8 | p[i + 1];

			i += 2;
			if (i + l > n)
				break;
			nal_start(s);
			nal_append(s, p + i, l);
			i += l;
		}
	} else if (type == 28 && n > 2) {	/* FU-A */
		if (p[1] & 0x80) {
			u8 hdr = (p[0] & 0xe0) | (p[1] & 0x1f);

			nal_start(s);
			nal_append(s, &hdr, 1);
		}
		nal_append(s, p + 2, n - 2);
	}
}

/* ProxyReturnBuf by the data channel (the control one does not free it) */
static void return_buf(struct enc_chip *c, u32 owner, u32 src)
{
	char m[0x40];
	size_t l;
	u32 phys = 0;

	memset(m, ' ', sizeof(m));
	l = scnprintf(m, sizeof(m), "%8.8x 1 CALL ProxyReturnBuf %x %x", chip_tag(c), owner, src);
	spin_lock(&c->lock);
	phys = c->ndbuf;	/* NDBUF normally; fewer only if the DaVinci gave fewer */
	spin_unlock(&c->lock);
	if (phys) {
		m[l] = ' ';
		m[sizeof(m) - 1] = '\0';
		/* the buffer of the ring slot: written again only once the DaVinci read it */
		if (!dm6467_rproc_send_data_ring(c->dm, c->dbuf, phys, m, sizeof(m)))
			return;
		m[l] = '\0';
	}
	dm6467_rproc_send(c->dm, m);
}

/*
 * A buffer "Input" that the DaVinci left in the pool: the text of the call,
 * the BufT and the "big buffer" of the Unpacker (per packet a u32 N, the
 * PacketDescT of 0xB4 bytes and at +0x1B4 the payload; N = 0 ends it).
 */
static void chip_data(void *priv, u32 phys, u32 len)
{
	struct enc_chip *c = priv;
	u8 *b, *buf, *data, *end;
	u32 (*rd32)(const void *) = get_unaligned_le32;
	u32 pdata, ptr, blen, owner, src, off;
	unsigned int desclen, dst = 0;
	char head[0x41];
	int k;

	c->n_in++;
	WRITE_ONCE(c->t_data, jiffies);
	b = pool_va(c, phys, len);
	if (!b || len < 0x80) {
		c->n_bad++;
		pr_warn_ratelimited(DRV_NAME ": #%d: a record outside the pool: %08x+%u\n",
				    c->idx, phys, len);
		return;
	}
	if (phys >= c->discard && phys < c->discard + DISCARD_PAGES * POOL_PAGE) {
		/* what went to the discard block: lost, but its buffer goes back */
		c->n_bad++;
		buf = b + 0x40;
		desclen = buf[8] | buf[9] << 8;
		rd32 = desclen == 0x40 || desclen >= 0xb4 ? get_unaligned_le32 : get_unaligned_be32;
		return_buf(c, rd32(buf + 0x34), rd32(buf + 0x2c));
		return;
	}
	spin_lock(&c->lock);
	pool_claim(c, phys, len);
	spin_unlock(&c->lock);
	memcpy(head, b, 0x40);
	head[0x40] = '\0';
	if (sscanf(head, "%*x %*u CALL %*s %x", &dst) != 1)
		dst = 0;
	k = dst == COOKIE_UNPACK1 ? 1 : 0;

	buf = b + 0x40;
	desclen = buf[8] | buf[9] << 8;
	if (desclen != 0x40 && desclen < 0xb4) {
		desclen = buf[8] << 8 | buf[9];
		rd32 = get_unaligned_be32;
	}
	if (desclen != 0x40 && desclen < 0xb4) {
		c->n_bad++;
		pr_warn_ratelimited(DRV_NAME ": #%d: odd BufT\n", c->idx);
		return;
	}
	pdata = rd32(buf + 0x10);
	ptr = rd32(buf + 0x18);
	blen = rd32(buf + 0x1c);
	src = rd32(buf + 0x2c);
	owner = rd32(buf + 0x34);
	if (ptr < pdata || (u64)0x40 + desclen + (ptr - pdata) + blen > len) {
		c->n_bad++;
		pr_warn_ratelimited(DRV_NAME ": #%d: BufT outside its buffer\n", c->idx);
		goto out;
	}
	data = buf + desclen + (ptr - pdata);
	end = data + blen;
	c->slot[k].au_bufs++;

	for (off = 0; data + off + 4 <= end; ) {
		u32 n = get_unaligned_le32(data + off), plen, flags;
		const u8 *pd = data + off + 4;

		if (!n)
			break;
		if ((u64)off + 4 + 0x1b4 + n > (u64)(end - data)) {
			c->slot[k].au_bad = true;
			break;
		}
		plen = get_unaligned_le32(pd + 0x1c);
		flags = get_unaligned_le32(pd + 0x9c);	/* bit 0: end of the picture */
		if (plen > n) {
			c->slot[k].au_bad = true;
			break;
		}
		c->slot[k].au_pkts++;
		if (debug & 8)
			pr_info(DRV_NAME ": #%d/%d pkt N %u len %u nal %02x %02x flags %x\n", c->idx,
				k, n, plen, pd[0x1b4], pd[0x1b5], flags);
		depacketize(&c->slot[k], pd + 0x1b4, plen);
		if (flags & 1)
			au_complete(c, k);
		off += 4 + 0x1b4 + n;
	}
out:
	return_buf(c, owner, src);
}

/* The CALLs of the DaVinci to the host's modules, as dhdcam answers them */
static void chip_call(struct enc_chip *c, const char *m, u32 tag, unsigned int prio,
		      const char *func, u32 h)
{
	char r[160];
	u32 a1 = 0, a2 = 0;

	if (h < COOKIE_BASE || h > COOKIE_BASE + 0xff)
		return;		/* for another client of the DaVinci */
	sscanf(m, "%*x %*u CALL %*s %*x %x %x", &a1, &a2);
	if (debug & 2)
		pr_info(DRV_NAME ": #%d <- %s\n", c->idx, m);
	if (!strcmp(func, "ProxyAllocMem")) {
		unsigned int size = 0;
		u32 p;

		if (sscanf(m, "%*x %*u CALL %*s %*x %u", &size) != 1)
			size = 0;
		/*
		 * No pool, no answer: 0 is the PPC's RAM.  Not expected: a chain is
		 * built with its pool, and one from before gets it at enc_chip_init().
		 */
		if (!smp_load_acquire(&c->nseg)) {
			pr_warn_ratelimited(DRV_NAME ": #%d: ProxyAllocMem with no pool\n", c->idx);
			return;
		}
		spin_lock(&c->lock);
		p = size ? pool_alloc(c, size) : 0;
		enc_pool_check(c, !p);
		if (!p) {
			/* never 0 (the PPC's RAM at 0): the discard block */
			p = c->discard;
			c->pool_full++;
			c->discards++;
		}
		spin_unlock(&c->lock);
		if (p == c->discard)
			pr_warn_ratelimited(DRV_NAME ": #%d: the pool is full (%u bytes asked): discard block\n",
					    c->idx, size);
		snprintf(r, sizeof(r), "%8.8x %u RETN ProxyAllocMem %x %x", tag, prio, h, p);
	} else if (!strcmp(func, "ProxyFreeMem")) {
		spin_lock(&c->lock);
		pool_free(c, a1);
		spin_unlock(&c->lock);
		snprintf(r, sizeof(r), "%8.8x %u RETN ProxyFreeMem %x 0", tag, prio, h);
	} else if (!strcmp(func, "ProxyReturnBuf") || !strcmp(func, "CallCallbacks")) {
		return;
	} else if (!strcmp(func, "ProxyBacklog")) {
		/* what our output has pending: nothing (with -25 it sends nothing) */
		snprintf(r, sizeof(r), "%8.8x %u RETN ProxyBacklog %x 0", tag, prio, h);
	} else if (!strcmp(func, "SendCmd") && h == COOKIE_REMMSG && c->remmsg) {
		/* a configuration key the DaVinci asks for: none */
		snprintf(r, sizeof(r), "%8.8x %u RETN SendCmd %x 0", tag, prio, h);
		dm6467_rproc_send(c->dm, r);
		snprintf(r, sizeof(r), "%8.8x 0 CALL SendRsp %x 0 %x %x ", chip_tag(c),
			 c->remmsg, a1, a2);
	} else if (!strcmp(func, "SendRsp") && h == COOKIE_REMMSG) {
		snprintf(r, sizeof(r), "%8.8x %u RETN SendRsp %x 0", tag, prio, h);
	} else {
		pr_info_ratelimited(DRV_NAME ": #%d: a call without a server: %.80s\n", c->idx, m);
		snprintf(r, sizeof(r), "%8.8x %u RETN %s %x -25", tag, prio, func, h);
	}
	dm6467_rproc_send(c->dm, r);
}

static void chip_msg(void *priv, const char *m, size_t len)
{
	struct enc_chip *c = priv;
	unsigned int tag, prio, h = 0;
	char kind[8], func[48];
	int off = 0;

	if (sscanf(m, "%x %u %7s %47s %x %n", &tag, &prio, kind, func, &h, &off) < 4)
		return;
	if (!strcmp(kind, "RETN")) {
		spin_lock(&c->lock);
		if (c->rpc_tag && tag == c->rpc_tag && !c->rpc_done) {
			strscpy(c->rpc_out, off > 0 && off < len ? m + off : "", sizeof(c->rpc_out));
			strim(c->rpc_out);
			WRITE_ONCE(c->rpc_done, true);
			wake_up(&c->rpc_wq);
		}
		spin_unlock(&c->lock);
		if (debug & 1)
			pr_info(DRV_NAME ": #%d <- %s\n", c->idx, m);
		return;
	}
	if (!strcmp(kind, "CALL"))
		chip_call(c, m, tag, prio, func, h);
}

/*
 * dm6467_rproc resets the chip (its safe reset): our own chip_reboot(), or
 * somebody else's (recovery, an administrator).  Then whatever ran on it is
 * lost: its streams get an error and the next chain starts from nothing
 * (chip_ext_reset()), without a second reset.  Called from the task doing
 * the reset (maybe ours, holding enc_lock): no lock is taken here.
 */
static void chip_reset_cb(void *priv, bool up)
{
	struct enc_chip *c = priv;

	if (READ_ONCE(c->self_reset))
		return;
	if (!up) {
		pr_info(DRV_NAME ": DM6467 #%d: reset by dm6467_rproc\n", c->idx);
		WRITE_ONCE(c->broken, true);
		chip_error_streams(c);
	} else {
		WRITE_ONCE(c->ext_reset, true);
	}
}

static const struct dm6467_client_ops enc_client_ops = {
	.msg = chip_msg,
	.data = chip_data,
	.reset = chip_reset_cb,
};

/* ------------------------------------------------------------------ */
/* the chains                                                          */

/* VideoChanFormatT, in the order of VideoChanSetOutputFormatProxyClient */
static void vfmt(char *b, size_t n, int bitstream, unsigned int w, unsigned int h,
		 unsigned int ystride, unsigned int uvstride, int vf)
{
	snprintf(b, n, "%d %u %u %u %u %u 0 0 %u %u 0 0 0 %d 3 0 0 0 0 0 0",
		 bitstream, w, h, w, h, h, ystride, uvstride, vf);
}

static void chip_forget(struct enc_chip *c)
{
	unsigned int k;

	if (!c->torn) {		/* after a teardown the remmsg is still there */
		c->remmsg = 0;
		c->mods_built = 0;
	}
	c->torn = false;
	c->vin = c->fc = c->img = c->vch = 0;
	for (k = 0; k < ENC_NSLOTS; k++) {
		struct enc_slot *s = &c->slot[k];

		s->created = false;
		s->paused = false;
		s->vch2 = s->img2 = s->enc = 0;
		s->au_len = 0;
		s->au_bad = false;
	}
	c->built = false;
	c->capturing = false;
	c->mode = MODE_NONE;
	c->broken = false;
	c->idr_count = 0;
	c->wait_idr = false;
	pool_reset(c);
}

/* Up and with its IPC, ready for armavc's RPC */
static int chip_wait_ipc(struct enc_chip *c, unsigned int secs)
{
	unsigned int i;

	for (i = 0; i < secs * 10; i++) {
		if (dm6467_rproc_ipc_up(c->dm))
			return 0;
		msleep(100);
	}
	pr_err(DRV_NAME ": DM6467 #%d: no IPC after %u s\n", c->idx, secs);
	return -ETIMEDOUT;
}

/* A clean DaVinci: reset by its watchdog and booted again */
static int chip_reboot(struct enc_chip *c)
{
	int ret;

	pr_info(DRV_NAME ": DM6467 #%d: reset and boot again (a new chain)\n", c->idx);
	WRITE_ONCE(c->self_reset, true);
	ret = dm6467_rproc_reboot(c->dm);
	WRITE_ONCE(c->self_reset, false);
	WRITE_ONCE(c->ext_reset, false);
	chip_forget(c);
	if (!ret)
		ret = chip_wait_ipc(c, 60);
	if (!ret)
		msleep(3000);	/* armavc a little after the rings */
	c->broken = ret != 0;
	return ret;
}

/*
 * Reset by somebody else since we looked (chip_reset_cb()): nothing of ours
 * is on it; once its IPC is up (and armavc a little after) it is clean, so
 * the new chain needs no reset of its own.  Under enc_lock.
 */
static void chip_ext_reset(struct enc_chip *c)
{
	if (!READ_ONCE(c->ext_reset))
		return;
	WRITE_ONCE(c->ext_reset, false);
	chip_forget(c);
	if (!dm6467_rproc_ipc_up(c->dm)) {
		if (chip_wait_ipc(c, 60)) {
			c->broken = true;
			return;
		}
		msleep(3000);	/* armavc a little after the rings */
	}
	pr_info(DRV_NAME ": DM6467 #%d: up again after a reset by dm6467_rproc: a new chain without a reset\n",
		c->idx);
}

/* something of ours or of another client runs on it: it can do DMA */
static bool chip_alive(struct enc_chip *c)
{
	return c->dm && (c->built || dm6467_rproc_mods(c->dm));
}

/*
 * Before a reset: everything disabled and the data path quiet (no record
 * for 300 ms, at most 3 s), so that no PCI write of the DaVinci is cut by
 * the reset.  The reset of a chip that had just been coding, with buffers
 * in flight and the other chip alive, hung the PPC between "bus master
 * off" and the end of the reset (2026-11-10 10:26).
 */
static void chip_quiesce(struct enc_chip *c)
{
	unsigned long t0 = jiffies;
	unsigned int k;
	int err = 0;

	if (!c->attached || !c->built || c->broken)
		return;
	chk(c, &err, "SetEnable", c->vin, "0");
	for (k = 0; k < ENC_NSLOTS; k++) {
		struct enc_slot *s = &c->slot[k];
		int e = 0;

		if (!s->created)
			continue;
		if (s->vch2)
			chk(c, &e, "SetEnable", s->vch2, "0");
		e = 0;
		chk(c, &e, "SetEnable", s->img2, "0");
		e = 0;
		chk(c, &e, "SetEnable", s->enc, "0");
	}
	c->capturing = false;
	while (time_before(jiffies, t0 + 3 * HZ) &&
	       time_before(jiffies, READ_ONCE(c->t_data) + HZ * 3 / 10))
		msleep(50);
	pr_info(DRV_NAME ": DM6467 #%d: quiet for the reset after %u ms (%u pool pages lent)\n",
		c->idx, jiffies_to_msecs(jiffies - t0), c->pg_used);
}

/*
 * A new chain on c: reset it, and the other chip too if something runs on it
 * (never one alone while the other one is alive; with reset_alone, only when
 * the other one streams).  -EBUSY if the other one streams.
 */
/*
 * The chain taken apart without a reset, as the factory does when a call
 * changes its resolution (doc 24 §8 C: ChangeState 3 and ProxyFreeMod in
 * reverse order): everything quiet, the encoder branches unhooked and
 * freed, then the capture.  The remmsg stays.  On any failure the chip is
 * marked broken (and then reset, with the rule of dm6467_rproc).
 */
static int chain_teardown(struct enc_chip *c)
{
	unsigned int k, i;
	int err = 0;

	if (!c->built || c->broken)
		return -EINVAL;
	pr_info(DRV_NAME ": DM6467 #%d: taking the chain apart (no reset)\n", c->idx);
	chip_quiesce(c);
	for (k = 0; k < ENC_NSLOTS; k++) {
		struct enc_slot *s = &c->slot[k];

		if (!s->created)
			continue;
		chk(c, &err, "DeleteOutput", c->vch, "%x %u", s->vch2 ?: s->img2, c->proc);
		if (s->vch2)
			chk(c, &err, "DeleteOutput", s->vch2, "%x %u", s->img2, c->proc);
		chk(c, &err, "DeleteOutput", s->img2, "%x %u", s->enc, c->proc);
		chk(c, &err, "ChangeState", s->enc, "3");
		chk(c, &err, "ChangeState", s->img2, "3");
		if (s->vch2)
			chk(c, &err, "ChangeState", s->vch2, "3");
		if (k == 0)	/* the buffers of the DaVinci for ProxyReturnBuf */
			for (i = 0; i < c->ndbuf; i++)
				chk(c, &err, "ProxyFreeMem", c->dbuf_owner, "%x", c->dbuf[i]);
		mod_free(c, &err, s->enc);
		mod_free(c, &err, s->img2);
		if (s->vch2)
			mod_free(c, &err, s->vch2);
	}
	chk(c, &err, "DeleteOutput", c->img, "%x %u", c->vch, c->proc);
	chk(c, &err, "DeleteOutput", c->fc, "%x %u", c->img, c->proc);
	chk(c, &err, "DeleteOutput", c->vin, "%x %u", c->fc, c->proc);
	chk(c, &err, "ChangeState", c->vin, "3");	/* closes the VPIF */
	chk(c, &err, "ChangeState", c->fc, "3");
	chk(c, &err, "ChangeState", c->img, "3");
	chk(c, &err, "ChangeState", c->vch, "3");
	mod_free(c, &err, c->vch);
	mod_free(c, &err, c->img);
	mod_free(c, &err, c->fc);
	mod_free(c, &err, c->vin);
	if (err) {
		pr_err(DRV_NAME ": DM6467 #%d: the teardown failed (%d): it will be reset\n",
			c->idx, err);
		c->broken = true;
		return err;
	}
	c->torn = true;
	c->mods_built = dm6467_rproc_mods(c->dm);
	chip_forget(c);
	c->torn = true;		/* chip_forget() of the build must keep the remmsg */
	c->mods_built = dm6467_rproc_mods(c->dm);
	return 0;
}

/* Something on the chip that the new chain cannot live with: take it apart or reset */
static bool chip_dirty(struct enc_chip *c)
{
	chip_ext_reset(c);
	if (teardown && c->built && !c->broken && !chain_teardown(c))
		return dm6467_rproc_mods(c->dm) != c->mods_built;
	return c->built || c->broken || dm6467_rproc_mods(c->dm) != c->mods_built;
}

static int enc_reset(struct enc_chip *c)
{
	struct enc_chip *o = &enc_chips[c == &enc_chips[0]];
	bool both = o->attached && chip_alive(o);
	int ret, r2 = 0;

	if (both && o->users) {
		if (!reset_alone) {
			pr_info(DRV_NAME ": DM6467 #%d needs a reset and #%d streams: busy\n",
				c->idx, o->idx);
			return -EBUSY;
		}
		both = false;
	}
	chip_quiesce(c);
	if (both)
		chip_quiesce(o);
	ret = chip_reboot(c);
	if (both)
		r2 = chip_reboot(o);
	return ret ?: r2;
}

/* The capture: VideoInChannel -> HwFormatConverter -> ImageProc -> VideoChannel */
static int chain_capture(struct enc_chip *c, int *err, unsigned int vch_fps, unsigned int bufs)
{
	unsigned int w = c->src_w, h = c->src_h, hz = c->src_hz;
	char f422[128], fnv[128];

	c->building = true;
	if (!c->remmsg)
		c->remmsg = mk(c, err, "remmsg", COOKIE_REMMSG, c->proc);
	c->vin = mk(c, err, "VideoInChannel", COOKIE_BASE + 1, 1);
	c->fc = mk(c, err, "HwFormatConverter", COOKIE_BASE + 2, 2);
	c->img = mk(c, err, "ImageProc", COOKIE_BASE + 3, 3);
	c->vch = mk(c, err, "VideoChannel", COOKIE_BASE + 7, 7);
	if (*err)
		return *err;
	/* the capture in 4:2:2 semiplanar (what the VPIF gives), the rest NV12 */
	vfmt(f422, sizeof(f422), 0, w, h, w, w / 2, kYUV422NV12);
	vfmt(fnv, sizeof(fnv), 0, w, h, w, w / 2, kYUV420NV12);

	chk(c, err, "SetHwParms", c->vin, "8 %d 5 1920 1080 6", c->idx + 1);
	chk(c, err, "SetEnable", c->vin, "0");
	chk(c, err, "SetWorkTask", c->vin, "vin 7 0 1 1 1 1");
	chk(c, err, "SetIOParams", c->vin, "%d %u %u 0 -1 %u", 0x43414d31, hz, hz, bufs);
	chk(c, err, "SetCaptureParameters", c->vin, "0 0");
	chk(c, err, "SetInputFormat", c->vin, "%s", f422);
	chk(c, err, "SetOutputFormat", c->vin, "%s", f422);

	chk(c, err, "SetPassThroughMode", c->fc, "0");
	chk(c, err, "setOutputBuffer", c->fc, "2 0 1920 1080");
	chk(c, err, "setFCType", c->fc, "420");
	chk(c, err, "setBaseFrameRate", c->fc, "60");
	chk(c, err, "SetWorkTask", c->fc, "vin 7 0 1 1 2 1");
	chk(c, err, "SetOutputFormat", c->fc, "%s", fnv);

	chk(c, err, "SetWorkTask", c->img, "vin 7 0 1 1 3 1");
	chk(c, err, "SetMinResParameters", c->img, "0 %u %u", w, h);
	chk(c, err, "SetFreeBufParms", c->img, "4 %u 188 64 1", w * 2 * h);
	chk(c, err, "SetPassThroughMode", c->img, "1");
	chk(c, err, "SetOutputFormat", c->img, "%s", fnv);

	chk(c, err, "AddOutput", c->vin, "%x %u", c->fc, c->proc);
	chk(c, err, "AddOutput", c->fc, "%x %u", c->img, c->proc);
	chk(c, err, "AddOutput", c->img, "%x %u", c->vch, c->proc);

	chk(c, err, "SetFrameRate", c->vch, "%u", vch_fps);
	chk(c, err, "ChangeState", c->vch, "1");
	chk(c, err, "SetEnable", c->vch, "1");
	chk(c, err, "ChangeState", c->img, "1");
	chk(c, err, "SetEnable", c->img, "1");
	chk(c, err, "ChangeState", c->fc, "1");
	chk(c, err, "SetEnable", c->fc, "1");
	/* before opening: without SetCaptureFrameRate the cap task dies */
	chk(c, err, "SetCaptureFrameRate", c->vin, "%u", hz * 10);
	chk(c, err, "SetHwFrameCounterPresent", c->vin, "1");
	/*
	 * The camera present (no blue screen) before opening, as dhdcam -M:
	 * after it, with the encoders already running, the call was not
	 * answered and armavc aborted ("encidx is same as sendidx", measured
	 * 2026-11-06 with the chain built right after a reset).
	 */
	chk(c, err, "SetCameraPresent", c->vin, "1");
	return *err;
}

static void chain_dbufs(struct enc_chip *c, u32 h);

/* An encoder branch: [VideoChannel[x00]] -> ImageProc[x01] -> H26xEncoder[x06] */
static int chain_encoder(struct enc_chip *c, int *err, int k)
{
	struct enc_slot *s = &c->slot[k];
	unsigned int w = s->w, h = s->h, inst = k ? 200 : 100, ck = k ? 0x20 : 0x10;
	/* all in enc1 (PLCMV is not reentrant), funcOrder o, 2o, 3o (task_order) */
	int o = task_order ? 1 : 0;
	char fnv[128], fbs[128];
	int smode;

	c->building = true;
	s->cookie = k ? COOKIE_UNPACK1 : COOKIE_UNPACK0;
	/* the second encoder may fill the two pieces; without the second one it still works */
	if (k)
		enc_pool_up(c, POOL_SEGS);
	/* the split chain goes without VideoChannel[100] (§8.35: no decimation) */
	if (c->mode != MODE_SPLIT)
		s->vch2 = mk(c, err, "VideoChannel", COOKIE_BASE + ck, inst);
	s->img2 = mk(c, err, "ImageProc", COOKIE_BASE + ck + 1, inst + 1);
	s->enc = mk(c, err, "H26xEncoder", COOKIE_BASE + ck + 6, inst + 6);
	if (*err)
		return *err;
	vfmt(fnv, sizeof(fnv), 0, w, h, w, w / 2, kYUV420NV12);
	vfmt(fbs, sizeof(fbs), 1, w, h, w, w, kBitstream);
	smode = c->mode != MODE_SPLIT ? 1 : c->section == 1 ? 2 : 3;

	chk(c, err, "SetWorkTask", s->enc, "enc1 6 32768 1 1 %d 0", 3 * o);
	chk(c, err, "SetClassification", s->enc, "1");
	chk(c, err, "SetCurrentSection", s->enc, "%d %d", c->mode == MODE_SPLIT ? c->section : 1,
	    c->mode == MODE_SPLIT ? 2 : 1);
	chk(c, err, "SetSectionMode", s->enc, "%d", smode);
	chk(c, err, "SetAlgorithm", s->enc, "3");
	chk(c, err, "SetProfileIdc", s->enc, "%u", s->profile);
	/* the most it may ever code here: the source (so that a reconfiguration can grow) */
	chk(c, err, "SetMaxCodingFormat", s->enc, "%u %u", c->src_w, c->src_h);
	/* declared at 60: the other clock mode of TI's encoder, ~26 ms a 720p picture (§8.34) */
	chk(c, err, "EncSetFrameRate", s->enc, "60 60");
	chk(c, err, "SetRate", s->enc, "%u", s->bitrate);
	chk(c, err, "SetSrcFormatAndAnnexes", s->enc,
	    "%d 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 %u %u", coding_res(w, h), w, h);
	chk(c, err, "SetPicAspectRatio", s->enc, "9 16");
	if (s->profile != 100)
		chk(c, err, "SetMaxPacketSize", s->enc, "1200");
	chk(c, err, "SetConcealmentMode", s->enc, "0");
	chk(c, err, "SetPacketizationMode", s->enc, "1");
	if (proxy_bufs)
		chk(c, err, "SetProxyBufLimit", s->enc, "%u", proxy_bufs);
	chk(c, err, "SetInputFormat", s->enc, "%s", fnv);
	chk(c, err, "SetOutputFormat", s->enc, "%s", fbs);
	chk(c, err, "AddOutput", s->enc, "%x 0", s->cookie);

	chk(c, err, "SetWorkTask", s->img2, "enc1 6 32768 1 1 %d 0", 2 * o);
	chk(c, err, "SetMinResParameters", s->img2, "0 %u %u", w, h);
	chk(c, err, "SetIMParameters", s->img2, "0");
	if (w == c->src_w && h == c->src_h)
		chk(c, err, "SetPassThroughMode", s->img2, "1");	/* else the DSP scales */
	chk(c, err, "SetOutputFormat", s->img2, "%s", fnv);
	chk(c, err, "AddOutput", s->img2, "%x %u", s->enc, c->proc);

	chk(c, err, "ChangeState", s->enc, "1");
	chk(c, err, "SetEnable", s->enc, "1");
	chk(c, err, "ChangeState", s->img2, "1");
	chk(c, err, "SetEnable", s->img2, "1");
	if (s->vch2) {
		chk(c, err, "AddOutput", s->vch2, "%x %u", s->img2, c->proc);
		chk(c, err, "SetWorkTask", s->vch2, "enc1 6 32768 1 1 %d 0", o);
		chk(c, err, "SetFrameRate", s->vch2, "%u", s->fps);
		chk(c, err, "ChangeState", s->vch2, "1");
		/* as the factory: the encoder disabled while it is hooked */
		chk(c, err, "SetEnable", s->enc, "0");
		chk(c, err, "SetEnable", s->img2, "0");
		chk(c, err, "AddOutput", c->vch, "%x %u", s->vch2, c->proc);
		chk(c, err, "SetEnable", s->vch2, "1");
		chk(c, err, "SetEnable", s->img2, "1");
		chk(c, err, "SetEnable", s->enc, "1");
	} else {
		chk(c, err, "AddOutput", c->vch, "%x %u", s->img2, c->proc);
	}
	if (!*err) {
		s->created = true;
		s->hooked_vch2 = s->vch2 != 0;
	}
	/* the buffers of the DaVinci for ProxyReturnBuf, asked for by an encoder */
	if (!*err && !c->ndbuf)
		chain_dbufs(c, s->enc);
	return *err;
}

/* Buffers of the DaVinci for ProxyReturnBuf (ProxyAllocMem of priority 1) */
static void chain_dbufs(struct enc_chip *c, u32 h)
{
	char out[32];
	unsigned long v;
	unsigned int n;

	c->rpc_prio = 1;
	for (n = 0; n < NDBUF; n++) {
		if (chip_rpc(c, "ProxyAllocMem", h, out, sizeof(out), "256 1") ||
		    kstrtoul(out, 16, &v) || !v || v > 0xffff0000u)
			break;
		c->dbuf[n] = v;
	}
	c->rpc_prio = 0;
	spin_lock(&c->lock);
	c->ndbuf = n;
	c->dbuf_owner = h;
	spin_unlock(&c->lock);
	pr_info(DRV_NAME ": DM6467 #%d: %u buffers of the DaVinci for ProxyReturnBuf\n", c->idx, n);
}

/* Open the VPIF: the last step.  A failed vidin_open must not be touched again. */
static int chain_open(struct enc_chip *c, int *err, size_t *logpos)
{
	chk(c, err, "SetEnable", c->vin, "1");
	*logpos = dm6467_rproc_log_pos(c->dm);
	chk(c, err, "ChangeState", c->vin, "1");
	return *err;
}

static int chain_check_open(struct enc_chip *c, int *err, size_t logpos)
{
	if (*err)
		return *err;
	if (dm6467_rproc_log_find(c->dm, logpos, "vidin_open failed") ||
	    dm6467_rproc_log_find(c->dm, logpos, "Error Opening Input")) {
		pr_err(DRV_NAME ": DM6467 #%d: the VPIF did not open\n", c->idx);
		c->broken = true;
		return *err = -EIO;
	}
	if (!*err) {
		c->built = true;
		c->capturing = true;
		c->mods_built = dm6467_rproc_mods(c->dm);
	}
	return *err;
}

static void slot_defaults(struct enc_slot *s, unsigned int w, unsigned int h, unsigned int fps,
			  unsigned int profile, unsigned int bitrate)
{
	s->w = w;
	s->h = h;
	s->fps = fps;
	s->profile = profile;
	s->bitrate = bitrate;
}

/* the second encoder of a chip built for a full-size stream */
static void small_default(unsigned int sw, unsigned int sh, unsigned int *w, unsigned int *h)
{
	unsigned int i;

	if (sscanf(small_size, "%ux%u", w, h) == 2 && *w < sw && *h < sh &&
	    coding_res(*w, *h) != 37)
		return;
	for (i = 0; i < ARRAY_SIZE(enc_sizes); i++)
		if (enc_sizes[i].w < sw && enc_sizes[i].h < sh && enc_sizes[i].w <= 640) {
			*w = enc_sizes[i].w;
			*h = enc_sizes[i].h;
			return;
		}
	*w = 640;
	*h = 368;
}

static void branch_pause(struct enc_chip *c, int k);
static int slot_reconfig(struct enc_chip *c, int k, int mode, int section, unsigned int w,
			 unsigned int h, unsigned int fps, unsigned int profile, unsigned int bitrate);
static int branch_teardown(struct enc_chip *c, int k);
static void chip_pause(struct enc_chip *c);

/* A chain for a chip alone: the capture and two encoders */
static int chip_build_single(struct enc_chip *c, unsigned int sw, unsigned int sh,
			     unsigned int hz, int k, unsigned int w, unsigned int h,
			     unsigned int fps, unsigned int profile, unsigned int bitrate)
{
	unsigned int w2, h2;
	size_t logpos;
	int err = 0;

	if (rebranch && c->mode == MODE_SPLIT && c->built && !c->broken && c->src_w == sw &&
	    c->src_h == sh && c->src_hz == hz) {
		/* leaving the split with the same source: only the encoders go */
		struct enc_chip *o = &enc_chips[c == &enc_chips[0]];
		unsigned int i;

		if (o->users)
			return -EBUSY;
		for (i = 0; i < ENC_NCHIPS && !err; i++) {
			struct enc_chip *x = &enc_chips[i];

			if (x->mode != MODE_SPLIT || !x->built)
				continue;
			/*
			 * the split encoder reused as the full-size one of a chip alone;
			 * made for the split, it has no VideoChannel[100]: the decimation
			 * then in VideoChannel[7]
			 */
			chk(x, &err, "SetFrameRate", x->vch, "%u",
			    x->slot[0].vch2 ? hz : min(hz, 30u));
			if (!err)
				x->mode = MODE_SINGLE;
			if (!err)
				err = slot_reconfig(x, 0, MODE_SINGLE, 0, sw, sh, min(hz, 30u),
						    x == c && k == 0 ? profile : 100,
						    x == c && k == 0 ? bitrate : 4000000);
		}
		if (!err && k == 1) {
			if (c->slot[1].created)
				err = slot_reconfig(c, 1, MODE_SINGLE, 0, w, h, fps, profile, bitrate);
			else {
				slot_defaults(&c->slot[1], w, h, fps, profile, bitrate);
				chain_encoder(c, &err, 1);
			}
		}
		if (!err) {
			if (!err) {
				pr_info(DRV_NAME ": DM6467 #%d: from the split to a chip alone, no reset\n",
					c->idx);
				return 0;
			}
		}
		c->broken = true;	/* then the reset (with the rule) */
		err = 0;
	}
	if (teardown && c->mode == MODE_SPLIT) {
		/* leaving the split: the other half too */
		struct enc_chip *o = &enc_chips[c == &enc_chips[0]];

		if (o->mode == MODE_SPLIT && !o->users && chip_dirty(o) && !o->torn)
			o->broken = true;	/* its reset comes with ours (enc_reset) */
	}
	if (chip_dirty(c)) {
		err = enc_reset(c);
		if (err)
			return err;
	}
	chip_forget(c);
	err = chip_wait_ipc(c, 90);
	if (err)
		return err;
	err = enc_pool_up(c, 1);
	if (err)
		return err;
	c->mode = MODE_SINGLE;
	c->src_w = sw;
	c->src_h = sh;
	c->src_hz = hz;
	if (k == 0) {
		slot_defaults(&c->slot[0], sw, sh, fps, profile, bitrate);
		small_default(sw, sh, &w2, &h2);
		slot_defaults(&c->slot[1], w2, h2, min(hz, 30u), 100, 600000);
	} else {
		slot_defaults(&c->slot[0], sw, sh, min(hz, 30u), 100, 4000000);
		slot_defaults(&c->slot[1], w, h, fps, profile, bitrate);
	}
	pr_info(DRV_NAME ": DM6467 #%d: chain for %ux%u@%u: %ux%u + %ux%u\n", c->idx, sw, sh, hz,
		c->slot[0].w, c->slot[0].h, c->slot[1].w, c->slot[1].h);
	c->slot[0].paused = c->slot[1].paused = false;
	chain_capture(c, &err, hz, vin_bufs);
	chain_encoder(c, &err, 0);
	if (second == 1 && k == 1)
		chain_encoder(c, &err, 1);
	chain_open(c, &err, &logpos);
	if (!err)
		msleep(1000);
	chain_check_open(c, &err, logpos);
	/*
	 * The second encoder once the first one has started: built together,
	 * the first one took the rows of the second (TXNVE_SetResolution
	 * 1280x720 ... NumMbRows: 23, the 368 lines of the small one) and
	 * coded only the top half of the picture, the rest smeared (measured
	 * 2026-11-10).  Hooked on the live capture as the factory adds an
	 * encoder when a call starts.
	 */
	if (!err && second == 2 && k == 1) {
		msleep(1500);
		chain_encoder(c, &err, 1);
	}
	if (err)
		c->broken = true;
	else if (k == 1)
		branch_pause(c, 0);
	return err;
}

/* The split encoder in the pair: both chips built, opened as together as possible */
static int pair_build(unsigned int sw, unsigned int sh, unsigned int hz, unsigned int profile,
		      unsigned int bitrate)
{
	size_t logpos[ENC_NCHIPS];
	int err = 0, ret;
	unsigned int k;

	/*
	 * Both chips alone with a capture of this source: only the encoders
	 * change (rebranch), the captures stay.  VideoChannel[7] without
	 * decimation (60), the section of each chip as the factory.
	 */
	for (k = 0; rebranch && k < ENC_NCHIPS; k++) {
		struct enc_chip *c = &enc_chips[k];

		if (c->mode != MODE_SINGLE || !c->built || c->broken || c->users ||
		    c->src_w != sw || c->src_h != sh || c->src_hz != hz)
			break;
	}
	if (rebranch && k == ENC_NCHIPS) {
		for (k = 0; k < ENC_NCHIPS && !err; k++) {
			struct enc_chip *c = &enc_chips[k];

			chip_pause(c);
			/* the second encoder off the capture (kept, not freed: §12) */
			if (c->slot[1].created) {
				struct enc_slot *s1 = &c->slot[1];

				chk(c, &err, "DeleteOutput", c->vch, "%x %u",
				    s1->hooked_vch2 ? s1->vch2 : s1->img2, c->proc);
				chk(c, &err, "SetEnable", s1->enc, "0");
				s1->hooked_vch2 = false;
				s1->detached = true;
			}
			chk(c, &err, "SetFrameRate", c->vch, "60");
			if (err)
				break;
			c->mode = MODE_SPLIT;
			c->section = k + 1;
			c->wait_idr = false;
			c->idr_count = 0;
			/*
			 * Into the split, a new encoder: one reused (closed and opened
			 * with the section changed) gave no picture (§13), one made anew
			 * after freeing the old one did (§12).
			 */
			if (!err)
				err = branch_teardown(c, 0);
			slot_defaults(&c->slot[0], sw, sh, hz, profile, bitrate / 2);
			chain_encoder(c, &err, 0);
		}
		if (!err) {
			enc_pair.log2_mfn = 0;
			pr_info(DRV_NAME ": the pair from two chips alone, no reset\n");
			return 0;
		}
		for (k = 0; k < ENC_NCHIPS; k++)
			enc_chips[k].broken = true;	/* then the reset (with the rule) */
		err = 0;
	}

	/* a chip of a pair is never reset alone (§8.35: risk 7): both quiet first */
	for (k = 0; k < ENC_NCHIPS; k++)
		chip_quiesce(&enc_chips[k]);
	for (k = 0; k < ENC_NCHIPS; k++) {
		struct enc_chip *c = &enc_chips[k];

		if (chip_dirty(c)) {
			ret = chip_reboot(c);
			if (ret)
				return ret;
		}
	}
	for (k = 0; k < ENC_NCHIPS; k++) {
		struct enc_chip *c = &enc_chips[k];

		chip_forget(c);
		ret = chip_wait_ipc(c, 90);
		if (ret)
			return ret;
		ret = enc_pool_up(c, 1);
		if (ret)
			return ret;
		c->mode = MODE_SPLIT;
		c->section = k + 1;	/* the section 1 only on proc 6, the 2 on proc 7 */
		c->src_w = sw;
		c->src_h = sh;
		c->src_hz = hz;
		slot_defaults(&c->slot[0], sw, sh, hz, profile, bitrate / 2);
		c->wait_idr = false;
		c->idr_count = 0;
		pr_info(DRV_NAME ": DM6467 #%d: split chain (section %d of 2) for %ux%u@%u\n",
			c->idx, c->section, sw, sh, hz);
		err = 0;
		chain_capture(c, &err, 60, 4);
		chain_encoder(c, &err, 0);
		if (err) {
			c->broken = true;
			return err;
		}
	}
	enc_pair.log2_mfn = 0;
	err = 0;
	for (k = 0; k < ENC_NCHIPS; k++) {
		ret = 0;
		chain_open(&enc_chips[k], &ret, &logpos[k]);
		err = err ?: ret;
	}
	msleep(1000);
	for (k = 0; k < ENC_NCHIPS; k++) {
		ret = err;
		chain_check_open(&enc_chips[k], &ret, logpos[k]);
		if (ret)
			enc_chips[k].broken = true;
		err = err ?: ret;
	}
	return err;
}

/* the capture and the encoders of a chip stopped / going again */
static void chip_pause(struct enc_chip *c)
{
	unsigned int k;
	int err = 0;

	if (!c->built || !c->capturing || c->broken)
		return;
	for (k = 0; k < ENC_NSLOTS; k++)
		if (c->slot[k].created && (resume_fix & 1))
			chk(c, &err, "SetRate", c->slot[k].enc, "64000");
	err = 0;
	chk(c, &err, "SetEnable", c->vin, "0");
	for (k = 0; k < ENC_NSLOTS && !idle_keep_enc; k++)
		if (c->slot[k].created)
			chk(c, &err, "SetEnable", c->slot[k].enc, "0");
	c->capturing = false;
	/* nothing streams: the rings at the slow pace */
	dm6467_rproc_set_fast(c->dm, false);
	pr_info(DRV_NAME ": DM6467 #%d: idle (capture and encoders stopped)\n", c->idx);
}

static int chip_resume(struct enc_chip *c)
{
	unsigned int k;
	int err = 0;

	if (c->capturing)
		return 0;
	for (k = 0; k < ENC_NSLOTS && !idle_keep_enc; k++)
		if (c->slot[k].created)
			chk(c, &err, "SetEnable", c->slot[k].enc, "1");
	for (k = 0; k < ENC_NSLOTS; k++) {
		struct enc_slot *s = &c->slot[k];

		if (!s->created)
			continue;
		if (resume_fix & 4)
			chk(c, &err, "EncSetFrameRate", s->enc, "60 60");
		if (resume_fix & 2)
			chk(c, &err, "SetRate", s->enc, "%u", s->bitrate);
	}
	chk(c, &err, "SetEnable", c->vin, "1");
	if (!err)
		c->capturing = true;
	return err;
}

/* ------------------------------------------------------------------ */
/* the units                                                           */

static void source_of(unsigned int input, unsigned int *w, unsigned int *h, unsigned int *hz)
{
	if (hdx_knute_get_input_size(input, w, h) || !((*w == 1280 && *h == 720) ||
							(*w == 1920 && *h == 1080))) {
		*w = 1280;
		*h = 720;
	}
	*hz = source_hz == 60 ? 60 : 30;
}

/* the most frames/s a chip alone gives at the size of the source */
static unsigned int single_max_fps(unsigned int sh)
{
	return sh >= 1080 ? 15 : 30;
}

static bool size_ok(unsigned int sw, unsigned int sh, unsigned int w, unsigned int h)
{
	return (w == sw && h == sh) ||
	       (w < sw && h < sh && coding_res(w, h) != 37);
}

static unsigned int node_fps(struct enc_node *n)
{
	if (!n->tpf.numerator)
		return 30;
	return max(1u, DIV_ROUND_CLOSEST(n->tpf.denominator, n->tpf.numerator));
}

static void node_attach(struct enc_node *n, struct enc_chip *c, int k)
{
	n->mode = MODE_SINGLE;
	n->chip = c;
	n->slot = k;
	n->need_idr = true;
	n->since_idr = 0;
	n->t_keyreq = jiffies;
	spin_lock(&c->lock);
	c->slot[k].owner = n;
	spin_unlock(&c->lock);
	c->users++;
}

/* A stream on a chip alone: rate and cadence of its branch, and an IDR */
/*
 * An encoder branch without a stream is disabled: the two encoders of a
 * chip take turns in one task, and a 720p one with a 640x368 one running
 * makes ~24 + 24 pictures/s instead of 30 (measured 2026-11-10).
 */
static void branch_pause(struct enc_chip *c, int k)
{
	struct enc_slot *s = &c->slot[k];
	int err = 0;

	if (!s->created || s->paused || c->mode != MODE_SINGLE || c->broken || !pause_mode)
		return;
	if (resume_fix & 1)
		chk(c, &err, "SetRate", s->enc, "64000");
	err = 0;
	if (s->hooked_vch2)
		chk(c, &err, "SetEnable", s->vch2, "0");
	if (pause_mode > 1 || !s->hooked_vch2) {
		chk(c, &err, "SetEnable", s->img2, "0");
		chk(c, &err, "SetEnable", s->enc, "0");
	}
	s->paused = !err;
}

static int branch_resume(struct enc_chip *c, int k)
{
	struct enc_slot *s = &c->slot[k];
	int err = 0;

	if (!s->paused)
		return 0;
	if (pause_mode > 1 || !s->hooked_vch2) {
		chk(c, &err, "SetEnable", s->enc, "1");
		chk(c, &err, "SetEnable", s->img2, "1");
	}
	if (s->hooked_vch2)
		chk(c, &err, "SetEnable", s->vch2, "1");
	chk(c, &err, "SetRate", s->enc, "%u", s->bitrate);
	if (!err)
		s->paused = false;
	return err;
}


/*
 * Only an encoder branch taken apart: the capture keeps running (taking the
 * capture apart and building it again hangs armavc, §10).  The branch is
 * unhooked from VideoChannel[7] first, so that no picture flows into it.
 * Used only to enter the split: a reused encoder does not split (§13).
 */
static int branch_teardown(struct enc_chip *c, int k)
{
	struct enc_slot *s = &c->slot[k];
	int err = 0;

	if (!s->created)
		return 0;
	if (s->owner)
		return -EBUSY;
	c->building = true;
	pr_info(DRV_NAME ": DM6467 #%d: encoder %d (%ux%u) taken apart\n", c->idx,
		k ? 206 : 106, s->w, s->h);
	if (!s->detached)
		chk(c, &err, "DeleteOutput", c->vch, "%x %u",
		    s->hooked_vch2 ? s->vch2 : s->img2, c->proc);
	if (s->vch2)
		chk(c, &err, "SetEnable", s->vch2, "0");
	chk(c, &err, "SetEnable", s->img2, "0");
	chk(c, &err, "SetEnable", s->enc, "0");
	msleep(200);	/* the pictures in the branch */
	if (s->vch2)
		chk(c, &err, "ChangeState", s->vch2, "3");
	chk(c, &err, "ChangeState", s->img2, "3");
	chk(c, &err, "ChangeState", s->enc, "3");
	if (s->enc == c->dbuf_owner) {
		/* its buffers for ProxyReturnBuf go with it; the other encoder asks again */
		unsigned int i, n = c->ndbuf;

		spin_lock(&c->lock);
		c->ndbuf = 0;
		spin_unlock(&c->lock);
		for (i = 0; i < n; i++)
			chk(c, &err, "ProxyFreeMem", s->enc, "%x", c->dbuf[i]);
		c->dbuf_owner = 0;
	}
	mod_free(c, &err, s->enc);
	mod_free(c, &err, s->img2);
	if (s->vch2)
		mod_free(c, &err, s->vch2);
	if (!err && c->slot[!k].created && !c->ndbuf)
		chain_dbufs(c, c->slot[!k].enc);
	s->created = false;
	s->paused = false;
	s->hooked_vch2 = false;
	s->detached = false;
	s->vch2 = s->img2 = s->enc = 0;
	s->au_len = 0;
	s->au_bad = false;
	if (err) {
		pr_err(DRV_NAME ": DM6467 #%d: the branch did not come apart (%d)\n", c->idx, err);
		c->broken = true;
	}
	return err;
}

/*
 * An encoder branch reused with other parameters, without freeing anything
 * (creating a module after freeing another leaves armavc without answer,
 * §12): unhooked, closed (ChangeState 3, until Closed), set again and
 * opened.  The codec reads its size and its section when it opens
 * (H26xEncSetSrcFormatAndAnnexes and VideoCodecSetSectionMode only mark
 * bParamChanged; the split setup runs at the start of the codec, A:56650).
 * mode: MODE_SINGLE (behind VideoChannel[x00], with decimation) or
 * MODE_SPLIT (section of 2, straight from VideoChannel[7]).
 */
static int slot_reconfig(struct enc_chip *c, int k, int mode, int section, unsigned int w,
			 unsigned int h, unsigned int fps, unsigned int profile, unsigned int bitrate)
{
	struct enc_slot *s = &c->slot[k];
	bool via_vch2 = mode == MODE_SINGLE && s->vch2;
	char fnv[128], fbs[128];
	int err = 0;

	if (!s->created)
		return -ENOENT;
	if (s->owner)
		return -EBUSY;
	c->building = true;
	pr_info(DRV_NAME ": DM6467 #%d: encoder %d %ux%u -> %ux%u%s, reused\n", c->idx,
		k ? 206 : 106, s->w, s->h, w, h, mode == MODE_SPLIT ? " (split)" : "");
	/* off the capture, then closed */
	if (s->detached)
		;
	else if (s->hooked_vch2)
		chk(c, &err, "DeleteOutput", c->vch, "%x %u", s->vch2, c->proc);
	else
		chk(c, &err, "DeleteOutput", c->vch, "%x %u", s->img2, c->proc);
	if (s->vch2)
		chk(c, &err, "SetEnable", s->vch2, "0");
	chk(c, &err, "SetEnable", s->img2, "0");
	chk(c, &err, "SetEnable", s->enc, "0");
	msleep(200);
	chk(c, &err, "ChangeState", s->enc, "3");
	chk(c, &err, "ChangeState", s->img2, "3");
	mod_wait_closed(c, &err, s->enc);
	mod_wait_closed(c, &err, s->img2);

	vfmt(fnv, sizeof(fnv), 0, w, h, w, w / 2, kYUV420NV12);
	vfmt(fbs, sizeof(fbs), 1, w, h, w, w, kBitstream);
	chk(c, &err, "SetCurrentSection", s->enc, "%d %d", mode == MODE_SPLIT ? section : 1,
	    mode == MODE_SPLIT ? 2 : 1);
	chk(c, &err, "SetSectionMode", s->enc, "%d",
	    mode != MODE_SPLIT ? 1 : section == 1 ? 2 : 3);
	chk(c, &err, "SetProfileIdc", s->enc, "%u", profile);
	chk(c, &err, "SetRate", s->enc, "%u", bitrate);
	chk(c, &err, "SetSrcFormatAndAnnexes", s->enc,
	    "%d 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 0 %u %u", coding_res(w, h), w, h);
	chk(c, &err, "SetInputFormat", s->enc, "%s", fnv);
	chk(c, &err, "SetOutputFormat", s->enc, "%s", fbs);
	chk(c, &err, "SetMinResParameters", s->img2, "0 %u %u", w, h);
	chk(c, &err, "SetPassThroughMode", s->img2, "%d", w == c->src_w && h == c->src_h);
	chk(c, &err, "SetOutputFormat", s->img2, "%s", fnv);
	chk(c, &err, "ChangeState", s->enc, "1");
	chk(c, &err, "SetEnable", s->enc, "1");
	chk(c, &err, "ChangeState", s->img2, "1");
	chk(c, &err, "SetEnable", s->img2, "1");
	/* back on the capture */
	if (via_vch2) {
		chk(c, &err, "SetFrameRate", s->vch2, "%u", fps);
		chk(c, &err, "SetEnable", s->vch2, "1");
		chk(c, &err, "AddOutput", c->vch, "%x %u", s->vch2, c->proc);
	} else {
		chk(c, &err, "AddOutput", c->vch, "%x %u", s->img2, c->proc);
	}
	if (err) {
		pr_err(DRV_NAME ": DM6467 #%d: the encoder could not be reused (%d)\n", c->idx, err);
		c->broken = true;
		return err;
	}
	s->hooked_vch2 = via_vch2;
	s->detached = false;
	slot_defaults(s, w, h, fps, profile, bitrate);
	s->paused = false;
	s->au_len = 0;
	s->au_bad = false;
	return 0;
}

/* the second encoder of a chip that runs, at the size asked for */
static int slot_create_live(struct enc_chip *c, int k, unsigned int w, unsigned int h,
			    unsigned int fps, unsigned int profile, unsigned int bitrate)
{
	int err = 0;

	slot_defaults(&c->slot[k], w, h, fps, profile, bitrate);
	c->slot[k].paused = false;
	pr_info(DRV_NAME ": DM6467 #%d: encoder %d at %ux%u on the running chain\n", c->idx,
		k ? 206 : 106, w, h);
	chain_encoder(c, &err, k);
	if (err)
		c->broken = true;
	return err;
}

static int slot_start(struct enc_node *n, struct enc_chip *c, int k, unsigned int fps)
{
	struct enc_slot *s = &c->slot[k];
	bool resumed = !c->capturing || s->paused;
	int err = 0;

	chk(c, &err, "SetRate", s->enc, "%d", n->bitrate);
	if (s->vch2)
		chk(c, &err, "SetFrameRate", s->vch2, "%u", fps);
	if (err)
		return err;
	s->bitrate = n->bitrate;
	s->fps = fps;
	err = chip_resume(c);
	if (!err)
		err = branch_resume(c, k);
	if (err)
		return err;
	c->building = false;
	n->skip = resumed ? resume_skip : 0;	/* the IDR comes after the burst */
	n->skipped = n->calm = 0;
	n->fps = fps;
	node_attach(n, c, k);
	if (!n->skip)
		fast_update(c, s, 2);
	return 0;
}

/*
 * A stream on a chain that is already built for the source: its encoder,
 * or the second one added on the fly.  -ENOENT: none fits.
 */
static int take_running(struct enc_node *n, int slot, unsigned int sw, unsigned int sh,
			unsigned int hz, unsigned int w, unsigned int h, unsigned int fps,
			unsigned int prof, bool idle_only, struct enc_chip **pc)
{
	struct enc_chip *c;
	unsigned int k;
	int ret;

	for (k = 0; k < ENC_NCHIPS; k++) {
		struct enc_slot *s;

		c = &enc_chips[k];
		s = &c->slot[slot];
		if (!c->attached || c->mode != MODE_SINGLE || !c->built || c->broken ||
		    (idle_only && c->users) ||
		    c->src_w != sw || c->src_h != sh || c->src_hz != hz || !s->created ||
		    s->owner || s->w != w || s->h != h || s->profile != prof)
			continue;
		*pc = c;
		return slot_start(n, c, slot, fps);
	}
	/*
	 * An encoder added on the fly (the second one, or the first after the
	 * split was left), or one of another size or profile taken apart and
	 * made again (rebranch): the capture stays.
	 */
	for (k = 0; k < ENC_NCHIPS; k++) {
		struct enc_slot *s;

		c = &enc_chips[k];
		s = &c->slot[slot];
		if (!c->attached || c->mode != MODE_SINGLE || !c->built || c->broken ||
		    (idle_only && c->users) ||
		    c->src_w != sw || c->src_h != sh || c->src_hz != hz || s->owner)
			continue;
		if (slot == 1 && !second)
			continue;
		if (s->created && !rebranch)
			continue;
		*pc = c;
		if (s->created)		/* reused: no module freed (§12) */
			ret = slot_reconfig(c, slot, MODE_SINGLE, 0, w, h, fps, prof, n->bitrate);
		else
			ret = slot_create_live(c, slot, w, h, fps, prof, n->bitrate);
		return ret ?: slot_start(n, c, slot, fps);
	}
	return -ENOENT;
}

static int enc_take_unit(struct enc_node *n)
{
	unsigned int sw, sh, hz, w = n->pix.width, h = n->pix.height, fps = node_fps(n);
	unsigned int prof = n->profile_idc, k;
	struct enc_chip *c;
	bool big, pair;
	int ret, slot;

	source_of(n->input, &sw, &sh, &hz);
	if (!size_ok(sw, sh, w, h)) {
		dev_info(&n->vdev.dev, "%ux%u does not fit the source (%ux%u)\n", w, h, sw, sh);
		return -EINVAL;
	}
	if (enc_cur_input >= 0 && enc_cur_input != n->input) {
		for (k = 0; k < ENC_NCHIPS; k++)
			if (enc_chips[k].users)
				break;
		if (k < ENC_NCHIPS) {
			dev_info(&n->vdev.dev, "the HDAM carries camera %d: busy\n",
				 enc_cur_input + 1);
			return -EBUSY;
		}
	}
	big = w == sw && h == sh;
	fps = min(fps, big ? hz : min(hz, 30u));
	pair = big && fps > single_max_fps(sh);

	if (enc_cur_input != n->input) {
		ret = hdx_knute_route(KNUTE_OUT_HDAM, n->input);
		if (ret)
			dev_warn(&n->vdev.dev, "Knute: hdam <- %u failed (%d)\n", n->input, ret);
		enc_cur_input = n->input;
	}

	if (pair) {
		struct enc_chip *c0 = &enc_chips[0], *c1 = &enc_chips[1];

		if (!c0->attached || !c1->attached || c0->users || c1->users)
			return -EBUSY;
		if (!(c0->mode == MODE_SPLIT && c1->mode == MODE_SPLIT && c0->built && c1->built &&
		      !c0->broken && !c1->broken && c0->src_w == sw && c0->src_h == sh &&
		      c0->src_hz == hz && c0->slot[0].profile == prof)) {
			ret = pair_build(sw, sh, hz, prof, n->bitrate);
			if (ret)
				return ret;
		}
		for (k = 0; k < ENC_NCHIPS; k++) {
			int err = 0;

			chk(&enc_chips[k], &err, "SetRate", enc_chips[k].slot[0].enc, "%d",
			    n->bitrate / 2);
			if (err)
				return err;
		}
		n->skip = 0;
		n->skipped = n->calm = 0;
		n->fps = fps;
		for (k = 0; k < ENC_NCHIPS; k++) {
			if (!enc_chips[k].capturing)
				n->skip = resume_skip;
			ret = chip_resume(&enc_chips[k]);
			if (ret)
				return ret;
		}
		n->mode = MODE_SPLIT;
		n->chip = NULL;
		n->slot = 0;
		n->need_idr = true;
		n->since_idr = 0;
		n->t_keyreq = jiffies;
		spin_lock(&enc_pair.lock);
		enc_pair.owner = n;
		enc_pair.unmatched = 0;
		spin_unlock(&enc_pair.lock);
		c0->users++;
		c1->users++;
		c0->building = c1->building = false;
		if (!n->skip)
			pair_fast_update(0);
		dev_info(&n->vdev.dev, "streaming H.264 %ux%u@%u on the pair #0+#1 (split)\n",
			 w, h, fps);
		return 0;
	}

	slot = big ? 0 : 1;
	/*
	 * First a chip nobody streams from: two encoders of one chip take turns
	 * (720p + 640x368 ~24 + 24 pictures/s, each alone 30).  Then a new chain
	 * on an idle chip, and only then the second encoder of a busy one.
	 */
	ret = take_running(n, slot, sw, sh, hz, w, h, fps, prof, true, &c);
	if (ret != -ENOENT) {
		if (ret)
			return ret;
		goto started;
	}
	/* a chip nobody uses, a new chain: the unbuilt ones first */
	c = NULL;
	for (k = 0; k < ENC_NCHIPS; k++)
		if (enc_chips[k].attached && !enc_chips[k].users && !enc_chips[k].built) {
			c = &enc_chips[k];
			break;
		}
	for (k = 0; !c && k < ENC_NCHIPS; k++)
		if (enc_chips[k].attached && !enc_chips[k].users &&
		    !(enc_chips[k].mode == MODE_SPLIT && enc_chips[!k].users))
			c = &enc_chips[k];
	if (!c) {
		ret = take_running(n, slot, sw, sh, hz, w, h, fps, prof, false, &c);
		if (ret == -ENOENT)
			return -EBUSY;
		if (ret)
			return ret;
		goto started;
	}
	/* leaving the split: enc_reset() takes the other chip down too (§8.35 risk 7) */
	ret = chip_build_single(c, sw, sh, hz, slot, w, h, fps, prof, n->bitrate);
	if (ret)
		return ret;
	ret = slot_start(n, c, slot, fps);
	if (ret)
		return ret;
started:
	dev_info(&n->vdev.dev, "streaming H.264 %ux%u@%u on the DM6467 #%d, encoder %d\n",
		 w, h, fps, c->idx, slot ? 206 : 106);
	return 0;
}

static void enc_give_unit(struct enc_node *n)
{
	unsigned int k;

	if (n->mode == MODE_SPLIT) {
		spin_lock(&enc_pair.lock);
		enc_pair.owner = NULL;
		{
			struct enc_section drop[2 * PAIR_Q];
			unsigned int nd = 0, i;

			pair_flush(&enc_pair, drop, &nd);
			spin_unlock(&enc_pair.lock);
			for (i = 0; i < nd; i++)
				kvfree(drop[i].data);
		}
		for (k = 0; k < ENC_NCHIPS; k++) {
			enc_chips[k].users--;
			if (idle_stop)
				chip_pause(&enc_chips[k]);
		}
	} else if (n->mode == MODE_SINGLE && n->chip) {
		struct enc_chip *c = n->chip;

		spin_lock(&c->lock);
		c->slot[n->slot].owner = NULL;
		spin_unlock(&c->lock);
		c->users--;
		if (!c->users && idle_stop)
			chip_pause(c);
		else
			branch_pause(c, n->slot);
	}
	n->mode = MODE_NONE;
	n->chip = NULL;
}

/* a bit rate changed while streaming */
static void enc_rate_work(struct work_struct *w)
{
	struct enc_node *n = container_of(w, struct enc_node, rate_work);
	unsigned int k;
	int err = 0;

	mutex_lock(&enc_lock);
	if (n->mode == MODE_SINGLE && n->chip) {
		struct enc_slot *s = &n->chip->slot[n->slot];

		if (!chk(n->chip, &err, "SetRate", s->enc, "%d", n->bitrate))
			s->bitrate = n->bitrate;
	} else if (n->mode == MODE_SPLIT) {
		for (k = 0; k < ENC_NCHIPS; k++) {
			err = 0;
			chk(&enc_chips[k], &err, "SetRate", enc_chips[k].slot[0].enc, "%d",
			    n->bitrate / 2);
		}
	}
	mutex_unlock(&enc_lock);
}

/* ------------------------------------------------------------------ */
/* the format                                                          */

static void enc_fill_pix(struct enc_node *n, struct v4l2_pix_format *p)
{
	unsigned int sw, sh, hz, i, best = 0, bd = UINT_MAX;

	source_of(n->input, &sw, &sh, &hz);
	p->pixelformat = V4L2_PIX_FMT_H264;
	if (!size_ok(sw, sh, p->width, p->height)) {
		/* the nearest size the source allows */
		for (i = 0; i < ARRAY_SIZE(enc_sizes); i++) {
			unsigned int d;

			if (!size_ok(sw, sh, enc_sizes[i].w, enc_sizes[i].h))
				continue;
			d = abs((int)enc_sizes[i].w - (int)p->width) +
			    abs((int)enc_sizes[i].h - (int)p->height);
			if (d < bd) {
				bd = d;
				best = i;
			}
		}
		p->width = enc_sizes[best].w;
		p->height = enc_sizes[best].h;
	}
	p->field = V4L2_FIELD_NONE;
	p->bytesperline = 0;
	/* a compressed picture: the user may ask for more */
	p->sizeimage = clamp_t(u32, p->sizeimage,
			       max_t(u32, p->width * p->height * 3 / 4, SZ_256K), SZ_8M);
	p->colorspace = V4L2_COLORSPACE_REC709;
	p->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	p->quantization = V4L2_QUANTIZATION_DEFAULT;
	p->xfer_func = V4L2_XFER_FUNC_DEFAULT;
}

/* the frame rates of a size: the source's or a fraction of it */
static unsigned int enc_rates(struct enc_node *n, unsigned int w, unsigned int h,
			      unsigned int *r)
{
	static const unsigned int std[] = { 60, 30, 15, 10, 5 };
	unsigned int sw, sh, hz, i, cnt = 0, top;

	source_of(n->input, &sw, &sh, &hz);
	top = w == sw && h == sh ? hz : min(hz, 30u);
	for (i = 0; i < ARRAY_SIZE(std); i++)
		if (std[i] <= top)
			r[cnt++] = std[i];
	return cnt;
}

/* ------------------------------------------------------------------ */
/* vb2                                                                 */

static int enc_queue_setup(struct vb2_queue *q, unsigned int *nbufs, unsigned int *nplanes,
			   unsigned int sizes[], struct device *alloc_devs[])
{
	struct enc_node *n = vb2_get_drv_priv(q);

	if (*nplanes)
		return sizes[0] < n->pix.sizeimage ? -EINVAL : 0;
	*nplanes = 1;
	sizes[0] = n->pix.sizeimage;
	if (*nbufs < 4)
		*nbufs = 4;
	return 0;
}

static void enc_buf_queue(struct vb2_buffer *vb)
{
	struct enc_node *n = vb2_get_drv_priv(vb->vb2_queue);
	struct enc_buf *b = container_of(to_vb2_v4l2_buffer(vb), struct enc_buf, vb);

	spin_lock(&n->qlock);
	list_add_tail(&b->list, &n->queued);
	spin_unlock(&n->qlock);
}

static void enc_return_all(struct enc_node *n, enum vb2_buffer_state st)
{
	struct enc_buf *b, *t;
	LIST_HEAD(l);

	spin_lock(&n->qlock);
	list_splice_init(&n->queued, &l);
	spin_unlock(&n->qlock);
	list_for_each_entry_safe(b, t, &l, list) {
		list_del(&b->list);
		vb2_buffer_done(&b->vb.vb2_buf, st);
	}
}

static int enc_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct enc_node *n = vb2_get_drv_priv(q);
	int ret;

	n->sequence = 0;
	n->frames = n->bytes = n->drops = 0;
	n->sps_len = n->pps_len = 0;
	mutex_lock(&enc_lock);
	ret = enc_take_unit(n);
	mutex_unlock(&enc_lock);
	if (ret) {
		if (ret == -EBUSY)
			dev_info(&n->vdev.dev, "no free encoder for another stream\n");
		enc_return_all(n, VB2_BUF_STATE_QUEUED);
		return ret;
	}
	n->streaming = true;
	return 0;
}

static void enc_stop_streaming(struct vb2_queue *q)
{
	struct enc_node *n = vb2_get_drv_priv(q);

	mutex_lock(&enc_lock);
	enc_give_unit(n);
	mutex_unlock(&enc_lock);
	n->streaming = false;
	cancel_work_sync(&n->rate_work);
	enc_return_all(n, VB2_BUF_STATE_ERROR);
	dev_info(&n->vdev.dev, "stopped: %lu pictures, %lu KiB, %lu dropped\n",
		 n->frames, n->bytes / 1024, n->drops);
}

static const struct vb2_ops enc_vb2_ops = {
	.queue_setup = enc_queue_setup,
	.buf_queue = enc_buf_queue,
	.start_streaming = enc_start_streaming,
	.stop_streaming = enc_stop_streaming,
	.wait_prepare = vb2_ops_wait_prepare,
	.wait_finish = vb2_ops_wait_finish,
};

/* ------------------------------------------------------------------ */
/* the controls                                                        */

static int enc_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct enc_node *n = container_of(ctrl->handler, struct enc_node, ctrls);

	switch (ctrl->id) {
	case V4L2_CID_MPEG_VIDEO_BITRATE:
		WRITE_ONCE(n->bitrate, ctrl->val);
		if (READ_ONCE(n->streaming))
			schedule_work(&n->rate_work);
		break;
	case V4L2_CID_MPEG_VIDEO_GOP_SIZE:
		WRITE_ONCE(n->gop, ctrl->val);
		break;
	case V4L2_CID_MPEG_VIDEO_H264_I_PERIOD:
		WRITE_ONCE(n->iperiod, ctrl->val);
		break;
	case V4L2_CID_MPEG_VIDEO_H264_PROFILE:
		/* a new encoder (a new chain) if it differs from the running one */
		WRITE_ONCE(n->profile_idc,
			   ctrl->val == V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE ? 66 :
			   ctrl->val == V4L2_MPEG_VIDEO_H264_PROFILE_MAIN ? 77 : 100);
		break;
	case V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME:
		if (!READ_ONCE(n->streaming))
			break;
		if (n->mode == MODE_SPLIT)
			pair_fast_update(2);
		else if (n->chip)
			fast_update(n->chip, &n->chip->slot[n->slot], 2);
		break;
	case V4L2_CID_MPEG_VIDEO_H264_LEVEL:
	case V4L2_CID_MPEG_VIDEO_HEADER_MODE:
	case V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE:
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static const struct v4l2_ctrl_ops enc_ctrl_ops = {
	.s_ctrl = enc_s_ctrl,
};

/* ------------------------------------------------------------------ */
/* the ioctls                                                          */

static int enc_querycap(struct file *f, void *fh, struct v4l2_capability *cap)
{
	struct enc_node *n = video_drvdata(f);

	strscpy(cap->driver, DRV_NAME, sizeof(cap->driver));
	snprintf(cap->card, sizeof(cap->card), "HDX H.264 stream %d", n->vdev.num);
	strscpy(cap->bus_info, "platform:" DRV_NAME, sizeof(cap->bus_info));
	return 0;
}

static int enc_enum_fmt(struct file *f, void *fh, struct v4l2_fmtdesc *d)
{
	if (d->index)
		return -EINVAL;
	d->pixelformat = V4L2_PIX_FMT_H264;
	d->flags = V4L2_FMT_FLAG_COMPRESSED;
	return 0;
}

static int enc_g_fmt(struct file *f, void *fh, struct v4l2_format *fmt)
{
	fmt->fmt.pix = ((struct enc_node *)video_drvdata(f))->pix;
	return 0;
}

static int enc_try_fmt(struct file *f, void *fh, struct v4l2_format *fmt)
{
	enc_fill_pix(video_drvdata(f), &fmt->fmt.pix);
	return 0;
}

static int enc_s_fmt(struct file *f, void *fh, struct v4l2_format *fmt)
{
	struct enc_node *n = video_drvdata(f);

	if (vb2_is_busy(&n->queue))
		return -EBUSY;
	enc_fill_pix(n, &fmt->fmt.pix);
	n->pix = fmt->fmt.pix;
	return 0;
}

static int enc_enum_framesizes(struct file *f, void *fh, struct v4l2_frmsizeenum *fs)
{
	struct enc_node *n = video_drvdata(f);
	unsigned int sw, sh, hz, i, cnt = 0;

	if (fs->pixel_format != V4L2_PIX_FMT_H264)
		return -EINVAL;
	source_of(n->input, &sw, &sh, &hz);
	for (i = 0; i < ARRAY_SIZE(enc_sizes); i++) {
		if (!size_ok(sw, sh, enc_sizes[i].w, enc_sizes[i].h))
			continue;
		if (cnt++ == fs->index) {
			fs->type = V4L2_FRMSIZE_TYPE_DISCRETE;
			fs->discrete.width = enc_sizes[i].w;
			fs->discrete.height = enc_sizes[i].h;
			return 0;
		}
	}
	return -EINVAL;
}

static int enc_enum_frameintervals(struct file *f, void *fh, struct v4l2_frmivalenum *fi)
{
	struct enc_node *n = video_drvdata(f);
	unsigned int sw, sh, hz, r[5], cnt;

	if (fi->pixel_format != V4L2_PIX_FMT_H264)
		return -EINVAL;
	source_of(n->input, &sw, &sh, &hz);
	if (!size_ok(sw, sh, fi->width, fi->height))
		return -EINVAL;
	cnt = enc_rates(n, fi->width, fi->height, r);
	if (fi->index >= cnt)
		return -EINVAL;
	fi->type = V4L2_FRMIVAL_TYPE_DISCRETE;
	fi->discrete.numerator = 1;
	fi->discrete.denominator = r[fi->index];
	return 0;
}

static int enc_g_parm(struct file *f, void *fh, struct v4l2_streamparm *a)
{
	struct enc_node *n = video_drvdata(f);

	if (a->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	a->parm.capture.capability = V4L2_CAP_TIMEPERFRAME;
	a->parm.capture.timeperframe = n->tpf;
	a->parm.capture.readbuffers = 0;
	return 0;
}

static int enc_s_parm(struct file *f, void *fh, struct v4l2_streamparm *a)
{
	struct enc_node *n = video_drvdata(f);
	struct v4l2_fract *t = &a->parm.capture.timeperframe;
	unsigned int r[5], cnt, i, want, best = 0, bd = UINT_MAX;

	if (a->type != V4L2_BUF_TYPE_VIDEO_CAPTURE)
		return -EINVAL;
	if (vb2_is_streaming(&n->queue))
		return -EBUSY;
	want = t->numerator && t->denominator ?
	       DIV_ROUND_CLOSEST(t->denominator, t->numerator) : 30;
	cnt = enc_rates(n, n->pix.width, n->pix.height, r);
	for (i = 0; i < cnt; i++)
		if (abs((int)r[i] - (int)want) < bd) {
			bd = abs((int)r[i] - (int)want);
			best = r[i];
		}
	n->tpf.numerator = 1;
	n->tpf.denominator = best ?: 30;
	return enc_g_parm(f, fh, a);
}

static int enc_enum_input(struct file *f, void *fh, struct v4l2_input *in)
{
	if (in->index >= ENC_NUM_INPUTS)
		return -EINVAL;
	in->type = V4L2_INPUT_TYPE_CAMERA;
	snprintf(in->name, sizeof(in->name), "Camera %u", in->index + 1);
	return 0;
}

static int enc_g_input(struct file *f, void *fh, unsigned int *i)
{
	*i = ((struct enc_node *)video_drvdata(f))->input;
	return 0;
}

static int enc_s_input(struct file *f, void *fh, unsigned int i)
{
	struct enc_node *n = video_drvdata(f);

	if (i >= ENC_NUM_INPUTS)
		return -EINVAL;
	if (vb2_is_busy(&n->queue))
		return -EBUSY;
	n->input = i;
	enc_fill_pix(n, &n->pix);
	return 0;
}

static int enc_log_status(struct file *f, void *fh)
{
	struct enc_node *n = video_drvdata(f);

	dev_info(&n->vdev.dev, "%s, %lu pictures, %lu KiB, %lu dropped\n",
		 n->streaming ? "streaming" : "idle", n->frames, n->bytes / 1024, n->drops);
	return v4l2_ctrl_log_status(f, fh);
}

static const struct v4l2_ioctl_ops enc_ioctl_ops = {
	.vidioc_querycap = enc_querycap,
	.vidioc_enum_fmt_vid_cap = enc_enum_fmt,
	.vidioc_g_fmt_vid_cap = enc_g_fmt,
	.vidioc_try_fmt_vid_cap = enc_try_fmt,
	.vidioc_s_fmt_vid_cap = enc_s_fmt,
	.vidioc_enum_framesizes = enc_enum_framesizes,
	.vidioc_enum_frameintervals = enc_enum_frameintervals,
	.vidioc_g_parm = enc_g_parm,
	.vidioc_s_parm = enc_s_parm,
	.vidioc_enum_input = enc_enum_input,
	.vidioc_g_input = enc_g_input,
	.vidioc_s_input = enc_s_input,
	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,
	.vidioc_log_status = enc_log_status,
	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static const struct v4l2_file_operations enc_fops = {
	.owner = THIS_MODULE,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.read = vb2_fop_read,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
	.unlocked_ioctl = video_ioctl2,
};

/* ------------------------------------------------------------------ */
/* debugfs: the state of the chips                                     */

static int enc_status_show(struct seq_file *m, void *unused)
{
	static const char * const modes[] = { "none", "single", "split" };
	unsigned int k, i;

	for (k = 0; k < ENC_NCHIPS; k++) {
		struct enc_chip *c = &enc_chips[k];

		if (!c->dm)
			continue;
		seq_printf(m, "DM6467 #%d: %s%s%s%s, %s, source %ux%u@%u, users %u, ipc %s, boots %u, mods %u\n",
			   c->idx, c->attached ? "attached" : "-", c->built ? " built" : "",
			   c->capturing ? " capturing" : "", c->broken ? " BROKEN" : "",
			   modes[c->mode], c->src_w, c->src_h, c->src_hz, c->users,
			   dm6467_rproc_ipc_up(c->dm) ? "up" : "down", dm6467_rproc_boots(c->dm),
			   dm6467_rproc_mods(c->dm));
		seq_printf(m, "  data records %lu (bad %lu), dbufs %u, pool %u/%u pages in %u pieces (peak %u, full %lu, discard block used %lu)\n",
			   c->n_in, c->n_bad, c->ndbuf, c->pg_used, c->pool_pages, c->nseg,
			   c->pg_peak, c->pool_full, c->discards);
		for (i = 0; i < ENC_NSLOTS; i++) {
			struct enc_slot *s = &c->slot[i];

			if (!s->created)
				continue;
			seq_printf(m, "  H26xEncoder[%d]: %ux%u@%u profile %u %u b/s, %lu AUs %lu KiB, %lu long NALs joined, %s\n",
				   i ? 206 : 106, s->w, s->h, s->fps, s->profile, s->bitrate, s->aus,
				   s->bytes / 1024, s->joins, s->owner ?
				   video_device_node_name(&s->owner->vdev) :
				   s->paused ? "(no stream, paused)" : "(no stream)");
		}
	}
	seq_printf(m, "pair: %s, joined %lu, dropped sections %lu, log2_max_frame_num %d\n",
		   enc_pair.owner ? video_device_node_name(&enc_pair.owner->vdev) : "-",
		   enc_pair.joined, enc_pair.dropped, enc_pair.log2_mfn);
	for (i = 0; i < ENC_MAX_NODES; i++) {
		struct enc_node *n = enc_nodes[i];

		if (!n)
			continue;
		seq_printf(m, "%s: %s %ux%u, %lu pictures, %lu KiB, %lu dropped\n",
			   video_device_node_name(&n->vdev), n->streaming ? "streaming" : "idle",
			   n->pix.width, n->pix.height, n->frames, n->bytes / 1024, n->drops);
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(enc_status);

/* ------------------------------------------------------------------ */
/* the module                                                          */

static int enc_add_node(unsigned int i)
{
	struct v4l2_ctrl_handler *hdl;
	struct enc_node *n;
	struct vb2_queue *q;
	int ret;

	n = kzalloc(sizeof(*n), GFP_KERNEL);
	if (!n)
		return -ENOMEM;
	mutex_init(&n->lock);
	spin_lock_init(&n->qlock);
	INIT_LIST_HEAD(&n->queued);
	INIT_WORK(&n->level_work, enc_level_work);
	INIT_WORK(&n->rate_work, enc_rate_work);
	n->tpf.numerator = 1;
	n->tpf.denominator = 30;
	n->bitrate = 4000000;
	n->gop = 60;
	n->profile_idc = 100;

	hdl = &n->ctrls;
	v4l2_ctrl_handler_init(hdl, 8);
	v4l2_ctrl_new_std(hdl, &enc_ctrl_ops, V4L2_CID_MPEG_VIDEO_BITRATE, 64000,
			  max(max_bitrate, 64000u), 1000, 4000000);
	v4l2_ctrl_new_std(hdl, &enc_ctrl_ops, V4L2_CID_MPEG_VIDEO_GOP_SIZE, 0, 600, 1, 60);
	v4l2_ctrl_new_std(hdl, &enc_ctrl_ops, V4L2_CID_MPEG_VIDEO_H264_I_PERIOD, 0, 600, 1, 0);
	v4l2_ctrl_new_std(hdl, &enc_ctrl_ops, V4L2_CID_MPEG_VIDEO_FORCE_KEY_FRAME, 0, 0, 0, 0);
	v4l2_ctrl_new_std_menu(hdl, &enc_ctrl_ops, V4L2_CID_MPEG_VIDEO_H264_PROFILE,
			       V4L2_MPEG_VIDEO_H264_PROFILE_HIGH,
			       ~(BIT(V4L2_MPEG_VIDEO_H264_PROFILE_BASELINE) |
				 BIT(V4L2_MPEG_VIDEO_H264_PROFILE_MAIN) |
				 BIT(V4L2_MPEG_VIDEO_H264_PROFILE_HIGH)),
			       V4L2_MPEG_VIDEO_H264_PROFILE_HIGH);
	n->c_level = v4l2_ctrl_new_std_menu(hdl, &enc_ctrl_ops, V4L2_CID_MPEG_VIDEO_H264_LEVEL,
					    V4L2_MPEG_VIDEO_H264_LEVEL_5_1, 0,
					    V4L2_MPEG_VIDEO_H264_LEVEL_3_1);
	v4l2_ctrl_new_std_menu(hdl, &enc_ctrl_ops, V4L2_CID_MPEG_VIDEO_HEADER_MODE,
			       V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME,
			       ~BIT(V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME),
			       V4L2_MPEG_VIDEO_HEADER_MODE_JOINED_WITH_1ST_FRAME);
	v4l2_ctrl_new_std(hdl, &enc_ctrl_ops, V4L2_CID_MPEG_VIDEO_FRAME_RC_ENABLE, 1, 1, 1, 1);
	if (hdl->error) {
		ret = hdl->error;
		goto err_ctrl;
	}
	/* what the encoder says (its SPS), not a setting */
	n->c_level->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	{
		unsigned int hz;

		/* the size of the source by default */
		source_of(0, &n->pix.width, &n->pix.height, &hz);
		enc_fill_pix(n, &n->pix);
	}

	q = &n->queue;
	q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	q->io_modes = VB2_MMAP | VB2_USERPTR | VB2_DMABUF | VB2_READ;
	q->drv_priv = n;
	q->buf_struct_size = sizeof(struct enc_buf);
	q->ops = &enc_vb2_ops;
	q->mem_ops = &vb2_vmalloc_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	q->lock = &n->lock;
	q->dev = &enc_pdev->dev;
	q->min_queued_buffers = 1;
	ret = vb2_queue_init(q);
	if (ret)
		goto err_ctrl;

	snprintf(n->vdev.name, sizeof(n->vdev.name), "hdx-h264-%u", i);
	n->vdev.fops = &enc_fops;
	n->vdev.ioctl_ops = &enc_ioctl_ops;
	n->vdev.release = video_device_release_empty;
	n->vdev.v4l2_dev = &enc_v4l2;
	n->vdev.lock = &n->lock;
	n->vdev.queue = q;
	n->vdev.ctrl_handler = hdl;
	n->vdev.device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING | V4L2_CAP_READWRITE;
	video_set_drvdata(&n->vdev, n);
	ret = video_register_device(&n->vdev, VFL_TYPE_VIDEO, -1);
	if (ret)
		goto err_ctrl;
	enc_nodes[i] = n;
	return 0;

err_ctrl:
	v4l2_ctrl_handler_free(hdl);
	kfree(n);
	return ret;
}

static void enc_remove_nodes(void)
{
	unsigned int i;

	for (i = 0; i < ENC_MAX_NODES; i++) {
		struct enc_node *n = enc_nodes[i];

		if (!n)
			continue;
		video_unregister_device(&n->vdev);
		cancel_work_sync(&n->level_work);
		cancel_work_sync(&n->rate_work);
		v4l2_ctrl_handler_free(&n->ctrls);
		kfree(n);
		enc_nodes[i] = NULL;
	}
}

static int enc_chip_init(struct enc_chip *c, int idx)
{
	c->idx = idx;
	mutex_init(&c->rpc_lock);
	mutex_init(&c->pool_lock);
	INIT_WORK(&c->pool_work, enc_pool_work);
	spin_lock_init(&c->lock);
	init_waitqueue_head(&c->rpc_wq);
	atomic_set(&c->tagseq, 0);
	c->tagbase = (get_random_u32() & 0x7f000000) | (idx << 20);
	c->dm = dm6467_rproc_get(idx);
	if (!c->dm) {
		pr_warn(DRV_NAME ": DM6467 #%d not there\n", idx);
		return -ENODEV;
	}
	c->proc = dm6467_rproc_proc(c->dm);
	if (dm6467_rproc_rxpool_size(c->dm, 0) / POOL_PAGE <= 2 * DISCARD_PAGES) {
		pr_warn(DRV_NAME ": DM6467 #%d has no host pool\n", idx);
		goto err;
	}
	c->pool_max = (dm6467_rproc_rxpool_size(c->dm, 0) +
		       dm6467_rproc_rxpool_size(c->dm, 1)) / POOL_PAGE;
	c->pg_len = kcalloc(c->pool_max, sizeof(*c->pg_len), GFP_KERNEL);
	c->pg_busy = kzalloc(c->pool_max, GFP_KERNEL);
	if (!c->pg_len || !c->pg_busy)
		goto err;
	memset(c->pg_busy, 1, DISCARD_PAGES);
	/*
	 * A chain that is already there (of an earlier load of this module, or
	 * of dhdcam) asks for buffers as soon as we attach: its pool, now.
	 */
	if (enc_pool_up(c, dm6467_rproc_mods(c->dm) ? 1 : 0) && dm6467_rproc_mods(c->dm)) {
		pr_warn(DRV_NAME ": DM6467 #%d: a chain from before and no pool for it\n", idx);
		goto err;
	}
	if (dm6467_rproc_attach(c->dm, &enc_client_ops, c)) {
		pr_warn(DRV_NAME ": DM6467 #%d has another in-kernel client\n", idx);
		goto err;
	}
	c->attached = true;
	c->mode = MODE_NONE;
	/*
	 * What runs on it is not known to this load of the module: what the
	 * hardware says.  ProxyAllocMod since its boot (by anybody): a chain;
	 * a window to another DM6467: a split chain (window 31) besides the
	 * doorbells of armipc (10/11).  Such a chip is taken as dirty: the
	 * next chain resets it (dm6467_rproc fences it first).
	 */
	if (!dm6467_rproc_windows(c->dm, c->win, 32)) {
		unsigned int n;

		for (n = 0; n < 32; n++) {
			int owner = c->win[n] ? dm6467_rproc_addr_owner(c->win[n]) : -1;

			if (owner >= 0 && owner != idx)
				pr_info(DRV_NAME ": DM6467 #%d: window %u -> DM6467 #%d (%08x)%s\n",
					idx, n, owner, c->win[n],
					n == 31 ? ": a split chain from before" : "");
		}
	}
	if (dm6467_rproc_mods(c->dm))
		pr_info(DRV_NAME ": DM6467 #%d: %u modules of armavc from before: a new chain resets it\n",
			idx, dm6467_rproc_mods(c->dm));
	return 0;
err:
	kfree(c->pg_len);
	kfree(c->pg_busy);
	c->pg_len = NULL;
	c->pg_busy = NULL;
	dm6467_rproc_put(c->dm);
	c->dm = NULL;
	return -ENODEV;
}

static void enc_chip_exit(struct enc_chip *c)
{
	unsigned int k;

	if (!c->dm)
		return;
	if (c->attached) {
		chip_pause(c);
		/* a little while for the buffers in flight, then nobody answers it */
		msleep(500);
		dm6467_rproc_detach(c->dm);
	}
	cancel_work_sync(&c->pool_work);
	for (k = 0; k < ENC_NSLOTS; k++)
		kvfree(c->slot[k].au);
	kfree(c->pg_len);
	kfree(c->pg_busy);
	dm6467_rproc_put(c->dm);
	c->dm = NULL;
}

static int __init enc_init(void)
{
	unsigned int i, nchips = 0;
	int ret;

	spin_lock_init(&enc_pair.lock);
	for (i = 0; i < ENC_NCHIPS; i++)
		if (!enc_chip_init(&enc_chips[i], i))
			nchips++;
	if (!nchips) {
		pr_err(DRV_NAME ": no DM6467 with the Polycom stack\n");
		return -ENODEV;
	}

	enc_pdev = platform_device_register_simple(DRV_NAME, PLATFORM_DEVID_AUTO, NULL, 0);
	if (IS_ERR(enc_pdev)) {
		ret = PTR_ERR(enc_pdev);
		goto err_chips;
	}
	strscpy(enc_v4l2.name, DRV_NAME, sizeof(enc_v4l2.name));
	ret = v4l2_device_register(&enc_pdev->dev, &enc_v4l2);
	if (ret)
		goto err_pdev;
	nodes = clamp(nodes, 1u, (unsigned int)ENC_MAX_NODES);
	for (i = 0; i < nodes; i++) {
		ret = enc_add_node(i);
		if (ret)
			goto err_nodes;
	}
	enc_dbg = debugfs_create_dir(DRV_NAME, NULL);
	debugfs_create_file("status", 0444, enc_dbg, NULL, &enc_status_fops);
	pr_info(DRV_NAME ": %u H.264 streams over %u DM6467\n", nodes, nchips);
	return 0;

err_nodes:
	enc_remove_nodes();
	v4l2_device_unregister(&enc_v4l2);
err_pdev:
	platform_device_unregister(enc_pdev);
err_chips:
	for (i = 0; i < ENC_NCHIPS; i++)
		enc_chip_exit(&enc_chips[i]);
	return ret;
}

static void __exit enc_exit(void)
{
	unsigned int i;

	debugfs_remove_recursive(enc_dbg);
	enc_remove_nodes();
	v4l2_device_unregister(&enc_v4l2);
	platform_device_unregister(enc_pdev);
	mutex_lock(&enc_lock);
	for (i = 0; i < ENC_NCHIPS; i++)
		enc_chip_exit(&enc_chips[i]);
	mutex_unlock(&enc_lock);
}

module_init(enc_init);
module_exit(enc_exit);

MODULE_DESCRIPTION("Polycom HDX: the H.264 encoders of the DM6467 as V4L2 capture devices");
MODULE_AUTHOR("Polycom HDX clean-room reimplementation");
MODULE_LICENSE("GPL");
