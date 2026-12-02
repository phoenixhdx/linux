/* SPDX-License-Identifier: (GPL-2.0 OR MIT) */
/*
 * The protocol between the camera firmware of a DM642 of the Polycom HDX
 * (hdx/dm642-cam.out, tools/dm642/cam/) and its V4L2 driver (hdx-dm642-cam).
 * The same file is compiled by the kernel (big-endian PowerPC) and by the
 * DSP (little-endian C64x): every field is a little-endian 32-bit word in
 * the memory of the DSP; the host uses ioread32/iowrite32 (which swap) on
 * the BAR0 window, so the structure is never accessed with plain loads.
 *
 * Where: the control block is in the SDRAM of the DSP at HDXCAM_CTL_ADDR,
 * in the same 4 MiB page as ppc_info (DSPP page 0x21F), so the host keeps
 * the BAR0 window on that page while streaming.  The DSP keeps the 16 MiB
 * region 0x87000000.. uncached (MAR 135 = 0), so neither side needs cache
 * maintenance on it.
 *
 * The frames: the host gives buffers of its own memory (bus addresses,
 * which the DSP reaches 1:1 with its PCI master) in a ring of HDXCAM_NQ
 * entries; the DSP fills one per frame with its PCI master and posts it in
 * the done ring, then requests a host interrupt (RSTSRC.INTREQ).  The host
 * also polls the done ring (the interrupt is only a hint).
 *
 * Sequence:
 *   1. the host boots the firmware (remoteproc), the DSP writes magic,
 *      version and state = IDLE and fills src_* when it sees video;
 *   2. the host writes cfg_*, queues buffers (q[], q_head) and writes
 *      cmd = START, cmd_seq++; the DSP answers cmd_ack = cmd_seq and
 *      state = STREAMING (or ERROR with err);
 *   3. while streaming, the host may queue more buffers at any time and
 *      consume done entries (d_tail);
 *   4. cmd = STOP: the DSP finishes the frame in flight, posts nothing more,
 *      acks and goes IDLE; the buffers still queued are the host's again.
 *
 * Indices are free-running counters (the slot is index % ring size).
 *
 * v1.1, what the firmware (tools/dm642/cam/) does on the edges:
 *  - STOP sets q_tail = q_head (the queued buffers are dropped: the host
 *    owns them again); d_head/d_tail are not touched.  START when already
 *    streaming restarts with the new cfg_*.
 *  - The source is classified by its timing (src_vtotal: 750 = 1280x720,
 *    1125 = 1920x1080); cfg_src_width/height override it.  While streaming,
 *    if the frames stop (>= 250 ms) or the line period changes, the DSP
 *    stops capturing, sets err = NOSIGNAL and src_* = 0 but stays in
 *    STREAMING; it resumes by itself (err = NONE) when the same size comes
 *    back, or goes to ERROR with err = FORMAT if the size changed.
 *  - A transfer error posts the frame with HDXCAM_DONE_ERROR, counts
 *    st_xfer_err and (PCI) sets err = PCI; the state does not change.
 *  - Test mode: a q[].addr in the SDRAM of the DSP is filled locally (QDMA);
 *    only 0x84000000..0x86FFFFFF is free for that (below are the buffers of
 *    the firmware: such an entry is posted with HDXCAM_DONE_ERROR).
 *  - q[].length should be a multiple of 4 (the master moves words).
 *  - The interrupt: RSTSRC.INTREQ 0 -> 1 after every post.  With HSR.INTAM
 *    set (the mask, as ti_dm642_link leaves it) the HSR shows nothing
 *    [measured 2026-11-06]: poll d_head.
 */
#ifndef _HDX_DM642_CAM_PROTO_H
#define _HDX_DM642_CAM_PROTO_H

#include "hdx-peer-ring.h"	/* the limits of the bus of HDXCAM_CAP_PEER */

#define HDXCAM_CTL_ADDR		0x87FE0000u	/* DSP address of the block */
#define HDXCAM_CTL_SIZE		0x1000u
#define HDXCAM_MAGIC		0x4d414348u	/* "HCAM" */
#define HDXCAM_VERSION		1u
#define HDXCAM_VERSION_MINOR	1u	/* v1.1: the fields marked "v1.1" (see proto_minor) */

#define HDXCAM_NQ		16		/* buffer ring (host -> DSP) */
#define HDXCAM_ND		16		/* done ring (DSP -> host) */

/* state */
#define HDXCAM_ST_BOOT		0
#define HDXCAM_ST_IDLE		1
#define HDXCAM_ST_STREAMING	2
#define HDXCAM_ST_ERROR		3

/* cmd */
#define HDXCAM_CMD_NONE		0
#define HDXCAM_CMD_START	1
#define HDXCAM_CMD_STOP		2

/* cfg_format: the V4L2 fourccs (the DSP only compares them) */
#define HDXCAM_FMT_MJPEG	0x47504a4du	/* 'MJPG' */
#define HDXCAM_FMT_YUYV		0x56595559u	/* 'YUYV' */
#define HDXCAM_FMT_UYVY		0x59565955u	/* 'UYVY' */
#define HDXCAM_FMT_NV12		0x3231564eu	/* 'NV12' */
#define HDXCAM_FMT_NV16		0x3631564eu	/* 'NV16' */
#define HDXCAM_FMT_YUV420	0x32315559u	/* 'YU12' (I420) */
#define HDXCAM_FMT_YUV422P	0x50323234u	/* '422P' */

/* cfg_flags */
#define HDXCAM_CFG_FULLRANGE	(1u << 0)	/* expand 16..235 to 0..255 (JPEG: always) */
#define HDXCAM_CFG_JPEG422	(1u << 1)	/* MJPEG with 4:2:2 chroma (default 4:2:0) */

/* done flags */
#define HDXCAM_DONE_ERROR	(1u << 0)	/* the frame is not valid (bytesused may be 0) */
#define HDXCAM_DONE_TRUNC	(1u << 1)	/* did not fit in the buffer */

/* err */
#define HDXCAM_ERR_NONE		0
#define HDXCAM_ERR_FORMAT	1		/* format/size not supported */
#define HDXCAM_ERR_NOSIGNAL	2		/* no video on the port */
#define HDXCAM_ERR_VP		3		/* the video port failed */
#define HDXCAM_ERR_PCI		4		/* a PCI master transfer failed */
#define HDXCAM_ERR_SELFTEST	5		/* the scaler kernels failed their self test (caps) */

/*
 * caps: what the firmware can do beyond the version numbers.  The firmware clears the whole block
 * when it boots, so an older one reads as 0.  Do not use proto_minor for this: the extensions
 * come from different branches.
 *  - SCALE: NV12 at 1536x864 or 1280x720 from a 1920x1080 source (and only from it, both by
 *    cfg_src_* and by what the port measures); TV range and cfg_bytesperline = cfg_width.
 *  - PACE: cfg_xfer_chunk, cfg_xfer_gap_us and cfg_deadline_us.
 *  - PEER: cfg_peer, below.
 */
#define HDXCAM_CAP_SCALE	(1u << 0)
#define HDXCAM_CAP_PACE		(1u << 1)
#define HDXCAM_CAP_PEER		(1u << 2)
#define HDXCAM_XFER_CHUNK_MIN	1024u
#define HDXCAM_XFER_CHUNK_MAX	0xF000u
#define HDXCAM_XFER_GAP_MAX	2000u		/* us */

/*
 * PEER (doc 63): with cfg_peer = 1 at START the frames go to the DDR of a
 * DM6467 and the rings q[] and d[] are not used.  Only with the SCALE sizes.
 * The DSP never starts a transfer by itself:
 *   1. it offers each frame that it captured: pr_seq and pr_end_ticks and, last, pr_offer + 1;
 *   2. the host, with the permission of dm6467_rproc, grants ONE address for ONE offer:
 *      pg_offer, pg_addr, pg_len, pg_deadline_us, pg_go = the new pg_seq and, last, pg_seq;
 *   3. the DSP writes only [pg_addr, pg_addr + pg_len), inside the window of START and of
 *      HPR_BUS_*; before each piece it looks at the deadline and at pg_go (anything but
 *      pg_seq: stop).  An abort (PCIIS) or a piece that does not end (HDXCAM_PEER_PIECE_US)
 *      also stop it;
 *   4. with its master stopped it writes the pr_* results and, last, pr_done = pg_seq.
 * An offer that was not granted is replaced by the next frame (st_late counts it); a grant
 * for an old one, or without video, is answered with HDXCAM_PR_STALE and nothing is written.
 * The host may have to wait for that answer while the DSP measures the source (~120 ms).
 * The DSP never sends more than HDXCAM_PEER_DEADLINE_MAX us, whatever pg_deadline_us says.
 */
#define HDXCAM_PEER_DEADLINE_MAX	100000u
#define HDXCAM_PEER_PIECE_US		20000u
#define HDXCAM_PEER_TICKS_US		90u	/* Timer 0: 90 MHz */

/* pr_err */
#define HDXCAM_PR_OK		0
#define HDXCAM_PR_STALE		1	/* not the offer of now: nothing was written */
#define HDXCAM_PR_RANGE		2	/* the address or the size: nothing was written */
#define HDXCAM_PR_DEADLINE	3	/* cut by the deadline */
#define HDXCAM_PR_STOP		4	/* cut by the host */
#define HDXCAM_PR_CAPTURE	5	/* the capture came back to the source buffer: not valid */
#define HDXCAM_PR_ABORT		16	/* from here on, the bus failed: a target or master abort */
#define HDXCAM_PR_PIECE		17	/* a piece did not end: flushed */
#define HDXCAM_PR_FETCH		18	/* the reads of the SDRAM did not end (not the bus, but a fault) */

struct hdxcam_qent {
	unsigned int addr;		/* bus address of the host buffer */
	unsigned int length;		/* its size in bytes */
	unsigned int cookie;		/* the host's index of the buffer */
	unsigned int rsvd;
};

struct hdxcam_dent {
	unsigned int cookie;		/* from the queue entry */
	unsigned int bytesused;
	unsigned int sequence;		/* frame number of the port (counts skipped frames) */
	unsigned int flags;		/* HDXCAM_DONE_* */
	unsigned int capture_us;	/* DSP time of the start of the frame, microseconds */
	unsigned int done_us;		/* DSP time when the buffer was complete */
	unsigned int rsvd[2];
};

struct hdxcam_ctl {
	/* 0x000: written by the DSP */
	unsigned int magic;
	unsigned int version;
	unsigned int state;
	unsigned int err;
	unsigned int cmd_ack;		/* the last cmd_seq it executed */
	unsigned int src_width;		/* what the video port sees (0: no signal) */
	unsigned int src_height;
	unsigned int src_fps_x1000;	/* measured */
	unsigned int dsp_mhz;
	unsigned int fw_build;		/* build number/date of the firmware */
	unsigned int proto_minor;	/* v1.1: HDXCAM_VERSION_MINOR (0 in a v1.0 firmware) */
	unsigned int src_vtotal;	/* v1.1: lines per frame, blanking included (0: no signal) */
	unsigned int src_line_ns;	/* v1.1: the measured line period, in nanoseconds */
	unsigned int rsvd0[3];

	/* 0x040: written by the host */
	unsigned int cmd;
	unsigned int cmd_seq;
	unsigned int cfg_format;	/* HDXCAM_FMT_* */
	unsigned int cfg_width;		/* output size: the source or source / 2 */
	unsigned int cfg_height;
	unsigned int cfg_bytesperline;	/* luma line (raw); 0 for MJPEG */
	unsigned int cfg_sizeimage;
	unsigned int cfg_decimation;	/* 1 = every frame, N = one of every N */
	unsigned int cfg_quality;	/* JPEG 1..100 */
	unsigned int cfg_flags;		/* HDXCAM_CFG_* */
	/*
	 * v1.1: the active size of the source, if the host knows it better than
	 * the DSP (0 = what the DSP detects).  The DSP classifies the source by its
	 * measured timing (lines per frame and frame rate: 750 lines = 1280x720,
	 * 1125 = 1920x1080); the video port cannot see the active width by
	 * itself.  Read at START.
	 */
	unsigned int cfg_src_width;
	unsigned int cfg_src_height;
	unsigned int rsvd1[4];

	/* 0x080: the buffer ring */
	unsigned int q_head;		/* host: entries queued (free-running) */
	unsigned int q_tail;		/* DSP: entries taken */
	unsigned int rsvd2[2];
	struct hdxcam_qent q[HDXCAM_NQ];	/* 0x090..0x18f */

	/* 0x190: the done ring */
	unsigned int d_head;		/* DSP: entries posted */
	unsigned int d_tail;		/* host: entries consumed */
	unsigned int rsvd3[2];
	struct hdxcam_dent d[HDXCAM_ND];	/* 0x1a0..0x39f */

	/* 0x3a0: statistics (DSP) */
	unsigned int st_frames;		/* frames seen by the port */
	unsigned int st_posted;		/* frames delivered */
	unsigned int st_nobuf;		/* dropped: no host buffer */
	unsigned int st_skipped;	/* dropped by the decimation */
	unsigned int st_vp_err;		/* port overruns / sync errors */
	unsigned int st_last_proc_us;	/* last conversion/encoding time */
	unsigned int st_last_xfer_us;	/* last PCI transfer time */
	unsigned int st_heartbeat;	/* increments in the main loop */

	/* 0x3c0: v1.1, statistics (DSP) */
	unsigned int st_late;		/* dropped: the DSP was still busy with an older frame */
	unsigned int st_xfer_err;	/* frames posted with HDXCAM_DONE_ERROR by a transfer error */
	unsigned int st_restarts;	/* the capture was re-armed (overrun, signal lost/changed) */
	unsigned int rsvd4[5];

	/* 0x3e0: see HDXCAM_CAP_*; written by the DSP at boot */
	unsigned int caps;
	/*
	 * Written by the host, read at START (all 0: as before).  The DSP sends in pieces of at most
	 * cfg_xfer_chunk bytes (a multiple of 4; 0 = no limit) and leaves the bus alone for at least
	 * cfg_xfer_gap_us after each one.  cfg_deadline_us: if a frame is not out by then (from when
	 * the DSP takes it), the rest is not sent; it is posted with HDXCAM_DONE_ERROR (st_deadline).
	 */
	unsigned int cfg_xfer_chunk;
	unsigned int cfg_xfer_gap_us;
	unsigned int cfg_deadline_us;
	/* 0x3f0: statistics (DSP), cleared at START; "last" = of the last frame */
	unsigned int st_proc_max_us;	/* the longest st_last_proc_us */
	unsigned int st_deadline;	/* frames abandoned by cfg_deadline_us */
	unsigned int st_overrun;	/* overruns of the port FIFO (they also count in st_vp_err) */
	unsigned int st_pieces;		/* last: pieces sent */
	unsigned int st_piece_us;	/* last: time with a piece in flight (the DSP sees the end when
					 * it polls: an upper bound, a few us in the scaled sizes) */
	unsigned int st_piece_max_us;	/* the longest piece */
	unsigned int st_luma_us;	/* scaled sizes, last: the luma (waits included) */
	unsigned int st_chroma_us;	/* scaled sizes, last: the chroma (waits included) */
	unsigned int st_fetch_wait_us;	/* scaled sizes, last: waiting for the SDRAM reads */
	unsigned int st_selftest;	/* 0 = not run, 1 = passed, 0x100 + n = kernel n failed */
	unsigned int rsvd5[2];

	/* 0x420: PEER, written by the host.  The first three are read at START. */
	unsigned int cfg_peer;
	unsigned int cfg_peer_lo;	/* the window: bus addresses, [lo, hi) */
	unsigned int cfg_peer_hi;
	unsigned int pg_seq;		/* written last */
	unsigned int pg_go;
	unsigned int pg_offer;
	unsigned int pg_addr;
	unsigned int pg_len;
	unsigned int pg_deadline_us;
	unsigned int rsvd6[7];
	/* 0x460: PEER, written by the DSP.  The two first ones, and pr_now, only with cfg_peer. */
	unsigned int pr_offer;		/* free running, written last */
	unsigned int pr_seq;		/* the frame number of the port */
	unsigned int pr_end_ticks;	/* Timer 0 when the last line of its active area was in */
	unsigned int pr_now;		/* Timer 0, refreshed as often as the DSP polls the capture */
	unsigned int pr_done;		/* the last pg_seq that ended; written last */
	unsigned int pr_err;		/* HDXCAM_PR_* */
	unsigned int pr_pciis;		/* the OR of PCIIS after each piece */
	unsigned int pr_sent;		/* bytes */
	unsigned int pr_us;		/* from taking the grant to the end */
	unsigned int pr_piece_max_us;	/* the longest piece of this frame */
	unsigned int pr_pieces;
	unsigned int rsvd7[5];
};

#define HDXCAM_ASSERT(name, c)	typedef char hdxcam_assert_##name[(c) ? 1 : -1]
HDXCAM_ASSERT(caps, __builtin_offsetof(struct hdxcam_ctl, caps) == 0x3e0);
HDXCAM_ASSERT(peer_host, __builtin_offsetof(struct hdxcam_ctl, cfg_peer) == 0x420 &&
			 __builtin_offsetof(struct hdxcam_ctl, pg_deadline_us) == 0x440);
HDXCAM_ASSERT(peer_dsp, __builtin_offsetof(struct hdxcam_ctl, pr_offer) == 0x460 &&
			__builtin_offsetof(struct hdxcam_ctl, pr_pieces) == 0x488);
HDXCAM_ASSERT(size, sizeof(struct hdxcam_ctl) == 0x4a0 && sizeof(struct hdxcam_ctl) <= HDXCAM_CTL_SIZE);

#define HDXCAM_OFF(f)	((unsigned int)__builtin_offsetof(struct hdxcam_ctl, f))

#endif /* _HDX_DM642_CAM_PROTO_H */
