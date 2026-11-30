/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * hdx-dm642-cam: the output straight to a DM6467 (doc 63 of the HDX project).
 *
 * V4L2_CID_HDX_PEER_DM6467, before REQBUFS: 0 (the default) = the frames go
 * to the buffers, as always; N = to the DM6467 #N, into the ring of its
 * hdx-ticam.  It needs CAP_SYS_RAWIO, the parameter peer=1 of hdx-dm642-cam and
 * peer_dma=1 of dm6467_rproc, NV12 and 1280x720 or 1536x864 from a 1920x1080
 * source.  There are no pixels for user space: each buffer brings one struct
 * hdx_cam_peer_meta (native endianness) for a frame that was published, and
 * they can be left without being read.
 *
 * STREAMON: EPERM (a key is off), ENOLINK (hdx-ticam has no ring of that size
 * yet: try again), EBUSY (no DSP, another stream like this one, or a DM6467
 * being reset), ENODEV (that DM6467 is not up), EIO (a fault before, see debugfs
 * hdx-dm642-cam/peer), EPROTO (the ring or the way to it are not good: see the
 * kernel log), EOPNOTSUPP (the firmware can not do it).  While streaming,
 * POLLERR: it ended (a fault, or the ring went away) and is not retried.
 */
#ifndef _UAPI_LINUX_HDX_CAM_PEER_H
#define _UAPI_LINUX_HDX_CAM_PEER_H

#include <linux/types.h>
#include <linux/v4l2-controls.h>

#define V4L2_CID_HDX_PEER_DM6467	(V4L2_CID_USER_BASE + 0x60)

#define HDX_CAM_PEER_META_VERSION	1

struct hdx_cam_peer_meta {
	__u32 version;
	__u32 frame;		/* of the ring: one more for each published frame */
	__u32 port_seq;		/* of the video port */
	__u32 dropped;		/* frames of the port not sent since STREAMON */
	__u64 st_ns;		/* hdx-st of the end of the active area */
	__u32 st_err_ns;
	__u32 xfer_us;
};

#endif
