/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * The ABI of /dev/hdx-srtp: the SRTP engine of a DM642 of the Polycom HDX
 * (driver hdx-dm642-srtp, firmware hdx/dm642-srtp.out, daemon hdx-srtpd).
 * Doc: docs/hdx-fisico/diseno-drivers/41-motor-srtp-dm642.md.
 *
 * open() takes the DM642 and boots the engine (EBUSY if the DSP runs
 * something else, or the device is already open); the last close() stops it
 * and gives the DSP back with its previous firmware.
 *
 * mmap(0, HDX_SRTP_INFO.map_size) maps, in this order:
 *   in_bufs input buffers of slot_size bytes (RTP in clear, written by the
 *     process and queued with HDX_SRTP_IOC_QUEUE by index);
 *   out_slots output slots of slot_size bytes (written by the DSP: a 16-byte
 *     head, struct hdxsrtp_ohdr of hdx-dm642-srtp-proto.h, little-endian, and
 *     the SRTP packet at +16), in the ring order of the DSP;
 *   the status chunk, written by the DSP (little-endian, HDXSRTP_STAT_SIZE bytes):
 *     struct hdxsrtp_stat, bench[], the ostat[] copies (+0x80) and struct hdxsrtp_stat2 (+0x180).
 * An Opus input (OPUS_ENC: PCM up to 3840 bytes) may take two consecutive input buffers.
 * The process reads o_head from the stat page, consumes the slots from its
 * o_tail and returns them with HDX_SRTP_IOC_RETURN.
 */
#ifndef _UAPI_LINUX_HDX_SRTP_H
#define _UAPI_LINUX_HDX_SRTP_H

#include <linux/types.h>
#ifdef __KERNEL__
#include <linux/ioctl.h>
#else
#include <sys/ioctl.h>
#endif

struct hdx_srtp_info {
	__u32 slot_size;
	__u32 in_bufs;
	__u32 out_slots;
	__u32 in_off;		/* mmap offsets */
	__u32 out_off;
	__u32 stat_off;
	__u32 map_size;
	__u32 nctx;		/* contexts of the engine */
	__u32 in_ring;		/* entries of the input ring */
	__u32 fw_version;
	__u32 rsvd[6];
};

/* a context: the 32 words of struct hdxsrtp_cparm, in host order (key/salt/ext packed LE) */
struct hdx_srtp_ctx {
	__u32 idx;
	__u32 cparm[32];
};

struct hdx_srtp_ent {
	__u32 buf;		/* index of the input buffer */
	__u32 len;
	__u32 ctx_lo;
	__u32 ctx_hi;
	__u32 cookie;
	__u32 type;		/* HDXSRTP_JOB_* | HDXSRTP_J_* (0 = SRTP); OPUS_* go to the Opus ring */
	__u32 ctx_x;		/* contexts 64..95 */
	__u32 arg;		/* the Opus channel (OPUS_* jobs) */
};

#define HDX_SRTP_QMAX	16
struct hdx_srtp_queue {
	__u32 n;		/* in: entries; out: entries queued (the ring may be full) */
	__u32 rsvd;
	struct hdx_srtp_ent e[HDX_SRTP_QMAX];
};

/* an Opus channel: the 16 words of struct hdxsrtp_ocfg (host order); result: 0 or a libopus error */
struct hdx_srtp_opus_cfg {
	__u32 ch;
	__u32 ocfg[16];
	__s32 result;
};

struct hdx_srtp_stats {
	__u32 w[24];		/* struct hdxsrtp_stat (the copy the DSP writes in the host), then 0 */
};

/*
 * v6: /dev/hdx-srtp-vr, the VideoRoom partition (doc 52 §14): Janus.  Its ring, buffers, output
 * slots and status are in the memory of the host, mapped by mmap(0, map_size):
 *   ctl_off:  the control chunk: the ring (nring struct hdxsrtp_in, little-endian), the word
 *             "entries queued" (head_off), the word "slots returned" (otail_off), the status
 *             (stat_off, struct hdxsrtp_p1stat written by the DSP);
 *   buf_off:  nbufs buffers of slot_size bytes (bus address: buf_bus[i / bufs_per_chunk] +
 *             (i % bufs_per_chunk) * slot_size); the process writes there the SRTP to decrypt (DEC:
 *             the plain RTP comes back in place) or the plain RTP and the records (FAN);
 *   slot_off: nslots output slots (struct hdxsrtp_ohdr + SRTP), in the ring order of the DSP.
 * The process writes the entries and then the head word (with a barrier); the DSP polls it.
 * HDX_SRTP_IOC_CTX on this device loads an output context (ctx_lo..ctx_hi: the ones the daemon is
 * not using; -EBUSY if it is); HDX_SRTP_IOC_ICTX an input context (idx < HDXSRTP_NICTX; cparm:
 * profile, the REMOTE master key and salt).  The engine boots with the first open of either device.
 */
struct hdx_srtp_vr_info {
	__u32 map_size;
	__u32 ctl_off, nring, head_off, otail_off, stat_off;
	__u32 buf_off, nbufs, slot_size, bufs_per_chunk;
	__u32 slot_off, nslots;
	__u32 nctx, nictx;
	__u32 fw_version, caps;
	__u32 buf_bus[16];		/* bus addresses of the chunks of buffers */
	__u32 rsvd[8];
};

#define HDX_SRTP_IOC_MAGIC	'S'
#define HDX_SRTP_IOC_INFO	_IOR(HDX_SRTP_IOC_MAGIC, 0, struct hdx_srtp_info)
#define HDX_SRTP_IOC_CTX	_IOW(HDX_SRTP_IOC_MAGIC, 1, struct hdx_srtp_ctx)
#define HDX_SRTP_IOC_QUEUE	_IOWR(HDX_SRTP_IOC_MAGIC, 2, struct hdx_srtp_queue)
#define HDX_SRTP_IOC_RETURN	_IOW(HDX_SRTP_IOC_MAGIC, 3, __u32)
#define HDX_SRTP_IOC_STATS	_IOR(HDX_SRTP_IOC_MAGIC, 4, struct hdx_srtp_stats)
#define HDX_SRTP_IOC_OPUS_CFG	_IOWR(HDX_SRTP_IOC_MAGIC, 5, struct hdx_srtp_opus_cfg)
#define HDX_SRTP_IOC_VR_INFO	_IOR(HDX_SRTP_IOC_MAGIC, 6, struct hdx_srtp_vr_info)
#define HDX_SRTP_IOC_ICTX	_IOW(HDX_SRTP_IOC_MAGIC, 7, struct hdx_srtp_ctx)

#endif
