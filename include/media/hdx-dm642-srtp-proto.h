/* SPDX-License-Identifier: (GPL-2.0 OR MIT) */
/*
 * The protocol between the SRTP engine firmware of a DM642 of the Polycom HDX
 * (hdx/dm642-srtp.out, tools/dm642/srtp/) and its host (today the test host
 * hdxsrtp-test; later the driver of doc 41, docs/hdx-fisico/diseno-drivers/
 * 41-motor-srtp-dm642.md).  Same rules as hdx-dm642-cam-proto.h: the file is
 * compiled by the kernel/host (big-endian PowerPC) and by the DSP
 * (little-endian C64x); every field is a little-endian 32-bit word; the host
 * uses ioread32/iowrite32 (which swap) on the BAR0 window and le32 loads on
 * the memory the DSP writes in the host.
 *
 * Where: the control block is in the SDRAM of the DSP at HDXSRTP_CTL_ADDR,
 * in the same 4 MiB page as ppc_info (DSPP page 0x21F), uncached by the DSP
 * (MAR 135 = 0).
 *
 * The data path (no copy by the CPU of the PPC):
 *  - input: the host puts a plain RTP packet in its own memory and queues
 *    an entry in in[] (bus address, length, the set of contexts in
 *    ctx_mask, a cookie); the DSP reads it with its PCI master (read
 *    prefetchable) into its L2;
 *  - for each context of the mask, in increasing order, the DSP rewrites
 *    the header (SSRC, sequence, timestamp, transport-cc) and protects it
 *    (SRTP), and writes it with its PCI master into the next output slot:
 *    o_addr[o_head % o_nslots], a buffer of HDXSRTP_SLOT bytes of the host
 *    that starts with a struct hdxsrtp_ohdr and has the packet at +16;
 *  - after the last slot of an input entry, the DSP writes struct
 *    hdxsrtp_stat at stat_addr in the host (o_head, i_tail): the PCI
 *    writes are posted in order, so when the host sees o_head there, the
 *    slots below it are complete.  The host polls that word in its own
 *    memory (no PCI read in the steady state) and returns the slots by
 *    writing o_tail;
 *  - a slot is used only when o_head - o_tail < o_nslots; otherwise the DSP
 *    waits (st_oful counts it).
 *
 * The contexts (a viewer = an SRTP stream): the host writes cparm[i] (the
 * master key and salt exported by Janus, the profile, the rewrite) and sends
 * CMD_CTX_LOAD with cmd_arg = i; the DSP derives the session keys (RFC 3711
 * KDF) into its L2 and answers.  cstat[i] (ROC, highest sequence, the next
 * transport-cc number) is updated by the DSP after every packet: the DSP owns
 * the ROC of the stream it encrypts.  A CMD_CTX_LOAD with cparm[i].profile = 0
 * drops the context.
 *
 * Indices are free-running counters (slot = index % ring size).
 *
 * v2 (DESIGN, doc 41 §12): the same block is the interface of the common
 * "WebRTC media engine" firmware (SRTP + Opus on the same DM642).  It only
 * uses fields that were reserved in v1, so a v1 host keeps working (type 0):
 *  - in[].type: HDXSRTP_JOB_* (0 = SRTP protect, the v1 job);
 *  - in[].arg: the Opus channel of an OPUS_* job;
 *  - caps (DSP): which job types this firmware does (HDXSRTP_CAP_*);
 *  - ocfg[] (host) / ostat[] (DSP): the Opus channels, after cstat[];
 *  - HDXSRTP_NCTX = 80 (40 viewers x video + audio): cparm/cstat grew, so
 *    the offsets after cparm[] moved (v2 hosts only; in[].ctx_x = 64..95);
 *  - CMD_OPUS_CFG (cmd_arg = channel): (re)create an Opus channel from ocfg[].
 * An OPUS_ENC job: addr/len = one frame of PCM (s16 LE, 48 kHz, ocfg
 * channels); the DSP encodes it, makes the RTP packet with the RTP state of
 * the channel (ssrc, pt, seq, ts) and then protects it for every context of
 * ctx_lo/ctx_hi, exactly like an SRTP job; with HDXSRTP_J_PLAIN it also puts
 * the plain RTP in one slot (ohdr.ctx = HDXSRTP_CTX_PLAIN).  An OPUS_DEC job:
 * addr/len = one plain RTP packet with Opus (len 0 = lost: PLC); the DSP
 * puts the PCM in one slot (ohdr.ctx = HDXSRTP_CTX_PLAIN | channel).
 */
#ifndef _HDX_DM642_SRTP_PROTO_H
#define _HDX_DM642_SRTP_PROTO_H

#define HDXSRTP_CTL_ADDR	0x87FE0000u	/* DSP address of the block */
#define HDXSRTP_MAGIC		0x50545253u	/* "SRTP" */
#define HDXSRTP_VERSION		7u	/* 2: cparm.pt/abs_off/ext_len/ext[]; 3: the status only by PCI
					 * master (hdxsrtp_stat); 4: Opus (oin[] ring, stat2, ostat copies);
					 * 5: HDXSRTP_J_HDR (the header of each context in the entry);
					 * 6: the VideoRoom partition (doc 52 §14): DEC, P1_*, ICTX;
					 * 7: stereo Opus decoders (HDXSRTP_CAP_OPUS_DEC2, HDXSRTP_O_MORE) */

#define HDXSRTP_NCTX		80		/* contexts (an SSRC of a viewer): 40 viewers x video + audio */
#define HDXSRTP_NIN		64		/* input ring */
#define HDXSRTP_NOUT		512		/* output slots (max o_nslots) */
#define HDXSRTP_SLOT		2048		/* bytes of an output slot */
#define HDXSRTP_MAXPKT		1600		/* max input packet (RTP) */

/* state */
#define HDXSRTP_ST_BOOT		0
#define HDXSRTP_ST_IDLE		1
#define HDXSRTP_ST_RUNNING	2
#define HDXSRTP_ST_ERROR	3

/* cmd */
#define HDXSRTP_CMD_NONE	0	/* only the ack (the hello) */
#define HDXSRTP_CMD_START	1	/* i_tail = o_head = 0, reads o_nslots/o_addr/stat_addr */
#define HDXSRTP_CMD_STOP	2
#define HDXSRTP_CMD_CTX_LOAD	3	/* cmd_arg = context index */
#define HDXSRTP_CMD_BENCH	4	/* cmd_arg = iterations; results in bench[] */
#define HDXSRTP_CMD_OPUS_CFG	5	/* v2: cmd_arg = Opus channel (ocfg[]) */
#define HDXSRTP_CMD_P1_START	6	/* v6: cmd_arg = bus address of struct hdxsrtp_p1desc */
#define HDXSRTP_CMD_P1_STOP	7
#define HDXSRTP_CMD_ICTX_LOAD	8	/* v6: cmd_arg = input context (icparm[]) */

/* v2: in[].type */
#define HDXSRTP_JOB_SRTP	0	/* protect one RTP packet for the contexts of the mask */
#define HDXSRTP_JOB_OPUS_ENC	1	/* PCM frame -> Opus -> RTP -> SRTP for the mask */
#define HDXSRTP_JOB_OPUS_DEC	2	/* plain RTP/Opus (or lost) -> PCM */
#define HDXSRTP_J_PLAIN		(1u << 8)	/* type flag: also the plain RTP (ENC) */
#define HDXSRTP_J_RAW		(1u << 9)	/* v4 DEC: the input is a bare Opus packet, not RTP */
/*
 * v5 SRTP: the entry carries the sequence and timestamp of each context (VideoRoom, doc 52: the
 * plugin rewrites them per subscriber).  The buffer is n records of 8 bytes and then the RTP
 * (at 8n); arg = n; the mask (ctx_lo/hi/x) is ignored: the contexts are those of the records.
 * Record k: word 0 = context | seq_out << 16, word 1 = ts_out (little-endian words).  For each
 * record the DSP sets seq_off = seq_out - seq_in and ts_off = ts_out - ts_in of that context
 * (it needs HDXSRTP_F_SEQ | HDXSRTP_F_TS) and protects the RTP for it, in record order.
 */
#define HDXSRTP_J_HDR		(1u << 10)
#define HDXSRTP_HDR_REC		8	/* bytes of a record */

/*
 * v6: the VideoRoom partition ("p1", doc 52 §14): a second client of the engine (Janus) whose ring,
 * input buffers, output slots and status are ALL in the memory of the host.  The DSP polls the head
 * of the ring with its PCI master; the host never writes the DSP per packet.
 *  - CMD_P1_START, cmd_arg = bus address of a struct hdxsrtp_p1desc (in the host); CMD_P1_STOP.
 *  - CMD_ICTX_LOAD, cmd_arg = i: the input context i from icparm[i] (profile, master key and salt
 *    of the REMOTE side); profile 0 drops it.  Its SSRC streams (ROC, replay window) start empty.
 *  - p1 entries (struct hdxsrtp_in, little-endian words in the host ring):
 *    type HDXSRTP_JOB_DEC: addr/len = one SRTP packet, arg = the input context: the DSP verifies it,
 *      decrypts it and writes the plain RTP IN PLACE (addr), then one slot with only the head:
 *      ohdr.len = plain length, ohdr.ctx = arg | (HDXSRTP_O_DEC | status << 8) << 16;
 *    type HDXSRTP_JOB_SRTP | HDXSRTP_J_HDRX: addr/len = the plain RTP, ctx_lo = bus address of the
 *      records (as J_HDR), arg = n: one SRTP slot per record, like J_HDR.
 *  - Slots: slot i is at chunk[i / HDXSRTP_P1_SPC] + (i % HDXSRTP_P1_SPC) * HDXSRTP_SLOT; the DSP
 *    uses one only when o_head - o_tail < nslots (o_tail: a word of the host it reads when needed).
 *  - After each entry the DSP writes struct hdxsrtp_p1stat at stat_addr (o_head, i_tail).
 */
#define HDXSRTP_JOB_DEC		3	/* v6, p1 only */
#define HDXSRTP_J_HDRX		(1u << 11)	/* v6, p1: the records at ctx_lo, not before the RTP */
#define HDXSRTP_NICTX		16	/* input contexts (publishers) */
#define HDXSRTP_NISTREAM	8	/* SSRC streams per input context */
#define HDXSRTP_P1_SPC		32	/* slots per 64 KiB chunk */
#define HDXSRTP_P1_MAXCH	16
/* DEC status (ohdr.ctx bits 24..31) */
#define HDXSRTP_DEC_OK		0
#define HDXSRTP_DEC_AUTH	1	/* the tag did not verify: the buffer is unchanged */
#define HDXSRTP_DEC_REPLAY	2	/* repeated or older than the window: unchanged */
#define HDXSRTP_DEC_NOCTX	3	/* no such input context or no room for the SSRC: unchanged */
#define HDXSRTP_DEC_BAD		4	/* not RTP / too short: unchanged */

struct hdxsrtp_p1desc {
	unsigned int ring_addr;		/* bus address of the entries (struct hdxsrtp_in) */
	unsigned int nring;		/* entries (a power of 2, <= 256) */
	unsigned int head_addr;		/* bus address of the word "entries queued" (host) */
	unsigned int otail_addr;	/* bus address of the word "slots returned" (host) */
	unsigned int stat_addr;		/* bus address of struct hdxsrtp_p1stat (DSP writes) */
	unsigned int nslots;		/* <= nchunk * HDXSRTP_P1_SPC */
	unsigned int nchunk;
	unsigned int rsvd;
	unsigned int chunk[HDXSRTP_P1_MAXCH];	/* bus addresses of the 64 KiB chunks of slots */
};

struct hdxsrtp_p1stat {
	unsigned int o_head;		/* slots written */
	unsigned int i_tail;		/* entries done */
	unsigned int st_dec;		/* DEC done (all) */
	unsigned int st_dec_bad;	/* DEC that did not verify */
	unsigned int st_fan;		/* SRTP slots written */
	unsigned int heartbeat;
	unsigned int busy_ticks;
	unsigned int magic;		/* HDXSRTP_MAGIC: the partition is running */
};
#define HDXSRTP_NOIN		16	/* v4: the Opus ring oin[] (separate: it never blocks SRTP) */
#define HDXSRTP_OPUS_MAXIN	3840	/* v4: the largest Opus input (20 ms stereo PCM) */

/* v2: caps */
#define HDXSRTP_CAP_SRTP	(1u << 0)
#define HDXSRTP_CAP_OPUS_ENC	(1u << 1)
#define HDXSRTP_CAP_OPUS_DEC	(1u << 2)
#define HDXSRTP_CAP_PREEMPT	(1u << 3)	/* v4: SRTP preempts Opus (timer interrupt) */
#define HDXSRTP_CAP_HDR		(1u << 4)	/* v5: HDXSRTP_J_HDR */
#define HDXSRTP_CAP_DEC		(1u << 5)	/* v6: the VideoRoom partition, DEC, ICTX */
#define HDXSRTP_CAP_OPUS_DEC2	(1u << 6)	/* v7: stereo decoders (the PCM in several slots, O_MORE) */

/* v2: ohdr.ctx of the slots that are not SRTP of a context: PLAIN | channel (v4: | PCM) */
#define HDXSRTP_CTX_PLAIN	0x8000u
#define HDXSRTP_CTX_PCM		0x4000u	/* v4: decoded PCM (JOB_OPUS_DEC); else the plain RTP (ENC) */

/* v4: ocfg.flags (doc 43 §7.3, accepted) */
#define HDXSRTP_OF_FEC		(1u << 0)
#define HDXSRTP_OF_DTX		(1u << 1)
#define HDXSRTP_OF_VBR		(1u << 2)
#define HDXSRTP_OF_PCM_BE	(1u << 3)	/* the host PCM is big-endian (the PPC, RTP L16) */
#define HDXSRTP_OF_VOICE	(1u << 4)	/* OPUS_APPLICATION_VOIP */
#define HDXSRTP_OF_LOWDELAY	(1u << 5)	/* OPUS_APPLICATION_RESTRICTED_LOWDELAY */
#define HDXSRTP_OF_CVBR		(1u << 6)	/* constrained VBR */
/* ocfg.rsvd[0] = OPUS_SET_MAX_BANDWIDTH (0 = none), rsvd[1] = expected loss in % (FEC);
 * ostat.rsvd = the last libopus error.  Decoders: mono (a 20 ms frame, 1920 B, fits in a slot);
 * v7 (HDXSRTP_CAP_OPUS_DEC2) also stereo: a PCM longer than a slot (20 ms stereo = 3840 B) goes in
 * consecutive slots of the same job, all but the last with HDXSRTP_O_MORE; the host concatenates
 * them.  A PCM that fits in one slot (mono 20 ms) is one slot without O_MORE, as before. */

#define HDXSRTP_NOPUS		8	/* Opus channels: 1-2 encoders, 3+ decoders */

/* profiles: the srtp_profile_t numbers of libsrtp (RFC 5764 / RFC 7714) */
#define HDXSRTP_AES128_CM_SHA1_80	1
#define HDXSRTP_AES128_CM_SHA1_32	2
#define HDXSRTP_AEAD_AES_128_GCM	7
#define HDXSRTP_AEAD_AES_256_GCM	8

/* cparm.flags: what is rewritten (the same bits as SRTPK_F_* of srtpk.h) */
#define HDXSRTP_F_SSRC		(1u << 0)
#define HDXSRTP_F_SEQ		(1u << 1)
#define HDXSRTP_F_TS		(1u << 2)
#define HDXSRTP_F_TWCC		(1u << 3)
#define HDXSRTP_F_PT		(1u << 4)	/* v2: rewrite the payload type (cparm.pt) */
#define HDXSRTP_F_EXT		(1u << 5)	/* v2: replace the header extensions by cparm.ext[] */
#define HDXSRTP_F_ABS		(1u << 6)	/* v2: abs-send-time (DSP clock) at abs_off */

/* err */
#define HDXSRTP_ERR_NONE	0
#define HDXSRTP_ERR_PCI		1	/* a PCI master transfer failed */
#define HDXSRTP_ERR_CFG		2	/* bad START (o_nslots) */

/* ohdr.flags */
#define HDXSRTP_O_ERROR		(1u << 0)	/* not RTP v2 / too short: len = 0 */
#define HDXSRTP_O_DEC		(1u << 1)	/* v6: the result of a DEC (status in bits 8..15 of the flags) */
#define HDXSRTP_O_MORE		(1u << 2)	/* v7: Opus PCM that continues in the next slot (CAP_OPUS_DEC2) */

struct hdxsrtp_in {
	unsigned int addr;		/* bus address of the RTP packet (4-aligned) */
	unsigned int len;		/* its length */
	unsigned int ctx_lo;		/* contexts 0..31 */
	unsigned int ctx_hi;		/* contexts 32..63 */
	unsigned int cookie;
	unsigned int type;		/* v2: HDXSRTP_JOB_* | HDXSRTP_J_* (v1: 0) */
	unsigned int arg;		/* v2: the Opus channel */
	unsigned int ctx_x;		/* v2: contexts 64..95 */
};

struct hdxsrtp_cparm {
	unsigned int profile;		/* HDXSRTP_AES128_* / AEAD_*; 0 = none */
	unsigned int flags;		/* HDXSRTP_F_* */
	unsigned int ssrc;		/* the SSRC of the viewer's stream */
	unsigned int seq_off;		/* seq_out = seq_in + seq_off */
	unsigned int ts_off;		/* ts_out = ts_in + ts_off */
	unsigned int roc;		/* the initial index: roc << 16 | s_l (libsrtp: 0) */
	unsigned int s_l;
	unsigned int twcc_off;		/* byte offset of the transport-cc number in the header */
	unsigned int twcc;		/* its next value */
	unsigned int pt;		/* v2: HDXSRTP_F_PT: the payload type */
	unsigned int abs_off;		/* v2: HDXSRTP_F_ABS: byte offset of the 3 bytes of abs-send-time */
	unsigned int ext_len;		/* v2: HDXSRTP_F_EXT: bytes of ext[] (multiple of 4, <= 32; 0 = none) */
	unsigned int key[8];		/* master key; word i = bytes 4i..4i+3 LE (memory order in the DSP) */
	unsigned int salt[4];		/* master salt (14 or 12 bytes), same packing */
	unsigned int ext[8];		/* v2: the whole extension block (0xBEDE, length, elements, padding),
					 * same packing; twcc_off/abs_off are offsets in the output header */
};					/* 0x80 bytes */

/* v2: an Opus channel (written by the host, read at CMD_OPUS_CFG) */
struct hdxsrtp_ocfg {
	unsigned int mode;		/* 0 = none, 1 = encoder, 2 = decoder */
	unsigned int channels;		/* 1 or 2 */
	unsigned int frame_us;		/* 20000 (10000, 40000, 60000) */
	unsigned int bitrate;		/* encoder, bit/s */
	unsigned int complexity;	/* encoder 0..10 */
	unsigned int flags;		/* encoder: bit0 FEC, bit1 DTX, bit2 VBR */
	unsigned int ssrc;		/* encoder: the RTP of the source */
	unsigned int pt;
	unsigned int seq;		/* the next sequence number */
	unsigned int ts;		/* the next timestamp (48 kHz) */
	unsigned int rsvd[6];
};					/* 0x40 bytes */

/* v2: what the DSP reports of a channel */
struct hdxsrtp_ostat {
	unsigned int frames;
	unsigned int last_bytes;	/* encoder: last Opus packet; decoder: last PCM */
	unsigned int last_ticks;	/* timer ticks (CPU/8) of the last frame */
	unsigned int max_ticks;
	unsigned int errors;
	unsigned int seq;		/* encoder: the next RTP sequence / ts */
	unsigned int ts;
	unsigned int rsvd;
};					/* 0x20 bytes */

struct hdxsrtp_cstat {
	unsigned int roc;		/* written by the DSP after each packet */
	unsigned int s_l;
	unsigned int twcc;
	unsigned int packets;
};

/* the head of an output slot (in the host, written by the DSP: little-endian) */
struct hdxsrtp_ohdr {
	unsigned int seq;		/* o_head + 1 of this slot (a check) */
	unsigned int len;		/* SRTP bytes at +16 */
	unsigned int ctx;		/* context | flags << 16 */
	unsigned int cookie;		/* from the input entry */
};

/*
 * v2.1: the status the DSP writes with its PCI master at stat_addr (in the host): after each
 * input entry, after each command (with cmd_ack) and about once a second.  THE HOST NEVER READS
 * THE MEMORY OF THE DSP WHILE IT WORKS (guía de depuración, trampa 12: reads of the BAR0 window
 * are the main suspect of hangs of the PPC): it only writes the control block (posted writes) and
 * reads this copy in its own memory.  The host gives HDXSRTP_STAT_SIZE bytes: this struct, and
 * the bench[] results at +64 (written after CMD_BENCH).
 *
 * Commands: the host writes stat_addr (once per session), then cmd, cmd_arg and cmd_seq (its own
 * counter, starting at a random value); the DSP answers in hdxsrtp_stat.cmd_ack.  The first
 * command after a boot may be lost (the DSP takes cmd_seq as "seen" when it starts): the host
 * repeats CMD_NONE until it sees the ack (the "hello"), then it knows magic/version/state.
 * The DSP writes nothing in the host before it has executed a command of this session.
 */
struct hdxsrtp_stat {
	unsigned int o_head;
	unsigned int i_tail;
	unsigned int busy_ticks;	/* timer ticks (CPU/8) spent processing, cumulative */
	unsigned int heartbeat;
	unsigned int magic;		/* v2.1: HDXSRTP_MAGIC */
	unsigned int version;
	unsigned int state;
	unsigned int err;
	unsigned int cmd_ack;
	unsigned int caps;
	unsigned int st_in;
	unsigned int st_out;
	unsigned int st_bad;
	unsigned int st_oful;
	unsigned int st_xfer_err;
	unsigned int fw_build;
};					/* 0x40 bytes */

/*
 * v4: the host copy (HDXSRTP_STAT_SIZE bytes at stat_addr):
 *   0x000 struct hdxsrtp_stat            0x040 bench[16] (after CMD_BENCH)
 *   0x080 struct hdxsrtp_ostat[8]        (copies, after each Opus job / CMD_OPUS_CFG)
 *   0x180 struct hdxsrtp_stat2           (the Opus ring and the preemption)
 */
struct hdxsrtp_stat2 {
	unsigned int oi_tail;		/* Opus entries done */
	int opus_err;			/* the result of the last CMD_OPUS_CFG (0 or libopus error) */
	unsigned int opus_ticks;	/* timer ticks spent in libopus, cumulative */
	unsigned int opus_jobs;
	unsigned int isr_runs;		/* timer interrupts taken during Opus */
	unsigned int isr_pkts;		/* SRTP input entries processed from the interrupt */
	unsigned int isr_ticks;		/* ticks spent in the interrupt */
	unsigned int max_wait_ticks;	/* the longest an SRTP entry waited while Opus ran */
	unsigned int stack_used;	/* bytes of the DSP stack ever used (once a second) */
	unsigned int rsvd[7];
};

#define HDXSRTP_STAT_SIZE	0x200
#define HDXSRTP_STAT_BENCH	0x040
#define HDXSRTP_STAT_OSTAT	0x080
#define HDXSRTP_STAT_2		0x180

/* bench[]: CPU cycles (timer ticks x 8) per operation, averaged over cmd_arg iterations */
#define HDXSRTP_B_AES128	0	/* one AES-128 block */
#define HDXSRTP_B_AES256	1
#define HDXSRTP_B_CTR128	2	/* AES-128-CTR over 1200 bytes */
#define HDXSRTP_B_CTR256	3
#define HDXSRTP_B_GHASH		4	/* GHASH over 1200 bytes */
#define HDXSRTP_B_SHA1		5	/* SHA-1 over 1152 bytes (18 blocks) */
#define HDXSRTP_B_CM80		6	/* protect, 12 + 1200 bytes, one context */
#define HDXSRTP_B_GCM128	7
#define HDXSRTP_B_GCM256	8
#define HDXSRTP_B_GCM128_64	9	/* protect GCM-128, all the HDXSRTP_NCTX contexts in turn (the caches) */
#define HDXSRTP_B_CM80_64	10
#define HDXSRTP_B_KDF		11	/* CTX_LOAD of a GCM-128 context */
#define HDXSRTP_NBENCH		16

struct hdxsrtp_ctl {
	/* 0x000: written by the DSP */
	unsigned int magic;
	unsigned int version;
	unsigned int state;
	unsigned int err;
	unsigned int cmd_ack;
	unsigned int dsp_mhz;
	unsigned int fw_build;
	unsigned int i_tail;		/* input entries done */
	unsigned int o_head;		/* output slots written */
	unsigned int st_in;		/* packets read */
	unsigned int st_out;		/* SRTP packets written */
	unsigned int st_bad;		/* input packets that are not RTP */
	unsigned int st_oful;		/* waits for a free output slot */
	unsigned int st_xfer_err;
	unsigned int st_heartbeat;
	unsigned int st_busy_ticks;	/* timer ticks (CPU/8) not idle */
	unsigned int st_xfer_ticks;	/* ticks waiting for the PCI master */
	unsigned int st_rd_ticks;	/* ticks waiting for an input read */
	unsigned int caps;		/* v2: HDXSRTP_CAP_* (v1 firmware: 0 = SRTP only) */
	unsigned int rsvd0[13];

	/* 0x080: written by the host */
	unsigned int cmd;
	unsigned int cmd_seq;
	unsigned int cmd_arg;
	unsigned int i_head;		/* input entries queued */
	unsigned int o_tail;		/* output slots returned */
	unsigned int o_nslots;		/* read at START (<= HDXSRTP_NOUT) */
	unsigned int stat_addr;		/* bus address of struct hdxsrtp_stat (0 = none) */
	unsigned int oi_head;		/* v4: Opus entries queued in oin[] */
	unsigned int rsvd1[8];

	/* 0x0c0: bench results (DSP) */
	unsigned int bench[HDXSRTP_NBENCH];

	/* 0x100 */
	struct hdxsrtp_in in[HDXSRTP_NIN];		/* 0x0100..0x08ff */
	unsigned int o_addr[HDXSRTP_NOUT];		/* 0x0900..0x10ff */
	struct hdxsrtp_cparm cparm[HDXSRTP_NCTX];	/* 0x1100..0x38ff (v1: 64 up to 0x30ff) */
	struct hdxsrtp_cstat cstat[HDXSRTP_NCTX];	/* 0x3900..0x3dff */
	struct hdxsrtp_ocfg ocfg[HDXSRTP_NOPUS];	/* v2: 0x3e00..0x3fff */
	struct hdxsrtp_ostat ostat[HDXSRTP_NOPUS];	/* v2: 0x4000..0x40ff (not read by the host) */
	struct hdxsrtp_in oin[HDXSRTP_NOIN];		/* v4: 0x4100..0x42ff, the Opus ring */
	struct hdxsrtp_cparm icparm[HDXSRTP_NICTX];	/* v6: 0x4300..0x4aff, the input contexts */
};

#define HDXSRTP_OFF(f)	((unsigned int)__builtin_offsetof(struct hdxsrtp_ctl, f))

#endif /* _HDX_DM642_SRTP_PROTO_H */
