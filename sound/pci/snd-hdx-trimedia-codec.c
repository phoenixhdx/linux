// SPDX-License-Identifier: GPL-2.0
/*
 * The codec path of the HDX TriMedia audio: a character device
 * (/dev/hdx_tmN, class "hdx_tm") that forwards ENCODED audio frames, without
 * conversion, between userspace and the AudDec/AudEnc of the DSP — the
 * "passthrough" mode of the HDX audio [doc 32 §3.4, §8].
 *
 *  - RX (decode): a write() of encoded frames is sent to the decoder of the
 *    DSP (the ASDIn[i] channel), which decodes and mixes the PCM into the
 *    loudspeaker;
 *  - TX (read): the encoder of the DSP (fed by the mic / ASDOut) sends the
 *    encoded frames to the host ("CALL Input <cookie>", mode 1) and a read()
 *    returns them.
 *
 * The RPC sequence follows the factory software (avc) [re/out/avc-audio/
 * audio1.c, dwarf1.txt, proxytables-audio.txt; doc 32 §3.4]:
 *
 *  1. DeferAudioDecoderInit / DeferAudioEncoderInit on the ACMpnx handle;
 *  2. ApiReceive(eMWMInputSubChanAllocAndSetup / eMWMOutputSubChanAllocAndSetup);
 *  3. ApiReceive(eGroupCodec) + ACMpnx.AudioCodecApiCallIn(funcID 6);
 *  4. the data flow: "Input" messages on the ASDIn/ASDOut channels;
 *  5. ApiReceive(eMuteCodec);
 *  6. ApiReceive(eDecoderReleaseAndSetAudioState / eEncoderReleaseAndSetAudioState).
 *
 * Every RPC format (the function, the argument order and the values) is
 * cited to a reference in the comments, as the ground truth is the
 * decompiled factory code.
 */

#include <linux/cdev.h>
#include <linux/fs.h>
#include <linux/ioctl.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#include <uapi/linux/hdx_tm.h>

#include "snd-hdx-trimedia.h"

/* -------------------------------------------------------------------- */
/* the codec table of the DSP                                            */

/*
 * AudioCodecMapTable (25 entries) [re/out/avc-audio/dwarf1.txt:29; doc 32
 * §3.4].  The frame size and the sample rate the DSP uses for each payload:
 * the write() is checked against the frame size and the read() knows how big
 * a frame of the encoder is.  The payload is the RTP payload type (ePayloadT
 * [dwarf1.txt:17]).
 */
static const struct hdx_tm_codec_map hdx_tm_codec_maps[] = {
	{ HDX_TM_PT_G711U,		"G711u",		64, 8,	1,	8,	1 },
	{ HDX_TM_PT_G711A,		"G711a",		64, 8,	1,	8,	1 },
	{ HDX_TM_PT_G7221_16,		"G7221_16K",	16, 40,	20,	16,	1 },
	{ HDX_TM_PT_G7221_24,		"G7221_24K",	24, 60,	20,	16,	1 },
	{ HDX_TM_PT_G7221_32,		"G7221_32K",	32, 80,	20,	16,	1 },
	{ HDX_TM_PT_G728,		"G728",		16, 5,	2,	8,	1 },
	{ HDX_TM_PT_G729A,		"G729",		8,	10,	10,	8,	1 },
	{ HDX_TM_PT_G7221C_24,		"G7221C_24K",	24, 60,	20,	32,	1 },
	{ HDX_TM_PT_G7221C_32,		"G7221C_32K",	32, 80,	20,	32,	1 },
	{ HDX_TM_PT_G7221C_48,		"G7221C_48K",	48, 120,	20,	32,	1 },
	{ HDX_TM_PT_SIREN_24,		"Siren14_24K",	24, 60,	20,	32,	1 },
	{ HDX_TM_PT_SIREN_32,		"Siren14_32K",	32, 80,	20,	32,	1 },
	{ HDX_TM_PT_SIREN_48,		"Siren14_48K",	48, 120,	20,	32,	1 },
	{ HDX_TM_PT_SIREN22_32,		"Siren22_32K",	32, 80,	20,	48,	1 },
	{ HDX_TM_PT_SIREN22_48,		"Siren22_48K",	48, 120,	20,	48,	1 },
	{ HDX_TM_PT_SIREN22_64,		"Siren22_64K",	64, 160,	20,	48,	1 },
	{ HDX_TM_PT_G722,		"G722_64K",	64, 8,	1,	16,	1 },
	{ HDX_TM_PT_STEREO_48,		"Stereo_48K",	48, 120,	20,	32,	2 },
	{ HDX_TM_PT_STEREO_64,		"Stereo_64K",	64, 160,	20,	32,	2 },
	{ HDX_TM_PT_STEREO_96,		"Stereo_96K",	96, 240,	20,	32,	2 },
	{ HDX_TM_PT_STEREO22_64,		"Stereo22_64K",	64, 160,	20,	48,	2 },
	{ HDX_TM_PT_STEREO22_96,		"Stereo22_96K",	96, 240,	20,	48,	2 },
	{ HDX_TM_PT_STEREO22_128,	"Stereo22_128K",	128, 320,	20,	48,	2 },
	{ HDX_TM_PT_SIREN_LPR,		"SirenLPR",	128, 320,	20,	48,	2 },
	{ HDX_TM_PT_AAC_LD,		"AAC-LD-hbr",	64, 80,	10,	48,	1 },
};

#define HDX_TM_PKT_DESC_LEN	0xb4	/* sizeof(PacketDescT) */
#define HDX_TM_TX_QUEUE_MAX	(16 * 1024)	/* the high-water mark of read() */
#define HDX_TM_DATA_MAX		TM1700_DATA_MAX	/* the longest Input message */

/* the character device */
static struct class *hdx_tm_class;
static int hdx_tm_next_instance;	/* the N of /dev/hdx_tmN */
static int hdx_tm_chips;		/* the chips with the class open */

/*
 * The character device of one chip: the cdev (the ti_davinci_hd pattern: the
 * cdev is added before the node, so there is never a node without a cdev
 * behind it) and the chip it serves.
 */
struct hdx_tm_cdev {
	struct cdev cdev;
	struct device *node;	/* the /dev/hdx_tmN node (device_create) */
	struct hdx_tm *chip;
};

/* -------------------------------------------------------------------- */
/* the RPC of the codec chain                                            */

/*
 * hdx_tm_codec_api - an ApiReceive of the AudioSubsys with six arguments
 *
 * The proxy format of AudioSubsys.ApiReceive is "%d %d %d %d %d %d" =
 * <index> <arg0> <arg1> <arg2> <arg3> <arg4> [re/out/avc-audio/audio1.c:3396
 * (AudSysApiReceiveProxyClient); proxytables-audio.txt:8].  The answer is
 * "<eErrorT> <resto>" [audio1.c:3397-3399; doc 32 §3.1].
 *
 * :param chip: the chip
 * :type chip: struct hdx_tm
 * :param idx: the AudProxyAPIIndexT (the e* of the API)
 * :type idx: int
 * :param a0..a4: the five arguments of the API
 * :type a0..a4: int
 * :returns: 0 on eErrorT == 0, the eErrorT (negative) otherwise
 * :rtype: int
 */
static int hdx_tm_codec_api(struct hdx_tm *chip, int idx,
			    int a0, int a1, int a2, int a3, int a4)
{
	/* tm1700_call() already parses the eErrorT (res gets only the rest) */
	int err = tm1700_call(chip->tm, 0, chip->as_handle, "ApiReceive", NULL, 0,
			"%d %d %d %d %d %d", idx, a0, a1, a2, a3, a4);

	return err > 0 ? -EIO : err;
}

/*
 * hdx_tm_codec_defer_dec - DeferAudioDecoderInit of the ACMpnx
 *
 * "DeferAudioDecoderInit <codecType> <chanID> <flag>" [re/out/avc-audio/
 * audio1.c:4785 (DeferAudioDecoderInitProxyClient); proxytables-audio.txt:14].
 * The factory sets the decoder <chanID> with the payload and a flag, and
 * releases it with kCapUndefined (-1) and flag 0 [audio1.c:1529, 1838].
 *
 * :param chip: the chip
 * :type chip: struct hdx_tm
 * :param payload: the ePayloadT (HDX_TM_PT_*), or HDX_TM_PT_UNDEF to release
 * :type payload: int
 * :param idx: the decoder slot (0..4)
 * :type idx: u32
 * :param flag: the flag of the factory (0 here: no lip-sync / POTS)
 * :type flag: int
 * :returns: 0 on eErrorT == 0, the eErrorT (negative) otherwise
 * :rtype: int
 */
static int hdx_tm_codec_defer_dec(struct hdx_tm *chip, int payload, u32 idx, int flag)
{
	/* tm1700_call() already parses the eErrorT (res gets only the rest) */
	int err = tm1700_call(chip->tm, 0, chip->acm_handle, "DeferAudioDecoderInit",
			NULL, 0, "%d %d %d", payload, idx, flag);

	return err > 0 ? -EIO : err;
}

/*
 * hdx_tm_codec_defer_enc - DeferAudioEncoderInit of the ACMpnx
 *
 * "DeferAudioEncoderInit <codecType> <rate> <stereo> <chanID>" [re/out/
 * avc-audio/audio1.c:4840 (DeferAudioEncoderInitProxyClient);
 * proxytables-audio.txt:13].  The factory calls it with the payload, the bit
 * rate of the codec table, the stereo flag (channels == 2) and the slot
 * [audio1.c:2081].
 *
 * :param chip: the chip
 * :type chip: struct hdx_tm
 * :param payload: the ePayloadT (HDX_TM_PT_*)
 * :type payload: int
 * :param rate: the bit rate in kbit/s (from the codec table)
 * :type rate: int
 * :param stereo: 1 if the codec is stereo (channels == 2), else 0
 * :type stereo: int
 * :param idx: the encoder slot (0..4)
 * :type idx: u32
 * :returns: 0 on eErrorT == 0, the eErrorT (negative) otherwise
 * :rtype: int
 */
static int hdx_tm_codec_defer_enc(struct hdx_tm *chip, int payload, int rate,
				  int stereo, u32 idx)
{
	/* tm1700_call() already parses the eErrorT (res gets only the rest) */
	int err = tm1700_call(chip->tm, 0, chip->acm_handle, "DeferAudioEncoderInit",
			NULL, 0, "%d %d %d %d", payload, rate, stereo, idx);

	return err > 0 ? -EIO : err;
}

/*
 * hdx_tm_codec_arm - open the dec/enc pair of a channel
 *
 * The factory sequence that arms a codec pair for the data flow
 * [re/out/avc-audio/audio1.c]:
 *
 *  1. DeferAudioDecoderInit(payload, decIdx, flag)  [audio1.c:1838]
 *  2. DeferAudioEncoderInit(payload, rate, stereo, encIdx) [audio1.c:2081]
 *  3. ApiReceive(eMWMInputSubChanAllocAndSetup, payload, flag, decIdx,
 *     mode, position) [audio1.c:1868]
 *  4. ApiReceive(eMWMOutputSubChanAllocAndSetup, payload, flag, encIdx,
 *     mode, position) [audio1.c:2129]
 *  5. ApiReceive(eGroupCodec, decIdx, encIdx, 0, 0, 0) [audio1.c:2211]
 *  6. ACMpnx.AudioCodecApiCallIn(6, decIdx, encIdx, 0, 0, 0) [audio1.c:2243]
 *
 * The "mode" and "position" come from the call signaling in the factory and
 * are not traced; the driver uses 0 (the plain passthrough, no POTS / no
 * lip-sync).
 *
 * :param c: the channel, with the payload selected and the slots allocated
 * :type c: struct hdx_tm_codec
 * :returns: 0 on success, a negative errno otherwise
 * :rtype: int
 */
static int hdx_tm_codec_arm(struct hdx_tm_codec *c)
{
	struct hdx_tm *chip = c->chip;
	const struct hdx_tm_codec_map *m;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(hdx_tm_codec_maps); i++)
		if (hdx_tm_codec_maps[i].payload == c->payload) {
			m = &hdx_tm_codec_maps[i];
			break;
		}
	else
		return -EINVAL;

	ret = hdx_tm_codec_defer_dec(chip, c->payload, c->dec_idx, 0);
	if (ret)
		return ret;
	ret = hdx_tm_codec_defer_enc(chip, c->payload, m->bit_rate,
				     m->channels == 2, c->enc_idx);
	if (ret) {
		hdx_tm_codec_defer_dec(chip, HDX_TM_PT_UNDEF, c->dec_idx, 0);
		return ret;
	}
	/* eMWMInputSubChanAllocAndSetup = 1 [dwarf1.txt:1] */
	ret = hdx_tm_codec_api(chip, AS_MWM_INPUT_SETUP, c->payload, 0,
			       c->dec_idx, 0, 0);
	if (ret)
		goto err_dec;
	/* eMWMOutputSubChanAllocAndSetup = 0 [dwarf1.txt:1] */
	ret = hdx_tm_codec_api(chip, AS_MWM_OUTPUT_SETUP, c->payload, 0,
			       c->enc_idx, 0, 0);
	if (ret)
		goto err_dec;
	/* eGroupCodec = 6 [dwarf1.txt:1] */
	ret = hdx_tm_codec_api(chip, AS_GROUP_CODEC, c->dec_idx, c->enc_idx,
			       0, 0, 0);
	if (ret)
		goto err_dec;
	/* ACMpnx.AudioCodecApiCallIn(funcID 6 = the group) [audio1.c:2243] */
	ret = tm1700_call(chip->tm, 0, chip->acm_handle, "AudioCodecApiCallIn",
			  NULL, 0, "%d %d %d %d %d %d",
			  HDX_TM_CODEC_FUNC_GROUP, c->dec_idx, c->enc_idx, 0, 0, 0);
	if (ret)
		goto err_dec;
	c->chain_open = true;
	return 0;
err_dec:
	hdx_tm_codec_defer_dec(chip, HDX_TM_PT_UNDEF, c->dec_idx, 0);
	return ret;
}

/*
 * hdx_tm_codec_disarm - release the dec/enc pair of a channel
 *
 * The factory release [re/out/avc-audio/audio1.c]:
 *
 *  - decoder: DeferAudioDecoderInit(kCapUndefined, idx, 0)
 *    [audio1.c:1529] + ApiReceive(eDecoderReleaseAndSetAudioState, idx, 0,
 *    0, 0, 0) [audio1.c:1531];
 *  - encoder: ApiReceive(eEncoderReleaseAndSetAudioState, idx, 0, 0, 0, 0)
 *    [audio1.c:1608].
 *
 * eDecoderReleaseAndSetAudioState = 3, eEncoderReleaseAndSetAudioState = 2
 * [dwarf1.txt:1].
 *
 * :param c: the channel
 * :type c: struct hdx_tm_codec
 */
static void hdx_tm_codec_disarm(struct hdx_tm_codec *c)
{
	struct hdx_tm *chip = c->chip;

	if (!c->chain_open)
		return;
	c->chain_open = false;
	hdx_tm_codec_api(chip, AS_ENCODER_RELEASE, c->enc_idx, 0, 0, 0, 0);
	hdx_tm_codec_defer_dec(chip, HDX_TM_PT_UNDEF, c->dec_idx, 0);
	hdx_tm_codec_api(chip, AS_DECODER_RELEASE, c->dec_idx, 0, 0, 0, 0);
}

/*
 * hdx_tm_codec_mute_rpc - eMuteCodec of the AudioSubsys
 *
 * "ApiReceive(eMuteCodec, chanIdx, mute, isDec, 0, 0)" [re/out/avc-audio/
 * audio1.c:2667 (AudioManMuteCodec); dwarf1.txt:1 (eMuteCodec = 37)].  The
 * factory mutes the decoder (isDec = 1) or the encoder (isDec = 0) by its
 * proxy data channel index.
 *
 * :param c: the channel
 * :type c: struct hdx_tm_codec
 * :param which: 0 = the encoder, 1 = the decoder
 * :type which: int
 * :param mute: 1 to mute, 0 to unmute
 * :type mute: int
 * :returns: 0 on eErrorT == 0, the eErrorT (negative) otherwise
 * :rtype: int
 */
static int hdx_tm_codec_mute_rpc(struct hdx_tm_codec *c, int which, int mute)
{
	int idx = which ? (int)c->dec_idx : (int)c->enc_idx;

	return hdx_tm_codec_api(c->chip, AS_MUTE_CODEC, idx, mute, which, 0, 0);
}

/* -------------------------------------------------------------------- */
/* the RX: the encoded frames to the decoder                             */

/*
 * hdx_tm_codec_send_frame - one encoded frame to the ASDIn of the decoder
 *
 * The "Input" data message of mode 1, the same layout the WavPlayer path
 * uses [snd-hdx-trimedia.c hdx_tm_send_buf; doc 32 §2]: a 0x40 byte ASCII
 * header (tm1700_send_input), a PacketDescT in big-endian (the DSP swaps it
 * because it comes from the host) and the frame inline.  The descriptor
 * follows the WavPlayer's: bufDescLen = 0xb4, refCount 1, pData/ptr with no
 * header space (the encoded frame has no PCM header), len = the frame size,
 * pDstProxyBuf mode 1 (0xffffffff) [snd-hdx-trimedia.c:289-301].
 *
 * :param c: the channel, with the chain armed
 * :type c: struct hdx_tm_codec
 * :param frame: the encoded frame
 * :type frame: const void *
 * :param len: the size of the frame (bytes_per_frame of the codec)
 * :type len: size_t
 * :returns: 0 on success, a negative errno otherwise
 * :rtype: int
 */
static int hdx_tm_codec_send_frame(struct hdx_tm_codec *c, const void *frame,
				   size_t len)
{
	struct hdx_tm *chip = c->chip;
	__be32 d[HDX_TM_PKT_DESC_LEN / 4] = { 0 };
	u32 pdata = chip->as_cookie + 0x100;

	d[0x08 / 4] = cpu_to_be32(HDX_TM_PKT_DESC_LEN << 16 | 1); /* bufDescLen, refCount */
	d[0x0c / 4] = cpu_to_be32(chip->as_cookie);		/* pOwner */
	d[0x10 / 4] = cpu_to_be32(pdata);			/* pData */
	d[0x14 / 4] = cpu_to_be32(HDX_TM_PKT_DESC_LEN);		/* dataLen */
	d[0x18 / 4] = cpu_to_be32(pdata);			/* ptr (no header space) */
	d[0x1c / 4] = cpu_to_be32(len);			/* len */
	d[0x24 / 4] = cpu_to_be32(0);			/* headerSpace 0, srcProcNum 0 */
	d[0x30 / 4] = cpu_to_be32(0xffffffff);		/* pDstProxyBuf: mode 1 */
	d[0x34 / 4] = cpu_to_be32(chip->as_cookie);		/* pProxyOwner */
	d[0x38 / 4] = cpu_to_be32((u32)ktime_to_ms(ktime_get())); /* timeSent */

	return tm1700_send_input(chip->tm, chip->asd_in[c->dec_idx], d,
				 sizeof(d), frame, len);
}

/*
 * hdx_tm_codec_write - write() of /dev/hdx_tmN: encoded frames to the decoder
 *
 * Copies the encoded frames from userspace and sends each one to the ASDIn
 * of the decoder.  The write is checked against the frame size of the
 * selected codec (the codec table); a partial frame at the end is accepted
 * and the rest is dropped (the caller should write whole frames).
 *
 * :param filp: the open file
 * :type filp: struct file *
 * :param ubuf: the userspace buffer of the encoded frames
 * :type ubuf: const char __user *
 * :param count: the number of bytes
 * :type count: size_t
 * :param ppos: ignored (the stream has no position)
 * :type ppos: loff_t *
 * :returns: the number of bytes accepted, or a negative errno
 * :rtype: ssize_t
 */
static ssize_t hdx_tm_codec_write(struct file *filp, const char __user *ubuf,
				  size_t count, loff_t *ppos)
{
	struct hdx_tm_codec *c = filp->private_data;
	const struct hdx_tm_codec_map *m;
	size_t fpf, done = 0;
	void *frame;
	int i;

	if (!c->chain_open)
		return -ENXIO;
	for (i = 0; i < ARRAY_SIZE(hdx_tm_codec_maps); i++)
		if (hdx_tm_codec_maps[i].payload == c->payload) {
			m = &hdx_tm_codec_maps[i];
			break;
		}
	else
		return -ENXIO;
	fpf = m->bytes_per_frame;
	if (!fpf || count < fpf)
		return -EINVAL;

	frame = kmalloc(fpf, GFP_KERNEL);
	if (!frame)
		return -ENOMEM;
	mutex_lock(&c->chip->lock);
	while (count >= fpf) {
		if (copy_from_user(frame, ubuf + done, fpf)) {
			mutex_unlock(&c->chip->lock);
			kfree(frame);
			return -EFAULT;
		}
		if (hdx_tm_codec_send_frame(c, frame, fpf)) {
			mutex_unlock(&c->chip->lock);
			kfree(frame);
			return done ? (ssize_t)done : -EIO;
		}
		done += fpf;
		count -= fpf;
	}
	mutex_unlock(&c->chip->lock);
	kfree(frame);
	return done;
}

/* -------------------------------------------------------------------- */
/* the TX: the encoded frames of the encoder                             */

/*
 * One encoded frame of the encoder queued for read().  The queue is a plain
 * linked list guarded by the tx_lock of the channel; the total bytes are
 * bounded by HDX_TM_TX_QUEUE_MAX so a slow reader cannot exhaust memory.
 */
struct hdx_tm_tx_frame {
	struct list_head node;
	size_t len;
	u8 frame[0];
};

/*
 * hdx_tm_codec_tx_push - queue an encoded frame of the encoder for read()
 *
 * Called by the input callback (the poll workqueue of tm1700).  Duplicates
 * the frame and wakes a blocked read().  Drops the frame (and counts an
 * overrun) if the queue is full, so the DSP is never blocked by the host.
 *
 * :param c: the channel
 * :type c: struct hdx_tm_codec
 * :param data: the encoded frame
 * :type data: const void *
 * :param len: the length of the frame
 * :type len: size_t
 */
static void hdx_tm_codec_tx_push(struct hdx_tm_codec *c, const void *data, size_t len)
{
	struct hdx_tm_tx_frame *f;
	unsigned long flags;

	if (!len || len > HDX_TM_DATA_MAX)
		return;
	f = kmalloc(sizeof(*f) + len, GFP_KERNEL);
	if (!f)
		return;
	f->len = len;
	memcpy(f->frame, data, len);
	spin_lock_irqsave(&c->tx_lock, flags);
	if (c->tx_bytes + len > HDX_TM_TX_QUEUE_MAX) {
		spin_unlock_irqrestore(&c->tx_lock, flags);
		kfree(f);
		return;
	}
	list_add_tail(&f->node, &c->tx_head);
	c->tx_bytes += len;
	spin_unlock_irqrestore(&c->tx_lock, flags);
	wake_up_interruptible(&c->tx_wait);
}

/*
 * hdx_tm_codec_tx_input - the input callback of an ASDOut[slot] cookie
 *
 * The DSP sends the encoded frames of the encoder of @slot to this callback
 * ("CALL Input <cookie>", mode 1) [doc 32 §8; tm1700_rproc.c tm_rx_data_msg].
 * It looks up the open channel of the slot and queues the frame.
 *
 * :param priv: the TX slot (struct hdx_tm_codec_tx)
 * :type priv: void *
 * :param desc: the BufT/PacketDescT the DSP sent (little-endian)
 * :type desc: const void *
 * :param desc_len: the length of @desc
 * :type desc_len: size_t
 * :param data: the encoded frame, from pData on
 * :type data: const void *
 * :param len: the length of @data
 * :type len: size_t
 */
void hdx_tm_codec_tx_input(void *priv, const void *desc, size_t desc_len,
			   const void *data, size_t len)
{
	struct hdx_tm_codec_tx *tx = priv;
	struct hdx_tm_codec *c = READ_ONCE(tx->chan);

	if (c)
		hdx_tm_codec_tx_push(c, data, len);
}

/*
 * hdx_tm_codec_read - read() of /dev/hdx_tmN: encoded frames of the encoder
 *
 * Blocks until the encoder queues frames (or the file is closed).  Copies
 * the queued frames to userspace, whole frames at a time (the frame size of
 * the selected codec).
 *
 * :param filp: the open file
 * :type filp: struct file *
 * :param kbuf: the userspace buffer
 * :type kbuf: char __user *
 * :param count: the number of bytes wanted
 * :type count: size_t
 * :param ppos: ignored
 * :type ppos: loff_t *
 * :returns: the number of bytes read, 0 on close, or a negative errno
 * :rtype: ssize_t
 */
static ssize_t hdx_tm_codec_read(struct file *filp, char __user *kbuf,
				 size_t count, loff_t *ppos)
{
	struct hdx_tm_codec *c = filp->private_data;
	size_t done = 0;

	if (!c->chain_open)
		return -ENXIO;
	if (!count)
		return 0;
	if (wait_event_interruptible(c->tx_wait,
				     c->tx_bytes > 0 || !c->chain_open))
		return -ERESTARTSYS;
	if (!c->chain_open)
		return 0;

	/* drain the queued frames, whole frames at a time */
	while (done < count) {
		unsigned long flags;
		struct hdx_tm_tx_frame *f;
		size_t len;

		spin_lock_irqsave(&c->tx_lock, flags);
		if (list_empty(&c->tx_head)) {
			spin_unlock_irqrestore(&c->tx_lock, flags);
			break;
		}
		f = list_first_entry(&c->tx_head, struct hdx_tm_tx_frame, node);
		len = f->len;
		if (len > count - done) {
			/* the buffer is too small for the next frame */
			spin_unlock_irqrestore(&c->tx_lock, flags);
			break;
		}
		list_del_init(&f->node);
		c->tx_bytes -= len;
		spin_unlock_irqrestore(&c->tx_lock, flags);

		if (copy_to_user(kbuf + done, f->frame, len)) {
			/* put the frame back at the head and report */
			spin_lock_irqsave(&c->tx_lock, flags);
			list_add(&f->node, &c->tx_head);
			c->tx_bytes += len;
			spin_unlock_irqrestore(&c->tx_lock, flags);
			kfree(f);
			return done ? (ssize_t)done : -EFAULT;
		}
		kfree(f);
		done += len;
	}
	return done ? (ssize_t)done : -EINVAL;
}

/* -------------------------------------------------------------------- */
/* the character device: open / release / poll / ioctl                   */

/*
 * hdx_tm_codec_open - open() of /dev/hdx_tmN
 *
 * Allocates one codec channel pair of the DSP: a free decoder slot and a
 * free encoder slot (the DSP has 5 of each [dwarf1.txt:30]).  The chain is
 * not armed yet: the caller selects the codec with the ioctl and the
 * dec/enc pair is opened then.
 *
 * :param inode: the inode of the device
 * :type inode: struct inode *
 * :param filp: the file
 * :type filp: struct file *
 * :returns: 0 on success, -ENFILE if there is no free slot, -ENOMEM
 * :rtype: int
 */
static int hdx_tm_codec_open(struct inode *inode, struct file *filp)
{
	struct hdx_tm_cdev *cd = container_of(inode->i_cdev, struct hdx_tm_cdev, cdev);
	struct hdx_tm *chip = cd->chip;
	struct hdx_tm_codec *c;
	int i, ret;

	c = kzalloc(sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->chip = chip;
	c->inode = inode;
	c->payload = -1;
	INIT_LIST_HEAD(&c->tx_head);
	spin_lock_init(&c->tx_lock);
	init_waitqueue_head(&c->tx_wait);

	mutex_lock(&chip->lock);
	ret = -ENFILE;
	for (i = 0; i < HDX_TM_NUM_CODECS; i++) {
		if (!chip->dec_used[i] && !chip->enc_used[i]) {
			/*
			 * The decoder i and the encoder i are the pair the
			 * factory groups (eGroupCodec(decIdx, encIdx)); the
			 * encoder of the slot i feeds ASDOut[i], so its
			 * cookie input callback is pointed at this channel.
			 */
			chip->dec_used[i] = chip->enc_used[i] = true;
			c->dec_idx = c->enc_idx = i;
			WRITE_ONCE(chip->tx[i].chan, c);
			ret = 0;
			break;
		}
	}
	if (!ret)
		filp->private_data = c;
	else
		kfree(c);
	mutex_unlock(&chip->lock);
	return ret;
}

/*
 * hdx_tm_codec_release - release() of /dev/hdx_tmN
 *
 * Releases the dec/enc pair of the channel: the factory release RPCs
 * (hdx_tm_codec_disarm), the slots back to the pool, and the input callback
 * pointed at NULL so the encoder of the slot can keep sending (the frames
 * are dropped while no channel is open).  The queued frames are dropped and
 * a blocked read() wakes up with 0.
 *
 * :param inode: the inode of the device
 * :type inode: struct inode *
 * :param filp: the file
 * :returns: 0
 * :rtype: int
 */
static int hdx_tm_codec_release(struct inode *inode, struct file *filp)
{
	struct hdx_tm_codec *c = filp->private_data;
	struct hdx_tm *chip = c->chip;
	struct hdx_tm_tx_frame *f, *tmp;
	unsigned long flags;

	mutex_lock(&chip->lock);
	hdx_tm_codec_disarm(c);
	chip->dec_used[c->dec_idx] = false;
	chip->enc_used[c->enc_idx] = false;
	WRITE_ONCE(chip->tx[c->enc_idx].chan, NULL);
	mutex_unlock(&chip->lock);

	/* steal the queue and free the frames outside the lock */
	LIST_HEAD(free);
	spin_lock_irqsave(&c->tx_lock, flags);
	list_splice_init(&c->tx_head, &free);
	c->tx_bytes = 0;
	spin_unlock_irqrestore(&c->tx_lock, flags);
	list_for_each_entry_safe(f, tmp, &free, node)
		kfree(f);
	wake_up_interruptible(&c->tx_wait);
	kfree(c);
	return 0;
}

/*
 * hdx_tm_codec_poll - poll() of /dev/hdx_tmN
 *
 * POLLIN when the encoder has queued encoded frames (read() would not
 * block), POLLOUT while the chain is armed (write() would not block),
 * POLLHUP when the chain is not armed (the device is still open but the
 * codec has not been selected or was released).
 *
 * :param filp: the open file
 * :type filp: struct file *
 * :param wait: the poll table
 * :type wait: poll_table *
 * :returns: the mask
 * :rtype: __poll_t
 */
static __poll_t hdx_tm_codec_poll(struct file *filp, poll_table *wait)
{
	struct hdx_tm_codec *c = filp->private_data;
	__poll_t mask = 0;

	poll_wait(filp, &c->tx_wait, wait);
	if (c->tx_bytes)
		mask |= EPOLLIN | EPOLLRDNORM;
	if (c->chain_open)
		mask |= EPOLLOUT | EPOLLWRNORM;
	if (!c->chain_open)
		mask |= EPOLLHUP;
	return mask;
}

/*
 * hdx_tm_codec_ioctl - ioctl() of /dev/hdx_tmN
 *
 *  - HDX_TM_IOC_SELECT (int payload): selects the codec (the ePayloadT of
 *    the 25-entry table) and arms the dec/enc pair (hdx_tm_codec_arm).
 *    If the chain is already armed with another payload, it is released
 *    first and re-armed; the same payload is a no-op.
 *  - HDX_TM_IOC_MUTE (int bitmask): mutes or unmutes the decoder (bit 0)
 *    and/or the encoder (bit 1) with eMuteCodec, only the bits that change.
 *
 * :param filp: the open file
 * :type filp: struct file *
 * :param cmd: the ioctl
 * :type cmd: unsigned int
 * :param arg: the pointer to the int in userspace
 * :type arg: unsigned long
 * :returns: 0 on success, a negative errno otherwise (-ENOTTY for the rest)
 * :rtype: long
 */
static long hdx_tm_codec_ioctl(struct file *filp, unsigned int cmd,
			       unsigned long arg)
{
	struct hdx_tm_codec *c = filp->private_data;
	int val, ret;

	switch (cmd) {
	case HDX_TM_IOC_SELECT:
		if (get_user(val, (int __user *)arg))
			return -EFAULT;
		if (val < 0 || val >= (int)ARRAY_SIZE(hdx_tm_codec_maps))
			return -EINVAL;
		mutex_lock(&c->chip->lock);
		if (c->chain_open && c->payload == val) {
			mutex_unlock(&c->chip->lock);
			return 0;
		}
		if (c->chain_open)
			hdx_tm_codec_disarm(c);
		c->payload = val;
		ret = hdx_tm_codec_arm(c);
		mutex_unlock(&c->chip->lock);
		return ret;
	case HDX_TM_IOC_MUTE:
		if (get_user(val, (int __user *)arg))
			return -EFAULT;
		if (val < 0 || val > 3)
			return -EINVAL;
		if (!c->chain_open)
			return -ENXIO;
		mutex_lock(&c->chip->lock);
		ret = 0;
		if ((c->muted ^ val) & 1) {	/* the decoder (isDec = 1) */
			ret = hdx_tm_codec_mute_rpc(c, 1, val & 1);
			if (!ret)
				c->muted ^= 1;
		}
		if (!ret && ((c->muted ^ val) & 2)) {	/* the encoder */
			ret = hdx_tm_codec_mute_rpc(c, 0, (val >> 1) & 1);
			if (!ret)
				c->muted ^= 2;
		}
		mutex_unlock(&c->chip->lock);
		return ret;
	}
	return -ENOTTY;
}

static const struct file_operations hdx_tm_codec_fops = {
	.owner = THIS_MODULE,
	.open = hdx_tm_codec_open,
	.release = hdx_tm_codec_release,
	.read = hdx_tm_codec_read,
	.write = hdx_tm_codec_write,
	.poll = hdx_tm_codec_poll,
	.unlocked_ioctl = hdx_tm_codec_ioctl,
	.llseek = noop_llseek,
};

/* -------------------------------------------------------------------- */
/* the probe / remove of the character device                            */

int hdx_tm_codec_probe(struct hdx_tm *chip, struct device *dev)
{
	struct hdx_tm_cdev *cd;
	int ret;

	if (!hdx_tm_class) {
		hdx_tm_class = class_create("hdx_tm");
		if (IS_ERR(hdx_tm_class))
			return PTR_ERR(hdx_tm_class);
	}
	chip->tm_class = hdx_tm_class;
	chip->tm_instance = hdx_tm_next_instance++;

	cd = kzalloc(sizeof(*cd), GFP_KERNEL);
	if (!cd)
		return -ENOMEM;
	cd->chip = chip;
	chip->cd = cd;

	ret = alloc_chrdev_region(&chip->tm_devt, 0, 1, "hdx_tm");
	if (ret)
		goto err_cd;
	cdev_init(&cd->cdev, &hdx_tm_codec_fops);
	cd->cdev.owner = THIS_MODULE;
	ret = cdev_add(&cd->cdev, chip->tm_devt, 1);
	if (ret)
		goto err_devt;
	cd->node = device_create(hdx_tm_class, dev, chip->tm_devt, NULL,
				 "hdx_tm%d", chip->tm_instance);
	if (IS_ERR(cd->node)) {
		ret = PTR_ERR(cd->node);
		cd->node = NULL;
		goto err_cdev;
	}
	hdx_tm_chips++;
	return 0;
err_cdev:
	cdev_del(&cd->cdev);
err_devt:
	unregister_chrdev_region(chip->tm_devt, 1);
	chip->tm_devt = 0;
err_cd:
	kfree(cd);
	chip->cd = NULL;
	return ret;
}

void hdx_tm_codec_remove(struct hdx_tm *chip)
{
	struct hdx_tm_cdev *cd = chip->cd;

	if (!cd)
		return;
	if (cd->node)
		device_destroy(hdx_tm_class, chip->tm_devt);
	cdev_del(&cd->cdev);
	unregister_chrdev_region(chip->tm_devt, 1);
	chip->tm_devt = 0;
	kfree(cd);
	chip->cd = NULL;
	chip->tm_class = NULL;
	if (--hdx_tm_chips == 0) {
		class_destroy(hdx_tm_class);
		hdx_tm_class = NULL;
	}
}

MODULE_DESCRIPTION("the codec path of the HDX TriMedia audio: /dev/hdx_tmN");
MODULE_LICENSE("GPL");
