// SPDX-License-Identifier: GPL-2.0
/*
 * The mic path of the HDX TriMedia audio: a character device
 * (/dev/hdx_tm_micN, class "hdx_tm") with two facilities [doc 32 §8]:
 *
 *  1. MicQuery: an ioctl that asks the AudioSubsys of the DSP the state of
 *     a mic ("MicQuery <micNum>").  The answer is not the RPC response but
 *     an asynchronous CallCallbacks event (eMicStateChangeNotify = 10000),
 *     which the main file already emits as a MIC_STATE uevent — so the
 *     ioctl only triggers the query and returns the eErrorT of the RPC;
 *  2. the IPS tap: an ioctl that arms or disarms the debug tap of the DSP
 *     (ApiReceive(eSetIPSFlag, 1|0)) and a read()/poll() that delivers the
 *     raw PCM buffers the DSP sends to the AMIPS channel of the host.
 *
 * The RPC sequence follows the factory software (avc) [re/out/avc-audio/
 * audio1.c, dwarf1.txt, proxytables-audio.txt; doc 32 §8]:
 *
 *  - the query:  "MicQuery <micNum>" on the AudioSubsys handle
 *    [audio1.c:3504 (AudSysMicQueryProxyClient); proxytables-audio.txt:9];
 *  - the tap:    ApiReceive(eSetIPSFlag, 1, 0, 0, 0, 0) arms it
 *    [audio1.c:3238-3239] and ApiReceive(eSetIPSFlag, 0, 0, 0, 0, 0)
 *    disarms it [audio1.c:4955-4957]; eSetIPSFlag = 5 [dwarf1.txt:1];
 *  - the data:   the DSP sends "CALL Input <cookie>" buffers of
 *    "[u16 LE flow#][samples]" (<= 0x1400 B) to the AMIPS channel of the
 *    host [audio1.c:1327-1380 (AudioIPSInput); doc 32 §8.2].
 *
 * The probe does what AudioManModInit does: it clones AudioIPSOut on the
 * DSP, AddOutput() to the host channel (gAudio.AudManIPSChan, created in
 * AudioManVarInit [audio1.c:2854-2856], here the AMIPS cookie) and opens
 * it [audio1.c:2586-2592].
 *
 * HIPÓTESIS (the tap): doc 32 §8 says the signaling and the frequency of
 * the tap are not yet validated on hardware — which of the 16 flows carry
 * what, at which sample rate, is unknown.  The driver delivers the buffers
 * as they arrive; the measurement is left to the userspace consumer.
 */

#include <linux/cdev.h>
#include <linux/fs.h>
#include <linux/ioctl.h>
#include <linux/module.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/wait.h>

#include <sound/core.h>
#include <sound/pcm.h>

#include <uapi/linux/hdx_tm.h>

#include "snd-hdx-trimedia.h"

#define HDX_TM_TAP_QUEUE_MAX	(16 * 1024)	/* the high-water mark of read() */
#define HDX_TM_CAP_STAGE	(TM1700_DATA_MAX / 2)	/* samples of one flow buffer */
#define HDX_TM_CAP_RATE		48000	/* HIPÓTESIS on hardware (doc 33f §5) */

/*
 * The flows of the tap the ALSA capture takes as L and R.  In the QEMU
 * model flows 0/1 are the loudspeaker mix; on the real DSP which flow
 * carries what is still to be measured [doc 32 §8, 33f §5].
 */
static unsigned int cap_flow_l;
module_param(cap_flow_l, uint, 0644);
MODULE_PARM_DESC(cap_flow_l, "Flow of the IPS tap for the left channel of capture subdevice 0");
static unsigned int cap_flow_r = 1;
module_param(cap_flow_r, uint, 0644);
MODULE_PARM_DESC(cap_flow_r, "Flow of the IPS tap for the right channel of capture subdevice 0");

/*
 * What the tap carries.  On the real DSP the flows of AudioIPSOut are the
 * "capture IDs" of its audio probes, in the order they were added: the tap
 * sends nothing until the shell arms some ("aprobe testpoint probe <n>",
 * "aprobe capmode on"; "aprobe testpoint list" names them).  By default
 * four stereo pairs, one per capture PCM device (flows 2k, 2k + 1):
 *   0  VCR/DVD out L/R (6/7): the near-end send mix (the mics after the
 *      canceller and the mute, plus the test tone), without the WavPlayers
 *      (the remote guests): what goes to the far end;
 *   1  Line In L/R (8/9): measured 2026-11-24, the RCA pair of the panel
 *      (a laptop's headphone output there: Line In, not LapTop);
 *   2  VCR/DVD in L/R (4/5);
 *   3  LapTop L/R (2/3): the PC audio input next to the DVI-I (INFERIDO:
 *      the minijack; the "mediain" meter), for the DVI input stream
 *      (docs/arquitectura/18 §2).  Appended last so the flows of the
 *      others do not move.
 * Measured on the HDX 7000 (2026-10-29): 48 kHz, 50 buffers of 960 samples
 * a second per flow.
 *
 * Each source has several capture subdevices that all get the same flows
 * (the driver copies each tap buffer to every one that runs): several
 * programs record the same source at once (hdx-mediad, which does not go
 * through alsa-lib, and arecord), with no dsnoop and no CPU of its own.
 */
#define HDX_TM_CAP_SRCS		4
static const char *const hdx_tm_cap_names[HDX_TM_CAP_SRCS] = {
	"Sala (mezcla de envío)", "Line In", "VCR In", "LapTop",
};
static const unsigned int hdx_tm_cap_nsub[HDX_TM_CAP_SRCS] = { 4, 2, 2, 2 };
#define HDX_TM_CAP_SUBS		10	/* the sum of hdx_tm_cap_nsub */
static char *cap_probes = "6,7,8,9,4,5,2,3";
module_param(cap_probes, charp, 0444);
MODULE_PARM_DESC(cap_probes,
		 "Test points of the DSP armed for the tap (aprobe testpoint list), in flow order; empty: none");

/*
 * The private state of the mic path of one chip: the character device
 * (the cdev is added before the node, so there is never a node without a
 * cdev behind it, the ti_davinci_hd pattern) and the queue of the tap
 * buffers, shared by every open of the device.
 */
struct hdx_tm_mic {
	struct hdx_tm *chip;
	struct cdev cdev;
	struct device *node;	/* the /dev/hdx_tm_micN node (device_create) */
	dev_t devt;

	/* the AMIPS channel: the DSP sends the tap buffers to this cookie */
	u32 amips_handle;
	u32 amips_cookie;

	/* the tap buffers queued for read() */
	struct list_head tap_head;
	spinlock_t tap_lock;
	wait_queue_head_t tap_wait;
	unsigned int tap_bytes;		/* the bytes queued */
	bool tap_on;			/* the eSetIPSFlag state */
	bool probes_armed;		/* cap_probes sent to the DSP */
	bool tap_cdev;			/* armed for /dev/hdx_tm_micN */

	/* the ALSA capture of the tap: one subdevice per pair of flows */
	spinlock_t cap_lock;
	unsigned int tap_pcm_users;	/* capture subdevices prepared */
	struct hdx_tm_cap {
		unsigned int src;	/* 0 the room, 1 Line In, 2 VCR In, 3 LapTop */
		struct snd_pcm_substream *ss;
		bool running, prepared;
		snd_pcm_uframes_t ptr;	/* frames written into the buffer */
		snd_pcm_uframes_t period_pos;
		s16 stage[2][HDX_TM_CAP_STAGE];	/* L/R of the current 20 ms */
		unsigned int have[2];
		u64 frames, lost;
	} cap[HDX_TM_CAP_SUBS];
};

/* the flows of the left/right channel of capture source @src */
static unsigned int hdx_tm_cap_flow(unsigned int src, unsigned int ch)
{
	if (src == 0)
		return ch ? cap_flow_r : cap_flow_l;
	return 2 * src + ch;
}

/*
 * One tap buffer queued for read(): the raw bytes of the AMIPS Input
 * message, "[u16 LE flow#][samples]" [re/out/avc-audio/audio1.c:1327-1380].
 * The queue is a plain linked list guarded by the tap_lock of the mic
 * state; the total bytes are bounded by HDX_TM_TAP_QUEUE_MAX so a slow
 * reader cannot exhaust memory.
 */
struct hdx_tm_mic_buf {
	struct list_head node;
	size_t len;
	u8 buf[0];
};

/*
 * The ALSA capture: a tap buffer of flow cap_flow_l or cap_flow_r goes to
 * the stage of its channel; when both channels have samples, the common
 * part is written interleaved into the buffer of the substream and the
 * periods are reported.  The tap buffers of a 20 ms period arrive one
 * flow after the other, so the stage holds at most one buffer per flow.
 */
/* one tap buffer of channel @ch into capture subdevice @c (cap_lock held) */
static struct snd_pcm_substream *hdx_tm_cap_put(struct hdx_tm_cap *c, unsigned int ch,
						 const u8 *data, unsigned int n)
{
	struct snd_pcm_runtime *rt;
	unsigned int i, elapsed = 0;
	__le16 *dst;

	if (!c->ss || !c->running)
		return NULL;
	rt = c->ss->runtime;
	if (c->have[ch]) {
		/* the other flow did not come: drop the stale half */
		c->lost += c->have[ch];
		c->have[ch ^ 1] = 0;
	}
	for (i = 0; i < n; i++)
		c->stage[ch][i] = get_unaligned_le16(data + 2 + 2 * i);
	c->have[ch] = n;
	if (rt->channels == 2 && (!c->have[0] || !c->have[1]))
		return NULL;
	if (rt->channels == 1 && ch != 0)
		return NULL;

	n = rt->channels == 2 ? min(c->have[0], c->have[1]) : c->have[0];
	if (rt->format == SNDRV_PCM_FORMAT_S16_BE) {
		/*
		 * S16_BE: the order of the PowerPC and of RTP L16, so a
		 * program sends the buffer as it is (hdx-mediad, doc 43)
		 */
		__be16 *be = (__be16 *)rt->dma_area;
		snd_pcm_uframes_t pos = c->ptr % rt->buffer_size;

		for (i = 0; i < n; i++) {
			be[pos * rt->channels] = cpu_to_be16(c->stage[0][i]);
			if (rt->channels == 2)
				be[pos * 2 + 1] = cpu_to_be16(c->stage[1][i]);
			if (++pos == rt->buffer_size)
				pos = 0;
		}
	} else {
		dst = (__le16 *)rt->dma_area;	/* S16_LE on a big-endian CPU */
		for (i = 0; i < n; i++) {
			snd_pcm_uframes_t pos = (c->ptr + i) % rt->buffer_size;

			dst[pos * rt->channels] = cpu_to_le16(c->stage[0][i]);
			if (rt->channels == 2)
				dst[pos * 2 + 1] = cpu_to_le16(c->stage[1][i]);
		}
	}
	c->ptr += n;
	c->frames += n;
	c->have[0] = c->have[1] = 0;
	c->period_pos += n;
	while (c->period_pos >= rt->period_size) {
		c->period_pos -= rt->period_size;
		elapsed++;
	}
	return elapsed ? c->ss : NULL;
}

/*
 * The ALSA capture: a tap buffer of a flow goes to the stage of its channel
 * in every running subdevice of its source; when both channels have
 * samples, the common part is written interleaved into the buffer of the
 * substream and the periods are reported.
 */
static void hdx_tm_cap_feed(struct hdx_tm_mic *m, const u8 *data, size_t len)
{
	struct snd_pcm_substream *el[HDX_TM_CAP_SUBS];
	unsigned int flow, ch = 0, n, src, i, nel = 0;
	unsigned long flags;

	if (len < 2)
		return;
	/* the DSP's byte order: AudioIPSInput of avc swaps it to the host's */
	flow = get_unaligned_le16(data);
	for (src = 0; src < HDX_TM_CAP_SRCS; src++) {
		if (hdx_tm_cap_flow(src, 0) == flow) {
			ch = 0;
			break;
		}
		if (hdx_tm_cap_flow(src, 1) == flow) {
			ch = 1;
			break;
		}
	}
	if (src == HDX_TM_CAP_SRCS)
		return;
	n = min_t(size_t, (len - 2) / 2, HDX_TM_CAP_STAGE);

	spin_lock_irqsave(&m->cap_lock, flags);
	for (i = 0; i < HDX_TM_CAP_SUBS; i++) {
		struct snd_pcm_substream *ss;

		if (m->cap[i].src != src)
			continue;
		ss = hdx_tm_cap_put(&m->cap[i], ch, data, n);
		if (ss)
			el[nel++] = ss;
	}
	spin_unlock_irqrestore(&m->cap_lock, flags);
	for (i = 0; i < nel; i++)
		snd_pcm_period_elapsed(el[i]);
}

/*
 * hdx_tm_mic_ips_input - the input callback of the AMIPS channel
 *
 * The DSP sends the tap buffers to this callback ("CALL Input <cookie>")
 * [doc 32 §8.2; tm1700_rproc.c tm_rx_data_msg].  The buffer is
 * "[u16 LE flow#][samples]" (<= 0x1400 B) [re/out/avc-audio/audio1.c:1327-
 * 1380 (AudioIPSInput), which byte-swaps the u16 flow number and stores the
 * rest per flow]; the factory uses the flows for its TCP data streaming
 * (DataStreamingCmd).  The driver queues the whole buffer as it arrives —
 * the flow number is part of the wire format and the reader needs it to
 * demultiplex the up to 16 flows — and wakes a blocked read().  Runs in
 * the context of the tm1700 poll workqueue (process context).
 *
 * HIPÓTESIS: doc 32 §8 says the signaling and the frequency of the tap
 * are not yet validated on hardware.
 *
 * :param priv: the mic state (struct hdx_tm_mic)
 * :type priv: void *
 * :param desc: the BufT/PacketDescT the DSP sent (little-endian)
 * :type desc: const void *
 * :param desc_len: the length of @desc
 * :type desc_len: size_t
 * :param data: the tap buffer "[u16 LE flow#][samples]", from pData on
 * :type data: const void *
 * :param len: the length of @data
 * :type len: size_t
 */
static void hdx_tm_mic_ips_input(void *priv, const void *desc, size_t desc_len,
				 const void *data, size_t len)
{
	struct hdx_tm_mic *m = priv;
	unsigned long flags;
	struct hdx_tm_mic_buf *b;

	if (!len || len > TM1700_DATA_MAX)
		return;
	if (READ_ONCE(m->tap_pcm_users))
		hdx_tm_cap_feed(m, data, len);
	if (!READ_ONCE(m->tap_cdev))
		return;
	b = kmalloc(sizeof(*b) + len, GFP_KERNEL);
	if (!b)
		return;
	b->len = len;
	memcpy(b->buf, data, len);
	spin_lock_irqsave(&m->tap_lock, flags);
	if (m->tap_bytes + len > HDX_TM_TAP_QUEUE_MAX) {
		spin_unlock_irqrestore(&m->tap_lock, flags);
		kfree(b);
		return;
	}
	list_add_tail(&b->node, &m->tap_head);
	m->tap_bytes += len;
	spin_unlock_irqrestore(&m->tap_lock, flags);
	wake_up_interruptible(&m->tap_wait);
}

/*
 * hdx_tm_mic_api - an ApiReceive of the AudioSubsys with six arguments
 *
 * The proxy format of AudioSubsys.ApiReceive is "%d %d %d %d %d %d" =
 * <index> <arg0> <arg1> <arg2> <arg3> <arg4> [re/out/avc-audio/audio1.c
 * (AudSysApiReceiveProxyClient); proxytables-audio.txt:8].  The answer is
 * "<eErrorT> <resto>".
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
static int hdx_tm_mic_api(struct hdx_tm *chip, int idx,
			  int a0, int a1, int a2, int a3, int a4)
{
	/* tm1700_call() already parses the eErrorT (res gets only the rest) */
	int err = tm1700_call(chip->tm, 0, chip->as_handle, "ApiReceive", NULL, 0,
			      "%d %d %d %d %d %d", idx, a0, a1, a2, a3, a4);

	return err > 0 ? -EIO : err;
}

/*
 * hdx_tm_mic_query - the MicQuery RPC of the AudioSubsys
 *
 * "MicQuery <micNum>" on the AudioSubsys handle [re/out/avc-audio/audio1.c:
 * 3504 (AudSysMicQueryProxyClient: ProxyCall(pMod, buf, "MicQuery", "%d",
 * micNum)); proxytables-audio.txt:9 (MicQuery, off=0xe8)].  The factory
 * triggers it from the eMicStateChangeNotify event (index 10000) with the
 * mic number of the event plus 10000 [audio1.c:5110-5112; remmsg-config.c:
 * 719] and shows the response text — the state answer itself arrives
 * asynchronously as the eMicStateChangeNotify CallCallbacks event (AS_EV_
 * MIC_STATE in the header), which the main file emits as a MIC_STATE
 * uevent.  So this only triggers the query: the response text is not
 * returned and the eErrorT of the RPC is the transport result.
 *
 * :param chip: the chip, with the AudioSubsys handle ready
 * :type chip: struct hdx_tm
 * :param mic: the mic number to query (the factory passes event mic + 10000)
 * :type mic: int
 * :returns: 0 on RETN, a negative errno otherwise
 * :rtype: int
 */
static int hdx_tm_mic_query(struct hdx_tm *chip, int mic)
{
	char res[128];

	return tm1700_call(chip->tm, 0, chip->as_handle, "MicQuery", res,
			   sizeof(res), "%d", mic);
}

/*
 * hdx_tm_mic_set_tap - arm or disarm the IPS tap
 *
 * "ApiReceive(eSetIPSFlag, flag, 0, 0, 0, 0)" [re/out/avc-audio/dwarf1.txt:
 * 1 (eSetIPSFlag = 5); audio1.c:3238-3239 (arm, flag 1, when a data
 * streaming client connects) and audio1.c:4955-4957 (disarm, flag 0, when
 * the streaming task is destroyed)].  While armed, the DSP sends the raw
 * PCM of its debug tap to the AMIPS channel of the host [doc 32 §8.2].
 *
 * HIPÓTESIS: doc 32 §8 says the signaling and the frequency of the tap
 * are not yet validated on hardware.
 *
 * :param m: the mic state
 * :type m: struct hdx_tm_mic
 * :param on: 1 to arm the tap, 0 to disarm it
 * :type on: bool
 * :returns: 0 on eErrorT == 0, a negative errno otherwise
 * :rtype: int
 */
/* the probes of cap_probes and the capture mode, before the tap is armed */
static void hdx_tm_mic_probes(struct hdx_tm_mic *m)
{
	char buf[64], cmd[48], *p, *t;

	if (!cap_probes || !*cap_probes)
		return;
	strscpy(buf, cap_probes, sizeof(buf));
	/* a re-arm must not add them twice: the capture IDs would move */
	tm1700_shell(m->chip->tm, "aprobe capmode off");
	for (p = buf; (t = strsep(&p, ",")); ) {
		t = strim(t);
		if (!*t)
			continue;
		snprintf(cmd, sizeof(cmd), "aprobe testpoint probe %s", t);
		tm1700_shell(m->chip->tm, cmd);
	}
	tm1700_shell(m->chip->tm, "aprobe capmode on");
}

static int hdx_tm_mic_set_tap(struct hdx_tm_mic *m, bool on)
{
	int ret;

	on = on || m->tap_cdev || m->tap_pcm_users;
	if (m->tap_on == on)
		return 0;
	if (on && !m->probes_armed) {
		hdx_tm_mic_probes(m);
		m->probes_armed = true;
	}
	/* eSetIPSFlag = 5 [re/out/avc-audio/dwarf1.txt:1] */
	ret = hdx_tm_mic_api(m->chip, 5, on ? 1 : 0, 0, 0, 0, 0);
	if (!ret)
		m->tap_on = on;
	return ret;
}

/*
 * hdx_tm_mic_read - read() of /dev/hdx_tm_micN: the buffers of the IPS tap
 *
 * Blocks until the tap queues buffers (or the file is closed), and copies
 * the queued buffers to userspace.  Each buffer is the raw AMIPS Input
 * message "[u16 LE flow#][samples]" [re/out/avc-audio/audio1.c:1327-1380].
 * The buffer has no length field, so each read() returns exactly one, like
 * a datagram (-EMSGSIZE if it does not fit, up to 0x1400 bytes); the reader
 * demultiplexes the up to 16 flows by the 2-byte big-endian flow number.  Returns -ENXIO while the tap is disarmed (no data will come).
 *
 * HIPÓTESIS: doc 32 §8 says the signaling and the frequency of the tap
 * are not yet validated on hardware.
 *
 * :param filp: the open file
 * :type filp: struct file *
 * :param kbuf: the userspace buffer
 * :type kbuf: char __user *
 * :param count: the number of bytes wanted
 * :type count: size_t
 * :param ppos: ignored (the stream has no position)
 * :type ppos: loff_t *
 * :returns: the number of bytes read, or a negative errno
 * :rtype: ssize_t
 */
static ssize_t hdx_tm_mic_read(struct file *filp, char __user *kbuf,
			       size_t count, loff_t *ppos)
{
	struct hdx_tm_mic *m = filp->private_data;
	struct hdx_tm_mic_buf *b;
	unsigned long flags;
	size_t len;
	int ret;

	if (!m->tap_cdev)
		return -ENXIO;
	if (!count)
		return 0;
	if (filp->f_flags & O_NONBLOCK) {
		if (!READ_ONCE(m->tap_bytes))
			return -EAGAIN;
	} else {
		ret = wait_event_interruptible(m->tap_wait,
					       m->tap_bytes > 0 || !m->tap_cdev);
		if (ret)
			return ret;
	}
	if (!m->tap_cdev)
		return 0;

	/* one tap buffer per read(), like a datagram: it has no length field */
	spin_lock_irqsave(&m->tap_lock, flags);
	if (list_empty(&m->tap_head)) {
		spin_unlock_irqrestore(&m->tap_lock, flags);
		return -EAGAIN;
	}
	b = list_first_entry(&m->tap_head, struct hdx_tm_mic_buf, node);
	len = b->len;
	if (len > count) {
		spin_unlock_irqrestore(&m->tap_lock, flags);
		return -EMSGSIZE;
	}
	list_del_init(&b->node);
	m->tap_bytes -= len;
	spin_unlock_irqrestore(&m->tap_lock, flags);

	if (copy_to_user(kbuf, b->buf, len)) {
		/* put the buffer back at the head */
		spin_lock_irqsave(&m->tap_lock, flags);
		list_add(&b->node, &m->tap_head);
		m->tap_bytes += len;
		spin_unlock_irqrestore(&m->tap_lock, flags);
		return -EFAULT;
	}
	kfree(b);
	return len;
}

/*
 * hdx_tm_mic_open - open() of /dev/hdx_tm_micN
 *
 * The mic path has no per-open resource: the MicQuery is a stateless RPC
 * and the tap is a single AMIPS channel of the DSP shared by every open
 * (the factory has one AudManIPSChan [re/out/avc-audio/audio1.c:2854-2856]).
 * So open() only points the file at the mic state; the tap is armed with
 * the HDX_TM_IOC_IPS_TAP ioctl, not with the open.
 *
 * :param inode: the inode of the device
 * :type inode: struct inode *
 * :param filp: the file
 * :type filp: struct file *
 * :returns: 0
 * :rtype: int
 */
static int hdx_tm_mic_open(struct inode *inode, struct file *filp)
{
	struct hdx_tm_mic *m = container_of(inode->i_cdev, struct hdx_tm_mic, cdev);

	filp->private_data = m;
	return 0;
}

/*
 * hdx_tm_mic_release - release() of /dev/hdx_tm_micN
 *
 * Nothing to free: the mic state is per-chip (allocated in the probe) and
 * the tap keeps running while it is armed (a blocked read() of another
 * open keeps working).
 *
 * :param inode: the inode of the device
 * :type inode: struct inode *
 * :param filp: the file
 * :type filp: struct file *
 * :returns: 0
 * :rtype: int
 */
static int hdx_tm_mic_release(struct inode *inode, struct file *filp)
{
	return 0;
}

/*
 * hdx_tm_mic_poll - poll() of /dev/hdx_tm_micN
 *
 * POLLIN when the tap has queued buffers (read() would not block), POLLHUP
 * when the tap is disarmed (no data will come until it is armed).
 *
 * :param filp: the open file
 * :type filp: struct file *
 * :param wait: the poll table
 * :type wait: poll_table *
 * :returns: the mask
 * :rtype: __poll_t
 */
static __poll_t hdx_tm_mic_poll(struct file *filp, poll_table *wait)
{
	struct hdx_tm_mic *m = filp->private_data;
	__poll_t mask = 0;

	poll_wait(filp, &m->tap_wait, wait);
	if (m->tap_bytes)
		mask |= EPOLLIN | EPOLLRDNORM;
	if (!m->tap_cdev)
		mask |= EPOLLHUP;
	return mask;
}

/* -------------------------------------------------------------------- */
/* the ALSA capture of the tap (device 0, capture)                        */

static const struct snd_pcm_hardware hdx_tm_capture_hw = {
	.info = SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID |
		SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER |
		SNDRV_PCM_INFO_BATCH,
	/* S16_BE: the native order of the PowerPC, without a swap (doc 43) */
	.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S16_BE,
	.rates = SNDRV_PCM_RATE_48000,
	.rate_min = HDX_TM_CAP_RATE,
	.rate_max = HDX_TM_CAP_RATE,
	.channels_min = 1,
	.channels_max = 2,
	.buffer_bytes_max = 128 * 1024,
	.period_bytes_min = 960 * 2,	/* the tap comes in 20 ms buffers */
	.period_bytes_max = 64 * 1024,
	.periods_min = 2,
	.periods_max = 64,
};

static struct hdx_tm_cap *hdx_tm_cap_of(struct snd_pcm_substream *ss)
{
	struct hdx_tm *chip = snd_pcm_substream_chip(ss);

	unsigned int src = ss->pcm->device, base = 0, i;

	if (!chip->mic || src >= HDX_TM_CAP_SRCS || ss->number >= hdx_tm_cap_nsub[src])
		return NULL;
	for (i = 0; i < src; i++)
		base += hdx_tm_cap_nsub[i];
	return &chip->mic->cap[base + ss->number];
}

static int hdx_tm_cap_open(struct snd_pcm_substream *ss)
{
	struct hdx_tm *chip = snd_pcm_substream_chip(ss);
	struct hdx_tm_mic *m = chip->mic;
	struct hdx_tm_cap *c = hdx_tm_cap_of(ss);
	unsigned long flags;
	int ret;

	if (!c)
		return -ENODEV;
	ss->runtime->hw = hdx_tm_capture_hw;
	/* the tap comes in 20 ms buffers: whole multiples of them */
	ret = snd_pcm_hw_constraint_step(ss->runtime, 0, SNDRV_PCM_HW_PARAM_PERIOD_SIZE, 960);
	if (ret < 0)
		return ret;
	/* the poll of the rings and the 20 ms buffers: more than 100 ms of slack */
	ss->wait_time = 1000;
	spin_lock_irqsave(&m->cap_lock, flags);
	c->ss = ss;
	c->running = false;
	spin_unlock_irqrestore(&m->cap_lock, flags);
	return 0;
}

static int hdx_tm_cap_hw_free(struct snd_pcm_substream *ss)
{
	struct hdx_tm *chip = snd_pcm_substream_chip(ss);
	struct hdx_tm_mic *m = chip->mic;
	struct hdx_tm_cap *c = hdx_tm_cap_of(ss);

	mutex_lock(&chip->lock);
	if (c && c->prepared) {
		c->prepared = false;
		m->tap_pcm_users--;
		hdx_tm_mic_set_tap(m, false);
	}
	mutex_unlock(&chip->lock);
	return 0;
}

static int hdx_tm_cap_close(struct snd_pcm_substream *ss)
{
	struct hdx_tm *chip = snd_pcm_substream_chip(ss);
	struct hdx_tm_mic *m = chip->mic;
	struct hdx_tm_cap *c = hdx_tm_cap_of(ss);
	unsigned long flags;

	hdx_tm_cap_hw_free(ss);
	spin_lock_irqsave(&m->cap_lock, flags);
	c->running = false;
	c->ss = NULL;
	spin_unlock_irqrestore(&m->cap_lock, flags);
	return 0;
}

/* the tap is armed here: it is an RPC and trigger() cannot sleep */
static int hdx_tm_cap_prepare(struct snd_pcm_substream *ss)
{
	struct hdx_tm *chip = snd_pcm_substream_chip(ss);
	struct hdx_tm_mic *m = chip->mic;
	struct hdx_tm_cap *c = hdx_tm_cap_of(ss);
	unsigned long flags;
	int ret = 0;

	spin_lock_irqsave(&m->cap_lock, flags);
	c->running = false;
	c->ptr = 0;
	c->period_pos = 0;
	c->have[0] = c->have[1] = 0;
	spin_unlock_irqrestore(&m->cap_lock, flags);

	mutex_lock(&chip->lock);
	if (!c->prepared) {
		c->prepared = true;
		m->tap_pcm_users++;
		ret = hdx_tm_mic_set_tap(m, false);
		if (ret) {
			c->prepared = false;
			m->tap_pcm_users--;
		}
	}
	mutex_unlock(&chip->lock);
	return ret ? -EIO : 0;
}

static int hdx_tm_cap_trigger(struct snd_pcm_substream *ss, int cmd)
{
	struct hdx_tm_cap *c = hdx_tm_cap_of(ss);

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		c->have[0] = c->have[1] = 0;
		c->running = true;
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		c->running = false;
		return 0;
	default:
		return -EINVAL;
	}
}

static snd_pcm_uframes_t hdx_tm_cap_pointer(struct snd_pcm_substream *ss)
{
	return READ_ONCE(hdx_tm_cap_of(ss)->ptr) % ss->runtime->buffer_size;
}

/*
 * The capture PCM devices: device 0 (shared with the WavPlayers) is the
 * room, devices 1, 2 and 3 (capture only) Line In, VCR In and LapTop; each with
 * hdx_tm_cap_nsub[] subdevices that get the same audio.
 */
int hdx_tm_cap_pcms_new(struct hdx_tm *chip)
{
	struct snd_pcm_substream *ss;
	struct snd_pcm *pcm;
	int src, ret;

	for (src = 1; src < HDX_TM_CAP_SRCS; src++) {
		ret = snd_pcm_new(chip->card, hdx_tm_cap_names[src], src, 0,
				  hdx_tm_cap_nsub[src], &pcm);
		if (ret)
			return ret;
		pcm->private_data = chip;
		strscpy(pcm->name, hdx_tm_cap_names[src], sizeof(pcm->name));
		snd_pcm_set_ops(pcm, SNDRV_PCM_STREAM_CAPTURE, &hdx_tm_capture_ops);
		snd_pcm_set_managed_buffer_all(pcm, SNDRV_DMA_TYPE_VMALLOC, NULL, 0, 0);
		for (ss = pcm->streams[SNDRV_PCM_STREAM_CAPTURE].substream; ss; ss = ss->next)
			snprintf(ss->name, sizeof(ss->name), "%s #%d", hdx_tm_cap_names[src], ss->number);
	}
	for (ss = chip->pcm->streams[SNDRV_PCM_STREAM_CAPTURE].substream; ss; ss = ss->next)
		snprintf(ss->name, sizeof(ss->name), "%s #%d", hdx_tm_cap_names[0], ss->number);
	return 0;
}

const struct snd_pcm_ops hdx_tm_capture_ops = {
	.open = hdx_tm_cap_open,
	.close = hdx_tm_cap_close,
	.prepare = hdx_tm_cap_prepare,
	.hw_free = hdx_tm_cap_hw_free,
	.trigger = hdx_tm_cap_trigger,
	.pointer = hdx_tm_cap_pointer,
};

/*
 * hdx_tm_mic_ioctl - ioctl() of /dev/hdx_tm_micN
 *
 *  - HDX_TM_IOC_MIC_QUERY (int mic): triggers the MicQuery RPC of the
 *    AudioSubsys (hdx_tm_mic_query); the state answer arrives
 *    asynchronously as the eMicStateChangeNotify event (the MIC_STATE
 *    uevent of the main file).  Returns the eErrorT of the RPC.
 *  - HDX_TM_IOC_IPS_TAP (int on): arms (1) or disarms (0) the IPS tap
 *    (hdx_tm_mic_set_tap) so the read() starts or stops delivering the
 *    tap buffers.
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
static long hdx_tm_mic_ioctl(struct file *filp, unsigned int cmd,
			     unsigned long arg)
{
	struct hdx_tm_mic *m = filp->private_data;
	int val;

	switch (cmd) {
	case HDX_TM_IOC_MIC_QUERY:
		if (get_user(val, (int __user *)arg))
			return -EFAULT;
		if (val < 0)
			return -EINVAL;
		mutex_lock(&m->chip->lock);
		val = hdx_tm_mic_query(m->chip, val);
		mutex_unlock(&m->chip->lock);
		return val;
	case HDX_TM_IOC_IPS_TAP:
		if (get_user(val, (int __user *)arg))
			return -EFAULT;
		if (val < 0 || val > 1)
			return -EINVAL;
		mutex_lock(&m->chip->lock);
		m->tap_cdev = val != 0;
		val = hdx_tm_mic_set_tap(m, false);
		if (val)
			m->tap_cdev = false;
		mutex_unlock(&m->chip->lock);
		return val;
	}
	return -ENOTTY;
}

static const struct file_operations hdx_tm_mic_fops = {
	.owner = THIS_MODULE,
	.open = hdx_tm_mic_open,
	.release = hdx_tm_mic_release,
	.read = hdx_tm_mic_read,
	.poll = hdx_tm_mic_poll,
	.unlocked_ioctl = hdx_tm_mic_ioctl,
	.llseek = noop_llseek,
};

int hdx_tm_mic_probe(struct hdx_tm *chip, struct device *dev)
{
	struct class *cls = chip->tm_class;
	struct hdx_tm_mic *m;
	int ret;

	/*
	 * The class "hdx_tm" is created by the codec path, which probes
	 * before this one (see the probe of the main file); if it is not
	 * there, the codec path failed and this one fails too.
	 */
	if (!cls)
		return -ENODEV;

	m = kzalloc(sizeof(*m), GFP_KERNEL);
	if (!m)
		return -ENOMEM;
	m->chip = chip;
	chip->mic = m;
	INIT_LIST_HEAD(&m->tap_head);
	spin_lock_init(&m->tap_lock);
	spin_lock_init(&m->cap_lock);
	{
		unsigned int src, k, i = 0;

		for (src = 0; src < HDX_TM_CAP_SRCS; src++)
			for (k = 0; k < hdx_tm_cap_nsub[src]; k++)
				m->cap[i++].src = src;
	}
	init_waitqueue_head(&m->tap_wait);

	/*
	 * The tap channel, as AudioManModInit does it: clone AudioIPSOut on
	 * the DSP, AddOutput() to the host channel (gAudio.AudManIPSChan,
	 * here the AMIPS cookie) and open it [re/out/avc-audio/audio1.c:
	 * 2586-2592].  "AMIPS" is the host half; the DSP has no module of
	 * that name.
	 */
	m->amips_cookie = tm1700_new_cookie(chip->tm, hdx_tm_mic_ips_input, m);
	if (!m->amips_cookie) {
		ret = -ENOMEM;
		goto err_m;
	}
	ret = tm1700_mod_create(chip->tm, "AudioIPSOut", 0, &m->amips_handle,
				&m->amips_cookie);
	if (!ret)
		ret = tm1700_call(chip->tm, 0, m->amips_handle, "AddOutput", NULL, 0,
				  "%x %d", m->amips_cookie, 0);
	if (!ret)
		ret = tm1700_call(chip->tm, 0, m->amips_handle, "ChangeState", NULL, 0,
				  "%d", 1);
	if (ret)
		goto err_cookie;

	ret = alloc_chrdev_region(&m->devt, 0, 1, "hdx_tm_mic");
	if (ret)
		goto err_cookie;
	cdev_init(&m->cdev, &hdx_tm_mic_fops);
	m->cdev.owner = THIS_MODULE;
	ret = cdev_add(&m->cdev, m->devt, 1);
	if (ret)
		goto err_devt;
	m->node = device_create(cls, dev, m->devt, NULL, "hdx_tm_mic%d",
				chip->tm_instance);
	if (IS_ERR(m->node)) {
		ret = PTR_ERR(m->node);
		m->node = NULL;
		goto err_cdev;
	}
	return 0;
err_cdev:
	cdev_del(&m->cdev);
err_devt:
	unregister_chrdev_region(m->devt, 1);
	m->devt = 0;
err_cookie:
	tm1700_del_cookie(chip->tm, m->amips_cookie);
err_m:
	kfree(m);
	chip->mic = NULL;
	return ret;
}

void hdx_tm_mic_remove(struct hdx_tm *chip)
{
	struct hdx_tm_mic *m = chip->mic;
	struct hdx_tm_mic_buf *b, *tmp;
	struct class *cls;
	unsigned long flags;

	if (!m)
		return;

	/* disarm the tap so the DSP stops sending while the node is gone */
	mutex_lock(&chip->lock);
	m->tap_cdev = false;
	m->tap_pcm_users = 0;
	hdx_tm_mic_set_tap(m, false);
	mutex_unlock(&chip->lock);

	/* steal the queue and free the buffers outside the lock */
	LIST_HEAD(free);
	spin_lock_irqsave(&m->tap_lock, flags);
	list_splice_init(&m->tap_head, &free);
	m->tap_bytes = 0;
	spin_unlock_irqrestore(&m->tap_lock, flags);
	list_for_each_entry_safe(b, tmp, &free, node)
		kfree(b);
	wake_up_interruptible(&m->tap_wait);

	/*
	 * The class is created by the codec path, which removes after this
	 * one (see the remove of the main file), so it is still there; the
	 * guard keeps the node-less case safe anyway.
	 */
	cls = chip->tm_class;
	if (cls && m->node)
		device_destroy(cls, m->devt);
	cdev_del(&m->cdev);
	unregister_chrdev_region(m->devt, 1);
	tm1700_del_cookie(chip->tm, m->amips_cookie);
	kfree(m);
	chip->mic = NULL;
}

MODULE_DESCRIPTION("the mic path of the HDX TriMedia audio: /dev/hdx_tm_micN");
MODULE_LICENSE("GPL");
