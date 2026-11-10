// SPDX-License-Identifier: GPL-2.0
/*
 * ALSA driver for the audio of the Polycom HDX, which is the TriMedia TM1700
 * DSP running Polycom's audio firmware (a0.image).
 *
 * The host has no audio hardware: the analog outputs (line out, VCR/DVD
 * out), the microphones and the mixer belong to the DSP.  This driver is a
 * client of the firmware through Polycom's Proxy RPC, which the remoteproc
 * driver of the DSP (drivers/remoteproc/tm1700_rproc.c) carries.
 *
 * The playback uses the path the factory software (avc) uses to play its
 * WAV files (ring tones, prompts): the "WavPlayer" channels of the DSP,
 * which take linear PCM and mix it into the loudspeaker mix ("SpkWavMix")
 * [docs/hdx-fisico/diseno-drivers/32 §3]:
 *
 *  - ApiReceive(eWavPlayerMWMChainSetup, <player>, <rate>, 1) opens the
 *    chain of the player in the mixer (0 closes it);
 *  - every 10 ms the host asks ApiReceive(eNumWavBufNeeded, <player>) how
 *    many 20 ms buffers the DSP wants, and sends them as "Input" messages:
 *    16 bit little-endian PCM, the two channels one after the other
 *    (planar) for stereo, with a PacketDescT whose audio.flag is 1.
 *
 * The three WavPlayers of the DSP are the three substreams of the playback:
 * the DSP mixes them in SpkWavMix (and so they are all in the reference of
 * the echo canceller), so the conference, the PC (hdx-bridge) and the
 * sounds of the room can play at the same time, each opening hw:N,0 and
 * getting the next free substream.
 *
 * The DSP is the clock: the pointer of the PCM moves when it asks for data.
 * The volumes are configuration items of the firmware (speakervolumeraw0/1,
 * lineoutlevel, vcrdvdoutlevel, vcrdvdouton, soundeffectsvolume), which the
 * host pushes with "config <name> <instance> <value>" like avc does.
 */

#include <linux/auxiliary_bus.h>
#include <linux/delay.h>
#include <linux/ktime.h>
#include <linux/hdx_st.h>
#include <linux/module.h>
#include <linux/remoteproc/tm1700.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <sound/control.h>
#include <sound/core.h>
#include <sound/initval.h>
#include <sound/pcm.h>
#include <sound/tlv.h>
#include <sound/pcm_params.h>

#include "snd-hdx-trimedia.h"

static int index = SNDRV_DEFAULT_IDX1;
module_param(index, int, 0444);
MODULE_PARM_DESC(index, "Index value for the HDX TriMedia sound card");

static char *id = SNDRV_DEFAULT_STR1;
module_param(id, charp, 0444);
MODULE_PARM_DESC(id, "ID string for the HDX TriMedia sound card");

static bool factory_init = true;
module_param(factory_init, bool, 0444);
MODULE_PARM_DESC(factory_init, "create the same audio modules on the DSP as avc does");

static int pcm_volume = 10;
module_param(pcm_volume, int, 0444);
MODULE_PARM_DESC(pcm_volume, "initial PCM volume (soundeffectsvolume, 0..10)");

/*
 * The AudProxyAPIIndexT of avc (DWARF) and the codec indices live in
 * snd-hdx-trimedia.h, shared with the codec path.
 */

#define NUM_CODECS		5	/* ChurchillAudioCodecNumSpec */
#define WAV_BUF_LEN		0xf00	/* InitWavPlayerCluster: 4 x 0xf00 */
#define WAV_HDR_SPACE		0x40
#define PKT_DESC_LEN		0xb4	/* sizeof(PacketDescT) */
#define TICK_MS			10	/* WavPlayerTask: tm_wkafter(1) */
#define MAX_BUFS_PER_TICK	4

/* -------------------------------------------------------------------- */
/* the audio subsystem of the DSP                                        */

static int hdx_tm_api(struct hdx_tm *chip, int idx, int a0, int a1, int a2,
		      char *res, size_t res_len)
{
	return tm1700_call(chip->tm, 0, chip->as_handle, "ApiReceive", res, res_len,
			   "%d %d %d %d %d %d", idx, a0, a1, a2, 0, 0);
}

/*
 * The 14 meters of eAudioMeter, in the order of the packed int8 of the
 * event (AudioMeterName of avc) [re/out/avc-audio/remmsg-config.c:645-660;
 * gdb-control-map.txt].
 */
static const char *const hdx_tm_meter_name[14] = {
	"micleft", "micright", "lineinleft", "lineinright", "lineoutleft",
	"lineoutright", "mediainleft", "mediainright", "vcrinleft", "vcrinright",
	"vcroutleft", "vcroutright", "farendleft", "farendright",
};

/*
 * The events of AudioSubsys (AudManCallback of avc): the 13 DSP->host
 * indices of AudProxyAPIIndexT, 7, 8, 17, 22, 23, 30, 31, 34, 35, 38, 40,
 * 44 and 10000 [re/out/avc-audio/remmsg-config.c:564-728; doc 33f §4.1].
 * The clock query (eAudManAudSubSysTimeDiff, 35) is answered at once with
 * the RTC millisecond counter of hdx-st, like avc [remmsg-config.c:
 * 564-584; doc 31].  The rest are published as uevents (HDX_TM_EVENT=...)
 * so that the hdxd daemon can republish them as audio.* events [doc 28];
 * the keys follow what DeferedAudManAPICall reads of each one.  @args[0]
 * is the index, @args[1..5] are arg0..arg4.
 */
static void hdx_tm_event(void *priv, u32 func, const int args[6])
{
	struct hdx_tm *chip = priv;
	char buf[14 * 20];
	int i, off = 0;

	if (args[0] == AS_TIME_DIFF) {
		/* RTCTR, as avc answered; Linux's clock if hdx-st is not loaded */
		s64 ms = hdx_st_now_ms();

		if (ms < 0)
			ms = ktime_to_ms(ktime_get());
		tm1700_post(chip->tm, 0, chip->as_handle, "ApiReceive", "%d %u %d %d %d %d",
			    AS_TIME_DIFF, (u32)ms, 0, 0, 0, 0);
		return;
	}
	hdx_tm_mixer_event(chip, args);
	switch (args[0]) {
	case AS_EV_MIC_MUTE:
		/* gAudio.micMute = arg0; "AUD mic near mute 0 on|off" [:625-634] */
		tm1700_emit_event(chip->tm, "MIC_MUTE", "mic=0 mute=%d", args[1]);
		break;
	case AS_EV_DOM_SPEAKER:
		/* arg0: 0 none, 1 local, 2 remote; arg1: decoder slot + 1 [:635-643] */
		tm1700_emit_event(chip->tm, "DOM_SPEAKER", "location=%d slot=%d",
				  args[1], args[2]);
		break;
	case AS_EV_POTS_SETUP:
		/* no arguments: avc opens POTSEncodeData/POTSDecodeData [:617-623] */
		tm1700_emit_event(chip->tm, "POTS_SETUP", "%s", "");
		break;
	case AS_EV_AUDIO_METER:
		/* 14 int8 packed in arg0..arg3, low byte first [:645-660] */
		for (i = 0; i < 14; i++)
			off += scnprintf(buf + off, sizeof(buf) - off, "%s%s=%d",
					 i ? " " : "", hdx_tm_meter_name[i],
					 (s8)((u32)args[1 + i / 4] >> (8 * (i % 4))));
		tm1700_emit_event(chip->tm, "AUDIO_METER", "%s", buf);
		break;
	case AS_EV_MIC_METER:
		/* micLeft/Right 0..4: bytes 0 and 2 of arg0..arg4 [:661-672] */
		for (i = 0; i < 10; i++)
			off += scnprintf(buf + off, sizeof(buf) - off, "%s%s%d=%d",
					 i ? " " : "", i & 1 ? "right" : "left", i / 2,
					 (s8)((u32)args[1 + i / 2] >> (16 * (i & 1))));
		tm1700_emit_event(chip->tm, "MIC_METER", "%s", buf);
		break;
	case AS_EV_MIC_MAX:
		/* MicMaxNotify(arg0): "AUD mic max %d" [:613-614] */
		tm1700_emit_event(chip->tm, "MIC_MAX", "count=%d", args[1]);
		break;
	case AS_EV_AUDIO_MODE:
		/* StereoECMode = StereoPlumbing = arg0 [:686-692] */
		tm1700_emit_event(chip->tm, "AUDIO_MODE", "mode=%d", args[1]);
		break;
	case AS_EV_PGA_SET:
		/*
		 * The PGA2320 code: dB = arg0 * 0.5 - 95.5, the low 16 bits to
		 * the SPI; avc applies it only on kRoosevelt (HDX 9000), the
		 * HDX 7000 has no PGA2320 [:693-709].  db10 is the dB x 10.
		 */
		tm1700_emit_event(chip->tm, "PGA_SET", "code=%d spi=%u db10=%d",
				  args[1], (u32)args[1] & 0xffff, args[1] * 5 - 955);
		break;
	case AS_EV_HAWKEYE:
		/* "SYS device state -1000 attached|detached HawkeyeMic" [:675-684] */
		tm1700_emit_event(chip->tm, "HAWKEYE", "attached=%d", args[1] == 1);
		break;
	case AS_EV_TRACE_DUMP:
		/* no arguments: avc runs TMTraceDump() (debugfs "trace") [:722-724] */
		tm1700_emit_event(chip->tm, "TRACE_DUMP", "%s", "");
		break;
	case AS_EV_MICPOD_DATA:
		/*
		 * 12 opaque bytes (arg0..arg2) avc forwards to the EagleEye
		 * Director (CameraNearProcessMicPodData) [:711-717]
		 */
		tm1700_emit_event(chip->tm, "MICPOD_DATA", "data=%08x%08x%08x",
				  (u32)args[1], (u32)args[2], (u32)args[3]);
		break;
	case AS_EV_MIC_STATE:
		/*
		 * arg0 = the mic; avc then asks MicQuery(arg0 + 10000) for the
		 * text [:718-721]: HDX_TM_IOC_MIC_QUERY does that (an RPC cannot
		 * be made from here, the poll work that runs this is the one
		 * that receives its answer).
		 */
		tm1700_emit_event(chip->tm, "MIC_STATE", "mic=%d", args[1]);
		break;
	default:
		dev_dbg(chip->card->dev, "audio event %u: %d %d %d %d %d %d\n", func,
			args[0], args[1], args[2], args[3], args[4], args[5]);
	}
}

static int hdx_tm_clone(struct hdx_tm *chip, const char *name, int inst, u32 *h)
{
	u32 cookie = 0;

	return tm1700_mod_create(chip->tm, name, inst, h, &cookie);
}

/*
 * AudioManModInit of avc [re/out/avc-audio/audio1.c:2286-2603], for the
 * HDX 7000 (5 encoders and 5 decoders, codecs on the TriMedia, no TIP).
 */
static int hdx_tm_audio_init(struct hdx_tm *chip)
{
	u32 h, lecrefin;
	int i, ret;

	chip->as_cookie = tm1700_new_cookie(chip->tm, NULL, chip);
	if (!chip->as_cookie)
		return -ENOMEM;
	tm1700_set_event_handler(chip->tm, chip->as_cookie, hdx_tm_event, chip);
	/* the CLink2 module first: the AudioSubsys of the DSP waits for it */
	ret = hdx_tm_clink_init(chip);
	if (ret)
		return ret;
	ret = tm1700_mod_create(chip->tm, "AudioSubsys", 0, &chip->as_handle,
				&chip->as_cookie);
	if (ret)
		return ret;

	if (factory_init) {
		ret = hdx_tm_clone(chip, "ACMpnx", 0, &chip->acm_handle);
		if (ret)
			return ret;
		for (i = 0; i < NUM_CODECS; i++) {
			struct hdx_tm_codec_tx *tx = &chip->tx[i];

			hdx_tm_clone(chip, "ASDIn", i, &chip->asd_in[i]);
			if (!hdx_tm_clone(chip, "LecRefIn", i, &lecrefin) &&
			    !hdx_tm_clone(chip, "AudioLecRefDec", i, &h))
				tm1700_call(chip->tm, 0, h, "AddOutput", NULL, 0, "%x %d",
					    lecrefin, 1);
			/*
			 * The encoder of the slot i feeds ASDOut[i]; the DSP
			 * sends the encoded frames to the host cookie
			 * ("CALL Input <cookie>"), so the channel is cloned
			 * with the cookie of the TX input callback [doc 32 §8].
			 */
			tx->chip = chip;
			tx->slot = i;
			tx->chan = NULL;
			tx->cookie = tm1700_new_cookie(chip->tm,
						       hdx_tm_codec_tx_input, tx);
			tm1700_mod_create(chip->tm, "ASDOut", i, &tx->handle,
					  &tx->cookie);
			hdx_tm_clone(chip, "AudEnc", i, &h);
			hdx_tm_clone(chip, "AudDec", i, &h);
		}
		tm1700_call(chip->tm, 0, chip->acm_handle, "AudioCodecApiCallIn", NULL, 0,
			    "%d %d %d %d %d %d", AS_MAX_CODEC_NUM, NUM_CODECS,
			    NUM_CODECS, 0, 0, 0);
	}

	chip->wav_cookie = tm1700_new_cookie(chip->tm, NULL, chip);
	for (i = 0; i < NUM_WAVPLAYERS; i++) {
		ret = hdx_tm_clone(chip, "WavPlayer", i, &chip->wav_handle[i]);
		if (ret)
			return ret;
		/* ChanOpen() */
		tm1700_call(chip->tm, 0, chip->wav_handle[i], "ChangeState", NULL, 0, "%d", 1);
	}
	/* SysMsgInit: the CLink2 stack starts the discovery of the mic pods */
	ret = hdx_tm_clink_sync(chip);
	if (ret)
		dev_warn(chip->card->dev, "CLink2SyncInit: %d\n", ret);
	return 0;
}

/* -------------------------------------------------------------------- */
/* the playback: one substream per WavPlayer                            */

static const struct snd_pcm_hardware hdx_tm_playback_hw = {
	.info = SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID |
		SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER |
		SNDRV_PCM_INFO_BATCH,
	/* S16_BE: the native order of the PowerPC and of RTP L16 (doc 43) */
	.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S16_BE,
	/* the rates of the factory's WAV files: 8000 (prompts) and 48000 */
	/*
	 * The rate goes to the DSP with the chain (eWavPlayerMWMChainSetup) and
	 * its wavRes resampler brings it to 48 kHz.  Measured on the HDX 7000
	 * (2026-10-29): 8, 16, 32 and 48 kHz play at the right pace; 44.1 kHz
	 * ASSERTS the DSP ("This Resampling ratio is NOT supported",
	 * Resample.c:1579: the processor goes off line), so it must never get
	 * there: alsa-lib's plug converts it.
	 */
	.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 | SNDRV_PCM_RATE_32000 |
		 SNDRV_PCM_RATE_48000,
	.rate_min = 8000,
	.rate_max = 48000,
	.channels_min = 1,
	.channels_max = 2,
	.buffer_bytes_max = 128 * 1024,
	.period_bytes_min = 160,
	.period_bytes_max = 64 * 1024,
	.periods_min = 2,
	.periods_max = 64,
};

static int hdx_tm_chain(struct hdx_tm_stream *s, unsigned int rate, bool open)
{
	int ret;

	if (s->chain_open == open && (!open || s->chain_rate == rate))
		return 0;
	if (s->chain_open && open)
		hdx_tm_api(s->chip, AS_WAV_CHAIN_SETUP, s->player, s->chain_rate, 0, NULL, 0);
	ret = hdx_tm_api(s->chip, AS_WAV_CHAIN_SETUP, s->player, rate, open, NULL, 0);
	if (ret)
		return -EIO;
	s->chain_open = open;
	s->chain_rate = rate;
	return 0;
}

/*
 * One 20 ms buffer to the DSP: the PacketDescT (big-endian, the DSP swaps
 * it), the header space and the PCM, planar when stereo, like WavPlayerWork.
 */
/*
 * The gain of each WavPlayer ("WavPlayer Playback Volume", index = the
 * substream): the DSP has one level for the three (soundeffectsvolume,
 * "PCM Playback Volume"), so the host scales its own PCM.  Q15, 1 dB per
 * step from -59 dB; 0 is mute, 60 is 0 dB (untouched).
 */
#define HDX_TM_VOL_MAX	60
static const u16 hdx_tm_vol_q15[HDX_TM_VOL_MAX + 1] = {
	0, 37, 41, 46, 52, 58, 65, 73, 82, 92,
	104, 116, 130, 146, 164, 184, 207, 232, 260, 292,
	328, 368, 413, 463, 519, 583, 654, 734, 823, 924,
	1036, 1163, 1305, 1464, 1642, 1843, 2068, 2320, 2603, 2920,
	3277, 3677, 4125, 4629, 5193, 5827, 6538, 7336, 8231, 9235,
	10362, 11627, 13045, 14637, 16423, 18427, 20675, 23198, 26029, 29205,
	32768,
};
static const DECLARE_TLV_DB_SCALE(hdx_tm_vol_tlv, -6000, 100, 1);

static int hdx_tm_vol_info(struct snd_kcontrol *kc, struct snd_ctl_elem_info *ui)
{
	ui->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	ui->count = 1;
	ui->value.integer.min = 0;
	ui->value.integer.max = HDX_TM_VOL_MAX;
	return 0;
}

static int hdx_tm_vol_get(struct snd_kcontrol *kc, struct snd_ctl_elem_value *uv)
{
	struct hdx_tm *chip = snd_kcontrol_chip(kc);

	uv->value.integer.value[0] = READ_ONCE(chip->play[kc->private_value].vol);
	return 0;
}

static int hdx_tm_vol_put(struct snd_kcontrol *kc, struct snd_ctl_elem_value *uv)
{
	struct hdx_tm *chip = snd_kcontrol_chip(kc);
	struct hdx_tm_stream *s = &chip->play[kc->private_value];
	long v = uv->value.integer.value[0];

	if (v < 0 || v > HDX_TM_VOL_MAX)
		return -EINVAL;
	if (v == READ_ONCE(s->vol))
		return 0;
	WRITE_ONCE(s->vol, v);
	return 1;
}

static int hdx_tm_send_buf(struct hdx_tm_stream *s, struct snd_pcm_runtime *rt,
			   snd_pcm_uframes_t frames)
{
	struct hdx_tm *chip = s->chip;
	unsigned int ch = rt->channels, fpb = s->frames_per_buf;
	size_t bytes = fpb * ch * 2;
	__be32 d[PKT_DESC_LEN / 4] = { 0 };
	u16 *pcm = (u16 *)(s->buf + WAV_HDR_SPACE);
	const u16 *src = (const u16 *)rt->dma_area;
	snd_pcm_uframes_t pos = s->hw_ptr % rt->buffer_size;
	unsigned int i, c;
	u32 pdata = chip->wav_cookie + 0x100;
	int vol = READ_ONCE(s->vol);
	s32 g = hdx_tm_vol_q15[vol];
	bool be = rt->format == SNDRV_PCM_FORMAT_S16_BE;

	for (i = 0; i < fpb; i++) {
		for (c = 0; c < ch; c++) {
			u16 x = i < frames ? src[pos * ch + c] : 0;

			/* the DSP takes S16_LE: S16_BE is swapped here (once) */
			if (be)
				x = swab16(x);
			/* S16_LE as it is in the buffer; scaled unless 0 dB */
			if (vol != HDX_TM_VOL_MAX)
				x = cpu_to_le16((s16)(((s16)le16_to_cpu(x) * g) >> 15));
			pcm[c * fpb + i] = x;
		}
		if (++pos == rt->buffer_size)
			pos = 0;
	}

	/* BufT */
	d[0x08 / 4] = cpu_to_be32(PKT_DESC_LEN << 16 | 1);	/* bufDescLen, refCount */
	d[0x0c / 4] = cpu_to_be32(chip->wav_cookie);		/* pOwner */
	d[0x10 / 4] = cpu_to_be32(pdata);			/* pData */
	d[0x14 / 4] = cpu_to_be32(WAV_BUF_LEN);			/* dataLen */
	d[0x18 / 4] = cpu_to_be32(pdata + WAV_HDR_SPACE);	/* ptr */
	d[0x1c / 4] = cpu_to_be32(bytes);			/* len */
	d[0x24 / 4] = cpu_to_be32(WAV_HDR_SPACE << 16);		/* headerSpace, srcProcNum 0 */
	d[0x30 / 4] = cpu_to_be32(0xffffffff);			/* pDstProxyBuf: mode 1 */
	d[0x34 / 4] = cpu_to_be32(chip->wav_cookie);		/* pProxyOwner */
	d[0x38 / 4] = cpu_to_be32((u32)ktime_to_ms(ktime_get())); /* timeSent */
	/* PacketDescT.audio.flag: 1 = stereo (planar) */
	d[0xac / 4] = cpu_to_be32(ch == 2);

	return tm1700_send_input(chip->tm, chip->wav_handle[s->player], d, sizeof(d),
				 s->buf, WAV_HDR_SPACE + bytes);
}

static void hdx_tm_play_work(struct work_struct *w)
{
	struct hdx_tm_stream *s = container_of(to_delayed_work(w), struct hdx_tm_stream, work);
	struct snd_pcm_substream *ss = s->substream;
	struct snd_pcm_runtime *rt;
	char res[32];
	int n = 0, i, ret;
	bool elapsed = false;

	if (!READ_ONCE(s->running) || !ss)
		return;
	rt = ss->runtime;

	ret = hdx_tm_api(s->chip, AS_NUM_WAV_BUF, s->player, 0, 0, res, sizeof(res));
	if (ret == 0 && kstrtoint(strim(res), 10, &n))
		n = 0;
	n = clamp(n, 0, MAX_BUFS_PER_TICK);

	for (i = 0; i < n && READ_ONCE(s->running); i++) {
		snd_pcm_uframes_t frames = s->frames_per_buf;
		snd_pcm_sframes_t left = snd_pcm_playback_hw_avail(rt);

		if (READ_ONCE(rt->state) == SNDRV_PCM_STATE_DRAINING) {
			if (left <= 0)
				break;
			frames = min_t(snd_pcm_uframes_t, frames, left);
		} else if (left < (snd_pcm_sframes_t)frames && i) {
			/*
			 * The DSP asks to fill its queue (up to 4 buffers, 80 ms,
			 * at the start or after a slow tick): only what the
			 * application already wrote goes, the rest the next tick.
			 * Taking more ran past appl_ptr: an xrun for a client
			 * with a short buffer (hdx-confaudio keeps 60 ms).  At
			 * least one buffer per request keeps the pace of the DSP,
			 * which is the clock of the stream.
			 */
			break;
		}
		if (hdx_tm_send_buf(s, rt, frames))
			break;
		WRITE_ONCE(s->hw_ptr, s->hw_ptr + frames);
		s->period_pos += frames;
		if (s->period_pos >= rt->period_size) {
			s->period_pos %= rt->period_size;
			elapsed = true;
		}
	}
	/* what the DSP keeps before the outputs: about two buffers (doc 32 §6) */
	rt->delay = 2 * s->frames_per_buf;
	if (elapsed)
		snd_pcm_period_elapsed(ss);
	if (READ_ONCE(s->running))
		queue_delayed_work(s->chip->wq, &s->work, msecs_to_jiffies(TICK_MS));
}

static int hdx_tm_play_open(struct snd_pcm_substream *ss)
{
	struct hdx_tm *chip = snd_pcm_substream_chip(ss);
	struct snd_pcm_runtime *rt = ss->runtime;
	int ret;

	rt->hw = hdx_tm_playback_hw;
	/* at least two buffers of the DSP, periods of at least one tick */
	ret = snd_pcm_hw_constraint_minmax(rt, SNDRV_PCM_HW_PARAM_BUFFER_TIME, 40000, UINT_MAX);
	if (ret < 0)
		return ret;
	ret = snd_pcm_hw_constraint_minmax(rt, SNDRV_PCM_HW_PARAM_PERIOD_TIME, 10000, UINT_MAX);
	if (ret < 0)
		return ret;
	/*
	 * The DSP asks for buffers at its own pace through an RPC every tick:
	 * with the default timeout of the core (max(100 ms, 1.1 x buffer)) a
	 * moment of CPU load or of an RPC that takes long gave the writer an
	 * -EIO ("writei: I/O error" of hdx-alsatest, 80 ms buffer).
	 */
	ss->wait_time = 1000;
	chip->play[ss->number].substream = ss;
	return 0;
}

static int hdx_tm_play_close(struct snd_pcm_substream *ss)
{
	struct hdx_tm_stream *s = &((struct hdx_tm *)snd_pcm_substream_chip(ss))->play[ss->number];

	WRITE_ONCE(s->running, false);
	cancel_delayed_work_sync(&s->work);
	s->substream = NULL;
	return 0;
}

static int hdx_tm_play_prepare(struct snd_pcm_substream *ss)
{
	struct hdx_tm *chip = snd_pcm_substream_chip(ss);
	struct hdx_tm_stream *s = &chip->play[ss->number];
	struct snd_pcm_runtime *rt = ss->runtime;
	int ret;

	WRITE_ONCE(s->running, false);
	cancel_delayed_work_sync(&s->work);
	s->frames_per_buf = rt->rate / 50;
	if (s->frames_per_buf * rt->channels * 2 > WAV_BUF_LEN)
		return -EINVAL;
	s->hw_ptr = 0;
	s->period_pos = 0;
	mutex_lock(&chip->lock);
	ret = hdx_tm_chain(s, rt->rate, true);
	mutex_unlock(&chip->lock);
	return ret;
}

static int hdx_tm_play_hw_free(struct snd_pcm_substream *ss)
{
	struct hdx_tm *chip = snd_pcm_substream_chip(ss);
	struct hdx_tm_stream *s = &chip->play[ss->number];

	WRITE_ONCE(s->running, false);
	cancel_delayed_work_sync(&s->work);
	mutex_lock(&chip->lock);
	hdx_tm_chain(s, s->chain_rate, false);
	mutex_unlock(&chip->lock);
	return 0;
}

static int hdx_tm_play_trigger(struct snd_pcm_substream *ss, int cmd)
{
	struct hdx_tm *chip = snd_pcm_substream_chip(ss);
	struct hdx_tm_stream *s = &chip->play[ss->number];

	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		WRITE_ONCE(s->running, true);
		queue_delayed_work(chip->wq, &s->work, 0);
		return 0;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		WRITE_ONCE(s->running, false);
		return 0;
	default:
		return -EINVAL;
	}
}

static snd_pcm_uframes_t hdx_tm_play_pointer(struct snd_pcm_substream *ss)
{
	struct hdx_tm *chip = snd_pcm_substream_chip(ss);

	return READ_ONCE(chip->play[ss->number].hw_ptr) % ss->runtime->buffer_size;
}

static const struct snd_pcm_ops hdx_tm_playback_ops = {
	.open = hdx_tm_play_open,
	.close = hdx_tm_play_close,
	.prepare = hdx_tm_play_prepare,
	.hw_free = hdx_tm_play_hw_free,
	.trigger = hdx_tm_play_trigger,
	.pointer = hdx_tm_play_pointer,
};

/* -------------------------------------------------------------------- */
/* the mixer: configuration items of the firmware                         */

enum hdx_tm_cfg_kind {
	HDX_TM_CFG_BOOL,	/* True/False */
	HDX_TM_CFG_INT,		/* an integer, min..max */
	HDX_TM_CFG_ENUM,	/* one of options[] (labels[] in ALSA) */
	HDX_TM_CFG_ENUMINT,	/* options[] are numbers ("+6".."-6"): an INTEGER */
};

struct hdx_tm_cfg_ctl {
	const char *name;		/* ALSA */
	unsigned int index;		/* ALSA (per-microphone items) */
	enum hdx_tm_cfg_kind kind;
	const char *cfg[2];		/* configuration items (written alike) */
	int min, max, step;
	const char *const *options;	/* the values of the .choice */
	const char *const *labels;	/* their ALSA names */
	const unsigned int *tlv;	/* dB scale, if known */
	const char *def;		/* the factory default */
};

#include "snd-hdx-trimedia-cfgtab.h"

static int hdx_tm_cfg_nopts(const struct hdx_tm_cfg_ctl *c)
{
	int n = 0;

	while (c->options[n])
		n++;
	return n;
}

static int hdx_tm_cfg_info(struct snd_kcontrol *kc, struct snd_ctl_elem_info *ui)
{
	const struct hdx_tm_cfg_ctl *c = &hdx_tm_cfg_ctls[kc->private_value];

	switch (c->kind) {
	case HDX_TM_CFG_BOOL:
		return snd_ctl_boolean_mono_info(kc, ui);
	case HDX_TM_CFG_ENUM:
		return snd_ctl_enum_info(ui, 1, hdx_tm_cfg_nopts(c), c->labels);
	default:
		ui->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
		ui->count = 1;
		ui->value.integer.min = c->min;
		ui->value.integer.max = c->max;
		ui->value.integer.step = c->step;
		return 0;
	}
}

/* the value of the control from the string of the configuration item */
static int hdx_tm_cfg_parse(const struct hdx_tm_cfg_ctl *c, const char *v)
{
	int i, x = 0;

	switch (c->kind) {
	case HDX_TM_CFG_BOOL:
		return !strcasecmp(v, "True");
	case HDX_TM_CFG_ENUM:
		for (i = 0; c->options[i]; i++)
			if (!strcmp(v, c->options[i]))
				return i;
		return 0;
	default:
		if (kstrtoint(v, 10, &x))
			x = 0;
		return clamp(x, c->min, c->max);
	}
}

static int hdx_tm_cfg_value(struct hdx_tm *chip, const struct hdx_tm_cfg_ctl *c)
{
	char v[64];

	if (tm1700_config_get(chip->tm, c->cfg[0], 0, v, sizeof(v)))
		return hdx_tm_cfg_parse(c, c->def ? c->def : "");
	return hdx_tm_cfg_parse(c, v);
}

static int hdx_tm_cfg_get(struct snd_kcontrol *kc, struct snd_ctl_elem_value *uv)
{
	struct hdx_tm *chip = snd_kcontrol_chip(kc);
	const struct hdx_tm_cfg_ctl *c = &hdx_tm_cfg_ctls[kc->private_value];
	int val = hdx_tm_cfg_value(chip, c);

	if (c->kind == HDX_TM_CFG_ENUM)
		uv->value.enumerated.item[0] = val;
	else
		uv->value.integer.value[0] = val;
	return 0;
}

static int hdx_tm_cfg_write(struct hdx_tm *chip, const struct hdx_tm_cfg_ctl *c, int val)
{
	char v[32];
	int i, ret = 0;

	switch (c->kind) {
	case HDX_TM_CFG_BOOL:
		strscpy(v, val ? "True" : "False", sizeof(v));
		break;
	case HDX_TM_CFG_ENUM:
		strscpy(v, c->options[val], sizeof(v));
		break;
	case HDX_TM_CFG_ENUMINT:
		for (i = 0; c->options[i]; i++) {
			int x;

			if (!kstrtoint(c->options[i], 10, &x) && x == val)
				break;
		}
		if (!c->options[i])
			return -EINVAL;
		strscpy(v, c->options[i], sizeof(v));
		break;
	default:
		snprintf(v, sizeof(v), "%d", clamp(val, c->min, c->max));
	}
	for (i = 0; i < ARRAY_SIZE(c->cfg) && c->cfg[i] && !ret; i++)
		ret = tm1700_config_set(chip->tm, c->cfg[i], 0, v);
	return ret;
}

static int hdx_tm_cfg_put(struct snd_kcontrol *kc, struct snd_ctl_elem_value *uv)
{
	struct hdx_tm *chip = snd_kcontrol_chip(kc);
	const struct hdx_tm_cfg_ctl *c = &hdx_tm_cfg_ctls[kc->private_value];
	int val, ret;

	switch (c->kind) {
	case HDX_TM_CFG_BOOL:
		val = uv->value.integer.value[0];
		if (val < 0 || val > 1)
			return -EINVAL;
		break;
	case HDX_TM_CFG_ENUM:
		val = uv->value.enumerated.item[0];
		if (val >= hdx_tm_cfg_nopts(c))
			return -EINVAL;
		break;
	default:
		val = uv->value.integer.value[0];
		if (val < c->min || val > c->max)
			return -EINVAL;
	}
	if (val == hdx_tm_cfg_value(chip, c))
		return 0;
	ret = hdx_tm_cfg_write(chip, c, val);
	return ret ? ret : 1;
}

static const struct hdx_tm_cfg_ctl *hdx_tm_cfg_find(const char *name)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(hdx_tm_cfg_ctls); i++)
		if (!strcmp(hdx_tm_cfg_ctls[i].name, name))
			return &hdx_tm_cfg_ctls[i];
	return NULL;
}

/* -------------------------------------------------------------------- */

static int hdx_tm_probe(struct auxiliary_device *adev,
			const struct auxiliary_device_id *aid)
{
	struct device *dev = &adev->dev;
	struct snd_card *card;
	struct hdx_tm *chip;
	struct snd_pcm_substream *ss;
	int i, ret;

	ret = snd_devm_card_new(dev, index, id, THIS_MODULE, sizeof(*chip), &card);
	if (ret)
		return ret;
	chip = card->private_data;
	chip->card = card;
	chip->tm = tm1700_get(dev);
	mutex_init(&chip->lock);
	for (i = 0; i < NUM_WAVPLAYERS; i++) {
		struct hdx_tm_stream *s = &chip->play[i];

		s->chip = chip;
		s->player = i;
		INIT_DELAYED_WORK(&s->work, hdx_tm_play_work);
		s->buf = devm_kzalloc(dev, WAV_HDR_SPACE + WAV_BUF_LEN, GFP_KERNEL);
		if (!s->buf)
			return -ENOMEM;
	}
	chip->wq = alloc_ordered_workqueue("hdx-tm-pcm", WQ_HIGHPRI);
	if (!chip->wq)
		return -ENOMEM;

	ret = hdx_tm_audio_init(chip);
	if (ret) {
		dev_err(dev, "the audio subsystem of the DSP does not answer: %d\n", ret);
		goto err;
	}

	strscpy(card->driver, "TriMedia", sizeof(card->driver));
	strscpy(card->shortname, "HDX TriMedia", sizeof(card->shortname));
	strscpy(card->longname, "Polycom HDX audio (TriMedia TM1700)", sizeof(card->longname));
	strscpy(card->mixername, "TriMedia", sizeof(card->mixername));

	/* playback: the WavPlayers; capture: the IPS tap (snd-hdx-trimedia-mic.c) */
	ret = snd_pcm_new(card, "HDX TriMedia", 0, NUM_WAVPLAYERS, HDX_TM_CAP_SUBDEVS, &chip->pcm);
	if (ret)
		goto err;
	chip->pcm->private_data = chip;
	strscpy(chip->pcm->name, "HDX TriMedia", sizeof(chip->pcm->name));
	snd_pcm_set_ops(chip->pcm, SNDRV_PCM_STREAM_PLAYBACK, &hdx_tm_playback_ops);
	snd_pcm_set_ops(chip->pcm, SNDRV_PCM_STREAM_CAPTURE, &hdx_tm_capture_ops);
	ret = hdx_tm_cap_pcms_new(chip);
	if (ret)
		goto err;
	for (ss = chip->pcm->streams[SNDRV_PCM_STREAM_PLAYBACK].substream; ss; ss = ss->next)
		snprintf(ss->name, sizeof(ss->name), "WavPlayer %d", ss->number);
	snd_pcm_set_managed_buffer_all(chip->pcm, SNDRV_DMA_TYPE_VMALLOC, NULL, 0, 0);

	for (i = 0; i < ARRAY_SIZE(hdx_tm_cfg_ctls); i++) {
		struct snd_kcontrol_new kn = {
			.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
			.name = hdx_tm_cfg_ctls[i].name,
			.index = hdx_tm_cfg_ctls[i].index,
			.info = hdx_tm_cfg_info,
			.get = hdx_tm_cfg_get,
			.put = hdx_tm_cfg_put,
			.private_value = i,
		};

		if (hdx_tm_cfg_ctls[i].tlv) {
			kn.access = SNDRV_CTL_ELEM_ACCESS_READWRITE |
				    SNDRV_CTL_ELEM_ACCESS_TLV_READ;
			kn.tlv.p = hdx_tm_cfg_ctls[i].tlv;
		}
		ret = snd_ctl_add(card, snd_ctl_new1(&kn, chip));
		if (ret)
			goto err;
	}
	for (i = 0; i < NUM_WAVPLAYERS; i++) {
		struct snd_kcontrol_new kn = {
			.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
			.name = "WavPlayer Playback Volume",
			.index = i,
			.access = SNDRV_CTL_ELEM_ACCESS_READWRITE | SNDRV_CTL_ELEM_ACCESS_TLV_READ,
			.info = hdx_tm_vol_info,
			.get = hdx_tm_vol_get,
			.put = hdx_tm_vol_put,
			.tlv.p = hdx_tm_vol_tlv,
			.private_value = i,
		};

		chip->play[i].vol = HDX_TM_VOL_MAX;
		ret = snd_ctl_add(card, snd_ctl_new1(&kn, chip));
		if (ret)
			goto err;
	}
	ret = hdx_tm_mixer_add(chip, dev);
	if (ret)
		goto err;
	/* the PCM stream is the media, not a ring tone: full level by default */
	if (hdx_tm_cfg_find("PCM Playback Volume"))
		hdx_tm_cfg_write(chip, hdx_tm_cfg_find("PCM Playback Volume"), pcm_volume);

	ret = snd_card_register(card);
	if (ret)
		goto err;

	/* the character device of the codec path (/dev/hdx_tmN) [doc 32 §8] */
	ret = hdx_tm_codec_probe(chip, dev);
	if (ret)
		goto err_codec;
	/* the CLink2 telephony, the mic query/tap and the control ops */
	ret = hdx_tm_clink_probe(chip, dev);
	if (ret)
		goto err_clink;
	ret = hdx_tm_mic_probe(chip, dev);
	if (ret)
		goto err_mic;
	ret = hdx_tm_ctl_probe(chip, dev);
	if (ret)
		goto err_ctl;
	auxiliary_set_drvdata(adev, chip);
	dev_info(dev, "HDX audio on the TriMedia ready\n");
	return 0;
err_ctl:
	hdx_tm_mic_remove(chip);
err_mic:
	hdx_tm_clink_remove(chip);
err_clink:
	hdx_tm_codec_remove(chip);
err_codec:
	snd_card_disconnect(card);
err:
	hdx_tm_clink_remove(chip);	/* the module of hdx_tm_audio_init() */
	destroy_workqueue(chip->wq);
	return ret;
}

static void hdx_tm_remove(struct auxiliary_device *adev)
{
	struct hdx_tm *chip = auxiliary_get_drvdata(adev);
	int i;

	snd_card_disconnect(chip->card);
	for (i = 0; i < NUM_WAVPLAYERS; i++) {
		WRITE_ONCE(chip->play[i].running, false);
		cancel_delayed_work_sync(&chip->play[i].work);
	}
	destroy_workqueue(chip->wq);
	/* the character devices, before the tm cookies */
	hdx_tm_ctl_remove(chip);
	hdx_tm_mic_remove(chip);
	hdx_tm_clink_remove(chip);
	hdx_tm_codec_remove(chip);
	tm1700_del_cookie(chip->tm, chip->as_cookie);
	tm1700_del_cookie(chip->tm, chip->wav_cookie);
	for (i = 0; i < NUM_CODECS; i++)
		tm1700_del_cookie(chip->tm, chip->tx[i].cookie);
}

static const struct auxiliary_device_id hdx_tm_ids[] = {
	{ .name = "tm1700_rproc.audio" },
	{ }
};
MODULE_DEVICE_TABLE(auxiliary, hdx_tm_ids);

static struct auxiliary_driver hdx_tm_driver = {
	.probe = hdx_tm_probe,
	.remove = hdx_tm_remove,
	.id_table = hdx_tm_ids,
};
module_auxiliary_driver(hdx_tm_driver);

MODULE_DESCRIPTION("ALSA driver for the audio of the Polycom HDX (TriMedia TM1700)");
MODULE_LICENSE("GPL");
