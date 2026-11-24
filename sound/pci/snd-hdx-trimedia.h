/* SPDX-License-Identifier: GPL-2.0 */
/*
 * The shared state of the HDX TriMedia audio driver: the chip (one per
 * TriMedia DSP), the WavPlayer stream and the codec channel pair of the
 * character device /dev/hdx_tmN [doc 32].
 *
 * Six source files build the module: snd-hdx-trimedia-main.c (the ALSA
 * card: WavPlayer playback, the factory init, the volumes, the events),
 * snd-hdx-trimedia-codec.c (the character device that forwards encoded
 * frames to the AudDec/AudEnc of the DSP), snd-hdx-trimedia-clink.c (the
 * CLink2 telephony), snd-hdx-trimedia-mic.c (the MicQuery and the IPS tap)
 * snd-hdx-trimedia-ctl.c (the remaining control ops of the
 * AudioSubsys) and snd-hdx-trimedia-mixer.c (the ALSA controls of the
 * ApiReceive ops and events).  This header is the contract between them: the chip
 * struct, the RPC indices they share and the probe/remove of each path.
 */
#ifndef __SND_HDX_TRIMEDIA_H
#define __SND_HDX_TRIMEDIA_H

#include <linux/kdev_t.h>
#include <linux/device.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/remoteproc/tm1700.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>

/*
 * The number of codec slots the DSP has (ChurchillAudioCodecNumSpec:
 * maxDecoderNum = maxEncoderNum = 5) [re/out/avc-audio/dwarf1.txt:30].
 */
#define HDX_TM_NUM_CODECS	5

/* The WavPlayer channels of the DSP (the factory creates three) */
#define NUM_WAVPLAYERS		3

/*
 * AudProxyAPIIndexT of avc (DWARF) [re/out/avc-audio/dwarf1.txt:1; doc 32
 * §3.1].  The values the WavPlayer path and the codec path use.
 */
enum {
	AS_MWM_OUTPUT_SETUP		= 0,	/* eMWMOutputSubChanAllocAndSetup */
	AS_MWM_INPUT_SETUP		= 1,	/* eMWMInputSubChanAllocAndSetup */
	AS_ENCODER_RELEASE		= 2,	/* eEncoderReleaseAndSetAudioState */
	AS_DECODER_RELEASE		= 3,	/* eDecoderReleaseAndSetAudioState */
	AS_WAV_CHAIN_SETUP		= 4,	/* eWavPlayerMWMChainSetup */
	AS_GROUP_CODEC		= 6,	/* eGroupCodec */
	AS_NUM_WAV_BUF		= 9,	/* eNumWavBufNeeded */
	AS_MUTE_CODEC		= 37,	/* eMuteCodec */
	AS_TIME_DIFF		= 35,	/* eAudManAudSubSysTimeDiff */
	AS_MAX_CODEC_NUM		= 43,	/* eMaxAudioCodecNum */
	AS_DTMF			= 25,	/* eDTMF */
	/*
	 * The 13 events the DSP sends (CallCallbacks; AS_TIME_DIFF above is
	 * the 13th, the clock query) [re/out/avc-audio/remmsg-config.c:
	 * 564-728 (AudManCallback, DeferedAudManAPICall); doc 33f §4.1].
	 */
	AS_EV_MIC_MUTE		= 7,	/* eAudioMuteChange */
	AS_EV_DOM_SPEAKER		= 8,	/* eDominantSpeakerChange */
	AS_EV_POTS_SETUP		= 17,	/* ePotsAudioSetup */
	AS_EV_AUDIO_METER		= 22,	/* eAudioMeter */
	AS_EV_MIC_METER		= 23,	/* eMicMeter */
	AS_EV_MIC_MAX		= 30,	/* eMicMaxNotify */
	AS_EV_AUDIO_MODE		= 31,	/* eAudioModeChange */
	AS_EV_PGA_SET		= 34,	/* eAudioPGASet */
	AS_EV_HAWKEYE		= 38,	/* eHawkEyeDetect */
	AS_EV_TRACE_DUMP		= 40,	/* eAudioExecTraceDump */
	AS_EV_MICPOD_DATA		= 44,	/* eMicPodTrackingData */
	AS_EV_MIC_STATE		= 10000,	/* eMicStateChangeNotify */
};

/*
 * The funcID of ACMpnx.AudioCodecApiCallIn that arms a dec/enc pair for the
 * data flow [re/out/avc-audio/audio1.c:2243 (the group: funcID 6) and
 * :2597-2600 (0x2b = eMaxAudioCodecNum at init)].  0x2a is the redundant
 * on/off of the same table [audio1.c:787].
 */
#define HDX_TM_CODEC_FUNC_GROUP		6

/*
 * ePayloadT of avc (DWARF) [re/out/avc-audio/dwarf1.txt:17].  The audio
 * payloads the DSP codec table knows [dwarf1.txt:29, doc 32 §3.4].  The
 * values are the RTP payload types, so userspace passes them through.
 */
enum {
	HDX_TM_PT_G711U		= 0,
	HDX_TM_PT_G711A		= 1,
	HDX_TM_PT_G7221_16	= 2,
	HDX_TM_PT_G7221_24	= 3,
	HDX_TM_PT_G7221_32	= 4,
	HDX_TM_PT_G728		= 5,
	HDX_TM_PT_G729A		= 6,
	HDX_TM_PT_G7221C_24	= 7,
	HDX_TM_PT_G7221C_32	= 8,
	HDX_TM_PT_G7221C_48	= 9,
	HDX_TM_PT_SIREN_24	= 10,
	HDX_TM_PT_SIREN_32	= 11,
	HDX_TM_PT_SIREN_48	= 12,
	HDX_TM_PT_SIREN22_32	= 13,
	HDX_TM_PT_SIREN22_48	= 14,
	HDX_TM_PT_SIREN22_64	= 15,
	HDX_TM_PT_G722		= 16,
	HDX_TM_PT_STEREO_48		= 17,
	HDX_TM_PT_STEREO_64		= 18,
	HDX_TM_PT_STEREO_96		= 19,
	HDX_TM_PT_STEREO22_64		= 20,
	HDX_TM_PT_STEREO22_96		= 21,
	HDX_TM_PT_STEREO22_128	= 22,
	HDX_TM_PT_SIREN_LPR		= 23,
	HDX_TM_PT_AAC_LD		= 24,
	/* the release: DeferAudioDecoderInit(kCapUndefined, idx, 0) */
	HDX_TM_PT_UNDEF		= -1,
};

/*
 * The codec table of the DSP (AudioCodecMapTable, 25 entries) [dwarf1.txt:29].
 * The frame size in bytes and the sample rate the DSP uses for each payload:
 * the write() of the character device is checked against the frame size and
 * the read() knows how big a frame of the encoder is.
 */
struct hdx_tm_codec_map {
	int payload;
	const char *name;
	unsigned int bit_rate;		/* kbit/s */
	unsigned int bytes_per_frame;
	unsigned int ms_per_frame;	/* 1 (G.711/G.722) or 20 */
	unsigned int sample_rate;	/* kHz */
	unsigned int channels;		/* 1 or 2 */
};

struct hdx_tm;
struct hdx_tm_cdev;
struct hdx_tm_clink;
struct hdx_tm_mic;
struct hdx_tm_ctl;

/*
 * One 20 ms buffer of the WavPlayer: the header space (PacketDescT) plus the
 * PCM.  Owned by the chip, used by the playback workqueue.
 */
struct hdx_tm_stream {
	struct hdx_tm *chip;
	int player;			/* the WavPlayer (0..2) = the substream */
	struct snd_pcm_substream *substream;
	struct delayed_work work;
	bool running;
	bool chain_open;
	unsigned int chain_rate;
	unsigned int frames_per_buf;	/* 20 ms */
	snd_pcm_uframes_t hw_ptr;	/* frames handed to the DSP */
	snd_pcm_uframes_t period_pos;
	u8 *buf;			/* header space + PCM of one buffer */
	int vol;			/* "WavPlayer Playback Volume": 0 (mute) .. 60 (0 dB) */
};

/*
 * One TX slot of the DSP: the ASDOut[i] channel the encoder of the slot i
 * feeds, and the cookie the DSP sends the encoded frames to ("CALL Input
 * <cookie>").  The input callback is registered at probe (the DSP is
 * addressed by the cookie of tm1700_mod_create) and looks up the open
 * channel in @chan.
 */
struct hdx_tm_codec_tx {
	struct hdx_tm *chip;
	int slot;			/* the encoder slot (0..4) */
	u32 handle;			/* the ASDOut[slot] of the DSP */
	u32 cookie;			/* the host callback of the ASDOut */
	struct hdx_tm_codec *chan;	/* the open channel on this slot */
};

/*
 * One open of /dev/hdx_tmN: a pair of codec slots of the DSP (a decoder and
 * an encoder) that forward encoded frames without conversion [doc 32 §3.4].
 *
 *  - write() sends the encoded frames to the decoder (the ASDIn[dec_idx] of
 *    the DSP), which mixes the PCM into the loudspeaker;
 *  - read() receives the encoded frames of the encoder (the ASDOut[enc_idx]
 *    of the DSP, fed by the mic/ASDOut), queued by the input callback.
 */
struct hdx_tm_codec {
	struct hdx_tm *chip;
	struct inode *inode;		/* the open file, to verify the fops */
	u32 dec_idx;			/* the decoder slot (ASDIn index) */
	u32 enc_idx;			/* the encoder slot (ASDOut index) */
	int payload;			/* the selected ePayloadT */
	bool chain_open;		/* the dec/enc pair is armed */
	u8 muted;			/* eMuteCodec state: bit0 dec, bit1 enc */
	/* the encoded frames of the encoder, queued for read() */
	struct list_head tx_head;
	spinlock_t tx_lock;
	wait_queue_head_t tx_wait;
	unsigned int tx_bytes;		/* the bytes queued */
};

/*
 * The chip: one per TriMedia DSP.  The tm pointer is the transport
 * (tm1700_rproc), the handles are the modules the factory init cloned on the
 * DSP.  The codec path reuses the tm, the AudioSubsys handle (ApiReceive),
 * the ACMpnx handle (Defer*Init / AudioCodecApiCallIn) and the ASDIn/ASDOut
 * data channels.
 */
struct hdx_tm {
	struct tm1700 *tm;
	struct snd_card *card;
	struct snd_pcm *pcm;
	struct workqueue_struct *wq;
	struct mutex lock;

	u32 as_handle, as_cookie;	/* AudioSubsys */
	u32 wav_handle[NUM_WAVPLAYERS], wav_cookie;
	struct hdx_tm_stream play[NUM_WAVPLAYERS];	/* one per substream */

	/* the codec chain of the DSP [doc 32 §3.4] */
	u32 acm_handle;			/* ACMpnx (the AudioCodecMan) */
	u32 asd_in[HDX_TM_NUM_CODECS];	/* ASDIn[i]: the RX data of the dec i */
	struct hdx_tm_codec_tx tx[HDX_TM_NUM_CODECS]; /* ASDOut[i] + cookie */
	bool dec_used[HDX_TM_NUM_CODECS];
	bool enc_used[HDX_TM_NUM_CODECS];

	/* the character device /dev/hdx_tmN [doc 32 §8] */
	struct class *tm_class;	/* the class "hdx_tm" (the codec path owns it) */
	struct hdx_tm_cdev *cd;	/* the cdev + node of this chip */
	dev_t tm_devt;		/* the dev_t of the device node of this chip */
	int tm_instance;	/* the N of /dev/hdx_tmN */

	/* the private state of the other paths (their own files) */
	struct hdx_tm_clink *clink;	/* the CLink2 telephony */
	struct hdx_tm_mic *mic;		/* the MicQuery + IPS tap */
	struct hdx_tm_ctl *ctl;		/* the remaining control ops */
	struct hdx_tm_mixer *mixer;	/* the ApiReceive/event controls */
};

/*
 * hdx_tm_codec_tx_input - the input callback of an ASDOut[slot] cookie
 *
 * The DSP sends the encoded frames of the encoder of @slot to this callback
 * ("CALL Input <cookie>", mode 1) [doc 32 §8].  It queues the frame in the
 * open channel of the slot and wakes a blocked read().  Runs in the context
 * of the tm1700 poll workqueue (process context).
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
			    const void *data, size_t len);

/*
 * hdx_tm_codec_probe - create the character device of the codec path
 *
 * Registers the class "hdx_tm" and the device node /dev/hdx_tm<instance>
 * (the ti_davinci_hd pattern: the cdev before the node, so there is never a
 * node without a cdev behind it).  Called from the auxiliary probe, after
 * the factory init (the ASDIn/ASDOut handles and the ACMpnx must exist).
 *
 * :param chip: the chip, with the tm and the cloned handles ready
 * :type chip: struct hdx_tm
 * :returns: 0 on success, a negative errno otherwise
 * :rtype: int
 */
int hdx_tm_codec_probe(struct hdx_tm *chip, struct device *dev);

/*
 * hdx_tm_codec_remove - destroy the character device of the codec path
 *
 * The inverse of hdx_tm_codec_probe(): the device node, the cdev and (on the
 * last chip) the class.  Called from the auxiliary remove, before the tm
 * cookies are dropped.
 *
 * :param chip: the chip
 * :type chip: struct hdx_tm
 */
void hdx_tm_codec_remove(struct hdx_tm *chip);

/*
 * hdx_tm_clink_init - clone the CLink2 module of the DSP ("EClink")
 *
 * Registers its CallCallbacks cookie (the call/conference state
 * notifications go to tm1700_emit_event) and clones the module
 * (tm1700_mod_create).  Must run BEFORE the AudioSubsys is created: the
 * audio task of the DSP waits for it while the AudioSubsys initializes.
 *
 * :param chip: the chip, with the tm ready
 * :type chip: struct hdx_tm
 * :returns: 0 on success, a negative errno otherwise
 * :rtype: int
 */
int hdx_tm_clink_init(struct hdx_tm *chip);

/*
 * hdx_tm_clink_sync - CLink2SyncInit(0), the start of the mic pod discovery
 *
 * What SysMsgInit of avc does after the audio modules are created.
 *
 * :param chip: the chip, after hdx_tm_clink_init()
 * :type chip: struct hdx_tm
 * :returns: 0, an eErrorT of the DSP or a negative errno
 * :rtype: int
 */
int hdx_tm_clink_sync(struct hdx_tm *chip);

/*
 * hdx_tm_mixer_pod_added - a pod joined the CLink2 chain: if the room is
 * muted, assert the mute again (eAudioInputs 0) so that the pod's LED follows
 *
 * :param chip: the chip
 * :type chip: struct hdx_tm
 */
void hdx_tm_mixer_pod_added(struct hdx_tm *chip);

/*
 * hdx_tm_clink_probe - create the CLink2 telephony interface
 *
 * Creates the character device of the call control (the ioctls of the
 * CLink2 functions) for the module of hdx_tm_clink_init().  Called from
 * the auxiliary probe, after the factory init and the codec path.
 *
 * :param chip: the chip, with the tm ready
 * :type chip: struct hdx_tm
 * :param dev: the device, for the devres and the node
 * :type dev: struct device
 * :returns: 0 on success, a negative errno otherwise
 * :rtype: int
 */
int hdx_tm_clink_probe(struct hdx_tm *chip, struct device *dev);

/*
 * hdx_tm_clink_remove - destroy the CLink2 telephony interface
 *
 * The inverse of hdx_tm_clink_probe(): the device node, the cookie and the
 * cloned module.  Called from the auxiliary remove, before the tm cookies
 * are dropped.
 *
 * :param chip: the chip
 * :type chip: struct hdx_tm
 */
void hdx_tm_clink_remove(struct hdx_tm *chip);

/*
 * hdx_tm_mic_probe - create the mic interface (MicQuery + IPS tap)
 *
 * Creates the character device that queries the state of a mic (the
 * MicQuery RPC, answered by the eMicStateChangeNotify event) and taps the
 * raw PCM of the DSP (the eSetIPSFlag + the Input buffers of the IPS
 * channel).  Called from the auxiliary probe, after the factory init.
 *
 * :param chip: the chip, with the tm and the AudioSubsys handle ready
 * :type chip: struct hdx_tm
 * :param dev: the device, for the devres and the node
 * :type dev: struct device
 * :returns: 0 on success, a negative errno otherwise
 * :rtype: int
 */
int hdx_tm_mic_probe(struct hdx_tm *chip, struct device *dev);

/* the ALSA capture of the IPS tap (snd-hdx-trimedia-mic.c) */
extern const struct snd_pcm_ops hdx_tm_capture_ops;
/*
 * The capture: PCM device 0 is the room (the send mix), with
 * HDX_TM_CAP_SUBDEVS subdevices that get the same audio; devices 1 (Line
 * In), 2 (VCR In) and 3 (LapTop) are made by hdx_tm_cap_pcms_new() (mic.c).
 */
#define HDX_TM_CAP_SUBDEVS	4
int hdx_tm_cap_pcms_new(struct hdx_tm *chip);

/*
 * hdx_tm_mic_remove - destroy the mic interface
 *
 * The inverse of hdx_tm_mic_probe().  Called from the auxiliary remove,
 * before the tm cookies are dropped.
 *
 * :param chip: the chip
 * :type chip: struct hdx_tm
 */
void hdx_tm_mic_remove(struct hdx_tm *chip);

/*
 * hdx_tm_ctl_probe - create the control-ops interface
 *
 * Creates the character device that exposes the remaining ApiReceive
 * sub-functions of the AudioSubsys (DTMF, test tone, lip-sync delays, PGA,
 * audio inputs, call mix, stats) as ioctls.  Called from the auxiliary
 * probe, after the factory init.
 *
 * :param chip: the chip, with the tm and the AudioSubsys handle ready
 * :type chip: struct hdx_tm
 * :param dev: the device, for the devres and the node
 * :type dev: struct device
 * :returns: 0 on success, a negative errno otherwise
 * :rtype: int
 */
int hdx_tm_ctl_probe(struct hdx_tm *chip, struct device *dev);

/*
 * hdx_tm_ctl_remove - destroy the control-ops interface
 *
 * The inverse of hdx_tm_ctl_probe().  Called from the auxiliary remove,
 * before the tm cookies are dropped.
 *
 * :param chip: the chip
 * :type chip: struct hdx_tm
 */
void hdx_tm_ctl_remove(struct hdx_tm *chip);

/*
 * hdx_tm_mixer_add - the ALSA controls of the ApiReceive ops and events
 *
 * The input switches, the test tone, the call mix, the DTMF tone, the
 * meters and the mic count (snd-hdx-trimedia-mixer.c) [doc 33f §9.1].
 * Called from the auxiliary probe, before snd_card_register().
 *
 * :param chip: the chip, with the card and the AudioSubsys handle ready
 * :type chip: struct hdx_tm
 * :param dev: the device, for the devres
 * :type dev: struct device
 * :returns: 0 on success, a negative errno otherwise
 * :rtype: int
 */
int hdx_tm_mixer_add(struct hdx_tm *chip, struct device *dev);

/*
 * hdx_tm_mixer_event - update the controls an AudioSubsys event moves
 *
 * :param chip: the chip
 * :type chip: struct hdx_tm
 * :param args: args[0] = the event index, args[1..5] = arg0..arg4
 * :type args: const int[6]
 */
void hdx_tm_mixer_event(struct hdx_tm *chip, const int args[6]);

#endif /* __SND_HDX_TRIMEDIA_H */
