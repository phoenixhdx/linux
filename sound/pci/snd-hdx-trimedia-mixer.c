// SPDX-License-Identifier: GPL-2.0
/*
 * The ALSA controls of the HDX TriMedia that are not configuration items:
 * the ApiReceive ops and the events of the AudioSubsys that map onto a
 * mixer control [doc 33f §9.1].  The 40 configuration controls live in
 * snd-hdx-trimedia-main.c (snd-hdx-trimedia-cfgtab.h); these complete the
 * surface:
 *
 *   Mic / VCR / Media / Share Capture Switch
 *		eAudioInputs (21): a0 = the input (0 mics, 1 VCR, 2 media,
 *		3 share), a1 = 1 active / 0 muted, a2 = 100 (mics only: keep the
 *		lock; INFERRED) [doc 33f §3, row 21].  The DSP reports a mute of
 *		the mics it decided itself (the mic pod button) with
 *		eAudioMuteChange (7): the switch follows it and is notified.
 *   Test Tone	eTestTone (24): Off / Left / Right / Both = a0 0 or 1 and
 *		a1 1, 2, 3 [remmsg-config.c:803-843 (ToneCmd)].
 *   Call Mix	eSetAudioCallMix (28): the eClink2ActiveCallScenariosT 0..4
 *		[audio1.c:2689-2694; remmsg-config.c:976-1037].
 *   DTMF Tone	eDTMF (25) with the defaults of avc (levels 2.0 and 1.6 as
 *		float bits, 120 ms, near and far end); Off = eDTMFOff (26).
 *		Every put of a digit plays it, also the same one again.
 *   ... Peak Meter
 *		eAudioMeter (22): the 14 int8 of the event, as 7 stereo
 *		controls; Mic Pod Peak Meter [0..4] = eMicMeter (23).  Read
 *		only and VOLATILE: a read asks the DSP (all arguments 0, at
 *		most once every 20 ms, like avc) and returns the last event,
 *		so the value is one query old [doc 33f §3 note "Medidores"].
 *		The unit is unknown (dBFS?) [HDX]: the range is the int8.
 *   Mic Count	eMicMaxNotify (30): read only, notified on change.
 *
 * The cached values are what the host last sent: the DSP has no query for
 * them (the defaults until the first put are a guess: inputs active, tone
 * off, call mix None).
 */

#include <linux/jiffies.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <sound/control.h>
#include <sound/core.h>
#include <sound/tlv.h>

#include "snd-hdx-trimedia.h"

#define AS_AUDIO_INPUTS		21	/* eAudioInputs */
#define AS_TEST_TONE		24	/* eTestTone */
#define AS_DTMF_OFF		26	/* eDTMFOff */
#define AS_CALL_MIX		28	/* eSetAudioCallMix */

#define DTMF_LEV0		0x40000000	/* 2.0f */
#define DTMF_LEV1		0x3fcccccd	/* 1.6f */
#define DTMF_MS			120

#define METER_PERIOD		msecs_to_jiffies(20)

struct hdx_tm_mixer {
	spinlock_t lock;
	s8 meter[14];			/* eAudioMeter, in the order of the event */
	s8 mic_meter[10];		/* eMicMeter: left0, right0 ... right4 */
	unsigned long meter_q, mic_q;	/* jiffies of the last query */
	bool meter_asked, mic_asked;
	int input[4];			/* eAudioInputs: 1 active */
	int tone, call_mix, dtmf;
	int mic_count;
	struct snd_kcontrol *kc_mic, *kc_count;
};

static const char *const input_name[4] = {
	"Mic Capture Switch", "VCR Capture Switch",
	"Media Capture Switch", "Share Capture Switch",
};

/* eAudioMeter in pairs: micleft/right, lineinleft/right, ... farendleft/right */
static const char *const meter_name[7] = {
	"Mic Peak Meter", "Line In Peak Meter", "Line Out Peak Meter",
	"Media In Peak Meter", "VCR In Peak Meter", "VCR Out Peak Meter",
	"Far End Peak Meter",
};

static const char *const tone_items[] = { "Off", "Left", "Right", "Both" };
static const char *const call_mix_items[] = {
	"Voice (Onyx)", "Voice", "Video", "Voice+Video", "None",
};
static const char *const dtmf_items[] = {
	"Off", "0", "1", "2", "3", "4", "5", "6", "7", "8", "9", "*", "#",
};

static int hdx_tm_mixer_api(struct hdx_tm *chip, int op, int a0, int a1, int a2,
			    int a3, int a4)
{
	int err = tm1700_call(chip->tm, 0, chip->as_handle, "ApiReceive", NULL, 0,
			      "%d %d %d %d %d %d", op, a0, a1, a2, a3, a4);

	return err > 0 ? -EIO : err;
}

/* -------------------------------------------------------------------- */
/* the inputs (21)                                                       */

static int input_get(struct snd_kcontrol *kc, struct snd_ctl_elem_value *uv)
{
	struct hdx_tm *chip = snd_kcontrol_chip(kc);

	uv->value.integer.value[0] = READ_ONCE(chip->mixer->input[kc->private_value]);
	return 0;
}

static int input_put(struct snd_kcontrol *kc, struct snd_ctl_elem_value *uv)
{
	struct hdx_tm *chip = snd_kcontrol_chip(kc);
	struct hdx_tm_mixer *mx = chip->mixer;
	int in = kc->private_value, on = !!uv->value.integer.value[0], ret;

	if (on == READ_ONCE(mx->input[in]))
		return 0;
	ret = hdx_tm_mixer_api(chip, AS_AUDIO_INPUTS, in, on, in ? 0 : 100, 0, 0);
	if (ret)
		return ret;
	WRITE_ONCE(mx->input[in], on);
	return 1;
}

/*
 * A pod joined the chain (CLink2DeviceList, created = 1): the firmware
 * sends it the global mute on discovery ("CLinkDEP: sending mute of N"),
 * but the host asserts it again when the room is muted so that its LED
 * can never come up green on a muted room.  Runs in the tm1700 poll work
 * (the handlers of the DSP's messages): tm1700_post, no answer awaited.
 */
void hdx_tm_mixer_pod_added(struct hdx_tm *chip)
{
	struct hdx_tm_mixer *mx = chip->mixer;

	if (!mx || READ_ONCE(mx->input[0]))
		return;
	tm1700_post(chip->tm, 0, chip->as_handle, "ApiReceive", "%d %d %d %d %d %d",
		    AS_AUDIO_INPUTS, 0, 0, 100, 0, 0);
}

/* -------------------------------------------------------------------- */
/* the enumerated ones: test tone (24), call mix (28), DTMF (25/26)      */

static int tone_info(struct snd_kcontrol *kc, struct snd_ctl_elem_info *ui)
{
	return snd_ctl_enum_info(ui, 1, ARRAY_SIZE(tone_items), tone_items);
}

static int tone_get(struct snd_kcontrol *kc, struct snd_ctl_elem_value *uv)
{
	struct hdx_tm *chip = snd_kcontrol_chip(kc);

	uv->value.enumerated.item[0] = READ_ONCE(chip->mixer->tone);
	return 0;
}

static int tone_put(struct snd_kcontrol *kc, struct snd_ctl_elem_value *uv)
{
	struct hdx_tm *chip = snd_kcontrol_chip(kc);
	unsigned int v = uv->value.enumerated.item[0];
	int ret;

	if (v >= ARRAY_SIZE(tone_items))
		return -EINVAL;
	if (v == READ_ONCE(chip->mixer->tone))
		return 0;
	/* a0 = 1 on / 0 off, a1 = 1 left, 2 right, 3 both (the default) */
	ret = hdx_tm_mixer_api(chip, AS_TEST_TONE, v != 0, v ? v : 3, 0, 0, 0);
	if (ret)
		return ret;
	WRITE_ONCE(chip->mixer->tone, v);
	return 1;
}

static int call_mix_info(struct snd_kcontrol *kc, struct snd_ctl_elem_info *ui)
{
	return snd_ctl_enum_info(ui, 1, ARRAY_SIZE(call_mix_items), call_mix_items);
}

static int call_mix_get(struct snd_kcontrol *kc, struct snd_ctl_elem_value *uv)
{
	struct hdx_tm *chip = snd_kcontrol_chip(kc);

	uv->value.enumerated.item[0] = READ_ONCE(chip->mixer->call_mix);
	return 0;
}

static int call_mix_put(struct snd_kcontrol *kc, struct snd_ctl_elem_value *uv)
{
	struct hdx_tm *chip = snd_kcontrol_chip(kc);
	unsigned int v = uv->value.enumerated.item[0];
	int ret;

	if (v >= ARRAY_SIZE(call_mix_items))
		return -EINVAL;
	if (v == READ_ONCE(chip->mixer->call_mix))
		return 0;
	ret = hdx_tm_mixer_api(chip, AS_CALL_MIX, v, 0, 0, 0, 0);
	if (ret)
		return ret;
	WRITE_ONCE(chip->mixer->call_mix, v);
	return 1;
}

static int dtmf_info(struct snd_kcontrol *kc, struct snd_ctl_elem_info *ui)
{
	return snd_ctl_enum_info(ui, 1, ARRAY_SIZE(dtmf_items), dtmf_items);
}

static int dtmf_get(struct snd_kcontrol *kc, struct snd_ctl_elem_value *uv)
{
	struct hdx_tm *chip = snd_kcontrol_chip(kc);

	uv->value.enumerated.item[0] = READ_ONCE(chip->mixer->dtmf);
	return 0;
}

static int dtmf_put(struct snd_kcontrol *kc, struct snd_ctl_elem_value *uv)
{
	struct hdx_tm *chip = snd_kcontrol_chip(kc);
	unsigned int v = uv->value.enumerated.item[0];
	int old = READ_ONCE(chip->mixer->dtmf), ret;

	if (v >= ARRAY_SIZE(dtmf_items))
		return -EINVAL;
	if (!v)
		ret = old ? hdx_tm_mixer_api(chip, AS_DTMF_OFF, 0, 0, 0, 0, 0) : 0;
	else
		ret = hdx_tm_mixer_api(chip, AS_DTMF, dtmf_items[v][0], DTMF_LEV0,
				       DTMF_LEV1, DTMF_MS, 0);
	if (ret)
		return ret;
	WRITE_ONCE(chip->mixer->dtmf, v);
	return v != old;
}

/* -------------------------------------------------------------------- */
/* the meters (22, 23) and the mic count (30)                            */

/*
 * The meters in dBFS.  The DSP's unit is dB relative to -20 dBFS: INFERIDO
 * on the HDX 7000 (2026-10-29), the DSP test tone, -6.8 dBFS peak on the
 * LineOut test point, read 13 and silence -20 (its floor, -40 dBFS).  The
 * driver subtracts the 20 (meter_dbfs) so that the controls read dBFS.
 */
static const DECLARE_TLV_DB_SCALE(meter_tlv, -12800, 100, 0);

static s8 meter_dbfs(s8 raw)
{
	return raw <= -108 ? -128 : raw - 20;
}

static int meter_info(struct snd_kcontrol *kc, struct snd_ctl_elem_info *ui)
{
	ui->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	ui->count = 2;
	ui->value.integer.min = -128;
	ui->value.integer.max = 127;
	return 0;
}

/* ask the DSP (at most every METER_PERIOD): the event comes later */
static void meter_ask(struct hdx_tm *chip, int op, unsigned long *last, bool *asked)
{
	struct hdx_tm_mixer *mx = chip->mixer;
	unsigned long now = jiffies, flags;
	bool go;

	spin_lock_irqsave(&mx->lock, flags);
	go = !*asked || time_after_eq(now, *last + METER_PERIOD);
	if (go) {
		*last = now;
		*asked = true;
	}
	spin_unlock_irqrestore(&mx->lock, flags);
	if (go)
		tm1700_post(chip->tm, 0, chip->as_handle, "ApiReceive",
			    "%d %d %d %d %d %d", op, 0, 0, 0, 0, 0);
}

static int meter_get(struct snd_kcontrol *kc, struct snd_ctl_elem_value *uv)
{
	struct hdx_tm *chip = snd_kcontrol_chip(kc);
	struct hdx_tm_mixer *mx = chip->mixer;
	unsigned int i = kc->private_value;
	unsigned long flags;

	meter_ask(chip, AS_EV_AUDIO_METER, &mx->meter_q, &mx->meter_asked);
	spin_lock_irqsave(&mx->lock, flags);
	uv->value.integer.value[0] = mx->meter[2 * i];
	uv->value.integer.value[1] = mx->meter[2 * i + 1];
	spin_unlock_irqrestore(&mx->lock, flags);
	return 0;
}

static int mic_meter_get(struct snd_kcontrol *kc, struct snd_ctl_elem_value *uv)
{
	struct hdx_tm *chip = snd_kcontrol_chip(kc);
	struct hdx_tm_mixer *mx = chip->mixer;
	unsigned int i = snd_ctl_get_ioff(kc, &uv->id);
	unsigned long flags;

	meter_ask(chip, AS_EV_MIC_METER, &mx->mic_q, &mx->mic_asked);
	spin_lock_irqsave(&mx->lock, flags);
	uv->value.integer.value[0] = mx->mic_meter[2 * i];
	uv->value.integer.value[1] = mx->mic_meter[2 * i + 1];
	spin_unlock_irqrestore(&mx->lock, flags);
	return 0;
}

static int count_info(struct snd_kcontrol *kc, struct snd_ctl_elem_info *ui)
{
	ui->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	ui->count = 1;
	ui->value.integer.min = 0;
	ui->value.integer.max = 64;
	return 0;
}

static int count_get(struct snd_kcontrol *kc, struct snd_ctl_elem_value *uv)
{
	struct hdx_tm *chip = snd_kcontrol_chip(kc);

	uv->value.integer.value[0] = READ_ONCE(chip->mixer->mic_count);
	return 0;
}

/* -------------------------------------------------------------------- */

/*
 * hdx_tm_mixer_event - the events of the AudioSubsys that move a control
 *
 * Called by the event handler of the main path (the tm1700 poll work,
 * process context) with @args[0] = the index and @args[1..5] = arg0..arg4.
 */
void hdx_tm_mixer_event(struct hdx_tm *chip, const int args[6])
{
	struct hdx_tm_mixer *mx = chip->mixer;
	unsigned long flags;
	int i, v;

	if (!mx)
		return;
	switch (args[0]) {
	case AS_EV_MIC_MUTE:
		v = !args[1];
		if (xchg(&mx->input[0], v) != v && mx->kc_mic)
			snd_ctl_notify(chip->card, SNDRV_CTL_EVENT_MASK_VALUE, &mx->kc_mic->id);
		break;
	case AS_EV_MIC_MAX:
		v = args[1];
		if (xchg(&mx->mic_count, v) != v && mx->kc_count)
			snd_ctl_notify(chip->card, SNDRV_CTL_EVENT_MASK_VALUE, &mx->kc_count->id);
		break;
	case AS_EV_AUDIO_METER:
		/* 14 int8 packed in arg0..arg3, low byte first */
		spin_lock_irqsave(&mx->lock, flags);
		for (i = 0; i < 14; i++)
			mx->meter[i] = meter_dbfs((s8)((u32)args[1 + i / 4] >> (8 * (i % 4))));
		spin_unlock_irqrestore(&mx->lock, flags);
		break;
	case AS_EV_MIC_METER:
		/* left/right 0..4: bytes 0 and 2 of arg0..arg4 */
		spin_lock_irqsave(&mx->lock, flags);
		for (i = 0; i < 10; i++)
			mx->mic_meter[i] = meter_dbfs((s8)((u32)args[1 + i / 2] >> (16 * (i & 1))));
		spin_unlock_irqrestore(&mx->lock, flags);
		break;
	}
}

static int add(struct hdx_tm *chip, const struct snd_kcontrol_new *kn,
	       struct snd_kcontrol **out)
{
	struct snd_kcontrol *kc = snd_ctl_new1(kn, chip);
	int ret = snd_ctl_add(chip->card, kc);

	if (!ret && out)
		*out = kc;
	return ret;
}

/*
 * hdx_tm_mixer_add - add the controls of this file to the card
 *
 * Called from the auxiliary probe, before snd_card_register().
 */
int hdx_tm_mixer_add(struct hdx_tm *chip, struct device *dev)
{
	struct hdx_tm_mixer *mx;
	struct snd_kcontrol_new kn;
	int i, ret;

	mx = devm_kzalloc(dev, sizeof(*mx), GFP_KERNEL);
	if (!mx)
		return -ENOMEM;
	spin_lock_init(&mx->lock);
	for (i = 0; i < 4; i++)
		mx->input[i] = 1;
	mx->call_mix = 4;		/* None */
	for (i = 0; i < 14; i++)
		mx->meter[i] = -128;
	for (i = 0; i < 10; i++)
		mx->mic_meter[i] = -128;
	chip->mixer = mx;

	for (i = 0; i < 4; i++) {
		kn = (struct snd_kcontrol_new) {
			.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
			.name = input_name[i],
			.info = snd_ctl_boolean_mono_info,
			.get = input_get,
			.put = input_put,
			.private_value = i,
		};
		ret = add(chip, &kn, i ? NULL : &mx->kc_mic);
		if (ret)
			return ret;
	}

	kn = (struct snd_kcontrol_new) {
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER, .name = "Test Tone",
		.info = tone_info, .get = tone_get, .put = tone_put,
	};
	ret = add(chip, &kn, NULL);
	if (ret)
		return ret;
	kn = (struct snd_kcontrol_new) {
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER, .name = "Call Mix",
		.info = call_mix_info, .get = call_mix_get, .put = call_mix_put,
	};
	ret = add(chip, &kn, NULL);
	if (ret)
		return ret;
	kn = (struct snd_kcontrol_new) {
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER, .name = "DTMF Tone",
		.info = dtmf_info, .get = dtmf_get, .put = dtmf_put,
	};
	ret = add(chip, &kn, NULL);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(meter_name); i++) {
		kn = (struct snd_kcontrol_new) {
			.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
			.name = meter_name[i],
			.access = SNDRV_CTL_ELEM_ACCESS_READ | SNDRV_CTL_ELEM_ACCESS_VOLATILE |
				  SNDRV_CTL_ELEM_ACCESS_TLV_READ,
			.info = meter_info,
			.get = meter_get,
			.tlv.p = meter_tlv,
			.private_value = i,
		};
		ret = add(chip, &kn, NULL);
		if (ret)
			return ret;
	}
	kn = (struct snd_kcontrol_new) {
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Mic Pod Peak Meter",
		.count = 5,
		.access = SNDRV_CTL_ELEM_ACCESS_READ | SNDRV_CTL_ELEM_ACCESS_VOLATILE |
			  SNDRV_CTL_ELEM_ACCESS_TLV_READ,
		.info = meter_info,
		.get = mic_meter_get,
		.tlv.p = meter_tlv,
	};
	ret = add(chip, &kn, NULL);
	if (ret)
		return ret;
	kn = (struct snd_kcontrol_new) {
		.iface = SNDRV_CTL_ELEM_IFACE_MIXER,
		.name = "Mic Count",
		.access = SNDRV_CTL_ELEM_ACCESS_READ | SNDRV_CTL_ELEM_ACCESS_VOLATILE,
		.info = count_info,
		.get = count_get,
	};
	return add(chip, &kn, &mx->kc_count);
}
