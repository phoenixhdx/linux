// SPDX-License-Identifier: GPL-2.0
/*
 * The control-ops path of the HDX TriMedia audio: a character device
 * (/dev/hdx_tm_ctl<N>, class "hdx_tm") that forwards the remaining
 * ApiReceive sub-functions of the AudioSubsys to the DSP — the control
 * operations the other paths do not use [doc 32 §3.1].
 *
 * The WavPlayer path (snd-hdx-trimedia-main.c) uses eWavPlayerMWMChainSetup
 * (4), eNumWavBufNeeded (9) and answers eAudManAudSubSysTimeDiff (35); the
 * codec path (snd-hdx-trimedia-codec.c) uses eMWMOutputSubChanAllocAndSetup
 * (0), eMWMInputSubChanAllocAndSetup (1), eEncoderReleaseAndSetAudioState
 * (2), eDecoderReleaseAndSetAudioState (3), eGroupCodec (6), eMuteCodec (37)
 * and eMaxAudioCodecNum (43).  Everything else of the AudProxyAPIIndexT
 * [re/out/avc-audio/dwarf1.txt:1] is exposed here, as a single generic
 * ioctl (HDX_TM_CTL_IOC_OP) that sends
 *
 *     "ApiReceive <op> <a0> <a1> <a2> <a3> 0"
 *
 * and one for eDTMF (HDX_TM_CTL_IOC_DTMF), whose levels are floats and
 * whose fifth argument (a4, the where) the generic op cannot set.
 *
 * to the AudioSubsys handle (chip->as_handle), the same proxy format the
 * codec path uses [re/out/avc-audio/audio1.c:3396 (AudSysApiReceiveProxyClient);
 * proxytables-audio.txt:8].  The answer is "<eErrorT> <resto>" [audio1.c:
 * 3397-3399; doc 32 §3.1]; the ioctl returns the eErrorT parsed from it
 * (0 on success, the negative eErrorT otherwise).
 *
 * The op table, for userspace (index = AudProxyAPIIndexT [dwarf1.txt:1]):
 *
 *  5  eSetIPSFlag        a0 = 1 to enable the IPS debug tap, 0 to disable
 *                        it [audio1.c:3239 (enable, AudioStreamingTask),
 *                        :4957 (disable, DeferedAudioStreamingTaskDestroy);
 *                        doc 32 §8.2].  While enabled the DSP sends the
 *                        tapped PCM ("CALL Input <cookie>" on the AudioIPSOut
 *                        channel: [u16 BE flow][samples], audio1.c:1327-1380).
 * 10  eTalkerStateChange   a0..a3 = the talker state change; no factory call
 *                        traced (the index is valid per dwarf1.txt:1).
 * 11  eCamTrackSetup       a0..a3 = unknown; no factory call traced.  (The
 *                        "case 0x11" of DeferedAudManAPICall that opens the
 *                        POTS data channels is 0x11 = 17, ePotsAudioSetup,
 *                        not 11 [remmsg-config.c:617-623; doc 33f §4.1].)
 * 12  eCamTrackStartStop  a0 = start/stop of the camera tracking; no factory
 *                        call traced.
 * 13  eCamTrackCalibDone  a0 = the calibration done flag; no factory call
 *                        traced.
 * 14  eMoveCameraToPTZ    a0..a3 = the PTZ coordinates; no factory call
 *                        traced.
 * 15  ePresetChangeNotify camera preset change notify; no factory call
 *                        traced.
 * 16  ePresetClearNotify  camera preset clear notify; no factory call traced.
 * 18  ePotsOutMWMSetup    a0 = the packed POTS encoder setup
 *                        (flags | 0x2060) [audio1.c:1968 (AudioMan
 *                        GetEncoderOfType)].
 * 19  ePotsInMWMSetup     a0 = the packed POTS decoder setup
 *                        (flags | 0x802018) [audio1.c:1723 (AudioMan
 *                        GetDecoderOfType)].
 * 20  ePotsRelease        a0 = 2 to release the POTS decoder
 *                        [audio1.c:1476 (AudioManDecoderRelease)], 4 to
 *                        release the POTS encoder [audio1.c:1562 (AudioMan
 *                        EncoderRelease)].
 * 21  eAudioInputs        a0 = the input (1 = VCR, 2 = the media input,
 *                        3 = the shared media), a1 = 1 to unmute, 0 to
 *                        mute [audio1.c:5757/5765 (MuteVcrCmd),
 *                        remmsg-config.c:750/758 (MuteMediaCmd),
 *                        :783/791 (ShareMediaCmd)].
 * 24  eTestTone           a0 = 1 on / 0 off / 2 toggle, a1 = 1 left / 2
 *                        right [remmsg-config.c:803-843 (ToneCmd)].
 * 25  eDTMF               a0 = the DTMF digit (ASCII '0'-'9', '*', '#'),
 *                        a1 = lev0 and a2 = lev1 as the BITS of a float
 *                        (DTMFCmd scans them with "%f" into an int: its
 *                        defaults DAT_108b9554/9558 are 2.0 = 0x40000000
 *                        and 1.6 = 0x3fcccccd [gdb-control-map.txt, x/2fw
 *                        0x108b9554]; csAudioPlayDTMF's "DTMF %c 2 2 %d %d"
 *                        goes through the same "%f": 2.0, not the integer
 *                        2, which the DSP would take as a level of ~3e-45),
 *                        a3 = the duration in ms (default 0x78 = 120), a4 =
 *                        CSAudioWhere (0 near and far end, 1 near only)
 *                        [remmsg-config.c:853-889 (DTMFCmd); audio1.c:
 *                        4265-4300 (csAudioPlayDTMF)].  The generic op sends
 *                        a4 = 0; HDX_TM_CTL_IOC_DTMF fills the defaults and
 *                        a4 (hdx_tm_ctl_dtmf).
 * 26  eDTMFOff            no arguments; stops the DTMF tone ("potscal
 *                        toneoff", StopRemoteDtmf [control-map.c:127-140]).
 * 27  eGetAudioStats      a0..a3 = 0; the answer carries the audio stats
 *                        in the "<resto>" [remmsg-config.c:1047-1052
 *                        (ReportAudioStats)].
 * 28  eSetAudioCallMix    a0 = the eClink2ActiveCallScenariosT (the call
 *                        mix scenario); the factory maps "None" to
 *                        eNoCallsActive, "Voice" to eAudioCallsActiveHdx
 *                        Started, "Video" to eVideoCallsActive and
 *                        "VoiceVideo" to eMixedCallsActive
 *                        [audio1.c:2689-2694 (AudioManSetAudioCallMix),
 *                        remmsg-config.c:976-1037 (SetAudioCallMixCmd)].
 * 29  eShowAudioCallMix   a0..a3 = 0; the answer carries the current call
 *                        mix [remmsg-config.c:991 (SetAudioCallMixCmd)].
 * 32  eSetRxLipSyncDelay  a0 = the decoder slot (the proxyDataChanIndex),
 *                        a1 = an ADJUSTMENT in ms (signed, relative to the
 *                        current latency; the DSP clamps the result to
 *                        [0, max]) [audio1.c:23-87 (AdjustRxLipSync),
 *                        2749-2752 (AudioManSetDelay); doc 33f §3].
 * 33  eSetTxLipSyncDelay  a0 = the encoder slot, a1 = an adjustment in ms
 *                        [audio1.c:88-160, 2755-2756].
 * 36  eAudioPosition      a0 = -1 for all the decoders or the
 *                        proxyDataChanIndex of one, a1 = the position,
 *                        a2 = the flag [audio1.c:3095-3123 (AudioSet
 *                        Position)].
 * 39  eAudioDTD           a0..a3 = the audio DTD (dual-tone) parameters;
 *                        no factory call traced.
 * 41  eDTMFTest           a0..a3 = the DTMF test parameters; no factory
 *                        call traced.
 * 42  eAudioCodecRedundant  the factory toggles the redundant codec with
 *                        ACMpnx.AudioCodecApiCallIn(0x2a, on/off, 0, 0, 0,
 *                        0) [audio1.c:787]; the ApiReceive form is not
 *                        traced.
 *
 * The 13 inbound events are NOT ops: they arrive from the DSP through
 * CallCallbacks and the event handler of the main path publishes them as
 * uevents (HDX_TM_EVENT) or, for the clock query, answers them
 * [snd-hdx-trimedia-main.c hdx_tm_event; remmsg-config.c:564-728
 * (AudManCallback, DeferedAudManAPICall); doc 33f §4.1].  They are
 * rejected here:
 *
 *   7  eAudioMuteChange       (MIC_MUTE)
 *   8  eDominantSpeakerChange (DOM_SPEAKER)
 *  17  ePotsAudioSetup        (POTS_SETUP; avc opens POTSEncodeData /
 *                             POTSDecodeData, case 0x11 [:617-623])
 *  22  eAudioMeter            (AUDIO_METER)
 *  23  eMicMeter              (MIC_METER)
 *  30  eMicMaxNotify          (MIC_MAX)
 *  31  eAudioModeChange       (AUDIO_MODE)
 *  34  eAudioPGASet           (PGA_SET; dB = a0 * 0.5 - 95.5, applied by
 *                             avc only on the HDX 9000 [:693-709])
 *  35  eAudManAudSubSysTimeDiff (the clock query: answered by the main
 *                             path with hdx_st_now_ms() [:576-584])
 *  38  eHawkEyeDetect         (HAWKEYE)
 *  40  eAudioExecTraceDump    (TRACE_DUMP)
 *  44  eMicPodTrackingData    (MICPOD_DATA; 12 bytes avc forwards to the
 *                             EagleEye Director [:711-717])
 * 10000 eMicStateChangeNotify (MIC_STATE)
 *
 * (eAudioMeter / eMicMeter are also used by the factory as queries —
 * "ApiReceive(22/23, 0, 0, 0, 0, 0)" [remmsg-config.c:912 (MicLevelCmd),
 * :952 (MicMeterCmd)] — but per the contract of this path they are
 * inbound events and are rejected here.)
 */

#include <linux/cdev.h>
#include <linux/fs.h>
#include <linux/ioctl.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>

#include <uapi/linux/hdx_tm.h>

#include "snd-hdx-trimedia.h"

/* the class "hdx_tm" (created by the codec path, which probes first) */
static struct class *hdx_tm_class;

/*
 * The character device of one chip: the cdev (the ti_davinci_hd pattern:
 * the cdev is added before the node, so there is never a node without a
 * cdev behind it) and the chip it serves.
 */
struct hdx_tm_ctl {
	struct cdev cdev;
	struct device *node;	/* the /dev/hdx_tm_ctlN node (device_create) */
	struct hdx_tm *chip;
	dev_t devt;		/* the dev_t of the device node of this chip */
};

/* -------------------------------------------------------------------- */
/* the ioctl: the generic op of the AudioSubsys                          */

/*
 * hdx_tm_ctl_is_event - whether @op is one of the 13 inbound events
 *
 * The events the DSP sends (the CallCallbacks of the AudioSubsys, published
 * as uevents by the main path [snd-hdx-trimedia-main.c hdx_tm_event; doc 32
 * §3.3]).  They are not ops: the ioctl rejects them.
 *
 * :param op: the AudProxyAPIIndexT
 * :type op: unsigned int
 * :returns: true if @op is an inbound event
 * :rtype: bool
 */
static bool hdx_tm_ctl_is_event(unsigned int op)
{
	switch (op) {
	case AS_EV_MIC_MUTE:		/* 7 eAudioMuteChange */
	case AS_EV_DOM_SPEAKER:		/* 8 eDominantSpeakerChange */
	case AS_EV_POTS_SETUP:		/* 17 ePotsAudioSetup */
	case AS_EV_AUDIO_METER:		/* 22 eAudioMeter */
	case AS_EV_MIC_METER:		/* 23 eMicMeter */
	case AS_EV_MIC_MAX:		/* 30 eMicMaxNotify */
	case AS_EV_AUDIO_MODE:		/* 31 eAudioModeChange */
	case AS_EV_PGA_SET:		/* 34 eAudioPGASet */
	case AS_TIME_DIFF:		/* 35 eAudManAudSubSysTimeDiff */
	case AS_EV_HAWKEYE:		/* 38 eHawkEyeDetect */
	case AS_EV_TRACE_DUMP:		/* 40 eAudioExecTraceDump */
	case AS_EV_MICPOD_DATA:		/* 44 eMicPodTrackingData */
	case AS_EV_MIC_STATE:		/* 10000 eMicStateChangeNotify */
		return true;
	}
	return false;
}

/*
 * hdx_tm_ctl_op_valid - whether @op is a valid control op
 *
 * A valid op is an AudProxyAPIIndexT [dwarf1.txt:1] (0..44 or 10000) that
 * is not one of the 13 inbound events (hdx_tm_ctl_is_event).
 *
 * :param op: the AudProxyAPIIndexT
 * :type op: unsigned int
 * :returns: true if @op is a valid control op
 * :rtype: bool
 */
static bool hdx_tm_ctl_op_valid(unsigned int op)
{
	if (op > 44 && op != 10000)
		return false;
	return !hdx_tm_ctl_is_event(op);
}

/*
 * hdx_tm_ctl_api - an ApiReceive of the AudioSubsys
 *
 * The proxy format of AudioSubsys.ApiReceive is "%d %d %d %d %d %d" =
 * <index> <arg0> <arg1> <arg2> <arg3> <arg4> [re/out/avc-audio/audio1.c:3396
 * (AudSysApiReceiveProxyClient); proxytables-audio.txt:8].  The answer is
 * "<eErrorT> <resto>" [audio1.c:3397-3399; doc 32 §3.1].
 *
 * :param chip: the chip
 * :type chip: struct hdx_tm
 * :param op: the AudProxyAPIIndexT (the e* of the API)
 * :type op: u32
 * :param a0..a4: the five arguments of the API
 * :type a0..a4: u32
 * :returns: 0 on eErrorT == 0, the eErrorT (negative) otherwise
 * :rtype: int
 */
static int hdx_tm_ctl_api(struct hdx_tm *chip, u32 op,
			  u32 a0, u32 a1, u32 a2, u32 a3, u32 a4)
{
	/* tm1700_call() already parses the eErrorT (res gets only the rest) */
	int err = tm1700_call(chip->tm, 0, chip->as_handle, "ApiReceive", NULL, 0,
			"%u %u %u %u %u %u", op, a0, a1, a2, a3, a4);

	return err > 0 ? -EIO : err;
}

/*
 * hdx_tm_ctl_dtmf - eDTMF with the arguments of avc's DTMFCmd
 *
 * "ApiReceive 25 <digit> <lev0> <lev1> <duration> <where>", where lev0 and
 * lev1 are the bits of a float (DTMFCmd scans them with "%f" into an int
 * and passes the int on; its defaults are 2.0 = 0x40000000 and
 * 1.6 = 0x3fcccccd) and the duration defaults to 120 ms
 * [re/out/avc-audio/remmsg-config.c:853-889; gdb-control-map.txt, x/2fw
 * 0x108b9554].  The kernel does no float arithmetic: userspace gives the
 * bits, or 0 for the default.
 *
 * :param chip: the chip
 * :type chip: struct hdx_tm
 * :param d: the tone
 * :type d: const struct hdx_tm_ctl_dtmf *
 * :returns: 0 on eErrorT == 0, -EINVAL for a digit that is not a DTMF one,
 *   the eErrorT (negative) otherwise
 * :rtype: int
 */
static int hdx_tm_ctl_dtmf(struct hdx_tm *chip, const struct hdx_tm_ctl_dtmf *d)
{
	if (d->digit > 0x7f || !strchr("0123456789*#", d->digit) || !d->digit ||
	    d->where > 1)
		return -EINVAL;
	return hdx_tm_ctl_api(chip, AS_DTMF, d->digit,
			      d->lev0 ? d->lev0 : HDX_TM_DTMF_LEV0_DEFAULT,
			      d->lev1 ? d->lev1 : HDX_TM_DTMF_LEV1_DEFAULT,
			      d->duration ? d->duration : 120, d->where);
}

/*
 * hdx_tm_ctl_ioctl - ioctl() of /dev/hdx_tm_ctlN
 *
 *  - HDX_TM_CTL_IOC_OP (struct hdx_tm_ctl_op): forwards the op to the
 *    AudioSubsys (hdx_tm_ctl_api).  The op is validated against the
 *    AudProxyAPIIndexT table [dwarf1.txt:1] and the inbound events are
 *    rejected (they arrive as uevents, doc 33f §4.1).
 *  - HDX_TM_CTL_IOC_DTMF (struct hdx_tm_ctl_dtmf): eDTMF with the float
 *    levels and the where (hdx_tm_ctl_dtmf).
 *
 * :param filp: the open file
 * :type filp: struct file *
 * :param cmd: the ioctl
 * :type cmd: unsigned int
 * :param arg: the pointer to the struct hdx_tm_ctl_op in userspace
 * :type arg: unsigned long
 * :returns: 0 on success, a negative errno otherwise (-ENOTTY for the rest,
 * -EINVAL for an invalid op, -EIO for a transport error)
 * :rtype: long
 */
static long hdx_tm_ctl_ioctl(struct file *filp, unsigned int cmd,
			     unsigned long arg)
{
	struct hdx_tm_ctl *ctl = filp->private_data;
	struct hdx_tm_ctl_dtmf dtmf;
	struct hdx_tm_ctl_op op;
	int ret;

	switch (cmd) {
	case HDX_TM_CTL_IOC_OP:
		if (copy_from_user(&op, (void __user *)arg, sizeof(op)))
			return -EFAULT;
		if (!hdx_tm_ctl_op_valid(op.op))
			return -EINVAL;
		mutex_lock(&ctl->chip->lock);
		ret = hdx_tm_ctl_api(ctl->chip, op.op, op.a0, op.a1, op.a2, op.a3, 0);
		mutex_unlock(&ctl->chip->lock);
		return ret;
	case HDX_TM_CTL_IOC_DTMF:
		if (copy_from_user(&dtmf, (void __user *)arg, sizeof(dtmf)))
			return -EFAULT;
		mutex_lock(&ctl->chip->lock);
		ret = hdx_tm_ctl_dtmf(ctl->chip, &dtmf);
		mutex_unlock(&ctl->chip->lock);
		return ret;
	}
	return -ENOTTY;
}

/*
 * hdx_tm_ctl_open - open() of /dev/hdx_tm_ctlN
 *
 * Sets the private data to the ctl of the chip (the cdev).
 *
 * :param inode: the inode of the device
 * :type inode: struct inode *
 * :param filp: the file
 * :type filp: struct file *
 * :returns: 0
 * :rtype: int
 */
static int hdx_tm_ctl_open(struct inode *inode, struct file *filp)
{
	struct hdx_tm_ctl *ctl = container_of(inode->i_cdev, struct hdx_tm_ctl, cdev);

	filp->private_data = ctl;
	return 0;
}

/*
 * hdx_tm_ctl_release - release() of /dev/hdx_tm_ctlN
 *
 * The ctl is per-chip (not per-open), so there is nothing to free.
 *
 * :param inode: the inode of the device
 * :type inode: struct inode *
 * :param filp: the file
 * :type filp: struct file *
 * :returns: 0
 * :rtype: int
 */
static int hdx_tm_ctl_release(struct inode *inode, struct file *filp)
{
	return 0;
}

static const struct file_operations hdx_tm_ctl_fops = {
	.owner = THIS_MODULE,
	.open = hdx_tm_ctl_open,
	.release = hdx_tm_ctl_release,
	.unlocked_ioctl = hdx_tm_ctl_ioctl,
	.llseek = noop_llseek,
};

/* -------------------------------------------------------------------- */
/* the probe / remove of the character device                            */

int hdx_tm_ctl_probe(struct hdx_tm *chip, struct device *dev)
{
	struct hdx_tm_ctl *ctl;
	int ret;

	/* the class "hdx_tm" (created by the codec path, which probes first) */
	hdx_tm_class = chip->tm_class;
	if (!hdx_tm_class)
		return -ENODEV;

	ctl = kzalloc(sizeof(*ctl), GFP_KERNEL);
	if (!ctl) {
		ret = -ENOMEM;
		goto err_class;
	}
	ctl->chip = chip;
	chip->ctl = ctl;

	ret = alloc_chrdev_region(&ctl->devt, 0, 1, "hdx_tm_ctl");
	if (ret)
		goto err_ctl;
	cdev_init(&ctl->cdev, &hdx_tm_ctl_fops);
	ctl->cdev.owner = THIS_MODULE;
	ret = cdev_add(&ctl->cdev, ctl->devt, 1);
	if (ret)
		goto err_devt;
	ctl->node = device_create(hdx_tm_class, dev, ctl->devt, NULL,
				  "hdx_tm_ctl%d", chip->tm_instance);
	if (IS_ERR(ctl->node)) {
		ret = PTR_ERR(ctl->node);
		ctl->node = NULL;
		goto err_cdev;
	}
	return 0;
err_cdev:
	cdev_del(&ctl->cdev);
err_devt:
	unregister_chrdev_region(ctl->devt, 1);
	ctl->devt = 0;
err_ctl:
	kfree(ctl);
	chip->ctl = NULL;
err_class:
	hdx_tm_class = NULL;
	return ret;
}

void hdx_tm_ctl_remove(struct hdx_tm *chip)
{
	struct hdx_tm_ctl *ctl = chip->ctl;

	if (!ctl)
		return;
	if (ctl->node)
		device_destroy(hdx_tm_class, ctl->devt);
	cdev_del(&ctl->cdev);
	unregister_chrdev_region(ctl->devt, 1);
	kfree(ctl);
	chip->ctl = NULL;
	hdx_tm_class = NULL;
}

MODULE_DESCRIPTION("the control-ops path of the HDX TriMedia audio: /dev/hdx_tm_ctlN");
MODULE_LICENSE("GPL");
