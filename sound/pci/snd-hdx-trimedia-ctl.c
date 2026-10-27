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
 *     "ApiReceive <op> <a0> <a1> <a2> <a3>"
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
 * 11  eCamTrackSetup       the factory treats it as a NOTIFY: on reception
 *                        it opens the POTS data channels (POTSEncodeData /
 *                        POTSDecodeData) [remmsg-config.c:617-623].
 * 12  eCamTrackStartStop  a0 = start/stop of the camera tracking; no factory
 *                        call traced.
 * 13  eCamTrackCalibDone  a0 = the calibration done flag; no factory call
 *                        traced.
 * 14  eMoveCameraToPTZ    a0..a3 = the PTZ coordinates; no factory call
 *                        traced.
 * 15  ePresetChangeNotify camera preset change notify; no factory call
 *                        traced.
 * 16  ePresetClearNotify  camera preset clear notify; no factory call traced.
 * 17  ePotsAudioSetup     a0 = the POTS (telephone line) audio setup flags;
 *                        the POTS path of the factory uses the MWM setup
 *                        below [audio1.c:1968, 1723, 1476, 1562].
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
 *                        a1 = the first tone parameter (default
 *                        DAT_108b9554), a2 = the second tone parameter
 *                        (default DAT_108b9558), a3 = the duration in ms
 *                        (default 0x78 = 120); the 5th argument of the API
 *                        (the where, CSAudioWhere) is 0 [remmsg-config.c:
 *                        853-889 (DTMFCmd); audio1.c:4290 (csAudioPlayDTMF)
 *                        sends a1 = a2 = 2].
 * 26  eDTMFOff            a0 = the where (CSAudioWhere); stops the DTMF
 *                        tone.  No factory call traced (the eDTMF of the
 *                        factory is self-limiting: the duration of a3).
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
 *                        a1 = the delay in ms [audio1.c:2749-2752
 *                        (AudioManSetDelay); doc 32 §6].
 * 33  eSetTxLipSyncDelay  a0 = the encoder slot (the proxyDataChanIndex),
 *                        a1 = the delay in ms [audio1.c:2755-2756
 *                        (AudioManSetDelay)].
 * 34  eAudioPGASet        a0 = the PGA gain; the factory also receives it
 *                        as a NOTIFY (the DSP reports the gain: a float in
 *                        a0 and the UInt16 left/right gains at &a0+2, and
 *                        the host applies them to the SPI on the
 *                        Roosevelt) [remmsg-config.c:693-709 (Defered
 *                        AudManAPICall 0x22)].
 * 35  eAudManAudSubSysTimeDiff  a0 = the host time in ms (the answer to
 *                        the clock query of the DSP); the main path
 *                        already answers it in its event handler
 *                        [snd-hdx-trimedia-main.c hdx_tm_event;
 *                        remmsg-config.c:576-584 (AudManCallback)].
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
 * 44  eMicPodTrackingData the factory treats it as a NOTIFY: the DSP sends
 *                        the mic pod tracking data and the host forwards it
 *                        to the camera [remmsg-config.c:711-716 (Defered
 *                        AudManAPICall 0x2c)].
 *
 * The 9 inbound events are NOT ops: they arrive as uevents (HDX_TM_EVENT)
 * from the event handler of the main path [snd-hdx-trimedia-main.c hdx_tm_
 * event; doc 32 §3.3] and are rejected here:
 *
 *   7  eAudioMuteChange       (MIC_MUTE)
 *   8  eDominantSpeakerChange (DOM_SPEAKER)
 *  22  eAudioMeter            (AUDIO_METER)
 *  23  eMicMeter             (MIC_METER)
 *  30  eMicMaxNotify         (MIC_MAX)
 *  31  eAudioModeChange      (AUDIO_MODE)
 *  38  eHawkEyeDetect        (HAWKEYE)
 *  40  eAudioExecTraceDump   (TRACE_DUMP)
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
 * hdx_tm_ctl_is_event - whether @op is one of the 9 inbound events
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
	case AS_EV_AUDIO_METER:		/* 22 eAudioMeter */
	case AS_EV_MIC_METER:		/* 23 eMicMeter */
	case AS_EV_MIC_MAX:		/* 30 eMicMaxNotify */
	case AS_EV_AUDIO_MODE:		/* 31 eAudioModeChange */
	case AS_EV_HAWKEYE:		/* 38 eHawkEyeDetect */
	case AS_EV_TRACE_DUMP:		/* 40 eAudioExecTraceDump */
	case AS_EV_MIC_STATE:		/* 10000 eMicStateChangeNotify */
		return true;
	}
	return false;
}

/*
 * hdx_tm_ctl_op_valid - whether @op is a valid control op
 *
 * A valid op is an AudProxyAPIIndexT [dwarf1.txt:1] (0..44 or 10000) that
 * is not one of the 9 inbound events (hdx_tm_ctl_is_event).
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
 * :param a0..a3: the four arguments of the API
 * :type a0..a3: u32
 * :returns: 0 on eErrorT == 0, the eErrorT (negative) otherwise
 * :rtype: int
 */
static int hdx_tm_ctl_api(struct hdx_tm *chip, u32 op,
			  u32 a0, u32 a1, u32 a2, u32 a3)
{
	/* tm1700_call() already parses the eErrorT (res gets only the rest) */
	int err = tm1700_call(chip->tm, 0, chip->as_handle, "ApiReceive", NULL, 0,
			"%u %u %u %u %u %u", op, a0, a1, a2, a3, 0);

	return err > 0 ? -EIO : err;
}

/*
 * hdx_tm_ctl_ioctl - ioctl() of /dev/hdx_tm_ctlN
 *
 *  - HDX_TM_CTL_IOC_OP (struct hdx_tm_ctl_op): forwards the op to the
 *    AudioSubsys (hdx_tm_ctl_api).  The op is validated against the
 *    AudProxyAPIIndexT table [dwarf1.txt:1] and the inbound events are
 *    rejected (they arrive as uevents, doc 32 §3.3).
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
	struct hdx_tm_ctl_op op;
	int ret;

	if (cmd != HDX_TM_CTL_IOC_OP)
		return -ENOTTY;
	if (copy_from_user(&op, (void __user *)arg, sizeof(op)))
		return -EFAULT;
	if (!hdx_tm_ctl_op_valid(op.op))
		return -EINVAL;
	mutex_lock(&ctl->chip->lock);
	ret = hdx_tm_ctl_api(ctl->chip, op.op, op.a0, op.a1, op.a2, op.a3);
	mutex_unlock(&ctl->chip->lock);
	return ret;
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
