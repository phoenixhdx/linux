/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * The ioctl interface of the HDX TriMedia audio drivers (snd-hdx-trimedia*).
 *
 * The HDX audio is a DSP (the TM1700) that decodes/encodes audio and owns
 * the telephony (CLink2) of the unit.  The host driver exposes it as four
 * character devices, one per function, all in the class "hdx_tm" and all
 * numbered per chip (/dev/hdx_tmN, N = the chip instance):
 *
 *  /dev/hdx_tmN      the codec path: read()/write() of ENCODED audio frames
 *                    (the encoder of the DSP to the host on read, the
 *                    decoder to the loudspeaker on write), plus the ioctls
 *                    HDX_TM_IOC_SELECT (choose the codec, arm the chain) and
 *                    HDX_TM_IOC_MUTE (mute the decoder / encoder).
 *  /dev/hdx_tm_callN the CLink2 telephony: the call-control ioctls (dial,
 *                    hangup, answer, flash, conference add/drop, DTMF,
 *                    state query) and the generic HDX_TM_IOC_CLINK_RPC that
 *                    forwards any CLink2 function by name.
 *  /dev/hdx_tm_micN  the mic: HDX_TM_IOC_MIC_QUERY (trigger the MicQuery;
 *                    the answer arrives as a uevent) and the IPS tap
 *                    (HDX_TM_IOC_IPS_TAP arms it, read()/poll() then
 *                    delivers the raw "[u16 BE flow#][samples]" buffers the
 *                    DSP sends on its AMIPS channel).
 *  /dev/hdx_tm_ctlN  the remaining control ops of the AudioSubsys: the
 *                    generic HDX_TM_CTL_IOC_OP forwards
 *                    "ApiReceive <op> <a0> <a1> <a2> <a3> 0" (the
 *                    AudProxyAPIIndexT and its first four arguments) and
 *                    HDX_TM_CTL_IOC_DTMF plays a tone with eDTMF.
 *
 * Event path: the DSP pushes its notifications (call/conference state,
 * mic state, meters, ...) to the host through the module's CallCallbacks
 * proxy, and the driver publishes each one as a KOBJ_CHANGE uevent on the
 * tm1700 kobject carrying two environment variables:
 *
 *   HDX_TM_EVENT=<name>    the event name;
 *   HDX_TM_DATA=<payload>  the arguments of the event, "key=value ..."
 *                          (no blank inside a value).
 *
 * The AudioSubsys events (the 13 DSP->host indices of AudProxyAPIIndexT,
 * docs/.../33f §4.1; the clock query 35 is answered by the kernel and not
 * published): MIC_MUTE (7), DOM_SPEAKER (8), POTS_SETUP (17), AUDIO_METER
 * (22), MIC_METER (23), MIC_MAX (30), AUDIO_MODE (31), PGA_SET (34),
 * HAWKEYE (38), TRACE_DUMP (40), MICPOD_DATA (44), MIC_STATE (10000).
 *
 * The CLink2 events (the binary CallCallbacks of the EClink module,
 * funcIndex 7..25, docs/.../33f §4.3): CLINK_DEVICES (7), CLINK_MUTE (8),
 * CLINK_VOLUME (9), CLINK_SPEAKER (10), CLINK_VGA_KEY (11),
 * CLINK_AUDIO_DESTROYED (14, 15), CLINK_LOCALNUM (16), CLINK_USB (17, 19),
 * CLINK_UI_MASTER (18), CLINK_CONFIG_ERROR (20, 21), and for the
 * call-control notification (22) one per "notification": CALL_INFO,
 * CALL_STATE, CONF_STATE, CALL_QUERY, CONF_QUERY, CALL_FAIL; CALL_COMMAND
 * (23, a request of the phone to the HDX), CLINK_SI (24), CLINK_KEY (25).
 * What the driver cannot decode (12/13, whose unpack is a stub in avc, any
 * other funcIndex, a short struct) goes out as CLINK_RAW with the funcIndex,
 * the length and the bytes in hex, as they came.
 *
 * CHANGED: up to the doc 33f fixes the driver published CALL_STATE /
 * CONF_STATE / CALL_INFO / CALL_FAIL for CallCallbacks funcIndex 0..3 of a
 * text event; that framing does not exist (the CLink2 callbacks are binary
 * and start at 7), so those events never fired.  The names were kept, the
 * keys are the fields of CCtlNotificationCallbackArgsT.
 *
 * The userspace daemon (hdxd) listens to the "kernel" netlink group with
 * libudev and republishes these; the ioctls here are the control half of
 * the interface, the uevents are the event half.
 *
 * All the ioctls share the magic 'H'.  The numbers are a userspace ABI:
 * do not change them, only append new ones.
 */
#ifndef __UAPI_LINUX_HDX_TM_H
#define __UAPI_LINUX_HDX_TM_H

#include <linux/types.h>
#include <linux/ioctl.h>

/* the shared magic of every HDX TriMedia ioctl */
#define HDX_TM_IOC_MAGIC		'H'

/* -------------------------------------------------------------------- */
/* /dev/hdx_tmN: the codec path                                          */

/*
 * HDX_TM_IOC_SELECT: select the codec and arm the dec/enc pair.
 * Argument: an int payload (the ePayloadT, 0..24 of the 25-entry codec
 * table: G711, G7221, G728, G729, the sirens, the stereo, AAC-LD).
 * Return: 0 on success, a negative errno otherwise (-EINVAL for an
 * unknown payload, -ENOMEM/-EIO on the DSP RPCs).
 */
#define HDX_TM_IOC_SELECT		_IOW(HDX_TM_IOC_MAGIC, 0x10, int)

/*
 * HDX_TM_IOC_MUTE: mute or unmute the decoder and/or the encoder.
 * Argument: an int bitmask, bit 0 = the decoder, bit 1 = the encoder
 * (0..3).  Only the bits that change are sent to the DSP.
 * Return: 0 on success, -ENXIO if the chain is not armed, a negative
 * errno otherwise.
 */
#define HDX_TM_IOC_MUTE			_IOW(HDX_TM_IOC_MAGIC, 0x11, int)

/* -------------------------------------------------------------------- */
/* /dev/hdx_tm_callN: the CLink2 telephony                               */

/* the longest dial number the driver accepts (the factory number field is
 * 0x28 bytes; the driver rounds up to 64) */
#define HDX_TM_CLINK_NUM_MAX		64

/*
 * The dial of the CLink2: the number to dial.  The number is a string (the
 * CCtlDialNumber argument is the E.164 number), so it does not fit the
 * u32-only generic ioctl and gets a dedicated one.
 */
struct hdx_tm_clink_dial {
	char number[HDX_TM_CLINK_NUM_MAX];
};

/*
 * HDX_TM_IOC_CLINK_DIAL: dial a number (CCtlDialNumber).
 * Argument: a struct hdx_tm_clink_dial (the E.164 number).
 * Return: 0 on RETN, a negative errno otherwise.
 *
 * CCtlDialNumber takes nine fields, "cat type callID number callerID
 * callSpeed date localNumber time" [re/out/avc-audio/control-map.c:
 * 1344-1402]; this legacy form sends cat = type = callID = 0 and the
 * CCtlCallInfoT empty.  HDX_TM_IOC_CLINK_DIAL_EX takes all nine.
 */
#define HDX_TM_IOC_CLINK_DIAL		_IOW(HDX_TM_IOC_MAGIC, 0x20, \
					 struct hdx_tm_clink_dial)

/*
 * HDX_TM_IOC_CLINK_HANGUP: hang up the active call (CCtlHangup).
 * Argument: an int callID (0 = the active call).
 * Return: 0 on RETN, a negative errno otherwise.
 *
 * CCtlHangup is "cat type confID callID" [control-map.c:1619-1670]; this
 * legacy form sends cat = type = confID = 0 (it used to send the callID
 * alone, which the DSP read as the cat).  HDX_TM_IOC_CLINK_HANGUP_EX takes
 * all four.
 */
#define HDX_TM_IOC_CLINK_HANGUP		_IOW(HDX_TM_IOC_MAGIC, 0x21, int)

/*
 * HDX_TM_IOC_CLINK_ANSWER: answer an incoming call (CCtlAnswer).
 * Argument: an int callID (0 = the active call).
 * Return: 0 on RETN, a negative errno otherwise.
 */
#define HDX_TM_IOC_CLINK_ANSWER		_IOW(HDX_TM_IOC_MAGIC, 0x22, int)

/*
 * HDX_TM_IOC_CLINK_FLASH: the flash hook (CCtlFlashHook), used for the
 * DTMF intertones and the call transfer.
 * Argument: an int callID.  (CCtlFlashHook is "callID" [control-map.c:
 * 1571-1617]; the int used to be ignored and nothing was sent.)
 * Return: 0 on RETN, a negative errno otherwise.
 */
#define HDX_TM_IOC_CLINK_FLASH		_IOW(HDX_TM_IOC_MAGIC, 0x23, int)

/*
 * HDX_TM_IOC_CLINK_CONF_ADD: add a call to the conference
 * (CCtlAddCallToConf "callID confID" [control-map.c:1190-1239], sent with
 * confID 0; the generic HDX_TM_IOC_CLINK_RPC reaches any other conference).
 * Argument: an int callID to add.
 * Return: 0 on RETN, a negative errno otherwise.
 */
#define HDX_TM_IOC_CLINK_CONF_ADD	_IOW(HDX_TM_IOC_MAGIC, 0x24, int)

/*
 * HDX_TM_IOC_CLINK_CONF_DROP: remove a call from the conference
 * (CCtlDeleteCallFromConf "callID confID" [control-map.c:1292-1342], sent
 * with confID 0).
 * Argument: an int callID to remove.
 * Return: 0 on RETN, a negative errno otherwise.
 */
#define HDX_TM_IOC_CLINK_CONF_DROP	_IOW(HDX_TM_IOC_MAGIC, 0x25, int)

/*
 * HDX_TM_IOC_CLINK_DTMF: send a DTMF digit (CCtlDtmfStart + CCtlDtmfStop).
 * Argument: an int digit (0-9, 10 = '*', 11 = '#', the RFC2833 encoding).
 * Return: 0 on RETN of both, a negative errno otherwise (-EINVAL for an
 * out-of-range digit).
 *
 * CCtlDtmfStart is "callID confID digit duration" and CCtlDtmfStop
 * "callID confID" [control-map.c:1466-1569]; this legacy form sends
 * callID = confID = duration = 0 (it used to send the digit alone, read as
 * the callID).  HDX_TM_IOC_CLINK_DTMF_START / _STOP take all the fields.
 */
#define HDX_TM_IOC_CLINK_DTMF		_IOW(HDX_TM_IOC_MAGIC, 0x26, int)

/*
 * HDX_TM_IOC_CLINK_STATE: query the call state (CCtlQueryCall 0); the
 * result arrives as a CALL_QUERY uevent.
 * Argument: a pointer to a userspace buffer (the driver writes up to 128
 * bytes of the response text into it).
 * Return: the number of bytes written, or a negative errno.
 */
#define HDX_TM_IOC_CLINK_STATE		_IOR(HDX_TM_IOC_MAGIC, 0x27, int)

/*
 * The generic CLink2 RPC: the name of a function of the CLink2ProxyFuncTable
 * (CCtl*, DEP*, SI*, CLink2SyncInit) and up to four u32 arguments.
 * num_args is the number of valid arguments (1..4); the rest are ignored.
 * The CCtlNotify* functions are host->DSP too: they tell the DSP (and the
 * phone) the state of the calls of the HDX, as CallStateChangedCallback
 * of avc does [re/out/avc-audio/remmsg-config.c:1126-1300].
 * This is the escape hatch that makes the whole 28-function table
 * reachable without a dedicated ioctl per function.
 */
struct hdx_tm_clink_rpc {
	char name[32];		/* the CLink2 function name */
	__u32 args[4];		/* up to four u32 arguments */
	__u32 num_args;		/* the number of valid arguments (0..4) */
};

/*
 * HDX_TM_IOC_CLINK_RPC: forward any CLink2 function by name.
 * Argument: a struct hdx_tm_clink_rpc.
 * Return: 0 on RETN, a negative errno otherwise (-EINVAL for a bad
 * num_args).
 */
#define HDX_TM_IOC_CLINK_RPC		_IOW(HDX_TM_IOC_MAGIC, 0x28, \
					 struct hdx_tm_clink_rpc)

/*
 * The full forms of the CLink2 calls the legacy ioctls above shorten
 * [re/out/avc-audio/control-map.c:1344-1670].  The values are sent as the
 * proxy client of avc sends them (cat and type are the CCtlCatT /
 * CCtlTypeT, u8; callID u16; confID u8): the driver rejects what does not
 * fit.  The strings travel through a "%s" of the DSP's sscanf, so they may
 * not contain blanks, and an empty field may only be followed by empty
 * ones (otherwise the DSP would read the next field in its place).
 */
#define HDX_TM_CLINK_INFO_DATE		20	/* the CCtlCallInfoT sizes */
#define HDX_TM_CLINK_INFO_TIME		20
#define HDX_TM_CLINK_INFO_LOCALNUM	40
#define HDX_TM_CLINK_INFO_SPEED		20
#define HDX_TM_CLINK_INFO_CALLERID	40
#define HDX_TM_CLINK_NUMBER		40	/* number[40] of the DSP */

struct hdx_tm_clink_dial_ex {
	__u32 cat;		/* CCtlCatT */
	__u32 type;		/* CCtlTypeT */
	__u32 call_id;		/* u16 */
	char number[HDX_TM_CLINK_NUMBER];
	/* the CCtlCallInfoT, in the order of the wire */
	char caller_id[HDX_TM_CLINK_INFO_CALLERID];
	char call_speed[HDX_TM_CLINK_INFO_SPEED];
	char date[HDX_TM_CLINK_INFO_DATE];
	char local_number[HDX_TM_CLINK_INFO_LOCALNUM];
	char time[HDX_TM_CLINK_INFO_TIME];
};

struct hdx_tm_clink_hangup {
	__u32 cat;		/* CCtlCatT */
	__u32 type;		/* CCtlTypeT */
	__u32 conf_id;		/* u8 */
	__u32 call_id;		/* u16 */
};

struct hdx_tm_clink_dtmf {
	__u32 call_id;		/* u16 */
	__u32 conf_id;		/* u8 */
	__u32 digit;		/* u8 (CCtlDtmfStart only) */
	__u32 duration;		/* ms (CCtlDtmfStart only) */
};

/*
 * HDX_TM_IOC_CLINK_DIAL_EX: CCtlDialNumber with its nine fields.
 * HDX_TM_IOC_CLINK_HANGUP_EX: CCtlHangup "cat type confID callID".
 * HDX_TM_IOC_CLINK_DTMF_START: CCtlDtmfStart "callID confID digit duration".
 * HDX_TM_IOC_CLINK_DTMF_STOP: CCtlDtmfStop "callID confID" (digit and
 * duration are ignored).
 * Return: 0 on RETN, -EINVAL for a value out of its range or a string the
 * DSP cannot parse, a negative errno otherwise.
 */
#define HDX_TM_IOC_CLINK_DIAL_EX	_IOW(HDX_TM_IOC_MAGIC, 0x29, \
					 struct hdx_tm_clink_dial_ex)
#define HDX_TM_IOC_CLINK_HANGUP_EX	_IOW(HDX_TM_IOC_MAGIC, 0x2a, \
					 struct hdx_tm_clink_hangup)
#define HDX_TM_IOC_CLINK_DTMF_START	_IOW(HDX_TM_IOC_MAGIC, 0x2b, \
					 struct hdx_tm_clink_dtmf)
#define HDX_TM_IOC_CLINK_DTMF_STOP	_IOW(HDX_TM_IOC_MAGIC, 0x2c, \
					 struct hdx_tm_clink_dtmf)

/* -------------------------------------------------------------------- */
/* /dev/hdx_tm_micN: the mic (MicQuery + IPS tap)                        */

/*
 * HDX_TM_IOC_MIC_QUERY: trigger the MicQuery RPC of the AudioSubsys
 * ("MicQuery <micNum>").  The state answer does NOT come back in the
 * ioctl: it arrives asynchronously as the eMicStateChangeNotify event,
 * which the driver publishes as a MIC_STATE uevent (HDX_TM_EVENT).
 * Argument: an int mic number.
 * Return: 0 on RETN, a negative errno otherwise.
 */
#define HDX_TM_IOC_MIC_QUERY		_IOW(HDX_TM_IOC_MAGIC, 0x30, int)

/*
 * HDX_TM_IOC_IPS_TAP: arm or disarm the IPS debug tap of the DSP
 * (ApiReceive(eSetIPSFlag, flag)).  While armed, the DSP sends the raw
 * tap buffers ("[u16 BE flow#][samples]") to the AMIPS channel of the
 * host and read()/poll() of the device deliver them.
 * Argument: an int, 1 to arm the tap, 0 to disarm it.
 * Return: 0 on eErrorT == 0, a negative errno otherwise.
 */
#define HDX_TM_IOC_IPS_TAP		_IOW(HDX_TM_IOC_MAGIC, 0x31, int)

/* -------------------------------------------------------------------- */
/* /dev/hdx_tm_ctlN: the remaining control ops of the AudioSubsys       */

/*
 * The op of /dev/hdx_tm_ctlN: one AudProxyAPIIndexT and its four
 * arguments, forwarded to the AudioSubsys as
 * "ApiReceive <op> <a0> <a1> <a2> <a3> 0".  The op table (the meaning of
 * each op and argument, and the 13 inbound events that are rejected) is
 * documented in snd-hdx-trimedia-ctl.c.  The arguments are the raw 32-bit
 * words: for eDTMF (25) a1 and a2 are the BITS of a float (2.0 =
 * 0x40000000), use HDX_TM_CTL_IOC_DTMF for that.
 */
struct hdx_tm_ctl_op {
	__u32 op;		/* the AudProxyAPIIndexT [dwarf1.txt:1] */
	__u32 a0, a1, a2, a3;	/* the arguments of the API */
};

/*
 * HDX_TM_CTL_IOC_OP: forward a control op to the AudioSubsys.
 * Argument: a struct hdx_tm_ctl_op.
 * Return: 0 on eErrorT == 0, the negative eErrorT otherwise, -EINVAL for
 * an invalid op (or an inbound event), -EIO for a transport error.
 */
#define HDX_TM_CTL_IOC_OP		_IOW(HDX_TM_IOC_MAGIC, 0x40, \
					 struct hdx_tm_ctl_op)

/*
 * eDTMF (25) of the AudioSubsys: a0 = the ASCII digit, a1/a2 = lev0/lev1
 * as the bits of an IEEE-754 float (avc's DTMFCmd scans them with "%f"
 * into an int; its defaults are 2.0 = 0x40000000 and 1.6 = 0x3fcccccd),
 * a3 = the duration in ms (120), a4 = CSAudioWhere (0 near and far end,
 * 1 near end only) [re/out/avc-audio/remmsg-config.c:853-889;
 * gdb-control-map.txt x/2fw 0x108b9554].  A level of 0 here means the
 * default of avc, and a duration of 0 means 120 ms.
 */
#define HDX_TM_DTMF_LEV0_DEFAULT	0x40000000u	/* 2.0f */
#define HDX_TM_DTMF_LEV1_DEFAULT	0x3fcccccdu	/* 1.6f */

struct hdx_tm_ctl_dtmf {
	__u32 digit;		/* '0'-'9', '*', '#' (ASCII) */
	__u32 lev0;		/* float bits; 0 = HDX_TM_DTMF_LEV0_DEFAULT */
	__u32 lev1;		/* float bits; 0 = HDX_TM_DTMF_LEV1_DEFAULT */
	__u32 duration;		/* ms; 0 = 120 */
	__u32 where;		/* CSAudioWhere: 0 near and far, 1 near only */
};

/*
 * HDX_TM_CTL_IOC_DTMF: play a DTMF tone with eDTMF.
 * Argument: a struct hdx_tm_ctl_dtmf.
 * Return: as HDX_TM_CTL_IOC_OP; -EINVAL for a digit that is not a DTMF one.
 */
#define HDX_TM_CTL_IOC_DTMF		_IOW(HDX_TM_IOC_MAGIC, 0x41, \
					 struct hdx_tm_ctl_dtmf)

#endif /* __UAPI_LINUX_HDX_TM_H */
