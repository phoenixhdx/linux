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
 *                    single generic HDX_TM_CTL_IOC_OP forwards
 *                    "ApiReceive <op> <a0> <a1> <a2> <a3>" (the
 *                    AudProxyAPIIndexT and its four arguments).
 *
 * Event path: the DSP pushes its notifications (call/conference state,
 * mic state, meters, ...) to the host through the module's CallCallbacks
 * proxy, and the driver publishes each one as a KOBJ_CHANGE uevent on the
 * tm1700 kobject carrying two environment variables:
 *
 *   HDX_TM_EVENT=<name>    the event name ("CALL_STATE", "CONF_STATE",
 *                          "CALL_INFO", "CALL_FAIL", "MIC_MUTE",
 *                          "DOM_SPEAKER", "AUDIO_METER", "MIC_METER",
 *                          "MIC_MAX", "AUDIO_MODE", "HAWKEYE",
 *                          "TRACE_DUMP", "MIC_STATE");
 *   HDX_TM_DATA=<payload>  the formatted arguments of the event
 *                          ("call=%d state=%d cause=%d", ...).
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
 */
#define HDX_TM_IOC_CLINK_DIAL		_IOW(HDX_TM_IOC_MAGIC, 0x20, \
					 struct hdx_tm_clink_dial)

/*
 * HDX_TM_IOC_CLINK_HANGUP: hang up the active call (CCtlHangup).
 * Argument: an int callID (0 = the active call).
 * Return: 0 on RETN, a negative errno otherwise.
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
 * Argument: an int, ignored (the function takes no argument).
 * Return: 0 on RETN, a negative errno otherwise.
 */
#define HDX_TM_IOC_CLINK_FLASH		_IOW(HDX_TM_IOC_MAGIC, 0x23, int)

/*
 * HDX_TM_IOC_CLINK_CONF_ADD: add a call to the conference
 * (CCtlAddCallToConf).
 * Argument: an int callID to add.
 * Return: 0 on RETN, a negative errno otherwise.
 */
#define HDX_TM_IOC_CLINK_CONF_ADD	_IOW(HDX_TM_IOC_MAGIC, 0x24, int)

/*
 * HDX_TM_IOC_CLINK_CONF_DROP: remove a call from the conference
 * (CCtlDeleteCallFromConf).
 * Argument: an int callID to remove.
 * Return: 0 on RETN, a negative errno otherwise.
 */
#define HDX_TM_IOC_CLINK_CONF_DROP	_IOW(HDX_TM_IOC_MAGIC, 0x25, int)

/*
 * HDX_TM_IOC_CLINK_DTMF: send a DTMF digit (CCtlDtmfStart + CCtlDtmfStop).
 * Argument: an int digit (0-9, 10 = '*', 11 = '#', the RFC2833 encoding).
 * Return: 0 on RETN of both, a negative errno otherwise (-EINVAL for an
 * out-of-range digit).
 */
#define HDX_TM_IOC_CLINK_DTMF		_IOW(HDX_TM_IOC_MAGIC, 0x26, int)

/*
 * HDX_TM_IOC_CLINK_STATE: query the call state (CCtlQueryCall).
 * Argument: a pointer to a userspace buffer (the driver writes up to 128
 * bytes of the response text into it).
 * Return: the number of bytes written, or a negative errno.
 */
#define HDX_TM_IOC_CLINK_STATE		_IOR(HDX_TM_IOC_MAGIC, 0x27, int)

/*
 * The generic CLink2 RPC: the name of a function of the CLink2ProxyFuncTable
 * (CCtl*, DEP*, SI*, CLink2SyncInit) and up to four u32 arguments.
 * num_args is the number of valid arguments (0..4); the rest are ignored.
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
 * "ApiReceive <op> <a0> <a1> <a2> <a3>".  The op table (the meaning of
 * each op and argument, and the 9 inbound events that are rejected) is
 * documented in snd-hdx-trimedia-ctl.c.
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

#endif /* __UAPI_LINUX_HDX_TM_H */
