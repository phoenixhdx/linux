// SPDX-License-Identifier: GPL-2.0
/*
 * The CLink2 telephony path of the HDX TriMedia audio: a character device
 * (/dev/hdx_tm_callN, class "hdx_tm") that drives the CLink2 call-control
 * module of the DSP [doc 32 §3.1, §8; doc 33f §4.3, §5.3].
 *
 * The CLink2 module (the factory names it "EClink", instance 0
 * [re/out/avc-audio/remmsg-config.c:1164]) talks to the CLink2 devices of
 * the unit (the SoundStation "Onyx" phone, the mics) and owns the call and
 * conference state of the phone.  Its proxy table (CLink2ProxyFuncTable:
 * CCtl*, DEP*, SI* and CLink2SyncInit) is the call-control API
 * [re/out/avc-audio/proxytables-audio.txt:16-47; control-map.c:1190-2748].
 *
 * The driver exposes the API in two ways:
 *
 *  1. ioctls for the common operations (dial, hangup, answer, flash,
 *     conference add/drop, DTMF, state query), with the arguments of the
 *     proxy clients of avc [re/out/avc-audio/control-map.c:1190-2376];
 *  2. a generic ioctl that forwards ANY CLink2 function by name plus up to
 *     four u32 arguments.
 *
 * Direction.  The CCtl* functions are RPCs the host calls on the DSP: the
 * commands (CCtlDialNumber, CCtlHangup, ...) handle the calls of the phone,
 * and the CCtlNotify* ones are how the HOST tells the DSP (and, through
 * it, the phone) the state of the calls of the HDX: CallStateChangedCallback
 * of avc calls the same slot as CCtlNotifyCallStateProxyServer with
 * (cat 1, type 2, callID + 1, state, cause) [re/out/avc-audio/
 * remmsg-config.c:1126-1300; control-map.c:2047-2104].  They are not
 * events.
 *
 * What comes from the DSP is the "CallCallbacks" of the EClink module, and
 * it is BINARY: CLink2CallCallbacksProxyClient sends "CallCallbacks %x " +
 * u32 funcIndex + the callback struct raw (ProxyCallRaw), the words in the
 * byte order of the DSP, and the server swaps each one with an unpack* per
 * type [re/out/avc-audio/control-map.c:233-406; audio1.c:6717-6997].  The
 * valid funcIndex are kCLink2ExternCallbackStart + 1 = 7 .. 25
 * [gdb-control-map.txt, ptype kCLink2CallControlCommandCallback]; the call
 * notifications of the phone all come through 22 (with "notification"
 * inside) and its requests to the HDX ("dial this number", "hang up")
 * through 23.  The handler (hdx_tm_clink_event) decodes them as the unpack*
 * of avc do and publishes each one as a uevent (HDX_TM_EVENT=CLINK_* /
 * CALL_* [include/uapi/linux/hdx_tm.h]); what it cannot decode goes out raw
 * (CLINK_RAW) with the funcIndex, without inventing fields.
 */

#include <linux/cdev.h>
#include <linux/ctype.h>
#include <linux/fs.h>
#include <linux/ioctl.h>
#include <linux/module.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <sound/core.h>

#include <uapi/linux/hdx_tm.h>

#include "snd-hdx-trimedia.h"

/*
 * The funcIndex of the CallCallbacks of the CLink2 module (the enum that
 * starts at kCLink2ExternCallbackStart = 6) [re/out/avc-audio/
 * gdb-control-map.txt, ptype kCLink2CallControlCommandCallback] and the
 * size of the struct each one carries, from CLink2CallCallbacksProxyServer
 * [re/out/avc-audio/control-map.c:318-393].
 */
enum {
	CLINK_EV_DEVICE_LIST		= 7,	/* CLink2DeviceListCallback, 200 */
	CLINK_EV_MUTE_DELTA		= 8,	/* CLink2MuteCallback, 4 */
	CLINK_EV_VOLUME_LEVEL		= 9,	/* CLink2VolLevelCallback, 12 */
	CLINK_EV_ACTIVE_SPEAKER		= 10,	/* CLink2ActiveSpeakerCallback, 24 */
	CLINK_EV_VGA_ACTION_KEY		= 11,	/* CLink2VGAActionCallback, 4 */
	CLINK_EV_AUDIO_IN_CREATED	= 12,	/* CLink2AudioCallback (stub) */
	CLINK_EV_AUDIO_OUT_CREATED	= 13,	/* CLink2AudioCallback (stub) */
	CLINK_EV_AUDIO_IN_DESTROYED	= 14,	/* none */
	CLINK_EV_AUDIO_OUT_DESTROYED	= 15,	/* none */
	CLINK_EV_REPORT_LOCAL_NUM	= 16,	/* a string */
	CLINK_EV_USB_CREATED		= 17,	/* none */
	CLINK_EV_UI_MASTER_DEFINED	= 18,	/* none */
	CLINK_EV_USB_DESTROYED		= 19,	/* none */
	CLINK_EV_INVALID_CONFIG		= 20,	/* CLink2InvalidConfigCallback, 4 */
	CLINK_EV_INVALID_CONFIG_CLEAR	= 21,	/* CLink2InvalidConfigCallback, 4 */
	CLINK_EV_CCTL_NOTIFICATION	= 22,	/* CCtlNotificationCallbackArgsT, 0xf0 */
	CLINK_EV_CCTL_COMMAND		= 23,	/* CCtlCommandCallbackArgsT, 0x100 */
	CLINK_EV_SESSION_INFO		= 24,	/* SICallbackArgsT, 0x30 */
	CLINK_EV_KEY_PRESS		= 25,	/* CLink2KeyPressCallback, 4 */
};

/* eCCtlNotificationT [gdb-control-map.txt, ptype eCCtlNotificationT] */
static const char *const clink_notification_ev[] = {
	"CALL_INFO",	/* eCallInfo */
	"CALL_STATE",	/* eCallState */
	"CONF_STATE",	/* eConfState */
	"CALL_QUERY",	/* eCallQueryResult */
	"CONF_QUERY",	/* eConfQueryResult */
	"CALL_FAIL",	/* eCCtlFailure */
};

/* eCCtlCommandT [gdb-control-map.txt, ptype eCCtlCommandT] */
static const char *const clink_command_name[] = {
	"dial", "dial_using_name", "hangup", "answer", "ignore", "off_hook",
	"on_hook", "flash_hook", "call_query", "conf_query", "add_call_to_conf",
	"delete_call_from_conf", "move_call", "merge_conf", "dtmf_start",
	"dtmf_stop",
};

/*
 * The CCtlCallInfoT (0x8c bytes, strings) [gdb-control-map.txt, ptype
 * CCtlCallInfoT]: the offsets inside the struct.
 */
#define CINFO_DATE		0
#define CINFO_TIME		20
#define CINFO_LOCALNUM		40
#define CINFO_SPEED		80
#define CINFO_CALLERID		100
#define CINFO_LEN		0x8c

/* the longest hex dump of a CLINK_RAW (the uevent buffer is 2 KiB) */
#define CLINK_RAW_MAX		256

/*
 * The private state of the CLink2 path of one chip: the cloned CLink2
 * (EClink) module of the DSP, its CallCallbacks cookie, and the character
 * device (the cdev is added before the node, so there is never a node
 * without a cdev behind it, the ti_davinci_hd pattern).
 */
struct hdx_tm_clink {
	struct hdx_tm *chip;
	u32 handle;		/* the EClink module of the DSP */
	u32 cookie;		/* the CallCallbacks cookie of the EClink */
	struct cdev cdev;
	struct device *node;	/* the /dev/hdx_tm_callN node (device_create) */
	dev_t devt;
	/*
	 * The devices on the chain now (sysfs "clink_devices"): the list of the
	 * last CLink2DeviceList with created = 1, "type:sw:hw,..." in hex;
	 * empty after one with created = 0 (a pod unplugged).
	 */
	struct mutex dev_lock;
	char devices[16 * 30 + 1];
	u32 config_error;	/* eConfigError (sysfs "clink_error"), 0 = none */
};

/* -------------------------------------------------------------------- */
/* the RPC of the CLink2 module                                          */

/*
 * hdx_tm_clink_call - a tm1700_call on the EClink module with a built fmt
 *
 * The tm1700_call of the transport takes a fixed fmt and varargs; the
 * operations know their exact argument count, so they call this with the
 * exact fmt.  The answer is "<eErrorT> <resto>" [doc 32 §3.1]; only the
 * transport result is returned.
 *
 * :param c: the CLink2 state
 * :type c: struct hdx_tm_clink
 * :param name: the CLink2 function name
 * :type name: const char *
 * :param fmt: the printf format of the arguments (exact, no varargs)
 * :type fmt: const char *
 * :param a0..a4: the arguments
 * :type a0..a4: int
 * :returns: 0 on RETN, a negative errno otherwise
 * :rtype: int
 */
static int hdx_tm_clink_call(struct hdx_tm_clink *c, const char *name,
			     const char *fmt, int a0, int a1, int a2,
			     int a3, int a4)
{
	char res[64];

	return tm1700_call(c->chip->tm, 0, c->handle, name, res, sizeof(res),
			   fmt, a0, a1, a2, a3, a4);
}

/*
 * hdx_tm_clink_query - a CLink2 RPC that returns the response text
 *
 * Same as hdx_tm_clink_call but copies the response text to userspace;
 * used by the state query.
 *
 * :param c: the CLink2 state
 * :type c: struct hdx_tm_clink
 * :param name: the CLink2 function name
 * :type name: const char *
 * :param fmt: the printf format of the arguments
 * :type fmt: const char *
 * :param a0..a4: the arguments
 * :type a0..a4: int
 * :param ubuf: the userspace buffer for the response text
 * :type ubuf: char __user *
 * :param len: the size of the buffer
 * :type len: size_t
 * :returns: the number of bytes written, or a negative errno
 * :rtype: int
 */
static int hdx_tm_clink_query(struct hdx_tm_clink *c, const char *name,
			      const char *fmt, int a0, int a1, int a2,
			      int a3, int a4, char __user *ubuf, size_t len)
{
	char res[128];
	int n;

	if (tm1700_call(c->chip->tm, 0, c->handle, name, res, sizeof(res),
			fmt, a0, a1, a2, a3, a4))
		return -EIO;
	n = strnlen(res, sizeof(res));
	if (n > len)
		n = len;
	if (n && copy_to_user(ubuf, res, n))
		return -EFAULT;
	return n;
}

/* -------------------------------------------------------------------- */
/* the operations                                                        */

/*
 * hdx_tm_clink_str_ok - whether a string field survives the "%s" of the DSP
 *
 * The CCtlDialNumberProxyServer of the DSP reads its strings with
 * sscanf("%d %d %d %s %s %s %s %s %s") [re/out/avc-audio/control-map.c:
 * 1391-1393]: a field may not contain blanks, and it must fit the buffer
 * of the DSP (the NUL included).
 *
 * :param s: the field (NUL-terminated by the caller)
 * :type s: const char *
 * :param max: the size of the field on the DSP
 * :type max: size_t
 * :returns: true if the field can be sent
 * :rtype: bool
 */
static bool hdx_tm_clink_str_ok(const char *s, size_t max)
{
	size_t i, n = strnlen(s, max);

	if (n >= max)
		return false;
	for (i = 0; i < n; i++)
		if (isspace(s[i]) || !isprint(s[i]))
			return false;
	return true;
}

/*
 * hdx_tm_clink_dial - CCtlDialNumber of the CLink2
 *
 * "CCtlDialNumber cat type callID number callerID callSpeed date
 * localNumber time", the format of CCtlDialNumberProxyClient (cat/type
 * u8, callID u16, then the number and the CCtlCallInfoT in that order)
 * [re/out/avc-audio/control-map.c:1344-1366].  An empty string makes the
 * sscanf of the DSP stop, so an empty field may only be followed by empty
 * ones; the fields after the last non-empty one are left out.
 *
 * :param c: the CLink2 state
 * :type c: struct hdx_tm_clink
 * :param d: the nine fields (the strings NUL-terminated by the caller)
 * :type d: const struct hdx_tm_clink_dial_ex *
 * :returns: 0 on RETN, -EINVAL for a field the DSP cannot read, a negative
 *   errno otherwise
 * :rtype: int
 */
static int hdx_tm_clink_dial(struct hdx_tm_clink *c,
			     const struct hdx_tm_clink_dial_ex *d)
{
	const char *f[6] = { d->number, d->caller_id, d->call_speed, d->date,
			     d->local_number, d->time };
	static const size_t max[6] = {
		HDX_TM_CLINK_NUMBER, HDX_TM_CLINK_INFO_CALLERID,
		HDX_TM_CLINK_INFO_SPEED, HDX_TM_CLINK_INFO_DATE,
		HDX_TM_CLINK_INFO_LOCALNUM, HDX_TM_CLINK_INFO_TIME,
	};
	char args[256], res[64];
	int i, n, off, last = -1;

	if (d->cat > 0xff || d->type > 0xff || d->call_id > 0xffff)
		return -EINVAL;
	for (i = 0; i < 6; i++) {
		if (!hdx_tm_clink_str_ok(f[i], max[i]))
			return -EINVAL;
		if (f[i][0]) {
			if (last != i - 1)
				return -EINVAL;	/* a hole: the DSP would shift */
			last = i;
		}
	}
	if (last < 0)
		return -EINVAL;		/* no number */
	off = scnprintf(args, sizeof(args), "%u %u %u", d->cat, d->type,
			d->call_id);
	for (i = 0; i <= last; i++) {
		n = scnprintf(args + off, sizeof(args) - off, " %s", f[i]);
		off += n;
	}
	return tm1700_call(c->chip->tm, 0, c->handle, "CCtlDialNumber",
			   res, sizeof(res), "%s", args);
}

/*
 * hdx_tm_clink_hangup - CCtlHangup of the CLink2
 *
 * "CCtlHangup cat type confID callID", the format of CCtlHangupProxyClient
 * (cat/type/confID u8, callID u16) [re/out/avc-audio/control-map.c:
 * 1619-1641].
 *
 * :param c: the CLink2 state
 * :type c: struct hdx_tm_clink
 * :param h: the four fields
 * :type h: const struct hdx_tm_clink_hangup *
 * :returns: 0 on RETN, -EINVAL for a value out of range, a negative errno
 *   otherwise
 * :rtype: int
 */
static int hdx_tm_clink_hangup(struct hdx_tm_clink *c,
			       const struct hdx_tm_clink_hangup *h)
{
	if (h->cat > 0xff || h->type > 0xff || h->conf_id > 0xff ||
	    h->call_id > 0xffff)
		return -EINVAL;
	return hdx_tm_clink_call(c, "CCtlHangup", "%d %d %d %d", h->cat,
				 h->type, h->conf_id, h->call_id, 0);
}

/*
 * hdx_tm_clink_answer - CCtlAnswer of the CLink2
 *
 * "CCtlAnswer callID" [re/out/avc-audio/control-map.c:1241-1290].
 *
 * :param c: the CLink2 state
 * :type c: struct hdx_tm_clink
 * :param call: the callID
 * :type call: int
 * :returns: 0 on RETN, a negative errno otherwise
 * :rtype: int
 */
static int hdx_tm_clink_answer(struct hdx_tm_clink *c, int call)
{
	return hdx_tm_clink_call(c, "CCtlAnswer", "%d", call, 0, 0, 0, 0);
}

/*
 * hdx_tm_clink_flash - CCtlFlashHook of the CLink2
 *
 * "CCtlFlashHook callID" [re/out/avc-audio/control-map.c:1571-1617].  The
 * legacy ioctl ignored its argument and sent nothing; the callID is now
 * the int of the ioctl (0 for the callers that pass 0, as before).
 *
 * :param c: the CLink2 state
 * :type c: struct hdx_tm_clink
 * :param call: the callID
 * :type call: int
 * :returns: 0 on RETN, a negative errno otherwise
 * :rtype: int
 */
static int hdx_tm_clink_flash(struct hdx_tm_clink *c, int call)
{
	return hdx_tm_clink_call(c, "CCtlFlashHook", "%d", call, 0, 0, 0, 0);
}

/*
 * hdx_tm_clink_conf_add - CCtlAddCallToConf of the CLink2
 *
 * "CCtlAddCallToConf callID confID" [re/out/avc-audio/control-map.c:
 * 1190-1239]; the ioctl adds to conference 0.
 *
 * :param c: the CLink2 state
 * :type c: struct hdx_tm_clink
 * :param call: the callID to add
 * :type call: int
 * :returns: 0 on RETN, a negative errno otherwise
 * :rtype: int
 */
static int hdx_tm_clink_conf_add(struct hdx_tm_clink *c, int call)
{
	return hdx_tm_clink_call(c, "CCtlAddCallToConf", "%d %d", call, 0, 0,
				 0, 0);
}

/*
 * hdx_tm_clink_conf_drop - CCtlDeleteCallFromConf of the CLink2
 *
 * "CCtlDeleteCallFromConf callID confID" [re/out/avc-audio/control-map.c:
 * 1292-1342]; the ioctl removes from conference 0.
 *
 * :param c: the CLink2 state
 * :type c: struct hdx_tm_clink
 * :param call: the callID to remove
 * :type call: int
 * :returns: 0 on RETN, a negative errno otherwise
 * :rtype: int
 */
static int hdx_tm_clink_conf_drop(struct hdx_tm_clink *c, int call)
{
	return hdx_tm_clink_call(c, "CCtlDeleteCallFromConf", "%d %d", call, 0,
				 0, 0, 0);
}

/*
 * hdx_tm_clink_dtmf_start - CCtlDtmfStart of the CLink2
 *
 * "CCtlDtmfStart callID confID digit duration", the format of
 * CCtlDtmfStartProxyClient (callID u16, confID/digit u8, duration u32)
 * [re/out/avc-audio/control-map.c:1466-1484].
 *
 * :param c: the CLink2 state
 * :type c: struct hdx_tm_clink
 * :param d: the fields
 * :type d: const struct hdx_tm_clink_dtmf *
 * :returns: 0 on RETN, -EINVAL for a value out of range, a negative errno
 *   otherwise
 * :rtype: int
 */
static int hdx_tm_clink_dtmf_start(struct hdx_tm_clink *c,
				   const struct hdx_tm_clink_dtmf *d)
{
	if (d->call_id > 0xffff || d->conf_id > 0xff || d->digit > 0xff ||
	    d->duration > INT_MAX)
		return -EINVAL;
	return hdx_tm_clink_call(c, "CCtlDtmfStart", "%d %d %d %d", d->call_id,
				 d->conf_id, d->digit, d->duration, 0);
}

/*
 * hdx_tm_clink_dtmf_stop - CCtlDtmfStop of the CLink2
 *
 * "CCtlDtmfStop callID confID" [re/out/avc-audio/control-map.c:1521-1536].
 *
 * :param c: the CLink2 state
 * :type c: struct hdx_tm_clink
 * :param d: the fields (digit and duration are ignored)
 * :type d: const struct hdx_tm_clink_dtmf *
 * :returns: 0 on RETN, -EINVAL for a value out of range, a negative errno
 *   otherwise
 * :rtype: int
 */
static int hdx_tm_clink_dtmf_stop(struct hdx_tm_clink *c,
				  const struct hdx_tm_clink_dtmf *d)
{
	if (d->call_id > 0xffff || d->conf_id > 0xff)
		return -EINVAL;
	return hdx_tm_clink_call(c, "CCtlDtmfStop", "%d %d", d->call_id,
				 d->conf_id, 0, 0, 0);
}

/*
 * hdx_tm_clink_dtmf - the legacy DTMF: CCtlDtmfStart + CCtlDtmfStop
 *
 * The digit of the legacy ioctl (0-9, 10 = '*', 11 = '#') on call 0,
 * conference 0, duration 0, then the stop.  Which digit encoding and which
 * duration the phone expects is not known [HDX]; the _START/_STOP ioctls
 * pass them through.
 *
 * :param c: the CLink2 state
 * :type c: struct hdx_tm_clink
 * :param digit: the DTMF digit (0-11)
 * :type digit: int
 * :returns: 0 on RETN of both, a negative errno otherwise
 * :rtype: int
 */
static int hdx_tm_clink_dtmf(struct hdx_tm_clink *c, int digit)
{
	struct hdx_tm_clink_dtmf d = { .digit = digit };
	int ret;

	if (digit < 0 || digit > 11)
		return -EINVAL;
	ret = hdx_tm_clink_dtmf_start(c, &d);
	if (ret)
		return ret;
	return hdx_tm_clink_dtmf_stop(c, &d);
}

/*
 * hdx_tm_clink_state - CCtlQueryCall of the CLink2
 *
 * "CCtlQueryCall callID" [re/out/avc-audio/control-map.c:2330-2376] for
 * call 0.  The result of the query comes back as a call-control
 * notification (funcIndex 22, eCallQueryResult: CALL_QUERY); the response
 * text of the RPC (the eErrorT) is copied to userspace.
 *
 * :param c: the CLink2 state
 * :type c: struct hdx_tm_clink
 * :param ubuf: the userspace buffer for the state text
 * :type ubuf: char __user *
 * :param len: the size of the buffer
 * :type len: size_t
 * :returns: the number of bytes written, or a negative errno
 * :rtype: int
 */
static int hdx_tm_clink_state(struct hdx_tm_clink *c, char __user *ubuf,
			      size_t len)
{
	return hdx_tm_clink_query(c, "CCtlQueryCall", "%d", 0, 0, 0, 0, 0,
				  ubuf, len);
}

/*
 * hdx_tm_clink_generic - the generic CLink2 RPC
 *
 * Forwards any function of the CLink2ProxyFuncTable
 * [re/out/avc-audio/proxytables-audio.txt:16-47] by name plus up to four
 * u32 arguments, sent as one "%s" so the argument count is preserved.
 *
 * :param c: the CLink2 state
 * :type c: struct hdx_tm_clink
 * :param rpc: the name and the arguments
 * :type rpc: const struct hdx_tm_clink_rpc *
 * :returns: 0 on RETN, a negative errno otherwise
 * :rtype: int
 */
static int hdx_tm_clink_generic(struct hdx_tm_clink *c,
				const struct hdx_tm_clink_rpc *rpc)
{
	char args[64];
	char res[64];
	int off = 0, i;

	if (!rpc->num_args || rpc->num_args > 4)
		return -EINVAL;
	for (i = 0; i < rpc->num_args; i++)
		off += snprintf(args + off, sizeof(args) - off, "%s%u",
				 i ? " " : "", rpc->args[i]);
	return tm1700_call(c->chip->tm, 0, c->handle, rpc->name,
			   res, sizeof(res), "%s", args);
}

/* -------------------------------------------------------------------- */
/* the CallCallbacks of the CLink2 module (the DSP->host notifications)  */

/* word @i of the struct (the DSP is little-endian, like the unpack* swap) */
static u32 clink_w(const u8 *a, unsigned int i)
{
	return get_unaligned_le32(a + 4 * i);
}

/*
 * clink_str - a string of the struct, fit for a "key=value" of the uevent
 *
 * Copies at most @max bytes from @src (not necessarily NUL-terminated on
 * the wire) and replaces what would break the "k=v k=v" payload (blanks,
 * '=', non-printable) with '_'.
 */
static void clink_str(char *dst, const u8 *src, size_t max)
{
	size_t i;

	for (i = 0; i < max && src[i]; i++)
		dst[i] = (isgraph(src[i]) && src[i] != '=') ? src[i] : '_';
	dst[i] = '\0';
}

/*
 * hdx_tm_clink_raw - publish a CallCallbacks the driver does not decode
 *
 * CLINK_RAW "func=<funcIndex> len=<bytes> data=<hex>" with the struct as
 * it came (the words little-endian), at most CLINK_RAW_MAX bytes of it.
 */
static void hdx_tm_clink_raw(struct hdx_tm *chip, u32 func, const u8 *a,
			     size_t len)
{
	size_t n = min_t(size_t, len, CLINK_RAW_MAX);
	char *hex = kmalloc(2 * n + 1, GFP_KERNEL);

	if (!hex)
		return;
	bin2hex(hex, a, n);
	hex[2 * n] = '\0';
	tm1700_emit_event(chip->tm, "CLINK_RAW", "func=%u len=%zu data=%s",
			  func, len, hex);
	kfree(hex);
}

/*
 * The call-control notification of the phone (funcIndex 22,
 * CCtlNotificationCallbackArgsT, unpacked as unpackCLink2CallControl
 * NotificationCallback [re/out/avc-audio/audio1.c:6766-6807]): word 0
 * notification, 1 callID, 2 category, 3 type, 4 callState, 5 causeCode,
 * 6 confID, 7 confState, 8 numCalls, 9..24 call[16], then the
 * CCtlCallInfoT (0x8c bytes) at word 25.  One uevent per "notification";
 * every event carries the scalar fields (the struct does not say which are
 * meaningful for which notification), CALL_INFO and CALL_QUERY add the
 * strings of the CCtlCallInfoT and CONF_QUERY the list of calls.
 */
static void hdx_tm_clink_notification(struct hdx_tm *chip, const u8 *a,
				      size_t len)
{
	const u8 *info = a + 25 * 4;
	char date[21], tim[21], local[41], speed[21], caller[41];
	char calls[16 * 11 + 1] = "";
	u32 notif = clink_w(a, 0), n, i;
	int off = 0;

	if (len < 25 * 4 + CINFO_LEN || notif >= ARRAY_SIZE(clink_notification_ev)) {
		hdx_tm_clink_raw(chip, CLINK_EV_CCTL_NOTIFICATION, a, len);
		return;
	}
	clink_str(date, info + CINFO_DATE, 20);
	clink_str(tim, info + CINFO_TIME, 20);
	clink_str(local, info + CINFO_LOCALNUM, 40);
	clink_str(speed, info + CINFO_SPEED, 20);
	clink_str(caller, info + CINFO_CALLERID, 40);
	n = min_t(u32, clink_w(a, 8), 16);
	for (i = 0; i < n; i++)
		off += scnprintf(calls + off, sizeof(calls) - off, "%s%u",
				 i ? "," : "", clink_w(a, 9 + i));

	switch (notif) {
	case 0:	/* eCallInfo */
	case 3:	/* eCallQueryResult */
		tm1700_emit_event(chip->tm, clink_notification_ev[notif],
				  "call=%u category=%u type=%u state=%u cause=%u conf=%u callerid=%s speed=%s date=%s time=%s localnum=%s",
				  clink_w(a, 1), clink_w(a, 2), clink_w(a, 3),
				  clink_w(a, 4), clink_w(a, 5), clink_w(a, 6),
				  caller, speed, date, tim, local);
		break;
	case 4:	/* eConfQueryResult */
		tm1700_emit_event(chip->tm, clink_notification_ev[notif],
				  "conf=%u state=%u calls=%u ids=%s",
				  clink_w(a, 6), clink_w(a, 7), clink_w(a, 8),
				  calls);
		break;
	default: /* eCallState, eConfState, eCCtlFailure */
		tm1700_emit_event(chip->tm, clink_notification_ev[notif],
				  "call=%u category=%u type=%u state=%u cause=%u conf=%u confstate=%u calls=%u",
				  clink_w(a, 1), clink_w(a, 2), clink_w(a, 3),
				  clink_w(a, 4), clink_w(a, 5), clink_w(a, 6),
				  clink_w(a, 7), clink_w(a, 8));
	}
}

/*
 * The call-control command of the phone (funcIndex 23, a request to the
 * HDX: CCtlCommandCallbackArgsT, unpacked as unpackCLink2CallControl
 * CommandCallback [re/out/avc-audio/audio1.c:6730-6762]): word 0 command,
 * 1 confID, 2 confID2, 3 dstConfID, 4 callID, 5 category, 6 type, 7 digit,
 * 8 duration, the CCtlCallInfoT at word 9, number[40] at word 0x2c and
 * name[40] at word 0x36.
 */
static void hdx_tm_clink_command(struct hdx_tm *chip, const u8 *a, size_t len)
{
	char number[41], name[41], caller[41];
	u32 cmd = clink_w(a, 0);

	if (len < 0x100) {
		hdx_tm_clink_raw(chip, CLINK_EV_CCTL_COMMAND, a, len);
		return;
	}
	clink_str(number, a + 0x2c * 4, 40);
	clink_str(name, a + 0x36 * 4, 40);
	clink_str(caller, a + 9 * 4 + CINFO_CALLERID, 40);
	tm1700_emit_event(chip->tm, "CALL_COMMAND",
			  "command=%u name=%s conf=%u conf2=%u dstconf=%u call=%u category=%u type=%u digit=%u duration=%u number=%s callname=%s callerid=%s",
			  cmd, cmd < ARRAY_SIZE(clink_command_name) ?
			  clink_command_name[cmd] : "unknown",
			  clink_w(a, 1), clink_w(a, 2), clink_w(a, 3),
			  clink_w(a, 4), clink_w(a, 5), clink_w(a, 6),
			  clink_w(a, 7), clink_w(a, 8), number, name, caller);
}

/*
 * The device list (funcIndex 7, CLink2DeviceListCallback, 50 words:
 * deviceCount, created, devices[16]{devType, swVersion, hwVersion}
 * [gdb-control-map.txt; unpackCLink2DeviceListCallback, audio1.c:
 * 6812-6835]).  avc reports attached/detached speakerphone (Onyx, devType
 * 0x20) and audiomixer (0x30) from it [doc 33f §4.3].
 */
static void hdx_tm_clink_devices(struct hdx_tm *chip, const u8 *a, size_t len)
{
	char devs[16 * 30 + 1] = "";
	u32 n, i;
	int off = 0;

	if (len < 200) {
		hdx_tm_clink_raw(chip, CLINK_EV_DEVICE_LIST, a, len);
		return;
	}
	n = min_t(u32, clink_w(a, 0), 16);
	for (i = 0; i < n; i++)
		off += scnprintf(devs + off, sizeof(devs) - off, "%s%u:%x:%x",
				 i ? "," : "", clink_w(a, 2 + 3 * i),
				 clink_w(a, 3 + 3 * i), clink_w(a, 4 + 3 * i));
	if (chip->clink) {
		mutex_lock(&chip->clink->dev_lock);
		strscpy(chip->clink->devices, clink_w(a, 1) ? devs : "",
			sizeof(chip->clink->devices));
		mutex_unlock(&chip->clink->dev_lock);
	}
	if (clink_w(a, 1))
		hdx_tm_mixer_pod_added(chip);
	tm1700_emit_event(chip->tm, "CLINK_DEVICES",
			  "count=%u created=%u devices=%s",
			  clink_w(a, 0), clink_w(a, 1), devs);
}

/*
 * /sys/class/hdx_tm/hdx_tm_callN/clink_devices: the chain as the last
 * CLINK_DEVICES left it, so that a daemon that starts after the pods were
 * plugged in (hdxd) knows them without waiting for a replug.
 */
static ssize_t clink_devices_show(struct device *dev, struct device_attribute *attr,
				  char *buf)
{
	struct hdx_tm_clink *c = dev_get_drvdata(dev);
	ssize_t n;

	mutex_lock(&c->dev_lock);
	n = sysfs_emit(buf, "%s\n", c->devices);
	mutex_unlock(&c->dev_lock);
	return n;
}
static DEVICE_ATTR_RO(clink_devices);

/*
 * /sys/class/hdx_tm/hdx_tm_callN/clink_error: the eConfigError of the chain
 * now, for a daemon that starts after the event: 0 none, 1 too many Mica
 * pods, 2 Onyx, 3 codecs, 4 Serendipity, 5 devices, 6 topology, 7 cabling.
 * With an error the DSP closes the audio of all the pods.
 */
static ssize_t clink_error_show(struct device *dev, struct device_attribute *attr,
				char *buf)
{
	struct hdx_tm_clink *c = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(c->config_error));
}
static DEVICE_ATTR_RO(clink_error);

/*
 * hdx_tm_clink_event - the handler of the binary CallCallbacks cookie
 *
 * Decodes the struct of each funcIndex the way the unpack* of
 * CLink2CallCallbacksProxyServer do [re/out/avc-audio/control-map.c:
 * 318-393; audio1.c:6717-6997] and publishes it as a uevent (the names in
 * include/uapi/linux/hdx_tm.h).  Runs in the context of the tm1700 poll
 * workqueue (process context).
 *
 * :param priv: the CLink2 state (struct hdx_tm_clink)
 * :type priv: void *
 * :param func: the funcIndex
 * :type func: u32
 * :param args: the struct, little-endian words
 * :type args: const void *
 * :param len: the length of the struct on the wire
 * :type len: size_t
 */
static void hdx_tm_clink_event(void *priv, u32 func, const void *args,
			       size_t len)
{
	struct hdx_tm_clink *c = priv;
	struct hdx_tm *chip = c->chip;
	const u8 *a = args;
	char str[41];

	switch (func) {
	case CLINK_EV_DEVICE_LIST:
		hdx_tm_clink_devices(chip, a, len);
		return;
	case CLINK_EV_MUTE_DELTA:
		if (len < 4)
			break;
		tm1700_emit_event(chip->tm, "CLINK_MUTE", "muted=%u",
				  clink_w(a, 0));
		return;
	case CLINK_EV_VOLUME_LEVEL:
		if (len < 12)
			break;
		tm1700_emit_event(chip->tm, "CLINK_VOLUME",
				  "devtype=%u device=%u volume=%d",
				  clink_w(a, 0), clink_w(a, 1), (s32)clink_w(a, 2));
		return;
	case CLINK_EV_ACTIVE_SPEAKER:
		/* avc unpacks five words; speakerMask is the sixth [audio1.c:6924-6947] */
		if (len < 24)
			break;
		tm1700_emit_event(chip->tm, "CLINK_SPEAKER",
				  "devtype=%u device=%u min=%d max=%d cur=%u mask=%x",
				  clink_w(a, 0), clink_w(a, 1), (s32)clink_w(a, 2),
				  (s32)clink_w(a, 3), clink_w(a, 4), clink_w(a, 5));
		return;
	case CLINK_EV_VGA_ACTION_KEY:
		if (len < 4)
			break;
		tm1700_emit_event(chip->tm, "CLINK_VGA_KEY", "action=%u",
				  clink_w(a, 0));
		return;
	case CLINK_EV_AUDIO_IN_DESTROYED:
	case CLINK_EV_AUDIO_OUT_DESTROYED:
		tm1700_emit_event(chip->tm, "CLINK_AUDIO_DESTROYED", "dir=%s",
				  func == CLINK_EV_AUDIO_IN_DESTROYED ? "in" : "out");
		return;
	case CLINK_EV_REPORT_LOCAL_NUM:
		/* the server takes the string as it is (strlen) [control-map.c:358-360] */
		clink_str(str, a, min_t(size_t, len, sizeof(str) - 1));
		tm1700_emit_event(chip->tm, "CLINK_LOCALNUM", "number=%s", str);
		return;
	case CLINK_EV_USB_CREATED:
	case CLINK_EV_USB_DESTROYED:
		tm1700_emit_event(chip->tm, "CLINK_USB", "created=%d",
				  func == CLINK_EV_USB_CREATED);
		return;
	case CLINK_EV_UI_MASTER_DEFINED:
		tm1700_emit_event(chip->tm, "CLINK_UI_MASTER", "func=%u", func);
		return;
	case CLINK_EV_INVALID_CONFIG:
	case CLINK_EV_INVALID_CONFIG_CLEAR:
		if (len < 4)
			break;
		WRITE_ONCE(c->config_error,
			   func == CLINK_EV_INVALID_CONFIG ? clink_w(a, 0) : 0);
		tm1700_emit_event(chip->tm, "CLINK_CONFIG_ERROR",
				  "error=%u cleared=%d", clink_w(a, 0),
				  func == CLINK_EV_INVALID_CONFIG_CLEAR);
		return;
	case CLINK_EV_CCTL_NOTIFICATION:
		hdx_tm_clink_notification(chip, a, len);
		return;
	case CLINK_EV_CCTL_COMMAND:
		hdx_tm_clink_command(chip, a, len);
		return;
	case CLINK_EV_SESSION_INFO:
		if (len < 0x30)
			break;
		tm1700_emit_event(chip->tm, "CLINK_SI",
				  "index=%u device=%u query=%u types=%u res=%u:%u,%u:%u,%u:%u,%u:%u",
				  clink_w(a, 0), clink_w(a, 1), clink_w(a, 2),
				  clink_w(a, 3), clink_w(a, 4), clink_w(a, 5),
				  clink_w(a, 6), clink_w(a, 7), clink_w(a, 8),
				  clink_w(a, 9), clink_w(a, 10), clink_w(a, 11));
		return;
	case CLINK_EV_KEY_PRESS:
		if (len < 4)
			break;
		tm1700_emit_event(chip->tm, "CLINK_KEY", "keyval=%u",
				  clink_w(a, 0));
		return;
	}
	/*
	 * 12/13 (CLink2AudioCallback: its unpack is a stub that returns
	 * kBadParameter in avc [audio1.c:6717-6727]; the client keeps 12..15
	 * local, mask 0xf000, so they should not even arrive [control-map.c:
	 * 255-263]), any funcIndex outside 7..25 and a struct shorter than
	 * its type: as it came.
	 */
	hdx_tm_clink_raw(chip, func, a, len);
}

/* -------------------------------------------------------------------- */
/* the character device: open / release / ioctl                          */

/*
 * hdx_tm_clink_open - open() of /dev/hdx_tm_callN
 *
 * The CLink2 path has no per-open resource: the EClink module is a single
 * module of the DSP shared by every open (the factory has one EClink
 * [re/out/avc-audio/remmsg-config.c:1164]).  So open() only points the file
 * at the CLink2 state.
 *
 * :param inode: the inode of the device
 * :type inode: struct inode *
 * :param filp: the file
 * :type filp: struct file *
 * :returns: 0
 * :rtype: int
 */
static int hdx_tm_clink_open(struct inode *inode, struct file *filp)
{
	struct hdx_tm_clink *c = container_of(inode->i_cdev,
					      struct hdx_tm_clink, cdev);

	filp->private_data = c;
	return 0;
}

/*
 * hdx_tm_clink_release - release() of /dev/hdx_tm_callN
 *
 * Nothing to free: the CLink2 state is per-chip (allocated in the probe)
 * and the EClink module keeps running while the chip is alive.
 *
 * :param inode: the inode of the device
 * :type inode: struct inode *
 * :param filp: the file
 * :type filp: struct file *
 * :returns: 0
 * :rtype: int
 */
static int hdx_tm_clink_release(struct inode *inode, struct file *filp)
{
	return 0;
}

/*
 * hdx_tm_clink_ioctl - ioctl() of /dev/hdx_tm_callN
 *
 *  - HDX_TM_IOC_CLINK_DIAL (struct hdx_tm_clink_dial): CCtlDialNumber with
 *    cat = type = callID = 0 and no call info.
 *  - HDX_TM_IOC_CLINK_DIAL_EX (struct hdx_tm_clink_dial_ex): CCtlDialNumber
 *    with its nine fields.
 *  - HDX_TM_IOC_CLINK_HANGUP (int call): CCtlHangup 0 0 0 <call>.
 *  - HDX_TM_IOC_CLINK_HANGUP_EX (struct hdx_tm_clink_hangup): CCtlHangup.
 *  - HDX_TM_IOC_CLINK_ANSWER (int call): CCtlAnswer.
 *  - HDX_TM_IOC_CLINK_FLASH (int call): CCtlFlashHook.
 *  - HDX_TM_IOC_CLINK_CONF_ADD / _CONF_DROP (int call): CCtlAddCallToConf /
 *    CCtlDeleteCallFromConf with conference 0.
 *  - HDX_TM_IOC_CLINK_DTMF (int digit): CCtlDtmfStart + CCtlDtmfStop on
 *    call 0, conference 0.
 *  - HDX_TM_IOC_CLINK_DTMF_START / _DTMF_STOP (struct hdx_tm_clink_dtmf).
 *  - HDX_TM_IOC_CLINK_STATE (char *buf): CCtlQueryCall 0.
 *  - HDX_TM_IOC_CLINK_RPC (struct hdx_tm_clink_rpc): any CLink2 function by
 *    name plus up to four u32 arguments.
 *
 * :param filp: the open file
 * :type filp: struct file *
 * :param cmd: the ioctl
 * :type cmd: unsigned int
 * :param arg: the pointer to the argument in userspace
 * :type arg: unsigned long
 * :returns: 0 on success, a negative errno otherwise (-ENOTTY for the rest)
 * :rtype: long
 */
static long hdx_tm_clink_ioctl(struct file *filp, unsigned int cmd,
			       unsigned long arg)
{
	struct hdx_tm_clink *c = filp->private_data;
	void __user *uarg = (void __user *)arg;
	union {
		struct hdx_tm_clink_dial dial;
		struct hdx_tm_clink_dial_ex dial_ex;
		struct hdx_tm_clink_hangup hangup;
		struct hdx_tm_clink_dtmf dtmf;
		struct hdx_tm_clink_rpc rpc;
	} *u;
	int val, ret;

	switch (cmd) {
	case HDX_TM_IOC_CLINK_STATE:
		return hdx_tm_clink_state(c, (char __user *)arg, 128);
	case HDX_TM_IOC_CLINK_HANGUP:
	case HDX_TM_IOC_CLINK_ANSWER:
	case HDX_TM_IOC_CLINK_FLASH:
	case HDX_TM_IOC_CLINK_CONF_ADD:
	case HDX_TM_IOC_CLINK_CONF_DROP:
	case HDX_TM_IOC_CLINK_DTMF:
		if (get_user(val, (int __user *)arg))
			return -EFAULT;
		if (val < 0)
			return -EINVAL;
		mutex_lock(&c->chip->lock);
		switch (cmd) {
		case HDX_TM_IOC_CLINK_HANGUP: {
			struct hdx_tm_clink_hangup h = { .call_id = val };

			ret = hdx_tm_clink_hangup(c, &h);
			break;
		}
		case HDX_TM_IOC_CLINK_ANSWER:
			ret = hdx_tm_clink_answer(c, val);
			break;
		case HDX_TM_IOC_CLINK_FLASH:
			ret = hdx_tm_clink_flash(c, val);
			break;
		case HDX_TM_IOC_CLINK_CONF_ADD:
			ret = hdx_tm_clink_conf_add(c, val);
			break;
		case HDX_TM_IOC_CLINK_CONF_DROP:
			ret = hdx_tm_clink_conf_drop(c, val);
			break;
		default:
			ret = hdx_tm_clink_dtmf(c, val);
		}
		mutex_unlock(&c->chip->lock);
		return ret;
	case HDX_TM_IOC_CLINK_DIAL:
	case HDX_TM_IOC_CLINK_DIAL_EX:
	case HDX_TM_IOC_CLINK_HANGUP_EX:
	case HDX_TM_IOC_CLINK_DTMF_START:
	case HDX_TM_IOC_CLINK_DTMF_STOP:
	case HDX_TM_IOC_CLINK_RPC:
		break;
	default:
		return -ENOTTY;
	}

	u = kzalloc(sizeof(*u), GFP_KERNEL);
	if (!u)
		return -ENOMEM;
	if (copy_from_user(u, uarg, _IOC_SIZE(cmd))) {
		ret = -EFAULT;
		goto out;
	}
	mutex_lock(&c->chip->lock);
	switch (cmd) {
	case HDX_TM_IOC_CLINK_DIAL: {
		struct hdx_tm_clink_dial_ex *d = kzalloc(sizeof(*d), GFP_KERNEL);

		if (!d) {
			ret = -ENOMEM;
			break;
		}
		u->dial.number[sizeof(u->dial.number) - 1] = 0;
		if (strscpy(d->number, u->dial.number, sizeof(d->number)) < 0)
			ret = -EINVAL;
		else
			ret = hdx_tm_clink_dial(c, d);
		kfree(d);
		break;
	}
	case HDX_TM_IOC_CLINK_DIAL_EX:
		u->dial_ex.number[sizeof(u->dial_ex.number) - 1] = 0;
		u->dial_ex.caller_id[sizeof(u->dial_ex.caller_id) - 1] = 0;
		u->dial_ex.call_speed[sizeof(u->dial_ex.call_speed) - 1] = 0;
		u->dial_ex.date[sizeof(u->dial_ex.date) - 1] = 0;
		u->dial_ex.local_number[sizeof(u->dial_ex.local_number) - 1] = 0;
		u->dial_ex.time[sizeof(u->dial_ex.time) - 1] = 0;
		ret = hdx_tm_clink_dial(c, &u->dial_ex);
		break;
	case HDX_TM_IOC_CLINK_HANGUP_EX:
		ret = hdx_tm_clink_hangup(c, &u->hangup);
		break;
	case HDX_TM_IOC_CLINK_DTMF_START:
		ret = hdx_tm_clink_dtmf_start(c, &u->dtmf);
		break;
	case HDX_TM_IOC_CLINK_DTMF_STOP:
		ret = hdx_tm_clink_dtmf_stop(c, &u->dtmf);
		break;
	default:	/* HDX_TM_IOC_CLINK_RPC */
		u->rpc.name[sizeof(u->rpc.name) - 1] = 0;
		ret = hdx_tm_clink_generic(c, &u->rpc);
	}
	mutex_unlock(&c->chip->lock);
out:
	kfree(u);
	return ret;
}

static const struct file_operations hdx_tm_clink_fops = {
	.owner = THIS_MODULE,
	.open = hdx_tm_clink_open,
	.release = hdx_tm_clink_release,
	.unlocked_ioctl = hdx_tm_clink_ioctl,
	.llseek = noop_llseek,
};

/* -------------------------------------------------------------------- */
/* -------------------------------------------------------------------- */
/* the probe / remove of the CLink2 path                                 */

/*
 * The CLink2 module of the DSP, cloned BEFORE the AudioSubsys: the factory
 * makes it in CLink2ApiInit (ModClone of "EClink" on proc 1, retried up to
 * 300 times 10 ms apart [re/out/avc-audio/control-map.c:430-460]), and the
 * audio task of the DSP needs it while the AudioSubsys initializes:
 * AudioCl2Init looks for it with ModFindByName("EClink") for ~5 s and
 * then asserts ("Could not obtain Clink2 module pointer", AudioSetup.c
 * 2049); if it appears while that task is already further on, the task
 * asserts in mod.c:1041.  Measured on the real HDX 7000 (2026-10-28).
 */
int hdx_tm_clink_init(struct hdx_tm *chip)
{
	struct hdx_tm_clink *c;
	int ret;

	c = kzalloc(sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->chip = chip;
	mutex_init(&c->dev_lock);
	chip->clink = c;

	/*
	 * The CallCallbacks cookie of the CLink2 module: the DSP sends its
	 * callbacks (funcIndex 7..25) to this cookie through the
	 * "CallCallbacks" proxy [re/out/avc-audio/proxytables-audio.txt:18],
	 * BINARY, unlike the text events of the AudioSubsys
	 * [re/out/avc-audio/control-map.c:233-271]: hence the raw handler.
	 * It publishes them as uevents (hdx_tm_clink_event).
	 */
	c->cookie = tm1700_new_cookie(chip->tm, NULL, c);
	if (!c->cookie) {
		ret = -ENOMEM;
		goto err_c;
	}
	tm1700_set_raw_event_handler(chip->tm, c->cookie, hdx_tm_clink_event, c);

	/* "EClink", instance 0 [re/out/avc-audio/control-map.c:438] */
	ret = tm1700_mod_create(chip->tm, "EClink", 0, &c->handle, &c->cookie);
	if (ret)
		goto err_cookie;
	return 0;
err_cookie:
	tm1700_del_cookie(chip->tm, c->cookie);
err_c:
	kfree(c);
	chip->clink = NULL;
	return ret;
}

/*
 * CLink2SyncInit(UseExternalLVDS): what SysMsgInit of avc does once the
 * EClink exists (the CLink2SyncInit entry of its proxy table; 1 only on a
 * kRoosevelt whose IDPROM says so, 0 on the HDX 7000)
 * [re/out: SysMsgInit@0x10302f50].  Without it the CLink2 stack of the DSP
 * waits ~120 s, says "starting without client sync" and its discovery of
 * the mic pods times out ("discovery initialization timeout").
 */
int hdx_tm_clink_sync(struct hdx_tm *chip)
{
	struct hdx_tm_clink *c = chip->clink;

	if (!c)
		return -ENODEV;
	return tm1700_call(chip->tm, 0, c->handle, "CLink2SyncInit", NULL, 0, "%d", 0);
}

int hdx_tm_clink_probe(struct hdx_tm *chip, struct device *dev)
{
	struct class *cls = chip->tm_class;
	struct hdx_tm_clink *c = chip->clink;
	int ret;

	/*
	 * The class "hdx_tm" is created by the codec path, which probes
	 * before this one (see the probe of the main file); if it is not
	 * there, the codec path failed and this one fails too.
	 */
	if (!cls || !c)
		return -ENODEV;

	ret = alloc_chrdev_region(&c->devt, 0, 1, "hdx_tm_call");
	if (ret)
		return ret;
	cdev_init(&c->cdev, &hdx_tm_clink_fops);
	c->cdev.owner = THIS_MODULE;
	ret = cdev_add(&c->cdev, c->devt, 1);
	if (ret)
		goto err_devt;
	c->node = device_create(cls, dev, c->devt, c, "hdx_tm_call%d",
				chip->tm_instance);
	if (IS_ERR(c->node)) {
		ret = PTR_ERR(c->node);
		c->node = NULL;
		goto err_cdev;
	}
	if (device_create_file(c->node, &dev_attr_clink_devices))
		dev_warn(dev, "no clink_devices in sysfs\n");
	if (device_create_file(c->node, &dev_attr_clink_error))
		dev_warn(dev, "no clink_error in sysfs\n");
	return 0;
err_cdev:
	cdev_del(&c->cdev);
err_devt:
	unregister_chrdev_region(c->devt, 1);
	c->devt = 0;
	return ret;
}

void hdx_tm_clink_remove(struct hdx_tm *chip)
{
	struct hdx_tm_clink *c = chip->clink;
	struct class *cls;

	if (!c)
		return;

	/*
	 * The class is created by the codec path, which removes after this
	 * one (see the remove of the main file), so it is still there; the
	 * guard keeps the node-less case safe anyway.
	 */
	cls = chip->tm_class;
	if (cls && c->node) {
		device_remove_file(c->node, &dev_attr_clink_error);
		device_remove_file(c->node, &dev_attr_clink_devices);
		device_destroy(cls, c->devt);
	}
	if (c->devt) {
		cdev_del(&c->cdev);
		unregister_chrdev_region(c->devt, 1);
	}
	tm1700_del_cookie(chip->tm, c->cookie);
	kfree(c);
	chip->clink = NULL;
}

MODULE_DESCRIPTION("the CLink2 telephony of the HDX TriMedia audio: /dev/hdx_tm_callN");
MODULE_LICENSE("GPL");
