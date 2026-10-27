// SPDX-License-Identifier: GPL-2.0
/*
 * The CLink2 telephony path of the HDX TriMedia audio: a character device
 * (/dev/hdx_tm_callN, class "hdx_tm") that drives the CLink2 call-control
 * module of the DSP [doc 32 §3.1, §8].
 *
 * The CLink2 module (the factory names it "EClink", instance 0
 * [re/out/avc-audio/remmsg-config.c:1164]) owns the call and conference
 * state of the DSP: dialing, hangup, answer, flash, the conference
 * add/drop, the DTMF and the query of the call/conference state.  Its
 * proxy table (CLink2ProxyFuncTable, 28 functions: CCtl*, DEP*, SI* and
 * CLink2SyncInit) is the full call-control API
 * [re/out/avc-audio/proxytables-audio.txt:16-47].
 *
 * The driver exposes the API in two ways:
 *
 *  1. convenience ioctls for the common operations (dial, hangup, answer,
 *     flash, conference add/drop, DTMF digit, state query);
 *  2. a generic ioctl that forwards ANY CLink2 function by name plus up to
 *     four u32 arguments, so the whole 28-function table is reachable
 *     without a dedicated ioctl per function.
 *
 * The call/conference state the DSP reports (the CCtlNotify* and the
 * command callbacks) arrive at the host cookie through the module's
 * "CallCallbacks" proxy [proxytables-audio.txt:18], the same mechanism the
 * AudioSubsys uses for its events [doc 32 §3.3].  The probe registers the
 * cookie and the event handler, and the handler publishes each
 * notification as a uevent (HDX_TM_EVENT=CALL_STATE / CONF_STATE / ...) so
 * the hdxd daemon can republish it [doc 28].
 *
 * NOTE on direction: in the factory the call state is pushed HOST->DSP —
 * CallStateChangedCallback forwards the SIP state to the EClink module with
 * "CallCallbacks 0 <CallStateChangedArgsT>" [re/out/avc-audio/
 * remmsg-config.c:1126-1177].  The driver registers the cookie for the
 * reverse (DSP->host) direction, which is how the module's own
 * notifications (CCtlNotifyCallState/ConfState and the command callbacks,
 * unpacked in [re/out/avc-audio/audio1.c:6730-6809]) reach the host; both
 * directions use the same "CallCallbacks" proxy function.
 */

#include <linux/cdev.h>
#include <linux/fs.h>
#include <linux/ioctl.h>
#include <linux/module.h>
#include <linux/poll.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <sound/core.h>

#include <uapi/linux/hdx_tm.h>

#include "snd-hdx-trimedia.h"

/*
 * The CallCallbacks funcIndex of the CLink2 module, for the DSP->host
 * notifications.  The factory pushes the call state with funcIndex 0
 * [re/out/avc-audio/remmsg-config.c:1162]; the other indices are inferred
 * from the order of the CCtlNotify* functions of the CLink2ProxyFuncTable
 * [re/out/avc-audio/proxytables-audio.txt:36-42].
 */
enum {
	CLINK_EV_CALL_STATE	= 0,	/* CCtlNotifyCallState */
	CLINK_EV_CONF_STATE	= 1,	/* CCtlNotifyConfState */
	CLINK_EV_CALL_INFO	= 2,	/* CCtlNotifyCallInfo */
	CLINK_EV_CALL_FAIL	= 3,	/* CCtlNotifyCallControlFailure */
};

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
};

/* -------------------------------------------------------------------- */
/* the RPC of the CLink2 module                                          */

/*
 * hdx_tm_clink_call - a tm1700_call on the EClink module with a built fmt
 *
 * The tm1700_call of the transport takes a fixed fmt and varargs; the
 * convenience ioctls know their exact argument count, so they call this
 * with the exact fmt.  The answer is "<eErrorT> <resto>" [doc 32 §3.1];
 * only the transport result is returned (the eErrorT is not parsed here,
 * the caller that needs the response text uses hdx_tm_clink_query).
 *
 * :param c: the CLink2 state
 * :type c: struct hdx_tm_clink
 * :param name: the CLink2 function name
 * :type name: const char *
 * :param fmt: the printf format of the arguments (exact, no varargs)
 * :type fmt: const char *
 * :param a0..a3: the arguments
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
 * used by the state query, where the answer (the call/conference state) is
 * the useful payload, not the eErrorT.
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
/* the convenience operations                                            */

/*
 * hdx_tm_clink_dial - CCtlDialNumber of the CLink2
 *
 * "CCtlDialNumber <number>" on the EClink handle
 * [re/out/avc-audio/proxytables-audio.txt:19 (CCtlDialNumber, off=0xe4)].
 * The argument is the E.164 number as a string (the factory number field is
 * 0x28 bytes [re/out/avc-audio/audio1.c:6760]); the driver sends it with
 * "%s" so the number is not re-parsed as a number.
 *
 * :param c: the CLink2 state
 * :type c: struct hdx_tm_clink
 * :param number: the number to dial (NUL-terminated, < HDX_TM_CLINK_NUM_MAX)
 * :type number: const char *
 * :returns: 0 on RETN, a negative errno otherwise
 * :rtype: int
 */
static int hdx_tm_clink_dial(struct hdx_tm_clink *c, const char *number)
{
	char res[64];

	return tm1700_call(c->chip->tm, 0, c->handle, "CCtlDialNumber",
			   res, sizeof(res), "%s", number);
}

/*
 * hdx_tm_clink_hangup - CCtlHangup of the CLink2
 *
 * "CCtlHangup <callID>" [re/out/avc-audio/proxytables-audio.txt:21
 * (CCtlHangup, off=0xec)].  The callID is 0 for the (single) active call of
 * the DSP, which is the only call model the HDX has.
 *
 * :param c: the CLink2 state
 * :type c: struct hdx_tm_clink
 * :param call: the callID (0 = the active call)
 * :type call: int
 * :returns: 0 on RETN, a negative errno otherwise
 * :rtype: int
 */
static int hdx_tm_clink_hangup(struct hdx_tm_clink *c, int call)
{
	return hdx_tm_clink_call(c, "CCtlHangup", "%d", call, 0, 0, 0, 0);
}

/*
 * hdx_tm_clink_answer - CCtlAnswer of the CLink2
 *
 * "CCtlAnswer <callID>" [re/out/avc-audio/proxytables-audio.txt:22
 * (CCtlAnswer, off=0xf0)].  Answers an incoming call.
 *
 * :param c: the CLink2 state
 * :type c: struct hdx_tm_clink
 * :param call: the callID (0 = the active call)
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
 * "CCtlFlashHook" [re/out/avc-audio/proxytables-audio.txt:26 (CCtlFlashHook,
 * off=0x100)].  The flash (make-brief) of the line, used for the DTMF
 * intertones and the call transfer; it takes no argument.
 *
 * :param c: the CLink2 state
 * :type c: struct hdx_tm_clink
 * :returns: 0 on RETN, a negative errno otherwise
 * :rtype: int
 */
static int hdx_tm_clink_flash(struct hdx_tm_clink *c)
{
	return hdx_tm_clink_call(c, "CCtlFlashHook", "", 0, 0, 0, 0, 0);
}

/*
 * hdx_tm_clink_conf_add - CCtlAddCallToConf of the CLink2
 *
 * "CCtlAddCallToConf <callID>" [re/out/avc-audio/proxytables-audio.txt:29
 * (CCtlAddCallToConf, off=0x10c)].  Adds a call to the (single) conference
 * of the DSP.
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
	return hdx_tm_clink_call(c, "CCtlAddCallToConf", "%d", call, 0, 0,
				 0, 0);
}

/*
 * hdx_tm_clink_conf_drop - CCtlDeleteCallFromConf of the CLink2
 *
 * "CCtlDeleteCallFromConf <callID>" [re/out/avc-audio/proxytables-audio.txt:
 * 30 (CCtlDeleteCallFromConf, off=0x110)].  Removes a call from the
 * conference.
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
	return hdx_tm_clink_call(c, "CCtlDeleteCallFromConf", "%d", call, 0,
				 0, 0, 0);
}

/*
 * hdx_tm_clink_dtmf - CCtlDtmfStart + CCtlDtmfStop of the CLink2
 *
 * "CCtlDtmfStart <digit>" [re/out/avc-audio/proxytables-audio.txt:33
 * (CCtlDtmfStart, off=0x11c)] followed by "CCtlDtmfStop"
 * [proxytables-audio.txt:34 (CCtlDtmfStop, off=0x120)].  The digit is the
 * DTMF value (0-9, 10 = '*', 11 = '#', the kAudioPayloadRfc2833Dtmf
 * encoding [re/out/avc-audio/dwarf1.txt:17]).  The factory's own DTMF goes
 * through the AudioSubsys (eDTMF [re/out/avc-audio/remmsg-config.c:886-887]);
 * the CLink2 path is the call-control one, which is what this driver owns.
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
	int ret;

	if (digit < 0 || digit > 11)
		return -EINVAL;
	ret = hdx_tm_clink_call(c, "CCtlDtmfStart", "%d", digit, 0, 0, 0, 0);
	if (ret)
		return ret;
	return hdx_tm_clink_call(c, "CCtlDtmfStop", "", 0, 0, 0, 0, 0);
}

/*
 * hdx_tm_clink_state - CCtlQueryCall of the CLink2
 *
 * "CCtlQueryCall" [re/out/avc-audio/proxytables-audio.txt:28 (CCtlQueryCall,
 * off=0x108)].  Queries the state of the (active) call; the response text
 * (the call state) is copied to userspace.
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
 * u32 arguments.  The argument string is built from the num_args valid
 * arguments and sent as a single "%s", so the exact argument count of the
 * target function is preserved (the proxy server parses with a fixed
 * sscanf and ignores the rest, but the count is kept faithful to the
 * table).  This is what makes the whole 28-function table (CCtl*, DEP*,
 * SI*, CLink2SyncInit) reachable without a dedicated ioctl per function.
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

/*
 * hdx_tm_clink_event - the event handler of the CallCallbacks cookie
 *
 * The DSP sends the call/conference notifications of the CLink2 module to
 * the host cookie through the "CallCallbacks" proxy
 * [re/out/avc-audio/proxytables-audio.txt:18], the same mechanism the
 * AudioSubsys uses [doc 32 §3.3].  The funcIndex identifies the
 * notification [re/out/avc-audio/remmsg-config.c:1162 (the factory uses 0
 * for the call state); the rest are inferred from the CCtlNotify* order
 * (proxytables-audio.txt:36-42)].  The handler publishes each one as a
 * uevent (HDX_TM_EVENT=CALL_STATE / CONF_STATE / ...) so the hdxd daemon
 * can republish it [doc 28].  Runs in the context of the tm1700 poll
 * workqueue (process context).
 *
 * NOTE: in the factory the call state is pushed HOST->DSP
 * [re/out/avc-audio/remmsg-config.c:1126-1177]; this handler covers the
 * reverse (DSP->host) direction, which is how the module's own
 * notifications reach the host.
 *
 * :param priv: the CLink2 state (struct hdx_tm_clink)
 * :type priv: void *
 * :param func: the funcIndex of the notification
 * :type func: u32
 * :param args: the arguments of the notification (the callID / confID and
 *   the state)
 * :type args: const int[6]
 */
static void hdx_tm_clink_event(void *priv, u32 func, const int args[6])
{
	struct hdx_tm_clink *c = priv;
	struct hdx_tm *chip = c->chip;

	switch (func) {
	case CLINK_EV_CALL_STATE:
		tm1700_emit_event(chip->tm, "CALL_STATE",
				  "call=%d state=%d cause=%d",
				  args[0], args[1], args[2]);
		break;
	case CLINK_EV_CONF_STATE:
		tm1700_emit_event(chip->tm, "CONF_STATE",
				  "conf=%d state=%d calls=%d",
				  args[0], args[1], args[2]);
		break;
	case CLINK_EV_CALL_INFO:
		tm1700_emit_event(chip->tm, "CALL_INFO",
				  "call=%d category=%d", args[0], args[1]);
		break;
	case CLINK_EV_CALL_FAIL:
		tm1700_emit_event(chip->tm, "CALL_FAIL",
				  "call=%d cause=%d", args[0], args[1]);
		break;
	default:
		dev_dbg(chip->card->dev, "clink2 event %u: %d %d %d %d %d %d\n",
			func, args[0], args[1], args[2], args[3], args[4],
			args[5]);
	}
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
 *  - HDX_TM_IOC_CLINK_DIAL (struct hdx_tm_clink_dial): dials the number
 *    (CCtlDialNumber).
 *  - HDX_TM_IOC_CLINK_HANGUP (int call): hangs up (CCtlHangup).
 *  - HDX_TM_IOC_CLINK_ANSWER (int call): answers (CCtlAnswer).
 *  - HDX_TM_IOC_CLINK_FLASH (int): the flash hook (CCtlFlashHook); the int
 *    is ignored (the function takes no argument).
 *  - HDX_TM_IOC_CLINK_CONF_ADD (int call): adds a call to the conference
 *    (CCtlAddCallToConf).
 *  - HDX_TM_IOC_CLINK_CONF_DROP (int call): removes a call from the
 *    conference (CCtlDeleteCallFromConf).
 *  - HDX_TM_IOC_CLINK_DTMF (int digit): sends a DTMF digit (CCtlDtmfStart +
 *    CCtlDtmfStop).
 *  - HDX_TM_IOC_CLINK_STATE (char *buf): queries the call state
 *    (CCtlQueryCall) and copies the response text to the buffer.
 *  - HDX_TM_IOC_CLINK_RPC (struct hdx_tm_clink_rpc): forwards any CLink2
 *    function by name plus up to four u32 arguments (the whole
 *    CLink2ProxyFuncTable is reachable).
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
	struct hdx_tm_clink_dial dial;
	struct hdx_tm_clink_rpc rpc;
	int val, ret;

	switch (cmd) {
	case HDX_TM_IOC_CLINK_DIAL:
		if (copy_from_user(&dial, (void __user *)arg, sizeof(dial)))
			return -EFAULT;
		dial.number[sizeof(dial.number) - 1] = 0;
		mutex_lock(&c->chip->lock);
		ret = hdx_tm_clink_dial(c, dial.number);
		mutex_unlock(&c->chip->lock);
		return ret;
	case HDX_TM_IOC_CLINK_HANGUP:
		if (get_user(val, (int __user *)arg))
			return -EFAULT;
		if (val < 0)
			return -EINVAL;
		mutex_lock(&c->chip->lock);
		ret = hdx_tm_clink_hangup(c, val);
		mutex_unlock(&c->chip->lock);
		return ret;
	case HDX_TM_IOC_CLINK_ANSWER:
		if (get_user(val, (int __user *)arg))
			return -EFAULT;
		if (val < 0)
			return -EINVAL;
		mutex_lock(&c->chip->lock);
		ret = hdx_tm_clink_answer(c, val);
		mutex_unlock(&c->chip->lock);
		return ret;
	case HDX_TM_IOC_CLINK_FLASH:
		mutex_lock(&c->chip->lock);
		ret = hdx_tm_clink_flash(c);
		mutex_unlock(&c->chip->lock);
		return ret;
	case HDX_TM_IOC_CLINK_CONF_ADD:
		if (get_user(val, (int __user *)arg))
			return -EFAULT;
		if (val < 0)
			return -EINVAL;
		mutex_lock(&c->chip->lock);
		ret = hdx_tm_clink_conf_add(c, val);
		mutex_unlock(&c->chip->lock);
		return ret;
	case HDX_TM_IOC_CLINK_CONF_DROP:
		if (get_user(val, (int __user *)arg))
			return -EFAULT;
		if (val < 0)
			return -EINVAL;
		mutex_lock(&c->chip->lock);
		ret = hdx_tm_clink_conf_drop(c, val);
		mutex_unlock(&c->chip->lock);
		return ret;
	case HDX_TM_IOC_CLINK_DTMF:
		if (get_user(val, (int __user *)arg))
			return -EFAULT;
		mutex_lock(&c->chip->lock);
		ret = hdx_tm_clink_dtmf(c, val);
		mutex_unlock(&c->chip->lock);
		return ret;
	case HDX_TM_IOC_CLINK_STATE:
		return hdx_tm_clink_state(c, (char __user *)arg, 128);
	case HDX_TM_IOC_CLINK_RPC:
		if (copy_from_user(&rpc, (void __user *)arg, sizeof(rpc)))
			return -EFAULT;
		rpc.name[sizeof(rpc.name) - 1] = 0;
		mutex_lock(&c->chip->lock);
		ret = hdx_tm_clink_generic(c, &rpc);
		mutex_unlock(&c->chip->lock);
		return ret;
	}
	return -ENOTTY;
}

static const struct file_operations hdx_tm_clink_fops = {
	.owner = THIS_MODULE,
	.open = hdx_tm_clink_open,
	.release = hdx_tm_clink_release,
	.unlocked_ioctl = hdx_tm_clink_ioctl,
	.llseek = noop_llseek,
};

/* -------------------------------------------------------------------- */
/* the probe / remove of the CLink2 path                                 */

int hdx_tm_clink_probe(struct hdx_tm *chip, struct device *dev)
{
	struct class *cls = chip->tm_class;
	struct hdx_tm_clink *c;
	int ret;

	/*
	 * The class "hdx_tm" is created by the codec path, which probes
	 * before this one (see the probe of the main file); if it is not
	 * there, the codec path failed and this one fails too.
	 */
	if (!cls)
		return -ENODEV;

	c = kzalloc(sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->chip = chip;
	chip->clink = c;

	/*
	 * The CallCallbacks cookie of the CLink2 module: the DSP sends the
	 * call/conference notifications to this cookie through the
	 * "CallCallbacks" proxy [re/out/avc-audio/proxytables-audio.txt:18],
	 * the same mechanism the AudioSubsys uses [doc 32 §3.3].  The
	 * handler publishes them as uevents (hdx_tm_clink_event).
	 */
	c->cookie = tm1700_new_cookie(chip->tm, NULL, c);
	if (!c->cookie) {
		ret = -ENOMEM;
		goto err_c;
	}
	tm1700_set_event_handler(chip->tm, c->cookie, hdx_tm_clink_event, c);

	/*
	 * The CLink2 module of the DSP: the factory names it "EClink",
	 * instance 0 [re/out/avc-audio/remmsg-config.c:1164].  (The task
	 * pointed at audio1.c, but the only factory reference to the module
	 * name in the decompiled audio code is remmsg-config.c; the module
	 * itself is created in the comm layer, not in AudioManModInit
	 * [re/out/avc-audio/audio1.c:2286-2603].)
	 */
	ret = tm1700_mod_create(chip->tm, "EClink", 0, &c->handle,
				&c->cookie);
	if (ret)
		goto err_cookie;

	ret = alloc_chrdev_region(&c->devt, 0, 1, "hdx_tm_call");
	if (ret)
		goto err_cookie;
	cdev_init(&c->cdev, &hdx_tm_clink_fops);
	c->cdev.owner = THIS_MODULE;
	ret = cdev_add(&c->cdev, c->devt, 1);
	if (ret)
		goto err_devt;
	c->node = device_create(cls, dev, c->devt, NULL, "hdx_tm_call%d",
				chip->tm_instance);
	if (IS_ERR(c->node)) {
		ret = PTR_ERR(c->node);
		c->node = NULL;
		goto err_cdev;
	}
	return 0;
err_cdev:
	cdev_del(&c->cdev);
err_devt:
	unregister_chrdev_region(c->devt, 1);
	c->devt = 0;
err_cookie:
	tm1700_del_cookie(chip->tm, c->cookie);
err_c:
	kfree(c);
	chip->clink = NULL;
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
	if (cls && c->node)
		device_destroy(cls, c->devt);
	cdev_del(&c->cdev);
	unregister_chrdev_region(c->devt, 1);
	tm1700_del_cookie(chip->tm, c->cookie);
	kfree(c);
	chip->clink = NULL;
}

MODULE_DESCRIPTION("the CLink2 telephony of the HDX TriMedia audio: /dev/hdx_tm_callN");
MODULE_LICENSE("GPL");
