// SPDX-License-Identifier: GPL-2.0
/*
 * JCCP+ protocol layer of the Polycom HDX PTZ cameras.
 *
 * The HDX controls the pan, the tilt and the zoom of its cameras with the
 * JCCP+ protocol (the JVC Camera Control Protocol Plus) over the RS-232
 * ports of the control FPGA.  The camera that hangs from the main camera
 * port is a Polycom Eagle Eye, the MPTZ-9, which is a JCCP+ camera.
 *
 * This driver is the V4L2 face of that protocol: one camera subdev of the
 * V4L2 "camera" class per camera port, with the standard pan, tilt and zoom
 * controls, the standard speed controls, the controls of the user class for
 * everything the protocol has and V4L2 does not (the iris, the focus, the
 * white balance, the gain, the exposure, the video output, the standby and
 * so on), and three ioctls of our own for the raw frames, for what the
 * detection found and for the presets ("puntos").
 *
 * The protocol is the one of the firmware.  Every frame starts with a byte
 * that holds its length:
 *
 *	byte0 = 0x80 | (len - 1)
 *
 * and the rest of the frame is [CMD][ITEM][DATA...].  There is no
 * checksum, no terminator and no address byte: the link is point to
 * point.  The commands are in the .rodata of the "avc" binary of the
 * firmware, next to the name of the function that sends them.
 *
 * The detection of the camera is the one of "DetectCameraProtocol" of the
 * firmware: the JCCP+ cameras answer the GetType probe (82 06 77) with
 * the 26 or the 22 byte descriptor, and when the answer has any other
 * length the firmware falls back to the 26 byte template of the MPTZ-9.
 * The driver also probes the other families that the firmware knows (the
 * RabbitEye cameras and the VISCA cameras of Sony) so that a camera of
 * any of them is detected.
 *
 * Copyright (C) 2026 Polycom HDX clean-room reimplementation
 */

#include <linux/delay.h>
#include <linux/errno.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/moduleparam.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-subdev.h>

#include "hdx-jccp.h"
/* The port interface of the tty driver that owns the UARTs. */
#include "../../../tty/serial/hdx-fpga-uart.h"

#define HDX_JCCP_DRIVER_NAME	"hdx-jccp"

/* The number of ports of the control FPGA that have a camera behind them:
 * the main camera and the three PTZ cameras.
 */
#define HDX_JCCP_MAX_CAMERAS	4

/*
 * The names of the models, the JCCPCamStr[] of the firmware.  The table is
 * an array of strings and not an array of pointers on purpose: a module
 * that has relocations in a read only section cannot be loaded on the
 * 32 bit PowerPC (the relocation would be applied to a page that is
 * mapped read only), and the table of the controls below has the same
 * problem with the names of the controls.
 */
static const char hdx_jccp_model_str[HDX_JCCP_TYPE_MPTZ9 + 1][12] = {
	[HDX_JCCP_TYPE_UNKNOWN]	= "Unknown",
	[HDX_JCCP_TYPE_MPTZ6]		= "MPTZ-6",
	[HDX_JCCP_TYPE_MPTZ6_SD]	= "MPTZ6-SD",
	[HDX_JCCP_TYPE_MPTZ8]		= "MPTZ-8",
	[HDX_JCCP_TYPE_MPTZ9]		= "MPTZ-9",
};

const char *hdx_jccp_model_name(unsigned int type)
{
	if (type > HDX_JCCP_TYPE_MPTZ9)
		type = HDX_JCCP_TYPE_UNKNOWN;

	return hdx_jccp_model_str[type];
}

const char *hdx_jccp_family_name(enum hdx_jccp_family family)
{
	switch (family) {
	case HDX_JCCP_FAMILY_JVC:
		return "JVC";
	case HDX_JCCP_FAMILY_PLCM:
		return "PLCM";
	case HDX_JCCP_FAMILY_RABBITEYE:
		return "RabbitEye";
	case HDX_JCCP_FAMILY_SONY:
		return "Sony";
	default:
		return "none";
	}
}

/*
 * How long the driver waits for the answer of a camera of a port, in
 * milliseconds.
 *
 * The firmware waits 60 seconds for the answer of the camera of a port (the
 * camera may be booting), and that is the value that is used by default.
 * The detection of a camera that is not there must not hold the boot of the
 * system, so the detection runs in the background and this timeout can be
 * lowered (it is also the upper bound of the detection: the three probes of
 * a port share the same deadline, they do not add up).
 */
static unsigned int detect_timeout_ms = 60000;
module_param(detect_timeout_ms, uint, 0444);
MODULE_PARM_DESC(detect_timeout_ms,
		 "How long to wait for the answer of the camera of a port, in milliseconds (default 60000, the timeout of the firmware)");

/* The detection of a port never waits more than the firmware does. */
#define HDX_JCCP_DETECT_TIMEOUT_MAX	60000

/*
 * How long the ioctl of the information waits for the detection to finish,
 * in milliseconds.  The detection runs in the background and can take the
 * whole timeout of the firmware, so the ioctl must not block the caller
 * (the server of ONVIF calls it when it starts): it gives up and answers
 * with what it knows.
 */
static unsigned int info_timeout_ms = 5000;
module_param(info_timeout_ms, uint, 0444);
MODULE_PARM_DESC(info_timeout_ms,
		 "How long the ioctl of the information waits for the detection, in milliseconds (default 5000)");

/* How long to wait for the answer of a command, in milliseconds.  The
 * firmware waits 40 ms for the answer of a command and 251 ms for the
 * answer of the GetType.
 */
#define HDX_JCCP_CMD_TIMEOUT	250

/* How long to wait for the acknowledge of a command whose answer nobody
 * asked for (the moves): the 40 ms the firmware waits for an answer.
 */
#define HDX_JCCP_ACK_TIMEOUT	40

/* How long a single read waits for more bytes, in milliseconds.  The
 * detection reads in slices so that it can be interrupted.
 */
#define HDX_JCCP_READ_SLICE	100

/* The ranges of the position controls, in the units of the protocol. */
/*
 * Pan and tilt: the mechanical limits of the EagleEye, measured on the
 * HDX 7000 (2026-10-30): pan 0 (left) .. 2000 (right), tilt 0 (down) .. 500
 * (up), so the center is 1000/250.  The zoom reads 64 at the wide end; its
 * tele end is not measured, so it goes up to the end of the long form.
 */
#define HDX_JCCP_PAN_MAX	2000
#define HDX_JCCP_TILT_MAX	500
#define HDX_JCCP_ZOOM_MIN	64	/* the wide end, measured */
#define HDX_JCCP_ZOOM_MAX	0x3fff
#define HDX_JCCP_POS_MAX	0x3fff	/* the long form: two bytes of 7 bits */
/*
 * The speeds.  The controls go from 1 (the slowest) to 16 for the three
 * axes; the camera takes 0x10..0x1f for the pan and the tilt and 0..3 for
 * the zoom and refuses anything else with A0 93 40 01 10 (measured on the
 * EagleEye of the HDX 7000, 2026-10-30; the firmware uses 17, 27 and 31
 * for the pan, JvcCameraSetNextPanSpeed).
 */
#define HDX_JCCP_SPEED_MAX	16
#define HDX_JCCP_SPEED_DEF	8
#define HDX_JCCP_PT_SPEED_BASE	0x10

/* The range of the focus position (the camera reads 768, measured). */
#define HDX_JCCP_FOCUS_MAX	0x3ff

/* The sentinel of the GoToPTZPosition: the coordinate does not move. */
#define HDX_JCCP_NO_MOVE	0x7f7f

struct hdx_jccp;

/* One preset ("punto") of a camera. */
struct hdx_jccp_stored_preset {
	unsigned int index;
	s32 pan;
	s32 tilt;
	s32 zoom;
	bool valid;
};

/*
 * A control of the user class: a value that the protocol reads and writes
 * as a single byte.
 */
struct hdx_jccp_value_ctrl {
	u32 id;
	char name[28];
	s32 min;
	s32 max;
	s32 def;
	u16 get_cmd;
	u16 set_cmd;
};

struct hdx_jccp {
	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrl_handler;
	struct hdx_fpga_uart_port *port;
	unsigned int index;		/* the FPGA port */
	/*
	 * The lock of the transactions with the camera: two transactions
	 * can not be interleaved on the same port.
	 */
	struct mutex io_lock;
	/*
	 * The lock of the data of the driver: the detection, the presets
	 * and the positions.
	 */
	struct mutex lock;

	/* the detection of the camera */
	struct work_struct detect_work;
	wait_queue_head_t detect_wait;
	bool detect_done;
	bool detect_stop;
	struct hdx_jccp_info info;

	/* what the camera told us the last time we asked */
	s32 pan, tilt, zoom;
	s32 pan_speed, tilt_speed, zoom_speed;

	struct hdx_jccp_stored_preset presets[HDX_JCCP_PRESET_MAX];
};

/*
 * The probes of the detection.  The first one is the probe of the JCCP+
 * cameras (the MPTZ-9 and the PLCM ones, which answer the same frame),
 * the second one the probe of the RabbitEye cameras and the last four the
 * ones of the VISCA cameras of Sony, which the firmware uses too.
 */
static const u8 hdx_jccp_probe_jccp[HDX_JCCP_PROBE_JCCP_LEN] = {
	0x82, 0x06, 0x77
};
static const u8 hdx_jccp_probe_rabbiteye[HDX_JCCP_PROBE_RABBITEYE_LEN] = {
	0x82, 0x06, 0x7f
};
static const u8 hdx_jccp_probe_sony_type[HDX_JCCP_PROBE_SONY_TYPE_LEN] = {
	0x81, 0x09, 0x00, 0x02, 0xff
};
static const u8 hdx_jccp_probe_sony_eeprom[HDX_JCCP_PROBE_SONY_EEPROM_LEN] = {
	0x81, 0x09, 0x06, 0x23, 0xff
};
static const u8 hdx_jccp_probe_sony_id[HDX_JCCP_PROBE_SONY_ID_LEN] = {
	0x81, 0x01, 0x06, 0x22, 0x13, 0xff
};
static const u8 hdx_jccp_probe_sony_video[HDX_JCCP_PROBE_SONY_VIDEO_LEN] = {
	0x81, 0x01, 0x06, 0x18, 0x00, 0x00
};

/* The device that owns the subdevs of every camera. */
static struct v4l2_device hdx_jccp_v4l2_dev;
static struct hdx_jccp hdx_jccp_cameras[HDX_JCCP_MAX_CAMERAS];
static unsigned int hdx_jccp_nr_cameras;

/* The workqueue that runs the detection of the cameras. */
static struct workqueue_struct *hdx_jccp_wq;

/* ------------------------------------------------------------------ */
/* The protocol                                                         */
/* ------------------------------------------------------------------ */

/*
 * Build a frame of the protocol: the length byte, the command and the
 * data that goes with it.
 */
static unsigned int hdx_jccp_build(u8 *buf, u16 cmd, const u8 *data,
				   unsigned int len)
{
	buf[0] = HDX_JCCP_FRAME_HDR | (len + 2);
	buf[1] = cmd >> 8;
	buf[2] = cmd & 0xff;
	if (len)
		memcpy(&buf[3], data, len);

	return len + 3;
}

/*
 * The short and the long form of the commands that carry a position: the
 * short one is four bytes long and the long one five, with the bits 7 of
 * the two halves of the position in a byte of their own.
 */
static unsigned int hdx_jccp_build_pos(u8 *buf, u16 cmd, u32 pos)
{
	if (pos <= 0x7f) {
		buf[0] = HDX_JCCP_FRAME_HDR | 3;
		buf[1] = cmd >> 8;
		buf[2] = cmd & 0xff;
		buf[3] = pos;
		return 4;
	}

	buf[0] = HDX_JCCP_FRAME_HDR | 4;
	buf[1] = cmd >> 8;
	buf[2] = cmd & 0xff;
	buf[3] = (pos >> 7) & 0x7f;
	buf[4] = pos & 0x7f;

	return 5;
}

/*
 * The GoToPTZPosition frame: the three coordinates at once, with the bits
 * 7 of the two halves of each of them in the byte of the flags.  A
 * coordinate that is the sentinel 0x7f7f does not move.
 */
static unsigned int hdx_jccp_build_goto(u8 *buf, s32 pan, s32 tilt, s32 zoom)
{
	const u32 coord[3] = { pan, tilt, zoom };
	u8 flags = 0;
	unsigned int i;

	buf[0] = HDX_JCCP_FRAME_HDR | 10;
	buf[1] = 0x41;
	buf[2] = 0x50;

	for (i = 0; i < 3; i++) {
		u32 val = coord[i];
		u8 *p = &buf[4 + i * 2];

		if (val == HDX_JCCP_NO_MOVE) {
			p[0] = 0x7f;
			p[1] = 0x7f;
			flags |= 0x03 << (i * 2);
			continue;
		}

		p[0] = (val >> 8) & 0x7f;
		p[1] = val & 0x7f;
		if (val & 0x8000)
			flags |= 0x01 << (i * 2);
		if (val & 0x0080)
			flags |= 0x02 << (i * 2);
	}

	buf[3] = flags;
	buf[10] = 0;

	return 11;
}

/*
 * How many milliseconds are left until the deadline.
 */
static unsigned int hdx_jccp_left(unsigned long deadline)
{
	if (time_after_eq(jiffies, deadline))
		return 0;

	return min_t(unsigned int, jiffies_to_msecs(deadline - jiffies),
		     UINT_MAX);
}

/*
 * Send a frame and read the answer of the camera.  "rxlen" is the most
 * that is read; the reading ends when the frame of the answer is complete
 * (its first byte has the length) or when the camera goes quiet.  The
 * function returns the number of bytes that arrived.
 *
 * The camera answers every command, also the moves, whose answer nobody
 * asks for (rx NULL): that acknowledge is read and dropped here, and so is
 * whatever was left in the FIFO, or it would pass for the start of the
 * next answer (the position read after a move came out wrong).
 */
static int hdx_jccp_xfer(struct hdx_jccp *jccp, const u8 *tx, unsigned int txlen,
			  u8 *rx, unsigned int rxlen, unsigned int timeout)
{
	u8 ack[HDX_JCCP_FRAME_MAX], stale[16];
	bool want = rx != NULL;
	unsigned long deadline;
	unsigned int got = 0;
	int ret;

	if (!want) {
		rx = ack;
		rxlen = sizeof(ack);
		timeout = min_t(unsigned int, timeout, HDX_JCCP_ACK_TIMEOUT);
	}
	deadline = jiffies + msecs_to_jiffies(timeout);

	mutex_lock(&jccp->io_lock);
	hdx_fpga_uart_port_claim(jccp->port);

	while (hdx_fpga_uart_port_read(jccp->port, stale, sizeof(stale), 0) > 0)
		;

	ret = hdx_fpga_uart_port_write(jccp->port, tx, txlen);
	if (ret < 0)
		goto out;

	while (got < rxlen) {
		unsigned int left = hdx_jccp_left(deadline);

		if (!left)
			break;
		if (left > HDX_JCCP_READ_SLICE)
			left = HDX_JCCP_READ_SLICE;

		ret = hdx_fpga_uart_port_read(jccp->port, &rx[got],
					      rxlen - got, left);
		if (ret < 0)
			goto out;
		if (!ret)
			break;
		got += ret;
		/* a whole frame, behind the acknowledge if there is one */
		if (rx[0] == HDX_JCCP_ACK) {
			if (got >= 2 && (rx[1] & HDX_JCCP_FRAME_HDR) &&
			    got >= (rx[1] & HDX_JCCP_LEN_MASK) + 2)
				break;
		} else if ((rx[0] & HDX_JCCP_FRAME_HDR) &&
			   got >= (rx[0] & 0x7fu) + 1) {
			break;
		}
	}

	if (!want)
		got = 0;
	ret = got;

out:
	hdx_fpga_uart_port_release(jccp->port);
	mutex_unlock(&jccp->io_lock);

	return ret;
}

/*
 * Send a command that does not expect an answer of a known length and
 * read whatever the camera sends back.  Returns the number of bytes of the
 * answer (zero when no answer is asked for), or a negative error.
 */
static int hdx_jccp_command(struct hdx_jccp *jccp, u16 cmd, const u8 *data,
			    unsigned int len, u8 *rx, unsigned int rxlen)
{
	u8 buf[HDX_JCCP_FRAME_MAX];
	unsigned int framelen = hdx_jccp_build(buf, cmd, data, len);

	return hdx_jccp_xfer(jccp, buf, framelen, rx, rxlen,
			     HDX_JCCP_CMD_TIMEOUT);
}

/*
 * Read a value of the camera.  The camera answers with an acknowledge
 * (HDX_JCCP_ACK) and a frame of the protocol that repeats the command and
 * carries the value: A0 83 43 04 p (the short form, seven bits) or
 * A0 84 43 05 hi lo (the long form, seven bits in each byte, like the
 * commands that set a position).  The emulator answers without the
 * acknowledge, with a status byte after the length and with the long
 * values in eight bit bytes (85 00 43 04 hi lo); that form is accepted too.
 */
static int hdx_jccp_get_value(struct hdx_jccp *jccp, u16 cmd, int *value)
{
	u8 rx[HDX_JCCP_FRAME_MAX];
	unsigned int flen, dlen, shift;
	const u8 *data;
	int ret;

	memset(rx, 0, sizeof(rx));
	ret = hdx_jccp_command(jccp, cmd, NULL, 0, rx, sizeof(rx));
	if (ret < 0)
		return ret;

	if (ret >= 2 && rx[0] == HDX_JCCP_ACK) {
		flen = (rx[1] & HDX_JCCP_LEN_MASK) + 1;
		if (!(rx[1] & HDX_JCCP_FRAME_HDR) || ret < flen + 1 || flen < 4)
			return -EIO;
		data = &rx[4];
		dlen = flen - 3;
		shift = 7;
	} else {
		flen = (rx[0] & 0x7f) + 1;
		if (!(rx[0] & HDX_JCCP_FRAME_HDR) || ret < flen || flen < 5)
			return -EIO;
		data = &rx[4];
		dlen = flen - 4;
		shift = 8;
	}

	switch (dlen) {
	case 1:
		*value = data[0];
		break;
	case 2:
		*value = (data[0] << shift) | data[1];
		break;
	default:
		return -EIO;
	}

	return 0;
}

/* ------------------------------------------------------------------ */
/* The detection of the camera                                          */
/* ------------------------------------------------------------------ */

/*
 * Read the answer of a probe.  The answer of the JCCP+ cameras does not
 * have a length of its own, so the driver reads until the camera stops
 * talking or until the timeout expires.
 *
 * The deadline is shared by the three probes of a port: the detection of a
 * camera takes at most the timeout of the firmware, not three times it.
 *
 * The probe gives up as soon as the driver is going away (the flag
 * detect_stop): the remove of the module must not wait for the timeout of
 * the firmware.
 */
static int hdx_jccp_send_probe(struct hdx_jccp *jccp,
			       unsigned long deadline, const u8 *probe,
			       unsigned int probelen, u8 *rx,
			       unsigned int max, unsigned int *rxlen)
{
	unsigned int got = 0;
	int ret;

	mutex_lock(&jccp->io_lock);
	hdx_fpga_uart_port_claim(jccp->port);

	ret = hdx_fpga_uart_port_write(jccp->port, probe, probelen);
	if (ret < 0)
		goto out;

	while (got < max) {
		unsigned int left = hdx_jccp_left(deadline);

		if (!left)
			break;
		if (left > HDX_JCCP_READ_SLICE)
			left = HDX_JCCP_READ_SLICE;

		/*
		 * The module is being unloaded: stop the probe instead of
		 * waiting for the rest of the timeout.  The read lasts at
		 * most HDX_JCCP_READ_SLICE, so the remove of the module
		 * returns in a fraction of a second.
		 */
		if (READ_ONCE(jccp->detect_stop))
			break;

		ret = hdx_fpga_uart_port_read(jccp->port, &rx[got],
					      max - got, left);
		if (ret < 0)
			goto out;
		if (!ret) {
			/* Nothing more came in.  If the camera has not
			 * answered at all there is nobody there.
			 */
			if (got)
				break;
			if (time_after_eq(jiffies, deadline))
				break;
			continue;
		}
		got += ret;

		/* The answer of the GetType is 26 or 22 bytes long. */
		if (got >= HDX_JCCP_DESC_LEN)
			break;
	}

	*rxlen = got;

out:
	hdx_fpga_uart_port_release(jccp->port);
	mutex_unlock(&jccp->io_lock);

	return got ? 0 : -ETIMEDOUT;
}

/*
 * Fill the descriptor of the camera with the answer of the GetType.
 */
static void hdx_jccp_parse_desc(struct hdx_jccp *jccp, const u8 *desc,
				 unsigned int len)
{
	struct hdx_jccp_info *info = &jccp->info;
	unsigned int i;

	info->type = desc[HDX_JCCP_DESC_OFF_TYPE];
	info->present = 1;

	/* The name of the model: the type is the index of the table of
	 * the names of the firmware.
	 */
	strscpy(info->model, hdx_jccp_model_name(info->type),
		sizeof(info->model));

	for (i = 0; i < 4; i++) {
		info->sys_fw[i] = desc[HDX_JCCP_DESC_OFF_SYS_FW + i];
		info->cam_fw[i] = desc[HDX_JCCP_DESC_OFF_CAM_FW + i];
	}
	info->sys_fw[4] = '\0';
	info->cam_fw[4] = '\0';

	memcpy(info->caps, &desc[HDX_JCCP_DESC_OFF_CAPS],
	       HDX_JCCP_DESC_CAPS_LEN);

	info->desc_len = min_t(unsigned int, len, sizeof(info->desc));
	memcpy(info->desc, desc, info->desc_len);

	/* The PLCM cameras answer the same probe as the JVC ones, but
	 * they are a Polycom and not a JVC: the firmware tells them
	 * apart by the marker of the vendor (0x10) in the answer.
	 */
	if (desc[4] == 0x10 || desc[5] == 0x10) {
		info->family = HDX_JCCP_FAMILY_PLCM;
		strscpy(info->model, "Polycom Bird Eye", sizeof(info->model));
	} else {
		info->family = HDX_JCCP_FAMILY_JVC;
	}
}

/*
 * The template of 26 bytes that the firmware uses when the answer of the
 * camera does not have the length it expects.  It is the descriptor of the
 * MPTZ-9, so that is the camera that the driver reports.
 */
static void hdx_jccp_use_template(struct hdx_jccp *jccp)
{
	static const u8 template[HDX_JCCP_DESC_LEN] = {
		0x77, 0x04,
		0x30, 0x31, 0x30, 0x30, 0x30, 0x31, 0x30, 0x31,
		0x30, 0x31, 0x30, 0x30, 0x30, 0x31, 0x30, 0x30,
		0x30, 0x31, 0x30, 0x31, 0x00, 0x00, 0x82, 0x01
	};
	struct hdx_jccp_info *info = &jccp->info;

	info->family = HDX_JCCP_FAMILY_JVC;
	info->type = HDX_JCCP_TYPE_MPTZ9;
	info->present = 1;
	info->fallback = 1;
	strscpy(info->model, hdx_jccp_model_name(HDX_JCCP_TYPE_MPTZ9),
		sizeof(info->model));
	info->desc_len = sizeof(template);
	memcpy(info->desc, template, sizeof(template));
}

/*
 * Look for a camera of the RabbitEye family.  The firmware checks that the
 * answer has at least 20 bytes and that the third one is the length of
 * the answer minus two; the number of cameras is the sixth byte and the
 * model the seventh one (0 is the Director, 1 the Director II and 2 the
 * Director III).
 */
static bool hdx_jccp_detect_rabbiteye(struct hdx_jccp *jccp, const u8 *rx,
				      unsigned int len)
{
	struct hdx_jccp_info *info = &jccp->info;

	if (len < 20 || rx[2] + 2 != len)
		return false;

	info->family = HDX_JCCP_FAMILY_RABBITEYE;
	info->present = 1;
	info->type = rx[6];
	switch (rx[6]) {
	case 0:
		strscpy(info->model, "Director", sizeof(info->model));
		break;
	case 1:
		strscpy(info->model, "Director II", sizeof(info->model));
		break;
	case 2:
		strscpy(info->model, "Director III", sizeof(info->model));
		break;
	default:
		strscpy(info->model, "Unknown", sizeof(info->model));
		break;
	}

	info->desc_len = min_t(unsigned int, len, sizeof(info->desc));
	memcpy(info->desc, rx, info->desc_len);

	return true;
}

/*
 * Look for a camera of the VISCA family of Sony.  Their answer holds the
 * vendor and the model of the camera.
 */
static bool hdx_jccp_detect_sony(struct hdx_jccp *jccp, const u8 *rx,
				 unsigned int len)
{
	struct hdx_jccp_info *info = &jccp->info;
	unsigned int vendor, model;

	if (len < 10)
		return false;

	vendor = (rx[2] << 8) | rx[3];
	model = (rx[4] << 8) | rx[5];

	info->family = HDX_JCCP_FAMILY_SONY;
	info->present = 1;
	info->type = model;
	snprintf(info->model, sizeof(info->model), "Sony %04x", model);

	info->desc_len = min_t(unsigned int, len, sizeof(info->desc));
	memcpy(info->desc, rx, info->desc_len);

	pr_info("hdx-jccp: camera %u: vendor %04x, model %04x\n",
		jccp->index + 1, vendor, model);

	return true;
}

/*
 * The detection of the camera of a port.  It runs in the background: the
 * firmware waits up to 60 seconds for the answer of a camera and the boot
 * of the system must not wait for that.
 *
 * The three probes of a port share the same deadline, so the detection
 * never takes more than the timeout of the firmware (detect_timeout_ms),
 * and it stops at once when the module is unloaded.
 */
static void hdx_jccp_detect_work(struct work_struct *work)
{
	struct hdx_jccp *jccp = container_of(work, struct hdx_jccp,
					    detect_work);
	unsigned long deadline;
	unsigned int timeout;
	u8 rx[HDX_JCCP_FRAME_MAX];
	unsigned int len;
	int ret;

	/* The timeout of the firmware is the upper bound of the detection. */
	timeout = min_t(unsigned int, detect_timeout_ms,
			HDX_JCCP_DETECT_TIMEOUT_MAX);
	deadline = jiffies + msecs_to_jiffies(timeout);

	/* The JCCP+ cameras: the MPTZ-9 and its brothers, and the PLCM
	 * ones, which answer the same frame.
	 */
	ret = hdx_jccp_send_probe(jccp, deadline,
				  hdx_jccp_probe_jccp,
				  sizeof(hdx_jccp_probe_jccp), rx,
				  sizeof(rx), &len);
	if (!ret) {
		mutex_lock(&jccp->lock);
		if (len == HDX_JCCP_DESC_LEN || len == HDX_JCCP_DESC_LEN_SHORT)
			hdx_jccp_parse_desc(jccp, rx, len);
		else
			hdx_jccp_use_template(jccp);
		mutex_unlock(&jccp->lock);
		goto out;
	}

	if (READ_ONCE(jccp->detect_stop))
		goto out;

	/* The RabbitEye cameras. */
	ret = hdx_jccp_send_probe(jccp, deadline,
				  hdx_jccp_probe_rabbiteye,
				  sizeof(hdx_jccp_probe_rabbiteye), rx,
				  sizeof(rx), &len);
	if (!ret) {
		mutex_lock(&jccp->lock);
		hdx_jccp_detect_rabbiteye(jccp, rx, len);
		mutex_unlock(&jccp->lock);
		goto out;
	}

	if (READ_ONCE(jccp->detect_stop))
		goto out;

	/* The VISCA cameras of Sony. */
	ret = hdx_jccp_send_probe(jccp, deadline,
				  hdx_jccp_probe_sony_type,
				  sizeof(hdx_jccp_probe_sony_type), rx,
				  sizeof(rx), &len);
	if (!ret) {
		mutex_lock(&jccp->lock);
		hdx_jccp_detect_sony(jccp, rx, len);
		mutex_unlock(&jccp->lock);
	}

out:
	WRITE_ONCE(jccp->detect_done, true);
	wake_up_interruptible(&jccp->detect_wait);
}

/* ------------------------------------------------------------------ */
/* The controls                                                         */
/* ------------------------------------------------------------------ */

static struct hdx_jccp *hdx_jccp_ctrl_to_jccp(struct v4l2_ctrl *ctrl)
{
	return container_of(ctrl->handler, struct hdx_jccp, ctrl_handler);
}

/*
 * The controls of the user class: the values of the protocol that V4L2
 * does not have a control for.
 *
 * The table is not const on purpose: a table that is indexed with a
 * variable needs a table of offsets, and the relocations of that table
 * would be in a read only section, which the 32 bit PowerPC can not
 * relocate when it loads a module.
 */
/*
 * The ranges are the ones that the EagleEye of the HDX 7000 accepts
 * (measured 2026-10-30 with the Set of every value: it answers 92 40 00 or
 * refuses with 93 40 01 10).  The ones that were not measured (they change
 * the video output or the power of the camera) keep the range of a byte.
 */
static struct hdx_jccp_value_ctrl hdx_jccp_value_ctrls[] = {
	{ HDX_JCCP_CID_FOCUS_POS, "Focus Position", 0, HDX_JCCP_FOCUS_MAX, 0,
	  HDX_JCCP_CMD_GET_FOCUS_POS, HDX_JCCP_CMD_SET_FOCUS_POS },
	{ HDX_JCCP_CID_FOCUS_MODE, "Focus Mode", 0, 1, 0,
	  HDX_JCCP_CMD_GET_FOCUS_MODE, HDX_JCCP_CMD_SET_FOCUS_MODE },
	{ HDX_JCCP_CID_IRIS, "Auto Iris Level", 118, 138, 128,
	  HDX_JCCP_CMD_GET_AUTO_IRIS, HDX_JCCP_CMD_SET_AUTO_IRIS },
	{ HDX_JCCP_CID_MASTER_BLACK, "Master Black Level", 118, 138, 128,
	  HDX_JCCP_CMD_GET_MASTER_BLACK, HDX_JCCP_CMD_SET_MASTER_BLACK },
	{ HDX_JCCP_CID_COLOR, "Color Level", 123, 133, 128,
	  HDX_JCCP_CMD_GET_COLOR, HDX_JCCP_CMD_SET_COLOR },
	{ HDX_JCCP_CID_ENHANCE, "Enhance Level", 123, 133, 128,
	  HDX_JCCP_CMD_GET_ENHANCE, HDX_JCCP_CMD_SET_ENHANCE },
	{ HDX_JCCP_CID_WHITE_BALANCE, "White Balance Mode", 0, 10, 1,
	  HDX_JCCP_CMD_GET_WB_MODE, HDX_JCCP_CMD_SET_WB_MODE },
	{ HDX_JCCP_CID_GAIN, "Gain Mode", 0, 5, 5,
	  HDX_JCCP_CMD_GET_GAIN, HDX_JCCP_CMD_SET_GAIN },
	{ HDX_JCCP_CID_EXPOSURE, "Exposure Level", 0, 255, 0,
	  HDX_JCCP_CMD_GET_EXPOSURE, HDX_JCCP_CMD_SET_EXPOSURE },
	{ HDX_JCCP_CID_BACKLIGHT, "Backlight", 0, 4, 0,
	  HDX_JCCP_CMD_GET_BACKLIGHT, HDX_JCCP_CMD_SET_BACKLIGHT },
	{ HDX_JCCP_CID_VIDEO_OUTPUT_MODE, "Video Output Mode", 0, 255, 0,
	  HDX_JCCP_CMD_GET_VIDEO_MODE, HDX_JCCP_CMD_SET_VIDEO_MODE },
	{ HDX_JCCP_CID_VIDEO_OUTPUT_PATH, "Video Output Path", 0, 255, 0,
	  HDX_JCCP_CMD_GET_VIDEO_PATH, HDX_JCCP_CMD_SET_VIDEO_PATH },
	{ HDX_JCCP_CID_HDMI_OUTPUT, "HDMI Output", 0, 255, 0,
	  HDX_JCCP_CMD_GET_HDMI, HDX_JCCP_CMD_SET_HDMI },
	{ HDX_JCCP_CID_TEST_SIGNAL, "Test Signal", 0, 255, 0,
	  HDX_JCCP_CMD_GET_TEST_SIGNAL, HDX_JCCP_CMD_SET_TEST_SIGNAL },
	{ HDX_JCCP_CID_STANDBY, "Standby", 0, 255, 0,
	  HDX_JCCP_CMD_GET_STANDBY, HDX_JCCP_CMD_SET_STANDBY },
	{ HDX_JCCP_CID_START_MODE, "Start Mode Select", 0, 255, 0,
	  HDX_JCCP_CMD_GET_START_MODE, HDX_JCCP_CMD_SET_START_MODE },
	{ HDX_JCCP_CID_AUTO_POWER_OFF, "Auto Power Off", 0, 255, 0,
	  HDX_JCCP_CMD_GET_AUTO_POWER_OFF, HDX_JCCP_CMD_SET_AUTO_POWER_OFF },
	{ HDX_JCCP_CID_PIXEL_COMP, "Pixel Compensation", 0, 255, 0,
	  HDX_JCCP_CMD_GET_PIXEL_COMP, HDX_JCCP_CMD_SET_PIXEL_COMP },
	{ HDX_JCCP_CID_SHUTTER_SPEED, "Manual Shutter Speed", 0, 8, 0,
	  HDX_JCCP_CMD_GET_SHUTTER_SPEED, HDX_JCCP_CMD_SET_SHUTTER_SPEED },
};

static const struct hdx_jccp_value_ctrl *
hdx_jccp_find_value_ctrl(u32 id)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(hdx_jccp_value_ctrls); i++)
		if (hdx_jccp_value_ctrls[i].id == id)
			return &hdx_jccp_value_ctrls[i];

	return NULL;
}

/* Move the camera to an absolute position. */
/*
 * The status answer of a command that does not return a value: A0 92 40 00
 * when the camera takes it, A0 93 40 01 <code> when it refuses it (a speed
 * out of range...) and A0 F0 when the frame is malformed.  No answer at all
 * (the emulator) is taken as success.
 */
static int hdx_jccp_status(const u8 *rx, int len)
{
	if (len < 2 || rx[0] != HDX_JCCP_ACK)
		return 0;
	if (rx[1] == 0x92)
		return 0;
	if (rx[1] == 0x93)
		return -EINVAL;

	return -EIO;
}

static int hdx_jccp_goto(struct hdx_jccp *jccp, u16 cmd, s32 pos)
{
	u8 buf[HDX_JCCP_FRAME_MAX], rx[HDX_JCCP_FRAME_MAX];
	unsigned int len;
	int ret;

	if (pos < 0 || pos > HDX_JCCP_POS_MAX)
		return -ERANGE;

	len = hdx_jccp_build_pos(buf, cmd, pos);

	ret = hdx_jccp_command(jccp, cmd, &buf[3], len - 3, rx, sizeof(rx));
	if (ret < 0)
		return ret;

	return hdx_jccp_status(rx, ret);
}

/*
 * Start a continuous movement.  @speed is the one of the control (1..16);
 * a stop has no speed and its frame carries no data (with a data byte the
 * camera answers A0 F0 and keeps moving).
 */
static int hdx_jccp_move(struct hdx_jccp *jccp, u16 cmd, s32 speed)
{
	u8 data[1], rx[HDX_JCCP_FRAME_MAX];
	unsigned int len = 0;
	int ret;

	switch (cmd) {
	case HDX_JCCP_CMD_PAN_STOP:
	case HDX_JCCP_CMD_TILT_STOP:
	case HDX_JCCP_CMD_ZOOM_STOP:
		break;
	case HDX_JCCP_CMD_ZOOM_START_TELE:
	case HDX_JCCP_CMD_ZOOM_START_WIDE:
		if (speed < 1 || speed > HDX_JCCP_SPEED_MAX)
			return -ERANGE;
		data[0] = (speed - 1) / 4;
		len = 1;
		break;
	default:
		if (speed < 1 || speed > HDX_JCCP_SPEED_MAX)
			return -ERANGE;
		data[0] = HDX_JCCP_PT_SPEED_BASE + speed - 1;
		len = 1;
		break;
	}

	mutex_lock(&jccp->lock);
	ret = hdx_jccp_command(jccp, cmd, data, len, rx, sizeof(rx));
	mutex_unlock(&jccp->lock);
	if (ret < 0)
		return ret;

	return hdx_jccp_status(rx, ret);
}

/*
 * Read the position of the camera.  The camera can be moved by its
 * joystick, so the value is asked to the camera every time.
 */
static int hdx_jccp_g_volatile_ctrl(struct v4l2_ctrl *ctrl)
{
	struct hdx_jccp *jccp = hdx_jccp_ctrl_to_jccp(ctrl);
	const struct hdx_jccp_value_ctrl *vc;
	int ret, value;

	vc = hdx_jccp_find_value_ctrl(ctrl->id);
	if (vc) {
		ret = hdx_jccp_get_value(jccp, vc->get_cmd, &value);
		if (ret)
			return ret;
		ctrl->val = value;
		return 0;
	}

	switch (ctrl->id) {
	case V4L2_CID_PAN_ABSOLUTE:
		ret = hdx_jccp_get_value(jccp, HDX_JCCP_CMD_GET_PAN_POSITION,
					  &value);
		if (!ret)
			jccp->pan = value;
		break;
	case V4L2_CID_TILT_ABSOLUTE:
		ret = hdx_jccp_get_value(jccp, HDX_JCCP_CMD_GET_TILT_POSITION,
					  &value);
		if (!ret)
			jccp->tilt = value;
		break;
	case V4L2_CID_ZOOM_ABSOLUTE:
		ret = hdx_jccp_get_value(jccp, HDX_JCCP_CMD_GET_ZOOM_POSITION,
					  &value);
		if (!ret)
			jccp->zoom = value;
		break;
	default:
		/* The speeds and the relative movements are not read back
		 * from the camera: the firmware keeps them in its own
		 * state and sends them with the next movement.
		 */
		ret = 0;
		break;
	}

	if (ret)
		return ret;

	switch (ctrl->id) {
	case V4L2_CID_PAN_ABSOLUTE:
		ctrl->val = jccp->pan;
		break;
	case V4L2_CID_TILT_ABSOLUTE:
		ctrl->val = jccp->tilt;
		break;
	case V4L2_CID_ZOOM_ABSOLUTE:
		ctrl->val = jccp->zoom;
		break;
	}

	return 0;
}

/*
 * Move the camera, or change the speed of the movements.
 */
static int hdx_jccp_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct hdx_jccp *jccp = hdx_jccp_ctrl_to_jccp(ctrl);
	const struct hdx_jccp_value_ctrl *vc;
	int ret;

	/*
	 * A value goes in the short form (one byte of seven bits) or in the
	 * long one (two), like a position: 83 41 33 v / 84 41 33 01 v.  A
	 * byte with the bit 7 set would be the start of a frame.
	 */
	vc = hdx_jccp_find_value_ctrl(ctrl->id);
	if (vc)
		return hdx_jccp_goto(jccp, vc->set_cmd, ctrl->val);

	if (ctrl->id == HDX_JCCP_CID_ONE_PUSH_WB) {
		u8 rx[HDX_JCCP_FRAME_MAX];

		ret = hdx_jccp_command(jccp, HDX_JCCP_CMD_ONE_PUSH_WB, NULL, 0,
				       rx, sizeof(rx));
		return ret < 0 ? ret : hdx_jccp_status(rx, ret);
	}

	switch (ctrl->id) {
	case V4L2_CID_PAN_ABSOLUTE:
		ret = hdx_jccp_goto(jccp, HDX_JCCP_CMD_PAN_TO_POSITION,
				    ctrl->val);
		if (!ret)
			jccp->pan = ctrl->val;
		break;
	case V4L2_CID_TILT_ABSOLUTE:
		ret = hdx_jccp_goto(jccp, HDX_JCCP_CMD_TILT_TO_POSITION,
				    ctrl->val);
		if (!ret)
			jccp->tilt = ctrl->val;
		break;
	case V4L2_CID_ZOOM_ABSOLUTE:
		ret = hdx_jccp_goto(jccp, HDX_JCCP_CMD_ZOOM_TO_POSITION,
				    ctrl->val);
		if (!ret)
			jccp->zoom = ctrl->val;
		break;
	case V4L2_CID_PAN_SPEED:
		jccp->pan_speed = ctrl->val;
		ret = 0;
		break;
	case V4L2_CID_TILT_SPEED:
		jccp->tilt_speed = ctrl->val;
		ret = 0;
		break;
	case HDX_JCCP_CID_ZOOM_SPEED:
		jccp->zoom_speed = ctrl->val;
		ret = 0;
		break;
	case V4L2_CID_PAN_RELATIVE:
		/* A relative movement: the sign of the value is the
		 * direction and the speed is the one of the control of the
		 * speed.
		 */
		if (!ctrl->val) {
			ret = hdx_jccp_move(jccp, HDX_JCCP_CMD_PAN_STOP, 0);
		} else {
			u16 cmd = ctrl->val < 0 ?
				HDX_JCCP_CMD_PAN_START_LEFT :
				HDX_JCCP_CMD_PAN_START_RIGHT;

			ret = hdx_jccp_move(jccp, cmd, jccp->pan_speed);
		}
		break;
	case V4L2_CID_TILT_RELATIVE:
		if (!ctrl->val) {
			ret = hdx_jccp_move(jccp, HDX_JCCP_CMD_TILT_STOP, 0);
		} else {
			u16 cmd = ctrl->val < 0 ?
				HDX_JCCP_CMD_TILT_START_DOWN :
				HDX_JCCP_CMD_TILT_START_UP;

			ret = hdx_jccp_move(jccp, cmd, jccp->tilt_speed);
		}
		break;
	case V4L2_CID_ZOOM_RELATIVE:
		if (!ctrl->val) {
			ret = hdx_jccp_move(jccp, HDX_JCCP_CMD_ZOOM_STOP, 0);
		} else {
			u16 cmd = ctrl->val < 0 ?
				HDX_JCCP_CMD_ZOOM_START_WIDE :
				HDX_JCCP_CMD_ZOOM_START_TELE;

			ret = hdx_jccp_move(jccp, cmd, jccp->zoom_speed);
		}
		break;
	default:
		ret = -EINVAL;
		break;
	}

	return ret;
}

static const struct v4l2_ctrl_ops hdx_jccp_ctrl_ops = {
	.g_volatile_ctrl = hdx_jccp_g_volatile_ctrl,
	.s_ctrl = hdx_jccp_s_ctrl,
};

#define HDX_JCCP_CTRL_LIVE	(V4L2_CTRL_FLAG_VOLATILE | V4L2_CTRL_FLAG_EXECUTE_ON_WRITE)

static int hdx_jccp_ctrl_init(struct hdx_jccp *jccp)
{
	struct v4l2_ctrl_handler *hdl = &jccp->ctrl_handler;
	struct v4l2_ctrl_config cfg;
	struct v4l2_ctrl *pos;
	unsigned int i;
	int ret;

	ret = v4l2_ctrl_handler_init(hdl, 32);
	if (ret)
		return ret;

	/*
	 * The position (and the values below) are read from the camera every
	 * time (g_volatile_ctrl): the joystick, the continuous moves and the
	 * presets move it.  VOLATILE alone would make the framework skip
	 * s_ctrl (it cannot compare with a cached value), so the controls that
	 * are also written are EXECUTE_ON_WRITE too.
	 */
	pos = v4l2_ctrl_new_std(hdl, &hdx_jccp_ctrl_ops, V4L2_CID_PAN_ABSOLUTE,
				0, HDX_JCCP_PAN_MAX, 1, HDX_JCCP_PAN_MAX / 2);
	if (pos)
		pos->flags |= HDX_JCCP_CTRL_LIVE;
	pos = v4l2_ctrl_new_std(hdl, &hdx_jccp_ctrl_ops, V4L2_CID_TILT_ABSOLUTE,
				0, HDX_JCCP_TILT_MAX, 1, HDX_JCCP_TILT_MAX / 2);
	if (pos)
		pos->flags |= HDX_JCCP_CTRL_LIVE;
	pos = v4l2_ctrl_new_std(hdl, &hdx_jccp_ctrl_ops, V4L2_CID_ZOOM_ABSOLUTE,
				HDX_JCCP_ZOOM_MIN, HDX_JCCP_ZOOM_MAX, 1,
				HDX_JCCP_ZOOM_MIN);
	if (pos)
		pos->flags |= HDX_JCCP_CTRL_LIVE;
	v4l2_ctrl_new_std(hdl, &hdx_jccp_ctrl_ops, V4L2_CID_PAN_SPEED,
			  1, HDX_JCCP_SPEED_MAX, 1, HDX_JCCP_SPEED_DEF);
	v4l2_ctrl_new_std(hdl, &hdx_jccp_ctrl_ops, V4L2_CID_TILT_SPEED,
			  1, HDX_JCCP_SPEED_MAX, 1, HDX_JCCP_SPEED_DEF);

	/* The relative movements: the sign of the value is the direction
	 * and a value of zero stops the camera.
	 */
	v4l2_ctrl_new_std(hdl, &hdx_jccp_ctrl_ops, V4L2_CID_PAN_RELATIVE,
			  -1, 1, 1, 0);
	v4l2_ctrl_new_std(hdl, &hdx_jccp_ctrl_ops, V4L2_CID_TILT_RELATIVE,
			  -1, 1, 1, 0);
	v4l2_ctrl_new_std(hdl, &hdx_jccp_ctrl_ops, V4L2_CID_ZOOM_RELATIVE,
			  -1, 1, 1, 0);

	/* The speed of the zoom: the camera class of V4L2 has no control
	 * for it, so it is a control of the user class.
	 */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ops = &hdx_jccp_ctrl_ops;
	cfg.id = HDX_JCCP_CID_ZOOM_SPEED;
	cfg.name = "Zoom, Speed";
	cfg.type = V4L2_CTRL_TYPE_INTEGER;
	cfg.min = 1;
	cfg.max = HDX_JCCP_SPEED_MAX;
	cfg.step = 1;
	cfg.def = HDX_JCCP_SPEED_DEF;
	v4l2_ctrl_new_custom(hdl, &cfg, NULL);

	/* The values of the protocol that V4L2 does not have a control
	 * for.
	 */
	for (i = 0; i < ARRAY_SIZE(hdx_jccp_value_ctrls); i++) {
		const struct hdx_jccp_value_ctrl *vc = &hdx_jccp_value_ctrls[i];

		memset(&cfg, 0, sizeof(cfg));
		cfg.ops = &hdx_jccp_ctrl_ops;
		cfg.id = vc->id;
		cfg.name = vc->name;
		cfg.type = V4L2_CTRL_TYPE_INTEGER;
		cfg.min = vc->min;
		cfg.max = vc->max;
		cfg.step = 1;
		cfg.def = vc->def;
		cfg.flags = HDX_JCCP_CTRL_LIVE;
		v4l2_ctrl_new_custom(hdl, &cfg, NULL);
	}

	/* The one push of the white balance is a command, not a value. */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ops = &hdx_jccp_ctrl_ops;
	cfg.id = HDX_JCCP_CID_ONE_PUSH_WB;
	cfg.name = "One Push White Balance";
	cfg.type = V4L2_CTRL_TYPE_BUTTON;
	cfg.min = 0;
	cfg.max = 1;
	cfg.step = 1;
	cfg.def = 0;
	v4l2_ctrl_new_custom(hdl, &cfg, NULL);

	if (hdl->error) {
		ret = hdl->error;
		v4l2_ctrl_handler_free(hdl);
		return ret;
	}

	jccp->sd.ctrl_handler = hdl;

	return 0;
}

/* ------------------------------------------------------------------ */
/* The ioctls of the driver                                             */
/* ------------------------------------------------------------------ */

/*
 * Send a raw frame of the protocol and get the answer of the camera.
 *
 * The argument of an ioctl of V4L2 is a copy of the structure in the
 * kernel (the core of V4L2 does the copy to and from the user space), so
 * there is nothing to copy here.
 */
static long hdx_jccp_ioctl_raw(struct hdx_jccp *jccp, void *arg)
{
	struct hdx_jccp_raw *raw = arg;
	u8 rx[HDX_JCCP_FRAME_MAX];
	int ret;

	if (raw->len < 2 || raw->len > HDX_JCCP_FRAME_MAX)
		return -EINVAL;

	ret = hdx_jccp_xfer(jccp, raw->data, raw->len, rx, sizeof(rx),
			    HDX_JCCP_CMD_TIMEOUT);

	if (ret < 0)
		return ret;

	memcpy(raw->data, rx, ret);
	raw->len = ret;

	return 0;
}

/*
 * What the detection found.  The ioctl waits for the detection to finish,
 * but not forever: the detection runs in the background and can take the
 * whole timeout of the firmware (detect_timeout_ms), and the caller (the
 * server of ONVIF) must not be stuck for minutes.  When the detection is
 * not finished yet the ioctl answers with what is known so far.
 */
static long hdx_jccp_ioctl_info(struct hdx_jccp *jccp, void *arg)
{
	struct hdx_jccp_info *info = arg;

	if (!READ_ONCE(jccp->detect_done)) {
		int ret;

		ret = wait_event_interruptible_timeout(jccp->detect_wait,
						       READ_ONCE(jccp->detect_done),
						       msecs_to_jiffies(info_timeout_ms));
		if (ret < 0)
			return ret;
		if (!ret) {
			mutex_lock(&jccp->lock);
			*info = jccp->info;
			mutex_unlock(&jccp->lock);
			return -ETIMEDOUT;
		}
	}

	mutex_lock(&jccp->lock);
	*info = jccp->info;
	mutex_unlock(&jccp->lock);

	info->detected = 1;

	return 0;
}

/*
 * Copy a preset of the driver to the one of the user space.
 */
static void hdx_jccp_preset_to_user(struct hdx_jccp_preset *user,
				     const struct hdx_jccp_stored_preset *preset)
{
	user->index = preset->index;
	user->pan = preset->pan;
	user->tilt = preset->tilt;
	user->zoom = preset->zoom;
	user->valid = preset->valid;
}

/*
 * The presets ("puntos").  The firmware has 31 of them and stores the
 * position of the camera, which it puts back with a GoToPTZPosition.
 */
static long hdx_jccp_ioctl_preset(struct hdx_jccp *jccp, void *arg)
{
	struct hdx_jccp_preset_req *req = arg;
	u8 buf[HDX_JCCP_FRAME_MAX];
	unsigned int len;
	unsigned int i;
	int ret;

	if (req->op > HDX_JCCP_PRESET_OP_STORE)
		return -EINVAL;

	if (req->op != HDX_JCCP_PRESET_OP_LIST &&
	    req->index >= HDX_JCCP_PRESET_MAX)
		return -EINVAL;

	switch (req->op) {
	case HDX_JCCP_PRESET_OP_GET:
		mutex_lock(&jccp->lock);
		hdx_jccp_preset_to_user(&req->preset,
					&jccp->presets[req->index]);
		mutex_unlock(&jccp->lock);
		break;
	case HDX_JCCP_PRESET_OP_SET: {
		int pan, tilt, zoom;

		/*
		 * The position is asked to the camera: it may have been moved
		 * by a continuous movement or by its joystick, and the last
		 * absolute position that the driver sent is not where it is.
		 */
		ret = hdx_jccp_get_value(jccp, HDX_JCCP_CMD_GET_PAN_POSITION,
					 &pan);
		if (!ret)
			ret = hdx_jccp_get_value(jccp,
						 HDX_JCCP_CMD_GET_TILT_POSITION,
						 &tilt);
		if (!ret)
			ret = hdx_jccp_get_value(jccp,
						 HDX_JCCP_CMD_GET_ZOOM_POSITION,
						 &zoom);
		if (ret)
			return ret;

		mutex_lock(&jccp->lock);
		jccp->pan = pan;
		jccp->tilt = tilt;
		jccp->zoom = zoom;
		jccp->presets[req->index].index = req->index;
		jccp->presets[req->index].pan = pan;
		jccp->presets[req->index].tilt = tilt;
		jccp->presets[req->index].zoom = zoom;
		jccp->presets[req->index].valid = true;
		mutex_unlock(&jccp->lock);
		break;
	}
	case HDX_JCCP_PRESET_OP_STORE:
		/*
		 * A position that somebody else keeps (the presets that the
		 * API saves on disk and gives back after a reboot or a reload
		 * of the module).
		 */
		if (req->preset.pan < 0 || req->preset.pan > HDX_JCCP_PAN_MAX ||
		    req->preset.tilt < 0 ||
		    req->preset.tilt > HDX_JCCP_TILT_MAX ||
		    req->preset.zoom < HDX_JCCP_ZOOM_MIN ||
		    req->preset.zoom > HDX_JCCP_ZOOM_MAX)
			return -ERANGE;
		mutex_lock(&jccp->lock);
		jccp->presets[req->index].index = req->index;
		jccp->presets[req->index].pan = req->preset.pan;
		jccp->presets[req->index].tilt = req->preset.tilt;
		jccp->presets[req->index].zoom = req->preset.zoom;
		jccp->presets[req->index].valid = true;
		mutex_unlock(&jccp->lock);
		break;
	case HDX_JCCP_PRESET_OP_DELETE:
		mutex_lock(&jccp->lock);
		jccp->presets[req->index].valid = false;
		mutex_unlock(&jccp->lock);
		break;
	case HDX_JCCP_PRESET_OP_LIST:
		mutex_lock(&jccp->lock);
		req->count = 0;
		for (i = 0; i < HDX_JCCP_PRESET_MAX; i++) {
			if (!jccp->presets[i].valid)
				continue;
			hdx_jccp_preset_to_user(&req->presets[req->count++],
						&jccp->presets[i]);
		}
		mutex_unlock(&jccp->lock);
		break;
	case HDX_JCCP_PRESET_OP_RECALL:
		mutex_lock(&jccp->lock);
		if (!jccp->presets[req->index].valid) {
			mutex_unlock(&jccp->lock);
			return -ENOENT;
		}
		hdx_jccp_preset_to_user(&req->preset,
					&jccp->presets[req->index]);
		len = hdx_jccp_build_goto(buf, req->preset.pan,
					  req->preset.tilt, req->preset.zoom);
		mutex_unlock(&jccp->lock);
		ret = hdx_jccp_command(jccp, HDX_JCCP_CMD_GOTO_PTZ_POSITION,
					&buf[3], len - 3, NULL, 0);
		mutex_lock(&jccp->lock);
		if (!ret) {
			jccp->pan = req->preset.pan;
			jccp->tilt = req->preset.tilt;
			jccp->zoom = req->preset.zoom;
		}
		mutex_unlock(&jccp->lock);
		if (ret)
			return ret;
		break;
	}

	return 0;
}

static long hdx_jccp_ioctl(struct v4l2_subdev *sd, unsigned int cmd,
			    void *arg)
{
	struct hdx_jccp *jccp = container_of(sd, struct hdx_jccp, sd);

	switch (cmd) {
	case HDX_JCCP_IOCTL_RAW:
		return hdx_jccp_ioctl_raw(jccp, arg);
	case HDX_JCCP_IOCTL_INFO:
		return hdx_jccp_ioctl_info(jccp, arg);
	case HDX_JCCP_IOCTL_PRESET:
		return hdx_jccp_ioctl_preset(jccp, arg);
	}

	return -ENOTTY;
}

/* ------------------------------------------------------------------ */
/* The subdev                                                           */
/* ------------------------------------------------------------------ */

static const struct v4l2_subdev_core_ops hdx_jccp_core_ops = {
	.ioctl = hdx_jccp_ioctl,
};

static const struct v4l2_subdev_video_ops hdx_jccp_video_ops = {
};

static const struct v4l2_subdev_ops hdx_jccp_subdev_ops = {
	.core = &hdx_jccp_core_ops,
	.video = &hdx_jccp_video_ops,
};

/* ------------------------------------------------------------------ */
/* The module                                                           */
/* ------------------------------------------------------------------ */

static void hdx_jccp_release(void *data)
{
	struct hdx_jccp *jccp = data;

	mutex_destroy(&jccp->lock);
	mutex_destroy(&jccp->io_lock);
	v4l2_ctrl_handler_free(&jccp->ctrl_handler);
}

static int hdx_jccp_probe(struct platform_device *pdev)
{
	unsigned int i;
	int ret;

	strscpy(hdx_jccp_v4l2_dev.name, HDX_JCCP_DRIVER_NAME,
		sizeof(hdx_jccp_v4l2_dev.name));

	/*
	 * The device of V4L2 is registered with the platform device as
	 * its parent: the core of V4L2 does not take a reference to the
	 * module of the subdevs when the parent belongs to it, and that
	 * is what makes the module unloadable.
	 */
	ret = v4l2_device_register(&pdev->dev, &hdx_jccp_v4l2_dev);
	if (ret)
		return ret;

	hdx_jccp_wq = alloc_workqueue("hdx-jccp", WQ_MEM_RECLAIM | WQ_UNBOUND,
				      0);
	if (!hdx_jccp_wq) {
		ret = -ENOMEM;
		goto err_unregister;
	}

	for (i = 0; i < HDX_JCCP_MAX_CAMERAS; i++) {
		struct hdx_jccp *jccp = &hdx_jccp_cameras[i];
		struct hdx_fpga_uart_port *port;

		port = hdx_fpga_uart_get_camera_port(i + 1);
		if (!port)
			continue;

		memset(jccp, 0, sizeof(*jccp));
		mutex_init(&jccp->lock);
		mutex_init(&jccp->io_lock);
		init_waitqueue_head(&jccp->detect_wait);
		jccp->port = port;
		jccp->index = i;
		jccp->pan_speed = HDX_JCCP_SPEED_DEF;
		jccp->tilt_speed = HDX_JCCP_SPEED_DEF;
		jccp->zoom_speed = HDX_JCCP_SPEED_DEF;

		/* The line of the camera: 9600 baud, 8 bits, even parity
		 * and one stop bit, the settings that the firmware uses
		 * when it opens the port to look for a camera.
		 */
		ret = hdx_fpga_uart_port_set_line(port, HDX_JCCP_BAUD,
						   HDX_JCCP_PARITY_EVEN,
						   3, 1);
		if (ret) {
			mutex_destroy(&jccp->lock);
			goto err_unregister;
		}

		ret = hdx_jccp_ctrl_init(jccp);
		if (ret) {
			mutex_destroy(&jccp->lock);
			mutex_destroy(&jccp->io_lock);
			goto err_unregister;
		}

		v4l2_subdev_init(&jccp->sd, &hdx_jccp_subdev_ops);
		jccp->sd.entity.function = MEDIA_ENT_F_CAM_SENSOR;
		jccp->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
		jccp->sd.dev = hdx_jccp_v4l2_dev.dev;
		snprintf(jccp->sd.name, sizeof(jccp->sd.name),
			 "hdx-jccp%u", i);

		ret = v4l2_device_register_subdev(&hdx_jccp_v4l2_dev, &jccp->sd);
		if (ret) {
			v4l2_ctrl_handler_free(&jccp->ctrl_handler);
			mutex_destroy(&jccp->lock);
			goto err_unregister;
		}

		hdx_jccp_nr_cameras++;
	}

	/*
	 * hdx_fpga_uart_get_camera_port() only fails for the camera ports
	 * when the driver of the UARTs has not probed yet: try again later.
	 */
	if (!hdx_jccp_nr_cameras) {
		ret = dev_err_probe(&pdev->dev, -EPROBE_DEFER,
				    "the PTZ camera ports are not there yet\n");
		goto err_unregister;
	}

	ret = v4l2_device_register_subdev_nodes(&hdx_jccp_v4l2_dev);
	if (ret)
		goto err_unregister;

	/* The detection of the cameras runs in the background: the
	 * firmware waits up to 60 seconds for the answer of a camera and
	 * the boot of the system must not wait for that.
	 */
	for (i = 0; i < hdx_jccp_nr_cameras; i++) {
		struct hdx_jccp *jccp = &hdx_jccp_cameras[i];

		INIT_WORK(&jccp->detect_work, hdx_jccp_detect_work);
		queue_work(hdx_jccp_wq, &jccp->detect_work);
	}

	return 0;

err_unregister:
	for (i = 0; i < hdx_jccp_nr_cameras; i++) {
		struct hdx_jccp *jccp = &hdx_jccp_cameras[i];

		/* The detection must not be running when the state of the
		 * camera goes away (the same reason as in the remove).
		 */
		WRITE_ONCE(jccp->detect_stop, true);
		cancel_work_sync(&jccp->detect_work);

		v4l2_device_unregister_subdev(&jccp->sd);
		hdx_jccp_release(jccp);
	}
	hdx_jccp_nr_cameras = 0;
	v4l2_device_unregister(&hdx_jccp_v4l2_dev);

	/*
	 * The workqueue is only created if the allocation did not fail: in
	 * the path of error it can be NULL, and destroy_workqueue() of a
	 * NULL is an oops of the kernel.
	 */
	if (hdx_jccp_wq) {
		destroy_workqueue(hdx_jccp_wq);
		hdx_jccp_wq = NULL;
	}

	return ret;
}

static void hdx_jccp_remove(struct platform_device *pdev)
{
	unsigned int i;

	for (i = 0; i < hdx_jccp_nr_cameras; i++) {
		struct hdx_jccp *jccp = &hdx_jccp_cameras[i];

		/*
		 * The detection may be in the middle of a probe, and a probe
		 * waits for the answer of a camera (up to the timeout of the
		 * firmware).  The flag tells the probe to stop at once, so
		 * the cancel below returns in a fraction of a second and the
		 * unload of the module does not hold the system.
		 */
		WRITE_ONCE(jccp->detect_stop, true);
		cancel_work_sync(&jccp->detect_work);

		v4l2_device_unregister_subdev(&jccp->sd);
		hdx_jccp_release(jccp);
	}

	hdx_jccp_nr_cameras = 0;
	v4l2_device_unregister(&hdx_jccp_v4l2_dev);

	/* the workqueue exists only if the probe got that far */
	if (hdx_jccp_wq) {
		destroy_workqueue(hdx_jccp_wq);
		hdx_jccp_wq = NULL;
	}
}

static const struct of_device_id hdx_jccp_of_match[] = {
	{ .compatible = "polycom,hdx-jccp" },
	{ }
};

static struct platform_driver hdx_jccp_pdrv = {
	.probe = hdx_jccp_probe,
	.remove = hdx_jccp_remove,
	.driver = {
		.name = HDX_JCCP_DRIVER_NAME,
		.of_match_table = hdx_jccp_of_match,
	},
};

module_platform_driver(hdx_jccp_pdrv);

MODULE_AUTHOR("Polycom HDX clean-room reimplementation");
MODULE_DESCRIPTION("JCCP+ PTZ layer for the Polycom HDX cameras");
MODULE_LICENSE("GPL");
