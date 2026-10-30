/* SPDX-License-Identifier: GPL-2.0 */
/*
 * JCCP+ protocol layer of the Polycom HDX PTZ cameras.
 *
 * Copyright (C) 2026 Polycom HDX clean-room reimplementation
 */

#ifndef _HDX_JCCP_H
#define _HDX_JCCP_H

#include <linux/types.h>
#include <linux/v4l2-controls.h>

/*
 * The ABI with the user space (the ioctls, the structures y los
 * enumerados): the uapi header, que es la unica definicion del
 * contrato.  El servidor de ONVIF incluye el mismo fichero.
 */
#include <linux/hdx-jccp.h>

/*
 * The physical layer of the link (the "DetectCameraProtocol" of the
 * firmware opens the port with these settings):
 *
 *	9600 baud, 8 data bits, even parity, 1 stop bit, no flow control.
 *
 * The link is point to point: one camera per port, there is no address
 * byte and there is no checksum.
 */
#define HDX_JCCP_BAUD		9600
#define HDX_JCCP_PARITY_EVEN	2

/*
 * The framing.
 *
 * Every frame starts with a byte that holds the length of the frame:
 *
 *	byte0 = 0x80 | (len - 1)
 *
 * and the rest of the frame is [CMD][ITEM][DATA...].  There is no
 * terminator and no checksum.
 */
#define HDX_JCCP_FRAME_HDR	0x80
/*
 * The real camera (EagleEye on the HDX 7000, measured 2026-10-30) puts this
 * byte in front of every answer: A0 83 43 04 00 is the answer to the
 * GetPanPosition 82 03 04, A0 8A 41 50 ... the one to GetPTZPosition.
 */
#define HDX_JCCP_ACK		0xa0
/*
 * The length of an answer is in the low nibble of its first byte: 83 43 04 p
 * (a value), 92 40 00 (the status "done"), 93 40 01 10 (the status
 * "refused"), 8A 41 50 ... (the three positions).
 */
#define HDX_JCCP_LEN_MASK	0x0f

/*
 * The commands of the protocol.  A command is the pair of bytes that goes
 * on the wire right after the length byte, in the order in which it is
 * sent, so 0x0677 is the "82 06 77" frame of GetType.
 *
 * All of them are in the .rodata of the "avc" binary of the firmware
 * (firmware/3.0.2.1-17007/filesystem/polycom/bin/avc), next to the name
 * of the function that sends them; the ones that are built in the code
 * (the movement and the setters) follow the same pattern.
 *
 * There is NO command of "save preset": the firmware stores the position
 * of the camera and puts it back with a GoToPTZPosition, which is what
 * this driver does with the presets.  The "FF 91" and "FF 92" patterns of
 * the .rodata are NOT frames of the protocol but the jump tables that the
 * compiler generates for the switch of the near/far section of the
 * firmware.
 */

/* The position of the camera. */
#define HDX_JCCP_CMD_GET_PTZ_POSITION	0x0150	/* 82 01 50 */
#define HDX_JCCP_CMD_GET_ZOOM_POSITION	0x0302	/* 82 03 02 */
#define HDX_JCCP_CMD_GET_TILT_POSITION	0x0305	/* 82 03 05 */
#define HDX_JCCP_CMD_GET_PAN_POSITION	0x0304	/* 82 03 04 */
#define HDX_JCCP_CMD_GOTO_PTZ_POSITION	0x4150	/* 8a 41 50 ... (11 bytes) */
#define HDX_JCCP_CMD_ZOOM_TO_POSITION	0x4302	/* 83/84 43 02 */
#define HDX_JCCP_CMD_TILT_TO_POSITION	0x4305	/* 83/84 43 05 */
#define HDX_JCCP_CMD_PAN_TO_POSITION	0x4304	/* 83/84 43 04 */

/* The continuous movement. */
#define HDX_JCCP_CMD_PAN_START_RIGHT	0x4500	/* 83 45 00 speed */
#define HDX_JCCP_CMD_PAN_START_LEFT	0x4501	/* 83 45 01 speed */
#define HDX_JCCP_CMD_PAN_STOP		0x4502	/* 82 45 02 */
#define HDX_JCCP_CMD_TILT_START_UP	0x4503	/* 83 45 03 speed */
#define HDX_JCCP_CMD_TILT_START_DOWN	0x4504	/* 83 45 04 speed */
#define HDX_JCCP_CMD_TILT_STOP		0x4505	/* 82 45 05 */
#define HDX_JCCP_CMD_ZOOM_START_TELE	0x450c	/* 83 45 0c speed */
#define HDX_JCCP_CMD_ZOOM_START_WIDE	0x450d	/* 83 45 0d speed */
#define HDX_JCCP_CMD_ZOOM_STOP		0x450e	/* 82 45 0e */

/* The focus. */
#define HDX_JCCP_CMD_GET_FOCUS_POS	0x0303	/* 82 03 03 */
#define HDX_JCCP_CMD_SET_FOCUS_POS	0x4303	/* 83/84 43 03 */
#define HDX_JCCP_CMD_GET_FOCUS_MODE	0x0209	/* 82 02 09 */
#define HDX_JCCP_CMD_SET_FOCUS_MODE	0x4209	/* 83 42 09 mode */

/* The iris and the brightness. */
#define HDX_JCCP_CMD_GET_AUTO_IRIS	0x0133	/* 82 01 33 */
#define HDX_JCCP_CMD_SET_AUTO_IRIS	0x4133	/* 83/84 41 33 */
#define HDX_JCCP_CMD_GET_MASTER_BLACK	0x0132	/* 82 01 32 */
#define HDX_JCCP_CMD_SET_MASTER_BLACK	0x4132	/* 83 41 32 */

/* The colour of the picture. */
#define HDX_JCCP_CMD_GET_COLOR		0x033e	/* 82 03 3e */
#define HDX_JCCP_CMD_SET_COLOR		0x433e	/* 83 43 3e */
#define HDX_JCCP_CMD_GET_ENHANCE	0x033d	/* 82 03 3d */
#define HDX_JCCP_CMD_SET_ENHANCE	0x433d	/* 83 43 3d */
#define HDX_JCCP_CMD_ONE_PUSH_WB	0x4517	/* 82 45 17 */
#define HDX_JCCP_CMD_GET_WB_MODE	0x0212	/* 82 02 12 */
#define HDX_JCCP_CMD_SET_WB_MODE	0x4212	/* 83 42 12 */

/* The gain and the exposure. */
#define HDX_JCCP_CMD_GET_GAIN		0x0131	/* 82 01 31 */
#define HDX_JCCP_CMD_SET_GAIN		0x4131	/* 83 41 31 */
#define HDX_JCCP_CMD_GET_EXPOSURE	0x0211	/* 82 02 11 */
#define HDX_JCCP_CMD_SET_EXPOSURE	0x4211	/* 83 42 11 */
#define HDX_JCCP_CMD_GET_BACKLIGHT	0x0215	/* 82 02 15 */
#define HDX_JCCP_CMD_SET_BACKLIGHT	0x4215	/* 83 42 15 */

/* The video output. */
#define HDX_JCCP_CMD_GET_VIDEO_MODE	0x0113	/* 82 01 13 */
#define HDX_JCCP_CMD_SET_VIDEO_MODE	0x4113	/* 83 41 13 */
#define HDX_JCCP_CMD_GET_VIDEO_PATH	0x0111	/* 82 01 11 */
#define HDX_JCCP_CMD_SET_VIDEO_PATH	0x4111	/* 83 41 11 */
#define HDX_JCCP_CMD_GET_HDMI		0x0112	/* 82 01 12 */
#define HDX_JCCP_CMD_SET_HDMI		0x4112	/* 83 41 12 */
#define HDX_JCCP_CMD_GET_TEST_SIGNAL	0x0110	/* 82 01 10 */
#define HDX_JCCP_CMD_SET_TEST_SIGNAL	0x4110	/* 83 41 10 */

/* The standby and the power. */
#define HDX_JCCP_CMD_GET_STANDBY	0x0100	/* 82 01 00 */
#define HDX_JCCP_CMD_SET_STANDBY	0x4100	/* 83 41 00 */
#define HDX_JCCP_CMD_GET_AUTO_POWER_OFF	0x0101	/* 82 01 01 */
#define HDX_JCCP_CMD_SET_AUTO_POWER_OFF	0x4101	/* 83 41 01 */
#define HDX_JCCP_CMD_GET_START_MODE	0x0102	/* 82 01 02 */
#define HDX_JCCP_CMD_SET_START_MODE	0x4102	/* 83 41 02 */

/* The others. */
#define HDX_JCCP_CMD_GET_PIXEL_COMP	0x0130	/* 82 01 30 */
#define HDX_JCCP_CMD_SET_PIXEL_COMP	0x4130	/* 83 41 30 */
#define HDX_JCCP_CMD_GET_SHUTTER_SPEED	0x0214	/* 82 02 14 */
#define HDX_JCCP_CMD_SET_SHUTTER_SPEED	0x4214	/* 83 42 14 */
#define HDX_JCCP_CMD_GET_TYPE		0x0677	/* 82 06 77 */
#define HDX_JCCP_CMD_GET_CAPABILITIES	0x067f	/* 82 06 7f */
#define HDX_JCCP_CMD_GET_WARNING_INFO	0x0171	/* 82 01 71 */
#define HDX_JCCP_CMD_INTERFACE_CLEAR	0x4532	/* 83 45 32 */

/*
 * The probes of the detection, in the .rodata of the "avc" binary of the
 * firmware, next to the block of the templates of the detection:
 *
 *	82 06 77		the JCCP+ cameras (JVC, MPTZ-9 and the PLCM
 *				ones, which answer the same frame and are
 *				told apart by the content of the answer)
 *	82 06 7f		the RabbitEye cameras
 *	81 09 00 02 ff		the VISCA cameras of Sony: the type
 *	81 09 06 23 ff		the EEPROM
 *	81 01 06 22 13 ff	the identity of the camera
 *	81 01 06 18 00 00	the mode of the video output
 */
#define HDX_JCCP_PROBE_JCCP_LEN		3
#define HDX_JCCP_PROBE_RABBITEYE_LEN	3
#define HDX_JCCP_PROBE_SONY_TYPE_LEN	5
#define HDX_JCCP_PROBE_SONY_EEPROM_LEN	5
#define HDX_JCCP_PROBE_SONY_ID_LEN	6
#define HDX_JCCP_PROBE_SONY_VIDEO_LEN	6

/*
 * The length of the answer of the GetType probe: the firmware accepts
 * these two lengths and nothing else.
 */
#define HDX_JCCP_DESC_LEN		26
#define HDX_JCCP_DESC_LEN_SHORT		22

/*
 * The template of 26 bytes that the firmware uses when the answer of the
 * camera does not have the expected length ("Update with the buffer of 26
 * bytes for MPTZ-9" in the log of the firmware).  It is the header "77 04"
 * of the MPTZ-9, the bitmap of the capabilities in ASCII
 * ("01000101010001000101") and the trailer "00 00 82 01":
 *
 *	77 04 30 31 30 30 30 31 30 31 30 31 30 30 30 31
 *	30 30 30 31 30 31 00 00 82 01
 */


/* The fields of the answer of the GetType probe. */
#define HDX_JCCP_DESC_OFF_TYPE		5	/* the JvcCameraType: 1 to 4 */
#define HDX_JCCP_DESC_OFF_SYS_FW	6	/* four ASCII characters */
#define HDX_JCCP_DESC_OFF_CAM_FW	10	/* four ASCII characters */
#define HDX_JCCP_DESC_OFF_CAPS		14	/* twelve bytes */

/*
 * The name of a model, the JCCPCamStr[] of the firmware: "Unknown",
 * "MPTZ-6", "MPTZ6-SD", "MPTZ-8" and "MPTZ-9".
 */
const char *hdx_jccp_model_name(unsigned int type);

/* The name of a family. */
extern const char *hdx_jccp_family_name(enum hdx_jccp_family family);

/* ------------------------------------------------------------------ */
/* The interface with the user space                                  */
/* ------------------------------------------------------------------ */

/*
 * The controls of the user class for the values of the protocol that V4L2
 * has no control for.  The user class goes from V4L2_CID_USER_BASE to
 * V4L2_CID_USER_MEYE_BASE, and the standard names of the user class
 * (brightness, saturation, hue, exposure, gain, ...) are below 0x40, so
 * the controls of the driver start there.
 */
#define HDX_JCCP_CID_BASE		(V4L2_CID_USER_BASE + 0x40)

#define HDX_JCCP_CID_FOCUS_POS		(HDX_JCCP_CID_BASE + 0)
#define HDX_JCCP_CID_FOCUS_MODE		(HDX_JCCP_CID_BASE + 1)
#define HDX_JCCP_CID_IRIS		(HDX_JCCP_CID_BASE + 2)
#define HDX_JCCP_CID_MASTER_BLACK	(HDX_JCCP_CID_BASE + 3)
#define HDX_JCCP_CID_COLOR		(HDX_JCCP_CID_BASE + 4)
#define HDX_JCCP_CID_ENHANCE		(HDX_JCCP_CID_BASE + 5)
#define HDX_JCCP_CID_WHITE_BALANCE	(HDX_JCCP_CID_BASE + 6)
#define HDX_JCCP_CID_ONE_PUSH_WB	(HDX_JCCP_CID_BASE + 7)
#define HDX_JCCP_CID_GAIN		(HDX_JCCP_CID_BASE + 8)
#define HDX_JCCP_CID_EXPOSURE		(HDX_JCCP_CID_BASE + 9)
#define HDX_JCCP_CID_BACKLIGHT		(HDX_JCCP_CID_BASE + 10)
#define HDX_JCCP_CID_VIDEO_OUTPUT_MODE	(HDX_JCCP_CID_BASE + 11)
#define HDX_JCCP_CID_VIDEO_OUTPUT_PATH	(HDX_JCCP_CID_BASE + 12)
#define HDX_JCCP_CID_HDMI_OUTPUT	(HDX_JCCP_CID_BASE + 13)
#define HDX_JCCP_CID_TEST_SIGNAL	(HDX_JCCP_CID_BASE + 14)
#define HDX_JCCP_CID_STANDBY		(HDX_JCCP_CID_BASE + 15)
#define HDX_JCCP_CID_START_MODE		(HDX_JCCP_CID_BASE + 16)
#define HDX_JCCP_CID_AUTO_POWER_OFF	(HDX_JCCP_CID_BASE + 17)
#define HDX_JCCP_CID_PIXEL_COMP		(HDX_JCCP_CID_BASE + 18)
#define HDX_JCCP_CID_SHUTTER_SPEED	(HDX_JCCP_CID_BASE + 19)
/* The camera class of V4L2 has no control for the speed of the zoom. */
#define HDX_JCCP_CID_ZOOM_SPEED		(HDX_JCCP_CID_BASE + 20)

/*
 * The ioctls (HDX_JCCP_IOCTL_RAW, HDX_JCCP_IOCTL_INFO y
 * HDX_JCCP_IOCTL_PRESET) y las estructuras que viajan en ellos estan en
 * el uapi header (linux/include/uapi/linux/hdx-jccp.h), que es la unica
 * definicion del contrato con el espacio de usuario.  El servidor de
 * ONVIF incluye ese mismo fichero.
 */

#endif /* _HDX_JCCP_H */
