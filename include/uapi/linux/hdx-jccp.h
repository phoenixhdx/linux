/* SPDX-License-Identifier: GPL-2.0 */
/*
 * The ABI of the JCCP+ camera sub-device of the Polycom HDX.
 *
 * This file is the ONLY definition of the contract between the kernel
 * driver (linux/drivers/media/platform/hdx/hdx-jccp.c) and the user
 * space (the ONVIF server of tools/onvif).  The driver includes this
 * header from the tree of the kernel; the user space includes the very
 * same file through tools/include/linux/hdx-jccp.h, which is a symlink
 * to it.  There is no second copy of the numbers, of the structures or
 * of the layout: if it is not here, it is not part of the ABI.
 *
 * The rules of this file are the rules of the uapi of Linux:
 *
 *  - only types of fixed width (__u8, __u32, __s32) and never a
 *    pointer, so that the layout is the same in the 32 bit PowerPC
 *    guest and in a 64 bit host;
 *  - never a bare "int" and never a "long": their size depends on the
 *    architecture;
 *  - the structures only grow: a field is never moved, never removed
 *    and never changes its type.
 *
 * The test that checks that the layout is the same in the two
 * architectures is tools/onvif/test/abi-layout.sh.
 */
#ifndef _UAPI_LINUX_HDX_JCCP_H
#define _UAPI_LINUX_HDX_JCCP_H

#include <linux/ioctl.h>
#include <linux/types.h>

/* The magic of the ioctls of this driver. */
#define HDX_JCCP_IOCTL_MAGIC	'J'

/*
 * The longest frame of the protocol (the GoToPTZPosition is 11 bytes).
 * It is the size of the buffer of the ioctl of the raw frames.
 */
#define HDX_JCCP_FRAME_MAX	64

/* The length of the bitmap of capabilities of the descriptor. */
#define HDX_JCCP_DESC_CAPS_LEN	12

/*
 * The number of presets ("puntos") of a camera: 31, del 0 al 30.
 * CameraGoToPreset() del firmware rechaza cualquier indice mayor.
 */
#define HDX_JCCP_PRESET_MAX	31

/*
 * The families of cameras that the detection tells apart.  The values
 * are part of the ABI: the user space decodes the field "family" de la
 * informacion con esta tabla.
 */
enum hdx_jccp_family {
	HDX_JCCP_FAMILY_NONE = 0,	/* nobody answered */
	HDX_JCCP_FAMILY_JVC,		/* JCCP+: MPTZ-6, MPTZ-8, MPTZ-9 */
	HDX_JCCP_FAMILY_PLCM,		/* PLCM JCCP+: the Polycom Bird Eye */
	HDX_JCCP_FAMILY_RABBITEYE,	/* the RabbitEye cameras */
	HDX_JCCP_FAMILY_SONY,		/* the VISCA cameras of Sony */
};

/*
 * The types of camera, el JvcCameraType del firmware (1 a 4), que es
 * tambien el indice de la tabla de los nombres de los modelos
 * (JCCPCamStr[] del firmware: "Unknown", "MPTZ-6", "MPTZ6-SD",
 * "MPTZ-8", "MPTZ-9").
 */
#define HDX_JCCP_TYPE_UNKNOWN	0
#define HDX_JCCP_TYPE_MPTZ6	1
#define HDX_JCCP_TYPE_MPTZ6_SD	2
#define HDX_JCCP_TYPE_MPTZ8	3
#define HDX_JCCP_TYPE_MPTZ9	4

/*
 * Send a raw frame of the protocol and get the answer of the camera.
 *
 * The frame goes as it is on the wire: the first byte has to be the
 * length byte of the protocol (0x80 | (len - 1)).
 */
struct hdx_jccp_raw {
	/* in: the length of the frame to send, out: the length of the
	 * answer of the camera.
	 */
	__u32 len;
	__u8 data[HDX_JCCP_FRAME_MAX];
};

/* What the detection found. */
struct hdx_jccp_info {
	__u32 family;		/* enum hdx_jccp_family */
	__u32 type;		/* the JvcCameraType: 1 to 4 */
	__u32 present;		/* a camera answered */
	/*
	 * The descriptor is the template of the firmware and not the
	 * answer of a camera.
	 */
	__u32 fallback;
	__u32 detected;		/* the detection has finished */
	char model[24];		/* the name of the model */
	char sys_fw[8];		/* the version of the system firmware */
	char cam_fw[8];		/* the version of the camera firmware */
	__u8 caps[HDX_JCCP_DESC_CAPS_LEN];	/* the capabilities */
	__u32 desc_len;		/* the length of the descriptor */
	__u8 desc[HDX_JCCP_FRAME_MAX];	/* the raw descriptor */
};

/* One preset ("punto") of a camera. */
struct hdx_jccp_preset {
	__u32 index;
	__s32 pan;
	__s32 tilt;
	__s32 zoom;
	__u32 valid;
};

/* The operations of the ioctl of the presets. */
#define HDX_JCCP_PRESET_OP_GET		0	/* read one preset */
#define HDX_JCCP_PRESET_OP_SET		1	/* store the current position */
#define HDX_JCCP_PRESET_OP_DELETE	2	/* forget one preset */
#define HDX_JCCP_PRESET_OP_LIST		3	/* read all of them */
#define HDX_JCCP_PRESET_OP_RECALL	4	/* put the camera there */
#define HDX_JCCP_PRESET_OP_STORE	5	/* store the position in "preset" */

struct hdx_jccp_preset_req {
	__u32 op;		/* HDX_JCCP_PRESET_OP_* */
	__u32 index;		/* the number of the preset (0 to 30) */
	__u32 count;		/* the number of presets of the answer */
	struct hdx_jccp_preset preset;
	struct hdx_jccp_preset presets[HDX_JCCP_PRESET_MAX];
};

#define HDX_JCCP_IOCTL_RAW	_IOWR(HDX_JCCP_IOCTL_MAGIC, 1, \
				      struct hdx_jccp_raw)
#define HDX_JCCP_IOCTL_INFO	_IOWR(HDX_JCCP_IOCTL_MAGIC, 2, \
				      struct hdx_jccp_info)
#define HDX_JCCP_IOCTL_PRESET	_IOWR(HDX_JCCP_IOCTL_MAGIC, 3, \
				      struct hdx_jccp_preset_req)

#endif /* _UAPI_LINUX_HDX_JCCP_H */
