/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * The interface between the capture node of the cameras of the Polycom HDX
 * (the "hdx-vcap" driver, in drivers/media/platform/hdx/) and the drivers
 * of the chips of the front end of the cameras:
 *
 *   - the THS7303 (drivers/media/i2c/ths7303.c), the amplifier and the
 *     filter of the analogue signal;
 *   - the ADV7401 (drivers/media/i2c/adv7401.c), the decoder of the
 *     analogue signal;
 *   - the Knute (drivers/media/platform/hdx/hdx-knute.c), the FPGA of the
 *     input, which routes the channel that is selected to the DSP.
 *
 * The three chips are configured with the same two parameters: the type
 * of the cable of the camera and the channel of the crossbar.  They are
 * exposed as private controls of V4L2 (in the block of the user class
 * reserved for the HDX, V4L2_CID_USER_HDX_BASE), so the capture node can
 * push them to the chips when the user selects a camera or a cable.
 *
 * Copyright (C) 2026 Polycom HDX clean-room reimplementation
 */

#ifndef _MEDIA_I2C_HDX_VIDEO_H
#define _MEDIA_I2C_HDX_VIDEO_H

#include <linux/videodev2.h>

/*
 * The controls of the HDX, in the block of the user class reserved for it
 * (16 of them): the ones that the drivers of the front end share, and the
 * ones of the capture node (hdx-vcap).
 */
#define HDX_CID_INPUT		(V4L2_CID_USER_HDX_BASE + 0)
#define HDX_CID_CHANNEL		(V4L2_CID_USER_HDX_BASE + 1)
#define HDX_CID_CAMERA		(V4L2_CID_USER_HDX_BASE + 2)
#define HDX_CID_CABLE		(V4L2_CID_USER_HDX_BASE + 3)

/**
 * enum hdx_video_input - the type of the cable of a camera
 * @HDX_VIDEO_INPUT_COMPONENT: component (Y Pb Pr)
 * @HDX_VIDEO_INPUT_SVIDEO: S-Video
 * @HDX_VIDEO_INPUT_COMPOSITE: composite
 * @HDX_VIDEO_INPUT_VGA: VGA (RGB), the one of the camera 4
 */
enum hdx_video_input {
	HDX_VIDEO_INPUT_COMPONENT = 0,
	HDX_VIDEO_INPUT_SVIDEO,
	HDX_VIDEO_INPUT_COMPOSITE,
	HDX_VIDEO_INPUT_VGA,
	HDX_VIDEO_INPUT_COUNT,
};

/**
 * enum hdx_video_channel - the channels of the crossbar of the input
 * @HDX_VIDEO_CHANNEL_0: the first camera (the HDCI/BNC one)
 * @HDX_VIDEO_CHANNEL_1: the second camera (the HDCI/BNC one)
 * @HDX_VIDEO_CHANNEL_2: the third channel
 * @HDX_VIDEO_CHANNEL_3: the NEPV, the one of the camera 4 (RGB/DVI)
 */
enum hdx_video_channel {
	HDX_VIDEO_CHANNEL_0 = 0,
	HDX_VIDEO_CHANNEL_1,
	HDX_VIDEO_CHANNEL_2,
	HDX_VIDEO_CHANNEL_3,
	HDX_VIDEO_CHANNEL_COUNT,
};

/* hdx-knute, for the drivers of the DSPs that capture (hdx-dm642-cam) */
int hdx_knute_route(unsigned int output, int input);
int hdx_knute_get_route(unsigned int output);
int hdx_knute_get_input_size(unsigned int input, unsigned int *width,
			     unsigned int *height);

#endif /* _MEDIA_I2C_HDX_VIDEO_H */
