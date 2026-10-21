// SPDX-License-Identifier: GPL-2.0
/*
 * ths7303/53- THS7303/53 Video Amplifier driver
 *
 * Copyright (C) 2009 Texas Instruments Incorporated - http://www.ti.com/
 * Copyright 2013 Cisco Systems, Inc. and/or its affiliates.
 *
 * Author: Chaithrika U S <chaithrika@ti.com>
 *
 * Contributors:
 *     Hans Verkuil <hans.verkuil@cisco.com>
 *     Lad, Prabhakar <prabhakar.lad@ti.com>
 *     Martin Bugge <marbugge@cisco.com>
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License as
 * published by the Free Software Foundation version 2.
 *
 * This program is distributed .as is. WITHOUT ANY WARRANTY of any
 * kind, whether express or implied, including the GNU General Public
 * License for more details.
 */

/*
 * Adaptation for the Polycom HDX (2026):
 *
 *   - the driver took the configuration of the bias of the three channels
 *     from the platform data, which is an obsolete mechanism: now it is
 *     read from the device tree ("ch-1-bias", "ch-2-bias" and "ch-3-bias")
 *     and the platform data is only a fallback;
 *
 *   - the HDX does not use the filter modes of the upstream driver (which
 *     depend on the resolution) but the "DC mode" of the firmware
 *     (VIOP_ths7303SetDcMode), which writes the same value in the three
 *     channel registers of the chip: 0xd3 (LPF and offset of DC), 0xdb
 *     (offset of DC) or 0xd2 (LPF).  The mode is selected with the control
 *     HDX_CID_INPUT, which is the type of the cable of the camera;
 *
 *   - the subdev has a source pad now, so that it can be part of the graph
 *     of the media controller of the cameras of the HDX.
 */

#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/slab.h>

#include <media/i2c/hdx-video.h>
#include <media/i2c/ths7303.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>

#define THS7303_CHANNEL_1	1
#define THS7303_CHANNEL_2	2
#define THS7303_CHANNEL_3	3

/*
 * The values of the "DC mode" of the firmware of the HDX: the same value
 * goes in the three registers of channel of the chip.
 *
 * [fuente: docs/hdx-fisico/catalogo/02-transmisores-salida.md, §1.3]
 */
#define THS7303_DC_LPF_AND_OFFSET	0xd3
#define THS7303_DC_OFFSET		0xdb
#define THS7303_LPF			0xd2

struct ths7303_state {
	struct v4l2_subdev		sd;
	struct ths7303_platform_data *pdata;
	struct v4l2_bt_timings		bt;
	int std_id;
	int stream_on;
	struct media_pad		pad;
	struct v4l2_ctrl_handler	ctrl_handler;
	/*
	 * The type of the cable of the camera, which is what decides the
	 * mode of the amplifier in the HDX.  It is the value of the control
	 * HDX_CID_INPUT.
	 */
	unsigned int input;
	/*
	 * The HDX does not use the filter modes of the upstream driver (the
	 * ones that depend on the resolution) but the "DC mode" of the
	 * firmware, which depends on the cable of the camera.  It is enabled
	 * with the property "ti,ths7303-dc-mode" of the device tree.
	 */
	bool dc_mode;
};

enum ths7303_filter_mode {
	THS7303_FILTER_MODE_480I_576I,
	THS7303_FILTER_MODE_480P_576P,
	THS7303_FILTER_MODE_720P_1080I,
	THS7303_FILTER_MODE_1080P,
	THS7303_FILTER_MODE_DISABLE
};

MODULE_DESCRIPTION("TI THS7303 video amplifier driver");
MODULE_AUTHOR("Chaithrika U S");
MODULE_LICENSE("GPL");

static inline struct ths7303_state *to_state(struct v4l2_subdev *sd)
{
	return container_of(sd, struct ths7303_state, sd);
}

static int ths7303_read(struct v4l2_subdev *sd, u8 reg)
{
	struct i2c_client *client = v4l2_get_subdevdata(sd);

	return i2c_smbus_read_byte_data(client, reg);
}

static int ths7303_write(struct v4l2_subdev *sd, u8 reg, u8 val)
{
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	int ret;
	int i;

	for (i = 0; i < 3; i++) {
		ret = i2c_smbus_write_byte_data(client, reg, val);
		if (ret == 0)
			return 0;
	}
	return ret;
}

/* following function is used to set ths7303 */
static int ths7303_setval(struct v4l2_subdev *sd,
			  enum ths7303_filter_mode mode)
{
	struct i2c_client *client = v4l2_get_subdevdata(sd);
	struct ths7303_state *state = to_state(sd);
	const struct ths7303_platform_data *pdata = state->pdata;
	u8 val, sel = 0;
	int err, disable = 0;

	if (!client)
		return -EINVAL;

	switch (mode) {
	case THS7303_FILTER_MODE_1080P:
		sel = 0x3;	/*1080p and SXGA/UXGA */
		break;
	case THS7303_FILTER_MODE_720P_1080I:
		sel = 0x2;	/*720p, 1080i and SVGA/XGA */
		break;
	case THS7303_FILTER_MODE_480P_576P:
		sel = 0x1;	/* EDTV 480p/576p and VGA */
		break;
	case THS7303_FILTER_MODE_480I_576I:
		sel = 0x0;	/* SDTV, S-Video, 480i/576i */
		break;
	default:
		/* disable all channels */
		disable = 1;
	}

	val = (sel << 6) | (sel << 3);
	if (!disable)
		val |= (pdata->ch_1 & 0x27);
	err = ths7303_write(sd, THS7303_CHANNEL_1, val);
	if (err)
		goto out;

	val = (sel << 6) | (sel << 3);
	if (!disable)
		val |= (pdata->ch_2 & 0x27);
	err = ths7303_write(sd, THS7303_CHANNEL_2, val);
	if (err)
		goto out;

	val = (sel << 6) | (sel << 3);
	if (!disable)
		val |= (pdata->ch_3 & 0x27);
	err = ths7303_write(sd, THS7303_CHANNEL_3, val);
	if (err)
		goto out;

	return 0;
out:
	pr_info("write byte data failed\n");
	return err;
}

/*
 * The "DC mode" of the firmware of the HDX: the same value goes in the
 * three registers of canal of the chip.
 *
 * [fuente: re/out/i2c-vcfg-legacy.c, VIOP_ths7303SetDcMode @ 106b1e10]
 */
static int ths7303_set_dc_mode(struct v4l2_subdev *sd, unsigned int input)
{
	u8 val;
	int i, err;

	switch (input) {
	case HDX_VIDEO_INPUT_COMPONENT:
		val = THS7303_DC_LPF_AND_OFFSET;
		break;
	case HDX_VIDEO_INPUT_SVIDEO:
	case HDX_VIDEO_INPUT_COMPOSITE:
		val = THS7303_DC_OFFSET;
		break;
	case HDX_VIDEO_INPUT_VGA:
		val = THS7303_LPF;
		break;
	default:
		return -EINVAL;
	}

	for (i = THS7303_CHANNEL_1; i <= THS7303_CHANNEL_3; i++) {
		err = ths7303_write(sd, i, val);
		if (err)
			return err;
	}

	return 0;
}

static int ths7303_s_std_output(struct v4l2_subdev *sd, v4l2_std_id norm)
{
	struct ths7303_state *state = to_state(sd);

	if (norm & (V4L2_STD_ALL & ~V4L2_STD_SECAM)) {
		state->std_id = 1;
		state->bt.pixelclock = 0;
		return ths7303_setval(sd, THS7303_FILTER_MODE_480I_576I);
	}

	return ths7303_setval(sd, THS7303_FILTER_MODE_DISABLE);
}

static int ths7303_config(struct v4l2_subdev *sd)
{
	struct ths7303_state *state = to_state(sd);
	int res;

	/*
	 * In the HDX the mode of the amplifier is the one of the cable of
	 * the camera (the "DC mode" of the firmware), not the one of the
	 * resolution.
	 */
	if (state->dc_mode)
		return ths7303_set_dc_mode(sd, state->input);

	if (!state->stream_on) {
		ths7303_write(sd, THS7303_CHANNEL_1,
			      (ths7303_read(sd, THS7303_CHANNEL_1) & 0xf8) |
			      0x00);
		ths7303_write(sd, THS7303_CHANNEL_2,
			      (ths7303_read(sd, THS7303_CHANNEL_2) & 0xf8) |
			      0x00);
		ths7303_write(sd, THS7303_CHANNEL_3,
			      (ths7303_read(sd, THS7303_CHANNEL_3) & 0xf8) |
			      0x00);
		return 0;
	}

	if (state->bt.pixelclock > 120000000)
		res = ths7303_setval(sd, THS7303_FILTER_MODE_1080P);
	else if (state->bt.pixelclock > 70000000)
		res = ths7303_setval(sd, THS7303_FILTER_MODE_720P_1080I);
	else if (state->bt.pixelclock > 20000000)
		res = ths7303_setval(sd, THS7303_FILTER_MODE_480P_576P);
	else if (state->std_id)
		res = ths7303_setval(sd, THS7303_FILTER_MODE_480I_576I);
	else
		/* disable all channels */
		res = ths7303_setval(sd, THS7303_FILTER_MODE_DISABLE);

	return res;

}

static int ths7303_s_stream(struct v4l2_subdev *sd, int enable)
{
	struct ths7303_state *state = to_state(sd);

	state->stream_on = enable;

	return ths7303_config(sd);
}

/* for setting filter for HD output */
static int ths7303_s_dv_timings(struct v4l2_subdev *sd, unsigned int pad,
				struct v4l2_dv_timings *dv_timings)
{
	struct ths7303_state *state = to_state(sd);

	if (!dv_timings || dv_timings->type != V4L2_DV_BT_656_1120)
		return -EINVAL;

	state->bt = dv_timings->bt;
	state->std_id = 0;

	return ths7303_config(sd);
}

/*
 * The control of the type of the cable: in the HDX it decides the mode of
 * the amplifier (the "DC mode" of the firmware).
 */
static int ths7303_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct ths7303_state *state = container_of(ctrl->handler,
						   struct ths7303_state,
						   ctrl_handler);

	switch (ctrl->id) {
	case HDX_CID_INPUT:
		state->input = ctrl->val;
		break;
	default:
		return -EINVAL;
	}

	return ths7303_config(&state->sd);
}

static const struct v4l2_ctrl_ops ths7303_ctrl_ops = {
	.s_ctrl = ths7303_s_ctrl,
};

#ifdef CONFIG_VIDEO_ADV_DEBUG

static int ths7303_g_register(struct v4l2_subdev *sd,
			      struct v4l2_dbg_register *reg)
{
	reg->size = 1;
	reg->val = ths7303_read(sd, reg->reg);
	return 0;
}

static int ths7303_s_register(struct v4l2_subdev *sd,
			      const struct v4l2_dbg_register *reg)
{
	ths7303_write(sd, reg->reg, reg->val);
	return 0;
}
#endif

static const char * const stc_lpf_sel_txt[4] = {
	"500-kHz Filter",
	"2.5-MHz Filter",
	"5-MHz Filter",
	"5-MHz Filter",
};

static const char * const in_mux_sel_txt[2] = {
	"Input A Select",
	"Input B Select",
};

static const char * const lpf_freq_sel_txt[4] = {
	"9-MHz LPF",
	"16-MHz LPF",
	"35-MHz LPF",
	"Bypass LPF",
};

static const char * const in_bias_sel_dis_cont_txt[8] = {
	"Disable Channel",
	"Mute Function - No Output",
	"DC Bias Select",
	"DC Bias + 250 mV Offset Select",
	"AC Bias Select",
	"Sync Tip Clamp with low bias",
	"Sync Tip Clamp with mid bias",
	"Sync Tip Clamp with high bias",
};

static void ths7303_log_channel_status(struct v4l2_subdev *sd, u8 reg)
{
	u8 val = ths7303_read(sd, reg);

	if ((val & 0x7) == 0) {
		v4l2_info(sd, "Channel %d Off\n", reg);
		return;
	}

	v4l2_info(sd, "Channel %d On\n", reg);
	v4l2_info(sd, "  value 0x%x\n", val);
	v4l2_info(sd, "  %s\n", stc_lpf_sel_txt[(val >> 6) & 0x3]);
	v4l2_info(sd, "  %s\n", in_mux_sel_txt[(val >> 5) & 0x1]);
	v4l2_info(sd, "  %s\n", lpf_freq_sel_txt[(val >> 3) & 0x3]);
	v4l2_info(sd, "  %s\n", in_bias_sel_dis_cont_txt[(val >> 0) & 0x7]);
}

static int ths7303_log_status(struct v4l2_subdev *sd)
{
	struct ths7303_state *state = to_state(sd);

	v4l2_info(sd, "stream %s\n", state->stream_on ? "On" : "Off");

	if (state->bt.pixelclock) {
		struct v4l2_bt_timings *bt = &state->bt;
		u32 frame_width, frame_height;

		frame_width = V4L2_DV_BT_FRAME_WIDTH(bt);
		frame_height = V4L2_DV_BT_FRAME_HEIGHT(bt);
		v4l2_info(sd,
			  "timings: %dx%d%s%d (%dx%d). Pix freq. = %d Hz. Polarities = 0x%x\n",
			  bt->width, bt->height, bt->interlaced ? "i" : "p",
			  (frame_height * frame_width) > 0 ?
			  (int)bt->pixelclock /
			  (frame_height * frame_width) : 0,
			  frame_width, frame_height,
			  (int)bt->pixelclock, bt->polarities);
	} else {
		v4l2_info(sd, "no timings set\n");
	}

	ths7303_log_channel_status(sd, THS7303_CHANNEL_1);
	ths7303_log_channel_status(sd, THS7303_CHANNEL_2);
	ths7303_log_channel_status(sd, THS7303_CHANNEL_3);

	return 0;
}

static const struct v4l2_subdev_core_ops ths7303_core_ops = {
	.log_status = ths7303_log_status,
#ifdef CONFIG_VIDEO_ADV_DEBUG
	.g_register = ths7303_g_register,
	.s_register = ths7303_s_register,
#endif
};

static const struct v4l2_subdev_video_ops ths7303_video_ops = {
	.s_stream	= ths7303_s_stream,
	.s_std_output	= ths7303_s_std_output,
};

static const struct v4l2_subdev_pad_ops ths7303_pad_ops = {
	.s_dv_timings = ths7303_s_dv_timings,
};

static const struct v4l2_subdev_ops ths7303_ops = {
	.core	= &ths7303_core_ops,
	.video	= &ths7303_video_ops,
	.pad	= &ths7303_pad_ops,
};


/* The control of the type of la cable de la cámara */
static const char * const ths7303_input_menu[HDX_VIDEO_INPUT_COUNT + 1] = {
	"Component",
	"S-Video",
	"Composite",
	"VGA (RGB)",
	NULL,
};

static struct v4l2_ctrl_config ths7303_input_cfg = {
	.id = HDX_CID_INPUT,
	.name = "Input",
	.type = V4L2_CTRL_TYPE_MENU,
	.min = 0,
	.max = HDX_VIDEO_INPUT_COUNT - 1,
	.def = HDX_VIDEO_INPUT_COMPONENT,
	.qmenu = ths7303_input_menu,
	.ops = &ths7303_ctrl_ops,
};

/*
 * The bias properties are written in the device tree as a cell (<0x00>),
 * so they are read as u32 and range-checked: reading them with
 * of_property_read_u8() would return the high byte of the cell.
 */
static void ths7303_read_bias(struct device *dev, const char *name, u8 *bias)
{
	u32 val;

	if (of_property_read_u32(dev->of_node, name, &val))
		return;

	if (val > 0xff) {
		dev_warn(dev, "%s: 0x%x is out of range, ignored\n", name, val);
		return;
	}

	*bias = val;
}

static int ths7303_probe(struct i2c_client *client)
{
	struct ths7303_platform_data *pdata = client->dev.platform_data;
	struct ths7303_state *state;
	struct v4l2_subdev *sd;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_BYTE_DATA))
		return -ENODEV;

	v4l_info(client, "chip found @ 0x%x (%s)\n",
			client->addr << 1, client->adapter->name);

	state = devm_kzalloc(&client->dev, sizeof(struct ths7303_state),
			     GFP_KERNEL);
	if (!state)
		return -ENOMEM;

	/*
	 * The bias of the three channels comes from the device tree; the
	 * platform data is only a fallback, for the boards that are not
	 * described with a device tree.
	 */
	if (pdata == NULL) {
		pdata = devm_kzalloc(&client->dev, sizeof(*pdata), GFP_KERNEL);
		if (!pdata)
			return -ENOMEM;

		ths7303_read_bias(&client->dev, "ch-1-bias", &pdata->ch_1);
		ths7303_read_bias(&client->dev, "ch-2-bias", &pdata->ch_2);
		ths7303_read_bias(&client->dev, "ch-3-bias", &pdata->ch_3);
	}

	state->pdata = pdata;
	sd = &state->sd;
	v4l2_i2c_subdev_init(sd, client, &ths7303_ops);
	/*
	 * The THS7303 is an analogue amplifier: the closest function of the
	 * media controller is the one of the processor of the image.
	 */
	sd->entity.function = MEDIA_ENT_F_PROC_VIDEO_PIXEL_FORMATTER;
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	snprintf(sd->name, sizeof(sd->name), "ths7303");

	/* The pad of source: the filtered signal that goes to the decoder */
	state->pad.flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&sd->entity, 1, &state->pad);
	if (ret)
		return ret;

	/*
	 * The control of the type of the cable (and with it, the "DC mode"
	 * of the HDX) is only there when the board asks for it.
	 */
	state->dc_mode = of_property_read_bool(client->dev.of_node,
					       "ti,ths7303-dc-mode");
	state->input = HDX_VIDEO_INPUT_COMPONENT;

	v4l2_ctrl_handler_init(&state->ctrl_handler, 2);
	sd->ctrl_handler = &state->ctrl_handler;

	if (state->dc_mode &&
	    !v4l2_ctrl_new_custom(&state->ctrl_handler, &ths7303_input_cfg,
				  NULL)) {
		ret = -ENOMEM;
		goto err_ctrl;
	}

	/* set to default 480I_576I filter mode */
	if (state->dc_mode) {
		if (ths7303_set_dc_mode(sd, state->input) < 0) {
			v4l_err(client, "Setting the DC mode failed!\n");
			ret = -EINVAL;
			goto err_ctrl;
		}
	} else if (ths7303_setval(sd, THS7303_FILTER_MODE_480I_576I) < 0) {
		v4l_err(client, "Setting to 480I_576I filter mode failed!\n");
		ret = -EINVAL;
		goto err_ctrl;
	}

	ret = v4l2_async_register_subdev(sd);
	if (ret)
		goto err_ctrl;

	return 0;

err_ctrl:
	v4l2_ctrl_handler_free(&state->ctrl_handler);

	return ret;
}

static void ths7303_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);

	v4l2_async_unregister_subdev(sd);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
}

static const struct i2c_device_id ths7303_id[] = {
	{ "ths7303" },
	{ "ths7353" },
	{}
};

MODULE_DEVICE_TABLE(i2c, ths7303_id);

static const struct of_device_id ths7303_of_match[] = {
	{ .compatible = "ti,ths7303" },
	{ .compatible = "ti,ths7353" },
	{ }
};

static struct i2c_driver ths7303_driver = {
	.driver = {
		.name	= "ths73x3",
		.of_match_table = of_match_ptr(ths7303_of_match),
	},
	.probe		= ths7303_probe,
	.remove		= ths7303_remove,
	.id_table	= ths7303_id,
};

module_i2c_driver(ths7303_driver);
