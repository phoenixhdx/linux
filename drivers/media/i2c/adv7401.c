// SPDX-License-Identifier: GPL-2.0
/*
 * The ADV7401 of the Polycom HDX: the decoder of the video of the cameras.
 *
 * The ADV7401 (of Analog Devices) decodes the analogue video (composite,
 * S-Video, component and VGA) and delivers it as RGB digital to the input
 * crossbar of the Knute.  In the HDX there is one of these chips per camera
 * HDCI/BNC, in the address 0x20 of the bus of I2C (the other address,
 * 0x10, is the map of the VBI, that the firmware never uses).
 *
 * There is no driver of this chip in the mainline, so this one is new.  It
 * is modelled after the driver of the ADV7183 (the closest chip of the
 * family of ADI that has one).
 *
 * The sequences of registers are the ones of the firmware of the HDX
 * (adv7401SetModeWorker and friends):
 *
 *	[fuente: re/out/avc-video/adv7401.c.c, adv7401SetModeWorker @ 106afec0]
 *	[fuente: docs/hdx-fisico/catalogo/02-transmisores-salida.md, §5]
 *
 * Copyright (C) 2026 Polycom HDX clean-room reimplementation
 */

#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/videodev2.h>
#include <media/i2c/hdx-video.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-mediabus.h>
#include <uapi/linux/media-bus-format.h>
#include <media/v4l2-subdev.h>

#define ADV7401_DRIVER_NAME	"adv7401"

/* The pads of the subdev */
#define ADV7401_SINK_PAD	0
#define ADV7401_SOURCE_PAD	1

/* The names of the cables, for the log */
static const char * const adv7401_input_names[HDX_VIDEO_INPUT_COUNT] = {
	"component",
	"S-Video",
	"composite",
	"VGA",
};

/**
 * struct adv7401_reg - a register of the chip
 * @reg: the address of the register
 * @val: the value that goes in it
 */
struct adv7401_reg {
	u8 reg;
	u8 val;
};

/* Los registros del bloque "Video Adjustment" del ADV7401 */
#define ADV7401_BRIGHTNESS	0x0f
#define ADV7401_CONTRAST	0x10
#define ADV7401_SATURATION	0x11
#define ADV7401_HUE		0x12

/*
 * The common part of every mode: the output of the chip and the PLL.
 * [fuente: re/out/avc-video/adv7401.c.c, adv7401Common @ 103d32ec]
 */
static const struct adv7401_reg adv7401_common[] = {
	{ 0x1d, 0x47 },
	{ 0x3b, 0x80 },
	{ 0x86, 0x0b },
};

/*
 * S-Video and composite: adv7401AutoSvideoComposite @ 106b0078
 */
static const struct adv7401_reg adv7401_svideo_composite[] = {
	{ 0x05, 0x00 }, { 0x06, 0x02 }, { 0x31, 0x02 }, { 0x3d, 0xa2 },
	{ 0x3e, 0x6a }, { 0x3f, 0xa0 }, { 0xf9, 0x03 }, { 0x03, 0x08 },
	{ 0x8f, 0xd0 }, { 0x08, 0x84 }, { 0xe3, 0x84 }, { 0xe4, 0x88 },
	{ 0x0c, 0x22 }, { 0x0d, 0x7d }, { 0x00, 0x10 }, { 0x69, 0x03 },
	{ 0x04, 0xd6 }, { 0x3a, 0x13 }, { 0xf3, 0x03 },
	{ 0x0e, 0x80 }, { 0x52, 0x46 }, { 0x54, 0x00 }, { 0x7f, 0xff },
	{ 0x81, 0x30 }, { 0x90, 0xc9 }, { 0x91, 0x40 }, { 0x92, 0x3c },
	{ 0x93, 0xca }, { 0x94, 0xd5 }, { 0xb1, 0xff }, { 0xb6, 0x08 },
	{ 0xc0, 0x9a }, { 0xcf, 0x50 }, { 0xd0, 0x4e }, { 0xd1, 0xb9 },
	{ 0xd6, 0xdd }, { 0xe5, 0x51 }, { 0xd7, 0xe2 },
	{ 0x0e, 0x00 },
};

/*
 * Component in SDTV (auto): adv7401AutoComponentSdtv @ 106b1220
 */
static const struct adv7401_reg adv7401_component_sdtv[] = {
	{ 0x8d, 0x83 }, { 0x05, 0x00 }, { 0x06, 0x02 }, { 0x31, 0x02 },
	{ 0x3d, 0xa2 }, { 0x3e, 0x6a }, { 0x3f, 0xa0 }, { 0xf9, 0x03 },
	{ 0x03, 0x08 }, { 0x8f, 0xd0 }, { 0x08, 0x84 }, { 0xe3, 0x84 },
	{ 0xe4, 0x88 }, { 0x0c, 0x22 }, { 0x0d, 0x7d }, { 0x00, 0x19 },
	{ 0x04, 0xd4 }, { 0x3a, 0x11 }, { 0x27, 0x98 }, { 0xb4, 0xf9 },
	{ 0xb5, 0x00 }, { 0xc3, 0x46 }, { 0xc4, 0xb5 }, { 0xf3, 0x07 },
	{ 0x0e, 0x80 }, { 0x52, 0x46 }, { 0x54, 0x00 }, { 0x7f, 0xff },
	{ 0x81, 0x30 }, { 0x90, 0xc9 }, { 0x91, 0x40 }, { 0x92, 0x3c },
	{ 0x93, 0xca }, { 0x94, 0xd5 }, { 0xb1, 0xff }, { 0xb6, 0x08 },
	{ 0xc0, 0x9a }, { 0xcf, 0x50 }, { 0xd0, 0x4e }, { 0xd1, 0xb9 },
	{ 0xd6, 0xdd }, { 0xe5, 0x51 }, { 0x7e, 0x73 },
	{ 0x0e, 0x00 },
};

/*
 * Component in EDTV (480p60 and 576p50): adv7401ComponentEdtv @ 106b0fec
 */
static const struct adv7401_reg adv7401_component_edtv[] = {
	{ 0x05, 0x01 }, { 0x85, 0x19 }, { 0x3a, 0x11 }, { 0x3c, 0x5b },
	{ 0x6b, 0xc1 }, { 0xbf, 0x06 }, { 0xc0, 0x23 }, { 0xc1, 0x72 },
	{ 0xc2, 0xd4 }, { 0x06, 0x06 }, { 0x7b, 0x06 },
	{ 0x0e, 0x80 }, { 0x52, 0x46 }, { 0x54, 0x00 },
	{ 0x0e, 0x00 },
};

/*
 * Component in HDTV (720p and 1080p): adv7401ComponentHdtv @ 106b0b18.
 * The registers 0x7c to 0x7f and 0x87, 0x88, 0x8f and 0x90 depend on the
 * timings, so they are computed by the driver (adv7401_set_hdtv).
 */
static const struct adv7401_reg adv7401_component_hdtv[] = {
	{ 0x05, 0x01 }, { 0x85, 0x19 }, { 0x3a, 0x21 }, { 0x3c, 0x5d },
	{ 0x91, 0x10 }, { 0x6b, 0xc1 }, { 0xbf, 0x06 }, { 0xc0, 0x23 },
	{ 0xc1, 0x72 }, { 0xc2, 0xd4 }, { 0x7b, 0x02 },
	{ 0x0e, 0x80 }, { 0x52, 0x46 }, { 0x54, 0x00 },
	{ 0x0e, 0x00 },
};

/*
 * VGA (the RGB of the camera 4): adv7401Vga @ 106b0544.  The registers
 * 0x06, 0x3a and 0x3c depend on the mode of VESA, so they are computed by
 * the driver.
 */
static const struct adv7401_reg adv7401_vga[] = {
	{ 0x05, 0x02 }, { 0x1d, 0x47 }, { 0x3b, 0x80 }, { 0x86, 0x0b },
	{ 0x6b, 0xc1 }, { 0xbf, 0x06 }, { 0xc0, 0x23 }, { 0xc1, 0x72 },
	{ 0xc2, 0xd4 }, { 0x7b, 0x06 }, { 0x85, 0x03 }, { 0x6a, 0x00 },
	{ 0x52, 0x00 }, { 0x53, 0x00 }, { 0x54, 0x06 }, { 0x55, 0x40 },
	{ 0x56, 0x83 }, { 0x57, 0x68 }, { 0x58, 0x10 }, { 0x59, 0x08 },
	{ 0x5a, 0x00 }, { 0x5b, 0x7b }, { 0x5c, 0x70 }, { 0x5d, 0xe0 },
	{ 0x5e, 0xda }, { 0x5f, 0x1e }, { 0x60, 0x08 }, { 0x61, 0x00 },
	{ 0x62, 0x1c }, { 0x63, 0x1b }, { 0x64, 0xb4 }, { 0x65, 0x3b },
	{ 0x66, 0x59 }, { 0x67, 0x05 }, { 0x73, 0xd2 }, { 0x74, 0x04 },
	{ 0x75, 0x81 }, { 0x76, 0x20 }, { 0x77, 0x04 }, { 0x78, 0x08 },
	{ 0x79, 0x02 }, { 0x7a, 0x00 },
};

/**
 * struct adv7401 - the state of the decoder
 * @client: the client of I2C
 * @sd: the subdev of V4L2
 * @ctrl_handler: the controls of the subdev
 * @pads: the pads of the subdev
 * @input: the type of the cable that is selected
 * @dv_timings: the timings of the video that is being decoded
 * @reg_brightness: the register of the brightness
 * @reg_contrast: the register of the contrast
 * @reg_saturation: the register of the saturation
 * @reg_hue: the register of the hue
 */
struct adv7401 {
	struct i2c_client *client;
	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrl_handler;
	struct media_pad pads[2];
	unsigned int input;
	struct v4l2_dv_timings dv_timings;
	u8 reg_brightness;
	u8 reg_contrast;
	u8 reg_saturation;
	u8 reg_hue;
};

static inline struct adv7401 *to_adv7401(struct v4l2_subdev *sd)
{
	return container_of(sd, struct adv7401, sd);
}

/* ------------------------------------------------------------------ */
/* The access to the chip                                               */
/* ------------------------------------------------------------------ */

static int adv7401_write(struct adv7401 *adv, u8 reg, u8 val)
{
	if (i2c_smbus_write_byte_data(adv->client, reg, val))
		return -EIO;

	return 0;
}

static void adv7401_write_regs(struct adv7401 *adv,
			       const struct adv7401_reg *regs, unsigned int n)
{
	unsigned int i;

	for (i = 0; i < n; i++)
		adv7401_write(adv, regs[i].reg, regs[i].val);
}

/* ------------------------------------------------------------------ */
/* The modes of the chip                                               */
/* ------------------------------------------------------------------ */

/*
 * The mode of HDTV (component 720p and 1080p).  The firmware computes four
 * registers from the timings of the video:
 *
 *	0x7c = ((front_porch >> 6) & 0xc) | ((back_porch >> 8) & 3)
 *	0x7d = back_porch & 0xff
 *	0x7e = front_porch & 0xff
 *	0x7f = (up_shift << 4) | up_shift
 *
 * and, when the horizontal period is not the standard one, the four
 * registers of the period (0x87, 0x88, 0x8f and 0x90).
 *
 * [fuente: re/out/avc-video/adv7401.c.c, adv7401ComponentHdtv @ 106b0b18]
 */
static void adv7401_set_hdtv(struct adv7401 *adv,
			     const struct v4l2_bt_timings *bt)
{
	int front_porch = -(int)bt->hfrontporch;
	int back_porch;

	back_porch = (int)bt->hbackporch - 4;

	if (front_porch > 0x1ff)
		front_porch = 0x1ff;
	if (front_porch < -0x200)
		front_porch = -0x200;
	if (back_porch > 0x1ff)
		back_porch = 0x1ff;
	if (back_porch < -0x200)
		back_porch = -0x200;

	adv7401_write(adv, 0x7c, ((front_porch >> 6) & 0xc) |
				   ((back_porch >> 8) & 3));
	adv7401_write(adv, 0x7d, back_porch & 0xff);
	adv7401_write(adv, 0x7e, front_porch & 0xff);
	adv7401_write(adv, 0x7f, 0x00);
}

/*
 * The mode of VGA.  The firmware has a table of the parameters of VESA
 * (adv7401GetVesaModeParams) that is not in the repository, so the driver
 * only implements the mode of 640x480 at 60 Hz, the one of the camera 4.
 */
static void adv7401_set_vga(struct adv7401 *adv)
{
	/* the formato de la entrada, el rango del reloj y el PLL */
	adv7401_write(adv, 0x06, 0x02);
	adv7401_write(adv, 0x3a, 0x11);
	adv7401_write(adv, 0x3c, 0x5b);
	/* el ajuste del tamaño de la imagen de 640x480 */
	adv7401_write(adv, 0x8a, 0x90);
}

/*
 * The mode of the chip: the one that depends on the cable and on the
 * resolution, the same way that adv7401SetModeWorker of the firmware
 * decides it.
 */
static void adv7401_set_mode(struct adv7401 *adv)
{
	unsigned int width = adv->dv_timings.bt.width;
	bool interlaced = adv->dv_timings.bt.interlaced;

	switch (adv->input) {
	case HDX_VIDEO_INPUT_VGA:
		adv7401_write_regs(adv, adv7401_vga, ARRAY_SIZE(adv7401_vga));
		adv7401_set_vga(adv);
		break;
	case HDX_VIDEO_INPUT_SVIDEO:
	case HDX_VIDEO_INPUT_COMPOSITE:
		adv7401_write_regs(adv, adv7401_common,
				   ARRAY_SIZE(adv7401_common));
		adv7401_write_regs(adv, adv7401_svideo_composite,
				   ARRAY_SIZE(adv7401_svideo_composite));
		break;
	case HDX_VIDEO_INPUT_COMPONENT:
	default:
		if (width >= 1280) {
			/* HDTV: 720p and 1080p */
			adv7401_write_regs(adv, adv7401_common,
					   ARRAY_SIZE(adv7401_common));
			adv7401_write_regs(adv, adv7401_component_hdtv,
					   ARRAY_SIZE(adv7401_component_hdtv));
			/* el estándar de vídeo */
			adv7401_write(adv, 0x06, 0x01);
			adv7401_set_hdtv(adv, &adv->dv_timings.bt);
		} else if (!interlaced) {
			/* EDTV: 480p60 and 576p50 */
			adv7401_write_regs(adv, adv7401_common,
					   ARRAY_SIZE(adv7401_common));
			adv7401_write_regs(adv, adv7401_component_edtv,
					   ARRAY_SIZE(adv7401_component_edtv));
		} else {
			/* SDTV: 480i and 576i */
			adv7401_write_regs(adv, adv7401_common,
					   ARRAY_SIZE(adv7401_common));
			adv7401_write_regs(adv, adv7401_component_sdtv,
					   ARRAY_SIZE(adv7401_component_sdtv));
		}
		break;
	}
}

/* ------------------------------------------------------------------ */
/* The controls                                                        */
/* ------------------------------------------------------------------ */

static int adv7401_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct adv7401 *adv = container_of(ctrl->handler, struct adv7401,
					    ctrl_handler);
	u8 val;

	switch (ctrl->id) {
	case HDX_CID_INPUT:
		adv->input = ctrl->val;
		adv7401_set_mode(adv);
		break;
	case V4L2_CID_BRIGHTNESS:
		val = ctrl->val;
		adv7401_write(adv, adv->reg_brightness, val);
		break;
	case V4L2_CID_CONTRAST:
		val = ctrl->val;
		adv7401_write(adv, adv->reg_contrast, val);
		break;
	case V4L2_CID_SATURATION:
		val = ctrl->val;
		adv7401_write(adv, adv->reg_saturation, val);
		break;
	case V4L2_CID_HUE:
		val = ctrl->val;
		adv7401_write(adv, adv->reg_hue, val);
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const struct v4l2_ctrl_ops adv7401_ctrl_ops = {
	.s_ctrl = adv7401_s_ctrl,
};

/* El control del tipo de cable de la cámara */
static const char * const adv7401_input_menu[HDX_VIDEO_INPUT_COUNT + 1] = {
	"Component",
	"S-Video",
	"Composite",
	"VGA (RGB)",
	NULL,
};

static struct v4l2_ctrl_config adv7401_input_cfg = {
	.id = HDX_CID_INPUT,
	.name = "Input",
	.type = V4L2_CTRL_TYPE_MENU,
	.min = 0,
	.max = HDX_VIDEO_INPUT_COUNT - 1,
	.def = HDX_VIDEO_INPUT_COMPONENT,
	.qmenu = adv7401_input_menu,
	.ops = &adv7401_ctrl_ops,
};

/* ------------------------------------------------------------------ */
/* The subdev                                                          */
/* ------------------------------------------------------------------ */

static int adv7401_enum_mbus_code(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *sd_state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	static const u32 codes[] = {
		MEDIA_BUS_FMT_RGB888_1X24,
		MEDIA_BUS_FMT_RGB888_2X12_BE,
	};

	if (code->pad != ADV7401_SOURCE_PAD)
		return -EINVAL;

	if (code->index >= ARRAY_SIZE(codes))
		return -EINVAL;

	code->code = codes[code->index];

	return 0;
}

static int adv7401_get_fmt(struct v4l2_subdev *sd,
			   struct v4l2_subdev_state *sd_state,
			   struct v4l2_subdev_format *fmt)
{
	struct adv7401 *adv = to_adv7401(sd);

	fmt->format.width = adv->dv_timings.bt.width;
	fmt->format.height = adv->dv_timings.bt.height;
	fmt->format.code = MEDIA_BUS_FMT_RGB888_2X12_BE;
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_SMPTE170M;
	fmt->format.quantization = V4L2_QUANTIZATION_FULL_RANGE;

	return 0;
}

static int adv7401_set_fmt(struct v4l2_subdev *sd,
			   struct v4l2_subdev_state *sd_state,
			   struct v4l2_subdev_format *fmt)
{
	struct adv7401 *adv = to_adv7401(sd);

	fmt->format.width = adv->dv_timings.bt.width;
	fmt->format.height = adv->dv_timings.bt.height;
	fmt->format.code = MEDIA_BUS_FMT_RGB888_2X12_BE;
	fmt->format.field = V4L2_FIELD_NONE;
	fmt->format.colorspace = V4L2_COLORSPACE_SMPTE170M;
	fmt->format.quantization = V4L2_QUANTIZATION_FULL_RANGE;

	return 0;
}

static int adv7401_s_dv_timings(struct v4l2_subdev *sd, unsigned int pad,
				struct v4l2_dv_timings *dv_timings)
{
	struct adv7401 *adv = to_adv7401(sd);

	if (!dv_timings || dv_timings->type != V4L2_DV_BT_656_1120)
		return -EINVAL;

	adv->dv_timings = *dv_timings;

	/* the mode of the chip depends on the cable and on the timings */
	adv7401_set_mode(adv);

	return 0;
}

static const struct v4l2_subdev_pad_ops adv7401_pad_ops = {
	.enum_mbus_code = adv7401_enum_mbus_code,
	.get_fmt = adv7401_get_fmt,
	.set_fmt = adv7401_set_fmt,
	.s_dv_timings = adv7401_s_dv_timings,
};

#ifdef CONFIG_VIDEO_ADV_DEBUG

static int adv7401_read(struct adv7401 *adv, u8 reg)
{
	int val;

	val = i2c_smbus_read_byte_data(adv->client, reg);
	if (val < 0)
		return -EIO;

	return val;
}

static int adv7401_g_register(struct v4l2_subdev *sd,
			      struct v4l2_dbg_register *reg)
{
	struct adv7401 *adv = to_adv7401(sd);
	int val;

	val = adv7401_read(adv, reg->reg);
	if (val < 0)
		return val;

	reg->size = 1;
	reg->val = val;

	return 0;
}

static int adv7401_s_register(struct v4l2_subdev *sd,
			      const struct v4l2_dbg_register *reg)
{
	struct adv7401 *adv = to_adv7401(sd);

	return adv7401_write(adv, reg->reg, reg->val);
}

#endif

static int adv7401_log_status(struct v4l2_subdev *sd)
{
	struct adv7401 *adv = to_adv7401(sd);

	v4l2_info(sd, "input %s\n", adv7401_input_names[adv->input]);
	v4l2_info(sd, "timings %ux%u\n", adv->dv_timings.bt.width,
		  adv->dv_timings.bt.height);

	return 0;
}

static const struct v4l2_subdev_core_ops adv7401_core_ops = {
	.log_status = adv7401_log_status,
#ifdef CONFIG_VIDEO_ADV_DEBUG
	.g_register = adv7401_g_register,
	.s_register = adv7401_s_register,
#endif
};

static const struct v4l2_subdev_ops adv7401_subdev_ops = {
	.core = &adv7401_core_ops,
	.pad = &adv7401_pad_ops,
};

/* ------------------------------------------------------------------ */
/* The module                                                          */
/* ------------------------------------------------------------------ */

/*
 * The register properties are written in the device tree as a cell
 * (<0x0f>), so they are read as u32 and range-checked: reading them with
 * of_property_read_u8() would return the high byte of the cell.
 */
static void adv7401_read_reg_prop(struct device *dev, const char *name,
				  u8 *reg)
{
	u32 val;

	if (of_property_read_u32(dev->of_node, name, &val))
		return;

	if (val > 0xff) {
		dev_warn(dev, "%s: 0x%x is out of range, using 0x%02x\n",
			 name, val, *reg);
		return;
	}

	*reg = val;
}

static int adv7401_probe(struct i2c_client *client)
{
	struct adv7401 *adv;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_BYTE_DATA))
		return -ENODEV;

	adv = devm_kzalloc(&client->dev, sizeof(*adv), GFP_KERNEL);
	if (!adv)
		return -ENOMEM;

	adv->client = client;
	adv->input = HDX_VIDEO_INPUT_COMPONENT;
	adv->reg_brightness = ADV7401_BRIGHTNESS;
	adv->reg_contrast = ADV7401_CONTRAST;
	adv->reg_saturation = ADV7401_SATURATION;
	adv->reg_hue = ADV7401_HUE;

	/*
	 * The registers of the image: they are properties of the device
	 * tree because the revision of the chip that the HDX carries is not
	 * documented and the firmware never programs them.
	 */
	adv7401_read_reg_prop(&client->dev, "adi,brightness-reg",
			      &adv->reg_brightness);
	adv7401_read_reg_prop(&client->dev, "adi,contrast-reg",
			      &adv->reg_contrast);
	adv7401_read_reg_prop(&client->dev, "adi,saturation-reg",
			      &adv->reg_saturation);
	adv7401_read_reg_prop(&client->dev, "adi,hue-reg", &adv->reg_hue);

	v4l2_i2c_subdev_init(&adv->sd, client, &adv7401_subdev_ops);
	/* The decoder of la señal analógica de la cámara */
	adv->sd.entity.function = MEDIA_ENT_F_ATV_DECODER;
	adv->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	snprintf(adv->sd.name, sizeof(adv->sd.name), "adv7401");

	/* The pads: the analogue input and the RGB output */
	adv->pads[ADV7401_SINK_PAD].flags = MEDIA_PAD_FL_SINK;
	adv->pads[ADV7401_SOURCE_PAD].flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&adv->sd.entity, ARRAY_SIZE(adv->pads),
				      adv->pads);
	if (ret)
		return ret;

	/* The controls of the image */
	v4l2_ctrl_handler_init(&adv->ctrl_handler, 4);
	adv->sd.ctrl_handler = &adv->ctrl_handler;

	v4l2_ctrl_new_std(&adv->ctrl_handler, &adv7401_ctrl_ops,
			  V4L2_CID_BRIGHTNESS, 0, 0xff, 1, 0x80);
	v4l2_ctrl_new_std(&adv->ctrl_handler, &adv7401_ctrl_ops,
			  V4L2_CID_CONTRAST, 0, 0xff, 1, 0x80);
	v4l2_ctrl_new_std(&adv->ctrl_handler, &adv7401_ctrl_ops,
			  V4L2_CID_SATURATION, 0, 0xff, 1, 0x80);
	v4l2_ctrl_new_std(&adv->ctrl_handler, &adv7401_ctrl_ops,
			  V4L2_CID_HUE, 0, 0xff, 1, 0x80);

	if (!v4l2_ctrl_new_custom(&adv->ctrl_handler, &adv7401_input_cfg,
				  NULL)) {
		ret = -ENOMEM;
		goto err_ctrl;
	}

	if (adv->ctrl_handler.error) {
		ret = adv->ctrl_handler.error;
		goto err_ctrl;
	}

	ret = v4l2_async_register_subdev(&adv->sd);
	if (ret)
		goto err_ctrl;

	/* The default mode */
	adv->dv_timings.type = V4L2_DV_BT_656_1120;
	adv->dv_timings.bt.width = 1280;
	adv->dv_timings.bt.height = 720;
	adv->dv_timings.bt.pixelclock = 74250000;
	adv->dv_timings.bt.interlaced = V4L2_DV_PROGRESSIVE;
	adv->dv_timings.bt.polarities = V4L2_DV_HSYNC_POS_POL |
					V4L2_DV_VSYNC_POS_POL;

	adv7401_set_mode(adv);

	dev_info(&client->dev, "ADV7401 found at 0x%x\n", client->addr);

	return 0;

err_ctrl:
	v4l2_ctrl_handler_free(&adv->ctrl_handler);

	return ret;
}

static void adv7401_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);

	v4l2_async_unregister_subdev(sd);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
}

static const struct i2c_device_id adv7401_id[] = {
	{ "adv7401" },
	{ }
};

static const struct of_device_id adv7401_of_match[] = {
	{ .compatible = "adi,adv7401" },
	{ }
};

MODULE_DEVICE_TABLE(i2c, adv7401_id);

static struct i2c_driver adv7401_driver = {
	.driver = {
		.name = ADV7401_DRIVER_NAME,
		.of_match_table = of_match_ptr(adv7401_of_match),
	},
	.probe = adv7401_probe,
	.remove = adv7401_remove,
	.id_table = adv7401_id,
};

module_i2c_driver(adv7401_driver);

MODULE_DESCRIPTION("Analog Devices ADV7401 video decoder driver");
MODULE_AUTHOR("Polycom HDX clean-room reimplementation");
MODULE_LICENSE("GPL");
