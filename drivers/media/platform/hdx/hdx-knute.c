// SPDX-License-Identifier: GPL-2.0
/*
 * The Knute of the Polycom HDX: the FPGA of the input of the cameras.
 *
 * The Knute is the crossbar of the input of vídeo: it has four channels
 * (the ones of the cameras) and it routes the one that is selected to the
 * DSP (the DaVinci).  It is also the one that generates the timings of the
 * inputs that do not bring them (the ones of the PixelWorks) and the one
 * that counts the lines of every channel, which is the mechanism of
 * detection of the signal of the HDX.
 *
 * The chip is an I2C device (0x5A) with a file of registers of one byte
 * with an autoincrementing pointer.  Every channel has a block of 0x30
 * bytes and the last two of the block are the counter of lines:
 *
 *	canal*0x30 + 0x29	FRAME COUNT LOW
 *	canal*0x30 + 0x2A	FRAME COUNT HIGH + COMMIT (the bit 7)
 *
 * The firmware programs the counter to 200 lines and then reads it to know
 * if there is signal: the counter only advances when the camera is
 * connected and it is sending something.
 *
 * [fuente: docs/hdx-fisico/catalogo/01-fpga-control-y-crossbar.md, §4]
 * [fuente: re/out/avc-video/XBAR_extra.c, KNUTE_ioctl @ 10403ed0]
 *
 * Copyright (C) 2026 Polycom HDX clean-room reimplementation
 */

#include <linux/errno.h>
#include <linux/i2c.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/slab.h>
#include <linux/videodev2.h>
#include <linux/workqueue.h>
#include <media/i2c/hdx-video.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-subdev.h>

#define HDX_KNUTE_DRIVER_NAME	"hdx-knute"

/* The number of channels of the crossbar */
#define HDX_KNUTE_NUM_CHANNELS	4

/* The size of the block of registers of every channel */
#define HDX_KNUTE_CHANNEL_SIZE	0x30

/* The registers of the counter de líneas of a channel */
#define HDX_KNUTE_COUNT_LOW	0x29
#define HDX_KNUTE_COUNT_HIGH	0x2a

/* The value that the firmware programs in the counter */
#define HDX_KNUTE_COUNT_LINES	200

/* The registers of the generador de timings of un canal */
#define HDX_KNUTE_TIMING_CTRL	0x20
#define HDX_KNUTE_TIMING_HSYNC	0x21
#define HDX_KNUTE_TIMING_HDELAY	0x22
#define HDX_KNUTE_TIMING_HACTIVE	0x23
#define HDX_KNUTE_TIMING_HACTIVE_H	0x24
#define HDX_KNUTE_TIMING_VDELAY	0x25
#define HDX_KNUTE_TIMING_VDELAY_H	0x26
#define HDX_KNUTE_TIMING_VACTIVE	0x27
#define HDX_KNUTE_TIMING_VACTIVE_H	0x28

/* The registros de la salida (OUT-SELECT del Knute) */
#define HDX_KNUTE_OUT_SELECT	0x10

/**
 * struct hdx_knute - the state of the crossbar
 * @client: the client of I2C
 * @sd: the subdev of V4L2
 * @ctrl_handler: the controls of the subdev
 * @lock: the lock of the chip
 * @channel: the channel that is routed to the output
 * @count: the last value of the counter of lines
 * @sampled: the counter has been read at least once (the first sample is
 *	the reference, not a change)
 * @signal: there is signal in the selected channel
 * @work: the work that samples the counter
 * @wq: the workqueue of the driver
 * @stop: the driver is going away: the work must not rearm itself
 */
struct hdx_knute {
	struct i2c_client *client;
	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrl_handler;
	struct mutex lock;
	struct media_pad pads[HDX_KNUTE_NUM_CHANNELS + 1];
	unsigned int channel;
	unsigned int count;
	bool sampled;
	bool signal;
	struct delayed_work work;
	struct workqueue_struct *wq;
	bool stop;
};

static inline struct hdx_knute *to_knute(struct v4l2_subdev *sd)
{
	return container_of(sd, struct hdx_knute, sd);
}

/* ------------------------------------------------------------------ */
/* The access to the chip                                               */
/* ------------------------------------------------------------------ */

static int hdx_knute_read(struct hdx_knute *knute, u8 reg)
{
	int val;

	val = i2c_smbus_read_byte_data(knute->client, reg);
	if (val < 0)
		return -EIO;

	return val;
}

static int hdx_knute_write(struct hdx_knute *knute, u8 reg, u8 val)
{
	if (i2c_smbus_write_byte_data(knute->client, reg, val))
		return -EIO;

	return 0;
}

/*
 * The counter of lines of a channel.  It is programmed with the number of
 * lines that the counter has to count and it is read to know if it is
 * advancing (which means that there is signal).
 */
static int hdx_knute_set_count(struct hdx_knute *knute, unsigned int channel,
			       unsigned int lines)
{
	u8 reg = channel * HDX_KNUTE_CHANNEL_SIZE;
	int ret;

	ret = hdx_knute_write(knute, reg + HDX_KNUTE_COUNT_LOW,
			      lines & 0xff);
	if (ret)
		return ret;

	/* the bit 7 is the strobe de commit */
	return hdx_knute_write(knute, reg + HDX_KNUTE_COUNT_HIGH,
			       ((lines >> 8) & 0x3) | 0x80);
}

static int hdx_knute_get_count(struct hdx_knute *knute, unsigned int channel)
{
	u8 reg = channel * HDX_KNUTE_CHANNEL_SIZE;
	int low, high;

	low = hdx_knute_read(knute, reg + HDX_KNUTE_COUNT_LOW);
	if (low < 0)
		return low;

	high = hdx_knute_read(knute, reg + HDX_KNUTE_COUNT_HIGH);
	if (high < 0)
		return high;

	return (high & 0x3) << 8 | low;
}

/*
 * The generador de timings of a channel.  It is only needed by the inputs
 * that do not bring their own timings (the ones of the PixelWorks), but
 * the firmware programs it anyway, so the driver does the same.
 */
static int hdx_knute_set_timings(struct hdx_knute *knute, unsigned int channel,
				 unsigned int width, unsigned int height)
{
	u8 reg = channel * HDX_KNUTE_CHANNEL_SIZE;
	int ret;

	/* the timing: the polaridad del sincronismo */
	ret = hdx_knute_write(knute, reg + HDX_KNUTE_TIMING_CTRL, 0x62);
	if (ret)
		return ret;

	ret = hdx_knute_write(knute, reg + HDX_KNUTE_TIMING_HACTIVE,
			      (width - 2) & 0xff);
	if (ret)
		return ret;

	ret = hdx_knute_write(knute, reg + HDX_KNUTE_TIMING_HACTIVE_H,
			      ((width - 2) >> 8) & 0xff);
	if (ret)
		return ret;

	ret = hdx_knute_write(knute, reg + HDX_KNUTE_TIMING_VACTIVE,
			      (height - 2) & 0xff);
	if (ret)
		return ret;

	ret = hdx_knute_write(knute, reg + HDX_KNUTE_TIMING_VACTIVE_H,
			      ((height - 2) >> 8) & 0xff);
	if (ret)
		return ret;

	/* el commit: el mismo registro de timing, con el bit 7 */
	return hdx_knute_write(knute, reg + HDX_KNUTE_TIMING_CTRL, 0xe2);
}

/* ------------------------------------------------------------------ */
/* The detection of the signal                                         */
/* ------------------------------------------------------------------ */

static void hdx_knute_set_signal(struct hdx_knute *knute, bool signal)
{
	struct v4l2_ctrl *ctrl;

	if (knute->signal == signal)
		return;

	knute->signal = signal;

	ctrl = v4l2_ctrl_find(&knute->ctrl_handler,
			      V4L2_CID_POWER_LINE_FREQUENCY);
	if (!ctrl)
		return;

	/*
	 * The control is only for reading, so the "current" value (the one
	 * that the user reads) is set directly.
	 */
	ctrl->cur.val = signal ? V4L2_CID_POWER_LINE_FREQUENCY_50HZ :
				 V4L2_CID_POWER_LINE_FREQUENCY_DISABLED;
}

/*
 * The work that samples the counter de líneas of the selected channel.  If
 * the counter advances between two samples, there is signal: the camera is
 * connected and it is sending something.
 */
static void hdx_knute_detect_work(struct work_struct *work)
{
	struct hdx_knute *knute = container_of(to_delayed_work(work),
					       struct hdx_knute, work);
	unsigned int count;
	unsigned int previous;
	bool signal;

	mutex_lock(&knute->lock);

	count = hdx_knute_get_count(knute, knute->channel);
	if ((int)count < 0) {
		mutex_unlock(&knute->lock);
		goto reschedule;
	}

	/*
	 * The counter advances one line every 16.6 ms and the work runs
	 * every 250 ms, so between two samples it has to have moved if
	 * there is signal.  The work does NOT sleep: the previous sample
	 * is the reference, and sleeping in a work is not allowed (the
	 * workqueue of the system would lose a worker for that time).
	 */
	previous = knute->count;
	knute->count = count;
	signal = knute->sampled && (previous != count);
	knute->sampled = true;

	hdx_knute_set_signal(knute, signal);

	mutex_unlock(&knute->lock);

reschedule:
	/*
	 * The work rearms itself, so it must not do it when the driver is
	 * going away: the cancel of the remove would not see the timer
	 * that is armed after it, and the work would write on memory that
	 * is already freed.  The flag is set with the same lock that the
	 * rearm takes, so the two can not cross.
	 */
	mutex_lock(&knute->lock);
	if (!knute->stop)
		queue_delayed_work(knute->wq, &knute->work,
				   msecs_to_jiffies(250));
	mutex_unlock(&knute->lock);
}

/* ------------------------------------------------------------------ */
/* The subdev                                                          */
/* ------------------------------------------------------------------ */

/*
 * The control of the channel of the crossbar that is routed to the output.
 * The channel is programmed in the counter de líneas, which is the
 * detector de la señal.
 */
static int hdx_knute_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct hdx_knute *knute = container_of(ctrl->handler, struct hdx_knute,
					       ctrl_handler);
	unsigned int channel;
	int ret;

	switch (ctrl->id) {
	case HDX_CID_CHANNEL:
		channel = ctrl->val;
		break;
	default:
		return -EINVAL;
	}

	if (channel >= HDX_KNUTE_NUM_CHANNELS)
		return -EINVAL;

	mutex_lock(&knute->lock);

	knute->channel = channel;

	ret = hdx_knute_set_count(knute, channel, HDX_KNUTE_COUNT_LINES);

	mutex_unlock(&knute->lock);

	return ret;
}

static const struct v4l2_ctrl_ops hdx_knute_ctrl_ops = {
	.s_ctrl = hdx_knute_s_ctrl,
};

static int hdx_knute_s_dv_timings(struct v4l2_subdev *sd, unsigned int pad,
				  struct v4l2_dv_timings *dv_timings)
{
	struct hdx_knute *knute = to_knute(sd);
	int ret;

	if (!dv_timings || dv_timings->type != V4L2_DV_BT_656_1120)
		return -EINVAL;

	mutex_lock(&knute->lock);

	ret = hdx_knute_set_timings(knute, knute->channel,
				     dv_timings->bt.width,
				     dv_timings->bt.height);

	/* the counter of líneas del canal seleccionado */
	if (!ret)
		ret = hdx_knute_set_count(knute, knute->channel,
					  HDX_KNUTE_COUNT_LINES);

	mutex_unlock(&knute->lock);

	return ret;
}

static const struct v4l2_subdev_pad_ops hdx_knute_pad_ops = {
	.s_dv_timings = hdx_knute_s_dv_timings,
};

#ifdef CONFIG_VIDEO_HDX_DEBUG

static int hdx_knute_g_register(struct v4l2_subdev *sd,
				struct v4l2_dbg_register *reg)
{
	struct hdx_knute *knute = to_knute(sd);
	int val;

	val = hdx_knute_read(knute, reg->reg);
	if (val < 0)
		return val;

	reg->size = 1;
	reg->val = val;

	return 0;
}

static int hdx_knute_s_register(struct v4l2_subdev *sd,
				const struct v4l2_dbg_register *reg)
{
	struct hdx_knute *knute = to_knute(sd);

	return hdx_knute_write(knute, reg->reg, reg->val);
}

#endif

static int hdx_knute_log_status(struct v4l2_subdev *sd)
{
	struct hdx_knute *knute = to_knute(sd);

	v4l2_info(sd, "channel %u\n", knute->channel);
	v4l2_info(sd, "counter of lines %u\n", knute->count);
	v4l2_info(sd, "signal %s\n", knute->signal ? "yes" : "no");

	return 0;
}

static const struct v4l2_subdev_core_ops hdx_knute_core_ops = {
	.log_status = hdx_knute_log_status,
#ifdef CONFIG_VIDEO_HDX_DEBUG
	.g_register = hdx_knute_g_register,
	.s_register = hdx_knute_s_register,
#endif
};

static const struct v4l2_subdev_ops hdx_knute_subdev_ops = {
	.core = &hdx_knute_core_ops,
	.pad = &hdx_knute_pad_ops,
};

/* ------------------------------------------------------------------ */
/* The module                                                          */
/* ------------------------------------------------------------------ */

/* The control of the channel de la entrada */
static const char * const hdx_knute_channel_menu[HDX_KNUTE_NUM_CHANNELS + 1] = {
	"Channel 1 (HDCI/BNC)",
	"Channel 2 (HDCI/BNC)",
	"Channel 3",
	"Channel 4 (RGB/DVI)",
	NULL,
};

static struct v4l2_ctrl_config hdx_knute_channel_cfg = {
	.id = HDX_CID_CHANNEL,
	.name = "Channel",
	.type = V4L2_CTRL_TYPE_MENU,
	.min = 0,
	.max = HDX_KNUTE_NUM_CHANNELS - 1,
	.def = HDX_VIDEO_CHANNEL_0,
	.qmenu = hdx_knute_channel_menu,
	.ops = &hdx_knute_ctrl_ops,
};

static int hdx_knute_probe(struct i2c_client *client)
{
	struct hdx_knute *knute;
	struct v4l2_ctrl *ctrl;
	unsigned int i;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_BYTE_DATA))
		return -ENODEV;

	knute = devm_kzalloc(&client->dev, sizeof(*knute), GFP_KERNEL);
	if (!knute)
		return -ENOMEM;

	knute->client = client;
	mutex_init(&knute->lock);

	v4l2_i2c_subdev_init(&knute->sd, client, &hdx_knute_subdev_ops);
	/* The crossbar of the input is a mux of vídeo */
	knute->sd.entity.function = MEDIA_ENT_F_VID_MUX;
	knute->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	snprintf(knute->sd.name, sizeof(knute->sd.name), "hdx-knute");

	/* The pads: one of sink per channel and one of source */
	for (i = 0; i < HDX_KNUTE_NUM_CHANNELS; i++)
		knute->pads[i].flags = MEDIA_PAD_FL_SINK;
	knute->pads[HDX_KNUTE_NUM_CHANNELS].flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&knute->sd.entity, ARRAY_SIZE(knute->pads),
				      knute->pads);
	if (ret)
		return ret;

	/* The control of the signal */
	v4l2_ctrl_handler_init(&knute->ctrl_handler, 2);
	knute->sd.ctrl_handler = &knute->ctrl_handler;

	ctrl = v4l2_ctrl_new_std_menu(&knute->ctrl_handler, NULL,
				       V4L2_CID_POWER_LINE_FREQUENCY,
				       V4L2_CID_POWER_LINE_FREQUENCY_AUTO, 0,
				       V4L2_CID_POWER_LINE_FREQUENCY_DISABLED);
	if (!ctrl) {
		ret = -ENOMEM;
		goto err_ctrl;
	}

	/* it is the state: the user can read it but not change it */
	ctrl->flags |= V4L2_CTRL_FLAG_READ_ONLY;

	/* The control of the channel of la entrada */
	if (!v4l2_ctrl_new_custom(&knute->ctrl_handler,
				  &hdx_knute_channel_cfg, NULL)) {
		ret = -ENOMEM;
		goto err_ctrl;
	}

	/*
	 * The subdev is registered by the notifier of the capture node, the
	 * one that owns the media controller of the cameras: the framework
	 * of V4L2 adds it to the device of V4L2 (and to the media
	 * controller) of the owner of the notifier.
	 */
	ret = v4l2_async_register_subdev(&knute->sd);
	if (ret)
		goto err_ctrl;

	/* The counter de líneas del primer canal */
	mutex_lock(&knute->lock);
	ret = hdx_knute_set_count(knute, 0, HDX_KNUTE_COUNT_LINES);
	mutex_unlock(&knute->lock);
	if (ret)
		goto err_async;

	/*
	 * The workqueue of the driver: the work of the detector belongs to
	 * the driver and not to the workqueue of the system, so that it
	 * does not compete with the rest of the system for a worker.
	 */
	knute->wq = alloc_workqueue("hdx-knute", WQ_MEM_RECLAIM, 0);
	if (!knute->wq) {
		ret = -ENOMEM;
		goto err_async;
	}

	INIT_DELAYED_WORK(&knute->work, hdx_knute_detect_work);
	queue_delayed_work(knute->wq, &knute->work, msecs_to_jiffies(500));

	dev_info(&client->dev, "Knute found at 0x%x\n", client->addr);

	return 0;

err_async:
	v4l2_async_unregister_subdev(&knute->sd);
err_ctrl:
	v4l2_ctrl_handler_free(&knute->ctrl_handler);

	return ret;
}

static void hdx_knute_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct hdx_knute *knute = to_knute(sd);

	/*
	 * The work rearms itself: the flag has to be set (with the lock of
	 * the chip held) before the cancel, or the timer that the work
	 * arms would survive the cancel and the work would write on memory
	 * that is already freed.
	 */
	mutex_lock(&knute->lock);
	knute->stop = true;
	mutex_unlock(&knute->lock);

	cancel_delayed_work_sync(&knute->work);
	destroy_workqueue(knute->wq);

	v4l2_async_unregister_subdev(sd);
	v4l2_ctrl_handler_free(&knute->ctrl_handler);
}

static const struct i2c_device_id hdx_knute_id[] = {
	{ "hdx-knute" },
	{ }
};

MODULE_DEVICE_TABLE(i2c, hdx_knute_id);

static struct i2c_driver hdx_knute_driver = {
	.driver = {
		.name = HDX_KNUTE_DRIVER_NAME,
	},
	.probe = hdx_knute_probe,
	.remove = hdx_knute_remove,
	.id_table = hdx_knute_id,
};

module_i2c_driver(hdx_knute_driver);

MODULE_DESCRIPTION("Input crossbar of the cameras of the Polycom HDX");
MODULE_AUTHOR("Polycom HDX clean-room reimplementation");
MODULE_LICENSE("GPL");
