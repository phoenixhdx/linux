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
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/sysfs.h>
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
 * @nepv_de: the bits 6:5 of the NEPV output, -1 = auto (see nepv_de)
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
	int nepv_de;
};

/* the Knute of the board (there is one), for the other drivers */
static struct hdx_knute *hdx_knute_the;
static DEFINE_MUTEX(hdx_knute_the_lock);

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
 * The timing generator of an input.  The PixelWorks digitizers send their
 * pixels with a data enable only, so the Knute regenerates the
 * synchronism of the input from the delays and the sizes of the mode.  The
 * sequence, the constants (0x30..0x41) and the polarity bits are the ones of
 * the factory firmware (cfgPixelWorksInput of avc, called from
 * ikeVideoCrossBarSetInputRoute): the generator is disabled (bit 7 of the
 * control register), programmed with every value minus 2, and enabled
 * again.
 *
 * [fuente: re/out/avc-video/XBAR_extra.c, cfgPixelWorksInput @ 10403a00]
 */
struct hdx_knute_timing {
	unsigned int hdelay;	/* sync + back porch, in pixels */
	unsigned int hactive;	/* pixels (must be set, see below) */
	unsigned int vdelay;	/* sync + back porch, in lines (both fields) */
	unsigned int vactive;	/* lines (both fields) */
	bool hsync_pos;
	bool vsync_pos;
};

/*
 * The PixelWorks output (1280x720) as the Knute has to window it.  Measured
 * on the HDX on 2026-11-03 with the camera captured by the DM6467 #0:
 *
 *  - the active width must be programmed (1280).  Reading the decompiled
 *    cfgPixelWorksInput as "the firmware leaves it 0" (0 - 2 = 0xffe) was
 *    wrong: with 0xffe the Knute never sends a frame to the HDAM, the VPIF
 *    capture stays without interrupts and its buffers unwritten (that was
 *    the "no clock from any PixelWorks" of 2026-10-30..11-03).  The FPGA's
 *    own reset values are 1280/720 too.
 *  - hdelay = 220, not 80 + 220 = 300 from jkpAllVidModeDesc: with 300 the
 *    picture starts 80 pixels late (black band on the right).
 *
 * The same at 30 Hz (what the factory gives the PixelWorks for the encoder,
 * 3300x750) and at 60 Hz (1650x750): only the front porch differs.
 */
static const struct hdx_knute_timing hdx_knute_pxw_720p = {
	.hdelay = 220,
	.hactive = 1280,
	.vdelay = 25,
	.vactive = 720,
};

/*
 * 1920x1080 from the PixelWorks (2200x1125 in total at 30 Hz): the values of
 * jkpAllVidModeDesc (back porch 148; vertical 5 + 36), measured with the
 * DM6467 on 2026-11-05 (catálogo 21 §8.26).
 */
static const struct hdx_knute_timing hdx_knute_pxw_1080p = {
	.hdelay = 148,
	.hactive = 1920,
	.vdelay = 41,
	.vactive = 1080,
};

static const u8 hdx_knute_timing_consts[] = {
	0x37, 0x08, 0x0d, 0x0e, 0x42, 0xfb, 0x21, 0x10, 0x3b,
	0xf4, 0xb1, 0xf6, 0x21, 0x03, 0xb8, 0xfd, 0x0d, 0x0e,
};

#define HDX_KNUTE_TIMING_CONSTS	0x30

static int hdx_knute_write16m2(struct hdx_knute *knute, u8 reg, unsigned int val)
{
	int ret;

	ret = hdx_knute_write(knute, reg, (val - 2) & 0xff);
	if (ret)
		return ret;

	return hdx_knute_write(knute, reg + 1, ((val - 2) >> 8) & 0xff);
}

static int hdx_knute_set_timings(struct hdx_knute *knute, unsigned int channel,
				 const struct hdx_knute_timing *t)
{
	u8 reg = channel * HDX_KNUTE_CHANNEL_SIZE;
	u8 ctrl;
	unsigned int i;
	int ret;

	/* bit 0: negative horizontal sync, bit 1 (0x62 vs 0x60): vertical */
	ctrl = (t->vsync_pos ? 0x60 : 0x62) | (t->hsync_pos ? 0 : 1);

	ret = hdx_knute_write(knute, reg + HDX_KNUTE_TIMING_CTRL, ctrl);
	if (!ret)
		ret = hdx_knute_write16m2(knute, reg + HDX_KNUTE_TIMING_HACTIVE,
					  t->hactive);
	if (!ret)
		ret = hdx_knute_write16m2(knute, reg + HDX_KNUTE_TIMING_VACTIVE,
					  t->vactive);
	if (!ret)
		ret = hdx_knute_write16m2(knute, reg + HDX_KNUTE_TIMING_HSYNC,
					  t->hdelay);
	if (!ret)
		ret = hdx_knute_write16m2(knute, reg + HDX_KNUTE_TIMING_VDELAY,
					  t->vdelay);
	for (i = 0; !ret && i < ARRAY_SIZE(hdx_knute_timing_consts); i++)
		ret = hdx_knute_write(knute, reg + HDX_KNUTE_TIMING_CONSTS + i,
				      hdx_knute_timing_consts[i]);
	if (ret)
		return ret;

	/* the generator back on */
	return hdx_knute_write(knute, reg + HDX_KNUTE_TIMING_CTRL, ctrl | 0x80);
}

/*
 * The routing: every output of the Knute (OUT_SELECT, 0x10 + output) picks
 * one input in its bits 1:0 and is enabled with the bit 7; the output to
 * the NEPV path also takes the bit 6.  Several outputs can take the same
 * input (the factory sends camera 1 to the DM642 #0 and to the DM6467 at
 * the same time).
 *
 * [fuente: re/out/avc-video/XBAR_extra.c, getOutSelCommonBits, doSetOutput]
 */
#define HDX_KNUTE_NUM_OUTPUTS	6
#define HDX_KNUTE_OUT_NEPV	5

/* The inputs that the timing generator serves: the three PixelWorks */
#define HDX_KNUTE_NUM_PXW	3

/* The bits 6:5 of OUT_SELECT (the "data enable" of the output) */
#define HDX_KNUTE_OUT_DE_MASK	0x60
#define HDX_KNUTE_OUT_DE_NEPV	0x40

/*
 * The bits 6:5 of the NEPV output.  The factory always puts 0x40 there
 * (getOutSelCommonBits), but it only ever sends PXW0 to it.  Measured on
 * 2026-11-26 (doc 54 §14c): with 0x40, "nepv <- pxw2" only gives frames to the
 * DM6467 #1 when input0 (the camera) has the same timing as input2; with the
 * camera at 720p and the DVI at 1080p the #1 gets nothing, and "nepv <- pxw0"
 * always works.  So with 0x40 the NEPV output takes its data enable from the
 * generator of input 0, not from the one of the input it carries [INFERIDO].
 *
 * -1 (auto): 0x40 when the routed input has the timing of input0 (what is
 * known to work), else 0x00, the data enable of the input itself, as the other
 * five outputs do [HIPÓTESIS, to measure: doc 54 §14c].  0x00, 0x20, 0x40 or
 * 0x60: those bits always (nepv_de in sysfs, to measure the others).
 */
static int nepv_de = -1;
module_param(nepv_de, int, 0444);
MODULE_PARM_DESC(nepv_de, "bits 6:5 of the NEPV output: -1 auto (default), 0x00, 0x20, 0x40 or 0x60");

static int hdx_knute_read16p2(struct hdx_knute *knute, u8 reg);

/* the timing of an input as the registers have it (false if they can not be read) */
static bool hdx_knute_read_timing(struct hdx_knute *knute, unsigned int input,
				  int t[4])
{
	u8 reg = input * HDX_KNUTE_CHANNEL_SIZE;

	t[0] = hdx_knute_read16p2(knute, reg + HDX_KNUTE_TIMING_HSYNC);
	t[1] = hdx_knute_read16p2(knute, reg + HDX_KNUTE_TIMING_HACTIVE);
	t[2] = hdx_knute_read16p2(knute, reg + HDX_KNUTE_TIMING_VDELAY);
	t[3] = hdx_knute_read16p2(knute, reg + HDX_KNUTE_TIMING_VACTIVE);

	return t[0] >= 0 && t[1] >= 0 && t[2] >= 0 && t[3] >= 0;
}

/* the bits 6:5 of the NEPV output for this input (see nepv_de) */
static u8 hdx_knute_nepv_de(struct hdx_knute *knute, unsigned int input)
{
	int a[4], b[4];

	if (knute->nepv_de >= 0)
		return knute->nepv_de & HDX_KNUTE_OUT_DE_MASK;
	if (input == 0 || input >= HDX_KNUTE_NUM_PXW)
		return HDX_KNUTE_OUT_DE_NEPV;
	if (!hdx_knute_read_timing(knute, 0, a) ||
	    !hdx_knute_read_timing(knute, input, b))
		return HDX_KNUTE_OUT_DE_NEPV;

	return memcmp(a, b, sizeof(a)) ? 0 : HDX_KNUTE_OUT_DE_NEPV;
}

static u8 hdx_knute_out_val(struct hdx_knute *knute, unsigned int output,
			    unsigned int input)
{
	u8 val = 0x80 | (input & 0x3);

	if (output == HDX_KNUTE_OUT_NEPV)
		val |= hdx_knute_nepv_de(knute, input);

	return val;
}

static int hdx_knute_set_route(struct hdx_knute *knute, unsigned int output,
			       unsigned int input)
{
	return hdx_knute_write(knute, HDX_KNUTE_OUT_SELECT + output,
			       hdx_knute_out_val(knute, output, input));
}

/*
 * A timing (inputN, s_dv_timings) or the policy changed: every output that is
 * on gets again what its input asks (today only the NEPV one depends on it).
 * With the lock of the chip held.
 */
static int hdx_knute_refresh_outputs(struct hdx_knute *knute)
{
	unsigned int o;
	int v, ret = 0;
	u8 val;

	for (o = 0; o < HDX_KNUTE_NUM_OUTPUTS; o++) {
		v = hdx_knute_read(knute, HDX_KNUTE_OUT_SELECT + o);
		if (v < 0) {
			ret = v;
			continue;
		}
		if (!(v & 0x80))
			continue;
		val = hdx_knute_out_val(knute, o, v & 3);
		if (val == v)
			continue;
		ret = hdx_knute_write(knute, HDX_KNUTE_OUT_SELECT + o, val);
		if (!ret)
			dev_info(&knute->client->dev, "output %u: 0x%02x -> 0x%02x\n",
				 o, v, val);
	}

	return ret;
}

/*
 * The THS7303 in front of a PixelWorks input, the way vin-ths7303 of the
 * factory leaves it for a component camera ("--cable component --in2out"):
 * the 1080p/SXGA filter in the three channels (0xd8), the bias of Y, Pb
 * and Pr (4, 4, 5) and the mux input of the camera in the bit 5.
 *
 * [fuente: re/out/vin-ths7303.c, FUN_10001aa4 and FUN_10001fa0; the table
 *  of ike/churchill: camera 1 -> PixelWorks 0 is bus 0, 0x2c, input 0]
 */
static int hdx_knute_set_amplifier(struct i2c_client *amp, unsigned int mux)
{
	static const u8 bias[3] = { 4, 4, 5 };
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(bias); i++) {
		ret = i2c_smbus_write_byte_data(amp, 1 + i,
						0xd8 | (mux & 1) << 5 | bias[i]);
		if (ret)
			return ret;
	}

	return 0;
}

/*
 * The fixed part of the video input of a board, from the device tree: the
 * inputs that are wired (a child node per input, with the THS7303 that
 * feeds its digitizer) and the routes of the crossbar ("polycom,routes",
 * pairs of <output input>).  The firmware of the factory programs this
 * when it selects the camera; a board without camera selection gets it at
 * probe.
 */
static int hdx_knute_of_setup(struct hdx_knute *knute)
{
	struct device *dev = &knute->client->dev;
	struct device_node *np = dev->of_node, *child;
	u32 route[2 * HDX_KNUTE_NUM_OUTPUTS];
	int count, i, ret;

	if (!np)
		return 0;

	for_each_available_child_of_node(np, child) {
		struct device_node *anp;
		u32 input, mux = 0;

		if (of_property_read_u32(child, "reg", &input) ||
		    input >= HDX_KNUTE_NUM_PXW) {
			dev_warn(dev, "%pOF: not an input of a PixelWorks\n", child);
			continue;
		}

		anp = of_parse_phandle(child, "polycom,amplifier", 0);
		if (anp) {
			struct i2c_client *amp = of_find_i2c_device_by_node(anp);

			of_node_put(anp);
			if (!amp) {
				of_node_put(child);
				return -EPROBE_DEFER;
			}
			of_property_read_u32(child, "polycom,amplifier-input", &mux);
			ret = hdx_knute_set_amplifier(amp, mux);
			put_device(&amp->dev);
			if (ret) {
				dev_err(dev, "input %u: the amplifier does not answer\n", input);
				of_node_put(child);
				return ret;
			}
		}

		ret = hdx_knute_set_timings(knute, input, &hdx_knute_pxw_720p);
		if (!ret)
			ret = hdx_knute_set_count(knute, input, HDX_KNUTE_COUNT_LINES);
		if (ret) {
			of_node_put(child);
			return ret;
		}
	}

	count = of_property_count_u32_elems(np, "polycom,routes");
	if (count <= 0)
		return 0;
	if (count % 2 || count > ARRAY_SIZE(route))
		return -EINVAL;
	ret = of_property_read_u32_array(np, "polycom,routes", route, count);
	if (ret)
		return ret;

	for (i = 0; i < count; i += 2) {
		if (route[i] >= HDX_KNUTE_NUM_OUTPUTS ||
		    route[i + 1] >= HDX_KNUTE_NUM_CHANNELS)
			return -EINVAL;
		ret = hdx_knute_set_route(knute, route[i], route[i + 1]);
		if (ret)
			return ret;
		dev_info(dev, "output %u <- input %u\n", route[i], route[i + 1]);
	}

	return 0;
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
/* The control surface in sysfs                                        */
/* ------------------------------------------------------------------ */

/*
 * The crossbar by sysfs, for the services and the API (one file per
 * concept, text in and out):
 *
 *   routes	"dsp0 <- pxw0" per output (6 lines); write "<output> <input|off>",
 *		output = dsp0..dsp3 | hdam | nepv | 0..5, input = pxw0..pxw2 |
 *		nepv | 0..3
 *   input0..2	the timing generator of a PixelWorks input:
 *		"hdelay hactive vdelay vactive ctrl"; write "720p", "1080p" or
 *		"hdelay hactive vdelay vactive" (the outputs that depend on it
 *		are programmed again)
 *   nepv_de	"auto 0x40" / "fixed 0x00": the bits 6:5 of the NEPV output
 *		and who picks them; write "auto" or 0x00/0x20/0x40/0x60
 *
 * There is no "signal" file: no register of the Knute changes with the video
 * (two i2cdump of 0x00..0xbf 300 ms apart with the camera running are equal,
 * 2026-11-06).  0x29/0x2a is the line at which the Knute signals each frame
 * (200): the factory only WRITES it (KNUTE_ioctl cmd 3, "frameCountLine",
 * -1 = off), it is the line of a per-frame pulse, most likely the hardware
 * frame counter of the DaVinci (SetHwFrameCounterPresent), not a counter the
 * host reads.  No hdx-fpga interrupt moves with the video either.  The
 * detection by sampling it (the work below) never saw a change: the signal
 * of an input is known from its PixelWorks (hdx-pixelworks status).
 */
static const char * const hdx_knute_out_names[HDX_KNUTE_NUM_OUTPUTS] = {
	"dsp0", "dsp1", "dsp2", "dsp3", "hdam", "nepv",
};

static const char * const hdx_knute_in_names[HDX_KNUTE_NUM_CHANNELS] = {
	"pxw0", "pxw1", "pxw2", "nepv",
};

static int hdx_knute_parse(const char *tok, const char * const *names,
			   unsigned int n)
{
	unsigned int i;

	for (i = 0; i < n; i++)
		if (sysfs_streq(tok, names[i]))
			return i;
	if (!kstrtouint(tok, 0, &i) && i < n)
		return i;

	return -EINVAL;
}

static ssize_t routes_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct hdx_knute *knute = to_knute(i2c_get_clientdata(to_i2c_client(dev)));
	unsigned int o;
	int len = 0, v;

	mutex_lock(&knute->lock);
	for (o = 0; o < HDX_KNUTE_NUM_OUTPUTS; o++) {
		v = hdx_knute_read(knute, HDX_KNUTE_OUT_SELECT + o);
		if (v < 0)
			len += sysfs_emit_at(buf, len, "%s <- ?\n", hdx_knute_out_names[o]);
		else if (!(v & 0x80))
			len += sysfs_emit_at(buf, len, "%s <- off\n", hdx_knute_out_names[o]);
		else
			len += sysfs_emit_at(buf, len, "%s <- %s\n", hdx_knute_out_names[o],
					     hdx_knute_in_names[v & 3]);
	}
	mutex_unlock(&knute->lock);

	return len;
}

static ssize_t routes_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct hdx_knute *knute = to_knute(i2c_get_clientdata(to_i2c_client(dev)));
	char out[16], in[16];
	int o, i, ret;

	if (sscanf(buf, "%15s %15s", out, in) != 2)
		return -EINVAL;
	o = hdx_knute_parse(out, hdx_knute_out_names, HDX_KNUTE_NUM_OUTPUTS);
	if (o < 0)
		return o;

	mutex_lock(&knute->lock);
	if (sysfs_streq(in, "off")) {
		ret = hdx_knute_write(knute, HDX_KNUTE_OUT_SELECT + o, 0);
	} else {
		i = hdx_knute_parse(in, hdx_knute_in_names, HDX_KNUTE_NUM_CHANNELS);
		ret = i < 0 ? i : hdx_knute_set_route(knute, o, i);
	}
	mutex_unlock(&knute->lock);
	if (!ret)
		dev_info(dev, "output %s <- %s\n", hdx_knute_out_names[o], in);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(routes);

static ssize_t nepv_de_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	struct hdx_knute *knute = to_knute(i2c_get_clientdata(to_i2c_client(dev)));
	int v, mode;

	mutex_lock(&knute->lock);
	mode = knute->nepv_de;
	v = hdx_knute_read(knute, HDX_KNUTE_OUT_SELECT + HDX_KNUTE_OUT_NEPV);
	mutex_unlock(&knute->lock);
	if (v < 0)
		return v;

	return sysfs_emit(buf, "%s 0x%02x\n", mode < 0 ? "auto" : "fixed",
			  v & HDX_KNUTE_OUT_DE_MASK);
}

static ssize_t nepv_de_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct hdx_knute *knute = to_knute(i2c_get_clientdata(to_i2c_client(dev)));
	unsigned int v;
	int mode, ret;

	if (sysfs_streq(buf, "auto"))
		mode = -1;
	else if (!kstrtouint(buf, 0, &v) && !(v & ~HDX_KNUTE_OUT_DE_MASK))
		mode = v;
	else
		return -EINVAL;

	mutex_lock(&knute->lock);
	knute->nepv_de = mode;
	ret = hdx_knute_refresh_outputs(knute);
	mutex_unlock(&knute->lock);

	return ret ? ret : count;
}
static DEVICE_ATTR_RW(nepv_de);

/**
 * hdx_knute_route - route an input to an output of the Knute
 * @output: 0..3 the DM642 #0..#3, 4 the HDAM, 5 the NEPV
 * @input: 0..3 (PixelWorks 0..2, NEPV), or a negative number to disable
 *
 * For the drivers of the DSPs that capture (hdx-dm642-cam): -ENODEV if the
 * Knute is not there (yet).
 */
int hdx_knute_route(unsigned int output, int input)
{
	struct hdx_knute *knute;
	int ret = -ENODEV;

	if (output >= HDX_KNUTE_NUM_OUTPUTS || input >= HDX_KNUTE_NUM_CHANNELS)
		return -EINVAL;
	mutex_lock(&hdx_knute_the_lock);
	knute = hdx_knute_the;
	if (knute) {
		mutex_lock(&knute->lock);
		ret = input < 0 ? hdx_knute_write(knute, HDX_KNUTE_OUT_SELECT + output, 0) :
				  hdx_knute_set_route(knute, output, input);
		mutex_unlock(&knute->lock);
	}
	mutex_unlock(&hdx_knute_the_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(hdx_knute_route);

/**
 * hdx_knute_get_route - the input of an output (negative: off or error)
 * @output: as in hdx_knute_route()
 */
int hdx_knute_get_route(unsigned int output)
{
	struct hdx_knute *knute;
	int v = -ENODEV;

	if (output >= HDX_KNUTE_NUM_OUTPUTS)
		return -EINVAL;
	mutex_lock(&hdx_knute_the_lock);
	knute = hdx_knute_the;
	if (knute) {
		mutex_lock(&knute->lock);
		v = hdx_knute_read(knute, HDX_KNUTE_OUT_SELECT + output);
		mutex_unlock(&knute->lock);
		if (v >= 0)
			v = (v & 0x80) ? (v & 3) : -ENOLINK;
	}
	mutex_unlock(&hdx_knute_the_lock);
	return v;
}
EXPORT_SYMBOL_GPL(hdx_knute_get_route);

/**
 * hdx_knute_get_input_size - the active size of an input (its timing generator)
 * @input: 0..2 (PixelWorks 0..2)
 * @width: the active width
 * @height: the active height
 */
int hdx_knute_get_input_size(unsigned int input, unsigned int *width,
			     unsigned int *height)
{
	struct hdx_knute *knute;
	int w = -ENODEV, h = -ENODEV;

	if (input >= HDX_KNUTE_NUM_PXW)
		return -EINVAL;
	mutex_lock(&hdx_knute_the_lock);
	knute = hdx_knute_the;
	if (knute) {
		u8 reg = input * HDX_KNUTE_CHANNEL_SIZE;

		mutex_lock(&knute->lock);
		w = hdx_knute_read16p2(knute, reg + HDX_KNUTE_TIMING_HACTIVE);
		h = hdx_knute_read16p2(knute, reg + HDX_KNUTE_TIMING_VACTIVE);
		mutex_unlock(&knute->lock);
	}
	mutex_unlock(&hdx_knute_the_lock);
	if (w < 0 || h < 0)
		return w < 0 ? w : h;
	*width = w;
	*height = h;
	return 0;
}
EXPORT_SYMBOL_GPL(hdx_knute_get_input_size);

static int hdx_knute_read16p2(struct hdx_knute *knute, u8 reg)
{
	int lo = hdx_knute_read(knute, reg), hi = hdx_knute_read(knute, reg + 1);

	if (lo < 0 || hi < 0)
		return -EIO;

	return ((hi << 8 | lo) + 2) & 0xffff;
}

static ssize_t hdx_knute_input_show(struct device *dev, char *buf, unsigned int ch)
{
	struct hdx_knute *knute = to_knute(i2c_get_clientdata(to_i2c_client(dev)));
	u8 reg = ch * HDX_KNUTE_CHANNEL_SIZE;
	int hd, ha, vd, va, ctrl;

	mutex_lock(&knute->lock);
	hd = hdx_knute_read16p2(knute, reg + HDX_KNUTE_TIMING_HSYNC);
	ha = hdx_knute_read16p2(knute, reg + HDX_KNUTE_TIMING_HACTIVE);
	vd = hdx_knute_read16p2(knute, reg + HDX_KNUTE_TIMING_VDELAY);
	va = hdx_knute_read16p2(knute, reg + HDX_KNUTE_TIMING_VACTIVE);
	ctrl = hdx_knute_read(knute, reg + HDX_KNUTE_TIMING_CTRL);
	mutex_unlock(&knute->lock);
	if (hd < 0 || ha < 0 || vd < 0 || va < 0 || ctrl < 0)
		return -EIO;

	return sysfs_emit(buf, "%d %d %d %d 0x%02x\n", hd, ha, vd, va, ctrl);
}

static ssize_t hdx_knute_input_store(struct device *dev, const char *buf,
				     size_t count, unsigned int ch)
{
	struct hdx_knute *knute = to_knute(i2c_get_clientdata(to_i2c_client(dev)));
	struct hdx_knute_timing t = { };
	int ret;

	if (sysfs_streq(buf, "720p"))
		t = hdx_knute_pxw_720p;
	else if (sysfs_streq(buf, "1080p"))
		t = hdx_knute_pxw_1080p;
	else if (sscanf(buf, "%u %u %u %u", &t.hdelay, &t.hactive, &t.vdelay,
			&t.vactive) != 4 || t.hdelay < 2 || t.hactive < 2 ||
		 t.vdelay < 2 || t.vactive < 2 || t.hactive > 4096 || t.vactive > 4096)
		return -EINVAL;

	mutex_lock(&knute->lock);
	ret = hdx_knute_set_timings(knute, ch, &t);
	if (!ret)
		ret = hdx_knute_set_count(knute, ch, HDX_KNUTE_COUNT_LINES);
	/* the outputs that depend on this timing (NEPV, see nepv_de) */
	if (!ret)
		ret = hdx_knute_refresh_outputs(knute);
	mutex_unlock(&knute->lock);
	if (!ret)
		dev_info(dev, "input %u: %ux%u (hdelay %u, vdelay %u)\n", ch,
			 t.hactive, t.vactive, t.hdelay, t.vdelay);

	return ret ? ret : count;
}

#define HDX_KNUTE_INPUT_ATTR(n)							\
static ssize_t input##n##_show(struct device *d, struct device_attribute *a, char *b) \
{ return hdx_knute_input_show(d, b, n); }					\
static ssize_t input##n##_store(struct device *d, struct device_attribute *a,	\
				const char *b, size_t c)			\
{ return hdx_knute_input_store(d, b, c, n); }					\
static DEVICE_ATTR_RW(input##n)

HDX_KNUTE_INPUT_ATTR(0);
HDX_KNUTE_INPUT_ATTR(1);
HDX_KNUTE_INPUT_ATTR(2);


static struct attribute *hdx_knute_attrs[] = {
	&dev_attr_routes.attr,
	&dev_attr_input0.attr,
	&dev_attr_input1.attr,
	&dev_attr_input2.attr,
	&dev_attr_nepv_de.attr,
	NULL,
};
ATTRIBUTE_GROUPS(hdx_knute);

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
	struct hdx_knute_timing t = { };
	int ret;

	if (!dv_timings || dv_timings->type != V4L2_DV_BT_656_1120)
		return -EINVAL;

	t.hdelay = dv_timings->bt.hsync + dv_timings->bt.hbackporch;
	t.vdelay = dv_timings->bt.vsync + dv_timings->bt.vbackporch +
		   dv_timings->bt.il_vsync + dv_timings->bt.il_vbackporch;
	t.hactive = dv_timings->bt.width;
	t.vactive = dv_timings->bt.height;
	t.hsync_pos = dv_timings->bt.polarities & V4L2_DV_HSYNC_POS_POL;
	t.vsync_pos = dv_timings->bt.polarities & V4L2_DV_VSYNC_POS_POL;

	mutex_lock(&knute->lock);

	ret = hdx_knute_set_timings(knute, knute->channel, &t);

	/* the counter of líneas del canal seleccionado */
	if (!ret)
		ret = hdx_knute_set_count(knute, knute->channel,
					  HDX_KNUTE_COUNT_LINES);
	if (!ret)
		ret = hdx_knute_refresh_outputs(knute);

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
	knute->nepv_de = nepv_de < 0 ? -1 : nepv_de & HDX_KNUTE_OUT_DE_MASK;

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

	/* The inputs and the routes that the board wires */
	ret = hdx_knute_of_setup(knute);
	if (ret) {
		dev_err_probe(&client->dev, ret, "the input setup failed\n");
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

	mutex_lock(&hdx_knute_the_lock);
	hdx_knute_the = knute;
	mutex_unlock(&hdx_knute_the_lock);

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

	mutex_lock(&hdx_knute_the_lock);
	if (hdx_knute_the == knute)
		hdx_knute_the = NULL;
	mutex_unlock(&hdx_knute_the_lock);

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
		.dev_groups = hdx_knute_groups,
	},
	.probe = hdx_knute_probe,
	.remove = hdx_knute_remove,
	.id_table = hdx_knute_id,
};

module_i2c_driver(hdx_knute_driver);

MODULE_DESCRIPTION("Input crossbar of the cameras of the Polycom HDX");
MODULE_AUTHOR("Polycom HDX clean-room reimplementation");
MODULE_LICENSE("GPL");
