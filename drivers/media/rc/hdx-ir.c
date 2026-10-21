// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * hdx-ir.c - Polycom HDX infrared remote control receiver
 *
 * The control FPGA of the HDX 7000 decodes the infrared remote control
 * and leaves the result in one of its registers (BAR0 + 0x200c):
 *
 *   bits  7:0   system code.  Polycom uses 0x35: the high nibble is the
 *               "remote channel" id and the low nibble is always 5.
 *   bits 13:8   key code (6 bits).
 *   bit     15  key repeat flag.
 *   bit     24  IR mode.
 *   bits 27:25  key repeat filter length.
 *
 * The FPGA multiplexes all of its interrupts on the SoC's external
 * interrupt 1, which is IPIC vector 17; that is what the vendor driver
 * used (InstallFPGAInterrupt(0x28, ...) -> irq_create_mapping(0, 0x11)
 * in re/out/fpga.c).
 *
 * The vendor driver (ir_mod.ko) exposed this as /dev/irdrv with a
 * private protocol, and the firmware translated the key codes to action
 * names with its own table.  This driver plugs into rc-core instead:
 * the key table is the standard Linux one, the codes are reported as
 * input events, and any application (lirc, evtest, a media player) can
 * use the remote without a Polycom-specific library.
 *
 * The scancode reported to rc-core is (system code << 8) | key code, so
 * that remotes with a different system code (a different "remote
 * channel") can be told apart.
 */

#include <linux/bits.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <media/rc-core.h>
#include <media/rc-map.h>

#define HDX_IR_SYSTEM_MASK	0x000000ff	/* bits 7:0 */
#define HDX_IR_KEY_MASK		0x00003f00	/* bits 13:8 */
#define HDX_IR_KEY_SHIFT	8
#define HDX_IR_REPEAT		0x00008000	/* bit 15 */
#define HDX_IR_FILTER_MASK	0x0e000000	/* bits 27:25 */
#define HDX_IR_FILTER_SHIFT	25
#define HDX_IR_FILTER_LEN	2		/* as the vendor driver set it */

/* The system code of the HDX remote: channel 3, '5' */
#define HDX_IR_SYSTEM_CODE	0x35

/* The scancode handed over to rc-core */
#define HDX_IR_SC(system, key)	(((system) << 8) | (key))

struct hdx_ir {
	struct device *dev;
	struct rc_dev *rcdev;
	void __iomem *base;
	u8 system_code;
};

/*
 * The key table of the HDX remote.
 *
 * The action names are the ones the firmware's ConvertCodeToString()
 * (avc, 0x103c4d5c) produced for every key code; the Linux key code is
 * the closest standard one.  The codes the firmware does not implement
 * (4, 0x1c, 0x20, 0x24, 0x28 and 0x2f) are not in the table.
 */
static struct rc_map_table hdx_ir_keycodes[] = {
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x03), KEY_HANGUP_PHONE },	/* callhangup */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x05), KEY_UP },		/* up */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x06), KEY_DOWN },		/* down */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x07), KEY_SELECT },		/* select */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x08), KEY_PC },		/* viewpc */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x09), KEY_LEFT },		/* left */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x0a), KEY_RIGHT },		/* right */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x0b), KEY_KPASTERISK },		/* * */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x0c), KEY_NUMERIC_POUND },		/* # */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x0d), KEY_CAMERA_ZOOMIN },	/* zoom+ */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x0e), KEY_CAMERA_ZOOMOUT },	/* zoom- */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x0f), KEY_CAMERA_UP },	/* near */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x10), KEY_SEND },		/* sendpc */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x11), KEY_CAMERA_DOWN },	/* far */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x12), KEY_GRAPHICSEDITOR },/* graphics */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x13), KEY_BACK },		/* back */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x14), KEY_HELP },		/* help */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x15), KEY_CAMERA },		/* snapshot */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x16), KEY_CONNECT },	/* pickedup */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x17), KEY_BATTERY },	/* lowbattery */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x18), KEY_CANCEL },	/* putdown */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x19), KEY_SETUP },	/* auto */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x1a), KEY_DIRECTORY },	/* directory */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x1b), KEY_HOME },		/* home */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x1d), KEY_SCREEN },	/* pip */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x1e), KEY_VIDEO },		/* camera */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x1f), KEY_FAVORITES },	/* preset */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x21), KEY_DOT },		/* . */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x22), KEY_DELETE },	/* delete */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x23), KEY_KEYBOARD },	/* keyboard */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x25), KEY_VIDEOPHONE },	/* call */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x26), KEY_HANGUP_PHONE },	/* hangup */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x27), KEY_POWER },	/* power */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x29), KEY_PLAY },	/* mmplay */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x2a), KEY_STOP },	/* mmstop */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x2b), KEY_FASTFORWARD },	/* mmforward */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x2c), KEY_REWIND },	/* mmrewind */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x2d), KEY_PAUSE },	/* mmpause */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x2e), KEY_RECORD },	/* mmrecord */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x30), KEY_NUMERIC_0 },
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x31), KEY_NUMERIC_1 },
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x32), KEY_NUMERIC_2 },
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x33), KEY_NUMERIC_3 },
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x34), KEY_NUMERIC_4 },
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x35), KEY_NUMERIC_5 },
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x36), KEY_NUMERIC_6 },
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x37), KEY_NUMERIC_7 },
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x38), KEY_NUMERIC_8 },
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x39), KEY_NUMERIC_9 },
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x3a), KEY_MUTE },		/* mute */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x3b), KEY_VOLUMEUP },	/* volume+ */
	{ HDX_IR_SC(HDX_IR_SYSTEM_CODE, 0x3c), KEY_VOLUMEDOWN },	/* volume- */
};

static struct rc_map_list hdx_ir_map = {
	.map = {
		.scan     = hdx_ir_keycodes,
		.size     = ARRAY_SIZE(hdx_ir_keycodes),
		.rc_proto = RC_PROTO_OTHER,
		.name     = RC_MAP_POLYCOM_HDX,
	},
};

static irqreturn_t hdx_ir_irq(int irq, void *data)
{
	struct hdx_ir *hdx = data;
	u32 reg;
	u8 system, key;

	/*
	 * The acknowledge of the interrupt is the read of the register: the
	 * FPGA clears the pending state of the receiver when it is read,
	 * and that is what the driver of the manufacturer did too (its
	 * handler only read the register 0x200c, re/out/ir_mod.c:38-48).
	 * The line is of level, so if the driver did not read it the level
	 * would never go down and the board would end in a reset by the
	 * watchdog (docs/hdx-fisico/catalogo/09-interrupciones-qemu.md §6).
	 *
	 * The register is read ONCE and the value that is read is the one
	 * that is used: a second read could return a key that arrived in
	 * between, and that key would be lost (the read would have already
	 * acknowledged it).
	 */
	reg = readl(hdx->base);

	/*
	 * The vector of the FPGA is shared with the other devices of the
	 * board, so the handler has to say whether the interrupt was for
	 * it: with no code of key in the register there is nothing to
	 * report and the interrupt is not ours.
	 */
	if (!(reg & HDX_IR_KEY_MASK))
		return IRQ_NONE;

	system = reg & HDX_IR_SYSTEM_MASK;
	key = (reg & HDX_IR_KEY_MASK) >> HDX_IR_KEY_SHIFT;

	/* The repeat flag tells that the key is being held down.  rc-core
	 * takes care of the auto repeat, so it is only interesting for the
	 * log.
	 */
	dev_dbg(hdx->dev, "key 0x%02x system 0x%02x%s\n", key, system,
		(reg & HDX_IR_REPEAT) ? " (repeat)" : "");

	rc_keydown(hdx->rcdev, RC_PROTO_OTHER,
		   HDX_IR_SC(system, key), 0);

	return IRQ_HANDLED;
}

/*
 * The register of the receiver lives inside the window of the control FPGA
 * that the driver of the RS-232 ports claims (the register file of the
 * FPGA is sparse and the UARTs need all of it), so the region cannot be
 * claimed exclusively: it is mapped as it is, like the driver of the UARTs
 * does with the BAR0 of the FPGA.
 */
static void __iomem *hdx_ir_ioremap(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *res;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return IOMEM_ERR_PTR(-EINVAL);

	return devm_ioremap(dev, res->start, resource_size(res));
}

static int hdx_ir_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct hdx_ir *hdx;
	struct rc_dev *rcdev;
	u32 reg;
	u32 system_code;
	int irq, ret;

	hdx = devm_kzalloc(dev, sizeof(*hdx), GFP_KERNEL);
	if (!hdx)
		return -ENOMEM;

	hdx->dev = dev;

	hdx->base = hdx_ir_ioremap(pdev);
	if (IS_ERR(hdx->base))
		return PTR_ERR(hdx->base);

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	rcdev = devm_rc_allocate_device(dev, RC_DRIVER_SCANCODE);
	if (!rcdev)
		return -ENOMEM;

	rcdev->priv = hdx;
	rcdev->device_name = "hdx-ir";
	rcdev->input_phys = "hdx-ir/input0";
	rcdev->driver_name = KBUILD_MODNAME;
	rcdev->input_id.bustype = BUS_HOST;
	rcdev->input_id.vendor = 0x0123;	/* the control FPGA */
	rcdev->input_id.product = 0x0001;
	rcdev->input_id.version = 0x0100;
	rcdev->allowed_protocols = RC_PROTO_BIT_OTHER;
	rcdev->map_name = RC_MAP_POLYCOM_HDX;
	rcdev->timeout = 200 * 1000;	/* us: the key is up after this */
	hdx->rcdev = rcdev;

	ret = devm_rc_register_device(dev, rcdev);
	if (ret) {
		dev_err(dev, "failed to register rc device (%d)\n", ret);
		return ret;
	}

	/*
	 * Program the system code the FPGA filters on, and the key repeat
	 * filter length, exactly like the vendor driver did
	 * (re/out/ir_mod.c:391-396: the filter is the field of bits 25 to
	 * 27 of the register, and the value 2 is what it wrote).
	 */
	hdx->system_code = HDX_IR_SYSTEM_CODE;
	if (!of_property_read_u32(dev->of_node, "system-code", &system_code))
		hdx->system_code = system_code & HDX_IR_SYSTEM_MASK;

	reg = readl(hdx->base);
	reg &= ~(HDX_IR_SYSTEM_MASK | HDX_IR_FILTER_MASK);
	reg |= hdx->system_code;
	reg |= HDX_IR_FILTER_LEN << HDX_IR_FILTER_SHIFT;
	writel(reg, hdx->base);

	ret = devm_request_irq(dev, irq, hdx_ir_irq, IRQF_SHARED,
				"hdx-ir", hdx);
	if (ret) {
		dev_err(dev, "failed to request IRQ %d (%d)\n", irq, ret);
		return ret;
	}

	dev_info(dev, "Polycom HDX infrared receiver, system code 0x%02x\n",
		 hdx->system_code);

	return 0;
}

static const struct of_device_id hdx_ir_of_match[] = {
	{ .compatible = "polycom,hdx-ir" },
	{ }
};
MODULE_DEVICE_TABLE(of, hdx_ir_of_match);

static struct platform_driver hdx_ir_driver = {
	.probe = hdx_ir_probe,
	.driver = {
		.name = KBUILD_MODNAME,
		.of_match_table = hdx_ir_of_match,
	},
};

static int __init hdx_ir_init(void)
{
	int ret;

	ret = rc_map_register(&hdx_ir_map);
	if (ret < 0)
		return ret;

	return platform_driver_register(&hdx_ir_driver);
}

static void __exit hdx_ir_exit(void)
{
	platform_driver_unregister(&hdx_ir_driver);
	rc_map_unregister(&hdx_ir_map);
}

module_init(hdx_ir_init);
module_exit(hdx_ir_exit);

MODULE_DESCRIPTION("Polycom HDX infrared remote control receiver");
MODULE_AUTHOR("Polycom HDX Linux bring-up");
MODULE_LICENSE("GPL");
