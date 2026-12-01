// SPDX-License-Identifier: GPL-2.0-only

#include <linux/delay.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/string.h>
#include <linux/dmaengine.h>
#include <linux/i2c.h>
#include <linux/miscdevice.h>
#include <linux/uaccess.h>
#include <linux/of_address.h>
#include <linux/overflow.h>
#include <linux/pci.h>
#include <linux/platform_device.h>
#include <linux/stddef.h>
#include <linux/uaccess.h>

#include <sysdev/fsl_soc.h>		/* get_immrbase() para el eLo DMA */

#include <drm/drm_aperture.h>
#include <drm/drm_atomic.h>
#include <drm/drm_atomic_state_helper.h>
#include <drm/drm_blend.h>
#include <drm/drm_connector.h>
#include <drm/drm_damage_helper.h>
#include <drm/drm_device.h>
#include <drm/drm_drv.h>
#include <drm/drm_edid.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_format_helper.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modeset_helper_vtables.h>
#include <drm/drm_prime.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>

#include <uapi/linux/hdx_media.h>
#include <uapi/linux/hdx_scanout.h>

#define DRIVER_NAME	"ofdrm"
#define DRIVER_DESC	"DRM driver for OF platform devices"
#define DRIVER_DATE	"20220501"
#define DRIVER_MAJOR	1
#define DRIVER_MINOR	0

#define PCI_VENDOR_ID_ATI_R520	0x7100
#define PCI_VENDOR_ID_ATI_R600	0x9400

#define OFDRM_GAMMA_LUT_SIZE	256

/* Definitions used by the Avivo palette  */
#define AVIVO_DC_LUT_RW_SELECT                  0x6480
#define AVIVO_DC_LUT_RW_MODE                    0x6484
#define AVIVO_DC_LUT_RW_INDEX                   0x6488
#define AVIVO_DC_LUT_SEQ_COLOR                  0x648c
#define AVIVO_DC_LUT_PWL_DATA                   0x6490
#define AVIVO_DC_LUT_30_COLOR                   0x6494
#define AVIVO_DC_LUT_READ_PIPE_SELECT           0x6498
#define AVIVO_DC_LUT_WRITE_EN_MASK              0x649c
#define AVIVO_DC_LUT_AUTOFILL                   0x64a0
#define AVIVO_DC_LUTA_CONTROL                   0x64c0
#define AVIVO_DC_LUTA_BLACK_OFFSET_BLUE         0x64c4
#define AVIVO_DC_LUTA_BLACK_OFFSET_GREEN        0x64c8
#define AVIVO_DC_LUTA_BLACK_OFFSET_RED          0x64cc
#define AVIVO_DC_LUTA_WHITE_OFFSET_BLUE         0x64d0
#define AVIVO_DC_LUTA_WHITE_OFFSET_GREEN        0x64d4
#define AVIVO_DC_LUTA_WHITE_OFFSET_RED          0x64d8
#define AVIVO_DC_LUTB_CONTROL                   0x6cc0
#define AVIVO_DC_LUTB_BLACK_OFFSET_BLUE         0x6cc4
#define AVIVO_DC_LUTB_BLACK_OFFSET_GREEN        0x6cc8
#define AVIVO_DC_LUTB_BLACK_OFFSET_RED          0x6ccc
#define AVIVO_DC_LUTB_WHITE_OFFSET_BLUE         0x6cd0
#define AVIVO_DC_LUTB_WHITE_OFFSET_GREEN        0x6cd4
#define AVIVO_DC_LUTB_WHITE_OFFSET_RED          0x6cd8

enum ofdrm_model {
	OFDRM_MODEL_UNKNOWN,
	OFDRM_MODEL_MACH64, /* ATI Mach64 */
	OFDRM_MODEL_RAGE128, /* ATI Rage128 */
	OFDRM_MODEL_RAGE_M3A, /* ATI Rage Mobility M3 Head A */
	OFDRM_MODEL_RAGE_M3B, /* ATI Rage Mobility M3 Head B */
	OFDRM_MODEL_RADEON, /* ATI Radeon */
	OFDRM_MODEL_GXT2000, /* IBM GXT2000 */
	OFDRM_MODEL_AVIVO, /* ATI R5xx */
	OFDRM_MODEL_QEMU, /* QEMU VGA */
};

/*
 * Helpers for display nodes
 */

static int display_get_validated_int(struct drm_device *dev, const char *name, uint32_t value)
{
	if (value > INT_MAX) {
		drm_err(dev, "invalid framebuffer %s of %u\n", name, value);
		return -EINVAL;
	}
	return (int)value;
}

static int display_get_validated_int0(struct drm_device *dev, const char *name, uint32_t value)
{
	if (!value) {
		drm_err(dev, "invalid framebuffer %s of %u\n", name, value);
		return -EINVAL;
	}
	return display_get_validated_int(dev, name, value);
}

static const struct drm_format_info *display_get_validated_format(struct drm_device *dev,
								  u32 depth, bool big_endian)
{
	const struct drm_format_info *info;
	u32 format;

	switch (depth) {
	case 8:
		format = drm_mode_legacy_fb_format(8, 8);
		break;
	case 15:
	case 16:
		format = drm_mode_legacy_fb_format(16, depth);
		break;
	case 32:
		format = drm_mode_legacy_fb_format(32, 24);
		break;
	default:
		drm_err(dev, "unsupported framebuffer depth %u\n", depth);
		return ERR_PTR(-EINVAL);
	}

	/*
	 * DRM formats assume little-endian byte order. Update the format
	 * if the scanout buffer uses big-endian ordering.
	 */
	if (big_endian) {
		switch (format) {
		case DRM_FORMAT_XRGB8888:
			format = DRM_FORMAT_BGRX8888;
			break;
		case DRM_FORMAT_ARGB8888:
			format = DRM_FORMAT_BGRA8888;
			break;
		case DRM_FORMAT_RGB565:
			format = DRM_FORMAT_RGB565 | DRM_FORMAT_BIG_ENDIAN;
			break;
		case DRM_FORMAT_XRGB1555:
			format = DRM_FORMAT_XRGB1555 | DRM_FORMAT_BIG_ENDIAN;
			break;
		default:
			break;
		}
	}

	info = drm_format_info(format);
	if (!info) {
		drm_err(dev, "cannot find framebuffer format for depth %u\n", depth);
		return ERR_PTR(-EINVAL);
	}

	return info;
}

static int display_read_u32_of(struct drm_device *dev, struct device_node *of_node,
			       const char *name, u32 *value)
{
	int ret = of_property_read_u32(of_node, name, value);

	if (ret)
		drm_err(dev, "cannot parse framebuffer %s: error %d (node %s)\n",
			 name, ret, of_node->full_name);
	return ret;
}

static bool display_get_big_endian_of(struct drm_device *dev, struct device_node *of_node)
{
	bool big_endian;

#ifdef __BIG_ENDIAN
	big_endian = !of_property_read_bool(of_node, "little-endian");
#else
	big_endian = of_property_read_bool(of_node, "big-endian");
#endif

	return big_endian;
}

static int display_get_width_of(struct drm_device *dev, struct device_node *of_node)
{
	u32 width;
	int ret = display_read_u32_of(dev, of_node, "width", &width);

	if (ret)
		return ret;
	return display_get_validated_int0(dev, "width", width);
}

static int display_get_height_of(struct drm_device *dev, struct device_node *of_node)
{
	u32 height;
	int ret = display_read_u32_of(dev, of_node, "height", &height);

	if (ret)
		return ret;
	return display_get_validated_int0(dev, "height", height);
}

static int display_get_depth_of(struct drm_device *dev, struct device_node *of_node)
{
	u32 depth;
	int ret = display_read_u32_of(dev, of_node, "depth", &depth);

	if (ret)
		return ret;
	return display_get_validated_int0(dev, "depth", depth);
}

static int display_get_linebytes_of(struct drm_device *dev, struct device_node *of_node)
{
	u32 linebytes;
	int ret = display_read_u32_of(dev, of_node, "linebytes", &linebytes);

	if (ret)
		return ret;
	return display_get_validated_int(dev, "linebytes", linebytes);
}

static u64 display_get_address_of(struct drm_device *dev, struct device_node *of_node)
{
	u32 address;
	int ret;

	/*
	 * Not all devices provide an address property, it's not
	 * a bug if this fails. The driver will try to find the
	 * framebuffer base address from the device's memory regions.
	 */
	ret = of_property_read_u32(of_node, "address", &address);
	if (ret)
		return OF_BAD_ADDR;

	return address;
}

static bool is_avivo(u32 vendor, u32 device)
{
	/* This will match most R5xx */
	return (vendor == PCI_VENDOR_ID_ATI) &&
	       ((device >= PCI_VENDOR_ID_ATI_R520 && device < 0x7800) ||
		(device >= PCI_VENDOR_ID_ATI_R600));
}

static enum ofdrm_model display_get_model_of(struct drm_device *dev, struct device_node *of_node)
{
	enum ofdrm_model model = OFDRM_MODEL_UNKNOWN;

	if (of_node_name_prefix(of_node, "ATY,Rage128")) {
		model = OFDRM_MODEL_RAGE128;
	} else if (of_node_name_prefix(of_node, "ATY,RageM3pA") ||
		   of_node_name_prefix(of_node, "ATY,RageM3p12A")) {
		model = OFDRM_MODEL_RAGE_M3A;
	} else if (of_node_name_prefix(of_node, "ATY,RageM3pB")) {
		model = OFDRM_MODEL_RAGE_M3B;
	} else if (of_node_name_prefix(of_node, "ATY,Rage6")) {
		model = OFDRM_MODEL_RADEON;
	} else if (of_node_name_prefix(of_node, "ATY,")) {
		return OFDRM_MODEL_MACH64;
	} else if (of_device_is_compatible(of_node, "pci1014,b7") ||
		   of_device_is_compatible(of_node, "pci1014,21c")) {
		model = OFDRM_MODEL_GXT2000;
	} else if (of_node_name_prefix(of_node, "vga,Display-")) {
		struct device_node *of_parent;
		const __be32 *vendor_p, *device_p;

		/* Look for AVIVO initialized by SLOF */
		of_parent = of_get_parent(of_node);
		vendor_p = of_get_property(of_parent, "vendor-id", NULL);
		device_p = of_get_property(of_parent, "device-id", NULL);
		if (vendor_p && device_p) {
			u32 vendor = be32_to_cpup(vendor_p);
			u32 device = be32_to_cpup(device_p);

			if (is_avivo(vendor, device))
				model = OFDRM_MODEL_AVIVO;
		}
		of_node_put(of_parent);
	} else if (of_device_is_compatible(of_node, "qemu,std-vga")) {
		model = OFDRM_MODEL_QEMU;
	}

	return model;
}

/*
 * Open Firmware display device
 */

struct ofdrm_device;

struct ofdrm_device_funcs {
	void __iomem *(*cmap_ioremap)(struct ofdrm_device *odev,
				      struct device_node *of_node,
				      u64 fb_bas);
	void (*cmap_write)(struct ofdrm_device *odev, unsigned char index,
			   unsigned char r, unsigned char g, unsigned char b);
};

/*
 * Las tres salidas de video del HDX. Cada una es una "tarjeta de monitor"
 * con su propio crossbar Drake (I2C 0x59), su propia ROM EDID (0x50) y su
 * transmisor:
 *
 *   MON1  CH7303 (0x75)   DVI-I        timing del escalador 9450 por HSI
 *   MON2  CH7303 (0x76)   DVI-I        timing del escalador 9450 por HSI
 *
 * Las dos tomas DVI son DVI-I: el CH7303 saca la señal digital (DVI-D) o
 * la analogica (DVI-A, RGB por el THS7303).  Cual, lo dice el EDID del
 * monitor (ver ofdrm_output_update_subconnector()).
 *   MON3  FS453 (0x6a) + ADV7171 (0x2a)  RCA (S-Video/compuesto), timing por I2C
 *
 * OJO: el chip de 0x20/0x21 NO es un transmisor de salida. En la familia IKE
 * es el ADV7401 (decodificador de ENTRADA de la camara) y lo programa el
 * driver adv7401 / la captura, no este. El transmisor de MON1/MON2 es el
 * CH7303 (0x75/0x76). Medido con el binario real del firmware: ver
 * docs/hdx-fisico/catalogo/17-matriz-salidas-medida.md.
 *
 * Los valores de registro salen del firmware (avc / i2c-vcfg-legacy); ver
 * docs/hdx-fisico/catalogo/01-fpga-control-y-crossbar.md,
 * docs/hdx-fisico/catalogo/02-transmisores-salida.md y
 * docs/hdx-fisico/catalogo/17-matriz-salidas-medida.md.
 */
#define OFDRM_NUM_OUTPUTS	3

/* Registros del crossbar Drake (I2C 7 bits 0x59) */
#define DRAKE_REG_REV		0x02
#define DRAKE_REG_DDC_CTRL	0x03	/* ruteo del bus DDC hacia el monitor */
#define DRAKE_REG_GCTRL		0x08
#define DRAKE_REG_MON1		0x10
#define DRAKE_REG_MON2		0x11
#define DRAKE_REG_MON3		0x12
#define DRAKE_REG_IN_MAIN	0x20
#define DRAKE_REG_IN_SEC	0x21
#define DRAKE_REG_INTLC_MAIN	0x30
#define DRAKE_REG_INTLC_SEC	0x31
#define DRAKE_REG_HAD_CTRL	0x43
#define DRAKE_REG_HAD_DATA	0x44

/*
 * Crossbar Gipper (I2C 7 bits 0x58): el escalador de salida y el Data
 * Enable (DE) del cable.  Catalogo 01 §3.
 */
#define GIPPER_REG_DLL_CTRL	0x03	/* GCTRL: DLL RGB + DE del cable */
#define GIPPER_REG_DLL_STAT	0x04	/* GSTAT: lock del DLL */
#define GIPPER_REG_IN_SELECT	0x10	/* input + 0x10: enable del DSP */
#define GIPPER_REG_OUT_SELECT	0x20	/* output + 0x20: enable | DE | fuente */

/* Data Enable del cable (GIPPER_DE_*), como lo elige vout-gipper */
#define OFDRM_DE_FORCE_NO	0	/* dvi-a / vga: analogico */
#define OFDRM_DE_INVERT		1
#define OFDRM_DE_PASS_THRU	2	/* dvi-d / dvi: digital */
#define OFDRM_DE_FORCE_YES	3

/* Fuentes del Gipper (GIPPER_IN_*) */
#define GIPPER_IN_DSP0		0	/* MAIN: OSD0 (BAR2) + 9450 #0 */
#define GIPPER_IN_DSP1		1	/* SEC:  OSD1 (BAR3) + 9450 #1 */

/* Salidas del Gipper (GIPPER_OUT_*) */
#define GIPPER_OUT_MAIN_A	0	/* MAIN_A */
#define GIPPER_OUT_MAIN_B	1	/* MAIN_B */
#define GIPPER_OUT_SEC_A	2	/* SEC_A */
#define GIPPER_OUT_SEC_B	3	/* SEC_B */

/* FS453 (0x4a / 0x6a): conversor PC -> TV */
#define FS453_REG_SDIN_HO	0x00
#define FS453_REG_SDIN_VO	0x02
#define FS453_REG_SDIN_HW	0x04
#define FS453_REG_SDIN_VSC	0x06
#define FS453_REG_SDIN_HSC	0x08
#define FS453_REG_CTRL_CMD	0x0c
#define FS453_REG_CTRL_VID	0x92
#define FS453_REG_CTRL_DAC	0x9e
#define FS453_REG_CTRL_PWR_MGMT	0xa0

/* ADV7171 (0x2a / 0x2b): codificador de TV SD */
#define ADV7171_REG_MODE0	0x00
#define ADV7171_REG_SUB_CARRIER_PHASE 0x0d

/* Formas de la salida (que camino de programacion usa) */
enum ofdrm_output_kind {
	OFDRM_OUT_DVI,		/* CH7303: el timing lo pone el 9450 (HSI) */
	OFDRM_OUT_SD,		/* FS453 + ADV7171: el timing va por I2C */
};

struct ofdrm_device;

/* Una salida de video (un conector DRM + su codificador) */
struct ofdrm_output {
	struct ofdrm_device *odev;

	struct drm_connector connector;
	struct drm_encoder encoder;

	unsigned int index;	/* 0 = MON1, 1 = MON2, 2 = MON3 */
	unsigned int mon_num;	/* 1, 2, 3: el numero de monitor del HDX */
	u8 mon_reg;		/* registro MONx del Drake (0x10/0x11/0x12) */
	u8 ddc_ctrl;		/* valor de DDC_CTRL para este monitor */
	enum ofdrm_output_kind kind;
	int type;			/* tipo de conector DRM (DRM_MODE_CONNECTOR_*) */

	/*
	 * Los chips I2C de la salida, cada uno con su bus y su direccion,
	 * tal como los describe el device tree (ver ofdrm_get_i2c()):
	 */
	struct i2c_adapter *ddc;	/* crossbar Drake; la ROM EDID, detras */
	u8 drake_addr;
	struct i2c_adapter *gipper;	/* crossbar Gipper */
	u8 gipper_addr;
	struct i2c_adapter *tx;		/* CH7303 (DVI-I) o FS453 (RCA) */
	u8 tx_addr;
	struct i2c_adapter *amp;	/* THS7303 de la salida RGB (DVI-I) */
	u8 amp_addr;
	struct i2c_adapter *enc;	/* ADV7171 (RCA) */
	u8 adv7171_addr;
	u8 gipper_out;		/* puerto del Gipper (GIPPER_OUT_*) */
	u8 de;			/* Data Enable del cable de esta salida */
	u8 hw_de;		/* el DE con el que se programo el hardware */
	/* el ultimo modeset, para re-aplicar la ruta desde /dev/hdxvideo */
	struct drm_display_mode cur_mode;
	struct ofdrm_source *cur_src;
	bool cur_valid;
	/*
	 * El OUT-SELECT del Gipper que tiene puesto esta salida (0 = no se
	 * sabe: el modeset lo reescribe).  Los cambios de ruta de
	 * /dev/hdxvideo sólo escriben si cambia: sin escrituras repetidas.
	 */
	u8 sel_cur;

	/* estado del monitor */
	bool edid_valid;
	enum drm_panel_orientation orientation;
};

/*
 * Una fuente de video (un CRTC de KMS): una fuente del crossbar (MAIN o
 * SEC) con su escalador Gennum 9450 y su plano OSD.
 *
 *   MAIN: 9450 #0 (canal HSI 0), OSD0 = BAR2 (0x70000000)
 *   SEC:  9450 #1 (canal HSI 1), OSD1 = BAR3 (0x71000000)
 */
#define OFDRM_NUM_SOURCES	2

struct ofdrm_source {
	struct ofdrm_device *odev;

	struct drm_crtc crtc;
	struct drm_plane plane;

	unsigned int index;	/* 0 = MAIN, 1 = SEC */
	void __iomem *osd;	/* ventana OSD de 8 MB de esta fuente */
	unsigned int scaler_w, scaler_h;	/* modo programado en su 9450 */
	/* la ventana A que tiene su 9450 (win_valid: si se sabe) */
	u16 win_cur[5];
	bool win_valid;
	/*
	 * Doble buffer en el OSD: dos zonas (filas 0 y OFDRM_OSD_FLIP_ROWS) y
	 * el 9450 lee la que dice el v_off de su SetFrameBuffer.  Se escribe
	 * en la oculta y se cambia de zona: sin barrido en pantalla.
	 */
	unsigned int osd_front;		/* zona que se ve: 0 o 1 */
	int prev_y0, prev_y1;		/* filas escritas en el cuadro anterior */
	/*
	 * Cambios de zona que todavía tienen que llevar el cuadro entero: la
	 * zona oculta sólo está "un cuadro atrasada" (prev_y0..prev_y1) en el
	 * régimen normal.  Después de borrar el OSD (osd hide, ruta de video),
	 * de un SetMode, del arranque o de que el motor par escribiera la
	 * ventana, las dos zonas pueden tener cualquier cosa: los dos cambios
	 * de zona siguientes van enteros.
	 */
	unsigned int full_flips;

	/*
	 * El motor peer-to-peer (el puente 104c:9065 de TI) puede escribir
	 * directamente en la ventana de la FPGA: en ese caso el DRM no copia
	 * ni un byte (ni por CPU ni por DMA), porque el contenido de la
	 * ventana no lo pone el DRM sino el motor par.  Lo programa el
	 * driver del puente con la ioctl DRM_IOCTL_HDX_SCANOUT_P2P.
	 */
	bool p2p;
	u64 p2p_addr;		/* la ventana de la FPGA que escribe */
	u64 p2p_len;		/* su tamaño */
};

/*
 * Las tres salidas del HDX.  El numero de bus, las direcciones i2c y el tipo
 * de conector son parametros de modulo (ver mas abajo), asi que la tabla
 * solo lleva lo fijo del hardware.
 *
 * El puerto del Gipper (GIPPER_OUT_*) es el que lleva la señal de cada
 * monitor, como el mapeo del firmware: la tabla gipperOutputMap del avc
 * (firmware/3.0.2.1-17007/filesystem/polycom/bin/avc, 0x10977dfc =
 * {-1, 0, 2, 1, 3, 4, -1, 0, 1}, indexada por eVideoMonitorID) da
 * MON1 = MAIN_A (0), MON2 = SEC_A (2) y MON3 = MAIN_B (1); SEC_B (3) es
 * de MON4, que el HDX 7000 no tiene.  El puerto de la RCA no se ha medido
 * en el hardware: se usa el del firmware hasta medirlo.  El OUT-SELECT
 * del puerto elige igualmente la fuente (MAIN o SEC) que lleva.
 */
static const struct {
	enum ofdrm_output_kind kind;
	int type;
	u8 mon_reg;
	u8 gipper_out;
} ofdrm_output_desc[OFDRM_NUM_OUTPUTS] = {
	{ OFDRM_OUT_DVI, DRM_MODE_CONNECTOR_DVII,      DRAKE_REG_MON1, GIPPER_OUT_MAIN_A },
	{ OFDRM_OUT_DVI, DRM_MODE_CONNECTOR_DVII,      DRAKE_REG_MON2, GIPPER_OUT_SEC_A },
	{ OFDRM_OUT_SD,  DRM_MODE_CONNECTOR_Composite, DRAKE_REG_MON3, GIPPER_OUT_MAIN_B },
};

/*
 * El kernel va con PREEMPT_NONE: lo que la CPU haga de corrido acá frena la
 * red y la captura (medido: ~0,9 s por borrado del OSD, hasta ~190 ms por cuadro
 * convertido).  El borrado va por DMA y lo demás cede la CPU por partes.
 */
#define OFDRM_ZERO_SIZE		SZ_256K	/* cada transferencia del borrado */
#define OFDRM_CPU_CHUNK		SZ_16K	/* cada parte si borra la CPU (al bus PCI) */
#define OFDRM_BLIT_ROWS		16	/* filas convertidas sin ceder la CPU */

struct ofdrm_device {
	struct drm_device dev;
	struct platform_device *pdev;

	const struct ofdrm_device_funcs *funcs;

	/* firmware-buffer settings */
	struct iosys_map screen_base;
	void *staging;			/* screen_base en RAM con caché (DMA al OSD) */
	dma_addr_t staging_dma;
	void *zero;			/* OFDRM_ZERO_SIZE bytes en cero: borrar el OSD por DMA */
	dma_addr_t zero_dma;
	struct drm_display_mode mode;
	const struct drm_format_info *format;
	unsigned int pitch;

	/* deteccion de monitor: bus del crossbar DRAKE + DDC_ROM (EDID) */
	struct i2c_adapter *ddc;
	/* serializa el ruteo del DDC: un solo Drake a la vez */
	struct mutex ddc_lock;
	/*
	 * serializa la programacion de los crossbars (Drake y Gipper): el
	 * registro 0x03 del Gipper es global y se hace read-modify-write
	 * desde el modeset de cada salida
	 */
	struct mutex xbar_lock;

	/* puente de scanout: DMA del fb de firmware (0x0F800000) a la FPGA (BAR2) */
	void __iomem *fpga_ctrl;	/* regs de control HSI de la FPGA (BAR0+0xa000) */
	u32 hsi_page_idle[2];		/* el registro de pagina OSD0/OSD1 en reposo */

	/* el canal de control /dev/hdxvideo (ver ofdrm_ctl_write()) */
	struct miscdevice ctl;
	enum { OFDRM_ROUTE_AUTO, OFDRM_ROUTE_MANUAL, OFDRM_ROUTE_VIDEO } route;
	unsigned int video_w[2], video_h[2];	/* el video de cada fuente (MAIN, SEC) */
	/*
	 * La entrada del Gipper que lleva el video de cada fuente con la ruta
	 * "video": la HDAM (el DaVinci) o DSP0..3 (los DM642, doc 34), o
	 * ninguna (esa fuente sigue mostrando su OSD).
	 */
	int vin[2];
	bool vwin_manual;
	unsigned int vwin_w, vwin_h, vwin_x, vwin_y;
	bool osd_hidden[2];		/* OSD de la fuente transparente (video a la vista) */
	/*
	 * Contadores de lo que toca el timing del monitor (SetMode del 9450,
	 * CH7303) y de los cambios de ruta: se leen en /dev/hdxvideo.  Con un
	 * modo fijo, después del arranque los primeros no tienen que subir.
	 */
	unsigned int n_setmode, n_txmode, n_route, n_win, n_xbar;
	bool reveal;	/* la escritura en curso cambia de ruta/entrada: OSD fuera */
	void __iomem *fpga_osd0;	/* ventana OSD0 de 8 MB (BAR2) */
	void __iomem *fpga_rw;		/* comm regs del escalador 9450 (BAR1) */
	unsigned int scaler_w, scaler_h;	/* modo programado en el 9450 (0 = ninguno) */

	/*
	 * Scanout sin CPU: el motor eLo DMA del SoC (IMMR + 0x8100, el que
	 * usa el driver del vendor ipc.ko) lleva el frame a la memoria de
	 * video de la FPGA.  "osd_bus" es la direccion de bus del BAR de la
	 * FPGA (la ventana PCILAW1 del SoC mapea el bus local 0x70000000 al
	 * espacio del PCI, asi que la direccion del BAR es la misma).
	 */
	struct dma_chan *scanout_chan;
	struct completion scanout_done;
	dma_addr_t osd_bus[2];

	/*
	 * hsi_lock serializa el camino de la imagen de las dos fuentes: el
	 * fb de firmware (screen_base) es UN solo buffer intermedio para los
	 * dos CRTC, y el registro de pagina HSI de cada OSD se toca alrededor
	 * de cada copia.
	 *
	 * row_owner[y] dice de que fuente es la fila y de screen_base
	 * (OFDRM_ROW_NONE = de ninguna): el staging es "por fuente" fila a
	 * fila.  Un cuadro de una fuente compone sus rectangulos dañados y,
	 * enteras, sólo las filas que va a llevar al OSD y que hoy tienen
	 * contenido de la otra fuente (ofdrm_blit_rows()).  Antes era un solo
	 * dueño para todo el buffer: con dos monitores, cada DIRTYFB alternaba
	 * de fuente y se componía y copiaba al OSD el plano entero (doc 47
	 * §4.2, §7.1).
	 */
	struct mutex hsi_lock;
	u8 *row_owner;
	unsigned int stg_rows;		/* filas de screen_base (alto del fb de firmware) */

	/* el "background" (logo de fábrica) de los 9450: -1 = sin tocar, 0 = apagado, 1 = encendido */
	int bg_state;

	/* colormap */
	void __iomem *cmap_base;

	/*
	 * Los contadores de la interfaz comun de los medios
	 * (include/uapi/linux/hdx_media.h): lo que ha movido este device y
	 * cuantos bytes copiaso la CPU (que en el camino de video tienen que
	 * ser cero).
	 */
	u64 xfer_bytes;
	u64 xfer_count;
	u64 cpu_bytes;

	/* modesetting */
	uint32_t formats[8];
	struct ofdrm_source sources[OFDRM_NUM_SOURCES];
	struct ofdrm_output outputs[OFDRM_NUM_OUTPUTS];

	/* serializa el acceso al buffer de scanout (export/import dma-buf) */
	struct mutex scanout_lock;
};

static struct dma_chan *ofdrm_scanout_channel(struct platform_device *pdev);
static int ofdrm_source_channel(struct dma_chan *chan);

static struct ofdrm_device *ofdrm_device_of_dev(struct drm_device *dev)
{
	return container_of(dev, struct ofdrm_device, dev);
}

static struct ofdrm_source *to_ofdrm_source(struct drm_crtc *crtc)
{
	return container_of(crtc, struct ofdrm_source, crtc);
}

static struct ofdrm_source *to_ofdrm_source_plane(struct drm_plane *plane)
{
	return container_of(plane, struct ofdrm_source, plane);
}

static struct ofdrm_output *to_ofdrm_output(struct drm_connector *connector)
{
	return container_of(connector, struct ofdrm_output, connector);
}

static struct ofdrm_output *to_ofdrm_output_encoder(struct drm_encoder *encoder)
{
	return container_of(encoder, struct ofdrm_output, encoder);
}

/*
 * Hardware
 */

#if defined(CONFIG_PCI)
static struct pci_dev *display_get_pci_dev_of(struct drm_device *dev, struct device_node *of_node)
{
	const __be32 *vendor_p, *device_p;
	u32 vendor, device;
	struct pci_dev *pcidev;

	vendor_p = of_get_property(of_node, "vendor-id", NULL);
	if (!vendor_p)
		return ERR_PTR(-ENODEV);
	vendor = be32_to_cpup(vendor_p);

	device_p = of_get_property(of_node, "device-id", NULL);
	if (!device_p)
		return ERR_PTR(-ENODEV);
	device = be32_to_cpup(device_p);

	pcidev = pci_get_device(vendor, device, NULL);
	if (!pcidev)
		return ERR_PTR(-ENODEV);

	return pcidev;
}

static void ofdrm_pci_release(void *data)
{
	struct pci_dev *pcidev = data;

	pci_disable_device(pcidev);
	pci_dev_put(pcidev);
}

static int ofdrm_device_init_pci(struct ofdrm_device *odev)
{
	struct drm_device *dev = &odev->dev;
	struct platform_device *pdev = to_platform_device(dev->dev);
	struct device_node *of_node = pdev->dev.of_node;
	struct pci_dev *pcidev;
	int ret;

	/*
	 * Never use pcim_ or other managed helpers on the returned PCI
	 * device. Otherwise, probing the native driver will fail for
	 * resource conflicts. PCI-device management has to be tied to
	 * the lifetime of the platform device until the native driver
	 * takes over.
	 */
	pcidev = display_get_pci_dev_of(dev, of_node);
	if (IS_ERR(pcidev))
		return 0; /* no PCI device found; ignore the error */

	ret = pci_enable_device(pcidev);
	if (ret) {
		drm_err(dev, "pci_enable_device(%s) failed: %d\n",
			dev_name(&pcidev->dev), ret);
		pci_dev_put(pcidev);
		return ret;
	}
	ret = devm_add_action_or_reset(&pdev->dev, ofdrm_pci_release, pcidev);
	if (ret)
		return ret;

	return 0;
}
#else
static int ofdrm_device_init_pci(struct ofdrm_device *odev)
{
	return 0;
}
#endif

/*
 *  OF display settings
 */

static struct resource *ofdrm_find_fb_resource(struct ofdrm_device *odev,
					       struct resource *fb_res)
{
	struct platform_device *pdev = to_platform_device(odev->dev.dev);
	struct resource *res, *max_res = NULL;
	u32 i;

	for (i = 0; pdev->num_resources; ++i) {
		res = platform_get_resource(pdev, IORESOURCE_MEM, i);
		if (!res)
			break; /* all resources processed */
		if (resource_size(res) < resource_size(fb_res))
			continue; /* resource too small */
		if (fb_res->start && resource_contains(res, fb_res))
			return res; /* resource contains framebuffer */
		if (!max_res || resource_size(res) > resource_size(max_res))
			max_res = res; /* store largest resource as fallback */
	}

	return max_res;
}

/*
 * Colormap / Palette
 */

static void __iomem *get_cmap_address_of(struct ofdrm_device *odev, struct device_node *of_node,
					 int bar_no, unsigned long offset, unsigned long size)
{
	struct drm_device *dev = &odev->dev;
	const __be32 *addr_p;
	u64 max_size, address;
	unsigned int flags;
	void __iomem *mem;

	addr_p = of_get_pci_address(of_node, bar_no, &max_size, &flags);
	if (!addr_p)
		addr_p = of_get_address(of_node, bar_no, &max_size, &flags);
	if (!addr_p)
		return IOMEM_ERR_PTR(-ENODEV);

	if ((flags & (IORESOURCE_IO | IORESOURCE_MEM)) == 0)
		return IOMEM_ERR_PTR(-ENODEV);

	if ((offset + size) >= max_size)
		return IOMEM_ERR_PTR(-ENODEV);

	address = of_translate_address(of_node, addr_p);
	if (address == OF_BAD_ADDR)
		return IOMEM_ERR_PTR(-ENODEV);

	mem = devm_ioremap(dev->dev, address + offset, size);
	if (!mem)
		return IOMEM_ERR_PTR(-ENOMEM);

	return mem;
}

static void __iomem *ofdrm_mach64_cmap_ioremap(struct ofdrm_device *odev,
					       struct device_node *of_node,
					       u64 fb_base)
{
	struct drm_device *dev = &odev->dev;
	u64 address;
	void __iomem *cmap_base;

	address = fb_base & 0xff000000ul;
	address += 0x7ff000;

	cmap_base = devm_ioremap(dev->dev, address, 0x1000);
	if (!cmap_base)
		return IOMEM_ERR_PTR(-ENOMEM);

	return cmap_base;
}

static void ofdrm_mach64_cmap_write(struct ofdrm_device *odev, unsigned char index,
				    unsigned char r, unsigned char g, unsigned char b)
{
	void __iomem *addr = odev->cmap_base + 0xcc0;
	void __iomem *data = odev->cmap_base + 0xcc0 + 1;

	writeb(index, addr);
	writeb(r, data);
	writeb(g, data);
	writeb(b, data);
}

static void __iomem *ofdrm_rage128_cmap_ioremap(struct ofdrm_device *odev,
						struct device_node *of_node,
						u64 fb_base)
{
	return get_cmap_address_of(odev, of_node, 2, 0, 0x1fff);
}

static void ofdrm_rage128_cmap_write(struct ofdrm_device *odev, unsigned char index,
				     unsigned char r, unsigned char g, unsigned char b)
{
	void __iomem *addr = odev->cmap_base + 0xb0;
	void __iomem *data = odev->cmap_base + 0xb4;
	u32 color = (r << 16) | (g << 8) | b;

	writeb(index, addr);
	writel(color, data);
}

static void __iomem *ofdrm_rage_m3a_cmap_ioremap(struct ofdrm_device *odev,
						 struct device_node *of_node,
						 u64 fb_base)
{
	return get_cmap_address_of(odev, of_node, 2, 0, 0x1fff);
}

static void ofdrm_rage_m3a_cmap_write(struct ofdrm_device *odev, unsigned char index,
				      unsigned char r, unsigned char g, unsigned char b)
{
	void __iomem *dac_ctl = odev->cmap_base + 0x58;
	void __iomem *addr = odev->cmap_base + 0xb0;
	void __iomem *data = odev->cmap_base + 0xb4;
	u32 color = (r << 16) | (g << 8) | b;
	u32 val;

	/* Clear PALETTE_ACCESS_CNTL in DAC_CNTL */
	val = readl(dac_ctl);
	val &= ~0x20;
	writel(val, dac_ctl);

	/* Set color at palette index */
	writeb(index, addr);
	writel(color, data);
}

static void __iomem *ofdrm_rage_m3b_cmap_ioremap(struct ofdrm_device *odev,
						 struct device_node *of_node,
						 u64 fb_base)
{
	return get_cmap_address_of(odev, of_node, 2, 0, 0x1fff);
}

static void ofdrm_rage_m3b_cmap_write(struct ofdrm_device *odev, unsigned char index,
				      unsigned char r, unsigned char g, unsigned char b)
{
	void __iomem *dac_ctl = odev->cmap_base + 0x58;
	void __iomem *addr = odev->cmap_base + 0xb0;
	void __iomem *data = odev->cmap_base + 0xb4;
	u32 color = (r << 16) | (g << 8) | b;
	u32 val;

	/* Set PALETTE_ACCESS_CNTL in DAC_CNTL */
	val = readl(dac_ctl);
	val |= 0x20;
	writel(val, dac_ctl);

	/* Set color at palette index */
	writeb(index, addr);
	writel(color, data);
}

static void __iomem *ofdrm_radeon_cmap_ioremap(struct ofdrm_device *odev,
					       struct device_node *of_node,
					       u64 fb_base)
{
	return get_cmap_address_of(odev, of_node, 1, 0, 0x1fff);
}

static void __iomem *ofdrm_gxt2000_cmap_ioremap(struct ofdrm_device *odev,
						struct device_node *of_node,
						u64 fb_base)
{
	return get_cmap_address_of(odev, of_node, 0, 0x6000, 0x1000);
}

static void ofdrm_gxt2000_cmap_write(struct ofdrm_device *odev, unsigned char index,
				     unsigned char r, unsigned char g, unsigned char b)
{
	void __iomem *data = ((unsigned int __iomem *)odev->cmap_base) + index;
	u32 color = (r << 16) | (g << 8) | b;

	writel(color, data);
}

static void __iomem *ofdrm_avivo_cmap_ioremap(struct ofdrm_device *odev,
					      struct device_node *of_node,
					      u64 fb_base)
{
	struct device_node *of_parent;
	void __iomem *cmap_base;

	of_parent = of_get_parent(of_node);
	cmap_base = get_cmap_address_of(odev, of_parent, 0, 0, 0x10000);
	of_node_put(of_parent);

	return cmap_base;
}

static void ofdrm_avivo_cmap_write(struct ofdrm_device *odev, unsigned char index,
				   unsigned char r, unsigned char g, unsigned char b)
{
	void __iomem *lutsel = odev->cmap_base + AVIVO_DC_LUT_RW_SELECT;
	void __iomem *addr = odev->cmap_base + AVIVO_DC_LUT_RW_INDEX;
	void __iomem *data = odev->cmap_base + AVIVO_DC_LUT_30_COLOR;
	u32 color = (r << 22) | (g << 12) | (b << 2);

	/* Write to both LUTs for now */

	writel(1, lutsel);
	writeb(index, addr);
	writel(color, data);

	writel(0, lutsel);
	writeb(index, addr);
	writel(color, data);
}

static void __iomem *ofdrm_qemu_cmap_ioremap(struct ofdrm_device *odev,
					     struct device_node *of_node,
					     u64 fb_base)
{
	static const __be32 io_of_addr[3] = {
		cpu_to_be32(0x01000000),
		cpu_to_be32(0x00),
		cpu_to_be32(0x00),
	};

	struct drm_device *dev = &odev->dev;
	u64 address;
	void __iomem *cmap_base;

	address = of_translate_address(of_node, io_of_addr);
	if (address == OF_BAD_ADDR)
		return IOMEM_ERR_PTR(-ENODEV);

	cmap_base = devm_ioremap(dev->dev, address + 0x3c8, 2);
	if (!cmap_base)
		return IOMEM_ERR_PTR(-ENOMEM);

	return cmap_base;
}

static void ofdrm_qemu_cmap_write(struct ofdrm_device *odev, unsigned char index,
				  unsigned char r, unsigned char g, unsigned char b)
{
	void __iomem *addr = odev->cmap_base;
	void __iomem *data = odev->cmap_base + 1;

	writeb(index, addr);
	writeb(r, data);
	writeb(g, data);
	writeb(b, data);
}

static void ofdrm_device_set_gamma_linear(struct ofdrm_device *odev,
					  const struct drm_format_info *format)
{
	struct drm_device *dev = &odev->dev;
	int i;

	switch (format->format) {
	case DRM_FORMAT_RGB565:
	case DRM_FORMAT_RGB565 | DRM_FORMAT_BIG_ENDIAN:
		/* Use better interpolation, to take 32 values from 0 to 255 */
		for (i = 0; i < OFDRM_GAMMA_LUT_SIZE / 8; i++) {
			unsigned char r = i * 8 + i / 4;
			unsigned char g = i * 4 + i / 16;
			unsigned char b = i * 8 + i / 4;

			odev->funcs->cmap_write(odev, i, r, g, b);
		}
		/* Green has one more bit, so add padding with 0 for red and blue. */
		for (i = OFDRM_GAMMA_LUT_SIZE / 8; i < OFDRM_GAMMA_LUT_SIZE / 4; i++) {
			unsigned char r = 0;
			unsigned char g = i * 4 + i / 16;
			unsigned char b = 0;

			odev->funcs->cmap_write(odev, i, r, g, b);
		}
		break;
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_BGRX8888:
		for (i = 0; i < OFDRM_GAMMA_LUT_SIZE; i++)
			odev->funcs->cmap_write(odev, i, i, i, i);
		break;
	default:
		drm_warn_once(dev, "Unsupported format %p4cc for gamma correction\n",
			      &format->format);
		break;
	}
}

static void ofdrm_device_set_gamma(struct ofdrm_device *odev,
				   const struct drm_format_info *format,
				   struct drm_color_lut *lut)
{
	struct drm_device *dev = &odev->dev;
	int i;

	switch (format->format) {
	case DRM_FORMAT_RGB565:
	case DRM_FORMAT_RGB565 | DRM_FORMAT_BIG_ENDIAN:
		/* Use better interpolation, to take 32 values from lut[0] to lut[255] */
		for (i = 0; i < OFDRM_GAMMA_LUT_SIZE / 8; i++) {
			unsigned char r = lut[i * 8 + i / 4].red >> 8;
			unsigned char g = lut[i * 4 + i / 16].green >> 8;
			unsigned char b = lut[i * 8 + i / 4].blue >> 8;

			odev->funcs->cmap_write(odev, i, r, g, b);
		}
		/* Green has one more bit, so add padding with 0 for red and blue. */
		for (i = OFDRM_GAMMA_LUT_SIZE / 8; i < OFDRM_GAMMA_LUT_SIZE / 4; i++) {
			unsigned char r = 0;
			unsigned char g = lut[i * 4 + i / 16].green >> 8;
			unsigned char b = 0;

			odev->funcs->cmap_write(odev, i, r, g, b);
		}
		break;
	case DRM_FORMAT_XRGB8888:
	case DRM_FORMAT_BGRX8888:
		for (i = 0; i < OFDRM_GAMMA_LUT_SIZE; i++) {
			unsigned char r = lut[i].red >> 8;
			unsigned char g = lut[i].green >> 8;
			unsigned char b = lut[i].blue >> 8;

			odev->funcs->cmap_write(odev, i, r, g, b);
		}
		break;
	default:
		drm_warn_once(dev, "Unsupported format %p4cc for gamma correction\n",
			      &format->format);
		break;
	}
}

/*
 * Modesetting
 */

struct ofdrm_crtc_state {
	struct drm_crtc_state base;

	/* Primary-plane format; required for color mgmt. */
	const struct drm_format_info *format;
};

static struct ofdrm_crtc_state *to_ofdrm_crtc_state(struct drm_crtc_state *base)
{
	return container_of(base, struct ofdrm_crtc_state, base);
}

static void ofdrm_crtc_state_destroy(struct ofdrm_crtc_state *ofdrm_crtc_state)
{
	__drm_atomic_helper_crtc_destroy_state(&ofdrm_crtc_state->base);
	kfree(ofdrm_crtc_state);
}

static const uint64_t ofdrm_primary_plane_format_modifiers[] = {
	DRM_FORMAT_MOD_LINEAR,
	DRM_FORMAT_MOD_INVALID
};

static int ofdrm_primary_plane_helper_atomic_check(struct drm_plane *plane,
						   struct drm_atomic_state *new_state)
{
	struct drm_device *dev = plane->dev;
	struct ofdrm_device *odev = ofdrm_device_of_dev(dev);
	struct drm_plane_state *new_plane_state = drm_atomic_get_new_plane_state(new_state, plane);
	struct drm_shadow_plane_state *new_shadow_plane_state =
		to_drm_shadow_plane_state(new_plane_state);
	struct drm_framebuffer *new_fb = new_plane_state->fb;
	struct drm_crtc *new_crtc = new_plane_state->crtc;
	struct drm_crtc_state *new_crtc_state = NULL;
	struct ofdrm_crtc_state *new_ofdrm_crtc_state;
	int ret;

	if (new_crtc)
		new_crtc_state = drm_atomic_get_new_crtc_state(new_state, new_plane_state->crtc);

	ret = drm_atomic_helper_check_plane_state(new_plane_state, new_crtc_state,
						  DRM_PLANE_NO_SCALING,
						  DRM_PLANE_NO_SCALING,
						  false, false);
	if (ret)
		return ret;
	else if (!new_plane_state->visible)
		return 0;

	if (new_fb->format != odev->format) {
		void *buf;

		/* format conversion necessary; reserve buffer */
		buf = drm_format_conv_state_reserve(&new_shadow_plane_state->fmtcnv_state,
						    odev->pitch, GFP_KERNEL);
		if (!buf)
			return -ENOMEM;
	}

	new_crtc_state = drm_atomic_get_new_crtc_state(new_state, new_plane_state->crtc);

	new_ofdrm_crtc_state = to_ofdrm_crtc_state(new_crtc_state);
	new_ofdrm_crtc_state->format = new_fb->format;

	return 0;
}

/* --------------------------------------------------------------------- */
/*
 * Puente de scanout del HDX. En el HDX el framebuffer de firmware (0x0F800000,
 * al que ofdrm ya hace blit) NO es lo que la FPGA escanea a la pantalla: la
 * FPGA muestra su propio buffer (BAR2, p.ej. 0x70000000).  Ese buffer lo
 * llena el motor eLo DMA del SoC (IMMR+0x8100), que es lo que hace el driver
 * del vendor (ipc.ko, fb_write: una cadena de descriptores con el origen en
 * la DDR y el destino en 0x70000000; ver
 * docs/hdx-fisico/catalogo/03-framebuffer-dma-scanout.md §6 y §7).
 *
 * Hay dos caminos:
 *
 *   - el de la CPU (memcpy_toio): el que se usa para el framebuffer de
 *     firmware (el texto de la consola), donde el contenido no es
 *     direccionable por DMA;
 *
 *   - el del DMA: cuando el frame es un objeto GEM con memoria contigua
 *     (un dma-buf importado o un buffer CMA del driver), el motor eLo DMA
 *     lo lleva a la memoria de la FPGA y los pixeles NO pasan por la CPU.
 *
 * scanout_osd=0 (default) desactiva el puente (comportamiento OF estandar);
 * se activa con el param (BAR2 fisico del equipo).
 */
static unsigned long scanout_osd;
module_param(scanout_osd, ulong, 0444);
MODULE_PARM_DESC(scanout_osd, "phys del BAR de la ventana OSD de la FPGA (BAR2, ej 0x70000000); 0 = desactivado");

static unsigned long scanout_osd1;
module_param(scanout_osd1, ulong, 0444);
MODULE_PARM_DESC(scanout_osd1, "phys del BAR de la ventana OSD1 de la FPGA (fuente SEC, BAR3, ej 0x71000000); 0 = desactivado");

static unsigned long fpga_ctrl = 0x7cb00000;
module_param(fpga_ctrl, ulong, 0444);
MODULE_PARM_DESC(fpga_ctrl, "phys del BAR0 de regs de control de la ControlFPGA");

static unsigned long osd_base = 0x6000000;
module_param(osd_base, ulong, 0444);
MODULE_PARM_DESC(osd_base, "dir base del OSD en el espacio de la FPGA");

static unsigned int osd_stride;
module_param(osd_stride, uint, 0444);
MODULE_PARM_DESC(osd_stride, "bytes por línea del OSD de la FPGA; 0 = usar el pitch del fb");

static unsigned long fpga_rw_bar = 0x7cc00000;
module_param(fpga_rw_bar, ulong, 0444);
MODULE_PARM_DESC(fpga_rw_bar, "phys del BAR1 de la ControlFPGA (comm regs del escalador 9450); 0 = sin escalador");

/*
 * El logo de Polycom que se ve al encender en los dos DVI es el "background"
 * de cada Gennum 9450, que lo saca de su propia flash (catálogo 20 §7).
 * vhad.ko lo apaga con TurnOffBackground = 0x11d [0x10, 0]
 * (re/out/vhad.c:757).  Con scaler_bg_off el driver lo manda a los dos 9450
 * al tomar la pantalla (probe) y después de cada SetMode, así se ve la
 * consola (la bandera) y no el logo.  En vivo: "background off|on" en
 * /dev/hdxvideo.  Apagado por defecto hasta probarlo en el equipo.
 */
static bool scaler_bg_off;
module_param(scaler_bg_off, bool, 0444);
MODULE_PARM_DESC(scaler_bg_off, "apagar el background (logo de fabrica) de los dos 9450 al tomar la pantalla y tras cada SetMode");

/*
 * Contadores del scanout: dicen cuantos bytes de video movio la CPU y
 * cuantos movio el motor eLo DMA.  Se leen en
 * /sys/module/ofdrm/parameters/{scanout_cpu_bytes,scanout_dma_bytes}.
 */
static unsigned long scanout_cpu_bytes;
module_param_named(scanout_cpu_bytes, scanout_cpu_bytes, ulong, 0444);
MODULE_PARM_DESC(scanout_cpu_bytes, "bytes de video copiados por la CPU a la memoria de la FPGA");

static unsigned long scanout_dma_bytes;
module_param_named(scanout_dma_bytes, scanout_dma_bytes, ulong, 0444);
MODULE_PARM_DESC(scanout_dma_bytes, "bytes de video movidos por el motor eLo DMA a la memoria de la FPGA");

static unsigned int scanout_dma_frames;
module_param_named(scanout_dma_frames, scanout_dma_frames, uint, 0444);
MODULE_PARM_DESC(scanout_dma_frames, "frames enviados a la memoria de la FPGA por DMA");

/*
 * Los bytes que el motor peer-to-peer (el puente 104c:9065) ha dejado en
 * la ventana de la FPGA.  El DRM no los copia: sólo los cuenta para poder
 * decir quantos bytes de video han llegado a la pantalla sin pasar por la
 * CPU.  Se leen en /sys/module/ofdrm/parameters/scanout_p2p_bytes.
 */
static unsigned long scanout_p2p_bytes;
module_param_named(scanout_p2p_bytes, scanout_p2p_bytes, ulong, 0444);
MODULE_PARM_DESC(scanout_p2p_bytes, "bytes de video que el motor peer-to-peer ha escrito en la FPGA");

static unsigned int scanout_p2p_frames;
module_param_named(scanout_p2p_frames, scanout_p2p_frames, uint, 0444);
MODULE_PARM_DESC(scanout_p2p_frames, "frames de video entregados por el motor peer-to-peer");

/* El buffer intermedio (fb de firmware o el de RAM con caché) para leerlo. */
static const void *ofdrm_staging_ptr(const struct ofdrm_device *odev)
{
	return odev->screen_base.is_iomem ?
	       (const void __force *)odev->screen_base.vaddr_iomem :
	       odev->screen_base.vaddr;
}

/*
 * El staging por fuente, fila a fila (ver row_owner en ofdrm_device).
 * Todo con hsi_lock.
 */
#define OFDRM_ROW_NONE	0xff

static void ofdrm_rows_set(struct ofdrm_device *odev, int y0, int y1, u8 owner)
{
	y0 = max(y0, 0);
	y1 = min_t(int, y1, odev->stg_rows);
	if (y1 > y0)
		memset(odev->row_owner + y0, owner, y1 - y0);
}

static bool ofdrm_rows_owned(const struct ofdrm_device *odev, int y0, int y1, u8 owner)
{
	y0 = max(y0, 0);
	y1 = min_t(int, y1, odev->stg_rows);
	for (; y0 < y1; y0++)
		if (odev->row_owner[y0] != owner)
			return false;
	return true;
}

/* Las filas de la fuente dejan de valer (el staging ya no tiene su imagen). */
static void ofdrm_rows_drop(struct ofdrm_device *odev, u8 owner)
{
	unsigned int y;

	for (y = 0; y < odev->stg_rows; y++)
		if (odev->row_owner[y] == owner)
			odev->row_owner[y] = OFDRM_ROW_NONE;
}

/* Registros de control HSI dentro de BAR0+0xa000: OSD0 ctrl = +2 words. */
#define HSI_CTRL_OFF	0xa000
#define HSI_OSD0_CTRL	0x08		/* gpHSIControlMaster[2] */
#define HSI_OSD1_CTRL	0x0c

/* El registro de pagina de la ventana OSD de una fuente (OSD0 / OSD1). */
static void __iomem *ofdrm_hsi_page_reg(struct ofdrm_device *odev,
					const struct ofdrm_source *src)
{
	return odev->fpga_ctrl + (src->index ? HSI_OSD1_CTRL : HSI_OSD0_CTRL);
}

/*
 * SetHSIPage: mapea la ventana de 8 MB del BAR OSD de la fuente a la
 * dirección 'addr' del espacio OSD de la FPGA, escribiendo el descriptor de
 * página (byte-swapeado) en su registro de control (gpHSIControlOSD0 u
 * OSD1).  Igual que vhad.ko.  Se llama con hsi_lock tomado.
 */
static void ofdrm_set_hsi_page(struct ofdrm_device *odev,
			       const struct ofdrm_source *src, u32 addr)
{
	u32 u = (((addr >> 1) & 0x7fc00000) + (u32)osd_base) | 7;
	u32 pv;

	lockdep_assert_held(&odev->hsi_lock);

	if (u > 0x8ffffff)
		u += 0xfd000000;
	pv = ((u & 0xfffffffe) << 24) + (u >> 24) + ((u >> 8) & 0xff00);
	out_be32(ofdrm_hsi_page_reg(odev, src), pv);
}

/*
 * Deja el registro de pagina de la fuente como estaba en reposo (lo que
 * dejo el firmware).  No es indiferente: con el OSD1ctrl distinto de 0 el
 * OSD1 tapa la imagen de la fuente MAIN (medido en el HDX real).
 */
static void ofdrm_restore_hsi_page(struct ofdrm_device *odev,
				   const struct ofdrm_source *src)
{
	lockdep_assert_held(&odev->hsi_lock);
	out_be32(ofdrm_hsi_page_reg(odev, src), odev->hsi_page_idle[src->index]);
}

/*
 * Scanout del HDX: la FPGA NO escanea el fb de firmware en DDR. El display se
 * pinta copiando (por CPU) el fb al OSD de la FPGA, a través de una ventana de
 * 8 MB en el BAR2 que se pagina con SetHSIPage (como vhad.ko HSILoadSprite).
 * No se usa DMA (el BAR es write-only para el CPU y no snoopable para el DMA).
 * Copia las filas [y0,y1) del fb de firmware (screen_base) al OSD.
 */
/*
 * Copia la imagen del fb de firmware al OSD de la FPGA, girada.
 *
 * El HDX NO tiene hardware de rotacion (ni el firmware la tenia), asi que la
 * rotacion se aplica aqui, por software, al escribir el OSD.  Con 90/270 el
 * OSD pasa a tener la geometria transpuesta (ancho y alto intercambiados).
 *
 *   0°:   dest(x,y) = src(x,y)
 *   90°:  dest(x,y) = src(w-1-y, x)      (antihorario)
 *   180°: dest(x,y) = src(w-1-x, h-1-y)
 *   270°: dest(x,y) = src(y, h-1-x)      (antihorario)
 */
/* La segunda zona del OSD empieza en esta fila (la primera ocupa hasta 1080). */
#define OFDRM_OSD_FLIP_ROWS	1100

static void ofdrm_osd_flip(struct ofdrm_device *odev, struct ofdrm_source *src,
			   unsigned int buf);
static void ofdrm_osd_front0(struct ofdrm_device *odev, struct ofdrm_source *src);

static void ofdrm_scanout_hsi_rot(struct ofdrm_device *odev,
				  struct ofdrm_source *osrc,
				  unsigned int rot, unsigned int w,
				  unsigned int h, unsigned int bpp)
{
	unsigned int dw = (rot & 1) ? h : w;	/* ancho del OSD girado */
	unsigned int dh = (rot & 1) ? w : h;	/* alto del OSD girado */
	/* el 9450 lee el OSD con el pitch del fb (1920 px), como el camino sin girar */
	unsigned int stride = osd_stride ? osd_stride : odev->pitch;
	const void __iomem *src = (const void __iomem __force *)ofdrm_staging_ptr(odev);
	void __iomem *osd = osrc->osd;
	unsigned int fb_pitch = odev->pitch;
	u8 *rowbuf;
	unsigned int dy;

	lockdep_assert_held(&odev->hsi_lock);
	ofdrm_osd_front0(odev, osrc);

	if (!osd || !odev->fpga_ctrl)
		return;

	rowbuf = kmalloc(stride, GFP_KERNEL);
	if (!rowbuf)
		return;

	for (dy = 0; dy < dh; dy++) {
		unsigned int dx;
		u32 osd_addr = (u32)osd_base + dy * stride;

		for (dx = 0; dx < dw; dx++) {
			unsigned int sx, sy;

			switch (rot) {
			case 1:	/* 90° antihorario */
				sx = w - 1 - dy;
				sy = dx;
				break;
			case 2:	/* 180° */
				sx = w - 1 - dx;
				sy = h - 1 - dy;
				break;
			case 3:	/* 270° antihorario */
				sx = dy;
				sy = h - 1 - dx;
				break;
			default:	/* 0° */
				sx = dx;
				sy = dy;
				break;
			}
			memcpy(rowbuf + dx * bpp,
			       (const u8 *)src + sy * fb_pitch + sx * bpp, bpp);
		}

		ofdrm_set_hsi_page(odev, osrc, osd_addr);
		memcpy_toio(osd + (osd_addr & 0x7ffffc), rowbuf, dw * bpp);
	}

	kfree(rowbuf);
	/* restaurar la página al default (deja el reg en estado conocido) */
	ofdrm_restore_hsi_page(odev, osrc);
	scanout_cpu_bytes += (unsigned long)dw * dh * bpp;
	odev->cpu_bytes += (unsigned long)dw * dh * bpp;
}

/*
 * ---------------------------------------------------------------------
 * Scanout sin CPU: el motor eLo DMA del SoC (IMMR + 0x8100)
 * ---------------------------------------------------------------------
 *
 * La FPGA de control no escanea la DDR: escanea su propia memoria de video
 * (el BAR2, 0x70000000).  Esa memoria la llena el motor eLo DMA del SoC, que
 * es exactamente lo que hace el driver del vendor (ipc.ko, fb_write: una
 * cadena de descriptores de 32 B con el origen en la DDR y el destino en
 * 0x70000000; ver docs/hdx-fisico/catalogo/03-framebuffer-dma-scanout.md
 * §6.2 y §7).  En Linux el motor lo maneja el driver estandar de DMA
 * (linux/drivers/dma/fsldma.c, compatible "fsl,elo-dma"), que el arbol de
 * dispositivos ya declara (kerneltest/linux612/g3-fb.dts, dma@82a8).
 *
 * El destino es la direccion *de bus* del BAR de la FPGA: la ventana
 * PCILAW1 del SoC mapea el bus local 0x70000000 al espacio del PCI, asi que
 * la direccion del BAR es la misma que ve la CPU.
 */

/*
 * La memoria del origen: el frame tiene que estar backed por un objeto GEM
 * DMA con la memoria en una sola pieza fisicamente contigua (un buffer CMA
 * que crea el driver o un dma-buf importado por PRIME, que el helper de GEM
 * DMA solo acepta si es contiguo).  El eLo DMA no sabe de scatter-gather.
 *
 * La direccion es la dma_addr del objeto GEM DMA: la tabla de
 * dma_get_sgtable() NO esta mapeada (no tiene sg_dma_address), asi que de
 * ahi no se puede sacar.  Todos los objetos GEM de este driver son GEM DMA
 * (DRM_GEM_DMA_DRIVER_OPS_VMAP).
 *
 * Devuelve 0 y la direccion de DMA del origen (con el offset del plano 0).
 */
static int ofdrm_fb_dma_addr(struct drm_framebuffer *fb, dma_addr_t *addr)
{
	struct drm_gem_object *obj;
	struct drm_gem_dma_object *dma_obj;

	if (!fb || fb->format->num_planes != 1)
		return -EINVAL;

	obj = drm_gem_fb_get_obj(fb, 0);
	if (!obj)
		return -EINVAL;

	dma_obj = to_drm_gem_dma_obj(obj);
	if (!dma_obj->dma_addr)
		return -EINVAL;
	if (fb->offsets[0] + (size_t)fb->pitches[0] * fb->height > obj->size)
		return -EINVAL;

	*addr = dma_obj->dma_addr + fb->offsets[0];
	return 0;
}

/* El fin de la transferencia: el motor DMA avisa y se despierta la espera. */
static void ofdrm_dma_complete(void *param)
{
	struct completion *done = param;

	complete(done);
}

/* Una transferencia con el motor eLo DMA: la CPU solo la programa. */
static int ofdrm_dma_copy(struct ofdrm_device *odev, dma_addr_t src,
			  dma_addr_t dst, size_t len)
{
	struct dma_async_tx_descriptor *desc;
	dma_cookie_t cookie;
	int ret;

	/* una transferencia a la vez: la completion es una sola */
	lockdep_assert_held(&odev->hsi_lock);

	desc = dmaengine_prep_dma_memcpy(odev->scanout_chan, dst, src, len,
					  DMA_PREP_INTERRUPT);
	if (!desc)
		return -ENOMEM;

	reinit_completion(&odev->scanout_done);
	desc->callback = ofdrm_dma_complete;
	desc->callback_param = &odev->scanout_done;

	cookie = dmaengine_submit(desc);
	ret = dma_submit_error(cookie);
	if (ret)
		return ret;

	dma_async_issue_pending(odev->scanout_chan);

	if (!wait_for_completion_timeout(&odev->scanout_done,
					 msecs_to_jiffies(2000))) {
		/*
		 * El motor no termino: pararlo antes de volver, para que no
		 * siga escribiendo en la FPGA (ni llame al callback) cuando el
		 * llamante ya ha seguido por la CPU.
		 */
		dmaengine_terminate_sync(odev->scanout_chan);
		return -ETIMEDOUT;
	}

	return 0;
}

/*
 * Manda las filas [y0,y1) del frame a la memoria de video de la FPGA con el
 * motor eLo DMA.  Los pixeles no pasan por la CPU: esto es el camino que
 * cumple el requisito de "escribir directo en el buffer de la FPGA".
 *
 * El destino es la ventana de 8 MB del OSD de la fuente, con su registro de
 * pagina apuntando a osd_base, igual que en el camino de la CPU.  Se llama
 * con hsi_lock tomado.
 */
static int ofdrm_scanout_dma(struct ofdrm_device *odev,
			      struct ofdrm_source *src,
			      struct drm_framebuffer *fb,
			      unsigned int y0, unsigned int y1)
{
	dma_addr_t src_dma, dst_bus;
	unsigned int fb_pitch, osd_pitch, rowlen, y;
	size_t moved = 0;
	int ret;

	lockdep_assert_held(&odev->hsi_lock);
	ofdrm_osd_front0(odev, src);

	if (!odev->scanout_chan || !odev->fpga_ctrl)
		return -ENODEV;

	dst_bus = odev->osd_bus[src->index];
	if (!dst_bus)
		return -ENODEV;

	/*
	 * El motor copia los bytes tal cual: solo sirve si el fb ya esta en
	 * el formato del OSD.  Si no (p.ej. el XRGB8888 de fbcon, con el alfa
	 * en 0), el frame va por el blit de la CPU, que lo convierte.
	 */
	if (fb->format->format != odev->format->format)
		return -EINVAL;

	ret = ofdrm_fb_dma_addr(fb, &src_dma);
	if (ret)
		return ret;

	fb_pitch = fb->pitches[0];
	/* el stride del OSD es el del fb de firmware, no el del fb del cliente */
	osd_pitch = osd_stride ? osd_stride : odev->pitch;
	rowlen = min(fb_pitch, osd_pitch);

	/* la ventana de 8 MB tiene que alcanzar las filas que se mandan */
	if ((size_t)y1 * osd_pitch > 0x800000)
		return -E2BIG;

	/*
	 * Que el motor vea lo que la CPU escribio en el origen (en el 83xx
	 * el DMA es coherente y esto no hace nada; en un SoC sin coherencia
	 * vuelca la cache, como el flush_dcache_range() del driver del
	 * vendor).
	 */
	dma_sync_single_for_device(odev->dev.dev,
				   src_dma + (dma_addr_t)y0 * fb_pitch,
				   (size_t)(y1 - y0) * fb_pitch, DMA_TO_DEVICE);

	ofdrm_set_hsi_page(odev, src, (u32)osd_base);

	if (fb_pitch == osd_pitch) {
		/* las filas [y0,y1) son un bloque contiguo en las dos memorias */
		ret = ofdrm_dma_copy(odev, src_dma + (dma_addr_t)y0 * fb_pitch,
				     dst_bus + (dma_addr_t)y0 * osd_pitch,
				     (size_t)(y1 - y0) * osd_pitch);
		moved = ret ? 0 : (size_t)(y1 - y0) * osd_pitch;
	} else {
		ret = 0;
		for (y = y0; y < y1 && !ret; y++) {
			ret = ofdrm_dma_copy(odev,
					     src_dma + (dma_addr_t)y * fb_pitch,
					     dst_bus + (dma_addr_t)y * osd_pitch,
					     rowlen);
			if (!ret)
				moved += rowlen;
		}
	}

	ofdrm_restore_hsi_page(odev, src);

	if (ret)
		return ret;

	scanout_dma_bytes += moved;
	scanout_dma_frames++;

	return 0;
}

/*
 * Copia (con la CPU) las filas [y0,y1) de screen_base, donde se acaba de
 * componer el frame de la fuente "osrc", a la ventana OSD de esa fuente
 * (OSD0 para MAIN, OSD1 para SEC), paginando con su registro de pagina.  Se
 * llama con hsi_lock tomado.
 */
/*
 * Si ofdrm_scanout_hsi() usa el doble buffer del OSD para esta fuente (y por
 * lo tanto lleva también las filas del cuadro anterior, prev_y0..prev_y1).
 */
static bool ofdrm_osd_flips(const struct ofdrm_device *odev,
			    const struct ofdrm_source *osrc)
{
	unsigned int os = osd_stride ? osd_stride : odev->pitch;

	return os == odev->pitch && odev->fpga_rw && osrc->scaler_w;
}

/*
 * Las filas [*c0,*c1) que ofdrm_scanout_hsi() lleva al OSD para un cuadro
 * con las filas dañadas [y0,y1): con el doble buffer, también las del
 * cuadro anterior (la zona oculta va un cuadro atrasada), o todas si la
 * zona oculta no tiene el cuadro (full_flips).  El staging tiene que tener
 * todas esas filas de la fuente (ofdrm_blit_rows()).
 */
static void ofdrm_osd_span(const struct ofdrm_device *odev,
			   const struct ofdrm_source *osrc, int y0, int y1,
			   int *c0, int *c1)
{
	*c0 = y0;
	*c1 = y1;
	if (!ofdrm_osd_flips(odev, osrc))
		return;
	*c0 = min(*c0, osrc->prev_y0);
	*c1 = max(*c1, osrc->prev_y1);
	if (osrc->full_flips) {
		*c0 = 0;
		*c1 = max_t(int, *c1, odev->mode.vdisplay);
	}
}

/* La zona oculta (y la que se ve) no tienen el cuadro: los dos próximos cambios van enteros. */
static void ofdrm_osd_stale(struct ofdrm_source *osrc)
{
	osrc->full_flips = 2;
}

static void ofdrm_scanout_hsi(struct ofdrm_device *odev,
			      struct ofdrm_source *osrc, int y0, int y1)
{
	const void __iomem *src = (const void __iomem __force *)ofdrm_staging_ptr(odev);
	void __iomem *osd = osrc->osd;
	unsigned int fb_pitch = odev->pitch;
	unsigned int os = osd_stride ? osd_stride : fb_pitch;

	lockdep_assert_held(&odev->hsi_lock);

	if (!osd || !odev->fpga_ctrl)
		return;

	if (fb_pitch == os) {
		/*
		 * Caso rápido: el stride del OSD == pitch del fb => las filas
		 * [y0,y1) son UN bloque contiguo en memoria. Copiamos por chunks
		 * de página de 8 MB (típicamente uno solo: el frame entero entra
		 * en una página), con un set_page y un memcpy_toio por chunk, en
		 * vez de uno por fila.
		 */
		/*
		 * Doble buffer: se escriben en la zona oculta las filas de este
		 * cuadro y las del anterior (que la zona oculta todavia no tiene)
		 * y despues se le dice al 9450 que la muestre.
		 */
		bool flip = ofdrm_osd_flips(odev, osrc);
		unsigned int back = osrc->osd_front ^ 1;
		int c0 = y0, c1 = y1;
		u32 row0 = 0;
		u32 a, end;
		const void __iomem *s;
		bool dma;
		dma_addr_t sdma;

		if (flip) {
			ofdrm_osd_span(odev, osrc, y0, y1, &c0, &c1);
			osrc->prev_y0 = y0;
			osrc->prev_y1 = y1;
			row0 = back * OFDRM_OSD_FLIP_ROWS;
			if (osrc->full_flips)
				osrc->full_flips--;
		}
		a   = (u32)osd_base + (row0 + (u32)c0) * os;
		end = (u32)osd_base + (row0 + (u32)c1) * os;
		s = src + (u32)c0 * fb_pitch;
		/*
		 * Con el buffer intermedio en RAM, las filas las lleva el eLo
		 * DMA: la CPU sólo compuso en memoria con caché.
		 */
		dma = odev->staging && odev->scanout_chan && odev->osd_bus[osrc->index];
		sdma = odev->staging_dma + (dma_addr_t)c0 * fb_pitch;

		while (a < end) {
			u32 page_end = (a & ~0x7fffffu) + 0x800000;
			u32 chunk = min(end, page_end) - a;

			ofdrm_set_hsi_page(odev, osrc, a);
			if (dma && !ofdrm_dma_copy(odev, sdma,
						   odev->osd_bus[osrc->index] + (a & 0x7ffffc),
						   chunk)) {
				scanout_dma_bytes += chunk;
			} else {
				dma = false;
				memcpy_toio(osd + (a & 0x7ffffc),
					    (const void __force *)s, chunk);
				scanout_cpu_bytes += chunk;
				odev->cpu_bytes += chunk;
			}
			s += chunk;
			sdma += chunk;
			a += chunk;
		}
		ofdrm_restore_hsi_page(odev, osrc);
		if (flip)
			ofdrm_osd_flip(odev, osrc, back);
		return;
	} else {
		/* stride distinto: copia por fila (lento, caso general) */
		unsigned int rowlen = min(fb_pitch, os);
		int y;

		for (y = y0; y < y1; y++) {
			u32 osd_addr = (u32)osd_base + y * os;

			ofdrm_set_hsi_page(odev, osrc, osd_addr);
			memcpy_toio(osd + (osd_addr & 0x7ffffc),
				    (const void __force *)(src + y * fb_pitch), rowlen);
		}
	}
	/* restaurar la página al default (deja el reg en estado conocido) */
	ofdrm_restore_hsi_page(odev, osrc);
	scanout_cpu_bytes += (unsigned long)(y1 - y0) * min(fb_pitch, os);
	odev->cpu_bytes += (unsigned long)(y1 - y0) * min(fb_pitch, os);
}

/*
 * Escalador/generador de timing de salida Gennum 9450 (dos: #0 -> OSD0,
 * #1 -> OSD1).  Se habla por paquetes HSI en los comm regs del BAR1
 * (fpga_rw). El 9450 define la resolución de salida: sin programarlo, el OSD
 * se ve como un rectángulo chico. Protocolo idéntico a vhad.ko Send9450Cmd
 * (ver memoria fpga-scaler-9450).  El segundo canal repite los mismos
 * registros +0x100 (ver qemu/hw/ppc/hsi-9450.c).
 */
#define HSI_9450_MASTER_TOP	0xfc		/* byte offsets en BAR1, 9450 #0 */
#define HSI_9450_MASTER_CA	0xb4
#define HSI_9450_SLAVE_TOP	0x7c
#define HSI_9450_SLAVE_CA	0x34
#define HSI_9450_CHAN_STRIDE	0x100		/* el canal 1 esta en +0x100 */

/* Manda un paquete al 9450 del canal "ch" y devuelve el header (<0 en error). */
static int ofdrm_9450_cmd(struct ofdrm_device *odev, unsigned int ch, u16 op,
			  const u16 *pl, int len)
{
	void __iomem *mtop = odev->fpga_rw + HSI_9450_MASTER_TOP + ch * HSI_9450_CHAN_STRIDE;
	void __iomem *mca  = odev->fpga_rw + HSI_9450_MASTER_CA + ch * HSI_9450_CHAN_STRIDE;
	void __iomem *stop = odev->fpga_rw + HSI_9450_SLAVE_TOP + ch * HSI_9450_CHAN_STRIDE;
	void __iomem *sca  = odev->fpga_rw + HSI_9450_SLAVE_CA + ch * HSI_9450_CHAN_STRIDE;
	u16 hw[24];
	u16 sum = 0;
	int i, n, tries;
	void __iomem *p;
	u32 r;

	if (len < 0 || len + 2 > (int)ARRAY_SIZE(hw))
		return -EINVAL;
	hw[0] = ((u16)(len - 1) << 12) | op;		/* header: (len-1)<<12 | opcode */
	for (i = 0; i < len; i++)
		hw[1 + i] = pl[i];
	for (i = 0; i <= len; i++)
		sum += hw[i];
	hw[len + 1] = (u16)(-sum);			/* checksum negado */
	n = len + 2;

	for (tries = 10; tries; tries--) {		/* ack out respuesta vieja */
		out_be32(sca, 0);
		if (!(in_be32(sca) & 0x1000000))
			break;
	}
	p = mtop;					/* halfwords byte-swapped, descendente */
	for (i = 0; i < n; i++) {
		u16 v = hw[i];

		out_be32(p, ((u32)(v & 0xff00) << 8) | ((u32)(v & 0x00ff) << 24));
		p -= 4;
	}
	out_be32(mca, 0x1000000);			/* disparar */

	for (tries = 0; tries < 2000; tries++) {	/* esperar respuesta (~2s máx) */
		r = in_be32(sca);
		if (((((r >> 8) & 0xff00) + (r >> 24)) & 0xffff) == 0xffff)
			return -EIO;
		if (r & 0x1000000)
			break;
		usleep_range(900, 1100);
	}
	if (!(in_be32(sca) & 0x1000000))
		return -ETIMEDOUT;
	r = in_be32(stop);
	return (((r >> 24) & 0xff) | ((r >> 8) & 0xff00)) & 0xffff;
}

/*
 * El "background" del 9450 "ch" (el logo de fábrica de su flash, catálogo
 * 20 §7): 0x11d [0x10, on].  Apagarlo es TurnOffBackground de vhad.ko
 * (re/out/vhad.c:757); "on" = 1 es por simetría con las otras sub-órdenes
 * del 0x11d ([0x14, on], [1, on]): no está en vhad.ko.
 */
#define HSI_9450_BACKGROUND	0x10	/* 0x11d [0x10, on] */

static int ofdrm_9450_background(struct ofdrm_device *odev, unsigned int ch, bool on)
{
	u16 bg[2] = { HSI_9450_BACKGROUND, on };

	if (!odev->fpga_rw)
		return -ENODEV;
	return ofdrm_9450_cmd(odev, ch, 0x11d, bg, 2);
}

/* Tabla modo->código 9450 (col1 de vidmodetable de vhad.ko), resolución exacta. */
static u16 ofdrm_9450_mode_code(unsigned int w, unsigned int h)
{
	static const struct { u16 w, h, code; } tab[] = {
		{  640,  480, 0x28 }, {  720,  480, 0x08 }, {  800,  600, 0x2d },
		{ 1024,  768, 0x31 }, { 1280,  720, 0x0b }, { 1280,  960, 0x38 },
		{ 1280, 1024, 0x3a }, { 1680, 1050, 0x43 }, { 1600, 1200, 0x47 },
		{ 1920, 1080, 0x19 },
	};
	int i;

	for (i = 0; i < (int)ARRAY_SIZE(tab); i++)
		if (tab[i].w == w && tab[i].h == h)
			return tab[i].code;
	return 0;
}

/*
 * Programa el 9450 de una fuente para que su salida sea w x h (resolución del
 * monitor por EDID). SetFrameBuffer (ancho activo = w, stride fijo 1920 en el
 * buffer), SetMode (código de la tabla) y OutCFree (clock libre, modos VESA).
 * Idempotente por (w,h).
 */
static void ofdrm_set_scaler(struct ofdrm_source *src, unsigned int w,
			     unsigned int h)
{
	struct ofdrm_device *odev = src->odev;
	u16 code = ofdrm_9450_mode_code(w, h);
	/* [ancho activo, fb_h=1080, h_off, v_off]: v_off = la zona del OSD que se ve */
	u16 fb[4]   = { (u16)w, 0x438, 0, (u16)(src->osd_front * OFDRM_OSD_FLIP_ROWS) };
	u16 mode[2] = { 1, code };
	u16 cfree[8] = { 0, 0, 0, 0, 0, 0, 0xfcc0, 0x19b };
	int r;

	if (!odev->fpga_rw || !code)
		return;
	if (src->scaler_w == w && src->scaler_h == h)	/* ya programado */
		return;

	r = ofdrm_9450_cmd(odev, src->index, 0x104, fb, 4);	/* SetFrameBuffer */
	if (r < 0)
		goto fail;
	ofdrm_9450_cmd(odev, src->index, 0x406, mode, 2);	/* SetMode */
	ofdrm_9450_cmd(odev, src->index, 0x51d, cfree, 8);	/* OutCFree x2 */
	ofdrm_9450_cmd(odev, src->index, 0x51d, cfree, 8);
	src->scaler_w = w;
	src->scaler_h = h;
	src->win_valid = false;		/* el SetMode puede haberla movido */
	odev->n_setmode++;
	ofdrm_osd_stale(src);		/* otro ancho activo: las zonas, enteras */
	/* por si el SetMode vuelve a prender el background */
	if (odev->bg_state >= 0)
		ofdrm_9450_background(odev, src->index, odev->bg_state);
	drm_info(&odev->dev, "escalador 9450 #%u: salida %ux%u (code 0x%x)\n",
		 src->index, w, h, code);
	return;
fail:
	drm_warn(&odev->dev, "escalador 9450 #%u: no responde (r=%d); dejo el modo por defecto\n",
		 src->index, r);
}

/* Muestra la zona "buf" del OSD de la fuente: SetFrameBuffer con su v_off. */
static void ofdrm_osd_flip(struct ofdrm_device *odev, struct ofdrm_source *src,
			   unsigned int buf)
{
	u16 fb[4] = { (u16)src->scaler_w, 0x438, 0, (u16)(buf * OFDRM_OSD_FLIP_ROWS) };

	if (!odev->fpga_rw || !src->scaler_w)
		return;
	if (ofdrm_9450_cmd(odev, src->index, 0x104, fb, 4) >= 0)
		src->osd_front = buf;
}

/*
 * Los caminos que escriben el OSD sin doble buffer (rotacion, DMA directo
 * del GEM) escriben en la zona 0: se muestra esa, y el proximo cuadro con
 * doble buffer reescribe la zona oculta entera.
 */
static void ofdrm_osd_front0(struct ofdrm_device *odev, struct ofdrm_source *src)
{
	if (src->osd_front)
		ofdrm_osd_flip(odev, src, 0);
	src->prev_y0 = 0;
	src->prev_y1 = odev->mode.vdisplay;
}

/*
 * BGRX8888 -> ARGB8888 (alfa 0xff).  Es el XRGB8888 en el orden de bytes
 * del host big-endian, el que usa fbdev con quirk_addfb_prefer_host_byte_order,
 * y drm_fb_blit() no lo convierte: en memoria x,R,G,B -> B,G,R,A.
 */
static void ofdrm_bgrx8888_to_argb8888(struct iosys_map *dst, unsigned int dst_pitch,
				       const struct iosys_map *src,
				       const struct drm_framebuffer *fb,
				       const struct drm_rect *clip,
				       struct drm_format_conv_state *state)
{
	unsigned int w = drm_rect_width(clip), y, x;
	size_t len = w * sizeof(u32);
	const u8 *sline = src->vaddr + clip->y1 * fb->pitches[0] + clip->x1 * 4;
	__le32 *buf = drm_format_conv_state_reserve(state, len, GFP_KERNEL);
	struct iosys_map d = *dst;

	if (!buf)
		return;

	for (y = clip->y1; y < clip->y2; y++) {
		const __le32 *sp = (const __le32 *)sline;

		for (x = 0; x < w; x++)
			buf[x] = cpu_to_le32(swab32(le32_to_cpu(sp[x])) | 0xff000000);
		iosys_map_memcpy_to(&d, 0, buf, len);
		iosys_map_incr(&d, dst_pitch);
		sline += fb->pitches[0];
	}
}

/*
 * Compone el rectangulo "damage" del plano en el fb de firmware
 * (screen_base) y amplia [*y0, *y1) con las filas tocadas.  Con hsi_lock.
 */
static void ofdrm_blit_band(struct ofdrm_device *odev,
			    struct drm_plane_state *plane_state,
			    const struct drm_rect *damage, int *y0, int *y1)
{
	struct drm_shadow_plane_state *shadow_plane_state =
		to_drm_shadow_plane_state(plane_state);
	const struct drm_format_info *dst_format = odev->format;
	unsigned int dst_pitch = odev->pitch;
	struct iosys_map dst = odev->screen_base;
	struct drm_rect dst_clip = plane_state->dst;

	lockdep_assert_held(&odev->hsi_lock);

	if (!drm_rect_intersect(&dst_clip, damage))
		return;

	iosys_map_incr(&dst, drm_fb_clip_offset(dst_pitch, dst_format, &dst_clip));
	if (plane_state->fb->format->format == DRM_FORMAT_BGRX8888 &&
	    dst_format->format == DRM_FORMAT_ARGB8888)
		ofdrm_bgrx8888_to_argb8888(&dst, dst_pitch, shadow_plane_state->data,
					   plane_state->fb, damage,
					   &shadow_plane_state->fmtcnv_state);
	else
		drm_fb_blit(&dst, &dst_pitch, dst_format->format, shadow_plane_state->data,
			    plane_state->fb, damage, &shadow_plane_state->fmtcnv_state);

	if (dst_clip.y1 < *y0)
		*y0 = dst_clip.y1;
	if (dst_clip.y2 > *y1)
		*y1 = dst_clip.y2;
}

/* Lo mismo, de a OFDRM_BLIT_ROWS filas y cediendo la CPU entre medio. */
static void ofdrm_blit_damage(struct ofdrm_device *odev,
			      struct drm_plane_state *plane_state,
			      const struct drm_rect *damage, int *y0, int *y1)
{
	struct drm_rect band = *damage;

	for (band.y1 = damage->y1; band.y1 < damage->y2; band.y1 = band.y2) {
		band.y2 = min(band.y1 + OFDRM_BLIT_ROWS, damage->y2);
		ofdrm_blit_band(odev, plane_state, &band, y0, y1);
		cond_resched();
	}
}

/*
 * Compone enteras (todo el ancho del plano) las filas [y0,y1) del staging
 * que no son de la fuente "owner", y las marca suyas.  Las coordenadas del
 * fb y las del staging coinciden (el plano empieza en 0,0; igual que en
 * ofdrm_blit_damage()).  Con hsi_lock.
 */
static void ofdrm_blit_rows(struct ofdrm_device *odev,
			    struct drm_plane_state *plane_state,
			    u8 owner, int y0, int y1)
{
	struct drm_rect full = drm_plane_state_src(plane_state);
	int x0 = full.x1 >> 16, w = drm_rect_width(&full) >> 16;
	int d0 = INT_MAX, d1 = 0;	/* no se usan: las filas las elige el que llama */
	int y, e;

	y0 = max(y0, plane_state->dst.y1);
	y1 = min(y1, plane_state->dst.y2);
	y1 = min_t(int, y1, odev->stg_rows);
	for (y = max(y0, 0); y < y1; y = e) {
		struct drm_rect r;

		if (odev->row_owner[y] == owner) {
			e = y + 1;
			continue;
		}
		for (e = y + 1; e < y1 && odev->row_owner[e] != owner; e++)
			;
		drm_rect_init(&r, x0, y, w, e - y);
		ofdrm_blit_damage(odev, plane_state, &r, &d0, &d1);
		ofdrm_rows_set(odev, y, e, owner);
	}
}

static void ofdrm_primary_plane_helper_atomic_update(struct drm_plane *plane,
						     struct drm_atomic_state *state)
{
	struct drm_device *dev = plane->dev;
	struct ofdrm_device *odev = ofdrm_device_of_dev(dev);
	struct drm_plane_state *plane_state = drm_atomic_get_new_plane_state(state, plane);
	struct drm_plane_state *old_plane_state = drm_atomic_get_old_plane_state(state, plane);
	struct ofdrm_source *src = to_ofdrm_source_plane(plane);
	struct drm_framebuffer *fb = plane_state->fb;
	struct drm_atomic_helper_damage_iter iter;
	struct drm_rect damage;
	int ret, idx;
	int y0 = INT_MAX, y1 = 0;	/* rango de filas tocadas (para el OSD) */

	ret = drm_gem_fb_begin_cpu_access(fb, DMA_FROM_DEVICE);
	if (ret)
		return;

	if (!drm_dev_enter(dev, &idx))
		goto out_drm_gem_fb_end_cpu_access;

	/*
	 * Camino peer-to-peer: el motor par (el puente 104c:9065) escribe
	 * directamente en la ventana de la FPGA, asi que el DRM no copia nada
	 * (ni por CPU ni por DMA): el contenido de la ventana no es suyo.
	 * El DRM solo mantiene el timing (el modo del 9450) y da la direccion
	 * de la ventana al driver del puente (ioctl HDX_SCANOUT_P2P).
	 */
	if (src->p2p) {
		scanout_p2p_bytes += (unsigned long)fb->pitches[0] * fb->height;
		scanout_p2p_frames++;
		goto out_drm_dev_exit;
	}

	/*
	 * Todo lo que sigue usa el buffer intermedio (screen_base), las
	 * ventanas OSD y sus registros de pagina, que son de las dos fuentes:
	 * un commit no bloqueante de cada CRTC puede llegar aqui a la vez.
	 */
	mutex_lock(&odev->hsi_lock);

	/*
	 * Camino sin CPU: si el frame esta backed por un objeto GEM con
	 * memoria contigua (un dma-buf importado por PRIME o un buffer CMA
	 * del driver), el motor eLo DMA lo lleva a la memoria de video de la
	 * FPGA y los pixeles NO pasan por la CPU (no hay ni blit al fb de
	 * firmware ni memcpy_toio).
	 *
	 * Solo con la rotacion 0: el HDX no tiene hardware de rotacion, y
	 * girar es una operacion de la CPU.  (DRM_MODE_ROTATE_0 es un bit de
	 * DRM_MODE_ROTATE_MASK, asi que hay que compararlo, no negarlo.)
	 */
	if (scanout_osd && odev->scanout_chan &&
	    fb->format->format == odev->format->format &&
	    (plane_state->rotation & DRM_MODE_ROTATE_MASK) == DRM_MODE_ROTATE_0 &&
	    !plane_state->src_x && !plane_state->src_y) {
		ret = ofdrm_scanout_dma(odev, src, fb, 0, fb->height);
		if (!ret) {
			/* el staging no tiene este cuadro */
			ofdrm_rows_drop(odev, src->index);
			goto out_unlock;
		}
		pr_warn_ratelimited("scanout por DMA fallo (%d); sigo por la CPU\n",
				    ret);
	}

	if ((plane_state->rotation & DRM_MODE_ROTATE_MASK) != DRM_MODE_ROTATE_0) {
		/*
		 * Girado se reescribe el OSD entero desde el staging: tiene
		 * que tener el plano entero de esta fuente.
		 */
		if (!ofdrm_rows_owned(odev, plane_state->dst.y1,
				      plane_state->dst.y2, src->index)) {
			struct drm_rect full = drm_plane_state_src(plane_state);

			drm_rect_init(&damage, full.x1 >> 16, full.y1 >> 16,
				      drm_rect_width(&full) >> 16,
				      drm_rect_height(&full) >> 16);
			ofdrm_blit_damage(odev, plane_state, &damage, &y0, &y1);
			ofdrm_rows_set(odev, plane_state->dst.y1,
				       plane_state->dst.y2, src->index);
		} else {
			drm_atomic_helper_damage_iter_init(&iter, old_plane_state,
							   plane_state);
			drm_atomic_for_each_plane_damage(&iter, &damage)
				ofdrm_blit_damage(odev, plane_state, &damage,
						  &y0, &y1);
		}
	} else {
		/*
		 * El staging por fuente (row_owner): primero las filas dañadas,
		 * después las que ofdrm_scanout_hsi() va a llevar al OSD (las
		 * dañadas y, con el doble buffer, las del cuadro anterior, todo
		 * el rango entre medio).  Las que hoy son de la otra fuente se
		 * componen enteras; en las que ya son de esta basta el daño.
		 */
		int d0 = INT_MAX, d1 = 0, n0, n1;

		/*
		 * Otro fb en el plano (otro dueño del DRM, el mixer que vuelve,
		 * fbcon): las zonas del OSD tienen el anterior, van enteras.
		 */
		if (!old_plane_state || old_plane_state->fb != fb)
			ofdrm_osd_stale(src);

		drm_atomic_helper_damage_iter_init(&iter, old_plane_state,
						   plane_state);
		drm_atomic_for_each_plane_damage(&iter, &damage) {
			struct drm_rect c = plane_state->dst;

			if (drm_rect_intersect(&c, &damage)) {
				d0 = min(d0, c.y1);
				d1 = max(d1, c.y2);
			}
		}
		if (d1 > d0) {
			n0 = d0;
			n1 = d1;
			if (scanout_osd && !odev->osd_hidden[src->index])
				ofdrm_osd_span(odev, src, d0, d1, &n0, &n1);
			ofdrm_blit_rows(odev, plane_state, src->index, n0, n1);

			drm_atomic_helper_damage_iter_init(&iter, old_plane_state,
							   plane_state);
			drm_atomic_for_each_plane_damage(&iter, &damage)
				ofdrm_blit_damage(odev, plane_state, &damage,
						  &y0, &y1);
		}
	}

	/*
	 * Puente de scanout: empujar las filas que cambiaron al OSD de la
	 * FPGA de esta fuente. Sin scanout_osd esto es un no-op.
	 *
	 * Con rotacion (la propiedad estandar "rotation" del plano) no se
	 * puede copiar solo las filas dañadas: hay que reescribir la imagen
	 * entera, girada.
	 */
	/* con la ruta "video" el OSD de esta fuente queda transparente */
	if (scanout_osd && y1 > y0 && !odev->osd_hidden[src->index]) {
		unsigned int rot = plane_state->rotation & DRM_MODE_ROTATE_MASK;
		/*
		 * Girado se gira el plano (el modo del monitor), no el fb de
		 * firmware entero: con 1920x1080 un monitor de 1280x1024 veía
		 * columnas y filas del staging fuera de su plano (de la otra
		 * fuente) y la imagen corrida.
		 */
		unsigned int rw = drm_rect_width(&plane_state->dst);
		unsigned int rh = drm_rect_height(&plane_state->dst);

		switch (rot) {
		case DRM_MODE_ROTATE_0:
			ofdrm_scanout_hsi(odev, src, y0, y1);
			break;
		case DRM_MODE_ROTATE_90:
			ofdrm_scanout_hsi_rot(odev, src, 1, rw, rh,
					      odev->format->cpp[0]);
			break;
		case DRM_MODE_ROTATE_180:
			ofdrm_scanout_hsi_rot(odev, src, 2, rw, rh,
					      odev->format->cpp[0]);
			break;
		case DRM_MODE_ROTATE_270:
			ofdrm_scanout_hsi_rot(odev, src, 3, rw, rh,
					      odev->format->cpp[0]);
			break;
		}
	}

out_unlock:
	mutex_unlock(&odev->hsi_lock);
out_drm_dev_exit:
	drm_dev_exit(idx);
out_drm_gem_fb_end_cpu_access:
	drm_gem_fb_end_cpu_access(fb, DMA_FROM_DEVICE);
}

static void ofdrm_primary_plane_helper_atomic_disable(struct drm_plane *plane,
						      struct drm_atomic_state *state)
{
	struct drm_device *dev = plane->dev;
	struct ofdrm_device *odev = ofdrm_device_of_dev(dev);
	struct iosys_map dst = odev->screen_base;
	struct drm_plane_state *plane_state = drm_atomic_get_new_plane_state(state, plane);
	unsigned int dst_pitch = odev->pitch;
	const struct drm_format_info *dst_format = odev->format;
	struct drm_rect dst_clip;
	unsigned long lines, linepixels, i;
	int idx;

	drm_rect_init(&dst_clip,
		      plane_state->src_x >> 16, plane_state->src_y >> 16,
		      plane_state->src_w >> 16, plane_state->src_h >> 16);

	lines = drm_rect_height(&dst_clip);
	linepixels = drm_rect_width(&dst_clip);

	if (!drm_dev_enter(dev, &idx))
		return;

	/* Clear buffer to black if disabled */
	mutex_lock(&odev->hsi_lock);
	iosys_map_incr(&dst, drm_fb_clip_offset(dst_pitch, dst_format, &dst_clip));
	for (i = 0; i < lines; ++i) {
		iosys_map_memset(&dst, 0, 0, linepixels * dst_format->cpp[0]);
		iosys_map_incr(&dst, dst_pitch);
		if (i % OFDRM_BLIT_ROWS == OFDRM_BLIT_ROWS - 1)
			cond_resched();
	}
	/*
	 * Esas filas ya no tienen la imagen de ninguna fuente (las de la
	 * otra tampoco: quedaron en negro), y lo que quede de esta tampoco
	 * sirve para el próximo cuadro.
	 */
	ofdrm_rows_set(odev, dst_clip.y1, dst_clip.y2, OFDRM_ROW_NONE);
	ofdrm_rows_drop(odev, to_ofdrm_source_plane(plane)->index);
	mutex_unlock(&odev->hsi_lock);

	drm_dev_exit(idx);
}

static const struct drm_plane_helper_funcs ofdrm_primary_plane_helper_funcs = {
	DRM_GEM_SHADOW_PLANE_HELPER_FUNCS,
	.atomic_check = ofdrm_primary_plane_helper_atomic_check,
	.atomic_update = ofdrm_primary_plane_helper_atomic_update,
	.atomic_disable = ofdrm_primary_plane_helper_atomic_disable,
};

static const struct drm_plane_funcs ofdrm_primary_plane_funcs = {
	.update_plane = drm_atomic_helper_update_plane,
	.disable_plane = drm_atomic_helper_disable_plane,
	.destroy = drm_plane_cleanup,
	DRM_GEM_SHADOW_PLANE_FUNCS,
};

static enum drm_mode_status ofdrm_crtc_helper_mode_valid(struct drm_crtc *crtc,
							 const struct drm_display_mode *mode)
{
	struct ofdrm_device *odev = ofdrm_device_of_dev(crtc->dev);

	/*
	 * Aceptamos cualquier modo que entre en el fb de firmware (no sólo el
	 * tamaño fijo): así valen los modos del EDID del monitor (p.ej. 1280x1024
	 * en un fb de 1920x1080). El scanout copia sólo la región activa.
	 */
	if (mode->hdisplay > odev->mode.hdisplay ||
	    mode->vdisplay > odev->mode.vdisplay)
		return MODE_BAD;
	return MODE_OK;
}

static int ofdrm_crtc_helper_atomic_check(struct drm_crtc *crtc,
					  struct drm_atomic_state *new_state)
{
	static const size_t gamma_lut_length = OFDRM_GAMMA_LUT_SIZE * sizeof(struct drm_color_lut);

	struct drm_device *dev = crtc->dev;
	struct drm_crtc_state *new_crtc_state = drm_atomic_get_new_crtc_state(new_state, crtc);
	int ret;

	if (!new_crtc_state->enable)
		return 0;

	ret = drm_atomic_helper_check_crtc_primary_plane(new_crtc_state);
	if (ret)
		return ret;

	if (new_crtc_state->color_mgmt_changed) {
		struct drm_property_blob *gamma_lut = new_crtc_state->gamma_lut;

		if (gamma_lut && (gamma_lut->length != gamma_lut_length)) {
			drm_dbg(dev, "Incorrect gamma_lut length %zu\n", gamma_lut->length);
			return -EINVAL;
		}
	}

	return 0;
}

static void ofdrm_crtc_helper_atomic_flush(struct drm_crtc *crtc, struct drm_atomic_state *state)
{
	struct ofdrm_device *odev = ofdrm_device_of_dev(crtc->dev);
	struct drm_crtc_state *crtc_state = drm_atomic_get_new_crtc_state(state, crtc);
	struct ofdrm_crtc_state *ofdrm_crtc_state = to_ofdrm_crtc_state(crtc_state);

	if (crtc_state->enable && crtc_state->color_mgmt_changed) {
		const struct drm_format_info *format = ofdrm_crtc_state->format;

		if (crtc_state->gamma_lut)
			ofdrm_device_set_gamma(odev, format, crtc_state->gamma_lut->data);
		else
			ofdrm_device_set_gamma_linear(odev, format);
	}
}

/*
 * El escalador 9450 NO se programa aqui: lo programa el codificador de la
 * salida DVI que cuelgue de este CRTC (ofdrm_encoder_helper_atomic_mode_set).
 * Asi el camino SD (FS453 + ADV7171) no toca ningun 9450, que es lo que
 * hace el hardware: son dos caminos de programacion distintos.
 */
static void ofdrm_crtc_helper_atomic_enable(struct drm_crtc *crtc,
					    struct drm_atomic_state *state)
{
}

/*
 * The CRTC is always enabled. Screen updates are performed by
 * the primary plane's atomic_update function. Disabling clears
 * the screen in the primary plane's atomic_disable function.
 */
static const struct drm_crtc_helper_funcs ofdrm_crtc_helper_funcs = {
	.mode_valid = ofdrm_crtc_helper_mode_valid,
	.atomic_check = ofdrm_crtc_helper_atomic_check,
	.atomic_enable = ofdrm_crtc_helper_atomic_enable,
	.atomic_flush = ofdrm_crtc_helper_atomic_flush,
};

static void ofdrm_crtc_reset(struct drm_crtc *crtc)
{
	struct ofdrm_crtc_state *ofdrm_crtc_state =
		kzalloc(sizeof(*ofdrm_crtc_state), GFP_KERNEL);

	if (crtc->state)
		ofdrm_crtc_state_destroy(to_ofdrm_crtc_state(crtc->state));

	if (ofdrm_crtc_state)
		__drm_atomic_helper_crtc_reset(crtc, &ofdrm_crtc_state->base);
	else
		__drm_atomic_helper_crtc_reset(crtc, NULL);
}

static struct drm_crtc_state *ofdrm_crtc_atomic_duplicate_state(struct drm_crtc *crtc)
{
	struct drm_device *dev = crtc->dev;
	struct drm_crtc_state *crtc_state = crtc->state;
	struct ofdrm_crtc_state *new_ofdrm_crtc_state;
	struct ofdrm_crtc_state *ofdrm_crtc_state;

	if (drm_WARN_ON(dev, !crtc_state))
		return NULL;

	new_ofdrm_crtc_state = kzalloc(sizeof(*new_ofdrm_crtc_state), GFP_KERNEL);
	if (!new_ofdrm_crtc_state)
		return NULL;

	ofdrm_crtc_state = to_ofdrm_crtc_state(crtc_state);

	__drm_atomic_helper_crtc_duplicate_state(crtc, &new_ofdrm_crtc_state->base);
	new_ofdrm_crtc_state->format = ofdrm_crtc_state->format;

	return &new_ofdrm_crtc_state->base;
}

static void ofdrm_crtc_atomic_destroy_state(struct drm_crtc *crtc,
					    struct drm_crtc_state *crtc_state)
{
	ofdrm_crtc_state_destroy(to_ofdrm_crtc_state(crtc_state));
}

static const struct drm_crtc_funcs ofdrm_crtc_funcs = {
	.reset = ofdrm_crtc_reset,
	.destroy = drm_crtc_cleanup,
	.set_config = drm_atomic_helper_set_config,
	.page_flip = drm_atomic_helper_page_flip,
	.atomic_duplicate_state = ofdrm_crtc_atomic_duplicate_state,
	.atomic_destroy_state = ofdrm_crtc_atomic_destroy_state,
};

/* --------------------------------------------------------------------- */
/*
 * Los chips I2C de video del HDX (Drake, Gipper, CH7303, FS453, ADV7171)
 * son ficheros de registros de 1 byte con puntero autoincremental: se
 * escribe el numero de registro y luego el dato.  Es lo que espera el
 * firmware (VIOP_readByte / VIOP_writeByte -> I2C_RDWR).
 */

static int ofdrm_i2c_write_byte(struct i2c_adapter *ad, u8 addr, u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };
	struct i2c_msg msg = { .addr = addr, .flags = 0, .len = 2, .buf = buf };

	if (!ad)
		return -ENODEV;
	if (i2c_transfer(ad, &msg, 1) != 1)
		return -EIO;
	return 0;
}

/*
 * El FS453 usa un acceso multi-byte "little-endian incremental" de 2 o 4
 * bytes: el byte BAJO en "reg", el siguiente en reg+1, reg+2...  Es lo que
 * hace fs453WriteMultiByte() del firmware: escribe (uint8_t)data en reg y
 * luego reg++ y data >>= 8 (re/out/avc-video/fs453.c.c:63-71).
 */
static int ofdrm_i2c_write_multi(struct i2c_adapter *ad, u8 addr, u8 reg,
				  u32 data, int bytes)
{
	int i, ret;

	for (i = 0; i < bytes; i++) {
		ret = ofdrm_i2c_write_byte(ad, addr, reg + i,
					   (u8)(data >> (8 * i)));
		if (ret)
			return ret;
	}
	return 0;
}

/* --------------------------------------------------------------------- */
/*
 * Topologia del HDX (medida en el equipo real): todos los chips de video
 * cuelgan de los canales del mux PCA9544 del i2c@3100.  Canal 1: el
 * crossbar Gipper (0x58).  Canal 2: los CH7303 de MON1/MON2 (0x75/0x76),
 * sus amplificadores THS7303 (0x2c/0x2d) y el FS453 de MON3 (0x6a).
 * Canal 3: el crossbar Drake (0x59), que ademas encamina la DDC de cada
 * monitor, y detras de el la ROM EDID (0x50).  Donde esta cada chip lo
 * dice el device tree (ofdrm_get_i2c()), no un numero de bus.
 */

/* La ROM EDID del monitor: la direccion estandar del DDC (VESA E-DDC). */
#define OFDRM_DDC_ADDR	0x50

/*
 * Estandar de television de la salida RCA (MON3): 0 = el que toque al modo
 * (50 Hz => PAL), 1 = NTSC, 2 = PAL.
 */
static unsigned int sd_std;
module_param(sd_std, uint, 0444);
MODULE_PARM_DESC(sd_std, "estandar de TV de MON3: 0 = automatico, 1 = NTSC, 2 = PAL");

/*
 * MON3 (RCA): 0 = compuesto, 1 = S-Video.  El firmware tiene las dos
 * secuencias (VIOP_adv7171CompositeNtscAwake / ...SvideoNtscAwake) y el
 * DAC del FS453 se programa con 0xbb (compuesto) o 0x44 (S-Video).
 */
static unsigned int sd_svideo;
module_param(sd_svideo, uint, 0444);
MODULE_PARM_DESC(sd_svideo, "MON3: 0 = compuesto, 1 = S-Video");

/*
 * El valor de DDC_CTRL (registro 0x03 del Drake) con el que el firmware
 * encamina el bus DDC hacia el monitor.  Lo calcula readEdid@0x106adf60 del
 * 'avc' (y el mismo codigo en i2c-vcfg-legacy):
 *
 *   ddcCtrl = (camMonNum == 1 ? 1 : 4) | (ddcCtrlViejo & 0xb0)
 *
 * Verificado con la traza del firmware real en el emulador
 * (-d trace:hdx_i2c_video_write, i2c-vcfg-legacy --monitor 1 / --monitor 2):
 *
 *   DRAKE @ 0x59: reg 0x03 => 0x02   (lectura del valor anterior)
 *   DRAKE @ 0x59: reg 0x03 <= 0x01   (monitor 1)
 *   DRAKE @ 0x59: reg 0x03 <= 0x00   (restauracion)
 *   DRAKE @ 0x59: reg 0x03 => 0x00
 *   DRAKE @ 0x59: reg 0x03 <= 0x04   (monitor 2)
 *   DRAKE @ 0x59: reg 0x03 <= 0x00   (restauracion)
 */
static u8 ofdrm_ddc_ctrl_value(unsigned int mon_num)
{
	return mon_num == 1 ? 0x01 : 0x04;
}

/*
 * Rutea la DDC con el DRAKE hacia el monitor de esta salida y lee el EDID
 * (128 B).  Devuelve 0 si leyo un EDID valido (cabecera 00 ff), <0 si no.
 */
static int ofdrm_output_read_edid_mux(struct ofdrm_output *out, u8 mux, u8 *buf)
{
	struct ofdrm_device *odev = out->odev;
	struct i2c_adapter *a = out->ddc;
	u8 reg = DRAKE_REG_DDC_CTRL, old = 0, w[2], off = 0;
	struct i2c_msg rd3[2] = {
		{ .addr = out->drake_addr, .flags = 0,        .len = 1, .buf = &reg },
		{ .addr = out->drake_addr, .flags = I2C_M_RD, .len = 1, .buf = &old },
	};
	struct i2c_msg wr3 = { .addr = out->drake_addr, .flags = 0, .len = 2, .buf = w };
	struct i2c_msg ed[2] = {
		{ .addr = OFDRM_DDC_ADDR, .flags = 0,        .len = 1, .buf = &off },
		{ .addr = OFDRM_DDC_ADDR, .flags = I2C_M_RD, .len = EDID_LENGTH, .buf = buf },
	};
	bool ok;
	int ret = 0;

	if (!a)
		return -ENODEV;

	mutex_lock(&odev->ddc_lock);
	/* 1. leer el DDC_CTRL actual */
	if (i2c_transfer(a, rd3, 2) != 2) {
		ret = -EIO;
		goto out_unlock;
	}
	/* 2. encaminamos la DDC hacia este monitor */
	w[0] = DRAKE_REG_DDC_CTRL;
	w[1] = mux | (old & 0xb0);
	i2c_transfer(a, &wr3, 1);
	usleep_range(15000, 20000);
	/* 3. leer el EDID de la ROM */
	ok = (i2c_transfer(a, ed, 2) == 2 && buf[0] == 0x00 && buf[1] == 0xff);
	/*
	 * Solo se lee el bloque base: si el monitor anuncia extensiones (un
	 * televisor con bloque CTA), se borran del contador -ajustando el
	 * checksum- para que el core de EDID no las busque detras del buffer.
	 */
	if (ok && buf[0x7e]) {
		buf[0x7f] += buf[0x7e];
		buf[0x7e] = 0;
	}
	/* 4. restaurar el DDC_CTRL */
	w[1] = old & 0xb0;
	i2c_transfer(a, &wr3, 1);
	if (!ok)
		ret = -EIO;
out_unlock:
	mutex_unlock(&odev->ddc_lock);
	return ret;
}

/* El EDID de este monitor: el mux de DDC es el de su numero de monitor. */
static int ofdrm_output_read_edid(struct ofdrm_output *out, u8 *buf)
{
	/* la RCA no tiene DDC: la ruta 4 del Drake es la del monitor de MON2 */
	if (out->kind != OFDRM_OUT_DVI)
		return -ENODEV;

	return ofdrm_output_read_edid_mux(out, out->ddc_ctrl, buf);
}

/*
 * La orientacion del panel va declarada en el EDID: byte 0x0f del
 * "display descriptor" (descriptor con etiqueta 0x00) del bloque base,
 * bits 2:0 -> 0 = normal, 1 = 90° antihorario, 2 = 180°, 3 = 270°.
 */
static enum drm_panel_orientation ofdrm_edid_orientation(const u8 *raw)
{
	int i;

	for (i = 0; i < 4; i++) {
		const u8 *d = raw + 0x36 + i * 18;

		/* un descriptor de 18 bytes: reloj de pixel 0 y tipo 0x00 */
		if (d[0] || d[1] || d[2] || d[3])
			continue;
		if (d[4] != 0x00)
			continue;
		switch (d[0x0f] & 0x07) {
		case 0:
			return DRM_MODE_PANEL_ORIENTATION_NORMAL;
		case 1:
			return DRM_MODE_PANEL_ORIENTATION_LEFT_UP;
		case 2:
			return DRM_MODE_PANEL_ORIENTATION_BOTTOM_UP;
		case 3:
			return DRM_MODE_PANEL_ORIENTATION_RIGHT_UP;
		}
	}

	return DRM_MODE_PANEL_ORIENTATION_UNKNOWN;
}

/* El nombre de la orientacion, para los logs. */
static const char *ofdrm_orientation_name(enum drm_panel_orientation o)
{
	switch (o) {
	case DRM_MODE_PANEL_ORIENTATION_NORMAL:
		return "normal (0 grados)";
	case DRM_MODE_PANEL_ORIENTATION_BOTTOM_UP:
		return "invertida (180 grados)";
	case DRM_MODE_PANEL_ORIENTATION_LEFT_UP:
		return "girada 90 grados antihorario";
	case DRM_MODE_PANEL_ORIENTATION_RIGHT_UP:
		return "girada 270 grados antihorario";
	default:
		return "desconocida";
	}
}

/* --------------------------------------------------------------------- */
/*
 * Crossbar Drake: cada monitor elige su fuente (MAIN o SEC) escribiendo su
 * registro MONx.  La secuencia es la de DRAKE_ioctl(cmd=1) del firmware
 * (catalogo 01 §2.4.1):
 *
 *   0x08 = 0x01                    (GCTRL: watchdog + modo moderno)
 *   MONx = (input << 1) | 0x80     (fuente, enable)
 *   INx  = 0x80                    (strobe de la entrada)
 *   0x30/0x31 = 0x00 y luego 0x80  (INTLC + commit)
 *
 * El bit 0 de MONx y de INTLC NO es "progresivo": con el OSD (progresivo)
 * en 1 la salida queda negra.  U-Boot deja MON1 = 0x80 e INTLC = 0x80 y
 * asi se ve (medido en el HDX real, 2026-10-21, tools/hdxreg/pasos.sh).
 */
static void ofdrm_drake_set_route(struct ofdrm_output *out, bool sec)
{
	struct i2c_adapter *a = out->ddc;
	u8 in_reg, intlc_reg;

	if (!a)
		return;

	in_reg = sec ? DRAKE_REG_IN_SEC : DRAKE_REG_IN_MAIN;
	intlc_reg = sec ? DRAKE_REG_INTLC_SEC : DRAKE_REG_INTLC_MAIN;

	ofdrm_i2c_write_byte(a, out->drake_addr, DRAKE_REG_GCTRL, 0x01);
	ofdrm_i2c_write_byte(a, out->drake_addr, out->mon_reg,
			      (sec ? 0x02 : 0x00) | 0x80);
	ofdrm_i2c_write_byte(a, out->drake_addr, in_reg, 0x80);
	ofdrm_i2c_write_byte(a, out->drake_addr, intlc_reg, 0x00);
	ofdrm_i2c_write_byte(a, out->drake_addr, intlc_reg, 0x80);
}

/* --------------------------------------------------------------------- */
/*
 * Crossbar Gipper: el Data Enable (DE) del cable y el OUT-SELECT (que
 * plano va a MAIN y cual a SEC).
 *
 * El DE lo elige el TIPO DE CABLE de la salida, no el EDID (vout-gipper):
 *
 *   dvi-d / dvi  -> 2 (GIPPER_DE_PASS_THRU): el DE pasa de la entrada
 *   dvi-a / vga  -> 0 (GIPPER_DE_FORCE_NO):  DE forzado a 0 (analogico)
 *
 * El firmware lleva el DE en los bits 6:5 del byte de OUT-SELECT
 * (GIPPER_ioctl cmd 2/4, catalogo 01 §3.3) y escribe ademas el registro
 * 0x03 (GCTRL) del Gipper.  El driver hace las dos cosas: el byte de
 * OUT-SELECT es el que decide de verdad (digital vs analogico) y el 0x03
 * deja el DE del cable visible en un registro propio, que es lo que
 * escribe el firmware real al configurar la tarjeta.
 *
 * OJO: el 0x03 es global (un solo registro para todo el Gipper), asi que
 * su valor es el del ultimo modo programado; el DE *efectivo* de cada
 * salida es el de su byte de OUT-SELECT, que si es por puerto.
 */
/*
 * El Data Enable (DE) segun el tipo de conector de la salida.  El firmware
 * lo decide por el CABLE de la salida (vout-gipper --de-cable):
 *
 *   dvi-d / dvi  -> 2 (GIPPER_DE_PASS_THRU): el DE pasa de la entrada
 *   dvi-a / vga  -> 0 (GIPPER_DE_FORCE_NO):  DE forzado a 0 (analogico)
 *
 * El HDX 7000 tiene las dos tomas DVI (MON1 y MON2) digitales y la RCA
 * (MON3) analogica.
 */
static u8 ofdrm_de_for_connector(int type)
{
	switch (type) {
	case DRM_MODE_CONNECTOR_HDMIA:
	case DRM_MODE_CONNECTOR_HDMIB:
	case DRM_MODE_CONNECTOR_DVII:
	case DRM_MODE_CONNECTOR_DVID:
	case DRM_MODE_CONNECTOR_DisplayPort:
		return OFDRM_DE_PASS_THRU;
	default:
		return OFDRM_DE_FORCE_NO;
	}
}

static void ofdrm_gipper_set_de(struct ofdrm_output *out, u8 de)
{
	struct i2c_adapter *a = out->gipper;
	u8 reg = GIPPER_REG_DLL_CTRL, old = 0, w[2];
	struct i2c_msg rd[2] = {
		{ .addr = out->gipper_addr, .flags = 0,        .len = 1, .buf = &reg },
		{ .addr = out->gipper_addr, .flags = I2C_M_RD, .len = 1, .buf = &old },
	};
	struct i2c_msg wr = { .addr = out->gipper_addr, .flags = 0, .len = 2, .buf = w };

	lockdep_assert_held(&out->odev->xbar_lock);

	if (!a)
		return;

	/* los bits 5..7 del GCTRL son del DLL RGB: se respetan */
	if (i2c_transfer(a, rd, 2) != 2)
		old = 0;
	w[0] = GIPPER_REG_DLL_CTRL;
	w[1] = (old & 0xfc) | (de & 0x03);
	i2c_transfer(a, &wr, 1);
}

static int ofdrm_gipper_read(struct ofdrm_output *out, u8 reg, u8 *val)
{
	struct i2c_msg rd[2] = {
		{ .addr = out->gipper_addr, .flags = 0,        .len = 1, .buf = &reg },
		{ .addr = out->gipper_addr, .flags = I2C_M_RD, .len = 1, .buf = val },
	};

	return i2c_transfer(out->gipper, rd, 2) == 2 ? 0 : -EIO;
}

/*
 * Antes de habilitar una entrada del Gipper, la secuencia de doSetInput()
 * del avc: si el GSTAT no dice "ya inicializado" (bit 7), el bit 7 del
 * GCTRL se baja y se vuelve a subir [re/out/avc-video/XBAR_extra.c:275-298].
 * Sin esto los puertos DSPn del Gipper no dan el reloj a los DM642: el
 * reset del video port de display (VPCTL.VPRST) no termina nunca y
 * vidout_customize() del v0.image falla (medido en el HDX real,
 * 2026-10-22: GSTAT = 0x1f, VP1 VPCTL = 0x8000; tras la secuencia
 * GSTAT = 0x9f, VPCTL = 0x82 y las barras del DM642 en el DVI 2).  La
 * entrada HDAM funciona sin ella, por eso no se notaba.
 */
static void ofdrm_gipper_init_inputs(struct ofdrm_output *out)
{
	u8 w[2], stat = 0, ctrl = 0;
	struct i2c_msg wr = { .addr = out->gipper_addr, .flags = 0, .len = 2, .buf = w };

	if (!out->gipper || ofdrm_gipper_read(out, GIPPER_REG_DLL_STAT, &stat) ||
	    (stat & 0x80) || ofdrm_gipper_read(out, GIPPER_REG_DLL_CTRL, &ctrl))
		return;
	w[0] = GIPPER_REG_DLL_CTRL;
	w[1] = ctrl & 0x7f;
	i2c_transfer(out->gipper, &wr, 1);
	w[1] = ctrl | 0x80;
	i2c_transfer(out->gipper, &wr, 1);
	drm_info(&out->odev->dev, "Gipper: entradas inicializadas (GSTAT 0x%02x)\n", stat);
}

/*
 * OUT-SELECT: byte compuesto  enable<<7 | de<<5 | fuente.
 * La fuente es el DSP que entra al Gipper: MAIN = DSP0 (OSD0 + 9450 #0),
 * SEC = DSP1 (OSD1 + 9450 #1).  El IN-SELECT habilita esa entrada.
 */
static void ofdrm_gipper_set_route(struct ofdrm_output *out,
				   struct ofdrm_source *src, u8 de)
{
	struct i2c_adapter *a = out->gipper;
	u8 in, sel;

	if (!a || !src)
		return;

	in = src->index;			/* MAIN = 0 (DSP0), SEC = 1 (DSP1) */

	/* IN-SELECT: habilitar la entrada del DSP de esta fuente */
	ofdrm_gipper_init_inputs(out);
	ofdrm_i2c_write_byte(a, out->gipper_addr, GIPPER_REG_IN_SELECT + in, 0x80);
	/* OUT-SELECT: enable + DE + fuente */
	sel = (u8)(((de & 0x07) << 5) | 0x80 | (in & 0x1f));
	ofdrm_i2c_write_byte(a, out->gipper_addr,
			     GIPPER_REG_OUT_SELECT + out->gipper_out, sel);
}

/*
 * THS7303: el amplificador de la salida RGB analogica de la toma DVI-I (el
 * de MON1 en 0x2c, el de MON2 en 0x2d, en el bus del CH7303).  Sin
 * programar, la toma no saca la señal analogica: U-Boot solo deja el de
 * MON1 (medido en el HDX real, 2026-10-21).  El firmware lo escribe al
 * configurar el monitor, con cable digital o analogico, con
 * VIOP_ths7303SetDcMode(pSelf, 0, 1): los tres canales = 0xdb (offset de
 * DC).  Ver docs/hdx-fisico/catalogo/02-transmisores-salida.md §8 y la
 * traza de catalogo/17 §2.
 */
#define OFDRM_THS7303_DC_OFFSET	0xdb

static int ofdrm_ths7303_set_dc_mode(struct ofdrm_output *out)
{
	unsigned int ch;
	int ret;

	if (!out->amp)
		return 0;	/* sin amplificador descrito: nada que hacer */

	for (ch = 1; ch <= 3; ch++) {
		ret = ofdrm_i2c_write_byte(out->amp, out->amp_addr, ch,
					   OFDRM_THS7303_DC_OFFSET);
		if (ret)
			return ret;
	}
	return 0;
}

/* --------------------------------------------------------------------- */
/*
 * CH7303 (Chrontel): el transmisor de MON1 (0x75) y MON2 (0x76) en la
 * familia IKE.  La secuencia es la de VIOP_ch7303SetVesaMode() del firmware
 * (re/out/avc-video/otros.c.c:55842) y esta MEDIDA con el binario real
 * (i2c-vcfg-legacy --type churchill --monitor 1 --cable dvi-d --writecfg,
 * traza -d trace:hdx_i2c_video_write):
 *
 *   0xc8 <= 0x00     pulse de reset de los registros
 *   0xc8 <= 0x10
 *   0xc9 <= 0x0e
 *   0xd6 <= 0x00
 *   0xa1 <= 0x00     (dvi-d) / 0x0b (dvi-a)
 *   0x9f <= 0x80     (polaridades de sync: bit 3 = h, bit 4 = v) | 0x80
 *   0x9d <= 0x4f
 *   0xa3 <= 0x04
 *   0xb3 <= 0x64     (reloj >= 65 MHz) / 0x68 (< 65 MHz), con 0xb4 y 0xb6
 *   0xb4 <= 0x26
 *   0xb6 <= 0xa0
 *   0x95 <= 0x00
 *   0xc8 <= 0x10     pulse de reset del camino de datos
 *   0xc8 <= 0x18
 *   0xc9 <= 0xc0     (dvi-d) / 0x00 (dvi-a)
 *
 * Con el cable analogico (dvi-a) el firmware NO escribe 0xb3/0xb4/0xb6:
 * son 12 escrituras en vez de 15.
 *
 * Ver docs/hdx-fisico/catalogo/17-matriz-salidas-medida.md §2.
 */
static int ofdrm_ch7303_set_mode(struct ofdrm_output *out,
				 const struct drm_display_mode *mode, bool digital)
{
	struct i2c_adapter *a = out->tx;
	u8 addr = out->tx_addr;
	u8 sync;
	int ret;

	if (!a)
		return -ENODEV;

	/* pulse de reset de los registros */
	ret = ofdrm_i2c_write_byte(a, addr, 0xc8, 0x00);
	if (ret)
		return ret;
	ret = ofdrm_i2c_write_byte(a, addr, 0xc8, 0x10);
	if (ret)
		return ret;
	ret = ofdrm_i2c_write_byte(a, addr, 0xc9, 0x0e);
	if (ret)
		return ret;
	ret = ofdrm_i2c_write_byte(a, addr, 0xd6, 0x00);
	if (ret)
		return ret;
	/* 0xa1: 0x00 con el cable digital, 0x0b con el analogico */
	ret = ofdrm_i2c_write_byte(a, addr, 0xa1, digital ? 0x00 : 0x0b);
	if (ret)
		return ret;
	/* 0x9f: polaridades de sync (bit 3 = h, bit 4 = v) | 0x80 */
	sync = (u8)((mode->flags & DRM_MODE_FLAG_PHSYNC ? 0x08 : 0x00) |
		    (mode->flags & DRM_MODE_FLAG_PVSYNC ? 0x10 : 0x00) | 0x80);
	ret = ofdrm_i2c_write_byte(a, addr, 0x9f, sync);
	if (ret)
		return ret;
	ret = ofdrm_i2c_write_byte(a, addr, 0x9d, 0x4f);
	if (ret)
		return ret;
	ret = ofdrm_i2c_write_byte(a, addr, 0xa3, 0x04);
	if (ret)
		return ret;
	/* el reloj de pixel: por debajo de 65 MHz otra tanda de valores */
	if (digital) {
		if (mode->clock < 65000) {
			ret = ofdrm_i2c_write_byte(a, addr, 0xb3, 0x68);
			if (ret)
				return ret;
			ret = ofdrm_i2c_write_byte(a, addr, 0xb4, 0x16);
			if (ret)
				return ret;
			ret = ofdrm_i2c_write_byte(a, addr, 0xb6, 0x60);
		} else {
			ret = ofdrm_i2c_write_byte(a, addr, 0xb3, 0x64);
			if (ret)
				return ret;
			ret = ofdrm_i2c_write_byte(a, addr, 0xb4, 0x26);
			if (ret)
				return ret;
			ret = ofdrm_i2c_write_byte(a, addr, 0xb6, 0xa0);
		}
		if (ret)
			return ret;
	}
	ret = ofdrm_i2c_write_byte(a, addr, 0x95, 0x00);
	if (ret)
		return ret;
	/* pulse de reset del camino de datos */
	ret = ofdrm_i2c_write_byte(a, addr, 0xc8, 0x10);
	if (ret)
		return ret;
	ret = ofdrm_i2c_write_byte(a, addr, 0xc8, 0x18);
	if (ret)
		return ret;
	/* 0xc9: 0xc0 con el cable digital (el DE pasa), 0x00 con el analogico */
	return ofdrm_i2c_write_byte(a, addr, 0xc9, digital ? 0xc0 : 0x00);
}

/*
 * El barrido de EDID que hace el firmware al configurar una salida digital:
 * encamina la DDC (mux del DRAKE, reg 0x03) al monitor de la tarjeta y al
 * otro, lee el EDID y restaura.  La traza medida del firmware real
 * (i2c-vcfg-legacy --type churchill --monitor 1 --cable dvi-d) son 6
 * escrituras al DRAKE: el monitor propio (mux 1), el otro (mux 4) y el
 * otro otra vez, cada una con su restauracion (0x00).  Con el cable
 * analogico (dvi-a) el firmware no hace este barrido (0 escrituras).
 */
static void ofdrm_drake_edid_scan(struct ofdrm_output *out)
{
	u8 buf[EDID_LENGTH];
	u8 other = out->ddc_ctrl == 0x01 ? 0x04 : 0x01;

	ofdrm_output_read_edid_mux(out, out->ddc_ctrl, buf);
	ofdrm_output_read_edid_mux(out, other, buf);
	ofdrm_output_read_edid_mux(out, other, buf);
}

/* --------------------------------------------------------------------- */
/*
 * Camino SD (MON3): FS453 (escalador PC -> TV) + ADV7171 (codificador).
 * El timing de la salida SD lo settinga el FS453 por I2C; aqui NO se toca
 * el 9450 (el escalador de video digital), que es otro camino.
 *
 * Secuencia: VIOP_fs453SetMode (catalogo 02 §3.3) con los valores de la
 * tabla gFs453ModeParams para el modo de entrada, y
 * VIOP_adv7171CompositeNtscAwake / ...SvideoNtscAwake (catalogo 02 §4.2).
 */

struct ofdrm_fs453_params {
	unsigned int hdisplay, vdisplay;
	unsigned int hactive_in;
	unsigned int hscale, vscale;
	unsigned int hpre_scale;
	unsigned int pll_m, pll_n, pll_pint, pll_pext, pll_qpgain;
	unsigned int hdelay, vdelay;
	unsigned int fifo_latency;
	bool ntsc;
};

/*
 * gFs453ModeParams (catalogo 02 §3.4): el FS453 NO escala.  Sus modos son
 * 720x480, 720x576, 1280x720 y 1920x1080, con sus variantes NTSC/PAL.
 */
static const struct ofdrm_fs453_params ofdrm_fs453_table[] = {
	/* 720x480 NTSC */
	{  720,  480,   720,     0,     0, 0, 256, 64, 4, 4, 2, 121, 45, 0, true },
	/* 720x576 PAL */
	{  720,  576,   720,     0,     0, 0, 256, 64, 4, 4, 2, 137, 45, 0, false },
	/* 1280x720 NTSC */
	{ 1280,  720,  1280,  4096, 45875, 1, 500, 91, 2, 2, 3, 150, 42, 0, true },
	/* 1280x720 PAL */
	{ 1280,  720,  1280,  4096, 54613, 1, 330, 60, 2, 2, 3, 155, 42, 0, false },
	/* 1920x1080 NTSC */
	{ 1920, 1080,  1920, 57344, 61167, 1, 500, 91, 2, 1, 3,  97, 32, 0, true },
	/* 1920x1080 PAL */
	{ 1920, 1080,  1920, 57344,  7282, 1, 330, 60, 2, 1, 2, 121, 32, 0, false },
};

/* El estandar de TV: el del modo (50 Hz => PAL) o el que se pida. */
static bool ofdrm_fs453_ntsc(const struct drm_display_mode *mode)
{
	if (sd_std == 1)
		return true;
	if (sd_std == 2)
		return false;

	return drm_mode_vrefresh(mode) > 51;
}

/*
 * La fila de la tabla para este modo.  Si el modo no esta en la tabla (el
 * FS453 no escala), se devuelve la fila mas cercana y se avisa.
 */
static const struct ofdrm_fs453_params *
ofdrm_fs453_get_params(const struct drm_display_mode *mode, bool ntsc)
{
	const struct ofdrm_fs453_params *best = NULL;
	unsigned long best_dist = ~0UL;
	size_t i;

	for (i = 0; i < ARRAY_SIZE(ofdrm_fs453_table); i++) {
		const struct ofdrm_fs453_params *p = &ofdrm_fs453_table[i];
		unsigned long dx, dy, dist;

		if (p->ntsc != ntsc)
			continue;

		if (p->hdisplay == mode->hdisplay &&
		    p->vdisplay == mode->vdisplay)
			return p;

		/* distancia al modo pedido (en miles de pixeles) */
		dx = p->hdisplay > mode->hdisplay ?
			p->hdisplay - mode->hdisplay : mode->hdisplay - p->hdisplay;
		dy = p->vdisplay > mode->vdisplay ?
			p->vdisplay - mode->vdisplay : mode->vdisplay - p->vdisplay;
		dist = dx * 1000 + dy;
		if (dist < best_dist) {
			best_dist = dist;
			best = p;
		}
	}

	return best;
}

static int ofdrm_fs453_set_mode(struct ofdrm_output *out,
				const struct drm_display_mode *mode)
{
	struct i2c_adapter *a = out->tx;
	const struct ofdrm_fs453_params *p;
	bool ntsc = ofdrm_fs453_ntsc(mode);
	u32 cmd, vid;
	int ret;

	if (!a)
		return -ENODEV;

	p = ofdrm_fs453_get_params(mode, ntsc);
	if (!p)
		return -EINVAL;
	if (p->hdisplay != mode->hdisplay || p->vdisplay != mode->vdisplay)
		drm_warn(&out->odev->dev,
			 "MON%u: el FS453 no escala %ux%u; uso %ux%u (%s)\n",
			 out->mon_num, mode->hdisplay, mode->vdisplay,
			 p->hdisplay, p->vdisplay,
			 ntsc ? "NTSC" : "PAL");

	/* CTRL_CMD: 0x2101/0x2100 en NTSC, 0x2001/0x2000 en PAL */
	cmd = ntsc ? 0x2101 : 0x2001;
	/* polaridades de sync: 0x100 = hsync negativo, 0x800 = vsync negativo */
	vid = 0xa00 | (mode->flags & DRM_MODE_FLAG_PHSYNC ? 0x000 : 0x100) |
	      (mode->flags & DRM_MODE_FLAG_PVSYNC ? 0x000 : 0x800);

	/* 0x9e CTRL_DAC: 0xbb compuesto, 0x44 S-Video (2 bytes) */
	ret = ofdrm_i2c_write_multi(a, out->tx_addr, FS453_REG_CTRL_DAC,
				    sd_svideo ? 0x44 : 0xbb, 2);
	if (ret)
		return ret;
	/* 0xa0 CTRL_PWR_MGMT = 0x20f: apagar la salida */
	ret = ofdrm_i2c_write_multi(a, out->tx_addr, FS453_REG_CTRL_PWR_MGMT,
				    0x20f, 2);
	if (ret)
		return ret;
	/* 0x0c CTRL_CMD: modo de comando */
	ret = ofdrm_i2c_write_multi(a, out->tx_addr, FS453_REG_CTRL_CMD, cmd, 2);
	if (ret)
		return ret;
	/* 0x0c = cmd & 0x2100 */
	ret = ofdrm_i2c_write_multi(a, out->tx_addr, FS453_REG_CTRL_CMD,
				    cmd & 0x2100, 2);
	if (ret)
		return ret;
	/* 0x7e SDOUT_SOFT_RST: 0x01 -> 0x00 (toggle) */
	ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x7e, 0x01);
	if (ret)
		return ret;
	ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x7e, 0x00);
	if (ret)
		return ret;
	/* 0x04 SDIN_HW: ancho de entrada (con el pre-escala) */
	ret = ofdrm_i2c_write_multi(a, out->tx_addr, FS453_REG_SDIN_HW,
				    p->hactive_in >> (p->hpre_scale & 0x3f), 2);
	if (ret)
		return ret;
	/* 0x00 SDIN_HO: delay horizontal */
	ret = ofdrm_i2c_write_multi(a, out->tx_addr, FS453_REG_SDIN_HO,
				    p->hdelay, 2);
	if (ret)
		return ret;
	/* 0x02 SDIN_VO: delay vertical */
	ret = ofdrm_i2c_write_multi(a, out->tx_addr, FS453_REG_SDIN_VO,
				    p->vdelay, 2);
	if (ret)
		return ret;
	/* 0x92 CTRL_VID: polaridades de sync */
	ret = ofdrm_i2c_write_multi(a, out->tx_addr, FS453_REG_CTRL_VID, vid, 2);
	if (ret)
		return ret;
	/* 0x06 SDIN_VSC: escala vertical */
	ret = ofdrm_i2c_write_multi(a, out->tx_addr, FS453_REG_SDIN_VSC,
				    p->vscale, 2);
	if (ret)
		return ret;
	/* 0x38 SDIN_FIFO_LAT: latencia del FIFO */
	ret = ofdrm_i2c_write_multi(a, out->tx_addr, 0x38, p->fifo_latency, 2);
	if (ret)
		return ret;
	/* 0x08 SDIN_HSC: escala horizontal (el firmware usa un byte) */
	ret = ofdrm_i2c_write_multi(a, out->tx_addr, FS453_REG_SDIN_HSC,
				    (p->hscale & 0xff) << 8, 2);
	if (ret)
		return ret;
	/*
	 * 0x0a CTRL_BYPASS: el firmware pone 10 mientras el byte de la
	 * escala horizontal no sea negativo (siempre en esta tabla)
	 */
	ret = ofdrm_i2c_write_multi(a, out->tx_addr, 0x0a, 10, 2);
	if (ret)
		return ret;
	/* 0x0e CTRL_MISC_0E */
	ret = ofdrm_i2c_write_multi(a, out->tx_addr, 0x0e,
				    (p->hpre_scale << 7) | 0x13, 2);
	if (ret)
		return ret;
	/* 0x18 CLK_PLLM, 0x1a CLK_PLLN, 0x1c CLK_PLLP */
	ret = ofdrm_i2c_write_multi(a, out->tx_addr, 0x18,
				    (p->pll_qpgain << 12) | (p->pll_m - 0x11), 2);
	if (ret)
		return ret;
	ret = ofdrm_i2c_write_multi(a, out->tx_addr, 0x1a, p->pll_n - 1, 2);
	if (ret)
		return ret;
	ret = ofdrm_i2c_write_multi(a, out->tx_addr, 0x1c,
				    ((p->pll_pext - 1) << 8) |
				    ((p->pll_pint << (p->hpre_scale & 0x3f)) - 1), 2);
	if (ret)
		return ret;
	/* matriz de color: 0xa2/0xa4/0xa6 */
	ret = ofdrm_i2c_write_multi(a, out->tx_addr, 0xa2, 0x4d, 2);
	if (ret)
		return ret;
	ret = ofdrm_i2c_write_multi(a, out->tx_addr, 0xa4, 0x96, 2);
	if (ret)
		return ret;
	ret = ofdrm_i2c_write_multi(a, out->tx_addr, 0xa6, 0x1d, 2);
	if (ret)
		return ret;
	/* escalado de color: 0xa8/0xaa/0xac */
	ret = ofdrm_i2c_write_multi(a, out->tx_addr, 0xa8, 0xa0, 2);
	if (ret)
		return ret;
	ret = ofdrm_i2c_write_multi(a, out->tx_addr, 0xaa, 0xdb, 2);
	if (ret)
		return ret;
	ret = ofdrm_i2c_write_multi(a, out->tx_addr, 0xac, 0x7e, 2);
	if (ret)
		return ret;
	if (ntsc) {
		/* 0x40 SDOUT_CHR_FREQ: 4 bytes */
		ret = ofdrm_i2c_write_multi(a, out->tx_addr, 0x40, 0xcb8a092a, 4);
		if (ret)
			return ret;
		ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x60, 0xa8);
		if (ret)
			return ret;
		ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x62, 0xa8);
		if (ret)
			return ret;
		ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x4b, 0x39);
		if (ret)
			return ret;
		ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x4c, 0x1f);
		if (ret)
			return ret;
		ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x49, 0x3c);
		if (ret)
			return ret;
		ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x69, 0x1a);
		if (ret)
			return ret;
		ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x6c, 0x28);
		if (ret)
			return ret;
		ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x4a, 0x97);
		if (ret)
			return ret;
		/* 0x4e/0x50/0x7c: 2 bytes cada uno */
		ret = ofdrm_i2c_write_multi(a, out->tx_addr, 0x4e, 0x3f, 2);
		if (ret)
			return ret;
		ret = ofdrm_i2c_write_multi(a, out->tx_addr, 0x50, 0x33e, 2);
		if (ret)
			return ret;
		ret = ofdrm_i2c_write_multi(a, out->tx_addr, 0x7c, 0x33e, 2);
		if (ret)
			return ret;
		ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x74, 0x59);
		if (ret)
			return ret;
		ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x46, 0x0d);
		if (ret)
			return ret;
		ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x8d, 0x0d);
		if (ret)
			return ret;
	} else {
		/* PAL */
		ret = ofdrm_i2c_write_multi(a, out->tx_addr, 0x40, 0x1f7cf021, 4);
		if (ret)
			return ret;
		ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x60, 0x98);
		if (ret)
			return ret;
		ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x62, 0x96);
		if (ret)
			return ret;
		ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x4b, 0x44);
		if (ret)
			return ret;
		ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x4c, 0x00);
		if (ret)
			return ret;
		ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x49, 0x44);
		if (ret)
			return ret;
		ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x69, 0x10);
		if (ret)
			return ret;
		ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x6c, 0x24);
		if (ret)
			return ret;
		ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x4a, 0x7c);
		if (ret)
			return ret;
		ret = ofdrm_i2c_write_multi(a, out->tx_addr, 0x4e, 0x47, 2);
		if (ret)
			return ret;
		ret = ofdrm_i2c_write_multi(a, out->tx_addr, 0x50, 0x3c, 2);
		if (ret)
			return ret;
		ret = ofdrm_i2c_write_multi(a, out->tx_addr, 0x7c, 0x3c, 2);
		if (ret)
			return ret;
		ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x74, 0x04);
		if (ret)
			return ret;
		ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x46, 0x09);
		if (ret)
			return ret;
		ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x8d, 0x0a);
		if (ret)
			return ret;
	}
	/* 0x48 SDOUT_HSYNC_WID, 0x75 SDOUT_SYNC_LVL */
	ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x48, 0x7f);
	if (ret)
		return ret;
	ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x75, 0x08);
	if (ret)
		return ret;
	/* 0x5e SDOUT_WSS_LVL (2 bytes) */
	ret = ofdrm_i2c_write_multi(a, out->tx_addr, 0x5e, 0x3c8, 2);
	if (ret)
		return ret;
	/* 0x4d SDOUT_MISC_4D */
	ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x4d, 0x01);
	if (ret)
		return ret;
	/* 0x26 SDOUT_FLK (2 bytes) */
	ret = ofdrm_i2c_write_multi(a, out->tx_addr, 0x26, 0x10, 2);
	if (ret)
		return ret;
	/* 0x73 SDOUT_1ST_LINE */
	ret = ofdrm_i2c_write_byte(a, out->tx_addr, 0x73, 0x14);
	if (ret)
		return ret;
	/* 0x0c CTRL_CMD = cmd | 2 y luego cmd & 0x2100 */
	ret = ofdrm_i2c_write_multi(a, out->tx_addr, FS453_REG_CTRL_CMD,
				    cmd | 2, 2);
	if (ret)
		return ret;
	ret = ofdrm_i2c_write_multi(a, out->tx_addr, FS453_REG_CTRL_CMD,
				    cmd & 0x2100, 2);
	if (ret)
		return ret;
	/* 0xa0 CTRL_PWR_MGMT = 0x200: encender la salida */
	return ofdrm_i2c_write_multi(a, out->tx_addr, FS453_REG_CTRL_PWR_MGMT,
				     0x200, 2);
}

/*
 * ADV7171: codificador de TV SD.  El firmware tiene las cuatro
 * secuencias (VIOP_adv7171CompositeNtscAwake / ...SvideoNtscAwake /
 * ...CompositePalAwake / ...SvideoPalAwake); las de compuesto y S-Video
 * sólo se diferencian en los registros 0x01 y 0x03.
 */
static int ofdrm_adv7171_set_mode(struct ofdrm_output *out, bool ntsc)
{
	struct i2c_adapter *a = out->enc;
	u8 addr = out->adv7171_addr;
	bool svideo = sd_svideo != 0;
	int ret;

	if (!a)
		return -ENODEV;

	/* 0x00: modo (0x10 = NTSC, 0x11 = PAL) */
	ret = ofdrm_i2c_write_byte(a, addr, ADV7171_REG_MODE0, ntsc ? 0x10 : 0x11);
	if (ret)
		return ret;
	ret = ofdrm_i2c_write_byte(a, addr, 0x09, ntsc ? 0x16 : 0xcb);
	if (ret)
		return ret;
	ret = ofdrm_i2c_write_byte(a, addr, 0x0a, ntsc ? 0x7c : 0x8a);
	if (ret)
		return ret;
	ret = ofdrm_i2c_write_byte(a, addr, 0x0b, ntsc ? 0xf0 : 0x09);
	if (ret)
		return ret;
	ret = ofdrm_i2c_write_byte(a, addr, 0x0c, ntsc ? 0x21 : 0x2a);
	if (ret)
		return ret;
	/* 0x01: 0x68 compuesto, 0x60 S-Video */
	ret = ofdrm_i2c_write_byte(a, addr, 0x01, svideo ? 0x60 : 0x68);
	if (ret)
		return ret;
	/* 0x03: 0x08 compuesto, 0x00 S-Video */
	ret = ofdrm_i2c_write_byte(a, addr, 0x03, svideo ? 0x00 : 0x08);
	if (ret)
		return ret;
	ret = ofdrm_i2c_write_byte(a, addr, 0x04, 0x10);
	if (ret)
		return ret;
	ret = ofdrm_i2c_write_byte(a, addr, 0x02, 0x00);
	if (ret)
		return ret;
	ret = ofdrm_i2c_write_byte(a, addr, 0x07, 0x00);
	if (ret)
		return ret;
	ret = ofdrm_i2c_write_byte(a, addr, 0x08, 0x00);
	if (ret)
		return ret;
	return ofdrm_i2c_write_byte(a, addr, ADV7171_REG_SUB_CARRIER_PHASE, 0x00);
}

/* --------------------------------------------------------------------- */
/*
 * Conectores DRM.  Cada salida del HDX es un conector estandar, con su
 * EDID, su codificador y su ruta de programacion.
 */

/*
 * DVI-I: la salida es digital (DVI-D) o analogica (DVI-A) segun el monitor,
 * como en los demas drivers de DRM con DVI-I: lo fuerza el usuario con
 * "video=DVI-I-1:D" o con "on-digital" en el status del sysfs
 * (DRM_FORCE_ON_DIGITAL), y si no, lo dice el bit de entrada digital del
 * EDID (byte 20).  Sin EDID ni forzado queda lo ultimo que se supo.  El
 * resultado sale en la propiedad estandar "subconnector".
 */
static void ofdrm_output_update_subconnector(struct ofdrm_output *out,
					     const struct edid *edid)
{
	struct drm_connector *connector = &out->connector;
	struct drm_property *prop =
		connector->dev->mode_config.dvi_i_subconnector_property;
	bool digital;

	if (out->type != DRM_MODE_CONNECTOR_DVII)
		return;

	if (connector->force == DRM_FORCE_ON_DIGITAL)
		digital = true;
	else if (edid)
		digital = edid->input & DRM_EDID_INPUT_DIGITAL;
	else if (connector->force == DRM_FORCE_ON)
		digital = false;
	else
		return;

	out->de = digital ? OFDRM_DE_PASS_THRU : OFDRM_DE_FORCE_NO;
	if (prop)
		drm_object_property_set_value(&connector->base, prop,
					      digital ? DRM_MODE_SUBCONNECTOR_DVID :
							DRM_MODE_SUBCONNECTOR_DVIA);
}

static enum drm_connector_status
ofdrm_connector_detect(struct drm_connector *connector, bool force)
{
	struct ofdrm_output *out = to_ofdrm_output(connector);
	u8 buf[EDID_LENGTH];

	/* la RCA no detecta la carga: no se sabe si hay una TV */
	if (out->kind != OFDRM_OUT_DVI)
		return connector_status_unknown;

	/*
	 * Hay monitor si se pudo rutear el DDC y leer un EDID valido: las
	 * tomas DVI-I del HDX no llevan el HPD a ningun registro ni
	 * interrupcion, el firmware de Polycom tambien detectaba por el EDID
	 * (docs/hdx-fisico/catalogo/19-deteccion-monitor.md).
	 *
	 * El EDID se publica aca y no solo en get_modes(): si cambia (otro
	 * monitor enchufado entre dos sondeos) sube el epoch del conector y
	 * el helper de sondeo manda el evento de hotplug aunque el estado
	 * siga siendo "connected".
	 */
	if (ofdrm_output_read_edid(out, buf) == 0) {
		out->edid_valid = true;
		drm_connector_update_edid_property(connector, (const struct edid *)buf);
		ofdrm_output_update_subconnector(out, (const struct edid *)buf);
		return connector_status_connected;
	}
	out->edid_valid = false;
	drm_connector_update_edid_property(connector, NULL);

	return connector_status_disconnected;
}

static int ofdrm_connector_helper_get_modes(struct drm_connector *connector)
{
	struct ofdrm_output *out = to_ofdrm_output(connector);
	struct ofdrm_device *odev = out->odev;
	int count = 0;

	/* EDID real del monitor, ruteando la DDC con el DRAKE. */
	if (out->ddc) {
		u8 *buf = kmalloc(EDID_LENGTH, GFP_KERNEL);

		if (buf) {
			if (ofdrm_output_read_edid(out, buf) == 0) {
				struct edid *edid = (struct edid *)buf;

				drm_connector_update_edid_property(connector, edid);
				count = drm_add_edid_modes(connector, edid);
				out->edid_valid = count > 0;
				ofdrm_output_update_subconnector(out, edid);
			}
			kfree(buf);
		}
		if (count)
			return count;
	}
	ofdrm_output_update_subconnector(out, NULL);

	/* Sin EDID: caemos al modo del framebuffer de firmware. */
	return drm_connector_helper_get_modes_fixed(connector, &odev->mode);
}

/*
 * Si el monitor cambio de DVI-A a DVI-D (o al reves) hay que reprogramar el
 * transmisor y el Gipper aunque el modo sea el mismo: se pide el modeset.
 */
static int ofdrm_connector_helper_atomic_check(struct drm_connector *connector,
						struct drm_atomic_state *state)
{
	struct ofdrm_output *out = to_ofdrm_output(connector);
	struct drm_connector_state *conn_state =
		drm_atomic_get_new_connector_state(state, connector);
	struct drm_crtc_state *crtc_state;

	if (!conn_state->crtc || out->de == out->hw_de)
		return 0;

	crtc_state = drm_atomic_get_new_crtc_state(state, conn_state->crtc);
	if (crtc_state)
		crtc_state->connectors_changed = true;

	return 0;
}

/*
 * Las tomas DVI-I sacan el timing del escalador 9450, que sólo conoce los
 * modos de su tabla (la vidmodetable de vhad.ko: 640x480 ... 1920x1080, sin
 * 1440x900 ni 1366x768) y a 60 Hz.  Los demás modos del EDID se descartan
 * aquí, como hace cualquier driver con su hardware: el helper de sondeo los
 * poda y fbdev y las apps eligen el mejor modo que sí se puede sacar.
 */
static enum drm_mode_status
ofdrm_connector_helper_mode_valid(struct drm_connector *connector,
				  struct drm_display_mode *mode)
{
	struct ofdrm_output *out = to_ofdrm_output(connector);
	struct ofdrm_device *odev = out->odev;
	int hz = drm_mode_vrefresh(mode);

	if (out->kind != OFDRM_OUT_DVI || !odev->fpga_rw)
		return MODE_OK;
	if (!ofdrm_9450_mode_code(mode->hdisplay, mode->vdisplay))
		return MODE_NOMODE;
	if (hz < 59 || hz > 61)
		return MODE_VSYNC;
	return MODE_OK;
}

static const struct drm_connector_helper_funcs ofdrm_connector_helper_funcs = {
	.get_modes = ofdrm_connector_helper_get_modes,
	.mode_valid = ofdrm_connector_helper_mode_valid,
	.atomic_check = ofdrm_connector_helper_atomic_check,
};

static const struct drm_connector_funcs ofdrm_connector_funcs = {
	.reset = drm_atomic_helper_connector_reset,
	.detect = ofdrm_connector_detect,
	.fill_modes = drm_helper_probe_single_connector_modes,
	.destroy = drm_connector_cleanup,
	.atomic_duplicate_state = drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state = drm_atomic_helper_connector_destroy_state,
};


/* --------------------------------------------------------------------- */
/*
 * Codificadores: uno por salida.  Al hacer el modeset se programan (en este
 * orden) el crossbar Drake, el crossbar Gipper (DE del cable y OUT-SELECT),
 * el timing de la salida y el transmisor.
 *
 * El timing de una salida DVI lo pone el escalador 9450 de la fuente (por
 * HSI) y el CH7303 el transmisor; el de una salida SD lo ponen el FS453 y el
 * ADV7171 (por I2C) y NO se toca ningun 9450 (son caminos distintos del
 * hardware).
 */
static void ofdrm_video_apply(struct ofdrm_output *out);

/*
 * Programa el hardware de una salida para su ultimo modeset (cur_mode,
 * cur_src): crossbars, timing y transmisor.  Con la ruta "video" ademas la
 * entrada HDAM (el DaVinci) en el plano de video y el OSD transparente.
 */
static void ofdrm_output_program(struct ofdrm_output *out)
{
	struct ofdrm_device *odev = out->odev;
	struct drm_device *dev = &odev->dev;
	struct drm_display_mode *mode = &out->cur_mode;
	struct ofdrm_source *src = out->cur_src;
	bool digital = out->de == OFDRM_DE_PASS_THRU;
	bool sec = src && src->index != 0;
	int ret;

	out->hw_de = out->de;
	out->sel_cur = 0;	/* el modeset reescribe el OUT-SELECT */

	/*
	 * Los crossbars son de todas las salidas (el 0x03 del Gipper es un
	 * registro global que se lee y se reescribe): el modeset de otra
	 * salida (otro CRTC, commit no bloqueante) no puede intercalarse.
	 */
	mutex_lock(&odev->xbar_lock);

	/* 1. el crossbar Drake: cada monitor elige su fuente (MAIN o SEC) */
	ofdrm_drake_set_route(out, sec);

	/*
	 * 2. el crossbar Gipper: el Data Enable del cable (digital o
	 *    analogico) y el OUT-SELECT (que plano va a MAIN y cual a SEC).
	 */
	ofdrm_gipper_set_de(out, out->de);
	if (src)
		ofdrm_gipper_set_route(out, src, out->de);

	mutex_unlock(&odev->xbar_lock);

	/* 3. el timing y el transmisor de esta salida */
	if (out->kind == OFDRM_OUT_SD) {
		/* SD: el FS453 escala a los timings de TV y el ADV7171 codifica */
		ret = ofdrm_fs453_set_mode(out, mode);
		if (ret)
			drm_warn(dev, "MON%u: el FS453 no responde (r=%d)\n",
				 out->mon_num, ret);
		ret = ofdrm_adv7171_set_mode(out, ofdrm_fs453_ntsc(mode));
		if (ret)
			drm_warn(dev, "MON%u: el ADV7171 no responde (r=%d)\n",
				 out->mon_num, ret);
		drm_info(dev, "MON%u (RCA): FS453+ADV7171 programados para %ux%u\n",
			 out->mon_num, mode->hdisplay, mode->vdisplay);
		return;
	}

	/* DVI: el 9450 de la fuente pone el timing, el CH7303 el transmisor */
	if (src)
		ofdrm_set_scaler(src, mode->hdisplay, mode->vdisplay);
	ret = ofdrm_ths7303_set_dc_mode(out);
	if (ret)
		drm_warn(dev, "MON%u: el THS7303 no responde (r=%d)\n",
			 out->mon_num, ret);
	ret = ofdrm_ch7303_set_mode(out, mode, digital);
	odev->n_txmode++;
	if (ret)
		drm_warn(dev, "MON%u: el CH7303 no responde (r=%d)\n",
			 out->mon_num, ret);
	else
		drm_info(dev, "MON%u (DVI): CH7303 programado para %ux%u (%s)\n",
			 out->mon_num, mode->hdisplay, mode->vdisplay,
			 digital ? "dvi-d" : "dvi-a");

	/*
	 * 4. la DDC: el firmware encamina el bus al monitor de la tarjeta y
	 *    al otro y lee el EDID de cada uno (asi sabe la resolucion que
	 *    Announces el monitor).  Con el cable analogico no lo hace.
	 */
	if (digital)
		ofdrm_drake_edid_scan(out);

	if (odev->route == OFDRM_ROUTE_VIDEO && src) {
		/* un modeset con la ruta "video": el OSD queda transparente */
		odev->reveal = true;
		ofdrm_video_apply(out);
		odev->reveal = false;
	}
}

static void ofdrm_encoder_helper_atomic_mode_set(struct drm_encoder *encoder,
						 struct drm_crtc_state *crtc_state,
						 struct drm_connector_state *conn_state)
{
	struct ofdrm_output *out = to_ofdrm_output_encoder(encoder);

	drm_mode_copy(&out->cur_mode, &crtc_state->mode);
	out->cur_src = conn_state->crtc ? to_ofdrm_source(conn_state->crtc) : NULL;
	out->cur_valid = true;

	/* con la ruta "manual" la maneja el usuario (hdxreg, i2cset) */
	if (out->odev->route == OFDRM_ROUTE_MANUAL)
		return;
	ofdrm_output_program(out);
}

/* ---------------------------------------------------------------------- */
/*
 * La ruta "video": la entrada HDAM del Gipper (el VPIF del DaVinci que tiene
 * el display, docs/hdx-fisico/diseno-drivers/26) en el plano de video del
 * 9450 de la fuente de la salida, con el OSD de esa fuente transparente
 * (el OSD va ENCIMA del video).  Valores medidos en el HDX real.
 */
#define GIPPER_IN_HDAM		4	/* IN-SELECT 0x10 + 4 */
#define GIPPER_SRC_HDAM		0x15	/* fuente HDAM en el OUT-SELECT */
#define OFDRM_VIN_OFF		-1	/* sin video: el OSD de la fuente */
#define OFDRM_VIN_HDAM		4	/* 0..3 = DSP0..3 (los DM642) */
#define HSI_9450_WIN_A_SIZE	3	/* 0x11d [3, w, h, x, y] */
#define HSI_9450_WIN_A_ON	1	/* 0x11d [1, on] */
#define HSI_9450_WIN_B_ON	0x29	/* 0x11d [0x29, on]: PiP; encendido pinta negro */

/*
 * Pone en cero (transparente) las filas [0, rows) de las dos zonas del OSD.
 * Son ~16 MB: los lleva el eLo DMA desde un bloque en cero y la CPU duerme
 * mientras tanto; sin DMA (o si falla) sigue la CPU de a OFDRM_CPU_CHUNK.
 */
static void ofdrm_osd_clear(struct ofdrm_device *odev, struct ofdrm_source *src,
			    unsigned int rows)
{
	unsigned int os = osd_stride ? osd_stride : odev->pitch;
	unsigned int zone;
	bool dma;

	if (!src->osd || !odev->fpga_ctrl)
		return;
	mutex_lock(&odev->hsi_lock);
	dma = odev->zero && odev->scanout_chan && odev->osd_bus[src->index];
	for (zone = 0; zone < 2; zone++) {
		u32 a = (u32)osd_base + zone * OFDRM_OSD_FLIP_ROWS * os;
		u32 end = a + rows * os;

		while (a < end) {
			u32 chunk = min(end, (a & ~0x7fffffu) + 0x800000) - a;

			chunk = min_t(u32, chunk, dma ? OFDRM_ZERO_SIZE : OFDRM_CPU_CHUNK);
			ofdrm_set_hsi_page(odev, src, a);
			if (dma && ofdrm_dma_copy(odev, odev->zero_dma,
						  odev->osd_bus[src->index] + (a & 0x7ffffc),
						  chunk)) {
				pr_warn_ratelimited("borrado del OSD por DMA fallo; sigo por la CPU\n");
				dma = false;
				continue;	/* esta misma parte, por la CPU */
			}
			if (!dma)
				memset_io(src->osd + (a & 0x7ffffc), 0, chunk);
			a += chunk;
			/* también con DMA: si ya terminó, esperarlo no cede la CPU */
			cond_resched();
		}
	}
	ofdrm_restore_hsi_page(odev, src);
	src->prev_y0 = 0;
	src->prev_y1 = rows;
	/* las dos zonas quedaron en cero: los dos próximos cambios de zona, enteros */
	ofdrm_osd_stale(src);
	mutex_unlock(&odev->hsi_lock);
}

static void ofdrm_osd_show_src(struct ofdrm_device *odev, unsigned int i);

static void ofdrm_video_apply(struct ofdrm_output *out)
{
	struct ofdrm_device *odev = out->odev;
	struct ofdrm_source *src = out->cur_src;
	unsigned int mw = out->cur_mode.hdisplay, mh = out->cur_mode.vdisplay;
	unsigned int w, h, x, y, vw, vh;
	u16 win[5], on[2] = { HSI_9450_WIN_A_ON, 1 }, pip[2] = { HSI_9450_WIN_B_ON, 0 };
	int vin;
	u8 in, sel;

	if (out->kind != OFDRM_OUT_DVI || !src || !out->gipper)
		return;
	vin = odev->vin[src->index];
	if (vin == OFDRM_VIN_OFF) {
		/* esta fuente no lleva video: su OSD, con la ruta de siempre */
		ofdrm_osd_show_src(odev, src->index);
		return;
	}
	vw = odev->video_w[src->index];
	vh = odev->video_h[src->index];

	/*
	 * El orden evita destellos: el video se prepara DEBAJO del OSD (que
	 * sigue opaco), y recién al final el OSD se vuelve transparente.
	 * Nada de esto toca el timing del monitor (ni SetMode ni CH7303), y
	 * cada registro se escribe sólo si cambia.
	 *
	 * 1. Gipper: la entrada (la HDAM o el DSPn), al puerto de esta salida
	 *    (DE pass-thru).  La HDAM se elige con 0x15 en el OUT-SELECT
	 *    (medido); los DSPn con su número, como la ruta "auto"
	 *    (gipperInputMap del avc).
	 */
	in = vin == OFDRM_VIN_HDAM ? GIPPER_IN_HDAM : vin;
	sel = 0x80 | (OFDRM_DE_PASS_THRU << 5) |
	      (vin == OFDRM_VIN_HDAM ? GIPPER_SRC_HDAM : vin);
	if (out->sel_cur != sel) {
		mutex_lock(&odev->xbar_lock);
		ofdrm_gipper_init_inputs(out);
		ofdrm_i2c_write_byte(out->gipper, out->gipper_addr,
				     GIPPER_REG_IN_SELECT + in, 0x80);
		ofdrm_i2c_write_byte(out->gipper, out->gipper_addr,
				     GIPPER_REG_OUT_SELECT + out->gipper_out, sel);
		mutex_unlock(&odev->xbar_lock);
		out->sel_cur = sel;
		odev->n_xbar++;
	}

	/*
	 * 2. 9450: ventana A = el video ajustado al modo sin deformar, B
	 *    apagada.  El 9450 escala la entrada entera (la del VPIF) a la
	 *    ventana: el tamaño del video sólo cambia la ventana, nunca el modo.
	 */
	if (odev->vwin_manual) {
		w = odev->vwin_w; h = odev->vwin_h; x = odev->vwin_x; y = odev->vwin_y;
	} else {
		w = mw;
		h = vw ? mw * vh / vw : mh;
		if (h > mh) {
			h = mh;
			w = mh * vw / vh;
		}
		x = (mw - w) / 2;
		y = (mh - h) / 2;
	}
	win[0] = HSI_9450_WIN_A_SIZE; win[1] = w; win[2] = h; win[3] = x; win[4] = y;
	if (odev->fpga_rw && (!src->win_valid || memcmp(win, src->win_cur, sizeof(win)))) {
		if (!src->win_valid)
			ofdrm_9450_cmd(odev, src->index, 0x11d, pip, 2);
		ofdrm_9450_cmd(odev, src->index, 0x11d, win, 5);
		if (!src->win_valid)
			ofdrm_9450_cmd(odev, src->index, 0x11d, on, 2);
		memcpy(src->win_cur, win, sizeof(win));
		src->win_valid = true;
		odev->n_win++;
		drm_info(&odev->dev, "MON%u: video de %s en %ux%u+%u+%u (modo %ux%u)\n",
			 out->mon_num, vin == OFDRM_VIN_HDAM ? "la HDAM" : vin == 0 ? "DSP0" :
			 vin == 1 ? "DSP1" : vin == 2 ? "DSP2" : "DSP3", w, h, x, y, mw, mh);
	}

	/*
	 * 3. el OSD de la fuente, transparente: se ve el video.  Sólo al
	 *    entrar en el video (otra ruta o entrada): un cambio de tamaño no
	 *    vuelve a esconder un "osd show" pedido encima del video.
	 */
	if (odev->reveal && !odev->osd_hidden[src->index]) {
		odev->osd_hidden[src->index] = true;
		ofdrm_osd_clear(odev, src, mh);
	}
}

/*
 * Sin video en esta salida (ruta "auto" o la fuente sin entrada): el OSD
 * opaco primero (tapa lo que haya debajo) y después el Gipper vuelve a la
 * fuente de siempre.  Tampoco toca el timing del monitor.
 */
static void ofdrm_video_leave(struct ofdrm_output *out)
{
	struct ofdrm_device *odev = out->odev;
	struct ofdrm_source *src = out->cur_src;
	u8 sel;

	if (out->kind != OFDRM_OUT_DVI || !src)
		return;
	ofdrm_osd_show_src(odev, src->index);
	if (!out->gipper)
		return;
	sel = (u8)(((out->de & 0x07) << 5) | 0x80 | (src->index & 0x1f));
	if (out->sel_cur != sel) {
		mutex_lock(&odev->xbar_lock);
		ofdrm_gipper_set_route(out, src, out->de);
		mutex_unlock(&odev->xbar_lock);
		out->sel_cur = sel;
		odev->n_xbar++;
	}
}

/*
 * Aplica la ruta pedida por /dev/hdxvideo a las salidas, de una vez y sólo
 * con lo que cambia (crossbar, ventana del 9450, OSD).  NO reprograma el
 * modo: el timing del monitor lo eligen el EDID/hotplug (el modeset) o un
 * "reapply" explícito; el contenido nunca lo cambia.
 */
static void ofdrm_route_apply(struct ofdrm_device *odev)
{
	unsigned int i;

	if (odev->route == OFDRM_ROUTE_MANUAL)
		return;
	odev->n_route++;
	for (i = 0; i < ARRAY_SIZE(odev->outputs); i++) {
		struct ofdrm_output *out = &odev->outputs[i];

		if (!out->cur_valid || !out->cur_src)
			continue;
		if (odev->route == OFDRM_ROUTE_VIDEO &&
		    odev->vin[out->cur_src->index] != OFDRM_VIN_OFF)
			ofdrm_video_apply(out);
		else
			ofdrm_video_leave(out);
	}
}

/* Vuelve a programar todas las salidas activas (con los locks de modeset). */
static void ofdrm_reapply(struct ofdrm_device *odev)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(odev->outputs); i++) {
		struct ofdrm_output *out = &odev->outputs[i];

		if (!out->cur_valid || !out->cur_src)
			continue;
		if (odev->route != OFDRM_ROUTE_MANUAL) {
			/* el 9450 se reprograma aunque el modo no haya cambiado */
			out->cur_src->scaler_w = 0;
			out->cur_src->scaler_h = 0;
			ofdrm_output_program(out);
		}
	}
}

/* El OSD de una fuente otra vez a la vista: se repinta desde el buffer intermedio. */
static void ofdrm_osd_show_src(struct ofdrm_device *odev, unsigned int i)
{
	struct ofdrm_source *src = &odev->sources[i];

	struct drm_plane_state *ps = src->plane.state;

	if (!odev->osd_hidden[i])
		return;
	odev->osd_hidden[i] = false;
	if (!ps || !ps->visible)
		return;
	mutex_lock(&odev->hsi_lock);
	ofdrm_osd_stale(src);
	/*
	 * Sólo si el staging tiene todavía la imagen entera de esta fuente;
	 * si no, el próximo cuadro (y el siguiente) la llevan entera.
	 */
	if (ofdrm_rows_owned(odev, ps->dst.y1, ps->dst.y2, i)) {
		src->prev_y0 = 0;
		src->prev_y1 = odev->mode.vdisplay;
		ofdrm_scanout_hsi(odev, src, 0, odev->mode.vdisplay);
	}
	mutex_unlock(&odev->hsi_lock);
}

static void ofdrm_osd_show(struct ofdrm_device *odev)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(odev->sources); i++)
		ofdrm_osd_show_src(odev, i);
}

static const char * const ofdrm_vin_names[] = { "dsp0", "dsp1", "dsp2", "dsp3", "hdam" };

/* "main" | "sec" -> 0 | 1, o -1 */
static int ofdrm_src_arg(const char *a)
{
	if (!strcmp(a, "main"))
		return 0;
	if (!strcmp(a, "sec"))
		return 1;
	return -1;
}

static const char * const ofdrm_route_names[] = { "auto", "manual", "video" };

/*
 * /dev/hdxvideo: el canal de control de la ruta de video del HDX.
 *
 *   route auto|manual|video   quien maneja la ruta (ver el README)
 *   window auto | window W H X Y   la ventana del video en el 9450
 *   size W H                  el tamaño del video de las dos fuentes (1280x720)
 *   size main|sec W H         el de una fuente
 *   input main|sec hdam|dsp0..3|off   qué entrada del Gipper lleva el video
 *                             de esa fuente con la ruta "video" (por
 *                             defecto hdam en las dos: el DVI 2 en espejo);
 *                             off = esa fuente muestra su OSD
 *   osd show|hide             la consola encima del video, o transparente
 *   reapply                   reprograma todo con el modo actual (el único
 *                             comando que vuelve a poner el modo del 9450)
 *   background off|on         el logo de fábrica de los dos 9450 (0x11d [0x10, x])
 *
 * Varios comandos en una sola escritura, separados por ';' o '\n', se
 * aplican juntos: primero se actualiza el estado y después el hardware una
 * sola vez, sólo con lo que cambió (ofdrm_route_apply).  Ningún comando
 * salvo "reapply" toca el timing del monitor (SetMode del 9450, CH7303).
 *
 * read() devuelve el estado y los contadores.  Todo bajo los locks de
 * modeset de DRM.
 */
static int ofdrm_ctl_one(struct ofdrm_device *odev, char *cmd, bool *dirty,
			 bool *reveal, int *osd, bool *full)
{
	char arg[16], arg2[16];
	unsigned int a, b, c, d, i;
	int si;

	if (sscanf(cmd, "route %15s", arg) == 1) {
		for (i = 0; i < ARRAY_SIZE(ofdrm_route_names); i++)
			if (!strcmp(arg, ofdrm_route_names[i]))
				break;
		if (i == ARRAY_SIZE(ofdrm_route_names))
			return -EINVAL;
		if (odev->route != i)
			*reveal = true;
		odev->route = i;
		*dirty = true;
	} else if (!strcmp(cmd, "window auto")) {
		odev->vwin_manual = false;
		*dirty = true;
	} else if (sscanf(cmd, "window %u %u %u %u", &a, &b, &c, &d) == 4) {
		odev->vwin_manual = true;
		odev->vwin_w = a; odev->vwin_h = b; odev->vwin_x = c; odev->vwin_y = d;
		*dirty = true;
	} else if (sscanf(cmd, "size %u %u", &a, &b) == 2 && a && b) {
		odev->video_w[0] = odev->video_w[1] = a;
		odev->video_h[0] = odev->video_h[1] = b;
		*dirty = true;
	} else if (sscanf(cmd, "size %15s %u %u", arg, &a, &b) == 3 && a && b &&
		   (si = ofdrm_src_arg(arg)) >= 0) {
		odev->video_w[si] = a;
		odev->video_h[si] = b;
		*dirty = true;
	} else if (sscanf(cmd, "input %15s %15s", arg, arg2) == 2 &&
		   (si = ofdrm_src_arg(arg)) >= 0) {
		for (i = 0; i < ARRAY_SIZE(ofdrm_vin_names); i++)
			if (!strcmp(arg2, ofdrm_vin_names[i]))
				break;
		if (i < ARRAY_SIZE(ofdrm_vin_names))
			odev->vin[si] = i;
		else if (!strcmp(arg2, "off"))
			odev->vin[si] = OFDRM_VIN_OFF;
		else
			return -EINVAL;
		*reveal = true;
		*dirty = true;
	} else if (!strcmp(cmd, "osd show")) {
		*osd = 1;
	} else if (!strcmp(cmd, "osd hide")) {
		*osd = 0;
	} else if (!strcmp(cmd, "reapply")) {
		*full = true;
	} else if (!strcmp(cmd, "background off") || !strcmp(cmd, "background on")) {
		bool on = !strcmp(cmd, "background on");
		int r;

		if (!odev->fpga_rw)
			return -ENODEV;
		odev->bg_state = on;
		/* el 0x11d no se cruza con un SetFrameBuffer del doble buffer */
		mutex_lock(&odev->hsi_lock);
		for (i = 0; i < ARRAY_SIZE(odev->sources); i++) {
			r = ofdrm_9450_background(odev, i, on);
			if (r < 0)
				drm_warn(&odev->dev, "escalador 9450 #%u: background %s: %d\n",
					 i, on ? "on" : "off", r);
		}
		mutex_unlock(&odev->hsi_lock);
	} else {
		return -EINVAL;
	}
	return 0;
}

static ssize_t ofdrm_ctl_write(struct file *f, const char __user *ubuf,
			       size_t n, loff_t *off)
{
	struct ofdrm_device *odev = container_of(f->private_data, struct ofdrm_device, ctl);
	struct drm_device *dev = &odev->dev;
	bool dirty = false, reveal = false, full = false;
	char buf[256], *p, *cmd;
	int osd = -1, r;
	unsigned int i;

	if (n >= sizeof(buf))
		return -EINVAL;
	if (copy_from_user(buf, ubuf, n))
		return -EFAULT;
	buf[n] = '\0';

	drm_modeset_lock_all(dev);
	p = buf;
	while ((cmd = strsep(&p, ";\n"))) {
		cmd = strim(cmd);
		if (!*cmd)
			continue;
		r = ofdrm_ctl_one(odev, cmd, &dirty, &reveal, &osd, &full);
		if (r) {
			drm_modeset_unlock_all(dev);
			return r;
		}
	}
	if (full) {
		ofdrm_reapply(odev);
	} else if (dirty) {
		odev->reveal = reveal;
		ofdrm_route_apply(odev);
		odev->reveal = false;
	}
	if (osd == 1) {
		ofdrm_osd_show(odev);
	} else if (osd == 0) {
		for (i = 0; i < ARRAY_SIZE(odev->outputs); i++) {
			struct ofdrm_output *out = &odev->outputs[i];

			if (out->cur_valid && out->cur_src &&
			    !odev->osd_hidden[out->cur_src->index]) {
				odev->osd_hidden[out->cur_src->index] = true;
				ofdrm_osd_clear(odev, out->cur_src, out->cur_mode.vdisplay);
			}
		}
	}
	drm_modeset_unlock_all(dev);
	return n;
}

static ssize_t ofdrm_ctl_read(struct file *f, char __user *ubuf, size_t n, loff_t *off)
{
	struct ofdrm_device *odev = container_of(f->private_data, struct ofdrm_device, ctl);
	char buf[512];
	int len, i;

	len = scnprintf(buf, sizeof(buf), "route %s\nsize %u %u\nsize sec %u %u\n"
			"input main %s\ninput sec %s\nwindow %s",
			ofdrm_route_names[odev->route], odev->video_w[0], odev->video_h[0],
			odev->video_w[1], odev->video_h[1],
			odev->vin[0] < 0 ? "off" : ofdrm_vin_names[odev->vin[0]],
			odev->vin[1] < 0 ? "off" : ofdrm_vin_names[odev->vin[1]],
			odev->vwin_manual ? "" : "auto");
	if (odev->vwin_manual)
		len += scnprintf(buf + len, sizeof(buf) - len, "%u %u %u %u",
				 odev->vwin_w, odev->vwin_h, odev->vwin_x, odev->vwin_y);
	len += scnprintf(buf + len, sizeof(buf) - len, "\nosd %s %s\n",
			 odev->osd_hidden[0] ? "hide" : "show",
			 odev->osd_hidden[1] ? "hide" : "show");
	len += scnprintf(buf + len, sizeof(buf) - len, "background %s\n",
			 odev->bg_state < 0 ? "-" : odev->bg_state ? "on" : "off");
	len += scnprintf(buf + len, sizeof(buf) - len,
			 "count setmode %u txmode %u route %u window %u xbar %u\n",
			 odev->n_setmode, odev->n_txmode, odev->n_route, odev->n_win,
			 odev->n_xbar);
	for (i = 0; i < ARRAY_SIZE(odev->outputs); i++) {
		struct ofdrm_output *out = &odev->outputs[i];

		if (out->cur_valid)
			len += scnprintf(buf + len, sizeof(buf) - len,
					 "MON%u %ux%u fuente %s\n", out->mon_num,
					 out->cur_mode.hdisplay, out->cur_mode.vdisplay,
					 !out->cur_src ? "-" : out->cur_src->index ? "SEC" : "MAIN");
	}
	return simple_read_from_buffer(ubuf, n, off, buf, len);
}

static const struct file_operations ofdrm_ctl_fops = {
	.owner = THIS_MODULE,
	.write = ofdrm_ctl_write,
	.read = ofdrm_ctl_read,
	.llseek = noop_llseek,
};

static const struct drm_encoder_helper_funcs ofdrm_encoder_helper_funcs = {
	.atomic_mode_set = ofdrm_encoder_helper_atomic_mode_set,
};

/* Soltar los adaptadores i2c tomados con i2c_get_adapter() (drmm). */
static void ofdrm_put_i2c(struct drm_device *dev, void *data)
{
	struct ofdrm_device *odev = data;
	size_t i;

	for (i = 0; i < ARRAY_SIZE(odev->outputs); i++) {
		struct ofdrm_output *out = &odev->outputs[i];

		i2c_put_adapter(out->ddc);
		i2c_put_adapter(out->gipper);
		i2c_put_adapter(out->tx);
		i2c_put_adapter(out->amp);
		i2c_put_adapter(out->enc);
	}
}

/*
 * El chip I2C al que apunta la phandle "prop" de "np": su bus (con una
 * referencia) y su direccion.  Sin la propiedad, la salida va sin ese chip
 * (0).  Si el cliente todavia no existe (el bus o el mux pca954x cargan
 * despues que este driver), -EPROBE_DEFER.
 */
static int ofdrm_of_i2c_chip(struct device_node *np, const char *prop,
			     struct i2c_adapter **adap, u8 *addr)
{
	struct device_node *chip;
	struct i2c_client *client;

	chip = of_parse_phandle(np, prop, 0);
	if (!chip)
		return 0;
	client = of_find_i2c_device_by_node(chip);
	of_node_put(chip);
	if (!client)
		return -EPROBE_DEFER;

	*adap = i2c_get_adapter(i2c_adapter_id(client->adapter));
	*addr = client->addr;
	put_device(&client->dev);

	return *adap ? 0 : -EPROBE_DEFER;
}

/*
 * Los chips I2C de las salidas, del device tree.  El nodo del display
 * tiene un subnodo por salida (reg = 0 MON1, 1 MON2, 2 MON3) con las
 * phandles de sus chips, que viven en el canal del mux donde estan de
 * verdad:
 *
 *	display@f800000 {
 *		polycom,drake = <&drake>;	   crossbar + router de la DDC
 *		polycom,gipper = <&gipper>;	   crossbar de las fuentes
 *		output@0 {
 *			reg = <0>;
 *			polycom,transmitter = <&ch7303_mon1>;
 *			polycom,amplifier = <&ths7303_mon1>;
 *		};
 *		...
 *		output@2 {
 *			reg = <2>;
 *			polycom,transmitter = <&fs453>;
 *			polycom,tv-encoder = <&adv7171>;
 *		};
 *	};
 *
 * La ROM EDID del monitor esta detras del Drake, en su mismo bus.  Los
 * numeros de bus no se usan: dependen del orden de probe.
 */
static int ofdrm_get_i2c(struct ofdrm_device *odev)
{
	struct device_node *np = odev->dev.dev->of_node;
	struct device_node *onp;
	int ret;

	ret = drmm_add_action_or_reset(&odev->dev, ofdrm_put_i2c, odev);
	if (ret)
		return ret;

	for_each_child_of_node(np, onp) {
		struct ofdrm_output *out;
		u32 idx;

		if (!of_node_name_eq(onp, "output") ||
		    of_property_read_u32(onp, "reg", &idx) ||
		    idx >= ARRAY_SIZE(odev->outputs))
			continue;
		out = &odev->outputs[idx];

		ret = ofdrm_of_i2c_chip(np, "polycom,drake", &out->ddc, &out->drake_addr);
		if (!ret)
			ret = ofdrm_of_i2c_chip(np, "polycom,gipper", &out->gipper,
						&out->gipper_addr);
		if (!ret)
			ret = ofdrm_of_i2c_chip(onp, "polycom,transmitter", &out->tx,
						&out->tx_addr);
		if (!ret)
			ret = ofdrm_of_i2c_chip(onp, "polycom,amplifier", &out->amp,
						&out->amp_addr);
		if (!ret)
			ret = ofdrm_of_i2c_chip(onp, "polycom,tv-encoder", &out->enc,
						&out->adv7171_addr);
		if (ret) {
			of_node_put(onp);
			return dev_err_probe(odev->dev.dev, ret,
					     "salida %u: falta un chip I2C del device tree\n",
					     idx);
		}
	}

	return 0;
}

static const struct drm_mode_config_funcs ofdrm_mode_config_funcs = {
	.fb_create = drm_gem_fb_create_with_dirty,
	.atomic_check = drm_atomic_helper_check,
	.atomic_commit = drm_atomic_helper_commit,
};

/*
 * Init / Cleanup
 */

static const struct ofdrm_device_funcs ofdrm_unknown_device_funcs = {
};

static const struct ofdrm_device_funcs ofdrm_mach64_device_funcs = {
	.cmap_ioremap = ofdrm_mach64_cmap_ioremap,
	.cmap_write = ofdrm_mach64_cmap_write,
};

static const struct ofdrm_device_funcs ofdrm_rage128_device_funcs = {
	.cmap_ioremap = ofdrm_rage128_cmap_ioremap,
	.cmap_write = ofdrm_rage128_cmap_write,
};

static const struct ofdrm_device_funcs ofdrm_rage_m3a_device_funcs = {
	.cmap_ioremap = ofdrm_rage_m3a_cmap_ioremap,
	.cmap_write = ofdrm_rage_m3a_cmap_write,
};

static const struct ofdrm_device_funcs ofdrm_rage_m3b_device_funcs = {
	.cmap_ioremap = ofdrm_rage_m3b_cmap_ioremap,
	.cmap_write = ofdrm_rage_m3b_cmap_write,
};

static const struct ofdrm_device_funcs ofdrm_radeon_device_funcs = {
	.cmap_ioremap = ofdrm_radeon_cmap_ioremap,
	.cmap_write = ofdrm_rage128_cmap_write, /* same as Rage128 */
};

static const struct ofdrm_device_funcs ofdrm_gxt2000_device_funcs = {
	.cmap_ioremap = ofdrm_gxt2000_cmap_ioremap,
	.cmap_write = ofdrm_gxt2000_cmap_write,
};

static const struct ofdrm_device_funcs ofdrm_avivo_device_funcs = {
	.cmap_ioremap = ofdrm_avivo_cmap_ioremap,
	.cmap_write = ofdrm_avivo_cmap_write,
};

static const struct ofdrm_device_funcs ofdrm_qemu_device_funcs = {
	.cmap_ioremap = ofdrm_qemu_cmap_ioremap,
	.cmap_write = ofdrm_qemu_cmap_write,
};

static struct drm_display_mode ofdrm_mode(unsigned int width, unsigned int height)
{
	/*
	 * Assume a monitor resolution of 96 dpi to
	 * get a somewhat reasonable screen size.
	 */
	const struct drm_display_mode mode = {
		DRM_MODE_INIT(60, width, height,
			      DRM_MODE_RES_MM(width, 96ul),
			      DRM_MODE_RES_MM(height, 96ul))
	};

	return mode;
}

static struct ofdrm_device *ofdrm_device_create(struct drm_driver *drv,
						struct platform_device *pdev)
{
	struct device_node *of_node = pdev->dev.of_node;
	struct ofdrm_device *odev;
	struct drm_device *dev;
	enum ofdrm_model model;
	bool big_endian;
	int width, height, depth, linebytes;
	const struct drm_format_info *format;
	u64 address;
	resource_size_t fb_size, fb_base, fb_pgbase, fb_pgsize;
	struct resource *res, *mem;
	void __iomem *screen_base;
	struct drm_plane *primary_plane;
	struct drm_crtc *crtc;
	struct drm_encoder *encoder;
	struct drm_connector *connector;
	unsigned long max_width, max_height;
	size_t nformats;
	unsigned int i;
	int ret;

	odev = devm_drm_dev_alloc(&pdev->dev, drv, struct ofdrm_device, dev);
	if (IS_ERR(odev))
		return ERR_CAST(odev);
	dev = &odev->dev;
	platform_set_drvdata(pdev, dev);

	mutex_init(&odev->ddc_lock);
	mutex_init(&odev->xbar_lock);
	mutex_init(&odev->hsi_lock);
	init_completion(&odev->scanout_done);
	odev->bg_state = -1;

	/*
	 * Las ventanas OSD de la FPGA (BAR2/BAR3) salen del device tree
	 * ("polycom,osd-windows = <osd0 osd1>") salvo que se den con los
	 * parametros: con ofdrm dentro del kernel (lo que hace falta para el
	 * logo de fbcon) no hay modprobe que pase opciones.
	 */
	if (!scanout_osd) {
		u32 win[2];

		if (!of_property_read_u32_array(of_node, "polycom,osd-windows",
						win, 2)) {
			scanout_osd = win[0];
			if (!scanout_osd1)
				scanout_osd1 = win[1];
		}
	}

	/*
	 * Los buses i2c de las salidas, lo primero: si falta alguno (el
	 * driver del bus o del mux todavia no ha cargado) y el equipo es un
	 * HDX (scanout_osd), se reintenta el probe mas tarde en vez de dejar
	 * la salida degradada para siempre.
	 */
	ret = ofdrm_get_i2c(odev);
	if (ret)
		return ERR_PTR(ret);

	ret = ofdrm_device_init_pci(odev);
	if (ret)
		return ERR_PTR(ret);

	/*
	 * OF display-node settings
	 */

	model = display_get_model_of(dev, of_node);
	drm_dbg(dev, "detected model %d\n", model);

	switch (model) {
	case OFDRM_MODEL_UNKNOWN:
		odev->funcs = &ofdrm_unknown_device_funcs;
		break;
	case OFDRM_MODEL_MACH64:
		odev->funcs = &ofdrm_mach64_device_funcs;
		break;
	case OFDRM_MODEL_RAGE128:
		odev->funcs = &ofdrm_rage128_device_funcs;
		break;
	case OFDRM_MODEL_RAGE_M3A:
		odev->funcs = &ofdrm_rage_m3a_device_funcs;
		break;
	case OFDRM_MODEL_RAGE_M3B:
		odev->funcs = &ofdrm_rage_m3b_device_funcs;
		break;
	case OFDRM_MODEL_RADEON:
		odev->funcs = &ofdrm_radeon_device_funcs;
		break;
	case OFDRM_MODEL_GXT2000:
		odev->funcs = &ofdrm_gxt2000_device_funcs;
		break;
	case OFDRM_MODEL_AVIVO:
		odev->funcs = &ofdrm_avivo_device_funcs;
		break;
	case OFDRM_MODEL_QEMU:
		odev->funcs = &ofdrm_qemu_device_funcs;
		break;
	}

	big_endian = display_get_big_endian_of(dev, of_node);

	width = display_get_width_of(dev, of_node);
	if (width < 0)
		return ERR_PTR(width);
	height = display_get_height_of(dev, of_node);
	if (height < 0)
		return ERR_PTR(height);
	depth = display_get_depth_of(dev, of_node);
	if (depth < 0)
		return ERR_PTR(depth);
	linebytes = display_get_linebytes_of(dev, of_node);
	if (linebytes < 0)
		return ERR_PTR(linebytes);

	format = display_get_validated_format(dev, depth, big_endian);
	if (IS_ERR(format))
		return ERR_CAST(format);
	/*
	 * En el HDX nadie escanea el fb de firmware: el frame se copia al OSD
	 * de la FPGA, que lee ARGB de 32 bits en little-endian (B, G, R, A en
	 * memoria) y mezcla con el alfa (0 = transparente).  Ese es el formato
	 * nativo, diga lo que diga el nodo del fb de firmware; con XRGB el
	 * drm_fb_blit() pone el alfa en 0xff.  Medido en el HDX real con
	 * tools/hdxreg (2026-10-21).
	 */
	if (scanout_osd && format->cpp[0] == 4)
		format = drm_format_info(DRM_FORMAT_ARGB8888);
	if (!linebytes) {
		linebytes = drm_format_info_min_pitch(format, 0, width);
		if (drm_WARN_ON(dev, !linebytes))
			return ERR_PTR(-EINVAL);
	}

	if (check_mul_overflow(linebytes, height, &fb_size)) {
		drm_err(dev, "framebuffer size exceeds maximum\n");
		return ERR_PTR(-EINVAL);
	}

	/*
	 * Try to figure out the address of the framebuffer. Unfortunately, Open
	 * Firmware doesn't provide a standard way to do so. All we can do is a
	 * dodgy heuristic that happens to work in practice.
	 *
	 * On most machines, the "address" property contains what we need, though
	 * not on Matrox cards found in IBM machines. What appears to give good
	 * results is to go through the PCI ranges and pick one that encloses the
	 * "address" property. If none match, we pick the largest.
	 */
	address = display_get_address_of(dev, of_node);
	if (address != OF_BAD_ADDR) {
		struct resource fb_res = DEFINE_RES_MEM(address, fb_size);

		res = ofdrm_find_fb_resource(odev, &fb_res);
		if (!res)
			return ERR_PTR(-EINVAL);
		if (resource_contains(res, &fb_res))
			fb_base = address;
		else
			fb_base = res->start;
	} else {
		struct resource fb_res = DEFINE_RES_MEM(0u, fb_size);

		res = ofdrm_find_fb_resource(odev, &fb_res);
		if (!res)
			return ERR_PTR(-EINVAL);
		fb_base = res->start;
	}

	/*
	 * I/O resources
	 */

	fb_pgbase = round_down(fb_base, PAGE_SIZE);
	fb_pgsize = fb_base - fb_pgbase + round_up(fb_size, PAGE_SIZE);

	ret = devm_aperture_acquire_from_firmware(dev, fb_pgbase, fb_pgsize);
	if (ret) {
		drm_err(dev, "could not acquire memory range %pr: error %d\n", &res, ret);
		return ERR_PTR(ret);
	}

	mem = devm_request_mem_region(&pdev->dev, fb_pgbase, fb_pgsize, drv->name);
	if (!mem) {
		drm_warn(dev, "could not acquire memory region %pr\n", &res);
		return ERR_PTR(-ENOMEM);
	}

	screen_base = devm_ioremap(&pdev->dev, mem->start, resource_size(mem));
	if (!screen_base)
		return ERR_PTR(-ENOMEM);

	if (odev->funcs->cmap_ioremap) {
		void __iomem *cmap_base = odev->funcs->cmap_ioremap(odev, of_node, fb_base);

		if (IS_ERR(cmap_base)) {
			/* Don't fail; continue without colormap */
			drm_warn(dev, "could not find colormap: error %ld\n", PTR_ERR(cmap_base));
		} else {
			odev->cmap_base = cmap_base;
		}
	}

	/*
	 * Firmware framebuffer
	 */

	iosys_map_set_vaddr_iomem(&odev->screen_base, screen_base);
	odev->stg_rows = height;
	odev->row_owner = devm_kmalloc(&pdev->dev, height, GFP_KERNEL);
	if (!odev->row_owner)
		return ERR_PTR(-ENOMEM);
	memset(odev->row_owner, OFDRM_ROW_NONE, height);
	odev->mode = ofdrm_mode(width, height);
	odev->format = format;
	odev->pitch = linebytes;

	/*
	 * Scanout del HDX por ventana OSD de la FPGA (CPU, sin DMA). Si se pidió
	 * scanout_osd, mapear los regs de control (BAR0+0xa000) y la ventana OSD
	 * de 8 MB (BAR2), e inicializar el HSI como vhad.ko.
	 */
	if (scanout_osd) {
		odev->fpga_ctrl = devm_ioremap(&pdev->dev, fpga_ctrl + HSI_CTRL_OFF, 0x100);
		odev->fpga_osd0 = devm_ioremap(&pdev->dev, scanout_osd, 0x800000);
		if (odev->fpga_ctrl && odev->fpga_osd0) {
			/*
			 * El init del HSI de vhad.ko para el OSD0.  El OSD1 no
			 * se toca: su registro en reposo es el que dejo el
			 * firmware (0), y solo se pagina para escribir el SEC.
			 */
			odev->hsi_page_idle[1] = in_be32(odev->fpga_ctrl + HSI_OSD1_CTRL);
			out_be32(odev->fpga_ctrl + 0, 0x000000c0);		/* master */
			out_be32(odev->fpga_ctrl + HSI_OSD0_CTRL, 0x07008006);
			out_be32(odev->fpga_ctrl + HSI_OSD0_CTRL, 0x07000006);
			odev->hsi_page_idle[0] = 0x07000006;
			/* MAIN usa el OSD0 (BAR2) */
			odev->sources[0].osd = odev->fpga_osd0;
			drm_info(dev, "scanout OSD: fb -> FPGA OSD0 0x%lx (ctrl 0x%lx+0x%x, stride %u)\n",
				 scanout_osd, fpga_ctrl, HSI_CTRL_OFF,
				 osd_stride ? osd_stride : linebytes);
		} else {
			drm_warn(dev, "scanout OSD: no pude mapear la FPGA\n");
		}

		/* La segunda fuente (SEC) tiene su propio OSD (BAR3) */
		if (scanout_osd1) {
			odev->sources[1].osd = devm_ioremap(&pdev->dev, scanout_osd1, 0x800000);
			if (odev->sources[1].osd)
				drm_info(dev, "scanout OSD: fuente SEC -> FPGA OSD1 0x%lx\n",
					 scanout_osd1);
			else
				drm_warn(dev, "scanout OSD: no pude mapear el OSD1\n");
		}

		/* BAR1: comm regs del escalador 9450 (set-mode de salida al modeset) */
		if (fpga_rw_bar && odev->fpga_ctrl) {
			odev->fpga_rw = devm_ioremap(&pdev->dev, fpga_rw_bar, 0x400);
			if (odev->fpga_rw) {
				u16 probe[2] = { 0x14, 1 };	/* HSI_Init_HL: detectar 9450 */

				if (ofdrm_9450_cmd(odev, 0, 0x11d, probe, 2) < 0) {
					drm_warn(dev, "escalador 9450: no respondió el probe; desactivado\n");
					odev->fpga_rw = NULL;
				} else {
					drm_info(dev, "escalador 9450 en BAR1 0x%lx, listo\n", fpga_rw_bar);
					if (scaler_bg_off) {
						int r0 = ofdrm_9450_background(odev, 0, false);
						int r1 = ofdrm_9450_background(odev, 1, false);

						odev->bg_state = 0;
						drm_info(dev, "escalador 9450: background apagado (#0 %d, #1 %d)\n",
							 r0, r1);
					}
				}
			}
		}

		/*
		 * El motor del scanout sin CPU: el eLo DMA del SoC (el bus
		 * master del root complex).  Sin el, el scanout copia con la
		 * CPU (y el contador de bytes de CPU lo dice).
		 */
		odev->scanout_chan = ofdrm_scanout_channel(pdev);
		if (odev->scanout_chan) {
			odev->osd_bus[0] = scanout_osd;
			odev->osd_bus[1] = scanout_osd1;
			drm_info(dev, "scanout: motor eLo DMA (canal %d) para llevar el frame a la FPGA sin CPU\n",
				 ofdrm_source_channel(odev->scanout_chan));
			/*
			 * El fb de firmware esta fuera de la RAM de Linux y se
			 * mapea sin cache: componer ahi es lento.  Se compone en
			 * un buffer de RAM coherente (el 83xx hace snooping) y el
			 * DMA lo lleva al OSD.
			 */
			odev->staging = dmam_alloc_coherent(&pdev->dev,
							    (size_t)odev->pitch * height,
							    &odev->staging_dma, GFP_KERNEL);
			if (odev->staging)
				iosys_map_set_vaddr(&odev->screen_base, odev->staging);
			/* dmam_alloc_coherent() la da en cero; sin ella borra la CPU */
			odev->zero = dmam_alloc_coherent(&pdev->dev, OFDRM_ZERO_SIZE,
							 &odev->zero_dma, GFP_KERNEL);
		}
	}

	drm_dbg(dev, "display mode={" DRM_MODE_FMT "}\n", DRM_MODE_ARG(&odev->mode));
	drm_dbg(dev, "framebuffer format=%p4cc, size=%dx%d, linebytes=%d byte\n",
		&format->format, width, height, linebytes);

	/*
	 * Mode-setting pipeline
	 */

	ret = drmm_mode_config_init(dev);
	if (ret)
		return ERR_PTR(ret);

	max_width = max_t(unsigned long, width, DRM_SHADOW_PLANE_MAX_WIDTH);
	max_height = max_t(unsigned long, height, DRM_SHADOW_PLANE_MAX_HEIGHT);

	/*
	 * No fijamos min=max (eso podaría todo modo != fb con ONE_SIZE): dejamos
	 * aceptar los modos del EDID del monitor (<= el fb de firmware). El
	 * scanout copia sólo las filas activas del modo elegido.
	 */
	dev->mode_config.min_width = 0;
	dev->mode_config.max_width = max_width;
	dev->mode_config.min_height = 0;
	dev->mode_config.max_height = max_height;
	dev->mode_config.funcs = &ofdrm_mode_config_funcs;
	dev->mode_config.preferred_depth = format->depth;
	dev->mode_config.quirk_addfb_prefer_host_byte_order = true;

	/* Primary planes y CRTCs: una fuente por cada escalador 9450 */

	nformats = drm_fb_build_fourcc_list(dev, &format->format, 1,
					    odev->formats, ARRAY_SIZE(odev->formats));
	/*
	 * Con el OSD de la FPGA (ARGB8888) y un host big-endian, fbdev pide el
	 * XRGB8888 en el orden de bytes del host (BGRX8888): se convierte en
	 * ofdrm_bgrx8888_to_argb8888().
	 */
	if (IS_ENABLED(CONFIG_CPU_BIG_ENDIAN) &&
	    format->format == DRM_FORMAT_ARGB8888 &&
	    nformats < ARRAY_SIZE(odev->formats))
		odev->formats[nformats++] = DRM_FORMAT_BGRX8888;

	mutex_init(&odev->scanout_lock);

	for (i = 0; i < ARRAY_SIZE(odev->sources); i++) {
		struct ofdrm_source *src = &odev->sources[i];

		src->odev = odev;
		src->index = i;
		/* las zonas del OSD arrancan sin nada: los dos primeros cuadros, enteros */
		src->prev_y0 = 0;
		src->prev_y1 = height;
		src->full_flips = 2;

		primary_plane = &src->plane;
		ret = drm_universal_plane_init(dev, primary_plane, 0, &ofdrm_primary_plane_funcs,
					       odev->formats, nformats,
					       ofdrm_primary_plane_format_modifiers,
					       DRM_PLANE_TYPE_PRIMARY, NULL);
		if (ret)
			return ERR_PTR(ret);
		drm_plane_helper_add(primary_plane, &ofdrm_primary_plane_helper_funcs);
		drm_plane_enable_fb_damage_clips(primary_plane);
		/*
		 * La propiedad estandar de rotacion del plano: el HDX no
		 * tiene hardware de rotacion, asi que el driver la aplica por
		 * software al copiar al OSD.  Los cuatro angulos (0/90/180/270).
		 */
		drm_plane_create_rotation_property(primary_plane,
						    DRM_MODE_ROTATE_0,
						    DRM_MODE_ROTATE_0 |
						    DRM_MODE_ROTATE_90 |
						    DRM_MODE_ROTATE_180 |
						    DRM_MODE_ROTATE_270);

		crtc = &src->crtc;
		ret = drm_crtc_init_with_planes(dev, crtc, primary_plane, NULL,
						&ofdrm_crtc_funcs, NULL);
		if (ret)
			return ERR_PTR(ret);
		drm_crtc_helper_add(crtc, &ofdrm_crtc_helper_funcs);
		drm_crtc_enable_color_mgmt(crtc, 0, false, OFDRM_GAMMA_LUT_SIZE);
	}

	/* Los tres conectores (MON1, MON2, MON3) y sus codificadores */

	/* la propiedad "subconnector" de las tomas DVI-I (DVI-D / DVI-A) */
	ret = drm_mode_create_dvi_i_properties(dev);
	if (ret)
		return ERR_PTR(ret);

	for (i = 0; i < ARRAY_SIZE(odev->outputs); i++) {
		struct ofdrm_output *out = &odev->outputs[i];

		out->odev = odev;
		out->index = i;
		out->mon_num = i + 1;
		out->kind = ofdrm_output_desc[i].kind;
		out->type = ofdrm_output_desc[i].type;
		out->mon_reg = ofdrm_output_desc[i].mon_reg;
		out->gipper_out = ofdrm_output_desc[i].gipper_out;
		out->ddc_ctrl = ofdrm_ddc_ctrl_value(out->mon_num);
		out->de = ofdrm_de_for_connector(out->type);
		out->hw_de = out->de;

		/* los chips I2C ya los ha tomado ofdrm_get_i2c() */

		encoder = &out->encoder;
		ret = drm_simple_encoder_init(dev, encoder, DRM_MODE_ENCODER_NONE);
		if (ret)
			return ERR_PTR(ret);
		encoder->possible_crtcs = drm_crtc_mask(&odev->sources[0].crtc) |
					  drm_crtc_mask(&odev->sources[1].crtc);
		drm_encoder_helper_add(encoder, &ofdrm_encoder_helper_funcs);

		connector = &out->connector;
		ret = drm_connector_init(dev, connector, &ofdrm_connector_funcs,
					 out->type);
		if (ret)
			return ERR_PTR(ret);
		drm_connector_helper_add(connector, &ofdrm_connector_helper_funcs);
		if (out->type == DRM_MODE_CONNECTOR_DVII)
			drm_object_attach_property(&connector->base,
						   dev->mode_config.dvi_i_subconnector_property,
						   DRM_MODE_SUBCONNECTOR_Unknown);
		/*
		 * Sin IRQ ni bit de HPD (catalogo/19): que el helper sondee
		 * detect() periodicamente.
		 */
		connector->polled = DRM_CONNECTOR_POLL_CONNECT | DRM_CONNECTOR_POLL_DISCONNECT;
		drm_connector_set_panel_orientation_with_quirk(connector,
							       DRM_MODE_PANEL_ORIENTATION_UNKNOWN,
							       width, height);

		ret = drm_connector_attach_encoder(connector, encoder);
		if (ret)
			return ERR_PTR(ret);
	}

	/*
	 * La orientacion del panel de cada salida sale del EDID (byte 0x0f del
	 * display descriptor).  Se declara con la API estandar de DRM
	 * (drm_connector_set_panel_orientation), que es lo que leen las
	 * aplicaciones para saber si la pantalla esta vertical.  Se hace aqui,
	 * antes de registrar el dispositivo, porque la propiedad se crea en el
	 * mode_config.
	 */
	for (i = 0; i < ARRAY_SIZE(odev->outputs); i++) {
		struct ofdrm_output *out = &odev->outputs[i];
		u8 buf[EDID_LENGTH];

		/* la RCA no tiene DDC: no hay EDID que buscar */
		if (!out->ddc || out->kind != OFDRM_OUT_DVI)
			continue;
		if (ofdrm_output_read_edid(out, buf) != 0) {
			drm_info(dev, "MON%u: sin EDID (monitor no conectado)\n",
				 out->mon_num);
			continue;
		}
		out->edid_valid = true;
		ofdrm_output_update_subconnector(out, (const struct edid *)buf);
		out->orientation = ofdrm_edid_orientation(buf);
		if (out->orientation != DRM_MODE_PANEL_ORIENTATION_UNKNOWN)
			drm_connector_set_panel_orientation(&out->connector,
							    out->orientation);
		drm_info(dev, "MON%u: EDID leido (%u bytes), orientacion del panel %s\n",
			 out->mon_num, EDID_LENGTH,
			 ofdrm_orientation_name(out->orientation));
	}

	drm_mode_config_reset(dev);

	/*
	 * Polling periodico del conector (detect() = leer el EDID) cada 10 s
	 * (DRM_OUTPUT_POLL_PERIOD): el HDX no tiene IRQ ni bit de HPD que el
	 * software lea.  Se apaga con drm_kms_helper.poll=0.
	 */
	ret = drmm_kms_helper_poll_init(dev);
	if (ret)
		return ERR_PTR(ret);

	return odev;
}

/*
 * El buffer de scanout como dma-buf
 * ----------------------------------
 *
 * El buffer que lee el escalador 9450 de la FPGA tiene que ser un objeto
 * dma-buf: lo escribe el motor peer-to-peer (el puente 104c:9065) o el
 * códec, y lo lee el scanout.  Para eso el DRM exporta el objeto GEM del
 * framebuffer con la API estandar de PRIME y da su direccion para que el
 * motor pueda programarla.
 *
 * La API estandar sigue siendo la de PRIME:
 *
 *   - exportar:  DRM_IOCTL_PRIME_HANDLE_TO_FD  (drm_gem_prime_handle_to_fd)
 *   - importar:  DRM_IOCTL_PRIME_FD_TO_HANDLE  (drm_gem_prime_fd_to_handle)
 *
 * Estas dos ioctls no inventan nada: devuelven el mismo dma-buf que la API
 * estandar, y anaden la direccion y la ventana de la FPGA, que es lo que
 * necesita el motor para programar su traduccion de
 * direcciones (ver include/uapi/linux/hdx_scanout.h).
 */

/*
 * La interfaz comun de los medios del HDX (include/uapi/linux/hdx_media.h)
 * ----------------------------------------------------------------------
 *
 * El ofdrm es el dueno de la memoria de video de la FPGA de control (el
 * BAR2, que es el OSD0, y el BAR3, que es el OSD1) y el motor que puede
 * llevarla es el eLo DMA del SoC, que es el bus master del root complex y
 * por tanto alcanza cualquier BAR del bus.
 *
 * Eso permite la ruta sin CPU de la tabla del documento de contrato
 * (diseno-drivers/17-interfaz-comun-hdx.md §3.4):
 *
 *   la SDRAM de un DaVinci (o de un DM642) --> la memoria de video de la
 *   FPGA, con el eLo DMA del SoC de motor, sin que la CPU toque un byte.
 *
 * Si el destino no es alcanzable, la respuesta es -EOPNOTSUPP: nunca una
 * copia silenciosa con la CPU.
 */

	/* La memoria de video de la FPGA: el BAR2 (OSD0) y el BAR3 (OSD1). */
#define OFDRM_FPGA_VIDEO_SIZE	0x1000000	/* 16 MB cada una */
#define OFDRM_FPGA_REGS_SIZE	0x100000	/* 1 MB (el BAR0) */

/**
 * ofdrm_scanout_channel - the DMA channel that carries the frame to the FPGA
 * @pdev: the platform device
 *
 * The scanout without CPU needs the eLo DMA of the SoC: it is the bus master
 * of the root complex, so it can take a frame from the DDR (or from the SDRAM
 * of a DSP, which is a bus address) and write it in the video memory of the
 * FPGA (0x70000000) with the CPU out of the data path.
 *
 * The channel is the one the device tree points to with "dmas" (the channel 0
 * of the eLo DMA of the MPC83xx), found by hand: fsldma has no OF DMA xlate.
 */
static int ofdrm_source_channel(struct dma_chan *chan)
{
	return chan ? chan->chan_id : -1;
}

/*
 * El canal que nombra el device tree con "dmas = <&dma N>": el fsldma no
 * registra un traductor de OF DMA (of_dma_controller_register), asi que
 * of_dma_request_slave_channel() / dma_request_chan() no lo encuentran (y
 * el nodo no tiene "dma-names").  Se busca a mano: el controlador es el
 * nodo de la phandle y el canal, el indice.  Sin "dmas", el primer canal
 * del eLo (e00082a8.dma).
 */
struct ofdrm_elo_match {
	struct device_node *np;		/* el controlador ("dmas"), o NULL */
	int index;			/* el canal dentro de el, o -1 */
};

static bool ofdrm_elo_filter(struct dma_chan *chan, void *arg)
{
	const struct ofdrm_elo_match *m = arg;
	struct device *dev = chan->device->dev;

	if (!dev)
		return false;
	if (m->np)
		return dev->of_node == m->np &&
		       (m->index < 0 || chan->chan_id == m->index);

	return dev_name(dev) && strstr(dev_name(dev), "82a8");
}

static void ofdrm_release_scanout_channel(void *data)
{
	dma_release_channel(data);
}

static struct dma_chan *ofdrm_scanout_channel(struct platform_device *pdev)
{
	struct ofdrm_elo_match m = { .np = NULL, .index = -1 };
	struct of_phandle_args args;
	struct dma_chan *chan;
	dma_cap_mask_t mask;

	if (!of_parse_phandle_with_args(pdev->dev.of_node, "dmas",
					"#dma-cells", 0, &args)) {
		m.np = args.np;
		if (args.args_count >= 1)
			m.index = args.args[0];
	}

	dma_cap_zero(mask);
	dma_cap_set(DMA_MEMCPY, mask);
	/* dma_request_channel() devuelve NULL si no hay canal, no un ERR_PTR */
	chan = dma_request_channel(mask, ofdrm_elo_filter, &m);
	of_node_put(m.np);
	if (!chan) {
		dev_warn(&pdev->dev, "sin motor de DMA para el scanout: el scanout copiara con la CPU\n");
		return NULL;
	}

	if (devm_add_action_or_reset(&pdev->dev, ofdrm_release_scanout_channel,
				     chan))
		return NULL;

	return chan;
}

/*
 * El endpoint del buffer de scanout: la DDR del SoC, con la direccion
 * fisica (la que usa el eLo DMA) y las capacidades de un dma-buf.
 */
static void ofdrm_media_host_ram_ep(struct ofdrm_device *odev,
				    struct hdx_endpoint *ep)
{
	struct drm_gem_object *obj;
	struct drm_framebuffer *fb;
	struct drm_gem_dma_object *dma_obj;

	memset(ep, 0, sizeof(*ep));
	ep->type = HDX_EP_HOST_RAM;
	ep->instance = 0;

	fb = odev->sources[0].plane.state ? odev->sources[0].plane.state->fb :
					   NULL;
	if (!fb)
		return;

	obj = drm_gem_fb_get_obj(fb, 0);
	if (!obj)
		return;

	dma_obj = to_drm_gem_dma_obj(obj);
	ep->addr = dma_obj->dma_addr;
	ep->dma_addr = dma_obj->dma_addr;
	ep->size = obj->size;
	ep->offset = 0;
	ep->length = obj->size;
	ep->caps = HDX_EP_C_DMA_SRC | HDX_EP_C_DMA_DST | HDX_EP_C_MMAP |
		   HDX_EP_C_CMA | HDX_EP_C_DMABUF | HDX_EP_C_SCANOUT;
}

/**
 * ofdrm_media_get_ep - the endpoints of the ofdrm
 * @odev: the device
 * @ep: the endpoint to fill (the caller sets the type and the instance)
 *
 * The ofdrm exposes the video memory of the control FPGA (the BAR2, which
 * is the OSD0 that the 9450 scans, and the BAR3, which is the OSD1) and its
 * register windows, plus the buffer of scanout in the DDR of the SoC.
 */
static int ofdrm_media_get_ep(struct ofdrm_device *odev,
			      struct hdx_endpoint *ep)
{
	switch (ep->type) {
	case HDX_EP_FPGA_VIDEO:
		/*
		 * The instance picks the window: 0 is the OSD0 (the BAR2,
		 * 0x70000000) and 1 is the OSD1 (the BAR3, 0x71000000).
		 */
		if (ep->instance > 1)
			return -EINVAL;
		ep->addr = ep->instance ? scanout_osd1 : scanout_osd;
		ep->size = OFDRM_FPGA_VIDEO_SIZE;
		ep->offset = 0;
		ep->length = OFDRM_FPGA_VIDEO_SIZE;
		ep->caps = HDX_EP_C_DMA_SRC | HDX_EP_C_DMA_DST |
			   HDX_EP_C_PEER | HDX_EP_C_SCANOUT;
		ep->flags = 0;
		ep->dma_addr = ep->addr;
		return 0;

	case HDX_EP_FPGA_REGS:
		/* the instance picks the window: 0 is the BAR0, 1 the BAR1 */
		if (ep->instance > 1)
			return -EINVAL;
		ep->addr = ep->instance ? fpga_rw_bar : fpga_ctrl;
		ep->size = ep->instance ? 0x1000 : OFDRM_FPGA_REGS_SIZE;
		ep->offset = 0;
		ep->length = ep->size;
		ep->caps = HDX_EP_C_MMAP;
		ep->flags = 0;
		ep->dma_addr = ep->addr;
		return 0;

	case HDX_EP_HOST_RAM:
		if (ep->instance)
			return -EINVAL;
		ofdrm_media_host_ram_ep(odev, ep);
		return 0;
	}

	return -EOPNOTSUPP;
}

/**
 * ofdrm_media_xfer - move bytes with the eLo DMA of the SoC
 * @odev: the device
 * @xfer: the transfer
 *
 * The eLo DMA is the bus master of the root complex: it can read the SDRAM
 * of a DSP (a bus address, e.g. the BAR4 of a DaVinci at 0x80000000) and
 * write it in the video memory of the FPGA (0x70000000), with the CPU out
 * of the data path.  If the destination is not reachable, the answer is
 * -EOPNOTSUPP, never a copy with the CPU.
 */
static int ofdrm_media_xfer(struct ofdrm_device *odev, struct hdx_xfer *xfer)
{
	u64 src, dst, len;
	int ret;

	/* the target has to be the video memory of the FPGA */
	if (xfer->dst.type != HDX_EP_FPGA_VIDEO)
		return -EOPNOTSUPP;

	/*
	 * The origin: the memory of a DSP (a bus address) or the RAM of the
	 * host (a physical address).  Both are in the address space of the
	 * eLo DMA: the local bus of the SoC maps the DDR at 0 and the
	 * windows of the PCI bus at 0x70000000 and 0x80000000.
	 */
	switch (xfer->src.type) {
	case HDX_EP_DAVINCI_SDRAM:
	case HDX_EP_DM642_SDRAM:
	case HDX_EP_HOST_RAM:
		break;
	default:
		return -EOPNOTSUPP;
	}

	src = (xfer->src.dma_addr ? xfer->src.dma_addr : xfer->src.addr) +
	      xfer->src.offset;
	dst = xfer->dst.addr + xfer->dst.offset;
	len = xfer->length;

	if (!len)
		return -EINVAL;

	/* the window of the FPGA has to be inside it */
	if (dst < xfer->dst.addr ||
	    dst + len > xfer->dst.addr + xfer->dst.size)
		return -EINVAL;

	if (!odev->scanout_chan)
		return -EOPNOTSUPP;

	/* el canal y su completion son los del scanout: uno a la vez */
	mutex_lock(&odev->hsi_lock);
	ret = ofdrm_dma_copy(odev, src, dst, len);
	mutex_unlock(&odev->hsi_lock);
	if (ret)
		return ret;

	odev->xfer_bytes += len;
	odev->xfer_count++;

	xfer->bytes = len;
	xfer->engine = HDX_ENGINE_ELO;
	xfer->status = 0;

	return 0;
}

static long ofdrm_media_ioctl(struct drm_device *dev, unsigned int cmd,
			      unsigned long arg, struct drm_file *file_priv)
{
	struct ofdrm_device *odev = ofdrm_device_of_dev(dev);
	void __user *argp = (void __user *)arg;
	struct hdx_dev_info hdx_info;
	struct hdx_xfer xfer;
	struct hdx_endpoint ep;
	__u32 num;
	int ret;

	switch (cmd) {
	case HDX_MEDIA_IOC_GET_INFO:
	case HDX_MEDIA_IOC_STATS: {
		memset(&hdx_info, 0, sizeof(hdx_info));
		hdx_info.vendor = 0;	/* not a device of the PCI bus */
		hdx_info.device = 0;
		hdx_info.instance = 0;
		hdx_info.irq = 0;
		hdx_info.node = 0;
		hdx_info.engines = HDX_ENGINE_ELO;
		hdx_info.endpoints = 3;
		hdx_info.xfer_bytes = odev->xfer_bytes;
		hdx_info.xfer_count = odev->xfer_count;
		hdx_info.cpu_bytes = odev->cpu_bytes;
		if (copy_to_user(argp, &hdx_info, sizeof(hdx_info)))
			return -EFAULT;
		return 0;
	}

	case HDX_MEDIA_IOC_NUM_EP:
		num = 3;
		if (copy_to_user(argp, &num, sizeof(num)))
			return -EFAULT;
		return 0;

	case HDX_MEDIA_IOC_GET_EP:
		if (copy_from_user(&ep, argp, sizeof(ep)))
			return -EFAULT;
		ret = ofdrm_media_get_ep(odev, &ep);
		if (ret)
			return ret;
		if (copy_to_user(argp, &ep, sizeof(ep)))
			return -EFAULT;
		return 0;

	case HDX_MEDIA_IOC_XFER:
		if (copy_from_user(&xfer, argp, sizeof(xfer)))
			return -EFAULT;
		ret = ofdrm_media_xfer(odev, &xfer);
		xfer.status = ret;
		if (copy_to_user(argp, &xfer, sizeof(xfer)))
			return -EFAULT;
		return ret;
	}

	return -EOPNOTSUPP;
}

/*
 * La DDR del SoC, como la ven los dispositivos del bus PCI: el mapa de
 * buses del MPC83xx la pone en 0x40000000 (es el offset que usa el driver
 * del vendor en el descriptor del DMA, re/out/ipc.c:2474-2476).  El motor
 * eLo DMA del SoC, en cambio, la direcciona con la direccion fisica.
 */
#define HDX_PCI_DDR_OFFSET	0x40000000ULL

/*
 * El layout del ABI (include/uapi/linux/hdx_scanout.h y
 * include/uapi/linux/hdx_media.h) tiene que ser el mismo en el kernel y en
 * el user space, y en un powerpc de 32 bits y en un x86_64.  Estas
 * comprobaciones son las del lado del kernel; el test de layout de
 * userspace es tools/hdx-scanout-test/hdx-layout-test.c.
 */
static_assert(sizeof(struct hdx_endpoint) == 56);
static_assert(offsetof(struct hdx_endpoint, type) == 0);
static_assert(offsetof(struct hdx_endpoint, instance) == 4);
static_assert(offsetof(struct hdx_endpoint, addr) == 8);
static_assert(offsetof(struct hdx_endpoint, size) == 16);
static_assert(offsetof(struct hdx_endpoint, offset) == 24);
static_assert(offsetof(struct hdx_endpoint, length) == 32);
static_assert(offsetof(struct hdx_endpoint, caps) == 40);
static_assert(offsetof(struct hdx_endpoint, flags) == 44);
static_assert(offsetof(struct hdx_endpoint, dma_addr) == 48);

static_assert(sizeof(struct hdx_xfer) == 152);
static_assert(offsetof(struct hdx_xfer, src) == 0);
static_assert(offsetof(struct hdx_xfer, dst) == 56);
static_assert(offsetof(struct hdx_xfer, length) == 112);
static_assert(offsetof(struct hdx_xfer, flags) == 120);
static_assert(offsetof(struct hdx_xfer, timeout_ms) == 124);
static_assert(offsetof(struct hdx_xfer, bytes) == 128);
static_assert(offsetof(struct hdx_xfer, engine) == 136);
static_assert(offsetof(struct hdx_xfer, status) == 140);

static_assert(sizeof(struct hdx_dev_info) == 72);
static_assert(offsetof(struct hdx_dev_info, vendor) == 0);
static_assert(offsetof(struct hdx_dev_info, device) == 4);
static_assert(offsetof(struct hdx_dev_info, instance) == 8);
static_assert(offsetof(struct hdx_dev_info, irq) == 12);
static_assert(offsetof(struct hdx_dev_info, node) == 16);
static_assert(offsetof(struct hdx_dev_info, engines) == 20);
static_assert(offsetof(struct hdx_dev_info, endpoints) == 24);
static_assert(offsetof(struct hdx_dev_info, xfer_bytes) == 32);
static_assert(offsetof(struct hdx_dev_info, xfer_count) == 40);
static_assert(offsetof(struct hdx_dev_info, cpu_bytes) == 48);

static_assert(sizeof(struct hdx_scanout_export) == 120);
static_assert(offsetof(struct hdx_scanout_export, handle) == 0);
static_assert(offsetof(struct hdx_scanout_export, source) == 4);
static_assert(offsetof(struct hdx_scanout_export, flags) == 8);
static_assert(offsetof(struct hdx_scanout_export, buf) == 16);
static_assert(offsetof(struct hdx_scanout_export, fd) == 72);
static_assert(offsetof(struct hdx_scanout_export, fpga_addr) == 80);
static_assert(offsetof(struct hdx_scanout_export, fpga_size) == 88);
static_assert(offsetof(struct hdx_scanout_export, width) == 96);
static_assert(offsetof(struct hdx_scanout_export, height) == 100);
static_assert(offsetof(struct hdx_scanout_export, pitch) == 104);
static_assert(offsetof(struct hdx_scanout_export, format) == 108);

/* La ventana de la FPGA de esta fuente (el BAR2 o el BAR3). */
static u64 ofdrm_source_window(struct ofdrm_device *odev, unsigned int index)
{
	if (index == 0)
		return odev->osd_bus[0] ? odev->osd_bus[0] : scanout_osd;
	if (index == 1)
		return odev->osd_bus[1] ? odev->osd_bus[1] : scanout_osd1;

	return 0;
}

static int ofdrm_ioctl_scanout_export(struct drm_device *dev, void *data,
				      struct drm_file *file_priv)
{
	struct ofdrm_device *odev = ofdrm_device_of_dev(dev);
	struct hdx_scanout_export *args = data;
	struct ofdrm_source *src;
	struct drm_gem_object *obj = NULL;
	struct drm_framebuffer *fb = NULL;
	struct drm_gem_dma_object *dma_obj;
	dma_addr_t dma_addr;
	bool have_ref = false;
	u32 handle = 0;
	int ret;

	if (args->source >= OFDRM_NUM_SOURCES)
		return -EINVAL;

	src = &odev->sources[args->source];

	mutex_lock(&odev->scanout_lock);

	if (args->handle) {
		obj = drm_gem_object_lookup(file_priv, args->handle);
		if (!obj) {
			ret = -ENOENT;
			goto out_unlock;
		}
		have_ref = true;
	} else {
		/* el framebuffer que el scanout esta leyendo ahora mismo */
		fb = src->plane.state ? src->plane.state->fb : NULL;
		if (!fb) {
			ret = -ENOENT;
			goto out_unlock;
		}
		obj = drm_gem_fb_get_obj(fb, 0);
		if (!obj) {
			ret = -EINVAL;
			goto out_unlock;
		}
	}

	/*
	 * Todos los objetos GEM de este device son de la familia DMA (el
	 * driver no usa ningun otro allocator), asi que el objeto es un
	 * struct drm_gem_dma_object: de ahi salen la direccion y el tamano.
	 */
	dma_obj = to_drm_gem_dma_obj(obj);
	dma_addr = dma_obj->dma_addr;
	if (!dma_addr) {
		ret = -EINVAL;
		goto out_put;
	}

	/*
	 * Exportar con la API estandar: se crea un handle del objeto en
	 * este fichero (puede que no tenga uno: el framebuffer lo creo el
	 * cliente del fbdev) y se llama a drm_gem_prime_handle_to_fd(), que
	 * es lo que hace DRM_IOCTL_PRIME_HANDLE_TO_FD.
	 */
	ret = drm_gem_handle_create(file_priv, obj, &handle);
	if (ret)
		goto out_put;

	ret = drm_gem_prime_handle_to_fd(dev, file_priv, handle,
					 (args->flags & HDX_SCANOUT_EXPORT_CLOEXEC) ?
					 O_CLOEXEC : 0,
					 &args->fd);
	drm_gem_handle_delete(file_priv, handle);
	if (ret)
		goto out_put;

	args->handle = handle;

	/*
	 * La descripcion del buffer, con la misma forma que la de la
	 * interfaz comun (struct hdx_endpoint).
	 */
	args->buf.type = HDX_EP_HOST_RAM;
	args->buf.instance = 0;
	args->buf.addr = dma_addr;
	args->buf.dma_addr = dma_addr;
	args->buf.size = obj->size;
	args->buf.offset = 0;
	args->buf.length = obj->size;
	args->buf.caps = HDX_EP_C_DMA_SRC | HDX_EP_C_DMA_DST | HDX_EP_C_MMAP |
			 HDX_EP_C_CMA | HDX_EP_C_DMABUF | HDX_EP_C_SCANOUT;
	args->buf.flags = 0;

	args->fpga_addr = ofdrm_source_window(odev, args->source);
	args->fpga_size = 0x800000;	/* la ventana OSD de la FPGA */
	if (fb) {
		args->width = fb->width;
		args->height = fb->height;
		args->pitch = fb->pitches[0];
		args->format = fb->format->format;
	}
	args->flags |= HDX_SCANOUT_F_CONTIGUOUS;
	args->flags |= HDX_SCANOUT_F_CMA;
	if (src->p2p)
		args->flags |= HDX_SCANOUT_F_PEER;

	drm_info(dev, "scanout: exporto el buffer %u de la fuente %u: fd %d, dma 0x%llx, %llu bytes\n",
		 handle, args->source, args->fd, args->buf.dma_addr,
		 args->buf.size);

	ret = 0;

out_put:
	if (have_ref)
		drm_gem_object_put(obj);
out_unlock:
	mutex_unlock(&odev->scanout_lock);
	return ret;
}

static int ofdrm_ioctl_scanout_owner(struct drm_device *dev, void *data,
				     struct drm_file *file_priv)
{
	struct ofdrm_device *odev = ofdrm_device_of_dev(dev);
	struct hdx_scanout_owner *args = data;
	struct ofdrm_source *src;

	if (args->source >= OFDRM_NUM_SOURCES)
		return -EINVAL;

	src = &odev->sources[args->source];

	mutex_lock(&odev->scanout_lock);

	/*
	 * Si el motor par (el DMA de un DM642) escribe directamente en la
	 * ventana de la FPGA, el DRM no tiene que copiar nada encima: es lo
	 * que deja su contador de bytes de CPU en cero.
	 */
	if (args->engine == HDX_ENGINE_NONE) {
		/* la ventana la escribió el motor par: las zonas, enteras */
		if (src->p2p)
			ofdrm_osd_stale(src);
		src->p2p = false;
		src->p2p_addr = 0;
		src->p2p_len = 0;
		drm_info(dev, "scanout: la fuente %u vuelve a la copia del DRM\n",
			 args->source);
	} else {
		src->p2p = true;
		src->p2p_addr = args->fpga_addr;
		src->p2p_len = args->length;
		drm_info(dev, "scanout: la fuente %u la escribe el motor %u (ventana 0x%llx, %llu bytes); el DRM no copia\n",
			 args->source, args->engine, args->fpga_addr,
			 args->length);
	}

	args->fpga_addr = src->p2p_addr;
	args->length = src->p2p_len;
	args->bytes = scanout_p2p_bytes;

	mutex_unlock(&odev->scanout_lock);

	return 0;
}

static const struct drm_ioctl_desc ofdrm_ioctls[] = {
	DRM_IOCTL_DEF_DRV(HDX_SCANOUT_EXPORT, ofdrm_ioctl_scanout_export,
			  DRM_RENDER_ALLOW),
	DRM_IOCTL_DEF_DRV(HDX_SCANOUT_OWNER, ofdrm_ioctl_scanout_owner,
			  DRM_RENDER_ALLOW),
};

/*
 * Los file operations del DRM: los ioctls de la interfaz comun de los
 * medios (el magic 'H') no son ioctls de DRM, asi que se despachan antes
 * que drm_ioctl(); el resto va por el camino estandar.
 */
static long ofdrm_unlocked_ioctl(struct file *file, unsigned int cmd,
				 unsigned long arg)
{
	struct drm_file *file_priv = file->private_data;
	struct drm_device *dev;

	if (!file_priv)
		return -ENOTTY;

	dev = file_priv->minor->dev;

	if (_IOC_TYPE(cmd) == HDX_MEDIA_IOC_MAGIC)
		return ofdrm_media_ioctl(dev, cmd, arg, file_priv);

	return drm_ioctl(file, cmd, arg);
}

/*
 * DRM driver
 */

static const struct file_operations ofdrm_fops = {
	.owner		= THIS_MODULE,
	.open		= drm_open,
	.release	= drm_release,
	.unlocked_ioctl	= ofdrm_unlocked_ioctl,
	.compat_ioctl	= drm_compat_ioctl,
	.poll		= drm_poll,
	.read		= drm_read,
	.llseek		= noop_llseek,
	.mmap		= drm_gem_mmap,
	.fop_flags	= FOP_UNSIGNED_OFFSET,
};

static struct drm_driver ofdrm_driver = {
	DRM_GEM_DMA_DRIVER_OPS_VMAP,
	.name			= DRIVER_NAME,
	.desc			= DRIVER_DESC,
	.date			= DRIVER_DATE,
	.major			= DRIVER_MAJOR,
	.minor			= DRIVER_MINOR,
	.driver_features	= DRIVER_ATOMIC | DRIVER_GEM | DRIVER_MODESET,
	.fops			= &ofdrm_fops,
	.ioctls			= ofdrm_ioctls,
	.num_ioctls		= ARRAY_SIZE(ofdrm_ioctls),
};

/*
 * Platform driver
 */

static int ofdrm_probe(struct platform_device *pdev)
{
	struct ofdrm_device *odev;
	struct drm_device *dev;
	unsigned int color_mode;
	int ret, i;

	odev = ofdrm_device_create(&ofdrm_driver, pdev);
	if (IS_ERR(odev))
		return PTR_ERR(odev);
	dev = &odev->dev;

	ret = drm_dev_register(dev, 0);
	if (ret)
		return ret;

	/* el canal de control de la ruta de video (/dev/hdxvideo) */
	if (scanout_osd) {
		for (i = 0; i < 2; i++) {
			odev->video_w[i] = 1280;
			odev->video_h[i] = 720;
			odev->vin[i] = OFDRM_VIN_HDAM;
		}
		odev->ctl.minor = MISC_DYNAMIC_MINOR;
		odev->ctl.name = "hdxvideo";
		odev->ctl.fops = &ofdrm_ctl_fops;
		if (misc_register(&odev->ctl))
			odev->ctl.fops = NULL;
	}

	color_mode = drm_format_info_bpp(odev->format, 0);
	if (color_mode == 16)
		color_mode = odev->format->depth; // can be 15 or 16

	/*
	 * La emulacion de fbdev con buffers DMA: el buffer del framebuffer
	 * es un objeto GEM con memoria contigua de la DDR (del area CMA, si
	 * la hay), que el scanout puede llevar a la FPGA con el motor eLo
	 * DMA y que se puede exportar como dma-buf (PRIME).
	 */
	drm_fbdev_dma_setup(dev, color_mode);

	return 0;
}

static void ofdrm_remove(struct platform_device *pdev)
{
	struct drm_device *dev = platform_get_drvdata(pdev);
	struct ofdrm_device *odev = ofdrm_device_of_dev(dev);

	if (odev->ctl.fops)
		misc_deregister(&odev->ctl);
	drm_dev_unplug(dev);
}

static const struct of_device_id ofdrm_of_match_display[] = {
	{ .compatible = "display", },
	{ },
};
MODULE_DEVICE_TABLE(of, ofdrm_of_match_display);

static struct platform_driver ofdrm_platform_driver = {
	.driver = {
		.name = "of-display",
		.of_match_table = ofdrm_of_match_display,
	},
	.probe = ofdrm_probe,
	.remove_new = ofdrm_remove,
};

module_platform_driver(ofdrm_platform_driver);

MODULE_DESCRIPTION(DRIVER_DESC);
MODULE_LICENSE("GPL");
