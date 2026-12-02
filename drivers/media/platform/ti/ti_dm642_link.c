// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * The host side of the PCI link of the TMS320DM642 of the Polycom HDX.
 *
 * What this device is
 * -------------------
 *
 * The HDX 7000 has four of them, behind the first PCI to PCI bridge (bus
 * 1, 01:00.0 to 01:03.0).  They are the video processors of the board:
 * the factory firmware counts them as the "type 2" of the table of its
 * ipc.ko and loads the program of the processor (v0.image, a COFF) into
 * them with the vload of TI.
 *
 * The device is a PCI bus master with a DMA engine of its own, so it can
 * move the frames between its own memory and the memory of another device
 * of the bus (the memory of the video of the control FPGA, 0123:0001,
 * BAR2, 0x70000000) without the CPU in the middle.
 *
 * The windows of the device, as U-Boot leaves them
 * ------------------------------------------------
 *
 *   BAR0   4 MiB  prefetchable  0xBFC00000  the memory of the processor
 *   BAR1   8 MiB                0x7F800000  the window of the registers
 *   BAR2  16 B    I/O           0xFFFFF0    the space of the I/O ports
 *
 * BAR2 is never touched: the HDX has no local access window for the I/O
 * space of the PCI, and an access there is a machine check (see
 * ti_dm642_write_hdcr()).
 *
 * The names are the ones of the factory: the ipc.ko of the HDX opens
 * /dev/dsp/sdramN (the memory, BAR0) and /dev/dsp/mmioN (the registers,
 * BAR1), and the TI document of the PCI link driver says the same: "In
 * case of DM642, BAR 0 is for prefetchable memory region and BAR 1 is for
 * IO register region" [DSP/BIOS Link, PCI Link Driver Design, §5].
 *
 * The registers
 * -------------
 *
 * The window of BAR1 is the address space of the processor: the register
 * at 0x01C1FFF4 of the processor is at the offset 0x0041FFF4 of the
 * window, which is the arithmetic of the vfrob_write_reg() of the vload
 * of the factory [re/out/vload.c:756].
 *
 * The names and the offsets are the ones of the data sheet of the
 * TMS320DM642 (SPRS200N) and of the PCI reference guide of the C6000
 * (SPRU581):
 *
 *   0x01C0 0000  RSTSRC   the reset source and status of the processor
 *   0x01C0 0008  PCIIS    the source of the interrupts of the PCI
 *   0x01C0 000C  PCIIEN   the enable of the interrupts of the PCI
 *   0x01C0 0010  DSPMA    the DSP master address
 *   0x01C0 0014  PCIMA    the PCI master address
 *   0x01C0 0018  PCIMC    the PCI master control (the count and the start)
 *   0x01C0 001C  CDSPA    the current DSP address
 *   0x01C0 0020  CPCIA    the current PCI address
 *   0x01C0 0024  CCNT     the current byte count
 *   0x01C1 FFF0  HSR      the host status
 *   0x01C1 FFF4  HDCR     the host-to-DSP control
 *   0x01C1 FFF8  DSPP     the DSP page (the trap word)
 *   0x01C3 0000  PCI_TRCTL
 *
 * [SPRS200N, Table 5-41; SPRU581, §15.2 and §15.3]
 *
 * The configuration
 * -----------------
 *
 * The avc of the factory configures the processor with the sequence
 * vfrob_reset_cfg_mem_g3(), whose values are the ones of the board and
 * not the ones of the reference board of TI.  Every register of the
 * sequence is in the memory interface of the processor (EMIFA) or in the
 * configuration of the cache:
 *
 *   0x01C1FFF4  HDCR   = 1            the warm reset of the processor
 *   0x01800000  GBLCTL = 0x00012020   the global control of the EMIFA
 *   0x01800008  CECTL0 = 0xffffffd3   the control of the space CE0
 *   0x01800004  CECTL1 = 0xffffff03   the control of the space CE1
 *   0x01800010  CECTL2 = 0xffffff03   the control of the space CE2
 *   0x01800014  CECTL3 = 0xffffff03   the control of the space CE3
 *   0x01800048  CESEC0 = 2            the secondary control of CE0
 *   0x01800044  CESEC1 = 2            the secondary control of CE1
 *   0x01800050  CESEC2 = 2            the secondary control of CE2
 *   0x01800054  CESEC3 = 2            the secondary control of CE3
 *   0x0180001C  SDTIM  = 0x00000411   the refresh of the SDRAM
 *   0x01800020  SDEXT  = 0x0005452B   the extension of the SDRAM
 *   0x01800018  SDCTL  = 0x62228000   the control of the SDRAM
 *   0x01800018  SDCTL  = 0x63228000   (the second write)
 *   0x01840000  CCFG  |= 0x300        the mode of the cache
 *
 * [re/out/avc-dsp/dsp_ipc.c:1498-1537; the names, SPRS200N, Tables 5-21
 * and 2-2]
 *
 * The endianness
 * --------------
 *
 * The bus of the 83xx is big endian and the processor is little endian,
 * so the factory byte-swaps every value it writes.  On the powerpc the
 * writel() of the kernel is the little endian accessor, so the value that
 * the driver writes with writel() is the value that the processor reads:
 * the same transaction, byte for byte, as the one of the factory.
 *
 * The trap word
 * -------------
 *
 * The ipc.ko of the factory hands the buffers to the processor with the
 * DSPP (the register at 0x01C1FFF8) and with a handshake register that
 * lives in the RAM of the host: the host publishes the descriptor of the
 * buffer (byte swapped, because the processor reads the RAM of the host
 * in its own endianness) and the page of the buffer (the address divided
 * by 4 MiB) goes to the DSPP, split in two fields.
 *
 * Copyright (C) 2026 Polycom HDX clean-room reimplementation
 */

#include <linux/capability.h>
#include <linux/cdev.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/pci.h>
#include <linux/poll.h>
#include <linux/sched.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/swab.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/remoteproc/hdx-dsp-dma.h>

#include <uapi/linux/hdx_media.h>
#include <uapi/linux/ti_dm642_link.h>

#include "ti_dm642_link.h"

#define TI_DM642_LINK_VENDOR	0x104c
#define TI_DM642_LINK_DEVICE	0x9065

/*
 * The type of the processor in the table of the ipc.ko of the factory: 1
 * is the TriMedia, 2 is this one and 3 is the DaVinci-HD.  The avc asks
 * for it with the ioctl 1 of /dev/dsp/sdramN to know how many processors
 * of each family the board has.
 */
#define TI_DM642_LINK_DSP_TYPE	2

/* ---------------------------------------------------------------------- */
/* The registers of the processor                                          */
/* ---------------------------------------------------------------------- */

/*
 * The registers of the processor are in the window of BAR1, at the offset
 * (reg - 0x01800000), which is the arithmetic of the vfrob_write_reg()
 * of the vload of the factory [re/out/vload.c:756].
 */
#define TI_DM642_REG(reg)	((u32)((reg) - 0x01800000))

/* The memory interface of the processor (EMIFA) [SPRS200N, Table 5-21]. */
#define TI_DM642_GBLCTL		0x01800000	/* the global control */
#define TI_DM642_CECTL1		0x01800004	/* the control of the space CE1 */
#define TI_DM642_CECTL0		0x01800008	/* the control of the space CE0 */
#define TI_DM642_CECTL2		0x01800010	/* the control of the space CE2 */
#define TI_DM642_CECTL3		0x01800014	/* the control of the space CE3 */
#define TI_DM642_SDCTL		0x01800018	/* the control of the SDRAM */
#define TI_DM642_SDTIM		0x0180001c	/* the refresh of the SDRAM */
#define TI_DM642_SDEXT		0x01800020	/* the extension of the SDRAM */
#define TI_DM642_CESEC1		0x01800044	/* the secondary control of CE1 */
#define TI_DM642_CESEC0		0x01800048	/* the secondary control of CE0 */
#define TI_DM642_CESEC2		0x01800050	/* the secondary control of CE2 */
#define TI_DM642_CESEC3		0x01800054	/* the secondary control of CE3 */

/* The configuration of la cache [SPRS200N, Table 2-2]. */
#define TI_DM642_CCFG		0x01840000	/* the configuration of the cache */
#define TI_DM642_MAR128		0x01848200	/* the attributes of the CE0 range */
#define TI_DM642_L2WBINV	0x01845004	/* the writeback invalidate all */

/* El módulo del PCI [SPRS200N, Table 5-41; SPRU581, §15.3]. */
#define TI_DM642_RSTSRC		0x01c00000	/* the reset source and status */
#define TI_DM642_PCIIS		0x01c00008	/* the source of the interrupts */
#define TI_DM642_PCIIEN		0x01c0000c	/* the enable of the interrupts */
#define TI_DM642_DSPMA		0x01c00010	/* the DSP master address */
#define TI_DM642_PCIMA		0x01c00014	/* the PCI master address */
#define TI_DM642_PCIMC		0x01c00018	/* the PCI master control */
#define TI_DM642_CDSPA		0x01c0001c	/* the current DSP address */
#define TI_DM642_CPCIA		0x01c00020	/* the current PCI address */
#define TI_DM642_CCNT		0x01c00024	/* the current byte count */
#define TI_DM642_HSR		0x01c1fff0	/* the host status */
#define TI_DM642_HDCR		0x01c1fff4	/* the host-to-DSP control */
#define TI_DM642_DSPP		0x01c1fff8	/* the DSP page (the trap word) */
#define TI_DM642_TRCTL		0x01c30000	/* the control of the transfer */

/* The bits of la HDCR [SPRU581, Table 35]. */
#define TI_DM642_HDCR_PCIBOOT	BIT(2)	/* the processor boots from the PCI */
#define TI_DM642_HDCR_DSPINT	BIT(1)	/* the interrupt that lo saca de reset */
#define TI_DM642_HDCR_WARMRESET	BIT(0)	/* el reset caliente del procesador */

/* Los bits de la RSTSRC [SPRU581, Table 36]. */
#define TI_DM642_RSTSRC_INTRST	BIT(4)	/* hay que armarlo antes de otro IRQ */
#define TI_DM642_RSTSRC_INTREQ	BIT(3)	/* el procesador pide una interrupción */

/* Los bits de la HSR [SPRU581, Table 34; dm642_pci.h: enum HSRBits]. */
#define TI_DM642_HSR_INTSRC	BIT(0)	/* el IRQ del procesador, pendiente */
#define TI_DM642_HSR_INTAVAL	BIT(1)	/* el valor de la línea PINTA */
#define TI_DM642_HSR_INTAM	BIT(2)	/* la máscara del IRQ del procesador */

/* Los bits de la PCIMC [SPRU581, Table 44]. */
#define TI_DM642_PCIMC_CNT_SHIFT	16
#define TI_DM642_PCIMC_CNT_MASK	0xffff
#define TI_DM642_PCIMC_FLUSH	0	/* flush de la transferencia */
#define TI_DM642_PCIMC_WRITE	1	/* una escritura del master */
#define TI_DM642_PCIMC_READPREF	2	/* una lectura del master */
#define TI_DM642_PCIMC_READNOPREF	3	/* una lectura del master */

/*
 * The bits of the PCIIS that say that the master aborted: PCITARGET is the
 * bit 1 and PCIMASTER the bit 2 (the bit 0 is PWRMGMT), as in csl_pcihal.h
 * of the CSL of TI.  With 0x3 a master abort was never seen.
 */
#define TI_DM642_PCIIS_ABORTS	0x6

/* El final de la transferencia: los bits de start vuelven a cero. */
#define TI_DM642_PCIMC_START	0x7

/* El estado del master. */
#define TI_DM642_XFER_BUSY	BIT(0)	/* hay una transferencia en curso */
#define TI_DM642_XFER_ERROR	BIT(1)	/* la transferencia falló */

/* ---------------------------------------------------------------------- */
/* La configuración del procesador                                        */
/* ---------------------------------------------------------------------- */

/**
 * struct ti_dm642_cfg - one register of the configuration of the processor
 * @reg: the address of the register in the space of the processor
 * @val: the value that the factory writes
 */
struct ti_dm642_cfg {
	u32 reg;
	u32 val;
};

/*
 * The configuration of the processor, with the order of the writes of
 * vfrob_reset_cfg_mem_g3() of the avc of the factory
 * [re/out/avc-dsp/dsp_ipc.c:1498-1537].  The names of the registers are
 * the ones of the data sheet of the TMS320DM642 [SPRS200N, Tables 5-21
 * and 2-2].
 */
static const struct ti_dm642_cfg ti_dm642_cfg_g3[] = {
	{ TI_DM642_GBLCTL,	0x00012020 },
	{ TI_DM642_CECTL0,	0xffffffd3 },
	{ TI_DM642_CECTL1,	0xffffff03 },
	{ TI_DM642_CECTL2,	0xffffff03 },
	{ TI_DM642_CECTL3,	0xffffff03 },
	{ TI_DM642_CESEC1,	0x00000002 },
	{ TI_DM642_CESEC0,	0x00000002 },
	{ TI_DM642_CESEC2,	0x00000002 },
	{ TI_DM642_CESEC3,	0x00000002 },
	{ TI_DM642_SDTIM,	0x00000411 },
	{ TI_DM642_SDEXT,	0x0005452b },
	{ TI_DM642_SDCTL,	0x62228000 },
	/* the second write of the control of the SDRAM */
	{ TI_DM642_SDCTL,	0x63228000 },
};

/* ---------------------------------------------------------------------- */
/* El estado de un link                                                    */
/* ---------------------------------------------------------------------- */

static struct ti_dm642_link *ti_dm642_link_instances[TI_DM642_LINK_MAX_INSTANCES];
static BLOCKING_NOTIFIER_HEAD(ti_dm642_link_notifier);
static dev_t ti_dm642_link_devt;
static int ti_dm642_link_instances_count;
static struct class *ti_dm642_link_class;

/* ---------------------------------------------------------------------- */
/* Los parámetros del módulo                                               */
/* ---------------------------------------------------------------------- */

static unsigned int xfer_timeout = 100;
module_param(xfer_timeout, uint, 0444);
MODULE_PARM_DESC(xfer_timeout,
		 "How long the driver waits for the end of a transfer of the processor, in milliseconds.");

/* ---------------------------------------------------------------------- */
/* Los accesores                                                           */
/* ---------------------------------------------------------------------- */

/*
 * The registers of the processor: the value that is written is the value
 * that the processor reads, because the writel() of the powerpc is the
 * little endian accessor and the processor is little endian.  It is the
 * same transaction, byte for byte, as the one of the factory.
 */
/**
 * ti_dm642_page - the page of the register file that holds a register
 * @ln: the link
 * @reg: the address of the register in the space of the processor
 *
 * The window of the registers is 8 MiB and the TLB of the e300 is small,
 * so the driver maps only the four pages that it uses.  The user space
 * maps the whole window with mmap(), que es lo que necesita el firmware
 * de fábrica.
 */
static inline void __iomem *ti_dm642_page(struct ti_dm642_link *ln, u32 reg)
{
	if (reg < 0x01810000UL)
		return ln->regs_emif;
	if (reg < 0x01850000UL)
		return ln->regs_ccfg;
	if (reg < 0x01c10000UL)
		return ln->regs_pci;

	return ln->regs_io;
}

/**
 * ti_dm642_reg_mapped - is the register in one of the pages that are mapped?
 * @reg: the address of the register in the space of the processor
 *
 * ti_dm642_page() picks a page by ranges, so an address outside of the four
 * mapped pages would alias a register of the page (0x01845004 would be
 * 0x01840004).  The ioctl of the registers only accepts the mapped ones.
 */
static bool ti_dm642_reg_mapped(u32 reg)
{
	static const u32 pages[] = {
		0x01800000,	/* regs_emif */
		0x01840000,	/* regs_ccfg */
		0x01c00000,	/* regs_pci */
		0x01c1f000,	/* regs_io */
	};
	unsigned int i;

	if (reg & 3)
		return false;

	for (i = 0; i < ARRAY_SIZE(pages); i++)
		if (reg >= pages[i] && reg - pages[i] < PAGE_SIZE)
			return true;

	return false;
}

static inline void ti_dm642_write_reg(struct ti_dm642_link *ln, u32 reg,
				      u32 val)
{
	writel(val, ti_dm642_page(ln, reg) + (reg & (PAGE_SIZE - 1)));
}

static inline u32 ti_dm642_read_reg(struct ti_dm642_link *ln, u32 reg)
{
	return readl(ti_dm642_page(ln, reg) + (reg & (PAGE_SIZE - 1)));
}

/*
 * The trap word and the release from reset of the ipc.ko of the factory
 * were written with a plain 32 bit store, that is, with the bytes in the
 * order of the bus (big endian).  The processor is little endian, so it
 * reads the byte reverse of the value: __swab32() reproduces the
 * transaction of the factory byte for byte.
 */
static inline void ti_dm642_write_legacy(struct ti_dm642_link *ln, u32 reg,
					 u32 val)
{
	writel(__swab32(val),
	       ti_dm642_page(ln, reg) + (reg & (PAGE_SIZE - 1)));
}

static inline u32 ti_dm642_read_legacy(struct ti_dm642_link *ln, u32 reg)
{
	return __swab32(readl(ti_dm642_page(ln, reg) + (reg & (PAGE_SIZE - 1))));
}

/*
 * The HSR, the HDCR and the DSPP are in the window of the registers (BAR1)
 * and, as a copy, in the space of the I/O ports (BAR2).  The driver uses
 * BAR1 only, like the ipc.ko of the factory, which writes the release
 * from reset and the trap word at BAR1 + 0x41FFF4 / 0x41FFF8
 * [re/out/ipc.c:624, 766].
 *
 * The I/O ports of the HDX cannot be reached at all: its U-Boot leaves no
 * local access window for the I/O space of the PCI (PCILAWBAR0/1 = the
 * memory at 0x80000000 and 0x70000000 only) and the outbound window of
 * the I/O (POTAR1/POBAR1/POCMR1 = 0 / 0xE2000000 / 0xC00FF000) is 1 MiB,
 * while the BAR2 of the processors is at 0xFFxxxx.  An access to that
 * space ends with a Transfer Error Acknowledge, which is a machine check
 * of the core in the middle of the module load [measured on the HDX,
 * 2026-10-22: IMMR+0x60..0x6c, +0x8418..0x8428; the netconsole of the
 * hang: "Caused by (from SRR1=49030): Transfer error ack signal"].
 */
static inline void ti_dm642_write_hdcr(struct ti_dm642_link *ln, u32 val)
{
	ti_dm642_write_reg(ln, TI_DM642_HDCR, val);
}

static inline u32 ti_dm642_read_hdcr(struct ti_dm642_link *ln)
{
	return ti_dm642_read_reg(ln, TI_DM642_HDCR);
}

static inline u32 ti_dm642_read_hsr(struct ti_dm642_link *ln)
{
	return ti_dm642_read_reg(ln, TI_DM642_HSR);
}

static inline void ti_dm642_write_hsr(struct ti_dm642_link *ln, u32 val)
{
	ti_dm642_write_reg(ln, TI_DM642_HSR, val);
}

/* ---------------------------------------------------------------------- */
/* La configuración del procesador                                         */
/* ---------------------------------------------------------------------- */

/**
 * ti_dm642_cfg - program the configuration of the processor
 * @ln: the link
 *
 * The sequence is the one of vfrob_reset_cfg_mem_g3() of the avc of the
 * factory, with the order of the writes and the double write of the
 * control of the SDRAM.
 */
static void ti_dm642_cfg(struct ti_dm642_link *ln)
{
	const struct ti_dm642_cfg *cfg;
	u32 val;

	/* the warm reset of the processor, the first thing that the firmware does */
	ti_dm642_write_hdcr(ln, TI_DM642_HDCR_WARMRESET);

	for (cfg = ti_dm642_cfg_g3; cfg < ti_dm642_cfg_g3 +
	     ARRAY_SIZE(ti_dm642_cfg_g3); cfg++)
		ti_dm642_write_reg(ln, cfg->reg, cfg->val);

	/* the mode of the cache: the enable of the configuration */
	val = ti_dm642_read_reg(ln, TI_DM642_CCFG);
	ti_dm642_write_reg(ln, TI_DM642_CCFG, val | 0x300);
}

/**
 * ti_dm642_run - release the processor from reset
 * @ln: the link
 *
 * The interrupt of the HDCR is the one that takes the core out of reset
 * [SPRU581, Table 35], and it is the write that the factory does with
 * vfrob_run() [re/out/avc-dsp/dsp_ipc.c:1448-1480].
 */
static void ti_dm642_poll_kick(struct ti_dm642_link *ln);

void ti_dm642_link_run(struct ti_dm642_link *ln)
{
	/*
	 * Soltarlo es lo que lo hace pedir al host: el sondeo del HSR, al
	 * ritmo rápido desde antes (ver ti_dm642_poll_hsr()).
	 */
	WRITE_ONCE(ln->poll_event, jiffies);
	ti_dm642_poll_kick(ln);
	ti_dm642_write_hdcr(ln, TI_DM642_HDCR_DSPINT);
}
EXPORT_SYMBOL_GPL(ti_dm642_link_run);

/**
 * ti_dm642_reset - put the processor in reset
 * @ln: the link
 */
void ti_dm642_link_reset(struct ti_dm642_link *ln)
{
	ti_dm642_write_hdcr(ln, TI_DM642_HDCR_WARMRESET);
}
EXPORT_SYMBOL_GPL(ti_dm642_link_reset);

/* ---------------------------------------------------------------------- */
/* La página del procesador                                                */
/* ---------------------------------------------------------------------- */

/**
 * ti_dm642_set_page - the window of the memory that the host sees
 * @ln: the link
 * @page: the page (the address of the window divided by 4 MiB)
 *
 * The page is the DSPP register of the processor: it says which 4 MiB
 * window of the address space of the processor is the one that the host
 * sees in BAR0 [SPRU581, Table 36].  The value that the processor reads
 * is the page itself, in the bits 9:0.
 *
 * This register is also the "trap word" of the ipc.ko of the factory: it
 * writes the page of the buffer with the value split in two fields, which
 * the processor reads back as the page [re/out/ipc.c:766].
 */
static int ti_dm642_set_page(struct ti_dm642_link *ln, u32 page)
{
	if (page > 0x3ff)
		return -EINVAL;

	ti_dm642_write_reg(ln, TI_DM642_DSPP, page);

	return 0;
}

/**
 * ti_dm642_get_page - the window of the memory that the host sees
 * @ln: the link
 *
 * The answer is the page, or zero if the register is not there.
 */
/**
 * ti_dm642_link_configure - warm reset and the configuration of the factory
 * @ln: the link
 *
 * The processor stays in reset with its EMIF programmed: the memory can be
 * loaded through BAR0 and then ti_dm642_link_run() starts it.
 */
void ti_dm642_link_configure(struct ti_dm642_link *ln)
{
	ti_dm642_cfg(ln);
	ln->configured = true;
}
EXPORT_SYMBOL_GPL(ti_dm642_link_configure);

/**
 * ti_dm642_link_set_page - the 4 MiB window of the processor seen in BAR0
 * @ln: the link
 * @page: the page (the address of the processor >> 22)
 *
 * The caller serializes the users of the window.
 */
int ti_dm642_link_set_page(struct ti_dm642_link *ln, u32 page)
{
	return ti_dm642_set_page(ln, page);
}
EXPORT_SYMBOL_GPL(ti_dm642_link_set_page);

static u32 ti_dm642_get_page(struct ti_dm642_link *ln)
{
	return ti_dm642_read_reg(ln, TI_DM642_DSPP) & 0x3ff;
}

/* ---------------------------------------------------------------------- */
/* El trap word                                                            */
/* ---------------------------------------------------------------------- */

/**
 * ti_dm642_handshake - publish the handshake word in the memory of the processor
 * @ln: the link
 * @page: the page of the processor that is visible in BAR0
 * @offset: the offset of the word inside the page
 * @value: the value to publish
 *
 * The handshake is a word of the memory of the processor: the host writes
 * it there, through the window of BAR0, and the processor reads it
 * [dm642.c: request_io()].  The page of the window is the one that says
 * the DSPP register.
 *
 * The answer is -EINVAL if the word is not inside the window or the page
 * does not exist.
 */
static int ti_dm642_handshake(struct ti_dm642_link *ln, u32 page,
			      u32 offset, u32 value)
{
	int ret;

	/* a whole word, aligned, inside the window of BAR0 */
	if (offset > TI_DM642_LINK_MEM_WINDOW - 4 || (offset & 3))
		return -EINVAL;

	ret = ti_dm642_set_page(ln, page);
	if (ret)
		return ret;

	writel(value, ln->dspmem + offset);
	return 0;
}

/* ---------------------------------------------------------------------- */
/* El motor del processor                                                  */
/* ---------------------------------------------------------------------- */

#define TI_DM642_DAVINCI	0xb002	/* the DM6467 (104c:b002) */

/*
 * Nobody writes to (or reads from) a DM6467 with a free address, not even
 * with CAP_SYS_RAWIO: a transfer in flight while one of them is reset hangs
 * the bus, and only the permission of dm6467_rproc (peer_begin()/peer_end())
 * excludes the reset.  What goes on the bus are the low 32 bits.
 */
static bool ti_dm642_target_ok(u64 addr, u32 len)
{
	struct pci_dev *p = NULL;
	u64 a = (u32)addr, end = a + len;
	bool ok = end <= 0x100000000ULL;
	int i;

	while (ok && (p = pci_get_device(TI_DM642_LINK_VENDOR, TI_DM642_DAVINCI, p))) {
		for (i = 0; i < PCI_STD_NUM_BARS; i++) {
			u64 b, l = pci_resource_len(p, i);

			if (!l || !(pci_resource_flags(p, i) & IORESOURCE_MEM))
				continue;
			b = pci_bus_address(p, i);
			if (a < b + l && b < end)
				ok = false;
		}
	}
	pci_dev_put(p);
	return ok;
}

/**
 * ti_dm642_dma - move a buffer with the engine of the processor
 * @ln: the link
 * @xfer: the transfer
 *
 * The master of the processor reads the buffer in its own memory and
 * writes it in the address of the PCI bus, with the three registers of
 * the master: the DSP master address, the PCI master address and the PCI
 * master control (the count and the start) [SPRU581, §8.1].  The target
 * can be the memory of the video of the control FPGA (0123:0001, BAR2,
 * 0x70000000), so not a single byte of the frame goes through the CPU.
 */
static int ti_dm642_dma(struct ti_dm642_link *ln,
			const struct ti_dm642_link_dma *xfer)
{
	unsigned long deadline;
	u32 stat, start;

	if (!xfer->len || xfer->len > TI_DM642_LINK_MAX_XFER)
		return -EINVAL;

	/*
	 * The direction, seen from the master (the processor): WRITE moves
	 * the memory of the processor to the bus, READ the bus to the memory
	 * of the processor [SPRU581, Table 44; the reference driver of TI
	 * does the same, dm642.c: dm642_dma_write() / dm642_dma_read()].
	 */
	if ((xfer->flags & TI_DM642_LINK_DMA_READ) &&
	    (xfer->flags & TI_DM642_LINK_DMA_WRITE))
		return -EINVAL;
	start = (xfer->flags & TI_DM642_LINK_DMA_READ) ?
		TI_DM642_PCIMC_READNOPREF : TI_DM642_PCIMC_WRITE;
	if (!ti_dm642_target_ok(xfer->pci_addr & ~3ULL, xfer->len + 3))
		return -EPERM;

	deadline = jiffies + msecs_to_jiffies(xfer->timeout_ms ?
					       xfer->timeout_ms : xfer_timeout);

	/*
	 * The PCIIS is write-1-to-clear: the driver of TI on the processor
	 * clears one source by writing its mask, and all of them with 0xfff
	 * [referencias/dm642-pci/target/iom_driver/c64xx_pci.c:402, 708].
	 * The bits that the driver looks at after the transfer are cleared
	 * before it, so that an abort of an older transfer is not taken for
	 * one of this one.  Only those bits: the others belong to the
	 * program of the processor.
	 */
	ti_dm642_write_reg(ln, TI_DM642_PCIIS, TI_DM642_PCIIS_ABORTS);

	/* the address in the space of the processor (word aligned) */
	ti_dm642_write_reg(ln, TI_DM642_DSPMA, (u32)(xfer->dsp_addr & ~3ULL));
	/* the address in the space of the PCI bus (word aligned) */
	ti_dm642_write_reg(ln, TI_DM642_PCIMA, (u32)(xfer->pci_addr & ~3ULL));
	/* the count and the start, with the direction */
	ti_dm642_write_reg(ln, TI_DM642_PCIMC,
			   (xfer->len << TI_DM642_PCIMC_CNT_SHIFT) | start);

	for (;;) {
		/* the start bits go back to zero when the transfer is done */
		stat = ti_dm642_read_reg(ln, TI_DM642_PCIMC);
		if (!(stat & TI_DM642_PCIMC_START))
			break;
		if (time_after(jiffies, deadline))
			return -ETIMEDOUT;
		usleep_range(50, 100);
	}

	/* the aborts of the master */
	if (ti_dm642_read_reg(ln, TI_DM642_PCIIS) & TI_DM642_PCIIS_ABORTS)
		return -EIO;

	return 0;
}

/* ---------------------------------------------------------------------- */
/* La interrupción                                                          */
/* ---------------------------------------------------------------------- */

/**
 * ti_dm642_service - take the request of the processor, if there is one
 * @ln: the link
 *
 * The answer is true if the processor was asking for the host.
 */
static bool ti_dm642_service(struct ti_dm642_link *ln)
{
	unsigned long flags;
	u32 status;

	/*
	 * The interrupt of the PCI may be shared with other devices of the
	 * board, so the handler has to say whether the interrupt was for it:
	 * the status of the processor is in its own register.
	 */
	status = ti_dm642_read_reg(ln, TI_DM642_HSR);
	if (!(status & TI_DM642_HSR_INTSRC))
		return false;

	/*
	 * The interrupt has to be acknowledged: writing a 1 in the INTSRC
	 * bit of the HSR deasserts the line, and the INTRST bit of the
	 * RSTSRC has to be armed before the next one [SPRU581, Tables 34
	 * and 36].  If it is not, the line stays asserted and the board
	 * ends in a reset by the watchdog.
	 */
	ti_dm642_write_reg(ln, TI_DM642_HSR, TI_DM642_HSR_INTSRC);
	ti_dm642_write_reg(ln, TI_DM642_RSTSRC, TI_DM642_RSTSRC_INTRST);

	spin_lock_irqsave(&ln->lock, flags);
	ln->events |= TI_DM642_LINK_EV_INTA;
	ln->event_seq++;
	spin_unlock_irqrestore(&ln->lock, flags);
	WRITE_ONCE(ln->poll_event, jiffies);

	wake_up(&ln->wait);

	{
		void (*cb)(void *) = READ_ONCE(ln->client_cb);

		if (cb)
			cb(READ_ONCE(ln->client_data));
	}

	return true;
}

void ti_dm642_link_set_client(struct ti_dm642_link *ln, void (*cb)(void *data),
			      void *data)
{
	unsigned long flags;

	spin_lock_irqsave(&ln->lock, flags);
	WRITE_ONCE(ln->client_data, data);
	WRITE_ONCE(ln->client_cb, cb);
	spin_unlock_irqrestore(&ln->lock, flags);
	if (cb)
		ti_dm642_poll_kick(ln);
}
EXPORT_SYMBOL_GPL(ti_dm642_link_set_client);

static irqreturn_t ti_dm642_irq(int irq, void *data)
{
	return ti_dm642_service(data) ? IRQ_HANDLED : IRQ_NONE;
}

/*
 * The INTA of the processors is not in the interrupt-map of the board:
 * the tree that the HDX ships maps only the slot of the TriMedia
 * (interrupt-map = <0x8000 0 0 1 &ipic 0x16 8>, dtb/g3.dtb), and the
 * ipc.ko of the factory does not take an interrupt of these devices (its
 * doorbell is the message unit of the 83xx, IMMR + 0x8068
 * [re/out/ipc.c:54]).  Without an interrupt the driver looks at the HSR
 * with a work.
 */
static unsigned int poll_ms = 10;
module_param(poll_ms, uint, 0444);
MODULE_PARM_DESC(poll_ms,
		 "Without an interrupt, how often the driver looks at the HSR of the processor, in milliseconds.");

/*
 * El sondeo en reposo.  El HSR sólo dice que el DSP pidió al host
 * (RSTSRC.INTREQ), y eso le importa a alguien en tres casos: hay un cliente
 * del kernel (ti_dm642_link_set_client(): hdx-dm642-cam con un flujo), hay
 * alguien dormido en el poll() del nodo, o el DSP viene pidiendo (entonces se
 * sigue al ritmo de siempre, para reconocerle cada pedido como antes).  Sin
 * ninguno de los tres, mirar cuatro DSP cada 10 ms era lo que más despertaba
 * al procesador con el equipo quieto (kworker/events, medido 2026-12-02): se
 * mira cada idle_poll_ms, sólo para que un pedido no quede sin reconocer.
 * El primero de los tres que aparece vuelve al ritmo rápido en el acto.
 */
static unsigned int idle_poll_ms = 500;
module_param(idle_poll_ms, uint, 0644);
MODULE_PARM_DESC(idle_poll_ms,
		 "Sin interrupción y sin nadie que espere al DSP, cada cuánto se mira el HSR, en milisegundos (0: siempre cada poll_ms, como antes).");

static unsigned int idle_hold_ms = 2000;
module_param(idle_hold_ms, uint, 0644);
MODULE_PARM_DESC(idle_hold_ms,
		 "Después de un pedido del DSP, cuánto se sigue mirando cada poll_ms, en milisegundos.");

static unsigned long ti_dm642_poll_fast(void)
{
	return max(1UL, msecs_to_jiffies(max(poll_ms, 1U)));
}

/* alguien empezó a esperar al DSP: si el sondeo dormía, ya */
static void ti_dm642_poll_kick(struct ti_dm642_link *ln)
{
	smp_mb();	/* con el de ti_dm642_poll_hsr(): uno de los dos ve al otro */
	if (ln->has_irq || !READ_ONCE(ln->poll_idle))
		return;
	WRITE_ONCE(ln->poll_idle, false);
	mod_delayed_work(system_wq, &ln->poll_work, 0);
}

static void ti_dm642_poll_hsr(struct work_struct *work)
{
	struct ti_dm642_link *ln = container_of(to_delayed_work(work),
						struct ti_dm642_link, poll_work);
	unsigned int idle = READ_ONCE(idle_poll_ms);
	unsigned long delay = ti_dm642_poll_fast();
	bool slow;

	ti_dm642_service(ln);

	slow = idle && msecs_to_jiffies(idle) > delay &&
	       !READ_ONCE(ln->client_cb) && !waitqueue_active(&ln->wait) &&
	       time_after(jiffies, READ_ONCE(ln->poll_event) +
				   msecs_to_jiffies(READ_ONCE(idle_hold_ms)));
	WRITE_ONCE(ln->poll_idle, slow);
	if (slow) {
		/*
		 * Otra vez, ya con la marca puesta: el que llegó entre la
		 * cuenta de arriba y la marca no la vio y no despertó a nadie.
		 */
		smp_mb();
		if (READ_ONCE(ln->client_cb) || waitqueue_active(&ln->wait)) {
			WRITE_ONCE(ln->poll_idle, false);
			slow = false;
		}
	}
	if (slow)
		delay = msecs_to_jiffies(idle);
	schedule_delayed_work(&ln->poll_work, delay);
}

static void ti_dm642_stop_poll(void *data)
{
	struct ti_dm642_link *ln = data;

	cancel_delayed_work_sync(&ln->poll_work);
	WRITE_ONCE(ln->poll_idle, false);	/* nadie lo vuelve a armar */
}

static void ti_dm642_disable_device(void *data)
{
	pci_disable_device(data);
}

/* ---------------------------------------------------------------------- */
/* El dispositivo de caracteres                                            */
/* ---------------------------------------------------------------------- */

static void ti_dm642_get_info(struct ti_dm642_link *ln,
			      struct ti_dm642_link_info *info)
{
	unsigned long flags;

	memset(info, 0, sizeof(*info));

	info->index = ln->index;
	info->irq = ln->pdev->irq;
	info->bar0 = pci_resource_start(ln->pdev, 0);
	info->bar1 = pci_resource_start(ln->pdev, 1);
	info->bar2 = pci_resource_start(ln->pdev, 2);
	info->bar0_size = pci_resource_len(ln->pdev, 0);
	info->bar1_size = pci_resource_len(ln->pdev, 1);
	info->bar2_size = pci_resource_len(ln->pdev, 2);

	info->state = ti_dm642_read_hsr(ln);
	info->configured = ln->configured;
	info->page = ti_dm642_get_page(ln);

	spin_lock_irqsave(&ln->lock, flags);
	info->events = ln->events;
	spin_unlock_irqrestore(&ln->lock, flags);
}

/**
 * ti_dm642_get_ep - the endpoints of the link
 * @ln: the link
 * @ep: the endpoint to fill
 *
 * The link has two endpoints: the memory of the processor (the window of
 * BAR0, which is the page that the DSPP register points at) and the
 * window of the registers (BAR1 and BAR2).
 */
static int ti_dm642_get_ep(struct ti_dm642_link *ln, struct hdx_endpoint *ep)
{
	switch (ep->type) {
	case HDX_EP_DM642_SDRAM:
		/*
		 * The address of the window is the page of the processor
		 * that the DSPP register points at: the host sees that page
		 * of the memory of the processor in BAR0.
		 */
		ep->instance = ln->index;
		ep->addr = (u64)ti_dm642_get_page(ln) << 22;
		ep->size = TI_DM642_LINK_MEM_WINDOW;
		ep->offset = 0;
		ep->length = TI_DM642_LINK_MEM_WINDOW;
		ep->caps = HDX_EP_C_DMA_SRC | HDX_EP_C_DMA_DST |
			   HDX_EP_C_MMAP | HDX_EP_C_PEER;
		ep->flags = 0;
		ep->dma_addr = ep->addr;
		return 0;

	case HDX_EP_DM642_REGS:
		ep->instance = ln->index;
		ep->addr = pci_resource_start(ln->pdev, 1);
		ep->size = pci_resource_len(ln->pdev, 1);
		ep->offset = 0;
		ep->length = ep->size;
		ep->caps = HDX_EP_C_MMAP;
		ep->flags = 0;
		ep->dma_addr = ep->addr;
		return 0;
	}

	return -EINVAL;
}

/**
 * ti_dm642_xfer - move bytes with the engine of the processor
 * @ln: the link
 * @xfer: the transfer
 *
 * The master of the processor writes in a direction of the bus of the PCI
 * (PCIMA), so it can reach the memory of the video of the control FPGA
 * (0123:0001, BAR2, 0x70000000) without the CPU in the data path.  It
 * cannot reach the DDR of the SoC, which is not on the bus: that is the
 * answer -EOPNOTSUPP, and never a copy with the CPU.
 */
static int ti_dm642_xfer(struct ti_dm642_link *ln, struct hdx_xfer *xfer)
{
	struct ti_dm642_link_dma dma;
	unsigned long flags;
	u64 dsp_addr, pci_addr;
	int ret;

	/* the source has to be the memory of the processor */
	if (xfer->src.type != HDX_EP_DM642_SDRAM)
		return -EOPNOTSUPP;

	/*
	 * The target has to be a space of the bus: the master of the
	 * processor only makes transactions of the PCI.
	 */
	if (xfer->dst.type != HDX_EP_FPGA_VIDEO &&
	    xfer->dst.type != HDX_EP_PCI_IO)
		return -EOPNOTSUPP;

	if (!xfer->length || xfer->length > TI_DM642_LINK_MAX_XFER)
		return -EINVAL;

	/* the origin, in the space of the processor */
	dsp_addr = (xfer->src.dma_addr ? xfer->src.dma_addr : xfer->src.addr) +
		   xfer->src.offset;

	/* the target, in the bus */
	pci_addr = xfer->dst.addr + xfer->dst.offset;

	/*
	 * The origin is always the memory of the processor and the target
	 * always the bus (both are checked above), so the master always
	 * writes to the bus [SPRU581, Table 44].
	 */
	memset(&dma, 0, sizeof(dma));
	dma.pci_addr = pci_addr;
	dma.dsp_addr = dsp_addr;
	dma.len = xfer->length;
	dma.flags = TI_DM642_LINK_DMA_WRITE;
	dma.timeout_ms = xfer->timeout_ms;

	mutex_lock(&ln->xfer_lock);
	ret = ti_dm642_dma(ln, &dma);
	mutex_unlock(&ln->xfer_lock);
	if (ret)
		return ret;

	spin_lock_irqsave(&ln->lock, flags);
	ln->xfer_bytes += xfer->length;
	ln->xfer_count++;
	spin_unlock_irqrestore(&ln->lock, flags);

	xfer->bytes = xfer->length;
	xfer->engine = HDX_ENGINE_DM642;
	xfer->status = 0;

	return 0;
}

static long ti_dm642_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct ti_dm642_link *ln = file->private_data;
	void __user *argp = (void __user *)arg;
	struct ti_dm642_link_dma xfer;
	struct ti_dm642_link_page page;
	struct ti_dm642_link_reg reg;
	struct ti_dm642_link_info info;
	struct hdx_dev_info hdx_info, hdx_stats;
	unsigned long flags;
	int ret;

	switch (cmd) {
	case HDX_MEDIA_IOC_GET_INFO:
	case HDX_MEDIA_IOC_STATS: {
		struct hdx_dev_info *dev_info;

		if (cmd == HDX_MEDIA_IOC_GET_INFO)
			dev_info = &hdx_info;
		else
			dev_info = &hdx_stats;
		memset(dev_info, 0, sizeof(*dev_info));
		dev_info->vendor = TI_DM642_LINK_VENDOR;
		dev_info->device = TI_DM642_LINK_DEVICE;
		dev_info->instance = ln->index;
		dev_info->irq = ln->pdev->irq;
		dev_info->node = ln->index;
		dev_info->engines = HDX_ENGINE_DM642;
		dev_info->endpoints = 2;
		spin_lock_irqsave(&ln->lock, flags);
		dev_info->xfer_bytes = ln->xfer_bytes;
		dev_info->xfer_count = ln->xfer_count;
		spin_unlock_irqrestore(&ln->lock, flags);
		/*
		 * cpu_bytes stays 0, and that is not a measure: no path of
		 * this driver copies data with the CPU (the transfers are the
		 * master of the processor, and the user space maps the
		 * windows with mmap() and copies itself), so there is nothing
		 * to count.
		 */
		if (copy_to_user(argp, dev_info, sizeof(*dev_info)))
			return -EFAULT;
		return 0;
	}

	case HDX_MEDIA_IOC_NUM_EP: {
		__u32 num = 2;

		if (copy_to_user(argp, &num, sizeof(num)))
			return -EFAULT;
		return 0;
	}

	case HDX_MEDIA_IOC_GET_EP: {
		struct hdx_endpoint ep;

		if (copy_from_user(&ep, argp, sizeof(ep)))
			return -EFAULT;
		if (ep.type != HDX_EP_DM642_SDRAM && ep.type != HDX_EP_DM642_REGS)
			return -EOPNOTSUPP;
		ret = ti_dm642_get_ep(ln, &ep);
		if (ret)
			return ret;
		if (copy_to_user(argp, &ep, sizeof(ep)))
			return -EFAULT;
		return 0;
	}

	case HDX_MEDIA_IOC_XFER: {
		struct hdx_xfer xfer;

		/* the target is a free address of the bus */
		if (!capable(CAP_SYS_RAWIO))
			return -EPERM;
		if (copy_from_user(&xfer, argp, sizeof(xfer)))
			return -EFAULT;
		ret = ti_dm642_xfer(ln, &xfer);
		xfer.status = ret;
		if (copy_to_user(argp, &xfer, sizeof(xfer)))
			return -EFAULT;
		return ret;
	}

	case TI_DM642_LINK_IOC_INFO:
		if (copy_from_user(&info, argp, sizeof(info)))
			return -EFAULT;
		if (info.index >= TI_DM642_LINK_MAX_INSTANCES)
			return -EINVAL;
		if (ti_dm642_link_instances[info.index] != ln)
			return -EINVAL;
		ti_dm642_get_info(ln, &info);
		if (copy_to_user(argp, &info, sizeof(info)))
			return -EFAULT;
		return 0;

	case TI_DM642_LINK_IOC_DMA:
		/* a free address of the bus */
		if (!capable(CAP_SYS_RAWIO))
			return -EPERM;
		if (copy_from_user(&xfer, argp, sizeof(xfer)))
			return -EFAULT;

		mutex_lock(&ln->xfer_lock);
		ret = ti_dm642_dma(ln, &xfer);
		mutex_unlock(&ln->xfer_lock);
		if (ret)
			return ret;

		if (xfer.flags & TI_DM642_LINK_DMA_BLOCK) {
			unsigned int left = xfer.timeout_ms ?
					   xfer.timeout_ms : xfer_timeout;

			while (left--) {
				u32 stat = ti_dm642_read_reg(ln, TI_DM642_PCIMC);

				if (!(stat & TI_DM642_PCIMC_START))
					break;
				usleep_range(1000, 2000);
			}
		}
		return 0;

	case TI_DM642_LINK_IOC_SET_PAGE:
		/* it writes a word anywhere in the processor, its registers included */
		if (!capable(CAP_SYS_RAWIO))
			return -EPERM;
		if (copy_from_user(&page, argp, sizeof(page)))
			return -EFAULT;
		return ti_dm642_handshake(ln, page.page, page.offset,
					  page.value);

	case TI_DM642_LINK_IOC_GET_PAGE:
		if (copy_from_user(&page, argp, sizeof(page)))
			return -EFAULT;
		page.page = ti_dm642_get_page(ln);
		page.reserved = 0;
		if (copy_to_user(argp, &page, sizeof(page)))
			return -EFAULT;
		return 0;

	case TI_DM642_LINK_IOC_REG:
		/* a raw write to the registers of a bus master */
		if (!capable(CAP_SYS_RAWIO))
			return -EPERM;
		if (copy_from_user(&reg, argp, sizeof(reg)))
			return -EFAULT;
		/*
		 * The window of the registers is the space of the processor
		 * from 0x01800000 [dm642_pci.h: MMR_BASE], but the driver
		 * only maps four pages of it: the rest is reachable with
		 * mmap() of the second half of the node.
		 */
		if (!ti_dm642_reg_mapped(reg.reg))
			return -EINVAL;
		ti_dm642_write_reg(ln, reg.reg, reg.val);
		reg.val = ti_dm642_read_reg(ln, reg.reg);
		if (copy_to_user(argp, &reg, sizeof(reg)))
			return -EFAULT;
		return 0;

	case TI_DM642_LINK_IOC_RESET:
		if (!capable(CAP_SYS_RAWIO))
			return -EPERM;
		ti_dm642_link_reset(ln);
		return 0;

	case TI_DM642_LINK_IOC_RUN:
		if (!capable(CAP_SYS_RAWIO))
			return -EPERM;
		ti_dm642_link_run(ln);
		return 0;

	case TI_DM642_LINK_IOC_ACK:
		if (copy_from_user(&info, argp, sizeof(info)))
			return -EFAULT;
		spin_lock_irqsave(&ln->lock, flags);
		ln->events &= ~info.events;
		spin_unlock_irqrestore(&ln->lock, flags);
		return 0;
	}

	return -ENOTTY;
}

static int ti_dm642_open(struct inode *inode, struct file *file)
{
	struct ti_dm642_link *ln;

	/* the cdev va embebido en la instancia, así que se llega a ella */
	ln = container_of(inode->i_cdev, struct ti_dm642_link, cdev);
	file->private_data = ln;

	return nonseekable_open(inode, file);
}

static ssize_t ti_dm642_read(struct file *file, char __user *buf, size_t count,
			     loff_t *ppos)
{
	struct ti_dm642_link *ln = file->private_data;
	struct ti_dm642_link_info info;
	unsigned long flags;

	if (count < sizeof(info))
		return -EINVAL;

	/* el que lee sin poll(): el HSR se mira a su ritmo */
	ti_dm642_poll_kick(ln);

	spin_lock_irqsave(&ln->lock, flags);
	info.events = ln->events;
	info.reserved = ln->event_seq;
	ln->events = 0;
	spin_unlock_irqrestore(&ln->lock, flags);

	if (copy_to_user(buf, &info, sizeof(info)))
		return -EFAULT;

	return sizeof(info);
}

static __poll_t ti_dm642_poll(struct file *file, poll_table *wait)
{
	struct ti_dm642_link *ln = file->private_data;
	unsigned long flags;
	__poll_t mask = 0;

	poll_wait(file, &ln->wait, wait);
	ti_dm642_poll_kick(ln);

	spin_lock_irqsave(&ln->lock, flags);
	if (ln->events)
		mask |= EPOLLIN | EPOLLRDNORM;
	spin_unlock_irqrestore(&ln->lock, flags);

	return mask;
}

/**
 * ti_dm642_mmap - map the memory or the registers of the processor
 * @file: the file
 * @vma: the area
 *
 * The factory firmware maps the two windows with mmap() and MAP_SHARED,
 * so the mapping has to be a real one of the BAR and not a copy.  The
 * offset of the area selects the window: the memory of the processor
 * (BAR0) for the first half of the file and the window of the registers
 * (BAR1) for the second half.
 */
static int ti_dm642_mmap(struct file *file, struct vm_area_struct *vma)
{
	struct ti_dm642_link *ln = file->private_data;
	unsigned long offset = vma->vm_pgoff << PAGE_SHIFT;

	return ti_dm642_mmap_bar(ln, vma,
				 (offset & TI_DM642_LINK_REG_WINDOW) ? 1 : 0);
}

static const struct file_operations ti_dm642_fops = {
	.owner		= THIS_MODULE,
	.open		= ti_dm642_open,
	.read		= ti_dm642_read,
	.poll		= ti_dm642_poll,
	.unlocked_ioctl	= ti_dm642_ioctl,
	.compat_ioctl	= compat_ptr_ioctl,
	.mmap		= ti_dm642_mmap,
	.llseek		= noop_llseek,
};

/* ---------------------------------------------------------------------- */
/* Los atributos de sysfs                                                  */
/* ---------------------------------------------------------------------- */

static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct ti_dm642_link *ln = dev_get_drvdata(dev);

	return scnprintf(buf, PAGE_SIZE,
			 "hsr 0x%08x hdcr 0x%08x dspp 0x%08x ccfg 0x%08x configured %u\n",
			 ti_dm642_read_reg(ln, TI_DM642_HSR),
			 ti_dm642_read_reg(ln, TI_DM642_HDCR),
			 ti_dm642_read_reg(ln, TI_DM642_DSPP),
			 ti_dm642_read_reg(ln, TI_DM642_CCFG),
			 ln->configured);
}
static DEVICE_ATTR_RO(state);

static ssize_t dma_show(struct device *dev, struct device_attribute *attr,
			char *buf)
{
	struct ti_dm642_link *ln = dev_get_drvdata(dev);

	return scnprintf(buf, PAGE_SIZE,
			 "dspma 0x%08x pcima 0x%08x pcimc 0x%08x ccnt 0x%08x cpcia 0x%08x\n",
			 ti_dm642_read_reg(ln, TI_DM642_DSPMA),
			 ti_dm642_read_reg(ln, TI_DM642_PCIMA),
			 ti_dm642_read_reg(ln, TI_DM642_PCIMC),
			 ti_dm642_read_reg(ln, TI_DM642_CCNT),
			 ti_dm642_read_reg(ln, TI_DM642_CPCIA));
}
static DEVICE_ATTR_RO(dma);

static ssize_t handshake_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct ti_dm642_link *ln = dev_get_drvdata(dev);

	return scnprintf(buf, PAGE_SIZE, "0x%08x\n", READ_ONCE(*ln->handshake));
}
static DEVICE_ATTR_RO(handshake);

static ssize_t events_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct ti_dm642_link *ln = dev_get_drvdata(dev);
	unsigned long flags;
	u32 events;

	spin_lock_irqsave(&ln->lock, flags);
	events = ln->events;
	spin_unlock_irqrestore(&ln->lock, flags);

	return scnprintf(buf, PAGE_SIZE, "0x%08x\n", events);
}
static DEVICE_ATTR_RO(events);

static struct attribute *ti_dm642_attrs[] = {
	&dev_attr_state.attr,
	&dev_attr_dma.attr,
	&dev_attr_handshake.attr,
	&dev_attr_events.attr,
	NULL,
};

static const struct attribute_group ti_dm642_attr_group = {
	.attrs = ti_dm642_attrs,
};

static const struct attribute_group *ti_dm642_groups[] = {
	&ti_dm642_attr_group,
	NULL,
};

/* ---------------------------------------------------------------------- */
/* El probe                                                                */
/* ---------------------------------------------------------------------- */

/**
 * ti_dm642_free_mailbox - free the RAM that the processor sees
 * @data: the link
 */
static void ti_dm642_free_mailbox(void *data)
{
	struct ti_dm642_link *ln = data;

	dma_free_coherent(ln->dev, TI_DM642_LINK_MEM_WINDOW, ln->mailbox,
			  ln->mailbox_dma);
}

/**
 * ti_dm642_link_get - the instance of a link
 * @index: the number of the instance
 *
 * The answer is NULL if there is no such link.
 */
struct ti_dm642_link *ti_dm642_link_get(u32 index)
{
	if (index >= TI_DM642_LINK_MAX_INSTANCES)
		return NULL;

	return ti_dm642_link_instances[index];
}
EXPORT_SYMBOL_GPL(ti_dm642_link_get);

/**
 * ti_dm642_mmap_bar - map one of the windows of the processor
 * @ln: the link
 * @vma: the area to map
 * @bar: the BAR to map (0 is the memory of the processor, 1 the registers)
 */
int ti_dm642_mmap_bar(struct ti_dm642_link *ln, struct vm_area_struct *vma,
		      int bar)
{
	unsigned long offset = vma->vm_pgoff << PAGE_SHIFT;
	unsigned long size = vma->vm_end - vma->vm_start;
	u64 phys;

	if (bar < 0 || bar > 1)
		return -EINVAL;

	/*
	 * BAR1 has the registers of the PCI master, and with BAR0 (the program
	 * of the processor, and its registers through the DSPP) the result is
	 * the same: a write to any address of the bus.  This is also the mmap()
	 * of the legacy nodes.
	 */
	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;

	if (offset + size > pci_resource_len(ln->pdev, bar))
		return -EINVAL;

	/*
	 * The address of the BAR is the address of the bus, which on the
	 * 83xx is also the physical address of the CPU.
	 */
	phys = pci_resource_start(ln->pdev, bar) + offset;

	vma->vm_page_prot = pgprot_noncached(vm_get_page_prot(vma->vm_flags));

	return remap_pfn_range(vma, vma->vm_start, phys >> PAGE_SHIFT, size,
			       vma->vm_page_prot);
}
EXPORT_SYMBOL_GPL(ti_dm642_mmap_bar);

/**
 * ti_dm642_link_notify_register - be told of the links
 * @nb: the notifier
 *
 * The answer is zero if the notifier is registered.
 */
int ti_dm642_link_notify_register(struct notifier_block *nb)
{
	return blocking_notifier_chain_register(&ti_dm642_link_notifier, nb);
}
EXPORT_SYMBOL_GPL(ti_dm642_link_notify_register);

/**
 * ti_dm642_link_notify_unregister - do not tell of the links anymore
 * @nb: the notifier
 */
void ti_dm642_link_notify_unregister(struct notifier_block *nb)
{
	blocking_notifier_chain_unregister(&ti_dm642_link_notifier, nb);
}
EXPORT_SYMBOL_GPL(ti_dm642_link_notify_unregister);

static void ti_dm642_remove(struct pci_dev *pdev)
{
	struct ti_dm642_link *ln = pci_get_drvdata(pdev);

	if (!ln)
		return;

	ti_dm642_link_instances_count--;
	ti_dm642_link_instances[ln->index] = NULL;

	blocking_notifier_call_chain(&ti_dm642_link_notifier,
				     TI_DM642_LINK_REMOVE, ln);

	device_destroy(ti_dm642_link_class, ln->devt);
	cdev_del(&ln->cdev);

	pci_set_drvdata(pdev, NULL);
}

static int ti_dm642_probe(struct pci_dev *pdev,
			  const struct pci_device_id *pci_id)
{
	struct ti_dm642_link *ln;
	struct device *dev = &pdev->dev;
	int err;

	ln = devm_kzalloc(dev, sizeof(*ln), GFP_KERNEL);
	if (!ln)
		return -ENOMEM;

	ln->pdev = pdev;
	ln->dev = dev;
	spin_lock_init(&ln->lock);
	init_waitqueue_head(&ln->wait);
	mutex_init(&ln->xfer_lock);

	/*
	 * Only the decoding of the memory: the I/O ports of BAR2 cannot be
	 * reached on the HDX (see ti_dm642_write_hdcr()), and the device tree
	 * of the board may not even give the bus an I/O window.
	 */
	err = pci_enable_device_mem(pdev);
	if (err) {
		dev_err(dev, "can't enable the device\n");
		return err;
	}
	err = devm_add_action_or_reset(dev, ti_dm642_disable_device, pdev);
	if (err)
		return err;

	/*
	 * The bus mastering: the processor has to be the master of the bus
	 * to move the frames to the memory of another device without the
	 * CPU in the middle [DSP/BIOS Link, PCI Link Driver Design, §5].
	 */
	pci_set_master(pdev);

	err = dma_set_mask(dev, DMA_BIT_MASK(32));
	if (err) {
		dev_err(dev, "can't set the DMA mask to 32 bits\n");
		return err;
	}

	/*
	 * The two windows of memory: the memory of the processor (BAR0)
	 * and the window of the registers (BAR1).  The third one is the
	 * space of the I/O ports, which is not mappable with this API.
	 */
	/*
	 * La memoria del processor (BAR0).  pcim_iomap_region() devuelve el
	 * puntero: la tabla legacy (pcim_iomap_table()) sólo la llena
	 * pcim_iomap_regions(), que está deprecado.
	 */
	ln->dspmem = pcim_iomap_region(pdev, 0, KBUILD_MODNAME);
	if (IS_ERR(ln->dspmem)) {
		dev_err(dev, "can't map the memory of the processor\n");
		return PTR_ERR(ln->dspmem);
	}

	/*
	 * The window of the registers: the driver maps the four pages that
	 * it uses (the EMIFA, the configuration of the cache, the module of
	 * the PCI y el HSR/HDCR/DSPP).  The user space maps the whole
	 * window with mmap(), que es lo que necesita el firmware de
	 * fábrica.
	 */
	ln->regs_emif = devm_ioremap(dev, pci_resource_start(pdev, 1),
				     PAGE_SIZE);
	ln->regs_ccfg = devm_ioremap(dev, pci_resource_start(pdev, 1) +
				     0x00040000, PAGE_SIZE);
	ln->regs_pci = devm_ioremap(dev, pci_resource_start(pdev, 1) +
				    0x00400000, PAGE_SIZE);
	ln->regs_io = devm_ioremap(dev, pci_resource_start(pdev, 1) +
				   0x0041f000, PAGE_SIZE);
	if (!ln->regs_emif || !ln->regs_ccfg || !ln->regs_pci || !ln->regs_io) {
		dev_err(dev, "can't map the window of the registers\n");
		return -ENOMEM;
	}

	/*
	 * The RAM that the processor sees at "phys + 0x40000000": the
	 * register of the handshake and the buffer that the processor reads
	 * [re/out/ipc.c:47-51, 171-175].
	 */
	{
		char rn[16];

		snprintf(rn, sizeof(rn), "dm642-%d", ti_dm642_link_instances_count);
		hdx_dsp_dma_attach(dev, rn);
	}
	ln->mailbox = dma_alloc_coherent(dev, TI_DM642_LINK_MEM_WINDOW,
					 &ln->mailbox_dma, GFP_KERNEL);
	if (!ln->mailbox)
		return -ENOMEM;

	err = devm_add_action_or_reset(dev, ti_dm642_free_mailbox, ln);
	if (err)
		return err;

	memset(ln->mailbox, 0, TI_DM642_LINK_MEM_WINDOW);
	ln->handshake = (u32 *)ln->mailbox;

	/*
	 * The configuration of the processor, the same one that the avc of
	 * the factory programs: a warm reset first, so a processor that is
	 * left running by an earlier load stops asking for the host before
	 * the handler is there.
	 */
	ti_dm642_cfg(ln);
	ln->configured = true;

	/*
	 * The interrupt of the processor, if the device tree of the board
	 * routes it (the core of the PCI has assigned pdev->irq with the
	 * interrupt-map); if it does not, the work looks at the HSR.  Either
	 * of them is there BEFORE the processor is released from reset: the
	 * release is what makes it ask for the host, and the line is a
	 * level.
	 */
	INIT_DELAYED_WORK(&ln->poll_work, ti_dm642_poll_hsr);
	if (pdev->irq > 0) {
		err = devm_request_irq(dev, pdev->irq, ti_dm642_irq,
				       IRQF_SHARED, KBUILD_MODNAME, ln);
		if (err) {
			dev_err(dev, "can't request the IRQ %d\n", pdev->irq);
			return err;
		}
		ln->has_irq = true;
	} else {
		err = devm_add_action(dev, ti_dm642_stop_poll, ln);
		if (err)
			return err;
		ln->poll_event = jiffies;
		schedule_delayed_work(&ln->poll_work, ti_dm642_poll_fast());
	}

	/*
	 * The processor stays in reset: there is no program in its memory
	 * yet, and releasing it now would start it on garbage (and it may
	 * ask for the host with its INTA).  The
	 * factory releases it (HDCR = DSPINT) only after the vload has loaded
	 * the program; here that is TI_DM642_LINK_IOC_RUN, or the ioctl of
	 * the release of the layer of compatibility.
	 *
	 * The host can only load it if it boots from the PCI: the reference
	 * driver of TI refuses to reset it otherwise [dm642.c:25].
	 */
	if (!(ti_dm642_read_hdcr(ln) & TI_DM642_HDCR_PCIBOOT))
		dev_warn(dev, "the processor does not boot from the PCI (HDCR.PCIBOOT = 0): the host cannot load it\n");

	/* the number of the instance: the order of the bus */
	ln->index = ti_dm642_link_instances_count;
	if (ln->index >= TI_DM642_LINK_MAX_INSTANCES) {
		dev_err(dev, "there are too many processors\n");
		return -ENODEV;
	}
	ti_dm642_link_instances[ln->index] = ln;

	ln->devt = MKDEV(MAJOR(ti_dm642_link_devt), ln->index);
	cdev_init(&ln->cdev, &ti_dm642_fops);
	ln->cdev.owner = THIS_MODULE;
	err = cdev_add(&ln->cdev, ln->devt, 1);
	if (err) {
		dev_err(dev, "can't add the character device\n");
		ti_dm642_link_instances[ln->index] = NULL;
		return err;
	}

	/*
	 * The name of the node is the one that the ABI asks for:
	 * /dev/dm6420, ... (the name of the device is the one that the
	 * devtmpfs sees).
	 */
	ln->node = device_create_with_groups(ti_dm642_link_class, dev, ln->devt,
					     ln, ti_dm642_groups, "dm642%d",
					     ln->index);
	if (IS_ERR(ln->node)) {
		err = PTR_ERR(ln->node);
		dev_err(dev, "can't create the node of the device\n");
		cdev_del(&ln->cdev);
		ti_dm642_link_instances[ln->index] = NULL;
		return err;
	}

	pci_set_drvdata(pdev, ln);

	/*
	 * The names that the factory firmware expects are published by the
	 * layer of compatibility, which listens to this notifier.
	 */
	blocking_notifier_call_chain(&ti_dm642_link_notifier,
				     TI_DM642_LINK_ADD, ln);

	ti_dm642_link_instances_count++;

	if (ln->has_irq)
		dev_info(dev,
			 "the PCI link of the processor %d is ready (BAR0 0x%llx, BAR1 0x%llx, IRQ %d)\n",
			 ln->index,
			 (unsigned long long)pci_resource_start(pdev, 0),
			 (unsigned long long)pci_resource_start(pdev, 1),
			 pdev->irq);
	else
		dev_info(dev,
			 "the PCI link of the processor %d is ready (BAR0 0x%llx, BAR1 0x%llx, no IRQ: HSR polled every %u ms)\n",
			 ln->index,
			 (unsigned long long)pci_resource_start(pdev, 0),
			 (unsigned long long)pci_resource_start(pdev, 1),
			 max(poll_ms, 1U));

	return 0;
}

/* ---------------------------------------------------------------------- */
/* El módulo                                                              */
/* ---------------------------------------------------------------------- */

static const struct pci_device_id ti_dm642_link_ids[] = {
	{ PCI_DEVICE(TI_DM642_LINK_VENDOR, TI_DM642_LINK_DEVICE) },
	{ }
};
MODULE_DEVICE_TABLE(pci, ti_dm642_link_ids);

static struct pci_driver ti_dm642_link_driver = {
	.name		= KBUILD_MODNAME,
	.id_table	= ti_dm642_link_ids,
	.probe		= ti_dm642_probe,
	.remove		= ti_dm642_remove,
};

static int __init ti_dm642_link_init(void)
{
	int err;

	/*
	 * alloc_chrdev_region() deja el dev_t entero (major y minor), no
	 * sólo el major: hay que Guardar el dev_t y sacar el major de él.
	 */
	err = alloc_chrdev_region(&ti_dm642_link_devt, 0,
				  TI_DM642_LINK_MAX_INSTANCES, KBUILD_MODNAME);
	if (err) {
		pr_err("ti_dm642_link: can't reserve the major number\n");
		return err;
	}

	ti_dm642_link_class = class_create(KBUILD_MODNAME);
	if (IS_ERR(ti_dm642_link_class)) {
		pr_err("ti_dm642_link: can't create the class\n");
		unregister_chrdev_region(ti_dm642_link_devt,
					 TI_DM642_LINK_MAX_INSTANCES);
		return PTR_ERR(ti_dm642_link_class);
	}

	err = pci_register_driver(&ti_dm642_link_driver);
	if (err)
		pr_err("ti_dm642_link: can't register the driver: %d\n", err);

	return err;
}

static void __exit ti_dm642_link_exit(void)
{
	pci_unregister_driver(&ti_dm642_link_driver);
	class_destroy(ti_dm642_link_class);
	unregister_chrdev_region(ti_dm642_link_devt,
				 TI_DM642_LINK_MAX_INSTANCES);
}

module_init(ti_dm642_link_init);
module_exit(ti_dm642_link_exit);

MODULE_DESCRIPTION("Host side of the PCI link of the TMS320DM642 of the Polycom HDX");
MODULE_LICENSE("GPL");
