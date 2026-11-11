// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * arch/powerpc/platforms/83xx/mpc834x_itx.c
 *
 * MPC834x ITX board specific routines
 *
 * Maintainer: Kumar Gala <galak@kernel.crashing.org>
 */

#include <linux/stddef.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/errno.h>
#include <linux/reboot.h>
#include <linux/pci.h>
#include <linux/kdev_t.h>
#include <linux/major.h>
#include <linux/console.h>
#include <linux/delay.h>
#include <linux/seq_file.h>
#include <linux/root_dev.h>
#include <linux/of_platform.h>

#include <linux/atomic.h>
#include <asm/time.h>
#include <asm/io.h>
#include <asm/machdep.h>
#include <asm/ipic.h>
#include <asm/irq.h>
#include <asm/udbg.h>
#include <sysdev/fsl_soc.h>
#include <sysdev/fsl_pci.h>

#include "mpc83xx.h"

static const struct of_device_id mpc834x_itx_ids[] __initconst = {
	{ .compatible = "fsl,pq2pro-localbus", },
	{},
};

static int __init mpc834x_itx_declare_of_platform_devices(void)
{
	mpc83xx_declare_of_platform_devices();
	return of_platform_bus_probe(NULL, mpc834x_itx_ids, NULL);
}
machine_device_initcall(mpc834x_itx, mpc834x_itx_declare_of_platform_devices);

/* ************************************************************************
 *
 * Setup the architecture
 *
 */
#ifdef CONFIG_MPC834x_ITX_CSB_TUNE
/*
 * El U-Boot 1.2.0 del Polycom HDX deja el árbitro del CSB sin pipeline
 * (ACR PIPE_DEP=0, RPTCNT=0) y el TSEC1 a csb/3 (SCCR = 0xffffffff).  Las
 * placas de referencia de Freescale con el mismo CSB de 266 MHz (MPC8349E-mITX,
 * MPC8349EMDS) ponen PIPE_DEP=3, RPTCNT=3 y TSEC1CM=1 (csb).  Acá PIPE_DEP=3 con
 * RPTCNT=0, como pide la errata TSEC6.1 (MPC8349ECE rev. 19); medido en el HDX,
 * RPTCNT 0 y 3 dan lo mismo (doc 44 §10).  Se aplica antes
 * de que arranquen los maestros DMA.  hdx_csb_tune=0 en la línea de comandos
 * lo desactiva.  Doc 44.
 *
 * El reloj del TSEC1 NO se toca: con TSEC1CM=1 (2026-11-11) el enlace subió a
 * 10 Mb/s en vez de 100 (el MDIO se reloja del TSEC1 y el divisor de MIIMCFG
 * quedó para csb/3) y el equipo se quedó sin red a los 2 minutos.
 */
static bool csb_tune __initdata = true;

static int __init csb_tune_param(char *s)
{
	return kstrtobool(s, &csb_tune);
}
early_param("hdx_csb_tune", csb_tune_param);

#define ACR_PIPE_DEP_RPTCNT	0x00070700	/* PIPE_DEP y RPTCNT */
#define ACR_PIPE3_RPT3		0x00030000	/* PIPE_DEP=3, RPTCNT=0: errata TSEC6.1 */

static void __init mpc834x_itx_csb_tune(void)
{
	void __iomem *immr;
	u32 acr, sccr;

	if (!csb_tune)
		return;
	immr = ioremap(get_immrbase(), 0x1000);
	if (!immr)
		return;
	acr = in_be32(immr + 0x800);
	out_be32(immr + 0x800, (acr & ~ACR_PIPE_DEP_RPTCNT) | ACR_PIPE3_RPT3);
	sccr = in_be32(immr + 0xa08);
	pr_info("hdx: ACR %08x -> %08x, SCCR %08x -> %08x\n", acr,
		in_be32(immr + 0x800), sccr, in_be32(immr + 0xa08));
	iounmap(immr);
}
#else
static inline void mpc834x_itx_csb_tune(void) { }
#endif

static void __init mpc834x_itx_setup_arch(void)
{
	mpc83xx_setup_arch();

	mpc834x_usb_cfg();
	mpc834x_itx_csb_tune();
}

define_machine(mpc834x_itx) {
	.name			= "MPC834x ITX",
	.compatible		= "MPC834xMITX",
	.setup_arch		= mpc834x_itx_setup_arch,
	.discover_phbs  	= mpc83xx_setup_pci,
	.init_IRQ		= mpc83xx_ipic_init_IRQ,
	.get_irq		= ipic_get_irq,
	.restart		= mpc83xx_restart,
	.time_init		= mpc83xx_time_init,
	.progress		= udbg_progress,
};
