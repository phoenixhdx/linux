/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Memoria fija para lo que los DSP del HDX escriben en la RAM del host
 * (anillos del IPC, printf, pools): una región de reserved-memory por DSP,
 * listada en el nodo "polycom,hdx-dsp-dma" del device tree.
 *
 * Por qué: los DSP del PCI (DM6467, DM642, TriMedia) no tienen reset desde
 * el host y sobreviven a un ciclo de energía "blando".  Si sus anillos están
 * en memoria cualquiera (o en la CMA, que cae en 0x04000000, donde U-Boot
 * baja el uImage por TFTP) un DSP vivo pisa la imagen o el kernel siguiente.
 * Con regiones fijas, no-map, lejos de las direcciones de carga de U-Boot,
 * un DSP que sobrevive escribe en memoria que el kernel siguiente también
 * reserva y no le da a nadie.
 *
 * Sin el nodo (DT viejo o QEMU sin él) todo sigue como antes: la memoria
 * general del DMA.
 */
#ifndef _LINUX_REMOTEPROC_HDX_DSP_DMA_H
#define _LINUX_REMOTEPROC_HDX_DSP_DMA_H

#include <linux/device.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>

static inline void hdx_dsp_dma_release(void *dev)
{
	of_reserved_mem_device_release(dev);
}

static inline int hdx_dsp_dma_attach(struct device *dev, const char *name)
{
	struct device_node *np;
	int idx, ret;

#ifdef CONFIG_DMA_DECLARE_COHERENT
	if (dev->dma_mem)	/* ya la tomó otro driver del mismo DSP */
		return 0;
#endif
	np = of_find_compatible_node(NULL, NULL, "polycom,hdx-dsp-dma");
	if (!np)
		return -ENODEV;
	idx = of_property_match_string(np, "memory-region-names", name);
	ret = idx < 0 ? idx : of_reserved_mem_device_init_by_idx(dev, np, idx);
	of_node_put(np);
	if (ret) {
		dev_warn(dev, "%s: sin región DMA fija (%d): memoria general\n", name, ret);
		return ret;
	}
	dev_info(dev, "%s: región DMA fija\n", name);
	return devm_add_action_or_reset(dev, hdx_dsp_dma_release, dev);
}

#endif
