/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * HDX: el ABI **específico del scanout** (el buffer que el 9450 de la FPGA
 * de control escanea).  La parte común de los dispositivos de medios está
 * en include/uapi/linux/hdx_media.h, que es la que hay que usar para
 * mover bytes: HDX_MEDIA_IOC_XFER.
 *
 * Lo que aquí hay es lo que la interfaz común no puede decir:
 *
 *   - cómo exportar el buffer de scanout como dma-buf (el objeto GEM del
 *     DRM, con su dirección física), para que el motor que lo escribe (el
 *     de un DM642 o el eLo DMA del SoC) pueda apuntar a él;
 *   - quién es el dueño de la ventana de la FPGA: si el motor peer-to-peer
 *     (el DMA de un DM642) escribe directamente en el BAR2, el DRM no tiene
 *     que copiar nada (y por eso su contador de bytes de CPU tiene que
 *     seguir en cero).
 *
 * El fd que se devuelve es un dma-buf de los de verdad: el mismo que
 * devolvería DRM_IOCTL_PRIME_HANDLE_TO_FD.  La API estándar de PRIME sigue
 * siendo la de exportar e importar:
 *
 *   - exportar:  DRM_IOCTL_PRIME_HANDLE_TO_FD  (drm_gem_prime_handle_to_fd)
 *   - importar:  DRM_IOCTL_PRIME_FD_TO_HANDLE  (drm_gem_prime_fd_to_handle)
 *
 * Los ioctls de este fichero son ioctls de DRM (tipo 'd', números >=
 * DRM_COMMAND_BASE), así que van por el dispatcher estándar (drm_ioctl()).
 */

#ifndef _UAPI_LINUX_HDX_SCANOUT_H_
#define _UAPI_LINUX_HDX_SCANOUT_H_

#include <linux/types.h>

#include <drm/drm.h>
#include <linux/hdx_media.h>

/*
 * Las dos fuentes de video del ofdrm (drivers/gpu/drm/tiny/ofdrm.c):
 *
 *   MAIN: la fuente 0, la ventana OSD0 = BAR2 de la FPGA (0x70000000)
 *   SEC:  la fuente 1, la ventana OSD1 = BAR3 de la FPGA (0x71000000)
 */
#define HDX_SCANOUT_SOURCE_MAIN	0
#define HDX_SCANOUT_SOURCE_SEC	1
#define HDX_SCANOUT_SOURCE_NUM	2

/* flags de entrada de hdx_scanout_export.flags */
#define HDX_SCANOUT_EXPORT_CLOEXEC	0x00000001	/* O_CLOEXEC para el fd */

/* flags de salida de hdx_scanout_export.flags */
#define HDX_SCANOUT_F_CMA		0x00000001	/* el buffer sale del área CMA */
#define HDX_SCANOUT_F_CONTIGUOUS	0x00000002	/* contiguo en la DDR */
#define HDX_SCANOUT_F_PEER		0x00000004	/* lo escribe otro motor */

/**
 * struct hdx_scanout_export - exporta el buffer de scanout
 * @handle:	entrada: el handle GEM a exportar; 0 = el que el scanout
 *		está leyendo ahora mismo
 * @source:	entrada: HDX_SCANOUT_SOURCE_*
 * @flags:	entrada: HDX_SCANOUT_EXPORT_*; salida: HDX_SCANOUT_F_*
 * @pad:	relleno
 * @buf:	salida: la descripción del buffer (un struct hdx_endpoint de
 *		tipo HDX_EP_HOST_RAM, con su dirección y su dma_addr)
 * @fd:	salida: el dma-buf del buffer (lo cierra quien lo recibe)
 * @fpga_addr:	salida: la dirección de la ventana en la FPGA (BAR2 o BAR3)
 * @fpga_size:	salida: el tamaño de la ventana en la FPGA
 * @width:	salida: el ancho del framebuffer, en píxeles
 * @height:	salida: el alto del framebuffer, en píxeles
 * @pitch:	salida: el pitch del framebuffer, en bytes
 * @format:	salida: el fourcc de DRM del framebuffer
 * @pad2:	relleno
 *
 * El buffer queda "pinned" mientras el fd esté abierto: el dma-buf mantiene
 * su referencia al objeto GEM, así que el motor que lo escribe puede
 * trabajar con él sin que el DRM lo libere por debajo.
 */
struct hdx_scanout_export {
	__u32 handle;
	__u32 source;
	__u32 flags;
	__u32 pad;
	struct hdx_endpoint buf;
	__u32 fd;
	__u32 pad1;
	__u64 fpga_addr;
	__u64 fpga_size;
	__u32 width;
	__u32 height;
	__u32 pitch;
	__u32 format;
	__u32 pad2;
};

/**
 * struct hdx_scanout_owner - el dueño de la ventana de la FPGA
 * @source:	entrada: HDX_SCANOUT_SOURCE_*
 * @engine:	entrada: HDX_ENGINE_*: el motor que escribe en la ventana
 *		(HDX_ENGINE_NONE = el DRM, con su eLo DMA o con la CPU)
 * @pad:	relleno
 * @fpga_addr:	entrada/salida: la ventana de la FPGA
 * @length:	entrada/salida: el tamaño de esa ventana
 * @bytes:	salida: los bytes que el dueño ha entregado hasta ahora
 *
 * Cuando el motor peer-to-peer (el DMA de un DM642) escribe directamente en
 * el BAR2, el DRM tiene que saberlo para no copiar nada encima: por eso el
 * contador de bytes de CPU tiene que seguir en cero.
 */
struct hdx_scanout_owner {
	__u32 source;
	__u32 engine;
	__u32 pad[2];
	__u64 fpga_addr;
	__u64 length;
	__u64 bytes;
};

#define DRM_IOCTL_HDX_SCANOUT_EXPORT	\
	DRM_IOWR(DRM_COMMAND_BASE + 0, struct hdx_scanout_export)
#define DRM_IOCTL_HDX_SCANOUT_OWNER	\
	DRM_IOWR(DRM_COMMAND_BASE + 1, struct hdx_scanout_owner)

#endif /* _UAPI_LINUX_HDX_SCANOUT_H_ */
