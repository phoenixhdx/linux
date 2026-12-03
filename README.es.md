<p align="center">
  <img src=".github/phoenixhdx-banner.svg" alt="PhoenixHDX" width="820">
</p>

<p align="center">
  <img alt="Linux 6.12.112" src="https://img.shields.io/badge/Linux-6.12.112_stable-ffb627">
  <img alt="powerpc e300" src="https://img.shields.io/badge/ARCH-powerpc_(MPC8343E_e300)-57606a">
  <img alt="HDX 7000" src="https://img.shields.io/badge/HDX_7000-soportado-2ea44f">
  <img alt="GPL-2.0" src="https://img.shields.io/badge/licencia-GPL--2.0-2ea44f">
</p>

<p align="center"><a href="README.md">English</a> · <b>Español</b> · <a href="README.pt-BR.md">Português (Brasil)</a></p>

# El kernel Linux de PhoenixHDX

Este es el kernel de [PhoenixHDX](https://github.com/phoenixhdx), el firmware que les da una segunda
vida a los equipos de videoconferencia Polycom HDX. La rama **`phoenixhdx-6.12`** es el árbol
[Linux 6.12 estable](https://git.kernel.org/pub/scm/linux/kernel/git/stable/linux.git) en
**v6.12.112** más nuestros drivers para el hardware de un HDX 7000: un anfitrión Freescale MPC8343E
(PowerPC e300), una FPGA de control, tres TI DaVinci DM6467, cuatro TI DM642, un DSP de audio
TriMedia TM1700 y la cámara EagleEye III.

Todo lo demás es Linux de upstream, sin cambios. El README de upstream sigue acá:
[`README`](README); la documentación del kernel está en [`Documentation/`](Documentation/).

## Qué agrega esta rama

| Área | Driver (Kconfig) | Qué hace |
|---|---|---|
| Plataforma | `arch/powerpc/platforms/83xx` (`MPC834x_ITX_CSB_TUNE`, `PPC_83xx_SWDT_KEEPALIVE`) | ajuste de la placa del HDX (pipelining del árbitro CSB) y un keep-alive temprano opcional del watchdog |
| Plataforma | `hdx-params` (`HDX_PARAMS`) | parámetros tempranos de la plataforma desde la línea de comandos, legibles en sysfs |
| FPGA de control | `irq-hdx-fpga` (`HDX_FPGA_IRQ`) | el controlador de interrupciones de la FPGA |
| FPGA de control | `hdx-fpga-uart` (`SERIAL_HDX_FPGA_UART`) | los puertos RS-232 de la FPGA (control de la cámara, digitalizadores de video) |
| DSP | `dm6467_rproc` (`DM6467_REMOTEPROC`) | los tres DaVinci HD por PCI con remoteproc: arranque, IPC, consola, reset seguro |
| DSP | `dm642_rproc` (`DM642_REMOTEPROC`), `ti_dm642_link` (`VIDEO_TI_DM642_LINK`) | los cuatro DSP de video DM642 y su enlace PCI |
| DSP | `tm1700_rproc` (`TM1700_REMOTEPROC`) | el DSP de audio TriMedia TM1700 |
| Video | `hdx-dm6467-enc` (`VIDEO_HDX_DM6467_ENC`) | los codificadores H.264 de los DaVinci como un dispositivo V4L2 estándar |
| Video | `hdx-dm642-cam` (`VIDEO_HDX_DM642_CAM`) | la captura de cámara por los DM642 (MJPEG y crudo) como dispositivos V4L2 |
| Video | `hdx-knute` (`VIDEO_HDX_KNUTE`), `hdx-vcap` (`VIDEO_HDX_VCAP`) | el crossbar de video de entrada y el nodo de captura de la cámara |
| Video | `ti_davinci_hd` (`VIDEO_TI_DAVINCI_HD`) | el acelerador de video DaVinci-HD (escalado, conversión de color) |
| Video | `adv7401` (`VIDEO_ADV7401`), `ths7303` | decodificador de video y amplificador de video |
| Cámara | `hdx-jccp` (`VIDEO_HDX_JCCP`) | control PTZ de la EagleEye (JCCP+): paneo, inclinación, zoom, presets, ajustes de la cámara |
| Pantallas | `ofdrm` (`DRM_OFDRM`, ampliado) | las dos salidas DVI-I: scanout del OSD por DMA, detección de monitor por EDID, `/dev/hdxvideo` |
| Medios | `hdx-dm642-srtp` (`VIDEO_HDX_DM642_SRTP`) | SRTP y Opus descargados en un DM642 (`/dev/hdx-srtp`) |
| Audio | `snd-hdx-trimedia` (`SND_HDX_TRIMEDIA`) | driver ALSA del TriMedia: micrófonos de la sala, entradas de línea y VCR, reproductores, controles del mezclador |
| Entrada | `hdx-ir` (`IR_HDX`) | el control remoto infrarrojo (rc-core) |
| Red | `hdxpci` (`HDXPCI`) | Ethernet por PCI hacia los DM6467; valores por omisión del coalescing de interrupciones de `gianfar` |
| Hora | `ptp_hdx_st` (`PTP_1588_CLOCK_HDX_ST`) | la hora del sistema del HDX (el RTC del MPC83xx, disciplinado contra el timebase) como reloj PTP |

Las interfaces para el espacio de usuario están en `include/uapi/linux/` (`hdx-jccp.h`,
`hdx_media.h`, `hdx_scanout.h`, `hdx_srtp.h`, `hdx_tm.h`, `ti_davinci_hd.h`, `ti_dm642_link.h`, …).
La lista completa de cambios es `git log v6.12.112..phoenixhdx-6.12`.

Los device trees de cada modelo de HDX y la `.config` exacta de cada imagen de PhoenixHDX se guardan
en el árbol de construcción de PhoenixHDX, que además puede aplicar algunos parches encima de esta
rama.

## Cómo compilar

Hace falta un toolchain cruzado para PowerPC de 32 bits. PhoenixHDX usa el toolchain glibc
`powerpc-e300c3` de Bootlin (`stable-2025.08-1`, prefijo `powerpc-buildroot-linux-gnu-`); para una
prueba también sirve el `powerpc-linux-gnu-` de una distribución.

```sh
git clone --depth 1 --branch phoenixhdx-6.12 https://github.com/phoenixhdx/linux
cd linux
export ARCH=powerpc CROSS_COMPILE=powerpc-linux-gnu-
make O=build mpc83xx_defconfig
scripts/config --file build/.config \
  --enable MPC834x_ITX --enable DRM --enable DRM_OFDRM --enable REMOTEPROC \
  --enable MEDIA_SUPPORT --enable MEDIA_SUPPORT_FILTER --enable MEDIA_CAMERA_SUPPORT \
  --enable MEDIA_PLATFORM_SUPPORT --enable MEDIA_CONTROLLER --enable VIDEO_DEV \
  --enable MEDIA_PLATFORM_DRIVERS --enable V4L_PLATFORM_DRIVERS --enable V4L_MEM2MEM_DRIVERS \
  --enable RC_CORE --enable RC_DEVICES --enable SOUND --enable SND --enable SND_PCI \
  --enable PTP_1588_CLOCK \
  --module VIDEO_TI_DM642_LINK --module DM6467_REMOTEPROC --module DM642_REMOTEPROC \
  --module TM1700_REMOTEPROC --module HDX_FPGA_IRQ --module SERIAL_HDX_FPGA_UART \
  --module VIDEO_HDX_JCCP --module VIDEO_HDX_KNUTE --module VIDEO_HDX_DM642_CAM \
  --module VIDEO_HDX_DM642_SRTP --module VIDEO_HDX_DM6467_ENC --module VIDEO_HDX_VCAP \
  --module VIDEO_TI_DAVINCI_HD \
  --module SND_HDX_TRIMEDIA --module HDXPCI --module PTP_1588_CLOCK_HDX_ST --module IR_HDX
make O=build olddefconfig
make O=build -j"$(nproc)" vmlinux modules
```

Empaquetar el kernel para el equipo (imagen de U-Boot, device tree, initrd) lo hace el armado de
PhoenixHDX. Para probarlo sin hardware está [`phoenixhdx/qemu`](https://github.com/phoenixhdx/qemu),
que emula la placa del HDX 7000.

## Repositorios relacionados

| Repositorio | Qué es |
|---|---|
| [`phoenixhdx/qemu`](https://github.com/phoenixhdx/qemu) | QEMU con la placa del HDX 7000 emulada, para correr este kernel sin hardware |
| [`phoenixhdx/develop`](https://github.com/phoenixhdx/develop) | PhoenixHDX: el sistema, el firmware de los DSP y el armado de la imagen (privado) |
| [`phoenixhdx/firmware`](https://github.com/phoenixhdx/firmware) | Las versiones de PhoenixHDX (privado) |

## Licencia y créditos

Linux se distribuye bajo la **GNU General Public License versión 2** (con la nota de las llamadas
al sistema); ver [`COPYING`](COPYING) y [`LICENSES/`](LICENSES/). Lo que agregamos también es
GPL-2.0, como dice la línea SPDX de cada archivo. Todo el crédito de Linux es de sus desarrolladores
de upstream; este repositorio es un fork del árbol estable espejado en
[`gregkh/linux`](https://github.com/gregkh/linux).

## Aviso

PhoenixHDX es un proyecto independiente, **sin relación con Polycom, Inc. ni con HP Inc.**, que no
lo respaldan ni lo patrocinan. "Polycom", "HDX" y "EagleEye" son marcas de sus respectivos dueños y
se usan sólo para identificar el hardware que soportan estos drivers.
