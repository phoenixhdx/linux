<p align="center">
  <img src=".github/phoenixhdx-banner.svg" alt="PhoenixHDX" width="820">
</p>

<p align="center">
  <img alt="Linux 6.12.112" src="https://img.shields.io/badge/Linux-6.12.112_stable-ffb627">
  <img alt="powerpc e300" src="https://img.shields.io/badge/ARCH-powerpc_(MPC8343E_e300)-57606a">
  <img alt="HDX 7000" src="https://img.shields.io/badge/HDX_7000-suportado-2ea44f">
  <img alt="GPL-2.0" src="https://img.shields.io/badge/licen%C3%A7a-GPL--2.0-2ea44f">
</p>

<p align="center"><a href="README.md">English</a> · <a href="README.es.md">Español</a> · <b>Português (Brasil)</b></p>

# O kernel Linux do PhoenixHDX

Este é o kernel do [PhoenixHDX](https://github.com/phoenixhdx), o firmware que dá uma segunda vida
aos sistemas de videoconferência Polycom HDX. O branch **`phoenixhdx-6.12`** é a árvore
[Linux 6.12 estável](https://git.kernel.org/pub/scm/linux/kernel/git/stable/linux.git) em
**v6.12.112** mais os nossos drivers para o hardware de um HDX 7000: um host Freescale MPC8343E
(PowerPC e300), uma FPGA de controle, três TI DaVinci DM6467, quatro TI DM642, um DSP de áudio
TriMedia TM1700 e a câmera EagleEye III.

Todo o resto é Linux do upstream, sem mudanças. O README do upstream continua aqui:
[`README`](README); a documentação do kernel está em [`Documentation/`](Documentation/).

## O que este branch adiciona

| Área | Driver (Kconfig) | O que faz |
|---|---|---|
| Plataforma | `arch/powerpc/platforms/83xx` (`MPC834x_ITX_CSB_TUNE`, `PPC_83xx_SWDT_KEEPALIVE`) | ajuste da placa do HDX (pipelining do árbitro CSB) e um keep-alive antecipado opcional do watchdog |
| Plataforma | `hdx-params` (`HDX_PARAMS`) | parâmetros antecipados da plataforma pela linha de comando, legíveis no sysfs |
| FPGA de controle | `irq-hdx-fpga` (`HDX_FPGA_IRQ`) | o controlador de interrupções da FPGA |
| FPGA de controle | `hdx-fpga-uart` (`SERIAL_HDX_FPGA_UART`) | as portas RS-232 da FPGA (controle da câmera, digitalizadores de vídeo) |
| DSPs | `dm6467_rproc` (`DM6467_REMOTEPROC`) | os três DaVinci HD por PCI com remoteproc: boot, IPC, console, reset seguro |
| DSPs | `dm642_rproc` (`DM642_REMOTEPROC`), `ti_dm642_link` (`VIDEO_TI_DM642_LINK`) | os quatro DSPs de vídeo DM642 e o seu link PCI |
| DSPs | `tm1700_rproc` (`TM1700_REMOTEPROC`) | o DSP de áudio TriMedia TM1700 |
| Vídeo | `hdx-dm6467-enc` (`VIDEO_HDX_DM6467_ENC`) | os codificadores H.264 dos DaVinci como um dispositivo V4L2 padrão |
| Vídeo | `hdx-dm642-cam` (`VIDEO_HDX_DM642_CAM`) | a captura da câmera pelos DM642 (MJPEG e bruto) como dispositivos V4L2 |
| Vídeo | `hdx-knute` (`VIDEO_HDX_KNUTE`), `hdx-vcap` (`VIDEO_HDX_VCAP`) | o crossbar de vídeo de entrada e o nó de captura da câmera |
| Vídeo | `ti_davinci_hd` (`VIDEO_TI_DAVINCI_HD`) | o acelerador de vídeo DaVinci-HD (escala, conversão de cor) |
| Vídeo | `adv7401` (`VIDEO_ADV7401`), `ths7303` | decodificador de vídeo e amplificador de vídeo |
| Câmera | `hdx-jccp` (`VIDEO_HDX_JCCP`) | controle PTZ da EagleEye (JCCP+): pan, tilt, zoom, presets, ajustes da câmera |
| Telas | `ofdrm` (`DRM_OFDRM`, ampliado) | as duas saídas DVI-I: scanout do OSD por DMA, detecção de monitor por EDID, `/dev/hdxvideo` |
| Mídia | `hdx-dm642-srtp` (`VIDEO_HDX_DM642_SRTP`) | SRTP e Opus descarregados em um DM642 (`/dev/hdx-srtp`) |
| Áudio | `snd-hdx-trimedia` (`SND_HDX_TRIMEDIA`) | driver ALSA do TriMedia: microfones da sala, entradas de linha e VCR, players, controles do mixer |
| Entrada | `hdx-ir` (`IR_HDX`) | o controle remoto infravermelho (rc-core) |
| Rede | `hdxpci` (`HDXPCI`) | Ethernet por PCI para os DM6467; padrões de coalescing de interrupções do `gianfar` |
| Hora | `ptp_hdx_st` (`PTP_1588_CLOCK_HDX_ST`) | a hora do sistema do HDX (o RTC do MPC83xx, disciplinado contra o timebase) como relógio PTP |

As interfaces para o espaço de usuário estão em `include/uapi/linux/` (`hdx-jccp.h`,
`hdx_media.h`, `hdx_scanout.h`, `hdx_srtp.h`, `hdx_tm.h`, `ti_davinci_hd.h`, `ti_dm642_link.h`, …).
A lista completa de mudanças é `git log v6.12.112..phoenixhdx-6.12`.

Os device trees de cada modelo de HDX e a `.config` exata de cada imagem do PhoenixHDX ficam na
árvore de build do PhoenixHDX, que também pode aplicar alguns patches sobre este branch.

## Como compilar

É preciso um toolchain cruzado para PowerPC de 32 bits. O PhoenixHDX usa o toolchain glibc
`powerpc-e300c3` da Bootlin (`stable-2025.08-1`, prefixo `powerpc-buildroot-linux-gnu-`); para um
teste, o `powerpc-linux-gnu-` de uma distribuição também serve.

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

Empacotar o kernel para o equipamento (imagem do U-Boot, device tree, initrd) é tarefa do build do
PhoenixHDX. Para testar sem hardware existe o [`phoenixhdx/qemu`](https://github.com/phoenixhdx/qemu),
que emula a placa do HDX 7000.

## Repositórios relacionados

| Repositório | O que é |
|---|---|
| [`phoenixhdx/qemu`](https://github.com/phoenixhdx/qemu) | QEMU com a placa do HDX 7000 emulada, para rodar este kernel sem hardware |
| [`phoenixhdx/develop`](https://github.com/phoenixhdx/develop) | PhoenixHDX: o sistema, o firmware dos DSPs e o build da imagem (privado) |
| [`phoenixhdx/firmware`](https://github.com/phoenixhdx/firmware) | As versões do PhoenixHDX (privado) |

## Licença e créditos

O Linux é distribuído sob a **GNU General Public License versão 2** (com a nota das chamadas de
sistema); veja [`COPYING`](COPYING) e [`LICENSES/`](LICENSES/). O que adicionamos também é GPL-2.0,
como diz a linha SPDX de cada arquivo. Todo o crédito do Linux é dos seus desenvolvedores do
upstream; este repositório é um fork da árvore estável espelhada em
[`gregkh/linux`](https://github.com/gregkh/linux).

## Aviso

O PhoenixHDX é um projeto independente, **sem relação com a Polycom, Inc. nem com a HP Inc.**, que
não o endossam nem o patrocinam. "Polycom", "HDX" e "EagleEye" são marcas de seus respectivos donos
e são usadas apenas para identificar o hardware que estes drivers suportam.
