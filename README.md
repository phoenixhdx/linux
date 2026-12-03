<p align="center">
  <img src=".github/phoenixhdx-banner.svg" alt="PhoenixHDX" width="820">
</p>

<p align="center">
  <img alt="Linux 6.12.112" src="https://img.shields.io/badge/Linux-6.12.112_stable-ffb627">
  <img alt="powerpc e300" src="https://img.shields.io/badge/ARCH-powerpc_(MPC8343E_e300)-57606a">
  <img alt="HDX 7000" src="https://img.shields.io/badge/HDX_7000-supported-2ea44f">
  <img alt="GPL-2.0" src="https://img.shields.io/badge/license-GPL--2.0-2ea44f">
</p>

<p align="center"><b>English</b> · <a href="README.es.md">Español</a> · <a href="README.pt-BR.md">Português (Brasil)</a></p>

# PhoenixHDX Linux kernel

This is the kernel of [PhoenixHDX](https://github.com/phoenixhdx), the firmware that gives Polycom
HDX video-conferencing systems a second life. The branch **`phoenixhdx-6.12`** is the
[Linux 6.12 stable](https://git.kernel.org/pub/scm/linux/kernel/git/stable/linux.git) tree at
**v6.12.112** plus our drivers for the hardware inside an HDX 7000: a Freescale MPC8343E (PowerPC
e300) host, a control FPGA, three TI DaVinci DM6467, four TI DM642, a TriMedia TM1700 audio DSP and
the EagleEye III camera.

Everything else is upstream Linux, unchanged. The upstream README is still here:
[`README`](README) — and the kernel documentation is in [`Documentation/`](Documentation/).

## What this branch adds

| Area | Driver (Kconfig) | What it does |
|---|---|---|
| Platform | `arch/powerpc/platforms/83xx` (`MPC834x_ITX_CSB_TUNE`, `PPC_83xx_SWDT_KEEPALIVE`) | HDX board tuning (CSB arbiter pipelining) and an optional early watchdog keep-alive |
| Platform | `hdx-params` (`HDX_PARAMS`) | early platform parameters from the command line, read back in sysfs |
| Control FPGA | `irq-hdx-fpga` (`HDX_FPGA_IRQ`) | the FPGA's interrupt controller |
| Control FPGA | `hdx-fpga-uart` (`SERIAL_HDX_FPGA_UART`) | the FPGA's RS-232 ports (camera control, video digitizers) |
| DSPs | `dm6467_rproc` (`DM6467_REMOTEPROC`) | the three DaVinci HD over PCI with remoteproc: boot, IPC, console, safe reset |
| DSPs | `dm642_rproc` (`DM642_REMOTEPROC`), `ti_dm642_link` (`VIDEO_TI_DM642_LINK`) | the four DM642 video DSPs and their PCI link |
| DSPs | `tm1700_rproc` (`TM1700_REMOTEPROC`) | the TriMedia TM1700 audio DSP |
| Video | `hdx-dm6467-enc` (`VIDEO_HDX_DM6467_ENC`) | the DaVinci H.264 encoders as a standard V4L2 device |
| Video | `hdx-dm642-cam` (`VIDEO_HDX_DM642_CAM`) | camera capture through the DM642s (MJPEG and raw) as V4L2 devices |
| Video | `hdx-knute` (`VIDEO_HDX_KNUTE`), `hdx-vcap` (`VIDEO_HDX_VCAP`) | the input video crossbar and the camera capture node |
| Video | `ti_davinci_hd` (`VIDEO_TI_DAVINCI_HD`) | the DaVinci-HD video accelerator (scaler, color conversion) |
| Video | `adv7401` (`VIDEO_ADV7401`), `ths7303` | video decoder and video amplifier |
| Camera | `hdx-jccp` (`VIDEO_HDX_JCCP`) | EagleEye PTZ control (JCCP+): pan, tilt, zoom, presets, camera settings |
| Display | `ofdrm` (`DRM_OFDRM`, extended) | both DVI-I outputs: OSD scanout by DMA, EDID-based monitor detection, `/dev/hdxvideo` |
| Media | `hdx-dm642-srtp` (`VIDEO_HDX_DM642_SRTP`) | SRTP and Opus offloaded to a DM642 (`/dev/hdx-srtp`) |
| Audio | `snd-hdx-trimedia` (`SND_HDX_TRIMEDIA`) | ALSA driver for the TriMedia: room microphones, line and VCR inputs, players, mixer controls |
| Input | `hdx-ir` (`IR_HDX`) | the infrared remote control (rc-core) |
| Network | `hdxpci` (`HDXPCI`) | Ethernet over PCI to the DM6467s; `gianfar` interrupt-coalescing defaults |
| Time | `ptp_hdx_st` (`PTP_1588_CLOCK_HDX_ST`) | the HDX system time (the MPC83xx RTC, disciplined against the timebase) as a PTP clock |

The user-space interfaces are in `include/uapi/linux/` (`hdx-jccp.h`, `hdx_media.h`,
`hdx_scanout.h`, `hdx_srtp.h`, `hdx_tm.h`, `ti_davinci_hd.h`, `ti_dm642_link.h`, …). The full list
of changes is `git log v6.12.112..phoenixhdx-6.12`.

The device trees of each HDX model and the exact `.config` of each PhoenixHDX image are kept in the
PhoenixHDX build tree, which may also apply a few patches on top of this branch.

## Building

You need a 32-bit PowerPC cross toolchain. PhoenixHDX uses Bootlin's `powerpc-e300c3` glibc
toolchain (`stable-2025.08-1`, prefix `powerpc-buildroot-linux-gnu-`); a distribution's
`powerpc-linux-gnu-` also works for a test build.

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

Packaging the kernel for the unit (U-Boot image, device tree, initrd) is done by the PhoenixHDX
build. To try it without hardware, use [`phoenixhdx/qemu`](https://github.com/phoenixhdx/qemu),
which emulates the HDX 7000 board.

## Related repositories

| Repository | What |
|---|---|
| [`phoenixhdx/qemu`](https://github.com/phoenixhdx/qemu) | QEMU with the emulated HDX 7000 board, to run this kernel without hardware |
| [`phoenixhdx/develop`](https://github.com/phoenixhdx/develop) | PhoenixHDX: system software, DSP firmware and image build (private) |
| [`phoenixhdx/firmware`](https://github.com/phoenixhdx/firmware) | PhoenixHDX releases (private) |

## License and credits

Linux is licensed under the **GNU General Public License version 2** (with the syscall note); see
[`COPYING`](COPYING) and [`LICENSES/`](LICENSES/). Our additions are GPL-2.0 as well, as stated by
the SPDX line of each file. All credit for Linux goes to its upstream developers; this repository is
a fork of the stable tree mirrored at [`gregkh/linux`](https://github.com/gregkh/linux).

## Disclaimer

PhoenixHDX is an independent project, **not affiliated with, endorsed by or sponsored by Polycom,
Inc. or HP Inc.** "Polycom", "HDX" and "EagleEye" are trademarks of their respective owners and are
used here only to identify the hardware these drivers support.
