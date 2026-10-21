# SPDX-License-Identifier: GPL-2.0-only
#
# The TI DaVinci-HD video accelerator of the Polycom HDX (PCI ID 104c:b002).
#
# The module is ti_davinci_hd.ko and it has two halves:
#
#   ti_davinci_hd_main.o  the PCI half: the character device
#                         (/dev/davinci_hdN), the state of the engine and
#                         the buffer of scanout
#   vpe.o vpdma.o sc.o csc.o
#                         the VPE half: the node of V4L2 with the
#                         memory-to-memory codec, the engine of DMA, the
#                         scaler and the colour space converter (a port of
#                         drivers/media/platform/ti/vpe)
#
# The name of the object of the module is the one of the composite, so the
# file with the driver itself cannot be called ti_davinci_hd.c (kbuild does
# not allow a composite object to be one of its own members).
#

ti_davinci_hd-y := ti_davinci_hd_main.o vpe.o vpdma.o sc.o csc.o

obj-$(CONFIG_VIDEO_TI_DAVINCI_HD) += ti_davinci_hd.o
