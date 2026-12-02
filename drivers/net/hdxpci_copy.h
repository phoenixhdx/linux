/* SPDX-License-Identifier: GPL-2.0 */
/*
 * hdxpci_copy_toio(): a frame into a ring slot in the DaVinci's DDR (PCI memory, posted writes).
 *
 * powerpc's _memcpy_toio() only writes words when source and destination have the same
 * alignment; otherwise it copies the whole buffer one byte (one PCI write) at a time.  A frame
 * from the network stack starts at 2 mod 4 (so that its IP header is aligned) and the slot
 * payload at 0 mod 4, so every frame went out byte by byte: 4 times the bus transactions.
 * Here the destination is aligned first and then written in whole words, read from wherever the
 * source is (the e300 loads unaligned words in hardware).
 *
 * Exactly n bytes are read and exactly n bytes are written, in increasing address order.  The
 * words are stored as they are in memory (no byte swapping): the DaVinci sees the same bytes.
 * Like _memcpy_toio(), a full barrier before and after.
 *
 * This file is on its own so that it can be built outside the kernel and tested against a
 * byte-by-byte reference: define u8, u32, __iomem and the four macros below before including it.
 */
#ifndef HDXPCI_COPY_H
#define HDXPCI_COPY_H

#ifndef HDXPCI_WR32
#include <linux/io.h>
#include <linux/unaligned.h>
#define HDXPCI_WR32(v, p)	__raw_writel(v, p)
#define HDXPCI_WR8(v, p)	__raw_writeb(v, p)
#define HDXPCI_RD32(p)		get_unaligned((const u32 *)(p))
#define HDXPCI_SYNC()		mb()
#endif

static inline void hdxpci_copy_toio(void __iomem *dst, const void *src, unsigned int n)
{
	u8 __iomem *d = dst;
	const u8 *s = src;

	HDXPCI_SYNC();
	while (n && ((unsigned long)d & 3)) {
		HDXPCI_WR8(*s, d);
		s++;
		d++;
		n--;
	}
	while (n >= 4) {
		HDXPCI_WR32(HDXPCI_RD32(s), d);
		s += 4;
		d += 4;
		n -= 4;
	}
	while (n) {
		HDXPCI_WR8(*s, d);
		s++;
		d++;
		n--;
	}
	HDXPCI_SYNC();
}

#endif
