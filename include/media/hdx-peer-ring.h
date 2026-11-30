/* SPDX-License-Identifier: (GPL-2.0 OR MIT) */
/*
 * The ring of frames that a DM642 writes over PCI straight into the DDR of a
 * DM6467 that runs the ti stack (docs 60 and 63 of the HDX project).
 *
 * This is the only definition.  Three sides compile it: dm6467_rproc and
 * hdx-dm642-cam (big-endian PowerPC), hdx-ticam (the little-endian ARM of
 * the DM6467, a gcc of 2005) and, only for the sizes and the limits of the
 * bus, the firmware of the DM642; and the tests of the PC.  Every field is a
 * little-endian 32-bit word of the page at HPR_PAGE.
 *
 * It is the version 2 of the lease of dm6467_rproc (the version 1, of one
 * buffer, is the one of the write test, p2pcheck).  The magic, the version,
 * the state, the beat, the nonce and the busy flag are in the same place in
 * both, so that a program of any of them sees that the page is taken.
 *
 * Every word has ONE writer.  The lower half of the page is written by the
 * program of the DaVinci and the upper half by the host.  The DM642 writes
 * nothing here (only pixels, between the guards of a buffer) and user space
 * never gives nor sees an address.
 *
 * The life of a buffer, with one counter of each side (free running, only
 * compared for equality, so the wrap is nothing special):
 *
 *   FREE      the DaVinci's D_SEQ == the host's H_SEQ
 *   WRITING   the host wrote H_WR = H_SEQ + 1 and the DM642 may write
 *   READY     the host wrote the stamp and, last, H_SEQ = D_SEQ + 1
 *   IN USE    the DaVinci wrote D_USE = H_SEQ (the encoder has it)
 *   FREE      the DaVinci wrote D_SEQ = H_SEQ
 *
 * A frame that does not get to the end is never seen by the DaVinci: the
 * host takes H_WR back to H_SEQ.  The host only takes a buffer that is
 * FREE, and nobody waits: if there is none, the frame is dropped and counted.
 *
 * The memory of the buffers is given back only after "closing" was written
 * in STATE and then BUSY was read as 0.  The host writes BUSY, reads it
 * back and then reads STATE: one of the two always sees the other.
 */
#ifndef _HDX_PEER_RING_H
#define _HDX_PEER_RING_H

#define HPR_PAGE		0x878D0000u	/* the page, in the DDR of the DM6467 */
#define HPR_PAGE_SIZE		0x1000u
#define HPR_MAGIC		0x4C503248u	/* "H2PL", written last */
#define HPR_VERSION		2u
#define HPR_CMEM_LO		0x87900000u	/* loadmodules.sh: phys_start */
#define HPR_CMEM_HI		0x8BA00000u	/* loadmodules.sh: phys_end */
#define HPR_MAXBUF		8u
#define HPR_MINBUF		3u
#define HPR_NBUF		4u		/* what hdx-ticam takes */
#define HPR_GUARD		0x1000u		/* at each end of each buffer, never written */
#define HPR_GUARD_WORD		0x6D617567u	/* "guam": what the guards have */
#define HPR_BLEN_MAX		0x00800000u
#define HPR_FOURCC		0x3231564eu	/* 'NV12' */
#define HPR_BEAT_MS		1500u		/* without a beat this long, the lease is dead */

/* the BAR4 of the DM6467 #1 and #2.  The one of the #0 (0x8xxxxxxx) is the SDRAM of a DM642 itself. */
#define HPR_BUS_LO		0x90000000u
#define HPR_BUS_HI		0xB0000000u

/* ---- written by the DaVinci ---- */
#define HPR_O_MAGIC		0x000
#define HPR_O_VERSION		0x004
#define HPR_O_NBUF		0x008
#define HPR_O_BLEN		0x00c		/* of each buffer, guards included */
#define HPR_O_GUARD		0x010
#define HPR_O_CHECK		0x014		/* hpr_lease_sum() */
#define HPR_O_STATE		0x018		/* HPR_ST_* */
#define HPR_O_BEAT		0x01c
#define HPR_O_NONCE		0x020
#define HPR_O_WIDTH		0x024
#define HPR_O_HEIGHT		0x028
#define HPR_O_PITCH		0x02c
#define HPR_O_FRAME		0x030		/* bytes of a frame: pitch * height * 3 / 2 */
#define HPR_O_FOURCC		0x034
#define HPR_O_PHYS(i)		(0x080 + 4 * (i))	/* physical, of the first guard */
#define HPR_O_DSEQ(i)		(0x100 + 4 * (i))
#define HPR_O_DUSE(i)		(0x120 + 4 * (i))
#define HPR_O_DCOUNT		0x140		/* frames taken by the encoder */
#define HPR_O_DDROP		0x144		/* frames it gave back without encoding */
#define HPR_O_DBAD		0x148		/* slots that did not add up */

/* ---- written by the host ---- */
#define HPR_O_BUSY		0x800		/* a transfer may be in flight */
#define HPR_O_HFRAME		0x804		/* the number of the last frame it published */
#define HPR_O_SLOT(i)		(0x900 + 0x40 * (i))
#define HPR_S_SEQ		0x00		/* H_SEQ: written last */
#define HPR_S_WR		0x04		/* H_WR */
#define HPR_S_META		0x08		/* HPR_META_WORDS words: struct hpr_meta */
#define HPR_S_SUM		0x2c		/* hpr_meta_sum() */
#define HPR_META_WORDS		9

#define HPR_ST_OPEN		1u
#define HPR_ST_CLOSING		2u
#define HPR_ST_CLOSED		3u

/* what the DaVinci leases, as read from (or about to be written in) the page */
struct hpr_lease {
	unsigned int nbuf, blen, guard, nonce;
	unsigned int width, height, pitch, frame, fourcc;
	unsigned int phys[HPR_MAXBUF];
};

/* what the host says of a frame; in the page, in this order from HPR_S_META */
struct hpr_meta {
	unsigned int frame;		/* free running, one more for each published frame */
	unsigned int bytes;
	unsigned int st_lo, st_hi;	/* hdx-st (ns) of the end of the active area */
	unsigned int st_err;		/* how uncertain it is (ns) */
	unsigned int port_seq;		/* the frame number of the video port */
	unsigned int dropped;		/* frames of the port not sent since START */
	unsigned int flags;		/* HPR_F_* */
	unsigned int xfer_us;		/* how long the DM642 took */
};

#define HPR_F_CUT		1u	/* the first one after START, or after the signal came back */

#define HPR_ASSERT(name, c)	typedef char hpr_assert_##name[(c) ? 1 : -1]

HPR_ASSERT(word, sizeof(unsigned int) == 4);
HPR_ASSERT(lease, sizeof(struct hpr_lease) == 4 * (9 + HPR_MAXBUF));
HPR_ASSERT(meta, sizeof(struct hpr_meta) == 4 * HPR_META_WORDS);
HPR_ASSERT(meta_st, __builtin_offsetof(struct hpr_meta, st_lo) == 8 &&
		    __builtin_offsetof(struct hpr_meta, xfer_us) == 32);
HPR_ASSERT(slot, HPR_S_META + 4 * HPR_META_WORDS == HPR_S_SUM && HPR_S_SUM + 4 <= 0x40);
HPR_ASSERT(phys, HPR_O_FOURCC + 4 <= HPR_O_PHYS(0) && HPR_O_PHYS(HPR_MAXBUF) <= HPR_O_DSEQ(0));
HPR_ASSERT(dseq, HPR_O_DSEQ(HPR_MAXBUF) <= HPR_O_DUSE(0) && HPR_O_DUSE(HPR_MAXBUF) <= HPR_O_DCOUNT);
HPR_ASSERT(half, HPR_O_DBAD + 4 <= HPR_O_BUSY && HPR_O_HFRAME + 4 <= HPR_O_SLOT(0));
HPR_ASSERT(page, HPR_O_SLOT(HPR_MAXBUF) <= HPR_PAGE_SIZE);

static inline unsigned int hpr_mix(unsigned int h, unsigned int v)
{
	h = (h ^ v) * 0x01000193u;
	return h ^ (h >> 15);
}

static inline unsigned int hpr_lease_sum(const struct hpr_lease *l)
{
	const unsigned int *w = (const unsigned int *)l;
	unsigned int i, h = hpr_mix(HPR_MAGIC, HPR_VERSION);

	for (i = 0; i < sizeof(*l) / 4; i++)
		h = hpr_mix(h, w[i]);
	return h;
}

/* it ties the stamp to the lease, to the buffer and to its turn */
static inline unsigned int hpr_meta_sum(const struct hpr_meta *m, unsigned int nonce,
					unsigned int buf, unsigned int seq)
{
	const unsigned int *w = (const unsigned int *)m;
	unsigned int i, h = hpr_mix(hpr_mix(hpr_mix(HPR_MAGIC, nonce), buf), seq);

	for (i = 0; i < HPR_META_WORDS; i++)
		h = hpr_mix(h, w[i]);
	return h;
}

/* the sizes that the DM642 can send */
static inline int hpr_size_ok(unsigned int w, unsigned int h)
{
	return (w == 1280 && h == 720) || (w == 1536 && h == 864);
}

/*
 * Is the lease good?  Everything in the CMEM, page aligned, with its guards,
 * no buffer over another one, and a frame that is exactly the one of its size.
 */
static inline int hpr_lease_ok(const struct hpr_lease *l)
{
	unsigned int i, k;

	if (l->nbuf < HPR_MINBUF || l->nbuf > HPR_MAXBUF || !l->nonce || l->fourcc != HPR_FOURCC)
		return 0;
	if (!hpr_size_ok(l->width, l->height) || l->pitch != l->width ||
	    l->frame != l->pitch * l->height / 2 * 3)
		return 0;
	if ((l->blen & 0xfff) || l->blen > HPR_BLEN_MAX || (l->guard & 0xfff) ||
	    l->guard < HPR_GUARD || l->guard > HPR_BLEN_MAX || 2 * l->guard > l->blen ||
	    l->frame > l->blen - 2 * l->guard)
		return 0;
	for (i = 0; i < HPR_MAXBUF; i++) {
		unsigned int p = l->phys[i];

		if (i >= l->nbuf) {
			if (p)
				return 0;
			continue;
		}
		if ((p & 0xfff) || p < HPR_CMEM_LO || p >= HPR_CMEM_HI || l->blen > HPR_CMEM_HI - p)
			return 0;
		for (k = 0; k < i; k++)
			if (p < l->phys[k] + l->blen && l->phys[k] < p + l->blen)
				return 0;
	}
	return 1;
}

/* may the DM642 write [addr, addr + len)?  lo, hi: the window of START */
static inline int hpr_bus_ok(unsigned int lo, unsigned int hi, unsigned int addr, unsigned int len)
{
	if (((lo | hi | addr | len) & 3) || lo < HPR_BUS_LO || hi > HPR_BUS_HI || hi <= lo || !len)
		return 0;
	return addr >= lo && addr < hi && len <= hi - addr;
}

/*
 * The operations on the page.  Whoever uses them defines before including
 * this file HPR_ACCESS and:
 *   hpr_io_t                 a pointer to the page
 *   hpr_rd(l, off)           reads a word (uncached)
 *   hpr_wr(l, off, v)        writes a word (uncached, in order)
 *   hpr_mb()                 what was read/written before, before what comes after
 */
#ifdef HPR_ACCESS

static inline void hpr_lease_read(hpr_io_t l, struct hpr_lease *o)
{
	unsigned int i;

	o->nbuf = hpr_rd(l, HPR_O_NBUF);
	o->blen = hpr_rd(l, HPR_O_BLEN);
	o->guard = hpr_rd(l, HPR_O_GUARD);
	o->nonce = hpr_rd(l, HPR_O_NONCE);
	o->width = hpr_rd(l, HPR_O_WIDTH);
	o->height = hpr_rd(l, HPR_O_HEIGHT);
	o->pitch = hpr_rd(l, HPR_O_PITCH);
	o->frame = hpr_rd(l, HPR_O_FRAME);
	o->fourcc = hpr_rd(l, HPR_O_FOURCC);
	for (i = 0; i < HPR_MAXBUF; i++)
		o->phys[i] = hpr_rd(l, HPR_O_PHYS(i));
}

/* ---- the host ---- */

struct hpr_host {
	unsigned int nbuf, nonce;
	unsigned int hseq[HPR_MAXBUF];	/* its own copy: it never trusts what it reads back */
	unsigned int frame, next;
};

/* after a lease was checked: its own counters (the DaVinci never writes them) */
static inline void hpr_host_open(hpr_io_t l, struct hpr_host *h, unsigned int nbuf, unsigned int nonce)
{
	unsigned int i;

	h->nbuf = nbuf;
	h->nonce = nonce;
	h->next = 0;
	h->frame = hpr_rd(l, HPR_O_HFRAME);
	for (i = 0; i < HPR_MAXBUF; i++) {
		h->hseq[i] = hpr_rd(l, HPR_O_SLOT(i) + HPR_S_SEQ);
		if (i < nbuf)
			hpr_wr(l, HPR_O_SLOT(i) + HPR_S_WR, h->hseq[i]);
	}
}

/* takes a free buffer (WRITING), or -1.  With BUSY set. */
static inline int hpr_host_take(hpr_io_t l, struct hpr_host *h)
{
	unsigned int k, i;

	for (k = 0; k < h->nbuf; k++) {
		i = (h->next + k) % h->nbuf;
		if (hpr_rd(l, HPR_O_DSEQ(i)) != h->hseq[i])
			continue;
		hpr_mb();		/* it stopped reading before it said free */
		hpr_wr(l, HPR_O_SLOT(i) + HPR_S_WR, h->hseq[i] + 1);
		(void)hpr_rd(l, HPR_O_SLOT(i) + HPR_S_WR);
		return (int)i;
	}
	return -1;
}

/* nothing (or not all) was written: FREE again.  The DaVinci never saw it. */
static inline void hpr_host_abort(hpr_io_t l, struct hpr_host *h, unsigned int i)
{
	hpr_wr(l, HPR_O_SLOT(i) + HPR_S_WR, h->hseq[i]);
}

/*
 * READY.  Only after the DM642 stopped, its writes were flushed and the
 * errors of the path were looked at.  It fills m->frame.
 */
static inline void hpr_host_publish(hpr_io_t l, struct hpr_host *h, unsigned int i, struct hpr_meta *m)
{
	const unsigned int *w = (const unsigned int *)m;
	unsigned int seq = h->hseq[i] + 1, k;

	m->frame = ++h->frame;
	hpr_wr(l, HPR_O_HFRAME, h->frame);
	for (k = 0; k < HPR_META_WORDS; k++)
		hpr_wr(l, HPR_O_SLOT(i) + HPR_S_META + 4 * k, w[k]);
	hpr_wr(l, HPR_O_SLOT(i) + HPR_S_SUM, hpr_meta_sum(m, h->nonce, i, seq));
	hpr_mb();			/* the pixels and the stamp, before the turn */
	h->hseq[i] = seq;
	hpr_wr(l, HPR_O_SLOT(i) + HPR_S_SEQ, seq);
	(void)hpr_rd(l, HPR_O_SLOT(i) + HPR_S_SEQ);
	h->next = (i + 1) % h->nbuf;
}

/* ---- the DaVinci ---- */

struct hpr_dm {
	unsigned int nbuf, nonce, frame;	/* frame: bytes */
	unsigned int dseq[HPR_MAXBUF];
	unsigned char use[HPR_MAXBUF];
	unsigned int count, drop, bad;
};

/* writes a new lease: first everything invalid and to zero, the magic last */
static inline void hpr_dm_open(hpr_io_t l, struct hpr_dm *d, const struct hpr_lease *s)
{
	unsigned int i;

	hpr_wr(l, HPR_O_MAGIC, 0);
	hpr_mb();
	for (i = 4; i < HPR_PAGE_SIZE; i += 4)
		hpr_wr(l, i, 0);
	hpr_wr(l, HPR_O_NBUF, s->nbuf);
	hpr_wr(l, HPR_O_BLEN, s->blen);
	hpr_wr(l, HPR_O_GUARD, s->guard);
	hpr_wr(l, HPR_O_NONCE, s->nonce);
	hpr_wr(l, HPR_O_WIDTH, s->width);
	hpr_wr(l, HPR_O_HEIGHT, s->height);
	hpr_wr(l, HPR_O_PITCH, s->pitch);
	hpr_wr(l, HPR_O_FRAME, s->frame);
	hpr_wr(l, HPR_O_FOURCC, s->fourcc);
	for (i = 0; i < HPR_MAXBUF; i++)
		hpr_wr(l, HPR_O_PHYS(i), s->phys[i]);
	hpr_wr(l, HPR_O_CHECK, hpr_lease_sum(s));
	hpr_wr(l, HPR_O_VERSION, HPR_VERSION);
	hpr_wr(l, HPR_O_STATE, HPR_ST_OPEN);
	for (i = 0; i < HPR_MAXBUF; i++) {
		d->dseq[i] = 0;
		d->use[i] = 0;
	}
	d->nbuf = s->nbuf;
	d->nonce = s->nonce;
	d->frame = s->frame;
	d->count = d->drop = d->bad = 0;
	hpr_mb();
	hpr_wr(l, HPR_O_MAGIC, HPR_MAGIC);
	(void)hpr_rd(l, HPR_O_MAGIC);
}

/*
 * Takes the oldest READY buffer (IN USE).  -1: none.  -2: a slot that does
 * not add up (somebody else wrote in the page): close and open again.
 */
static inline int hpr_dm_take(hpr_io_t l, struct hpr_dm *d, struct hpr_meta *m)
{
	struct hpr_meta t;
	unsigned int i, k, seq;
	int best = -1;

	for (i = 0; i < d->nbuf; i++) {
		if (d->use[i])
			continue;
		seq = hpr_rd(l, HPR_O_SLOT(i) + HPR_S_SEQ);
		if (seq == d->dseq[i])
			continue;
		hpr_mb();		/* the turn before the stamp and the pixels */
		for (k = 0; k < HPR_META_WORDS; k++)
			((unsigned int *)&t)[k] = hpr_rd(l, HPR_O_SLOT(i) + HPR_S_META + 4 * k);
		if (seq != d->dseq[i] + 1 || t.bytes != d->frame ||
		    hpr_rd(l, HPR_O_SLOT(i) + HPR_S_SUM) != hpr_meta_sum(&t, d->nonce, i, seq)) {
			hpr_wr(l, HPR_O_DBAD, ++d->bad);
			return -2;
		}
		if (best < 0 || (int)(t.frame - m->frame) < 0) {
			best = (int)i;
			*m = t;
		}
	}
	if (best >= 0) {
		d->use[best] = 1;
		hpr_wr(l, HPR_O_DUSE(best), d->dseq[best] + 1);
		hpr_wr(l, HPR_O_DCOUNT, ++d->count);
	}
	return best;
}

/* FREE: nobody (the codec included) reads it any more.  A second time does nothing. */
static inline int hpr_dm_release(hpr_io_t l, struct hpr_dm *d, unsigned int i, int dropped)
{
	if (i >= d->nbuf || !d->use[i])
		return -1;
	if (dropped)
		hpr_wr(l, HPR_O_DDROP, ++d->drop);
	d->use[i] = 0;
	d->dseq[i]++;
	hpr_mb();
	hpr_wr(l, HPR_O_DSEQ(i), d->dseq[i]);
	return 0;
}

/* no new transfers; 0: none in flight, the memory can be given back */
static inline unsigned int hpr_dm_closing(hpr_io_t l)
{
	hpr_wr(l, HPR_O_STATE, HPR_ST_CLOSING);
	(void)hpr_rd(l, HPR_O_STATE);
	hpr_mb();
	return hpr_rd(l, HPR_O_BUSY);
}

static inline void hpr_dm_closed(hpr_io_t l)
{
	hpr_wr(l, HPR_O_STATE, HPR_ST_CLOSED);
	hpr_wr(l, HPR_O_MAGIC, 0);
	(void)hpr_rd(l, HPR_O_MAGIC);
}

#endif /* HPR_ACCESS */

#endif /* _HDX_PEER_RING_H */
