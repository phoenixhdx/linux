/* SPDX-License-Identifier: GPL-2.0 */
/*
 * The clock of a DM642 (Timer 0, 90 MHz, 32 bits: it wraps every 47.7 s)
 * in hdx-st, for the stamps of hdx-dm642-cam (doc 63).  Only arithmetic:
 * the test of the PC includes it too.
 *
 * The DSP refreshes a word with its timer as often as it polls.  Two reads
 * in a row that give different values bracket the write of the second one:
 * it was after the first read began and before the second one ended,
 * however seldom the DSP refreshes it.  The shortest bracket of a burst is
 * the sample; its middle is the estimate and its half the uncertainty.
 *
 * The rate between two samples some seconds apart corrects the drift from
 * the last sample to the stamp (at most a couple of seconds).
 */
#ifndef HDX_DM642_CLK_H
#define HDX_DM642_CLK_H

#define CLK_NS(ticks)		div_s64((s64)(ticks) * 100, 9)	/* 90 MHz */
#define CLK_BASE_NS		4000000000LL	/* what the rate is measured over, at least */
#define CLK_ROLL_NS		16000000000LL	/* and then the base moves */
#define CLK_STEP_NS		1000000		/* a jump: the clock of one side restarted */
#define CLK_PPB_MAX		500000		/* two crystals; more is a bad measure */
#define CLK_MAX_NS		5000000000LL	/* a sample older than this is no use */

struct hdx_dm642_clk {
	bool valid, have_ppb;
	u32 ticks;		/* the last sample: the timer ... */
	s64 st;			/* ... hdx-st when it was that ... */
	s64 err;		/* ... and how much that may be off (ns) */
	s64 span;		/* ticks (as ns) since the base */
	s64 base_st;
	s32 ppb;		/* how much faster hdx-st goes */
	u32 steps;

	/* the burst */
	bool have_prev, have_best;
	u32 prev_v, best_v;
	s64 prev_t0, best_lo, best_hi;
};

static inline void hdx_dm642_clk_burst(struct hdx_dm642_clk *c)
{
	c->have_prev = false;
	c->have_best = false;
}

/* one read of the word gave @v; hdx-st was @t0 before and @t1 after it */
static inline void hdx_dm642_clk_read(struct hdx_dm642_clk *c, s64 t0, u32 v, s64 t1)
{
	if (c->have_prev && v != c->prev_v &&
	    (!c->have_best || t1 - c->prev_t0 < c->best_hi - c->best_lo)) {
		c->have_best = true;
		c->best_v = v;
		c->best_lo = c->prev_t0;
		c->best_hi = t1;
	}
	c->have_prev = true;
	c->prev_v = v;
	c->prev_t0 = t0;
}

/* the end of the burst; false: the word never changed (or nonsense), the last sample stays */
static inline bool hdx_dm642_clk_update(struct hdx_dm642_clk *c)
{
	s64 st, err, d, dt;

	if (!c->have_best || c->best_lo < 0 || c->best_hi < c->best_lo)
		return false;
	err = (c->best_hi - c->best_lo) / 2;
	st = c->best_lo + err;
	if (c->valid) {
		/* more than 20 s apart the 32 bits do not say how many turns it gave */
		dt = st - c->st;
		d = CLK_NS((u32)(c->best_v - c->ticks));
		if (dt < 0 || dt > 20000000000LL || d - dt > CLK_STEP_NS || dt - d > CLK_STEP_NS) {
			c->valid = false;
			c->steps++;
		} else {
			c->span += d;
		}
	}
	if (!c->valid) {
		c->valid = true;
		c->have_ppb = false;
		c->ppb = 0;
		c->span = 0;
		c->base_st = st;
	} else if (c->span >= CLK_BASE_NS) {
		d = div64_s64((st - c->base_st - c->span) * 1000000, div_s64(c->span, 1000));
		if (d <= CLK_PPB_MAX && d >= -CLK_PPB_MAX) {
			c->ppb = (s32)d;
			c->have_ppb = true;
		}
		if (c->span >= CLK_ROLL_NS) {
			c->span = 0;
			c->base_st = st;
		}
	}
	c->ticks = c->best_v;
	c->st = st;
	c->err = err;
	return true;
}

/* hdx-st (ns) when the timer was @ticks, some time before or after the last sample; < 0: unknown */
static inline s64 hdx_dm642_clk_st(const struct hdx_dm642_clk *c, u32 ticks)
{
	s64 d = CLK_NS((s32)(ticks - c->ticks));

	if (!c->valid || d > CLK_MAX_NS || d < -CLK_MAX_NS)
		return -1;
	return c->st + d + div64_s64(d * c->ppb, 1000000000);
}

#endif
