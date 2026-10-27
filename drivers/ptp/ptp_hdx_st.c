// SPDX-License-Identifier: GPL-2.0
/*
 * hdx-st: one system time for every processor of the Polycom HDX.
 *
 * The base is the Real Time Clock module of the MPC8343 (IMMR+0x300)
 * programmed as Polycom's avc does: RTPSR = CSB / 1000, RTLDR = 0,
 * RTCNR = CLEN, so RTCTR counts milliseconds.  Every bus master can read it
 * through the PIMMR window (PCI 0x30000000 + 0x30C), and the TriMedia
 * firmware asks for exactly this count (eAudManAudSubSysTimeDiff).
 * docs/hdx-fisico/diseno-drivers/31-reloj-comun-sincronizacion.md §5.
 *
 * The 1 ms counter is too coarse to timestamp media, so it is disciplined
 * against the e300 timebase: once a period the driver catches an RTCTR
 * edge (the timebase before and after the read bound it), keeps the last
 * HDX_ST_HIST edges, and maps
 *
 *	st_ns(tb) = ms_last * 1e6 + (tb - tb_last) * rate
 *
 * with rate (ns per timebase tick) measured from the oldest edge in the
 * history to the newest one.  The result is published as a PTP clock
 * (/dev/ptpN, read-only: the hardware defines the time) and to other
 * drivers through hdx_st_now_ns() / hdx_st_tb_to_ns().
 */

#include <linux/debugfs.h>
#include <linux/hdx_st.h>
#include <linux/io.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/ptp_clock_kernel.h>
#include <linux/seq_file.h>
#include <linux/seqlock.h>
#include <linux/workqueue.h>
#include <asm/time.h>
#include <sysdev/fsl_soc.h>

#define RTC_OFFSET	0x300
#define RTC_SIZE	0x18
#define RTCNR		0x00
#define RTLDR		0x04
#define RTPSR		0x08
#define RTCTR		0x0c
#define RTCNR_CLEN	0x80

#define HDX_ST_HIST	64		/* edges kept for the rate */
#define EDGE_MAX_US	1500		/* longest wait for an RTCTR edge */

static unsigned int period_ms = 1000;
module_param(period_ms, uint, 0444);
MODULE_PARM_DESC(period_ms, "Interval between RTC edge measurements (ms)");

static bool program = true;
module_param(program, bool, 0444);
MODULE_PARM_DESC(program, "Program the RTC as Polycom does if it is not running");

static unsigned int edge_max_tb = 0;	/* reject edges bounded worse than this */
module_param(edge_max_tb, uint, 0644);
MODULE_PARM_DESC(edge_max_tb, "Max timebase ticks around an edge read (0 = 2 us)");

struct st_edge {
	u64 ms;		/* extended RTCTR right after the edge */
	u64 tb;		/* timebase at the edge (midpoint of the bound) */
};

static struct {
	void __iomem *rtc;
	struct ptp_clock *ptp;
	struct ptp_clock_info info;
	struct delayed_work work;
	struct dentry *dbg;

	seqcount_latch_t seq;		/* readers: the current mapping */
	struct { u64 ms, tb, mult; } map[2];	/* mult: ns per tb, 32.32 */
	bool valid;

	/* writer side (the work) */
	u32 last_raw;
	u64 hi;				/* wraps of the 32-bit counter */
	struct st_edge hist[HDX_ST_HIST];
	unsigned int nhist, head;
	u64 nominal_mult;
	u64 rejected, measured;
	s64 last_err_ns;		/* new edge vs the previous mapping */
	atomic64_t last_ns;		/* keeps readers monotonic */
} st;

static u64 st_extend(u32 raw)
{
	if (raw < st.last_raw)
		st.hi += 1ULL << 32;
	st.last_raw = raw;
	return st.hi | raw;
}

/*
 * Wait for RTCTR to change and return the edge.  The timebase is read
 * before and after each RTCTR read; the edge lies between the "before" of
 * the first read that saw the new value and the "after" of the previous
 * read.  Returns false if the bound is too wide (an interrupt in between)
 * or the counter did not move.
 */
static bool st_catch_edge(struct st_edge *e)
{
	u64 limit = edge_max_tb ? edge_max_tb : ppc_tb_freq / 500000;	/* 2 us */
	u64 deadline = get_tb() + div_u64((u64)ppc_tb_freq * EDGE_MAX_US, USEC_PER_SEC);
	u64 prev_after, before, after;
	u32 c0, c;

	c0 = ioread32be(st.rtc + RTCTR);
	prev_after = get_tb();
	for (;;) {
		before = get_tb();
		c = ioread32be(st.rtc + RTCTR);
		after = get_tb();
		if (c != c0)
			break;
		prev_after = after;
		if (after > deadline)
			return false;
		cpu_relax();
	}
	if (after - prev_after > limit)
		return false;
	e->ms = st_extend(c);
	e->tb = prev_after + (after - prev_after) / 2;
	return true;
}

static u64 st_map_ns(u64 tb, unsigned int idx)
{
	s64 dt = tb - st.map[idx].tb;
	u64 ns = st.map[idx].ms * NSEC_PER_MSEC;

	if (dt >= 0)
		return ns + mul_u64_u64_shr(dt, st.map[idx].mult, 32);
	return ns - mul_u64_u64_shr(-dt, st.map[idx].mult, 32);
}

static void st_publish(u64 ms, u64 tb, u64 mult)
{
	raw_write_seqcount_latch(&st.seq);
	st.map[0].ms = ms; st.map[0].tb = tb; st.map[0].mult = mult;
	raw_write_seqcount_latch(&st.seq);
	st.map[1] = st.map[0];
}

s64 hdx_st_tb_to_ns(u64 tb)
{
	unsigned int seq, idx;
	u64 ns;

	if (!READ_ONCE(st.valid))
		return -ENODEV;
	do {
		seq = raw_read_seqcount_latch(&st.seq);
		idx = seq & 1;
		ns = st_map_ns(tb, idx);
	} while (raw_read_seqcount_latch_retry(&st.seq, seq));
	return ns;
}
EXPORT_SYMBOL_GPL(hdx_st_tb_to_ns);

s64 hdx_st_now_ns(void)
{
	s64 ns = hdx_st_tb_to_ns(get_tb());
	s64 last;

	if (ns < 0)
		return ns;
	/* a new mapping may land a few hundred ns behind the old one */
	last = atomic64_read(&st.last_ns);
	do {
		if (ns <= last)
			return last;
	} while (!atomic64_try_cmpxchg(&st.last_ns, &last, ns));
	return ns;
}
EXPORT_SYMBOL_GPL(hdx_st_now_ns);

s64 hdx_st_now_ms(void)
{
	if (!st.rtc)
		return -ENODEV;
	return ioread32be(st.rtc + RTCTR);
}
EXPORT_SYMBOL_GPL(hdx_st_now_ms);

static void st_work(struct work_struct *w)
{
	struct st_edge e, *old;
	unsigned int i;
	u64 mult;

	preempt_disable();
	i = st_catch_edge(&e);
	preempt_enable();
	if (!i) {
		st.rejected++;
		goto again;
	}
	st.measured++;

	/* the RTC was reloaded under us (avc writing RTLDR): start over */
	if (st.nhist) {
		struct st_edge *prev = &st.hist[(st.head + HDX_ST_HIST - 1) % HDX_ST_HIST];

		if (e.ms < prev->ms || e.tb <= prev->tb) {
			st.nhist = 0;
			st.head = 0;
		}
	}
	if (st.valid)
		st.last_err_ns = (s64)(e.ms * NSEC_PER_MSEC) - hdx_st_tb_to_ns(e.tb);

	st.hist[st.head] = e;
	st.head = (st.head + 1) % HDX_ST_HIST;
	if (st.nhist < HDX_ST_HIST)
		st.nhist++;

	old = &st.hist[(st.head + HDX_ST_HIST - st.nhist) % HDX_ST_HIST];
	/* under a second the 1 us edge bound is worse than the nominal rate */
	if (st.nhist < 2 || e.tb - old->tb < ppc_tb_freq)
		mult = st.nominal_mult;
	else
		mult = mul_u64_u64_div_u64((e.ms - old->ms) * NSEC_PER_MSEC,
					   1ULL << 32, e.tb - old->tb);
	st_publish(e.ms, e.tb, mult);
	WRITE_ONCE(st.valid, true);
again:
	schedule_delayed_work(&st.work, msecs_to_jiffies(period_ms));
}

static int st_gettime64(struct ptp_clock_info *info, struct timespec64 *ts)
{
	s64 ns = hdx_st_now_ns();

	if (ns < 0)
		return ns;
	*ts = ns_to_timespec64(ns);
	return 0;
}

static int st_settime64(struct ptp_clock_info *info, const struct timespec64 *ts)
{
	return -EOPNOTSUPP;	/* the RTC is the reference, not adjustable */
}

static int st_adjtime(struct ptp_clock_info *info, s64 delta)
{
	return -EOPNOTSUPP;
}

static int st_adjfine(struct ptp_clock_info *info, long scaled_ppm)
{
	return -EOPNOTSUPP;
}

static int st_enable(struct ptp_clock_info *info, struct ptp_clock_request *rq, int on)
{
	return -EOPNOTSUPP;
}

static int st_show(struct seq_file *m, void *v)
{
	u64 mult = st.map[0].mult;
	s64 ppb = div64_s64((s64)(mult - st.nominal_mult) * 1000000000LL,
			    (s64)st.nominal_mult);

	seq_printf(m, "rtcnr 0x%x rtpsr %u rtctr %u\n",
		   ioread32be(st.rtc + RTCNR), ioread32be(st.rtc + RTPSR),
		   ioread32be(st.rtc + RTCTR));
	seq_printf(m, "valid %d edges %u measured %llu rejected %llu\n",
		   st.valid, st.nhist, st.measured, st.rejected);
	seq_printf(m, "rate %llu (32.32 ns/tb), nominal %llu, %lld ppb\n",
		   mult, st.nominal_mult, ppb);
	seq_printf(m, "last edge error %lld ns\n", st.last_err_ns);
	seq_printf(m, "now %lld ns\n", hdx_st_now_ns());
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(st);

static int __init hdx_st_init(void)
{
	phys_addr_t immr = get_immrbase();
	u32 psr, cnr;
	int ret;

	if (immr == (phys_addr_t)-1 || !ppc_tb_freq)
		return -ENODEV;
	st.rtc = ioremap(immr + RTC_OFFSET, RTC_SIZE);
	if (!st.rtc)
		return -ENOMEM;

	cnr = ioread32be(st.rtc + RTCNR);
	psr = ioread32be(st.rtc + RTPSR);
	if (!(cnr & RTCNR_CLEN) && program) {
		/* avc: RTPSR = 0x411AA for the 266.67 MHz CSB, RTLDR = 0 */
		psr = fsl_get_sys_freq() / 1000;
		iowrite32be(psr, st.rtc + RTPSR);
		iowrite32be(0, st.rtc + RTLDR);
		iowrite32be(RTCNR_CLEN, st.rtc + RTCNR);
		pr_info("hdx-st: RTC programmed, RTPSR %u (CSB %u Hz)\n",
			psr, fsl_get_sys_freq());
	} else if (cnr & RTCNR_CLEN) {
		pr_info("hdx-st: RTC already running, RTPSR %u, RTCTR %u\n",
			psr, ioread32be(st.rtc + RTCTR));
	} else {
		pr_err("hdx-st: RTC stopped and program=0\n");
		ret = -ENODEV;
		goto err;
	}

	st.nominal_mult = div_u64((u64)NSEC_PER_SEC << 32, ppc_tb_freq);
	seqcount_latch_init(&st.seq);
	st.last_raw = ioread32be(st.rtc + RTCTR);

	st.info = (struct ptp_clock_info) {
		.owner = THIS_MODULE,
		.name = "hdx-st",
		.gettime64 = st_gettime64,
		.settime64 = st_settime64,
		.adjtime = st_adjtime,
		.adjfine = st_adjfine,
		.enable = st_enable,
	};

	INIT_DELAYED_WORK(&st.work, st_work);
	/* two quick edges so the clock is usable right away */
	st_work(&st.work.work);
	cancel_delayed_work(&st.work);
	st_work(&st.work.work);

	st.ptp = ptp_clock_register(&st.info, NULL);
	if (IS_ERR(st.ptp)) {
		ret = PTR_ERR(st.ptp);
		goto err_work;
	}
	st.dbg = debugfs_create_file("hdx-st", 0444, NULL, NULL, &st_fops);
	pr_info("hdx-st: /dev/ptp%d, timebase %lu Hz\n",
		ptp_clock_index(st.ptp), ppc_tb_freq);
	return 0;

err_work:
	cancel_delayed_work_sync(&st.work);
err:
	iounmap(st.rtc);
	st.rtc = NULL;
	return ret;
}

static void __exit hdx_st_exit(void)
{
	debugfs_remove(st.dbg);
	ptp_clock_unregister(st.ptp);
	cancel_delayed_work_sync(&st.work);
	WRITE_ONCE(st.valid, false);
	iounmap(st.rtc);
	st.rtc = NULL;
}

module_init(hdx_st_init);
module_exit(hdx_st_exit);

MODULE_DESCRIPTION("HDX system time: MPC83xx RTC disciplined against the timebase, as a PTP clock");
MODULE_LICENSE("GPL");
