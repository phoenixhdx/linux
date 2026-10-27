/* SPDX-License-Identifier: GPL-2.0 */
/*
 * hdx-st: the HDX system time, the MPC83xx RTC as Polycom programs it
 * (1 kHz), disciplined against the timebase.  See drivers/ptp/ptp_hdx_st.c.
 */
#ifndef _LINUX_HDX_ST_H
#define _LINUX_HDX_ST_H

#include <linux/types.h>
#include <linux/errno.h>

#if IS_REACHABLE(CONFIG_PTP_1588_CLOCK_HDX_ST)
/* Nanoseconds of hdx-st, or -ENODEV if the clock is not running */
s64 hdx_st_now_ns(void);
/* hdx-st at a given timebase value (for timestamps taken with get_tb()) */
s64 hdx_st_tb_to_ns(u64 tb);
/* The raw RTC count in ms, as the DSP firmware expects it */
s64 hdx_st_now_ms(void);
#else
static inline s64 hdx_st_now_ns(void) { return -ENODEV; }
static inline s64 hdx_st_tb_to_ns(u64 tb) { return -ENODEV; }
static inline s64 hdx_st_now_ms(void) { return -ENODEV; }
#endif

#endif /* _LINUX_HDX_ST_H */
