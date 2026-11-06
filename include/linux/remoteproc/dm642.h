/* SPDX-License-Identifier: GPL-2.0 */
/*
 * dm642_rproc for other drivers of the same DSP (e.g. the camera,
 * hdx-dm642-cam): the remoteproc of a DM642 of the Polycom HDX and the
 * memory of the DSP through the BAR0 window, under dm642_rproc's lock.
 */
#ifndef _LINUX_REMOTEPROC_DM642_H
#define _LINUX_REMOTEPROC_DM642_H

#include <linux/types.h>

struct rproc;
struct ti_dm642_link;

struct rproc *dm642_rproc_get(int idx);		/* NULL if there is none */
void dm642_rproc_put(struct rproc *r);
int dm642_rproc_mem_read(struct rproc *r, u32 addr, void *buf, size_t len);
int dm642_rproc_mem_write(struct rproc *r, u32 addr, const void *buf, size_t len);
struct ti_dm642_link *dm642_rproc_link(struct rproc *r);

#endif
