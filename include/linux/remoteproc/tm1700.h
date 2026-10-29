/* SPDX-License-Identifier: GPL-2.0 */
/*
 * The TriMedia TM1700 audio DSP of the Polycom HDX: the in-kernel interface
 * of its remoteproc driver (drivers/remoteproc/tm1700_rproc.c) for the
 * function drivers that sit on top of it (sound/pci/snd-hdx-trimedia.c).
 *
 * The host talks to the firmware of the DSP (a0.image) with Polycom's
 * "Proxy" RPC: ASCII control messages "<tag> <prio> CALL <func> <handle>
 * <args>" answered by "RETN", and data messages ("Input") that carry a
 * buffer descriptor and the data inline in the data ring of the DSP.
 * See docs/hdx-fisico/diseno-drivers/23 and 32 of the HDX project.
 */
#ifndef __LINUX_REMOTEPROC_TM1700_H
#define __LINUX_REMOTEPROC_TM1700_H

#include <linux/types.h>

struct tm1700;

/* Polycom's eErrorT values that travel in the RPC */
#define TM1700_OK		0
#define TM1700_EBADPARAM	(-3)
#define TM1700_ENOTFOUND	(-25)

/* The longest control message, header included (the slot of the ring) */
#define TM1700_CTL_MAX		(0x200 - 4)
/* The longest data message: header (0x40) + descriptor + data */
#define TM1700_DATA_MAX		(0x1400 - 4)
#define TM1700_INPUT_HDR	0x40

/*
 * A buffer the DSP sends to a channel of the host ("CALL Input <cookie>"):
 * the descriptor is a BufT/PacketDescT in the byte order of the DSP
 * (little-endian), followed by the data from pData on.
 */
typedef void (*tm1700_input_fn)(void *priv, const void *desc, size_t desc_len,
				const void *data, size_t len);

/* An event of the audio subsystem of the DSP (AudioSubsys "CallCallbacks") */
typedef void (*tm1700_event_fn)(void *priv, u32 func, const int args[6]);

/*
 * A BINARY event: the "CallCallbacks" of the modules whose proxy client
 * packs the callback struct raw (CLink2CallCallbacksProxyClient:
 * "CallCallbacks %x " + u32 funcIndex + the struct, sent with ProxyCallRaw
 * [re/out/avc-audio/control-map.c:233-271]).  @args is the struct in the
 * byte order of the DSP (little-endian words), @len its length.
 */
typedef void (*tm1700_raw_event_fn)(void *priv, u32 func, const void *args,
				    size_t len);

struct tm1700 *tm1700_get(struct device *aux_dev);

int tm1700_call(struct tm1700 *tm, int prio, u32 handle, const char *func,
		char *res, size_t res_len, const char *fmt, ...)
	__printf(7, 8);
int tm1700_post(struct tm1700 *tm, int prio, u32 handle, const char *func,
		const char *fmt, ...) __printf(5, 6);
int tm1700_mod_create(struct tm1700 *tm, const char *name, int inst,
		      u32 *handle, u32 *cookie);
int tm1700_send_input(struct tm1700 *tm, u32 handle, const void *desc,
		      size_t desc_len, const void *data, size_t len);

u32 tm1700_new_cookie(struct tm1700 *tm, tm1700_input_fn fn, void *priv);
void tm1700_del_cookie(struct tm1700 *tm, u32 cookie);
void tm1700_set_event_handler(struct tm1700 *tm, u32 cookie,
			      tm1700_event_fn fn, void *priv);
void tm1700_set_raw_event_handler(struct tm1700 *tm, u32 cookie,
				  tm1700_raw_event_fn fn, void *priv);

int tm1700_config_set(struct tm1700 *tm, const char *name, int inst,
		      const char *value);
int tm1700_config_get(struct tm1700 *tm, const char *name, int inst,
		      char *value, size_t len);
int tm1700_shell(struct tm1700 *tm, const char *cmd);

/**
 * tm1700_emit_event - publish an audio event of the DSP as a uevent
 *
 * Emits a KOBJ_CHANGE uevent carrying HDX_TM_EVENT=<event> and
 * HDX_TM_DATA=<fmt>, the kernel half of the "uevents / udev / epoll" event
 * path the HDX drivers use [doc 28].  The hdxd daemon listens to it with
 * libudev and republishes it as an audio.* event.
 */
int tm1700_emit_event(struct tm1700 *tm, const char *event, const char *fmt, ...)
	__printf(3, 4);

#endif /* __LINUX_REMOTEPROC_TM1700_H */
