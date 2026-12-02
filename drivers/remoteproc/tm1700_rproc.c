// SPDX-License-Identifier: GPL-2.0
/*
 * Remote processor driver for the Philips/NXP TriMedia TM1700 (PCI
 * 1131:5406), the audio DSP of the Polycom HDX video systems.
 *
 * The TriMedia owns all the audio of the HDX: it runs Polycom's firmware
 * (a0.image, a raw image of the VLIW code), which mixes the microphones,
 * cancels the echo, runs the audio codecs and drives the analog outputs.
 * The host has no audio hardware of its own; it talks to that firmware with
 * Polycom's IPC, the same one the DaVinci HD processors use:
 *
 *  - the host stops the DSP (control register 0x40), tells it where its
 *    SDRAM is, copies the image verbatim to the start of the SDRAM (BAR0),
 *    clears the rest, writes a "ppc_info" block at SDRAM + 0x3FF0000 and
 *    starts it (0x80);
 *  - the DSP answers on a printf ring in host RAM (handshake 0x01020201),
 *    the host sets startup_flag = 2 and the DSP publishes its receive rings
 *    in the host's mproc_info block;
 *  - control messages (<= 0x200 bytes) and data messages (<= 0x1400 bytes,
 *    "mode 1": the data travel inside the ring slot) go into the ring of the
 *    receiver, each followed by the doorbell (BAR1 + 0x100820 <- 2);
 *  - the messages are Polycom's "Proxy" RPC, in ASCII;
 *  - a third pair of rings, the "flash file" (ipcf) ones, carries the file
 *    requests of the DSP (open/read/write/close of a file of the host,
 *    avc's FFServer); the firmware waits for those answers while it
 *    initializes its audio subsystem, so the host must serve them.
 *
 * This driver boots the DSP (remoteproc), runs the transport and the RPC
 * core, answers the configuration queries of the firmware ("config <name>
 * <instance>" through the "remmsg" module, which is how the slave
 * processors read the host's configuration) and exposes the DSP to its
 * function drivers through an auxiliary device ("tm1700_rproc.audio").
 * The DSP -> host doorbell (the message unit, IRQ 69) is not wired up: the
 * rings are polled.
 *
 * See docs/hdx-fisico/diseno-drivers/23 and 32 of the HDX project.
 */

#include <linux/auxiliary_bus.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/kobject.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pci.h>
#include <linux/remoteproc.h>
#include <linux/remoteproc/tm1700.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>
#include <linux/remoteproc/hdx-dsp-dma.h>

static int hwtype = 21;		/* kChurchill (HDX 7000) */
module_param(hwtype, int, 0444);
MODULE_PARM_DESC(hwtype, "hardware type written in ppc_info (21 = HDX 7000)");

/*
 * The most Mica pods that the CLink2 chain may have.  With more, the firmware
 * closes the audio of ALL of them, blinks their LEDs and sends
 * CLINK_CONFIG_ERROR error=1 (kConfigErrNumMica).  Its limit is data: the
 * "clink2MaxMicas" entry of the capabilities of each model (sysCapsData.c),
 * 2 in the only table that has that value, against 3 and 4 in others.
 * The echo canceller takes 15 inputs (pEC->nIn <= 15): 4 pods (3 each) and
 * the 2 of the camera fit, 5 do not.
 */
static int max_mics = 3;	/* 3 measured on the HDX 7000 (2026-12-01); 4 untested */
module_param(max_mics, int, 0444);
MODULE_PARM_DESC(max_mics, "most microphone pods on the chain: 0 = the factory limit (2 on the HDX 7000), 3 (default) or 4");

static bool auto_boot = true;
module_param(auto_boot, bool, 0444);
MODULE_PARM_DESC(auto_boot, "boot the TriMedia as soon as its firmware is available");

static unsigned int poll_ms = 4;
module_param(poll_ms, uint, 0644);
MODULE_PARM_DESC(poll_ms, "period of the polling of the IPC rings, in ms");

/*
 * The adaptive polling (see tm_poll_delay()): the rings are looked at every
 * poll_ms only while something is expected.  0 is the fixed period of before.
 * Off until it is measured on the machine that the unsolicited requests of
 * the DSP that are answered with the time of the host (the clock query,
 * eAudManAudSubSysTimeDiff) do not come in the middle of the sleeps: an
 * answer that is late moves the sysClock of the DSP by that much.  It can be
 * switched while running.
 */
static bool poll_adapt;
module_param(poll_adapt, bool, 0644);
MODULE_PARM_DESC(poll_adapt, "poll the rings only when a message is expected (0: every poll_ms, always)");

static unsigned int poll_guard = 1;
module_param(poll_guard, uint, 0644);
MODULE_PARM_DESC(poll_guard, "adaptive polling: polls before the earliest expected audio block (0: none)");

static unsigned int poll_idle_ms = 20;
module_param(poll_idle_ms, uint, 0644);
MODULE_PARM_DESC(poll_idle_ms, "adaptive polling: period with no audio flowing and nothing asked, in ms");

static unsigned int rpc_timeout_ms = 2000;
module_param(rpc_timeout_ms, uint, 0644);
MODULE_PARM_DESC(rpc_timeout_ms, "how long to wait for the answer of an RPC");

static bool dsp_printk;
module_param(dsp_printk, bool, 0644);
MODULE_PARM_DESC(dsp_printk, "copy the printf of the DSP to the kernel log");

#define TM_FW			"polycom/a0.image"
#define TM_FW_CONFIG		"hdx/tm1700-config.txt"	/* ours: polycom/ is only the factory files */

/* BAR1: the MMIO window [re/out/avc-dsp/dsp_ipc.c:85, 304, 1232-1257] */
#define TM_MMIO_REGS		0x100000
#define TM_CTRL			0x30		/* 0x40 stop, 0x80 run */
#define TM_DRAM_BASE		0x34
#define TM_DRAM_LIMIT		0x38
#define TM_DRAM_GUARD		0x3c
#define TM_DRAM_BASE2		0x48
#define TM_DOORBELL		0x820		/* host -> DSP [re/ipc.dis 0x1130] */
#define TM_CTRL_STOP		0x40
#define TM_CTRL_RUN		0x80
#define TM_RING_DOORBELL	2

#define TM_SDRAM_SIZE		SZ_64M
#define TM_PPC_INFO		0x3FF0000	/* [dsp_ipc.c:178-186, 216] */
#define TM_PPC_INFO_LEN		0x2000
#define TM_TRACE		0x3FF1010	/* TMTraceDump */
#define TM_TRACE_LEN		0x400
#define TM_PROC			1		/* the TriMedia is proc 1 */

#define PRINTF_BYTES		0x8000
#define PRINTF_WORDS		((0x7fbc - 0x14) / 4)
#define HS_READY		0x01020201
#define HOST_MMIO_BASE		0x30000000

#define MPROC_BYTES		0x1310
#define SEM_BYTES		0x65E0
#define MPROC_CTL(p, q)		(0x50 + (p) * 0xF0 + (q) * 4)
#define MPROC_DATA(p, q)	(0xA0 + (p) * 0xF0 + (q) * 4)
#define MPROC_FULL(p, q)	(0xF0 + (p) * 0xF0 + (q) * 4)	/* ipcf [ipc.c ipcf_open] */

#define RB_HDR			0x180
#define RB_ENTRIES		64
#define RB_CTL_SIZE		0x200
#define RB_DATA_SIZE		0x1400
#define RB_BYTES(sz)		(RB_HDR + RB_ENTRIES * (sz))

/* the flash file requests of the DSP [avc FFReadHandler@0x10015f80] */
#define FF_OPEN_READ		1
#define FF_OPEN_WRITE		2
#define FF_READ			3
#define FF_WRITE		4
#define FF_CLOSE		5
#define FF_MAX_READ		0x1000
#define FF_FILES		8
#define FF_FW_PREFIX		"polycom/ff"
#define FF_CWD			"/polycom/bin"	/* the working directory of avc */

#define LOG_LINES		1024
#define LOG_LEN			120

struct tm_pending {
	struct list_head node;
	u32 tag;
	struct completion done;
	char res[TM1700_CTL_MAX];
	bool answered;
};

struct tm_cookie {
	struct list_head node;
	u32 cookie;
	tm1700_input_fn input;
	tm1700_event_fn event;
	tm1700_raw_event_fn raw;	/* binary CallCallbacks (CLink2) */
	void *priv;
};

struct tm_cfg {
	struct list_head node;
	int inst;
	char name[32];
	char value[64];
};

/* an item the DSP asked for and the host does not know (debugfs "config") */
struct tm_cfg_miss {
	struct list_head node;
	int inst;
	unsigned int count;
	char name[40];
};

struct tm_log {
	u64 ns;
	char dir;
	char text[LOG_LEN];
};

/* a file the DSP opened through the flash file rings (read only) */
struct tm_ff_file {
	const struct firmware *fw;
	size_t pos;
};

#define TM_PA_GAPS		8	/* audio blocks that the adaptive polling remembers */
#define TM_PA_HOLD_MS		500	/* fast polling after an RPC or a request of the DSP */
#define TM_PA_LOST_MS		100	/* without audio blocks for this long: none flows */

struct tm1700 {
	struct pci_dev *pdev;
	struct rproc *rproc;
	void __iomem *regs;		/* BAR1 + 0x100000 */
	void __iomem *ppc_info;		/* BAR0 + 0x3FF0000 */
	dma_addr_t sdram_bus;		/* BAR0 as the TriMedia sees it */

	__le32 *pbuf;
	dma_addr_t pbuf_dma;
	u32 prd;
	char pline[512];
	void *mproc, *sem;
	dma_addr_t mproc_dma, sem_dma;
	u8 *hctl, *hdata;		/* the host's receive rings */
	dma_addr_t hctl_dma, hdata_dma;
	unsigned int hctl_rd, hdata_rd;
	u8 *hfull;			/* the host's flash file ring */
	dma_addr_t hfull_dma;
	unsigned int hfull_rd;
	void __iomem *tfull;		/* the DSP's flash file ring (BAR0) */
	unsigned int tfull_wr;
	struct tm_ff_file ff[FF_FILES];
	u8 *ff_buf;			/* FF_MAX_READ, for the poll work only */
	struct mutex dbg_lock;		/* debugfs "rpc" */
	char dbg_res[TM1700_CTL_MAX];

	void __iomem *tctl, *tdata;	/* the DSP's receive rings (BAR0) */
	unsigned int tctl_wr, tdata_wr;
	struct mutex tx_lock;

	bool running;
	struct workqueue_struct *wq;
	struct delayed_work poll;
	/* the adaptive polling (the poll work only, but pa_fast_until) */
	unsigned long pa_last;		/* the poll that found the last audio blocks */
	unsigned long pa_fast_until;	/* every poll_ms until then */
	u8 pa_gap[TM_PA_GAPS];		/* the last distances between those polls, in jiffies */
	u8 pa_n, pa_i;
	bool pa_have;
	u64 polls, polls_data;
	struct work_struct bringup;
	wait_queue_head_t rings_wait;

	spinlock_t lock;		/* pending, cookies, tags, log */
	struct list_head pending;
	struct list_head cookies;
	u32 next_tag, next_cookie;

	struct mutex cfg_lock;
	struct list_head cfg;
	struct list_head cfg_miss;	/* asked but unknown (cfg_lock) */
	u32 remmsg_handle, remmsg_cookie;

	struct auxiliary_device *adev;
	struct dentry *dbg;
	struct tm_log log[LOG_LINES];
	unsigned int log_head;
	u64 msgs_tx, msgs_rx, data_tx, data_rx;

	/*
	 * The kobject that emits the audio events of the DSP as uevents
	 * (KOBJ_CHANGE, HDX_TM_EVENT=...).  The hdxd daemon (tools/hdxd)
	 * listens to them with libudev (the "kernel" netlink group) inside its
	 * epoll loop and republishes them as audio.* events [doc 28].
	 */
	struct kobject ev_kobj;
	struct kset *ev_kset;
};

static void tm_ev_kobj_release(struct kobject *kobj)
{
	container_of(kobj, struct tm1700, ev_kobj);
}

static struct kobj_type tm_ev_ktype = {
	.release = tm_ev_kobj_release,
};

/*
 * The kset of the events kobject.  Without one, kobject_uevent() takes the
 * kset of the PCI device (devices_kset), whose filter only lets real
 * struct devices through (dev_uevent_filter, drivers/base/core.c): every
 * HDX_TM_EVENT was silently dropped.  With its own kset and no filter the
 * uevent goes out, still as SUBSYSTEM=devices, which is what hdxd listens
 * to (tools/hdxd/src/hotplug.c, cls_trimedia.c tm_match).
 */
static const char *tm_ev_uevent_name(const struct kobject *kobj)
{
	return "devices";
}

static const struct kset_uevent_ops tm_ev_uevent_ops = {
	.name = tm_ev_uevent_name,
};

/* -------------------------------------------------------------------- */
/* the log of the IPC (debugfs "ipc"): what goes through the rings       */

static void tm_log(struct tm1700 *tm, char dir, const char *msg, size_t len)
{
	struct tm_log *l;
	unsigned long flags;
	size_t i;

	spin_lock_irqsave(&tm->lock, flags);
	l = &tm->log[tm->log_head++ % LOG_LINES];
	l->ns = ktime_get_ns();
	l->dir = dir;
	len = min(len, sizeof(l->text) - 1);
	for (i = 0; i < len && msg[i]; i++)
		l->text[i] = (msg[i] >= 0x20 && msg[i] < 0x7f) ? msg[i] : '.';
	l->text[i] = '\0';
	spin_unlock_irqrestore(&tm->lock, flags);
}

/* -------------------------------------------------------------------- */
/* boot                                                                  */

static void tm_set_ctrl(struct tm1700 *tm, u32 val)
{
	/* the factory stores it unswapped: the DSP reads 0x40000000/0x80000000 */
	iowrite32be(val, tm->regs + TM_CTRL);
}

static int tm_copy_to_sdram(struct tm1700 *tm, u32 off, const void *src, size_t len)
{
	while (len) {
		size_t win = min_t(size_t, len, SZ_1M - (off & (SZ_1M - 1)));
		void __iomem *p = pci_iomap_range(tm->pdev, 0, off, win);

		if (!p)
			return -ENOMEM;
		if (src) {
			memcpy_toio(p, src, win);
			src += win;
		} else {
			memset_io(p, 0, win);
		}
		pci_iounmap(tm->pdev, p);
		off += win;
		len -= win;
		cond_resched();
	}
	return 0;
}

/*
 * The defaults the host answers when the DSP asks for its configuration:
 * "name instance value" lines, made from the factory's choice files
 * (tools/tm1700-config).  Without it every item reads as not set.
 */
static void tm_config_load(struct tm1700 *tm)
{
	const struct firmware *fw;
	const char *p, *end;
	int n = 0;

	if (firmware_request_nowarn(&fw, TM_FW_CONFIG, &tm->pdev->dev)) {
		dev_warn(&tm->pdev->dev, "no %s: the DSP will read its configuration as not set\n",
			 TM_FW_CONFIG);
		return;
	}
	mutex_lock(&tm->cfg_lock);
	for (p = fw->data, end = p + fw->size; p < end; ) {
		const char *eol = memchr(p, '\n', end - p);
		char line[128];
		struct tm_cfg *c;
		size_t len;
		int pos;

		if (!eol)
			eol = end;
		len = min_t(size_t, eol - p, sizeof(line) - 1);
		memcpy(line, p, len);
		line[len] = '\0';
		p = eol + 1;
		if (line[0] == '#' || !line[0])
			continue;
		c = kzalloc(sizeof(*c), GFP_KERNEL);
		if (!c)
			break;
		pos = 0;
		if (sscanf(line, "%31s %d %n", c->name, &c->inst, &pos) != 2 ||
		    !pos || !line[pos]) {
			kfree(c);
			continue;
		}
		/* the value is the rest of the line: it may have blanks */
		strscpy(c->value, strim(line + pos), sizeof(c->value));
		list_add_tail(&c->node, &tm->cfg);
		n++;
	}
	mutex_unlock(&tm->cfg_lock);
	release_firmware(fw);
	dev_info(&tm->pdev->dev, "%d configuration items for the DSP\n", n);
}

static struct tm_cfg *tm_cfg_find(struct tm1700 *tm, const char *name, int inst)
{
	struct tm_cfg *c;

	list_for_each_entry(c, &tm->cfg, node)
		if (c->inst == inst && !strcmp(c->name, name))
			return c;
	return NULL;
}

/* a0.image 3.0.2.1-17007: its size, where it is linked and its table of 2 */
#define TM_A0_SIZE		3477416
#define TM_A0_BASE		0xb8000000u
#define TM_A0_MICAS_NAME	0x2926e9	/* "clink2MaxMicas" */
#define TM_A0_MICAS_ENTRY	0x34ef9c	/* sysCapsT { name, val, instance, fmt } */
#define TM_A0_MICAS		2
#define TM_MAX_MICS		4

/*
 * Write max_mics over the limit of the copy in the SDRAM, with the DSP
 * stopped: the file stays as the factory made it.  Anything that is not
 * exactly the entry that we know leaves the factory limit.
 */
static int tm_patch_max_mics(struct tm1700 *tm, const struct firmware *fw)
{
	static const char name[] = "clink2MaxMicas";
	struct device *dev = &tm->pdev->dev;
	const u8 *e = fw->data + TM_A0_MICAS_ENTRY;
	__le32 val = cpu_to_le32(max_mics);

	if (!max_mics)
		return 0;
	if (max_mics <= TM_A0_MICAS || max_mics > TM_MAX_MICS) {
		dev_warn(dev, "max_mics=%d is not 3 or 4: the factory limit stays\n", max_mics);
		return 0;
	}
	if (fw->size != TM_A0_SIZE ||
	    memcmp(fw->data + TM_A0_MICAS_NAME, name, sizeof(name)) ||
	    get_unaligned_le32(e) != TM_A0_BASE + TM_A0_MICAS_NAME ||
	    get_unaligned_le32(e + 4) != TM_A0_MICAS ||
	    get_unaligned_le32(e + 8) != 0) {
		dev_warn(dev, "max_mics: unknown firmware, the factory limit stays\n");
		return 0;
	}
	dev_info(dev, "up to %d microphone pods (factory: %d)\n", max_mics, TM_A0_MICAS);
	return tm_copy_to_sdram(tm, TM_A0_MICAS_ENTRY + 4, &val, sizeof(val));
}

static int tm1700_load(struct rproc *rproc, const struct firmware *fw)
{
	struct tm1700 *tm = rproc->priv;
	struct pci_dev *pdev = tm->pdev;
	int ret;

	if (fw->size > TM_PPC_INFO)
		return -EINVAL;

	/* avload: stop the DSP, tell it where its SDRAM is, copy, clear */
	tm_set_ctrl(tm, TM_CTRL_STOP);
	iowrite32(tm->sdram_bus, tm->regs + TM_DRAM_BASE);
	iowrite32(tm->sdram_bus + TM_SDRAM_SIZE, tm->regs + TM_DRAM_LIMIT);
	iowrite32(tm->sdram_bus + TM_SDRAM_SIZE - SZ_64K, tm->regs + TM_DRAM_GUARD);
	iowrite32(tm->sdram_bus, tm->regs + TM_DRAM_BASE2);

	ret = tm_copy_to_sdram(tm, 0, fw->data, fw->size);
	if (!ret)
		ret = tm_copy_to_sdram(tm, fw->size, NULL, TM_SDRAM_SIZE - fw->size);
	if (!ret)
		ret = tm_patch_max_mics(tm, fw);
	if (ret)
		return ret;

	if (list_empty(&tm->cfg))
		tm_config_load(tm);

	/* printf ring, mproc_info, Semaphore_struct and the host's rings */
	memset(tm->pbuf, 0, PRINTF_BYTES);
	tm->prd = 0;
	memset(tm->mproc, 0, MPROC_BYTES);
	memset(tm->sem, 0, SEM_BYTES);
	memset(tm->hctl, 0, RB_BYTES(RB_CTL_SIZE));
	memset(tm->hdata, 0, RB_BYTES(RB_DATA_SIZE));
	memset(tm->hfull, 0, RB_BYTES(RB_DATA_SIZE));
	*(__le32 *)(tm->hctl + 0x100) = cpu_to_le32(RB_ENTRIES);
	*(__le32 *)(tm->hctl + 0x104) = cpu_to_le32(RB_CTL_SIZE);
	*(__le32 *)(tm->hctl + 0x10c) = cpu_to_le32(RB_ENTRIES - 1);
	*(__le32 *)(tm->hdata + 0x100) = cpu_to_le32(RB_ENTRIES);
	*(__le32 *)(tm->hdata + 0x104) = cpu_to_le32(RB_DATA_SIZE);
	*(__le32 *)(tm->hdata + 0x10c) = cpu_to_le32(RB_ENTRIES - 1);
	*(__le32 *)(tm->hfull + 0x100) = cpu_to_le32(RB_ENTRIES);
	*(__le32 *)(tm->hfull + 0x104) = cpu_to_le32(RB_DATA_SIZE);
	*(__le32 *)(tm->hfull + 0x10c) = cpu_to_le32(RB_ENTRIES - 1);
	tm->hctl_rd = tm->hdata_rd = tm->hfull_rd = 0;
	tm->tctl_wr = tm->tdata_wr = tm->tfull_wr = 0;
	*(__le32 *)(tm->mproc + MPROC_CTL(0, TM_PROC)) = cpu_to_le32((u32)tm->hctl_dma);
	*(__le32 *)(tm->mproc + MPROC_DATA(0, TM_PROC)) = cpu_to_le32((u32)tm->hdata_dma);
	/*
	 * ipcf_open of ipc.ko publishes the flash file ring at (proc + 0x3c) * 4;
	 * without it the DSP's file requests fail ("ipcDataWrite: NULL RB
	 * address - proc num 1, remote proc num 0") and its AudioSubsys never
	 * answers an ApiReceive.
	 */
	*(__le32 *)(tm->mproc + MPROC_FULL(0, TM_PROC)) = cpu_to_le32((u32)tm->hfull_dma);

	/* ppc_info [re/out/avc-dsp/dsp_ipc.c:211-292, dsp_ipc2.c:34-79] */
	memset_io(tm->ppc_info, 0, TM_PPC_INFO_LEN);
	iowrite32(1, tm->ppc_info + 0x00);			/* IPCVersion */
	iowrite32(hwtype, tm->ppc_info + 0x04);
	iowrite32(TM_PROC, tm->ppc_info + 0x10);		/* ProcessorNum */
	iowrite32(2, tm->ppc_info + 0x18);			/* host + the DSP */
	iowrite32(1, tm->ppc_info + 0x1c);			/* TriMedia count */
	iowrite32((u32)tm->pbuf_dma, tm->ppc_info + 0x28);
	iowrite32(PRINTF_WORDS, tm->ppc_info + 0x2c);
	iowrite32(1, tm->ppc_info + 0x30);			/* startup_flag */
	iowrite32((u32)tm->mproc_dma, tm->ppc_info + 0x34);
	iowrite32((u32)tm->sem_dma, tm->ppc_info + 0x38);
	/* only for the TriMedia, stored unswapped like the factory does */
	iowrite32be(0x2000, tm->ppc_info + 0x3c);
	iowrite32be(0xc0, tm->ppc_info + 0x40);
	iowrite32(0, tm->ppc_info + 0x44);			/* proc 0: host */
	iowrite32(1, tm->ppc_info + 0x48);			/* proc 1: TriMedia */
	iowrite32((u32)tm->sdram_bus, tm->ppc_info + 0x98);
	iowrite32(HOST_MMIO_BASE, tm->ppc_info + 0xe4);
	iowrite32((u32)pci_bus_address(pdev, 1), tm->ppc_info + 0xe8);
	wmb();	/* the data before the length / the doorbell */
	return 0;
}

static void tm_drain_printf(struct tm1700 *tm)
{
	u32 wr = le32_to_cpu(READ_ONCE(tm->pbuf[2]));
	int guard = 64;

	while (tm->prd != wr && guard--) {
		u32 n;
		size_t len;

		if (tm->prd + 4 >= PRINTF_BYTES / 4)
			break;
		n = le32_to_cpu(READ_ONCE(tm->pbuf[tm->prd + 4]));
		if (n == 0) {
			tm->prd = 0;
			tm->pbuf[0] = 0;
			if (wr == 0)
				break;
			continue;
		}
		if (n > 128 || tm->prd + 4 + n > PRINTF_BYTES / 4) {
			tm->prd = wr;
			break;
		}
		len = strnlen((const char *)&tm->pbuf[tm->prd + 5], (n - 1) * 4);
		len = min(len, sizeof(tm->pline) - 1);
		memcpy(tm->pline, &tm->pbuf[tm->prd + 5], len);
		while (len && (tm->pline[len - 1] == '\n' || tm->pline[len - 1] == '\r'))
			len--;
		tm->pline[len] = '\0';
		if (dsp_printk)
			dev_info(&tm->pdev->dev, "dsp: %s\n", tm->pline);
		else
			dev_dbg(&tm->pdev->dev, "dsp: %s\n", tm->pline);
		tm_log(tm, 'P', tm->pline, len);
		tm->prd += n;
		tm->pbuf[0] = cpu_to_le32(tm->prd);
	}
}

static int tm1700_start(struct rproc *rproc)
{
	struct tm1700 *tm = rproc->priv;
	int i;

	tm_set_ctrl(tm, TM_CTRL_RUN);
	/* start_printf: up to 30 s for the handshake [dsp_ipc2.c:83-137] */
	for (i = 0; i < 300; i++) {
		tm_drain_printf(tm);
		if (le32_to_cpu(READ_ONCE(tm->pbuf[1])) == HS_READY)
			break;
		msleep(100);
	}
	if (i == 300) {
		dev_err(&tm->pdev->dev, "no handshake from the TriMedia in 30 s\n");
		tm_set_ctrl(tm, TM_CTRL_STOP);
		return -ETIMEDOUT;
	}
	iowrite32(2, tm->ppc_info + 0x30);		/* host ready */
	tm->pbuf[1] = 0;
	tm->running = true;
	dev_info(&tm->pdev->dev, "TriMedia running (handshake after %d.%d s)\n", i / 10, i % 10);
	queue_delayed_work(tm->wq, &tm->poll, 0);
	schedule_work(&tm->bringup);
	return 0;
}

static void tm_fail_pending(struct tm1700 *tm)
{
	struct tm_pending *p;
	unsigned long flags;

	spin_lock_irqsave(&tm->lock, flags);
	list_for_each_entry(p, &tm->pending, node)
		complete(&p->done);
	spin_unlock_irqrestore(&tm->lock, flags);
}

static void tm_ff_close_all(struct tm1700 *tm)
{
	int i;

	for (i = 0; i < FF_FILES; i++) {
		release_firmware(tm->ff[i].fw);
		tm->ff[i].fw = NULL;
	}
}

static int tm1700_stop(struct rproc *rproc)
{
	struct tm1700 *tm = rproc->priv;

	cancel_work_sync(&tm->bringup);
	if (tm->adev) {
		auxiliary_device_delete(tm->adev);
		auxiliary_device_uninit(tm->adev);
		tm->adev = NULL;
	}
	tm->running = false;
	tm_fail_pending(tm);
	cancel_delayed_work_sync(&tm->poll);
	tm_set_ctrl(tm, TM_CTRL_STOP);
	mutex_lock(&tm->tx_lock);
	if (tm->tctl)
		pci_iounmap(tm->pdev, tm->tctl);
	if (tm->tdata)
		pci_iounmap(tm->pdev, tm->tdata);
	if (tm->tfull)
		pci_iounmap(tm->pdev, tm->tfull);
	tm->tctl = tm->tdata = tm->tfull = NULL;
	mutex_unlock(&tm->tx_lock);
	tm_ff_close_all(tm);
	tm->remmsg_handle = 0;
	return 0;
}

static const struct rproc_ops tm1700_rproc_ops = {
	.load = tm1700_load,
	.start = tm1700_start,
	.stop = tm1700_stop,
};

/* -------------------------------------------------------------------- */
/* transport                                                             */

/* The DSP publishes PCI addresses of its own SDRAM [re/out/ipc.c:1796-1805] */
static void __iomem *tm_map_ring(struct tm1700 *tm, u32 bus, size_t len)
{
	u32 off = bus - (u32)tm->sdram_bus;

	if (bus < (u32)tm->sdram_bus || off > TM_SDRAM_SIZE - len)
		return NULL;
	return pci_iomap_range(tm->pdev, 0, off, len);
}

/*
 * The flash file ring of the DSP (ipcf_write: (proc + 1) * 0xF0 of
 * mproc_info [re/out/ipc.c:1296-1310]).  The DSP publishes it with the
 * others; it is looked up apart so that a firmware without it still works.
 */
static void tm_find_full_ring(struct tm1700 *tm)
{
	void __iomem *r;
	u32 f;

	if (tm->tfull)
		return;
	f = le32_to_cpu(READ_ONCE(*(__le32 *)(tm->mproc + MPROC_FULL(TM_PROC, 0))));
	if (!f)
		return;
	r = tm_map_ring(tm, f, RB_BYTES(RB_DATA_SIZE));
	if (!r) {
		dev_err(&tm->pdev->dev, "bad flash file ring from the DSP (0x%08x)\n", f);
		*(__le32 *)(tm->mproc + MPROC_FULL(TM_PROC, 0)) = 0;
		return;
	}
	mutex_lock(&tm->tx_lock);
	tm->tfull = r;
	mutex_unlock(&tm->tx_lock);
	dev_info(&tm->pdev->dev, "flash file ring up (0x%08x)\n", f);
}

static void tm_find_rings(struct tm1700 *tm)
{
	u32 c, d;

	tm_find_full_ring(tm);
	if (tm->tctl)
		return;
	c = le32_to_cpu(READ_ONCE(*(__le32 *)(tm->mproc + MPROC_CTL(TM_PROC, 0))));
	d = le32_to_cpu(READ_ONCE(*(__le32 *)(tm->mproc + MPROC_DATA(TM_PROC, 0))));
	if (!c || !d)
		return;
	mutex_lock(&tm->tx_lock);
	tm->tdata = tm_map_ring(tm, d, RB_BYTES(RB_DATA_SIZE));
	tm->tctl = tm_map_ring(tm, c, RB_BYTES(RB_CTL_SIZE));
	if (!tm->tctl || !tm->tdata) {
		dev_err(&tm->pdev->dev, "bad rings from the DSP (control 0x%08x, data 0x%08x)\n",
			c, d);
		if (tm->tctl)
			pci_iounmap(tm->pdev, tm->tctl);
		if (tm->tdata)
			pci_iounmap(tm->pdev, tm->tdata);
		tm->tctl = tm->tdata = NULL;
		/* do not look again: it would flood the log */
		*(__le32 *)(tm->mproc + MPROC_CTL(TM_PROC, 0)) = 0;
	} else {
		dev_info(&tm->pdev->dev, "IPC rings up (control 0x%08x, data 0x%08x)\n", c, d);
	}
	mutex_unlock(&tm->tx_lock);
	wake_up_all(&tm->rings_wait);
}

static void tm_doorbell(struct tm1700 *tm)
{
	wmb();	/* the data before the length / the doorbell */
	iowrite32(TM_RING_DOORBELL, tm->regs + TM_DOORBELL);
}

/*
 * Write one message in a ring of the DSP: the data first, the length last
 * [re/out/ipc.c:1749-1889].  The factory does not look whether the slot is
 * free; here a slot the DSP has not read yet is waited for (a bit).
 */
static int tm_ring_write(struct tm1700 *tm, void __iomem *ring, unsigned int *wr,
			 size_t entsize, const void *const *parts,
			 const size_t *lens, int nparts)
{
	void __iomem *slot;
	size_t off = 4;
	int i, tries;

	lockdep_assert_held(&tm->tx_lock);
	slot = ring + RB_HDR + *wr * entsize;
	for (tries = 0; ioread32(slot); tries++) {
		if (tries == 20 || !tm->running)
			return -EBUSY;
		usleep_range(500, 1000);
	}
	for (i = 0; i < nparts; i++) {
		memcpy_toio(slot + off, parts[i], lens[i]);
		off += lens[i];
	}
	wmb();	/* the data before the length / the doorbell */
	iowrite32(off - 4, slot);
	*wr = (*wr + 1) % RB_ENTRIES;
	tm_doorbell(tm);
	return 0;
}

static int tm_send_ctl(struct tm1700 *tm, const char *msg)
{
	size_t len = strlen(msg) + 1;
	const void *parts[1] = { msg };
	int ret;

	if (len > TM1700_CTL_MAX)
		return -EMSGSIZE;
	mutex_lock(&tm->tx_lock);
	ret = tm->tctl ? tm_ring_write(tm, tm->tctl, &tm->tctl_wr, RB_CTL_SIZE,
				       parts, &len, 1) : -ENOTCONN;
	mutex_unlock(&tm->tx_lock);
	if (!ret) {
		tm->msgs_tx++;
		tm_log(tm, '>', msg, len);
	}
	return ret;
}

/* -------------------------------------------------------------------- */
/* the RPC                                                               */

/*
 * Something is expected from the DSP soon (the answer of an RPC, the next
 * request of a conversation it started, the first audio block of a stream
 * just opened): poll every poll_ms for a while, starting now.
 */
static void tm_poll_fast(struct tm1700 *tm, bool now)
{
	WRITE_ONCE(tm->pa_fast_until, jiffies + msecs_to_jiffies(TM_PA_HOLD_MS));
	if (now && poll_adapt && tm->running)
		mod_delayed_work(tm->wq, &tm->poll, max(1UL, msecs_to_jiffies(poll_ms)));
}

static u32 tm_tag(struct tm1700 *tm)
{
	unsigned long flags;
	u32 tag;

	spin_lock_irqsave(&tm->lock, flags);
	tm->next_tag += 0xc0;		/* the factory uses the address of an IORB */
	if (!tm->next_tag)
		tm->next_tag = 0xc0;
	tag = tm->next_tag;
	spin_unlock_irqrestore(&tm->lock, flags);
	return tag;
}

/*
 * ProxyCall: send "<tag> <prio> CALL <func> <handle> <args>" and, if @wait,
 * wait for the RETN with the same tag.  The answer is what the server
 * wrote over the arguments; ProxyCall returns strtoul(answer, 0, 0)
 * [re/out/avc-dhd/framework.c:900-931]: an eErrorT, or a pointer
 * (ProxyAllocMod answers "0x%x").  @val gets that number and @res the text
 * that follows it.  Returns 0 or a negative errno of the transport.
 */
static int tm_vcall(struct tm1700 *tm, int prio, u32 handle, const char *func,
		    u32 *val, char *res, size_t res_len, bool wait,
		    const char *fmt, va_list ap)
{
	struct tm_pending *p = NULL;
	unsigned long flags;
	char *msg, *end;
	u32 tag = tm_tag(tm);
	int n, ret;
	long left;

	msg = kmalloc(TM1700_CTL_MAX, GFP_KERNEL);
	if (!msg)
		return -ENOMEM;
	n = scnprintf(msg, TM1700_CTL_MAX, "%8.8x %1.1d CALL %s %x ", tag, prio, func, handle);
	n += vscnprintf(msg + n, TM1700_CTL_MAX - n, fmt, ap);
	if (n >= TM1700_CTL_MAX - 1) {
		ret = -EMSGSIZE;
		goto out;
	}

	if (wait) {
		p = kzalloc(sizeof(*p), GFP_KERNEL);
		if (!p) {
			ret = -ENOMEM;
			goto out;
		}
		init_completion(&p->done);
		p->tag = tag;
		spin_lock_irqsave(&tm->lock, flags);
		list_add_tail(&p->node, &tm->pending);
		spin_unlock_irqrestore(&tm->lock, flags);
	}

	ret = tm_send_ctl(tm, msg);
	if (!ret)
		tm_poll_fast(tm, wait);
	if (ret || !wait)
		goto unlink;

	left = wait_for_completion_timeout(&p->done, msecs_to_jiffies(rpc_timeout_ms));
	if (!p->answered) {
		dev_warn_ratelimited(&tm->pdev->dev, "%s %x: no answer from the DSP%s\n",
				     func, handle, left ? " (stopped)" : "");
		ret = -ETIMEDOUT;
		goto unlink;
	}
	end = p->res;
	/* strtoul(answer, &end, 0) of ProxyCall: the end is needed, no kstrto*() */
	if (*end == '-')
		*val = -(u32)simple_strtoul(end + 1, &end, 0);
	else
		*val = simple_strtoul(end, &end, 0);
	if (end == p->res)
		*val = (u32)TM1700_EBADPARAM;
	if (res && res_len)
		strscpy(res, skip_spaces(end), res_len);

unlink:
	if (p) {
		spin_lock_irqsave(&tm->lock, flags);
		list_del(&p->node);
		spin_unlock_irqrestore(&tm->lock, flags);
	}
out:
	kfree(p);
	kfree(msg);
	return ret;
}

/**
 * tm1700_call - call a function of a module of the DSP and wait for RETN
 * @tm: the DSP
 * @prio: 0 = run by the task of the module, > 0 = by the data task
 * @handle: the module (the handle the DSP gave in ProxyAllocMod)
 * @func: the name of the function in the proxy table of the module
 * @res: where to leave what follows the error code in the answer, or NULL
 * @res_len: its size
 * @fmt: the arguments, as text
 *
 * Returns the eErrorT of the DSP (0 = kNoError, < 0 an error of Polycom's
 * framework) or a negative errno if the message could not be exchanged.
 * Must not be called from the handlers of the DSP's messages.
 */
int tm1700_call(struct tm1700 *tm, int prio, u32 handle, const char *func,
		char *res, size_t res_len, const char *fmt, ...)
{
	va_list ap;
	u32 val = 0;
	int ret;

	va_start(ap, fmt);
	ret = tm_vcall(tm, prio, handle, func, &val, res, res_len, true, fmt, ap);
	va_end(ap);
	return ret ? ret : (int)val;
}
EXPORT_SYMBOL_GPL(tm1700_call);

/**
 * tm1700_post - call a function of the DSP without waiting for the answer
 *
 * For the handlers of the messages of the DSP, which run in the context
 * that receives the answers and so cannot wait for one.
 */
int tm1700_post(struct tm1700 *tm, int prio, u32 handle, const char *func,
		const char *fmt, ...)
{
	va_list ap;
	u32 val;
	int ret;

	va_start(ap, fmt);
	ret = tm_vcall(tm, prio, handle, func, &val, NULL, 0, false, fmt, ap);
	va_end(ap);
	return ret;
}
EXPORT_SYMBOL_GPL(tm1700_post);

static __printf(5, 6)
int tm_call_val(struct tm1700 *tm, u32 handle, const char *func, u32 *val,
		const char *fmt, ...)
{
	va_list ap;
	int ret;

	va_start(ap, fmt);
	ret = tm_vcall(tm, 0, handle, func, val, NULL, 0, true, fmt, ap);
	va_end(ap);
	return ret;
}

static u32 tm_cookie_alloc(struct tm1700 *tm)
{
	unsigned long flags;
	u32 c;

	spin_lock_irqsave(&tm->lock, flags);
	tm->next_cookie += 0x400;	/* like the address of a ModT of avc */
	c = tm->next_cookie;
	spin_unlock_irqrestore(&tm->lock, flags);
	return c;
}

/**
 * tm1700_new_cookie - a handle of the host for the DSP to call back
 *
 * The DSP addresses the modules of the host by the handle the host gave
 * (ProxyAllocMod, AddOutput): buffers sent to it ("Input") go to @fn.
 */
u32 tm1700_new_cookie(struct tm1700 *tm, tm1700_input_fn fn, void *priv)
{
	struct tm_cookie *c = kzalloc(sizeof(*c), GFP_KERNEL);
	unsigned long flags;

	if (!c)
		return 0;
	c->cookie = tm_cookie_alloc(tm);
	c->input = fn;
	c->priv = priv;
	spin_lock_irqsave(&tm->lock, flags);
	list_add_tail(&c->node, &tm->cookies);
	spin_unlock_irqrestore(&tm->lock, flags);
	return c->cookie;
}
EXPORT_SYMBOL_GPL(tm1700_new_cookie);

void tm1700_del_cookie(struct tm1700 *tm, u32 cookie)
{
	struct tm_cookie *c, *found = NULL;
	unsigned long flags;

	spin_lock_irqsave(&tm->lock, flags);
	list_for_each_entry(c, &tm->cookies, node) {
		if (c->cookie == cookie) {
			list_del(&c->node);
			found = c;
			break;
		}
	}
	spin_unlock_irqrestore(&tm->lock, flags);
	kfree(found);
}
EXPORT_SYMBOL_GPL(tm1700_del_cookie);

void tm1700_set_event_handler(struct tm1700 *tm, u32 cookie,
			      tm1700_event_fn fn, void *priv)
{
	struct tm_cookie *c;
	unsigned long flags;

	spin_lock_irqsave(&tm->lock, flags);
	list_for_each_entry(c, &tm->cookies, node) {
		if (c->cookie == cookie) {
			c->event = fn;
			c->priv = priv;
		}
	}
	spin_unlock_irqrestore(&tm->lock, flags);
}
EXPORT_SYMBOL_GPL(tm1700_set_event_handler);

/**
 * tm1700_set_raw_event_handler - the handler of a BINARY CallCallbacks
 *
 * For the modules whose DSP side packs the callback struct raw instead of
 * printing it (CLink2CallCallbacksProxyClient [re/out/avc-audio/
 * control-map.c:233-271]): the transport hands @fn the funcIndex and the
 * struct as they came, without the text parse of tm1700_set_event_handler.
 */
void tm1700_set_raw_event_handler(struct tm1700 *tm, u32 cookie,
				  tm1700_raw_event_fn fn, void *priv)
{
	struct tm_cookie *c;
	unsigned long flags;

	spin_lock_irqsave(&tm->lock, flags);
	list_for_each_entry(c, &tm->cookies, node) {
		if (c->cookie == cookie) {
			c->raw = fn;
			c->priv = priv;
		}
	}
	spin_unlock_irqrestore(&tm->lock, flags);
}
EXPORT_SYMBOL_GPL(tm1700_set_raw_event_handler);

/**
 * tm1700_mod_create - ModClone() of a module on the DSP
 *
 * "ProxyAllocMod <cookie> <name> <inst>" and "Init <name> <inst> 0"
 * [re/out/avc-dhd/framework.c:1312-1337, 1796-1870].  @cookie, if not 0,
 * is a cookie of tm1700_new_cookie(); otherwise one is made.
 */
int tm1700_mod_create(struct tm1700 *tm, const char *name, int inst,
		      u32 *handle, u32 *cookie)
{
	u32 h = 0;
	int ret;

	if (!*cookie)
		*cookie = tm_cookie_alloc(tm);
	/* ProxyAllocModServer answers "0x%x", the ModT of the DSP or 0 */
	ret = tm_call_val(tm, 0, "ProxyAllocMod", &h, "%x %s %d", *cookie, name, inst);
	if (ret)
		return ret;
	if (!h || h >= 0xffffffcf) {	/* the test of ProxyAllocMod() */
		dev_err(&tm->pdev->dev, "the DSP cannot clone %s[%d] (%d)\n", name, inst, (int)h);
		return -ENODEV;
	}
	*handle = h;
	ret = tm1700_call(tm, 0, h, "Init", NULL, 0, "%s %d %x", name, inst, 0);
	if (ret) {
		dev_err(&tm->pdev->dev, "Init of %s[%d] failed: %d\n", name, inst, ret);
		tm1700_call(tm, 0, h, "ProxyFreeMod", NULL, 0, "%s", "");
		return ret < 0 ? ret : -EIO;
	}
	return 0;
}
EXPORT_SYMBOL_GPL(tm1700_mod_create);

/**
 * tm1700_send_input - a buffer for a channel of the DSP ("Input", mode 1)
 *
 * ProxySendBuf: a 0x40 byte ASCII header "<tag> 1 CALL Input <handle>"
 * padded with blanks, the descriptor (BufT/PacketDescT, big-endian: the
 * DSP swaps it because it comes from the host) and the data from pData
 * on, all inside one slot of the data ring of the DSP
 * [re/out/avc-dhd/framework.c:935-1015, 3100-3160; re/out/ipc.c:1153].
 */
int tm1700_send_input(struct tm1700 *tm, u32 handle, const void *desc,
		      size_t desc_len, const void *data, size_t len)
{
	char hdr[TM1700_INPUT_HDR];
	const void *parts[3] = { hdr, desc, data };
	size_t lens[3] = { sizeof(hdr), desc_len, len };
	int n, ret;

	if (sizeof(hdr) + desc_len + len > TM1700_DATA_MAX)
		return -EMSGSIZE;
	n = scnprintf(hdr, sizeof(hdr), "%8.8x 1 CALL Input %x", tm_tag(tm), handle);
	memset(hdr + n, ' ', sizeof(hdr) - n);
	hdr[sizeof(hdr) - 1] = '\0';

	mutex_lock(&tm->tx_lock);
	ret = tm->tdata ? tm_ring_write(tm, tm->tdata, &tm->tdata_wr, RB_DATA_SIZE,
					parts, lens, 3) : -ENOTCONN;
	mutex_unlock(&tm->tx_lock);
	if (!ret)
		tm->data_tx++;
	return ret;
}
EXPORT_SYMBOL_GPL(tm1700_send_input);

/* -------------------------------------------------------------------- */
/* the configuration the DSP reads from the host                         */

int tm1700_config_get(struct tm1700 *tm, const char *name, int inst,
		      char *value, size_t len)
{
	struct tm_cfg *c;
	int ret = -ENOENT;

	mutex_lock(&tm->cfg_lock);
	c = tm_cfg_find(tm, name, inst);
	if (c) {
		strscpy(value, c->value, len);
		ret = 0;
	}
	mutex_unlock(&tm->cfg_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(tm1700_config_get);

/**
 * tm1700_config_set - change a configuration item and tell the DSP
 *
 * What avc does when a setting changes: the "config <name> <inst> <value>"
 * command runs on the slave processors through remmsg's SendCmd
 * [re/out/avc-audio/config-cmd.c, MsgSendCmd/ConfigCmd], where it updates
 * their copy and fires the callbacks registered on it.
 */
int tm1700_config_set(struct tm1700 *tm, const char *name, int inst,
		      const char *value)
{
	struct tm_cfg *c;
	int ret = 0;

	if (strlen(name) >= sizeof(c->name) || strlen(value) >= sizeof(c->value) ||
	    strpbrk(value, " \t\n"))
		return -EINVAL;
	mutex_lock(&tm->cfg_lock);
	c = tm_cfg_find(tm, name, inst);
	if (!c) {
		c = kzalloc(sizeof(*c), GFP_KERNEL);
		if (!c) {
			mutex_unlock(&tm->cfg_lock);
			return -ENOMEM;
		}
		strscpy(c->name, name, sizeof(c->name));
		c->inst = inst;
		list_add_tail(&c->node, &tm->cfg);
	}
	strscpy(c->value, value, sizeof(c->value));
	mutex_unlock(&tm->cfg_lock);

	if (tm->running && tm->remmsg_handle)
		ret = tm1700_call(tm, 0, tm->remmsg_handle, "SendCmd", NULL, 0,
				  "%x %x config %s %d %s ", 0, 0, name, inst, value);
	return ret < 0 ? ret : 0;
}
EXPORT_SYMBOL_GPL(tm1700_config_set);

/**
 * tm1700_shell - a command of the shell of the DSP ("aprobe ...", "clink2 ...")
 * @tm: the DSP
 * @cmd: the command line
 *
 * Like the host shell of avc does through remmsg: "SendCmd 0 0 <cmd>"
 * [re/out/avc-audio/remmsg-config.c:208-320].  Whatever the command
 * prints goes to the printf of the DSP (debugfs "ipc").  Returns the
 * eErrorT of SendCmd (0: the command exists) or a negative errno.
 */
int tm1700_shell(struct tm1700 *tm, const char *cmd)
{
	if (!tm->running || !tm->remmsg_handle)
		return -ENOTCONN;
	return tm1700_call(tm, 0, tm->remmsg_handle, "SendCmd", NULL, 0, "%x %x %s ", 0, 0, cmd);
}
EXPORT_SYMBOL_GPL(tm1700_shell);

/**
 * tm1700_emit_event - publish an audio event of the DSP as a uevent
 * @tm: the DSP
 * @event: the event name (e.g. "MIC_STATE", "CODEC_STATE", "DTMF", "METER")
 * @fmt: the event payload, printed into the HDX_TM_DATA environment variable
 *
 * Emits a KOBJ_CHANGE uevent carrying HDX_TM_EVENT=<event> and
 * HDX_TM_DATA=<fmt>.  This is the kernel half of the "uevents / udev /
 * epoll" event path the HDX drivers use [doc 28]: the hdxd daemon listens
 * to the "kernel" netlink group with libudev, inside its epoll loop, and
 * republishes these as audio.* events.  Safe to call from the poll work
 * (the CallCallbacks handler); it only touches the kobject and the netlink
 * socket.  Returns 0 or a negative errno.
 */
int tm1700_emit_event(struct tm1700 *tm, const char *event, const char *fmt, ...)
{
	char *envp[3], *data;
	va_list ap;

	/* no fixed buffer: the CLink2 events carry strings and hex dumps */
	va_start(ap, fmt);
	data = kvasprintf(GFP_KERNEL, fmt, ap);
	va_end(ap);

	envp[0] = kasprintf(GFP_KERNEL, "HDX_TM_EVENT=%s", event);
	envp[1] = data ? kasprintf(GFP_KERNEL, "HDX_TM_DATA=%s", data) : NULL;
	kfree(data);
	if (!envp[0] || !envp[1]) {
		kfree(envp[0]);
		kfree(envp[1]);
		return -ENOMEM;
	}
	envp[2] = NULL;

	kobject_uevent_env(&tm->ev_kobj, KOBJ_CHANGE, envp);

	kfree(envp[0]);
	kfree(envp[1]);
	return 0;
}
EXPORT_SYMBOL_GPL(tm1700_emit_event);

/*
 * Remember an item the DSP asked for and the host does not know, for the
 * debugfs "config" file (which items the firmware really reads, doc 33f
 * §11 #3).  Called with cfg_lock held.
 */
static void tm_cfg_note_miss(struct tm1700 *tm, const char *name, int inst)
{
	struct tm_cfg_miss *m;

	list_for_each_entry(m, &tm->cfg_miss, node) {
		if (m->inst == inst && !strcmp(m->name, name)) {
			m->count++;
			return;
		}
	}
	m = kzalloc(sizeof(*m), GFP_KERNEL);
	if (!m)
		return;
	strscpy(m->name, name, sizeof(m->name));
	m->inst = inst;
	m->count = 1;
	list_add_tail(&m->node, &tm->cfg_miss);
}

/*
 * SendCmd from the DSP: RemMsgSendCmdProxyServer + MsgSendCmd of avc.  The
 * slave asks "config <name> <inst>" and waits (3 s) for SendRsp with
 * "config <name> <inst> <value>" [re/out/avc-audio/remmsg-config.c:208-320,
 * 347-400].
 *
 * Every request with a notify function is answered AT ONCE, known or not:
 * for an item the host does not have, avc's ConfigCmd returns the
 * kItemNotFound of ConfigRead and MsgSendCmd hands it to the notify with an
 * empty string (DeferredNotify) [re/out/avc-audio/config-cmd.c:36-44,
 * 254-266, 343-410], so the slave gets "SendRsp -25 <notify> <ud> " and
 * reads the item as empty instead of waiting the 3 s of ConfigStoreReadEx.
 * That covers the ~40 items a0.image registers callbacks for and that have
 * no .choice file (mictype0..9, micversion*, audiosleepmute,
 * rabbiteyestatus, ...: doc 33f §2.3); they are listed in debugfs "config".
 * The same goes for any other shell command the slave sends to the master.
 */
static int tm_serve_sendcmd(struct tm1700 *tm, const char *args, char *res, size_t len)
{
	char cmd[16] = "", name[40] = "", rsp[160] = "";
	u32 notify = 0, ud = 0;
	int inst = 0, n = 0, err = TM1700_ENOTFOUND, nargs;
	struct tm_cfg *c;

	if (sscanf(args, "%x %x %n", &notify, &ud, &n) < 2)
		return scnprintf(res, len, "%d", TM1700_EBADPARAM);
	nargs = sscanf(args + n, "%15s %39s %d", cmd, name, &inst);
	if (!strcmp(cmd, "config") && nargs >= 2) {
		mutex_lock(&tm->cfg_lock);
		c = tm_cfg_find(tm, name, nargs == 3 ? inst : 0);
		if (c) {
			scnprintf(rsp, sizeof(rsp), "config %s %d %s", name, c->inst, c->value);
			err = TM1700_OK;
		} else {
			tm_cfg_note_miss(tm, name, nargs == 3 ? inst : 0);
		}
		mutex_unlock(&tm->cfg_lock);
		dev_dbg(&tm->pdev->dev, "the DSP reads config %s[%d]: %s\n", name, inst,
			err ? "(not set)" : rsp);
	}
	/* the command itself is found: MsgSendCmd answers kNoError */
	if (notify && tm->remmsg_handle)
		tm1700_post(tm, 0, tm->remmsg_handle, "SendRsp", "%d %x %x %s ", err, notify, ud, rsp);
	return scnprintf(res, len, "%d", !strcmp(cmd, "config") ? TM1700_OK : TM1700_ENOTFOUND);
}

/* -------------------------------------------------------------------- */
/* what comes from the DSP                                               */

static struct tm_cookie *tm_cookie_find(struct tm1700 *tm, u32 cookie)
{
	struct tm_cookie *c;

	list_for_each_entry(c, &tm->cookies, node)
		if (c->cookie == cookie)
			return c;
	return NULL;
}

/*
 * A binary CallCallbacks: "CallCallbacks %x " (the host cookie), the NUL of
 * the sprintf padded to a word, the u32 funcIndex and the struct, the
 * words in the byte order of the DSP.  CLink2CallCallbacksProxyClient
 * builds it like this [re/out/avc-audio/control-map.c:259-266] and the
 * server reads the funcIndex at word 1 and the struct from word 2 of what
 * follows the text [control-map.c:300-304]; @p points there.
 */
static void tm_rx_raw_event(tm1700_raw_event_fn fn, void *priv,
			    const u8 *p, size_t len)
{
	if (len < 8)
		return;
	fn(priv, get_unaligned_le32(p + 4), p + 8, len - 8);
}

static void tm_rx_ctl_msg(struct tm1700 *tm, char *msg, size_t len)
{
	char kind[8], func[64], res[160];
	u32 tag, handle;
	int prio, pos = 0;
	struct tm_pending *p;
	struct tm_cookie *c;
	unsigned long flags;
	char *reply;

	if (sscanf(msg, "%x %d %7s %63s %x%n", &tag, &prio, kind, func, &handle, &pos) != 5)
		return;
	if (msg[pos] == ' ')
		pos++;

	if (!strcmp(kind, "RETN")) {
		spin_lock_irqsave(&tm->lock, flags);
		list_for_each_entry(p, &tm->pending, node) {
			if (p->tag == tag) {
				strscpy(p->res, msg + pos, sizeof(p->res));
				p->answered = true;
				complete(&p->done);
				break;
			}
		}
		spin_unlock_irqrestore(&tm->lock, flags);
		return;
	}
	if (strcmp(kind, "CALL"))
		return;

	if (!strcmp(func, "CallCallbacks")) {
		/* events: fire and forget [framework.c:795-805] */
		int a[7] = { 0 };
		tm1700_event_fn fn = NULL;
		tm1700_raw_event_fn raw = NULL;
		void *priv = NULL;

		spin_lock_irqsave(&tm->lock, flags);
		c = tm_cookie_find(tm, handle);
		if (c) {
			fn = c->event;
			raw = c->raw;
			priv = c->priv;
		}
		spin_unlock_irqrestore(&tm->lock, flags);
		if (raw) {
			if (len > pos)
				tm_rx_raw_event(raw, priv, (const u8 *)msg + pos, len - pos);
			return;
		}
		if (!fn || sscanf(msg + pos, "%d %d %d %d %d %d %d", &a[0], &a[1], &a[2],
				  &a[3], &a[4], &a[5], &a[6]) < 2)
			return;
		fn(priv, a[0], &a[1]);
		return;
	}
	if (!strcmp(func, "ProxyReturnBuf"))
		return;			/* mode 2 only; nothing to free in mode 1 */

	/* a request that waits for our answer: the next one comes right after it */
	tm_poll_fast(tm, false);
	if (!strcmp(func, "SendCmd") && handle == tm->remmsg_cookie)
		tm_serve_sendcmd(tm, msg + pos, res, sizeof(res));
	else if (!strcmp(func, "SendRsp") && handle == tm->remmsg_cookie)
		scnprintf(res, sizeof(res), "%d", TM1700_OK);
	else
		scnprintf(res, sizeof(res), "%d", TM1700_ENOTFOUND);

	/* ProxySendReply: RETN, the same tag, the result over the arguments */
	reply = kasprintf(GFP_KERNEL, "%.*s%s", pos, msg, res);
	if (!reply)
		return;
	if (strlen(reply) >= 15)
		memcpy(reply + 11, "RETN", 4);
	tm_send_ctl(tm, reply);
	kfree(reply);
}

static void tm_rx_ctl(struct tm1700 *tm)
{
	char msg[RB_CTL_SIZE];
	int guard = RB_ENTRIES;

	while (guard--) {
		u8 *slot = tm->hctl + RB_HDR + tm->hctl_rd * RB_CTL_SIZE;
		u32 len = le32_to_cpu(READ_ONCE(*(__le32 *)slot));

		if (!len)
			break;
		rmb();	/* the length before the data it guards */
		len = min_t(u32, len, RB_CTL_SIZE - 4);
		memcpy(msg, slot + 4, len);
		msg[len] = '\0';
		WRITE_ONCE(*(__le32 *)slot, 0);
		tm->hctl_rd = (tm->hctl_rd + 1) % RB_ENTRIES;
		*(__le32 *)(tm->hctl + 0x80) = cpu_to_le32(tm->hctl_rd);
		tm->msgs_rx++;
		tm_log(tm, '<', msg, len);
		tm_rx_ctl_msg(tm, msg, len);
	}
}

/*
 * A buffer from a channel of the DSP to one of the host: the same layout
 * as tm1700_send_input(), with the BufT in the order of the DSP (LE).
 */
static void tm_rx_data_msg(struct tm1700 *tm, u8 *m, u32 len)
{
	char func[16];
	u32 tag, handle, pdata, ptr, blen;
	u16 desc_len;
	int prio;
	struct tm_cookie *c;
	tm1700_input_fn fn = NULL;
	void *priv = NULL;
	unsigned long flags;

	if (len < TM1700_INPUT_HDR + 0x40)
		return;
	m[TM1700_INPUT_HDR - 1] = '\0';
	if (sscanf(m, "%x %d CALL %15s %x", &tag, &prio, func, &handle) != 4 ||
	    strcmp(func, "Input")) {
		tm_log(tm, '{', m, strlen(m));
		return;
	}
	/* the Inputs (the tap: 50 a second per flow) only count: data rx */
	desc_len = get_unaligned_le16(m + TM1700_INPUT_HDR + 0x08);
	pdata = get_unaligned_le32(m + TM1700_INPUT_HDR + 0x10);
	ptr = get_unaligned_le32(m + TM1700_INPUT_HDR + 0x18);
	blen = get_unaligned_le32(m + TM1700_INPUT_HDR + 0x1c);
	if (desc_len < 0x40 || TM1700_INPUT_HDR + desc_len > len || ptr < pdata ||
	    TM1700_INPUT_HDR + desc_len + (ptr - pdata) + blen > len)
		return;

	spin_lock_irqsave(&tm->lock, flags);
	c = tm_cookie_find(tm, handle);
	if (c) {
		fn = c->input;
		priv = c->priv;
	}
	spin_unlock_irqrestore(&tm->lock, flags);
	if (fn)
		fn(priv, m + TM1700_INPUT_HDR, desc_len,
		   m + TM1700_INPUT_HDR + desc_len + (ptr - pdata), blen);
}

static void tm_rx_data(struct tm1700 *tm)
{
	int guard = RB_ENTRIES;

	while (guard--) {
		u8 *slot = tm->hdata + RB_HDR + tm->hdata_rd * RB_DATA_SIZE;
		u32 len = le32_to_cpu(READ_ONCE(*(__le32 *)slot));

		if (!len)
			break;
		rmb();	/* the length before the data it guards */
		len = min_t(u32, len, RB_DATA_SIZE - 4);
		tm_rx_data_msg(tm, slot + 4, len);
		WRITE_ONCE(*(__le32 *)slot, 0);
		tm->hdata_rd = (tm->hdata_rd + 1) % RB_ENTRIES;
		*(__le32 *)(tm->hdata + 0x80) = cpu_to_le32(tm->hdata_rd);
		tm->data_rx++;
	}
}

/*
 * The flash file server (avc's FFServer/FFReadHandler@0x10015f80, which
 * keeps 10 reads of 0x1014 bytes queued on /dev/dsp/ipcf1).  A request is
 * little-endian words: op, two words of the DSP that the answer echoes,
 * then
 *   1/2 open "r"/"w":  the path (NUL-terminated) -> handle (0 = failed)
 *   3 read:  handle, size  -> the data (at most 0x1000 bytes; 0 = EOF)
 *   4 write: handle, size, data -> the number of bytes written
 *   5 close: handle        -> nothing
 * The answer is the two echoed words and the result.  Avc serves any
 * file of the host; here only reads are served, from the firmware loader
 * ("polycom/ff" + the path, e.g. polycom/ff/var/log/MicPod_TIP.dat; a
 * relative path is relative to avc's working directory, /polycom/bin: the
 * DSP asks "mica.rbf", the FPGA image it downloads to the mic pods through
 * CLink2, and "micadiag.rbf"), and opening for writing fails: the DSP
 * handles a missing file (for the pods' room model it says "Using the
 * arbitary room model").
 */
static void tm_ff_reply(struct tm1700 *tm, const u8 *req, const void *res, size_t len)
{
	const void *parts[2] = { req + 4, res };
	size_t lens[2] = { 8, len };
	int ret;

	mutex_lock(&tm->tx_lock);
	ret = tm->tfull ? tm_ring_write(tm, tm->tfull, &tm->tfull_wr, RB_DATA_SIZE,
					parts, lens, len ? 2 : 1) : -ENOTCONN;
	mutex_unlock(&tm->tx_lock);
	if (ret)
		dev_warn_ratelimited(&tm->pdev->dev, "cannot answer a file request: %d\n", ret);
}

static void tm_ff_msg(struct tm1700 *tm, const u8 *m, u32 len)
{
	u32 op, h, n, val = 0;
	struct tm_ff_file *f = NULL;
	char path[96], name[128], line[LOG_LEN];
	int i, ret;

	if (len < 12)
		return;
	tm_poll_fast(tm, false);	/* a file is read in many requests, one after the other */
	op = get_unaligned_le32(m);
	h = len >= 16 ? get_unaligned_le32(m + 12) : 0;
	if ((op == FF_READ || op == FF_WRITE || op == FF_CLOSE) && h >= 1 && h <= FF_FILES &&
	    tm->ff[h - 1].fw)
		f = &tm->ff[h - 1];

	switch (op) {
	case FF_OPEN_READ:
	case FF_OPEN_WRITE:
		strscpy(path, m + 12, min_t(size_t, sizeof(path), len - 12 + 1));
		for (i = 0; i < FF_FILES && tm->ff[i].fw; i++)
			;
		ret = -EMFILE;
		if (op == FF_OPEN_READ && i < FF_FILES && path[0] && !strstr(path, "..")) {
			/* a relative path is avc's: mica.rbf is /polycom/bin/mica.rbf */
			snprintf(name, sizeof(name), FF_FW_PREFIX "%s%s", path[0] == '/' ? "" :
				 FF_CWD "/", path);
			ret = request_firmware_direct(&tm->ff[i].fw, name, &tm->pdev->dev);
			if (!ret) {
				tm->ff[i].pos = 0;
				val = i + 1;
			} else {
				tm->ff[i].fw = NULL;
			}
		} else if (op == FF_OPEN_WRITE) {
			ret = -EROFS;
		}
		snprintf(line, sizeof(line), "open %s \"%s\" -> %u (%d)",
			 op == FF_OPEN_READ ? "r" : "w", path, val, ret);
		tm_log(tm, 'F', line, strlen(line));
		dev_info(&tm->pdev->dev, "the DSP opens %s (%s): %s\n", path,
			 op == FF_OPEN_READ ? "r" : "w", val ? "served" : "not available");
		put_unaligned_le32(val, &val);
		tm_ff_reply(tm, m, &val, 4);
		break;
	case FF_READ:
		n = len >= 20 ? min_t(u32, get_unaligned_le32(m + 16), FF_MAX_READ) : 0;
		if (!f)
			n = 0;
		else
			n = min_t(size_t, n, f->fw->size - f->pos);
		if (n) {
			memcpy(tm->ff_buf, f->fw->data + f->pos, n);
			f->pos += n;
		}
		snprintf(line, sizeof(line), "read %u -> %u bytes", h, n);
		tm_log(tm, 'F', line, strlen(line));
		tm_ff_reply(tm, m, tm->ff_buf, n);
		break;
	case FF_WRITE:
		snprintf(line, sizeof(line), "write %u (refused)", h);
		tm_log(tm, 'F', line, strlen(line));
		tm_ff_reply(tm, m, &val, 4);
		break;
	case FF_CLOSE:
		if (f) {
			release_firmware(f->fw);
			f->fw = NULL;
		}
		snprintf(line, sizeof(line), "close %u", h);
		tm_log(tm, 'F', line, strlen(line));
		tm_ff_reply(tm, m, NULL, 0);
		break;
	default:
		snprintf(line, sizeof(line), "unknown file request %u (%u bytes)", op, len);
		tm_log(tm, 'F', line, strlen(line));
	}
}

static void tm_rx_full(struct tm1700 *tm)
{
	int guard = RB_ENTRIES;

	while (guard--) {
		u8 *slot = tm->hfull + RB_HDR + tm->hfull_rd * RB_DATA_SIZE;
		u32 len = le32_to_cpu(READ_ONCE(*(__le32 *)slot));

		if (!len)
			break;
		rmb();	/* the length before the data it guards */
		len = min_t(u32, len, RB_DATA_SIZE - 4);
		tm_ff_msg(tm, slot + 4, len);
		WRITE_ONCE(*(__le32 *)slot, 0);
		tm->hfull_rd = (tm->hfull_rd + 1) % RB_ENTRIES;
		*(__le32 *)(tm->hfull + 0x80) = cpu_to_le32(tm->hfull_rd);
	}
}

/*
 * When to look at the rings again.  The DSP -> host doorbell is not wired
 * up, so the rings are polled; every poll_ms (a tick) that was 250 wakeups
 * of the worker a second, nearly all of them for nothing.  What the DSP
 * sends on its own account, all the time, are the audio blocks of the open
 * capture streams (Input: one burst every 20 ms); everything else is either
 * an answer to something we asked or a conversation that it starts (the
 * configuration, the files of the flash) and events with no hurry.  So:
 *
 *  - fast (every poll_ms, as before): until the rings are found, while an
 *    RPC waits for its answer, and TM_PA_HOLD_MS after an RPC, a request of
 *    the DSP or a file request (the first blocks of a stream that was just
 *    opened are found as early as before);
 *  - audio flowing: after the poll that found blocks, sleep until the
 *    earliest tick where the next ones may be found (the shortest of the
 *    last TM_PA_GAPS distances between such polls) less poll_guard polls,
 *    then every poll_ms until they come.  A block is found at the same tick
 *    as with the fixed period unless the distance shrinks by more than
 *    poll_guard ticks at once; a late poll gives a long distance and then a
 *    short one, which only makes it poll more;
 *  - nothing flowing (TM_PA_LOST_MS without blocks): every poll_idle_ms;
 *    only unsolicited events and the printf of the DSP wait for that.
 */
static unsigned long tm_poll_delay(struct tm1700 *tm, bool got_data)
{
	unsigned long fast = max(1UL, msecs_to_jiffies(poll_ms)), now = jiffies, d;
	unsigned int i, min_gap = 255;
	unsigned long flags;
	bool pending;

	if (got_data) {
		if (tm->pa_have) {
			d = now - tm->pa_last;
			tm->pa_gap[tm->pa_i] = min(d, 255UL);
			tm->pa_i = (tm->pa_i + 1) % TM_PA_GAPS;
			if (tm->pa_n < TM_PA_GAPS)
				tm->pa_n++;
		}
		tm->pa_last = now;
		tm->pa_have = true;
		tm->polls_data++;
	} else if (tm->pa_have && time_after(now, tm->pa_last + msecs_to_jiffies(TM_PA_LOST_MS))) {
		tm->pa_have = false;	/* the streams were closed: learn again with the next */
		tm->pa_n = 0;
		tm->pa_i = 0;
	}
	if (!poll_adapt || !tm->tctl)
		return fast;
	spin_lock_irqsave(&tm->lock, flags);
	pending = !list_empty(&tm->pending);
	spin_unlock_irqrestore(&tm->lock, flags);
	if (pending || time_before(now, READ_ONCE(tm->pa_fast_until)))
		return fast;
	if (!tm->pa_have)
		return max(fast, msecs_to_jiffies(poll_idle_ms));
	if (!got_data || tm->pa_n < TM_PA_GAPS)
		return fast;		/* the blocks are due, or the rhythm is not known yet */
	for (i = 0; i < TM_PA_GAPS; i++)
		min_gap = min_t(unsigned int, min_gap, tm->pa_gap[i]);
	d = (unsigned long)poll_guard * fast;
	return min_gap > d + fast ? min_gap - d : fast;
}

/* The DSP -> host doorbell (message unit) is not wired up: poll. */
static void tm_poll(struct work_struct *w)
{
	struct tm1700 *tm = container_of(to_delayed_work(w), struct tm1700, poll);
	u64 data;

	if (!tm->running)
		return;
	data = tm->data_rx;
	tm->polls++;
	tm_drain_printf(tm);
	tm_find_rings(tm);
	tm_rx_ctl(tm);
	tm_rx_data(tm);
	tm_rx_full(tm);
	queue_delayed_work(tm->wq, &tm->poll, tm_poll_delay(tm, tm->data_rx != data));
}

/* -------------------------------------------------------------------- */
/* bring-up: remmsg, then the function drivers                           */

static void tm_adev_release(struct device *dev)
{
	kfree(to_auxiliary_dev(dev));
}

static void tm_bringup(struct work_struct *w)
{
	struct tm1700 *tm = container_of(w, struct tm1700, bringup);
	struct auxiliary_device *adev;
	u32 h;
	int ret;

	if (!wait_event_timeout(tm->rings_wait, tm->tctl || !tm->running, 10 * HZ) ||
	    !tm->running) {
		dev_err(&tm->pdev->dev, "the TriMedia did not publish its IPC rings\n");
		return;
	}
	/* RemMsgInit: the host clones "remmsg" on every slave processor */
	tm->remmsg_cookie = tm_cookie_alloc(tm);
	ret = tm1700_mod_create(tm, "remmsg", TM_PROC, &h, &tm->remmsg_cookie);
	if (ret) {
		dev_err(&tm->pdev->dev, "cannot create remmsg on the DSP: %d\n", ret);
		return;
	}
	tm->remmsg_handle = h;

	adev = kzalloc(sizeof(*adev), GFP_KERNEL);
	if (!adev)
		return;
	adev->name = "audio";
	adev->id = pci_dev_id(tm->pdev);
	adev->dev.parent = &tm->pdev->dev;
	adev->dev.release = tm_adev_release;
	if (auxiliary_device_init(adev)) {
		kfree(adev);
		return;
	}
	if (auxiliary_device_add(adev)) {
		auxiliary_device_uninit(adev);
		return;
	}
	tm->adev = adev;
}

struct tm1700 *tm1700_get(struct device *aux_dev)
{
	return dev_get_drvdata(aux_dev->parent);
}
EXPORT_SYMBOL_GPL(tm1700_get);

/* -------------------------------------------------------------------- */
/* debugfs: the IPC log (ring sniffer from the host side) and the trace  */

static int tm_ipc_show(struct seq_file *s, void *unused)
{
	struct tm1700 *tm = s->private;
	unsigned int i, head;

	seq_printf(s, "# running=%d rings=%d ctl tx=%llu rx=%llu data tx=%llu rx=%llu remmsg=%x polls=%llu polls_data=%llu\n",
		   tm->running, !!tm->tctl, tm->msgs_tx, tm->msgs_rx, tm->data_tx, tm->data_rx,
		   tm->remmsg_handle, tm->polls, tm->polls_data);
	head = READ_ONCE(tm->log_head);
	for (i = head > LOG_LINES ? head - LOG_LINES : 0; i < head; i++) {
		struct tm_log *l = &tm->log[i % LOG_LINES];
		u64 sec = l->ns;
		u32 ns = do_div(sec, NSEC_PER_SEC);

		seq_printf(s, "%llu.%06lu %c %s\n", sec, ns / NSEC_PER_USEC, l->dir, l->text);
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(tm_ipc);

/* the configuration the host answers, and what the DSP asked and was not there */
static int tm_config_show(struct seq_file *s, void *unused)
{
	struct tm1700 *tm = s->private;
	struct tm_cfg_miss *m;
	struct tm_cfg *c;

	mutex_lock(&tm->cfg_lock);
	list_for_each_entry(c, &tm->cfg, node)
		seq_printf(s, "%s %d %s\n", c->name, c->inst, c->value);
	list_for_each_entry(m, &tm->cfg_miss, node)
		seq_printf(s, "# asked, unknown (answered %d at once): %s %d x%u\n",
			   TM1700_ENOTFOUND, m->name, m->inst, m->count);
	mutex_unlock(&tm->cfg_lock);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(tm_config);

/* TMTraceDump of avc: the trace ring of the DSP [re/out/avc-audio/wavplayer.c:537] */
static int tm_trace_show(struct seq_file *s, void *unused)
{
	struct tm1700 *tm = s->private;
	u32 wr = ioread32(tm->ppc_info + 0x1410);
	int i;

	seq_printf(s, "# write pointer %u\n", wr);
	for (i = 0; i < TM_TRACE_LEN / 4; i++)
		seq_printf(s, "%08x%c", ioread32(tm->ppc_info + (TM_TRACE - TM_PPC_INFO) + i * 4),
			   (i % 8 == 7) ? '\n' : ' ');
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(tm_trace);

/* mproc_info as the host sees it: who published which ring */
static int tm_mproc_show(struct seq_file *s, void *unused)
{
	struct tm1700 *tm = s->private;
	int i;

	for (i = 0; i < 0x200; i += 4) {
		u32 v = le32_to_cpu(READ_ONCE(*(__le32 *)(tm->mproc + i)));

		if (v)
			seq_printf(s, "%03x: %08x\n", i, v);
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(tm_mproc);

/*
 * debugfs "rpc": a raw RPC for debugging, "<handle> <func> [<args>]"
 * (handle in hex, 0 for ProxyAllocMod); reading it gives the last answer.
 */
static __printf(7, 8)
int tm_dbg_call(struct tm1700 *tm, u32 handle, const char *func, u32 *val,
		char *res, size_t res_len, const char *fmt, ...)
{
	va_list ap;
	int ret;

	va_start(ap, fmt);
	ret = tm_vcall(tm, 0, handle, func, val, res, res_len, true, fmt, ap);
	va_end(ap);
	return ret;
}

static ssize_t tm_rpc_write(struct file *file, const char __user *ubuf, size_t len,
			    loff_t *ppos)
{
	struct tm1700 *tm = file->private_data;
	char func[48], *buf, *res;
	u32 handle, val = 0;
	int n = 0, ret;

	if (len >= TM1700_CTL_MAX - 32)
		return -EINVAL;
	buf = memdup_user_nul(ubuf, len);
	if (IS_ERR(buf))
		return PTR_ERR(buf);
	strim(buf);
	res = kzalloc(TM1700_CTL_MAX, GFP_KERNEL);
	if (!res || sscanf(buf, "%x %47s %n", &handle, func, &n) < 2) {
		ret = res ? -EINVAL : -ENOMEM;
		goto out;
	}
	ret = tm_dbg_call(tm, handle, func, &val, res, TM1700_CTL_MAX, "%s", n ? buf + n : "");
	mutex_lock(&tm->dbg_lock);
	if (ret)
		scnprintf(tm->dbg_res, sizeof(tm->dbg_res), "error %d", ret);
	else
		scnprintf(tm->dbg_res, sizeof(tm->dbg_res), "0x%x %s", val, res);
	mutex_unlock(&tm->dbg_lock);
	ret = len;
out:
	kfree(res);
	kfree(buf);
	return ret;
}

static ssize_t tm_rpc_read(struct file *file, char __user *ubuf, size_t len, loff_t *ppos)
{
	struct tm1700 *tm = file->private_data;
	char buf[TM1700_CTL_MAX + 2];
	int n;

	mutex_lock(&tm->dbg_lock);
	n = scnprintf(buf, sizeof(buf), "%s\n", tm->dbg_res);
	mutex_unlock(&tm->dbg_lock);
	return simple_read_from_buffer(ubuf, len, ppos, buf, n);
}

static const struct file_operations tm_rpc_fops = {
	.open = simple_open,
	.read = tm_rpc_read,
	.write = tm_rpc_write,
	.llseek = default_llseek,
};

/* -------------------------------------------------------------------- */

static int tm1700_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
	struct device *dev = &pdev->dev;
	struct rproc *rproc;
	struct tm1700 *tm;
	int ret;

	if (pci_resource_len(pdev, 0) < TM_SDRAM_SIZE ||
	    pci_resource_len(pdev, 1) < TM_MMIO_REGS + SZ_4K)
		return -ENODEV;

	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;
	pci_set_master(pdev);

	rproc = devm_rproc_alloc(dev, "tm1700", &tm1700_rproc_ops, TM_FW, sizeof(*tm));
	if (!rproc)
		return -ENOMEM;
	rproc->auto_boot = auto_boot;

	tm = rproc->priv;
	tm->pdev = pdev;
	tm->rproc = rproc;
	tm->sdram_bus = pci_bus_address(pdev, 0);
	tm->next_cookie = 0x10b00000;
	mutex_init(&tm->tx_lock);
	mutex_init(&tm->cfg_lock);
	mutex_init(&tm->dbg_lock);
	spin_lock_init(&tm->lock);
	INIT_LIST_HEAD(&tm->pending);
	INIT_LIST_HEAD(&tm->cookies);
	INIT_LIST_HEAD(&tm->cfg);
	INIT_LIST_HEAD(&tm->cfg_miss);
	init_waitqueue_head(&tm->rings_wait);
	INIT_DELAYED_WORK(&tm->poll, tm_poll);
	INIT_WORK(&tm->bringup, tm_bringup);

	tm->regs = pcim_iomap_range(pdev, 1, TM_MMIO_REGS, SZ_4K);
	tm->ppc_info = pcim_iomap_range(pdev, 0, TM_PPC_INFO, TM_PPC_INFO_LEN);
	if (IS_ERR(tm->regs) || IS_ERR(tm->ppc_info))
		return -ENOMEM;

	hdx_dsp_dma_attach(dev, "tm1700");

	/* the TriMedia reaches host RAM 1:1 through the PCI */
	tm->pbuf = dmam_alloc_coherent(dev, PRINTF_BYTES, &tm->pbuf_dma, GFP_KERNEL);
	tm->mproc = dmam_alloc_coherent(dev, MPROC_BYTES, &tm->mproc_dma, GFP_KERNEL);
	tm->sem = dmam_alloc_coherent(dev, SEM_BYTES, &tm->sem_dma, GFP_KERNEL);
	tm->hctl = dmam_alloc_coherent(dev, RB_BYTES(RB_CTL_SIZE), &tm->hctl_dma, GFP_KERNEL);
	tm->hdata = dmam_alloc_coherent(dev, RB_BYTES(RB_DATA_SIZE), &tm->hdata_dma, GFP_KERNEL);
	tm->hfull = dmam_alloc_coherent(dev, RB_BYTES(RB_DATA_SIZE), &tm->hfull_dma, GFP_KERNEL);
	tm->ff_buf = devm_kmalloc(dev, FF_MAX_READ, GFP_KERNEL);
	if (!tm->pbuf || !tm->mproc || !tm->sem || !tm->hctl || !tm->hdata || !tm->hfull ||
	    !tm->ff_buf)
		return -ENOMEM;

	tm->wq = alloc_ordered_workqueue("tm1700", WQ_HIGHPRI | WQ_MEM_RECLAIM);
	if (!tm->wq)
		return -ENOMEM;

	pci_set_drvdata(pdev, tm);

	/* the kobject that emits the audio events as uevents (doc 28) */
	tm->ev_kset = kset_create_and_add("tm1700_kset", &tm_ev_uevent_ops,
					  &pdev->dev.kobj);
	kobject_init(&tm->ev_kobj, &tm_ev_ktype);
	tm->ev_kobj.kset = tm->ev_kset;
	if (!tm->ev_kset || kobject_add(&tm->ev_kobj, &pdev->dev.kobj, "tm1700_events"))
		dev_warn(dev, "could not add the events kobject\n");

	tm->dbg = debugfs_create_dir(dev_name(dev), NULL);
	debugfs_create_file("ipc", 0400, tm->dbg, tm, &tm_ipc_fops);
	debugfs_create_file("trace", 0400, tm->dbg, tm, &tm_trace_fops);
	debugfs_create_file("config", 0400, tm->dbg, tm, &tm_config_fops);
	debugfs_create_file("mproc", 0400, tm->dbg, tm, &tm_mproc_fops);
	debugfs_create_file("rpc", 0600, tm->dbg, tm, &tm_rpc_fops);

	ret = devm_rproc_add(dev, rproc);
	if (ret) {
		debugfs_remove_recursive(tm->dbg);
		destroy_workqueue(tm->wq);
	}
	return ret;
}

static void tm1700_remove(struct pci_dev *pdev)
{
	struct tm1700 *tm = pci_get_drvdata(pdev);
	struct tm_cookie *c, *ct;
	struct tm_cfg *f, *ft;
	struct tm_cfg_miss *m, *mt;

	/* devm_rproc_add() undoes itself after this: stop the DSP now */
	if (tm->rproc->state == RPROC_RUNNING)
		rproc_shutdown(tm->rproc);
	kobject_put(&tm->ev_kobj);
	kset_unregister(tm->ev_kset);
	debugfs_remove_recursive(tm->dbg);
	destroy_workqueue(tm->wq);
	list_for_each_entry_safe(c, ct, &tm->cookies, node)
		kfree(c);
	list_for_each_entry_safe(f, ft, &tm->cfg, node)
		kfree(f);
	list_for_each_entry_safe(m, mt, &tm->cfg_miss, node)
		kfree(m);
}

static const struct pci_device_id tm1700_ids[] = {
	{ PCI_DEVICE(PCI_VENDOR_ID_PHILIPS, 0x5406) },	/* TriMedia TM1700 */
	{ }
};
MODULE_DEVICE_TABLE(pci, tm1700_ids);

static struct pci_driver tm1700_driver = {
	.name = "tm1700_rproc",
	.id_table = tm1700_ids,
	.probe = tm1700_probe,
	.remove = tm1700_remove,
};
module_pci_driver(tm1700_driver);

MODULE_FIRMWARE(TM_FW);
MODULE_FIRMWARE(TM_FW_CONFIG);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("TriMedia TM1700 audio DSP remote processor driver for the Polycom HDX");
