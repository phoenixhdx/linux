// SPDX-License-Identifier: GPL-2.0
/*
 * Remote processor driver for the TI TMS320DM642 video DSPs (PCI 104c:9065)
 * of the Polycom HDX, with Polycom's firmware (v0.image).
 *
 * The PCI side (the BARs, the EMIF configuration of the factory, the reset,
 * the release and the interrupt) is the ti_dm642_link driver; this one is a
 * client of it, like its compatibility layer, so both stay loaded.
 *
 * Boot, as the avload of the factory avc does it (doc 16 §3, doc 23 §9):
 *   1. warm reset + the EMIF of the board (ti_dm642_link_configure);
 *   2. the sections of the COFF (TI C6000, version 0xC2) with raw data and
 *      none of the DSECT/NOLOAD/COPY/BSS flags, through the 4 MiB window of
 *      BAR0 that the DSPP register points at (vload_program_coff);
 *   3. ppc_info at 0x87FF0000 of the DSP (DSPP = 0x21F, SDRAM + 0x3F0000),
 *      the same layout as for the DM6467 (dm6467_rproc): this DM642 is
 *      processor 1 of 2, type 2;
 *   4. HDCR = DSPINT (vfrob_run), and the printf handshake 0x04050504 ->
 *      0x01020201, then startup_flag = 2.
 *
 * Polycom's IPC with a DM642 (ipc.ko, type 2): the DSP publishes its rings
 * in mproc_info with addresses of its own memory; the host writes them
 * through BAR0 after pointing DSPP at the page (addr >> 22), and rings the
 * doorbell with HDCR = DSPINT.  The DSP writes the host's rings and the
 * printf ring with its PCI master.  The rings and the text RPC are those of
 * the DM6467, so /dev/dm642ipcN has the API of /dev/dhdN (dm6467_rproc):
 * write() one control message, read()/poll() the next one, and
 * DHD_IOC_INPUT for a data buffer ("mode 2", into the DSP's memory).
 *
 * The DSP -> host doorbell is not used: the rings are polled (as with the
 * DM6467); the interrupt of the DSP (RSTSRC.INTREQ) is acknowledged by
 * ti_dm642_link.
 *
 * See docs/hdx-fisico/diseno-drivers/16, 23 and 34 of the HDX project.
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/fs.h>
#include <linux/io.h>
#include <linux/ioctl.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/pci.h>
#include <linux/poll.h>
#include <linux/remoteproc.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <linux/remoteproc/hdx-dsp-dma.h>
#include <linux/remoteproc/dm642.h>

#include "../media/platform/ti/ti_dm642_link.h"

static int hwtype = 21;		/* kChurchill (HDX 7000) */
module_param(hwtype, int, 0444);
MODULE_PARM_DESC(hwtype, "hardware type written in ppc_info (21 = HDX 7000)");

static bool auto_boot;
module_param(auto_boot, bool, 0444);
MODULE_PARM_DESC(auto_boot, "boot the DM642s as soon as their firmware is available");

static bool dsp_log;
module_param(dsp_log, bool, 0644);
MODULE_PARM_DESC(dsp_log, "print the printf of the DSP in the kernel log (default: dev_dbg)");

/*
 * El sondeo en reposo.  El anillo de printf y el de control están en la RAM
 * del host y el DSP no avisa (ver arriba), así que se miran cada 20 ms.  Sin
 * nadie con /dev/dm642ipcN abierto y sin que el DSP haya escrito nada en
 * idle_hold_ms, alcanza con mirar cada idle_poll_ms: lo único que se atrasa
 * es la primera línea de su printf.  Con un cliente, o mientras el DSP
 * escribe, todo sigue como antes.
 */
static unsigned int idle_poll_ms = 200;
module_param(idle_poll_ms, uint, 0644);
MODULE_PARM_DESC(idle_poll_ms, "sin clientes y con el DSP callado, cada cuánto se miran sus anillos, en ms (0: siempre cada 20 ms, como antes)");

static unsigned int idle_hold_ms = 500;
module_param(idle_hold_ms, uint, 0644);
MODULE_PARM_DESC(idle_hold_ms, "después de un mensaje o un printf del DSP, cuánto se sigue mirando cada 20 ms, en ms");

#define DSP_FW			"polycom/v0.image"

#define DSP_PAGE_SHIFT		22		/* the BAR0 window: 4 MiB */
#define DSP_PAGE_SIZE		BIT(DSP_PAGE_SHIFT)
#define DSP_PPC_INFO		0x87FF0000u	/* SDRAM + 0x3F0000 of page 0x21F */
#define DSP_PPC_INFO_LEN	0x200
#define DSP_SRAM_END		0x00040000u	/* the internal RAM */
#define DSP_SDRAM		0x80000000u	/* the SDRAM (CE0, 128 MiB) */
#define DSP_SDRAM_END		0x88000000u

#define PRINTF_BYTES		0x8000
#define PRINTF_WORDS		((0x7fbc - 0x14) / 4)
#define HS_HELLO		0x04050504
#define HS_READY		0x01020201
#define HOST_MMIO_BASE		0x30000000

#define MPROC_BYTES		0x1310
#define SEM_BYTES		0x65E0
#define DSP_PROC		1		/* its ProcessorNum; host = 0 */
#define DSP_TYPE		2		/* DM642 in the table of ipc.ko */

#define RB_HDR			0x180
#define RB_ENTRIES		64
#define RB_CTL_SIZE		0x200
#define RB_DATA_SIZE		0x1400
#define RB_BYTES(sz)		(RB_HDR + RB_ENTRIES * (sz))
#define MPROC_CTL(p, q)		(0x50 + (p) * 0xF0 + (q) * 4)
#define MPROC_DATA(p, q)	(0xA0 + (p) * 0xF0 + (q) * 4)

#define RXQ_LEN			64

/* COFF of TI (SPRAAO8: "Common Object File Format") */
#define COFF_VERSION		0xC2
#define COFF_MAGIC_C6000	0x0099
#define COFF_FHDR		22
#define COFF_SHDR		48
#define COFF_NOLOAD_FLAGS	0x93		/* DSECT | NOLOAD | COPY | BSS */

struct dm642_client {
	struct list_head node;
	struct dm642 *d;
	char rxq[RXQ_LEN][RB_CTL_SIZE];
	u16 rxlen[RXQ_LEN];
	unsigned int head, tail;
};

/* the same ioctl as /dev/dhdN (tools/dhd-boot/dhdlib.c) */
struct dhd_input {
	__u32 phys;		/* address in the DSP */
	__u32 len;
	__u64 data;		/* user pointer */
};

#define DHD_IOC_INPUT	_IOW('D', 1, struct dhd_input)

struct dm642 {
	struct ti_dm642_link *ln;
	struct rproc *rproc;
	int idx;

	struct mutex win_lock;		/* the BAR0 window (DSPP) */

	__le32 *pbuf;			/* printf ring (host RAM) */
	dma_addr_t pbuf_dma;
	u32 prd;
	void *mproc, *sem;
	dma_addr_t mproc_dma, sem_dma;
	u8 *hctl, *hdata;		/* the host's receive rings */
	dma_addr_t hctl_dma, hdata_dma;
	unsigned int hctl_rd;

	u32 dctl, ddata;		/* the DSP's receive rings (DSP addresses) */
	unsigned int dctl_wr, ddata_wr;
	struct mutex tx_lock;		/* the DSP's rings and their write indexes */

	bool running;
	struct delayed_work work;
	unsigned long active;		/* jiffies de lo último que escribió el DSP */

	struct list_head clients;
	spinlock_t rxq_lock;		/* the clients and their queues */
	wait_queue_head_t rxq_wait;
	struct miscdevice misc;
	char name[16];
};

static struct dm642 *dm642_devs[TI_DM642_LINK_MAX_INSTANCES];
static DEFINE_MUTEX(dm642_devs_lock);

/* -------------------------------------------------------------------- */
/* the memory of the DSP through the BAR0 window                         */

static bool dsp_range_ok(u32 addr, size_t len)
{
	u64 end = (u64)addr + len;

	return (end <= DSP_SRAM_END) || (addr >= DSP_SDRAM && end <= DSP_SDRAM_END);
}

static int dsp_copy(struct dm642 *d, u32 addr, void *buf, size_t len, bool to_dsp)
{
	if (!dsp_range_ok(addr, len))
		return -EINVAL;
	mutex_lock(&d->win_lock);
	while (len) {
		u32 off = addr & (DSP_PAGE_SIZE - 1);
		size_t n = min_t(size_t, len, DSP_PAGE_SIZE - off);

		ti_dm642_link_set_page(d->ln, addr >> DSP_PAGE_SHIFT);
		if (to_dsp)
			memcpy_toio(d->ln->dspmem + off, buf, n);
		else
			memcpy_fromio(buf, d->ln->dspmem + off, n);
		addr += n;
		buf += n;
		len -= n;
	}
	wmb();		/* the window's writes before the next DSPP */
	mutex_unlock(&d->win_lock);
	return 0;
}

static int dsp_write(struct dm642 *d, u32 addr, const void *buf, size_t len)
{
	return dsp_copy(d, addr, (void *)buf, len, true);
}

static void dsp_wr32(struct dm642 *d, u32 addr, u32 v)
{
	__le32 le = cpu_to_le32(v);

	dsp_write(d, addr, &le, 4);
}

static int dsp_zero(struct dm642 *d, u32 addr, size_t len)
{
	if (!dsp_range_ok(addr, len))
		return -EINVAL;
	mutex_lock(&d->win_lock);
	while (len) {
		u32 off = addr & (DSP_PAGE_SIZE - 1);
		size_t n = min_t(size_t, len, DSP_PAGE_SIZE - off);

		ti_dm642_link_set_page(d->ln, addr >> DSP_PAGE_SHIFT);
		memset_io(d->ln->dspmem + off, 0, n);
		addr += n;
		len -= n;
	}
	mutex_unlock(&d->win_lock);
	return 0;
}

/*
 * For other drivers of the same DSP (the camera, hdx-dm642-cam): its
 * remoteproc and the memory of the DSP through the window, under the same
 * lock as the rest of this driver.
 */
struct rproc *dm642_rproc_get(int idx)
{
	struct rproc *r = NULL;

	mutex_lock(&dm642_devs_lock);
	if (idx >= 0 && idx < TI_DM642_LINK_MAX_INSTANCES && dm642_devs[idx]) {
		r = dm642_devs[idx]->rproc;
		get_device(&r->dev);
	}
	mutex_unlock(&dm642_devs_lock);
	return r;
}
EXPORT_SYMBOL_GPL(dm642_rproc_get);

void dm642_rproc_put(struct rproc *r)
{
	if (r)
		put_device(&r->dev);
}
EXPORT_SYMBOL_GPL(dm642_rproc_put);

int dm642_rproc_mem_read(struct rproc *r, u32 addr, void *buf, size_t len)
{
	return dsp_copy(r->priv, addr, buf, len, false);
}
EXPORT_SYMBOL_GPL(dm642_rproc_mem_read);

int dm642_rproc_mem_write(struct rproc *r, u32 addr, const void *buf, size_t len)
{
	return dsp_write(r->priv, addr, buf, len);
}
EXPORT_SYMBOL_GPL(dm642_rproc_mem_write);

struct ti_dm642_link *dm642_rproc_link(struct rproc *r)
{
	return ((struct dm642 *)r->priv)->ln;
}
EXPORT_SYMBOL_GPL(dm642_rproc_link);

/* -------------------------------------------------------------------- */
/* boot                                                                  */

/* vload_program_coff of the factory: the loadable sections, 4 KiB at a time */
static int dm642_load_coff(struct dm642 *d, const struct firmware *fw)
{
	struct device *dev = &d->ln->pdev->dev;
	const u8 *p = fw->data;
	unsigned int ns, opt, i, loaded = 0;

	if (fw->size < COFF_FHDR || get_unaligned_le16(p) != COFF_VERSION ||
	    get_unaligned_le16(p + 20) != COFF_MAGIC_C6000) {
		dev_err(dev, "%s: not a TI C6000 COFF\n", DSP_FW);
		return -EINVAL;
	}
	ns = get_unaligned_le16(p + 2);
	opt = get_unaligned_le16(p + 16);
	if (COFF_FHDR + opt + (size_t)ns * COFF_SHDR > fw->size)
		return -EINVAL;

	for (i = 0; i < ns; i++) {
		const u8 *sh = p + COFF_FHDR + opt + i * COFF_SHDR;
		u32 paddr = get_unaligned_le32(sh + 8);
		u32 size = get_unaligned_le32(sh + 16);
		u32 raw = get_unaligned_le32(sh + 20);
		u32 flags = get_unaligned_le32(sh + 40);
		size_t off;
		int ret;

		if (!raw || !size || (flags & COFF_NOLOAD_FLAGS))
			continue;
		if ((u64)raw + size > fw->size) {
			dev_err(dev, "%s: section %u out of the file\n", DSP_FW, i);
			return -EINVAL;
		}
		for (off = 0; off < size; off += SZ_4K) {
			ret = dsp_write(d, paddr + off, p + raw + off,
					min_t(size_t, SZ_4K, size - off));
			if (ret) {
				dev_err(dev, "%s: section %u at 0x%08x: %d\n", DSP_FW, i,
					paddr, ret);
				return ret;
			}
			cond_resched();
		}
		loaded += size;
	}
	dev_info(dev, "dm642.%d: %u bytes of %s loaded\n", d->idx, loaded, DSP_FW);
	return 0;
}

static int dm642_load(struct rproc *rproc, const struct firmware *fw)
{
	struct dm642 *d = rproc->priv;
	u32 ppc = DSP_PPC_INFO;
	int ret;

	d->running = false;
	cancel_delayed_work_sync(&d->work);
	ti_dm642_link_configure(d->ln);		/* warm reset + EMIF */

	ret = dm642_load_coff(d, fw);
	if (ret)
		return ret;

	/* printf ring, mproc_info, Semaphore_struct and the host's rings */
	memset(d->pbuf, 0, PRINTF_BYTES);
	d->pbuf[1] = cpu_to_le32(HS_HELLO);
	d->prd = 0;
	memset(d->mproc, 0, MPROC_BYTES);
	memset(d->sem, 0, SEM_BYTES);
	memset(d->hctl, 0, RB_BYTES(RB_CTL_SIZE));
	memset(d->hdata, 0, RB_BYTES(RB_DATA_SIZE));
	d->hctl_rd = 0;
	d->dctl = 0;
	d->ddata = 0;
	d->dctl_wr = 0;
	d->ddata_wr = 0;
	*(__le32 *)(d->mproc + MPROC_CTL(0, DSP_PROC)) = cpu_to_le32((u32)d->hctl_dma);
	*(__le32 *)(d->mproc + MPROC_DATA(0, DSP_PROC)) = cpu_to_le32((u32)d->hdata_dma);

	/* ppc_info, as avload writes it (re/out/avc-dsp/dsp_ipc.c:240-292) */
	dsp_zero(d, ppc, DSP_PPC_INFO_LEN);
	dsp_wr32(d, ppc + 0x00, 1);				/* IPCVersion */
	dsp_wr32(d, ppc + 0x04, hwtype);
	dsp_wr32(d, ppc + 0x10, DSP_PROC);			/* ProcessorNum */
	dsp_wr32(d, ppc + 0x18, 2);				/* host + this one */
	dsp_wr32(d, ppc + 0x20, 1);				/* TI processors */
	dsp_wr32(d, ppc + 0x28, (u32)d->pbuf_dma);
	dsp_wr32(d, ppc + 0x2c, PRINTF_WORDS);
	dsp_wr32(d, ppc + 0x30, 1);				/* startup_flag */
	dsp_wr32(d, ppc + 0x34, (u32)d->mproc_dma);
	dsp_wr32(d, ppc + 0x38, (u32)d->sem_dma);
	dsp_wr32(d, ppc + 0x44, 0);				/* proc 0: host */
	dsp_wr32(d, ppc + 0xe4, HOST_MMIO_BASE);
	dsp_wr32(d, ppc + 0x48, DSP_TYPE);			/* proc 1: DM642 */
	dsp_wr32(d, ppc + 0x98, (u32)pci_resource_start(d->ln->pdev, 0));
	dsp_wr32(d, ppc + 0xe8, (u32)pci_resource_start(d->ln->pdev, 1));
	/* avload leaves DSPP at the page of ppc_info */
	mutex_lock(&d->win_lock);
	ti_dm642_link_set_page(d->ln, ppc >> DSP_PAGE_SHIFT);
	mutex_unlock(&d->win_lock);
	return 0;
}

static void dm642_drain_printf(struct dm642 *d)
{
	u32 wr = le32_to_cpu(READ_ONCE(d->pbuf[2]));
	int guard = 64;

	while (d->prd != wr && guard--) {
		u32 n;

		if (d->prd + 4 >= PRINTF_BYTES / 4)
			break;
		d->active = jiffies;
		n = le32_to_cpu(READ_ONCE(d->pbuf[d->prd + 4]));
		if (n == 0) {
			d->prd = 0;
			d->pbuf[0] = 0;
			if (wr == 0)
				break;
			continue;
		}
		if (n > 256 || d->prd + 4 + n > PRINTF_BYTES / 4) {
			d->prd = wr;
			break;
		}
		if (dsp_log)
			dev_info(&d->ln->pdev->dev, "dm642.%d: %.*s\n", d->idx,
				 (int)((n - 1) * 4), (const char *)&d->pbuf[d->prd + 5]);
		else
			dev_dbg(&d->ln->pdev->dev, "dm642.%d: %.*s\n", d->idx,
				(int)((n - 1) * 4), (const char *)&d->pbuf[d->prd + 5]);
		d->prd += n;
		d->pbuf[0] = cpu_to_le32(d->prd);
	}
}

/* vfrob_run (HDCR = DSPINT) and the handshake: printf[1] = 0x01020201 */
static int dm642_start(struct rproc *rproc)
{
	struct dm642 *d = rproc->priv;
	int i;

	ti_dm642_link_run(d->ln);
	for (i = 0; i < 300; i++) {
		dm642_drain_printf(d);
		if (le32_to_cpu(READ_ONCE(d->pbuf[1])) == HS_READY)
			break;
		msleep(100);
	}
	if (i == 300) {
		dev_err(&d->ln->pdev->dev, "dm642.%d: no handshake in 30 s\n", d->idx);
		ti_dm642_link_reset(d->ln);
		return -ETIMEDOUT;
	}
	dsp_wr32(d, DSP_PPC_INFO + 0x30, 2);		/* host ready */
	d->pbuf[1] = 0;
	d->active = jiffies;
	d->running = true;
	dev_info(&d->ln->pdev->dev, "dm642.%d running (handshake after %d.%d s)\n",
		 d->idx, i / 10, i % 10);
	schedule_delayed_work(&d->work, 0);
	return 0;
}

/* Unlike the DM6467, the DM642 can be reset from the host. */
static int dm642_stop(struct rproc *rproc)
{
	struct dm642 *d = rproc->priv;

	d->running = false;
	cancel_delayed_work_sync(&d->work);
	ti_dm642_link_reset(d->ln);
	mutex_lock(&d->tx_lock);
	d->dctl = 0;
	d->ddata = 0;
	mutex_unlock(&d->tx_lock);
	return 0;
}

static const struct rproc_ops dm642_rproc_ops = {
	.load = dm642_load,
	.start = dm642_start,
	.stop = dm642_stop,
};

/* -------------------------------------------------------------------- */
/* IPC: rings and doorbells                                              */

static void dm642_find_rings(struct dm642 *d)
{
	u32 c, x;

	if (d->dctl)
		return;
	c = le32_to_cpu(READ_ONCE(*(__le32 *)(d->mproc + MPROC_CTL(DSP_PROC, 0))));
	x = le32_to_cpu(READ_ONCE(*(__le32 *)(d->mproc + MPROC_DATA(DSP_PROC, 0))));
	if (!c || !x)
		return;
	if (!dsp_range_ok(c, RB_BYTES(RB_CTL_SIZE)) || !dsp_range_ok(x, RB_BYTES(RB_DATA_SIZE))) {
		dev_err_once(&d->ln->pdev->dev, "dm642.%d: rings out of the DSP memory (0x%08x 0x%08x)\n",
			     d->idx, c, x);
		return;
	}
	mutex_lock(&d->tx_lock);
	d->dctl = c;
	d->ddata = x;
	mutex_unlock(&d->tx_lock);
	dev_info(&d->ln->pdev->dev, "dm642.%d: IPC rings up (control 0x%08x, data 0x%08x): /dev/%s\n",
		 d->idx, c, x, d->name);
}

static void dm642_rx_ctl(struct dm642 *d)
{
	struct dm642_client *c;
	int guard = RB_ENTRIES;

	while (guard--) {
		u8 *slot = d->hctl + RB_HDR + d->hctl_rd * RB_CTL_SIZE;
		u32 len = le32_to_cpu(READ_ONCE(*(__le32 *)slot));
		unsigned long flags;

		if (!len)
			break;
		rmb();		/* the length before the message */
		d->active = jiffies;
		len = min_t(u32, len, RB_CTL_SIZE - 4);
		spin_lock_irqsave(&d->rxq_lock, flags);
		list_for_each_entry(c, &d->clients, node) {
			if (c->head - c->tail < RXQ_LEN) {
				unsigned int i = c->head++ % RXQ_LEN;

				memcpy(c->rxq[i], slot + 4, len);
				c->rxlen[i] = len;
			} else {
				dev_warn_ratelimited(&d->ln->pdev->dev,
						     "a client is not reading: dropping a message\n");
			}
		}
		spin_unlock_irqrestore(&d->rxq_lock, flags);
		WRITE_ONCE(*(__le32 *)slot, 0);
		d->hctl_rd = (d->hctl_rd + 1) % RB_ENTRIES;
		wake_up_interruptible(&d->rxq_wait);
	}
}

static void dm642_poll(struct work_struct *w)
{
	struct dm642 *d = container_of(to_delayed_work(w), struct dm642, work);
	unsigned int idle = READ_ONCE(idle_poll_ms), ms = 20;

	if (!d->running)
		return;
	dm642_drain_printf(d);
	dm642_find_rings(d);
	dm642_rx_ctl(d);
	/*
	 * list_empty() sin el candado: dm642_open() adelanta el trabajo después
	 * de anotarse, así que el que llega justo ahora no espera de más.
	 */
	if (idle && list_empty(&d->clients) &&
	    time_after(jiffies, d->active + msecs_to_jiffies(READ_ONCE(idle_hold_ms))))
		ms = max(idle, 20U);
	schedule_delayed_work(&d->work, msecs_to_jiffies(ms));
}

/* set_remote_interrupt of ipc.ko for type 2: HDCR = DSPINT */
static void dm642_doorbell(struct dm642 *d)
{
	wmb();		/* the slot before the DSPINT */
	ti_dm642_link_run(d->ln);
}

/* rb_write of ipc.ko: the data first, then the length (LE) */
static int dm642_ring_put(struct dm642 *d, u32 ring, unsigned int *wr, u32 esize,
			  const void *msg, u32 len)
{
	u32 slot = ring + RB_HDR + *wr * esize;
	int ret;

	ret = dsp_write(d, slot + 4, msg, len);
	if (ret)
		return ret;
	dsp_wr32(d, slot, len);
	*wr = (*wr + 1) % RB_ENTRIES;
	dm642_doorbell(d);
	return 0;
}

static struct dm642 *dm_of_file(struct file *f)
{
	return ((struct dm642_client *)f->private_data)->d;
}

static int dm642_open(struct inode *inode, struct file *f)
{
	struct dm642 *d = container_of(f->private_data, struct dm642, misc);
	struct dm642_client *c;
	unsigned long flags;

	c = kvzalloc(sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->d = d;
	spin_lock_irqsave(&d->rxq_lock, flags);
	list_add_tail(&c->node, &d->clients);
	spin_unlock_irqrestore(&d->rxq_lock, flags);
	f->private_data = c;
	/* el sondeo puede estar en el ritmo lento: que mire ya y siga rápido */
	if (READ_ONCE(d->running))
		mod_delayed_work(system_wq, &d->work, 0);
	return 0;
}

static int dm642_release(struct inode *inode, struct file *f)
{
	struct dm642_client *c = f->private_data;
	unsigned long flags;

	spin_lock_irqsave(&c->d->rxq_lock, flags);
	list_del(&c->node);
	spin_unlock_irqrestore(&c->d->rxq_lock, flags);
	kvfree(c);
	return 0;
}

static ssize_t dm642_write(struct file *f, const char __user *ubuf, size_t n, loff_t *off)
{
	struct dm642 *d = dm_of_file(f);
	char msg[RB_CTL_SIZE - 4];
	size_t len;
	int ret;

	if (!n || n > sizeof(msg) - 1)
		return -EINVAL;
	if (copy_from_user(msg, ubuf, n))
		return -EFAULT;
	len = n;
	if (msg[len - 1] != '\0')
		msg[len++] = '\0';

	mutex_lock(&d->tx_lock);
	ret = d->dctl ? dm642_ring_put(d, d->dctl, &d->dctl_wr, RB_CTL_SIZE, msg, len) : -EAGAIN;
	mutex_unlock(&d->tx_lock);
	return ret ? ret : n;
}

static ssize_t dm642_read(struct file *f, char __user *ubuf, size_t n, loff_t *off)
{
	struct dm642_client *c = f->private_data;
	struct dm642 *d = c->d;
	char msg[RB_CTL_SIZE];
	unsigned long flags;
	unsigned int len, i;
	int ret;

	if ((f->f_flags & O_NONBLOCK) && READ_ONCE(c->head) == READ_ONCE(c->tail))
		return -EAGAIN;
	ret = wait_event_interruptible(d->rxq_wait, READ_ONCE(c->head) != READ_ONCE(c->tail));
	if (ret)
		return ret;
	spin_lock_irqsave(&d->rxq_lock, flags);
	i = c->tail++ % RXQ_LEN;
	len = c->rxlen[i];
	memcpy(msg, c->rxq[i], len);
	spin_unlock_irqrestore(&d->rxq_lock, flags);
	len = min_t(size_t, len, n);
	if (copy_to_user(ubuf, msg, len))
		return -EFAULT;
	return len;
}

static __poll_t dm642_poll_fop(struct file *f, poll_table *wait)
{
	struct dm642_client *c = f->private_data;
	struct dm642 *d = c->d;

	poll_wait(f, &d->rxq_wait, wait);
	return (READ_ONCE(c->head) != READ_ONCE(c->tail) ? EPOLLIN | EPOLLRDNORM : 0) |
	       EPOLLOUT | EPOLLWRNORM;
}

/* remote_buffer_write of ipc.ko: the buffer into the DSP, {addr, len} in its data ring */
static long dm642_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	struct dm642 *d = dm_of_file(f);
	struct dhd_input in;
	__le32 rec[2];
	u8 *buf;
	long ret;

	if (cmd != DHD_IOC_INPUT)
		return -ENOTTY;
	if (copy_from_user(&in, (void __user *)arg, sizeof(in)))
		return -EFAULT;
	if (!in.len || in.len > SZ_1M || !dsp_range_ok(in.phys, in.len) || in.phys < DSP_SDRAM)
		return -EINVAL;

	buf = kvmalloc(in.len, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	if (copy_from_user(buf, u64_to_user_ptr(in.data), in.len)) {
		ret = -EFAULT;
		goto out;
	}
	ret = dsp_write(d, in.phys, buf, in.len);
	if (ret)
		goto out;

	rec[0] = cpu_to_le32(in.phys);
	rec[1] = cpu_to_le32(in.len);
	mutex_lock(&d->tx_lock);
	ret = d->ddata ? dm642_ring_put(d, d->ddata, &d->ddata_wr, RB_DATA_SIZE, rec, sizeof(rec)) :
			 -EAGAIN;
	mutex_unlock(&d->tx_lock);
out:
	kvfree(buf);
	return ret;
}

static const struct file_operations dm642_fops = {
	.owner = THIS_MODULE,
	.open = dm642_open,
	.release = dm642_release,
	.read = dm642_read,
	.write = dm642_write,
	.poll = dm642_poll_fop,
	.unlocked_ioctl = dm642_ioctl,
	.llseek = noop_llseek,
};

/* -------------------------------------------------------------------- */
/* the links of ti_dm642_link                                            */

static void dm642_add(struct ti_dm642_link *ln)
{
	struct device *dev = &ln->pdev->dev;
	struct rproc *rproc;
	struct dm642 *d;
	char rname[16];

	if (ln->index < 0 || ln->index >= TI_DM642_LINK_MAX_INSTANCES || !ln->dspmem)
		return;
	mutex_lock(&dm642_devs_lock);
	if (dm642_devs[ln->index])
		goto out;

	snprintf(rname, sizeof(rname), "dm642.%d", ln->index);
	rproc = rproc_alloc(dev, rname, &dm642_rproc_ops, DSP_FW, sizeof(*d));
	if (!rproc)
		goto out;
	rproc->auto_boot = auto_boot;
	d = rproc->priv;
	d->ln = ln;
	d->rproc = rproc;
	d->idx = ln->index;
	mutex_init(&d->win_lock);
	mutex_init(&d->tx_lock);
	spin_lock_init(&d->rxq_lock);
	INIT_LIST_HEAD(&d->clients);
	init_waitqueue_head(&d->rxq_wait);
	INIT_DELAYED_WORK(&d->work, dm642_poll);

	{
		char rn[16];

		snprintf(rn, sizeof(rn), "dm642-%d", d->idx);
		hdx_dsp_dma_attach(dev, rn);
	}

	d->pbuf = dma_alloc_coherent(dev, PRINTF_BYTES, &d->pbuf_dma, GFP_KERNEL);
	d->mproc = dma_alloc_coherent(dev, MPROC_BYTES, &d->mproc_dma, GFP_KERNEL);
	d->sem = dma_alloc_coherent(dev, SEM_BYTES, &d->sem_dma, GFP_KERNEL);
	d->hctl = dma_alloc_coherent(dev, RB_BYTES(RB_CTL_SIZE), &d->hctl_dma, GFP_KERNEL);
	d->hdata = dma_alloc_coherent(dev, RB_BYTES(RB_DATA_SIZE), &d->hdata_dma, GFP_KERNEL);
	if (!d->pbuf || !d->mproc || !d->sem || !d->hctl || !d->hdata)
		goto err_mem;

	snprintf(d->name, sizeof(d->name), "dm642ipc%d", d->idx);
	d->misc.minor = MISC_DYNAMIC_MINOR;
	d->misc.name = d->name;
	d->misc.fops = &dm642_fops;
	d->misc.parent = dev;
	if (misc_register(&d->misc))
		goto err_mem;
	if (rproc_add(rproc)) {
		misc_deregister(&d->misc);
		goto err_mem;
	}
	dm642_devs[d->idx] = d;
	goto out;

err_mem:
	if (d->pbuf)
		dma_free_coherent(dev, PRINTF_BYTES, d->pbuf, d->pbuf_dma);
	if (d->mproc)
		dma_free_coherent(dev, MPROC_BYTES, d->mproc, d->mproc_dma);
	if (d->sem)
		dma_free_coherent(dev, SEM_BYTES, d->sem, d->sem_dma);
	if (d->hctl)
		dma_free_coherent(dev, RB_BYTES(RB_CTL_SIZE), d->hctl, d->hctl_dma);
	if (d->hdata)
		dma_free_coherent(dev, RB_BYTES(RB_DATA_SIZE), d->hdata, d->hdata_dma);
	rproc_free(rproc);
out:
	mutex_unlock(&dm642_devs_lock);
}

static void dm642_del(struct ti_dm642_link *ln)
{
	struct device *dev = &ln->pdev->dev;
	struct dm642 *d;

	if (ln->index < 0 || ln->index >= TI_DM642_LINK_MAX_INSTANCES)
		return;
	mutex_lock(&dm642_devs_lock);
	d = dm642_devs[ln->index];
	dm642_devs[ln->index] = NULL;
	mutex_unlock(&dm642_devs_lock);
	if (!d)
		return;
	misc_deregister(&d->misc);
	rproc_del(d->rproc);		/* stops it: the DSP is reset */
	d->running = false;
	cancel_delayed_work_sync(&d->work);
	dma_free_coherent(dev, PRINTF_BYTES, d->pbuf, d->pbuf_dma);
	dma_free_coherent(dev, MPROC_BYTES, d->mproc, d->mproc_dma);
	dma_free_coherent(dev, SEM_BYTES, d->sem, d->sem_dma);
	dma_free_coherent(dev, RB_BYTES(RB_CTL_SIZE), d->hctl, d->hctl_dma);
	dma_free_coherent(dev, RB_BYTES(RB_DATA_SIZE), d->hdata, d->hdata_dma);
	rproc_free(d->rproc);
}

static int dm642_notify(struct notifier_block *nb, unsigned long action, void *data)
{
	if (action == TI_DM642_LINK_ADD)
		dm642_add(data);
	else if (action == TI_DM642_LINK_REMOVE)
		dm642_del(data);
	return NOTIFY_DONE;
}

static struct notifier_block dm642_notifier = {
	.notifier_call = dm642_notify,
};

static int __init dm642_rproc_init(void)
{
	unsigned int i;
	int ret;

	ret = ti_dm642_link_notify_register(&dm642_notifier);
	if (ret)
		return ret;
	for (i = 0; i < TI_DM642_LINK_MAX_INSTANCES; i++) {
		struct ti_dm642_link *ln = ti_dm642_link_get(i);

		if (ln)
			dm642_add(ln);
	}
	return 0;
}

static void __exit dm642_rproc_exit(void)
{
	unsigned int i;

	ti_dm642_link_notify_unregister(&dm642_notifier);
	for (i = 0; i < TI_DM642_LINK_MAX_INSTANCES; i++) {
		struct ti_dm642_link *ln = ti_dm642_link_get(i);

		if (ln)
			dm642_del(ln);
	}
}

module_init(dm642_rproc_init);
module_exit(dm642_rproc_exit);

MODULE_FIRMWARE(DSP_FW);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("TI DM642 video DSP remote processor driver for the Polycom HDX");
