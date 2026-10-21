// SPDX-License-Identifier: GPL-2.0
/*
 * Remote processor driver for the TI TMS320DM6467 ("DaVinci HD", PCI
 * 104c:b002) of the Polycom HDX video systems.
 *
 * The DM6467 boots from the PCI host: its ARM926 runs a UBL loaded into its
 * internal RAM, the UBL brings up the DDR2, and the host copies U-Boot, the
 * kernel and the root filesystem of the DaVinci into the DDR through BAR4
 * (TI SPRUER2, "PCI boot"; same as dm646x_pci_targetdrv of TI's DVSDK).
 * Then Polycom's software (armipc.ko + armavc) talks to the host with
 * Polycom's IPC: a "ppc_info" block in the DaVinci's DDR, an mproc_info
 * block and ring buffers in host RAM, and doorbells both ways.
 *
 *   firmware (/lib/firmware/polycom/):
 *     ubl675.bin     UBL (AIS), into the ARM RAM (BAR0 + 0x20)
 *     dhd_uboot      -> DDR 0x81080000
 *     dhd_uimage675  -> DDR 0x80800000
 *     dhd_filesys    -> DDR 0x82000000
 *
 * Each DM6467 is a remoteproc ("dm6467.N"); with auto_boot they boot as soon
 * as the firmware can be read.  The DM6467 cannot be reset from the host:
 * once started it runs until the HDX is power-cycled, so "stop" only stops
 * talking to it.
 *
 * Until the rpmsg transport lands, the IPC control/data channels are exposed
 * as /dev/dhdN: write() sends one control message of Polycom's text RPC,
 * read()/poll() return the next one from the DaVinci, and DHD_IOC_INPUT
 * places a data buffer in the DaVinci's memory ("mode 2").
 *
 * See docs/hdx-fisico/diseno-drivers/23, 24 and 26 of the HDX project.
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
#include <linux/pci.h>
#include <linux/poll.h>
#include <linux/remoteproc.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

static int hwtype = 21;		/* kChurchill (HDX 7000); kIke = 18, kJfk = 22 */
module_param(hwtype, int, 0444);
MODULE_PARM_DESC(hwtype, "hardware type written in ppc_info (21 = HDX 7000)");

static bool auto_boot = true;
module_param(auto_boot, bool, 0444);
MODULE_PARM_DESC(auto_boot, "boot the DM6467s as soon as their firmware is available");

#define DM_FW_UBL		"polycom/ubl675.bin"
#define DM_FW_UBOOT		"polycom/dhd_uboot"
#define DM_FW_KERNEL		"polycom/dhd_uimage675"
#define DM_FW_ROOTFS		"polycom/dhd_filesys"

#define DM_ARM_RAM_ENTRY	0x20		/* UBL destination in BAR0 */
#define DM_BOOT_ADDR_REG	0x7E80		/* BAR0: UBL entry point */
#define DM_BOOTCMPLT_OFF	0x40000		/* BAR2: page of 0x01C40000 */
#define DM_BOOTCMPLT_REG	0x10		/* 0x01C40010 */
#define DM_PCISTATSET		0x1A010		/* BAR2: 0x01C1A010 */
#define DM_SOFT_INT0		0x01000000	/* host -> DM6467 doorbell */

#define DM_DDR_BASE		0x80000000u
#define DM_ADDR_UBOOT		0x81080000u
#define DM_ADDR_KERNEL		0x80800000u
#define DM_ADDR_ROOTFS		0x82000000u
#define DM_PPC_INFO		0x87FF0000u
#define DM_PPC_INFO_LEN		0x200

#define PRINTF_BYTES		0x8000
#define PRINTF_WORDS		((0x7fbc - 0x14) / 4)
#define HS_HELLO		0x04050504
#define HS_READY		0x01020201
#define HOST_MMIO_BASE		0x30000000	/* where the DM6467 sees the host's IMMR */

#define MPROC_BYTES		0x1310		/* struct mproc_info */
#define SEM_BYTES		0x65E0		/* struct Semaphore_struct (read by armipc) */
#define DM_PROC			1		/* this DM6467's ProcessorNum; host = 0 */

#define RB_HDR			0x180
#define RB_ENTRIES		64
#define RB_CTL_SIZE		0x200
#define RB_DATA_SIZE		0x1400
#define RB_BYTES(sz)		(RB_HDR + RB_ENTRIES * (sz))
#define MPROC_CTL(p, q)		(0x50 + (p) * 0xF0 + (q) * 4)
#define MPROC_DATA(p, q)	(0xA0 + (p) * 0xF0 + (q) * 4)

#define RXQ_LEN			64

/*
 * Cada open() de /dev/dhdN tiene su cola: los mensajes del DM6467 se copian a
 * todas (cada cliente se queda con los RETN de sus etiquetas y los eventos de
 * sus módulos, por la cookie).  Con una sola cola dos clientes se robaban
 * las respuestas.
 */
struct dm6467_client {
	struct list_head node;
	struct dm6467 *d;
	char rxq[RXQ_LEN][RB_CTL_SIZE];
	u16 rxlen[RXQ_LEN];
	unsigned int head, tail;
};

struct dhd_input {
	__u32 phys;		/* physical (CMEM) address in the DM6467 */
	__u32 len;
	__u64 data;		/* user pointer */
};
#define DHD_IOC_INPUT	_IOW('D', 1, struct dhd_input)

struct dm6467 {
	struct pci_dev *pdev;
	struct rproc *rproc;
	int idx;
	void __iomem *bar0;
	void __iomem *bootcmplt;
	void __iomem *pcistatset;
	void __iomem *ppc_info;

	__le32 *pbuf;			/* printf ring (host RAM) */
	dma_addr_t pbuf_dma;
	u32 prd;
	void *mproc, *sem;
	dma_addr_t mproc_dma, sem_dma;
	u8 *hctl, *hdata;		/* the host's receive rings */
	dma_addr_t hctl_dma, hdata_dma;
	unsigned int hctl_rd;

	void __iomem *dctl, *ddata;	/* the DM6467's receive rings (BAR4) */
	unsigned int dctl_wr, ddata_wr;
	struct mutex tx_lock;

	bool started;			/* it cannot be booted twice */
	bool running;
	struct delayed_work work;

	struct list_head clients;
	spinlock_t rxq_lock;
	wait_queue_head_t rxq_wait;
	struct miscdevice misc;
	char name[8];
};

/* -------------------------------------------------------------------- */
/* boot                                                                  */

static int dm_copy_to_ddr(struct dm6467 *d, u32 dst, const void *src, size_t len)
{
	resource_size_t off = dst - DM_DDR_BASE;

	if (off + len > pci_resource_len(d->pdev, 4))
		return -EINVAL;
	while (len) {
		size_t win = min_t(size_t, len, SZ_1M - (off & (SZ_1M - 1)));
		void __iomem *p = pci_iomap_range(d->pdev, 4, off, win);

		if (!p)
			return -ENOMEM;
		memcpy_toio(p, src, win);
		pci_iounmap(d->pdev, p);
		src += win;
		off += win;
		len -= win;
		cond_resched();
	}
	return 0;
}

static int dm_load_image(struct dm6467 *d, const char *name, u32 dst)
{
	const struct firmware *fw;
	int ret;

	ret = request_firmware(&fw, name, &d->pdev->dev);
	if (ret)
		return ret;
	ret = dm_copy_to_ddr(d, dst, fw->data, fw->size);
	release_firmware(fw);
	return ret;
}

/*
 * rproc->firmware is the UBL: into the ARM RAM and first release.  Then the
 * other three images into the DDR (the UBL has brought it up by then) and
 * the ppc_info block that armipc.ko reads.
 */
static int dm6467_load(struct rproc *rproc, const struct firmware *fw)
{
	struct dm6467 *d = rproc->priv;
	void __iomem *p;
	u32 magic;
	int ret;

	if (d->started) {
		dev_err(&d->pdev->dev, "the DM6467 cannot be reset from the host: power-cycle the HDX\n");
		return -EBUSY;
	}
	if (fw->size > 0x8000 - DM_ARM_RAM_ENTRY)
		return -EINVAL;

	memcpy_toio(d->bar0 + DM_ARM_RAM_ENTRY, fw->data, fw->size);
	wmb();
	iowrite32(DM_ARM_RAM_ENTRY, d->bar0 + DM_BOOT_ADDR_REG);
	iowrite32(1, d->bootcmplt + DM_BOOTCMPLT_REG);
	d->started = true;
	msleep(200);			/* the factory waits 10 ms for the DDR */

	ret = dm_load_image(d, DM_FW_UBOOT, DM_ADDR_UBOOT);
	if (!ret)
		ret = dm_load_image(d, DM_FW_KERNEL, DM_ADDR_KERNEL);
	if (!ret)
		ret = dm_load_image(d, DM_FW_ROOTFS, DM_ADDR_ROOTFS);
	if (ret)
		return ret;

	p = pci_iomap_range(d->pdev, 4, DM_ADDR_KERNEL - DM_DDR_BASE, 4);
	if (!p)
		return -ENOMEM;
	magic = ioread32be(p);
	pci_iounmap(d->pdev, p);
	if (magic != 0x27051956) {
		dev_err(&d->pdev->dev, "the DDR does not read back (0x%08x): the UBL did not run\n",
			magic);
		return -EIO;
	}

	/* printf ring, mproc_info, Semaphore_struct and the host's rings */
	memset(d->pbuf, 0, PRINTF_BYTES);
	d->pbuf[1] = cpu_to_le32(HS_HELLO);
	memset(d->mproc, 0, MPROC_BYTES);
	memset(d->sem, 0, SEM_BYTES);
	memset(d->hctl, 0, RB_BYTES(RB_CTL_SIZE));
	memset(d->hdata, 0, RB_BYTES(RB_DATA_SIZE));
	*(__le32 *)(d->mproc + MPROC_CTL(0, DM_PROC)) = cpu_to_le32((u32)d->hctl_dma);
	*(__le32 *)(d->mproc + MPROC_DATA(0, DM_PROC)) = cpu_to_le32((u32)d->hdata_dma);

	memset_io(d->ppc_info, 0, DM_PPC_INFO_LEN);
	iowrite32(1, d->ppc_info + 0x00);			/* IPCVersion */
	iowrite32(hwtype, d->ppc_info + 0x04);
	iowrite32(DM_PROC, d->ppc_info + 0x10);			/* ProcessorNum */
	iowrite32(2, d->ppc_info + 0x18);			/* host + this one */
	iowrite32(1, d->ppc_info + 0x24);			/* DavinciHD count */
	iowrite32((u32)d->pbuf_dma, d->ppc_info + 0x28);
	iowrite32(PRINTF_WORDS, d->ppc_info + 0x2c);
	iowrite32(1, d->ppc_info + 0x30);			/* startup_flag */
	iowrite32((u32)d->mproc_dma, d->ppc_info + 0x34);
	iowrite32((u32)d->sem_dma, d->ppc_info + 0x38);
	iowrite32(0, d->ppc_info + 0x44);			/* proc 0: host */
	iowrite32(HOST_MMIO_BASE, d->ppc_info + 0xe4);
	iowrite32(3, d->ppc_info + 0x48);			/* proc 1: DM6467 */
	iowrite32((u32)pci_resource_start(d->pdev, 4), d->ppc_info + 0x98);
	iowrite32((u32)pci_resource_start(d->pdev, 2), d->ppc_info + 0xe8);
	wmb();
	return 0;
}

static void dm6467_drain_printf(struct dm6467 *d)
{
	u32 wr = le32_to_cpu(READ_ONCE(d->pbuf[2]));
	int guard = 64;

	while (d->prd != wr && guard--) {
		u32 n;

		if (d->prd + 4 >= PRINTF_BYTES / 4)
			break;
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
		dev_dbg(&d->pdev->dev, "%.*s\n", (int)((n - 1) * 4),
			(const char *)&d->pbuf[d->prd + 5]);
		d->prd += n;
		d->pbuf[0] = cpu_to_le32(d->prd);
	}
}

/* Second release and the handshake: printf[1] = 0x01020201 (up to 60 s). */
static int dm6467_start(struct rproc *rproc)
{
	struct dm6467 *d = rproc->priv;
	int i;

	iowrite32(1, d->bootcmplt + DM_BOOTCMPLT_REG);
	for (i = 0; i < 600; i++) {
		dm6467_drain_printf(d);
		if (le32_to_cpu(READ_ONCE(d->pbuf[1])) == HS_READY)
			break;
		msleep(100);
	}
	if (i == 600) {
		dev_err(&d->pdev->dev, "no handshake from the DM6467 in 60 s\n");
		return -ETIMEDOUT;
	}
	iowrite32(2, d->ppc_info + 0x30);		/* host ready */
	d->pbuf[1] = 0;
	d->running = true;
	dev_info(&d->pdev->dev, "DM6467 running (handshake after %d.%d s)\n", i / 10, i % 10);
	schedule_delayed_work(&d->work, 0);
	return 0;
}

static int dm6467_stop(struct rproc *rproc)
{
	struct dm6467 *d = rproc->priv;

	/* no host-controlled reset: just stop talking to it */
	d->running = false;
	cancel_delayed_work_sync(&d->work);
	dev_warn(&d->pdev->dev, "the DM6467 keeps running until the HDX is power-cycled\n");
	return 0;
}

static const struct rproc_ops dm6467_rproc_ops = {
	.load = dm6467_load,
	.start = dm6467_start,
	.stop = dm6467_stop,
};

/* -------------------------------------------------------------------- */
/* IPC: rings and doorbells                                              */

static void dm6467_find_rings(struct dm6467 *d)
{
	u32 c, x;

	if (d->dctl)
		return;
	c = le32_to_cpu(READ_ONCE(*(__le32 *)(d->mproc + MPROC_CTL(DM_PROC, 0))));
	x = le32_to_cpu(READ_ONCE(*(__le32 *)(d->mproc + MPROC_DATA(DM_PROC, 0))));
	if (!c || !x)
		return;
	d->ddata = pci_iomap_range(d->pdev, 4, x & 0x0FFFFFFF, RB_BYTES(RB_DATA_SIZE));
	d->dctl = pci_iomap_range(d->pdev, 4, c & 0x0FFFFFFF, RB_BYTES(RB_CTL_SIZE));
	if (d->dctl && d->ddata)
		dev_info(&d->pdev->dev, "IPC rings up (control 0x%08x, data 0x%08x): /dev/%s\n",
			 c, x, d->name);
}

static void dm6467_rx_ctl(struct dm6467 *d)
{
	struct dm6467_client *c;
	int guard = RB_ENTRIES;

	while (guard--) {
		u8 *slot = d->hctl + RB_HDR + d->hctl_rd * RB_CTL_SIZE;
		u32 len = le32_to_cpu(READ_ONCE(*(__le32 *)slot));
		unsigned long flags;

		if (!len)
			break;
		rmb();
		len = min_t(u32, len, RB_CTL_SIZE - 4);
		spin_lock_irqsave(&d->rxq_lock, flags);
		list_for_each_entry(c, &d->clients, node) {
			if (c->head - c->tail < RXQ_LEN) {
				unsigned int i = c->head++ % RXQ_LEN;

				memcpy(c->rxq[i], slot + 4, len);
				c->rxlen[i] = len;
			} else {
				dev_warn_ratelimited(&d->pdev->dev,
						     "a client is not reading: dropping a message\n");
			}
		}
		spin_unlock_irqrestore(&d->rxq_lock, flags);
		WRITE_ONCE(*(__le32 *)slot, 0);
		d->hctl_rd = (d->hctl_rd + 1) % RB_ENTRIES;
		wake_up_interruptible(&d->rxq_wait);
	}
}

/* The DM6467 -> host doorbell is not wired up yet: poll the rings. */
static void dm6467_poll(struct work_struct *w)
{
	struct dm6467 *d = container_of(to_delayed_work(w), struct dm6467, work);

	if (!d->running)
		return;
	dm6467_drain_printf(d);
	dm6467_find_rings(d);
	dm6467_rx_ctl(d);
	schedule_delayed_work(&d->work, msecs_to_jiffies(20));
}

static void dm6467_doorbell(struct dm6467 *d)
{
	wmb();
	iowrite32(DM_SOFT_INT0, d->pcistatset);
}

static struct dm6467 *dm_of_file(struct file *f)
{
	return ((struct dm6467_client *)f->private_data)->d;
}

static int dm6467_open(struct inode *inode, struct file *f)
{
	struct dm6467 *d = container_of(f->private_data, struct dm6467, misc);
	struct dm6467_client *c;
	unsigned long flags;

	c = kvzalloc(sizeof(*c), GFP_KERNEL);
	if (!c)
		return -ENOMEM;
	c->d = d;
	spin_lock_irqsave(&d->rxq_lock, flags);
	list_add_tail(&c->node, &d->clients);
	spin_unlock_irqrestore(&d->rxq_lock, flags);
	f->private_data = c;
	return 0;
}

static int dm6467_release(struct inode *inode, struct file *f)
{
	struct dm6467_client *c = f->private_data;
	unsigned long flags;

	spin_lock_irqsave(&c->d->rxq_lock, flags);
	list_del(&c->node);
	spin_unlock_irqrestore(&c->d->rxq_lock, flags);
	kvfree(c);
	return 0;
}

static ssize_t dm6467_write(struct file *f, const char __user *ubuf, size_t n, loff_t *off)
{
	struct dm6467 *d = dm_of_file(f);
	char msg[RB_CTL_SIZE - 4];
	void __iomem *slot;
	size_t len;

	if (!n || n > sizeof(msg) - 1)
		return -EINVAL;
	if (copy_from_user(msg, ubuf, n))
		return -EFAULT;
	len = n;
	if (msg[len - 1] != '\0')
		msg[len++] = '\0';

	mutex_lock(&d->tx_lock);
	if (!d->dctl) {
		mutex_unlock(&d->tx_lock);
		return -EAGAIN;
	}
	slot = d->dctl + RB_HDR + d->dctl_wr * RB_CTL_SIZE;
	memcpy_toio(slot + 4, msg, len);	/* data first, then the length */
	wmb();
	iowrite32(len, slot);
	d->dctl_wr = (d->dctl_wr + 1) % RB_ENTRIES;
	dm6467_doorbell(d);
	mutex_unlock(&d->tx_lock);
	return n;
}

static ssize_t dm6467_read(struct file *f, char __user *ubuf, size_t n, loff_t *off)
{
	struct dm6467_client *c = f->private_data;
	struct dm6467 *d = c->d;
	char msg[RB_CTL_SIZE];
	unsigned long flags;
	unsigned int len, i;
	int ret;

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

static __poll_t dm6467_poll_fop(struct file *f, poll_table *wait)
{
	struct dm6467_client *c = f->private_data;
	struct dm6467 *d = c->d;

	poll_wait(f, &d->rxq_wait, wait);
	return (READ_ONCE(c->head) != READ_ONCE(c->tail) ? EPOLLIN | EPOLLRDNORM : 0) |
	       EPOLLOUT | EPOLLWRNORM;
}

static long dm6467_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	struct dm6467 *d = dm_of_file(f);
	struct dhd_input in;
	void __iomem *dst, *slot;
	__le32 rec[2];
	u8 *buf;
	u32 off;
	long ret = 0;

	if (cmd != DHD_IOC_INPUT)
		return -ENOTTY;
	if (copy_from_user(&in, (void __user *)arg, sizeof(in)))
		return -EFAULT;
	off = in.phys - DM_DDR_BASE;
	if (in.phys < DM_DDR_BASE || !in.len || in.len > SZ_1M ||
	    off + in.len > pci_resource_len(d->pdev, 4))
		return -EINVAL;

	buf = kvmalloc(in.len, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	if (copy_from_user(buf, u64_to_user_ptr(in.data), in.len)) {
		ret = -EFAULT;
		goto out;
	}
	dst = pci_iomap_range(d->pdev, 4, off, in.len);
	if (!dst) {
		ret = -ENOMEM;
		goto out;
	}
	memcpy_toio(dst, buf, in.len);
	pci_iounmap(d->pdev, dst);

	mutex_lock(&d->tx_lock);
	if (!d->ddata) {
		ret = -EAGAIN;
		goto unlock;
	}
	rec[0] = cpu_to_le32(in.phys);
	rec[1] = cpu_to_le32(in.len);
	slot = d->ddata + RB_HDR + d->ddata_wr * RB_DATA_SIZE;
	wmb();				/* the buffer before the record */
	memcpy_toio(slot + 4, rec, sizeof(rec));
	wmb();
	iowrite32(sizeof(rec), slot);
	d->ddata_wr = (d->ddata_wr + 1) % RB_ENTRIES;
	dm6467_doorbell(d);
unlock:
	mutex_unlock(&d->tx_lock);
out:
	kvfree(buf);
	return ret;
}

static const struct file_operations dm6467_fops = {
	.owner = THIS_MODULE,
	.open = dm6467_open,
	.release = dm6467_release,
	.read = dm6467_read,
	.write = dm6467_write,
	.poll = dm6467_poll_fop,
	.unlocked_ioctl = dm6467_ioctl,
	.llseek = noop_llseek,
};

/* -------------------------------------------------------------------- */

static int dm6467_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
	struct device *dev = &pdev->dev;
	struct rproc *rproc;
	struct dm6467 *d;
	char *rname;
	int ret;

	if (pci_resource_len(pdev, 0) < 0x8000 || pci_resource_len(pdev, 2) < 0x41000 ||
	    pci_resource_len(pdev, 4) < 0x08000000)
		return -ENODEV;

	ret = pcim_enable_device(pdev);
	if (ret)
		return ret;
	pci_set_master(pdev);

	rname = devm_kasprintf(dev, GFP_KERNEL, "dm6467.%d", PCI_SLOT(pdev->devfn) - 1);
	rproc = devm_rproc_alloc(dev, rname, &dm6467_rproc_ops, DM_FW_UBL, sizeof(*d));
	if (!rname || !rproc)
		return -ENOMEM;
	rproc->auto_boot = auto_boot;
	rproc->recovery_disabled = true;	/* no reset: no recovery either */

	d = rproc->priv;
	d->pdev = pdev;
	d->rproc = rproc;
	d->idx = PCI_SLOT(pdev->devfn) - 1;
	mutex_init(&d->tx_lock);
	spin_lock_init(&d->rxq_lock);
	INIT_LIST_HEAD(&d->clients);
	init_waitqueue_head(&d->rxq_wait);
	INIT_DELAYED_WORK(&d->work, dm6467_poll);

	d->bar0 = pcim_iomap_range(pdev, 0, 0, 0x8000);
	d->bootcmplt = pcim_iomap_range(pdev, 2, DM_BOOTCMPLT_OFF, 0x1000);
	d->pcistatset = pcim_iomap_range(pdev, 2, DM_PCISTATSET & ~0xfff, 0x1000);
	d->ppc_info = pcim_iomap_range(pdev, 4, DM_PPC_INFO - DM_DDR_BASE, DM_PPC_INFO_LEN);
	if (IS_ERR(d->bar0) || IS_ERR(d->bootcmplt) || IS_ERR(d->pcistatset) ||
	    IS_ERR(d->ppc_info))
		return -ENOMEM;
	d->pcistatset += DM_PCISTATSET & 0xfff;

	/* the DM6467 sees host RAM 1:1 through its PCI windows */
	d->pbuf = dmam_alloc_coherent(dev, PRINTF_BYTES, &d->pbuf_dma, GFP_KERNEL);
	d->mproc = dmam_alloc_coherent(dev, MPROC_BYTES, &d->mproc_dma, GFP_KERNEL);
	d->sem = dmam_alloc_coherent(dev, SEM_BYTES, &d->sem_dma, GFP_KERNEL);
	d->hctl = dmam_alloc_coherent(dev, RB_BYTES(RB_CTL_SIZE), &d->hctl_dma, GFP_KERNEL);
	d->hdata = dmam_alloc_coherent(dev, RB_BYTES(RB_DATA_SIZE), &d->hdata_dma, GFP_KERNEL);
	if (!d->pbuf || !d->mproc || !d->sem || !d->hctl || !d->hdata)
		return -ENOMEM;

	pci_set_drvdata(pdev, d);

	snprintf(d->name, sizeof(d->name), "dhd%d", d->idx);
	d->misc.minor = MISC_DYNAMIC_MINOR;
	d->misc.name = d->name;
	d->misc.fops = &dm6467_fops;
	d->misc.parent = dev;
	ret = misc_register(&d->misc);
	if (ret)
		return ret;

	ret = devm_rproc_add(dev, rproc);
	if (ret) {
		misc_deregister(&d->misc);
		return ret;
	}
	return 0;
}

static void dm6467_remove(struct pci_dev *pdev)
{
	struct dm6467 *d = pci_get_drvdata(pdev);

	misc_deregister(&d->misc);
	d->running = false;
	cancel_delayed_work_sync(&d->work);
	/*
	 * The DM6467 may still write into the host buffers (printf, rings):
	 * they are devres-managed and freed after this, which is only safe
	 * because the module is not meant to be unloaded while it runs.
	 */
}

static const struct pci_device_id dm6467_ids[] = {
	{ PCI_DEVICE(PCI_VENDOR_ID_TI, 0xb002) },	/* TMS320DM6467 */
	{ }
};
MODULE_DEVICE_TABLE(pci, dm6467_ids);

static struct pci_driver dm6467_driver = {
	.name = "dm6467_rproc",
	.id_table = dm6467_ids,
	.probe = dm6467_probe,
	.remove = dm6467_remove,
};
module_pci_driver(dm6467_driver);

MODULE_FIRMWARE(DM_FW_UBL);
MODULE_FIRMWARE(DM_FW_UBOOT);
MODULE_FIRMWARE(DM_FW_KERNEL);
MODULE_FIRMWARE(DM_FW_ROOTFS);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("TI DM6467 (DaVinci HD) remote processor driver for the Polycom HDX");
