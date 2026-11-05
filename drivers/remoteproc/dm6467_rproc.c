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
 * places a data buffer in the DaVinci's memory ("mode 2").  The other way
 * (a DaVinci channel whose output is on the host, e.g. the bitstream of its
 * H.264 encoder) the DaVinci asks the host for a buffer with ProxyAllocMem,
 * copies the data into it by DMA and leaves {address, length} in the host's
 * data ring: the host's buffers come from a coherent pool that /dev/dhdN
 * maps (mmap(), DHD_IOC_RXPOOL) and DHD_IOC_RXDATA returns the records
 * (poll() says EPOLLPRI when there is one).  The DaVinci's printf output is
 * kept in the "log" file of its remoteproc debugfs directory.
 *
 * A DM6467 can instead run TI's standard stack (the "ti" stack, selected
 * with stack=<polycom|ti>,... per DM6467 or with a firmware name under
 * ti-dm6467/): the same UBL, then TI's PCI U-Boot, which runs the script at
 * 0x82080000 that boots the kernel at 0x82100000 with the ramdisk at
 * 0x82800000 (TI SPRUGA1, table 1):
 *
 *   firmware (/lib/firmware/ti-dm6467/):
 *     u-boot-1.2.0-dm6467-pci.bin  -> DDR 0x81080000
 *     bootscript-ti-dm6467.img     -> DDR 0x82080000
 *     uImage-dm6467-hdx            -> DDR 0x82100000  (ti_kernel=)
 *     uRamdisk-ti-dm6467           -> DDR 0x82800000
 *
 * There is no Polycom IPC then: the DaVinci is up when its init writes
 * 'HDXT' in a status mailbox at DDR 0x87800000, and the host talks to it
 * over IP, through the auxiliary device "dm6467_rproc.hdxpci" that the
 * hdxpci network driver binds to.
 *
 * See docs/hdx-fisico/diseno-drivers/23, 24, 26, 30 and 33 of the HDX project.
 */

#include <linux/auxiliary_bus.h>
#include <linux/debugfs.h>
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
#include <linux/remoteproc/dm6467.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <linux/remoteproc/hdx-dsp-dma.h>

static int hwtype = 21;		/* kChurchill (HDX 7000); kIke = 18, kJfk = 22 */
module_param(hwtype, int, 0444);
MODULE_PARM_DESC(hwtype, "hardware type written in ppc_info (21 = HDX 7000)");

static bool auto_boot = true;
module_param(auto_boot, bool, 0444);
MODULE_PARM_DESC(auto_boot, "boot the DM6467s as soon as their firmware is available");

#define DM_MAX			3	/* DM6467s in an HDX */

static char *stack[DM_MAX];
module_param_array(stack, charp, NULL, 0444);
MODULE_PARM_DESC(stack, "software stack of each DM6467: polycom (default) or ti");

static char *ti_kernel = "ti-dm6467/uImage-dm6467-hdx";
module_param(ti_kernel, charp, 0444);
MODULE_PARM_DESC(ti_kernel, "kernel image of the ti stack");

static bool ti_console = true;
module_param(ti_console, bool, 0644);

/*
 * The factory numbers every DSP of the HDX in one sequence (the order in
 * which ipc.ko registers them: TriMedia, DM642, DM6467), and armavc uses
 * those numbers: e.g. H26xCodecEncInit asks GetProcessorNum() == 6 and
 * VideoGetProcessorNum() is GetProcessorNum() - (number of TriMedia + 1).
 * With factory_numbering=0 the DM6467 is processor 1 of 2, as the first
 * bring-up did.
 */
static bool factory_numbering = true;
module_param(factory_numbering, bool, 0444);
MODULE_PARM_DESC(factory_numbering,
		 "number the DSPs as Polycom's ipc.ko (DM6467 = 6..8) instead of host + 1");

static unsigned int rx_pool_kb = 2048;
module_param(rx_pool_kb, uint, 0444);
MODULE_PARM_DESC(rx_pool_kb, "KiB of host memory for the buffers the DaVinci sends to the host");
MODULE_PARM_DESC(ti_console, "copy the kernel console of the ti stack to the host's log");

#define DM_FW_UBL		"polycom/ubl675.bin"
#define DM_FW_UBOOT		"polycom/dhd_uboot"
#define DM_FW_KERNEL		"polycom/dhd_uimage675"
#define DM_FW_ROOTFS		"polycom/dhd_filesys"

/*
 * The root filesystem of the Polycom stack.  The factory one by default (the
 * files under polycom/ are kept as they came from the factory); a variant of
 * our own lives under hdx/, e.g. rootfs=hdx/dhd_filesys-dvterm (the same image
 * plus dvtermd, tools/davinci/dvtermd/build.sh).
 */
static char *rootfs = DM_FW_ROOTFS;
module_param(rootfs, charp, 0444);
MODULE_PARM_DESC(rootfs, "root filesystem image of the Polycom stack (default: the factory one)");

#define DM_TI_PREFIX		"ti-dm6467/"
#define DM_TI_FW_UBOOT		DM_TI_PREFIX "u-boot-1.2.0-dm6467-pci.bin"
#define DM_TI_FW_SCRIPT		DM_TI_PREFIX "bootscript-ti-dm6467.img"
#define DM_TI_FW_RAMDISK	DM_TI_PREFIX "uRamdisk-ti-dm6467"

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

/* the ti stack (SPRUGA1 table 1; doc 30 section 4) */
#define DM_TI_ADDR_SCRIPT	0x82080000u
#define DM_TI_ADDR_KERNEL	0x82100000u
#define DM_TI_ADDR_RAMDISK	0x82800000u
#define DM_TI_ENTRY_REG		0x7FFC		/* BAR0: where TI's UBL jumps to */
#define DM_TI_MBOX		0x87800000u	/* written by the DaVinci's init */
#define DM_TI_MBOX_LEN		0x10000
#define DM_TI_MBOX_LOG		0x1000
#define DM_TI_MAGIC		0x54584448	/* "HDXT" */
#define DM_PCI_REGS		0x1A000		/* BAR2: 0x01C1A000 */

/*
 * ti: the DaVinci kernel's console over PCI (hdx_pcicon, doc 33): the host
 * tells where its ring is in CONINFO, the DaVinci writes the ring.
 */
#define DM_TI_CONINFO		0x878F0000u
#define DM_CONINFO_MAGIC	0x4E4F4348	/* "HCON" */
#define DM_CON_MAGIC		0x444E4348	/* "HCND" */
#define DM_CON_WIN		26		/* outbound PCI windows 26 and 27 */
#define DM_CON_DATA		0x1000
#define DM_CON_SIZE		0x8000
#define DM_CON_LEN		(DM_CON_DATA + DM_CON_SIZE)

#define PRINTF_BYTES		0x8000
/*
 * The terminal (dvterm): a pair of rings in host memory, right after the
 * printf ring and in the same allocation, so the DaVinci reaches it through
 * the PCI window armipc already opens for printf.  A daemon on the DaVinci
 * (dvtermd, the same for the Polycom and the TI stack) runs a shell on it;
 * on the host it is /dev/dvtermN.  All words little-endian, free-running
 * indices:
 *   0x00 magic "DVT1"  0x04 cmd_wr (host)  0x08 cmd_rd (DaVinci)
 *   0x0c out_wr (DaVinci)  0x10 out_rd (host)  0x14 heartbeat (DaVinci)
 *   0x18 cmd size  0x1c out size  0x40 cmd ring  0x40 + cmd size: out ring
 * The DaVinci learns the address from a descriptor {"DVTD", address, size,
 * ~address} the host writes in its DDR: at the end of ppc_info (Polycom) or
 * of the ti status mailbox (TI, whose CMEM covers 0x87FF0000).
 */
#define DVT_BYTES		0x10000
#define DVT_MAGIC		0x31545644u	/* "DVT1" */
#define DVTD_MAGIC		0x44545644u	/* "DVTD" */
#define DVT_CMD			0x40
#define DVT_CMD_SIZE		0x1000
#define DVT_OUT			(DVT_CMD + DVT_CMD_SIZE)
#define DVT_OUT_SIZE		(DVT_BYTES - DVT_OUT)
#define DVT_DESC_POLYCOM	0x1f0		/* in ppc_info */
#define DVT_DESC_TI		0xff00		/* in the ti mailbox */
#define PRINTF_WORDS		((0x7fbc - 0x14) / 4)
#define HS_HELLO		0x04050504
#define HS_READY		0x01020201
#define HOST_MMIO_BASE		0x30000000	/* where the DM6467 sees the host's IMMR */

#define MPROC_BYTES		0x1310		/* struct mproc_info */
#define SEM_BYTES		0x65E0		/* struct Semaphore_struct (read by armipc) */
#define DM_PROC			1		/* ProcessorNum without factory_numbering */
#define DM_MAX_PROCS		20		/* the processor table of ppc_info */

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

/* The host buffers for the DaVinci: what mmap() of /dev/dhdN maps */
struct dhd_rxpool {
	__u32 phys;		/* the address the DaVinci writes to */
	__u32 size;
};
#define DHD_IOC_RXPOOL	_IOR('D', 2, struct dhd_rxpool)

/* A record of the host's data ring: a buffer the DaVinci filled */
struct dhd_rxrec {
	__u32 phys;
	__u32 len;
};
#define DHD_IOC_RXDATA	_IOR('D', 3, struct dhd_rxrec)

#define RXDATA_LEN		256
#define LOG_BYTES		SZ_64K

struct dm6467 {
	struct pci_dev *pdev;
	struct rproc *rproc;
	int idx;
	void __iomem *bar0;
	void __iomem *bootcmplt;
	void __iomem *pci_regs;
	void __iomem *pcistatset;
	void __iomem *ppc_info;

	bool ti;			/* running the ti stack */
	bool ddr_up;			/* the UBL has brought up the DDR */
	void __iomem *mbox;		/* ti: the status mailbox */
	void __iomem *link;		/* ti: the area of the hdxpci link */
	struct dm6467_link *aux;
	u8 *con;			/* ti: the console ring (host RAM) */
	dma_addr_t con_dma;
	u32 con_rd;
	unsigned int con_len;
	char con_line[256];

	__le32 *pbuf;			/* printf ring (host RAM) */
	dma_addr_t pbuf_dma;
	u32 prd;
	void *mproc, *sem;
	dma_addr_t mproc_dma, sem_dma;
	u8 *hctl, *hdata;		/* the host's receive rings */
	dma_addr_t hctl_dma, hdata_dma;
	unsigned int hctl_rd, hdata_rd;
	struct dhd_rxrec rxdata[RXDATA_LEN];	/* records of the data ring */
	unsigned int rxdata_head, rxdata_tail;
	void *rxpool;			/* the host buffers the DaVinci fills */
	dma_addr_t rxpool_dma;
	size_t rxpool_size;

	char *log;			/* the last LOG_BYTES of its printf */
	size_t log_head;
	spinlock_t log_lock;

	void __iomem *dctl, *ddata;	/* the DM6467's receive rings (BAR4) */
	unsigned int dctl_wr, ddata_wr;
	struct mutex tx_lock;
	unsigned int proc;		/* its ProcessorNum (the host is 0) */

	bool started;			/* it cannot be booted twice */
	bool running;
	struct delayed_work work;

	struct list_head clients;
	spinlock_t rxq_lock;
	wait_queue_head_t rxq_wait;
	struct miscdevice misc;
	char name[8];

	/* the terminal (dvterm) */
	u8 *dvt;
	dma_addr_t dvt_dma;
	wait_queue_head_t dvt_wait;
	struct mutex dvt_lock;
	struct miscdevice dvt_misc;
	char dvt_name[12];
};

static void dm6467_dvt_publish(struct dm6467 *d, void __iomem *desc);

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

static int dm_load_image_max(struct dm6467 *d, const char *name, u32 dst, size_t max)
{
	const struct firmware *fw;
	int ret;

	ret = request_firmware(&fw, name, &d->pdev->dev);
	if (ret)
		return ret;
	if (fw->size > max) {
		dev_err(&d->pdev->dev, "%s: %zu bytes do not fit at 0x%08x\n", name, fw->size, dst);
		ret = -EFBIG;
	} else {
		ret = dm_copy_to_ddr(d, dst, fw->data, fw->size);
	}
	release_firmware(fw);
	return ret;
}

static int dm_load_image(struct dm6467 *d, const char *name, u32 dst)
{
	return dm_load_image_max(d, name, dst, SIZE_MAX);
}

static u32 dm_read_ddr32be(struct dm6467 *d, u32 addr)
{
	void __iomem *p = pci_iomap_range(d->pdev, 4, addr - DM_DDR_BASE, 4);
	u32 v;

	if (!p)
		return 0;
	v = ioread32be(p);
	pci_iounmap(d->pdev, p);
	return v;
}

static bool dm6467_wants_ti(struct dm6467 *d)
{
	if (d->idx >= 0 && d->idx < DM_MAX && stack[d->idx] && !strcmp(stack[d->idx], "ti"))
		return true;
	return strstarts(d->rproc->firmware, DM_TI_PREFIX);
}

/* The UBL into the ARM RAM and the first release: the UBL brings up the DDR. */
static int dm6467_release_ubl(struct dm6467 *d, const struct firmware *fw)
{
	if (d->started) {
		dev_err(&d->pdev->dev, "the DM6467 cannot be reset from the host: power-cycle the HDX\n");
		return -EBUSY;
	}
	if (fw->size > 0x8000 - DM_ARM_RAM_ENTRY)
		return -EINVAL;

	memcpy_toio(d->bar0 + DM_ARM_RAM_ENTRY, fw->data, fw->size);
	wmb();			/* the UBL before its entry point */
	iowrite32(DM_ARM_RAM_ENTRY, d->bar0 + DM_BOOT_ADDR_REG);
	iowrite32(1, d->bootcmplt + DM_BOOTCMPLT_REG);
	d->started = true;
	msleep(200);			/* the factory waits 10 ms for the DDR */
	d->ddr_up = true;
	return 0;
}

/*
 * The ti stack: TI's PCI U-Boot, its boot script, the kernel and the
 * ramdisk, where TI's PCI boot puts them.  No ppc_info: 0x87FF0000 is CMEM
 * there.  The status mailbox and the control page of the link are cleared,
 * so that nothing stale is taken for the DaVinci's answer.
 */
static int dm6467_load_ti(struct dm6467 *d)
{
	u32 magic;
	int ret;

	memset_io(d->mbox, 0, DM_TI_MBOX_LOG);
	memset_io(d->link, 0, SZ_4K);

	/* where the DaVinci kernel's console goes (written before it boots) */
	memset(d->con, 0, DM_CON_LEN);
	d->con_rd = 0;
	d->con_len = 0;
	if (ti_console) {
		void __iomem *ci = d->link + (DM_TI_CONINFO - DM6467_LINK_BASE);

		iowrite32(1, ci + 4);
		iowrite32(lower_32_bits(d->con_dma), ci + 8);
		iowrite32(DM_CON_LEN, ci + 12);
		iowrite32(DM_CON_WIN, ci + 16);
		wmb();		/* everything before the magic */
		iowrite32(DM_CONINFO_MAGIC, ci);
	}
	ret = dm_load_image_max(d, DM_TI_FW_UBOOT, DM_ADDR_UBOOT, SZ_512K);
	if (!ret)
		ret = dm_load_image_max(d, DM_TI_FW_SCRIPT, DM_TI_ADDR_SCRIPT,
					DM_TI_ADDR_KERNEL - DM_TI_ADDR_SCRIPT);
	if (!ret)
		ret = dm_load_image_max(d, ti_kernel, DM_TI_ADDR_KERNEL,
					DM_TI_ADDR_RAMDISK - DM_TI_ADDR_KERNEL);
	if (!ret)
		ret = dm_load_image_max(d, DM_TI_FW_RAMDISK, DM_TI_ADDR_RAMDISK,
					DM_TI_MBOX - DM_TI_ADDR_RAMDISK);
	if (ret)
		return ret;

	magic = dm_read_ddr32be(d, DM_TI_ADDR_KERNEL);
	if (magic != 0x27051956) {
		dev_err(&d->pdev->dev, "the DDR does not read back (0x%08x): the UBL did not run\n",
			magic);
		return -EIO;
	}
	return 0;
}

/*
 * rproc->firmware is the UBL: into the ARM RAM and first release.  Then the
 * other images into the DDR (the UBL has brought it up by then) and, for
 * Polycom's stack, the ppc_info block that armipc.ko reads.
 */

/*
 * ppc_info as avload of the factory writes it (re/out/avc-dsp/dsp_ipc.c):
 * +0x10 its ProcessorNum, +0x18 the number of processors (with the host),
 * +0x1c/+0x20/+0x24 how many TriMedia, DM642 and DM6467, and a table of
 * every processor (+0x44 type, +0x94 memory BAR, +0xe4 MMIO BAR, 4 bytes per
 * processor): the host (type 0, its IMMR as the DM6467 sees it), then the
 * DSPs in the order of ipc.ko's init_module (TriMedia 1131:5405/5406, DM642
 * 104c:9065, DM6467 104c:b002), with ipc.ko's BARs (TriMedia and DM642:
 * BAR0/BAR1; DM6467: BAR4/BAR2).
 */
static void dm6467_proc_table(struct dm6467 *d)
{
	static const struct {
		u16 vendor, device;
		u8 type, mem, mmio;
	} kinds[] = {
		{ PCI_VENDOR_ID_PHILIPS, 0x5405, 1, 0, 1 },
		{ PCI_VENDOR_ID_PHILIPS, 0x5406, 1, 0, 1 },
		{ PCI_VENDOR_ID_TI, 0x9065, 2, 0, 1 },
		{ PCI_VENDOR_ID_TI, 0xb002, 3, 4, 2 },
	};
	unsigned int n = 1, cnt[4] = { };
	unsigned int i;

	iowrite32(0, d->ppc_info + 0x44);
	iowrite32(0, d->ppc_info + 0x94);
	iowrite32(HOST_MMIO_BASE, d->ppc_info + 0xe4);

	if (!factory_numbering) {
		d->proc = DM_PROC;
		iowrite32(DM_PROC, d->ppc_info + 0x10);
		iowrite32(2, d->ppc_info + 0x18);	/* host + this one */
		iowrite32(1, d->ppc_info + 0x24);	/* DavinciHD count */
		iowrite32(3, d->ppc_info + 0x44 + 4 * DM_PROC);
		iowrite32((u32)pci_resource_start(d->pdev, 4), d->ppc_info + 0x94 + 4 * DM_PROC);
		iowrite32((u32)pci_resource_start(d->pdev, 2), d->ppc_info + 0xe4 + 4 * DM_PROC);
		return;
	}

	d->proc = 0;
	for (i = 0; i < ARRAY_SIZE(kinds); i++) {
		struct pci_dev *p = NULL, *devs[DM_MAX_PROCS];
		unsigned int k, m = 0;

		/*
		 * In bus/slot order, not in the order of the PCI device list: a
		 * DM6467 reset with dm6467-reset.sh (remove + rescan) goes to the
		 * end of that list and would get another ProcessorNum.
		 */
		while ((p = pci_get_device(kinds[i].vendor, kinds[i].device, p))) {
			if (m < ARRAY_SIZE(devs))
				devs[m++] = pci_dev_get(p);
		}
		for (k = 1; k < m; k++) {
			struct pci_dev *t = devs[k];
			unsigned int j = k;

			while (j && pci_dev_id(devs[j - 1]) > pci_dev_id(t)) {
				devs[j] = devs[j - 1];
				j--;
			}
			devs[j] = t;
		}
		for (k = 0; k < m; k++) {
			p = devs[k];
			if (n < DM_MAX_PROCS) {
				iowrite32(kinds[i].type, d->ppc_info + 0x44 + 4 * n);
				iowrite32((u32)pci_resource_start(p, kinds[i].mem),
					  d->ppc_info + 0x94 + 4 * n);
				iowrite32((u32)pci_resource_start(p, kinds[i].mmio),
					  d->ppc_info + 0xe4 + 4 * n);
				if (p == d->pdev)
					d->proc = n;
				cnt[kinds[i].type]++;
				n++;
			}
			pci_dev_put(p);
		}
	}
	if (!d->proc) {		/* cannot happen: we are one of them */
		d->proc = DM_PROC;
		dev_warn(&d->pdev->dev, "not in the processor table\n");
	}
	iowrite32(d->proc, d->ppc_info + 0x10);
	iowrite32(n, d->ppc_info + 0x18);
	iowrite32(cnt[1], d->ppc_info + 0x1c);
	iowrite32(cnt[2], d->ppc_info + 0x20);
	iowrite32(cnt[3], d->ppc_info + 0x24);
	dev_info(&d->pdev->dev, "processor %u of %u (%u TriMedia, %u DM642, %u DM6467)\n",
		 d->proc, n, cnt[1], cnt[2], cnt[3]);
}

static int dm6467_load(struct rproc *rproc, const struct firmware *fw)
{
	struct dm6467 *d = rproc->priv;
	u32 magic;
	int ret;

	d->ti = dm6467_wants_ti(d);
	ret = dm6467_release_ubl(d, fw);
	if (ret)
		return ret;
	if (d->ti)
		return dm6467_load_ti(d);

	ret = dm_load_image(d, DM_FW_UBOOT, DM_ADDR_UBOOT);
	if (!ret)
		ret = dm_load_image(d, DM_FW_KERNEL, DM_ADDR_KERNEL);
	if (!ret)
		ret = dm_load_image(d, rootfs, DM_ADDR_ROOTFS);
	if (ret)
		return ret;

	magic = dm_read_ddr32be(d, DM_ADDR_KERNEL);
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
	d->hctl_rd = 0;
	d->hdata_rd = 0;
	memset_io(d->ppc_info, 0, DM_PPC_INFO_LEN);
	dm6467_proc_table(d);
	*(__le32 *)(d->mproc + MPROC_CTL(0, d->proc)) = cpu_to_le32((u32)d->hctl_dma);
	*(__le32 *)(d->mproc + MPROC_DATA(0, d->proc)) = cpu_to_le32((u32)d->hdata_dma);

	iowrite32(1, d->ppc_info + 0x00);			/* IPCVersion */
	iowrite32(hwtype, d->ppc_info + 0x04);
	iowrite32((u32)d->pbuf_dma, d->ppc_info + 0x28);
	iowrite32(PRINTF_WORDS, d->ppc_info + 0x2c);
	iowrite32(1, d->ppc_info + 0x30);			/* startup_flag */
	iowrite32((u32)d->mproc_dma, d->ppc_info + 0x34);
	iowrite32((u32)d->sem_dma, d->ppc_info + 0x38);
	wmb();
	dm6467_dvt_publish(d, d->ppc_info + DVT_DESC_POLYCOM);
	return 0;
}

static u32 dvt_get(struct dm6467 *d, unsigned int off)
{
	return le32_to_cpu(READ_ONCE(*(__le32 *)(d->dvt + off)));
}

static void dvt_set(struct dm6467 *d, unsigned int off, u32 v)
{
	WRITE_ONCE(*(__le32 *)(d->dvt + off), cpu_to_le32(v));
}

/* Empty rings and the descriptor where the DaVinci looks for them */
static void dm6467_dvt_publish(struct dm6467 *d, void __iomem *desc)
{
	if (!d->dvt)
		return;
	memset(d->dvt, 0, DVT_BYTES);
	dvt_set(d, 0x18, DVT_CMD_SIZE);
	dvt_set(d, 0x1c, DVT_OUT_SIZE);
	wmb();
	dvt_set(d, 0x00, DVT_MAGIC);
	iowrite32((u32)d->dvt_dma, desc + 4);
	iowrite32(DVT_BYTES, desc + 8);
	iowrite32(~(u32)d->dvt_dma, desc + 12);
	wmb();
	iowrite32(DVTD_MAGIC, desc);
}

/* One line of the DaVinci's printf into the log of debugfs */
static void dm6467_log(struct dm6467 *d, const char *msg, size_t max)
{
	size_t len = strnlen(msg, max), i;
	unsigned long flags;

	if (!d->log)
		return;
	spin_lock_irqsave(&d->log_lock, flags);
	for (i = 0; i < len; i++)
		d->log[d->log_head++ % LOG_BYTES] = msg[i];
	if (!len || msg[len - 1] != '\n')
		d->log[d->log_head++ % LOG_BYTES] = '\n';
	spin_unlock_irqrestore(&d->log_lock, flags);
}

static int dm6467_log_show(struct seq_file *m, void *unused)
{
	struct dm6467 *d = m->private;
	size_t head, start, n;
	unsigned long flags;
	char *buf;

	buf = kvmalloc(LOG_BYTES, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	spin_lock_irqsave(&d->log_lock, flags);
	head = d->log_head;
	n = min_t(size_t, head, LOG_BYTES);
	start = head - n;
	if (n && start % LOG_BYTES + n > LOG_BYTES) {
		size_t first = LOG_BYTES - start % LOG_BYTES;

		memcpy(buf, d->log + start % LOG_BYTES, first);
		memcpy(buf + first, d->log, n - first);
	} else if (n) {
		memcpy(buf, d->log + start % LOG_BYTES, n);
	}
	spin_unlock_irqrestore(&d->log_lock, flags);
	seq_write(m, buf, n);
	kvfree(buf);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(dm6467_log);

/*
 * "ipc" in debugfs: what the host shares with the DaVinci for Polycom's IPC
 * (ppc_info in its DDR, mproc_info and the host's rings in host RAM), to see
 * what the DaVinci reads when its ipcc_write() fails (e.g. after a reset by
 * dm6467-reset.sh: "ipc0: write … Operation not permitted" = the host's ring
 * in mproc_info reads 0, or rb_write() failed).
 */
static void dm6467_ring_show(struct seq_file *m, const char *name, const u8 *rb,
			     dma_addr_t dma, unsigned int rd, unsigned int size)
{
	unsigned int i;

	seq_printf(m, "%s ring @ %pad (rd %u, %u x 0x%x):\n  header:", name, &dma, rd,
		   RB_ENTRIES, size);
	if (!rb) {
		seq_puts(m, " (none)\n");
		return;
	}
	for (i = 0; i < 16; i++)
		seq_printf(m, " %08x", le32_to_cpu(((const __le32 *)rb)[i]));
	seq_puts(m, "\n  slot lengths:");
	for (i = 0; i < 8; i++)
		seq_printf(m, " %u", le32_to_cpu(*(const __le32 *)(rb + RB_HDR + i * size)));
	seq_puts(m, "\n");
}

static int dm6467_ipc_show(struct seq_file *m, void *unused)
{
	struct dm6467 *d = m->private;
	unsigned int i, n;

	seq_printf(m, "proc %u, pbuf %pad, mproc %pad, sem %pad\n",
		   d->proc, &d->pbuf_dma, &d->mproc_dma, &d->sem_dma);
	if (d->ppc_info) {
		seq_puts(m, "ppc_info:");
		for (i = 0; i < 0x44; i += 4)
			seq_printf(m, "%s%08x", i % 32 ? " " : "\n  ", ioread32(d->ppc_info + i));
		n = ioread32(d->ppc_info + 0x18);
		seq_puts(m, "\n  processors (type mem mmio):");
		for (i = 0; i < n && i < DM_MAX_PROCS; i++)
			seq_printf(m, "\n    %2u: %u %08x %08x", i, ioread32(d->ppc_info + 0x44 + 4 * i),
				   ioread32(d->ppc_info + 0x94 + 4 * i),
				   ioread32(d->ppc_info + 0xe4 + 4 * i));
		seq_puts(m, "\n");
	}
	if (d->mproc) {
		seq_puts(m, "mproc_info (non-zero):\n");
		for (i = 0; i < MPROC_BYTES; i += 4) {
			u32 v = le32_to_cpu(*(__le32 *)(d->mproc + i));
			unsigned int row, col;

			if (!v)
				continue;
			if (i < 0x50) {
				seq_printf(m, "  +%03x = %08x\n", i, v);
				continue;
			}
			row = (i - 0x50) / 0xF0;
			col = ((i - 0x50) % 0xF0) / 4;
			seq_printf(m, "  +%03x = %08x  %s(%u, %u)\n", i, v,
				   col < 20 ? "CTL" : col < 40 ? "DATA" : "?", row, col % 20);
		}
	}
	dm6467_ring_show(m, "host control", d->hctl, d->hctl_dma, d->hctl_rd, RB_CTL_SIZE);
	dm6467_ring_show(m, "host data", d->hdata, d->hdata_dma, d->hdata_rd, RB_DATA_SIZE);
	seq_printf(m, "DaVinci rings: control %s (wr %u), data %s (wr %u)\n",
		   d->dctl ? "mapped" : "-", d->dctl_wr, d->ddata ? "mapped" : "-", d->ddata_wr);
	return 0;
}

DEFINE_SHOW_ATTRIBUTE(dm6467_ipc);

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
		dm6467_log(d, (const char *)&d->pbuf[d->prd + 5], (n - 1) * 4);
		d->prd += n;
		d->pbuf[0] = cpu_to_le32(d->prd);
	}
}

static void dm6467_aux_release(struct device *dev)
{
	kfree(to_dm6467_link(to_auxiliary_dev(dev)));
}

/* The hdxpci network link of the ti stack, as an auxiliary device */
static void dm6467_add_link(struct dm6467 *d)
{
	struct dm6467_link *l;

	l = kzalloc(sizeof(*l), GFP_KERNEL);
	if (!l)
		return;
	l->adev.name = "hdxpci";
	l->adev.id = pci_dev_id(d->pdev);
	l->adev.dev.parent = &d->pdev->dev;
	l->adev.dev.release = dm6467_aux_release;
	l->pdev = d->pdev;
	l->idx = d->idx;
	l->irq = d->pdev->irq > 0 ? d->pdev->irq : 0;
	l->pci_regs = d->pci_regs;
	l->link = d->link;
	if (auxiliary_device_init(&l->adev)) {
		kfree(l);
		return;
	}
	if (auxiliary_device_add(&l->adev)) {
		auxiliary_device_uninit(&l->adev);
		return;
	}
	d->aux = l;
}

static void dm6467_del_link(struct dm6467 *d)
{
	if (!d->aux)
		return;
	auxiliary_device_delete(&d->aux->adev);
	auxiliary_device_uninit(&d->aux->adev);
	d->aux = NULL;
}

/* ti: the DaVinci kernel's console, line by line into the host's log */
static void dm6467_ti_console(struct dm6467 *d)
{
	__le32 *hdr = (__le32 *)d->con;
	u32 wr, size;

	if (le32_to_cpu(READ_ONCE(hdr[1])) != DM_CON_MAGIC)
		return;
	size = le32_to_cpu(READ_ONCE(hdr[3]));
	if (!size || size > DM_CON_SIZE || (size & (size - 1)))
		return;
	wr = le32_to_cpu(READ_ONCE(hdr[0]));
	dma_rmb();		/* the index before the data */
	if (wr - d->con_rd > size) {
		dev_warn(&d->pdev->dev, "console: %u bytes lost\n", wr - d->con_rd - size);
		d->con_rd = wr - size;
		d->con_len = 0;
	}
	for (; d->con_rd != wr; d->con_rd++) {
		char c = d->con[DM_CON_DATA + (d->con_rd & (size - 1))];

		if (c != '\n' && d->con_len < sizeof(d->con_line) - 1) {
			d->con_line[d->con_len++] = c;
			continue;
		}
		d->con_line[d->con_len] = '\0';
		dev_info(&d->pdev->dev, "dm6467.%d: %s\n", d->idx, d->con_line);
		d->con_len = 0;
		if (c != '\n')
			d->con_line[d->con_len++] = c;
	}
}

/* ti: second release and the 'HDXT' of the DaVinci's init (up to 60 s) */
static int dm6467_start_ti(struct dm6467 *d)
{
	int i;

	/* TI's own UBL jumps to the address at the end of the ARM RAM */
	if (strstr(d->rproc->firmware, "ubl_dm646x"))
		iowrite32(DM_ADDR_UBOOT, d->bar0 + DM_TI_ENTRY_REG);
	iowrite32(1, d->bootcmplt + DM_BOOTCMPLT_REG);
	for (i = 0; i < 600; i++) {
		dm6467_ti_console(d);
		if (ioread32(d->mbox) == DM_TI_MAGIC)
			break;
		msleep(100);
	}
	if (i == 600) {
		dev_err(&d->pdev->dev, "no 'HDXT' from the ti stack in 60 s\n");
		return -ETIMEDOUT;
	}
	dm6467_dvt_publish(d, d->mbox + DVT_DESC_TI);
	d->running = true;
	schedule_delayed_work(&d->work, 0);
	dev_info(&d->pdev->dev, "ti stack up after %d.%d s (stage %u)\n", i / 10, i % 10,
		 ioread32(d->mbox + 4));
	dm6467_add_link(d);
	return 0;
}

/* Second release and the handshake: printf[1] = 0x01020201 (up to 60 s). */
static int dm6467_start(struct rproc *rproc)
{
	struct dm6467 *d = rproc->priv;
	int i;

	if (d->ti)
		return dm6467_start_ti(d);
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
	dm6467_del_link(d);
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
	c = le32_to_cpu(READ_ONCE(*(__le32 *)(d->mproc + MPROC_CTL(d->proc, 0))));
	x = le32_to_cpu(READ_ONCE(*(__le32 *)(d->mproc + MPROC_DATA(d->proc, 0))));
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

/*
 * The host's data ring: in "mode 2" every slot is a record of 8 bytes, the
 * address (in host memory, the one the host gave with ProxyAllocMem) and
 * the length of what the DaVinci copied there.
 */
static void dm6467_rx_data(struct dm6467 *d)
{
	int guard = RB_ENTRIES;
	bool any = false;

	while (guard--) {
		u8 *slot = d->hdata + RB_HDR + d->hdata_rd * RB_DATA_SIZE;
		u32 len = le32_to_cpu(READ_ONCE(*(__le32 *)slot));
		unsigned long flags;

		if (!len)
			break;
		rmb();		/* the record after its length (written last) */
		if (len == 8) {
			spin_lock_irqsave(&d->rxq_lock, flags);
			if (d->rxdata_head - d->rxdata_tail < RXDATA_LEN) {
				struct dhd_rxrec *r = &d->rxdata[d->rxdata_head++ % RXDATA_LEN];

				r->phys = le32_to_cpu(*(__le32 *)(slot + 4));
				r->len = le32_to_cpu(*(__le32 *)(slot + 8));
				any = true;
			} else {
				dev_warn_ratelimited(&d->pdev->dev,
						     "nobody reads the data ring: dropping a record\n");
			}
			spin_unlock_irqrestore(&d->rxq_lock, flags);
		} else {
			dev_warn_ratelimited(&d->pdev->dev,
					     "data ring: a slot of %u bytes (not mode 2)\n", len);
		}
		WRITE_ONCE(*(__le32 *)slot, 0);
		d->hdata_rd = (d->hdata_rd + 1) % RB_ENTRIES;
	}
	if (any)
		wake_up_interruptible(&d->rxq_wait);
}

/* The DM6467 -> host doorbell is not wired up yet: poll the rings. */
static void dm6467_poll(struct work_struct *w)
{
	struct dm6467 *d = container_of(to_delayed_work(w), struct dm6467, work);

	if (!d->running)
		return;
	if (d->dvt && dvt_get(d, 0x0c) != dvt_get(d, 0x10))
		wake_up_interruptible(&d->dvt_wait);
	if (d->ti) {
		dm6467_ti_console(d);
		schedule_delayed_work(&d->work, msecs_to_jiffies(100));
		return;
	}
	dm6467_drain_printf(d);
	dm6467_find_rings(d);
	dm6467_rx_ctl(d);
	dm6467_rx_data(d);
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
	       (READ_ONCE(d->rxdata_head) != READ_ONCE(d->rxdata_tail) ? EPOLLPRI : 0) |
	       EPOLLOUT | EPOLLWRNORM;
}

static long dm6467_ioctl_rx(struct dm6467 *d, unsigned int cmd, void __user *arg)
{
	unsigned long flags;

	if (cmd == DHD_IOC_RXPOOL) {
		struct dhd_rxpool p = {
			.phys = d->rxpool_dma,
			.size = d->rxpool_size,
		};

		if (!d->rxpool)
			return -ENOMEM;
		return copy_to_user(arg, &p, sizeof(p)) ? -EFAULT : 0;
	}
	if (cmd == DHD_IOC_RXDATA) {
		struct dhd_rxrec r;

		spin_lock_irqsave(&d->rxq_lock, flags);
		if (d->rxdata_head == d->rxdata_tail) {
			spin_unlock_irqrestore(&d->rxq_lock, flags);
			return -EAGAIN;
		}
		r = d->rxdata[d->rxdata_tail++ % RXDATA_LEN];
		spin_unlock_irqrestore(&d->rxq_lock, flags);
		return copy_to_user(arg, &r, sizeof(r)) ? -EFAULT : 0;
	}
	return -ENOTTY;
}

static int dm6467_mmap(struct file *f, struct vm_area_struct *vma)
{
	struct dm6467 *d = dm_of_file(f);

	if (!d->rxpool)
		return -ENOMEM;
	return dma_mmap_coherent(&d->pdev->dev, vma, d->rxpool, d->rxpool_dma,
				 d->rxpool_size);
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

	if (cmd == DHD_IOC_RXPOOL || cmd == DHD_IOC_RXDATA)
		return dm6467_ioctl_rx(d, cmd, (void __user *)arg);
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

/* /dev/dvtermN: the terminal of the DaVinci */
static ssize_t dvt_read(struct file *f, char __user *buf, size_t count, loff_t *ppos)
{
	struct dm6467 *d = container_of(f->private_data, struct dm6467, dvt_misc);
	u32 wr, rd, pos, n;
	int ret;

	if (!d->dvt)
		return -ENODEV;
	for (;;) {
		wr = dvt_get(d, 0x0c);
		rd = dvt_get(d, 0x10);
		if (wr != rd)
			break;
		if (f->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible_timeout(d->dvt_wait,
				dvt_get(d, 0x0c) != dvt_get(d, 0x10), HZ / 5);
		if (ret < 0)
			return ret;
	}
	if (wr - rd > DVT_OUT_SIZE)	/* the DaVinci lapped us: skip ahead */
		rd = wr - DVT_OUT_SIZE;
	rmb();
	pos = rd % DVT_OUT_SIZE;
	n = min3((u32)count, wr - rd, (u32)DVT_OUT_SIZE - pos);
	if (copy_to_user(buf, d->dvt + DVT_OUT + pos, n))
		return -EFAULT;
	mb();
	dvt_set(d, 0x10, rd + n);
	return n;
}

static ssize_t dvt_write(struct file *f, const char __user *buf, size_t count, loff_t *ppos)
{
	struct dm6467 *d = container_of(f->private_data, struct dm6467, dvt_misc);
	u32 wr, rd, pos, n;
	int tries = 50;

	if (!d->dvt)
		return -ENODEV;
	mutex_lock(&d->dvt_lock);
	for (;;) {
		wr = dvt_get(d, 0x04);
		rd = dvt_get(d, 0x08);
		if (wr - rd < DVT_CMD_SIZE)
			break;
		mutex_unlock(&d->dvt_lock);
		if ((f->f_flags & O_NONBLOCK) || !tries--)
			return -EAGAIN;	/* nobody reads it: no dvtermd on the DaVinci */
		if (msleep_interruptible(20))
			return -ERESTARTSYS;
		mutex_lock(&d->dvt_lock);
	}
	pos = wr % DVT_CMD_SIZE;
	n = min3((u32)count, DVT_CMD_SIZE - (wr - rd), (u32)DVT_CMD_SIZE - pos);
	if (copy_from_user(d->dvt + DVT_CMD + pos, buf, n)) {
		mutex_unlock(&d->dvt_lock);
		return -EFAULT;
	}
	wmb();
	dvt_set(d, 0x04, wr + n);
	mutex_unlock(&d->dvt_lock);
	return n;
}

static __poll_t dvt_poll(struct file *f, poll_table *wait)
{
	struct dm6467 *d = container_of(f->private_data, struct dm6467, dvt_misc);
	__poll_t mask = EPOLLOUT | EPOLLWRNORM;

	poll_wait(f, &d->dvt_wait, wait);
	if (d->dvt && dvt_get(d, 0x0c) != dvt_get(d, 0x10))
		mask |= EPOLLIN | EPOLLRDNORM;
	return mask;
}

static const struct file_operations dvt_fops = {
	.owner = THIS_MODULE,
	.read = dvt_read,
	.write = dvt_write,
	.poll = dvt_poll,
	.llseek = noop_llseek,
};

static const struct file_operations dm6467_fops = {
	.owner = THIS_MODULE,
	.open = dm6467_open,
	.release = dm6467_release,
	.read = dm6467_read,
	.write = dm6467_write,
	.poll = dm6467_poll_fop,
	.unlocked_ioctl = dm6467_ioctl,
	.mmap = dm6467_mmap,
	.llseek = noop_llseek,
};

/* -------------------------------------------------------------------- */
/* state of the ti stack                                                 */

static ssize_t stack_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct dm6467 *d = dev_get_drvdata(dev);
	bool ti = d->started ? d->ti : dm6467_wants_ti(d);

	return sysfs_emit(buf, "%s\n", ti ? "ti" : "polycom");
}
static DEVICE_ATTR_RO(stack);

/* The mailbox of the DaVinci's init (tools/davinci/src/hdxmbox.c) */
static ssize_t ti_status_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct dm6467 *d = dev_get_drvdata(dev);

	if (!d->ti || !d->ddr_up)
		return sysfs_emit(buf, "off\n");
	if (ioread32(d->mbox) != DM_TI_MAGIC)
		return sysfs_emit(buf, "booting\n");
	return sysfs_emit(buf, "up stage=%u rc=%d log=%u seq=%u\n", ioread32(d->mbox + 4),
			  (int)ioread32(d->mbox + 8), ioread32(d->mbox + 0xc),
			  ioread32(d->mbox + 0x10));
}
static DEVICE_ATTR_RO(ti_status);

/* The ProcessorNum that the DaVinci was given: AddOutput between its channels */
static ssize_t ipc_proc_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct dm6467 *d = dev_get_drvdata(dev);

	if (!d->running || d->ti)
		return -ENODEV;
	return sysfs_emit(buf, "%u\n", d->proc);
}
static DEVICE_ATTR_RO(ipc_proc);

static struct attribute *dm6467_attrs[] = {
	&dev_attr_stack.attr,
	&dev_attr_ipc_proc.attr,
	&dev_attr_ti_status.attr,
	NULL
};
ATTRIBUTE_GROUPS(dm6467);

static int dm6467_ti_log_show(struct seq_file *m, void *unused)
{
	struct dm6467 *d = m->private;
	u32 len;
	char *buf;

	if (!d->ti || !d->ddr_up || ioread32(d->mbox) != DM_TI_MAGIC)
		return 0;
	len = min_t(u32, ioread32(d->mbox + 0xc), DM_TI_MBOX_LEN - DM_TI_MBOX_LOG);
	buf = kvmalloc(len, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	memcpy_fromio(buf, d->mbox + DM_TI_MBOX_LOG, len);
	seq_write(m, buf, strnlen(buf, len));
	kvfree(buf);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(dm6467_ti_log);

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
	spin_lock_init(&d->log_lock);
	INIT_LIST_HEAD(&d->clients);
	init_waitqueue_head(&d->rxq_wait);
	init_waitqueue_head(&d->dvt_wait);
	mutex_init(&d->dvt_lock);
	INIT_DELAYED_WORK(&d->work, dm6467_poll);

	d->bar0 = pcim_iomap_range(pdev, 0, 0, 0x8000);
	d->bootcmplt = pcim_iomap_range(pdev, 2, DM_BOOTCMPLT_OFF, 0x1000);
	d->pci_regs = pcim_iomap_range(pdev, 2, DM_PCI_REGS, 0x1000);
	d->ppc_info = pcim_iomap_range(pdev, 4, DM_PPC_INFO - DM_DDR_BASE, DM_PPC_INFO_LEN);
	d->mbox = pcim_iomap_range(pdev, 4, DM_TI_MBOX - DM_DDR_BASE, DM_TI_MBOX_LEN);
	d->link = pcim_iomap_range(pdev, 4, DM6467_LINK_BASE - DM_DDR_BASE, DM6467_LINK_SIZE);
	if (IS_ERR(d->bar0) || IS_ERR(d->bootcmplt) || IS_ERR(d->pci_regs) ||
	    IS_ERR(d->ppc_info) || IS_ERR(d->mbox) || IS_ERR(d->link))
		return -ENOMEM;
	d->pcistatset = d->pci_regs + (DM_PCISTATSET & 0xfff);

	{
		char rn[16];

		snprintf(rn, sizeof(rn), "dm6467-%d", d->idx);
		hdx_dsp_dma_attach(dev, rn);
	}
	/* the DM6467 sees host RAM 1:1 through its PCI windows */
	d->pbuf = dmam_alloc_coherent(dev, PRINTF_BYTES + DVT_BYTES, &d->pbuf_dma, GFP_KERNEL);
	if (d->pbuf) {
		d->dvt = (u8 *)d->pbuf + PRINTF_BYTES;
		d->dvt_dma = d->pbuf_dma + PRINTF_BYTES;
	}
	d->mproc = dmam_alloc_coherent(dev, MPROC_BYTES, &d->mproc_dma, GFP_KERNEL);
	d->sem = dmam_alloc_coherent(dev, SEM_BYTES, &d->sem_dma, GFP_KERNEL);
	d->hctl = dmam_alloc_coherent(dev, RB_BYTES(RB_CTL_SIZE), &d->hctl_dma, GFP_KERNEL);
	d->hdata = dmam_alloc_coherent(dev, RB_BYTES(RB_DATA_SIZE), &d->hdata_dma, GFP_KERNEL);
	d->con = dmam_alloc_coherent(dev, DM_CON_LEN, &d->con_dma, GFP_KERNEL);
	if (!d->pbuf || !d->mproc || !d->sem || !d->hctl || !d->hdata || !d->con)
		return -ENOMEM;
	d->log = devm_kzalloc(dev, LOG_BYTES, GFP_KERNEL);

	/*
	 * The buffers of the DaVinci -> host direction: allocated now, while
	 * the memory is not fragmented.  Without them only that direction is
	 * missing.
	 */
	d->rxpool_size = PAGE_ALIGN((size_t)rx_pool_kb * SZ_1K);
	if (d->rxpool_size)
		d->rxpool = dmam_alloc_coherent(dev, d->rxpool_size, &d->rxpool_dma,
						GFP_KERNEL);
	if (d->rxpool_size && !d->rxpool)
		dev_warn(dev, "no %zu KiB for the host buffers of the DaVinci\n",
			 d->rxpool_size / SZ_1K);

	pci_set_drvdata(pdev, d);

	snprintf(d->name, sizeof(d->name), "dhd%d", d->idx);
	d->misc.minor = MISC_DYNAMIC_MINOR;
	d->misc.name = d->name;
	d->misc.fops = &dm6467_fops;
	d->misc.parent = dev;
	ret = misc_register(&d->misc);
	if (ret)
		return ret;
	snprintf(d->dvt_name, sizeof(d->dvt_name), "dvterm%d", d->idx);
	d->dvt_misc.minor = MISC_DYNAMIC_MINOR;
	d->dvt_misc.name = d->dvt_name;
	d->dvt_misc.fops = &dvt_fops;
	d->dvt_misc.parent = dev;
	ret = misc_register(&d->dvt_misc);
	if (ret) {
		misc_deregister(&d->misc);
		return ret;
	}

	ret = devm_rproc_add(dev, rproc);
	if (ret) {
		misc_deregister(&d->dvt_misc);
		misc_deregister(&d->misc);
		return ret;
	}
	if (rproc->dbg_dir) {
		debugfs_create_file("ti_log", 0400, rproc->dbg_dir, d, &dm6467_ti_log_fops);
		debugfs_create_file("log", 0400, rproc->dbg_dir, d, &dm6467_log_fops);
		debugfs_create_file("ipc", 0400, rproc->dbg_dir, d, &dm6467_ipc_fops);
	}
	return 0;
}

static void dm6467_remove(struct pci_dev *pdev)
{
	struct dm6467 *d = pci_get_drvdata(pdev);

	dm6467_del_link(d);
	misc_deregister(&d->dvt_misc);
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
	.dev_groups = dm6467_groups,
};
module_pci_driver(dm6467_driver);

MODULE_FIRMWARE(DM_FW_UBL);
MODULE_FIRMWARE(DM_FW_UBOOT);
MODULE_FIRMWARE(DM_FW_KERNEL);
MODULE_FIRMWARE(DM_FW_ROOTFS);
MODULE_FIRMWARE(DM_TI_FW_UBOOT);
MODULE_FIRMWARE(DM_TI_FW_SCRIPT);
MODULE_FIRMWARE(DM_TI_FW_RAMDISK);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("TI DM6467 (DaVinci HD) remote processor driver for the Polycom HDX");
