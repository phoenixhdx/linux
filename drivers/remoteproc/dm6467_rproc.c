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
 * The same IPC is offered to other kernel drivers (include/linux/remoteproc/
 * dm6467.h, e.g. the H.264 encoder as a V4L2 device, hdx-dm6467-enc): one
 * in-kernel client per DM6467 gets every control message and every record
 * of the data ring by callback, sends messages, places data buffers and owns
 * the host pool while it is attached (then /dev/dhdN keeps its messages but
 * not the pool nor the data ring).
 *
 * The DM6467 has no reset line from the host, but its watchdog can do a Max
 * Reset (catálogo 21 §8.28, tools/dhd-boot/dm6467-reset2.sh): when a
 * DM6467 that was already released is booted again (rproc stop + start,
 * dm6467_rproc_reboot(), or a probe after the driver was reloaded) the
 * driver resets it that way first, restores its PCI configuration, and
 * boots it from scratch.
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
#include <linux/rwsem.h>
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

/*
 * A second piece of pool, only for the in-kernel client: the fixed DMA
 * region of a DM6467 (hdx-dsp-dma, 4 MiB) hands out power-of-two aligned
 * blocks, so after the 2 MiB pool and the rings there is room for 1 MiB
 * more, not for a pool of 3 MiB in one piece.  Two encoders x 16 buffers
 * of 76 KB in flight are 2.4 MB.
 */
static unsigned int rx_pool2_kb = 1024;
module_param(rx_pool2_kb, uint, 0444);
MODULE_PARM_DESC(rx_pool2_kb, "KiB of a second piece of pool for the in-kernel client");

/*
 * The pieces of the pool are allocated when something is going to use them
 * (dm6467_rproc_rxpool_alloc(), DHD_IOC_RXPOOL, mmap), and kept until the
 * device goes: the DaVinci holds their addresses.  Only an encoder uses
 * them, so the chips that do not encode (the third one never does) cost
 * nothing.  They come from the CMA, whose pages can be moved out of the way
 * also long after the boot; if there is no room the stream that needed them
 * fails with ENOMEM and the next one tries again.  rx_pool_lazy=0: both
 * pieces at probe, as it used to be.
 */
static bool rx_pool_lazy = true;
module_param(rx_pool_lazy, bool, 0444);
MODULE_PARM_DESC(rx_pool_lazy, "allocate the pool of the DaVinci when it is needed, not at probe");
MODULE_PARM_DESC(ti_console, "copy the kernel console of the ti stack to the host's log");

static bool park_on_remove = true;
module_param(park_on_remove, bool, 0644);
MODULE_PARM_DESC(park_on_remove, "reset a DM6467 (with the rule) when the driver lets it go, and leave it waiting for a host");

static unsigned int poll_ms = 20;
module_param(poll_ms, uint, 0644);
MODULE_PARM_DESC(poll_ms, "how often the IPC rings are looked at, in milliseconds");

static unsigned int client_poll_ms = 4;
module_param(client_poll_ms, uint, 0644);
MODULE_PARM_DESC(client_poll_ms, "the same while the in-kernel client asks for it (the encoder streaming)");

static bool peer_dma;
module_param(peer_dma, bool, 0644);
MODULE_PARM_DESC(peer_dma, "let another PCI master (a DM642) write in the buffer leased by the ti stack (default: no)");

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

/* the Max Reset by the watchdog (Timer 2, 0x01C21C00; SPRUEQ5) */
#define DM_WDT_PAGE		0x21000		/* BAR2: 0x01C21000 */
#define DM_WDT			0xC00
#define DM_WDT_TIM12		0x10
#define DM_WDT_TIM34		0x14
#define DM_WDT_PRD12		0x18
#define DM_WDT_PRD34		0x1C
#define DM_WDT_TCR		0x20
#define DM_WDT_TGCR		0x24
#define DM_WDT_WDTCR		0x28
#define DM_BOOTSTAT_BC		BIT(0)		/* 0x01C40010: released by the host */
/* the PCI module after a reset (dm6467-reset2.sh, the factory's values) */
#define DM_PCISLVCNTL		0x180
#define DM_PCIBAR0MSK		0x110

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

/*
 * ti: the cooperative reset (doc 33 section 10).  Two pages of the link area
 * of the DaVinci's DDR: CTL, where the host asks (cmd, arg, seq) and hdxctl.ko
 * on the DaVinci answers (state, ack, rc), and PARK, where the DaVinci's ARM
 * waits, with its MMU and caches off and nothing of the chip mastering the
 * PCI bus, for the host to reload its images and write "GO!!" and where to
 * jump (U-Boot): a warm boot with no reset, the chip never leaves the bus.
 */
#define DM_TI_CTL		0x878FE000u
#define DM_TI_PARK		0x878FF000u
#define DM_CTL_MAGIC		0x4C544348	/* "HCTL" */
#define DM_CTL_STATE		0x08		/* 0 idle 1 busy 2 done 3 error 4 quiescing 5 parking */
#define DM_CTL_ACK		0x0C
#define DM_CTL_RC		0x10
#define DM_CTL_STEP		0x14
#define DM_CTL_BEAT		0x18
#define DM_CTL_SEQ		0x40		/* host: last, after cmd and arg */
#define DM_CTL_CMD		0x44
#define DM_CTL_ARG		0x48
#define DM_CMD_APPS		1
#define DM_CMD_DSP		2
#define DM_CMD_PARK		3
#define DM_PARK_PRKD		0x444B5250	/* "PRKD": in the loop */
#define DM_PARK_GONE		0x454E4F47	/* "GONE": jumped */
#define DM_PARK_GO		0x21214F47	/* "GO!!" */
#define DM_PARK_QSCD		0x44435351	/* "QSCD": what the DaVinci saw when quiescing */
#define DM_PARK_BEAT		0x04
#define DM_PARK_GOW		0x08
#define DM_PARK_ENTRY		0x0C
/* what the host reads through BAR2 to check that the parked chip is quiet */
#define DM_B2_EDMA_CCSTAT	0x00640
#define DM_B2_EDMA_EER		0x01020
#define DM_B2_EDMA_TCSTAT(n)	(0x10100 + 0x400 * (n))
#define DM_B2_VPIF_CTRL(n)	(0x12004 + 4 * (n))
#define DM_B2_PSC		0x41000
#define DM_PSC_MDSTAT(n)	(0x800 + 4 * (n))
#define DM_PSC_MDCTL(n)		(0xA00 + 4 * (n))
#define DM_PCIHINTSET		0x020		/* in the PCI module page */
#define DM_PCIBINTSET		0x030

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
	void *rxpool2;			/* more of them, for the in-kernel client */
	dma_addr_t rxpool2_dma;
	size_t rxpool2_size;
	struct mutex rxpool_lock;	/* the allocation of the pieces */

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

	/* the in-kernel client (dm6467_rproc_attach()) */
	struct mutex kc_lock;		/* the client and its callbacks */
	const struct dm6467_client_ops *kc_ops;
	void *kc_priv;
	bool kc_fast;			/* the client wants client_poll_ms */
	unsigned int mods;		/* ProxyAllocMod sent since the last boot */
	unsigned long ddata_full;	/* its data ring was not taken in 50 ms */
	unsigned int boots;
	void __iomem *wdt;		/* BAR2: the watchdog timer */
	bool gone;			/* unbound: no more access to the BARs */
	bool in_reset;			/* the Max Reset: no access to its BARs */

	/* peer DMA: see dm6467_peer_block() */
	bool peer_ok;			/* only while the ti stack is up */
	u32 peer_boot;
	u32 peer_beat;
	unsigned long peer_beat_t;
	/* the ring: the beat as last read, when, and since when it may be stopped */
	u32 ring_beat;
	unsigned long ring_beat_t, ring_moved_t;
	bool parked;			/* ti: its ARM waits in PARK for a warm boot */
	u32 ti_kdcrc;			/* ti: data CRC of the uImage loaded (its .syms) */
};

/*
 * The rings are looked at from a high-priority workqueue: with the PPC busy
 * (hdx-mediad, the audio) a normal kworker answered the encoder late and
 * armavc aborted ("encidx is same as sendidx", measured 2026-11-10).
 */
static struct workqueue_struct *dm6467_wq;

static DEFINE_MUTEX(dm6467_devs_lock);
static struct dm6467 *dm6467_devs[DM_MAX];

static void dm6467_dvt_publish(struct dm6467 *d, void __iomem *desc);

/*
 * Peer DMA (dm6467_peer_block()).  One semaphore for the three chips, they
 * share the bus: read, a bounded transfer of a peer in flight; write, all
 * of the Max Reset of any of them.  peer_stuck: the master of a transfer
 * could not be stopped, so none of them may be parked nor reset.
 */
static DECLARE_RWSEM(dm6467_peer_sem);
static bool dm6467_peer_stuck;

static int dm6467_peer_block(struct dm6467 *d, const char *why);
static void dm6467_peer_allow(struct dm6467 *d);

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

/*
 * The Max Reset of a DM6467 that is running, without removing its PCI
 * device: what tools/dhd-boot/dm6467-reset2.sh does from user space
 * (catálogo 21 §8.28), step by step, with the same values.
 *   1. the configuration is saved;
 *   2. bus master off (memory decode on) and the watchdog (Timer 2) armed
 *      and fed a wrong key: the Max Reset;
 *   3. wait only through the configuration space: right after the reset
 *      the DaVinci clears its BARs and its command register (BOOTCFG mode 2,
 *      no EEPROM: it never answers "retry");
 *   4. the BARs and the command back by configuration, then through BAR2
 *      the factory's PCISLVCNTL and BAR masks, then the BARs again.
 * Each step goes to the kernel log ("dmreset:"), which reaches the PC by
 * netconsole: if the PPC hangs, the last line says on which access.
 */
static DEFINE_MUTEX(dm6467_reset_lock);	/* one reset at a time on the bus */

/* one line before each access of the reset (it goes out by netconsole before the access) */
#define DMR_TRACE(dev, fmt, ...) do {						\
	if (reset_trace)							\
		dev_info(dev, "dmreset: . " fmt "\n", ##__VA_ARGS__);		\
} while (0)

/*
 * The rule: a DM6467 is reset only when no PCI master can reach it.  The
 * truth is the hardware, not what a driver remembers (a reload of the
 * encoder module forgot the split chains, and the reset hung the PPC):
 *
 *   - the outbound windows of every other DM6467 (PCIADDSUB0..31 of its PCI
 *     module, 8 MiB each; the split encoder programs the 31st itself to the
 *     BAR4 of the other chip, armipc the 29th/30th to host memory; SPRUER2B
 *     §7, split-encoder-re.md) are read through its BAR2;
 *   - a window that falls on a BAR of the chip to reset is moved to the
 *     discard target and read back; if it does not read back, no reset;
 *   - the PPC stops looking at the chip (its work, its rings: rproc stop);
 *   - as a safety net, the other DM6467 lose their bus master while it
 *     lasts and the retry counter of the PI7C8150 above them is made finite.
 *
 * The discard target of a moved window: 8 MiB of host RAM aligned to 8 MiB
 * (a window is 8 MiB, so a single page is not enough: a write at any offset
 * of the window must land in it), taken from the CMA when needed (16 MiB to
 * find the alignment) and kept while some window points to it; if there is
 * no memory, an address no PCI target decodes (discard_pci: the write is
 * dropped with a master abort, a read gives all ones).
 */
#define DM_PCIADDSUB(n)		(0x314 + 4 * (n))
#define DM_WIN_SIZE		SZ_8M

static unsigned int discard_pci = 0x5f800000;
module_param(discard_pci, uint, 0644);
MODULE_PARM_DESC(discard_pci, "PCI address nobody decodes, where a window that points to a chip in reset goes when there is no RAM for it (8 MiB aligned)");

static bool discard_ram;
module_param(discard_ram, bool, 0644);
MODULE_PARM_DESC(discard_ram, "send the moved windows to 8 MiB of host RAM (16 MiB of CMA during the reset; the CMA is shared: off by default, they go to discard_pci)");

static bool reset_trace = true;
module_param(reset_trace, bool, 0644);
MODULE_PARM_DESC(reset_trace, "each access of the Max Reset to the kernel log first (netconsole: the last line says where it stopped)");

static unsigned int reset_settle_ms = 1000;
module_param(reset_settle_ms, uint, 0644);
MODULE_PARM_DESC(reset_settle_ms, "wait after the watchdog fires before the first read of the configuration space");

static unsigned int reset_bridge_retry = 0x00010000;
module_param(reset_bridge_retry, uint, 0644);
MODULE_PARM_DESC(reset_bridge_retry, "retry counter of the PI7C8150 above the DM6467 while one is reset (0: untouched; it is ~infinite, 0x01000000)");

static unsigned int coop_timeout_s = 40;
module_param(coop_timeout_s, uint, 0644);
MODULE_PARM_DESC(coop_timeout_s, "ti: how long the DaVinci may take to quiesce and park (cooperative reset)");

static unsigned int ti_boot_timeout_s = 60;
module_param(ti_boot_timeout_s, uint, 0644);
MODULE_PARM_DESC(ti_boot_timeout_s, "ti: how long to wait for the 'HDXT' of the DaVinci's init");

/* where the DaVinci kernel's printk buffer is (System.map-dm6467-hdx of tools/davinci) */
static unsigned int ti_klog_buf = 0x80409c40;	/* __log_buf */
module_param(ti_klog_buf, uint, 0644);
static unsigned int ti_klog_end = 0x8040978c;	/* log_end */
module_param(ti_klog_end, uint, 0644);
static unsigned int ti_klog_size = 16384;	/* CONFIG_LOG_BUF_SHIFT=14; 0: no dump */
module_param(ti_klog_size, uint, 0644);
MODULE_PARM_DESC(ti_klog_size, "ti: size of the DaVinci kernel's __log_buf: its tail goes to the log when the 'HDXT' does not come; the addresses come from <ti_kernel>.syms (same uImage data CRC), else from ti_klog_buf/ti_klog_end");

static bool coop_strict = true;
module_param(coop_strict, bool, 0644);
MODULE_PARM_DESC(coop_strict, "ti: no warm boot of a parked DaVinci that does not look quiet through BAR2 (it is left parked, bus master off)");

static bool coop_fallback;
module_param(coop_fallback, bool, 0644);
MODULE_PARM_DESC(coop_fallback, "ti: if the DaVinci does not park, reset it anyway with the Max Reset (and the rule); off: leave it as it is");

/* the windows moved for a reset: put back when it ends */
static struct dm_moved {
	struct pci_dev *o;
	int n;
	u32 old;
} dm_moved[3 * 32];
static int dm_nmoved;

static void *dm_discard;		/* the RAM of the discard target */
static dma_addr_t dm_discard_dma;
static struct device *dm_discard_dev;
static u32 dm_discard_bus;		/* 8 MiB aligned, inside dm_discard */

/*
 * An outbound window that leads nowhere: the discard address.  A window at 0
 * is NOT closed: it maps to PCI address 0, the PPC's low RAM (its kernel
 * text and vectors); a stray write of the EDMA, HDVICP or DSP through it
 * lands in the PPC's kernel (F2, 2026-11-25).  Both count as closed for the
 * checks; the host's quiesce parks every window at discard_pci.
 */
static bool dm_win_open(u32 w)
{
	return w && (w & ~(DM_WIN_SIZE - 1)) != (discard_pci & ~(DM_WIN_SIZE - 1));
}

/* The PCI module of a DM6467 (BAR2 + 0x1A000), ours or not (only read, and the windows) */
static void __iomem *dm_pci_module(struct pci_dev *o, bool *unmap)
{
	struct dm6467 *od = pci_get_drvdata(o);

	*unmap = false;
	if (o->driver && !strcmp(o->driver->name, KBUILD_MODNAME) && od && od->pci_regs && !od->gone)
		return od->pci_regs;
	if (pci_resource_len(o, 2) < DM_PCI_REGS + 0x1000)
		return NULL;
	*unmap = true;
	return ioremap(pci_resource_start(o, 2) + DM_PCI_REGS, 0x1000);
}

static bool dm_win_hits(struct pci_dev *x, u32 win)
{
	u64 lo = win & ~(DM_WIN_SIZE - 1), hi = lo + DM_WIN_SIZE;
	int b;

	if (!win)
		return false;
	for (b = 0; b < PCI_STD_NUM_BARS; b++) {
		resource_size_t s = pci_resource_start(x, b), n = pci_resource_len(x, b);

		if (n && lo < s + n && s < hi)
			return true;
	}
	return false;
}

/* The bus address of the discard target (0: none) */
static u32 dm_discard_target(struct device *dev)
{
	if (dm_discard)
		return dm_discard_bus;
	if (discard_ram) {
		dm_discard = dma_alloc_coherent(dev, 2 * DM_WIN_SIZE, &dm_discard_dma,
						GFP_KERNEL | __GFP_NOWARN);
		if (dm_discard) {
			dm_discard_dev = dev;
			dm_discard_bus = ALIGN((u32)dm_discard_dma, DM_WIN_SIZE);
			dev_info(dev, "dmreset: discard target in RAM at %08x\n", dm_discard_bus);
			return dm_discard_bus;
		}
		dev_warn(dev, "dmreset: no 16 MiB for the discard target: PCI %08x instead\n",
			 discard_pci);
	}
	return discard_pci & ~(DM_WIN_SIZE - 1);
}

/* Nobody points to the discard RAM any more: give it back */
static void dm_discard_release(void)
{
	struct pci_dev *o = NULL;
	int n;

	if (!dm_discard)
		return;
	while ((o = pci_get_device(PCI_VENDOR_ID_TI, 0xb002, o))) {
		bool unmap;
		void __iomem *r = dm_pci_module(o, &unmap);

		if (!r)
			continue;
		for (n = 0; n < 32; n++)
			if ((ioread32(r + DM_PCIADDSUB(n)) & ~(DM_WIN_SIZE - 1)) == dm_discard_bus) {
				if (unmap)
					iounmap(r);
				pci_dev_put(o);
				return;
			}
		if (unmap)
			iounmap(r);
	}
	dma_free_coherent(dm_discard_dev, 2 * DM_WIN_SIZE, dm_discard, dm_discard_dma);
	dm_discard = NULL;
}

/*
 * Every window of another DM6467 that reaches x goes to the discard target
 * (read back).  Returns how many were moved, or an error: then no reset.
 */
static int dm6467_fence(struct dm6467 *d)
{
	struct pci_dev *x = d->pdev, *o = NULL;
	struct device *dev = &x->dev;
	int moved = 0, n, ret = 0;

	while ((o = pci_get_device(PCI_VENDOR_ID_TI, 0xb002, o))) {
		void __iomem *r;
		bool unmap;

		if (o == x)
			continue;
		r = dm_pci_module(o, &unmap);
		if (!r) {
			dev_err(dev, "dmreset: cannot read the windows of %s\n", pci_name(o));
			ret = -EIO;
			break;
		}
		for (n = 0; n < 32; n++) {
			u32 w = ioread32(r + DM_PCIADDSUB(n)), t, back;

			if (w == 0xffffffff) {
				dev_err(dev, "dmreset: %s does not answer (window %d)\n", pci_name(o), n);
				ret = -EIO;
				break;
			}
			if (!dm_win_hits(x, w))
				continue;
			t = dm_discard_target(dev);
			iowrite32(t, r + DM_PCIADDSUB(n));
			back = ioread32(r + DM_PCIADDSUB(n));
			if ((back & ~(DM_WIN_SIZE - 1)) != t) {
				dev_err(dev, "dmreset: window %d of %s (%08x) did not move to %08x (reads %08x)\n",
					n, pci_name(o), w, t, back);
				ret = -EIO;
				break;
			}
			dev_info(dev, "dmreset: window %d of %s pointed to us (%08x): now %08x\n",
				 n, pci_name(o), w, t);
			if (dm_nmoved < ARRAY_SIZE(dm_moved)) {
				dm_moved[dm_nmoved].o = pci_dev_get(o);
				dm_moved[dm_nmoved].n = n;
				dm_moved[dm_nmoved++].old = w;
			}
			moved++;
		}
		if (unmap)
			iounmap(r);
		if (ret)
			break;
	}
	pci_dev_put(o);
	return ret ?: moved;
}

/*
 * The windows go back where their DSP had them (armipc reaches the doorbells
 * of the other processors through them: 10/11 point to the BAR2 of the
 * other DM6467), once the chip is out of the reset with the same BARs.
 */
static void dm6467_unfence(struct device *dev)
{
	int i;

	for (i = 0; i < dm_nmoved; i++) {
		struct dm_moved *m = &dm_moved[i];
		bool unmap;
		void __iomem *r = dm_pci_module(m->o, &unmap);

		if (r) {
			iowrite32(m->old, r + DM_PCIADDSUB(m->n));
			if (ioread32(r + DM_PCIADDSUB(m->n)) != m->old)
				dev_warn(dev, "dmreset: window %d of %s did not go back to %08x\n",
					 m->n, pci_name(m->o), m->old);
			if (unmap)
				iounmap(r);
		}
		pci_dev_put(m->o);
	}
	if (dm_nmoved)
		dev_info(dev, "dmreset: %d window(s) back\n", dm_nmoved);
	dm_nmoved = 0;
	dm_discard_release();
}

/* The outbound windows of a DM6467, for its clients (e.g. a split chain) */
int dm6467_rproc_windows(struct dm6467 *d, u32 *win, int n)
{
	int i;

	if (d->gone || d->in_reset)
		return -ENODEV;
	for (i = 0; i < n && i < 32; i++)
		win[i] = ioread32(d->pci_regs + DM_PCIADDSUB(i));
	return 0;
}
EXPORT_SYMBOL_GPL(dm6467_rproc_windows);

/* The number (0..2) of the DM6467 whose BAR an address falls in, or -1 */
int dm6467_rproc_addr_owner(u32 addr)
{
	struct pci_dev *o = NULL;

	while ((o = pci_get_device(PCI_VENDOR_ID_TI, 0xb002, o)))
		if (dm_win_hits(o, addr)) {
			int idx = PCI_SLOT(o->devfn) - 1;

			pci_dev_put(o);
			return idx;
		}
	return -1;
}
EXPORT_SYMBOL_GPL(dm6467_rproc_addr_owner);

static int __dm6467_hw_reset(struct dm6467 *d)
{
	static const u32 masks[] = {
		0xffff8000, 0xffff8000, 0xffc00000, 0xfffe0008, 0xf0000008, 0x00000000,
	};
	struct pci_dev *p = d->pdev, *o, *others[DM_MAX], *bridge = p->bus->self;
	struct device *dev = &p->dev;
	u32 bar[5], cl, id = 0, cmd = 0, b4 = 0, retry = 0;
	u16 others_cmd[DM_MAX];
	int i, nothers, fenced;

	if (!d->wdt)
		return -ENODEV;
	mutex_lock(&dm6467_reset_lock);
	d->in_reset = true;
	fenced = dm6467_fence(d);
	if (fenced < 0) {
		dm6467_unfence(dev);
		dev_err(dev, "dmreset: some PCI master may still reach this DM6467: not reset\n");
		d->in_reset = false;
		mutex_unlock(&dm6467_reset_lock);
		return fenced;
	}
	dev_info(dev, "dmreset: 0/4 no other DM6467 points to this one (%d window(s) moved)\n",
		 fenced);
	for (i = 0; i < 5; i++)
		pci_read_config_dword(p, PCI_BASE_ADDRESS_0 + 4 * i, &bar[i]);
	pci_read_config_dword(p, PCI_CACHE_LINE_SIZE, &cl);
	dev_info(dev, "dmreset: 1/4 BAR0..4 %08x %08x %08x %08x %08x, 0x0c %08x\n",
		 bar[0], bar[1], bar[2], bar[3], bar[4], cl);

	/*
	 * Nobody else may master the bus towards the chip in reset: the other
	 * DaVinci (the split encoder syncs every picture through the BAR4 of
	 * the other one) would get "retry" forever, and with the retry counter
	 * of the PI7C8150 at ~infinite the bus stays taken and the PPC hangs
	 * (twice at "2/4", 2026-11-10).  Their bus master off while it lasts.
	 */
	for (i = 0, o = NULL; (o = pci_get_device(PCI_VENDOR_ID_TI, 0xb002, o)); ) {
		u16 c;

		if (o == p || i >= ARRAY_SIZE(others))
			continue;
		pci_read_config_word(o, PCI_COMMAND, &c);
		if (!(c & PCI_COMMAND_MASTER))
			continue;
		pci_write_config_word(o, PCI_COMMAND, c & ~PCI_COMMAND_MASTER);
		others[i] = pci_dev_get(o);
		others_cmd[i++] = c;
	}
	nothers = i;
	/* safety net 2: a target that answers "retry" forever does not keep the bus */
	if (reset_bridge_retry && bridge && bridge->vendor == 0x12d8 && bridge->device == 0x8150) {
		pci_read_config_dword(bridge, 0x78, &retry);
		pci_write_config_dword(bridge, 0x78, reset_bridge_retry);
	} else {
		bridge = NULL;
	}
	dev_info(dev, "dmreset: 2/4 bus master off (and of %d other DM6467; bridge retries %08x -> %08x), Max Reset by the watchdog\n",
		 nothers, retry, bridge ? reset_bridge_retry : retry);
	if (bridge) {
		u32 bs = 0, ss = 0;

		DMR_TRACE(dev, "bridge %s status before", pci_name(bridge));
		pci_read_config_dword(bridge, 0x40, &bs);
		pci_read_config_dword(bridge, PCI_IO_BASE, &ss);	/* secondary status in 31:16 */
		DMR_TRACE(dev, "bridge 0x40 %08x, secondary status %04x", bs, ss >> 16);
	}
	DMR_TRACE(dev, "config: command = memory (bus master off)");
	pci_write_config_dword(p, PCI_COMMAND, PCI_COMMAND_MEMORY);
	DMR_TRACE(dev, "BAR2: the watchdog registers (Timer 2)");
	iowrite32(0, d->wdt + DM_WDT + DM_WDT_TCR);
	iowrite32(0, d->wdt + DM_WDT + DM_WDT_TGCR);
	iowrite32(0xb, d->wdt + DM_WDT + DM_WDT_TGCR);	/* watchdog, out of reset */
	iowrite32(0, d->wdt + DM_WDT + DM_WDT_TIM12);
	iowrite32(0, d->wdt + DM_WDT + DM_WDT_TIM34);
	iowrite32(0, d->wdt + DM_WDT + DM_WDT_PRD12);
	iowrite32(0, d->wdt + DM_WDT + DM_WDT_PRD34);
	DMR_TRACE(dev, "BAR2: the watchdog keys");
	iowrite32(0xa5c64000, d->wdt + DM_WDT + DM_WDT_WDTCR);
	iowrite32(0xda7e4000, d->wdt + DM_WDT + DM_WDT_WDTCR);
	/* read back before the wrong key: the posted writes are through */
	DMR_TRACE(dev, "BAR2: read back WDTCR (%08x expected with the keys)", 0);
	DMR_TRACE(dev, "BAR2: WDTCR reads %08x", ioread32(d->wdt + DM_WDT + DM_WDT_WDTCR));
	DMR_TRACE(dev, "BAR2: the wrong key (the reset fires)");
	iowrite32(0x00004000, d->wdt + DM_WDT + DM_WDT_WDTCR);	/* a wrong key: reset */
	DMR_TRACE(dev, "waiting %u ms before reading the configuration", reset_settle_ms);
	msleep(reset_settle_ms);

	for (i = 0; i < 50; i++) {
		if (i)
			msleep(200);
		DMR_TRACE(dev, "config read %d: id, command, BAR4", i);
		pci_read_config_dword(p, PCI_VENDOR_ID, &id);
		pci_read_config_dword(p, PCI_COMMAND, &cmd);
		pci_read_config_dword(p, PCI_BASE_ADDRESS_4, &b4);
		if (id == 0xb002104c && (b4 != bar[4] || cmd != PCI_COMMAND_MEMORY))
			break;
	}
	dev_info(dev, "dmreset: 3/4 after ~%u ms: id %08x cmd %08x BAR4 %08x\n",
		 reset_settle_ms + i * 200, id, cmd, b4);
	msleep(1000);

	dev_info(dev, "dmreset: 4/4 BARs and command back, PCI module through BAR2\n");
	pci_write_config_dword(p, PCI_CACHE_LINE_SIZE, cl);
	for (i = 0; i < 5; i++)
		pci_write_config_dword(p, PCI_BASE_ADDRESS_0 + 4 * i, bar[i]);
	/* BAR5 inside the reservation of BAR4, as the script */
	pci_write_config_dword(p, PCI_BASE_ADDRESS_5, bar[4] + 0x08000000);
	DMR_TRACE(dev, "config: command = memory");
	pci_write_config_dword(p, PCI_COMMAND, PCI_COMMAND_MEMORY);
	DMR_TRACE(dev, "BAR2: PCISLVCNTL");
	iowrite32(0x001f0001, d->pci_regs + DM_PCISLVCNTL);
	DMR_TRACE(dev, "BAR2: the BAR masks");
	for (i = 0; i < ARRAY_SIZE(masks); i++)
		iowrite32(masks[i], d->pci_regs + DM_PCIBAR0MSK + 4 * i);
	DMR_TRACE(dev, "config: the BARs again, command = memory + master");
	for (i = 0; i < 5; i++)
		pci_write_config_dword(p, PCI_BASE_ADDRESS_0 + 4 * i, bar[i]);
	pci_write_config_dword(p, PCI_BASE_ADDRESS_5, 0);
	pci_write_config_dword(p, PCI_COMMAND, PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER);
	pci_read_config_dword(p, PCI_COMMAND, &cmd);
	for (i = 0; i < nothers; i++) {
		pci_write_config_word(others[i], PCI_COMMAND, others_cmd[i]);
		pci_dev_put(others[i]);
	}
	if (bridge)
		pci_write_config_dword(bridge, 0x78, retry);
	d->in_reset = false;
	/* the others' windows back, and the discard RAM free */
	dm6467_unfence(dev);
	dev_info(dev, "dmreset: done, cmd %08x, BOOTSTAT %08x\n", cmd,
		 ioread32(d->bootcmplt + DM_BOOTCMPLT_REG));
	mutex_unlock(&dm6467_reset_lock);
	return 0;
}

/* A quiet bus: no peer writes in any DM6467 while one of them is reset */
static int dm6467_hw_reset(struct dm6467 *d)
{
	int ret = -EBUSY;

	down_write(&dm6467_peer_sem);
	if (!dm6467_peer_stuck)
		ret = __dm6467_hw_reset(d);
	up_write(&dm6467_peer_sem);
	return ret;
}

/* What the host keeps of the IPC of the previous boot: forget it */
static void dm6467_forget_ipc(struct dm6467 *d)
{
	struct dm6467_client *c;
	unsigned long flags;

	mutex_lock(&d->tx_lock);
	if (d->dctl)
		pci_iounmap(d->pdev, d->dctl);
	if (d->ddata)
		pci_iounmap(d->pdev, d->ddata);
	d->dctl = NULL;
	d->ddata = NULL;
	d->dctl_wr = 0;
	d->ddata_wr = 0;
	d->mods = 0;
	mutex_unlock(&d->tx_lock);
	spin_lock_irqsave(&d->rxq_lock, flags);
	d->rxdata_head = d->rxdata_tail = 0;
	list_for_each_entry(c, &d->clients, node)
		c->head = c->tail = 0;
	spin_unlock_irqrestore(&d->rxq_lock, flags);
	d->prd = 0;
}

/* the safe reset (doc 33 section 11): the only way to the Max Reset */
static int dm6467_reset_guarded(struct dm6467 *d);
static int dm6467_safe_reset(struct dm6467 *d, const char *why, bool automatic);
static void dm6467_safe_init(struct dm6467 *d);
static void dm6467_safe_exit(struct dm6467 *d);

/* The UBL into the ARM RAM and the first release: the UBL brings up the DDR. */
static int dm6467_release_ubl(struct dm6467 *d, const struct firmware *fw)
{
	u32 bootstat = ioread32(d->bootcmplt + DM_BOOTCMPLT_REG);
	int ret;

	if (d->started || (bootstat & DM_BOOTSTAT_BC)) {
		/* released before (by us or by a previous load of the driver) */
		dev_info(&d->pdev->dev, "already released (BOOTSTAT %08x): Max Reset first\n",
			 bootstat);
		ret = dm6467_reset_guarded(d);
		if (ret)
			return ret;
		d->started = false;
		d->ddr_up = false;
		dm6467_forget_ipc(d);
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
	/* the cooperative reset: no stale request; PARK only if nobody waits there */
	memset_io(d->link + (DM_TI_CTL - DM6467_LINK_BASE), 0, SZ_4K);
	/* the DDR keeps the lease of the previous boot, and its BUSY (whatever peer_dma is now) */
	memset_io(d->link + (DM6467_PEER_LEASE - DM6467_LINK_BASE), 0, SZ_4K);
	if (!d->parked)
		memset_io(d->link + (DM_TI_PARK - DM6467_LINK_BASE), 0, 0x100);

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
	d->ti_kdcrc = dm_read_ddr32be(d, DM_TI_ADDR_KERNEL + 24);	/* ih_dcrc */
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

	if (dm6467_peer_block(d, "load"))
		return -EBUSY;
	d->ti = dm6467_wants_ti(d);
	if (d->parked && d->ti) {
		/*
		 * Its ARM waits in PARK (cooperative reset): the DDR is up and the
		 * chip was never reset, so no UBL, no release, no Max Reset.
		 */
		dev_info(&d->pdev->dev, "coop: warm boot: TI images into the DDR, the ARM stays parked\n");
		return dm6467_load_ti(d);
	}
	d->parked = false;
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
	if (d->ppc_info && !d->in_reset && d->ddr_up) {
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
	seq_printf(m, "DaVinci rings: control %s (wr %u), data %s (wr %u, not taken %lu)\n",
		   d->dctl ? "mapped" : "-", d->dctl_wr, d->ddata ? "mapped" : "-", d->ddata_wr, d->ddata_full);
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

/*
 * ti: the 'HDXT' did not come.  What the host can still see without the
 * DaVinci's help: its PSC (every module's state), BOOTSTAT, PARK, and the
 * tail of its kernel's printk buffer read from its DDR through BAR4 (the
 * console over PCI may have stopped before the kernel did; the D-cache is
 * write-back, so the last lines may be missing).
 */
static void dm6467_ti_klog(struct dm6467 *d);

static void dm6467_ti_diag(struct dm6467 *d)
{
	struct device *dev = &d->pdev->dev;
	void __iomem *psc = pci_iomap_range(d->pdev, 2, DM_B2_PSC, 0x1000);
	char line[3 * 48 + 1];
	u32 i;

	if (psc) {
		for (i = 0; i < 48; i++)
			snprintf(line + 3 * i, 4, "%02x ", ioread32(psc + DM_PSC_MDSTAT(i)) & 0x1f);
		dev_info(dev, "diag: MDSTAT 0-47: %s\n", line);
		dev_info(dev, "diag: PTSTAT %08x MDCTL1 %08x MDCTL26-28 %08x %08x %08x\n",
			 ioread32(psc + 0x128), ioread32(psc + DM_PSC_MDCTL(1)),
			 ioread32(psc + DM_PSC_MDCTL(26)), ioread32(psc + DM_PSC_MDCTL(27)),
			 ioread32(psc + DM_PSC_MDCTL(28)));
		pci_iounmap(d->pdev, psc);
	}
	dev_info(dev, "diag: BOOTSTAT %08x PARK %08x beat %u, command %04x\n",
		 ioread32(d->bootcmplt + DM_BOOTCMPLT_REG),
		 ioread32(d->link + (DM_TI_PARK - DM6467_LINK_BASE)),
		 ioread32(d->link + (DM_TI_PARK - DM6467_LINK_BASE) + DM_PARK_BEAT),
		 ({ u16 c; pci_read_config_word(d->pdev, PCI_COMMAND, &c); c; }));
	dm6467_ti_klog(d);
}

/*
 * The addresses of __log_buf and log_end of the uImage that was loaded: from
 * "<ti_kernel>.syms" (tools/davinci/mksyms.sh: "dcrc <ih_dcrc>", "__log_buf
 * <virt>", "log_end <virt>", "log_buf_len <bytes>"), only if its dcrc is the
 * one of the image in the DDR; else the module parameters (built for one kernel).
 */
static void dm6467_ti_syms(struct dm6467 *d, u32 *buf, u32 *endp, u32 *size, char *from, size_t flen)
{
	const struct firmware *fw;
	char *name, *t, *t0, *l;
	u32 dcrc = 0, b = 0, e = 0, n = 0, v;
	char key[32];

	*buf = ti_klog_buf;
	*endp = ti_klog_end;
	*size = ti_klog_size;
	strscpy(from, "module parameters", flen);
	name = kasprintf(GFP_KERNEL, "%s.syms", ti_kernel);
	if (!name)
		return;
	if (request_firmware_direct(&fw, name, &d->pdev->dev)) {
		dev_info(&d->pdev->dev, "diag: no %s: __log_buf from the module parameters (may be another kernel)\n", name);
		kfree(name);
		return;
	}
	t0 = kstrndup(fw->data, fw->size, GFP_KERNEL);
	release_firmware(fw);
	t = t0;
	while (t && (l = strsep(&t, "\n")) != NULL) {
		if (sscanf(l, "%31s %x", key, &v) != 2)
			continue;
		if (!strcmp(key, "dcrc"))
			dcrc = v;
		else if (!strcmp(key, "__log_buf"))
			b = v - 0xC0000000u + DM_DDR_BASE;
		else if (!strcmp(key, "log_end"))
			e = v - 0xC0000000u + DM_DDR_BASE;
		else if (!strcmp(key, "log_buf_len"))
			n = v;
	}
	if (dcrc != d->ti_kdcrc || !b || !e) {
		dev_info(&d->pdev->dev, "diag: %s is for another uImage (dcrc %08x, loaded %08x)\n",
			 name, dcrc, d->ti_kdcrc);
	} else {
		*buf = b;
		*endp = e;
		if (n)
			*size = n;
		strscpy(from, name, flen);
	}
	kfree(t0);
	kfree(name);
}

/*
 * The DaVinci kernel's printk buffer, read through BAR4.  log_end may be
 * stale (write-back D-cache: a hot variable can stay in the cache), so the
 * text is also taken from the buffer itself: the last non-NUL bytes (a fresh
 * kernel has not wrapped its 16 KiB yet).
 */
static void dm6467_ti_klog(struct dm6467 *d)
{
	struct device *dev = &d->pdev->dev;
	void __iomem *lb, *b4;
	u32 buf, endp, size, end = 0, last, n, i, j;
	char from[96];
	char *t;

	dm6467_ti_syms(d, &buf, &endp, &size, from, sizeof(from));
	if (!size || (size & (size - 1)) || size > SZ_1M || buf < DM_DDR_BASE ||
	    endp < DM_DDR_BASE || buf - DM_DDR_BASE + size > SZ_128M)
		return;
	b4 = pci_iomap_range(d->pdev, 4, endp - DM_DDR_BASE, 4);
	if (b4) {
		end = ioread32(b4);
		pci_iounmap(d->pdev, b4);
	}
	t = kvmalloc(size + 1, GFP_KERNEL);
	lb = pci_iomap_range(d->pdev, 4, buf - DM_DDR_BASE, size);
	if (!t || !lb) {
		kvfree(t);
		if (lb)
			pci_iounmap(d->pdev, lb);
		return;
	}
	memcpy_fromio(t, lb, size);
	pci_iounmap(d->pdev, lb);
	for (last = size; last && !t[last - 1]; last--)
		;
	dev_info(dev, "diag: DaVinci __log_buf %08x (%s): log_end %u, %u bytes of text in the buffer\n",
		 buf, from, end, last);
	n = min_t(u32, last, 2048);
	for (i = last - n; i < last; i++)
		if (t[i] != '\n' && (t[i] < 0x20 || t[i] > 0x7e))
			t[i] = '.';
	for (i = last - n, j = i; i <= last; i++) {
		if (i == last || t[i] == '\n') {
			t[i] = 0;
			if (i > j)
				dev_info(dev, "diag: klog: %s\n", t + j);
			j = i + 1;
		}
	}
	kvfree(t);
}

/* ti: second release and the 'HDXT' of the DaVinci's init (up to 60 s) */
static int dm6467_start_ti(struct dm6467 *d)
{
	int i;

	if (d->parked) {
		void __iomem *pk = d->link + (DM_TI_PARK - DM6467_LINK_BASE);
		u16 cmd;

		/* its master back (the console ring comes first), then where to go */
		pci_read_config_word(d->pdev, PCI_COMMAND, &cmd);
		pci_write_config_word(d->pdev, PCI_COMMAND, cmd | PCI_COMMAND_MEMORY | PCI_COMMAND_MASTER);
		iowrite32(DM_ADDR_UBOOT, pk + DM_PARK_ENTRY);
		wmb();
		iowrite32(DM_PARK_GO, pk + DM_PARK_GOW);
		d->parked = false;
		for (i = 0; i < 100 && ioread32(pk) != DM_PARK_GONE; i++)
			msleep(20);
		if (ioread32(pk) != DM_PARK_GONE) {
			dev_err(&d->pdev->dev, "coop: the parked ARM did not take the GO (PARK %08x, beat %u)\n",
				ioread32(pk), ioread32(pk + DM_PARK_BEAT));
			return -ETIMEDOUT;
		}
		dev_info(&d->pdev->dev, "coop: GO taken after %d ms: U-Boot at %08x\n", i * 20, DM_ADDR_UBOOT);
	} else {
		/* TI's own UBL jumps to the address at the end of the ARM RAM */
		if (strstr(d->rproc->firmware, "ubl_dm646x"))
			iowrite32(DM_ADDR_UBOOT, d->bar0 + DM_TI_ENTRY_REG);
		iowrite32(1, d->bootcmplt + DM_BOOTCMPLT_REG);
	}
	for (i = 0; i < ti_boot_timeout_s * 10; i++) {
		dm6467_ti_console(d);
		if (ioread32(d->mbox) == DM_TI_MAGIC)
			break;
		msleep(100);
	}
	if (ioread32(d->mbox) != DM_TI_MAGIC) {
		dev_err(&d->pdev->dev, "no 'HDXT' from the ti stack in %u s\n", ti_boot_timeout_s);
		dm6467_ti_diag(d);
		return -ETIMEDOUT;
	}
	dm6467_dvt_publish(d, d->mbox + DVT_DESC_TI);
	d->running = true;
	queue_delayed_work(dm6467_wq, &d->work, 0);
	dev_info(&d->pdev->dev, "ti stack up after %d.%d s (stage %u)\n", i / 10, i % 10,
		 ioread32(d->mbox + 4));
	dm6467_add_link(d);
	dm6467_peer_allow(d);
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
	d->boots++;
	d->running = true;
	dev_info(&d->pdev->dev, "DM6467 running (handshake after %d.%d s)\n", i / 10, i % 10);
	queue_delayed_work(dm6467_wq, &d->work, 0);
	return 0;
}

static int dm6467_stop(struct rproc *rproc)
{
	struct dm6467 *d = rproc->priv;

	dm6467_peer_block(d, "stop");
	/* no host-controlled reset: just stop talking to it */
	dm6467_del_link(d);
	d->running = false;
	cancel_delayed_work_sync(&d->work);
	/* nothing goes to its rings any more (it may be reset next) */
	if (!d->ti)
		dm6467_forget_ipc(d);
	if (d->parked)
		dev_info(&d->pdev->dev, "stopped: the DM6467's ARM waits parked for a warm boot\n");
	else
		dev_info(&d->pdev->dev, "stopped: the DM6467 keeps running until it is booted again (Max Reset)\n");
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
	char m[RB_CTL_SIZE - 4 + 1];

	while (guard--) {
		u8 *slot = d->hctl + RB_HDR + d->hctl_rd * RB_CTL_SIZE;
		u32 len = le32_to_cpu(READ_ONCE(*(__le32 *)slot));
		unsigned long flags;

		if (!len)
			break;
		rmb();
		len = min_t(u32, len, RB_CTL_SIZE - 4);
		if (d->kc_ops) {
			memcpy(m, slot + 4, len);
			m[len] = '\0';
		}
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
		/* the in-kernel client: after the slot is given back */
		if (d->kc_ops && d->kc_ops->msg)
			d->kc_ops->msg(d->kc_priv, m, strnlen(m, len));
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
		if (len == 8 && d->kc_ops) {
			u32 phys = le32_to_cpu(*(__le32 *)(slot + 4));
			u32 rlen = le32_to_cpu(*(__le32 *)(slot + 8));

			WRITE_ONCE(*(__le32 *)slot, 0);
			d->hdata_rd = (d->hdata_rd + 1) % RB_ENTRIES;
			if (d->kc_ops->data)
				d->kc_ops->data(d->kc_priv, phys, rlen);
			continue;
		}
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
	unsigned int ms;

	if (!d->running)
		return;
	if (d->dvt && dvt_get(d, 0x0c) != dvt_get(d, 0x10))
		wake_up_interruptible(&d->dvt_wait);
	if (d->ti) {
		dm6467_ti_console(d);
		queue_delayed_work(dm6467_wq, &d->work, msecs_to_jiffies(100));
		return;
	}
	dm6467_drain_printf(d);
	dm6467_find_rings(d);
	mutex_lock(&d->kc_lock);
	dm6467_rx_ctl(d);
	dm6467_rx_data(d);
	ms = d->kc_ops && d->kc_fast ? client_poll_ms : poll_ms;
	mutex_unlock(&d->kc_lock);
	queue_delayed_work(dm6467_wq, &d->work, msecs_to_jiffies(ms ?: 1));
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

/* One control message (len bytes with its NUL) into the DaVinci's ring */
static int dm6467_send_msg(struct dm6467 *d, const char *msg, size_t len)
{
	void __iomem *slot;

	mutex_lock(&d->tx_lock);
	if (!d->dctl || d->gone) {
		mutex_unlock(&d->tx_lock);
		return -EAGAIN;
	}
	slot = d->dctl + RB_HDR + d->dctl_wr * RB_CTL_SIZE;
	memcpy_toio(slot + 4, msg, len);	/* data first, then the length */
	wmb();
	iowrite32(len, slot);
	d->dctl_wr = (d->dctl_wr + 1) % RB_ENTRIES;
	dm6467_doorbell(d);
	/* a module created on the DaVinci: there is a chain nobody else knows */
	if (strstr(msg, " CALL ProxyAllocMod "))
		d->mods++;
	mutex_unlock(&d->tx_lock);
	return 0;
}

/*
 * A data buffer for the DaVinci ("mode 2"): the bytes into its DDR at phys,
 * then the record {phys, len} into its data ring.
 */
static int dm6467_send_data_ring(struct dm6467 *d, u32 phys, const u32 *bufs, unsigned int nbufs,
				 const void *buf, size_t len)
{
	void __iomem *dst, *slot;
	__le32 rec[2];
	u32 off;
	int ret = 0, i;

	mutex_lock(&d->tx_lock);
	if (!d->ddata || d->gone) {
		ret = -EAGAIN;
		goto unlock;
	}
	slot = d->ddata + RB_HDR + d->ddata_wr * RB_DATA_SIZE;
	/*
	 * The slot must have been taken by the DaVinci (it clears the length):
	 * if not, the record 64 messages ago is still unread, and so is the
	 * buffer it points to.
	 */
	for (i = 0; i < 100 && ioread32(slot); i++)
		usleep_range(500, 1000);
	if (i == 100) {
		d->ddata_full++;
		dev_warn_ratelimited(&d->pdev->dev, "the DaVinci does not take its data ring\n");
	}
	if (bufs)	/* a buffer of the DaVinci per slot: free when the slot is */
		phys = bufs[d->ddata_wr % nbufs];
	off = phys - DM_DDR_BASE;
	if (phys < DM_DDR_BASE || !len || len > SZ_1M ||
	    off + len > pci_resource_len(d->pdev, 4)) {
		ret = -EINVAL;
		goto unlock;
	}
	dst = pci_iomap_range(d->pdev, 4, off, len);
	if (!dst) {
		ret = -ENOMEM;
		goto unlock;
	}
	memcpy_toio(dst, buf, len);
	pci_iounmap(d->pdev, dst);
	rec[0] = cpu_to_le32(phys);
	rec[1] = cpu_to_le32(len);
	wmb();				/* the buffer before the record */
	memcpy_toio(slot + 4, rec, sizeof(rec));
	wmb();
	iowrite32(sizeof(rec), slot);
	d->ddata_wr = (d->ddata_wr + 1) % RB_ENTRIES;
	dm6467_doorbell(d);
unlock:
	mutex_unlock(&d->tx_lock);
	return ret;
}

static int dm6467_send_data_buf(struct dm6467 *d, u32 phys, const void *buf, size_t len)
{
	return dm6467_send_data_ring(d, phys, NULL, 0, buf, len);
}

static ssize_t dm6467_write(struct file *f, const char __user *ubuf, size_t n, loff_t *off)
{
	struct dm6467 *d = dm_of_file(f);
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
	ret = dm6467_send_msg(d, msg, len);
	return ret ? ret : n;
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

/* A piece of the pool (0: the one of /dev/dhdN, 1: the extra one), allocated once */
static int dm6467_rxpool_get(struct dm6467 *d, int seg)
{
	void **va = seg ? &d->rxpool2 : &d->rxpool;
	dma_addr_t *dma = seg ? &d->rxpool2_dma : &d->rxpool_dma;
	size_t size = seg ? d->rxpool2_size : d->rxpool_size;
	int ret = 0;

	if (!size)
		return -ENOMEM;
	mutex_lock(&d->rxpool_lock);
	if (!*va) {
		*va = dmam_alloc_coherent(&d->pdev->dev, size, dma, GFP_KERNEL);
		if (*va) {
			dev_info(&d->pdev->dev, "piece %d of the host pool: %zu KiB at %pad\n",
				 seg, size / SZ_1K, dma);
		} else {
			dev_warn(&d->pdev->dev, "no %zu KiB for piece %d of the host pool\n",
				 size / SZ_1K, seg);
			ret = -ENOMEM;
		}
	}
	mutex_unlock(&d->rxpool_lock);
	return ret;
}

static long dm6467_ioctl_rx(struct dm6467 *d, unsigned int cmd, void __user *arg)
{
	unsigned long flags;
	int ret;

	/* the pool and the data ring belong to the in-kernel client then */
	if (READ_ONCE(d->kc_ops))
		return -EBUSY;
	if (cmd == DHD_IOC_RXPOOL) {
		struct dhd_rxpool p;

		ret = dm6467_rxpool_get(d, 0);
		if (ret)
			return ret;
		p.phys = d->rxpool_dma;
		p.size = d->rxpool_size;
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
	int ret;

	if (READ_ONCE(d->kc_ops))
		return -EBUSY;
	ret = dm6467_rxpool_get(d, 0);
	if (ret)
		return ret;
	return dma_mmap_coherent(&d->pdev->dev, vma, d->rxpool, d->rxpool_dma,
				 d->rxpool_size);
}

static long dm6467_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	struct dm6467 *d = dm_of_file(f);
	struct dhd_input in;
	u8 *buf;
	long ret;

	if (cmd == DHD_IOC_RXPOOL || cmd == DHD_IOC_RXDATA)
		return dm6467_ioctl_rx(d, cmd, (void __user *)arg);
	if (cmd != DHD_IOC_INPUT)
		return -ENOTTY;
	if (copy_from_user(&in, (void __user *)arg, sizeof(in)))
		return -EFAULT;
	if (!in.len || in.len > SZ_1M)
		return -EINVAL;

	buf = kvmalloc(in.len, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	if (copy_from_user(buf, u64_to_user_ptr(in.data), in.len))
		ret = -EFAULT;
	else
		ret = dm6467_send_data_buf(d, in.phys, buf, in.len);
	kvfree(buf);
	return ret;
}

/* -------------------------------------------------------------------- */
/* the in-kernel interface (include/linux/remoteproc/dm6467.h)           */

/**
 * dm6467_rproc_get - the DM6467 #idx, for a function driver
 * @idx: 0..2 (its PCI slot - 1, the N of /dev/dhdN)
 *
 * Return: the DM6467 or NULL.  The reference keeps the structure (not the
 * device: unbinding it while a client is attached makes the calls fail).
 */
struct dm6467 *dm6467_rproc_get(int idx)
{
	struct dm6467 *d = NULL;

	if (idx < 0 || idx >= DM_MAX)
		return NULL;
	mutex_lock(&dm6467_devs_lock);
	if (dm6467_devs[idx]) {
		d = dm6467_devs[idx];
		get_device(&d->rproc->dev);
	}
	mutex_unlock(&dm6467_devs_lock);
	return d;
}
EXPORT_SYMBOL_GPL(dm6467_rproc_get);

void dm6467_rproc_put(struct dm6467 *d)
{
	if (d)
		put_device(&d->rproc->dev);
}
EXPORT_SYMBOL_GPL(dm6467_rproc_put);

/**
 * dm6467_rproc_attach - become the in-kernel client of a DM6467
 * @d: the DM6467
 * @ops: the callbacks, called from the work that polls the rings (process
 *	context, one at a time, in the order of the rings); they may send but
 *	must not wait for an answer of the DaVinci nor for anything that waits
 *	for one (dm6467_rproc_reboot() waits for the callbacks to finish)
 * @priv: their argument
 *
 * Return: 0, or -EBUSY if there is another one.
 */
int dm6467_rproc_attach(struct dm6467 *d, const struct dm6467_client_ops *ops, void *priv)
{
	int ret = 0;

	mutex_lock(&d->kc_lock);
	if (d->kc_ops) {
		ret = -EBUSY;
	} else {
		d->kc_priv = priv;
		WRITE_ONCE(d->kc_ops, ops);
	}
	mutex_unlock(&d->kc_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(dm6467_rproc_attach);

/**
 * dm6467_rproc_set_fast - how often the rings are looked at for the client
 * @d: the DM6467
 * @fast: true: every client_poll_ms (4 ms: a stream, the RPC of a chain);
 *	false: every poll_ms (20 ms), what an idle DaVinci needs
 */
void dm6467_rproc_set_fast(struct dm6467 *d, bool fast)
{
	if (READ_ONCE(d->kc_fast) == fast)
		return;
	WRITE_ONCE(d->kc_fast, fast);
	if (fast && d->running)
		mod_delayed_work(dm6467_wq, &d->work, 0);
}
EXPORT_SYMBOL_GPL(dm6467_rproc_set_fast);

/* No callback runs after this returns. */
void dm6467_rproc_detach(struct dm6467 *d)
{
	mutex_lock(&d->kc_lock);
	WRITE_ONCE(d->kc_ops, NULL);
	d->kc_fast = false;
	d->kc_priv = NULL;
	mutex_unlock(&d->kc_lock);
}
EXPORT_SYMBOL_GPL(dm6467_rproc_detach);

/* Polycom's stack running and its IPC rings found: messages can be sent */
bool dm6467_rproc_ipc_up(struct dm6467 *d)
{
	return !d->gone && d->running && !d->ti && READ_ONCE(d->dctl) && READ_ONCE(d->ddata);
}
EXPORT_SYMBOL_GPL(dm6467_rproc_ipc_up);

/* Its ProcessorNum (AddOutput between its own channels) */
unsigned int dm6467_rproc_proc(struct dm6467 *d)
{
	return d->proc;
}
EXPORT_SYMBOL_GPL(dm6467_rproc_proc);

/* How many ProxyAllocMod anybody sent since it booted: a chain was built */
unsigned int dm6467_rproc_mods(struct dm6467 *d)
{
	return READ_ONCE(d->mods);
}
EXPORT_SYMBOL_GPL(dm6467_rproc_mods);

/* How many times it booted since the driver was bound */
unsigned int dm6467_rproc_boots(struct dm6467 *d)
{
	return READ_ONCE(d->boots);
}
EXPORT_SYMBOL_GPL(dm6467_rproc_boots);

/**
 * dm6467_rproc_send - one control message of Polycom's text RPC
 * @d: the DM6467
 * @msg: the text (sent with its NUL)
 */
int dm6467_rproc_send(struct dm6467 *d, const char *msg)
{
	size_t len = strlen(msg) + 1;

	if (len > RB_CTL_SIZE - 4)
		return -EINVAL;
	return dm6467_send_msg(d, msg, len);
}
EXPORT_SYMBOL_GPL(dm6467_rproc_send);

/**
 * dm6467_rproc_send_data - a message by the data channel ("mode 2")
 * @d: the DM6467
 * @phys: a buffer of the DaVinci (its DDR) where the bytes go
 * @buf: the bytes
 * @len: how many
 *
 * What DHD_IOC_INPUT does: e.g. ProxyReturnBuf, which the DaVinci only
 * honours by this channel.
 */
int dm6467_rproc_send_data(struct dm6467 *d, u32 phys, const void *buf, size_t len)
{
	return dm6467_send_data_buf(d, phys, buf, len);
}
EXPORT_SYMBOL_GPL(dm6467_rproc_send_data);

/**
 * dm6467_rproc_send_data_ring - the same, with a buffer of the DaVinci per slot
 * @d: the DM6467
 * @bufs: buffers of the DaVinci; the message goes to bufs[slot % nbufs]
 * @nbufs: how many (64, one per slot of the ring, makes the reuse safe:
 *	a buffer is written again only when the DaVinci took the record
 *	that pointed to it)
 * @buf: the bytes
 * @len: how many
 *
 * With a fixed set of buffers in round robin, a DaVinci that lags behind
 * reads a newer message in place of an older one: a ProxyReturnBuf twice
 * ("returned buffer already on a local list", armavc aborts; measured
 * 2026-11-10 with 8 buffers and two encoders).  May sleep up to 50 ms.
 */
int dm6467_rproc_send_data_ring(struct dm6467 *d, const u32 *bufs, unsigned int nbufs,
				const void *buf, size_t len)
{
	if (!bufs || !nbufs)
		return -EINVAL;
	return dm6467_send_data_ring(d, 0, bufs, nbufs, buf, len);
}
EXPORT_SYMBOL_GPL(dm6467_rproc_send_data_ring);

/**
 * dm6467_rproc_rxpool - the host buffers the DaVinci fills (ProxyAllocMem)
 * @d: the DM6467
 * @phys: where the DaVinci writes
 * @size: their size
 *
 * Return: the kernel address, or NULL if it is not allocated yet
 * (dm6467_rproc_rxpool_alloc()).  Only for the attached client.
 */
void *dm6467_rproc_rxpool(struct dm6467 *d, u32 *phys, size_t *size)
{
	return dm6467_rproc_rxpool_seg(d, 0, phys, size);
}
EXPORT_SYMBOL_GPL(dm6467_rproc_rxpool);

/* The pieces of the pool: 0 the one of /dev/dhdN, 1 the extra one (NULL: not there) */
void *dm6467_rproc_rxpool_seg(struct dm6467 *d, int seg, u32 *phys, size_t *size)
{
	void *va = NULL;

	if (seg != 0 && seg != 1)
		return NULL;
	mutex_lock(&d->rxpool_lock);
	if (seg == 0 && d->rxpool) {
		*phys = d->rxpool_dma;
		*size = d->rxpool_size;
		va = d->rxpool;
	} else if (seg == 1 && d->rxpool2) {
		*phys = d->rxpool2_dma;
		*size = d->rxpool2_size;
		va = d->rxpool2;
	}
	mutex_unlock(&d->rxpool_lock);
	return va;
}
EXPORT_SYMBOL_GPL(dm6467_rproc_rxpool_seg);

/**
 * dm6467_rproc_rxpool_alloc - make sure a piece of the pool is there
 * @d: the DM6467
 * @seg: the piece (0 or 1)
 *
 * May sleep (the CMA moves pages away).  A piece stays until the device goes.
 *
 * Return: 0, or -ENOMEM (no memory, or a piece of size 0).
 */
int dm6467_rproc_rxpool_alloc(struct dm6467 *d, int seg)
{
	if (seg != 0 && seg != 1)
		return -EINVAL;
	return dm6467_rxpool_get(d, seg);
}
EXPORT_SYMBOL_GPL(dm6467_rproc_rxpool_alloc);

/* The size of a piece of the pool, allocated or not (0: there is no such piece) */
size_t dm6467_rproc_rxpool_size(struct dm6467 *d, int seg)
{
	return seg == 0 ? d->rxpool_size : seg == 1 ? d->rxpool2_size : 0;
}
EXPORT_SYMBOL_GPL(dm6467_rproc_rxpool_size);

/* The position of the end of its printf log, for dm6467_rproc_log_find() */
size_t dm6467_rproc_log_pos(struct dm6467 *d)
{
	return READ_ONCE(d->log_head);
}
EXPORT_SYMBOL_GPL(dm6467_rproc_log_pos);

/* Whether pat was printed by the DaVinci after pos (in the last 64 KiB) */
bool dm6467_rproc_log_find(struct dm6467 *d, size_t pos, const char *pat)
{
	size_t head, n, plen = strlen(pat), i, k;
	unsigned long flags;
	bool hit = false;

	if (!d->log || !plen)
		return false;
	spin_lock_irqsave(&d->log_lock, flags);
	head = d->log_head;
	if (head - pos > LOG_BYTES)
		pos = head - LOG_BYTES;
	n = head - pos;
	for (i = 0; !hit && i + plen <= n; i++) {
		for (k = 0; k < plen; k++)
			if (d->log[(pos + i + k) % LOG_BYTES] != pat[k])
				break;
		hit = k == plen;
	}
	spin_unlock_irqrestore(&d->log_lock, flags);
	return hit;
}
EXPORT_SYMBOL_GPL(dm6467_rproc_log_find);

/**
 * dm6467_rproc_reboot - reset a DM6467 (Max Reset) and boot it again
 * @d: the DM6467
 *
 * Everything that ran on it is lost (e.g. a chain of armavc that cannot be
 * built twice).  Waits for the handshake (up to ~1 min); the IPC rings
 * come a little later (dm6467_rproc_ipc_up()).  The attached client stays
 * attached.  Must not be called from a callback.
 */
int dm6467_rproc_reboot(struct dm6467 *d)
{
	/* the safe reset (doc 33 section 11): quiet and checked before the Max Reset */
	return dm6467_safe_reset(d, "client", false);
}
EXPORT_SYMBOL_GPL(dm6467_rproc_reboot);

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

/* -------------------------------------------------------------------- */
/* ti: the cooperative reset (doc 33 section 10)                         */

static DEFINE_MUTEX(dm6467_coop_lock);	/* one request at a time */

static void __iomem *dm_ctl(struct dm6467 *d)
{
	return d->link + (DM_TI_CTL - DM6467_LINK_BASE);
}

static void __iomem *dm_park(struct dm6467 *d)
{
	return d->link + (DM_TI_PARK - DM6467_LINK_BASE);
}

/* hdxctl.ko is there and listening (the TI image has the cooperative reset) */
static bool dm6467_ti_ctl_ok(struct dm6467 *d)
{
	return d->ti && d->ddr_up && !d->in_reset && !d->parked &&
	       ioread32(d->mbox) == DM_TI_MAGIC && ioread32(dm_ctl(d)) == DM_CTL_MAGIC &&
	       ioread32(dm_ctl(d) + 4) == 1;
}

/*
 * A request to hdxctl.ko: cmd and arg, then seq.  Waits until it is taken and
 * finished (state done/error: returns its rc, > 0 the step that failed) or,
 * for DM_CMD_PARK, until its ARM says "PRKD" from the loop.  Only BAR4 (its
 * DDR) is touched.
 */
static int dm6467_ti_cmd(struct dm6467 *d, u32 cmd, u32 arg, unsigned int timeout_ms, int *rc)
{
	void __iomem *c = dm_ctl(d), *pk = dm_park(d);
	unsigned long end = jiffies + msecs_to_jiffies(timeout_ms);
	u32 seq = ioread32(c + DM_CTL_SEQ) + 1, st = 0, beat0 = ioread32(c + DM_CTL_BEAT);
	unsigned int ms = 0;

	if (!dm6467_ti_ctl_ok(d))
		return -EOPNOTSUPP;
	iowrite32(arg, c + DM_CTL_ARG);
	iowrite32(cmd, c + DM_CTL_CMD);
	wmb();
	iowrite32(seq, c + DM_CTL_SEQ);
	ioread32(c + DM_CTL_SEQ);	/* flush the posted writes */
	do {
		msleep(50);
		ms += 50;
		if (cmd == DM_CMD_PARK && ioread32(pk) == DM_PARK_PRKD) {
			*rc = (int)ioread32(c + DM_CTL_RC);
			return 0;
		}
		if (ioread32(c + DM_CTL_ACK) != seq) {
			if (ms == 1000 && ioread32(c + DM_CTL_BEAT) == beat0)
				dev_warn(&d->pdev->dev, "coop: hdxctl does not beat (CTL %08x)\n",
					 ioread32(c));
			continue;
		}
		st = ioread32(c + DM_CTL_STATE);
		if (cmd != DM_CMD_PARK && (st == 2 || st == 3)) {
			*rc = (int)ioread32(c + DM_CTL_RC);
			return 0;
		}
		if (cmd == DM_CMD_PARK && st == 3) {	/* it did not park */
			*rc = (int)ioread32(c + DM_CTL_RC);
			return -EIO;
		}
	} while (time_before(jiffies, end));
	dev_err(&d->pdev->dev, "coop: command %u not done in %u ms (ack %u/%u, state %u, step %u, PARK %08x)\n",
		cmd, timeout_ms, ioread32(c + DM_CTL_ACK), seq, st, ioread32(c + DM_CTL_STEP), ioread32(pk));
	return -ETIMEDOUT;
}

/*
 * The parked chip, as seen from the host through BAR2 (its PSC first: the
 * registers of a module that is off are not read): no outbound window, no
 * interrupt to anybody, the EDMA and the VPIF quiet, the DSP in local reset,
 * the loop alive.  Returns 0 if it looks quiet.
 */
static int dm6467_ti_check_parked(struct dm6467 *d)
{
	struct device *dev = &d->pdev->dev;
	void __iomem *b2 = pci_iomap_range(d->pdev, 2, 0, 0x13000);
	void __iomem *psc = pci_iomap_range(d->pdev, 2, DM_B2_PSC, 0x1000);
	void __iomem *pk = dm_park(d);
	u32 st[18] = { }, win = 0, hint, bint, cc = 0, eer = 0, tc = 0, vp = 0, beat;
	int n, bad = 0;

	if (!b2 || !psc) {
		bad = -ENOMEM;
		goto out;
	}
	for (n = 1; n < 18; n++)
		st[n] = ioread32(psc + DM_PSC_MDSTAT(n)) & 0x1f;
	for (n = 0; n < 32; n++)
		if (dm_win_open(ioread32(d->pci_regs + DM_PCIADDSUB(n))))
			win |= BIT(n);
	hint = ioread32(d->pci_regs + DM_PCIHINTSET);
	bint = ioread32(d->pci_regs + DM_PCIBINTSET);
	if (st[4] == 3) {
		cc = ioread32(b2 + DM_B2_EDMA_CCSTAT);
		eer = ioread32(b2 + DM_B2_EDMA_EER) | ioread32(b2 + DM_B2_EDMA_EER + 4);
	}
	for (n = 0; n < 4; n++)
		if (st[5 + n] == 3)
			tc |= ioread32(b2 + DM_B2_EDMA_TCSTAT(n));
	if (st[16] == 3 && st[17] == 3)
		for (n = 0; n < 4; n++)
			vp |= ioread32(b2 + DM_B2_VPIF_CTRL(n));
	beat = ioread32(pk + DM_PARK_BEAT);
	msleep(100);
	dev_info(dev, "coop: parked: PARK %08x beat %u -> %u; windows %08x, host/ARM int enables %08x/%08x; EDMA %s ccstat %08x eer %08x tcstat %08x; VPIF %s ctrl %08x; DSP %s mdctl %08x; MDSTAT 1-4,16,17 %u %u %u %u %u %u\n",
		 ioread32(pk), beat, ioread32(pk + DM_PARK_BEAT), win, hint, bint,
		 st[4] == 3 ? "on" : "off", cc, eer, tc, st[16] == 3 ? "on" : "off", vp,
		 ioread32(psc + DM_PSC_MDCTL(1)) & BIT(8) ? "RUNNING" : "in reset",
		 ioread32(psc + DM_PSC_MDCTL(1)), st[1], st[2], st[3], st[4], st[16], st[17]);
	{
		char l[3 * 48 + 1];

		for (n = 0; n < 48; n++)
			snprintf(l + 3 * n, 4, "%02x ", ioread32(psc + DM_PSC_MDSTAT(n)) & 0x1f);
		dev_info(dev, "coop: parked: MDSTAT 0-47: %s\n", l);
	}
	if (ioread32(pk + 0x20) == DM_PARK_QSCD)
		dev_info(dev, "coop: the DaVinci saw: ccstat %08x tcstat %08x vpif %08x dsp mdctl %08x, %u us for the EDMA, %u window(s) open, mdstat1-4 %08x\n",
			 ioread32(pk + 0x24), ioread32(pk + 0x28), ioread32(pk + 0x2c),
			 ioread32(pk + 0x30), ioread32(pk + 0x34), ioread32(pk + 0x38),
			 ioread32(pk + 0x3c));
	if (ioread32(pk + 0x20) == DM_PARK_QSCD)
		dev_info(dev, "coop: U-Boot's modules it had to turn on %03x (bits: 14 15 16 17 20 21 26 27 28 31 34 35), PTSTAT %08x, MDSTAT 26-28 %06x\n",
			 ioread32(pk + 0x40), ioread32(pk + 0x44), ioread32(pk + 0x48));
	if (ioread32(pk) != DM_PARK_PRKD || ioread32(pk + DM_PARK_BEAT) == beat)
		bad |= 1;
	if (win || hint || bint)
		bad |= 2;
	if ((cc & BIT(4)) || eer || (tc & 0x77))
		bad |= 4;
	if (vp & 0x1)
		bad |= 8;
	if (bad)
		dev_err(dev, "coop: the parked DM6467 does not look quiet (%s%s%s%s)\n",
			bad & 1 ? " loop" : "", bad & 2 ? " PCI" : "", bad & 4 ? " EDMA" : "",
			bad & 8 ? " VPIF" : "");
out:
	if (psc)
		pci_iounmap(d->pdev, psc);
	if (b2)
		pci_iounmap(d->pdev, b2);
	return bad;
}

/*
 * The cooperative reset of a DM6467 running the TI stack (doc 33 section 10):
 *   1. hdxpci lets go (the detach with its ack, doc 33 section 2.5);
 *   2. hdxctl.ko on the DaVinci stops its programs and modules, quiets the
 *      DSP, EDMA, VPIF and its PCI module (windows to 0) and parks its ARM;
 *   3. the host checks through BAR2 that it looks quiet and turns its bus
 *      master off;
 *   4. warm: rproc stop + start reloads the TI images through BAR4 and sends
 *      the parked ARM to U-Boot (no reset at all: the chip never leaves the
 *      bus); max: the same but through the Max Reset (and its rule), now with
 *      a quiet chip.
 * If it does not park: coop_fallback decides (Max Reset or nothing).
 */
static int dm6467_ti_coop(struct dm6467 *d, bool max)
{
	struct device *dev = &d->pdev->dev;
	ktime_t t0 = ktime_get();
	u16 cmd;
	int ret, rc = 0;

	if (!d->ti || d->gone)
		return -EINVAL;
	if (dm6467_peer_block(d, "coop"))
		return -EBUSY;
	/*
	 * Already quiet or dead to its software: left parked (coop_strict), or
	 * offline after a boot that failed (e.g. a warm boot without 'HDXT').
	 * Max Reset only (the 2026-11-25 recoveries), with its bus master off
	 * first and the rule.
	 */
	if (max && d->started && (d->parked || d->rproc->state == RPROC_OFFLINE ||
				  d->rproc->state == RPROC_CRASHED)) {
		dev_info(dev, "coop: the DM6467 is %s: bus master off and Max Reset (with the rule)\n",
			 d->parked ? "parked" : "offline");
		pci_read_config_word(d->pdev, PCI_COMMAND, &cmd);
		pci_write_config_word(d->pdev, PCI_COMMAND, cmd & ~PCI_COMMAND_MASTER);
		d->parked = false;
		dm6467_del_link(d);
		if (d->rproc->state == RPROC_RUNNING || d->rproc->state == RPROC_CRASHED)
			rproc_shutdown(d->rproc);
		ret = rproc_boot(d->rproc);
		dev_info(dev, "coop: %s in %lld ms (%d)\n", ret ? "failed" : "done",
			 ktime_ms_delta(ktime_get(), t0), ret);
		return ret;
	}
	if (d->rproc->state != RPROC_RUNNING)
		return -EINVAL;
	if (!dm6467_ti_ctl_ok(d)) {
		dev_err(dev, "coop: no hdxctl on the DaVinci (CTL %08x): not reset\n",
			ioread32(dm_ctl(d)));
		return -EOPNOTSUPP;
	}
	dev_info(dev, "coop: 1/5 %s reset: hdxpci lets go (detach with ack)\n", max ? "max" : "warm");
	dm6467_del_link(d);
	dev_info(dev, "coop: 2/5 quiesce and park (up to %u s)\n", coop_timeout_s);
	ret = dm6467_ti_cmd(d, DM_CMD_PARK, 0, coop_timeout_s * 1000, &rc);
	if (ret) {
		dev_err(dev, "coop: the DaVinci did not park (%d, rc %d)\n", ret, rc);
		goto not_parked;
	}
	dev_info(dev, "coop: 3/5 parked after %lld ms (quiesce rc %d)\n",
		 ktime_ms_delta(ktime_get(), t0), rc);
	ret = dm6467_ti_check_parked(d);
	pci_read_config_word(d->pdev, PCI_COMMAND, &cmd);
	pci_write_config_word(d->pdev, PCI_COMMAND, cmd & ~PCI_COMMAND_MASTER);
	pci_read_config_word(d->pdev, PCI_COMMAND, &cmd);
	dev_info(dev, "coop: 4/5 its bus master off (command %04x)\n", cmd);
	if (ret && coop_strict) {
		d->parked = true;	/* inert: parked, no master; a cold boot brings it back */
		dev_err(dev, "coop: left parked with its bus master off (coop_strict): cold boot, or coop_strict=0 and again\n");
		return -EIO;
	}
	d->parked = !max;
	dev_info(dev, "coop: 5/5 %s\n", max ? "Max Reset of the quiet chip and cold TI boot" :
		 "warm boot: images through BAR4, GO to the parked ARM");
	if (d->rproc->state == RPROC_RUNNING || d->rproc->state == RPROC_CRASHED)
		rproc_shutdown(d->rproc);
	ret = rproc_boot(d->rproc);
	d->parked = false;
	if (ret)
		dev_err(dev, "coop: the boot after the cooperative reset failed (%d)\n", ret);
	else
		dev_info(dev, "coop: done in %lld ms\n", ktime_ms_delta(ktime_get(), t0));
	return ret;

not_parked:
	if (ioread32(dm_park(d)) == DM_PARK_PRKD)
		d->parked = true;
	if (coop_fallback && !d->parked) {
		dev_warn(dev, "coop: coop_fallback: Max Reset (with the rule) instead\n");
		return dm6467_rproc_reboot(d);
	}
	if (ioread32(d->mbox) == DM_TI_MAGIC && !d->parked) {
		dev_warn(dev, "coop: the DaVinci keeps running: hdxpci back\n");
		dm6467_add_link(d);
	}
	return ret;
}

/* echo coop|coop-warm|apps|dsp > /sys/bus/pci/devices/<bdf>/ti_reset (coop-max = coop) */
static ssize_t ti_reset_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct dm6467 *d = dev_get_drvdata(dev);
	int ret, rc = 0;

	if (!mutex_trylock(&dm6467_coop_lock))
		return -EBUSY;
	if (sysfs_streq(buf, "coop") || sysfs_streq(buf, "coop-max")) {
		/* quiesce, park, bus master off, Max Reset with the rule (doc 33 §10.10) */
		ret = dm6467_ti_coop(d, true);
	} else if (sysfs_streq(buf, "coop-warm")) {
		/* experimental: the warm boot through U-Boot, no reset (§10.9) */
		ret = dm6467_ti_coop(d, false);
	} else if (sysfs_streq(buf, "apps") || sysfs_streq(buf, "dsp")) {
		u32 c = sysfs_streq(buf, "apps") ? DM_CMD_APPS : DM_CMD_DSP;

		/* it may unload the CMEM: no peer until the next boot */
		dm6467_peer_block(d, "apps/dsp");
		dev_info(dev, "coop: %s restart inside the DaVinci (no PCI)\n", c == DM_CMD_APPS ? "apps" : "dsp");
		ret = dm6467_ti_cmd(d, c, 0, 60000, &rc);
		if (!ret && rc)
			ret = -EIO;
		dev_info(dev, "coop: %s: %d (rc %d)\n", c == DM_CMD_APPS ? "apps" : "dsp", ret, rc);
	} else {
		ret = -EINVAL;
	}
	mutex_unlock(&dm6467_coop_lock);
	return ret ?: count;
}
static DEVICE_ATTR_WO(ti_reset);

/* The CTL and PARK pages, live */
static ssize_t ti_ctl_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct dm6467 *d = dev_get_drvdata(dev);
	void __iomem *c = dm_ctl(d), *pk = dm_park(d);

	if (!d->ti || !d->ddr_up || d->in_reset)
		return sysfs_emit(buf, "off\n");
	return sysfs_emit(buf, "ctl=%s state=%u ack=%u seq=%u rc=%d step=%u beat=%u park=%08x beat=%u%s\n",
			  ioread32(c) == DM_CTL_MAGIC ? "HCTL" : "-", ioread32(c + DM_CTL_STATE),
			  ioread32(c + DM_CTL_ACK), ioread32(c + DM_CTL_SEQ),
			  (int)ioread32(c + DM_CTL_RC), ioread32(c + DM_CTL_STEP),
			  ioread32(c + DM_CTL_BEAT), ioread32(pk), ioread32(pk + DM_PARK_BEAT),
			  d->parked ? " parked" : "");
}
static DEVICE_ATTR_RO(ti_ctl);

/* -------------------------------------------------------------------- */
/* The safe reset (doc 33 section 11): quiet, verified, then Max Reset   */

/*
 * Measured 2026-11-25 on the HDX: a DM6467 that is quiet (no outbound
 * window, no interrupt enabled towards the host or the ARM, EDMA and VPIF
 * stopped, the DSP in local reset) and whose bus master is off can take the
 * Max Reset without hanging the PPC.  The three hangs of doc 40 section 15
 * were resets of chips that were not quiet.  So every Max Reset of this
 * driver goes through dm6467_reset_guarded(): first the chip is made quiet
 * from the host through BAR2 (whatever runs on it: the TI stack, Polycom's,
 * or a hung ARM), then that is checked through BAR2, and only a quiet chip
 * is reset.  For the TI stack, when hdxctl answers, the chip quiets and
 * parks itself first (doc 33 section 10) and the host does the same on top.
 *
 * dm6467_safe_reset() is the whole thing (clients told, host side stopped,
 * the guarded Max Reset and the boot of the configured stack) with a limit
 * of attempts, a status in sysfs (reset_status) and uevents.  Health: a
 * running chip is looked at every health_ms; a fault goes to reset_status
 * (and a uevent); user space (hdx-watchdog, hdx-dm-reset) recovers it with
 * its users paused, or the kernel does with auto_recover=1.
 */
static unsigned int safe_tries = 2;
module_param(safe_tries, uint, 0644);
MODULE_PARM_DESC(safe_tries, "attempts of one safe reset (quiesce, Max Reset, boot)");

static unsigned int safe_lock_after = 3;
module_param(safe_lock_after, uint, 0644);
MODULE_PARM_DESC(safe_lock_after, "failed safe resets in a row after which the automatic ones are refused (echo clear > safe_reset)");

static bool reset_require_quiet = true;
module_param(reset_require_quiet, bool, 0644);
MODULE_PARM_DESC(reset_require_quiet, "no Max Reset of a chip that does not look quiet through BAR2 (it is left inert: bus master off)");

static unsigned int quiet_settle_ms = 200;
module_param(quiet_settle_ms, uint, 0644);
MODULE_PARM_DESC(quiet_settle_ms, "after the quiesce and the bus master off, before the check (and the Max Reset)");

static bool quiet_aintc = true;
module_param(quiet_aintc, bool, 0644);
MODULE_PARM_DESC(quiet_aintc, "the host's quiesce also turns off the ARM's interrupt controller (a running ARM stops touching the chip)");

static unsigned int health_ms = 1000;
module_param(health_ms, uint, 0644);
MODULE_PARM_DESC(health_ms, "how often a running DM6467 is looked at (0: never)");

static unsigned int health_beat_s = 15;
module_param(health_beat_s, uint, 0644);
MODULE_PARM_DESC(health_beat_s, "ti: seconds without a beat of an idle hdxctl that make the chip dead");

static bool auto_recover;
module_param(auto_recover, bool, 0644);
MODULE_PARM_DESC(auto_recover, "the kernel itself safe-resets a DM6467 that died (else only reset_status says so and user space recovers it, pausing its users)");

static unsigned int bridge_retry = 0x00010000;
module_param(bridge_retry, uint, 0644);
MODULE_PARM_DESC(bridge_retry, "retry counter of the PI7C8150 above the DM6467s, for good from the probe (0: untouched; the factory's 0x01000000 is ~infinite: a wedged DaVinci froze the PPC instead of giving a bus error)");

static bool polycom_park_windows;
module_param(polycom_park_windows, bool, 0644);
MODULE_PARM_DESC(polycom_park_windows, "Polycom's stack: its outbound windows that are 0 go to discard_pci (a window at 0 reaches the PPC's RAM); off until it is measured with armavc");

#define DM_B2_LEN		0x49000		/* BAR2 up to the AINTC */
#define DM_B2_AINTC_EINT(n)	(0x48018 + 4 * (n))
#define DM_B2_EDMA_ECR		0x01008
#define DM_B2_EDMA_EECR		0x01028
#define DM_B2_EDMA_SECR		0x01040
#define DM_B2_EDMA_IECR		0x01058
#define DM_B2_EDMA_ICR		0x01070
#define DM_B2_EDMA_QEECR	0x01088
#define DM_B2_EDMA_QSECR	0x01094
#define DM_B2_VPIF_INTEN_CLR	0x12028
#define DM_PCISTATCLR		0x014
#define DM_PCIHINTCLR		0x024
#define DM_PCIBINTCLR		0x034

/* what dm6467_quiet_check() found (reset_status: bad=) */
#define DMQ_WIN		BIT(0)	/* an outbound window open */
#define DMQ_INT		BIT(1)	/* an interrupt enabled to the host or the ARM */
#define DMQ_EDMA	BIT(2)
#define DMQ_VPIF	BIT(3)
#define DMQ_DSP		BIT(4)	/* the DSP out of local reset */
#define DMQ_MASTER	BIT(5)	/* its bus master on */
#define DMQ_DEAD	BIT(6)	/* it does not answer (configuration or BAR2) */

enum { SR_IDLE, SR_QUIESCE, SR_RESET, SR_UP, SR_FAILED, SR_INERT };
static const char * const sr_names[] = { "idle", "quiescing", "resetting", "up", "failed", "inert" };

static const char *dm_rproc_state(struct rproc *r)
{
	static const char * const n[] = {
		[RPROC_OFFLINE] = "offline", [RPROC_SUSPENDED] = "suspended",
		[RPROC_RUNNING] = "running", [RPROC_CRASHED] = "crashed",
		[RPROC_ATTACHED] = "attached",
		[RPROC_DETACHED] = "detached",
	};

	return r->state < ARRAY_SIZE(n) && n[r->state] ? n[r->state] : "invalid";
}

static struct dm_safe {
	struct dm6467 *d;
	struct mutex lock;		/* one safe reset of the chip at a time */
	int state;
	const char *path;		/* how it was quieted: coop, host */
	char why[48];			/* who asked */
	char fault[80];			/* health: empty = fine */
	unsigned int resets, fails, consec, faults;
	int last_rc;
	u32 last_bad;
	unsigned int last_ms, last_tries;
	time64_t last_t;
	struct delayed_work health;
	struct work_struct recover;
	u32 beat;
	unsigned long beat_t;
	size_t logpos;
	unsigned int ticks;
	bool init;
} dm_safe[DM_MAX];

static struct dm_safe *dm_safe_of(struct dm6467 *d)
{
	return d->idx >= 0 && d->idx < DM_MAX && dm_safe[d->idx].d == d ? &dm_safe[d->idx] : NULL;
}

static void dm6467_safe_uevent(struct dm6467 *d, const char *ev, const char *why)
{
	char e1[32], e2[16], e3[96];
	char *envp[] = { e1, e2, e3, NULL };

	snprintf(e1, sizeof(e1), "DM6467_EVENT=%s", ev);
	snprintf(e2, sizeof(e2), "DM6467_IDX=%d", d->idx);
	snprintf(e3, sizeof(e3), "DM6467_WHY=%s", why ?: "");
	kobject_uevent_env(&d->pdev->dev.kobj, KOBJ_CHANGE, envp);
}

/*
 * Is the chip quiet?  Through the configuration space and BAR2, the PSC
 * first: the registers of a module that is off are not read.
 */
static u32 dm6467_quiet_check(struct dm6467 *d, void __iomem *b2, bool log)
{
	struct device *dev = &d->pdev->dev;
	u32 st[18] = { }, win = 0, hint, bint, cc = 0, eer = 0, tc = 0, vp = 0, id = 0, md, bad = 0;
	u16 cmd = 0;
	int n;

	pci_read_config_dword(d->pdev, PCI_VENDOR_ID, &id);
	pci_read_config_word(d->pdev, PCI_COMMAND, &cmd);
	if (id != 0xb002104c || ioread32(b2 + DM_B2_PSC + DM_PSC_MDSTAT(0)) == 0xffffffff) {
		if (log)
			dev_err(dev, "safe: the chip does not answer (id %08x)\n", id);
		return DMQ_DEAD;
	}
	for (n = 1; n < 18; n++)
		st[n] = ioread32(b2 + DM_B2_PSC + DM_PSC_MDSTAT(n)) & 0x1f;
	for (n = 0; n < 32; n++)
		if (dm_win_open(ioread32(d->pci_regs + DM_PCIADDSUB(n))))
			win |= BIT(n);
	hint = ioread32(d->pci_regs + DM_PCIHINTSET);
	bint = ioread32(d->pci_regs + DM_PCIBINTSET);
	if (st[4] == 3) {
		cc = ioread32(b2 + DM_B2_EDMA_CCSTAT);
		eer = ioread32(b2 + DM_B2_EDMA_EER) | ioread32(b2 + DM_B2_EDMA_EER + 4);
	}
	for (n = 0; n < 4; n++)
		if (st[5 + n] == 3)
			tc |= ioread32(b2 + DM_B2_EDMA_TCSTAT(n));
	if (st[16] == 3 && st[17] == 3)
		for (n = 0; n < 4; n++)
			vp |= ioread32(b2 + DM_B2_VPIF_CTRL(n));
	md = ioread32(b2 + DM_B2_PSC + DM_PSC_MDCTL(1));
	if (win)
		bad |= DMQ_WIN;
	if (hint || bint)
		bad |= DMQ_INT;
	if ((cc & BIT(4)) || eer || (tc & 0x77))
		bad |= DMQ_EDMA;
	if (vp & 0x1)
		bad |= DMQ_VPIF;
	if (st[1] == 3 && (md & BIT(8)))
		bad |= DMQ_DSP;
	if (cmd & PCI_COMMAND_MASTER)
		bad |= DMQ_MASTER;
	if (log)
		dev_info(dev, "safe: check: windows %08x, host/ARM int enables %08x/%08x; EDMA %s ccstat %08x eer %08x tcstat %08x; VPIF %s ctrl %08x; DSP %s mdctl %08x; command %04x => %s (bad %02x)\n",
			 win, hint, bint, st[4] == 3 ? "on" : "off", cc, eer, tc,
			 st[16] == 3 ? "on" : "off", vp, md & BIT(8) ? "RUNNING" : "in reset", md,
			 cmd, bad ? "NOT quiet" : "quiet", bad);
	return bad;
}

/*
 * The host quiets the chip by itself, through BAR2: what hdxctl does from
 * the inside (doc 33 section 10.3), for a chip that cannot cooperate
 * (Polycom's stack, a hung ARM, a TI kernel half booted).  Then its bus
 * master off, quiet_settle_ms, and the check.  Returns the check (0: quiet).
 */
static u32 dm6467_host_quiesce(struct dm6467 *d)
{
	struct device *dev = &d->pdev->dev;
	void __iomem *b2, *psc;
	u32 st[18] = { }, md, cc = 0, tc = 0, id = 0, bad;
	unsigned int us = 0;
	u16 cmd;
	int n;

	pci_read_config_dword(d->pdev, PCI_VENDOR_ID, &id);
	if (id != 0xb002104c) {
		dev_err(dev, "safe: no DM6467 in the configuration space (%08x): not touched\n", id);
		return DMQ_DEAD;
	}
	b2 = pci_iomap_range(d->pdev, 2, 0, DM_B2_LEN);
	if (!b2)
		return DMQ_DEAD;
	psc = b2 + DM_B2_PSC;
	DMR_TRACE(dev, "safe: BAR2: PSC MDSTAT");
	if (ioread32(psc + DM_PSC_MDSTAT(0)) == 0xffffffff) {
		dev_err(dev, "safe: BAR2 does not answer: not touched\n");
		pci_iounmap(d->pdev, b2);
		return DMQ_DEAD;
	}
	for (n = 1; n < 18; n++)
		st[n] = ioread32(psc + DM_PSC_MDSTAT(n)) & 0x1f;
	/* 1. nobody interrupts anybody: the host's INTA, the host's doorbells to the ARM */
	DMR_TRACE(dev, "safe: interrupt enables to the host and the ARM off");
	iowrite32(0xffffffff, d->pci_regs + DM_PCIHINTCLR);
	iowrite32(0xffffffff, d->pci_regs + DM_PCIBINTCLR);
	iowrite32(0x0f000000, d->pci_regs + DM_PCISTATCLR);
	/* 2. the ARM without interrupts: its kernel stops (no tick), so does what it drives */
	if (quiet_aintc) {
		DMR_TRACE(dev, "safe: the ARM's AINTC off");
		iowrite32(0, b2 + DM_B2_AINTC_EINT(0));
		iowrite32(0, b2 + DM_B2_AINTC_EINT(1));
	}
	/* 3. the DSP in local reset */
	DMR_TRACE(dev, "safe: the DSP in local reset");
	md = ioread32(psc + DM_PSC_MDCTL(1));
	iowrite32(md & ~BIT(8), psc + DM_PSC_MDCTL(1));
	/* 4. the EDMA: no new event; what is in flight ends by itself */
	if (st[4] == 3) {
		DMR_TRACE(dev, "safe: EDMA events off");
		iowrite32(0xffffffff, b2 + DM_B2_EDMA_EECR);
		iowrite32(0xffffffff, b2 + DM_B2_EDMA_EECR + 4);
		iowrite32(0xff, b2 + DM_B2_EDMA_QEECR);
		iowrite32(0xffffffff, b2 + DM_B2_EDMA_ECR);
		iowrite32(0xffffffff, b2 + DM_B2_EDMA_ECR + 4);
		iowrite32(0xffffffff, b2 + DM_B2_EDMA_SECR);
		iowrite32(0xffffffff, b2 + DM_B2_EDMA_SECR + 4);
		iowrite32(0xff, b2 + DM_B2_EDMA_QSECR);
		iowrite32(0xffffffff, b2 + DM_B2_EDMA_IECR);
		iowrite32(0xffffffff, b2 + DM_B2_EDMA_IECR + 4);
		iowrite32(0xffffffff, b2 + DM_B2_EDMA_ICR);
		iowrite32(0xffffffff, b2 + DM_B2_EDMA_ICR + 4);
		for (us = 0; us < 50000; us += 1000) {
			cc = ioread32(b2 + DM_B2_EDMA_CCSTAT);
			tc = 0;
			for (n = 0; n < 4; n++)
				if (st[5 + n] == 3)
					tc |= ioread32(b2 + DM_B2_EDMA_TCSTAT(n));
			if (!(cc & BIT(4)) && !(tc & 0x77))
				break;
			usleep_range(1000, 1200);
		}
	}
	/* 5. the VPIF: the four channels off (capture and display master the DDR) */
	if (st[16] == 3 && st[17] == 3) {
		DMR_TRACE(dev, "safe: VPIF channels off");
		for (n = 0; n < 4; n++)
			iowrite32(ioread32(b2 + DM_B2_VPIF_CTRL(n)) & ~1, b2 + DM_B2_VPIF_CTRL(n));
		iowrite32(0xf, b2 + DM_B2_VPIF_INTEN_CLR);
		msleep(40);
	}
	/* 6. every outbound window to the discard address (0 would be the PPC's RAM) */
	DMR_TRACE(dev, "safe: the 32 outbound windows to %08x", discard_pci & ~(DM_WIN_SIZE - 1));
	for (n = 0; n < 32; n++)
		iowrite32(discard_pci & ~(DM_WIN_SIZE - 1), d->pci_regs + DM_PCIADDSUB(n));
	ioread32(d->pci_regs + DM_PCIADDSUB(31));
	/* 7. its bus master off, and let whatever was in flight drain */
	pci_read_config_word(d->pdev, PCI_COMMAND, &cmd);
	pci_write_config_word(d->pdev, PCI_COMMAND, cmd & ~PCI_COMMAND_MASTER);
	dev_info(dev, "safe: host quiesce done (EDMA %u us, ccstat %08x tcstat %08x; command %04x -> %04x), settling %u ms\n",
		 us, cc, tc, cmd, cmd & ~PCI_COMMAND_MASTER, quiet_settle_ms);
	msleep(quiet_settle_ms);
	bad = dm6467_quiet_check(d, b2, true);
	pci_iounmap(d->pdev, b2);
	return bad;
}

/*
 * The only way to the Max Reset: quiet first (dm6467_host_quiesce) and
 * checked; a chip that is not quiet is not reset (reset_require_quiet) and
 * stays inert (bus master off).
 */
static int dm6467_reset_guarded(struct dm6467 *d)
{
	struct dm_safe *s = dm_safe_of(d);
	u32 bad;
	int round;

	if (dm6467_peer_block(d, "reset"))
		return -EBUSY;
	/* a running ARM (or its stack) may open something again: up to three rounds */
	for (round = 1; ; round++) {
		bad = dm6467_host_quiesce(d);
		if (!bad || (bad & DMQ_DEAD) || round == 3)
			break;
		dev_warn(&d->pdev->dev, "safe: not quiet after round %d (bad %02x): again\n", round, bad);
	}
	if (s)
		s->last_bad = bad;
	if (bad & DMQ_DEAD) {
		dev_err(&d->pdev->dev, "safe: the chip does not answer: no Max Reset (cold boot)\n");
		return -EIO;
	}
	if (bad && reset_require_quiet) {
		dev_err(&d->pdev->dev, "safe: the chip is not quiet (bad %02x): no Max Reset; left inert, bus master off\n",
			bad);
		return -EBUSY;
	}
	if (bad)
		dev_warn(&d->pdev->dev, "safe: not quiet (bad %02x) but reset_require_quiet=0: Max Reset anyway\n",
			 bad);
	return dm6467_hw_reset(d);
}

/* ti with hdxctl answering: the chip quiets and parks itself (doc 33 section 10) */
static int dm6467_safe_park(struct dm6467 *d)
{
	struct device *dev = &d->pdev->dev;
	int ret, rc = 0;

	if (!d->ti || d->rproc->state != RPROC_RUNNING || !dm6467_ti_ctl_ok(d))
		return -EOPNOTSUPP;
	mutex_lock(&dm6467_coop_lock);
	dev_info(dev, "safe: hdxpci lets go, quiesce and park by hdxctl (up to %u s)\n", coop_timeout_s);
	dm6467_del_link(d);
	ret = dm6467_ti_cmd(d, DM_CMD_PARK, 0, coop_timeout_s * 1000, &rc);
	if (!ret)
		dm6467_ti_check_parked(d);
	else
		dev_warn(dev, "safe: it did not park (%d, rc %d): the host quiets it\n", ret, rc);
	mutex_unlock(&dm6467_coop_lock);
	/* parked or not, the Max Reset follows: no warm boot here */
	d->parked = false;
	return ret;
}

static void dm6467_safe_tell_client(struct dm6467 *d, bool up)
{
	mutex_lock(&d->kc_lock);
	if (d->kc_ops && d->kc_ops->reset)
		d->kc_ops->reset(d->kc_priv, up);
	mutex_unlock(&d->kc_lock);
}

/**
 * dm6467_safe_reset - the safe reset of a DM6467 and the boot of its stack
 * @d: the DM6467
 * @why: who asks (reset_status, the log, the uevent)
 * @automatic: from a fault: refused after safe_lock_after failures in a row
 *
 * The in-kernel client gets ->reset(false) before and ->reset(true) after
 * (also when it failed).  Blocks up to ~safe_tries * 100 s.
 */
static int dm6467_safe_reset(struct dm6467 *d, const char *why, bool automatic)
{
	struct dm_safe *s = dm_safe_of(d);
	struct device *dev = &d->pdev->dev;
	ktime_t t0 = ktime_get();
	unsigned int t;
	int ret = -EIO;

	if (!s || d->gone)
		return -ENODEV;
	if (automatic && safe_lock_after && s->consec >= safe_lock_after) {
		dev_err(dev, "safe: %u failed resets in a row: no automatic one (%s); echo clear > safe_reset\n",
			s->consec, why);
		return -EPERM;
	}
	if (!mutex_trylock(&s->lock))
		return -EBUSY;
	if (dm6467_peer_block(d, "safe reset")) {
		mutex_unlock(&s->lock);
		return -EBUSY;
	}
	strscpy(s->why, why, sizeof(s->why));
	s->resets++;
	s->path = "host";
	s->last_bad = 0;
	dev_info(dev, "safe: reset of DM6467 #%d (%s, stack %s, %s)\n", d->idx, why,
		 dm6467_wants_ti(d) ? "ti" : "polycom", dm_rproc_state(d->rproc));
	dm6467_safe_uevent(d, "reset-start", why);
	dm6467_safe_tell_client(d, false);
	for (t = 1; t <= max(1u, safe_tries); t++) {
		s->last_tries = t;
		WRITE_ONCE(s->state, SR_QUIESCE);
		if (t == 1 && !dm6467_safe_park(d))
			s->path = "coop";
		/* the host stops looking at it (work, rings, hdxpci) */
		if (d->rproc->state == RPROC_RUNNING || d->rproc->state == RPROC_CRASHED)
			rproc_shutdown(d->rproc);
		WRITE_ONCE(s->state, SR_RESET);
		/* load -> dm6467_release_ubl -> dm6467_reset_guarded -> boot */
		ret = rproc_boot(d->rproc);
		dev_info(dev, "safe: attempt %u/%u: %d (quiet check %02x)\n", t, max(1u, safe_tries),
			 ret, s->last_bad);
		if (!ret || (s->last_bad && reset_require_quiet))
			break;	/* a chip that does not quiet is not tried again */
	}
	s->last_rc = ret;
	s->last_ms = ktime_ms_delta(ktime_get(), t0);
	s->last_t = ktime_get_real_seconds();
	if (!ret) {
		s->consec = 0;
		s->fault[0] = 0;
		s->beat_t = jiffies;
		s->logpos = dm6467_rproc_log_pos(d);
		WRITE_ONCE(s->state, SR_UP);
		dev_info(dev, "safe: DM6467 #%d up again in %u ms (%s)\n", d->idx, s->last_ms, s->path);
	} else {
		s->fails++;
		s->consec++;
		WRITE_ONCE(s->state, s->last_bad && reset_require_quiet ? SR_INERT : SR_FAILED);
		dev_err(dev, "safe: DM6467 #%d not recovered (%d) after %u ms, %u in a row\n", d->idx,
			ret, s->last_ms, s->consec);
	}
	dm6467_safe_tell_client(d, true);
	dm6467_safe_uevent(d, ret ? "reset-failed" : "reset-done", why);
	mutex_unlock(&s->lock);
	return ret;
}

/* A client (e.g. the encoder: armavc does not answer) says the chip is dead */
void dm6467_rproc_fault(struct dm6467 *d, const char *why)
{
	struct dm_safe *s = dm_safe_of(d);

	if (!s || s->fault[0] || READ_ONCE(s->state) == SR_QUIESCE || READ_ONCE(s->state) == SR_RESET)
		return;
	snprintf(s->fault, sizeof(s->fault), "%s", why);
	s->faults++;
	dev_err(&d->pdev->dev, "health: DM6467 #%d: %s\n", d->idx, s->fault);
	dm6467_safe_uevent(d, "fault", s->fault);
	if (auto_recover)
		queue_work(system_long_wq, &s->recover);
}
EXPORT_SYMBOL_GPL(dm6467_rproc_fault);

/**
 * dm6467_rproc_safe_reset - the safe reset, for a client
 * @d: the DM6467
 * @why: who asks
 *
 * Must not be called from a callback.
 */
int dm6467_rproc_safe_reset(struct dm6467 *d, const char *why)
{
	return dm6467_safe_reset(d, why, false);
}
EXPORT_SYMBOL_GPL(dm6467_rproc_safe_reset);

static void dm6467_safe_recover(struct work_struct *w)
{
	struct dm_safe *s = container_of(w, struct dm_safe, recover);
	char why[96];

	snprintf(why, sizeof(why), "auto: %s", s->fault);
	dm6467_safe_reset(s->d, why, true);
}

/* A running chip that stopped living */
static void dm6467_health_work(struct work_struct *w)
{
	struct dm_safe *s = container_of(to_delayed_work(w), struct dm_safe, health);
	struct dm6467 *d = s->d;
	int st = READ_ONCE(s->state);

	if (d->gone)
		return;
	/* booted again by another way (remoteproc start, recovery): it is up */
	if ((st == SR_INERT || st == SR_FAILED) && d->running && d->rproc->state == RPROC_RUNNING &&
	    mutex_trylock(&s->lock)) {
		st = SR_UP;
		WRITE_ONCE(s->state, st);
		s->fault[0] = 0;
		s->beat_t = jiffies;
		s->logpos = dm6467_rproc_log_pos(d);
		mutex_unlock(&s->lock);
	}
	if (health_ms && !s->fault[0] && (st == SR_IDLE || st == SR_UP) && d->running &&
	    d->rproc->state == RPROC_RUNNING && !d->in_reset && !d->parked) {
		if (ioread32(d->bootcmplt + DM_BOOTCMPLT_REG) == 0xffffffff) {
			/* its slave reads all ones: wedged (with bridge_retry finite) or gone */
			dm6467_rproc_fault(d, "pci: the chip does not answer through BAR2 (wedged?)");
		} else if (d->ti) {
			void __iomem *c = dm_ctl(d);
			u32 cst, beat;

			if (ioread32(d->mbox) != DM_TI_MAGIC) {
				dm6467_rproc_fault(d, "ti: the mailbox lost its HDXT");
			} else if (ioread32(c) == DM_CTL_MAGIC) {
				beat = ioread32(c + DM_CTL_BEAT);
				cst = ioread32(c + DM_CTL_STATE);
				/* hdxctl does not beat while it runs a command (apps, dsp, park) */
				if (beat != s->beat || (cst != 0 && cst != 2 && cst != 3)) {
					s->beat = beat;
					s->beat_t = jiffies;
				} else if (health_beat_s &&
					   time_after(jiffies, s->beat_t + health_beat_s * HZ)) {
					char m[64];

					snprintf(m, sizeof(m), "ti: hdxctl does not beat (%u s)", health_beat_s);
					dm6467_rproc_fault(d, m);
				}
			}
		} else {
			size_t pos = dm6467_rproc_log_pos(d);

			/* armavc's assert (H26xCodecEnc.c:2481, 2026-11-25) and the like */
			if (dm6467_rproc_log_find(d, s->logpos, "Assertion"))
				dm6467_rproc_fault(d, "polycom: an assertion in its log");
			else if (dm6467_rproc_log_find(d, s->logpos, "Kernel panic"))
				dm6467_rproc_fault(d, "polycom: kernel panic");
			s->logpos = pos > 64 ? pos - 64 : 0;
			if (polycom_park_windows && dm6467_rproc_ipc_up(d) && !(s->ticks++ % 5)) {
				int n;

				for (n = 0; n < 32; n++)
					if (!ioread32(d->pci_regs + DM_PCIADDSUB(n)))
						iowrite32(discard_pci & ~(DM_WIN_SIZE - 1),
							  d->pci_regs + DM_PCIADDSUB(n));
			}
		}
	} else if (st != SR_QUIESCE && st != SR_RESET && !s->fault[0] && !d->running) {
		s->beat_t = jiffies;
	}
	queue_delayed_work(dm6467_wq, &s->health, msecs_to_jiffies(health_ms ?: 5000));
}

static void dm6467_safe_init(struct dm6467 *d)
{
	struct dm_safe *s;

	if (d->idx < 0 || d->idx >= DM_MAX)
		return;
	s = &dm_safe[d->idx];
	if (!s->init) {
		mutex_init(&s->lock);
		s->init = true;
	}
	s->d = d;
	s->state = SR_IDLE;
	s->fault[0] = 0;
	s->beat_t = jiffies;
	INIT_DELAYED_WORK(&s->health, dm6467_health_work);
	INIT_WORK(&s->recover, dm6467_safe_recover);
	/* the bridge above: a target that answers "retry" forever must not keep the PPC */
	{
		struct pci_dev *br = d->pdev->bus->self;
		u32 old;

		if (bridge_retry && br && br->vendor == 0x12d8 && br->device == 0x8150) {
			pci_read_config_dword(br, 0x78, &old);
			if (old != bridge_retry) {
				pci_write_config_dword(br, 0x78, bridge_retry);
				dev_info(&d->pdev->dev, "safe: retry counter of %s %08x -> %08x (bridge_retry)\n",
					 pci_name(br), old, bridge_retry);
			}
		}
	}
	/* every reset is the guarded one now: the remoteproc recovery may run */
	d->rproc->recovery_disabled = false;
	queue_delayed_work(dm6467_wq, &s->health, msecs_to_jiffies(5000));
}

static void dm6467_safe_exit(struct dm6467 *d)
{
	struct dm_safe *s = dm_safe_of(d);

	if (!s)
		return;
	cancel_delayed_work_sync(&s->health);
	cancel_work_sync(&s->recover);
}

/*
 * echo safe|quiesce|clear > /sys/bus/pci/devices/<bdf>/safe_reset
 * (not "reset": that one is the PCI core's)
 */
static ssize_t safe_reset_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	struct dm6467 *d = dev_get_drvdata(dev);
	struct dm_safe *s = dm_safe_of(d);
	int ret = 0;

	if (!s)
		return -ENODEV;
	if (sysfs_streq(buf, "safe")) {
		ret = dm6467_safe_reset(d, "manual", false);
	} else if (sysfs_streq(buf, "clear")) {
		s->consec = 0;
		s->fault[0] = 0;
		if (s->state == SR_FAILED || s->state == SR_INERT)
			s->state = SR_IDLE;
	} else if (sysfs_streq(buf, "quiesce")) {
		/* to look at it: the host stops, the chip is quieted and left inert */
		if (!mutex_trylock(&s->lock))
			return -EBUSY;
		if (dm6467_peer_block(d, "quiesce")) {
			mutex_unlock(&s->lock);
			return -EBUSY;
		}
		s->state = SR_QUIESCE;
		dm6467_safe_tell_client(d, false);
		if (d->rproc->state == RPROC_RUNNING || d->rproc->state == RPROC_CRASHED)
			rproc_shutdown(d->rproc);
		s->last_bad = dm6467_host_quiesce(d);
		s->state = SR_INERT;
		mutex_unlock(&s->lock);
		ret = s->last_bad ? -EBUSY : 0;
	} else {
		ret = -EINVAL;
	}
	return ret ?: count;
}
static DEVICE_ATTR_WO(safe_reset);

/* one line, key=value (tools/api, hdx-watchdog, hdx-dm-reset) */
static ssize_t reset_status_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	struct dm6467 *d = dev_get_drvdata(dev);
	struct dm_safe *s = dm_safe_of(d);
	int st;

	if (!s)
		return -ENODEV;
	st = READ_ONCE(s->state);
	return sysfs_emit(buf, "state=%s rproc=%s stack=%s health=%s resets=%u fails=%u consec=%u locked=%u faults=%u last_rc=%d last_ms=%u last_tries=%u last_t=%lld bad=%02x path=%s why=\"%s\" fault=\"%s\"\n",
			  sr_names[st], dm_rproc_state(d->rproc),
			  (d->started ? d->ti : dm6467_wants_ti(d)) ? "ti" : "polycom",
			  s->fault[0] ? "fault" : "ok", s->resets, s->fails, s->consec,
			  safe_lock_after && s->consec >= safe_lock_after, s->faults, s->last_rc,
			  s->last_ms, s->last_tries, (long long)s->last_t, s->last_bad,
			  s->path ?: "-", s->why, s->fault);
}
static DEVICE_ATTR_RO(reset_status);

/* -------------------------------------------------------------------- */
/* Peer DMA: another PCI master writes in its DDR (doc 60)                */

#define DM_PCIBARTRL(n)		(0x1c0 + 4 * (n))
#define DM_PEER_BEAT_MS		1500	/* the lease is dead without a beat this long */

/*
 * No peer may write any more, and none is writing when this returns.  The
 * order matters: peer_ok first, so that a peer_begin() that gets the
 * semaphore after us sees it; the one that got it before us is waited for.
 * That wait is bounded: the master of a transfer stops at its deadline
 * (and peer_end() comes only after its posted writes are through).  The
 * permission comes back only with the next boot of the ti stack.  An
 * error: a master that could not be stopped (peer_stuck), the chip must not
 * be parked nor reset.
 */
static int dm6467_peer_block(struct dm6467 *d, const char *why)
{
	bool was = READ_ONCE(d->peer_ok);

	WRITE_ONCE(d->peer_ok, false);
	down_write(&dm6467_peer_sem);
	up_write(&dm6467_peer_sem);
	if (dm6467_peer_stuck) {
		dev_err(&d->pdev->dev, "peer: the master of a failed transfer may still write here: no %s (cold boot)\n",
			why);
		return -EBUSY;
	}
	if (was && peer_dma)
		dev_info(&d->pdev->dev, "peer: closed (%s), no transfer in flight\n", why);
	return 0;
}

static void dm6467_peer_allow(struct dm6467 *d)
{
	down_write(&dm6467_peer_sem);
	d->peer_boot++;
	if (!d->gone)
		WRITE_ONCE(d->peer_ok, true);
	up_write(&dm6467_peer_sem);
}

#define HPR_ACCESS
typedef void __iomem *hpr_io_t;
#define hpr_rd(l, o)	ioread32((l) + (o))
#define hpr_wr(l, o, v)	iowrite32(v, (l) + (o))
#define hpr_mb()	mb()
#include <media/hdx-peer-ring.h>

static_assert(HPR_PAGE == DM6467_PEER_LEASE && HPR_MAGIC == DM6467_PEER_MAGIC &&
	      HPR_CMEM_LO == DM6467_PEER_CMEM_LO && HPR_CMEM_HI == DM6467_PEER_CMEM_HI &&
	      HPR_VERSION != DM6467_PEER_VERSION && HPR_BEAT_MS == DM_PEER_BEAT_MS);
/* what the two versions have in the same place */
static_assert(HPR_O_MAGIC == DM6467_PEER_O_MAGIC && HPR_O_VERSION == DM6467_PEER_O_VERSION &&
	      HPR_O_STATE == DM6467_PEER_O_STATE && HPR_O_BEAT == DM6467_PEER_O_BEAT &&
	      HPR_O_NONCE == DM6467_PEER_O_NONCE && HPR_O_BUSY == DM6467_PEER_O_BUSY);

static void __iomem *dm_lease(struct dm6467 *d)
{
	return d->link + (DM6467_PEER_LEASE - DM6467_LINK_BASE);
}

/* Under peer_sem (read): is it up, healthy and reachable through BAR4? */
static int dm6467_peer_check(struct dm6467 *d)
{
	struct dm_safe *s = dm_safe_of(d);
	u32 id = 0, b4 = 0, msk, trl, slv;
	u16 cmd = 0;
	int st;

	if (!peer_dma)
		return -EPERM;
	if (!READ_ONCE(d->peer_ok) || d->gone || d->in_reset || d->parked || !d->ti ||
	    !d->running || d->rproc->state != RPROC_RUNNING || !s)
		return -ENODEV;
	st = READ_ONCE(s->state);
	if (s->fault[0] || (st != SR_IDLE && st != SR_UP))
		return -EIO;
	pci_read_config_dword(d->pdev, PCI_VENDOR_ID, &id);
	pci_read_config_word(d->pdev, PCI_COMMAND, &cmd);
	pci_read_config_dword(d->pdev, PCI_BASE_ADDRESS_4, &b4);
	if (id != 0xb002104c || !(cmd & PCI_COMMAND_MEMORY) ||
	    (b4 & PCI_BASE_ADDRESS_MEM_MASK) != (u32)pci_bus_address(d->pdev, 4))
		return -EIO;
	/* the window of BAR4 is the DDR from its start, 1:1 (SPRUER2B 2.5.1.2) */
	msk = ioread32(d->pci_regs + DM_PCIBAR0MSK + 4 * 4);
	trl = ioread32(d->pci_regs + DM_PCIBARTRL(4));
	slv = ioread32(d->pci_regs + DM_PCISLVCNTL);
	if (msk == 0xffffffff || (msk & trl & 0xfffffff0) != DM_DDR_BASE ||
	    (u64)DM6467_PEER_CMEM_HI - DM_DDR_BASE > (u64)(~(msk & 0xfffffff0)) + 1 ||
	    !(slv & BIT(16 + 4)) || !(slv & BIT(0))) {
		dev_err_ratelimited(&d->pdev->dev, "peer: BAR4 mask %08x, translation %08x, control %08x: not the DDR\n",
				    msk, trl, slv);
		return -EIO;
	}
	if (ioread32(d->mbox) != DM_TI_MAGIC)
		return -EIO;
	return 0;
}

/* Under peer_sem (read): the lease, the same as when it was opened if @p has one */
static int dm6467_peer_lease(struct dm6467 *d, const struct dm6467_peer *p, struct dm6467_peer *out)
{
	void __iomem *l = dm_lease(d);
	u32 phys, len, guard, nonce, beat;

	if (ioread32(l + DM6467_PEER_O_MAGIC) != DM6467_PEER_MAGIC ||
	    ioread32(l + DM6467_PEER_O_VERSION) != DM6467_PEER_VERSION ||
	    ioread32(l + DM6467_PEER_O_STATE) != 1)
		return -ENOENT;
	phys = ioread32(l + DM6467_PEER_O_PHYS);
	len = ioread32(l + DM6467_PEER_O_LEN);
	guard = ioread32(l + DM6467_PEER_O_GUARD);
	nonce = ioread32(l + DM6467_PEER_O_NONCE);
	if (ioread32(l + DM6467_PEER_O_CHECK) != (phys ^ len ^ guard ^ nonce ^ DM6467_PEER_MAGIC))
		return -EBADMSG;
	if (phys < DM6467_PEER_CMEM_LO || phys >= DM6467_PEER_CMEM_HI || (phys & ~PAGE_MASK) ||
	    (len & 3) || len > DM6467_PEER_MAX || len > DM6467_PEER_CMEM_HI - phys ||
	    (guard & 3) || guard < DM6467_PEER_GUARD_MIN || guard >= len / 2)
		return -ERANGE;
	if (p && (p->nonce != nonce || p->boot != d->peer_boot || p->len != len - 2 * guard ||
		  p->bus != (u32)pci_bus_address(d->pdev, 4) + (phys + guard - DM_DDR_BASE)))
		return -ESTALE;
	beat = ioread32(l + DM6467_PEER_O_BEAT);
	if (!p || beat != d->peer_beat) {
		d->peer_beat = beat;
		d->peer_beat_t = jiffies;
	} else if (time_after(jiffies, d->peer_beat_t + msecs_to_jiffies(DM_PEER_BEAT_MS))) {
		return -ETIME;
	}
	if (out) {
		out->bus = (u32)pci_bus_address(d->pdev, 4) + (phys + guard - DM_DDR_BASE);
		out->len = len - 2 * guard;
		out->nonce = nonce;
		out->boot = d->peer_boot;
	}
	return 0;
}

struct pci_dev *dm6467_rproc_pdev(struct dm6467 *d)
{
	return d->pdev;
}
EXPORT_SYMBOL_GPL(dm6467_rproc_pdev);

/**
 * dm6467_rproc_peer_open - find and check the buffer leased by the DaVinci
 * @d: the DM6467
 * @p: the answer
 *
 * One user at a time (the caller serializes).  It gives no permission to
 * write: that is dm6467_rproc_peer_begin().  Waits half a second to see
 * the lease beat.
 */
int dm6467_rproc_peer_open(struct dm6467 *d, struct dm6467_peer *p)
{
	u32 beat;
	int ret;

	if (!down_read_trylock(&dm6467_peer_sem))
		return -EBUSY;
	ret = dm6467_peer_check(d);
	if (!ret)
		ret = dm6467_peer_lease(d, NULL, p);
	if (!ret) {
		beat = d->peer_beat;
		msleep(500);
		if (ioread32(dm_lease(d) + DM6467_PEER_O_BEAT) == beat)
			ret = -ETIME;
	}
	up_read(&dm6467_peer_sem);
	return ret;
}
EXPORT_SYMBOL_GPL(dm6467_rproc_peer_open);

/**
 * dm6467_rproc_peer_begin - may a peer write [off, off + len) of the payload?
 * @d: the DM6467
 * @p: the lease (dm6467_rproc_peer_open())
 * @off: offset in the payload
 * @len: bytes
 *
 * Return: 0, and no reset of any DM6467 starts until
 * dm6467_rproc_peer_end(), from the same thread, which must come soon
 * (a fraction of a second); or an error, and nothing may be written.
 */
int dm6467_rproc_peer_begin(struct dm6467 *d, const struct dm6467_peer *p, u32 off, u32 len)
{
	void __iomem *l = dm_lease(d);
	int ret;

	if (!len || ((off | len) & 3) || off > p->len || len > p->len - off)
		return -ERANGE;
	if (!down_read_trylock(&dm6467_peer_sem))
		return -EBUSY;
	ret = dm6467_peer_check(d);
	if (!ret)
		ret = dm6467_peer_lease(d, p, NULL);
	if (!ret) {
		/*
		 * Our flag, read back (so it is in its DDR), and only then its
		 * state again; the DaVinci writes "closing" and then reads our
		 * flag: one of the two sees the other.
		 */
		iowrite32(1, l + DM6467_PEER_O_BUSY);
		ioread32(l + DM6467_PEER_O_BUSY);
		ret = dm6467_peer_lease(d, p, NULL);
		if (ret)
			iowrite32(0, l + DM6467_PEER_O_BUSY);
	}
	if (ret)
		up_read(&dm6467_peer_sem);
	return ret;
}
EXPORT_SYMBOL_GPL(dm6467_rproc_peer_begin);

/**
 * dm6467_rproc_peer_end - the transfer is over
 * @d: the DM6467
 * @err: 0, or what went wrong: no peer until the next boot of the ti stack;
 *	-ENOTRECOVERABLE: the master could not be stopped, so no DM6467 may be
 *	reset either (cold boot)
 *
 * Before this the caller must know that its master stopped and must have
 * read something from it (a read completion does not pass the writes that
 * the bridge above the master still had to forward).  The read here does
 * the same with the bridge above the DM6467 and its slave (SPRUER2B
 * 2.5.2.2.2: a read is taken with its write buffer empty).  After an
 * error the chip is not touched.
 */
void dm6467_rproc_peer_end(struct dm6467 *d, int err)
{
	void __iomem *l = dm_lease(d);

	if (err) {
		WRITE_ONCE(d->peer_ok, false);
		if (err == -ENOTRECOVERABLE)
			WRITE_ONCE(dm6467_peer_stuck, true);
		dev_err(&d->pdev->dev, "peer: transfer failed (%d): closed until the next boot of DM6467 #%d\n",
			err, d->idx);
		dm6467_safe_uevent(d, "peer-error", "a transfer of a PCI peer failed");
	} else {
		ioread32(l + DM6467_PEER_O_BUSY);
		iowrite32(0, l + DM6467_PEER_O_BUSY);
		ioread32(l + DM6467_PEER_O_BUSY);
	}
	up_read(&dm6467_peer_sem);
}
EXPORT_SYMBOL_GPL(dm6467_rproc_peer_end);

/* Tell the DaVinci's program what is in the payload now (and to check it) */
int dm6467_rproc_peer_job(struct dm6467 *d, const struct dm6467_peer *p, u32 seq, u32 off,
			  u32 len, u32 seed)
{
	void __iomem *j = dm_lease(d) + DM6467_PEER_O_JOB;
	int ret;

	if (!down_read_trylock(&dm6467_peer_sem))
		return -EBUSY;
	ret = dm6467_peer_check(d);
	if (!ret)
		ret = dm6467_peer_lease(d, p, NULL);
	if (!ret) {
		iowrite32(off, j + 4);
		iowrite32(len, j + 8);
		iowrite32(seed, j + 12);
		wmb();		/* the sequence last */
		iowrite32(seq, j);
		ioread32(j);
	}
	up_read(&dm6467_peer_sem);
	return ret;
}
EXPORT_SYMBOL_GPL(dm6467_rproc_peer_job);

/* The DM6467_PEER_NRES words of its answer, the sequence of the job first */
int dm6467_rproc_peer_result(struct dm6467 *d, const struct dm6467_peer *p, u32 *res)
{
	void __iomem *r = dm_lease(d) + DM6467_PEER_O_RES;
	int i, ret;

	if (!down_read_trylock(&dm6467_peer_sem))
		return -EBUSY;
	ret = dm6467_peer_check(d);
	if (!ret)
		ret = dm6467_peer_lease(d, p, NULL);
	if (!ret) {
		res[0] = ioread32(r);
		rmb();		/* the sequence is written last */
		for (i = 1; i < DM6467_PEER_NRES; i++)
			res[i] = ioread32(r + 4 * i);
	}
	up_read(&dm6467_peer_sem);
	return ret;
}
EXPORT_SYMBOL_GPL(dm6467_rproc_peer_result);

/* ---- the ring (media/hdx-peer-ring.h) ---- */

struct dm_ring {
	u32 boot, sum, guard, held;
	u32 phys[HPR_MAXBUF];
	struct hpr_host h;
};

static struct dm_ring *dm_ring_of(struct dm6467_ring *r)
{
	BUILD_BUG_ON(sizeof(struct dm_ring) > sizeof(r->priv));
	return (struct dm_ring *)r->priv;
}

/* Under peer_sem (read): the page has the ring of @r (or any, if @lease) */
static int dm6467_ring_lease(struct dm6467 *d, struct dm6467_ring *r, struct hpr_lease *lease)
{
	void __iomem *l = dm_lease(d);
	struct dm_ring *g = dm_ring_of(r);
	unsigned long now = jiffies;
	u32 beat;

	if (ioread32(l + HPR_O_MAGIC) != HPR_MAGIC || ioread32(l + HPR_O_VERSION) != HPR_VERSION ||
	    ioread32(l + HPR_O_STATE) != HPR_ST_OPEN)
		return lease ? -ENOENT : -ESTALE;
	if (lease) {
		hpr_lease_read(l, lease);
		if (ioread32(l + HPR_O_CHECK) != hpr_lease_sum(lease))
			return -EBADMSG;
		if (!hpr_lease_ok(lease))
			return -ERANGE;
	} else if (g->boot != d->peer_boot || ioread32(l + HPR_O_NONCE) != g->h.nonce ||
		   ioread32(l + HPR_O_CHECK) != g->sum) {
		/* what is in the page is not used again, only what was checked then */
		return -ESTALE;
	}
	/*
	 * A beat that changed moved after the last time we read it, and no
	 * more than that is known: after minutes without frames a new value
	 * does not say that the program is alive now, the next one does.
	 */
	beat = ioread32(l + HPR_O_BEAT);
	if (beat != d->ring_beat)
		d->ring_moved_t = d->ring_beat_t;
	d->ring_beat = beat;
	d->ring_beat_t = now;
	if (!lease && time_after(now, d->ring_moved_t + msecs_to_jiffies(HPR_BEAT_MS)))
		return -ETIME;
	return 0;
}

#define DM_PATH_ERR	(PCI_STATUS_PARITY | PCI_STATUS_SIG_TARGET_ABORT | \
			 PCI_STATUS_REC_TARGET_ABORT | PCI_STATUS_REC_MASTER_ABORT | \
			 PCI_STATUS_SIG_SYSTEM_ERROR | PCI_STATUS_DETECTED_PARITY)

static const char * const dm_path_name[DM6467_PEER_NPATH] = {
	"master", "bridge of the master", "bridge of the DM6467", "DM6467",
};

static bool dm_is_pericom(struct pci_dev *p)
{
	return p->vendor == 0x12d8 && p->device == 0x8150;
}

/* does the bridge forward [lo, hi] downstream?  what the hardware has */
static bool dm_bridge_hits(struct pci_dev *br, u32 lo, u32 hi, bool whole)
{
	static const int regs[] = { PCI_MEMORY_BASE, PCI_PREF_MEMORY_BASE };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(regs); i++) {
		u32 v = 0, base, limit;

		pci_read_config_dword(br, regs[i], &v);
		base = (v & 0xfff0) << 16;
		limit = (v & 0xfff00000) | 0xfffff;
		if (base > limit)
			continue;
		if (whole ? (lo >= base && hi <= limit) : (lo <= limit && hi >= base))
			return true;
	}
	return false;
}

/*
 * The topology, the permissions and the windows of doc 60, from the
 * hardware; then the old errors are logged and cleared.  0x6a of the
 * PI7C8150 (as in the Intel 21150: a posted write was dropped) is not
 * cleared, only its new bits count.
 */
static int dm6467_path_setup(struct dm6467 *d, struct pci_dev *master, u32 lo, u32 hi,
			     struct dm6467_peer_path *path)
{
	struct pci_dev *t = d->pdev, *mb = master->bus->self, *tb = t->bus->self;
	u16 cm = 0, cmb = 0, ct = 0, ctb = 0;
	int i;

	path->note[0] = 0;
	if (!mb || !tb || mb == tb || mb->bus != tb->bus) {
		strscpy(path->note, "not the topology of doc 60");
		return -ENXIO;
	}
	pci_read_config_word(master, PCI_COMMAND, &cm);
	pci_read_config_word(mb, PCI_COMMAND, &cmb);
	pci_read_config_word(t, PCI_COMMAND, &ct);
	pci_read_config_word(tb, PCI_COMMAND, &ctb);
	if (!(cm & PCI_COMMAND_MASTER) || !(cmb & PCI_COMMAND_MASTER) ||
	    !(ctb & PCI_COMMAND_MASTER) || !(ctb & PCI_COMMAND_MEMORY) ||
	    !(ct & PCI_COMMAND_MEMORY) || (cm & cmb & ct & ctb) == 0xffff) {
		snprintf(path->note, sizeof(path->note),
			 "commands: master %04x, its bridge %04x, DM6467 %04x, its bridge %04x",
			 cm, cmb, ct, ctb);
		return -ENXIO;
	}
	if (!dm_bridge_hits(tb, lo, hi - 1, true) || dm_bridge_hits(mb, lo, hi - 1, false)) {
		snprintf(path->note, sizeof(path->note),
			 "the windows of the bridges do not route %08x-%08x", lo, hi - 1);
		return -ENXIO;
	}
	path->dev[0] = master;
	path->dev[1] = mb;
	path->dev[2] = tb;
	path->dev[3] = t;
	for (i = 0; i < DM6467_PEER_NPATH; i++) {
		struct pci_dev *p = path->dev[i];
		u16 st = 0, sec = 0;

		pci_read_config_word(p, PCI_STATUS, &st);
		if (st & DM_PATH_ERR)
			pci_write_config_word(p, PCI_STATUS, st & DM_PATH_ERR);
		if (pci_is_bridge(p)) {
			pci_read_config_word(p, PCI_SEC_STATUS, &sec);
			if (sec & DM_PATH_ERR)
				pci_write_config_word(p, PCI_SEC_STATUS, sec & DM_PATH_ERR);
		}
		path->serr[i] = 0;
		if (dm_is_pericom(p))
			pci_read_config_dword(p, 0x68, &path->serr[i]);
		if ((st | sec) & DM_PATH_ERR)
			pci_info(p, "peer: old errors of the %s cleared: status %04x, secondary %04x\n",
				 dm_path_name[i], st, sec);
	}
	return 0;
}

static int dm6467_path_errors(struct dm6467_peer_path *path)
{
	int i, ret = 0;

	for (i = 0; i < DM6467_PEER_NPATH; i++) {
		struct pci_dev *p = path->dev[i];
		u16 st = 0xffff, sec = 0;
		u32 serr = path->serr[i];

		pci_read_config_word(p, PCI_STATUS, &st);
		if (pci_is_bridge(p))
			pci_read_config_word(p, PCI_SEC_STATUS, &sec);
		if (dm_is_pericom(p))
			pci_read_config_dword(p, 0x68, &serr);
		if (!((st | sec) & DM_PATH_ERR) && !((serr & ~path->serr[i]) >> 16 & 0xff))
			continue;
		if (!ret)
			snprintf(path->note, sizeof(path->note),
				 "%s %s: status %04x, secondary %04x, 0x68 %08x -> %08x",
				 dm_path_name[i], pci_name(p), st, sec, path->serr[i], serr);
		pci_err(p, "peer: PCI errors of the %s: status %04x, secondary %04x, 0x68 %08x -> %08x\n",
			dm_path_name[i], st, sec, path->serr[i], serr);
		ret = -EIO;
	}
	return ret;
}

static int dm6467_ring_open(struct dm6467 *d, struct pci_dev *master, u32 w, u32 h,
			    struct dm6467_ring *r, struct dm6467_peer_path *path)
{
	struct dm_ring *g = dm_ring_of(r);
	u32 base = (u32)pci_bus_address(d->pdev, 4), beat, i, b;
	struct hpr_lease s;
	int ret;

	memset(r, 0, sizeof(*r));
	path->note[0] = 0;
	if (!down_read_trylock(&dm6467_peer_sem))
		return -EBUSY;
	ret = dm6467_peer_check(d);
	if (!ret)
		ret = dm6467_ring_lease(d, r, &s);
	if (!ret && (s.width != w || s.height != h))
		ret = -ENOENT;		/* hdx-ticam is about to open another one */
	if (!ret) {
		beat = d->ring_beat;
		msleep(500);
		if (ioread32(dm_lease(d) + HPR_O_BEAT) == beat)
			ret = -ETIME;
	}
	if (!ret) {
		r->bus_lo = ~0U;
		for (i = 0; i < s.nbuf; i++) {
			b = base + (s.phys[i] + s.guard - DM_DDR_BASE);
			if (b < base)
				ret = -ERANGE;
			g->phys[i] = s.phys[i];
			r->bus_lo = min(r->bus_lo, b);
			r->bus_hi = max(r->bus_hi, b + s.frame);
		}
		if (!hpr_bus_ok(r->bus_lo, r->bus_hi, r->bus_lo, s.frame))
			ret = -ERANGE;	/* e.g. the #0: its BAR4 is the SDRAM of the DM642 */
	}
	if (!ret)
		ret = dm6467_path_setup(d, master, r->bus_lo, r->bus_hi, path);
	if (!ret) {
		r->width = w;
		r->height = h;
		r->frame = s.frame;
		r->nbuf = s.nbuf;
		g->guard = s.guard;
		g->boot = d->peer_boot;
		g->sum = hpr_lease_sum(&s);
		g->held = ~0U;
		hpr_host_open(dm_lease(d), &g->h, s.nbuf, s.nonce);
		/* the same ring still, after what hpr_host_open() wrote */
		ret = dm6467_ring_lease(d, r, NULL);
	}
	up_read(&dm6467_peer_sem);
	return ret;
}

static int dm6467_ring_begin(struct dm6467 *d, struct dm6467_ring *r, u32 *buf, u32 *bus)
{
	struct dm_ring *g = dm_ring_of(r);
	void __iomem *l = dm_lease(d);
	int ret, i = -1;

	if (!r->nbuf)
		return -EINVAL;
	if (!down_read_trylock(&dm6467_peer_sem))
		return -EBUSY;
	ret = dm6467_peer_check(d);
	if (!ret)
		ret = dm6467_ring_lease(d, r, NULL);
	if (!ret) {
		/* as in dm6467_rproc_peer_begin(): our flag, and then its state again */
		iowrite32(1, l + HPR_O_BUSY);
		ioread32(l + HPR_O_BUSY);
		ret = dm6467_ring_lease(d, r, NULL);
		if (!ret) {
			i = hpr_host_take(l, &g->h);
			if (i < 0)
				ret = -ENOBUFS;
		}
		if (ret)
			iowrite32(0, l + HPR_O_BUSY);
	}
	if (ret) {
		up_read(&dm6467_peer_sem);
		return ret;
	}
	g->held = i;
	*buf = i;
	*bus = (u32)pci_bus_address(d->pdev, 4) + (g->phys[i] + g->guard - DM_DDR_BASE);
	return 0;
}

/*
 * The read of the DDR goes after all that was posted to the DM6467 through
 * its bridge (see dm6467_rproc_peer_end()).  An answer that is not our flag
 * is a chip that does not answer, or a page that somebody else wrote.
 */
static int dm6467_ring_drain(struct dm6467 *d, struct dm6467_peer_path *path)
{
	u32 v = ioread32(dm_lease(d) + HPR_O_BUSY);

	if (v != 1) {
		snprintf(path->note, sizeof(path->note), "BUSY reads %08x after the transfer", v);
		return -EIO;
	}
	return dm6467_path_errors(path);
}

static void dm6467_ring_end(struct dm6467 *d, struct dm6467_ring *r, u32 buf,
			    struct hpr_meta *m, int err)
{
	struct dm_ring *g = dm_ring_of(r);
	void __iomem *l = dm_lease(d);

	if (WARN_ON_ONCE(buf >= r->nbuf || g->held != buf))
		err = err ?: -EINVAL;
	else if (!err && m)
		hpr_host_publish(l, &g->h, buf, m);
	else if (!err)
		hpr_host_abort(l, &g->h, buf);
	g->held = ~0U;
	dm6467_rproc_peer_end(d, err);
}

static const struct dm6467_peer_ops dm6467_peer_ops = {
	.get = dm6467_rproc_get,
	.put = dm6467_rproc_put,
	.ring_open = dm6467_ring_open,
	.ring_begin = dm6467_ring_begin,
	.ring_drain = dm6467_ring_drain,
	.ring_end = dm6467_ring_end,
};

const struct dm6467_peer_ops *dm6467_rproc_peer_ops(void)
{
	return &dm6467_peer_ops;
}
EXPORT_SYMBOL_GPL(dm6467_rproc_peer_ops);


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
	&dev_attr_ti_reset.attr,
	&dev_attr_ti_ctl.attr,
	&dev_attr_safe_reset.attr,
	&dev_attr_reset_status.attr,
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
	mutex_init(&d->kc_lock);
	INIT_DELAYED_WORK(&d->work, dm6467_poll);

	d->bar0 = pcim_iomap_range(pdev, 0, 0, 0x8000);
	d->bootcmplt = pcim_iomap_range(pdev, 2, DM_BOOTCMPLT_OFF, 0x1000);
	d->pci_regs = pcim_iomap_range(pdev, 2, DM_PCI_REGS, 0x1000);
	d->ppc_info = pcim_iomap_range(pdev, 4, DM_PPC_INFO - DM_DDR_BASE, DM_PPC_INFO_LEN);
	d->mbox = pcim_iomap_range(pdev, 4, DM_TI_MBOX - DM_DDR_BASE, DM_TI_MBOX_LEN);
	d->link = pcim_iomap_range(pdev, 4, DM6467_LINK_BASE - DM_DDR_BASE, DM6467_LINK_SIZE);
	d->wdt = pcim_iomap_range(pdev, 2, DM_WDT_PAGE, 0x1000);
	if (IS_ERR(d->bar0) || IS_ERR(d->bootcmplt) || IS_ERR(d->pci_regs) ||
	    IS_ERR(d->ppc_info) || IS_ERR(d->mbox) || IS_ERR(d->link) || IS_ERR(d->wdt))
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
	 * The buffers of the DaVinci -> host direction: see rx_pool_lazy.
	 * Without them only that direction is missing.
	 */
	mutex_init(&d->rxpool_lock);
	d->rxpool_size = PAGE_ALIGN((size_t)rx_pool_kb * SZ_1K);
	d->rxpool2_size = PAGE_ALIGN((size_t)rx_pool2_kb * SZ_1K);
	if (!rx_pool_lazy) {
		dm6467_rxpool_get(d, 0);
		dm6467_rxpool_get(d, 1);
	}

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
	if (d->idx >= 0 && d->idx < DM_MAX) {
		mutex_lock(&dm6467_devs_lock);
		dm6467_devs[d->idx] = d;
		mutex_unlock(&dm6467_devs_lock);
	}
	dm6467_safe_init(d);
	return 0;
}

static void dm6467_remove(struct pci_dev *pdev)
{
	struct dm6467 *d = pci_get_drvdata(pdev);

	mutex_lock(&dm6467_devs_lock);
	if (d->idx >= 0 && d->idx < DM_MAX && dm6467_devs[d->idx] == d)
		dm6467_devs[d->idx] = NULL;
	mutex_unlock(&dm6467_devs_lock);
	if (d->kc_ops)
		dev_warn(&pdev->dev, "unbound with an in-kernel client attached\n");
	mutex_lock(&d->tx_lock);
	d->gone = true;
	mutex_unlock(&d->tx_lock);
	dm6467_peer_block(d, "remove");
	dm6467_safe_exit(d);
	dm6467_del_link(d);
	misc_deregister(&d->dvt_misc);
	misc_deregister(&d->misc);
	d->running = false;
	cancel_delayed_work_sync(&d->work);
	/*
	 * A running DM6467 keeps writing into the host buffers (printf, rings),
	 * which are devres-managed and freed after this: it is parked instead,
	 * reset (with the rule) and left waiting for a host in its boot ROM
	 * (BOOTSTAT 0), so that the next driver boots it without a reset of its
	 * own (e.g. the one of the initrd, which has no fencing).
	 */
	if (park_on_remove && d->started && !d->ti) {
		if (dm6467_reset_guarded(d))
			dev_err(&pdev->dev, "could not be parked: it keeps running\n");
		else
			dev_info(&pdev->dev, "parked (reset, waiting for a host)\n");
	}
}

static const struct pci_device_id dm6467_ids[] = {
	{ PCI_DEVICE(PCI_VENDOR_ID_TI, 0xb002) },	/* TMS320DM6467 */
	{ }
};
MODULE_DEVICE_TABLE(pci, dm6467_ids);

static struct pci_driver dm6467_driver = {
	.name = KBUILD_MODNAME,
	.id_table = dm6467_ids,
	.probe = dm6467_probe,
	.remove = dm6467_remove,
	.dev_groups = dm6467_groups,
};
static int __init dm6467_init(void)
{
	int ret;

	dm6467_wq = alloc_workqueue("dm6467", WQ_HIGHPRI | WQ_MEM_RECLAIM, 0);
	if (!dm6467_wq)
		return -ENOMEM;
	ret = pci_register_driver(&dm6467_driver);
	if (ret)
		destroy_workqueue(dm6467_wq);
	return ret;
}

static void __exit dm6467_exit(void)
{
	pci_unregister_driver(&dm6467_driver);
	destroy_workqueue(dm6467_wq);
}

module_init(dm6467_init);
module_exit(dm6467_exit);

MODULE_FIRMWARE(DM_FW_UBL);
MODULE_FIRMWARE(DM_FW_UBOOT);
MODULE_FIRMWARE(DM_FW_KERNEL);
MODULE_FIRMWARE(DM_FW_ROOTFS);
MODULE_FIRMWARE(DM_TI_FW_UBOOT);
MODULE_FIRMWARE(DM_TI_FW_SCRIPT);
MODULE_FIRMWARE(DM_TI_FW_RAMDISK);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("TI DM6467 (DaVinci HD) remote processor driver for the Polycom HDX");
