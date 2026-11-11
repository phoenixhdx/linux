// SPDX-License-Identifier: GPL-2.0
/*
 * hdx-dm642-srtp: the SRTP engine of a DM642 of the Polycom HDX as a
 * character device, /dev/hdx-srtp (ABI: include/uapi/linux/hdx_srtp.h).
 *
 * On demand: the first open() takes the DM642 "dsp" (3 by default), boots
 * the engine firmware (hdx/dm642-srtp.out) and gives it DMA memory: input
 * buffers, output slots and a status page, all mapped to the process; the
 * last close() stops it and gives the DSP back with the firmware it had.  A
 * DSP that already runs something (the camera pool of hdx-dm642-cam takes
 * #0, #2 and #3 on STREAMON and skips the running ones) is not taken: EBUSY.
 *
 * The protocol with the firmware is include/media/hdx-dm642-srtp-proto.h
 * (control block in the memory of the DSP through dm642_rproc).  The driver
 * only moves the queue entries, the contexts and o_tail; the policy (which
 * viewer gets what, the sending) is in the daemon hdx-srtpd.
 *
 * Doc: docs/hdx-fisico/diseno-drivers/41-motor-srtp-dm642.md.
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/random.h>
#include <linux/mutex.h>
#include <linux/remoteproc.h>
#include <linux/remoteproc/dm642.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <media/hdx-dm642-srtp-proto.h>
#include <uapi/linux/hdx_srtp.h>

#include "../ti/ti_dm642_link.h"

#define DRV_NAME	"hdx-dm642-srtp"
#define CHUNK		0x10000u		/* 64 KiB of DMA memory per allocation */
#define SPC		(CHUNK / HDXSRTP_SLOT)	/* slots per chunk */

static int dsp = 3;
module_param(dsp, int, 0644);
MODULE_PARM_DESC(dsp, "the DM642 of the engine (0..3; the #1 drives DVI 2)");

static char *firmware = "hdx/dm642-webrtc.out";	/* SRTP + Opus; hdx/dm642-srtp.out: SRTP only */
module_param(firmware, charp, 0644);
MODULE_PARM_DESC(firmware, "the engine firmware of the DM642");

static unsigned int in_bufs = 256;
module_param(in_bufs, uint, 0444);
MODULE_PARM_DESC(in_bufs, "input buffers (the plain RTP; also the history for NACKs)");

static unsigned int out_slots = HDXSRTP_NOUT;
module_param(out_slots, uint, 0444);
MODULE_PARM_DESC(out_slots, "output slots (<= 512)");

struct chunk {
	void *cpu;
	dma_addr_t bus;
};

static struct {
	struct mutex lock;
	bool open;
	struct rproc *rproc;
	struct device *dma;
	char prev_fw[64];
	unsigned int nin, nout, nch;
	struct chunk *ch;		/* in buffers, then out slots, then the stat page */
	u32 i_head;
	u32 oi_head;
	u32 cmd_seq;
} S;

/* ------------------------------------------------------------------ */

/*
 * The host only WRITES the control block in the memory of the DSP (posted writes through the BAR0
 * window); it never reads it while the DSP works (guía de depuración, trampa 12).  The DSP
 * answers by its PCI master in the status page of the host (struct hdxsrtp_stat).
 */
static int ctl_wr(u32 off, u32 v)
{
	__le32 le = cpu_to_le32(v);

	return dm642_rproc_mem_write(S.rproc, HDXSRTP_CTL_ADDR + off, &le, 4);
}

static struct hdxsrtp_stat *stat_page(void);

static u32 st_rd(unsigned int word)
{
	rmb();
	return le32_to_cpu(READ_ONCE(((__le32 *)stat_page())[word]));
}

#define ST(f)	st_rd(offsetof(struct hdxsrtp_stat, f) / 4)

static int command(u32 cmd, u32 arg, unsigned int ms)
{
	u32 seq = ++S.cmd_seq;

	ctl_wr(HDXSRTP_OFF(cmd), cmd);
	ctl_wr(HDXSRTP_OFF(cmd_arg), arg);
	ctl_wr(HDXSRTP_OFF(cmd_seq), seq);
	while (ms) {
		if (ST(cmd_ack) == seq)
			return 0;
		usleep_range(500, 1000);
		ms--;
	}
	return -ETIMEDOUT;
}

/* the first command after a boot may be taken as already seen: repeat CMD_NONE until the ack */
static int hello(void)
{
	int k;

	for (k = 0; k < 50; k++)
		if (!command(HDXSRTP_CMD_NONE, 0, 20))
			return 0;
	return -ETIMEDOUT;
}

/* buffer i of the whole area (input buffers first, then output slots) */
static u32 slot_bus(unsigned int i)
{
	return S.ch[i / SPC].bus + (i % SPC) * HDXSRTP_SLOT;
}

static struct hdxsrtp_stat *stat_page(void)
{
	return S.ch[S.nch - 1].cpu;
}

static void free_mem(void)
{
	unsigned int i;

	if (!S.ch)
		return;
	for (i = 0; i < S.nch; i++)
		if (S.ch[i].cpu)
			dma_free_coherent(S.dma, CHUNK, S.ch[i].cpu, S.ch[i].bus);
	kfree(S.ch);
	S.ch = NULL;
}

static int alloc_mem(void)
{
	unsigned int i;

	S.nin = round_up(in_bufs, SPC);
	S.nout = min_t(unsigned int, round_up(out_slots, SPC), HDXSRTP_NOUT);
	S.nch = (S.nin + S.nout) / SPC + 1;		/* + the stat page (a whole chunk: simple) */
	S.ch = kcalloc(S.nch, sizeof(*S.ch), GFP_KERNEL);
	if (!S.ch)
		return -ENOMEM;
	for (i = 0; i < S.nch; i++) {
		S.ch[i].cpu = dma_alloc_coherent(S.dma, CHUNK, &S.ch[i].bus, GFP_KERNEL);
		if (!S.ch[i].cpu) {
			free_mem();
			return -ENOMEM;
		}
		memset(S.ch[i].cpu, 0, CHUNK);
	}
	return 0;
}

static void engine_stop(void)
{
	command(HDXSRTP_CMD_STOP, 0, 500);
	rproc_shutdown(S.rproc);
	if (S.prev_fw[0])
		rproc_set_firmware(S.rproc, S.prev_fw);
	dm642_rproc_put(S.rproc);
	S.rproc = NULL;
	free_mem();
}

static int engine_start(void)
{
	struct rproc *r;
	unsigned int i;
	int ret;

	r = dm642_rproc_get(dsp);
	if (!r)
		return -ENODEV;
	if (r->state == RPROC_RUNNING) {	/* the DVI 2, the camera, a test */
		dm642_rproc_put(r);
		return -EBUSY;
	}
	S.rproc = r;
	S.dma = &dm642_rproc_link(r)->pdev->dev;
	strscpy(S.prev_fw, r->firmware ?: "", sizeof(S.prev_fw));
	ret = alloc_mem();
	if (ret)
		goto err_put;
	ret = rproc_set_firmware(r, firmware);
	if (!ret)
		ret = rproc_boot(r);
	if (ret) {
		dev_err(S.dma, DRV_NAME ": DM642 #%d: the engine did not boot (%d)\n", dsp, ret);
		goto err_mem;
	}
	S.cmd_seq = get_random_u32();
	ctl_wr(HDXSRTP_OFF(stat_addr), S.ch[S.nch - 1].bus);
	if (hello() || ST(magic) != HDXSRTP_MAGIC || ST(version) < 3 || ST(state) != HDXSRTP_ST_IDLE) {
		dev_err(S.dma, DRV_NAME ": DM642 #%d: not an SRTP engine firmware\n", dsp);
		ret = -ENODEV;
		goto err_boot;
	}
	for (i = 0; i < S.nout; i++)
		ctl_wr(HDXSRTP_OFF(o_addr) + 4 * i, slot_bus(S.nin + i));
	ctl_wr(HDXSRTP_OFF(o_nslots), S.nout);
	ctl_wr(HDXSRTP_OFF(o_tail), 0);
	ctl_wr(HDXSRTP_OFF(i_head), 0);
	S.i_head = 0;
	S.oi_head = 0;
	ctl_wr(HDXSRTP_OFF(oi_head), 0);
	ret = command(HDXSRTP_CMD_START, 0, 1000);
	if (!ret && ST(state) != HDXSRTP_ST_RUNNING)
		ret = -EIO;
	if (ret) {
		dev_err(S.dma, DRV_NAME ": DM642 #%d: START failed (%d)\n", dsp, ret);
		goto err_boot;
	}
	dev_info(S.dma, DRV_NAME ": DM642 #%d runs the engine (%u input buffers, %u slots)\n",
		 dsp, S.nin, S.nout);
	return 0;

err_boot:
	rproc_shutdown(r);
	if (S.prev_fw[0])
		rproc_set_firmware(r, S.prev_fw);
err_mem:
	free_mem();
err_put:
	dm642_rproc_put(r);
	S.rproc = NULL;
	return ret;
}

/* ------------------------------------------------------------------ */

static int srtp_open(struct inode *ino, struct file *f)
{
	int ret;

	mutex_lock(&S.lock);
	if (S.open) {
		ret = -EBUSY;
	} else {
		ret = engine_start();
		if (!ret)
			S.open = true;
	}
	mutex_unlock(&S.lock);
	return ret;
}

static int srtp_release(struct inode *ino, struct file *f)
{
	mutex_lock(&S.lock);
	if (S.open) {
		engine_stop();
		S.open = false;
		pr_info(DRV_NAME ": DM642 #%d released\n", dsp);
	}
	mutex_unlock(&S.lock);
	return 0;
}

static int srtp_mmap(struct file *f, struct vm_area_struct *vma)
{
	unsigned long size = vma->vm_end - vma->vm_start, a = vma->vm_start;
	unsigned int i;
	int ret = 0;

	if (vma->vm_pgoff || size > (unsigned long)S.nch * CHUNK)
		return -EINVAL;
	mutex_lock(&S.lock);
	for (i = 0; i < S.nch && a < vma->vm_end; i++, a += CHUNK) {
		unsigned long n = min_t(unsigned long, CHUNK, vma->vm_end - a);

		ret = remap_pfn_range(vma, a, page_to_pfn(virt_to_page(S.ch[i].cpu)), n,
				      vma->vm_page_prot);
		if (ret)
			break;
	}
	mutex_unlock(&S.lock);
	return ret;
}

static u32 st2_rd(unsigned int word)
{
	rmb();
	return le32_to_cpu(READ_ONCE(((__le32 *)((u8 *)stat_page() + HDXSRTP_STAT_2))[word]));
}

static long do_queue(struct hdx_srtp_queue *q)
{
	u32 i_tail = ST(i_tail), oi_tail = st2_rd(0);
	unsigned int k;
	bool srtp = false, opus = false;

	if (q->n > HDX_SRTP_QMAX)
		return -EINVAL;
	for (k = 0; k < q->n; k++) {
		struct hdx_srtp_ent *e = &q->e[k];
		u32 kind = e->type & 0xff, addr;
		__le32 w[8];

		if (e->buf >= S.nin)
			return -EINVAL;
		if (kind == HDXSRTP_JOB_SRTP) {
			if (e->len > HDXSRTP_MAXPKT)
				return -EINVAL;
			if (S.i_head - i_tail >= HDXSRTP_NIN)
				break;
		} else if (kind == HDXSRTP_JOB_OPUS_ENC || kind == HDXSRTP_JOB_OPUS_DEC) {
			/* up to 3840 bytes: consecutive buffers of the same DMA chunk */
			if (e->len > HDXSRTP_OPUS_MAXIN || e->arg >= HDXSRTP_NOPUS ||
			    (e->buf % SPC) * HDXSRTP_SLOT + e->len > CHUNK)
				return -EINVAL;
			if (S.oi_head - oi_tail >= HDXSRTP_NOIN)
				break;
		} else {
			return -EINVAL;
		}
		addr = slot_bus(e->buf);
		w[0] = cpu_to_le32(addr);
		w[1] = cpu_to_le32(e->len);
		w[2] = cpu_to_le32(e->ctx_lo);
		w[3] = cpu_to_le32(e->ctx_hi);
		w[4] = cpu_to_le32(e->cookie);
		w[5] = cpu_to_le32(e->type);
		w[6] = cpu_to_le32(e->arg);
		w[7] = cpu_to_le32(e->ctx_x);
		if (kind == HDXSRTP_JOB_SRTP) {
			dm642_rproc_mem_write(S.rproc, HDXSRTP_CTL_ADDR + HDXSRTP_OFF(in) +
					      (S.i_head % HDXSRTP_NIN) * sizeof(struct hdxsrtp_in), w, sizeof(w));
			S.i_head++;
			srtp = true;
		} else {
			dm642_rproc_mem_write(S.rproc, HDXSRTP_CTL_ADDR + HDXSRTP_OFF(oin) +
					      (S.oi_head % HDXSRTP_NOIN) * sizeof(struct hdxsrtp_in), w, sizeof(w));
			S.oi_head++;
			opus = true;
		}
	}
	if (srtp)
		ctl_wr(HDXSRTP_OFF(i_head), S.i_head);
	if (opus)
		ctl_wr(HDXSRTP_OFF(oi_head), S.oi_head);
	q->n = k;
	return 0;
}

static long srtp_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	void __user *u = (void __user *)arg;
	long ret = 0;

	mutex_lock(&S.lock);
	switch (cmd) {
	case HDX_SRTP_IOC_INFO: {
		struct hdx_srtp_info in = {
			.slot_size = HDXSRTP_SLOT, .in_bufs = S.nin, .out_slots = S.nout,
			.in_off = 0, .out_off = S.nin * HDXSRTP_SLOT,
			.stat_off = (S.nch - 1) * CHUNK, .map_size = S.nch * CHUNK,
			.nctx = HDXSRTP_NCTX, .in_ring = HDXSRTP_NIN,
		};
		in.fw_version = ST(version);
		if (copy_to_user(u, &in, sizeof(in)))
			ret = -EFAULT;
		break;
	}
	case HDX_SRTP_IOC_CTX: {
		struct hdx_srtp_ctx c;
		__le32 w[32];
		unsigned int i;

		if (copy_from_user(&c, u, sizeof(c))) {
			ret = -EFAULT;
			break;
		}
		if (c.idx >= HDXSRTP_NCTX) {
			ret = -EINVAL;
			break;
		}
		for (i = 0; i < 32; i++)
			w[i] = cpu_to_le32(c.cparm[i]);
		dm642_rproc_mem_write(S.rproc, HDXSRTP_CTL_ADDR + HDXSRTP_OFF(cparm) +
				      c.idx * sizeof(struct hdxsrtp_cparm), w, sizeof(w));
		ret = command(HDXSRTP_CMD_CTX_LOAD, c.idx, 200);
		break;
	}
	case HDX_SRTP_IOC_QUEUE: {
		struct hdx_srtp_queue q;

		if (copy_from_user(&q, u, sizeof(q))) {
			ret = -EFAULT;
			break;
		}
		ret = do_queue(&q);
		if (!ret && copy_to_user(u, &q, sizeof(q)))
			ret = -EFAULT;
		break;
	}
	case HDX_SRTP_IOC_OPUS_CFG: {
		struct hdx_srtp_opus_cfg c;
		__le32 w[16];
		unsigned int i;

		if (copy_from_user(&c, u, sizeof(c))) {
			ret = -EFAULT;
			break;
		}
		if (c.ch >= HDXSRTP_NOPUS) {
			ret = -EINVAL;
			break;
		}
		for (i = 0; i < 16; i++)
			w[i] = cpu_to_le32(c.ocfg[i]);
		dm642_rproc_mem_write(S.rproc, HDXSRTP_CTL_ADDR + HDXSRTP_OFF(ocfg) +
				      c.ch * sizeof(struct hdxsrtp_ocfg), w, sizeof(w));
		ret = command(HDXSRTP_CMD_OPUS_CFG, c.ch, 200);	/* libopus init: < 1 ms */
		c.result = (s32)st2_rd(1);
		if (!ret && copy_to_user(u, &c, sizeof(c)))
			ret = -EFAULT;
		break;
	}
	case HDX_SRTP_IOC_RETURN: {
		u32 t;

		if (get_user(t, (u32 __user *)u))
			ret = -EFAULT;
		else
			ret = ctl_wr(HDXSRTP_OFF(o_tail), t);
		break;
	}
	case HDX_SRTP_IOC_STATS: {
		struct hdx_srtp_stats s;
		unsigned int i;

		memset(&s, 0, sizeof(s));
		for (i = 0; i < sizeof(struct hdxsrtp_stat) / 4; i++)
			s.w[i] = st_rd(i);		/* the copy the DSP keeps in the host */
		if (copy_to_user(u, &s, sizeof(s)))
			ret = -EFAULT;
		break;
	}
	default:
		ret = -ENOTTY;
	}
	mutex_unlock(&S.lock);
	return ret;
}

static const struct file_operations srtp_fops = {
	.owner = THIS_MODULE,
	.open = srtp_open,
	.release = srtp_release,
	.mmap = srtp_mmap,
	.unlocked_ioctl = srtp_ioctl,
	.llseek = noop_llseek,
};

static struct miscdevice srtp_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "hdx-srtp",
	.fops = &srtp_fops,
	.mode = 0600,
};

static int __init hdx_srtp_init(void)
{
	mutex_init(&S.lock);
	return misc_register(&srtp_misc);
}

static void __exit hdx_srtp_exit(void)
{
	misc_deregister(&srtp_misc);
}

module_init(hdx_srtp_init);
module_exit(hdx_srtp_exit);

MODULE_DESCRIPTION("Polycom HDX: the SRTP engine of a DM642");
MODULE_LICENSE("GPL");
