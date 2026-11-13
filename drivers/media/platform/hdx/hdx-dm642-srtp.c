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

/* v6: the VideoRoom partition (doc 52 §14), all in the host: control chunk + buffers + slots */
#define VR_NRING	128
#define VR_BUF_CH	8			/* 8 x 32 = 256 buffers */
#define VR_SLOT_CH	8			/* 256 output slots */
#define VR_NCH		(1 + VR_BUF_CH + VR_SLOT_CH)
/* the control chunk: the descriptor (for the DSP), the ring, the head word, the o_tail word, the status */
#define VR_DESC_OFF	0x0000
#define VR_RING_OFF	0x1000
#define VR_HEAD_OFF	0x2000
#define VR_OTAIL_OFF	0x2040
#define VR_STAT_OFF	0x2080

enum { OWN_NONE, OWN_MAIN, OWN_VR };

static struct {
	struct mutex lock;
	bool open;			/* /dev/hdx-srtp (the daemon) */
	bool vr_open;			/* /dev/hdx-srtp-vr (Janus) */
	unsigned int users;		/* the engine runs while > 0 */
	u8 owner[HDXSRTP_NCTX];		/* who loaded each output context */
	struct chunk vch[VR_NCH];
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
	memset(S.owner, 0, sizeof(S.owner));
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

/* partition 0 again (the daemon reopened while Janus kept the engine): its rings from zero */
static int p0_restart(void)
{
	ctl_wr(HDXSRTP_OFF(o_tail), 0);
	ctl_wr(HDXSRTP_OFF(i_head), 0);
	S.i_head = 0;
	S.oi_head = 0;
	ctl_wr(HDXSRTP_OFF(oi_head), 0);
	return command(HDXSRTP_CMD_START, 0, 1000);
}

static int engine_get(void)
{
	int ret = S.users ? 0 : engine_start();

	if (!ret)
		S.users++;
	return ret;
}

static void engine_put(void)
{
	if (S.users && !--S.users) {
		engine_stop();
		pr_info(DRV_NAME ": DM642 #%d released\n", dsp);
	}
}

/* an output context: the owner is the device that loaded it (-EBUSY if it is the other's) */
static long ctx_load(int who, const struct hdx_srtp_ctx *c)
{
	__le32 w[32];
	unsigned int i;
	long ret;

	if (c->idx >= HDXSRTP_NCTX)
		return -EINVAL;
	if (S.owner[c->idx] != OWN_NONE && S.owner[c->idx] != who)
		return -EBUSY;
	for (i = 0; i < 32; i++)
		w[i] = cpu_to_le32(c->cparm[i]);
	dm642_rproc_mem_write(S.rproc, HDXSRTP_CTL_ADDR + HDXSRTP_OFF(cparm) +
			      c->idx * sizeof(struct hdxsrtp_cparm), w, sizeof(w));
	ret = command(HDXSRTP_CMD_CTX_LOAD, c->idx, 200);
	S.owner[c->idx] = c->cparm[0] ? who : OWN_NONE;
	return ret;
}

/* the contexts a device left loaded: dropped when it closes */
static void ctx_drop_all(int who)
{
	struct hdx_srtp_ctx c;
	unsigned int i;

	memset(&c, 0, sizeof(c));
	for (i = 0; i < HDXSRTP_NCTX; i++) {
		if (S.owner[i] != who)
			continue;
		c.idx = i;
		ctx_load(who, &c);
	}
}

static int srtp_open(struct inode *ino, struct file *f)
{
	int ret;

	mutex_lock(&S.lock);
	if (S.open) {
		ret = -EBUSY;
	} else {
		bool was = S.users > 0;

		ret = engine_get();
		if (!ret && was) {
			ret = p0_restart();
			if (ret)
				engine_put();
		}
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
		S.open = false;
		if (S.users > 1)
			ctx_drop_all(OWN_MAIN);	/* Janus keeps the engine */
		engine_put();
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

		if (copy_from_user(&c, u, sizeof(c))) {
			ret = -EFAULT;
			break;
		}
		ret = ctx_load(OWN_MAIN, &c);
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


/* ------------------------------------------------------------------ v6: /dev/hdx-srtp-vr */

static void vr_free(void)
{
	unsigned int i;

	for (i = 0; i < VR_NCH; i++)
		if (S.vch[i].cpu) {
			dma_free_coherent(S.dma, CHUNK, S.vch[i].cpu, S.vch[i].bus);
			S.vch[i].cpu = NULL;
		}
}

static int vr_alloc(void)
{
	unsigned int i;

	for (i = 0; i < VR_NCH; i++) {
		S.vch[i].cpu = dma_alloc_coherent(S.dma, CHUNK, &S.vch[i].bus, GFP_KERNEL);
		if (!S.vch[i].cpu) {
			vr_free();
			return -ENOMEM;
		}
		memset(S.vch[i].cpu, 0, CHUNK);
	}
	return 0;
}

/* the input contexts of the partition: all dropped */
static void ictx_drop_all(void)
{
	__le32 w[32];
	unsigned int i;

	memset(w, 0, sizeof(w));
	for (i = 0; i < HDXSRTP_NICTX; i++) {
		dm642_rproc_mem_write(S.rproc, HDXSRTP_CTL_ADDR + HDXSRTP_OFF(icparm) +
				      i * sizeof(struct hdxsrtp_cparm), w, sizeof(w));
		command(HDXSRTP_CMD_ICTX_LOAD, i, 200);
	}
}

static int vr_open(struct inode *ino, struct file *f)
{
	struct hdxsrtp_p1desc *d;
	unsigned int i;
	int ret;

	mutex_lock(&S.lock);
	if (S.vr_open) {
		ret = -EBUSY;
		goto out;
	}
	ret = engine_get();
	if (ret)
		goto out;
	if (!(ST(caps) & HDXSRTP_CAP_DEC)) {
		dev_info(S.dma, DRV_NAME ": DM642 #%d: the firmware has no VideoRoom partition (v6)\n", dsp);
		ret = -EOPNOTSUPP;
		goto err_put;
	}
	ret = vr_alloc();
	if (ret)
		goto err_put;
	/* the descriptor, little-endian words (the DSP reads it with its PCI master) */
	d = S.vch[0].cpu + VR_DESC_OFF;
	d->ring_addr = cpu_to_le32(S.vch[0].bus + VR_RING_OFF);
	d->nring = cpu_to_le32(VR_NRING);
	d->head_addr = cpu_to_le32(S.vch[0].bus + VR_HEAD_OFF);
	d->otail_addr = cpu_to_le32(S.vch[0].bus + VR_OTAIL_OFF);
	d->stat_addr = cpu_to_le32(S.vch[0].bus + VR_STAT_OFF);
	d->nslots = cpu_to_le32(VR_SLOT_CH * SPC);
	d->nchunk = cpu_to_le32(VR_SLOT_CH);
	for (i = 0; i < VR_SLOT_CH; i++)
		d->chunk[i] = cpu_to_le32(S.vch[1 + VR_BUF_CH + i].bus);
	wmb();
	ret = command(HDXSRTP_CMD_P1_START, S.vch[0].bus + VR_DESC_OFF, 500);
	if (ret) {
		vr_free();
		goto err_put;
	}
	S.vr_open = true;
	dev_info(S.dma, DRV_NAME ": DM642 #%d: VideoRoom partition open\n", dsp);
	goto out;
err_put:
	engine_put();
out:
	mutex_unlock(&S.lock);
	return ret;
}

static int vr_release(struct inode *ino, struct file *f)
{
	mutex_lock(&S.lock);
	if (S.vr_open) {
		command(HDXSRTP_CMD_P1_STOP, 0, 500);
		if (S.users > 1) {
			ctx_drop_all(OWN_VR);
			ictx_drop_all();
		}
		S.vr_open = false;
		/* the DSP may still be reading the ring: STOP is acked between entries */
		vr_free();
		engine_put();
	}
	mutex_unlock(&S.lock);
	return 0;
}

static int vr_mmap(struct file *f, struct vm_area_struct *vma)
{
	unsigned long a = vma->vm_start;
	unsigned int i;
	int ret = 0;

	if (vma->vm_pgoff || vma->vm_end - vma->vm_start > (unsigned long)VR_NCH * CHUNK)
		return -EINVAL;
	mutex_lock(&S.lock);
	for (i = 0; i < VR_NCH && a < vma->vm_end && S.vr_open; i++, a += CHUNK) {
		unsigned long n = min_t(unsigned long, CHUNK, vma->vm_end - a);

		ret = remap_pfn_range(vma, a, page_to_pfn(virt_to_page(S.vch[i].cpu)), n,
				      vma->vm_page_prot);
		if (ret)
			break;
	}
	mutex_unlock(&S.lock);
	return S.vr_open ? ret : -ENODEV;
}

static long vr_ioctl(struct file *f, unsigned int cmd, unsigned long arg)
{
	void __user *u = (void __user *)arg;
	long ret = 0;

	mutex_lock(&S.lock);
	if (!S.vr_open) {
		ret = -ENODEV;
		goto out;
	}
	switch (cmd) {
	case HDX_SRTP_IOC_VR_INFO: {
		struct hdx_srtp_vr_info in;
		unsigned int i;

		memset(&in, 0, sizeof(in));
		in.map_size = VR_NCH * CHUNK;
		in.ctl_off = 0;
		in.nring = VR_NRING;
		in.head_off = VR_HEAD_OFF;
		in.otail_off = VR_OTAIL_OFF;
		in.stat_off = VR_STAT_OFF;
		in.buf_off = CHUNK;
		in.nbufs = VR_BUF_CH * SPC;
		in.slot_size = HDXSRTP_SLOT;
		in.bufs_per_chunk = SPC;
		in.slot_off = (1 + VR_BUF_CH) * CHUNK;
		in.nslots = VR_SLOT_CH * SPC;
		in.nctx = HDXSRTP_NCTX;
		in.nictx = HDXSRTP_NICTX;
		in.fw_version = ST(version);
		in.caps = ST(caps);
		for (i = 0; i < VR_BUF_CH; i++)
			in.buf_bus[i] = S.vch[1 + i].bus;
		/* the ring is at ctl_off + 0x1000 (VR_RING_OFF) */
		in.rsvd[0] = VR_RING_OFF;
		if (copy_to_user(u, &in, sizeof(in)))
			ret = -EFAULT;
		break;
	}
	case HDX_SRTP_IOC_CTX: {
		struct hdx_srtp_ctx c;

		if (copy_from_user(&c, u, sizeof(c)))
			ret = -EFAULT;
		else
			ret = ctx_load(OWN_VR, &c);
		break;
	}
	case HDX_SRTP_IOC_ICTX: {
		struct hdx_srtp_ctx c;
		__le32 w[32];
		unsigned int i;

		if (copy_from_user(&c, u, sizeof(c))) {
			ret = -EFAULT;
			break;
		}
		if (c.idx >= HDXSRTP_NICTX) {
			ret = -EINVAL;
			break;
		}
		for (i = 0; i < 32; i++)
			w[i] = cpu_to_le32(c.cparm[i]);
		dm642_rproc_mem_write(S.rproc, HDXSRTP_CTL_ADDR + HDXSRTP_OFF(icparm) +
				      c.idx * sizeof(struct hdxsrtp_cparm), w, sizeof(w));
		ret = command(HDXSRTP_CMD_ICTX_LOAD, c.idx, 200);
		break;
	}
	default:
		ret = -ENOTTY;
	}
out:
	mutex_unlock(&S.lock);
	return ret;
}

static const struct file_operations vr_fops = {
	.owner = THIS_MODULE,
	.open = vr_open,
	.release = vr_release,
	.mmap = vr_mmap,
	.unlocked_ioctl = vr_ioctl,
	.llseek = noop_llseek,
};

static struct miscdevice vr_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "hdx-srtp-vr",
	.fops = &vr_fops,
	.mode = 0600,
};

static int __init hdx_srtp_init(void)
{
	int ret;

	mutex_init(&S.lock);
	ret = misc_register(&srtp_misc);
	if (ret)
		return ret;
	ret = misc_register(&vr_misc);
	if (ret)
		misc_deregister(&srtp_misc);
	return ret;
}

static void __exit hdx_srtp_exit(void)
{
	misc_deregister(&vr_misc);
	misc_deregister(&srtp_misc);
}

module_init(hdx_srtp_init);
module_exit(hdx_srtp_exit);

MODULE_DESCRIPTION("Polycom HDX: the SRTP engine of a DM642");
MODULE_LICENSE("GPL");
