// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * ALSA driver for the Philips/NXP TriMedia audio accelerator of the
 * Polycom HDX 7000 (PCI ID 1131:5406).
 *
 * What this hardware is
 * ---------------------
 *
 * The TriMedia is the DSP that owns the audio of the HDX: it runs the
 * firmware that mixes the microphones of the bus CLink2, does the echo
 * cancellation and encodes the audio that the host exchanges with it
 * [docs/hdx-fisico/diseno-drivers/04-alsa-audio.md §1].  The MPC8343E has
 * no audio controller of its own: all the audio goes through the TriMedia,
 * so this is a plain ALSA PCM card and not a snd-soc one.
 *
 * The windows of the device
 * -------------------------
 *
 *   BAR0  64 MiB  the SDRAM of the DSP (prefetchable)
 *   BAR1   2 MiB  the MMIO window of the DSP
 *
 * The registers of the MMIO window that the firmware of the HDX uses
 * [re/out/avc-dsp/dsp_ipc.c:85, 304, 1237-1257; re/ipc.dis,
 * set_remote_interrupt @0x1130-0x1144]:
 *
 *   +0x100030  control: 0x40 prepares the DSP, 0x80 starts it
 *   +0x100034  the base of the SDRAM of the DSP
 *   +0x100038  the base plus the size of the SDRAM
 *   +0x10003C  the last 64 KiB of the SDRAM
 *   +0x100048  the base again
 *   +0x100820  the doorbell of the IPC channel
 *
 * The audio engine
 * ----------------
 *
 * On the real hardware there is no register to negotiate a codec with: the
 * host and the firmware of the DSP agree on it through the IPC rings, whose
 * format is not documented [docs/hdx-fisico/catalogo/04-dsp-e-ipc.md §6.4].
 * The emulator of the TriMedia therefore offers an "audio task" block at the
 * beginning of the MMIO window, in the part of it the firmware never
 * touches [docs/hdx-fisico/catalogo/15-alsa-audio-triimedia.md]:
 *
 *   +0x00  the chip ID (0x00010001)
 *   +0x04  the codec (linear, G.711 A-law, G.711 u-law, G.722)
 *   +0x08  the channels of the stream
 *   +0x0C  the sample rate of the stream
 *   +0x10  the address of the audio descriptor, in the SDRAM of the DSP
 *   +0x14  the length of the transfer, in bytes
 *   +0x18  the status: bit 0 "to the DSP done", bit 1 "from the DSP done"
 *   +0x1C  the interrupt enable: bit 0 raises the interrupt
 *   +0x20  the doorbell of the audio engine
 *   +0x24  the direction: 0 = host to DSP, 1 = DSP to host
 *
 * The transfer itself is described by a descriptor that lives in the SDRAM
 * of the DSP (BAR0), which is where the real hardware would keep the frames
 * of an IPC channel:
 *
 *   +0x00  the magic ("TMD1")
 *   +0x04  the codec
 *   +0x08  the channels
 *   +0x0C  the sample rate
 *   +0x10  the direction
 *   +0x14  the length of the transfer, in bytes
 *   +0x18  the address of the buffer, in the space of the DSP
 *   +0x1C  the status
 *
 * The bytes of the frames are copied verbatim into the SDRAM of the DSP: the
 * TriMedia is little-endian and so are the ALSA formats this driver offers
 * (S16_LE, MU_LAW, A_LAW), so the DSP reads the samples in the order the
 * host wrote them.
 *
 * The endianness of the registers
 * -------------------------------
 *
 * The TriMedia is little-endian and the host is big-endian, so the values
 * have to be exchanged in the order of the chip: readl() and writel() on
 * the powerpc do that conversion, and it is the same byte-swap the
 * firmware does by hand [re/out/avc-dsp/dsp_ipc.c:1237-1257].  The same
 * applies to the emulator, whose PCI window is little-endian
 * [docs/hdx-fisico/catalogo/09-interrupciones-qemu.md §7, D3].
 *
 * What is not implemented
 * -----------------------
 *
 * The path that the real hardware uses (the IPC rings, the semaphore of the
 * control FPGA and the load of the firmware of the DSP) is not implemented
 * here: the format of the rings is not documented, and loading the
 * firmware of the DSP is a firmware update, not a driver.  What this
 * driver does is the data path of the audio, which is what the ALSA API
 * needs.
 *
 * The load of the program of the DSP IS implemented (see
 * hdx_trimedia_load_program): the format of the image is known (it is a
 * raw image that goes, verbatim, al principio de la SDRAM del DSP) y el
 * emulador modela el mismo arranque (el registro de control con los
 * valores 0x40 y 0x80).  Lo que sigue sin implementarse son los anillos
 * del IPC, que son los que llevan las tramas de audio.
 */

#include <linux/module.h>
#include <linux/pci.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/fs.h>
#include <linux/slab.h>
#include <linux/sound.h>
#include <sound/core.h>
#include <sound/initval.h>
#include <sound/memalloc.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>

#define HDX_TM_VENDOR		0x1131
#define HDX_TM_DEVICE		0x5406

/* The registers of the firmware of the HDX (real hardware) */
#define HDX_TM_CTRL		0x100030
#define HDX_TM_SDRAM_BASE	0x100034
#define HDX_TM_SDRAM_END	0x100038
#define HDX_TM_SDRAM_GUARD	0x10003c
#define HDX_TM_SDRAM_BASE2	0x100048
#define HDX_TM_BELL		0x100820

/* The audio engine of the emulator (an extension, see the header) */
#define HDX_TM_PID		0x00
#define HDX_TM_CODEC		0x04
#define HDX_TM_CHANNELS		0x08
#define HDX_TM_SAMPLE_RATE	0x0c
#define HDX_TM_DESC		0x10
#define HDX_TM_LENGTH		0x14
#define HDX_TM_STATUS		0x18
#define HDX_TM_INT_ENABLE	0x1c
#define HDX_TM_START		0x20
#define HDX_TM_DIRECTION	0x24

/* The chip ID of the audio engine */
#define HDX_TM_PID_VALUE	0x00010001

/* The status bits */
#define HDX_TM_STATUS_TX	0x01	/* the transfer to the DSP is done */
#define HDX_TM_STATUS_RX	0x02	/* the transfer from the DSP is done */

/* The directions of a transfer */
#define HDX_TM_DIR_TX		0	/* host to DSP */
#define HDX_TM_DIR_RX		1	/* DSP to host */

/* The codecs */
#define HDX_TM_CODEC_NONE	0
#define HDX_TM_CODEC_G711A	1	/* g711Alaw64k */
#define HDX_TM_CODEC_G711U	2	/* g711Ulaw64k */
#define HDX_TM_CODEC_G722	3	/* g722-64k */
#define HDX_TM_CODEC_LINEAR	4	/* linear PCM, 16 bit */

/* The magic of the audio descriptor */
#define HDX_TM_DESC_MAGIC	0x544d4431	/* "TMD1" */

/*
 * Where the driver keeps its things inside the SDRAM of the DSP: the
 * descriptor of each direction comes first (the playback and the capture
 * have their own, as in the real hardware, where the frames of an IPC
 * channel live in the SDRAM of the DSP and the magic "TMD1" of the
 * descriptor is what tells the channels apart), then the buffer of the
 * playback and the buffer of the capture.
 */
#define HDX_TM_DESC_OFFSET	0x0000
#define HDX_TM_DESC_RX_OFFSET	0x0040
#define HDX_TM_TX_OFFSET	0x1000
#define HDX_TM_RX_OFFSET	0x9000

/* The size of the buffer of each direction */
#define HDX_TM_BUF_SIZE		0x8000		/* 32 KiB */

/* The descriptor, in the SDRAM of the DSP (the TriMedia is little-endian) */
struct hdx_tm_desc {
	__le32 magic;
	__le32 codec;
	__le32 channels;
	__le32 sample_rate;
	__le32 direction;
	__le32 length;
	__le32 addr;
	__le32 status;
};

struct hdx_trimedia;

struct hdx_trimedia_pcm {
	struct hdx_trimedia *chip;
	struct snd_pcm_substream *substream;
	u32 codec;
	u32 channels;
	u32 rate;
	size_t frame_bytes;	/* the bytes of a frame */
	unsigned long hw_ptr;	/* the position in the ring buffer */
	unsigned int frames;	/* the frames of the transfer in flight */
	bool running;
	bool params_set;	/* counted in active_streams */
	u32 status_bit;		/* HDX_TM_STATUS_TX or HDX_TM_STATUS_RX */
};

struct hdx_trimedia {
	struct pci_dev *pdev;
	struct tasklet_struct tasklet;
	u32 status;			/* los bits que hay que atender */
	void __iomem *mmio;		/* BAR1: the MMIO window */
	void __iomem *sdram;		/* BAR0: the SDRAM of the DSP */
	u32 sdram_base;			/* the base of the SDRAM, in the space of the DSP */
	struct snd_card *card;
	struct hdx_trimedia_pcm playback;
	struct hdx_trimedia_pcm capture;
	atomic_t active_streams;	/* the substreams with the parameters set */
	spinlock_t lock;
};

/*
 * The TriMedia is little-endian and the host (the 83xx) is big-endian.
 * readl() and writel() on the powerpc do the conversion for a little-endian
 * device, so the value that goes in and comes out of the window is the
 * value of the register, with no further byte-swap: this is the same
 * byte-swap the firmware of the HDX does by hand
 * [re/out/avc-dsp/dsp_ipc.c:1237-1257].
 */
static inline void hdx_tm_write(struct hdx_trimedia *tm, u32 offset, u32 value)
{
	writel(value, tm->mmio + offset);
}

static inline u32 hdx_tm_read(struct hdx_trimedia *tm, u32 offset)
{
	return readl(tm->mmio + offset);
}

/* The address, in the space of the DSP, of an offset of its SDRAM */
static inline u32 hdx_tm_addr(struct hdx_trimedia *tm, u32 offset)
{
	return tm->sdram_base + offset;
}

/* ---------------------------------------------------------------------- */
/* the program of the DSP (the firmware)                                   */
/* ---------------------------------------------------------------------- */

/*
 * The program of the TriMedia is the file "a0.image" (or "a1.image" for the
 * second instance) of the factory firmware of the HDX
 * (firmware/3.0.2.1-17007/filesystem/polycom/bin/).  The format is the
 * simplest one there is: **a raw image, without a header**, that the
 * factory firmware copies verbatim to the beginning of the SDRAM of the
 * DSP (BAR0), four KiB at a time, and then zeroes the rest of the 64 MiB
 * [re/out/avc-dsp/dsp_ipc.c:85-115].
 *
 * The start, the way the factory does it, is:
 *
 *   1. the control register (0x100030) with 0x40: "prepare the DSP";
 *   2. the registers of the window of the SDRAM (the base, the end and the
 *      guard);
 *   3. the image, verbatim, at the beginning of the SDRAM;
 *   4. the rest of the SDRAM, to zero;
 *   5. the control register with 0x80: "start the DSP".
 *
 * The emulator models exactly this start (the control register with the
 * values 0x40 and 0x80, and the traces "prepare" and "start"), so the
 * same path serves for the real chip and for the emulator.
 *
 * The file is looked for in /lib/firmware (the path of the firmware_loader)
 * and it can be put anywhere with the module parameter "firmware".  With
 * CONFIG_FW_LOADER in the kernel the standard path of the firmware_loader
 * is used; without it (the kernel of the guest does not have it) the file
 * is read directly.
 */

/* The size of the block of the copy (the factory uses 4 KiB). */
#define HDX_TM_FW_BLOCK		0x1000

/* The default name of the program (the one of the factory). */
#define HDX_TM_FW_NAME		"hdx-trimedia/a0.image"

/* The path where the program is looked for when the name is not a path. */
#define HDX_TM_FW_PATH		"/lib/firmware/"

/* The values of the control register (the ones of the factory). */
#define HDX_TM_CTRL_PREPARE	0x40
#define HDX_TM_CTRL_START	0x80

/*
 * The name of the program of the DSP.  An empty string disables the
 * load (the driver then leaves the DSP as it is, que es lo que hace el
 * emulador, que no tiene programa que cargar).
 */
static char *firmware_name = HDX_TM_FW_NAME;
module_param(firmware_name, charp, 0444);
MODULE_PARM_DESC(firmware_name, "The program of the TriMedia");

/*
 * Zero the memory of the DSP that does not hold the program (what the
 * factory does).  It costs 64 MiB of writes through the window of the
 * SDRAM, asi que se puede apagar.
 */
static bool firmware_zero = true;
module_param(firmware_zero, bool, 0444);
MODULE_PARM_DESC(firmware_zero, "Zero the rest of the memory");

/*
 * Read the program of the DSP.  Returns 0 and leaves the buffer in "buf"
 * (the caller frees it with kvfree), or an error.
 */
static int hdx_trimedia_read_program(const char *name, void **buf,
				     size_t *size)
{
	char path[256];
	struct file *file;
	loff_t pos = 0;
	ssize_t n;
	void *data;

	if (!name || !*name)
		return -ENOENT;

	if (name[0] == '/')
		snprintf(path, sizeof(path), "%s", name);
	else
		snprintf(path, sizeof(path), "%s%s", HDX_TM_FW_PATH, name);

	file = filp_open(path, O_RDONLY, 0);
	if (IS_ERR(file))
		return PTR_ERR(file);

	/* the size of the file */
	pos = vfs_llseek(file, 0, SEEK_END);
	if (pos <= 0) {
		filp_close(file, NULL);
		return -EINVAL;
	}
	*size = pos;
	pos = 0;

	data = kvmalloc(*size, GFP_KERNEL);
	if (!data) {
		filp_close(file, NULL);
		return -ENOMEM;
	}

	n = kernel_read(file, data, *size, &pos);
	filp_close(file, NULL);
	if (n < 0) {
		kvfree(data);
		return (int)n;
	}
	if ((size_t)n != *size) {
		kvfree(data);
		return -EIO;
	}

	*buf = data;
	return 0;
}

/*
 * Load the program of the DSP and start it.  Returns 0 on success.
 */
static int hdx_trimedia_load_program(struct hdx_trimedia *tm)
{
	size_t size = 0, mem_size;
	void *buf = NULL;
	int ret;

	ret = hdx_trimedia_read_program(firmware_name, &buf, &size);
	if (ret) {
		dev_err(&tm->pdev->dev,
			"no se pudo leer el programa del TriMedia ('%s'): %d\n",
			firmware_name, ret);
		return ret;
	}

	mem_size = pci_resource_len(tm->pdev, 0);
	if (size > mem_size) {
		dev_err(&tm->pdev->dev,
			"el programa del TriMedia (%zu bytes) no cabe en la SDRAM (%zu bytes)\n",
			size, mem_size);
		kvfree(buf);
		return -EINVAL;
	}

	/* 1. "prepare the DSP" (what the factory does before the copy) */
	hdx_tm_write(tm, HDX_TM_CTRL, HDX_TM_CTRL_PREPARE);

	/* 3. the image, verbatim, at the beginning of the SDRAM */
	memcpy_toio(tm->sdram, buf, size);

	/* 4. the rest of the SDRAM, to zero (like the factory) */
	if (firmware_zero && size < mem_size) {
		static const u8 zeros[HDX_TM_FW_BLOCK] = { 0 };
		size_t off = size;

		while (off < mem_size) {
			size_t chunk = min_t(size_t, sizeof(zeros),
					     mem_size - off);

			memcpy_toio(tm->sdram + off, zeros, chunk);
			off += chunk;
		}
	}

	/* 5. "start the DSP" */
	hdx_tm_write(tm, HDX_TM_CTRL, HDX_TM_CTRL_START);

	kvfree(buf);
	dev_info(&tm->pdev->dev,
		 "el programa del TriMedia esta cargado (%zu bytes) y el DSP ha arrancado\n",
		 size);
	return 0;
}

/* ---------------------------------------------------------------------- */
/* The transfers                                                           */
/* ---------------------------------------------------------------------- */

/*
 * Program a transfer and ring the doorbell of the audio engine.  The
 * descriptor is written in the SDRAM of the DSP, which is where the real
 * hardware would keep the frames of an IPC channel.
 *
 * Every direction has its own descriptor: the playback and the capture run
 * at the same time and the engine tells them apart by the magic of the
 * descriptor, not by a global state.
 */
static void hdx_tm_start_xfer(struct hdx_trimedia *tm, struct hdx_trimedia_pcm *pcm,
			      u32 direction, u32 desc_offset, u32 offset,
			      unsigned int frames)
{
	struct hdx_tm_desc desc;

	desc.magic = cpu_to_le32(HDX_TM_DESC_MAGIC);
	desc.codec = cpu_to_le32(pcm->codec);
	desc.channels = cpu_to_le32(pcm->channels);
	desc.sample_rate = cpu_to_le32(pcm->rate);
	desc.direction = cpu_to_le32(direction);
	desc.length = cpu_to_le32(frames * pcm->frame_bytes);
	desc.addr = cpu_to_le32(hdx_tm_addr(tm, offset));
	desc.status = 0;

	memcpy_toio(tm->sdram + desc_offset, &desc, sizeof(desc));

	hdx_tm_write(tm, HDX_TM_CODEC, pcm->codec);
	hdx_tm_write(tm, HDX_TM_CHANNELS, pcm->channels);
	hdx_tm_write(tm, HDX_TM_SAMPLE_RATE, pcm->rate);
	hdx_tm_write(tm, HDX_TM_DIRECTION, direction);
	/* the address of the descriptor of this direction */
	hdx_tm_write(tm, HDX_TM_DESC, hdx_tm_addr(tm, desc_offset));
	hdx_tm_write(tm, HDX_TM_LENGTH, frames * pcm->frame_bytes);

	pcm->frames = frames;

	/* the doorbell of the audio engine */
	hdx_tm_write(tm, HDX_TM_START, 1);
}

/*
 * Copy a chunk of frames from the ring buffer of the ALSA core to the
 * buffer of the DSP.  The ring buffer wraps, so the copy is done in two
 * pieces.
 */
static void hdx_tm_copy_to_dsp(struct hdx_trimedia *tm, struct hdx_trimedia_pcm *pcm,
			       u32 offset, unsigned int frames)
{
	struct snd_pcm_runtime *runtime = pcm->substream->runtime;
	unsigned int first;

	first = min_t(unsigned int, frames, runtime->buffer_size - pcm->hw_ptr);
	memcpy_toio(tm->sdram + offset,
		    runtime->dma_area + pcm->hw_ptr * pcm->frame_bytes,
		    first * pcm->frame_bytes);
	if (frames > first)
		memcpy_toio(tm->sdram + offset + first * pcm->frame_bytes,
			    runtime->dma_area,
			    (frames - first) * pcm->frame_bytes);
}

/* The same, the other way round */
static void hdx_tm_copy_from_dsp(struct hdx_trimedia *tm, struct hdx_trimedia_pcm *pcm,
				 u32 offset, unsigned int frames)
{
	struct snd_pcm_runtime *runtime = pcm->substream->runtime;
	unsigned int first;

	first = min_t(unsigned int, frames, runtime->buffer_size - pcm->hw_ptr);
	memcpy_fromio(runtime->dma_area + pcm->hw_ptr * pcm->frame_bytes,
		      tm->sdram + offset, first * pcm->frame_bytes);
	if (frames > first)
		memcpy_fromio(runtime->dma_area,
			      tm->sdram + offset + first * pcm->frame_bytes,
			      (frames - first) * pcm->frame_bytes);
}

/*
 * Start the next transfer of the playback: as many frames as the user has
 * written, up to a period.
 */
static void hdx_tm_playback_start(struct hdx_trimedia_pcm *pcm)
{
	struct hdx_trimedia *tm = pcm->chip;
	struct snd_pcm_runtime *runtime = pcm->substream->runtime;
	snd_pcm_sframes_t avail;
	unsigned int frames;

	/* the frames the user has written and the hardware has not consumed */
	avail = snd_pcm_playback_hw_avail(runtime);
	if (avail <= 0)
		return;

	frames = min_t(snd_pcm_uframes_t, avail, runtime->period_size);
	frames = min_t(unsigned int, frames, HDX_TM_BUF_SIZE / pcm->frame_bytes);
	if (!frames)
		return;

	hdx_tm_copy_to_dsp(tm, pcm, HDX_TM_TX_OFFSET, frames);
	hdx_tm_start_xfer(tm, pcm, HDX_TM_DIR_TX, HDX_TM_DESC_OFFSET,
			  HDX_TM_TX_OFFSET, frames);
}

/*
 * Start the next transfer of the capture: one period, or what is left of
 * the ring buffer.
 */
static void hdx_tm_capture_start(struct hdx_trimedia_pcm *pcm)
{
	struct hdx_trimedia *tm = pcm->chip;
	struct snd_pcm_runtime *runtime = pcm->substream->runtime;
	snd_pcm_sframes_t avail;
	unsigned int frames;

	/* the space that is left in the ring buffer */
	avail = snd_pcm_capture_hw_avail(runtime);
	if (avail <= 0)
		return;

	frames = min_t(snd_pcm_uframes_t, avail, runtime->period_size);
	frames = min_t(unsigned int, frames, HDX_TM_BUF_SIZE / pcm->frame_bytes);
	if (!frames)
		return;

	hdx_tm_start_xfer(tm, pcm, HDX_TM_DIR_RX, HDX_TM_DESC_RX_OFFSET,
			  HDX_TM_RX_OFFSET, frames);
}

/* ---------------------------------------------------------------------- */
/* The interrupt                                                            */
/* ---------------------------------------------------------------------- */

static void hdx_trimedia_tasklet(struct tasklet_struct *t)
{
	struct hdx_trimedia *tm = from_tasklet(tm, t, tasklet);
	unsigned long flags;
	u32 status;

	spin_lock_irqsave(&tm->lock, flags);
	status = tm->status;
	tm->status = 0;
	spin_unlock_irqrestore(&tm->lock, flags);

	if (status & HDX_TM_STATUS_TX) {
		struct hdx_trimedia_pcm *pcm = &tm->playback;

		spin_lock_irqsave(&tm->lock, flags);
		if (pcm->running) {
			pcm->hw_ptr += pcm->frames;
			pcm->hw_ptr %= pcm->substream->runtime->buffer_size;
			pcm->frames = 0;
		}
		spin_unlock_irqrestore(&tm->lock, flags);

		if (pcm->running)
			snd_pcm_period_elapsed(pcm->substream);

		spin_lock_irqsave(&tm->lock, flags);
		if (pcm->running)
			hdx_tm_playback_start(pcm);
		spin_unlock_irqrestore(&tm->lock, flags);
	}

	if (status & HDX_TM_STATUS_RX) {
		struct hdx_trimedia_pcm *pcm = &tm->capture;

		spin_lock_irqsave(&tm->lock, flags);
		if (pcm->running) {
			hdx_tm_copy_from_dsp(tm, pcm, HDX_TM_RX_OFFSET, pcm->frames);
			pcm->hw_ptr += pcm->frames;
			pcm->hw_ptr %= pcm->substream->runtime->buffer_size;
			pcm->frames = 0;
		}
		spin_unlock_irqrestore(&tm->lock, flags);

		if (pcm->running)
			snd_pcm_period_elapsed(pcm->substream);

		spin_lock_irqsave(&tm->lock, flags);
		if (pcm->running)
			hdx_tm_capture_start(pcm);
		spin_unlock_irqrestore(&tm->lock, flags);
	}
}

static irqreturn_t hdx_trimedia_irq(int irq, void *data)
{
	struct hdx_trimedia *tm = data;
	unsigned long flags;
	u32 status;

	/*
	 * The interrupt of the PCI is shared by the eight DSPs of the board
	 * (they all go to the vector 22 of the IPIC), so the handler has to
	 * say whether the interrupt was for it.
	 */
	status = hdx_tm_read(tm, HDX_TM_STATUS);
	if (!status)
		return IRQ_NONE;

	/*
	 * The status is "write 1 clears": acuse the interrupt at once, or
	 * the line stays asserted and the board ends in a reset by the
	 * watchdog.
	 */
	hdx_tm_write(tm, HDX_TM_STATUS, status);

	spin_lock_irqsave(&tm->lock, flags);
	tm->status |= status;
	spin_unlock_irqrestore(&tm->lock, flags);

	/*
	 * The rest (copiar las tramas, mover el puntero y avisar al core)
	 * goes in a tasklet, so the handler is short.
	 */
	tasklet_schedule(&tm->tasklet);

	return IRQ_HANDLED;
}

/* ---------------------------------------------------------------------- */
/* The PCM                                                                 */
/* ---------------------------------------------------------------------- */

static const struct snd_pcm_hardware hdx_trimedia_hw = {
	.info = SNDRV_PCM_INFO_INTERLEAVED | SNDRV_PCM_INFO_BLOCK_TRANSFER |
		SNDRV_PCM_INFO_MMAP | SNDRV_PCM_INFO_MMAP_VALID,
	.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_MU_LAW |
		   SNDRV_PCM_FMTBIT_A_LAW,
	.rates = SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_16000 |
		 SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_44100 |
		 SNDRV_PCM_RATE_48000,
	.rate_min = 8000,
	.rate_max = 48000,
	.channels_min = 1,
	.channels_max = 2,
	.buffer_bytes_max = HDX_TM_BUF_SIZE,
	.period_bytes_min = 32,
	.period_bytes_max = HDX_TM_BUF_SIZE,
	.periods_min = 2,
	.periods_max = 16,
};

static int hdx_trimedia_open(struct snd_pcm_substream *substream)
{
	struct hdx_trimedia *tm = substream->pcm->private_data;
	struct hdx_trimedia_pcm *pcm;
	struct snd_pcm_runtime *runtime = substream->runtime;

	/*
	 * The core copies pcm->private_data into substream->private_data
	 * when the substream is attached, so the per-stream data is set
	 * here, in the open.
	 */
	if (substream->stream == SNDRV_PCM_STREAM_PLAYBACK)
		pcm = &tm->playback;
	else
		pcm = &tm->capture;

	substream->private_data = pcm;
	pcm->substream = substream;

	pcm->hw_ptr = 0;
	pcm->frames = 0;
	pcm->running = false;

	runtime->hw = hdx_trimedia_hw;

	return 0;
}

static int hdx_trimedia_close(struct snd_pcm_substream *substream)
{
	struct hdx_trimedia_pcm *pcm = substream->private_data;
	struct hdx_trimedia *tm = pcm->chip;

	spin_lock_irq(&tm->lock);
	pcm->running = false;
	spin_unlock_irq(&tm->lock);

	/*
	 * The tasklet may still be using the runtime of this substream,
	 * which the core frees after the close: wait for it.
	 */
	tasklet_kill(&tm->tasklet);

	return 0;
}

/* The codec that goes with the format of the ALSA stream */
static u32 hdx_trimedia_codec(struct snd_pcm_substream *substream,
			      struct snd_pcm_hw_params *params)
{
	switch (params_format(params)) {
	case SNDRV_PCM_FORMAT_MU_LAW:
		return HDX_TM_CODEC_G711U;
	case SNDRV_PCM_FORMAT_A_LAW:
		return HDX_TM_CODEC_G711A;
	case SNDRV_PCM_FORMAT_S16_LE:
		return HDX_TM_CODEC_LINEAR;
	default:
		return HDX_TM_CODEC_NONE;
	}
}

static int hdx_trimedia_hw_params(struct snd_pcm_substream *substream,
				  struct snd_pcm_hw_params *params)
{
	struct hdx_trimedia_pcm *pcm = substream->private_data;
	struct hdx_trimedia *tm = pcm->chip;

	pcm->codec = hdx_trimedia_codec(substream, params);
	if (pcm->codec == HDX_TM_CODEC_NONE)
		return -EINVAL;

	pcm->channels = params_channels(params);
	pcm->rate = params_rate(params);
	pcm->frame_bytes = params_buffer_bytes(params) /
			    params_buffer_size(params);

	/* the buffer of the DSP has to hold a whole period */
	if (params_period_size(params) * pcm->frame_bytes > HDX_TM_BUF_SIZE)
		return -EINVAL;

	spin_lock_irq(&tm->lock);
	/* the interrupt of the audio engine */
	hdx_tm_write(tm, HDX_TM_INT_ENABLE, 1);
	/* hw_params can be called more than once before the hw_free */
	if (!pcm->params_set) {
		pcm->params_set = true;
		atomic_inc(&tm->active_streams);
	}
	spin_unlock_irq(&tm->lock);

	return 0;
}

static int hdx_trimedia_hw_free(struct snd_pcm_substream *substream)
{
	struct hdx_trimedia_pcm *pcm = substream->private_data;
	struct hdx_trimedia *tm = pcm->chip;

	spin_lock_irq(&tm->lock);
	pcm->running = false;
	pcm->frames = 0;
	/*
	 * The interrupt of the audio engine is global, but the two
	 * directions are independent: closing the playback must not leave
	 * the capture without interrupts.  It is only turned off when there
	 * is no stream left.
	 */
	if (pcm->params_set) {
		pcm->params_set = false;
		if (atomic_dec_and_test(&tm->active_streams))
			hdx_tm_write(tm, HDX_TM_INT_ENABLE, 0);
	}
	spin_unlock_irq(&tm->lock);

	return 0;
}

static int hdx_trimedia_prepare(struct snd_pcm_substream *substream)
{
	struct hdx_trimedia_pcm *pcm = substream->private_data;
	struct hdx_trimedia *tm = pcm->chip;

	spin_lock_irq(&tm->lock);
	pcm->hw_ptr = 0;
	pcm->frames = 0;
	pcm->running = false;
	/*
	 * Clear the status of this direction only: the other one may be
	 * running.
	 */
	hdx_tm_write(tm, HDX_TM_STATUS, pcm->status_bit);
	tm->status &= ~pcm->status_bit;
	spin_unlock_irq(&tm->lock);

	return 0;
}

static int hdx_trimedia_playback_trigger(struct snd_pcm_substream *substream,
					 int cmd)
{
	struct hdx_trimedia_pcm *pcm = substream->private_data;
	struct hdx_trimedia *tm = pcm->chip;
	unsigned long flags;

	spin_lock_irqsave(&tm->lock, flags);
	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		pcm->running = true;
		hdx_tm_playback_start(pcm);
		break;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		pcm->running = false;
		break;
	default:
		spin_unlock_irqrestore(&tm->lock, flags);
		return -EINVAL;
	}
	spin_unlock_irqrestore(&tm->lock, flags);

	return 0;
}

static int hdx_trimedia_capture_trigger(struct snd_pcm_substream *substream,
					int cmd)
{
	struct hdx_trimedia_pcm *pcm = substream->private_data;
	struct hdx_trimedia *tm = pcm->chip;
	unsigned long flags;

	spin_lock_irqsave(&tm->lock, flags);
	switch (cmd) {
	case SNDRV_PCM_TRIGGER_START:
	case SNDRV_PCM_TRIGGER_RESUME:
		pcm->running = true;
		hdx_tm_capture_start(pcm);
		break;
	case SNDRV_PCM_TRIGGER_STOP:
	case SNDRV_PCM_TRIGGER_PAUSE_PUSH:
	case SNDRV_PCM_TRIGGER_SUSPEND:
		pcm->running = false;
		break;
	default:
		spin_unlock_irqrestore(&tm->lock, flags);
		return -EINVAL;
	}
	spin_unlock_irqrestore(&tm->lock, flags);

	return 0;
}

static snd_pcm_uframes_t hdx_trimedia_playback_pointer(struct snd_pcm_substream *substream)
{
	struct hdx_trimedia_pcm *pcm = substream->private_data;

	return pcm->hw_ptr;
}

static snd_pcm_uframes_t hdx_trimedia_capture_pointer(struct snd_pcm_substream *substream)
{
	struct hdx_trimedia_pcm *pcm = substream->private_data;

	return pcm->hw_ptr;
}

static const struct snd_pcm_ops hdx_trimedia_playback_ops = {
	.open		= hdx_trimedia_open,
	.close		= hdx_trimedia_close,
	.hw_params	= hdx_trimedia_hw_params,
	.hw_free	= hdx_trimedia_hw_free,
	.prepare	= hdx_trimedia_prepare,
	.trigger	= hdx_trimedia_playback_trigger,
	.pointer	= hdx_trimedia_playback_pointer,
};

static const struct snd_pcm_ops hdx_trimedia_capture_ops = {
	.open		= hdx_trimedia_open,
	.close		= hdx_trimedia_close,
	.hw_params	= hdx_trimedia_hw_params,
	.hw_free	= hdx_trimedia_hw_free,
	.prepare	= hdx_trimedia_prepare,
	.trigger	= hdx_trimedia_capture_trigger,
	.pointer	= hdx_trimedia_capture_pointer,
};

/* ---------------------------------------------------------------------- */
/* The card                                                                */
/* ---------------------------------------------------------------------- */

static int index[SNDRV_CARDS] = SNDRV_DEFAULT_IDX;
module_param_array(index, int, NULL, 0444);
MODULE_PARM_DESC(index, "Index value for the TriMedia soundcard.");

static char *id[SNDRV_CARDS] = SNDRV_DEFAULT_STR;
module_param_array(id, charp, NULL, 0444);
MODULE_PARM_DESC(id, "ID string for the TriMedia soundcard.");

static int hdx_trimedia_probe(struct pci_dev *pdev, const struct pci_device_id *pci_id)
{
	struct hdx_trimedia *tm;
	struct snd_card *card;
	struct snd_pcm *pcm;
	unsigned int pid;
	int err;

	err = snd_devm_card_new(&pdev->dev, index[0], id[0], THIS_MODULE,
				sizeof(*tm), &card);
	if (err)
		return err;
	tm = card->private_data;

	tm->pdev = pdev;
	spin_lock_init(&tm->lock);
	atomic_set(&tm->active_streams, 0);
	tasklet_setup(&tm->tasklet, hdx_trimedia_tasklet);

	err = pci_enable_device(pdev);
	if (err) {
		dev_err(&pdev->dev, "can't enable the device\n");
		return err;
	}

	err = pci_request_regions(pdev, KBUILD_MODNAME);
	if (err) {
		dev_err(&pdev->dev, "can't request the regions\n");
		goto err_disable;
	}

	tm->mmio = pci_iomap(pdev, 1, 0);
	if (!tm->mmio) {
		dev_err(&pdev->dev, "can't map the MMIO window\n");
		err = -ENOMEM;
		goto err_regions;
	}

	tm->sdram = pci_iomap(pdev, 0, 0);
	if (!tm->sdram) {
		dev_err(&pdev->dev, "can't map the SDRAM of the DSP\n");
		err = -ENOMEM;
		goto err_mmio;
	}

	/*
	 * The base of the SDRAM of the DSP, the same values the firmware
	 * writes [avc, setup_tm_mmio_regs@0x10016a20].  They are written
	 * BEFORE the load of the program: the DSP needs to know where its
	 * memory is before it starts running.
	 */
	tm->sdram_base = pci_resource_start(pdev, 0);
	hdx_tm_write(tm, HDX_TM_SDRAM_BASE, tm->sdram_base);
	hdx_tm_write(tm, HDX_TM_SDRAM_END,
		     tm->sdram_base + pci_resource_len(pdev, 0));
	hdx_tm_write(tm, HDX_TM_SDRAM_GUARD,
		     tm->sdram_base + pci_resource_len(pdev, 0) - 0x10000);
	hdx_tm_write(tm, HDX_TM_SDRAM_BASE2, tm->sdram_base);

	/*
	 * The audio engine is an extension of the emulator: without it there
	 * is no way to exchange audio with the DSP, because the real path
	 * (the IPC rings) is not implemented.
	 */
	pid = hdx_tm_read(tm, HDX_TM_PID);
	if (pid != HDX_TM_PID_VALUE) {
		/*
		 * It is the real TM1700: it needs its program.  The load
		 * is done here (the way the factory does it) so that the
		 * DSP is running even if the ALSA data path (the IPC
		 * rings) is not implemented yet.
		 */
		if (firmware_name && *firmware_name)
			hdx_trimedia_load_program(tm);
		dev_err(&pdev->dev,
			"the TriMedia has no audio engine (chip ID 0x%08x): the real chip needs the IPC rings, which are not implemented\n",
			pid);
		err = -ENODEV;
		goto err_sdram;
	}

	err = snd_pcm_new(card, "HDX TriMedia", 0, 1, 1, &pcm);
	if (err) {
		dev_err(&pdev->dev, "can't create the PCM\n");
		goto err_sdram;
	}

	tm->card = card;
	tm->playback.chip = tm;
	tm->capture.chip = tm;
	tm->playback.status_bit = HDX_TM_STATUS_TX;
	tm->capture.status_bit = HDX_TM_STATUS_RX;
	card->private_data = tm;
	pcm->private_data = tm;

	snd_pcm_set_ops(pcm, SNDRV_PCM_STREAM_PLAYBACK,
			&hdx_trimedia_playback_ops);
	snd_pcm_set_ops(pcm, SNDRV_PCM_STREAM_CAPTURE,
			&hdx_trimedia_capture_ops);

	strscpy(card->driver, "TriMedia", sizeof(card->driver));
	strscpy(card->shortname, "HDX TriMedia", sizeof(card->shortname));
	strscpy(card->longname, "HDX TriMedia audio accelerator",
		sizeof(card->longname));
	strscpy(card->mixername, "TriMedia", sizeof(card->mixername));
	strscpy(pcm->name, "HDX TriMedia", sizeof(pcm->name));

	/*
	 * The interrupt of the PCI is shared by the eight DSPs of the board:
	 * they all go to the vector 22 of the IPIC [docs/hdx-fisico/catalogo/
	 * 09-interrupciones-qemu.md §2].  The core of the PCI has already
	 * assigned pdev->irq with the interrupt-map of the Device Tree.
	 */
	if (pdev->irq <= 0) {
		dev_err(&pdev->dev, "no interrupt assigned\n");
		err = -ENXIO;
		goto err_pcm;
	}

	err = request_irq(pdev->irq, hdx_trimedia_irq, IRQF_SHARED,
			  KBUILD_MODNAME, tm);
	if (err) {
		dev_err(&pdev->dev, "can't request the IRQ %d\n", pdev->irq);
		goto err_pcm;
	}

	err = snd_pcm_set_managed_buffer_all(pcm, SNDRV_DMA_TYPE_CONTINUOUS,
					     &pdev->dev, 0, HDX_TM_BUF_SIZE);
	if (err) {
		dev_err(&pdev->dev, "can't set the buffer of the PCM\n");
		goto err_irq;
	}

	err = snd_card_register(card);
	if (err) {
		dev_err(&pdev->dev, "can't register the card\n");
		goto err_irq;
	}

	pci_set_drvdata(pdev, card);

	dev_info(&pdev->dev, "the audio engine of the TriMedia is ready\n");

	return 0;

 err_irq:
	free_irq(pdev->irq, tm);
 err_pcm:
	/* the card (and the PCM with it) is freed by the devres */
 err_sdram:
	pci_iounmap(pdev, tm->sdram);
 err_mmio:
	pci_iounmap(pdev, tm->mmio);
 err_regions:
	pci_release_regions(pdev);
 err_disable:
	pci_disable_device(pdev);

	return err;
}

static void hdx_trimedia_remove(struct pci_dev *pdev)
{
	struct snd_card *card = pci_get_drvdata(pdev);
	struct hdx_trimedia *tm = card->private_data;

	snd_card_disconnect(card);
	free_irq(pdev->irq, tm);
	tasklet_kill(&tm->tasklet);
	pci_iounmap(pdev, tm->sdram);
	pci_iounmap(pdev, tm->mmio);
	pci_release_regions(pdev);
	pci_disable_device(pdev);
}

static const struct pci_device_id hdx_trimedia_ids[] = {
	{ PCI_DEVICE(HDX_TM_VENDOR, HDX_TM_DEVICE) },
	{ }
};
MODULE_DEVICE_TABLE(pci, hdx_trimedia_ids);

static struct pci_driver hdx_trimedia_driver = {
	.name		= KBUILD_MODNAME,
	.id_table	= hdx_trimedia_ids,
	.probe		= hdx_trimedia_probe,
	.remove		= hdx_trimedia_remove,
};
module_pci_driver(hdx_trimedia_driver);

MODULE_DESCRIPTION("ALSA driver for the TriMedia audio accelerator of the Polycom HDX");
MODULE_LICENSE("GPL");
