/* SPDX-License-Identifier: GPL-2.0 */
/*
 * The interface between the capture node of the cameras of the Polycom HDX
 * (the "hdx-vcap" driver) and the driver of the codec, which is the one
 * that produces the frames.
 *
 * The hardware does not deliver the video of the cameras to the CPU: the
 * signal goes from the camera to the THS7303, to the ADV7401, to the input
 * crossbar of the Knute and from there to the DSP (the DaVinci), which
 * decodes it and hands it to the VPDMA.  The VPDMA writes the frames in the
 * memory of the SoC, and that is where the capture node of V4L2 picks them
 * up.
 *
 * The two drivers are separate modules, so they need a small interface to
 * pass the frames from one to the other.  The interface is deliberately
 * small and it is *only* about the buffers:
 *
 *   - the codec asks the capture node for a buffer to write a frame into
 *     (hdx_vcap_frame_acquire());
 *   - the codec writes the frame and tells the capture node that it is
 *     ready (hdx_vcap_frame_done()), or that it failed
 *     (hdx_vcap_frame_error()).
 *
 * The capture node owns the memory (it is the one that the user maps with
 * mmap()), it knows the format and it wakes up the user when a frame is
 * ready.  The codec only writes bytes in the address that the frame
 * carries.
 *
 *
 * The contract
 * ============
 *
 * 1. The producer asks for the node once, when it is ready to produce
 *    frames:
 *
 *	hdx_vcap_get()
 *
 *    It returns the node with a reference (the module and the device are
 *    kept alive) or NULL if there is no capture node in the system (the
 *    codec still works: it only stops feeding the capture node).  The
 *    reference is released with hdx_vcap_put().
 *
 * 2. Once per frame, the producer asks for a buffer:
 *
 *	hdx_vcap_frame_acquire()
 *
 *    It returns the frame to fill, or NULL if there is no free buffer (the
 *    user has not queued any, or the queue is full): in that case the
 *    frame is simply dropped.  The buffer stays in the hands of the
 *    producer until it calls hdx_vcap_frame_done() or
 *    hdx_vcap_frame_error().
 *
 * 3. The producer writes the frame and describes what it wrote:
 *
 *	frame->width, frame->height	the geometry of the image
 *	frame->bytes			the bytes it wrote
 *	frame->sequence			the number of the frame
 *
 *    The image is written in the format that the capture node announced
 *    with VIDIOC_S_FMT: a NV12 image (the Y plane followed by the
 *    interleaved plane of chroma) of @width x @height pixels.  The
 *    producer can write it with the DMA engine of the device (in
 *    frame->addr, the address of the buffer) or with the CPU (in
 *    frame->vaddr, the same buffer in the address space of the CPU).
 *    The size of the buffer is in frame->size: the producer must not
 *    write more than that.
 *
 *    The node is the master of the memory but not of the geometry: if the
 *    codec delivers a frame of a different size than the one that was
 *    negotiated, the node adopts it and publishes it (the user can read
 *    the new geometry with VIDIOC_G_FMT).
 *
 * 4. The producer tells how the frame ended:
 *
 *	hdx_vcap_frame_done()		the frame is ready: it goes back to
 *					the queue of V4L2 and the user can
 *					pick it up with VIDIOC_DQBUF
 *	hdx_vcap_frame_error()		the frame is broken: it goes back
 *					to the queue marked as erroneous
 *
 * 5. When the producer is done with the node, it releases it:
 *
 *	hdx_vcap_put()
 *
 * The calls of the points 2 to 4 can be made from an interrupt (the
 * codec delivers the frames from the handler of its own interrupt).
 *
 *
 * The producer
 * ============
 *
 * The capture node owns the memory of the frames and wakes up the user
 * that waits for them, but it does not know how the frames are produced:
 * that is the job of the driver of the codec (the DaVinci), which is the
 * one that drives the hardware.  The producer (the codec) registers
 * itself in the node with hdx_vcap_set_producer() and the node tells it
 * when the stream of the user starts and stops, so that the codec only
 * drives the hardware while somebody is listening.
 *
 * The producer is a callback and not a symbol of the codec on purpose:
 * the module of the codec depends on the module of this node (it uses
 * hdx_vcap_get() below), so the node can not depend on the codec.
 *
 *
 * The file is private to the drivers of the HDX: the driver of the codec
 * includes it with
 *
 *	#include "../hdx/hdx-vcap.h"
 *
 * (it lives in drivers/media/platform/davinci-hd/).
 *
 * Copyright (C) 2026 Polycom HDX clean-room reimplementation
 */

#ifndef _HDX_VCAP_H
#define _HDX_VCAP_H

#include <linux/types.h>

struct hdx_vcap;
struct hdx_vcap_frame;

/**
 * struct hdx_vcap_producer - the producer of the frames of a capture node
 * @start: called when the user starts the stream of the node: the producer
 *	   starts to deliver frames of @width x @height pixels
 * @stop: called when the user stops the stream of the node
 * @priv: the cookie of the producer
 *
 * The producer delivers the frames with hdx_vcap_frame_acquire() and
 * hdx_vcap_frame_done().
 */
struct hdx_vcap_producer {
	void (*start)(void *priv, u32 width, u32 height);
	void (*stop)(void *priv);
	void *priv;
};

/**
 * struct hdx_vcap_frame - a frame that the codec has to write
 * @addr: the address of the buffer, the one the codec has to write into
 * @vaddr: the same buffer in the address space of the CPU
 * @size: the size of the buffer, in bytes
 * @bytes: the bytes that the producer wrote in the buffer
 * @width: the width of the frame, in pixels
 * @height: the height of the frame, in pixels
 * @sequence: the number of the frame, the first one is zero
 * @timestamp: the time of the frame, in nanoseconds (CLOCK_MONOTONIC)
 * @flags: the flags of the frame (V4L2_BUF_FLAG_*)
 * @priv: the cookie of the codec
 *
 * The image is written in the buffer in the format that the capture node
 * announced with VIDIOC_S_FMT: a NV12 image (the Y plane followed by the
 * interleaved plane of chroma) of @width x @height pixels.
 */
struct hdx_vcap_frame {
	dma_addr_t addr;
	void *vaddr;
	u32 size;
	u32 bytes;
	u32 width;
	u32 height;
	u32 sequence;
	u64 timestamp;
	u32 flags;
	void *priv;
};

/**
 * hdx_vcap_get - find the capture node of the cameras
 * @returns: the capture node, with a reference, or NULL if there is none
 *
 * The codec calls this when it is ready to produce frames and it calls
 * hdx_vcap_put() when it is done with them.  The reference keeps the
 * module and the device of the capture node loaded.
 */
struct hdx_vcap *hdx_vcap_get(void);
void hdx_vcap_put(struct hdx_vcap *vcap);

/**
 * hdx_vcap_frame_acquire - ask for a buffer to write a frame into
 * @vcap: the capture node
 * @returns: the frame to fill, or NULL if there is no free buffer
 *
 * The codec calls this once per frame that it is going to produce.  The
 * buffer stays in the hands of the codec until it calls
 * hdx_vcap_frame_done() or hdx_vcap_frame_error().
 */
struct hdx_vcap_frame *hdx_vcap_frame_acquire(struct hdx_vcap *vcap);

/**
 * hdx_vcap_frame_done - tell the capture node that a frame is ready
 * @frame: the frame that the codec has filled
 *
 * The buffer goes back to the queue of V4L2 and the user can pick it up
 * with VIDIOC_DQBUF.
 */
void hdx_vcap_frame_done(struct hdx_vcap_frame *frame);

/**
 * hdx_vcap_frame_error - tell the capture node that a frame failed
 * @frame: the frame that the codec could not fill
 *
 * The buffer goes back to the queue of V4L2 marked as erroneous, so that
 * the user does not take a broken frame.
 */
void hdx_vcap_frame_error(struct hdx_vcap_frame *frame);

/**
 * hdx_vcap_set_producer - set (or clear) the producer of the frames
 * @vcap: the capture node
 * @producer: the producer, or NULL to clear it
 *
 * The producer is the driver of the codec: it is the one that drives the
 * hardware that brings the frames.  The node tells it when the stream of
 * the user starts and stops.
 *
 * Return: zero on success, a negative error otherwise.
 */
int hdx_vcap_set_producer(struct hdx_vcap *vcap,
			  const struct hdx_vcap_producer *producer);

#endif /* _HDX_VCAP_H */
