// SPDX-License-Identifier: GPL-2.0-only
/*
 * Allwinner H616 deinterlace driver
 *
 * The deinterlace unit of the H616 is called DI300 by Allwinner. Its
 * registers have nothing in common with the units of the older SoCs.
 *
 * Register usage based on the Allwinner DI300 driver,
 * Copyright (c) 2007-2018 Allwinnertech Co., Ltd.
 *
 * Structure based on the sun8i-di driver,
 * Copyright (C) 2019 Jernej Skrabec <jernej.skrabec@siol.net>
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/reset.h>

#include <media/v4l2-device.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-dma-contig.h>

#include "sun50i-h616-di.h"

static const u32 di_formats[] = {
	V4L2_PIX_FMT_NV12,
	V4L2_PIX_FMT_NV21,
};

static inline u32 di_read(struct di_dev *dev, u32 reg)
{
	return readl(dev->base + reg);
}

static inline void di_write(struct di_dev *dev, u32 reg, u32 value)
{
	writel(value, dev->base + reg);
}

static inline struct di_ctx *di_file2ctx(struct file *file)
{
	return container_of(file_to_v4l2_fh(file), struct di_ctx, fh);
}

/* Write the addresses of the luma and chroma planes */
static void di_write_addr(struct di_dev *dev, u32 reg, dma_addr_t luma,
			  dma_addr_t chroma)
{
	di_write(dev, reg + DI_ADDR_LOW(0), lower_32_bits(luma));
	di_write(dev, reg + DI_ADDR_LOW(1), lower_32_bits(chroma));
	di_write(dev, reg + DI_ADDR_HIGH,
		 upper_32_bits(luma) | upper_32_bits(chroma) << 8);
}

static void di_set_input(struct di_ctx *ctx, enum di_frame frame)
{
	const struct v4l2_pix_format *fmt = &ctx->src_fmt;
	u32 stride = fmt->bytesperline;
	dma_addr_t luma, chroma;

	luma = vb2_dma_contig_plane_dma_addr(&ctx->src[frame]->vb2_buf, 0);
	chroma = luma + stride * fmt->height;

	di_write_addr(ctx->dev, DI_IN_ADDR(frame, 0), luma, chroma);
	di_write_addr(ctx->dev, DI_IN_ADDR(frame, 1),
		      luma + stride, chroma + stride);
}

static void di_set_output(struct di_ctx *ctx, unsigned int out,
			  struct vb2_v4l2_buffer *dst)
{
	const struct v4l2_pix_format *fmt = &ctx->dst_fmt;
	dma_addr_t luma = vb2_dma_contig_plane_dma_addr(&dst->vb2_buf, 0);

	di_write_addr(ctx->dev, DI_OUT_ADDR(out), luma,
		      luma + fmt->bytesperline * fmt->height);
}

static struct vb2_v4l2_buffer *di_next_dst(struct di_ctx *ctx,
					   enum di_frame frame)
{
	struct vb2_v4l2_buffer *dst;

	dst = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx);
	v4l2_m2m_buf_copy_metadata(ctx->src[frame], dst);
	dst->field = V4L2_FIELD_NONE;
	dst->sequence = ctx->dst_sequence++;

	return dst;
}

static void di_job_finish(struct di_ctx *ctx, enum vb2_buffer_state state)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ctx->dst); i++) {
		if (ctx->dst[i])
			v4l2_m2m_buf_done(ctx->dst[i], state);
		ctx->dst[i] = NULL;
	}

	/* The oldest frame isn't needed anymore, move the others by one */
	if (ctx->src[DI_FRAME_PREV])
		v4l2_m2m_buf_done(ctx->src[DI_FRAME_PREV], VB2_BUF_STATE_DONE);
	ctx->src[DI_FRAME_PREV] = ctx->src[DI_FRAME_CUR];
	ctx->src[DI_FRAME_CUR] = ctx->src[DI_FRAME_NEXT];
	ctx->src[DI_FRAME_NEXT] = NULL;

	v4l2_m2m_job_finish(ctx->dev->m2m_dev, ctx->fh.m2m_ctx);
}

static void di_device_run(void *priv)
{
	struct di_ctx *ctx = priv;
	struct di_dev *dev = ctx->dev;
	u32 src_stride = ctx->src_fmt.bytesperline;
	u32 dst_stride = ctx->dst_fmt.bytesperline;
	u32 width = ctx->src_fmt.width;
	u32 height = ctx->src_fmt.height;
	u32 dma, setting, val;
	unsigned int i;

	ctx->src[DI_FRAME_NEXT] = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx);
	ctx->src[DI_FRAME_NEXT]->sequence = ctx->src_sequence++;

	/* Nothing can be done until the frame after the first one is known */
	if (!ctx->src[DI_FRAME_CUR]) {
		di_job_finish(ctx, VB2_BUF_STATE_DONE);
		return;
	}

	dma = DI_DMA_CTRL_MCLK_GATE | DI_DMA_CTRL_FLAG_IN_EN |
	      DI_DMA_CTRL_FLAG_OUT_EN | DI_DMA_CTRL_IN1_EN |
	      DI_DMA_CTRL_IN2_EN | DI_DMA_CTRL_OUT1_EN;
	setting = DI_DIT_SETTING_LUMA_MOTION | DI_DIT_SETTING_LUMA_BLEND |
		  DI_DIT_SETTING_CHROMA_MOTION | DI_DIT_SETTING_DIAG_INTP |
		  DI_DIT_SETTING_ELA_WIN | DI_DIT_SETTING_WEAVE_WIN |
		  DI_DIT_SETTING_BLEND_WIN;

	/* The outputs are the fields in display order, see enum di_frame */
	if (ctx->src[DI_FRAME_PREV]) {
		dma |= DI_DMA_CTRL_IN0_EN | DI_DMA_CTRL_OUT0_EN;
		setting |= DI_DIT_SETTING_CHROMA_BLEND;
		ctx->dst[0] = di_next_dst(ctx, DI_FRAME_PREV);
		di_set_input(ctx, DI_FRAME_PREV);
		di_set_output(ctx, 0, ctx->dst[0]);
	} else {
		/* First field of the stream */
		setting |= DI_DIT_SETTING_ONE_FRAME;
	}
	ctx->dst[1] = di_next_dst(ctx, DI_FRAME_CUR);
	di_set_input(ctx, DI_FRAME_CUR);
	di_set_input(ctx, DI_FRAME_NEXT);
	di_set_output(ctx, 1, ctx->dst[1]);

	di_write(dev, DI_FUNC_EN, DI_FUNC_EN_DIT | DI_FUNC_EN_MD);
	di_write(dev, DI_DMA_CTRL, dma);
	di_write(dev, DI_SIZE, DI_SIZE_WH(width, height));

	val = DI_FMT_IN0(DI_FMT_YUV420SP) | DI_FMT_IN1(DI_FMT_YUV420SP) |
	      DI_FMT_IN2(DI_FMT_YUV420SP) | DI_FMT_OUT(DI_FMT_YUV420SP);
	if (ctx->src_fmt.pixelformat == V4L2_PIX_FMT_NV21)
		val |= DI_FMT_VU;
	di_write(dev, DI_FMT, val);

	di_write(dev, DI_FIELD_ORDER,
		 ctx->src_fmt.field == V4L2_FIELD_INTERLACED_BT ?
		 DI_FIELD_ORDER_BFF : 0);

	/* The inputs are read field by field */
	for (i = 0; i < 2; i++) {
		di_write(dev, DI_IN01_PITCH(i),
			 src_stride * 2 << 16 | src_stride * 2);
		di_write(dev, DI_IN2_PITCH(i), src_stride * 2);
		di_write(dev, DI_OUT_PITCH(i), dst_stride);
	}

	di_write(dev, DI_FLAG_PITCH, ctx->flag_stride);
	di_write(dev, DI_FLAG_IN_ADDR,
		 lower_32_bits(ctx->flag_dma[ctx->flag_in]));
	di_write(dev, DI_FLAG_OUT_ADDR,
		 lower_32_bits(ctx->flag_dma[!ctx->flag_in]));
	di_write(dev, DI_FLAG_ADDR_HIGH,
		 upper_32_bits(ctx->flag_dma[ctx->flag_in]) |
		 upper_32_bits(ctx->flag_dma[!ctx->flag_in]) << 8);
	ctx->flag_in = !ctx->flag_in;

	/* Thresholds and factors used by the Allwinner driver */
	di_write(dev, DI_MD_PARA, 0x21360c04);
	di_write(dev, DI_DIT_CHROMA_PARA0, 0x30058000);
	di_write(dev, DI_DIT_CHROMA_PARA1, 0x04300000);
	di_write(dev, DI_DIT_INTRA_INTP, 0x514240ac);
	di_write(dev, DI_DIT_INTER_INTP, 0x22100010);

	di_write(dev, DI_MD_CROP_H, DI_CROP(width));
	di_write(dev, DI_MD_CROP_V, DI_CROP(height));
	di_write(dev, DI_DIT_CROP_H, DI_CROP(width));
	di_write(dev, DI_DIT_CROP_V, DI_CROP(height));
	di_write(dev, DI_DIT_WIN_H, DI_CROP(width));
	di_write(dev, DI_DIT_WIN_V, DI_CROP(height));
	di_write(dev, DI_DIT_SETTING, setting);

	di_write(dev, DI_INT_CTRL, DI_INT_CTRL_FINISH_EN);

	schedule_delayed_work(&dev->watchdog, msecs_to_jiffies(DI_TIMEOUT_MS));

	di_write(dev, DI_START, DI_START_START);
}

static int di_job_ready(void *priv)
{
	struct di_ctx *ctx = priv;
	unsigned int num_dst;

	/* See di_device_run() */
	if (ctx->src[DI_FRAME_PREV])
		num_dst = 2;
	else
		num_dst = 1;

	return v4l2_m2m_num_src_bufs_ready(ctx->fh.m2m_ctx) >= 1 &&
	       v4l2_m2m_num_dst_bufs_ready(ctx->fh.m2m_ctx) >= num_dst;
}

static irqreturn_t di_irq(int irq, void *data)
{
	struct di_dev *dev = data;
	struct di_ctx *ctx;

	if (!(di_read(dev, DI_STATUS) & DI_STATUS_FINISH))
		return IRQ_NONE;

	di_write(dev, DI_INT_CTRL, 0);
	di_write(dev, DI_STATUS, DI_STATUS_FINISH);

	/* If the watchdog is already running, it finishes the job */
	if (cancel_delayed_work(&dev->watchdog)) {
		ctx = v4l2_m2m_get_curr_priv(dev->m2m_dev);
		if (ctx)
			di_job_finish(ctx, VB2_BUF_STATE_DONE);
	}

	return IRQ_HANDLED;
}

static void di_reset(struct di_dev *dev)
{
	di_write(dev, DI_RESET, DI_RESET_RESET);
	udelay(1);
	di_write(dev, DI_RESET, 0);
}

static void di_watchdog(struct work_struct *work)
{
	struct di_dev *dev = container_of(to_delayed_work(work),
					  struct di_dev, watchdog);
	struct di_ctx *ctx = v4l2_m2m_get_curr_priv(dev->m2m_dev);

	if (!ctx)
		return;

	dev_err(dev->dev, "Deinterlacing timed out\n");

	di_write(dev, DI_INT_CTRL, 0);
	di_reset(dev);
	di_write(dev, DI_STATUS, DI_STATUS_FINISH);

	di_job_finish(ctx, VB2_BUF_STATE_ERROR);
}

static bool di_check_format(u32 pixelformat)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(di_formats); i++)
		if (di_formats[i] == pixelformat)
			return true;

	return false;
}

static void di_prepare_format(struct v4l2_pix_format *pix)
{
	pix->width = ALIGN(clamp(pix->width, DI_MIN_SIZE, DI_MAX_SIZE),
			   DI_SIZE_ALIGN);
	pix->height = ALIGN(clamp(pix->height, DI_MIN_SIZE, DI_MAX_SIZE),
			    DI_SIZE_ALIGN);
	pix->bytesperline = ALIGN(clamp(pix->bytesperline, pix->width,
					DI_MAX_STRIDE), DI_STRIDE_ALIGN);
	pix->sizeimage = pix->bytesperline * pix->height * 3 / 2;
}

/* There is neither scaling nor format conversion */
static void di_propagate_format(struct di_ctx *ctx, struct v4l2_pix_format *pix)
{
	const struct v4l2_pix_format *src = &ctx->src_fmt;

	pix->width = src->width;
	pix->height = src->height;
	pix->pixelformat = src->pixelformat;
	pix->field = V4L2_FIELD_NONE;
	pix->colorspace = src->colorspace;
	pix->xfer_func = src->xfer_func;
	pix->ycbcr_enc = src->ycbcr_enc;
	pix->quantization = src->quantization;

	di_prepare_format(pix);
}

static int di_querycap(struct file *file, void *priv,
		       struct v4l2_capability *cap)
{
	strscpy(cap->driver, DI_NAME, sizeof(cap->driver));
	strscpy(cap->card, DI_NAME, sizeof(cap->card));

	return 0;
}

static int di_enum_fmt_vid_cap(struct file *file, void *priv,
			       struct v4l2_fmtdesc *f)
{
	struct di_ctx *ctx = di_file2ctx(file);

	if (f->index)
		return -EINVAL;

	f->pixelformat = ctx->src_fmt.pixelformat;

	return 0;
}

static int di_enum_fmt_vid_out(struct file *file, void *priv,
			       struct v4l2_fmtdesc *f)
{
	if (f->index >= ARRAY_SIZE(di_formats))
		return -EINVAL;

	f->pixelformat = di_formats[f->index];

	return 0;
}

static int di_enum_framesizes(struct file *file, void *priv,
			      struct v4l2_frmsizeenum *fsize)
{
	if (fsize->index || !di_check_format(fsize->pixel_format))
		return -EINVAL;

	fsize->type = V4L2_FRMSIZE_TYPE_STEPWISE;
	fsize->stepwise.min_width = DI_MIN_SIZE;
	fsize->stepwise.max_width = DI_MAX_SIZE;
	fsize->stepwise.step_width = DI_SIZE_ALIGN;
	fsize->stepwise.min_height = DI_MIN_SIZE;
	fsize->stepwise.max_height = DI_MAX_SIZE;
	fsize->stepwise.step_height = DI_SIZE_ALIGN;

	return 0;
}

static int di_g_fmt_vid_cap(struct file *file, void *priv,
			    struct v4l2_format *f)
{
	f->fmt.pix = di_file2ctx(file)->dst_fmt;

	return 0;
}

static int di_g_fmt_vid_out(struct file *file, void *priv,
			    struct v4l2_format *f)
{
	f->fmt.pix = di_file2ctx(file)->src_fmt;

	return 0;
}

static int di_try_fmt_vid_cap(struct file *file, void *priv,
			      struct v4l2_format *f)
{
	di_propagate_format(di_file2ctx(file), &f->fmt.pix);

	return 0;
}

static int di_try_fmt_vid_out(struct file *file, void *priv,
			      struct v4l2_format *f)
{
	struct v4l2_pix_format *pix = &f->fmt.pix;

	if (!di_check_format(pix->pixelformat))
		pix->pixelformat = di_formats[0];

	if (pix->field != V4L2_FIELD_INTERLACED_TB &&
	    pix->field != V4L2_FIELD_INTERLACED_BT &&
	    pix->field != V4L2_FIELD_INTERLACED)
		pix->field = V4L2_FIELD_INTERLACED;

	di_prepare_format(pix);

	return 0;
}

static int di_s_fmt_vid_cap(struct file *file, void *priv,
			    struct v4l2_format *f)
{
	struct di_ctx *ctx = di_file2ctx(file);

	if (vb2_is_busy(v4l2_m2m_get_vq(ctx->fh.m2m_ctx, f->type)))
		return -EBUSY;

	di_try_fmt_vid_cap(file, priv, f);
	ctx->dst_fmt = f->fmt.pix;

	return 0;
}

static int di_s_fmt_vid_out(struct file *file, void *priv,
			    struct v4l2_format *f)
{
	struct di_ctx *ctx = di_file2ctx(file);

	/* This changes the capture format too */
	if (vb2_is_busy(v4l2_m2m_get_src_vq(ctx->fh.m2m_ctx)) ||
	    vb2_is_busy(v4l2_m2m_get_dst_vq(ctx->fh.m2m_ctx)))
		return -EBUSY;

	di_try_fmt_vid_out(file, priv, f);
	ctx->src_fmt = f->fmt.pix;

	ctx->dst_fmt.bytesperline = 0;
	di_propagate_format(ctx, &ctx->dst_fmt);

	return 0;
}

static const struct v4l2_ioctl_ops di_ioctl_ops = {
	.vidioc_querycap		= di_querycap,

	.vidioc_enum_framesizes		= di_enum_framesizes,

	.vidioc_enum_fmt_vid_cap	= di_enum_fmt_vid_cap,
	.vidioc_g_fmt_vid_cap		= di_g_fmt_vid_cap,
	.vidioc_try_fmt_vid_cap		= di_try_fmt_vid_cap,
	.vidioc_s_fmt_vid_cap		= di_s_fmt_vid_cap,

	.vidioc_enum_fmt_vid_out	= di_enum_fmt_vid_out,
	.vidioc_g_fmt_vid_out		= di_g_fmt_vid_out,
	.vidioc_try_fmt_vid_out		= di_try_fmt_vid_out,
	.vidioc_s_fmt_vid_out		= di_s_fmt_vid_out,

	.vidioc_reqbufs			= v4l2_m2m_ioctl_reqbufs,
	.vidioc_querybuf		= v4l2_m2m_ioctl_querybuf,
	.vidioc_qbuf			= v4l2_m2m_ioctl_qbuf,
	.vidioc_dqbuf			= v4l2_m2m_ioctl_dqbuf,
	.vidioc_prepare_buf		= v4l2_m2m_ioctl_prepare_buf,
	.vidioc_create_bufs		= v4l2_m2m_ioctl_create_bufs,
	.vidioc_expbuf			= v4l2_m2m_ioctl_expbuf,

	.vidioc_streamon		= v4l2_m2m_ioctl_streamon,
	.vidioc_streamoff		= v4l2_m2m_ioctl_streamoff,
};

static struct v4l2_pix_format *di_queue_format(struct vb2_queue *vq)
{
	struct di_ctx *ctx = vb2_get_drv_priv(vq);

	return V4L2_TYPE_IS_OUTPUT(vq->type) ? &ctx->src_fmt : &ctx->dst_fmt;
}

static int di_queue_setup(struct vb2_queue *vq, unsigned int *nbuffers,
			  unsigned int *nplanes, unsigned int sizes[],
			  struct device *alloc_devs[])
{
	u32 sizeimage = di_queue_format(vq)->sizeimage;

	if (*nplanes)
		return sizes[0] < sizeimage ? -EINVAL : 0;

	sizes[0] = sizeimage;
	*nplanes = 1;

	return 0;
}

static int di_buf_out_validate(struct vb2_buffer *vb)
{
	to_vb2_v4l2_buffer(vb)->field = di_queue_format(vb->vb2_queue)->field;

	return 0;
}

static int di_buf_prepare(struct vb2_buffer *vb)
{
	u32 sizeimage = di_queue_format(vb->vb2_queue)->sizeimage;

	if (vb2_plane_size(vb, 0) < sizeimage)
		return -EINVAL;

	vb2_set_plane_payload(vb, 0, sizeimage);

	return 0;
}

static void di_buf_queue(struct vb2_buffer *vb)
{
	struct di_ctx *ctx = vb2_get_drv_priv(vb->vb2_queue);

	v4l2_m2m_buf_queue(ctx->fh.m2m_ctx, to_vb2_v4l2_buffer(vb));
}

static void di_queue_cleanup(struct vb2_queue *vq, enum vb2_buffer_state state)
{
	struct di_ctx *ctx = vb2_get_drv_priv(vq);
	struct vb2_v4l2_buffer *vbuf;
	unsigned int i;

	if (!V4L2_TYPE_IS_OUTPUT(vq->type)) {
		while ((vbuf = v4l2_m2m_dst_buf_remove(ctx->fh.m2m_ctx)))
			v4l2_m2m_buf_done(vbuf, state);
		return;
	}

	for (i = 0; i < ARRAY_SIZE(ctx->src); i++) {
		if (ctx->src[i])
			v4l2_m2m_buf_done(ctx->src[i], state);
		ctx->src[i] = NULL;
	}

	while ((vbuf = v4l2_m2m_src_buf_remove(ctx->fh.m2m_ctx)))
		v4l2_m2m_buf_done(vbuf, state);
}

static void di_free_flags(struct di_ctx *ctx)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ctx->flag_buf); i++) {
		if (ctx->flag_buf[i])
			dma_free_coherent(ctx->dev->dev, ctx->flag_size,
					  ctx->flag_buf[i], ctx->flag_dma[i]);
		ctx->flag_buf[i] = NULL;
	}
}

static int di_start_streaming(struct vb2_queue *vq, unsigned int count)
{
	struct di_ctx *ctx = vb2_get_drv_priv(vq);
	struct device *dev = ctx->dev->dev;
	unsigned int i;
	int ret;

	if (!V4L2_TYPE_IS_OUTPUT(vq->type)) {
		ctx->dst_sequence = 0;
		return 0;
	}

	ctx->src_sequence = 0;
	ctx->flag_in = 0;

	/* Two bits for each pixel */
	ctx->flag_stride = ALIGN(DIV_ROUND_UP(ctx->src_fmt.width, 4),
				 DI_FLAG_STRIDE_ALIGN);
	ctx->flag_size = ctx->flag_stride * ctx->src_fmt.height;

	for (i = 0; i < ARRAY_SIZE(ctx->flag_buf); i++) {
		ctx->flag_buf[i] = dma_alloc_coherent(dev, ctx->flag_size,
						      &ctx->flag_dma[i],
						      GFP_KERNEL);
		if (!ctx->flag_buf[i]) {
			ret = -ENOMEM;
			goto err_free;
		}
	}

	ret = pm_runtime_resume_and_get(dev);
	if (ret < 0) {
		dev_err(dev, "Failed to enable module\n");
		goto err_free;
	}

	return 0;

err_free:
	di_free_flags(ctx);
	di_queue_cleanup(vq, VB2_BUF_STATE_QUEUED);

	return ret;
}

static void di_stop_streaming(struct vb2_queue *vq)
{
	struct di_ctx *ctx = vb2_get_drv_priv(vq);

	di_queue_cleanup(vq, VB2_BUF_STATE_ERROR);

	if (V4L2_TYPE_IS_OUTPUT(vq->type)) {
		pm_runtime_put(ctx->dev->dev);
		di_free_flags(ctx);
	}
}

static const struct vb2_ops di_qops = {
	.queue_setup		= di_queue_setup,
	.buf_out_validate	= di_buf_out_validate,
	.buf_prepare		= di_buf_prepare,
	.buf_queue		= di_buf_queue,
	.start_streaming	= di_start_streaming,
	.stop_streaming		= di_stop_streaming,
};

static int di_queue_init(void *priv, struct vb2_queue *src_vq,
			 struct vb2_queue *dst_vq)
{
	struct di_ctx *ctx = priv;
	int ret;

	src_vq->type = V4L2_BUF_TYPE_VIDEO_OUTPUT;
	src_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	src_vq->drv_priv = ctx;
	src_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	/* The driver keeps two buffers between jobs */
	src_vq->min_reqbufs_allocation = DI_NUM_FRAMES;
	src_vq->ops = &di_qops;
	src_vq->mem_ops = &vb2_dma_contig_memops;
	src_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	src_vq->lock = &ctx->dev->dev_mutex;
	src_vq->dev = ctx->dev->dev;

	ret = vb2_queue_init(src_vq);
	if (ret)
		return ret;

	dst_vq->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	dst_vq->io_modes = VB2_MMAP | VB2_DMABUF;
	dst_vq->drv_priv = ctx;
	dst_vq->buf_struct_size = sizeof(struct v4l2_m2m_buffer);
	dst_vq->min_reqbufs_allocation = 2;
	dst_vq->ops = &di_qops;
	dst_vq->mem_ops = &vb2_dma_contig_memops;
	dst_vq->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_COPY;
	dst_vq->lock = &ctx->dev->dev_mutex;
	dst_vq->dev = ctx->dev->dev;

	return vb2_queue_init(dst_vq);
}

static int di_open(struct file *file)
{
	struct di_dev *dev = video_drvdata(file);
	struct di_ctx *ctx;
	int ret;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = dev;

	ctx->src_fmt.pixelformat = di_formats[0];
	ctx->src_fmt.field = V4L2_FIELD_INTERLACED;
	ctx->src_fmt.colorspace = V4L2_COLORSPACE_SMPTE170M;
	ctx->src_fmt.width = 720;
	ctx->src_fmt.height = 576;
	di_prepare_format(&ctx->src_fmt);
	di_propagate_format(ctx, &ctx->dst_fmt);

	if (mutex_lock_interruptible(&dev->dev_mutex)) {
		ret = -ERESTARTSYS;
		goto err_free;
	}

	v4l2_fh_init(&ctx->fh, video_devdata(file));

	ctx->fh.m2m_ctx = v4l2_m2m_ctx_init(dev->m2m_dev, ctx, di_queue_init);
	if (IS_ERR(ctx->fh.m2m_ctx)) {
		ret = PTR_ERR(ctx->fh.m2m_ctx);
		goto err_fh;
	}

	v4l2_fh_add(&ctx->fh, file);

	mutex_unlock(&dev->dev_mutex);

	return 0;

err_fh:
	v4l2_fh_exit(&ctx->fh);
	mutex_unlock(&dev->dev_mutex);
err_free:
	kfree(ctx);

	return ret;
}

static int di_release(struct file *file)
{
	struct di_dev *dev = video_drvdata(file);
	struct di_ctx *ctx = di_file2ctx(file);

	mutex_lock(&dev->dev_mutex);

	v4l2_fh_del(&ctx->fh, file);
	v4l2_m2m_ctx_release(ctx->fh.m2m_ctx);
	v4l2_fh_exit(&ctx->fh);
	kfree(ctx);

	mutex_unlock(&dev->dev_mutex);

	return 0;
}

static const struct v4l2_file_operations di_fops = {
	.owner		= THIS_MODULE,
	.open		= di_open,
	.release	= di_release,
	.poll		= v4l2_m2m_fop_poll,
	.unlocked_ioctl	= video_ioctl2,
	.mmap		= v4l2_m2m_fop_mmap,
};

static const struct video_device di_video_device = {
	.name		= DI_NAME,
	.vfl_dir	= VFL_DIR_M2M,
	.fops		= &di_fops,
	.ioctl_ops	= &di_ioctl_ops,
	.minor		= -1,
	.release	= video_device_release_empty,
	.device_caps	= V4L2_CAP_VIDEO_M2M | V4L2_CAP_STREAMING,
};

static const struct v4l2_m2m_ops di_m2m_ops = {
	.device_run	= di_device_run,
	.job_ready	= di_job_ready,
};

static int di_probe(struct platform_device *pdev)
{
	struct device *device = &pdev->dev;
	struct video_device *vfd;
	struct di_dev *dev;
	int irq, ret;

	dev = devm_kzalloc(device, sizeof(*dev), GFP_KERNEL);
	if (!dev)
		return -ENOMEM;

	dev->dev = device;
	platform_set_drvdata(pdev, dev);

	dev->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(dev->base))
		return PTR_ERR(dev->base);

	dev->bus_clk = devm_clk_get(device, "bus");
	if (IS_ERR(dev->bus_clk))
		return dev_err_probe(device, PTR_ERR(dev->bus_clk),
				     "Failed to get bus clock\n");

	dev->mod_clk = devm_clk_get(device, "mod");
	if (IS_ERR(dev->mod_clk))
		return dev_err_probe(device, PTR_ERR(dev->mod_clk),
				     "Failed to get mod clock\n");

	dev->ram_clk = devm_clk_get(device, "ram");
	if (IS_ERR(dev->ram_clk))
		return dev_err_probe(device, PTR_ERR(dev->ram_clk),
				     "Failed to get ram clock\n");

	dev->rstc = devm_reset_control_get_exclusive(device, NULL);
	if (IS_ERR(dev->rstc))
		return dev_err_probe(device, PTR_ERR(dev->rstc),
				     "Failed to get reset control\n");

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	mutex_init(&dev->dev_mutex);
	INIT_DELAYED_WORK(&dev->watchdog, di_watchdog);

	/* The interrupt is only raised, and so only handled, while active */
	ret = devm_request_irq(device, irq, di_irq, 0, dev_name(device), dev);
	if (ret)
		return dev_err_probe(device, ret, "Failed to request IRQ\n");

	ret = v4l2_device_register(device, &dev->v4l2_dev);
	if (ret)
		return dev_err_probe(device, ret,
				     "Failed to register V4L2 device\n");

	dev->m2m_dev = v4l2_m2m_init(&di_m2m_ops);
	if (IS_ERR(dev->m2m_dev)) {
		ret = dev_err_probe(device, PTR_ERR(dev->m2m_dev),
				    "Failed to initialize V4L2 M2M device\n");
		goto err_v4l2;
	}

	pm_runtime_enable(device);

	dev->vfd = di_video_device;
	vfd = &dev->vfd;
	vfd->lock = &dev->dev_mutex;
	vfd->v4l2_dev = &dev->v4l2_dev;
	video_set_drvdata(vfd, dev);

	ret = video_register_device(vfd, VFL_TYPE_VIDEO, -1);
	if (ret) {
		dev_err(device, "Failed to register video device\n");
		goto err_pm;
	}

	return 0;

err_pm:
	pm_runtime_disable(device);
	v4l2_m2m_release(dev->m2m_dev);
err_v4l2:
	v4l2_device_unregister(&dev->v4l2_dev);

	return ret;
}

static void di_remove(struct platform_device *pdev)
{
	struct di_dev *dev = platform_get_drvdata(pdev);

	video_unregister_device(&dev->vfd);
	v4l2_m2m_release(dev->m2m_dev);
	v4l2_device_unregister(&dev->v4l2_dev);
	pm_runtime_disable(&pdev->dev);
}

static int di_runtime_resume(struct device *device)
{
	struct di_dev *dev = dev_get_drvdata(device);
	int ret;

	ret = clk_set_rate_exclusive(dev->mod_clk, DI_MOD_CLK_RATE);
	if (ret) {
		dev_err(device, "Failed to set exclusive mod clock rate\n");
		return ret;
	}

	ret = reset_control_deassert(dev->rstc);
	if (ret) {
		dev_err(device, "Failed to deassert reset\n");
		goto err_exclusive_rate;
	}

	ret = clk_prepare_enable(dev->bus_clk);
	if (ret) {
		dev_err(device, "Failed to enable bus clock\n");
		goto err_rst;
	}

	ret = clk_prepare_enable(dev->mod_clk);
	if (ret) {
		dev_err(device, "Failed to enable mod clock\n");
		goto err_bus_clk;
	}

	ret = clk_prepare_enable(dev->ram_clk);
	if (ret) {
		dev_err(device, "Failed to enable ram clock\n");
		goto err_mod_clk;
	}

	di_reset(dev);

	return 0;

err_mod_clk:
	clk_disable_unprepare(dev->mod_clk);
err_bus_clk:
	clk_disable_unprepare(dev->bus_clk);
err_rst:
	reset_control_assert(dev->rstc);
err_exclusive_rate:
	clk_rate_exclusive_put(dev->mod_clk);

	return ret;
}

static int di_runtime_suspend(struct device *device)
{
	struct di_dev *dev = dev_get_drvdata(device);

	clk_disable_unprepare(dev->ram_clk);
	clk_disable_unprepare(dev->mod_clk);
	clk_disable_unprepare(dev->bus_clk);

	reset_control_assert(dev->rstc);

	clk_rate_exclusive_put(dev->mod_clk);

	return 0;
}

static const struct dev_pm_ops di_pm_ops = {
	RUNTIME_PM_OPS(di_runtime_suspend, di_runtime_resume, NULL)
};

static const struct of_device_id di_dt_match[] = {
	{ .compatible = "allwinner,sun50i-h616-deinterlace" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, di_dt_match);

static struct platform_driver di_driver = {
	.probe		= di_probe,
	.remove		= di_remove,
	.driver		= {
		.name		= DI_NAME,
		.of_match_table	= di_dt_match,
		.pm		= pm_ptr(&di_pm_ops),
	},
};
module_platform_driver(di_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Allwinner H616 deinterlace driver");
