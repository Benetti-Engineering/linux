// SPDX-License-Identifier: GPL-2.0
/*
 * Espressif ESP32-S31 LCD_CAM controller, parallel camera input
 *
 * Copyright (C) 2026 Benetti Engineering sas
 *
 * Author: Giulio Benetti <giulio.benetti@benettiengineering.com>
 *
 * The camera half of the LCD_CAM controller samples an 8 bit parallel bus
 * while the sensor qualifies it (HREF or data enable) and hands the bytes to
 * the AXI DMA, in the order they come. It knows nothing of the size of the
 * frame: the vertical sync ends the DMA transfer, and the number of bytes the
 * DMA stored tells whether a whole frame was captured.
 *
 * The DMA always has a buffer to fill. It moves to the next queued one at the
 * end of a frame, or fills the same again if there is none, so the buffer that
 * is handed back holds the last whole frame.
 *
 * The buffers live in external RAM behind the data cache, which the DMA does
 * not see: the cache is written back before a buffer is given to the DMA and
 * invalidated before a frame is handed back.
 *
 * The controller is shared with the LCD: this is a cell of its MFD driver,
 * which holds the registers, the bus and core clocks and the reset, and has
 * the device tree node.
 */

#include <linux/align.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/dmaengine.h>
#include <linux/interrupt.h>
#include <linux/list.h>
#include <linux/mfd/esp32s31-lcd-cam.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_device.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include <media/media-device.h>
#include <media/media-entity.h>
#include <media/v4l2-async.h>
#include <media/v4l2-common.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-dev.h>
#include <media/v4l2-device.h>
#include <media/v4l2-event.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-ioctl.h>
#include <media/v4l2-subdev.h>
#include <media/videobuf2-dma-contig.h>
#include <media/videobuf2-v4l2.h>

#define ESP_CAM_CTRL			0x04
#define ESP_CAM_STOP_EN			BIT(0)
#define ESP_CAM_VSYNC_FILTER_THRES	GENMASK(3, 1)
#define ESP_CAM_UPDATE_REG		BIT(4)
#define ESP_CAM_BYTE_ORDER		BIT(5)
#define ESP_CAM_BIT_ORDER		BIT(6)
#define ESP_CAM_LINE_INT_EN		BIT(7)
#define ESP_CAM_VS_EOF_EN		BIT(8)

#define ESP_CAM_CTRL1			0x08
#define ESP_CAM_REC_DATA_BYTELEN	GENMASK(15, 0)
#define ESP_CAM_LINE_INT_NUM		GENMASK(21, 16)
#define ESP_CAM_CLK_INV			BIT(22)
#define ESP_CAM_VSYNC_FILTER_EN		BIT(23)
#define ESP_CAM_2BYTE_EN		BIT(24)
#define ESP_CAM_DE_INV			BIT(25)
#define ESP_CAM_HSYNC_INV		BIT(26)
#define ESP_CAM_VSYNC_INV		BIT(27)
#define ESP_CAM_VH_DE_MODE_EN		BIT(28)
#define ESP_CAM_START			BIT(29)
#define ESP_CAM_RESET			BIT(30)
#define ESP_CAM_AFIFO_RESET		BIT(31)

#define ESP_CAM_RGB_YUV			0x0c
#define ESP_CAM_CONV_ENABLE		BIT(31)

/* The interrupts of the camera half, in the registers shared with the LCD */
#define ESP_CAM_INT_VSYNC		ESP_LCD_CAM_INT_CAM_VSYNC
#define ESP_CAM_INT_OVERFLOW		ESP_LCD_CAM_INT_CAM_OVERFLOW
#define ESP_CAM_INT_ALL			(ESP_LCD_CAM_INT_CAM_VSYNC | \
					 ESP_LCD_CAM_INT_CAM_HS | \
					 ESP_LCD_CAM_INT_CAM_OVERFLOW)

/* The port of the camera in the node of the controller */
#define ESP_CAM_PORT			1

/*
 * The DMA stores bursts of this size, which is also the cache line size. The
 * transfer is one burst longer than the frame, rounded up, so that a frame
 * that fills it is known to be too long.
 */
#define ESP_CAM_BURST			64

#define ESP_CAM_DEF_WIDTH		640
#define ESP_CAM_DEF_HEIGHT		480

/**
 * struct esp_cam_format - a format that goes through as it is
 * @fourcc: pixel format in memory
 * @code: media bus code that gives it, a byte of the bus for a byte in memory
 * @bpp: bytes per pixel
 */
struct esp_cam_format {
	u32 fourcc;
	u32 code;
	u8 bpp;
};

static const struct esp_cam_format esp_cam_formats[] = {
	{ V4L2_PIX_FMT_YUYV, MEDIA_BUS_FMT_YUYV8_2X8, 2 },
	{ V4L2_PIX_FMT_UYVY, MEDIA_BUS_FMT_UYVY8_2X8, 2 },
	{ V4L2_PIX_FMT_YVYU, MEDIA_BUS_FMT_YVYU8_2X8, 2 },
	{ V4L2_PIX_FMT_VYUY, MEDIA_BUS_FMT_VYUY8_2X8, 2 },
	{ V4L2_PIX_FMT_RGB565, MEDIA_BUS_FMT_RGB565_2X8_LE, 2 },
	{ V4L2_PIX_FMT_RGB565X, MEDIA_BUS_FMT_RGB565_2X8_BE, 2 },
	{ V4L2_PIX_FMT_GREY, MEDIA_BUS_FMT_Y8_1X8, 1 },
	{ V4L2_PIX_FMT_SBGGR8, MEDIA_BUS_FMT_SBGGR8_1X8, 1 },
	{ V4L2_PIX_FMT_SGBRG8, MEDIA_BUS_FMT_SGBRG8_1X8, 1 },
	{ V4L2_PIX_FMT_SGRBG8, MEDIA_BUS_FMT_SGRBG8_1X8, 1 },
	{ V4L2_PIX_FMT_SRGGB8, MEDIA_BUS_FMT_SRGGB8_1X8, 1 },
};

struct esp_cam_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
};

struct esp_cam {
	struct device *dev;
	struct regmap *regmap;
	struct clk *clk;
	struct dma_chan *chan;
	struct dma_interleaved_template *xt;
	int irq;

	struct media_device mdev;
	struct v4l2_device v4l2_dev;
	struct video_device vdev;
	struct media_pad pad;
	struct v4l2_async_notifier notifier;
	struct v4l2_subdev *sensor;
	unsigned int sensor_pad;
	bool registered;
	unsigned int bus_flags;

	/* The video device, the queue and the format */
	struct mutex lock;
	struct vb2_queue queue;
	struct v4l2_pix_format pix;
	const struct esp_cam_format *fmt;
	/* The formats of esp_cam_formats[] the sensor has, one bit each */
	unsigned long formats;
	/* What the DMA is asked for with each buffer */
	size_t xfer_len;
	/* The bytes of a whole frame */
	size_t frame_len;

	/* Everything below, and the hardware while streaming */
	spinlock_t slock;
	/* The buffers vb2 gave and did not get back yet */
	struct list_head bufs;
	bool streaming;
	/* The sync that ends the last frame with data lost, 0 if none */
	unsigned int overflow_seq;
	/* Counted and taken at the vertical sync */
	unsigned int sequence;
	u64 timestamp;
};

static struct esp_cam_buffer *to_esp_cam_buffer(struct vb2_buffer *vb)
{
	return container_of(to_vb2_v4l2_buffer(vb), struct esp_cam_buffer, vb);
}

/*
 * The controller as the vendor HAL sets it up: the vertical sync ends the DMA
 * transfer, one byte per pixel clock while the data enable is active, nothing
 * swapped and no colour conversion. The vendor driver gives the controller
 * the inverse of the vertical sync of its sensors, whose pulse is high: do the
 * same for a sensor with an active high sync.
 */
static void esp_cam_hw_init(struct esp_cam *cam)
{
	u32 val = 0;

	regmap_update_bits(cam->regmap, ESP_CAM_CTRL,
			   ESP_CAM_STOP_EN | ESP_CAM_VSYNC_FILTER_THRES |
			   ESP_CAM_BYTE_ORDER | ESP_CAM_BIT_ORDER |
			   ESP_CAM_LINE_INT_EN | ESP_CAM_VS_EOF_EN,
			   ESP_CAM_VS_EOF_EN);

	if (cam->bus_flags & V4L2_MBUS_PCLK_SAMPLE_FALLING)
		val |= ESP_CAM_CLK_INV;
	if (cam->bus_flags & V4L2_MBUS_HSYNC_ACTIVE_LOW)
		val |= ESP_CAM_DE_INV;
	if (cam->bus_flags & V4L2_MBUS_VSYNC_ACTIVE_HIGH)
		val |= ESP_CAM_VSYNC_INV;

	regmap_update_bits(cam->regmap, ESP_CAM_CTRL1,
			   ESP_CAM_REC_DATA_BYTELEN | ESP_CAM_LINE_INT_NUM |
			   ESP_CAM_CLK_INV | ESP_CAM_VSYNC_FILTER_EN |
			   ESP_CAM_2BYTE_EN | ESP_CAM_DE_INV |
			   ESP_CAM_HSYNC_INV | ESP_CAM_VSYNC_INV |
			   ESP_CAM_VH_DE_MODE_EN | ESP_CAM_START, val);

	regmap_clear_bits(cam->regmap, ESP_CAM_RGB_YUV, ESP_CAM_CONV_ENABLE);
}

/*
 * The order of the vendor HAL: the two resets, then the start. The resets and
 * the update are bits that start an action: they are written whatever they
 * read as.
 */
static void esp_cam_hw_start(struct esp_cam *cam)
{
	regmap_write_bits(cam->regmap, ESP_CAM_CTRL1, ESP_CAM_RESET,
			  ESP_CAM_RESET);
	regmap_write_bits(cam->regmap, ESP_CAM_CTRL1, ESP_CAM_AFIFO_RESET,
			  ESP_CAM_AFIFO_RESET);
	regmap_write_bits(cam->regmap, ESP_CAM_CTRL, ESP_CAM_UPDATE_REG,
			  ESP_CAM_UPDATE_REG);
	regmap_write_bits(cam->regmap, ESP_CAM_CTRL1, ESP_CAM_START,
			  ESP_CAM_START);
}

static void esp_cam_hw_stop(struct esp_cam *cam)
{
	regmap_write_bits(cam->regmap, ESP_CAM_CTRL1, ESP_CAM_START, 0);
	regmap_write_bits(cam->regmap, ESP_CAM_CTRL, ESP_CAM_UPDATE_REG,
			  ESP_CAM_UPDATE_REG);
}

static irqreturn_t esp_cam_irq(int irq, void *data)
{
	struct esp_cam *cam = data;
	u32 status;

	/* The LCD has its own handler on the same interrupt. */
	regmap_read(cam->regmap, ESP_LCD_CAM_INT_ST, &status);
	status &= ESP_CAM_INT_ALL;
	if (!status)
		return IRQ_NONE;

	regmap_write(cam->regmap, ESP_LCD_CAM_INT_CLR, status);

	spin_lock(&cam->slock);

	if (status & ESP_CAM_INT_VSYNC) {
		cam->sequence++;
		cam->timestamp = ktime_get_ns();
	}

	/*
	 * The DMA did not take the data in time and some of it is lost: the
	 * frame is dropped when its transfer ends. The vendor driver does not
	 * handle this; start from the reset state to be on the safe side.
	 */
	if ((status & ESP_CAM_INT_OVERFLOW) && cam->streaming) {
		dev_warn_ratelimited(cam->dev, "overflow, frame dropped\n");
		cam->overflow_seq = cam->sequence + 1;
		esp_cam_hw_stop(cam);
		esp_cam_hw_start(cam);
	}

	spin_unlock(&cam->slock);

	return IRQ_HANDLED;
}

static void esp_cam_frame_done(void *data,
			       const struct dmaengine_result *result);

/*
 * Give a buffer to the DMA. It is filled, again and again, once the DMA is
 * done with the buffers given before it, and comes back when a later one
 * takes its place at the end of a frame. Called with cam->slock held.
 */
static int esp_cam_submit(struct esp_cam *cam, struct esp_cam_buffer *buf)
{
	struct dma_interleaved_template *xt = cam->xt;
	struct dma_async_tx_descriptor *desc;
	int ret;

	xt->dst_start = vb2_dma_contig_plane_dma_addr(&buf->vb.vb2_buf, 0);
	xt->dir = DMA_DEV_TO_MEM;
	xt->dst_inc = true;
	xt->numf = 1;
	xt->frame_size = 1;
	xt->sgl[0].size = cam->xfer_len;

	desc = dmaengine_prep_interleaved_dma(cam->chan, xt,
					      DMA_PREP_REPEAT |
					      DMA_PREP_LOAD_EOT |
					      DMA_PREP_INTERRUPT);
	if (!desc)
		return -ENOMEM;

	desc->callback_result = esp_cam_frame_done;
	desc->callback_param = buf;

	ret = dma_submit_error(dmaengine_submit(desc));
	if (ret)
		return ret;

	dma_async_issue_pending(cam->chan);

	return 0;
}

/*
 * The DMA has left a buffer for the next one. It holds a frame if the DMA got
 * as many bytes as a frame has between two vertical syncs. Anything else is
 * what came before the first sync, or a frame of another size or with data
 * lost: the buffer goes back to the DMA.
 */
static void esp_cam_frame_done(void *data,
			       const struct dmaengine_result *result)
{
	struct esp_cam_buffer *buf = data;
	struct vb2_buffer *vb = &buf->vb.vb2_buf;
	struct esp_cam *cam = vb2_get_drv_priv(vb->vb2_queue);
	enum vb2_buffer_state state = VB2_BUF_STATE_DONE;
	unsigned long flags;
	bool good;

	good = result->result == DMA_TRANS_NOERROR &&
	       cam->xfer_len - result->residue == cam->frame_len;

	spin_lock_irqsave(&cam->slock, flags);

	/* Stopping: the buffer is handed back with all the others. */
	if (!cam->streaming) {
		spin_unlock_irqrestore(&cam->slock, flags);
		return;
	}

	if (cam->overflow_seq == cam->sequence)
		good = false;

	if (!good) {
		if (!esp_cam_submit(cam, buf)) {
			spin_unlock_irqrestore(&cam->slock, flags);
			return;
		}

		state = VB2_BUF_STATE_ERROR;
	}

	list_del(&buf->list);
	/* The count includes the sync that ended this frame. */
	buf->vb.sequence = cam->sequence ? cam->sequence - 1 : 0;
	buf->vb.field = V4L2_FIELD_NONE;
	vb->timestamp = cam->timestamp;

	spin_unlock_irqrestore(&cam->slock, flags);

	/* What the cache holds of the buffer is older than the frame. */
	dma_sync_single_for_cpu(cam->dev,
				vb2_dma_contig_plane_dma_addr(vb, 0),
				cam->xfer_len, DMA_FROM_DEVICE);

	vb2_buffer_done(vb, state);
}

static void esp_cam_return_buffers(struct esp_cam *cam,
				   enum vb2_buffer_state state)
{
	struct esp_cam_buffer *buf, *tmp;
	LIST_HEAD(bufs);

	spin_lock_irq(&cam->slock);
	list_splice_init(&cam->bufs, &bufs);
	spin_unlock_irq(&cam->slock);

	list_for_each_entry_safe(buf, tmp, &bufs, list) {
		list_del(&buf->list);
		vb2_buffer_done(&buf->vb.vb2_buf, state);
	}
}

static int esp_cam_queue_setup(struct vb2_queue *q, unsigned int *nbuffers,
			       unsigned int *nplanes, unsigned int sizes[],
			       struct device *alloc_devs[])
{
	struct esp_cam *cam = vb2_get_drv_priv(q);

	if (*nplanes)
		return *nplanes != 1 || sizes[0] < cam->xfer_len ? -EINVAL : 0;

	*nplanes = 1;
	sizes[0] = cam->xfer_len;

	return 0;
}

static int esp_cam_buf_prepare(struct vb2_buffer *vb)
{
	struct esp_cam *cam = vb2_get_drv_priv(vb->vb2_queue);

	if (vb2_plane_size(vb, 0) < cam->xfer_len)
		return -EINVAL;

	vb2_set_plane_payload(vb, 0, cam->frame_len);

	return 0;
}

static void esp_cam_buf_queue(struct vb2_buffer *vb)
{
	struct esp_cam *cam = vb2_get_drv_priv(vb->vb2_queue);
	struct esp_cam_buffer *buf = to_esp_cam_buffer(vb);
	int ret = 0;

	/*
	 * Write back what the cache holds of the buffer, or it could be
	 * written over the frame later.
	 */
	dma_sync_single_for_device(cam->dev,
				   vb2_dma_contig_plane_dma_addr(vb, 0),
				   cam->xfer_len, DMA_FROM_DEVICE);

	spin_lock_irq(&cam->slock);
	if (cam->streaming)
		ret = esp_cam_submit(cam, buf);
	if (!ret)
		list_add_tail(&buf->list, &cam->bufs);
	spin_unlock_irq(&cam->slock);

	if (ret)
		vb2_buffer_done(vb, VB2_BUF_STATE_ERROR);
}

static int esp_cam_start_streaming(struct vb2_queue *q, unsigned int count)
{
	struct esp_cam *cam = vb2_get_drv_priv(q);
	struct esp_cam_buffer *buf;
	int ret;

	ret = clk_prepare_enable(cam->clk);
	if (ret)
		goto err_return;

	esp_cam_hw_init(cam);

	/*
	 * The sensor first, as it is the step that can fail. What is left of
	 * the frame it is sending when the controller starts is dropped.
	 */
	ret = v4l2_subdev_call(cam->sensor, video, s_stream, 1);
	if (ret && ret != -ENOIOCTLCMD)
		goto err_clk;

	regmap_write(cam->regmap, ESP_LCD_CAM_INT_CLR, ESP_CAM_INT_ALL);
	regmap_set_bits(cam->regmap, ESP_LCD_CAM_INT_ENA,
			ESP_CAM_INT_VSYNC | ESP_CAM_INT_OVERFLOW);

	/* The DMA has to be ready before the controller is started. */
	spin_lock_irq(&cam->slock);
	cam->sequence = 0;
	cam->overflow_seq = 0;
	list_for_each_entry(buf, &cam->bufs, list) {
		ret = esp_cam_submit(cam, buf);
		if (ret)
			break;
	}
	if (!ret) {
		cam->streaming = true;
		esp_cam_hw_start(cam);
	}
	spin_unlock_irq(&cam->slock);
	if (!ret)
		return 0;

	regmap_clear_bits(cam->regmap, ESP_LCD_CAM_INT_ENA, ESP_CAM_INT_ALL);
	dmaengine_terminate_sync(cam->chan);
	v4l2_subdev_call(cam->sensor, video, s_stream, 0);
err_clk:
	clk_disable_unprepare(cam->clk);
err_return:
	esp_cam_return_buffers(cam, VB2_BUF_STATE_QUEUED);

	return ret;
}

static void esp_cam_stop_streaming(struct vb2_queue *q)
{
	struct esp_cam *cam = vb2_get_drv_priv(q);

	v4l2_subdev_call(cam->sensor, video, s_stream, 0);

	regmap_clear_bits(cam->regmap, ESP_LCD_CAM_INT_ENA, ESP_CAM_INT_ALL);

	spin_lock_irq(&cam->slock);
	cam->streaming = false;
	esp_cam_hw_stop(cam);
	spin_unlock_irq(&cam->slock);

	/* No buffer comes back from the DMA after this. */
	dmaengine_terminate_sync(cam->chan);

	clk_disable_unprepare(cam->clk);

	esp_cam_return_buffers(cam, VB2_BUF_STATE_ERROR);
}

static const struct vb2_ops esp_cam_vb2_ops = {
	.queue_setup = esp_cam_queue_setup,
	.buf_prepare = esp_cam_buf_prepare,
	.buf_queue = esp_cam_buf_queue,
	.start_streaming = esp_cam_start_streaming,
	.stop_streaming = esp_cam_stop_streaming,
};

static const struct esp_cam_format *esp_cam_find_format(struct esp_cam *cam,
							u32 fourcc)
{
	unsigned int i;

	for_each_set_bit(i, &cam->formats, ARRAY_SIZE(esp_cam_formats))
		if (esp_cam_formats[i].fourcc == fourcc)
			return &esp_cam_formats[i];

	return &esp_cam_formats[__ffs(cam->formats)];
}

static const struct esp_cam_format *esp_cam_find_code(struct esp_cam *cam,
						      u32 code)
{
	unsigned int i;

	for_each_set_bit(i, &cam->formats, ARRAY_SIZE(esp_cam_formats))
		if (esp_cam_formats[i].code == code)
			return &esp_cam_formats[i];

	return NULL;
}

/*
 * Ask the sensor for the closest it has to a format, or set it. The sensor
 * decides the size: the controller takes whatever comes.
 */
static int esp_cam_try_format(struct esp_cam *cam, struct v4l2_pix_format *pix,
			      const struct esp_cam_format **fmtp, bool set)
{
	const struct esp_cam_format *fmt;
	struct v4l2_subdev_format format = {
		.which = set ? V4L2_SUBDEV_FORMAT_ACTIVE :
			       V4L2_SUBDEV_FORMAT_TRY,
		.pad = cam->sensor_pad,
	};
	int ret;

	fmt = esp_cam_find_format(cam, pix->pixelformat);

	v4l2_fill_mbus_format(&format.format, pix, fmt->code);
	format.format.field = V4L2_FIELD_NONE;

	if (set)
		ret = v4l2_subdev_call_state_active(cam->sensor, pad, set_fmt,
						    &format);
	else
		ret = v4l2_subdev_call_state_try(cam->sensor, pad, set_fmt,
						 &format);
	if (ret)
		return ret;

	/* The sensor may not have the format in every size. */
	fmt = esp_cam_find_code(cam, format.format.code);
	if (!fmt)
		return -EINVAL;

	v4l2_fill_pix_format(pix, &format.format);
	pix->pixelformat = fmt->fourcc;
	pix->field = V4L2_FIELD_NONE;
	pix->bytesperline = pix->width * fmt->bpp;
	pix->sizeimage = ALIGN(pix->bytesperline * pix->height,
			       ESP_CAM_BURST) + ESP_CAM_BURST;

	if (fmtp)
		*fmtp = fmt;

	return 0;
}

static int esp_cam_set_format(struct esp_cam *cam, struct v4l2_pix_format *pix)
{
	const struct esp_cam_format *fmt;
	int ret;

	ret = esp_cam_try_format(cam, pix, &fmt, true);
	if (ret)
		return ret;

	cam->pix = *pix;
	cam->fmt = fmt;
	cam->xfer_len = pix->sizeimage;
	cam->frame_len = pix->bytesperline * pix->height;

	return 0;
}

static int esp_cam_querycap(struct file *file, void *priv,
			    struct v4l2_capability *cap)
{
	strscpy(cap->driver, "esp32s31-cam", sizeof(cap->driver));
	strscpy(cap->card, "ESP32-S31 camera interface", sizeof(cap->card));

	return 0;
}

static int esp_cam_enum_fmt(struct file *file, void *priv,
			    struct v4l2_fmtdesc *f)
{
	struct esp_cam *cam = video_drvdata(file);
	unsigned int i, n = 0;

	for_each_set_bit(i, &cam->formats, ARRAY_SIZE(esp_cam_formats)) {
		if (n++ == f->index) {
			f->pixelformat = esp_cam_formats[i].fourcc;
			return 0;
		}
	}

	return -EINVAL;
}

static int esp_cam_g_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct esp_cam *cam = video_drvdata(file);

	f->fmt.pix = cam->pix;

	return 0;
}

static int esp_cam_try_fmt(struct file *file, void *priv,
			   struct v4l2_format *f)
{
	struct esp_cam *cam = video_drvdata(file);

	return esp_cam_try_format(cam, &f->fmt.pix, NULL, false);
}

static int esp_cam_s_fmt(struct file *file, void *priv, struct v4l2_format *f)
{
	struct esp_cam *cam = video_drvdata(file);

	if (vb2_is_busy(&cam->queue))
		return -EBUSY;

	return esp_cam_set_format(cam, &f->fmt.pix);
}

static int esp_cam_enum_input(struct file *file, void *priv,
			      struct v4l2_input *i)
{
	if (i->index)
		return -EINVAL;

	i->type = V4L2_INPUT_TYPE_CAMERA;
	strscpy(i->name, "Camera", sizeof(i->name));

	return 0;
}

static int esp_cam_g_input(struct file *file, void *priv, unsigned int *i)
{
	*i = 0;

	return 0;
}

static int esp_cam_s_input(struct file *file, void *priv, unsigned int i)
{
	return i ? -EINVAL : 0;
}

static int esp_cam_enum_framesizes(struct file *file, void *priv,
				   struct v4l2_frmsizeenum *fsize)
{
	struct esp_cam *cam = video_drvdata(file);
	const struct esp_cam_format *fmt;
	struct v4l2_subdev_frame_size_enum fse = {
		.index = fsize->index,
		.pad = cam->sensor_pad,
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
	};
	int ret;

	fmt = esp_cam_find_format(cam, fsize->pixel_format);
	if (fmt->fourcc != fsize->pixel_format)
		return -EINVAL;

	fse.code = fmt->code;

	ret = v4l2_subdev_call_state_active(cam->sensor, pad, enum_frame_size,
					    &fse);
	if (ret)
		return ret;

	fsize->type = V4L2_FRMSIZE_TYPE_DISCRETE;
	fsize->discrete.width = fse.max_width;
	fsize->discrete.height = fse.max_height;

	return 0;
}

static int esp_cam_enum_frameintervals(struct file *file, void *priv,
				       struct v4l2_frmivalenum *fival)
{
	struct esp_cam *cam = video_drvdata(file);
	const struct esp_cam_format *fmt;
	struct v4l2_subdev_frame_interval_enum fie = {
		.index = fival->index,
		.pad = cam->sensor_pad,
		.width = fival->width,
		.height = fival->height,
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
	};
	int ret;

	fmt = esp_cam_find_format(cam, fival->pixel_format);
	if (fmt->fourcc != fival->pixel_format)
		return -EINVAL;

	fie.code = fmt->code;

	ret = v4l2_subdev_call_state_active(cam->sensor, pad,
					    enum_frame_interval, &fie);
	if (ret)
		return ret;

	fival->type = V4L2_FRMIVAL_TYPE_DISCRETE;
	fival->discrete = fie.interval;

	return 0;
}

static int esp_cam_g_parm(struct file *file, void *priv,
			  struct v4l2_streamparm *a)
{
	struct esp_cam *cam = video_drvdata(file);

	return v4l2_g_parm_cap(video_devdata(file), cam->sensor, a);
}

static int esp_cam_s_parm(struct file *file, void *priv,
			  struct v4l2_streamparm *a)
{
	struct esp_cam *cam = video_drvdata(file);

	return v4l2_s_parm_cap(video_devdata(file), cam->sensor, a);
}

static const struct v4l2_ioctl_ops esp_cam_ioctl_ops = {
	.vidioc_querycap = esp_cam_querycap,

	.vidioc_enum_fmt_vid_cap = esp_cam_enum_fmt,
	.vidioc_g_fmt_vid_cap = esp_cam_g_fmt,
	.vidioc_try_fmt_vid_cap = esp_cam_try_fmt,
	.vidioc_s_fmt_vid_cap = esp_cam_s_fmt,

	.vidioc_enum_input = esp_cam_enum_input,
	.vidioc_g_input = esp_cam_g_input,
	.vidioc_s_input = esp_cam_s_input,

	.vidioc_enum_framesizes = esp_cam_enum_framesizes,
	.vidioc_enum_frameintervals = esp_cam_enum_frameintervals,
	.vidioc_g_parm = esp_cam_g_parm,
	.vidioc_s_parm = esp_cam_s_parm,

	.vidioc_reqbufs = vb2_ioctl_reqbufs,
	.vidioc_create_bufs = vb2_ioctl_create_bufs,
	.vidioc_querybuf = vb2_ioctl_querybuf,
	.vidioc_qbuf = vb2_ioctl_qbuf,
	.vidioc_dqbuf = vb2_ioctl_dqbuf,
	.vidioc_expbuf = vb2_ioctl_expbuf,
	.vidioc_prepare_buf = vb2_ioctl_prepare_buf,
	.vidioc_streamon = vb2_ioctl_streamon,
	.vidioc_streamoff = vb2_ioctl_streamoff,

	.vidioc_subscribe_event = v4l2_ctrl_subscribe_event,
	.vidioc_unsubscribe_event = v4l2_event_unsubscribe,
};

static const struct v4l2_file_operations esp_cam_fops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = video_ioctl2,
	.open = v4l2_fh_open,
	.release = vb2_fop_release,
	.poll = vb2_fop_poll,
	.mmap = vb2_fop_mmap,
};

static int esp_cam_notify_bound(struct v4l2_async_notifier *notifier,
				struct v4l2_subdev *sd,
				struct v4l2_async_connection *asc)
{
	struct esp_cam *cam = container_of(notifier, struct esp_cam, notifier);
	int pad;

	pad = media_entity_get_fwnode_pad(&sd->entity, sd->fwnode,
					  MEDIA_PAD_FL_SOURCE);

	cam->sensor = sd;
	cam->sensor_pad = pad < 0 ? 0 : pad;

	return 0;
}

static void esp_cam_notify_unbind(struct v4l2_async_notifier *notifier,
				  struct v4l2_subdev *sd,
				  struct v4l2_async_connection *asc)
{
	struct esp_cam *cam = container_of(notifier, struct esp_cam, notifier);

	/* Stops the capture, if it is running. */
	if (video_is_registered(&cam->vdev))
		vb2_video_unregister_device(&cam->vdev);
}

/* The formats the sensor has and the controller can pass on. */
static void esp_cam_find_formats(struct esp_cam *cam)
{
	struct v4l2_subdev_mbus_code_enum code = {
		.pad = cam->sensor_pad,
		.which = V4L2_SUBDEV_FORMAT_ACTIVE,
	};
	unsigned int i;

	cam->formats = 0;

	while (!v4l2_subdev_call_state_active(cam->sensor, pad, enum_mbus_code,
					      &code)) {
		for (i = 0; i < ARRAY_SIZE(esp_cam_formats); i++)
			if (esp_cam_formats[i].code == code.code)
				cam->formats |= BIT(i);

		code.index++;
	}
}

static int esp_cam_notify_complete(struct v4l2_async_notifier *notifier)
{
	struct esp_cam *cam = container_of(notifier, struct esp_cam, notifier);
	struct v4l2_pix_format pix = {
		.width = ESP_CAM_DEF_WIDTH,
		.height = ESP_CAM_DEF_HEIGHT,
	};
	int ret;

	/*
	 * The video device and its queue are made once. A sensor that comes
	 * back after it went away needs the controller to be bound again.
	 */
	if (cam->registered)
		return -EBUSY;

	esp_cam_find_formats(cam);
	if (!cam->formats) {
		dev_err(cam->dev, "no format of the sensor is supported\n");
		return -EINVAL;
	}

	ret = esp_cam_set_format(cam, &pix);
	if (ret) {
		dev_err(cam->dev, "failed to set the default format: %d\n",
			ret);
		return ret;
	}

	cam->vdev.ctrl_handler = cam->sensor->ctrl_handler;

	ret = video_register_device(&cam->vdev, VFL_TYPE_VIDEO, -1);
	if (ret) {
		dev_err(cam->dev, "failed to register the video device: %d\n",
			ret);
		return ret;
	}

	cam->registered = true;

	ret = media_create_pad_link(&cam->sensor->entity, cam->sensor_pad,
				    &cam->vdev.entity, 0,
				    MEDIA_LNK_FL_ENABLED |
				    MEDIA_LNK_FL_IMMUTABLE);
	if (ret)
		dev_err(cam->dev, "failed to link the sensor: %d\n", ret);

	return ret;
}

static const struct v4l2_async_notifier_operations esp_cam_notifier_ops = {
	.bound = esp_cam_notify_bound,
	.unbind = esp_cam_notify_unbind,
	.complete = esp_cam_notify_complete,
};

static int esp_cam_parse_endpoint(struct esp_cam *cam)
{
	struct v4l2_fwnode_endpoint vep = { .bus_type = V4L2_MBUS_PARALLEL };
	struct v4l2_async_connection *asc;
	struct fwnode_handle *ep;
	int ret;

	ep = fwnode_graph_get_endpoint_by_id(dev_fwnode(cam->dev),
					     ESP_CAM_PORT, 0, 0);
	if (!ep)
		return -ENODEV;

	ret = v4l2_fwnode_endpoint_parse(ep, &vep);
	if (ret) {
		dev_err(cam->dev, "failed to parse the endpoint: %d\n", ret);
		goto out;
	}

	if (vep.bus.parallel.bus_width != 8) {
		dev_err(cam->dev, "only an 8 bit bus is supported\n");
		ret = -EINVAL;
		goto out;
	}

	cam->bus_flags = vep.bus.parallel.flags;

	asc = v4l2_async_nf_add_fwnode_remote(&cam->notifier, ep,
					      struct v4l2_async_connection);
	if (IS_ERR(asc))
		ret = PTR_ERR(asc);

out:
	fwnode_handle_put(ep);

	return ret;
}

static void esp_cam_release(struct v4l2_device *v4l2_dev)
{
	struct esp_cam *cam = container_of(v4l2_dev, struct esp_cam, v4l2_dev);

	media_entity_cleanup(&cam->vdev.entity);
	media_device_cleanup(&cam->mdev);
	mutex_destroy(&cam->lock);
	kfree(cam->xt);
	kfree(cam);
}

static void esp_cam_reserved_mem_release(void *data)
{
	of_reserved_mem_device_release(data);
}

static int esp_cam_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct video_device *vdev;
	struct device_node *pool;
	struct vb2_queue *q;
	struct esp_cam *cam;
	int ret;

	/*
	 * The node is the one of the controller, which the MFD driver is bound
	 * to: take it for the clock, the DMA channel, the interrupt, the
	 * sensor and the way this device does DMA.
	 */
	device_set_of_node_from_dev(dev, dev->parent);

	ret = of_dma_configure(dev, dev->of_node, true);
	if (ret)
		return ret;

	/*
	 * The buffers come from a region of their own. One that is disabled
	 * would be taken for none, and the default one is far too small.
	 */
	ret = of_property_match_string(dev->of_node, "memory-region-names",
				       "camera");
	pool = of_parse_phandle(dev->of_node, "memory-region",
				ret < 0 ? 0 : ret);
	if (ret < 0 || !pool || !of_device_is_available(pool))
		ret = -ENODEV;
	else
		ret = of_reserved_mem_device_init_by_name(dev, dev->of_node,
							  "camera");
	of_node_put(pool);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to get the buffer memory\n");

	ret = devm_add_action_or_reset(dev, esp_cam_reserved_mem_release, dev);
	if (ret)
		return ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	/* Freed when the last user of the video device is gone. */
	cam = kzalloc(sizeof(*cam), GFP_KERNEL);
	if (!cam)
		return -ENOMEM;

	cam->xt = kzalloc(struct_size(cam->xt, sgl, 1), GFP_KERNEL);
	if (!cam->xt) {
		kfree(cam);
		return -ENOMEM;
	}

	cam->dev = dev;
	mutex_init(&cam->lock);
	spin_lock_init(&cam->slock);
	INIT_LIST_HEAD(&cam->bufs);

	/* The sensor may use it to start streaming: it is not optional. */
	cam->mdev.dev = dev;
	strscpy(cam->mdev.model, "esp32s31-cam", sizeof(cam->mdev.model));
	media_device_init(&cam->mdev);

	cam->v4l2_dev.mdev = &cam->mdev;
	cam->v4l2_dev.release = esp_cam_release;
	ret = v4l2_device_register(dev, &cam->v4l2_dev);
	if (ret) {
		esp_cam_release(&cam->v4l2_dev);
		return ret;
	}

	platform_set_drvdata(pdev, cam);

	cam->regmap = dev_get_regmap(dev->parent, NULL);
	if (!cam->regmap) {
		ret = -ENODEV;
		goto err_put;
	}

	cam->clk = devm_clk_get(dev, "cam");
	if (IS_ERR(cam->clk)) {
		ret = dev_err_probe(dev, PTR_ERR(cam->clk),
				    "failed to get the camera clock\n");
		goto err_put;
	}

	cam->chan = devm_dma_request_chan(dev, "rx");
	if (IS_ERR(cam->chan)) {
		ret = dev_err_probe(dev, PTR_ERR(cam->chan),
				    "failed to get the DMA channel\n");
		goto err_put;
	}

	cam->irq = platform_get_irq(pdev, 0);
	if (cam->irq < 0) {
		ret = cam->irq;
		goto err_put;
	}

	q = &cam->queue;
	q->type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
	q->io_modes = VB2_MMAP;
	q->lock = &cam->lock;
	q->drv_priv = cam;
	q->buf_struct_size = sizeof(struct esp_cam_buffer);
	q->ops = &esp_cam_vb2_ops;
	q->mem_ops = &vb2_dma_contig_memops;
	q->timestamp_flags = V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
	/* One buffer in the DMA, and one to take its place. */
	q->min_queued_buffers = 1;
	q->min_reqbufs_allocation = 2;
	q->dev = dev;

	ret = vb2_queue_init(q);
	if (ret)
		goto err_put;

	vdev = &cam->vdev;
	strscpy(vdev->name, "esp32s31-cam", sizeof(vdev->name));
	vdev->fops = &esp_cam_fops;
	vdev->ioctl_ops = &esp_cam_ioctl_ops;
	vdev->release = video_device_release_empty;
	vdev->v4l2_dev = &cam->v4l2_dev;
	vdev->queue = q;
	vdev->lock = &cam->lock;
	vdev->device_caps = V4L2_CAP_VIDEO_CAPTURE | V4L2_CAP_STREAMING;
	video_set_drvdata(vdev, cam);

	cam->pad.flags = MEDIA_PAD_FL_SINK;
	vdev->entity.function = MEDIA_ENT_F_IO_V4L;
	ret = media_entity_pads_init(&vdev->entity, 1, &cam->pad);
	if (ret)
		goto err_put;

	v4l2_async_nf_init(&cam->notifier, &cam->v4l2_dev);
	cam->notifier.ops = &esp_cam_notifier_ops;

	ret = esp_cam_parse_endpoint(cam);
	if (ret)
		goto err_cleanup;

	/*
	 * The interrupt is shared with the LCD and comes whenever that one
	 * does: it has to go before the driver data does.
	 */
	ret = request_irq(cam->irq, esp_cam_irq, IRQF_SHARED, dev_name(dev),
			  cam);
	if (ret) {
		dev_err_probe(dev, ret, "failed to request the IRQ\n");
		goto err_cleanup;
	}

	ret = media_device_register(&cam->mdev);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register the media device\n");
		goto err_irq;
	}

	ret = v4l2_async_nf_register(&cam->notifier);
	if (ret) {
		dev_err_probe(dev, ret, "failed to register the notifier\n");
		goto err_media;
	}

	return 0;

err_media:
	media_device_unregister(&cam->mdev);
err_irq:
	free_irq(cam->irq, cam);
err_cleanup:
	v4l2_async_nf_cleanup(&cam->notifier);
err_put:
	v4l2_device_unregister(&cam->v4l2_dev);
	v4l2_device_put(&cam->v4l2_dev);

	return ret;
}

static void esp_cam_remove(struct platform_device *pdev)
{
	struct esp_cam *cam = platform_get_drvdata(pdev);

	/* Unbinds the sensor, which takes the video device away. */
	v4l2_async_nf_unregister(&cam->notifier);
	v4l2_async_nf_cleanup(&cam->notifier);
	free_irq(cam->irq, cam);
	media_device_unregister(&cam->mdev);
	v4l2_device_unregister(&cam->v4l2_dev);
	v4l2_device_put(&cam->v4l2_dev);
}

static struct platform_driver esp_cam_driver = {
	.probe = esp_cam_probe,
	.remove = esp_cam_remove,
	.driver = {
		.name = "esp32s31-cam",
		/* Buffers that are still mapped would outlive their memory. */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(esp_cam_driver);

MODULE_AUTHOR("Giulio Benetti <giulio.benetti@benettiengineering.com>");
MODULE_DESCRIPTION("Espressif ESP32-S31 parallel camera interface driver");
MODULE_LICENSE("GPL");
MODULE_ALIAS("platform:esp32s31-cam");
