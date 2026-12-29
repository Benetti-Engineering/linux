/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Allwinner H616 deinterlace driver
 *
 * Register layout based on the Allwinner DI300 driver,
 * Copyright (c) 2007-2018 Allwinnertech Co., Ltd.
 */

#ifndef _SUN50I_H616_DI_H_
#define _SUN50I_H616_DI_H_

#include <linux/bits.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#include <media/v4l2-device.h>
#include <media/v4l2-mem2mem.h>
#include <media/videobuf2-v4l2.h>

#define DI_NAME				"sun50i-h616-di"

#define DI_RESET			0x000
#define DI_RESET_RESET				BIT(31)
#define DI_START			0x010
#define DI_START_START				BIT(0)
#define DI_INT_CTRL			0x014
#define DI_INT_CTRL_FINISH_EN			BIT(0)
#define DI_STATUS			0x018
#define DI_STATUS_FINISH			BIT(0)
#define DI_FUNC_EN			0x020
#define DI_FUNC_EN_DIT				BIT(0)
#define DI_FUNC_EN_MD				BIT(1)
#define DI_DMA_CTRL			0x024
#define DI_DMA_CTRL_IN2_EN			BIT(0)
#define DI_DMA_CTRL_IN1_EN			BIT(4)
#define DI_DMA_CTRL_IN0_EN			BIT(8)
#define DI_DMA_CTRL_FLAG_IN_EN			BIT(12)
#define DI_DMA_CTRL_OUT0_EN			BIT(16)
#define DI_DMA_CTRL_OUT1_EN			BIT(20)
#define DI_DMA_CTRL_FLAG_OUT_EN			BIT(28)
#define DI_DMA_CTRL_MCLK_GATE			BIT(31)
#define DI_SIZE				0x030
#define DI_SIZE_WH(w, h)			(((h) - 1) << 16 | ((w) - 1))
#define DI_FMT				0x034
#define DI_FMT_YUV420SP				1
#define DI_FMT_IN0(x)				((x) << 0)
#define DI_FMT_IN1(x)				((x) << 4)
#define DI_FMT_IN2(x)				((x) << 8)
#define DI_FMT_OUT(x)				((x) << 16)
#define DI_FMT_VU				BIT(28)
#define DI_FIELD_ORDER			0x038
#define DI_FIELD_ORDER_BFF			BIT(0)
/* bits 15-0: input frame 0, bits 31-16: input frame 1 */
#define DI_IN01_PITCH(plane)		(0x040 + (plane) * 4)
#define DI_IN2_PITCH(plane)		(0x050 + (plane) * 4)
#define DI_OUT_PITCH(plane)		(0x070 + (plane) * 4)
#define DI_FLAG_PITCH			0x080
#define DI_IN_ADDR(frame, bottom)	(0x090 + (frame) * 0x20 + (bottom) * 0x10)
#define DI_OUT_ADDR(frame)		(0x100 + (frame) * 0x10)
/* offsets from DI_IN_ADDR() and DI_OUT_ADDR() */
#define DI_ADDR_LOW(plane)			((plane) * 4)
#define DI_ADDR_HIGH				0xc
#define DI_FLAG_IN_ADDR			0x120
#define DI_FLAG_OUT_ADDR		0x124
#define DI_FLAG_ADDR_HIGH		0x128

/* motion detection */
#define DI_MD_PARA			0x180
#define DI_MD_CROP_H			0x190
#define DI_MD_CROP_V			0x194

/* deinterlace */
#define DI_DIT_SETTING			0x1a0
#define DI_DIT_SETTING_LUMA_MOTION		BIT(0)
#define DI_DIT_SETTING_LUMA_BLEND		BIT(4)
#define DI_DIT_SETTING_DIAG_INTP		BIT(5)
#define DI_DIT_SETTING_ELA_WIN			BIT(8)
#define DI_DIT_SETTING_WEAVE_WIN		BIT(9)
#define DI_DIT_SETTING_BLEND_WIN		BIT(10)
#define DI_DIT_SETTING_CHROMA_MOTION		BIT(16)
#define DI_DIT_SETTING_CHROMA_BLEND		BIT(20)
#define DI_DIT_SETTING_ONE_FRAME		BIT(24)
#define DI_DIT_CHROMA_PARA0		0x1a4
#define DI_DIT_CHROMA_PARA1		0x1a8
#define DI_DIT_INTRA_INTP		0x1b0
#define DI_DIT_INTER_INTP		0x1b4
#define DI_DIT_CROP_H			0x1c0
#define DI_DIT_CROP_V			0x1c4
#define DI_DIT_WIN_H			0x1c8
#define DI_DIT_WIN_V			0x1cc

#define DI_CROP(size)				(((size) - 1) << 16)

#define DI_MIN_SIZE			64U
#define DI_MAX_SIZE			2048U
#define DI_SIZE_ALIGN			4
#define DI_STRIDE_ALIGN			16
/* twice the line stride has to fit in a 16-bit field */
#define DI_MAX_STRIDE			32752U
#define DI_FLAG_STRIDE_ALIGN		32

#define DI_MOD_CLK_RATE			300000000
#define DI_TIMEOUT_MS			200

/*
 * Input frames, oldest first. This matches the order of the hardware inputs.
 * The hardware produces the second field of DI_FRAME_PREV and the first field
 * of DI_FRAME_CUR. DI_FRAME_NEXT is only used to detect motion.
 */
enum di_frame {
	DI_FRAME_PREV,
	DI_FRAME_CUR,
	DI_FRAME_NEXT,
	DI_NUM_FRAMES,
};

struct di_dev {
	struct v4l2_device	v4l2_dev;
	struct video_device	vfd;
	struct device		*dev;
	struct v4l2_m2m_dev	*m2m_dev;

	/* device file mutex */
	struct mutex		dev_mutex;
	struct delayed_work	watchdog;

	void __iomem		*base;

	struct clk		*bus_clk;
	struct clk		*mod_clk;
	struct clk		*ram_clk;
	struct reset_control	*rstc;
};

struct di_ctx {
	struct v4l2_fh		fh;
	struct di_dev		*dev;

	struct v4l2_pix_format	src_fmt;
	struct v4l2_pix_format	dst_fmt;

	/* source buffers held by the driver */
	struct vb2_v4l2_buffer	*src[DI_NUM_FRAMES];
	/* destination buffers of the running job */
	struct vb2_v4l2_buffer	*dst[2];

	/* motion flags, read from one buffer and written to the other */
	void			*flag_buf[2];
	dma_addr_t		flag_dma[2];
	u32			flag_stride;
	u32			flag_size;
	unsigned int		flag_in;

	u32			src_sequence;
	u32			dst_sequence;
};

#endif
