// SPDX-License-Identifier: GPL-2.0
/*
 * Hantro VPU codec driver
 *
 * H.264 encoder for the Rockchip VEPU2, a Hantro H1 with another register
 * layout.
 *
 * Copyright (C) 2018 Rockchip Electronics Co., Ltd.
 * Copyright (C) 2026 Giulio Benetti <giulio.benetti@benettiengineering.com>
 *
 * The register sequence and the QP-indexed tables come from the Bootlin
 * Hantro H.264 encoder and from the Rockchip MPP library.
 */

#include <linux/align.h>
#include <linux/minmax.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <media/v4l2-h264-enc.h>
#include <media/v4l2-h264-enc-rbsp.h>
#include <media/v4l2-mem2mem.h>

#include "hantro.h"
#include "hantro_hw.h"
#include "hantro_v4l2.h"
#include "rockchip_vpu2_regs.h"

#define VEPU2_H264_QP_COUNT		52
#define VEPU2_H264_DMV_COUNT		128

/* The hardware writes frame_num with 16 bits in the slice header. */
#define VEPU2_H264_LOG2_MAX_FRAME_NUM	16
#define VEPU2_H264_IDR_PIC_ID_MAX	15

/* Like the MPP library, only use quarter-pel MVs up to this picture size. */
#define VEPU2_H264_QPEL_MBS_MAX		3600

/*
 * CABAC context states: for each QP, the 460 contexts of the I slices then
 * those of the P slices, each padded to 464 bytes. One table is needed per
 * cabac_init_idc value.
 */
#define VEPU2_H264_CABAC_STRIDE		464
#define VEPU2_H264_CABAC_IDC_COUNT	3
#define VEPU2_H264_CABAC_TABLE_SIZE \
	(VEPU2_H264_QP_COUNT * 2 * VEPU2_H264_CABAC_STRIDE)

static const u8 h264_pred_mode_favor[VEPU2_H264_QP_COUNT] = {
	7, 7, 8, 8, 9, 9, 10, 10, 11, 12, 12, 13, 14, 15, 16, 17, 18,
	19, 20, 21, 22, 24, 25, 27, 29, 30, 32, 34, 36, 38, 41, 43, 46,
	49, 51, 55, 58, 61, 65, 69, 73, 78, 82, 87, 93, 98, 104, 110,
	117, 124, 132, 140
};

/* sqrt(2^((qp-12)/3))*8 */
static const u16 h264_diff_mv_penalty[VEPU2_H264_QP_COUNT] = {
	2, 2, 3, 3, 3, 4, 4, 4, 5, 6,
	6, 7, 8, 9, 10, 11, 13, 14, 16, 18,
	20, 23, 26, 29, 32, 36, 40, 45, 51, 57,
	64, 72, 81, 91, 102, 114, 128, 144, 161, 181,
	203, 228, 256, 287, 323, 362, 406, 456, 512, 575,
	645, 724
};

/* 31*sqrt(2^((qp-12)/3))/4 */
static const u16 h264_diff_mv_penalty4p[VEPU2_H264_QP_COUNT] = {
	2, 2, 2, 3, 3, 3, 4, 4, 5, 5,
	6, 7, 8, 9, 10, 11, 12, 14, 16, 17,
	20, 22, 25, 28, 31, 35, 39, 44, 49, 55,
	62, 70, 78, 88, 98, 110, 124, 139, 156, 175,
	197, 221, 248, 278, 312, 351, 394, 442, 496, 557,
	625, 701
};

static const u16 h264_intra16_favor[VEPU2_H264_QP_COUNT] = {
	24, 24, 24, 26, 27, 30, 32, 35, 39, 43, 48, 53, 58, 64, 71, 78,
	85, 93, 102, 111, 121, 131, 142, 154, 167, 180, 195, 211, 229,
	248, 271, 296, 326, 361, 404, 457, 523, 607, 714, 852, 1034,
	1272, 1588, 2008, 2568, 3318, 4323, 5672, 7486, 9928, 13216,
	17648
};

static const u16 h264_inter_favor[VEPU2_H264_QP_COUNT] = {
	40, 40, 41, 42, 43, 44, 45, 48, 51, 53, 55, 60, 62, 67, 69, 72,
	78, 84, 90, 96, 110, 120, 135, 152, 170, 189, 210, 235, 265,
	297, 335, 376, 420, 470, 522, 572, 620, 670, 724, 770, 820,
	867, 915, 970, 1020, 1076, 1132, 1180, 1230, 1275, 1320, 1370
};

static const u8 h264_skip_sad_penalty[VEPU2_H264_QP_COUNT] = {
	255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 233, 205, 182, 163,
	146, 132, 120, 109, 100,  92,  84,  78,  71,  66,  61,  56,  52,  48,
	44,  41,  38,  35,  32,  30,  27,  25,  23,  21,  19,  17,  15,  14,
	12,  11,   9,   8,   7,   5,   4,   3,   2,   1
};

static int
rockchip_vpu2_h264_enc_state_constrain(struct v4l2_h264_enc *enc,
				       struct v4l2_h264_enc_state *state)
{
	struct v4l2_ctrl_h264_sps *sps = &state->sps;
	struct v4l2_ctrl_h264_pps *pps = &state->pps;
	struct v4l2_ctrl_h264_encode_params *encode = &state->encode;

	/* SPS */

	if (V4L2_H264_SPS_HAS_CHROMA_FORMAT(sps)) {
		sps->chroma_format_idc = 1;
		sps->flags &= ~V4L2_H264_SPS_FLAG_SEPARATE_COLOUR_PLANE;
		sps->bit_depth_luma_minus8 = 0;
		sps->bit_depth_chroma_minus8 = 0;
		sps->flags &= ~V4L2_H264_SPS_FLAG_QPPRIME_Y_ZERO_TRANSFORM_BYPASS;
	}

	/* The hardware searches a single reference frame. */
	if (sps->max_num_ref_frames > 1)
		sps->max_num_ref_frames = 1;

	sps->flags |= V4L2_H264_SPS_FLAG_FRAME_MBS_ONLY |
		      V4L2_H264_SPS_FLAG_DIRECT_8X8_INFERENCE;
	sps->flags &= ~V4L2_H264_SPS_FLAG_MB_ADAPTIVE_FRAME_FIELD;

	/*
	 * The hardware writes the slice header: frame_num always takes 16 bits
	 * and there is no pic_order_cnt_lsb, so the POC has to follow from
	 * frame_num.
	 */
	sps->log2_max_frame_num_minus4 = VEPU2_H264_LOG2_MAX_FRAME_NUM - 4;
	sps->pic_order_cnt_type = 2;
	sps->log2_max_pic_order_cnt_lsb_minus4 = 0;

	/* PPS */

	pps->num_ref_idx_l0_default_active_minus1 = 0;
	pps->num_ref_idx_l1_default_active_minus1 = 0;

	/* The slice header always has the deblocking filter fields. */
	if (!(pps->flags &
	      V4L2_H264_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT)) {
		pps->flags |=
			V4L2_H264_PPS_FLAG_DEBLOCKING_FILTER_CONTROL_PRESENT;
		encode->disable_deblocking_filter_idc = 0;
		encode->slice_alpha_c0_offset_div2 = 0;
		encode->slice_beta_offset_div2 = 0;
	}

	/* Only the High profile and above have the 8x8 transform. */
	if (!V4L2_H264_SPS_HAS_CHROMA_FORMAT(sps))
		pps->flags &= ~V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE;

	/* Encode */

	/*
	 * Intra pictures are always coded as IDR. Turning another I picture
	 * into an IDR would reset frame_num behind the back of userspace.
	 */
	if (encode->slice_type == V4L2_H264_SLICE_TYPE_I) {
		if (!(encode->flags & V4L2_H264_ENCODE_FLAG_IDR_PIC) ||
		    encode->frame_num)
			return -EINVAL;

		encode->idr_pic_id &= VEPU2_H264_IDR_PIC_ID_MAX;
	}

	/* All the pictures are coded as short-term references. */
	if (!encode->nal_ref_idc)
		encode->nal_ref_idc = 1;

	encode->flags &= ~(V4L2_H264_ENCODE_FLAG_LONG_TERM_REFERENCE |
			   V4L2_H264_ENCODE_FLAG_NUM_REF_IDX_ACTIVE_OVERRIDE);
	encode->num_ref_idx_l0_active_minus1 = 0;
	encode->num_ref_idx_l1_active_minus1 = 0;

	if (encode->cabac_init_idc >= VEPU2_H264_CABAC_IDC_COUNT)
		encode->cabac_init_idc = 0;

	/* Not filtering slice edges is the same as filtering with one slice. */
	if (encode->disable_deblocking_filter_idc > 1)
		encode->disable_deblocking_filter_idc = 0;

	return 0;
}

static size_t rockchip_vpu2_h264_enc_luma_size(struct hantro_ctx *ctx)
{
	return MB_WIDTH(ctx->src_fmt.width) * MB_DIM *
	       MB_HEIGHT(ctx->src_fmt.height) * MB_DIM;
}

static int
rockchip_vpu2_h264_enc_rec_buffer_alloc(struct v4l2_h264_enc *enc,
					struct v4l2_h264_enc_rec_buffer *buffer)
{
	struct hantro_ctx *ctx = enc->private_data;
	struct hantro_aux_buf *rec_buf;

	rec_buf = kzalloc_obj(*rec_buf);
	if (!rec_buf)
		return -ENOMEM;

	/*
	 * 4:2:0 picture with the chroma plane right after the luma plane. The
	 * motion search can read past the end of the planes, so keep them in
	 * one buffer and add one row of macroblocks: the IOMMU would fault
	 * otherwise.
	 */
	rec_buf->size = rockchip_vpu2_h264_enc_luma_size(ctx) * 3 / 2 +
			MB_WIDTH(ctx->src_fmt.width) * MB_DIM * MB_DIM;
	rec_buf->cpu = dma_alloc_coherent(ctx->dev->dev, rec_buf->size,
					  &rec_buf->dma, GFP_KERNEL);
	if (!rec_buf->cpu) {
		kfree(rec_buf);
		return -ENOMEM;
	}

	buffer->private_data = rec_buf;

	return 0;
}

static int
rockchip_vpu2_h264_enc_rec_buffer_free(struct v4l2_h264_enc *enc,
				       struct v4l2_h264_enc_rec_buffer *buffer)
{
	struct hantro_ctx *ctx = enc->private_data;
	struct hantro_aux_buf *rec_buf = buffer->private_data;

	if (!rec_buf)
		return -EINVAL;

	dma_free_coherent(ctx->dev->dev, rec_buf->size, rec_buf->cpu,
			  rec_buf->dma);
	kfree(rec_buf);
	buffer->private_data = NULL;

	return 0;
}

static const struct v4l2_h264_enc_ops rockchip_vpu2_h264_enc_ops = {
	.state_constrain	= rockchip_vpu2_h264_enc_state_constrain,
	.rec_buffer_alloc	= rockchip_vpu2_h264_enc_rec_buffer_alloc,
	.rec_buffer_free	= rockchip_vpu2_h264_enc_rec_buffer_free,
};

static void rockchip_vpu2_h264_enc_cabac_fill(u8 *table, unsigned int idc)
{
	unsigned int qp, inter, i;
	u8 states[8];
	s8 m, n;
	int pre;

	for (qp = 0; qp < VEPU2_H264_QP_COUNT; qp++) {
		for (inter = 0; inter < 2; inter++) {
			for (i = 0; i < VEPU2_H264_CABAC_STRIDE; i++) {
				if (i < HANTRO_H264_CABAC_CTX_COUNT) {
					hantro_h264_cabac_init_get(inter ? idc + 1 : 0,
								   i, &m, &n);
					pre = clamp(((m * (int)qp) >> 4) + n,
						    1, 126);
					states[i % 8] = pre <= 63 ?
						(63 - pre) << 1 :
						((pre - 64) << 1) | 1;
				} else {
					states[i % 8] = 0;
				}

				/* The hardware reads big endian 64-bit words. */
				if (i % 8 == 7) {
					put_unaligned_le64(get_unaligned_be64(states),
							   table);
					table += 8;
				}
			}
		}
	}
}

int rockchip_vpu2_h264_enc_init(struct hantro_ctx *ctx)
{
	struct hantro_h264_enc_hw_ctx *h264_ctx = &ctx->h264_enc;
	struct hantro_aux_buf *cabac_tbl = &h264_ctx->cabac_tbl;
	struct v4l2_h264_enc *enc = &h264_ctx->enc;
	struct device *dev = ctx->dev->dev;
	unsigned int i;
	int ret;

	memset(h264_ctx, 0, sizeof(*h264_ctx));

	cabac_tbl->size = VEPU2_H264_CABAC_IDC_COUNT *
			  VEPU2_H264_CABAC_TABLE_SIZE;
	cabac_tbl->cpu = dma_alloc_coherent(dev, cabac_tbl->size,
					    &cabac_tbl->dma, GFP_KERNEL);
	if (!cabac_tbl->cpu)
		return -ENOMEM;

	for (i = 0; i < VEPU2_H264_CABAC_IDC_COUNT; i++)
		rockchip_vpu2_h264_enc_cabac_fill(cabac_tbl->cpu +
						  i * VEPU2_H264_CABAC_TABLE_SIZE,
						  i);

	enc->ops = &rockchip_vpu2_h264_enc_ops;
	enc->private_data = ctx;
	enc->format_mplane = &ctx->dst_fmt;
	enc->timeperframe = &ctx->dst_timeperframe;
	enc->ctrl_handler = &ctx->ctrl_handler;
	enc->ref_slots_count_init = 2;
	enc->flags = V4L2_H264_ENC_FLAG_INTER_PRED |
		     V4L2_H264_ENC_FLAG_HW_SLICE_HEADER;

	ret = v4l2_h264_enc_init(enc);
	if (ret) {
		dma_free_coherent(dev, cabac_tbl->size, cabac_tbl->cpu,
				  cabac_tbl->dma);
		cabac_tbl->cpu = NULL;
	}

	return ret;
}

void rockchip_vpu2_h264_enc_exit(struct hantro_ctx *ctx)
{
	struct hantro_h264_enc_hw_ctx *h264_ctx = &ctx->h264_enc;
	struct hantro_aux_buf *cabac_tbl = &h264_ctx->cabac_tbl;

	if (!cabac_tbl->cpu)
		return;

	v4l2_h264_enc_exit(&h264_ctx->enc);

	dma_free_coherent(ctx->dev->dev, cabac_tbl->size, cabac_tbl->cpu,
			  cabac_tbl->dma);
	cabac_tbl->cpu = NULL;
}

static void rockchip_vpu2_h264_enc_set_input(struct hantro_ctx *ctx,
					     struct vb2_buffer *src_buf)
{
	struct v4l2_pix_format_mplane *src_fmt = &ctx->src_fmt;
	struct hantro_dev *vpu = ctx->dev;

	/* The hardware only takes the width of the luma plane, in pixels. */
	vepu_write_relaxed(vpu, VEPU_REG_IN_IMG_CTRL_ROW_LEN(src_fmt->width),
			   VEPU_REG_INPUT_LUMA_INFO);

	vepu_write_relaxed(vpu, vb2_dma_contig_plane_dma_addr(src_buf, 0),
			   VEPU_REG_ADDR_IN_PLANE_0);
	if (src_fmt->num_planes > 1)
		vepu_write_relaxed(vpu,
				   vb2_dma_contig_plane_dma_addr(src_buf, 1),
				   VEPU_REG_ADDR_IN_PLANE_1);
	if (src_fmt->num_planes > 2)
		vepu_write_relaxed(vpu,
				   vb2_dma_contig_plane_dma_addr(src_buf, 2),
				   VEPU_REG_ADDR_IN_PLANE_2);

	vepu_write_relaxed(vpu,
			   VEPU_REG_IN_IMG_CTRL_FMT(ctx->vpu_src_fmt->enc_fmt),
			   VEPU_REG_ENC_CTRL1);

	/* Color conversion is only used with RGB formats. */
	vepu_write_relaxed(vpu, 0, VEPU_REG_RGB2YUV_CONVERSION_COEF1);
	vepu_write_relaxed(vpu, 0, VEPU_REG_RGB2YUV_CONVERSION_COEF2);
	vepu_write_relaxed(vpu, 0, VEPU_REG_RGB2YUV_CONVERSION_COEF3);
	vepu_write_relaxed(vpu, 0, VEPU_REG_RGB_MASK_MSB);
}

/*
 * The stream has to start at a 64-bit boundary. When the SPS and PPS end
 * between two of them, the hardware takes the bytes that are already there
 * from two registers and writes them again.
 */
static int rockchip_vpu2_h264_enc_set_output(struct hantro_ctx *ctx,
					     struct vb2_buffer *dst_buf,
					     unsigned int *start_offset)
{
	struct v4l2_h264_enc *enc = &ctx->h264_enc.enc;
	unsigned int bytes = v4l2_h264_enc_rbsp_bytes_count(&enc->rbsp);
	unsigned int base = ALIGN_DOWN(bytes, 8);
	unsigned long size = vb2_plane_size(dst_buf, 0);
	struct hantro_dev *vpu = ctx->dev;
	u8 remainder[8] = { 0 };
	u32 limit;

	if (size <= base)
		return -ENOSPC;

	/* In 64-bit words, in multiples of 8. */
	limit = ALIGN_DOWN((size - base) / 8, 8);
	if (!limit)
		return -ENOSPC;

	if (bytes > base)
		memcpy(remainder, vb2_plane_vaddr(dst_buf, 0) + base,
		       bytes - base);

	vepu_write_relaxed(vpu, get_unaligned_be32(&remainder[0]),
			   VEPU_REG_STR_HDR_REM_MSB);
	vepu_write_relaxed(vpu, get_unaligned_be32(&remainder[4]),
			   VEPU_REG_STR_HDR_REM_LSB);
	vepu_write_relaxed(vpu, limit, VEPU_REG_STR_BUF_LIMIT);
	vepu_write_relaxed(vpu, vb2_dma_contig_plane_dma_addr(dst_buf, 0) + base,
			   VEPU_REG_ADDR_OUTPUT_STREAM);
	vepu_write_relaxed(vpu, 0, VEPU_REG_ADDR_OUTPUT_CTRL);

	*start_offset = (bytes - base) * 8;

	return 0;
}

static int rockchip_vpu2_h264_enc_set_refs(struct hantro_ctx *ctx)
{
	struct v4l2_h264_enc *enc = &ctx->h264_enc.enc;
	struct v4l2_h264_enc_ref *ref = &enc->ref;
	size_t luma_size = rockchip_vpu2_h264_enc_luma_size(ctx);
	struct hantro_dev *vpu = ctx->dev;
	struct hantro_aux_buf *rec_buf;

	rec_buf = ref->buffer_current.private_data;
	vepu_write_relaxed(vpu, rec_buf->dma, VEPU_REG_ADDR_REC_LUMA);
	vepu_write_relaxed(vpu, rec_buf->dma + luma_size,
			   VEPU_REG_ADDR_REC_CHROMA);

	if (enc->state_active.encode.slice_type == V4L2_H264_SLICE_TYPE_P) {
		if (!ref->l0_active_count)
			return -EINVAL;

		rec_buf = ref->buffers[ref->l0[0].index].private_data;
		if (!rec_buf)
			return -EINVAL;
	}

	/* Not used by I pictures, but keep the addresses valid. */
	vepu_write_relaxed(vpu, rec_buf->dma, VEPU_REG_ADDR_REF_LUMA);
	vepu_write_relaxed(vpu, rec_buf->dma + luma_size,
			   VEPU_REG_ADDR_REF_CHROMA);

	return 0;
}

static void rockchip_vpu2_h264_enc_set_coding(struct hantro_ctx *ctx,
					      unsigned int start_offset)
{
	struct hantro_h264_enc_hw_ctx *h264_ctx = &ctx->h264_enc;
	struct v4l2_h264_enc *enc = &h264_ctx->enc;
	const struct v4l2_h264_enc_state *state = &enc->state_active;
	const struct v4l2_ctrl_h264_pps *pps = &state->pps;
	const struct v4l2_ctrl_h264_encode_params *encode = &state->encode;
	unsigned int width_mbs = MB_WIDTH(ctx->src_fmt.width);
	unsigned int height_mbs = MB_HEIGHT(ctx->src_fmt.height);
	unsigned int qp = min(enc->rc.qp, VEPU2_H264_QP_COUNT - 1);
	struct hantro_dev *vpu = ctx->dev;
	unsigned int penalty;
	u32 reg;

	/* The MPP library sets this bit for all the profiles. */
	reg = VEPU_REG_H264_INTER4X4_MODE;

	if (width_mbs * height_mbs > VEPU2_H264_QPEL_MBS_MAX)
		reg |= VEPU_REG_DISABLE_QUARTER_PIXEL_MV;

	if (pps->flags & V4L2_H264_PPS_FLAG_ENTROPY_CODING_MODE) {
		reg |= VEPU_REG_ENTROPY_CODING_MODE |
		       VEPU_REG_CABAC_INIT_IDC(encode->cabac_init_idc);
		vepu_write_relaxed(vpu, h264_ctx->cabac_tbl.dma +
				   encode->cabac_init_idc *
				   VEPU2_H264_CABAC_TABLE_SIZE,
				   VEPU_REG_ADDR_CABAC_TBL);
	} else {
		vepu_write_relaxed(vpu, 0, VEPU_REG_ADDR_CABAC_TBL);
	}

	if (pps->flags & V4L2_H264_PPS_FLAG_TRANSFORM_8X8_MODE)
		reg |= VEPU_REG_H264_TRANS8X8_MODE;

	/* Without this bit the slice starts with an Annex B start code. */
	if (!(enc->rbsp_update & V4L2_H264_ENC_RBSP_UPDATE_START_CODE))
		reg |= VEPU_REG_H264_STREAM_MODE;

	vepu_write_relaxed(vpu, reg, VEPU_REG_ENC_CTRL0);

	reg = VEPU_REG_PPS_INIT_QP(pps->pic_init_qp_minus26 + 26) |
	      VEPU_REG_SLICE_FILTER_ALPHA(encode->slice_alpha_c0_offset_div2) |
	      VEPU_REG_SLICE_FILTER_BETA(encode->slice_beta_offset_div2) |
	      VEPU_REG_CHROMA_QP_OFFSET(pps->chroma_qp_index_offset) |
	      VEPU_REG_IDR_PIC_ID(encode->idr_pic_id);

	if (encode->disable_deblocking_filter_idc)
		reg |= VEPU_REG_FILTER_DISABLE;

	if (pps->flags & V4L2_H264_PPS_FLAG_CONSTRAINED_INTRA_PRED)
		reg |= VEPU_REG_CONSTRAINED_INTRA_PREDICTION;

	vepu_write_relaxed(vpu, reg, VEPU_REG_ENC_CTRL2);

	reg = VEPU_REG_PPS_ID(encode->pic_parameter_set_id) |
	      VEPU_REG_INTRA_PRED_MODE(h264_pred_mode_favor[qp]) |
	      VEPU_REG_FRAME_NUM(encode->frame_num);
	vepu_write_relaxed(vpu, reg, VEPU_REG_ENC_CTRL3);

	/*
	 * The overfill is the part of the last macroblocks outside of the
	 * picture. The width is a multiple of 4, see vidioc_s_selection().
	 */
	penalty = h264_skip_sad_penalty[qp] *
		  max(1U, 200 / (width_mbs + height_mbs));
	reg = VEPU_REG_STREAM_START_OFFSET(start_offset) |
	      VEPU_REG_SKIP_MACROBLOCK_PENALTY(min(255U, penalty)) |
	      VEPU_REG_IN_IMG_CTRL_OVRFLR_D4((ctx->src_fmt.width -
					      ctx->dst_fmt.width) / 4) |
	      VEPU_REG_IN_IMG_CTRL_OVRFLB(ctx->src_fmt.height -
					  ctx->dst_fmt.height);
	vepu_write_relaxed(vpu, reg, VEPU_REG_ENC_OVER_FILL_STRM_OFFSET);

	vepu_write_relaxed(vpu, VEPU_REG_ZERO_MV_FAVOR_D2(10),
			   VEPU_REG_MVC_RELATE);

	reg = VEPU_REG_INTRA16X16_MODE(h264_intra16_favor[qp]) |
	      VEPU_REG_INTER_MODE(h264_inter_favor[qp]);
	vepu_write_relaxed(vpu, reg, VEPU_REG_INTRA_INTER_MODE);
}

static void rockchip_vpu2_h264_enc_set_qp(struct hantro_ctx *ctx)
{
	struct v4l2_h264_enc *enc = &ctx->h264_enc.enc;
	const struct v4l2_h264_enc_state *state = &enc->state_active;
	struct hantro_dev *vpu = ctx->dev;
	unsigned int i;
	u32 reg;

	/*
	 * One QP for the whole picture: the checkpoints and the MAD threshold,
	 * which change it between macroblocks, are not used.
	 */
	reg = VEPU_REG_H264_LUMA_INIT_QP(enc->rc.qp) |
	      VEPU_REG_H264_QP_MAX(state->qp_max) |
	      VEPU_REG_H264_QP_MIN(state->qp_min) |
	      VEPU_REG_H264_CHKPT_DISTANCE(0);
	vepu_write_relaxed(vpu, reg, VEPU_REG_QP_VAL);

	vepu_write_relaxed(vpu, 0, VEPU_QP_ADJUST_MAD_DELTA_ROI);
	for (i = 0; i < 5; i++)
		vepu_write_relaxed(vpu, 0, VEPU_REG_CHECKPOINT(i));
	for (i = 0; i < 3; i++)
		vepu_write_relaxed(vpu, 0, VEPU_REG_CHKPT_WORD_ERR(i));
	vepu_write_relaxed(vpu, 0, VEPU_REG_CHKPT_DELTA_QP);
}

static void rockchip_vpu2_h264_enc_set_areas(struct hantro_ctx *ctx)
{
	unsigned int width_mbs = MB_WIDTH(ctx->src_fmt.width);
	unsigned int height_mbs = MB_HEIGHT(ctx->src_fmt.height);
	struct hantro_dev *vpu = ctx->dev;

	/*
	 * Areas are inclusive, zero is the first macroblock: place the unused
	 * ones outside of the picture.
	 */
	vepu_write_relaxed(vpu, VEPU_REG_INTRA_AREA_TOP(height_mbs) |
			   VEPU_REG_INTRA_AREA_BOTTOM(height_mbs) |
			   VEPU_REG_INTRA_AREA_LEFT(width_mbs) |
			   VEPU_REG_INTRA_AREA_RIGHT(width_mbs),
			   VEPU_REG_INTRA_AREA_CTRL);
	vepu_write_relaxed(vpu, VEPU_REG_ROI1_TOP_MB(height_mbs) |
			   VEPU_REG_ROI1_BOTTOM_MB(height_mbs) |
			   VEPU_REG_ROI1_LEFT_MB(width_mbs) |
			   VEPU_REG_ROI1_RIGHT_MB(width_mbs), VEPU_REG_ROI1);
	vepu_write_relaxed(vpu, VEPU_REG_ROI2_TOP_MB(height_mbs) |
			   VEPU_REG_ROI2_BOTTOM_MB(height_mbs) |
			   VEPU_REG_ROI2_LEFT_MB(width_mbs) |
			   VEPU_REG_ROI2_RIGHT_MB(width_mbs), VEPU_REG_ROI2);

	/* No cyclic intra refresh. */
	vepu_write_relaxed(vpu, 0, VEPU_REG_CIR_INTRA_CTRL);
	vepu_write_relaxed(vpu, 0, VEPU_REG_INTRA_SLICE_BITMAP(0));
	vepu_write_relaxed(vpu, 0, VEPU_REG_INTRA_SLICE_BITMAP(1));
}

/* Size in bits of a signed Exp-Golomb code. */
static u8 rockchip_vpu2_h264_enc_se_bits(unsigned int value)
{
	return 2 * fls(value ? 2 * value : 1) - 1;
}

static void rockchip_vpu2_h264_enc_set_mv_penalty(struct hantro_ctx *ctx)
{
	unsigned int qp = min(ctx->h264_enc.enc.rc.qp, VEPU2_H264_QP_COUNT - 1);
	struct hantro_dev *vpu = ctx->dev;
	unsigned int i, j;
	u32 full, qpel;

	vepu_write_relaxed(vpu,
			   VEPU_REG_4MV_PENALTY(h264_diff_mv_penalty4p[qp]) |
			   VEPU_REG_1MV_PENALTY(h264_diff_mv_penalty[qp]) |
			   VEPU_REG_QMV_PENALTY(h264_diff_mv_penalty[qp]) |
			   VEPU_REG_SPLIT_MV_MODE_EN, VEPU_REG_MV_PENALTY);

	for (i = 0; i < VEPU2_H264_DMV_COUNT; i += 4) {
		full = 0;
		qpel = 0;

		for (j = 0; j < 4; j++) {
			full = full << 8 | (i + j);
			qpel = qpel << 8 |
			       rockchip_vpu2_h264_enc_se_bits(i + j);
		}

		vepu_write_relaxed(vpu, full, VEPU_REG_DMV_PENALTY_TBL(i / 4));
		vepu_write_relaxed(vpu, qpel,
				   VEPU_REG_DMV_Q_PIXEL_PENALTY_TBL(i / 4));
	}
}

int rockchip_vpu2_h264_enc_run(struct hantro_ctx *ctx)
{
	struct v4l2_h264_enc *enc = &ctx->h264_enc.enc;
	struct hantro_dev *vpu = ctx->dev;
	struct vb2_v4l2_buffer *src_buf, *dst_buf;
	unsigned int start_offset;
	u32 reg;
	int ret;

	src_buf = hantro_get_src_buf(ctx);
	dst_buf = hantro_get_dst_buf(ctx);

	hantro_start_prepare_run(ctx);

	ret = v4l2_h264_enc_step(enc, dst_buf);
	if (ret)
		goto err_request;

	/* Select the codec before writing the other registers. */
	vepu_write_relaxed(vpu, VEPU_REG_ENCODE_FORMAT_H264,
			   VEPU_REG_ENCODE_START);

	vepu_write_relaxed(vpu, VEPU_REG_AXI_CTRL_BURST_LEN(16),
			   VEPU_REG_AXI_CTRL);
	vepu_write_relaxed(vpu, VEPU_REG_OUTPUT_SWAP32 |
			   VEPU_REG_OUTPUT_SWAP16 |
			   VEPU_REG_OUTPUT_SWAP8 |
			   VEPU_REG_INPUT_SWAP8 |
			   VEPU_REG_INPUT_SWAP16 |
			   VEPU_REG_INPUT_SWAP32, VEPU_REG_DATA_ENDIAN);

	ret = rockchip_vpu2_h264_enc_set_output(ctx, &dst_buf->vb2_buf,
						&start_offset);
	if (ret)
		goto err_request;

	ret = rockchip_vpu2_h264_enc_set_refs(ctx);
	if (ret)
		goto err_request;

	rockchip_vpu2_h264_enc_set_input(ctx, &src_buf->vb2_buf);
	rockchip_vpu2_h264_enc_set_coding(ctx, start_offset);
	rockchip_vpu2_h264_enc_set_qp(ctx);
	rockchip_vpu2_h264_enc_set_areas(ctx);
	rockchip_vpu2_h264_enc_set_mv_penalty(ctx);

	/* Unused features */
	vepu_write_relaxed(vpu, 0, VEPU_REG_ADDR_NEXT_PIC);
	vepu_write_relaxed(vpu, 0, VEPU_REG_ADDR_MV_OUT);
	vepu_write_relaxed(vpu, 0, VEPU_REG_STABILIZATION_OUTPUT);

	vepu_write_relaxed(vpu, VEPU_REG_INTERRUPT_TIMEOUT_EN,
			   VEPU_REG_INTERRUPT);

	hantro_end_prepare_run(ctx);

	reg = VEPU_REG_MB_HEIGHT(MB_HEIGHT(ctx->src_fmt.height)) |
	      VEPU_REG_MB_WIDTH(MB_WIDTH(ctx->src_fmt.width)) |
	      VEPU_REG_ENCODE_FORMAT_H264 |
	      VEPU_REG_ENCODE_ENABLE;

	if (enc->state_active.encode.slice_type == V4L2_H264_SLICE_TYPE_I)
		reg |= VEPU_REG_FRAME_TYPE_INTRA;
	else
		reg |= VEPU_REG_FRAME_TYPE_INTER;

	/* Orders the writes to the buffers and registers before the start. */
	vepu_write(vpu, reg, VEPU_REG_ENCODE_START);

	return 0;

err_request:
	v4l2_ctrl_request_complete(src_buf->vb2_buf.req_obj.req,
				   &ctx->ctrl_handler);

	return ret;
}

void rockchip_vpu2_h264_enc_done(struct hantro_ctx *ctx)
{
	struct v4l2_h264_enc *enc = &ctx->h264_enc.enc;
	struct vb2_v4l2_buffer *dst_buf = hantro_get_dst_buf(ctx);
	unsigned int bytes = v4l2_h264_enc_rbsp_bytes_count(&enc->rbsp);

	/* In bits, with the header bytes after the last 64-bit boundary. */
	bytes = ALIGN_DOWN(bytes, 8) +
		vepu_read(ctx->dev, VEPU_REG_STR_BUF_LIMIT) / 8;

	vb2_set_plane_payload(&dst_buf->vb2_buf, 0, bytes);

	v4l2_h264_enc_complete(enc, dst_buf);
}
