// SPDX-License-Identifier: GPL-2.0
/*
 * Rockchip Video Decoder VDPU384A H264 backend
 *
 * The VDPU384A is the decoder of the RV1126B. Compared to the VDPU383:
 * - the reference picture lists are part of the parameter set,
 * - there is no CABAC table to load,
 * - the raster picture is written by the main post-processing channel,
 *   which is also where the reference pictures are read from.
 */

#include <media/v4l2-h264.h>
#include <media/v4l2-mem2mem.h>

#include "rkvdec-rcb.h"
#include "rkvdec-vdpu384a-regs.h"
#include "rkvdec-h264-common.h"
#include "rkvdec-bitwriter.h"

/* P, B0 and B1 */
#define VDPU384A_NUM_REFLIST		3

/* The fields of the VDPU383 parameter set come first */
#define VDPU384A_PS_RPS_OFFSET		1338

#define PS_RPS_FRAME_NUM(i)		\
	BW_FIELD(VDPU384A_PS_RPS_OFFSET + (i) * 16, 16) // i: 0-15
#define PS_RPS_ENTRY_DPB_INFO(l, e)	\
	BW_FIELD(VDPU384A_PS_RPS_OFFSET + 256 + (l) * 7 * 32 + (e) * 7, 5) // l: 0-2, e: 0-31
#define PS_RPS_ENTRY_BOTTOM_FLAG(l, e)	\
	BW_FIELD(VDPU384A_PS_RPS_OFFSET + 261 + (l) * 7 * 32 + (e) * 7, 1) // l: 0-2, e: 0-31

#define VDPU384A_PS_BITS		\
	(VDPU384A_PS_RPS_OFFSET + 256 + VDPU384A_NUM_REFLIST * 7 * 32)
#define VDPU384A_PS_SIZE		ALIGN(VDPU384A_PS_BITS + 64, 128)

struct vdpu384a_h264_param_set {
	u32 info[VDPU384A_PS_SIZE / 8 / 4];
} __packed;

/* Data structure describing auxiliary buffer format. */
struct vdpu384a_h264_priv_tbl {
	struct rkvdec_h264_scaling_list scaling_list;
	struct vdpu384a_h264_param_set param_set[256];
} __packed;

struct vdpu384a_h264_ctx {
	struct rkvdec_aux_buf priv_tbl;
	struct rkvdec_h264_reflists reflists;
	struct vdpu384a_regs_h26x regs;
};

static void assemble_hw_param_set(struct rkvdec_ctx *ctx,
				  struct v4l2_h264_reflist_builder *builder,
				  struct rkvdec_h264_run *run)
{
	const struct v4l2_ctrl_h264_decode_params *dec_params = run->decode_params;
	const struct v4l2_h264_dpb_entry *dpb = dec_params->dpb;
	struct vdpu384a_h264_ctx *h264_ctx = ctx->priv;
	struct vdpu384a_h264_priv_tbl *priv_tbl = h264_ctx->priv_tbl.cpu;
	struct rkvdec_h264_reflists *reflists = &h264_ctx->reflists;
	struct vdpu384a_h264_param_set *hw_ps;
	u32 i, j;

	/*
	 * As on the VDPU383, the hardware is expected to pick the parameter
	 * set by the PPS id of the slice, in units of the length written to
	 * the global length register.
	 */
	hw_ps = &priv_tbl->param_set[run->pps->pic_parameter_set_id];
	memset(hw_ps, 0, sizeof(*hw_ps));

	rkvdec_vdpu383_h264_fill_param_set(run, hw_ps->info);

	/*
	 * Leave the frame number of the inactive DPB entries at zero, the
	 * valid bit of the list entries tells the hardware what to use.
	 */
	for (i = 0; i < ARRAY_SIZE(dec_params->dpb); i++) {
		if (!(dpb[i].flags & V4L2_H264_DPB_ENTRY_FLAG_ACTIVE))
			continue;

		rkvdec_set_bw_field(hw_ps->info, PS_RPS_FRAME_NUM(i),
				    builder->refs[i].frame_num);
	}

	for (j = 0; j < VDPU384A_NUM_REFLIST; j++) {
		for (i = 0; i < builder->num_valid; i++) {
			struct v4l2_h264_reference *ref;
			bool dpb_valid;
			bool bottom;

			switch (j) {
			case 0:
				ref = &reflists->p[i];
				break;
			case 1:
				ref = &reflists->b0[i];
				break;
			default:
				ref = &reflists->b1[i];
				break;
			}

			if (WARN_ON(ref->index >= ARRAY_SIZE(dec_params->dpb)))
				continue;

			dpb_valid = !!(run->ref_buf[ref->index]);
			bottom = ref->fields == V4L2_H264_BOTTOM_FIELD_REF;

			rkvdec_set_bw_field(hw_ps->info, PS_RPS_ENTRY_DPB_INFO(j, i),
					    ref->index | (dpb_valid << 4));
			rkvdec_set_bw_field(hw_ps->info, PS_RPS_ENTRY_BOTTOM_FLAG(j, i),
					    bottom);
		}
	}
}

static void rkvdec_write_regs(struct rkvdec_ctx *ctx)
{
	struct rkvdec_dev *rkvdec = ctx->dev;
	struct vdpu384a_h264_ctx *h264_ctx = ctx->priv;

	rkvdec_memcpy_toio(rkvdec->regs + VDPU383_OFFSET_COMMON_REGS,
			   &h264_ctx->regs.common,
			   sizeof(h264_ctx->regs.common));
	rkvdec_memcpy_toio(rkvdec->regs + VDPU383_OFFSET_COMMON_ADDR_REGS,
			   &h264_ctx->regs.common_addr,
			   sizeof(h264_ctx->regs.common_addr));
	rkvdec_memcpy_toio(rkvdec->regs + VDPU383_OFFSET_CODEC_PARAMS_REGS,
			   &h264_ctx->regs.h26x_params,
			   sizeof(h264_ctx->regs.h26x_params));
	rkvdec_memcpy_toio(rkvdec->regs + VDPU383_OFFSET_CODEC_ADDR_REGS,
			   &h264_ctx->regs.h26x_addr,
			   sizeof(h264_ctx->regs.h26x_addr));
}

static void config_registers(struct rkvdec_ctx *ctx,
			     struct rkvdec_h264_run *run)
{
	const struct v4l2_ctrl_h264_decode_params *dec_params = run->decode_params;
	struct vdpu384a_h264_ctx *h264_ctx = ctx->priv;
	dma_addr_t priv_start_addr = h264_ctx->priv_tbl.dma;
	const struct v4l2_pix_format_mplane *dst_fmt;
	struct vb2_v4l2_buffer *src_buf = run->base.bufs.src;
	struct vb2_v4l2_buffer *dst_buf = run->base.bufs.dst;
	struct vdpu384a_regs_h26x *regs = &h264_ctx->regs;
	dma_addr_t rlc_addr;
	dma_addr_t dst_addr;
	u32 hor_virstride;
	u32 ver_virstride;
	u32 y_virstride;
	u32 offset;
	u32 pixels;
	u32 i;

	memset(regs, 0, sizeof(*regs));

	/* Set H264 mode */
	regs->common.reg008_dec_mode = VDPU383_MODE_H264;
	regs->common.reg020_cabac_error_en_lowbits = VDPU384A_H264_CABAC_ERROR_EN_LOW;
	regs->common.reg021_cabac_error_en_highbits = VDPU384A_H264_CABAC_ERROR_EN_HIGH;

	/* Set input stream length */
	regs->h26x_params.reg066_stream_len = vb2_get_plane_payload(&src_buf->vb2_buf, 0);

	/*
	 * Write the raster picture with the main post-processing channel and
	 * use it as reference, in place of a compressed picture.
	 */
	regs->common.reg009_important_en.dpb_output_dis = 1;
	regs->common.reg009_important_en.dpb_data_sel = VDPU384A_DPB_DATA_SEL_PP_MAIN;
	regs->common.reg009_important_en.pp_m_output_mode = VDPU384A_PP_M_OUTPUT_RASTER;

	/* Set strides */
	dst_fmt = &ctx->decoded_fmt.fmt.pix_mp;
	hor_virstride = dst_fmt->plane_fmt[0].bytesperline;
	ver_virstride = dst_fmt->height;
	y_virstride = hor_virstride * ver_virstride;

	pixels = dst_fmt->height * dst_fmt->width;

	regs->h26x_params.reg077_pp_m_hor_stride = hor_virstride / 16;
	regs->h26x_params.reg078_pp_m_uv_hor_stride = hor_virstride / 16;
	regs->h26x_params.reg079_pp_m_y_virstride = y_virstride / 16;
	regs->h26x_params.reg080_error_ref_hor_virstride = hor_virstride / 16;
	regs->h26x_params.reg081_error_ref_raster_uv_hor_virstride = hor_virstride / 16;
	regs->h26x_params.reg082_error_ref_virstride = y_virstride / 16;

	/* Activate block gating */
	regs->common.reg010_block_gating_en.strmd_auto_gating_e      = 1;
	regs->common.reg010_block_gating_en.inter_auto_gating_e      = 1;
	regs->common.reg010_block_gating_en.intra_auto_gating_e      = 1;
	regs->common.reg010_block_gating_en.transd_auto_gating_e     = 1;
	regs->common.reg010_block_gating_en.recon_auto_gating_e      = 1;
	regs->common.reg010_block_gating_en.filterd_auto_gating_e    = 1;
	regs->common.reg010_block_gating_en.bus_auto_gating_e        = 1;
	regs->common.reg010_block_gating_en.ctrl_auto_gating_e       = 1;
	regs->common.reg010_block_gating_en.rcb_auto_gating_e        = 1;
	regs->common.reg010_block_gating_en.err_prc_auto_gating_e    = 1;

	regs->common.reg011_cfg_para.rd_outstanding = VDPU384A_RD_OUTSTANDING;
	regs->common.reg011_cfg_para.wr_outstanding = VDPU384A_WR_OUTSTANDING;

	/* Set timeout threshold */
	if (pixels < RKVDEC_1080P_PIXELS)
		regs->common.reg013_core_timeout_threshold = VDPU383_TIMEOUT_1080p;
	else if (pixels < RKVDEC_4K_PIXELS)
		regs->common.reg013_core_timeout_threshold = VDPU383_TIMEOUT_4K;
	else if (pixels < RKVDEC_8K_PIXELS)
		regs->common.reg013_core_timeout_threshold = VDPU383_TIMEOUT_8K;
	else
		regs->common.reg013_core_timeout_threshold = VDPU383_TIMEOUT_MAX;

	regs->common.reg016_error_ctrl_set.error_proc_disable = 1;

	/* Set ref pic address */
	for (i = 0; i < ARRAY_SIZE(dec_params->dpb); i++) {
		struct vb2_buffer *vb_buf = run->ref_buf[i];
		dma_addr_t buf_dma;

		/*
		 * If a DPB entry is unused or invalid, address of current destination
		 * buffer is returned.
		 */
		if (!vb_buf)
			vb_buf = &dst_buf->vb2_buf;

		buf_dma = vb2_dma_contig_plane_dma_addr(vb_buf, 0);

		/* Set reference addresses */
		regs->h26x_addr.reg170_185_ref_base[i] = buf_dma;
		regs->h26x_addr.reg195_210_payload_st_ref_base[i] = buf_dma;

		/* Set COLMV addresses */
		regs->h26x_addr.reg217_232_colmv_ref_base[i] = buf_dma + ctx->colmv_offset;
	}

	/* Set rlc base address (input stream) and the limits of its buffer */
	rlc_addr = vb2_dma_contig_plane_dma_addr(&src_buf->vb2_buf, 0);
	regs->common_addr.reg128_strm_base = rlc_addr;
	regs->common_addr.reg129_stream_buf_st_base = rlc_addr;
	regs->common_addr.reg130_stream_buf_end_base =
		rlc_addr + vb2_plane_size(&src_buf->vb2_buf, 0);

	/* Set output base address */
	dst_addr = vb2_dma_contig_plane_dma_addr(&dst_buf->vb2_buf, 0);
	regs->common_addr.reg135_pp_m_decout_base = dst_addr;
	regs->h26x_addr.reg169_error_ref_base = dst_addr;
	regs->h26x_addr.reg192_payload_st_cur_base = dst_addr;

	/* Set colmv address */
	regs->h26x_addr.reg216_colmv_cur_base = dst_addr + ctx->colmv_offset;

	/* Set RCB addresses */
	for (i = 0; i < rkvdec_rcb_buf_count(ctx); i++) {
		regs->common_addr.reg140_162_rcb_info[i].offset = rkvdec_rcb_buf_dma_addr(ctx, i);
		regs->common_addr.reg140_162_rcb_info[i].size = rkvdec_rcb_buf_size(ctx, i);
	}

	/* Set hw parameter set address */
	offset = offsetof(struct vdpu384a_h264_priv_tbl, param_set);
	regs->common_addr.reg131_gbl_base = priv_start_addr + offset;
	regs->h26x_params.reg067_global_len = sizeof(struct vdpu384a_h264_param_set) / 16;

	/* Set scaling list address */
	offset = offsetof(struct vdpu384a_h264_priv_tbl, scaling_list);
	regs->common_addr.reg132_scanlist_addr = priv_start_addr + offset;

	rkvdec_write_regs(ctx);
}

static int rkvdec_h264_start(struct rkvdec_ctx *ctx)
{
	struct rkvdec_dev *rkvdec = ctx->dev;
	struct vdpu384a_h264_priv_tbl *priv_tbl;
	struct vdpu384a_h264_ctx *h264_ctx;
	struct v4l2_ctrl *ctrl;
	int ret;

	ctrl = v4l2_ctrl_find(&ctx->ctrl_hdl,
			      V4L2_CID_STATELESS_H264_SPS);
	if (!ctrl)
		return -EINVAL;

	ret = rkvdec_h264_validate_sps(ctx, ctrl->p_new.p_h264_sps);
	if (ret)
		return ret;

	h264_ctx = kzalloc_obj(*h264_ctx);
	if (!h264_ctx)
		return -ENOMEM;

	priv_tbl = dma_alloc_coherent(rkvdec->dev, sizeof(*priv_tbl),
				      &h264_ctx->priv_tbl.dma, GFP_KERNEL);
	if (!priv_tbl) {
		ret = -ENOMEM;
		goto err_free_ctx;
	}

	h264_ctx->priv_tbl.size = sizeof(*priv_tbl);
	h264_ctx->priv_tbl.cpu = priv_tbl;

	ctx->priv = h264_ctx;

	return 0;

err_free_ctx:
	kfree(h264_ctx);
	return ret;
}

static void rkvdec_h264_stop(struct rkvdec_ctx *ctx)
{
	struct vdpu384a_h264_ctx *h264_ctx = ctx->priv;
	struct rkvdec_dev *rkvdec = ctx->dev;

	dma_free_coherent(rkvdec->dev, h264_ctx->priv_tbl.size,
			  h264_ctx->priv_tbl.cpu, h264_ctx->priv_tbl.dma);
	kfree(h264_ctx);
}

static int rkvdec_h264_run(struct rkvdec_ctx *ctx)
{
	struct v4l2_h264_reflist_builder reflist_builder;
	struct rkvdec_dev *rkvdec = ctx->dev;
	struct vdpu384a_h264_ctx *h264_ctx = ctx->priv;
	struct rkvdec_h264_run run;
	struct vdpu384a_h264_priv_tbl *tbl = h264_ctx->priv_tbl.cpu;
	u32 timeout_threshold;

	rkvdec_h264_run_preamble(ctx, &run);

	/* Build the P/B{0,1} ref lists. */
	v4l2_h264_init_reflist_builder(&reflist_builder, run.decode_params,
				       run.sps, run.decode_params->dpb);
	v4l2_h264_build_p_ref_list(&reflist_builder, h264_ctx->reflists.p);
	v4l2_h264_build_b_ref_lists(&reflist_builder, h264_ctx->reflists.b0,
				    h264_ctx->reflists.b1);

	assemble_hw_scaling_list(&run, &tbl->scaling_list);
	lookup_ref_buf_idx(ctx, &run);
	assemble_hw_param_set(ctx, &reflist_builder, &run);

	config_registers(ctx, &run);

	rkvdec_run_postamble(ctx, &run.base);

	timeout_threshold = h264_ctx->regs.common.reg013_core_timeout_threshold;
	rkvdec_schedule_watchdog(rkvdec, timeout_threshold);

	/* Start decoding! */
	writel(timeout_threshold, rkvdec->link + VDPU383_LINK_TIMEOUT_THRESHOLD);
	writel(0, rkvdec->link + VDPU383_LINK_IP_ENABLE);
	writel(VDPU383_DEC_E_BIT, rkvdec->link + VDPU383_LINK_DEC_ENABLE);

	return 0;
}

static int rkvdec_h264_try_ctrl(struct rkvdec_ctx *ctx, struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_STATELESS_H264_SPS)
		return rkvdec_h264_validate_sps(ctx, ctrl->p_new.p_h264_sps);

	return 0;
}

const struct rkvdec_coded_fmt_ops rkvdec_vdpu384a_h264_fmt_ops = {
	.adjust_fmt = rkvdec_h264_adjust_fmt,
	.get_image_fmt = rkvdec_h264_get_image_fmt,
	.start = rkvdec_h264_start,
	.stop = rkvdec_h264_stop,
	.run = rkvdec_h264_run,
	.try_ctrl = rkvdec_h264_try_ctrl,
};
