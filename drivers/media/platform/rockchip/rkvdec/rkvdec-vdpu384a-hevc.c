// SPDX-License-Identifier: GPL-2.0
/*
 * Rockchip Video Decoder VDPU384A HEVC backend
 *
 * The VDPU384A is the decoder of the RV1126B. Compared to the VDPU383:
 * - the long term reference pictures of the SPS and the short term reference
 *   picture set of the picture are part of the parameter set,
 * - there is no CABAC table to load,
 * - the raster picture is written by the main post-processing channel,
 *   which is also where the reference pictures are read from.
 */

#include <media/v4l2-mem2mem.h>

#include "rkvdec.h"
#include "rkvdec-rcb.h"
#include "rkvdec-hevc-common.h"
#include "rkvdec-vdpu384a-regs.h"
#include "rkvdec-bitwriter.h"

#define VDPU384A_NUM_LT_RPS		32
#define VDPU384A_NUM_ST_RPS		15

/* The fields of the VDPU383 parameter set come first */
#define VDPU384A_PS_RPS_OFFSET		1374

#define PS_LT_REF_PIC_POC_LSB(i)	\
	BW_FIELD(VDPU384A_PS_RPS_OFFSET + (i) * 17, 16) // i: 0-31
#define PS_LT_REF_USED_BY_CURR_PIC(i)	\
	BW_FIELD(VDPU384A_PS_RPS_OFFSET + 16 + (i) * 17, 1) // i: 0-31

#define VDPU384A_PS_ST_RPS_OFFSET	\
	(VDPU384A_PS_RPS_OFFSET + VDPU384A_NUM_LT_RPS * 17)

#define PS_ST_REF_NUM_NEGATIVE		BW_FIELD(VDPU384A_PS_ST_RPS_OFFSET, 4)
#define PS_ST_REF_NUM_POSITIVE		BW_FIELD(VDPU384A_PS_ST_RPS_OFFSET + 4, 4)
#define PS_ST_REF_DELTA_POC(i)		\
	BW_FIELD(VDPU384A_PS_ST_RPS_OFFSET + 8 + (i) * 17, 16) // i: 0-14
#define PS_ST_REF_USED(i)		\
	BW_FIELD(VDPU384A_PS_ST_RPS_OFFSET + 24 + (i) * 17, 1) // i: 0-14

#define VDPU384A_PS_BITS		\
	(VDPU384A_PS_ST_RPS_OFFSET + 8 + VDPU384A_NUM_ST_RPS * 17)
#define VDPU384A_PS_SIZE		ALIGN(VDPU384A_PS_BITS + 64, 128)

struct vdpu384a_hevc_param_set {
	u32 info[VDPU384A_PS_SIZE / 8 / 4];
} __packed;

/* Data structure describing auxiliary buffer format. */
struct vdpu384a_hevc_priv_tbl {
	struct vdpu384a_hevc_param_set param_set;
	struct scaling_factor scaling_list;
} __packed;

struct vdpu384a_hevc_ctx {
	struct rkvdec_aux_buf			priv_tbl;
	struct v4l2_ctrl_hevc_scaling_matrix	scaling_matrix_cache;
	struct vdpu384a_regs_h26x		regs;
};

struct vdpu384a_hevc_st_ref {
	s32 delta_poc;
	bool used;
};

static bool rkvdec_hevc_dpb_idx_is_used(const u8 *list, u8 num, u32 idx)
{
	u32 i;

	for (i = 0; i < num && i < V4L2_HEVC_DPB_ENTRIES_NUM_MAX; i++) {
		if (list[i] == idx)
			return true;
	}

	return false;
}

/* Keep the closest pictures first, as in a short term reference picture set */
static void rkvdec_hevc_insert_st_ref(struct vdpu384a_hevc_st_ref *refs, u32 *num,
				      s32 delta_poc, bool used)
{
	u32 i = *num;

	while (i > 0 && abs(refs[i - 1].delta_poc) > abs(delta_poc)) {
		refs[i] = refs[i - 1];
		i--;
	}

	refs[i].delta_poc = delta_poc;
	refs[i].used = used;
	(*num)++;
}

/*
 * The hardware wants the short term reference picture set of the picture,
 * be it one of the SPS or the one of the slice header. The stateless HEVC
 * controls carry neither which one is used nor the one of the slice header,
 * but what results from it: the short term pictures kept in the DPB, and
 * which of them the picture refers to. Write the set back from that.
 */
static void assemble_hw_st_rps(struct rkvdec_hevc_run *run, u32 *info)
{
	const struct v4l2_ctrl_hevc_decode_params *dec_params = run->decode_params;
	const struct v4l2_hevc_dpb_entry *dpb = dec_params->dpb;
	struct vdpu384a_hevc_st_ref neg[V4L2_HEVC_DPB_ENTRIES_NUM_MAX];
	struct vdpu384a_hevc_st_ref pos[V4L2_HEVC_DPB_ENTRIES_NUM_MAX];
	u32 num_dpb = min(dec_params->num_active_dpb_entries,
			  ARRAY_SIZE(dec_params->dpb));
	u32 num_neg = 0;
	u32 num_pos = 0;
	bool used;
	u32 i;

	for (i = 0; i < num_dpb; i++) {
		s32 delta_poc = dpb[i].pic_order_cnt_val - dec_params->pic_order_cnt_val;

		if (dpb[i].flags & V4L2_HEVC_DPB_ENTRY_LONG_TERM_REFERENCE)
			continue;

		if (delta_poc < 0) {
			used = rkvdec_hevc_dpb_idx_is_used(dec_params->poc_st_curr_before,
							   dec_params->num_poc_st_curr_before,
							   i);
			rkvdec_hevc_insert_st_ref(neg, &num_neg, delta_poc, used);
		} else if (delta_poc > 0) {
			used = rkvdec_hevc_dpb_idx_is_used(dec_params->poc_st_curr_after,
							   dec_params->num_poc_st_curr_after,
							   i);
			rkvdec_hevc_insert_st_ref(pos, &num_pos, delta_poc, used);
		}
	}

	/* The farthest pictures are the ones to leave out if there are too many */
	num_neg = min(num_neg, VDPU384A_NUM_ST_RPS);
	num_pos = min(num_pos, VDPU384A_NUM_ST_RPS - num_neg);

	rkvdec_set_bw_field(info, PS_ST_REF_NUM_NEGATIVE, num_neg);
	rkvdec_set_bw_field(info, PS_ST_REF_NUM_POSITIVE, num_pos);

	for (i = 0; i < num_neg; i++) {
		rkvdec_set_bw_field(info, PS_ST_REF_DELTA_POC(i), neg[i].delta_poc);
		rkvdec_set_bw_field(info, PS_ST_REF_USED(i), neg[i].used);
	}

	for (i = 0; i < num_pos; i++) {
		rkvdec_set_bw_field(info, PS_ST_REF_DELTA_POC(num_neg + i),
				    pos[i].delta_poc);
		rkvdec_set_bw_field(info, PS_ST_REF_USED(num_neg + i), pos[i].used);
	}
}

static void assemble_hw_lt_rps(struct rkvdec_hevc_run *run, u32 *info)
{
	u32 num = min(run->sps->num_long_term_ref_pics_sps, VDPU384A_NUM_LT_RPS);
	u32 i;

	if (!run->ext_sps_lt_rps)
		return;

	for (i = 0; i < num; i++) {
		rkvdec_set_bw_field(info, PS_LT_REF_PIC_POC_LSB(i),
				    run->ext_sps_lt_rps[i].lt_ref_pic_poc_lsb_sps);
		rkvdec_set_bw_field(info, PS_LT_REF_USED_BY_CURR_PIC(i),
				    !!(run->ext_sps_lt_rps[i].flags &
				       V4L2_HEVC_EXT_SPS_LT_RPS_FLAG_USED_LT));
	}
}

static void assemble_hw_param_set(struct rkvdec_ctx *ctx,
				  struct rkvdec_hevc_run *run)
{
	struct vdpu384a_hevc_ctx *hevc_ctx = ctx->priv;
	struct vdpu384a_hevc_priv_tbl *priv_tbl = hevc_ctx->priv_tbl.cpu;
	struct vdpu384a_hevc_param_set *hw_ps = &priv_tbl->param_set;

	memset(hw_ps, 0, sizeof(*hw_ps));

	rkvdec_vdpu383_hevc_fill_param_set(run, hw_ps->info);
	assemble_hw_lt_rps(run, hw_ps->info);
	assemble_hw_st_rps(run, hw_ps->info);
}

static void rkvdec_write_regs(struct rkvdec_ctx *ctx)
{
	struct rkvdec_dev *rkvdec = ctx->dev;
	struct vdpu384a_hevc_ctx *hevc_ctx = ctx->priv;

	rkvdec_memcpy_toio(rkvdec->regs + VDPU383_OFFSET_COMMON_REGS,
			   &hevc_ctx->regs.common,
			   sizeof(hevc_ctx->regs.common));
	rkvdec_memcpy_toio(rkvdec->regs + VDPU383_OFFSET_COMMON_ADDR_REGS,
			   &hevc_ctx->regs.common_addr,
			   sizeof(hevc_ctx->regs.common_addr));
	rkvdec_memcpy_toio(rkvdec->regs + VDPU383_OFFSET_CODEC_PARAMS_REGS,
			   &hevc_ctx->regs.h26x_params,
			   sizeof(hevc_ctx->regs.h26x_params));
	rkvdec_memcpy_toio(rkvdec->regs + VDPU383_OFFSET_CODEC_ADDR_REGS,
			   &hevc_ctx->regs.h26x_addr,
			   sizeof(hevc_ctx->regs.h26x_addr));
}

static void config_registers(struct rkvdec_ctx *ctx,
			     struct rkvdec_hevc_run *run)
{
	const struct v4l2_ctrl_hevc_decode_params *dec_params = run->decode_params;
	struct vdpu384a_hevc_ctx *hevc_ctx = ctx->priv;
	const struct v4l2_ctrl_hevc_sps *sps = run->sps;
	dma_addr_t priv_start_addr = hevc_ctx->priv_tbl.dma;
	const struct v4l2_pix_format_mplane *dst_fmt;
	struct vb2_v4l2_buffer *src_buf = run->base.bufs.src;
	struct vb2_v4l2_buffer *dst_buf = run->base.bufs.dst;
	struct vdpu384a_regs_h26x *regs = &hevc_ctx->regs;
	dma_addr_t rlc_addr;
	dma_addr_t dst_addr;
	u32 hor_virstride;
	u32 ver_virstride;
	u32 y_virstride;
	u32 offset;
	u32 pixels;
	u32 i;

	memset(regs, 0, sizeof(*regs));

	/* Set HEVC mode */
	regs->common.reg008_dec_mode = VDPU383_MODE_HEVC;
	regs->common.reg020_cabac_error_en_lowbits = VDPU384A_HEVC_CABAC_ERROR_EN_LOW;
	regs->common.reg021_cabac_error_en_highbits = VDPU384A_HEVC_CABAC_ERROR_EN_HIGH;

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
	for (i = 0; i < ARRAY_SIZE(dec_params->dpb) - 1; i++) {
		struct vb2_buffer *vb_buf = get_ref_buf(ctx, run, i);
		dma_addr_t buf_dma;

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

	if (sps->flags & V4L2_HEVC_SPS_FLAG_SCALING_LIST_ENABLED) {
		/* Set scaling matrix */
		offset = offsetof(struct vdpu384a_hevc_priv_tbl, scaling_list);
		regs->common_addr.reg132_scanlist_addr = priv_start_addr + offset;
	}

	/* Set hw parameter set address */
	offset = offsetof(struct vdpu384a_hevc_priv_tbl, param_set);
	regs->common_addr.reg131_gbl_base = priv_start_addr + offset;
	regs->h26x_params.reg067_global_len = sizeof(struct vdpu384a_hevc_param_set) / 16;

	rkvdec_write_regs(ctx);
}

static int rkvdec_hevc_validate_sps(struct rkvdec_ctx *ctx,
				    const struct v4l2_ctrl_hevc_sps *sps)
{
	if (sps->chroma_format_idc != 1)
		/* Only 4:2:0 is supported */
		return -EINVAL;

	if (sps->bit_depth_luma_minus8 != sps->bit_depth_chroma_minus8)
		/* Luma and chroma bit depth mismatch */
		return -EINVAL;

	if (sps->bit_depth_luma_minus8 != 0 && sps->bit_depth_luma_minus8 != 2)
		/* Only 8-bit and 10-bit are supported */
		return -EINVAL;

	if (sps->pic_width_in_luma_samples > ctx->coded_fmt.fmt.pix_mp.width ||
	    sps->pic_height_in_luma_samples > ctx->coded_fmt.fmt.pix_mp.height)
		return -EINVAL;

	return 0;
}

static int rkvdec_hevc_start(struct rkvdec_ctx *ctx)
{
	struct rkvdec_dev *rkvdec = ctx->dev;
	struct vdpu384a_hevc_priv_tbl *priv_tbl;
	struct vdpu384a_hevc_ctx *hevc_ctx;
	struct v4l2_ctrl *ctrl;
	int ret;

	ctrl = v4l2_ctrl_find(&ctx->ctrl_hdl,
			      V4L2_CID_STATELESS_HEVC_SPS);
	if (!ctrl)
		return -EINVAL;

	ret = rkvdec_hevc_validate_sps(ctx, ctrl->p_new.p_hevc_sps);
	if (ret)
		return ret;

	hevc_ctx = kzalloc_obj(*hevc_ctx);
	if (!hevc_ctx)
		return -ENOMEM;

	priv_tbl = dma_alloc_coherent(rkvdec->dev, sizeof(*priv_tbl),
				      &hevc_ctx->priv_tbl.dma, GFP_KERNEL);
	if (!priv_tbl) {
		ret = -ENOMEM;
		goto err_free_ctx;
	}

	hevc_ctx->priv_tbl.size = sizeof(*priv_tbl);
	hevc_ctx->priv_tbl.cpu = priv_tbl;

	ctx->priv = hevc_ctx;
	return 0;

err_free_ctx:
	kfree(hevc_ctx);
	return ret;
}

static void rkvdec_hevc_stop(struct rkvdec_ctx *ctx)
{
	struct vdpu384a_hevc_ctx *hevc_ctx = ctx->priv;
	struct rkvdec_dev *rkvdec = ctx->dev;

	dma_free_coherent(rkvdec->dev, hevc_ctx->priv_tbl.size,
			  hevc_ctx->priv_tbl.cpu, hevc_ctx->priv_tbl.dma);
	kfree(hevc_ctx);
}

static int rkvdec_hevc_run(struct rkvdec_ctx *ctx)
{
	struct rkvdec_dev *rkvdec = ctx->dev;
	struct rkvdec_hevc_run run;
	struct vdpu384a_hevc_ctx *hevc_ctx = ctx->priv;
	struct vdpu384a_hevc_priv_tbl *tbl = hevc_ctx->priv_tbl.cpu;
	u32 timeout_threshold;

	rkvdec_hevc_run_preamble(ctx, &run);

	/*
	 * The long term reference pictures of the SPS are only known from
	 * their control. As on the VDPU383, fail the picture if it is missing.
	 */
	if (!ctx->has_sps_lt_rps && run.sps->num_long_term_ref_pics_sps) {
		dev_err_ratelimited(rkvdec->dev, "Long term RPS not set\n");
		return -EINVAL;
	}

	rkvdec_hevc_assemble_hw_scaling_list(ctx, &run, &tbl->scaling_list,
					     &hevc_ctx->scaling_matrix_cache);
	assemble_hw_param_set(ctx, &run);

	config_registers(ctx, &run);

	rkvdec_run_postamble(ctx, &run.base);

	timeout_threshold = hevc_ctx->regs.common.reg013_core_timeout_threshold;
	rkvdec_schedule_watchdog(rkvdec, timeout_threshold);

	/* Start decoding! */
	writel(timeout_threshold, rkvdec->link + VDPU383_LINK_TIMEOUT_THRESHOLD);
	writel(VDPU383_IP_CRU_MODE, rkvdec->link + VDPU383_LINK_IP_ENABLE);
	writel(VDPU383_DEC_E_BIT, rkvdec->link + VDPU383_LINK_DEC_ENABLE);

	return 0;
}

static int rkvdec_hevc_try_ctrl(struct rkvdec_ctx *ctx, struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_STATELESS_HEVC_SPS)
		return rkvdec_hevc_validate_sps(ctx, ctrl->p_new.p_hevc_sps);

	return 0;
}

const struct rkvdec_coded_fmt_ops rkvdec_vdpu384a_hevc_fmt_ops = {
	.adjust_fmt = rkvdec_hevc_adjust_fmt,
	.start = rkvdec_hevc_start,
	.stop = rkvdec_hevc_stop,
	.run = rkvdec_hevc_run,
	.try_ctrl = rkvdec_hevc_try_ctrl,
	.get_image_fmt = rkvdec_hevc_get_image_fmt,
};
