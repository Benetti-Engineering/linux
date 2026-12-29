/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Rockchip Video Decoder VDPU384A driver registers description
 *
 * The VDPU384A has the register blocks of the VDPU383 at the same offsets
 * and the same link registers. Only what differs is described here.
 */

#ifndef _RKVDEC_VDPU384A_REGS_H_
#define _RKVDEC_VDPU384A_REGS_H_

#include <linux/types.h>

#include "rkvdec-vdpu383-regs.h"

/* Where the reference pictures come from */
#define VDPU384A_DPB_DATA_SEL_FBC		0
#define VDPU384A_DPB_DATA_SEL_PP_MAIN		1
#define VDPU384A_DPB_DATA_SEL_SCALE_DOWN	2

/* What the main post-processing channel writes */
#define VDPU384A_PP_M_OUTPUT_OFF		0
#define VDPU384A_PP_M_OUTPUT_RASTER		1
#define VDPU384A_PP_M_OUTPUT_TILE4X4		2
#define VDPU384A_PP_M_OUTPUT_AFBC		3

#define VDPU384A_H264_CABAC_ERROR_EN_LOW	0xfffedfff
#define VDPU384A_H264_CABAC_ERROR_EN_HIGH	0x0ffbf9ff
#define VDPU384A_HEVC_CABAC_ERROR_EN_LOW	0xffffffff
#define VDPU384A_HEVC_CABAC_ERROR_EN_HIGH	0x3ff3f9ff

#define VDPU384A_RD_OUTSTANDING			32
#define VDPU384A_WR_OUTSTANDING			250

struct vdpu384a_regs_common {
	u32 reg008_dec_mode;

	struct {
		u32 dpb_output_dis			: 1;
		u32 dpb_data_sel			: 2;
		u32 reserve0				: 1;
		u32 low_latency_en			: 1;
		u32 scale_down_en			: 1;
		u32 reserve1				: 1;
		u32 pix_range_det_e			: 1;
		u32 av1_fgs_en				: 1;
		u32 reserve2				: 3;
		u32 scale_down_ratio			: 1;
		u32 scale_down_10bitto8bit_en		: 1;
		u32 line_irq_en				: 3;
		u32 out_cbcr_swap			: 1;
		u32 dpb_rkfbc_force_uncompress		: 1;
		u32 dpb_rkfbc_sparse_mode		: 1;
		u32 reserve3				: 1;
		u32 pp_m_fbc32x8_force_uncompress	: 1;
		u32 pp_m_fbc32x8_sparse_mode		: 1;
		u32 inter_max_mv_detect_en		: 1;
		u32 pp_m_output_mode			: 2;
		u32 reserve4				: 6;
	} reg009_important_en;

	struct {
		u32 strmd_auto_gating_e		: 1;
		u32 inter_auto_gating_e		: 1;
		u32 intra_auto_gating_e		: 1;
		u32 transd_auto_gating_e	: 1;
		u32 recon_auto_gating_e		: 1;
		u32 filterd_auto_gating_e	: 1;
		u32 bus_auto_gating_e		: 1;
		u32 ctrl_auto_gating_e		: 1;
		u32 rcb_auto_gating_e		: 1;
		u32 err_prc_auto_gating_e	: 1;
		u32 reserve0			: 22;
	} reg010_block_gating_en;

	struct {
		u32 frame_irq_dis		: 1;
		u32 reserve0			: 8;
		u32 dec_timeout_dis		: 1;
		u32 reserve1			: 6;
		u32 rd_outstanding		: 8;
		u32 wr_outstanding		: 8;
	} reg011_cfg_para;

	u32 reg012_cache_hash_mask;
	u32 reg013_core_timeout_threshold;
	u32 reg014_line_irq_ctrl;
	u32 reg015_irq_sta;

	struct {
		u32 error_proc_disable		: 1;
		u32 reserve0			: 3;
		u32 error_proc_mode		: 1;
		u32 reserve1			: 3;
		u32 error_spread_disable	: 1;
		u32 error_fill_mode		: 1;
		u32 reserve2			: 14;
		u32 roi_error_ctu_cal_en	: 1;
		u32 reserve3			: 7;
	} reg016_error_ctrl_set;

	u32 reg017_err_roi_ctu_offset_start;
	u32 reg018_err_roi_ctu_offset_end;
	u32 reg019_error_ref_info;
	u32 reg020_cabac_error_en_lowbits;
	u32 reg021_cabac_error_en_highbits;
	u32 reg022_reserved;
	u32 reg023_invalid_pixel_fill;
	u32 reg024_027_reserved[4];
	u32 reg028_debug_perf_latency_ctrl0;
	u32 reg029_debug_perf_latency_ctrl1;
	u32 reg030_qos_ctrl;
};

struct vdpu384a_regs_common_addr {
	u32 reg128_strm_base;
	u32 reg129_stream_buf_st_base;
	u32 reg130_stream_buf_end_base;
	u32 reg131_gbl_base;
	u32 reg132_scanlist_addr;
	u32 reg133_scale_down_base;
	u32 reg134_fgs_base;
	u32 reg135_pp_m_decout_base;
	u32 reg136_pp_m_fbc32x8_payload_offset;
	u32 reg137_139_reserved[3];

	struct rcb_info reg140_162_rcb_info[11];
};

struct vdpu384a_regs_h26x_params {
	u32 reg064_start_decoder;
	u32 reg065_strm_start_bit;
	u32 reg066_stream_len;
	u32 reg067_global_len;
	u32 reg068_dpb_hor_virstride;
	u32 reg069_070_reserved[2];
	u32 reg071_scl_ref_hor_virstride;
	u32 reg072_scl_ref_raster_uv_hor_virstride;
	u32 reg073_scl_ref_virstride;
	u32 reg074_fgs_ref_hor_virstride;
	u32 reg075_076_reserved[2];
	u32 reg077_pp_m_hor_stride;
	u32 reg078_pp_m_uv_hor_stride;
	u32 reg079_pp_m_y_virstride;
	u32 reg080_error_ref_hor_virstride;
	u32 reg081_error_ref_raster_uv_hor_virstride;
	u32 reg082_error_ref_virstride;

	struct {
		u32 hor_virstride;
		u32 raster_uv_hor_virstride;
		u32 virstride;
	} reg083_106_ref_stride[8];
};

struct vdpu384a_regs_h26x {
	struct vdpu384a_regs_common		common;		/* 8-30 */
	struct vdpu384a_regs_h26x_params	h26x_params;	/* 64-106 */
	struct vdpu384a_regs_common_addr	common_addr;	/* 128-136, 140-161 */
	struct vdpu383_regs_h26x_addr		h26x_addr;	/* 168-185, 192-210, 216-232 */
} __packed;

#endif /* _RKVDEC_VDPU384A_REGS_H_ */
