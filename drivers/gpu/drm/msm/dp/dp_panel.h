/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2012-2020, The Linux Foundation. All rights reserved.
 */

#ifndef _DP_PANEL_H_
#define _DP_PANEL_H_

#include <drm/drm_modes.h>
#include <drm/msm_drm.h>
#include <drm/display/drm_dsc.h>

#include "dp_aux.h"
#include "dp_link.h"

struct edid;

/*
 * Compressed-stream parameters for the DP controller, derived from the
 * DSC configuration and the link once a mode has been selected.
 */
struct msm_dp_dsc_params {
	u32 pclk_factor;	/* pixels per clock: 2 (wide bus) or 4 */
	u32 slice_per_pkt;	/* slices per compressed line packet */
	u32 bytes_per_pkt;	/* compressed bytes per slice per line */
	u32 eol_byte_num;	/* padding bytes to a 3-byte line boundary */
	u32 dto_n;		/* data throttle: dto_n of dto_d clocks carry data */
	u32 dto_d;
	u32 pclk_per_line;	/* DTO count: data clocks per line minus one */
	u32 extra_width;	/* extra clocks the interface adds to a line */
	u32 tgt_bpp;		/* compressed bits per pixel (integer) */
	u32 compress_ratio;	/* source bpp / target bpp, in percent */
};

struct msm_dp_display_mode {
	struct drm_display_mode drm_mode;
	u32 bpp;
	bool dsc_en;
	struct drm_dsc_config dsc;
	struct msm_dp_dsc_params dsc_params;
	u32 h_active_low;
	u32 v_active_low;
	bool out_fmt_is_yuv_420;
};

struct msm_dp_panel_psr {
	u8 version;
	u8 capabilities;
};

struct msm_dp_panel {
	/* dpcd raw data */
	u8 dpcd[DP_RECEIVER_CAP_SIZE];
	u8 downstream_ports[DP_MAX_DOWNSTREAM_PORTS];
	u8 dsc_dpcd[DP_DSC_RECEIVER_CAP_SIZE];
	u8 fec_dpcd;
	/* external sink decodes DSC and FEC, the DP prerequisite for DSC */
	bool dsc_capable;
	bool fec_capable;

	struct msm_dp_link_info link_info;
	struct drm_connector *connector;
	struct msm_dp_display_mode msm_dp_mode;
	struct msm_dp_panel_psr psr_cap;
	bool video_test;
	bool vsc_sdp_supported;
	/* Valid bandwidth limits, independent of optional feature reads. */
	bool link_caps_valid;
	/* All capability reads completed; eDP can reuse the full cache. */
	bool caps_cached;
	u32 hw_revision;

	u32 max_bw_code;
};

int msm_dp_panel_init_panel_info(struct msm_dp_panel *msm_dp_panel,
				 const struct drm_display_mode *adjusted_mode,
				 u32 bpp);
int msm_dp_panel_deinit(struct msm_dp_panel *msm_dp_panel);
int msm_dp_panel_timing_cfg(struct msm_dp_panel *msm_dp_panel, bool wide_bus_en);
int msm_dp_panel_read_link_caps(struct msm_dp_panel *msm_dp_panel,
				struct drm_connector *connector);
u32 msm_dp_panel_get_mode_bpp(struct msm_dp_panel *msm_dp_panel, u32 mode_max_bpp,
			u32 mode_pclk_khz);
void msm_dp_panel_handle_sink_request(struct msm_dp_panel *msm_dp_panel,
				      const struct drm_edid *drm_edid);
void msm_dp_panel_tpg_config(struct msm_dp_panel *msm_dp_panel, bool enable);

/* DSC over DP: 8 bpc RGB compressed 3:1, as validated by the vendor driver */
#define MSM_DP_DSC_SRC_BPP	24
#define MSM_DP_DSC_TGT_BPP	8

int msm_dp_panel_dsc_prepare(struct msm_dp_panel *msm_dp_panel,
			     const struct drm_display_mode *mode,
			     unsigned int min_slices,
			     struct drm_dsc_config *dsc,
			     struct msm_dp_dsc_params *params);
u64 msm_dp_panel_dsc_link_rate_khz(const struct msm_dp_panel *msm_dp_panel,
				   const struct drm_display_mode *mode,
				   const struct msm_dp_dsc_params *params);
void msm_dp_panel_dsc_config(struct msm_dp_panel *msm_dp_panel, bool enable);
void msm_dp_panel_dsc_link_disable(struct msm_dp_panel *msm_dp_panel);
void msm_dp_panel_dsc_update_pps(struct msm_dp_panel *msm_dp_panel);
void msm_dp_panel_stream_off(struct msm_dp_panel *msm_dp_panel);
void msm_dp_panel_clear_dsc_dto(struct msm_dp_panel *msm_dp_panel);

void msm_dp_panel_enable_vsc_sdp(struct msm_dp_panel *msm_dp_panel, const struct dp_sdp *vsc_sdp);
void msm_dp_panel_disable_vsc_sdp(struct msm_dp_panel *msm_dp_panel);
void msm_dp_panel_enable_hdr_sdp(struct msm_dp_panel *msm_dp_panel,
				 const struct dp_sdp *hdr_sdp);
void msm_dp_panel_disable_hdr_sdp(struct msm_dp_panel *msm_dp_panel);

/**
 * is_link_rate_valid() - validates the link rate
 * @bw_code: link rate requested by the sink
 *
 * Returns: true if the requested link rate is supported.
 */
static inline bool is_link_rate_valid(u32 bw_code)
{
	return (bw_code == DP_LINK_BW_1_62 ||
		bw_code == DP_LINK_BW_2_7 ||
		bw_code == DP_LINK_BW_5_4 ||
		bw_code == DP_LINK_BW_8_1);
}

/**
 * is_lane_count_valid() - validates the lane count
 * @lane_count: lane count requested by the sink
 *
 * Returns: true if the requested lane count is supported.
 */
static inline bool is_lane_count_valid(u32 lane_count)
{
	return (lane_count == 1 ||
		lane_count == 2 ||
		lane_count == 4);
}

struct msm_dp_panel *msm_dp_panel_get(struct device *dev, struct drm_dp_aux *aux,
			      struct msm_dp_link *link,
			      void __iomem *link_base,
			      void __iomem *p0_base);
#endif /* _DP_PANEL_H_ */
