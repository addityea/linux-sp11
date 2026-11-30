// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2012-2020, The Linux Foundation. All rights reserved.
 */

#include "dp_panel.h"
#include "dp_reg.h"
#include "dp_utils.h"

#include <linux/moduleparam.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_edid.h>
#include <drm/drm_of.h>
#include <drm/drm_print.h>

#include <linux/dmi.h>

#include <linux/io.h>
#include <linux/math64.h>
#include <linux/types.h>
#include <linux/unaligned.h>

#define DP_INTF_CONFIG_DATABUS_WIDEN     BIT(4)

struct msm_dp_panel_private {
	struct device *dev;
	struct drm_device *drm_dev;
	struct msm_dp_panel msm_dp_panel;
	struct drm_dp_aux *aux;
	struct msm_dp_link *link;
	void __iomem *link_base;
	void __iomem *p0_base;
	bool panel_on;
};

static inline u32 msm_dp_read_link(struct msm_dp_panel_private *panel, u32 offset)
{
	return readl_relaxed(panel->link_base + offset);
}

static inline void msm_dp_write_link(struct msm_dp_panel_private *panel,
			       u32 offset, u32 data)
{
	/*
	 * To make sure link reg writes happens before any other operation,
	 * this function uses writel() instread of writel_relaxed()
	 */
	writel(data, panel->link_base + offset);
}

static inline void msm_dp_write_p0(struct msm_dp_panel_private *panel,
			       u32 offset, u32 data)
{
	/*
	 * To make sure interface reg writes happens before any other operation,
	 * this function uses writel() instread of writel_relaxed()
	 */
	writel(data, panel->p0_base + offset);
}

static inline u32 msm_dp_read_p0(struct msm_dp_panel_private *panel,
			       u32 offset)
{
	/*
	 * To make sure interface reg writes happens before any other operation,
	 * this function uses writel() instread of writel_relaxed()
	 */
	return readl_relaxed(panel->p0_base + offset);
}

static bool msm_dp_panel_read_psr_cap(struct msm_dp_panel_private *panel)
{
	ssize_t rlen;
	struct msm_dp_panel *msm_dp_panel;

	msm_dp_panel = &panel->msm_dp_panel;

	/* edp sink */
	if (msm_dp_panel->dpcd[DP_EDP_CONFIGURATION_CAP]) {
		rlen = drm_dp_dpcd_read(panel->aux, DP_PSR_SUPPORT,
				&msm_dp_panel->psr_cap, sizeof(msm_dp_panel->psr_cap));
		if (rlen == sizeof(msm_dp_panel->psr_cap)) {
			drm_dbg_dp(panel->drm_dev,
				"psr version: 0x%x, psr_cap: 0x%x\n",
				msm_dp_panel->psr_cap.version,
				msm_dp_panel->psr_cap.capabilities);
		} else {
			memset(&msm_dp_panel->psr_cap, 0, sizeof(msm_dp_panel->psr_cap));
			DRM_ERROR("failed to read psr info, rlen=%zd\n", rlen);
			return false;
		}
	}

	return true;
}

/*
 * DSC over DisplayPort needs the sink to decode both DSC and FEC. The
 * capabilities are only read for external sinks; the internal eDP panel
 * keeps its existing uncompressed path.
 */
static void msm_dp_panel_read_dsc_caps(struct msm_dp_panel_private *panel,
				       bool is_edp)
{
	struct msm_dp_panel *msm_dp_panel = &panel->msm_dp_panel;
	int rc;

	msm_dp_panel->dsc_capable = false;
	msm_dp_panel->fec_capable = false;
	msm_dp_panel->fec_dpcd = 0;
	memset(msm_dp_panel->dsc_dpcd, 0, sizeof(msm_dp_panel->dsc_dpcd));

	if (is_edp || msm_dp_panel->dpcd[DP_DPCD_REV] < DP_DPCD_REV_14)
		return;

	rc = drm_dp_dpcd_read_byte(panel->aux, DP_FEC_CAPABILITY,
				   &msm_dp_panel->fec_dpcd);
	if (rc) {
		drm_dbg_dp(panel->drm_dev, "fec capability read failed %d\n", rc);
		return;
	}

	rc = drm_dp_dpcd_read_data(panel->aux, DP_DSC_SUPPORT,
				   msm_dp_panel->dsc_dpcd,
				   sizeof(msm_dp_panel->dsc_dpcd));
	if (rc) {
		drm_dbg_dp(panel->drm_dev, "dsc capability read failed %d\n", rc);
		return;
	}

	msm_dp_panel->fec_capable = drm_dp_sink_supports_fec(msm_dp_panel->fec_dpcd);
	msm_dp_panel->dsc_capable = msm_dp_panel->fec_capable &&
		drm_dp_sink_supports_dsc(msm_dp_panel->dsc_dpcd);

	drm_dbg_dp(panel->drm_dev, "fec_dpcd=0x%02x dsc_dpcd=%*ph\n",
		   msm_dp_panel->fec_dpcd,
		   (int)sizeof(msm_dp_panel->dsc_dpcd), msm_dp_panel->dsc_dpcd);
	drm_dbg_dp(panel->drm_dev, "dsc_capable=%d fec_capable=%d\n",
		   msm_dp_panel->dsc_capable, msm_dp_panel->fec_capable);
}

static int msm_dp_panel_read_dpcd(struct msm_dp_panel *msm_dp_panel,
				  bool *caps_valid)
{
	int rc, max_lttpr_lanes, max_lttpr_rate;
	struct msm_dp_panel_private *panel;
	struct msm_dp_link_info *link_info;
	struct msm_dp_link *link;
	u8 *dpcd, major, minor;

	panel = container_of(msm_dp_panel, struct msm_dp_panel_private, msm_dp_panel);
	dpcd = msm_dp_panel->dpcd;
	rc = drm_dp_read_dpcd_caps(panel->aux, dpcd);
	if (rc)
		return rc;

	/*
	 * for some reason the ATNA30DW01-1 OLED panel in the Surface Pro 11
	 * reports a max link rate of 0 in the DPCD. Fix it to match the
	 * EDPOverrideDPCDCaps string found in the ACPI DSDT
	 */
	if (dpcd[DP_MAX_LINK_RATE] == 0 &&
	    dmi_match(DMI_SYS_VENDOR, "Microsoft Corporation") &&
	    dmi_match(DMI_PRODUCT_NAME, "Microsoft Surface Pro, 11th Edition")) {
		dpcd[1] = DP_LINK_BW_8_1;
	}

	*caps_valid = true;
	if (dpcd[DP_DPCD_REV] >= DP_DPCD_REV_13) {
		u8 rx_feature;

		rc = drm_dp_dpcd_read_byte(panel->aux, DP_DPRX_FEATURE_ENUMERATION_LIST,
					   &rx_feature);
		if (rc) {
			/* Retry discovery rather than caching a failed optional read. */
			*caps_valid = false;
		} else {
			msm_dp_panel->vsc_sdp_supported =
				rx_feature & DP_VSC_SDP_EXT_FOR_COLORIMETRY_SUPPORTED;
		}
	}
	link_info = &msm_dp_panel->link_info;
	link_info->revision = dpcd[DP_DPCD_REV];
	major = (link_info->revision >> 4) & 0x0f;
	minor = link_info->revision & 0x0f;

	link = panel->link;
	drm_dbg_dp(panel->drm_dev, "max_lanes=%d max_link_rate=%d\n",
		   link->max_dp_lanes, link->max_dp_link_rate);

	max_lttpr_lanes = drm_dp_lttpr_max_lane_count(link->lttpr_common_caps);
	max_lttpr_rate = drm_dp_lttpr_max_link_rate(link->lttpr_common_caps);

	/* eDP sink */
	if (msm_dp_panel->dpcd[DP_EDP_CONFIGURATION_CAP]) {
		u8 edp_rev;

		rc = drm_dp_dpcd_read_byte(panel->aux, DP_EDP_DPCD_REV, &edp_rev);
		if (rc)
			return rc;

		drm_dbg_dp(panel->drm_dev, "edp_rev=0x%x\n", edp_rev);

		/* For eDP v1.4+, parse the SUPPORTED_LINK_RATES table */
		if (edp_rev >= DP_EDP_14) {
			__le16 rates[DP_MAX_SUPPORTED_RATES];
			int i;

			rc = drm_dp_dpcd_read_data(panel->aux, DP_SUPPORTED_LINK_RATES,
						   rates, sizeof(rates));
			if (rc)
				return rc;

			/* Find index of max supported link rate that does not exceed dtsi limits */
			for (i = 0; i < ARRAY_SIZE(rates); i++) {
				/*
				 * The value from the DPCD multiplied by 200 gives
				 * the link rate in kHz. Divide by 10 to convert to
				 * symbol rate, accounting for 8b/10b encoding.
				 */
				u32 rate = (le16_to_cpu(rates[i]) * 200) / 10;

				if (!rate)
					break;

				drm_dbg_dp(panel->drm_dev,
					   "SUPPORTED_LINK_RATES[%d]: %d\n", i, rate);

				/*
				 * Limit link rate from link-frequencies of endpoint
				 * property of dtsi
				 */
				if (rate > link->max_dp_link_rate)
					break;

				/* Limit link rate from LTTPR capabilities, if any */
				if (max_lttpr_rate && rate > max_lttpr_rate)
					break;

				link_info->rate = rate;
				link_info->supported_rates[i] = rate;
				link_info->rate_set = i;
			}
		}
	}

	/* Fall back on MAX_LINK_RATE/LINK_BW_SET (DP, eDP <= v1.3) */
	if (!link_info->rate) {
		link_info->rate = drm_dp_max_link_rate(dpcd);

		/* Limit link rate from link-frequencies of endpoint property of dtsi */
		if (link_info->rate > link->max_dp_link_rate)
			link_info->rate = link->max_dp_link_rate;

		/* Limit link rate from LTTPR capabilities, if any */
		if (max_lttpr_rate && max_lttpr_rate < link_info->rate)
			link_info->rate = max_lttpr_rate;
	}

	link_info->num_lanes = drm_dp_max_lane_count(dpcd);

	/* Limit data lanes from data-lanes of endpoint property of dtsi */
	if (link_info->num_lanes > link->max_dp_lanes)
		link_info->num_lanes = link->max_dp_lanes;

	/* Limit data lanes from LTTPR capabilities, if any */
	if (max_lttpr_lanes && max_lttpr_lanes < link_info->num_lanes)
		link_info->num_lanes = max_lttpr_lanes;

	drm_dbg_dp(panel->drm_dev, "version: %d.%d\n", major, minor);
	drm_dbg_dp(panel->drm_dev, "link_rate=%d\n", link_info->rate);
	drm_dbg_dp(panel->drm_dev, "link_rate_set=%d\n", link_info->rate_set);
	drm_dbg_dp(panel->drm_dev, "lane_count=%d\n", link_info->num_lanes);

	if (drm_dp_enhanced_frame_cap(dpcd))
		link_info->capabilities |= DP_LINK_CAP_ENHANCED_FRAMING;

	if (!msm_dp_panel_read_psr_cap(panel))
		*caps_valid = false;

	return 0;
}

static int msm_dp_panel_read_link_rate_set(struct msm_dp_panel_private *panel)
{
	struct msm_dp_link_info *link_info = &panel->msm_dp_panel.link_info;
	u8 bw_set;
	int ret;

	if (!link_info->supported_rates[0])
		return 0;

	/* LINK_BW_SET is configuration state, not a cached capability. */
	ret = drm_dp_dpcd_read_byte(panel->aux, DP_LINK_BW_SET, &bw_set);
	if (ret)
		return ret;

	link_info->use_rate_set = !bw_set;
	drm_dbg_dp(panel->drm_dev, "use_rate_set=%d\n", link_info->use_rate_set);
	return 0;
}

static u32 msm_dp_panel_get_supported_bpp(struct msm_dp_panel *msm_dp_panel,
		u32 mode_edid_bpp, u32 mode_pclk_khz)
{
	const struct msm_dp_link_info *link_info;
	const u32 max_supported_bpp = 30, min_supported_bpp = 18;
	u32 bpp, data_rate_khz;

	bpp = min(mode_edid_bpp, max_supported_bpp);

	link_info = &msm_dp_panel->link_info;
	data_rate_khz = link_info->num_lanes * link_info->rate * 8;

	do {
		if (mode_pclk_khz * bpp <= data_rate_khz)
			return bpp;
		bpp -= 6;
	} while (bpp > min_supported_bpp);

	return min_supported_bpp;
}

int msm_dp_panel_read_link_caps(struct msm_dp_panel *msm_dp_panel,
				struct drm_connector *connector)
{
	int rc, bw_code;
	int count;
	bool caps_valid;
	struct msm_dp_panel_private *panel;

	if (!msm_dp_panel || !connector) {
		DRM_ERROR("invalid input\n");
		return -EINVAL;
	}

	panel = container_of(msm_dp_panel, struct msm_dp_panel_private, msm_dp_panel);

	if (connector->connector_type == DRM_MODE_CONNECTOR_eDP &&
	    msm_dp_panel->caps_cached)
		return msm_dp_panel_read_link_rate_set(panel);

	msm_dp_panel->link_caps_valid = false;
	msm_dp_panel->caps_cached = false;
	memset(&msm_dp_panel->link_info, 0, sizeof(msm_dp_panel->link_info));
	memset(&msm_dp_panel->psr_cap, 0, sizeof(msm_dp_panel->psr_cap));
	msm_dp_panel->vsc_sdp_supported = false;
	rc = msm_dp_panel_read_dpcd(msm_dp_panel, &caps_valid);
	if (rc) {
		DRM_ERROR("read dpcd failed %d\n", rc);
		return rc;
	}

	/*
	 * Glymur 0007 read this from msm_dp_panel_read_dpcd(); the 7.3.6
	 * read_dpcd() has no is_edp parameter, so use the connector type
	 * available here (same fresh-read path, skipped for cached eDP).
	 */
	msm_dp_panel_read_dsc_caps(panel,
				   connector->connector_type == DRM_MODE_CONNECTOR_eDP);

	bw_code = drm_dp_link_rate_to_bw_code(msm_dp_panel->link_info.rate);
	if (!is_link_rate_valid(bw_code) ||
			!is_lane_count_valid(msm_dp_panel->link_info.num_lanes) ||
			(bw_code > msm_dp_panel->max_bw_code)) {
		DRM_ERROR("Illegal link rate=%d lane=%d\n", msm_dp_panel->link_info.rate,
				msm_dp_panel->link_info.num_lanes);
		return -EINVAL;
	}

	if (drm_dp_is_branch(msm_dp_panel->dpcd)) {
		count = drm_dp_read_sink_count(panel->aux);
		if (!count) {
			panel->link->sink_count = 0;
			return -ENOTCONN;
		}
	}

	rc = drm_dp_read_downstream_info(panel->aux, msm_dp_panel->dpcd,
					 msm_dp_panel->downstream_ports);
	if (rc)
		return rc;

	rc = msm_dp_panel_read_link_rate_set(panel);
	if (!rc) {
		msm_dp_panel->link_caps_valid = true;
		msm_dp_panel->caps_cached = caps_valid;
	}
	return rc;
}

u32 msm_dp_panel_get_mode_bpp(struct msm_dp_panel *msm_dp_panel,
		u32 mode_edid_bpp, u32 mode_pclk_khz)
{
	struct msm_dp_panel_private *panel;
	u32 bpp;

	if (!msm_dp_panel || !mode_edid_bpp || !mode_pclk_khz) {
		DRM_ERROR("invalid input\n");
		return 0;
	}

	panel = container_of(msm_dp_panel, struct msm_dp_panel_private, msm_dp_panel);

	if (msm_dp_panel->video_test)
		bpp = msm_dp_link_bit_depth_to_bpp(
				panel->link->test_video.test_bit_depth);
	else
		bpp = msm_dp_panel_get_supported_bpp(msm_dp_panel, mode_edid_bpp,
				mode_pclk_khz);

	return bpp;
}

static u8 msm_dp_panel_get_edid_checksum(const struct edid *edid)
{
	edid += edid->extensions;

	return edid->checksum;
}

void msm_dp_panel_handle_sink_request(struct msm_dp_panel *msm_dp_panel,
				      const struct drm_edid *drm_edid)
{
	struct msm_dp_panel_private *panel;

	if (!msm_dp_panel) {
		DRM_ERROR("invalid input\n");
		return;
	}

	panel = container_of(msm_dp_panel, struct msm_dp_panel_private, msm_dp_panel);

	if (panel->link->sink_request & DP_TEST_LINK_EDID_READ) {
		/* FIXME: get rid of drm_edid_raw() */
		const struct edid *edid = drm_edid_raw(drm_edid);
		u8 checksum;

		if (edid)
			checksum = msm_dp_panel_get_edid_checksum(edid);
		else
			checksum = msm_dp_panel->connector->real_edid_checksum;

		msm_dp_link_send_edid_checksum(panel->link, checksum);
		msm_dp_link_send_test_response(panel->link);
	}
}

static void msm_dp_panel_tpg_enable(struct msm_dp_panel *msm_dp_panel,
				    struct drm_display_mode *drm_mode)
{
	struct msm_dp_panel_private *panel =
		container_of(msm_dp_panel, struct msm_dp_panel_private, msm_dp_panel);
	u32 hsync_period, vsync_period;
	u32 display_v_start, display_v_end;
	u32 hsync_start_x, hsync_end_x;
	u32 v_sync_width;
	u32 hsync_ctl;
	u32 display_hctl;

	/* TPG config parameters*/
	hsync_period = drm_mode->htotal;
	vsync_period = drm_mode->vtotal;

	display_v_start = ((drm_mode->vtotal - drm_mode->vsync_start) *
					hsync_period);
	display_v_end = ((vsync_period - (drm_mode->vsync_start -
					drm_mode->vdisplay))
					* hsync_period) - 1;

	display_v_start += drm_mode->htotal - drm_mode->hsync_start;
	display_v_end -= (drm_mode->hsync_start - drm_mode->hdisplay);

	hsync_start_x = drm_mode->htotal - drm_mode->hsync_start;
	hsync_end_x = hsync_period - (drm_mode->hsync_start -
					drm_mode->hdisplay) - 1;

	v_sync_width = drm_mode->vsync_end - drm_mode->vsync_start;

	hsync_ctl = (hsync_period << 16) |
			(drm_mode->hsync_end - drm_mode->hsync_start);
	display_hctl = (hsync_end_x << 16) | hsync_start_x;


	msm_dp_write_p0(panel, MMSS_DP_INTF_HSYNC_CTL, hsync_ctl);
	msm_dp_write_p0(panel, MMSS_DP_INTF_VSYNC_PERIOD_F0, vsync_period *
			hsync_period);
	msm_dp_write_p0(panel, MMSS_DP_INTF_VSYNC_PULSE_WIDTH_F0, v_sync_width *
			hsync_period);
	msm_dp_write_p0(panel, MMSS_DP_INTF_VSYNC_PERIOD_F1, 0);
	msm_dp_write_p0(panel, MMSS_DP_INTF_VSYNC_PULSE_WIDTH_F1, 0);
	msm_dp_write_p0(panel, MMSS_DP_INTF_DISPLAY_HCTL, display_hctl);
	msm_dp_write_p0(panel, MMSS_DP_INTF_ACTIVE_HCTL, 0);
	msm_dp_write_p0(panel, MMSS_INTF_DISPLAY_V_START_F0, display_v_start);
	msm_dp_write_p0(panel, MMSS_DP_INTF_DISPLAY_V_END_F0, display_v_end);
	msm_dp_write_p0(panel, MMSS_INTF_DISPLAY_V_START_F1, 0);
	msm_dp_write_p0(panel, MMSS_DP_INTF_DISPLAY_V_END_F1, 0);
	msm_dp_write_p0(panel, MMSS_DP_INTF_ACTIVE_V_START_F0, 0);
	msm_dp_write_p0(panel, MMSS_DP_INTF_ACTIVE_V_END_F0, 0);
	msm_dp_write_p0(panel, MMSS_DP_INTF_ACTIVE_V_START_F1, 0);
	msm_dp_write_p0(panel, MMSS_DP_INTF_ACTIVE_V_END_F1, 0);
	msm_dp_write_p0(panel, MMSS_DP_INTF_POLARITY_CTL, 0);

	msm_dp_write_p0(panel, MMSS_DP_TPG_MAIN_CONTROL,
				DP_TPG_CHECKERED_RECT_PATTERN);
	msm_dp_write_p0(panel, MMSS_DP_TPG_VIDEO_CONFIG,
				DP_TPG_VIDEO_CONFIG_BPP_8BIT |
				DP_TPG_VIDEO_CONFIG_RGB);
	msm_dp_write_p0(panel, MMSS_DP_BIST_ENABLE,
				DP_BIST_ENABLE_DPBIST_EN);
	msm_dp_write_p0(panel, MMSS_DP_TIMING_ENGINE_EN,
				DP_TIMING_ENGINE_EN_EN);
	drm_dbg_dp(panel->drm_dev, "%s: enabled tpg\n", __func__);
}

static void msm_dp_panel_tpg_disable(struct msm_dp_panel *msm_dp_panel)
{
	struct msm_dp_panel_private *panel =
		container_of(msm_dp_panel, struct msm_dp_panel_private, msm_dp_panel);

	msm_dp_write_p0(panel, MMSS_DP_TPG_MAIN_CONTROL, 0x0);
	msm_dp_write_p0(panel, MMSS_DP_BIST_ENABLE, 0x0);
	msm_dp_write_p0(panel, MMSS_DP_TIMING_ENGINE_EN, 0x0);
}

void msm_dp_panel_tpg_config(struct msm_dp_panel *msm_dp_panel, bool enable)
{
	struct msm_dp_panel_private *panel;

	if (!msm_dp_panel) {
		DRM_ERROR("invalid input\n");
		return;
	}

	panel = container_of(msm_dp_panel, struct msm_dp_panel_private, msm_dp_panel);

	if (!panel->panel_on) {
		drm_dbg_dp(panel->drm_dev,
				"DP panel not enabled, handle TPG on next on\n");
		return;
	}

	if (!enable) {
		msm_dp_panel_tpg_disable(msm_dp_panel);
		return;
	}

	drm_dbg_dp(panel->drm_dev, "calling panel's tpg_enable\n");
	msm_dp_panel_tpg_enable(msm_dp_panel, &panel->msm_dp_panel.msm_dp_mode.drm_mode);
}

void msm_dp_panel_clear_dsc_dto(struct msm_dp_panel *msm_dp_panel)
{
	struct msm_dp_panel_private *panel =
		container_of(msm_dp_panel, struct msm_dp_panel_private, msm_dp_panel);

	msm_dp_write_p0(panel, MMSS_DP_DSC_DTO, 0x0);
}

static void msm_dp_panel_update_sdp(struct msm_dp_panel_private *panel);

/*
 * Slices per line by peak pixel rate, from the vendor DisplayPort driver.
 * The DSC decoder throughput and the source-side merge topology further
 * constrain the choice below.
 */
struct msm_dp_dsc_slices_per_line {
	u32 min_ppr;
	u32 max_ppr;
	u8 num_slices;
};

static const struct msm_dp_dsc_slices_per_line msm_dp_dsc_slice_tbl[] = {
	{ 0,    340,  1  },
	{ 340,  680,  2  },
	{ 680,  1360, 4  },
	{ 1360, 3200, 8  },
	{ 3200, 4800, 12 },
	{ 4800, 6400, 16 },
	{ 6400, 8000, 20 },
	{ 8000, 9600, 24 },
};

/*
 * Extra pixel clocks a line needs so that the data throttle (DTO) delivers
 * every compressed byte, from the vendor DisplayPort driver.
 */
static u32 msm_dp_panel_dsc_extra_pclk(u32 line_width, u32 dto_n, u32 dto_d,
				       u32 ack_required)
{
	u32 last_few_pclk, last_few_pclk_required = 0;
	int last_few_ack_required, accum_ack = 0;
	u32 remainder, start;

	/* pixel clocks left outside of the complete DTO set */
	last_few_pclk = line_width % dto_d;

	last_few_ack_required = ack_required -
		(int)div_u64((u64)line_width * dto_n, dto_d);

	/* how many more pixel clocks accommodate the last few acks */
	remainder = dto_n;
	while (accum_ack < last_few_ack_required) {
		last_few_pclk_required++;

		if (remainder >= dto_n)
			start = remainder;
		else
			start = remainder + dto_d;

		remainder = start - dto_n;
		if (remainder < dto_n)
			accum_ack++;
	}

	if (last_few_pclk < last_few_pclk_required)
		return last_few_pclk_required - last_few_pclk;

	return 0;
}

static void msm_dp_panel_dsc_params_calc(const struct drm_dsc_config *dsc,
					 struct msm_dp_dsc_params *params)
{
	u32 total_bytes = dsc->slice_chunk_size * dsc->slice_count;
	u32 pclk_per_line;

	params->slice_per_pkt = dsc->slice_count;
	params->bytes_per_pkt = dsc->slice_chunk_size;
	params->eol_byte_num = (3 - total_bytes % 3) % 3;
	params->tgt_bpp = MSM_DP_DSC_TGT_BPP;
	params->compress_ratio = MSM_DP_DSC_SRC_BPP * 100 / MSM_DP_DSC_TGT_BPP;
	/* 24 bpp source to 8 bpp compressed: one data clock in three */
	params->dto_n = 1;
	params->dto_d = 3;
	params->pclk_factor = 2;

	/*
	 * The interface runs in wide bus mode, moving 6 compressed bytes per
	 * pixel clock; the DTO counts the data clocks per line from zero.
	 */
	pclk_per_line = DIV_ROUND_UP(total_bytes, 6);
	params->extra_width = msm_dp_panel_dsc_extra_pclk(dsc->pic_width / 2,
							  params->dto_n,
							  params->dto_d,
							  pclk_per_line);
	params->pclk_per_line = pclk_per_line - 1;
}

/**
 * msm_dp_panel_dsc_prepare - build a DSC configuration for a mode
 * @msm_dp_panel: DP panel
 * @mode: display mode to compress
 * @min_slices: slice count granularity required by the source topology
 * @dsc: DSC configuration to fill in
 * @params: DP controller stream parameters to fill in
 *
 * Returns 0 when the sink can decode the mode as 8 bpc RGB compressed to
 * 8 bpp, or a negative error code.
 */
int msm_dp_panel_dsc_prepare(struct msm_dp_panel *msm_dp_panel,
			     const struct drm_display_mode *mode,
			     unsigned int min_slices,
			     struct drm_dsc_config *dsc,
			     struct msm_dp_dsc_params *params)
{
	struct msm_dp_panel_private *panel;
	const u8 *dsc_dpcd = msm_dp_panel->dsc_dpcd;
	u32 max_slice_width, slice_mask, ppr;
	u32 slices = 0, slice_width = 0;
	int max_throughput, ret, i;
	u8 version, minor;

	panel = container_of(msm_dp_panel, struct msm_dp_panel_private, msm_dp_panel);

	if (!msm_dp_panel->dsc_capable)
		return -EOPNOTSUPP;

	version = dsc_dpcd[DP_DSC_REV - DP_DSC_SUPPORT];
	minor = version >> 4;
	if ((version & 0xf) != 1 || (minor != 1 && minor != 2)) {
		drm_dbg_dp(panel->drm_dev, "unsupported sink DSC version 0x%02x\n",
			   version);
		return -EOPNOTSUPP;
	}

	if (!(dsc_dpcd[DP_DSC_DEC_COLOR_DEPTH_CAP - DP_DSC_SUPPORT] & DP_DSC_8_BPC) ||
	    !(dsc_dpcd[DP_DSC_DEC_COLOR_FORMAT_CAP - DP_DSC_SUPPORT] & DP_DSC_RGB)) {
		drm_dbg_dp(panel->drm_dev, "sink does not decode 8 bpc RGB DSC\n");
		return -EOPNOTSUPP;
	}

	if (drm_dp_dsc_sink_line_buf_depth(dsc_dpcd) < 9) {
		drm_dbg_dp(panel->drm_dev, "sink DSC line buffer too shallow\n");
		return -EOPNOTSUPP;
	}

	max_slice_width = drm_dp_dsc_sink_max_slice_width(dsc_dpcd);
	slice_mask = drm_dp_dsc_sink_slice_count_mask(dsc_dpcd, false);
	max_throughput = drm_dp_dsc_sink_max_slice_throughput(dsc_dpcd,
							      mode->clock, true);
	ppr = mode->clock / 1000;

	for (i = 0; i < ARRAY_SIZE(msm_dp_dsc_slice_tbl); i++)
		if (ppr > msm_dp_dsc_slice_tbl[i].min_ppr &&
		    ppr <= msm_dp_dsc_slice_tbl[i].max_ppr)
			break;

	for (; i < ARRAY_SIZE(msm_dp_dsc_slice_tbl); i++) {
		slices = msm_dp_dsc_slice_tbl[i].num_slices;

		if (slices < min_slices || slices % min_slices)
			continue;
		if (mode->hdisplay % slices)
			continue;
		slice_width = mode->hdisplay / slices;
		if (slice_width > max_slice_width)
			continue;
		if (mode->clock / slices > max_throughput)
			continue;
		if (!(slice_mask & drm_dp_dsc_slice_count_to_mask(slices)))
			continue;
		break;
	}

	if (i == ARRAY_SIZE(msm_dp_dsc_slice_tbl)) {
		drm_dbg_dp(panel->drm_dev,
			   "no DSC slice layout for %dx%d@%d (max slice width %u, throughput %d, mask 0x%x)\n",
			   mode->hdisplay, mode->vdisplay, mode->clock,
			   max_slice_width, max_throughput, slice_mask);
		return -EINVAL;
	}

	memset(dsc, 0, sizeof(*dsc));
	dsc->dsc_version_major = 1;
	dsc->dsc_version_minor = minor;
	dsc->pic_width = mode->hdisplay;
	dsc->pic_height = mode->vdisplay;
	dsc->slice_width = slice_width;
	dsc->slice_count = slices;

	if (dsc->pic_height % 108 == 0)
		dsc->slice_height = 108;
	else if (dsc->pic_height % 16 == 0)
		dsc->slice_height = 16;
	else if (dsc->pic_height % 12 == 0)
		dsc->slice_height = 12;
	else
		dsc->slice_height = 15;

	dsc->bits_per_component = MSM_DP_DSC_SRC_BPP / 3;
	dsc->bits_per_pixel = MSM_DP_DSC_TGT_BPP << 4;
	dsc->convert_rgb = 1;
	dsc->simple_422 = 0;
	dsc->native_422 = 0;
	dsc->native_420 = 0;
	dsc->vbr_enable = 0;
	dsc->block_pred_enable =
		!!(dsc_dpcd[DP_DSC_BLK_PREDICTION_SUPPORT - DP_DSC_SUPPORT] &
		   DP_DSC_BLK_PREDICTION_IS_SUPPORTED);

	drm_dsc_set_const_params(dsc);
	drm_dsc_set_rc_buf_thresh(dsc);

	ret = drm_dsc_setup_rc_params(dsc, minor == 2 ? DRM_DSC_1_2_444 :
					   DRM_DSC_1_1_PRE_SCR);
	if (ret) {
		drm_dbg_dp(panel->drm_dev, "no DSC RC parameters: %d\n", ret);
		return ret;
	}

	dsc->initial_scale_value = drm_dsc_initial_scale_value(dsc);
	dsc->line_buf_depth = dsc->bits_per_component + 1;

	ret = drm_dsc_compute_rc_parameters(dsc);
	if (ret) {
		drm_dbg_dp(panel->drm_dev, "DSC RC computation failed: %d\n", ret);
		return ret;
	}

	msm_dp_panel_dsc_params_calc(dsc, params);

	drm_dbg_dp(panel->drm_dev,
		   "DSC %dx%d: %u slices of %ux%u, chunk %u, eol %u, dto %u/%u count %u extra %u\n",
		   dsc->pic_width, dsc->pic_height, slices, slice_width,
		   dsc->slice_height, dsc->slice_chunk_size,
		   params->eol_byte_num, params->dto_n, params->dto_d,
		   params->pclk_per_line, params->extra_width);

	return 0;
}

/*
 * Link bandwidth in kbit/s a compressed mode needs, including the FEC
 * overhead (FEC blocks carry 97.582% payload) and the per-slice end-of-chunk
 * and lane-padding symbols the controller inserts.
 */
u64 msm_dp_panel_dsc_link_rate_khz(const struct msm_dp_panel *msm_dp_panel,
				   const struct drm_display_mode *mode,
				   const struct msm_dp_dsc_params *params)
{
	u32 nlanes = msm_dp_panel->link_info.num_lanes;
	u32 slices = params->slice_per_pkt;
	u32 hor_bytes = params->bytes_per_pkt * slices;
	u32 eoc_bytes = params->bytes_per_pkt % nlanes;
	u32 dwidth_bytes = hor_bytes + nlanes * slices +
		(eoc_bytes ? (nlanes - eoc_bytes) * slices : 0);
	u64 rate;

	rate = (u64)mode->clock * params->tgt_bpp;
	rate = div_u64(rate * dwidth_bytes, hor_bytes);
	rate = div_u64(rate * 100000, 97582);

	return rate;
}

/* the PPS secondary data packet carries 128 payload bytes */
#define MSM_DP_PPS_WORDS	32
/* words the link block stores: 88 PPS bytes, and parity for 24 of the words */
#define MSM_DP_PPS_LINK_WORDS	22
#define MSM_DP_PPS_PARITY_WORDS	6

static void msm_dp_panel_dsc_write_pps(struct msm_dp_panel_private *panel,
				       const struct drm_dsc_config *dsc)
{
	struct drm_dsc_picture_parameter_set pps;
	const u8 *bytes = (const u8 *)&pps;
	u32 words[MSM_DP_PPS_WORDS];
	u8 parity[MSM_DP_PPS_WORDS];
	u32 parity_word;
	int i;

	BUILD_BUG_ON(sizeof(pps) != 4 * MSM_DP_PPS_WORDS);

	drm_dsc_pps_payload_pack(&pps, dsc);

	for (i = 0; i < MSM_DP_PPS_WORDS; i++) {
		words[i] = bytes[4 * i] | bytes[4 * i + 1] << 8 |
			   bytes[4 * i + 2] << 16 | bytes[4 * i + 3] << 24;
		parity[i] = msm_dp_utils_calculate_parity32(words[i]);
	}

	/* PPS SDP header: type 0x10, 128 bytes, and its parity */
	msm_dp_write_link(panel, REG_DP_PPS_HB_0_3, 0x7F1000);
	msm_dp_write_link(panel, REG_DP_PPS_PB_0_3, 0xA22300);

	/*
	 * The controller stores the 88 defined PPS bytes (22 words) and six
	 * words of payload parity; the remaining PPS bytes are reserved zeros
	 * and the registers past the payload belong to the audio block.
	 */
	for (i = 0; i < MSM_DP_PPS_PARITY_WORDS; i++) {
		parity_word = parity[4 * i] |
			      parity[4 * i + 1] << 8 |
			      parity[4 * i + 2] << 16 |
			      parity[4 * i + 3] << 24;
		msm_dp_write_link(panel, REG_DP_PPS_PB_4_7 + 4 * i, parity_word);
	}

	for (i = 0; i < MSM_DP_PPS_LINK_WORDS; i++)
		msm_dp_write_link(panel, REG_DP_PPS_PPS_0_3 + 4 * i, words[i]);
}

/**
 * msm_dp_panel_dsc_update_pps - flush the PPS packet for the next frame
 * @msm_dp_panel: DP panel
 *
 * The vendor driver requests a PPS flush on every frame of a compressed DP
 * stream together with the DPU peripheral flush that carries it out.
 */
void msm_dp_panel_dsc_update_pps(struct msm_dp_panel *msm_dp_panel)
{
	struct msm_dp_panel_private *panel;
	u32 reg;

	panel = container_of(msm_dp_panel, struct msm_dp_panel_private, msm_dp_panel);

	if (!msm_dp_panel->msm_dp_mode.dsc_en || !panel->panel_on)
		return;

	reg = msm_dp_read_link(panel, MMSS_DP_FLUSH);
	reg &= ~DP_FLUSH_PPS_ONESHOT;
	reg |= DP_FLUSH_PPS;
	msm_dp_write_link(panel, MMSS_DP_FLUSH, reg);
}

/**
 * msm_dp_panel_dsc_link_disable - clear the compression control in the link block
 * @msm_dp_panel: DP panel
 *
 * Safe while the link clocks run and the stream (pixel) clock is off.
 */
void msm_dp_panel_stream_off(struct msm_dp_panel *msm_dp_panel)
{
	struct msm_dp_panel_private *panel;

	panel = container_of(msm_dp_panel, struct msm_dp_panel_private, msm_dp_panel);
	panel->panel_on = false;
}

void msm_dp_panel_dsc_link_disable(struct msm_dp_panel *msm_dp_panel)
{
	struct msm_dp_panel_private *panel;

	panel = container_of(msm_dp_panel, struct msm_dp_panel_private, msm_dp_panel);
	msm_dp_write_link(panel, REG_DP_COMPRESSION_MODE_CTRL, 0);
}

/**
 * msm_dp_panel_dsc_config - program or clear the compressed stream setup
 * @msm_dp_panel: DP panel
 * @enable: program the current mode's DSC parameters, or clear them
 *
 * Programs the pixel data throttle, the PPS packet and the compression
 * control for the mode selected by msm_dp_panel_init_panel_info(); with
 * @enable false or an uncompressed mode, the stream runs uncompressed.
 */
void msm_dp_panel_dsc_config(struct msm_dp_panel *msm_dp_panel, bool enable)
{
	struct msm_dp_panel_private *panel;
	struct msm_dp_display_mode *mode = &msm_dp_panel->msm_dp_mode;
	const struct msm_dp_dsc_params *params = &mode->dsc_params;
	u32 reg, compression;

	panel = container_of(msm_dp_panel, struct msm_dp_panel_private, msm_dp_panel);

	if (!enable || !mode->dsc_en) {
		msm_dp_write_p0(panel, MMSS_DP_DSC_DTO_COUNT, 0);
		msm_dp_write_p0(panel, MMSS_DP_DSC_DTO, 0);
		msm_dp_write_link(panel, REG_DP_COMPRESSION_MODE_CTRL, 0);
		return;
	}

	msm_dp_write_p0(panel, MMSS_DP_DSC_DTO_COUNT, params->pclk_per_line);
	reg = DP_DSC_DTO_EN | DP_DSC_DTO_ENABLE_HW_ACK |
	      params->dto_n << DP_DSC_DTO_NUM_SHIFT |
	      params->dto_d << DP_DSC_DTO_DENOM_SHIFT;
	msm_dp_write_p0(panel, MMSS_DP_DSC_DTO, reg);

	msm_dp_panel_dsc_write_pps(panel, &mode->dsc);

	compression = DP_COMPRESSION_MODE_CTRL_EN |
	      params->eol_byte_num << DP_COMPRESSION_MODE_CTRL_EOL_BYTE_NUM_SHIFT |
	      (params->slice_per_pkt - 1) << DP_COMPRESSION_MODE_CTRL_SLICE_PER_PKT_SHIFT |
	      10 << DP_COMPRESSION_MODE_CTRL_BE_IN_LANE_SHIFT |
	      params->bytes_per_pkt << DP_COMPRESSION_MODE_CTRL_BYTES_PER_PKT_SHIFT;
	msm_dp_write_link(panel, REG_DP_COMPRESSION_MODE_CTRL, compression);

	/* send the PPS with every frame */
	reg = msm_dp_read_link(panel, MMSS_DP_FLUSH);
	reg &= ~DP_FLUSH_PPS_ONESHOT;
	reg |= DP_FLUSH_PPS;
	msm_dp_write_link(panel, MMSS_DP_FLUSH, reg);

	msm_dp_panel_update_sdp(panel);

	drm_dbg_dp(panel->drm_dev, "dsc: dto=0x%x count=%u compression=0x%x flush=0x%x\n",
		   (u32)(DP_DSC_DTO_EN | DP_DSC_DTO_ENABLE_HW_ACK |
			 params->dto_n << DP_DSC_DTO_NUM_SHIFT |
			 params->dto_d << DP_DSC_DTO_DENOM_SHIFT),
		   params->pclk_per_line, compression, reg);
}


static void msm_dp_panel_send_sdp(struct msm_dp_panel_private *panel,
				  const struct dp_sdp *sdp, u32 base)
{
	u32 header[2];
	int i;

	msm_dp_utils_pack_sdp_header(&sdp->sdp_header, header);
	msm_dp_write_link(panel, base, header[0]);
	msm_dp_write_link(panel, base + 4, header[1]);

	for (i = 0; i < sizeof(sdp->db); i += 4)
		msm_dp_write_link(panel, base + 8 + i,
				  get_unaligned_le32(&sdp->db[i]));
}

static void msm_dp_panel_update_sdp(struct msm_dp_panel_private *panel)
{
	u32 hw_revision = panel->msm_dp_panel.hw_revision;

	if (hw_revision >= DP_HW_VERSION_1_0 &&
	    hw_revision < DP_HW_VERSION_1_2) {
		msm_dp_write_link(panel, MMSS_DP_SDP_CFG3, UPDATE_SDP);
		msm_dp_write_link(panel, MMSS_DP_SDP_CFG3, 0x0);
	}
}

void msm_dp_panel_enable_vsc_sdp(struct msm_dp_panel *msm_dp_panel, const struct dp_sdp *vsc_sdp)
{
	struct msm_dp_panel_private *panel =
		container_of(msm_dp_panel, struct msm_dp_panel_private, msm_dp_panel);
	u32 cfg, cfg2, misc;

	cfg = msm_dp_read_link(panel, MMSS_DP_SDP_CFG);
	cfg2 = msm_dp_read_link(panel, MMSS_DP_SDP_CFG2);
	misc = msm_dp_read_link(panel, REG_DP_MISC1_MISC0);

	msm_dp_panel_send_sdp(panel, vsc_sdp, MMSS_DP_GENERIC0_0);

	cfg |= GEN0_SDP_EN;
	msm_dp_write_link(panel, MMSS_DP_SDP_CFG, cfg);

	cfg2 |= GENERIC0_SDPSIZE_VALID;
	msm_dp_write_link(panel, MMSS_DP_SDP_CFG2, cfg2);

	/* indicates presence of VSC (BIT(6) of MISC1) */
	misc |= DP_MISC1_VSC_SDP;

	drm_dbg_dp(panel->drm_dev, "vsc sdp enable=1\n");

	pr_debug("misc settings = 0x%x\n", misc);
	msm_dp_write_link(panel, REG_DP_MISC1_MISC0, misc);

	msm_dp_panel_update_sdp(panel);
}

void msm_dp_panel_disable_vsc_sdp(struct msm_dp_panel *msm_dp_panel)
{
	struct msm_dp_panel_private *panel =
		container_of(msm_dp_panel, struct msm_dp_panel_private, msm_dp_panel);
	u32 cfg, cfg2, misc;

	cfg = msm_dp_read_link(panel, MMSS_DP_SDP_CFG);
	cfg2 = msm_dp_read_link(panel, MMSS_DP_SDP_CFG2);
	misc = msm_dp_read_link(panel, REG_DP_MISC1_MISC0);

	cfg &= ~GEN0_SDP_EN;
	msm_dp_write_link(panel, MMSS_DP_SDP_CFG, cfg);

	cfg2 &= ~GENERIC0_SDPSIZE_VALID;
	msm_dp_write_link(panel, MMSS_DP_SDP_CFG2, cfg2);

	/* switch back to MSA */
	misc &= ~DP_MISC1_VSC_SDP;

	drm_dbg_dp(panel->drm_dev, "vsc sdp enable=0\n");

	pr_debug("misc settings = 0x%x\n", misc);
	msm_dp_write_link(panel, REG_DP_MISC1_MISC0, misc);

	msm_dp_panel_update_sdp(panel);
}

void msm_dp_panel_enable_hdr_sdp(struct msm_dp_panel *msm_dp_panel,
				 const struct dp_sdp *hdr_sdp)
{
	struct msm_dp_panel_private *panel =
		container_of(msm_dp_panel, struct msm_dp_panel_private, msm_dp_panel);
	u32 cfg, cfg2;

	msm_dp_panel_send_sdp(panel, hdr_sdp, MMSS_DP_GENERIC2_0);

	cfg2 = msm_dp_read_link(panel, MMSS_DP_SDP_CFG2);
	msm_dp_write_link(panel, MMSS_DP_SDP_CFG2, cfg2 | GENERIC2_SDPSIZE_VALID);
	cfg = msm_dp_read_link(panel, MMSS_DP_SDP_CFG);
	msm_dp_write_link(panel, MMSS_DP_SDP_CFG, cfg | GEN2_SDP_EN);
	msm_dp_panel_update_sdp(panel);
}

void msm_dp_panel_disable_hdr_sdp(struct msm_dp_panel *msm_dp_panel)
{
	struct msm_dp_panel_private *panel =
		container_of(msm_dp_panel, struct msm_dp_panel_private, msm_dp_panel);
	u32 cfg, cfg2;

	cfg = msm_dp_read_link(panel, MMSS_DP_SDP_CFG);
	msm_dp_write_link(panel, MMSS_DP_SDP_CFG, cfg & ~GEN2_SDP_EN);
	cfg2 = msm_dp_read_link(panel, MMSS_DP_SDP_CFG2);
	msm_dp_write_link(panel, MMSS_DP_SDP_CFG2, cfg2 & ~GENERIC2_SDPSIZE_VALID);
	msm_dp_panel_update_sdp(panel);
}

int msm_dp_panel_timing_cfg(struct msm_dp_panel *msm_dp_panel, bool wide_bus_en)
{
	u32 data, total_ver, total_hor;
	struct msm_dp_panel_private *panel;
	struct drm_display_mode *drm_mode;
	u32 width_blanking;
	u32 sync_start;
	u32 msm_dp_active;
	u32 total;
	u32 reg;

	panel = container_of(msm_dp_panel, struct msm_dp_panel_private, msm_dp_panel);
	drm_mode = &panel->msm_dp_panel.msm_dp_mode.drm_mode;

	drm_dbg_dp(panel->drm_dev, "width=%d hporch= %d %d %d\n",
		drm_mode->hdisplay, drm_mode->htotal - drm_mode->hsync_end,
		drm_mode->hsync_start - drm_mode->hdisplay,
		drm_mode->hsync_end - drm_mode->hsync_start);

	drm_dbg_dp(panel->drm_dev, "height=%d vporch= %d %d %d\n",
		drm_mode->vdisplay, drm_mode->vtotal - drm_mode->vsync_end,
		drm_mode->vsync_start - drm_mode->vdisplay,
		drm_mode->vsync_end - drm_mode->vsync_start);

	total_hor = drm_mode->htotal;

	total_ver = drm_mode->vtotal;

	data = total_ver;
	data <<= 16;
	data |= total_hor;

	total = data;

	data = (drm_mode->vtotal - drm_mode->vsync_start);
	data <<= 16;
	data |= (drm_mode->htotal - drm_mode->hsync_start);

	sync_start = data;

	data = drm_mode->vsync_end - drm_mode->vsync_start;
	data <<= 16;
	data |= (panel->msm_dp_panel.msm_dp_mode.v_active_low << 31);
	data |= drm_mode->hsync_end - drm_mode->hsync_start;
	data |= (panel->msm_dp_panel.msm_dp_mode.h_active_low << 15);

	width_blanking = data;

	data = drm_mode->vdisplay;
	data <<= 16;
	data |= drm_mode->hdisplay;

	msm_dp_active = data;

	msm_dp_write_link(panel, REG_DP_TOTAL_HOR_VER, total);
	msm_dp_write_link(panel, REG_DP_START_HOR_VER_FROM_SYNC, sync_start);
	msm_dp_write_link(panel, REG_DP_HSYNC_VSYNC_WIDTH_POLARITY, width_blanking);
	msm_dp_write_link(panel, REG_DP_ACTIVE_HOR_VER, msm_dp_active);

	reg = msm_dp_read_p0(panel, MMSS_DP_INTF_CONFIG);
	if (wide_bus_en)
		reg |= DP_INTF_CONFIG_DATABUS_WIDEN;
	else
		reg &= ~DP_INTF_CONFIG_DATABUS_WIDEN;

	drm_dbg_dp(panel->drm_dev, "wide_bus_en=%d reg=%#x\n", wide_bus_en, reg);

	msm_dp_write_p0(panel, MMSS_DP_INTF_CONFIG, reg);

	panel->panel_on = true;

	return 0;
}

int msm_dp_panel_init_panel_info(struct msm_dp_panel *msm_dp_panel,
				 const struct drm_display_mode *adjusted_mode,
				 u32 bpp)
{
	struct drm_display_mode *drm_mode;
	struct msm_dp_panel_private *panel;

	panel = container_of(msm_dp_panel, struct msm_dp_panel_private, msm_dp_panel);

	drm_mode_copy(&msm_dp_panel->msm_dp_mode.drm_mode, adjusted_mode);
	msm_dp_panel->msm_dp_mode.bpp = bpp;
	msm_dp_panel->msm_dp_mode.v_active_low =
		!!(adjusted_mode->flags & DRM_MODE_FLAG_NVSYNC);
	msm_dp_panel->msm_dp_mode.h_active_low =
		!!(adjusted_mode->flags & DRM_MODE_FLAG_NHSYNC);
	msm_dp_panel->msm_dp_mode.out_fmt_is_yuv_420 =
		drm_mode_is_420_only(&msm_dp_panel->connector->display_info, adjusted_mode);

	drm_mode = &msm_dp_panel->msm_dp_mode.drm_mode;

	/*
	 * print resolution info as this is a result
	 * of user initiated action of cable connection
	 */
	drm_dbg_dp(panel->drm_dev, "SET NEW RESOLUTION:\n");
	drm_dbg_dp(panel->drm_dev, "%dx%d@%dfps\n",
		drm_mode->hdisplay, drm_mode->vdisplay, drm_mode_vrefresh(drm_mode));
	drm_dbg_dp(panel->drm_dev,
			"h_porches(back|front|width) = (%d|%d|%d)\n",
			drm_mode->htotal - drm_mode->hsync_end,
			drm_mode->hsync_start - drm_mode->hdisplay,
			drm_mode->hsync_end - drm_mode->hsync_start);
	drm_dbg_dp(panel->drm_dev,
			"v_porches(back|front|width) = (%d|%d|%d)\n",
			drm_mode->vtotal - drm_mode->vsync_end,
			drm_mode->vsync_start - drm_mode->vdisplay,
			drm_mode->vsync_end - drm_mode->vsync_start);
	drm_dbg_dp(panel->drm_dev, "pixel clock (KHz)=(%d)\n",
				drm_mode->clock);
	drm_dbg_dp(panel->drm_dev, "bpp = %d\n", msm_dp_panel->msm_dp_mode.bpp);


	return 0;
}

struct msm_dp_panel *msm_dp_panel_get(struct device *dev, struct drm_dp_aux *aux,
			      struct msm_dp_link *link,
			      void __iomem *link_base,
			      void __iomem *p0_base)
{
	struct msm_dp_panel_private *panel;
	struct msm_dp_panel *msm_dp_panel;

	if (!dev || !aux || !link) {
		DRM_ERROR("invalid input\n");
		return ERR_PTR(-EINVAL);
	}

	panel = devm_kzalloc(dev, sizeof(*panel), GFP_KERNEL);
	if (!panel)
		return ERR_PTR(-ENOMEM);

	panel->dev = dev;
	panel->aux = aux;
	panel->link = link;
	panel->link_base = link_base;
	panel->p0_base = p0_base;

	msm_dp_panel = &panel->msm_dp_panel;
	msm_dp_panel->max_bw_code = DP_LINK_BW_8_1;

	return msm_dp_panel;
}

