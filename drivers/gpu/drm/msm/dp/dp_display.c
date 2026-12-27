// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2017-2020, The Linux Foundation. All rights reserved.
 */

#include <linux/module.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/debugfs.h>
#include <linux/component.h>
#include <linux/of_irq.h>
#include <linux/phy/phy.h>
#include <linux/delay.h>
#include <linux/string_choices.h>
#include <linux/workqueue.h>
#include <linux/wait.h>
#include <linux/soc/qcom/usb4-dp.h>
#include <drm/display/drm_dp_aux_bus.h>
#include <drm/display/drm_hdmi_audio_helper.h>
#include <drm/drm_edid.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

#include "msm_drv.h"
#include "msm_kms.h"
#include "dp_ctrl.h"
#include "dp_aux.h"
#include "dp_reg.h"
#include "dp_link.h"
#include "dp_panel.h"
#include "dp_display.h"
#include "dp_drm.h"
#include "dp_utils.h"
#include "dp_audio.h"
#include "dp_debug.h"

static bool psr_enabled = false;
module_param(psr_enabled, bool, 0);
MODULE_PARM_DESC(psr_enabled, "enable PSR for eDP and DP displays");

#define HPD_STRING_SIZE 30

enum {
	ISR_DISCONNECTED,
	ISR_CONNECT_PENDING,
	ISR_CONNECTED,
	ISR_HPD_IO_GLITCH_COUNT,
	ISR_IRQ_HPD_PULSE_COUNT,
	ISR_HPD_REPLUG_COUNT,
};

struct msm_dp_display_private {
	int irq;

	unsigned int id;

	/* state variables */
	bool core_initialized;
	bool phy_initialized;
	bool link_pm_ref;
	bool audio_supported;
	/* Pending DPU peripheral flush, set before encoder enable. */
	bool sdp_needs_flush;
	/* Block asynchronous video tests while an HDR stream is pending or active. */
	bool video_test_blocked;
	bool stream_pm_active;
	bool stream_link_attempted;
	struct work_struct link_status_work;

	struct mutex usb4_lock;
	struct mutex usb4_link_lock;
	struct work_struct usb4_hpd_work;
	wait_queue_head_t usb4_stop_wait;
	bool usb4_bound;
	bool usb4_attached;
	bool usb4_connected;
	bool usb4_irq;

	/* Serializes HPD, stream and PSR operations while runtime active. */
	struct mutex plugged_lock;
	bool plugged;
	/* Protected by plugged_lock, including accesses from link_status_work. */
	bool link_failed;
	bool link_status_notified;

	/*
	 * Latest status from hpd_notify(), handled by hpd_work. A Type-C port
	 * can report HPD and withdraw it again before the sink ever answers
	 * AUX; the notifier must neither block on those transfers nor have a
	 * disconnect wait behind them.
	 */
	struct work_struct hpd_work;
	enum drm_connector_status hpd_status;	/* from the HPD source */
	enum drm_connector_status work_status;	/* to apply, also detect's */
	struct task_struct *detect_task;	/* detect() awaiting its echo */

	struct drm_device *drm_dev;

	struct drm_dp_aux *aux;
	struct msm_dp_link    *link;
	struct msm_dp_panel   *panel;
	struct msm_dp_ctrl    *ctrl;

	struct msm_dp msm_dp_display;

	/* wait for audio signaling */
	struct completion audio_comp;

	/* HPD IRQ handling */
	spinlock_t irq_thread_lock;
	u32 hpd_isr_status;

	bool wide_bus_supported;

	struct msm_dp_audio *audio;

	void __iomem *ahb_base;
	size_t ahb_len;

	void __iomem *aux_base;
	size_t aux_len;

	void __iomem *link_base;
	size_t link_len;

	void __iomem *p0_base;
	size_t p0_len;
};

struct msm_dp_desc {
	phys_addr_t io_start;
	unsigned int id;
	bool wide_bus_supported;
};

static const struct msm_dp_desc msm_dp_desc_glymur[] = {
	{ .io_start = 0x0af54000, .id = MSM_DP_CONTROLLER_0, .wide_bus_supported = true },
	{ .io_start = 0x0af5c000, .id = MSM_DP_CONTROLLER_1, .wide_bus_supported = true },
	{ .io_start = 0x0af64000, .id = MSM_DP_CONTROLLER_2, .wide_bus_supported = true },
	{ .io_start = 0x0af6c000, .id = MSM_DP_CONTROLLER_3, .wide_bus_supported = true },
	{}
};

static const struct msm_dp_desc msm_dp_desc_sa8775p[] = {
	{ .io_start = 0x0af54000, .id = MSM_DP_CONTROLLER_0, .wide_bus_supported = true },
	{ .io_start = 0x0af5c000, .id = MSM_DP_CONTROLLER_1, .wide_bus_supported = true },
	{ .io_start = 0x22154000, .id = MSM_DP_CONTROLLER_0, .wide_bus_supported = true },
	{ .io_start = 0x2215c000, .id = MSM_DP_CONTROLLER_1, .wide_bus_supported = true },
	{}
};

static const struct msm_dp_desc msm_dp_desc_sdm845[] = {
	{ .io_start = 0x0ae90000, .id = MSM_DP_CONTROLLER_0 },
	{}
};

static const struct msm_dp_desc msm_dp_desc_sc7180[] = {
	{ .io_start = 0x0ae90000, .id = MSM_DP_CONTROLLER_0, .wide_bus_supported = true },
	{}
};

static const struct msm_dp_desc msm_dp_desc_sc7280[] = {
	{ .io_start = 0x0ae90000, .id = MSM_DP_CONTROLLER_0, .wide_bus_supported = true },
	{ .io_start = 0x0aea0000, .id = MSM_DP_CONTROLLER_1, .wide_bus_supported = true },
	{}
};

static const struct msm_dp_desc msm_dp_desc_sc8180x[] = {
	{ .io_start = 0x0ae90000, .id = MSM_DP_CONTROLLER_0, .wide_bus_supported = true },
	{ .io_start = 0x0ae98000, .id = MSM_DP_CONTROLLER_1, .wide_bus_supported = true },
	{ .io_start = 0x0ae9a000, .id = MSM_DP_CONTROLLER_2, .wide_bus_supported = true },
	{}
};

static const struct msm_dp_desc msm_dp_desc_sc8280xp[] = {
	{ .io_start = 0x0ae90000, .id = MSM_DP_CONTROLLER_0, .wide_bus_supported = true },
	{ .io_start = 0x0ae98000, .id = MSM_DP_CONTROLLER_1, .wide_bus_supported = true },
	{ .io_start = 0x0ae9a000, .id = MSM_DP_CONTROLLER_2, .wide_bus_supported = true },
	{ .io_start = 0x0aea0000, .id = MSM_DP_CONTROLLER_3, .wide_bus_supported = true },
	{ .io_start = 0x22090000, .id = MSM_DP_CONTROLLER_0, .wide_bus_supported = true },
	{ .io_start = 0x22098000, .id = MSM_DP_CONTROLLER_1, .wide_bus_supported = true },
	{ .io_start = 0x2209a000, .id = MSM_DP_CONTROLLER_2, .wide_bus_supported = true },
	{ .io_start = 0x220a0000, .id = MSM_DP_CONTROLLER_3, .wide_bus_supported = true },
	{}
};

static const struct msm_dp_desc msm_dp_desc_sm8650[] = {
	{ .io_start = 0x0af54000, .id = MSM_DP_CONTROLLER_0, .wide_bus_supported = true },
	{}
};

static const struct msm_dp_desc msm_dp_desc_x1e80100[] = {
	{ .io_start = 0x0ae90000, .id = MSM_DP_CONTROLLER_0, .wide_bus_supported = true },
	{ .io_start = 0x0ae98000, .id = MSM_DP_CONTROLLER_1, .wide_bus_supported = true },
	{ .io_start = 0x0ae9a000, .id = MSM_DP_CONTROLLER_2, .wide_bus_supported = true },
	{ .io_start = 0x0aea0000, .id = MSM_DP_CONTROLLER_3, .wide_bus_supported = true },
	{}
};

static const struct of_device_id msm_dp_dt_match[] = {
	{ .compatible = "qcom,glymur-dp", .data = &msm_dp_desc_glymur },
	{ .compatible = "qcom,sa8775p-dp", .data = &msm_dp_desc_sa8775p },
	{ .compatible = "qcom,sc7180-dp", .data = &msm_dp_desc_sc7180 },
	{ .compatible = "qcom,sc7280-dp", .data = &msm_dp_desc_sc7280 },
	{ .compatible = "qcom,sc7280-edp", .data = &msm_dp_desc_sc7280 },
	{ .compatible = "qcom,sc8180x-dp", .data = &msm_dp_desc_sc8180x },
	{ .compatible = "qcom,sc8180x-edp", .data = &msm_dp_desc_sc8180x },
	{ .compatible = "qcom,sc8280xp-dp", .data = &msm_dp_desc_sc8280xp },
	{ .compatible = "qcom,sc8280xp-edp", .data = &msm_dp_desc_sc8280xp },
	{ .compatible = "qcom,sdm845-dp", .data = &msm_dp_desc_sdm845 },
	{ .compatible = "qcom,sm8350-dp", .data = &msm_dp_desc_sc7180 },
	{ .compatible = "qcom,sm8650-dp", .data = &msm_dp_desc_sm8650 },
	{ .compatible = "qcom,x1e80100-dp", .data = &msm_dp_desc_x1e80100 },
	{}
};
MODULE_DEVICE_TABLE(of, msm_dp_dt_match);

static struct msm_dp_display_private *dev_get_dp_display_private(struct device *dev)
{
	struct msm_dp *dp = dev_get_drvdata(dev);

	return container_of(dp, struct msm_dp_display_private, msm_dp_display);
}

void msm_dp_display_signal_audio_start(struct msm_dp *msm_dp_display)
{
	struct msm_dp_display_private *dp;

	dp = container_of(msm_dp_display, struct msm_dp_display_private, msm_dp_display);

	reinit_completion(&dp->audio_comp);
}

void msm_dp_display_signal_audio_complete(struct msm_dp *msm_dp_display)
{
	struct msm_dp_display_private *dp;

	dp = container_of(msm_dp_display, struct msm_dp_display_private, msm_dp_display);

	complete_all(&dp->audio_comp);
}

static void msm_dp_display_reset_link_status(struct msm_dp_display_private *dp)
{
	lockdep_assert_held(&dp->plugged_lock);

	dp->link_failed = false;
	dp->link_status_notified = false;
}

static void msm_dp_display_link_status_work(struct work_struct *work)
{
	struct msm_dp_display_private *dp = container_of(work,
			struct msm_dp_display_private, link_status_work);
	struct drm_connector *connector = dp->msm_dp_display.connector;
	bool notify;

	scoped_guard(mutex, &dp->plugged_lock) {
		/* Skip failures superseded before this work starts. */
		if (!dp->link_failed)
			return;

		notify = !dp->link_status_notified;
		dp->link_status_notified = true;
	}

	/* The helper takes connection_mutex, so drop plugged_lock first. */
	drm_connector_set_link_status_property(connector,
					       DRM_MODE_LINK_STATUS_BAD);

	/* fbdev can retry the modeset synchronously from this notification. */
	if (notify)
		drm_kms_helper_connector_hotplug_event(connector);
}

static void msm_dp_usb4_detach_locked(struct device *dev);
static void msm_dp_hpd_work(struct work_struct *work);

static int msm_dp_display_bind(struct device *dev, struct device *master,
			   void *data)
{
	int rc = 0;
	struct msm_dp_display_private *dp = dev_get_dp_display_private(dev);
	struct msm_drm_private *priv = dev_get_drvdata(master);
	struct drm_device *drm = priv->dev;

	dp->msm_dp_display.drm_dev = drm;
	priv->kms->dp[dp->id] = &dp->msm_dp_display;

	dp->drm_dev = drm;
	dp->aux->drm_dev = drm;
	rc = msm_dp_aux_register(dp->aux);
	if (rc) {
		DRM_ERROR("DRM DP AUX register failed\n");
		goto end;
	}

	mutex_lock(&dp->usb4_lock);
	dp->usb4_bound = true;
	mutex_unlock(&dp->usb4_lock);
	return 0;
end:
	return rc;
}

static void msm_dp_display_unbind(struct device *dev, struct device *master,
			      void *data)
{
	struct msm_dp_display_private *dp = dev_get_dp_display_private(dev);
	struct msm_drm_private *priv = dev_get_drvdata(master);

	cancel_work_sync(&dp->link_status_work);

	/* Stop new attachment/events before draining work using DRM objects. */
	mutex_lock(&dp->usb4_lock);
	dp->usb4_bound = false;
	mutex_unlock(&dp->usb4_lock);
	msm_dp_usb4_detach_locked(dev);

	of_dp_aux_depopulate_bus(dp->aux);

	msm_dp_aux_unregister(dp->aux);
	dp->drm_dev = NULL;
	dp->aux->drm_dev = NULL;
	priv->kms->dp[dp->id] = NULL;
}

static const struct component_ops msm_dp_display_comp_ops = {
	.bind = msm_dp_display_bind,
	.unbind = msm_dp_display_unbind,
};

static int msm_dp_display_lttpr_init(struct msm_dp_display_private *dp, u8 *dpcd)
{
	int rc, lttpr_count;

	if (drm_dp_read_lttpr_common_caps(dp->aux, dpcd, dp->link->lttpr_common_caps))
		return 0;

	lttpr_count = drm_dp_lttpr_count(dp->link->lttpr_common_caps);
	rc = drm_dp_lttpr_init(dp->aux, lttpr_count);
	if (rc) {
		DRM_ERROR("failed to set LTTPRs transparency mode, rc=%d\n", rc);
		return 0;
	}

	return lttpr_count;
}

static int msm_dp_display_process_hpd_high(struct msm_dp_display_private *dp)
{
	struct drm_connector *connector = dp->msm_dp_display.connector;
	const struct drm_display_info *info = &connector->display_info;
	int rc = 0;
	u8 dpcd[DP_RECEIVER_CAP_SIZE];
	const struct drm_edid *drm_edid = NULL;

	if (dp->msm_dp_display.is_edp && dp->panel->caps_cached) {
		memcpy(dpcd, dp->panel->dpcd, sizeof(dpcd));
	} else {
		dp->panel->link_caps_valid = false;
		rc = drm_dp_read_dpcd_caps(dp->aux, dpcd);
		if (rc)
			goto end;
	}

	/* Reapply the LTTPR mode even when receiver capabilities are cached. */
	dp->link->lttpr_count = msm_dp_display_lttpr_init(dp, dpcd);

	rc = msm_dp_panel_read_link_caps(dp->panel, connector);
	if (rc)
		goto end;

	drm_edid = drm_edid_read_ddc(connector, &dp->aux->ddc);
	drm_edid_connector_update(connector, drm_edid);

	if (!drm_edid) {
		DRM_ERROR("panel edid read failed\n");
		/* check edid read fail is due to unplug */
		if (!msm_dp_aux_is_link_connected(dp->aux))
			return -ETIMEDOUT;
	}

	msm_dp_link_process_request(dp->link);

	if (!dp->msm_dp_display.is_edp)
		drm_dp_set_subconnector_property(connector,
						 connector_status_connected,
						 dp->panel->dpcd,
						 dp->panel->downstream_ports);

	dp->msm_dp_display.psr_supported = dp->panel->psr_cap.version && psr_enabled;

	dp->audio_supported = info->has_audio;
	msm_dp_panel_handle_sink_request(dp->panel, drm_edid);

	/*
	 * set sink to normal operation mode -- D0
	 * before dpcd read
	 */
	msm_dp_link_psm_config(dp->link, &dp->panel->link_info, false);

	msm_dp_link_reset_phy_params_vx_px(dp->link);

end:
	drm_edid_free(drm_edid);
	return rc;
}

/**
 * msm_dp_display_host_phy_init() - start up DP PHY
 * @dp: main display data structure
 *
 * Prepare DP PHY for the AUX transactions to succeed.
 *
 * Returns: 1 if this call initialized the PHY, 0 if it was already
 * initialized, or a negative error code on failure.
 */
static int msm_dp_display_host_phy_init(struct msm_dp_display_private *dp)
{
	int ret;

	drm_dbg_dp(dp->drm_dev, "type=%d core_init=%d phy_init=%d\n",
		dp->msm_dp_display.connector_type, dp->core_initialized,
		dp->phy_initialized);

	if (!dp->phy_initialized) {
		ret = msm_dp_ctrl_phy_init(dp->ctrl);
		if (ret)
			return ret;
		dp->phy_initialized = true;
		return 1;
	}

	return 0;
}

static void msm_dp_usb4_release_trace(struct msm_dp_display_private *dp,
				      const char *phase)
{
	if (dp->aux && msm_dp_aux_usb4_attached(dp->aux))
		dev_info(&dp->msm_dp_display.pdev->dev,
			 "USB4 release trace: %s power=%d link_ref=%d phy=%d core=%d\n",
			 phase, dp->msm_dp_display.power_on, dp->link_pm_ref,
			 dp->phy_initialized, dp->core_initialized);
}

static void msm_dp_display_host_phy_exit(struct msm_dp_display_private *dp)
{
	drm_dbg_dp(dp->drm_dev, "type=%d core_init=%d phy_init=%d\n",
		dp->msm_dp_display.connector_type, dp->core_initialized,
		dp->phy_initialized);

	if (dp->phy_initialized) {
		msm_dp_ctrl_phy_exit(dp->ctrl);
		dp->phy_initialized = false;
	}
}

static void msm_dp_display_host_init(struct msm_dp_display_private *dp)
{
	drm_dbg_dp(dp->drm_dev, "type=%d core_init=%d phy_init=%d\n",
		dp->msm_dp_display.connector_type, dp->core_initialized,
		dp->phy_initialized);

	msm_dp_ctrl_core_clk_enable(dp->ctrl);
	msm_dp_ctrl_reset(dp->ctrl, dp->panel);
	msm_dp_ctrl_enable_irq(dp->ctrl);
	msm_dp_aux_init(dp->aux);
	dp->core_initialized = true;
}

static void msm_dp_display_host_deinit(struct msm_dp_display_private *dp)
{
	drm_dbg_dp(dp->drm_dev, "type=%d core_init=%d phy_init=%d\n",
		dp->msm_dp_display.connector_type, dp->core_initialized,
		dp->phy_initialized);

	msm_dp_ctrl_reset(dp->ctrl, dp->panel);
	msm_dp_ctrl_disable_irq(dp->ctrl);
	msm_dp_aux_deinit(dp->aux);
	msm_dp_ctrl_core_clk_disable(dp->ctrl);
	dp->core_initialized = false;
}

static int msm_dp_display_set_video_test_locked(struct msm_dp_display_private *dp,
						bool enable)
{
	lockdep_assert_held(&dp->plugged_lock);

	if (enable && dp->video_test_blocked)
		return -EBUSY;

	dp->panel->video_test = enable;
	return 0;
}

static void msm_dp_display_handle_video_request(struct msm_dp_display_private *dp)
{
	if (dp->link->sink_request & DP_TEST_LINK_VIDEO_PATTERN) {
		if (msm_dp_display_set_video_test_locked(dp, true))
			dp->link->test_response = DP_TEST_NAK;
		msm_dp_link_send_test_response(dp->link);
	}
}

static int msm_dp_display_handle_irq_hpd(struct msm_dp_display_private *dp)
{
	u32 sink_request = dp->link->sink_request;

	drm_dbg_dp(dp->drm_dev, "%d\n", sink_request);

	msm_dp_ctrl_handle_sink_request(dp->ctrl, dp->panel);

	if (sink_request & DP_TEST_LINK_VIDEO_PATTERN)
		msm_dp_display_handle_video_request(dp);

	return 0;
}

/* The native sink was reported gone; a USB4 tunnel reports HPD separately. */
static bool msm_dp_display_hpd_gone(struct msm_dp_display_private *dp)
{
	return READ_ONCE(dp->hpd_status) == connector_status_disconnected &&
	       !msm_dp_aux_usb4_attached(dp->aux);
}

static int msm_dp_hpd_plug_handle(struct msm_dp_display_private *dp)
{
	int ret;
	struct platform_device *pdev = dp->msm_dp_display.pdev;

	drm_dbg_dp(dp->drm_dev, "Before, type=%d sink_count=%d\n",
			dp->msm_dp_display.connector_type,
			dp->link->sink_count);

	ret = pm_runtime_resume_and_get(&pdev->dev);
	if (ret) {
		DRM_ERROR("failed to pm_runtime_resume\n");
		return ret;
	}

	mutex_lock(&dp->plugged_lock);

	/* eDP calls this for every enable, including automatic retries. */
	if (!dp->msm_dp_display.is_edp && !dp->plugged)
		msm_dp_display_reset_link_status(dp);

	msm_dp_aux_enable_xfers(dp->aux, true);

	ret = msm_dp_display_host_phy_init(dp);
	if (ret < 0) {
		msm_dp_aux_enable_xfers(dp->aux, false);
		mutex_unlock(&dp->plugged_lock);
		pm_runtime_put_sync(&pdev->dev);
		return ret;
	}

	/* Pairs with the barrier in msm_dp_bridge_hpd_notify(). */
	smp_mb();
	if (msm_dp_display_hpd_gone(dp))
		msm_dp_aux_enable_xfers(dp->aux, false);

	ret = msm_dp_display_process_hpd_high(dp);

	drm_dbg_dp(dp->drm_dev, "After, type=%d sink_count=%d\n",
			dp->msm_dp_display.connector_type,
			dp->link->sink_count);

	dp->plugged = true;
	mutex_unlock(&dp->plugged_lock);

	return ret;
};

static void msm_dp_display_handle_plugged_change(struct msm_dp *msm_dp_display,
		bool plugged)
{
	struct msm_dp_display_private *dp;

	dp = container_of(msm_dp_display,
			struct msm_dp_display_private, msm_dp_display);

	/* notify audio subsystem only if sink supports audio */
	if (dp->audio_supported)
		drm_connector_hdmi_audio_plugged_notify(msm_dp_display->connector,
							plugged);
}

static int msm_dp_hpd_unplug_handle(struct msm_dp_display_private *dp)
{
	struct platform_device *pdev = dp->msm_dp_display.pdev;

	mutex_lock(&dp->plugged_lock);

	if (!dp->msm_dp_display.is_edp)
		msm_dp_display_reset_link_status(dp);

	dp->panel->video_test = false;

	msm_dp_usb4_release_trace(dp, "unplug enter");
	msm_dp_aux_enable_xfers(dp->aux, false);

	drm_dbg_dp(dp->drm_dev, "Before, type=%d sink_count=%d\n",
			dp->msm_dp_display.connector_type,
			dp->link->sink_count);

	/* eDP uses this path for power-down, not a change of sink. */
	if (!dp->msm_dp_display.is_edp) {
		dp->panel->link_caps_valid = false;
		dp->panel->caps_cached = false;
	}
	if (!dp->plugged) {
		mutex_unlock(&dp->plugged_lock);
		return 0;
	}

	/* Don't forget modes for eDP */
	if (!dp->msm_dp_display.is_edp)
		drm_edid_connector_update(dp->msm_dp_display.connector, NULL);

	/* triggered by irq_hdp with sink_count = 0 */
	if (dp->link->sink_count == 0)
		msm_dp_display_host_phy_exit(dp);

	/*
	 * We don't need separate work for disconnect as
	 * connect/attention interrupts are disabled
	 */
	if (!dp->msm_dp_display.is_edp)
		drm_dp_set_subconnector_property(dp->msm_dp_display.connector,
						 connector_status_disconnected,
						 dp->panel->dpcd,
						 dp->panel->downstream_ports);

	/* signal the disconnect event early to ensure proper teardown */
	msm_dp_display_handle_plugged_change(&dp->msm_dp_display, false);

	drm_dbg_dp(dp->drm_dev, "After, type=%d, sink_count=%d\n",
			dp->msm_dp_display.connector_type,
			dp->link->sink_count);

	dp->plugged = false;
	mutex_unlock(&dp->plugged_lock);

	msm_dp_usb4_release_trace(dp, "unplug runtime put enter");
	pm_runtime_put_sync(&pdev->dev);
	msm_dp_usb4_release_trace(dp, "unplug runtime put returned");

	return 0;
}

static int msm_dp_irq_hpd_handle(struct msm_dp_display_private *dp)
{
	u32 sink_request;
	int rc = 0;

	guard(mutex)(&dp->plugged_lock);

	/* irq_hpd can happen at either connected or disconnected state */
	drm_dbg_dp(dp->drm_dev, "Before, type=%d, sink_count=%d\n",
			dp->msm_dp_display.connector_type,
			dp->link->sink_count);

	/* check for any test request issued by sink */
	rc = msm_dp_link_process_request(dp->link);
	if (!rc) {
		sink_request = dp->link->sink_request;
		drm_dbg_dp(dp->drm_dev, "sink_request=%d\n", sink_request);
		if (sink_request & DS_PORT_STATUS_CHANGED) {
			msm_dp_display_reset_link_status(dp);
			rc = msm_dp_display_process_hpd_high(dp);
		} else {
			rc = msm_dp_display_handle_irq_hpd(dp);
		}
	}

	drm_dbg_dp(dp->drm_dev, "After, type=%d, sink_count=%d\n",
			dp->msm_dp_display.connector_type,
			dp->link->sink_count);

	return rc;
}

/* Candidate-only handoff: Type-C USB4 negotiation is not a display event. */
static void msm_dp_usb4_hpd_work(struct work_struct *work)
{
	struct msm_dp_display_private *dp =
		container_of(work, struct msm_dp_display_private, usb4_hpd_work);
	bool connected, irq;
	int ret = 0;

	mutex_lock(&dp->usb4_lock);
	if (!dp->usb4_bound || !dp->usb4_attached || !dp->msm_dp_display.connector) {
		mutex_unlock(&dp->usb4_lock);
		return;
	}
	connected = dp->usb4_connected;
	irq = dp->usb4_irq;
	dp->usb4_irq = false;
	mutex_unlock(&dp->usb4_lock);

	/* Never block the host's mailbox worker behind a modeset or AUX I/O. */
	msm_dp_aux_usb4_set_hpd(dp->aux, connected);
	if (connected) {
		if (!dp->plugged)
			ret = msm_dp_hpd_plug_handle(dp);
		else if (irq)
			ret = msm_dp_irq_hpd_handle(dp);
	} else {
		ret = msm_dp_hpd_unplug_handle(dp);
	}
	if (ret)
		dev_err(&dp->msm_dp_display.pdev->dev,
			"USB4 display event failed: %d\n", ret);
	if (dp->drm_dev)
		drm_kms_helper_hotplug_event(dp->drm_dev);
}

static int msm_dp_usb4_attach_locked(struct device *dev, struct drm_dp_aux *aux,
		      const struct msm_dp_usb4_ops *ops, void *data)
{
	struct msm_dp_display_private *dp;
	int ret;

	if (!dev || !aux || !aux->transfer || !ops || !ops->configure_link)
		return -ENODEV;
	if (!dev_get_drvdata(dev))
		return -EPROBE_DEFER;
	dp = dev_get_dp_display_private(dev);
	if (dp->id != MSM_DP_CONTROLLER_0 || dp->msm_dp_display.is_edp)
		return -ENODEV;
	if (!dp->msm_dp_display.connector || !dp->drm_dev || !dp->drm_dev->registered)
		return -EPROBE_DEFER;
	mutex_lock(&dp->usb4_lock);
	if (!dp->usb4_bound || !dp->drm_dev) {
		ret = -EPROBE_DEFER;
		goto out;
	}
	if (dp->usb4_attached || dp->plugged || dp->link_pm_ref) {
		ret = -EBUSY;
		goto out;
	}
	ret = msm_dp_aux_usb4_set(dp->aux, aux, ops, data);
	if (!ret) {
		dp->usb4_attached = true;
		dp->usb4_connected = false;
		dp->usb4_irq = false;
	}
out:
	mutex_unlock(&dp->usb4_lock);
	return ret;
}

int msm_dp_usb4_attach(struct device *dev, struct drm_dp_aux *aux,
		      const struct msm_dp_usb4_ops *ops, void *data)
{
	int ret;

	if (!dev)
		return -ENODEV;
	device_lock(dev);
	ret = msm_dp_usb4_attach_locked(dev, aux, ops, data);
	device_unlock(dev);
	return ret;
}
EXPORT_SYMBOL_GPL(msm_dp_usb4_attach);

static int msm_dp_usb4_hpd_locked(struct device *dev, bool connected, bool irq)
{
	struct msm_dp_display_private *dp;
	int ret = 0;

	if (!dev || !dev_get_drvdata(dev))
		return -ENODEV;
	dp = dev_get_dp_display_private(dev);
	mutex_lock(&dp->usb4_lock);
	if (!dp->usb4_bound || !dp->usb4_attached) {
		ret = -ENODEV;
	} else {
		dp->usb4_connected = connected;
		dp->usb4_irq |= irq;
		schedule_work(&dp->usb4_hpd_work);
	}
	mutex_unlock(&dp->usb4_lock);
	return ret;
}

int msm_dp_usb4_hpd(struct device *dev, bool connected, bool irq)
{
	int ret;

	if (!dev)
		return -ENODEV;
	device_lock(dev);
	ret = msm_dp_usb4_hpd_locked(dev, connected, irq);
	device_unlock(dev);
	return ret;
}
EXPORT_SYMBOL_GPL(msm_dp_usb4_hpd);

int msm_dp_usb4_sleep_prepare(struct device *dev)
{
	struct msm_dp_display_private *dp;
	int ret;

	if (!dev)
		return -ENODEV;
	device_lock(dev);
	if (!dev_get_drvdata(dev)) {
		ret = -ENODEV;
		goto out;
	}
	dp = dev_get_dp_display_private(dev);
	if (!dp || !dp->drm_dev || !dp->usb4_attached) {
		ret = -ENODEV;
		goto out;
	}
	/* Drain HPD before taking the atomic snapshot, without a modeset lock. */
	flush_work(&dp->usb4_hpd_work);
	ret = msm_kms_usb4_sleep_prepare(dp->drm_dev);
	dev_dbg(dev, "USB4 sleep modeset saved: ret=%d power=%d link_ref=%d\n",
		ret, dp->msm_dp_display.power_on, dp->link_pm_ref);
out:
	device_unlock(dev);
	return ret;
}
EXPORT_SYMBOL_GPL(msm_dp_usb4_sleep_prepare);

int msm_dp_usb4_sleep_complete(struct device *dev)
{
	struct msm_dp_display_private *dp;
	int ret;

	if (!dev)
		return -ENODEV;
	device_lock(dev);
	if (!dev_get_drvdata(dev)) {
		ret = -ENODEV;
		goto out;
	}
	dp = dev_get_dp_display_private(dev);
	if (!dp || !dp->drm_dev) {
		ret = -ENODEV;
		goto out;
	}
	flush_work(&dp->usb4_hpd_work);
	ret = msm_kms_usb4_sleep_complete(dp->drm_dev);
	dev_dbg(dev, "USB4 sleep modeset restored: ret=%d power=%d link_ref=%d\n",
		ret, dp->msm_dp_display.power_on, dp->link_pm_ref);
out:
	device_unlock(dev);
	return ret;
}
EXPORT_SYMBOL_GPL(msm_dp_usb4_sleep_complete);

/* Stop reporting HPD before release. DRM owns active-stream teardown. */
static int msm_dp_usb4_hpd_sync_locked(struct device *dev, bool connected, bool irq)
{
	struct msm_dp_display_private *dp;
	int ret;

	dev_dbg(dev, "USB4 HPD sync: enter connected=%d\n", connected);
	ret = msm_dp_usb4_hpd_locked(dev, connected, irq);
	if (ret)
		return ret;
	dp = dev_get_dp_display_private(dev);
	dev_dbg(dev, "USB4 HPD sync: flush enter\n");
	flush_work(&dp->usb4_hpd_work);
	dev_dbg(dev, "USB4 HPD sync: flush returned power=%d link_ref=%d phy=%d core=%d\n",
		dp->msm_dp_display.power_on, dp->link_pm_ref,
		dp->phy_initialized, dp->core_initialized);
	if (!connected) {
		/* Userspace completes the atomic disable after HPD. Do not report
		 * release failure just because that commit has not run yet.
		 */
		if (!wait_event_timeout(dp->usb4_stop_wait,
				!READ_ONCE(dp->msm_dp_display.power_on) &&
				!READ_ONCE(dp->link_pm_ref), msecs_to_jiffies(1000)))
			return -ETIMEDOUT;
		mutex_lock(&dp->usb4_link_lock);
		if (dp->msm_dp_display.power_on || dp->link_pm_ref) {
			ret = -EBUSY;
		} else if (dp->phy_initialized) {
			/* Unplug may already have dropped its runtime-PM reference. */
			dev_dbg(dev, "USB4 HPD sync: resume for PHY exit\n");
			ret = pm_runtime_resume_and_get(dev);
			dev_dbg(dev, "USB4 HPD sync: resume returned %d\n", ret);
			if (!ret) {
				dev_dbg(dev, "USB4 HPD sync: PHY exit enter\n");
				msm_dp_display_host_phy_exit(dp);
				dev_dbg(dev, "USB4 HPD sync: PHY exit returned, runtime put\n");
				pm_runtime_put_sync(dev);
				dev_dbg(dev, "USB4 HPD sync: runtime put returned\n");
			}
		}
		mutex_unlock(&dp->usb4_link_lock);
	}
	return ret;
}

int msm_dp_usb4_hpd_sync(struct device *dev, bool connected, bool irq)
{
	int ret;

	if (!dev)
		return -ENODEV;
	device_lock(dev);
	ret = msm_dp_usb4_hpd_sync_locked(dev, connected, irq);
	device_unlock(dev);
	return ret;
}
EXPORT_SYMBOL_GPL(msm_dp_usb4_hpd_sync);

static void msm_dp_usb4_detach_locked(struct device *dev)
{
	struct msm_dp_display_private *dp;

	if (!dev || !dev_get_drvdata(dev))
		return;
	dp = dev_get_dp_display_private(dev);
	mutex_lock(&dp->usb4_lock);
	dp->usb4_attached = false;
	mutex_unlock(&dp->usb4_lock);
	cancel_work_sync(&dp->usb4_hpd_work);
	mutex_lock(&dp->usb4_lock);
	if (msm_dp_aux_usb4_attached(dp->aux)) {
		msm_dp_aux_usb4_set_hpd(dp->aux, false);
		msm_dp_hpd_unplug_handle(dp);
		msm_dp_aux_usb4_set(dp->aux, NULL, NULL, NULL);
		if (dp->usb4_bound && dp->drm_dev)
			drm_kms_helper_hotplug_event(dp->drm_dev);
	}
	mutex_unlock(&dp->usb4_lock);
}

void msm_dp_usb4_detach(struct device *dev)
{
	if (!dev)
		return;
	device_lock(dev);
	msm_dp_usb4_detach_locked(dev);
	device_unlock(dev);
}
EXPORT_SYMBOL_GPL(msm_dp_usb4_detach);

static void msm_dp_display_deinit_sub_modules(struct msm_dp_display_private *dp)
{
	msm_dp_audio_put(dp->audio);
	msm_dp_aux_put(dp->aux);
}

static int msm_dp_init_sub_modules(struct msm_dp_display_private *dp)
{
	int rc = 0;
	struct device *dev = &dp->msm_dp_display.pdev->dev;
	struct phy *phy;

	phy = devm_phy_get(dev, "dp");
	if (IS_ERR(phy))
		return PTR_ERR(phy);

	rc = phy_set_mode_ext(phy, PHY_MODE_DP,
			      dp->msm_dp_display.is_edp ? PHY_SUBMODE_EDP : PHY_SUBMODE_DP);
	if (rc) {
		DRM_ERROR("failed to set phy submode, rc = %d\n", rc);
		goto error;
	}

	dp->aux = msm_dp_aux_get(dev, phy, dp->msm_dp_display.is_edp, dp->aux_base);
	if (IS_ERR(dp->aux)) {
		rc = PTR_ERR(dp->aux);
		DRM_ERROR("failed to initialize aux, rc = %d\n", rc);
		dp->aux = NULL;
		goto error;
	}

	dp->link = msm_dp_link_get(dev, dp->aux);
	if (IS_ERR(dp->link)) {
		rc = PTR_ERR(dp->link);
		DRM_ERROR("failed to initialize link, rc = %d\n", rc);
		dp->link = NULL;
		goto error_link;
	}

	dp->panel = msm_dp_panel_get(dev, dp->aux, dp->link, dp->link_base, dp->p0_base);
	if (IS_ERR(dp->panel)) {
		rc = PTR_ERR(dp->panel);
		DRM_ERROR("failed to initialize panel, rc = %d\n", rc);
		dp->panel = NULL;
		goto error_link;
	}

	dp->ctrl = msm_dp_ctrl_get(dev, dp->link, dp->aux,
				   phy, dp->ahb_base, dp->link_base);
	if (IS_ERR(dp->ctrl)) {
		rc = PTR_ERR(dp->ctrl);
		DRM_ERROR("failed to initialize ctrl, rc = %d\n", rc);
		dp->ctrl = NULL;
		goto error_link;
	}

	dp->audio = msm_dp_audio_get(dp->msm_dp_display.pdev, dp->link_base);
	if (IS_ERR(dp->audio)) {
		rc = PTR_ERR(dp->audio);
		pr_err("failed to initialize audio, rc = %d\n", rc);
		dp->audio = NULL;
		goto error_link;
	}

	return rc;

error_link:
	msm_dp_aux_put(dp->aux);
error:
	return rc;
}

static enum drm_mode_status msm_dp_display_check_mode(const struct msm_dp_display_private *dp,
						      const struct drm_display_mode *mode,
						      bool *dsc_en,
						      struct drm_dsc_config *dsc,
						      struct msm_dp_dsc_params *params);

static int msm_dp_display_set_mode(struct msm_dp *msm_dp_display,
				   const struct drm_display_mode *adjusted_mode,
				   struct msm_dp_panel *msm_dp_panel,
				   const struct msm_dp_bridge_state *state,
				   const struct msm_dp_bridge_state *old_state)
{
	struct msm_dp_display_private *dp;
	u32 bpp;

	dp = container_of(msm_dp_display, struct msm_dp_display_private, msm_dp_display);

	guard(mutex)(&dp->plugged_lock);

	dp->video_test_blocked = state->hdr_enabled;

	/* A checked HDR modeset supersedes any intervening video test request. */
	if (state->hdr_enabled)
		dp->panel->video_test = false;

	if (dp->panel->video_test)
		bpp = msm_dp_link_bit_depth_to_bpp(dp->link->test_video.test_bit_depth);
	else
		bpp = state->bpp;

	dp->sdp_needs_flush = old_state->vsc_enabled || state->vsc_enabled ||
		old_state->hdr_enabled || state->hdr_enabled;
	msm_dp_panel_init_panel_info(msm_dp_panel, adjusted_mode, bpp ? bpp : 24);

	msm_dp_panel->msm_dp_mode.dsc_en = false;
	/*
	 * msm_dp_display_check_video_test() takes plugged_lock itself, which
	 * set_mode already holds; read the field directly under our guard.
	 * (Glymur hunk interaction: c0d675267dade + 36091b38f9c6a deadlocked
	 * every eDP modeset on denali.)
	 */
	if (!msm_dp_display->panel->video_test) {
		struct msm_dp_display_mode *dp_mode = &msm_dp_panel->msm_dp_mode;
		bool dsc_en = false;

		if (msm_dp_display_check_mode(dp, adjusted_mode, &dsc_en,
					      &dp_mode->dsc, &dp_mode->dsc_params) == MODE_OK &&
		    dsc_en) {
			dp_mode->dsc_en = true;
			dp_mode->bpp = MSM_DP_DSC_SRC_BPP;
		}
	}

	drm_dbg_dp(dp->drm_dev, "%dx%d@%d bpp=%d dsc=%d\n",
		   adjusted_mode->hdisplay, adjusted_mode->vdisplay,
		   drm_mode_vrefresh(adjusted_mode), msm_dp_panel->msm_dp_mode.bpp,
		   msm_dp_panel->msm_dp_mode.dsc_en);

	/* populate wide_bus_support to different layers */
	dp->ctrl->wide_bus_en =
		msm_dp_panel->msm_dp_mode.out_fmt_is_yuv_420 ? false : dp->wide_bus_supported;
	return 0;
}

int msm_dp_display_atomic_check(struct msm_dp *msm_dp_display,
				struct msm_dp_bridge_state *state,
				const struct drm_display_mode *mode,
				const struct drm_connector_state *conn_state)
{
	const struct drm_display_info *info = &conn_state->connector->display_info;
	struct msm_dp_display_private *dp;
	unsigned int clock = mode->clock;
	int bpp, ret;

	dp = container_of(msm_dp_display, struct msm_dp_display_private, msm_dp_display);

	guard(mutex)(&dp->plugged_lock);

	if (!dp->panel->link_caps_valid)
		return -EINVAL;

	ret = msm_dp_utils_pack_hdr_sdp(conn_state, &state->hdr_sdp);
	if (ret)
		return ret;

	state->hdr_enabled = !!conn_state->hdr_output_metadata;
	if (state->hdr_enabled && dp->panel->hw_revision < DP_HW_VERSION_1_0)
		return -EINVAL;

	bpp = msm_dp_utils_select_bpp(info->bpc, conn_state->max_requested_bpc ?: 8,
				      clock, dp->panel->link_info.rate,
				      dp->panel->link_info.num_lanes,
				      drm_mode_is_420_only(info, mode),
				      state->hdr_enabled && state->hdr_sdp.db[2] !=
				      HDMI_EOTF_TRADITIONAL_GAMMA_SDR);
	if (bpp < 0)
		return bpp;

	state->bpp = bpp;
	state->colorspace = conn_state->colorspace;
	state->vsc_enabled = drm_mode_is_420_only(info, mode) ||
			     state->colorspace != DRM_MODE_COLORIMETRY_DEFAULT ||
			     state->hdr_enabled;
	if (!state->vsc_enabled)
		return 0;

	if (dp->panel->link_caps_valid && !dp->panel->vsc_sdp_supported)
		return -EINVAL;

	return msm_dp_utils_pack_vsc_sdp(&state->vsc_sdp, state->colorspace,
					bpp / 3, drm_mode_is_420_only(info, mode));
}

static int msm_dp_display_prepare(struct msm_dp_display_private *dp)
{
	struct msm_dp *msm_dp_display = &dp->msm_dp_display;
	int rc;

	if (msm_dp_display->is_edp) {
		rc = msm_dp_hpd_plug_handle(dp);
		if (rc)
			return rc;
	}

	rc = pm_runtime_resume_and_get(&msm_dp_display->pdev->dev);
	if (rc) {
		DRM_ERROR("failed to pm_runtime_resume\n");
		return rc;
	}

	dp->stream_pm_active = true;
	dp->link_pm_ref = true;

	return 0;
}

static int msm_dp_display_prepare_link_locked(struct msm_dp_display_private *dp,
					      const struct msm_dp_bridge_state *state)
{
	struct msm_dp *msm_dp_display = &dp->msm_dp_display;
	int rc = 0;
	bool force_link_train = false;

	drm_dbg_dp(dp->drm_dev, "sink_count=%d\n", dp->link->sink_count);

	lockdep_assert_held(&dp->plugged_lock);

	if (state->vsc_enabled && !dp->panel->vsc_sdp_supported)
		return -EINVAL;

	if (dp->link->sink_count == 0)
		return -ENOTCONN;

	if (!msm_dp_display->power_on) {
		rc = msm_dp_display_host_phy_init(dp);
		if (rc < 0)
			return rc;
		force_link_train = true;
	}

	dp->stream_link_attempted = true;
	rc = msm_dp_ctrl_on_link(dp->ctrl, dp->panel);
	if (rc) {
		DRM_ERROR("Failed link training (rc=%d)\n", rc);
		return rc;
	}

	/* Autonomous USB4 training above already completed receiver training and
	 * clock synchronization. Native stream preparation would train it again.
	 */
	if (msm_dp_aux_usb4_attached(dp->aux))
		return 0;

	return msm_dp_ctrl_prepare_stream_on(dp->ctrl, dp->panel, force_link_train);
}

static int msm_dp_display_enable(struct msm_dp_display_private *dp,
				 struct msm_dp_panel *msm_dp_panel,
				 const struct msm_dp_bridge_state *state)
{
	int rc = 0;
	struct msm_dp *msm_dp_display = &dp->msm_dp_display;

	lockdep_assert_held(&dp->plugged_lock);

	drm_dbg_dp(dp->drm_dev, "sink_count=%d\n", dp->link->sink_count);
	if (msm_dp_display->power_on) {
		drm_dbg_dp(dp->drm_dev, "Link already setup, return\n");
		return 0;
	}

	rc = msm_dp_ctrl_on_stream(dp->ctrl, msm_dp_panel, state);
	if (!rc)
		msm_dp_display->power_on = true;

	return rc;
}

static int msm_dp_display_post_enable(struct msm_dp *msm_dp_display,
				      const struct msm_dp_bridge_state *state)
{
	struct msm_dp_display_private *dp;
	u32 rate;

	dp = container_of(msm_dp_display, struct msm_dp_display_private, msm_dp_display);

	lockdep_assert_held(&dp->plugged_lock);

	rate = dp->link->link_params.rate;

	if (dp->audio_supported) {
		dp->audio->bw_code = drm_dp_link_rate_to_bw_code(rate);
		dp->audio->lane_count = dp->link->link_params.num_lanes;
	}

	/* signal the connect event late to synchronize video and display */
	msm_dp_display_handle_plugged_change(msm_dp_display, true);

	if (msm_dp_display->psr_supported)
		msm_dp_ctrl_config_psr(dp->ctrl, dp->panel, !state->vsc_enabled);

	return 0;
}

static void msm_dp_display_audio_notify_disable(struct msm_dp_display_private *dp)
{
	struct msm_dp *msm_dp_display = &dp->msm_dp_display;

	/* wait only if audio was enabled */
	if (msm_dp_display->audio_enabled) {
		/* signal the disconnect event */
		msm_dp_display_handle_plugged_change(msm_dp_display, false);
		if (!wait_for_completion_timeout(&dp->audio_comp,
				HZ * 5))
			DRM_ERROR("audio comp timeout\n");
	}

	msm_dp_display->audio_enabled = false;
}

static int msm_dp_display_disable(struct msm_dp_display_private *dp,
				  struct msm_dp_panel *msm_dp_panel)
{
	struct msm_dp *msm_dp_display = &dp->msm_dp_display;

	lockdep_assert_held(&dp->plugged_lock);

	dp->video_test_blocked = false;

	if (!msm_dp_display->power_on)
		return 0;

	msm_dp_panel_disable_vsc_sdp(msm_dp_panel);
	msm_dp_panel_disable_hdr_sdp(msm_dp_panel);

	msm_dp_ctrl_off_pixel_clk(dp->ctrl);

	/* dongle is still connected but sinks are disconnected */
	if (dp->link->sink_count == 0)
		msm_dp_link_psm_config(dp->link, &msm_dp_panel->link_info, true);

	msm_dp_ctrl_off_link(dp->ctrl, msm_dp_panel);
	dp->stream_link_attempted = false;

	if (dp->link->sink_count == 0)
		/* re-init the PHY so that we can listen to Dongle disconnect */
		msm_dp_ctrl_reinit_phy(dp->ctrl);
	else
		msm_dp_display_host_phy_exit(dp);

	msm_dp_display->power_on = false;

	drm_dbg_dp(dp->drm_dev, "sink count: %d\n", dp->link->sink_count);
	return 0;
}

/*
 * Two DPU layer mixers of 2560 pixels feed one DisplayPort interface through
 * the 3D merge block. Wider modes need four mixers, which the DPU combines
 * into a single interface only through the four-encoder DSC merge path.
 */
#define DP_MAX_UNCOMPRESSED_WIDTH	5120
#define DP_MIXER_WIDTH			2560

static bool msm_dp_display_dsc_allowed(const struct msm_dp_display_private *dp,
				       const struct drm_display_mode *mode)
{
	const struct msm_dp *msm_dp_display = &dp->msm_dp_display;

	if (msm_dp_display->is_edp || !dp->panel->dsc_capable)
		return false;

	/* Do not advertise DSC on a tunnel without a verified FEC contract. */
	if (msm_dp_aux_usb4_attached(dp->aux) &&
	    !msm_dp_aux_usb4_fec_supported(dp->aux))
		return false;

	/* the data throttle assumes the wide bus, two pixels per clock */
	if (!dp->wide_bus_supported ||
	    drm_mode_is_420_only(&msm_dp_display->connector->display_info, mode))
		return false;

	return true;
}

/*
 * Check whether a mode can be driven, and whether it has to be compressed.
 * With DSC the configuration is returned through @dsc and @params.
 */
static enum drm_mode_status msm_dp_display_check_mode(const struct msm_dp_display_private *dp,
						      const struct drm_display_mode *mode,
						      bool *dsc_en,
						      struct drm_dsc_config *dsc,
						      struct msm_dp_dsc_params *params)
{
	const u32 num_components = 3, default_bpp = 24;
	const struct msm_dp *msm_dp_display = &dp->msm_dp_display;
	const struct msm_dp_link_info *link_info = &dp->panel->link_info;
	u32 mode_bpp, intf_pclk_khz = mode->clock;
	u64 link_rate_khz, mode_rate_khz;
	unsigned int min_slices;
	bool is_yuv_420, fits;

	*dsc_en = false;

	is_yuv_420 = drm_mode_is_420_only(&msm_dp_display->connector->display_info, mode);

	/*
	 * YUV 420 is carried over DP by signalling the colorimetry through a
	 * VSC SDP, so a 420-only mode cannot be driven without VSC SDP support.
	 */
	if (is_yuv_420 && !dp->panel->vsc_sdp_supported)
		return MODE_NO_420;

	if (is_yuv_420 || dp->wide_bus_supported)
		intf_pclk_khz /= 2;

	if (intf_pclk_khz > DP_MAX_PIXEL_CLK_KHZ)
		return MODE_CLOCK_HIGH;

	mode_bpp = msm_dp_display->connector->display_info.bpc * num_components;
	if (!mode_bpp)
		mode_bpp = default_bpp;

	/*
	 * Every pixel still crosses the cable in wide bus mode, so the link
	 * budget is checked against the real pixel clock.
	 */
	mode_bpp = msm_dp_panel_get_mode_bpp(dp->panel, mode_bpp, mode->clock);

	mode_rate_khz = (u64)mode->clock * mode_bpp;
	link_rate_khz = (u64)link_info->num_lanes * link_info->rate * 8;

	fits = mode_rate_khz <= link_rate_khz &&
	       mode->hdisplay <= DP_MAX_UNCOMPRESSED_WIDTH;

	if (fits)
		return MODE_OK;

	if (!msm_dp_display_dsc_allowed(dp, mode))
		return fits ? MODE_OK : MODE_BAD;

	/*
	 * The DPU merges two DSC encoders into the interface, or four when
	 * the mode is wider than two mixers; every encoder needs whole slices.
	 */
	min_slices = mode->hdisplay > 2 * DP_MIXER_WIDTH ? 4 : 2;

	if (msm_dp_panel_dsc_prepare(dp->panel, mode, min_slices, dsc, params))
		return fits ? MODE_OK : MODE_BAD;

	mode_rate_khz = msm_dp_panel_dsc_link_rate_khz(dp->panel, mode, params);
	if (mode_rate_khz > link_rate_khz) {
		drm_dbg_dp(dp->drm_dev,
			   "%dx%d@%d compressed needs %llu kbit/s, link %llu\n",
			   mode->hdisplay, mode->vdisplay, drm_mode_vrefresh(mode),
			   mode_rate_khz, link_rate_khz);
		return fits ? MODE_OK : MODE_BAD;
	}

	*dsc_en = true;
	return MODE_OK;
}

/**
 * msm_dp_display_mode_valid - callback to determine if specified mode is valid
 * @dp: Pointer to dp display structure
 * @info: display info
 * @mode: Pointer to drm mode structure
 * Returns: Validity status for specified mode
 */
enum drm_mode_status msm_dp_display_mode_valid(struct msm_dp *dp,
					       const struct drm_display_info *info,
					       const struct drm_display_mode *mode)
{
	struct msm_dp_display_private *msm_dp_display;
	struct msm_dp_dsc_params params;
	struct drm_dsc_config dsc;
	bool dsc_en;

	if (!dp || !mode->clock || !dp->connector) {
		DRM_ERROR("invalid params\n");
		return -EINVAL;
	}

	msm_dp_display = container_of(dp, struct msm_dp_display_private, msm_dp_display);

	return msm_dp_display_check_mode(msm_dp_display, mode, &dsc_en, &dsc, &params);
}

/**
 * msm_dp_dsc_enabled_for_mode - tell whether a mode will be compressed
 * @dp: Pointer to dp display structure
 * @mode: Pointer to the (adjusted) drm mode
 *
 * The DPU decides its topology in atomic check, before the mode is
 * programmed in the bridge's pre-enable, so the decision is recomputed here.
 */
bool msm_dp_dsc_enabled_for_mode(const struct msm_dp *dp, const struct drm_display_mode *mode)
{
	const struct msm_dp_display_private *msm_dp_display;
	struct msm_dp_dsc_params params;
	struct drm_dsc_config dsc;
	bool dsc_en = false;

	if (!dp || !mode || !mode->clock || !dp->connector)
		return false;

	msm_dp_display = container_of(dp, struct msm_dp_display_private, msm_dp_display);

	if (msm_dp_display_check_mode(msm_dp_display, mode, &dsc_en, &dsc, &params) != MODE_OK)
		return false;

	return dsc_en;
}

/**
 * msm_dp_dsc_update_pps - refresh the PPS packet before a frame flush
 * @dp: Pointer to dp display structure
 */
void msm_dp_dsc_update_pps(struct msm_dp *dp)
{
	struct msm_dp_display_private *msm_dp_display;

	if (!dp || !dp->power_on)
		return;

	msm_dp_display = container_of(dp, struct msm_dp_display_private, msm_dp_display);
	msm_dp_panel_dsc_update_pps(msm_dp_display->panel);
}

/**
 * msm_dp_get_dsc_config - DSC configuration of the mode being programmed
 * @dp: Pointer to dp display structure
 * @timing: extra interface timing for the compressed stream, may be NULL
 *
 * Returns: the DSC configuration, or NULL when the stream is uncompressed
 */
struct drm_dsc_config *msm_dp_get_dsc_config(struct msm_dp *dp,
					    struct msm_dp_dsc_intf_timing *timing)
{
	struct msm_dp_display_private *msm_dp_display;
	struct msm_dp_display_mode *dp_mode;

	if (!dp)
		return NULL;

	msm_dp_display = container_of(dp, struct msm_dp_display_private, msm_dp_display);
	dp_mode = &msm_dp_display->panel->msm_dp_mode;

	if (!dp_mode->dsc_en)
		return NULL;

	if (timing) {
		timing->extra_dto_cycles = dp_mode->dsc_params.pclk_per_line;
		timing->extra_disp_width = dp_mode->dsc_params.extra_width;
		timing->pclk_factor = dp_mode->dsc_params.pclk_factor;
	}

	return &dp_mode->dsc;
}

int msm_dp_display_get_modes(struct msm_dp *dp)
{
	struct msm_dp_display_private *msm_dp_display;

	if (!dp) {
		DRM_ERROR("invalid params\n");
		return 0;
	}

	msm_dp_display = container_of(dp, struct msm_dp_display_private, msm_dp_display);

	return drm_edid_connector_add_modes(msm_dp_display->panel->connector);
}

bool msm_dp_display_check_video_test(struct msm_dp *dp)
{
	struct msm_dp_display_private *msm_dp_display;

	msm_dp_display = container_of(dp, struct msm_dp_display_private, msm_dp_display);

	guard(mutex)(&msm_dp_display->plugged_lock);

	return msm_dp_display->panel->video_test;
}

int msm_dp_display_set_video_test(struct msm_dp *dp, bool enable)
{
	struct msm_dp_display_private *msm_dp_display;

	msm_dp_display = container_of(dp, struct msm_dp_display_private, msm_dp_display);

	guard(mutex)(&msm_dp_display->plugged_lock);

	return msm_dp_display_set_video_test_locked(msm_dp_display, enable);
}

void msm_dp_snapshot(struct msm_disp_state *disp_state, struct msm_dp *dp)
{
	struct msm_dp_display_private *msm_dp_display;

	msm_dp_display = container_of(dp, struct msm_dp_display_private, msm_dp_display);

	/*
	 * if we are reading registers we need the link clocks to be on
	 * however till DP cable is connected this will not happen as we
	 * do not know the resolution to power up with. Hence check the
	 * power_on status before dumping DP registers to avoid crash due
	 * to unclocked access
	 */
	if (!dp->power_on)
		return;

	msm_disp_snapshot_add_block(disp_state, msm_dp_display->ahb_len,
				    msm_dp_display->ahb_base, "dp_ahb");
	msm_disp_snapshot_add_block(disp_state, msm_dp_display->aux_len,
				    msm_dp_display->aux_base, "dp_aux");
	msm_disp_snapshot_add_block(disp_state, msm_dp_display->link_len,
				    msm_dp_display->link_base, "dp_link");
	msm_disp_snapshot_add_block(disp_state, msm_dp_display->p0_len,
				    msm_dp_display->p0_base, "dp_p0");
}

void msm_dp_display_set_psr(struct msm_dp *msm_dp_display, bool enter)
{
	struct msm_dp_display_private *dp;

	if (!msm_dp_display) {
		DRM_ERROR("invalid params\n");
		return;
	}

	dp = container_of(msm_dp_display, struct msm_dp_display_private, msm_dp_display);
	guard(mutex)(&dp->plugged_lock);

	msm_dp_ctrl_set_psr(dp->ctrl, dp->panel, enter);
}

enum drm_connector_status msm_edp_bridge_detect(struct drm_bridge *bridge,
						struct drm_connector *connector)
{
	struct msm_dp *display = to_dp_bridge(bridge)->msm_dp_display;
	struct msm_dp_display_private *dp = container_of(display,
			struct msm_dp_display_private, msm_dp_display);
	struct drm_panel *panel;
	u8 dpcd[DP_RECEIVER_CAP_SIZE];
	bool prepared;
	int ret;

	/* The fixed panel's bandwidth capabilities survive power cycles. */
	scoped_guard(mutex, &dp->plugged_lock) {
		if (dp->panel->link_caps_valid)
			return connector_status_connected;
	}

	/* Discovery precedes the first modeset; do not power up in atomic check. */
	panel = of_drm_find_panel(display->next_bridge->of_node);
	if (IS_ERR(panel))
		return connector_status_unknown;

	ret = pm_runtime_resume_and_get(&display->pdev->dev);
	if (ret < 0)
		goto put_panel;

	prepared = panel->prepared;
	if (!prepared)
		drm_panel_prepare(panel);
	if (!panel->prepared) {
		ret = -EIO;
		goto put_pm;
	}

	scoped_guard(mutex, &dp->plugged_lock) {
		ret = drm_dp_read_dpcd_caps(dp->aux, dpcd);
		if (!ret) {
			dp->link->lttpr_count = msm_dp_display_lttpr_init(dp, dpcd);
			ret = msm_dp_panel_read_link_caps(dp->panel, connector);
		}
	}

	if (!prepared)
		drm_panel_unprepare(panel);
put_pm:
	pm_runtime_put_sync(&display->pdev->dev);
put_panel:
	drm_panel_put(panel);
	if (ret < 0)
		drm_dbg_dp(dp->drm_dev, "eDP capability discovery failed: %d\n", ret);

	/* A failed AUX access does not mean the fixed panel was disconnected. */
	return connector_status_connected;
}

/**
 * msm_dp_bridge_detect - callback to determine if connector is connected
 *
 * @bridge: Pointer to drm bridge structure
 * @connector: Pointer to drm connector structure
 *
 * Returns: where there is a display connected to the DPTX (returning
 * disconnected for branch devices without DP Sinks being connected).
 */
enum drm_connector_status msm_dp_bridge_detect(struct drm_bridge *bridge,
					       struct drm_connector *connector)
{
	struct msm_dp_bridge *msm_dp_bridge = to_dp_bridge(bridge);
	struct msm_dp *dp = msm_dp_bridge->msm_dp_display;
	int status = connector_status_disconnected;
	struct msm_dp_display_private *priv;
	u8 dpcd[DP_RECEIVER_CAP_SIZE];
	struct drm_dp_desc desc;
	bool phy_deinit;
	bool put;
	int ret;

	dp = to_dp_bridge(bridge)->msm_dp_display;

	priv = container_of(dp, struct msm_dp_display_private, msm_dp_display);

	/* The router owns detection; the HPD worker already acquired sink caps. */
	if (msm_dp_aux_usb4_attached(priv->aux))
		return msm_dp_aux_link_plugged(priv->aux) && READ_ONCE(priv->plugged) &&
			priv->link->sink_count ? connector_status_connected :
			connector_status_disconnected;

	/*
	 * The bridge connector passes this result to hpd_notify() right after
	 * detect() returns; mark that call so it is not taken for the HPD
	 * source reporting the sink gone.
	 */
	WRITE_ONCE(priv->detect_task, current);

	/* No AUX transfer can reach a sink whose HPD was withdrawn. */
	if (msm_dp_display_hpd_gone(priv))
		return status;

	ret = pm_runtime_resume_and_get(&dp->pdev->dev);
	if (ret) {
		DRM_ERROR("failed to pm_runtime_resume\n");
		return status;
	}

	mutex_lock(&priv->plugged_lock);
	put = false;

	ret = msm_dp_display_host_phy_init(priv);
	if (ret < 0) {
		put = true;
		goto unlock;
	}
	phy_deinit = ret;

	msm_dp_aux_enable_xfers(priv->aux, true);

	smp_mb();
	if (msm_dp_display_hpd_gone(priv)) {
		msm_dp_aux_enable_xfers(priv->aux, false);
		goto end;
	}

	ret = msm_dp_aux_is_link_connected(priv->aux);
	DRM_DEBUG_DP("aux link status: %x\n", ret);
	if (!priv->plugged && !ret) {
		DRM_DEBUG_DP("aux not connected\n");
		priv->plugged = false;
		goto end;
	}

	ret = drm_dp_read_dpcd_caps(priv->aux, dpcd);
	if (ret) {
		DRM_DEBUG_DP("failed to read caps\n");
		priv->plugged = false;
		goto end;
	}

	ret = drm_dp_read_desc(priv->aux, &desc, drm_dp_is_branch(dpcd));
	if (ret) {
		DRM_DEBUG_DP("failed to read desc\n");
		priv->plugged = false;
		goto end;
	}

	status = connector_status_connected;
	priv->plugged = true;

	if (drm_dp_read_sink_count_cap(connector, dpcd, &desc)) {
		int sink_count = drm_dp_read_sink_count(priv->aux);

		drm_dbg_dp(dp->drm_dev, "sink_count = %d\n", sink_count);

		if (sink_count <= 0)
			status = connector_status_disconnected;
	}

end:
	/*
	 * If we detected the DPRX, leave the controller on so that it doesn't
	 * lose the state.
	 */
	if (!priv->plugged) {
		if (phy_deinit) {
			msm_dp_aux_enable_xfers(priv->aux, false);
			msm_dp_display_host_phy_exit(priv);
		}

		put = true;
	}
unlock:
	mutex_unlock(&priv->plugged_lock);

	if (put)
		pm_runtime_put_sync(&dp->pdev->dev);

	return status;
}

static irqreturn_t msm_dp_display_irq_handler(int irq, void *dev_id)
{
	struct msm_dp_display_private *dp = dev_id;
	u32 hpd_isr_status;
	unsigned long flags;
	irqreturn_t ret = IRQ_HANDLED;

	hpd_isr_status = msm_dp_aux_get_hpd_intr_status(dp->aux);

	if (hpd_isr_status & 0x0F) {
		drm_dbg_dp(dp->drm_dev, "type=%d isr=0x%x\n",
			dp->msm_dp_display.connector_type, hpd_isr_status);

		spin_lock_irqsave(&dp->irq_thread_lock, flags);
		dp->hpd_isr_status |= hpd_isr_status;
		ret = IRQ_WAKE_THREAD;
		spin_unlock_irqrestore(&dp->irq_thread_lock, flags);
	}

	/* DP controller isr */
	ret |= msm_dp_ctrl_isr(dp->ctrl, dp->panel);

	return ret;
}

static irqreturn_t msm_dp_display_irq_thread(int irq, void *dev_id)
{
	struct msm_dp_display_private *dp = dev_id;
	irqreturn_t ret = IRQ_NONE;
	unsigned long flags;
	u32 hpd_isr_status;

	spin_lock_irqsave(&dp->irq_thread_lock, flags);
	hpd_isr_status = dp->hpd_isr_status;
	dp->hpd_isr_status = 0;
	spin_unlock_irqrestore(&dp->irq_thread_lock, flags);

	if (hpd_isr_status & DP_DP_HPD_UNPLUG_INT_MASK)
		drm_bridge_hpd_notify(dp->msm_dp_display.bridge,
				      connector_status_disconnected);

	if (hpd_isr_status & DP_DP_HPD_PLUG_INT_MASK)
		drm_bridge_hpd_notify(dp->msm_dp_display.bridge,
				      connector_status_connected);

	/* Send HPD as connected and distinguish it in the notifier */
	if (hpd_isr_status & DP_DP_IRQ_HPD_INT_MASK)
		drm_bridge_hpd_notify(dp->msm_dp_display.bridge,
				      connector_status_connected);

	ret = IRQ_HANDLED;

	return ret;
}

static int msm_dp_display_request_irq(struct msm_dp_display_private *dp)
{
	int rc = 0;
	struct platform_device *pdev = dp->msm_dp_display.pdev;

	dp->irq = platform_get_irq(pdev, 0);
	if (dp->irq < 0) {
		DRM_ERROR("failed to get irq\n");
		return dp->irq;
	}

	spin_lock_init(&dp->irq_thread_lock);
	irq_set_status_flags(dp->irq, IRQ_NOAUTOEN);
	rc = devm_request_threaded_irq(&pdev->dev, dp->irq,
				       msm_dp_display_irq_handler,
				       msm_dp_display_irq_thread,
				       IRQ_TYPE_LEVEL_HIGH,
				       "dp_display_isr", dp);

	if (rc < 0) {
		DRM_ERROR("failed to request IRQ%u: %d\n",
				dp->irq, rc);
		return rc;
	}

	return 0;
}

static const struct msm_dp_desc *msm_dp_display_get_desc(struct platform_device *pdev)
{
	const struct msm_dp_desc *descs = of_device_get_match_data(&pdev->dev);
	struct resource *res;
	int i;

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return NULL;

	for (i = 0; i < descs[i].io_start; i++) {
		if (descs[i].io_start == res->start)
			return &descs[i];
	}

	dev_err(&pdev->dev, "unknown displayport instance\n");
	return NULL;
}

static int msm_dp_display_probe_tail(struct device *dev)
{
	struct msm_dp *dp = dev_get_drvdata(dev);
	int ret;

	/*
	 * External bridges are mandatory for eDP interfaces: one has to
	 * provide at least an eDP panel (which gets wrapped into panel-bridge).
	 *
	 * For DisplayPort interfaces external bridges are optional, so
	 * silently ignore an error if one is not present (-ENODEV).
	 */
	dp->next_bridge = devm_drm_of_get_bridge(&dp->pdev->dev, dp->pdev->dev.of_node, 1, 0);
	if (IS_ERR(dp->next_bridge)) {
		ret = PTR_ERR(dp->next_bridge);
		dp->next_bridge = NULL;
		if (dp->is_edp || ret != -ENODEV)
			return ret;
	}

	ret = component_add(dev, &msm_dp_display_comp_ops);
	if (ret)
		DRM_ERROR("component add failed, rc=%d\n", ret);

	return ret;
}

static int msm_dp_auxbus_done_probe(struct drm_dp_aux *aux)
{
	return msm_dp_display_probe_tail(aux->dev);
}

static int msm_dp_display_get_connector_type(struct platform_device *pdev,
					 const struct msm_dp_desc *desc)
{
	struct device_node *node = pdev->dev.of_node;
	struct device_node *aux_bus = of_get_child_by_name(node, "aux-bus");
	struct device_node *panel = of_get_child_by_name(aux_bus, "panel");
	int connector_type;

	if (panel)
		connector_type = DRM_MODE_CONNECTOR_eDP;
	else
		connector_type = DRM_MODE_SUBCONNECTOR_DisplayPort;

	of_node_put(panel);
	of_node_put(aux_bus);

	return connector_type;
}

static void __iomem *msm_dp_ioremap(struct platform_device *pdev, int idx, size_t *len)
{
	struct resource *res;
	void __iomem *base;

	base = devm_platform_get_and_ioremap_resource(pdev, idx, &res);
	if (!IS_ERR(base))
		*len = resource_size(res);

	return base;
}

#define DP_DEFAULT_AHB_OFFSET	0x0000
#define DP_DEFAULT_AHB_SIZE	0x0200
#define DP_DEFAULT_AUX_OFFSET	0x0200
#define DP_DEFAULT_AUX_SIZE	0x0200
#define DP_DEFAULT_LINK_OFFSET	0x0400
#define DP_DEFAULT_LINK_SIZE	0x0C00
#define DP_DEFAULT_P0_OFFSET	0x1000
#define DP_DEFAULT_P0_SIZE	0x0400

static int msm_dp_display_get_io(struct msm_dp_display_private *display)
{
	struct platform_device *pdev = display->msm_dp_display.pdev;

	display->ahb_base = msm_dp_ioremap(pdev, 0, &display->ahb_len);
	if (IS_ERR(display->ahb_base))
		return PTR_ERR(display->ahb_base);

	display->aux_base = msm_dp_ioremap(pdev, 1, &display->aux_len);
	if (IS_ERR(display->aux_base)) {
		if (display->aux_base != ERR_PTR(-EINVAL)) {
			DRM_ERROR("unable to remap aux region: %pe\n", display->aux_base);
			return PTR_ERR(display->aux_base);
		}

		/*
		 * The initial binding had a single reg, but in order to
		 * support variation in the sub-region sizes this was split.
		 * msm_dp_ioremap() will fail with -EINVAL here if only a single
		 * reg is specified, so fill in the sub-region offsets and
		 * lengths based on this single region.
		 */
		if (display->ahb_len < DP_DEFAULT_P0_OFFSET + DP_DEFAULT_P0_SIZE) {
			DRM_ERROR("legacy memory region not large enough\n");
			return -EINVAL;
		}

		display->ahb_len = DP_DEFAULT_AHB_SIZE;
		display->aux_base = display->ahb_base + DP_DEFAULT_AUX_OFFSET;
		display->aux_len = DP_DEFAULT_AUX_SIZE;
		display->link_base = display->ahb_base + DP_DEFAULT_LINK_OFFSET;
		display->link_len = DP_DEFAULT_LINK_SIZE;
		display->p0_base = display->ahb_base + DP_DEFAULT_P0_OFFSET;
		display->p0_len = DP_DEFAULT_P0_SIZE;

		return 0;
	}

	display->link_base = msm_dp_ioremap(pdev, 2, &display->link_len);
	if (IS_ERR(display->link_base)) {
		DRM_ERROR("unable to remap link region: %pe\n", display->link_base);
		return PTR_ERR(display->link_base);
	}

	display->p0_base = msm_dp_ioremap(pdev, 3, &display->p0_len);
	if (IS_ERR(display->p0_base)) {
		DRM_ERROR("unable to remap p0 region: %pe\n", display->p0_base);
		return PTR_ERR(display->p0_base);
	}

	return 0;
}

static int msm_dp_display_probe(struct platform_device *pdev)
{
	int rc = 0;
	struct msm_dp_display_private *dp;
	const struct msm_dp_desc *desc;

	if (!pdev || !pdev->dev.of_node) {
		DRM_ERROR("pdev not found\n");
		return -ENODEV;
	}

	dp = devm_kzalloc(&pdev->dev, sizeof(*dp), GFP_KERNEL);
	if (!dp)
		return -ENOMEM;

	desc = msm_dp_display_get_desc(pdev);
	if (!desc)
		return -EINVAL;

	dp->msm_dp_display.pdev = pdev;
	dp->id = desc->id;
	dp->msm_dp_display.connector_type = msm_dp_display_get_connector_type(pdev, desc);
	dp->wide_bus_supported = desc->wide_bus_supported;
	dp->msm_dp_display.is_edp =
		(dp->msm_dp_display.connector_type == DRM_MODE_CONNECTOR_eDP);
	dp->hpd_isr_status = 0;

	mutex_init(&dp->plugged_lock);
	mutex_init(&dp->usb4_lock);
	mutex_init(&dp->usb4_link_lock);
	INIT_WORK(&dp->usb4_hpd_work, msm_dp_usb4_hpd_work);
	INIT_WORK(&dp->hpd_work, msm_dp_hpd_work);
	dp->hpd_status = connector_status_unknown;
	dp->work_status = connector_status_unknown;
	init_waitqueue_head(&dp->usb4_stop_wait);
	INIT_WORK(&dp->link_status_work, msm_dp_display_link_status_work);

	rc = msm_dp_display_get_io(dp);
	if (rc)
		return rc;

	rc = msm_dp_init_sub_modules(dp);
	if (rc) {
		DRM_ERROR("init sub module failed\n");
		return -EPROBE_DEFER;
	}

	/* Store DP audio handle inside DP display */
	dp->msm_dp_display.msm_dp_audio = dp->audio;

	init_completion(&dp->audio_comp);

	platform_set_drvdata(pdev, &dp->msm_dp_display);

	rc = devm_pm_runtime_enable(&pdev->dev);
	if (rc)
		goto err;

	rc = msm_dp_display_request_irq(dp);
	if (rc)
		goto err;

	if (dp->msm_dp_display.is_edp) {
		rc = devm_of_dp_aux_populate_bus(dp->aux, msm_dp_auxbus_done_probe);
		if (rc) {
			DRM_ERROR("eDP auxbus population failed, rc=%d\n", rc);
			goto err;
		}
	} else {
		rc = msm_dp_display_probe_tail(&pdev->dev);
		if (rc)
			goto err;
	}

	return rc;

err:
	msm_dp_display_deinit_sub_modules(dp);
	return rc;
}

static void msm_dp_display_remove(struct platform_device *pdev)
{
	struct msm_dp_display_private *dp = dev_get_dp_display_private(&pdev->dev);

	msm_dp_usb4_detach_locked(&pdev->dev);
	cancel_work_sync(&dp->hpd_work);
	component_del(&pdev->dev, &msm_dp_display_comp_ops);
	msm_dp_display_deinit_sub_modules(dp);
	platform_set_drvdata(pdev, NULL);
}

static int msm_dp_pm_runtime_suspend(struct device *dev)
{
	struct msm_dp_display_private *dp = dev_get_dp_display_private(dev);

	msm_dp_usb4_release_trace(dp, "runtime suspend IRQ disable enter");
	disable_irq(dp->irq);
	msm_dp_usb4_release_trace(dp, "runtime suspend IRQ disabled");

	if (dp->msm_dp_display.is_edp) {
		msm_dp_display_host_phy_exit(dp);
		msm_dp_aux_hpd_disable(dp->aux);
	}
	msm_dp_usb4_release_trace(dp, "runtime suspend host deinit enter");
	msm_dp_display_host_deinit(dp);
	msm_dp_usb4_release_trace(dp, "runtime suspend host deinit returned");

	return 0;
}

static int msm_dp_pm_runtime_resume(struct device *dev)
{
	struct msm_dp_display_private *dp = dev_get_dp_display_private(dev);
	int ret;

	/*
	 * for eDP, host cotroller, HPD block and PHY are enabled here
	 * but with HPD irq disabled
	 *
	 * for DP, only host controller is enabled here.
	 * HPD block is enabled at msm_dp_bridge_hpd_enable()
	 * PHY will be enabled at plugin handler later
	 */
	msm_dp_usb4_release_trace(dp, "runtime resume host init enter");
	msm_dp_display_host_init(dp);
	msm_dp_usb4_release_trace(dp, "runtime resume host init returned");
	if (dp->msm_dp_display.is_edp) {
		msm_dp_aux_hpd_enable(dp->aux);
		ret = msm_dp_display_host_phy_init(dp);
		if (ret < 0) {
			msm_dp_aux_hpd_disable(dp->aux);
			msm_dp_display_host_deinit(dp);
			return ret;
		}
	}

	enable_irq(dp->irq);
	return 0;
}

static const struct dev_pm_ops msm_dp_pm_ops = {
	SET_RUNTIME_PM_OPS(msm_dp_pm_runtime_suspend, msm_dp_pm_runtime_resume, NULL)
	SET_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend,
				pm_runtime_force_resume)
};

static int msm_dp_usb4_route_locked(struct device *dev, unsigned int resource)
{
	struct msm_dp_display_private *dp;
	struct msm_drm_private *priv;

	if (!dev || !dev_get_drvdata(dev) || resource > 3)
		return -EINVAL;
	dp = dev_get_dp_display_private(dev);
	if (dp->id != MSM_DP_CONTROLLER_0 || dp->msm_dp_display.is_edp ||
	    !READ_ONCE(dp->usb4_bound) || !dp->drm_dev || !dev->parent ||
	    !of_device_is_compatible(dev->parent->of_node, "qcom,glymur-mdss"))
		return -ENODEV;

	priv = dp->drm_dev->dev_private;
	if (!priv || !priv->kms || !priv->kms->funcs->set_usb4_dp_route)
		return -EOPNOTSUPP;

	/* MDP_TOP routing belongs to DPU and must survive its power collapse. */
	return priv->kms->funcs->set_usb4_dp_route(priv->kms, resource);
}

int msm_dp_usb4_route(struct device *dev, unsigned int resource)
{
	int ret;

	if (!dev)
		return -EINVAL;
	dev_dbg(dev, "USB4 route: device lock enter\n");
	device_lock(dev);
	dev_dbg(dev, "USB4 route: device lock acquired\n");
	ret = msm_dp_usb4_route_locked(dev, resource);
	device_unlock(dev);
	return ret;
}
EXPORT_SYMBOL_GPL(msm_dp_usb4_route);

static struct platform_driver msm_dp_display_driver = {
	.probe  = msm_dp_display_probe,
	.remove = msm_dp_display_remove,
	.driver = {
		.name = "msm-dp-display",
		.of_match_table = msm_dp_dt_match,
		.suppress_bind_attrs = true,
		.pm = &msm_dp_pm_ops,
	},
	/* Apply clock parents after PHY is fully initialized */
	.driver_managed_clk_defaults = true,
};

int __init msm_dp_register(void)
{
	int ret;

	ret = platform_driver_register(&msm_dp_display_driver);
	if (ret)
		DRM_ERROR("Dp display driver register failed");

	return ret;
}

void __exit msm_dp_unregister(void)
{
	platform_driver_unregister(&msm_dp_display_driver);
}

bool msm_dp_needs_periph_flush(const struct msm_dp *msm_dp_display,
			       const struct drm_display_mode *mode)
{
	struct msm_dp_display_private *dp = container_of(msm_dp_display,
						struct msm_dp_display_private, msm_dp_display);

	/* VSC and PPS secondary data packets are sent with the peripheral flush */
	return dp->sdp_needs_flush ||
	       msm_dp_dsc_enabled_for_mode(msm_dp_display, mode);
}

bool msm_dp_wide_bus_available(const struct msm_dp *msm_dp_display)
{
	struct msm_dp_display_private *dp;

	dp = container_of(msm_dp_display, struct msm_dp_display_private, msm_dp_display);

	if (dp->panel->msm_dp_mode.out_fmt_is_yuv_420)
		return false;

	return dp->wide_bus_supported;
}

void msm_dp_display_debugfs_init(struct msm_dp *msm_dp_display, struct dentry *root, bool is_edp)
{
	struct msm_dp_display_private *dp;
	struct device *dev;
	int rc;

	dp = container_of(msm_dp_display, struct msm_dp_display_private, msm_dp_display);
	dev = &dp->msm_dp_display.pdev->dev;

	rc = msm_dp_debug_init(dev, dp->panel, dp->link, msm_dp_display, root, is_edp);
	if (rc)
		DRM_ERROR("failed to initialize debug, rc = %d\n", rc);
}

int msm_dp_modeset_init(struct msm_dp *msm_dp_display, struct drm_device *dev,
			struct drm_encoder *encoder, bool yuv_supported)
{
	struct msm_dp_display_private *msm_dp_priv;
	int ret;

	msm_dp_display->drm_dev = dev;

	msm_dp_priv = container_of(msm_dp_display, struct msm_dp_display_private, msm_dp_display);

	ret = msm_dp_bridge_init(msm_dp_display, dev, encoder, yuv_supported);
	if (ret) {
		DRM_DEV_ERROR(dev->dev,
			"failed to create dp bridge: %d\n", ret);
		return ret;
	}

	msm_dp_display->connector = msm_dp_drm_connector_init(msm_dp_display, encoder);
	if (IS_ERR(msm_dp_display->connector)) {
		ret = PTR_ERR(msm_dp_display->connector);
		DRM_DEV_ERROR(dev->dev,
			"failed to create dp connector: %d\n", ret);
		msm_dp_display->connector = NULL;
		return ret;
	}

	msm_dp_priv->panel->connector = msm_dp_display->connector;

	return 0;
}

void msm_dp_display_atomic_pre_enable(struct msm_dp *msm_dp_display,
				      struct drm_atomic_commit *state)
{
	struct msm_dp_display_private *dp;
	struct drm_crtc *crtc;
	struct drm_crtc_state *crtc_state;
	struct drm_bridge_state *bridge_state, *old_bridge_state;

	dp = container_of(msm_dp_display, struct msm_dp_display_private, msm_dp_display);

	crtc = drm_atomic_get_new_crtc_for_encoder(state, msm_dp_display->bridge->encoder);
	if (!crtc)
		return;
	crtc_state = drm_atomic_get_new_crtc_state(state, crtc);
	bridge_state = drm_atomic_get_new_bridge_state(state, msm_dp_display->bridge);
	old_bridge_state = drm_atomic_get_old_bridge_state(state, msm_dp_display->bridge);

	/*
	 * The DPU encoder's .atomic_enable() reads the mode's YUV420 / wide bus
	 * state and runs before the bridge's .atomic_enable(), so the mode must
	 * be programmed here, in .atomic_pre_enable().
	 */
	msm_dp_display_set_mode(msm_dp_display, &crtc_state->adjusted_mode, dp->panel,
				to_dp_bridge_state(bridge_state),
				to_dp_bridge_state(old_bridge_state));
}

static void msm_dp_display_abort_enable_locked(struct msm_dp_display_private *dp)
{
	bool keep_aux;
	int ret;

	lockdep_assert_held(&dp->plugged_lock);

	keep_aux = !dp->msm_dp_display.is_edp && dp->plugged &&
		msm_dp_aux_is_link_connected(dp->aux);

	if (dp->stream_link_attempted) {
		/* The AUX peer is the remaining dongle, not its absent sink. */
		if (keep_aux && !dp->link->sink_count && dp->phy_initialized)
			msm_dp_link_psm_config(dp->link, &dp->panel->link_info, true);

		msm_dp_ctrl_off_pixel_clk(dp->ctrl);
		msm_dp_ctrl_off_link(dp->ctrl, dp->panel);
		dp->stream_link_attempted = false;

		/* Mainlink power-off can also power down the AUX circuitry. */
		msm_dp_display_host_phy_exit(dp);
		if (keep_aux) {
			ret = msm_dp_display_host_phy_init(dp);
			if (ret < 0) {
				DRM_ERROR("Failed to restore AUX PHY: %d\n", ret);
				msm_dp_aux_enable_xfers(dp->aux, false);
			}
		}
	} else if (!keep_aux) {
		msm_dp_display_host_phy_exit(dp);
	}
	dp->msm_dp_display.power_on = false;
}

static void msm_dp_display_unprepare(struct msm_dp_display_private *dp)
{
	struct msm_dp *msm_dp_display = &dp->msm_dp_display;

	if (dp->stream_pm_active) {
		pm_runtime_put_sync(&msm_dp_display->pdev->dev);
		dp->stream_pm_active = false;
		dp->link_pm_ref = false;
	}

	drm_dbg_dp(dp->drm_dev, "type=%d Done\n", msm_dp_display->connector_type);
}

void msm_dp_display_atomic_enable(struct msm_dp *msm_dp_display,
				  struct drm_atomic_commit *state)
{
	struct drm_bridge_state *bridge_state;
	const struct msm_dp_bridge_state *dp_state;
	int rc = 0;
	struct msm_dp_display_private *dp;

	dp = container_of(msm_dp_display, struct msm_dp_display_private, msm_dp_display);

	guard(mutex)(&dp->usb4_link_lock);
	if (msm_dp_aux_usb4_attached(dp->aux) && !READ_ONCE(dp->usb4_connected))
		return;

	bridge_state = drm_atomic_get_new_bridge_state(state, msm_dp_display->bridge);
	dp_state = to_dp_bridge_state(bridge_state);

	rc = msm_dp_display_prepare(dp);
	if (rc)
		goto err_prepare;

	mutex_lock(&dp->plugged_lock);

	rc = msm_dp_display_prepare_link_locked(dp, dp_state);
	if (rc) {
		DRM_ERROR("DP display prepare failed, rc=%d\n", rc);
		goto err;
	}

	rc = msm_dp_display_enable(dp, dp->panel, dp_state);
	if (rc) {
		DRM_ERROR("DP display enable failed, rc=%d\n", rc);
		goto err;
	}

	rc = msm_dp_display_post_enable(msm_dp_display, dp_state);
	if (rc) {
		DRM_ERROR("DP display post enable failed, rc=%d\n", rc);
		goto err;
	}

	msm_dp_display_reset_link_status(dp);
	mutex_unlock(&dp->plugged_lock);

	drm_dbg_dp(msm_dp_display->drm_dev, "type=%d Done\n", msm_dp_display->connector_type);
	return;

err:
	msm_dp_display_abort_enable_locked(dp);
	mutex_unlock(&dp->plugged_lock);
err_prepare:
	if (msm_dp_display->is_edp)
		msm_dp_hpd_unplug_handle(dp);
	msm_dp_display_unprepare(dp);
	scoped_guard(mutex, &dp->plugged_lock) {
		dp->video_test_blocked = false;
		dp->link_failed = true;
		/* Keep reporting BAD, but notify only once until recovery. */
		schedule_work(&dp->link_status_work);
	}
}

void msm_dp_display_atomic_disable(struct msm_dp *dp)
{
	struct msm_dp_display_private *msm_dp_display;

	msm_dp_display = container_of(dp, struct msm_dp_display_private, msm_dp_display);

	guard(mutex)(&msm_dp_display->plugged_lock);

	/*
	 * If .atomic_enable() bailed out - link training failure is the common
	 * case - the mainlink was never brought up and ->power_on stayed false.
	 * Driving the PUSH_IDLE pattern into a controller that was never
	 * enabled times out, and .atomic_post_disable() then drops the
	 * controller's runtime-PM reference without tearing the PHY back down,
	 * because msm_dp_display_disable() returns early on !power_on.  On
	 * glymur (Snapdragon X2 Elite) that combination is answered by a
	 * TrustZone-level SOCCP/ADSP force-stop and a silent SoC reset.
	 * There is nothing to push idle, so leave it alone.
	 */
	if (!dp->power_on)
		return;

	msm_dp_ctrl_push_idle(msm_dp_display->ctrl);
}

void msm_dp_display_atomic_post_disable(struct msm_dp *dp)
{
	struct msm_dp_display_private *msm_dp_display;

	msm_dp_display = container_of(dp, struct msm_dp_display_private, msm_dp_display);

	if (dp->is_edp)
		msm_dp_hpd_unplug_handle(msm_dp_display);

	msm_dp_display_audio_notify_disable(msm_dp_display);

	scoped_guard(mutex, &msm_dp_display->plugged_lock)
		msm_dp_display_disable(msm_dp_display, msm_dp_display->panel);

	msm_dp_display_unprepare(msm_dp_display);
	wake_up_all(&msm_dp_display->usb4_stop_wait);
}

void msm_dp_bridge_hpd_enable(struct drm_bridge *bridge)
{
	struct msm_dp_bridge *msm_dp_bridge = to_dp_bridge(bridge);
	struct msm_dp *msm_dp_display = msm_dp_bridge->msm_dp_display;
	struct msm_dp_display_private *dp = container_of(msm_dp_display, struct msm_dp_display_private, msm_dp_display);

	/*
	 * this is for external DP with hpd irq enabled case,
	 * step-1: msm_dp_pm_runtime_resume() enable dp host only
	 * step-2: enable hdp block and have hpd irq enabled here
	 * step-3: waiting for plugin irq while phy is not initialized
	 * step-4: DP PHY is initialized at plugin handler before link training
	 *
	 */
	if (pm_runtime_resume_and_get(&msm_dp_display->pdev->dev)) {
		DRM_ERROR("failed to resume power\n");
		return;
	}

	msm_dp_aux_hpd_enable(dp->aux);
	msm_dp_aux_hpd_intr_enable(dp->aux);
}

void msm_dp_bridge_hpd_disable(struct drm_bridge *bridge)
{
	struct msm_dp_bridge *msm_dp_bridge = to_dp_bridge(bridge);
	struct msm_dp *msm_dp_display = msm_dp_bridge->msm_dp_display;
	struct msm_dp_display_private *dp = container_of(msm_dp_display, struct msm_dp_display_private, msm_dp_display);

	msm_dp_aux_hpd_intr_disable(dp->aux);
	msm_dp_aux_hpd_disable(dp->aux);

	pm_runtime_put_sync(&msm_dp_display->pdev->dev);
}

static void msm_dp_hpd_work(struct work_struct *work)
{
	struct msm_dp_display_private *dp =
		container_of(work, struct msm_dp_display_private, hpd_work);
	struct msm_dp *msm_dp_display = &dp->msm_dp_display;
	enum drm_connector_status status = READ_ONCE(dp->work_status);
	u32 hpd_link_status = 0;
	bool was_plugged;
	int sink_count;

	/* The allocated router is the sole HPD owner while AUX is routed. */
	if (msm_dp_aux_usb4_attached(dp->aux))
		return;

	if (pm_runtime_resume_and_get(&msm_dp_display->pdev->dev)) {
		DRM_ERROR("failed to pm_runtime_resume\n");
		return;
	}

	hpd_link_status = msm_dp_aux_is_link_connected(dp->aux);
	was_plugged = READ_ONCE(dp->plugged);
	sink_count = dp->link->sink_count;

	drm_dbg_dp(dp->drm_dev, "type=%d link hpd_link_status=0x%x, status=%d\n",
		   msm_dp_display->connector_type, hpd_link_status, status);

	if (status == connector_status_connected) {
		if (hpd_link_status == ISR_HPD_REPLUG_COUNT) {
			msm_dp_hpd_unplug_handle(dp);
			msm_dp_hpd_plug_handle(dp);
		} else if (hpd_link_status == ISR_IRQ_HPD_PULSE_COUNT) {
			msm_dp_irq_hpd_handle(dp);
		} else {
			msm_dp_hpd_plug_handle(dp);
		}
	} else {
		msm_dp_hpd_unplug_handle(dp);
	}

	pm_runtime_put_sync(&msm_dp_display->pdev->dev);

	/*
	 * The notifier's hotplug event may have been probed before this ran;
	 * report the change again. Unchanged results stay quiet, as detect()
	 * notifies too.
	 */
	if (READ_ONCE(dp->plugged) != was_plugged || dp->link->sink_count != sink_count)
		drm_kms_helper_hotplug_event(dp->drm_dev);
}

void msm_dp_bridge_hpd_notify(struct drm_bridge *bridge,
			      struct drm_connector *connector,
			      enum drm_connector_status status)
{
	struct msm_dp_bridge *msm_dp_bridge = to_dp_bridge(bridge);
	struct msm_dp *msm_dp_display = msm_dp_bridge->msm_dp_display;
	struct msm_dp_display_private *dp = container_of(msm_dp_display, struct msm_dp_display_private, msm_dp_display);

	/* The allocated router is the sole HPD owner while AUX is routed. */
	if (msm_dp_aux_usb4_attached(dp->aux))
		return;

	/*
	 * Record the status first, then stop transfers to a sink that went
	 * away: an HPD handler already waiting on AUX fails fast instead of
	 * timing out, and the notifier (e.g. the Type-C altmode worker) never
	 * waits for AUX itself.
	 */
	if (READ_ONCE(dp->detect_task) == current) {
		WRITE_ONCE(dp->detect_task, NULL);
	} else {
		WRITE_ONCE(dp->hpd_status, status);
		if (status != connector_status_connected) {
			/* Pairs with the barrier in msm_dp_hpd_plug_handle(). */
			smp_mb();
			msm_dp_aux_enable_xfers(dp->aux, false);
		}
	}
	WRITE_ONCE(dp->work_status, status);
	queue_work(system_long_wq, &dp->hpd_work);
}
