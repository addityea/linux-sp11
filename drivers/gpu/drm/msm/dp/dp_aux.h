/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2012-2020, The Linux Foundation. All rights reserved.
 */

#ifndef _DP_AUX_H_
#define _DP_AUX_H_

#include <drm/display/drm_dp_helper.h>

int msm_dp_aux_register(struct drm_dp_aux *msm_dp_aux);
void msm_dp_aux_unregister(struct drm_dp_aux *msm_dp_aux);
irqreturn_t msm_dp_aux_isr(struct drm_dp_aux *msm_dp_aux, u32 isr);
void msm_dp_aux_enable_xfers(struct drm_dp_aux *msm_dp_aux, bool enabled);
void msm_dp_aux_init(struct drm_dp_aux *msm_dp_aux);
void msm_dp_aux_deinit(struct drm_dp_aux *msm_dp_aux);
void msm_dp_aux_reconfig(struct drm_dp_aux *msm_dp_aux);

void msm_dp_aux_hpd_enable(struct drm_dp_aux *msm_dp_aux);
void msm_dp_aux_hpd_disable(struct drm_dp_aux *msm_dp_aux);
void msm_dp_aux_hpd_intr_enable(struct drm_dp_aux *msm_dp_aux);
void msm_dp_aux_hpd_intr_disable(struct drm_dp_aux *msm_dp_aux);
u32 msm_dp_aux_get_hpd_intr_status(struct drm_dp_aux *msm_dp_aux);
u32 msm_dp_aux_is_link_connected(struct drm_dp_aux *msm_dp_aux);
bool msm_dp_aux_link_plugged(struct drm_dp_aux *msm_dp_aux);

struct msm_dp_usb4_ops;
int msm_dp_aux_usb4_set(struct drm_dp_aux *aux, struct drm_dp_aux *external,
		      const struct msm_dp_usb4_ops *ops, void *data);
bool msm_dp_aux_usb4_attached(struct drm_dp_aux *aux);
void msm_dp_aux_usb4_set_hpd(struct drm_dp_aux *aux, bool connected);
int msm_dp_aux_usb4_configure_link(struct drm_dp_aux *aux, u32 rate, u32 lanes);
int msm_dp_aux_usb4_train_link(struct drm_dp_aux *aux, u32 rate, u32 lanes);
bool msm_dp_aux_usb4_fec_supported(struct drm_dp_aux *aux);
int msm_dp_aux_usb4_set_fec_ready(struct drm_dp_aux *aux, bool ready);
void msm_dp_aux_usb4_unconfigure_link(struct drm_dp_aux *aux);

struct phy;
struct drm_dp_aux *msm_dp_aux_get(struct device *dev,
			      struct phy *phy,
			      bool is_edp,
			      void __iomem *aux_base);
void msm_dp_aux_put(struct drm_dp_aux *aux);

#endif /*__DP_AUX_H_*/
