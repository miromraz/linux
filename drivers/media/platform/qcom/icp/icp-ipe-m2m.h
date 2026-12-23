/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_ICP_IPE_M2M_H
#define QCOM_ICP_IPE_M2M_H

struct device;
struct icp_ipe_m2m;

/* still: the multi-planar multi-pass node, BPS pyramid in, NV12 out. */
struct icp_ipe_m2m *icp_ipe_m2m_register(struct device *provider, bool still);
void icp_ipe_m2m_unregister(struct icp_ipe_m2m *m2m);

#endif
