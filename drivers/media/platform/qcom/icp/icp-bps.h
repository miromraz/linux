/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_ICP_BPS_H
#define QCOM_ICP_BPS_H

#include "icp-bps-job.h"
#include "icp.h"

/* RAW, full NV12, DS4, DS16, DS64 */
#define ICP_BPS_NUM_IMAGES	5

struct device;
struct dma_buf;
struct icp_bps_m2m;

/*
 * A BPS session is an ICP session: the same ownership, teardown and
 * quarantine rules apply (icp.h), and icp_ipe_session_destroy() ends it.
 * create() also configures the fixed still mode. tmpl must stay valid until
 * the session is destroyed.
 */
int icp_bps_session_create(struct device *provider,
			   const struct icp_bps_template *tmpl,
			   struct icp_ipe_session **session);
int icp_bps_session_process(struct icp_ipe_session *session,
			    struct dma_buf * const images[ICP_BPS_NUM_IMAGES],
			    const struct icp_bps_params *params, u32 request_id,
			    struct icp_ipe_process_status *status);

struct icp_bps_m2m *icp_bps_m2m_register(struct device *provider);
void icp_bps_m2m_unregister(struct icp_bps_m2m *m2m);

#endif
