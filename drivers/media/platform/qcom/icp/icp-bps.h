/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_ICP_BPS_H
#define QCOM_ICP_BPS_H

#include "icp-bps-job.h"
#include "icp.h"

struct device;
struct dma_buf;
struct icp_bps_m2m;

/*
 * A BPS session is an ICP session: the same ownership, teardown and
 * quarantine rules apply (icp.h), and icp_ipe_session_destroy() ends it.
 * create() also configures the picture size. tmpl must stay valid until the
 * session is destroyed. images are the icp_still_num_images() of the mode, in
 * the order of enum icp_still_image.
 */
int icp_bps_session_create(struct device *provider, const struct icp_still_mode *mode,
			   const struct icp_bps_template *tmpl,
			   struct icp_ipe_session **session);
int icp_bps_session_process(struct icp_ipe_session *session,
			    struct dma_buf * const images[ICP_BPS_MAX_IMAGES],
			    const struct icp_bps_params *params, u32 request_id,
			    struct icp_ipe_process_status *status);

struct icp_bps_m2m *icp_bps_m2m_register(struct device *provider);
void icp_bps_m2m_unregister(struct icp_bps_m2m *m2m);

#endif
