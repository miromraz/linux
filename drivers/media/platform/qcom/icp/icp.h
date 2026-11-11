/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_ICP_H
#define QCOM_ICP_H

struct device;
struct icp_ipe_config;
struct icp_ipe_requirements;
struct icp_ipe_session;

/*
 * Private to this driver. There is no userspace or exported module ABI here.
 * A session pins the provider and its runtime-PM state until destroy. Calls
 * sleep and serialize against provider unbind. CONFIG_IO accepts typed host
 * configuration only; no caller-supplied firmware pointer or packet is used.
 * The owning client must serialize destruction with its other session calls.
 *
 * No frame submission is provided: configuration alone does not establish an
 * image-processing or DMA-quiescence contract for IPE jobs.
 */
int icp_ipe_session_create(struct device *provider,
			   struct icp_ipe_session **session);
int icp_ipe_session_configure(struct icp_ipe_session *session,
			      const struct icp_ipe_config *config,
			      struct icp_ipe_requirements *requirements);
/* Consumes session even on error; uncertain firmware ownership is retained. */
int icp_ipe_session_destroy(struct icp_ipe_session *session);

#endif
