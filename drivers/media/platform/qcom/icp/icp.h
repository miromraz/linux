/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_ICP_H
#define QCOM_ICP_H

#include <linux/bits.h>
#include <linux/types.h>

struct device;
struct dma_buf;
struct icp_ipe_iq;
struct icp_ipe_config;
struct icp_ipe_requirements;
struct icp_ipe_session;

struct icp_ipe_process_status {
	bool frame_completed;
	bool dma_retained;
	bool dma_uncertain;
};

/*
 * Private to this driver. There is no userspace or exported module ABI here.
 * A session pins the provider and its runtime-PM state until destroy. Calls
 * sleep and serialize against provider unbind. CONFIG_IO accepts typed host
 * configuration only; no caller-supplied firmware pointer or packet is used.
 * The owning client must serialize destruction with its other session calls.
 *
 * Frame processing imports separate linear NV12 DMA-BUFs. The client must keep
 * both images exclusively queued until this synchronous operation completes.
 * On an uncertain frame error their references/mappings remain quarantined.
 * A future vb2 client must make its queue fatal. Returning ERROR buffers at
 * STREAMOFF cannot prevent userspace reusing them elsewhere: retained pages
 * stay pinned, but may still be modified by the failed engine.
 */
int icp_ipe_session_create(struct device *provider,
			   struct icp_ipe_session **session);
/*
 * As above, for the multi-pass still. Its passes only complete in a non
 * real-time handle, which the stock camera uses too: in a real-time one the
 * firmware queues all passes at once and the second never finishes.
 */
int icp_ipe_still_session_create(struct device *provider,
				 struct icp_ipe_session **session);
int icp_ipe_session_configure(struct icp_ipe_session *session,
			      const struct icp_ipe_config *config,
			      struct icp_ipe_requirements *requirements);
int icp_ipe_session_process(struct icp_ipe_session *session, struct dma_buf *input,
			    struct dma_buf *output, u32 request_id,
			    struct icp_ipe_process_status *status);
/* As above, with optional IQ stages (NULL: bypass). */
int icp_ipe_session_process_iq(struct icp_ipe_session *session, struct dma_buf *input,
			       struct dma_buf *output, const struct icp_ipe_iq *iq,
			       u32 request_id, struct icp_ipe_process_status *status);
/*
 * As above; ds are the three pyramid inputs of a still (icp_ipe_config.still),
 * NULL otherwise. The images named in keep stay attached and mapped in the session
 * until it is destroyed (or until they are evicted), instead of per frame. Only
 * for DMA-BUFs whose CPU writers and readers use DMA_BUF_IOCTL_SYNC (the
 * exporter then keeps them coherent); V4L2 MMAP exports of vmalloc memory do not.
 */
#define ICP_IPE_KEEP_INPUT	BIT(0)
#define ICP_IPE_KEEP_OUTPUT	BIT(1)
#define ICP_IPE_KEEP_DS		BIT(2)
int icp_ipe_session_process_keep(struct icp_ipe_session *session, struct dma_buf *input,
				 struct dma_buf *output, struct dma_buf *const *ds,
				 const struct icp_ipe_iq *iq, unsigned int keep, u32 request_id,
				 struct icp_ipe_process_status *status);
/*
 * A job of a photo merged from several frames (icp_ipe_config.mf) in a session of
 * icp_ipe_still_session_create(): images as icp_ipe_mf_ports, all mapped for this
 * job only. iq is NULL for the scaler.
 */
int icp_ipe_session_process_mf(struct icp_ipe_session *session, struct dma_buf *const *images,
			       const struct icp_ipe_iq *iq, u32 request_id,
			       struct icp_ipe_process_status *status);
/*
 * Consumes session even on error. Return the first cleanup error, otherwise a
 * negative runtime-suspend result; nonnegative PM results count as success.
 * A suspend error does not undo completed unmaps or restore the consumed session;
 * uncertain firmware ownership remains retained independently.
 */
int icp_ipe_session_reset_tf(struct icp_ipe_session *session);
int icp_ipe_session_destroy(struct icp_ipe_session *session);

#endif
