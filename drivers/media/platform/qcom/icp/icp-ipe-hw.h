/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_ICP_IPE_HW_H
#define QCOM_ICP_IPE_HW_H

#include <linux/bits.h>
#include <linux/types.h>

/* Most cores of any SoC: SM7150 has two, SM7125 one. */
#define ICP_IPE_NUM_CORES	2
/* The IPEs and the BPS, whose command DMA and core reset alike. */
#define ICP_ENGINE_MAX		(ICP_IPE_NUM_CORES + 1)

struct device;
struct platform_device;
struct icp_ipe_hw;

/* Fresh reset acknowledgments, not a bus-drain or image-buffer lifetime fence. */
struct icp_ipe_reset_result {
	u32 cdm_done;
	u32 top_done;
};

int icp_ipe_hw_get(struct platform_device *pdev, const char * const *names,
		   struct device * const *domains, unsigned int num_cores,
		   struct icp_ipe_hw **out);
void icp_ipe_hw_put(struct icp_ipe_hw *hw);

/*
 * The caller holds the existing parent-owned domains, clocks, CX and ICC votes
 * and stops A5 register access before any of these calls. The helper requests
 * software GDSC control through genpd and keeps it until the parent powers off.
 * Start and stop reset every core, even for a single-core image request.
 *
 * A zero return establishes fresh CDM/TOP reset acknowledgments of all engines.
 * The stock driver takes the same acknowledgments as the end of a failed job
 * (cam_icp_mgr_trigger_recovery()): it then collapses the engine domains and
 * userspace frees the buffers. Without them a failed job and the complete owner
 * must remain retained. The result is valid even on partial error.
 */
int icp_ipe_hw_start(struct icp_ipe_hw *hw, struct icp_ipe_reset_result *result);
int icp_ipe_hw_reset(struct icp_ipe_hw *hw, u32 cores,
		     struct icp_ipe_reset_result *result);
int icp_ipe_hw_stop(struct icp_ipe_hw *hw, struct icp_ipe_reset_result *result);

#endif
