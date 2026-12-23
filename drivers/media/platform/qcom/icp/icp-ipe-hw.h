/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_ICP_IPE_HW_H
#define QCOM_ICP_IPE_HW_H

#include <linux/bits.h>
#include <linux/types.h>

/* Most cores of any SoC: SM7150 has two, SM7125 one. */
#define ICP_IPE_NUM_CORES	2

struct device;
struct platform_device;
struct icp_ipe_hw;

/* Fresh reset acknowledgments, not a bus-drain or image-buffer lifetime fence. */
struct icp_ipe_reset_result {
	u32 cdm_done;
	u32 top_done;
};

/* names are the cores' register regions. The BPS has the same reset registers. */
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
 * A zero return establishes only fresh CDM/TOP reset acknowledgments. It does
 * not establish AXI drain: a failed job's DMA mappings may go only after the
 * parent has also switched the core's own power domain off. The result is valid
 * even on partial error.
 */
int icp_ipe_hw_start(struct icp_ipe_hw *hw, struct icp_ipe_reset_result *result);
int icp_ipe_hw_reset(struct icp_ipe_hw *hw, u32 cores,
		     struct icp_ipe_reset_result *result);
int icp_ipe_hw_stop(struct icp_ipe_hw *hw, struct icp_ipe_reset_result *result);

#endif
