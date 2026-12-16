/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_ICP_HW_TEST_H
#define QCOM_ICP_HW_TEST_H

#include <linux/atomic.h>
#include <linux/kconfig.h>

struct device;
struct icp_ipe_session;

#if IS_ENABLED(CONFIG_VIDEO_QCOM_ICP_HW_TEST)
void icp_hw_test_start(struct device *provider);
void icp_hw_test_cancel(struct device *provider);
void icp_hw_test_exit(void);
int icp_hw_test_session_create(struct device *provider, const atomic_t *cancelled,
			       struct icp_ipe_session **session);
#else
static inline void icp_hw_test_start(struct device *provider) {}
static inline void icp_hw_test_cancel(struct device *provider) {}
static inline void icp_hw_test_exit(void) {}
#endif

#endif
