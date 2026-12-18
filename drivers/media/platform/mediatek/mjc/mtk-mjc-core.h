/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MTK_MJC_CORE_H
#define _MTK_MJC_CORE_H

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/errno.h>
#include <linux/miscdevice.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/soc/mediatek/mtk-cmdq.h>

#include "mtk-mjc-debug-uapi.h"

#define MTK_MJC_NUM_CLOCKS	9

struct mtk_mjc_dev {
	struct device *dev;
	struct cmdq_client_reg reg;
	struct cmdq_client *cmdq;
	struct clk_bulk_data *clks;
	int irq;
	struct mutex run_lock;
	struct completion engine_done;
	int gce_status;
	struct miscdevice test_misc;
};

int mtk_mjc_submit(struct mtk_mjc_dev *mjc,
		   const struct mtk_mjc_test_write *writes,
		   const u32 *values, u32 count, bool wait_engine,
		   u32 timeout_ms);

#if IS_ENABLED(CONFIG_MTK_MJC_DEBUG)
int mtk_mjc_debug_register(struct mtk_mjc_dev *mjc);
void mtk_mjc_debug_unregister(struct mtk_mjc_dev *mjc);
#else
static inline int mtk_mjc_debug_register(struct mtk_mjc_dev *mjc)
{
	return -EOPNOTSUPP;
}

static inline void mtk_mjc_debug_unregister(struct mtk_mjc_dev *mjc) { }
#endif

#endif /* _MTK_MJC_CORE_H */
