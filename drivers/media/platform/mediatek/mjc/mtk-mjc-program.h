/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _MTK_MJC_PROGRAM_H
#define _MTK_MJC_PROGRAM_H

#include <linux/types.h>

#include "mtk-mjc-debug-uapi.h"

struct mtk_mjc_dma_buffer {
	dma_addr_t addr;
	u32 size;
};

typedef int (*mtk_mjc_write_fn)(void *priv, u32 pa_base, u16 offset,
				u32 value, u32 mask);

int mtk_mjc_validate_run(const struct mtk_mjc_test_run *run, u32 reg_size);
int mtk_mjc_validate_writes(const struct mtk_mjc_test_write *writes,
			    u32 count, u32 reg_size);
int mtk_mjc_validate_buffers(const struct mtk_mjc_test_buffer *buffers,
			     u32 count);
int mtk_mjc_resolve_writes(const struct mtk_mjc_test_write *writes,
			   const struct mtk_mjc_dma_buffer *dma,
			   u32 buffer_count, u32 write_count, u32 *values);
int mtk_mjc_emit_writes(mtk_mjc_write_fn write, void *priv, u32 pa_base,
			const struct mtk_mjc_test_write *writes,
			const u32 *values, u32 count);

#endif /* _MTK_MJC_PROGRAM_H */
