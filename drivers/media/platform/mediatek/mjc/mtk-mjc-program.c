// SPDX-License-Identifier: GPL-2.0-only
/*
 * Validation and PA-based GCE emission for bounded MT6797 MJC programs.
 *
 * No register semantics are inferred here.  In particular, buffer-address
 * writes remain identified by their vendor register offset so captured
 * libmjc programs can be replayed without inventing a generic frame ABI.
 */

#include <linux/errno.h>
#include <linux/export.h>
#include <linux/kernel.h>
#include <linux/limits.h>
#include <linux/overflow.h>

#include "mtk-mjc-program.h"

int mtk_mjc_validate_run(const struct mtk_mjc_test_run *run, u32 reg_size)
{
	unsigned int i;
	int ret;

	if (!run || run->abi_version != MTK_MJC_TEST_ABI_VERSION)
		return -EINVAL;

	if (reg_size < 4 || reg_size > U16_MAX ||
	    (run->flags & ~MTK_MJC_TEST_KNOWN_FLAGS))
		return -EINVAL;

	if (run->timeout_ms < MTK_MJC_TEST_MIN_TIMEOUT_MS ||
	    run->timeout_ms > MTK_MJC_TEST_MAX_TIMEOUT_MS)
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(run->reserved); i++) {
		if (run->reserved[i])
			return -EINVAL;
	}

	ret = mtk_mjc_validate_writes(NULL, run->write_count, reg_size);
	if (ret)
		return ret;

	return mtk_mjc_validate_buffers(NULL, run->buffer_count);
}
EXPORT_SYMBOL_GPL(mtk_mjc_validate_run);

int mtk_mjc_validate_writes(const struct mtk_mjc_test_write *writes,
			    u32 count, u32 reg_size)
{
	u32 i;

	if (!count || count > MTK_MJC_TEST_MAX_WRITES ||
	    reg_size < 4 || reg_size > U16_MAX)
		return -EINVAL;

	/* A NULL array is accepted only by the header-count preflight. */
	if (!writes)
		return 0;

	for (i = 0; i < count; i++) {
		if ((writes[i].offset & 3) || !writes[i].mask ||
		    writes[i].offset > reg_size - 4)
			return -EINVAL;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_mjc_validate_writes);

int mtk_mjc_validate_buffers(const struct mtk_mjc_test_buffer *buffers,
			     u32 count)
{
	u64 total = 0;
	u32 i;

	if (count > MTK_MJC_TEST_MAX_BUFFERS)
		return -EINVAL;

	/* A NULL array is accepted only by the header-count preflight. */
	if (!buffers)
		return 0;

	for (i = 0; i < count; i++) {
		if (!buffers[i].data || !buffers[i].size ||
		    (buffers[i].size & 3) ||
		    buffers[i].size > MTK_MJC_TEST_MAX_BUFFER_SIZE)
			return -EINVAL;

		if (!buffers[i].flags ||
		    (buffers[i].flags & ~MTK_MJC_TEST_BUFFER_KNOWN_FLAGS))
			return -EINVAL;

		total += buffers[i].size;
		if (total > MTK_MJC_TEST_MAX_TOTAL_SIZE)
			return -EINVAL;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_mjc_validate_buffers);

int mtk_mjc_resolve_writes(const struct mtk_mjc_test_write *writes,
			   const struct mtk_mjc_dma_buffer *dma,
			   u32 buffer_count, u32 write_count, u32 *values)
{
	u32 i;

	if (!writes || !values || !write_count ||
	    write_count > MTK_MJC_TEST_MAX_WRITES ||
	    buffer_count > MTK_MJC_TEST_MAX_BUFFERS ||
	    (buffer_count && !dma))
		return -EINVAL;

	for (i = 0; i < write_count; i++) {
		const struct mtk_mjc_test_write *w = &writes[i];
		u64 addr;

		if (w->buffer == MTK_MJC_TEST_LITERAL) {
			values[i] = w->value;
			continue;
		}

		if (w->buffer >= buffer_count || (w->value & 3) ||
		    dma[w->buffer].size < 4 ||
		    w->value > dma[w->buffer].size - 4)
			return -EINVAL;

		if (check_add_overflow((u64)dma[w->buffer].addr,
				       (u64)w->value, &addr))
			return -E2BIG;
		if (addr > U32_MAX)
			return -E2BIG;

		values[i] = (u32)addr;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_mjc_resolve_writes);

int mtk_mjc_emit_writes(mtk_mjc_write_fn write, void *priv, u32 pa_base,
			const struct mtk_mjc_test_write *writes,
			const u32 *values, u32 count)
{
	u32 i;
	int ret;

	if (!write || !writes || !values || !count ||
	    count > MTK_MJC_TEST_MAX_WRITES)
		return -EINVAL;

	for (i = 0; i < count; i++) {
		ret = write(priv, pa_base, writes[i].offset, values[i],
			    writes[i].mask);
		if (ret)
			return ret;
	}

	return 0;
}
EXPORT_SYMBOL_GPL(mtk_mjc_emit_writes);
