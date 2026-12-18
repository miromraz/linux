/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * MT6797 MJC controlled hardware-test interface.
 *
 * This is a private bring-up ABI, not a video-processing Linux ABI.  A client
 * supplies a finite MJC register program and bounded DMA buffers.  It must be
 * derived from vendor-source or trace evidence; the driver supplies no MJC
 * tuning, reset, interpolation, or frame-rate policy.
 */
#ifndef _MTK_MJC_DEBUG_UAPI_H
#define _MTK_MJC_DEBUG_UAPI_H

#include <linux/ioctl.h>
#include <linux/types.h>

#define MTK_MJC_TEST_ABI_VERSION	1

#define MTK_MJC_TEST_MAX_WRITES		1024
#define MTK_MJC_TEST_MAX_BUFFERS	16
#define MTK_MJC_TEST_MAX_BUFFER_SIZE	(16U * 1024U * 1024U)
#define MTK_MJC_TEST_MAX_TOTAL_SIZE	(96U * 1024U * 1024U)
#define MTK_MJC_TEST_MIN_TIMEOUT_MS	10U
#define MTK_MJC_TEST_MAX_TIMEOUT_MS	10000U

#define MTK_MJC_TEST_WAIT_ENGINE_IRQ	((__u32)(1U << 0))
#define MTK_MJC_TEST_KNOWN_FLAGS	MTK_MJC_TEST_WAIT_ENGINE_IRQ

#define MTK_MJC_TEST_BUFFER_INPUT	((__u32)(1U << 0))
#define MTK_MJC_TEST_BUFFER_OUTPUT	((__u32)(1U << 1))
#define MTK_MJC_TEST_BUFFER_KNOWN_FLAGS \
	(MTK_MJC_TEST_BUFFER_INPUT | MTK_MJC_TEST_BUFFER_OUTPUT)

#define MTK_MJC_TEST_LITERAL		((__u16)0xffff)

struct mtk_mjc_test_write {
	/* MJC_TOP register offset, four-byte aligned and inside the DT window. */
	__u16 offset;
	/* Buffer index, or MTK_MJC_TEST_LITERAL for an unmodified literal. */
	__u16 buffer;
	/* Literal value, or a four-byte-aligned byte offset into the buffer. */
	__u32 value;
	/* Nonzero read-modify-write mask; use 0xffffffff for a full write. */
	__u32 mask;
};

struct mtk_mjc_test_buffer {
	/* Userspace address of size bytes. */
	__aligned_u64 data;
	__u32 size;
	__u32 flags;
};

struct mtk_mjc_test_run {
	__aligned_u64 writes;
	__aligned_u64 buffers;
	__u32 abi_version;
	__u32 flags;
	__u32 timeout_ms;
	__u32 write_count;
	__u32 buffer_count;
	__u32 reserved[3];
};

#define MTK_MJC_TEST_IOC_MAGIC		'j'
#define MTK_MJC_TEST_IOC_RUN \
	_IOWR(MTK_MJC_TEST_IOC_MAGIC, 1, struct mtk_mjc_test_run)

#endif /* _MTK_MJC_DEBUG_UAPI_H */
