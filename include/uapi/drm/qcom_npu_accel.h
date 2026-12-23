/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
/*
 * Interface of the Qualcomm SM7150 NPU driver.
 *
 * The NPU firmware runs networks that were compiled ahead of time. A network
 * and all memory it uses apart from its inputs and outputs live in one buffer
 * object. The addresses inside a network are absolute, so user space relocates
 * it to @npu_addr of that buffer object before loading it.
 */
#ifndef __DRM_UAPI_QCOM_NPU_ACCEL_H__
#define __DRM_UAPI_QCOM_NPU_ACCEL_H__

#include "drm.h"

#if defined(__cplusplus)
extern "C" {
#endif

#define DRM_QCOM_NPU_BO_CREATE		0x00
#define DRM_QCOM_NPU_LOAD		0x01
#define DRM_QCOM_NPU_UNLOAD		0x02
#define DRM_QCOM_NPU_EXEC		0x03

/* Largest number of patches of a network and of buffers of a job */
#define DRM_QCOM_NPU_MAX_PATCHES	160

/**
 * struct drm_qcom_npu_bo_create - Create a buffer object
 */
struct drm_qcom_npu_bo_create {
	/** @size: Input: Size in bytes, rounded up to whole pages. */
	__u32 size;

	/** @handle: Output: GEM handle. */
	__u32 handle;

	/** @npu_addr: Output: Address of the buffer object for the NPU. */
	__u64 npu_addr;

	/** @mmap_offset: Output: Offset for mmap() on the device file. */
	__u64 mmap_offset;
};

/**
 * struct drm_qcom_npu_patch - Place in a network that takes a job buffer
 *
 * The firmware writes the address of the job buffer with the same @id there.
 */
struct drm_qcom_npu_patch {
	/** @id: Identifier of the job buffer. */
	__u32 id;

	/** @chunk: Chunk of the network to patch. */
	__u32 chunk;

	/** @insn_size: Size of the patched instruction in bytes. */
	__u32 insn_size;

	/** @bits: Size of the patched field in bits. */
	__u32 bits;

	/** @shift: Position of the patched field in bits. */
	__u32 shift;

	/** @offset: Offset of the instruction in the chunk. */
	__u32 offset;
};

/**
 * struct drm_qcom_npu_load - Load a network
 */
struct drm_qcom_npu_load {
	/** @patches: Input: Pointer to an array of struct drm_qcom_npu_patch. */
	__u64 patches;

	/** @num_patches: Input: Number of elements of @patches. */
	__u32 num_patches;

	/** @handle: Input: Buffer object that starts with the network. */
	__u32 handle;

	/** @first_size: Input: Size of the header and the first chunk. */
	__u32 first_size;

	/** @num_layers: Input: Number of layers of the network. */
	__u32 num_layers;

	/** @network: Output: Identifier of the loaded network. */
	__u32 network;

	/** @pad: Must be zero. */
	__u32 pad;
};

/**
 * struct drm_qcom_npu_unload - Unload a network
 */
struct drm_qcom_npu_unload {
	/** @network: Input: Identifier of the network. */
	__u32 network;

	/** @pad: Must be zero. */
	__u32 pad;
};

/**
 * struct drm_qcom_npu_buf - Input or output buffer of a job
 */
struct drm_qcom_npu_buf {
	/** @id: Identifier used by the patches of the network. */
	__u32 id;

	/** @handle: GEM handle of the buffer object. */
	__u32 handle;

	/** @offset: Offset of the buffer in the buffer object. */
	__u32 offset;

	/** @pad: Must be zero. */
	__u32 pad;
};

/**
 * struct drm_qcom_npu_exec - Run a network once and wait for the result
 *
 * The statistics are 32-bit words in ticks of 19.2 MHz: the total time, the
 * number of layers and the time of each layer.
 */
struct drm_qcom_npu_exec {
	/** @bufs: Input: Pointer to an array of struct drm_qcom_npu_buf. */
	__u64 bufs;

	/** @stats: Input: Pointer to a buffer for the statistics, or 0. */
	__u64 stats;

	/** @num_bufs: Input: Number of elements of @bufs. */
	__u32 num_bufs;

	/** @stats_size: Input: Size of @stats in bytes. Output: Bytes written. */
	__u32 stats_size;

	/** @network: Input: Identifier of the network. */
	__u32 network;

	/** @pad: Must be zero. */
	__u32 pad;
};

#define DRM_IOCTL_QCOM_NPU_BO_CREATE	DRM_IOWR(DRM_COMMAND_BASE + DRM_QCOM_NPU_BO_CREATE, \
						 struct drm_qcom_npu_bo_create)
#define DRM_IOCTL_QCOM_NPU_LOAD		DRM_IOWR(DRM_COMMAND_BASE + DRM_QCOM_NPU_LOAD, \
						 struct drm_qcom_npu_load)
#define DRM_IOCTL_QCOM_NPU_UNLOAD	DRM_IOW(DRM_COMMAND_BASE + DRM_QCOM_NPU_UNLOAD, \
						struct drm_qcom_npu_unload)
#define DRM_IOCTL_QCOM_NPU_EXEC		DRM_IOWR(DRM_COMMAND_BASE + DRM_QCOM_NPU_EXEC, \
						 struct drm_qcom_npu_exec)

#if defined(__cplusplus)
}
#endif

#endif /* __DRM_UAPI_QCOM_NPU_ACCEL_H__ */
