/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __VENUS_VDEC_VP9_H__
#define __VENUS_VDEC_VP9_H__

#include <linux/types.h>

#define VDEC_VP9_NUM_REFS	8

struct vdec_vp9_size {
	u32 width;
	u32 height;
};

/**
 * struct vdec_vp9 - frame sizes of a VP9 stream
 *
 * @ref:	size of the frame in each reference slot
 * @shown:	size of the last frame that is shown
 * @seq:	size the firmware has set the sequence up for
 */
struct vdec_vp9 {
	struct vdec_vp9_size ref[VDEC_VP9_NUM_REFS];
	struct vdec_vp9_size shown;
	struct vdec_vp9_size seq;
};

bool vdec_vp9_parse(struct vdec_vp9 *vp9, const u8 *data, size_t size);

#endif
