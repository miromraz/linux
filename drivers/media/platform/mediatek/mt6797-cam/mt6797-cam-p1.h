/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6797 ISP pass 1
 *
 * Copyright (c) 2026 miromraz
 */

#ifndef __MT6797_CAM_P1_H
#define __MT6797_CAM_P1_H

#include <linux/io.h>
#include <linux/types.h>

enum {
	CAM_PAD_SINK,
	CAM_PAD_IMGO,
	CAM_PAD_RRZO,
	CAM_PAD_STATS,
	CAM_NUM_PADS
};

/* The AA block stalls on narrower windows. */
#define CAM_AWB_MIN_PITCH_X		4

static inline void cam_update(void __iomem *base, u32 reg, u32 mask, u32 val)
{
	writel((readl(base + reg) & ~mask) | val, base + reg);
}

#endif /* __MT6797_CAM_P1_H */
