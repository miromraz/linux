/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MediaTek MT6797 ISP pass 1: parameter and command-queue support
 *
 * Copyright (c) 2026 Gemini PDA Mainline Project
 */

#ifndef __MT6797_CAM_P1_H
#define __MT6797_CAM_P1_H

#include <linux/io.h>
#include <linux/spinlock.h>
#include <linux/types.h>

struct device;
struct v4l2_subdev;

enum {
	CAM_PAD_SINK,
	CAM_PAD_IMGO,
	CAM_PAD_RRZO,
	CAM_PAD_STATS,
	CAM_PAD_PARAMS,
	CAM_NUM_PADS
};

/* The AA block stalls on narrower windows. */
#define CAM_AWB_MIN_PITCH_X		4

struct cam_params;

static inline void cam_update(void __iomem *base, u32 reg, u32 mask, u32 val)
{
	writel((readl(base + reg) & ~mask) | val, base + reg);
}

int mt6797_cam_params_init(struct device *dev, void __iomem *base,
			   struct v4l2_subdev *sd, struct media_pipeline *pipe,
			   spinlock_t *buf_lock, bool *running, u32 *sequence,
			   struct cam_params **params);
void mt6797_cam_params_free(struct cam_params *params);
int mt6797_cam_params_register(struct cam_params *params);
void mt6797_cam_params_unregister(struct cam_params *params);
bool mt6797_cam_params_busy(struct cam_params *params);
void mt6797_cam_params_start(struct cam_params *params, u32 ctl_en, u32 dma_en);
void mt6797_cam_params_stop(struct cam_params *params);
void mt6797_cam_params_error(struct cam_params *params);
void mt6797_cam_params_sof(struct cam_params *params);
void mt6797_cam_params_pass1_done(struct cam_params *params);

/* The parameters node's reference to the driver data. */
void mt6797_cam_get(struct v4l2_subdev *sd);
void mt6797_cam_put(struct v4l2_subdev *sd);

/* Stops the capture, for a parameters node that stops under it. */
void mt6797_cam_params_halt(struct v4l2_subdev *sd);

#endif /* __MT6797_CAM_P1_H */
