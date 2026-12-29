/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2012-2016, The Linux Foundation. All rights reserved.
 * Copyright (C) 2017 Linaro Ltd.
 */
#ifndef __VENUS_VDEC_H__
#define __VENUS_VDEC_H__

struct venus_inst;

int vdec_ctrl_init(struct venus_inst *inst);
int vdec_pm_get(struct venus_inst *inst);
int vdec_pm_put(struct venus_inst *inst, bool autosuspend);

#endif
