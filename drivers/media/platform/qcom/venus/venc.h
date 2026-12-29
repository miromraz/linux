/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2012-2016, The Linux Foundation. All rights reserved.
 * Copyright (C) 2017 Linaro Ltd.
 */
#ifndef __VENUS_VENC_H__
#define __VENUS_VENC_H__

struct venus_inst;

int venc_ctrl_init(struct venus_inst *inst);
int venc_pm_get(struct venus_inst *inst);
int venc_pm_put(struct venus_inst *inst, bool autosuspend);

#endif
