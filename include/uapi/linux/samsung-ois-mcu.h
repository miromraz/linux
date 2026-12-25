/* SPDX-License-Identifier: GPL-2.0-only WITH Linux-syscall-note */
#ifndef _UAPI_SAMSUNG_OIS_MCU_H
#define _UAPI_SAMSUNG_OIS_MCU_H

#include <linux/v4l2-controls.h>

/*
 * Menu on the lens subdevice whose module the OIS MCU stabilises. Stock sets
 * still for the viewfinder and photos, movie while recording. Both stabilise.
 * VDIS is for a recording that is also stabilised in software: the lens takes
 * only the share set by V4L2_CID_SAMSUNG_OIS_VDIS_GAIN, the software the rest.
 * It lasts until set again and applies at once if the camera streams.
 */
#define V4L2_CID_SAMSUNG_OIS_MODE	(V4L2_CID_USER_BASE + 0x1380)
#define SAMSUNG_OIS_MODE_STILL		0
#define SAMSUNG_OIS_MODE_MOVIE		1
#define SAMSUNG_OIS_MODE_VDIS		2

/*
 * Integer, percent: 0 is no correction by the lens, 100 the full one.
 * Kept in all modes, used in SAMSUNG_OIS_MODE_VDIS.
 */
#define V4L2_CID_SAMSUNG_OIS_VDIS_GAIN	(V4L2_CID_USER_BASE + 0x1381)

#endif
