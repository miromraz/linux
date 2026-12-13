/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * MT6797 MDP config generator (RDMA0 -> RSZ0 -> WROT0)
 */

#ifndef __MTK_MDP3_TILE_H__
#define __MTK_MDP3_TILE_H__

#include "mtk-img-ipi.h"

/* Inner component ids of the path and the GCE subsys of MMSYS_CONFIG */
struct mdp_tile_ids {
	s32 rdma;
	s32 rsz;
	s32 wrot;
	u8 mmsys_subsys;
};

/* Frame-level results, for logs and the offline check */
struct mdp_tile_info {
	u32 pw, ph;	/* RSZ output = WROT input, pre-rotation */
	bool bypass;
	u8 hmode, vmode;
	u32 hstep, vstep;
	u32 ctrl1;
	u32 rdma_cap, prz_out_cap, wrot_cap;
	u32 num;
};

int mdp_tile_gen_config(const struct img_ipi_frameparam *param,
			const struct mdp_tile_ids *ids,
			struct img_config *config, struct mdp_tile_info *info);

#endif  /* __MTK_MDP3_TILE_H__ */
