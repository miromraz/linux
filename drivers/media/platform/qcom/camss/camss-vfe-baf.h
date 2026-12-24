/* SPDX-License-Identifier: GPL-2.0 */
#ifndef CAMSS_VFE_BAF_H
#define CAMSS_VFE_BAF_H

#include <linux/types.h>
#include "camss-vfe-config.h"

#define VFE_BAF_REG_WORDS 114
#define VFE_BAF_GAMMA_WORDS 32
/*
 * Frame tag + one 32-byte ROI record (40 bytes parsed), reserved in whole
 * 32-byte units: A52 stock WM14 BUFFER_WIDTH_CFG is (ROIs + 1) * 32, 0x200
 * for its 15-ROI and 0x160 for its 10-ROI table (parity2-ife-r41).
 */
#define VFE_BAF_DMA_SIZE 64

/* Validated BF v2.4 register values, independent of userspace memory. */
struct vfe_baf_config {
	u32 reg[VFE_BAF_REG_WORDS];
	u32 gamma[VFE_BAF_GAMMA_WORDS];
	u64 frame_tag;
	u16 left, top, width, height;
	bool gamma_enabled;
};

struct vfe_device;

extern bool vfe170_baf;
extern bool vfe170_baf_live;
extern bool vfe170_baf_window;
int vfe_baf_parse(struct vfe_baf_config *config,
		  const struct camss_params_baf *input);
int vfe_baf_check(const struct vfe_baf_config *config, u32 width, u32 height);
bool vfe_baf_same_window(const struct vfe_baf_config *a, const struct vfe_baf_config *b);
/* The setup of the frame size, for a whole stream. */
void vfe_baf_frame(struct vfe_device *vfe, u32 width, u32 height);
/* The window and gamma tables of a bank, and the registers that select it. */
void vfe_baf_upload(struct vfe_device *vfe, const struct vfe_baf_config *config, u8 bank);
void vfe_baf_registers(struct vfe_device *vfe, const struct vfe_baf_config *config, u8 bank);
/* Start writing the table \a ram at its first entry. */
void vfe_baf_dmi_select(struct vfe_device *vfe, u32 ram);
/* Auto-incremented DMI64 entry, HI then LO (camss-vfe-17x.c). */
void vfe_dmi64_write(struct vfe_device *vfe, u32 lo, u32 hi);
int vfe_baf_serialize(struct camss_stats_baf *dst, const void *raw,
		      const struct vfe_baf_config *config, u32 mbus_code);

#endif
