/* SPDX-License-Identifier: GPL-2.0 */
#ifndef CAMSS_VFE_PARAMS_H
#define CAMSS_VFE_PARAMS_H

#include "camss-vfe-config.h"
#include "camss-vfe-baf.h"
#include <linux/wait.h>
#include <linux/workqueue.h>
#include "camss-video.h"

#define VFE_PARAMS_FOURCC v4l2_fourcc('Q', 'C', 'I', 'P')
#define VFE_PARAMS_SIZE (sizeof(struct v4l2_isp_params_buffer) + \
	sizeof(struct camss_params_wb_gain) + \
	sizeof(struct camss_params_color_correct) + \
	sizeof(struct camss_ife_params_gamma_64) + sizeof(struct camss_params_bls) + \
	sizeof(struct camss_params_linearization) + sizeof(struct camss_params_lsc) + \
	VFE_IQ_BLOCK_MAX + sizeof(struct camss_params_demux) + sizeof(struct camss_params_bpc) + \
	sizeof(struct camss_params_abf) + sizeof(struct camss_params_gtm) + \
	sizeof(struct camss_params_baf) + sizeof(struct camss_params_bhist))
#define VFE_IQ_BLOCK_MAX (sizeof(struct camss_params_iq_replay) + \
	CAMSS_IQ_REPLAY_MAX_REGS * sizeof(struct camss_iq_reg) + \
	CAMSS_IQ_REPLAY_MAX_LUTS * sizeof(struct camss_iq_lut) + \
	CAMSS_IQ_REPLAY_LUT_WORDS * 4)

/* Internal trace/update bits, independent of private wire identifiers. */
#define VFE_PARAMS_WB BIT(1)
#define VFE_PARAMS_CCM BIT(3)
#define VFE_PARAMS_GAMMA BIT(9)
#define VFE_PARAMS_BLS BIT(10)
#define VFE_PARAMS_LINEARIZATION BIT(11)
#define VFE_PARAMS_LSC BIT(12)
#define VFE_PARAMS_IQ BIT(13)
#define VFE_PARAMS_DEMUX BIT(14)
#define VFE_PARAMS_BPC BIT(15)
#define VFE_PARAMS_ABF BIT(16)
#define VFE_PARAMS_GTM BIT(17)
#define VFE_PARAMS_BAF BIT(18)
#define VFE_PARAMS_BHIST BIT(19)
#define VFE_PARAMS_DMI (VFE_PARAMS_GAMMA | VFE_PARAMS_LINEARIZATION | \
	VFE_PARAMS_LSC | VFE_PARAMS_ABF | VFE_PARAMS_GTM)

/* Bank ownership bits, shared by typed blocks and the IQ replay. */
#define VFE_BANK_GAMMA 0
#define VFE_BANK_LINEAR 1
#define VFE_BANK_LSC 2
#define VFE_BANK_ABF 3
#define VFE_BANK_GTM 4
#define VFE_BANK_BAF 5

/* One allowlisted DMI LUT: bank-0 select, bank-1 select step, owner. */
struct vfe_iq_lut {
	u8 sel, step, cls;
	bool dmi64;
	u16 words, offset; /* 32-bit words; offset into vfe_iq_replay.lut */
};

#define VFE_IQ_LUTS 8
extern const struct vfe_iq_lut vfe_iq_luts[VFE_IQ_LUTS];
extern const u16 vfe_iq_ranges[][2];
extern const unsigned int vfe_iq_nranges;

/* Validated allowlisted writes, applied in order after the driver's own. */
struct vfe_iq_replay {
	u16 nregs;
	u8 luts;	/* BIT(i): vfe_iq_luts[i] present */
	u8 classes;	/* bank ownership bits uploaded */
	u8 banks;	/* bank per ownership bit */
	u32 reg[CAMSS_IQ_REPLAY_MAX_REGS][2]; /* offset, value */
	u32 lut[CAMSS_IQ_REPLAY_LUT_WORDS];
};

/* Validated, immutable register values; no userspace pointers. */
struct vfe_pix_params {
	u32 mask;
	u16 wb[3]; /* G B R, Q7 */
	u16 ccm[9]; /* row-major G B R, signed 12-bit */
	u16 qfactor;
	bool ccm_enabled;
	u32 bls[3]; /* config, Gr/Gb thresholds, R/B thresholds */
	bool bls_enabled;
	u32 demux[5]; /* config, left Gr/Gb and B/R, mirrored right gains */
	u32 bpc[7]; /* configuration only; statistics counter is hardware-owned */
	u32 abf[23]; /* 0x5e8 then 0x5f4..0x648; bank supplied at commit */
	u32 abf_lut[64];
	u32 gamma[3][64]; /* G B R */
	u32 linear_knee[16]; /* register order R/Gb/B/Gr, pairs high then low */
	u64 linear_lut[36]; /* segment-major R/Gr/Gb/B, 14-bit base + Q11 slope */
	bool linear_enabled;
	u32 lsc[11]; /* 0x6bc..0x6e4, bank bit supplied at commit */
	u32 lsc_lut[2][CAMSS_LSC_NODES]; /* R|Gr<<13, B|Gb<<13 */
	u32 lsc_extent[2]; /* remaining mesh coverage in full-resolution pixels */
	bool lsc_enabled;
	u32 gtm[128]; /* alternating 18-bit base / 26-bit slope field */
	bool gtm_enabled;
	struct vfe_iq_replay iq;
	struct vfe_baf_config baf;
	u16 bhist[4]; /* left, top, width, height in pixels */
};

struct vfe_params_buffer {
	struct vb2_v4l2_buffer vb;
	struct list_head list;
	struct vfe_pix_params config;
};

enum vfe_params_phase {
	VFE_PARAMS_IDLE,
	VFE_PARAMS_STARTUP,
	VFE_PARAMS_UPLOAD,
	VFE_PARAMS_READY,
	VFE_PARAMS_RUP,
	VFE_PARAMS_FAILED,
};

#define VFE_PARAMS_IRQ_SOF BIT(0)
#define VFE_PARAMS_IRQ_RUP BIT(1)
#define VFE_PARAMS_IRQ_END BIT(2)

struct vfe_params {
	struct video_device vdev;
	struct vb2_queue queue;
	struct mutex lock;
	struct media_pad pad;
	wait_queue_head_t idle;
	atomic_t completing;
	struct work_struct upload_work;
	struct delayed_work timeout_work;
	/* All fields below protected by parent output_lock. */
	struct list_head pending;
	struct list_head applied;
	u64 generation;
	u64 serial;
	struct vfe_pix_params active, staged;
	u32 width, height;	/* of the running stream */
	enum vfe_params_phase phase;
	unsigned long deadline;
	u32 expected_sequence;
	u8 active_bank, staged_bank;
	bool cancelled;
	bool sof_passed;	/* a SOF of this commit came without its RUP */
	bool streaming;
	bool registered;
};

struct vfe_line;
void vfe_params_defaults(struct vfe_pix_params *config);
int vfe_params_parse(struct vfe_pix_params *config, const void *data, size_t size);
/* Called under output_lock, before upstream starts. */
int vfe_params_take(struct vfe_line *line, struct vfe_pix_params *config);
void vfe_params_complete(struct vfe_line *line, u64 generation,
			 u32 sequence, u64 timestamp);
void vfe_params_irq(struct vfe_line *line, u64 generation, u32 sequence,
		    u64 timestamp, u32 events);
void vfe_params_error(struct vfe_line *line);
void vfe_params_stop_hw(struct vfe_line *line);
int vfe_params_register(struct vfe_line *line, struct v4l2_device *v4l2_dev);
void vfe_params_unregister(struct vfe_line *line);

extern bool vfe170_params_live;
void vfe170_params_upload(struct vfe_line *line, const struct vfe_pix_params *config,
			 u8 bank);
int vfe170_params_commit(struct vfe_line *line, const struct vfe_pix_params *config,
			u8 bank);
void vfe170_params_fault(struct vfe_line *line, u64 generation);

#endif
