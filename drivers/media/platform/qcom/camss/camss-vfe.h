/* SPDX-License-Identifier: GPL-2.0 */
/*
 * camss-vfe.h
 *
 * Qualcomm MSM Camera Subsystem - VFE (Video Front End) Module
 *
 * Copyright (c) 2013-2015, The Linux Foundation. All rights reserved.
 * Copyright (C) 2015-2018 Linaro Ltd.
 */
#ifndef QC_MSM_CAMSS_VFE_H
#define QC_MSM_CAMSS_VFE_H

#include <linux/clk.h>
#include <linux/pm_qos.h>
#include <linux/spinlock_types.h>
#include <media/media-entity.h>
#include <media/v4l2-device.h>
#include <media/v4l2-subdev.h>

#include "camss-video.h"
#include "camss-vfe-split.h"
#include "camss-vfe-stats.h"
#include "camss-vfe-params.h"
#include "camss-vfe-gen1.h"

#define MSM_VFE_PAD_SINK 0
#define MSM_VFE_PAD_SRC 1
#define MSM_VFE_PAD_STATS 2
#define MSM_VFE_PAD_PARAMS 3
#define MSM_VFE_PADS_NUM 4

#define MSM_VFE_IMAGE_MASTERS_NUM 7
#define MSM_VFE_COMPOSITE_IRQ_NUM 4

/* VFE reset acknowledge timeout (polled) */
#define VFE_RESET_TIMEOUT_US (50 * USEC_PER_MSEC)

/* VFE halt timeout */
#define VFE_HALT_TIMEOUT_MS 100
/* Frame drop value. VAL + UPDATES - 1 should not exceed 31 */
#define VFE_FRAME_DROP_VAL 30

#define vfe_line_array(ptr_line)	\
	((const struct vfe_line (*)[]) &(ptr_line)[-(ptr_line)->id])

#define to_vfe(ptr_line)	\
	container_of(vfe_line_array(ptr_line), struct vfe_device, line)

enum vfe_output_state {
	VFE_OUTPUT_OFF,
	VFE_OUTPUT_RESERVED,
	VFE_OUTPUT_SINGLE,
	VFE_OUTPUT_CONTINUOUS,
	VFE_OUTPUT_IDLE,
	VFE_OUTPUT_STOPPING,
	VFE_OUTPUT_ON,
};

enum vfe_line_id {
	VFE_LINE_NONE = -1,
	VFE_LINE_RDI0 = 0,
	VFE_LINE_RDI1 = 1,
	VFE_LINE_RDI2 = 2,
	VFE_LINE_PIX = 3,
	VFE_LINE_NUM_MAX = 4
};

/* Frames a PIX ring's write masters may target; the last one is the drop frame */
#define VFE_PIX_STAGING_NUM	3
#define VFE_PIX_DROP		VFE_PIX_STAGING_NUM

/* Staging rings of the PIX line */
enum vfe_pix_ring_id {
	VFE_PIX_RING_IMAGE,
	VFE_PIX_RING_STATS,
	VFE_PIX_RINGS,
};

/*
 * Identity of a frame: stream generation, PIX SOF sequence and host SOF
 * time. The SOF time is the vb2 timestamp; it is the end of the first row's
 * exposure (CSI-2 frame start), not its start. FRAME_SYNC carries the same
 * sequence with a later host notification timestamp.
 */
struct vfe_pix_token {
	u32 generation;
	u32 sequence;
	u64 timestamp;
	bool valid;
};

struct vfe_pix_frame {
	void *cpu;
	dma_addr_t dma;
	struct camss_buffer *buf;	/* direct: the vb2 buffer in this slot */
	struct vfe_pix_token token;
	bool error;
};

struct vfe_device;
struct vfe_pix_ring;

/*
 * What differs between the consumers of a staging ring. queue_addr runs
 * under output_lock and programs a frame of the ring, possibly its drop
 * frame, into the ring's write masters. stop disables its write masters
 * under the same lock, but does not prove DMA idle. copy runs in the copy
 * worker and fills a vb2 buffer from a completed frame. The worker syncs
 * that frame for the CPU before copy and for the device afterwards.
 * Without copy the ring is direct: its frames are the queued vb2 buffers
 * themselves, and only the drop frame is a driver allocation.
 */
struct vfe_pix_ring_ops {
	void (*queue_addr)(struct vfe_device *vfe, struct vfe_pix_ring *ring, u8 idx);
	void (*stop)(struct vfe_device *vfe, struct vfe_pix_ring *ring);
	int (*copy)(struct vfe_device *vfe, struct vfe_pix_ring *ring,
		    struct vfe_pix_frame *f, struct camss_buffer *buf);
};

/*
 * Titan 170 PIX staging ring: the hardware writes driver allocations and a
 * worker copies completed frames into vb2 buffers, or, in a direct ring,
 * writes the vb2 buffers and the worker only returns them. A frame is handed back
 * to the hardware only after its copy finished. All fields but the frame
 * contents are protected by vfe->output_lock. line, ops, bufs and size are
 * fixed from start until stop has joined copy_work and reset the whole VFE.
 * A frame popped from ready remains neither free nor in hw until its copy
 * and device handoff finish. The drop frame is never queued for a copy.
 */
struct vfe_pix_ring {
	struct vfe_pix_frame frame[VFE_PIX_STAGING_NUM + 1];
	size_t size;		/* bytes per frame */
	u8 hw[2];		/* frames in the two programmed address slots */
	unsigned long free;	/* staging frames the hardware may get */
	u8 ready[VFE_PIX_STAGING_NUM];	/* completed, in order, to copy */
	u8 nready;
	u8 nheld;		/* newest ready frames awaiting their confirming SOF */
	bool frame_error;	/* a bus or CAMIF error hit the frame in hw[0] */
	struct work_struct copy_work;
	struct vfe_line *line;
	/* set from start until the frames are released, NULL otherwise */
	const struct vfe_pix_ring_ops *ops;
	struct list_head *bufs;	/* queued vb2 buffers it fills, oldest first */
};

/*
 * Titan 170 PIX line: one frame identity for every ring, staging rings and
 * the fail-closed state they share. Protected by vfe->output_lock.
 */
struct vfe_pix_staging {
	struct vfe_pix_ring ring[VFE_PIX_RINGS];
	u32 c_offset;		/* CbCr plane offset in an image frame */
	u32 ds_offset[2];	/* DS4, DS16 PD10 offsets, 0 when disabled */
	u32 pending_rings;	/* engines still to retire the current SOF */
	struct vfe_pix_token tok;	/* frame started in image hw[0], not retired */
	u32 generation;		/* stream starts, never reset */
	u32 sof_sequence;	/* next PIX SOF sequence of this generation */
	bool faulted;		/* completions no longer trusted, see vfe_pix_error() */
	bool late_end;		/* retired after the next count: commit at its SOF */
	u8 drift;		/* frames in a row that the two IFEs count differently */
};

struct vfe_output {
	u8 wm_num;
	u8 wm_idx[4];

	struct camss_buffer *buf[2];
	struct camss_buffer *last_buffer;
	/* gen2: where frames go for which there is no buffer */
	void *spare;
	dma_addr_t spare_addr;
	size_t spare_size;
	struct list_head pending_bufs;

	unsigned int drop_update_idx;

	/* Titan 170 PIX: DMA only ever targets these driver frames */
	struct vfe_pix_staging pix;

	struct {
		int active_buf;
		int wait_sof;
	} gen1;
	enum vfe_output_state state;
	unsigned int sequence;

	int wait_reg_update;
	struct completion sof;
	struct completion reg_update;
};

struct vfe_line {
	enum vfe_line_id id;
	struct v4l2_subdev subdev;
	struct media_pad pads[MSM_VFE_PADS_NUM];
	struct v4l2_mbus_framefmt fmt[MSM_VFE_PADS_NUM];
	struct v4l2_rect compose;
	struct v4l2_rect crop;
	struct camss_video video_out;
	struct vfe_stats stats;
	struct vfe_params params;
	struct vfe_output output;
	const struct camss_format_info *formats;
	unsigned int nformats;
	/* RDI streaming beside PIX, counted in vfe_device.companions */
	bool companion;
};

struct vfe_device;

struct vfe_hw_ops {
	void (*enable_irq)(struct vfe_device *vfe);
	void (*global_reset)(struct vfe_device *vfe);
	u32 (*hw_version)(struct vfe_device *vfe);
	irqreturn_t (*isr)(int irq, void *dev);
	void (*isr_read)(struct vfe_device *vfe, u32 *value0, u32 *value1);
	void (*pm_domain_off)(struct vfe_device *vfe);
	int (*pm_domain_on)(struct vfe_device *vfe);
	/* serialized reset, used instead of vfe_reset()'s IRQ wait with titan170_pix */
	int (*reset)(struct vfe_device *vfe);
	void (*reg_update)(struct vfe_device *vfe, enum vfe_line_id line_id);
	void (*reg_update_clear)(struct vfe_device *vfe,
				 enum vfe_line_id line_id);
	void (*subdev_init)(struct device *dev, struct vfe_device *vfe);
	int (*vfe_disable)(struct vfe_line *line);
	int (*vfe_enable)(struct vfe_line *line);
	int (*vfe_halt)(struct vfe_device *vfe);
	void (*violation_read)(struct vfe_device *vfe);
	void (*vfe_wm_start)(struct vfe_device *vfe, u8 wm,
			     struct vfe_line *line);
	void (*vfe_wm_stop)(struct vfe_device *vfe, u8 wm);
	void (*vfe_buf_done)(struct vfe_device *vfe, int port_id);
	void (*vfe_wm_update)(struct vfe_device *vfe, u8 wm, u32 addr,
			      struct vfe_line *line);
};

struct vfe_isr_ops {
	void (*reset_ack)(struct vfe_device *vfe);
	void (*halt_ack)(struct vfe_device *vfe);
	void (*reg_update)(struct vfe_device *vfe, enum vfe_line_id line_id);
	void (*sof)(struct vfe_device *vfe, enum vfe_line_id line_id);
	void (*comp_done)(struct vfe_device *vfe, u8 comp);
	void (*wm_done)(struct vfe_device *vfe, u8 wm);
};

struct vfe_subdev_resources {
	bool is_lite;
	/* Line VFE_LINE_PIX is the real Bayer->YUV pipeline (Titan 170) */
	bool has_pix;
	u8 line_num;
	bool has_pd;
	char *pd_name;
	bool has_vbif;
	char *vbif_name;
	const struct vfe_hw_ops *hw_ops;
	const struct camss_formats *formats_rdi;
	const struct camss_formats *formats_pix;
};

struct vfe_device {
	struct camss *camss;
	u8 id;
	void __iomem *base;
	void __iomem *vbif_base;
	u32 irq;
	char irq_name[30];
	struct camss_clock *clock;
	int nclocks;
	struct completion reset_complete;
	struct completion halt_complete;
	struct mutex power_lock;
	int power_count;
	struct mutex stream_lock;
	int stream_count;
	/*
	 * PIX owns the VFE (titan170_pix), shared only with its companion RDI
	 * lines; both under stream_lock
	 */
	bool pix_active;
	u8 companions;
	/* companions stopped beside PIX: no restart until its reset (bitmask) */
	u8 companions_used;
	/* A reset was not acknowledged; sticky until reboot (titan170_pix) */
	bool wedged;
	/* Titan170 first error trace captured since global reset (IRQ-owned). */
	bool error_snapshot_taken;
	/* PIX DMA frames retained after an unconfirmed reset */
	size_t quarantined;
	/*
	 * Two IFEs for one picture: the PIX line of the first borrows the second,
	 * whole. half, half_offset and sync_wms are set before its stream starts
	 * and cleared after both are reset. Users: the VFE's and the CSID's stream.
	 */
	struct vfe_device *twin;	/* the borrowed one, of its borrower */
	struct vfe_line *borrower;	/* whose picture, of the borrowed one */
	u8 twin_users;
	struct vfe_half half;
	u32 half_offset[3];	/* bytes from the left half in NV12, DS4, DS16 */
	u32 sync_wms;		/* write masters in step with the other IFE's */
	/* CPU wakeup latency limit held while PIX streams (titan170_pix) */
	struct pm_qos_request pix_qos;
	spinlock_t output_lock;
	enum vfe_line_id wm_output_map[MSM_VFE_IMAGE_MASTERS_NUM];
	struct vfe_line line[VFE_LINE_NUM_MAX];
	u32 reg_update;
	u8 was_streaming;
	const struct vfe_subdev_resources *res;
	const struct vfe_hw_ops_gen1 *ops_gen1;
	struct vfe_isr_ops isr_ops;
	struct camss_video_ops video_ops;
	struct device *genpd;
	struct device_link *genpd_link;
};

/* Both IFEs of a picture, the borrowed one first as in the stock driver, or one */
#define vfe_for_each_half(hw, vfe)					\
	for ((hw) = (vfe)->twin ?: (vfe); (hw);				\
	     (hw) = (hw) == (vfe) ? NULL : (vfe))

struct camss_subdev_resources;

int msm_vfe_subdev_init(struct camss *camss, struct vfe_device *vfe,
			const struct camss_subdev_resources *res, u8 id);

void msm_vfe_genpd_cleanup(struct vfe_device *vfe);

int msm_vfe_register_entities(struct vfe_device *vfe,
			      struct v4l2_device *v4l2_dev);

void msm_vfe_unregister_entities(struct vfe_device *vfe);

/*
 * vfe_buf_add_pending - Add output buffer to list of pending
 * @output: VFE output
 * @buffer: Video buffer
 */
void vfe_buf_add_pending(struct vfe_output *output, struct camss_buffer *buffer);

struct camss_buffer *vfe_buf_get_pending(struct vfe_output *output);

struct camss_buffer *vfe_buf_next(struct vfe_output *output);

/* What to write to address slot @i of a gen2 write master */
static inline dma_addr_t vfe_buf_addr(const struct vfe_output *output, int i)
{
	return output->buf[i] ? output->buf[i]->addr[0] : output->spare_addr;
}

int vfe_flush_buffers(struct camss_video *vid, enum vb2_buffer_state state);

/*
 * vfe_isr_comp_done - Process composite image done interrupt
 * @vfe: VFE Device
 * @comp: Composite image id
 */
void vfe_isr_comp_done(struct vfe_device *vfe, u8 comp);

void vfe_isr_reset_ack(struct vfe_device *vfe);
int vfe_put_output(struct vfe_line *line);
int vfe_release_wm(struct vfe_device *vfe, u8 wm);
int vfe_reserve_wm(struct vfe_device *vfe, enum vfe_line_id line_id);

/*
 * vfe_reset - Trigger reset on VFE module and wait to complete
 * @vfe: VFE device
 *
 * Return 0 on success or a negative error code otherwise
 */
int vfe_reset(struct vfe_device *vfe);

/*
 * vfe_disable - Disable streaming on VFE line
 * @line: VFE line
 *
 * Return 0 on success or a negative error code otherwise
 */
int vfe_disable(struct vfe_line *line);
bool vfe_line_is_companion(struct vfe_line *line);

/*
 * vfe_pm_domain_off - Disable power domains specific to this VFE.
 * @vfe: VFE Device
 */
void vfe_pm_domain_off(struct vfe_device *vfe);

/*
 * vfe_pm_domain_on - Enable power domains specific to this VFE.
 * @vfe: VFE Device
 */
int vfe_pm_domain_on(struct vfe_device *vfe);

extern const struct camss_formats vfe_formats_rdi_8x16;
extern const struct camss_formats vfe_formats_pix_8x16;
extern const struct camss_formats vfe_formats_rdi_8x96;
extern const struct camss_formats vfe_formats_pix_8x96;
extern const struct camss_formats vfe_formats_rdi_845;
extern const struct camss_formats vfe_formats_pix_845;

extern const struct vfe_hw_ops vfe_ops_4_1;
extern const struct vfe_hw_ops vfe_ops_4_7;
extern const struct vfe_hw_ops vfe_ops_4_8;
extern const struct vfe_hw_ops vfe_ops_170;
extern const struct vfe_hw_ops vfe_ops_340;
extern const struct vfe_hw_ops vfe_ops_480;
extern const struct vfe_hw_ops vfe_ops_680;
extern const struct vfe_hw_ops vfe_ops_gen3;

int vfe_get(struct vfe_device *vfe);
void vfe_put(struct vfe_device *vfe);

/*
 * vfe_twin_get - Borrow the other full VFE and its CSID if the picture needs it
 * @line: VFE PIX line about to stream
 *
 * Return 0, also if one VFE is enough, or a negative error code
 */
int vfe_twin_get(struct vfe_line *line);

/* The CSID's own hold on a borrowed VFE: the two streams stop in either order */
void vfe_twin_hold(struct vfe_device *vfe);
void vfe_twin_put(struct vfe_device *vfe);

/*
 * vfe_is_lite - Return if VFE is VFE lite.
 * @vfe: VFE Device
 *
 * Some VFE lites have a different register layout.
 *
 * Return whether VFE is VFE lite
 */
bool vfe_is_lite(struct vfe_device *vfe);

/*
 * vfe_line_is_pix - Return if a line drives the hardware pixel pipeline
 * @line: VFE line
 *
 * Only true for the PIX line of a VFE with has_pix while the experimental
 * titan170_pix module parameter is set.
 */
bool vfe_line_is_pix(struct vfe_line *line);

/*
 * vfe_hw_version - Process write master done interrupt
 * @vfe: VFE Device
 *
 * Return vfe hw version
 */
u32 vfe_hw_version(struct vfe_device *vfe);
/*
 * vfe_enable - Enable streaming on VFE line
 * @line: VFE line
 *
 * Return 0 on success or a negative error code otherwise
 */
int vfe_enable_v2(struct vfe_line *line);

/*
 * vfe_buf_done - Process write master done interrupt
 * @vfe: VFE Device
 * @wm: Write master id
 */
void vfe_buf_done(struct vfe_device *vfe, int wm);

/*
 * vfe_get_output_v2 - Get vfe output line
 * line: VFE line
 *
 * Return 0 on success or a negative error code otherwise
 */
int vfe_get_output_v2(struct vfe_line *line);

/*
 * vfe_enable_output_v2 - Enable vfe output line
 * line: VFE line
 *
 * Return 0 on success or a negative error code otherwise
 */
int vfe_enable_output_v2(struct vfe_line *line);

/*
 * vfe_queue_buffer_v2 - Add empty buffer
 * @vid: Video device structure
 * @buf: Buffer to be enqueued
 *
 * Add an empty buffer - depending on the current number of buffers it will be
 * put in pending buffer queue or directly given to the hardware to be filled.
 *
 * Return 0 on success or a negative error code otherwise
 */
int vfe_queue_buffer_v2(struct camss_video *vid,
			struct camss_buffer *buf);

#endif /* QC_MSM_CAMSS_VFE_H */
