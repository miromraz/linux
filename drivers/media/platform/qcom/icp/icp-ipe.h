/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef QCOM_ICP_IPE_H
#define QCOM_ICP_IPE_H

#include <linux/build_bug.h>
#include <linux/stddef.h>
#include <linux/types.h>

#define ICP_IPE_NUM_PORTS		14
#define ICP_IPE_NUM_PLANES		2
#define ICP_IPE_MAX_BATCH		16
#define ICP_IPE_INPUT_FULL		0
#define ICP_IPE_OUTPUT_DISPLAY		8
#define ICP_IPE_FORMAT_LINEAR_NV12	20
#define ICP_IPE_NUM_PROGRAM_ARRAYS	12
#define ICP_IPE_PROGRAM_GENERIC		20
#define ICP_IPE_PROGRAM_SKIP		255
#define ICP_IPE_IMAGE_IOVA		0x10c00000U
#define ICP_IPE_IMAGE_SIZE		0xa9c00000U

/* Host configuration. The initial subset is unscaled, linear NV12. */
struct icp_ipe_config {
	u32 width;
	u32 height;
	u32 stride;
};

/* Firmware returns these separately for each CONFIG_IO transaction. */
struct icp_ipe_requirements {
	u32 scratch_bytes;
	u32 cdm_bytes;
};

/*
 * Per-frame hardware coefficients in source matrix order. Coefficients are
 * signed 12-bit integers; offsets are signed 11-bit integers. The initial
 * supported subset requires q_factor = 0, where 512 is unity on 8-bit NV12.
 * With the colour transform modules disabled, the R, G and B channels are
 * Cr, Y and Cb (measured on the Pixel 4a, evidence/camera-ipe).
 * NULL selects bypass. No floating-point conversion or tuning
 * selection is performed by the driver.
 */
struct icp_ipe_ccm {
	s16 coefficient[3][3];
	s16 offset[3];
	u8 q_factor;
};

/* One fixed continuous-register command, separate from firmware CDM workspace. */
struct icp_ipe_ccm_program {
	__le32 header;
	__le32 register_offset;
	__le32 value[9];
};

struct icp_ipe_image_info {
	__le32 format;
	__le32 width;
	__le32 height;
	__le32 bayer_order;
	__le32 packing_alignment;
	__le32 yuv422_order;
	__le32 byte_swap;
	__le32 ubwc_version;
	__le32 ubwc_lossy;
	__le32 ubwc_bw_limit;
	__le32 ubwc_lossy_threshold[2];
	__le32 argb_alpha;
};

struct icp_ipe_plane_layout {
	__le32 stride;
	__le32 height;
};

struct icp_ipe_image_descriptor {
	struct icp_ipe_image_info info;
	struct icp_ipe_plane_layout plane[ICP_IPE_NUM_PLANES];
	struct icp_ipe_plane_layout metadata[ICP_IPE_NUM_PLANES];
};

struct icp_ipe_config_io_data {
	struct icp_ipe_image_descriptor image[ICP_IPE_NUM_PORTS];
	__le32 stabilization_margin[2];
	__le32 secure;
	__le32 max_upscale_q16;
	__le32 max_batch;
	__le32 mux_mode;
	__le32 topology;
};

/* Explicit padding preserves the firmware's naturally aligned u64 field. */
struct icp_ipe_config_io {
	struct icp_ipe_config_io_data data;
	__le32 padding;
	__le64 user_arg;
};

struct icp_ipe_image_address {
	__le32 plane[ICP_IPE_NUM_PLANES];
	__le32 metadata[ICP_IPE_NUM_PLANES];
};

struct icp_ipe_frame_set {
	struct icp_ipe_image_address image[ICP_IPE_NUM_PORTS];
	__le32 ica1_program_array;
	__le32 ica2_program_array;
};

struct icp_ipe_frame_data {
	__le32 striping;
	__le32 iq_settings;
	__le32 scratch;
	__le32 scratch_size;
	__le32 ubwc_stats;
	__le32 ubwc_stats_size;
	__le32 cdm;
	__le32 cdm_size;
	__le32 max_cores;
	__le32 target_completion_ns;
	__le32 program_array_base;
	__le32 pre_ltm_program_array;
	__le32 post_ltm_program_array;
	__le32 anr_program_array[4];
	__le32 tf_program_array[4];
	__le32 request_id;
	__le32 batch_count;
	struct icp_ipe_frame_set frame_set[ICP_IPE_MAX_BATCH];
};

struct icp_ipe_frame {
	struct icp_ipe_frame_data data;
	__le32 padding;
	__le64 user_arg;
};

struct icp_ipe_zoom_window {
	__le32 full_width;
	__le32 full_height;
	__le32 left;
	__le32 top;
	__le32 width;
	__le32 height;
};

struct icp_ipe_ica_settings {
	struct icp_ipe_zoom_window zoom;
	struct icp_ipe_zoom_window ife_zoom;
	__le32 y_interpolation;
	__le32 invalid_pixel_interpolation;
	__le32 invalid_pixel_y;
	__le32 invalid_pixel_cb;
	__le32 invalid_pixel_cr;
	__le32 output_alignment;
	__le32 interpolation_coefficients[3][8];
	__le32 shift_x_q16;
	__le32 shift_y_q16;
	__le32 grid_enable;
	__le32 perspective_enable;
	__le32 perspective_m;
	__le32 perspective_n;
};

struct icp_ipe_clamp_settings {
	__le32 luma_min;
	__le32 luma_max;
	__le32 chroma_min;
	__le32 chroma_max;
};

/*
 * Exact IpeIQSettings layout. Optional CCM has its own typed host program.
 * Other disabled module payloads are zero, never imported tuning or register
 * streams; enabling those modules needs their own typed settings.
 */
struct icp_ipe_iq_settings {
	struct icp_ipe_ica_settings ica[2];
	__le32 disabled_anr[4][14];
	__le32 disabled_tf[4][86];
	__le32 tf_rounding[2];
	__le32 disabled_ds4[20];
	__le32 disabled_cac[3];
	__le32 chroma_upscaler[2];
	__le32 disabled_color_transform;
	__le32 disabled_ltm[23];
	__le32 color_correct_enable;
	__le32 disabled_gamma;
	__le32 disabled_lut2d;
	__le32 disabled_chroma_enhancement;
	__le32 disabled_chroma_suppression;
	__le32 disabled_skin_enhancement;
	__le32 disabled_asf[13];
	__le32 disabled_upscaler[24];
	__le32 disabled_upscaler_lite[5];
	__le32 disabled_grain[7];
	__le32 video_scaler[2];
	__le32 display_scaler[2];
	__le32 video_rounding[2];
	__le32 display_rounding[2];
	struct icp_ipe_clamp_settings video_clamp;
	struct icp_ipe_clamp_settings display_clamp;
	__le32 disabled_refinement[28];
};

struct icp_ipe_program {
	__le64 base_length;
	__le32 type;
	__le32 uid;
	__le32 single_register;
	__le32 allocated_internally;
};

struct icp_ipe_program_array {
	__le32 allocator;
	__le32 count;
	struct icp_ipe_program program;
};

/* Full descriptor extents; the stock overlapping block layout is not used. */
struct icp_ipe_frame_package {
	struct icp_ipe_frame frame;
	struct icp_ipe_program_array array[ICP_IPE_NUM_PROGRAM_ARRAYS];
};

/*
 * Borrowed mappings. The session keeps every mapping alive until completion
 * or confirmed hardware quiescence. Size is the owned extent, not an IOVA
 * inferred from another device's DMA mapping.
 */
struct icp_ipe_buffer {
	void *vaddr;
	u64 iova;
	size_t size;
};

struct icp_ipe_frame_buffers {
	struct icp_ipe_buffer package;
	struct icp_ipe_buffer iq;
	struct icp_ipe_buffer stripes;
	struct icp_ipe_buffer scratch;
	struct icp_ipe_buffer cdm;
	struct icp_ipe_buffer ccm_program;
	struct icp_ipe_buffer input[ICP_IPE_NUM_PLANES];
	struct icp_ipe_buffer output[ICP_IPE_NUM_PLANES];
};

static_assert(sizeof(struct icp_ipe_image_info) == 52);
static_assert(sizeof(struct icp_ipe_plane_layout) == 8);
static_assert(sizeof(struct icp_ipe_image_descriptor) == 84);
static_assert(offsetof(struct icp_ipe_image_descriptor, plane) == 52);
static_assert(offsetof(struct icp_ipe_image_descriptor, metadata) == 68);
static_assert(sizeof(struct icp_ipe_config_io_data) == 1204);
static_assert(offsetof(struct icp_ipe_config_io_data, max_batch) == 1192);
static_assert(sizeof(struct icp_ipe_config_io) == 1216);
static_assert(offsetof(struct icp_ipe_config_io, user_arg) == 1208);
static_assert(sizeof(struct icp_ipe_frame_set) == 232);
static_assert(offsetof(struct icp_ipe_frame_set, ica1_program_array) == 224);
static_assert(sizeof(struct icp_ipe_frame_data) == 3804);
static_assert(offsetof(struct icp_ipe_frame_data, program_array_base) == 40);
static_assert(offsetof(struct icp_ipe_frame_data, request_id) == 84);
static_assert(offsetof(struct icp_ipe_frame_data, frame_set) == 92);
static_assert(sizeof(struct icp_ipe_frame) == 3816);
static_assert(offsetof(struct icp_ipe_frame, user_arg) == 3808);
static_assert(sizeof(struct icp_ipe_zoom_window) == 24);
static_assert(sizeof(struct icp_ipe_ica_settings) == 192);
static_assert(offsetof(struct icp_ipe_ica_settings, grid_enable) == 176);
static_assert(sizeof(struct icp_ipe_iq_settings) == 2584);
static_assert(offsetof(struct icp_ipe_iq_settings, color_correct_enable) == 2188);
static_assert(sizeof(struct icp_ipe_ccm_program) == 44);
static_assert(offsetof(struct icp_ipe_iq_settings, disabled_anr) == 384);
static_assert(offsetof(struct icp_ipe_iq_settings, disabled_tf) == 608);
static_assert(offsetof(struct icp_ipe_iq_settings, video_clamp) == 2440);
static_assert(offsetof(struct icp_ipe_iq_settings, display_clamp) == 2456);
static_assert(sizeof(struct icp_ipe_program) == 24);
static_assert(sizeof(struct icp_ipe_program_array) == 32);
static_assert(offsetof(struct icp_ipe_program_array, program) == 8);
static_assert(sizeof(struct icp_ipe_frame_package) == 4200);
static_assert(offsetof(struct icp_ipe_frame_package, array) == 3816);

int icp_ipe_config_build(struct icp_ipe_config_io *dst,
			 const struct icp_ipe_config *config, u64 user_arg);
int icp_ipe_ccm_validate(const struct icp_ipe_ccm *ccm);
int icp_ipe_frame_build(const struct icp_ipe_config *config,
			const struct icp_ipe_requirements *requirements,
			const struct icp_ipe_frame_buffers *buffers,
			const struct icp_ipe_ccm *ccm,
			u32 request_id, u64 user_arg);
int icp_ipe_frame_validate(const struct icp_ipe_config *config,
			   const struct icp_ipe_requirements *requirements,
			   const struct icp_ipe_frame_buffers *buffers,
			   const struct icp_ipe_ccm *ccm);

#endif
