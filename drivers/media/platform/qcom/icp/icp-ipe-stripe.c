// SPDX-License-Identifier: GPL-2.0-only
/*
 * SM7150 IPE striping for one unscaled, first-frame linear NV12 pass.
 *
 * These are firmware structures, not a userspace interface. The layout comes
 * from the Pixel firmware's DWARF and its consumers. Geometry and module
 * defaults are checked against execution of the original Pixel host routine.
 * A CCM-only enable has been checked not to change this stripe profile; its
 * register program is constructed separately. Other IQ modules, scaling,
 * temporal references or more passes require their own generator contract.
 */
#include <linux/build_bug.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/slab.h>
#include <linux/string.h>

#include <asm/byteorder.h>

#include "icp-ipe-stripe.h"

#define IPE_STRIPE_MAX_FETCH	336
#define IPE_STRIPE_FETCH_MARGIN	4
#define IPE_STRIPE_ANR_MARGIN	12
#define IPE_STRIPE_ANR_BYPASS_MARGIN	6
#define IPE_STRIPE_LTM_MARGIN	2
#define IPE_STRIPE_CAC_MARGIN	6
#define IPE_STRIPE_TF_MARGIN	6
#define IPE_STRIPE_TF_NO_GHOST_MARGIN	2
#define IPE_STRIPE_ALLOC_UNIT	200
#define IPE_STRIPE_ALLOC_EXTRA	8
#define IPE_STRIPE_ALLOC_BYTES	632
#define IPE_CDM_FIXED_BYTES	12608
#define IPE_CDM_STRIPE_BYTES	12064

struct ipe_range {
	__le16 first;
	__le16 last;
};

struct ipe_chroma_up {
	__le16 enable;
	__le16 output_last;
	__le16 index_offset;
	__le16 rounding;
	__le32 phase;
};

struct ipe_ltm_ip {
	__le16 cell_size;
	__le16 inverse_cell_size;
	__le16 initial_cell;
	__le16 initial_distance;
	__le16 initial_phase;
	__le16 padding;
};

struct ipe_anr_axis {
	__le16 face_offset;
	struct ipe_range input_crop;
	struct ipe_range output_crop;
	__le16 lnr_start;
	__le32 log_start;
};

struct ipe_mnds_axis {
	__le32 initial_phase;
	__le32 phase_step;
	__le16 enable;
	__le16 input_length;
	__le16 output_length;
	__le16 pixel_offset;
	__le16 interpolation;
	__le16 rounding_vertical;
	__le16 rounding_horizontal;
	__le16 padding0;
	__le32 drop_first;
	__le16 dummy;
	__le16 padding1;
};

struct ipe_axis {
	u8 disabled_upscaler[32];
	struct ipe_chroma_up chroma;
	u8 disabled_ltm_dc[40];
	struct ipe_ltm_ip ltm;
	struct ipe_anr_axis anr;
	struct ipe_range tf_image;
	struct ipe_range tf_motion;
	struct ipe_range tf_indications;
	struct ipe_mnds_axis mnds[2][2];
	struct ipe_range crop[17];
};

struct ipe_zoom {
	__le16 x;
	__le16 y;
	__le16 width;
	__le16 height;
	__le16 enable;
};

struct ipe_pass {
	struct ipe_axis vertical;
	struct ipe_zoom zoom[3];
	struct ipe_range lines[11];
	__le16 ltm_dc_enable;
	__le16 ltm_ip_enable;
	__le16 tf_work_start;
	u8 upscaler_enable;
	u8 padding0[3];
	__le32 formats_backward;
	__le16 num_stripes;
	__le16 padding1;
	__le32 stripes_forward;
};

struct ipe_window {
	__le32 full_width;
	__le32 full_height;
	__le32 left;
	__le32 top;
	__le32 width;
	__le32 height;
};

struct ipe_zoom_config {
	u8 enable[2];
	u8 padding[2];
	__le32 alignment[2];
	__le32 ica_phase_x[2];
	__le32 ica_phase_y[2];
	struct ipe_window window[2];
	struct ipe_window window_q16[2][4];
	struct ipe_window output_crop[2][2];
};

struct ipe_mnds_config {
	u8 enable;
	u8 padding[3];
	__le32 phase_step_h;
	__le32 phase_step_v;
	__le32 interpolation_h;
	__le32 interpolation_v;
};

struct ipe_isp_config {
	struct ipe_zoom_config zoom;
	__le32 tf_input_enable;
	__le32 tf_output_enable;
	u8 disabled_temporal_filter[12];
	u8 disabled_temporal_refine[145];
	u8 padding[3];
	u8 disabled_upscaler[28];
	struct ipe_mnds_config mnds[2];
};

struct ipe_striping_header {
	u8 recalculate;
	u8 padding;
	__le16 formats[7];
	__le16 num_stripes;
	__le16 stripe_capacity;
	__le32 num_passes;
	struct ipe_pass pass[4];
	__le32 work_pixels;
	struct ipe_isp_config isp;
};

struct ipe_anr {
	struct ipe_anr_axis x;
	struct ipe_anr_axis y;
	__le32 cylpf_seed;
	__le32 dcus_seed;
	__le32 log_y_start;
	__le16 pdi_phase;
	struct ipe_range pdi_crop;
	__le16 padding;
	__le32 pdi_fetch_enable;
};

struct ipe_tf {
	__le32 input_enable;
	__le32 indications_enable;
	__le16 refinement_enable;
	__le16 refinement_start_x;
	__le16 refinement_blocks_x;
	__le16 refinement_start_index;
	__le32 prng_seed;
	__le32 lnr_start_h;
	__le32 lnr_start_v;
	__le32 crop_enable[3];
	__le32 erode_input_left;
	__le32 erode_input_right;
	struct ipe_range indications_output_h;
	struct ipe_range indications_output_v;
	__le32 indications_input_left;
	__le32 indications_input_right;
	struct ipe_range erode_output_v;
	struct ipe_range dilate_output_v;
	__le32 reference_range;
};

struct ipe_radial {
	__le16 x;
	__le16 y;
	__le32 radius_squared;
	__le16 shift;
	__le16 scale;
};

struct ipe_lenr {
	__le16 upscaler_crop[4];
	struct ipe_radial radial[3];
	__le16 face_x;
	__le16 face_y;
	__le16 boundary_distance_left;
	__le16 output_width;
	__le16 boundary_align_right;
	__le16 post_crop_enable;
	struct ipe_range post_crop_h;
	struct ipe_range post_crop_v;
};

struct ipe_asf {
	__le16 face_x;
	__le16 face_y;
	__le16 radial_shift;
	__le16 radial_scale;
	__le32 radius_squared;
	__le16 center_x;
	__le16 center_y;
};

struct ipe_hnr {
	struct ipe_radial radial;
	__le16 face_x;
	__le16 face_y;
};

struct ipe_stripe {
	struct ipe_range pixels[11];
	u8 edge[2][2];
	struct ipe_axis horizontal;
	struct ipe_anr anr;
	struct ipe_tf tf;
	struct ipe_lenr lenr;
	__le32 grain_seed;
	struct ipe_asf asf;
	struct ipe_hnr hnr;
	__le32 work_pixels;
	__le32 ltm_downscale;
	__le16 tf_work_start;
	u8 enable[17];
	u8 padding;
};

struct ipe_striping {
	struct ipe_striping_header header;
	__le32 padding;
	struct ipe_stripe stripes[];
};

static_assert(sizeof(struct ipe_axis) == 320);
static_assert(sizeof(struct ipe_pass) == 416);
static_assert(offsetof(struct ipe_pass, formats_backward) == 404);
static_assert(offsetof(struct ipe_pass, stripes_forward) == 412);
static_assert(sizeof(struct ipe_isp_config) == 600);
static_assert(sizeof(struct ipe_striping_header) == 2292);
static_assert(offsetof(struct ipe_striping_header, pass) == 24);
static_assert(offsetof(struct ipe_striping_header, work_pixels) == 1688);
static_assert(offsetof(struct ipe_striping, stripes) == 2296);
static_assert(sizeof(struct ipe_stripe) == 628);
static_assert(offsetof(struct ipe_stripe, horizontal) == 48);
static_assert(offsetof(struct ipe_stripe, tf) == 424);
static_assert(offsetof(struct ipe_stripe, asf) == 568);
static_assert(offsetof(struct ipe_stripe, enable) == 610);

struct ipe_stripe_profile {
	u16 width;
	u16 height;
	u16 cell_x;
	u16 cell_y;
	u16 radial_shift;
	u16 asf_scale;
	u16 hnr_scale;
	bool ltm_ip;	/* the original routine leaves the LTM image processing off at this size */
};

/*
 * Qualified against the original host routine, including every defined field.
 * The small profile is an offline oracle fixture. Radial normalization and LTM
 * cell selection are deliberately not extrapolated to unqualified geometries.
 *
 * The SM7125 sizes follow the same rules: LTM cells are width / 12 and height / 9
 * rounded up, and the radial shift is the smallest one giving a scale of at least
 * 32, where scale = (2^18 << shift) / (half width^2 + half height^2). The values
 * for 1440x1080 and 4624x3468 match the striping in SM7125 stock captures;
 * 1280x960 has no stock striping and is derived from the rules only.
 */
static const struct ipe_stripe_profile ipe_profiles[] = {
	{ 128, 96, 27, 27, 0, 40, 43, false },
	{ 1280, 960, 107, 107, 7, 52, 52, true },
	{ 1440, 1080, 120, 120, 7, 41, 41, true },
	{ 1920, 1080, 160, 120, 8, 55, 55, true },
	{ 2016, 1136, 168, 127, 8, 50, 50, true },
	{ 2016, 1512, 168, 168, 8, 42, 42, true },
	{ 2400, 1352, 200, 151, 8, 35, 35, true },
	{ 3264, 2448, 272, 272, 9, 32, 32, true },
	{ 3840, 2160, 320, 240, 10, 55, 55, true },
	{ 4032, 2272, 336, 253, 10, 50, 50, true },
	{ 4032, 3024, 336, 336, 10, 42, 42, true },
	{ 4624, 3468, 386, 386, 10, 32, 32, true },
};

static const struct ipe_stripe_profile *ipe_profile_find(u32 width, u32 height)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ipe_profiles); i++)
		if (width == ipe_profiles[i].width && height == ipe_profiles[i].height)
			return &ipe_profiles[i];
	return NULL;
}

bool icp_ipe_stripe_ltm_ip(u32 width, u32 height)
{
	const struct ipe_stripe_profile *profile = ipe_profile_find(width, height);

	return profile && profile->ltm_ip;
}

static void ipe_range_set(struct ipe_range *range, int first, int last)
{
	range->first = cpu_to_le16(first);
	range->last = cpu_to_le16(last);
}

static void ipe_window_set(struct ipe_window *window, u32 width, u32 height)
{
	window->full_width = cpu_to_le32(width);
	window->full_height = cpu_to_le32(height);
	window->width = cpu_to_le32(width);
	window->height = cpu_to_le32(height);
}

/*
 * Length/start refer to the output interval, not its overlapping fetch. ASF
 * widens the chroma, LTM and ANR view of the output interval by the fetch
 * margin it adds (ext_start, ext_length); the MNDS and crop lengths stay.
 * The ASF contrast module also widens the MNDS and late crops by one pixel
 * toward each neighbouring stripe (left, right).
 */
static void ipe_axis_set(struct ipe_axis *axis, u32 length, u32 fetch_length,
			 u32 start, u32 fetch_start, u32 ext_start, u32 ext_length,
			 u32 cell, bool vertical, bool contrast, bool left, bool right)
{
	unsigned int i;
	u32 inverse = 65536 / cell;
	u32 distance = ext_start % cell;

	axis->chroma.enable = cpu_to_le16(1);
	axis->chroma.output_last = cpu_to_le16(ext_length - 1);
	axis->chroma.index_offset = cpu_to_le16(start ? 1 : -1);
	axis->chroma.rounding = cpu_to_le16(vertical ? 2 : 1);
	axis->chroma.phase = cpu_to_le32(0x180000);
	axis->ltm.cell_size = cpu_to_le16(cell);
	axis->ltm.inverse_cell_size = cpu_to_le16(inverse);
	axis->ltm.initial_cell = cpu_to_le16(ext_start / cell);
	axis->ltm.initial_distance = cpu_to_le16(distance);
	axis->ltm.initial_phase = cpu_to_le16(distance * inverse);
	axis->anr.face_offset = cpu_to_le16(ext_start);
	axis->anr.lnr_start = cpu_to_le16(fetch_start);
	ipe_range_set(&axis->tf_image, 0, fetch_length - 1);
	for (i = 0; i < 4; i++) {
		struct ipe_mnds_axis *mnds = &axis->mnds[i / 2][i % 2];

		mnds->phase_step = cpu_to_le32(i == 3 ? 0x400000 : 0x200000);
		mnds->enable = cpu_to_le16(i == 3);
		mnds->input_length = cpu_to_le16(length);
		mnds->output_length = cpu_to_le16(i == 3 ? length / 2 : length);
		mnds->interpolation = cpu_to_le16(3);
	}
	for (i = 6; i < ARRAY_SIZE(axis->crop); i++) {
		u32 size = length;

		if (i == 13 || i == 15 || (vertical && i == 7))
			size /= 2;
		ipe_range_set(&axis->crop[i], 0, size - 1);
	}
	if (!vertical) {
		ipe_range_set(&axis->crop[6], ext_start - fetch_start,
			      ext_start - fetch_start + ext_length - 1);
	}
	if (contrast) {
		u32 span = length + left + right;
		u32 both = 2 * (left && right);

		for (i = 0; i < 2; i++) {
			axis->mnds[0][i].input_length = cpu_to_le16(span);
			axis->mnds[0][i].output_length = cpu_to_le16(span);
		}
		ipe_range_set(&axis->crop[8], 0, span - 1);
		ipe_range_set(&axis->crop[9], 0, span - 1);
		ipe_range_set(&axis->crop[10], left, left + length - 1);
		ipe_range_set(&axis->crop[11], left, left + length - 1);
		ipe_range_set(&axis->crop[12], 0, length + both - 1);
		ipe_range_set(&axis->crop[13], 0, (length + both) / 2 - 1);
		ipe_range_set(&axis->crop[16], 0, span - 1);
	}
}

/*
 * The fetch margin grows with the filter reach of the enabled ASF layers
 * (measured with the original routine): layer 1 8, layer 2 10, contrast 12
 * pixels, plus 4 for edge alignment and 12 for the ANR full pass. The Chroma gradient, skin, radial and
 * face stages do not change the stripes.
 */
static u32 ipe_stripe_margin(u32 asf)
{
	u32 margin = IPE_STRIPE_FETCH_MARGIN;

	if (asf & ICP_IPE_STRIPE_ASF_LAYER1)
		margin = max(margin, 8U);
	if (asf & ICP_IPE_STRIPE_ASF_LAYER2)
		margin = max(margin, 10U);
	if (asf & ICP_IPE_STRIPE_ASF_CONTRAST)
		margin = max(margin, 12U);
	if (asf & ICP_IPE_STRIPE_ASF_EDGE_ALIGN)
		margin += 4;
	if (asf & ICP_IPE_STRIPE_LTM)
		margin += IPE_STRIPE_LTM_MARGIN;
	if (asf & ICP_IPE_STRIPE_CAC)
		margin += IPE_STRIPE_CAC_MARGIN;
	return margin;
}

static u32 ipe_stripe_anr_margin(u32 flags)
{
	if (!(flags & ICP_IPE_STRIPE_ANR))
		return 0;
	return flags & ICP_IPE_STRIPE_ANR_BYPASS ? IPE_STRIPE_ANR_BYPASS_MARGIN :
						   IPE_STRIPE_ANR_MARGIN;
}

/*
 * The ANR random generator is multiplicative, 30 bits, one step per half size
 * pixel. Every stripe starts where its neighbour would be at that column
 * (multiplier solved from the output of the original routine).
 */
static u32 ipe_stripe_anr_seed(u32 seed, u32 steps)
{
	u32 m;

	for (m = 0x2e523085; steps; steps >>= 1, m *= m)
		if (steps & 1)
			seed *= m;
	return seed & GENMASK(29, 0);
}

static void ipe_stripe_set(struct ipe_stripe *stripe,
			   const struct ipe_stripe_profile *profile,
			   const struct icp_ipe_stripe_params *params, u32 margin,
			   u32 start, u32 end)
{
	u32 asf = params->flags;
	u32 tf_margin = asf & ICP_IPE_STRIPE_TF ?
			((asf & ICP_IPE_STRIPE_TF_GHOST_DISABLE) ?
			 IPE_STRIPE_TF_NO_GHOST_MARGIN : IPE_STRIPE_TF_MARGIN) : 0;
	/* Only the stages before the correction see its margin: TF and ANR. */
	u32 cac = asf & ICP_IPE_STRIPE_CAC ? IPE_STRIPE_CAC_MARGIN : 0;
	u32 tf_crop = margin - tf_margin;
	/* The ANR full pass widens only the fetch and its own start; every other view keeps the ASF margin. */
	u32 anr = ipe_stripe_anr_margin(asf);
	u32 anr_start = start > margin + anr ? start - margin - anr : 0;
	u32 anr_end = min(profile->width, end + margin + anr);
	u32 width = profile->width;
	u32 height = profile->height;
	u32 fetch_start = start > margin ? start - margin : 0;
	u32 fetch_end = min(width, end + margin);
	u32 fetch_length = fetch_end - fetch_start;
	u32 base_margin = margin - tf_margin;
	u32 base_fetch_start = start > base_margin ? start - base_margin : 0;
	u32 base_fetch_end = min(width, end + base_margin);
	u32 extra = base_margin - cac - IPE_STRIPE_FETCH_MARGIN;
	u32 ext_start = start > extra ? start - extra : 0;
	u32 ext_end = min(width, end + extra);
	/* The ASF radial view does not see the LTM margin. */
	u32 asf_extra = extra - (asf & ICP_IPE_STRIPE_LTM ? IPE_STRIPE_LTM_MARGIN : 0);
	u32 asf_start = start > asf_extra ? start - asf_extra : 0;
	u32 tf_ext_start = ext_start > tf_margin ? ext_start - tf_margin : 0;
	u32 face_start = tf_ext_start > cac ? tf_ext_start - cac : 0;
	s32 x = (s32)asf_start - (s32)(width / 2);
	s32 y = -(s32)(height / 2);
	s32 hnr_x = (s32)base_fetch_start - (s32)(width / 2) + 2;
	s32 hnr_y = -(s32)(height / 2) + 2;
	unsigned int i;
	s32 lnr_x;

	ipe_range_set(&stripe->pixels[0], anr_start, anr_end - 1);
	ipe_range_set(&stripe->pixels[4], start, end - 1);
	stripe->edge[0][0] = !start;
	stripe->edge[0][1] = end == width;
	ipe_axis_set(&stripe->horizontal, end - start, base_fetch_end - base_fetch_start, start,
		     base_fetch_start, ext_start, ext_end - ext_start, profile->cell_x, false,
		     asf & ICP_IPE_STRIPE_ASF_CONTRAST, start, end < width);
	/* The correction trims its own margin in this crop. */
	ipe_range_set(&stripe->horizontal.crop[7], 0,
		      min(width, end + base_margin - cac) -
		      (start > base_margin - cac ? start - base_margin + cac : 0) - 1);
	stripe->horizontal.anr.face_offset = cpu_to_le16(face_start);
	if (asf & ICP_IPE_STRIPE_TF) {
		ipe_range_set(&stripe->pixels[1], fetch_start, fetch_end - 1);
		ipe_range_set(&stripe->pixels[7], start, end - 1);
		ipe_range_set(&stripe->pixels[8], start, end - 1);
		ipe_range_set(&stripe->horizontal.tf_image, 0, fetch_length - 1);
		stripe->horizontal.tf_motion = stripe->horizontal.tf_image;
		stripe->horizontal.anr.lnr_start = cpu_to_le16(fetch_start);
		ipe_range_set(&stripe->horizontal.crop[6], tf_ext_start - fetch_start,
			      tf_ext_start - fetch_start + ext_end - ext_start - 1);
		ipe_range_set(&stripe->horizontal.crop[0], start ? tf_crop : 0,
			      end - start - 1 + (start ? tf_crop : 0));
		stripe->horizontal.crop[1] = stripe->horizontal.crop[0];
		stripe->enable[0] = 1;
		stripe->enable[1] = 1;
	}
	if (anr) {
		stripe->horizontal.anr.face_offset =
			cpu_to_le16(face_start > anr ? face_start - anr : 0);
		stripe->horizontal.anr.lnr_start = cpu_to_le16(anr_start);
	}
	/*
	 * The first radius of the ANR lens noise reduction, in half size pixels.
	 * It runs in the last filter of the pass, whose own margin is that of
	 * the pass with the others bypassed.
	 */
	lnr_x = anr && anr_start ? anr_start + IPE_STRIPE_ANR_BYPASS_MARGIN : 0;
	stripe->horizontal.anr.log_start = cpu_to_le32(params->anr_lnr_start[0] +
						       lnr_x / 2 * params->anr_lnr_scale);
	stripe->anr.cylpf_seed = cpu_to_le32(ipe_stripe_anr_seed(params->anr_seed,
				anr_start ? (anr_start + IPE_STRIPE_ANR_MARGIN) / 2 : 0));
	stripe->anr.x = stripe->horizontal.anr;
	stripe->anr.y.log_start = cpu_to_le32(params->anr_lnr_start[1]);
	stripe->tf.refinement_start_x = cpu_to_le16(1);
	stripe->tf.refinement_blocks_x = cpu_to_le16(1);
	stripe->tf.refinement_start_index = cpu_to_le16(-1);
	stripe->tf.prng_seed = cpu_to_le32(1);
	ipe_range_set(&stripe->tf.indications_output_h, 0, -1);
	ipe_range_set(&stripe->tf.indications_output_v, 0, -1);
	stripe->tf.reference_range = cpu_to_le32(1);
	stripe->lenr.face_x = cpu_to_le16(base_fetch_start);
	stripe->lenr.boundary_distance_left = cpu_to_le16(start ? 16 : 0);
	stripe->lenr.output_width = cpu_to_le16(1);
	stripe->asf.face_x = cpu_to_le16(asf_start);
	stripe->asf.radial_shift = cpu_to_le16(profile->radial_shift);
	stripe->asf.radial_scale = cpu_to_le16(profile->asf_scale);
	stripe->asf.radius_squared = cpu_to_le32(x * x + y * y);
	stripe->asf.center_x = cpu_to_le16(x);
	stripe->asf.center_y = cpu_to_le16(y);
	stripe->hnr.radial.x = cpu_to_le16(hnr_x);
	stripe->hnr.radial.y = cpu_to_le16(hnr_y);
	stripe->hnr.radial.radius_squared = cpu_to_le32(hnr_x * hnr_x + hnr_y * hnr_y);
	stripe->hnr.radial.shift = cpu_to_le16(profile->radial_shift);
	stripe->hnr.radial.scale = cpu_to_le16(profile->hnr_scale);
	stripe->hnr.face_x = cpu_to_le16(base_fetch_start);
	stripe->work_pixels = cpu_to_le32((anr_end - anr_start) * height);
	stripe->tf_work_start = cpu_to_le16(fetch_start);
	if (asf & ICP_IPE_STRIPE_TF) {
		stripe->tf.lnr_start_h = cpu_to_le32(params->lnr_start[0] +
						       fetch_start * params->lnr_scale[0]);
		stripe->tf.lnr_start_v = cpu_to_le32(params->lnr_start[1]);
	}
	for (i = 6; i < 16; i++)
		stripe->enable[i] = 1;
}

int icp_ipe_stripe_generate_params(void *data, size_t capacity, u32 width, u32 height,
				   const struct icp_ipe_stripe_params *params,
				   struct icp_ipe_stripe_info *info)
{
	struct ipe_striping *striping = data;
	const struct ipe_stripe_profile *profile;
	struct ipe_striping_header *header;
	struct ipe_pass *pass;
	u32 count, maximum, margin, fetch_margin;
	unsigned int i, j;
	s64 lnr_end;

	if (!info || !params)
		return -EINVAL;
	memset(info, 0, sizeof(*info));
	profile = ipe_profile_find(width, height);
	if (!profile)
		return -EOPNOTSUPP;
	if (params->flags & ~ICP_IPE_STRIPE_MASK)
		return -EINVAL;
	/* The ANR radius is a field of 24 signed bits, along the whole line. */
	lnr_end = params->anr_lnr_start[0] + (s64)(width / 2) * params->anr_lnr_scale;
	if (params->anr_lnr_start[0] != sign_extend32(params->anr_lnr_start[0], 23) ||
	    params->anr_lnr_start[1] != sign_extend32(params->anr_lnr_start[1], 23) ||
	    lnr_end != sign_extend64(lnr_end, 23))
		return -ERANGE;
	margin = ipe_stripe_margin(params->flags);
	if (params->flags & ICP_IPE_STRIPE_TF)
		margin += params->flags & ICP_IPE_STRIPE_TF_GHOST_DISABLE ?
			  IPE_STRIPE_TF_NO_GHOST_MARGIN : IPE_STRIPE_TF_MARGIN;
	fetch_margin = margin + ipe_stripe_anr_margin(params->flags);
	count = DIV_ROUND_UP(width, IPE_STRIPE_MAX_FETCH - 2 * fetch_margin);
	maximum = DIV_ROUND_UP(width, IPE_STRIPE_ALLOC_UNIT) + IPE_STRIPE_ALLOC_EXTRA;
	info->stripes = count;
	info->bytes = offsetof(struct ipe_striping, stripes) + maximum * IPE_STRIPE_ALLOC_BYTES;
	info->used_bytes = offsetof(struct ipe_striping, stripes) + count * sizeof(struct ipe_stripe);
	info->cdm_bytes = IPE_CDM_FIXED_BYTES + maximum * IPE_CDM_STRIPE_BYTES;
	info->work_pixels = (width + 2 * fetch_margin * (count - 1)) * height;
	if (!data || capacity < info->bytes)
		return -ENOSPC;
	if (!IS_ALIGNED((unsigned long)data, __alignof__(*striping)))
		return -EINVAL;
	memset(data, 0, info->bytes);
	header = &striping->header;
	pass = &header->pass[0];
	header->recalculate = 1;
	header->formats[1] = cpu_to_le16(20);
	if (params->flags & ICP_IPE_STRIPE_TF) {
		header->formats[2] = cpu_to_le16(20);
		header->formats[6] = cpu_to_le16(20);
		header->isp.tf_input_enable = cpu_to_le32(1);
		header->isp.tf_output_enable = cpu_to_le32(
			params->flags & ICP_IPE_STRIPE_TF_GHOST_DISABLE ? 1 : 2);
	}
	header->num_stripes = cpu_to_le16(count);
	header->stripe_capacity = cpu_to_le16(maximum);
	header->num_passes = cpu_to_le32(1);
	header->work_pixels = cpu_to_le32(info->work_pixels);
	ipe_axis_set(&pass->vertical, height, height, 0, 0, 0, height,
		     profile->cell_y, true, false, false, false);
	pass->vertical.anr.log_start = cpu_to_le32(params->anr_lnr_start[1]);
	if (params->flags & ICP_IPE_STRIPE_TF) {
		pass->vertical.tf_motion = pass->vertical.tf_image;
		ipe_range_set(&pass->vertical.crop[0], 0, height - 1);
		ipe_range_set(&pass->vertical.crop[1], 0, height / 2 - 1);
		ipe_range_set(&pass->lines[1], 0, height - 1);
		ipe_range_set(&pass->lines[7], 0, height - 1);
		ipe_range_set(&pass->lines[8], 0, height - 1);
	}
	for (i = 0; i < 2; i++) {
		pass->zoom[i].width = cpu_to_le16(width);
		pass->zoom[i].height = cpu_to_le16(height);
		header->isp.zoom.alignment[i] = cpu_to_le32(8);
		ipe_window_set(&header->isp.zoom.window[i], width, height);
		ipe_window_set(&header->isp.zoom.output_crop[i][1], width, height);
		for (j = 0; j < 4; j++) {
			u32 divisor = 1U << (2 * j);
			u32 w = ALIGN(DIV_ROUND_UP(width, divisor), 2);
			u32 h = ALIGN(DIV_ROUND_UP(height, divisor), 2);

			ipe_window_set(&header->isp.zoom.window_q16[i][j], w << 16, h << 16);
		}
	}
	ipe_range_set(&pass->lines[0], 0, height - 1);
	ipe_range_set(&pass->lines[4], 0, height - 1);
	/* Unlike stripes_forward, this is subtracted from the pass address. */
	pass->formats_backward = cpu_to_le32(offsetof(struct ipe_striping_header, pass) -
					   offsetof(struct ipe_striping_header, formats));
	pass->ltm_ip_enable = cpu_to_le16(profile->ltm_ip &&
					    (params->flags & ICP_IPE_STRIPE_LTM));
	pass->num_stripes = cpu_to_le16(count);
	pass->stripes_forward = cpu_to_le32(offsetof(struct ipe_striping, stripes) -
					  offsetof(struct ipe_striping_header, pass));
	header->isp.mnds[1].phase_step_h = cpu_to_le32(0x200000);
	header->isp.mnds[1].phase_step_v = cpu_to_le32(0x200000);
	header->isp.mnds[1].interpolation_h = cpu_to_le32(3);
	header->isp.mnds[1].interpolation_v = cpu_to_le32(3);
	for (i = 0; i < count; i++) {
		u32 index = count - i - 1;
		u32 start = 2 * (width * index / (2 * count));
		u32 end = 2 * (width * (index + 1) / (2 * count));

		ipe_stripe_set(&striping->stripes[i], profile, params, margin, start, end);
	}
	return 0;
}

int icp_ipe_stripe_generate(void *data, size_t capacity, u32 width, u32 height,
			    u32 asf, struct icp_ipe_stripe_info *info)
{
	struct icp_ipe_stripe_params params = { .flags = asf };

	return icp_ipe_stripe_generate_params(data, capacity, width, height, &params, info);
}

int icp_ipe_stripe_validate_params(const void *data, size_t bytes, u32 width, u32 height,
				   const struct icp_ipe_stripe_params *params,
				   struct icp_ipe_stripe_info *info)
{
	struct icp_ipe_stripe_info expected;
	void *canonical;
	int ret;

	if (!info || !params)
		return -EINVAL;
	memset(info, 0, sizeof(*info));
	ret = icp_ipe_stripe_generate_params(NULL, 0, width, height, params, &expected);
	if (ret != -ENOSPC)
		return ret;
	if (!data || bytes != expected.bytes)
		return -EINVAL;
	canonical = kvzalloc(expected.bytes, GFP_KERNEL);
	if (!canonical)
		return -ENOMEM;
	ret = icp_ipe_stripe_generate_params(canonical, expected.bytes, width, height, params,
					     &expected);
	if (!ret && memcmp(data, canonical, expected.bytes))
		ret = -EINVAL;
	kvfree(canonical);
	if (!ret)
		*info = expected;
	return ret;
}

int icp_ipe_stripe_validate(const void *data, size_t bytes, u32 width, u32 height,
			    u32 asf, struct icp_ipe_stripe_info *info)
{
	struct icp_ipe_stripe_params params = { .flags = asf };

	return icp_ipe_stripe_validate_params(data, bytes, width, height, &params, info);
}

#if IS_ENABLED(CONFIG_VIDEO_QCOM_ICP_KUNIT_TEST)
#include "icp-ipe-stripe-test.c"
#endif
