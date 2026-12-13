// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6797 DIP (ISP pass 2) tile (TDR) table generator
 *
 * The DIP processes a frame as a row of vertical stripes ("tiles") no wider
 * than its 768-pixel line buffers. Before each tile the CQ loads a short
 * register table (TDR) with that tile's DMA windows, module crop offsets
 * and edge flags. This file computes the tiles and packs the table for one
 * fixed processing chain:
 *
 *   IMGI (bayer) -> UNP -> [DBS2 RMG2 BNR2 RMM2 LSC2] -> PGN -> UDM -> G2G
 *     -> GGM -> G2C -> C42 -> NBC -> PCA -> SEEE -> NBC2
 *     -> IMG3O, or -> CRZ -> IMG2O
 *
 * The tiling rules are those of MediaTek's tile core (the backward pass
 * from the output DMA to IMGI with each module's tile loss, alignment and
 * line buffer width, then the forward pass that settles what each module
 * really produces); every value has been checked against the camera HAL's
 * own tile calculator for these chains. Configurations outside them are
 * rejected rather than guessed.
 *
 * Tile core rules: Copyright (c) 2021 MediaTek Inc.
 */

#include <linux/bits.h>
#include <linux/build_bug.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/stddef.h>
#include <linux/string.h>
#include "mt6797-dip-tile.h"

static_assert(sizeof(struct mt6797_dip_tile_cfg) == 0x480);

#define TW		MT6797_DIP_TILE_MAX_WIDTH

#define EDGE_L		BIT(0)
#define EDGE_R		BIT(1)
#define EDGE_TB		(BIT(2) | BIT(3))

#define T_LOSS		BIT(0)
#define T_CROP		BIT(3)

/* Function nodes in hardware order; the two output branches follow CDRZ */
enum {
	N_IMGI, N_UNP, N_DBS2, N_RMG2, N_BNR2, N_RMM2, N_LSC2, N_PGN, N_UDM,
	N_G2G, N_LCE, N_GGM, N_G2C, N_C42, N_NBC, N_MIX1, N_PCA, N_MIX2,
	N_SEEE, N_NBC2, N_MIX3, N_CDRZ,
	N_NR3D, N_CRSP_IN, N_CRSP, N_PLNW1, N_IMG3O,
	N_PLNW2, N_IMG2O,
	N_NUM
};

/* Properties of an enabled node: x alignment in/out, line buffer, type */
struct dt_prop {
	u8 in_cx, out_cx, type;
	s16 in_w, out_w;
};

static const struct dt_prop dt_props[N_NUM] = {
	[N_IMGI]	= { 2, 2, 0, 0, TW },
	[N_UNP]		= { 2, 2, 0, TW, TW },
	[N_DBS2]	= { 2, 2, T_LOSS | T_CROP, TW, TW },
	[N_RMG2]	= { 2, 2, T_LOSS | T_CROP, TW, TW },
	[N_BNR2]	= { 2, 2, T_LOSS | T_CROP, TW, TW },
	[N_RMM2]	= { 2, 2, T_LOSS | T_CROP, TW, TW },
	[N_LSC2]	= { 2, 2, 0, TW, TW },
	[N_PGN]		= { 2, 2, 0, TW, TW },
	[N_UDM]		= { 2, 2, T_LOSS | T_CROP, TW, TW },
	[N_G2G]		= { 2, 2, 0, TW, 0 },
	[N_GGM]		= { 2, 2, 0, 0, 0 },
	[N_G2C]		= { 2, 2, 0, 0, 0 },
	[N_C42]		= { 2, 2, T_LOSS | T_CROP, 0, TW },
	[N_NBC]		= { 2, 2, T_LOSS | T_CROP, TW, TW },
	[N_PCA]		= { 2, 2, T_LOSS | T_CROP, TW, TW },
	[N_SEEE]	= { 2, 2, T_LOSS | T_CROP, TW, TW },
	[N_NBC2]	= { 2, 2, T_LOSS | T_CROP, TW, TW },
	[N_LCE]		= { 1, 1, T_LOSS | T_CROP, 0, 0 },
	[N_CDRZ]	= { 2, 2, T_CROP, TW, TW },
	[N_NR3D]	= { 1, 1, T_LOSS | T_CROP, 0, 0 },
	[N_CRSP_IN]	= { 1, 1, T_CROP, 0, 0 },
	[N_CRSP]	= { 1, 1, T_CROP, 0, 0 },
	[N_IMG3O]	= { 2, 2, T_CROP, TW, TW },
	[N_IMG2O]	= { 2, 2, T_CROP, TW, TW },
};

struct dt_node {
	s16 in_xs, in_xe, out_xs, out_xe;
	s16 in_w, out_w;
	s16 max_last_in_xe;
	u8 in_cx, out_cx, l, r;
	u8 type:4, edge:4;
	bool en:1, h_end:1, crop_h_end:1, max_h_edge:1;
};

struct dt_ctx {
	const struct mt6797_dip_tile_cfg *cfg;
	struct dt_node n[N_NUM];
	u8 path[N_NUM];
	u8 npath;
	u8 sink;
	s16 w, h, ow, oh;
	s16 sink_last_xe, sink_bwd_xs, sink_bwd_xe, sink_bias;
	s16 crz_bwd_xs, crz_bwd_xe;
	s32 crz_lo, crz_ls, crz_co, crz_cs;
	unsigned int tile;
};

static inline s32 dt_full_in(const struct dt_ctx *c, int id)
{
	return id > N_CDRZ ? c->ow : c->w;
}

static inline s32 dt_full_out(const struct dt_ctx *c, int id)
{
	return id >= N_CDRZ ? c->ow : c->w;
}

/* Round xe + 1 down to a multiple of a */
static inline s32 dt_down(s32 xe, s32 a)
{
	return a > 1 ? xe - (xe + 1) % a : xe;
}

/* Widen the input window outwards to the input alignment */
static void dt_align(struct dt_node *f)
{
	s32 cx = f->in_cx;

	if (cx > 1) {
		f->in_xs -= f->in_xs % cx;
		if ((f->in_xe + 1) % cx)
			f->in_xe += cx - (f->in_xe + 1) % cx;
	}
}

static void dt_back_pre(struct dt_node *f, s32 full_in, s32 full_out)
{
	if (f->out_xe + 1 >= full_out) {
		f->edge |= EDGE_R;
		f->out_xe = full_out - 1;
	} else {
		f->edge &= ~EDGE_R;
	}
	if (f->out_xs <= 0) {
		f->edge |= EDGE_L;
		f->out_xs = 0;
	} else {
		f->edge &= ~EDGE_L;
	}
	f->in_xs = (f->edge & EDGE_L) ? f->out_xs : f->out_xs - f->l;
	f->in_xe = (f->edge & EDGE_R) ? f->out_xe : f->out_xe + f->r;
	f->in_xs = max(f->in_xs, 0);
	f->in_xe = min_t(s32, f->in_xe, full_in - 1);
	dt_align(f);
}

/* tile_min_xsize_back(): widen the input to n pixels, moving left at the end */
static void dt_min_width(struct dt_node *f, s32 n, s32 full_in)
{
	s32 cx = f->in_cx, lim = full_in - 1;

	if (f->in_xe + 1 < f->in_xs + n) {
		f->in_xe = f->in_xs + n - 1;
		if (lim < f->in_xs + n) {
			if (lim + 1 < full_in || f->max_h_edge) {
				f->in_xs = lim + 1 - n;
				f->in_xe = lim;
			} else {
				f->in_xs = lim + 1 - n - cx;
				f->in_xe = lim - cx;
			}
		}
	}
	dt_align(f);
}

static inline s16 dt_cap(s32 w, s32 o)
{
	if (w && o)
		return min(w, o);
	return o ? o : w;
}

/*
 * Widest input of a node (0: unlimited), for a middle tile and for the
 * first and the last one. The backward pass hands it from a node to the
 * one before as the widest output.
 */
struct dt_lim {
	s32 max, str, end;
};

static void dt_back_post(struct dt_ctx *c, struct dt_node *f, s32 full_in,
			 s32 full_out, struct dt_lim *lim)
{
	bool crop = f->type & T_CROP, loss = f->type & T_LOSS;
	s32 cx = f->in_cx;
	struct dt_lim o = *lim;

	if (f->en && (!crop || loss)) {
		lim->max = dt_cap(f->in_w, o.max ? o.max + f->l + f->r : 0);
		lim->str = dt_cap(f->in_w, o.str ? o.str + f->r : 0);
		lim->end = dt_cap(f->in_w, o.end ? o.end + f->l : 0);
		if (o.str && o.str < full_out && lim->str >= full_in)
			lim->str = full_in - cx;
	} else if (f->en) {
		lim->max = f->in_w;
		lim->str = f->in_w;
		lim->end = f->in_w;
	} else {
		lim->max = dt_cap(f->in_w, o.max);
		lim->str = dt_cap(f->in_w, o.str);
		lim->end = dt_cap(f->in_w, o.end);
	}

	/* keep the alignment when the width limits move the end */
	if (!crop || loss || !f->en) {
		if (f->in_xe + 1 >= full_in && lim->end &&
		    lim->end + f->in_xs < full_in)
			f->in_xe = full_in - 1 - cx;
		if (f->in_xe + 1 < full_in && lim->max &&
		    lim->max + f->in_xs < f->in_xe + 1)
			f->in_xe = dt_down(f->in_xs + lim->max - 1, cx);
		if (f->in_xs <= 0 && lim->str && lim->str < f->in_xe + 1)
			f->in_xe = dt_down(lim->str - 1, cx);
	}
	f->in_xe = min_t(s32, f->in_xe, full_in - 1);
	f->in_xs = max_t(s32, f->in_xs, 0);

	if (!(f->edge & EDGE_L)) {
		if (f->in_xs <= 0)
			f->edge |= EDGE_L;
	} else if (f->in_xs > 0 && crop) {
		f->edge &= ~EDGE_L;
	}

	if (f->in_w) {
		if (f->in_xe + 1 > f->in_xs + f->in_w)
			f->in_xe = dt_down(f->in_xs + f->in_w - 1, cx);
		if (crop && f->en) {
			if (!loss)
				f->crop_h_end &= f->h_end;
			if (f->in_xs + f->in_w < full_in)
				f->max_h_edge = false;
			else if (!loss)
				f->max_h_edge = true;
		} else if (f->max_h_edge && f->in_xs + f->in_w < full_in) {
			f->max_h_edge = false;
		}
	} else if (crop && f->en && !loss) {
		f->crop_h_end &= f->h_end;
		f->max_h_edge = true;
	}

	if (f->in_xe + 1 < full_in)
		f->edge &= ~EDGE_R;
	if (!(f->edge & EDGE_R) && f->in_xe + 1 >= full_in) {
		if ((crop && !loss && f->en) || f->max_h_edge)
			f->edge |= EDGE_R;
		else
			f->in_xe -= cx;
	}

	if (f->h_end) {
		if (f->in_xe < full_in - 1 &&
		    (!c->tile || f->max_last_in_xe < full_in - 1))
			f->h_end = false;
	} else if (f->in_xe + 1 >= full_in) {
		if (f->crop_h_end && f->max_h_edge)
			f->h_end = true;
	} else if (f->crop_h_end && c->tile &&
		   f->max_last_in_xe >= full_in - 1) {
		f->h_end = true;
	}
}

/* Output window of the sink DMA for the next tile */
static void dt_sink_out(struct dt_ctx *c, struct dt_node *f)
{
	s32 max_xe = c->ow - 1;

	if (!c->tile) {
		f->out_xs = 0;
		f->out_xe = f->out_w ? f->out_w - 1 : max_xe;
	} else if (c->sink_last_xe < max_xe) {
		f->out_xs = c->sink_last_xe + 1;
		f->out_xe = f->out_w ? c->sink_last_xe + f->out_w : max_xe;
	} else {
		f->out_xs = max_xe - f->out_cx + 1;
		f->out_xe = max_xe;
	}
	f->out_xe = dt_down(f->out_xe, f->out_cx);
	if (f->out_xe >= max_xe) {
		f->out_xe = max_xe;
		f->max_h_edge = true;
		f->h_end = true;
		f->crop_h_end = true;
	} else {
		f->h_end = false;
		f->crop_h_end = false;
		f->max_h_edge = !(f->out_w && f->out_xs + f->out_w < max_xe + 1);
	}
}

/*
 * CRZ horizontal resizer. Algorithm 0 is the 6-tap filter with a 15-bit
 * step, 1 the source and 2 the cubic accumulator, both with 20-bit steps.
 * The crop offsets are rejected in dt_check(), so they do not appear here.
 */
#define CRZ_TAP_SHIFT	15
#define CRZ_ACC_SHIFT	20

static void dt_crz_back(struct dt_ctx *c, struct dt_node *f)
{
	s32 algo = c->cfg->cdrz_cdrz_horizontal_luma_algorithm;
	s32 step = c->cfg->cdrz_cdrz_horizontal_coeff_step;
	s64 in_max = c->w - 1, p, s, e;
	s32 t;

	if (algo == 0) {
		p = 1 << CRZ_TAP_SHIFT;
		s = (s64)f->out_xs * step;
		if (s < 2 * p) {
			f->in_xs = 0;
		} else {
			t = (s >> CRZ_TAP_SHIFT) - 2;
			f->in_xs = t - (t & 1);
		}
		e = (s64)f->out_xe * step + 5 * p;
		if (e > in_max * p) {
			f->in_xe = in_max;
		} else {
			t = e >> CRZ_TAP_SHIFT;
			f->in_xe = t | 1;
		}
		return;
	}

	p = 1 << CRZ_ACC_SHIFT;
	s = (s64)f->out_xs * p;
	e = (s64)f->out_xe * p;
	if (algo == 1) {
		if (2 * s + step <= p) {
			f->in_xs = 0;
		} else {
			t = div_s64(2 * s + step - p, 2 * step);
			f->in_xs = t - (t & 1);
		}
		e = 2 * e + step + p;
		if (e >= 2 * step * in_max) {
			f->in_xe = in_max;
		} else {
			t = div_s64(e, 2 * step);
			if ((s64)t * 2 * step == e)
				t--;
			f->in_xe = t | 1;
		}
		return;
	}

	if (s < 2 * p) {
		f->in_xs = 0;
	} else {
		t = div_s64(s - 2 * p, step);
		f->in_xs = t - (t & 1);
	}
	e += step + 2 * p;
	if (e >= in_max * step) {
		f->in_xe = in_max;
	} else {
		t = div_s64(e, step);
		if ((s64)t * step == e)
			t--;
		f->in_xe = t | 1;
	}
}

/* Ceiling of a / b for a >= 0 */
static inline s32 dt_ceil(s64 a, s32 b)
{
	s32 q = div_s64(a, b);

	return (s64)q * b < a ? q + 1 : q;
}

static int dt_crz_for(struct dt_ctx *c, struct dt_node *f)
{
	s32 algo = c->cfg->cdrz_cdrz_horizontal_luma_algorithm;
	s32 step = c->cfg->cdrz_cdrz_horizontal_coeff_step;
	s32 in_max = c->w - 1, out_max = c->ow - 1, os, oe, t;
	s64 p, v;

	if (algo == 0) {
		p = 1 << CRZ_TAP_SHIFT;
		os = 0;
		if (f->in_xs) {
			os = max(dt_ceil((f->in_xs + 2) * p, step), 0);
			os += os & 1;
		}
		oe = out_max;
		if (f->in_xe != in_max) {
			v = (f->in_xe - 4) * p;
			t = div_s64(v, step);
			if ((s64)t * step == v)
				t--;
			oe = t - !(t & 1);
		}
	} else if (algo == 1) {
		p = 1 << CRZ_ACC_SHIFT;
		os = 0;
		if (f->in_xs) {
			v = p + ((s64)f->in_xs * step - step / 2) * 2;
			os = dt_ceil(v, 2 * p);
			os += os & 1;
		}
		oe = out_max;
		if (f->in_xe != in_max) {
			t = (((s64)f->in_xe * step + step / 2) * 2 - p) >>
			    (CRZ_ACC_SHIFT + 1);
			oe = t - !(t & 1);
		}
	} else {
		p = 1 << CRZ_ACC_SHIFT;
		os = 0;
		if (f->in_xs) {
			os = max(dt_ceil((s64)f->in_xs * step, p) + 2, 0);
			os += os & 1;
		}
		oe = out_max;
		if (f->in_xe != in_max) {
			t = (((s64)f->in_xe * step) >> CRZ_ACC_SHIFT) - 2;
			oe = t - !(t & 1);
		}
	}
	oe = min(oe, out_max);
	if (oe < os || c->crz_bwd_xs < os)
		return -EINVAL;

	/* tile_for_resizer_update_result(): keep the backward window */
	f->out_xs = c->crz_bwd_xs;
	f->out_xe = min(oe, c->crz_bwd_xe);

	/* tile_for_offset_cal(), chroma at half rate horizontally */
	if (algo == 0) {
		v = (s64)f->out_xs * step - f->in_xs * p;
		if (v < 0) {
			c->crz_lo = -1;
			c->crz_ls = max_t(s64, v + p, 0);
			c->crz_co = 0;
			c->crz_cs = p + c->crz_ls;
		} else {
			c->crz_lo = v >> CRZ_TAP_SHIFT;
			c->crz_ls = v & (p - 1);
			c->crz_co = c->crz_lo >> 1;
			c->crz_cs = c->crz_ls + ((c->crz_lo & 1) ? p : 0);
		}
	} else {
		v = (s64)f->out_xs * p - (s64)f->in_xs * step;
		c->crz_lo = v >> CRZ_ACC_SHIFT;
		c->crz_ls = v & (p - 1);
		c->crz_co = c->crz_lo;
		c->crz_cs = c->crz_ls;
	}
	return 0;
}

/* Module back functions */
static void dt_back_func(struct dt_ctx *c, int id, struct dt_node *f)
{
	s32 full_in = dt_full_in(c, id);

	switch (id) {
	case N_UDM:
		dt_min_width(f, 64, full_in);
		break;
	case N_NBC:
		dt_min_width(f, 34, full_in);
		break;
	case N_NBC2:
		dt_min_width(f, 28, full_in);
		break;
	case N_CDRZ:
		dt_crz_back(c, f);
		break;
	case N_IMG3O:
	case N_IMG2O:
		/* the DMA x offsets are rejected in dt_check() */
		dt_align(f);
		break;
	}
}

static void dt_backward(struct dt_ctx *c)
{
	struct dt_lim lim = {};
	int i;

	for (i = c->npath - 1; i >= 0; i--) {
		int id = c->path[i];
		struct dt_node *f = &c->n[id];

		if (i == c->npath - 1) {
			dt_sink_out(c, f);
			lim.max = f->out_w;
			lim.str = f->out_w;
			lim.end = f->out_w;
			c->sink_bwd_xs = f->out_xs;
			c->sink_bwd_xe = f->out_xe;
		} else {
			const struct dt_node *nx = &c->n[c->path[i + 1]];

			f->h_end = nx->h_end;
			f->crop_h_end = nx->crop_h_end;
			f->out_xs = nx->in_xs;
			f->out_xe = nx->in_xe;
			f->max_h_edge = nx->max_h_edge;
			/* PGN and CDRZ are branch points: they also cap by their own width */
			if (id == N_PGN || id == N_CDRZ || id == N_NR3D) {
				lim.max = dt_cap(f->out_w, lim.max);
				lim.str = dt_cap(f->out_w, lim.str);
				lim.end = dt_cap(f->out_w, lim.end);
			}
		}
		dt_back_pre(f, dt_full_in(c, id), dt_full_out(c, id));
		if (f->en)
			dt_back_func(c, id, f);
		dt_back_post(c, f, dt_full_in(c, id), dt_full_out(c, id), &lim);
		if (id == N_CDRZ) {
			c->crz_bwd_xs = f->out_xs;
			c->crz_bwd_xe = f->out_xe;
		}
	}
}

static int dt_forward(struct dt_ctx *c)
{
	struct dt_node *in = &c->n[N_IMGI];
	int i, loops = 0;

	for (i = 0; i < c->npath; i++) {
		int id = c->path[i];
		struct dt_node *f = &c->n[id];
		s32 full_in = dt_full_in(c, id), full_out = dt_full_out(c, id);

		if (i) {
			const struct dt_node *pv = &c->n[c->path[i - 1]];

			f->h_end = pv->h_end;
			f->in_xs = pv->out_xs;
			f->in_xe = pv->out_xe;
		}
		if (f->en) {
			if (f->in_xs <= 0)
				f->edge |= EDGE_L;
			if (f->in_xe + 1 < full_in)
				f->edge &= ~EDGE_R;
			else
				f->edge |= EDGE_R;
			f->out_xs = (f->edge & EDGE_L) ? f->in_xs : f->in_xs + f->l;
			f->out_xe = (f->edge & EDGE_R) ? f->in_xe : f->in_xe - f->r;
		} else {
			f->out_xs = f->in_xs;
			f->out_xe = f->in_xe;
		}

		if (f->en) {
			s32 w = f->in_xe - f->in_xs + 1;

			switch (id) {
			case N_UDM:
				if (w < 64)
					return -EINVAL;
				break;
			case N_NBC:
				if (w < 34)
					return -EINVAL;
				break;
			case N_NBC2:
				if (w < 28)
					return -EINVAL;
				break;
			case N_CDRZ:
				if (dt_crz_for(c, f))
					return -EINVAL;
				break;
			case N_IMG3O:
			case N_IMG2O:
				if (c->sink_bwd_xs < f->in_xs)
					return -EINVAL;
				c->sink_bias = c->sink_bwd_xs - f->in_xs;
				f->out_xs = c->sink_bwd_xs;
				if (f->in_xe > c->sink_bwd_xe)
					f->out_xe = c->sink_bwd_xe;
				else
					f->out_xe = dt_down(f->in_xe, f->out_cx);
				break;
			}
		}

		if (f->type & T_CROP) {
			if (f->edge & EDGE_L) {
				if (f->out_xs > 0)
					f->edge &= ~EDGE_L;
			} else if (f->out_xs <= 0) {
				f->edge |= EDGE_L;
			}
			if (f->edge & EDGE_R) {
				if (f->out_xe + 1 < full_out)
					f->edge &= ~EDGE_R;
			} else if (f->out_xe + 1 >= full_out) {
				f->edge |= EDGE_R;
			}
		}
		if (f->out_xs <= 0)
			f->edge |= EDGE_L;

		/* output wider than the line buffer or misaligned: shrink IMGI */
		if ((f->out_w && f->out_xe + 1 > f->out_xs + f->out_w) ||
		    (f->out_cx > 1 && (f->out_xe + 1) % f->out_cx)) {
			in->in_xe -= in->in_cx;
			if (in->in_xs > in->in_xe || ++loops > 64)
				return -EINVAL;
			i = -1;
		}
	}
	return 0;
}

/* TDR registers of one tile, indexed by the R_* ids */
enum {
	R_IMGI_OFST, R_IMGI_XS, R_IMGI_YS,
	R_IMG2O_OFST, R_IMG2O_XS, R_IMG2O_YS, R_IMG2O_XO, R_IMG2O_YO,
	R_IMG3O_OFST, R_IMG3O_XS, R_IMG3O_YS, R_IMG3O_XO, R_IMG3O_YO,
	R_UNP_STB, R_UNP_EDB, R_UDM_EDGE,
	R_LSC2_XS, R_LSC2_YS, R_LSC2_XOFST, R_LSC2_YOFST, R_LSC2_XNUM,
	R_LSC2_YNUM, R_LSC2_LW, R_LSC2_LH,
	R_SL2_XOFF, R_SL2_YOFF, R_SL2_W, R_SL2_H,
	R_G2C_XMID, R_G2C_YMID, R_G2C_XSP, R_G2C_YSP, R_G2C_VAR,
	R_CDRZ_IW, R_CDRZ_IH, R_CDRZ_OW, R_CDRZ_OH, R_CDRZ_LHI, R_CDRZ_LVI,
	R_CDRZ_CHI, R_CDRZ_CVI, R_CDRZ_LHS, R_CDRZ_LVS, R_CDRZ_CHS, R_CDRZ_CVS,
	R_C42_EDGE, R_PCA_EDGE, R_SEEE_EDGE, R_NBC_EDGE,
	R_NBC2_BX, R_NBC2_BY, R_NBC2_EDGE,
	R_DBS2_INV, R_DBS2_EDGE, R_RMG2_INV,
	R_BNR2_XO, R_BNR2_YO, R_BNR2_XS, R_BNR2_YS, R_BNR2_INV, R_BNR2_EDGE,
	R_RMM2_INV, R_RMM2_EDGE,
	R_NUM
};

/* One TDR field: (reg << shift) masked to width bits, ORed into word w */
struct dt_field {
	u8 w, shift, width, reg;
};

/* Word groups in table order, each emitted when its module is enabled */
enum {
	G_IMGI, G_IMG2O, G_IMG3O, G_UNP, G_UDM, G_LSC2, G_SL2, G_G2C, G_CDRZ,
	G_C42, G_PCA, G_SEEE, G_NBC, G_NBC2, G_DBS2, G_RMG2, G_BNR2, G_RMM2,
	G_NUM
};

struct dt_group {
	u8 words;
	u8 nf;
	struct dt_field f[12];
};

static const struct dt_group dt_groups[G_NUM] = {
	[G_IMGI] = { 2, 3, { { 0, 0, 28, R_IMGI_OFST },
			     { 1, 0, 16, R_IMGI_XS }, { 1, 16, 16, R_IMGI_YS } } },
	[G_IMG2O] = { 3, 5, { { 0, 0, 28, R_IMG2O_OFST },
			      { 1, 0, 16, R_IMG2O_XS }, { 1, 16, 16, R_IMG2O_YS },
			      { 2, 0, 16, R_IMG2O_XO }, { 2, 16, 16, R_IMG2O_YO } } },
	[G_IMG3O] = { 3, 5, { { 0, 0, 28, R_IMG3O_OFST },
			      { 1, 0, 16, R_IMG3O_XS }, { 1, 16, 16, R_IMG3O_YS },
			      { 2, 0, 16, R_IMG3O_XO }, { 2, 16, 16, R_IMG3O_YO } } },
	[G_UNP] = { 1, 2, { { 0, 0, 5, R_UNP_STB }, { 0, 16, 5, R_UNP_EDB } } },
	[G_UDM] = { 1, 1, { { 0, 0, 4, R_UDM_EDGE } } },
	[G_LSC2] = { 4, 8, { { 0, 0, 16, R_LSC2_XS }, { 0, 16, 16, R_LSC2_YS },
			     { 1, 0, 16, R_LSC2_XOFST }, { 1, 16, 16, R_LSC2_YOFST },
			     { 2, 0, 5, R_LSC2_XNUM }, { 2, 16, 5, R_LSC2_YNUM },
			     { 3, 0, 13, R_LSC2_LW }, { 3, 16, 13, R_LSC2_LH } } },
	[G_SL2] = { 3, 4, { { 0, 0, 30, R_SL2_XOFF }, { 1, 0, 30, R_SL2_YOFF },
			    { 2, 0, 16, R_SL2_W }, { 2, 16, 16, R_SL2_H } } },
	[G_G2C] = { 3, 5, { { 0, 0, 16, R_G2C_XMID }, { 0, 16, 16, R_G2C_YMID },
			    { 1, 0, 16, R_G2C_XSP }, { 1, 16, 16, R_G2C_YSP },
			    { 2, 0, 18, R_G2C_VAR } } },
	[G_CDRZ] = { 8, 12, { { 0, 0, 16, R_CDRZ_IW }, { 0, 16, 16, R_CDRZ_IH },
			      { 1, 0, 16, R_CDRZ_OW }, { 1, 16, 16, R_CDRZ_OH },
			      { 2, 0, 16, R_CDRZ_LHI }, { 2, 16, 16, R_CDRZ_LVI },
			      { 3, 0, 16, R_CDRZ_CHI }, { 3, 16, 16, R_CDRZ_CVI },
			      { 4, 0, 21, R_CDRZ_LHS }, { 5, 0, 21, R_CDRZ_LVS },
			      { 6, 0, 21, R_CDRZ_CHS }, { 7, 0, 21, R_CDRZ_CVS } } },
	[G_C42] = { 1, 1, { { 0, 0, 4, R_C42_EDGE } } },
	[G_PCA] = { 1, 1, { { 0, 0, 4, R_PCA_EDGE } } },
	[G_SEEE] = { 1, 1, { { 0, 0, 4, R_SEEE_EDGE } } },
	[G_NBC] = { 1, 1, { { 0, 0, 4, R_NBC_EDGE } } },
	[G_NBC2] = { 1, 3, { { 0, 0, 3, R_NBC2_BX }, { 0, 16, 3, R_NBC2_BY },
			     { 0, 28, 4, R_NBC2_EDGE } } },
	[G_DBS2] = { 1, 2, { { 0, 0, 4, R_DBS2_INV }, { 0, 16, 4, R_DBS2_EDGE } } },
	[G_RMG2] = { 1, 1, { { 0, 0, 4, R_RMG2_INV } } },
	[G_BNR2] = { 3, 6, { { 0, 0, 16, R_BNR2_XO }, { 0, 16, 16, R_BNR2_YO },
			     { 1, 0, 16, R_BNR2_XS }, { 1, 16, 16, R_BNR2_YS },
			     { 2, 0, 4, R_BNR2_INV }, { 2, 16, 4, R_BNR2_EDGE } } },
	[G_RMM2] = { 1, 2, { { 0, 0, 4, R_RMM2_INV }, { 0, 16, 4, R_RMM2_EDGE } } },
};

static inline s32 dt_on(s32 v)
{
	return v == 1;
}

/* Tile losses of the enabled modules, as the stock init functions set them */
static void dt_losses(const struct mt6797_dip_tile_cfg *cfg, int id, u8 *l,
		      u8 *r)
{
	static const u8 nbc2_scale[4] = { 14, 20, 40, 40 };
	u8 v = 0;

	switch (id) {
	case N_DBS2:
		v = 2;
		break;
	case N_BNR2:
		v = 4;
		break;
	case N_RMM2:
		v = (cfg->rmg_rmg_ihdr_en || cfg->rmg_rmg_zhdr_en) ? 2 : 0;
		break;
	case N_UDM:
		v = cfg->udm_bayer_bypass == 1 ? 0 : 4;
		break;
	case N_C42:
		*l = 2;
		*r = 0;
		return;
	case N_NBC:
		if (cfg->nbc_anr_eny || cfg->nbc_anr_enc)
			v = cfg->nbc_anr_scale_mode ? 22 : 16;
		break;
	case N_PCA:
		*l = 0;
		*r = (cfg->pca_pca_cfc_en || cfg->pca_pca_cnv_en) ? 2 : 0;
		return;
	case N_SEEE:
		if (cfg->seee_se_edge)
			v = (cfg->seee_itune_see_method == 2 &&
			     cfg->seee_se_edge == 1) ? 4 : 2;
		break;
	case N_NBC2:
		if (cfg->nbc2_anr2_mode)
			v = cfg->nbc2_anr2_bok_mode ? 40 : 26;
		else if (cfg->nbc2_anr2_eny || cfg->nbc2_anr2_enc)
			v = nbc2_scale[cfg->nbc2_anr2_scale_mode];
		break;
	}
	*l = v;
	*r = v;
}

static bool dt_enabled(const struct mt6797_dip_tile_cfg *cfg, int id)
{
	switch (id) {
	case N_IMGI:
	case N_UNP:
	case N_C42:
		return true;
	case N_DBS2:
		return dt_on(cfg->top_dbs2_en);
	case N_RMG2:
		return dt_on(cfg->top_rmg2_en);
	case N_BNR2:
		return dt_on(cfg->top_bnr2_en);
	case N_RMM2:
		return dt_on(cfg->top_rmm2_en);
	case N_LSC2:
		return dt_on(cfg->top_lsc2_en);
	case N_PGN:
		return dt_on(cfg->top_pgn_en);
	case N_UDM:
		return dt_on(cfg->top_udm_en);
	case N_G2G:
		return dt_on(cfg->top_g2g_en);
	case N_GGM:
		return dt_on(cfg->top_ggm_en);
	case N_G2C:
		return dt_on(cfg->top_g2c_en);
	case N_NBC:
		return dt_on(cfg->top_nbc_en);
	case N_PCA:
		return dt_on(cfg->top_pca_en);
	case N_SEEE:
		return dt_on(cfg->top_seee_en);
	case N_NBC2:
		return dt_on(cfg->top_nbc2_en);
	case N_CDRZ:
		return dt_on(cfg->top_crz_en);
	case N_IMG3O:
		return dt_on(cfg->top_img3o_en);
	case N_IMG2O:
		return dt_on(cfg->top_img2o_en);
	}
	return false;
}

/*
 * CRZ algorithm and step of one axis must be what the camera HAL picks for
 * this ratio (CrzDrv CalAlgoAndCStep()); the tile code relies on it.
 */
static int dt_crz_check(s32 in, s32 out, s32 algo, s32 step)
{
	s32 a, s;

	if (in < 2 || out < 2)
		return -EINVAL;
	if (out <= 32 * in && in < 2 * out) {
		a = 0;
		s = div_s64((s64)(in - 1) * 0x8000 + (out - 1) / 2, out - 1);
	} else if (2 * out <= in && in <= 256 * out) {
		a = in <= 64 * out ? 2 : 1;
		s = div_s64((s64)(out - 1) * 0x100000 + in - 2, in - 1);
	} else {
		return -EINVAL;
	}
	return algo == a && step == s ? 0 : -EINVAL;
}

/*
 * Accept only the supported chain: every other module off, no selector
 * moved off its default, no flips, one output.
 */
static int dt_check(const struct mt6797_dip_tile_cfg *cfg)
{
	static const u16 must_be_zero[] = {
		offsetof(struct mt6797_dip_tile_cfg, top_ctl_extension_en),
		offsetof(struct mt6797_dip_tile_cfg, top_fg_mode),
		offsetof(struct mt6797_dip_tile_cfg, top_imgbi_en),
		offsetof(struct mt6797_dip_tile_cfg, top_imgci_en),
		offsetof(struct mt6797_dip_tile_cfg, top_ufdi_en),
		offsetof(struct mt6797_dip_tile_cfg, top_ufd_en),
		offsetof(struct mt6797_dip_tile_cfg, top_rcp2_en),
		offsetof(struct mt6797_dip_tile_cfg, top_pak2_en),
		offsetof(struct mt6797_dip_tile_cfg, top_c24_en),
		offsetof(struct mt6797_dip_tile_cfg, top_vipi_en),
		offsetof(struct mt6797_dip_tile_cfg, top_vip2i_en),
		offsetof(struct mt6797_dip_tile_cfg, top_vip3i_en),
		offsetof(struct mt6797_dip_tile_cfg, top_mfb_en),
		offsetof(struct mt6797_dip_tile_cfg, top_mfbw_en),
		offsetof(struct mt6797_dip_tile_cfg, top_mfbo_en),
		offsetof(struct mt6797_dip_tile_cfg, top_sl2b_en),
		offsetof(struct mt6797_dip_tile_cfg, top_dmgi_en),
		offsetof(struct mt6797_dip_tile_cfg, top_depi_en),
		offsetof(struct mt6797_dip_tile_cfg, top_srz1_en),
		offsetof(struct mt6797_dip_tile_cfg, top_mix1_en),
		offsetof(struct mt6797_dip_tile_cfg, top_srz2_en),
		offsetof(struct mt6797_dip_tile_cfg, top_mix2_en),
		offsetof(struct mt6797_dip_tile_cfg, top_sl2c_en),
		offsetof(struct mt6797_dip_tile_cfg, top_sl2d_en),
		offsetof(struct mt6797_dip_tile_cfg, top_sl2e_en),
		offsetof(struct mt6797_dip_tile_cfg, top_lcei_en),
		offsetof(struct mt6797_dip_tile_cfg, top_lce_en),
		offsetof(struct mt6797_dip_tile_cfg, top_mix3_en),
		offsetof(struct mt6797_dip_tile_cfg, top_img2bo_en),
		offsetof(struct mt6797_dip_tile_cfg, top_fe_en),
		offsetof(struct mt6797_dip_tile_cfg, top_feo_en),
		offsetof(struct mt6797_dip_tile_cfg, top_c02_en),
		offsetof(struct mt6797_dip_tile_cfg, top_c02b_en),
		offsetof(struct mt6797_dip_tile_cfg, top_nr3d_en),
		offsetof(struct mt6797_dip_tile_cfg, top_crsp_en),
		offsetof(struct mt6797_dip_tile_cfg, top_img3bo_en),
		offsetof(struct mt6797_dip_tile_cfg, top_img3co_en),
		offsetof(struct mt6797_dip_tile_cfg, top_c24b_en),
		offsetof(struct mt6797_dip_tile_cfg, top_mdp_crop_en),
		offsetof(struct mt6797_dip_tile_cfg, top_plnr1_en),
		offsetof(struct mt6797_dip_tile_cfg, top_plnr2_en),
		offsetof(struct mt6797_dip_tile_cfg, top_plnw1_en),
		offsetof(struct mt6797_dip_tile_cfg, top_plnw2_en),
		offsetof(struct mt6797_dip_tile_cfg, top_gdr1_en),
		offsetof(struct mt6797_dip_tile_cfg, top_gdr2_en),
		offsetof(struct mt6797_dip_tile_cfg, top_fm_en),
		offsetof(struct mt6797_dip_tile_cfg, top_srz3_en),
		offsetof(struct mt6797_dip_tile_cfg, top_srz4_en),
		offsetof(struct mt6797_dip_tile_cfg, top_interlace_mode),
		offsetof(struct mt6797_dip_tile_cfg, top_pgn_sel),
		offsetof(struct mt6797_dip_tile_cfg, top_g2g_sel),
		offsetof(struct mt6797_dip_tile_cfg, top_g2c_sel),
		offsetof(struct mt6797_dip_tile_cfg, top_srz1_sel),
		offsetof(struct mt6797_dip_tile_cfg, top_mix1_sel),
		offsetof(struct mt6797_dip_tile_cfg, top_crz_sel),
		offsetof(struct mt6797_dip_tile_cfg, top_nr3d_sel),
		offsetof(struct mt6797_dip_tile_cfg, top_fe_sel),
		offsetof(struct mt6797_dip_tile_cfg, top_mdp_sel),
		offsetof(struct mt6797_dip_tile_cfg, top_nbcw_sel),
		offsetof(struct mt6797_dip_tile_cfg, top_nbc_sel),
		offsetof(struct mt6797_dip_tile_cfg, top_rcp2_sel),
		offsetof(struct mt6797_dip_tile_cfg, top_mfbo_sel),
		offsetof(struct mt6797_dip_tile_cfg, imgi_imgi_v_flip_en),
		offsetof(struct mt6797_dip_tile_cfg, img3o_img3o_xoffset),
		offsetof(struct mt6797_dip_tile_cfg, img3o_img3o_yoffset),
		offsetof(struct mt6797_dip_tile_cfg, img2o_img2o_xoffset),
		offsetof(struct mt6797_dip_tile_cfg, img2o_img2o_yoffset),
		offsetof(struct mt6797_dip_tile_cfg,
			 cdrz_cdrz_luma_horizontal_integer_offset),
		offsetof(struct mt6797_dip_tile_cfg,
			 cdrz_cdrz_luma_horizontal_subpixel_offset),
		offsetof(struct mt6797_dip_tile_cfg,
			 cdrz_cdrz_luma_vertical_integer_offset),
		offsetof(struct mt6797_dip_tile_cfg,
			 cdrz_cdrz_luma_vertical_subpixel_offset),
	};
	static const u16 bool_en[] = {
		offsetof(struct mt6797_dip_tile_cfg, top_dbs2_en),
		offsetof(struct mt6797_dip_tile_cfg, top_obc2_en),
		offsetof(struct mt6797_dip_tile_cfg, top_rmg2_en),
		offsetof(struct mt6797_dip_tile_cfg, top_bnr2_en),
		offsetof(struct mt6797_dip_tile_cfg, top_rmm2_en),
		offsetof(struct mt6797_dip_tile_cfg, top_lsc2_en),
		offsetof(struct mt6797_dip_tile_cfg, top_pgn_en),
		offsetof(struct mt6797_dip_tile_cfg, top_sl2_en),
		offsetof(struct mt6797_dip_tile_cfg, top_udm_en),
		offsetof(struct mt6797_dip_tile_cfg, top_g2g_en),
		offsetof(struct mt6797_dip_tile_cfg, top_ggm_en),
		offsetof(struct mt6797_dip_tile_cfg, top_g2c_en),
		offsetof(struct mt6797_dip_tile_cfg, top_nbc_en),
		offsetof(struct mt6797_dip_tile_cfg, top_pca_en),
		offsetof(struct mt6797_dip_tile_cfg, top_seee_en),
		offsetof(struct mt6797_dip_tile_cfg, top_nbc2_en),
		offsetof(struct mt6797_dip_tile_cfg, top_crz_en),
		offsetof(struct mt6797_dip_tile_cfg, top_img2o_en),
		offsetof(struct mt6797_dip_tile_cfg, top_img3o_en),
		offsetof(struct mt6797_dip_tile_cfg, g2c_g2c_shade_en),
	};
	const s32 *raw = (const s32 *)cfg;
	s32 w = cfg->sw_src_width, h = cfg->sw_src_height;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(must_be_zero); i++)
		if (raw[must_be_zero[i] / 4])
			return -EINVAL;
	for (i = 0; i < ARRAY_SIZE(bool_en); i++)
		if (raw[bool_en[i] / 4] & ~1)
			return -EINVAL;
	if (cfg->top_imgi_en != 1 || cfg->top_unp_en != 1 ||
	    cfg->top_c42_en != 1)
		return -EINVAL;
	if (cfg->top_cam_in_fmt < 8 || cfg->top_cam_in_fmt > 10)
		return -EINVAL;
	/* stock fails odd heights: the bayer input is 2 lines aligned */
	if (w < 64 || w > 4224 || (w & 1) || h < 80 || (h & 1) ||
	    h > MT6797_DIP_TILE_MAX_HEIGHT)
		return -EINVAL;
	if (cfg->top_sl2_en &&
	    (!cfg->sl2_sl2_hrz_comp || !cfg->sl2_sl2_vrz_comp))
		return -EINVAL;
	if (cfg->top_lsc2_en &&
	    (cfg->lsc2_sdblk_width <= 0 || cfg->lsc2_sdblk_height <= 0 ||
	     cfg->lsc2_sdblk_last_width <= 0 ||
	     cfg->lsc2_sdblk_last_height <= 0 || cfg->lsc2_sdblk_xnum < 0 ||
	     cfg->lsc2_sdblk_ynum < 0))
		return -EINVAL;
	if (cfg->nbc_anr_scale_mode & ~3 || cfg->nbc2_anr2_scale_mode & ~3 ||
	    cfg->seee_se_edge & ~3)
		return -EINVAL;
	if (cfg->top_g2c_en && cfg->g2c_g2c_shade_en &&
	    (!cfg->g2c_g2c_shade_xmid || !cfg->g2c_g2c_shade_ymid ||
	     !cfg->g2c_g2c_shade_var))
		return -EINVAL;

	if (cfg->top_img3o_en) {
		/* ponytail: YUYV only; NV12 needs IMG3BO and PLNW1 */
		if (cfg->top_crz_en || cfg->top_img2o_en ||
		    cfg->top_img3o_fmt != 0 ||
		    cfg->img3o_img3o_xsize != 2 * w - 1 ||
		    cfg->img3o_img3o_ysize != h - 1)
			return -EINVAL;
	} else {
		s32 ow = cfg->cdrz_cdrz_output_width;
		s32 oh = cfg->cdrz_cdrz_output_height;

		/* ponytail: no CRZ input crop, YUYV IMG2O only */
		if (!cfg->top_crz_en || !cfg->top_img2o_en ||
		    cfg->top_img2o_fmt != 0 ||
		    (cfg->cdrz_cdrz_input_crop_width &&
		     cfg->cdrz_cdrz_input_crop_width != w) ||
		    (cfg->cdrz_cdrz_input_crop_height &&
		     cfg->cdrz_cdrz_input_crop_height != h) ||
		    oh > MT6797_DIP_TILE_MAX_HEIGHT ||
		    cfg->img2o_img2o_xsize != 2 * ow - 1 ||
		    cfg->img2o_img2o_ysize != oh - 1)
			return -EINVAL;
		if (dt_crz_check(w, ow, cfg->cdrz_cdrz_horizontal_luma_algorithm,
				 cfg->cdrz_cdrz_horizontal_coeff_step) ||
		    dt_crz_check(h, oh, cfg->cdrz_cdrz_vertical_luma_algorithm,
				 cfg->cdrz_cdrz_vertical_coeff_step))
			return -EINVAL;
	}
	return 0;
}

static void dt_init(struct dt_ctx *c, const struct mt6797_dip_tile_cfg *cfg)
{
	int i;

	memset(c, 0, sizeof(*c));
	c->cfg = cfg;
	c->w = cfg->sw_src_width;
	c->h = cfg->sw_src_height;
	if (cfg->top_img3o_en) {
		c->ow = c->w;
		c->oh = c->h;
		for (i = 0; i <= N_IMG3O; i++)
			c->path[c->npath++] = i;
	} else {
		c->ow = cfg->cdrz_cdrz_output_width;
		c->oh = cfg->cdrz_cdrz_output_height;
		for (i = 0; i <= N_CDRZ; i++)
			c->path[c->npath++] = i;
		c->path[c->npath++] = N_PLNW2;
		c->path[c->npath++] = N_IMG2O;
	}
	c->sink = c->path[c->npath - 1];

	for (i = 0; i < c->npath; i++) {
		int id = c->path[i];
		struct dt_node *f = &c->n[id];

		f->en = dt_enabled(cfg, id);
		f->type = dt_props[id].type;
		f->edge = EDGE_TB;
		if (f->en) {
			f->in_cx = dt_props[id].in_cx;
			f->out_cx = dt_props[id].out_cx;
			f->in_w = dt_props[id].in_w;
			f->out_w = dt_props[id].out_w;
			dt_losses(cfg, id, &f->l, &f->r);
		}
	}
	/* vertical cubic accumulation halves the CRZ output line buffer */
	if (c->n[N_CDRZ].en && cfg->cdrz_cdrz_vertical_luma_algorithm == 2)
		c->n[N_CDRZ].out_w = TW / 2;
	/* a disabled node takes the alignment and width of its neighbours */
	for (i = 0; i < c->npath; i++) {
		struct dt_node *f = &c->n[c->path[i]];
		const struct dt_node *pv = i ? &c->n[c->path[i - 1]] : NULL;
		const struct dt_node *nx = i + 1 < c->npath ?
					   &c->n[c->path[i + 1]] : NULL;

		if (f->en)
			continue;
		f->in_cx = pv && pv->en ? pv->out_cx : 1;
		f->in_w = pv && pv->en ? pv->out_w : 0;
		f->out_cx = nx && nx->en ? nx->in_cx : 1;
		f->out_w = nx && nx->en ? nx->in_w : 0;
	}
}

static inline u32 dt_bpp(const struct mt6797_dip_tile_cfg *cfg)
{
	return cfg->top_cam_in_fmt == 8 ? 8 : cfg->top_cam_in_fmt == 9 ? 10 : 12;
}

static inline u32 dt_inv(s32 xs)
{
	return (xs & 3) ? (BIT(1) | BIT(3)) : 0;
}

static bool dt_group_on(const struct mt6797_dip_tile_cfg *cfg, int g)
{
	switch (g) {
	case G_IMGI:
		return dt_on(cfg->top_imgi_en);
	case G_IMG2O:
		return dt_on(cfg->top_img2o_en);
	case G_IMG3O:
		return dt_on(cfg->top_img3o_en);
	case G_UNP:
		return dt_on(cfg->top_unp_en);
	case G_UDM:
		return dt_on(cfg->top_udm_en);
	case G_LSC2:
		return dt_on(cfg->top_lsc2_en);
	case G_SL2:
		return dt_on(cfg->top_sl2_en);
	case G_G2C:
		return dt_on(cfg->top_g2c_en);
	case G_CDRZ:
		return dt_on(cfg->top_crz_en);
	case G_C42:
		return dt_on(cfg->top_c42_en);
	case G_PCA:
		return dt_on(cfg->top_pca_en);
	case G_SEEE:
		return dt_on(cfg->top_seee_en);
	case G_NBC:
		return dt_on(cfg->top_nbc_en);
	case G_NBC2:
		return dt_on(cfg->top_nbc2_en);
	case G_DBS2:
		return dt_on(cfg->top_dbs2_en);
	case G_RMG2:
		return dt_on(cfg->top_rmg2_en);
	case G_BNR2:
		return dt_on(cfg->top_bnr2_en);
	case G_RMM2:
		return dt_on(cfg->top_rmm2_en);
	}
	return false;
}

/* OR one register value into its field of the tile's table */
static void dt_put(const struct mt6797_dip_tile_cfg *cfg, u32 *out,
		   unsigned int reg, u32 val)
{
	unsigned int g, i, k = 4;

	for (g = 0; g < G_NUM; g++) {
		const struct dt_group *gr = &dt_groups[g];

		if (!dt_group_on(cfg, g))
			continue;
		for (i = 0; i < gr->nf; i++) {
			const struct dt_field *fl = &gr->f[i];

			if (fl->reg == reg) {
				out[k + fl->w] |= (val & (BIT(fl->width) - 1)) << fl->shift;
				return;
			}
		}
		k += gr->words;
	}
}

/*
 * One tile's table: the header, then the register values as the stock tdr
 * functions compute them
 */
static int dt_tile(const struct dt_ctx *c, const u32 *en,
		   unsigned int per_tile, bool last, u32 *out)
{
	const struct mt6797_dip_tile_cfg *cfg = c->cfg;
	const struct dt_node *n = c->n;
	const struct dt_node *f;
	u32 bpp = dt_bpp(cfg), bit, xs, cdp_edge;

	f = &n[N_IMGI];
	bit = (bpp * f->in_xs) & 31;
	xs = (((bit + bpp * (f->in_xe + 1 - f->in_xs) + 7) >> 3) - 1) | 3;
	if ((s32)xs >= cfg->imgi_imgi_stride)
		return -EINVAL;

	memset(out, 0, per_tile * sizeof(*out));
	cdp_edge = n[N_CDRZ].en ? n[N_CDRZ].edge : f->edge;
	out[0] = f->edge | (u32)last << 5 | (cfg->top_pixel_id & 3) << 6 |
		 cdp_edge << 12 | ((per_tile - 1) & 0xff) << 16;
	out[1] = en[0];
	out[2] = en[1];
	out[3] = en[2];

	dt_put(cfg, out, R_IMGI_OFST, (bpp * f->in_xs - bit) >> 3);
	dt_put(cfg, out, R_IMGI_XS, xs);
	dt_put(cfg, out, R_IMGI_YS, c->h - 1);

	f = &n[N_UNP];
	dt_put(cfg, out, R_UNP_STB, (f->in_xs * bpp) & 31);
	dt_put(cfg, out, R_UNP_EDB, ((f->in_xe + 1) * bpp) & 31);

	/* SL2 follows UDM: without UDM stock leaves its words zero */
	f = &n[N_UDM];
	dt_put(cfg, out, R_UDM_EDGE, f->edge);
	if (f->en) {
		dt_put(cfg, out, R_SL2_XOFF, f->out_xs * cfg->sl2_sl2_hrz_comp);
		dt_put(cfg, out, R_SL2_W, f->out_xe + 1 - f->out_xs);
		dt_put(cfg, out, R_SL2_H, c->h);
	}

	f = &n[N_LSC2];
	if (f->en) {
		s32 bw = 2 * cfg->lsc2_sdblk_width, bh = 2 * cfg->lsc2_sdblk_height;
		s32 is = min(f->in_xs / bw, cfg->lsc2_sdblk_xnum);
		s32 ie = min(f->in_xe / bw, cfg->lsc2_sdblk_xnum);
		/* one tile covers all lines: the y range starts at block 0 */
		s32 je = min((c->h - 1) / bh, cfg->lsc2_sdblk_ynum);

		dt_put(cfg, out, R_LSC2_XS, f->in_xe + 1 - f->in_xs);
		dt_put(cfg, out, R_LSC2_XOFST, (u32)(f->in_xs - is * bw) >> 1);
		dt_put(cfg, out, R_LSC2_XNUM, ie - is);
		dt_put(cfg, out, R_LSC2_LW, ie >= cfg->lsc2_sdblk_xnum ?
				cfg->lsc2_sdblk_last_width : cfg->lsc2_sdblk_width);
		dt_put(cfg, out, R_LSC2_YS, c->h);
		dt_put(cfg, out, R_LSC2_YNUM, je);
		dt_put(cfg, out, R_LSC2_LH, je >= cfg->lsc2_sdblk_ynum ?
				cfg->lsc2_sdblk_last_height : cfg->lsc2_sdblk_height);
	}

	f = &n[N_G2C];
	if (cfg->g2c_g2c_shade_en) {
		dt_put(cfg, out, R_G2C_XMID, cfg->g2c_g2c_shade_xmid);
		dt_put(cfg, out, R_G2C_YMID, cfg->g2c_g2c_shade_ymid);
		dt_put(cfg, out, R_G2C_VAR, cfg->g2c_g2c_shade_var);
		dt_put(cfg, out, R_G2C_XSP, f->in_xs);
		}

	dt_put(cfg, out, R_C42_EDGE, n[N_C42].edge);
	dt_put(cfg, out, R_PCA_EDGE, n[N_PCA].edge);
	dt_put(cfg, out, R_SEEE_EDGE, n[N_SEEE].edge);
	dt_put(cfg, out, R_NBC_EDGE, n[N_NBC].edge);
	f = &n[N_NBC2];
	dt_put(cfg, out, R_NBC2_BX,
	       cfg->nbc2_anr2_bok_mode ? f->in_xs % 6 : f->in_xs & 3);
	dt_put(cfg, out, R_NBC2_EDGE, f->edge);

	dt_put(cfg, out, R_DBS2_INV, dt_inv(n[N_DBS2].in_xs));
	dt_put(cfg, out, R_DBS2_EDGE, n[N_DBS2].edge);
	dt_put(cfg, out, R_RMG2_INV, dt_inv(n[N_RMG2].in_xs));
	f = &n[N_BNR2];
	dt_put(cfg, out, R_BNR2_XO, f->in_xs);
	dt_put(cfg, out, R_BNR2_XS, f->in_xe - f->in_xs);
	dt_put(cfg, out, R_BNR2_YS, c->h - 1);
	dt_put(cfg, out, R_BNR2_INV, dt_inv(f->in_xs));
	dt_put(cfg, out, R_BNR2_EDGE, f->edge);
	dt_put(cfg, out, R_RMM2_INV, dt_inv(n[N_RMM2].in_xs));
	dt_put(cfg, out, R_RMM2_EDGE, n[N_RMM2].edge);

	/* YUYV outputs, 2 bytes a pixel */
	f = &n[N_IMG3O];
	if (f->en) {
		dt_put(cfg, out, R_IMG3O_OFST, 2 * f->out_xs);
		dt_put(cfg, out, R_IMG3O_XS, 2 * (f->out_xe + 1 - f->out_xs) - 1);
		dt_put(cfg, out, R_IMG3O_YS, c->oh - 1);
		dt_put(cfg, out, R_IMG3O_XO, c->sink_bias);
	}
	f = &n[N_IMG2O];
	if (f->en) {
		dt_put(cfg, out, R_IMG2O_OFST, 2 * f->out_xs);
		dt_put(cfg, out, R_IMG2O_XS, 2 * (f->out_xe + 1 - f->out_xs) - 1);
		dt_put(cfg, out, R_IMG2O_YS, c->oh - 1);
		dt_put(cfg, out, R_IMG2O_XO, c->sink_bias);
	}

	f = &n[N_CDRZ];
	if (f->en) {
		dt_put(cfg, out, R_CDRZ_IW, f->in_xe + 1 - f->in_xs);
		dt_put(cfg, out, R_CDRZ_IH, c->h);
		dt_put(cfg, out, R_CDRZ_OW, f->out_xe + 1 - f->out_xs);
		dt_put(cfg, out, R_CDRZ_OH, c->oh);
		dt_put(cfg, out, R_CDRZ_LHI, c->crz_lo);
		dt_put(cfg, out, R_CDRZ_LHS, c->crz_ls);
		dt_put(cfg, out, R_CDRZ_CHI, c->crz_co);
		dt_put(cfg, out, R_CDRZ_CHS, c->crz_cs);
	}
	return 0;
}

/* Header words 1-3: module enables, the same for every tile; SL2 needs UDM */
static void dt_enables(const struct mt6797_dip_tile_cfg *cfg, u32 *e)
{
	e[0] = dt_on(cfg->top_imgi_en) << 0 | dt_on(cfg->top_img2o_en) << 11 |
	       dt_on(cfg->top_img3o_en) << 13 | dt_on(cfg->top_unp_en) << 17 |
	       dt_on(cfg->top_pgn_en) << 19 |
	       (dt_on(cfg->top_sl2_en) & dt_on(cfg->top_udm_en)) << 20 |
	       dt_on(cfg->top_udm_en) << 21 | dt_on(cfg->top_g2g_en) << 24 |
	       dt_on(cfg->top_ggm_en) << 25 | dt_on(cfg->top_g2c_en) << 30 |
	       (u32)dt_on(cfg->top_c42_en) << 31;
	e[1] = dt_on(cfg->top_nbc_en) << 0 | dt_on(cfg->top_nbc2_en) << 1 |
	       dt_on(cfg->top_pca_en) << 3 | dt_on(cfg->top_seee_en) << 4 |
	       dt_on(cfg->top_crz_en) << 13;
	e[2] = dt_on(cfg->top_dbs2_en) << 0 | dt_on(cfg->top_obc2_en) << 1 |
	       dt_on(cfg->top_rmg2_en) << 2 | dt_on(cfg->top_bnr2_en) << 3 |
	       dt_on(cfg->top_rmm2_en) << 4 | dt_on(cfg->top_lsc2_en) << 5;
}

static unsigned int dt_tile_words(const struct mt6797_dip_tile_cfg *cfg)
{
	unsigned int g, n = 4;

	for (g = 0; g < G_NUM; g++)
		if (dt_group_on(cfg, g))
			n += dt_groups[g].words;
	return n;
}

/**
 * mt6797_dip_tile_build() - compute the DIP tile table of a frame
 * @cfg: frame description
 * @words: TDR table, @max_words long
 * @max_words: size of @words
 * @tiles: per-tile position in the input and the table, @max_tiles long
 * @max_tiles: size of @tiles
 * @nwords: number of table words written
 * @ntiles: number of tiles
 *
 * Return: 0, -EINVAL for a configuration outside the supported chain,
 * -E2BIG when @words or @tiles is too short.
 */
int mt6797_dip_tile_build(const struct mt6797_dip_tile_cfg *cfg, u32 *words,
			  unsigned int max_words, struct mt6797_dip_tile_info *tiles,
			  unsigned int max_tiles, unsigned int *nwords,
			  unsigned int *ntiles)
{
	struct dt_ctx c;
	u32 en[3];
	unsigned int per_tile, k = 0;
	bool end;
	int i, ret;

	ret = dt_check(cfg);
	if (ret)
		return ret;
	dt_init(&c, cfg);
	dt_enables(cfg, en);
	per_tile = dt_tile_words(cfg);

	do {
		struct dt_node *in = &c.n[N_IMGI];

		if (c.tile >= max_tiles || k + per_tile > max_words)
			return -E2BIG;
		dt_backward(&c);
		end = in->h_end;
		ret = dt_forward(&c);
		if (ret)
			return ret;
		ret = dt_tile(&c, en, per_tile, end, &words[k]);
		if (ret)
			return ret;
		tiles[c.tile] = (struct mt6797_dip_tile_info){
			.in_xs = in->in_xs, .in_xe = in->in_xe,
			.in_ys = 0, .in_ye = c.h - 1, .word = k,
		};
		k += per_tile;

		/* tile_update_last_x_y() */
		c.sink_last_xe = c.n[c.sink].out_xe;
		for (i = 0; i < c.npath; i++) {
			struct dt_node *f = &c.n[c.path[i]];

			if (!c.tile || f->in_xe > f->max_last_in_xe)
				f->max_last_in_xe = f->in_xe;
		}
		c.tile++;
		if (!end && c.tile > 4224)
			return -EINVAL;
	} while (!end);

	*nwords = k;
	*ntiles = c.tile;
	return 0;
}
