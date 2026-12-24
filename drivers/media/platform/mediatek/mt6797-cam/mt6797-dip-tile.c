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
 *   IMGI (10-bit Bayer) -> UNP -> [DBS2 RMG2 BNR2 RMM2 PGN] -> UDM -> G2G
 *     -> GGM -> G2C -> C42 -> [NBC PCA SEEE NBC2]
 *     -> IMG3O, or -> CRZ -> IMG2O (both YUYV),
 *     or -> NR3D (with VIPI) -> IMG3O, and -> CRZ -> IMG2O
 *
 * The blocks in brackets are optional.
 *
 * The tiling rules are those of MediaTek's tile core (the backward pass
 * from the output DMA to IMGI with each module's tile loss, alignment and
 * line buffer width, then the forward pass that settles what each module
 * really produces); every value has been checked against the camera HAL's
 * own tile calculator for these chains.
 *
 * Tile core rules: Copyright (c) 2021 MediaTek Inc.
 */

#include <linux/bits.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/string.h>
#include "mt6797-dip-tile.h"

#define TW		MT6797_DIP_TILE_MAX_WIDTH

/* Bits per pixel of the input */
#define DT_BPP		10
/* Windows start and end on a whole Bayer or YUYV pair */
#define DT_ALIGN	2

#define EDGE_L		BIT(0)
#define EDGE_R		BIT(1)
#define EDGE_TB		(BIT(2) | BIT(3))

#define T_LOSS		BIT(0)
#define T_CROP		BIT(3)

/* The blocks in hardware order; the last one is the output DMA */
enum {
	N_IMGI, N_UNP, N_DBS2, N_RMG2, N_BNR2, N_RMM2, N_PGN, N_UDM, N_G2G,
	N_GGM, N_G2C, N_C42, N_NBC, N_PCA, N_SEEE, N_NBC2, N_NR3D, N_CRZ,
	N_OUT, N_NUM
};

/* Properties of an enabled node: type, input and output line buffer */
struct dt_prop {
	u8 type;
	s16 in_w, out_w;
};

static const struct dt_prop dt_props[N_NUM] = {
	[N_IMGI]	= { 0, 0, TW },
	[N_UNP]		= { 0, TW, TW },
	[N_DBS2]	= { T_LOSS | T_CROP, TW, TW },
	[N_RMG2]	= { T_LOSS | T_CROP, TW, TW },
	[N_BNR2]	= { T_LOSS | T_CROP, TW, TW },
	[N_RMM2]	= { T_LOSS | T_CROP, TW, TW },
	[N_PGN]		= { 0, TW, TW },
	[N_UDM]		= { T_LOSS | T_CROP, TW, TW },
	[N_G2G]		= { 0, TW, 0 },
	[N_GGM]		= { 0, 0, 0 },
	[N_G2C]		= { 0, 0, 0 },
	[N_C42]		= { T_LOSS | T_CROP, 0, TW },
	[N_NBC]		= { T_LOSS | T_CROP, TW, TW },
	[N_PCA]		= { T_LOSS | T_CROP, TW, TW },
	[N_SEEE]	= { T_LOSS | T_CROP, TW, TW },
	[N_NBC2]	= { T_LOSS | T_CROP, TW, TW },
	[N_NR3D]	= { T_LOSS | T_CROP, TW, TW },
	[N_CRZ]		= { T_CROP, TW, TW },
	[N_OUT]		= { T_CROP, TW, TW },
};

struct dt_node {
	s16 in_xs, in_xe, out_xs, out_xe;
	s16 in_w, out_w;
	s16 max_last_in_xe;
	u8 l, r;
	u8 type:4, edge:4;
	bool en:1, h_end:1, crop_h_end:1, max_h_edge:1;
};

struct dt_ctx {
	const struct mt6797_dip_tile_cfg *cfg;
	struct dt_node n[N_NUM];
	s16 w, h, ow, oh;
	s16 sink_last_xe, sink_bwd_xs, sink_bwd_xe, sink_bias;
	s16 crz_bwd_xs, crz_bwd_xe;
	s16 ref_xs, ref_xe;	/* IMG3O with NR3D */
	s32 crz_lo, crz_ls, crz_co, crz_cs;
	unsigned int tile;
};

static inline s32 dt_full_in(const struct dt_ctx *c, int id)
{
	return id > N_CRZ ? c->ow : c->w;
}

static inline s32 dt_full_out(const struct dt_ctx *c, int id)
{
	return id >= N_CRZ ? c->ow : c->w;
}

/* Move the last column @xe left to the end of a pair */
static inline s32 dt_down(s32 xe)
{
	return xe - (xe + 1) % DT_ALIGN;
}

/* Widen the input window outwards to the input alignment */
static void dt_align(struct dt_node *f)
{
	f->in_xs -= f->in_xs % DT_ALIGN;
	f->in_xe += (f->in_xe + 1) % DT_ALIGN;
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
	s32 lim = full_in - 1;

	if (f->in_xe + 1 < f->in_xs + n) {
		f->in_xe = f->in_xs + n - 1;
		if (lim < f->in_xs + n) {
			if (lim + 1 < full_in || f->max_h_edge) {
				f->in_xs = lim + 1 - n;
				f->in_xe = lim;
			} else {
				f->in_xs = lim + 1 - n - DT_ALIGN;
				f->in_xe = lim - DT_ALIGN;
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
	struct dt_lim o = *lim;

	if (f->en && (!crop || loss)) {
		lim->max = dt_cap(f->in_w, o.max ? o.max + f->l + f->r : 0);
		lim->str = dt_cap(f->in_w, o.str ? o.str + f->r : 0);
		lim->end = dt_cap(f->in_w, o.end ? o.end + f->l : 0);
		if (o.str && o.str < full_out && lim->str >= full_in)
			lim->str = full_in - DT_ALIGN;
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
			f->in_xe = full_in - 1 - DT_ALIGN;
		if (f->in_xe + 1 < full_in && lim->max &&
		    lim->max + f->in_xs < f->in_xe + 1)
			f->in_xe = dt_down(f->in_xs + lim->max - 1);
		if (f->in_xs <= 0 && lim->str && lim->str < f->in_xe + 1)
			f->in_xe = dt_down(lim->str - 1);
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
			f->in_xe = dt_down(f->in_xs + f->in_w - 1);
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
			f->in_xe -= DT_ALIGN;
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
		f->out_xs = max_xe - DT_ALIGN + 1;
		f->out_xe = max_xe;
	}
	f->out_xe = dt_down(f->out_xe);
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
 */
#define CRZ_TAP_SHIFT	15
#define CRZ_ACC_SHIFT	20

static void dt_crz_back(struct dt_ctx *c, struct dt_node *f)
{
	s32 algo = c->cfg->crz_hori_algo;
	s32 step = c->cfg->crz_hori_step;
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
	s32 algo = c->cfg->crz_hori_algo;
	s32 step = c->cfg->crz_hori_step;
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
	case N_CRZ:
		dt_crz_back(c, f);
		break;
	case N_OUT:
		dt_align(f);
		break;
	}
}

static void dt_backward(struct dt_ctx *c)
{
	struct dt_lim lim = {};
	int id;

	for (id = N_OUT; id >= 0; id--) {
		struct dt_node *f = &c->n[id];

		if (id == N_OUT) {
			dt_sink_out(c, f);
			lim.max = f->out_w;
			lim.str = f->out_w;
			lim.end = f->out_w;
			c->sink_bwd_xs = f->out_xs;
			c->sink_bwd_xe = f->out_xe;
		} else {
			const struct dt_node *nx = &c->n[id + 1];

			f->h_end = nx->h_end;
			f->crop_h_end = nx->crop_h_end;
			f->out_xs = nx->in_xs;
			f->out_xe = nx->in_xe;
			f->max_h_edge = nx->max_h_edge;
			/* PGN and CRZ are branch points: they also cap by their own width */
			if (id == N_PGN || id == N_CRZ) {
				lim.max = dt_cap(f->out_w, lim.max);
				lim.str = dt_cap(f->out_w, lim.str);
				lim.end = dt_cap(f->out_w, lim.end);
			}
		}
		dt_back_pre(f, dt_full_in(c, id), dt_full_out(c, id));
		if (f->en)
			dt_back_func(c, id, f);
		dt_back_post(c, f, dt_full_in(c, id), dt_full_out(c, id), &lim);
		if (id == N_CRZ) {
			c->crz_bwd_xs = f->out_xs;
			c->crz_bwd_xe = f->out_xe;
		}
	}
}

static int dt_forward(struct dt_ctx *c)
{
	struct dt_node *in = &c->n[N_IMGI];
	int id, loops = 0;

	for (id = 0; id < N_NUM; id++) {
		struct dt_node *f = &c->n[id];
		s32 full_in = dt_full_in(c, id), full_out = dt_full_out(c, id);

		if (id) {
			const struct dt_node *pv = &c->n[id - 1];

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
			case N_CRZ:
				if (dt_crz_for(c, f))
					return -EINVAL;
				break;
			case N_OUT:
				if (c->sink_bwd_xs < f->in_xs)
					return -EINVAL;
				c->sink_bias = c->sink_bwd_xs - f->in_xs;
				f->out_xs = c->sink_bwd_xs;
				if (f->in_xe > c->sink_bwd_xe)
					f->out_xe = c->sink_bwd_xe;
				else
					f->out_xe = dt_down(f->in_xe);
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
		    (f->out_xe + 1) % DT_ALIGN) {
			in->in_xe -= DT_ALIGN;
			if (in->in_xs > in->in_xe || ++loops > 64)
				return -EINVAL;
			id = -1;
		}
	}
	return 0;
}

/* Module enables in the first three words after a tile's header */
#define DT_EN0_IMGI	BIT(0)
#define DT_EN0_VIPI	BIT(4)
#define DT_EN0_LCEI	BIT(7)
#define DT_EN0_IMG2O	BIT(11)
#define DT_EN0_IMG3O	BIT(13)
#define DT_EN0_UNP	BIT(17)
#define DT_EN0_PGN	BIT(19)
#define DT_EN0_SL2	BIT(20)
#define DT_EN0_UDM	BIT(21)
#define DT_EN0_G2G	BIT(24)
#define DT_EN0_GGM	BIT(25)
#define DT_EN0_G2C	BIT(30)
#define DT_EN0_C42	BIT(31)
#define DT_EN1_NBC	BIT(0)
#define DT_EN1_NBC2	BIT(1)
#define DT_EN1_PCA	BIT(3)
#define DT_EN1_SEEE	BIT(4)
#define DT_EN1_LCE	BIT(5)
#define DT_EN1_NR3D	BIT(6)
#define DT_EN1_SL2B	BIT(7)
#define DT_EN1_SL2C	BIT(8)
#define DT_EN1_SL2D	BIT(9)
#define DT_EN1_CRZ	BIT(13)
#define DT_EN2_DBS2	BIT(0)
#define DT_EN2_OBC2	BIT(1)
#define DT_EN2_RMG2	BIT(2)
#define DT_EN2_BNR2	BIT(3)
#define DT_EN2_RMM2	BIT(4)

/* Words of a tile with every module on: 4 of header, 58 of modules */
#define DT_MAX_WORDS	62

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
		v = cfg->rmg2_hdr ? 2 : 0;
		break;
	case N_UDM:
		v = cfg->udm_bypass ? 0 : 4;
		break;
	case N_C42:
		*l = 2;
		*r = 0;
		return;
	case N_NBC:
		if (cfg->nbc_filter)
			v = cfg->nbc_scale_mode ? 22 : 16;
		break;
	case N_PCA:
		*l = 0;
		*r = cfg->pca_filter ? 2 : 0;
		return;
	case N_SEEE:
		if (cfg->seee_edge)
			v = cfg->seee_edge == 1 ? 4 : 2;
		break;
	case N_NBC2:
		if (cfg->nbc2_mode)
			v = cfg->nbc2_bok ? 40 : 26;
		else if (cfg->nbc2_filter)
			v = nbc2_scale[cfg->nbc2_scale_mode];
		break;
	case N_NR3D:
		v = 4;
		break;
	}
	*l = v;
	*r = v;
}

static bool dt_enabled(const struct mt6797_dip_tile_cfg *cfg, int id)
{
	switch (id) {
	case N_DBS2:
		return cfg->dbs2_en;
	case N_RMG2:
		return cfg->rmg2_en;
	case N_BNR2:
		return cfg->bnr2_en;
	case N_RMM2:
		return cfg->rmm2_en;
	case N_PGN:
		return cfg->pgn_en;
	case N_NBC:
		return cfg->nbc_en;
	case N_PCA:
		return cfg->pca_en;
	case N_SEEE:
		return cfg->seee_en;
	case N_NBC2:
		return cfg->nbc2_en;
	case N_NR3D:
		return cfg->nr3d_en;
	case N_CRZ:
		return cfg->scale;
	}
	return true;
}

static int dt_check(const struct mt6797_dip_tile_cfg *cfg)
{
	if (cfg->width < 64 || cfg->width > 4224 || cfg->width % 2 ||
	    cfg->height < 80 || cfg->height % 2)
		return -EINVAL;
	if (cfg->nr3d_en && !cfg->scale)
		return -EINVAL;
	/* These come from the parameters buffer. */
	if ((cfg->sl2_en || cfg->nbc_en || cfg->nbc2_en || cfg->seee_en) &&
	    (!cfg->sl2_hrz_comp || !cfg->sl2_vrz_comp))
		return -EINVAL;
	if (cfg->lce_en &&
	    (cfg->lce_x + cfg->width > cfg->lce_width ||
	     cfg->lce_y + cfg->height > cfg->lce_height))
		return -EINVAL;
	if (cfg->g2c_shade_en && (!cfg->g2c_shade_xmid ||
				  !cfg->g2c_shade_ymid || !cfg->g2c_shade_var))
		return -EINVAL;
	return 0;
}

static void dt_init(struct dt_ctx *c, const struct mt6797_dip_tile_cfg *cfg)
{
	int id;

	memset(c, 0, sizeof(*c));
	c->cfg = cfg;
	c->w = cfg->width;
	c->h = cfg->height;
	c->ow = cfg->out_width;
	c->oh = cfg->out_height;
	c->ref_xe = -1;

	for (id = 0; id < N_NUM; id++) {
		struct dt_node *f = &c->n[id];

		f->en = dt_enabled(cfg, id);
		f->type = dt_props[id].type;
		f->edge = EDGE_TB;
		if (f->en) {
			f->in_w = dt_props[id].in_w;
			f->out_w = dt_props[id].out_w;
			dt_losses(cfg, id, &f->l, &f->r);
		}
	}
	/* vertical cubic accumulation halves the CRZ output line buffer */
	if (cfg->scale && cfg->crz_vert_algo == 2) {
		c->n[N_CRZ].out_w = TW / 2;
		c->n[N_OUT].in_w = TW / 2;
	}
	/*
	 * A disabled node takes the widths of its neighbours. The first and the
	 * last node are always on.
	 */
	for (id = 1; id < N_NUM - 1; id++) {
		struct dt_node *f = &c->n[id];
		const struct dt_node *pv = f - 1, *nx = f + 1;

		if (f->en)
			continue;
		f->in_w = pv->en ? pv->out_w : 0;
		f->out_w = nx->en ? nx->in_w : 0;
	}
}

static inline u32 dt_inv(s32 xs)
{
	return (xs & 3) ? (BIT(1) | BIT(3)) : 0;
}

/*
 * The part of the luminance grid a tile needs, on one axis: the cells around
 * the pixels @s to @e of @size, with four to spare for the interpolation.
 */
struct dt_lce {
	u32 first, num;		/* cells */
	u32 bias, ofst;		/* first pixel: cells from @first, fraction */
};

static void dt_lce_axis(u32 grid, u32 size, u32 s, u32 e, bool hori,
			struct dt_lce *a)
{
	u32 zoom = mt6797_dip_lce_zoom(grid, size), last;

	a->first = max_t(s32, (zoom * s >> 15) - 3, 0);
	if (hori) {
		a->first &= ~1;
		last = ((zoom * e >> 15) + 4) | 1;
	} else {
		last = ((zoom * e + BIT(14)) >> 15) + 4;
	}
	a->first = min(a->first, grid - 4);
	a->num = min(last, grid - 1) + 1 - a->first;
	s = zoom * s - (a->first << 15);
	a->bias = s >> 15;
	a->ofst = s & (BIT(15) - 1);
}

/*
 * One tile's table: the header, then the words of every enabled module with
 * the values the stock tdr functions compute. Returns the number of words.
 */
/* A radial shading block: x and y offset, size */
static unsigned int dt_sl2(const struct dt_ctx *c, s16 xs, s16 xe, u32 *out)
{
	out[0] = xs * c->cfg->sl2_hrz_comp;
	out[1] = 0;
	out[2] = (xe + 1 - xs) | c->h << 16;
	return 3;
}

static unsigned int dt_tile(const struct dt_ctx *c, bool last, u32 *out)
{
	const struct mt6797_dip_tile_cfg *cfg = c->cfg;
	const struct dt_node *n = c->n;
	const struct dt_node *f;
	struct dt_lce lx, ly;
	unsigned int k = 1;
	u32 bit;

	out[k++] = DT_EN0_IMGI | DT_EN0_UNP | DT_EN0_UDM | DT_EN0_G2G |
		   DT_EN0_GGM | DT_EN0_G2C | DT_EN0_C42 |
		   (cfg->scale ? DT_EN0_IMG2O : DT_EN0_IMG3O) |
		   (cfg->nr3d_en ? DT_EN0_VIPI | DT_EN0_IMG3O : 0) |
		   (cfg->lce_en ? DT_EN0_LCEI : 0) |
		   (cfg->pgn_en ? DT_EN0_PGN : 0) |
		   (cfg->sl2_en ? DT_EN0_SL2 : 0);
	out[k++] = (cfg->nbc_en ? DT_EN1_NBC | DT_EN1_SL2B : 0) |
		   (cfg->nbc2_en ? DT_EN1_NBC2 | DT_EN1_SL2C : 0) |
		   (cfg->pca_en ? DT_EN1_PCA : 0) |
		   (cfg->seee_en ? DT_EN1_SEEE | DT_EN1_SL2D : 0) |
		   (cfg->lce_en ? DT_EN1_LCE : 0) |
		   (cfg->nr3d_en ? DT_EN1_NR3D : 0) |
		   (cfg->scale ? DT_EN1_CRZ : 0);
	out[k++] = (cfg->dbs2_en ? DT_EN2_DBS2 : 0) |
		   (cfg->obc2_en ? DT_EN2_OBC2 : 0) |
		   (cfg->rmg2_en ? DT_EN2_RMG2 : 0) |
		   (cfg->bnr2_en ? DT_EN2_BNR2 : 0) |
		   (cfg->rmm2_en ? DT_EN2_RMM2 : 0);

	/* IMGI: offset, size */
	f = &n[N_IMGI];
	bit = (DT_BPP * f->in_xs) & 31;
	out[k++] = (DT_BPP * f->in_xs - bit) >> 3;
	out[k++] = (((bit + DT_BPP * (f->in_xe + 1 - f->in_xs) + 7) >> 3) - 1) |
		   3 | (c->h - 1) << 16;

	/* LCEI: offset, size. LCE follows G2G, at the columns of UDM's output. */
	if (cfg->lce_en) {
		f = &n[N_G2G];
		dt_lce_axis(MT6797_DIP_LCE_GRID_W, cfg->lce_width,
			    cfg->lce_x + f->in_xs, cfg->lce_x + f->in_xe, true,
			    &lx);
		dt_lce_axis(MT6797_DIP_LCE_GRID_H, cfg->lce_height, cfg->lce_y,
			    cfg->lce_y + c->h - 1, false, &ly);
		out[k++] = lx.first + ly.first * MT6797_DIP_LCE_GRID_W;
		out[k++] = (lx.num - 1) | (ly.num - 1) << 16;
	}

	/* VIPI, 2 bytes a pixel: offset, size */
	if (cfg->nr3d_en) {
		f = &n[N_NR3D];
		out[k++] = 2 * f->in_xs;
		out[k++] = (2 * (f->in_xe + 1 - f->in_xs) - 1) | (c->h - 1) << 16;
	}

	/* IMG2O or IMG3O, 2 bytes a pixel: offset, size, crop */
	f = &n[N_OUT];
	out[k++] = 2 * f->out_xs;
	out[k++] = (2 * (f->out_xe + 1 - f->out_xs) - 1) | (c->oh - 1) << 16;
	out[k++] = c->sink_bias;

	/* The next reference: what NR3D has beyond the last tile's part */
	if (cfg->nr3d_en) {
		out[k++] = 2 * c->ref_xs;
		out[k++] = (2 * (c->ref_xe + 1 - c->ref_xs) - 1) |
			   (c->h - 1) << 16;
		out[k++] = c->ref_xs - n[N_NR3D].out_xs;
	}

	/* UNP: start and end bit */
	f = &n[N_UNP];
	out[k++] = ((f->in_xs * DT_BPP) & 31) |
		   (((f->in_xe + 1) * DT_BPP) & 31) << 16;

	f = &n[N_UDM];
	out[k++] = f->edge;

	/* SL2 follows UDM, its copies go with NBC, NBC2 and SEEE */
	if (cfg->sl2_en)
		k += dt_sl2(c, f->out_xs, f->out_xe, &out[k]);
	f = &n[N_NBC];
	if (cfg->nbc_en)
		k += dt_sl2(c, f->in_xs, f->in_xe, &out[k]);
	f = &n[N_NBC2];
	if (cfg->nbc2_en)
		k += dt_sl2(c, f->in_xs, f->in_xe, &out[k]);
	f = &n[N_SEEE];
	if (cfg->seee_en)
		k += dt_sl2(c, f->out_xs, f->out_xe, &out[k]);

	/* G2C shading: centre, position, step */
	if (cfg->g2c_shade_en) {
		out[k++] = cfg->g2c_shade_xmid | cfg->g2c_shade_ymid << 16;
		out[k++] = n[N_G2C].in_xs;
		out[k++] = cfg->g2c_shade_var;
	} else {
		out[k++] = 0;
		out[k++] = 0;
		out[k++] = 0;
	}

	/* LCE: offset and bias, output size, grid part, edges */
	if (cfg->lce_en) {
		f = &n[N_G2G];
		out[k++] = lx.ofst | lx.bias << 16;
		out[k++] = ly.ofst | ly.bias << 16;
		out[k++] = (f->in_xe + 1 - f->in_xs) | c->h << 16;
		out[k++] = lx.num | ly.num << 16;
		out[k++] = f->edge;
	}

	/*
	 * CRZ: input and output size, luma and chroma integer offsets, then
	 * the horizontal and vertical subpixel offsets of luma and chroma
	 */
	if (cfg->scale) {
		f = &n[N_CRZ];
		out[k++] = (f->in_xe + 1 - f->in_xs) | c->h << 16;
		out[k++] = (f->out_xe + 1 - f->out_xs) | c->oh << 16;
		out[k++] = c->crz_lo & 0xffff;
		out[k++] = c->crz_co & 0xffff;
		out[k++] = c->crz_ls;
		out[k++] = 0;
		out[k++] = c->crz_cs;
		out[k++] = 0;
	}

	/*
	 * NR3D: the part for the statistics, in chroma pixels and without what
	 * the last tile had, then offset and size of the filtered part, edges
	 */
	if (cfg->nr3d_en) {
		u32 w, skip;

		f = &n[N_NR3D];
		w = f->in_xe + 1 - f->in_xs;
		skip = c->ref_xs ? (c->ref_xs - f->out_xs) / 2 + 4 : 0;
		out[k++] = skip;
		out[k++] = (w / 2 - skip) | c->h << 16;
		out[k++] = 0;
		out[k++] = w | c->h << 16;
		out[k++] = f->edge;
	}

	out[k++] = n[N_C42].edge;
	if (cfg->pca_en)
		out[k++] = n[N_PCA].edge;
	if (cfg->seee_en)
		out[k++] = n[N_SEEE].edge;
	if (cfg->nbc_en)
		out[k++] = n[N_NBC].edge;
	if (cfg->nbc2_en) {
		f = &n[N_NBC2];
		out[k++] = (cfg->nbc2_bok ? f->in_xs % 6 : f->in_xs & 3) |
			   (u32)f->edge << 28;
	}
	if (cfg->dbs2_en)
		out[k++] = dt_inv(n[N_DBS2].in_xs) | n[N_DBS2].edge << 16;
	if (cfg->rmg2_en)
		out[k++] = dt_inv(n[N_RMG2].in_xs);
	if (cfg->bnr2_en) {
		f = &n[N_BNR2];
		out[k++] = f->in_xs;
		out[k++] = (f->in_xe - f->in_xs) | (c->h - 1) << 16;
		out[k++] = dt_inv(f->in_xs) | f->edge << 16;
	}
	if (cfg->rmm2_en)
		out[k++] = dt_inv(n[N_RMM2].in_xs) | n[N_RMM2].edge << 16;

	out[0] = n[N_IMGI].edge | (u32)last << 5 | cfg->pixel_id << 6 |
		 n[cfg->scale ? N_CRZ : N_IMGI].edge << 12 | (k - 1) << 16;
	return k;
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
 * Return: 0, -EINVAL for a frame that cannot be tiled, -E2BIG when @words or
 * @tiles is too short.
 */
int mt6797_dip_tile_build(const struct mt6797_dip_tile_cfg *cfg, u32 *words,
			  unsigned int max_words, struct mt6797_dip_tile_info *tiles,
			  unsigned int max_tiles, unsigned int *nwords,
			  unsigned int *ntiles)
{
	struct dt_ctx c;
	unsigned int k = 0;
	bool end;
	int id, ret;

	ret = dt_check(cfg);
	if (ret)
		return ret;
	dt_init(&c, cfg);

	do {
		struct dt_node *in = &c.n[N_IMGI];

		if (c.tile >= max_tiles || k + DT_MAX_WORDS > max_words)
			return -E2BIG;
		dt_backward(&c);
		end = in->h_end;
		c.ref_xs = c.ref_xe + 1;
		ret = dt_forward(&c);
		if (ret)
			return ret;
		c.ref_xe = c.n[N_NR3D].out_xe;
		if (cfg->nr3d_en && (c.n[N_NR3D].out_xs > c.ref_xs ||
				     c.ref_xe < c.ref_xs))
			return -EINVAL;
		tiles[c.tile] = (struct mt6797_dip_tile_info){
			.in_xs = in->in_xs, .in_xe = in->in_xe,
			.in_ys = 0, .in_ye = c.h - 1, .word = k,
		};
		k += dt_tile(&c, end, &words[k]);

		/* tile_update_last_x_y() */
		c.sink_last_xe = c.n[N_OUT].out_xe;
		for (id = 0; id < N_NUM; id++) {
			struct dt_node *f = &c.n[id];

			if (!c.tile || f->in_xe > f->max_last_in_xe)
				f->max_last_in_xe = f->in_xe;
		}
		c.tile++;
	} while (!end);

	*nwords = k;
	*ntiles = c.tile;
	return 0;
}
