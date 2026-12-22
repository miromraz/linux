// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6797 MDP config generator.
 *
 * MT8183 has the SCP firmware compute the per-tile register values
 * (struct img_config); MT6797 has no such firmware, so this file computes
 * them in the kernel for the path RDMA0 -> RSZ0 -> WROT0: one row of
 * full-height vertical stripes.
 *
 * The tile rules (tile width limits, scaler flags, corner-aligned sampling,
 * WROT rotation/flip addressing) follow the vendor MT6797 libdpframework.
 * The scaler back/forward functions are those of MediaTek's GPL-2.0 MML
 * DpTileScaler.c with the MT6797 flags YUV422 = 0, YUV422_VER_2 = 0,
 * 6N_TAP_CUB_ACC = 1.
 *
 * Scaler back/forward functions: Copyright (c) 2021 MediaTek Inc.
 */

#include <linux/errno.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/string.h>
#include "mtk-mdp3-regs.h"
#include "mtk-mdp3-tile.h"

#define TILE_MAXDIM		0x1fff
#define TILE_MAX_SUBFRMS	IMG_MAX_SUBFRAMES_8183
#define TILE_WROT_ROT_W		512	/* widest tile WROT can turn by 90 */

/* MMSYS_CONFIG routing for RDMA0 -> PRZ0 -> WROT0 */
#define MMSYS_RDMA0_MOUT_EN	0x020
#define MMSYS_PRZ0_MOUT_EN	0x024
#define MMSYS_PRZ0_SEL_IN	0x04c
#define MMSYS_WROT0_SEL_IN	0x060

struct tile_fmt {
	u32 hw, swap;
	u32 bpp;	/* bytes per pixel, plane 0 */
	bool rgb;	/* one RGB plane, otherwise two 4:2:0 planes */
	bool block;	/* 16x32 luma and 16x16 chroma blocks */
};

struct tile_scl {
	u32 mode;	/* 0 6-tap, 1 source accumulation, 2 cubic accumulation */
	s64 step, prec;
	u32 tbl;
};

/* One tile along one axis */
struct tile_win {
	s32 r_is, r_ie;		/* RDMA input */
	s32 r_os, r_oe;		/* RDMA output = RSZ input */
	s32 rbias;
	s32 p_os, p_oe;		/* RSZ output */
	s32 off, sp;		/* RSZ integer/subpixel offset, luma and chroma */
	s32 w_is, w_ie;		/* WROT input */
	s32 w_os, w_oe;		/* WROT output */
	s32 wbias;
};

struct tile_frame {
	bool bypass;
	struct tile_scl h, v;
	s32 rdma_cap, prz_out_cap, wrot_cap;
};

static int tile_get_fmt(u32 c, struct tile_fmt *f)
{
	f->hw = MDP_COLOR_GET_HW_FORMAT(c);
	f->swap = MDP_COLOR_IS_SWAPPED(c);
	f->bpp = MDP_COLOR_BITS_PER_PIXEL(c) / 8;
	f->rgb = MDP_COLOR_IS_RGB(c);
	f->block = MDP_COLOR_IS_BLOCK_MODE(c);

	/* RGB and two-plane 4:2:0 only: the tile limits below are for these */
	if (!f->rgb && (MDP_COLOR_GET_PLANE_COUNT(c) != 2 ||
			MDP_COLOR_GET_H_SUBSAMPLE(c) != 1 ||
			MDP_COLOR_GET_V_SUBSAMPLE(c) != 1))
		return -EINVAL;
	return 0;
}

static s64 tdiv(s64 a, s64 b)
{
	return div64_s64(a, b);	/* truncates toward zero, like C '/' */
}

/* Round m * 2^-k to 24 significant bits, nearest even */
static u64 f32_round(u64 m, int *k)
{
	int e = 0;
	u64 rem, half;

	while ((m >> e) >= (1ULL << 24))
		e++;
	if (!e)
		return m;
	rem = m & ((1ULL << e) - 1);
	half = 1ULL << (e - 1);
	m >>= e;
	if (rem > half || (rem == half && (m & 1)))
		m++;
	*k -= e;
	return m;
}

/*
 * The hardware coefficients expect steps rounded as float32:
 * floor(f32(f32(n / d) + a / 2^as)). Reproduce that exactly in integers;
 * for d <= 8191 the quotient is never close enough to a rounding boundary
 * for double rounding to matter.
 */
static s64 f32_step(u64 n, u64 d, u64 a, int as)
{
	int k = 0;
	u64 m, r;

	while ((n << k) < (d << 23))
		k++;
	m = div64_u64_rem(n << k, d, &r);
	if (2 * r > d || (2 * r == d && (m & 1)))
		m++;
	m = f32_round(m, &k);
	m += a << (k - as);
	m = f32_round(m, &k);
	return m >> k;
}

/* DpEngine_SCL::onConfigFrame, non-PQ path */
static void tile_rsz_axis(u32 n_in, u32 n_out, struct tile_scl *s)
{
	u64 fi = n_in > 1 ? n_in - 1 : 1;
	u64 fo = n_out > 1 ? n_out - 1 : 1;

	if (n_in == n_out) {
		*s = (struct tile_scl){ 0, 0x8000, 0x8000, 0x1b };
	} else if (n_out > n_in) {
		*s = (struct tile_scl){ 0, f32_step(fi << 15, fo, 1, 1),
					0x8000, 0x1b };
	} else {
		s->step = f32_step(fo << 20, fi, 1, 0);
		s->prec = 0x100000;
		if ((u64)(n_out - 1) * 24 < n_in) {
			s->mode = 1;
			s->tbl = 0;
		} else {
			s->mode = 2;
			s->tbl = 0xf;
		}
	}
}

/*
 * The scaler's back functions give the input window that an output window
 * needs, the forward functions the last output column an input window gives
 * and the offset of the first one. Input positions count from the start of
 * the crop rectangle.
 */
static void back_6tap(const struct tile_scl *a, s64 os, s64 oe, s64 in_max,
		      s64 *i_s, s64 *i_e)
{
	s64 t = os * a->step;

	*i_s = t < 3 * a->prec ? 0 : tdiv(t, a->prec) - 3;
	t = oe * a->step + 3 * a->prec;
	*i_e = t > in_max * a->prec ? in_max : tdiv(t, a->prec);
}

static s64 fwd_6tap(const struct tile_scl *a, s64 i_s, s64 i_e, s64 in_max,
		    s64 out_max, s64 bos, struct tile_win *w)
{
	s64 t, o_e = out_max;

	if (i_e != in_max) {
		t = (i_e - 2) * a->prec;
		o_e = tdiv(t, a->step);
		if (o_e * a->step == t)
			o_e--;
	}
	t = bos * a->step - i_s * a->prec;
	w->off = tdiv(t, a->prec);
	w->sp = t - w->off * a->prec;
	if (w->sp < 0) {
		w->off--;
		w->sp += a->prec;
	}
	return min(o_e, out_max);
}

static void back_src_acc(const struct tile_scl *a, s64 os, s64 oe, s64 in_max,
			 s64 *i_s, s64 *i_e)
{
	s64 t = os * a->prec * 2 + a->step;

	*i_s = t <= a->prec ? 0 : tdiv(t - a->prec, 2 * a->step);
	t = oe * a->prec * 2 + a->step + a->prec;
	if (t >= 2 * a->step * in_max) {
		*i_e = in_max;
	} else {
		*i_e = tdiv(t, 2 * a->step);
		if (*i_e * 2 * a->step == t)
			(*i_e)--;
	}
}

static s64 fwd_src_acc(const struct tile_scl *a, s64 i_s, s64 i_e, s64 in_max,
		       s64 out_max, s64 bos, struct tile_win *w)
{
	s64 t, o_e = out_max;

	if (i_e < in_max) {
		t = i_e * a->step + (a->step >> 1);
		o_e = tdiv(t * 2 - a->prec, 2 * a->prec);
	}
	t = bos * a->prec - i_s * a->step;
	w->off = tdiv(t, a->prec);
	w->sp = t - w->off * a->prec;
	return min(o_e, out_max);
}

static void back_cub_acc(const struct tile_scl *a, s64 os, s64 oe, s64 in_max,
			 s64 *i_s, s64 *i_e)
{
	s64 t = os * a->prec;

	*i_s = t < 3 * a->prec ? 0 : tdiv(t - 3 * a->prec, a->step);
	t = oe * a->prec + a->step + 3 * a->prec;
	if (t >= in_max * a->step) {
		*i_e = in_max;
	} else {
		*i_e = tdiv(t, a->step);
		if (*i_e * a->step == t)
			(*i_e)--;
	}
}

static s64 fwd_cub_acc(const struct tile_scl *a, s64 i_s, s64 i_e, s64 in_max,
		       s64 out_max, s64 bos, struct tile_win *w)
{
	s64 t, o_e = out_max;

	if (i_e < in_max)
		o_e = tdiv(i_e * a->step, a->prec) - 3;
	t = bos * a->prec - i_s * a->step;
	w->off = tdiv(t, a->prec);
	w->sp = t - w->off * a->prec;
	return min(o_e, out_max);
}

/* Make (xe + 1) a multiple of c by shrinking (tile_wrot_dma_for / post_x) */
static s32 align_down_end(s32 xe, s32 c)
{
	return c > 1 ? xe - (xe + 1) % c : xe;
}

/*
 * One tile along one axis: backward from the WROT output window to the RDMA
 * input window, then forward again. RDMA reads whole chroma samples or blocks
 * (rc pixels) and drops what is outside the crop rectangle, so that the
 * scaler only sees the rectangle.
 * A cap of 0 means no cap.
 */
static void tile_axis(const struct tile_frame *fr, const struct tile_scl *a,
		      s32 xs_out, s32 crop_s, s32 full_in, s32 full_out,
		      s32 cap_wrot, s32 wc, s32 cap_prz, s32 cap_rdma, s32 rc,
		      struct tile_win *w)
{
	s64 p_is, p_ie, f_p_oe;
	s32 p_os, p_oe, r_os, r_oe, r_is, r_ie;

	/* backward: WROT (in = out), PRZ, RDMA */
	w->w_os = xs_out;
	w->w_oe = full_out - 1;
	if (cap_wrot && w->w_os + cap_wrot <= w->w_oe)
		w->w_oe = align_down_end(w->w_os + cap_wrot - 1, wc);
	p_os = w->w_os;
	p_oe = w->w_oe;
	if (cap_prz && p_os + cap_prz <= p_oe)
		p_oe = p_os + cap_prz - 1;
	if (fr->bypass) {
		p_is = p_os;
		p_ie = p_oe;
	} else if (a->mode == 0) {
		back_6tap(a, p_os, p_oe, full_in - 1, &p_is, &p_ie);
	} else if (a->mode == 1) {
		back_src_acc(a, p_os, p_oe, full_in - 1, &p_is, &p_ie);
	} else {
		back_cub_acc(a, p_os, p_oe, full_in - 1, &p_is, &p_ie);
	}
	r_os = crop_s + p_is;
	r_oe = crop_s + p_ie;
	r_is = r_os - r_os % rc;			/* pre_x alignment */
	r_ie = r_oe + (rc - (r_oe + 1) % rc) % rc;
	if (cap_rdma && r_is + cap_rdma <= r_ie)	/* post_x input cap */
		r_ie = align_down_end(r_is + cap_rdma - 1, rc);

	/* forward: RDMA, PRZ, WROT */
	w->r_is = r_is;
	w->r_ie = r_ie;
	w->r_os = r_os;
	w->rbias = r_os - r_is;
	w->r_oe = min(r_ie, r_oe);
	p_ie = w->r_oe - crop_s;
	if (fr->bypass) {
		f_p_oe = p_ie;
		w->off = 0;
		w->sp = 0;
	} else if (a->mode == 0) {
		f_p_oe = fwd_6tap(a, p_is, p_ie, full_in - 1,
				  full_out - 1, p_os, w);
	} else if (a->mode == 1) {
		f_p_oe = fwd_src_acc(a, p_is, p_ie, full_in - 1,
				     full_out - 1, p_os, w);
	} else {
		f_p_oe = fwd_cub_acc(a, p_is, p_ie, full_in - 1,
				     full_out - 1, p_os, w);
	}
	w->p_os = p_os;
	w->p_oe = min_t(s64, f_p_oe, p_oe);
	w->w_is = p_os;
	w->w_ie = w->p_oe;
	w->wbias = max(0, w->w_os - w->w_is);
	w->w_oe = w->w_ie > w->w_oe ? w->w_oe : align_down_end(w->w_ie, wc);
}

/* WROT VIDO_CTRL: format, swap, rotation, flip, UV_XSEL/YSEL */
static u32 tile_vido_ctrl(const struct tile_fmt *df, u32 rot, bool flip)
{
	u32 v = df->hw | df->swap << 8 | 0x1000 | 0x4000 | (rot / 90) << 20 |
		(u32)flip << 24;
	u32 b;

	if (!df->rgb) {
		switch (rot) {
		case 0:
			b = flip ? 0x10000000 : 0;
			break;
		case 90:
			b = flip ? 0 : 0x40000000;
			break;
		case 180:
			b = 0x40000000 | (flip ? 0 : 0x10000000);
			break;
		default:
			b = 0x10000000 | (flip ? 0x40000000 : 0);
			break;
		}
	} else {
		b = 0xa0000000;
	}
	return v | b;
}

/* DP profile: 0 BT601, 1 BT709, 2 JPEG; others are treated as BT709 */
static u32 tile_dp_prof(u32 prof)
{
	switch (prof) {
	case MDP_YCBCR_PROFILE_BT601:
		return 0;
	case MDP_YCBCR_PROFILE_JPEG:
		return 2;
	default:
		return 1;
	}
}

static inline u32 tile_wh(s32 s, s32 e, s32 ys, s32 ye)
{
	return (u32)(e - s + 1) | (u32)(ye - ys + 1) << 16;
}

static inline void tile_region(struct img_region *r, s32 l, s32 rt, s32 t,
			       s32 b)
{
	r->left = l;
	r->right = rt;
	r->top = t;
	r->bottom = b;
}

/*
 * Lines of the WROT working buffer for a tile of the given width, as in the
 * vendor's MML driver. For 90 and 270 degrees WROT gathers that many lines
 * before it writes a block, and with 0 it stops once its buffer is full. For
 * the other angles 0 makes it overwrite luma lines that are not yet written
 * out, at some widths.
 */
static u32 tile_wrot_lines(bool rgb, u32 w)
{
	u32 max_lines = rgb ? 32 : 64;
	u32 y_size = TILE_WROT_ROT_W * max_lines;
	u32 uv_size = TILE_WROT_ROT_W * (rgb ? 32 : 16);
	u32 blocks = DIV_ROUND_UP(w, y_size / (w * 2) * 2);
	u32 lines = min(round_up(DIV_ROUND_UP(w, blocks), 4), max_lines);

	for (; lines > 4; lines -= 4) {
		u32 uv_w = rgb ? w : w / 2;
		u32 uv_lines = rgb ? lines : lines / 2;

		if (roundup(w, lines) * lines <= y_size &&
		    roundup(uv_w, uv_lines) * uv_lines <= uv_size)
			break;
	}

	return lines;
}

int mdp_tile_gen_config(const struct img_ipi_frameparam *param,
			const struct mdp_tile_ids *ids,
			struct img_config *config)
{
	/* RDMA RGB->YUV and WROT YUV->RGB matrix selects, by profile */
	static const u32 rdma_sel[3] = { 2, 3, 0 };
	static const u32 wrot_sel[3] = { 6, 7, 4 };
	/* WROT YUV->YUV select by [out profile][in profile] */
	static const u32 yuv_sel[3][3] = { { 0, 0xc, 8 }, { 0xd, 0, 9 },
					   { 0xa, 0xb, 0 } };
	const struct img_image_buffer *ib = &param->inputs[0].buffer;
	const struct img_output *out = &param->outputs[0];
	const struct img_image_buffer *ob = &out->buffer;
	struct img_config_8183 *cfg = &config->config_8183;
	struct img_compparam_8183 *rdma = &cfg->components[0];
	struct img_compparam_8183 *rsz = &cfg->components[1];
	struct img_compparam_8183 *wrot = &cfg->components[2];
	struct tile_fmt sf, df;
	struct tile_frame fr;
	struct tile_win xa, ya;
	const struct img_crop *crop = &out->crop;
	s32 src_w = crop->width, src_h = crop->height;
	s32 dst_w = ob->format.width, dst_h = ob->format.height;
	s32 pw, ph, wc, rcx, rcy, xs;
	u32 rot = out->rotation, prof, w, i, n = 0;
	bool flip = out->flags & IMG_CTRL_FLAG_HFLIP;
	u32 sp0, sp1, dp0, dp1;

	if (param->num_inputs != 1 || param->num_outputs != 1)
		return -EINVAL;
	if (tile_get_fmt(ib->format.colorformat, &sf) ||
	    tile_get_fmt(ob->format.colorformat, &df))
		return -EINVAL;
	if (rot != 0 && rot != 90 && rot != 180 && rot != 270)
		return -EINVAL;
	if (src_w < 1 || src_h < 1 || dst_w < 1 || dst_h < 1 ||
	    ib->format.width > TILE_MAXDIM || ib->format.height > TILE_MAXDIM ||
	    dst_w > TILE_MAXDIM || dst_h > TILE_MAXDIM)
		return -EINVAL;
	if (crop->left < 0 || crop->left + src_w > ib->format.width ||
	    crop->top < 0 || crop->top + src_h > ib->format.height ||
	    crop->left_subpix || crop->top_subpix ||
	    crop->width_subpix || crop->height_subpix)
		return -EINVAL;

	sp0 = ib->format.plane_fmt[0].stride;
	sp1 = sf.rgb ? 0 : ib->format.plane_fmt[1].stride;
	dp0 = ob->format.plane_fmt[0].stride;
	dp1 = df.rgb ? 0 : ob->format.plane_fmt[1].stride;

	if (rot == 90 || rot == 270) {
		pw = dst_h;
		ph = dst_w;
	} else {
		pw = dst_w;
		ph = dst_h;
	}

	/* frame: scaler and caps (tile_rdma/prz/wrot_init) */
	memset(&fr, 0, sizeof(fr));
	fr.bypass = pw == src_w && ph == src_h;
	tile_rsz_axis(src_w, pw, &fr.h);
	tile_rsz_axis(src_h, ph, &fr.v);
	fr.rdma_cap = sf.rgb ? 2304 : 576;
	/* 4:2:0 windows are aligned to the chroma samples or the blocks */
	rcx = sf.block ? 16 : sf.rgb ? 1 : 2;
	rcy = sf.block ? 32 : rcx;
	wc = df.rgb ? 1 : 2;
	/* non-PQ path: vertical_first = 0, the cap is on the PRZ output */
	if (!fr.bypass)
		fr.prz_out_cap = fr.v.mode == 0 ? 1088 : 544;
	fr.wrot_cap = (rot == 90 || rot == 270) ? TILE_WROT_ROT_W : 1024;

	memset(cfg, 0, sizeof(*cfg));
	cfg->num_components = 3;

	rdma->type = ids->rdma;
	rsz->type = ids->rsz;
	wrot->type = ids->wrot;
	for (i = 0; i < 3; i++)
		cfg->components[i].num_outputs = 1;

	/* RDMA frame (DpEngine_RDMA::onConfigFrame) */
	rdma->rdma.src_ctrl = sf.hw | sf.swap << 14 | sf.block << 15 | 0x80000 |
			      ((!sf.rgb && !sf.block && df.rgb) ? 0x400 : 0x600);
	rdma->rdma.control = BIT(4) | (sf.block ? 0 : BIT(12));
	for (i = 0; i < (sf.rgb ? 1 : 2); i++) {
		rdma->rdma.iova[i] = ib->iova[i];
		rdma->rdma.iova_end[i] = ib->iova[i] +
					 ib->format.plane_fmt[i].size;
	}
	rdma->rdma.mf_bkgd = sp0;
	rdma->rdma.sf_bkgd = sp1;

	/* colour conversion: the pipe carries YUV in "prof" */
	prof = tile_dp_prof(sf.rgb ? ob->format.ycbcr_prof :
				     ib->format.ycbcr_prof);
	if (sf.rgb)
		rdma->rdma.transform = BIT(16) | rdma_sel[prof] << 24;
	if (df.rgb)
		wrot->wrot.mat_ctrl = BIT(0) | wrot_sel[prof] << 4;
	else if (tile_dp_prof(ob->format.ycbcr_prof) != prof)
		wrot->wrot.mat_ctrl = BIT(0) |
			yuv_sel[tile_dp_prof(ob->format.ycbcr_prof)][prof] << 4;

	/* RSZ frame (DpEngine_SCL::onConfigFrame) */
	rsz->frame.bypass = fr.bypass;
	if (!fr.bypass)
		rsz->rsz.control1 = fr.v.tbl << 21 | fr.h.tbl << 16 |
				    (u32)(src_w < pw) << 4 | fr.h.mode << 5 |
				    fr.v.mode << 7 | 3;
	rsz->rsz.coeff_step_x = fr.h.step;
	rsz->rsz.coeff_step_y = fr.v.step;

	/* WROT frame (DpEngine_WROT::onConfigFrame) */
	wrot->wrot.iova[0] = ob->iova[0];
	if (!df.rgb)
		wrot->wrot.iova[1] = ob->iova[1];
	wrot->wrot.control = tile_vido_ctrl(&df, rot, flip);
	wrot->wrot.stride[0] = dp0;
	wrot->wrot.stride[1] = dp1;
	wrot->wrot.stride[2] = dp1;

	/* vertical: one row of full-height stripes */
	tile_axis(&fr, &fr.v, 0, crop->top, src_h, ph, TILE_MAXDIM, wc, 0,
		  TILE_MAXDIM, rcy, &ya);
	if (ya.w_oe != ph - 1)
		return -EINVAL;

	for (xs = 0; xs < pw; xs = xa.w_oe + 1, n++) {
		struct mdp_rdma_subfrm_8183 *rs = &rdma->rdma.subfrms[n];
		struct mdp_rsz_subfrm_8183 *zs = &rsz->rsz.subfrms[n];
		struct mdp_wrot_subfrm_8183 *ws = &wrot->wrot.subfrms[n];
		struct img_comp_subfrm_8183 *c;
		struct img_mux *set = cfg->ctrls[n].sets;
		s32 row, col, m1;

		if (n == TILE_MAX_SUBFRMS)
			return -E2BIG;
		tile_axis(&fr, &fr.h, xs, crop->left, src_w, pw, fr.wrot_cap,
			  wc, fr.prz_out_cap, fr.rdma_cap, rcx, &xa);
		if (xa.w_oe < xs)
			return -EINVAL;

		/* RDMA */
		c = &rdma->subfrms[n];
		tile_region(&c->in, xa.r_is, xa.r_ie, ya.r_is, ya.r_ie);
		tile_region(&c->out, xa.r_os, xa.r_oe, ya.r_os, ya.r_oe);
		if (sf.block) {
			/* the pitches are those of a row of blocks */
			rs->offset[0] = (ya.r_is >> 5) * sp0 + xa.r_is * 32;
			rs->offset[1] = (ya.r_is >> 5) * sp1 + xa.r_is * 16;
		} else {
			rs->offset[0] = ya.r_is * sp0 + xa.r_is * sf.bpp;
			if (!sf.rgb)
				rs->offset[1] = (ya.r_is >> 1) * sp1 +
						(xa.r_is & ~1);
		}
		rs->src = tile_wh(xa.r_is, xa.r_ie, ya.r_is, ya.r_ie);
		rs->clip = tile_wh(xa.r_os, xa.r_oe, ya.r_os, ya.r_oe);
		rs->clip_ofst = xa.rbias | ya.rbias << 16;

		/* RSZ */
		c = &rsz->subfrms[n];
		tile_region(&c->in, xa.r_os, xa.r_oe, ya.r_os, ya.r_oe);
		tile_region(&c->out, xa.p_os, xa.p_oe, ya.p_os, ya.p_oe);
		c->luma.left = xa.off;
		c->luma.left_subpix = xa.sp;
		c->luma.top = ya.off;
		c->luma.top_subpix = ya.sp;
		c->chroma.left = xa.off;
		c->chroma.left_subpix = xa.sp;
		c->chroma.top = ya.off;
		c->chroma.top_subpix = ya.sp;
		zs->src = rs->clip;
		zs->clip = tile_wh(xa.p_os, xa.p_oe, ya.p_os, ya.p_oe);

		/* WROT: offsets of the tile's first written pixel */
		c = &wrot->subfrms[n];
		tile_region(&c->in, xa.w_is, xa.w_ie, ya.w_is, ya.w_ie);
		tile_region(&c->out, xa.w_os, xa.w_oe, ya.w_os, ya.w_oe);
		ws->src = tile_wh(xa.w_is, xa.w_ie, ya.w_is, ya.w_ie);
		ws->clip = tile_wh(xa.w_os, xa.w_oe, ya.w_os, ya.w_oe);
		ws->clip_ofst = xa.wbias | ya.wbias << 16;
		w = xa.w_oe - xa.w_os + 1;
		ws->main_buf = w << 16 | tile_wrot_lines(df.rgb, w) << 8;
		switch (rot) {
		case 0:
			row = ya.w_os;
			col = flip ? pw - xa.w_os : xa.w_os;
			m1 = flip;
			break;
		case 90:
			row = xa.w_os;
			col = flip ? ya.w_os : ph - ya.w_os;
			m1 = !flip;
			break;
		case 180:
			row = ph - ya.w_os - 1;
			col = flip ? xa.w_os : pw - xa.w_os;
			m1 = !flip;
			break;
		default:
			row = pw - xa.w_os - 1;
			col = flip ? ph - ya.w_os : ya.w_os;
			m1 = flip;
			break;
		}
		ws->offset[0] = dp0 * row + df.bpp * col - m1;
		if (!df.rgb)
			ws->offset[1] = (row >> 1) * dp1 + (col & ~1) - m1;

		/* MMSYS routing, written before and cleared after the tile */
		set[0] = (struct img_mux){ MMSYS_RDMA0_MOUT_EN, 0x1,
					   ids->mmsys_subsys };
		set[1] = (struct img_mux){ MMSYS_PRZ0_MOUT_EN, 0x2,
					   ids->mmsys_subsys };
		set[2] = (struct img_mux){ MMSYS_PRZ0_SEL_IN, 0x1,
					   ids->mmsys_subsys };
		set[3] = (struct img_mux){ MMSYS_WROT0_SEL_IN, 0x0,
					   ids->mmsys_subsys };
		cfg->ctrls[n].num_sets = 4;
	}

	cfg->num_subfrms = n;
	for (i = 0; i < 3; i++)
		cfg->components[i].num_subfrms = n;

	return 0;
}
