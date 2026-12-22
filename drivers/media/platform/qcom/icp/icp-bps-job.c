// SPDX-License-Identifier: GPL-2.0-only
/*
 * A52 (SM7125, Titan170) BPS still job builder.
 *
 * Block packing follows the Pixel 4a BengalOS tools/camera/bps-{demux13,wb13,
 * demosaic36,cc13,gamma16,cst12}.h (SPDX MIT) as ported to Python for the A52
 * in cameras/bps/modules; the descriptor shape follows BengalOS
 * tools/camera/bps-kernel/icp-bps.c.
 */

#include <linux/array_size.h>
#include <linux/build_bug.h>
#include <linux/errno.h>
#include <linux/limits.h>
#include <linux/mm.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "icp-bps-job.h"

static_assert(sizeof(struct icp_bps_template) == 15988);
static_assert(sizeof(struct icp_bps_params) == 708);

/* Word index of each register block in struct icp_bps_template.regs */
#define BPS_REG_LIN		46
#define BPS_REG_DEMUX		75
#define BPS_REG_WB		111
#define BPS_REG_DEMOSAIC	115
#define BPS_REG_CC		117
#define BPS_REG_CST		126
#define BPS_IQ_DEMOSAIC		264

/* Index of the first DMI entry of the patched LUTs */
#define BPS_DMI_LIN		4
#define BPS_DMI_GAMMA		9

#define BPS_CDM_REG_CONT	0x03000000U
#define BPS_CDM_DMI		0x01000000U
#define BPS_CDM_DMI_NEXT	0x00210000U

static const struct {
	u16 reg;
	u16 words;
} bps_reg_blocks[] = {
	{ 0x2268, 46 }, { 0x1868, 16 }, { 0x1a68, 10 }, { 0x1aac, 3 },
	{ 0x1a90, 7 }, { 0x2070, 22 }, { 0x2668, 7 }, { 0x2868, 4 },
	{ 0x2878, 2 }, { 0x2e68, 9 }, { 0x3468, 12 }, { 0x3c68, 48 },
};

static const struct {
	u16 cfg;
	u8 sel;
	u16 bytes;
	u16 at;		/* offset in the LUT buffer */
} bps_dmi[ICP_BPS_NUM_DMI] = {
	{ 0x2208, 1, 256, 0x0000 }, { 0x2208, 2, 256, 0x0100 },
	{ 0x2208, 3, 128, 0x0200 }, { 0x2208, 4, 168, 0x0280 },
	{ 0x1808, 1, 144, 0x1a00 }, { 0x2008, 1, 256, 0x2800 },
	{ 0x2608, 1, 884, 0x3100 }, { 0x2608, 2, 884, 0x3474 },
	{ 0x3008, 1, 512, 0x6900 }, { 0x3208, 1, 256, 0x7a00 },
	{ 0x3208, 2, 256, 0x7b00 }, { 0x3208, 3, 256, 0x7c00 },
	{ 0x3c08, 1, 132, 0x9300 }, { 0x3c08, 2, 68, 0x9384 },
	{ 0x3c08, 3, 68, 0x93c8 }, { 0x3c08, 4, 68, 0x940c },
	{ 0x3c08, 5, 68, 0x9450 }, { 0x3c08, 6, 68, 0x9494 },
};

/* CDM program array after the generic program: type and its DMI list slice */
static const struct {
	u8 type;
	u8 first;
	u8 count;
} bps_programs[] = {
	{ 1, 4, 1 },	/* linearization */
	{ 3, 5, 1 },	/* GIC */
	{ 4, 0, 4 },	/* ABF */
	{ 5, 6, 2 },	/* LSC */
	{ 6, 8, 1 },	/* GTM */
	{ 7, 9, 3 },	/* gamma */
	{ 8, 12, 6 },	/* HNR */
};

#define BPS_PROGRAM_GENERIC	20

int icp_bps_template_check(const void *data, size_t size)
{
	const struct icp_bps_template *t = data;

	if (!data || size != sizeof(*t) ||
	    le32_to_cpu(t->magic) != ICP_BPS_TEMPLATE_MAGIC ||
	    le32_to_cpu(t->version) != ICP_BPS_TEMPLATE_VERSION)
		return -EINVAL;
	return 0;
}

void icp_bps_config_io(__le32 cfg[ICP_BPS_CONFIG_IO_WORDS])
{
	/* 9 ImageDescriptors of 21 words: format, width, height, ..., planes */
	static const struct {
		u16 format, width, height, order, stride, rows, c_rows;
	} port[] = {
		{ 2, ICP_BPS_WIDTH, ICP_BPS_HEIGHT, 1,
		  ICP_BPS_RAW_STRIDE, ICP_BPS_HEIGHT, 0 },
		{ 20, ICP_BPS_WIDTH, ICP_BPS_HEIGHT, 0,
		  ICP_BPS_FULL_STRIDE, ICP_BPS_HEIGHT, ICP_BPS_HEIGHT / 2 },
		{ 10, 1156, 868, 0, ICP_BPS_DS4_STRIDE, 436, 0 },
		{ 10, 290, 218, 0, ICP_BPS_DS16_STRIDE, 112, 0 },
		{ 10, 74, 56, 0, ICP_BPS_DS64_STRIDE, 28, 0 },
	};
	unsigned int i;

	memset(cfg, 0, ICP_BPS_CONFIG_IO_WORDS * sizeof(*cfg));
	for (i = 0; i < ARRAY_SIZE(port); i++) {
		__le32 *d = cfg + 21 * i;

		d[0] = cpu_to_le32(port[i].format);
		d[1] = cpu_to_le32(port[i].width);
		d[2] = cpu_to_le32(port[i].height);
		d[3] = cpu_to_le32(port[i].order);
		d[13] = cpu_to_le32(port[i].stride);
		d[14] = cpu_to_le32(port[i].rows);
		if (port[i].c_rows) {
			d[15] = cpu_to_le32(port[i].stride);
			d[16] = cpu_to_le32(port[i].c_rows);
		}
	}
}

static bool bps_in(const u16 *v, size_t n, u16 min, u16 max)
{
	while (n--)
		if (v[n] < min || v[n] > max)
			return false;
	return true;
}

static bool bps_sin(const s16 *v, size_t n, s16 min, s16 max)
{
	while (n--)
		if (v[n] < min || v[n] > max)
			return false;
	return true;
}

static bool bps_gamma_valid(const u16 *t)
{
	unsigned int i;

	for (i = 0; i < 64; i++) {
		int delta = t[i + 1] - t[i];

		if (t[i] > 1023 || delta < -512 || delta > 511)
			return false;
	}
	return t[64] <= 1024;
}

int icp_bps_params_check(const struct icp_bps_params *p)
{
	const struct icp_bps_demosaic *d = &p->demosaic;

	if (p->valid & ~ICP_BPS_SET_ALL)
		return -EINVAL;
	if (p->valid & ICP_BPS_SET_WB &&
	    (!bps_in(&p->wb.r, 1, 1, 32767) || !bps_in(&p->wb.g, 1, 1, 32767) ||
	     !bps_in(&p->wb.b, 1, 1, 32767)))
		return -ERANGE;
	if (p->valid & ICP_BPS_SET_DEMUX &&
	    (p->demux.black > 4095 ||
	     !bps_in(&p->demux.gain_r, 1, 1, 32767) ||
	     !bps_in(&p->demux.gain_ge, 1, 1, 32767) ||
	     !bps_in(&p->demux.gain_go, 1, 1, 32767) ||
	     !bps_in(&p->demux.gain_b, 1, 1, 32767)))
		return -ERANGE;
	if (p->valid & ICP_BPS_SET_DEMOSAIC &&
	    (d->lambda_g > 255 || d->lambda_rb > 255 || d->noise > 400 ||
	     d->edge_weight < -512 || d->edge_weight > 511 ||
	     d->dir_g > 1 || d->dir_rb > 1 || d->clamp_g > 1 || d->clamp_rb > 1))
		return -ERANGE;
	if (p->valid & ICP_BPS_SET_CC &&
	    (p->cc.q_factor > 3 ||
	     !bps_sin(p->cc.matrix, 9, -2048, 2047) ||
	     !bps_sin(p->cc.offset, 3, -4096, 4095)))
		return -ERANGE;
	if (p->valid & ICP_BPS_SET_CST &&
	    (!bps_sin(p->cst.m, 9, -4096, 4095) ||
	     !bps_sin(p->cst.s, 3, -1024, 1023) ||
	     !bps_in(p->cst.o, 3, 0, 1023) || !bps_in(p->cst.min, 3, 0, 1023) ||
	     !bps_in(p->cst.max, 3, 0, 1023)))
		return -ERANGE;
	if (p->valid & ICP_BPS_SET_LIN &&
	    (!bps_in(&p->lin.knee[0][0], 32, 0, 16383) ||
	     !bps_in(&p->lin.base[0][0], 36, 0, 16383) ||
	     !bps_in(&p->lin.slope[0][0], 36, 0, 16383)))
		return -ERANGE;
	if (p->valid & ICP_BPS_SET_GAMMA &&
	    (!bps_gamma_valid(p->gamma.g) || !bps_gamma_valid(p->gamma.b) ||
	     !bps_gamma_valid(p->gamma.r)))
		return -ERANGE;
	return 0;
}

static int bps_addr_check(u32 iova, u32 size)
{
	if (!iova || !PAGE_ALIGNED(iova) || iova > U32_MAX - size)
		return -ERANGE;
	return 0;
}

static int bps_addrs_check(const struct icp_bps_addrs *a)
{
	if (bps_addr_check(a->raw, ICP_BPS_RAW_SIZE) ||
	    bps_addr_check(a->full, ICP_BPS_FULL_SIZE) ||
	    bps_addr_check(a->ds4, ICP_BPS_DS4_SIZE) ||
	    bps_addr_check(a->ds16, ICP_BPS_DS16_SIZE) ||
	    bps_addr_check(a->ds64, ICP_BPS_DS64_SIZE) ||
	    bps_addr_check(a->fw, ICP_BPS_FW_SIZE) ||
	    bps_addr_check(a->cdm, ICP_BPS_CDM_SIZE) ||
	    bps_addr_check(a->lut, ICP_BPS_LUT_SIZE) ||
	    !a->work_size || a->work_size > ICP_BPS_WORK_MAX)
		return -ERANGE;
	return 0;
}

static void bps_pack_regs(u32 *r, const struct icp_bps_params *p)
{
	unsigned int i;

	if (p->valid & ICP_BPS_SET_WB) {
		r[BPS_REG_WB] = p->wb.g | (u32)p->wb.b << 16;
		r[BPS_REG_WB + 1] = p->wb.r;
		r[BPS_REG_WB + 2] = 0;
		r[BPS_REG_WB + 3] = 0;
	}
	if (p->valid & ICP_BPS_SET_DEMUX) {
		const struct icp_bps_demux *d = &p->demux;
		u32 even = d->gain_ge | (u32)d->gain_go << 16;
		u32 odd = d->gain_b | (u32)d->gain_r << 16;

		/* words 5 and 6 (CFA selects) are the sensor's: template */
		r[BPS_REG_DEMUX] = 1 | (u32)d->black << 4 | (u32)d->black << 20;
		r[BPS_REG_DEMUX + 1] = even;
		r[BPS_REG_DEMUX + 2] = odd;
		r[BPS_REG_DEMUX + 3] = even;
		r[BPS_REG_DEMUX + 4] = odd;
	}
	if (p->valid & ICP_BPS_SET_DEMOSAIC) {
		const struct icp_bps_demosaic *d = &p->demosaic;

		r[BPS_REG_DEMOSAIC] = d->lambda_g | (u32)d->lambda_rb << 16;
		r[BPS_REG_DEMOSAIC + 1] = (d->edge_weight & 1023) |
					  (u32)d->noise << 16;
	}
	if (p->valid & ICP_BPS_SET_CC) {
		const struct icp_bps_cc *c = &p->cc;

		/* hardware rows are G, B, R and columns too */
		for (i = 0; i < 3; i++) {
			unsigned int col = (i + 1) % 3;

			r[BPS_REG_CC + 2 * i] = (c->matrix[3 + col] & 0xfff) |
				(u32)(c->matrix[6 + col] & 0xfff) << 16;
			r[BPS_REG_CC + 2 * i + 1] = c->matrix[col] & 0xfff;
		}
		r[BPS_REG_CC + 6] = (c->offset[1] & 0x1fff) |
				    (u32)(c->offset[2] & 0x1fff) << 16;
		r[BPS_REG_CC + 7] = c->offset[0] & 0x1fff;
		r[BPS_REG_CC + 8] = c->q_factor;
	}
	if (p->valid & ICP_BPS_SET_CST) {
		const struct icp_bps_cst *c = &p->cst;

		for (i = 0; i < 3; i++) {
			u32 *w = &r[BPS_REG_CST + 4 * i];

			w[0] = (c->m[3 * i] & 0x1fff) |
			       (u32)(c->m[3 * i + 1] & 0x1fff) << 16;
			w[1] = c->m[3 * i + 2] & 0x1fff;
			w[2] = (u32)c->o[i] << 16 | (c->s[i] & 0x7ff);
			w[3] = c->min[i] | (u32)c->max[i] << 16;
		}
	}
	if (p->valid & ICP_BPS_SET_LIN) {
		/* register groups are R, Gb, B, Gr */
		static const u8 order[] = { 0, 2, 3, 1 };

		for (i = 0; i < 16; i++) {
			const u16 *k = p->lin.knee[order[i / 4]];
			unsigned int n = 2 * (i % 4);

			r[BPS_REG_LIN + i] = k[n] | (u32)k[n + 1] << 16;
		}
	}
}

static void bps_pack_luts(u8 *lut, const struct icp_bps_params *p)
{
	unsigned int i, c;

	if (p->valid & ICP_BPS_SET_LIN) {
		u8 *w = lut + bps_dmi[BPS_DMI_LIN].at;

		for (i = 0; i < 9; i++)
			for (c = 0; c < 4; c++, w += 4)
				put_unaligned_le32(p->lin.base[c][i] |
						   (u32)p->lin.slope[c][i] << 14, w);
	}
	if (p->valid & ICP_BPS_SET_GAMMA) {
		const u16 *t[] = { p->gamma.g, p->gamma.b, p->gamma.r };

		for (c = 0; c < ARRAY_SIZE(t); c++) {
			u8 *w = lut + bps_dmi[BPS_DMI_GAMMA + c].at;

			for (i = 0; i < 64; i++, w += 4)
				put_unaligned_le32(t[c][i] |
						   (u32)((t[c][i + 1] - t[c][i]) & 1023) << 10, w);
		}
	}
}

static void bps_frame(__le32 *f, const struct icp_bps_addrs *a)
{
	unsigned int i;

	memset(f, 0, ICP_BPS_FRAME_BYTES);
	f[0] = cpu_to_le32(a->raw);
	f[4] = cpu_to_le32(a->full);
	f[5] = cpu_to_le32(a->full + ICP_BPS_FULL_STRIDE * ICP_BPS_HEIGHT);
	f[8] = cpu_to_le32(a->ds4);
	f[12] = cpu_to_le32(a->ds16);
	f[16] = cpu_to_le32(a->ds64);
	f[40] = cpu_to_le32(a->fw + ICP_BPS_WORK_AT);
	f[41] = cpu_to_le32(a->work_size);
	f[42] = cpu_to_le32(a->fw + ICP_BPS_IQ_AT);
	f[43] = cpu_to_le32(a->fw);			/* striping */
	f[44] = cpu_to_le32(a->fw + ICP_BPS_FRAME_AT + 192);
	f[45] = cpu_to_le32(a->request_id);
	f[46] = cpu_to_le32(a->user_arg);
	/* program array: u32 0, u32 count, 6-word entries */
	f[49] = cpu_to_le32(ARRAY_SIZE(bps_programs) + 1);
	f[50] = cpu_to_le32(a->cdm);
	f[51] = cpu_to_le32((ICP_BPS_PROGRAM_BYTES - 1) << 12);
	f[52] = cpu_to_le32(BPS_PROGRAM_GENERIC);
	for (i = 0; i < ARRAY_SIZE(bps_programs); i++) {
		__le32 *e = &f[56 + 6 * i];

		e[0] = cpu_to_le32(a->cdm + ICP_BPS_DMI_AT +
				   12 * bps_programs[i].first);
		e[1] = cpu_to_le32((12 * bps_programs[i].count - 1) << 12);
		e[2] = cpu_to_le32(bps_programs[i].type);
	}
}

/* Writes nothing on error. */
int icp_bps_build(const struct icp_bps_template *tmpl,
		  const struct icp_bps_params *params,
		  const struct icp_bps_addrs *addrs,
		  const struct icp_bps_buffers *out)
{
	u32 regs[ICP_BPS_REG_WORDS];
	u8 *fw, *lut;
	__le32 *cdm, *dmi;
	unsigned int i, n, at;
	int ret;

	if (!tmpl || !params || !addrs || !out || !out->fw || !out->cdm ||
	    !out->lut)
		return -EINVAL;
	ret = icp_bps_params_check(params);
	if (ret)
		return ret;
	ret = bps_addrs_check(addrs);
	if (ret)
		return ret;

	fw = out->fw;
	cdm = out->cdm;
	lut = out->lut;

	memcpy(fw, tmpl->striping, ICP_BPS_STRIPE_BYTES);
	bps_frame((__le32 *)(fw + ICP_BPS_FRAME_AT), addrs);
	memcpy(fw + ICP_BPS_IQ_AT, tmpl->iq, ICP_BPS_IQ_BYTES);
	if (params->valid & ICP_BPS_SET_DEMOSAIC) {
		const struct icp_bps_demosaic *d = &params->demosaic;
		const u32 iq[] = { 1, 0, d->dir_g, d->dir_rb, d->clamp_g,
				   d->clamp_rb };

		for (i = 0; i < ARRAY_SIZE(iq); i++)
			put_unaligned_le32(iq[i], fw + ICP_BPS_IQ_AT +
						  BPS_IQ_DEMOSAIC + 4 * i);
	}

	for (i = 0; i < ICP_BPS_REG_WORDS; i++)
		regs[i] = le32_to_cpu(tmpl->regs[i]);
	bps_pack_regs(regs, params);
	memset(cdm, 0, ICP_BPS_CDM_SIZE);
	for (i = 0, n = 0, at = 0; i < ARRAY_SIZE(bps_reg_blocks); i++) {
		unsigned int j;

		cdm[at++] = cpu_to_le32(BPS_CDM_REG_CONT | bps_reg_blocks[i].words);
		cdm[at++] = cpu_to_le32(bps_reg_blocks[i].reg);
		for (j = 0; j < bps_reg_blocks[i].words; j++)
			cdm[at++] = cpu_to_le32(regs[n++]);
	}

	memset(lut, 0, ICP_BPS_LUT_SIZE);
	dmi = cdm + ICP_BPS_DMI_AT / 4;
	for (i = 0, at = 0; i < ICP_BPS_NUM_DMI; i++) {
		memcpy(lut + bps_dmi[i].at, tmpl->lut + at, bps_dmi[i].bytes);
		at += bps_dmi[i].bytes;
		*dmi++ = cpu_to_le32(BPS_CDM_DMI | (i ? BPS_CDM_DMI_NEXT : 0) |
				     (bps_dmi[i].bytes - 1));
		*dmi++ = cpu_to_le32(addrs->lut + bps_dmi[i].at);
		*dmi++ = cpu_to_le32((u32)bps_dmi[i].sel << 24 | bps_dmi[i].cfg);
	}
	bps_pack_luts(lut, params);
	return 0;
}

#if IS_ENABLED(CONFIG_VIDEO_QCOM_ICP_KUNIT_TEST)
#include "icp-bps-job-test.c"
#endif
