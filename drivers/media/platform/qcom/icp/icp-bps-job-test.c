// SPDX-License-Identifier: GPL-2.0-only
/*
 * BPS job builder tests. The byte comparison with stock needs a private blob
 * that is not in the tree (cameras/bps/make_blobs.py writes it); give it to
 * the test kernel with CONFIG_EXTRA_FIRMWARE{,_DIR}. Without it that case is
 * skipped.
 */
#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/firmware.h>

#define BPS_T_GOLDEN	"qcom-icp-test/bps-golden.bin"
#define BPS_T_NATIVE	"qcom-icp-test/bps-native-golden.bin"
#define BPS_T_MFNR	"qcom-icp-test/bps-mfnr-golden%s.bin"
#define BPS_T_FULL	"qcom-icp-test/bps-full-golden.bin"
#define BPS_T_PLAIN	"qcom-icp-test/bps-plain-golden.bin"
#define BPS_T_MAGIC	0x47535042	/* "BPSG" */

/*
 * One captured stock job: what went in and every byte that must come out. The rest of
 * a larger striping (icp_still_mode.bps_more) follows it.
 */
struct icp_bps_golden {
	struct icp_bps_template tmpl;	/* not used: the test loads the installed file */
	u8 addrs[offsetof(struct icp_bps_addrs, reg)];
	u8 params[offsetof(struct icp_bps_params, off)];
	__le32 config_io[ICP_BPS_CONFIG_IO_WORDS];
	u8 frame[ICP_BPS_FRAME_BYTES];
	u8 iq[ICP_BPS_IQ_BYTES];
	u8 striping[ICP_BPS_STRIPE_BYTES];
	u8 program[ICP_BPS_PROGRAM_BYTES];
	u8 dmi[12 * ICP_BPS_NUM_DMI];
	u8 lut[ICP_BPS_LUT_BYTES];
};

static struct icp_bps_addrs icp_bps_t_addrs(void)
{
	/* room for the largest picture */
	return (struct icp_bps_addrs){
		.raw = 0x20000000, .full = 0x28000000, .ds4 = 0x30000000,
		.ds16 = 0x31000000, .ds64 = 0x32000000, .fw = 0x07f10000,
		.cdm = 0x33000000, .lut = 0x34000000, .work_size = 160416,
		.request_id = 7, .user_arg = 9, .reg = 0x35000000,
	};
}

static struct icp_bps_buffers icp_bps_t_buffers(struct kunit *test)
{
	struct icp_bps_buffers b = {
		.fw = kunit_kzalloc(test, ICP_BPS_FW_SIZE, GFP_KERNEL),
		.cdm = kunit_kzalloc(test, ICP_BPS_CDM_SIZE, GFP_KERNEL),
		.lut = kunit_kzalloc(test, ICP_BPS_LUT_SIZE, GFP_KERNEL),
	};

	KUNIT_ASSERT_NOT_NULL(test, b.fw);
	KUNIT_ASSERT_NOT_NULL(test, b.cdm);
	KUNIT_ASSERT_NOT_NULL(test, b.lut);
	return b;
}

/* A template of @mode with every module on; the registers are numbered from @first. */
static struct icp_bps_template *icp_bps_t_template(struct kunit *test,
						   const struct icp_still_mode *mode, u32 first)
{
	static const u16 on[] = { BPS_IQ_LIN, BPS_IQ_GTM, BPS_IQ_HNR, BPS_IQ_PNR };
	struct icp_bps_template *t;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, mode);
	t = kunit_kzalloc(test, sizeof(*t) + mode->bps_more, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	t->magic = cpu_to_le32(ICP_BPS_TEMPLATE_MAGIC);
	t->version = cpu_to_le32(ICP_BPS_TEMPLATE_VERSION);
	if (icp_bps_raw_blocks(mode)) {
		put_unaligned_le32(mode->image[ICP_STILL_RAW].width, t->iq + BPS_IQ_SIZE);
		put_unaligned_le32(mode->image[ICP_STILL_RAW].height, t->iq + BPS_IQ_SIZE + 4);
	}
	for (i = 0; i < ARRAY_SIZE(on); i++)
		put_unaligned_le32(on[i] != BPS_IQ_HNR || bps_hnr(mode), t->iq + on[i]);
	for (i = 0; i < ICP_BPS_REG_WORDS; i++)
		t->regs[i] = cpu_to_le32(first + i);
	return t;
}

static void icp_bps_structure_test(struct kunit *test)
{
	const struct icp_still_mode *mode = &icp_still_modes[0];
	struct icp_bps_template *t = icp_bps_t_template(test, mode, 0x1000);
	struct icp_bps_params *p = kunit_kzalloc(test, sizeof(*p), GFP_KERNEL);
	struct icp_bps_buffers b = icp_bps_t_buffers(test);
	struct icp_bps_addrs a = icp_bps_t_addrs();
	const __le32 *f, *cdm, *dmi;
	unsigned int i, words = 0, lut = 0;

	KUNIT_ASSERT_NOT_NULL(test, p);
	KUNIT_EXPECT_EQ(test, icp_bps_template_check(mode, t, sizeof(*t)), 0);
	KUNIT_EXPECT_EQ(test, icp_bps_template_check(mode, t, sizeof(*t) - 1), -EINVAL);
	/* The tile layout of another size would send the engine out of the buffers. */
	KUNIT_EXPECT_EQ(test, icp_bps_template_check(&icp_still_modes[1], t, sizeof(*t)), -EINVAL);
	t->magic = 0;
	KUNIT_EXPECT_EQ(test, icp_bps_template_check(mode, t, sizeof(*t)), -EINVAL);

	KUNIT_ASSERT_EQ(test, icp_bps_build(mode, t, p, &a, &b), 0);
	f = b.fw + ICP_BPS_FRAME_AT;
	KUNIT_EXPECT_EQ(test, le32_to_cpu(f[5]), a.full + 4624 * 3468);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(f[44]), a.fw + ICP_BPS_FRAME_AT + 192);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(f[49]), 8);

	/* register blocks fill the program exactly, template words in order */
	cdm = b.cdm;
	for (i = 0; i < ARRAY_SIZE(bps_reg_blocks); i++) {
		KUNIT_EXPECT_EQ(test, le32_to_cpu(cdm[0]),
				BPS_CDM_REG_CONT | bps_reg_blocks[i].words);
		KUNIT_EXPECT_EQ(test, le32_to_cpu(cdm[2]), 0x1000 + words);
		words += bps_reg_blocks[i].words;
		cdm += 2 + bps_reg_blocks[i].words;
	}
	KUNIT_EXPECT_EQ(test, words, ICP_BPS_REG_WORDS);
	KUNIT_EXPECT_EQ(test, (void *)cdm - b.cdm, ICP_BPS_PROGRAM_BYTES);

	/* every DMI entry reads inside the LUT buffer, without overlap */
	dmi = b.cdm + ICP_BPS_DMI_AT;
	for (i = 0; i < ICP_BPS_NUM_DMI; i++, dmi += 3) {
		u32 at = le32_to_cpu(dmi[1]) - a.lut;
		u32 len = (le32_to_cpu(dmi[0]) & 0xffff) + 1;

		KUNIT_EXPECT_LE(test, at + len, ICP_BPS_LUT_SIZE);
		if (i)
			KUNIT_EXPECT_GE(test, at,
					bps_dmi[i - 1].at + bps_dmi[i - 1].bytes);
		lut += len;
	}
	KUNIT_EXPECT_EQ(test, lut, ICP_BPS_LUT_BYTES);
}

static void icp_bps_reject_test(struct kunit *test)
{
	const struct icp_still_mode *mode = &icp_still_modes[0];
	struct icp_bps_template *t = icp_bps_t_template(test, mode, 0);
	struct icp_bps_params *p = kunit_kzalloc(test, sizeof(*p), GFP_KERNEL);
	struct icp_bps_buffers b = icp_bps_t_buffers(test);
	struct icp_bps_addrs a = icp_bps_t_addrs();

	KUNIT_ASSERT_NOT_NULL(test, p);
	p->valid = ICP_BPS_SET_ALL + 1;
	KUNIT_EXPECT_EQ(test, icp_bps_build(mode, t, p, &a, &b), -EINVAL);
#define BPS_T_BAD(bit, spoil) do {				\
		memset(p, 0, sizeof(*p));				\
		p->wb = (struct icp_bps_wb){ 1024, 1024, 1024, 0 };	\
		p->demux.gain_r = 1024;					\
		p->demux.gain_ge = 1024;				\
		p->demux.gain_go = 1024;				\
		p->demux.gain_b = 1024;					\
		memset16(&p->lsc.gain[0][0], 1024, 4 * 221);		\
		p->pdpc.exp_ratio = 1024;				\
		p->pdpc.exp_recip = 256;				\
		p->pdpc.rg = 0x80;					\
		p->pdpc.bg = 4096;					\
		p->pdpc.gr = 4096;					\
		p->pdpc.gb = 0x1ffff;					\
		p->valid = (bit);					\
		KUNIT_EXPECT_EQ(test, icp_bps_build(mode, t, p, &a, &b), 0);	\
		(spoil);						\
		KUNIT_EXPECT_EQ(test, icp_bps_build(mode, t, p, &a, &b), -ERANGE); \
	} while (0)
	BPS_T_BAD(ICP_BPS_SET_WB, p->wb.b = 0);
	BPS_T_BAD(ICP_BPS_SET_DEMUX, p->demux.black = 4096);
	BPS_T_BAD(ICP_BPS_SET_DEMOSAIC, p->demosaic.noise = 401);
	BPS_T_BAD(ICP_BPS_SET_CC, p->cc.matrix[8] = 2048);
	BPS_T_BAD(ICP_BPS_SET_CST, p->cst.s[2] = -1025);
	BPS_T_BAD(ICP_BPS_SET_LIN, p->lin.slope[3][8] = 16384);
	BPS_T_BAD(ICP_BPS_SET_GAMMA, p->gamma.r[64] = 1025);
	BPS_T_BAD(ICP_BPS_SET_GAMMA, p->gamma.g[1] = 512);
	BPS_T_BAD(ICP_BPS_SET_LSC, p->lsc.gain[3][220] = 8192);
	BPS_T_BAD(ICP_BPS_SET_LSC, p->lsc.gain[0][0] = 1023);
	BPS_T_BAD(ICP_BPS_SET_BLS, p->bls.scale = 0x20000);
	BPS_T_BAD(ICP_BPS_SET_GTM, p->gtm.base[63] = 0x40000);
	BPS_T_BAD(ICP_BPS_SET_GTM, p->gtm.slope[0] = BIT(25));
	BPS_T_BAD(ICP_BPS_SET_ABF, p->abf.rnr_slope1[0] = 512);
	BPS_T_BAD(ICP_BPS_SET_ABF, p->abf.curve_offset[3] = 128);
	BPS_T_BAD(ICP_BPS_SET_ABF, p->abf.noise[64] = 512);
	BPS_T_BAD(ICP_BPS_SET_PDPC, p->pdpc.cross = 2);
	BPS_T_BAD(ICP_BPS_SET_PDPC, p->pdpc.v9 = 2);
	BPS_T_BAD(ICP_BPS_SET_PDPC, p->pdpc.exp_ratio = 0);
	BPS_T_BAD(ICP_BPS_SET_PDPC, p->pdpc.exp_recip = 0);
	BPS_T_BAD(ICP_BPS_SET_PDPC, p->pdpc.rg = 0x7f);
	BPS_T_BAD(ICP_BPS_SET_PDPC, p->pdpc.bg = 0x20000);
	BPS_T_BAD(ICP_BPS_SET_PDPC, p->pdpc.gr = 0);
	BPS_T_BAD(ICP_BPS_SET_PDPC, p->pdpc.gb = U32_MAX);
	BPS_T_BAD(ICP_BPS_SET_GIC, p->gic.noise[64] = 2049);
	BPS_T_BAD(ICP_BPS_SET_HNR, p->hnr.config[1] = BIT(10));
	BPS_T_BAD(ICP_BPS_SET_HNR, p->hnr.snr[16] = 32);
	BPS_T_BAD(ICP_BPS_SET_GIC_SCALE, p->gic_scale.pnr_scale[3] = 1024);
	BPS_T_BAD(ICP_BPS_SET_GIC_RADIUS, p->gic_radius.r_square_init = BIT(28));
	BPS_T_BAD(ICP_BPS_SET_GIC_RADIUS, p->gic_radius.by = -8193);
	BPS_T_BAD(ICP_BPS_SET_GIC_RADIUS, p->gic_radius.slope[5] = 1024);
	BPS_T_BAD(ICP_BPS_SET_GIC_RADIUS, p->gic_radius.shift[5] = 16);
#undef BPS_T_BAD
	p->valid = 0;
	a.ds64 += 4;
	KUNIT_EXPECT_EQ(test, icp_bps_build(mode, t, p, &a, &b), -ERANGE);
	a = icp_bps_t_addrs();
	a.full = 0xfffff000;
	KUNIT_EXPECT_EQ(test, icp_bps_build(mode, t, p, &a, &b), -ERANGE);
	a = icp_bps_t_addrs();
	a.work_size = ICP_BPS_WORK_MAX + 1;
	KUNIT_EXPECT_EQ(test, icp_bps_build(mode, t, p, &a, &b), -ERANGE);
}

/* The file sets how many tiles the engine runs: all of them have to be in the file. */
static void icp_bps_stripe_bounds_test(struct kunit *test)
{
	static const u16 pass[] = { 8, 212 };
	unsigned int i, j;

	for (i = 0; i < ICP_STILL_NUM_MODES + 2; i++) {
		const struct icp_still_mode *mode = i < ICP_STILL_NUM_MODES ? &icp_still_modes[i] :
						    i == ICP_STILL_NUM_MODES ?
						    &icp_bps_mode_to_plain :
						    &icp_bps_mode_from_plain;
		struct icp_bps_template *t = icp_bps_t_template(test, mode, 0);
		const size_t size = sizeof(*t) + mode->bps_more;
		const u32 slots = (ICP_BPS_STRIPE_BYTES + mode->bps_more - 424) / 376;

		KUNIT_EXPECT_EQ(test, icp_bps_template_check(mode, t, size), 0);
		KUNIT_EXPECT_EQ(test, icp_bps_template_check(mode, t, size + 1), -EINVAL);
		if (mode->bps_more)
			KUNIT_EXPECT_EQ(test, icp_bps_template_check(mode, t, sizeof(*t)),
					-EINVAL);
		for (j = 0; j < ARRAY_SIZE(pass); j++) {
			u8 *p = t->striping + pass[j];

			put_unaligned_le32(424 - pass[j], p + 200);
			put_unaligned_le16(slots, p + 196);
			KUNIT_EXPECT_EQ(test, icp_bps_template_check(mode, t, size), 0);
			put_unaligned_le16(slots + 1, p + 196);
			KUNIT_EXPECT_EQ(test, icp_bps_template_check(mode, t, size), -EINVAL);
			put_unaligned_le16(U16_MAX, p + 196);
			KUNIT_EXPECT_EQ(test, icp_bps_template_check(mode, t, size), -EINVAL);
			put_unaligned_le16(1, p + 196);
			put_unaligned_le32(U32_MAX, p + 200);
			KUNIT_EXPECT_EQ(test, icp_bps_template_check(mode, t, size), -EINVAL);
			put_unaligned_le32(0, p + 200);
			put_unaligned_le16(0, p + 196);
		}
	}
}

/*
 * The per-shot ratios land at 0x1a6c and 0x1a78..0x1a84 and nowhere else in the
 * 0x1a68 run. Synthetic values; stock3/4/6/7 are in the private golden blob.
 */
static void icp_bps_pdpc_ratio_test(struct kunit *test)
{
	const struct icp_still_mode *mode = &icp_still_modes[0];
	struct icp_bps_template *t = icp_bps_t_template(test, mode, 0xa5000000);
	struct icp_bps_params *p = kunit_kzalloc(test, sizeof(*p), GFP_KERNEL);
	struct icp_bps_buffers b = icp_bps_t_buffers(test);
	struct icp_bps_addrs a = icp_bps_t_addrs();
	/* two earlier register blocks and this one, two header words each */
	const unsigned int hdr = 3 * 2;
	const __le32 *cdm;

	KUNIT_ASSERT_NOT_NULL(test, p);
	p->pdpc = (struct icp_bps_pdpc){
		.exp_ratio = 2048, .exp_recip = 128,
		.rg = 2000, .bg = 2500, .gr = 8389, .gb = 0x1ffff,
	};
	p->valid = ICP_BPS_SET_PDPC;
	KUNIT_ASSERT_EQ(test, icp_bps_build(mode, t, p, &a, &b), 0);
	cdm = b.cdm;
	cdm += hdr;
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cdm[62]), 0xa5000000 + 62);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cdm[63]), 2048U << 16 | 128);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cdm[66]), 2000);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cdm[67]), 2500);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cdm[68]), 8389);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cdm[69]), 0x1ffff);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cdm[70]), 0xa5000000 + 70);
}

/*
 * The second green imbalance scale: 0x20b4..0x20c0 and no other word. A
 * userspace that knows only the first 14 blocks keeps the template's values.
 */
static void icp_bps_gic_scale_test(struct kunit *test)
{
	const struct icp_still_mode *mode = &icp_still_modes[0];
	struct icp_bps_template *t = icp_bps_t_template(test, mode, 0xa5000000);
	struct icp_bps_params *p = kunit_kzalloc(test, sizeof(*p), GFP_KERNEL);
	struct icp_bps_buffers b = icp_bps_t_buffers(test);
	struct icp_bps_addrs a = icp_bps_t_addrs();
	/* the run 0x2070 is the sixth of the program; two header words each */
	const unsigned int at = 82 + 6 * 2;
	const __le32 *cdm = b.cdm;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, p);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_bps_params, gic_scale), 3980);
	p->gic_scale = (struct icp_bps_gic_scale){ { 64, 100, 1023, 0 } };

	p->valid = ICP_BPS_SET_GIC;
	KUNIT_ASSERT_EQ(test, icp_bps_build(mode, t, p, &a, &b), 0);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cdm[at - 1]), 0x2070);
	for (i = 0; i < 4; i++)
		KUNIT_EXPECT_EQ(test, le32_to_cpu(cdm[at + (0x20b4 - 0x2070) / 4 + i]),
				0xa5000000 + 82 + 17 + i);

	p->valid = ICP_BPS_SET_GIC_SCALE;
	KUNIT_ASSERT_EQ(test, icp_bps_build(mode, t, p, &a, &b), 0);
	for (i = 0; i < 22; i++) {
		u32 want = 0xa5000000 + 82 + i;

		if (i >= 17 && i < 21)
			want = p->gic_scale.pnr_scale[i - 17];
		KUNIT_EXPECT_EQ(test, le32_to_cpu(cdm[at + i]), want);
	}
}

/* The radius table: 0x2078..0x20b0 and no other word, in the vendor's field layout. */
static void icp_bps_gic_radius_test(struct kunit *test)
{
	const struct icp_still_mode *mode = &icp_still_modes[0];
	struct icp_bps_template *t = icp_bps_t_template(test, mode, 0xa5000000);
	struct icp_bps_params *p = kunit_kzalloc(test, sizeof(*p), GFP_KERNEL);
	struct icp_bps_buffers b = icp_bps_t_buffers(test);
	struct icp_bps_addrs a = icp_bps_t_addrs();
	const unsigned int at = 82 + 6 * 2;
	const __le32 *cdm = b.cdm;
	static const u32 want[15] = {
		0x00100001, 0x00200002, 0x00300003, 0x00400004, 0x00500005, 0x03ff03ff,
		0x04000001, 0x07ff0002, 0x00000003, 0x00010004, 0x00020005, 0x03ff000f,
		/* 4000x3000: -2000, -1500, their squares, 6250000 >> 10 = 6103 and 42 */
		0x38303a24, 6250000, 0x00002a0a,
	};
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, p);
	p->gic_radius = (struct icp_bps_gic_radius){
		.r_square_init = 6250000, .bx = -2000, .by = -1500,
		.r_square_scale = 0x3ffc0 / (6250000 >> 10), .r_square_shift = 10,
		.anchor = { 16, 32, 48, 64, 80, 1023 }, .gain = { 1, 2, 3, 4, 5, 1023 },
		.slope = { -1024, -1, 0, 1, 2, 1023 }, .shift = { 1, 2, 3, 4, 5, 15 },
	};
	p->valid = ICP_BPS_SET_GIC_RADIUS;
	KUNIT_ASSERT_EQ(test, icp_bps_build(mode, t, p, &a, &b), 0);
	for (i = 0; i < 22; i++)
		KUNIT_EXPECT_EQ(test, le32_to_cpu(cdm[at + i]),
				i >= 2 && i < 17 ? want[i - 2] : 0xa5000000 + 82 + i);
}

/* Poison what @valid must rewrite, so that a skipped word fails the compare. */
static void icp_bps_t_poison(struct icp_bps_template *t, u32 valid)
{
	static const struct {
		u32 bit;
		u16 reg, words, dmi, num_dmi;
	} block[] = {
		{ ICP_BPS_SET_WB, BPS_REG_WB, 4 },
		{ ICP_BPS_SET_DEMUX, BPS_REG_DEMUX, 5 },
		{ ICP_BPS_SET_DEMOSAIC, BPS_REG_DEMOSAIC, 2 },
		{ ICP_BPS_SET_CC, BPS_REG_CC, 9 },
		{ ICP_BPS_SET_CST, BPS_REG_CST, 12 },
		{ ICP_BPS_SET_LIN, BPS_REG_LIN, 16, BPS_DMI_LIN, 1 },
		{ ICP_BPS_SET_GAMMA, 0, 0, BPS_DMI_GAMMA, 3 },
		{ ICP_BPS_SET_LSC, 0, 0, BPS_DMI_LSC, 2 },
		{ ICP_BPS_SET_BLS, BPS_REG_BLS, 4 },
		{ ICP_BPS_SET_BLS, BPS_REG_PDPC_BLACK, 1 },
		{ ICP_BPS_SET_GTM, 0, 0, BPS_DMI_GTM, 1 },
		{ ICP_BPS_SET_ABF, BPS_REG_ABF, 42, BPS_DMI_ABF, 4 },
		{ ICP_BPS_SET_PDPC, BPS_REG_PDPC, 2 },
		{ ICP_BPS_SET_PDPC, BPS_REG_PDPC_2, 2 },
		{ ICP_BPS_SET_PDPC, BPS_REG_PDPC_EXP, 1 },
		{ ICP_BPS_SET_PDPC, BPS_REG_PDPC_WB, 4 },
		{ ICP_BPS_SET_GIC, BPS_REG_GIC, 2, BPS_DMI_GIC, 1 },
		{ ICP_BPS_SET_GIC, BPS_REG_GIC_PNR, 1 },
		{ ICP_BPS_SET_GIC_SCALE, BPS_REG_GIC_SCALE, 4 },
		{ ICP_BPS_SET_GIC_RADIUS, BPS_REG_GIC_RADIUS, 15 },
		{ ICP_BPS_SET_HNR, BPS_REG_HNR, 19, BPS_DMI_HNR, 6 },
		{ ICP_BPS_SET_HNR, BPS_REG_HNR_2, 17 },
	};
	unsigned int i, j, at;

	for (i = 0; i < ARRAY_SIZE(block); i++) {
		if (!(valid & block[i].bit))
			continue;
		memset(&t->regs[block[i].reg], 0xa5, 4 * block[i].words);
		for (j = 0, at = 0; j < block[i].dmi + block[i].num_dmi; j++) {
			if (j >= block[i].dmi)
				memset(t->lut + at, 0xa5, bps_dmi[j].bytes);
			at += bps_dmi[j].bytes;
		}
	}
	if (valid & ICP_BPS_SET_DEMOSAIC)
		memset(t->iq + BPS_IQ_DEMOSAIC, 0xa5, 24);
	if (valid & ICP_BPS_SET_PDPC)
		memset(t->iq + BPS_IQ_PDPC_CROSS, 0xa5, 8);
}

/*
 * The sizes against the numbers in the CONFIG_IO and the frame of the stock photos:
 * bytes per plane (a wrong one sends the engine out of the buffer), the chroma offset
 * and the colour order. The two of full resolution are calculated by stock's rules.
 */
static void icp_bps_modes_test(struct kunit *test)
{
	static const struct {
		u32 width, height, bytes[ICP_BPS_NUM_IMAGES], uv, order, ds4[4], ds64[4];
	} want[ICP_STILL_NUM_MODES] = {
		{ 4624, 3468, { 20086656, 24054048, 2092800, 150528, 10752 }, 0xf4b0c0, 1,
		  { 1156, 868, 4800, 436 }, { 74, 56, 384, 28 } },
		{ 4000, 3000, { 15024000, 18000000, 1516032, 110592, 9216 }, 0xb71b00, 1,
		  { 1000, 750, 4032, 376 }, { 64, 48, 384, 24 } },
		{ 3264, 2448, { 9987840, 11985408, 1005312, 76800, 7680 }, 0x79ec00, 0,
		  { 816, 612, 3264, 308 }, { 52, 40, 384, 20 } },
		{ 2576, 1932, { 6244224, 7465248, 655872, 49152, 3072 }, 0x4bf0c0, 1,
		  { 644, 484, 2688, 244 }, { 42, 32, 192, 16 } },
		{ 9248, 6936, { 80235648, 96216192, 8166144, 549120, 43008 }, 0x3d2c300, 1,
		  { 2312, 1734, 9408, 868 }, { 146, 110, 768, 56 } },
		{ 6528, 4896, { 39951360, 47941632, 3995136, 269568, 23040 }, 0x1e7b000, 0,
		  { 1632, 1224, 6528, 612 }, { 102, 78, 576, 40 } },
	};
	struct icp_bps_params *p = kunit_kzalloc(test, sizeof(*p), GFP_KERNEL);
	__le32 *cfg = kunit_kzalloc(test, sizeof(*cfg) * ICP_BPS_CONFIG_IO_WORDS, GFP_KERNEL);
	struct icp_bps_buffers b = icp_bps_t_buffers(test);
	struct icp_bps_addrs a = icp_bps_t_addrs();
	const __le32 *f = b.fw + ICP_BPS_FRAME_AT;
	unsigned int i, j;

	KUNIT_ASSERT_NOT_NULL(test, p);
	KUNIT_ASSERT_NOT_NULL(test, cfg);
	for (i = 0; i < ARRAY_SIZE(want); i++) {
		const struct icp_still_mode *mode =
			icp_still_mode_find(want[i].width, want[i].height);
		struct icp_bps_template *t = icp_bps_t_template(test, mode, 0);

		for (j = 0; j < ICP_BPS_NUM_IMAGES; j++)
			KUNIT_EXPECT_EQ(test, icp_still_size(mode, j), want[i].bytes[j]);
		icp_bps_config_io(mode, cfg);
		KUNIT_EXPECT_EQ(test, le32_to_cpu(cfg[1]), want[i].width);
		KUNIT_EXPECT_EQ(test, le32_to_cpu(cfg[3]), want[i].order);
		KUNIT_EXPECT_EQ(test, le32_to_cpu(cfg[21 + 3]), 0);
		KUNIT_EXPECT_EQ(test, le32_to_cpu(cfg[21 + 16]), want[i].height / 2);
		for (j = 0; j < 4; j++) {
			const unsigned int at = j < 2 ? 1 + j : 11 + j;

			KUNIT_EXPECT_EQ(test, le32_to_cpu(cfg[42 + at]), want[i].ds4[j]);
			KUNIT_EXPECT_EQ(test, le32_to_cpu(cfg[84 + at]), want[i].ds64[j]);
		}
		KUNIT_ASSERT_EQ(test, icp_bps_build(mode, t, p, &a, &b), 0);
		KUNIT_EXPECT_EQ(test, le32_to_cpu(f[5]) - a.full, want[i].uv);
	}
	KUNIT_EXPECT_NULL(test, icp_still_mode_find(4624, 2604));
}

/*
 * The two jobs of a merged photo: the registration image and nothing else in
 * addition for a frame, noise reduction and nothing else for the merged picture.
 */
static void icp_bps_merge_modes_test(struct kunit *test)
{
	const struct icp_still_mode *still = &icp_still_modes[0];
	struct icp_bps_params *p = kunit_kzalloc(test, sizeof(*p), GFP_KERNEL);
	__le32 *cfg = kunit_kzalloc(test, sizeof(*cfg) * ICP_BPS_CONFIG_IO_WORDS, GFP_KERNEL);
	struct icp_bps_buffers b = icp_bps_t_buffers(test);
	struct icp_bps_addrs a = icp_bps_t_addrs();
	const __le32 *f = b.fw + ICP_BPS_FRAME_AT, *cdm = b.cdm;
	struct icp_bps_template *t, *photo = icp_bps_t_template(test, still, 0);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, p);
	KUNIT_ASSERT_NOT_NULL(test, cfg);

	/* A frame: port 7 is the registration image. */
	t = icp_bps_t_template(test, &icp_bps_modes_frame[0], 0);
	KUNIT_EXPECT_EQ(test, icp_bps_template_check(&icp_bps_modes_frame[0], t, sizeof(*t)), 0);
	KUNIT_EXPECT_EQ(test, icp_bps_template_check(still, t, sizeof(*t)), -EINVAL);
	KUNIT_EXPECT_EQ(test, icp_bps_template_check(&icp_bps_modes_frame[0], photo, sizeof(*t)),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, icp_still_num_images(&icp_bps_modes_frame[0]), 6);
	KUNIT_EXPECT_EQ(test, icp_still_size(&icp_bps_modes_frame[0], ICP_STILL_REG), 2918400);
	icp_bps_config_io(&icp_bps_modes_frame[0], cfg);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cfg[147]), 20);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cfg[147 + 16]), 608);
	p->off = ICP_BPS_SET_HNR;
	KUNIT_ASSERT_EQ(test, icp_bps_build(&icp_bps_modes_frame[0], t, p, &a, &b), 0);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(f[28]), a.reg);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(f[29]), a.reg + 1600 * 1216);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(f[49]), 7);
	/* The control does not matter: noise reduction never runs. */
	p->off = 0;
	p->valid = ICP_BPS_SET_HNR;
	KUNIT_ASSERT_EQ(test, icp_bps_build(&icp_bps_modes_frame[0], t, p, &a, &b), 0);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(f[49]), 7);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(b.fw + ICP_BPS_IQ_AT + BPS_IQ_HNR), 0);
	a.reg = 0xffe00000;
	KUNIT_EXPECT_EQ(test, icp_bps_build(&icp_bps_modes_frame[0], t, p, &a, &b), -ERANGE);
	/* Nobody else has that image. */
	KUNIT_EXPECT_EQ(test, icp_bps_build(still, photo, p, &a, &b), 0);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(f[28]), 0);
	a = icp_bps_t_addrs();

	/* The merged picture: other blocks that the caller sets change nothing. */
	t = icp_bps_t_template(test, &icp_bps_modes_merged[0], 0x1000);
	KUNIT_EXPECT_EQ(test, icp_bps_template_check(&icp_bps_modes_merged[0], t, sizeof(*t)), 0);
	KUNIT_EXPECT_EQ(test, icp_bps_template_check(&icp_bps_modes_merged[0], photo, sizeof(*t)),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, icp_still_size(&icp_bps_modes_merged[0], ICP_STILL_RAW), 32331264);
	icp_bps_config_io(&icp_bps_modes_merged[0], cfg);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cfg[0]), 10);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cfg[3]), 0);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cfg[13]), 18624);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cfg[147]), 0);
	p->demosaic.dir_g = 1;
	p->valid = ICP_BPS_SET_HNR | ICP_BPS_SET_LIN | ICP_BPS_SET_GTM | ICP_BPS_SET_DEMOSAIC;
	KUNIT_ASSERT_EQ(test, icp_bps_build(&icp_bps_modes_merged[0], t, p, &a, &b), 0);
	KUNIT_EXPECT_MEMEQ(test, b.fw + ICP_BPS_IQ_AT, t->iq, ICP_BPS_IQ_BYTES);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(f[49]), 2);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(f[51]), 199 << 12);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(f[58]), BPS_HNR);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cdm[1]), 0x3c68);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cdm[200 / 4]), 0);
	p->off = ICP_BPS_SET_HNR;
	KUNIT_EXPECT_EQ(test, icp_bps_build(&icp_bps_modes_merged[0], t, p, &a, &b), -EINVAL);

	/* A photo: off beats the caller's own settings; its tiles need noise reduction. */
	KUNIT_EXPECT_EQ(test, icp_bps_build(still, photo, p, &a, &b), -EINVAL);
	p->off = ICP_BPS_SET_LIN | ICP_BPS_SET_GTM;
	KUNIT_ASSERT_EQ(test, icp_bps_build(still, photo, p, &a, &b), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(b.fw + ICP_BPS_IQ_AT + BPS_IQ_LIN), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(b.fw + ICP_BPS_IQ_AT + BPS_IQ_GTM), 0);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(f[49]), 6);
	for (i = 1; i < 6; i++)
		KUNIT_EXPECT_FALSE(test, le32_to_cpu(f[52 + 6 * i]) == BPS_LIN ||
					 le32_to_cpu(f[52 + 6 * i]) == BPS_GTM);
	p->off = ICP_BPS_SET_WB;
	KUNIT_EXPECT_EQ(test, icp_bps_build(still, photo, p, &a, &b), -EINVAL);
}

/* The register blocks and program types of a job, as bits. */
static void icp_bps_t_program(struct kunit *test, const struct icp_bps_buffers *b,
			      const struct icp_bps_addrs *a, u32 *blocks, u32 *types)
{
	const __le32 *f = b->fw + ICP_BPS_FRAME_AT, *cdm = b->cdm;
	const __le32 *end = cdm + ((le32_to_cpu(f[51]) >> 12) + 1) / 4;
	unsigned int i;

	*blocks = 0;
	*types = 0;
	KUNIT_ASSERT_EQ(test, le32_to_cpu(f[50]), a->cdm);
	while (cdm < end) {
		for (i = 0; i < ARRAY_SIZE(bps_reg_blocks); i++)
			if (le32_to_cpu(cdm[1]) == bps_reg_blocks[i].reg)
				break;
		KUNIT_ASSERT_LT(test, i, ARRAY_SIZE(bps_reg_blocks));
		*blocks |= BIT(i);
		cdm += 2 + bps_reg_blocks[i].words;
	}
	KUNIT_EXPECT_PTR_EQ(test, cdm, end);
	for (i = 1; i < le32_to_cpu(f[49]); i++)
		*types |= BIT(le32_to_cpu(f[52 + 6 * i]));
}

/*
 * The jobs before and after a merge of raws: a plain raw of full size at the right port,
 * each register block and table of a photo in one job of the two, and no word of the
 * other half's settings in the processor's.
 */
static void icp_bps_plain_modes_test(struct kunit *test)
{
	const struct icp_still_mode *still = &icp_still_modes[0];
	const struct icp_still_mode *to = &icp_bps_mode_to_plain, *from = &icp_bps_mode_from_plain;
	struct icp_bps_params *p = kunit_kzalloc(test, sizeof(*p), GFP_KERNEL);
	const size_t bytes = ICP_BPS_CONFIG_IO_WORDS * sizeof(__le32);
	__le32 *cfg = kunit_kzalloc(test, bytes, GFP_KERNEL);
	__le32 *want = kunit_kzalloc(test, bytes, GFP_KERNEL);
	struct icp_bps_buffers b = icp_bps_t_buffers(test);
	struct icp_bps_addrs a = icp_bps_t_addrs();
	const __le32 *f = b.fw + ICP_BPS_FRAME_AT;
	struct icp_bps_template *raw, *picture, *photo;
	u32 blocks[3], types[3];

	KUNIT_ASSERT_NOT_NULL(test, p);
	KUNIT_ASSERT_NOT_NULL(test, cfg);
	KUNIT_ASSERT_NOT_NULL(test, want);
	raw = icp_bps_t_template(test, to, 0x1000);
	picture = icp_bps_t_template(test, from, 0x1000);
	photo = icp_bps_t_template(test, still, 0x1000);

	KUNIT_EXPECT_EQ(test, icp_still_num_images(to), 2);
	KUNIT_EXPECT_EQ(test, icp_still_size(to, ICP_STILL_RAW), 20086656);
	KUNIT_EXPECT_EQ(test, icp_still_size(to, ICP_STILL_NV12), 32072064);
	KUNIT_EXPECT_EQ(test, icp_still_num_images(from), 5);
	KUNIT_EXPECT_EQ(test, icp_still_size(from, ICP_STILL_RAW), 32072064);
	KUNIT_EXPECT_EQ(test, icp_still_size(from, ICP_STILL_NV12), 24054048);
	KUNIT_EXPECT_EQ(test, icp_still_size(from, ICP_STILL_DS4), 2092800);

	/* The packed raw as in a photo, the plain one at port 2 and no other image */
	icp_bps_config_io(still, want);
	memset(want + 21, 0, bytes - 21 * sizeof(*want));
	want[42] = cpu_to_le32(6);
	want[43] = cpu_to_le32(4624);
	want[44] = cpu_to_le32(3468);
	want[55] = cpu_to_le32(9248);
	want[58] = cpu_to_le32(3468);
	icp_bps_config_io(to, cfg);
	KUNIT_EXPECT_MEMEQ(test, cfg, want, bytes);
	/* The pyramid as in a photo, from the plain raw */
	icp_bps_config_io(still, want);
	want[0] = cpu_to_le32(6);
	want[13] = cpu_to_le32(9248);
	icp_bps_config_io(from, cfg);
	KUNIT_EXPECT_MEMEQ(test, cfg, want, bytes);

	/* A template of another job, or cut short */
	KUNIT_EXPECT_EQ(test, icp_bps_template_check(to, raw, sizeof(*raw) + 10528), 0);
	KUNIT_EXPECT_EQ(test, icp_bps_template_check(to, raw, sizeof(*raw)), -EINVAL);
	KUNIT_EXPECT_EQ(test, icp_bps_template_check(still, raw, sizeof(*raw)), -EINVAL);
	KUNIT_EXPECT_EQ(test, icp_bps_template_check(from, raw, sizeof(*raw)), -EINVAL);
	KUNIT_EXPECT_EQ(test, icp_bps_template_check(from, picture, sizeof(*raw)), 0);
	KUNIT_EXPECT_EQ(test, icp_bps_template_check(still, picture, sizeof(*raw)), -EINVAL);
	KUNIT_EXPECT_EQ(test, icp_bps_template_check(from, photo, sizeof(*raw)), -EINVAL);

	put_unaligned_le32(0, raw->iq + BPS_IQ_GTM);
	put_unaligned_le32(0, picture->iq + BPS_IQ_LIN);
	p->demosaic.dir_g = 1;
	p->valid = ICP_BPS_SET_LIN | ICP_BPS_SET_GTM | ICP_BPS_SET_DEMOSAIC;
	KUNIT_ASSERT_EQ(test, icp_bps_build(to, raw, p, &a, &b), 0);
	icp_bps_t_program(test, &b, &a, &blocks[0], &types[0]);
	KUNIT_EXPECT_MEMEQ(test, b.fw + ICP_BPS_IQ_AT, raw->iq, ICP_BPS_IQ_BYTES);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(f[0]), a.raw);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(f[8]), a.full);
	KUNIT_EXPECT_EQ(test, f[4] | f[5] | f[12] | f[16] | f[28] | f[29], 0);
	KUNIT_ASSERT_EQ(test, icp_bps_build(from, picture, p, &a, &b), 0);
	icp_bps_t_program(test, &b, &a, &blocks[1], &types[1]);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(b.fw + ICP_BPS_IQ_AT + BPS_IQ_LIN), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(b.fw + ICP_BPS_IQ_AT + BPS_IQ_DEMOSAIC + 8), 1);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(f[0]), a.raw);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(f[5]), a.full + 4624 * 3468);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(f[8]), a.ds4);
	KUNIT_ASSERT_EQ(test, icp_bps_build(still, photo, p, &a, &b), 0);
	icp_bps_t_program(test, &b, &a, &blocks[2], &types[2]);
	KUNIT_EXPECT_EQ(test, blocks[0], GENMASK(6, 0));
	KUNIT_EXPECT_EQ(test, blocks[0] & blocks[1], 0);
	KUNIT_EXPECT_EQ(test, blocks[0] | blocks[1], blocks[2]);
	KUNIT_EXPECT_EQ(test, types[0],
			BIT(BPS_LIN) | BIT(BPS_GIC) | BIT(BPS_ABF) | BIT(BPS_LSC));
	KUNIT_EXPECT_EQ(test, types[0] & types[1], 0);
	KUNIT_EXPECT_EQ(test, types[0] | types[1], types[2]);

	/* Each template has the tiles for its filters: green balance here, noise there. */
	p->off = ICP_BPS_SET_GIC_SCALE;
	KUNIT_EXPECT_EQ(test, icp_bps_build(to, raw, p, &a, &b), -EINVAL);
	KUNIT_EXPECT_EQ(test, icp_bps_build(from, picture, p, &a, &b), 0);
	p->off = ICP_BPS_SET_HNR;
	KUNIT_EXPECT_EQ(test, icp_bps_build(to, raw, p, &a, &b), 0);
	KUNIT_EXPECT_EQ(test, icp_bps_build(from, picture, p, &a, &b), -EINVAL);
}

/* No two buffers of a job may share a byte; they may touch. */
static void icp_bps_overlap_test(struct kunit *test)
{
	static const struct icp_still_mode * const modes[] = {
		&icp_bps_mode_to_plain, &icp_bps_mode_from_plain,
	};
	static const u8 word[] = {
		offsetof(struct icp_bps_addrs, raw) / 4, offsetof(struct icp_bps_addrs, full) / 4,
		offsetof(struct icp_bps_addrs, ds4) / 4, offsetof(struct icp_bps_addrs, ds16) / 4,
		offsetof(struct icp_bps_addrs, ds64) / 4, offsetof(struct icp_bps_addrs, reg) / 4,
		offsetof(struct icp_bps_addrs, fw) / 4, offsetof(struct icp_bps_addrs, cdm) / 4,
		offsetof(struct icp_bps_addrs, lut) / 4,
	};
	struct icp_bps_params *p = kunit_kzalloc(test, sizeof(*p), GFP_KERNEL);
	struct icp_bps_buffers b = icp_bps_t_buffers(test);
	unsigned int i, j, k;

	KUNIT_ASSERT_NOT_NULL(test, p);
	for (i = 0; i < ARRAY_SIZE(modes); i++) {
		struct icp_bps_template *t = icp_bps_t_template(test, modes[i], 0);
		const unsigned int num = icp_still_num_images(modes[i]);

		for (j = 0; j < ARRAY_SIZE(word); j++) {
			for (k = 0; k < j; k++) {
				struct icp_bps_addrs a = icp_bps_t_addrs();
				u32 *w = (u32 *)&a;
				bool used = (j >= ICP_BPS_MAX_IMAGES || j < num) &&
					    (k >= ICP_BPS_MAX_IMAGES || k < num);

				w[word[j]] = w[word[k]];
				KUNIT_EXPECT_EQ_MSG(test, icp_bps_build(modes[i], t, p, &a, &b),
						    used ? -EINVAL : 0, "mode %u: %u, %u", i, j, k);
			}
		}
	}
	for (i = 0; i < ARRAY_SIZE(modes); i++) {
		struct icp_bps_template *t = icp_bps_t_template(test, modes[i], 0);
		struct icp_bps_addrs a = icp_bps_t_addrs();

		a.full = a.raw + PAGE_ALIGN(icp_still_size(modes[i], ICP_STILL_RAW));
		KUNIT_EXPECT_EQ(test, icp_bps_build(modes[i], t, p, &a, &b), 0);
		a.full -= PAGE_SIZE;
		KUNIT_EXPECT_EQ(test, icp_bps_build(modes[i], t, p, &a, &b), -EINVAL);
		/* The end of the plain raw, far behind that of the DS4 plane */
		a = icp_bps_t_addrs();
		a.lut = (i == 0 ? a.full : a.raw) + round_down(32072064, PAGE_SIZE);
		KUNIT_EXPECT_EQ(test, icp_bps_build(modes[i], t, p, &a, &b), -EINVAL);
		a.lut += PAGE_SIZE;
		KUNIT_EXPECT_EQ(test, icp_bps_build(modes[i], t, p, &a, &b), 0);
	}
}

/*
 * The noise filter of the green balance: the template decides, and a job that wants
 * the other state is refused instead of being run with the wrong one. Its settings
 * stay, as in stock's photo of the ultra-wide camera.
 */
static void icp_bps_pnr_test(struct kunit *test)
{
	const struct icp_still_mode *mode = icp_still_mode_find(4000, 3000);
	struct icp_bps_template *t = icp_bps_t_template(test, mode, 0x1000);
	struct icp_bps_params *p = kunit_kzalloc(test, sizeof(*p), GFP_KERNEL);
	struct icp_bps_buffers b = icp_bps_t_buffers(test);
	struct icp_bps_addrs a = icp_bps_t_addrs();
	u8 *iq = b.fw + ICP_BPS_IQ_AT;
	const __le32 *cdm = b.cdm;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, p);
	p->valid = ICP_BPS_SET_GIC_SCALE;
	for (i = 0; i < 4; i++)
		p->gic_scale.pnr_scale[i] = 80 + i;
	KUNIT_EXPECT_TRUE(test, icp_bps_template_fits(mode, t, 0));
	KUNIT_ASSERT_EQ(test, icp_bps_build(mode, t, p, &a, &b), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(iq + BPS_IQ_PNR), 1);
	p->off = ICP_BPS_SET_GIC_SCALE;
	KUNIT_EXPECT_FALSE(test, icp_bps_template_fits(mode, t, p->off));
	KUNIT_EXPECT_EQ(test, icp_bps_build(mode, t, p, &a, &b), -EINVAL);

	put_unaligned_le32(0, t->iq + BPS_IQ_PNR);
	memset(b.cdm, 0, ICP_BPS_CDM_SIZE);
	KUNIT_ASSERT_EQ(test, icp_bps_build(mode, t, p, &a, &b), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(iq + BPS_IQ_PNR), 0);
	for (i = 0; i < ICP_BPS_PROGRAM_BYTES / 4 && le32_to_cpu(cdm[i]) != 80; i++)
		;
	KUNIT_ASSERT_LT(test, i + 3, ICP_BPS_PROGRAM_BYTES / 4);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(cdm[i + 3]), 83);
	p->off = 0;
	KUNIT_EXPECT_EQ(test, icp_bps_build(mode, t, p, &a, &b), -EINVAL);

	/* A merged picture has no green balance: either is good. */
	t = icp_bps_t_template(test, &icp_bps_modes_merged[0], 0x1000);
	KUNIT_EXPECT_EQ(test, icp_bps_build(&icp_bps_modes_merged[0], t, p, &a, &b), 0);
	p->off = ICP_BPS_SET_GIC_SCALE;
	KUNIT_EXPECT_EQ(test, icp_bps_build(&icp_bps_modes_merged[0], t, p, &a, &b), 0);
}

/* What stock leaves out for front (no linearization) and macro (no GTM either). */
static void icp_bps_modules_off_test(struct kunit *test)
{
	static const struct {
		u32 width, height;
		u16 list[7][2];		/* type, DMI list offset */
	} want[] = {
		{ 3264, 2448, { { 3, 0x30 }, { 4, 0 }, { 5, 0x3c }, { 6, 0x54 }, { 7, 0x60 },
				{ 8, 0x84 } } },
		{ 2576, 1932, { { 3, 0x30 }, { 4, 0 }, { 5, 0x3c }, { 7, 0x54 }, { 8, 0x78 } } },
	};
	struct icp_bps_params *p = kunit_kzalloc(test, sizeof(*p), GFP_KERNEL);
	struct icp_bps_buffers b = icp_bps_t_buffers(test);
	struct icp_bps_addrs a = icp_bps_t_addrs();
	const __le32 *f = b.fw + ICP_BPS_FRAME_AT, *cdm = b.cdm;
	unsigned int i, j;

	KUNIT_ASSERT_NOT_NULL(test, p);
	for (i = 0; i < ARRAY_SIZE(want); i++) {
		const struct icp_still_mode *mode =
			icp_still_mode_find(want[i].width, want[i].height);
		struct icp_bps_template *t = icp_bps_t_template(test, mode, 0x1000);

		put_unaligned_le32(0, t->iq + BPS_IQ_LIN);
		if (i)
			put_unaligned_le32(0, t->iq + BPS_IQ_GTM);
		p->valid = 0;
		KUNIT_ASSERT_EQ(test, icp_bps_build(mode, t, p, &a, &b), 0);
		/* 0x2268 is followed by 0x1a68: no run at 0x1868 */
		KUNIT_EXPECT_EQ(test, le32_to_cpu(cdm[48 + 1]), 0x1a68);
		KUNIT_EXPECT_EQ(test, le32_to_cpu(cdm[48 + 2]), 0x1000 + 46 + 16);
		KUNIT_EXPECT_EQ(test, le32_to_cpu(f[51]), 767 << 12);
		KUNIT_EXPECT_EQ(test, le32_to_cpu(cdm[768 / 4]), 0);
		for (j = 0; j < ARRAY_SIZE(want[i].list) && want[i].list[j][0]; j++) {
			KUNIT_EXPECT_EQ(test, le32_to_cpu(f[56 + 6 * j]),
					a.cdm + ICP_BPS_DMI_AT + want[i].list[j][1]);
			KUNIT_EXPECT_EQ(test, le32_to_cpu(f[58 + 6 * j]), want[i].list[j][0]);
		}
		KUNIT_EXPECT_EQ(test, le32_to_cpu(f[49]), j + 1);
		KUNIT_EXPECT_EQ(test, le32_to_cpu(f[56 + 6 * j]), 0);
		/* A caller's settings turn both on. */
		p->valid = ICP_BPS_SET_LIN | ICP_BPS_SET_GTM;
		KUNIT_ASSERT_EQ(test, icp_bps_build(mode, t, p, &a, &b), 0);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(b.fw + ICP_BPS_IQ_AT + BPS_IQ_LIN), 1);
		KUNIT_EXPECT_EQ(test, get_unaligned_le32(b.fw + ICP_BPS_IQ_AT + BPS_IQ_GTM), 1);
		KUNIT_EXPECT_EQ(test, le32_to_cpu(f[49]), 8);
		KUNIT_EXPECT_EQ(test, le32_to_cpu(cdm[48 + 1]), 0x1868);
	}
}

/* The template as it is installed, not the recording's own: what the node would load. */
static int icp_bps_t_installed(struct device *dev, const struct icp_still_mode *mode, u32 off,
			       struct icp_bps_template *t)
{
	const char *name = off & ICP_BPS_SET_GIC_SCALE ? mode->bps_fw_no_pnr : mode->bps_fw;
	const struct firmware *fw;
	int ret = name ? firmware_request_nowarn(&fw, name, dev) : -EINVAL;

	if (ret)
		return ret;
	ret = icp_bps_template_check(mode, fw->data, fw->size);
	if (!ret)
		memcpy(t, fw->data, fw->size);
	release_firmware(fw);
	return ret;
}

/* modes: those of the jobs in the blob, or NULL for photos of any size */
static void icp_bps_t_stock(struct kunit *test, const char *name,
			    const struct icp_still_mode * const *modes, unsigned int num_modes)
{
	const struct icp_bps_golden *g;
	struct icp_bps_addrs addrs = {};
	const struct firmware *fw;
	struct icp_bps_params *p;
	struct icp_bps_template *t;
	struct icp_bps_buffers b;
	__le32 *cfg;
	struct device *dev;
	unsigned int i, j, n, at;

	t = kunit_kzalloc(test, sizeof(*t) + ICP_BPS_MORE_MAX, GFP_KERNEL);
	p = kunit_kzalloc(test, sizeof(*p), GFP_KERNEL);
	cfg = kunit_kzalloc(test, sizeof(g->config_io), GFP_KERNEL);
	b = icp_bps_t_buffers(test);
	KUNIT_ASSERT_NOT_NULL(test, t);
	KUNIT_ASSERT_NOT_NULL(test, p);
	KUNIT_ASSERT_NOT_NULL(test, cfg);
	dev = kunit_device_register(test, "icp-bps-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	if (firmware_request_nowarn(&fw, name, dev))
		kunit_skip(test, "no private golden blob");

	/* no assertions past this point: they would leak fw */
	n = fw->size > 8 && get_unaligned_le32(fw->data) == BPS_T_MAGIC ?
	    get_unaligned_le32(fw->data + 4) : 0;
	if (!n || fw->size < 8 + n * sizeof(*g) || (modes && n != num_modes)) {
		KUNIT_FAIL(test, "malformed private blob");
		n = 0;
	}
	g = (const void *)(fw->data + 8);

	for (i = 0; i < n; i++) {
		const struct icp_still_mode *mode;

		if ((const u8 *)(g + 1) > fw->data + fw->size) {
			KUNIT_FAIL(test, "job %u is not in the blob", i);
			break;
		}

		memcpy(&addrs, g->addrs, sizeof(g->addrs));
		memcpy(p, g->params, sizeof(g->params));
		mode = icp_still_mode_find(get_unaligned_le32(g->iq + BPS_IQ_SIZE),
					   get_unaligned_le32(g->iq + BPS_IQ_SIZE + 4));
		p->off = 0;
		if (modes) {
			mode = modes[i];
			addrs.reg = get_unaligned_le32(g->frame + 4 * 28);
			p->off = mode->merged || mode->blocks ? 0 : ICP_BPS_SET_HNR;
		}
		if (!mode) {
			KUNIT_FAIL(test, "job %u: unknown picture size", i);
			break;
		}
		if ((const u8 *)(g + 1) + mode->bps_more > fw->data + fw->size) {
			KUNIT_FAIL(test, "job %u: tiles are missing", i);
			break;
		}
		/* Stock had the noise filter of the green balance off (ultra-wide). */
		if (icp_bps_raw_blocks(mode) && !get_unaligned_le32(g->iq + BPS_IQ_PNR))
			p->off |= ICP_BPS_SET_GIC_SCALE;
		KUNIT_EXPECT_EQ(test, icp_bps_t_installed(dev, mode, p->off, t), 0);
		icp_bps_config_io(mode, cfg);
		/* Front and macro run without linearization, macro without GTM. */
		if (!modes)
			KUNIT_EXPECT_EQ(test, p->valid | ICP_BPS_SET_LIN | ICP_BPS_SET_GTM,
					ICP_BPS_SET_ALL);
		else if (mode->blocks)
			KUNIT_EXPECT_EQ(test, p->valid, mode->blocks == ICP_BPS_BLOCKS_PICTURE ?
					ICP_BPS_SET_PICTURE : ICP_BPS_SET_ALL &
					~(ICP_BPS_SET_PICTURE | ICP_BPS_SET_GIC_RADIUS));
		else
			KUNIT_EXPECT_EQ(test, mode->merged ? p->valid :
					p->valid | ICP_BPS_SET_LIN | ICP_BPS_SET_GTM,
					mode->merged ? ICP_BPS_SET_HNR :
					ICP_BPS_SET_ALL & ~ICP_BPS_SET_HNR);
		icp_bps_t_poison(t, p->valid);
		KUNIT_EXPECT_EQ(test, icp_bps_build(mode, t, p, &addrs, &b), 0);
		/* Stock's merged photos are Cr first in memory, ours Cb first as everywhere. */
		if (modes && !mode->blocks)
			cfg[21 + 6] = cpu_to_le32(1);
		KUNIT_EXPECT_MEMEQ(test, cfg, g->config_io, sizeof(g->config_io));
		KUNIT_EXPECT_MEMEQ(test, b.fw + ICP_BPS_FRAME_AT, g->frame,
				   sizeof(g->frame));
		KUNIT_EXPECT_MEMEQ(test, b.fw + ICP_BPS_IQ_AT, g->iq,
				   sizeof(g->iq));
		KUNIT_EXPECT_MEMEQ(test, b.fw, g->striping, sizeof(g->striping));
		KUNIT_EXPECT_MEMEQ(test, b.fw + sizeof(g->striping), g + 1, mode->bps_more);
		KUNIT_EXPECT_MEMEQ(test, b.cdm, g->program, sizeof(g->program));
		KUNIT_EXPECT_MEMEQ(test, b.cdm + ICP_BPS_DMI_AT, g->dmi,
				   sizeof(g->dmi));
		for (j = 0, at = 0; j < ICP_BPS_NUM_DMI; j++) {
			/* (the tables of a module that is off are zero in the blob) */
			KUNIT_EXPECT_MEMEQ(test, b.lut + bps_dmi[j].at,
					   g->lut + at, bps_dmi[j].bytes);
			at += bps_dmi[j].bytes;
		}
		kunit_info(test, "stock job %u (%ux%u, request %u) compared\n", i,
			   mode->image[0].width, mode->image[0].height, addrs.request_id);
		g = (const void *)(g + 1) + mode->bps_more;
	}
	if (n)
		KUNIT_EXPECT_PTR_EQ(test, (const u8 *)g, fw->data + fw->size);
	release_firmware(fw);
}

/* Main camera. */
static void icp_bps_stock_test(struct kunit *test)
{
	icp_bps_t_stock(test, BPS_T_GOLDEN, NULL, 0);
}

/* One photo each of the ultra-wide, the front and the macro camera. */
static void icp_bps_stock_native_test(struct kunit *test)
{
	icp_bps_t_stock(test, BPS_T_NATIVE, NULL, 0);
}

/* The merged photos in each size of icp_still_modes that has them. */
static const char * const icp_bps_t_mf[ICP_MF_NUM_MODES] = {
	"", "-4000x3000", "-3264x2448", "-2576x1932",
};

static void icp_bps_t_mf_desc(const char * const *size, char *desc)
{
	strscpy(desc, **size ? *size + 1 : "4624x3468", KUNIT_PARAM_DESC_SIZE);
}

KUNIT_ARRAY_PARAM(icp_bps_t_mf, icp_bps_t_mf, icp_bps_t_mf_desc);

/* The BPS jobs of three frames and of the merged picture; one template serves all frames. */
static void icp_bps_stock_mfnr_test(struct kunit *test)
{
	const char * const *size = test->param_value;
	const struct icp_still_mode *frame = &icp_bps_modes_frame[size - icp_bps_t_mf];
	const struct icp_still_mode * const modes[] = {
		frame, frame, frame, &icp_bps_modes_merged[size - icp_bps_t_mf],
	};
	char name[64];

	scnprintf(name, sizeof(name), BPS_T_MFNR, *size);
	icp_bps_t_stock(test, name, modes, ARRAY_SIZE(modes));
}

/*
 * Main and front camera in full resolution. No recording has them: recorded jobs with
 * stock's layout code and settings for the larger picture.
 */
static void icp_bps_stock_full_test(struct kunit *test)
{
	icp_bps_t_stock(test, BPS_T_FULL, NULL, 0);
}

/*
 * The jobs around a merge of raws, the first one also without the noise filter of the
 * green balance: the separate program of cameras/bps/ideal-1227, whose CONFIG_IO, tiles
 * and settings were compared with stock's own code.
 */
static void icp_bps_stock_plain_test(struct kunit *test)
{
	static const struct icp_still_mode * const modes[] = {
		&icp_bps_mode_to_plain, &icp_bps_mode_to_plain, &icp_bps_mode_from_plain,
	};

	icp_bps_t_stock(test, BPS_T_PLAIN, modes, ARRAY_SIZE(modes));
}

static struct kunit_case icp_bps_job_cases[] = {
	KUNIT_CASE(icp_bps_structure_test),
	KUNIT_CASE(icp_bps_modes_test),
	KUNIT_CASE(icp_bps_merge_modes_test),
	KUNIT_CASE(icp_bps_plain_modes_test),
	KUNIT_CASE(icp_bps_overlap_test),
	KUNIT_CASE(icp_bps_modules_off_test),
	KUNIT_CASE(icp_bps_pnr_test),
	KUNIT_CASE(icp_bps_reject_test),
	KUNIT_CASE(icp_bps_stripe_bounds_test),
	KUNIT_CASE(icp_bps_pdpc_ratio_test),
	KUNIT_CASE(icp_bps_gic_scale_test),
	KUNIT_CASE(icp_bps_gic_radius_test),
	KUNIT_CASE(icp_bps_stock_test),
	KUNIT_CASE(icp_bps_stock_native_test),
	KUNIT_CASE_PARAM(icp_bps_stock_mfnr_test, icp_bps_t_mf_gen_params),
	KUNIT_CASE(icp_bps_stock_full_test),
	KUNIT_CASE(icp_bps_stock_plain_test),
	{}
};

static struct kunit_suite icp_bps_job_suite = {
	.name = "qcom-icp-bps-job",
	.test_cases = icp_bps_job_cases,
};

kunit_test_suite(icp_bps_job_suite);
