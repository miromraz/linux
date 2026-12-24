// SPDX-License-Identifier: GPL-2.0
/*
 * Titan170 IFE packers against register words of the stock main-sensor
 * 4624x3468 captures (stock3 request 31).
 */
#include <kunit/test.h>

#include "camss.h"
#include "camss-vfe.h"
#include "camss-vfe-ife-pack.h"

static void ife_typed_blocks_stock(struct kunit *test)
{
	static const u32 demux[] = {
		0x1dd01dd1, 0x04220422, 0x04220422, 0x04220422, 0x04220422,
	};
	static const u32 bpc[] = {
		0x00000ee8, 0x000015e3, 0x00002831, 0x00000bb2, 0x0000065f,
		0x00010001, 0x00804040,
	};
	struct {
		struct v4l2_isp_buffer h;
		struct camss_params_demux demux;
		struct camss_params_bls bls;
		struct camss_params_bpc bpc;
	} __aligned(8) *buf;
	struct vfe_pix_params *config;
	unsigned int i;

	buf = kunit_kzalloc(test, sizeof(*buf), GFP_KERNEL);
	config = kunit_kzalloc(test, sizeof(*config), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, buf);
	KUNIT_ASSERT_NOT_NULL(test, config);
	buf->h.version = V4L2_ISP_VERSION_V1;
	buf->h.data_size = sizeof(*buf) - sizeof(buf->h);

	buf->demux.header.type = CAMSS_PARAMS_DEMUX_EXPERIMENTAL;
	buf->demux.header.size = sizeof(buf->demux);
	buf->demux.header.flags = V4L2_ISP_PARAMS_FL_BLOCK_ENABLE;
	for (i = 0; i < 4; i++)
		buf->demux.gain_q10[i] = 1058;
	buf->demux.black_offset = 477;

	buf->bls.header.type = CAMSS_PARAMS_BLS_EXPERIMENTAL;
	buf->bls.header.size = sizeof(buf->bls);
	buf->bls.header.flags = V4L2_ISP_PARAMS_FL_BLOCK_ENABLE;
	buf->bls.offset = 477;
	buf->bls.scale_q11 = 2109;

	buf->bpc.header.type = CAMSS_PARAMS_BPC_EXPERIMENTAL;
	buf->bpc.header.size = sizeof(buf->bpc);
	buf->bpc.header.flags = V4L2_ISP_PARAMS_FL_BLOCK_ENABLE;
	buf->bpc.ratio_q12[0] = 0x15e3;
	buf->bpc.ratio_q12[1] = 0x2831;
	buf->bpc.ratio_q12[2] = 0xbb2;
	buf->bpc.ratio_q12[3] = 0x65f;
	buf->bpc.black_level = 477;
	buf->bpc.bpc_offset = 1;
	buf->bpc.bcc_offset = 1;
	buf->bpc.threshold = 0x80;
	buf->bpc.fmax = 64;
	buf->bpc.fmin = 64;

	KUNIT_ASSERT_EQ(test, vfe_params_parse(config, buf, sizeof(*buf)), 0);
	for (i = 0; i < ARRAY_SIZE(demux); i++)
		KUNIT_EXPECT_EQ(test, config->demux[i], demux[i]);
	KUNIT_EXPECT_EQ(test, config->bls[0], 0x041e81dd);
	KUNIT_EXPECT_EQ(test, config->bls[1], 0);
	KUNIT_EXPECT_EQ(test, config->bls[2], 0);
	for (i = 0; i < ARRAY_SIZE(bpc); i++)
		KUNIT_EXPECT_EQ(test, config->bpc[i], bpc[i]);
	/* The parser defaults are the stock identity CCM */
	KUNIT_EXPECT_EQ(test, vfe_pix_ccm_word(config->ccm[0]), 0x00800080);
	KUNIT_EXPECT_EQ(test, vfe_pix_ccm_word(config->ccm[4]), 0x00800080);
	KUNIT_EXPECT_EQ(test, vfe_pix_ccm_word(config->ccm[1]), 0);
}

static void ife_cst_stock(struct kunit *test)
{
	static const u32 stock[3][4] = {
		{ 0x00750259, 0x00000132, 0x00000000, 0x03ff0000 },
		{ 0x01fe1eae, 0x00001f54, 0x02000000, 0x03ff0000 },
		{ 0x1fad1e55, 0x000001fe, 0x02000000, 0x03ff0000 },
	};
	unsigned int row, i;
	u32 words[4];

	for (row = 0; row < 3; row++) {
		vfe_pix_cst_words(row, words);
		for (i = 0; i < 4; i++)
			KUNIT_EXPECT_EQ(test, words[i], stock[row][i]);
	}
}

static void ife_scale_crop(struct kunit *test)
{
	static const struct {
		u32 iw, ih, ow, oh, sw, sh, x, y;
	} t[] = {
		/* stock 4:3 preview: no crop, as captured */
		{ 4624, 3468, 1440, 1080, 1440, 1080, 0, 0 },
		{ 4624, 3468, 1920, 1440, 1920, 1440, 0, 0 },
		/* 16:9 video and the 2000x1128 viewfinder from the full mode */
		{ 4624, 3468, 1920, 1080, 1920, 1440, 0, 180 },
		{ 4624, 3468, 2000, 1128, 2000, 1500, 0, 186 },
		/* the same with stock's 20 % margin for the stabiliser */
		{ 4624, 3468, 2304, 1296, 2304, 1728, 0, 216 },
		/* narrower than the input */
		{ 4624, 3468, 1440, 1440, 1920, 1440, 240, 0 },
		/* 1:1 */
		{ 2000, 1128, 2000, 1128, 2000, 1128, 0, 0 },
		/* 16:9 input, 16:9 output rounding never exceeds the input */
		{ 4624, 2604, 1920, 1080, 1920, 1082, 0, 0 },
	};
	unsigned int i;
	u32 sw, sh, x, y;

	for (i = 0; i < ARRAY_SIZE(t); i++) {
		vfe_pix_scaled(t[i].iw, t[i].ih, t[i].ow, t[i].oh, &sw, &sh, &x, &y);
		KUNIT_EXPECT_EQ_MSG(test, sw, t[i].sw, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, sh, t[i].sh, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, x, t[i].x, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, y, t[i].y, "case %u", i);
	}
	KUNIT_EXPECT_EQ(test, vfe_pix_crop(0, 1080), 0x437);
	KUNIT_EXPECT_EQ(test, vfe_pix_crop(180, 1080), 0x00b404eb);
}

static void ife_zoom_window(struct kunit *test)
{
	static const struct {
		u32 ow, oh;
		u16 crop[4];
		bool ok;
		u32 sw, sh, x, y;
	} t[] = {
		/* the whole image: what no window gives, 4:3 and video */
		{ 1440, 1080, { 0, 0, 4624, 3468 }, true, 1440, 1080, 0, 0 },
		{ 1440, 1080, { 0, 0, 0, 0 }, true, 1440, 1080, 0, 0 },
		{ 1920, 1088, { 0, 424, 4624, 2620 }, true, 1920, 1440, 0, 176 },
		{ 1920, 1088, { 0, 0, 0, 0 }, true, 1920, 1440, 0, 176 },
		/* 2x: centre, then the last window at the right bottom corner */
		{ 1440, 1080, { 1156, 867, 2312, 1734 }, true, 2880, 2160, 720, 540 },
		{ 1440, 1080, { 2312, 1734, 2312, 1734 }, true, 2880, 2160, 1440, 1080 },
		/* the largest scaled image, and the first past it */
		{ 1440, 1080, { 1499, 1124, 1626, 1220 }, true, 4096, 3072, 1328, 996 },
		{ 1440, 1080, { 1500, 1125, 1624, 1218 }, false },
		/* upscaling, outside, another shape */
		{ 1440, 1080, { 1600, 1200, 1438, 1078 }, false },
		{ 1440, 1080, { 2314, 1734, 2312, 1734 }, false },
		{ 1440, 1080, { 0, 0, 4624, 2604 }, false },
	};
	u32 sw, sh, x, y;
	unsigned int i;
	bool ok;

	for (i = 0; i < ARRAY_SIZE(t); i++) {
		ok = vfe_pix_place(4624, 3468, t[i].ow, t[i].oh, t[i].crop, &sw, &sh, &x, &y);
		KUNIT_EXPECT_EQ_MSG(test, ok, t[i].ok, "case %u", i);
		if (!ok || !t[i].ok)
			continue;
		KUNIT_EXPECT_EQ_MSG(test, sw, t[i].sw, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, sh, t[i].sh, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, x, t[i].x, "case %u", i);
		KUNIT_EXPECT_EQ_MSG(test, y, t[i].y, "case %u", i);
	}
}

static void ife_zoom_block(struct kunit *test)
{
	struct {
		struct v4l2_isp_buffer h;
		struct camss_params_crop crop;
	} __aligned(8) buf = {
		.h.version = V4L2_ISP_VERSION_V1,
		.h.data_size = sizeof(buf.crop),
		.crop.header = {
			.type = CAMSS_PARAMS_CROP_EXPERIMENTAL,
			.flags = V4L2_ISP_PARAMS_FL_BLOCK_ENABLE,
			.size = sizeof(buf.crop),
		},
		.crop.window = { 1156, 867, 2312, 1734 },
	};
	struct vfe_pix_params *config = kunit_kzalloc(test, sizeof(*config), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, config);
	KUNIT_ASSERT_EQ(test, vfe_params_parse(config, &buf, sizeof(buf)), 0);
	KUNIT_EXPECT_EQ(test, config->mask, VFE_PARAMS_CROP);
	KUNIT_EXPECT_MEMEQ(test, config->crop, buf.crop.window, sizeof(config->crop));

	buf.crop.header.flags = V4L2_ISP_PARAMS_FL_BLOCK_DISABLE;
	KUNIT_ASSERT_EQ(test, vfe_params_parse(config, &buf, sizeof(buf)), 0);
	KUNIT_EXPECT_EQ(test, config->mask, VFE_PARAMS_CROP);
	KUNIT_EXPECT_EQ(test, config->crop[2], 0);

	buf.crop.header.flags = V4L2_ISP_PARAMS_FL_BLOCK_ENABLE;
	buf.crop.window[3] = 0;
	KUNIT_EXPECT_EQ(test, vfe_params_parse(config, &buf, sizeof(buf)), -EINVAL);
}

static struct kunit_case ife_cases[] = {
	KUNIT_CASE(ife_zoom_window),
	KUNIT_CASE(ife_zoom_block),
	KUNIT_CASE(ife_typed_blocks_stock),
	KUNIT_CASE(ife_cst_stock),
	KUNIT_CASE(ife_scale_crop),
	{}
};

static struct kunit_suite ife_suite = {
	.name = "camss-vfe-ife",
	.test_cases = ife_cases,
};
kunit_test_suite(ife_suite);
