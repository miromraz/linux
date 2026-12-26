// SPDX-License-Identifier: GPL-2.0-only
/* Included from icp-ipe-stripe.c to check the firmware-private wire layout. */
#include <crypto/sha2.h>
#include <kunit/test.h>
#include <linux/unaligned.h>

#include "icp-ipe.h"

struct ipe_native_geometry {
	u32 width;
	u32 height;
	u32 bytes;
	u32 used;
	u32 cdm;
	u32 pixels;
	u16 stripes;
	u16 radial_shift;
	u16 radial_scale;
};

/* Measured original Pixel host outputs, not expectations computed by the DUT. */
static const struct ipe_native_geometry ipe_native[] = {
	{ 128, 96, 7984, 2924, 121184, 12288, 1, 0, 40 },
	{ 1920, 1080, 13672, 6064, 229760, 2116800, 6, 8, 55 },
	{ 2016, 1136, 14304, 6692, 241824, 2344704, 7, 8, 50 },
	{ 2016, 1512, 14304, 6692, 241824, 3120768, 7, 8, 42 },
	{ 3264, 2448, 18096, 8576, 314208, 8166528, 10, 9, 32 },
	{ 3840, 2160, 19992, 9832, 350400, 8484480, 12, 10, 55 },
	{ 4032, 2272, 20624, 10460, 362464, 9378816, 13, 10, 50 },
	{ 4032, 3024, 20624, 10460, 362464, 12483072, 13, 10, 42 },
	/* SM7125 sizes: computed from the generator rules, not measured. */
	{ 1280, 960, 11776, 4808, 193568, 1251840, 4, 7, 52 },
	{ 1440, 1080, 12408, 5436, 205632, 1589760, 5, 7, 41 },
	{ 4624, 3468, 22520, 11716, 398656, 16424448, 15, 10, 32 },
	/* Computed too; shift and scale are those of the stock template. */
	{ 2400, 1352, 14936, 7320, 253888, 3320512, 8, 8, 35 },
};

static void ipe_stripe_native_sizes(struct kunit *test)
{
	struct icp_ipe_stripe_info info;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ipe_native); i++) {
		const struct ipe_native_geometry *native = &ipe_native[i];

		KUNIT_ASSERT_EQ(test, icp_ipe_stripe_generate(NULL, 0, native->width,
						    native->height, 0, &info), -ENOSPC);
		KUNIT_EXPECT_EQ(test, info.bytes, native->bytes);
		KUNIT_EXPECT_EQ(test, info.used_bytes, native->used);
		KUNIT_EXPECT_EQ(test, info.cdm_bytes, native->cdm);
		KUNIT_EXPECT_EQ(test, info.work_pixels, native->pixels);
		KUNIT_EXPECT_EQ(test, info.stripes, native->stripes);
	}
}

static void ipe_stripe_native_fields(struct kunit *test)
{
	struct icp_ipe_stripe_info info;
	struct ipe_striping *data;
	u8 *raw;
	unsigned int i;

	data = kunit_kzalloc(test, 20624, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, data);
	raw = (u8 *)data;
	KUNIT_ASSERT_EQ(test, icp_ipe_stripe_generate(data, 20624, 4032, 3024, 0, &info), 0);
	/* Firmware offsets checked independently of the host C declarations. */
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(raw + 4), 20);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(raw + 428), 22);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(raw + 436), 2272);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(raw + 1688), 12483072);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(raw + 1820), 190U << 16);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(raw + 2296), 3716);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(raw + 2298), 4031);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(raw + 2312), 3720);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(raw + 2314), 4031);
	for (i = 0; i < info.stripes; i++) {
		const struct ipe_stripe *stripe = &data->stripes[i];

		KUNIT_EXPECT_EQ(test, le16_to_cpu(stripe->asf.radial_shift), 10);
		KUNIT_EXPECT_EQ(test, le16_to_cpu(stripe->asf.radial_scale), 42);
		KUNIT_EXPECT_EQ(test, le16_to_cpu(stripe->hnr.radial.scale), 42);
	}
	KUNIT_EXPECT_EQ(test, le32_to_cpu(data->stripes[12].asf.radius_squared), 6350400);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(data->stripes[12].hnr.radial.radius_squared), 6336296);
}

static void ipe_stripe_radial_profiles(struct kunit *test)
{
	struct icp_ipe_stripe_info info;
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(ipe_native); i++) {
		const struct ipe_native_geometry *native = &ipe_native[i];
		struct ipe_striping *data;

		data = kunit_kzalloc(test, native->bytes, GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, data);
		ret = icp_ipe_stripe_generate(data, native->bytes, native->width,
					      native->height, 0, &info);
		KUNIT_ASSERT_EQ(test, ret, 0);
		KUNIT_EXPECT_EQ(test, le16_to_cpu(data->stripes[0].asf.radial_shift),
				native->radial_shift);
		KUNIT_EXPECT_EQ(test, le16_to_cpu(data->stripes[0].asf.radial_scale),
				native->radial_scale);
	}
}

static void ipe_stripe_output_partition(struct kunit *test)
{
	struct icp_ipe_stripe_info info;
	unsigned int i, j;

	for (i = 0; i < ARRAY_SIZE(ipe_native); i++) {
		const struct ipe_native_geometry *native = &ipe_native[i];
		struct ipe_striping *data;
		u32 output_end = native->width;
		u32 work = 0;

		data = kunit_kzalloc(test, native->bytes, GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, data);
		KUNIT_ASSERT_EQ(test, icp_ipe_stripe_generate(data, native->bytes,
						    native->width, native->height, 0, &info), 0);
		for (j = 0; j < info.stripes; j++) {
			const struct ipe_stripe *stripe = &data->stripes[j];
			u32 start = le16_to_cpu(stripe->pixels[4].first);
			u32 end = le16_to_cpu(stripe->pixels[4].last) + 1;
			u32 fetch_start = le16_to_cpu(stripe->pixels[0].first);
			u32 fetch_end = le16_to_cpu(stripe->pixels[0].last) + 1;

			KUNIT_EXPECT_EQ(test, end, output_end);
			KUNIT_EXPECT_LT(test, start, end);
			KUNIT_EXPECT_EQ(test, start - fetch_start, start ? 4 : 0);
			KUNIT_EXPECT_EQ(test, fetch_end - end, end == native->width ? 0 : 4);
			KUNIT_EXPECT_EQ(test, stripe->edge[0][0], !start);
			KUNIT_EXPECT_EQ(test, stripe->edge[0][1], !j);
			work += le32_to_cpu(stripe->work_pixels);
			output_end = start;
		}
		KUNIT_EXPECT_EQ(test, output_end, 0);
		KUNIT_EXPECT_EQ(test, work, native->pixels);
	}
}

/* SHA-256 of the whole striping buffer, measured with the original routine, ASF, ANR and LTM on. */
struct ipe_asf_geometry {
	u32 asf;
	u32 margin;
	u32 width;
	u32 height;
	u16 stripes;
	u32 pixels;
	const char *sha256;
};

static const struct ipe_asf_geometry ipe_asf_native[] = {
	{ 1, 8, 1920, 1080, 6, 2160000,
	  "0c9ef99ff37afcee312378c17e53d25e6609979e556d90cfcbc415dbf92060f9" },
	{ 1, 8, 2016, 1512, 7, 3193344,
	  "516f3b0e697823ed1c76e4f8a9c18e8433ea967e10e523c8610a25dfe75e6f16" },
	{ 1, 8, 3264, 2448, 11, 8381952,
	  "d1bde4f28e855c0593a8d014d86c7cd93e021b1cb628fd4f94956cacd022439f" },
	{ 1, 8, 4032, 3024, 13, 12773376,
	  "1726da7b3430afa1a0368c4d74061823d52f38f549572a5ab27dd2e9bbcbde5f" },
	{ 2, 10, 1920, 1080, 7, 2203200,
	  "0a8772987b49e808b3b41b2253638e7675ffd3eec4fad7aade34dbaa8fa5b44e" },
	{ 2, 10, 2016, 1512, 7, 3229632,
	  "fab714dc16284c45685c001f99b833c65a1b41789cc88b91f2087d5c15cab4e1" },
	{ 2, 10, 3264, 2448, 11, 8479872,
	  "367d29c4823563a898ee1336639a55cd6a94a14bbbaad1d11bc9a0f6360bf36f" },
	{ 2, 10, 4032, 3024, 13, 12918528,
	  "1ef7db00a68791d47f5b203073d00e9cb599a1c350a10e0a3afd2aca8c8fd4e9" },
	{ 4, 12, 1920, 1080, 7, 2229120,
	  "940bde1044bae1565fdd528a3377944da208f6c6297da17be39ba29694e14e32" },
	{ 4, 12, 2016, 1512, 7, 3265920,
	  "af73462a8b615f89fb7994101f2d4df0528e317407c04dbf6386a85498f14b63" },
	{ 4, 12, 3264, 2448, 11, 8577792,
	  "e5961b8ee053967cdb684f27bcebc6017b640f1a8a8195cf3cb6e431a3b8c2cb" },
	{ 4, 12, 4032, 3024, 13, 13063680,
	  "9a64d23f40f97f639453e0710aa84d594accc5af9e0f3a806f0357559193e3f9" },
	{ 8, 8, 1920, 1080, 6, 2160000,
	  "0c9ef99ff37afcee312378c17e53d25e6609979e556d90cfcbc415dbf92060f9" },
	{ 8, 8, 2016, 1512, 7, 3193344,
	  "516f3b0e697823ed1c76e4f8a9c18e8433ea967e10e523c8610a25dfe75e6f16" },
	{ 8, 8, 3264, 2448, 11, 8381952,
	  "d1bde4f28e855c0593a8d014d86c7cd93e021b1cb628fd4f94956cacd022439f" },
	{ 8, 8, 4032, 3024, 13, 12773376,
	  "1726da7b3430afa1a0368c4d74061823d52f38f549572a5ab27dd2e9bbcbde5f" },
	{ 9, 12, 1920, 1080, 7, 2229120,
	  "2989d48bdb03fd7dd9efa4bf8124a292bdc4d34f35eb9e58ff22421b27434da7" },
	{ 9, 12, 2016, 1512, 7, 3265920,
	  "28d50cc45dc40d669c9595fc6b5ec503567e666addb4d326aafc5194f6a5bb60" },
	{ 9, 12, 3264, 2448, 11, 8577792,
	  "2f044fe951eee485fdcb87dd1081019246b1321e9f9e2fbc4051f508c6cfbdb7" },
	{ 9, 12, 4032, 3024, 13, 13063680,
	  "73030239e864d5da19400f1613d82bc485bd76a22312caa3d66f43a25dc98b46" },
	{ 10, 14, 1920, 1080, 7, 2255040,
	  "72f5f33051ca39005ab4447993291f25ae95f9531e8a2d528f1f2ad3e225d7d3" },
	{ 10, 14, 2016, 1512, 7, 3302208,
	  "de825060d6904749197e2b42a616a6f4ad6070757ccabfe19ef55ea823baa3e1" },
	{ 10, 14, 3264, 2448, 11, 8675712,
	  "6db605f215094974a48ceee803ee2c605fe21736ebac04f425b280da22d9491b" },
	{ 10, 14, 4032, 3024, 14, 13293504,
	  "e000969ead2e3a64cb166dcb813266464ccfbeac55bde0149a4ed80cc0bfba69" },
	{ 12, 16, 1920, 1080, 7, 2280960,
	  "7574ad3b3e279e18d16ba3a4a398bd6401a8c29321c19d20d1ed146cf170f387" },
	{ 12, 16, 2016, 1512, 7, 3338496,
	  "71b78a4e4a2ac6b6d873f20e140914e9a1ab1789d67d7601ec857c9c1a675391" },
	{ 12, 16, 3264, 2448, 11, 8773632,
	  "501b45b014327488c0062c113a4d5a2b37cb67768229c6183733648ec58ca94f" },
	{ 12, 16, 4032, 3024, 14, 13450752,
	  "378988c50cf8ce7f29247d3320a4762c571f5483fa78542abe27ac18070d3e36" },
	{ 15, 16, 1920, 1080, 7, 2280960,
	  "7574ad3b3e279e18d16ba3a4a398bd6401a8c29321c19d20d1ed146cf170f387" },
	{ 15, 16, 2016, 1512, 7, 3338496,
	  "71b78a4e4a2ac6b6d873f20e140914e9a1ab1789d67d7601ec857c9c1a675391" },
	{ 15, 16, 3264, 2448, 11, 8773632,
	  "501b45b014327488c0062c113a4d5a2b37cb67768229c6183733648ec58ca94f" },
	{ 15, 16, 4032, 3024, 14, 13450752,
	  "378988c50cf8ce7f29247d3320a4762c571f5483fa78542abe27ac18070d3e36" },
	{ 16, 16, 1920, 1080, 7, 2280960,
	  "4a6066121d166ab391641f81492ec5df4e702825d8bb661d5778f21b86ba70fb" },
	{ 16, 16, 2016, 1136, 7, 2508288,
	  "9366f74549e604bd2d694564e8669411ebfe811edfc23df80ffa7de4381cf09a" },
	{ 16, 16, 2016, 1512, 7, 3338496,
	  "b45922dcd9a6710944a3d2c1b6a492475194209243305adaaf92a16829a236d2" },
	{ 16, 16, 3264, 2448, 11, 8773632,
	  "bd85260f42c806a0343301c746f101f39bf5482b339e5388c0f3b159af31ecd6" },
	{ 16, 16, 4032, 3024, 14, 13450752,
	  "ee279fdc6380cfc877e6c135302a41037714bc57e723c560610b9f6b4a303860" },
	{ 17, 20, 2016, 1136, 7, 2562816,
	  "b139fc73f1cc496c968c510171d4cb2d090afdaebabfd57acb4fc9214f1fec6f" },
	{ 17, 20, 2016, 1512, 7, 3411072,
	  "53334d72cd762fdbda6ebf417f24b99d71c7a3783fd182fbe33fd0d111b23743" },
	{ 17, 20, 4032, 3024, 14, 13765248,
	  "1472921e2a32d698b9ee8b203d398e49dc1ea554a949835c1303ed5f8c62f703" },
	{ 26, 26, 2016, 1136, 8, 2703680,
	  "09cba1ff896886c92c6c0828ec2ab5d770f68780d67fea9c115d3c4d4099537c" },
	{ 26, 26, 2016, 1512, 8, 3598560,
	  "4022fb00f11d1f85ccd43639798678047e8025a7f6c6727b7d2ed805d82ae3e7" },
	{ 26, 26, 4032, 3024, 15, 14394240,
	  "9e165aecd56b5d5913ef9ba3c339bf4c6e98a7dd2973258595e5f48b3f86b5c2" },
	{ 31, 28, 1920, 1080, 7, 2436480,
	  "23ca4361584d5c401f6e6738ceb5fbb1e4923f6cffe5a9d39b1046ddfa6026a5" },
	{ 31, 28, 2016, 1136, 8, 2735488,
	  "b8626a8fc1569e1f3a5882a2d5f45c88dbf6168b2614d390059b716f8ea8f59e" },
	{ 31, 28, 2016, 1512, 8, 3640896,
	  "191161c6f483f8dd6d8babd31772e2bb0c9ca3cea50d4cddefb5f60e3561b04e" },
	{ 31, 28, 3264, 2448, 12, 9498240,
	  "25ba8c76cf9e0108848cc76b866562519d64e7f61cbd06b286632730e07ab65e" },
	{ 31, 28, 4032, 3024, 15, 14563584,
	  "428da5e188279446211dcbd5f35e352c911951b801804f53fe4df938f5234fac" },
	/* Flag 32 (LTM DC and IP on) alone and with ASF/ANR; 128x96 keeps the LTM IP off. */
	{ 32, 6, 1920, 1080, 6, 2138400,
	  "56036006d540ee3018abf5433b50c6bd078f02dc456361781627430234b84ca8" },
	{ 32, 6, 2016, 1512, 7, 3157056,
	  "ec63efbb71f4e6e199414e8887939ec95f0eeefbd2e11e9c7af4a93988103218" },
	{ 32, 6, 3264, 2448, 11, 8284032,
	  "d83d94d048eb728d1edf8bee132e56252ce4c50241cdb259191b1e42cbeb1fa1" },
	{ 32, 6, 4032, 3024, 13, 12628224,
	  "4b38b32d99341cf8cb1441b2fb76c8a51a1d554eb28c8456955c7828eea84080" },
	{ 32, 0, 128, 96, 1, 12288,
	  "ab8d58ab4ab2f52b7d77e3585a1e190b12a2578b5dc4f287434e30aa6af17ea9" },
	{ 33, 10, 1920, 1080, 7, 2203200,
	  "cd20b2202c7390708c04946c98bee512283ac69fe17e581e3f8a16f22741cdc3" },
	{ 33, 10, 2016, 1512, 7, 3229632,
	  "0688b19473620738ef904cc8e63f3796febdf1961df3ac35769de357242504e1" },
	{ 33, 10, 3264, 2448, 11, 8479872,
	  "554c32d5a0e3c84c802fcd377ed5b5f4761ded43eb9bdcadc60c59fcd133c677" },
	{ 33, 10, 4032, 3024, 13, 12918528,
	  "ca416f4ca6726f9df1d66bc1b149c64222b114044910bb9754c6a0030f4281e1" },
	{ 33, 0, 128, 96, 1, 12288,
	  "ab8d58ab4ab2f52b7d77e3585a1e190b12a2578b5dc4f287434e30aa6af17ea9" },
	{ 42, 16, 1920, 1080, 7, 2280960,
	  "7c39f02037726fab1e203e2ede3029560526063fa31c360f0b88ef7cac4aa47c" },
	{ 42, 16, 2016, 1512, 7, 3338496,
	  "ef8106d17a2c6cf0d892ac67fd3f4c868c05a76c26ac479f4ebf49f1c0ce6ca4" },
	{ 42, 16, 3264, 2448, 11, 8773632,
	  "3cf7607a287fb031d377c8f69a3776096ce0ade041a6bf8b0debd06b49ce7b3b" },
	{ 42, 16, 4032, 3024, 14, 13450752,
	  "b4297747fe7ad2e940e8cd837a9fe1a032182aa5d62a9abd3cc3370d76bccea7" },
	{ 42, 0, 128, 96, 1, 12288,
	  "ab8d58ab4ab2f52b7d77e3585a1e190b12a2578b5dc4f287434e30aa6af17ea9" },
	{ 48, 18, 1920, 1080, 7, 2306880,
	  "3c89a98cc88dcb1dc77124e179d6e9a5e03948a268a23484e05fdca7efe6e153" },
	{ 48, 18, 2016, 1512, 7, 3374784,
	  "7b91ba54f988456c08fc448dafaef4b4afff00472ae0a955730e6c170e767a1b" },
	{ 48, 18, 3264, 2448, 11, 8871552,
	  "3bdb616bd8673342c3bf3ae761691f9c4494b2b1448d8a5b037d22e509c5128e" },
	{ 48, 18, 4032, 3024, 14, 13608000,
	  "42463f66ff5c33da1a12f7d382d68882942642d3ea220ab02e3fd24160a06f66" },
	{ 48, 0, 128, 96, 1, 12288,
	  "ab8d58ab4ab2f52b7d77e3585a1e190b12a2578b5dc4f287434e30aa6af17ea9" },
	{ 63, 30, 1920, 1080, 7, 2462400,
	  "fe632bc05726f597a3092c50204255b060e8adb90300de4484bed7f94a8bfcaf" },
	{ 63, 30, 2016, 1512, 8, 3683232,
	  "65ee39d02f887b77fbfd33a1790ef02bb2713abb057a8e4a3d0e0de5fbfa95cc" },
	{ 63, 30, 3264, 2448, 12, 9605952,
	  "31bd5424c2acdd0105a1482657c3cc154b42ca698745abde074ae585cbdaf621" },
	{ 63, 30, 4032, 3024, 15, 14732928,
	  "c8b50bd88cd23c7c857b88807b7d9e6a0ec4f61969b6a842b63dbce1219d5364" },
	{ 63, 0, 128, 96, 1, 12288,
	  "ab8d58ab4ab2f52b7d77e3585a1e190b12a2578b5dc4f287434e30aa6af17ea9" },
};

static void ipe_stripe_asf_native(struct kunit *test)
{
	unsigned int i, j;
	int ret;

	for (i = 0; i < ARRAY_SIZE(ipe_asf_native); i++) {
		const struct ipe_asf_geometry *n = &ipe_asf_native[i];
		struct icp_ipe_stripe_info info, check;
		struct ipe_striping *data;
		u8 digest[SHA256_DIGEST_SIZE];
		char hex[2 * SHA256_DIGEST_SIZE + 1];
		u32 output_end = n->width;

		ret = icp_ipe_stripe_generate(NULL, 0, n->width, n->height, n->asf, &info);
		KUNIT_ASSERT_EQ(test, ret, -ENOSPC);
		data = kunit_kzalloc(test, info.bytes, GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, data);
		ret = icp_ipe_stripe_generate(data, info.bytes, n->width, n->height, n->asf,
					      &info);
		KUNIT_ASSERT_EQ(test, ret, 0);
		KUNIT_EXPECT_EQ(test, info.stripes, n->stripes);
		KUNIT_EXPECT_EQ(test, info.work_pixels, n->pixels);
		sha256((const u8 *)data, info.bytes, digest);
		snprintf(hex, sizeof(hex), "%*phN", (int)sizeof(digest), digest);
		KUNIT_EXPECT_STREQ(test, hex, n->sha256);
		ret = icp_ipe_stripe_validate(data, info.bytes, n->width, n->height, n->asf,
					      &check);
		KUNIT_EXPECT_EQ(test, ret, 0);
		ret = icp_ipe_stripe_validate(data, info.bytes, n->width, n->height, 0, &check);
		/* One stripe is the same at any margin when LTM IP stays off. */
		KUNIT_EXPECT_EQ(test, ret, n->width == 128 ? 0 : -EINVAL);
		for (j = 0; j < info.stripes; j++) {
			const struct ipe_stripe *stripe = &data->stripes[j];
			u32 start = le16_to_cpu(stripe->pixels[4].first);
			u32 end = le16_to_cpu(stripe->pixels[4].last) + 1;
			u32 fetch_start = le16_to_cpu(stripe->pixels[0].first);
			u32 fetch_end = le16_to_cpu(stripe->pixels[0].last) + 1;

			KUNIT_EXPECT_EQ(test, end, output_end);
			KUNIT_EXPECT_EQ(test, start - fetch_start, start ? n->margin : 0);
			KUNIT_EXPECT_EQ(test, fetch_end - end,
					end == n->width ? 0 : n->margin);
			output_end = start;
		}
		KUNIT_EXPECT_EQ(test, output_end, 0);
	}
}

struct ipe_tf_geometry {
	u32 flags;
	bool lnr;
	u32 width;
	u32 height;
	u16 stripes;
	u32 pixels;
	const char *sha256;
};

/* Whole original-library buffers. The nonzero LNR vector is synthetic test data. */
static const struct ipe_tf_geometry ipe_tf_native[] = {
	{ 64, 0, 128, 96, 1, 12288, "be7d7d3883915659e01c380179325029f311f24ccbe5af0863c7e53949a67175" },
	{ 64, 0, 1920, 1080, 7, 2203200, "01ae1532f717c5c795278b2f288a533856d3600d260a7ac9ceef2a469ccd9662" },
	{ 64, 0, 2016, 1512, 7, 3229632, "66715cf930c252d33cbce1bc3d5878cf1d87ae356e6be3511d80bbbdf51fce83" },
	{ 64, 0, 3264, 2448, 11, 8479872, "55542ae41433fb06d6a1fab33400e5e8c00039f6bd197697247b9df99bd665ec" },
	{ 64, 0, 4032, 3024, 13, 12918528, "bd47d7fbd7821a88b8924c873ab8223819fcbe765941c3aac07650ff525c40bc" },
	{ 192, 0, 128, 96, 1, 12288, "540b771e62fe8ceed9df1f6098f0fa1127b2360e61d86d47cd5bc4e483496a9e" },
	{ 192, 0, 1920, 1080, 6, 2138400, "cc3e1f087da812e691a48230cf62034be44ed5d7dd946420e43fd65a880c5ba6" },
	{ 192, 0, 2016, 1512, 7, 3157056, "1659a5e01948a67b8a646c4bea35f92b11784c81f6a0b47dc63eed919d88a17f" },
	{ 192, 0, 3264, 2448, 11, 8284032, "c499f009aa335ef0c006c6b6cc069454c99b2a56024e9f2978931fe56e464859" },
	{ 192, 0, 4032, 3024, 13, 12628224, "ab210f19a9d0fe6cb6f0467c42ebbcb4cc99af71951bea7e0e875816f4aa2f99" },
	{ 64, 1, 128, 96, 1, 12288, "2c442b80aa8bf5c5924674b91485e55278a2c8855f11f685923a0fd6488bc1ba" },
	{ 64, 1, 1920, 1080, 7, 2203200, "de0d6d28b7e56957376e4d90fbbebedddb9cf889a7e8a3eea388b2a9262d624b" },
	{ 64, 1, 2016, 1512, 7, 3229632, "903c7b1088a17051fbf072440472c72528ef36b1547c7481cdb9e2b577430314" },
	{ 64, 1, 3264, 2448, 11, 8479872, "0f0b305a4aee4d89c5b3f8361a5be863cc75e696190911f7c63c849403b295b0" },
	{ 64, 1, 4032, 3024, 13, 12918528, "4c03b8a9929f6a1852062116b7e2fcbbaa541348b013a8316ec31eaf64dc2b6e" },
	{ 192, 1, 128, 96, 1, 12288, "a653844efc109d919a4fcbda39acb8307c84ad68fa4221785c46a671eeaa6eb0" },
	{ 192, 1, 1920, 1080, 6, 2138400, "f080b2e1f69714f68b1cf58b826e07b28e348674ea00e36b55703875a0b10125" },
	{ 192, 1, 2016, 1512, 7, 3157056, "5fc4a7d27d1c5eb67705a08e5b20865ef3650e85d92dc4a65a6bb80a20ec6cde" },
	{ 192, 1, 3264, 2448, 11, 8284032, "2f834890579366e4c5212ebe66c4ed012b3988dd6ed8e8351d6635ce94b0bb2f" },
	{ 192, 1, 4032, 3024, 13, 12628224, "0a9662433b42e5b716f606ebd98bcd95aff8d1e5ab745b1cf3f14e006fbd332d" },
	{ 80, 0, 128, 96, 1, 12288, "be7d7d3883915659e01c380179325029f311f24ccbe5af0863c7e53949a67175" },
	{ 80, 0, 1920, 1080, 7, 2358720, "abe3cc423c13831fd7b90cb74ce7b0ba304ec6426ea881f2fa81bcddf274cfc6" },
	{ 80, 0, 2016, 1512, 7, 3447360, "26490efe0a1e6bd9ca78aac4c94584d15abd6ad5d0fbe7bc5866c49f391de6f3" },
	{ 80, 0, 3264, 2448, 12, 9175104, "603638f0f200ce5f180cf72de2fc3a71eb1183130aaa8dda850def057fa0e6d5" },
	{ 80, 0, 4032, 3024, 14, 13922496, "ea27c191b5351bfacb2487c01c7af84fe90785c287bd6632fb2f918b164beeaa" },
	{ 204, 0, 128, 96, 1, 12288, "540b771e62fe8ceed9df1f6098f0fa1127b2360e61d86d47cd5bc4e483496a9e" },
	{ 204, 0, 1920, 1080, 7, 2306880, "0d6d275799c309bd61049b076ac82a7216c12040e41c81e337171034e70c7a5f" },
	{ 204, 0, 2016, 1512, 7, 3374784, "b73274599b171106537ebf1bc951bf066c20654cf08ba3d05e002b05070baeae" },
	{ 204, 0, 3264, 2448, 11, 8871552, "b006e093497f833b283052b5b9a63bbdd6bd9afa1470a01b84fa81230c8361e0" },
	{ 204, 0, 4032, 3024, 14, 13608000, "99056f0b0c6c7ceca3d7c1fb48c6273a2eaf58735195293d039b0bc1d3a87426" },
	/* ANR with RNF and filter 2 bypassed, the preview configuration. */
	{ 272, 0, 1920, 1080, 7, 2203200, "45a30f64ca1cb1516dfbe280524b5f471ab709b45a63500fd247a72a26fcecb4" },
	{ 272, 0, 2016, 1136, 7, 2426496, "e4d540358cd17d5b2b1a8ac8810e741419b3267cdfbc3273578fa4fdf70b38ba" },
	{ 272, 0, 2016, 1512, 7, 3229632, "f865a75dd20838266bfabf1ead8bc2bef89bd574ba9861c3531c5c0742463433" },
	{ 272, 0, 3840, 2160, 13, 8812800, "710b3473313a33e9f56c325e1a0d55aca146d364a7382cf56afb4532f49f8a8d" },
	{ 272, 0, 4032, 2272, 13, 9705984, "7fc7c80145031b972c21a2757783e01afb59145cd82a099bc88ed29f2db87be9" },
};

static void ipe_stripe_tf_native(struct kunit *test)
{
	unsigned int i, j;

	for (i = 0; i < ARRAY_SIZE(ipe_tf_native); i++) {
		const struct ipe_tf_geometry *native = &ipe_tf_native[i];
		struct icp_ipe_stripe_params params = { .flags = native->flags };
		struct icp_ipe_stripe_info info, check;
		struct ipe_striping *data;
		u8 digest[SHA256_DIGEST_SIZE];
		char hex[2 * SHA256_DIGEST_SIZE + 1];
		int ret;

		if (native->lnr) {
			params.lnr_start[0] = -123456;
			params.lnr_start[1] = -234567;
			params.lnr_scale[0] = 17;
			params.lnr_scale[1] = 29;
		}
		ret = icp_ipe_stripe_generate_params(NULL, 0, native->width, native->height,
						    &params, &info);
		KUNIT_ASSERT_EQ(test, ret, -ENOSPC);
		data = kunit_kzalloc(test, info.bytes, GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, data);
		ret = icp_ipe_stripe_generate_params(data, info.bytes, native->width,
						    native->height, &params, &info);
		KUNIT_ASSERT_EQ(test, ret, 0);
		KUNIT_EXPECT_EQ(test, info.stripes, native->stripes);
		KUNIT_EXPECT_EQ(test, info.work_pixels, native->pixels);
		sha256((const u8 *)data, info.bytes, digest);
		snprintf(hex, sizeof(hex), "%*phN", (int)sizeof(digest), digest);
		KUNIT_EXPECT_STREQ(test, hex, native->sha256);
		ret = icp_ipe_stripe_validate_params(data, info.bytes, native->width,
						    native->height, &params, &check);
		KUNIT_EXPECT_EQ(test, ret, 0);
		for (j = 0; j < info.stripes; j++) {
			u32 start = le16_to_cpu(data->stripes[j].pixels[1].first);
			s32 lnr = native->lnr ? -123456 + start * 17 : 0;

			KUNIT_EXPECT_EQ(test, (s32)le32_to_cpu(data->stripes[j].tf.lnr_start_h),
					lnr);
			KUNIT_EXPECT_EQ(test, (s32)le32_to_cpu(data->stripes[j].tf.lnr_start_v),
					native->lnr ? -234567 : 0);
		}
	}
}

struct ipe_anr_lnr_geometry {
	bool bypass;
	u32 width;
	u32 height;
	u16 stripes;
	u32 pixels;
	const char *sha256;
};

/* Whole original-library buffers. The LNR geometry is synthetic test data. */
static const struct ipe_anr_lnr_geometry ipe_anr_lnr_native[] = {
	{ false, 2016, 1136, 7, 2508288,
	  "9fdf051897d9a1ddad22bc752bbdbcd31db03b0bb497fb0f57c5255bb57c9981" },
	{ false, 2016, 1512, 7, 3338496,
	  "831a5c7800d0a14b7c1705a400a6af0c012fe4c095ca0488e47ec85cd808e16c" },
	{ false, 3264, 2448, 11, 8773632,
	  "fc8f6f2ba6bf103a0ef17892a0d397285f269f8e64e9e0df39c57e5207445147" },
	{ true, 2016, 1136, 7, 2426496,
	  "a860bd8c6d1813ab2c44da1eb5c9632b8783ee28c3c47d1ba27e8bafce986e65" },
	{ true, 2016, 1512, 7, 3229632,
	  "7bf2e87df4e1889323bd2e2ff4765dc9de0b6aa104be8f3b91bf5478f6db0be8" },
	{ true, 3264, 2448, 11, 8479872,
	  "2330ccc763643509f499599bffc1a2be800db76b6308f23ef6b16763a03b41f8" },
};

static void ipe_stripe_anr_lnr(struct kunit *test)
{
	struct icp_ipe_iq *iq = kunit_kzalloc(test, sizeof(*iq), GFP_KERNEL);
	unsigned int i, j, on;

	KUNIT_ASSERT_NOT_NULL(test, iq);
	iq->anr.params[5] = -123456;
	iq->anr.params[6] = 17;
	iq->anr.params[7] = -234567;
	for (i = 0; i < 2 * ARRAY_SIZE(ipe_anr_lnr_native); i++) {
		const struct ipe_anr_lnr_geometry *native = &ipe_anr_lnr_native[i / 2];
		struct icp_ipe_stripe_params params;
		struct icp_ipe_stripe_info info, check;
		struct ipe_striping *data;
		u8 digest[SHA256_DIGEST_SIZE];
		char hex[2 * SHA256_DIGEST_SIZE + 1];

		/* The geometry of an ANR that is off must not reach the stripes. */
		on = i % 2;
		iq->anr_enable = on;
		iq->anr.params[3] = native->bypass;
		icp_ipe_iq_stripe_params(iq, &params);
		KUNIT_ASSERT_EQ(test, icp_ipe_stripe_generate_params(NULL, 0, native->width,
								     native->height, &params,
								     &info), -ENOSPC);
		data = kunit_kzalloc(test, info.bytes, GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, data);
		KUNIT_ASSERT_EQ(test, icp_ipe_stripe_generate_params(data, info.bytes,
								     native->width,
								     native->height, &params,
								     &info), 0);
		KUNIT_EXPECT_EQ(test, icp_ipe_stripe_validate_params(data, info.bytes,
								     native->width,
								     native->height, &params,
								     &check), 0);
		for (j = 0; j < info.stripes; j++) {
			const struct ipe_stripe *stripe = &data->stripes[j];
			u32 start = le16_to_cpu(stripe->pixels[0].first);
			s32 x = on ? -123456 + (start ? (start + 6) / 2 * 17 : 0) : 0;

			KUNIT_EXPECT_EQ(test, (s32)le32_to_cpu(stripe->horizontal.anr.log_start),
					x);
			KUNIT_EXPECT_EQ(test, (s32)le32_to_cpu(stripe->anr.x.log_start), x);
			KUNIT_EXPECT_EQ(test, (s32)le32_to_cpu(stripe->anr.y.log_start),
					on ? -234567 : 0);
		}
		if (!on)
			continue;
		KUNIT_EXPECT_EQ(test, info.stripes, native->stripes);
		KUNIT_EXPECT_EQ(test, info.work_pixels, native->pixels);
		sha256((const u8 *)data, info.bytes, digest);
		snprintf(hex, sizeof(hex), "%*phN", (int)sizeof(digest), digest);
		KUNIT_EXPECT_STREQ(test, hex, native->sha256);
	}
}

/* The radius at the end of the line must fit too, and nothing may overflow. */
static void ipe_stripe_anr_lnr_range(struct kunit *test)
{
	static const struct {
		s32 x, scale, y;
		int ret;
	} rows[] = {
		{ -0x800000, 0, 0x800000 - 1, -ENOSPC },
		{ 0, 8322, 0, -ENOSPC },	/* 1008 steps to 2^23 - 32 */
		{ 0, 8323, 0, -ERANGE },
		{ 0, -8322, 0, -ENOSPC },
		{ 0, -8323, 0, -ERANGE },
		{ 0, S32_MAX, 0, -ERANGE },
		{ -1, S32_MIN, 0, -ERANGE },
		{ 0x800000, 0, 0, -ERANGE },
		{ 0, 0, -0x800000 - 1, -ERANGE },
	};
	struct icp_ipe_stripe_info info;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(rows); i++) {
		struct icp_ipe_stripe_params params = {
			.flags = ICP_IPE_STRIPE_ANR,
			.anr_lnr_start = { rows[i].x, rows[i].y },
			.anr_lnr_scale = rows[i].scale,
		};

		KUNIT_EXPECT_EQ_MSG(test, icp_ipe_stripe_generate_params(NULL, 0, 2016, 1136,
									 &params, &info),
				    rows[i].ret, "row %u", i);
	}
}

/* The random generator goes on across the stripes; numbers of the original routine for seed 23. */
static void ipe_stripe_anr_seeds(struct kunit *test)
{
	static const struct {
		u32 flags;
		struct { u32 start, seed; } stripes[7];
	} rows[] = {
		{ ICP_IPE_STRIPE_ANR, {
			{ 1712, 619579951 }, { 1424, 626473967 }, { 1136, 726818223 },
			{ 848, 733704047 }, { 560, 711881007 }, { 272, 977756911 }, { 0, 23 } } },
		{ ICP_IPE_STRIPE_ANR | ICP_IPE_STRIPE_ANR_BYPASS, {
			{ 1718, 675810163 }, { 1430, 421197363 }, { 1142, 98046195 },
			{ 854, 938171315 }, { 566, 197187187 }, { 278, 818184499 }, { 0, 23 } } },
	};
	struct icp_ipe_stripe_info info;
	struct ipe_striping *data;
	unsigned int i, j;

	data = kunit_kzalloc(test, 14304, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, data);
	for (i = 0; i < ARRAY_SIZE(rows); i++) {
		struct icp_ipe_stripe_params params = { .flags = rows[i].flags, .anr_seed = 23 };

		KUNIT_ASSERT_EQ(test, icp_ipe_stripe_generate_params(data, 14304, 2016, 1512,
								     &params, &info), 0);
		KUNIT_ASSERT_EQ(test, info.stripes, ARRAY_SIZE(rows[i].stripes));
		for (j = 0; j < info.stripes; j++) {
			KUNIT_EXPECT_EQ(test, le16_to_cpu(data->stripes[j].pixels[0].first),
					rows[i].stripes[j].start);
			KUNIT_EXPECT_EQ(test, le32_to_cpu(data->stripes[j].anr.cylpf_seed),
					rows[i].stripes[j].seed);
		}
	}
}

/* The stripes of the original routine with the aberration correction on. */
static void ipe_stripe_cac_native(struct kunit *test)
{
	static const struct {
		u32 width, height, flags, seed;
		const char *sha256;
	} rows[] = {
		{ 2016, 1512, ICP_IPE_STRIPE_CAC, 0,
		  "420e720468912be73793c33497ae7479403e1e320dfa671939d1ad0249da7122" },
		{ 4032, 3024, ICP_IPE_STRIPE_CAC | ICP_IPE_STRIPE_ANR, 23,
		  "bbcb02d2141b1a054050be0e7c7dbe9a762fc5b25a170dbf75db6b63d1fb422f" },
		{ 2016, 1512, ICP_IPE_STRIPE_CAC | ICP_IPE_STRIPE_ANR | ICP_IPE_STRIPE_ANR_BYPASS |
		  ICP_IPE_STRIPE_LTM | ICP_IPE_STRIPE_ASF_LAYER1 | ICP_IPE_STRIPE_ASF_LAYER2 |
		  ICP_IPE_STRIPE_ASF_EDGE_ALIGN, 0,
		  "c22b71a4cfc43b42a4e90ce8b7535e47662a810adad8acf5ac7874adce22f965" },
	};
	struct icp_ipe_stripe_info info;
	char hex[2 * SHA256_DIGEST_SIZE + 1];
	u8 digest[SHA256_DIGEST_SIZE];
	unsigned int i;
	void *data;

	data = kunit_kzalloc(test, 20624, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, data);
	for (i = 0; i < ARRAY_SIZE(rows); i++) {
		struct icp_ipe_stripe_params params = { .flags = rows[i].flags,
							.anr_seed = rows[i].seed };

		KUNIT_ASSERT_EQ(test, icp_ipe_stripe_generate_params(data, 20624, rows[i].width,
								     rows[i].height, &params,
								     &info), 0);
		sha256(data, info.bytes, digest);
		snprintf(hex, sizeof(hex), "%*phN", (int)sizeof(digest), digest);
		KUNIT_EXPECT_STREQ(test, hex, rows[i].sha256);
	}
}

static void ipe_stripe_asf_flags(struct kunit *test)
{
	struct icp_ipe_stripe_info info;
	int ret;

	ret = icp_ipe_stripe_generate(NULL, 0, 2016, 1512, BIT(10), &info);
	KUNIT_EXPECT_EQ(test, ret, -EINVAL);
	/* 128x96 is one stripe at any margin. */
	ret = icp_ipe_stripe_generate(NULL, 0, 128, 96, ICP_IPE_STRIPE_ASF_MASK, &info);
	KUNIT_EXPECT_EQ(test, ret, -ENOSPC);
	KUNIT_EXPECT_EQ(test, info.stripes, 1);
	KUNIT_EXPECT_EQ(test, info.work_pixels, 12288);
}

static void ipe_stripe_failure_preserves_output(struct kunit *test)
{
	struct icp_ipe_stripe_info info;
	u8 *data;
	unsigned int i;

	data = kunit_kmalloc(test, 7984, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, data);
	memset(data, 0xa5, 7984);
	KUNIT_EXPECT_EQ(test, icp_ipe_stripe_generate(data, 7983, 128, 96, 0, &info), -ENOSPC);
	KUNIT_EXPECT_EQ(test, info.bytes, 7984);
	KUNIT_EXPECT_EQ(test, icp_ipe_stripe_generate(data, 7984, 130, 96, 0, &info), -EOPNOTSUPP);
	KUNIT_EXPECT_EQ(test, info.bytes, 0);
	KUNIT_EXPECT_EQ(test, icp_ipe_stripe_generate(data + 1, 7984, 128, 96, 0, &info), -EINVAL);
	KUNIT_EXPECT_EQ(test, icp_ipe_stripe_generate(data, 7984, 128, 96, 0, NULL), -EINVAL);
	for (i = 0; i < 7984; i++)
		KUNIT_ASSERT_EQ(test, data[i], 0xa5);
}

static void ipe_stripe_rejects_noncanonical(struct kunit *test)
{
	/* Count, relative formats, fetch, module enable, unused pass and slack. */
	static const unsigned int offsets[] = { 16, 428, 2296, 2912, 440, 7983 };
	struct icp_ipe_stripe_info info;
	u8 *data;
	unsigned int i;
	int ret;

	data = kunit_kzalloc(test, 7984, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, data);
	KUNIT_ASSERT_EQ(test, icp_ipe_stripe_generate(data, 7984, 128, 96, 0, &info), 0);
	KUNIT_EXPECT_EQ(test, icp_ipe_stripe_validate(data, 7984, 128, 96, 0, &info), 0);
	for (i = 0; i < ARRAY_SIZE(offsets); i++) {
		data[offsets[i]] ^= 1;
		ret = icp_ipe_stripe_validate(data, 7984, 128, 96, 0, &info);
		KUNIT_EXPECT_EQ(test, ret, -EINVAL);
		KUNIT_EXPECT_EQ(test, info.bytes, 0);
		data[offsets[i]] ^= 1;
	}
	KUNIT_EXPECT_EQ(test, icp_ipe_stripe_validate(data, 7983, 128, 96, 0, &info), -EINVAL);
	KUNIT_EXPECT_EQ(test, icp_ipe_stripe_validate(NULL, 7984, 128, 96, 0, &info), -EINVAL);
}

/* LTM cells and radial scales, as the SM7125 stock striping carries them. */
static void ipe_stripe_sm7125_profiles(struct kunit *test)
{
	static const u32 stock[][5] = {
		{ 1280, 960, 107, 7, 52 },	/* derived, no stock striping */
		{ 1440, 1080, 120, 7, 41 },
		{ 4624, 3468, 386, 10, 32 },
	};
	struct icp_ipe_stripe_info info;
	struct ipe_striping *data;
	unsigned int i, j;

	data = kunit_kzalloc(test, 22520, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, data);
	for (i = 0; i < ARRAY_SIZE(stock); i++) {
		KUNIT_ASSERT_EQ(test, icp_ipe_stripe_generate(data, 22520, stock[i][0],
							      stock[i][1], ICP_IPE_STRIPE_LTM,
							      &info), 0);
		KUNIT_EXPECT_EQ(test, le16_to_cpu(data->header.pass[0].ltm_ip_enable), 1);
		KUNIT_EXPECT_EQ(test, le16_to_cpu(data->header.pass[0].vertical.ltm.cell_size),
				stock[i][2]);
		for (j = 0; j < info.stripes; j++) {
			const struct ipe_stripe *stripe = &data->stripes[j];

			KUNIT_EXPECT_EQ(test, le16_to_cpu(stripe->horizontal.ltm.cell_size),
					stock[i][2]);
			KUNIT_EXPECT_EQ(test, le16_to_cpu(stripe->asf.radial_shift), stock[i][3]);
			KUNIT_EXPECT_EQ(test, le16_to_cpu(stripe->asf.radial_scale), stock[i][4]);
			KUNIT_EXPECT_EQ(test, le16_to_cpu(stripe->hnr.radial.scale), stock[i][4]);
		}
	}
}

static struct kunit_case ipe_stripe_cases[] = {
	KUNIT_CASE(ipe_stripe_native_sizes),
	KUNIT_CASE(ipe_stripe_native_fields),
	KUNIT_CASE(ipe_stripe_radial_profiles),
	KUNIT_CASE(ipe_stripe_sm7125_profiles),
	KUNIT_CASE(ipe_stripe_output_partition),
	KUNIT_CASE(ipe_stripe_asf_native),
	KUNIT_CASE(ipe_stripe_tf_native),
	KUNIT_CASE(ipe_stripe_anr_lnr),
	KUNIT_CASE(ipe_stripe_anr_lnr_range),
	KUNIT_CASE(ipe_stripe_anr_seeds),
	KUNIT_CASE(ipe_stripe_cac_native),
	KUNIT_CASE(ipe_stripe_asf_flags),
	KUNIT_CASE(ipe_stripe_failure_preserves_output),
	KUNIT_CASE(ipe_stripe_rejects_noncanonical),
	{}
};

static struct kunit_suite ipe_stripe_suite = {
	.name = "qcom-icp-ipe-stripe",
	.test_cases = ipe_stripe_cases,
};

kunit_test_suite(ipe_stripe_suite);
