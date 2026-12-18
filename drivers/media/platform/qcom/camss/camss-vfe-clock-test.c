// SPDX-License-Identifier: GPL-2.0
/* Pixel-driven clock selection for independent Titan PIX pipelines. */

#include <kunit/test.h>

struct vfe_clock_test_fixture {
	struct camss_subdev_resources camss_vfe_res;
	struct camss_resources camss_res;
	struct camss camss;
	struct vfe_device vfe;
	bool saved_pix;
};

static void vfe_clock_test_init(struct vfe_clock_test_fixture *fixture,
				unsigned int id, bool pix)
{
	memset(fixture, 0, sizeof(*fixture));
	fixture->camss_vfe_res.vfe.has_pix = true;
	fixture->camss_res.vfe_res = &fixture->camss_vfe_res;
	fixture->camss.res = &fixture->camss_res;
	fixture->vfe.camss = &fixture->camss;
	fixture->vfe.res = &fixture->camss_vfe_res.vfe;
	fixture->vfe.id = id;
	fixture->vfe.line[VFE_LINE_PIX].id = VFE_LINE_PIX;
	fixture->saved_pix = camss_titan170_pix;
	WRITE_ONCE(camss_titan170_pix, pix);
}

static void vfe_clock_test_exit(struct vfe_clock_test_fixture *fixture)
{
	WRITE_ONCE(camss_titan170_pix, fixture->saved_pix);
}

static bool vfe_clock_name_matches(struct vfe_device *vfe, const char *name)
{
	struct camss_clock clock = { .name = (char *)name };

	return vfe_match_clock_names(vfe, &clock);
}

static void vfe_clock_test_front_pix(struct kunit *test)
{
	struct vfe_clock_test_fixture *fixture = kunit_kzalloc(test, sizeof(*fixture), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, fixture);
	vfe_clock_test_init(fixture, 1, true);
	KUNIT_EXPECT_TRUE(test, vfe_clock_name_matches(&fixture->vfe, "vfe1"));
	KUNIT_EXPECT_TRUE(test, vfe_clock_name_matches(&fixture->vfe, "vfe1_src"));
	KUNIT_EXPECT_FALSE(test, vfe_clock_name_matches(&fixture->vfe, "vfe0"));
	KUNIT_EXPECT_FALSE(test, vfe_clock_name_matches(&fixture->vfe, "vfe0_src"));
	KUNIT_EXPECT_TRUE(test, vfe_clock_name_matches(&fixture->vfe, "camnoc_axi"));
	vfe_clock_test_exit(fixture);
}

static void vfe_clock_test_rear_pix(struct kunit *test)
{
	struct vfe_clock_test_fixture *fixture = kunit_kzalloc(test, sizeof(*fixture), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, fixture);
	vfe_clock_test_init(fixture, 0, true);
	KUNIT_EXPECT_TRUE(test, vfe_clock_name_matches(&fixture->vfe, "vfe0"));
	KUNIT_EXPECT_TRUE(test, vfe_clock_name_matches(&fixture->vfe, "vfe0_src"));
	KUNIT_EXPECT_FALSE(test, vfe_clock_name_matches(&fixture->vfe, "vfe1"));
	KUNIT_EXPECT_FALSE(test, vfe_clock_name_matches(&fixture->vfe, "vfe1_src"));
	vfe_clock_test_exit(fixture);
}

static void vfe_clock_test_source_is_scoped_to_pix(struct kunit *test)
{
	struct vfe_clock_test_fixture *fixture = kunit_kzalloc(test, sizeof(*fixture), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, fixture);
	vfe_clock_test_init(fixture, 1, false);
	KUNIT_EXPECT_TRUE(test, vfe_clock_name_matches(&fixture->vfe, "vfe1"));
	KUNIT_EXPECT_FALSE(test, vfe_clock_name_matches(&fixture->vfe, "vfe1_src"));
	KUNIT_EXPECT_TRUE(test, vfe_clock_name_matches(&fixture->vfe, "camnoc_axi"));
	vfe_clock_test_exit(fixture);
}

static struct kunit_case vfe_clock_test_cases[] = {
	KUNIT_CASE(vfe_clock_test_front_pix),
	KUNIT_CASE(vfe_clock_test_rear_pix),
	KUNIT_CASE(vfe_clock_test_source_is_scoped_to_pix),
	{}
};

static struct kunit_suite vfe_clock_test_suite = {
	.name = "camss-vfe-clock",
	.test_cases = vfe_clock_test_cases,
};

kunit_test_suite(vfe_clock_test_suite);
