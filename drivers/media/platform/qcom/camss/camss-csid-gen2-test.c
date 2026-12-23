// SPDX-License-Identifier: GPL-2.0
/* Ports beside the pixel path; included by camss-csid-gen2.c */
#include <kunit/static_stub.h>
#include <kunit/test.h>

static int csid_test_port_vc(struct csid_device *csid, u8 port)
{
	return port == 1 ? 1 : -ENOENT;
}

static bool csid_test_companion(const struct media_pad *pad)
{
	return pad->index != MSM_CSID_PAD_FIRST_SRC + CSID_IPP_PORT;
}

/* A port runs only while its video node streams, and is halted when it stops */
static void csid_companion(struct kunit *test)
{
	struct csid_device *csid = kunit_kzalloc(test, sizeof(*csid), GFP_KERNEL);
	struct camss_subdev_resources *res = kunit_kzalloc(test, sizeof(*res), GFP_KERNEL);
	struct camss_resources *soc = kunit_kzalloc(test, sizeof(*soc), GFP_KERNEL);
	struct camss *camss = kunit_kzalloc(test, sizeof(*camss), GFP_KERNEL);
	bool pix = camss_titan170_pix;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, csid);
	KUNIT_ASSERT_NOT_NULL(test, res);
	KUNIT_ASSERT_NOT_NULL(test, soc);
	KUNIT_ASSERT_NOT_NULL(test, camss);
	kunit_activate_static_stub(test, msm_csid_port_vc, csid_test_port_vc);
	kunit_activate_static_stub(test, msm_csid_pad_is_companion, csid_test_companion);
	res->csid.has_ipp = true;
	res->csid.formats = &csid_formats_gen2;
	soc->csid_res = res;
	camss->res = soc;
	csid->res = &res->csid;
	csid->camss = camss;
	csid->base = (void __iomem *)kunit_kzalloc(test, SZ_4K, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, (void __force *)csid->base);
	for (i = 0; i < ARRAY_SIZE(csid->pads); i++) {
		csid->pads[i].index = i;
		csid->fmt[i].code = MEDIA_BUS_FMT_SGRBG10_1X10;
	}
	csid->fmt[2].code = MEDIA_BUS_FMT_Y10_1X10;
	csid->phy.en_vc = BIT(CSID_IPP_PORT) | BIT(1);
	camss_titan170_pix = true;

	/* linked, but its node does not stream */
	csid_configure_stream(csid, 1);
	KUNIT_EXPECT_TRUE(test, readl(csid->base + CSID_IPP_CFG0) & BIT(RDI_CFG0_ENABLE));
	KUNIT_EXPECT_EQ(test, readl(csid->base + CSID_RDI_CFG0(1)), 0);

	/* the node starts beside PIX */
	csid_companion_stream(csid, 1, true);
	KUNIT_EXPECT_TRUE(test, readl(csid->base + CSID_RDI_CFG0(1)) & BIT(RDI_CFG0_ENABLE));
	KUNIT_EXPECT_EQ(test, (readl(csid->base + CSID_RDI_CFG0(1)) >>
			       RDI_CFG0_VIRTUAL_CHANNEL) & 0x1f, 1);
	KUNIT_EXPECT_EQ(test, readl(csid->base + CSID_RDI_CTRL(1)),
			HALT_CMD_RESUME_AT_FRAME_BOUNDARY);

	/* and stops: halted at the frame boundary, off, PIX untouched */
	writel(RDI_STATUS_HALTED, csid->base + CSID_RDI_STATUS(1));
	csid_companion_stream(csid, 1, false);
	KUNIT_EXPECT_EQ(test, readl(csid->base + CSID_RDI_CTRL(1)),
			HALT_CMD_HALT_AT_FRAME_BOUNDARY);
	KUNIT_EXPECT_FALSE(test, readl(csid->base + CSID_RDI_CFG0(1)) & BIT(RDI_CFG0_ENABLE));
	KUNIT_EXPECT_EQ(test, readl(csid->base + CSID_IPP_CTRL),
			HALT_CMD_RESUME_AT_FRAME_BOUNDARY);

	/* a port that does not reach a frame boundary is cut */
	csid_companion_stream(csid, 1, true);
	writel(0, csid->base + CSID_RDI_STATUS(1));
	csid_companion_stream(csid, 1, false);
	KUNIT_EXPECT_EQ(test, readl(csid->base + CSID_RDI_CTRL(1)),
			HALT_CMD_HALT_IMMEDIATELY);
	KUNIT_EXPECT_FALSE(test, readl(csid->base + CSID_RDI_CFG0(1)) & BIT(RDI_CFG0_ENABLE));

	/* armed before PIX: started with it */
	csid->companions = BIT(1);
	csid_configure_stream(csid, 1);
	KUNIT_EXPECT_TRUE(test, readl(csid->base + CSID_RDI_CFG0(1)) & BIT(RDI_CFG0_ENABLE));
	camss_titan170_pix = pix;
}

static struct kunit_case csid_gen2_cases[] = {
	KUNIT_CASE(csid_companion),
	{}
};

static struct kunit_suite csid_gen2_suite = {
	.name = "camss-csid-gen2",
	.test_cases = csid_gen2_cases,
};
kunit_test_suite(csid_gen2_suite);
