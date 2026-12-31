// SPDX-License-Identifier: GPL-2.0
/* Ports beside the pixel path; included by camss-csid-gen2.c */
#include <kunit/static_stub.h>
#include <kunit/test.h>

static int csid_test_port_vc(struct csid_device *csid, u8 port, u8 *dt)
{
	*dt = 0x32;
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
	bool halt_first = camss_csid_halt_first;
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
	KUNIT_EXPECT_EQ(test, (readl(csid->base + CSID_RDI_CFG0(1)) >>
			       RDI_CFG0_DATA_TYPE) & 0x3f, 0x32);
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

	/* PIX stops first, with the companion node still streaming. */
	camss_csid_halt_first = true;
	writel(RDI_STATUS_HALTED, csid->base + CSID_RDI_STATUS(1));
	csid_configure_stream(csid, 0);
	KUNIT_EXPECT_FALSE(test, readl(csid->base + CSID_RDI_CFG0(1)) & BIT(RDI_CFG0_ENABLE));
	KUNIT_EXPECT_EQ(test, readl(csid->base + CSID_RDI_CTRL(1)),
			HALT_CMD_HALT_AT_FRAME_BOUNDARY);
	csid_configure_stream(csid, 1);
	KUNIT_EXPECT_TRUE(test, readl(csid->base + CSID_RDI_CFG0(1)) & BIT(RDI_CFG0_ENABLE));
	camss_csid_halt_first = halt_first;
	camss_titan170_pix = pix;
}

static unsigned int csid_twin_starts;

/* The left half gets its command when the right one is ready to follow it */
static void csid_stub_ctrl_ipp(struct csid_device *csid, int enable)
{
	struct kunit *test = kunit_get_current_test();
	void __iomem *twin = csid->twin->base;

	csid_twin_starts++;
	KUNIT_EXPECT_EQ(test, enable, 1);
	KUNIT_EXPECT_EQ(test, csid->half.side, VFE_LEFT);
	KUNIT_EXPECT_TRUE(test, readl(twin + CSID_IPP_CFG0) & BIT(RDI_CFG0_ENABLE));
	KUNIT_EXPECT_EQ(test, readl(twin + CSID_IPP_CTRL), 0x0c | csid->id << 4);
}

/* Both CSIDs of a picture that two IFEs make, and one again after them */
static void csid_twin(struct kunit *test)
{
	struct csid_device *csid = kunit_kcalloc(test, 2, sizeof(*csid), GFP_KERNEL);
	struct csid_subdev_resources *res = kunit_kzalloc(test, sizeof(*res), GFP_KERNEL);
	struct camss *camss = kunit_kzalloc(test, sizeof(*camss), GFP_KERNEL);
	void *one = kunit_kzalloc(test, SZ_4K, GFP_KERNEL);
	const u32 crop = BIT(RDI_CFG0_CROP_H_EN) | BIT(RDI_CFG0_CROP_V_EN) |
			 BIT(RDI_CFG0_EARLY_EOF_EN);
	struct v4l2_mbus_framefmt *fmt;
	bool pix = camss_titan170_pix;
	unsigned int i;
	u32 cfg;

	KUNIT_ASSERT_NOT_NULL(test, csid);
	KUNIT_ASSERT_NOT_NULL(test, res);
	KUNIT_ASSERT_NOT_NULL(test, camss);
	KUNIT_ASSERT_NOT_NULL(test, one);
	res->has_ipp = true;
	res->formats = &csid_formats_gen2;
	for (i = 0; i < 2; i++) {
		csid[i].id = i;
		csid[i].res = res;
		csid[i].camss = camss;
		csid[i].base = (void __iomem *)kunit_kzalloc(test, SZ_4K, GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, (void __force *)csid[i].base);
	}
	fmt = &csid->fmt[MSM_CSID_PAD_FIRST_SRC + CSID_IPP_PORT];
	fmt->code = MEDIA_BUS_FMT_SGRBG10_1X10;
	fmt->width = 3328;
	fmt->height = 1872;
	csid->phy = (struct csid_phy_config) {
		.csiphy_id = 1, .lane_cnt = 3, .lane_assign = 0x210,
		.en_vc = BIT(CSID_IPP_PORT), .phy_sel = CSID_PHY_SEL_CPHY,
	};
	/* what the borrowed one is linked to does not matter, and stays */
	csid[1].phy.csiphy_id = 2;
	csid[1].phy.lane_cnt = 4;
	camss_titan170_pix = true;

	csid_configure_stream(csid, 1);
	memcpy_fromio(one, csid->base, SZ_4K);
	cfg = readl(csid->base + CSID_IPP_CFG0);
	KUNIT_EXPECT_EQ(test, cfg & crop, 0);
	KUNIT_EXPECT_EQ(test, readl(csid->base + CSID_IPP_HCROP), 0);
	KUNIT_EXPECT_EQ(test, readl(csid->base + CSID_IPP_CTRL), 1);

	csid[0].half = (struct vfe_half) { VFE_LEFT, 2071, 1384 };
	csid[1].half = (struct vfe_half) { VFE_RIGHT, 2071, 1384 };
	csid->twin = &csid[1];
	csid_twin_starts = 0;
	kunit_activate_static_stub(test, __csid_ctrl_ipp, csid_stub_ctrl_ipp);
	csid_configure_stream(csid, 1);
	kunit_deactivate_static_stub(test, __csid_ctrl_ipp);
	KUNIT_EXPECT_EQ(test, csid_twin_starts, 1);
	csid_configure_stream(csid, 1);
	for (i = 0; i < 2; i++) {
		KUNIT_EXPECT_EQ(test, readl(csid[i].base + CSID_IPP_CFG0), cfg | crop);
		KUNIT_EXPECT_EQ(test, readl(csid[i].base + CSID_IPP_VCROP), 1871 << 16);
		KUNIT_EXPECT_EQ(test, readl(csid[i].base + CSID_CSI2_RX_CFG0),
				readl((void __iomem *)one + CSID_CSI2_RX_CFG0));
	}
	KUNIT_EXPECT_EQ(test, readl(csid[0].base + CSID_IPP_HCROP), 2071 << 16);
	KUNIT_EXPECT_EQ(test, readl(csid[1].base + CSID_IPP_HCROP), 3327 << 16 | 1384);
	KUNIT_EXPECT_EQ(test, readl(csid[0].base + CSID_IPP_CTRL), 0x9);
	KUNIT_EXPECT_EQ(test, readl(csid[1].base + CSID_IPP_CTRL), 0xc);
	KUNIT_EXPECT_EQ(test, csid[1].phy.csiphy_id, 2);
	KUNIT_EXPECT_EQ(test, csid[1].phy.lane_cnt, 4);

	/* the halt is the left one's */
	writel(RDI_STATUS_HALTED, csid[1].base + CSID_IPP_STATUS);
	csid_configure_stream(csid, 0);
	KUNIT_EXPECT_EQ(test, readl(csid[0].base + CSID_IPP_CTRL), 0x8);
	KUNIT_EXPECT_EQ(test, readl(csid[1].base + CSID_IPP_CTRL), 0xc);

	/* one again, after the reset of its power-up */
	csid->twin = NULL;
	memset(&csid->half, 0, sizeof(csid->half));
	memset((void __force *)csid->base, 0, SZ_4K);
	csid_configure_stream(csid, 1);
	KUNIT_EXPECT_MEMEQ(test, (void __force *)csid->base, one, SZ_4K);
	camss_titan170_pix = pix;
}

static struct kunit_case csid_gen2_cases[] = {
	KUNIT_CASE(csid_companion),
	KUNIT_CASE(csid_twin),
	{}
};

static struct kunit_suite csid_gen2_suite = {
	.name = "camss-csid-gen2",
	.test_cases = csid_gen2_cases,
};
kunit_test_suite(csid_gen2_suite);
