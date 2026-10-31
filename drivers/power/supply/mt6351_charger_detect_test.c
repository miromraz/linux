// SPDX-License-Identifier: GPL-2.0-only
/* Included by mt6351_charger_detect.c to test its private decision logic. */
#include <kunit/test.h>

struct mt6351_bc12_fake {
	int result[MT6351_BC12_NUM_STEPS];
	unsigned int calls;
	enum mt6351_bc12_step order[MT6351_BC12_NUM_STEPS];
};

static int mt6351_bc12_fake_measure(void *ctx, enum mt6351_bc12_step step)
{
	struct mt6351_bc12_fake *fake = ctx;

	if (fake->calls < MT6351_BC12_NUM_STEPS)
		fake->order[fake->calls] = step;
	fake->calls++;

	return fake->result[step];
}

static void mt6351_bc12_expect(struct kunit *test, int dcd, int primary,
			       int secondary, enum power_supply_usb_type type,
			       unsigned int steps)
{
	struct mt6351_bc12_fake fake = {
		.result = {
			[MT6351_BC12_DCD] = dcd,
			[MT6351_BC12_PRIMARY] = primary,
			[MT6351_BC12_SECONDARY] = secondary,
		},
	};
	unsigned int i;

	KUNIT_EXPECT_EQ(test, mt6351_bc12_classify(mt6351_bc12_fake_measure, &fake),
			type);
	KUNIT_ASSERT_EQ(test, fake.calls, steps);
	/* Steps always run in DCD, primary, secondary order */
	for (i = 0; i < steps; i++)
		KUNIT_EXPECT_EQ(test, (unsigned int)fake.order[i], i);
}

static void mt6351_bc12_test_sdp(struct kunit *test)
{
	mt6351_bc12_expect(test, 0, 0, 1, POWER_SUPPLY_USB_TYPE_SDP, 2);
}

static void mt6351_bc12_test_cdp(struct kunit *test)
{
	mt6351_bc12_expect(test, 0, 1, 0, POWER_SUPPLY_USB_TYPE_CDP, 3);
}

static void mt6351_bc12_test_dcp(struct kunit *test)
{
	mt6351_bc12_expect(test, 0, 1, 1, POWER_SUPPLY_USB_TYPE_DCP, 3);
}

static void mt6351_bc12_test_no_data_contact(struct kunit *test)
{
	mt6351_bc12_expect(test, 1, 1, 1, POWER_SUPPLY_USB_TYPE_UNKNOWN, 1);
}

static void mt6351_bc12_test_errors_are_sdp(struct kunit *test)
{
	mt6351_bc12_expect(test, -EIO, 1, 1, POWER_SUPPLY_USB_TYPE_SDP, 1);
	mt6351_bc12_expect(test, 0, -ETIMEDOUT, 1, POWER_SUPPLY_USB_TYPE_SDP, 2);
	mt6351_bc12_expect(test, 0, 1, -EIO, POWER_SUPPLY_USB_TYPE_SDP, 3);
}

static void mt6351_bc12_test_current(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, mt6351_bc12_current_ua(POWER_SUPPLY_USB_TYPE_DCP),
			1500000);
	KUNIT_EXPECT_EQ(test, mt6351_bc12_current_ua(POWER_SUPPLY_USB_TYPE_CDP),
			1500000);
	KUNIT_EXPECT_EQ(test, mt6351_bc12_current_ua(POWER_SUPPLY_USB_TYPE_SDP),
			500000);
	KUNIT_EXPECT_EQ(test, mt6351_bc12_current_ua(POWER_SUPPLY_USB_TYPE_UNKNOWN),
			500000);
}

/* A VBUS session of @session_ms followed by a gap of @gap_ms */
static void mt6351_bc12_session(struct kunit *test, struct mt6351_bc12_guard *g,
				unsigned long *t, unsigned int session_ms,
				unsigned int gap_ms, bool detect)
{
	KUNIT_EXPECT_EQ(test, mt6351_bc12_guard_attach(g, *t), detect);
	*t += msecs_to_jiffies(session_ms);
	mt6351_bc12_guard_detach(g, *t);
	*t += msecs_to_jiffies(gap_ms);
}

static void mt6351_bc12_guard_bounce_out(struct kunit *test,
					 struct mt6351_bc12_guard *g,
					 unsigned long *t)
{
	unsigned int i;

	for (i = 0; i < MT6351_BC12_MAX_BOUNCES; i++)
		mt6351_bc12_session(test, g, t, 300, 100, true);
}

static void mt6351_bc12_test_guard_bounces(struct kunit *test)
{
	struct mt6351_bc12_guard g = {};
	unsigned long t = 1000;

	/* Sessions ending right after detection: the first few are detected */
	mt6351_bc12_guard_bounce_out(test, &g, &t);

	/* Then attaches are not detected while VBUS keeps bouncing */
	mt6351_bc12_session(test, &g, &t, 300, 100, false);
	mt6351_bc12_session(test, &g, &t, 300, 100, false);
	KUNIT_EXPECT_FALSE(test, mt6351_bc12_guard_attach(&g, t));
}

static void mt6351_bc12_test_guard_unplug_rearms(struct kunit *test)
{
	struct mt6351_bc12_guard g = {};
	unsigned long t = 1000;

	unsigned long window = msecs_to_jiffies(MT6351_BC12_BOUNCE_MS);

	mt6351_bc12_guard_bounce_out(test, &g, &t);
	mt6351_bc12_session(test, &g, &t, 300, 0, false);
	/* A VBUS gap one jiffy short of the bounce time is still a bounce ... */
	t += window - 1;
	KUNIT_EXPECT_FALSE(test, mt6351_bc12_guard_attach(&g, t));
	mt6351_bc12_guard_detach(&g, t);
	/* ... a full one is an unplug and rearms detection */
	t += window;
	KUNIT_EXPECT_TRUE(test, mt6351_bc12_guard_attach(&g, t));
}

static void mt6351_bc12_test_guard_long_session_rearms(struct kunit *test)
{
	struct mt6351_bc12_guard g = {};
	unsigned long t = 1000;

	mt6351_bc12_guard_bounce_out(test, &g, &t);
	/* VBUS stays this time, without detection */
	mt6351_bc12_session(test, &g, &t, MT6351_BC12_BOUNCE_MS, 100, false);
	/* The bounce count starts over */
	mt6351_bc12_guard_bounce_out(test, &g, &t);
	KUNIT_EXPECT_FALSE(test, mt6351_bc12_guard_attach(&g, t));
}

static void mt6351_bc12_test_guard_stable_sessions(struct kunit *test)
{
	struct mt6351_bc12_guard g = {};
	unsigned long t = 1000;
	unsigned int i;

	/* Bounces that are not consecutive never stop detection */
	for (i = 0; i < 2 * MT6351_BC12_MAX_BOUNCES; i++) {
		mt6351_bc12_session(test, &g, &t, 300, 100, true);
		mt6351_bc12_session(test, &g, &t, 5000, 100, true);
	}
}

static void mt6351_bc12_test_guard_jiffies_wrap(struct kunit *test)
{
	struct mt6351_bc12_guard g = {};
	unsigned long t = ULONG_MAX - msecs_to_jiffies(500);

	mt6351_bc12_guard_bounce_out(test, &g, &t);
	mt6351_bc12_session(test, &g, &t, 300, 100, false);
	t += msecs_to_jiffies(MT6351_BC12_BOUNCE_MS);
	KUNIT_EXPECT_TRUE(test, mt6351_bc12_guard_attach(&g, t));
}

static void mt6351_bc12_test_retry(struct kunit *test)
{
	unsigned int retries = 0, i;

	/* PHY port not powered by the controller yet: bounded retries */
	for (i = 0; i < MT6351_BC12_RETRIES; i++)
		KUNIT_EXPECT_TRUE(test, mt6351_bc12_retry(-EAGAIN, &retries));
	KUNIT_EXPECT_FALSE(test, mt6351_bc12_retry(-EAGAIN, &retries));

	/* Success, a connected gadget and real errors are final */
	retries = 0;
	KUNIT_EXPECT_FALSE(test, mt6351_bc12_retry(0, &retries));
	KUNIT_EXPECT_FALSE(test, mt6351_bc12_retry(-EBUSY, &retries));
	KUNIT_EXPECT_FALSE(test, mt6351_bc12_retry(-ESTALE, &retries));
	KUNIT_EXPECT_FALSE(test, mt6351_bc12_retry(-EIO, &retries));
	KUNIT_EXPECT_EQ(test, retries, 0);
}

static struct kunit_case mt6351_bc12_test_cases[] = {
	KUNIT_CASE(mt6351_bc12_test_sdp),
	KUNIT_CASE(mt6351_bc12_test_cdp),
	KUNIT_CASE(mt6351_bc12_test_dcp),
	KUNIT_CASE(mt6351_bc12_test_no_data_contact),
	KUNIT_CASE(mt6351_bc12_test_errors_are_sdp),
	KUNIT_CASE(mt6351_bc12_test_current),
	KUNIT_CASE(mt6351_bc12_test_guard_bounces),
	KUNIT_CASE(mt6351_bc12_test_guard_unplug_rearms),
	KUNIT_CASE(mt6351_bc12_test_guard_long_session_rearms),
	KUNIT_CASE(mt6351_bc12_test_guard_stable_sessions),
	KUNIT_CASE(mt6351_bc12_test_guard_jiffies_wrap),
	KUNIT_CASE(mt6351_bc12_test_retry),
	{}
};

static struct kunit_suite mt6351_bc12_test_suite = {
	.name = "mt6351-bc12",
	.test_cases = mt6351_bc12_test_cases,
};

kunit_test_suite(mt6351_bc12_test_suite);
