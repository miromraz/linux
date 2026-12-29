// SPDX-License-Identifier: GPL-2.0
/* Interconnect votes around the switches of TITAN_TOP; included by camss.c */
#include <kunit/resource.h>
#include <kunit/test.h>

struct camss_genpd_ctx {
	struct generic_pm_domain domain;
	struct camss *camss;
	struct device *other;		/* CCI, ICP or LRME */
	bool added[2], on, voted, fail;
	unsigned int ons, offs, unvoted;
};

static int camss_genpd_fake_icc_set(struct camss *camss, bool on)
{
	struct camss_genpd_ctx *ctx = kunit_get_current_test()->priv;

	if (on && ctx->fail)
		return -EIO;
	ctx->voted = on;
	return 0;
}

static int camss_genpd_fake_on(struct generic_pm_domain *domain)
{
	struct camss_genpd_ctx *ctx = container_of(domain, struct camss_genpd_ctx, domain);

	ctx->on = true;
	ctx->ons++;
	ctx->unvoted += !ctx->voted;
	return 0;
}

static int camss_genpd_fake_off(struct generic_pm_domain *domain)
{
	struct camss_genpd_ctx *ctx = container_of(domain, struct camss_genpd_ctx, domain);

	ctx->on = false;
	ctx->offs++;
	ctx->unvoted += !ctx->voted;
	return 0;
}

KUNIT_DEFINE_ACTION_WRAPPER(camss_genpd_free_device, root_device_unregister,
			    struct device *);

/* Not kunit_device_register(): a domain takes only devices without a driver. */
static struct device *camss_genpd_test_device(struct kunit *test, const char *name)
{
	struct device *dev = root_device_register(name);

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, camss_genpd_free_device, dev), 0);
	return dev;
}

static int camss_genpd_test_init(struct kunit *test)
{
	static const struct camss_resources res;
	struct camss_genpd_ctx *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	struct device *top;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	test->priv = ctx;
	ctx->camss = kunit_kzalloc(test, sizeof(*ctx->camss), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx->camss);
	ctx->camss->res = &res;
	ctx->camss->dev = camss_genpd_test_device(test, "camss");
	top = camss_genpd_test_device(test, "camss-top");
	ctx->other = camss_genpd_test_device(test, "camss-other");
	dev_set_drvdata(ctx->camss->dev, ctx->camss);

	ctx->domain.name = "titan-top-test";
	ctx->domain.power_on = camss_genpd_fake_on;
	ctx->domain.power_off = camss_genpd_fake_off;
	KUNIT_ASSERT_EQ(test, pm_genpd_init(&ctx->domain, NULL, true), 0);
	KUNIT_ASSERT_EQ(test, pm_genpd_add_device(&ctx->domain, top), 0);
	ctx->added[0] = true;
	ctx->camss->genpd = top;
	KUNIT_ASSERT_EQ(test, pm_genpd_add_device(&ctx->domain, ctx->other), 0);
	ctx->added[1] = true;
	pm_runtime_enable(top);
	pm_runtime_enable(ctx->other);
	kunit_activate_static_stub(test, camss_icc_set, camss_genpd_fake_icc_set);
	return 0;
}

static void camss_genpd_test_exit(struct kunit *test)
{
	struct camss_genpd_ctx *ctx = test->priv;

	if (!ctx)
		return;
	if (ctx->added[1]) {
		pm_runtime_disable(ctx->other);
		pm_genpd_remove_device(ctx->other);
	}
	if (ctx->added[0]) {
		if (ctx->camss->genpd_nb.notifier_call)
			dev_pm_genpd_remove_notifier(ctx->camss->genpd);
		pm_runtime_disable(ctx->camss->genpd);
		pm_genpd_remove_device(ctx->camss->genpd);
	}
	if (ctx->domain.power_on)
		pm_genpd_remove(&ctx->domain);
}

/* LRME starts before camss and CCI lets go after it: the IPE viewfinder. */
static void camss_genpd_other_first_and_last(struct kunit *test)
{
	struct camss_genpd_ctx *ctx = test->priv;
	unsigned int offs;

	KUNIT_ASSERT_EQ(test, camss_genpd_votes_init(ctx->camss), 0);
	KUNIT_EXPECT_FALSE(test, ctx->on);
	KUNIT_EXPECT_FALSE(test, ctx->voted);
	offs = ctx->offs;

	KUNIT_ASSERT_EQ(test, pm_runtime_resume_and_get(ctx->other), 0);
	KUNIT_EXPECT_TRUE(test, ctx->on);
	KUNIT_EXPECT_TRUE(test, ctx->voted);
	KUNIT_ASSERT_EQ(test, camss_runtime_resume(ctx->camss->dev), 0);
	KUNIT_EXPECT_EQ(test, camss_runtime_suspend(ctx->camss->dev), 0);
	/* camss is idle, the domain is still on */
	KUNIT_EXPECT_TRUE(test, ctx->on);
	KUNIT_EXPECT_TRUE(test, ctx->voted);
	pm_runtime_put_sync(ctx->other);
	KUNIT_EXPECT_FALSE(test, ctx->on);
	KUNIT_EXPECT_FALSE(test, ctx->voted);
	KUNIT_EXPECT_EQ(test, ctx->offs, offs + 1);
	KUNIT_EXPECT_EQ(test, ctx->unvoted, 0);
}

/* The plain viewfinder: camss alone. */
static void camss_genpd_camss_alone(struct kunit *test)
{
	struct camss_genpd_ctx *ctx = test->priv;
	unsigned int ons;

	KUNIT_ASSERT_EQ(test, camss_genpd_votes_init(ctx->camss), 0);
	ons = ctx->ons;
	KUNIT_ASSERT_EQ(test, camss_runtime_resume(ctx->camss->dev), 0);
	KUNIT_EXPECT_TRUE(test, ctx->on);
	KUNIT_EXPECT_TRUE(test, ctx->voted);
	KUNIT_EXPECT_EQ(test, camss_runtime_suspend(ctx->camss->dev), 0);
	KUNIT_EXPECT_FALSE(test, ctx->on);
	KUNIT_EXPECT_FALSE(test, ctx->voted);
	KUNIT_EXPECT_EQ(test, ctx->ons, ons + 1);
	KUNIT_EXPECT_EQ(test, ctx->unvoted, 0);
}

/* camss probes while the CCI probes a sensor: vote now, drop with the domain. */
static void camss_genpd_on_at_probe(struct kunit *test)
{
	struct camss_genpd_ctx *ctx = test->priv;

	KUNIT_ASSERT_EQ(test, pm_runtime_resume_and_get(ctx->other), 0);
	ctx->unvoted = 0;	/* nobody was there to vote */
	KUNIT_ASSERT_EQ(test, camss_genpd_votes_init(ctx->camss), 0);
	KUNIT_EXPECT_TRUE(test, ctx->voted);
	pm_runtime_put_sync(ctx->other);
	KUNIT_EXPECT_FALSE(test, ctx->on);
	KUNIT_EXPECT_FALSE(test, ctx->voted);
	KUNIT_EXPECT_EQ(test, ctx->unvoted, 0);
}

/* No votes, no power: the user gets the error and may try again. */
static void camss_genpd_vote_fails(struct kunit *test)
{
	struct camss_genpd_ctx *ctx = test->priv;

	KUNIT_ASSERT_EQ(test, camss_genpd_votes_init(ctx->camss), 0);
	ctx->fail = true;
	KUNIT_EXPECT_LT(test, camss_runtime_resume(ctx->camss->dev), 0);
	KUNIT_EXPECT_FALSE(test, ctx->on);
	KUNIT_EXPECT_FALSE(test, ctx->voted);
	ctx->fail = false;
	pm_runtime_set_suspended(ctx->camss->genpd);
	KUNIT_ASSERT_EQ(test, camss_runtime_resume(ctx->camss->dev), 0);
	KUNIT_EXPECT_EQ(test, camss_runtime_suspend(ctx->camss->dev), 0);
	KUNIT_EXPECT_EQ(test, ctx->unvoted, 0);
}

static struct kunit_case camss_genpd_cases[] = {
	KUNIT_CASE(camss_genpd_other_first_and_last),
	KUNIT_CASE(camss_genpd_camss_alone),
	KUNIT_CASE(camss_genpd_on_at_probe),
	KUNIT_CASE(camss_genpd_vote_fails),
	{}
};

static struct kunit_suite camss_genpd_suite = {
	.name = "camss-genpd",
	.init = camss_genpd_test_init,
	.exit = camss_genpd_test_exit,
	.test_cases = camss_genpd_cases,
};

kunit_test_suite(camss_genpd_suite);
