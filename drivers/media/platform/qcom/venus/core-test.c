// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the recovery and runtime PM of the Venus core with a faked
 * firmware and interrupt. Included by core.c.
 */
#include <kunit/platform_device.h>
#include <kunit/test.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/irq.h>
#include <linux/irqdesc.h>
#include <linux/workqueue.h>

#define VENUS_TEST_ALWAYS	UINT_MAX

struct venus_test {
	struct venus_core core;
	struct kunit *test;
	int power;			/* POWER_ON minus POWER_OFF */
	int suspend_err;
	unsigned int suspend_fails;	/* this many times from now on */
	unsigned int resume_fails;
	unsigned int init_crashes;
	unsigned int power_ons;
	unsigned int power_fail_at;	/* the POWER_ON that fails, from 1 */
	unsigned int unpowered;		/* accesses to a core that is off */
	bool dead;			/* no resume until the next boot */
	unsigned int report_ms;		/* from a crash to its message */
	unsigned int inits;
};

static struct venus_test *to_venus_test(struct venus_core *core)
{
	return container_of(core, struct venus_test, core);
}

static bool venus_test_take(unsigned int *count)
{
	if (!*count)
		return false;
	if (*count != VENUS_TEST_ALWAYS)
		--*count;
	return true;
}

static unsigned int venus_test_irq_depth(struct venus_test *t)
{
	return irq_to_desc(t->core.irq)->depth;
}

/* The only message of this firmware is that it has crashed */
static irqreturn_t venus_test_isr_thread(int irq, void *core)
{
	msleep(to_venus_test(core)->report_ms);
	venus_event_notify(core, EVT_SYS_ERROR);

	return IRQ_HANDLED;
}

static void venus_test_access(struct venus_core *core)
{
	if (!to_venus_test(core)->power)
		to_venus_test(core)->unpowered++;
}

static int venus_test_core_init(struct venus_core *core)
{
	struct venus_test *t = to_venus_test(core);

	t->inits++;
	venus_test_access(core);
	/* No interrupt, no answer */
	if (venus_test_irq_depth(t))
		return 0;

	if (venus_test_take(&t->init_crashes)) {
		generic_handle_irq_safe(core->irq);
	} else {
		core->error = HFI_ERR_NONE;
		complete(&core->done);
	}

	return 0;
}

static int venus_test_core_deinit(struct venus_core *core)
{
	return 0;
}

static int venus_test_suspend(struct venus_core *core)
{
	struct venus_test *t = to_venus_test(core);

	return venus_test_take(&t->suspend_fails) ? t->suspend_err : 0;
}

static int venus_test_resume(struct venus_core *core)
{
	struct venus_test *t = to_venus_test(core);

	venus_test_access(core);

	return t->dead || venus_test_take(&t->resume_fails) ? -ETIMEDOUT : 0;
}

static const struct hfi_ops venus_test_hfi_ops = {
	.core_init = venus_test_core_init,
	.core_deinit = venus_test_core_deinit,
	.suspend = venus_test_suspend,
	.resume = venus_test_resume,
};

static int venus_test_core_power(struct venus_core *core, int on)
{
	struct venus_test *t = to_venus_test(core);

	if (on == POWER_ON && ++t->power_ons == t->power_fail_at)
		return -ETIMEDOUT;
	t->power += on == POWER_ON ? 1 : -1;

	return 0;
}

static const struct venus_pm_ops venus_test_pm_ops = {
	.core_power = venus_test_core_power,
};

static int venus_test_boot(struct venus_core *core)
{
	venus_test_access(core);
	to_venus_test(core)->dead = false;

	return 0;
}

static int venus_test_stop(struct venus_core *core)
{
	venus_test_access(core);

	return 0;
}

static void venus_test_nop(struct venus_core *core)
{
}

/* The stubs belong to the test thread, so lend them to the worker */
static void venus_test_recover(struct work_struct *work)
{
	struct venus_core *core = container_of(work, struct venus_core, work.work);

	current->kunit_test = to_venus_test(core)->test;
	venus_sys_error_handler(work);
	current->kunit_test = NULL;
}

static int venus_test_probe(struct platform_device *pdev)
{
	return 0;
}

static struct platform_driver venus_test_driver = {
	.probe = venus_test_probe,
	.driver = {
		.name = "venus-core-test",
		.pm = &venus_pm_ops,
	},
};

static struct device *venus_test_device(struct kunit *test, const char *name,
					struct device *parent, void *data)
{
	struct platform_device *pdev;

	pdev = kunit_platform_device_alloc(test, name, PLATFORM_DEVID_NONE);
	KUNIT_ASSERT_NOT_NULL(test, pdev);
	pdev->dev.parent = parent;
	platform_set_drvdata(pdev, data);
	KUNIT_ASSERT_EQ(test, kunit_platform_device_add(test, pdev), 0);
	pm_runtime_enable(&pdev->dev);

	return &pdev->dev;
}

/* A core with started firmware, in use once */
static int venus_test_init(struct kunit *test)
{
	struct venus_test *t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	struct venus_core *core = &t->core;

	KUNIT_ASSERT_NOT_NULL(test, t);
	t->test = test;
	t->suspend_err = -ETIMEDOUT;

	core->irq = irq_alloc_desc(0);
	KUNIT_ASSERT_GT(test, core->irq, 0);
	irq_set_chip_and_handler(core->irq, &dummy_irq_chip, handle_simple_irq);

	mutex_init(&core->lock);
	INIT_LIST_HEAD(&core->instances);
	INIT_DELAYED_WORK(&core->work, venus_test_recover);
	init_waitqueue_head(&core->sys_err_done);
	init_completion(&core->done);
	core->ops = &venus_test_hfi_ops;
	core->core_ops = &venus_core_ops;
	core->pm_ops = &venus_test_pm_ops;
	core->state = CORE_INIT;
	KUNIT_ASSERT_EQ(test, request_threaded_irq(core->irq, NULL, venus_test_isr_thread,
						   IRQF_ONESHOT, "venus-core-test", core), 0);
	KUNIT_ASSERT_EQ(test, venus_test_irq_depth(t), 0);

	kunit_activate_static_stub(test, venus_boot, venus_test_boot);
	kunit_activate_static_stub(test, venus_shutdown, venus_test_stop);
	kunit_activate_static_stub(test, venus_coredump, venus_test_nop);
	kunit_activate_static_stub(test, hfi_reinit, venus_test_nop);

	KUNIT_ASSERT_EQ(test, kunit_platform_driver_register(test, &venus_test_driver), 0);
	core->dev = venus_test_device(test, "venus-core-test", NULL, core);
	KUNIT_ASSERT_PTR_EQ(test, core->dev->driver, &venus_test_driver.driver);
	KUNIT_ASSERT_EQ(test, pm_runtime_get_sync(core->dev), 0);
	KUNIT_ASSERT_EQ(test, t->power, 1);
	/* Adding a child resumes the parent, so only now */
	core->dev_dec = venus_test_device(test, "venus-dec-test", core->dev, NULL);
	core->dev_enc = venus_test_device(test, "venus-enc-test", core->dev, NULL);

	test->priv = t;
	return 0;
}

static void venus_test_exit(struct kunit *test)
{
	struct venus_test *t = test->priv;

	if (!t)
		return;
	disable_delayed_work_sync(&t->core.work);
	pm_runtime_disable(t->core.dev);
	pm_runtime_disable(t->core.dev_dec);
	pm_runtime_disable(t->core.dev_enc);
	free_irq(t->core.irq, &t->core);
	irq_free_desc(t->core.irq);
}

/* Wait until the recovery has ended, in one way or the other */
static void venus_test_wait(struct venus_test *t)
{
	KUNIT_EXPECT_GT(t->test,
			wait_event_timeout(t->core.sys_err_done,
					   !test_bit(0, &t->core.sys_error),
					   30 * HZ), 0);
	flush_delayed_work(&t->core.work);
}

static void venus_test_expect_usable(struct venus_test *t)
{
	struct device *dev = t->core.dev;

	KUNIT_EXPECT_EQ(t->test, t->core.state, CORE_INIT);
	KUNIT_EXPECT_EQ(t->test, venus_test_irq_depth(t), 0);
	KUNIT_EXPECT_FALSE(t->test, delayed_work_pending(&t->core.work));
	KUNIT_EXPECT_TRUE(t->test, pm_runtime_suspended(dev));
	KUNIT_EXPECT_EQ(t->test, t->power, 0);
	/* Open and close */
	KUNIT_EXPECT_EQ(t->test, pm_runtime_resume_and_get(dev), 0);
	KUNIT_EXPECT_EQ(t->test, t->power, 1);
	KUNIT_EXPECT_EQ(t->test, pm_runtime_put_sync(dev), 0);
	KUNIT_EXPECT_EQ(t->test, t->power, 0);
	/* System sleep */
	KUNIT_EXPECT_EQ(t->test, pm_runtime_force_suspend(dev), 0);
	KUNIT_EXPECT_EQ(t->test, pm_runtime_force_resume(dev), 0);
}

/* The firmware neither gets idle nor reports an error */
static void venus_test_hang(struct kunit *test)
{
	struct venus_test *t = test->priv;

	t->suspend_fails = 1;
	KUNIT_EXPECT_EQ(test, pm_runtime_put_sync(t->core.dev), -EBUSY);
	venus_test_wait(t);
	KUNIT_EXPECT_EQ(test, t->inits, 1);
	venus_test_expect_usable(t);
}

/* The core shall suspend between a reported error and the recovery */
static void venus_test_suspend_after_error(struct kunit *test)
{
	struct venus_test *t = test->priv;

	t->suspend_fails = 1;
	t->suspend_err = -EINVAL;
	venus_event_notify(&t->core, EVT_SYS_ERROR);
	pm_runtime_put_sync(t->core.dev);
	venus_test_wait(t);
	KUNIT_EXPECT_EQ(test, t->inits, 1);
	venus_test_expect_usable(t);
}

/* A system sleep finds a session at work: no sleep, but no restart either */
static void venus_test_sleep_busy(struct kunit *test)
{
	struct venus_test *t = test->priv;

	t->suspend_fails = 1;
	KUNIT_EXPECT_LT(test, pm_runtime_force_suspend(t->core.dev), 0);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&t->core.work));
	KUNIT_EXPECT_FALSE(test, test_bit(0, &t->core.sys_error));
	KUNIT_EXPECT_EQ(test, pm_runtime_put_sync(t->core.dev), 0);
	KUNIT_EXPECT_EQ(test, t->inits, 0);
	venus_test_expect_usable(t);
}

/*
 * The core never suspends, not even after a restart: give up, do not loop, and
 * switch it off, or no system sleep would be possible any more.
 */
static void venus_test_hang_always(struct kunit *test)
{
	struct venus_test *t = test->priv;

	t->suspend_fails = VENUS_TEST_ALWAYS;
	pm_runtime_put_sync(t->core.dev);
	venus_test_wait(t);
	msleep(1000);
	KUNIT_EXPECT_EQ(test, t->inits, VENUS_MAX_SYS_ERR_RETRIES + 1);
	KUNIT_EXPECT_EQ(test, t->core.state, CORE_UNINIT);
	KUNIT_EXPECT_EQ(test, venus_test_irq_depth(t), 0);
	KUNIT_EXPECT_TRUE(test, pm_runtime_suspended(t->core.dev));
	KUNIT_EXPECT_EQ(test, t->power, 0);
	KUNIT_EXPECT_EQ(test, pm_runtime_force_suspend(t->core.dev), 0);
	KUNIT_EXPECT_EQ(test, pm_runtime_force_resume(t->core.dev), 0);
}

/* The firmware crashes again while the recovery starts it */
static void venus_test_crash_in_recovery(struct kunit *test)
{
	struct venus_test *t = test->priv;

	t->init_crashes = 1;
	venus_event_notify(&t->core, EVT_SYS_ERROR);
	pm_runtime_put_sync(t->core.dev);
	venus_test_wait(t);
	KUNIT_EXPECT_EQ(test, t->inits, 2);
	venus_test_expect_usable(t);
}

/* The firmware crashes at every start: give up, do not loop */
static void venus_test_give_up(struct kunit *test, unsigned int report_ms)
{
	struct venus_test *t = test->priv;

	t->report_ms = report_ms;
	t->init_crashes = VENUS_TEST_ALWAYS;
	venus_event_notify(&t->core, EVT_SYS_ERROR);
	pm_runtime_put_sync(t->core.dev);
	venus_test_wait(t);
	msleep(1500);
	KUNIT_EXPECT_EQ(test, t->inits, VENUS_MAX_SYS_ERR_RETRIES + 1);
	KUNIT_EXPECT_FALSE(test, delayed_work_pending(&t->core.work));
	KUNIT_EXPECT_FALSE(test, test_bit(0, &t->core.sys_error));
	KUNIT_EXPECT_EQ(test, venus_test_irq_depth(t), 0);
	KUNIT_EXPECT_EQ(test, t->power, 0);
}

static void venus_test_crash_always(struct kunit *test)
{
	venus_test_give_up(test, 0);
}

/* The message comes just after hfi_core_init() has given up waiting */
static void venus_test_crash_always_late(struct kunit *test)
{
	venus_test_give_up(test, 1100);
}

/* The firmware does not start at a resume */
static void venus_test_resume_fails(struct kunit *test)
{
	struct venus_test *t = test->priv;
	struct device *dev = t->core.dev;

	KUNIT_ASSERT_EQ(test, pm_runtime_put_sync(dev), 0);
	t->resume_fails = 2;
	KUNIT_EXPECT_EQ(test, pm_runtime_resume_and_get(dev), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, t->power, 0);
	KUNIT_EXPECT_EQ(test, pm_runtime_resume_and_get(dev), -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, t->power, 0);
	venus_test_expect_usable(t);
}

/* The core cannot be powered up at the start or in the middle of the recovery */
static void venus_test_power_fails(struct kunit *test)
{
	struct venus_test *t = test->priv;
	unsigned int at;

	KUNIT_ASSERT_EQ(test, pm_runtime_put_sync(t->core.dev), 0);
	for (at = 1; at <= 2; at++) {
		t->power_ons = 0;
		t->power_fail_at = at;
		t->inits = 0;
		venus_event_notify(&t->core, EVT_SYS_ERROR);
		venus_test_wait(t);
		KUNIT_EXPECT_GE(test, t->power_ons, at + 2);
		KUNIT_EXPECT_EQ(test, t->inits, 1);
		KUNIT_EXPECT_EQ(test, t->unpowered, 0);
		venus_test_expect_usable(t);
	}
}

/* The core is suspended and its firmware does not start any more */
static void venus_test_dead_at_resume(struct kunit *test)
{
	struct venus_test *t = test->priv;

	KUNIT_ASSERT_EQ(test, pm_runtime_put_sync(t->core.dev), 0);
	t->dead = true;
	venus_event_notify(&t->core, EVT_SYS_ERROR);
	venus_test_wait(t);
	KUNIT_EXPECT_EQ(test, t->inits, 1);
	KUNIT_EXPECT_EQ(test, t->unpowered, 0);
	venus_test_expect_usable(t);
}

/* An error or a retry just before a system sleep waits until it is over */
static void venus_test_freeze(struct kunit *test)
{
	struct venus_test *t = test->priv;
	unsigned int retries;

	KUNIT_ASSERT_EQ(test, pm_runtime_put_sync(t->core.dev), 0);
	t->power_ons = 0;
	t->power_fail_at = 1;

	freeze_workqueues_begin();
	venus_event_notify(&t->core, EVT_SYS_ERROR);
	msleep(100);
	KUNIT_EXPECT_EQ(test, t->power_ons, 0);
	thaw_workqueues();

	KUNIT_EXPECT_EQ(test, read_poll_timeout(READ_ONCE, retries, retries, 10000, 5000000,
						false, t->core.sys_err_retries), 0);
	freeze_workqueues_begin();
	msleep(700);
	KUNIT_EXPECT_EQ(test, t->power_ons, 1);
	thaw_workqueues();

	venus_test_wait(t);
	KUNIT_EXPECT_EQ(test, t->inits, 1);
	venus_test_expect_usable(t);
}

/* A reboot right after an error: the recovery must not start the firmware */
static void venus_test_shutdown(struct kunit *test)
{
	struct venus_test *t = test->priv;

	venus_event_notify(&t->core, EVT_SYS_ERROR);
	KUNIT_ASSERT_TRUE(test, delayed_work_pending(&t->core.work));
	venus_core_shutdown(to_platform_device(t->core.dev));
	msleep(100);
	KUNIT_EXPECT_EQ(test, t->inits, 0);
}

/* The driver of the encoder, or of the decoder, is not loaded */
static void venus_test_one_codec(struct kunit *test)
{
	struct venus_test *t = test->priv;
	struct device *dec = t->core.dev_dec, *enc = t->core.dev_enc;
	unsigned int i;

	for (i = 0; i < 2; i++) {
		t->core.dev_dec = i ? NULL : dec;
		t->core.dev_enc = i ? enc : NULL;
		t->inits = 0;
		venus_event_notify(&t->core, EVT_SYS_ERROR);
		if (!i)
			pm_runtime_put_sync(t->core.dev);
		venus_test_wait(t);
		KUNIT_EXPECT_EQ(test, t->inits, 1);
		venus_test_expect_usable(t);
	}

	t->core.dev_dec = dec;
	t->core.dev_enc = enc;
}

/*
 * A codec device that waits for its autosuspend keeps the core, its parent, on.
 * A restart of the firmware needs a core that was off.
 */
static void venus_test_autosuspend(struct kunit *test)
{
	struct venus_test *t = test->priv;
	struct device *codec[] = { t->core.dev_dec, t->core.dev_enc };
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(codec); i++) {
		pm_runtime_set_autosuspend_delay(codec[i], 60000);
		pm_runtime_use_autosuspend(codec[i]);
		KUNIT_ASSERT_EQ(test, pm_runtime_resume_and_get(codec[i]), 0);
		pm_runtime_put_autosuspend(codec[i]);
	}
	pm_runtime_put_sync(t->core.dev);
	KUNIT_ASSERT_EQ(test, t->power, 1);
	KUNIT_ASSERT_EQ(test, t->power_ons, 1);

	venus_event_notify(&t->core, EVT_SYS_ERROR);
	venus_test_wait(t);
	KUNIT_EXPECT_EQ(test, t->inits, 1);
	KUNIT_EXPECT_EQ(test, t->power_ons, 2);
	venus_test_expect_usable(t);

	for (i = 0; i < ARRAY_SIZE(codec); i++)
		pm_runtime_dont_use_autosuspend(codec[i]);
}

static struct kunit_case venus_test_cases[] = {
	KUNIT_CASE(venus_test_hang),
	KUNIT_CASE(venus_test_suspend_after_error),
	KUNIT_CASE(venus_test_sleep_busy),
	KUNIT_CASE_SLOW(venus_test_hang_always),
	KUNIT_CASE_SLOW(venus_test_crash_in_recovery),
	KUNIT_CASE_SLOW(venus_test_crash_always),
	KUNIT_CASE_SLOW(venus_test_crash_always_late),
	KUNIT_CASE(venus_test_resume_fails),
	KUNIT_CASE(venus_test_power_fails),
	KUNIT_CASE(venus_test_dead_at_resume),
	KUNIT_CASE_SLOW(venus_test_freeze),
	KUNIT_CASE(venus_test_shutdown),
	KUNIT_CASE(venus_test_one_codec),
	KUNIT_CASE(venus_test_autosuspend),
	{}
};

static struct kunit_suite venus_test_suite = {
	.name = "venus-core",
	.init = venus_test_init,
	.exit = venus_test_exit,
	.test_cases = venus_test_cases,
};

kunit_test_suite(venus_test_suite);
