// SPDX-License-Identifier: GPL-2.0-only
/*
 *  GPIO driven matrix keyboard driver
 *
 *  Copyright (c) 2008 Marek Vasut <marek.vasut@gmail.com>
 *
 *  Based on corgikbd.c
 */

#include <linux/types.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/platform_device.h>
#include <linux/input.h>
#include <linux/irq.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/input/matrix_keypad.h>
#include <linux/slab.h>
#include <linux/of.h>

struct matrix_keypad {
	struct input_dev *input_dev;
	unsigned int row_shift;

	unsigned int col_scan_delay_us;
	unsigned int all_cols_on_delay_us;
	/* key debounce interval in milli-second */
	unsigned int debounce_ms;
	unsigned int poll_interval_ms;
	bool drive_inactive_cols;
	bool confirm_scan;

	struct gpio_desc *row_gpios[MATRIX_MAX_ROWS];
	unsigned int num_row_gpios;

	struct gpio_desc *col_gpios[MATRIX_MAX_COLS];
	unsigned int num_col_gpios;

	unsigned int row_irqs[MATRIX_MAX_ROWS];
	DECLARE_BITMAP(wakeup_enabled_irqs, MATRIX_MAX_ROWS);

	uint32_t last_key_state[MATRIX_MAX_COLS];
	struct delayed_work work;
	struct mutex lock;
	bool scan_pending;
	bool stopped;
	bool resume_running;
	bool wake_armed;
};

/*
 * NOTE: If drive_inactive_cols is false, then the GPIO has to be put into
 * HiZ when de-activated to cause minmal side effect when scanning other
 * columns. In that case it is configured here to be input, otherwise it is
 * driven with the inactive value.
 */
static void __activate_col(struct matrix_keypad *keypad, int col, bool on)
{
	if (on) {
		gpiod_direction_output(keypad->col_gpios[col], 1);
	} else {
		gpiod_set_value_cansleep(keypad->col_gpios[col], 0);
		if (!keypad->drive_inactive_cols)
			gpiod_direction_input(keypad->col_gpios[col]);
	}
}

static void activate_col(struct matrix_keypad *keypad, int col, bool on)
{
	__activate_col(keypad, col, on);

	if (on && keypad->col_scan_delay_us)
		fsleep(keypad->col_scan_delay_us);
}

static void activate_all_cols(struct matrix_keypad *keypad, bool on)
{
	int col;

	for (col = 0; col < keypad->num_col_gpios; col++)
		__activate_col(keypad, col, on);

	if (on && keypad->all_cols_on_delay_us)
		fsleep(keypad->all_cols_on_delay_us);
}

static bool row_asserted(struct matrix_keypad *keypad, int row)
{
	return gpiod_get_value_cansleep(keypad->row_gpios[row]);
}

static void enable_row_irqs(struct matrix_keypad *keypad)
{
	int i;

	for (i = 0; i < keypad->num_row_gpios; i++)
		enable_irq(keypad->row_irqs[i]);
}

static void disable_row_irqs(struct matrix_keypad *keypad)
{
	int i;

	for (i = 0; i < keypad->num_row_gpios; i++)
		disable_irq_nosync(keypad->row_irqs[i]);
}

static uint32_t read_row_state(struct matrix_keypad *keypad)
{
	int row;
	u32 row_state = 0;

	for (row = 0; row < keypad->num_row_gpios; row++)
		row_state |= row_asserted(keypad, row) ? BIT(row) : 0;
	return row_state;
}

/* Read the whole matrix into state[] (one word per column) without reporting. */
static void matrix_keypad_read_state(struct matrix_keypad *keypad,
				     u32 *state)
{
	int col;

	/* de-activate all columns for scanning */
	activate_all_cols(keypad, false);

	memset(state, 0, sizeof(u32) * MATRIX_MAX_COLS);

	/* assert each column and read the row status out */
	for (col = 0; col < keypad->num_col_gpios; col++) {

		activate_col(keypad, col, true);

		state[col] = read_row_state(keypad);

		activate_col(keypad, col, false);
	}
}

/* Report the difference between new_state[] and the last reported state. */
static void matrix_keypad_report_state(struct matrix_keypad *keypad,
				       const u32 *new_state)
{
	struct input_dev *input_dev = keypad->input_dev;
	const unsigned short *keycodes = input_dev->keycode;
	int row, col, code;

	for (col = 0; col < keypad->num_col_gpios; col++) {
		u32 bits_changed;

		bits_changed = keypad->last_key_state[col] ^ new_state[col];
		if (bits_changed == 0)
			continue;

		for (row = 0; row < keypad->num_row_gpios; row++) {
			if (!(bits_changed & BIT(row)))
				continue;

			code = MATRIX_SCAN_CODE(row, col, keypad->row_shift);
			input_event(input_dev, EV_MSC, MSC_SCAN, code);
			input_report_key(input_dev,
					 keycodes[code],
					 new_state[col] & (1 << row));
		}
	}
	input_sync(input_dev);

	memcpy(keypad->last_key_state, new_state,
	       sizeof(u32) * MATRIX_MAX_COLS);
}

/*
 * This gets the keys from keyboard and reports it to input subsystem
 */
static void matrix_keypad_scan_matrix(struct matrix_keypad *keypad)
{
	u32 new_state[MATRIX_MAX_COLS];

	matrix_keypad_read_state(keypad, new_state);
	matrix_keypad_report_state(keypad, new_state);

	activate_all_cols(keypad, true);
}

/* Polling-mode scan, driven by the input core's polling timer. */
static void matrix_keypad_poll(struct input_dev *input_dev)
{
	struct matrix_keypad *keypad = input_get_drvdata(input_dev);

	matrix_keypad_scan_matrix(keypad);
}

/*
 * The interrupt path scans once per edge, so a key that a scan of a bouncing
 * matrix reports by mistake stays reported until the next edge. Where that
 * happens, only trust a scan that a second one confirms.
 */
static bool matrix_keypad_settled(struct matrix_keypad *keypad,
				  const u32 *state)
{
	u32 confirm[MATRIX_MAX_COLS];

	if (!keypad->confirm_scan)
		return true;

	matrix_keypad_read_state(keypad, confirm);

	return !memcmp(state, confirm, sizeof(confirm));
}

/* Interrupt-mode scan, run from the debounce work after a row IRQ. */
static void matrix_keypad_scan(struct work_struct *work)
{
	struct matrix_keypad *keypad =
		container_of(work, struct matrix_keypad, work.work);
	u32 state[MATRIX_MAX_COLS];
	u32 init_row_state, new_row_state;

	/* read initial row state to detect changes between scan */
	init_row_state = read_row_state(keypad);

	matrix_keypad_read_state(keypad, state);
	if (!matrix_keypad_settled(keypad, state)) {
		/* Rescan later, without reporting or enabling the row IRQs. */
		activate_all_cols(keypad, true);
		scoped_guard(mutex, &keypad->lock) {
			if (likely(!keypad->stopped)) {
				schedule_delayed_work(&keypad->work,
					msecs_to_jiffies(keypad->debounce_ms));
				return;
			}
		}
		/* Balance the disabled rows before stop disables them again. */
		goto out_enable_irqs;
	}

	matrix_keypad_report_state(keypad, state);
	activate_all_cols(keypad, true);

out_enable_irqs:
	/* Enable IRQs again */
	scoped_guard(mutex, &keypad->lock) {
		keypad->scan_pending = false;
		enable_row_irqs(keypad);
	}

	/* read new row state and detect if value has changed */
	new_row_state = read_row_state(keypad);
	if (init_row_state != new_row_state) {
		guard(mutex)(&keypad->lock);
		if (unlikely(keypad->scan_pending || keypad->stopped))
			return;
		disable_row_irqs(keypad);
		keypad->scan_pending = true;
		schedule_delayed_work(&keypad->work,
				      msecs_to_jiffies(keypad->debounce_ms));
	}
}

static irqreturn_t matrix_keypad_interrupt(int irq, void *id)
{
	struct matrix_keypad *keypad = id;

	guard(mutex)(&keypad->lock);

	if (keypad->wake_armed)
		pm_wakeup_hard_event(keypad->input_dev->dev.parent);

	/*
	 * See if another IRQ beaten us to it and scheduled the
	 * scan already. In that case we should not try to
	 * disable IRQs again.
	 */
	if (unlikely(keypad->scan_pending || keypad->stopped))
		goto out;

	disable_row_irqs(keypad);
	keypad->scan_pending = true;
	schedule_delayed_work(&keypad->work,
			      msecs_to_jiffies(keypad->debounce_ms));

out:
	return IRQ_HANDLED;
}

static int matrix_keypad_start(struct input_dev *dev)
{
	struct matrix_keypad *keypad = input_get_drvdata(dev);

	scoped_guard(mutex, &keypad->lock) {
		keypad->stopped = false;
	}

	/*
	 * Schedule an immediate key scan to capture current key state;
	 * columns will be activated and IRQs be enabled after the scan.
	 */
	schedule_delayed_work(&keypad->work, 0);

	return 0;
}

static void matrix_keypad_stop(struct input_dev *dev)
{
	struct matrix_keypad *keypad = input_get_drvdata(dev);

	scoped_guard(mutex, &keypad->lock) {
		keypad->stopped = true;
	}

	flush_delayed_work(&keypad->work);
	/*
	 * matrix_keypad_scan() will leave IRQs enabled;
	 * we should disable them now.
	 */
	disable_row_irqs(keypad);
}

static int matrix_keypad_disable_wakeup(struct matrix_keypad *keypad)
{
	int i, ret, error = 0;

	for_each_set_bit(i, keypad->wakeup_enabled_irqs,
			 keypad->num_row_gpios) {
		ret = disable_irq_wake(keypad->row_irqs[i]);
		if (ret) {
			error = ret;
			continue;
		}
		__clear_bit(i, keypad->wakeup_enabled_irqs);
	}
	return error;
}

static void matrix_keypad_cancel_work(void *data)
{
	struct matrix_keypad *keypad = data;
	int ret;

	scoped_guard(mutex, &keypad->lock) {
		keypad->stopped = true;
	}
	cancel_delayed_work_sync(&keypad->work);

	/* free_irq() does not release consumer wake references. */
	ret = matrix_keypad_disable_wakeup(keypad);
	if (ret)
		dev_err(keypad->input_dev->dev.parent,
			"Failed to release wake IRQs: %d\n", ret);
}

static int matrix_keypad_enable_wakeup(struct matrix_keypad *keypad)
{
	int i, ret;

	for_each_clear_bit(i, keypad->wakeup_enabled_irqs,
			   keypad->num_row_gpios) {
		ret = enable_irq_wake(keypad->row_irqs[i]);
		if (ret)
			return ret;
		__set_bit(i, keypad->wakeup_enabled_irqs);
	}
	return 0;
}

static int matrix_keypad_suspend(struct device *dev)
{
	struct matrix_keypad *keypad = dev_get_drvdata(dev);
	int ret, unwind;

	/* Polling mode is driven by the freezable input-core timer. */
	if (keypad->poll_interval_ms)
		return 0;

	guard(mutex)(&keypad->input_dev->mutex);

	/* Arm before stopping scans so a transition cannot silently lose wake. */
	if (device_may_wakeup(dev)) {
		scoped_guard(mutex, &keypad->lock)
			keypad->wake_armed = true;

		ret = matrix_keypad_enable_wakeup(keypad);
		if (ret) {
			unwind = matrix_keypad_disable_wakeup(keypad);
			if (unwind)
				dev_err(dev, "Failed to unwind wake IRQs: %d\n", unwind);
			scoped_guard(mutex, &keypad->lock)
				keypad->wake_armed = false;
			return ret;
		}
	}

	scoped_guard(mutex, &keypad->lock)
		keypad->resume_running = !keypad->stopped;
	if (keypad->resume_running)
		matrix_keypad_stop(keypad->input_dev);

	/*
	 * Scans leave all columns active; a closed device has the same idle
	 * configuration from GPIO setup. Do not scan (and acknowledge expander
	 * inputs) again. A held key must also abort this suspend attempt.
	 */
	if (device_may_wakeup(dev) && read_row_state(keypad))
		pm_wakeup_hard_event(dev);

	return 0;
}

static int matrix_keypad_resume(struct device *dev)
{
	struct matrix_keypad *keypad = dev_get_drvdata(dev);
	int ret;

	if (keypad->poll_interval_ms)
		return 0;

	guard(mutex)(&keypad->input_dev->mutex);

	/* Use recorded successful arms even if wake policy has changed. */
	ret = matrix_keypad_disable_wakeup(keypad);
	scoped_guard(mutex, &keypad->lock)
		keypad->wake_armed = false;

	if (keypad->resume_running)
		matrix_keypad_start(keypad->input_dev);

	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(matrix_keypad_pm_ops,
				matrix_keypad_suspend, matrix_keypad_resume);

static int matrix_keypad_init_gpio(struct platform_device *pdev,
				   struct matrix_keypad *keypad)
{
	bool active_low;
	int nrow, ncol;
	int err;
	int i;

	nrow = gpiod_count(&pdev->dev, "row");
	ncol = gpiod_count(&pdev->dev, "col");
	if (nrow < 0 || ncol < 0) {
		dev_err(&pdev->dev, "missing row or column GPIOs\n");
		return -EINVAL;
	}

	if (nrow > MATRIX_MAX_ROWS || ncol > MATRIX_MAX_COLS) {
		dev_err(&pdev->dev, "too many row or column GPIOs\n");
		return -EINVAL;
	}

	keypad->num_row_gpios = nrow;
	keypad->num_col_gpios = ncol;

	active_low = device_property_read_bool(&pdev->dev, "gpio-activelow");

	/* initialize strobe lines as outputs, activated */
	for (i = 0; i < keypad->num_col_gpios; i++) {
		keypad->col_gpios[i] = devm_gpiod_get_index(&pdev->dev, "col",
							    i, GPIOD_ASIS);
		err = PTR_ERR_OR_ZERO(keypad->col_gpios[i]);
		if (err) {
			dev_err(&pdev->dev,
				"failed to request GPIO for COL%d: %d\n",
				i, err);
			return err;
		}

		gpiod_set_consumer_name(keypad->col_gpios[i], "matrix_kbd_col");

		if (active_low ^ gpiod_is_active_low(keypad->col_gpios[i]))
			gpiod_toggle_active_low(keypad->col_gpios[i]);

		gpiod_direction_output(keypad->col_gpios[i], 1);
	}

	for (i = 0; i < keypad->num_row_gpios; i++) {
		keypad->row_gpios[i] = devm_gpiod_get_index(&pdev->dev, "row",
							    i, GPIOD_IN);
		err = PTR_ERR_OR_ZERO(keypad->row_gpios[i]);
		if (err) {
			dev_err(&pdev->dev,
				"failed to request GPIO for ROW%d: %d\n",
				i, err);
			return err;
		}

		gpiod_set_consumer_name(keypad->row_gpios[i], "matrix_kbd_row");

		if (active_low ^ gpiod_is_active_low(keypad->row_gpios[i]))
			gpiod_toggle_active_low(keypad->row_gpios[i]);
	}

	return 0;
}

static int matrix_keypad_setup_interrupts(struct platform_device *pdev,
					  struct matrix_keypad *keypad)
{
	int err;
	int irq;
	int i;

	for (i = 0; i < keypad->num_row_gpios; i++) {
		irq = gpiod_to_irq(keypad->row_gpios[i]);
		if (irq < 0) {
			err = irq;
			dev_err(&pdev->dev,
				"Unable to convert GPIO line %i to irq: %d\n",
				i, err);
			return err;
		}

		err = devm_request_threaded_irq(&pdev->dev, irq, NULL,
						matrix_keypad_interrupt,
						IRQF_ONESHOT | IRQF_TRIGGER_RISING |
						IRQF_TRIGGER_FALLING,
						"matrix-keypad", keypad);
		if (err < 0) {
			dev_err(&pdev->dev,
				"Unable to acquire interrupt for row %i: %d\n",
				i, err);
			return err;
		}

		keypad->row_irqs[i] = irq;
	}

	/* initialized as disabled - enabled by input->open */
	disable_row_irqs(keypad);

	return 0;
}

static int matrix_keypad_probe(struct platform_device *pdev)
{
	struct matrix_keypad *keypad;
	struct input_dev *input_dev;
	bool wakeup;
	int err;

	keypad = devm_kzalloc_obj(&pdev->dev, *keypad);
	if (!keypad)
		return -ENOMEM;

	input_dev = devm_input_allocate_device(&pdev->dev);
	if (!input_dev)
		return -ENOMEM;

	keypad->input_dev = input_dev;
	keypad->stopped = true;
	INIT_DELAYED_WORK(&keypad->work, matrix_keypad_scan);
	mutex_init(&keypad->lock);

	keypad->drive_inactive_cols =
		device_property_read_bool(&pdev->dev, "drive-inactive-cols");
	keypad->confirm_scan =
		device_property_read_bool(&pdev->dev, "confirm-scan");
	device_property_read_u32(&pdev->dev, "debounce-delay-ms",
				 &keypad->debounce_ms);
	device_property_read_u32(&pdev->dev, "col-scan-delay-us",
				 &keypad->col_scan_delay_us);
	device_property_read_u32(&pdev->dev, "all-cols-on-delay-us",
				 &keypad->all_cols_on_delay_us);
	device_property_read_u32(&pdev->dev, "poll-interval",
				 &keypad->poll_interval_ms);

	err = matrix_keypad_init_gpio(pdev, keypad);
	if (err)
		return err;

	keypad->row_shift = get_count_order(keypad->num_col_gpios);

	input_dev->name		= pdev->name;
	input_dev->id.bustype	= BUS_HOST;

	if (keypad->poll_interval_ms) {
		err = input_setup_polling(input_dev, matrix_keypad_poll);
		if (err)
			return err;
		input_set_poll_interval(input_dev, keypad->poll_interval_ms);
	} else {
		input_dev->open	 = matrix_keypad_start;
		input_dev->close = matrix_keypad_stop;

		err = matrix_keypad_setup_interrupts(pdev, keypad);
		if (err)
			return err;
	}

	err = matrix_keypad_build_keymap(NULL, NULL,
					 keypad->num_row_gpios,
					 keypad->num_col_gpios,
					 NULL, input_dev);
	if (err) {
		dev_err(&pdev->dev, "failed to build keymap\n");
		return err;
	}

	if (!device_property_read_bool(&pdev->dev, "linux,no-autorepeat"))
		__set_bit(EV_REP, input_dev->evbit);

	input_set_capability(input_dev, EV_MSC, MSC_SCAN);
	input_set_drvdata(input_dev, keypad);

	err = devm_add_action_or_reset(&pdev->dev, matrix_keypad_cancel_work,
				       keypad);
	if (err)
		return err;

	err = input_register_device(keypad->input_dev);
	if (err)
		return err;

	wakeup = device_property_read_bool(&pdev->dev, "wakeup-source") ||
		 /* legacy */
		 device_property_read_bool(&pdev->dev, "linux,wakeup");
	if (wakeup && keypad->poll_interval_ms) {
		dev_warn(&pdev->dev, "polling mode cannot wake the system\n");
		wakeup = false;
	}
	device_init_wakeup(&pdev->dev, wakeup);

	platform_set_drvdata(pdev, keypad);

	if (keypad->poll_interval_ms)
		dev_info(&pdev->dev, "polling mode, interval %u ms\n",
			 keypad->poll_interval_ms);

	return 0;
}

#ifdef CONFIG_OF
static const struct of_device_id matrix_keypad_dt_match[] = {
	{ .compatible = "gpio-matrix-keypad" },
	{ }
};
MODULE_DEVICE_TABLE(of, matrix_keypad_dt_match);
#endif

static struct platform_driver matrix_keypad_driver = {
	.probe		= matrix_keypad_probe,
	.driver		= {
		.name	= "matrix-keypad",
		.pm	= pm_sleep_ptr(&matrix_keypad_pm_ops),
		.of_match_table = of_match_ptr(matrix_keypad_dt_match),
	},
};
module_platform_driver(matrix_keypad_driver);

MODULE_AUTHOR("Marek Vasut <marek.vasut@gmail.com>");
MODULE_DESCRIPTION("GPIO Driven Matrix Keypad Driver");
MODULE_LICENSE("GPL v2");
MODULE_ALIAS("platform:matrix-keypad");
