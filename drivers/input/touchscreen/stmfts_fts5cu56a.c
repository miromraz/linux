// SPDX-License-Identifier: GPL-2.0
// STMicroelectronics FTS5CU56A touchscreen device driver
//
// Copyright (c) 2017 Samsung Electronics Co., Ltd.
// Copyright (c) 2017 Andi Shyti <andi@etezian.org>

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/irq.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regulator/consumer.h>

#define STMFTS_MAX_FINGERS		10
#define STMFTS_DEV_NAME			"stmfts"

#define FTS_READ_DEVICE_ID		0x22
#define FTS_READ_FW_VERSION		0x24
#define FTS_CMD_FORCE_CALIBRATION	0x13
#define FTS_CMD_SET_EAR_DETECT		0x41

#define FTS_READ_ONE_EVENT		0x60
#define FTS_READ_ALL_EVENT		0x61
#define FTS_CMD_CLEAR_ALL_EVENT		0x62

#define FTS_EVENT_SIZE			16
#define FTS_FIFO_MAX			31

/* event id (bits 1:0 of the first event byte) */
#define FTS_COORDINATE_EVENT		0
#define FTS_STATUS_EVENT		1
#define FTS_EVENT_STATUSTYPE_VENDORINFO	7
#define FTS_STATUS_EAR_DETECT		0x6a

/* coordinate event touch action (bits 7:6 of the first event byte) */
#define FTS_COORDINATE_ACTION_NONE	0
#define FTS_COORDINATE_ACTION_PRESS	1
#define FTS_COORDINATE_ACTION_MOVE	2
#define FTS_COORDINATE_ACTION_RELEASE	3

/* touch type classification */
#define FTS_EVENT_TOUCHTYPE_NORMAL	0
#define FTS_EVENT_TOUCHTYPE_GLOVE	3
#define FTS_EVENT_TOUCHTYPE_PALM	5
#define FTS_EVENT_TOUCHTYPE_WET		6

enum stmfts_regulators {
	STMFTS_REGULATOR_VDD,
	STMFTS_REGULATOR_AVDD,
};

struct stmfts_data {
	struct i2c_client *client;
	struct input_dev *input;
	struct mutex mutex;	/* serializes access to the device */

	struct regulator_bulk_data regulators[2];

	u16 chip_id;
	u8 chip_ver;
	u16 fw_ver;
	u8 config_id;
	u8 config_ver;

	u8 prev_action[STMFTS_MAX_FINGERS];
	int touch_count;

	struct input_dev *prox;	/* firmware ear detection, SW_FRONT_PROXIMITY */
	bool prox_open;
};

/*
 * Ear-detect mode written with FTS_CMD_SET_EAR_DETECT while the proximity
 * device is open. The vendor driver accepts 0-3 and LineageOS forces 3 in
 * active mode; the meaning of 1 and 2 is undocumented.
 */
static unsigned int ear_detect_mode = 3;
module_param(ear_detect_mode, uint, 0644);
MODULE_PARM_DESC(ear_detect_mode, "FTS_CMD_SET_EAR_DETECT value while proximity is in use (1-3)");

static int stmfts_set_ear_detect(struct stmfts_data *sdata, bool on)
{
	u8 cmd[2] = { FTS_CMD_SET_EAR_DETECT, on ? ear_detect_mode : 0 };
	int err;

	err = i2c_master_send(sdata->client, cmd, sizeof(cmd));
	return err < 0 ? err : 0;
}

static void stmfts_report_status(struct stmfts_data *sdata, const u8 *event)
{
	u8 stype = (event[0] >> 2) & 0x0f;

	if (stype != FTS_EVENT_STATUSTYPE_VENDORINFO ||
	    event[1] != FTS_STATUS_EAR_DETECT || !sdata->prox_open)
		return;

	dev_dbg(&sdata->client->dev, "ear detect %u, touches %d\n",
		event[2], sdata->touch_count);

	/*
	 * Like the vendor driver, trust the value only while nothing touches
	 * the screen: a finger near the sensor area also reads as "near".
	 * 0 and 5 mean far (LineageOS 56114f2a08be maps exactly these two).
	 */
	if (sdata->touch_count)
		return;

	input_report_switch(sdata->prox, SW_FRONT_PROXIMITY,
			    event[2] != 0 && event[2] != 5);
	input_sync(sdata->prox);
}

static void stmfts_report_events(struct stmfts_data *sdata)
{
	u8 data[FTS_FIFO_MAX * FTS_EVENT_SIZE] = {0};
	int left_event_count;
	int event_num = 0;

	i2c_smbus_read_i2c_block_data(sdata->client, FTS_READ_ONE_EVENT,
				      FTS_EVENT_SIZE, data);
	left_event_count = data[7] & 0x1f;

	if (left_event_count >= FTS_FIFO_MAX)
		left_event_count = FTS_FIFO_MAX - 1;

	if (left_event_count > 0)
		i2c_smbus_read_i2c_block_data(sdata->client, FTS_READ_ALL_EVENT,
					      FTS_EVENT_SIZE * left_event_count,
					      &data[FTS_EVENT_SIZE]);

	do {
		u8 *event = &data[event_num * FTS_EVENT_SIZE];
		u8 touch_id, action, prev_action, ttype;
		u16 x, y;

		if ((event[0] & 0x3) == FTS_STATUS_EVENT) {
			stmfts_report_status(sdata, event);
			goto next;
		}

		if ((event[0] & 0x3) != FTS_COORDINATE_EVENT)
			goto next;

		touch_id = (event[0] >> 2) & 0x0f;
		if (touch_id >= STMFTS_MAX_FINGERS)
			goto next;

		action = (event[0] >> 6) & 0x3;
		prev_action = sdata->prev_action[touch_id];
		sdata->prev_action[touch_id] = action;

		x = (event[1] << 4) | (event[3] >> 4);
		y = (event[2] << 4) | (event[3] & 0x0f);
		ttype = ((event[6] >> 6) & 0x3) << 2 | ((event[7] >> 6) & 0x3);

		if (ttype != FTS_EVENT_TOUCHTYPE_NORMAL &&
		    ttype != FTS_EVENT_TOUCHTYPE_PALM &&
		    ttype != FTS_EVENT_TOUCHTYPE_WET &&
		    ttype != FTS_EVENT_TOUCHTYPE_GLOVE)
			goto next;

		switch (action) {
		case FTS_COORDINATE_ACTION_RELEASE:
			input_mt_slot(sdata->input, touch_id);
			input_mt_report_slot_state(sdata->input,
						   MT_TOOL_FINGER, false);

			if (sdata->touch_count > 0)
				sdata->touch_count--;
			if (sdata->touch_count == 0) {
				input_report_key(sdata->input, BTN_TOUCH, 0);
				input_report_key(sdata->input,
						 BTN_TOOL_FINGER, 0);
			}

			sdata->prev_action[touch_id] =
				FTS_COORDINATE_ACTION_NONE;
			break;

		case FTS_COORDINATE_ACTION_PRESS:
			sdata->touch_count++;
			input_mt_slot(sdata->input, touch_id);
			input_mt_report_slot_state(sdata->input,
						   MT_TOOL_FINGER, true);
			input_report_key(sdata->input, BTN_TOUCH, 1);
			input_report_key(sdata->input, BTN_TOOL_FINGER, 1);
			input_report_abs(sdata->input, ABS_MT_POSITION_X, x);
			input_report_abs(sdata->input, ABS_MT_POSITION_Y, y);
			input_report_abs(sdata->input, ABS_MT_TOUCH_MAJOR,
					 event[4]);
			input_report_abs(sdata->input, ABS_MT_TOUCH_MINOR,
					 event[5]);
			break;

		case FTS_COORDINATE_ACTION_MOVE:
			if (sdata->touch_count == 0 ||
			    prev_action == FTS_COORDINATE_ACTION_NONE)
				goto next;

			input_mt_slot(sdata->input, touch_id);
			input_mt_report_slot_state(sdata->input,
						   MT_TOOL_FINGER, true);
			input_report_key(sdata->input, BTN_TOUCH, 1);
			input_report_key(sdata->input, BTN_TOOL_FINGER, 1);
			input_report_abs(sdata->input, ABS_MT_POSITION_X, x);
			input_report_abs(sdata->input, ABS_MT_POSITION_Y, y);
			input_report_abs(sdata->input, ABS_MT_TOUCH_MAJOR,
					 event[4]);
			input_report_abs(sdata->input, ABS_MT_TOUCH_MINOR,
					 event[5]);
			break;

		default:
			break;
		}

next:
		event_num++;
		left_event_count--;
	} while (left_event_count >= 0);

	input_sync(sdata->input);
}

static irqreturn_t stmfts_irq_handler(int irq, void *dev)
{
	struct stmfts_data *sdata = dev;

	guard(mutex)(&sdata->mutex);

	stmfts_report_events(sdata);

	return IRQ_HANDLED;
}

static ssize_t chip_id_show(struct device *dev,
			    struct device_attribute *attr, char *buf)
{
	struct stmfts_data *sdata = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%#x\n", sdata->chip_id);
}

static ssize_t chip_version_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct stmfts_data *sdata = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", sdata->chip_ver);
}

static ssize_t fw_ver_show(struct device *dev,
			   struct device_attribute *attr, char *buf)
{
	struct stmfts_data *sdata = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", sdata->fw_ver);
}

static ssize_t config_id_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct stmfts_data *sdata = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%#x\n", sdata->config_id);
}

static ssize_t config_version_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct stmfts_data *sdata = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", sdata->config_ver);
}

static DEVICE_ATTR_RO(chip_id);
static DEVICE_ATTR_RO(chip_version);
static DEVICE_ATTR_RO(fw_ver);
static DEVICE_ATTR_RO(config_id);
static DEVICE_ATTR_RO(config_version);

static struct attribute *stmfts_sysfs_attrs[] = {
	&dev_attr_chip_id.attr,
	&dev_attr_chip_version.attr,
	&dev_attr_fw_ver.attr,
	&dev_attr_config_id.attr,
	&dev_attr_config_version.attr,
	NULL
};
ATTRIBUTE_GROUPS(stmfts_sysfs);

static int stmfts_power_on(struct stmfts_data *sdata)
{
	int err;
	u8 reg[8];
	u8 reset_cmds[6] = { 0xfa, 0x20, 0x00, 0x00, 0x24, 0x81 };
	/* FTS_TOUCHTYPE_BIT_TOUCH | FTS_TOUCHTYPE_BIT_PALM | FTS_TOUCHTYPE_BIT_WET */
	u8 touch_cmds[3] = { 0x39, 0x61, 0x00 };
	u8 cal_cmds[1] = { FTS_CMD_FORCE_CALIBRATION };
	u8 event_clr_cmds[1] = { FTS_CMD_CLEAR_ALL_EVENT };
	u8 en_scan_cmds[3] = { 0xa0, 0x00, 0x01 };

	err = regulator_bulk_enable(ARRAY_SIZE(sdata->regulators),
				    sdata->regulators);
	if (err)
		return err;

	/*
	 * The datasheet does not specify the power on time, but considering
	 * that the reset time is < 10ms, sleep 500ms to be sure the
	 * controller has finished its boot sequence.
	 */
	msleep(500);

	err = i2c_smbus_read_i2c_block_data(sdata->client, FTS_READ_FW_VERSION,
					    sizeof(reg), reg);
	if (err < 0)
		return err;
	if (err != sizeof(reg))
		return -EIO;

	sdata->fw_ver = (reg[0] << 8) + reg[1];
	sdata->config_id = 0;
	sdata->config_ver = (reg[2] << 8) + reg[3];

	err = i2c_smbus_read_i2c_block_data(sdata->client, FTS_READ_DEVICE_ID,
					    sizeof(reg), reg);
	if (err < 0)
		return err;
	if (err != sizeof(reg))
		return -EIO;

	sdata->chip_id = (reg[2] << 8) + reg[3];
	sdata->chip_ver = reg[4];

	err = i2c_master_send(sdata->client, reset_cmds, sizeof(reset_cmds));
	if (err < 0)
		return err;

	msleep(20);

	enable_irq(sdata->client->irq);

	err = i2c_master_send(sdata->client, touch_cmds, sizeof(touch_cmds));
	if (err < 0)
		return err;

	err = i2c_master_send(sdata->client, cal_cmds, sizeof(cal_cmds));
	if (err < 0)
		return err;

	err = i2c_master_send(sdata->client, event_clr_cmds,
			      sizeof(event_clr_cmds));
	if (err < 0)
		return err;

	err = i2c_master_send(sdata->client, en_scan_cmds,
			      sizeof(en_scan_cmds));
	if (err < 0)
		return err;

	/* the controller forgets ear detection across a power cycle */
	if (sdata->prox_open)
		return stmfts_set_ear_detect(sdata, true);

	return 0;
}

static int stmfts_prox_open(struct input_dev *dev)
{
	struct stmfts_data *sdata = input_get_drvdata(dev);
	int err;

	guard(mutex)(&sdata->mutex);

	err = stmfts_set_ear_detect(sdata, true);
	if (err)
		return err;

	sdata->prox_open = true;
	input_report_switch(dev, SW_FRONT_PROXIMITY, 0);
	input_sync(dev);

	return 0;
}

static void stmfts_prox_close(struct input_dev *dev)
{
	struct stmfts_data *sdata = input_get_drvdata(dev);
	int err;

	guard(mutex)(&sdata->mutex);

	sdata->prox_open = false;
	err = stmfts_set_ear_detect(sdata, false);
	if (err)
		dev_warn(&sdata->client->dev,
			 "failed to disable ear detection: %d\n", err);
}

static int stmfts_register_prox(struct stmfts_data *sdata)
{
	struct input_dev *prox;

	prox = devm_input_allocate_device(&sdata->client->dev);
	if (!prox)
		return -ENOMEM;

	prox->name = STMFTS_DEV_NAME " proximity";
	prox->id.bustype = BUS_I2C;
	prox->open = stmfts_prox_open;
	prox->close = stmfts_prox_close;
	input_set_capability(prox, EV_SW, SW_FRONT_PROXIMITY);
	input_set_drvdata(prox, sdata);
	sdata->prox = prox;

	return input_register_device(prox);
}

static void stmfts_power_off(void *data)
{
	struct stmfts_data *sdata = data;
	int err;
	u8 dis_scan_cmds[3] = { 0xa0, 0x00, 0x00 };

	err = i2c_master_send(sdata->client, dis_scan_cmds,
			      sizeof(dis_scan_cmds));
	if (err < 0)
		dev_warn(&sdata->client->dev,
			 "failed to disable touchscreen: %d\n", err);

	disable_irq(sdata->client->irq);
	regulator_bulk_disable(ARRAY_SIZE(sdata->regulators),
			       sdata->regulators);
}

static int stmfts_probe(struct i2c_client *client)
{
	int err;
	struct stmfts_data *sdata;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C |
				     I2C_FUNC_SMBUS_BYTE_DATA |
				     I2C_FUNC_SMBUS_I2C_BLOCK))
		return -ENODEV;

	sdata = devm_kzalloc(&client->dev, sizeof(*sdata), GFP_KERNEL);
	if (!sdata)
		return -ENOMEM;

	i2c_set_clientdata(client, sdata);

	sdata->client = client;
	mutex_init(&sdata->mutex);

	sdata->regulators[STMFTS_REGULATOR_VDD].supply = "vdd";
	sdata->regulators[STMFTS_REGULATOR_AVDD].supply = "avdd";
	err = devm_regulator_bulk_get(&client->dev,
				      ARRAY_SIZE(sdata->regulators),
				      sdata->regulators);
	if (err)
		return err;

	sdata->input = devm_input_allocate_device(&client->dev);
	if (!sdata->input)
		return -ENOMEM;

	sdata->input->name = STMFTS_DEV_NAME;
	sdata->input->id.bustype = BUS_I2C;

	input_set_capability(sdata->input, EV_ABS, ABS_MT_POSITION_X);
	input_set_capability(sdata->input, EV_ABS, ABS_MT_POSITION_Y);

	input_set_abs_params(sdata->input, ABS_MT_POSITION_X, 0, 4095, 0, 0);
	input_set_abs_params(sdata->input, ABS_MT_POSITION_Y, 0, 4095, 0, 0);
	input_set_abs_params(sdata->input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(sdata->input, ABS_MT_TOUCH_MINOR, 0, 255, 0, 0);

	err = input_mt_init_slots(sdata->input, STMFTS_MAX_FINGERS,
				  INPUT_MT_DIRECT);
	if (err)
		return err;

	input_set_drvdata(sdata->input, sdata);

	/*
	 * stmfts_power_on expects interrupt to be disabled, but
	 * at this point the device is still off and I do not trust
	 * the status of the irq line that can generate some spurious
	 * interrupts. To be on the safe side it's better to not enable
	 * the interrupts during their request.
	 */
	err = devm_request_threaded_irq(&client->dev, client->irq,
					NULL, stmfts_irq_handler,
					IRQF_ONESHOT | IRQF_TRIGGER_LOW |
					IRQF_NO_AUTOEN,
					"stmfts_irq", sdata);
	if (err)
		return err;

	err = stmfts_power_on(sdata);
	if (err)
		return err;

	err = devm_add_action_or_reset(&client->dev, stmfts_power_off, sdata);
	if (err)
		return err;

	err = input_register_device(sdata->input);
	if (err)
		return err;

	err = stmfts_register_prox(sdata);
	if (err)
		return err;

	device_enable_async_suspend(&client->dev);

	return 0;
}

static int stmfts_suspend(struct device *dev)
{
	struct stmfts_data *sdata = dev_get_drvdata(dev);

	if (input_device_enabled(sdata->input))
		stmfts_power_off(sdata);

	return 0;
}

static int stmfts_resume(struct device *dev)
{
	struct stmfts_data *sdata = dev_get_drvdata(dev);

	if (input_device_enabled(sdata->input))
		return stmfts_power_on(sdata);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(stmfts_pm_ops, stmfts_suspend, stmfts_resume);

static const struct of_device_id stmfts_of_match[] = {
	{ .compatible = "st,fts5cu56a", },
	{ }
};
MODULE_DEVICE_TABLE(of, stmfts_of_match);

static const struct i2c_device_id stmfts_id[] = {
	{ "fts5cu56a" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, stmfts_id);

static struct i2c_driver stmfts_driver = {
	.driver = {
		.name = STMFTS_DEV_NAME,
		.of_match_table = stmfts_of_match,
		.pm = pm_sleep_ptr(&stmfts_pm_ops),
		.dev_groups = stmfts_sysfs_groups,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = stmfts_probe,
	.id_table = stmfts_id,
};

module_i2c_driver(stmfts_driver);

MODULE_AUTHOR("Andi Shyti <andi.shyti@samsung.com>");
MODULE_DESCRIPTION("STMicroelectronics FTS5CU56A Touch Screen");
MODULE_LICENSE("GPL");
