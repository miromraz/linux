// SPDX-License-Identifier: GPL-2.0-only
/*
 * onsemi LC898123F40 optical image stabilisation controller
 *
 * The LC898123F40 runs its OIS servo from firmware held in its own flash and
 * reads the gyro over its own SPI port, so the host only switches
 * stabilisation on and off through a few 32-bit command registers.
 *
 * TEMPORARY: there is no V4L2 interface for an OIS controller yet. The driver
 * registers a stand-alone sub-device node with V4L2_CID_IMAGE_STABILIZATION
 * and powers the part while that node is open; it is not linked into the
 * camera's media graph.
 */

#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-subdev.h>

#define LC898123F40_REG_FW_VERSION	CCI_REG32(0x8000)
#define LC898123F40_REG_CAL_ID		CCI_REG32(0x8004)
#define LC898123F40_REG_OIS_ENABLE	CCI_REG32(0xf012)
#define LC898123F40_REG_SSC_ENABLE	CCI_REG32(0xf01c)
/* Shift of the lens while stabilising: X in bits 31-16, Y in 15-0, signed */
#define LC898123F40_REG_SHIFT		CCI_REG32(0xe00c)
#define LC898123F40_REG_STATUS		0xf100

/* Zero once the firmware has booted and after each command completes. */
#define LC898123F40_STATUS_BUSY_TIMEOUT_US	100000
#define LC898123F40_BOOT_TIMEOUT_US		500000

static const char *const lc898123f40_supply_names[] = {
	"vdd",
	"vio",
	"vana",
};

struct lc898123f40 {
	struct regulator_bulk_data supplies[ARRAY_SIZE(lc898123f40_supply_names)];
	struct v4l2_device v4l2_dev;
	struct v4l2_ctrl_handler ctrls;
	struct v4l2_ctrl *ois;
	struct v4l2_subdev sd;
	struct regmap *regmap;
	/* Protected by the control handler lock. */
	bool powered;
};

static inline struct lc898123f40 *sd_to_lc898123f40(struct v4l2_subdev *sd)
{
	return container_of(sd, struct lc898123f40, sd);
}

/*
 * Read the status word without logging: the part does not answer on the bus
 * for a while after its supplies come up.
 */
static int lc898123f40_read_status(struct lc898123f40 *lc898123f40, u32 *val)
{
	u8 buf[4];
	int ret;

	ret = regmap_bulk_read(lc898123f40->regmap, LC898123F40_REG_STATUS,
			       buf, sizeof(buf));
	if (ret)
		return ret;

	*val = get_unaligned_be32(buf);
	return 0;
}

static int lc898123f40_wait_idle(struct lc898123f40 *lc898123f40,
				 unsigned long sleep_us, u64 timeout_us)
{
	u32 status = 0;
	int ret, err;

	ret = read_poll_timeout(lc898123f40_read_status, err,
				!err && !status, sleep_us, timeout_us, false,
				lc898123f40, &status);
	if (ret)
		return err ? err : ret;

	return 0;
}

/* Each command waits for the previous one to complete first. */
static int lc898123f40_command(struct lc898123f40 *lc898123f40, u32 reg,
			       u32 val)
{
	int ret;

	ret = lc898123f40_wait_idle(lc898123f40, 1000,
				    LC898123F40_STATUS_BUSY_TIMEOUT_US);
	if (ret)
		return ret;

	return cci_write(lc898123f40->regmap, reg, val, NULL);
}

/*
 * At its zero point the lens needs no force, and one push then starts a 57 Hz
 * swing of about a pixel in the centring servo that does not end. Held 118
 * counts (0.8 pixel) beside it, the lens stays quiet.
 */
#define LC898123F40_REST_SHIFT		118

static int lc898123f40_set_ois(struct lc898123f40 *lc898123f40, bool enable)
{
	int ret;

	ret = lc898123f40_command(lc898123f40, LC898123F40_REG_OIS_ENABLE,
				  enable);
	if (!ret)
		ret = lc898123f40_command(lc898123f40,
					  LC898123F40_REG_SSC_ENABLE, enable);
	if (!ret && enable)
		ret = lc898123f40_command(lc898123f40, LC898123F40_REG_SHIFT,
					  LC898123F40_REST_SHIFT);

	/* The control keeps its old value: do not leave the part half on */
	if (ret && enable)
		lc898123f40_set_ois(lc898123f40, false);

	return ret;
}

static int lc898123f40_power_on(struct lc898123f40 *lc898123f40)
{
	int ret;

	ret = regulator_bulk_enable(ARRAY_SIZE(lc898123f40_supply_names),
				    lc898123f40->supplies);
	if (ret)
		return ret;

	ret = lc898123f40_wait_idle(lc898123f40, 5000,
				    LC898123F40_BOOT_TIMEOUT_US);
	if (ret) {
		regulator_bulk_disable(ARRAY_SIZE(lc898123f40_supply_names),
				       lc898123f40->supplies);
		return ret;
	}

	return 0;
}

static void lc898123f40_power_off(struct lc898123f40 *lc898123f40)
{
	regulator_bulk_disable(ARRAY_SIZE(lc898123f40_supply_names),
			       lc898123f40->supplies);
}

static int lc898123f40_runtime_suspend(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct lc898123f40 *lc898123f40 = sd_to_lc898123f40(sd);
	int ret;

	/*
	 * The supplies are shared with the sensor and the focus lens, so the
	 * part may stay powered: stop stabilising before letting go of them.
	 */
	v4l2_ctrl_lock(lc898123f40->ois);
	if (lc898123f40->powered && lc898123f40->ois->cur.val) {
		ret = lc898123f40_set_ois(lc898123f40, false);
		if (ret)
			dev_err(dev, "failed to disable OIS: %d\n", ret);
	}
	lc898123f40->powered = false;
	v4l2_ctrl_unlock(lc898123f40->ois);

	lc898123f40_power_off(lc898123f40);

	return 0;
}

static int lc898123f40_runtime_resume(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);
	struct lc898123f40 *lc898123f40 = sd_to_lc898123f40(sd);
	int ret;

	/*
	 * Failures here are returned as -EAGAIN: runtime PM would store any
	 * other error and refuse every later resume until the driver is
	 * rebound, while the next open of the node should simply retry.
	 */
	ret = lc898123f40_power_on(lc898123f40);
	if (ret) {
		dev_err(dev, "power on failed: %d\n", ret);
		return -EAGAIN;
	}

	v4l2_ctrl_lock(lc898123f40->ois);
	ret = lc898123f40_set_ois(lc898123f40, lc898123f40->ois->cur.val);
	lc898123f40->powered = !ret;
	v4l2_ctrl_unlock(lc898123f40->ois);

	if (ret) {
		dev_err(dev, "failed to set OIS: %d\n", ret);
		lc898123f40_power_off(lc898123f40);
		return -EAGAIN;
	}

	return 0;
}

static int lc898123f40_set_ctrl(struct v4l2_ctrl *ctrl)
{
	struct lc898123f40 *lc898123f40 = container_of(ctrl->handler,
						       struct lc898123f40,
						       ctrls);

	/* While the part is off, the value is applied at the next power up. */
	if (!lc898123f40->powered)
		return 0;

	if (ctrl->id == V4L2_CID_IMAGE_STABILIZATION)
		return lc898123f40_set_ois(lc898123f40, ctrl->val);

	return -EINVAL;
}

static const struct v4l2_ctrl_ops lc898123f40_ctrl_ops = {
	.s_ctrl = lc898123f40_set_ctrl,
};

static int lc898123f40_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	return pm_runtime_resume_and_get(sd->dev);
}

static int lc898123f40_close(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	pm_runtime_put_autosuspend(sd->dev);

	return 0;
}

static const struct v4l2_subdev_internal_ops lc898123f40_internal_ops = {
	.open = lc898123f40_open,
	.close = lc898123f40_close,
};

static const struct v4l2_subdev_core_ops lc898123f40_core_ops = {
	.log_status = v4l2_ctrl_subdev_log_status,
};

static const struct v4l2_subdev_ops lc898123f40_ops = {
	.core = &lc898123f40_core_ops,
};

static int lc898123f40_identify(struct lc898123f40 *lc898123f40)
{
	struct device *dev = lc898123f40->sd.dev;
	u64 version, cal_id;
	int ret = 0;

	cci_read(lc898123f40->regmap, LC898123F40_REG_FW_VERSION, &version,
		 &ret);
	cci_read(lc898123f40->regmap, LC898123F40_REG_CAL_ID, &cal_id, &ret);
	if (ret)
		return ret;

	/* An erased or never programmed part reads zero here. */
	if (!version)
		return dev_err_probe(dev, -ENODEV, "no firmware\n");

	dev_info(dev, "firmware %08llx, calibration %08llx\n", version, cal_id);

	return 0;
}

static int lc898123f40_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct lc898123f40 *lc898123f40;
	struct v4l2_ctrl_handler *hdl;
	unsigned int i;
	int ret;

	lc898123f40 = devm_kzalloc(dev, sizeof(*lc898123f40), GFP_KERNEL);
	if (!lc898123f40)
		return -ENOMEM;

	lc898123f40->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(lc898123f40->regmap))
		return dev_err_probe(dev, PTR_ERR(lc898123f40->regmap),
				     "failed to initialize CCI\n");

	v4l2_i2c_subdev_init(&lc898123f40->sd, client, &lc898123f40_ops);
	lc898123f40->sd.internal_ops = &lc898123f40_internal_ops;
	lc898123f40->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;

	for (i = 0; i < ARRAY_SIZE(lc898123f40_supply_names); i++)
		lc898123f40->supplies[i].supply = lc898123f40_supply_names[i];

	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(lc898123f40_supply_names),
				      lc898123f40->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get regulators\n");

	hdl = &lc898123f40->ctrls;
	v4l2_ctrl_handler_init(hdl, 1);
	lc898123f40->ois = v4l2_ctrl_new_std(hdl, &lc898123f40_ctrl_ops,
					     V4L2_CID_IMAGE_STABILIZATION,
					     0, 1, 1, 0);
	if (hdl->error) {
		ret = hdl->error;
		goto err_free_handler;
	}
	lc898123f40->sd.ctrl_handler = hdl;

	ret = lc898123f40_power_on(lc898123f40);
	if (ret) {
		dev_err_probe(dev, ret, "power on failed\n");
		goto err_free_handler;
	}

	ret = lc898123f40_identify(lc898123f40);
	if (ret)
		goto err_power_off;

	/* The part has just booted with stabilisation off, as the control. */
	v4l2_ctrl_lock(lc898123f40->ois);
	lc898123f40->powered = true;
	v4l2_ctrl_unlock(lc898123f40->ois);

	pm_runtime_set_active(dev);
	pm_runtime_get_noresume(dev);
	pm_runtime_enable(dev);

	ret = v4l2_device_register(dev, &lc898123f40->v4l2_dev);
	if (ret)
		goto err_pm;

	ret = v4l2_device_register_subdev(&lc898123f40->v4l2_dev,
					  &lc898123f40->sd);
	if (ret)
		goto err_v4l2_dev;

	ret = v4l2_device_register_subdev_nodes(&lc898123f40->v4l2_dev);
	if (ret)
		goto err_v4l2_dev;

	pm_runtime_set_autosuspend_delay(dev, 1000);
	pm_runtime_use_autosuspend(dev);
	pm_runtime_put_autosuspend(dev);

	return 0;

err_v4l2_dev:
	v4l2_device_unregister(&lc898123f40->v4l2_dev);
err_pm:
	pm_runtime_disable(dev);
	pm_runtime_set_suspended(dev);
	pm_runtime_put_noidle(dev);
err_power_off:
	lc898123f40_power_off(lc898123f40);
err_free_handler:
	v4l2_ctrl_handler_free(hdl);
	return ret;
}

static void lc898123f40_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct lc898123f40 *lc898123f40 = sd_to_lc898123f40(sd);
	struct device *dev = &client->dev;

	v4l2_device_unregister(&lc898123f40->v4l2_dev);

	pm_runtime_disable(dev);
	if (!pm_runtime_status_suspended(dev))
		lc898123f40_runtime_suspend(dev);
	pm_runtime_set_suspended(dev);
	pm_runtime_dont_use_autosuspend(dev);

	/* The runtime PM callbacks use the control, so free it only now. */
	v4l2_ctrl_handler_free(&lc898123f40->ctrls);
}

static const struct of_device_id lc898123f40_of_table[] = {
	{ .compatible = "onnn,lc898123f40" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, lc898123f40_of_table);

static const struct dev_pm_ops lc898123f40_pm_ops = {
	SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
	RUNTIME_PM_OPS(lc898123f40_runtime_suspend,
		       lc898123f40_runtime_resume, NULL)
};

static struct i2c_driver lc898123f40_i2c_driver = {
	.driver = {
		.name = "lc898123f40",
		.pm = pm_ptr(&lc898123f40_pm_ops),
		.of_match_table = lc898123f40_of_table,
		/* An open node would outlive the sub-device it points to. */
		.suppress_bind_attrs = true,
	},
	.probe = lc898123f40_probe,
	.remove = lc898123f40_remove,
};
module_i2c_driver(lc898123f40_i2c_driver);

MODULE_DESCRIPTION("onsemi LC898123F40 optical image stabilisation driver");
MODULE_LICENSE("GPL");
