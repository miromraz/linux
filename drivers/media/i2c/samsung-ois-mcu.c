// SPDX-License-Identifier: GPL-2.0
/*
 * Driver for the Samsung camera optical image stabilisation (OIS) MCU:
 * an STM32G microcontroller running Samsung OIS firmware, sitting on an
 * I2C bus at slave address 0x62. It stabilises a main camera module and
 * has no image data path of its own; it only needs to run its init and
 * servo sequence while the sensor it serves is streaming.
 *
 * The register map and sequence were reverse-engineered from the vendor
 * cam_ois_mcu_stm32g.c driver and verified on the Samsung Galaxy A52 4G
 * (a52q, SM7125): on that module init succeeds, the servo drives the
 * hall/gyro registers, and clearing the control register stops it. Only
 * the "normal camera open" path is implemented (init, centering,
 * still/movie/video-stabiliser mode, servo off); there is no flash/bootloader/calibration
 * write support.
 *
 * The MCU is powered and initialised through runtime PM. It has no state
 * of its own that would trigger a resume, so it is linked as a runtime-PM
 * supplier of the image sensor named by the "samsung,image-sensor"
 * phandle: when the sensor is runtime-resumed to stream, the OIS is
 * resumed (and initialised) first, and suspended after the sensor.
 */

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/limits.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>
#include <linux/samsung-ois-mcu.h>

#include <media/samsung-ois-mcu.h>

/* Registers (16-bit address, big-endian on the wire; values little-endian
 * within a multi-byte field). Only what cam_ois_init()/set_ois_mode() touch.
 */
#define OIS_REG_CTRL		0x0000	/* servo on/off: write 0x01/0x00 */
#define OIS_REG_MODE		0x0002	/* 0 still, 1 movie, 5 centering, 0x14 VDIS */
#define OIS_REG_STATUS		0x0001	/* poll for 0x01 or 0x13 = idle/ready */
#define OIS_REG_ERROR		0x0004
#define OIS_REG_AF_INIT_X	0x003A
#define OIS_REG_AF_INIT_Y	0x003B
#define OIS_REG_SHIFT_EN	0x0039
#define OIS_REG_GGFADEUP	0x0238
#define OIS_REG_GGFADEDOWN	0x023A
#define OIS_REG_GYRO_ORIENT	0x0240	/* 3 bytes: Wx pole, Wy pole, orientation */
#define OIS_REG_GYRO_OFFSET	0x0248	/* 2x s16 LE: XGZERO, YGZERO */
#define OIS_REG_XYGG		0x0254	/* 8 bytes from EEPROM, wide XGG/YGG */
#define OIS_REG_TELE_POLE	0x0552	/* 2 bytes: Tx pole, Ty pole (unused, always 0) */
#define OIS_REG_ANGLE_COMP_1	0x0348	/* 4-byte float, 0.834 for this module */
#define OIS_REG_ANGLE_COMP_2	0x03D8	/* same value, second copy */
#define OIS_REG_VDIS_GAIN	0x005E	/* 1 byte, percent; used in mode 0x14 */
#define OIS_REG_MODULE_SEL	0x00BE	/* init setting: 1 = select wide module */

#define OIS_MODE_STILL		0x00
#define OIS_MODE_MOVIE		0x01
#define OIS_MODE_CENTERING	0x05
#define OIS_MODE_VDIS		0x14

#define OIS_STATUS_IDLE_A	0x01
#define OIS_STATUS_IDLE_B	0x13

/* Module tuning, verbatim from the vendor cam_ois_write_gyro_orientation()
 * and cam_ois_set_angle_for_compensation() for this camera module.
 */
static const u8 ois_gyro_orient[3] = { 0x00, 0x01, 0x00 };
static const u8 ois_tele_pole[2] = { 0x00, 0x00 };
static const u8 ois_angle_comp[4] = { 0x06, 0x81, 0x55, 0x3F };

/* OIS_GYRO_SCALE_FACTOR_LSM6DSO */
#define OIS_GYRO_SCALE_FACTOR	114

/* Module EEPROM layout: offset 0x1A0 = wide OIS cal mark (0xBB if valid),
 * 0x180..0x187 = XGG/YGG. Read through nvmem cells when present.
 */
#define EEPROM_OIS_XYGG_LEN	8

struct ois_mcu {
	struct i2c_client *client;
	struct gpio_desc *reset_gpio;	/* NRST, active low */
	struct gpio_desc *boot0_gpio;	/* BOOT0, active high; kept low = main flash */
	struct regulator *vdd;
	struct regulator *vio;
	struct nvmem_cell *cal_mark_cell;
	struct nvmem_cell *xygg_cell;
	struct device_link *sensor_link;
	struct mutex lock;	/* mode, AF position and servo_on vs. runtime PM */
	u8 mode;		/* OIS_REG_MODE value applied after init */
	u8 vdis_gain;		/* OIS_REG_VDIS_GAIN value in OIS_MODE_VDIS */
	u8 af_position;		/* OIS_REG_AF_INIT_X value after the next servo start */
	bool servo_on;		/* set by ois_set_mode(): the MCU runs and takes writes */
	struct dentry *debugfs_mode;
};

static int ois_write(struct ois_mcu *ois, u16 reg, const u8 *data, size_t len)
{
	u8 buf[2 + 8]; /* longest write here is 8 bytes (XYGG) */
	struct i2c_msg msg = {
		.addr = ois->client->addr,
		.flags = 0,
		.len = 2 + len,
		.buf = buf,
	};
	int ret;

	if (WARN_ON(!len || len > sizeof(buf) - 2))
		return -EINVAL;

	buf[0] = reg >> 8;
	buf[1] = reg & 0xff;
	memcpy(buf + 2, data, len);

	ret = i2c_transfer(ois->client->adapter, &msg, 1);
	if (ret < 0)
		return ret;
	return ret == 1 ? 0 : -EIO;
}

static int ois_write8(struct ois_mcu *ois, u16 reg, u8 val)
{
	return ois_write(ois, reg, &val, 1);
}

static int ois_read(struct ois_mcu *ois, u16 reg, u8 *data, size_t len)
{
	u8 addr[2] = { reg >> 8, reg & 0xff };
	struct i2c_msg msgs[2] = {
		{ .addr = ois->client->addr, .flags = 0, .len = 2, .buf = addr },
		{ .addr = ois->client->addr, .flags = I2C_M_RD, .len = len, .buf = data },
	};
	int ret;

	if (WARN_ON(!len || len > U16_MAX))
		return -EINVAL;

	ret = i2c_transfer(ois->client->adapter, msgs, 2);
	if (ret < 0)
		return ret;
	return ret == 2 ? 0 : -EIO;
}

/* Poll status until idle (0x01 or 0x13), matching cam_ois_init()'s 20-try
 * 5ms-spaced loop.
 */
static int ois_wait_idle(struct ois_mcu *ois, int tries)
{
	int i, ret;
	u8 status;

	for (i = 0; i < tries; i++) {
		ret = ois_read(ois, OIS_REG_STATUS, &status, 1);
		if (ret)
			return ret;
		if (status == OIS_STATUS_IDLE_A || status == OIS_STATUS_IDLE_B)
			return 0;
		usleep_range(5000, 5050);
	}
	return -ETIMEDOUT;
}

/* Power the MCU up: BOOT0 low (main flash boot, not the ST bootloader)
 * before releasing NRST, then release NRST and let it settle (the vendor
 * sysboot settle time, a safe upper bound).
 */
static int ois_power_on(struct ois_mcu *ois)
{
	int ret;

	ret = regulator_enable(ois->vdd);
	if (ret)
		return ret;
	ret = regulator_enable(ois->vio);
	if (ret)
		goto err_vdd;

	gpiod_set_value_cansleep(ois->boot0_gpio, 0);
	gpiod_set_value_cansleep(ois->reset_gpio, 1); /* assert reset (active low) */
	usleep_range(5000, 5100);
	gpiod_set_value_cansleep(ois->reset_gpio, 0); /* release */
	msleep(50);

	return 0;

err_vdd:
	regulator_disable(ois->vdd);
	return ret;
}

static void ois_power_off(struct ois_mcu *ois)
{
	ois->servo_on = false;
	gpiod_set_value_cansleep(ois->reset_gpio, 1); /* hold in reset */
	regulator_disable(ois->vio);
	regulator_disable(ois->vdd);
}

/* A present cell must contain the complete field, never a partial value. */
static int ois_read_cell(struct nvmem_cell *cell, u8 *data, size_t expected_len)
{
	size_t len;
	u8 *value;
	int ret = 0;

	value = nvmem_cell_read(cell, &len);
	if (IS_ERR(value))
		return PTR_ERR(value);

	if (len != expected_len)
		ret = -EINVAL;
	else
		memcpy(data, value, len);
	kfree(value);

	return ret;
}

/* Ports cam_ois_init() + the init settings + OIS-centering steps that happen
 * on every real camera open.
 */
static int ois_android_init(struct ois_mcu *ois)
{
	u8 cal_mark = 0;
	u8 xygg[EEPROM_OIS_XYGG_LEN];
	s16 xgzero, ygzero;
	long raw_x = 0, raw_y = 0; /* EFS gyro cal: not wired up yet, see below */
	int ret;

	ret = ois_wait_idle(ois, 20);
	if (ret)
		return ret;

	/* XGG/YGG (RAM only, not calibration-write): only if the module
	 * reports valid OIS cal data.
	 */
	if (ois->cal_mark_cell) {
		ret = ois_read_cell(ois->cal_mark_cell, &cal_mark, sizeof(cal_mark));
		if (ret)
			return ret;
	}
	if (cal_mark == 0xBB && ois->xygg_cell) {
		ret = ois_read_cell(ois->xygg_cell, xygg, sizeof(xygg));
		if (ret)
			return ret;
		ret = ois_write(ois, OIS_REG_XYGG, xygg, sizeof(xygg));
		if (ret)
			return ret;
	}

	ret = ois_write(ois, OIS_REG_GYRO_ORIENT, ois_gyro_orient, sizeof(ois_gyro_orient));
	if (ret)
		return ret;
	ret = ois_write(ois, OIS_REG_TELE_POLE, ois_tele_pole, sizeof(ois_tele_pole));
	if (ret)
		return ret;
	ret = ois_wait_idle(ois, 5);
	if (ret)
		return ret;

	/*
	 * raw_x/raw_y come from the vendor EFS FactoryApp gyro calibration,
	 * which is not read here; a zero gyro offset is safe (the servo just
	 * does not compensate gyro bias) and matches the vendor EEPROM
	 * fallback path.
	 */
	xgzero = (s16)(raw_x * OIS_GYRO_SCALE_FACTOR / 1000);
	ygzero = (s16)(raw_y * OIS_GYRO_SCALE_FACTOR / 1000);
	{
		u8 g[4] = { xgzero & 0xff, (xgzero >> 8) & 0xff,
			    ygzero & 0xff, (ygzero >> 8) & 0xff };
		ret = ois_write(ois, OIS_REG_GYRO_OFFSET, g, sizeof(g));
		if (ret)
			return ret;
	}
	ret = ois_wait_idle(ois, 10);
	if (ret)
		return ret;

	ret = ois_write8(ois, OIS_REG_AF_INIT_X, 0x80);
	if (ret)
		return ret;
	ret = ois_write8(ois, OIS_REG_AF_INIT_Y, 0x80);
	if (ret)
		return ret;
	ret = ois_write8(ois, OIS_REG_SHIFT_EN, 0x01);
	if (ret)
		return ret;

	{
		u8 fade[2] = { 1000 & 0xff, (1000 >> 8) & 0xff };

		ret = ois_write(ois, OIS_REG_GGFADEUP, fade, sizeof(fade));
		if (ret)
			return ret;
		ret = ois_write(ois, OIS_REG_GGFADEDOWN, fade, sizeof(fade));
		if (ret)
			return ret;
	}

	ret = ois_write(ois, OIS_REG_ANGLE_COMP_1, ois_angle_comp, sizeof(ois_angle_comp));
	if (ret)
		return ret;
	ret = ois_write(ois, OIS_REG_ANGLE_COMP_2, ois_angle_comp, sizeof(ois_angle_comp));
	if (ret)
		return ret;

	return ois_write8(ois, OIS_REG_MODULE_SEL, 0x01); /* select wide module */
}

static int ois_set_mode(struct ois_mcu *ois, u8 mode)
{
	int ret;

	/* Stock enters this mode with the lens held and sets the gain after it */
	if (mode == OIS_MODE_VDIS) {
		ret = ois_write8(ois, OIS_REG_VDIS_GAIN, 0);
		if (ret)
			return ret;
	}

	ret = ois_write8(ois, OIS_REG_MODE, mode);
	if (ret)
		return ret;
	ret = ois_write8(ois, OIS_REG_CTRL, 0x01); /* servo on */
	if (ret)
		return ret;
	ois->servo_on = true;

	if (mode == OIS_MODE_VDIS && ois->vdis_gain)
		ret = ois_write8(ois, OIS_REG_VDIS_GAIN, ois->vdis_gain);
	return ret;
}

int samsung_ois_mcu_set_af_position(struct i2c_client *client, u16 position)
{
	struct ois_mcu *ois;
	struct device *dev;
	u8 af_position;
	int ret = 0;

	if (!client)
		return -EINVAL;

	if (position > 1023)
		return -EINVAL;

	dev = &client->dev;
	/* Unbind holds this lock through remove, devres release and drvdata reset. */
	device_lock(dev);
	ois = i2c_get_clientdata(client);
	if (!ois) {
		device_unlock(dev);
		return -ENODEV;
	}

	/* Stock uses (reg_data >> 7) >> 1: one quarter of the DAC code. */
	af_position = position >> 2;

	mutex_lock(&ois->lock);
	ois->af_position = af_position;
	if (ois->servo_on)
		ret = ois_write8(ois, OIS_REG_AF_INIT_X, af_position);
	mutex_unlock(&ois->lock);
	device_unlock(dev);

	if (ret)
		dev_warn(dev, "updating OIS AF position failed: %d\n", ret);
	return ret;
}
EXPORT_SYMBOL_GPL(samsung_ois_mcu_set_af_position);

/*
 * The mode while the sensor streams: at once if the servo runs, else at the
 * next resume. A mode that could not be written is not kept.
 */
static int ois_change_mode(struct ois_mcu *ois, u8 mode)
{
	int ret = 0;

	mutex_lock(&ois->lock);
	if (ois->servo_on)
		ret = ois_set_mode(ois, mode);
	if (!ret)
		WRITE_ONCE(ois->mode, mode);
	mutex_unlock(&ois->lock);
	return ret;
}

int samsung_ois_mcu_set_mode(struct i2c_client *client, u8 mode)
{
	struct ois_mcu *ois;
	int ret = -ENODEV;

	if (!client)
		return -ENODEV;

	switch (mode) {
	case SAMSUNG_OIS_MODE_STILL:
		mode = OIS_MODE_STILL;
		break;
	case SAMSUNG_OIS_MODE_MOVIE:
		mode = OIS_MODE_MOVIE;
		break;
	case SAMSUNG_OIS_MODE_VDIS:
		mode = OIS_MODE_VDIS;
		break;
	default:
		return -EINVAL;
	}

	/* As above, against unbind */
	device_lock(&client->dev);
	ois = i2c_get_clientdata(client);
	if (ois)
		ret = ois_change_mode(ois, mode);
	device_unlock(&client->dev);
	return ret;
}
EXPORT_SYMBOL_GPL(samsung_ois_mcu_set_mode);

/* How much of the shake the lens takes in OIS_MODE_VDIS, in percent */
int samsung_ois_mcu_set_vdis_gain(struct i2c_client *client, u8 gain)
{
	struct ois_mcu *ois;
	int ret = -ENODEV;

	if (!client)
		return -ENODEV;

	if (gain > 100)
		return -EINVAL;

	/* As above, against unbind */
	device_lock(&client->dev);
	ois = i2c_get_clientdata(client);
	if (ois) {
		mutex_lock(&ois->lock);
		ret = 0;
		if (ois->servo_on && ois->mode == OIS_MODE_VDIS)
			ret = ois_write8(ois, OIS_REG_VDIS_GAIN, gain);
		if (!ret)
			ois->vdis_gain = gain;
		mutex_unlock(&ois->lock);
	}
	device_unlock(&client->dev);
	return ret;
}
EXPORT_SYMBOL_GPL(samsung_ois_mcu_set_vdis_gain);

static int ois_runtime_resume(struct device *dev)
{
	struct ois_mcu *ois = dev_get_drvdata(dev);
	int ret;

	ret = ois_power_on(ois);
	if (ret)
		return ret;

	ret = ois_android_init(ois);
	if (ret)
		goto err;

	/*
	 * Serialize centering, final mode and the stored AF position. From here
	 * to the suspend a new mode or position goes to the MCU by servo_on,
	 * not by the runtime PM status, which still says "resuming".
	 */
	mutex_lock(&ois->lock);
	ret = ois_set_mode(ois, OIS_MODE_CENTERING);
	if (ret)
		goto err_locked;
	usleep_range(20000, 21000);

	ret = ois_set_mode(ois, ois->mode);
	if (!ret && ois->af_position != 0x80)
		ret = ois_write8(ois, OIS_REG_AF_INIT_X, ois->af_position);
	if (ret)
		goto err_locked;
	mutex_unlock(&ois->lock);
	return 0;

err:
	mutex_lock(&ois->lock);
err_locked:
	/*
	 * Reset also stops a servo enabled before a later init failure.
	 * Do not issue more I2C transfers on a possibly broken bus.
	 */
	ois_power_off(ois);
	mutex_unlock(&ois->lock);
	dev_err(dev, "initialising OIS failed: %d\n", ret);
	return ret;
}

static int ois_runtime_suspend(struct device *dev)
{
	struct ois_mcu *ois = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&ois->lock);
	ois->servo_on = false;
	ret = ois_write8(ois, OIS_REG_CTRL, 0x00); /* servo off */
	if (ret)
		dev_warn(dev, "stopping OIS servo failed: %d\n", ret);
	else
		usleep_range(20000, 21000);
	/*
	 * Reset stops the MCU even if the servo-off command failed. Once
	 * powered off, report success so runtime PM records it as suspended.
	 */
	ois_power_off(ois);
	mutex_unlock(&ois->lock);
	return 0;
}

/*
 * Test knob, not ABI: the OIS_REG_MODE value used while the sensor streams
 * (0 or 1 = gyro compensation, 5 = centering, i.e. lens held centred and
 * stabilisation off). Applied at once if the MCU is powered, else at the
 * next resume. Users set V4L2_CID_SAMSUNG_OIS_MODE on the lens instead.
 */
static int ois_mode_get(void *data, u64 *val)
{
	struct ois_mcu *ois = data;

	*val = READ_ONCE(ois->mode);
	return 0;
}

static int ois_mode_set(void *data, u64 val)
{
	if (val != OIS_MODE_STILL && val != OIS_MODE_MOVIE &&
	    val != OIS_MODE_CENTERING)
		return -EINVAL;

	return ois_change_mode(data, val);
}
DEFINE_DEBUGFS_ATTRIBUTE(ois_mode_fops, ois_mode_get, ois_mode_set, "%llu\n");

/*
 * The sensor can require system resume even when its OIS supplier was
 * idle. Keep runtime PM in sync with the MCU and its regulator votes.
 */
static DEFINE_RUNTIME_DEV_PM_OPS(ois_pm_ops, ois_runtime_suspend,
				 ois_runtime_resume, NULL);

/*
 * Link the OIS as a runtime-PM supplier of the image sensor it stabilises,
 * so streaming the sensor resumes (and thus initialises) the OIS. The
 * sensor is an I2C device; defer until it has been instantiated.
 */
static int ois_link_sensor(struct ois_mcu *ois)
{
	struct device *dev = &ois->client->dev;
	struct device_node *np;
	struct i2c_client *sensor;

	np = of_parse_phandle(dev->of_node, "samsung,image-sensor", 0);
	if (!np)
		return 0;

	sensor = of_find_i2c_device_by_node(np);
	of_node_put(np);
	if (!sensor)
		return -EPROBE_DEFER;

	ois->sensor_link = device_link_add(&sensor->dev, dev,
					   DL_FLAG_STATELESS | DL_FLAG_PM_RUNTIME);
	put_device(&sensor->dev);
	if (!ois->sensor_link)
		return -EINVAL;

	return 0;
}

/* Only an absent optional cell is harmless; preserve provider errors. */
static struct nvmem_cell *ois_get_optional_cell(struct device *dev, const char *name)
{
	struct nvmem_cell *cell;

	/* Calibration is optional when the NVMEM subsystem is disabled. */
	if (!IS_ENABLED(CONFIG_NVMEM))
		return NULL;

	cell = devm_nvmem_cell_get(dev, name);
	if (IS_ERR(cell) && PTR_ERR(cell) == -ENOENT)
		return NULL;

	return cell;
}

static int ois_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ois_mcu *ois;
	int ret;

	ois = devm_kzalloc(dev, sizeof(*ois), GFP_KERNEL);
	if (!ois)
		return -ENOMEM;

	ois->client = client;
	ois->mode = OIS_MODE_STILL;
	ois->af_position = 0x80;
	ret = devm_mutex_init(dev, &ois->lock);
	if (ret)
		return ret;

	ois->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(ois->vdd))
		return dev_err_probe(dev, PTR_ERR(ois->vdd), "getting vdd\n");
	ois->vio = devm_regulator_get(dev, "vio");
	if (IS_ERR(ois->vio))
		return dev_err_probe(dev, PTR_ERR(ois->vio), "getting vio\n");

	ois->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ois->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ois->reset_gpio), "getting reset gpio\n");
	ois->boot0_gpio = devm_gpiod_get(dev, "boot0", GPIOD_OUT_LOW);
	if (IS_ERR(ois->boot0_gpio))
		return dev_err_probe(dev, PTR_ERR(ois->boot0_gpio), "getting boot0 gpio\n");

	/* Optional: wide-cal data from the module EEPROM. Absent until the
	 * EEPROM node exposes these nvmem cells; the servo runs without it.
	 */
	ois->cal_mark_cell = ois_get_optional_cell(dev, "cal-mark");
	if (IS_ERR(ois->cal_mark_cell))
		return dev_err_probe(dev, PTR_ERR(ois->cal_mark_cell),
				     "getting cal-mark cell\n");
	ois->xygg_cell = ois_get_optional_cell(dev, "xygg");
	if (IS_ERR(ois->xygg_cell))
		return dev_err_probe(dev, PTR_ERR(ois->xygg_cell),
				     "getting xygg cell\n");

	ret = ois_link_sensor(ois);
	if (ret)
		return dev_err_probe(dev, ret, "linking image sensor\n");

	/* Held in reset until the sensor's runtime-resume powers us. */
	pm_runtime_enable(dev);
	ois->debugfs_mode = debugfs_create_file_unsafe("ois_mode", 0600,
						       client->debugfs, ois,
						       &ois_mode_fops);
	/* Publish only after initialization so lens probe can defer safely. */
	i2c_set_clientdata(client, ois);

	return 0;
}

static void ois_remove(struct i2c_client *client)
{
	struct ois_mcu *ois = i2c_get_clientdata(client);

	/* The client's debugfs dir outlives the driver data. */
	debugfs_remove(ois->debugfs_mode);
	pm_runtime_disable(&client->dev);
	if (IS_ENABLED(CONFIG_PM) && !pm_runtime_status_suspended(&client->dev))
		ois_runtime_suspend(&client->dev);
	pm_runtime_set_suspended(&client->dev);
	if (ois->sensor_link)
		device_link_del(ois->sensor_link);
}

static const struct i2c_device_id ois_id[] = {
	{ "ois-mcu" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ois_id);

static const struct of_device_id ois_of_match[] = {
	{ .compatible = "samsung,ois-mcu" },
	{ }
};
MODULE_DEVICE_TABLE(of, ois_of_match);

static struct i2c_driver ois_driver = {
	.driver = {
		.name = "samsung-ois-mcu",
		.of_match_table = ois_of_match,
		.pm = &ois_pm_ops,
	},
	.probe = ois_probe,
	.remove = ois_remove,
	.id_table = ois_id,
};
module_i2c_driver(ois_driver);

MODULE_DESCRIPTION("Samsung camera OIS MCU driver");
MODULE_LICENSE("GPL");
