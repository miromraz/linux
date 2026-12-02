// SPDX-License-Identifier: GPL-2.0-only
/*
 * Silicon Mitus SM5714 MUIC USB data switch, used as a Type-C mode switch.
 *
 * The SM5714 MUIC contains the analog switch for the USB D+/D- data lines.
 * In automatic mode it runs BC1.2 charger detection and routes the data lines
 * itself, which works while the port acts as a USB device. When the port acts
 * as a host it leaves the data lines open, so the switch has to be forced onto
 * the USB path manually. The Type-C port driver drives this switch through the
 * connector graph: TYPEC_STATE_USB turns BC1.2 detection off and forces the
 * USB path when the port is the host, any other state returns to automatic
 * with BC1.2 detection on.
 *
 * The BC1.2 result is published as a USB power supply for the charger.
 *
 * Copyright (C) 2026 Miroslav Mráz <miroslav.mraz@techmania.cz>
 */

#include <linux/bitfield.h>
#include <linux/devm-helpers.h>
#include <linux/i2c.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>
#include <linux/usb/typec_altmode.h>
#include <linux/usb/typec_mux.h>

#define SM5714_MUIC_REG_DEVICE_ID	0x00
#define SM5714_MUIC_DEVICE_ID_VENDOR	GENMASK(2, 0)
#define SM5714_MUIC_VENDOR_ID		0x01

#define SM5714_MUIC_REG_INT1		0x01
#define SM5714_MUIC_REG_INT2		0x02

#define SM5714_MUIC_REG_CNTL		0x05
#define SM5714_MUIC_CNTL_BC12OFF	BIT(1)

#define SM5714_MUIC_REG_MANUAL_SW	0x06
#define SM5714_MUIC_MANUAL_SW_MANUAL	BIT(7)
#define SM5714_MUIC_MANUAL_SW_DM	GENMASK(5, 3)
#define SM5714_MUIC_MANUAL_SW_DP	GENMASK(2, 0)
/* D+/D- path selectors: 0 = open, 1 = USB */
#define SM5714_MUIC_PATH_OPEN		0x0
#define SM5714_MUIC_PATH_USB		0x1

/* Force both data lines onto the USB path (manual mode). */
#define SM5714_MUIC_MANUAL_SW_USB \
	(SM5714_MUIC_MANUAL_SW_MANUAL | \
	 FIELD_PREP(SM5714_MUIC_MANUAL_SW_DM, SM5714_MUIC_PATH_USB) | \
	 FIELD_PREP(SM5714_MUIC_MANUAL_SW_DP, SM5714_MUIC_PATH_USB))
/* Hand the data lines back to automatic BC1.2 routing. */
#define SM5714_MUIC_MANUAL_SW_AUTO	0x00

/* BC1.2 result, valid only with VBUS present. */
#define SM5714_MUIC_REG_DEVICETYPE1	0x07
#define SM5714_MUIC_DEV1_LO_TA		BIT(7)	/* unofficial TA */
#define SM5714_MUIC_DEV1_QC20_TA	BIT(6)
#define SM5714_MUIC_DEV1_AFC_TA		BIT(5)
#define SM5714_MUIC_DEV1_U200		BIT(4)	/* unofficial TA */
#define SM5714_MUIC_DEV1_CDP		BIT(3)
#define SM5714_MUIC_DEV1_DCP		BIT(2)
#define SM5714_MUIC_DEV1_SDP		BIT(1)
#define SM5714_MUIC_DEV1_DCD_OUT_SDP	BIT(0)	/* data contact detect timed out */

#define SM5714_MUIC_REG_VBUS		0x3b
#define SM5714_MUIC_VBUS_VALID		BIT(2)

/*
 * The MUIC interrupt shares a line with the charger and fuel gauge, so poll
 * for the BC1.2 result after attach. Detection takes up to ~1 s (0.73 s DCD
 * timer plus primary and secondary detection).
 */
#define SM5714_MUIC_BC12_POLL_MS	100
#define SM5714_MUIC_BC12_POLLS		20

struct sm5714_muic {
	struct device *dev;
	struct regmap *regmap;
	struct typec_mux_dev *mux;
	struct power_supply *psy;
	struct delayed_work bc12_work;
	unsigned long mode;	/* last mode set */
	bool device;		/* attached as USB device: BC1.2 owns D+/D- */
	unsigned int polls;
};

/*
 * INT1 (0x01) and INT2 (0x02) clear on read (INFERRED) and belong to the
 * interrupt line shared with the charger: keep debugfs away from them.
 */
static bool sm5714_muic_precious_reg(struct device *dev, unsigned int reg)
{
	return reg == SM5714_MUIC_REG_INT1 || reg == SM5714_MUIC_REG_INT2;
}

static const struct regmap_config sm5714_muic_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = SM5714_MUIC_REG_VBUS,
	.precious_reg = sm5714_muic_precious_reg,
};

static int sm5714_muic_mux_set(struct typec_mux_dev *mux,
			       struct typec_mux_state *state)
{
	struct sm5714_muic *muic = typec_mux_get_drvdata(mux);
	struct regulator *vbus;
	unsigned int manual_sw;
	bool host = false;
	int ret;

	switch (state->mode) {
	case TYPEC_STATE_USB:
		/*
		 * TCPM sets USB again on hard reset and role swaps; keep the
		 * routing chosen at attach.
		 */
		if (muic->mode == TYPEC_STATE_USB)
			return 0;
		/*
		 * TCPM requests USB for both data roles, but only the host
		 * needs the manual path; as a device, automatic mode routes
		 * D+/D- after BC1.2. The port is the host when the board drives
		 * VBUS: TCPM enables the VBUS supply before setting the mode on
		 * a source attach. Without "vbus-supply" the dummy regulator
		 * reads as enabled, which keeps the old always-manual behaviour.
		 * The supply is looked up here, not at probe: its provider, the
		 * charger, waits for the port's power supply, which waits for
		 * this mux. While it is missing nothing can drive VBUS. It is
		 * not kept: there is no device link to the charger (a post-init
		 * provider), which may be unbound at any time.
		 * ponytail: a DR_Swap to host while sinking stays automatic;
		 * needs the data role from the port driver if docks matter.
		 */
		vbus = regulator_get(muic->dev, "vbus");
		if (!IS_ERR(vbus)) {
			host = regulator_is_enabled(vbus) > 0;
			regulator_put(vbus);
		}
		manual_sw = host ? SM5714_MUIC_MANUAL_SW_USB : SM5714_MUIC_MANUAL_SW_AUTO;
		break;
	case TYPEC_STATE_SAFE:
		manual_sw = SM5714_MUIC_MANUAL_SW_AUTO;
		break;
	default:
		/* This switch only routes USB D+/D-; reject alternate modes. */
		if (state->alt)
			return -EOPNOTSUPP;
		manual_sw = SM5714_MUIC_MANUAL_SW_AUTO;
		break;
	}

	/*
	 * The vendor driver turns BC1.2 detection off while the port is the
	 * host, before it forces the USB path, and back on before it leaves
	 * it; do the same.
	 */
	ret = regmap_update_bits(muic->regmap, SM5714_MUIC_REG_CNTL,
				 SM5714_MUIC_CNTL_BC12OFF,
				 host ? SM5714_MUIC_CNTL_BC12OFF : 0);
	if (ret)
		return ret;

	ret = regmap_write(muic->regmap, SM5714_MUIC_REG_MANUAL_SW, manual_sw);
	if (ret)
		return ret;

	muic->mode = state->mode;
	muic->device = state->mode == TYPEC_STATE_USB && !host;
	if (muic->device) {
		muic->polls = 0;
		mod_delayed_work(system_dfl_wq, &muic->bc12_work, 0);
	} else {
		cancel_delayed_work(&muic->bc12_work);
	}
	power_supply_changed(muic->psy);

	return 0;
}

static void sm5714_muic_bc12_work(struct work_struct *work)
{
	struct sm5714_muic *muic = container_of(to_delayed_work(work),
						struct sm5714_muic, bc12_work);
	unsigned int dev1;

	if (!regmap_read(muic->regmap, SM5714_MUIC_REG_DEVICETYPE1, &dev1) && dev1) {
		power_supply_changed(muic->psy);
		return;
	}

	if (++muic->polls < SM5714_MUIC_BC12_POLLS)
		queue_delayed_work(system_dfl_wq, &muic->bc12_work,
				   msecs_to_jiffies(SM5714_MUIC_BC12_POLL_MS));
}

/* Stock detection priority and per-source input current (sec-battery cable table). */
static void sm5714_muic_bc12_type(unsigned int dev1, int *type, int *ma)
{
	if (dev1 & (SM5714_MUIC_DEV1_LO_TA | SM5714_MUIC_DEV1_U200)) {
		*type = POWER_SUPPLY_USB_TYPE_DCP;
		*ma = 1800;
	} else if (dev1 & SM5714_MUIC_DEV1_CDP) {
		*type = POWER_SUPPLY_USB_TYPE_CDP;
		*ma = 1500;
	} else if (dev1 & (SM5714_MUIC_DEV1_DCP | SM5714_MUIC_DEV1_AFC_TA |
			   SM5714_MUIC_DEV1_QC20_TA)) {
		*type = POWER_SUPPLY_USB_TYPE_DCP;
		*ma = 1800;
	} else if (dev1 & SM5714_MUIC_DEV1_SDP) {
		/* Stock value once configured at high speed; enumeration is not tracked. */
		*type = POWER_SUPPLY_USB_TYPE_SDP;
		*ma = 475;
	} else if (dev1 & SM5714_MUIC_DEV1_DCD_OUT_SDP) {
		/* Stock "timeout open" (incomplete insertion) */
		*type = POWER_SUPPLY_USB_TYPE_SDP;
		*ma = 500;
	} else {
		*type = POWER_SUPPLY_USB_TYPE_UNKNOWN;
		*ma = 0;
	}
}

static int sm5714_muic_get_property(struct power_supply *psy,
				    enum power_supply_property psp,
				    union power_supply_propval *val)
{
	struct sm5714_muic *muic = power_supply_get_drvdata(psy);
	unsigned int vbus = 0, dev1 = 0;
	int type, ma, ret;

	/* While the port is host the board itself drives VBUS. */
	if (muic->device) {
		ret = regmap_read(muic->regmap, SM5714_MUIC_REG_VBUS, &vbus);
		if (!ret && (vbus & SM5714_MUIC_VBUS_VALID))
			ret = regmap_read(muic->regmap, SM5714_MUIC_REG_DEVICETYPE1, &dev1);
		if (ret)
			return ret;
	}
	sm5714_muic_bc12_type(dev1, &type, &ma);

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		val->intval = !!(vbus & SM5714_MUIC_VBUS_VALID);
		break;
	case POWER_SUPPLY_PROP_USB_TYPE:
		val->intval = type;
		break;
	case POWER_SUPPLY_PROP_CURRENT_MAX:
		val->intval = ma * 1000;
		break;
	default:
		return -EINVAL;
	}

	return 0;
}

static const enum power_supply_property sm5714_muic_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_USB_TYPE,
	POWER_SUPPLY_PROP_CURRENT_MAX,
};

static const struct power_supply_desc sm5714_muic_psy_desc = {
	.name = "sm5714-muic",
	.type = POWER_SUPPLY_TYPE_USB,
	.usb_types = BIT(POWER_SUPPLY_USB_TYPE_SDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_DCP) |
		     BIT(POWER_SUPPLY_USB_TYPE_CDP) |
		     BIT(POWER_SUPPLY_USB_TYPE_UNKNOWN),
	.properties = sm5714_muic_props,
	.num_properties = ARRAY_SIZE(sm5714_muic_props),
	.get_property = sm5714_muic_get_property,
};

static int sm5714_muic_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct power_supply_config psy_cfg = { };
	struct typec_mux_desc mux_desc = { };
	struct sm5714_muic *muic;
	unsigned int val;
	int ret;

	muic = devm_kzalloc(dev, sizeof(*muic), GFP_KERNEL);
	if (!muic)
		return -ENOMEM;
	muic->dev = dev;

	muic->regmap = devm_regmap_init_i2c(client, &sm5714_muic_regmap_config);
	if (IS_ERR(muic->regmap))
		return dev_err_probe(dev, PTR_ERR(muic->regmap),
				     "failed to initialize regmap\n");

	ret = regmap_read(muic->regmap, SM5714_MUIC_REG_DEVICE_ID, &val);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read device ID\n");

	if (FIELD_GET(SM5714_MUIC_DEVICE_ID_VENDOR, val) != SM5714_MUIC_VENDOR_ID)
		return dev_err_probe(dev, -ENODEV,
				     "unexpected device ID 0x%02x\n", val);

	/* Leave the switch in automatic mode so BC1.2 works until we go host. */
	ret = regmap_write(muic->regmap, SM5714_MUIC_REG_MANUAL_SW,
			   SM5714_MUIC_MANUAL_SW_AUTO);
	if (ret)
		return dev_err_probe(dev, ret, "failed to reset data switch\n");

	/* A reboot taken while hosting leaves the bit set: the chip keeps its registers. */
	ret = regmap_update_bits(muic->regmap, SM5714_MUIC_REG_CNTL,
				 SM5714_MUIC_CNTL_BC12OFF, 0);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable BC1.2 detection\n");

	psy_cfg.drv_data = muic;
	psy_cfg.fwnode = dev_fwnode(dev);
	muic->psy = devm_power_supply_register(dev, &sm5714_muic_psy_desc, &psy_cfg);
	if (IS_ERR(muic->psy))
		return dev_err_probe(dev, PTR_ERR(muic->psy),
				     "failed to register power supply\n");

	/* After the power supply: cancelled before it is unregistered. */
	ret = devm_delayed_work_autocancel(dev, &muic->bc12_work, sm5714_muic_bc12_work);
	if (ret)
		return ret;

	mux_desc.drvdata = muic;
	mux_desc.fwnode = dev_fwnode(dev);
	mux_desc.set = sm5714_muic_mux_set;

	muic->mux = typec_mux_register(dev, &mux_desc);
	if (IS_ERR(muic->mux))
		return dev_err_probe(dev, PTR_ERR(muic->mux),
				     "failed to register typec mux\n");

	i2c_set_clientdata(client, muic);

	return 0;
}

/*
 * Automatic mode with BC1.2 detection on, which is also how the vendor driver
 * leaves the chip at shutdown, so the boot loader and off-mode charging detect
 * a charger plugged in while the phone is off.
 */
static void sm5714_muic_restore(struct sm5714_muic *muic)
{
	regmap_update_bits(muic->regmap, SM5714_MUIC_REG_CNTL,
			   SM5714_MUIC_CNTL_BC12OFF, 0);
	regmap_write(muic->regmap, SM5714_MUIC_REG_MANUAL_SW,
		     SM5714_MUIC_MANUAL_SW_AUTO);
}

static void sm5714_muic_remove(struct i2c_client *client)
{
	struct sm5714_muic *muic = i2c_get_clientdata(client);

	typec_mux_unregister(muic->mux);
	sm5714_muic_restore(muic);
}

static void sm5714_muic_shutdown(struct i2c_client *client)
{
	sm5714_muic_restore(i2c_get_clientdata(client));
}

static const struct i2c_device_id sm5714_muic_table[] = {
	{ .name = "sm5714-muic" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, sm5714_muic_table);

static const struct of_device_id sm5714_muic_of_table[] = {
	{ .compatible = "siliconmitus,sm5714-muic" },
	{ }
};
MODULE_DEVICE_TABLE(of, sm5714_muic_of_table);

static struct i2c_driver sm5714_muic_driver = {
	.driver = {
		.name = "sm5714-muic",
		.of_match_table = sm5714_muic_of_table,
	},
	.probe		= sm5714_muic_probe,
	.remove		= sm5714_muic_remove,
	.shutdown	= sm5714_muic_shutdown,
	.id_table	= sm5714_muic_table,
};
module_i2c_driver(sm5714_muic_driver);

MODULE_DESCRIPTION("Silicon Mitus SM5714 MUIC USB data switch driver");
MODULE_AUTHOR("Miroslav Mráz <miroslav.mraz@techmania.cz>");
MODULE_LICENSE("GPL");
