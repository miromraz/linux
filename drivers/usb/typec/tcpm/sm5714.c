// SPDX-License-Identifier: GPL-2.0-only
/*
 * Silicon Mitus SM5714 USB Type-C and USB Power Delivery port controller.
 *
 * The SM5714 combo PMIC has a Type-C/PD block on its own I2C address: CC
 * attach detection with an autonomous DRP toggle, a BMC PHY and a protocol
 * layer that sends GoodCRC and retries in hardware. This driver connects that
 * block to the TCPM policy engine.
 *
 * Register values come from Samsung's downstream sm5714_typec driver; there is
 * no datasheet. Behaviour that was deduced rather than read from that driver
 * is marked INFERRED.
 */
#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/string.h>
#include <linux/string_choices.h>
#include <linux/usb/pd.h>
#include <linux/usb/tcpm.h>
#include <linux/usb/typec_mux.h>

/* INT1..5 latch events (read to clear, INFERRED), STATUS1..5 are live. */
#define SM5714_REG_INT1			0x01
#define SM5714_REG_INT_MASK1		0x06	/* 1 = masked */
#define SM5714_REG_STATUS1		0x0b
#define SM5714_REG_STATUS5		0x0f
#define SM5714_INT_REGS			5

/* Bit positions are shared by INTx and STATUSx. */
#define SM5714_INT1_VBUSPOK		BIT(0)
#define SM5714_INT1_ATTACH		BIT(3)
#define SM5714_INT1_DETACH		BIT(4)
#define SM5714_INT2_PD_RID_DETECT	BIT(0)
#define SM5714_INT2_SRC_ADV_CHG		BIT(4)
#define SM5714_INT2_VBUS_0V		BIT(5)
#define SM5714_INT4_RX_DONE		BIT(0)
#define SM5714_INT4_TX_DONE		BIT(1)
#define SM5714_INT4_TX_SOP_ERR		BIT(2)
#define SM5714_INT4_PRL_RST_DONE	BIT(4)
#define SM5714_INT4_HRST_RCVED		BIT(5)
#define SM5714_INT4_HCRST_DONE		BIT(6)
#define SM5714_INT4_TX_DISCARD		BIT(7)
#define SM5714_INT5_JIG_CASE_ON		BIT(3)
#define SM5714_INT5_CC_ABNORMAL		BIT(7)	/* CC shorted to VBUS */

#define SM5714_REG_FACTORY		0x18	/* RID of a factory cable */
#define SM5714_RID_OPEN			0x07
#define SM5714_RID_MAX			0x08
#define SM5714_REG_SYS_CNTL		0x1b
#define SM5714_SYS_CNTL_RESET		0x80	/* controller soft reset */

#define SM5714_REG_CORR_CNTL4		0x23	/* water detection, 0 = off */
#define SM5714_REG_CORR_CNTL5		0x24	/* SBU sourcing, 0 = off */

#define SM5714_REG_CC_STATUS		0x28
#define SM5714_CC_ATTACH_TYPE		GENMASK(2, 0)
#define SM5714_CC_ATTACH_SOURCE		1	/* partner sources: we sink */
#define SM5714_CC_ATTACH_SINK		2	/* partner sinks: we source */
#define SM5714_CC_ATTACH_DEBUG		4	/* 4/5: (un)oriented debug source */
#define SM5714_CC_ATTACH_DEBUG_ORI	5
#define SM5714_CC_ADV_CURR		GENMASK(4, 3)
#define SM5714_CC_ADV_CURR_1_5A		1
#define SM5714_CC_CABLE_FLIP		BIT(5)	/* CC2 is the active pin */

#define SM5714_REG_CC_CNTL1		0x29
#define SM5714_CC_CNTL1_DRP		0x41
#define SM5714_CC_CNTL1_SNK		0x45	/* also the power-on value (INFERRED) */
#define SM5714_CC_CNTL1_SRC		0x49
#define SM5714_CC_CNTL1_RP		GENMASK(5, 4)	/* 0 80 uA, 1 180 uA, 2 330 uA */

#define SM5714_REG_CC_CNTL3		0x2b
#define SM5714_CC_CNTL3_EN		0x80	/* CC operation enabled */
#define SM5714_CC_CNTL3_SRC		0x81	/* go to Unattached.SRC */
#define SM5714_CC_CNTL3_SNK		0x82	/* go to Unattached.SNK */
#define SM5714_CC_CNTL3_OFF		0x88	/* force detach, CC open */
#define SM5714_CC_CNTL3_HOLD		GENMASK(5, 4)
#define SM5714_CC_HOLD_RELEASE		0
#define SM5714_CC_HOLD_ON		1
#define SM5714_CC_HOLD_FREEZE		2

#define SM5714_REG_CC_CNTL7		0x2f
#define SM5714_CC_CNTL7_SWAP		BIT(0)	/* swap Rp/Rd in place (PR_Swap) */
#define SM5714_CC_CNTL7_DETACH		GENMASK(1, 0)

#define SM5714_REG_PD_CNTL1		0x38
#define SM5714_PD_CNTL1_SNK		0x08
#define SM5714_PD_CNTL1_SRC		0xf8

#define SM5714_REG_PD_CNTL2		0x39
#define SM5714_PD_CNTL2_DFP		BIT(0)
#define SM5714_PD_CNTL2_SRC		BIT(1)
#define SM5714_PD_CNTL2_BIST_CM2	BIT(4)
#define SM5714_PD_CNTL2_DETACH		0x04	/* stock detach value, bit 2 unknown */

#define SM5714_REG_PD_CNTL4		0x3b	/* command bits, INFERRED self-clearing */
#define SM5714_PD_CNTL4_RESET_DONE	BIT(0)	/* release the PRL after a hard reset */
#define SM5714_PD_CNTL4_HARD_RESET	BIT(2)
#define SM5714_PD_CNTL4_PRL_RESET	BIT(3)

#define SM5714_REG_RX_SRC		0x41
#define SM5714_RX_SRC_SOP		GENMASK(3, 0)
#define SM5714_REG_RX_HEADER		0x42
#define SM5714_REG_RX_PAYLOAD		0x44
#define SM5714_REG_RX_BUF		0x5e
#define SM5714_RX_BUF_READ_DONE		0x80
#define SM5714_REG_RX_BUF_ST		0x5f
#define SM5714_RX_BUF_ST_FLUSH		0x10
#define SM5714_REG_TX_HEADER		0x60
#define SM5714_REG_TX_PAYLOAD		0x62
#define SM5714_REG_TX_REQ		0x7e
#define SM5714_TX_REQ_SOP		0x07	/* + 0x10 per SOP' level */

#define SM5714_REG_PD_STATE0		0xd5
#define SM5714_PD_STATE0_CC		GENMASK(3, 0)	/* CC state machine */
#define SM5714_CC_STATE_DISABLED	1
#define SM5714_REG_PD_STATE3		0xd8
#define SM5714_PD_STATE3_WAIT_RESET	GENMASK(2, 1)	/* PRL waits for RESET_DONE */

/* Protocol layer reset completion; the latency is unknown. */
#define SM5714_PRL_RESET_TIMEOUT_MS	10
/* CC open time when ending a contract on shutdown (TCPM's PD_T_ERROR_RECOVERY). */
#define SM5714_ERROR_RECOVERY_MS	100
/* Stock BIST Carrier Mode 2 duration. */
#define SM5714_BIST_CM2_MS		30

enum sm5714_swap {
	SM5714_SWAP_NONE,
	SM5714_SWAP_SRC_TO_SNK,
	SM5714_SWAP_SNK_TO_SRC,
};

struct sm5714 {
	struct device *dev;
	struct regmap *regmap;
	struct regulator *vbus;
	struct tcpc_dev tcpc;
	struct tcpm_port *port;
	struct completion prl_done;
	struct mutex lock;	/* register sequences and the state below */
	int irq;
	u8 cc_cntl3;		/* last value written */
	enum typec_role pwr_role;
	enum sm5714_swap swap;
	bool vbus_on;
	bool charge;
	bool pd_rx_on;
	bool hard_reset;	/* hard reset sent or received, PRL not yet released */
	bool tx_pending;
	bool tx_sop;
	bool hrst_pending;
	bool cc_short_reset;	/* Hard Reset sent for a CC short this attach */
	bool suspended;		/* the I2C bus may be down: defer the IRQ, refuse ops */
	bool irq_deferred;
	bool resync;		/* an op was refused while suspended: reset on resume */
	bool removing;		/* TCPM is going away, report no events */
	u8 tx_id;
	u8 tx_next_id;		/* MessageID the PHY counter is expected at */
};

static struct sm5714 *tcpc_to_sm5714(struct tcpc_dev *tcpc)
{
	return container_of(tcpc, struct sm5714, tcpc);
}

/*
 * The TCPM state machine runs in a kthread that the freezer does not stop,
 * so a timer that expires during system suspend calls the ops below after
 * the I2C controller, our parent, may have suspended ("Transfer while
 * suspended"). Refuse such a call without touching the bus, abort the
 * suspend as the IRQ handler does, and let resume reset the port so that
 * TCPM starts over from the real CC state. Caller holds sm->lock.
 */
static int sm5714_check_awake(struct sm5714 *sm)
{
	lockdep_assert_held(&sm->lock);

	if (!sm->suspended)
		return 0;
	if (!sm->resync)
		dev_info(sm->dev, "TCPM active during system suspend, resetting the port on resume\n");
	sm->resync = true;
	pm_wakeup_dev_event(sm->dev, 0, true);
	return -EAGAIN;
}

/* sm5714_check_awake() for the ops that do not hold sm->lock */
static int sm5714_awake(struct sm5714 *sm)
{
	int ret;

	mutex_lock(&sm->lock);
	ret = sm5714_check_awake(sm);
	mutex_unlock(&sm->lock);
	return ret;
}

static int sm5714_write_cc_cntl3(struct sm5714 *sm, u8 val)
{
	int ret = regmap_write(sm->regmap, SM5714_REG_CC_CNTL3, val);

	if (!ret)
		sm->cc_cntl3 = val;
	return ret;
}

static int sm5714_cc_hold(struct sm5714 *sm, unsigned int hold)
{
	return sm5714_write_cc_cntl3(sm, (sm->cc_cntl3 & ~SM5714_CC_CNTL3_HOLD) |
				     FIELD_PREP(SM5714_CC_CNTL3_HOLD, hold));
}

/* Stock PR_Swap: swap Rp and Rd on the attached pin without a detach. */
static int sm5714_toggle_pull(struct sm5714 *sm)
{
	unsigned int val;
	int ret;

	ret = regmap_read(sm->regmap, SM5714_REG_CC_CNTL7, &val);
	if (ret)
		return ret;
	return regmap_write(sm->regmap, SM5714_REG_CC_CNTL7, val ^ SM5714_CC_CNTL7_SWAP);
}

static unsigned int sm5714_rp_field(enum typec_cc_status cc)
{
	switch (cc) {
	case TYPEC_CC_RP_1_5:
		return FIELD_PREP(SM5714_CC_CNTL1_RP, 1);
	case TYPEC_CC_RP_3_0:
		return FIELD_PREP(SM5714_CC_CNTL1_RP, 2);
	default:
		return 0;
	}
}

static enum typec_cc_status sm5714_partner_rp(unsigned int cc_status)
{
	switch (FIELD_GET(SM5714_CC_ADV_CURR, cc_status)) {
	case 0:
		return TYPEC_CC_RP_DEF;
	case SM5714_CC_ADV_CURR_1_5A:
		return TYPEC_CC_RP_1_5;
	default:
		return TYPEC_CC_RP_3_0;
	}
}

static bool sm5714_cc_abnormal(struct sm5714 *sm)
{
	unsigned int val;

	return !regmap_read(sm->regmap, SM5714_REG_STATUS5, &val) &&
	       (val & SM5714_INT5_CC_ABNORMAL);
}

/*
 * Start a protocol layer reset: flush RX and reset the PRL, which also resets
 * the hardware TX MessageID counter (INFERRED). Completion arrives as
 * INT4.PRL_RST_DONE. Like stock, skip it while a factory cable is attached.
 * Caller holds sm->lock.
 */
static int sm5714_prl_reset_start(struct sm5714 *sm)
{
	u8 st[SM5714_INT_REGS];
	int ret;

	ret = regmap_bulk_read(sm->regmap, SM5714_REG_STATUS1, st, sizeof(st));
	if (ret)
		return ret;
	if ((st[1] & SM5714_INT2_PD_RID_DETECT) || (st[4] & SM5714_INT5_JIG_CASE_ON))
		return 0;

	reinit_completion(&sm->prl_done);
	ret = regmap_write(sm->regmap, SM5714_REG_RX_BUF_ST, SM5714_RX_BUF_ST_FLUSH);
	if (!ret)
		ret = regmap_write(sm->regmap, SM5714_REG_PD_CNTL4, SM5714_PD_CNTL4_PRL_RESET);
	if (ret) {
		complete_all(&sm->prl_done);
		return ret;
	}
	sm->tx_next_id = 0;
	return 0;
}

/* Wait for a pending protocol layer reset. Called without sm->lock. */
static void sm5714_prl_reset_wait(struct sm5714 *sm)
{
	if (wait_for_completion_timeout(&sm->prl_done,
					msecs_to_jiffies(SM5714_PRL_RESET_TIMEOUT_MS)))
		return;
	dev_warn(sm->dev, "protocol layer reset not acknowledged\n");
	complete_all(&sm->prl_done);
}

/* Unmask VBUSPOK, ATTACH, DETACH; SRC_ADV_CHG, VBUS_0V; INT4 (as stock); CC_ABNORMAL. */
static const u8 sm5714_int_masks[SM5714_INT_REGS] = { 0xe6, 0xcf, 0xff, 0x08, 0x7f };

static int sm5714_init(struct tcpc_dev *tcpc)
{
	struct sm5714 *sm = tcpc_to_sm5714(tcpc);
	u8 intr[SM5714_INT_REGS];
	unsigned int val;
	int ret;

	mutex_lock(&sm->lock);

	ret = sm5714_check_awake(sm);
	if (ret)
		goto out;

	sm->pd_rx_on = false;
	sm->hard_reset = false;
	sm->tx_pending = false;
	sm->hrst_pending = false;
	sm->swap = SM5714_SWAP_NONE;
	sm->tx_next_id = 0;
	complete_all(&sm->prl_done);

	ret = regmap_write(sm->regmap, SM5714_REG_CORR_CNTL5, 0);
	if (ret)
		goto out;
	ret = regmap_write(sm->regmap, SM5714_REG_CORR_CNTL4, 0);
	if (ret)
		goto out;
	/* PD state survives an AP reboot: drop stale RX and release a blocked PRL. */
	ret = regmap_write(sm->regmap, SM5714_REG_RX_BUF_ST, SM5714_RX_BUF_ST_FLUSH);
	if (ret)
		goto out;
	ret = regmap_read(sm->regmap, SM5714_REG_PD_STATE3, &val);
	if (ret)
		goto out;
	if (val & SM5714_PD_STATE3_WAIT_RESET) {
		ret = regmap_write(sm->regmap, SM5714_REG_PD_CNTL4, SM5714_PD_CNTL4_RESET_DONE);
		if (ret)
			goto out;
	}

	ret = regmap_read(sm->regmap, SM5714_REG_CC_CNTL3, &val);
	if (ret)
		goto out;
	sm->cc_cntl3 = val;

	ret = regmap_bulk_read(sm->regmap, SM5714_REG_INT1, intr, sizeof(intr));
	if (ret)
		goto out;
	ret = regmap_bulk_write(sm->regmap, SM5714_REG_INT_MASK1, sm5714_int_masks,
				sizeof(sm5714_int_masks));
out:
	mutex_unlock(&sm->lock);
	return ret;
}

static int sm5714_get_vbus(struct tcpc_dev *tcpc)
{
	struct sm5714 *sm = tcpc_to_sm5714(tcpc);
	unsigned int val;
	int ret;

	ret = sm5714_awake(sm) ?: regmap_read(sm->regmap, SM5714_REG_STATUS1, &val);
	if (ret)
		return ret;

	/* VBUSPOK stays low while the charger's OTG boost drives VBUS (GTS9). */
	return (val & SM5714_INT1_VBUSPOK) || sm->vbus_on;
}

/*
 * TCPM asks only with Rp-default; then the BC1.2 result of the SM5714 MUIC
 * applies, as in stock (Rp 1.5/3.0 A and PD contracts take precedence).
 * The sink-bc12-completion-time-ms connector property lets BC1.2 finish.
 */
static int sm5714_get_current_limit(struct tcpc_dev *tcpc)
{
	union power_supply_propval val;
	struct power_supply *muic;
	int ma = 500;

	muic = power_supply_get_by_name("sm5714-muic");
	if (!muic)
		return ma;
	if (!power_supply_get_property(muic, POWER_SUPPLY_PROP_CURRENT_MAX, &val) &&
	    val.intval > 0)
		ma = val.intval / 1000;
	power_supply_put(muic);

	return ma;
}

/*
 * There is no per-pin CC readout; synthesise cc1/cc2 from the debounced
 * attach result. Ra is never reported: VCONN is not supported (see
 * sm5714_set_vconn()), and audio accessories are not supported either.
 */
static int sm5714_get_cc(struct tcpc_dev *tcpc, enum typec_cc_status *cc1,
			 enum typec_cc_status *cc2)
{
	struct sm5714 *sm = tcpc_to_sm5714(tcpc);
	enum typec_cc_status active = TYPEC_CC_OPEN, other = TYPEC_CC_OPEN;
	unsigned int st;
	int ret;

	ret = sm5714_awake(sm) ?: regmap_read(sm->regmap, SM5714_REG_CC_STATUS, &st);
	if (ret)
		return ret;

	switch (FIELD_GET(SM5714_CC_ATTACH_TYPE, st)) {
	case SM5714_CC_ATTACH_SOURCE:
		active = sm5714_partner_rp(st);
		/* With CC shorted to VBUS the Rp reading is meaningless; stock caps at 1.8 A. */
		if (active == TYPEC_CC_RP_3_0 && sm5714_cc_abnormal(sm))
			active = TYPEC_CC_RP_1_5;
		break;
	case SM5714_CC_ATTACH_SINK:
		active = TYPEC_CC_RD;
		break;
	case SM5714_CC_ATTACH_DEBUG:
	case SM5714_CC_ATTACH_DEBUG_ORI:
		/* INFERRED: debug accessory source, Rp on both pins */
		active = sm5714_partner_rp(st);
		other = active;
		break;
	default:
		break;
	}

	if (st & SM5714_CC_CABLE_FLIP) {
		*cc1 = other;
		*cc2 = active;
	} else {
		*cc1 = active;
		*cc2 = other;
	}
	return 0;
}

static int sm5714_force_role(struct sm5714 *sm, u8 cc_cntl1, u8 cc_cntl3)
{
	int ret = regmap_write(sm->regmap, SM5714_REG_CC_CNTL1, cc_cntl1);

	return ret ?: sm5714_write_cc_cntl3(sm, cc_cntl3);
}

static int __sm5714_set_cc(struct sm5714 *sm, enum typec_cc_status cc)
{
	unsigned int st, rp = sm5714_rp_field(cc);
	int ret;

	switch (cc) {
	case TYPEC_CC_OPEN:
		sm->swap = SM5714_SWAP_NONE;
		return sm5714_write_cc_cntl3(sm, SM5714_CC_CNTL3_OFF);
	case TYPEC_CC_RD:
		if (sm->swap == SM5714_SWAP_SRC_TO_SNK) {
			/* Stock: hold the attach state, then Rp -> Rd in place. */
			ret = sm5714_cc_hold(sm, SM5714_CC_HOLD_ON);
			return ret ?: sm5714_toggle_pull(sm);
		}
		ret = regmap_read(sm->regmap, SM5714_REG_CC_STATUS, &st);
		if (ret)
			return ret;
		/* Already attached as sink by the DRP toggle: forcing would detach. */
		if (FIELD_GET(SM5714_CC_ATTACH_TYPE, st) == SM5714_CC_ATTACH_SOURCE)
			return 0;
		return sm5714_force_role(sm, SM5714_CC_CNTL1_SNK, SM5714_CC_CNTL3_SNK);
	case TYPEC_CC_RP_DEF:
	case TYPEC_CC_RP_1_5:
	case TYPEC_CC_RP_3_0:
		if (sm->swap == SM5714_SWAP_SNK_TO_SRC) {
			/* Stock: Rd -> Rp in place, then release the hold. */
			sm->swap = SM5714_SWAP_NONE;
			ret = sm5714_toggle_pull(sm);
			if (!ret)
				ret = regmap_update_bits(sm->regmap, SM5714_REG_CC_CNTL1,
							 SM5714_CC_CNTL1_RP, rp);
			return ret ?: sm5714_cc_hold(sm, SM5714_CC_HOLD_RELEASE);
		}
		ret = regmap_read(sm->regmap, SM5714_REG_CC_STATUS, &st);
		if (ret)
			return ret;
		if (FIELD_GET(SM5714_CC_ATTACH_TYPE, st) == SM5714_CC_ATTACH_SINK) {
			/* Attached as source by the DRP toggle: change only the Rp level (GTS9). */
			return regmap_update_bits(sm->regmap, SM5714_REG_CC_CNTL1,
						  SM5714_CC_CNTL1_RP, rp);
		}
		return sm5714_force_role(sm, SM5714_CC_CNTL1_SRC | rp, SM5714_CC_CNTL3_SRC);
	default:
		return -EINVAL;
	}
}

static int sm5714_set_cc(struct tcpc_dev *tcpc, enum typec_cc_status cc)
{
	struct sm5714 *sm = tcpc_to_sm5714(tcpc);
	int ret;

	mutex_lock(&sm->lock);
	ret = sm5714_check_awake(sm) ?: __sm5714_set_cc(sm, cc);
	mutex_unlock(&sm->lock);
	return ret;
}

static int sm5714_start_toggling(struct tcpc_dev *tcpc, enum typec_port_type port_type,
				 enum typec_cc_status cc)
{
	struct sm5714 *sm = tcpc_to_sm5714(tcpc);
	struct tcpm_port *port;
	unsigned int val;
	bool attached = false;
	int ret;

	if (port_type == TYPEC_PORT_SNK)
		return sm5714_set_cc(tcpc, TYPEC_CC_RD);
	if (port_type == TYPEC_PORT_SRC)
		return sm5714_set_cc(tcpc, cc);

	mutex_lock(&sm->lock);
	ret = sm5714_check_awake(sm);
	if (ret)
		goto out;
	sm->swap = SM5714_SWAP_NONE;

	/* Stock detach sequence, then hand CC back to the hardware DRP toggle. */
	ret = regmap_clear_bits(sm->regmap, SM5714_REG_CC_CNTL7, SM5714_CC_CNTL7_DETACH);
	if (ret)
		goto out;
	ret = regmap_write(sm->regmap, SM5714_REG_PD_CNTL2, SM5714_PD_CNTL2_DETACH);
	if (ret)
		goto out;
	ret = regmap_read(sm->regmap, SM5714_REG_PD_STATE3, &val);
	if (ret)
		goto out;
	ret = regmap_write(sm->regmap, SM5714_REG_PD_CNTL4,
			   (val & SM5714_PD_STATE3_WAIT_RESET) ? SM5714_PD_CNTL4_RESET_DONE : 0);
	if (ret)
		goto out;
	ret = regmap_write(sm->regmap, SM5714_REG_CC_CNTL1,
			   SM5714_CC_CNTL1_DRP | sm5714_rp_field(cc));
	if (ret)
		goto out;
	/* Undo OPEN, forced roles and CC hold; 0x80 itself is left alone (stock). */
	if (sm->cc_cntl3 != SM5714_CC_CNTL3_EN) {
		ret = sm5714_write_cc_cntl3(sm, SM5714_CC_CNTL3_EN);
		if (ret)
			goto out;
	}
	/*
	 * After OPEN (force detach) the CC state machine stays disabled and
	 * 0x80 does not restart it: send it to Unattached.SNK, from where it
	 * toggles again, as the vendor sm5714_check_cc_state() does. The
	 * command bits clear themselves, CC_CNTL3 reads 0x80 again.
	 */
	ret = regmap_read(sm->regmap, SM5714_REG_PD_STATE0, &val);
	if (ret)
		goto out;
	if (FIELD_GET(SM5714_PD_STATE0_CC, val) == SM5714_CC_STATE_DISABLED) {
		ret = regmap_write(sm->regmap, SM5714_REG_CC_CNTL3, SM5714_CC_CNTL3_SNK);
		if (ret)
			goto out;
	}
	ret = regmap_read(sm->regmap, SM5714_REG_CC_STATUS, &val);
	if (ret)
		goto out;
	attached = FIELD_GET(SM5714_CC_ATTACH_TYPE, val) == SM5714_CC_ATTACH_SOURCE;
out:
	mutex_unlock(&sm->lock);

	/*
	 * A source that is still attached (TCPM detached on VBUS loss, or the
	 * attach predates this driver) raises no new ATTACH interrupt; report
	 * it like a toggling TCPC would. Only for a partner Rp: the DRP toggle
	 * latches phantom sinks while unplugged, and re-reporting those loops.
	 */
	port = READ_ONCE(sm->port);
	if (!ret && attached && port)
		tcpm_cc_change(port);
	return ret;
}

static int sm5714_set_polarity(struct tcpc_dev *tcpc, enum typec_cc_polarity polarity)
{
	/* The PHY picks the BMC pin itself (INFERRED); polarity would only select the VCONN pin. */
	return 0;
}

/*
 * Stock a52q never drives VCONN (no "vconn-en" in its DT): the supply may not
 * be wired, so CC_CNTL5 is left alone. get_cc() never reports Ra, so TCPM only
 * asks for VCONN after accepting a VCONN_Swap, which its core does not let a
 * port controller refuse; failing here keeps TCPM's VCONN role at sink
 * instead of claiming a VCONN it does not supply.
 */
static int sm5714_set_vconn(struct tcpc_dev *tcpc, bool on)
{
	return on ? -EOPNOTSUPP : 0;
}

static int sm5714_set_vbus(struct tcpc_dev *tcpc, bool on, bool charge)
{
	struct sm5714 *sm = tcpc_to_sm5714(tcpc);
	int ret;

	mutex_lock(&sm->lock);

	ret = sm5714_check_awake(sm);
	if (ret)
		goto out;

	/*
	 * TCPM keeps PD enabled only through a PR_Swap; detach and hard reset
	 * turn it off first. Dropping our power role with PD on starts a swap,
	 * which stock brackets with the CC hold bits so the role change does
	 * not look like a detach.
	 */
	if (!on && sm->pd_rx_on) {
		if (sm->vbus_on) {
			sm->swap = SM5714_SWAP_SRC_TO_SNK;
		} else if (sm->charge && !charge) {
			sm->swap = SM5714_SWAP_SNK_TO_SRC;
			ret = sm5714_cc_hold(sm, SM5714_CC_HOLD_ON);
			if (ret)
				goto out;
		}
	}

	if (on != sm->vbus_on) {
		/*
		 * The charger provides the VBUS supply and waits for our port
		 * power supply, so there is no device link to it (it is a
		 * post-init provider), and a managed one would close a cycle.
		 * Hold the supply only while sourcing: its module cannot be
		 * removed then, and an idle port keeps no pointer into a
		 * charger that may be unbound.
		 */
		if (on) {
			sm->vbus = regulator_get(sm->dev, "vbus");
			if (IS_ERR(sm->vbus)) {
				ret = PTR_ERR(sm->vbus);
				sm->vbus = NULL;
				goto out;
			}
			ret = regulator_enable(sm->vbus);
		} else {
			ret = regulator_disable(sm->vbus);
		}
		/* put after a disable, or after a failed enable */
		if (on == !!ret) {
			regulator_put(sm->vbus);
			sm->vbus = NULL;
		}
		if (ret) {
			dev_err(sm->dev, "failed to switch VBUS %s: %d\n", str_on_off(on), ret);
			goto out;
		}
		sm->vbus_on = on;
		/*
		 * VBUSPOK does not see our own boost, so no interrupt reports
		 * this change; get_vbus() reflects it. TCPM leaves SRC_ATTACHED
		 * only on a VBUS event.
		 */
		if (!sm->removing)
			tcpm_vbus_change(sm->port);
	}

	/* Stock freezes the CC state after removing VBUS. */
	if (!on && sm->swap == SM5714_SWAP_SRC_TO_SNK)
		ret = sm5714_cc_hold(sm, SM5714_CC_HOLD_FREEZE);

	sm->charge = charge;
out:
	mutex_unlock(&sm->lock);
	return ret;
}

static int sm5714_set_pd_rx(struct tcpc_dev *tcpc, bool on)
{
	struct sm5714 *sm = tcpc_to_sm5714(tcpc);
	unsigned int val;
	int ret;

	mutex_lock(&sm->lock);

	ret = sm5714_check_awake(sm);
	if (ret)
		goto out;

	if (!on) {
		sm->pd_rx_on = false;
		sm->tx_pending = false;
		ret = regmap_write(sm->regmap, SM5714_REG_PD_CNTL1, 0);
		if (!ret && sm->swap != SM5714_SWAP_NONE) {
			sm->swap = SM5714_SWAP_NONE;
			ret = sm5714_cc_hold(sm, SM5714_CC_HOLD_RELEASE);
		}
		goto out;
	}

	/*
	 * TCPM enables RX again after a soft reset (SNK_WAIT_CAPABILITIES):
	 * nothing to do. A protocol layer reset still in flight is waited
	 * for by the next transmit, not here, so Source_Capabilities can be
	 * answered sooner.
	 */
	if (sm->pd_rx_on && !sm->hard_reset) {
		ret = 0;
		goto out;
	}

	/*
	 * CC shorted to VBUS: asking for more than 5 V would put it on CC
	 * (stock restricts to PDO 1). Refusing PD makes TCPM settle for
	 * Type-C current at 5 V.
	 */
	if (sm->pwr_role == TYPEC_SINK && sm5714_cc_abnormal(sm)) {
		dev_warn(sm->dev, "CC shorted to VBUS, USB PD disabled\n");
		/*
		 * A contract from before, for example one that survived a
		 * reboot, may still hold VBUS above 5 V. Send one Hard Reset
		 * per attach so the source returns to vSafe5V. The PHY needs
		 * PD enabled for it (INFERRED); the signalling takes about
		 * 5 ms (tHardResetComplete).
		 */
		if (!sm->cc_short_reset) {
			sm->cc_short_reset = true;
			sm->hard_reset = true;
			sm->tx_next_id = 0;
			if (!regmap_write(sm->regmap, SM5714_REG_PD_CNTL1, SM5714_PD_CNTL1_SNK) &&
			    !regmap_set_bits(sm->regmap, SM5714_REG_PD_CNTL4,
					     SM5714_PD_CNTL4_HARD_RESET))
				usleep_range(5000, 6000);
			regmap_write(sm->regmap, SM5714_REG_PD_CNTL1, 0);
		}
		ret = -EIO;
		goto out;
	}

	ret = regmap_read(sm->regmap, SM5714_REG_PD_STATE3, &val);
	if (ret)
		goto out;
	if (sm->hard_reset || (val & SM5714_PD_STATE3_WAIT_RESET)) {
		ret = regmap_write(sm->regmap, SM5714_REG_PD_CNTL4, SM5714_PD_CNTL4_RESET_DONE);
		if (ret)
			goto out;
	}
	/* Stock resets the PRL at PE startup unless a hard reset already did. */
	if (!sm->hard_reset && !sm->pd_rx_on) {
		ret = sm5714_prl_reset_start(sm);
		if (ret)
			goto out;
	}
	sm->hard_reset = false;

	mutex_unlock(&sm->lock);
	sm5714_prl_reset_wait(sm);
	mutex_lock(&sm->lock);

	val = sm->pwr_role == TYPEC_SOURCE ? SM5714_PD_CNTL1_SRC : SM5714_PD_CNTL1_SNK;
	ret = sm5714_check_awake(sm) ?: regmap_write(sm->regmap, SM5714_REG_PD_CNTL1, val);
	if (!ret)
		sm->pd_rx_on = true;
out:
	mutex_unlock(&sm->lock);
	return ret;
}

static int sm5714_set_roles(struct tcpc_dev *tcpc, bool attached, enum typec_role role,
			    enum typec_data_role data)
{
	struct sm5714 *sm = tcpc_to_sm5714(tcpc);
	unsigned int val = 0;
	int ret;

	if (role == TYPEC_SOURCE)
		val |= SM5714_PD_CNTL2_SRC;
	if (data == TYPEC_HOST)
		val |= SM5714_PD_CNTL2_DFP;

	mutex_lock(&sm->lock);
	ret = sm5714_check_awake(sm) ?:
	      regmap_update_bits(sm->regmap, SM5714_REG_PD_CNTL2,
				 SM5714_PD_CNTL2_SRC | SM5714_PD_CNTL2_DFP, val);
	if (!ret)
		sm->pwr_role = role;
	mutex_unlock(&sm->lock);
	return ret;
}

static int sm5714_pd_transmit(struct tcpc_dev *tcpc, enum tcpm_transmit_type type,
			      const struct pd_message *msg, unsigned int negotiated_rev)
{
	struct sm5714 *sm = tcpc_to_sm5714(tcpc);
	u8 tx[sizeof(msg->header) + sizeof(msg->payload)];
	unsigned int cnt, id;
	int ret;

	switch (type) {
	case TCPC_TX_SOP:
	case TCPC_TX_SOP_PRIME:
	case TCPC_TX_SOP_PRIME_PRIME:
		break;
	case TCPC_TX_HARD_RESET:
		/* Completes on INT4.HCRST_DONE (INFERRED: "hard/cable reset done"). */
		mutex_lock(&sm->lock);
		sm->hrst_pending = true;
		ret = sm5714_check_awake(sm) ?:
		      regmap_set_bits(sm->regmap, SM5714_REG_PD_CNTL4, SM5714_PD_CNTL4_HARD_RESET);
		if (ret)
			sm->hrst_pending = false;
		mutex_unlock(&sm->lock);
		return ret;
	case TCPC_TX_BIST_MODE_2:
		/* Stock carrier mode sequence; there is no completion interrupt. */
		ret = sm5714_awake(sm) ?:
		      regmap_set_bits(sm->regmap, SM5714_REG_PD_CNTL2, SM5714_PD_CNTL2_BIST_CM2);
		if (ret)
			return ret;
		msleep(SM5714_BIST_CM2_MS);
		ret = regmap_clear_bits(sm->regmap, SM5714_REG_PD_CNTL2, SM5714_PD_CNTL2_BIST_CM2);
		if (!ret)
			tcpm_pd_transmit_complete(sm->port, TCPC_TX_SUCCESS);
		return ret;
	default:
		/* Cable Reset: PD_CNTL4 bit 1 exists but stock never used it. */
		return -EOPNOTSUPP;
	}

	cnt = pd_header_cnt_le(msg->header);
	id = pd_header_msgid_le(msg->header);

	mutex_lock(&sm->lock);

	ret = sm5714_check_awake(sm);
	if (ret)
		goto out;

	/*
	 * The PHY inserts the TX MessageID itself (INFERRED: stock always
	 * writes 0). TCPM restarts its counter at attach, PR_Swap and soft
	 * reset; mirror that with a PRL reset whenever TCPM's ID is not the
	 * one the PHY counter is at, and before every Soft_Reset (stock).
	 */
	if (type == TCPC_TX_SOP &&
	    (id != sm->tx_next_id ||
	     (!cnt && pd_header_type_le(msg->header) == PD_CTRL_SOFT_RESET))) {
		ret = sm5714_prl_reset_start(sm);
		if (ret)
			goto out;
	}

	mutex_unlock(&sm->lock);
	sm5714_prl_reset_wait(sm);
	mutex_lock(&sm->lock);

	/* TX_HEADER (0x60-0x61) and TX_PAYLOAD (0x62...) in one transfer */
	memcpy(tx, &msg->header, sizeof(msg->header));
	memcpy(&tx[sizeof(msg->header)], msg->payload, cnt * sizeof(msg->payload[0]));
	ret = sm5714_check_awake(sm) ?:
	      regmap_bulk_write(sm->regmap, SM5714_REG_TX_HEADER, tx,
				sizeof(msg->header) + cnt * sizeof(msg->payload[0]));
	if (ret)
		goto out;

	sm->tx_pending = true;
	sm->tx_sop = type == TCPC_TX_SOP;
	sm->tx_id = id;
	ret = regmap_write(sm->regmap, SM5714_REG_TX_REQ, SM5714_TX_REQ_SOP + 0x10 * type);
	if (ret)
		sm->tx_pending = false;
out:
	mutex_unlock(&sm->lock);
	return ret;
}

/*
 * Read the one message that RX_DONE reports and release the buffer, like
 * stock. Caller holds sm->lock.
 */
static void sm5714_receive(struct sm5714 *sm)
{
	struct pd_message msg = {};
	unsigned int sop, cnt, type;
	u8 rx[3];		/* RX_SRC, then RX_HEADER at 0x42-0x43 */
	int ret;

	ret = regmap_bulk_read(sm->regmap, SM5714_REG_RX_SRC, rx, sizeof(rx));
	sop = rx[0];
	memcpy(&msg.header, &rx[1], sizeof(msg.header));
	cnt = pd_header_cnt_le(msg.header);
	type = pd_header_type_le(msg.header);
	if (!ret && cnt)
		ret = regmap_bulk_read(sm->regmap, SM5714_REG_RX_PAYLOAD, msg.payload,
				       cnt * sizeof(msg.payload[0]));
	regmap_write(sm->regmap, SM5714_REG_RX_BUF, SM5714_RX_BUF_READ_DONE);
	/* Type 0 is reserved: an all-zero header is an empty buffer. */
	if (ret || !msg.header)
		return;

	/* 0 SOP, 1 SOP', 2 SOP''; drop the debug variants. */
	sop = FIELD_GET(SM5714_RX_SRC_SOP, sop);
	if (sop > TCPC_TX_SOP_PRIME_PRIME)
		return;

	/* Partner's PS_RDY ends a SRC->SNK swap: release the CC hold (stock). */
	if (sop == TCPC_TX_SOP && !cnt && type == PD_CTRL_PS_RDY &&
	    sm->swap == SM5714_SWAP_SRC_TO_SNK) {
		sm->swap = SM5714_SWAP_NONE;
		sm5714_cc_hold(sm, SM5714_CC_HOLD_RELEASE);
	}

	tcpm_pd_receive(sm->port, &msg, sop);

	/* Stock resets the PRL on a received Soft_Reset; that also flushes RX. */
	if (sop == TCPC_TX_SOP && !cnt && type == PD_CTRL_SOFT_RESET)
		sm5714_prl_reset_start(sm);
}

static irqreturn_t sm5714_irq(int irq, void *data)
{
	struct sm5714 *sm = data;
	/* INT1..5, INT_MASK1..5, STATUS1..5 in one transfer */
	u8 regs[SM5714_REG_STATUS5 - SM5714_REG_INT1 + 1];
	u8 *intr = regs, *status = &regs[SM5714_REG_STATUS1 - SM5714_REG_INT1];
	u8 *masks = &regs[SM5714_REG_INT_MASK1 - SM5714_REG_INT1];
	enum tcpm_transmit_status tx_status;
	bool hard_reset = false;

	mutex_lock(&sm->lock);

	if (sm->suspended) {
		/* Level IRQ: keep it masked until resume can reach the I2C bus. */
		disable_irq_nosync(irq);
		sm->irq_deferred = true;
		/*
		 * Before the noirq phase the core does not count this IRQ as a
		 * wakeup: abort the suspend so the event is serviced now.
		 */
		pm_wakeup_dev_event(sm->dev, 0, true);
		mutex_unlock(&sm->lock);
		return IRQ_HANDLED;
	}

	if (regmap_bulk_read(sm->regmap, SM5714_REG_INT1, regs, sizeof(regs))) {
		mutex_unlock(&sm->lock);
		return IRQ_NONE;
	}

	/*
	 * A controller reset (a surge, or SYS_CNTL) restores the interrupt
	 * masks to their power-on values: the latched events then mean
	 * nothing to TCPM, start over.
	 */
	if (memcmp(masks, sm5714_int_masks, SM5714_INT_REGS)) {
		mutex_unlock(&sm->lock);
		dev_warn(sm->dev, "controller was reset, reinitialising\n");
		tcpm_tcpc_reset(sm->port);
		return IRQ_HANDLED;
	}

	if (intr[3] & SM5714_INT4_PRL_RST_DONE)
		complete_all(&sm->prl_done);

	if (sm->tx_pending &&
	    (intr[3] & (SM5714_INT4_TX_DONE | SM5714_INT4_TX_DISCARD | SM5714_INT4_TX_SOP_ERR))) {
		sm->tx_pending = false;
		if (intr[3] & SM5714_INT4_TX_DONE) {
			tx_status = TCPC_TX_SUCCESS;
			if (sm->tx_sop)
				sm->tx_next_id = (sm->tx_id + 1) & PD_HEADER_ID_MASK;
		} else if (intr[3] & SM5714_INT4_TX_DISCARD) {
			tx_status = TCPC_TX_DISCARDED;
		} else {
			tx_status = TCPC_TX_FAILED;
		}
		tcpm_pd_transmit_complete(sm->port, tx_status);
	}

	if (sm->hrst_pending && (intr[3] & SM5714_INT4_HCRST_DONE)) {
		sm->hrst_pending = false;
		sm->hard_reset = true;
		sm->tx_next_id = 0;
		tcpm_pd_transmit_complete(sm->port, TCPC_TX_SUCCESS);
	}

	if (intr[3] & SM5714_INT4_HRST_RCVED) {
		sm->hard_reset = true;
		sm->tx_next_id = 0;
		if (sm->tx_pending) {
			sm->tx_pending = false;
			tcpm_pd_transmit_complete(sm->port, TCPC_TX_FAILED);
		}
		/* A35 stock honours it only while attached. */
		hard_reset = status[0] & SM5714_INT1_ATTACH;
	}

	/* A message that came with a Hard Reset belongs to the old session: drop it. */
	if ((intr[3] & SM5714_INT4_RX_DONE) && (intr[3] & SM5714_INT4_HRST_RCVED))
		regmap_write(sm->regmap, SM5714_REG_RX_BUF_ST, SM5714_RX_BUF_ST_FLUSH);
	else if (intr[3] & SM5714_INT4_RX_DONE)
		sm5714_receive(sm);

	if ((intr[4] & SM5714_INT5_CC_ABNORMAL) && (status[4] & SM5714_INT5_CC_ABNORMAL)) {
		dev_warn(sm->dev, "CC shorted to VBUS\n");
		/*
		 * Return a sink contract to vSafe5V: send Hard Reset and let TCPM
		 * run its hard reset flow. set_pd_rx() keeps PD off afterwards.
		 */
		if (sm->pd_rx_on && sm->pwr_role == TYPEC_SINK &&
		    !regmap_set_bits(sm->regmap, SM5714_REG_PD_CNTL4,
				     SM5714_PD_CNTL4_HARD_RESET)) {
			sm->hard_reset = true;
			sm->tx_next_id = 0;
			hard_reset = true;
		}
	}

	mutex_unlock(&sm->lock);

	if (hard_reset)
		tcpm_pd_hard_reset(sm->port);
	if (intr[0] & SM5714_INT1_DETACH) {
		mutex_lock(&sm->lock);
		sm->cc_short_reset = false;
		mutex_unlock(&sm->lock);
	}
	if ((intr[0] & (SM5714_INT1_ATTACH | SM5714_INT1_DETACH)) ||
	    (intr[1] & SM5714_INT2_SRC_ADV_CHG))
		tcpm_cc_change(sm->port);
	if ((intr[0] & SM5714_INT1_VBUSPOK) || (intr[1] & SM5714_INT2_VBUS_0V))
		tcpm_vbus_change(sm->port);

	return IRQ_HANDLED;
}

/* INT1..INT5 clear on read (INFERRED): keep debugfs from eating events. */
static bool sm5714_precious_reg(struct device *dev, unsigned int reg)
{
	return reg >= SM5714_REG_INT1 && reg < SM5714_REG_INT1 + SM5714_INT_REGS;
}

static const struct regmap_config sm5714_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0xff,
	.precious_reg = sm5714_precious_reg,
};

static int sm5714_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct typec_mux *mux;
	struct tcpm_port *port;
	struct sm5714 *sm;
	int ret;

	sm = devm_kzalloc(dev, sizeof(*sm), GFP_KERNEL);
	if (!sm)
		return -ENOMEM;

	sm->dev = dev;
	sm->irq = client->irq;
	ret = devm_mutex_init(dev, &sm->lock);
	if (ret)
		return ret;
	init_completion(&sm->prl_done);
	complete_all(&sm->prl_done);
	i2c_set_clientdata(client, sm);

	sm->regmap = devm_regmap_init_i2c(client, &sm5714_regmap_config);
	if (IS_ERR(sm->regmap))
		return PTR_ERR(sm->regmap);

	sm->tcpc.fwnode = device_get_named_child_node(dev, "connector");
	if (!sm->tcpc.fwnode)
		return dev_err_probe(dev, -ENODEV, "no connector node\n");

	/*
	 * tcpm_register_port() registers the port power supply before it
	 * looks up the mode mux. If that lookup defers, the power supply is
	 * removed again, while the charger may already have bound to it by
	 * name. Defer before TCPM until the mux (the SM5714 MUIC) exists.
	 */
	mux = fwnode_typec_mux_get(sm->tcpc.fwnode);
	if (IS_ERR(mux)) {
		ret = dev_err_probe(dev, PTR_ERR(mux), "no mode mux\n");
		goto err_put_fwnode;
	}
	typec_mux_put(mux);

	sm->tcpc.init = sm5714_init;
	sm->tcpc.get_vbus = sm5714_get_vbus;
	sm->tcpc.get_current_limit = sm5714_get_current_limit;
	sm->tcpc.get_cc = sm5714_get_cc;
	sm->tcpc.set_cc = sm5714_set_cc;
	sm->tcpc.start_toggling = sm5714_start_toggling;
	sm->tcpc.set_polarity = sm5714_set_polarity;
	sm->tcpc.set_vconn = sm5714_set_vconn;
	sm->tcpc.set_vbus = sm5714_set_vbus;
	sm->tcpc.set_pd_rx = sm5714_set_pd_rx;
	sm->tcpc.set_roles = sm5714_set_roles;
	sm->tcpc.pd_transmit = sm5714_pd_transmit;

	/* Acquires the role switch and mode mux from the connector graph; may defer. */
	port = tcpm_register_port(dev, &sm->tcpc);
	if (IS_ERR(port)) {
		ret = dev_err_probe(dev, PTR_ERR(port), "failed to register TCPM port\n");
		goto err_put_fwnode;
	}
	WRITE_ONCE(sm->port, port);

	ret = request_threaded_irq(sm->irq, NULL, sm5714_irq, IRQF_ONESHOT, dev_name(dev), sm);
	if (ret) {
		dev_err_probe(dev, ret, "failed to request IRQ\n");
		goto err_unreg_port;
	}

	/* Cable events must wake the system: the charger policy follows the port. */
	device_init_wakeup(dev, true);

	return 0;

err_unreg_port:
	tcpm_unregister_port(port);
err_put_fwnode:
	fwnode_handle_put(sm->tcpc.fwnode);
	return ret;
}

static void sm5714_remove(struct i2c_client *client)
{
	struct sm5714 *sm = i2c_get_clientdata(client);

	device_init_wakeup(&client->dev, false);
	free_irq(sm->irq, sm);
	/*
	 * tcpm_unregister_port() stops its worker before it resets the port:
	 * set_vbus() must not report the VBUS change to it any more.
	 */
	mutex_lock(&sm->lock);
	sm->removing = true;
	mutex_unlock(&sm->lock);
	/* Turns PD and VBUS off through the tcpc ops. */
	tcpm_unregister_port(sm->port);
	fwnode_handle_put(sm->tcpc.fwnode);

	/* Leave plain DRP toggling for a CC-only driver loaded after us. */
	regmap_clear_bits(sm->regmap, SM5714_REG_CC_CNTL7, SM5714_CC_CNTL7_DETACH);
	regmap_write(sm->regmap, SM5714_REG_CC_CNTL1, SM5714_CC_CNTL1_DRP);
	regmap_write(sm->regmap, SM5714_REG_CC_CNTL3, SM5714_CC_CNTL3_EN);
}

/*
 * End any PD contract on shutdown and reboot, unless a factory cable (RID)
 * is attached: open CC for tErrorRecovery so the source detaches and drops
 * VBUS, then soft-reset the controller like stock. It comes back as a sink
 * (CC_CNTL1 power-on value), the source attaches again at 5 V, where the
 * charger's shutdown input limit of 500 mA applies, and the next boot starts
 * without a contract. The soft reset alone keeps Rd on CC: a source stayed
 * at 9 V through it on the phone.
 */
static void sm5714_shutdown(struct i2c_client *client)
{
	struct sm5714 *sm = i2c_get_clientdata(client);
	unsigned int rid;

	disable_irq(sm->irq);
	if (regmap_read(sm->regmap, SM5714_REG_FACTORY, &rid) ||
	    (rid != SM5714_RID_OPEN && rid != SM5714_RID_MAX))
		return;
	if (!regmap_write(sm->regmap, SM5714_REG_CC_CNTL3, SM5714_CC_CNTL3_OFF))
		msleep(SM5714_ERROR_RECOVERY_MS);
	regmap_write(sm->regmap, SM5714_REG_SYS_CNTL, SM5714_SYS_CNTL_RESET);
}

/*
 * The IRQ is a level line on the TLMM and a wakeup source. During system
 * resume it can fire before the geni I2C controller, our parent, is resumed;
 * a failed read would leave the level asserted and re-fire in a storm. While
 * suspended the handler masks the line instead, and resume, which runs after
 * the parent has resumed, unmasks it so the latched event is serviced.
 */
static int sm5714_suspend(struct device *dev)
{
	struct sm5714 *sm = dev_get_drvdata(dev);

	mutex_lock(&sm->lock);
	sm->suspended = true;
	mutex_unlock(&sm->lock);

	if (device_may_wakeup(dev))
		enable_irq_wake(sm->irq);
	return 0;
}

static int sm5714_resume(struct device *dev)
{
	struct sm5714 *sm = dev_get_drvdata(dev);
	bool resync;

	if (device_may_wakeup(dev))
		disable_irq_wake(sm->irq);

	mutex_lock(&sm->lock);
	sm->suspended = false;
	resync = sm->resync;
	sm->resync = false;
	if (sm->irq_deferred) {
		sm->irq_deferred = false;
		enable_irq(sm->irq);
	}
	mutex_unlock(&sm->lock);

	/* TCPM saw failed ops (sm5714_check_awake()): start over from the CC state. */
	if (resync)
		tcpm_tcpc_reset(sm->port);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(sm5714_pm_ops, sm5714_suspend, sm5714_resume);

static const struct of_device_id sm5714_of_match[] = {
	{ .compatible = "siliconmitus,sm5714-cc" },
	{}
};
MODULE_DEVICE_TABLE(of, sm5714_of_match);

static struct i2c_driver sm5714_driver = {
	.driver = {
		.name = "sm5714-tcpc",
		.of_match_table = sm5714_of_match,
		.pm = pm_sleep_ptr(&sm5714_pm_ops),
	},
	.probe = sm5714_probe,
	.remove = sm5714_remove,
	.shutdown = sm5714_shutdown,
};
module_i2c_driver(sm5714_driver);

MODULE_DESCRIPTION("Silicon Mitus SM5714 USB Type-C and PD port controller");
MODULE_LICENSE("GPL");
