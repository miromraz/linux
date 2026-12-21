// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6797 sensor interface: master clocks and CSI-2 receiver.
 *
 * Each of the block's four timing generators drives one master clock pad,
 * divided from the CAMTG clock. The second interface's CSI-2 receiver takes
 * two lanes from the CSI1 analog block through to the interface's mux, which
 * feeds the camera DMA engines (CAMSV, and later the ISP pass 1).
 *
 * The register use follows what the vendor's camera library writes for the
 * Gemini PDA front camera. The analog and calibration values are not
 * documented publicly, so they are named by register and not by function.
 *
 * Copyright (c) 2026 Gemini PDA Mainline Project
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include <media/media-device.h>
#include <media/media-entity.h>
#include <media/v4l2-async.h>
#include <media/v4l2-device.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-mc.h>
#include <media/v4l2-subdev.h>

#define SENINF_TOP_CTRL			0x0000
#define SENINF_TOP_PCLK_EN		GENMASK(11, 10)
#define SENINF_TOP_MUX			0x0008
#define SENINF_TOP_MUX_SEL(n)		(GENMASK(3, 0) << (4 * (n)))
#define SENINF_TOP_CAM_MUX		0x0010
#define SENINF_TOP_CAM_MUX_SEL(n)	(GENMASK(3, 0) << (4 * (n)))

#define SENINF_CTRL(n)			(0x0200 + (n) * 0x1000)
#define SENINF_CTRL_EN			BIT(0)
#define SENINF_CTRL_SRC			GENMASK(15, 12)
#define SENINF_CTRL_SRC_NCSI2		8
#define SENINF_CTRL_PAD			GENMASK(30, 28)
#define SENINF_CTRL2(n)			(0x0204 + (n) * 0x1000)
#define SENINF_CTRL2_NCSI2_IP_EN	BIT(5)
#define SENINF_CTRL2_CSI2_IP_EN		BIT(6)

#define SENINF_TG_BASE(n)		(0x0600 + (n) * 0x1000)
#define SENINF_TG_PH_CNT		0x00
#define SENINF_TG_PH_CNT_PCEN		BIT(31)
#define SENINF_TG_PH_CNT_MCLK_EN	BIT(29)
#define SENINF_TG_PH_CNT_FALL_POL	BIT(2)
#define SENINF_TG_PH_CNT_CLK_SEL	GENMASK(1, 0)
#define SENINF_TG_PH_CNT_CLK_SEL_CAMTG	1
#define SENINF_TG_SEN_CK		0x04

#define SENINF_NCSI2(n)			(0x0700 + (n) * 0x1000)
#define NCSI2_CTL			0x00
#define NCSI2_CTL_LANES			GENMASK(4, 0)
#define NCSI2_CTL_HSRX_DET_EN		BIT(7)
#define NCSI2_CTL_ENABLE		(BIT(26) | BIT(4))
#define NCSI2_LNRD_TIMING		0x08
#define NCSI2_LNRD_SETTLE		GENMASK(15, 8)
#define NCSI2_DPCM			0x0c
#define NCSI2_INT_EN			0x10
#define NCSI2_INT_EN_ALL		0x80007fff
#define NCSI2_HSRX			0x38
#define NCSI2_HSRX_CAL_EN		GENMASK(4, 0)

#define SENINF_CAL(n)			(0x0838 + (n) * 0x1000)
#define CAL_CTL				0x00
#define CAL_CTL_EN			BIT(0)
#define CAL_CTL_START			BIT(2)
#define CAL_CFG				0x04
#define CAL_CFG_VAL			0x1541
#define CAL_STATUS0			0x0c
#define CAL_STATUS1			0x10

#define SENINF_MUX(n)			(0x0d00 + (n) * 0x1000)
#define MUX_CTRL			0x00
#define MUX_CTRL_EN			BIT(31)
#define MUX_CTRL_FULL_WR		GENMASK(29, 28)
#define MUX_CTRL_FULL_WR_VAL		2
#define MUX_CTRL_FIFO_FLUSH		GENMASK(27, 22)
#define MUX_CTRL_FIFO_FLUSH_VAL		0x1b
#define MUX_CTRL_FIFO_PUSH		GENMASK(21, 16)
#define MUX_CTRL_FIFO_PUSH_VAL		0x1f
#define MUX_CTRL_SRC			GENMASK(15, 12)
#define MUX_CTRL_POLARITY		GENMASK(10, 9)
#define MUX_CTRL_PIX_MODE		BIT(8)
#define MUX_SPARE			0x2c
#define MUX_SPARE_CLR			BIT(13)
#define MUX_CROP			0x3c
#define MUX_CROP_CLR			GENMASK(1, 0)

/* The analog blocks for the second interface's two lane pairs. */
#define MIPI_RX_CSI1A			0x0400
#define MIPI_RX_CSI1B			0x0600
#define MIPI_RX_CON00			0x00
#define MIPI_RX_CON00_BG_LPF_EN		BIT(2)
#define MIPI_RX_CON00_BG_CORE_EN	BIT(3)
#define MIPI_RX_CON00_SET		(BIT(6) | BIT(9) | BIT(12))
#define MIPI_RX_CON00_CLR		(BIT(0) | BIT(4) | BIT(5) | BIT(7) | \
					 BIT(8) | BIT(10))
#define MIPI_RX_CON00_L2_CKMODE_EN	BIT(11)
#define MIPI_RX_CON04			0x04
#define MIPI_RX_CON04_MASK		(GENMASK(10, 8) | GENMASK(14, 12))
#define MIPI_RX_CON04_VAL		((6 << 8) | (1 << 12))
#define MIPI_RX_LANE(n)			(0x18 + (n) * 4)
#define MIPI_RX_LANE_BW			(GENMASK(7, 6) | GENMASK(23, 22))
#define MIPI_RX_CON80			0x80
#define MIPI_RX_CON80_MASK		GENMASK(7, 4)

#define SENINF_NUM_TG			4
/* CAMTG runs at 48 MHz; the sensor wants half of it. */
#define SENINF_TG_MCLK_DIV		2
#define SENINF_TG_SEN_CK_VAL		(((SENINF_TG_MCLK_DIV - 1) << 16) | \
					 (SENINF_TG_MCLK_DIV / 2))

/* The second interface, on the CSI1 pads: the only receiver wired up. */
#define SENINF_RX_IF			1
#define SENINF_RX_LANES			2
/*
 * 14 ns at the 325 MHz the block runs at here, rounded up. The vendor
 * library computes it from a hard-coded 286 MHz, which gives 4; any value
 * from 5 to 40 delivered the same frames. How it relates to the D-PHY's
 * settle time is not documented, so it is not derived from the link frequency.
 */
#define SENINF_SETTLE			5

/*
 * Graph ports: 0 to 3 are the interfaces' CSI-2 inputs. The output port's
 * endpoint 0 goes to CAMSV0, endpoint 1 to the ISP pass 1 (CAM_A).
 */
#define SENINF_PORT_OUTPUT		4
#define SENINF_NUM_OUTPUTS		2

/*
 * The CAM mux inputs fed from this interface's mux: CAM_A's TG (0) and
 * CAMSV0 to CAMSV5 (2 to 7). Input 1 is CAM_B's TG, only used in twin mode.
 */
#define SENINF_CAM_MUX_INPUTS		(BIT(0) | GENMASK(7, 2))

#define SENINF_PAD_SINK			0
#define SENINF_PAD_SOURCE		1
#define SENINF_NUM_PADS			2

/* The largest frame tested; the limit of the hardware is not documented. */
#define SENINF_MAX_WIDTH		2592
#define SENINF_MAX_HEIGHT		1944

/* The sensor's mirror changes the Bayer order; the receiver does not mind. */
static const u32 seninf_mbus_codes[] = {
	MEDIA_BUS_FMT_SGRBG10_1X10,
	MEDIA_BUS_FMT_SRGGB10_1X10,
};

static const char * const seninf_clk_names[] = { "camsys", "seninf" };

struct mt6797_seninf;

struct seninf_mclk {
	struct clk_hw hw;
	struct mt6797_seninf *seninf;
	unsigned int tg;
};

/*
 * Freed with the last reference to v4l2_dev: the bound driver and every open
 * device node, the capture drivers' included, hold one.
 */
struct mt6797_seninf {
	struct device *dev;
	void __iomem *base;
	void __iomem *mipi_rx;
	/* The SENINF registers the clocks and the receiver share. */
	spinlock_t lock;
	struct clk_bulk_data clks[ARRAY_SIZE(seninf_clk_names)];
	struct seninf_mclk mclk[SENINF_NUM_TG];
	struct clk_hw_onecell_data *provider;

	struct media_device mdev;
	struct v4l2_device v4l2_dev;
	struct v4l2_async_notifier notifier;
	struct v4l2_async_connection *sensor_asc;
	struct v4l2_async_connection *output_asc[SENINF_NUM_OUTPUTS];
	struct v4l2_subdev sd;
	struct media_pad pads[SENINF_NUM_PADS];
};

static inline struct mt6797_seninf *sd_to_seninf(struct v4l2_subdev *sd)
{
	return container_of(sd, struct mt6797_seninf, sd);
}

/* Called with the lock held. */
static void seninf_update(struct mt6797_seninf *seninf, u32 reg, u32 mask,
			  u32 val)
{
	writel((readl(seninf->base + reg) & ~mask) | val, seninf->base + reg);
}

static void seninf_rx_update(void __iomem *reg, u32 mask, u32 val)
{
	writel((readl(reg) & ~mask) | val, reg);
}

/* -----------------------------------------------------------------------------
 * Master clocks
 */

static int seninf_mclk_enable(struct clk_hw *hw)
{
	struct seninf_mclk *mclk = container_of(hw, struct seninf_mclk, hw);
	struct mt6797_seninf *seninf = mclk->seninf;
	u32 tg = SENINF_TG_BASE(mclk->tg);
	unsigned long flags;

	spin_lock_irqsave(&seninf->lock, flags);
	seninf_update(seninf, SENINF_TOP_CTRL, SENINF_TOP_PCLK_EN,
		      SENINF_TOP_PCLK_EN);
	/*
	 * The interface must be enabled before its generator starts. Started
	 * the other way round, the pad does not carry a usable clock, and
	 * enabling the interface later does not cure it.
	 */
	seninf_update(seninf, SENINF_CTRL(mclk->tg), 0, SENINF_CTRL_EN);
	writel(SENINF_TG_SEN_CK_VAL, seninf->base + tg + SENINF_TG_SEN_CK);
	seninf_update(seninf, tg + SENINF_TG_PH_CNT,
		      SENINF_TG_PH_CNT_FALL_POL | SENINF_TG_PH_CNT_CLK_SEL,
		      FIELD_PREP(SENINF_TG_PH_CNT_CLK_SEL,
				 SENINF_TG_PH_CNT_CLK_SEL_CAMTG));
	/* The first generator's source selects the others' too. */
	seninf_update(seninf, SENINF_TG_BASE(0) + SENINF_TG_PH_CNT,
		      SENINF_TG_PH_CNT_CLK_SEL,
		      FIELD_PREP(SENINF_TG_PH_CNT_CLK_SEL,
				 SENINF_TG_PH_CNT_CLK_SEL_CAMTG));
	seninf_update(seninf, tg + SENINF_TG_PH_CNT, 0,
		      SENINF_TG_PH_CNT_PCEN | SENINF_TG_PH_CNT_MCLK_EN);
	spin_unlock_irqrestore(&seninf->lock, flags);

	return 0;
}

static void seninf_mclk_disable(struct clk_hw *hw)
{
	struct seninf_mclk *mclk = container_of(hw, struct seninf_mclk, hw);
	struct mt6797_seninf *seninf = mclk->seninf;
	unsigned long flags;

	spin_lock_irqsave(&seninf->lock, flags);
	seninf_update(seninf, SENINF_TG_BASE(mclk->tg) + SENINF_TG_PH_CNT,
		      SENINF_TG_PH_CNT_PCEN | SENINF_TG_PH_CNT_MCLK_EN, 0);
	seninf_update(seninf, SENINF_CTRL(mclk->tg), SENINF_CTRL_EN, 0);
	spin_unlock_irqrestore(&seninf->lock, flags);
}

static int seninf_mclk_is_enabled(struct clk_hw *hw)
{
	struct seninf_mclk *mclk = container_of(hw, struct seninf_mclk, hw);
	u32 val = readl(mclk->seninf->base + SENINF_TG_BASE(mclk->tg) +
			SENINF_TG_PH_CNT);

	return !!(val & SENINF_TG_PH_CNT_MCLK_EN);
}

static unsigned long seninf_mclk_recalc_rate(struct clk_hw *hw,
					     unsigned long parent_rate)
{
	return parent_rate / SENINF_TG_MCLK_DIV;
}

static const struct clk_ops seninf_mclk_ops = {
	.enable = seninf_mclk_enable,
	.disable = seninf_mclk_disable,
	.is_enabled = seninf_mclk_is_enabled,
	.recalc_rate = seninf_mclk_recalc_rate,
};

static int seninf_register_mclk(struct mt6797_seninf *seninf, unsigned int tg)
{
	static const struct clk_parent_data parent = { .fw_name = "camtg" };
	struct seninf_mclk *mclk = &seninf->mclk[tg];
	struct clk_init_data init = {
		.ops = &seninf_mclk_ops,
		.parent_data = &parent,
		.num_parents = 1,
	};
	char name[16];
	int ret;

	snprintf(name, sizeof(name), "seninf_mclk%u", tg);
	init.name = name;
	mclk->seninf = seninf;
	mclk->tg = tg;
	mclk->hw.init = &init;

	ret = devm_clk_hw_register(seninf->dev, &mclk->hw);
	if (ret)
		return ret;

	seninf->provider->hws[tg] = &mclk->hw;
	return 0;
}

/* -----------------------------------------------------------------------------
 * CSI-2 receiver
 */

static void seninf_mipi_rx_setup(struct mt6797_seninf *seninf, u32 block)
{
	void __iomem *base = seninf->mipi_rx + block;
	unsigned int i;

	/* D-PHY, with the clock lane on CSI1A's third lane. */
	seninf_rx_update(base + MIPI_RX_CON00,
			 MIPI_RX_CON00_CLR | MIPI_RX_CON00_L2_CKMODE_EN,
			 MIPI_RX_CON00_SET |
			 (block == MIPI_RX_CSI1A ? MIPI_RX_CON00_L2_CKMODE_EN : 0));
	seninf_rx_update(base + MIPI_RX_CON04, MIPI_RX_CON04_MASK,
			 MIPI_RX_CON04_VAL);
	/*
	 * The vendor's bandwidth setting of 1 gives link errors in one to three
	 * frames out of 100; 2 and 3 are worse and 0 gives none.
	 */
	for (i = 0; i < 3; i++)
		seninf_rx_update(base + MIPI_RX_LANE(i), MIPI_RX_LANE_BW, 0);
}

static void seninf_mipi_rx_set(struct mt6797_seninf *seninf, u32 bits, bool on)
{
	seninf_rx_update(seninf->mipi_rx + MIPI_RX_CSI1A + MIPI_RX_CON00, bits,
			 on ? bits : 0);
	seninf_rx_update(seninf->mipi_rx + MIPI_RX_CSI1B + MIPI_RX_CON00, bits,
			 on ? bits : 0);
}

static void seninf_rx_start(struct mt6797_seninf *seninf)
{
	void __iomem *ncsi2 = seninf->base + SENINF_NCSI2(SENINF_RX_IF);
	void __iomem *cal = seninf->base + SENINF_CAL(SENINF_RX_IF);
	void __iomem *mux = seninf->base + SENINF_MUX(SENINF_RX_IF);
	unsigned long flags;
	unsigned int i;
	u32 val;

	spin_lock_irqsave(&seninf->lock, flags);
	seninf_update(seninf, SENINF_CTRL(SENINF_RX_IF),
		      SENINF_CTRL_PAD | SENINF_CTRL_SRC,
		      SENINF_CTRL_EN |
		      FIELD_PREP(SENINF_CTRL_SRC, SENINF_CTRL_SRC_NCSI2));
	seninf_update(seninf, SENINF_CTRL2(SENINF_RX_IF),
		      SENINF_CTRL2_CSI2_IP_EN, SENINF_CTRL2_NCSI2_IP_EN);
	spin_unlock_irqrestore(&seninf->lock, flags);

	seninf_rx_update(seninf->mipi_rx + MIPI_RX_CSI1A + MIPI_RX_CON80,
			 MIPI_RX_CON80_MASK, 0);
	seninf_mipi_rx_setup(seninf, MIPI_RX_CSI1A);
	seninf_mipi_rx_setup(seninf, MIPI_RX_CSI1B);
	seninf_mipi_rx_set(seninf, MIPI_RX_CON00_BG_CORE_EN, true);
	usleep_range(30, 60);
	seninf_mipi_rx_set(seninf, MIPI_RX_CON00_BG_LPF_EN, true);
	usleep_range(1, 10);

	/* Offset calibration, with the sensor powered and its lanes idle. */
	seninf_rx_update(ncsi2 + NCSI2_HSRX, 0, NCSI2_HSRX_CAL_EN);
	seninf_rx_update(cal + CAL_CTL, 0, CAL_CTL_EN);
	writel(CAL_CFG_VAL, cal + CAL_CFG);
	seninf_rx_update(cal + CAL_CTL, 0, CAL_CTL_START);
	usleep_range(500, 600);
	dev_dbg(seninf->dev, "calibration %08x %08x\n",
		readl(cal + CAL_STATUS0), readl(cal + CAL_STATUS1));
	seninf_rx_update(cal + CAL_CTL, CAL_CTL_EN, 0);
	seninf_rx_update(ncsi2 + NCSI2_HSRX, NCSI2_HSRX_CAL_EN, 0);

	writel(FIELD_PREP(NCSI2_LNRD_SETTLE, SENINF_SETTLE),
	       ncsi2 + NCSI2_LNRD_TIMING);
	seninf_rx_update(ncsi2 + NCSI2_CTL, 0,
			 NCSI2_CTL_HSRX_DET_EN | NCSI2_CTL_ENABLE |
			 (BIT(SENINF_RX_LANES) - 1));
	writel(NCSI2_INT_EN_ALL, ncsi2 + NCSI2_INT_EN);
	writel(0, ncsi2 + NCSI2_DPCM);

	seninf_rx_update(mux + MUX_CTRL,
			 MUX_CTRL_FULL_WR | MUX_CTRL_FIFO_FLUSH |
			 MUX_CTRL_FIFO_PUSH | MUX_CTRL_SRC |
			 MUX_CTRL_POLARITY | MUX_CTRL_PIX_MODE,
			 MUX_CTRL_EN |
			 FIELD_PREP(MUX_CTRL_FULL_WR, MUX_CTRL_FULL_WR_VAL) |
			 FIELD_PREP(MUX_CTRL_FIFO_FLUSH, MUX_CTRL_FIFO_FLUSH_VAL) |
			 FIELD_PREP(MUX_CTRL_FIFO_PUSH, MUX_CTRL_FIFO_PUSH_VAL) |
			 FIELD_PREP(MUX_CTRL_SRC, SENINF_CTRL_SRC_NCSI2));
	seninf_rx_update(mux + MUX_SPARE, MUX_SPARE_CLR, 0);
	seninf_rx_update(mux + MUX_CROP, MUX_CROP_CLR, 0);

	spin_lock_irqsave(&seninf->lock, flags);
	/* This interface feeds its own mux, ... */
	seninf_update(seninf, SENINF_TOP_MUX, SENINF_TOP_MUX_SEL(SENINF_RX_IF),
		      SENINF_RX_IF << (4 * SENINF_RX_IF));
	/*
	 * ... and that mux feeds CAM_A's TG and every CAMSV input; the media
	 * links pick the one that captures. This is the routing that delivered
	 * frames to CAMSV0; the vendor library instead leaves this register at
	 * its reset value (input n from mux n) and routes the interface into
	 * mux 0 for CAM_A and mux 2 for CAMSV0 through the top mux.
	 */
	val = readl(seninf->base + SENINF_TOP_CAM_MUX);
	for (i = 0; i < 8; i++)
		if (SENINF_CAM_MUX_INPUTS & BIT(i))
			val = (val & ~SENINF_TOP_CAM_MUX_SEL(i)) |
			      (SENINF_RX_IF << (4 * i));
	writel(val, seninf->base + SENINF_TOP_CAM_MUX);
	spin_unlock_irqrestore(&seninf->lock, flags);
}

static void seninf_rx_stop(struct mt6797_seninf *seninf)
{
	void __iomem *ncsi2 = seninf->base + SENINF_NCSI2(SENINF_RX_IF);
	void __iomem *mux = seninf->base + SENINF_MUX(SENINF_RX_IF);

	seninf_rx_update(mux + MUX_CTRL, MUX_CTRL_EN, 0);
	seninf_rx_update(ncsi2 + NCSI2_CTL, NCSI2_CTL_LANES, 0);
	seninf_mipi_rx_set(seninf, MIPI_RX_CON00_BG_CORE_EN |
			   MIPI_RX_CON00_BG_LPF_EN, false);
}

/* -----------------------------------------------------------------------------
 * Subdev
 */

static struct v4l2_subdev *seninf_sensor(struct mt6797_seninf *seninf,
					 u32 *pad)
{
	struct media_pad *remote;

	remote = media_pad_remote_pad_unique(&seninf->pads[SENINF_PAD_SINK]);
	if (IS_ERR(remote))
		return ERR_CAST(remote);

	*pad = remote->index;
	return media_entity_to_v4l2_subdev(remote->entity);
}

static int seninf_enable_streams(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state, u32 pad,
				 u64 streams_mask)
{
	struct mt6797_seninf *seninf = sd_to_seninf(sd);
	struct v4l2_subdev *sensor;
	u32 sensor_pad;
	int ret;

	sensor = seninf_sensor(seninf, &sensor_pad);
	if (IS_ERR(sensor))
		return PTR_ERR(sensor);

	ret = pm_runtime_resume_and_get(seninf->dev);
	if (ret)
		return ret;

	/* The receiver calibrates with the sensor on and its lanes idle. */
	ret = v4l2_subdev_call(sensor, video, pre_streamon, 0);
	if (ret && ret != -ENOIOCTLCMD)
		goto put_seninf;

	seninf_rx_start(seninf);

	ret = v4l2_subdev_enable_streams(sensor, sensor_pad, BIT_ULL(0));
	if (ret)
		goto stop;

	return 0;

stop:
	seninf_rx_stop(seninf);
	v4l2_subdev_call(sensor, video, post_streamoff);
put_seninf:
	pm_runtime_put(seninf->dev);
	return ret;
}

static int seninf_disable_streams(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state, u32 pad,
				  u64 streams_mask)
{
	struct mt6797_seninf *seninf = sd_to_seninf(sd);
	struct v4l2_subdev *sensor;
	u32 sensor_pad;

	/* The sensor is gone if it was unbound while streaming. */
	sensor = seninf_sensor(seninf, &sensor_pad);
	if (!IS_ERR(sensor) &&
	    v4l2_subdev_disable_streams(sensor, sensor_pad, BIT_ULL(0)))
		dev_warn(seninf->dev, "the sensor did not stop\n");
	seninf_rx_stop(seninf);
	if (!IS_ERR(sensor))
		v4l2_subdev_call(sensor, video, post_streamoff);
	pm_runtime_put(seninf->dev);
	/*
	 * The receiver is off either way, and the core would keep the stream
	 * marked as enabled on an error.
	 */
	return 0;
}

static const struct v4l2_mbus_framefmt seninf_default_fmt = {
	.width = SENINF_MAX_WIDTH,
	.height = SENINF_MAX_HEIGHT,
	.code = MEDIA_BUS_FMT_SGRBG10_1X10,
	.field = V4L2_FIELD_NONE,
	.colorspace = V4L2_COLORSPACE_RAW,
};

static int seninf_init_state(struct v4l2_subdev *sd,
			     struct v4l2_subdev_state *state)
{
	*v4l2_subdev_state_get_format(state, SENINF_PAD_SINK) =
		seninf_default_fmt;
	*v4l2_subdev_state_get_format(state, SENINF_PAD_SOURCE) =
		seninf_default_fmt;
	return 0;
}

static bool seninf_has_code(u32 code)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(seninf_mbus_codes); i++)
		if (code == seninf_mbus_codes[i])
			return true;
	return false;
}

static int seninf_enum_mbus_code(struct v4l2_subdev *sd,
				 struct v4l2_subdev_state *state,
				 struct v4l2_subdev_mbus_code_enum *code)
{
	/* The source follows the sink. */
	if (code->pad == SENINF_PAD_SOURCE) {
		if (code->index)
			return -EINVAL;
		code->code = v4l2_subdev_state_get_format(state,
							  SENINF_PAD_SINK)->code;
		return 0;
	}

	if (code->index >= ARRAY_SIZE(seninf_mbus_codes))
		return -EINVAL;

	code->code = seninf_mbus_codes[code->index];
	return 0;
}

static int seninf_enum_frame_size(struct v4l2_subdev *sd,
				  struct v4l2_subdev_state *state,
				  struct v4l2_subdev_frame_size_enum *fse)
{
	const struct v4l2_mbus_framefmt *sink;

	if (fse->index)
		return -EINVAL;

	if (fse->pad == SENINF_PAD_SOURCE) {
		sink = v4l2_subdev_state_get_format(state, SENINF_PAD_SINK);
		if (fse->code != sink->code)
			return -EINVAL;
		fse->min_width = sink->width;
		fse->max_width = sink->width;
		fse->min_height = sink->height;
		fse->max_height = sink->height;
		return 0;
	}

	if (!seninf_has_code(fse->code))
		return -EINVAL;

	fse->min_width = 4;
	fse->max_width = SENINF_MAX_WIDTH;
	fse->min_height = 2;
	fse->max_height = SENINF_MAX_HEIGHT;
	return 0;
}

static int seninf_set_fmt(struct v4l2_subdev *sd,
			  const struct v4l2_subdev_client_info *ci,
			  struct v4l2_subdev_state *state,
			  struct v4l2_subdev_format *fmt)
{
	struct v4l2_mbus_framefmt *format = &fmt->format;

	/* The source follows the sink. */
	if (fmt->pad == SENINF_PAD_SOURCE)
		return v4l2_subdev_get_fmt(sd, state, fmt);

	if (fmt->which == V4L2_SUBDEV_FORMAT_ACTIVE &&
	    media_entity_is_streaming(&sd->entity))
		return -EBUSY;

	if (!seninf_has_code(format->code))
		format->code = seninf_mbus_codes[0];
	format->width = clamp_t(u32, ALIGN_DOWN(format->width, 4), 4,
				SENINF_MAX_WIDTH);
	format->height = clamp_t(u32, ALIGN_DOWN(format->height, 2), 2,
				 SENINF_MAX_HEIGHT);
	format->field = V4L2_FIELD_NONE;
	format->colorspace = V4L2_COLORSPACE_RAW;
	format->ycbcr_enc = V4L2_YCBCR_ENC_DEFAULT;
	format->quantization = V4L2_QUANTIZATION_DEFAULT;
	format->xfer_func = V4L2_XFER_FUNC_DEFAULT;

	*v4l2_subdev_state_get_format(state, SENINF_PAD_SINK) = *format;
	*v4l2_subdev_state_get_format(state, SENINF_PAD_SOURCE) = *format;
	return 0;
}

static const struct v4l2_subdev_video_ops seninf_video_ops = {
	.s_stream = v4l2_subdev_s_stream_helper,
};

static const struct v4l2_subdev_pad_ops seninf_pad_ops = {
	.enum_mbus_code = seninf_enum_mbus_code,
	.enum_frame_size = seninf_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.set_fmt = seninf_set_fmt,
	.link_validate = v4l2_subdev_link_validate_default,
	.enable_streams = seninf_enable_streams,
	.disable_streams = seninf_disable_streams,
};

static const struct v4l2_subdev_ops seninf_subdev_ops = {
	.video = &seninf_video_ops,
	.pad = &seninf_pad_ops,
};

static const struct v4l2_subdev_internal_ops seninf_internal_ops = {
	.init_state = seninf_init_state,
};

static int seninf_get_fwnode_pad(struct media_entity *entity,
				 struct fwnode_endpoint *endpoint)
{
	switch (endpoint->port) {
	case SENINF_RX_IF:
		return SENINF_PAD_SINK;
	case SENINF_PORT_OUTPUT:
		return SENINF_PAD_SOURCE;
	default:
		return -ENXIO;
	}
}

/* The receiver streams to one capture block at a time. */
static int seninf_link_setup(struct media_entity *entity,
			     const struct media_pad *local,
			     const struct media_pad *remote, u32 flags)
{
	struct media_link *link;

	if (!(local->flags & MEDIA_PAD_FL_SOURCE) ||
	    !(flags & MEDIA_LNK_FL_ENABLED))
		return 0;

	for_each_media_entity_data_link(entity, link)
		if (link->source == local && link->sink != remote &&
		    (link->flags & MEDIA_LNK_FL_ENABLED))
			return -EBUSY;
	return 0;
}

static const struct media_entity_operations seninf_entity_ops = {
	.link_setup = seninf_link_setup,
	.link_validate = v4l2_subdev_link_validate,
	.get_fwnode_pad = seninf_get_fwnode_pad,
};

/* -----------------------------------------------------------------------------
 * Graph
 */

static int seninf_notifier_bound(struct v4l2_async_notifier *notifier,
				 struct v4l2_subdev *sd,
				 struct v4l2_async_connection *asc)
{
	struct mt6797_seninf *seninf =
		container_of(notifier, struct mt6797_seninf, notifier);
	unsigned int i;
	u32 flags;
	int ret;

	if (asc == seninf->sensor_asc)
		return v4l2_create_fwnode_links_to_pad(sd,
				&seninf->pads[SENINF_PAD_SINK],
				MEDIA_LNK_FL_ENABLED | MEDIA_LNK_FL_IMMUTABLE);

	/* CAMSV0 captures by default; the ISP link is enabled instead. */
	flags = asc == seninf->output_asc[0] ? MEDIA_LNK_FL_ENABLED : 0;
	for (i = 0; i < sd->entity.num_pads; i++) {
		if (!(sd->entity.pads[i].flags & MEDIA_PAD_FL_SINK))
			continue;
		ret = v4l2_create_fwnode_links_to_pad(&seninf->sd,
						      &sd->entity.pads[i],
						      flags);
		if (ret)
			return ret;
	}
	return 0;
}

static int seninf_notifier_complete(struct v4l2_async_notifier *notifier)
{
	struct mt6797_seninf *seninf =
		container_of(notifier, struct mt6797_seninf, notifier);
	int ret;

	ret = v4l2_device_register_subdev_nodes(&seninf->v4l2_dev);
	if (ret)
		return ret;

	/* Complete again after a sub-device came back. */
	if (media_devnode_is_registered(seninf->mdev.devnode))
		return 0;

	return media_device_register(&seninf->mdev);
}

static const struct v4l2_async_notifier_operations seninf_notifier_ops = {
	.bound = seninf_notifier_bound,
	.complete = seninf_notifier_complete,
};

static int seninf_add_remote(struct mt6797_seninf *seninf, unsigned int port,
			     unsigned int id,
			     struct v4l2_async_connection **asc_out)
{
	struct v4l2_async_connection *asc;
	struct fwnode_handle *ep;

	ep = fwnode_graph_get_endpoint_by_id(dev_fwnode(seninf->dev), port, id,
					     0);
	if (!ep)
		return -ENODEV;

	asc = v4l2_async_nf_add_fwnode_remote(&seninf->notifier, ep,
					      struct v4l2_async_connection);
	fwnode_handle_put(ep);
	if (IS_ERR(asc))
		return PTR_ERR(asc);

	*asc_out = asc;
	return 0;
}

/* Refuse a sensor connection that seninf_rx_start() does not set up. */
static int seninf_check_endpoint(struct mt6797_seninf *seninf)
{
	struct v4l2_fwnode_endpoint vep = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	const struct v4l2_mbus_config_mipi_csi2 *csi2 = &vep.bus.mipi_csi2;
	struct device *dev = seninf->dev;
	struct fwnode_handle *ep;
	unsigned int i;
	int ret;

	ep = fwnode_graph_get_endpoint_by_id(dev_fwnode(dev), SENINF_RX_IF, 0,
					     0);
	if (!ep)
		return dev_err_probe(dev, -ENODEV, "no endpoint on port %u\n",
				     SENINF_RX_IF);

	ret = v4l2_fwnode_endpoint_parse(ep, &vep);
	fwnode_handle_put(ep);
	if (ret)
		return dev_err_probe(dev, ret, "port %u: not a CSI-2 D-PHY endpoint\n",
				     SENINF_RX_IF);

	if (csi2->num_data_lanes != SENINF_RX_LANES)
		return dev_err_probe(dev, -EINVAL,
				     "port %u: %u data lanes, only %u supported\n",
				     SENINF_RX_IF, csi2->num_data_lanes,
				     SENINF_RX_LANES);
	for (i = 0; i < SENINF_RX_LANES; i++)
		if (csi2->data_lanes[i] != i + 1)
			return dev_err_probe(dev, -EINVAL,
					     "port %u: lane reordering not supported\n",
					     SENINF_RX_IF);
	/* The clock lane comes first. */
	for (i = 0; i <= SENINF_RX_LANES; i++)
		if (csi2->lane_polarities[i])
			return dev_err_probe(dev, -EINVAL,
					     "port %u: inverted lanes not supported\n",
					     SENINF_RX_IF);
	return 0;
}

/*
 * The receiver needs the MIPI RX window and the graph. A device tree with
 * neither still gets the master clocks.
 */
static int seninf_rx_init(struct mt6797_seninf *seninf)
{
	struct platform_device *pdev = to_platform_device(seninf->dev);
	struct device *dev = seninf->dev;
	unsigned int i, outputs = 0;
	int ret;

	if (!fwnode_graph_get_endpoint_count(dev_fwnode(dev), 0))
		return 0;

	ret = seninf_check_endpoint(seninf);
	if (ret)
		return ret;

	seninf->mipi_rx = devm_platform_ioremap_resource_byname(pdev,
								"mipi-rx");
	if (IS_ERR(seninf->mipi_rx))
		return PTR_ERR(seninf->mipi_rx);

	v4l2_subdev_init(&seninf->sd, &seninf_subdev_ops);
	seninf->sd.dev = dev;
	seninf->sd.owner = THIS_MODULE;
	seninf->sd.internal_ops = &seninf_internal_ops;
	seninf->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	seninf->sd.entity.function = MEDIA_ENT_F_VID_IF_BRIDGE;
	seninf->sd.entity.ops = &seninf_entity_ops;
	seninf->sd.fwnode = dev_fwnode(dev);
	strscpy(seninf->sd.name, dev_name(dev), sizeof(seninf->sd.name));
	seninf->pads[SENINF_PAD_SINK].flags = MEDIA_PAD_FL_SINK |
					      MEDIA_PAD_FL_MUST_CONNECT;
	seninf->pads[SENINF_PAD_SOURCE].flags = MEDIA_PAD_FL_SOURCE;
	ret = media_entity_pads_init(&seninf->sd.entity, SENINF_NUM_PADS,
				     seninf->pads);
	if (ret)
		return ret;
	ret = v4l2_subdev_init_finalize(&seninf->sd);
	if (ret)
		return ret;
	ret = v4l2_device_register_subdev(&seninf->v4l2_dev, &seninf->sd);
	if (ret)
		return ret;

	v4l2_async_nf_init(&seninf->notifier, &seninf->v4l2_dev);
	seninf->notifier.ops = &seninf_notifier_ops;
	ret = seninf_add_remote(seninf, SENINF_RX_IF, 0, &seninf->sensor_asc);
	if (ret) {
		dev_err_probe(dev, ret, "no sensor on port %u\n",
			      SENINF_RX_IF);
		goto err_nf;
	}
	for (i = 0; i < SENINF_NUM_OUTPUTS; i++) {
		ret = seninf_add_remote(seninf, SENINF_PORT_OUTPUT, i,
					&seninf->output_asc[i]);
		if (ret == -ENODEV)
			continue;
		if (ret)
			goto err_nf;
		outputs++;
	}
	if (!outputs) {
		ret = dev_err_probe(dev, -ENODEV, "no endpoint on port %u\n",
				    SENINF_PORT_OUTPUT);
		goto err_nf;
	}
	ret = v4l2_async_nf_register(&seninf->notifier);
	if (ret)
		goto err_nf;

	return 0;

err_nf:
	v4l2_async_nf_cleanup(&seninf->notifier);
	return ret;
}

static void seninf_rx_exit(struct mt6797_seninf *seninf)
{
	if (!seninf->mipi_rx)
		return;

	v4l2_async_nf_unregister(&seninf->notifier);
	v4l2_async_nf_cleanup(&seninf->notifier);
	media_device_unregister(&seninf->mdev);
	v4l2_device_unregister(&seninf->v4l2_dev);
}

/* -----------------------------------------------------------------------------
 * Driver
 */

static int seninf_runtime_suspend(struct device *dev)
{
	struct mt6797_seninf *seninf = dev_get_drvdata(dev);

	clk_bulk_disable_unprepare(ARRAY_SIZE(seninf->clks), seninf->clks);
	return 0;
}

static int seninf_runtime_resume(struct device *dev)
{
	struct mt6797_seninf *seninf = dev_get_drvdata(dev);

	return clk_bulk_prepare_enable(ARRAY_SIZE(seninf->clks), seninf->clks);
}

static const struct dev_pm_ops seninf_pm_ops = {
	RUNTIME_PM_OPS(seninf_runtime_suspend, seninf_runtime_resume, NULL)
};

static void seninf_release(struct v4l2_device *v4l2_dev)
{
	struct mt6797_seninf *seninf =
		container_of(v4l2_dev, struct mt6797_seninf, v4l2_dev);

	v4l2_subdev_cleanup(&seninf->sd);
	media_entity_cleanup(&seninf->sd.entity);
	media_device_cleanup(&seninf->mdev);
	kfree(seninf);
}

static void seninf_put(void *data)
{
	struct mt6797_seninf *seninf = data;

	v4l2_device_unregister(&seninf->v4l2_dev);
	v4l2_device_put(&seninf->v4l2_dev);
}

static int seninf_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6797_seninf *seninf;
	unsigned int i;
	int ret;

	/* Not devm: a device node can stay open after the driver is unbound. */
	seninf = kzalloc_obj(*seninf);
	if (!seninf)
		return -ENOMEM;

	seninf->dev = dev;
	spin_lock_init(&seninf->lock);
	platform_set_drvdata(pdev, seninf);

	seninf->mdev.dev = dev;
	strscpy(seninf->mdev.model, "MT6797 sensor interface",
		sizeof(seninf->mdev.model));
	media_device_init(&seninf->mdev);
	seninf->v4l2_dev.mdev = &seninf->mdev;
	seninf->v4l2_dev.release = seninf_release;
	ret = v4l2_device_register(dev, &seninf->v4l2_dev);
	if (ret) {
		media_device_cleanup(&seninf->mdev);
		kfree(seninf);
		return ret;
	}
	ret = devm_add_action_or_reset(dev, seninf_put, seninf);
	if (ret)
		return ret;

	seninf->base = devm_platform_ioremap_resource_byname(pdev, "seninf");
	if (IS_ERR(seninf->base))
		return PTR_ERR(seninf->base);

	for (i = 0; i < ARRAY_SIZE(seninf->clks); i++)
		seninf->clks[i].id = seninf_clk_names[i];
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(seninf->clks), seninf->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get clocks\n");

	seninf->provider = devm_kzalloc(dev, struct_size(seninf->provider, hws,
							 SENINF_NUM_TG),
					GFP_KERNEL);
	if (!seninf->provider)
		return -ENOMEM;
	seninf->provider->num = SENINF_NUM_TG;

	/*
	 * Before the clocks register: with runtime PM on, the clock core
	 * resumes this device around every access to their registers.
	 */
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	for (i = 0; i < SENINF_NUM_TG; i++) {
		ret = seninf_register_mclk(seninf, i);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to register MCLK %u\n", i);
	}

	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get,
					  seninf->provider);
	if (ret)
		return ret;

	return seninf_rx_init(seninf);
}

static void seninf_remove(struct platform_device *pdev)
{
	seninf_rx_exit(platform_get_drvdata(pdev));
}

static const struct of_device_id seninf_of_match[] = {
	{ .compatible = "mediatek,mt6797-seninf" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, seninf_of_match);

static struct platform_driver seninf_driver = {
	.probe = seninf_probe,
	.remove = seninf_remove,
	.driver = {
		.name = "mt6797-seninf",
		.of_match_table = seninf_of_match,
		.pm = pm_ptr(&seninf_pm_ops),
	},
};
module_platform_driver(seninf_driver);

MODULE_DESCRIPTION("MediaTek MT6797 sensor interface");
MODULE_LICENSE("GPL");
