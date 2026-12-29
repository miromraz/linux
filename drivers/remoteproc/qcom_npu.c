// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm SM7125 NPU Hexagon bring-up.
 * HFI layout and sequencing from Qualcomm's npu_v2 driver.
 * Copyright (c) 2018-2020, The Linux Foundation. All rights reserved.
 */

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/firmware/qcom/qcom_pas.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/iopoll.h>
#include <linux/mailbox_client.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/remoteproc.h>
#include <linux/sizes.h>
#include <linux/soc/qcom/mdt_loader.h>

#include <dt-bindings/power/qcom,rpmhpd.h>

#define NPU_PAS_ID		23
#define HFI_OFFSET		0x18000
#define FW_STATUS		0x100
#define FW_READY		BIT(3)
#define FW_PWR_DONE		BIT(16)
#define FW_PWR_ERROR		BIT(17)
#define HOST_STATUS		0x104
#define HOST_ADDR_READY		BIT(0)
#define HOST_CLK_GATE		BIT(2)
#define HOST_ADDR		0x108
#define FW_EVENT		0x10c

#define CC_RSC_CTRL		0x11c8
#define CC_GENERAL_OWNER	0x6030
#define CC_ERROR_STATUS		0x9010
#define CC_ERROR_CLEAR		0x901c
#define CC_GENERAL_STATUS	0x9050
#define CC_GENERAL_ENABLE	0x9058
#define CC_GENERAL_CLEAR	0x905c
#define RSC_SHUTDOWN		BIT(11)
#define RSC_BRINGUP		BIT(12)
#define RSC_MASK		(RSC_SHUTDOWN | RSC_BRINGUP)
#define TCSR_CPC_POWER		0x1700c

#define HFI_POWER		0x0b
#define HFI_GET_PROPERTY	0x0d
#define HFI_POWER_DONE		0x10007
#define HFI_PROPERTY_DONE	0x10009
#define HFI_NOTIFY		0x10010
#define HFI_FW_VERSION		0x1004
#define HFI_FW_GETCAPS		0x1005
#define HFI_PARAMS		8	/* what stock asks for */
#define HFI_QUEUE_TYPE		0x01010000
#define HFI_LOW_SVS		1
#define HFI_PRE			1
#define HFI_POST		2
#define HFI_TIMEOUT_MS		5000

enum {
	Q_HIGH,
	Q_APPS,
	Q_DSP,
	Q_RESPONSE,
	Q_DSP_RESPONSE,
	Q_LOG,
	NUM_QUEUES,
};

static const u32 queue_size[] = { 1024, 4096, 4096, 4096, 4096, 1024 };

struct hfi_queue {
	u32 active, offset, type, size;
	u32 packet_size, drops, rx_watermark, tx_watermark;
	u32 rx_req, tx_req, rx_irq, tx_irq;
	u32 rd, wr;
};

struct hfi_table {
	u32 version, size, first, stride, count, active;
	struct hfi_queue queue[NUM_QUEUES];
};

struct hfi_reply {
	u32 size, type, status, id, flags;
	u32 property, count, network;
	u32 params[8];
};

enum { IRQ_ERROR, IRQ_WDOG, IRQ_IPC, IRQ_GENERAL, NUM_IRQS };
enum { CLK_XO, CLK_CORE, CLK_CAL, CLK_CDC, CLK_DSP = 12, NUM_CLOCKS };

struct npu {
	struct device *dev;
	struct qcom_pas_context *pas;
	struct device *cx, *gdsc;
	struct clk_bulk_data clocks[NUM_CLOCKS];
	struct icc_bulk_data paths[3];
	unsigned long rates[3];
	struct regmap *cc, *tcsr;
	void __iomem *core;
	struct hfi_table __iomem *hfi;
	u32 hfi_addr;
	struct mbox_client client;
	struct mbox_chan *chan;
	int irq[NUM_IRQS];
	struct completion response;
	struct completion shutdown;
	bool fault;
	bool running;
	bool irqs_on;
	u32 id, ipcs;
};

/*
 * Trial only. Name each step before it runs and leave time to store the
 * line. A start with stop_after=N refuses step N+1 and unwinds.
 */
static uint stop_after;
module_param(stop_after, uint, 0600);

static int npu_step(struct npu *npu, unsigned int step, const char *what)
{
	if (stop_after && step > stop_after) {
		dev_info(npu->dev, "step %u not run\n", step);
		return -ECANCELED;
	}
	dev_info(npu->dev, "step %u %s\n", step, what);
	msleep(300);
	return 0;
}

static int npu_hfi_init(struct npu *npu)
{
	struct hfi_table table = {
		.version = 0x87654321,
		.size = sizeof(table),
		.first = offsetof(struct hfi_table, queue),
		.stride = sizeof(struct hfi_queue),
		.count = NUM_QUEUES,
		.active = NUM_QUEUES,
	};
	u32 offset = sizeof(table);
	int i, ret;

	for (i = 0; i < NUM_QUEUES; i++) {
		struct hfi_queue *q = &table.queue[i];

		q->active = 1;
		q->offset = offset;
		q->type = HFI_QUEUE_TYPE | i;
		q->size = queue_size[i];
		q->rx_watermark = 1;
		q->tx_watermark = 1;
		q->rx_req = 1;
		offset += q->size;
	}

	ret = npu_step(npu, 6, "auto ACK in the clock controller");
	if (ret)
		return ret;
	regmap_write(npu->cc, CC_RSC_CTRL, 3);
	ret = npu_step(npu, 7, "core registers");
	if (ret)
		return ret;
	writel(0, npu->core + FW_STATUS);
	writel(0, npu->core + HOST_ADDR);
	writel(0, npu->core + FW_EVENT);
	writel(HOST_CLK_GATE, npu->core + HOST_STATUS);
	readl(npu->core + HOST_STATUS);
	ret = npu_step(npu, 8, "HFI table in TCM");
	if (ret)
		return ret;
	__iowrite32_copy(npu->hfi, &table, sizeof(table) / sizeof(u32));
	writel(npu->hfi_addr, npu->core + HOST_ADDR);
	writel(HOST_CLK_GATE | HOST_ADDR_READY, npu->core + HOST_STATUS);
	readl(npu->core + HOST_STATUS);
	return 0;
}

static int npu_ring(struct npu *npu)
{
	int ret = mbox_send_message(npu->chan, NULL);

	if (ret < 0)
		return ret;

	mbox_client_txdone(npu->chan, 0);
	return 0;
}

/* Offsets are relative to the table. Never follow firmware-owned pointers. */
static int npu_queue(struct npu *npu, int index, u32 *packet, bool send)
{
	struct hfi_queue __iomem *q = &npu->hfi->queue[index];
	u32 size = queue_size[index], offset = sizeof(*npu->hfi);
	u32 rd = readl(&q->rd), wr = readl(&q->wr);
	u32 used = (wr - rd) & (size - 1);
	void __iomem *data;
	u32 len, i;

	for (i = 0; i < index; i++)
		offset += queue_size[i];

	if (readl(&q->offset) != offset || readl(&q->size) != size ||
	    readl(&q->type) != (HFI_QUEUE_TYPE | index) ||
	    rd >= size || wr >= size || !IS_ALIGNED(rd | wr, 4))
		return -EPROTO;

	data = (void __iomem *)npu->hfi + offset;
	if (send) {
		len = packet[0];
		if (len >= size - used)
			return -ENOSPC;

		for (i = 0; i < len; i += 4)
			writel(packet[i / 4], data + ((wr + i) % size));
		writel(0, &q->tx_req);
		writel((wr + len) % size, &q->wr);
		return readl(&q->rx_req) ? npu_ring(npu) : 0;
	}

	if (!used)
		return -EAGAIN;

	len = readl(data + rd);
	if (len < offsetof(struct hfi_reply, property) || len > used ||
	    len > sizeof(struct hfi_reply) || !IS_ALIGNED(len, 4))
		return -EPROTO;

	packet[0] = len;
	for (i = 4; i < len; i += 4)
		packet[i / 4] = readl(data + ((rd + i) % size));

	writel(len == used, &q->rx_req);
	writel((rd + len) % size, &q->rd);
	return readl(&q->tx_req) ? npu_ring(npu) : 0;
}

static int npu_power_notify(struct npu *npu, bool on)
{
	u32 cmd[] = { sizeof(u32) * 6, HFI_POWER, ++npu->id, 0,
		      on ? HFI_LOW_SVS : U32_MAX, on ? HFI_POST : HFI_PRE };
	u32 val = readl(npu->core + FW_STATUS);
	int ret;

	writel(val & ~(FW_PWR_DONE | FW_PWR_ERROR), npu->core + FW_STATUS);
	readl(npu->core + FW_STATUS);
	ret = npu_queue(npu, Q_HIGH, cmd, true);
	if (ret)
		return ret;

	ret = readl_poll_timeout(npu->core + FW_STATUS, val,
				 (val & FW_PWR_DONE) || READ_ONCE(npu->fault),
				 1000, HFI_TIMEOUT_MS * USEC_PER_MSEC);
	if (ret)
		return ret;

	return READ_ONCE(npu->fault) || (val & FW_PWR_ERROR) ? -EIO : 0;
}

/* Trial only. Log words of a queue, from byte POS on, never past the queue. */
static void npu_dump(struct npu *npu, void __iomem *data, u32 size, u32 pos, u32 len)
{
	u32 w[8], i, j;

	for (i = 0; i < min(len, 256U); i += sizeof(w)) {
		for (j = 0; j < 8; j++)
			w[j] = i + 4 * j < len ? readl(data + ((pos + i + 4 * j) % size)) : 0;
		dev_info(npu->dev, "word %2u: %08x %08x %08x %08x %08x %08x %08x %08x\n",
			 i / 4, w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7]);
	}
}

static void npu_queue_state(struct npu *npu, int index)
{
	struct hfi_queue __iomem *q = &npu->hfi->queue[index];

	dev_info(npu->dev, "queue %d offset=%u type=%#x size=%u rx_req=%u tx_req=%u rd=%u wr=%u\n",
		 index, readl(&q->offset), readl(&q->type), readl(&q->size),
		 readl(&q->rx_req), readl(&q->tx_req), readl(&q->rd), readl(&q->wr));
}

/*
 * Trial only. Log one response before judging it and take it off the queue,
 * whatever it is. A length that makes no sense empties the queue.
 */
static int npu_receive(struct npu *npu, struct hfi_reply *reply)
{
	struct hfi_queue __iomem *q = &npu->hfi->queue[Q_RESPONSE];
	u32 size = queue_size[Q_RESPONSE], offset = sizeof(*npu->hfi);
	u32 rd = readl(&q->rd), wr = readl(&q->wr);
	u32 used = (wr - rd) & (size - 1);
	void __iomem *data;
	u32 len, i;

	if (rd == wr)
		return -EAGAIN;

	for (i = 0; i < Q_RESPONSE; i++)
		offset += queue_size[i];
	data = (void __iomem *)npu->hfi + offset;

	npu_queue_state(npu, Q_RESPONSE);
	if (readl(&q->offset) != offset || readl(&q->size) != size ||
	    readl(&q->type) != (HFI_QUEUE_TYPE | Q_RESPONSE) ||
	    rd >= size || wr >= size || !IS_ALIGNED(rd | wr, 4)) {
		dev_info(npu->dev, "response queue header not as written\n");
		npu_dump(npu, data, size, 0, 256);
		return -EPROTO;
	}

	len = readl(data + rd);
	if (len < offsetof(struct hfi_reply, property) || len > used || !IS_ALIGNED(len, 4)) {
		dev_info(npu->dev, "response length %u of %u makes no sense\n", len, used);
		npu_dump(npu, data, size, rd, used);
		writel(1, &q->rx_req);
		writel(wr, &q->rd);
		return -EBADMSG;
	}

	npu_dump(npu, data, size, rd, len);
	memset(reply, 0, sizeof(*reply));
	for (i = 0; i < min_t(u32, len, sizeof(*reply)); i += 4)
		((u32 *)reply)[i / 4] = readl(data + ((rd + i) % size));

	writel(len == used, &q->rx_req);
	writel((rd + len) % size, &q->rd);
	return readl(&q->tx_req) ? npu_ring(npu) : 0;
}

/* Trial only. One question; true if the reply is complete and without error. */
static bool npu_ask(struct npu *npu, u32 property, u32 count, struct hfi_reply *reply)
{
	u32 cmd[7 + HFI_PARAMS] = { sizeof(u32) * (7 + count), HFI_GET_PROPERTY, ++npu->id, 0,
				    property, count, 0 };
	int ret, i, n;

	/* What is left of an earlier answer must not hide the next one. */
	for (n = 0; n < 32; n++) {
		ret = npu_receive(npu, reply);
		if (ret == -EAGAIN || ret == -EPROTO)
			break;
	}
	ret = npu_queue(npu, Q_APPS, cmd, true);
	dev_info(npu->dev, "asked id=%u property=%#x room=%u, sent %d\n", cmd[2], property, count, ret);
	if (ret)
		return false;

	for (i = 0; i < 100 && !READ_ONCE(npu->fault); i++) {
		wait_for_completion_timeout(&npu->response, msecs_to_jiffies(20));
		for (n = 0; n < 32; n++) {
			ret = npu_receive(npu, reply);
			if (ret == -EPROTO)
				return false;
			if (ret == -EAGAIN)
				break;
			if (ret || reply->type != HFI_PROPERTY_DONE || reply->id != cmd[2])
				continue;
			dev_info(npu->dev, "answer id=%u status=%#x size=%u count=%u, IPC interrupts %u\n",
				 reply->id, reply->status, reply->size, reply->count,
				 READ_ONCE(npu->ipcs));
			return !reply->status && reply->property == property && !reply->network &&
			       reply->count && reply->count <= HFI_PARAMS && READ_ONCE(npu->ipcs) &&
			       reply->size >= offsetof(struct hfi_reply, params) + 4 * reply->count;
		}
	}
	dev_info(npu->dev, "no answer id=%u, IPC interrupts %u\n", cmd[2], READ_ONCE(npu->ipcs));
	return false;
}

/*
 * Trial only. Ask like stock, with room for eight words, then for the
 * capabilities, then like the earlier trials. An answer that is not
 * understood is logged and does not end the start.
 */
static int npu_version(struct npu *npu)
{
	struct hfi_reply reply;
	int i;

	reinit_completion(&npu->response);
	if (npu_ask(npu, HFI_FW_VERSION, HFI_PARAMS, &reply))
		dev_info(npu->dev, "HFI version id=2 words=%u first=%#x\n",
			 reply.count, reply.params[0]);
	npu_ask(npu, HFI_FW_GETCAPS, HFI_PARAMS, &reply);
	npu_ask(npu, HFI_FW_VERSION, 0, &reply);
	for (i = 0; i < NUM_QUEUES; i++)
		npu_queue_state(npu, i);

	return READ_ONCE(npu->fault) ? -EIO : 0;
}

static irqreturn_t npu_irq(int irq, void *data)
{
	struct npu *npu = data;
	u32 status;

	if (irq == npu->irq[IRQ_IPC]) {
		WRITE_ONCE(npu->ipcs, npu->ipcs + 1);
		complete(&npu->response);
	} else if (irq == npu->irq[IRQ_GENERAL]) {
		regmap_read(npu->cc, CC_GENERAL_STATUS, &status);
		status &= RSC_MASK;
		regmap_write(npu->cc, CC_RSC_CTRL, 3);
		regmap_write(npu->cc, CC_GENERAL_CLEAR, status);
		if (status & RSC_SHUTDOWN)
			complete(&npu->shutdown);
	} else {
		if (irq == npu->irq[IRQ_ERROR]) {
			regmap_read(npu->cc, CC_ERROR_STATUS, &status);
			regmap_write(npu->cc, CC_ERROR_CLEAR, status);
		}
		WRITE_ONCE(npu->fault, true);
		complete(&npu->response);
		complete(&npu->shutdown);
		dev_err_ratelimited(npu->dev, "NPU fault IRQ %d\n", irq);
	}

	return IRQ_HANDLED;
}

static void npu_irqs(struct npu *npu, bool enable)
{
	u32 mask = enable ? RSC_MASK : 0;
	int i;

	if (enable) {
		regmap_write(npu->cc, CC_GENERAL_CLEAR, RSC_MASK);
	} else {
		for (i = 0; i < NUM_IRQS; i++)
			disable_irq(npu->irq[i]);
	}

	regmap_update_bits(npu->cc, CC_GENERAL_OWNER, RSC_MASK, mask);
	regmap_update_bits(npu->cc, CC_GENERAL_ENABLE, RSC_MASK, mask);
	if (enable) {
		for (i = 0; i < NUM_IRQS; i++)
			enable_irq(npu->irq[i]);
	} else {
		regmap_write(npu->cc, CC_GENERAL_CLEAR, RSC_MASK);
	}
	npu->irqs_on = enable;
}

static int npu_vote(struct npu *npu, bool enable)
{
	unsigned int bw = Bps_to_icc(100 * SZ_1M);
	int i;

	for (i = 0; i < ARRAY_SIZE(npu->paths); i++) {
		/* Keep the configuration path at the minimum nonzero vote. */
		npu->paths[i].avg_bw = enable ? (i == 2 ? 1 : bw) : 0;
		npu->paths[i].peak_bw = npu->paths[i].avg_bw;
	}

	return icc_bulk_set_bw(ARRAY_SIZE(npu->paths), npu->paths);
}

static int npu_prepare(struct rproc *rproc)
{
	struct npu *npu = rproc->priv;
	struct clk_bulk_data *clks = npu->clocks;
	int ret;

	if (npu->running)
		return -EBUSY;

	ret = npu_step(npu, 1, "bandwidth and CX TURBO, the level stock boots at");
	if (ret)
		return ret;
	ret = npu_vote(npu, true);
	if (ret)
		goto unvote;

	ret = dev_pm_genpd_set_performance_state(npu->cx, RPMH_REGULATOR_LEVEL_TURBO);
	if (ret)
		goto unvote;
	ret = pm_runtime_resume_and_get(npu->cx);
	if (ret < 0)
		goto drop_level;
	ret = npu_step(npu, 2, "core power domain");
	if (ret)
		goto put_cx;
	ret = pm_runtime_resume_and_get(npu->gdsc);
	if (ret < 0)
		goto put_cx;

	ret = npu_step(npu, 3, "CAL clock at XO, CRC bypass");
	if (ret)
		goto put_core;
	/* Program CRC bypass for 16 XO cycles before selecting PLL0. */
	ret = clk_set_rate(clks[CLK_CAL].clk, 19200000);
	if (ret)
		goto put_core;
	ret = clk_prepare_enable(clks[CLK_CAL].clk);
	if (ret)
		goto put_core;
	clk_disable_unprepare(clks[CLK_CAL].clk);

	ret = npu_step(npu, 4, "clock rates and PLLs");
	if (ret)
		goto put_core;
	ret = clk_set_rate(clks[CLK_CORE].clk, npu->rates[0]);
	if (!ret)
		ret = clk_set_rate(clks[CLK_CAL].clk, npu->rates[1]);
	if (!ret)
		ret = clk_set_rate(clks[CLK_DSP].clk, npu->rates[2]);
	if (ret)
		goto put_core;

	ret = npu_step(npu, 5, "all clocks on");
	if (ret)
		goto put_core;
	ret = clk_bulk_prepare_enable(NUM_CLOCKS, clks);
	if (ret)
		goto put_core;

	if (clk_get_rate(clks[CLK_CORE].clk) != npu->rates[0] ||
	    clk_get_rate(clks[CLK_CAL].clk) != npu->rates[1] ||
	    clk_get_rate(clks[CLK_DSP].clk) != npu->rates[2]) {
		clk_bulk_disable_unprepare(NUM_CLOCKS, clks);
		ret = -ERANGE;
		goto put_core;
	}

	dev_info(npu->dev, "clocks on core=%lu cal=%lu dsp=%lu\n",
		 npu->rates[0], npu->rates[1], npu->rates[2]);
	WRITE_ONCE(npu->fault, false);
	ret = npu_hfi_init(npu);
	if (!ret)
		return 0;
	clk_bulk_disable_unprepare(NUM_CLOCKS, clks);

put_core:
	pm_runtime_put_sync(npu->gdsc);
put_cx:
	pm_runtime_put_sync(npu->cx);
drop_level:
	dev_pm_genpd_set_performance_state(npu->cx, 0);
unvote:
	npu_vote(npu, false);
	return ret;
}

static int npu_unprepare(struct rproc *rproc)
{
	struct npu *npu = rproc->priv;
	int ret, err;

	qcom_pas_metadata_release(npu->pas);
	if (npu->running)
		return -EBUSY;

	dev_info(npu->dev, "power off next\n");
	msleep(300);
	clk_bulk_disable_unprepare(NUM_CLOCKS, npu->clocks);
	ret = pm_runtime_put_sync(npu->gdsc);
	err = pm_runtime_put_sync(npu->cx);
	if (ret >= 0)
		ret = err;
	err = dev_pm_genpd_set_performance_state(npu->cx, 0);
	if (ret >= 0)
		ret = err;
	err = npu_vote(npu, false);
	if (ret >= 0)
		ret = err;
	if (ret < 0)
		dev_err(npu->dev, "power release failed %d\n", ret);
	else
		dev_info(npu->dev, "clocks and votes released\n");
	return ret;
}

static int npu_load(struct rproc *rproc, const struct firmware *fw)
{
	struct npu *npu = rproc->priv;
	int ret;

	ret = npu_step(npu, 9, "PAS init_image, mem_setup, copy the segments");
	if (ret)
		return ret;
	if (qcom_mdt_get_size(fw) != npu->pas->mem_size)
		return -EINVAL;

	return qcom_mdt_pas_load(npu->pas, fw, rproc->firmware, NULL);
}

static int npu_quiesce(struct npu *npu)
{
	u32 val;
	int ret;

	regmap_write(npu->cc, CC_RSC_CTRL, 3);
	reinit_completion(&npu->shutdown);
	ret = npu_power_notify(npu, false);
	if (ret)
		return ret;
	if (!wait_for_completion_timeout(&npu->shutdown, msecs_to_jiffies(HFI_TIMEOUT_MS)))
		return -ETIMEDOUT;
	if (READ_ONCE(npu->fault))
		return -EIO;

	return regmap_read_poll_timeout(npu->tcsr, TCSR_CPC_POWER, val, !(val & BIT(0)),
					1000, HFI_TIMEOUT_MS * USEC_PER_MSEC);
}

static int npu_stop(struct rproc *rproc)
{
	struct npu *npu = rproc->priv;
	int ret, graceful = -EIO;

	dev_info(npu->dev, "stop begins\n");
	msleep(300);
	if (npu->irqs_on) {
		if (!READ_ONCE(npu->fault))
			graceful = npu_quiesce(npu);
		npu_irqs(npu, false);
	}

	dev_info(npu->dev, "PAS shutdown next\n");
	msleep(300);
	ret = qcom_pas_shutdown(NPU_PAS_ID);
	if (ret) {
		dev_err(npu->dev, "PAS shutdown failed %d, retaining power\n", ret);
		return ret;
	}

	npu->running = false;
	if (graceful || READ_ONCE(npu->fault))
		dev_err(npu->dev, "forced PAS shutdown, handshake %d\n", graceful);
	else
		dev_info(npu->dev, "RSC shutdown CPC off PAS stopped\n");
	module_put(THIS_MODULE);
	return 0;
}

/* Report every change of the firmware status, for 60 s at most. */
static int npu_watch(struct npu *npu)
{
	u32 old = ~0, status, cpc = 0;
	int i;

	for (i = 0; i < 6000; i++) {
		status = readl(npu->core + FW_STATUS);
		if (status != old)
			dev_info(npu->dev, "firmware status %#x after %d ms\n", status, i * 10);
		if (status & FW_READY)
			return 0;
		old = status;
		msleep(10);
	}
	regmap_read(npu->tcsr, TCSR_CPC_POWER, &cpc);
	dev_err(npu->dev, "firmware not ready, status %#x host %#x event %#x CPC %#x\n",
		status, readl(npu->core + HOST_STATUS), readl(npu->core + FW_EVENT), cpc);
	return -ETIMEDOUT;
}

static int npu_start(struct rproc *rproc)
{
	struct npu *npu = rproc->priv;
	int ret;

	ret = npu_step(npu, 10, "PAS auth_and_reset");
	if (ret)
		return ret;
	if (!try_module_get(THIS_MODULE))
		return -ENODEV;

	ret = qcom_pas_prepare_and_auth_reset(npu->pas);
	qcom_pas_metadata_release(npu->pas);
	if (ret) {
		module_put(THIS_MODULE);
		return ret;
	}

	npu->running = true;
	npu->id = 0;
	npu->ipcs = 0;
	dev_info(npu->dev, "auth_and_reset returned 0\n");
	ret = npu_step(npu, 11, "wait for the firmware");
	if (ret)
		goto stop;
	ret = npu_watch(npu);
	if (ret)
		goto stop;

	dev_info(npu->dev, "PAS 23 firmware ready\n");
	ret = npu_step(npu, 12, "interrupts on");
	if (ret)
		goto stop;
	npu_irqs(npu, true);
	ret = npu_step(npu, 13, "power message");
	if (!ret)
		ret = npu_power_notify(npu, true);
	if (!ret)
		ret = npu_step(npu, 14, "version message");
	if (!ret)
		ret = npu_version(npu);
	if (!ret)
		return 0;
stop:
	npu_stop(rproc);
	return ret;
}

static const struct rproc_ops npu_ops = {
	.prepare = npu_prepare,
	.load = npu_load,
	.start = npu_start,
	.stop = npu_stop,
	.unprepare = npu_unprepare,
};

static int npu_get_resources(struct platform_device *pdev, struct npu *npu)
{
	static const char * const names[] = {
		"xo", "core", "cal", "cal-cdc", "axi", "ahb", "dma", "rsc-xo",
		"s2p", "bwmon", "cal-perf", "bto", "dsp",
	};
	static const char * const rate_names[] = { "core", "cal", "dsp", NULL };
	struct dev_pm_opp_config config = {
		.clk_names = rate_names,
		.config_clks = dev_pm_opp_config_clks_simple,
	};
	const struct dev_pm_domain_attach_data pd_data = {
		.pd_flags = PD_FLAG_NO_DEV_LINK,
	};
	struct device *dev = &pdev->dev;
	struct dev_pm_domain_list *pds;
	struct platform_device *cc;
	struct device_node *node;
	struct dev_pm_opp *opp;
	unsigned long freq = 0;
	struct resource mem, *tcm;
	void __iomem *base;
	int ret, i;

	base = devm_platform_get_and_ioremap_resource(pdev, 0, &tcm);
	if (IS_ERR(base))
		return PTR_ERR(base);
	if (resource_size(tcm) != SZ_128K || upper_32_bits(tcm->end))
		return -EINVAL;

	npu->hfi = base + HFI_OFFSET;
	npu->hfi_addr = tcm->start + HFI_OFFSET;
	npu->core = devm_platform_ioremap_resource(pdev, 1);
	if (IS_ERR(npu->core))
		return PTR_ERR(npu->core);

	ret = of_reserved_mem_region_to_resource(dev->of_node, 0, &mem);
	if (ret)
		return ret;
	npu->pas = devm_qcom_pas_context_alloc(dev, NPU_PAS_ID, mem.start, resource_size(&mem));
	if (IS_ERR(npu->pas))
		return PTR_ERR(npu->pas);

	for (i = 0; i < NUM_CLOCKS; i++)
		npu->clocks[i].id = names[i];
	ret = devm_clk_bulk_get(dev, NUM_CLOCKS, npu->clocks);
	if (ret)
		return ret;

	/* Reuse the clock provider's regmap, never claim a second mapping. */
	node = of_parse_phandle(dev->of_node, "qcom,npucc", 0);
	if (!node)
		return -EINVAL;
	cc = of_find_device_by_node(node);
	of_node_put(node);
	if (!cc)
		return -EPROBE_DEFER;
	npu->cc = dev_get_regmap(&cc->dev, NULL);
	put_device(&cc->dev);
	if (!npu->cc)
		return -EPROBE_DEFER;

	npu->tcsr = syscon_regmap_lookup_by_phandle(dev->of_node, "qcom,tcsr");
	if (IS_ERR(npu->tcsr))
		return PTR_ERR(npu->tcsr);

	npu->paths[0].name = "npu-ddr";
	npu->paths[1].name = "dsp-ddr";
	npu->paths[2].name = "npu-cfg";
	ret = devm_of_icc_bulk_get(dev, ARRAY_SIZE(npu->paths), npu->paths);
	if (ret)
		return ret;

	ret = devm_pm_domain_attach_list(dev, &pd_data, &pds);
	if (ret != 2)
		return ret < 0 ? ret : -EINVAL;
	npu->cx = pds->pd_devs[0];
	npu->gdsc = pds->pd_devs[1];

	ret = devm_pm_opp_set_config(dev, &config);
	if (ret < 0)
		return ret;
	ret = devm_pm_opp_of_add_table(dev);
	if (ret)
		return ret;
	opp = dev_pm_opp_find_freq_ceil_indexed(dev, &freq, 0);
	if (IS_ERR(opp))
		return PTR_ERR(opp);
	for (i = 0; i < ARRAY_SIZE(npu->rates); i++)
		npu->rates[i] = dev_pm_opp_get_freq_indexed(opp, i);
	ret = dev_pm_opp_get_level(opp) == RPMH_REGULATOR_LEVEL_LOW_SVS ? 0 : -EINVAL;
	dev_pm_opp_put(opp);
	return ret;
}

static void npu_free_mbox(void *data)
{
	mbox_free_channel(data);
}

static int npu_probe(struct platform_device *pdev)
{
	static const char * const irqs[] = { "error", "wdog", "ipc", "general" };
	struct device *dev = &pdev->dev;
	const char *firmware;
	struct rproc *rproc;
	struct npu *npu;
	int ret, i;

	if (!qcom_pas_is_available())
		return -EPROBE_DEFER;

	ret = device_property_read_string(dev, "firmware-name", &firmware);
	if (ret)
		return ret;
	rproc = devm_rproc_alloc(dev, "sm7125-npu", &npu_ops, firmware, sizeof(*npu));
	if (!rproc)
		return -ENOMEM;

	rproc->auto_boot = false;
	rproc->recovery_disabled = true;
	npu = rproc->priv;
	npu->dev = dev;
	init_completion(&npu->response);
	init_completion(&npu->shutdown);
	ret = npu_get_resources(pdev, npu);
	if (ret)
		return dev_err_probe(dev, ret, "NPU resources unavailable\n");

	for (i = 0; i < NUM_IRQS; i++) {
		ret = platform_get_irq_byname(pdev, irqs[i]);
		if (ret < 0)
			return ret;
		npu->irq[i] = ret;
		ret = devm_request_irq(dev, npu->irq[i], npu_irq, IRQF_NO_AUTOEN,
				       dev_name(dev), npu);
		if (ret)
			return ret;
	}

	npu->client.dev = dev;
	npu->client.knows_txdone = true;
	npu->chan = mbox_request_channel(&npu->client, 0);
	if (IS_ERR(npu->chan))
		return dev_err_probe(dev, PTR_ERR(npu->chan), "no NPU doorbell\n");
	ret = devm_add_action_or_reset(dev, npu_free_mbox, npu->chan);
	if (ret)
		return ret;

	return devm_rproc_add(dev, rproc);
}

static const struct of_device_id npu_match[] = {
	{ .compatible = "qcom,sm7125-npu-pas" },
	{ }
};

static struct platform_driver npu_driver = {
	.probe = npu_probe,
	.driver = {
		.name = "qcom-sm7125-npu",
		.of_match_table = npu_match,
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(npu_driver);

MODULE_DESCRIPTION("Qualcomm SM7125 NPU remote processor");
MODULE_LICENSE("GPL");
