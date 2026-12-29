// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm SM7125 NPU Hexagon bring-up.
 * HFI layout and sequencing from Qualcomm's npu_v2 driver.
 * Copyright (c) 2018-2020, The Linux Foundation. All rights reserved.
 */

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/iommu.h>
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
#include <linux/rpmsg/qcom_glink.h>
#include <linux/sizes.h>
#include <linux/soc/qcom/mdt_loader.h>

#include <dt-bindings/power/qcom,rpmhpd.h>

/* Trial only: the first members of struct glink_ssr in drivers/rpmsg/qcom_glink_ssr.c. */
struct npu_glink_ssr {
	struct device *dev;
	struct rpmsg_endpoint *ept;
	struct notifier_block nb;
};

static int npu_is_rproc(struct device *dev, const void *data)
{
	return dev->class && !strcmp(dev->class->name, "remoteproc");
}

/*
 * Trial only. The CDSP has a GLINK edge to the NPU and must close it before
 * the next start. The kernel of the trial image has no
 * qcom_glink_ssr_notify_edge(), so call the one notifier of the CDSP edge.
 */
static void npu_notify_edge(const char *ssr_name, const char *label)
{
	struct device *cdsp, *rproc = NULL, *edge = NULL, *dev = NULL;
	struct npu_glink_ssr *ssr;

	cdsp = bus_find_device_by_name(&platform_bus_type, NULL, "8300000.remoteproc");
	if (cdsp)
		rproc = device_find_child(cdsp, NULL, npu_is_rproc);
	if (rproc)
		edge = device_find_child(rproc, "8300000.remoteproc:glink-edge", device_match_name);
	if (edge)
		dev = device_find_child(edge, "8300000.remoteproc:glink-edge.glink_ssr.-1.-1",
					device_match_name);
	ssr = dev ? dev_get_drvdata(dev) : NULL;
	if (ssr && ssr->dev == dev) {
		ssr->nb.notifier_call(&ssr->nb, 0, (void *)ssr_name);
		pr_info("9900000.remoteproc: CDSP told\n");
	} else {
		pr_err("9900000.remoteproc: no CDSP link\n");
	}
	put_device(dev);
	put_device(edge);
	put_device(rproc);
	put_device(cdsp);
}
#define qcom_glink_ssr_notify_edge npu_notify_edge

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
#define HFI_FW_GETCAPS		0x1005
#define HFI_PARAMS		8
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
	u32 params[HFI_PARAMS];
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
	struct npu_net *net;
	u32 off_tx;
};

static void npu_hfi_init(struct npu *npu)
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
	int i;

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

	regmap_write(npu->cc, CC_RSC_CTRL, 3);
	writel(0, npu->core + FW_STATUS);
	writel(0, npu->core + HOST_ADDR);
	writel(0, npu->core + FW_EVENT);
	writel(HOST_CLK_GATE, npu->core + HOST_STATUS);
	readl(npu->core + HOST_STATUS);
	__iowrite32_copy(npu->hfi, &table, sizeof(table) / sizeof(u32));
	writel(npu->hfi_addr, npu->core + HOST_ADDR);
	writel(HOST_CLK_GATE | HOST_ADDR_READY, npu->core + HOST_STATUS);
	readl(npu->core + HOST_STATUS);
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
static int npu_queue_limit(struct npu *npu, int index, u32 *packet, bool send, u32 limit)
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
	    len > limit || !IS_ALIGNED(len, 4))
		return -EPROTO;

	packet[0] = len;
	for (i = 4; i < len; i += 4)
		packet[i / 4] = readl(data + ((rd + i) % size));

	writel(len == used, &q->rx_req);
	writel((rd + len) % size, &q->rd);
	return readl(&q->tx_req) ? npu_ring(npu) : 0;
}

static int npu_queue(struct npu *npu, int index, u32 *packet, bool send)
{
	return npu_queue_limit(npu, index, packet, send, sizeof(struct hfi_reply));
}

/* HACK: one trusted detector fixture, root only. No general userspace ABI. */
static bool net_trial;
module_param(net_trial, bool, 0);

static const struct {
	const char *name;
	u32 size;
	u32 id;
} layout[] = {
	{ "weights", 0x53b000 }, { "scratch", 0x37b000 }, { "aco", 0xf000 },
	{ "0", 288000, 0 },
	{ "4788224", 32, 4788224 }, { "4919296", 32, 4919296 },
	{ "4329472", 1024, 4329472 }, { "4067328", 2304, 4067328 },
	{ "3805184", 12800, 3805184 }, { "3543040", 102400, 3543040 },
	{ "4657152", 12160, 4657152 }, { "3018752", 194560, 3018752 },
};

#define ACO		2
#define FIRST_IO	3

struct trial_buffer {
	struct npu *npu;
	void *cpu;
	dma_addr_t dma;
	u32 size;
	bool filled;
};

struct npu_net {
	struct dentry *dir;
	struct mutex lock;
	struct trial_buffer buf[ARRAY_SIZE(layout)];
	u32 addr[ARRAY_SIZE(layout)];
	u32 reply[1024];
	u32 log[2048];
	u32 log_bytes;
	int log_error;
	u32 handle;
	u32 version;
	enum { FILL, LOADED, EXECUTED, CLOSED } phase;
};

static bool guards_ok(struct npu_net *net)
{
	int i;

	dma_rmb();
	for (i = 0; i < ARRAY_SIZE(layout); i++) {
		struct trial_buffer *b = &net->buf[i];

		if (b->cpu && (memchr_inv(b->cpu, 0x5a, PAGE_SIZE) ||
			       memchr_inv(b->cpu + PAGE_SIZE + b->size, 0x5a, PAGE_SIZE)))
			return false;
	}
	return true;
}

static void net_free(struct npu *npu)
{
	struct npu_net *net = npu->net;
	int i;

	if (!net)
		return;
	if (!guards_ok(net))
		dev_err(npu->dev, "NPU fault: DMA guard changed\n");
	else
		dev_info(npu->dev, "DMA guards intact\n");
	for (i = 0; i < ARRAY_SIZE(layout); i++) {
		struct trial_buffer *b = &net->buf[i];

		if (b->cpu)
			dma_free_coherent(npu->dev, b->size + 2 * PAGE_SIZE, b->cpu, b->dma);
	}
	kfree(net);
	npu->net = NULL;
}

/* CONFIG_LOG has no response. Queue 5 carries binary events, not ULog text. */
static int net_logging(struct npu *npu, u32 mask)
{
	struct hfi_queue __iomem *q = &npu->hfi->queue[Q_HIGH];
	u32 cmd[] = { 24, 4, npu->off_tx++, 0xf, mask, mask };
	u32 rd, wr;
	int ret;

	ret = npu_queue(npu, Q_HIGH, cmd, true);
	if (ret)
		return ret;
	wr = readl(&q->wr);
	ret = readl_poll_timeout(&q->rd, rd, rd == wr || READ_ONCE(npu->fault),
				 100, 100000);
	return READ_ONCE(npu->fault) ? -EIO : ret;
}

static void net_drain(struct npu *npu)
{
	struct npu_net *net = npu->net;
	int budget = 48;

	while (!net->log_error && budget-- && !READ_ONCE(npu->fault)) {
		u32 *p = net->log + net->log_bytes / 4;
		int ret;

		ret = npu_queue_limit(npu, Q_LOG, p, false, sizeof(net->log) - net->log_bytes);
		if (ret == -EAGAIN)
			return;
		if (ret) {
			net->log_error = ret;
			return;
		}
		net->log_bytes += p[0];
	}
}

static int net_exchange(struct npu *npu, u32 *cmd, u32 expected)
{
	unsigned long left = msecs_to_jiffies(HFI_TIMEOUT_MS);
	struct npu_net *net = npu->net;
	u32 *r = net->reply;
	int ret, budget = 32;

	net->phase = CLOSED;
	r[0] = 0;
	if (READ_ONCE(npu->fault) || !guards_ok(net))
		return -EIO;
	dev_info(npu->dev, "network command %u tx %u\n", cmd[1], cmd[2]);
	npu->off_tx++;
	reinit_completion(&npu->response);
	dma_wmb();
	ret = npu_queue(npu, Q_APPS, cmd, true);
	if (ret)
		return ret;

	while (budget--) {
		if (READ_ONCE(npu->fault))
			return -EIO;
		net_drain(npu);
		ret = npu_queue_limit(npu, Q_RESPONSE, r, false, sizeof(net->reply));
		if (ret == -EAGAIN) {
			left = wait_for_completion_timeout(&npu->response, left);
			if (!left)
				return -ETIMEDOUT;
			continue;
		}
		if (ret)
			return ret;
		if (r[1] == HFI_NOTIFY || r[1] == HFI_POWER_DONE)
			continue;

		dev_info(npu->dev, "network reply %#x tx %u status %#x\n", r[1], r[3], r[2]);
		if (r[1] != expected || r[3] != cmd[2] || r[0] < 24 ||
		    (cmd[1] != 10 && r[0] != 24))
			return -EPROTO;
		if (READ_ONCE(npu->fault) || !guards_ok(net))
			return -EIO;
		/* Preserve a clean execute refusal for exactly one UNLOAD. */
		if (cmd[1] == 2 || (cmd[1] == 9 && r[2])) {
			ret = net_logging(npu, 0);
			if (ret)
				net->log_error = ret;
		}
		if (r[2]) {
			if (cmd[1] == 10 && r[5] == net->handle)
				net->phase = EXECUTED;
			return -EREMOTEIO;
		}
		if (cmd[1] == 9) {
			if (r[5] >> 16 != 1)
				return -EPROTO;
			net->handle = r[5];
			net->phase = LOADED;
		} else if (r[5] != net->handle) {
			return -EPROTO;
		} else if (cmd[1] == 10) {
			net->phase = EXECUTED;
		}
		return 0;
	}
	return -EPROTO;
}

static int net_command(struct npu *npu, u32 *cmd, size_t count)
{
	struct npu_net *net = npu->net;
	int i;

	if (count < 20 || cmd[0] != count || cmd[2] != npu->off_tx ||
	    cmd[3] != (cmd[1] == 9 ? 0x40 : 0))
		return -EINVAL;
	if (cmd[1] == 9 && net->phase == FILL && count == 420 &&
	    cmd[4] == 1 && cmd[5] == 0x77e0 && cmd[6] == net->addr[ACO] &&
	    cmd[7] == 38 && cmd[8] == 16) {
		for (i = 0; i < ARRAY_SIZE(layout); i++)
			if (!net->buf[i].filled)
				return -EINVAL;
		return net_exchange(npu, cmd, 0x10001);
	}
	if (net->phase != LOADED && net->phase != EXECUTED)
		return -EINVAL;
	if (cmd[4] != net->handle)
		return -EINVAL;
	if (cmd[1] == 2 && count == 20)
		return net_exchange(npu, cmd, 0x10002);
	if (cmd[1] != 10 || net->phase != LOADED || count != 96 || cmd[5] != 9)
		return -EINVAL;
	for (i = FIRST_IO; i < ARRAY_SIZE(layout); i++)
		if (cmd[2 * i] != net->addr[i] || cmd[2 * i + 1] != layout[i].id)
			return -EINVAL;
	return net_exchange(npu, cmd, 0x10006);
}

static ssize_t trial_write(struct file *file, const char __user *src, size_t count, loff_t *pos)
{
	struct trial_buffer *b = file->private_data;
	struct npu_net *net = b->npu->net;

	guard(mutex)(&net->lock);
	if (*pos || net->phase != FILL || count != b->size)
		return -EINVAL;
	b->filled = false;
	if (copy_from_user(b->cpu + PAGE_SIZE, src, count))
		return -EFAULT;
	b->filled = true;
	*pos += count;
	return count;
}

static ssize_t trial_read(struct file *file, char __user *dst, size_t count, loff_t *pos)
{
	struct trial_buffer *b = file->private_data;

	guard(mutex)(&b->npu->net->lock);
	dma_rmb();
	return simple_read_from_buffer(dst, count, pos, b->cpu + PAGE_SIZE, b->size);
}

static ssize_t command_write(struct file *file, const char __user *src, size_t count, loff_t *pos)
{
	struct npu *npu = file->private_data;
	u32 cmd[105];
	int ret;

	if (*pos || count > sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(cmd, src, count))
		return -EFAULT;
	guard(mutex)(&npu->net->lock);
	ret = net_command(npu, cmd, count);
	if (ret)
		return ret;
	*pos += count;
	return count;
}

static ssize_t reply_read(struct file *file, char __user *dst, size_t count, loff_t *pos)
{
	struct npu_net *net = file->private_data;

	guard(mutex)(&net->lock);
	return simple_read_from_buffer(dst, count, pos, net->reply, net->reply[0]);
}

static ssize_t log_read(struct file *file, char __user *dst, size_t count, loff_t *pos)
{
	struct npu *npu = file->private_data;
	struct npu_net *net = npu->net;

	guard(mutex)(&net->lock);
	if (!*pos) {
		net_drain(npu);
		if (net->log_error || readl(&npu->hfi->queue[Q_LOG].drops))
			dev_err(npu->dev, "NPU fault: incomplete firmware log\n");
	}
	return simple_read_from_buffer(dst, count, pos, net->log, net->log_bytes);
}

static ssize_t map_read(struct file *file, char __user *dst, size_t count, loff_t *pos)
{
	struct npu_net *net = file->private_data;

	return simple_read_from_buffer(dst, count, pos, net->addr, sizeof(net->addr));
}

static const struct debugfs_short_fops buffer_ops = { .read = trial_read, .write = trial_write };
static const struct debugfs_short_fops cmd_ops = { .write = command_write };
static const struct debugfs_short_fops reply_ops = { .read = reply_read };
static const struct debugfs_short_fops log_ops = { .read = log_read };
static const struct debugfs_short_fops map_ops = { .read = map_read };

static int net_start(struct npu *npu)
{
	struct iommu_domain *domain = iommu_get_domain_for_dev(npu->dev);
	struct npu_net *net;
	int i;

	if (!domain || !iommu_is_dma_domain(domain) ||
	    dma_set_mask_and_coherent(npu->dev, DMA_BIT_MASK(32)))
		return -ENODEV;

	net = kzalloc(sizeof(*net), GFP_KERNEL);
	if (!net)
		return -ENOMEM;
	npu->net = net;
	mutex_init(&net->lock);
	/* The stock library compiles for the generation in the top digit. */
	net->version = readl(npu->core);
	dev_info(npu->dev, "hardware version %#x\n", net->version);
	for (i = 0; i < ARRAY_SIZE(layout); i++) {
		struct trial_buffer *b = &net->buf[i];

		b->npu = npu;
		b->size = layout[i].size;
		b->cpu = dma_alloc_coherent(npu->dev, b->size + 2 * PAGE_SIZE,
					    &b->dma, GFP_KERNEL);
		if (!b->cpu)
			return -ENOMEM;
		memset(b->cpu, 0x5a, b->size + 2 * PAGE_SIZE);
		if (!IS_ALIGNED(b->dma, PAGE_SIZE) ||
		    b->dma > U32_MAX - b->size - 2 * PAGE_SIZE + 1)
			return -ERANGE;
		net->addr[i] = b->dma + PAGE_SIZE;
	}
	i = net_logging(npu, U32_MAX);
	if (i)
		return i;
	net->dir = debugfs_create_dir("a52q-npu-net", NULL);
	if (IS_ERR(net->dir))
		return PTR_ERR(net->dir);
	for (i = 0; i < ARRAY_SIZE(layout); i++)
		debugfs_create_file(layout[i].name, 0600, net->dir, &net->buf[i], &buffer_ops);
	debugfs_create_x32("version", 0400, net->dir, &net->version);
	debugfs_create_file("fwlog", 0400, net->dir, npu, &log_ops);
	debugfs_create_file("addresses", 0400, net->dir, net, &map_ops);
	debugfs_create_file("reply", 0400, net->dir, net, &reply_ops);
	debugfs_create_file("command", 0200, net->dir, npu, &cmd_ops);
	return 0;
}

static int npu_power_notify(struct npu *npu, bool on)
{
	u32 cmd[] = { sizeof(u32) * 6, HFI_POWER, on ? 1 : npu->off_tx, 0,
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

static int npu_get_caps(struct npu *npu)
{
	/* The parameters are only room for the answer. */
	u32 cmd[7 + HFI_PARAMS] = { sizeof(cmd), HFI_GET_PROPERTY, 2, 0,
				    HFI_FW_GETCAPS, HFI_PARAMS, 0 };
	unsigned long left = msecs_to_jiffies(HFI_TIMEOUT_MS);
	struct hfi_reply reply;
	int ret, budget = 32;

	reinit_completion(&npu->response);
	ret = npu_queue(npu, Q_APPS, cmd, true);
	if (ret)
		return ret;

	while (budget-- > 0) {
		left = wait_for_completion_timeout(&npu->response, left);
		if (!left)
			return -ETIMEDOUT;
		if (READ_ONCE(npu->fault))
			return -EIO;

		do {
			ret = npu_queue(npu, Q_RESPONSE, (u32 *)&reply, false);
			if (ret == -EAGAIN)
				break;
			if (ret)
				return ret;
			if (reply.type == HFI_NOTIFY || reply.type == HFI_POWER_DONE)
				continue;
			if (reply.type != HFI_PROPERTY_DONE || reply.id != cmd[2] ||
			    reply.status || reply.size < offsetof(struct hfi_reply, params) ||
			    reply.property != HFI_FW_GETCAPS || reply.network ||
			    !reply.count || reply.count > ARRAY_SIZE(reply.params) ||
			    reply.size != offsetof(struct hfi_reply, params) + 4 * reply.count)
				return -EPROTO;

			dev_info(npu->dev, "HFI caps words=%u %#x %#x\n",
				 reply.count, reply.params[0], reply.params[1]);
			if (net_trial && (reply.count != 8 || reply.params[0] != 0x2006 ||
					  reply.params[1] != 1 || memchr_inv(reply.params + 2, 0, 24)))
				return -EPROTO;
			return 0;
		} while (--budget > 0);
	}

	return -EPROTO;
}

static irqreturn_t npu_irq(int irq, void *data)
{
	struct npu *npu = data;
	u32 status;

	if (irq == npu->irq[IRQ_IPC]) {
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

	ret = npu_vote(npu, true);
	if (ret)
		goto unvote;

	/* Stock runs the NPU at turbo. Low SVS is unproven, even at the lowest rates. */
	ret = dev_pm_genpd_set_performance_state(npu->cx, RPMH_REGULATOR_LEVEL_TURBO);
	if (ret)
		goto unvote;
	ret = pm_runtime_resume_and_get(npu->cx);
	if (ret < 0)
		goto drop_level;
	ret = pm_runtime_resume_and_get(npu->gdsc);
	if (ret < 0)
		goto put_cx;

	/* Program CRC bypass for 16 XO cycles before selecting PLL0. */
	ret = clk_set_rate(clks[CLK_CAL].clk, 19200000);
	if (ret)
		goto put_core;
	ret = clk_prepare_enable(clks[CLK_CAL].clk);
	if (ret)
		goto put_core;
	clk_disable_unprepare(clks[CLK_CAL].clk);

	ret = clk_set_rate(clks[CLK_CORE].clk, npu->rates[0]);
	if (!ret)
		ret = clk_set_rate(clks[CLK_CAL].clk, npu->rates[1]);
	if (!ret)
		ret = clk_set_rate(clks[CLK_DSP].clk, npu->rates[2]);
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
	npu_hfi_init(npu);
	return 0;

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

	if (npu->net) {
		debugfs_remove(npu->net->dir);
		npu->net->dir = NULL;
	}
	if (npu->irqs_on) {
		if (!READ_ONCE(npu->fault))
			graceful = npu_quiesce(npu);
		npu_irqs(npu, false);
	}

	ret = qcom_pas_shutdown(NPU_PAS_ID);
	if (ret) {
		dev_err(npu->dev, "PAS shutdown failed %d, retaining power\n", ret);
		return ret;
	}

	npu->running = false;
	net_free(npu);
	if (graceful || READ_ONCE(npu->fault))
		dev_err(npu->dev, "forced PAS shutdown, handshake %d\n", graceful);
	else
		dev_info(npu->dev, "RSC shutdown CPC off PAS stopped\n");
	/* It must close its GLINK channels to the NPU before the next start. */
	qcom_glink_ssr_notify_edge("npu", "cdsp");
	module_put(THIS_MODULE);
	return 0;
}

static int npu_start(struct rproc *rproc)
{
	struct npu *npu = rproc->priv;
	u32 status;
	int ret;

	if (!try_module_get(THIS_MODULE))
		return -ENODEV;

	ret = qcom_pas_prepare_and_auth_reset(npu->pas);
	qcom_pas_metadata_release(npu->pas);
	if (ret) {
		module_put(THIS_MODULE);
		return ret;
	}

	npu->off_tx = 3;
	npu->running = true;
	ret = readl_poll_timeout(npu->core + FW_STATUS, status, status & FW_READY,
				 1000, 60 * USEC_PER_SEC);
	if (ret)
		goto stop;

	dev_info(npu->dev, "PAS 23 firmware ready\n");
	/*
	 * The firmware sets the bit before it is done with its own setup and
	 * has no later sign. Going on at once resets the SoC.
	 */
	usleep_range(10000, 11000);
	npu_irqs(npu, true);
	ret = npu_power_notify(npu, true);
	if (!ret)
		ret = npu_get_caps(npu);
	if (!ret && net_trial)
		ret = net_start(npu);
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
