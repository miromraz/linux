// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm SM7150 NPU (neural processing unit) driver.
 *
 * Bring-up stage: power the NPU up at one of its power levels, read its
 * hardware version, boot the NPU firmware through the secure world (PAS)
 * and talk to it over the host IPC queues (loopback and firmware
 * properties). Networks cannot be loaded or run yet.
 *
 * The power sequence, clock list, power levels, firmware boot sequence and
 * IPC queue layout follow the downstream msm_npu driver and
 * sdmmagpie-npu.dtsi (Copyright (c) 2017-2019, The Linux Foundation).
 */

#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/seq_file.h>
#include <linux/soc/qcom/mdt_loader.h>
#include <linux/wait.h>

#include <dt-bindings/power/qcom,rpmhpd.h>

#define NPU_HW_VERSION		0x0

/* General purpose registers shared with the firmware */
#define NPU_GPR0_FW_STATUS	0x100	/* firmware -> host */
#define NPU_GPR1_HOST_CTRL	0x104	/* host -> firmware */
#define NPU_GPR2_HOST_VALUE	0x108	/* IPC area offset in the TCM */
#define NPU_GPR3_FW_EVENT	0x10c

#define FW_STATUS_MAIN_THREAD_READY	BIT(3)
#define FW_STATUS_SHUTDOWN_DONE		BIT(12)

#define HOST_CTRL_IPC_ADDRESS_READY	BIT(0)
#define HOST_CTRL_BOOT_ENABLE_CLK_GATE	BIT(2)

/* Interrupt registers of master 0 (the application processor) */
#define NPU_IPC_IRQ_OUT			0x1004
#define NPU_IPC_IRQ_IN_CTRL		0x1008
#define NPU_ERROR_IRQ_STATUS		0x1010
#define NPU_ERROR_IRQ_ENABLE		0x1018
#define NPU_ERROR_IRQ_CLEAR		0x101c
#define NPU_WDOG_IRQ_STATUS		0x1030
#define NPU_ERROR_IRQ_OWNER		0x7000
#define NPU_WDOG_IRQ_OWNER		0x7010

#define NPU_IPC_IRQ_RAISE		(BIT(4) | BIT(0))
#define NPU_ERROR_IRQ_MASK		0xe3
#define NPU_WDOG_IRQ_MASK		0x2

#define NPU_PAS_ID		23

/*
 * NPU -> DDR vote while the NPU is powered: what the downstream devbw node
 * votes from boot with its default "performance" governor (peak only).
 */
#define NPU_ICC_PEAK_KBPS	MBps_to_icc(6881)

/* Host IPC area in the TCM */
#define NPU_IPC_OFFSET		0x10000
#define NPU_QTBL_VERSION	0x87654321
#define NPU_QTBL_HDR_SIZE	24
#define NPU_QHDR_SIZE		56
#define NPU_NUM_QUEUES		6
#define NPU_QHDR_TYPE_TXRX	0x01010000

#define NPU_Q_CMD_HIGH		0
#define NPU_Q_APPS_EXEC		1
#define NPU_Q_APPS_RSP		3
#define NPU_Q_LOG		5

/* u32 word index of the queue header fields */
#define QHDR_START_OFFSET	1
#define QHDR_Q_SIZE		3
#define QHDR_RX_REQ		8
#define QHDR_TX_REQ		9
#define QHDR_READ_IDX		12
#define QHDR_WRITE_IDX		13

static const u32 npu_queue_sizes[NPU_NUM_QUEUES] = {
	1024, 4096, 4096, 4096, 4096, 1024,
};

/* Commands and their responses */
#define NPU_CMD_SHUTDOWN		0x7
#define NPU_CMD_LOOPBACK		0x8
#define NPU_CMD_GET_PROPERTY		0xc
#define NPU_MSG_LOOPBACK_DONE		0x10005
#define NPU_MSG_GET_PROPERTY_DONE	0x10008

#define NPU_SHUTDOWN_IMMEDIATE		0x1

#define NPU_PROP_FW_FIRST		0x1000	/* DCVS_MODE */
#define NPU_PROP_FW_LAST		0x1005	/* FW_GETCAPS */

#define NPU_CMD_TIMEOUT_MS	1000
#define NPU_MSG_MAX_SIZE	512

struct npu_cmd_hdr {
	u32 size;
	u32 type;
	u32 trans_id;
	u32 flags;
};

struct npu_msg_hdr {
	u32 size;
	u32 type;
	u32 status;
	u32 trans_id;
	u32 flags;
};

struct npu_cmd_u32 {
	struct npu_cmd_hdr hdr;
	u32 param;
};

struct npu_cmd_prop {
	struct npu_cmd_hdr hdr;
	u32 prop_id;
	u32 num_params;
	u32 network_hdl;
	u32 param;
};

struct npu_msg_prop {
	struct npu_msg_hdr hdr;
	u32 prop_id;
	u32 num_params;
	u32 network_hdl;
	u32 param;
};

/*
 * Highest power level used until the FMAX fuse is read: the downstream
 * driver caps the top level from a qfprom fuse that is not wired up here.
 */
#define NPU_MAX_LEVEL		3

struct npu_pwrlevel {
	unsigned long core_rate;	/* npu_core_clk_src */
	unsigned long cal_dp_rate;	/* cal_dp_clk_src */
	unsigned int cx_level;
};

/* qcom,npu-pwrlevels; CX corners from the npucc vdd_class tables */
static const struct npu_pwrlevel npu_pwrlevels[] = {
	{ 100000000, 300000000, RPMH_REGULATOR_LEVEL_LOW_SVS },
	{ 150000000, 400000000, RPMH_REGULATOR_LEVEL_SVS },
	{ 200000000, 466500000, RPMH_REGULATOR_LEVEL_SVS_L1 },
	{ 300000000, 600000000, RPMH_REGULATOR_LEVEL_NOM },
	{ 400000000, 700000000, RPMH_REGULATOR_LEVEL_TURBO },
};

/* Enabled before the firmware boots, in the downstream order */
static const char * const npu_core_clk_names[] = {
	"qdss", "armwic_core", "cal_dp", "cal_dp_cdc", "conf_noc_ahb",
	"comp_noc_axi", "core", "core_cti", "core_apb", "core_atb",
	"qtimer_core", "sleep", "bwmon", "perf_cnt", "bto_core",
};

/* Enabled only once the firmware is running */
static const char * const npu_fw_clk_names[] = {
	"cpc", "cpc_timer",
};

#define NPU_CLK_CAL_DP		2
#define NPU_CLK_CORE		6

struct qcom_npu {
	struct device *dev;
	void __iomem *core;
	void __iomem *tcm;
	struct clk_bulk_data core_clks[ARRAY_SIZE(npu_core_clk_names)];
	struct clk_bulk_data fw_clks[ARRAY_SIZE(npu_fw_clk_names)];
	struct icc_path *icc;
	int irqs[3];
	const char *fw_name;
	phys_addr_t mem_phys;
	size_t mem_size;
	struct dentry *debugfs;
	wait_queue_head_t wq;
	struct mutex lock;	/* protects everything below */
	unsigned int level;
	bool powered;
	bool fw_running;
	bool fw_error;		/* also set from the interrupt handler */
	u32 trans_id;
	u32 loopback_param;
	u32 msg[NPU_MSG_MAX_SIZE / 4];
	/* debugfs counters */
	u32 boots;
	u32 boot_us;
	u32 shutdowns;
	u32 shutdown_timeouts;
	u32 loopback_ok;
	u32 loopback_bad;
	u32 log_msgs;
	u32 stray_msgs;
	atomic_t ipc_irqs;
	atomic_t error_irqs;
	atomic_t wdog_irqs;
};

static int npu_set_rates(struct qcom_npu *npu, const struct npu_pwrlevel *lvl)
{
	int ret;

	ret = clk_set_rate(npu->core_clks[NPU_CLK_CORE].clk, lvl->core_rate);
	if (ret)
		return ret;

	return clk_set_rate(npu->core_clks[NPU_CLK_CAL_DP].clk,
			    lvl->cal_dp_rate);
}

static int npu_power_on(struct qcom_npu *npu)
{
	const struct npu_pwrlevel *lvl = &npu_pwrlevels[npu->level];
	int ret;

	if (npu->powered)
		return 0;

	/* NPU core GDSC */
	ret = pm_runtime_resume_and_get(npu->dev);
	if (ret)
		return ret;

	ret = dev_pm_genpd_set_performance_state(npu->dev, lvl->cx_level);
	if (ret)
		goto put_rpm;

	ret = icc_set_bw(npu->icc, 0, NPU_ICC_PEAK_KBPS);
	if (ret)
		goto drop_cx;

	/*
	 * Program the level's rates while the clocks are still off: enabling
	 * them first would run them at the previous level's rates under this
	 * level's CX corner.
	 */
	ret = npu_set_rates(npu, lvl);
	if (ret)
		goto drop_icc;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(npu->core_clks),
				      npu->core_clks);
	if (ret)
		goto drop_icc;

	npu->powered = true;

	return 0;

drop_icc:
	icc_set_bw(npu->icc, 0, 0);
drop_cx:
	dev_pm_genpd_set_performance_state(npu->dev, 0);
put_rpm:
	pm_runtime_put_sync(npu->dev);

	return ret;
}

static void npu_power_off(struct qcom_npu *npu)
{
	if (!npu->powered)
		return;

	clk_bulk_disable_unprepare(ARRAY_SIZE(npu->core_clks), npu->core_clks);
	icc_set_bw(npu->icc, 0, 0);
	dev_pm_genpd_set_performance_state(npu->dev, 0);
	pm_runtime_put_sync(npu->dev);
	npu->powered = false;
}

static int npu_set_level(struct qcom_npu *npu, unsigned int level)
{
	const struct npu_pwrlevel *cur = &npu_pwrlevels[npu->level];
	const struct npu_pwrlevel *lvl = &npu_pwrlevels[level];
	int ret;

	if (!npu->powered) {
		npu->level = level;
		return 0;
	}

	/* Raise the CX corner before the clocks, drop it after them */
	if (level > npu->level) {
		ret = dev_pm_genpd_set_performance_state(npu->dev,
							 lvl->cx_level);
		if (ret)
			return ret;
	}

	ret = npu_set_rates(npu, lvl);
	if (ret) {
		npu_set_rates(npu, cur);
		dev_pm_genpd_set_performance_state(npu->dev, cur->cx_level);
		return ret;
	}

	if (level < npu->level)
		dev_pm_genpd_set_performance_state(npu->dev, lvl->cx_level);

	npu->level = level;

	return 0;
}

/* The TCM only takes 32-bit accesses */
static void __iomem *npu_qhdr(struct qcom_npu *npu, unsigned int q,
			      unsigned int field)
{
	return npu->tcm + NPU_IPC_OFFSET + NPU_QTBL_HDR_SIZE +
	       q * NPU_QHDR_SIZE + field * 4;
}

static void npu_ipc_init(struct qcom_npu *npu)
{
	void __iomem *tbl = npu->tcm + NPU_IPC_OFFSET;
	u32 start = NPU_QTBL_HDR_SIZE + NPU_NUM_QUEUES * NPU_QHDR_SIZE;
	unsigned int q, i;

	writel(NPU_QTBL_VERSION, tbl);
	writel(start, tbl + 4);
	writel(NPU_QTBL_HDR_SIZE, tbl + 8);
	writel(NPU_QHDR_SIZE, tbl + 12);
	writel(NPU_NUM_QUEUES, tbl + 16);
	writel(NPU_NUM_QUEUES, tbl + 20);

	for (q = 0; q < NPU_NUM_QUEUES; q++) {
		for (i = 0; i < NPU_QHDR_SIZE / 4; i++)
			writel(0, npu_qhdr(npu, q, i));
		writel(1, npu_qhdr(npu, q, 0));		/* active */
		writel(start, npu_qhdr(npu, q, QHDR_START_OFFSET));
		writel(q | NPU_QHDR_TYPE_TXRX, npu_qhdr(npu, q, 2));
		writel(npu_queue_sizes[q], npu_qhdr(npu, q, QHDR_Q_SIZE));
		writel(1, npu_qhdr(npu, q, 6));		/* rx watermark */
		writel(1, npu_qhdr(npu, q, 7));		/* tx watermark */
		writel(1, npu_qhdr(npu, q, QHDR_RX_REQ)); /* queue empty */
		start += npu_queue_sizes[q];
	}
}

static void npu_ring(struct qcom_npu *npu)
{
	writel(NPU_IPC_IRQ_RAISE, npu->core + NPU_IPC_IRQ_IN_CTRL);
}

static int npu_queue_write(struct qcom_npu *npu, unsigned int q,
			   const void *data)
{
	const u32 *pkt = data;
	u32 size = pkt[0];
	u32 start = readl(npu_qhdr(npu, q, QHDR_START_OFFSET));
	u32 qsize = readl(npu_qhdr(npu, q, QHDR_Q_SIZE));
	u32 r = readl(npu_qhdr(npu, q, QHDR_READ_IDX));
	u32 w = readl(npu_qhdr(npu, q, QHDR_WRITE_IDX));
	void __iomem *body = npu->tcm + NPU_IPC_OFFSET + start;
	u32 space, i;

	if (r >= qsize || w >= qsize || r % 4 || w % 4)
		return -EIO;

	/* Keep one word free, so that a full queue never looks empty */
	space = w >= r ? qsize - (w - r) : r - w;
	if (space <= size) {
		writel(1, npu_qhdr(npu, q, QHDR_TX_REQ));
		return -ENOSPC;
	}

	writel(0, npu_qhdr(npu, q, QHDR_TX_REQ));
	for (i = 0; i < size / 4; i++) {
		writel(pkt[i], body + w);
		w = (w + 4) % qsize;
	}
	/* Publish the packet only once its words are in the TCM */
	writel(w, npu_qhdr(npu, q, QHDR_WRITE_IDX));

	if (readl(npu_qhdr(npu, q, QHDR_RX_REQ)))
		npu_ring(npu);

	return 0;
}

/* Returns the packet size, or -ENOMSG when the queue is empty */
static int npu_queue_read(struct qcom_npu *npu, unsigned int q)
{
	u32 start = readl(npu_qhdr(npu, q, QHDR_START_OFFSET));
	u32 qsize = readl(npu_qhdr(npu, q, QHDR_Q_SIZE));
	u32 r = readl(npu_qhdr(npu, q, QHDR_READ_IDX));
	u32 w = readl(npu_qhdr(npu, q, QHDR_WRITE_IDX));
	void __iomem *body = npu->tcm + NPU_IPC_OFFSET + start;
	u32 size, i;

	if (r >= qsize || w >= qsize || r % 4 || w % 4)
		return -EIO;

	if (r == w) {
		writel(1, npu_qhdr(npu, q, QHDR_RX_REQ));
		return -ENOMSG;
	}

	size = readl(body + r);
	if (size < sizeof(struct npu_msg_hdr) || size % 4 ||
	    size > sizeof(npu->msg) || size > (w - r + qsize) % qsize)
		return -EIO;

	for (i = 0; i < size / 4; i++) {
		npu->msg[i] = readl(body + r);
		r = (r + 4) % qsize;
	}
	writel(r, npu_qhdr(npu, q, QHDR_READ_IDX));
	writel(r == w, npu_qhdr(npu, q, QHDR_RX_REQ));

	/* The firmware waits for room in this queue */
	if (readl(npu_qhdr(npu, q, QHDR_TX_REQ)))
		npu_ring(npu);

	return size;
}

static bool npu_msg_pending(struct qcom_npu *npu)
{
	return READ_ONCE(npu->fw_error) ||
	       readl(npu_qhdr(npu, NPU_Q_APPS_RSP, QHDR_READ_IDX)) !=
	       readl(npu_qhdr(npu, NPU_Q_APPS_RSP, QHDR_WRITE_IDX));
}

static void npu_drain_log(struct qcom_npu *npu)
{
	while (npu_queue_read(npu, NPU_Q_LOG) > 0)
		npu->log_msgs++;
}

/*
 * Send a command and wait for its response (same transaction id, @rsp_type).
 * Returns the response size; the response is in npu->msg.
 */
static int npu_send_cmd(struct qcom_npu *npu, unsigned int q, void *pkt,
			u32 rsp_type)
{
	struct npu_cmd_hdr *cmd = pkt;
	struct npu_msg_hdr *msg = (struct npu_msg_hdr *)npu->msg;
	unsigned long deadline;
	int retry = 5;
	long left;
	int ret;

	if (!npu->fw_running || npu->fw_error)
		return -ENODEV;

	cmd->trans_id = ++npu->trans_id;
	while ((ret = npu_queue_write(npu, q, pkt)) == -ENOSPC && retry--)
		msleep(20);
	if (ret)
		return ret;

	deadline = jiffies + msecs_to_jiffies(NPU_CMD_TIMEOUT_MS);
	for (;;) {
		npu_drain_log(npu);
		ret = npu_queue_read(npu, NPU_Q_APPS_RSP);
		if (ret > 0) {
			if (msg->type == rsp_type &&
			    msg->trans_id == cmd->trans_id)
				return ret;
			npu->stray_msgs++;
			dev_warn(npu->dev, "unexpected message 0x%x (trans %u)\n",
				 msg->type, msg->trans_id);
			continue;
		}
		if (ret != -ENOMSG)
			return ret;
		if (READ_ONCE(npu->fw_error))
			return -EIO;

		left = deadline - jiffies;
		if (left <= 0 ||
		    !wait_event_timeout(npu->wq, npu_msg_pending(npu), left)) {
			dev_err(npu->dev, "command 0x%x timed out\n",
				cmd->type);
			return -ETIMEDOUT;
		}
	}
}

static int npu_loopback(struct qcom_npu *npu, u32 param)
{
	struct npu_cmd_u32 cmd = {
		.hdr = {
			.size = sizeof(cmd),
			.type = NPU_CMD_LOOPBACK,
		},
		.param = param,
	};
	int ret;

	ret = npu_send_cmd(npu, NPU_Q_APPS_EXEC, &cmd, NPU_MSG_LOOPBACK_DONE);
	if (ret < 0)
		return ret;

	/* Header status, then the echoed parameter */
	if (ret < sizeof(struct npu_msg_hdr) + 4 || npu->msg[2] ||
	    npu->msg[5] != param) {
		npu->loopback_bad++;
		dev_err(npu->dev, "loopback: status 0x%x, param 0x%x != 0x%x\n",
			npu->msg[2], npu->msg[5], param);
		return -EBADMSG;
	}
	npu->loopback_ok++;

	return 0;
}

/*
 * Returns 0 and the first parameter, -EOPNOTSUPP and the firmware status in
 * @val when the firmware refuses the property, or another error.
 */
static int npu_get_property(struct qcom_npu *npu, u32 prop_id, u32 *val)
{
	struct npu_cmd_prop cmd = {
		.hdr = {
			.size = sizeof(cmd),
			.type = NPU_CMD_GET_PROPERTY,
		},
		.prop_id = prop_id,
		.num_params = 1,
	};
	struct npu_msg_prop *msg = (struct npu_msg_prop *)npu->msg;
	int ret;

	ret = npu_send_cmd(npu, NPU_Q_APPS_EXEC, &cmd,
			   NPU_MSG_GET_PROPERTY_DONE);
	if (ret < 0)
		return ret;
	if (msg->hdr.status &&
	    ret >= offsetofend(struct npu_msg_prop, prop_id) &&
	    msg->prop_id == prop_id) {
		*val = msg->hdr.status;
		return -EOPNOTSUPP;
	}
	if (ret < sizeof(*msg) || msg->prop_id != prop_id) {
		dev_err(npu->dev,
			"property 0x%x: bad response, size %d prop 0x%x\n",
			prop_id, ret, msg->prop_id);
		return -EBADMSG;
	}

	*val = msg->param;

	return 0;
}

static irqreturn_t npu_irq(int irq, void *data)
{
	struct qcom_npu *npu = data;
	u32 err, wdog;

	writel(0, npu->core + NPU_IPC_IRQ_OUT);

	wdog = readl(npu->core + NPU_WDOG_IRQ_STATUS);
	err = readl(npu->core + NPU_ERROR_IRQ_STATUS) &
	      readl(npu->core + NPU_ERROR_IRQ_ENABLE);
	if (err)
		writel(err, npu->core + NPU_ERROR_IRQ_CLEAR);

	if (irq == npu->irqs[0])
		atomic_inc(&npu->error_irqs);
	else if (irq == npu->irqs[1])
		atomic_inc(&npu->wdog_irqs);
	else
		atomic_inc(&npu->ipc_irqs);

	if (err || wdog) {
		WRITE_ONCE(npu->fw_error, true);
		dev_err_ratelimited(npu->dev,
				    "firmware error: error 0x%x, watchdog 0x%x\n",
				    err, wdog);
	}

	wake_up(&npu->wq);

	return IRQ_HANDLED;
}

static void npu_irqs_enable(struct qcom_npu *npu)
{
	unsigned int i;

	writel(0, npu->core + NPU_IPC_IRQ_OUT);
	writel(NPU_ERROR_IRQ_MASK, npu->core + NPU_ERROR_IRQ_CLEAR);
	writel(NPU_ERROR_IRQ_MASK, npu->core + NPU_ERROR_IRQ_ENABLE);
	writel(NPU_ERROR_IRQ_MASK, npu->core + NPU_ERROR_IRQ_OWNER);
	writel(NPU_WDOG_IRQ_MASK, npu->core + NPU_WDOG_IRQ_OWNER);

	for (i = 0; i < ARRAY_SIZE(npu->irqs); i++)
		enable_irq(npu->irqs[i]);
}

static void npu_irqs_disable(struct qcom_npu *npu)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(npu->irqs); i++)
		disable_irq(npu->irqs[i]);

	writel(0, npu->core + NPU_ERROR_IRQ_ENABLE);
	writel(0, npu->core + NPU_IPC_IRQ_OUT);
	writel(NPU_ERROR_IRQ_MASK, npu->core + NPU_ERROR_IRQ_CLEAR);
}

static int npu_fw_load(struct qcom_npu *npu)
{
	const struct firmware *fw;
	void *mem;
	int ret;

	ret = request_firmware(&fw, npu->fw_name, npu->dev);
	if (ret)
		return ret;

	mem = memremap(npu->mem_phys, npu->mem_size, MEMREMAP_WC);
	if (!mem) {
		ret = -ENOMEM;
		goto release;
	}

	ret = qcom_mdt_load(npu->dev, fw, npu->fw_name, NPU_PAS_ID, mem,
			    npu->mem_phys, npu->mem_size, NULL);
	memunmap(mem);
release:
	release_firmware(fw);

	return ret;
}

static int npu_fw_boot(struct qcom_npu *npu)
{
	ktime_t start;
	u32 val;
	int ret;

	if (npu->fw_running)
		return 0;

	ret = npu_power_on(npu);
	if (ret)
		return ret;

	ret = npu_fw_load(npu);
	if (ret) {
		dev_err(npu->dev, "failed to load %s: %d\n", npu->fw_name, ret);
		goto power_off;
	}

	start = ktime_get();
	ret = qcom_scm_pas_auth_and_reset(NPU_PAS_ID);
	if (ret) {
		dev_err(npu->dev, "firmware authentication failed: %d\n", ret);
		goto power_off;
	}

	/* The firmware runs now and waits for the IPC address */
	writel(0, npu->core + NPU_GPR0_FW_STATUS);
	writel(0, npu->core + NPU_GPR2_HOST_VALUE);
	writel(0, npu->core + NPU_GPR3_FW_EVENT);
	writel(0, npu->core + NPU_GPR1_HOST_CTRL);

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(npu->fw_clks), npu->fw_clks);
	if (ret)
		goto pas_shutdown;

	writel(readl(npu->core + NPU_GPR1_HOST_CTRL) |
	       HOST_CTRL_BOOT_ENABLE_CLK_GATE,
	       npu->core + NPU_GPR1_HOST_CTRL);

	npu_ipc_init(npu);
	writel(NPU_IPC_OFFSET, npu->core + NPU_GPR2_HOST_VALUE);
	writel(readl(npu->core + NPU_GPR1_HOST_CTRL) |
	       HOST_CTRL_IPC_ADDRESS_READY,
	       npu->core + NPU_GPR1_HOST_CTRL);

	ret = readl_poll_timeout(npu->core + NPU_GPR0_FW_STATUS, val,
				 val & FW_STATUS_MAIN_THREAD_READY,
				 1000, 1000000);
	npu->boot_us = ktime_us_delta(ktime_get(), start);
	if (ret) {
		dev_err(npu->dev, "firmware not ready (status 0x%x)\n", val);
		goto fw_clks_off;
	}

	npu->fw_error = false;
	npu->trans_id = 0;
	npu_irqs_enable(npu);
	npu->fw_running = true;
	npu->boots++;

	return 0;

fw_clks_off:
	clk_bulk_disable_unprepare(ARRAY_SIZE(npu->fw_clks), npu->fw_clks);
pas_shutdown:
	qcom_scm_pas_shutdown(NPU_PAS_ID);
power_off:
	npu_power_off(npu);

	return ret;
}

static int npu_fw_shutdown(struct qcom_npu *npu)
{
	struct npu_cmd_u32 cmd = {
		.hdr = {
			.size = sizeof(cmd),
			.type = NPU_CMD_SHUTDOWN,
			.flags = 0xf,
		},
		.param = NPU_SHUTDOWN_IMMEDIATE,
	};
	int ret = -EIO;
	u32 val;

	if (!npu->fw_running)
		return 0;

	npu_irqs_disable(npu);

	if (!npu->fw_error) {
		cmd.hdr.trans_id = ++npu->trans_id;
		ret = npu_queue_write(npu, NPU_Q_CMD_HIGH, &cmd);
		if (!ret)
			ret = readl_poll_timeout(npu->core + NPU_GPR0_FW_STATUS,
						 val,
						 val & FW_STATUS_SHUTDOWN_DONE,
						 1000, 1000000);
		if (ret) {
			npu->shutdown_timeouts++;
			dev_err(npu->dev, "firmware shutdown failed: %d\n",
				ret);
		}
	}

	clk_bulk_disable_unprepare(ARRAY_SIZE(npu->fw_clks), npu->fw_clks);

	if (qcom_scm_pas_shutdown(NPU_PAS_ID))
		dev_err(npu->dev, "PAS shutdown failed\n");

	npu_power_off(npu);
	npu->fw_running = false;
	if (!ret)
		npu->shutdowns++;

	return ret;
}

static int npu_hw_version_show(struct seq_file *s, void *unused)
{
	struct qcom_npu *npu = s->private;
	bool was_powered;
	u32 val = 0;
	int ret;

	mutex_lock(&npu->lock);
	was_powered = npu->powered;
	ret = npu_power_on(npu);
	if (!ret) {
		val = readl(npu->core + NPU_HW_VERSION);
		if (!was_powered)
			npu_power_off(npu);
	}
	mutex_unlock(&npu->lock);

	if (ret)
		return ret;

	seq_printf(s, "0x%08x\n", val);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(npu_hw_version);

/* Firmware property ids 0x1000-0x1005 of the downstream uapi, in order */
static const char * const npu_fw_prop_names[] = {
	"dcvs_mode", "dcvs_mode_max", "clk_gating_mode", "hw_version",
	"fw_version", "fw_getcaps",
};

static int npu_fw_props_show(struct seq_file *s, void *unused)
{
	struct qcom_npu *npu = s->private;
	unsigned int i;
	u32 val;
	int ret;

	mutex_lock(&npu->lock);
	for (i = 0; i < ARRAY_SIZE(npu_fw_prop_names); i++) {
		ret = npu_get_property(npu, NPU_PROP_FW_FIRST + i, &val);
		if (!ret)
			seq_printf(s, "%s 0x%08x\n", npu_fw_prop_names[i], val);
		else if (ret == -EOPNOTSUPP)
			seq_printf(s, "%s refused 0x%x\n",
				   npu_fw_prop_names[i], val);
		else
			seq_printf(s, "%s error %d\n",
				   npu_fw_prop_names[i], ret);
	}
	mutex_unlock(&npu->lock);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(npu_fw_props);

static int npu_stats_show(struct seq_file *s, void *unused)
{
	struct qcom_npu *npu = s->private;

	mutex_lock(&npu->lock);
	seq_printf(s, "fw_running %d\nfw_error %d\nboots %u\nboot_us %u\n",
		   npu->fw_running, READ_ONCE(npu->fw_error), npu->boots,
		   npu->boot_us);
	seq_printf(s, "shutdowns %u\nshutdown_timeouts %u\n",
		   npu->shutdowns, npu->shutdown_timeouts);
	seq_printf(s, "loopback_ok %u\nloopback_bad %u\nlog_msgs %u\nstray_msgs %u\n",
		   npu->loopback_ok, npu->loopback_bad, npu->log_msgs,
		   npu->stray_msgs);
	seq_printf(s, "ipc_irqs %d\nerror_irqs %d\nwdog_irqs %d\n",
		   atomic_read(&npu->ipc_irqs), atomic_read(&npu->error_irqs),
		   atomic_read(&npu->wdog_irqs));
	if (npu->powered)
		seq_printf(s, "gpr0 0x%08x\n",
			   readl(npu->core + NPU_GPR0_FW_STATUS));
	mutex_unlock(&npu->lock);

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(npu_stats);

static int npu_level_get(void *data, u64 *val)
{
	struct qcom_npu *npu = data;

	*val = npu->level;

	return 0;
}

static int npu_level_set(void *data, u64 val)
{
	struct qcom_npu *npu = data;
	int ret;

	if (val > NPU_MAX_LEVEL)
		return -EINVAL;

	mutex_lock(&npu->lock);
	ret = npu_set_level(npu, val);
	mutex_unlock(&npu->lock);

	return ret;
}
DEFINE_DEBUGFS_ATTRIBUTE(npu_level_fops, npu_level_get, npu_level_set,
			 "%llu\n");

static int npu_power_get(void *data, u64 *val)
{
	struct qcom_npu *npu = data;

	*val = npu->powered;

	return 0;
}

static int npu_power_set(void *data, u64 val)
{
	struct qcom_npu *npu = data;
	int ret = 0;

	mutex_lock(&npu->lock);
	if (val)
		ret = npu_power_on(npu);
	else if (npu->fw_running)
		ret = -EBUSY;
	else
		npu_power_off(npu);
	mutex_unlock(&npu->lock);

	return ret;
}
DEFINE_DEBUGFS_ATTRIBUTE(npu_power_fops, npu_power_get, npu_power_set,
			 "%llu\n");

static int npu_fw_get(void *data, u64 *val)
{
	struct qcom_npu *npu = data;

	*val = npu->fw_running;

	return 0;
}

static int npu_fw_set(void *data, u64 val)
{
	struct qcom_npu *npu = data;
	int ret;

	mutex_lock(&npu->lock);
	ret = val ? npu_fw_boot(npu) : npu_fw_shutdown(npu);
	mutex_unlock(&npu->lock);

	return ret;
}
DEFINE_DEBUGFS_ATTRIBUTE(npu_fw_fops, npu_fw_get, npu_fw_set, "%llu\n");

/* Writing N runs N loopback round trips with loopback_param */
static int npu_loopback_set(void *data, u64 val)
{
	struct qcom_npu *npu = data;
	int ret = 0;

	if (val > 100000)
		return -EINVAL;

	mutex_lock(&npu->lock);
	while (val-- && !ret)
		ret = npu_loopback(npu, npu->loopback_param);
	mutex_unlock(&npu->lock);

	return ret;
}
DEFINE_DEBUGFS_ATTRIBUTE(npu_loopback_fops, NULL, npu_loopback_set,
			 "%llu\n");

static int qcom_npu_probe(struct platform_device *pdev)
{
	static const char * const irq_names[] = { "error", "wdog", "ipc" };
	static const char * const irq_labels[] = {
		"npu_error", "npu_wdog", "npu_ipc",
	};
	struct device *dev = &pdev->dev;
	struct qcom_npu *npu;
	struct resource res;
	unsigned int i;
	int ret;

	if (!qcom_scm_is_available())
		return -EPROBE_DEFER;

	npu = devm_kzalloc(dev, sizeof(*npu), GFP_KERNEL);
	if (!npu)
		return -ENOMEM;

	npu->dev = dev;
	npu->level = 0;
	npu->loopback_param = 15;
	init_waitqueue_head(&npu->wq);

	ret = devm_mutex_init(dev, &npu->lock);
	if (ret)
		return ret;

	if (!dev->pm_domain)
		return dev_err_probe(dev, -ENODEV, "no NPU power domain\n");

	npu->core = devm_platform_ioremap_resource_byname(pdev, "core");
	if (IS_ERR(npu->core))
		return PTR_ERR(npu->core);

	npu->tcm = devm_platform_ioremap_resource_byname(pdev, "tcm");
	if (IS_ERR(npu->tcm))
		return PTR_ERR(npu->tcm);

	ret = of_reserved_mem_region_to_resource(dev->of_node, 0, &res);
	if (ret)
		return dev_err_probe(dev, ret, "no firmware memory region\n");
	npu->mem_phys = res.start;
	npu->mem_size = resource_size(&res);

	ret = of_property_read_string(dev->of_node, "firmware-name",
				      &npu->fw_name);
	if (ret)
		return dev_err_probe(dev, ret, "no firmware-name\n");

	npu->icc = devm_of_icc_get(dev, NULL);
	if (IS_ERR(npu->icc))
		return dev_err_probe(dev, PTR_ERR(npu->icc),
				     "failed to get the interconnect path\n");

	for (i = 0; i < ARRAY_SIZE(irq_names); i++) {
		ret = platform_get_irq_byname(pdev, irq_names[i]);
		if (ret < 0)
			return ret;
		npu->irqs[i] = ret;

		ret = devm_request_irq(dev, npu->irqs[i], npu_irq,
				       IRQF_NO_AUTOEN, irq_labels[i], npu);
		if (ret)
			return dev_err_probe(dev, ret, "failed to request %s irq\n",
					     irq_names[i]);
	}

	for (i = 0; i < ARRAY_SIZE(npu_core_clk_names); i++)
		npu->core_clks[i].id = npu_core_clk_names[i];
	for (i = 0; i < ARRAY_SIZE(npu_fw_clk_names); i++)
		npu->fw_clks[i].id = npu_fw_clk_names[i];

	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(npu->core_clks),
				npu->core_clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get core clocks\n");

	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(npu->fw_clks), npu->fw_clks);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to get firmware clocks\n");

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, npu);

	npu->debugfs = debugfs_create_dir("qcom_npu", NULL);
	debugfs_create_file("hw_version", 0400, npu->debugfs, npu,
			    &npu_hw_version_fops);
	debugfs_create_file_unsafe("level", 0600, npu->debugfs, npu,
				   &npu_level_fops);
	debugfs_create_file_unsafe("power", 0600, npu->debugfs, npu,
				   &npu_power_fops);
	debugfs_create_file_unsafe("fw", 0600, npu->debugfs, npu,
				   &npu_fw_fops);
	debugfs_create_file("fw_props", 0400, npu->debugfs, npu,
			    &npu_fw_props_fops);
	debugfs_create_file_unsafe("loopback", 0200, npu->debugfs, npu,
				   &npu_loopback_fops);
	debugfs_create_u32("loopback_param", 0600, npu->debugfs,
			   &npu->loopback_param);
	debugfs_create_file("stats", 0400, npu->debugfs, npu,
			    &npu_stats_fops);

	return 0;
}

static void qcom_npu_remove(struct platform_device *pdev)
{
	struct qcom_npu *npu = platform_get_drvdata(pdev);

	debugfs_remove_recursive(npu->debugfs);

	mutex_lock(&npu->lock);
	npu_fw_shutdown(npu);
	npu_power_off(npu);
	mutex_unlock(&npu->lock);
}

static const struct of_device_id qcom_npu_of_match[] = {
	{ .compatible = "qcom,sm7150-npu" },
	{ }
};
MODULE_DEVICE_TABLE(of, qcom_npu_of_match);

static struct platform_driver qcom_npu_driver = {
	.probe = qcom_npu_probe,
	.remove = qcom_npu_remove,
	.driver = {
		.name = "qcom-npu",
		.of_match_table = qcom_npu_of_match,
	},
};
module_platform_driver(qcom_npu_driver);

MODULE_DESCRIPTION("Qualcomm SM7150 NPU driver");
MODULE_LICENSE("GPL");
