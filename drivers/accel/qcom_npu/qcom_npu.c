// SPDX-License-Identifier: GPL-2.0-only
/*
 * Qualcomm SM7150 NPU (neural processing unit) driver.
 *
 * A Cortex-M core in the NPU runs signed firmware that loads and executes
 * networks. The driver powers the block up, boots the firmware through the
 * secure world and talks to it over queues in the tightly coupled memory
 * (TCM) of the NPU.
 *
 * The firmware only runs while the device is runtime active. Everything it
 * knows is lost when it stops: when the device idles, on system suspend or
 * after a fault. Each network therefore keeps its load command, which is sent
 * again when a job finds that the firmware has been restarted since.
 *
 * The power sequence, power levels, firmware boot sequence and message formats
 * follow the downstream msm_npu driver and sdmmagpie-npu.dtsi,
 * Copyright (c) 2017-2019, The Linux Foundation.
 */

#include <linux/clk.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/firmware/qcom/qcom_pas.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/soc/qcom/mdt_loader.h>
#include <linux/wait.h>
#include <linux/xarray.h>

#include <drm/drm_accel.h>
#include <drm/drm_drv.h>
#include <drm/drm_file.h>
#include <drm/drm_gem.h>
#include <drm/drm_gem_shmem_helper.h>
#include <drm/drm_ioctl.h>
#include <drm/drm_print.h>
#include <drm/qcom_npu_accel.h>

#include <dt-bindings/power/qcom,rpmhpd.h>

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

#define NPU_PAS_ID			23

/* Peak vote to the memory while the NPU is active, as downstream */
#define NPU_ICC_PEAK			MBps_to_icc(6881)

#define NPU_CMD_TIMEOUT_MS		5000
#define NPU_AUTOSUSPEND_MS		1000

/* Host IPC area in the TCM: a table header, the queue headers, the queues */
#define NPU_IPC_OFFSET			0x10000
#define NPU_QTBL_VERSION		0x87654321
#define NPU_QTBL_HDR_SIZE		24
#define NPU_QHDR_SIZE			56
#define NPU_NUM_QUEUES			6
#define NPU_QHDR_TYPE_TXRX		0x01010000

#define NPU_Q_CMD_HIGH			0
#define NPU_Q_APPS_EXEC			1
#define NPU_Q_APPS_RSP			3
#define NPU_Q_LOG			5

/* Fields of a queue header, in 32-bit words */
#define QHDR_STATUS			0
#define QHDR_START_OFFSET		1
#define QHDR_TYPE			2
#define QHDR_Q_SIZE			3
#define QHDR_RX_WM			6
#define QHDR_TX_WM			7
#define QHDR_RX_REQ			8
#define QHDR_TX_REQ			9
#define QHDR_READ_IDX			12
#define QHDR_WRITE_IDX			13

static const u32 npu_queue_sizes[NPU_NUM_QUEUES] = {
	1024, 4096, 4096, 4096, 4096, 1024,
};

#define NPU_MSG_MAX_SIZE		4096

#define NPU_CMD_UNLOAD			0x2
#define NPU_CMD_SHUTDOWN		0x7
#define NPU_CMD_LOAD			0x9
#define NPU_CMD_EXECUTE			0xa
#define NPU_MSG_LOAD_DONE		0x10001
#define NPU_MSG_UNLOAD_DONE		0x10002
#define NPU_MSG_EXECUTE_DONE		0x10006
#define NPU_MSG_NOTIFY			0x10010

#define NPU_SHUTDOWN_IMMEDIATE		0x1

/* Report the total time and the time of each layer */
#define NPU_EXECUTE_STATS		0x300

struct npu_cmd_hdr {
	u32 size;
	u32 type;
	u32 trans_id;
	u32 flags;
};

struct npu_cmd_u32 {
	struct npu_cmd_hdr hdr;
	u32 val;
};

struct npu_cmd_load {
	struct npu_cmd_hdr hdr;
	u32 network_id;
	u32 first_size;
	u32 address;
	u32 num_layers;
	u32 num_patches;
	struct drm_qcom_npu_patch patches[] __counted_by(num_patches);
};

struct npu_cmd_execute {
	struct npu_cmd_hdr hdr;
	u32 network_hdl;
	u32 num_bufs;
	struct {
		u32 address;
		u32 id;
	} bufs[] __counted_by(num_bufs);
};

/* All responses to network commands start like this */
struct npu_msg {
	u32 size;
	u32 type;
	u32 status;
	u32 trans_id;
	u32 flags;
	u32 network_hdl;
	u32 stats[];
};

struct npu_level {
	unsigned long core_rate;
	unsigned long cal_dp_rate;
	unsigned int cx_level;
};

static const struct npu_level npu_levels[] = {
	{ 100000000, 300000000, RPMH_REGULATOR_LEVEL_LOW_SVS },
	{ 150000000, 400000000, RPMH_REGULATOR_LEVEL_SVS },
	{ 200000000, 466500000, RPMH_REGULATOR_LEVEL_SVS_L1 },
	{ 300000000, 600000000, RPMH_REGULATOR_LEVEL_NOM },
	{ 400000000, 700000000, RPMH_REGULATOR_LEVEL_TURBO },
};

/* Highest level for each value of the maximum frequency fuse */
static const u8 npu_fmax_level[] = { 4, 3, 3, 2 };

/* Enabled before the firmware boots, in the downstream order */
static const char * const npu_core_clk_names[] = {
	"qdss", "armwic_core", "cal_dp", "cal_dp_cdc", "conf_noc_ahb",
	"comp_noc_axi", "core", "core_cti", "core_apb", "core_atb",
	"qtimer_core", "sleep", "bwmon", "perf_cnt", "bto_core",
};

/* Enabled once the firmware has been started */
static const char * const npu_fw_clk_names[] = {
	"cpc", "cpc_timer",
};

struct npu_network {
	struct drm_file *file;
	struct drm_gem_object *obj;
	struct npu_cmd_load *cmd;
	u32 boot;		/* firmware boot this network was loaded in */
	u32 hdl;		/* firmware handle, valid for that boot */
};

struct qcom_npu {
	struct drm_device drm;
	struct device *dev;
	void __iomem *core;
	void __iomem *tcm;
	struct clk_bulk_data core_clks[ARRAY_SIZE(npu_core_clk_names)];
	struct clk_bulk_data fw_clks[ARRAY_SIZE(npu_fw_clk_names)];
	struct clk *core_clk;
	struct clk *cal_dp_clk;
	struct icc_path *icc;
	const struct npu_level *level;
	const char *fw_name;
	phys_addr_t mem_phys;
	size_t mem_size;
	int irqs[3];
	wait_queue_head_t wq;
	bool fault;		/* the firmware must be restarted */
	bool running;		/* between npu_start() and npu_stop() */
	struct mutex lock;	/* the firmware queues and everything below */
	struct drm_file *client;
	struct xarray networks;
	u32 boot;		/* number of firmware boots */
	u32 trans_id;
	union {
		struct npu_msg msg;
		u32 msg_words[NPU_MSG_MAX_SIZE / 4];
	};
};

static struct qcom_npu *to_npu(struct drm_device *drm)
{
	return container_of(drm, struct qcom_npu, drm);
}

/* The TCM only takes 32-bit accesses */
static void __iomem *npu_qhdr(struct qcom_npu *npu, unsigned int q,
			      unsigned int field)
{
	return npu->tcm + NPU_IPC_OFFSET + NPU_QTBL_HDR_SIZE +
	       q * NPU_QHDR_SIZE + field * 4;
}

static u32 npu_queue_start(unsigned int q)
{
	u32 start = NPU_QTBL_HDR_SIZE + NPU_NUM_QUEUES * NPU_QHDR_SIZE;

	while (q--)
		start += npu_queue_sizes[q];

	return start;
}

static void npu_ipc_init(struct qcom_npu *npu)
{
	void __iomem *tbl = npu->tcm + NPU_IPC_OFFSET;
	unsigned int q, i;

	writel(NPU_QTBL_VERSION, tbl);
	writel(npu_queue_start(0), tbl + 4);
	writel(NPU_QTBL_HDR_SIZE, tbl + 8);
	writel(NPU_QHDR_SIZE, tbl + 12);
	writel(NPU_NUM_QUEUES, tbl + 16);
	writel(NPU_NUM_QUEUES, tbl + 20);

	for (q = 0; q < NPU_NUM_QUEUES; q++) {
		for (i = 0; i < NPU_QHDR_SIZE / 4; i++)
			writel(0, npu_qhdr(npu, q, i));
		writel(1, npu_qhdr(npu, q, QHDR_STATUS));
		writel(npu_queue_start(q), npu_qhdr(npu, q, QHDR_START_OFFSET));
		writel(q | NPU_QHDR_TYPE_TXRX, npu_qhdr(npu, q, QHDR_TYPE));
		writel(npu_queue_sizes[q], npu_qhdr(npu, q, QHDR_Q_SIZE));
		writel(1, npu_qhdr(npu, q, QHDR_RX_WM));
		writel(1, npu_qhdr(npu, q, QHDR_TX_WM));
		writel(1, npu_qhdr(npu, q, QHDR_RX_REQ));
	}
}

static void npu_ring(struct qcom_npu *npu)
{
	writel(NPU_IPC_IRQ_RAISE, npu->core + NPU_IPC_IRQ_IN_CTRL);
}

static int npu_queue_write(struct qcom_npu *npu, unsigned int q,
			   const struct npu_cmd_hdr *cmd)
{
	const u32 *pkt = (const u32 *)cmd;
	u32 qsize = npu_queue_sizes[q];
	u32 r = readl(npu_qhdr(npu, q, QHDR_READ_IDX));
	u32 w = readl(npu_qhdr(npu, q, QHDR_WRITE_IDX));
	void __iomem *body = npu->tcm + NPU_IPC_OFFSET + npu_queue_start(q);
	u32 i;

	/* One command at a time: the firmware has read all earlier ones */
	if (r != w || w >= qsize || w % 4 || cmd->size >= qsize)
		return -EIO;

	for (i = 0; i < cmd->size / 4; i++) {
		writel(pkt[i], body + w);
		w = (w + 4) % qsize;
	}
	/* Publish the packet only once its words are in the TCM */
	writel(w, npu_qhdr(npu, q, QHDR_WRITE_IDX));

	if (readl(npu_qhdr(npu, q, QHDR_RX_REQ)))
		npu_ring(npu);

	return 0;
}

/* Returns the size of the packet in npu->msg, or 0 when the queue is empty */
static int npu_queue_read(struct qcom_npu *npu, unsigned int q)
{
	u32 qsize = npu_queue_sizes[q];
	u32 r = readl(npu_qhdr(npu, q, QHDR_READ_IDX));
	u32 w = readl(npu_qhdr(npu, q, QHDR_WRITE_IDX));
	void __iomem *body = npu->tcm + NPU_IPC_OFFSET + npu_queue_start(q);
	u32 size, i;

	if (r >= qsize || w >= qsize || r % 4 || w % 4)
		return -EIO;

	if (r == w) {
		writel(1, npu_qhdr(npu, q, QHDR_RX_REQ));
		return 0;
	}

	size = readl(body + r);
	if (size < offsetof(struct npu_msg, network_hdl) || size % 4 ||
	    size > (w - r + qsize) % qsize)
		return -EIO;

	for (i = 0; i < size / 4; i++) {
		npu->msg_words[i] = readl(body + r);
		r = (r + 4) % qsize;
	}
	npu->msg.size = size;
	writel(r, npu_qhdr(npu, q, QHDR_READ_IDX));
	writel(r == w, npu_qhdr(npu, q, QHDR_RX_REQ));

	/* The firmware waits for room in this queue */
	if (readl(npu_qhdr(npu, q, QHDR_TX_REQ)))
		npu_ring(npu);

	return size;
}

static bool npu_queue_pending(struct qcom_npu *npu, unsigned int q)
{
	return readl(npu_qhdr(npu, q, QHDR_READ_IDX)) !=
	       readl(npu_qhdr(npu, q, QHDR_WRITE_IDX));
}

static bool npu_event_pending(struct qcom_npu *npu)
{
	return READ_ONCE(npu->fault) ||
	       npu_queue_pending(npu, NPU_Q_APPS_RSP) ||
	       npu_queue_pending(npu, NPU_Q_LOG);
}

/*
 * Send a network command and wait for its response, which is left in npu->msg.
 * Any error other than -EINVAL means that the firmware has to be restarted.
 */
static int npu_send_cmd(struct qcom_npu *npu, struct npu_cmd_hdr *cmd,
			u32 rsp_type)
{
	unsigned long deadline = jiffies + msecs_to_jiffies(NPU_CMD_TIMEOUT_MS);
	long left;
	int ret;

	cmd->trans_id = ++npu->trans_id;
	ret = npu_queue_write(npu, NPU_Q_APPS_EXEC, cmd);
	if (ret)
		goto fault;

	for (;;) {
		if (READ_ONCE(npu->fault)) {
			ret = -EIO;
			goto fault;
		}

		/* The firmware stalls when nobody empties its log */
		ret = npu_queue_read(npu, NPU_Q_LOG);
		if (ret < 0)
			goto fault;

		ret = npu_queue_read(npu, NPU_Q_APPS_RSP);
		if (ret < 0)
			goto fault;
		if (ret >= sizeof(npu->msg) && npu->msg.type == rsp_type &&
		    npu->msg.trans_id == cmd->trans_id)
			break;
		if (ret && npu->msg.type != NPU_MSG_NOTIFY)
			drm_warn(&npu->drm, "unexpected message 0x%x\n",
				 npu->msg.type);

		left = deadline - jiffies;
		if (left <= 0 ||
		    !wait_event_timeout(npu->wq, npu_event_pending(npu), left)) {
			ret = -ETIMEDOUT;
			goto fault;
		}
	}

	if (npu->msg.status) {
		drm_dbg(&npu->drm, "command 0x%x refused: 0x%x\n", cmd->type,
			npu->msg.status);
		return -EINVAL;
	}

	return 0;

fault:
	drm_err(&npu->drm, "command 0x%x failed: %d\n", cmd->type, ret);
	WRITE_ONCE(npu->fault, true);

	return ret;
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

	if (err || wdog) {
		WRITE_ONCE(npu->fault, true);
		dev_err_ratelimited(npu->dev,
				    "firmware fault: error 0x%x, watchdog 0x%x\n",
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

static int npu_power_on(struct qcom_npu *npu)
{
	int ret;

	ret = dev_pm_genpd_set_performance_state(npu->dev, npu->level->cx_level);
	if (ret)
		return ret;

	ret = icc_set_bw(npu->icc, 0, NPU_ICC_PEAK);
	if (ret)
		goto drop_cx;

	ret = clk_set_rate(npu->core_clk, npu->level->core_rate);
	if (ret)
		goto drop_icc;

	ret = clk_set_rate(npu->cal_dp_clk, npu->level->cal_dp_rate);
	if (ret)
		goto drop_icc;

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(npu->core_clks),
				      npu->core_clks);
	if (ret)
		goto drop_icc;

	return 0;

drop_icc:
	icc_set_bw(npu->icc, 0, 0);
drop_cx:
	dev_pm_genpd_set_performance_state(npu->dev, 0);

	return ret;
}

static void npu_power_off(struct qcom_npu *npu)
{
	clk_bulk_disable_unprepare(ARRAY_SIZE(npu->core_clks), npu->core_clks);
	icc_set_bw(npu->icc, 0, 0);
	dev_pm_genpd_set_performance_state(npu->dev, 0);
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

static int npu_start(struct qcom_npu *npu)
{
	struct device *dev = npu->dev;
	u32 val;
	int ret;

	ret = npu_power_on(npu);
	if (ret)
		return ret;

	ret = npu_fw_load(npu);
	if (ret) {
		dev_err(dev, "failed to load %s: %d\n", npu->fw_name, ret);
		goto power_off;
	}

	ret = qcom_pas_auth_and_reset(NPU_PAS_ID);
	if (ret) {
		dev_err(dev, "failed to start the firmware: %d\n", ret);
		goto power_off;
	}

	/* The firmware runs now and waits for the address of the queues */
	writel(0, npu->core + NPU_GPR0_FW_STATUS);
	writel(0, npu->core + NPU_GPR2_HOST_VALUE);
	writel(0, npu->core + NPU_GPR3_FW_EVENT);
	writel(0, npu->core + NPU_GPR1_HOST_CTRL);
	/* The values must have arrived before the firmware gets its clocks */
	readl(npu->core + NPU_GPR1_HOST_CTRL);

	ret = clk_bulk_prepare_enable(ARRAY_SIZE(npu->fw_clks), npu->fw_clks);
	if (ret)
		goto pas_shutdown;

	writel(HOST_CTRL_BOOT_ENABLE_CLK_GATE, npu->core + NPU_GPR1_HOST_CTRL);

	npu_ipc_init(npu);
	writel(NPU_IPC_OFFSET, npu->core + NPU_GPR2_HOST_VALUE);
	writel(HOST_CTRL_BOOT_ENABLE_CLK_GATE | HOST_CTRL_IPC_ADDRESS_READY,
	       npu->core + NPU_GPR1_HOST_CTRL);

	ret = readl_poll_timeout(npu->core + NPU_GPR0_FW_STATUS, val,
				 val & FW_STATUS_MAIN_THREAD_READY,
				 1000, 1000000);
	if (ret) {
		dev_err(dev, "firmware not ready, status 0x%x\n", val);
		goto fw_clks_off;
	}

	npu->fault = false;
	npu->running = true;
	npu->boot++;
	npu_irqs_enable(npu);

	return 0;

fw_clks_off:
	clk_bulk_disable_unprepare(ARRAY_SIZE(npu->fw_clks), npu->fw_clks);
pas_shutdown:
	qcom_pas_shutdown(NPU_PAS_ID);
power_off:
	npu_power_off(npu);

	/* The secure world reports its errors as positive numbers */
	return ret < 0 ? ret : -EIO;
}

/*
 * The NPU does not access memory after this: the secure world stops firmware
 * that does not respond, and the clocks are off in any case.
 */
static void npu_stop(struct qcom_npu *npu)
{
	struct npu_cmd_u32 cmd = {
		.hdr = {
			.size = sizeof(cmd),
			.type = NPU_CMD_SHUTDOWN,
			.trans_id = ++npu->trans_id,
			.flags = 0xf,
		},
		.val = NPU_SHUTDOWN_IMMEDIATE,
	};
	u32 val;

	if (!npu->running)
		return;

	npu->running = false;
	npu_irqs_disable(npu);

	if (!npu->fault &&
	    (npu_queue_write(npu, NPU_Q_CMD_HIGH, &cmd.hdr) ||
	     readl_poll_timeout(npu->core + NPU_GPR0_FW_STATUS, val,
				val & FW_STATUS_SHUTDOWN_DONE, 1000, 1000000)))
		dev_err(npu->dev, "firmware does not shut down\n");

	clk_bulk_disable_unprepare(ARRAY_SIZE(npu->fw_clks), npu->fw_clks);

	if (qcom_pas_shutdown(NPU_PAS_ID))
		dev_err(npu->dev, "failed to stop the firmware\n");

	npu_power_off(npu);
}

static int npu_runtime_resume(struct device *dev)
{
	return npu_start(dev_get_drvdata(dev));
}

static int npu_runtime_suspend(struct device *dev)
{
	npu_stop(dev_get_drvdata(dev));

	return 0;
}

static void npu_put(struct qcom_npu *npu)
{
	/*
	 * Stop faulty firmware here: runtime PM may keep the device active, and
	 * the caller is about to release buffers.
	 */
	if (READ_ONCE(npu->fault)) {
		npu_stop(npu);
		pm_runtime_put_sync_suspend(npu->dev);
	} else {
		pm_runtime_put_autosuspend(npu->dev);
	}
}

static int npu_get(struct qcom_npu *npu)
{
	int ret;

	ret = pm_runtime_resume_and_get(npu->dev);
	if (ret)
		return ret;

	/* The firmware failed between two jobs */
	if (READ_ONCE(npu->fault))
		npu_stop(npu);

	if (!npu->running) {
		ret = npu_start(npu);
		if (ret)
			pm_runtime_put_sync_suspend(npu->dev);
	}

	return ret;
}

/* Load the network unless the running firmware already has it */
static int npu_network_load(struct qcom_npu *npu, struct npu_network *net)
{
	int ret;

	if (net->boot == npu->boot)
		return 0;

	ret = npu_send_cmd(npu, &net->cmd->hdr, NPU_MSG_LOAD_DONE);
	if (ret)
		return ret;

	net->hdl = npu->msg.network_hdl;
	net->boot = npu->boot;

	return 0;
}

static void npu_network_free(struct qcom_npu *npu, struct npu_network *net)
{
	struct npu_cmd_u32 cmd = {
		.hdr = {
			.size = sizeof(cmd),
			.type = NPU_CMD_UNLOAD,
		},
		.val = net->hdl,
	};

	/* Stopped firmware has forgotten the network */
	if (pm_runtime_get_if_active(npu->dev) > 0) {
		/* Firmware that keeps the network must not outlive its memory */
		if (net->boot == npu->boot && npu->running &&
		    !READ_ONCE(npu->fault) &&
		    npu_send_cmd(npu, &cmd.hdr, NPU_MSG_UNLOAD_DONE))
			WRITE_ONCE(npu->fault, true);
		npu_put(npu);
	} else {
		/* Wait for a suspend that is still stopping the firmware */
		pm_runtime_suspend(npu->dev);
	}

	drm_gem_object_put(net->obj);
	kfree(net->cmd);
	kfree(net);
}

static u32 npu_gem_addr(struct drm_gem_object *obj)
{
	return sg_dma_address(to_drm_gem_shmem_obj(obj)->sgt->sgl);
}

static int npu_ioctl_bo_create(struct drm_device *drm, void *data,
			       struct drm_file *file)
{
	struct drm_qcom_npu_bo_create *args = data;
	struct drm_gem_shmem_object *shmem;
	struct sg_table *sgt;
	int ret;

	if (!args->size)
		return -EINVAL;

	shmem = drm_gem_shmem_create(drm, args->size);
	if (IS_ERR(shmem))
		return PTR_ERR(shmem);

	/* The NPU does not snoop the CPU caches */
	shmem->map_wc = true;

	sgt = drm_gem_shmem_get_pages_sgt(shmem);
	if (IS_ERR(sgt)) {
		ret = PTR_ERR(sgt);
		goto put;
	}
	if (sgt->nents != 1) {
		ret = -ENOMEM;
		goto put;
	}

	ret = drm_gem_create_mmap_offset(&shmem->base);
	if (ret)
		goto put;

	args->npu_addr = npu_gem_addr(&shmem->base);
	args->mmap_offset = drm_vma_node_offset_addr(&shmem->base.vma_node);
	ret = drm_gem_handle_create(file, &shmem->base, &args->handle);
put:
	/* The handle holds the reference from now on */
	drm_gem_object_put(&shmem->base);

	return ret;
}

static int npu_ioctl_load(struct drm_device *drm, void *data,
			  struct drm_file *file)
{
	struct qcom_npu *npu = to_npu(drm);
	struct drm_qcom_npu_load *args = data;
	struct npu_network *net;
	size_t size;
	int ret;

	if (args->pad || !args->num_layers || !args->first_size ||
	    args->num_patches > DRM_QCOM_NPU_MAX_PATCHES)
		return -EINVAL;

	net = kzalloc_obj(*net);
	if (!net)
		return -ENOMEM;

	size = struct_size(net->cmd, patches, args->num_patches);
	net->cmd = kzalloc(size, GFP_KERNEL);
	net->obj = drm_gem_object_lookup(file, args->handle);
	if (!net->cmd || !net->obj) {
		ret = net->cmd ? -ENOENT : -ENOMEM;
		goto free;
	}

	if (args->first_size > net->obj->size) {
		ret = -EINVAL;
		goto free;
	}

	net->file = file;
	net->cmd->hdr.size = size;
	net->cmd->hdr.type = NPU_CMD_LOAD;
	net->cmd->first_size = args->first_size;
	net->cmd->address = npu_gem_addr(net->obj);
	net->cmd->num_layers = args->num_layers;
	net->cmd->num_patches = args->num_patches;
	if (copy_from_user(net->cmd->patches, u64_to_user_ptr(args->patches),
			   args->num_patches * sizeof(*net->cmd->patches))) {
		ret = -EFAULT;
		goto free;
	}

	ret = mutex_lock_interruptible(&npu->lock);
	if (ret)
		goto free;

	ret = xa_alloc(&npu->networks, &net->cmd->network_id, net,
		       XA_LIMIT(1, 32), GFP_KERNEL);
	if (ret)
		goto unlock;

	ret = npu_get(npu);
	if (ret)
		goto erase;

	ret = npu_network_load(npu, net);
	npu_put(npu);
	if (ret)
		goto erase;

	args->network = net->cmd->network_id;
	mutex_unlock(&npu->lock);

	return 0;

erase:
	xa_erase(&npu->networks, net->cmd->network_id);
unlock:
	mutex_unlock(&npu->lock);
free:
	if (net->obj)
		drm_gem_object_put(net->obj);
	kfree(net->cmd);
	kfree(net);

	return ret;
}

static int npu_ioctl_unload(struct drm_device *drm, void *data,
			    struct drm_file *file)
{
	struct qcom_npu *npu = to_npu(drm);
	struct drm_qcom_npu_unload *args = data;
	struct npu_network *net;

	if (args->pad)
		return -EINVAL;

	guard(mutex)(&npu->lock);

	net = xa_load(&npu->networks, args->network);
	if (!net || net->file != file)
		return -ENOENT;

	xa_erase(&npu->networks, args->network);
	npu_network_free(npu, net);

	return 0;
}

static int npu_exec(struct qcom_npu *npu, struct drm_file *file,
		    struct drm_qcom_npu_exec *args, struct npu_cmd_execute *cmd)
{
	struct npu_network *net;
	u32 size;
	int ret;

	ret = mutex_lock_interruptible(&npu->lock);
	if (ret)
		return ret;

	net = xa_load(&npu->networks, args->network);
	if (!net || net->file != file) {
		ret = -ENOENT;
		goto unlock;
	}

	ret = npu_get(npu);
	if (ret)
		goto unlock;

	ret = npu_network_load(npu, net);
	if (ret)
		goto put;

	cmd->network_hdl = net->hdl;
	ret = npu_send_cmd(npu, &cmd->hdr, NPU_MSG_EXECUTE_DONE);
	if (ret)
		goto put;

	size = min_t(u32, args->stats_size,
		     npu->msg.size - offsetof(struct npu_msg, stats));
	if (args->stats &&
	    copy_to_user(u64_to_user_ptr(args->stats), npu->msg.stats, size))
		ret = -EFAULT;
	args->stats_size = args->stats ? size : 0;
put:
	npu_put(npu);
unlock:
	mutex_unlock(&npu->lock);

	return ret;
}

static int npu_ioctl_exec(struct drm_device *drm, void *data,
			  struct drm_file *file)
{
	struct drm_qcom_npu_exec *args = data;
	struct npu_cmd_execute *cmd = NULL;
	struct drm_gem_object **objs = NULL;
	struct drm_qcom_npu_buf *bufs;
	u32 i, num = 0;
	size_t size;
	int ret;

	if (args->pad || !args->num_bufs ||
	    args->num_bufs > DRM_QCOM_NPU_MAX_PATCHES)
		return -EINVAL;

	bufs = memdup_array_user(u64_to_user_ptr(args->bufs), args->num_bufs,
				 sizeof(*bufs));
	if (IS_ERR(bufs))
		return PTR_ERR(bufs);

	size = struct_size(cmd, bufs, args->num_bufs);
	cmd = kzalloc(size, GFP_KERNEL);
	objs = kcalloc(args->num_bufs, sizeof(*objs), GFP_KERNEL);
	if (!cmd || !objs) {
		ret = -ENOMEM;
		goto free;
	}

	cmd->hdr.size = size;
	cmd->hdr.type = NPU_CMD_EXECUTE;
	cmd->hdr.flags = args->stats ? NPU_EXECUTE_STATS : 0;
	cmd->num_bufs = args->num_bufs;

	/* The references keep the buffers mapped until the job is done */
	for (; num < args->num_bufs; num++) {
		objs[num] = drm_gem_object_lookup(file, bufs[num].handle);
		if (!objs[num]) {
			ret = -ENOENT;
			goto free;
		}
		if (bufs[num].pad || bufs[num].offset >= objs[num]->size) {
			drm_gem_object_put(objs[num]);
			ret = -EINVAL;
			goto free;
		}
		cmd->bufs[num].address = npu_gem_addr(objs[num]) +
					 bufs[num].offset;
		cmd->bufs[num].id = bufs[num].id;
	}

	ret = npu_exec(to_npu(drm), file, args, cmd);
free:
	for (i = 0; i < num; i++)
		drm_gem_object_put(objs[i]);
	kfree(objs);
	kfree(cmd);
	kfree(bufs);

	return ret;
}

/*
 * All buffers share one IOMMU domain and a network can access all of it, so
 * only one client may use the device at a time.
 */
static int npu_open(struct drm_device *drm, struct drm_file *file)
{
	struct qcom_npu *npu = to_npu(drm);

	guard(mutex)(&npu->lock);

	if (npu->client)
		return -EBUSY;
	npu->client = file;

	return 0;
}

static void npu_postclose(struct drm_device *drm, struct drm_file *file)
{
	struct qcom_npu *npu = to_npu(drm);
	struct npu_network *net;
	unsigned long id;

	guard(mutex)(&npu->lock);

	xa_for_each(&npu->networks, id, net) {
		xa_erase(&npu->networks, id);
		npu_network_free(npu, net);
	}
	npu->client = NULL;
}

/* An exported buffer would stay visible to the networks of the next client */
static struct dma_buf *npu_gem_export(struct drm_gem_object *obj, int flags)
{
	return ERR_PTR(-EOPNOTSUPP);
}

static const struct drm_gem_object_funcs npu_gem_funcs = {
	.free = drm_gem_shmem_object_free,
	.export = npu_gem_export,
	.print_info = drm_gem_shmem_object_print_info,
	.pin = drm_gem_shmem_object_pin,
	.unpin = drm_gem_shmem_object_unpin,
	.get_sg_table = drm_gem_shmem_object_get_sg_table,
	.vmap = drm_gem_shmem_object_vmap,
	.vunmap = drm_gem_shmem_object_vunmap,
	.mmap = drm_gem_shmem_object_mmap,
	.vm_ops = &drm_gem_shmem_vm_ops,
};

static struct drm_gem_object *npu_gem_create_object(struct drm_device *drm,
						    size_t size)
{
	struct drm_gem_shmem_object *shmem;

	shmem = kzalloc_obj(*shmem);
	if (!shmem)
		return ERR_PTR(-ENOMEM);

	shmem->base.funcs = &npu_gem_funcs;

	return &shmem->base;
}

static const struct drm_ioctl_desc npu_ioctls[] = {
	DRM_IOCTL_DEF_DRV(QCOM_NPU_BO_CREATE, npu_ioctl_bo_create, 0),
	DRM_IOCTL_DEF_DRV(QCOM_NPU_LOAD, npu_ioctl_load, 0),
	DRM_IOCTL_DEF_DRV(QCOM_NPU_UNLOAD, npu_ioctl_unload, 0),
	DRM_IOCTL_DEF_DRV(QCOM_NPU_EXEC, npu_ioctl_exec, 0),
};

DEFINE_DRM_ACCEL_FOPS(npu_fops);

static const struct drm_driver npu_drm_driver = {
	.driver_features = DRIVER_COMPUTE_ACCEL | DRIVER_GEM,
	.open = npu_open,
	.postclose = npu_postclose,
	.gem_create_object = npu_gem_create_object,
	.ioctls = npu_ioctls,
	.num_ioctls = ARRAY_SIZE(npu_ioctls),
	.fops = &npu_fops,
	.name = "qcom_npu",
	.desc = "Qualcomm NPU",
	.major = 1,
};

static int npu_get_clocks(struct qcom_npu *npu)
{
	struct device *dev = npu->dev;
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(npu_core_clk_names); i++)
		npu->core_clks[i].id = npu_core_clk_names[i];
	for (i = 0; i < ARRAY_SIZE(npu_fw_clk_names); i++)
		npu->fw_clks[i].id = npu_fw_clk_names[i];

	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(npu->core_clks), npu->core_clks);
	if (ret)
		return ret;

	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(npu->fw_clks), npu->fw_clks);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(npu_core_clk_names); i++) {
		if (!strcmp(npu_core_clk_names[i], "core"))
			npu->core_clk = npu->core_clks[i].clk;
		if (!strcmp(npu_core_clk_names[i], "cal_dp"))
			npu->cal_dp_clk = npu->core_clks[i].clk;
	}

	return 0;
}

static int npu_probe(struct platform_device *pdev)
{
	static const char * const irq_names[] = { "error", "wdog", "ipc" };
	struct device *dev = &pdev->dev;
	struct qcom_npu *npu;
	struct resource res;
	unsigned int i;
	u32 fmax;
	int ret;

	if (!qcom_pas_is_available())
		return -EPROBE_DEFER;

	npu = devm_drm_dev_alloc(dev, &npu_drm_driver, struct qcom_npu, drm);
	if (IS_ERR(npu))
		return PTR_ERR(npu);

	npu->dev = dev;
	init_waitqueue_head(&npu->wq);
	xa_init_flags(&npu->networks, XA_FLAGS_ALLOC1);
	platform_set_drvdata(pdev, npu);

	ret = devm_mutex_init(dev, &npu->lock);
	if (ret)
		return ret;

	/* A network can access any address: never let it out of its domain */
	if (!device_iommu_mapped(dev))
		return dev_err_probe(dev, -ENODEV, "no IOMMU\n");

	/* The firmware takes 32-bit addresses of contiguous buffers */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	dma_set_max_seg_size(dev, UINT_MAX);

	if (!dev->pm_domain)
		return dev_err_probe(dev, -ENODEV, "no power domain\n");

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

	/* Without the fuse, assume the slowest parts */
	ret = nvmem_cell_read_variable_le_u32(dev, "fmax", &fmax);
	if (ret == -EPROBE_DEFER)
		return ret;
	if (ret || fmax >= ARRAY_SIZE(npu_fmax_level))
		fmax = ARRAY_SIZE(npu_fmax_level) - 1;
	npu->level = &npu_levels[npu_fmax_level[fmax]];

	npu->icc = devm_of_icc_get(dev, NULL);
	if (IS_ERR(npu->icc))
		return dev_err_probe(dev, PTR_ERR(npu->icc),
				     "failed to get the interconnect path\n");

	ret = npu_get_clocks(npu);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get the clocks\n");

	for (i = 0; i < ARRAY_SIZE(irq_names); i++) {
		npu->irqs[i] = platform_get_irq_byname(pdev, irq_names[i]);
		if (npu->irqs[i] < 0)
			return npu->irqs[i];

		ret = devm_request_irq(dev, npu->irqs[i], npu_irq,
				       IRQF_NO_AUTOEN, dev_name(dev), npu);
		if (ret)
			return dev_err_probe(dev, ret, "failed to request the %s irq\n",
					     irq_names[i]);
	}

	pm_runtime_set_autosuspend_delay(dev, NPU_AUTOSUSPEND_MS);
	pm_runtime_use_autosuspend(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	return drm_dev_register(&npu->drm, 0);
}

static void npu_remove(struct platform_device *pdev)
{
	struct qcom_npu *npu = platform_get_drvdata(pdev);

	drm_dev_unregister(&npu->drm);
	/* Do not wait for the autosuspend delay */
	pm_runtime_suspend(npu->dev);
}

static const struct dev_pm_ops npu_pm_ops = {
	RUNTIME_PM_OPS(npu_runtime_suspend, npu_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
};

static const struct of_device_id npu_of_match[] = {
	{ .compatible = "qcom,sm7150-npu" },
	{ }
};
MODULE_DEVICE_TABLE(of, npu_of_match);

static struct platform_driver npu_driver = {
	.probe = npu_probe,
	.remove = npu_remove,
	.driver = {
		.name = "qcom-npu",
		.of_match_table = npu_of_match,
		.pm = pm_ptr(&npu_pm_ops),
		/* Open files must not outlive the device */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(npu_driver);

MODULE_DESCRIPTION("Qualcomm SM7150 NPU driver");
MODULE_LICENSE("GPL");
