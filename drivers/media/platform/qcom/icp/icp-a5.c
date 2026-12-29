// SPDX-License-Identifier: GPL-2.0-only
/* Qualcomm SM7150/SM7125 A5 image control processor, firmware/HFI provider. */

#include <kunit/static_stub.h>

#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/interconnect.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iommu.h>
#include <linux/iopoll.h>
#include <linux/list.h>
#include <linux/kref.h>
#include <linux/limits.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/property.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/slab.h>

#include <dt-bindings/power/qcom,rpmhpd.h>

#include "icp-hfi.h"
#include "icp-hw-test.h"
#include "icp-ipe.h"
#include "icp-ipe-stripe.h"
#include "icp-ipe-hw.h"
#include "icp-ipe-job.h"
#include "icp-ipe-m2m.h"
#include "icp-bps.h"
#include "icp.h"

/* Stock A5 address space (same on SM7150 and SM7125), independent of the host DMA domain. */
#define ICP_FW_SIZE		(SZ_4M + SZ_1M)
#define ICP_SHARED_IOVA		0x07400000
#define ICP_SHARED_SIZE		0x09600000
#define ICP_SECHEAP_IOVA		0x10a00000
#define ICP_QDSS_IOVA		0x10b00000
#define ICP_IMAGE_IOVA		ICP_IPE_IMAGE_IOVA
#define ICP_IMAGE_SIZE		ICP_IPE_IMAGE_SIZE
/* Replayed stock programs keep buffers up to 0xdff00000 (vendor IO region). */
#define ICP_HFI_IMAGE_SIZE	(IS_ENABLED(CONFIG_VIDEO_QCOM_ICP_REPLAY) ? \
				 0xcf300000U : ICP_IMAGE_SIZE)
#define ICP_HFI_SIZE		SZ_256K
#define ICP_HEAP_SIZE		SZ_1M
#define ICP_TRACE_SIZE		SZ_1M
#define ICP_DMA_SIZE		(ICP_HFI_SIZE + ICP_HEAP_SIZE + ICP_TRACE_SIZE)
#define ICP_CMD_OFF		0x1000
#define ICP_MSG_OFF		0x2000
#define ICP_SFR_OFF		0x3000
#define ICP_DEBUG_OFF		0x8000
#define ICP_CMD_WORDS		1024
#define ICP_MSG_WORDS		1024
#define ICP_DEBUG_WORDS		25600
#define ICP_PACKET_WORDS	256

/* Registers in the A5 Sierra region, not the modern PAS-boot ICP CSR. */
#define A5_CONTROL		0x008
#define A5_RESET		0x004
#define A5_INT_ENABLE		0x010
#define A5_INT_CLEAR		0x018
#define A5_INT_STATUS		0x01c
#define A5_HOST2ICP		0x030
#define A5_STATUS		0x200
#define A5_ENABLE		BIT(9)
#define A5_WAKE			BIT(4)
#define A5_CLOCK_GATE_WFI	BIT(12)
#define A5_WFI			BIT(7)
#define A5_HOST_IRQ		BIT(0)
#define A5_WATCHDOG_IRQS		(BIT(1) | BIT(2))
/* Firmware/host general-purpose Sierra registers. */
#define HFI_FW_VERSION		0x044
#define HFI_INIT_REQUEST		0x048
#define HFI_INIT_RESPONSE	0x04c
#define HFI_SHARED_PTR		0x050
#define HFI_SHARED_LEN		0x054
#define HFI_QUEUE_PTR		0x058
#define HFI_HEAP_PTR		0x05c
#define HFI_HEAP_LEN		0x060
#define HFI_API_VERSION		0x064
#define HFI_SFR_PTR		0x068
#define HFI_TRACE_PTR		0x06c
#define HFI_TRACE_LEN		0x070
#define HFI_IMAGE_PTR		0x074
#define HFI_IMAGE_LEN		0x078

static_assert(sizeof(struct icp_hfi_qtbl) <= ICP_CMD_OFF);
static_assert(ICP_DEBUG_OFF + ICP_DEBUG_WORDS * sizeof(u32) <= ICP_HFI_SIZE);

/* A core domain (BPS or one IPE) owns four clocks; the rest belong to TOP. */
#define ICP_CORE_CLOCKS		4
#define ICP_MAX_CLOCKS		20
#define ICP_MAX_DOMAINS		(ICP_IPE_NUM_CORES + 3)

static uint fw_debug;
module_param(fw_debug, uint, 0644);
MODULE_PARM_DESC(fw_debug, "Firmware log mask for the kernel log (low 1, medium 2, high 4, error 8, fatal 16, perf 32)");

static bool still_rt;
module_param(still_rt, bool, 0600);
MODULE_PARM_DESC(still_rt, "Test the recovery: open multi-pass stills real-time, in which the engine hangs");

struct icp_soc {
	const char * const *clock_names;	/* TOP, then BPS, then each IPE */
	unsigned int num_clocks;
	const char * const *domain_names;	/* top, bps, each IPE, cx */
	unsigned int num_ipe;
	/* Rates set at power on, ended by a zero rate. */
	struct {
		unsigned int clock;
		unsigned long rate;
	} rates[7];
	unsigned long ipe_rates[4];
	u32 pc_cores;				/* IPE_BPS_PC property core mask */
	bool camnoc;				/* separate CAMNOC vote */
	bool bps_m2m;				/* has a BPS still template */
};

static const char * const icp_sm7150_clocks[] = {
	"gcc_hf_axi", "gcc_sf_axi", "soc_ahb", "cpas_ahb", "camnoc_axi",
	"fast_ahb", "icp_ahb", "icp",
	"bps_ahb", "bps_areg", "bps_axi", "bps",
	"ipe0_ahb", "ipe0_areg", "ipe0_axi", "ipe0",
	"ipe1_ahb", "ipe1_areg", "ipe1_axi", "ipe1",
};
static const char * const icp_sm7150_domains[] = { "top", "bps", "ipe0", "ipe1", "cx" };

/* camcc-sc7180 has no ICP AHB clock and gcc-sc7180 no camera SF AXI clock. */
static const char * const icp_sm7125_clocks[] = {
	"gcc_hf_axi", "soc_ahb", "cpas_ahb", "camnoc_axi", "fast_ahb", "icp",
	"bps_ahb", "bps_areg", "bps_axi", "bps",
	"ipe0_ahb", "ipe0_areg", "ipe0_axi", "ipe0",
};
static const char * const icp_sm7125_domains[] = { "top", "bps", "ipe0", "cx" };

static_assert(ARRAY_SIZE(icp_sm7150_clocks) <= ICP_MAX_CLOCKS);
static_assert(ARRAY_SIZE(icp_sm7150_domains) <= ICP_MAX_DOMAINS);

/* IPE core clock levels (stock sdmmagpie-camera.dtsi cam_ipe0 clock-rates). */
#define ICP_IPE_RATE_LOW 340000000UL

static const struct icp_soc icp_sm7150 = {
	.clock_names = icp_sm7150_clocks,
	.num_clocks = ARRAY_SIZE(icp_sm7150_clocks),
	.domain_names = icp_sm7150_domains,
	.num_ipe = 2,
	.rates = {
		{ 2, 80000000 }, { 5, 200000000 }, { 7, 400000000 },
		{ 11, 200000000 }, { 15, ICP_IPE_RATE_LOW }, { 19, ICP_IPE_RATE_LOW },
	},
	.ipe_rates = { ICP_IPE_RATE_LOW, 430000000, 520000000, 600000000 },
	.pc_cores = ICP_HFI_PC_BPS | ICP_HFI_PC_IPE0 | ICP_HFI_PC_IPE1,
};

/* Stock atoll-camera.dtsi: one IPE, ICP 360 MHz, IPE 360/432/540/600 MHz. */
static const struct icp_soc icp_sm7125 = {
	.clock_names = icp_sm7125_clocks,
	.num_clocks = ARRAY_SIZE(icp_sm7125_clocks),
	.domain_names = icp_sm7125_domains,
	.num_ipe = 1,
	.rates = {
		{ 1, 80000000 }, { 4, 200000000 }, { 5, 360000000 },
		{ 9, 200000000 }, { 13, 360000000 },
	},
	.ipe_rates = { 360000000, 432000000, 540000000, 600000000 },
	.pc_cores = ICP_HFI_PC_BPS | ICP_HFI_PC_IPE0,
	.camnoc = true,
	.bps_m2m = true,
};

struct icp_a5;

struct icp_config_buffer {
	void *cpu;
	dma_addr_t dma;
	u32 iova;
	size_t size;
};

struct icp_config_buffer_ops {
	int (*alloc)(struct icp_a5 *icp, struct icp_config_buffer *buffer);
	int (*release)(struct icp_a5 *icp, struct icp_config_buffer *buffer);
};

struct icp_ipe_session {
	struct icp_a5 *icp;
	struct list_head list;
	struct icp_config_buffer config;
	struct icp_ipe_config format;
	struct icp_ipe_requirements requirements;
	struct icp_ipe_buffer tf_reference[2];
	struct icp_ipe_tf_history tf_history;
	struct icp_ipe_job *job;
	struct icp_bps_mem *bps;	/* set: a BPS session, see icp-bps.c */
	bool is_bps;
	/* Kept image imports; released with the job's owner, see icp-ipe-job.h. */
	struct icp_ipe_import_cache imports;
	u64 cookie;
	u32 handle;
	u32 work_pixels;
	bool configured, closed, dead, firmware_mapped, pm_held, frame_submitted;
	bool running;	/* between icp_frame_begin() and icp_frame_end() */
};

/* One command waiting for its reply; on icp_a5.waiters until it has a result. */
struct icp_waiter {
	struct list_head list;
	struct completion done;
	u32 type, opcode;
	u64 cookie1, cookie2;
	int result;
	struct icp_hfi_session_result session;
	struct icp_hfi_frame_result frame;
};

struct icp_a5 {
	struct kref reference;
	struct device *dev;
	const struct icp_soc *soc;
	void __iomem *sierra;
	struct resource *mmio;
	struct resource *firmware_mmio[2];
	struct clk_bulk_data clocks[ICP_MAX_CLOCKS];
	struct dev_pm_domain_list *domains;
	struct icc_path *ahb, *memory, *camnoc;
	unsigned long ipe_rate;
	unsigned int powered;
	int irq;
	bool irq_requested, irq_enabled;
	bool started, hfi_ready, wedged, module_held, cx_on, pc_disabled;

	const char *firmware_name;
	void *firmware;
	phys_addr_t firmware_phys;
	void *shared;
	dma_addr_t shared_dma;
	struct sg_table shared_sgt;
	bool have_sgt;
	struct platform_device *context;
	struct iommu_domain *domain;
	struct icp_ipe_hw *ipe_hw, *bps_hw;
	unsigned int mapped;
	struct icp_hfi_qtbl *queues;
	const struct icp_config_buffer_ops *buffer_ops;
	struct mutex session_lock;
	struct list_head sessions;
	unsigned int active_sessions;
	/* Frames the firmware owns while session_lock is dropped, see icp_frame_begin() */
	unsigned int frames, bps_frames;
	wait_queue_head_t idle;
	bool removing, system_suspending;

	struct mutex command_lock;
	spinlock_t reply_lock;
	struct list_head waiters;	/* under reply_lock */
	u64 serial;
	atomic_t fault;
	struct list_head quarantine;
	struct icp_ipe_m2m *m2m, *still_m2m, *video_m2m, *mfnr_m2m;
	struct icp_bps_m2m *bps_m2m;
#ifdef CONFIG_VIDEO_QCOM_ICP_REPLAY
	struct dentry *replay_dir;
	u32 *replay_rc;		/* set: the awaited ACK is a replay one */
#endif
};

/* Failed halt retains its complete non-devm resource owner, not just pages. */
static LIST_HEAD(icp_quarantine);
static DEFINE_MUTEX(icp_quarantine_lock);

static void icp_release(struct kref *reference);
static int icp_stop(struct icp_a5 *icp);
static int icp_require_cold_domains(struct device * const *domains, unsigned int num);
static void icp_bps_release(struct icp_ipe_session *session);
static int icp_bps_images_unmap(struct icp_ipe_session *session);
static int icp_bps_work_unmap(struct icp_ipe_session *session);

static void icp_session_free(struct icp_ipe_session *session)
{
	struct icp_a5 *icp = session->icp;

	/* Freed sessions own no job; normally the release paths emptied this. */
	icp_ipe_import_cache_release(&session->imports);
	list_del(&session->list);
	kfree(session);
	kref_put(&icp->reference, icp_release);
	module_put(THIS_MODULE);
}

/* The waiter may be gone once reply_lock is released: complete under it. */
static void icp_waiter_finish(struct icp_waiter *waiter, int result)
{
	list_del_init(&waiter->list);
	waiter->result = result;
	complete(&waiter->done);
}

/* A fault ends every command, whichever it came from. Called with reply_lock held. */
static void icp_fail_locked(struct icp_a5 *icp, int error)
{
	struct icp_waiter *waiter, *next;

	atomic_cmpxchg(&icp->fault, 0, error);
	list_for_each_entry_safe(waiter, next, &icp->waiters, list)
		icp_waiter_finish(waiter, error);
}

static void icp_fail(struct icp_a5 *icp, int error)
{
	unsigned long flags;

	spin_lock_irqsave(&icp->reply_lock, flags);
	icp_fail_locked(icp, error);
	spin_unlock_irqrestore(&icp->reply_lock, flags);
}

#ifdef CONFIG_VIDEO_QCOM_ICP_REPLAY
static int icp_replay_match(const void *buf, size_t size, u32 type, u32 opcode,
			    u64 cookie1, u64 cookie2, u32 *rc);
static void icp_replay_register(struct icp_a5 *icp);
static void icp_replay_unregister(struct icp_a5 *icp);
#define icp_replay_waiting(icp)	((icp)->replay_rc)
#else
static inline void icp_replay_register(struct icp_a5 *icp) { }
static inline void icp_replay_unregister(struct icp_a5 *icp) { }
#define icp_replay_waiting(icp)	NULL
#endif

static int icp_reply_match(struct icp_a5 *icp, struct icp_waiter *waiter, const void *packet,
			   size_t size)
{
	if (icp_replay_waiting(icp))
#ifdef CONFIG_VIDEO_QCOM_ICP_REPLAY
		return icp_replay_match(packet, size, waiter->type, waiter->opcode,
					waiter->cookie1, waiter->cookie2, icp->replay_rc);
#else
		return -EINVAL;
#endif
	if (waiter->opcode == ICP_HFI_OP_IPE_FRAME_PROCESS)
		return icp_hfi_match_frame_response(packet, size, waiter->cookie1,
						    waiter->cookie2, &waiter->frame);
	if (waiter->cookie2)
		return icp_hfi_match_session_response(packet, size, waiter->type,
						      waiter->opcode, waiter->cookie1,
						      waiter->cookie2, &waiter->session);
	return icp_hfi_match_response(packet, size, waiter->type, waiter->cookie1);
}

static void icp_receive(struct icp_a5 *icp, const void *packet, size_t size)
{
	const struct icp_hfi_pkt_hdr *header = packet;
	struct icp_waiter *waiter;
	unsigned long flags;
	int ret;

	if (le32_to_cpu(header->type) == ICP_HFI_MSG_EVENT_NOTIFY) {
		icp_fail(icp, -EREMOTEIO);
		return;
	}
	spin_lock_irqsave(&icp->reply_lock, flags);
	list_for_each_entry(waiter, &icp->waiters, list) {
		ret = icp_reply_match(icp, waiter, packet, size);
		if (ret == -EAGAIN)
			continue;
		icp_waiter_finish(waiter, ret);
		if (ret)
			icp_fail_locked(icp, ret);
		break;
	}
	spin_unlock_irqrestore(&icp->reply_lock, flags);
}

/* A firmware log line: a header, then text that need not end in NUL. */
static void icp_log(struct icp_a5 *icp, const void *packet, size_t size)
{
	const struct icp_hfi_msg_debug *msg = packet;

	if (fw_debug && size > sizeof(*msg) && le32_to_cpu(msg->type) == ICP_HFI_MSG_SYS_DEBUG)
		dev_info(icp->dev, "A5: %.*s\n", (int)(size - sizeof(*msg)),
			 (const char *)(msg + 1));
}

static int icp_drain(struct icp_a5 *icp, unsigned int queue, unsigned int offset,
		     unsigned int words)
{
	__le32 packet[ICP_PACKET_WORDS];
	unsigned int budget = words / 2;
	int ret;

	while (budget--) {
		ret = icp_hfi_read(&icp->queues->q[queue], icp->shared + offset,
				   words, packet, ARRAY_SIZE(packet));
		if (ret <= 0)
			return ret;
		if (queue == ICP_HFI_Q_MSG)
			icp_receive(icp, packet, ret * sizeof(u32));
		else
			icp_log(icp, packet, ret * sizeof(u32));
	}
	return -EOVERFLOW;
}

static irqreturn_t icp_irq_thread(int irq, void *data)
{
	struct icp_a5 *icp = data;
	u32 status;
	int ret;

	status = readl(icp->sierra + A5_INT_STATUS);
	writel(status, icp->sierra + A5_INT_CLEAR);
	if (status & A5_WATCHDOG_IRQS) {
		icp_drain(icp, ICP_HFI_Q_DBG, ICP_DEBUG_OFF, ICP_DEBUG_WORDS);
		/* The firmware's failure reason: a size word, then text. */
		dev_err(icp->dev, "A5 watchdog %#x: %.256s\n", status,
			(const char *)icp->shared + ICP_SFR_OFF + sizeof(u32));
		icp_fail(icp, -EIO);
		return IRQ_HANDLED;
	}
	ret = icp_drain(icp, ICP_HFI_Q_MSG, ICP_MSG_OFF, ICP_MSG_WORDS);
	if (!ret)
		ret = icp_drain(icp, ICP_HFI_Q_DBG, ICP_DEBUG_OFF, ICP_DEBUG_WORDS);
	if (ret < 0)
		icp_fail(icp, ret);
	return IRQ_HANDLED;
}

/* The command mutex serializes the host producer. */
static int icp_send(struct icp_a5 *icp, const void *packet, size_t bytes)
{
	int ret;

	ret = icp_hfi_write(&icp->queues->q[ICP_HFI_Q_CMD],
			    icp->shared + ICP_CMD_OFF, ICP_CMD_WORDS, packet, bytes);
	if (!ret) {
		wmb();
		writel(1, icp->sierra + A5_HOST2ICP);
	}
	return ret;
}

static void icp_waiter_add(struct icp_a5 *icp, struct icp_waiter *waiter)
{
	unsigned long flags;

	init_completion(&waiter->done);
	waiter->result = -ETIMEDOUT;
	spin_lock_irqsave(&icp->reply_lock, flags);
	list_add_tail(&waiter->list, &icp->waiters);
	spin_unlock_irqrestore(&icp->reply_lock, flags);
}

/* A reply racing the timeout owns the same state transition under reply_lock. */
static void icp_expire(struct icp_a5 *icp, struct icp_waiter *waiter)
{
	unsigned long flags;

	spin_lock_irqsave(&icp->reply_lock, flags);
	if (!list_empty(&waiter->list))
		icp_fail_locked(icp, -ETIMEDOUT);
	spin_unlock_irqrestore(&icp->reply_lock, flags);
}

static int icp_transaction_reply(struct icp_a5 *icp, const void *packet, size_t bytes,
				 u32 reply_type, u32 opcode, u64 cookie1, u64 cookie2,
				 struct icp_hfi_session_result *result,
				 struct icp_hfi_frame_result *frame_result, bool *published)
{
	struct icp_waiter waiter = {
		.type = reply_type, .opcode = opcode, .cookie1 = cookie1, .cookie2 = cookie2,
	};
	int ret;

	if (published)
		*published = false;
	mutex_lock(&icp->command_lock);
	ret = atomic_read(&icp->fault);
	if (ret) {
		mutex_unlock(&icp->command_lock);
		return ret;
	}
	icp_waiter_add(icp, &waiter);
	ret = icp_send(icp, packet, bytes);
	if (published)
		*published = !ret;
	mutex_unlock(&icp->command_lock);
	if (ret)
		icp_fail(icp, ret);
	else if (!wait_for_completion_timeout(&waiter.done, msecs_to_jiffies(1000)))
		icp_expire(icp, &waiter);
	/* Off the list now, and the lock orders the result before this read. */
	spin_lock_irq(&icp->reply_lock);
	ret = waiter.result;
	spin_unlock_irq(&icp->reply_lock);
	if (!ret)
		ret = atomic_read(&icp->fault);
	if (!ret && result)
		*result = waiter.session;
	if (!ret && frame_result)
		*frame_result = waiter.frame;
	return ret;
}

static int icp_transaction_result(struct icp_a5 *icp, const void *packet, size_t bytes,
				  u32 reply_type, u32 opcode, u64 cookie1, u64 cookie2,
				  struct icp_hfi_session_result *result)
{
	return icp_transaction_reply(icp, packet, bytes, reply_type, opcode, cookie1,
				     cookie2, result, NULL, NULL);
}

static int icp_transaction(struct icp_a5 *icp, const void *packet, size_t bytes,
			    u32 reply_type, u64 cookie)
{
	return icp_transaction_result(icp, packet, bytes, reply_type, 0, cookie, 0, NULL);
}

static void icp_voltage_off(struct icp_a5 *icp)
{
	struct device *cx;

	if (!icp->cx_on)
		return;
	cx = icp->domains->pd_devs[2 + icp->soc->num_ipe];
	dev_pm_domain_set_performance_state(cx, 0);
	pm_runtime_put_sync(cx);
	icp->cx_on = false;
}

/* Power core 0 is TOP, 1 is BPS, then the IPEs: their clocks in that order. */
static unsigned int icp_core_clocks(const struct icp_soc *soc, unsigned int i,
				    unsigned int *first)
{
	unsigned int top = soc->num_clocks - ICP_CORE_CLOCKS * (1 + soc->num_ipe);

	*first = i ? top + ICP_CORE_CLOCKS * (i - 1) : 0;
	return i ? ICP_CORE_CLOCKS : top;
}

static int icp_enable_core(struct icp_a5 *icp, unsigned int i)
{
	unsigned int first, num = icp_core_clocks(icp->soc, i, &first);
	int ret;

	ret = pm_runtime_resume_and_get(icp->domains->pd_devs[i]);
	if (ret < 0)
		return ret;
	if (i) {
		/* No processing-domain handoff until a real IPE client exists. */
		ret = dev_pm_genpd_set_hwmode(icp->domains->pd_devs[i], false);
		if (ret)
			goto put_domain;
	}
	ret = clk_bulk_prepare_enable(num, &icp->clocks[first]);
	if (ret)
		goto put_domain;
	icp->powered++;
	return 0;
put_domain:
	pm_runtime_put_sync(icp->domains->pd_devs[i]);
	return ret;
}

/*
 * Stock CamX needs a frame's striped pixels (stripe overlaps included) / 0.73
 * cycles within the frame time (camxipenode.cpp UpdateClock,
 * camxtitan17xdefs.h IPE17xClockEfficiency); cam_icp sums the active contexts
 * (cam_icp_calc_total_clk) and votes the lowest level at or above the sum.
 */
/* ponytail: 30 fps assumed, the fastest sensor mode here; take the frame duration for faster modes */
static unsigned long icp_ipe_rate(const struct icp_soc *soc, u64 pixels)
{
	u64 need = div_u64(pixels * 30 * 100, 73);
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(soc->ipe_rates) - 1 && soc->ipe_rates[i] < need; i++)
		;
	return soc->ipe_rates[i];
}

/* Called with session_lock held. A frame of another session may be running. */
static int icp_ipe_set_rate(struct icp_a5 *icp)
{
	struct icp_ipe_session *session;
	unsigned int core, first;
	unsigned long rate;
	u64 pixels = 0;
	int ret = 0;

	list_for_each_entry(session, &icp->sessions, list)
		if (!session->closed && !session->dead)
			pixels += session->work_pixels;
	rate = icp_ipe_rate(icp->soc, pixels);
	if (rate == icp->ipe_rate)
		return 0;
	/* All IPE branch clocks share camcc_ipe_0_clk_src. */
	for (core = 0; core < icp->soc->num_ipe && !ret; core++) {
		icp_core_clocks(icp->soc, 2 + core, &first);
		ret = clk_set_rate(icp->clocks[first + ICP_CORE_CLOCKS - 1].clk, rate);
	}
	/* After a failure the shared RCG rate is unknown: set it again next time. */
	icp->ipe_rate = ret ? 0 : rate;
	return ret;
}

static int icp_power_on(struct icp_a5 *icp)
{
	const struct icp_soc *soc = icp->soc;
	struct device *cx = icp->domains->pd_devs[2 + soc->num_ipe];
	unsigned int i, first, num;
	int ret;

	ret = pm_runtime_resume_and_get(cx);
	if (ret < 0)
		return ret;
	/* Shared CAMNOC may already run at 480 MHz for IFE: preserve its rate.
	 * The stock maximum requires TURBO; this bounded boot provider holds it
	 * until all its clocks are disabled rather than racing another consumer.
	 */
	ret = dev_pm_domain_set_performance_state(cx, RPMH_REGULATOR_LEVEL_TURBO);
	if (ret) {
		pm_runtime_put_sync(cx);
		return ret;
	}
	icp->cx_on = true;
	ret = icc_set_bw(icp->ahb, 125000, 250000);
	if (ret)
		goto clear_voltage;
	ret = icc_set_bw(icp->memory, 40000, 40000);
	if (ret)
		goto clear_ahb;
	ret = icc_set_bw(icp->camnoc, 40000, 40000);
	if (ret)
		goto clear_memory;
	/* Obtain only top/shared access before inspecting a possible prior owner.
	 * Do not retune its CPU or touch BPS/IPE until A5_ENABLE is clear.
	 */
	ret = icp_enable_core(icp, 0);
	if (ret)
		goto unwind;
	if (readl(icp->sierra + A5_CONTROL) & A5_ENABLE) {
		icp->wedged = true;
		return -EBUSY;
	}
	for (i = 0; i < ARRAY_SIZE(soc->rates) && soc->rates[i].rate; i++) {
		ret = clk_set_rate(icp->clocks[soc->rates[i].clock].clk, soc->rates[i].rate);
		if (ret)
			goto unwind;
	}
	icp->ipe_rate = soc->ipe_rates[0];
	for (i = 1; i < 2 + soc->num_ipe; i++) {
		ret = icp_enable_core(icp, i);
		if (ret)
			goto unwind;
	}
	return 0;

unwind:
	while (icp->powered) {
		i = --icp->powered;
		num = icp_core_clocks(icp->soc, i, &first);
		clk_bulk_disable_unprepare(num, &icp->clocks[first]);
		pm_runtime_put_sync(icp->domains->pd_devs[i]);
	}
	icc_set_bw(icp->camnoc, 0, 0);
clear_memory:
	icc_set_bw(icp->memory, 0, 0);
clear_ahb:
	icc_set_bw(icp->ahb, 0, 0);
clear_voltage:
	icp_voltage_off(icp);
	return ret;
}

static void icp_power_off(struct icp_a5 *icp)
{
	unsigned int i, first, num;

	while (icp->powered) {
		i = --icp->powered;
		num = icp_core_clocks(icp->soc, i, &first);
		clk_bulk_disable_unprepare(num, &icp->clocks[first]);
		pm_runtime_put_sync(icp->domains->pd_devs[i]);
	}
	icc_set_bw(icp->camnoc, 0, 0);
	icc_set_bw(icp->memory, 0, 0);
	icc_set_bw(icp->ahb, 0, 0);
	icp_voltage_off(icp);
}

/* A bound context pins the DMA default domain against a sysfs type change. */
static int icp_context_probe(struct platform_device *pdev)
{
	return 0;
}

static struct platform_driver icp_context_driver = {
	.probe = icp_context_probe,
	.driver = {
		.name = "qcom-icp-iommu",
		.suppress_bind_attrs = true,
		.probe_type = PROBE_FORCE_SYNCHRONOUS,
	},
};

static int icp_register_context_device(struct icp_a5 *icp, struct fwnode_handle *fwnode)
{
	struct platform_device_info info = {
		.parent = icp->dev, .name = "qcom-icp-iommu",
		.id = PLATFORM_DEVID_NONE, .dma_mask = DMA_BIT_MASK(32),
		.fwnode = fwnode,
	};
	int ret;

	icp->context = platform_device_register_full(&info);
	if (!IS_ERR(icp->context))
		return 0;
	ret = PTR_ERR(icp->context);
	icp->context = NULL;
	return ret;
}

/* Device registration may resume its parent; never call this from runtime PM. */
static int icp_register_context(struct icp_a5 *icp)
{
	struct device_node *node;
	int ret;

	node = of_get_child_by_name(icp->dev->of_node, "iommu");
	if (!node)
		return -ENODEV;
	ret = icp_register_context_device(icp, of_fwnode_handle(node));
	if (ret)
		goto put_node;
	/* platform DMA configuration runs before the context driver's probe. */
	if (!icp->context->dev.driver)
		ret = -EPROBE_DEFER;
put_node:
	of_node_put(node);
	return ret;
}

static bool icp_reserved_range(struct list_head *regions, u64 start, u64 end)
{
	struct iommu_resv_region *region;
	u64 cursor = start;

	while (cursor < end) {
		u64 next = cursor;

		list_for_each_entry(region, regions, list) {
			u64 limit;

			if (region->type != IOMMU_RESV_RESERVED ||
			    check_add_overflow((u64)region->start, (u64)region->length, &limit))
				continue;
			if (region->start <= cursor && limit > next)
				next = limit;
		}
		if (next == cursor)
			return false;
		cursor = next;
	}
	return true;
}

static int icp_context_group_member(struct device *dev, void *data)
{
	return dev == data ? 0 : -EBUSY;
}

static int icp_configure_dma_context(struct icp_a5 *icp)
{
	struct device *dev = &icp->context->dev;
	struct iommu_group *group;
	LIST_HEAD(regions);
	int ret;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	dma_set_max_seg_size(dev, U32_MAX);
	/* DMA-BUF attachments must use the domain actually attached to the SIDs.
	 * A separately attached paging domain leaves DMA-IOMMU mappings behind
	 * in the inactive default domain, and imported SG pages are not public.
	 */
	icp->domain = iommu_get_domain_for_dev(dev);
	if (!icp->domain || !iommu_is_dma_domain(icp->domain) || !dev_dma_iommu(dev))
		return -ENODEV;
	group = iommu_group_get(dev);
	if (!group)
		return -ENODEV;
	ret = iommu_group_for_each_dev(group, dev, icp_context_group_member);
	iommu_group_put(group);
	if (ret)
		return ret;
	iommu_get_resv_regions(dev, &regions);
	ret = icp_reserved_range(&regions, 0, ICP_IMAGE_IOVA) &&
	      icp_reserved_range(&regions, (u64)ICP_IMAGE_IOVA + ICP_IMAGE_SIZE,
				  (u64)U32_MAX + 1) ? 0 : -EINVAL;
	iommu_put_resv_regions(dev, &regions);
	return ret;
}

static void icp_mapping(struct icp_a5 *icp, unsigned int i,
			u32 *iova, phys_addr_t *phys, size_t *size)
{
	static const u32 addresses[] = { 0, ICP_SHARED_IOVA, ICP_SECHEAP_IOVA, ICP_QDSS_IOVA };
	static const size_t lengths[] = { ICP_FW_SIZE, ICP_HFI_SIZE, ICP_HEAP_SIZE, ICP_TRACE_SIZE };
	static const size_t offsets[] = { 0, 0, ICP_HFI_SIZE, ICP_HFI_SIZE + ICP_HEAP_SIZE };

	*iova = addresses[i];
	*size = lengths[i];
	*phys = i ? sg_phys(icp->shared_sgt.sgl) + offsets[i] : icp->firmware_phys;
}

static void icp_unmap(struct icp_a5 *icp)
{
	phys_addr_t phys;
	size_t size;
	u32 iova;

	while (icp->mapped) {
		icp_mapping(icp, --icp->mapped, &iova, &phys, &size);
		if (iommu_unmap(icp->domain, iova, size) != size)
			dev_err(icp->dev, "incomplete ICP unmap at %#x\n", iova);
	}
}

static int icp_map(struct icp_a5 *icp)
{
	phys_addr_t phys;
	size_t size;
	u32 iova;
	int ret;

	for (icp->mapped = 0; icp->mapped < 4; icp->mapped++) {
		icp_mapping(icp, icp->mapped, &iova, &phys, &size);
		ret = iommu_map(icp->domain, iova, phys, size,
				IOMMU_READ | IOMMU_WRITE | (icp->mapped ? 0 : IOMMU_PRIV),
				GFP_KERNEL);
		if (ret) {
			icp_unmap(icp);
			return ret;
		}
	}
	return 0;
}

static int icp_config_alloc(struct icp_a5 *icp, struct icp_config_buffer *buffer)
{
	u64 end;

	buffer->size = PAGE_ALIGN(sizeof(struct icp_ipe_config_io));
	buffer->cpu = dma_alloc_coherent(&icp->context->dev, buffer->size,
					 &buffer->dma, GFP_KERNEL);
	if (!buffer->cpu)
		return -ENOMEM;
	if (check_add_overflow((u64)buffer->dma, (u64)buffer->size, &end) ||
	    buffer->dma < ICP_IMAGE_IOVA || end > (u64)ICP_IMAGE_IOVA + ICP_IMAGE_SIZE) {
		dma_free_coherent(&icp->context->dev, buffer->size, buffer->cpu, buffer->dma);
		memset(buffer, 0, sizeof(*buffer));
		return -ERANGE;
	}
	buffer->iova = buffer->dma;
	return 0;
}

/* Called after MEM_UNMAP/DESTROY ACKs, or stop with no outstanding image DMA. */
static int icp_config_release(struct icp_a5 *icp, struct icp_config_buffer *buffer)
{
	if (!buffer->cpu)
		return 0;
	dma_free_coherent(&icp->context->dev, buffer->size, buffer->cpu, buffer->dma);
	memset(buffer, 0, sizeof(*buffer));
	return 0;
}

static const struct icp_config_buffer_ops icp_config_ops = {
	.alloc = icp_config_alloc,
	.release = icp_config_release,
};

/* Session lock serializes cookies and lifecycle; command lock owns the ring. */
static int icp_session_cookie(struct icp_a5 *icp, u64 *cookie)
{
	if (icp->serial == U64_MAX) {
		icp_fail(icp, -EOVERFLOW);
		return -EOVERFLOW;
	}
	*cookie = ++icp->serial;
	return 0;
}

static int icp_session_command(struct icp_ipe_session *session, u32 opcode,
			       const void *payload, size_t size,
			       struct icp_hfi_session_result *result)
{
	struct icp_a5 *icp = session->icp;
	/* The async header, one handle and the longest payload: a job's regions. */
	__le32 packet[9 + ICP_HFI_MEM_MAP_WORDS(ICP_IPE_JOB_MAX_REGIONS)];
	u32 command_type, reply_type;
	bool indirect;
	u64 cookie;
	int ret;

	ret = icp_session_cookie(icp, &cookie);
	if (ret)
		return ret;
	indirect = opcode == ICP_HFI_OP_IPE_CONFIG_IO || opcode == ICP_HFI_OP_BPS_CONFIG_IO;
	command_type = indirect ?
		ICP_HFI_CMD_IPEBPS_ASYNC_INDIRECT : ICP_HFI_CMD_IPEBPS_ASYNC_DIRECT;
	reply_type = indirect ?
		ICP_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK : ICP_HFI_MSG_IPEBPS_ASYNC_DIRECT_ACK;
	ret = icp_hfi_async_pack(packet, sizeof(packet), command_type, opcode,
				 session->cookie, cookie, session->handle, payload, size);
	if (ret < 0)
		return ret;
	return icp_transaction_result(icp, packet, ret, reply_type, opcode,
				      session->cookie, cookie, result);
}

static void icp_session_tf_free(struct icp_ipe_session *session)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(session->tf_reference); i++) {
		struct icp_ipe_buffer *reference = &session->tf_reference[i];

		if (reference->vaddr)
			dma_free_coherent(&session->icp->context->dev, reference->size,
					  reference->vaddr, reference->iova);
		memset(reference, 0, sizeof(*reference));
	}
}

/* Both slots are session-owned; only a completed frame advances their history. */
static int icp_session_tf_allocate(struct icp_ipe_session *session)
{
	const struct icp_ipe_config *config = &session->format;
	size_t luma, size;
	unsigned int i;

	if (!config->tf_enable || session->tf_reference[0].vaddr)
		return 0;
	if (check_mul_overflow((size_t)config->stride, (size_t)config->height, &luma) ||
	    check_add_overflow(luma, luma / 2, &size))
		return -EOVERFLOW;
	if (config->video)
		size = icp_ipe_video_ref_size(icp_ipe_video_size(config->width, config->height));
	size = PAGE_ALIGN(size);
	for (i = 0; i < ARRAY_SIZE(session->tf_reference); i++) {
		struct icp_ipe_buffer *reference = &session->tf_reference[i];
		dma_addr_t iova;

		reference->vaddr = dma_alloc_coherent(&session->icp->context->dev, size,
						       &iova, GFP_KERNEL);
		if (!reference->vaddr) {
			icp_session_tf_free(session);
			return -ENOMEM;
		}
		reference->iova = iova;
		reference->size = size;
	}
	icp_ipe_tf_history_reset(&session->tf_history);
	return 0;
}

static int icp_session_map(struct icp_ipe_session *session, bool map)
{
	const struct icp_hfi_mem_map region = {
		.count = cpu_to_le32(1),
		.start = cpu_to_le32(session->config.iova),
		.length = cpu_to_le32(session->config.size),
	};
	int ret;

	/* Even a failed command may have changed the firmware page tables. */
	if (map)
		session->firmware_mapped = true;
	ret = icp_session_command(session, map ? ICP_HFI_OP_MEM_MAP : ICP_HFI_OP_MEM_UNMAP,
				   &region, sizeof(region), NULL);
	if (!ret && !map)
		session->firmware_mapped = false;
	return ret;
}

/* The caller holds session_lock. Called after confirmed hardware quiescence. */
static bool icp_has_inflight_frame(struct icp_a5 *icp)
{
	struct icp_ipe_session *session;

	list_for_each_entry(session, &icp->sessions, list)
		if (session->frame_submitted)
			return true;
	return false;
}

static int icp_retire_sessions(struct icp_a5 *icp)
{
	struct icp_ipe_session *session, *next;
	int ret, error = 0;

	/* CPU halt and reset ACKs cannot retire an uncertain image-engine DMA. */
	if (icp_has_inflight_frame(icp)) {
		icp->wedged = true;
		return -EBUSY;
	}

	list_for_each_entry_safe(session, next, &icp->sessions, list) {
		if (!session->dead && !session->closed)
			icp->active_sessions--;
		session->dead = true;
		session->firmware_mapped = false;
		icp_ipe_job_release(session->job);
		session->job = NULL;
		icp_ipe_import_cache_release(&session->imports);
		icp_session_tf_free(session);
		icp_bps_release(session);
		ret = icp->buffer_ops->release(icp, &session->config);
		if (ret) {
			dev_warn(icp->dev, "retaining ICP configuration after release failure: %d\n", ret);
			icp->wedged = true;
			icp_fail(icp, ret);
			error = error ?: ret;
			continue;
		}
		if (session->closed)
			icp_session_free(session);
	}
	return error;
}

/* Called while session_lock is held; the refs must not outlive the sessions. */
static void icp_drop_session_pm(struct icp_a5 *icp)
{
	struct icp_ipe_session *session;

	list_for_each_entry(session, &icp->sessions, list) {
		if (!session->pm_held)
			continue;
		session->pm_held = false;
		pm_runtime_put_noidle(icp->dev);
	}
}

/* The caller holds the device lock, so no new frame starts, but not session_lock. */
static void icp_frames_drain(struct icp_a5 *icp)
{
	wait_event(icp->idle, !READ_ONCE(icp->frames));
}

/*
 * A frame waits for the firmware without the locks, so that it can run the
 * frame of another session meanwhile: a viewfinder does not stop for a photo.
 * The caller holds the device lock and session_lock. Until icp_frame_end() no
 * path that stops the hardware or releases a session's memory gets past
 * icp_frames_drain().
 */
static void icp_frame_begin(struct icp_ipe_session *session)
{
	struct icp_a5 *icp = session->icp;

	session->running = true;
	WRITE_ONCE(icp->frames, icp->frames + 1);
	mutex_unlock(&icp->session_lock);
	device_unlock(icp->dev);
}

/*
 * Called with session_lock held, once the session's state is settled. Returns
 * with the device lock too: a fault may need icp_recover().
 */
static void icp_frame_end(struct icp_ipe_session *session)
{
	struct icp_a5 *icp = session->icp;

	WRITE_ONCE(icp->frames, icp->frames - 1);
	mutex_unlock(&icp->session_lock);
	wake_up_all(&icp->idle);
	device_lock(icp->dev);
	mutex_lock(&icp->session_lock);
	/* From here the locks protect the session from icp_ipe_session_destroy(). */
	WRITE_ONCE(session->running, false);
	wake_up_all(&icp->idle);
}

/*
 * After a failure of the firmware or of a frame: end every session and collapse
 * the hardware, as the vendor's recovery does, so that the next open boots the
 * firmware anew. The caller holds the device lock and session_lock, which is
 * dropped for the suspend. No session can come or go under the device lock.
 */
static void icp_recover(struct icp_a5 *icp)
{
	int ret, fault = atomic_read(&icp->fault);

	if (!icp->started || icp->wedged || !fault)
		return;
	dev_err(icp->dev, "ICP failed: %d; ending all sessions and restarting it\n", fault);
	mutex_unlock(&icp->session_lock);
	/* The fault has woken them all. */
	icp_frames_drain(icp);
	mutex_lock(&icp->session_lock);
	icp_drop_session_pm(icp);
	mutex_unlock(&icp->session_lock);
	ret = pm_runtime_suspend(icp->dev);
	mutex_lock(&icp->session_lock);
	/* -EAGAIN: another user holds the device and collapses it with its last put. */
	if (ret < 0 && ret != -EAGAIN)
		dev_err(icp->dev, "ICP restart failed: %d\n", ret);
}

static int icp_session_create(struct device *provider, const atomic_t *cancelled,
			      u32 handle_type, struct icp_ipe_session **out)
{
	struct icp_hfi_create_handle create = {
		.size = cpu_to_le32(sizeof(create)),
		.type = cpu_to_le32(ICP_HFI_CMD_IPEBPS_CREATE_HANDLE),
		.handle_type = cpu_to_le32(handle_type),
	};
	struct icp_hfi_session_result result;
	struct icp_ipe_session *session, *other;
	struct icp_a5 *icp;
	u64 cookie;
	int ret;

	if (!provider || !out)
		return -EINVAL;
	*out = NULL;
	session = kzalloc(sizeof(*session), GFP_KERNEL);
	if (!session)
		return -ENOMEM;
	device_lock(provider);
	if (cancelled && atomic_read(cancelled)) {
		ret = -ECANCELED;
		goto free;
	}
	icp = dev_get_drvdata(provider);
	if (!icp || icp->dev != provider || icp->removing) {
		ret = -ENODEV;
		goto free;
	}
	/* The firmware may have died with sessions open and no frame running. */
	mutex_lock(&icp->session_lock);
	icp_recover(icp);
	mutex_unlock(&icp->session_lock);
	ret = pm_runtime_resume_and_get(provider);
	if (ret < 0)
		goto free;
	mutex_lock(&icp->session_lock);
	ret = atomic_read(&icp->fault);
	if (ret || !icp->hfi_ready || icp->system_suspending) {
		ret = ret ?: (icp->system_suspending ? -EBUSY : -EIO);
		goto put_pm;
	}
	if (!try_module_get(THIS_MODULE)) {
		ret = -ENODEV;
		goto put_pm;
	}
	kref_get(&icp->reference);
	session->icp = icp;
	session->is_bps = handle_type == ICP_HFI_HANDLE_BPS;
	session->pm_held = true;
	list_add_tail(&session->list, &icp->sessions);
	icp->active_sessions++;
	ret = icp_session_cookie(icp, &session->cookie);
	if (!ret)
		ret = icp_session_cookie(icp, &cookie);
	if (ret)
		goto retire;
	create.user_data1 = cpu_to_le64(session->cookie);
	create.user_data2 = cpu_to_le64(cookie);
	ret = icp_transaction_result(icp, &create, sizeof(create),
				      ICP_HFI_MSG_IPEBPS_CREATE_HANDLE_ACK, 0,
				      session->cookie, cookie, &result);
	if (ret)
		goto retire;
	list_for_each_entry(other, &icp->sessions, list)
		if (other != session && !other->dead && other->handle == result.handle) {
			ret = -EPROTO;
			icp_fail(icp, ret);
			goto retire;
		}
	session->handle = result.handle;
	*out = session;
	mutex_unlock(&icp->session_lock);
	device_unlock(provider);
	return 0;

retire:
	session->closed = true;
	session->dead = true;
	session->pm_held = false;
	icp->active_sessions--;
	mutex_unlock(&icp->session_lock);
	/* A failed create may have allocated an unknown firmware handle. */
	pm_runtime_put_sync_suspend(provider);
	device_unlock(provider);
	return ret;
put_pm:
	mutex_unlock(&icp->session_lock);
	pm_runtime_put_sync_suspend(provider);
free:
	device_unlock(provider);
	kfree(session);
	return ret;
}

int icp_ipe_session_create(struct device *provider, struct icp_ipe_session **out)
{
	return icp_session_create(provider, NULL, ICP_HFI_HANDLE_IPE_RT, out);
}

int icp_ipe_still_session_create(struct device *provider, struct icp_ipe_session **out)
{
	return icp_session_create(provider, NULL, still_rt ? ICP_HFI_HANDLE_IPE_RT :
				  ICP_HFI_HANDLE_IPE_NON_RT, out);
}

#if IS_ENABLED(CONFIG_VIDEO_QCOM_ICP_HW_TEST)
int icp_hw_test_session_create(struct device *provider, const atomic_t *cancelled,
			       struct icp_ipe_session **out)
{
	return icp_session_create(provider, cancelled, ICP_HFI_HANDLE_IPE_RT, out);
}
#endif

int icp_ipe_session_configure(struct icp_ipe_session *session,
			      const struct icp_ipe_config *config,
			      struct icp_ipe_requirements *requirements)
{
	struct icp_ipe_config_io prepared;
	struct icp_hfi_session_result result;
	struct icp_a5 *icp;
	__le32 address;
	int ret;

	if (!session || !config || !requirements)
		return -EINVAL;
	ret = icp_ipe_config_build(&prepared, config, 0);
	if (ret)
		return ret;
	icp = session->icp;
	device_lock(icp->dev);
	mutex_lock(&icp->session_lock);
	ret = atomic_read(&icp->fault);
	if (icp->removing || session->dead)
		ret = -ENODEV;
	else if (icp->system_suspending)
		ret = -EBUSY;
	else if (!ret && session->is_bps)
		ret = -EINVAL;
	else if (!ret && (session->configured || session->config.cpu))
		ret = -EBUSY;
	if (ret)
		goto unlock;
	ret = icp->buffer_ops->alloc(icp, &session->config);
	if (ret)
		goto unlock;
	memcpy(session->config.cpu, &prepared, sizeof(prepared));
	/* Publish the owned CONFIG_IO bytes before its indirect ring command. */
	dma_wmb();
	ret = icp_session_map(session, true);
	if (ret)
		goto unlock;
	address = cpu_to_le32(session->config.iova);
	ret = icp_session_command(session, ICP_HFI_OP_IPE_CONFIG_IO,
				   &address, sizeof(address), &result);
	if (ret)
		goto unlock;
	requirements->scratch_bytes = result.scratch_size;
	requirements->cdm_bytes = result.cdm_size;
	session->format = *config;
	session->requirements = *requirements;
	icp_ipe_tf_history_reset(&session->tf_history);
	session->configured = true;
unlock:
	mutex_unlock(&icp->session_lock);
	device_unlock(icp->dev);
	return ret;
}

/*
 * The firmware reads and writes only the work memory, and maps it once, as stock maps
 * its command buffers for the stream. The images are for the engine alone.
 */
static int icp_session_work_map(struct icp_ipe_session *session, bool map)
{
	struct icp_ipe_work *work = &session->imports.work;
	/* struct icp_hfi_mem_map, with one start and length per region. */
	__le32 regions[ICP_HFI_MEM_MAP_WORDS(ICP_IPE_JOB_WORK_COUNT)] = {};
	unsigned int count = 0, i;
	int ret;

	if (work->mapped == map)
		return 0;
	for (i = 0; i < ARRAY_SIZE(work->buffer); i++) {
		if (!work->buffer[i].size)
			continue;
		regions[3 + 2 * count] = cpu_to_le32(work->buffer[i].iova);
		regions[4 + 2 * count++] = cpu_to_le32(work->buffer[i].size);
	}
	regions[2] = cpu_to_le32(count);
	/* A lost MAP reply still leaves these extents potentially FW-owned. */
	work->mapped = true;
	ret = icp_session_command(session, map ? ICP_HFI_OP_MEM_MAP : ICP_HFI_OP_MEM_UNMAP,
				  regions, ICP_HFI_MEM_MAP_WORDS(count) * sizeof(__le32), NULL);
	if (!ret)
		work->mapped = map;
	return ret;
}

/* images: those of a multi-frame job, instead of input, output, ds and keep. */
static int icp_session_process(struct icp_ipe_session *session, struct dma_buf *const *images,
			       struct dma_buf *input, struct dma_buf *output,
			       struct dma_buf *const *ds, const struct icp_ipe_iq *iq,
			       unsigned int keep, u32 request_id,
			       struct icp_ipe_process_status *status)
{
	const struct icp_ipe_buffer *reference_input = NULL, *reference_output = NULL;
	unsigned int reference_read, reference_write;
	struct icp_hfi_frame_result result;
	struct icp_a5 *icp;
	__le32 packet[10], address;
	u64 cookie;
	bool completed = false;
	int ret, bytes;

	if (!status)
		return -EINVAL;
	memset(status, 0, sizeof(*status));
	if (!session)
		return -EINVAL;
	icp = session->icp;
	device_lock(icp->dev);
	mutex_lock(&icp->session_lock);
	ret = atomic_read(&icp->fault);
	if (icp->removing || session->dead)
		ret = -ENODEV;
	else if (icp->system_suspending || session->job)
		ret = -EBUSY;
	else if (!session->configured || session->is_bps)
		ret = -EINVAL;
	else if (!icp->hfi_ready)
		ret = -EHOSTDOWN;
	else if (!icp->pc_disabled)
		ret = -EOPNOTSUPP;
	if (ret)
		goto unlock;
	/* Active optional IQ still needs a qualified hardware client. */
	if (!!images != !!session->format.mf ||
	    (!images && session->format.tf_enable !=
			(iq && iq->tf_enable && !session->format.still))) {
		ret = -EINVAL;
		goto unlock;
	}
	{
		struct icp_ipe_stripe_info info;

		/* A size query: -ENOSPC with info filled. */
		if (icp_ipe_stripe_build(&session->format, iq, NULL, 0, false,
					 &info) == -ENOSPC)
			session->work_pixels = info.work_pixels;
	}
	/* A rate the clock refuses only slows the IPE; the frame stays safe. */
	ret = icp_ipe_set_rate(icp);
	if (ret)
		dev_warn_ratelimited(icp->dev, "IPE clock not raised: %d, running at the current rate\n",
				     ret);
	ret = icp_session_tf_allocate(session);
	if (ret)
		goto unlock;
	if (session->format.tf_enable) {
		icp_ipe_tf_history_plan(&session->tf_history, &reference_read, &reference_write);
		reference_output = &session->tf_reference[reference_write];
		if (reference_read != ICP_IPE_TF_REFERENCE_CURRENT)
			reference_input = &session->tf_reference[reference_read];
	}
prepare:
	if (images)
		ret = icp_ipe_job_prepare_mf(&icp->context->dev, &session->format,
					     &session->requirements, iq, images,
					     &session->imports, request_id, 0, &session->job);
	else
		ret = icp_ipe_job_prepare_cached(&icp->context->dev, &session->format,
						 &session->requirements, iq, input, output,
						 reference_input, reference_output, ds,
						 &session->imports, keep, request_id, 0,
						 &session->job);
	if (ret == -ESTALE && session->imports.work.mapped) {
		ret = icp_session_work_map(session, false);
		if (!ret)
			goto prepare;
	}
	if (ret)
		goto unlock;
	ret = icp_session_work_map(session, true);
	if (ret)
		goto unlock;
	ret = icp_session_cookie(icp, &cookie);
	if (ret)
		goto unlock;
	address = cpu_to_le32(icp_ipe_job_frame_iova(session->job));
	bytes = icp_hfi_async_pack(packet, sizeof(packet), ICP_HFI_CMD_IPEBPS_ASYNC_INDIRECT,
				   ICP_HFI_OP_IPE_FRAME_PROCESS, session->cookie, cookie,
				   session->handle, &address, sizeof(address));
	if (bytes < 0) {
		ret = bytes;
		goto unlock;
	}
	dma_wmb();
	icp_frame_begin(session);
	ret = icp_transaction_reply(icp, packet, bytes, ICP_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK,
				     ICP_HFI_OP_IPE_FRAME_PROCESS, session->cookie, cookie,
				     NULL, &result, &session->frame_submitted);
	mutex_lock(&icp->session_lock);
	if (!ret)
		ret = icp_ipe_job_result_validate(session->job, &result);
	if (ret && session->frame_submitted) {
		icp_fail(icp, ret);
		dev_err(icp->dev, "IPE frame %u failed: %d\n", request_id, ret);
	} else if (!ret) {
		/* The matched successful firmware completion follows engine idle events. */
		completed = true;
		session->frame_submitted = false;
		icp_ipe_job_release(session->job);
		session->job = NULL;
		if (session->format.tf_enable)
			icp_ipe_tf_history_complete(&session->tf_history);
	}
	icp_frame_end(session);
unlock:
	/* On success the session and its job are gone from the hardware. */
	icp_recover(icp);
	status->frame_completed = completed;
	status->dma_retained = !!session->job;
	status->dma_uncertain = session->frame_submitted;
	mutex_unlock(&icp->session_lock);
	device_unlock(icp->dev);
	return ret;
}

int icp_ipe_session_process_keep(struct icp_ipe_session *session, struct dma_buf *input,
				 struct dma_buf *output, struct dma_buf *const *ds,
				 const struct icp_ipe_iq *iq, unsigned int keep,
				 u32 request_id,
				 struct icp_ipe_process_status *status)
{
	return icp_session_process(session, NULL, input, output, ds, iq, keep, request_id,
				   status);
}

int icp_ipe_session_process_mf(struct icp_ipe_session *session, struct dma_buf *const *images,
			       const struct icp_ipe_iq *iq, u32 request_id,
			       struct icp_ipe_process_status *status)
{
	if (!images)
		return -EINVAL;
	return icp_session_process(session, images, NULL, NULL, NULL, iq, 0, request_id, status);
}

int icp_ipe_session_process_iq(struct icp_ipe_session *session, struct dma_buf *input,
			       struct dma_buf *output, const struct icp_ipe_iq *iq,
			       u32 request_id, struct icp_ipe_process_status *status)
{
	return icp_ipe_session_process_keep(session, input, output, NULL, iq, 0, request_id,
					    status);
}

int icp_ipe_session_process(struct icp_ipe_session *session, struct dma_buf *input,
			    struct dma_buf *output, u32 request_id,
			    struct icp_ipe_process_status *status)
{
	return icp_ipe_session_process_iq(session, input, output, NULL, request_id, status);
}

int icp_ipe_session_reset_tf(struct icp_ipe_session *session)
{
	struct icp_a5 *icp;
	int ret = 0;

	if (!session)
		return -EINVAL;
	icp = session->icp;
	device_lock(icp->dev);
	mutex_lock(&icp->session_lock);
	if (icp->removing || session->dead)
		ret = -ENODEV;
	else if (session->job)
		ret = -EBUSY;
	else if (!session->configured || !session->format.tf_enable)
		ret = -EINVAL;
	if (!ret)
		icp_ipe_tf_history_reset(&session->tf_history);
	mutex_unlock(&icp->session_lock);
	device_unlock(icp->dev);
	return ret;
}

int icp_ipe_session_destroy(struct icp_ipe_session *session)
{
	const __le32 abort[4] = {};
	const __le64 destroy = 0;
	struct icp_a5 *icp;
	struct device *dev;
	int ret = 0, pm_ret;
	bool retired, put_pm;

	if (!session)
		return -EINVAL;
	icp = session->icp;
	dev = icp->dev;
	/* The consumed session may hold the last reference after provider unbind. */
	kref_get(&icp->reference);
	__module_get(THIS_MODULE);
	wait_event(icp->idle, !READ_ONCE(session->running));
	device_lock(dev);
	mutex_lock(&icp->session_lock);
	if (!icp->removing && !session->dead) {
		ret = icp_session_command(session, session->is_bps ?
					  ICP_HFI_OP_BPS_ABORT : ICP_HFI_OP_IPE_ABORT,
					  abort, sizeof(abort), NULL);
		if (!ret)
			ret = icp_session_work_map(session, false);
		if (!ret && session->bps)
			ret = icp_bps_images_unmap(session);
		if (!ret && session->bps)
			ret = icp_bps_work_unmap(session);
		if (!ret && session->firmware_mapped)
			ret = icp_session_map(session, false);
		if (!ret)
			ret = icp_session_command(session, session->is_bps ?
						  ICP_HFI_OP_BPS_DESTROY : ICP_HFI_OP_IPE_DESTROY,
						  &destroy, sizeof(destroy), NULL);
		if (!ret)
			ret = icp->buffer_ops->release(icp, &session->config);
		if (!ret) {
			icp_ipe_job_release(session->job);
			session->job = NULL;
			icp_ipe_import_cache_release(&session->imports);
			icp_session_tf_free(session);
			icp_bps_release(session);
		}
		if (ret)
			icp_fail(icp, ret);
	} else if (session->config.cpu && icp->wedged) {
		ret = -EIO;
	}
	session->closed = true;
	/* Best effort: a failed lowering keeps the higher rate. */
	if (!icp->removing && !icp->wedged)
		icp_ipe_set_rate(icp);
	put_pm = session->pm_held;
	session->pm_held = false;
	if (!session->dead)
		icp->active_sessions--;
	retired = !ret && !session->config.cpu && !session->job && !session->bps;
	if (retired)
		icp_session_free(session);
	mutex_unlock(&icp->session_lock);
	/* Last reference attempts halt; uncertain mappings remain owned until then. */
	if (put_pm) {
		pm_ret = pm_runtime_put_sync_suspend(dev);
		if (!ret && pm_ret < 0)
			ret = pm_ret;
	}
	device_unlock(dev);
	kref_put(&icp->reference, icp_release);
	module_put(THIS_MODULE);
	return ret;
}

#include "icp-bps.c"

/*
 * Called only from the powered, exclusively owned boot path, before halt.
 * These are HFI general-purpose registers, not interrupt status/clear ports.
 * Read the programmed addresses/sizes and the firmware's version checkpoints;
 * the response argument is the failing read/poll result, not a later sample.
 * The remaining reads are sequential observations, not a latched snapshot.
 */
static void icp_boot_error(struct icp_a5 *icp, const char *stage,
			   u32 response, int error)
{
	dev_err(icp->dev, "HFI %s failed: %d, response=%#x fw=%#x api=%#x request=%#x\n",
		stage, error, response, readl(icp->sierra + HFI_FW_VERSION),
		readl(icp->sierra + HFI_API_VERSION),
		readl(icp->sierra + HFI_INIT_REQUEST));
	dev_err(icp->dev, "HFI shared=%#x/%#x queues=%#x sfr=%#x\n",
		readl(icp->sierra + HFI_SHARED_PTR),
		readl(icp->sierra + HFI_SHARED_LEN),
		readl(icp->sierra + HFI_QUEUE_PTR),
		readl(icp->sierra + HFI_SFR_PTR));
	dev_err(icp->dev, "HFI heap=%#x/%#x trace=%#x/%#x image=%#x/%#x\n",
		readl(icp->sierra + HFI_HEAP_PTR),
		readl(icp->sierra + HFI_HEAP_LEN),
		readl(icp->sierra + HFI_TRACE_PTR),
		readl(icp->sierra + HFI_TRACE_LEN),
		readl(icp->sierra + HFI_IMAGE_PTR),
		readl(icp->sierra + HFI_IMAGE_LEN));
}

static void icp_boot_start_cpu(struct icp_a5 *icp)
{
	KUNIT_STATIC_STUB_REDIRECT(icp_boot_start_cpu, icp);

	icp->started = true;
	writel(A5_ENABLE, icp->sierra + A5_CONTROL);
	writel(0x10, icp->sierra + A5_RESET);
	writel(A5_ENABLE | A5_WAKE | A5_CLOCK_GATE_WFI, icp->sierra + A5_CONTROL);
}

static int icp_boot(struct icp_a5 *icp)
{
	static const u32 addresses[] = {
		ICP_SHARED_IOVA + ICP_CMD_OFF, ICP_SHARED_IOVA + ICP_MSG_OFF,
		ICP_SHARED_IOVA + ICP_DEBUG_OFF,
	};
	static const u32 words[] = { ICP_CMD_WORDS, ICP_MSG_WORDS, ICP_DEBUG_WORDS };
	u32 response;
	int ret;

	writel(0, icp->sierra + A5_INT_ENABLE);
	icp->pc_disabled = false;
	writel(~0U, icp->sierra + A5_INT_CLEAR);
	writel(0, icp->sierra + HFI_INIT_REQUEST);
	writel(0, icp->sierra + HFI_INIT_RESPONSE);
	response = readl(icp->sierra + HFI_INIT_RESPONSE);
	if (response) {
		icp_boot_error(icp, "response clear", response, -EPROTO);
		return -EPROTO;
	}
	/* Follow the A5 startup sequence before publishing the HFI GP values. */
	icp_boot_start_cpu(icp);
	memset(icp->shared, 0, ICP_DMA_SIZE);
	icp_hfi_qtbl_init(icp->queues, addresses, words);
	*(__le32 *)(icp->shared + ICP_SFR_OFF) = cpu_to_le32(SZ_4K);
	wmb();
	writel(ICP_SHARED_IOVA, icp->sierra + HFI_QUEUE_PTR);
	writel(ICP_SHARED_IOVA + ICP_SFR_OFF, icp->sierra + HFI_SFR_PTR);
	writel(ICP_SHARED_IOVA, icp->sierra + HFI_SHARED_PTR);
	writel(ICP_SHARED_SIZE, icp->sierra + HFI_SHARED_LEN);
	writel(ICP_SECHEAP_IOVA, icp->sierra + HFI_HEAP_PTR);
	writel(ICP_HEAP_SIZE, icp->sierra + HFI_HEAP_LEN);
	writel(ICP_QDSS_IOVA, icp->sierra + HFI_TRACE_PTR);
	writel(ICP_TRACE_SIZE, icp->sierra + HFI_TRACE_LEN);
	writel(ICP_IMAGE_IOVA, icp->sierra + HFI_IMAGE_PTR);
	writel(ICP_HFI_IMAGE_SIZE, icp->sierra + HFI_IMAGE_LEN);
	wmb();
	writel(1, icp->sierra + HFI_INIT_REQUEST);
	ret = readl_poll_timeout(icp->sierra + HFI_INIT_RESPONSE, response,
				 response, 100, 500000);
	if (ret || response != 1) {
		icp_boot_error(icp, "initialization", response, ret ?: -EPROTO);
		return ret ?: -EPROTO;
	}
	/*
	 * A crashed firmware leaves its watchdog expired, and it keeps running while
	 * another camera block holds TITAN_TOP. The new firmware has rearmed it by now.
	 */
	writel(A5_WATCHDOG_IRQS, icp->sierra + A5_INT_CLEAR);
	enable_irq(icp->irq);
	icp->irq_enabled = true;
	writel(A5_HOST_IRQ | A5_WATCHDOG_IRQS, icp->sierra + A5_INT_ENABLE);
	return 0;
}

static int icp_initialize(struct icp_a5 *icp)
{
	const struct icp_hfi_pkt_hdr init = {
		.size = cpu_to_le32(sizeof(init)), .type = cpu_to_le32(ICP_HFI_CMD_SYS_INIT),
	};
	const u32 properties[] = { ICP_HFI_PROP_UBWC_CFG, 0x73, 0x1cf };
	/*
	 * By default the firmware dumps the engine state into the frame's CDM buffer
	 * when a frame fails. For that it maps the whole image region, which fails
	 * over our MEM_MAPs, and then frees the mapping it did not get: a data abort,
	 * where the plain answer is an error reply. Nothing here reads such a dump.
	 */
	const u32 dump[] = { ICP_HFI_PROP_FW_DUMP_CFG, ICP_HFI_FW_DUMP_DISABLED };
	const u32 pc_policy[] = { ICP_HFI_PROP_IPE_BPS_PC, 0, icp->soc->pc_cores };
	__le32 ubwc[6];
	__le32 pc[6];
	struct icp_hfi_ping ping = {
		.size = cpu_to_le32(sizeof(ping)), .type = cpu_to_le32(ICP_HFI_CMD_SYS_PING),
	};
	u64 cookie;
	int ret;

	ret = icp_transaction(icp, &init, sizeof(init), ICP_HFI_MSG_SYS_INIT_DONE, 0);
	if (ret)
		return ret;
	icp->hfi_ready = true;
	ret = icp_hfi_set_property_pack(ubwc, sizeof(ubwc), properties,
					ARRAY_SIZE(properties));
	if (ret < 0)
		return ret;
	mutex_lock(&icp->command_lock);
	ret = icp_send(icp, ubwc, ret);
	mutex_unlock(&icp->command_lock);
	if (ret)
		return ret;
	ret = icp_hfi_set_property_pack(ubwc, sizeof(ubwc), dump, ARRAY_SIZE(dump));
	if (ret < 0)
		return ret;
	mutex_lock(&icp->command_lock);
	ret = icp_send(icp, ubwc, ret);
	mutex_unlock(&icp->command_lock);
	if (ret)
		return ret;
	if (fw_debug) {
		const u32 debug[] = { ICP_HFI_PROP_DEBUG_CFG, fw_debug, ICP_HFI_DEBUG_QUEUE };

		ret = icp_hfi_set_property_pack(ubwc, sizeof(ubwc), debug, ARRAY_SIZE(debug));
		if (ret < 0)
			return ret;
		mutex_lock(&icp->command_lock);
		ret = icp_send(icp, ubwc, ret);
		mutex_unlock(&icp->command_lock);
		if (ret)
			return ret;
	}
	/* This handler must run with zero outstanding jobs on a fresh boot.
	 * A later disable while jobs exist can leave IPE collapse enabled.
	 */
	ret = icp_hfi_set_property_pack(pc, sizeof(pc), pc_policy, ARRAY_SIZE(pc_policy));
	if (ret < 0)
		return ret;
	mutex_lock(&icp->command_lock);
	ret = icp_send(icp, pc, ret);
	mutex_unlock(&icp->command_lock);
	if (ret)
		return ret;
	ret = icp_session_cookie(icp, &cookie);
	if (ret)
		return ret;
	ping.user_data = cpu_to_le64(cookie);
	ret = icp_transaction(icp, &ping, sizeof(ping), ICP_HFI_MSG_SYS_PING_ACK, cookie);
	if (!ret) {
		icp->pc_disabled = true;
		dev_info(icp->dev, "A5 HFI initialized; PING cookie %llu acknowledged\n", cookie);
	}
	return ret;
}

static void icp_halt_disable_cpu(struct icp_a5 *icp)
{
	u32 control;

	KUNIT_STATIC_STUB_REDIRECT(icp_halt_disable_cpu, icp);
	control = readl(icp->sierra + A5_CONTROL);
	writel(control & ~(A5_ENABLE | A5_WAKE), icp->sierra + A5_CONTROL);
}

/* CPU stop only: icp_stop() also ends image-engine DMA. */
static int icp_halt(struct icp_a5 *icp)
{
	const struct icp_hfi_pkt_hdr prep = {
		.size = cpu_to_le32(sizeof(prep)), .type = cpu_to_le32(ICP_HFI_CMD_SYS_PC_PREP),
	};
	u32 status, control;
	int ret, prep_ret = 0;

	if (!icp->started)
		return 0;
	if (icp->hfi_ready && !atomic_read(&icp->fault))
		prep_ret = icp_transaction(icp, &prep, sizeof(prep), ICP_HFI_MSG_SYS_PC_PREP_DONE, 0);
	writel(0, icp->sierra + A5_INT_ENABLE);
	if (icp->irq_enabled) {
		disable_irq(icp->irq);
		icp->irq_enabled = false;
	}
	icp_fail(icp, -ESHUTDOWN);
	/* WFI is observed while enabled, before the Sierra disable/reset sequence. */
	ret = readl_poll_timeout(icp->sierra + A5_STATUS, status,
				 status & A5_WFI, 1000, 150000);
	icp_halt_disable_cpu(icp);
	writel(readl(icp->sierra + A5_RESET), icp->sierra + A5_RESET);
	writel(0, icp->sierra + HFI_INIT_REQUEST);
	control = readl(icp->sierra + A5_CONTROL);
	if (control & (A5_ENABLE | A5_WAKE)) {
		icp->wedged = true;
		dev_err(icp->dev, "A5 halt failed: PC_PREP %d, WFI poll %d, status %#x, control %#x\n",
			prep_ret, ret, status, control);
		return -EBUSY;
	}
	icp->started = false;
	icp->hfi_ready = false;
	icp->pc_disabled = false;
	/* A crashed firmware does not idle. The vendor disables it all the same. */
	if (prep_ret || ret)
		dev_warn(icp->dev, "A5 disabled: PC_PREP %d, WFI poll %d, status %#x\n",
			 prep_ret, ret, status);
	return 0;
}

/*
 * Stop the firmware first, so that it cannot start another frame, then reset the
 * engines it drove. After a failure that includes the BPS, as in the vendor's
 * recovery.
 */
static int icp_stop(struct icp_a5 *icp)
{
	struct { const char *name; struct icp_ipe_hw *hw; } engines[] = {
		{ "IPE", icp->ipe_hw },
		{ "BPS", atomic_read(&icp->fault) ? icp->bps_hw : NULL },
	};
	struct icp_ipe_reset_result reset;
	unsigned int i;
	int ret;

	ret = icp_halt(icp);
	for (i = 0; !ret && i < ARRAY_SIZE(engines); i++) {
		if (!engines[i].hw)
			continue;
		ret = icp_ipe_hw_stop(engines[i].hw, &reset);
		if (ret) {
			icp->wedged = true;
			dev_err(icp->dev, "%s stop reset failed: %d, CDM done %#x, TOP done %#x\n",
				engines[i].name, ret, reset.cdm_done, reset.top_done);
		}
	}
	return ret;
}

static int icp_runtime_resume_locked(struct device *dev)
{
	struct icp_a5 *icp = dev_get_drvdata(dev);
	struct icp_ipe_reset_result reset;
	const struct firmware *firmware;
	int ret;

	if (icp->wedged)
		return -EIO;
	if (!try_module_get(THIS_MODULE))
		return -ENODEV;
	icp->module_held = true;
	ret = icp_power_on(icp);
	if (ret) {
		if (icp->wedged)
			return ret;
		goto put_module;
	}
	ret = request_firmware(&firmware, icp->firmware_name, dev);
	if (ret)
		goto power_off;
	ret = icp_a5_load_elf(icp->firmware, ICP_FW_SIZE, firmware->data, firmware->size);
	release_firmware(firmware);
	if (ret < 0)
		goto power_off;
	ret = icp_ipe_hw_start(icp->ipe_hw, &reset);
	if (ret)
		goto power_off;
	atomic_set(&icp->fault, 0);
	ret = icp_boot(icp);
	if (!ret)
		ret = icp_initialize(icp);
	if (!ret)
		return 0;
	if (icp_halt(icp))
		return ret;
	/* A5 is disabled and no BPS/IPE image job was ever submitted. */
	icp_power_off(icp);
	if (icp_retire_sessions(icp))
		return ret ?: -EIO;
	goto put_module;
power_off:
	icp_power_off(icp);
put_module:
	icp->module_held = false;
	module_put(THIS_MODULE);
	return ret;
}

static int icp_runtime_suspend_locked(struct device *dev)
{
	struct icp_a5 *icp = dev_get_drvdata(dev);
	struct icp_ipe_session *session;
	int ret;

	if (icp->wedged)
		return -EBUSY;
	if (icp->active_sessions && !icp->removing && !icp->system_suspending &&
	    !atomic_read(&icp->fault))
		return -EBUSY;
	ret = icp_stop(icp);
	if (ret)
		return ret;
	icp_power_off(icp);
	/* An unfinished frame's buffers are free once its engine has no power. */
	if (icp_has_inflight_frame(icp)) {
		ret = icp_require_cold_domains(&icp->domains->pd_devs[1], 1 + icp->soc->num_ipe);
		if (ret) {
			icp->wedged = true;
			dev_err(icp->dev, "BPS/IPE still powered after a failed frame: %d\n", ret);
			return ret;
		}
		list_for_each_entry(session, &icp->sessions, list)
			session->frame_submitted = false;
	}
	ret = icp_retire_sessions(icp);
	if (ret)
		return ret;
	if (icp->module_held) {
		icp->module_held = false;
		module_put(THIS_MODULE);
	}
	return 0;
}

static int icp_runtime_resume(struct device *dev)
{
	struct icp_a5 *icp = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&icp->session_lock);
	ret = icp_runtime_resume_locked(dev);
	mutex_unlock(&icp->session_lock);
	return ret;
}

static int icp_runtime_suspend(struct device *dev)
{
	struct icp_a5 *icp = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&icp->session_lock);
	ret = icp_runtime_suspend_locked(dev);
	mutex_unlock(&icp->session_lock);
	return ret;
}

static int icp_system_suspend(struct device *dev)
{
	struct icp_a5 *icp = dev_get_drvdata(dev);
	struct icp_ipe_session *session;
	int ret;

	if (!icp)
		return 0;
	mutex_lock(&icp->session_lock);
	icp->system_suspending = true;
	mutex_unlock(&icp->session_lock);
	icp_frames_drain(icp);
	mutex_lock(&icp->session_lock);
	icp_drop_session_pm(icp);
	mutex_unlock(&icp->session_lock);
	ret = pm_runtime_force_suspend(dev);
	mutex_lock(&icp->session_lock);
	if (ret) {
		/* A failed halt leaves live owners and their runtime references. */
		list_for_each_entry(session, &icp->sessions, list) {
			if (session->closed || session->dead || session->pm_held)
				continue;
			pm_runtime_get_noresume(dev);
			session->pm_held = true;
		}
	}
	icp->system_suspending = false;
	mutex_unlock(&icp->session_lock);
	return ret;
}

static int icp_system_resume(struct device *dev)
{
	/* An idle provider never called pm_runtime_force_suspend(). */
	if (!dev_get_drvdata(dev))
		return 0;
	return pm_runtime_force_resume(dev);
}

static void icp_keep_resources(struct icp_a5 *icp)
{
	icp->removing = true;
	if (!icp->module_held) {
		__module_get(THIS_MODULE);
		icp->module_held = true;
	}
	dev_crit(icp->dev, "ICP/IPE quiescence unconfirmed; retaining DMA, mappings, IRQ and power until reboot\n");
	mutex_lock(&icp_quarantine_lock);
	list_add_tail(&icp->quarantine, &icp_quarantine);
	mutex_unlock(&icp_quarantine_lock);
}

static void icp_free_resources(struct icp_a5 *icp)
{
	unsigned int i;

	if (icp->mapped)
		icp_unmap(icp);
	if (icp->context)
		platform_device_unregister(icp->context);
	if (icp->irq_requested)
		free_irq(icp->irq, icp);
	if (icp->have_sgt)
		sg_free_table(&icp->shared_sgt);
	if (icp->shared)
		dma_free_coherent(icp->dev, ICP_DMA_SIZE, icp->shared, icp->shared_dma);
	if (icp->firmware)
		memunmap(icp->firmware);
	icp_ipe_hw_put(icp->bps_hw);
	icp_ipe_hw_put(icp->ipe_hw);
	if (icp->domains)
		dev_pm_domain_detach_list(icp->domains);
	icc_put(icp->camnoc);
	icc_put(icp->memory);
	icc_put(icp->ahb);
	clk_bulk_put(icp->soc->num_clocks, icp->clocks);
	if (icp->sierra)
		iounmap(icp->sierra);
	for (i = ARRAY_SIZE(icp->firmware_mmio); i-- > 0;)
		if (icp->firmware_mmio[i])
			release_mem_region(icp->firmware_mmio[i]->start,
					   resource_size(icp->firmware_mmio[i]));
	if (icp->mmio)
		release_mem_region(icp->mmio->start, resource_size(icp->mmio));
	put_device(icp->dev);
	kfree(icp);
}

static void icp_release(struct kref *reference)
{
	icp_free_resources(container_of(reference, struct icp_a5, reference));
}

static int icp_get_resources(struct icp_a5 *icp, struct platform_device *pdev)
{
	static const struct {
		const char *name;
		resource_size_t size;
	} firmware_regions[] = {
		{ "qgic", 0x6000 }, { "csr", 0x3000 },
	};
	static const char * const ipe_regions[] = { "ipe0", "ipe1" };
	static const char * const bps_region = "bps";
	static_assert(ARRAY_SIZE(firmware_regions) == ARRAY_SIZE(icp->firmware_mmio));
	const struct icp_soc *soc = icp->soc;
	const struct dev_pm_domain_attach_data domains = {
		.pd_names = soc->domain_names, .num_pd_names = 3 + soc->num_ipe,
		.pd_flags = PD_FLAG_NO_DEV_LINK,
	};
	struct device *dev = &pdev->dev;
	struct device_node *node;
	struct resource region, *sierra, *fw_region;
	struct device *ipe_domains[ICP_IPE_NUM_CORES];
	unsigned int i;
	int ret;

	if (device_iommu_mapped(dev))
		return -EINVAL;
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	ret = of_property_read_string(dev->of_node, "firmware-name", &icp->firmware_name);
	if (ret)
		return ret;
	sierra = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sierra");
	if (!sierra || resource_size(sierra) < 0x8000)
		return -EINVAL;
	icp->mmio = request_mem_region(sierra->start, resource_size(sierra), dev_name(dev));
	if (!icp->mmio)
		return -EBUSY;
	icp->sierra = ioremap(sierra->start, resource_size(sierra));
	if (!icp->sierra)
		return -ENOMEM;
	/* Firmware owns these registers even when the host never maps them. */
	for (i = 0; i < ARRAY_SIZE(firmware_regions); i++) {
		fw_region = platform_get_resource_byname(pdev, IORESOURCE_MEM,
						 firmware_regions[i].name);
		if (!fw_region || resource_size(fw_region) < firmware_regions[i].size)
			return -EINVAL;
		icp->firmware_mmio[i] = request_mem_region(fw_region->start,
				resource_size(fw_region), dev_name(dev));
		if (!icp->firmware_mmio[i])
			return -EBUSY;
	}
	for (i = 0; i < soc->num_clocks; i++)
		icp->clocks[i].id = soc->clock_names[i];
	ret = clk_bulk_get(dev, soc->num_clocks, icp->clocks);
	if (ret)
		return ret;
	icp->ahb = of_icc_get(dev, "ahb");
	if (IS_ERR(icp->ahb)) {
		ret = PTR_ERR(icp->ahb);
		icp->ahb = NULL;
		return ret;
	}
	icp->memory = of_icc_get(dev, "memory");
	if (IS_ERR(icp->memory)) {
		ret = PTR_ERR(icp->memory);
		icp->memory = NULL;
		return ret;
	}
	if (soc->camnoc) {
		icp->camnoc = of_icc_get(dev, "camnoc");
		if (IS_ERR(icp->camnoc)) {
			ret = PTR_ERR(icp->camnoc);
			icp->camnoc = NULL;
			return ret;
		}
	}
	ret = dev_pm_domain_attach_list(dev, &domains, &icp->domains);
	if (ret < 0)
		return ret;
	if (!icp->domains || icp->domains->num_pds != 3 + soc->num_ipe)
		return -ENODEV;
	for (i = 0; i < soc->num_ipe; i++)
		ipe_domains[i] = icp->domains->pd_devs[2 + i];
	ret = icp_ipe_hw_get(pdev, ipe_regions, ipe_domains, soc->num_ipe, &icp->ipe_hw);
	if (ret)
		return ret;
	ret = icp_ipe_hw_get(pdev, &bps_region, &icp->domains->pd_devs[1], 1, &icp->bps_hw);
	if (ret)
		return ret;
	node = of_parse_phandle(dev->of_node, "memory-region", 0);
	if (!node)
		return -EINVAL;
	ret = of_address_to_resource(node, 0, &region);
	if (!ret && (!of_property_read_bool(node, "no-map") ||
		    resource_size(&region) != ICP_FW_SIZE))
		ret = -EINVAL;
	of_node_put(node);
	if (ret)
		return ret;
	icp->firmware_phys = region.start;
	icp->firmware = memremap(region.start, ICP_FW_SIZE, MEMREMAP_WC);
	if (!icp->firmware)
		return -ENOMEM;
	icp->shared = dma_alloc_coherent(dev, ICP_DMA_SIZE, &icp->shared_dma, GFP_KERNEL);
	if (!icp->shared)
		return -ENOMEM;
	/* The DMA API, not virt_to_phys() or the DMA handle, identifies backing RAM. */
	ret = dma_get_sgtable(dev, &icp->shared_sgt, icp->shared,
			      icp->shared_dma, ICP_DMA_SIZE);
	if (ret)
		return ret;
	icp->have_sgt = true;
	if (icp->shared_sgt.orig_nents != 1 || icp->shared_sgt.sgl->length < ICP_DMA_SIZE)
		return -EINVAL;
	icp->queues = icp->shared;
	icp->irq = platform_get_irq(pdev, 0);
	if (icp->irq < 0)
		return icp->irq;
	ret = request_threaded_irq(icp->irq, NULL, icp_irq_thread,
				   IRQF_ONESHOT | IRQF_NO_AUTOEN, dev_name(dev), icp);
	if (!ret)
		icp->irq_requested = true;
	return ret;
}

static int icp_require_cold_domains(struct device * const *domains, unsigned int num)
{
	unsigned int i;

	/* These are the exclusive BPS/IPE domains, not shared TITAN_TOP. An ON
	 * domain can be a retained initiator after a failed frame or kexec.
	 * Refuse before our first power vote or any SID translation change.
	 */
	for (i = 0; i < num; i++) {
		if (!domains[i] || !domains[i]->pm_domain)
			return -ENODEV;
		if (dev_pm_genpd_is_on(domains[i]))
			return -EBUSY;
	}
	return 0;
}

static bool enable;
module_param(enable, bool, 0444);
MODULE_PARM_DESC(enable, "Acquire resources and boot the A5 at probe (default: bind idle)");

static int icp_probe(struct platform_device *pdev)
{
	struct icp_a5 *icp;
	int ret;

	/* Bind without touching resources, power, SMMU, firmware or the A5,
	 * so that the suppliers' sync_state() is not held back. Tests reload
	 * the module with enable=1 to run the provider.
	 */
	if (!enable)
		return 0;
	icp = kzalloc(sizeof(*icp), GFP_KERNEL);
	if (!icp)
		return -ENOMEM;
	icp->dev = get_device(&pdev->dev);
	icp->soc = device_get_match_data(&pdev->dev);
	kref_init(&icp->reference);
	mutex_init(&icp->session_lock);
	INIT_LIST_HEAD(&icp->sessions);
	icp->buffer_ops = &icp_config_ops;
	mutex_init(&icp->command_lock);
	spin_lock_init(&icp->reply_lock);
	INIT_LIST_HEAD(&icp->waiters);
	init_waitqueue_head(&icp->idle);
	INIT_LIST_HEAD(&icp->quarantine);
	platform_set_drvdata(pdev, icp);
	ret = icp_get_resources(icp, pdev);
	if (ret)
		goto free;
	ret = icp_require_cold_domains(&icp->domains->pd_devs[1], 1 + icp->soc->num_ipe);
	if (ret) {
		dev_err(icp->dev, "processing domains are not proven off; refusing warm-owner takeover\n");
		goto free;
	}
	/* Registering an IOMMU client installs its default domain. First prove
	 * that no prior A5 owner is running, before replacing its translations.
	 * Keep device registration outside the runtime resume callback, because
	 * driver-core attachment may synchronously resume the child's parent.
	 */
	if (!try_module_get(THIS_MODULE)) {
		ret = -ENODEV;
		goto free;
	}
	icp->module_held = true;
	ret = icp_power_on(icp);
	if (ret && icp->wedged) {
		icp_keep_resources(icp);
		return ret;
	}
	if (!ret)
		ret = icp_register_context(icp);
	if (!ret)
		ret = icp_configure_dma_context(icp);
	if (!ret)
		ret = icp_map(icp);
	if (icp->powered)
		icp_power_off(icp);
	icp->module_held = false;
	module_put(THIS_MODULE);
	if (ret)
		goto free;
	pm_runtime_set_autosuspend_delay(icp->dev, 1000);
	pm_runtime_use_autosuspend(icp->dev);
	/*
	 * The driver core resumes the device before remove(). During rmmod that
	 * resume fails (the module is going), and its runtime_error outlives the
	 * binding: without this reset the next probe's resume returns -EINVAL.
	 */
	pm_runtime_set_suspended(icp->dev);
	pm_runtime_enable(icp->dev);
	ret = pm_runtime_resume_and_get(icp->dev);
	if (ret < 0) {
		pm_runtime_disable(icp->dev);
		if (icp->wedged) {
			icp_keep_resources(icp);
			return ret;
		}
		goto free;
	}
	pm_runtime_mark_last_busy(icp->dev);
	pm_runtime_put_autosuspend(icp->dev);
	icp_hw_test_start(icp->dev);
	/* ponytail: the provider still works without its video node. */
	icp->m2m = icp_ipe_m2m_register(icp->dev, ICP_IPE_M2M_LINEAR);
	if (IS_ERR(icp->m2m))
		dev_warn(icp->dev, "no IPE mem2mem device: %pe\n", icp->m2m);
	if (icp->soc->bps_m2m) {
		icp->bps_m2m = icp_bps_m2m_register(icp->dev);
		if (IS_ERR(icp->bps_m2m))
			dev_warn(icp->dev, "no BPS mem2mem device: %pe\n", icp->bps_m2m);
		/* The still takes the BPS pyramid. */
		icp->still_m2m = icp_ipe_m2m_register(icp->dev, ICP_IPE_M2M_STILL);
		if (IS_ERR(icp->still_m2m))
			dev_warn(icp->dev, "no IPE still device: %pe\n", icp->still_m2m);
		/* Takes the IFE full, DS4 and DS16 outputs. */
		icp->video_m2m = icp_ipe_m2m_register(icp->dev, ICP_IPE_M2M_VIDEO);
		if (IS_ERR(icp->video_m2m))
			dev_warn(icp->dev, "no IPE video device: %pe\n", icp->video_m2m);
		icp->mfnr_m2m = icp_ipe_m2m_register(icp->dev, ICP_IPE_M2M_MFNR);
		if (IS_ERR(icp->mfnr_m2m))
			dev_warn(icp->dev, "no IPE MFNR device: %pe\n", icp->mfnr_m2m);
	}
	icp_replay_register(icp);
	return 0;
free:
	platform_set_drvdata(pdev, NULL);
	kref_put(&icp->reference, icp_release);
	return dev_err_probe(&pdev->dev, ret, "failed to initialize ICP provider\n");
}

static void icp_remove(struct platform_device *pdev)
{
	struct icp_a5 *icp = platform_get_drvdata(pdev);

	if (!icp)
		return;
	icp_replay_unregister(icp);
	icp_ipe_m2m_unregister(icp->m2m);
	icp_ipe_m2m_unregister(icp->still_m2m);
	icp_ipe_m2m_unregister(icp->video_m2m);
	icp_ipe_m2m_unregister(icp->mfnr_m2m);
	icp_bps_m2m_unregister(icp->bps_m2m);
	icp_hw_test_cancel(&pdev->dev);
	mutex_lock(&icp->session_lock);
	icp->removing = true;
	mutex_unlock(&icp->session_lock);
	icp_frames_drain(icp);
	mutex_lock(&icp->session_lock);
	icp_drop_session_pm(icp);
	mutex_unlock(&icp->session_lock);
	pm_runtime_barrier(icp->dev);
	pm_runtime_disable(icp->dev);
	if (icp->wedged || (icp->powered && icp_runtime_suspend(icp->dev))) {
		icp_keep_resources(icp);
		return;
	}
	platform_set_drvdata(pdev, NULL);
	kref_put(&icp->reference, icp_release);
}

static void icp_shutdown(struct platform_device *pdev)
{
	struct icp_a5 *icp = platform_get_drvdata(pdev);

	if (!icp)
		return;
	icp_hw_test_cancel(&pdev->dev);
	mutex_lock(&icp->session_lock);
	icp->removing = true;
	mutex_unlock(&icp->session_lock);
	icp_frames_drain(icp);
	mutex_lock(&icp->session_lock);
	icp_drop_session_pm(icp);
	mutex_unlock(&icp->session_lock);
	pm_runtime_barrier(icp->dev);
	pm_runtime_disable(icp->dev);
	if (icp->powered && icp_runtime_suspend(icp->dev))
		dev_crit(icp->dev, "A5 could not be quiesced at shutdown\n");
}

static const struct dev_pm_ops icp_pm_ops = {
	RUNTIME_PM_OPS(icp_runtime_suspend, icp_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(icp_system_suspend, icp_system_resume)
};

static const struct of_device_id icp_match[] = {
	{ .compatible = "qcom,sm7125-icp", .data = &icp_sm7125 },
	{ .compatible = "qcom,sm7150-icp", .data = &icp_sm7150 },
	{}
};
MODULE_DEVICE_TABLE(of, icp_match);

static struct platform_driver icp_driver = {
	.probe = icp_probe, .remove = icp_remove, .shutdown = icp_shutdown,
	.driver = { .name = "qcom-icp", .of_match_table = icp_match,
		.pm = pm_ptr(&icp_pm_ops) },
};
static int __init icp_init(void)
{
	int ret;

	ret = platform_driver_register(&icp_context_driver);
	if (ret)
		return ret;
	ret = platform_driver_register(&icp_driver);
	if (ret)
		platform_driver_unregister(&icp_context_driver);
	return ret;
}
module_init(icp_init);

static void __exit icp_exit(void)
{
	platform_driver_unregister(&icp_driver);
	platform_driver_unregister(&icp_context_driver);
}
module_exit(icp_exit);

MODULE_DESCRIPTION("Qualcomm SM7150/SM7125 A5 image control processor HFI provider");
MODULE_LICENSE("GPL");

#ifdef CONFIG_VIDEO_QCOM_ICP_REPLAY
#include "icp-replay.c"
#endif

#if IS_ENABLED(CONFIG_VIDEO_QCOM_ICP_KUNIT_TEST)
#include "icp-a5-test.c"
#endif
