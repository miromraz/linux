// SPDX-License-Identifier: GPL-2.0-only
/* Qualcomm SM7150 A5 image control processor, firmware/HFI provider. */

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
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_runtime.h>
#include <linux/scatterlist.h>
#include <linux/sizes.h>
#include <linux/slab.h>

#include <dt-bindings/power/qcom,rpmhpd.h>

#include "icp-hfi.h"

/* Stock SM7150 A5 address space, independent of the host DMA domain. */
#define ICP_FW_SIZE		(SZ_4M + SZ_1M)
#define ICP_SHARED_IOVA		0x07400000
#define ICP_SHARED_SIZE		0x09600000
#define ICP_SECHEAP_IOVA		0x10a00000
#define ICP_QDSS_IOVA		0x10b00000
#define ICP_IMAGE_IOVA		0x10c00000
#define ICP_IMAGE_SIZE		0xa9c00000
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
#define HFI_INIT_REQUEST		0x048
#define HFI_INIT_RESPONSE	0x04c
#define HFI_SHARED_PTR		0x050
#define HFI_SHARED_LEN		0x054
#define HFI_QUEUE_PTR		0x058
#define HFI_HEAP_PTR		0x05c
#define HFI_HEAP_LEN		0x060
#define HFI_SFR_PTR		0x068
#define HFI_TRACE_PTR		0x06c
#define HFI_TRACE_LEN		0x070
#define HFI_IMAGE_PTR		0x074
#define HFI_IMAGE_LEN		0x078

static_assert(sizeof(struct icp_hfi_qtbl) <= ICP_CMD_OFF);
static_assert(ICP_DEBUG_OFF + ICP_DEBUG_WORDS * sizeof(u32) <= ICP_HFI_SIZE);

static const char * const icp_clock_names[] = {
	"gcc_hf_axi", "gcc_sf_axi", "soc_ahb", "cpas_ahb", "camnoc_axi",
	"fast_ahb", "icp_ahb", "icp",
	"bps_ahb", "bps_areg", "bps_axi", "bps",
	"ipe0_ahb", "ipe0_areg", "ipe0_axi", "ipe0",
	"ipe1_ahb", "ipe1_areg", "ipe1_axi", "ipe1",
};

static const struct {
	unsigned int first_clock;
	unsigned int num_clocks;
} icp_cores[] = {
	{ 0, 8 }, { 8, 4 }, { 12, 4 }, { 16, 4 },
};

static const char * const icp_domain_names[] = { "top", "bps", "ipe0", "ipe1", "cx" };

struct icp_a5 {
	struct device *dev;
	void __iomem *sierra;
	struct resource *mmio;
	struct clk_bulk_data clocks[ARRAY_SIZE(icp_clock_names)];
	struct dev_pm_domain_list *domains;
	struct icc_path *ahb, *memory;
	unsigned int powered;
	int irq;
	bool irq_requested, irq_enabled;
	bool started, hfi_ready, wedged, module_held, cx_on;

	const char *firmware_name;
	void *firmware;
	phys_addr_t firmware_phys;
	void *shared;
	dma_addr_t shared_dma;
	struct sg_table shared_sgt;
	bool have_sgt;
	struct platform_device *context;
	struct iommu_domain *domain;
	unsigned int mapped;
	struct icp_hfi_qtbl *queues;

	struct mutex command_lock;
	spinlock_t reply_lock;
	struct completion reply;
	bool waiting;
	u32 expected_type;
	u64 expected_cookie, serial;
	int result;
	atomic_t fault;
	struct list_head quarantine;
};

/* Failed halt retains its complete non-devm resource owner, not just pages. */
static LIST_HEAD(icp_quarantine);
static DEFINE_MUTEX(icp_quarantine_lock);

static void icp_fail(struct icp_a5 *icp, int error)
{
	unsigned long flags;
	bool wake = false;

	atomic_cmpxchg(&icp->fault, 0, error);
	spin_lock_irqsave(&icp->reply_lock, flags);
	if (icp->waiting) {
		icp->waiting = false;
		icp->result = error;
		wake = true;
	}
	spin_unlock_irqrestore(&icp->reply_lock, flags);
	if (wake)
		complete(&icp->reply);
}

static int icp_iommu_fault(struct iommu_domain *domain, struct device *dev,
			   unsigned long iova, int flags, void *data)
{
	struct icp_a5 *icp = data;

	dev_err_ratelimited(icp->dev, "ICP SMMU fault at %#lx, flags %#x\n", iova, flags);
	icp_fail(icp, -EFAULT);
	return -ENOSYS;
}

static void icp_receive(struct icp_a5 *icp, const void *packet, size_t size)
{
	const struct icp_hfi_pkt_hdr *header = packet;
	unsigned long flags;
	bool wake = false;
	int ret;

	if (le32_to_cpu(header->type) == ICP_HFI_MSG_EVENT_NOTIFY) {
		icp_fail(icp, -EREMOTEIO);
		return;
	}
	spin_lock_irqsave(&icp->reply_lock, flags);
	if (icp->waiting) {
		ret = icp_hfi_match_response(packet, size, icp->expected_type,
					     icp->expected_cookie);
		if (ret != -EAGAIN) {
			icp->waiting = false;
			icp->result = ret;
			wake = true;
			if (ret)
				atomic_cmpxchg(&icp->fault, 0, ret);
		}
	}
	spin_unlock_irqrestore(&icp->reply_lock, flags);
	if (wake)
		complete(&icp->reply);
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

/* The command mutex serializes the host producer and its one outstanding reply. */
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

/* A reply racing the timeout owns the same state transition under reply_lock. */
static void icp_expire(struct icp_a5 *icp)
{
	unsigned long flags;

	spin_lock_irqsave(&icp->reply_lock, flags);
	if (icp->waiting) {
		icp->waiting = false;
		icp->result = -ETIMEDOUT;
		atomic_cmpxchg(&icp->fault, 0, -ETIMEDOUT);
	}
	spin_unlock_irqrestore(&icp->reply_lock, flags);
}

static int icp_transaction(struct icp_a5 *icp, const void *packet, size_t bytes,
			    u32 reply_type, u64 cookie)
{
	unsigned long flags;
	int ret;

	mutex_lock(&icp->command_lock);
	ret = atomic_read(&icp->fault);
	if (ret)
		goto unlock;
	reinit_completion(&icp->reply);
	spin_lock_irqsave(&icp->reply_lock, flags);
	icp->expected_type = reply_type;
	icp->expected_cookie = cookie;
	icp->result = -ETIMEDOUT;
	icp->waiting = true;
	spin_unlock_irqrestore(&icp->reply_lock, flags);
	ret = icp_send(icp, packet, bytes);
	if (ret)
		icp_fail(icp, ret);
	else if (!wait_for_completion_timeout(&icp->reply, msecs_to_jiffies(1000)))
		icp_expire(icp);
	spin_lock_irqsave(&icp->reply_lock, flags);
	ret = icp->result;
	spin_unlock_irqrestore(&icp->reply_lock, flags);
	if (!ret)
		ret = atomic_read(&icp->fault);
unlock:
	mutex_unlock(&icp->command_lock);
	return ret;
}

static void icp_voltage_off(struct icp_a5 *icp)
{
	struct device *cx = icp->domains->pd_devs[ARRAY_SIZE(icp_cores)];

	if (!icp->cx_on)
		return;
	dev_pm_domain_set_performance_state(cx, 0);
	pm_runtime_put_sync(cx);
	icp->cx_on = false;
}

static int icp_enable_core(struct icp_a5 *icp, unsigned int i)
{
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
	ret = clk_bulk_prepare_enable(icp_cores[i].num_clocks,
				      &icp->clocks[icp_cores[i].first_clock]);
	if (ret)
		goto put_domain;
	icp->powered++;
	return 0;
put_domain:
	pm_runtime_put_sync(icp->domains->pd_devs[i]);
	return ret;
}

static int icp_power_on(struct icp_a5 *icp)
{
	static const struct { unsigned int clock; unsigned long rate; } rates[] = {
		{ 2, 80000000 }, { 5, 200000000 }, { 7, 400000000 },
		{ 11, 200000000 }, { 15, 340000000 }, { 19, 340000000 },
	};
	struct device *cx = icp->domains->pd_devs[ARRAY_SIZE(icp_cores)];
	unsigned int i;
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
	for (i = 0; i < ARRAY_SIZE(rates); i++) {
		ret = clk_set_rate(icp->clocks[rates[i].clock].clk, rates[i].rate);
		if (ret)
			goto unwind;
	}
	for (i = 1; i < ARRAY_SIZE(icp_cores); i++) {
		ret = icp_enable_core(icp, i);
		if (ret)
			goto unwind;
	}
	return 0;

unwind:
	while (icp->powered) {
		i = --icp->powered;
		clk_bulk_disable_unprepare(icp_cores[i].num_clocks,
					   &icp->clocks[icp_cores[i].first_clock]);
		pm_runtime_put_sync(icp->domains->pd_devs[i]);
	}
	icc_set_bw(icp->memory, 0, 0);
clear_ahb:
	icc_set_bw(icp->ahb, 0, 0);
clear_voltage:
	icp_voltage_off(icp);
	return ret;
}

static void icp_power_off(struct icp_a5 *icp)
{
	unsigned int i;

	while (icp->powered) {
		i = --icp->powered;
		clk_bulk_disable_unprepare(icp_cores[i].num_clocks,
					   &icp->clocks[icp_cores[i].first_clock]);
		pm_runtime_put_sync(icp->domains->pd_devs[i]);
	}
	icc_set_bw(icp->memory, 0, 0);
	icc_set_bw(icp->ahb, 0, 0);
	icp_voltage_off(icp);
}

static int icp_attach_context(struct icp_a5 *icp)
{
	struct platform_device_info info = {
		.parent = icp->dev, .name = "qcom-icp-iommu",
		.id = PLATFORM_DEVID_NONE, .dma_mask = DMA_BIT_MASK(32),
	};
	struct device_node *node;
	int ret;

	node = of_get_child_by_name(icp->dev->of_node, "iommu");
	if (!node)
		return -ENODEV;
	info.fwnode = of_fwnode_handle(node);
	icp->context = platform_device_register_full(&info);
	if (IS_ERR(icp->context)) {
		ret = PTR_ERR(icp->context);
		goto put_node;
	}
	ret = of_dma_configure(&icp->context->dev, node, true);
	if (ret)
		goto unregister;
	icp->domain = iommu_paging_domain_alloc(&icp->context->dev);
	if (IS_ERR(icp->domain)) {
		ret = PTR_ERR(icp->domain);
		goto unregister;
	}
	ret = iommu_attach_device(icp->domain, &icp->context->dev);
	if (ret)
		goto free_domain;
	iommu_set_fault_handler(icp->domain, icp_iommu_fault, icp);
	of_node_put(node);
	return 0;
free_domain:
	iommu_domain_free(icp->domain);
unregister:
	platform_device_unregister(icp->context);
	icp->context = NULL;
put_node:
	of_node_put(node);
	return ret;
}

static void icp_detach_context(struct icp_a5 *icp)
{
	if (!icp->context)
		return;
	iommu_detach_device(icp->domain, &icp->context->dev);
	iommu_domain_free(icp->domain);
	platform_device_unregister(icp->context);
	icp->context = NULL;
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
	writel(~0U, icp->sierra + A5_INT_CLEAR);
	writel(0, icp->sierra + HFI_INIT_REQUEST);
	writel(0, icp->sierra + HFI_INIT_RESPONSE);
	if (readl(icp->sierra + HFI_INIT_RESPONSE))
		return -EPROTO;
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
	writel(ICP_IMAGE_SIZE, icp->sierra + HFI_IMAGE_LEN);
	wmb();
	icp->started = true;
	writel(A5_ENABLE, icp->sierra + A5_CONTROL);
	writel(0x10, icp->sierra + A5_RESET);
	writel(A5_ENABLE | A5_WAKE | A5_CLOCK_GATE_WFI, icp->sierra + A5_CONTROL);
	writel(1, icp->sierra + HFI_INIT_REQUEST);
	ret = readl_poll_timeout(icp->sierra + HFI_INIT_RESPONSE, response,
				 response, 100, 500000);
	if (ret || response != 1)
		return ret ?: -EPROTO;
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
	__le32 ubwc[6];
	struct icp_hfi_ping ping = {
		.size = cpu_to_le32(sizeof(ping)), .type = cpu_to_le32(ICP_HFI_CMD_SYS_PING),
	};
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
	ping.user_data = cpu_to_le64(++icp->serial);
	ret = icp_transaction(icp, &ping, sizeof(ping), ICP_HFI_MSG_SYS_PING_ACK, icp->serial);
	if (!ret)
		dev_info(icp->dev, "A5 HFI initialized; PING cookie %llu acknowledged\n", icp->serial);
	return ret;
}

/* No image jobs exist yet. WFI plus disable readback gates release of all DMA. */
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
	ret = readl_poll_timeout(icp->sierra + A5_STATUS, status,
				 status & A5_WFI, 1000, 150000);
	writel(0, icp->sierra + A5_INT_ENABLE);
	if (icp->irq_enabled) {
		disable_irq(icp->irq);
		icp->irq_enabled = false;
	}
	icp_fail(icp, -ESHUTDOWN);
	control = readl(icp->sierra + A5_CONTROL);
	writel(control & ~(A5_ENABLE | A5_WAKE), icp->sierra + A5_CONTROL);
	writel(readl(icp->sierra + A5_RESET), icp->sierra + A5_RESET);
	writel(0, icp->sierra + HFI_INIT_REQUEST);
	control = readl(icp->sierra + A5_CONTROL);
	if (!ret)
		ret = readl_poll_timeout(icp->sierra + A5_STATUS, status,
					 status & A5_WFI, 1000, 150000);
	if (ret || control & (A5_ENABLE | A5_WAKE)) {
		icp->wedged = true;
		return -EBUSY;
	}
	icp->started = false;
	icp->hfi_ready = false;
	if (prep_ret)
		dev_warn(icp->dev, "PC_PREP failed (%d); WFI and CPU disable confirmed\n", prep_ret);
	return 0;
}

static int icp_runtime_resume(struct device *dev)
{
	struct icp_a5 *icp = dev_get_drvdata(dev);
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
	ret = icp_attach_context(icp);
	if (ret)
		goto power_off;
	ret = icp_map(icp);
	if (ret)
		goto detach;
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
	icp_unmap(icp);
	icp_detach_context(icp);
	goto put_module;
detach:
	icp_detach_context(icp);
power_off:
	icp_power_off(icp);
put_module:
	icp->module_held = false;
	module_put(THIS_MODULE);
	return ret;
}

static int icp_runtime_suspend(struct device *dev)
{
	struct icp_a5 *icp = dev_get_drvdata(dev);
	int ret;

	if (icp->wedged)
		return -EBUSY;
	ret = icp_halt(icp);
	if (ret)
		return ret;
	icp_power_off(icp);
	icp_unmap(icp);
	icp_detach_context(icp);
	if (icp->module_held) {
		icp->module_held = false;
		module_put(THIS_MODULE);
	}
	return 0;
}

static void icp_keep_resources(struct icp_a5 *icp)
{
	dev_crit(icp->dev, "A5 halt unconfirmed; retaining DMA, mappings, IRQ and power until reboot\n");
	mutex_lock(&icp_quarantine_lock);
	list_add_tail(&icp->quarantine, &icp_quarantine);
	mutex_unlock(&icp_quarantine_lock);
}

static void icp_free_resources(struct icp_a5 *icp)
{
	if (icp->irq_requested)
		free_irq(icp->irq, icp);
	if (icp->have_sgt)
		sg_free_table(&icp->shared_sgt);
	if (icp->shared)
		dma_free_coherent(icp->dev, ICP_DMA_SIZE, icp->shared, icp->shared_dma);
	if (icp->firmware)
		memunmap(icp->firmware);
	if (icp->domains)
		dev_pm_domain_detach_list(icp->domains);
	icc_put(icp->memory);
	icc_put(icp->ahb);
	clk_bulk_put(ARRAY_SIZE(icp->clocks), icp->clocks);
	if (icp->sierra)
		iounmap(icp->sierra);
	if (icp->mmio)
		release_mem_region(icp->mmio->start, resource_size(icp->mmio));
	put_device(icp->dev);
	kfree(icp);
}

static int icp_get_resources(struct icp_a5 *icp, struct platform_device *pdev)
{
	static const struct dev_pm_domain_attach_data domains = {
		.pd_names = icp_domain_names, .num_pd_names = ARRAY_SIZE(icp_domain_names),
		.pd_flags = PD_FLAG_NO_DEV_LINK,
	};
	struct device *dev = &pdev->dev;
	struct device_node *node;
	struct resource region, *sierra;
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
	for (i = 0; i < ARRAY_SIZE(icp->clocks); i++)
		icp->clocks[i].id = icp_clock_names[i];
	ret = clk_bulk_get(dev, ARRAY_SIZE(icp->clocks), icp->clocks);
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
	ret = dev_pm_domain_attach_list(dev, &domains, &icp->domains);
	if (ret < 0)
		return ret;
	if (!icp->domains || icp->domains->num_pds != ARRAY_SIZE(icp_domain_names))
		return -ENODEV;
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

static int icp_probe(struct platform_device *pdev)
{
	struct icp_a5 *icp;
	int ret;

	icp = kzalloc(sizeof(*icp), GFP_KERNEL);
	if (!icp)
		return -ENOMEM;
	icp->dev = get_device(&pdev->dev);
	mutex_init(&icp->command_lock);
	spin_lock_init(&icp->reply_lock);
	init_completion(&icp->reply);
	INIT_LIST_HEAD(&icp->quarantine);
	platform_set_drvdata(pdev, icp);
	ret = icp_get_resources(icp, pdev);
	if (ret)
		goto free;
	pm_runtime_set_autosuspend_delay(icp->dev, 1000);
	pm_runtime_use_autosuspend(icp->dev);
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
	return 0;
free:
	icp_free_resources(icp);
	return dev_err_probe(&pdev->dev, ret, "failed to initialize ICP provider\n");
}

static void icp_remove(struct platform_device *pdev)
{
	struct icp_a5 *icp = platform_get_drvdata(pdev);

	pm_runtime_barrier(icp->dev);
	pm_runtime_disable(icp->dev);
	if (icp->powered && icp_runtime_suspend(icp->dev)) {
		icp_keep_resources(icp);
		return;
	}
	icp_free_resources(icp);
}

static void icp_shutdown(struct platform_device *pdev)
{
	struct icp_a5 *icp = platform_get_drvdata(pdev);

	pm_runtime_barrier(icp->dev);
	pm_runtime_disable(icp->dev);
	if (icp->powered && icp_runtime_suspend(icp->dev))
		dev_crit(icp->dev, "A5 could not be quiesced at shutdown\n");
}

static const struct dev_pm_ops icp_pm_ops = {
	RUNTIME_PM_OPS(icp_runtime_suspend, icp_runtime_resume, NULL)
	SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
};

static const struct of_device_id icp_match[] = {
	{ .compatible = "qcom,sm7150-icp" },
	{}
};
MODULE_DEVICE_TABLE(of, icp_match);

static struct platform_driver icp_driver = {
	.probe = icp_probe, .remove = icp_remove, .shutdown = icp_shutdown,
	.driver = { .name = "qcom-sm7150-icp", .of_match_table = icp_match,
		.pm = pm_ptr(&icp_pm_ops) },
};
module_platform_driver(icp_driver);

MODULE_DESCRIPTION("Qualcomm SM7150 A5 image control processor HFI provider");
MODULE_LICENSE("GPL");

#if IS_ENABLED(CONFIG_VIDEO_QCOM_ICP_KUNIT_TEST)
#include "icp-a5-test.c"
#endif
