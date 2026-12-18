// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6797 System Companion Processor (SCP) driver
 *
 * Hardware ABI evidence (no vendor source files are included here):
 * - GPL-2.0 MediaTek MT6797 kernel, drivers/misc/mediatek/scp/mt6797/:
 *   https://github.com/lineage-geminipda/android_kernel_planet_mt6797/tree/c5b0be85017ad0c599725e8273842efdbecdd88a/drivers/misc/mediatek/scp/mt6797
 * - GPL-2.0 ATF reset implementation:
 *   https://github.com/freedomtan/atf-1.0-x20/tree/master/plat/mt6797/drivers/scp
 * - Public LK image layout and initialization behaviour (behavioural evidence
 *   only; its non-GPL notice is retained at the linked source, no LK code is
 *   copied): platform/mt6797/mt_scp.c and lib/libscp.a at
 *   https://github.com/dguidipc/gemini-lk-android8/tree/f4988d74bb70a0a15d7f362f412afba7e7fcda46/lk/platform/mt6797
 * - Public ixoo firmware/stock-host audit:
 *   https://github.com/ixoo/gemini-pda-experiments/tree/main/2026-11-12-mt6797-audio-offload-re
 *
 * The stock Gemini loader starts a small DVFS firmware and the stock host uses
 * the vendor IPI mailbox.  It does not use an ELF resource table or rpmsg.
 * Consequently this driver implements remoteproc lifecycle and the MT6797 IPI
 * ABI, but deliberately does not manufacture virtio/rpmsg, audio-offload,
 * sensor-hub, or VOW support.
 *
 * Runtime validation is still required.  In particular, stop asserts reset
 * and disables the watchdog, but does not invent an AP-managed clock or power
 * domain shutdown that the vendor host did not implement.  The DVFS firmware
 * owns the SCP clock controls after boot.
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_device.h>
#include <linux/of_platform.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/remoteproc.h>
#include <linux/remoteproc/mtk_mt6797_scp.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/wait.h>

#include "mtk_mt6797_scp.h"
#include "remoteproc_internal.h"

#define MT6797_SCP_DEFAULT_FIRMWARE	"mediatek/mt6797/scp.img"

#define MT6797_SCP_SW_RSTN		0x0000
#define MT6797_SCP_SW_RSTN_BIT		BIT(0)
#define MT6797_SCP_TO_HOST		0x001c
#define MT6797_SCP_HOST_TO_SCP		0x0024
#define MT6797_SCP_WDT_CFG		0x0084
#define MT6797_SCP_IRQ_IPI		BIT(0)
#define MT6797_SCP_IRQ_WDT		BIT(8)

#define MT6797_SCP_CFG_SRAM_SIZE	0x0010
#define MT6797_SCP_CLK_SLEEP_CLEAR	0x002c
#define MT6797_SCP_CLK_SLEEP_DEBUG	0x0028
#define MT6797_SCP_CLK_SLEEP_MASK	GENMASK(3, 1)
#define MT6797_SCP_CFG_SRAM_CTRL	0x00a0
#define MT6797_SCP_CFG_SRAM_CTRL_MASK	GENMASK(3, 2)

#define MT6797_SCP_SHARE_SIZE		288
#define MT6797_SCP_SHARE_PAYLOAD	(MT6797_SCP_SHARE_SIZE - 16)
#define MT6797_SCP_READY_TIMEOUT_MS	2000
#define MT6797_SCP_IPI_TIMEOUT_US	(2000 * USEC_PER_MSEC)
#define MT6797_SCP_DRAM_ALIAS_OFFSET	0x40000000ULL
#define MT6797_SCP_DRAM_4GB_MAX		0xffffffffULL

struct mt6797_scp_share_obj {
	__le32 id;
	__le32 len;
	u8 reserved[8];
	u8 data[MT6797_SCP_SHARE_PAYLOAD];
};
static_assert(sizeof(struct mt6797_scp_share_obj) == MT6797_SCP_SHARE_SIZE);

struct mt6797_scp_ipi_desc {
	struct mutex lock;
	mt6797_scp_ipi_handler_t handler;
	void *priv;
};

struct mt6797_scp {
	struct device *dev;
	struct rproc *rproc;

	void __iomem *sram;
	phys_addr_t sram_phys;
	size_t sram_size;
	void __iomem *cfg;
	void __iomem *clkctrl;

	struct reserved_mem *dram_rmem;
	void *dram_cpu;
	phys_addr_t dram_phys;
	size_t dram_size;
	u64 dram_alias;

	struct mt6797_scp_share_obj __iomem *recv_obj;
	struct mt6797_scp_share_obj __iomem *send_obj;
	struct mt6797_scp_ipi_desc ipi_desc[MT6797_SCP_IPI_MAX];
	struct mutex send_lock;
	struct mutex state_lock;
	u8 *recv_buf;

	int irq;
	bool irq_requested;
	bool accept_ready;
	bool ready;
	wait_queue_head_t ready_wq;
};

static int mt6797_scp_map_dram(struct mt6797_scp *scp);

static void mt6797_scp_memcpy_aligned(void __iomem *dst, const void *src,
				      size_t len)
{
	size_t copied = 0;

	if (!IS_ALIGNED((unsigned long)dst, 4)) {
		void __iomem *aligned = (void __iomem *)
			ALIGN_DOWN((unsigned long)dst, 4);
		u32 value = readl_relaxed(aligned);
		size_t head = min_t(size_t, 4 - ((unsigned long)dst & 3), len);

		memcpy((u8 *)&value + ((unsigned long)dst & 3), src, head);
		writel_relaxed(value, aligned);
		copied = head;
	}

	__iowrite32_copy(dst + copied, src + copied, (len - copied) / 4);
	copied += (len - copied) & ~3UL;

	if (copied < len) {
		u32 value = readl_relaxed(dst + copied);

		memcpy(&value, src + copied, len - copied);
		writel_relaxed(value, dst + copied);
	}
}

/* Parser lives in mtk_mt6797_scp_fw.c for direct parser-only testing. */
static struct mt6797_scp *mt6797_scp_from_rproc(struct rproc *rproc)
{
	return rproc->priv;
}

static void mt6797_scp_ready_ipi(void *data, unsigned int len, void *priv)
{
	struct mt6797_scp *scp = priv;
	bool wake = false;

	mutex_lock(&scp->state_lock);
	if (scp->accept_ready) {
		WRITE_ONCE(scp->ready, true);
		wake = true;
	}
	mutex_unlock(&scp->state_lock);

	if (wake)
		wake_up_interruptible(&scp->ready_wq);
}

static void mt6797_scp_handle_ipi(struct mt6797_scp *scp)
{
	struct mt6797_scp_ipi_desc *desc;
	mt6797_scp_ipi_handler_t handler;
	u32 id, len;

	id = le32_to_cpu(readl(&scp->recv_obj->id));
	len = le32_to_cpu(readl(&scp->recv_obj->len));
	if (id >= MT6797_SCP_IPI_MAX || len > MT6797_SCP_SHARE_PAYLOAD) {
		dev_err_ratelimited(scp->dev, "invalid IPI id %u or length %u\n",
				    id, len);
		return;
	}

	desc = &scp->ipi_desc[id];
	mutex_lock(&desc->lock);
	handler = desc->handler;
	if (!handler) {
		dev_dbg(scp->dev, "no handler for IPI %u\n", id);
		goto unlock;
	}

	memcpy_fromio(scp->recv_buf, scp->recv_obj->data, len);
	if (len < MT6797_SCP_SHARE_PAYLOAD)
		memset(scp->recv_buf + len, 0, MT6797_SCP_SHARE_PAYLOAD - len);
	handler(scp->recv_buf, len, desc->priv);

unlock:
	mutex_unlock(&desc->lock);
}

static irqreturn_t mt6797_scp_irq_thread(int irq, void *priv)
{
	struct mt6797_scp *scp = priv;
	u32 status = readl(scp->cfg + MT6797_SCP_TO_HOST);
	bool watchdog = status & MT6797_SCP_IRQ_WDT;

	/* Match the stock host: a watchdog takes precedence over a queued IPI. */
	if (watchdog) {
		dev_err(scp->dev, "SCP watchdog timeout, status %#x\n", status);
		rproc_report_crash(scp->rproc, RPROC_WATCHDOG);
	} else if (status & MT6797_SCP_IRQ_IPI) {
		mt6797_scp_handle_ipi(scp);
	}

	status &= ~(MT6797_SCP_IRQ_IPI | MT6797_SCP_IRQ_WDT);
	writel(status, scp->cfg + MT6797_SCP_TO_HOST);

	return IRQ_HANDLED;
}

static void mt6797_scp_reset_assert(struct mt6797_scp *scp)
{
	u32 value = readl(scp->cfg + MT6797_SCP_SW_RSTN);

	value &= ~MT6797_SCP_SW_RSTN_BIT;
	writel(value, scp->cfg + MT6797_SCP_SW_RSTN);
	/* Publish these MMIO updates before the next hardware operation. */
	wmb();
}

static void mt6797_scp_reset_deassert(struct mt6797_scp *scp)
{
	u32 value = readl(scp->cfg + MT6797_SCP_SW_RSTN);

	value |= MT6797_SCP_SW_RSTN_BIT;
	writel(value, scp->cfg + MT6797_SCP_SW_RSTN);
	/* Publish these MMIO updates before the next hardware operation. */
	wmb();
}

static void mt6797_scp_init_mailbox(struct mt6797_scp *scp)
{
	size_t offset = scp->sram_size - 2 * MT6797_SCP_SHARE_SIZE;

	scp->recv_obj = scp->sram + offset;
	scp->send_obj = scp->sram + offset + MT6797_SCP_SHARE_SIZE;
	memset_io(scp->send_obj, 0, MT6797_SCP_SHARE_SIZE);
	writel(0, scp->cfg + MT6797_SCP_TO_HOST);
}

static int mt6797_scp_wait_ready(struct mt6797_scp *scp)
{
	int ret;

	mutex_lock(&scp->state_lock);
	WRITE_ONCE(scp->ready, false);
	scp->accept_ready = true;
	mt6797_scp_init_mailbox(scp);
	mt6797_scp_reset_deassert(scp);
	mutex_unlock(&scp->state_lock);

	ret = wait_event_interruptible_timeout(scp->ready_wq,
			READ_ONCE(scp->ready),
			msecs_to_jiffies(MT6797_SCP_READY_TIMEOUT_MS));
	if (ret > 0)
		return 0;
	if (!ret) {
		dev_err(scp->dev, "SCP ready IPI timed out\n");
		ret = -ETIMEDOUT;
	}

	mutex_lock(&scp->state_lock);
	scp->accept_ready = false;
	WRITE_ONCE(scp->ready, false);
	mt6797_scp_reset_assert(scp);
	mutex_unlock(&scp->state_lock);
	return ret;
}

static void mt6797_scp_image_hw_init(struct mt6797_scp *scp,
				     const struct mt6797_scp_fw_image *image)
{
	u32 total = image->loader.size + image->firmware.size;
	u32 value;

	writel(0, scp->clkctrl + MT6797_SCP_CLK_SLEEP_CLEAR);
	writel(((total >> 12) + 1) << 8,
	       scp->cfg + MT6797_SCP_CFG_SRAM_SIZE);

	/* LK sets SCP secure-control bit 20, queries
	 * get_devinfo_with_index(88)[28], and only then conditionally writes the
	 * one-time lock at cfg+0xdc.  Mainline has no established mapping for
	 * that exact chip-policy bit.  Safe/no-lock: do not write bit 20 at
	 * cfg+0xe0 or cfg+0xdc, and preserve LK's following SRAM-control order.
	 */
	value = readl(scp->cfg + MT6797_SCP_CFG_SRAM_CTRL);
	value |= MT6797_SCP_CFG_SRAM_CTRL_MASK;
	writel(value, scp->cfg + MT6797_SCP_CFG_SRAM_CTRL);
	/* Publish these MMIO updates before the next hardware operation. */
	wmb();
}

static int mt6797_scp_prepare(struct rproc *rproc)
{
	struct mt6797_scp *scp = mt6797_scp_from_rproc(rproc);

	mutex_lock(&scp->state_lock);
	scp->accept_ready = false;
	WRITE_ONCE(scp->ready, false);
	if (rproc->state != RPROC_DETACHED)
		mt6797_scp_reset_assert(scp);
	mutex_unlock(&scp->state_lock);
	return 0;
}

static int mt6797_scp_sanity_check(struct rproc *rproc,
				   const struct firmware *fw)
{
	struct mt6797_scp_fw_image image;
	int ret = mt6797_scp_fw_parse(fw, &image);

	if (ret)
		dev_err(&rproc->dev, "invalid MT6797 SCP image: %d\n", ret);
	return ret;
}

static int mt6797_scp_load(struct rproc *rproc, const struct firmware *fw)
{
	struct mt6797_scp *scp = mt6797_scp_from_rproc(rproc);
	struct mt6797_scp_fw_image image;
	int ret;

	ret = mt6797_scp_fw_parse(fw, &image);
	if (ret)
		return ret;
	ret = mt6797_scp_map_dram(scp);
	if (ret || !scp->dram_cpu) {
		dev_err(scp->dev, "Linux firmware boot requires a 2 MiB DRAM carveout\n");
		return ret ?: -ENODEV;
	}
	if ((size_t)image.loader.size + 2 * sizeof(u32) >
	    scp->sram_size - 2 * MT6797_SCP_SHARE_SIZE ||
	    (size_t)image.loader.size + image.firmware.size > scp->dram_size) {
		dev_err(scp->dev, "SCP image exceeds TCM or DRAM carveout\n");
		return -EOVERFLOW;
	}

	mt6797_scp_image_hw_init(scp, &image);
	mt6797_scp_memcpy_aligned(scp->sram, image.loader.data,
				  image.loader.size);
	/* LK stages both sections, then copies the loader to TCM and moves the
	 * firmware back to the reserved DRAM base.  The descriptor in TCM points
	 * the loader at that base; the loader size must not be added here.
	 */
	memcpy(scp->dram_cpu, image.firmware.data, image.firmware.size);

	writel(lower_32_bits(scp->dram_alias), scp->sram + image.loader.size);
	writel(image.firmware.size,
	       scp->sram + image.loader.size + sizeof(u32));
	/* Publish these MMIO updates before the next hardware operation. */
	wmb();

	return 0;
}

static int mt6797_scp_start(struct rproc *rproc)
{
	return mt6797_scp_wait_ready(mt6797_scp_from_rproc(rproc));
}

static int mt6797_scp_attach(struct rproc *rproc)
{
	/* LK loaded and initialized the image; the stock host only releases reset. */
	return mt6797_scp_wait_ready(mt6797_scp_from_rproc(rproc));
}

static int mt6797_scp_stop(struct rproc *rproc)
{
	struct mt6797_scp *scp = mt6797_scp_from_rproc(rproc);

	mutex_lock(&scp->state_lock);
	/* Reject a late ready IPI before reset; it cannot revive stopped state. */
	scp->accept_ready = false;
	WRITE_ONCE(scp->ready, false);
	mt6797_scp_reset_assert(scp);
	writel(0, scp->cfg + MT6797_SCP_WDT_CFG);
	mutex_unlock(&scp->state_lock);
	return 0;
}

static void *mt6797_scp_da_to_va(struct rproc *rproc, u64 da, size_t len,
				 bool *is_iomem)
{
	struct mt6797_scp *scp = mt6797_scp_from_rproc(rproc);

	if (da >= scp->sram_phys && da - scp->sram_phys <= scp->sram_size &&
	    len <= scp->sram_size - (da - scp->sram_phys)) {
		if (is_iomem)
			*is_iomem = true;
		return (void __force *)scp->sram + (da - scp->sram_phys);
	}

	if (scp->dram_cpu && da >= scp->dram_alias &&
	    da - scp->dram_alias <= scp->dram_size &&
	    len <= scp->dram_size - (da - scp->dram_alias)) {
		if (is_iomem)
			*is_iomem = false;
		return scp->dram_cpu + (da - scp->dram_alias);
	}

	return NULL;
}

static const struct rproc_ops mt6797_scp_ops = {
	.prepare = mt6797_scp_prepare,
	.start = mt6797_scp_start,
	.stop = mt6797_scp_stop,
	.attach = mt6797_scp_attach,
	.load = mt6797_scp_load,
	.sanity_check = mt6797_scp_sanity_check,
	.da_to_va = mt6797_scp_da_to_va,
};

int mt6797_scp_ipi_register(struct mt6797_scp *scp, u32 id,
			    mt6797_scp_ipi_handler_t handler, void *priv)
{
	struct mt6797_scp_ipi_desc *desc;

	if (!scp || id >= MT6797_SCP_IPI_MAX || !handler)
		return -EINVAL;

	desc = &scp->ipi_desc[id];
	mutex_lock(&desc->lock);
	if (desc->handler) {
		mutex_unlock(&desc->lock);
		return -EBUSY;
	}
	desc->handler = handler;
	desc->priv = priv;
	mutex_unlock(&desc->lock);

	return 0;
}
EXPORT_SYMBOL_GPL(mt6797_scp_ipi_register);

void mt6797_scp_ipi_unregister(struct mt6797_scp *scp, u32 id)
{
	struct mt6797_scp_ipi_desc *desc;

	if (!scp || id >= MT6797_SCP_IPI_MAX)
		return;

	desc = &scp->ipi_desc[id];
	mutex_lock(&desc->lock);
	desc->handler = NULL;
	desc->priv = NULL;
	mutex_unlock(&desc->lock);
}
EXPORT_SYMBOL_GPL(mt6797_scp_ipi_unregister);

int mt6797_scp_ipi_send(struct mt6797_scp *scp, u32 id, const void *buf,
			unsigned int len, unsigned int wait_ms)
{
	u32 state, value;
	int ret;

	if (!scp || id >= MT6797_SCP_IPI_MAX || !buf ||
	    len > MT6797_SCP_SHARE_PAYLOAD)
		return -EINVAL;

	mutex_lock(&scp->send_lock);
	/* Serialize the complete transaction with stop, not just the ready test. */
	mutex_lock(&scp->state_lock);
	if (!scp->accept_ready || !READ_ONCE(scp->ready)) {
		ret = -ENETDOWN;
		goto unlock_state;
	}

	state = readl(scp->clkctrl + MT6797_SCP_CLK_SLEEP_DEBUG);
	if ((state & MT6797_SCP_CLK_SLEEP_MASK) && id != MT6797_SCP_IPI_DVFS_WAKE) {
		ret = -EBUSY;
		goto unlock_state;
	}

	ret = readl_poll_timeout_atomic(scp->cfg + MT6797_SCP_HOST_TO_SCP,
					value, !value, 10,
					MT6797_SCP_IPI_TIMEOUT_US);
	if (ret)
		goto unlock_state;

	mt6797_scp_memcpy_aligned(scp->send_obj->data, buf, len);
	writel(cpu_to_le32(len), &scp->send_obj->len);
	writel(cpu_to_le32(id), &scp->send_obj->id);
	/* Publish these MMIO updates before the next hardware operation. */
	wmb();
	writel(MT6797_SCP_IRQ_IPI, scp->cfg + MT6797_SCP_HOST_TO_SCP);

	if (wait_ms)
		ret = readl_poll_timeout_atomic(scp->cfg + MT6797_SCP_HOST_TO_SCP,
						value, !value, 10,
						wait_ms * USEC_PER_MSEC);
unlock_state:
	mutex_unlock(&scp->state_lock);
	mutex_unlock(&scp->send_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mt6797_scp_ipi_send);

struct mt6797_scp *mt6797_scp_get(struct platform_device *pdev)
{
	struct device_node *node;
	struct platform_device *scp_pdev;
	struct mt6797_scp *scp;

	node = of_parse_phandle(pdev->dev.of_node, "mediatek,scp", 0);
	if (!node)
		return ERR_PTR(-ENODEV);
	scp_pdev = of_find_device_by_node(node);
	of_node_put(node);
	if (!scp_pdev)
		return ERR_PTR(-EPROBE_DEFER);

	scp = platform_get_drvdata(scp_pdev);
	if (!scp) {
		put_device(&scp_pdev->dev);
		return ERR_PTR(-EPROBE_DEFER);
	}
	return scp;
}
EXPORT_SYMBOL_GPL(mt6797_scp_get);

void mt6797_scp_put(struct mt6797_scp *scp)
{
	if (scp)
		put_device(scp->dev);
}
EXPORT_SYMBOL_GPL(mt6797_scp_put);

struct rproc *mt6797_scp_get_rproc(struct mt6797_scp *scp)
{
	return scp ? scp->rproc : ERR_PTR(-EINVAL);
}
EXPORT_SYMBOL_GPL(mt6797_scp_get_rproc);

static u64 mt6797_scp_dram_end(void)
{
	struct device_node *node;
	struct resource res;
	u64 end = 0;
	int index;

	for_each_node_by_type(node, "memory") {
		for (index = 0; !of_address_to_resource(node, index, &res); index++)
			end = max_t(u64, end, res.end);
	}

	return end;
}

static int mt6797_scp_map_dram(struct mt6797_scp *scp)
{
	struct device_node *node;
	u64 dram_offset = 0;

	if (scp->dram_cpu)
		return 0;

	node = of_parse_phandle(scp->dev->of_node, "memory-region", 0);
	if (!node)
		return 0;
	scp->dram_rmem = of_reserved_mem_lookup(node);
	of_node_put(node);
	if (!scp->dram_rmem)
		return -ENODEV;
	if (scp->dram_rmem->size < 2 * 1024 * 1024 ||
	    scp->dram_rmem->base + scp->dram_rmem->size - 1 > 0xbfffffffULL)
		return -ERANGE;

	scp->dram_cpu = memremap(scp->dram_rmem->base, scp->dram_rmem->size,
				 MEMREMAP_WC);
	if (!scp->dram_cpu)
		return -ENOMEM;
	scp->dram_phys = scp->dram_rmem->base;
	scp->dram_size = scp->dram_rmem->size;

	if (mt6797_scp_dram_end() > MT6797_SCP_DRAM_4GB_MAX)
		dram_offset = MT6797_SCP_DRAM_ALIAS_OFFSET;
	scp->dram_alias = scp->dram_phys + dram_offset;

	return 0;
}

static void mt6797_scp_unmap_dram(struct mt6797_scp *scp)
{
	if (scp->dram_cpu)
		memunmap(scp->dram_cpu);
	scp->dram_cpu = NULL;
}

static void mt6797_scp_irq_shutdown(struct mt6797_scp *scp)
{
	if (!scp->irq_requested)
		return;

	disable_irq(scp->irq);
	/* free_irq() also synchronizes the threaded handler before buffers go away. */
	free_irq(scp->irq, scp);
	scp->irq_requested = false;
}

static int mt6797_scp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6797_scp *scp;
	struct rproc *rproc;
	struct resource *sram;
	const char *fw_name;
	bool linux_boot;
	int ret, i;

	sram = platform_get_resource_byname(pdev, IORESOURCE_MEM, "sram");
	if (!sram)
		return dev_err_probe(dev, -ENODEV, "missing SRAM resource\n");
	if (resource_size(sram) < 2 * MT6797_SCP_SHARE_SIZE)
		return dev_err_probe(dev, -EOVERFLOW, "SCP SRAM is too small\n");

	linux_boot = !rproc_of_parse_firmware(dev, 0, &fw_name);
	if (!linux_boot)
		fw_name = MT6797_SCP_DEFAULT_FIRMWARE;

	rproc = devm_rproc_alloc(dev, dev->of_node->name, &mt6797_scp_ops,
				 fw_name, sizeof(*scp));
	if (!rproc)
		return -ENOMEM;
	scp = rproc->priv;
	scp->dev = dev;
	scp->rproc = rproc;
	platform_set_drvdata(pdev, scp);

	scp->sram = devm_ioremap_resource(dev, sram);
	if (IS_ERR(scp->sram))
		return PTR_ERR(scp->sram);
	scp->sram_phys = sram->start;
	scp->sram_size = resource_size(sram);
	scp->cfg = devm_platform_ioremap_resource_byname(pdev, "cfg");
	if (IS_ERR(scp->cfg))
		return PTR_ERR(scp->cfg);
	scp->clkctrl = devm_platform_ioremap_resource_byname(pdev, "clkctrl");
	if (IS_ERR(scp->clkctrl))
		return PTR_ERR(scp->clkctrl);

	if (linux_boot) {
		ret = mt6797_scp_map_dram(scp);
		if (ret)
			return dev_err_probe(dev, ret, "failed to map SCP DRAM\n");
	}

	scp->recv_buf = kmalloc(MT6797_SCP_SHARE_PAYLOAD, GFP_KERNEL);
	if (!scp->recv_buf) {
		ret = -ENOMEM;
		goto unmap_dram;
	}
	mutex_init(&scp->send_lock);
	mutex_init(&scp->state_lock);
	for (i = 0; i < MT6797_SCP_IPI_MAX; i++)
		mutex_init(&scp->ipi_desc[i].lock);
	init_waitqueue_head(&scp->ready_wq);

	ret = mt6797_scp_ipi_register(scp, MT6797_SCP_IPI_SCP_READY,
				      mt6797_scp_ready_ipi, scp);
	if (ret)
		goto free_recv_buf;

	scp->irq = platform_get_irq(pdev, 0);
	if (scp->irq < 0) {
		ret = scp->irq;
		goto unregister_ready;
	}
	ret = request_threaded_irq(scp->irq, NULL, mt6797_scp_irq_thread,
				   IRQF_ONESHOT, dev_name(dev), scp);
	if (ret)
		goto unregister_ready;
	scp->irq_requested = true;

	/* A firmware-name property selects a Linux-loaded boot; otherwise attach
	 * to the LK-loaded image exactly as the stock host does.  Recovery always
	 * uses the standard firmware loader path.
	 */
	if (!linux_boot)
		rproc->state = RPROC_DETACHED;
	ret = rproc_add(rproc);
	if (ret)
		goto shutdown_irq;

	dev_info(dev, "MT6797 SCP registered (%s); runtime validation pending\n",
		 linux_boot ? "Linux firmware boot" : "LK firmware attach");
	return 0;

shutdown_irq:
	mt6797_scp_irq_shutdown(scp);
unregister_ready:
	mt6797_scp_ipi_unregister(scp, MT6797_SCP_IPI_SCP_READY);
free_recv_buf:
	kfree(scp->recv_buf);
unmap_dram:
	mt6797_scp_unmap_dram(scp);
	return ret;
}

static void mt6797_scp_remove(struct platform_device *pdev)
{
	struct mt6797_scp *scp = platform_get_drvdata(pdev);

	rproc_del(scp->rproc);
	mt6797_scp_irq_shutdown(scp);
	mt6797_scp_ipi_unregister(scp, MT6797_SCP_IPI_SCP_READY);
	kfree(scp->recv_buf);
	mt6797_scp_unmap_dram(scp);
}

static const struct of_device_id mt6797_scp_of_match[] = {
	{ .compatible = "mediatek,mt6797-scp" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mt6797_scp_of_match);

static struct platform_driver mt6797_scp_driver = {
	.probe = mt6797_scp_probe,
	.remove = mt6797_scp_remove,
	.driver = {
		.name = "mtk-mt6797-scp",
		.of_match_table = mt6797_scp_of_match,
	},
};
module_platform_driver(mt6797_scp_driver);

MODULE_DESCRIPTION("MediaTek MT6797 SCP remoteproc and vendor IPI driver");
MODULE_LICENSE("GPL");
MODULE_FIRMWARE(MT6797_SCP_DEFAULT_FIRMWARE);
