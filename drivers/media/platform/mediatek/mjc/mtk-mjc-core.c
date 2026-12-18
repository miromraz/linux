// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6797 Motion Judder Compensation GCE/DMA execution core.
 *
 * Resource provenance:
 *   lineage-geminipda/android_kernel_planet_mt6797, commit
 *   c5b0be85017ad0c599725e8273842efdbecdd88a:
 *   - drivers/misc/mediatek/mjc/v1.0/mjc_kernel_driver.c
 *   - arch/arm64/boot/dts/mt6797.dtsi
 *   - drivers/misc/mediatek/m4u/mt6797/m4u_port.h
 *   ixoo/gemini-pda-linux, patches/v7.1.3/0026 and 0027: MT6797 GCE.
 *
 * The vendor ABI only supplies raw MJC MMIO and an interrupt wait.  The
 * interpolation algorithm and register programs live in vendor libmjc.  This
 * driver deliberately does not manufacture those programs or a general video
 * ABI.  The optional test front end executes externally recovered programs
 * through GCE, with all four MJC clients translated by the MediaTek IOMMU.
 */

#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/limits.h>
#include <linux/mailbox_controller.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>

#include "mtk-mjc-core.h"
#include "mtk-mjc-program.h"

static bool test_device;
module_param(test_device, bool, 0444);
MODULE_PARM_DESC(test_device,
		 "Register the CAP_SYS_ADMIN MJC test device (default: disabled)");

static void mtk_mjc_gce_done(struct mbox_client *client, void *message)
{
	struct mtk_mjc_dev *mjc = client->dev ?
		dev_get_drvdata(client->dev) : NULL;
	struct cmdq_cb_data *data = message;

	if (!mjc)
		return;

	mjc->gce_status = data ? data->sta : -EIO;
}

static irqreturn_t mtk_mjc_irq(int irq, void *data)
{
	struct mtk_mjc_dev *mjc = data;

	disable_irq_nosync(mjc->irq);
	complete(&mjc->engine_done);

	return IRQ_HANDLED;
}

struct mtk_mjc_packet {
	struct mtk_mjc_dev *mjc;
	struct cmdq_pkt pkt;
};

static int mtk_mjc_cmdq_write(void *priv, u32 pa_base, u16 offset,
			      u32 value, u32 mask)
{
	struct mtk_mjc_packet *packet = priv;

	return packet->mjc->reg.pkt_write_mask(&packet->pkt,
					       packet->mjc->reg.subsys,
					       pa_base, offset, value, mask);
}

int mtk_mjc_submit(struct mtk_mjc_dev *mjc,
		   const struct mtk_mjc_test_write *writes,
		   const u32 *values, u32 count, bool wait_engine,
		   u32 timeout_ms)
{
	struct mtk_mjc_packet *packet;
	long wait_ret;
	int ret;

	if (!mjc || !writes || !values || !count)
		return -EINVAL;

	ret = mtk_mjc_validate_writes(writes, count, mjc->reg.size);
	if (ret)
		return ret;

	packet = kzalloc_obj(*packet);
	if (!packet)
		return -ENOMEM;
	packet->mjc = mjc;

	mutex_lock(&mjc->run_lock);

	ret = pm_runtime_get_sync(mjc->dev);
	if (ret < 0) {
		pm_runtime_put_noidle(mjc->dev);
		goto out_unlock;
	}

	ret = clk_bulk_prepare_enable(MTK_MJC_NUM_CLOCKS, mjc->clks);
	if (ret)
		goto out_pm_put;

	ret = cmdq_pkt_create(mjc->cmdq, &packet->pkt,
			     (count * 3 + 2) * CMDQ_INST_SIZE);
	if (ret)
		goto out_clocks_off;

	ret = mtk_mjc_emit_writes(mtk_mjc_cmdq_write, packet,
				 mjc->reg.pa_base, writes, values, count);
	if (ret)
		goto out_packet;

	ret = cmdq_pkt_eoc(&packet->pkt);
	if (ret)
		goto out_packet;

	reinit_completion(&mjc->engine_done);
	mjc->gce_status = -EINPROGRESS;
	mjc->cmdq->client.rx_callback = mtk_mjc_gce_done;
	if (wait_engine)
		enable_irq(mjc->irq);

	dma_sync_single_for_device(mjc->cmdq->chan->mbox->dev,
				   packet->pkt.pa_base,
				   packet->pkt.cmd_buf_size, DMA_TO_DEVICE);

	ret = mbox_send_message(mjc->cmdq->chan, &packet->pkt);
	if (ret < 0) {
		if (wait_engine)
			disable_irq(mjc->irq);
		goto out_packet;
	}
	mbox_client_txdone(mjc->cmdq->chan, 0);

	ret = mbox_flush(mjc->cmdq->chan, timeout_ms);
	if (!ret)
		ret = mjc->gce_status;
	if (ret) {
		if (wait_engine)
			disable_irq(mjc->irq);
		goto out_packet;
	}

	if (wait_engine) {
		wait_ret = wait_for_completion_interruptible_timeout(
			&mjc->engine_done, msecs_to_jiffies(timeout_ms));
		if (wait_ret < 0)
			ret = wait_ret;
		else if (!wait_ret)
			ret = -ETIMEDOUT;
		if (ret)
			disable_irq(mjc->irq);
	}

out_packet:
	cmdq_pkt_destroy(mjc->cmdq, &packet->pkt);
out_clocks_off:
	clk_bulk_disable_unprepare(MTK_MJC_NUM_CLOCKS, mjc->clks);
out_pm_put:
	pm_runtime_mark_last_busy(mjc->dev);
	pm_runtime_put(mjc->dev);
out_unlock:
	mutex_unlock(&mjc->run_lock);
	kfree(packet);

	return ret;
}

static int mtk_mjc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *res;
	struct mtk_mjc_dev *mjc;
	int ret;

	mjc = devm_kzalloc(dev, sizeof(*mjc), GFP_KERNEL);
	if (!mjc)
		return -ENOMEM;

	mjc->dev = dev;
	mutex_init(&mjc->run_lock);
	init_completion(&mjc->engine_done);
	platform_set_drvdata(pdev, mjc);

	res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
	if (!res)
		return -ENODEV;
	if (resource_size(res) < 4 || resource_size(res) > U16_MAX)
		return dev_err_probe(dev, -EINVAL, "invalid MJC register window\n");

	ret = cmdq_dev_get_client_reg(dev, &mjc->reg, 0);
	if (ret)
		return dev_err_probe(dev, ret, "failed to parse MJC GCE window\n");
	mjc->reg.size = (u16)resource_size(res);

	if (!device_iommu_mapped(dev))
		return dev_err_probe(dev, -ENODEV,
				     "MJC requires larb4 IOMMU translation\n");

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return dev_err_probe(dev, ret, "failed to select 32-bit DMA\n");

	mjc->cmdq = cmdq_mbox_create(dev, 0);
	if (IS_ERR(mjc->cmdq))
		return dev_err_probe(dev, PTR_ERR(mjc->cmdq),
				     "failed to acquire MJC GCE channel\n");

	mjc->irq = platform_get_irq(pdev, 0);
	if (mjc->irq < 0) {
		ret = mjc->irq;
		goto err_cmdq;
	}

	ret = devm_clk_bulk_get_all(dev, &mjc->clks);
	if (ret < 0) {
		ret = dev_err_probe(dev, ret, "failed to acquire MJC clocks\n");
		goto err_cmdq;
	}
	if (ret != MTK_MJC_NUM_CLOCKS) {
		ret = dev_err_probe(dev, -EINVAL,
				    "MJC requires all nine vendor gates/muxes\n");
		goto err_cmdq;
	}

	ret = devm_request_irq(dev, mjc->irq, mtk_mjc_irq, IRQF_NO_AUTOEN,
			       dev_name(dev), mjc);
	if (ret)
		goto err_cmdq;

	pm_runtime_enable(dev);
	platform_set_drvdata(pdev, mjc);

	if (test_device) {
		ret = mtk_mjc_debug_register(mjc);
		if (ret)
			goto err_pm;
	}

	dev_info(dev, "registered MT6797 MJC execution core; test device %s\n",
		 test_device ? "enabled" : "disabled");

	return 0;

err_pm:
	pm_runtime_disable(dev);
err_cmdq:
	cmdq_mbox_destroy(mjc->cmdq);
	return ret;
}

static void mtk_mjc_remove(struct platform_device *pdev)
{
	struct mtk_mjc_dev *mjc = platform_get_drvdata(pdev);

	mtk_mjc_debug_unregister(mjc);
	pm_runtime_disable(&pdev->dev);
	cmdq_mbox_destroy(mjc->cmdq);
}

static const struct of_device_id mtk_mjc_of_match[] = {
	{ .compatible = "mediatek,mt6797-mjc" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_mjc_of_match);

static struct platform_driver mtk_mjc_driver = {
	.probe = mtk_mjc_probe,
	.remove = mtk_mjc_remove,
	.driver = {
		.name = "mtk-mjc",
		.of_match_table = mtk_mjc_of_match,
	},
};
module_platform_driver(mtk_mjc_driver);

MODULE_DESCRIPTION("MediaTek MT6797 MJC GCE/IOMMU execution core");
MODULE_LICENSE("GPL");
