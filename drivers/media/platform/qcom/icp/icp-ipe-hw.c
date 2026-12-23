// SPDX-License-Identifier: GPL-2.0-only
/* Titan 170 IPE register ownership and bounded CDM/TOP reset. */

#include <kunit/static_stub.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/regmap.h>
#include <linux/slab.h>

#include "icp-ipe-hw.h"

#define IPE_CDM_RESET		0x0010
#define IPE_CDM_IRQ_CLEAR	0x0034
#define IPE_CDM_IRQ_CLEAR_CMD	0x0038
#define IPE_CDM_IRQ_STATUS	0x0044
#define IPE_TOP_RESET		0x1008
#define IPE_TOP_IRQ_STATUS	0x100c
#define IPE_TOP_IRQ_CLEAR	0x1014
#define IPE_TOP_IRQ_CLEAR_CMD	0x101c
#define IPE_RESET_DONE		BIT(0)
#define IPE_RESET_POLL_US	100
#define IPE_RESET_TIMEOUT_US	50000

struct icp_ipe_hw {
	struct device *dev;
	unsigned int num_cores;
	struct device *domain[ICP_IPE_NUM_CORES];
	struct resource *region[ICP_IPE_NUM_CORES];
	void __iomem *base[ICP_IPE_NUM_CORES];
	struct regmap *map[ICP_IPE_NUM_CORES];
	struct mutex lock;
	int (*software_control)(struct icp_ipe_hw *hw, unsigned int core);
};

static const struct regmap_config icp_ipe_regmap_config = {
	.reg_bits = 32,
	.val_bits = 32,
	.reg_stride = 4,
	.max_register = IPE_TOP_IRQ_CLEAR_CMD,
	.cache_type = REGCACHE_NONE,
	.val_format_endian = REGMAP_ENDIAN_LITTLE,
};

static int icp_ipe_software_control(struct icp_ipe_hw *hw, unsigned int core)
{
	/* Never bypass an unsupported or failed genpd ownership transition. */
	return dev_pm_genpd_set_hwmode(hw->domain[core], false);
}

static int icp_ipe_clear_done(struct regmap *map, u32 clear, u32 command, u32 status)
{
	u32 value;
	int ret;

	ret = regmap_write(map, clear, IPE_RESET_DONE);
	if (ret)
		return ret;
	ret = regmap_write(map, command, 1);
	if (ret)
		return ret;
	return regmap_read_poll_timeout(map, status, value, !(value & IPE_RESET_DONE),
					IPE_RESET_POLL_US, IPE_RESET_TIMEOUT_US);
}

static int icp_ipe_reset_block(struct regmap *map, u32 reset, u32 reset_value,
			       u32 clear, u32 command, u32 status, bool *done)
{
	u32 value;
	int ret;

	/* A retained DONE bit must not satisfy the next reset's completion. */
	ret = icp_ipe_clear_done(map, clear, command, status);
	if (ret)
		return ret;
	ret = regmap_write(map, reset, reset_value);
	if (ret)
		return ret;
	ret = regmap_read_poll_timeout(map, status, value, value & IPE_RESET_DONE,
					IPE_RESET_POLL_US, IPE_RESET_TIMEOUT_US);
	if (ret)
		return ret;
	*done = true;
	return icp_ipe_clear_done(map, clear, command, status);
}

int icp_ipe_hw_reset(struct icp_ipe_hw *hw, u32 cores,
		     struct icp_ipe_reset_result *result)
{
	struct icp_ipe_reset_result value = {};
	unsigned int core;
	bool done;
	int ret, error = 0;

	if (!hw || !result || !cores || cores & ~GENMASK(hw->num_cores - 1, 0))
		return -EINVAL;
	mutex_lock(&hw->lock);
	for (core = 0; core < hw->num_cores; core++) {
		if (!(cores & BIT(core)))
			continue;
		ret = hw->software_control(hw, core);
		if (ret) {
			error = error ?: ret;
			continue;
		}
		done = false;
		ret = icp_ipe_reset_block(hw->map[core], IPE_CDM_RESET, 0xf,
			IPE_CDM_IRQ_CLEAR, IPE_CDM_IRQ_CLEAR_CMD, IPE_CDM_IRQ_STATUS, &done);
		if (done)
			value.cdm_done |= BIT(core);
		error = error ?: ret;
		/* TOP recovery has its own full timeout even after a CDM failure. */
		done = false;
		ret = icp_ipe_reset_block(hw->map[core], IPE_TOP_RESET, 3,
			IPE_TOP_IRQ_CLEAR, IPE_TOP_IRQ_CLEAR_CMD, IPE_TOP_IRQ_STATUS, &done);
		if (done)
			value.top_done |= BIT(core);
		error = error ?: ret;
	}
	*result = value;
	mutex_unlock(&hw->lock);
	return error;
}

int icp_ipe_hw_start(struct icp_ipe_hw *hw, struct icp_ipe_reset_result *result)
{
	return hw ? icp_ipe_hw_reset(hw, GENMASK(hw->num_cores - 1, 0), result) : -EINVAL;
}

int icp_ipe_hw_stop(struct icp_ipe_hw *hw, struct icp_ipe_reset_result *result)
{
	KUNIT_STATIC_STUB_REDIRECT(icp_ipe_hw_stop, hw, result);
	return hw ? icp_ipe_hw_reset(hw, GENMASK(hw->num_cores - 1, 0), result) : -EINVAL;
}

void icp_ipe_hw_put(struct icp_ipe_hw *hw)
{
	unsigned int core;

	if (!hw)
		return;
	for (core = ICP_IPE_NUM_CORES; core-- > 0;) {
		if (hw->map[core])
			regmap_exit(hw->map[core]);
		if (hw->base[core])
			iounmap(hw->base[core]);
		if (hw->region[core])
			release_mem_region(hw->region[core]->start, resource_size(hw->region[core]));
	}
	put_device(hw->dev);
	kfree(hw);
}

int icp_ipe_hw_get(struct platform_device *pdev, const char * const *names,
		   struct device * const *domains, unsigned int num_cores,
		   struct icp_ipe_hw **out)
{
	struct icp_ipe_hw *hw;
	struct regmap_config config = icp_ipe_regmap_config;
	struct resource *region;
	unsigned int core;
	int ret;

	if (!pdev || !domains || !out || !num_cores || num_cores > ICP_IPE_NUM_CORES)
		return -EINVAL;
	*out = NULL;
	for (core = 0; core < num_cores; core++)
		if (IS_ERR_OR_NULL(domains[core]))
			return -EINVAL;
	hw = kzalloc(sizeof(*hw), GFP_KERNEL);
	if (!hw)
		return -ENOMEM;
	hw->dev = get_device(&pdev->dev);
	hw->num_cores = num_cores;
	hw->software_control = icp_ipe_software_control;
	mutex_init(&hw->lock);
	for (core = 0; core < num_cores; core++) {
		hw->domain[core] = domains[core];
		region = platform_get_resource_byname(pdev, IORESOURCE_MEM, names[core]);
		if (!region || resource_size(region) < IPE_TOP_IRQ_CLEAR_CMD + 4) {
			ret = -EINVAL;
			goto free;
		}
		hw->region[core] = request_mem_region(region->start, resource_size(region),
						     dev_name(&pdev->dev));
		if (!hw->region[core]) {
			ret = -EBUSY;
			goto free;
		}
		hw->base[core] = ioremap(region->start, resource_size(region));
		if (!hw->base[core]) {
			ret = -ENOMEM;
			goto free;
		}
		config.name = names[core];
		hw->map[core] = regmap_init_mmio(&pdev->dev, hw->base[core], &config);
		if (IS_ERR(hw->map[core])) {
			ret = PTR_ERR(hw->map[core]);
			hw->map[core] = NULL;
			goto free;
		}
	}
	*out = hw;
	return 0;
free:
	icp_ipe_hw_put(hw);
	return ret;
}

#if IS_ENABLED(CONFIG_VIDEO_QCOM_ICP_KUNIT_TEST)
#include "icp-ipe-hw-test.c"
#endif
