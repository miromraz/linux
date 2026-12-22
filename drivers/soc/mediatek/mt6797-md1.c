// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6797 MD1 resource and bounded power foundations.
 *
 * This is deliberately not a modem transport. It creates no AT, WWAN or
 * data interface and never releases the MD1 boot vector. Probe is read-only
 * unless the power_cycle module parameter is explicitly enabled.
 *
 * Vendor provenance: gemian/gemini-linux-kernel-3.18 commit
 * 8cfe6596a503612e3332d9c26e292a19525a7f07 ("vendor" below).
 */

#include <linux/arm-smccc.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>

/* vendor arch/arm64/boot/dts/mt6797.dtsi:1784-1792 */
static const char * const mtk_md1_window_names[] = {
	"ap-cldma-ao", "md-cldma-ao", "ap-cldma-pdn", "md-cldma-pdn",
	"ap-ccif", "md-ccif",
};

static const char * const mtk_md1_irq_names[] = {
	"cldma", "ccif", "md-wdt",
};

/* vendor arch/arm64/boot/dts/mt6797.dtsi:1797-1817 (MD1 MTCMOS excluded). */
static const char * const mtk_md1_clock_names[] = {
	"infra-ccif-ap", "infra-ccif-md",
	"infra-ap-c2k-ccif-0", "infra-ap-c2k-ccif-1",
	"infra-md2md-ccif-0", "infra-md2md-ccif-1",
	"infra-md2md-ccif-2", "infra-md2md-ccif-3",
	"infra-md2md-ccif-4", "infra-md2md-ccif-5",
};

/* vendor drivers/clk/mediatek/clk-mt6797-pg.c:132-157,182-222. */
#define MTK_MD1_POWERON_CONFIG_EN	0x000
#define MTK_MD1_POWERON_CONFIG_VALUE	0x0b160001
#define MTK_MD1_PWR_STATUS		0x180
#define MTK_MD1_PWR_STATUS_2ND		0x184
#define MTK_MD1_PWR_CON			0x320
#define MTK_MD1_EXT_BUCK_ISO		0x390
#define MTK_MD1_PWR_RST_B		BIT(0)
#define MTK_MD1_PWR_ISO			BIT(1)
#define MTK_MD1_PWR_ON			BIT(2)
#define MTK_MD1_PWR_ON_2ND		BIT(3)
#define MTK_MD1_PWR_CLK_DIS		BIT(4)
#define MTK_MD1_SRAM_PDN		BIT(8)
#define MTK_MD1_PWR_STA_MASK		BIT(0)
#define MTK_MD1_EXT_BUCK_ISO_BIT	BIT(0)

/*
 * vendor drivers/clk/mediatek/clk-mt6797-pg.c:169-192 and
 * /var/tmp/ref-gemini/docs-text/rt1.txt:13071-13110,13208-13277,13380-13449.
 */
#define MTK_MD1_TOPAXI_PROTECTEN	0x220
#define MTK_MD1_TOPAXI_PROTECTSTA1	0x228
#define MTK_MD1_PROT_MASK		(BIT(3) | BIT(4) | BIT(5) | BIT(7) | \
					 BIT(10) | BIT(16))

/*
 * vendor eccci/mt6797/cldma_reg.h:26 and cldma_platform.c:821-833 call
 * this SRCCLKENA. The independent RT6797 register table calls the same
 * address SPM_WAKEUP_EVENT_EN, reset 0x0000ffff (rt1.txt:16818-16832).
 * Keep it read-only until ownership and meaning are resolved on hardware.
 */
#define MTK_MD1_SRCCLKENA_TRAP		0xf0c

/* vendor ccci_platform.c:105-112,666-744; rt1.txt:8742-8747. */
#define MTK_MD1_INFRA_BASE		0x10000000
#define MTK_MD1_INFRA_LPAE		0xf00
#define MTK_MD1_DDR_4GB_SUPPORT		BIT(13)
#define MTK_MD1_BANK0_MAP0		0x300
#define MTK_MD1_BANK0_MAP1		0x304
#define MTK_MD1_BANK4_MAP0		0x310
#define MTK_MD1_BANK4_MAP1		0x314
#define MTK_MD1_REMAP_BANK_SIZE		0x02000000
#define MTK_MD1_DRAM_OFFSET		0x40000000

/* vendor mt_spm_reg_mt6797.h:193,1217-1219; retained PCM confirms 0x10006404. */
#define MTK_MD1_SPM_BASE		0x10006000
#define MTK_MD1_MDBSI_CON		0x404
/*
 * vendor base/power/mt6797/mt_clkbuf_ctl.c spm_clk_buf_ctrl(): buffer i of 1..3 is bit
 * i - 1, and the modem-on table is { on, off, on, on }.  Bit 0 is the
 * connectivity buffer, so leave it as found and set only the modem's two.
 */
#define MTK_MD1_RF_CLK_BUF_MASK		GENMASK(2, 1)
#define MTK_MD1_RF_CLK_BUF_MODEM_ON	GENMASK(2, 1)

/* vendor mt_clkbuf_ctl.c:423-476 (only the non-PMIC/RF branch is replayed). */
#define MTK_MD1_APMIXED_BASE		0x1000c000
#define MTK_MD1_AP_PLL_CON0		0x000
#define MTK_MD1_MDPLL1_CON0		0x2c8
#define MTK_MD1_CLKSW_BASE		0x20150000
#define MTK_MD1_CLKSW_LEN		0x118
#define MTK_MD1_GLOBAL_DCM_BASE		0x20130000
#define MTK_MD1_GLOBAL_DCM_LEN		0x1004
#define MTK_MD1_PERI_MISC_BASE		0x20060000
#define MTK_MD1_PERI_MISC_LEN		0xd0
#define MTK_MD1_L1A0_BASE		0x260f0000
#define MTK_MD1_L1A0_LEN		0x200
#define MTK_MD1_TOP_PLL_BASE		0x20140000
#define MTK_MD1_TOP_PLL_LEN		0x18
#define MTK_MD1_SYS_CLK_BASE		0x20120000
#define MTK_MD1_SYS_CLK_LEN		0xd0
#define MTK_MD1_R_CLKSEL_CTL		0x024
#define MTK_MD1_R_FLEXCKGEN_SEL0	0x028
#define MTK_MD1_R_FLEXCKGEN_SEL1	0x02c
#define MTK_MD1_R_FLEXCKGEN_STS0	0x030
#define MTK_MD1_R_FLEXCKGEN_STS1	0x034
#define MTK_MD1_R_PLL_STS		0x040
#define MTK_MD1_R_FLEXCKGEN_SEL2	0x044
#define MTK_MD1_R_FLEXCKGEN_STS2	0x048
#define MTK_MD1_GLOBAL_DUMMY		0x1000
#define MTK_MD1_PLL_MAGIC		0x67550000
#define MTK_MD1_PSMCU_AO_CLK_CTL	0x0c0
#define MTK_MD1_L1_PMS			0x0c4
#define MTK_MD1_L1MCU_DCM_CON		0x180
#define MTK_MD1_L1MCU_DCM_CON2		0x184
#define MTK_MD1_DCM_PLLCK_SEL		0x188
#define MTK_MD1_L1MCU_PWR_AWARE		0x190
#define MTK_MD1_L1AO_PWR_AWARE		0x194
#define MTK_MD1_BUSL2DCM_CON3		0x198

/* ATF include/bl31/services/sip_svc.h:85-90 and drivers/emi/emi_mpu.c. */
#define MTK_SIP_KERNEL_EMIMPU_READ	0xc2000208
#define MTK_SIP_KERNEL_EMIMPU_SET	0xc2000209
#define MTK_MD1_MPU_SHARED_ID		7
#define MTK_MD1_MPU_FIRST_ID		13
#define MTK_MD1_MPU_SHARED_RANGE	0x198
#define MTK_MD1_MPU_SHARED_ATTR		0x1bc
#define MTK_MD1_MPU_FIRST_RANGE		0x288
#define MTK_MD1_MPU_FIRST_ATTR		0x2ac
#define MTK_MD1_MPU_ATTR_MASK		0x00ffffff
#define MTK_MD1_MPU_SHARED_PERMISSION	0x00b6d140
#define MTK_MD1_MPU_FIRST_PERMISSION	0x0016db44
#define MTK_MD1_MPU_ALIGN		0x10000

#define MTK_MD1_POLL_US			10000
#define MTK_MD1_POLL_COUNT		100
#define MTK_MD1_PLL_POLL_US		100
#define MTK_MD1_PLL_POLL_COUNT		1000
#define MTK_MD1_PLL_START_US		200
#define MTK_MD1_CLK_BUF_DELAY_US	2
#define MTK_MD1_MAX_UNDO		64

/* vendor ccci_util/ccci_util_lib_load_img.c:923-946 (prt_img_hdr_t). */
#define MTK_MD1_IMG_MAGIC		0x58881688
#define MTK_MD1_IMG_EXT_MAGIC		0x58891689

struct mtk_md1_img_header {
	__le32 magic;
	__le32 dsize;
	u8 name[32];
	__le32 maddr;
	__le32 mode;
	__le32 ext_magic;
	__le32 hdr_size;
	__le32 hdr_version;
	__le32 img_type;
	__le32 img_list_end;
	__le32 align_size;
	__le32 dsize_extend;
	__le32 maddr_extend;
} __packed;

static_assert(sizeof(struct mtk_md1_img_header) == 80);

/*
 * vendor ccci_util/ccci_util_lib_main.h:68-99 (md_check_header_v5) and
 * include/mt-plat/mt_ccci_common.h:72,90-112,126-136.
 */
#define MTK_MD1_CHECK_MAGIC		"CHECK_HEADER"
#define MTK_MD1_CHECK_VERSION		5
#define MTK_MD1_REGION_COUNT		5

struct mtk_md1_check_header {
	u8 magic[12];
	__le32 header_verno;
	__le32 product_ver;
	__le32 image_type;
	u8 platform[16];
	u8 build_time[64];
	u8 build_ver[64];
	u8 bind_sys_id;
	u8 ext_attr;
	u8 reserved[2];
	__le32 mem_size;
	__le32 md_img_size;
	__le32 rpc_sec_mem_addr;
	__le32 dsp_img_offset;
	__le32 dsp_img_size;
	__le32 region_num;
	struct {
		__le32 offset;
		__le32 size;
	} region[8];
	__le32 domain_attr[4];
	__le32 arm7_img_offset;
	__le32 arm7_img_size;
	u8 reserved_1[56];
	__le32 size;
} __packed;

static_assert(sizeof(struct mtk_md1_check_header) == 344);

struct mtk_md1_image_info {
	u32 version;
	u32 mem_size;
	u32 image_size;
	struct {
		u32 offset;
		u32 size;
	} region[MTK_MD1_REGION_COUNT];
};

struct mtk_md1;

struct mtk_md1_ops {
	int (*read32)(struct mtk_md1 *md, u32 addr, u32 *value);
	int (*write32)(struct mtk_md1 *md, u32 addr, u32 value);
	void (*smc)(struct mtk_md1 *md, u32 function, u64 arg0, u64 arg1,
		    u64 arg2, struct arm_smccc_res *res);
	void (*udelay)(struct mtk_md1 *md, unsigned int us);
	void (*wait)(struct mtk_md1 *md, u32 addr, u32 mask, u32 value);
	int (*rails_on)(struct mtk_md1 *md);
	int (*mtcmos_on)(struct mtk_md1 *md);
	int (*power_off)(struct mtk_md1 *md);
	int (*map_pll)(struct mtk_md1 *md);
	void (*unmap_pll)(struct mtk_md1 *md);
};

struct mtk_md1_mmio {
	u32 base;
	u32 size;
	void __iomem *va;
};

struct mtk_md1_mpu_request {
	u32 region;
	u32 range_reg;
	u32 attr_reg;
	u32 attr;
	u32 packed_range;
	u64 start;
	u64 end;
};

struct mtk_md1_mpu_outcome {
	bool accepted;
	bool actual_valid;
	u32 actual;
};

struct mtk_md1_mpu_undo {
	struct mtk_md1_mpu_request request;
	u32 old_range;
	u32 old_attr;
	bool valid;
	bool programmed;
};

struct mtk_md1_stage_plan {
	u32 remap[4];
	u32 emi_offset;
	struct mtk_md1_mpu_request shared;
	struct mtk_md1_mpu_request first;
};

struct mtk_md1 {
	struct device *dev;
	struct regmap *infracfg;
	struct regmap *spm;
	struct regmap *apmixed;
	const struct mtk_md1_ops *ops;
	struct mtk_md1_mmio mmio[6];
	struct mtk_md1_stage_plan plan;
	struct {
		u32 addr;
		u32 value;
	} undo[MTK_MD1_MAX_UNDO];
	unsigned int undo_count;
	struct mtk_md1_mpu_undo mpu_undo[2];
	bool rolling_back;
	bool readback;
	int operation_error;
	int rollback_error;
	int power_off_error;
	struct regulator_bulk_data rails[3];
	struct reserved_mem *image_mem;
	struct reserved_mem *shared_mem;
	struct mtk_md1_image_info image;
	bool image_valid;
	unsigned int rails_enabled;
	struct mutex power_lock;
};

static bool mtk_md1_power_cycle;
module_param_named(power_cycle, mtk_md1_power_cycle, bool, 0444);
MODULE_PARM_DESC(power_cycle,
	"at probe, power-cycle rails and MD1 MTCMOS once, then leave MD1 off; no modem execution");

static bool mtk_md1_remap_image;
module_param_named(remap_image, mtk_md1_remap_image, bool, 0444);
MODULE_PARM_DESC(remap_image,
	"with power_cycle, replay and read back MD1 bank-0 remap, then restore it");

static bool mtk_md1_remap_shared;
module_param_named(remap_shared, mtk_md1_remap_shared, bool, 0444);
MODULE_PARM_DESC(remap_shared,
	"with power_cycle, replay and read back MD1 bank-4 remap, then restore it");

static bool mtk_md1_emi_shared;
module_param_named(emi_shared, mtk_md1_emi_shared, bool, 0444);
MODULE_PARM_DESC(emi_shared,
	"with power_cycle, set/read back secure EMI MPU region 7, then restore it");

static bool mtk_md1_emi_first_stage;
module_param_named(emi_first_stage, mtk_md1_emi_first_stage, bool, 0444);
MODULE_PARM_DESC(emi_first_stage,
	"with power_cycle, set/read back first-stage secure EMI MPU region 13, then restore it; no HS1");

static bool mtk_md1_rf_clock_buffer;
module_param_named(rf_clock_buffer, mtk_md1_rf_clock_buffer, bool, 0444);
MODULE_PARM_DESC(rf_clock_buffer,
	"with power_cycle, replay RF-only SPM_MDBSI clock-buffer ownership, read back and restore; not the PMIC path");

static bool mtk_md1_pll;
module_param_named(pll, mtk_md1_pll, bool, 0444);
MODULE_PARM_DESC(pll,
	"with power_cycle, replay the bounded pre-HS1 MD1 PLL script with readback and rollback; no boot release");

static int mtk_md1_image_payload(const u8 *image, size_t image_size,
				 const u8 **payload, size_t *payload_size)
{
	const struct mtk_md1_img_header *hdr;
	u64 dsize;
	u32 hdr_size;

	*payload = image;
	*payload_size = image_size;
	if (image_size < sizeof(*hdr))
		return 0;

	hdr = (const struct mtk_md1_img_header *)image;
	if (le32_to_cpu(hdr->magic) != MTK_MD1_IMG_MAGIC)
		return 0;

	/* vendor check_if_bypass_header() requires both magic values. */
	if (le32_to_cpu(hdr->ext_magic) != MTK_MD1_IMG_EXT_MAGIC)
		return 0;

	hdr_size = le32_to_cpu(hdr->hdr_size);
	dsize = le32_to_cpu(hdr->dsize) |
		((u64)le32_to_cpu(hdr->dsize_extend) << 32);
	if (hdr_size < sizeof(*hdr) || hdr_size > image_size ||
	    dsize > image_size - hdr_size)
		return -EINVAL;

	*payload = image + hdr_size;
	*payload_size = dsize;
	return 0;
}

static int mtk_md1_parse_check_header(const u8 *payload, size_t payload_size,
				      struct mtk_md1_image_info *info)
{
	struct mtk_md1_check_header hdr;
	u32 header_size;
	u32 mem_pos = 0;
	unsigned int i;

	memset(info, 0, sizeof(*info));
	if (payload_size < sizeof(hdr) + sizeof(header_size))
		return -EINVAL;

	header_size = get_unaligned_le32(payload + payload_size -
					 sizeof(header_size));
	if (header_size != sizeof(hdr))
		return -EOPNOTSUPP;

	memcpy(&hdr, payload + payload_size - sizeof(hdr), sizeof(hdr));
	if (memcmp(hdr.magic, MTK_MD1_CHECK_MAGIC,
		   strlen(MTK_MD1_CHECK_MAGIC)) ||
	    le32_to_cpu(hdr.size) != sizeof(hdr) ||
	    le32_to_cpu(hdr.header_verno) != MTK_MD1_CHECK_VERSION ||
	    le32_to_cpu(hdr.region_num) != MTK_MD1_REGION_COUNT ||
	    hdr.bind_sys_id != 1)
		return -EINVAL;

	info->mem_size = le32_to_cpu(hdr.mem_size);
	info->image_size = le32_to_cpu(hdr.md_img_size);
	info->version = le32_to_cpu(hdr.header_verno);
	if (!info->mem_size || !info->image_size ||
	    info->image_size > payload_size - sizeof(hdr))
		return -EINVAL;

	/* v4+ MPU regions must tile the declared MD reservation exactly. */
	for (i = 0; i < MTK_MD1_REGION_COUNT; i++) {
		u32 offset = le32_to_cpu(hdr.region[i].offset);
		u32 size = le32_to_cpu(hdr.region[i].size);

		if (offset != mem_pos || !size || size > info->mem_size - mem_pos)
			return -EINVAL;
		info->region[i].offset = offset;
		info->region[i].size = size;
		mem_pos += size;
	}

	return mem_pos == info->mem_size ? 0 : -EINVAL;
}

static int mtk_md1_read_image(struct mtk_md1 *md, const char *name)
{
	const struct firmware *fw;
	const u8 *payload;
	size_t payload_size;
	int ret;

	ret = request_firmware(&fw, name, md->dev);
	if (ret)
		return dev_err_probe(md->dev, ret, "cannot read %s\n", name);

	ret = mtk_md1_image_payload(fw->data, fw->size, &payload, &payload_size);
	if (!ret)
		ret = mtk_md1_parse_check_header(payload, payload_size, &md->image);
	release_firmware(fw);
	if (ret)
		return dev_err_probe(md->dev, ret,
				     "invalid MD1 image/check header in %s\n", name);

	md->image_valid = true;
	dev_info(md->dev, "MD1 image v%u: memory %#x, raw image %#x\n",
		 md->image.version, md->image.mem_size, md->image.image_size);
	return 0;
}

static int mtk_md1_parse_reservations(struct mtk_md1 *md)
{
	static const char * const names[] = { "modem", "shared" };
	struct reserved_mem **regions[] = { &md->image_mem, &md->shared_mem };
	struct device_node *np = md->dev->of_node;
	int count;
	unsigned int i;

	count = of_count_phandle_with_args(np, "memory-region", NULL);
	if (count < 0)
		count = 0;
	if (count != 0 && count != 2)
		return dev_err_probe(md->dev, -EINVAL,
				     "memory-region must name modem and shared reservations\n");

	for (i = 0; i < count; i++) {
		struct device_node *mem_np;

		mem_np = of_parse_phandle(np, "memory-region", i);
		if (!mem_np)
			return -EINVAL;
		*regions[i] = of_reserved_mem_lookup(mem_np);
		of_node_put(mem_np);
		if (!*regions[i])
			return dev_err_probe(md->dev, -EINVAL,
					     "%s memory region is unavailable\n", names[i]);
		if (!(*regions[i])->size)
			return dev_err_probe(md->dev, -EINVAL,
					     "%s memory region is empty\n", names[i]);

		dev_info(md->dev, "%s reservation: base %pa, size %pa\n",
			 names[i], &(*regions[i])->base, &(*regions[i])->size);
	}

	return 0;
}

static int mtk_md1_validate_transport(struct mtk_md1 *md)
{
	struct device *dev = md->dev;
	struct platform_device *pdev = to_platform_device(dev);
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mtk_md1_window_names); i++) {
		struct resource *res;

		/* Do not map: the neighboring vendor windows overlap. */
		res = platform_get_resource_byname(pdev, IORESOURCE_MEM,
						   mtk_md1_window_names[i]);
		if (!res)
			return dev_err_probe(dev, -EINVAL, "missing %s window\n",
					     mtk_md1_window_names[i]);
		dev_dbg(dev, "%s: %pR (unmapped)\n", mtk_md1_window_names[i], res);
	}

	for (i = 0; i < ARRAY_SIZE(mtk_md1_irq_names); i++) {
		int irq = platform_get_irq_byname(pdev, mtk_md1_irq_names[i]);

		if (irq < 0)
			return dev_err_probe(dev, irq, "missing %s interrupt\n",
					     mtk_md1_irq_names[i]);
	}

	for (i = 0; i < ARRAY_SIZE(mtk_md1_clock_names); i++) {
		struct clk *clk = devm_clk_get(dev, mtk_md1_clock_names[i]);

		/* Resource acquisition only; no clock is prepared or enabled. */
		if (IS_ERR(clk))
			return dev_err_probe(dev, PTR_ERR(clk), "missing %s clock\n",
					     mtk_md1_clock_names[i]);
	}

	return 0;
}

static int mtk_md1_wait_power(struct mtk_md1 *md, bool on)
{
	u32 status = 0, status2 = 0;
	unsigned int i;
	int ret;

	for (i = 0; i < MTK_MD1_POLL_COUNT; i++) {
		ret = regmap_read(md->spm, MTK_MD1_PWR_STATUS, &status);
		if (ret)
			return ret;
		ret = regmap_read(md->spm, MTK_MD1_PWR_STATUS_2ND, &status2);
		if (ret)
			return ret;
		if ((!!(status & MTK_MD1_PWR_STA_MASK) == on) &&
		    (!!(status2 & MTK_MD1_PWR_STA_MASK) == on))
			return 0;
		usleep_range(MTK_MD1_POLL_US, MTK_MD1_POLL_US + 1000);
	}

	dev_err(md->dev, "MTCMOS %s timeout: status %#x/%#x\n",
		on ? "on" : "off", status, status2);
	return -ETIMEDOUT;
}

static int mtk_md1_wait_protect(struct mtk_md1 *md, bool on)
{
	u32 status = 0;
	unsigned int i;
	int ret;

	for (i = 0; i < MTK_MD1_POLL_COUNT; i++) {
		ret = regmap_read(md->infracfg, MTK_MD1_TOPAXI_PROTECTSTA1,
				  &status);
		if (ret)
			return ret;
		if ((status & MTK_MD1_PROT_MASK) ==
		    (on ? MTK_MD1_PROT_MASK : 0))
			return 0;
		usleep_range(MTK_MD1_POLL_US, MTK_MD1_POLL_US + 1000);
	}

	dev_err(md->dev, "bus-protect %s timeout: status %#x\n",
		on ? "on" : "off", status);
	return -ETIMEDOUT;
}

static int mtk_md1_check_initial_off(struct mtk_md1 *md)
{
	u32 status, status2;
	unsigned int i;
	int ret;

	ret = regmap_read(md->spm, MTK_MD1_PWR_STATUS, &status);
	if (ret)
		return ret;
	ret = regmap_read(md->spm, MTK_MD1_PWR_STATUS_2ND, &status2);
	if (ret)
		return ret;
	if ((status | status2) & MTK_MD1_PWR_STA_MASK)
		return dev_err_probe(md->dev, -EBUSY,
				     "MD1 is already powered; refusing ownership\n");

	for (i = 0; i < ARRAY_SIZE(md->rails); i++) {
		ret = regulator_is_enabled(md->rails[i].consumer);
		if (ret < 0)
			return ret;
		if (ret)
			return dev_err_probe(md->dev, -EBUSY,
					     "%s is already enabled; refusing ownership\n",
					     md->rails[i].supply);
	}

	ret = regmap_read(md->infracfg, MTK_MD1_SRCCLKENA_TRAP, &status);
	if (ret)
		return ret;
	dev_info(md->dev, "0x10001f0c read-only value %#x; ambiguous SRCCLKENA/wake register not written\n",
		 status);
	return 0;
}

static int mtk_md1_rails_on(struct mtk_md1 *md)
{
	static const char * const rail_order[] = {
		"VSRAM_MD", "VMD1", "VMODEM",
	};
	int voltage;
	unsigned int i;
	int ret;

	/* vendor eccci/mt6797/cldma_platform.c:555-577: rail enable order. */
	for (i = 0; i < ARRAY_SIZE(md->rails); i++) {
		ret = regulator_enable(md->rails[i].consumer);
		if (ret) {
			dev_err(md->dev, "enable %s failed: %d\n", rail_order[i], ret);
			return ret;
		}
		md->rails_enabled |= BIT(i);
	}

	/*
	 * Real MT6351 reads, not cached ownership: enable is CON2 bit 0 and
	 * voltage is the active VOSEL register in the mainline regulator
	 * driver. Do not impose the disputed vendor 0x50/"1.0 V" setting.
	 */
	ret = regulator_is_enabled(md->rails[0].consumer);
	if (ret != 1)
		return ret < 0 ? ret : -EIO;
	voltage = regulator_get_voltage(md->rails[0].consumer);
	if (voltage < 0)
		return voltage;
	dev_info(md->dev, "VSRAM_MD readback: enabled, %d uV\n", voltage);

	/* vendor cldma_platform.c:571. No VSLEEP/VOSEL_CTRL writes here. */
	udelay(300);
	return 0;
}

static int mtk_md1_mtcmos_on(struct mtk_md1 *md)
{
	int ret;

#define MTK_MD1_ON_CALL(call, what) \
	do { \
		ret = (call); \
		if (ret) { \
			dev_err(md->dev, "%s failed: %d\n", what, ret); \
			return ret; \
		} \
	} while (0)

	/* vendor clk-mt6797-pg.c:477-566, keeping RST_B last. */
	MTK_MD1_ON_CALL(regmap_write(md->spm, MTK_MD1_POWERON_CONFIG_EN,
				     MTK_MD1_POWERON_CONFIG_VALUE),
			"SPM register-control enable");
	MTK_MD1_ON_CALL(regmap_update_bits(md->spm, MTK_MD1_EXT_BUCK_ISO,
					   MTK_MD1_EXT_BUCK_ISO_BIT, 0),
			"clear external-buck isolation");
	MTK_MD1_ON_CALL(regmap_update_bits(md->spm, MTK_MD1_PWR_CON,
					   MTK_MD1_PWR_ON, MTK_MD1_PWR_ON),
			"set PWR_ON");
	MTK_MD1_ON_CALL(regmap_update_bits(md->spm, MTK_MD1_PWR_CON,
					   MTK_MD1_PWR_ON_2ND, MTK_MD1_PWR_ON_2ND),
			"set PWR_ON_2ND");
	MTK_MD1_ON_CALL(mtk_md1_wait_power(md, true), "power-on acknowledgement");
	MTK_MD1_ON_CALL(regmap_update_bits(md->spm, MTK_MD1_PWR_CON,
					   MTK_MD1_PWR_CLK_DIS, 0),
			"clear clock disable");
	MTK_MD1_ON_CALL(regmap_update_bits(md->spm, MTK_MD1_PWR_CON,
					   MTK_MD1_PWR_ISO, 0),
			"clear power isolation");
	MTK_MD1_ON_CALL(regmap_update_bits(md->spm, MTK_MD1_PWR_CON,
					   MTK_MD1_SRAM_PDN, 0),
			"enable SRAM");
	MTK_MD1_ON_CALL(regmap_update_bits(md->infracfg,
					   MTK_MD1_TOPAXI_PROTECTEN,
					   MTK_MD1_PROT_MASK, 0),
			"release bus protection");
	MTK_MD1_ON_CALL(mtk_md1_wait_protect(md, false),
			"bus-protection release acknowledgement");
	MTK_MD1_ON_CALL(regmap_update_bits(md->spm, MTK_MD1_PWR_CON,
					   MTK_MD1_PWR_RST_B, MTK_MD1_PWR_RST_B),
			"release MTCMOS reset");

#undef MTK_MD1_ON_CALL

	/* Stage C is a separate, explicitly gated caller. No 0xf0c mutation. */
	return 0;
}

static void mtk_md1_off_error(struct mtk_md1 *md, int *error, int ret,
			      const char *what)
{
	if (!ret)
		return;
	dev_err(md->dev, "%s failed during power-off: %d\n", what, ret);
	if (!*error)
		*error = ret;
}

static int mtk_md1_power_off(struct mtk_md1 *md)
{
	unsigned int i;
	int error = 0;
	int ret;

#define MTK_MD1_OFF_CALL(call, what) \
	do { \
		ret = (call); \
		mtk_md1_off_error(md, &error, ret, what); \
	} while (0)

	/* vendor clk-mt6797-pg.c:481-524. Every rollback step is attempted. */
	MTK_MD1_OFF_CALL(regmap_write(md->spm, MTK_MD1_POWERON_CONFIG_EN,
				      MTK_MD1_POWERON_CONFIG_VALUE),
			 "SPM register-control enable");
	MTK_MD1_OFF_CALL(regmap_update_bits(md->infracfg,
					    MTK_MD1_TOPAXI_PROTECTEN,
					    MTK_MD1_PROT_MASK, MTK_MD1_PROT_MASK),
			 "set bus protection");
	MTK_MD1_OFF_CALL(mtk_md1_wait_protect(md, true),
			 "bus-protection acknowledgement");
	MTK_MD1_OFF_CALL(regmap_update_bits(md->spm, MTK_MD1_PWR_CON,
					    MTK_MD1_SRAM_PDN, MTK_MD1_SRAM_PDN),
			 "power down SRAM");
	MTK_MD1_OFF_CALL(regmap_update_bits(md->spm, MTK_MD1_PWR_CON,
					    MTK_MD1_PWR_ISO, MTK_MD1_PWR_ISO),
			 "set power isolation");
	MTK_MD1_OFF_CALL(regmap_update_bits(md->spm, MTK_MD1_PWR_CON,
					    MTK_MD1_PWR_CLK_DIS, MTK_MD1_PWR_CLK_DIS),
			 "set clock disable");
	MTK_MD1_OFF_CALL(regmap_update_bits(md->spm, MTK_MD1_PWR_CON,
					    MTK_MD1_PWR_RST_B, 0),
			 "assert MTCMOS reset");
	MTK_MD1_OFF_CALL(regmap_update_bits(md->spm, MTK_MD1_PWR_CON,
					    MTK_MD1_PWR_ON, 0),
			 "clear PWR_ON");
	MTK_MD1_OFF_CALL(regmap_update_bits(md->spm, MTK_MD1_PWR_CON,
					    MTK_MD1_PWR_ON_2ND, 0),
			 "clear PWR_ON_2ND");
	MTK_MD1_OFF_CALL(mtk_md1_wait_power(md, false),
			 "power-off acknowledgement");
	MTK_MD1_OFF_CALL(regmap_update_bits(md->spm, MTK_MD1_EXT_BUCK_ISO,
					    MTK_MD1_EXT_BUCK_ISO_BIT,
					    MTK_MD1_EXT_BUCK_ISO_BIT),
			 "set external-buck isolation");

	/*
	 * vendor cldma_platform.c:542-553: reverse rail order. Do not use
	 * regulator_bulk_disable(), which re-enables later rails on error.
	 */
	for (i = ARRAY_SIZE(md->rails); i-- > 0;) {
		if (!(md->rails_enabled & BIT(i)))
			continue;
		ret = regulator_disable(md->rails[i].consumer);
		mtk_md1_off_error(md, &error, ret, md->rails[i].supply);
		if (!ret)
			md->rails_enabled &= ~BIT(i);
	}

	/* Read all three enable registers after rollback, including VSRAM_MD. */
	ret = regulator_is_enabled(md->rails[2].consumer);
	if (ret != 0)
		mtk_md1_off_error(md, &error, ret < 0 ? ret : -EIO,
				  "verify VMODEM disabled");
	ret = regulator_is_enabled(md->rails[1].consumer);
	if (ret != 0)
		mtk_md1_off_error(md, &error, ret < 0 ? ret : -EIO,
				  "verify VMD1 disabled");
	ret = regulator_is_enabled(md->rails[0].consumer);
	if (ret != 0)
		mtk_md1_off_error(md, &error, ret < 0 ? ret : -EIO,
				  "verify VSRAM_MD disabled");

#undef MTK_MD1_OFF_CALL

	return error;
}

static int mtk_md1_hw_read32(struct mtk_md1 *md, u32 addr, u32 *value)
{
	unsigned int i;

	if (addr >= MTK_MD1_INFRA_BASE && addr <= MTK_MD1_INFRA_BASE + 0xffc)
		return regmap_read(md->infracfg, addr - MTK_MD1_INFRA_BASE,
				   value);
	if (addr >= MTK_MD1_SPM_BASE && addr <= MTK_MD1_SPM_BASE + 0xffc)
		return regmap_read(md->spm, addr - MTK_MD1_SPM_BASE, value);
	if (addr >= MTK_MD1_APMIXED_BASE &&
	    addr <= MTK_MD1_APMIXED_BASE + 0xffc) {
		if (!md->apmixed)
			return -ENODEV;
		return regmap_read(md->apmixed, addr - MTK_MD1_APMIXED_BASE,
				   value);
	}

	for (i = 0; i < ARRAY_SIZE(md->mmio); i++) {
		if (md->mmio[i].va && addr >= md->mmio[i].base &&
		    addr <= md->mmio[i].base + md->mmio[i].size - 4) {
			*value = readl(md->mmio[i].va + addr - md->mmio[i].base);
			return 0;
		}
	}
	return -ENODEV;
}

static int mtk_md1_hw_write32(struct mtk_md1 *md, u32 addr, u32 value)
{
	unsigned int i;

	if (addr >= MTK_MD1_INFRA_BASE && addr <= MTK_MD1_INFRA_BASE + 0xffc)
		return regmap_write(md->infracfg, addr - MTK_MD1_INFRA_BASE,
				    value);
	if (addr >= MTK_MD1_SPM_BASE && addr <= MTK_MD1_SPM_BASE + 0xffc)
		return regmap_write(md->spm, addr - MTK_MD1_SPM_BASE, value);
	if (addr >= MTK_MD1_APMIXED_BASE &&
	    addr <= MTK_MD1_APMIXED_BASE + 0xffc) {
		if (!md->apmixed)
			return -ENODEV;
		return regmap_write(md->apmixed, addr - MTK_MD1_APMIXED_BASE,
				    value);
	}

	for (i = 0; i < ARRAY_SIZE(md->mmio); i++) {
		if (md->mmio[i].va && addr >= md->mmio[i].base &&
		    addr <= md->mmio[i].base + md->mmio[i].size - 4) {
			writel(value, md->mmio[i].va + addr - md->mmio[i].base);
			return 0;
		}
	}
	return -ENODEV;
}

static void mtk_md1_unmap_pll(struct mtk_md1 *md)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(md->mmio); i++) {
		if (md->mmio[i].va)
			iounmap(md->mmio[i].va);
		md->mmio[i].va = NULL;
	}
}

static int mtk_md1_map_pll(struct mtk_md1 *md)
{
	static const struct {
		u32 base;
		u32 size;
	} windows[] = {
		{ MTK_MD1_CLKSW_BASE, MTK_MD1_CLKSW_LEN },
		{ MTK_MD1_GLOBAL_DCM_BASE, MTK_MD1_GLOBAL_DCM_LEN },
		{ MTK_MD1_PERI_MISC_BASE, MTK_MD1_PERI_MISC_LEN },
		{ MTK_MD1_L1A0_BASE, MTK_MD1_L1A0_LEN },
		{ MTK_MD1_TOP_PLL_BASE, MTK_MD1_TOP_PLL_LEN },
		{ MTK_MD1_SYS_CLK_BASE, MTK_MD1_SYS_CLK_LEN },
	};
	unsigned int i;

	BUILD_BUG_ON(ARRAY_SIZE(windows) != ARRAY_SIZE(md->mmio));
	for (i = 0; i < ARRAY_SIZE(windows); i++) {
		md->mmio[i].base = windows[i].base;
		md->mmio[i].size = windows[i].size;
		md->mmio[i].va = ioremap(windows[i].base, windows[i].size);
		if (!md->mmio[i].va) {
			mtk_md1_unmap_pll(md);
			return dev_err_probe(md->dev, -ENOMEM,
					     "cannot map PLL window %#x\n",
					     windows[i].base);
		}
	}
	return 0;
}

static void mtk_md1_hw_smc(struct mtk_md1 *md, u32 function, u64 arg0,
			   u64 arg1, u64 arg2, struct arm_smccc_res *res)
{
	arm_smccc_1_1_invoke(function, arg0, arg1, arg2, res);
}

static void mtk_md1_hw_udelay(struct mtk_md1 *md, unsigned int us)
{
	udelay(us);
}

static void mtk_md1_hw_wait(struct mtk_md1 *md, u32 addr, u32 mask, u32 value)
{
}

static const struct mtk_md1_ops mtk_md1_hw_ops = {
	.read32 = mtk_md1_hw_read32,
	.write32 = mtk_md1_hw_write32,
	.smc = mtk_md1_hw_smc,
	.udelay = mtk_md1_hw_udelay,
	.wait = mtk_md1_hw_wait,
	.rails_on = mtk_md1_rails_on,
	.mtcmos_on = mtk_md1_mtcmos_on,
	.power_off = mtk_md1_power_off,
	.map_pll = mtk_md1_map_pll,
	.unmap_pll = mtk_md1_unmap_pll,
};

static int mtk_md1_change32(struct mtk_md1 *md, u32 addr, u32 mask, u32 value)
{
	u32 old, new, readback;
	int ret;

	if (md->undo_count == MTK_MD1_MAX_UNDO)
		return -ENOSPC;
	ret = md->ops->read32(md, addr, &old);
	if (ret)
		return ret;
	new = (old & ~mask) | (value & mask);

	/* Record the inverse before the first possibly effect-bearing write. */
	md->undo[md->undo_count].addr = addr;
	md->undo[md->undo_count].value = old;
	md->undo_count++;
	ret = md->ops->write32(md, addr, new);
	if (ret)
		return ret;
	md->readback = true;
	ret = md->ops->read32(md, addr, &readback);
	md->readback = false;
	if (ret)
		return ret;
	return readback == new ? 0 : -EIO;
}

static void mtk_md1_log_mmio_restore(struct mtk_md1 *md, u32 addr, u32 old,
				     u32 actual, bool actual_valid, int error)
{
	if (!error || !md->dev)
		return;
	if (actual_valid)
		dev_err(md->dev,
			"MD1 MMIO restore failed: address=%#x old=%#x actual=%#x error=%d\n",
			addr, old, actual, error);
	else
		dev_err(md->dev,
			"MD1 MMIO restore failed: address=%#x old=%#x actual=unavailable error=%d\n",
			addr, old, error);
}

static int mtk_md1_rollback_mmio(struct mtk_md1 *md)
{
	int error = 0;
	int ret;

	md->rolling_back = true;
	while (md->undo_count) {
		u32 addr, value, readback = 0;
		bool actual_valid;
		int read_ret, write_ret;

		md->undo_count--;
		addr = md->undo[md->undo_count].addr;
		value = md->undo[md->undo_count].value;
		write_ret = md->ops->write32(md, addr, value);
		read_ret = md->ops->read32(md, addr, &readback);
		actual_valid = !read_ret;
		ret = write_ret ? write_ret : read_ret;
		if (!ret && readback != value)
			ret = -EIO;
		mtk_md1_log_mmio_restore(md, addr, value, readback,
					 actual_valid, ret);
		if (ret && !error)
			error = ret;
	}
	md->rolling_back = false;
	return error;
}

static int mtk_md1_wait32(struct mtk_md1 *md, u32 addr, u32 mask, u32 value)
{
	u32 readback = 0;
	unsigned int i;
	int ret = 0;

	md->ops->wait(md, addr, mask, value);
	for (i = 0; i < MTK_MD1_PLL_POLL_COUNT; i++) {
		ret = md->ops->read32(md, addr, &readback);
		if (ret)
			return ret;
		if ((readback & mask) == (value & mask))
			return 0;
		md->ops->udelay(md, MTK_MD1_PLL_POLL_US);
	}
	return ret ? ret : -ETIMEDOUT;
}

static int mtk_md1_smc_read32(struct mtk_md1 *md, u32 offset, u32 *value)
{
	struct arm_smccc_res res = { };

	md->ops->smc(md, MTK_SIP_KERNEL_EMIMPU_READ, offset, 0, 0, &res);
	if (res.a0 > U32_MAX)
		return -EIO;
	*value = res.a0;
	return 0;
}

static int mtk_md1_mpu_set(struct mtk_md1 *md,
			   const struct mtk_md1_mpu_request *request,
			   struct mtk_md1_mpu_outcome *outcome)
{
	u32 policy = request->attr | (request->region << 27);
	struct arm_smccc_res res = { };
	u32 readback = 0;
	int ret;

	outcome->accepted = false;
	outcome->actual_valid = false;
	outcome->actual = 0;
	md->ops->smc(md, MTK_SIP_KERNEL_EMIMPU_SET, request->start,
		     request->end, policy, &res);
	ret = (s32)res.a0;
	if (ret) {
		outcome->actual = res.a0;
		outcome->actual_valid = true;
		return ret;
	}
	outcome->accepted = true;

	ret = mtk_md1_smc_read32(md, request->range_reg, &readback);
	if (ret)
		return ret;
	outcome->actual = readback;
	outcome->actual_valid = true;
	if (readback != request->packed_range)
		return -EIO;
	outcome->actual_valid = false;
	ret = mtk_md1_smc_read32(md, request->attr_reg, &readback);
	if (ret)
		return ret;
	outcome->actual = readback;
	outcome->actual_valid = true;
	return readback == request->attr ? 0 : -EIO;
}

static int mtk_md1_mpu_program(struct mtk_md1 *md, unsigned int index)
{
	struct mtk_md1_mpu_undo *undo = &md->mpu_undo[index];
	struct mtk_md1_mpu_outcome outcome;
	int ret;

	ret = mtk_md1_smc_read32(md, undo->request.range_reg,
				 &undo->old_range);
	if (ret)
		return ret;
	ret = mtk_md1_smc_read32(md, undo->request.attr_reg, &undo->old_attr);
	if (ret)
		return ret;
	if (undo->old_attr & ~MTK_MD1_MPU_ATTR_MASK)
		return -EIO;
	undo->valid = true;
	ret = mtk_md1_mpu_set(md, &undo->request, &outcome);
	if (outcome.accepted)
		undo->programmed = true;
	return ret;
}

static int mtk_md1_mpu_request(struct mtk_md1 *md,
			       struct mtk_md1_mpu_request *request,
			       u32 region, u32 range_reg, u32 attr_reg,
			       phys_addr_t start, phys_addr_t end, u32 attr);

static int mtk_md1_mpu_restore(struct mtk_md1 *md, unsigned int index)
{
	struct mtk_md1_mpu_undo *undo = &md->mpu_undo[index];
	struct mtk_md1_mpu_outcome outcome = { };
	struct mtk_md1_mpu_request old;
	int ret;

	if (!undo->valid || !undo->programmed)
		return 0;
	old = undo->request;
	old.attr = undo->old_attr;
	old.packed_range = undo->old_range;
	if (!undo->old_range) {
		old.start = 0;
		old.end = 0;
		old.attr = undo->old_attr;
		old.packed_range = 0;
	} else {
		u64 start = (u64)(undo->old_range >> 16) << 16;
		u64 end = ((u64)(undo->old_range & 0xffff) << 16) +
			  MTK_MD1_MPU_ALIGN - 1;

		if (end < start ||
		    start > (u64)U32_MAX - md->plan.emi_offset ||
		    end > (u64)U32_MAX - md->plan.emi_offset) {
			ret = -ERANGE;
			goto log;
		}
		ret = mtk_md1_mpu_request(md, &old, undo->request.region,
					  undo->request.range_reg,
					  undo->request.attr_reg,
					  start + md->plan.emi_offset,
					  end + md->plan.emi_offset,
					  undo->old_attr);
		if (ret)
			goto log;
		if (old.packed_range != undo->old_range) {
			ret = -ERANGE;
			goto log;
		}
	}
	ret = mtk_md1_mpu_set(md, &old, &outcome);
log:
	if (ret && md->dev && outcome.actual_valid)
		dev_err(md->dev,
			"MD1 MPU restore failed: region=%u old=%#llx-%#llx attr=%#x packed=%#x actual=%#x error=%d\n",
			undo->request.region,
			(unsigned long long)old.start,
			(unsigned long long)old.end, old.attr,
			old.packed_range, outcome.actual, ret);
	else if (ret && md->dev)
		dev_err(md->dev,
			"MD1 MPU restore failed: region=%u old=%#llx-%#llx attr=%#x packed=%#x actual=unavailable error=%d\n",
			undo->request.region,
			(unsigned long long)old.start,
			(unsigned long long)old.end, old.attr,
			old.packed_range, ret);
	if (!ret && outcome.accepted) {
		undo->programmed = false;
		undo->valid = false;
	}
	return ret;
}

static int mtk_md1_translate_address(struct mtk_md1 *md, phys_addr_t phys,
				     u32 *translated)
{
	u32 selector;
	int ret;

	ret = md->ops->read32(md, MTK_MD1_INFRA_BASE + MTK_MD1_INFRA_LPAE,
			      &selector);
	if (ret)
		return ret;
	if (phys > U32_MAX)
		return -ERANGE;
	if (selector & MTK_MD1_DDR_4GB_SUPPORT) {
		*translated = phys;
		return 0;
	}
	if (phys < MTK_MD1_DRAM_OFFSET)
		return -ERANGE;
	*translated = phys - MTK_MD1_DRAM_OFFSET;
	return 0;
}

static int mtk_md1_pack_remap(u32 base, u32 pair[2])
{
	unsigned int i;

	if (!IS_ALIGNED(base, MTK_MD1_REMAP_BANK_SIZE) ||
	    (u64)base + 8 * MTK_MD1_REMAP_BANK_SIZE > (u64)U32_MAX + 1)
		return -ERANGE;
	pair[0] = 0;
	pair[1] = 0;
	for (i = 0; i < 8; i++) {
		unsigned int shift = (i % 4) * 8;
		u32 bank = base + i * MTK_MD1_REMAP_BANK_SIZE;
		u32 encoded = ((bank >> (24 - shift)) & (0xffU << shift)) |
			      BIT(shift);

		pair[i / 4] |= encoded;
	}
	return 0;
}

static int mtk_md1_mpu_request(struct mtk_md1 *md,
			       struct mtk_md1_mpu_request *request,
			       u32 region, u32 range_reg, u32 attr_reg,
			       phys_addr_t start, phys_addr_t end, u32 attr)
{
	phys_addr_t normalized_start, normalized_end;

	if (!IS_ALIGNED(start, MTK_MD1_MPU_ALIGN) || end < start ||
	    !IS_ALIGNED(end + 1, MTK_MD1_MPU_ALIGN) ||
	    start < md->plan.emi_offset || end > U32_MAX)
		return -ERANGE;
	normalized_start = start - md->plan.emi_offset;
	normalized_end = end - md->plan.emi_offset;
	request->region = region;
	request->range_reg = range_reg;
	request->attr_reg = attr_reg;
	request->attr = attr;
	request->start = start;
	request->end = end;
	request->packed_range = ((u32)(normalized_start >> 16) << 16) |
				 (u32)(normalized_end >> 16);
	return 0;
}

static int mtk_md1_build_plan(struct mtk_md1 *md)
{
	phys_addr_t bank4;
	u32 translated;
	u32 selector;
	int ret;

	if (!md->image_mem || !md->shared_mem || !md->image_valid)
		return -EINVAL;
	ret = md->ops->read32(md, MTK_MD1_INFRA_BASE + MTK_MD1_INFRA_LPAE,
			      &selector);
	if (ret)
		return ret;
	md->plan.emi_offset = selector & MTK_MD1_DDR_4GB_SUPPORT ?
			      0 : MTK_MD1_DRAM_OFFSET;

	if (mtk_md1_remap_image) {
		if (md->image.mem_size > 8 * MTK_MD1_REMAP_BANK_SIZE)
			return -ERANGE;
		ret = mtk_md1_translate_address(md, md->image_mem->base,
						&translated);
		if (ret)
			return ret;
		ret = mtk_md1_pack_remap(translated, &md->plan.remap[0]);
		if (ret)
			return ret;
	}
	if (mtk_md1_remap_shared) {
		bank4 = round_down(md->shared_mem->base,
				   MTK_MD1_REMAP_BANK_SIZE);
		ret = mtk_md1_translate_address(md, bank4, &translated);
		if (ret)
			return ret;
		ret = mtk_md1_pack_remap(translated, &md->plan.remap[2]);
		if (ret)
			return ret;
		if (md->shared_mem->base < bank4 ||
		    md->shared_mem->size >
		    bank4 + 8 * MTK_MD1_REMAP_BANK_SIZE - md->shared_mem->base)
			return -ERANGE;
	}
	if (mtk_md1_emi_shared) {
		if (!md->shared_mem->size ||
		    !IS_ALIGNED(md->shared_mem->base, MTK_MD1_MPU_ALIGN) ||
		    !IS_ALIGNED(md->shared_mem->size, MTK_MD1_MPU_ALIGN) ||
		    md->shared_mem->base + md->shared_mem->size - 1 < md->shared_mem->base)
			return -ERANGE;
		ret = mtk_md1_mpu_request(md, &md->plan.shared,
					  MTK_MD1_MPU_SHARED_ID,
					  MTK_MD1_MPU_SHARED_RANGE,
					  MTK_MD1_MPU_SHARED_ATTR,
					  md->shared_mem->base,
					  md->shared_mem->base + md->shared_mem->size - 1,
					  MTK_MD1_MPU_SHARED_PERMISSION);
		if (ret)
			return ret;
	}
	if (mtk_md1_emi_first_stage) {
		phys_addr_t start = md->image_mem->base +
				    md->image.region[2].offset;
		phys_addr_t size = md->image.region[2].size;

		if (!IS_ALIGNED(start, MTK_MD1_MPU_ALIGN) ||
		    !IS_ALIGNED(size, MTK_MD1_MPU_ALIGN))
			return -ERANGE;
		ret = mtk_md1_mpu_request(md, &md->plan.first,
					  MTK_MD1_MPU_FIRST_ID,
					  MTK_MD1_MPU_FIRST_RANGE,
					  MTK_MD1_MPU_FIRST_ATTR,
					  start, start + size - 1,
					  MTK_MD1_MPU_FIRST_PERMISSION);
		if (ret)
			return ret;
	}
	return 0;
}

static int mtk_md1_apply_remap(struct mtk_md1 *md)
{
	static const u32 offsets[] = {
		MTK_MD1_BANK0_MAP0, MTK_MD1_BANK0_MAP1,
		MTK_MD1_BANK4_MAP0, MTK_MD1_BANK4_MAP1,
	};
	const bool enabled[] = {
		mtk_md1_remap_image, mtk_md1_remap_image,
		mtk_md1_remap_shared, mtk_md1_remap_shared,
	};
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(offsets); i++) {
		if (!enabled[i])
			continue;
		ret = mtk_md1_change32(md, MTK_MD1_INFRA_BASE + offsets[i],
				       U32_MAX, md->plan.remap[i]);
		if (ret)
			return ret;
	}
	return 0;
}

static int mtk_md1_enable_rf_clock_buffer(struct mtk_md1 *md)
{
	int ret;

	ret = mtk_md1_change32(md, MTK_MD1_SPM_BASE + MTK_MD1_MDBSI_CON,
			       MTK_MD1_RF_CLK_BUF_MASK,
			       MTK_MD1_RF_CLK_BUF_MODEM_ON);
	if (ret)
		return ret;
	md->ops->udelay(md, MTK_MD1_CLK_BUF_DELAY_US);
	return 0;
}

static int mtk_md1_pll_init(struct mtk_md1 *md)
{
	int ret;

#define MTK_MD1_PLL_WRITE(base, offset, value) \
	do { \
		ret = mtk_md1_change32(md, (base) + (offset), U32_MAX, (value)); \
		if (ret) \
			return ret; \
	} while (0)
#define MTK_MD1_PLL_RMW(base, offset, mask, value) \
	do { \
		ret = mtk_md1_change32(md, (base) + (offset), (mask), (value)); \
		if (ret) \
			return ret; \
	} while (0)
#define MTK_MD1_PLL_WAIT(base, offset, mask, value) \
	do { \
		ret = mtk_md1_wait32(md, (base) + (offset), (mask), (value)); \
		if (ret) \
			return ret; \
	} while (0)

	/* vendor cldma_platform.c:588-789, with every wait bounded. */
	MTK_MD1_PLL_WRITE(MTK_MD1_APMIXED_BASE, MTK_MD1_MDPLL1_CON0, 0x2ee8);
	MTK_MD1_PLL_RMW(MTK_MD1_CLKSW_BASE, 0x20, BIT(26), BIT(26));
	MTK_MD1_PLL_RMW(MTK_MD1_TOP_PLL_BASE, 0x10, BIT(16), BIT(16));
	MTK_MD1_PLL_RMW(MTK_MD1_TOP_PLL_BASE, 0x14, BIT(16), BIT(16));
	MTK_MD1_PLL_RMW(MTK_MD1_APMIXED_BASE, MTK_MD1_MDPLL1_CON0, BIT(0), BIT(0));
	MTK_MD1_PLL_RMW(MTK_MD1_APMIXED_BASE, MTK_MD1_AP_PLL_CON0, BIT(1), BIT(1));
	md->ops->udelay(md, MTK_MD1_PLL_START_US);
	MTK_MD1_PLL_RMW(MTK_MD1_APMIXED_BASE, MTK_MD1_MDPLL1_CON0, BIT(0), 0);
	MTK_MD1_PLL_RMW(MTK_MD1_APMIXED_BASE, MTK_MD1_MDPLL1_CON0, BIT(7), 0);
	MTK_MD1_PLL_RMW(MTK_MD1_TOP_PLL_BASE, 0x10, BIT(16), 0);
	MTK_MD1_PLL_RMW(MTK_MD1_TOP_PLL_BASE, 0x14, BIT(16), 0);
	MTK_MD1_PLL_RMW(MTK_MD1_CLKSW_BASE, 0x20, BIT(26), 0);
	MTK_MD1_PLL_RMW(MTK_MD1_APMIXED_BASE, MTK_MD1_MDPLL1_CON0, BIT(9), 0);

	MTK_MD1_PLL_RMW(MTK_MD1_PERI_MISC_BASE, MTK_MD1_L1_PMS, 0x7, 0x7);
	MTK_MD1_PLL_RMW(MTK_MD1_SYS_CLK_BASE, MTK_MD1_PSMCU_AO_CLK_CTL,
			0x82, 0x82);
	MTK_MD1_PLL_RMW(MTK_MD1_L1A0_BASE, MTK_MD1_L1MCU_PWR_AWARE,
			BIT(16), BIT(16));
	MTK_MD1_PLL_RMW(MTK_MD1_L1A0_BASE, MTK_MD1_L1AO_PWR_AWARE,
			BIT(16), BIT(16));
	MTK_MD1_PLL_WRITE(MTK_MD1_L1A0_BASE, MTK_MD1_BUSL2DCM_CON3, 0x0000fde7);
	MTK_MD1_PLL_WRITE(MTK_MD1_L1A0_BASE, MTK_MD1_BUSL2DCM_CON3, 0x1000fde7);
	MTK_MD1_PLL_WRITE(MTK_MD1_L1A0_BASE, MTK_MD1_L1MCU_DCM_CON, 0x0001fde7);
	MTK_MD1_PLL_WRITE(MTK_MD1_L1A0_BASE, MTK_MD1_L1MCU_DCM_CON2, 0);
	MTK_MD1_PLL_WRITE(MTK_MD1_L1A0_BASE, MTK_MD1_L1MCU_DCM_CON2,
			  0x80000000);

	MTK_MD1_PLL_WAIT(MTK_MD1_CLKSW_BASE, MTK_MD1_R_PLL_STS, BIT(0), BIT(0));
	MTK_MD1_PLL_RMW(MTK_MD1_CLKSW_BASE, MTK_MD1_R_CLKSEL_CTL, BIT(1), BIT(1));
	MTK_MD1_PLL_WAIT(MTK_MD1_CLKSW_BASE, MTK_MD1_R_PLL_STS, BIT(1), BIT(1));
	MTK_MD1_PLL_RMW(MTK_MD1_CLKSW_BASE, MTK_MD1_R_CLKSEL_CTL, BIT(8), BIT(8));
	MTK_MD1_PLL_WRITE(MTK_MD1_CLKSW_BASE, MTK_MD1_R_FLEXCKGEN_SEL1,
			  0x30302020);
	MTK_MD1_PLL_WRITE(MTK_MD1_CLKSW_BASE, MTK_MD1_R_FLEXCKGEN_SEL2,
			  0x00002030);
	MTK_MD1_PLL_WAIT(MTK_MD1_CLKSW_BASE, MTK_MD1_R_PLL_STS, 0x90, 0x90);
	MTK_MD1_PLL_WAIT(MTK_MD1_CLKSW_BASE, MTK_MD1_R_FLEXCKGEN_STS0,
			 0x80800000, 0x80800000);
	MTK_MD1_PLL_WAIT(MTK_MD1_CLKSW_BASE, MTK_MD1_R_FLEXCKGEN_STS1,
			 0x80808080, 0x80808080);
	MTK_MD1_PLL_WAIT(MTK_MD1_CLKSW_BASE, MTK_MD1_R_FLEXCKGEN_STS2,
			 0x8080, 0x8080);
	MTK_MD1_PLL_RMW(MTK_MD1_CLKSW_BASE, MTK_MD1_R_CLKSEL_CTL,
			0x3fe00, 0x3fe00);
	MTK_MD1_PLL_WRITE(MTK_MD1_CLKSW_BASE, MTK_MD1_R_FLEXCKGEN_SEL0,
			  0x30203031);
	MTK_MD1_PLL_WRITE(MTK_MD1_GLOBAL_DCM_BASE, MTK_MD1_GLOBAL_DUMMY,
			  MTK_MD1_PLL_MAGIC);
	MTK_MD1_PLL_RMW(MTK_MD1_L1A0_BASE, MTK_MD1_DCM_PLLCK_SEL,
			BIT(7), BIT(7));
	MTK_MD1_PLL_WAIT(MTK_MD1_CLKSW_BASE, MTK_MD1_R_FLEXCKGEN_STS0,
			 BIT(7), BIT(7));
	MTK_MD1_PLL_RMW(MTK_MD1_CLKSW_BASE, MTK_MD1_R_CLKSEL_CTL, BIT(0), BIT(0));

#undef MTK_MD1_PLL_WAIT
#undef MTK_MD1_PLL_RMW
#undef MTK_MD1_PLL_WRITE
	return 0;
}

static int mtk_md1_stage_c(struct mtk_md1 *md)
{
	bool rails_attempted = false;
	bool pll_mapped = false;
	int ret, rollback_ret, next_ret, off_ret;

	md->undo_count = 0;
	md->rolling_back = false;
	md->operation_error = 0;
	md->rollback_error = 0;
	md->power_off_error = 0;
	memset(md->mpu_undo, 0, sizeof(md->mpu_undo));
	ret = mtk_md1_build_plan(md);
	if (ret) {
		md->operation_error = ret;
		return ret;
	}

	md->mpu_undo[0].request = md->plan.shared;
	md->mpu_undo[1].request = md->plan.first;
	ret = mtk_md1_apply_remap(md);
	if (ret)
		goto rollback;
	if (mtk_md1_emi_shared) {
		ret = mtk_md1_mpu_program(md, 0);
		if (ret)
			goto rollback;
	}

	rails_attempted = true;
	ret = md->ops->rails_on(md);
	if (ret)
		goto rollback;
	if (mtk_md1_rf_clock_buffer) {
		ret = mtk_md1_enable_rf_clock_buffer(md);
		if (ret)
			goto rollback;
	}
	ret = md->ops->mtcmos_on(md);
	if (ret)
		goto rollback;

	if (mtk_md1_pll) {
		ret = md->ops->map_pll(md);
		if (ret)
			goto rollback;
		pll_mapped = true;
		ret = mtk_md1_pll_init(md);
		if (ret)
			goto rollback;
	}
	if (mtk_md1_emi_first_stage) {
		ret = mtk_md1_mpu_program(md, 1);
		if (ret)
			goto rollback;
	}

rollback:
	rollback_ret = mtk_md1_mpu_restore(md, 1);
	next_ret = mtk_md1_rollback_mmio(md);
	if (!rollback_ret)
		rollback_ret = next_ret;
	next_ret = mtk_md1_mpu_restore(md, 0);
	if (!rollback_ret)
		rollback_ret = next_ret;
	md->operation_error = ret;
	md->rollback_error = rollback_ret;
	if (!ret)
		ret = rollback_ret;
	if (pll_mapped)
		md->ops->unmap_pll(md);
	if (rails_attempted) {
		off_ret = md->ops->power_off(md);
		md->power_off_error = off_ret;
		if (!ret)
			ret = off_ret;
	}
	return ret;
}

static int mtk_md1_run_power_cycle(struct mtk_md1 *md)
{
	int ret;

	if (!md->image_mem || !md->shared_mem || !md->image_valid)
		return dev_err_probe(md->dev, -EINVAL,
				     "power cycle needs two reservations and a valid CHECK_HEADER\n");
	if (md->image.mem_size > md->image_mem->size)
		return dev_err_probe(md->dev, -EINVAL,
				     "CHECK_HEADER memory exceeds modem reservation\n");

	mutex_lock(&md->power_lock);
	ret = mtk_md1_check_initial_off(md);
	if (ret)
		goto unlock;
	if (mtk_md1_pll && !md->apmixed) {
		md->apmixed = syscon_regmap_lookup_by_compatible(
						"mediatek,mt6797-apmixedsys");
		if (IS_ERR(md->apmixed)) {
			ret = PTR_ERR(md->apmixed);
			md->apmixed = NULL;
			goto unlock;
		}
	}

	ret = mtk_md1_stage_c(md);
	if (md->operation_error)
		dev_err(md->dev, "MD1 Stage C operation failed: %d\n",
			md->operation_error);
	if (md->rollback_error)
		dev_err(md->dev, "MD1 Stage C rollback failed independently: %d\n",
			md->rollback_error);
	if (md->power_off_error)
		dev_err(md->dev, "MD1 Stage C power-off failed independently: %d\n",
			md->power_off_error);
	if (!ret)
		dev_info(md->dev,
			 "MD1 Stage C rollback and power-off complete; boot vector unreleased\n");

unlock:
	mutex_unlock(&md->power_lock);
	return ret;
}

static int mtk_md1_probe(struct platform_device *pdev)
{
	static const char * const supplies[] = { "vsram-md", "vmd1", "vmodem" };
	struct mtk_md1 *md;
	const char *firmware_name;
	unsigned int i;
	int ret;

	md = devm_kzalloc(&pdev->dev, sizeof(*md), GFP_KERNEL);
	if (!md)
		return -ENOMEM;
	md->dev = &pdev->dev;
	md->ops = &mtk_md1_hw_ops;
	mutex_init(&md->power_lock);
	platform_set_drvdata(pdev, md);

	md->infracfg = syscon_regmap_lookup_by_phandle(md->dev->of_node,
							"mediatek,infracfg");
	if (IS_ERR(md->infracfg))
		return dev_err_probe(md->dev, PTR_ERR(md->infracfg),
				     "missing infracfg syscon\n");
	md->spm = syscon_regmap_lookup_by_phandle(md->dev->of_node,
						   "mediatek,spm");
	if (IS_ERR(md->spm))
		return dev_err_probe(md->dev, PTR_ERR(md->spm),
				     "missing SPM syscon\n");

	for (i = 0; i < ARRAY_SIZE(md->rails); i++)
		md->rails[i].supply = supplies[i];
	ret = devm_regulator_bulk_get(md->dev, ARRAY_SIZE(md->rails), md->rails);
	if (ret)
		return dev_err_probe(md->dev, ret, "missing modem rails\n");

	ret = mtk_md1_validate_transport(md);
	if (ret)
		return ret;
	ret = mtk_md1_parse_reservations(md);
	if (ret)
		return ret;

	if (!of_property_read_string(md->dev->of_node, "firmware-name",
				     &firmware_name)) {
		ret = mtk_md1_read_image(md, firmware_name);
		if (ret)
			return ret;
	} else {
		dev_info(md->dev, "no firmware-name; CHECK_HEADER not validated\n");
	}

	if (mtk_md1_power_cycle) {
		ret = mtk_md1_run_power_cycle(md);
		if (ret)
			return ret;
	}

	dev_info(md->dev,
		 "MD1 foundation ready only; no boot release, AT port or data path\n");
	return 0;
}

static const struct of_device_id mtk_md1_of_match[] = {
	{ .compatible = "mediatek,mt6797-md1" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_md1_of_match);

static struct platform_driver mtk_md1_driver = {
	.probe = mtk_md1_probe,
	.driver = {
		.name = "mt6797-md1",
		.of_match_table = mtk_md1_of_match,
	},
};
module_platform_driver(mtk_md1_driver);

#if IS_ENABLED(CONFIG_MTK_MT6797_MD1_KUNIT_TEST)
#include <kunit/test.h>

static void mtk_md1_make_image(u8 *data, size_t file_size)
{
	const size_t payload_offset = 512;
	const size_t payload_size = 1024;
	const size_t check_offset = payload_offset + payload_size -
				    sizeof(struct mtk_md1_check_header);
	struct mtk_md1_img_header *wrapper = (void *)data;
	struct mtk_md1_check_header *check = (void *)(data + check_offset);
	unsigned int i;

	memset(data, 0, file_size);
	wrapper->magic = cpu_to_le32(MTK_MD1_IMG_MAGIC);
	wrapper->ext_magic = cpu_to_le32(MTK_MD1_IMG_EXT_MAGIC);
	wrapper->hdr_size = cpu_to_le32(512);
	wrapper->dsize = cpu_to_le32(payload_size);

	memcpy(check->magic, MTK_MD1_CHECK_MAGIC,
	       strlen(MTK_MD1_CHECK_MAGIC));
	check->header_verno = cpu_to_le32(MTK_MD1_CHECK_VERSION);
	check->bind_sys_id = 1;
	check->mem_size = cpu_to_le32(80);
	check->md_img_size = cpu_to_le32(64);
	check->region_num = cpu_to_le32(MTK_MD1_REGION_COUNT);
	for (i = 0; i < MTK_MD1_REGION_COUNT; i++) {
		check->region[i].offset = cpu_to_le32(i * 16);
		check->region[i].size = cpu_to_le32(16);
	}
	check->size = cpu_to_le32(sizeof(*check));
	/* Padded bytes follow the payload, not the CHECK_HEADER size word. */
	put_unaligned_le32(sizeof(*check),
			   data + check_offset + sizeof(*check) - sizeof(u32));
}

static void mtk_md1_image_parser_test(struct kunit *test)
{
	const size_t file_size = 512 + 1024 + 64;
	struct mtk_md1_image_info info;
	const u8 *payload;
	size_t payload_size;
	u8 *data;
	int ret;

	data = kunit_kzalloc(test, file_size, GFP_KERNEL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, data);
	mtk_md1_make_image(data, file_size);

	ret = mtk_md1_image_payload(data, file_size, &payload, &payload_size);
	KUNIT_EXPECT_EQ(test, 0, ret);
	KUNIT_EXPECT_EQ(test, 1024, payload_size);
	KUNIT_EXPECT_PTR_EQ(test, data + 512, payload);
	KUNIT_EXPECT_EQ(test, 0,
			mtk_md1_parse_check_header(payload, payload_size, &info));
	KUNIT_EXPECT_EQ(test, 80, info.mem_size);
	KUNIT_EXPECT_EQ(test, 64, info.image_size);

	/* The staged file tail is padding and must not replace payload parsing. */
	KUNIT_EXPECT_EQ(test, -EOPNOTSUPP,
			mtk_md1_parse_check_header(data, file_size, &info));
}

static void mtk_md1_image_reject_test(struct kunit *test)
{
	const size_t file_size = 512 + 1024 + 64;
	struct mtk_md1_img_header *wrapper;
	struct mtk_md1_image_info info;
	const u8 *payload;
	size_t payload_size;
	u8 *data;

	data = kunit_kzalloc(test, file_size, GFP_KERNEL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, data);
	mtk_md1_make_image(data, file_size);

	wrapper = (void *)data;
	wrapper->dsize = cpu_to_le32(file_size);
	KUNIT_EXPECT_EQ(test, -EINVAL,
			mtk_md1_image_payload(data, file_size, &payload,
					      &payload_size));

	mtk_md1_make_image(data, file_size);
	data[512 + 1024 - sizeof(struct mtk_md1_check_header)] = 'X';
	KUNIT_EXPECT_EQ(test, 0,
			mtk_md1_image_payload(data, file_size, &payload,
					      &payload_size));
	KUNIT_EXPECT_EQ(test, -EINVAL,
			mtk_md1_parse_check_header(payload, payload_size, &info));

	mtk_md1_make_image(data, file_size);
	put_unaligned_le32(16, data + 512 + 1024 - sizeof(u32));
	KUNIT_EXPECT_EQ(test, -EOPNOTSUPP,
			mtk_md1_parse_check_header(data + 512, 1024, &info));

	mtk_md1_make_image(data, file_size);
	((struct mtk_md1_check_header *)(data + 512 + 1024 -
		sizeof(struct mtk_md1_check_header)))->region[4].size =
		cpu_to_le32(32);
	KUNIT_EXPECT_EQ(test, -EINVAL,
			mtk_md1_parse_check_header(data + 512, 1024, &info));
}

enum mtk_md1_test_event_kind {
	MTK_MD1_TEST_READ,
	MTK_MD1_TEST_WRITE,
	MTK_MD1_TEST_WAIT,
	MTK_MD1_TEST_DELAY,
	MTK_MD1_TEST_SMC_READ,
	MTK_MD1_TEST_SMC_SET,
	MTK_MD1_TEST_RAILS_ON,
	MTK_MD1_TEST_MTCMOS_ON,
	MTK_MD1_TEST_MAP_PLL,
	MTK_MD1_TEST_UNMAP_PLL,
	MTK_MD1_TEST_POWER_OFF,
};

struct mtk_md1_test_event {
	u8 kind;
	u32 function;
	u64 arg0;
	u64 arg1;
	u64 arg2;
};

struct mtk_md1_test_reg {
	u32 addr;
	u32 value;
	u32 initial;
};

struct mtk_md1_test {
	struct mtk_md1 md;
	struct reserved_mem image_mem;
	struct reserved_mem shared_mem;
	struct mtk_md1_test_reg regs[96];
	struct mtk_md1_test_event events[512];
	u32 mpu_range[24];
	u32 mpu_attr[24];
	u32 initial_mpu_range[24];
	u32 initial_mpu_attr[24];
	bool mpu_set_seen[24];
	bool lpae_4g;
	u32 fail_read_addr;
	u32 fail_readback_addr;
	u32 fail_post_set_read_offset;
	unsigned int fail_post_set_read_count;
	u32 drop_write_addr;
	u32 fail_rollback_addr;
	int fail_mpu_region;
	int rails_error;
	int mtcmos_error;
	int map_pll_error;
	int power_off_error;
	unsigned int reg_count;
	unsigned int event_count;
	unsigned int rails_count;
	unsigned int mtcmos_count;
	unsigned int map_count;
	unsigned int unmap_count;
	unsigned int off_count;
	unsigned int read_count;
	unsigned int wait_count;
};

static u32 mtk_md1_test_initial(struct mtk_md1_test *ctx, u32 addr)
{
	switch (addr) {
	case MTK_MD1_INFRA_BASE + MTK_MD1_INFRA_LPAE:
		return ctx->lpae_4g ? MTK_MD1_DDR_4GB_SUPPORT : 0;
	case MTK_MD1_CLKSW_BASE + MTK_MD1_R_PLL_STS:
		return 0x93;
	case MTK_MD1_CLKSW_BASE + MTK_MD1_R_FLEXCKGEN_STS0:
		return 0x80800080;
	case MTK_MD1_CLKSW_BASE + MTK_MD1_R_FLEXCKGEN_STS1:
		return 0x80808080;
	case MTK_MD1_CLKSW_BASE + MTK_MD1_R_FLEXCKGEN_STS2:
		return 0x8080;
	default:
		return 0;
	}
}

static struct mtk_md1_test_reg *mtk_md1_test_reg(struct mtk_md1_test *ctx,
						 u32 addr, bool create)
{
	unsigned int i;

	for (i = 0; i < ctx->reg_count; i++)
		if (ctx->regs[i].addr == addr)
			return &ctx->regs[i];
	if (!create || ctx->reg_count == ARRAY_SIZE(ctx->regs))
		return NULL;
	ctx->regs[ctx->reg_count].addr = addr;
	ctx->regs[ctx->reg_count].initial = mtk_md1_test_initial(ctx, addr);
	ctx->regs[ctx->reg_count].value = ctx->regs[ctx->reg_count].initial;
	return &ctx->regs[ctx->reg_count++];
}

static int mtk_md1_test_log(struct mtk_md1_test *ctx, u8 kind, u32 function,
			    u64 arg0, u64 arg1, u64 arg2);

static int mtk_md1_test_read32(struct mtk_md1 *md, u32 addr, u32 *value)
{
	struct mtk_md1_test *ctx = container_of(md, struct mtk_md1_test, md);
	struct mtk_md1_test_reg *reg;
	int ret;

	ctx->read_count++;
	ret = mtk_md1_test_log(ctx, MTK_MD1_TEST_READ, 0, addr, 0, 0);
	if (ret)
		return ret;
	if (addr == ctx->fail_read_addr ||
	    (md->readback && addr == ctx->fail_readback_addr))
		return -EIO;
	reg = mtk_md1_test_reg(ctx, addr, false);
	*value = reg ? reg->value : mtk_md1_test_initial(ctx, addr);
	return 0;
}

static int mtk_md1_test_log(struct mtk_md1_test *ctx, u8 kind, u32 function,
			    u64 arg0, u64 arg1, u64 arg2)
{
	struct mtk_md1_test_event *event;

	if (ctx->event_count == ARRAY_SIZE(ctx->events))
		return -ENOSPC;
	event = &ctx->events[ctx->event_count++];
	event->kind = kind;
	event->function = function;
	event->arg0 = arg0;
	event->arg1 = arg1;
	event->arg2 = arg2;
	return 0;
}

static int mtk_md1_test_write32(struct mtk_md1 *md, u32 addr, u32 value)
{
	struct mtk_md1_test *ctx = container_of(md, struct mtk_md1_test, md);
	struct mtk_md1_test_reg *reg;
	int ret;

	if (md->rolling_back && addr == ctx->fail_rollback_addr)
		return -EIO;
	ret = mtk_md1_test_log(ctx, MTK_MD1_TEST_WRITE, 0, addr, value, 0);
	if (ret)
		return ret;
	if (!md->rolling_back && addr == ctx->drop_write_addr)
		return 0;
	reg = mtk_md1_test_reg(ctx, addr, true);
	if (!reg)
		return -ENOSPC;
	reg->value = value;
	return 0;
}

static void mtk_md1_test_smc(struct mtk_md1 *md, u32 function, u64 arg0,
			     u64 arg1, u64 arg2, struct arm_smccc_res *res)
{
	struct mtk_md1_test *ctx = container_of(md, struct mtk_md1_test, md);
	phys_addr_t offset = ctx->lpae_4g ? 0 : MTK_MD1_DRAM_OFFSET;
	u32 region = U32_MAX;
	bool attr = false;

	if (function == MTK_SIP_KERNEL_EMIMPU_READ) {
		mtk_md1_test_log(ctx, MTK_MD1_TEST_SMC_READ, function, arg0, 0, 0);
		switch (arg0) {
		case MTK_MD1_MPU_SHARED_RANGE:
			region = MTK_MD1_MPU_SHARED_ID;
			break;
		case MTK_MD1_MPU_SHARED_ATTR:
			region = MTK_MD1_MPU_SHARED_ID;
			attr = true;
			break;
		case MTK_MD1_MPU_FIRST_RANGE:
			region = MTK_MD1_MPU_FIRST_ID;
			break;
		case MTK_MD1_MPU_FIRST_ATTR:
			region = MTK_MD1_MPU_FIRST_ID;
			attr = true;
			break;
		default:
			res->a0 = U64_MAX;
			return;
		}
		if (ctx->mpu_set_seen[region] &&
		    arg0 == ctx->fail_post_set_read_offset &&
		    ctx->fail_post_set_read_count) {
			ctx->fail_post_set_read_count--;
			res->a0 = U64_MAX;
			return;
		}
		res->a0 = attr ? ctx->mpu_attr[region] : ctx->mpu_range[region];
		return;
	}

	if (function != MTK_SIP_KERNEL_EMIMPU_SET) {
		res->a0 = U64_MAX;
		return;
	}
	region = (arg2 >> 27) & 0x1f;
	mtk_md1_test_log(ctx, MTK_MD1_TEST_SMC_SET, function, arg0, arg1, arg2);
	if (region >= ARRAY_SIZE(ctx->mpu_range)) {
		res->a0 = (u64)(s64)-2;
		return;
	}
	if (ctx->fail_mpu_region >= 0 && region == (u32)ctx->fail_mpu_region) {
		res->a0 = (u64)(s64)-4;
		return;
	}
	if (!arg0 && !arg1) {
		ctx->mpu_range[region] = 0;
	} else {
		if (!IS_ALIGNED(arg0, MTK_MD1_MPU_ALIGN) || arg1 < arg0 ||
		    !IS_ALIGNED(arg1 + 1, MTK_MD1_MPU_ALIGN) ||
		    arg0 < offset || arg1 > U32_MAX) {
			res->a0 = (u64)(s64)-3;
			return;
		}
		ctx->mpu_range[region] =
			((u32)((arg0 - offset) >> 16) << 16) |
			(u32)((arg1 - offset) >> 16);
	}
	ctx->mpu_attr[region] = arg2 & MTK_MD1_MPU_ATTR_MASK;
	ctx->mpu_set_seen[region] = true;
	res->a0 = 0;
}

static int mtk_md1_test_rails_on(struct mtk_md1 *md)
{
	struct mtk_md1_test *ctx = container_of(md, struct mtk_md1_test, md);

	int ret;

	ctx->rails_count++;
	ret = mtk_md1_test_log(ctx, MTK_MD1_TEST_RAILS_ON, 0, 0, 0, 0);
	return ret ? ret : ctx->rails_error;
}

static int mtk_md1_test_mtcmos_on(struct mtk_md1 *md)
{
	struct mtk_md1_test *ctx = container_of(md, struct mtk_md1_test, md);

	int ret;

	ctx->mtcmos_count++;
	ret = mtk_md1_test_log(ctx, MTK_MD1_TEST_MTCMOS_ON, 0, 0, 0, 0);
	return ret ? ret : ctx->mtcmos_error;
}

static int mtk_md1_test_power_off(struct mtk_md1 *md)
{
	struct mtk_md1_test *ctx = container_of(md, struct mtk_md1_test, md);

	int ret;

	ctx->off_count++;
	ret = mtk_md1_test_log(ctx, MTK_MD1_TEST_POWER_OFF, 0, 0, 0, 0);
	return ret ? ret : ctx->power_off_error;
}

static void mtk_md1_test_udelay(struct mtk_md1 *md, unsigned int us)
{
	struct mtk_md1_test *ctx = container_of(md, struct mtk_md1_test, md);

	mtk_md1_test_log(ctx, MTK_MD1_TEST_DELAY, 0, us, 0, 0);
}

static void mtk_md1_test_wait(struct mtk_md1 *md, u32 addr, u32 mask, u32 value)
{
	struct mtk_md1_test *ctx = container_of(md, struct mtk_md1_test, md);

	ctx->wait_count++;
	mtk_md1_test_log(ctx, MTK_MD1_TEST_WAIT, 0, addr, mask, value);
}

static int mtk_md1_test_map_pll(struct mtk_md1 *md)
{
	struct mtk_md1_test *ctx = container_of(md, struct mtk_md1_test, md);
	int ret;

	ctx->map_count++;
	ret = mtk_md1_test_log(ctx, MTK_MD1_TEST_MAP_PLL, 0, 0, 0, 0);
	return ret ? ret : ctx->map_pll_error;
}

static void mtk_md1_test_unmap_pll(struct mtk_md1 *md)
{
	struct mtk_md1_test *ctx = container_of(md, struct mtk_md1_test, md);

	ctx->unmap_count++;
	mtk_md1_test_log(ctx, MTK_MD1_TEST_UNMAP_PLL, 0, 0, 0, 0);
}

static const struct mtk_md1_ops mtk_md1_test_ops = {
	.read32 = mtk_md1_test_read32,
	.write32 = mtk_md1_test_write32,
	.smc = mtk_md1_test_smc,
	.udelay = mtk_md1_test_udelay,
	.wait = mtk_md1_test_wait,
	.rails_on = mtk_md1_test_rails_on,
	.mtcmos_on = mtk_md1_test_mtcmos_on,
	.power_off = mtk_md1_test_power_off,
	.map_pll = mtk_md1_test_map_pll,
	.unmap_pll = mtk_md1_test_unmap_pll,
};

static void mtk_md1_test_params(bool enabled)
{
	mtk_md1_remap_image = enabled;
	mtk_md1_remap_shared = enabled;
	mtk_md1_emi_shared = enabled;
	mtk_md1_emi_first_stage = enabled;
	mtk_md1_rf_clock_buffer = enabled;
	mtk_md1_pll = enabled;
}

static void mtk_md1_test_init(struct mtk_md1_test *ctx)
{
	memset(ctx, 0, sizeof(*ctx));
	ctx->fail_mpu_region = -1;
	ctx->lpae_4g = true;
	ctx->initial_mpu_range[MTK_MD1_MPU_SHARED_ID] = 0x0800080f;
	ctx->initial_mpu_attr[MTK_MD1_MPU_SHARED_ID] = 4;
	ctx->initial_mpu_range[MTK_MD1_MPU_FIRST_ID] = 0x1000100f;
	ctx->initial_mpu_attr[MTK_MD1_MPU_FIRST_ID] = 4;
	memcpy(ctx->mpu_range, ctx->initial_mpu_range, sizeof(ctx->mpu_range));
	memcpy(ctx->mpu_attr, ctx->initial_mpu_attr, sizeof(ctx->mpu_attr));
	ctx->md.ops = &mtk_md1_test_ops;
	ctx->image_mem.base = 0xb4000000;
	ctx->image_mem.size = 0x0a100000;
	ctx->shared_mem.base = 0x88000000;
	ctx->shared_mem.size = 0x00200000;
	ctx->md.image_mem = &ctx->image_mem;
	ctx->md.shared_mem = &ctx->shared_mem;
	ctx->md.image_valid = true;
	ctx->md.image.mem_size = 0x08000000;
	ctx->md.image.region[2].offset = 0x03460000;
	ctx->md.image.region[2].size = 0x013d0000;
}

static int mtk_md1_test_find(struct mtk_md1_test *ctx, unsigned int start,
			     u8 kind, u64 arg0, u64 arg1, u64 arg2)
{
	unsigned int i;

	for (i = start; i < ctx->event_count; i++)
		if (ctx->events[i].kind == kind &&
		    ctx->events[i].arg0 == arg0 &&
		    ctx->events[i].arg1 == arg1 &&
		    ctx->events[i].arg2 == arg2)
			return i;
	return -1;
}

struct mtk_md1_test_trace {
	struct mtk_md1_test_event event[512];
	unsigned int count;
};

enum mtk_md1_ref_step_kind {
	MTK_MD1_REF_CHANGE,
	MTK_MD1_REF_WAIT,
	MTK_MD1_REF_DELAY,
};

struct mtk_md1_ref_step {
	u8 kind;
	u32 addr;
	u32 mask;
	u32 value;
};

#define MTK_MD1_REF_CHANGE(base, offset, mask, value) \
	{ MTK_MD1_REF_CHANGE, (base) + (offset), (mask), (value) }
#define MTK_MD1_REF_WAIT(base, offset, mask, value) \
	{ MTK_MD1_REF_WAIT, (base) + (offset), (mask), (value) }
#define MTK_MD1_REF_DELAY(us) \
	{ .kind = MTK_MD1_REF_DELAY, .value = (us) }

static const struct mtk_md1_ref_step mtk_md1_ref_pll[] = {
	MTK_MD1_REF_CHANGE(MTK_MD1_APMIXED_BASE, MTK_MD1_MDPLL1_CON0, U32_MAX, 0x2ee8),
	MTK_MD1_REF_CHANGE(MTK_MD1_CLKSW_BASE, 0x20, BIT(26), BIT(26)),
	MTK_MD1_REF_CHANGE(MTK_MD1_TOP_PLL_BASE, 0x10, BIT(16), BIT(16)),
	MTK_MD1_REF_CHANGE(MTK_MD1_TOP_PLL_BASE, 0x14, BIT(16), BIT(16)),
	MTK_MD1_REF_CHANGE(MTK_MD1_APMIXED_BASE, MTK_MD1_MDPLL1_CON0, BIT(0), BIT(0)),
	MTK_MD1_REF_CHANGE(MTK_MD1_APMIXED_BASE, MTK_MD1_AP_PLL_CON0, BIT(1), BIT(1)),
	MTK_MD1_REF_DELAY(MTK_MD1_PLL_START_US),
	MTK_MD1_REF_CHANGE(MTK_MD1_APMIXED_BASE, MTK_MD1_MDPLL1_CON0, BIT(0), 0),
	MTK_MD1_REF_CHANGE(MTK_MD1_APMIXED_BASE, MTK_MD1_MDPLL1_CON0, BIT(7), 0),
	MTK_MD1_REF_CHANGE(MTK_MD1_TOP_PLL_BASE, 0x10, BIT(16), 0),
	MTK_MD1_REF_CHANGE(MTK_MD1_TOP_PLL_BASE, 0x14, BIT(16), 0),
	MTK_MD1_REF_CHANGE(MTK_MD1_CLKSW_BASE, 0x20, BIT(26), 0),
	MTK_MD1_REF_CHANGE(MTK_MD1_APMIXED_BASE, MTK_MD1_MDPLL1_CON0, BIT(9), 0),
	MTK_MD1_REF_CHANGE(MTK_MD1_PERI_MISC_BASE, MTK_MD1_L1_PMS, 0x7, 0x7),
	MTK_MD1_REF_CHANGE(MTK_MD1_SYS_CLK_BASE, MTK_MD1_PSMCU_AO_CLK_CTL, 0x82, 0x82),
	MTK_MD1_REF_CHANGE(MTK_MD1_L1A0_BASE, MTK_MD1_L1MCU_PWR_AWARE, BIT(16), BIT(16)),
	MTK_MD1_REF_CHANGE(MTK_MD1_L1A0_BASE, MTK_MD1_L1AO_PWR_AWARE, BIT(16), BIT(16)),
	MTK_MD1_REF_CHANGE(MTK_MD1_L1A0_BASE, MTK_MD1_BUSL2DCM_CON3, U32_MAX, 0x0000fde7),
	MTK_MD1_REF_CHANGE(MTK_MD1_L1A0_BASE, MTK_MD1_BUSL2DCM_CON3, U32_MAX, 0x1000fde7),
	MTK_MD1_REF_CHANGE(MTK_MD1_L1A0_BASE, MTK_MD1_L1MCU_DCM_CON, U32_MAX, 0x0001fde7),
	MTK_MD1_REF_CHANGE(MTK_MD1_L1A0_BASE, MTK_MD1_L1MCU_DCM_CON2, U32_MAX, 0),
	MTK_MD1_REF_CHANGE(MTK_MD1_L1A0_BASE, MTK_MD1_L1MCU_DCM_CON2, U32_MAX, 0x80000000),
	MTK_MD1_REF_WAIT(MTK_MD1_CLKSW_BASE, MTK_MD1_R_PLL_STS, BIT(0), BIT(0)),
	MTK_MD1_REF_CHANGE(MTK_MD1_CLKSW_BASE, MTK_MD1_R_CLKSEL_CTL, BIT(1), BIT(1)),
	MTK_MD1_REF_WAIT(MTK_MD1_CLKSW_BASE, MTK_MD1_R_PLL_STS, BIT(1), BIT(1)),
	MTK_MD1_REF_CHANGE(MTK_MD1_CLKSW_BASE, MTK_MD1_R_CLKSEL_CTL, BIT(8), BIT(8)),
	MTK_MD1_REF_CHANGE(MTK_MD1_CLKSW_BASE, MTK_MD1_R_FLEXCKGEN_SEL1, U32_MAX, 0x30302020),
	MTK_MD1_REF_CHANGE(MTK_MD1_CLKSW_BASE, MTK_MD1_R_FLEXCKGEN_SEL2, U32_MAX, 0x00002030),
	MTK_MD1_REF_WAIT(MTK_MD1_CLKSW_BASE, MTK_MD1_R_PLL_STS, 0x90, 0x90),
	MTK_MD1_REF_WAIT(MTK_MD1_CLKSW_BASE, MTK_MD1_R_FLEXCKGEN_STS0, 0x80800000, 0x80800000),
	MTK_MD1_REF_WAIT(MTK_MD1_CLKSW_BASE, MTK_MD1_R_FLEXCKGEN_STS1, 0x80808080, 0x80808080),
	MTK_MD1_REF_WAIT(MTK_MD1_CLKSW_BASE, MTK_MD1_R_FLEXCKGEN_STS2, 0x8080, 0x8080),
	MTK_MD1_REF_CHANGE(MTK_MD1_CLKSW_BASE, MTK_MD1_R_CLKSEL_CTL, 0x3fe00, 0x3fe00),
	MTK_MD1_REF_CHANGE(MTK_MD1_CLKSW_BASE, MTK_MD1_R_FLEXCKGEN_SEL0, U32_MAX, 0x30203031),
	MTK_MD1_REF_CHANGE(MTK_MD1_GLOBAL_DCM_BASE, MTK_MD1_GLOBAL_DUMMY, U32_MAX, MTK_MD1_PLL_MAGIC),
	MTK_MD1_REF_CHANGE(MTK_MD1_L1A0_BASE, MTK_MD1_DCM_PLLCK_SEL, BIT(7), BIT(7)),
	MTK_MD1_REF_WAIT(MTK_MD1_CLKSW_BASE, MTK_MD1_R_FLEXCKGEN_STS0, BIT(7), BIT(7)),
	MTK_MD1_REF_CHANGE(MTK_MD1_CLKSW_BASE, MTK_MD1_R_CLKSEL_CTL, BIT(0), BIT(0)),
};

static void mtk_md1_ref_add(struct mtk_md1_test_trace *trace, u8 kind,
			    u32 function, u64 arg0, u64 arg1, u64 arg2)
{
	struct mtk_md1_test_event *event = &trace->event[trace->count++];

	event->kind = kind;
	event->function = function;
	event->arg0 = arg0;
	event->arg1 = arg1;
	event->arg2 = arg2;
}

static u32 mtk_md1_ref_value(struct mtk_md1_test_reg *regs,
			     unsigned int *count, u32 addr, u32 initial)
{
	unsigned int i;

	for (i = 0; i < *count; i++)
		if (regs[i].addr == addr)
			return regs[i].value;
	regs[*count].addr = addr;
	regs[*count].initial = initial;
	regs[*count].value = initial;
	(*count)++;
	return initial;
}

static void mtk_md1_ref_store(struct mtk_md1_test_reg *regs,
			      unsigned int count, u32 addr, u32 value)
{
	unsigned int i;

	for (i = 0; i < count; i++)
		if (regs[i].addr == addr)
			regs[i].value = value;
}

static void mtk_md1_ref_change(struct mtk_md1_test_trace *trace,
			       struct mtk_md1_test *ctx,
			       struct mtk_md1_test_reg *regs,
			       unsigned int *count, u32 addr, u32 mask, u32 value)
{
	u32 initial = mtk_md1_test_initial(ctx, addr);
	u32 old = mtk_md1_ref_value(regs, count, addr, initial);
	u32 new = (old & ~mask) | (value & mask);

	mtk_md1_ref_add(trace, MTK_MD1_TEST_READ, 0, addr, 0, 0);
	mtk_md1_ref_add(trace, MTK_MD1_TEST_WRITE, 0, addr, new, 0);
	mtk_md1_ref_add(trace, MTK_MD1_TEST_READ, 0, addr, 0, 0);
	mtk_md1_ref_store(regs, *count, addr, new);
}

static void mtk_md1_ref_mpu(struct mtk_md1_test_trace *trace, u32 region,
			    u32 range_reg, u32 attr_reg, u64 start, u64 end,
			    u32 permission)
{
	mtk_md1_ref_add(trace, MTK_MD1_TEST_SMC_READ,
			MTK_SIP_KERNEL_EMIMPU_READ, range_reg, 0, 0);
	mtk_md1_ref_add(trace, MTK_MD1_TEST_SMC_READ,
			MTK_SIP_KERNEL_EMIMPU_READ, attr_reg, 0, 0);
	mtk_md1_ref_add(trace, MTK_MD1_TEST_SMC_SET,
			MTK_SIP_KERNEL_EMIMPU_SET, start, end,
			permission | (region << 27));
	mtk_md1_ref_add(trace, MTK_MD1_TEST_SMC_READ,
			MTK_SIP_KERNEL_EMIMPU_READ, range_reg, 0, 0);
	mtk_md1_ref_add(trace, MTK_MD1_TEST_SMC_READ,
			MTK_SIP_KERNEL_EMIMPU_READ, attr_reg, 0, 0);
}

static void mtk_md1_ref_forward(struct mtk_md1_test *ctx,
				struct mtk_md1_test_trace *trace)
{
	struct mtk_md1_test_reg regs[64];
	unsigned int count = 0;
	u32 infra = MTK_MD1_INFRA_BASE + MTK_MD1_INFRA_LPAE;
	u32 image[2] = { 0xbbb9b7b5, 0xc3c1bfbd };
	u32 shared[2] = { 0x8f8d8b89, 0x97959391 };
	static const u32 remap_offsets[] = {
		MTK_MD1_BANK0_MAP0, MTK_MD1_BANK0_MAP1,
		MTK_MD1_BANK4_MAP0, MTK_MD1_BANK4_MAP1,
	};
	unsigned int i;

	if (!ctx->lpae_4g) {
		image[0] = 0x7b797775;
		image[1] = 0x83817f7d;
		shared[0] = 0x4f4d4b49;
		shared[1] = 0x57555351;
	}
	memset(trace, 0, sizeof(*trace));
	memset(regs, 0, sizeof(regs));
	mtk_md1_ref_add(trace, MTK_MD1_TEST_READ, 0, infra, 0, 0);
	mtk_md1_ref_add(trace, MTK_MD1_TEST_READ, 0, infra, 0, 0);
	mtk_md1_ref_add(trace, MTK_MD1_TEST_READ, 0, infra, 0, 0);
	for (i = 0; i < 4; i++)
		mtk_md1_ref_change(trace, ctx, regs, &count,
				   MTK_MD1_INFRA_BASE + remap_offsets[i],
				   U32_MAX, i < 2 ? image[i] : shared[i - 2]);
	mtk_md1_ref_mpu(trace, MTK_MD1_MPU_SHARED_ID,
			MTK_MD1_MPU_SHARED_RANGE, MTK_MD1_MPU_SHARED_ATTR,
			0x88000000, 0x881fffff, MTK_MD1_MPU_SHARED_PERMISSION);
	mtk_md1_ref_add(trace, MTK_MD1_TEST_RAILS_ON, 0, 0, 0, 0);
	mtk_md1_ref_change(trace, ctx, regs, &count,
			   MTK_MD1_SPM_BASE + MTK_MD1_MDBSI_CON,
			   MTK_MD1_RF_CLK_BUF_MASK, MTK_MD1_RF_CLK_BUF_MODEM_ON);
	mtk_md1_ref_add(trace, MTK_MD1_TEST_DELAY, 0, MTK_MD1_CLK_BUF_DELAY_US, 0, 0);
	mtk_md1_ref_add(trace, MTK_MD1_TEST_MTCMOS_ON, 0, 0, 0, 0);
	mtk_md1_ref_add(trace, MTK_MD1_TEST_MAP_PLL, 0, 0, 0, 0);
	for (i = 0; i < ARRAY_SIZE(mtk_md1_ref_pll); i++) {
		const struct mtk_md1_ref_step *step = &mtk_md1_ref_pll[i];

		switch (step->kind) {
		case MTK_MD1_REF_CHANGE:
			mtk_md1_ref_change(trace, ctx, regs, &count, step->addr,
					   step->mask, step->value);
			break;
		case MTK_MD1_REF_WAIT:
			mtk_md1_ref_add(trace, MTK_MD1_TEST_WAIT, 0, step->addr,
					step->mask, step->value);
			mtk_md1_ref_add(trace, MTK_MD1_TEST_READ, 0, step->addr, 0, 0);
			break;
		case MTK_MD1_REF_DELAY:
			mtk_md1_ref_add(trace, MTK_MD1_TEST_DELAY, 0,
					step->value, 0, 0);
			break;
		}
	}
	mtk_md1_ref_mpu(trace, MTK_MD1_MPU_FIRST_ID,
			MTK_MD1_MPU_FIRST_RANGE, MTK_MD1_MPU_FIRST_ATTR,
			0xb7460000, 0xb882ffff, MTK_MD1_MPU_FIRST_PERMISSION);
}

static void mtk_md1_test_expect_forward(struct kunit *test,
					struct mtk_md1_test *ctx,
					unsigned int forward_count)
{
	struct mtk_md1_test_trace *trace;
	unsigned int i;

	trace = kunit_kzalloc(test, sizeof(*trace), GFP_KERNEL);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, trace);
	mtk_md1_ref_forward(ctx, trace);
	KUNIT_EXPECT_EQ(test, trace->count, forward_count);
	for (i = 0; i < min(trace->count, forward_count); i++) {
		KUNIT_EXPECT_EQ_MSG(test, trace->event[i].kind,
				    ctx->events[i].kind, "forward event %u kind\n", i);
		KUNIT_EXPECT_EQ_MSG(test, trace->event[i].function,
				    ctx->events[i].function, "forward event %u function\n", i);
		KUNIT_EXPECT_EQ_MSG(test, trace->event[i].arg0,
				    ctx->events[i].arg0, "forward event %u arg0\n", i);
		KUNIT_EXPECT_EQ_MSG(test, trace->event[i].arg1,
				    ctx->events[i].arg1, "forward event %u arg1\n", i);
		KUNIT_EXPECT_EQ_MSG(test, trace->event[i].arg2,
				    ctx->events[i].arg2, "forward event %u arg2\n", i);
	}
}

static void mtk_md1_test_expect_restored(struct kunit *test,
					 struct mtk_md1_test *ctx)
{
	unsigned int i;

	for (i = 0; i < ctx->reg_count; i++) {
		KUNIT_EXPECT_EQ_MSG(test, ctx->regs[i].initial,
				    ctx->regs[i].value, "register %#x not restored\n",
				    ctx->regs[i].addr);
	}
	for (i = 0; i < ARRAY_SIZE(ctx->mpu_range); i++) {
		KUNIT_EXPECT_EQ(test, ctx->initial_mpu_range[i],
				ctx->mpu_range[i]);
		KUNIT_EXPECT_EQ(test, ctx->initial_mpu_attr[i],
				ctx->mpu_attr[i]);
	}
}

static void mtk_md1_stage_disabled_test(struct kunit *test)
{
	struct mtk_md1_test *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	int ret;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx);
	mtk_md1_test_init(ctx);
	mtk_md1_test_params(false);
	ret = mtk_md1_stage_c(&ctx->md);
	KUNIT_EXPECT_EQ(test, 0, ret);
	KUNIT_EXPECT_EQ(test, 1, ctx->rails_count);
	KUNIT_EXPECT_EQ(test, 1, ctx->mtcmos_count);
	KUNIT_EXPECT_EQ(test, 1, ctx->off_count);
	KUNIT_EXPECT_EQ(test, 4, ctx->event_count);
	KUNIT_EXPECT_EQ(test, 0, ctx->md.undo_count);
}

static void mtk_md1_stage_sequence_test(struct kunit *test)
{
	struct mtk_md1_test *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	int pos[15];
	unsigned int i;
	int ret;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx);
	mtk_md1_test_init(ctx);
	mtk_md1_test_params(true);
	ret = mtk_md1_stage_c(&ctx->md);
	mtk_md1_test_params(false);
	KUNIT_EXPECT_EQ(test, 0, ret);
	KUNIT_EXPECT_EQ(test, 1, ctx->rails_count);
	KUNIT_EXPECT_EQ(test, 1, ctx->mtcmos_count);
	KUNIT_EXPECT_EQ(test, 1, ctx->off_count);

	pos[0] = mtk_md1_test_find(ctx, 0, MTK_MD1_TEST_WRITE,
				    MTK_MD1_INFRA_BASE + MTK_MD1_BANK0_MAP0,
				    0xbbb9b7b5, 0);
	pos[1] = mtk_md1_test_find(ctx, 0, MTK_MD1_TEST_WRITE,
				    MTK_MD1_INFRA_BASE + MTK_MD1_BANK0_MAP1,
				    0xc3c1bfbd, 0);
	pos[2] = mtk_md1_test_find(ctx, 0, MTK_MD1_TEST_WRITE,
				    MTK_MD1_INFRA_BASE + MTK_MD1_BANK4_MAP0,
				    0x8f8d8b89, 0);
	pos[3] = mtk_md1_test_find(ctx, 0, MTK_MD1_TEST_WRITE,
				    MTK_MD1_INFRA_BASE + MTK_MD1_BANK4_MAP1,
				    0x97959391, 0);
	pos[4] = mtk_md1_test_find(ctx, 0, MTK_MD1_TEST_SMC_SET,
				    0x88000000, 0x881fffff, 0x38b6d140);
	pos[5] = mtk_md1_test_find(ctx, 0, MTK_MD1_TEST_RAILS_ON, 0, 0, 0);
	pos[6] = mtk_md1_test_find(ctx, 0, MTK_MD1_TEST_WRITE,
				    MTK_MD1_SPM_BASE + MTK_MD1_MDBSI_CON, 6, 0);
	pos[7] = mtk_md1_test_find(ctx, 0, MTK_MD1_TEST_MTCMOS_ON, 0, 0, 0);
	pos[8] = mtk_md1_test_find(ctx, 0, MTK_MD1_TEST_WRITE,
				    MTK_MD1_APMIXED_BASE + MTK_MD1_MDPLL1_CON0,
				    0x2ee8, 0);
	pos[9] = mtk_md1_test_find(ctx, 0, MTK_MD1_TEST_WRITE,
				    MTK_MD1_CLKSW_BASE + MTK_MD1_R_CLKSEL_CTL,
				    0x3ff03, 0);
	pos[10] = mtk_md1_test_find(ctx, 0, MTK_MD1_TEST_SMC_SET,
				     0xb7460000, 0xb882ffff, 0x6816db44);
	pos[11] = mtk_md1_test_find(ctx, pos[10] + 1, MTK_MD1_TEST_SMC_SET,
				     0x10000000, 0x100fffff, 0x68000004);
	pos[12] = mtk_md1_test_find(ctx, pos[11] + 1, MTK_MD1_TEST_WRITE,
				     MTK_MD1_CLKSW_BASE + MTK_MD1_R_CLKSEL_CTL,
				     0x3ff02, 0);
	pos[13] = mtk_md1_test_find(ctx, pos[4] + 1, MTK_MD1_TEST_SMC_SET,
				     0x08000000, 0x080fffff, 0x38000004);
	pos[14] = mtk_md1_test_find(ctx, 0, MTK_MD1_TEST_POWER_OFF, 0, 0, 0);
	for (i = 0; i < ARRAY_SIZE(pos); i++)
		KUNIT_EXPECT_GE(test, pos[i], 0);
	for (i = 1; i < ARRAY_SIZE(pos); i++)
		KUNIT_EXPECT_LT(test, pos[i - 1], pos[i]);
	KUNIT_EXPECT_EQ(test, 7, ctx->wait_count);
	if (!ret && pos[11] >= 0)
		mtk_md1_test_expect_forward(test, ctx, pos[11]);
	mtk_md1_test_expect_restored(test, ctx);
	for (i = 0; i < ctx->event_count; i++) {
		if (ctx->events[i].kind == MTK_MD1_TEST_SMC_SET)
			KUNIT_EXPECT_NE(test, 0x6816db64, ctx->events[i].arg2);
		if (ctx->events[i].kind == MTK_MD1_TEST_WRITE) {
			KUNIT_EXPECT_NE(test, 0x20000024, ctx->events[i].arg0);
			KUNIT_EXPECT_NE(test, MTK_MD1_INFRA_BASE +
					MTK_MD1_SRCCLKENA_TRAP,
					ctx->events[i].arg0);
		}
	}
}

static void mtk_md1_stage_readback_failure_test(struct kunit *test)
{
	struct mtk_md1_test *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	int ret;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx);
	mtk_md1_test_init(ctx);
	ctx->drop_write_addr = MTK_MD1_INFRA_BASE + MTK_MD1_BANK0_MAP1;
	mtk_md1_test_params(true);
	ret = mtk_md1_stage_c(&ctx->md);
	mtk_md1_test_params(false);
	KUNIT_EXPECT_EQ(test, -EIO, ret);
	KUNIT_EXPECT_EQ(test, 0, ctx->rails_count);
	KUNIT_EXPECT_EQ(test, 0, ctx->mtcmos_count);
	KUNIT_EXPECT_EQ(test, 0, ctx->off_count);
	mtk_md1_test_expect_restored(test, ctx);
}

static void mtk_md1_stage_read_callback_failure_test(struct kunit *test)
{
	struct mtk_md1_test *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	int ret;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx);
	mtk_md1_test_init(ctx);
	ctx->fail_readback_addr = MTK_MD1_INFRA_BASE + MTK_MD1_BANK0_MAP1;
	mtk_md1_test_params(true);
	ret = mtk_md1_stage_c(&ctx->md);
	mtk_md1_test_params(false);
	KUNIT_EXPECT_EQ(test, -EIO, ret);
	KUNIT_EXPECT_EQ(test, 0, ctx->rails_count);
	KUNIT_EXPECT_EQ(test, 0, ctx->off_count);
	KUNIT_EXPECT_EQ(test, 0, ctx->md.rollback_error);
	KUNIT_EXPECT_EQ(test, 0, ctx->md.power_off_error);
	mtk_md1_test_expect_restored(test, ctx);
}

static void mtk_md1_stage_deep_failure_test(struct kunit *test)
{
	struct mtk_md1_test *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	int ret;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx);
	mtk_md1_test_init(ctx);
	ctx->fail_read_addr = MTK_MD1_CLKSW_BASE + MTK_MD1_R_FLEXCKGEN_STS1;
	mtk_md1_test_params(true);
	ret = mtk_md1_stage_c(&ctx->md);
	mtk_md1_test_params(false);
	KUNIT_EXPECT_EQ(test, -EIO, ret);
	KUNIT_EXPECT_EQ(test, 1, ctx->rails_count);
	KUNIT_EXPECT_EQ(test, 1, ctx->mtcmos_count);
	KUNIT_EXPECT_EQ(test, 1, ctx->off_count);
	KUNIT_EXPECT_EQ(test, -1, mtk_md1_test_find(ctx, 0, MTK_MD1_TEST_SMC_SET,
						    0xb7460000, 0xb882ffff,
						    0x6816db44));
	mtk_md1_test_expect_restored(test, ctx);
}

static void mtk_md1_stage_smc_failure_test(struct kunit *test)
{
	struct mtk_md1_test *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	int ret;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx);
	mtk_md1_test_init(ctx);
	ctx->fail_mpu_region = MTK_MD1_MPU_FIRST_ID;
	mtk_md1_test_params(true);
	ret = mtk_md1_stage_c(&ctx->md);
	mtk_md1_test_params(false);
	KUNIT_EXPECT_EQ(test, -4, ret);
	KUNIT_EXPECT_EQ(test, 1, ctx->off_count);
	KUNIT_EXPECT_EQ(test, ctx->initial_mpu_range[MTK_MD1_MPU_FIRST_ID],
			ctx->mpu_range[MTK_MD1_MPU_FIRST_ID]);
	mtk_md1_test_expect_restored(test, ctx);
}

static void mtk_md1_stage_mpu_readback_failure_test(struct kunit *test)
{
	struct mtk_md1_test *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	int ret;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx);
	mtk_md1_test_init(ctx);
	ctx->fail_post_set_read_offset = MTK_MD1_MPU_FIRST_ATTR;
	ctx->fail_post_set_read_count = 1;
	mtk_md1_test_params(true);
	ret = mtk_md1_stage_c(&ctx->md);
	mtk_md1_test_params(false);
	KUNIT_EXPECT_EQ(test, -EIO, ret);
	KUNIT_EXPECT_EQ(test, 1, ctx->off_count);
	KUNIT_EXPECT_EQ(test, 0, ctx->md.rollback_error);
	KUNIT_EXPECT_EQ(test, 0, ctx->fail_post_set_read_count);
	KUNIT_EXPECT_NE(test, 0, ctx->md.operation_error);
	mtk_md1_test_expect_restored(test, ctx);
}

static void mtk_md1_stage_rollback_failure_test(struct kunit *test)
{
	struct mtk_md1_test *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	unsigned int i;
	int ret;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx);
	mtk_md1_test_init(ctx);
	ctx->fail_rollback_addr = MTK_MD1_APMIXED_BASE + MTK_MD1_MDPLL1_CON0;
	ctx->power_off_error = -EAGAIN;
	mtk_md1_test_params(true);
	ret = mtk_md1_stage_c(&ctx->md);
	mtk_md1_test_params(false);
	KUNIT_EXPECT_EQ(test, -EIO, ret);
	KUNIT_EXPECT_EQ(test, 0, ctx->md.operation_error);
	KUNIT_EXPECT_EQ(test, -EIO, ctx->md.rollback_error);
	KUNIT_EXPECT_EQ(test, -EAGAIN, ctx->md.power_off_error);
	KUNIT_EXPECT_EQ(test, 1, ctx->off_count);
	for (i = 0; i < ctx->reg_count; i++)
		if (ctx->regs[i].addr != ctx->fail_rollback_addr)
			KUNIT_EXPECT_EQ(test, ctx->regs[i].initial,
					ctx->regs[i].value);
	for (i = 0; i < ARRAY_SIZE(ctx->mpu_range); i++) {
		KUNIT_EXPECT_EQ(test, ctx->initial_mpu_range[i],
				ctx->mpu_range[i]);
		KUNIT_EXPECT_EQ(test, ctx->initial_mpu_attr[i],
				ctx->mpu_attr[i]);
	}
}

static void mtk_md1_stage_non4g_restore_test(struct kunit *test)
{
	struct mtk_md1_test *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	int first, shared, restore;
	int ret;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx);
	mtk_md1_test_init(ctx);
	ctx->lpae_4g = false;
	mtk_md1_test_params(true);
	ret = mtk_md1_stage_c(&ctx->md);
	mtk_md1_test_params(false);
	KUNIT_EXPECT_EQ(test, 0, ret);
	first = mtk_md1_test_find(ctx, 0, MTK_MD1_TEST_SMC_SET,
				   0xb7460000, 0xb882ffff, 0x6816db44);
	KUNIT_EXPECT_GE(test, first, 0);
	restore = mtk_md1_test_find(ctx, first + 1, MTK_MD1_TEST_SMC_SET,
				     0x50000000, 0x500fffff, 0x68000004);
	KUNIT_EXPECT_GE(test, restore, 0);
	shared = mtk_md1_test_find(ctx, restore + 1, MTK_MD1_TEST_SMC_SET,
				    0x48000000, 0x480fffff, 0x38000004);
	KUNIT_EXPECT_GE(test, shared, 0);
	if (!ret && restore >= 0)
		mtk_md1_test_expect_forward(test, ctx, restore);
	mtk_md1_test_expect_restored(test, ctx);
}

static void mtk_md1_stage_invalid_old_range_test(struct kunit *test)
{
	struct mtk_md1_test *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	int restore;
	int ret;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx);
	mtk_md1_test_init(ctx);
	ctx->lpae_4g = false;
	ctx->initial_mpu_range[MTK_MD1_MPU_FIRST_ID] = 0xc000c000;
	ctx->mpu_range[MTK_MD1_MPU_FIRST_ID] = 0xc000c000;
	mtk_md1_test_params(true);
	ret = mtk_md1_stage_c(&ctx->md);
	mtk_md1_test_params(false);
	KUNIT_EXPECT_EQ(test, -ERANGE, ret);
	KUNIT_EXPECT_EQ(test, 0, ctx->md.operation_error);
	KUNIT_EXPECT_EQ(test, -ERANGE, ctx->md.rollback_error);
	KUNIT_EXPECT_EQ(test, 0, ctx->md.power_off_error);
	KUNIT_EXPECT_EQ(test, 1, ctx->off_count);
	KUNIT_EXPECT_EQ(test, 0x77467882, ctx->mpu_range[MTK_MD1_MPU_FIRST_ID]);
	restore = mtk_md1_test_find(ctx, 0, MTK_MD1_TEST_SMC_SET,
				     0, 0, 0x68000004);
	KUNIT_EXPECT_EQ(test, -1, restore);
	KUNIT_EXPECT_EQ(test, ctx->initial_mpu_range[MTK_MD1_MPU_SHARED_ID],
			ctx->mpu_range[MTK_MD1_MPU_SHARED_ID]);
}

static void mtk_md1_stage_unknown_smc_read_test(struct kunit *test)
{
	struct mtk_md1_test *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	u32 value = 0x12345678;
	int ret;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx);
	mtk_md1_test_init(ctx);
	ret = mtk_md1_smc_read32(&ctx->md, 0xdead, &value);
	KUNIT_EXPECT_EQ(test, -EIO, ret);
	KUNIT_EXPECT_EQ(test, 0x12345678, value);
	KUNIT_EXPECT_GE(test, mtk_md1_test_find(ctx, 0, MTK_MD1_TEST_SMC_READ,
						0xdead, 0, 0), 0);
}

static void mtk_md1_stage_rails_failure_test(struct kunit *test)
{
	struct mtk_md1_test *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	int ret;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx);
	mtk_md1_test_init(ctx);
	ctx->rails_error = -EIO;
	mtk_md1_test_params(true);
	ret = mtk_md1_stage_c(&ctx->md);
	mtk_md1_test_params(false);
	KUNIT_EXPECT_EQ(test, -EIO, ret);
	KUNIT_EXPECT_EQ(test, 1, ctx->rails_count);
	KUNIT_EXPECT_EQ(test, 0, ctx->mtcmos_count);
	KUNIT_EXPECT_EQ(test, 1, ctx->off_count);
	KUNIT_EXPECT_EQ(test, 0, ctx->md.rollback_error);
	KUNIT_EXPECT_EQ(test, 0, ctx->md.power_off_error);
	mtk_md1_test_expect_restored(test, ctx);
}

static void mtk_md1_stage_mtcmos_failure_test(struct kunit *test)
{
	struct mtk_md1_test *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	int ret;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx);
	mtk_md1_test_init(ctx);
	ctx->mtcmos_error = -EIO;
	mtk_md1_test_params(true);
	ret = mtk_md1_stage_c(&ctx->md);
	mtk_md1_test_params(false);
	KUNIT_EXPECT_EQ(test, -EIO, ret);
	KUNIT_EXPECT_EQ(test, 1, ctx->rails_count);
	KUNIT_EXPECT_EQ(test, 1, ctx->mtcmos_count);
	KUNIT_EXPECT_EQ(test, 0, ctx->map_count);
	KUNIT_EXPECT_EQ(test, 1, ctx->off_count);
	KUNIT_EXPECT_EQ(test, 0, ctx->md.rollback_error);
	mtk_md1_test_expect_restored(test, ctx);
}

static void mtk_md1_stage_map_failure_test(struct kunit *test)
{
	struct mtk_md1_test *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	int ret;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx);
	mtk_md1_test_init(ctx);
	ctx->map_pll_error = -EIO;
	mtk_md1_test_params(true);
	ret = mtk_md1_stage_c(&ctx->md);
	mtk_md1_test_params(false);
	KUNIT_EXPECT_EQ(test, -EIO, ret);
	KUNIT_EXPECT_EQ(test, 1, ctx->map_count);
	KUNIT_EXPECT_EQ(test, 0, ctx->unmap_count);
	KUNIT_EXPECT_EQ(test, 1, ctx->off_count);
	KUNIT_EXPECT_EQ(test, -1, mtk_md1_test_find(ctx, 0, MTK_MD1_TEST_SMC_SET,
						    0xb7460000, 0xb882ffff,
						    0x6816db44));
	mtk_md1_test_expect_restored(test, ctx);
}

static void mtk_md1_stage_power_failure_test(struct kunit *test)
{
	struct mtk_md1_test *ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	int ret;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx);
	mtk_md1_test_init(ctx);
	ctx->power_off_error = -EAGAIN;
	mtk_md1_test_params(true);
	ret = mtk_md1_stage_c(&ctx->md);
	mtk_md1_test_params(false);
	KUNIT_EXPECT_EQ(test, -EAGAIN, ret);
	KUNIT_EXPECT_EQ(test, 0, ctx->md.operation_error);
	KUNIT_EXPECT_EQ(test, 0, ctx->md.rollback_error);
	KUNIT_EXPECT_EQ(test, -EAGAIN, ctx->md.power_off_error);
	mtk_md1_test_expect_restored(test, ctx);
}

static struct kunit_case mtk_md1_test_cases[] = {
	KUNIT_CASE(mtk_md1_image_parser_test),
	KUNIT_CASE(mtk_md1_image_reject_test),
	KUNIT_CASE(mtk_md1_stage_disabled_test),
	KUNIT_CASE(mtk_md1_stage_sequence_test),
	KUNIT_CASE(mtk_md1_stage_readback_failure_test),
	KUNIT_CASE(mtk_md1_stage_read_callback_failure_test),
	KUNIT_CASE(mtk_md1_stage_deep_failure_test),
	KUNIT_CASE(mtk_md1_stage_smc_failure_test),
	KUNIT_CASE(mtk_md1_stage_mpu_readback_failure_test),
	KUNIT_CASE(mtk_md1_stage_rollback_failure_test),
	KUNIT_CASE(mtk_md1_stage_non4g_restore_test),
	KUNIT_CASE(mtk_md1_stage_invalid_old_range_test),
	KUNIT_CASE(mtk_md1_stage_unknown_smc_read_test),
	KUNIT_CASE(mtk_md1_stage_rails_failure_test),
	KUNIT_CASE(mtk_md1_stage_mtcmos_failure_test),
	KUNIT_CASE(mtk_md1_stage_map_failure_test),
	KUNIT_CASE(mtk_md1_stage_power_failure_test),
	{}
};

static struct kunit_suite mtk_md1_test_suite = {
	.name = "mt6797-md1",
	.test_cases = mtk_md1_test_cases,
};
kunit_test_suite(mtk_md1_test_suite);
#endif

MODULE_DESCRIPTION("MediaTek MT6797 MD1 resource and bounded power foundations");
MODULE_LICENSE("GPL");
