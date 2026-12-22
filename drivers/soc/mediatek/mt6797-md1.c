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
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/io.h>
#include <linux/ioport.h>
#include <linux/jiffies.h>
#include <linux/kthread.h>
#include <linux/ktime.h>
#include <linux/mfd/syscon.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/poll.h>
#include <linux/random.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/remoteproc.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/wait.h>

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
	"infra-cldma",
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
	u32 dsp_offset, dsp_size;
	u32 arm7_offset, arm7_size;
	u32 domain_attr[3];	/* AP, MD, MD hardware */
};

/*
 * What the modem asks the AP about each SIM hot-plug interrupt, in the order of
 * the query types (vendor eccci/port_rpc.h:171-177).
 */
enum {
	MTK_MD1_SIM_EINT_NUMBER,
	MTK_MD1_SIM_DEBOUNCE_MS,
	MTK_MD1_SIM_POLARITY,
	MTK_MD1_SIM_SENSITIVITY,
	MTK_MD1_SIM_SOCKET_TYPE,
	MTK_MD1_SIM_DEDICATED,
	MTK_MD1_SIM_SOURCE_PIN,
	MTK_MD1_SIM_ATTRS,
};

/* vendor eccci/port_rpc.c:178-181. */
#define MTK_MD1_SIMS			4

struct mtk_md1_sim {
	bool present;
	u8 valid;			/* one bit per attribute */
	s32 value[MTK_MD1_SIM_ATTRS];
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
	struct mtk_md1_mpu_undo mpu_undo[8];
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
	struct mtk_md1_boot *boot;
	struct rproc *rproc;
	struct mtk_md1_sim sim[MTK_MD1_SIMS];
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
	info->dsp_offset = le32_to_cpu(hdr.dsp_img_offset);
	info->dsp_size = le32_to_cpu(hdr.dsp_img_size);
	info->arm7_offset = le32_to_cpu(hdr.arm7_img_offset);
	info->arm7_size = le32_to_cpu(hdr.arm7_img_size);
	/* vendor ccci_platform.c: indexed by MD1, MD3 and MDHW. */
	for (i = 0; i < ARRAY_SIZE(info->domain_attr); i++)
		info->domain_attr[i] = le32_to_cpu(hdr.domain_attr[i]);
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
	dev_info(md->dev, "0x10001f0c (SRCCLKENA/wake) is %#x\n",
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
	/* The PSCI 0.2 firmware gives the arm_smccc_1_1 calls no conduit */
	arm_smccc_smc(function, arg0, arg1, arg2, 0, 0, 0, 0, res);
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
	if (readback == new)
		return 0;
	if (md->dev)
		dev_err(md->dev, "register %#x: wrote %#x, reads %#x\n",
			addr, new, readback);
	return -EIO;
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

static int mtk_md1_get_apmixed(struct mtk_md1 *md)
{
	struct device_node *np;
	struct regmap *map;

	if (md->apmixed)
		return 0;

	np = of_find_compatible_node(NULL, NULL, "mediatek,mt6797-apmixedsys");
	if (!np)
		return -ENODEV;
	/* A clock controller, not a syscon. */
	map = device_node_to_regmap(np);
	of_node_put(np);
	if (IS_ERR(map))
		return PTR_ERR(map);
	md->apmixed = map;

	return 0;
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
	if (mtk_md1_pll) {
		ret = mtk_md1_get_apmixed(md);
		if (ret)
			goto unlock;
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

/*
 * Staged boot up to handshake 2.  Writing "start" to the remoteproc runs the
 * stages up to the stage= parameter and holds there; "stop" (or unbind) undoes
 * them.  CLDMA is polled and no interrupt is requested.  RPC requests are
 * answered here and the file service channel is handed to user space.  There
 * is no AT, data or SIM channel: nothing here asks the modem to register or
 * transmit.
 *
 * "vendor" below is MediaTek's 3.18 kernel, drivers/misc/mediatek/.
 */

enum mtk_md1_boot_stage {
	MTK_MD1_BOOT_CHECK = 1,
	MTK_MD1_BOOT_MEMORY,
	MTK_MD1_BOOT_POWER,
	MTK_MD1_BOOT_RELEASE,
	MTK_MD1_BOOT_HS1,
	MTK_MD1_BOOT_HS2,
};

static const char * const mtk_md1_stage_names[] = {
	"none", "check", "memory", "power", "release", "HS1", "HS2",
};

static int mtk_md1_stage;
module_param_named(stage, mtk_md1_stage, int, 0644);
MODULE_PARM_DESC(stage,
		 "highest boot stage a remoteproc start may run: 0 none (default), 1 check, 2 memory, 3 power, 4 release, 5 HS1, 6 HS2");

static bool mtk_md1_trust_lk_image;
module_param_named(trust_lk_image, mtk_md1_trust_lk_image, bool, 0444);
MODULE_PARM_DESC(trust_lk_image,
		 "continue when the image the bootloader loaded differs from the firmware file");

#define MTK_MD1_FW_IMG		"mediatek/mt6797/md1img.bin"
#define MTK_MD1_FW_DSP		"mediatek/mt6797/md1dsp.bin"
#define MTK_MD1_FW_ARM7		"mediatek/mt6797/md1arm7.bin"

/* AP-MD1 and MD1-MD3 halves of the 6 MiB shared reservation. */
#define MTK_MD1_SMEM_TOTAL	0x600000
#define MTK_MD1_SMEM_SIZE	0x200000
/* vendor eccci/mt6797/ccci_config.h: exception area, then runtime data. */
#define MTK_MD1_SMEM_RUNTIME	0x10000
#define MTK_MD1_RT_SIZE		0x800

/* vendor eccci/mt6797/cldma_platform.c:60-99. */
#define MTK_MD1_INFRA_PD_RST_SET	0x120
#define MTK_MD1_INFRA_PD_RST_CLR	0x124
#define MTK_MD1_INFRA_AO_RST_SET	0x140
#define MTK_MD1_INFRA_AO_RST_CLR	0x144
#define MTK_MD1_PD_RST_CLDMA		BIT(13)
#define MTK_MD1_AO_RST_CLDMA		BIT(4)

/* vendor cldma_platform.c md_cd_power_on(): 0x10001f0c with MD3 configured. */
#define MTK_MD1_SRCCLKENA_MASK	0xbb
#define MTK_MD1_SRCCLKENA_VALUE	0x29

/* vendor cldma_platform.h:30,37,202 and modem_reg_base.h:26,45-47. */
#define MTK_MD1_MD_WDT		0x200f0100
#define MTK_MD1_MD_WDT_OFF	0x55000008
#define MTK_MD1_L1_WDT		0x26010000
#define MTK_MD1_L1_WDT_OFF	0x2200
#define MTK_MD1_EMI_STEP_BUS	(0x20060000 + 0xc4)
#define MTK_MD1_EMI_STEP_L1	(0x260f0000 + 0x220)
#define MTK_MD1_BOOT_VECTOR_EN	0x20000024
#define MTK_MD1_BOOT_STATS	0x10201300

/* vendor eccci/mt6797/cldma_reg.h, AO (0x10014000) and PDN (0x10219000). */
#define MTK_CLDMA_UL_START_BK(q)	(0x804 + 4 * (q))
#define MTK_CLDMA_SO_CFG		0xa04
#define MTK_CLDMA_SO_CHECKSUM		0xa74
#define MTK_CLDMA_SO_START_ADDR(q)	(0xa78 + 4 * (q))
#define MTK_CLDMA_SO_STATUS		0xab8
#define MTK_CLDMA_DEBUG_ID_EN		0xac8
#define MTK_CLDMA_BUS_CFG		0xc90
#define MTK_CLDMA_UL_START_ADDR(q)	(0x04 + 4 * (q))
#define MTK_CLDMA_UL_STATUS		0x50
#define MTK_CLDMA_UL_START_CMD		0x54
#define MTK_CLDMA_UL_RESUME_CMD		0x58
#define MTK_CLDMA_UL_STOP_CMD		0x5c
#define MTK_CLDMA_UL_ERROR		0x60
#define MTK_CLDMA_UL_CFG		0x74
#define MTK_CLDMA_HPQR			0x118
#define MTK_CLDMA_UL_CHECKSUM		0x140
#define MTK_CLDMA_SO_ERROR		0x300
#define MTK_CLDMA_SO_START_CMD		0x3bc
#define MTK_CLDMA_SO_RESUME_CMD		0x3c0
#define MTK_CLDMA_SO_STOP_CMD		0x3c4

/* vendor eccci/mt6797/ccci_platform.c:938 ccci_reset_ccif_hw(). */
#define MTK_CCIF_BUSY		0x04
#define MTK_CCIF_TCHNUM		0x0c
#define MTK_CCIF_ACK		0x14
#define MTK_CCIF_SRAM		0x100
#define MTK_CCIF_SRAM_SIZE	0x200

/* Control is queue 0, FS/RPC queue 1, both ways (vendor eccci/port_cfg.c). */
#define MTK_MD1_RXQ		2
#define MTK_MD1_TXQ		2
#define MTK_MD1_RXD		4
#define MTK_MD1_QMASK		GENMASK(MTK_MD1_RXQ - 1, 0)
/* vendor ccci_bm.h: SKB_4K. */
#define MTK_MD1_BUF		3584

/* vendor modem_cldma.h:258-285. */
#define MTK_MD1_GPD_HWO		BIT(0)
#define MTK_MD1_GPD_RX_INIT	0x81
#define MTK_MD1_GPD_TX_INIT	0x80

struct mtk_md1_gpd {
	u8 flags;
	u8 checksum;
	__le16 aux;	/* RX: buffer size.  TX: debug id. */
	__le32 next;
	__le32 data;
	__le16 len;
	__le16 tail;	/* RX: debug id.  TX: ext_len, non_used. */
};

static_assert(sizeof(struct mtk_md1_gpd) == 16);

struct mtk_md1_dma {
	struct mtk_md1_gpd rx[MTK_MD1_RXQ][MTK_MD1_RXD];
	struct mtk_md1_gpd tx[MTK_MD1_TXQ];
	u8 rxbuf[MTK_MD1_RXQ][MTK_MD1_RXD][MTK_MD1_BUF];
	u8 txbuf[MTK_MD1_BUF];
};

/* vendor include/mt-plat/mt_ccci_common.h:78 and eccci/ccci_core.h. */
struct mtk_md1_ccci_header {
	__le32 data[2];
	__le16 channel;
	__le16 seq;
	__le32 reserved;
};

#define MTK_CCCI_CONTROL_RX	0
#define MTK_CCCI_CONTROL_TX	1
/* vendor eccci/ccci_core.h channel numbers, eccci/port_cfg.c:48,65. */
#define MTK_CCCI_FS_RX		14
#define MTK_CCCI_FS_TX		15
#define MTK_CCCI_RPC_RX		32
#define MTK_CCCI_RPC_TX		33
#define MTK_CCCI_TX_CHANNELS	(MTK_CCCI_RPC_TX + 1)
#define MTK_CCCI_SEQ_ASSERT	BIT(15)
#define MTK_CCCI_HS_MAGIC	0x5555ffff
#define MTK_CCCI_MSG_HS		0
#define MTK_CCCI_MSG_EXCEPTION	4
#define MTK_CCCI_MD_PATTERN	0x49434343
#define MTK_CCCI_AP_PATTERN	0x43434349
#define MTK_CCCI_FEATURES	64
/* Control messages to accept while waiting for a handshake one. */
#define MTK_MD1_HS_MSGS		32
/*
 * A handshake wait restarts while file traffic flows, like the vendor's
 * (eccci/ccci_fsm.c:232-235), but not for longer than this.
 */
#define MTK_MD1_HS_MS		10000
#define MTK_MD1_HS_CAP_MS	120000

/*
 * vendor eccci/port_rpc.h:149-151 and :155-162 (status), ccci_ipc_msg_id and
 * port_rpc.c:821,1097 (operations), port_rpc.c:1190 (request slots).
 */
#define MTK_CCCI_RPC_ARGS	6
#define MTK_CCCI_RPC_PARAMS	2048
#define MTK_CCCI_RPC_REPLY	0xffff0000
#define MTK_CCCI_RPC_MAX_SLOT	2
#define MTK_CCCI_RPC_EINT	0x4005
#define MTK_CCCI_RPC_USIM2NFC	0x400a
#define MTK_CCCI_RPC_NO_OP	(-1)
#define MTK_CCCI_RPC_BAD_PARAM	(-2)
#define MTK_CCCI_RPC_BAD_TYPE	(-14)
#define MTK_CCCI_RPC_BAD_NAME	(-15)
#define MTK_CCCI_RPC_REPLY_MAX	64

/* FS request slots in the header's reserved word (INFERRED, ccci-fsd). */
#define MTK_CCCI_FS_SLOTS	5
#define MTK_MD1_FS_QLEN		64
#define MTK_MD1_FS_OPEN		0
#define MTK_MD1_FS_RESET	1

#define MTK_CCCI_NOT_EXIST	0
#define MTK_CCCI_NOT_SUPPORT	1
#define MTK_CCCI_MUST		2
#define MTK_CCCI_OPTIONAL	3
#define MTK_CCCI_BACKWARD	4

struct mtk_md1_md_query {
	__le32 head;
	u8 feature[MTK_CCCI_FEATURES];	/* mask: low nibble, version: high */
	__le32 tail;
};

struct mtk_md1_ap_query {
	__le32 head;
	u8 feature[MTK_CCCI_FEATURES];
	__le32 share_memory_support;
	__le32 ap_rt_addr, ap_rt_size;
	__le32 md_rt_addr, md_rt_size;
	__le32 mpu_start, mpu_size;
	__le32 tail;
};

static_assert(sizeof(struct mtk_md1_md_query) == 72);
static_assert(sizeof(struct mtk_md1_ap_query) == 100);

struct mtk_md1_rt_params {
	u32 smem;	/* AP-MD1 shared memory, MD view */
	u32 md13;	/* MD1-MD3 shared memory, MD view */
	u32 image, image_size;
	u32 random;
	u64 seconds;
};

enum mtk_md1_window {
	MTK_MD1_WIN_AO,
	MTK_MD1_WIN_PDN,
	MTK_MD1_WIN_CCIF_A,
	MTK_MD1_WIN_CCIF_B,
	MTK_MD1_WIN_COUNT,
};

struct mtk_md1_boot {
	const struct firmware *fw;
	struct clk_bulk_data clks[ARRAY_SIZE(mtk_md1_clock_names)];
	void __iomem *win[MTK_MD1_WIN_COUNT];
	struct mtk_md1_dma *dma;
	dma_addr_t dma_handle;
	u8 *smem;
	int old_uv[2];
	unsigned int mpu_used;
	unsigned int rx_next[MTK_MD1_RXQ];
	struct mtk_md1_md_query query;
	struct mutex tx_lock;		/* the transmit side, below */
	bool tx_up;
	unsigned long txq_started;
	u16 tx_seq[MTK_CCCI_TX_CHANNELS];
	bool ready;			/* handshake 2 done */
	struct task_struct *rx_thread;
	u8 *ctrl;			/* control message, rx_thread only */
	u8 *rpc;			/* RPC request, the current poller's */
	struct miscdevice fs;
	struct sk_buff_head fs_rx;
	wait_queue_head_t fs_wait;
	unsigned long fs_flags;
	bool fs_activity;
	u32 lk_loaded;
	bool image_no_map;
	bool active;
	bool clocks_on;
	bool powered;
	bool pll_mapped;
	bool cldma_on;
	bool dead;	/* an undo failed: only a reboot is safe */
};

/* vendor emi_mpu.h:17-78: one range and one attribute register per region. */
static u32 mtk_md1_mpu_range_reg(unsigned int region)
{
	return 0x160 + region / 8 * 0x100 + region % 8 * 8;
}

static u32 mtk_md1_mpu_attr_reg(unsigned int region)
{
	return 0x1a0 + region / 8 * 0x100 + region % 4 * 8 +
	       (region % 8 >= 4 ? 4 : 0);
}

/*
 * The five CHECK_HEADER regions and their EMI MPU region ids and defaults,
 * vendor eccci/mt6797/ccci_platform.c (MPU_ATTR_DEFAULT, header parser).
 */
static const struct {
	u8 id;
	u8 def[8];
} mtk_md1_mpu_header[MTK_MD1_REGION_COUNT] = {
	{ 11, { 4, 4, 5, 5, 5, 5, 5, 4 } },	/* ROM and DSP */
	{ 12, { 4, 0, 5, 5, 5, 5, 5, 4 } },	/* MCU RW, HW RO */
	{ 13, { 4, 4, 5, 5, 5, 5, 5, 0 } },	/* MCU RO, HW RW */
	{ 10, { 4, 0, 5, 5, 5, 5, 5, 0 } },	/* MCU RW, HW RW */
	{ 14, { 4, 0, 5, 5, 5, 5, 5, 4 } },	/* RW */
};

/* The header may override domains 0 (AP), 1 (MD) and 7 (MD hardware). */
static u32 mtk_md1_header_attr(const struct mtk_md1_image_info *image,
			       unsigned int index)
{
	static const u8 domain[] = { 0, 1, 7 };
	u32 attr = 0;
	unsigned int d, i;

	for (d = 0; d < 8; d++) {
		u32 perm = mtk_md1_mpu_header[index].def[d];

		for (i = 0; i < ARRAY_SIZE(domain); i++) {
			u32 value = (image->domain_attr[i] >> (4 * index)) & 0xf;

			if (domain[i] == d && value <= 5)
				perm = value;
		}
		attr |= perm << (3 * d);
	}
	return attr;
}

static void mtk_md1_put_feature(u8 **p, unsigned int id, u8 info,
				const void *data, u32 len)
{
	struct {
		u8 id;
		u8 info;
		u8 reserved[2];
		__le32 len;
	} head = { .id = id, .info = info, .len = cpu_to_le32(len) };

	memcpy(*p, &head, sizeof(head));
	*p += sizeof(head);
	if (len)
		memcpy(*p, data, len);
	*p += len;
}

/*
 * vendor eccci/ccci_modem.c config_ap_side_feature() and
 * ccci_md_prepare_runtime_data().  There is no SCP, C2K or CCB here, so CCIF
 * and CCISM shared memory are not offered.  Returns the number of bytes
 * written; out must hold MTK_MD1_RT_SIZE.
 */
static int mtk_md1_build_runtime(const u8 *md_feature,
				 const struct mtk_md1_rt_params *params,
				 u8 *out)
{
	static const u8 ap_feature[MTK_CCCI_FEATURES] = {
		[0] = MTK_CCCI_MUST,		/* boot info */
		[1] = MTK_CCCI_MUST,		/* exception memory */
		[2] = MTK_CCCI_NOT_SUPPORT,	/* CCIF memory */
		[3] = MTK_CCCI_NOT_SUPPORT,	/* smart logging */
		[4] = MTK_CCCI_MUST,		/* MD1-MD3 memory */
		[5] = MTK_CCCI_MUST,		/* DMA remap */
		[6] = MTK_CCCI_NOT_SUPPORT,	/* 32 kHz-less RTC */
		[7] = MTK_CCCI_MUST,		/* random seed */
		[8] = MTK_CCCI_MUST,		/* GPS co-clock */
		[9] = MTK_CCCI_MUST,		/* SBP id */
		[10] = MTK_CCCI_MUST,		/* CCCI options */
		[11] = MTK_CCCI_MUST,		/* wall clock */
		[12] = MTK_CCCI_MUST,		/* C2K */
		[13] = MTK_CCCI_OPTIONAL,	/* image address */
		[14] = MTK_CCCI_NOT_SUPPORT,	/* CCISM */
		[15] = MTK_CCCI_NOT_SUPPORT,	/* CCB */
		[16] = MTK_CCCI_NOT_SUPPORT,	/* DHL raw */
		[17] = MTK_CCCI_NOT_SUPPORT,	/* DT netd */
		[18] = MTK_CCCI_NOT_SUPPORT,	/* DT USB */
		[19] = MTK_CCCI_MUST,		/* EE after EPOF */
		[20] = MTK_CCCI_MUST,		/* CCMNI MTU */
		[21] = MTK_CCCI_NOT_SUPPORT,	/* customer value */
		[24] = MTK_CCCI_NOT_SUPPORT,	/* C2K MEID */
	};
	u8 *p = out;
	unsigned int i;

	for (i = 0; i < MTK_CCCI_FEATURES; i++) {
		u8 mask = md_feature[i] & 0xf, version = md_feature[i] >> 4;
		__le32 data[4] = { };
		u32 len = 0;
		u8 info = 0;

		if (mask == MTK_CCCI_MUST && ap_feature[i] < MTK_CCCI_MUST)
			return -EOPNOTSUPP;

		/* Every AP-side version is 0. */
		if (mask == MTK_CCCI_NOT_EXIST || mask == MTK_CCCI_MUST)
			info = md_feature[i];
		else if (mask == MTK_CCCI_OPTIONAL)
			info = !version && ap_feature[i] >= MTK_CCCI_MUST ?
			       MTK_CCCI_MUST : MTK_CCCI_NOT_SUPPORT;
		else if (mask == MTK_CCCI_BACKWARD)
			info = MTK_CCCI_MUST;

		if ((info & 0xf) == MTK_CCCI_MUST) {
			len = 16;
			switch (i) {
			case 0:		/* channel, start id 0: normal boot */
				data[0] = cpu_to_le32(MTK_CCCI_CONTROL_RX);
				break;
			case 1:
				data[0] = cpu_to_le32(params->smem);
				data[1] = cpu_to_le32(MTK_MD1_SMEM_RUNTIME);
				len = 8;
				break;
			case 4:
				data[0] = cpu_to_le32(params->md13);
				data[1] = cpu_to_le32(MTK_MD1_SMEM_SIZE);
				len = 8;
				break;
			case 7:
				data[0] = cpu_to_le32(params->random);
				break;
			case 10:	/* sequence check and MD polling */
				data[0] = cpu_to_le32(BIT(0) | BIT(1));
				break;
			case 11:	/* UTC */
				data[0] = cpu_to_le32(lower_32_bits(params->seconds));
				data[1] = cpu_to_le32(upper_32_bits(params->seconds));
				break;
			case 13:
				data[0] = cpu_to_le32(params->image);
				data[1] = cpu_to_le32(params->image_size);
				len = 8;
				break;
			case 20:	/* receive buffer minus CCCI header */
				data[0] = cpu_to_le32(MTK_MD1_BUF -
						      sizeof(struct mtk_md1_ccci_header));
				len = 4;
				break;
			default:	/* 5, 8, 9, 12, 19: all zero */
				break;
			}
		}
		mtk_md1_put_feature(&p, i, info, data, len);
	}
	return p - out;
}

static int mtk_md1_poke(struct mtk_md1 *md, phys_addr_t addr, u32 value)
{
	void __iomem *va = ioremap(addr, 4);

	if (!va)
		return -ENOMEM;
	dev_info(md->dev, "write %pa = %#x\n", &addr, value);
	writel(value, va);
	iounmap(va);
	return 0;
}

static void mtk_md1_log_hw(struct mtk_md1 *md)
{
	static const struct {
		const char *name;
		u32 addr;
	} regs[] = {
		{ "PWR_STATUS", MTK_MD1_SPM_BASE + MTK_MD1_PWR_STATUS },
		{ "PWR_STATUS_2ND", MTK_MD1_SPM_BASE + MTK_MD1_PWR_STATUS_2ND },
		{ "MDBSI_CON", MTK_MD1_SPM_BASE + MTK_MD1_MDBSI_CON },
		{ "infra LPAE", MTK_MD1_INFRA_BASE + MTK_MD1_INFRA_LPAE },
		{ "infra SRCCLKENA", MTK_MD1_INFRA_BASE + MTK_MD1_SRCCLKENA_TRAP },
		{ "bank0 map0", MTK_MD1_INFRA_BASE + MTK_MD1_BANK0_MAP0 },
		{ "bank0 map1", MTK_MD1_INFRA_BASE + MTK_MD1_BANK0_MAP1 },
		{ "bank4 map0", MTK_MD1_INFRA_BASE + MTK_MD1_BANK4_MAP0 },
		{ "bank4 map1", MTK_MD1_INFRA_BASE + MTK_MD1_BANK4_MAP1 },
	};
	unsigned int i;
	u32 value, attr;

	for (i = 0; i < ARRAY_SIZE(regs); i++)
		if (!md->ops->read32(md, regs[i].addr, &value))
			dev_info(md->dev, "%s = %#010x\n", regs[i].name, value);

	for (i = 7; i <= 14; i++) {
		if (i == 8)
			continue;
		if (mtk_md1_smc_read32(md, mtk_md1_mpu_range_reg(i), &value) ||
		    mtk_md1_smc_read32(md, mtk_md1_mpu_attr_reg(i), &attr))
			dev_warn(md->dev, "EMI MPU region %u unreadable\n", i);
		else
			dev_info(md->dev, "EMI MPU region %u: range %#010x attr %#010x\n",
				 i, value, attr);
	}

	for (i = 0; i < ARRAY_SIZE(md->rails); i++)
		dev_info(md->dev, "%s: enabled %d, %d uV\n", md->rails[i].supply,
			 regulator_is_enabled(md->rails[i].consumer),
			 regulator_get_voltage(md->rails[i].consumer));
}

/* The bootloader names its reservations mblock-N-ccci and gives no phandle. */
static struct reserved_mem *mtk_md1_find_ccci(struct mtk_md1 *md,
					      u64 min, u64 max, u64 align)
{
	struct reserved_mem *found = NULL, *rmem;
	struct device_node *parent;

	parent = of_find_node_by_path("/reserved-memory");
	if (!parent)
		return NULL;
	for_each_available_child_of_node_scoped(parent, child) {
		if (!strstr(of_node_full_name(child), "ccci"))
			continue;
		rmem = of_reserved_mem_lookup(child);
		if (!rmem || rmem->size < min || rmem->size > max ||
		    !IS_ALIGNED(rmem->base, align))
			continue;
		if (found) {
			dev_err(md->dev, "more than one ccci reservation of %#llx bytes\n",
				min);
			found = NULL;
			break;
		}
		found = rmem;
	}
	of_node_put(parent);
	return found;
}

/*
 * Copy a partition payload to the image reservation, or with write false only
 * compare the first len bytes of it.  Only sizes and offsets are logged.
 */
static int mtk_md1_image(struct mtk_md1 *md, const char *name,
			 const struct firmware *fw, u32 offset, u32 len,
			 bool write)
{
	const u8 *payload;
	size_t size, i;
	u8 *va;
	int ret;

	ret = mtk_md1_image_payload(fw->data, fw->size, &payload, &size);
	if (ret)
		return ret;
	if (len && len < size)
		size = len;
	if (!size || offset >= md->image.mem_size ||
	    size > md->image.mem_size - offset)
		return -EINVAL;

	va = memremap(md->image_mem->base + offset, size,
		      write ? MEMREMAP_WC : MEMREMAP_WB);
	if (!va)
		return -ENOMEM;
	if (write) {
		memcpy(va, payload, size);
		dev_info(md->dev, "%s: loaded %#zx bytes at +%#x\n", name, size,
			 offset);
	} else if (memcmp(va, payload, size)) {
		for (i = 0; va[i] == payload[i]; i++)
			;
		dev_warn(md->dev, "%s: memory at +%#x differs from the file, first at %#zx of %#zx\n",
			 name, offset, i, size);
		ret = -EILSEQ;
	} else {
		dev_info(md->dev, "%s: %#zx bytes at +%#x match\n", name, size,
			 offset);
	}
	memunmap(va);
	return ret;
}

static int mtk_md1_images(struct mtk_md1 *md, bool write)
{
	const struct {
		const char *name;
		u32 offset, len;
	} extra[] = {
		{ MTK_MD1_FW_DSP, md->image.dsp_offset, md->image.dsp_size },
		{ MTK_MD1_FW_ARM7, md->image.arm7_offset, md->image.arm7_size },
	};
	unsigned int i;
	int ret, error;

	error = mtk_md1_image(md, "md1img", md->boot->fw, 0,
			      md->image.image_size, write);
	for (i = 0; i < ARRAY_SIZE(extra); i++) {
		const struct firmware *fw;

		if (!extra[i].offset)
			continue;
		ret = request_firmware(&fw, extra[i].name, md->dev);
		if (!ret) {
			ret = mtk_md1_image(md, extra[i].name, fw,
					    extra[i].offset, extra[i].len, write);
			release_firmware(fw);
		}
		if (ret && !error)
			error = ret;
	}
	/* Order the image before anything the modem side can observe. */
	wmb();
	return error;
}

static int mtk_md1_boot_check(struct mtk_md1 *md)
{
	struct mtk_md1_boot *boot = md->boot;
	const u8 *payload;
	size_t size;
	u32 range;
	int ret;

	ret = mtk_md1_image_payload(boot->fw->data, boot->fw->size, &payload, &size);
	if (!ret)
		ret = mtk_md1_parse_check_header(payload, size, &md->image);
	if (ret) {
		dev_err(md->dev, "invalid MD1 image\n");
		return ret;
	}
	md->image_valid = true;
	dev_info(md->dev, "image: memory %#x, raw %#x, DSP +%#x %#x, ARM7 +%#x %#x\n",
		 md->image.mem_size, md->image.image_size, md->image.dsp_offset,
		 md->image.dsp_size, md->image.arm7_offset, md->image.arm7_size);

	mtk_md1_log_hw(md);

	if (!md->image_mem)
		md->image_mem = mtk_md1_find_ccci(md, md->image.mem_size, U64_MAX,
						  MTK_MD1_REMAP_BANK_SIZE);
	if (!md->shared_mem)
		md->shared_mem = mtk_md1_find_ccci(md, MTK_MD1_SMEM_TOTAL,
						   MTK_MD1_SMEM_TOTAL,
						   MTK_MD1_MPU_ALIGN);
	if (!md->image_mem || !md->shared_mem ||
	    md->image_mem->size < md->image.mem_size ||
	    !IS_ALIGNED(md->image_mem->base, MTK_MD1_REMAP_BANK_SIZE) ||
	    md->shared_mem->size != MTK_MD1_SMEM_TOTAL) {
		dev_err(md->dev, "no usable MD1 image and shared reservations\n");
		return -ENODEV;
	}
	boot->image_no_map = region_intersects(md->image_mem->base,
					       md->image_mem->size,
					       IORESOURCE_SYSTEM_RAM,
					       IORES_DESC_NONE) == REGION_DISJOINT;
	dev_info(md->dev, "image reservation %pa+%pa (%s), shared %pa+%pa\n",
		 &md->image_mem->base, &md->image_mem->size,
		 boot->image_no_map ? "no-map" : "mapped",
		 &md->shared_mem->base, &md->shared_mem->size);

	ret = mtk_md1_check_initial_off(md);
	if (ret)
		return ret;

	/* The bootloader protects the ROM region only when it loaded MD1. */
	ret = mtk_md1_smc_read32(md, mtk_md1_mpu_range_reg(11), &range);
	if (ret)
		return ret;
	boot->lk_loaded = range;
	dev_info(md->dev, "bootloader %s MD1\n", range ? "loaded" : "did not load");
	if (range)
		mtk_md1_images(md, false);	/* stage 2 decides */
	return 0;
}

/* Save a region in the next undo slot and program it. */
static int mtk_md1_boot_protect(struct mtk_md1 *md, unsigned int region,
				phys_addr_t start, u64 size, u32 attr)
{
	struct mtk_md1_boot *boot = md->boot;
	int ret;

	if (boot->mpu_used == ARRAY_SIZE(md->mpu_undo))
		return -ENOSPC;
	ret = mtk_md1_mpu_request(md, &md->mpu_undo[boot->mpu_used].request,
				  region, mtk_md1_mpu_range_reg(region),
				  mtk_md1_mpu_attr_reg(region), start,
				  round_up(start + size, MTK_MD1_MPU_ALIGN) - 1,
				  attr);
	if (ret)
		return ret;
	ret = mtk_md1_mpu_program(md, boot->mpu_used++);
	dev_info(md->dev, "EMI MPU region %u: %pa size %#llx attr %#x: %d\n",
		 region, &start, size, attr, ret);
	return ret;
}

static int mtk_md1_boot_protect_header(struct mtk_md1 *md, unsigned int index,
				       u32 attr)
{
	return mtk_md1_boot_protect(md, mtk_md1_mpu_header[index].id,
				    md->image_mem->base +
				    md->image.region[index].offset,
				    md->image.region[index].size, attr);
}

static int mtk_md1_boot_memory(struct mtk_md1 *md)
{
	struct mtk_md1_boot *boot = md->boot;
	phys_addr_t smem = md->shared_mem->base;
	u32 translated, selector;
	unsigned int i;
	int ret;

	ret = md->ops->read32(md, MTK_MD1_INFRA_BASE + MTK_MD1_INFRA_LPAE,
			      &selector);
	if (ret)
		return ret;
	md->plan.emi_offset = selector & MTK_MD1_DDR_4GB_SUPPORT ?
			      0 : MTK_MD1_DRAM_OFFSET;

	ret = mtk_md1_translate_address(md, md->image_mem->base, &translated);
	if (!ret)
		ret = mtk_md1_pack_remap(translated, &md->plan.remap[0]);
	if (!ret)
		ret = mtk_md1_translate_address(md, round_down(smem, MTK_MD1_REMAP_BANK_SIZE),
						&translated);
	if (!ret)
		ret = mtk_md1_pack_remap(translated, &md->plan.remap[2]);
	if (ret)
		return ret;

	if (region_intersects(smem, MTK_MD1_SMEM_TOTAL, IORESOURCE_SYSTEM_RAM,
			      IORES_DESC_NONE) != REGION_DISJOINT) {
		dev_err(md->dev, "shared reservation must be no-map\n");
		return -EINVAL;
	}
	boot->smem = memremap(smem, 2 * MTK_MD1_SMEM_SIZE, MEMREMAP_WC);
	if (!boot->smem)
		return -ENOMEM;
	memset(boot->smem, 0, 2 * MTK_MD1_SMEM_SIZE);

	if (boot->lk_loaded) {
		ret = mtk_md1_images(md, false);
		if (ret == -EILSEQ && mtk_md1_trust_lk_image)
			ret = 0;
		if (ret)
			return ret;
	} else {
		/* Never write where another owner has set up protection. */
		for (i = 1; i < MTK_MD1_REGION_COUNT; i++) {
			unsigned int reg = mtk_md1_mpu_range_reg(mtk_md1_mpu_header[i].id);
			u32 range;

			ret = mtk_md1_smc_read32(md, reg, &range);
			if (ret)
				return ret;
			if (range)
				return -EBUSY;
		}
		if (!boot->image_no_map) {
			dev_err(md->dev, "loading needs a no-map image reservation\n");
			return -EINVAL;
		}
		ret = mtk_md1_images(md, true);
		if (ret)
			return ret;
	}

	/* vendor ccci_platform.c ccci_set_mem_remap(): INFRA 0x1300..0x1314. */
	for (i = 0; i < 2; i++) {
		ret = mtk_md1_change32(md, MTK_MD1_INFRA_BASE + MTK_MD1_BANK0_MAP0 + 4 * i,
				       U32_MAX, md->plan.remap[i]);
		if (!ret)
			ret = mtk_md1_change32(md, MTK_MD1_INFRA_BASE +
					       MTK_MD1_BANK4_MAP0 + 4 * i,
					       U32_MAX, md->plan.remap[2 + i]);
		if (ret)
			return ret;
	}

	ret = mtk_md1_boot_protect(md, MTK_MD1_MPU_SHARED_ID, smem,
				   MTK_MD1_SMEM_SIZE,
				   MTK_MD1_MPU_SHARED_PERMISSION);
	/* The bootloader has already done regions 10-12 and 14 itself. */
	for (i = 0; !ret && !boot->lk_loaded && i < MTK_MD1_REGION_COUNT; i++) {
		u32 attr = mtk_md1_header_attr(&md->image, i);

		if (mtk_md1_mpu_header[i].id != MTK_MD1_MPU_FIRST_ID)
			ret = mtk_md1_boot_protect_header(md, i, attr);
	}
	return ret;
}

/* vendor eccci/mt6797/ccci_platform.c:938. */
static void mtk_md1_reset_ccif(struct mtk_md1_boot *boot)
{
	void __iomem *a = boot->win[MTK_MD1_WIN_CCIF_A];
	void __iomem *b = boot->win[MTK_MD1_WIN_CCIF_B];
	u32 busy = readl(a + MTK_CCIF_BUSY);
	unsigned int ch;

	for (ch = 0; ch < 16; ch++) {
		if (!(busy & BIT(ch)))
			continue;
		writel(ch, a + MTK_CCIF_TCHNUM);
		writel(ch, b + MTK_CCIF_TCHNUM);
	}
	writel(readl(b + MTK_CCIF_BUSY), a + MTK_CCIF_ACK);
	writel(readl(a + MTK_CCIF_BUSY), b + MTK_CCIF_ACK);
	memset_io(a + MTK_CCIF_SRAM, 0, MTK_CCIF_SRAM_SIZE);
	memset_io(b + MTK_CCIF_SRAM, 0, MTK_CCIF_SRAM_SIZE);
}

static void mtk_md1_reset_cldma(struct mtk_md1 *md)
{
	regmap_write(md->infracfg, MTK_MD1_INFRA_AO_RST_SET, MTK_MD1_AO_RST_CLDMA);
	regmap_write(md->infracfg, MTK_MD1_INFRA_AO_RST_CLR, MTK_MD1_AO_RST_CLDMA);
	regmap_write(md->infracfg, MTK_MD1_INFRA_PD_RST_SET, MTK_MD1_PD_RST_CLDMA);
	regmap_write(md->infracfg, MTK_MD1_INFRA_PD_RST_CLR, MTK_MD1_PD_RST_CLDMA);
}

/* The windows overlap their MD-side neighbours, so map without requesting. */
static int mtk_md1_map_transport(struct mtk_md1 *md)
{
	static const char * const names[MTK_MD1_WIN_COUNT] = {
		"ap-cldma-ao", "ap-cldma-pdn", "ap-ccif", "md-ccif",
	};
	struct platform_device *pdev = to_platform_device(md->dev);
	unsigned int i;

	for (i = 0; i < MTK_MD1_WIN_COUNT; i++) {
		struct resource *res;

		res = platform_get_resource_byname(pdev, IORESOURCE_MEM, names[i]);
		if (!res)
			return -EINVAL;
		md->boot->win[i] = ioremap(res->start, resource_size(res));
		if (!md->boot->win[i])
			return -ENOMEM;
	}
	return 0;
}

static int mtk_md1_boot_power(struct mtk_md1 *md)
{
	static const int target_uv[] = { 1100000, 1000000 };	/* VSRAM, VMODEM */
	static const unsigned int rail[] = { 0, 2 };
	struct mtk_md1_boot *boot = md->boot;
	unsigned int i, pll_undo;
	int ret;

	ret = mtk_md1_map_transport(md);
	if (ret)
		return ret;
	/* Touching CCIF or CLDMA with its clock gated hangs the bus. */
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(boot->clks), boot->clks);
	if (ret)
		return ret;
	boot->clocks_on = true;
	dev_info(md->dev, "power: reset CCIF and CLDMA\n");
	mtk_md1_reset_ccif(boot);
	mtk_md1_reset_cldma(md);

	ret = mtk_md1_get_apmixed(md);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(rail); i++) {
		ret = regulator_get_voltage(md->rails[rail[i]].consumer);
		if (ret < 0)
			return ret;
		boot->old_uv[i] = ret;
	}
	boot->powered = true;
	dev_info(md->dev, "power: rails on\n");
	ret = md->ops->rails_on(md);
	if (ret)
		return ret;
	/* vendor cldma_platform.c:555-577 VOSEL_ON 0x50 and 0x40. */
	for (i = 0; i < ARRAY_SIZE(rail); i++) {
		ret = regulator_set_voltage(md->rails[rail[i]].consumer,
					    target_uv[i], target_uv[i]);
		if (ret)
			return ret;
		dev_info(md->dev, "%s: %d uV, was %d\n", md->rails[rail[i]].supply,
			 regulator_get_voltage(md->rails[rail[i]].consumer),
			 boot->old_uv[i]);
	}
	usleep_range(300, 400);

	dev_info(md->dev, "power: clock buffers\n");
	ret = mtk_md1_enable_rf_clock_buffer(md);
	if (ret)
		return ret;
	dev_info(md->dev, "power: MTCMOS on\n");
	ret = md->ops->mtcmos_on(md);
	if (ret)
		return ret;
	dev_info(md->dev, "power: SRCCLKENA\n");
	ret = mtk_md1_change32(md, MTK_MD1_INFRA_BASE + MTK_MD1_SRCCLKENA_TRAP,
			       MTK_MD1_SRCCLKENA_MASK, MTK_MD1_SRCCLKENA_VALUE);
	if (ret)
		return ret;

	ret = md->ops->map_pll(md);
	if (ret)
		return ret;
	boot->pll_mapped = true;
	dev_info(md->dev, "power: PLL\n");
	pll_undo = md->undo_count;
	ret = mtk_md1_pll_init(md);
	/*
	 * Powering MD1 off resets its own registers, and they must not be
	 * touched after that: keep only the AP-side entries for rollback.
	 */
	for (i = pll_undo; i < md->undo_count; i++)
		if (md->undo[i].addr < 0x20000000)
			md->undo[pll_undo++] = md->undo[i];
	md->undo_count = pll_undo;
	if (ret)
		return ret;

	dev_info(md->dev, "power: watchdogs and EMI step registers\n");
	/* MD1 is powered: its address space is reachable until MTCMOS off. */
	ret = mtk_md1_poke(md, MTK_MD1_MD_WDT, MTK_MD1_MD_WDT_OFF);
	if (!ret)
		ret = mtk_md1_poke(md, MTK_MD1_L1_WDT, MTK_MD1_L1_WDT_OFF);
	if (!ret)
		ret = mtk_md1_poke(md, MTK_MD1_EMI_STEP_BUS, 0x7);
	if (!ret)
		ret = mtk_md1_poke(md, MTK_MD1_EMI_STEP_L1, 0x1);
	if (!ret)
		ret = mtk_md1_poke(md, MTK_MD1_EMI_STEP_L1, 0x81);
	if (ret)
		return ret;

	return mtk_md1_boot_protect_header(md, 2, MTK_MD1_MPU_FIRST_PERMISSION);
}

static void mtk_md1_rpc_put(u8 *out, size_t *off, const void *data, u32 len)
{
	put_unaligned_le32(len, out + *off);
	memset(out + *off + 4, 0, ALIGN(len, 4));
	memcpy(out + *off + 4, data, len);
	*off += 4 + ALIGN(len, 4);
}

/* vendor eccci/port_rpc.c:162-307 get_eint_attr_DTSVal(). */
static int mtk_md1_rpc_eint(const struct mtk_md1_sim *sim, const u8 *name,
			    u32 name_len, u32 type, s32 *value)
{
	size_t len = strnlen(name, name_len);
	char node[] = "MD1_SIM0_HOT_PLUG_EINT";
	unsigned int i;

	if (type >= MTK_MD1_SIM_ATTRS)
		return MTK_CCCI_RPC_BAD_TYPE;
	for (i = 0; i < MTK_MD1_SIMS; i++) {
		node[7] = '1' + i;
		if (!sim[i].present || len != strlen(node) ||
		    memcmp(name, node, len))
			continue;
		if (!(sim[i].valid & BIT(type)))
			return MTK_CCCI_RPC_BAD_TYPE;
		*value = sim[i].value[type];
		return 0;
	}
	return MTK_CCCI_RPC_BAD_NAME;
}

/*
 * Answer one request on the RPC channel.  req is the whole CCCI packet, out
 * holds MTK_CCCI_RPC_REPLY_MAX bytes.  Returns the reply length, or -EINVAL
 * for a request too broken to answer.  Framing and replies are those of
 * vendor eccci/port_rpc.c:1166-1250 and ccci_rpc_work_helper().
 */
static int mtk_md1_rpc_reply(const struct mtk_md1_sim *sim, const u8 *req,
			     size_t len, u8 *out)
{
	struct mtk_md1_ccci_header hdr;
	const size_t params = sizeof(hdr) + 8;
	const u8 *arg[MTK_CCCI_RPC_ARGS];
	u32 arg_len[MTK_CCCI_RPC_ARGS];
	__le32 status, result;
	size_t off = params;
	u32 op, count, i;
	s32 value = 0;
	int ret;

	if (len < params || len > params + MTK_CCCI_RPC_PARAMS)
		return -EINVAL;
	memcpy(&hdr, req, sizeof(hdr));
	op = get_unaligned_le32(req + sizeof(hdr));
	count = get_unaligned_le32(req + sizeof(hdr) + 4);
	if (le32_to_cpu(hdr.reserved) > MTK_CCCI_RPC_MAX_SLOT ||
	    count > MTK_CCCI_RPC_ARGS)
		return -EINVAL;
	for (i = 0; i < count; i++) {
		if (off > len || len - off < 4)
			return -EINVAL;
		arg_len[i] = get_unaligned_le32(req + off);
		off += 4;
		if (arg_len[i] > len - off)
			return -EINVAL;
		arg[i] = req + off;
		off += ALIGN(arg_len[i], 4);
	}

	off = params;
	switch (op) {
	case MTK_CCCI_RPC_EINT:
		if (count < 3 || !arg_len[0] || arg_len[2] < 4)
			ret = MTK_CCCI_RPC_BAD_PARAM;
		else
			ret = mtk_md1_rpc_eint(sim, arg[0], arg_len[0],
					       get_unaligned_le32(arg[2]),
					       &value);
		status = cpu_to_le32(ret);
		result = ret ? status : cpu_to_le32(value);
		mtk_md1_rpc_put(out, &off, &status, sizeof(status));
		mtk_md1_rpc_put(out, &off, &result, sizeof(result));
		count = 2;
		break;
	case MTK_CCCI_RPC_USIM2NFC:
		/* No NFC controller to tell: acknowledge and echo. */
		ret = count == 1 && arg_len[0] ? 0 : MTK_CCCI_RPC_BAD_PARAM;
		status = cpu_to_le32(ret);
		mtk_md1_rpc_put(out, &off, &status, sizeof(status));
		if (ret)
			mtk_md1_rpc_put(out, &off, &status, sizeof(status));
		else
			mtk_md1_rpc_put(out, &off, arg[0], 1);
		count = 2;
		break;
	default:
		status = cpu_to_le32(MTK_CCCI_RPC_NO_OP);
		mtk_md1_rpc_put(out, &off, &status, sizeof(status));
		count = 1;
		break;
	}

	hdr.data[1] = cpu_to_le32(off);
	hdr.channel = cpu_to_le16(MTK_CCCI_RPC_TX);
	memcpy(out, &hdr, sizeof(hdr));
	put_unaligned_le32(op | MTK_CCCI_RPC_REPLY, out + sizeof(hdr));
	put_unaligned_le32(count, out + sizeof(hdr) + 4);
	return off;
}

/*
 * Send one packet, CCCI header first, and wait until the engine has taken it.
 * The sequence number is filled in here: vendor eccci/ccci_modem.h:160-176
 * counts per channel and asks the modem to check it for the control channel,
 * and for FS and RPC only until handshake 2.
 */
static int mtk_md1_send(struct mtk_md1 *md, struct mtk_md1_ccci_header *pkt,
			size_t len)
{
	struct mtk_md1_boot *boot = md->boot;
	unsigned int channel = le16_to_cpu(pkt->channel);
	unsigned int q = channel == MTK_CCCI_CONTROL_TX ? 0 : 1;
	void __iomem *pdn;
	struct mtk_md1_gpd *gpd;
	unsigned int i;
	int ret = 0;
	u16 seq;

	mutex_lock(&boot->tx_lock);
	if (!boot->tx_up) {
		ret = -ENETDOWN;
		goto unlock;
	}
	pdn = boot->win[MTK_MD1_WIN_PDN];
	gpd = &boot->dma->tx[q];
	seq = boot->tx_seq[channel]++ & ~MTK_CCCI_SEQ_ASSERT;
	if (channel == MTK_CCCI_CONTROL_TX || !READ_ONCE(boot->ready))
		seq |= MTK_CCCI_SEQ_ASSERT;
	pkt->seq = cpu_to_le16(seq);
	memcpy(boot->dma->txbuf, pkt, len);
	gpd->len = cpu_to_le16(len);
	gpd->tail = cpu_to_le16(1 << 8);
	/* Buffer and length are visible before ownership moves. */
	dma_wmb();
	gpd->flags = MTK_MD1_GPD_TX_INIT | MTK_MD1_GPD_HWO;
	/* Ownership is visible before the engine is started. */
	wmb();
	/* vendor modem_cldma.c: start a queue once, then resume it. */
	writel(BIT(q), pdn + (__test_and_set_bit(q, &boot->txq_started) ?
			      MTK_CLDMA_UL_RESUME_CMD : MTK_CLDMA_UL_START_CMD));
	readl(pdn + MTK_CLDMA_UL_START_CMD);

	for (i = 0; i < 100; i++) {
		if (!(READ_ONCE(gpd->flags) & MTK_MD1_GPD_HWO))
			goto unlock;
		usleep_range(1000, 2000);
	}
	/* The engine may still read the buffer: send nothing more. */
	boot->tx_up = false;
	dev_err(md->dev, "channel %u message was not sent\n", channel);
	ret = -ETIMEDOUT;
unlock:
	mutex_unlock(&boot->tx_lock);
	return ret;
}

static void mtk_md1_rpc(struct mtk_md1 *md, const u8 *req, size_t len)
{
	__le32 out[MTK_CCCI_RPC_REPLY_MAX / 4];
	int ret;

	ret = mtk_md1_rpc_reply(md->sim, req, len, (u8 *)out);
	if (ret < 0) {
		dev_warn_ratelimited(md->dev, "malformed RPC request, len %zu\n",
				     len);
		return;
	}
	dev_info(md->dev, "RPC op %#x: status %d\n",
		 get_unaligned_le32(req + sizeof(struct mtk_md1_ccci_header)),
		 (s32)get_unaligned_le32((u8 *)out +
					 sizeof(struct mtk_md1_ccci_header) + 12));
	ret = mtk_md1_send(md, (struct mtk_md1_ccci_header *)out, ret);
	if (ret)
		dev_warn(md->dev, "RPC reply not sent: %d\n", ret);
}

/*
 * The file service channel goes to user space, one CCCI packet per read or
 * write.  The WWAN core has no port type for a service the modem calls on the
 * host, and ModemManager must not probe one, so this is a misc device.
 */
static void mtk_md1_fs_rx(struct mtk_md1 *md, const void *data, size_t len)
{
	struct mtk_md1_boot *boot = md->boot;
	struct sk_buff *skb;

	if (skb_queue_len(&boot->fs_rx) >= MTK_MD1_FS_QLEN) {
		dev_warn_ratelimited(md->dev, "FS queue full, request dropped\n");
		return;
	}
	skb = alloc_skb(len, GFP_KERNEL);
	if (!skb)
		return;
	skb_put_data(skb, data, len);
	skb_queue_tail(&boot->fs_rx, skb);
	WRITE_ONCE(boot->fs_activity, true);
	wake_up_interruptible(&boot->fs_wait);
}

static struct mtk_md1_boot *mtk_md1_fs_boot(struct file *file)
{
	return container_of(file->private_data, struct mtk_md1_boot, fs);
}

static int mtk_md1_fs_open(struct inode *inode, struct file *file)
{
	struct mtk_md1_boot *boot = mtk_md1_fs_boot(file);

	if (test_and_set_bit(MTK_MD1_FS_OPEN, &boot->fs_flags))
		return -EBUSY;
	clear_bit(MTK_MD1_FS_RESET, &boot->fs_flags);
	return nonseekable_open(inode, file);
}

static int mtk_md1_fs_release(struct inode *inode, struct file *file)
{
	clear_bit(MTK_MD1_FS_OPEN, &mtk_md1_fs_boot(file)->fs_flags);
	return 0;
}

/* A read of 0 bytes says the modem stopped: forget all open state. */
static ssize_t mtk_md1_fs_read(struct file *file, char __user *buf,
			       size_t count, loff_t *ppos)
{
	struct mtk_md1_boot *boot = mtk_md1_fs_boot(file);
	struct sk_buff *skb;
	ssize_t ret;

	for (;;) {
		if (test_and_clear_bit(MTK_MD1_FS_RESET, &boot->fs_flags))
			return 0;
		skb = skb_dequeue(&boot->fs_rx);
		if (skb)
			break;
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(boot->fs_wait,
					       !skb_queue_empty(&boot->fs_rx) ||
					       test_bit(MTK_MD1_FS_RESET,
							&boot->fs_flags));
		if (ret)
			return ret;
	}
	if (count < skb->len) {
		skb_queue_head(&boot->fs_rx, skb);
		return -EMSGSIZE;
	}
	ret = skb->len;
	if (copy_to_user(buf, skb->data, skb->len))
		ret = -EFAULT;
	consume_skb(skb);
	return ret;
}

static ssize_t mtk_md1_fs_write(struct file *file, const char __user *buf,
				size_t count, loff_t *ppos)
{
	struct mtk_md1_boot *boot = mtk_md1_fs_boot(file);
	struct mtk_md1 *md = dev_get_drvdata(boot->fs.parent);
	struct mtk_md1_ccci_header *pkt;
	int ret;

	if (count < sizeof(*pkt) + 4 || count > MTK_MD1_BUF)
		return -EINVAL;
	pkt = memdup_user(buf, count);
	if (IS_ERR(pkt))
		return PTR_ERR(pkt);
	/* The channel, the length and the sequence number are not user's. */
	pkt->channel = cpu_to_le16(MTK_CCCI_FS_TX);
	pkt->data[1] = cpu_to_le32(count);
	if (le32_to_cpu(pkt->reserved) >= MTK_CCCI_FS_SLOTS)
		ret = -EINVAL;
	else
		ret = mtk_md1_send(md, pkt, count);
	kfree(pkt);
	if (ret)
		return ret;
	WRITE_ONCE(boot->fs_activity, true);
	return count;
}

static __poll_t mtk_md1_fs_poll(struct file *file, poll_table *wait)
{
	struct mtk_md1_boot *boot = mtk_md1_fs_boot(file);
	__poll_t mask = EPOLLOUT | EPOLLWRNORM;

	poll_wait(file, &boot->fs_wait, wait);
	if (!skb_queue_empty(&boot->fs_rx) ||
	    test_bit(MTK_MD1_FS_RESET, &boot->fs_flags))
		mask |= EPOLLIN | EPOLLRDNORM;
	return mask;
}

static const struct file_operations mtk_md1_fs_fops = {
	.owner = THIS_MODULE,
	.open = mtk_md1_fs_open,
	.release = mtk_md1_fs_release,
	.read = mtk_md1_fs_read,
	.write = mtk_md1_fs_write,
	.poll = mtk_md1_fs_poll,
};

static void mtk_md1_rx_arm(struct mtk_md1_gpd *gpd)
{
	gpd->len = 0;
	/* The descriptor is complete before the engine may take it. */
	dma_wmb();
	gpd->flags = MTK_MD1_GPD_RX_INIT;
}

static void mtk_md1_cldma_set(void __iomem *reg, u32 bits)
{
	writel(readl(reg) | bits, reg);
}

/* vendor eccci/modem_cldma.c:1438 cldma_reset() and :1485 cldma_start(). */
static int mtk_md1_cldma_start(struct mtk_md1 *md)
{
	struct mtk_md1_boot *boot = md->boot;
	void __iomem *ao = boot->win[MTK_MD1_WIN_AO];
	void __iomem *pdn = boot->win[MTK_MD1_WIN_PDN];
	struct mtk_md1_dma *dma;
	unsigned int q, i;
	int ret;

	ret = dma_set_mask_and_coherent(md->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;
	dma = dma_alloc_coherent(md->dev, sizeof(*dma), &boot->dma_handle,
				 GFP_KERNEL);
	if (!dma)
		return -ENOMEM;
	boot->dma = dma;

	for (q = 0; q < MTK_MD1_RXQ; q++) {
		boot->rx_next[q] = 0;
		for (i = 0; i < MTK_MD1_RXD; i++) {
			struct mtk_md1_gpd *gpd = &dma->rx[q][i];
			dma_addr_t next = boot->dma_handle +
				offsetof(struct mtk_md1_dma, rx[q][0]) +
				(i + 1) % MTK_MD1_RXD * sizeof(*gpd);

			gpd->aux = cpu_to_le16(MTK_MD1_BUF);
			gpd->next = cpu_to_le32(next);
			gpd->data = cpu_to_le32(boot->dma_handle +
				offsetof(struct mtk_md1_dma, rxbuf[q][i][0]));
			mtk_md1_rx_arm(gpd);
		}
	}
	for (q = 0; q < MTK_MD1_TXQ; q++) {
		dma->tx[q].flags = MTK_MD1_GPD_TX_INIT;
		dma->tx[q].data = cpu_to_le32(boot->dma_handle +
					      offsetof(struct mtk_md1_dma, txbuf));
		dma->tx[q].next = cpu_to_le32(boot->dma_handle +
					      offsetof(struct mtk_md1_dma, tx[q]));
	}

	mtk_md1_cldma_set(ao + MTK_CLDMA_SO_CFG, 0x5);
	mtk_md1_cldma_set(ao + MTK_CLDMA_BUS_CFG, 0x2);
	writel(0, pdn + MTK_CLDMA_HPQR);
	writel(0, pdn + MTK_CLDMA_UL_CHECKSUM);
	writel(0, ao + MTK_CLDMA_SO_CHECKSUM);
	mtk_md1_cldma_set(pdn + MTK_CLDMA_UL_CFG, 0x40);
	mtk_md1_cldma_set(ao + MTK_CLDMA_SO_CFG, 0x40);
	writel(0, ao + MTK_CLDMA_DEBUG_ID_EN);

	for (q = 0; q < MTK_MD1_TXQ; q++) {
		writel(boot->dma_handle + offsetof(struct mtk_md1_dma, tx[q]),
		       pdn + MTK_CLDMA_UL_START_ADDR(q));
		writel(boot->dma_handle + offsetof(struct mtk_md1_dma, tx[q]),
		       ao + MTK_CLDMA_UL_START_BK(q));
	}
	for (q = 0; q < MTK_MD1_RXQ; q++)
		writel(boot->dma_handle + offsetof(struct mtk_md1_dma, rx[q][0]),
		       ao + MTK_CLDMA_SO_START_ADDR(q));
	boot->cldma_on = true;
	writel(MTK_MD1_QMASK, pdn + MTK_CLDMA_SO_START_CMD);
	readl(pdn + MTK_CLDMA_SO_START_CMD);

	mutex_lock(&boot->tx_lock);
	boot->tx_up = true;
	boot->txq_started = 0;
	memset(boot->tx_seq, 0, sizeof(boot->tx_seq));
	mutex_unlock(&boot->tx_lock);
	return 0;
}

static int mtk_md1_cldma_stop(struct mtk_md1 *md)
{
	struct mtk_md1_boot *boot = md->boot;
	void __iomem *ao = boot->win[MTK_MD1_WIN_AO];
	void __iomem *pdn = boot->win[MTK_MD1_WIN_PDN];
	u32 ul, so;
	unsigned int i;

	for (i = 0; i < 1000; i++) {
		writel(MTK_MD1_QMASK, pdn + MTK_CLDMA_UL_STOP_CMD);
		writel(MTK_MD1_QMASK, pdn + MTK_CLDMA_SO_STOP_CMD);
		ul = readl(pdn + MTK_CLDMA_UL_STATUS) & MTK_MD1_QMASK;
		so = readl(ao + MTK_CLDMA_SO_STATUS) & MTK_MD1_QMASK;
		if (!ul && !so)
			break;
		usleep_range(100, 200);
	}
	/* Reset in any case, then check that nothing is still running. */
	mtk_md1_reset_cldma(md);
	ul = readl(pdn + MTK_CLDMA_UL_STATUS) & MTK_MD1_QMASK;
	so = readl(ao + MTK_CLDMA_SO_STATUS) & MTK_MD1_QMASK;
	if (ul || so) {
		dev_err(md->dev, "CLDMA still active (UL %#x, SO %#x): leaking its buffers\n",
			ul, so);
		return -EBUSY;
	}
	boot->cldma_on = false;
	return 0;
}

static void mtk_md1_log_link(struct mtk_md1 *md)
{
	struct mtk_md1_boot *boot = md->boot;
	void __iomem *stats = ioremap(MTK_MD1_BOOT_STATS, 8);

	if (stats) {
		dev_info(md->dev, "BOOT_STATS %#010x %#010x\n", readl(stats),
			 readl(stats + 4));
		iounmap(stats);
	}
	if (!boot->cldma_on)
		return;
	dev_info(md->dev, "CLDMA UL status %#x error %#x, SO status %#x error %#x\n",
		 readl(boot->win[MTK_MD1_WIN_PDN] + MTK_CLDMA_UL_STATUS),
		 readl(boot->win[MTK_MD1_WIN_PDN] + MTK_CLDMA_UL_ERROR),
		 readl(boot->win[MTK_MD1_WIN_AO] + MTK_CLDMA_SO_STATUS),
		 readl(boot->win[MTK_MD1_WIN_PDN] + MTK_CLDMA_SO_ERROR));
	dev_info(md->dev, "CCIF busy: AP %#x, MD %#x\n",
		 readl(boot->win[MTK_MD1_WIN_CCIF_A] + MTK_CCIF_BUSY),
		 readl(boot->win[MTK_MD1_WIN_CCIF_B] + MTK_CCIF_BUSY));
}

static int mtk_md1_boot_release(struct mtk_md1 *md)
{
	int ret;

	ret = mtk_md1_poke(md, MTK_MD1_BOOT_VECTOR_EN, 1);
	if (!ret)
		ret = mtk_md1_cldma_start(md);
	if (!ret)
		mtk_md1_log_link(md);
	return ret;
}

/*
 * Take at most one packet from each receive queue.  Returns 1 with a control
 * message in out, 0 when other packets were handled, -EAGAIN when idle.
 */
static int mtk_md1_poll(struct mtk_md1 *md, u8 *out, size_t *out_len)
{
	struct mtk_md1_boot *boot = md->boot;
	int ret = -EAGAIN;
	unsigned int q;

	for (q = 0; q < MTK_MD1_RXQ; q++) {
		unsigned int i = boot->rx_next[q];
		struct mtk_md1_gpd *gpd = &boot->dma->rx[q][i];
		const struct mtk_md1_ccci_header *hdr;
		u16 len, channel;
		bool control = false;

		if (READ_ONCE(gpd->flags) & MTK_MD1_GPD_HWO)
			continue;
		/* Read the data only after the engine gave it up. */
		dma_rmb();
		len = le16_to_cpu(gpd->len);
		hdr = (const void *)boot->dma->rxbuf[q][i];
		channel = len >= sizeof(*hdr) && len <= MTK_MD1_BUF ?
			  le16_to_cpu(hdr->channel) : U16_MAX;
		if (!q && channel == MTK_CCCI_CONTROL_RX) {
			control = true;
			dev_info(md->dev, "rx control: len %u seq %#x data %#x %#x reserved %#x\n",
				 len, le16_to_cpu(hdr->seq),
				 le32_to_cpu(hdr->data[0]),
				 le32_to_cpu(hdr->data[1]),
				 le32_to_cpu(hdr->reserved));
			memcpy(out, hdr, len);
			*out_len = len;
		} else if (channel == MTK_CCCI_FS_RX) {
			mtk_md1_fs_rx(md, hdr, len);
		} else if (channel == MTK_CCCI_RPC_RX) {
			/* Parse a copy: the buffer is modem-writable. */
			memcpy(boot->rpc, hdr, len);
			mtk_md1_rpc(md, boot->rpc, len);
		} else {
			dev_info(md->dev, "rx queue %u channel %u len %u (not served)\n",
				 q, channel, len);
		}
		mtk_md1_rx_arm(gpd);
		if (!(readl(boot->win[MTK_MD1_WIN_AO] + MTK_CLDMA_SO_STATUS) &
		      BIT(q)))
			writel(BIT(q), boot->win[MTK_MD1_WIN_PDN] +
			       MTK_CLDMA_SO_RESUME_CMD);
		boot->rx_next[q] = (i + 1) % MTK_MD1_RXD;
		if (control)
			return 1;
		ret = 0;
	}
	return ret;
}

/* Serve the modem until a control-channel message arrives. */
static int mtk_md1_wait_control(struct mtk_md1 *md, u8 *out, size_t *out_len,
				unsigned int timeout_ms)
{
	unsigned long end = jiffies + msecs_to_jiffies(timeout_ms);
	unsigned long cap = jiffies + msecs_to_jiffies(MTK_MD1_HS_CAP_MS);
	int ret;

	do {
		ret = mtk_md1_poll(md, out, out_len);
		if (ret == 1)
			return 0;
		if (ret)
			usleep_range(1000, 2000);
		else
			cond_resched();
		if (xchg(&md->boot->fs_activity, false) &&
		    time_before(jiffies, cap))
			end = jiffies + msecs_to_jiffies(timeout_ms);
	} while (time_before(jiffies, end));

	return -ETIMEDOUT;
}

/*
 * After handshake 2 the modem keeps calling the file and RPC services.
 * ponytail: polled like the handshakes; interrupts come with the data path.
 */
static int mtk_md1_rx_thread(void *data)
{
	struct mtk_md1 *md = data;
	const struct mtk_md1_ccci_header *hdr = (const void *)md->boot->ctrl;
	size_t len;
	int ret;

	while (!kthread_should_stop()) {
		ret = mtk_md1_poll(md, md->boot->ctrl, &len);
		if (ret == 1 &&
		    le32_to_cpu(hdr->data[1]) == MTK_CCCI_MSG_EXCEPTION)
			dev_err(md->dev, "the modem reports an exception\n");
		if (ret == -EAGAIN)
			usleep_range(2000, 5000);
		else
			cond_resched();
	}
	return 0;
}

static int mtk_md1_boot_hs1(struct mtk_md1 *md)
{
	const struct mtk_md1_ccci_header *hdr;
	struct mtk_md1_md_query *query = &md->boot->query;
	u8 *msg = kmalloc(MTK_MD1_BUF, GFP_KERNEL);
	unsigned int tries = MTK_MD1_HS_MSGS;
	size_t len;
	int ret;

	if (!msg)
		return -ENOMEM;
	hdr = (const void *)msg;
	do {
		ret = tries-- ? mtk_md1_wait_control(md, msg, &len, MTK_MD1_HS_MS) :
				-ETIMEDOUT;
		if (ret)
			goto out;
		if (le32_to_cpu(hdr->data[1]) == MTK_CCCI_MSG_EXCEPTION) {
			ret = -EIO;
			goto out;
		}
	} while (le32_to_cpu(hdr->data[1]) != MTK_CCCI_MSG_HS ||
		 le32_to_cpu(hdr->reserved) != MTK_CCCI_HS_MAGIC);

	/* vendor port_proxy.c:1636: a v2 modem appends its feature query. */
	if (len != sizeof(*hdr) + sizeof(*query)) {
		dev_err(md->dev, "HS1 without a feature query (len %zu)\n", len);
		ret = -EPROTO;
		goto out;
	}
	memcpy(query, msg + sizeof(*hdr), sizeof(*query));
	if (le32_to_cpu(query->head) != MTK_CCCI_MD_PATTERN ||
	    le32_to_cpu(query->tail) != MTK_CCCI_MD_PATTERN) {
		ret = -EPROTO;
		goto out;
	}
	dev_info(md->dev, "MD features: %*ph\n", 32, query->feature);
	dev_info(md->dev, "MD features: %*ph\n", 32, query->feature + 32);
out:
	kfree(msg);
	return ret;
}

static int mtk_md1_send_query(struct mtk_md1 *md,
			      const struct mtk_md1_ap_query *query)
{
	struct {
		struct mtk_md1_ccci_header hdr;
		struct mtk_md1_ap_query query;
	} pkt = {
		.hdr = {
			.data[1] = cpu_to_le32(sizeof(pkt)),
			.channel = cpu_to_le16(MTK_CCCI_CONTROL_TX),
			.reserved = cpu_to_le32(MTK_CCCI_HS_MAGIC),
		},
		.query = *query,
	};

	return mtk_md1_send(md, &pkt.hdr, sizeof(pkt));
}

static int mtk_md1_boot_hs2(struct mtk_md1 *md)
{
	struct mtk_md1_boot *boot = md->boot;
	phys_addr_t smem = md->shared_mem->base;
	u32 offset = round_down(smem, MTK_MD1_REMAP_BANK_SIZE) -
		     MTK_MD1_DRAM_OFFSET;
	const struct mtk_md1_rt_params params = {
		.smem = smem - offset,
		.md13 = smem + MTK_MD1_SMEM_SIZE - offset,
		.image = md->image_mem->base,
		.image_size = md->image.image_size,
		.random = get_random_u32(),
		.seconds = ktime_get_real_seconds(),
	};
	struct mtk_md1_ap_query query = {
		.head = cpu_to_le32(MTK_CCCI_AP_PATTERN),
		.feature[1] = 1 << 4,
		.share_memory_support = cpu_to_le32(1),
		.ap_rt_addr = cpu_to_le32(params.smem + MTK_MD1_SMEM_RUNTIME),
		.ap_rt_size = cpu_to_le32(MTK_MD1_RT_SIZE),
		.md_rt_addr = cpu_to_le32(params.smem + MTK_MD1_SMEM_RUNTIME +
					  MTK_MD1_RT_SIZE),
		.md_rt_size = cpu_to_le32(MTK_MD1_RT_SIZE),
		.mpu_start = cpu_to_le32(params.smem),
		.mpu_size = cpu_to_le32(2 * MTK_MD1_SMEM_SIZE),
		.tail = cpu_to_le32(MTK_CCCI_AP_PATTERN),
	};
	u32 attr = mtk_md1_header_attr(&md->image, 2);
	struct mtk_md1_mpu_outcome outcome;
	const struct mtk_md1_ccci_header *hdr;
	unsigned int tries = MTK_MD1_HS_MSGS;
	unsigned int i;
	size_t len;
	u8 *msg;
	int ret;

	msg = kmalloc(MTK_MD1_BUF, GFP_KERNEL);
	if (!msg)
		return -ENOMEM;
	hdr = (const void *)msg;

	ret = mtk_md1_build_runtime(boot->query.feature, &params, msg);
	if (ret < 0) {
		dev_err(md->dev, "the modem requires a feature the AP lacks\n");
		goto out;
	}
	dev_info(md->dev, "runtime data: %d bytes\n", ret);

	/*
	 * Second-stage protection of the region programmed last in stage 3; its
	 * saved undo values stay those from before stage 3.
	 */
	for (i = 0; i < boot->mpu_used; i++) {
		struct mtk_md1_mpu_request *request = &md->mpu_undo[i].request;

		if (request->region != MTK_MD1_MPU_FIRST_ID)
			continue;
		request->attr = attr;
		ret = mtk_md1_mpu_set(md, request, &outcome);
		dev_info(md->dev, "EMI MPU region %u second stage attr %#x: %d\n",
			 request->region, attr, ret);
		if (ret)
			goto out;
	}

	ret = mtk_md1_build_runtime(boot->query.feature, &params,
				    boot->smem + MTK_MD1_SMEM_RUNTIME);
	if (ret < 0)
		goto out;
	/* The runtime data is in memory before the modem is told about it. */
	wmb();
	ret = mtk_md1_send_query(md, &query);
	if (ret)
		goto out;

	do {
		/* RPC is answered and FS requests are queued in the meantime. */
		ret = tries-- ? mtk_md1_wait_control(md, msg, &len, MTK_MD1_HS_MS) :
				-ETIMEDOUT;
		if (ret)
			goto out;
		if (le32_to_cpu(hdr->data[1]) == MTK_CCCI_MSG_EXCEPTION) {
			ret = -EIO;
			goto out;
		}
	} while (le32_to_cpu(hdr->data[1]) != MTK_CCCI_MSG_HS ||
		 le32_to_cpu(hdr->reserved) == MTK_CCCI_HS_MAGIC);
	WRITE_ONCE(boot->ready, true);
out:
	kfree(msg);
	return ret;
}

/*
 * Undo whatever the stages did, in the order that is safe: stop DMA, power MD1
 * off, and only then give back its memory map and protection.
 */
static int mtk_md1_boot_unwind(struct mtk_md1 *md)
{
	struct mtk_md1_boot *boot = md->boot;
	static const unsigned int rail[] = { 0, 2 };
	unsigned int i;
	int ret = 0;

	if (boot->rx_thread) {
		kthread_stop(boot->rx_thread);
		boot->rx_thread = NULL;
	}
	/* A writer inside mtk_md1_send() finishes before the engine stops. */
	mutex_lock(&boot->tx_lock);
	boot->tx_up = false;
	mutex_unlock(&boot->tx_lock);
	skb_queue_purge(&boot->fs_rx);
	set_bit(MTK_MD1_FS_RESET, &boot->fs_flags);
	wake_up_interruptible(&boot->fs_wait);
	if (boot->cldma_on)
		ret = mtk_md1_cldma_stop(md);
	if (boot->pll_mapped) {
		md->ops->unmap_pll(md);
		boot->pll_mapped = false;
	}
	if (boot->powered) {
		int off = md->ops->power_off(md);

		dev_info(md->dev, "MD1 power off: %d\n", off);
		if (off) {
			/* MD1 may still run: leave its protection in place. */
			boot->dead = true;
			return off;
		}
		for (i = 0; i < ARRAY_SIZE(rail); i++)
			regulator_set_voltage(md->rails[rail[i]].consumer,
					      boot->old_uv[i], boot->old_uv[i]);
		boot->powered = false;
	}
	i = mtk_md1_rollback_mmio(md);
	if (i && !ret)
		ret = i;
	while (boot->mpu_used) {
		int err = mtk_md1_mpu_restore(md, --boot->mpu_used);

		if (err && !ret)
			ret = err;
	}
	if (boot->dma && !boot->cldma_on) {
		dma_free_coherent(md->dev, sizeof(*boot->dma), boot->dma,
				  boot->dma_handle);
		boot->dma = NULL;
	}
	if (boot->smem) {
		memunmap(boot->smem);
		boot->smem = NULL;
	}
	if (boot->clocks_on && !boot->cldma_on) {
		clk_bulk_disable_unprepare(ARRAY_SIZE(boot->clks), boot->clks);
		boot->clocks_on = false;
	}
	/* A retried stop still needs the windows while CLDMA runs. */
	for (i = 0; i < MTK_MD1_WIN_COUNT && !boot->cldma_on; i++) {
		if (boot->win[i])
			iounmap(boot->win[i]);
		boot->win[i] = NULL;
	}
	if (ret)
		boot->dead = true;
	boot->active = false;
	return ret;
}

static int mtk_md1_rproc_load(struct rproc *rproc, const struct firmware *fw)
{
	struct mtk_md1 *md = dev_get_drvdata(rproc->dev.parent);

	md->boot->fw = fw;
	return 0;
}

static int mtk_md1_rproc_start(struct rproc *rproc)
{
	static int (* const steps[])(struct mtk_md1 *md) = {
		mtk_md1_boot_check, mtk_md1_boot_memory, mtk_md1_boot_power,
		mtk_md1_boot_release, mtk_md1_boot_hs1, mtk_md1_boot_hs2,
	};
	struct mtk_md1 *md = dev_get_drvdata(rproc->dev.parent);
	struct mtk_md1_boot *boot = md->boot;
	int last = READ_ONCE(mtk_md1_stage);
	int stage, ret = 0;

	if (last < MTK_MD1_BOOT_CHECK || last > MTK_MD1_BOOT_HS2) {
		dev_err(md->dev, "stage=%d: set 1..6 to allow a start\n", last);
		return -EPERM;
	}

	mutex_lock(&md->power_lock);
	if (boot->dead) {
		ret = -EIO;
		goto unlock;
	}
	boot->active = true;
	boot->ready = false;
	boot->fs_activity = false;
	md->undo_count = 0;
	memset(md->mpu_undo, 0, sizeof(md->mpu_undo));

	for (stage = 1; stage <= last; stage++) {
		dev_info(md->dev, "stage %d (%s): start\n", stage,
			 mtk_md1_stage_names[stage]);
		ret = steps[stage - 1](md);
		if (ret) {
			dev_err(md->dev, "stage %d (%s): failed: %d\n", stage,
				mtk_md1_stage_names[stage], ret);
			if (stage > MTK_MD1_BOOT_POWER)
				mtk_md1_log_link(md);
			mtk_md1_boot_unwind(md);
			goto unlock;
		}
		dev_info(md->dev, "stage %d (%s): ok\n", stage,
			 mtk_md1_stage_names[stage]);
	}
	if (last == MTK_MD1_BOOT_HS2) {
		struct task_struct *task;

		task = kthread_run(mtk_md1_rx_thread, md, "mt6797-md1-rx");
		if (IS_ERR(task)) {
			ret = PTR_ERR(task);
			mtk_md1_boot_unwind(md);
			goto unlock;
		}
		boot->rx_thread = task;
	}
	dev_info(md->dev, "holding after stage %d; stop the remoteproc to undo\n",
		 last);
unlock:
	boot->fw = NULL;
	mutex_unlock(&md->power_lock);
	return ret;
}

static int mtk_md1_rproc_stop(struct rproc *rproc)
{
	struct mtk_md1 *md = dev_get_drvdata(rproc->dev.parent);
	int ret;

	mutex_lock(&md->power_lock);
	ret = mtk_md1_boot_unwind(md);
	mutex_unlock(&md->power_lock);
	dev_info(md->dev, "stopped: %d\n", ret);
	return ret;
}

static const struct rproc_ops mtk_md1_rproc_ops = {
	.load = mtk_md1_rproc_load,
	.start = mtk_md1_rproc_start,
	.stop = mtk_md1_rproc_stop,
};

static void mtk_md1_fs_deregister(void *data)
{
	struct mtk_md1_boot *boot = data;

	misc_deregister(&boot->fs);
	skb_queue_purge(&boot->fs_rx);
}

static int mtk_md1_boot_register(struct mtk_md1 *md, const char *firmware)
{
	struct mtk_md1_boot *boot;
	struct rproc *rproc;
	unsigned int i;
	int ret;

	boot = devm_kzalloc(md->dev, sizeof(*boot), GFP_KERNEL);
	if (!boot)
		return -ENOMEM;
	md->boot = boot;
	for (i = 0; i < ARRAY_SIZE(boot->clks); i++)
		boot->clks[i].id = mtk_md1_clock_names[i];
	ret = devm_clk_bulk_get(md->dev, ARRAY_SIZE(boot->clks), boot->clks);
	if (ret)
		return ret;

	boot->ctrl = devm_kmalloc(md->dev, MTK_MD1_BUF, GFP_KERNEL);
	boot->rpc = devm_kmalloc(md->dev, MTK_MD1_BUF, GFP_KERNEL);
	if (!boot->ctrl || !boot->rpc)
		return -ENOMEM;
	ret = devm_mutex_init(md->dev, &boot->tx_lock);
	if (ret)
		return ret;
	skb_queue_head_init(&boot->fs_rx);
	init_waitqueue_head(&boot->fs_wait);
	boot->fs.minor = MISC_DYNAMIC_MINOR;
	boot->fs.name = "mt6797-md1-fs";
	boot->fs.fops = &mtk_md1_fs_fops;
	boot->fs.parent = md->dev;
	boot->fs.mode = 0600;
	ret = misc_register(&boot->fs);
	if (ret)
		return ret;
	ret = devm_add_action_or_reset(md->dev, mtk_md1_fs_deregister, boot);
	if (ret)
		return ret;

	rproc = devm_rproc_alloc(md->dev, "mt6797-md1", &mtk_md1_rproc_ops,
				 firmware, 0);
	if (!rproc)
		return -ENOMEM;
	rproc->auto_boot = false;
	md->rproc = rproc;
	return devm_rproc_add(md->dev, rproc);
}

/* A suspend would cut clocks and rails under a running modem. */
static int mtk_md1_suspend(struct device *dev)
{
	struct mtk_md1 *md = dev_get_drvdata(dev);

	return md->boot->active ? -EBUSY : 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mtk_md1_pm_ops, mtk_md1_suspend, NULL);

static void mtk_md1_shutdown(struct platform_device *pdev)
{
	struct mtk_md1 *md = platform_get_drvdata(pdev);

	if (md->boot->active)
		rproc_shutdown(md->rproc);
}

/* The stock tree's MD1_SIMn_HOT_PLUG_EINT nodes, as child nodes. */
static int mtk_md1_parse_sims(struct mtk_md1 *md)
{
	static const struct {
		const char *name;
		unsigned int attr;
	} props[] = {
		{ "debounce-delay-ms", MTK_MD1_SIM_DEBOUNCE_MS },
		{ "mediatek,socket-type", MTK_MD1_SIM_SOCKET_TYPE },
		{ "mediatek,dedicated-eint", MTK_MD1_SIM_DEDICATED },
		{ "mediatek,source-pin", MTK_MD1_SIM_SOURCE_PIN },
	};

	for_each_available_child_of_node_scoped(md->dev->of_node, child) {
		struct mtk_md1_sim *sim;
		u32 reg, eint[2], value;
		unsigned int i;

		if (!of_node_name_eq(child, "sim"))
			continue;
		if (of_property_read_u32(child, "reg", &reg) || !reg ||
		    reg > MTK_MD1_SIMS)
			return dev_err_probe(md->dev, -EINVAL,
					     "bad SIM node reg\n");
		sim = &md->sim[reg - 1];
		sim->present = true;
		for (i = 0; i < ARRAY_SIZE(props); i++) {
			if (of_property_read_u32(child, props[i].name, &value))
				continue;
			sim->value[props[i].attr] = value;
			sim->valid |= BIT(props[i].attr);
		}
		if (of_property_read_u32_array(child, "mediatek,eint", eint, 2))
			continue;
		sim->value[MTK_MD1_SIM_EINT_NUMBER] = eint[0];
		/* vendor port_rpc.c:233-247, on the IRQ_TYPE_* flags. */
		if (eint[1] == 1 || eint[1] == 2 || eint[1] == 4 ||
		    eint[1] == 8) {
			sim->value[MTK_MD1_SIM_POLARITY] = !!(eint[1] & 0x5);
			sim->value[MTK_MD1_SIM_SENSITIVITY] = !!(eint[1] & 0x3);
		} else {
			sim->value[MTK_MD1_SIM_POLARITY] = -1;
			sim->value[MTK_MD1_SIM_SENSITIVITY] = -1;
		}
		sim->valid |= BIT(MTK_MD1_SIM_EINT_NUMBER) |
			      BIT(MTK_MD1_SIM_POLARITY) |
			      BIT(MTK_MD1_SIM_SENSITIVITY);
	}
	return 0;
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
	ret = mtk_md1_parse_sims(md);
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

	if (of_property_read_string(md->dev->of_node, "firmware-name",
				    &firmware_name))
		firmware_name = MTK_MD1_FW_IMG;
	ret = mtk_md1_boot_register(md, firmware_name);
	if (ret)
		return dev_err_probe(md->dev, ret, "cannot register the remoteproc\n");

	dev_info(md->dev, "ready, stage=%d; no AT port or data path\n",
		 mtk_md1_stage);
	return 0;
}

static const struct of_device_id mtk_md1_of_match[] = {
	{ .compatible = "mediatek,mt6797-md1" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mtk_md1_of_match);

static struct platform_driver mtk_md1_driver = {
	.probe = mtk_md1_probe,
	.shutdown = mtk_md1_shutdown,
	.driver = {
		.name = "mt6797-md1",
		.of_match_table = mtk_md1_of_match,
		/* The FS device may be open: only rmmod, which waits. */
		.suppress_bind_attrs = true,
		.pm = pm_sleep_ptr(&mtk_md1_pm_ops),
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

static void mtk_md1_mpu_register_test(struct kunit *test)
{
	/* vendor emi_mpu.h: MPUH, MPUL_2ND, MPUF2, MPUJ2_2ND, MPUE2 and MPUI2. */
	KUNIT_EXPECT_EQ(test, 0x198U, mtk_md1_mpu_range_reg(7));
	KUNIT_EXPECT_EQ(test, 0x1bcU, mtk_md1_mpu_attr_reg(7));
	KUNIT_EXPECT_EQ(test, 0x288U, mtk_md1_mpu_range_reg(13));
	KUNIT_EXPECT_EQ(test, 0x2acU, mtk_md1_mpu_attr_reg(13));
	KUNIT_EXPECT_EQ(test, 0x2a0U, mtk_md1_mpu_attr_reg(8));
	KUNIT_EXPECT_EQ(test, 0x2a4U, mtk_md1_mpu_attr_reg(12));
}

static void mtk_md1_header_attr_test(struct kunit *test)
{
	/* 0xf is out of range, so every domain takes the vendor default. */
	struct mtk_md1_image_info image = {
		.domain_attr = { U32_MAX, U32_MAX, U32_MAX },
	};

	KUNIT_EXPECT_EQ(test, 0x0016db64U, mtk_md1_header_attr(&image, 2));
	/* Domain 1 of header region 2 overridden with 1. */
	image.domain_attr[1] = 0xfffff1ff;
	KUNIT_EXPECT_EQ(test, 0x0016db4cU, mtk_md1_header_attr(&image, 2));
}

static void mtk_md1_runtime_data_test(struct kunit *test)
{
	const struct mtk_md1_rt_params params = { .smem = 0x40000000 };
	u8 feature[MTK_CCCI_FEATURES] = { };
	u8 *out = kunit_kzalloc(test, MTK_MD1_RT_SIZE, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, out);
	/* Nothing requested: 64 empty 8-byte entries. */
	KUNIT_EXPECT_EQ(test, 512, mtk_md1_build_runtime(feature, &params, out));
	/* Exception memory required: its address and size follow entry 1. */
	feature[1] = MTK_CCCI_MUST;
	KUNIT_EXPECT_EQ(test, 520, mtk_md1_build_runtime(feature, &params, out));
	KUNIT_EXPECT_EQ(test, 0x40000000U, get_unaligned_le32(out + 16));
	KUNIT_EXPECT_EQ(test, 0x10000U, get_unaligned_le32(out + 20));
	/* A required feature the AP does not offer is fatal. */
	feature[15] = MTK_CCCI_MUST;
	KUNIT_EXPECT_EQ(test, -EOPNOTSUPP,
			mtk_md1_build_runtime(feature, &params, out));
}

static size_t mtk_md1_test_rpc(u8 *req, u32 op, u32 type)
{
	static const char name[] = "MD1_SIM1_HOT_PLUG_EINT";
	__le32 value = cpu_to_le32(type);
	size_t off = sizeof(struct mtk_md1_ccci_header) + 8;

	memset(req, 0, sizeof(struct mtk_md1_ccci_header));
	put_unaligned_le32(op, req + sizeof(struct mtk_md1_ccci_header));
	put_unaligned_le32(3, req + sizeof(struct mtk_md1_ccci_header) + 4);
	mtk_md1_rpc_put(req, &off, name, sizeof(name));
	mtk_md1_rpc_put(req, &off, &value, sizeof(value));
	mtk_md1_rpc_put(req, &off, &value, sizeof(value));
	return off;
}

static void mtk_md1_rpc_test(struct kunit *test)
{
	struct mtk_md1_sim sim[MTK_MD1_SIMS] = {
		{ .present = true, .valid = BIT(MTK_MD1_SIM_DEBOUNCE_MS),
		  .value[MTK_MD1_SIM_DEBOUNCE_MS] = 100 },
	};
	u8 *req = kunit_kzalloc(test, 128, GFP_KERNEL);
	u8 out[MTK_CCCI_RPC_REPLY_MAX];
	size_t len;

	KUNIT_ASSERT_NOT_NULL(test, req);
	len = mtk_md1_test_rpc(req, MTK_CCCI_RPC_EINT, MTK_MD1_SIM_DEBOUNCE_MS);
	KUNIT_EXPECT_EQ(test, 68, len);
	KUNIT_EXPECT_EQ(test, 40, mtk_md1_rpc_reply(sim, req, len, out));
	KUNIT_EXPECT_EQ(test, 0xffff4005U, get_unaligned_le32(out + 16));
	KUNIT_EXPECT_EQ(test, 0, get_unaligned_le32(out + 28));
	KUNIT_EXPECT_EQ(test, 100, get_unaligned_le32(out + 36));
	KUNIT_EXPECT_EQ(test, -EINVAL,
			mtk_md1_rpc_reply(sim, req, len - 8, out));
	KUNIT_EXPECT_EQ(test, -EINVAL, mtk_md1_rpc_reply(sim, req, 23, out));
	put_unaligned_le32(0xffffffff, req + 24);
	KUNIT_EXPECT_EQ(test, -EINVAL,
			mtk_md1_rpc_reply(sim, req, len, out));
	len = mtk_md1_test_rpc(req, 0x2001, 0);
	KUNIT_EXPECT_EQ(test, 32, mtk_md1_rpc_reply(sim, req, len, out));
	KUNIT_EXPECT_EQ(test, 0xffffffffU, get_unaligned_le32(out + 28));
}

static struct kunit_case mtk_md1_test_cases[] = {
	KUNIT_CASE(mtk_md1_rpc_test),
	KUNIT_CASE(mtk_md1_mpu_register_test),
	KUNIT_CASE(mtk_md1_header_attr_test),
	KUNIT_CASE(mtk_md1_runtime_data_test),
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

MODULE_FIRMWARE(MTK_MD1_FW_IMG);
MODULE_FIRMWARE(MTK_MD1_FW_DSP);
MODULE_FIRMWARE(MTK_MD1_FW_ARM7);
MODULE_DESCRIPTION("MediaTek MT6797 MD1 modem staged boot");
MODULE_LICENSE("GPL");
