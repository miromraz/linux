// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6797 modem (MD1): power, clocks, memory protection and boot.
 *
 * The bootloader loads the modem image from flash and protects it, so this
 * driver only checks that it is the image in the firmware file, whose header
 * describes the memory layout.
 *
 * "vendor" is MediaTek's 3.18 kernel, drivers/misc/mediatek/, which is where
 * the register values come from.
 */

#include <linux/arm-smccc.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_wakeirq.h>
#include <linux/random.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/remoteproc.h>
#include <linux/unaligned.h>

#include "md1_ccci.h"

#define MD1_FIRMWARE		"mediatek/mt6797/md1img.bin"

/* SPM */
#define SPM_POWERON_CONFIG_EN	0x000
#define SPM_POWERON_CONFIG_KEY	0x0b160001
#define SPM_PWR_STATUS		0x180
#define SPM_PWR_STATUS_2ND	0x184
#define SPM_PWR_STATUS_MD1	BIT(0)
#define SPM_MD1_PWR_CON		0x320
#define PWR_RST_B		BIT(0)
#define PWR_ISO			BIT(1)
#define PWR_ON			BIT(2)
#define PWR_ON_2ND		BIT(3)
#define PWR_CLK_DIS		BIT(4)
#define PWR_SRAM_PDN		BIT(8)
#define SPM_MD_EXT_BUCK_ISO	0x390
#define SPM_MDBSI_CON		0x404
#define MDBSI_MODEM_CLK_BUF	GENMASK(2, 1)	/* 26 MHz to the RF chip */

/* Infracfg */
#define INFRA_TOPAXI_PROTECTEN	0x220
#define INFRA_TOPAXI_PROTECTSTA1 0x228
#define INFRA_PROTECT_MD1	(BIT(3) | BIT(4) | BIT(5) | BIT(7) | \
				 BIT(10) | BIT(16))
#define INFRA_LPAE		0xf00
#define INFRA_LPAE_4GB		BIT(13)
#define INFRA_SRCCLKENA		0xf0c
#define INFRA_SRCCLKENA_MASK	0xbb
#define INFRA_SRCCLKENA_MD1	0x29
/* Where the modem sees its image (bank 0) and the shared memory (bank 4) */
#define INFRA_MD1_BANK0		0x300
#define INFRA_MD1_BANK4		0x310
#define MD1_BANK_SIZE		SZ_32M
#define MD1_BANK4_ADDR		0x40000000

/* Apmixedsys */
#define APMIXED_AP_PLL_CON0	0x000
#define APMIXED_MDPLL1_CON0	0x2c8

/* Modem bus, from 0x20000000 */
#define MD_BOOT_VECTOR_EN	0x000024
#define MD_L1_PMS		0x0600c4
#define MD_WDT			0x0f0100
#define MD_PSMCU_AO_CLK_CTL	0x1200c0
#define MD_GLOBAL_DUMMY		0x131000
#define MD_TOP_PLL_10		0x140010
#define MD_TOP_PLL_14		0x140014
#define MD_CLKSW_20		0x150020
#define MD_CLKSEL_CTL		0x150024
#define MD_FLEXCKGEN_SEL0	0x150028
#define MD_FLEXCKGEN_SEL1	0x15002c
#define MD_FLEXCKGEN_STS0	0x150030
#define MD_FLEXCKGEN_STS1	0x150034
#define MD_PLL_STS		0x150040
#define MD_FLEXCKGEN_SEL2	0x150044
#define MD_FLEXCKGEN_STS2	0x150048

/* Modem L1, from 0x26000000 */
#define L1_WDT			0x010000
#define L1_MCU_DCM_CON		0x0f0180
#define L1_MCU_DCM_CON2		0x0f0184
#define L1_DCM_PLLCK_SEL	0x0f0188
#define L1_MCU_PWR_AWARE	0x0f0190
#define L1_AO_PWR_AWARE		0x0f0194
#define L1_BUSL2DCM_CON3	0x0f0198
#define L1_EMI_STEP		0x0f0220

/* CCIF, the mailbox; only crash reports come in here */
#define CCIF_BUSY		0x04
#define CCIF_TCHNUM		0x0c
#define CCIF_RCHNUM		0x10
#define CCIF_ACK		0x14
#define CCIF_SRAM		0x100
#define CCIF_SRAM_SIZE		0x200
#define CCIF_CHANNELS		16
#define CCIF_EXCEPTION		BIT(1)
#define CCIF_SEQ_ERROR		BIT(6)

/* Secure monitor calls for the EMI MPU, and its regions */
#define SIP_EMIMPU_READ		0xc2000208
#define SIP_EMIMPU_SET		0xc2000209
#define MPU_ALIGN		SZ_64K
#define MPU_REGION_SHARED	7
#define MPU_REGION_MD_ROM	11
#define MPU_REGION_MD_HW	13
#define MPU_RANGE_MD_ROM	0x278		/* range register of region 11 */
#define MPU_ATTR_SHARED		0xb6d140
#define MPU_ATTR_MD_HW_BOOT	0x16db44	/* until the first handshake */

/* Shared memory: MD1's part, then the part shared with MD3 */
#define SMEM_SIZE		SZ_6M
#define SMEM_PART		SZ_2M
#define SMEM_RUNTIME		0x10000		/* after the exception area */
#define SMEM_RUNTIME_SIZE	0x800

/* Handshake */
#define HS_MAGIC		0x5555ffff
#define HS_MD_PATTERN		0x49434343
#define HS_AP_PATTERN		0x43434349
#define HS_FEATURES		64
#define HS_MESSAGES		32

/* Partition header, optional */
#define IMG_MAGIC		0x58881688
#define IMG_EXT_MAGIC		0x58891689

struct md1_img_header {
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

static_assert(sizeof(struct md1_img_header) == 80);

/* The last bytes of the image */
#define CHECK_MAGIC		"CHECK_HEADER"
#define CHECK_VERSION		5
#define CHECK_REGIONS		5
#define CHECK_REGION_MD_HW	2		/* the one of MPU region 13 */

struct md1_check_header {
	u8 magic[12];
	__le32 version;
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
	__le32 domain_attr[4];		/* AP, MD, MD hardware, unused */
	__le32 arm7_img_offset;
	__le32 arm7_img_size;
	u8 reserved_1[56];
	__le32 size;
} __packed;

static_assert(sizeof(struct md1_check_header) == 344);

struct md1_md_query {
	__le32 head;
	u8 feature[HS_FEATURES];	/* low nibble: support, high: version */
	__le32 tail;
};

struct md1_ap_query {
	__le32 head;
	u8 feature[HS_FEATURES];
	__le32 share_memory_support;
	__le32 ap_rt_addr, ap_rt_size;
	__le32 md_rt_addr, md_rt_size;
	__le32 mpu_start, mpu_size;
	__le32 tail;
};

static_assert(sizeof(struct md1_md_query) == 72);
static_assert(sizeof(struct md1_ap_query) == 100);

static const char * const md1_clocks[] = {
	"infra-ccif-ap", "infra-ccif-md",
	"infra-ap-c2k-ccif-0", "infra-ap-c2k-ccif-1",
	"infra-md2md-ccif-0", "infra-md2md-ccif-1",
	"infra-md2md-ccif-2", "infra-md2md-ccif-3",
	"infra-md2md-ccif-4", "infra-md2md-ccif-5",
	"infra-cldma",
};

/* In the order they are switched on. */
static const struct {
	const char *name;
	int uv;
} md1_rails[] = {
	{ "vsram-md", 1100000 },
	{ "vmd1", 0 },
	{ "vmodem", 1000000 },
};

struct md1 {
	struct device *dev;
	struct ccci ccci;
	struct rproc *rproc;
	struct regmap *infracfg;
	struct regmap *spm;
	struct regmap *apmixed;
	void __iomem *ap_ccif;
	void __iomem *md_ccif;
	void __iomem *bus;
	void __iomem *l1;
	struct clk_bulk_data clks[ARRAY_SIZE(md1_clocks)];
	struct regulator *rail[ARRAY_SIZE(md1_rails)];
	int ccif_irq;
	int wdt_irq;

	const u8 *image;		/* only while starting */
	size_t image_size;
	struct md1_check_header check;
	struct reserved_mem *image_mem;
	struct reserved_mem *shared_mem;
	u8 *smem;
	u8 md_feature[HS_FEATURES];

	/* Shared registers as they were before the modem was powered */
	unsigned int old_mdbsi, old_srcclkena, old_mdpll1, old_ap_pll;
	bool broken;			/* it did not stop: only a reboot helps */
};

/* Image */

static int md1_parse_image(struct md1 *md, const struct firmware *fw)
{
	const struct md1_img_header *hdr = (const void *)fw->data;
	const struct md1_check_header *check = &md->check;
	const u8 *image = fw->data;
	size_t size = fw->size;
	u32 pos = 0;
	unsigned int i;

	if (size > sizeof(*hdr) && le32_to_cpu(hdr->magic) == IMG_MAGIC &&
	    le32_to_cpu(hdr->ext_magic) == IMG_EXT_MAGIC) {
		u32 hdr_size = le32_to_cpu(hdr->hdr_size);
		u32 dsize = le32_to_cpu(hdr->dsize);

		if (hdr->dsize_extend || hdr_size < sizeof(*hdr) ||
		    hdr_size > size || dsize > size - hdr_size)
			return -EINVAL;
		image += hdr_size;
		size = dsize;
	}

	if (size < sizeof(*check))
		return -EINVAL;
	memcpy(&md->check, image + size - sizeof(*check), sizeof(*check));
	if (memcmp(check->magic, CHECK_MAGIC, strlen(CHECK_MAGIC)) ||
	    le32_to_cpu(check->size) != sizeof(*check) ||
	    le32_to_cpu(check->version) != CHECK_VERSION ||
	    le32_to_cpu(check->region_num) != CHECK_REGIONS ||
	    check->bind_sys_id != 1)
		return -EINVAL;

	md->image = image;
	md->image_size = le32_to_cpu(check->md_img_size);
	if (!md->image_size || md->image_size > size - sizeof(*check))
		return -EINVAL;

	/* The regions cover the modem's memory without a gap. */
	for (i = 0; i < CHECK_REGIONS; i++) {
		u32 len = le32_to_cpu(check->region[i].size);

		if (le32_to_cpu(check->region[i].offset) != pos || !len ||
		    len > le32_to_cpu(check->mem_size) - pos)
			return -EINVAL;
		pos += len;
	}
	return pos == le32_to_cpu(check->mem_size) ? 0 : -EINVAL;
}

static int md1_check_loaded(struct md1 *md)
{
	struct arm_smccc_res res;
	bool same;
	void *va;

	/* The bootloader protects the image if, and only if, it loaded it. */
	arm_smccc_smc(SIP_EMIMPU_READ, MPU_RANGE_MD_ROM, 0, 0, 0, 0, 0, 0, &res);
	if (!res.a0 || res.a0 > U32_MAX) {
		dev_err(md->dev, "the bootloader did not load the modem\n");
		return -ENODEV;
	}
	va = memremap(md->image_mem->base, md->image_size, MEMREMAP_WB);
	if (!va)
		return -ENOMEM;
	same = !memcmp(va, md->image, md->image_size);
	memunmap(va);
	if (!same) {
		dev_err(md->dev, "the firmware file is not what the bootloader loaded\n");
		return -EINVAL;
	}
	return 0;
}

/* The bootloader names its reservations mblock-N-ccci and gives no phandle. */
static struct reserved_mem *md1_find_mblock(struct md1 *md, u64 min, u64 max,
					    u64 align)
{
	struct reserved_mem *found = NULL;
	struct device_node *parent __free(device_node) =
		of_find_node_by_path("/reserved-memory");

	if (!parent)
		return NULL;
	for_each_available_child_of_node_scoped(parent, child) {
		struct reserved_mem *rmem;

		if (!strstr(of_node_full_name(child), "ccci"))
			continue;
		rmem = of_reserved_mem_lookup(child);
		if (!rmem || rmem->size < min || rmem->size > max ||
		    !IS_ALIGNED(rmem->base, align))
			continue;
		if (found) {
			dev_err(md->dev, "more than one ccci reservation fits\n");
			return NULL;
		}
		found = rmem;
	}
	return found;
}

static int md1_find_memory(struct md1 *md)
{
	u32 size = le32_to_cpu(md->check.mem_size);

	if (!md->image_mem)
		md->image_mem = md1_find_mblock(md, size, U32_MAX, MD1_BANK_SIZE);
	if (!md->shared_mem)
		md->shared_mem = md1_find_mblock(md, SMEM_SIZE, SMEM_SIZE,
						 MPU_ALIGN);
	if (!md->image_mem || md->image_mem->size < size ||
	    !IS_ALIGNED(md->image_mem->base, MD1_BANK_SIZE) ||
	    !md->shared_mem || md->shared_mem->size < SMEM_SIZE ||
	    !IS_ALIGNED(md->shared_mem->base, MPU_ALIGN)) {
		dev_err(md->dev, "no usable memory reservations\n");
		return -ENODEV;
	}
	return 0;
}

/* Memory map and protection */

static int md1_protect(struct md1 *md, unsigned int region, phys_addr_t start,
		       u32 size, u32 attr)
{
	struct arm_smccc_res res;

	arm_smccc_smc(SIP_EMIMPU_SET, start,
		      start + round_up(size, MPU_ALIGN) - 1,
		      attr | region << 27, 0, 0, 0, 0, &res);
	if (!res.a0)
		return 0;
	dev_err(md->dev, "cannot protect region %u: %#lx\n", region, res.a0);
	return -EIO;
}

/* The part that the modem's hardware writes and its processor reads. */
static int md1_protect_hw(struct md1 *md, u32 attr)
{
	return md1_protect(md, MPU_REGION_MD_HW, md->image_mem->base +
			   le32_to_cpu(md->check.region[CHECK_REGION_MD_HW].offset),
			   le32_to_cpu(md->check.region[CHECK_REGION_MD_HW].size),
			   attr);
}

/* The header may override the access of AP, MD and MD hardware. */
static u32 md1_hw_attr(const struct md1_check_header *check)
{
	static const u8 domain[] = { 0, 1, 7 };
	u32 attr = 4 | 4 << 3 | 5 << 6 | 5 << 9 | 5 << 12 | 5 << 15 | 5 << 18;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(domain); i++) {
		u32 perm = le32_to_cpu(check->domain_attr[i]) >>
			   4 * CHECK_REGION_MD_HW & 0xf;

		if (perm > 5)
			continue;
		attr &= ~(7 << 3 * domain[i]);
		attr |= perm << 3 * domain[i];
	}
	return attr;
}

/* Eight banks of 32 MiB, one byte each: address bits 31:25 and a valid bit. */
static int md1_map_banks(struct md1 *md, unsigned int reg, phys_addr_t base)
{
	unsigned int i, val, dram = 0;
	u32 map[2] = { };
	int ret;

	ret = regmap_read(md->infracfg, INFRA_LPAE, &val);
	if (ret)
		return ret;
	if (!(val & INFRA_LPAE_4GB))
		dram = 0x40000000;
	if (base < dram || base - dram + 8ULL * MD1_BANK_SIZE > SZ_4G)
		return -ERANGE;
	base -= dram;
	for (i = 0; i < 8; i++)
		map[i / 4] |= ((base + i * MD1_BANK_SIZE) >> 24 | 1) << i % 4 * 8;
	return regmap_bulk_write(md->infracfg, reg, map, 2);
}

/* None of this is undone: it matters only to a powered modem. */
static int md1_setup_memory(struct md1 *md)
{
	phys_addr_t smem = md->shared_mem->base;
	int ret;

	memset(md->smem, 0, 2 * SMEM_PART);
	ret = md1_map_banks(md, INFRA_MD1_BANK0, md->image_mem->base);
	if (!ret)
		ret = md1_map_banks(md, INFRA_MD1_BANK4,
				    round_down(smem, MD1_BANK_SIZE));
	if (!ret)
		ret = md1_protect(md, MPU_REGION_SHARED, smem, SMEM_PART,
				  MPU_ATTR_SHARED);
	return ret;
}

/* Power and clocks */

/* The modem's bit of both status registers: all or nothing when it is done. */
static unsigned int md1_power_status(struct md1 *md)
{
	unsigned int sta = 0, sta2 = 0;

	regmap_read(md->spm, SPM_PWR_STATUS, &sta);
	regmap_read(md->spm, SPM_PWR_STATUS_2ND, &sta2);
	return (sta & SPM_PWR_STATUS_MD1) | (sta2 & SPM_PWR_STATUS_MD1) << 1;
}

static int md1_wait_power(struct md1 *md, bool on)
{
	unsigned int sta;

	return read_poll_timeout(md1_power_status, sta, sta == (on ? 3 : 0),
				 100, USEC_PER_SEC, false, md);
}

/* vendor clk-mt6797-pg.c spm_mtcmos_ctrl_md1() */
static int md1_domain_on(struct md1 *md)
{
	unsigned int sta;
	int ret;

	regmap_write(md->spm, SPM_POWERON_CONFIG_EN, SPM_POWERON_CONFIG_KEY);
	regmap_clear_bits(md->spm, SPM_MD_EXT_BUCK_ISO, BIT(0));
	regmap_set_bits(md->spm, SPM_MD1_PWR_CON, PWR_ON);
	regmap_set_bits(md->spm, SPM_MD1_PWR_CON, PWR_ON_2ND);
	ret = md1_wait_power(md, true);
	if (ret)
		return ret;
	regmap_clear_bits(md->spm, SPM_MD1_PWR_CON, PWR_CLK_DIS);
	regmap_clear_bits(md->spm, SPM_MD1_PWR_CON, PWR_ISO);
	regmap_clear_bits(md->spm, SPM_MD1_PWR_CON, PWR_SRAM_PDN);
	regmap_clear_bits(md->infracfg, INFRA_TOPAXI_PROTECTEN,
			  INFRA_PROTECT_MD1);
	ret = regmap_read_poll_timeout(md->infracfg, INFRA_TOPAXI_PROTECTSTA1,
				       sta, !(sta & INFRA_PROTECT_MD1),
				       100, USEC_PER_SEC);
	if (ret)
		return ret;
	return regmap_set_bits(md->spm, SPM_MD1_PWR_CON, PWR_RST_B);
}

static int md1_domain_off(struct md1 *md)
{
	unsigned int sta;
	int ret;

	regmap_set_bits(md->infracfg, INFRA_TOPAXI_PROTECTEN, INFRA_PROTECT_MD1);
	ret = regmap_read_poll_timeout(md->infracfg, INFRA_TOPAXI_PROTECTSTA1, sta,
				       (sta & INFRA_PROTECT_MD1) == INFRA_PROTECT_MD1,
				       100, USEC_PER_SEC);
	if (ret)
		dev_warn(md->dev, "the bus does not become idle\n");
	regmap_set_bits(md->spm, SPM_MD1_PWR_CON, PWR_SRAM_PDN);
	regmap_set_bits(md->spm, SPM_MD1_PWR_CON, PWR_ISO);
	regmap_set_bits(md->spm, SPM_MD1_PWR_CON, PWR_CLK_DIS);
	regmap_clear_bits(md->spm, SPM_MD1_PWR_CON, PWR_RST_B);
	regmap_clear_bits(md->spm, SPM_MD1_PWR_CON, PWR_ON);
	regmap_clear_bits(md->spm, SPM_MD1_PWR_CON, PWR_ON_2ND);
	ret = md1_wait_power(md, false);
	if (ret)
		return ret;
	return regmap_set_bits(md->spm, SPM_MD_EXT_BUCK_ISO, BIT(0));
}

static void md1_rails_off(struct md1 *md, unsigned int count)
{
	while (count--)
		regulator_disable(md->rail[count]);
}

static int md1_rails_on(struct md1 *md)
{
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(md1_rails); i++) {
		int uv = md1_rails[i].uv;

		ret = uv ? regulator_set_voltage(md->rail[i], uv, uv) : 0;
		if (!ret)
			ret = regulator_enable(md->rail[i]);
		if (ret) {
			dev_err(md->dev, "%s: %d\n", md1_rails[i].name, ret);
			md1_rails_off(md, i);
			return ret;
		}
	}
	usleep_range(300, 400);
	return 0;
}

static int md1_power_off(struct md1 *md)
{
	int ret = md1_domain_off(md);

	if (ret) {
		dev_err(md->dev, "the modem does not power down\n");
		md->broken = true;
		return ret;
	}
	regmap_write(md->apmixed, APMIXED_MDPLL1_CON0, md->old_mdpll1);
	regmap_update_bits(md->apmixed, APMIXED_AP_PLL_CON0, BIT(1),
			   md->old_ap_pll);
	regmap_update_bits(md->infracfg, INFRA_SRCCLKENA, INFRA_SRCCLKENA_MASK,
			   md->old_srcclkena);
	regmap_update_bits(md->spm, SPM_MDBSI_CON, MDBSI_MODEM_CLK_BUF,
			   md->old_mdbsi);
	md1_rails_off(md, ARRAY_SIZE(md1_rails));
	return 0;
}

static int md1_power_on(struct md1 *md)
{
	int ret;

	ret = regmap_read(md->spm, SPM_MDBSI_CON, &md->old_mdbsi) ?:
	      regmap_read(md->infracfg, INFRA_SRCCLKENA, &md->old_srcclkena) ?:
	      regmap_read(md->apmixed, APMIXED_MDPLL1_CON0, &md->old_mdpll1) ?:
	      regmap_read(md->apmixed, APMIXED_AP_PLL_CON0, &md->old_ap_pll);
	if (ret)
		return ret;
	ret = md1_rails_on(md);
	if (ret)
		return ret;
	regmap_set_bits(md->spm, SPM_MDBSI_CON, MDBSI_MODEM_CLK_BUF);
	udelay(2);
	ret = md1_domain_on(md);
	if (ret) {
		dev_err(md->dev, "the modem does not power up\n");
		md1_power_off(md);
		return ret;
	}
	return regmap_update_bits(md->infracfg, INFRA_SRCCLKENA,
				  INFRA_SRCCLKENA_MASK, INFRA_SRCCLKENA_MD1);
}

static void md1_set(void __iomem *reg, u32 bits)
{
	writel(readl(reg) | bits, reg);
}

static void md1_clear(void __iomem *reg, u32 bits)
{
	writel(readl(reg) & ~bits, reg);
}

static int md1_wait(void __iomem *reg, u32 bits)
{
	u32 val;

	return readl_poll_timeout(reg, val, (val & bits) == bits, 10, 100000);
}

/* vendor cldma_platform.c md1_pll_init() */
static int md1_start_plls(struct md1 *md)
{
	void __iomem *bus = md->bus, *l1 = md->l1;
	int ret;

	regmap_write(md->apmixed, APMIXED_MDPLL1_CON0, 0x2ee8);
	md1_set(bus + MD_CLKSW_20, BIT(26));
	md1_set(bus + MD_TOP_PLL_10, BIT(16));
	md1_set(bus + MD_TOP_PLL_14, BIT(16));
	regmap_set_bits(md->apmixed, APMIXED_MDPLL1_CON0, BIT(0));
	regmap_set_bits(md->apmixed, APMIXED_AP_PLL_CON0, BIT(1));
	usleep_range(200, 300);
	regmap_clear_bits(md->apmixed, APMIXED_MDPLL1_CON0, BIT(0));
	regmap_clear_bits(md->apmixed, APMIXED_MDPLL1_CON0, BIT(7));
	md1_clear(bus + MD_TOP_PLL_10, BIT(16));
	md1_clear(bus + MD_TOP_PLL_14, BIT(16));
	md1_clear(bus + MD_CLKSW_20, BIT(26));
	regmap_clear_bits(md->apmixed, APMIXED_MDPLL1_CON0, BIT(9));

	/* Clock gating by hardware */
	md1_set(bus + MD_L1_PMS, 0x7);
	md1_set(bus + MD_PSMCU_AO_CLK_CTL, 0x82);
	md1_set(l1 + L1_MCU_PWR_AWARE, BIT(16));
	md1_set(l1 + L1_AO_PWR_AWARE, BIT(16));
	writel(0x0000fde7, l1 + L1_BUSL2DCM_CON3);
	writel(0x1000fde7, l1 + L1_BUSL2DCM_CON3);
	writel(0x0001fde7, l1 + L1_MCU_DCM_CON);
	writel(0, l1 + L1_MCU_DCM_CON2);
	writel(0x80000000, l1 + L1_MCU_DCM_CON2);

	/* Switch the modem's clocks over to the PLLs as they lock */
	ret = md1_wait(bus + MD_PLL_STS, BIT(0));
	if (ret)
		return ret;
	md1_set(bus + MD_CLKSEL_CTL, BIT(1));
	ret = md1_wait(bus + MD_PLL_STS, BIT(1));
	if (ret)
		return ret;
	md1_set(bus + MD_CLKSEL_CTL, BIT(8));
	writel(0x30302020, bus + MD_FLEXCKGEN_SEL1);
	writel(0x00002030, bus + MD_FLEXCKGEN_SEL2);
	ret = md1_wait(bus + MD_PLL_STS, 0x90) ?:
	      md1_wait(bus + MD_FLEXCKGEN_STS0, 0x80800000) ?:
	      md1_wait(bus + MD_FLEXCKGEN_STS1, 0x80808080) ?:
	      md1_wait(bus + MD_FLEXCKGEN_STS2, 0x8080);
	if (ret)
		return ret;
	md1_set(bus + MD_CLKSEL_CTL, 0x3fe00);
	writel(0x30203031, bus + MD_FLEXCKGEN_SEL0);
	writel(0x67550000, bus + MD_GLOBAL_DUMMY);
	md1_set(l1 + L1_DCM_PLLCK_SEL, BIT(7));
	ret = md1_wait(bus + MD_FLEXCKGEN_STS0, BIT(7));
	if (ret)
		return ret;
	md1_set(bus + MD_CLKSEL_CTL, BIT(0));
	return 0;
}

/* Drop what an earlier run left: a signal the modem does not expect kills it. */
static void md1_reset_ccif(struct md1 *md)
{
	void __iomem *side[] = { md->ap_ccif, md->md_ccif };
	unsigned int i, ch;

	for (i = 0; i < ARRAY_SIZE(side); i++) {
		u32 busy = readl(side[i] + CCIF_BUSY);

		/* A claimed channel is free again once it was signalled ... */
		for (ch = 0; ch < CCIF_CHANNELS; ch++)
			if (busy & BIT(ch))
				writel(ch, side[i] + CCIF_TCHNUM);
	}
	for (i = 0; i < ARRAY_SIZE(side); i++) {
		/* ... and the other side has acknowledged it. */
		writel(GENMASK(CCIF_CHANNELS - 1, 0), side[i] + CCIF_ACK);
		memset_io(side[i] + CCIF_SRAM, 0, CCIF_SRAM_SIZE);
	}
}

/* Handshake */

/* Return the next handshake message, with or without the magic of the first. */
static struct sk_buff *md1_wait_handshake(struct md1 *md, bool first)
{
	unsigned int i;

	for (i = 0; i < HS_MESSAGES; i++) {
		struct sk_buff *skb = ccci_wait_control(&md->ccci);
		const struct ccci_header *hdr;
		u32 msg;

		if (IS_ERR(skb))
			return skb;
		hdr = (const struct ccci_header *)skb->data;
		msg = le32_to_cpu(hdr->data[1]);
		if (msg == CCCI_MSG_HS &&
		    first == (le32_to_cpu(hdr->reserved) == HS_MAGIC))
			return skb;
		kfree_skb(skb);
		if (msg == CCCI_MSG_EXCEPTION)
			return ERR_PTR(-EIO);
	}
	return ERR_PTR(-EPROTO);
}

static int md1_handshake1(struct md1 *md)
{
	const struct md1_md_query *query;
	struct sk_buff *skb;
	int ret = 0;

	skb = md1_wait_handshake(md, true);
	if (IS_ERR(skb))
		return PTR_ERR(skb);
	query = (const void *)(skb->data + sizeof(struct ccci_header));
	if (skb->len != sizeof(struct ccci_header) + sizeof(*query) ||
	    le32_to_cpu(query->head) != HS_MD_PATTERN ||
	    le32_to_cpu(query->tail) != HS_MD_PATTERN)
		ret = -EPROTO;
	else
		memcpy(md->md_feature, query->feature, HS_FEATURES);
	kfree_skb(skb);
	return ret;
}

enum {
	FEATURE_NOT_EXIST,
	FEATURE_NOT_SUPPORTED,
	FEATURE_MUST,
	FEATURE_OPTIONAL,
	FEATURE_BACKWARD,
};

/* The features that have an answer; for those not in the switch it is zero. */
#define AP_FEATURES	(BIT(0) | BIT(1) | BIT(4) | BIT(5) | GENMASK(13, 7) | \
			 BIT(19) | BIT(20))

/*
 * vendor ccci_modem.c config_ap_side_feature() and
 * ccci_md_prepare_runtime_data().  Every version on this side is 0.  Returns
 * the length written, which is less than SMEM_RUNTIME_SIZE.
 */
static int md1_runtime_data(struct md1 *md, u32 smem, u8 *out)
{
	time64_t now = ktime_get_real_seconds();
	unsigned int i;
	u8 *p = out;

	BUILD_BUG_ON(HS_FEATURES * 24 > SMEM_RUNTIME_SIZE);
	for (i = 0; i < HS_FEATURES; i++) {
		u8 want = md->md_feature[i] & 0xf;
		u8 version = md->md_feature[i] >> 4;
		bool have = i < 32 && AP_FEATURES & BIT(i);
		__le32 data[4] = { };
		u32 len = 16;
		u8 info = 0;

		switch (want) {
		case FEATURE_MUST:
			if (!have) {
				dev_err(md->dev, "the modem needs feature %u\n", i);
				return -EOPNOTSUPP;
			}
			info = md->md_feature[i];
			break;
		case FEATURE_NOT_EXIST:
			info = md->md_feature[i];
			break;
		case FEATURE_OPTIONAL:
			info = !version && have ? FEATURE_MUST :
						  FEATURE_NOT_SUPPORTED;
			break;
		case FEATURE_BACKWARD:
			info = FEATURE_MUST;
			break;
		}

		switch (i) {
		case 0:		/* start-up channel; mode 0 is a normal boot */
			data[0] = cpu_to_le32(CCCI_CONTROL_RX);
			break;
		case 1:		/* exception area */
			data[0] = cpu_to_le32(smem);
			data[1] = cpu_to_le32(SMEM_RUNTIME);
			len = 8;
			break;
		case 4:		/* memory shared between MD1 and MD3 */
			data[0] = cpu_to_le32(smem + SMEM_PART);
			data[1] = cpu_to_le32(SMEM_PART);
			len = 8;
			break;
		case 7:		/* random seed */
			data[0] = cpu_to_le32(get_random_u32());
			break;
		case 10:	/* check sequence numbers; the modem polls */
			data[0] = cpu_to_le32(BIT(0) | BIT(1));
			break;
		case 11:	/* UTC */
			data[0] = cpu_to_le32(lower_32_bits(now));
			data[1] = cpu_to_le32(upper_32_bits(now));
			break;
		case 13:	/* image */
			data[0] = cpu_to_le32(md->image_mem->base);
			data[1] = cpu_to_le32(md->image_size);
			len = 8;
			break;
		case 20:	/* longest packet to the AP */
			data[0] = cpu_to_le32(CLDMA_BUF_SIZE -
					      sizeof(struct ccci_header));
			len = 4;
			break;
		}
		if ((info & 0xf) != FEATURE_MUST)
			len = 0;

		p[0] = i;
		p[1] = info;
		put_unaligned_le16(0, p + 2);
		put_unaligned_le32(len, p + 4);
		memcpy(p + 8, data, len);
		p += 8 + len;
	}
	return p - out;
}

static int md1_handshake2(struct md1 *md)
{
	u32 smem = MD1_BANK4_ADDR + (md->shared_mem->base & (MD1_BANK_SIZE - 1));
	struct md1_ap_query query = {
		.head = cpu_to_le32(HS_AP_PATTERN),
		.feature[1] = 1 << 4,
		.share_memory_support = cpu_to_le32(1),
		.ap_rt_addr = cpu_to_le32(smem + SMEM_RUNTIME),
		.ap_rt_size = cpu_to_le32(SMEM_RUNTIME_SIZE),
		.md_rt_addr = cpu_to_le32(smem + SMEM_RUNTIME + SMEM_RUNTIME_SIZE),
		.md_rt_size = cpu_to_le32(SMEM_RUNTIME_SIZE),
		.mpu_start = cpu_to_le32(smem),
		.mpu_size = cpu_to_le32(2 * SMEM_PART),
		.tail = cpu_to_le32(HS_AP_PATTERN),
	};
	struct sk_buff *skb;
	int ret;

	ret = md1_protect_hw(md, md1_hw_attr(&md->check));
	if (ret)
		return ret;
	ret = md1_runtime_data(md, smem, md->smem + SMEM_RUNTIME);
	if (ret < 0)
		return ret;
	/* The data is in memory before the modem is told about it. */
	wmb();
	ret = ccci_send_control(&md->ccci, HS_MAGIC, &query, sizeof(query));
	if (ret)
		return ret;
	skb = md1_wait_handshake(md, false);
	if (IS_ERR(skb))
		return PTR_ERR(skb);
	kfree_skb(skb);
	return 0;
}

/* Remote processor */

static irqreturn_t md1_ccif_irq(int irq, void *data)
{
	struct md1 *md = data;
	u32 ch = readl(md->ap_ccif + CCIF_RCHNUM);

	writel(ch, md->ap_ccif + CCIF_ACK);
	if (ch & CCIF_SEQ_ERROR)
		dev_err_ratelimited(md->dev, "the modem missed a packet\n");
	if (ch & CCIF_EXCEPTION)
		rproc_report_crash(md->rproc, RPROC_FATAL_ERROR);
	return IRQ_HANDLED;
}

static irqreturn_t md1_wdt_irq(int irq, void *data)
{
	struct md1 *md = data;

	rproc_report_crash(md->rproc, RPROC_WATCHDOG);
	return IRQ_HANDLED;
}

static int md1_load(struct rproc *rproc, const struct firmware *fw)
{
	struct md1 *md = rproc->priv;

	return md1_parse_image(md, fw);
}

static int md1_stop(struct rproc *rproc)
{
	struct md1 *md = rproc->priv;
	int ret, err;

	disable_irq(md->wdt_irq);
	disable_irq(md->ccif_irq);
	ret = ccci_stop(&md->ccci);
	err = md1_power_off(md);
	if (ret)
		md->broken = true;
	/* An engine that still runs needs its clock. */
	else
		clk_bulk_disable_unprepare(ARRAY_SIZE(md->clks), md->clks);
	return ret ?: err;
}

static int md1_start(struct rproc *rproc)
{
	struct md1 *md = rproc->priv;
	int ret;

	if (md->broken)
		return -EIO;
	ret = md1_find_memory(md);
	if (!ret)
		ret = md1_check_loaded(md);
	md->image = NULL;
	if (ret)
		return ret;
	if (md1_power_status(md)) {
		dev_err(md->dev, "the modem is already powered\n");
		return -EBUSY;
	}

	if (!md->smem) {
		md->smem = devm_memremap(md->dev, md->shared_mem->base,
					 2 * SMEM_PART, MEMREMAP_WC);
		if (IS_ERR(md->smem)) {
			ret = PTR_ERR(md->smem);
			md->smem = NULL;
			return ret;
		}
	}
	ret = md1_setup_memory(md);
	if (ret)
		return ret;

	/* An access to CCIF or CLDMA without its clock hangs the bus. */
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(md->clks), md->clks);
	if (ret)
		return ret;
	md1_reset_ccif(md);
	ret = md1_power_on(md);
	if (ret)
		goto clocks_off;
	ret = md1_start_plls(md);
	if (ret) {
		dev_err(md->dev, "the modem's PLLs do not lock\n");
		goto power_off;
	}
	/* The modem starts its watchdogs itself. */
	writel(0x55000008, md->bus + MD_WDT);
	writel(0x2200, md->l1 + L1_WDT);
	writel(0x7, md->bus + MD_L1_PMS);
	writel(0x1, md->l1 + L1_EMI_STEP);
	writel(0x81, md->l1 + L1_EMI_STEP);
	ret = md1_protect_hw(md, MPU_ATTR_MD_HW_BOOT);
	if (ret)
		goto power_off;

	ret = ccci_start(&md->ccci);
	if (ret)
		goto power_off;
	enable_irq(md->ccif_irq);
	enable_irq(md->wdt_irq);
	writel(1, md->bus + MD_BOOT_VECTOR_EN);
	ret = md1_handshake1(md);
	if (!ret)
		ret = md1_handshake2(md);
	if (ret) {
		dev_err(md->dev, "no handshake: %d\n", ret);
		cldma_log(&md->ccci.cldma);
	} else {
		ret = ccci_ready(&md->ccci);
	}
	if (ret)
		md1_stop(rproc);
	return ret;

power_off:
	md1_power_off(md);
clocks_off:
	clk_bulk_disable_unprepare(ARRAY_SIZE(md->clks), md->clks);
	return ret;
}

static const struct rproc_ops md1_rproc_ops = {
	.load = md1_load,
	.start = md1_start,
	.stop = md1_stop,
};

static int md1_parse_sims(struct md1 *md)
{
	static const struct {
		const char *name;
		unsigned int attr;
	} props[] = {
		{ "debounce-delay-ms", MD1_SIM_DEBOUNCE_MS },
		{ "mediatek,socket-type", MD1_SIM_SOCKET_TYPE },
		{ "mediatek,dedicated-eint", MD1_SIM_DEDICATED },
		{ "mediatek,source-pin", MD1_SIM_SOURCE_PIN },
	};

	for_each_available_child_of_node_scoped(md->dev->of_node, child) {
		struct md1_sim *sim;
		u32 reg, eint[2], value;
		unsigned int i;

		if (of_property_read_u32(child, "reg", &reg) || !reg ||
		    reg > MD1_SIMS)
			return dev_err_probe(md->dev, -EINVAL, "bad SIM slot\n");
		sim = &md->ccci.sim[reg - 1];
		sim->present = true;
		for (i = 0; i < ARRAY_SIZE(props); i++) {
			if (of_property_read_u32(child, props[i].name, &value))
				continue;
			sim->value[props[i].attr] = value;
			sim->valid |= BIT(props[i].attr);
		}
		if (of_property_read_u32_array(child, "mediatek,eint", eint, 2))
			continue;
		sim->value[MD1_SIM_EINT_NUMBER] = eint[0];
		sim->value[MD1_SIM_POLARITY] =
			!!(eint[1] & (IRQ_TYPE_EDGE_RISING | IRQ_TYPE_LEVEL_HIGH));
		sim->value[MD1_SIM_SENSITIVITY] = !!(eint[1] & IRQ_TYPE_EDGE_BOTH);
		sim->valid |= BIT(MD1_SIM_EINT_NUMBER) | BIT(MD1_SIM_POLARITY) |
			      BIT(MD1_SIM_SENSITIVITY);
	}
	return 0;
}

static struct reserved_mem *md1_reserved_mem(struct device *dev, int index)
{
	struct device_node *np __free(device_node) =
		of_parse_phandle(dev->of_node, "memory-region", index);

	return np ? of_reserved_mem_lookup(np) : NULL;
}

/* A clock controller, which has no "syscon" compatible. */
static struct regmap *md1_apmixedsys(struct device *dev)
{
	struct device_node *np __free(device_node) =
		of_parse_phandle(dev->of_node, "mediatek,apmixedsys", 0);

	return np ? device_node_to_regmap(np) : ERR_PTR(-ENODEV);
}

static int md1_get_resources(struct platform_device *pdev, struct md1 *md)
{
	struct cldma *cldma = &md->ccci.cldma;
	struct device *dev = &pdev->dev;
	unsigned int i;

	md->infracfg = syscon_regmap_lookup_by_phandle(dev->of_node,
						       "mediatek,infracfg");
	if (IS_ERR(md->infracfg))
		return dev_err_probe(dev, PTR_ERR(md->infracfg), "no infracfg\n");
	md->spm = syscon_regmap_lookup_by_phandle(dev->of_node, "mediatek,spm");
	if (IS_ERR(md->spm))
		return dev_err_probe(dev, PTR_ERR(md->spm), "no SPM\n");
	md->apmixed = md1_apmixedsys(dev);
	if (IS_ERR(md->apmixed))
		return dev_err_probe(dev, PTR_ERR(md->apmixed), "no apmixedsys\n");

	cldma->infracfg = md->infracfg;
	cldma->ao = devm_platform_ioremap_resource_byname(pdev, "ap-cldma-ao");
	if (IS_ERR(cldma->ao))
		return PTR_ERR(cldma->ao);
	cldma->pdn = devm_platform_ioremap_resource_byname(pdev, "ap-cldma-pdn");
	if (IS_ERR(cldma->pdn))
		return PTR_ERR(cldma->pdn);
	md->ap_ccif = devm_platform_ioremap_resource_byname(pdev, "ap-ccif");
	if (IS_ERR(md->ap_ccif))
		return PTR_ERR(md->ap_ccif);
	md->md_ccif = devm_platform_ioremap_resource_byname(pdev, "md-ccif");
	if (IS_ERR(md->md_ccif))
		return PTR_ERR(md->md_ccif);
	md->bus = devm_platform_ioremap_resource_byname(pdev, "md-bus");
	if (IS_ERR(md->bus))
		return PTR_ERR(md->bus);
	md->l1 = devm_platform_ioremap_resource_byname(pdev, "md-l1");
	if (IS_ERR(md->l1))
		return PTR_ERR(md->l1);

	cldma->irq = platform_get_irq_byname(pdev, "cldma");
	if (cldma->irq < 0)
		return cldma->irq;
	md->ccif_irq = platform_get_irq_byname(pdev, "ccif");
	if (md->ccif_irq < 0)
		return md->ccif_irq;
	md->wdt_irq = platform_get_irq_byname(pdev, "md-wdt");
	if (md->wdt_irq < 0)
		return md->wdt_irq;

	for (i = 0; i < ARRAY_SIZE(md1_rails); i++) {
		md->rail[i] = devm_regulator_get(dev, md1_rails[i].name);
		if (IS_ERR(md->rail[i]))
			return dev_err_probe(dev, PTR_ERR(md->rail[i]), "no %s supply\n",
					     md1_rails[i].name);
	}
	for (i = 0; i < ARRAY_SIZE(md->clks); i++)
		md->clks[i].id = md1_clocks[i];
	return devm_clk_bulk_get(dev, ARRAY_SIZE(md->clks), md->clks);
}

static int md1_probe(struct platform_device *pdev)
{
	const char *firmware = MD1_FIRMWARE;
	struct device *dev = &pdev->dev;
	struct rproc *rproc;
	struct md1 *md;
	int ret;

	of_property_read_string(dev->of_node, "firmware-name", &firmware);
	rproc = devm_rproc_alloc(dev, "mt6797-md1", &md1_rproc_ops, firmware,
				 sizeof(*md));
	if (!rproc)
		return -ENOMEM;
	/* The modem needs its file server in user space to start. */
	rproc->auto_boot = false;
	md = rproc->priv;
	md->dev = dev;
	md->rproc = rproc;
	md->ccci.dev = dev;
	md->ccci.rproc = rproc;
	platform_set_drvdata(pdev, md);

	ret = md1_get_resources(pdev, md);
	if (ret)
		return ret;
	ret = md1_parse_sims(md);
	if (ret)
		return ret;
	md->image_mem = md1_reserved_mem(dev, 0);
	md->shared_mem = md1_reserved_mem(dev, 1);

	ret = devm_request_irq(dev, md->ccif_irq, md1_ccif_irq, IRQF_NO_AUTOEN,
			       "mt6797-md1-ccif", md);
	if (ret)
		return ret;
	ret = devm_request_irq(dev, md->wdt_irq, md1_wdt_irq, IRQF_NO_AUTOEN,
			       "mt6797-md1-wdt", md);
	if (ret)
		return ret;
	ret = ccci_init(&md->ccci);
	if (ret)
		return ret;

	/* Calls and messages wake the system up. */
	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;
	ret = devm_pm_set_wake_irq(dev, md->ccci.cldma.irq);
	if (ret)
		return ret;
	return devm_rproc_add(dev, rproc);
}

static void md1_shutdown(struct platform_device *pdev)
{
	struct md1 *md = platform_get_drvdata(pdev);

	rproc_shutdown(md->rproc);
}

static const struct of_device_id md1_of_match[] = {
	{ .compatible = "mediatek,mt6797-md1" },
	{ }
};
MODULE_DEVICE_TABLE(of, md1_of_match);

static struct platform_driver md1_driver = {
	.probe = md1_probe,
	.shutdown = md1_shutdown,
	.driver = {
		.name = "mt6797-md1",
		.of_match_table = md1_of_match,
		/* The file device may be open; rmmod waits for that. */
		.suppress_bind_attrs = true,
	},
};
module_platform_driver(md1_driver);

MODULE_FIRMWARE(MD1_FIRMWARE);
MODULE_DESCRIPTION("MediaTek MT6797 modem (MD1) driver");
MODULE_LICENSE("GPL");
