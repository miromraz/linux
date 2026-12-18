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

#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/firmware.h>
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

#define MTK_MD1_POLL_US			10000
#define MTK_MD1_POLL_COUNT		100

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

struct mtk_md1 {
	struct device *dev;
	struct regmap *infracfg;
	struct regmap *spm;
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

static int mtk_md1_power_on(struct mtk_md1 *md)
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

	/*
	 * Stop before vendor cldma_platform.c:821-851: no 0xf0c mutation,
	 * PLL script, watchdog write, MD-window access or boot release.
	 */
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

static int mtk_md1_run_power_cycle(struct mtk_md1 *md)
{
	int off_ret;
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

	ret = mtk_md1_power_on(md);
	if (!ret)
		dev_info(md->dev, "MD1 rails/MTCMOS on; boot vector remains unreleased\n");

	/* Any on-path failure and the success path both end fully powered off. */
	off_ret = mtk_md1_power_off(md);
	if (off_ret) {
		dev_err(md->dev, "MD1 power-off could not be verified: %d\n", off_ret);
		if (!ret)
			ret = off_ret;
	} else if (!ret) {
		dev_info(md->dev, "MD1 power cycle complete; modem off\n");
	}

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

static struct kunit_case mtk_md1_test_cases[] = {
	KUNIT_CASE(mtk_md1_image_parser_test),
	KUNIT_CASE(mtk_md1_image_reject_test),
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
