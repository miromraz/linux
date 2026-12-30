/* SPDX-License-Identifier: GPL-2.0 */
/*
 * KUnit helpers for the camera sensors of the Galaxy A52: run a driver's own
 * start sequence on a bus that records it, and compare it with the table of
 * the stock sensor module.
 *
 * The stock tables are not part of the kernel. Without the files
 * a52q-sensor-test/<sensor>-<stock mode>.bin these cases skip. A file is all
 * le16: width, height, line length, frame length, frame rate * 100, width and
 * height of the phase-detect stream, count; then count times address, value,
 * bytes of the value.
 */
#ifndef CCI_MODE_TEST_H
#define CCI_MODE_TEST_H

#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/crc32.h>
#include <linux/firmware.h>
#include <linux/i2c.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/unaligned.h>

struct cci_test_write {
	u16 reg, val, len;
};

struct cci_test {
	struct device *dev;
	struct regmap *regmap;
	struct i2c_client client;
	unsigned int num;
	struct cci_test_write log[5120];
};

struct cci_test_stock {
	u16 width, height, llp, fll, fps100, pd_width, pd_height, num;
	struct cci_test_write regs[];
};

/* One mode of a driver */
struct cci_test_case {
	unsigned int index;
	const char *stock;	/* its file, NULL when stock has no such mode */
	u32 crc;		/* all writes of a start with default controls */
	bool raw_only;		/* more than one VFE can process */
};

static int cci_test_write(void *context, const void *data, size_t count)
{
	struct cci_test *t = context;
	const u8 *p = data;

	/* several 16-bit registers in one transfer; 0x6f12: Samsung's data port */
	if (count > 4 && !(count % 2)) {
		u16 reg = get_unaligned_be16(p);
		u8 one[4];

		for (size_t i = 2; i < count; i += 2) {
			put_unaligned_be16(reg == 0x6f12 ? reg : reg + i - 2, one);
			memcpy(one + 2, p + i, 2);
			if (cci_test_write(context, one, sizeof(one)))
				return -EINVAL;
		}
		return 0;
	}
	if (count < 3 || count > 4 || t->num == ARRAY_SIZE(t->log))
		return -EINVAL;
	t->log[t->num++] = (struct cci_test_write){
		.reg = get_unaligned_be16(p),
		.val = count == 4 ? get_unaligned_be16(p + 2) : p[2],
		.len = count - 2,
	};
	return 0;
}

/* No start reads; without it regmap does not use the write above */
static int cci_test_read(void *context, const void *reg, size_t reg_size,
			 void *val, size_t val_size)
{
	return -EIO;
}

static void cci_test_pm_disable(void *dev)
{
	pm_runtime_disable(dev);
}

static struct cci_test *cci_test_init(struct kunit *test)
{
	static const struct regmap_bus bus = {
		.write = cci_test_write,
		.read = cci_test_read,
	};
	/* as devm_cci_regmap_init_i2c() */
	static const struct regmap_config config = {
		.reg_bits = 16,
		.val_bits = 8,
		.reg_format_endian = REGMAP_ENDIAN_BIG,
		.disable_locking = true,
	};
	struct cci_test *t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, t);
	t->dev = kunit_device_register(test, "cci-mode-test");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t->dev);
	t->regmap = devm_regmap_init(t->dev, &bus, t, &config);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, t->regmap);

	/* suspended: control changes must not reach the sensor */
	device_initialize(&t->client.dev);
	pm_runtime_enable(&t->client.dev);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, cci_test_pm_disable,
							&t->client.dev), 0);
	return t;
}

/* As runtime PM leaves the sensor for a start */
static void cci_test_resume(struct kunit *test, struct cci_test *t)
{
	KUNIT_EXPECT_EQ(test, t->num, 0);
	KUNIT_ASSERT_EQ(test, pm_runtime_resume_and_get(&t->client.dev), 0);
}

/* The 16 bits at a register after all writes; page: value of 0xfcfc, 0 = none */
static u16 cci_test_reg(const struct cci_test *t, u16 page, u16 reg)
{
	u16 now = 0, val = 0;
	unsigned int i, j;

	for (i = 0; i < t->num; i++) {
		const struct cci_test_write *w = &t->log[i];

		if (w->reg == 0xfcfc)
			now = w->val;
		if (now != page)
			continue;
		for (j = 0; j < w->len; j++) {
			u8 byte = w->val >> (8 * (w->len - 1 - j));

			if (w->reg + j == reg)
				val = byte << 8 | (val & 0xff);
			else if (w->reg + j == reg + 1)
				val = (val & 0xff00) | byte;
		}
	}
	return val;
}

static const struct cci_test_stock *cci_test_stock(struct kunit *test, struct cci_test *t,
						   const char *name)
{
	const struct firmware *fw;
	struct cci_test_stock *s;
	unsigned int i;
	size_t num;
	char path[48];

	snprintf(path, sizeof(path), "a52q-sensor-test/%s.bin", name);
	if (firmware_request_nowarn(&fw, path, t->dev))
		kunit_skip(test, "no stock table");
	num = fw->size / 2;
	s = kunit_kzalloc(test, fw->size, GFP_KERNEL);
	if (s)
		for (i = 0; i < num; i++)
			((u16 *)s)[i] = get_unaligned_le16(fw->data + 2 * i);
	release_firmware(fw);
	KUNIT_ASSERT_NOT_NULL(test, s);
	KUNIT_ASSERT_GE(test, num, 8);
	KUNIT_ASSERT_EQ(test, num, 8 + 3 * s->num);
	return s;
}

/*
 * The writes from first on are the stock table, in its order. A register of
 * ours[] is written with our value instead.
 */
static void cci_test_expect_stock(struct kunit *test, const struct cci_test *t,
				  unsigned int first, const struct cci_test_stock *stock,
				  const struct cci_reg_sequence *ours, unsigned int num_ours)
{
	unsigned int i, j;

	KUNIT_ASSERT_LE(test, first + stock->num, t->num);
	for (i = 0; i < stock->num; i++) {
		const struct cci_test_write *w = &t->log[first + i];
		u16 val = stock->regs[i].val;

		for (j = 0; j < num_ours; j++)
			if (CCI_REG_ADDR(ours[j].reg) == w->reg)
				val = ours[j].val;
		KUNIT_ASSERT_EQ_MSG(test, w->reg, stock->regs[i].reg, "write %u", i);
		KUNIT_ASSERT_EQ_MSG(test, w->len, stock->regs[i].len, "write %u", i);
		KUNIT_ASSERT_EQ_MSG(test, w->val, val, "write %u, 0x%04x", i, w->reg);
	}
}

/*
 * One Titan 170 VFE takes one pixel per clock of the active part of a line, at
 * most 600 MHz, and camss wants 5 % margin (vfe_pix_clock()).
 */
static bool cci_test_raw_only(u64 pixel_rate, u32 width, u32 llp)
{
	return div_u64(pixel_rate * width * 105, llp * 100) > 600000000;
}

static void cci_test_case_desc(const struct cci_test_case *c, char *desc)
{
	snprintf(desc, KUNIT_PARAM_DESC_SIZE, "mode %u, stock %s", c->index,
		 c->stock ?: "none");
}

#endif
