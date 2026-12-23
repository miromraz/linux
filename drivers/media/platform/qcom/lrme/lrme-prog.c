// SPDX-License-Identifier: GPL-2.0-only
/*
 * The register program of one LRME frame, in the order stock executes it:
 * first the fetch and write engine writes, computed as the downstream KMD
 * does (cam_lrme_hw_util_process_config_hw), then the CLC configuration that
 * the stock userspace (CamX) adds.
 */

#include <linux/bits.h>
#include <linux/kernel.h>

#include "lrme-prog.h"

/* Offsets: downstream cam_lrme_hw_reg.h. Fetch client 0 is TAR, 1 is REF. */
#define FE_CLIENT(i)		(0x250 + (i) * 0xa0)
#define FE_CORE_CFG		0x00
#define FE_ADDR			0x08
#define FE_BUFFER_SIZE		0x0c
#define FE_STRIDE		0x10
#define FE_UNPACK_CFG		0x14
#define WE_COMPOSITE_MASK	0x510
#define WE_DS2_CFG		0x708	/* write client 0, not used */
#define WE_MV_CFG		0x808	/* write client 1 */
#define WE_MV_ADDR		0x814
#define WE_MV_WIDTH		0x81c
#define WE_MV_HEIGHT		0x820
#define WE_MV_PACKER		0x824
#define WE_MV_STRIDE		0x828

/* Bytes the fetch engine reads per PD10 row. */
#define FE_WIDTH		(LRME_WIDTH * 4)

/*
 * CLC configuration of the 1440x1080 preview, as captured from stock: the
 * same 23 values in all 56 captured requests of two sessions.
 */
static const struct lrme_reg lrme_clc[] = {
	{ 0x060, 0x2401 },	/* module: enable, subpel search, REF valid */
	{ 0x0a8, 0 },		/* module format */
	{ 0x068, 0x8c8c },	/* search range 12x8, step 12x8 */
	{ 0x06c, 0 },		/* offset */
	{ 0x070, 0x4b0 },	/* max allowed SAD */
	{ 0x074, 0x60 },	/* min allowed target MAD */
	{ 0x078, 0x5 },		/* meaningful SAD difference */
	{ 0x07c, 0x180 },	/* min SAD difference denominator */
	{ 0x080, 0 },		/* robustness distance map 0..7 */
	{ 0x084, 0x80 },
	{ 0x088, 0x80 },
	{ 0x08c, 0x80 },
	{ 0x090, 0x80 },
	{ 0x094, 0x80 },
	{ 0x098, 0x80 },
	{ 0x09c, 0x80 },
	{ 0x0a0, 0 },		/* downscaler crop */
	{ 0x0a4, 0 },
	{ 0x0ac, 0x1680 },	/* TAR PD unpacker */
	{ 0x0b0, 0x1680 },	/* REF PD unpacker */
	{ 0x0b4, 0 },		/* software override */
	{ 0x0b8, LRME_HEIGHT },	/* TAR height */
	{ 0x0bc, LRME_HEIGHT },	/* REF height */
};

void lrme_prog_build(struct lrme_reg prog[LRME_PROG_LEN], u32 tar, u32 ref,
		     u32 vectors)
{
	const u32 in[] = { tar, ref };
	struct lrme_reg *p = prog;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(in); i++) {
		const u32 c = FE_CLIENT(i);

		*p++ = (struct lrme_reg){ c + FE_BUFFER_SIZE,
					  LRME_IN_ROWS << 16 | FE_WIDTH };
		*p++ = (struct lrme_reg){ c + FE_ADDR, in[i] };
		*p++ = (struct lrme_reg){ c + FE_STRIDE, LRME_IN_STRIDE };
		*p++ = (struct lrme_reg){ c + FE_CORE_CFG, 1 };
		*p++ = (struct lrme_reg){ c + FE_UNPACK_CFG, 0 };	/* PD10 */
	}

	*p++ = (struct lrme_reg){ WE_MV_CFG, 1 };
	*p++ = (struct lrme_reg){ WE_MV_ADDR, vectors };
	*p++ = (struct lrme_reg){ WE_MV_WIDTH, LRME_MV_SIZE };
	*p++ = (struct lrme_reg){ WE_MV_HEIGHT, 1 };
	*p++ = (struct lrme_reg){ WE_MV_PACKER, 5 };
	*p++ = (struct lrme_reg){ WE_MV_STRIDE, LRME_MV_SIZE };
	*p++ = (struct lrme_reg){ WE_DS2_CFG, 0 };
	*p++ = (struct lrme_reg){ WE_COMPOSITE_MASK, BIT(1) };

	for (i = 0; i < ARRAY_SIZE(lrme_clc); i++)
		*p++ = lrme_clc[i];
}
