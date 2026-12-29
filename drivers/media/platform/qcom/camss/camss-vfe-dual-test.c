// SPDX-License-Identifier: GPL-2.0
/* One picture made by two IFEs; included by camss-vfe-17x.c after the PIX tests */
#include <kunit/device.h>
#include <linux/irq.h>
#include <linux/pm_runtime.h>

struct dual_mode {
	u16 width, height, ow, oh;
};

static const struct dual_mode dual_modes[] = {
	/* recorded: photo, video */
	{ 4624, 3468, 1440, 1080 }, { 4624, 3468, 1920, 1440 },
	/* the stock library run in an emulator: 60 and 240 fps */
	{ 3328, 1872, 1920, 1080 }, { 2000, 1128, 1920, 1080 },
};

/*
 * Registers of the left and the right half in these modes. The number of
 * lines of a grid does not depend on the split and is masked.
 */
static const struct {
	u16 off;
	u32 val[ARRAY_SIZE(dual_modes)][2];
	u32 mask;
} dual_stock[] = {
	/* scalers: first column, phase, columns that go in */
	{ 0xa48, { { 0x00000000, 0x00000340 }, { 0x00000000, 0x000002c0 },
		   { 0x00000000, 0x00000280 }, { 0x00000000, 0x00000500 } }, ~0U },
	{ 0xa4c, { { 0x00000000, 0x000129b0 }, { 0x00000000, 0x0000bbf4 },
		   { 0x00000000, 0x0000ac20 }, { 0x00000000, 0x00015638 } }, ~0U },
	{ 0xa50, { { 0x80000ad6, 0x80010a23 }, { 0x80000abe, 0x80040a23 },
		   { 0x80000815, 0x80020797 }, { 0x8000055a, 0x8000050b } }, ~0U },
	{ 0xa74, { { 0x00000000, 0x000001a0 }, { 0x00000000, 0x00000160 },
		   { 0x00000000, 0x00000140 }, { 0x00000000, 0x00000280 } }, ~0U },
	{ 0xa78, { { 0x00000000, 0x000094d8 }, { 0x00000000, 0x00005dfa },
		   { 0x00000000, 0x0000ac20 }, { 0x00000000, 0x00015638 } }, ~0U },
	{ 0xa7c, { { 0x80000ad6, 0x80010a23 }, { 0x80000abe, 0x80040a23 },
		   { 0x80000815, 0x80020797 }, { 0x8000055a, 0x8000050b } }, ~0U },
	/* grids and histograms */
	{ 0xab8, { { 0, 0x2c4 }, { 0, 0x27c }, { 0, 0x284 }, { 0, 0x270 } }, 0xffff },
	{ 0xabc, { { 0x25, 0x19 }, { 0x24, 0x1a }, { 0x26, 0x18 }, { 0x2a, 0x14 } }, 0xffff },
	{ 0xad4, { { 0, 0x2ec }, { 0, 0x2d4 }, { 0, 0x2b0 }, { 0, 0x298 } }, 0xffff },
	{ 0xad8, { { 0x56b, 0x39b }, { 0x55f, 0x3a7 }, { 0x40b, 0x273 }, { 0x2ad, 0x139 } },
	  0xffff },
	{ 0xbac, { { 0, 0x2c4 }, { 0, 0x234 }, { 0, 0x250 }, { 0, 0x252 } }, 0xffff },
	{ 0xbb0, { { 0x12, 0xc }, { 0x11, 0xd }, { 0x12, 0xc }, { 0x14, 0xa } }, 0xffff },
	{ 0xbc8, { { 0, 0x2c4 }, { 0, 0x27c }, { 0, 0x284 }, { 0, 0x270 } }, 0xffff },
	{ 0xbcc, { { 0x25, 0x19 }, { 0x24, 0x1a }, { 0x26, 0x18 }, { 0x2a, 0x14 } }, 0xffff },
	{ 0xbe4, { { 0, 0x2ec }, { 0, 0x2d4 }, { 0, 0x2b0 }, { 0, 0x298 } }, 0xffff },
	{ 0xbe8, { { 0x56b, 0x39b }, { 0x55f, 0x3a7 }, { 0x40b, 0x273 }, { 0x2ad, 0x139 } },
	  0xffff },
	/* focus: the picture, the half */
	{ 0xb94, { { 0x04830907, 0x04830907 }, { 0x04830907, 0x04830907 },
		   { 0x033f067f, 0x033f067f }, { 0x01f303e7, 0x01f303e7 } }, ~0U },
	{ 0xba4, { { 0x56b, 0x511 }, { 0x55f, 0x511 }, { 0x40b, 0x3cb }, { 0x2ad, 0x285 } },
	  ~0U },
	/* crops behind the scalers: 1:4, 1:16 and the picture */
	{ 0xd88, { { 0x0000035f, 0x00000327 }, { 0x00000475, 0x00040433 },
		   { 0x000004a9, 0x0000045f }, { 0x00000523, 0x000004d7 } }, ~0U },
	{ 0xd94, { { 0x000000b7, 0x001a00c9 }, { 0x000000ef, 0x001c010b },
		   { 0x000000ef, 0x00280117 }, { 0x000000ef, 0x00460135 } }, ~0U },
	{ 0xda8, { { 0x0000035f, 0x00000327 }, { 0x00000475, 0x00040433 },
		   { 0x000004a9, 0x0000045f }, { 0x00000523, 0x000004d7 } }, ~0U },
	{ 0xdb4, { { 0x000000b7, 0x001a00c9 }, { 0x000000ef, 0x001c010b },
		   { 0x000000ef, 0x00280117 }, { 0x000000ef, 0x00460135 } }, ~0U },
	{ 0xdc8, { { 0x000000d7, 0x000200c9 }, { 0x0000011d, 0x0004010b },
		   { 0x0000012b, 0x00000117 }, { 0x00000149, 0x00060135 } }, ~0U },
	{ 0xdd4, { { 0x0000002f, 0x00080031 }, { 0x0000003f, 0x000a0041 },
		   { 0x0000003f, 0x000e0045 }, { 0x0000003f, 0x0014004b } }, ~0U },
	{ 0xde8, { { 0x000000d7, 0x000200c9 }, { 0x0000011d, 0x0004010b },
		   { 0x0000012b, 0x00000117 }, { 0x00000149, 0x00060135 } }, ~0U },
	{ 0xdf4, { { 0x0000002f, 0x00080031 }, { 0x0000003f, 0x000a0041 },
		   { 0x0000003f, 0x000e0045 }, { 0x0000003f, 0x0014004b } }, ~0U },
	{ 0xe14, { { 0x000002cf, 0x00580327 }, { 0x000003bf, 0x00740433 },
		   { 0x000003bf, 0x00a0045f }, { 0x000003bf, 0x011804d7 } }, ~0U },
	{ 0xe34, { { 0x000002cf, 0x00580327 }, { 0x000003bf, 0x00740433 },
		   { 0x000003bf, 0x00a0045f }, { 0x000003bf, 0x011804d7 } }, ~0U },
};

/* The halves as vfe_twin_get() leaves them, without power */
static void dual_join(struct kunit *test, struct vfe_device *vfe, u32 width, u32 out)
{
	const struct vfe_split *split = vfe_split_find(width, out);

	KUNIT_ASSERT_NOT_NULL(test, split);
	vfe[0].half = (struct vfe_half) { VFE_LEFT, split->left_last, split->right_first };
	vfe[1].half = (struct vfe_half) { VFE_RIGHT, split->left_last, split->right_first };
	vfe[1].borrower = &vfe[0].line[VFE_LINE_PIX];
	vfe[0].twin = &vfe[1];
	vfe[0].twin_users = 2;	/* never powered off */
}

static void dual_format(struct vfe_line *line, const struct dual_mode *m)
{
	pix_format(line, m->ow, m->oh, m->ow * m->oh * 2);
	line->fmt[MSM_VFE_PAD_SINK].width = m->width;
	line->fmt[MSM_VFE_PAD_SINK].height = m->height;
}

static void dual_clear(struct vfe_device *vfe)
{
	memset((void __force *)vfe[0].base, 0, SZ_64K);
	memset((void __force *)vfe[1].base, 0, SZ_64K);
}

/* Back to before vfe_pix_enable(), short of the resets */
static void dual_drop(struct vfe_device *vfe)
{
	struct vfe_line *line = &vfe->line[VFE_LINE_PIX];
	unsigned int i;

	for (i = 0; i < VFE_PIX_RINGS; i++)
		line->output.pix.ring[i].ops = NULL;
	for (i = 0; i < line->output.wm_num; i++)
		vfe->wm_output_map[line->output.wm_idx[i]] = VFE_LINE_NONE;
	line->output.state = VFE_OUTPUT_OFF;
}

/* What a stream of two IFEs programs, against stock's two */
static void dual_registers(struct kunit *test)
{
	static const u8 wms[] = {
		VFE_PIX_WM_Y, VFE_PIX_WM_C, VFE_PIX_WM_DS(0), VFE_PIX_WM_DS(1),
	};
	/* bytes from the left half's first column to the right one's */
	static const u32 shift[ARRAY_SIZE(dual_modes)][4] = {
		{ 720, 720, 0x2e0, 0xc0 }, { 960, 960, 0x3c0, 0x100 },
		{ 960, 960, 0x3c0, 0x100 }, { 960, 960, 0x3c0, 0x100 },
	};
	struct vfe_device *vfe = pix_test_vfe(test);
	struct vfe_line *line = &vfe->line[VFE_LINE_PIX];
	u32 mask = 0, stats = 0;
	unsigned int m, i, h;

	pix_stats_all_on(test);
	INIT_LIST_HEAD(&line->stats.pending);
	for (i = 0; i < ARRAY_SIZE(wms); i++)
		mask |= BIT(wms[i]);
	for (m = 0; m < ARRAY_SIZE(dual_modes); m++) {
		dual_clear(vfe);
		dual_format(line, &dual_modes[m]);
		dual_join(test, vfe, dual_modes[m].width, dual_modes[m].ow);
		KUNIT_ASSERT_EQ(test, vfe_pix_enable(line), 0);

		for (i = 0; i < ARRAY_SIZE(dual_stock); i++)
			for (h = 0; h < 2; h++)
				KUNIT_EXPECT_EQ_MSG(test, readl(vfe[h].base + dual_stock[i].off) &
						    dual_stock[i].mask, dual_stock[i].val[m][h],
						    "mode %u, half %u, register 0x%03x",
						    m, h, dual_stock[i].off);
		for (i = 0; i < ARRAY_SIZE(wms); i++) {
			u32 addr = VFE_BUS_WM_IMAGE_ADDR(wms[i]);

			KUNIT_EXPECT_EQ_MSG(test, readl(vfe[1].base + addr) -
					    readl(vfe[0].base + addr), shift[m][i],
					    "mode %u, write master %u", m, wms[i]);
			KUNIT_EXPECT_EQ(test, readl(vfe[1].base + VFE_BUS_WM_STRIDE(wms[i])),
					readl(vfe[0].base + VFE_BUS_WM_STRIDE(wms[i])));
		}
		/* row sums: all 16 columns, once */
		KUNIT_EXPECT_EQ(test, (readl(vfe[0].base + 0xbf0) & 0xffff) +
				(readl(vfe[1].base + 0xbf0) & 0xffff) + 2, VFE_RS_COLS);

		/* both have the same groups, in step, and the left one reports */
		stats = readl(vfe[0].base + VFE_BUS_DUAL_COMP_MASK(VFE_STATS_COMP_GRP));
		KUNIT_EXPECT_NE(test, stats, 0);
		for (h = 0; h < 2; h++) {
			void __iomem *base = vfe[h].base;

			KUNIT_EXPECT_EQ(test, readl(base + VFE_BUS_COMP_MASK(0)), 0);
			KUNIT_EXPECT_EQ(test, readl(base + VFE_BUS_COMP_MASK(1)), 0);
			KUNIT_EXPECT_EQ(test, readl(base + 0x202c), mask);
			KUNIT_EXPECT_EQ(test, readl(base + 0x2030), stats);
			KUNIT_EXPECT_EQ(test, readl(base + 0x2088), mask);
			KUNIT_EXPECT_EQ(test, readl(base + 0x208c), stats);
			KUNIT_EXPECT_EQ(test, readl(base + 0x2084), 0xffffff & ~(mask | stats));
			KUNIT_EXPECT_EQ(test, readl(base + 0x2028), h ? 0 : 0x5);
			KUNIT_EXPECT_EQ(test, readl(base + 0x207c), h ? 0x503 : 0x500);
			KUNIT_EXPECT_EQ(test, readl(base + VFE_REG_UPDATE_CMD), REG_UPDATE_PIX);
			KUNIT_EXPECT_NE(test, readl(base + VFE_CAMIF_CFG), 0);
		}
		KUNIT_EXPECT_EQ(test, readl(vfe[1].base + VFE_CORE_CFG),
				readl(vfe[0].base + VFE_CORE_CFG) | BIT(4));
		dual_drop(vfe);
	}
}

/* The shading mesh of the recordings, entered at the right half's first column */
static void dual_shading(struct kunit *test)
{
	static const struct {
		u16 width, out;
		u32 lsc[9], right[2];
	} t[] = {
		{ 4624, 1440, { 0, 0x970097, 0, 0xd794012, 0, 0, 0, 0x5e50c000, 0x23007003 },
		  { 0x5e50c007, 0x2000700a } },
		{ 4624, 1920, { 0, 0x970097, 0, 0xd794012, 0, 0, 0, 0x5e50c000, 0x23007003 },
		  { 0x5e50c007, 0x2000700a } },
	};
	struct vfe_device *vfe = pix_test_vfe(test);
	struct vfe_line *line = &vfe->line[VFE_LINE_PIX];
	struct vfe_pix_params *config = kunit_kzalloc(test, sizeof(*config), GFP_KERNEL);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, config);
	config->mask = VFE_PARAMS_LSC;
	config->lsc_enabled = true;
	for (i = 0; i < ARRAY_SIZE(t); i++) {
		memcpy(config->lsc, t[i].lsc, sizeof(t[i].lsc));
		dual_join(test, vfe, t[i].width, t[i].out);
		vfe_pix_params_registers(&vfe[0], line, config, 0);
		vfe_pix_params_registers(&vfe[1], line, config, 0);
		KUNIT_EXPECT_EQ(test, readl(vfe[0].base + 0x6d8), t[i].lsc[7]);
		KUNIT_EXPECT_EQ(test, readl(vfe[0].base + 0x6dc), t[i].lsc[8]);
		KUNIT_EXPECT_EQ(test, readl(vfe[1].base + 0x6d8), t[i].right[0]);
		KUNIT_EXPECT_EQ(test, readl(vfe[1].base + 0x6dc), t[i].right[1]);
	}
}

/* What a client may ask of two IFEs, on top of what it may ask of one */
static void dual_params(struct kunit *test)
{
	struct vfe_device *vfe = pix_test_vfe(test);
	struct vfe_line *line = &vfe->line[VFE_LINE_PIX];
	struct vfe_params *p = &line->params;
	struct vfe_params_buffer *buf = kunit_kzalloc(test, sizeof(*buf), GFP_KERNEL);
	struct vfe_pix_params *config = kunit_kzalloc(test, sizeof(*config), GFP_KERNEL);
	struct vfe_pix_params *c;
	unsigned int i, n;
	static const struct { u16 crop[4]; u32 win[2]; u16 reg; int one, two; } t[] = {
		{ { 416, 234, 2496, 1404 }, { 0, 200 }, 0, 0, 0 },
		/* zoom beside the middle */
		{ { 0, 0, 2496, 1404 }, { 0, 200 }, 0, 0, -ERANGE },
		/* a window up to each crop, and over it */
		{ {}, { 1256, 816 }, 0, 0, 0 },
		{ {}, { 1254, 820 }, 0, 0, -ERANGE },
		{ {}, { 1384, 566 }, 0, 0, 0 },
		{ {}, { 1382, 570 }, 0, 0, -ERANGE },
		/* registers that are the driver's with two */
		{ {}, { 0, 200 }, 0x6d8, 0, -EPERM },
		{ {}, { 0, 200 }, 0xf30, 0, 0 },
	};

	KUNIT_ASSERT_NOT_NULL(test, buf);
	KUNIT_ASSERT_NOT_NULL(test, config);
	pix_format(line, 1920, 1080, 1920 * 1080 * 3 / 2);
	line->fmt[MSM_VFE_PAD_SINK].width = 3328;
	line->fmt[MSM_VFE_PAD_SINK].height = 1872;
	p->registered = true;
	p->streaming = true;
	c = &buf->config;
	for (n = 0; n < 2; n++) {
		if (n)
			dual_join(test, vfe, 3328, 1920);
		for (i = 0; i < ARRAY_SIZE(t); i++) {
			unsigned int r;

			INIT_LIST_HEAD(&p->pending);
			INIT_LIST_HEAD(&p->applied);
			vfe_params_defaults(c);
			c->mask = VFE_PARAMS_BF | (t[i].crop[2] ? VFE_PARAMS_CROP : 0) |
				  (t[i].reg ? VFE_PARAMS_IQ : 0);
			memcpy(c->crop, t[i].crop, sizeof(c->crop));
			for (r = 0; r < VFE_BF_REGIONS; r++)
				c->bf_roi[r] = vfe_stats_pack_bf_window(r, 0, 0, 64, 64);
			c->bf_roi[7] = vfe_stats_pack_bf_window(7, t[i].win[0], 0,
								t[i].win[1], 64);
			c->iq.nregs = 1;
			c->iq.reg[0][0] = t[i].reg;
			list_add_tail(&buf->list, &p->pending);
			KUNIT_EXPECT_EQ_MSG(test, vfe_params_take(line, config),
					    n ? t[i].two : t[i].one, "%u IFE, case %u",
					    n + 1, i);
		}
	}
}

/* A made-up picture's statistics, measured by one IFE and by two */
static void dual_stats(struct kunit *test)
{
	static const struct { size_t cell; u16 cols, rows; } grids[] = {
		{ 24, VFE_BG_COLS, VFE_BG_ROWS }, { 24, VFE_BG_COLS, VFE_BG_ROWS },
		{ 24, VFE_TL_BG_COLS, VFE_TL_BG_ROWS }, { 2, VFE_RS_COLS, 0 },
	};
	struct vfe_device *vfe = pix_test_vfe(test);
	struct vfe_stats *stats = &vfe->line[VFE_LINE_PIX].stats;
	size_t at[4], size, g, r, col, b;
	u8 *one, *two;
	unsigned int m, i;

	pix_stats_all_on(test);
	size = vfe_stats_dma_size();
	at[0] = VFE_STATS_DMA_SIZE;
	at[1] = VFE_HDR_BE_OFFSET;
	at[2] = VFE_TL_BG_OFFSET;
	at[3] = vfe_stats_rs_offset();
	one = kunit_kzalloc(test, size, GFP_KERNEL);
	two = kunit_kzalloc(test, 2 * size, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, one);
	KUNIT_ASSERT_NOT_NULL(test, two);

	for (m = 0; m < ARRAY_SIZE(dual_modes); m++) {
		const struct dual_mode *d = &dual_modes[m];
		__le32 *bins = (void *)one, *half[2] = { (void *)two, (void *)(two + size) };
		size_t bf = vfe_stats_bf_dma(), hist = VFE_HDR_BHIST_OFFSET / 4;

		dual_join(test, vfe, d->width, d->ow);
		stats->width = d->width;
		stats->height = d->height;
		stats->stock = vfe_stock_stats_find(d->width, d->height,
						    MEDIA_BUS_FMT_SGRBG10_1X10);
		KUNIT_ASSERT_NOT_NULL(test, stats->stock);
		memset(one, 0, size);
		memset(two, 0, 2 * size);

		for (g = 0; g < ARRAY_SIZE(grids); g++) {
			size_t cell = grids[g].cell, cols = grids[g].cols;
			size_t rows = grids[g].rows ?: vfe_stats_rs_rows(d->height);
			u32 left = vfe_half_left_cells(&vfe[0].half, d->width / cols, g == 3 ?
						       VFE_SPLIT_MARGIN_RS : VFE_SPLIT_MARGIN_BG);

			KUNIT_ASSERT_GT(test, left, 0);
			KUNIT_ASSERT_LT(test, left, cols);
			for (r = 0; r < rows; r++)
				for (col = 0; col < cols; col++)
					for (b = 0; b < cell; b++) {
						u8 v = r * 7 + col * 13 + b * 29 + g + 1;

						one[at[g] + (r * cols + col) * cell + b] = v;
						/* each half stores its own columns, end to end */
						if (col < left)
							two[at[g] + (r * left + col) * cell + b] = v;
						else
							two[size + at[g] + (r * (cols - left) +
							    col - left) * cell + b] = v;
					}
		}
		/* counts add up; the bits above them are no part of a count */
		for (i = 0; i < 1024 + 256 * 3; i++) {
			size_t w = i < 1024 ? i : hist + i - 1024;

			bins[w] = cpu_to_le32(i * 1000 + 5);
			half[0][w] = cpu_to_le32((i * 400 + 2) | 0xa0000000);
			half[1][w] = cpu_to_le32((i * 600 + 3) | 0x50000000);
		}
		/* a focus region is in one of the halves, in any place */
		for (i = 0; i < VFE_BF_REGIONS; i++) {
			__le64 *w = (void *)(one + bf + 8 + i * 32);
			unsigned int side = i % 5 > 2;
			__le64 *h = (void *)(two + side * size + bf + 8 +
					     (side ? VFE_BF_REGIONS - 1 - i : i) * 32);

			w[0] = h[0] = cpu_to_le64(1000 + i);
			w[1] = h[1] = cpu_to_le64((u64)i << 54 | (7000 + i));
			w[2] = h[2] = cpu_to_le64(i * 3);
			w[3] = h[3] = cpu_to_le64(i * 5);
		}

		vfe_stats_join(&vfe[0].half, two, stats);
		KUNIT_EXPECT_MEMEQ_MSG(test, two, one, size, "mode %u", m);
	}
}

static unsigned int dual_frees;

static void dual_stub_free(struct vfe_device *vfe, size_t size, struct vfe_pix_frame *f)
{
	dual_frees++;
}

/* A streaming pair in mode @m, one frame started */
static struct vfe_device *dual_stream(struct kunit *test, unsigned int m)
{
	struct vfe_device *vfe = pix_test_vfe(test);
	struct vfe_line *line = &vfe->line[VFE_LINE_PIX];
	unsigned int i;

	kunit_activate_static_stub(test, vfe_params_irq, pix_stub_params_irq);
	kunit_activate_static_stub(test, vfe_pix_signal_fault, pix_stub_fault);
	kunit_activate_static_stub(test, vfe_pix_frame_sync, pix_stub_frame_sync);
	pix_stats_all_on(test);
	pix_faults = 0;
	INIT_LIST_HEAD(&line->stats.pending);
	dual_format(line, &dual_modes[m]);
	dual_join(test, vfe, dual_modes[m].width, dual_modes[m].ow);
	KUNIT_ASSERT_EQ(test, vfe_pix_enable(line), 0);
	for (i = 0; i < VFE_PIX_RINGS; i++)
		INIT_WORK(&line->output.pix.ring[i].copy_work, pix_no_work);
	vfe->pix_active = true;
	vfe->stream_count = 1;
	((struct vfe_subdev_resources *)vfe->res)->hw_ops = &vfe_ops_170;
	vfe->isr_ops = vfe_isr_ops_170;
	vfe[1].isr_ops = vfe_isr_ops_170;
	vfe_enable_irq_common(vfe);
	vfe_enable_irq_borrowed(&vfe[1]);
	return vfe;
}

/* One interrupt of half @h */
static void dual_irq(struct vfe_device *vfe, unsigned int h, u32 status0, u32 status1,
		     u32 bus0, u32 bus2)
{
	writel(status0, vfe[h].base + VFE_IRQ_STATUS_0);
	writel(status1, vfe[h].base + VFE_IRQ_STATUS_1);
	writel(bus0, vfe[h].base + VFE_BUS_IRQ_STATUS(0));
	writel(0, vfe[h].base + VFE_BUS_IRQ_STATUS(1));
	writel(bus2, vfe[h].base + VFE_BUS_IRQ_STATUS(2));
	vfe_isr(0, &vfe[h]);
}

static void dual_count(struct vfe_device *vfe, u32 left, u32 right)
{
	writel(left, vfe[0].base + VFE_DIAG_SENSOR_FRM_CNT_STATUS);
	writel(right, vfe[1].base + VFE_DIAG_SENSOR_FRM_CNT_STATUS);
}

/* Frames complete through the shared groups, in the left one's interrupt */
static void dual_frames(struct kunit *test)
{
	const u32 done = BIT(VFE_PIX_COMP_GRP) | BIT(VFE_STATS_COMP_GRP);
	struct vfe_device *vfe = dual_stream(test, 2);
	struct vfe_pix_staging *st = &vfe->line[VFE_LINE_PIX].output.pix;
	unsigned int i;

	dual_count(vfe, 1, 1);
	dual_irq(vfe, 0, STATUS_0_CAMIF_SOF, 0, 0, 0);
	KUNIT_EXPECT_TRUE(test, st->tok.valid);
	/* the right one says nothing about frames, whatever it reports */
	dual_irq(vfe, 1, STATUS_0_CAMIF_SOF | STATUS_0_PIX_REG_UPDATE, 0,
		 STATUS0_COMP_BUF_DONE(0) | STATUS0_COMP_BUF_DONE(1), done);
	KUNIT_EXPECT_TRUE(test, st->tok.valid);
	KUNIT_EXPECT_EQ(test, st->ring[VFE_PIX_RING_IMAGE].nready, 0);
	dual_irq(vfe, 0, 0, 0, 0, done);
	KUNIT_EXPECT_FALSE(test, st->tok.valid);
	KUNIT_EXPECT_EQ(test, st->ring[VFE_PIX_RING_IMAGE].nready, 1);
	KUNIT_EXPECT_EQ(test, st->ring[VFE_PIX_RING_STATS].nready, 1);
	KUNIT_EXPECT_EQ(test, pix_faults, 0);

	/* ten frames out of step are tolerated, not eleven, and they add up */
	for (i = 2; i < 25; i++) {
		dual_count(vfe, i, i == 12 ? i : i - 1);
		dual_irq(vfe, 0, STATUS_0_CAMIF_SOF, 0, 0, 0);
		dual_irq(vfe, 0, 0, 0, 0, done);
		KUNIT_EXPECT_EQ_MSG(test, pix_faults, i >= 23, "frame %u", i);
	}
	cancel_work_sync(&st->ring[VFE_PIX_RING_IMAGE].copy_work);
	cancel_work_sync(&st->ring[VFE_PIX_RING_STATS].copy_work);
}

/* Every write master is off and no interrupt but the reset's is left */
static void dual_quiet(struct kunit *test, struct vfe_device *vfe)
{
	unsigned int k, n;

	for (k = 0; k < 2; k++) {
		for (n = 0; n < VFE170_NUM_BUS_CLIENTS; n++)
			KUNIT_EXPECT_EQ(test, readl(vfe[k].base + VFE_BUS_WM_CFG(n)), 0);
		KUNIT_EXPECT_EQ(test, readl(vfe[k].base + VFE_IRQ_MASK_0), MASK_0_RESET_ACK);
		KUNIT_EXPECT_EQ(test, readl(vfe[k].base + VFE_IRQ_MASK_1), 0);
		for (n = 0; n < VFE_BUS_IRQ_BANKS; n++)
			KUNIT_EXPECT_EQ(test, readl(vfe[k].base + VFE_BUS_IRQ_MASK(n)), 0);
	}
}

/* An error of either half stops both, at once, and is reported once */
static void dual_faults(struct kunit *test)
{
	static const struct { u32 status0, status1, bus0, bus2; } t[] = {
		{ 0, 0x1800, 0, 0 },			/* 1080p60 with one IFE */
		{ BIT(10), 0, 0, 0 },
		{ 0, 0, STATUS0_VIOLATION, 0 },
		{ 0, 0, 0, STATUS2_DUAL_COMP_ERROR },
		{ 0, 0, 0, STATUS2_DUAL_COMP_OVERWRITE },
	};
	unsigned int i, h, n;

	for (h = 0; h < 2; h++)
		for (i = 0; i < ARRAY_SIZE(t); i++) {
			struct vfe_device *vfe = dual_stream(test, 2);
			struct vfe_pix_staging *st = &vfe->line[VFE_LINE_PIX].output.pix;

			for (n = 0; n < 2; n++)
				dual_irq(vfe, h, t[i].status0, t[i].status1, t[i].bus0,
					 t[i].bus2);
			KUNIT_EXPECT_EQ_MSG(test, pix_faults, 1, "half %u, case %u", h, i);
			KUNIT_EXPECT_TRUE(test, st->faulted);
			dual_quiet(test, vfe);
			/* a frame that ends all the same is not delivered */
			dual_irq(vfe, 0, 0, 0, 0, 3);
			KUNIT_EXPECT_EQ(test, st->ring[VFE_PIX_RING_IMAGE].nready, 0);
			kunit_deactivate_static_stub(test, vfe_pix_frame_alloc);
		}
}

/* So does a frame count out of step, at a SOF or at a done, and a failed upload */
static void dual_out_of_step(struct kunit *test)
{
	struct vfe_device *vfe;
	struct vfe_line *line;
	unsigned int i;

	for (i = 0; i < 3; i++) {
		vfe = dual_stream(test, 2);
		line = &vfe->line[VFE_LINE_PIX];
		dual_count(vfe, 1, 1);
		dual_irq(vfe, 0, STATUS_0_CAMIF_SOF, 0, 0, 0);
		KUNIT_EXPECT_NE(test, readl(vfe->base + VFE_BUS_WM_CFG(VFE_PIX_WM_Y)), 0);
		KUNIT_EXPECT_EQ(test, pix_faults, 0);
		dual_count(vfe, 4, 4);
		if (i == 2)
			vfe170_params_fault(line, line->output.pix.generation);
		else
			dual_irq(vfe, 0, i ? 0 : STATUS_0_CAMIF_SOF, 0, 0, i ? 3 : 0);
		KUNIT_EXPECT_EQ(test, pix_faults, 1);
		KUNIT_EXPECT_TRUE(test, line->output.pix.faulted);
		dual_quiet(test, vfe);
		kunit_deactivate_static_stub(test, vfe_pix_frame_alloc);
	}
}

static int dual_reset_ret[2];
static unsigned int dual_resets;

static int dual_reset(struct vfe_device *vfe)
{
	dual_resets |= BIT(vfe->id);
	return dual_reset_ret[vfe->id];
}

/* A stop resets both, and frees the frames only if both confirmed it */
static void dual_stop(struct kunit *test)
{
	static const struct vfe_hw_ops ops = { .reset = dual_reset };
	struct vfe_subdev_resources *res;
	struct vfe_device *vfe;
	unsigned int i;

	for (i = 0; i < 3; i++) {
		vfe = dual_stream(test, 2);
		res = (void *)vfe->res;
		res->hw_ops = &ops;
		kunit_activate_static_stub(test, vfe_pix_frame_free, dual_stub_free);
		dual_reset_ret[0] = i == 1 ? -EIO : 0;
		dual_reset_ret[1] = i == 2 ? -EIO : 0;
		dual_resets = dual_frees = 0;
		vfe->camss->dev = kunit_device_register(test, "camss-dual");
		KUNIT_ASSERT_NOT_ERR_OR_NULL(test, vfe->camss->dev);

		KUNIT_EXPECT_EQ(test, vfe_pix_disable(&vfe->line[VFE_LINE_PIX]), i ? -EIO : 0);
		KUNIT_EXPECT_EQ(test, dual_resets, 3);
		KUNIT_EXPECT_EQ(test, !!dual_frees, !i);
		KUNIT_EXPECT_EQ(test, !!vfe->quarantined, !!i);
		KUNIT_EXPECT_EQ(test, readl(vfe[0].base + VFE_CAMIF_CFG), 0);
		KUNIT_EXPECT_EQ(test, readl(vfe[1].base + VFE_CAMIF_CFG), 0);
		/* the CSID still holds the pair */
		KUNIT_EXPECT_EQ(test, vfe->twin_users, 1);
		KUNIT_EXPECT_PTR_EQ(test, vfe->twin, &vfe[1]);
		kunit_device_unregister(test, vfe->camss->dev);
	}
}

/* Power of a fake pair of VFEs and CSIDs */
struct dual_power {
	struct camss *camss;
	int vfe_on, csid_on, csid_reset_ret;
	unsigned int irq[2];
};

static struct dual_power *dual_pw;

static int dual_pd_on(struct vfe_device *vfe)
{
	dual_pw->vfe_on++;
	return 0;
}

static void dual_pd_off(struct vfe_device *vfe)
{
	dual_pw->vfe_on--;
}

static u32 dual_vfe_version(struct vfe_device *vfe)
{
	return 0;
}

static int dual_csid_reset(struct csid_device *csid)
{
	/* the parent VFE has to be up */
	if (!csid->camss->vfe[csid->id].power_count)
		return -ENXIO;
	return dual_pw->csid_reset_ret;
}

static u32 dual_csid_version(struct csid_device *csid)
{
	return 0;
}

static irqreturn_t dual_no_irq(int irq, void *dev)
{
	return IRQ_NONE;
}

static void dual_irq_free(void *data)
{
	unsigned int *irq = data;

	free_irq(*irq, dual_pw);
	irq_free_desc(*irq);
}

/* Who may borrow, when, and when the borrowed ones are powered off */
static void dual_borrow(struct kunit *test)
{
	static const struct vfe_hw_ops vfe_hw = {
		.pm_domain_on = dual_pd_on, .pm_domain_off = dual_pd_off,
		.hw_version = dual_vfe_version, .reset = dual_reset,
	};
	static const struct csid_hw_ops csid_hw = {
		.reset = dual_csid_reset, .hw_version = dual_csid_version,
	};
	struct vfe_device *vfe = pix_test_vfe(test);
	struct vfe_line *line = &vfe->line[VFE_LINE_PIX];
	struct vfe_subdev_resources *res = (void *)vfe->res;
	struct csid_subdev_resources *cres = kunit_kzalloc(test, sizeof(*cres), GFP_KERNEL);
	struct csid_device *csid = kunit_kcalloc(test, 2, sizeof(*csid), GFP_KERNEL);
	unsigned int i;

	dual_pw = kunit_kzalloc(test, sizeof(*dual_pw), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, dual_pw);
	KUNIT_ASSERT_NOT_NULL(test, cres);
	KUNIT_ASSERT_NOT_NULL(test, csid);
	vfe->camss->dev = kunit_device_register(test, "camss-borrow");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, vfe->camss->dev);
	pm_runtime_enable(vfe->camss->dev);
	vfe->camss->csid = csid;
	res->hw_ops = &vfe_hw;
	cres->hw_ops = &csid_hw;
	cres->formats = &csid_formats_gen2;
	dual_reset_ret[0] = 0;
	dual_reset_ret[1] = 0;
	for (i = 0; i < 2; i++) {
		int irq = irq_alloc_desc(NUMA_NO_NODE);

		KUNIT_ASSERT_GT(test, irq, 0);
		dual_pw->irq[i] = irq;
		irq_set_chip_and_handler(irq, &dummy_irq_chip, handle_simple_irq);
		KUNIT_ASSERT_EQ(test, request_irq(irq, dual_no_irq, IRQF_NO_AUTOEN,
						  "camss-borrow", dual_pw), 0);
		KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, dual_irq_free,
								&dual_pw->irq[i]), 0);
		mutex_init(&vfe[i].power_lock);
		mutex_init(&csid[i].stream_lock);
		INIT_LIST_HEAD(&csid[i].subdev.entity.links);
		csid[i].id = i;
		csid[i].camss = vfe->camss;
		csid[i].res = cres;
		csid[i].fmt[MSM_CSID_PAD_SINK].code = MEDIA_BUS_FMT_SGRBG10_1X10;
	}
	vfe[1].irq = dual_pw->irq[0];
	csid[1].irq = dual_pw->irq[1];
	vfe[0].power_count = 1;

	/* enough for one */
	pix_format(line, 1920, 1440, 1920 * 1440 * 3 / 2);
	KUNIT_EXPECT_EQ(test, vfe_twin_get(line), 0);
	KUNIT_EXPECT_PTR_EQ(test, vfe->twin, NULL);
	vfe_twin_put(vfe);

	/* too much for one, and no crop known */
	line->fmt[MSM_VFE_PAD_SINK].width = 3328;
	line->fmt[MSM_VFE_PAD_SINK].height = 1872;
	line->fmt[MSM_VFE_PAD_SRC].width = 1600;
	KUNIT_EXPECT_EQ(test, vfe_twin_get(line), -EINVAL);
	line->fmt[MSM_VFE_PAD_SRC].width = 1920;

	/* the other one captures */
	vfe[1].power_count = 1;
	KUNIT_EXPECT_EQ(test, vfe_twin_get(line), -EBUSY);
	KUNIT_EXPECT_PTR_EQ(test, vfe->twin, NULL);
	KUNIT_EXPECT_PTR_EQ(test, vfe[1].borrower, NULL);
	KUNIT_EXPECT_EQ(test, vfe[1].power_count, 1);
	vfe[1].power_count = 0;

	/* no second CSID: nothing stays on */
	csid[0].testgen.enabled = true;
	KUNIT_EXPECT_EQ(test, vfe_twin_get(line), -EINVAL);
	csid[0].testgen.enabled = false;
	dual_pw->csid_reset_ret = -EIO;
	KUNIT_EXPECT_EQ(test, vfe_twin_get(line), -EIO);
	dual_pw->csid_reset_ret = 0;
	dual_reset_ret[1] = -EIO;
	KUNIT_EXPECT_EQ(test, vfe_twin_get(line), -EIO);
	dual_reset_ret[1] = 0;
	KUNIT_EXPECT_EQ(test, dual_pw->vfe_on, 0);
	KUNIT_EXPECT_EQ(test, vfe[1].power_count, 0);
	KUNIT_EXPECT_PTR_EQ(test, vfe[1].borrower, NULL);
	KUNIT_EXPECT_PTR_EQ(test, csid[0].twin, NULL);

	/* borrowed until the last of the two streams ends, in either order */
	for (i = 0; i < 2; i++) {
		KUNIT_ASSERT_EQ(test, vfe_twin_get(line), 0);
		KUNIT_EXPECT_PTR_EQ(test, vfe->twin, &vfe[1]);
		KUNIT_EXPECT_PTR_EQ(test, csid[0].twin, &csid[1]);
		KUNIT_EXPECT_PTR_EQ(test, vfe[1].borrower, line);
		KUNIT_EXPECT_EQ(test, vfe[0].half.side, VFE_LEFT);
		KUNIT_EXPECT_EQ(test, vfe[1].half.side, VFE_RIGHT);
		KUNIT_EXPECT_EQ(test, csid[1].half.right_first, 1384);
		KUNIT_EXPECT_EQ(test, dual_pw->vfe_on, 1);
		/* nobody else gets it */
		KUNIT_EXPECT_EQ(test, vfe_get(&vfe[1]), -EBUSY);

		vfe_twin_hold(vfe);
		vfe_twin_put(vfe);
		KUNIT_EXPECT_PTR_EQ(test, vfe->twin, &vfe[1]);
		KUNIT_EXPECT_EQ(test, dual_pw->vfe_on, 1);
		vfe_twin_put(vfe);
		KUNIT_EXPECT_PTR_EQ(test, vfe->twin, NULL);
		KUNIT_EXPECT_PTR_EQ(test, csid[0].twin, NULL);
		KUNIT_EXPECT_PTR_EQ(test, vfe[1].borrower, NULL);
		KUNIT_EXPECT_EQ(test, vfe[0].half.side, VFE_WHOLE);
		KUNIT_EXPECT_EQ(test, csid[1].half.side, VFE_WHOLE);
		KUNIT_EXPECT_EQ(test, dual_pw->vfe_on, 0);
	}
	/* and then they do */
	KUNIT_EXPECT_EQ(test, vfe_get(&vfe[1]), 0);
	vfe_put(&vfe[1]);
	KUNIT_EXPECT_EQ(test, dual_pw->vfe_on, 0);

	pm_runtime_disable(vfe->camss->dev);
	kunit_device_unregister(test, vfe->camss->dev);
}

static struct kunit_case dual_cases[] = {
	KUNIT_CASE(dual_registers),
	KUNIT_CASE(dual_shading),
	KUNIT_CASE(dual_params),
	KUNIT_CASE(dual_stats),
	KUNIT_CASE(dual_frames),
	KUNIT_CASE(dual_faults),
	KUNIT_CASE(dual_out_of_step),
	KUNIT_CASE(dual_stop),
	KUNIT_CASE(dual_borrow),
	{}
};

static struct kunit_suite dual_suite = {
	.name = "camss-vfe-dual",
	.test_cases = dual_cases,
};
kunit_test_suite(dual_suite);
