// SPDX-License-Identifier: GPL-2.0
#include <kunit/test.h>
#include <linux/workqueue.h>
#include "camss-vfe-abf-vectors.h"

struct params_test_input {
	u32 version, size;
	struct camss_params_wb_gain wb;
	struct camss_params_color_correct ccm;
	struct camss_ife_params_gamma_64 gamma;
};

struct params_test {
	struct vfe_device vfe;
	struct vfe_params_buffer buf, second;
	struct params_test_input input;
	struct vfe_pix_params result;
	int returned, uploads, commits, faults, kicks;
	int commit_error;
	u8 uploaded_bank;
	u32 last_sequence;
	enum vb2_buffer_state state;
	struct work_struct complete_work;
	struct delayed_work release_work;
	struct completion entered, release;
};

static struct vfe_line *params_test_line(struct params_test *t)
{
	return &t->vfe.line[VFE_LINE_PIX];
}

static void params_test_return(struct vfe_params_buffer *buf, enum vb2_buffer_state state)
{
	struct params_test *t = kunit_get_current_test()->priv;

	t->returned++;
	t->state = state;
	t->last_sequence = buf->vb.sequence;
}

static void params_test_kick(struct vfe_line *line)
{
	struct params_test *t = kunit_get_current_test()->priv;

	t->kicks++;
}

static void params_test_arm_timeout(struct vfe_line *line, unsigned long delay)
{
	/* Tests invoke timeout_work explicitly; do not run fake MMIO on a worker. */
}

static void params_test_upload(struct vfe_line *line,
			       const struct vfe_pix_params *config, u8 bank)
{
	struct params_test *t = kunit_get_current_test()->priv;

	t->uploads++;
	t->uploaded_bank = bank;
	KUNIT_EXPECT_NE(kunit_get_current_test(), bank, line->params.active_bank);
}

static int params_test_commit(struct vfe_line *line,
			     const struct vfe_pix_params *config, u8 bank)
{
	struct params_test *t = kunit_get_current_test()->priv;

	t->commits++;
	return t->commit_error;
}

static void params_test_fault(struct vfe_line *line, u64 generation)
{
	struct params_test *t = kunit_get_current_test()->priv;

	t->faults++;
	line->output.pix.faulted = true;
	vfe_params_error(line);
}

static void params_test_worker(struct work_struct *work)
{
	struct params_test *t = container_of(work, struct params_test, complete_work);

	/* Model a detached completion still owning its vb2 target. */
	complete(&t->entered);
	wait_for_completion_timeout(&t->release, HZ);
	atomic_dec(&params_test_line(t)->params.completing);
	wake_up_all(&params_test_line(t)->params.idle);
}

static void params_test_release(struct work_struct *work)
{
	struct params_test *t = container_of(to_delayed_work(work), struct params_test,
					   release_work);

	complete(&t->release);
}

static int params_test_init(struct kunit *test)
{
	struct params_test *t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	struct vfe_line *line;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, t);
	test->priv = t;
	line = params_test_line(t);
	line->id = VFE_LINE_PIX;
	spin_lock_init(&t->vfe.output_lock);
	KUNIT_ASSERT_EQ(test, params_init_queue(line, NULL), 0);
	INIT_LIST_HEAD(&t->buf.list);
	INIT_LIST_HEAD(&t->second.list);
	vfe170_params_live = false;
	line->params.registered = true;
	init_completion(&t->entered);
	init_completion(&t->release);
	INIT_WORK(&t->complete_work, params_test_worker);
	INIT_DELAYED_WORK(&t->release_work, params_test_release);
	kunit_activate_static_stub(test, params_return, params_test_return);
	kunit_activate_static_stub(test, params_kick, params_test_kick);
	kunit_activate_static_stub(test, params_arm_timeout, params_test_arm_timeout);
	kunit_activate_static_stub(test, vfe170_params_upload, params_test_upload);
	kunit_activate_static_stub(test, vfe170_params_commit, params_test_commit);
	kunit_activate_static_stub(test, vfe170_params_fault, params_test_fault);
	t->input.version = 1;
	t->input.size = sizeof(t->input) - 8;
	t->input.wb.header = (struct v4l2_isp_params_block_header) {
		.type = CAMSS_PARAMS_WB_GAIN, .flags = 2, .size = sizeof(t->input.wb),
	};
	t->input.wb.g_gain = 1024;
	t->input.wb.b_gain = 1536;
	t->input.wb.r_gain = 2048;
	t->input.ccm.header = (struct v4l2_isp_params_block_header) {
		.type = CAMSS_PARAMS_COLOR_CORRECT, .flags = 2,
		.size = sizeof(t->input.ccm),
	};
	t->input.ccm.a[0] = t->input.ccm.b[1] = t->input.ccm.c[2] = 128;
	t->input.gamma.header = (struct v4l2_isp_params_block_header) {
		.type = CAMSS_IFE_PARAMS_GAMMA_64, .flags = 2,
		.size = sizeof(t->input.gamma),
	};
	for (i = 0; i < 64; i++) {
		t->input.gamma.table_r[i] = i * 16 | (i == 63 ? 15 : 16) << 10;
		t->input.gamma.table_g[i] = t->input.gamma.table_r[i];
		t->input.gamma.table_b[i] = t->input.gamma.table_r[i];
	}
	return 0;
}

static int params_test_parse(struct params_test *t)
{
	return vfe_params_parse(&t->result, &t->input, sizeof(t->input));
}

static void params_test_layout_and_channels(struct kunit *test)
{
	struct params_test *t = test->priv;

	KUNIT_EXPECT_EQ(test, sizeof(t->input), (size_t)856);
	KUNIT_ASSERT_EQ(test, params_test_parse(t), 0);
	KUNIT_EXPECT_EQ(test, t->result.wb[0], 128);
	KUNIT_EXPECT_EQ(test, t->result.wb[1], 192);
	KUNIT_EXPECT_EQ(test, t->result.wb[2], 256);
	KUNIT_EXPECT_TRUE(test, t->result.ccm_enabled);
	KUNIT_EXPECT_EQ(test, t->result.mask, BIT(1) | BIT(3) | BIT(9));
	memset(&t->input, 0xa5, sizeof(t->input));
	KUNIT_EXPECT_EQ(test, t->result.wb[2], 256);
	KUNIT_EXPECT_EQ(test, t->result.gamma[0][63], 1008u | 15u << 10);
}

/* Proposed upstream identifiers must not address private bring-up blocks. */
static void params_test_reject_proposal_ids(struct kunit *test)
{
	struct params_test *t = test->priv;

	t->input.wb.header.type = 1;
	KUNIT_EXPECT_EQ(test, params_test_parse(t), -EINVAL);
	t->input.wb.header.type = CAMSS_PARAMS_WB_GAIN;
	t->input.ccm.header.type = 3;
	KUNIT_EXPECT_EQ(test, params_test_parse(t), -EINVAL);
	t->input.ccm.header.type = CAMSS_PARAMS_COLOR_CORRECT;
	t->input.gamma.header.type = 9;
	KUNIT_EXPECT_EQ(test, params_test_parse(t), -EINVAL);
	t->input.gamma.header.type = CAMSS_IFE_PARAMS_GAMMA_64;
	KUNIT_EXPECT_EQ(test, params_test_parse(t), 0);
}

/* The area of the histogram: even, inside the frame, kept by later updates. */
static void params_test_bhist_area(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct {
		u32 version, size;
		struct camss_params_bhist area;
	} input = { .version = 1, .size = sizeof(struct camss_params_bhist) };
	static const struct {
		u16 area[4];
		int parse, check;
	} rows[] = {
		{ { 1008, 756, 2016, 1512 }, 0, 0 },
		{ { 0, 0, 4032, 3024 }, 0, 0 },
		{ { 3904, 2928, 128, 96 }, 0, 0 },
		{ { 1008, 756, 126, 96 }, -EINVAL },
		{ { 1008, 756, 128, 94 }, -EINVAL },
		{ { 1007, 756, 2016, 1512 }, -EINVAL },
		{ { 1008, 756, 2016, 1511 }, -EINVAL },
		{ { 1008, 756, 2016, 0 }, -EINVAL },
		{ { 2018, 756, 2016, 1512 }, 0, -ERANGE },
		{ { 1008, 1514, 2016, 1512 }, 0, -ERANGE },
		{ { 65534, 756, 65534, 1512 }, 0, -ERANGE },
	};
	const bool bhist = vfe170_bhist, live = vfe170_bhist_live;
	unsigned int i;

	KUNIT_EXPECT_EQ(test, sizeof(input.area), (size_t)16);
	vfe170_bhist = true;
	for (i = 0; i < ARRAY_SIZE(rows); i++) {
		input.area = (struct camss_params_bhist) {
			.header = { .type = CAMSS_PARAMS_BHIST_EXPERIMENTAL, .flags = 2,
				    .size = sizeof(input.area) },
			.left = rows[i].area[0], .top = rows[i].area[1],
			.width = rows[i].area[2], .height = rows[i].area[3],
		};
		KUNIT_ASSERT_EQ_MSG(test, vfe_params_parse(&t->result, &input, sizeof(input)),
				    rows[i].parse, "row %u", i);
		if (rows[i].parse)
			continue;
		KUNIT_EXPECT_EQ(test, t->result.mask, (u32)VFE_PARAMS_BHIST);
		KUNIT_EXPECT_MEMEQ(test, t->result.bhist, rows[i].area, sizeof(rows[i].area));
		KUNIT_EXPECT_EQ_MSG(test, params_check_size(&t->result, 4032, 3024),
				    rows[i].check, "row %u", i);
	}
	input.area.left = 1008;
	input.area.width = 2016;
	input.area.header.flags = 1;
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, &input, sizeof(input)), -EINVAL);
	input.area.header.flags = 2;
	KUNIT_ASSERT_EQ(test, vfe_params_parse(&t->result, &input, sizeof(input)), 0);

	vfe170_bhist_live = false;
	KUNIT_EXPECT_EQ(test, params_check_size(&t->result, 4032, 3024), -EINVAL);
	vfe170_bhist_live = true;
	vfe170_3a = true;
	KUNIT_EXPECT_EQ(test, params_check_size(&t->result, 4032, 3024), -EINVAL);
	vfe170_3a = false;
	vfe170_bhist = false;
	KUNIT_EXPECT_EQ(test, params_check_size(&t->result, 4032, 3024), -EINVAL);
	vfe170_bhist = bhist;
	vfe170_bhist_live = live;

	vfe_params_defaults(&t->second.config);
	t->second.config.mask = VFE_PARAMS_WB;
	params_merge(&t->result, &t->second.config);
	KUNIT_EXPECT_EQ(test, t->result.bhist[0], 1008);
	t->second.config.mask = VFE_PARAMS_BHIST;
	t->second.config.bhist[0] = 2;
	params_merge(&t->result, &t->second.config);
	KUNIT_EXPECT_EQ(test, t->result.bhist[0], 2);
}

/* BAF is optional: only a startup BAF block needs titan170_baf and bhist. */
static void params_test_baf_optional(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct vfe_baf_config *baf = &t->result.baf;

	vfe170_baf = true;
	vfe170_bhist = true;
	KUNIT_EXPECT_EQ(test, params_check_size(&t->result, 2000, 1128), 0);
	t->result.mask = VFE_PARAMS_BAF;
	baf->left = 750;
	baf->top = 422;
	baf->width = 499;
	baf->height = 281;
	KUNIT_EXPECT_EQ(test, params_check_size(&t->result, 2000, 1128), 0);
	KUNIT_EXPECT_EQ(test, params_check_size(&t->result, 1000, 564), -ERANGE);
	vfe170_bhist = false;
	KUNIT_EXPECT_EQ(test, params_check_size(&t->result, 2000, 1128), -EINVAL);
	vfe170_baf = false;
	vfe170_bhist = true;
	KUNIT_EXPECT_EQ(test, params_check_size(&t->result, 2000, 1128), -EINVAL);
	vfe170_bhist = false;
}

static void params_test_lengths(struct kunit *test)
{
	struct params_test *t = test->priv;
	unsigned int i;

	for (i = 0; i < sizeof(t->input); i++)
		KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, &t->input, i), 0);
	t->input.wb.header.size = 0;
	KUNIT_EXPECT_LT(test, params_test_parse(t), 0);
	t->input.wb.header.size = U32_MAX;
	KUNIT_EXPECT_LT(test, params_test_parse(t), 0);
}

static void params_test_headers(struct kunit *test)
{
	struct params_test *t = test->priv;

	t->input.version = 2;
	KUNIT_EXPECT_LT(test, params_test_parse(t), 0);
	t->input.version = 1;
	t->input.wb.header.flags = 3;
	KUNIT_EXPECT_LT(test, params_test_parse(t), 0);
	t->input.wb.header.flags = 2;
	t->input.gamma.header.type = 5; /* Never reinterpret conflicting IFE WB. */
	KUNIT_EXPECT_LT(test, params_test_parse(t), 0);
	t->input.gamma.header.type = 1;
	KUNIT_EXPECT_LT(test, params_test_parse(t), 0);
	t->input.gamma.header.type = 32;
	KUNIT_EXPECT_LT(test, params_test_parse(t), 0);
}

static void params_test_wb_rejects_offsets_and_overflow(struct kunit *test)
{
	struct params_test *t = test->priv;

	t->input.wb.r_gain = 32763;
	KUNIT_ASSERT_EQ(test, params_test_parse(t), 0);
	KUNIT_EXPECT_EQ(test, t->result.wb[2], 4095);
	t->input.wb.r_gain = 32764;
	KUNIT_EXPECT_LT(test, params_test_parse(t), 0);
	t->input.wb.r_gain = 1024;
	t->input.wb.g_sub = 1;
	KUNIT_EXPECT_LT(test, params_test_parse(t), 0);
	t->input.wb.g_sub = 0;
	t->input.wb._pad[2] = 1;
	KUNIT_EXPECT_LT(test, params_test_parse(t), 0);
}

static void params_test_ccm_signed_fields(struct kunit *test)
{
	struct params_test *t = test->priv;

	t->input.ccm.b[0] = 0xff0; /* -16 */
	KUNIT_ASSERT_EQ(test, params_test_parse(t), 0);
	KUNIT_EXPECT_EQ(test, t->result.ccm[1], 0xff0);
	t->input.ccm.b[0] = 0xfff0;
	KUNIT_EXPECT_LT(test, params_test_parse(t), 0);
	t->input.ccm.b[0] = 0;
	t->input.ccm.qfactor = 4;
	KUNIT_EXPECT_LT(test, params_test_parse(t), 0);
	t->input.ccm.qfactor = 0;
	t->input.ccm.k[0] = 1;
	KUNIT_EXPECT_LT(test, params_test_parse(t), 0);
}

static void params_test_gamma_bounds_and_routing(struct kunit *test)
{
	struct params_test *t = test->priv;
	unsigned int i;

	for (i = 0; i < 64; i++)
		t->input.gamma.table_b[i] = (1008 - i * 16) | (i == 63 ? 0 : 1008) << 10;
	KUNIT_ASSERT_EQ(test, params_test_parse(t), 0);
	KUNIT_EXPECT_EQ(test, t->result.gamma[1][0], 1008u | 1008u << 10);
	KUNIT_EXPECT_EQ(test, t->result.gamma[2][0], 16u << 10);
	t->input.gamma.table_b[0] |= BIT(20);
	KUNIT_EXPECT_LT(test, params_test_parse(t), 0);
	t->input.gamma.table_b[0] = 1009 | 1008 << 10; /* Broken knot continuity. */
	KUNIT_EXPECT_LT(test, params_test_parse(t), 0);
	t->input.gamma.table_b[0] = 1008 | 1008 << 10;
	t->input.gamma.table_r[63] = 1008 | 17 << 10; /* Endpoint 1025. */
	KUNIT_EXPECT_LT(test, params_test_parse(t), 0);
}

static void params_test_disabled_blocks(struct kunit *test)
{
	struct params_test *t = test->priv;

	t->input.wb.header.flags = 1;
	t->input.ccm.header.flags = 1;
	t->input.gamma.header.flags = 1;
	KUNIT_ASSERT_EQ(test, params_test_parse(t), 0);
	KUNIT_EXPECT_EQ(test, t->result.wb[2], 128);
	KUNIT_EXPECT_FALSE(test, t->result.ccm_enabled);
	KUNIT_EXPECT_EQ(test, t->result.gamma[1][63], 1008u | 15u << 10);
}

static void params_test_first_sof_and_cancel(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct vfe_line *line = params_test_line(t);

	KUNIT_ASSERT_EQ(test, params_test_parse(t), 0);
	t->buf.config = t->result;
	list_add_tail(&t->buf.list, &line->params.pending);
	KUNIT_ASSERT_EQ(test, params_start(&line->params.queue, 1), 0);
	vfe_params_take(line, &t->result);
	KUNIT_EXPECT_EQ(test, t->result.wb[2], 256);
	KUNIT_EXPECT_EQ(test, t->returned, 0);
	vfe_params_complete(line, 1, 0, 123); /* A delayed IRQ from another start. */
	KUNIT_EXPECT_EQ(test, t->returned, 0);
	vfe_params_complete(line, 0, 0, 456);
	KUNIT_EXPECT_EQ(test, t->returned, 1);
	KUNIT_EXPECT_EQ(test, t->state, VB2_BUF_STATE_DONE);
	KUNIT_EXPECT_EQ(test, t->buf.vb.vb2_buf.timestamp, 456ull);
	params_stop(&line->params.queue);
	KUNIT_EXPECT_EQ(test, t->returned, 1);
}

static void params_test_stop_before_sof(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct vfe_line *line = params_test_line(t);

	list_add_tail(&t->buf.list, &line->params.pending);
	line->params.streaming = true;
	vfe_params_take(line, &t->result);
	params_stop(&line->params.queue);
	KUNIT_EXPECT_EQ(test, t->returned, 1);
	KUNIT_EXPECT_EQ(test, t->state, VB2_BUF_STATE_ERROR);
	vfe_params_complete(line, 0, 0, 456);
	KUNIT_EXPECT_EQ(test, t->returned, 1);
}

static void params_test_live_start_rejected(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct vfe_line *line = params_test_line(t);

	list_add_tail(&t->buf.list, &line->params.pending);
	line->output.state = VFE_OUTPUT_ON;
	KUNIT_EXPECT_EQ(test, params_start(&line->params.queue, 1), -EBUSY);
	KUNIT_EXPECT_EQ(test, t->returned, 1);
	KUNIT_EXPECT_EQ(test, t->state, VB2_BUF_STATE_QUEUED);
	KUNIT_EXPECT_FALSE(test, line->params.streaming);
}

static void params_test_stop_joins_completion(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct vfe_line *line = params_test_line(t);

	atomic_set(&line->params.completing, 1);
	schedule_work(&t->complete_work);
	KUNIT_ASSERT_TRUE(test, wait_for_completion_timeout(&t->entered, HZ));
	schedule_delayed_work(&t->release_work, msecs_to_jiffies(20));
	params_stop(&line->params.queue);
	KUNIT_EXPECT_EQ(test, atomic_read(&line->params.completing), 0);
	flush_work(&t->complete_work);
	cancel_delayed_work_sync(&t->release_work);
}

static void params_test_real_queue_allocation(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct vfe_line *line = params_test_line(t);
	unsigned int count = 1;

	KUNIT_EXPECT_EQ(test, line->params.queue.min_reqbufs_allocation, 1u);
	KUNIT_EXPECT_EQ(test, vb2_core_reqbufs(&line->params.queue,
			VB2_MEMORY_MMAP, 0, &count), 0);
	KUNIT_EXPECT_EQ(test, count, 1u);
	KUNIT_EXPECT_EQ(test, params_start(&line->params.queue, 0), -ENOBUFS);
}

static void params_test_live_begin(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct vfe_line *line = params_test_line(t);

	vfe170_params_live = true;
	line->output.state = VFE_OUTPUT_ON;
	line->output.pix.sof_sequence = 7;
	line->params.streaming = true;
	line->params.width = 2016;
	line->params.height = 1512;
	KUNIT_ASSERT_EQ(test, params_test_parse(t), 0);
	line->params.active = t->result;
	t->buf.config = t->result;
	list_add_tail(&t->buf.list, &line->params.pending);
	params_upload_work(&line->params.upload_work);
	KUNIT_ASSERT_EQ(test, line->params.phase, VFE_PARAMS_READY);
}

static void params_test_live_bank_and_ack(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct vfe_line *line = params_test_line(t);

	params_test_live_begin(test);
	KUNIT_EXPECT_EQ(test, t->uploads, 1);
	KUNIT_EXPECT_EQ(test, t->uploaded_bank, 1);
	KUNIT_EXPECT_EQ(test, line->params.active_bank, 0);
	KUNIT_EXPECT_EQ(test, t->returned, 0);
	vfe_params_irq(line, 0, 0, 100, VFE_PARAMS_IRQ_END);
	KUNIT_EXPECT_EQ(test, t->commits, 1);
	KUNIT_EXPECT_EQ(test, line->params.phase, VFE_PARAMS_RUP);
	KUNIT_EXPECT_EQ(test, t->returned, 0);
	vfe_params_irq(line, 1, 7, 190, VFE_PARAMS_IRQ_SOF | VFE_PARAMS_IRQ_RUP);
	KUNIT_EXPECT_EQ(test, t->returned, 0);
	vfe_params_irq(line, 0, 7, 200, VFE_PARAMS_IRQ_SOF | VFE_PARAMS_IRQ_RUP);
	KUNIT_EXPECT_EQ(test, line->params.phase, VFE_PARAMS_IDLE);
	KUNIT_EXPECT_EQ(test, line->params.active_bank, 1);
	KUNIT_EXPECT_EQ(test, t->returned, 1);
	KUNIT_EXPECT_EQ(test, t->last_sequence, 7u);
	KUNIT_EXPECT_EQ(test, t->state, VB2_BUF_STATE_DONE);
	list_add_tail(&t->buf.list, &line->params.pending);
	params_upload_work(&line->params.upload_work);
	KUNIT_EXPECT_EQ(test, t->uploaded_bank, 0);
	line->output.pix.sof_sequence = 8;
	vfe_params_irq(line, 0, 0, 300, VFE_PARAMS_IRQ_END);
	vfe_params_irq(line, 0, 8, 400, VFE_PARAMS_IRQ_SOF | VFE_PARAMS_IRQ_RUP);
	KUNIT_EXPECT_EQ(test, line->params.active_bank, 0);
	KUNIT_EXPECT_EQ(test, t->returned, 2);
}

/* Commit crossed into the next frame: the RUP IRQ labels the effective SOF. */
static void params_test_late_commit(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct vfe_line *line = params_test_line(t);

	params_test_live_begin(test);
	t->commit_error = 1;
	vfe_params_irq(line, 0, 0, 100, VFE_PARAMS_IRQ_END);
	KUNIT_ASSERT_EQ(test, line->params.phase, VFE_PARAMS_RUP);
	vfe_params_irq(line, 0, 7, 200, VFE_PARAMS_IRQ_SOF);	/* missed */
	KUNIT_EXPECT_EQ(test, line->params.phase, VFE_PARAMS_RUP);
	KUNIT_EXPECT_EQ(test, t->returned, 0);
	vfe_params_irq(line, 0, 8, 300, VFE_PARAMS_IRQ_SOF | VFE_PARAMS_IRQ_RUP);
	KUNIT_EXPECT_EQ(test, line->params.phase, VFE_PARAMS_IDLE);
	KUNIT_EXPECT_EQ(test, t->last_sequence, 8u);
	KUNIT_EXPECT_EQ(test, t->state, VB2_BUF_STATE_DONE);
	KUNIT_EXPECT_EQ(test, t->faults, 0);

	/* Late, but latched at once: labelled by the first SOF. */
	list_add_tail(&t->buf.list, &line->params.pending);
	params_upload_work(&line->params.upload_work);
	line->output.pix.sof_sequence = 9;
	vfe_params_irq(line, 0, 0, 400, VFE_PARAMS_IRQ_END);
	vfe_params_irq(line, 0, 9, 500, VFE_PARAMS_IRQ_SOF | VFE_PARAMS_IRQ_RUP);
	KUNIT_EXPECT_EQ(test, t->last_sequence, 9u);
	KUNIT_EXPECT_EQ(test, t->faults, 0);

	/* Missed by one SOF, then the next is read before its RUP. */
	list_add_tail(&t->buf.list, &line->params.pending);
	params_upload_work(&line->params.upload_work);
	line->output.pix.sof_sequence = 10;
	vfe_params_irq(line, 0, 0, 600, VFE_PARAMS_IRQ_END);
	vfe_params_irq(line, 0, 10, 700, VFE_PARAMS_IRQ_SOF);
	vfe_params_irq(line, 0, 11, 800, VFE_PARAMS_IRQ_SOF);
	KUNIT_EXPECT_EQ(test, line->params.phase, VFE_PARAMS_RUP);
	vfe_params_irq(line, 0, 0, 810, VFE_PARAMS_IRQ_RUP);
	KUNIT_EXPECT_EQ(test, line->params.phase, VFE_PARAMS_IDLE);
	KUNIT_EXPECT_EQ(test, t->last_sequence, 11u);
	KUNIT_EXPECT_EQ(test, t->faults, 0);
}

/* The RUP raised after the SOF was read arrives in an IRQ of its own. */
static void params_test_split_ack(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct vfe_line *line = params_test_line(t);

	params_test_live_begin(test);
	vfe_params_irq(line, 0, 0, 100, VFE_PARAMS_IRQ_END);
	vfe_params_irq(line, 0, 7, 200, VFE_PARAMS_IRQ_SOF);
	KUNIT_EXPECT_EQ(test, t->returned, 0);
	KUNIT_EXPECT_EQ(test, line->params.active_bank, 0);
	vfe_params_irq(line, 0, 0, 390, VFE_PARAMS_IRQ_RUP);
	KUNIT_EXPECT_EQ(test, line->params.phase, VFE_PARAMS_IDLE);
	KUNIT_EXPECT_EQ(test, line->params.active_bank, 1);
	KUNIT_EXPECT_EQ(test, t->returned, 1);
	KUNIT_EXPECT_EQ(test, t->last_sequence, 7u);
	KUNIT_EXPECT_EQ(test, t->state, VB2_BUF_STATE_DONE);
	KUNIT_EXPECT_EQ(test, t->faults, 0);
}

static void params_test_wrong_ack_sequence(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct vfe_line *line = params_test_line(t);

	params_test_live_begin(test);
	vfe_params_irq(line, 0, 0, 100, VFE_PARAMS_IRQ_END);
	vfe_params_irq(line, 0, 8, 200, VFE_PARAMS_IRQ_SOF | VFE_PARAMS_IRQ_RUP);
	KUNIT_EXPECT_EQ(test, t->faults, 1);
	KUNIT_EXPECT_EQ(test, t->state, VB2_BUF_STATE_ERROR);
}

static void params_test_live_fifo_partial(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct vfe_line *line = params_test_line(t);

	params_test_live_begin(test);
	t->second.config = t->result;
	t->second.config.mask = VFE_PARAMS_WB;
	t->second.config.wb[0] = 77;
	memset(t->second.config.gamma, 0, sizeof(t->second.config.gamma));
	list_add_tail(&t->second.list, &line->params.pending);
	params_upload_work(&line->params.upload_work);
	KUNIT_EXPECT_EQ(test, t->uploads, 1); /* Do not overwrite an owned bank. */
	vfe_params_irq(line, 0, 0, 100, VFE_PARAMS_IRQ_END);
	vfe_params_irq(line, 0, 7, 200, VFE_PARAMS_IRQ_SOF | VFE_PARAMS_IRQ_RUP);
	params_upload_work(&line->params.upload_work);
	KUNIT_EXPECT_EQ(test, t->uploads, 1); /* WB-only update requires no DMI. */
	KUNIT_EXPECT_EQ(test, line->params.staged.wb[0], 77);
	KUNIT_EXPECT_EQ(test, line->params.staged.gamma[0][63], 1008u | 15u << 10);
	KUNIT_EXPECT_EQ(test, line->params.staged_bank, 1);
	line->output.pix.sof_sequence = 8;
	vfe_params_irq(line, 0, 0, 300, VFE_PARAMS_IRQ_END);
	vfe_params_irq(line, 0, 8, 400, VFE_PARAMS_IRQ_SOF | VFE_PARAMS_IRQ_RUP);
	KUNIT_EXPECT_EQ(test, t->returned, 2);
	KUNIT_EXPECT_EQ(test, line->params.active.wb[0], 77);
}

static void params_test_cancel_ready(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct vfe_line *line = params_test_line(t);

	params_test_live_begin(test);
	params_stop(&line->params.queue);
	vfe_params_irq(line, 0, 0, 100, VFE_PARAMS_IRQ_END);
	KUNIT_EXPECT_EQ(test, t->commits, 0);
	KUNIT_EXPECT_EQ(test, t->returned, 1);
	KUNIT_EXPECT_EQ(test, t->state, VB2_BUF_STATE_ERROR);
	KUNIT_EXPECT_EQ(test, line->params.active_bank, 0);
}

static void params_test_cancel_committed_bank(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct vfe_line *line = params_test_line(t);

	params_test_live_begin(test);
	vfe_params_irq(line, 0, 0, 100, VFE_PARAMS_IRQ_END);
	params_stop(&line->params.queue);
	KUNIT_EXPECT_EQ(test, t->returned, 1);
	KUNIT_EXPECT_EQ(test, t->state, VB2_BUF_STATE_ERROR);
	KUNIT_EXPECT_EQ(test, line->params.phase, VFE_PARAMS_RUP);
	vfe_params_irq(line, 0, 7, 200, VFE_PARAMS_IRQ_SOF | VFE_PARAMS_IRQ_RUP);
	KUNIT_EXPECT_EQ(test, t->returned, 1); /* Cancelled buffer never completes twice. */
	KUNIT_EXPECT_EQ(test, line->params.active_bank, 1);
}

static void params_test_missing_ack(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct vfe_line *line = params_test_line(t);

	params_test_live_begin(test);
	vfe_params_irq(line, 0, 0, 100, VFE_PARAMS_IRQ_END);
	vfe_params_irq(line, 0, 7, 200, VFE_PARAMS_IRQ_SOF);
	vfe_params_irq(line, 0, 8, 300, VFE_PARAMS_IRQ_SOF);
	KUNIT_EXPECT_EQ(test, t->faults, 0);
	/* A RUP that never comes ends the capture at the timeout. */
	line->params.deadline = jiffies - 1;
	params_timeout_work(&line->params.timeout_work.work);
	KUNIT_EXPECT_EQ(test, t->faults, 1);
	KUNIT_EXPECT_EQ(test, t->state, VB2_BUF_STATE_ERROR);
	KUNIT_EXPECT_EQ(test, t->returned, 1);
	KUNIT_EXPECT_EQ(test, line->params.active_bank, 0);
}

static void params_test_separate_ack(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct vfe_line *line = params_test_line(t);

	params_test_live_begin(test);
	vfe_params_irq(line, 0, 0, 100, VFE_PARAMS_IRQ_END);
	vfe_params_irq(line, 0, 7, 200, VFE_PARAMS_IRQ_RUP);
	KUNIT_EXPECT_EQ(test, t->faults, 1);
	KUNIT_EXPECT_EQ(test, t->state, VB2_BUF_STATE_ERROR);
}

static void params_test_boundary_race(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct vfe_line *line = params_test_line(t);

	params_test_live_begin(test);
	t->commit_error = -EIO;
	vfe_params_irq(line, 0, 0, 100, VFE_PARAMS_IRQ_END);
	KUNIT_EXPECT_EQ(test, t->faults, 1);
	KUNIT_EXPECT_EQ(test, t->state, VB2_BUF_STATE_ERROR);
}

static void params_test_timeout(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct vfe_line *line = params_test_line(t);

	params_test_live_begin(test);
	/* A stale timer callback must use the current transaction's deadline. */
	params_timeout_work(&line->params.timeout_work.work);
	KUNIT_EXPECT_EQ(test, t->faults, 0);
	line->params.deadline = jiffies - 1;
	params_timeout_work(&line->params.timeout_work.work);
	KUNIT_EXPECT_EQ(test, t->faults, 1);
	KUNIT_EXPECT_EQ(test, t->state, VB2_BUF_STATE_ERROR);
}

static void params_test_bls_fields(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct {
		u32 version, size;
		struct camss_params_bls bls;
	} input = {
		.version = 1, .size = sizeof(struct camss_params_bls),
		.bls = {
			.header = { .type = CAMSS_PARAMS_BLS_EXPERIMENTAL,
				.flags = 2, .size = sizeof(struct camss_params_bls) },
			.offset = 1024, .scale_q11 = 2184,
			.threshold = { 11, 22, 33, 44 },
		},
	};
	unsigned int i;

	KUNIT_EXPECT_EQ(test, sizeof(input), (size_t)40);
	KUNIT_EXPECT_EQ(test, VFE_PARAMS_SIZE, (size_t)9368);
	KUNIT_ASSERT_EQ(test, vfe_params_parse(&t->result, &input, sizeof(input)), 0);
	KUNIT_EXPECT_EQ(test, t->result.mask, VFE_PARAMS_BLS);
	KUNIT_EXPECT_TRUE(test, t->result.bls_enabled);
	KUNIT_EXPECT_EQ(test, t->result.bls[0], 0x04440400u);
	KUNIT_EXPECT_EQ(test, t->result.bls[1], 0x002c0021u);
	KUNIT_EXPECT_EQ(test, t->result.bls[2], 0x0016000bu);
	/* The stock intermediate's 16-bit narrowing must not be copied. */
	input.bls.scale_q11 = 65536;
	KUNIT_ASSERT_EQ(test, vfe_params_parse(&t->result, &input, sizeof(input)), 0);
	KUNIT_EXPECT_EQ(test, t->result.bls[0], 0x80000400u);
	input.bls.scale_q11 = 131071;
	KUNIT_ASSERT_EQ(test, vfe_params_parse(&t->result, &input, sizeof(input)), 0);
	KUNIT_EXPECT_EQ(test, t->result.bls[0], 0xffff8400u);
	input.bls.scale_q11++;
	KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, &input, sizeof(input)), 0);
	KUNIT_EXPECT_EQ(test, t->result.bls[0], 0xffff8400u); /* atomic failure */
	input.bls.scale_q11 = 0;
	KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, &input, sizeof(input)), 0);
	input.bls.scale_q11 = 2048;
	input.bls.offset = 16384;
	KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, &input, sizeof(input)), 0);
	input.bls.offset = 16383;
	KUNIT_ASSERT_EQ(test, vfe_params_parse(&t->result, &input, sizeof(input)), 0);
	for (i = 0; i < 4; i++) {
		input.bls.threshold[i] = 16384;
		KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, &input, sizeof(input)), 0);
		input.bls.threshold[i] = 16383;
	}
	input.bls.header.flags = 1;
	KUNIT_ASSERT_EQ(test, vfe_params_parse(&t->result, &input, sizeof(input)), 0);
	KUNIT_EXPECT_FALSE(test, t->result.bls_enabled);
	input.bls._pad0 = 1;
	KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, &input, sizeof(input)), 0);
	input.bls._pad0 = 0;
	for (i = 0; i < 2; i++) {
		input.bls._pad[i] = 1;
		KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, &input, sizeof(input)), 0);
		input.bls._pad[i] = 0;
	}
	input.bls.header.type = 10; /* internal mask is NOT a wire assignment */
	KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, &input, sizeof(input)), 0);
}

static void params_test_bls_merge_and_duplicate(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct {
		u32 version, size;
		struct camss_params_bls bls[2];
	} input = { .version = 1, .size = 2 * sizeof(struct camss_params_bls) };
	struct vfe_pix_params *active = &t->result, *update = &t->second.config;

	input.bls[0].header = (struct v4l2_isp_params_block_header) {
		.type = CAMSS_PARAMS_BLS_EXPERIMENTAL, .flags = 2,
		.size = sizeof(struct camss_params_bls),
	};
	input.bls[0].scale_q11 = 2048;
	input.bls[1] = input.bls[0];
	KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, &input, sizeof(input)), 0);
	vfe_params_defaults(active);
	KUNIT_EXPECT_FALSE(test, active->bls_enabled);
	vfe_params_defaults(update);
	update->mask = VFE_PARAMS_BLS;
	update->bls_enabled = true;
	update->bls[0] = 0x04440400;
	params_merge(active, update);
	KUNIT_EXPECT_TRUE(test, active->bls_enabled);
	KUNIT_EXPECT_EQ(test, active->wb[0], 128);
	update->mask = VFE_PARAMS_WB;
	update->wb[0] = 192;
	update->bls_enabled = false;
	params_merge(active, update);
	KUNIT_EXPECT_TRUE(test, active->bls_enabled);
	KUNIT_EXPECT_EQ(test, active->bls[0], 0x04440400u);
	update->mask = VFE_PARAMS_BLS;
	params_merge(active, update);
	KUNIT_EXPECT_FALSE(test, active->bls_enabled);
	KUNIT_EXPECT_EQ(test, active->wb[0], 192);
}

static void params_test_abf_original_arm_vectors(struct kunit *test)
{
	struct params_test *t = test->priv;
	unsigned int n, i;

	/* Python's typed wire payloads, original Android ARM output as expected.
	 * This crosses the language/UAPI/parser boundary without a second packer. */
	for (n = 0; n < ARRAY_SIZE(abf_native_vectors); n++) {
		KUNIT_ASSERT_EQ(test, vfe_params_parse(&t->result,
			abf_native_vectors[n].input, sizeof(abf_native_vectors[n].input)), 0);
		for (i = 0; i < 23; i++)
			KUNIT_EXPECT_EQ(test, t->result.abf[i], abf_native_vectors[n].expected[i]);
		for (i = 0; i < 64; i++)
			KUNIT_EXPECT_EQ(test, t->result.abf_lut[i], abf_native_vectors[n].expected[23+i]);
	}
}

static void params_test_abf_fields_and_merge(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct {
		u32 version, size;
		struct camss_params_abf abf[2];
	} input = { .version = 1, .size = sizeof(struct camss_params_abf) };
	struct camss_params_abf *p = &input.abf[0];
	size_t size = 8 + sizeof(*p);
	unsigned int i, c;

	*p = (struct camss_params_abf) {
		.header = { .type = CAMSS_PARAMS_ABF_EXPERIMENTAL, .flags = 2, .size = sizeof(*p) },
		.bx = -2312, .by = -1734, .r_square_init = 0x7f7164, .r_square_shift = 10,
		.black_level = 514, .bpc_offset = 64, .noise_anchor = 60, .noise_gap = 64,
		.fmax = 8, .fmin = 8, .max_shift = 4, .min_shift = 4, .cross_plane = 1,
		.distance = { {3,2,1}, {3,2,1} }, .noise_lo = {205,123},
		.noise_slope = {-256,256}, .noise_shift = {10,9},
		.radial_anchor = {0,655,1474,2620},
	};
	for (i = 0; i < 64; i++) {
		p->noise_base[i] = 511 - i;
		p->noise_delta[i] = i;
	}
	KUNIT_EXPECT_EQ(test, sizeof(*p), (size_t)344);
	KUNIT_EXPECT_EQ(test, VFE_PARAMS_SIZE, (size_t)9368);
	KUNIT_ASSERT_EQ(test, vfe_params_parse(&t->result, &input, size), 0);
	KUNIT_EXPECT_EQ(test, t->result.mask, (u32)VFE_PARAMS_ABF);
	KUNIT_EXPECT_EQ(test, t->result.abf[0], 0x06363005u);
	KUNIT_EXPECT_EQ(test, t->result.abf[5], 0x393a36f8u);
	KUNIT_EXPECT_EQ(test, t->result.abf[18], 0x00400808u);
	KUNIT_EXPECT_EQ(test, t->result.abf[19], 0x00020244u);
	KUNIT_EXPECT_EQ(test, t->result.abf[21], 0x0a3000cdu);
	KUNIT_EXPECT_EQ(test, t->result.abf[22], 0x0910007bu);
	KUNIT_EXPECT_EQ(test, t->result.abf_lut[63], 448u | 63u << 9);
#define ABF_REJECT_FIELD(field, bad) do { \
	int saved = p->field; \
	p->field = bad; \
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, &input, size), -ERANGE); \
	p->field = saved; \
} while (0)
	ABF_REJECT_FIELD(bx, -3121); ABF_REJECT_FIELD(bx, 3111);
	ABF_REJECT_FIELD(by, -8193); ABF_REJECT_FIELD(by, -4);
	ABF_REJECT_FIELD(r_square_init, 0x4948901); ABF_REJECT_FIELD(r_square_shift, 16);
	ABF_REJECT_FIELD(black_level, 4096); ABF_REJECT_FIELD(bpc_offset, 4096);
	ABF_REJECT_FIELD(noise_anchor, 1024); ABF_REJECT_FIELD(noise_gap, 0);
	ABF_REJECT_FIELD(noise_gap, 1024); ABF_REJECT_FIELD(fmax, 64); ABF_REJECT_FIELD(fmin, 64);
	ABF_REJECT_FIELD(max_shift, 15); ABF_REJECT_FIELD(min_shift, 15);
	ABF_REJECT_FIELD(cross_plane, 2); ABF_REJECT_FIELD(single_bpc, 2);
	for (i = 0; i < 64; i++) {
		ABF_REJECT_FIELD(noise_base[i], 512); ABF_REJECT_FIELD(noise_delta[i], 512);
	}
	for (i = 0; i < 4; i++) {
		ABF_REJECT_FIELD(radial_anchor[i], 4096); ABF_REJECT_FIELD(curve_offset[i], 65);
		for (c = 0; c < 2; c++)
			ABF_REJECT_FIELD(radial_shift[c][i], 16);
	}
	for (c = 0; c < 2; c++) {
		ABF_REJECT_FIELD(noise_lo[c], 257); ABF_REJECT_FIELD(noise_slope[c], -257);
		ABF_REJECT_FIELD(noise_slope[c], 257); ABF_REJECT_FIELD(noise_shift[c], 11);
		ABF_REJECT_FIELD(pixel_match[c], 5); ABF_REJECT_FIELD(distance[c][0], 0);
		ABF_REJECT_FIELD(distance[c][0], 5); ABF_REJECT_FIELD(distance[c][1], 3);
		ABF_REJECT_FIELD(distance[c][2], 2);
	}
#undef ABF_REJECT_FIELD
	p->_pad[2] = 1;
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, &input, size), -EINVAL);
	p->_pad[2] = 0;
	p->header.flags = 1;
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, &input, size), -EINVAL);
	p->header.flags = 2;
	input.abf[1] = *p;
	input.size *= 2;
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, &input, sizeof(input)), -EINVAL);
	/* A failed parse leaves the previous complete result intact. */
	KUNIT_EXPECT_EQ(test, t->result.abf_lut[63], 448u | 63u << 9);
	vfe_params_defaults(&t->second.config);
	t->second.config.mask = VFE_PARAMS_BPC;
	t->second.config.bpc[0] = 8;
	params_merge(&t->result, &t->second.config);
	KUNIT_EXPECT_EQ(test, t->result.abf[0], 0x06363005u);
	t->second.config.mask = VFE_PARAMS_ABF;
	t->second.config.abf[0] = 5;
	t->second.config.abf_lut[63] = 123;
	params_merge(&t->result, &t->second.config);
	KUNIT_EXPECT_EQ(test, t->result.abf[0], 5u);
	KUNIT_EXPECT_EQ(test, t->result.abf_lut[63], 123u);
	KUNIT_EXPECT_EQ(test, t->result.bpc[0], 8u);
}

static void params_test_bpc_fields_and_merge(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct {
		u32 version, size;
		struct camss_params_bpc bpc[2];
	} input = { .version = 1, .size = sizeof(struct camss_params_bpc) };
	struct camss_params_bpc *p = &input.bpc[0];
	size_t size = 8 + sizeof(*p);
	unsigned int i;

	*p = (struct camss_params_bpc) {
		.header = { .type = CAMSS_PARAMS_BPC_EXPERIMENTAL,
			.flags = 2, .size = sizeof(*p) },
		.ratio_q12 = { 128, 131071, 2858, 1969 },
		.black_level = 4095, .bpc_offset = 16383, .bcc_offset = 16383,
		.threshold = 8191, .hot_disabled = 1, .cold_disabled = 1,
		.same_channel = 1, .fmax = 127, .fmin = 64,
	};
	KUNIT_EXPECT_EQ(test, sizeof(*p), (size_t)40);
	KUNIT_ASSERT_EQ(test, vfe_params_parse(&t->result, &input, size), 0);
	KUNIT_EXPECT_EQ(test, t->result.mask, (u32)VFE_PARAMS_BPC);
	KUNIT_EXPECT_EQ(test, t->result.bpc[0], 32767u);
	KUNIT_EXPECT_EQ(test, t->result.bpc[5], 0x3fff3fffu);
	KUNIT_EXPECT_EQ(test, t->result.bpc[6], 0x1fff407fu);
	for (i = 0; i < 4; i++) {
		u32 saved = p->ratio_q12[i];
		p->ratio_q12[i] = 127;
		KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, &input, size), -ERANGE);
		p->ratio_q12[i] = 131072;
		KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, &input, size), -ERANGE);
		p->ratio_q12[i] = saved;
	}
#define BPC_REJECT_FIELD(field, bad) do { \
	unsigned int saved = p->field; \
	p->field = bad; \
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, &input, size), -ERANGE); \
	p->field = saved; \
} while (0)
	BPC_REJECT_FIELD(black_level, 4096);
	BPC_REJECT_FIELD(bpc_offset, 16384);
	BPC_REJECT_FIELD(bcc_offset, 16384);
	BPC_REJECT_FIELD(threshold, 8192);
	BPC_REJECT_FIELD(hot_disabled, 2);
	BPC_REJECT_FIELD(cold_disabled, 2);
	BPC_REJECT_FIELD(same_channel, 2);
	BPC_REJECT_FIELD(fmax, 63);
	BPC_REJECT_FIELD(fmax, 128);
	BPC_REJECT_FIELD(fmin, 65);
#undef BPC_REJECT_FIELD
	p->_pad[2] = 1;
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, &input, size), -EINVAL);
	p->_pad[2] = 0;
	p->header.flags = 1;
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, &input, size), -EINVAL);
	p->header.flags = 2;
	input.bpc[1] = *p;
	input.size *= 2;
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, &input, sizeof(input)), -EINVAL);
	KUNIT_EXPECT_EQ(test, t->result.bpc[6], 0x1fff407fu);
	vfe_params_defaults(&t->second.config);
	t->second.config.mask = VFE_PARAMS_DEMUX;
	t->second.config.demux[0] = 1;
	params_merge(&t->result, &t->second.config);
	KUNIT_EXPECT_EQ(test, t->result.bpc[0], 32767u);
	t->second.config.mask = VFE_PARAMS_BPC;
	t->second.config.bpc[0] = 8;
	params_merge(&t->result, &t->second.config);
	KUNIT_EXPECT_EQ(test, t->result.bpc[0], 8u);
	KUNIT_EXPECT_EQ(test, t->result.demux[0], 1u);
}

static void params_test_demux_fields_and_merge(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct {
		u32 version, size;
		struct camss_params_demux demux[2];
	} input = { .version = 1, .size = sizeof(struct camss_params_demux) };
	struct camss_params_demux *p = &input.demux[0];
	size_t size = 8 + sizeof(*p);
	unsigned int i;

	p->header = (struct v4l2_isp_params_block_header) {
		.type = CAMSS_PARAMS_DEMUX_EXPERIMENTAL, .flags = 2,
		.size = sizeof(*p),
	};
	for (i = 0; i < 4; i++)
		p->gain_q10[i] = 11 * (i + 1);
	p->black_offset = 0xabc;
	KUNIT_EXPECT_EQ(test, sizeof(*p), (size_t)24);
	KUNIT_ASSERT_EQ(test, vfe_params_parse(&t->result, &input, size), 0);
	KUNIT_EXPECT_EQ(test, t->result.mask, (u32)VFE_PARAMS_DEMUX);
	KUNIT_EXPECT_EQ(test, t->result.demux[0], 0xabc0abc1u);
	KUNIT_EXPECT_EQ(test, t->result.demux[1], 0x00210016u);
	KUNIT_EXPECT_EQ(test, t->result.demux[2], 0x000b002cu);
	KUNIT_EXPECT_EQ(test, t->result.demux[3], t->result.demux[1]);
	KUNIT_EXPECT_EQ(test, t->result.demux[4], t->result.demux[2]);
	for (i = 0; i < 4; i++) {
		p->gain_q10[i] = 32768;
		KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, &input, size), -ERANGE);
		/* Rejected input must not change the previously parsed state. */
		KUNIT_EXPECT_EQ(test, t->result.demux[2], 0x000b002cu);
		p->gain_q10[i] = 11 * (i + 1);
	}
	p->black_offset = 4096;
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, &input, size), -ERANGE);
	p->black_offset = 4095;
	p->gain_q10[0] = 0;
	p->gain_q10[3] = 32767;
	KUNIT_ASSERT_EQ(test, vfe_params_parse(&t->result, &input, size), 0);
	p->_pad[2] = 1;
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, &input, size), -EINVAL);
	p->_pad[2] = 0;
	p->header.flags = 1;
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, &input, size), -EINVAL);
	p->header.flags = 2;
	input.demux[1] = *p;
	input.size *= 2;
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, &input, sizeof(input)), -EINVAL);
	vfe_params_defaults(&t->second.config);
	t->second.config.mask = VFE_PARAMS_WB;
	t->second.config.wb[0] = 192;
	params_merge(&t->result, &t->second.config);
	KUNIT_EXPECT_EQ(test, t->result.demux[0], 0xfff0fff1u);
	KUNIT_EXPECT_EQ(test, t->result.wb[0], 192);
	t->second.config.mask = VFE_PARAMS_DEMUX;
	t->second.config.demux[0] = 1;
	params_merge(&t->result, &t->second.config);
	KUNIT_EXPECT_EQ(test, t->result.demux[0], 1u);
	KUNIT_EXPECT_EQ(test, t->result.wb[0], 192);
}

static void params_test_linear_fields(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct {
		u32 version, size;
		struct camss_params_linearization linear;
	} input = { .version = 1, .size = sizeof(struct camss_params_linearization) };
	unsigned int c, i;

	input.linear.header = (struct v4l2_isp_params_block_header) {
		.type = CAMSS_PARAMS_LINEARIZATION_EXPERIMENTAL, .flags = 2,
		.size = sizeof(struct camss_params_linearization),
	};
	for (c = 0; c < 4; c++) {
		for (i = 0; i < 8; i++)
			input.linear.knee[c][i] = 100 * c + i;
		for (i = 0; i < 9; i++) {
			input.linear.base[c][i] = c + i;
			input.linear.slope_q11[c][i] = 2048 + 16 * c + i;
		}
	}
	KUNIT_EXPECT_EQ(test, sizeof(input), (size_t)296);
	KUNIT_ASSERT_EQ(test, vfe_params_parse(&t->result, &input, sizeof(input)), 0);
	KUNIT_EXPECT_TRUE(test, t->result.linear_enabled);
	KUNIT_EXPECT_EQ(test, t->result.mask, (u32)VFE_PARAMS_LINEARIZATION);
	KUNIT_EXPECT_EQ(test, t->result.linear_knee[0], 1u);
	KUNIT_EXPECT_EQ(test, t->result.linear_knee[4], 200u << 16 | 201u);
	KUNIT_EXPECT_EQ(test, t->result.linear_knee[8], 300u << 16 | 301u);
	KUNIT_EXPECT_EQ(test, t->result.linear_knee[12], 100u << 16 | 101u);
	KUNIT_EXPECT_EQ(test, t->result.linear_lut[35], 11ull | (2096ull + 8) << 14);
	input.linear.slope_q11[3][8] = 0x4000000;
	KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, &input, sizeof(input)), 0);
	input.linear.slope_q11[3][8] = 0x3ffffff;
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, &input, sizeof(input)), 0);
	input.linear.base[0][0] = 16384;
	KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, &input, sizeof(input)), 0);
	input.linear.base[0][0] = 0;
	input.linear.knee[0][7] = 16384;
	KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, &input, sizeof(input)), 0);
	input.linear.knee[0][7] = 5;
	KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, &input, sizeof(input)), 0);
	input.linear.knee[0][7] = 7;
	input.linear.header.flags = 1;
	KUNIT_ASSERT_EQ(test, vfe_params_parse(&t->result, &input, sizeof(input)), 0);
	KUNIT_EXPECT_FALSE(test, t->result.linear_enabled);
	input.linear.header.type = 11; /* internal mask is not the wire type */
	KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, &input, sizeof(input)), 0);
}

static void params_test_independent_lut_banks(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct vfe_line *line = params_test_line(t);
	unsigned int i;
	const u32 masks[] = { VFE_PARAMS_LINEARIZATION,
		VFE_PARAMS_GAMMA, VFE_PARAMS_LSC, VFE_PARAMS_ABF, VFE_PARAMS_GTM, VFE_PARAMS_DMI };
	const u8 banks[] = { 3, 2, 6, 14, 30, 1 };

	params_test_live_begin(test);
	vfe_params_irq(line, 0, 0, 100, VFE_PARAMS_IRQ_END);
	vfe_params_irq(line, 0, 7, 200, VFE_PARAMS_IRQ_SOF | VFE_PARAMS_IRQ_RUP);
	for (i = 0; i < ARRAY_SIZE(masks); i++) {
		t->buf.config.mask = masks[i];
		t->buf.config.linear_enabled = true;
		t->buf.config.linear_lut[35] = 0x123456789aull;
		t->buf.config.lsc_lut[1][220] = 0x1abc123;
		t->buf.config.lsc_enabled = true;
		t->buf.config.lsc_extent[0] = 2016;
		t->buf.config.lsc_extent[1] = 1512;
		list_add_tail(&t->buf.list, &line->params.pending);
		params_upload_work(&line->params.upload_work);
		KUNIT_EXPECT_EQ(test, t->uploaded_bank, banks[i]);
		KUNIT_EXPECT_TRUE(test, line->params.staged.linear_enabled);
		KUNIT_EXPECT_EQ(test, line->params.staged.linear_lut[35], 0x123456789aull);
		line->output.pix.sof_sequence = 8 + i;
		vfe_params_irq(line, 0, 0, 300 + 200 * i, VFE_PARAMS_IRQ_END);
		vfe_params_irq(line, 0, 8 + i, 400 + 200 * i,
			       VFE_PARAMS_IRQ_SOF | VFE_PARAMS_IRQ_RUP);
		KUNIT_EXPECT_EQ(test, line->params.active_bank, banks[i]);
		if (i >= 2) {
			KUNIT_EXPECT_TRUE(test, line->params.active.lsc_enabled);
			KUNIT_EXPECT_EQ(test, line->params.active.lsc_lut[1][220], 0x1abc123u);
		}
	}
	KUNIT_EXPECT_EQ(test, t->returned, 7);
}

/* Live BAF: another bank, and another window if allowed, else the buffer fails alone. */
static void params_test_baf_live(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct vfe_line *line = params_test_line(t);
	struct vfe_baf_config *baf = &t->buf.config.baf;
	static const struct {
		bool live, window, on;
		u16 left;
		bool ok;
	} rows[] = {
		{ true, false, true, 750, true },
		{ true, false, true, 752, false },
		{ true, true, true, 752, true },
		{ true, true, true, 1772, true },
		{ true, true, true, 1774, false },	/* beyond the frame */
		{ true, true, false, 750, false },
		{ false, true, true, 750, false },
		{ true, true, true, 750, true },
	};
	const bool live = vfe170_baf_live, window = vfe170_baf_window;
	const bool on = vfe170_baf, bhist = vfe170_bhist;
	unsigned int i;
	u8 bank = 1;	/* the gamma of params_test_live_begin() */

	params_test_live_begin(test);
	vfe_params_irq(line, 0, 0, 100, VFE_PARAMS_IRQ_END);
	vfe_params_irq(line, 0, 7, 200, VFE_PARAMS_IRQ_SOF | VFE_PARAMS_IRQ_RUP);
	vfe170_baf = true;
	vfe170_bhist = true;
	baf->top = 400;
	baf->width = 219;
	baf->height = 99;
	line->stats.baf = *baf;
	line->stats.baf.left = 750;
	t->buf.config.mask = VFE_PARAMS_BAF;
	for (i = 0; i < ARRAY_SIZE(rows); i++) {
		int uploads = t->uploads;

		vfe170_baf_live = rows[i].live;
		vfe170_baf_window = rows[i].window;
		line->stats.baf_on = rows[i].on;
		baf->left = rows[i].left;
		baf->reg[27] = 100 + i;
		list_add_tail(&t->buf.list, &line->params.pending);
		params_upload_work(&line->params.upload_work);
		KUNIT_EXPECT_EQ(test, t->uploads, uploads + rows[i].ok);
		if (rows[i].ok) {
			bank ^= BIT(VFE_BANK_BAF);
			KUNIT_EXPECT_EQ(test, t->uploaded_bank, bank);
			line->output.pix.sof_sequence = 8 + i;
			vfe_params_irq(line, 0, 0, 300, VFE_PARAMS_IRQ_END);
			vfe_params_irq(line, 0, 8 + i, 400,
				       VFE_PARAMS_IRQ_SOF | VFE_PARAMS_IRQ_RUP);
			KUNIT_EXPECT_EQ(test, line->params.active.baf.reg[27], 100 + i);
			KUNIT_EXPECT_EQ(test, line->params.active.baf.left, rows[i].left);
		}
		KUNIT_EXPECT_EQ(test, line->params.active_bank, bank);
		KUNIT_EXPECT_EQ(test, line->params.phase, VFE_PARAMS_IDLE);
		KUNIT_EXPECT_EQ(test, t->returned, 2 + i);
		KUNIT_EXPECT_EQ(test, t->state,
				rows[i].ok ? VB2_BUF_STATE_DONE : VB2_BUF_STATE_ERROR);
		KUNIT_EXPECT_EQ(test, t->faults, 0);
	}
	vfe170_baf_live = live;
	vfe170_baf_window = window;
	vfe170_baf = on;
	vfe170_bhist = bhist;
}

static void params_test_lsc_fields_and_coverage(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct vfe_line *line = params_test_line(t);
	struct {
		u32 version, size;
		struct camss_params_lsc lsc;
	} *input = kunit_kzalloc(test, sizeof(*input), GFP_KERNEL);
	struct camss_params_lsc *p;
	unsigned int c, i;
	const u32 regs[] = { 0x0b3c0000, 0x002f003f, 0x4aaaa017, 0x0800001f,
		0x002f003f, 0x4aaaa017, 0x0800001f, 0x3fffc000, 0x600c,
		0x3fffc000, 0x600c };

	KUNIT_ASSERT_NOT_NULL(test, input);
	KUNIT_EXPECT_EQ(test, sizeof(input->lsc), 1792u);
	KUNIT_EXPECT_EQ(test, VFE_PARAMS_SIZE, 9368u);
	input->version = 1;
	input->size = sizeof(input->lsc);
	p = &input->lsc;
	p->header = (struct v4l2_isp_params_block_header) {
		.type = CAMSS_PARAMS_LSC_EXPERIMENTAL, .flags = 2, .size = sizeof(*p),
	};
	p->subgrid_width = 32;
	p->subgrid_height = 24;
	p->offset_x = 12;
	p->offset_y = 6;
	p->interpolation_factor = 1;
	for (c = 0; c < 4; c++)
		for (i = 0; i < CAMSS_LSC_NODES; i++)
			p->gain[c][i] = 1024 + 100 * c + i;
	KUNIT_ASSERT_EQ(test, vfe_params_parse(&t->result, input, sizeof(*input)), 0);
	KUNIT_EXPECT_EQ(test, t->result.mask, VFE_PARAMS_LSC);
	KUNIT_EXPECT_TRUE(test, t->result.lsc_enabled);
	for (i = 0; i < ARRAY_SIZE(regs); i++)
		KUNIT_EXPECT_EQ(test, t->result.lsc[i], regs[i]);
	KUNIT_EXPECT_EQ(test, t->result.lsc_lut[0][220], 1244u | 1344u << 13);
	KUNIT_EXPECT_EQ(test, t->result.lsc_lut[1][220], 1544u | 1444u << 13);
	KUNIT_EXPECT_EQ(test, params_check_size(&t->result, 2000, 1128), 0);
	KUNIT_EXPECT_EQ(test, params_check_size(&t->result, 2024, 1140), 0);
	KUNIT_EXPECT_EQ(test, params_check_size(&t->result, 2026, 1140), -ERANGE);
	KUNIT_EXPECT_EQ(test, params_check_size(&t->result, 2000, 1142), -ERANGE);
	/* A format change after QBUF must not consume an incompatible startup. */
	t->buf.config = t->result;
	list_add_tail(&t->buf.list, &line->params.pending);
	line->params.streaming = true;
	line->fmt[MSM_VFE_PAD_SINK].width = 4000;
	line->fmt[MSM_VFE_PAD_SINK].height = 2256;
	KUNIT_EXPECT_EQ(test, vfe_params_take(line, &t->result), -ERANGE);
	KUNIT_EXPECT_FALSE(test, list_empty(&line->params.pending));
	line->fmt[MSM_VFE_PAD_SINK].width = 2000;
	line->fmt[MSM_VFE_PAD_SINK].height = 1128;
	KUNIT_ASSERT_EQ(test, vfe_params_take(line, &t->result), 0);
	KUNIT_EXPECT_TRUE(test, list_empty(&line->params.pending));
	KUNIT_EXPECT_EQ(test, line->params.width, 2000u);
	KUNIT_EXPECT_EQ(test, line->params.height, 1128u);
	p->gain[3][220] = 8192;
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, input, sizeof(*input)), -ERANGE);
	KUNIT_EXPECT_EQ(test, t->result.lsc_lut[1][220], 1544u | 1444u << 13);
	p->gain[3][220] = 1023;
	p->header.flags = 1;
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, input, sizeof(*input)), -ERANGE);
	p->gain[3][220] = 8191;
	KUNIT_ASSERT_EQ(test, vfe_params_parse(&t->result, input, sizeof(*input)), 0);
	KUNIT_EXPECT_FALSE(test, t->result.lsc_enabled);
	p->subgrid_width = 8;
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, input, sizeof(*input)), -ERANGE);
	p->subgrid_width = 32;
	p->subgrid_height = 513;
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, input, sizeof(*input)), -ERANGE);
	p->subgrid_height = 24;
	p->interpolation_factor = 4;
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, input, sizeof(*input)), -ERANGE);
	p->interpolation_factor = 1;
	p->offset_x = 64;
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, input, sizeof(*input)), -ERANGE);
	p->offset_x = 12;
	p->_pad[6] = 1;
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, input, sizeof(*input)), -EINVAL);
}

struct params_test_iq {
	u32 version, size;
	struct camss_params_iq_replay h;
	u32 data[CAMSS_IQ_REPLAY_MAX_REGS * 2 + CAMSS_IQ_REPLAY_MAX_LUTS +
		 CAMSS_IQ_REPLAY_LUT_WORDS];
};

/* Registers, then the LUTs in @luts (vfe_iq_luts indices) at @bank. */
static size_t params_test_iq_build(struct params_test_iq *in, const u32 (*regs)[2],
				   unsigned int nregs, u8 luts, u8 bank)
{
	u32 *w = in->data;
	unsigned int i, j, n = 0;
	size_t block;

	memset(in, 0, sizeof(*in));
	for (i = 0; i < nregs; i++) {
		*w++ = regs[i][0];
		*w++ = regs[i][1];
	}
	for (i = 0; i < VFE_IQ_LUTS; i++) {
		struct camss_iq_lut h = { vfe_iq_luts[i].sel, bank, vfe_iq_luts[i].words };

		if (!(luts & BIT(i)))
			continue;
		memcpy(w++, &h, sizeof(h));
		for (j = 0; j < h.words; j++)
			*w++ = i << 16 | j;
		n++;
	}
	block = ALIGN((u8 *)w - (u8 *)&in->h, 8);
	in->h.header = (struct v4l2_isp_params_block_header) {
		.type = CAMSS_PARAMS_IQ_REPLAY_EXPERIMENTAL, .flags = 2, .size = block,
	};
	in->h.num_regs = nregs;
	in->h.num_luts = n;
	in->version = 1;
	in->size = block;
	return 8 + block;
}

#define PARAMS_TEST_GAMMA_LUTS GENMASK(7, 5)

static void params_test_iq_replay_parse(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct params_test_iq *in = kunit_kzalloc(test, sizeof(*in), GFP_KERNEL);
	u32 regs[][2] = {
		{ 0x798, 7 }, { 0x6b0, 0x041e81dd }, { 0x40, 0xdc6 }, { 0x48, 0xe },
		{ 0xf40, 0x01fe1eae }, { 0xbe8, 0x06c50907 },
	};
	/* Driver-owned or unnamed offsets: bus WM, CAMIF, ZOOM_EN, STATS_EN,
	 * DMI, scaler, ABF gap, reg update, IRQ mask, HDR, pedestal.
	 */
	static const u32 denied[] = { 0x2208, 0x478, 0x4c, 0x44, 0xc24, 0xa3c,
		0x5ec, 0x4ac, 0x5c, 0x57c, 0x4d8, 0x6b2 };
	size_t size;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, in);
	KUNIT_EXPECT_EQ(test, VFE_IQ_BLOCK_MAX, (size_t)5176);
	size = params_test_iq_build(in, regs, ARRAY_SIZE(regs), PARAMS_TEST_GAMMA_LUTS, 1);
	KUNIT_ASSERT_EQ(test, vfe_params_parse(&t->result, in, size), 0);
	KUNIT_EXPECT_EQ(test, t->result.mask, VFE_PARAMS_IQ);
	KUNIT_EXPECT_EQ(test, t->result.iq.nregs, 6);
	KUNIT_EXPECT_EQ(test, t->result.iq.reg[1][0], 0x6b0u);
	KUNIT_EXPECT_EQ(test, t->result.iq.reg[1][1], 0x041e81ddu);
	KUNIT_EXPECT_EQ(test, t->result.iq.luts, (u8)PARAMS_TEST_GAMMA_LUTS);
	KUNIT_EXPECT_EQ(test, t->result.iq.classes, (u8)BIT(VFE_BANK_GAMMA));
	KUNIT_EXPECT_EQ(test, t->result.iq.banks, (u8)BIT(VFE_BANK_GAMMA));
	KUNIT_EXPECT_EQ(test, t->result.iq.lut[834 + 63], 7u << 16 | 63);
	for (i = 0; i < ARRAY_SIZE(denied); i++) {
		regs[1][0] = denied[i];
		size = params_test_iq_build(in, regs, ARRAY_SIZE(regs),
					    PARAMS_TEST_GAMMA_LUTS, 1);
		KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, in, size), 0);
	}
	regs[1][0] = 0x6b0;
	/* Module enables: IQ bits only; demux/demosaic/RGB LUT stay on. */
	regs[2][1] = 0xdc6 | BIT(4);
	size = params_test_iq_build(in, regs, ARRAY_SIZE(regs), PARAMS_TEST_GAMMA_LUTS, 1);
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, in, size), -EPERM);
	regs[2][1] = 0xdc6 & ~BIT(10);
	size = params_test_iq_build(in, regs, ARRAY_SIZE(regs), PARAMS_TEST_GAMMA_LUTS, 1);
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, in, size), -EPERM);
	regs[2][1] = 0x404;
	regs[3][1] = 0x6;
	size = params_test_iq_build(in, regs, ARRAY_SIZE(regs), PARAMS_TEST_GAMMA_LUTS, 1);
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, in, size), -EPERM);
	regs[2][1] = 0xdc6;
	regs[3][1] = 0xe;
	/* Bank selects must match the uploads, all channels together. */
	regs[0][1] = 3;
	size = params_test_iq_build(in, regs, ARRAY_SIZE(regs), PARAMS_TEST_GAMMA_LUTS, 1);
	KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, in, size), 0);
	regs[0][1] = 0;
	size = params_test_iq_build(in, regs, ARRAY_SIZE(regs), PARAMS_TEST_GAMMA_LUTS, 1);
	KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, in, size), 0);
	size = params_test_iq_build(in, regs, ARRAY_SIZE(regs), PARAMS_TEST_GAMMA_LUTS, 0);
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, in, size), 0);
	regs[0][1] = 7;
	size = params_test_iq_build(in, regs, ARRAY_SIZE(regs), BIT(5) | BIT(6), 1);
	KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, in, size), 0);
	size = params_test_iq_build(in, regs, ARRAY_SIZE(regs), 0, 1);
	KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, in, size), 0);
	size = params_test_iq_build(in, regs + 1, ARRAY_SIZE(regs) - 1,
				    PARAMS_TEST_GAMMA_LUTS, 1);
	KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, in, size), 0);
	/* LSC needs both tables; complete LSC/ABF/GTM/linearization pass. */
	{
		u32 banked[][2] = { { 0x4dc, 1 }, { 0x5e8, 0x06363007 },
			{ 0x6bc, 0x0b3d0000 }, { 0x794, 1 }, { 0x798, 7 } };

		size = params_test_iq_build(in, banked, 5, 0xff, 1);
		KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, in, size), 0);
		KUNIT_EXPECT_EQ(test, t->result.iq.classes, (u8)GENMASK(4, 0));
		KUNIT_EXPECT_EQ(test, t->result.iq.banks, (u8)GENMASK(4, 0));
		size = params_test_iq_build(in, banked, 5, 0xff & ~BIT(3), 1);
		KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, in, size), 0);
		banked[1][1] &= ~BIT(1);
		size = params_test_iq_build(in, banked, 5, 0xff, 1);
		KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, in, size), 0);
	}
	/* Structure: duplicates, lengths, banks, selects, flags, padding. */
	regs[1][0] = 0x798;
	size = params_test_iq_build(in, regs, ARRAY_SIZE(regs), PARAMS_TEST_GAMMA_LUTS, 1);
	KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, in, size), 0);
	regs[1][0] = 0x6b0;
	size = params_test_iq_build(in, regs, ARRAY_SIZE(regs), PARAMS_TEST_GAMMA_LUTS, 2);
	KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, in, size), 0);
	size = params_test_iq_build(in, regs, ARRAY_SIZE(regs), PARAMS_TEST_GAMMA_LUTS, 1);
	in->data[ARRAY_SIZE(regs) * 2] = 0x3a | 1 << 8 | 64 << 16; /* BHIST RAM */
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, in, size), -EPERM);
	in->data[ARRAY_SIZE(regs) * 2] = 26 | 1 << 8 | 63 << 16;
	KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, in, size), 0);
	size = params_test_iq_build(in, regs, ARRAY_SIZE(regs), PARAMS_TEST_GAMMA_LUTS, 1);
	in->h.header.flags = 1;
	KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, in, size), 0);
	in->h.header.flags = 2;
	in->h._pad = 1;
	KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, in, size), 0);
	in->h._pad = 0;
	in->h.num_regs = CAMSS_IQ_REPLAY_MAX_REGS + 1;
	KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, in, size), 0);
	in->h.num_regs = ARRAY_SIZE(regs);
	in->h.header.size += 8;
	in->size += 8;
	KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, in, size + 8), 0);
	for (i = 0; i < size - 8; i += 4)
		KUNIT_EXPECT_LT(test, vfe_params_parse(&t->result, in, i), 0);
	/* Kernel-reported AWB-BG geometry stays fixed while it is enabled. */
	regs[1][0] = 0xbcc;
	size = params_test_iq_build(in, regs, ARRAY_SIZE(regs), PARAMS_TEST_GAMMA_LUTS, 1);
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, in, size), 0);
	vfe170_awbbg = true;
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, in, size), -EPERM);
	regs[1][0] = 0xaac;
	size = params_test_iq_build(in, regs, ARRAY_SIZE(regs), PARAMS_TEST_GAMMA_LUTS, 1);
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, in, size), -EPERM);
	vfe170_awbbg = false;
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, in, size), 0);
	vfe170_3a = true;
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, in, size), -EPERM);
	regs[1][0] = 0xbe8;
	size = params_test_iq_build(in, regs, ARRAY_SIZE(regs), PARAMS_TEST_GAMMA_LUTS, 1);
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, in, size), -EPERM);
	regs[1][0] = 0x6b0;
	size = params_test_iq_build(in, regs, ARRAY_SIZE(regs) - 1, PARAMS_TEST_GAMMA_LUTS, 1);
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, in, size), 0);
	vfe170_3a = false;
}

static void params_test_iq_replay_exclusive(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct params_test_iq *in = kunit_kzalloc(test, sizeof(*in) + 32, GFP_KERNEL);
	const u32 regs[][2] = { { 0x6b0, 0x041e81dd } };
	struct camss_params_wb_gain *wb;
	size_t size;

	KUNIT_ASSERT_NOT_NULL(test, in);
	size = params_test_iq_build(in, regs, 1, 0, 0);
	KUNIT_ASSERT_EQ(test, vfe_params_parse(&t->result, in, size), 0);
	wb = (void *)((u8 *)in + size);
	*wb = t->input.wb;
	in->size += sizeof(*wb);
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, in, size + sizeof(*wb)), -EINVAL);
}

static void params_test_iq_replay_banks(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct vfe_line *line = params_test_line(t);
	struct params_test_iq *in = kunit_kzalloc(test, sizeof(*in), GFP_KERNEL);
	const u32 regs[][2] = { { 0x798, 7 } };
	const u32 regs0[][2] = { { 0x798, 0 } };
	size_t size;

	KUNIT_ASSERT_NOT_NULL(test, in);
	size = params_test_iq_build(in, regs, 1, PARAMS_TEST_GAMMA_LUTS, 1);
	KUNIT_ASSERT_EQ(test, vfe_params_parse(&t->buf.config, in, size), 0);
	/* Startup: the replay's own bank becomes the active one. */
	list_add_tail(&t->buf.list, &line->params.pending);
	line->params.streaming = true;
	KUNIT_ASSERT_EQ(test, vfe_params_take(line, &t->result), 0);
	KUNIT_EXPECT_EQ(test, line->params.active_bank, BIT(VFE_BANK_GAMMA));
	vfe_params_complete(line, 0, 0, 10);
	KUNIT_EXPECT_EQ(test, t->returned, 1);
	/* Live: naming the in-use bank is refused without an upload. */
	vfe170_params_live = true;
	line->output.state = VFE_OUTPUT_ON;
	line->output.pix.sof_sequence = 3;
	list_add_tail(&t->buf.list, &line->params.pending);
	params_upload_work(&line->params.upload_work);
	KUNIT_EXPECT_EQ(test, t->uploads, 0);
	KUNIT_EXPECT_EQ(test, t->returned, 2);
	KUNIT_EXPECT_EQ(test, t->state, VB2_BUF_STATE_ERROR);
	KUNIT_EXPECT_EQ(test, line->params.phase, VFE_PARAMS_IDLE);
	KUNIT_EXPECT_TRUE(test, list_empty(&line->params.pending));
	/* The other bank is accepted, uploaded and becomes active on RUP. */
	size = params_test_iq_build(in, regs0, 1, PARAMS_TEST_GAMMA_LUTS, 0);
	KUNIT_ASSERT_EQ(test, vfe_params_parse(&t->buf.config, in, size), 0);
	list_add_tail(&t->buf.list, &line->params.pending);
	params_upload_work(&line->params.upload_work);
	KUNIT_EXPECT_EQ(test, t->uploads, 1);
	KUNIT_EXPECT_EQ(test, t->uploaded_bank, 0);
	KUNIT_ASSERT_EQ(test, line->params.phase, VFE_PARAMS_READY);
	vfe_params_irq(line, 0, 0, 100, VFE_PARAMS_IRQ_END);
	vfe_params_irq(line, 0, 3, 200, VFE_PARAMS_IRQ_SOF | VFE_PARAMS_IRQ_RUP);
	KUNIT_EXPECT_EQ(test, line->params.active_bank, 0);
	KUNIT_EXPECT_EQ(test, t->returned, 3);
	KUNIT_EXPECT_EQ(test, t->state, VB2_BUF_STATE_DONE);
	KUNIT_EXPECT_EQ(test, line->params.active.iq.reg[0][1], 0u);
}

static void params_test_abf_replay_to_typed_banks(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct vfe_line *line = params_test_line(t);
	struct params_test_iq *in = kunit_kzalloc(test, sizeof(*in), GFP_KERNEL);
	const u32 regs[][2] = { { 0x5e8, 0x06363007 } };
	const u32 masks[] = { VFE_PARAMS_ABF | VFE_PARAMS_WB,
		VFE_PARAMS_WB, VFE_PARAMS_ABF };
	const u8 banks[] = { 0, 0, BIT(VFE_BANK_ABF) };
	unsigned int i;
	size_t size;

	KUNIT_ASSERT_NOT_NULL(test, in);
	size = params_test_iq_build(in, regs, 1, BIT(1), 1);
	KUNIT_ASSERT_EQ(test, vfe_params_parse(&t->buf.config, in, size), 0);
	list_add_tail(&t->buf.list, &line->params.pending);
	line->params.streaming = true;
	KUNIT_ASSERT_EQ(test, vfe_params_take(line, &t->result), 0);
	KUNIT_EXPECT_EQ(test, line->params.active_bank, BIT(VFE_BANK_ABF));
	vfe_params_complete(line, 0, 0, 10);
	vfe170_params_live = true;
	line->output.state = VFE_OUTPUT_ON;
	for (i = 0; i < ARRAY_SIZE(masks); i++) {
		line->output.pix.sof_sequence = 3 + i;
		t->buf.config.mask = masks[i];
		t->buf.config.abf[0] = 5;
		t->buf.config.abf_lut[63] = 511;
		list_add_tail(&t->buf.list, &line->params.pending);
		params_upload_work(&line->params.upload_work);
		KUNIT_ASSERT_EQ(test, line->params.phase, VFE_PARAMS_READY);
		KUNIT_EXPECT_EQ(test, line->params.staged_bank, banks[i]);
		KUNIT_EXPECT_EQ(test, t->uploads, i < 2 ? 1 : 2);
		vfe_params_irq(line, 0, 0, 100 + 200*i, VFE_PARAMS_IRQ_END);
		vfe_params_irq(line, 0, 3+i, 200 + 200*i, VFE_PARAMS_IRQ_SOF | VFE_PARAMS_IRQ_RUP);
		KUNIT_EXPECT_EQ(test, line->params.active_bank, banks[i]);
		KUNIT_EXPECT_EQ(test, line->params.active.abf_lut[63], 511u);
	}
	KUNIT_EXPECT_EQ(test, t->returned, 4);
}

static void params_test_gtm_fields(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct {
		u32 version, size;
		struct camss_params_gtm gtm;
	} *in = kunit_kzalloc(test, sizeof(*in), GFP_KERNEL);
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, in);
	in->version = V4L2_ISP_PARAMS_VERSION_V1;
	in->size = sizeof(in->gtm);
	in->gtm.header.type = CAMSS_PARAMS_GTM_EXPERIMENTAL;
	in->gtm.header.size = sizeof(in->gtm);
	in->gtm.header.flags = V4L2_ISP_PARAMS_FL_BLOCK_ENABLE;
	KUNIT_EXPECT_EQ(test, sizeof(in->gtm), (size_t)520);
	for (i = 0; i < 64; i++) {
		in->gtm.base[i] = i == 63 ? 262143 : i;
		in->gtm.slope[i] = i & 1 ? 33554431 : -33554432;
	}
	KUNIT_ASSERT_EQ(test, vfe_params_parse(&t->result, in, sizeof(*in)), 0);
	KUNIT_EXPECT_EQ(test, t->result.mask, VFE_PARAMS_GTM);
	KUNIT_EXPECT_TRUE(test, t->result.gtm_enabled);
	KUNIT_EXPECT_EQ(test, t->result.gtm[126], 262143u);
	KUNIT_EXPECT_EQ(test, t->result.gtm[1], 0x2000000u);
	KUNIT_EXPECT_EQ(test, t->result.gtm[127], 0x1ffffffu);
	in->gtm.base[63]++;
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, in, sizeof(*in)), -ERANGE);
	in->gtm.base[63]--;
	in->gtm.slope[63]++;
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, in, sizeof(*in)), -ERANGE);
	in->gtm.slope[63]--;
	in->gtm.slope[0]--;
	KUNIT_EXPECT_EQ(test, vfe_params_parse(&t->result, in, sizeof(*in)), -ERANGE);
	in->gtm.slope[0]++;
	in->gtm.header.flags = V4L2_ISP_PARAMS_FL_BLOCK_DISABLE;
	KUNIT_ASSERT_EQ(test, vfe_params_parse(&t->result, in, sizeof(*in)), 0);
	KUNIT_EXPECT_FALSE(test, t->result.gtm_enabled);
}

static void params_test_gtm_replay_to_typed_banks(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct vfe_line *line = params_test_line(t);
	struct params_test_iq *in = kunit_kzalloc(test, sizeof(*in), GFP_KERNEL);
	const u32 regs[][2] = { { 0x794, 1 } };
	const u32 masks[] = { VFE_PARAMS_GTM | VFE_PARAMS_WB,
		VFE_PARAMS_WB, VFE_PARAMS_GTM };
	const u8 banks[] = { 0, 0, BIT(VFE_BANK_GTM) };
	unsigned int i;
	size_t size;

	KUNIT_ASSERT_NOT_NULL(test, in);
	size = params_test_iq_build(in, regs, 1, BIT(4), 1);
	KUNIT_ASSERT_EQ(test, vfe_params_parse(&t->buf.config, in, size), 0);
	list_add_tail(&t->buf.list, &line->params.pending);
	line->params.streaming = true;
	KUNIT_ASSERT_EQ(test, vfe_params_take(line, &t->result), 0);
	KUNIT_EXPECT_EQ(test, line->params.active_bank, BIT(VFE_BANK_GTM));
	vfe_params_complete(line, 0, 0, 10);
	vfe170_params_live = true;
	line->output.state = VFE_OUTPUT_ON;
	for (i = 0; i < ARRAY_SIZE(masks); i++) {
		line->output.pix.sof_sequence = 3 + i;
		t->buf.config.mask = masks[i];
		t->buf.config.gtm[0] = 5;
		t->buf.config.gtm[127] = 511;
		list_add_tail(&t->buf.list, &line->params.pending);
		params_upload_work(&line->params.upload_work);
		KUNIT_ASSERT_EQ(test, line->params.phase, VFE_PARAMS_READY);
		KUNIT_EXPECT_EQ(test, line->params.staged_bank, banks[i]);
		KUNIT_EXPECT_EQ(test, t->uploads, i < 2 ? 1 : 2);
		vfe_params_irq(line, 0, 0, 100 + 200*i, VFE_PARAMS_IRQ_END);
		vfe_params_irq(line, 0, 3+i, 200 + 200*i, VFE_PARAMS_IRQ_SOF | VFE_PARAMS_IRQ_RUP);
		KUNIT_EXPECT_EQ(test, line->params.active_bank, banks[i]);
		KUNIT_EXPECT_EQ(test, line->params.active.gtm[127], 511u);
	}
	KUNIT_EXPECT_EQ(test, t->returned, 4);
}

static void params_test_exit(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct vfe_line *line = params_test_line(t);

	params_cancel(line, false);
	vfe_params_stop_hw(line);
	vb2_queue_release(&line->params.queue);
	mutex_destroy(&line->params.lock);
	vfe170_params_live = false;
	vfe170_awbbg = false;
}

static void params_test_link_validation(struct kunit *test)
{
	struct params_test *t = test->priv;
	struct vfe_line *line = params_test_line(t);
	struct video_device *vdev = &line->params.vdev;
	struct media_pad source = { .entity = &vdev->entity, .index = 0 };
	struct media_pad sink = { .entity = &line->subdev.entity,
		.index = MSM_VFE_PAD_PARAMS };
	struct media_link link = { .source = &source, .sink = &sink };

	vdev->entity.obj_type = MEDIA_ENTITY_TYPE_VIDEO_DEVICE;
	video_set_drvdata(vdev, line);
	KUNIT_EXPECT_EQ(test, params_link_validate(&link), 0);
	sink.index = MSM_VFE_PAD_SINK;
	KUNIT_EXPECT_EQ(test, params_link_validate(&link), -EINVAL);
	sink.index = MSM_VFE_PAD_PARAMS;
	sink.entity = &t->vfe.line[VFE_LINE_RDI0].subdev.entity;
	KUNIT_EXPECT_EQ(test, params_link_validate(&link), -EINVAL);
	sink.entity = &line->subdev.entity;
	source.index = 1;
	KUNIT_EXPECT_EQ(test, params_link_validate(&link), -EINVAL);
}

static struct kunit_case params_tests[] = {
	KUNIT_CASE(params_test_demux_fields_and_merge),
	KUNIT_CASE(params_test_bpc_fields_and_merge),
	KUNIT_CASE(params_test_gtm_fields),
	KUNIT_CASE(params_test_gtm_replay_to_typed_banks),
	KUNIT_CASE(params_test_abf_fields_and_merge),
	KUNIT_CASE(params_test_abf_original_arm_vectors),
	KUNIT_CASE(params_test_abf_replay_to_typed_banks),
	KUNIT_CASE(params_test_link_validation),
	KUNIT_CASE(params_test_linear_fields),
	KUNIT_CASE(params_test_lsc_fields_and_coverage),
	KUNIT_CASE(params_test_independent_lut_banks),
	KUNIT_CASE(params_test_bls_fields),
	KUNIT_CASE(params_test_bls_merge_and_duplicate),
	KUNIT_CASE(params_test_layout_and_channels),
	KUNIT_CASE(params_test_reject_proposal_ids),
	KUNIT_CASE(params_test_bhist_area),
	KUNIT_CASE(params_test_baf_optional),
	KUNIT_CASE(params_test_baf_live),
	KUNIT_CASE(params_test_lengths),
	KUNIT_CASE(params_test_headers),
	KUNIT_CASE(params_test_wb_rejects_offsets_and_overflow),
	KUNIT_CASE(params_test_ccm_signed_fields),
	KUNIT_CASE(params_test_gamma_bounds_and_routing),
	KUNIT_CASE(params_test_disabled_blocks),
	KUNIT_CASE(params_test_first_sof_and_cancel),
	KUNIT_CASE(params_test_stop_before_sof),
	KUNIT_CASE(params_test_live_start_rejected),
	KUNIT_CASE(params_test_stop_joins_completion),
	KUNIT_CASE(params_test_real_queue_allocation),
	KUNIT_CASE(params_test_live_bank_and_ack),
	KUNIT_CASE(params_test_wrong_ack_sequence),
	KUNIT_CASE(params_test_late_commit),
	KUNIT_CASE(params_test_live_fifo_partial),
	KUNIT_CASE(params_test_cancel_ready),
	KUNIT_CASE(params_test_cancel_committed_bank),
	KUNIT_CASE(params_test_missing_ack),
	KUNIT_CASE(params_test_split_ack),
	KUNIT_CASE(params_test_separate_ack),
	KUNIT_CASE(params_test_boundary_race),
	KUNIT_CASE(params_test_timeout),
	KUNIT_CASE(params_test_iq_replay_parse),
	KUNIT_CASE(params_test_iq_replay_exclusive),
	KUNIT_CASE(params_test_iq_replay_banks),
	{}
};

static struct kunit_suite params_suite = {
	.name = "camss-params", .init = params_test_init, .exit = params_test_exit,
	.test_cases = params_tests,
};
kunit_test_suite(params_suite);
