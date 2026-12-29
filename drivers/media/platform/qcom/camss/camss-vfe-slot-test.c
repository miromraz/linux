// SPDX-License-Identifier: GPL-2.0
/*
 * The buffers of an RDI write master against hardware with two address slots:
 * every frame goes to the slot whose turn it is, and every address written goes
 * to the other one in turn.
 */
#include <kunit/test.h>
#include <linux/prandom.h>

#include "camss-vfe.h"

#define SLOT_BUFS 6

struct slot_sim {
	struct vfe_output output;
	struct camss_buffer bufs[SLOT_BUFS];
	bool held[SLOT_BUFS];		/* by user space */
	int written[SLOT_BUFS];		/* the last frame */
	struct camss_buffer *slot[2];
	unsigned int get, put;
};

static void slot_program(struct slot_sim *sim, struct camss_buffer *buf)
{
	sim->slot[sim->put++ % 2] = buf;
}

/*
 * User space has @bufs buffers and queues @first of them to start. Later it
 * keeps each one for @slow frames on average.
 */
static void slot_run(struct kunit *test, struct slot_sim *sim, int bufs,
		     int first, int slow)
{
	struct vfe_output *output = &sim->output;
	struct rnd_state rnd;
	int i, frame, returned = 0;

	prandom_seed_state(&rnd, bufs * 100 + first * 10 + slow);
	memset(sim, 0, sizeof(*sim));
	INIT_LIST_HEAD(&output->pending_bufs);
	for (i = 0; i < bufs; i++) {
		sim->held[i] = i >= first;
		if (!sim->held[i])
			vfe_buf_add_pending(output, &sim->bufs[i]);
	}

	/* as vfe_enable_output_v2() */
	for (i = 0; i < 2; i++) {
		output->buf[i] = vfe_buf_get_pending(output);
		slot_program(sim, output->buf[i]);
	}

	for (frame = 0; frame < 300; frame++) {
		struct camss_buffer *ready, *buf = sim->slot[sim->get++ % 2];

		if (buf) {
			KUNIT_ASSERT_FALSE_MSG(test, sim->held[buf - sim->bufs],
					       "frame %d overwrites a returned buffer", frame);
			sim->written[buf - sim->bufs] = frame;
		}

		ready = vfe_buf_next(output);
		slot_program(sim, output->buf[1]);
		KUNIT_ASSERT_PTR_EQ(test, ready, buf);
		if (ready) {
			KUNIT_ASSERT_EQ(test, sim->written[ready - sim->bufs], frame);
			sim->held[ready - sim->bufs] = true;
			returned++;
		}

		for (i = 0; i < bufs; i++) {
			/* in the end user space wants no more */
			if (!sim->held[i] || prandom_u32_state(&rnd) % slow || frame >= 290)
				continue;
			sim->held[i] = false;
			vfe_buf_add_pending(output, &sim->bufs[i]);
		}
	}

	for (i = 0; i < bufs; i++)
		KUNIT_EXPECT_TRUE_MSG(test, sim->held[i], "buffer %d was not returned", i);
	/* with buffers to spare only the start can lose frames */
	if (slow == 1 && bufs > 2)
		KUNIT_EXPECT_EQ(test, returned, 290 + bufs - max(0, 3 - first));
}

static void slot_test_order(struct kunit *test)
{
	struct slot_sim *sim = kunit_kzalloc(test, sizeof(*sim), GFP_KERNEL);
	int bufs, first, slow;

	KUNIT_ASSERT_NOT_NULL(test, sim);
	for (bufs = 1; bufs <= SLOT_BUFS; bufs++)
		for (first = 1; first <= bufs; first++)
			for (slow = 1; slow <= 9; slow++)
				slot_run(test, sim, bufs, first, slow);
}

static struct kunit_case slot_cases[] = {
	KUNIT_CASE(slot_test_order),
	{}
};

static struct kunit_suite slot_suite = {
	.name = "camss-vfe-slot",
	.test_cases = slot_cases,
};

kunit_test_suite(slot_suite);
