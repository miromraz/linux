// SPDX-License-Identifier: GPL-2.0-only
/* Included by icp-hw-test.c; no test submits a hardware frame. */

#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/completion.h>
#include <linux/dma-map-ops.h>
#include <linux/file.h>
#include <linux/sched/task.h>

static void icp_hw_test_put_buffer(void *data)
{
	dma_buf_put(data);
	flush_delayed_fput();
}

static void icp_hw_test_put_page(void *data)
{
	put_page(data);
}

static struct dma_buf *icp_hw_test_buffer(struct kunit *test)
{
	struct dma_buf *buffer = icp_hw_buffer_alloc(ICP_HW_TEST_IMAGE_BYTES);

	if (IS_ERR(buffer))
		return buffer;
	if (kunit_add_action_or_reset(test, icp_hw_test_put_buffer, buffer))
		return ERR_PTR(-ENOMEM);
	return buffer;
}

static void icp_hw_export_ownership(struct kunit *test)
{
	struct dma_buf *dmabuf = icp_hw_test_buffer(test);
	struct icp_hw_buffer *buffer;
	struct page *page;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dmabuf);
	buffer = dmabuf->priv;
	KUNIT_EXPECT_GE(test, buffer->size - buffer->image_bytes, (size_t)PAGE_SIZE);
	KUNIT_EXPECT_PTR_EQ(test, dmabuf->ops->mmap, NULL);
	KUNIT_EXPECT_PTR_EQ(test, dmabuf->ops->vmap, NULL);
	page = buffer->pages[0];
	get_page(page);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, icp_hw_test_put_page, page), 0);
	get_dma_buf(dmabuf);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, icp_hw_test_put_buffer, dmabuf), 0);
	kunit_release_action(test, icp_hw_test_put_buffer, dmabuf);
	KUNIT_EXPECT_EQ(test, page_ref_count(page), 2);
	kunit_release_action(test, icp_hw_test_put_buffer, dmabuf);
	/* The exporter's final reference released backing RAM, not just its file. */
	KUNIT_EXPECT_EQ(test, page_ref_count(page), 1);
	KUNIT_EXPECT_EQ(test, PTR_ERR(icp_hw_buffer_alloc(0)), -EINVAL);
	KUNIT_EXPECT_EQ(test, PTR_ERR(icp_hw_buffer_alloc(ICP_HW_TEST_IMAGE_BYTES + 1)), -EINVAL);
}

static void icp_hw_export_guards(struct kunit *test)
{
	struct dma_buf *dmabuf = icp_hw_test_buffer(test);
	struct icp_hw_buffer *buffer;
	struct icp_hw_output_evidence evidence;
	u32 expected, actual;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dmabuf);
	buffer = dmabuf->priv;
	KUNIT_ASSERT_EQ(test, icp_hw_fill(dmabuf, true, &expected), 0);
	KUNIT_EXPECT_EQ(test, icp_hw_check(dmabuf, true, expected, &actual, NULL), 0);
	KUNIT_ASSERT_EQ(test, dma_buf_begin_cpu_access(dmabuf, DMA_TO_DEVICE), 0);
	((u8 *)buffer->vaddr)[buffer->image_bytes] ^= 1;
	KUNIT_ASSERT_EQ(test, dma_buf_end_cpu_access(dmabuf, DMA_TO_DEVICE), 0);
	KUNIT_EXPECT_EQ(test, icp_hw_check(dmabuf, true, expected, &actual, NULL), -EOVERFLOW);
	KUNIT_ASSERT_EQ(test, icp_hw_fill(dmabuf, true, &expected), 0);
	KUNIT_ASSERT_EQ(test, dma_buf_begin_cpu_access(dmabuf, DMA_TO_DEVICE), 0);
	((u8 *)buffer->vaddr)[17] ^= 1;
	KUNIT_ASSERT_EQ(test, dma_buf_end_cpu_access(dmabuf, DMA_TO_DEVICE), 0);
	KUNIT_EXPECT_EQ(test, icp_hw_check(dmabuf, true, expected, &actual, NULL), -EILSEQ);
	KUNIT_ASSERT_EQ(test, icp_hw_fill(dmabuf, false, &expected), 0);
	KUNIT_EXPECT_EQ(test, icp_hw_check(dmabuf, false, expected, &actual, &evidence), -ENODATA);
}

static void icp_hw_output_witnesses(struct kunit *test)
{
	static const struct {
		unsigned int offset, bytes, y_unwritten, uv_unwritten;
	} partial[] = {
		{ 0, 128 * 96, 96, 0 },
		{ 128 * 96, 128 * 48, 0, 48 },
		{ 13 * 128, 128, 1, 0 },
		{ 128 * 96 + 7 * 128, 128, 0, 1 },
	};
	struct dma_buf *dmabuf = icp_hw_test_buffer(test);
	struct icp_hw_output_evidence evidence;
	struct icp_hw_buffer *buffer;
	u32 before, actual;
	u8 *pixels;
	unsigned int i;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dmabuf);
	buffer = dmabuf->priv;
	pixels = buffer->vaddr;
	for (i = 0; i < ARRAY_SIZE(partial); i++) {
		KUNIT_ASSERT_EQ(test, icp_hw_fill(dmabuf, true, &before), 0);
		KUNIT_ASSERT_EQ(test, dma_buf_begin_cpu_access(dmabuf, DMA_TO_DEVICE), 0);
		memset(pixels + partial[i].offset, ICP_HW_TEST_GUARD, partial[i].bytes);
		KUNIT_ASSERT_EQ(test, dma_buf_end_cpu_access(dmabuf, DMA_TO_DEVICE), 0);
		KUNIT_EXPECT_EQ(test, icp_hw_check(dmabuf, false, before, &actual, &evidence), -ENODATA);
		KUNIT_EXPECT_TRUE(test, evidence.valid);
		KUNIT_EXPECT_EQ(test, evidence.plane[0].unwritten_rows, partial[i].y_unwritten);
		KUNIT_EXPECT_EQ(test, evidence.plane[1].unwritten_rows, partial[i].uv_unwritten);
	}
	KUNIT_ASSERT_EQ(test, icp_hw_fill(dmabuf, true, &before), 0);
	KUNIT_EXPECT_EQ(test, icp_hw_check(dmabuf, false, before, &actual, &evidence), 0);
	KUNIT_EXPECT_GT(test, evidence.plane[0].changed, 0);
	KUNIT_EXPECT_GT(test, evidence.plane[1].changed, 0);
	KUNIT_EXPECT_EQ(test, evidence.plane[0].absolute_difference, 0);
	KUNIT_EXPECT_EQ(test, evidence.plane[1].absolute_difference, 0);
	KUNIT_EXPECT_GT(test, evidence.plane[1].swapped_difference, 0);

	/* A nonzero difference is measured, not rejected as a failed bit-exact copy. */
	KUNIT_ASSERT_EQ(test, dma_buf_begin_cpu_access(dmabuf, DMA_TO_DEVICE), 0);
	pixels[0] = 0;
	KUNIT_ASSERT_EQ(test, dma_buf_end_cpu_access(dmabuf, DMA_TO_DEVICE), 0);
	KUNIT_EXPECT_EQ(test, icp_hw_check(dmabuf, false, before, &actual, &evidence), 0);
	KUNIT_EXPECT_GT(test, evidence.plane[0].absolute_difference, 0);

	KUNIT_ASSERT_EQ(test, icp_hw_fill(dmabuf, true, &before), 0);
	KUNIT_ASSERT_EQ(test, dma_buf_begin_cpu_access(dmabuf, DMA_TO_DEVICE), 0);
	for (i = 128 * 96; i < ICP_HW_TEST_IMAGE_BYTES; i += 2)
		swap(pixels[i], pixels[i + 1]);
	KUNIT_ASSERT_EQ(test, dma_buf_end_cpu_access(dmabuf, DMA_TO_DEVICE), 0);
	KUNIT_EXPECT_EQ(test, icp_hw_check(dmabuf, false, before, &actual, &evidence), 0);
	KUNIT_EXPECT_GT(test, evidence.plane[1].absolute_difference, 0);
	KUNIT_EXPECT_EQ(test, evidence.plane[1].swapped_difference, 0);
}

struct icp_hw_test_dma {
	unsigned int maps, unmaps, cpu_sync, device_sync;
	int error;
};

static int icp_hw_test_dma_map(struct device *dev, struct scatterlist *sgl, int nents,
			     enum dma_data_direction direction, unsigned long attrs)
{
	struct icp_hw_test_dma *state = dev_get_drvdata(dev);
	struct scatterlist *sg;
	unsigned int i, size = 0;

	if (state->error)
		return state->error;
	for_each_sg(sgl, sg, nents, i)
		size += sg->length;
	sg_dma_address(sgl) = 0x20000000;
	sg_dma_len(sgl) = size;
	state->maps++;
	return 1;
}

static void icp_hw_test_dma_unmap(struct device *dev, struct scatterlist *sg, int nents,
				 enum dma_data_direction direction, unsigned long attrs)
{
	struct icp_hw_test_dma *state = dev_get_drvdata(dev);

	state->unmaps++;
}

static void icp_hw_test_dma_cpu(struct device *dev, struct scatterlist *sg, int nents,
			      enum dma_data_direction direction)
{
	struct icp_hw_test_dma *state = dev_get_drvdata(dev);

	state->cpu_sync++;
}

static void icp_hw_test_dma_device(struct device *dev, struct scatterlist *sg, int nents,
				 enum dma_data_direction direction)
{
	struct icp_hw_test_dma *state = dev_get_drvdata(dev);

	state->device_sync++;
}

static const struct dma_map_ops icp_hw_test_dma_ops = {
	.map_sg = icp_hw_test_dma_map,
	.unmap_sg = icp_hw_test_dma_unmap,
	.sync_sg_for_cpu = icp_hw_test_dma_cpu,
	.sync_sg_for_device = icp_hw_test_dma_device,
};

static void icp_hw_test_detach_buffer(void *data)
{
	struct dma_buf_attachment *attachment = data;

	dma_buf_detach(attachment->dmabuf, attachment);
}

struct icp_hw_test_mapping {
	struct dma_buf_attachment *attachment;
	struct sg_table *table;
};

static void icp_hw_test_unmap_buffer(void *data)
{
	struct icp_hw_test_mapping *mapping = data;

	dma_buf_unmap_attachment_unlocked(mapping->attachment, mapping->table, DMA_TO_DEVICE);
}

static void icp_hw_export_mapping(struct kunit *test)
{
	struct icp_hw_test_dma *state = kunit_kzalloc(test, sizeof(*state), GFP_KERNEL);
	struct icp_hw_test_mapping *mapping;
	struct dma_buf_attachment *attachment;
	struct device *dev;
	struct dma_buf *buffer;
	struct sg_table *table;

	KUNIT_ASSERT_NOT_NULL(test, state);
	dev = kunit_device_register(test, "icp-hw-export");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	dev->coherent_dma_mask = DMA_BIT_MASK(32);
	dev->dma_mask = &dev->coherent_dma_mask;
	dev_set_drvdata(dev, state);
	set_dma_ops(dev, &icp_hw_test_dma_ops);
	if (get_dma_ops(dev) != &icp_hw_test_dma_ops) {
		kunit_skip(test, "requires overridable DMA operations");
		return;
	}
	buffer = icp_hw_test_buffer(test);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, buffer);
	attachment = dma_buf_attach(buffer, dev);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, attachment);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, icp_hw_test_detach_buffer, attachment), 0);
	KUNIT_ASSERT_EQ(test, dma_buf_begin_cpu_access(buffer, DMA_TO_DEVICE), 0);
	table = dma_buf_map_attachment_unlocked(attachment, DMA_TO_DEVICE);
	KUNIT_EXPECT_EQ(test, PTR_ERR(table), -EBUSY);
	KUNIT_EXPECT_EQ(test, state->maps, 0);
	KUNIT_ASSERT_EQ(test, dma_buf_end_cpu_access(buffer, DMA_TO_DEVICE), 0);
	state->error = -ENOMEM;
	table = dma_buf_map_attachment_unlocked(attachment, DMA_TO_DEVICE);
	KUNIT_EXPECT_EQ(test, PTR_ERR(table), -ENOMEM);
	state->error = 0;
	mapping = kunit_kzalloc(test, sizeof(*mapping), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, mapping);
	mapping->attachment = attachment;
	mapping->table = dma_buf_map_attachment_unlocked(attachment, DMA_TO_DEVICE);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, mapping->table);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, icp_hw_test_unmap_buffer, mapping), 0);
	KUNIT_EXPECT_EQ(test, state->maps, 1);
	KUNIT_ASSERT_EQ(test, dma_buf_begin_cpu_access(buffer, DMA_FROM_DEVICE), 0);
	KUNIT_EXPECT_EQ(test, state->cpu_sync, 1);
	KUNIT_ASSERT_EQ(test, dma_buf_end_cpu_access(buffer, DMA_FROM_DEVICE), 0);
	KUNIT_EXPECT_EQ(test, state->device_sync, 1);
	kunit_release_action(test, icp_hw_test_unmap_buffer, mapping);
	KUNIT_EXPECT_EQ(test, state->unmaps, 1);
}

static void icp_hw_completion_ownership(struct kunit *test)
{
	static const struct {
		struct icp_ipe_process_status status;
		int error, destroy_error;
		bool retain, inspect;
	} cases[] = {
		{ { true, false, false }, 0, 0, false, true },
		{ { false, false, false }, -ENOMEM, 0, false, false },
		{ { false, true, false }, -EIO, 0, false, false },
		{ { true, true, false }, -EIO, 0, false, false },
		{ { true, true, false }, -EIO, -EIO, true, false },
		{ { false, true, true }, -ETIMEDOUT, -EIO, true, false },
		/* Destroy success must never authorize reuse after uncertain DMA. */
		{ { false, true, true }, -ETIMEDOUT, 0, true, false },
		/* A contradictory zero-error response is not completion proof. */
		{ { false, false, false }, 0, 0, true, false },
		{ { true, true, false }, 0, 0, true, false },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		KUNIT_EXPECT_EQ(test, icp_hw_must_retain(&cases[i].status, cases[i].error,
						      cases[i].destroy_error), cases[i].retain);
		KUNIT_EXPECT_EQ(test, icp_hw_can_inspect(&cases[i].status, cases[i].error), cases[i].inspect);
	}
}

struct icp_hw_test_race {
	struct icp_hw_test owner;
	struct completion entered, done;
	bool retained;
};

static int icp_hw_race_create(struct device *provider, const atomic_t *cancelled,
			      struct icp_ipe_session **session)
{
	struct icp_hw_test_race *race = provider->platform_data;

	complete(&race->entered);
	/* Use the real device-locked provider admission path, not a mock. */
	return icp_hw_test_session_create(provider, cancelled, session);
}

static int icp_hw_race_thread(void *data)
{
	struct icp_hw_test_race *race = data;

	race->retained = icp_hw_test_run(&race->owner);
	complete(&race->done);
	return 0;
}

static void icp_hw_test_stop_thread(void *data)
{
	struct task_struct *task = data;

	kthread_stop(task);
	put_task_struct(task);
}

static void icp_hw_remove_while_waiting(struct kunit *test)
{
	static const struct icp_hw_test_ops ops = {
		.create = icp_hw_race_create,
	};
	struct icp_hw_test_race *race;
	struct task_struct *task;
	struct device *dev;
	unsigned long entered;
	unsigned int cancel;

	for (cancel = 0; cancel <= 1; cancel++) {
		race = kunit_kzalloc(test, sizeof(*race), GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, race);
		dev = kunit_device_register(test, cancel ? "icp-hw-cancel" : "icp-hw-remove");
		KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
		dev->platform_data = race;
		race->owner.provider = dev;
		race->owner.ops = &ops;
		atomic_set(&race->owner.cancelled, 0);
		init_completion(&race->entered);
		init_completion(&race->done);
		device_lock(dev);
		task = kthread_create(icp_hw_race_thread, race, "icp-hw-race");
		if (IS_ERR(task)) {
			device_unlock(dev);
			KUNIT_FAIL(test, "could not create race worker");
			return;
		}
		get_task_struct(task);
		wake_up_process(task);
		entered = wait_for_completion_timeout(&race->entered, msecs_to_jiffies(1000));
		/* Model removal winning the lock. No drvdata/resources may survive. */
		dev_set_drvdata(dev, NULL);
		atomic_set(&race->owner.cancelled, cancel);
		device_unlock(dev);
		KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, icp_hw_test_stop_thread, task), 0);
		KUNIT_ASSERT_NE(test, entered, 0);
		KUNIT_ASSERT_NE(test, wait_for_completion_timeout(&race->done,
							msecs_to_jiffies(1000)), 0);
		KUNIT_EXPECT_EQ(test, race->owner.error, cancel ? -ECANCELED : -ENODEV);
		KUNIT_EXPECT_FALSE(test, race->retained);
		KUNIT_EXPECT_PTR_EQ(test, race->owner.image[0], NULL);
		KUNIT_EXPECT_PTR_EQ(test, race->owner.image[1], NULL);
		kunit_release_action(test, icp_hw_test_stop_thread, task);
	}
}

static struct kunit_case icp_hw_test_cases[] = {
	KUNIT_CASE(icp_hw_export_ownership),
	KUNIT_CASE(icp_hw_export_guards),
	KUNIT_CASE(icp_hw_output_witnesses),
	KUNIT_CASE(icp_hw_export_mapping),
	KUNIT_CASE(icp_hw_completion_ownership),
	KUNIT_CASE(icp_hw_remove_while_waiting),
	{}
};

static struct kunit_suite icp_hw_test_suite = {
	.name = "qcom-icp-hw-client",
	.test_cases = icp_hw_test_cases,
};
kunit_test_suite(icp_hw_test_suite);
