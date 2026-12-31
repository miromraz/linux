// SPDX-License-Identifier: GPL-2.0-only
/* Included by icp-ipe-job.c: owned ranges and real dma-buf API lifetimes. */

#include <kunit/device.h>
#include <kunit/test.h>
#include <linux/file.h>
#include <linux/dma-map-ops.h>
#include <linux/sizes.h>
#include <linux/unaligned.h>

struct icp_ipe_job_test_export {
	struct dma_buf *caller;
	u32 iova;
	u32 length;
	unsigned int nents;
	int attach_error;
	int map_error;
	unsigned int attached;
	unsigned int detached;
	unsigned int mapped;
	unsigned int unmapped;
	unsigned int released;
	enum dma_data_direction direction;
};

static int icp_ipe_job_test_attach(struct dma_buf *dmabuf,
				   struct dma_buf_attachment *attachment)
{
	struct icp_ipe_job_test_export *state = dmabuf->priv;

	if (state->attach_error)
		return state->attach_error;
	state->attached++;
	return 0;
}

static void icp_ipe_job_test_detach(struct dma_buf *dmabuf,
				    struct dma_buf_attachment *attachment)
{
	struct icp_ipe_job_test_export *state = dmabuf->priv;

	state->detached++;
}

static struct sg_table *icp_ipe_job_test_map(struct dma_buf_attachment *attachment,
					    enum dma_data_direction direction)
{
	struct icp_ipe_job_test_export *state = attachment->dmabuf->priv;
	struct scatterlist *sg;
	struct sg_table *sgt;
	unsigned int i;
	int ret;

	if (state->map_error)
		return ERR_PTR(state->map_error);
	sgt = kzalloc(sizeof(*sgt), GFP_KERNEL);
	if (!sgt)
		return ERR_PTR(-ENOMEM);
	ret = sg_alloc_table(sgt, state->nents, GFP_KERNEL);
	if (ret) {
		kfree(sgt);
		return ERR_PTR(ret);
	}
	/* Fake DMA addresses only: no backing pages, CPU image map, or DMA exists. */
	for_each_sg(sgt->sgl, sg, state->nents, i) {
		sg_dma_address(sg) = state->iova + i * state->length;
		sg_dma_len(sg) = state->length;
	}
	state->mapped++;
	state->direction = direction;
	return sgt;
}

static void icp_ipe_job_test_unmap(struct dma_buf_attachment *attachment,
				   struct sg_table *sgt,
				   enum dma_data_direction direction)
{
	struct icp_ipe_job_test_export *state = attachment->dmabuf->priv;

	state->unmapped++;
	sg_free_table(sgt);
	kfree(sgt);
}

static void icp_ipe_job_test_export_release(struct dma_buf *dmabuf)
{
	struct icp_ipe_job_test_export *state = dmabuf->priv;

	state->released++;
}

static const struct dma_buf_ops icp_ipe_job_test_export_ops = {
	.attach = icp_ipe_job_test_attach,
	.detach = icp_ipe_job_test_detach,
	.map_dma_buf = icp_ipe_job_test_map,
	.unmap_dma_buf = icp_ipe_job_test_unmap,
	.release = icp_ipe_job_test_export_release,
};

static void icp_ipe_job_test_drop_caller(void *data)
{
	struct icp_ipe_job_test_export *state = data;

	if (state->caller) {
		dma_buf_put(state->caller);
		state->caller = NULL;
	}
	/* Keep the KUnit-owned exporter state alive through deferred file release. */
	flush_delayed_fput();
}

static struct icp_ipe_job_test_export *icp_ipe_job_test_export_size(struct kunit *test,
								    size_t size)
{
	DEFINE_DMA_BUF_EXPORT_INFO(info);
	struct icp_ipe_job_test_export *state;

	state = kunit_kzalloc(test, sizeof(*state), GFP_KERNEL);
	if (!state)
		return NULL;
	state->iova = ICP_IPE_IMAGE_IOVA;
	state->length = size;
	state->nents = 1;
	info.ops = &icp_ipe_job_test_export_ops;
	info.size = state->length;
	info.flags = O_RDWR;
	info.priv = state;
	state->caller = dma_buf_export(&info);
	if (IS_ERR(state->caller))
		return NULL;
	if (kunit_add_action_or_reset(test, icp_ipe_job_test_drop_caller, state))
		return NULL;
	return state;
}

static struct icp_ipe_job_test_export *icp_ipe_job_test_export(struct kunit *test)
{
	return icp_ipe_job_test_export_size(test, 4 * PAGE_SIZE);
}

static void icp_ipe_job_test_put_job(void *data)
{
	icp_ipe_job_release(data);
	flush_delayed_fput();
}

static struct icp_ipe_job *icp_ipe_job_test_job(struct kunit *test, struct device *dev)
{
	struct icp_ipe_job *job;

	job = kzalloc(sizeof(*job), GFP_KERNEL);
	if (!job)
		return NULL;
	job->dma_dev = get_device(dev);
	if (kunit_add_action_or_reset(test, icp_ipe_job_test_put_job, job))
		return NULL;
	return job;
}

static void icp_ipe_job_test_layout(struct kunit *test)
{
	static const struct icp_ipe_config configs[] = {
		{ 128, 96, 128 }, { 1920, 1080, 1920 }, { 2016, 1136, 2016 },
		{ 2016, 1512, 2048 }, { 3264, 2448, 3264 }, { 4032, 3024, 4032 },
		{ 1280, 960, 1280 }, { 1440, 1080, 1440 }, { 4624, 3468, 4640 },
	};
	struct icp_ipe_requirements requirements = {};
	struct icp_ipe_job_sizes sizes;
	unsigned int i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(configs); i++) {
		ret = icp_ipe_job_layout(&configs[i], &requirements, NULL, &sizes);
		KUNIT_ASSERT_EQ(test, ret, 0);
		KUNIT_EXPECT_EQ(test, sizes.image,
			(size_t)configs[i].stride * configs[i].height * 3 / 2);
		KUNIT_EXPECT_EQ(test, sizes.work[ICP_IPE_JOB_PACKAGE],
				PAGE_ALIGN(sizeof(struct icp_ipe_frame_package)));
		KUNIT_EXPECT_EQ(test, sizes.work[ICP_IPE_JOB_IQ], PAGE_ALIGN(2584));
		KUNIT_EXPECT_EQ(test, sizes.work[ICP_IPE_JOB_SCRATCH], 0);
		KUNIT_EXPECT_GT(test, sizes.work[ICP_IPE_JOB_CDM], 0);
	}
	requirements.scratch_bytes = ICP_IPE_JOB_WORK_LIMIT;
	KUNIT_EXPECT_EQ(test, icp_ipe_job_layout(&configs[0], &requirements, NULL, &sizes), -E2BIG);
	requirements.scratch_bytes = U32_MAX;
	ret = icp_ipe_job_layout(&configs[0], &requirements, NULL, &sizes);
	KUNIT_EXPECT_EQ(test, ret, -ERANGE);
	KUNIT_EXPECT_EQ(test, icp_ipe_job_page_size(SIZE_MAX, &sizes.image), -EOVERFLOW);
}

static void icp_ipe_job_test_regions(struct kunit *test)
{
	struct icp_ipe_job *job = kunit_kzalloc(test, sizeof(*job), GFP_KERNEL);
	u64 end = (u64)ICP_IPE_IMAGE_IOVA + ICP_IPE_IMAGE_SIZE;

	KUNIT_ASSERT_NOT_NULL(test, job);
	KUNIT_EXPECT_EQ(test, icp_ipe_job_range(ICP_IPE_IMAGE_IOVA - PAGE_SIZE, PAGE_SIZE), -ERANGE);
	KUNIT_EXPECT_EQ(test, icp_ipe_job_range(end - PAGE_SIZE, PAGE_SIZE), 0);
	KUNIT_EXPECT_EQ(test, icp_ipe_job_range(end - PAGE_SIZE, 2 * PAGE_SIZE), -ERANGE);
	KUNIT_EXPECT_EQ(test, icp_ipe_job_range(ICP_IPE_IMAGE_IOVA + 1, PAGE_SIZE), -ERANGE);
	KUNIT_EXPECT_EQ(test, icp_ipe_job_range(ICP_IPE_IMAGE_IOVA, PAGE_SIZE - 1), -ERANGE);
	KUNIT_EXPECT_EQ(test, icp_ipe_job_range(U64_MAX - PAGE_SIZE + 1, PAGE_SIZE), -ERANGE);
	KUNIT_ASSERT_EQ(test, icp_ipe_job_add_region(job, ICP_IPE_IMAGE_IOVA, 2 * PAGE_SIZE), 0);
	KUNIT_EXPECT_EQ(test, icp_ipe_job_add_region(job, ICP_IPE_IMAGE_IOVA + PAGE_SIZE,
						     PAGE_SIZE), -EINVAL);
	KUNIT_EXPECT_EQ(test, job->num_regions, 1);
	KUNIT_EXPECT_EQ(test, icp_ipe_job_add_region(job, ICP_IPE_IMAGE_IOVA + 2 * PAGE_SIZE,
						     PAGE_SIZE), 0);
}

static void icp_ipe_job_test_result_ranges(struct kunit *test)
{
	struct icp_ipe_job *job = kunit_kzalloc(test, sizeof(*job), GFP_KERNEL);
	struct icp_hfi_frame_result result = {};
	u32 start = ICP_IPE_IMAGE_IOVA;

	KUNIT_ASSERT_NOT_NULL(test, job);
	job->buffers.scratch.iova = start;
	job->buffers.scratch.size = PAGE_SIZE;
	job->buffers.cdm.iova = start + 2 * PAGE_SIZE;
	job->buffers.cdm.size = PAGE_SIZE;
	job->buffers.output[0].iova = start + 4 * PAGE_SIZE;
	job->buffers.output[0].size = PAGE_SIZE;
	KUNIT_EXPECT_EQ(test, icp_ipe_job_result_validate(job, &result), 0);
	result.pdi_offset = 1;
	KUNIT_EXPECT_EQ(test, icp_ipe_job_result_validate(job, &result), -ERANGE);
	result.scratch_address = start;
	result.tfi_offset = PAGE_SIZE - 1;
	KUNIT_EXPECT_EQ(test, icp_ipe_job_result_validate(job, &result), 0);
	result.tfi_offset = PAGE_SIZE;
	KUNIT_EXPECT_EQ(test, icp_ipe_job_result_validate(job, &result), -ERANGE);
	result.tfi_offset = U32_MAX;
	KUNIT_EXPECT_EQ(test, icp_ipe_job_result_validate(job, &result), -ERANGE);
	result.tfi_offset = 0;
	result.hang_dump_address = job->buffers.cdm.iova;
	result.hang_dump_size = PAGE_SIZE;
	KUNIT_EXPECT_EQ(test, icp_ipe_job_result_validate(job, &result), 0);
	result.hang_dump_size++;
	KUNIT_EXPECT_EQ(test, icp_ipe_job_result_validate(job, &result), -ERANGE);
	result.hang_dump_size = PAGE_SIZE;
	result.hang_dump_address = job->buffers.output[0].iova;
	KUNIT_EXPECT_EQ(test, icp_ipe_job_result_validate(job, &result), -ERANGE);
	result.hang_dump_size = 0;
	KUNIT_EXPECT_EQ(test, icp_ipe_job_result_validate(job, &result), -ERANGE);
}

static void icp_ipe_job_test_import_lifetime(struct kunit *test)
{
	struct icp_ipe_job_test_export *state = icp_ipe_job_test_export(test);
	struct device *dev = kunit_device_register(test, "icp-ipe-job");
	struct icp_ipe_job *job;

	KUNIT_ASSERT_NOT_NULL(test, state);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	job = icp_ipe_job_test_job(test, dev);
	KUNIT_ASSERT_NOT_NULL(test, job);
	KUNIT_ASSERT_EQ(test, icp_ipe_job_import_map(dev, state->caller, DMA_TO_DEVICE,
		PAGE_SIZE, jiffies + HZ, &job->image[0]), 0);
	KUNIT_EXPECT_EQ(test, job->image[0].iova, ICP_IPE_IMAGE_IOVA);
	KUNIT_EXPECT_EQ(test, state->direction, DMA_TO_DEVICE);
	icp_ipe_job_test_drop_caller(state);
	KUNIT_EXPECT_EQ(test, state->released, 0);
	KUNIT_EXPECT_EQ(test, state->unmapped, 0);
	KUNIT_EXPECT_EQ(test, state->detached, 0);
	/* Only safe owner release can end the still-pinned import lifetime. */
	kunit_release_action(test, icp_ipe_job_test_put_job, job);
	KUNIT_EXPECT_EQ(test, state->unmapped, 1);
	KUNIT_EXPECT_EQ(test, state->detached, 1);
	KUNIT_EXPECT_EQ(test, state->released, 1);
}

static void icp_ipe_job_test_import_failures(struct kunit *test)
{
	struct icp_ipe_job_test_export *state = icp_ipe_job_test_export(test);
	struct device *dev = kunit_device_register(test, "icp-ipe-job-errors");
	struct icp_ipe_job_import image = {};
	unsigned int i;
	int ret;

	KUNIT_ASSERT_NOT_NULL(test, state);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	for (i = 0; i < 5; i++) {
		state->nents = i == 0 ? 2 : 1;
		state->length = i == 1 ? PAGE_SIZE : 4 * PAGE_SIZE;
		state->attach_error = i == 2 ? -EBUSY : 0;
		state->map_error = i == 3 ? -EIO : 0;
		ret = icp_ipe_job_import_map(dev, state->caller, DMA_FROM_DEVICE,
			PAGE_SIZE, i == 4 ? jiffies : jiffies + HZ, &image);
		KUNIT_EXPECT_EQ(test, ret, i < 2 ? -EINVAL : i == 2 ? -EBUSY :
				i == 3 ? -EIO : -ETIMEDOUT);
		icp_ipe_job_import_put(&image);
	}
	KUNIT_EXPECT_EQ(test, state->mapped, state->unmapped);
	KUNIT_EXPECT_EQ(test, state->attached, state->detached);
	KUNIT_EXPECT_EQ(test, state->released, 0);
}

static void icp_ipe_job_test_cache_release(void *data)
{
	icp_ipe_import_cache_release(data);
	flush_delayed_fput();
}

/* Kept imports: one attach/map per (dma_buf, direction), LRU eviction, release. */
static void icp_ipe_job_test_import_cache(struct kunit *test)
{
	struct icp_ipe_job_test_export *state[ICP_IPE_IMPORT_CACHE_SIZE + 1];
	struct device *dev = kunit_device_register(test, "icp-ipe-job-cache");
	struct icp_ipe_import_cache *cache;
	struct icp_ipe_job_import image = {};
	unsigned int i;

	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	cache = kunit_kzalloc(test, sizeof(*cache), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, cache);
	for (i = 0; i < ARRAY_SIZE(state); i++) {
		state[i] = icp_ipe_job_test_export(test);
		KUNIT_ASSERT_NOT_NULL(test, state[i]);
		state[i]->iova += i * SZ_1M;
	}
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, icp_ipe_job_test_cache_release,
							cache), 0);
	/* Frames 1..3 reuse one import; the borrowed image owns nothing. */
	for (i = 0; i < 3; i++) {
		KUNIT_ASSERT_EQ(test, icp_ipe_job_import_cached(dev, cache, state[0]->caller,
			DMA_TO_DEVICE, PAGE_SIZE, jiffies + HZ, &image), 0);
		KUNIT_EXPECT_EQ(test, image.iova, ICP_IPE_IMAGE_IOVA);
		KUNIT_EXPECT_PTR_EQ(test, image.dmabuf, NULL);
		KUNIT_EXPECT_PTR_EQ(test, image.sgt, NULL);
		icp_ipe_job_import_put(&image);
	}
	KUNIT_EXPECT_EQ(test, state[0]->attached, 1);
	KUNIT_EXPECT_EQ(test, state[0]->mapped, 1);
	KUNIT_EXPECT_EQ(test, state[0]->unmapped, 0);
	KUNIT_EXPECT_EQ(test, icp_ipe_job_import_cached(dev, cache, state[0]->caller,
		DMA_TO_DEVICE, 8 * PAGE_SIZE, jiffies + HZ, &image), -ENOSPC);
	/* The other direction is a separate attachment. */
	KUNIT_ASSERT_EQ(test, icp_ipe_job_import_cached(dev, cache, state[0]->caller,
		DMA_FROM_DEVICE, PAGE_SIZE, jiffies + HZ, &image), 0);
	KUNIT_EXPECT_EQ(test, state[0]->attached, 2);
	/* The cache holds its own reference: dropping the caller's frees nothing. */
	icp_ipe_job_test_drop_caller(state[0]);
	KUNIT_EXPECT_EQ(test, state[0]->released, 0);
	/* Filling the cache evicts the least recently used entry first. */
	for (i = 1; i < ICP_IPE_IMPORT_CACHE_SIZE - 1; i++)
		KUNIT_ASSERT_EQ(test, icp_ipe_job_import_cached(dev, cache, state[i]->caller,
			DMA_TO_DEVICE, PAGE_SIZE, jiffies + HZ, &image), 0);
	KUNIT_EXPECT_EQ(test, state[0]->unmapped, 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_job_import_cached(dev, cache,
		state[ICP_IPE_IMPORT_CACHE_SIZE - 1]->caller, DMA_TO_DEVICE, PAGE_SIZE,
		jiffies + HZ, &image), 0);
	KUNIT_EXPECT_EQ(test, state[0]->unmapped, 1);
	KUNIT_EXPECT_EQ(test, state[0]->detached, 1);
	KUNIT_EXPECT_EQ(test, state[0]->released, 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_job_import_cached(dev, cache,
		state[ICP_IPE_IMPORT_CACHE_SIZE]->caller, DMA_TO_DEVICE, PAGE_SIZE,
		jiffies + HZ, &image), 0);
	flush_delayed_fput();
	KUNIT_EXPECT_EQ(test, state[0]->unmapped, 2);
	KUNIT_EXPECT_EQ(test, state[0]->released, 1);
	KUNIT_EXPECT_EQ(test, state[1]->unmapped, 0);
	/* A failed import leaves its slot empty, not a half-mapped entry. */
	state[1]->map_error = -EIO;
	KUNIT_EXPECT_EQ(test, icp_ipe_job_import_cached(dev, cache, state[1]->caller,
		DMA_FROM_DEVICE, PAGE_SIZE, jiffies + HZ, &image), -EIO);
	KUNIT_EXPECT_EQ(test, state[1]->attached, state[1]->detached);
	KUNIT_EXPECT_EQ(test, state[1]->mapped, state[1]->unmapped);
	/* Stream stop: everything left is unmapped, detached and put. */
	kunit_release_action(test, icp_ipe_job_test_cache_release, cache);
	for (i = 1; i < ARRAY_SIZE(state); i++) {
		KUNIT_EXPECT_EQ(test, state[i]->mapped, state[i]->unmapped);
		KUNIT_EXPECT_EQ(test, state[i]->attached, state[i]->detached);
	}
	KUNIT_EXPECT_PTR_EQ(test, cache->entry[0].dmabuf, NULL);
}

struct icp_ipe_job_test_fence {
	struct dma_fence fence;
	spinlock_t lock;
};

static const char *icp_ipe_job_test_fence_name(struct dma_fence *fence)
{
	return "icp-ipe-job-test";
}

static void icp_ipe_job_test_fence_release(struct dma_fence *fence)
{
	kfree(container_of(fence, struct icp_ipe_job_test_fence, fence));
}

static const struct dma_fence_ops icp_ipe_job_test_fence_ops = {
	.get_driver_name = icp_ipe_job_test_fence_name,
	.get_timeline_name = icp_ipe_job_test_fence_name,
	.release = icp_ipe_job_test_fence_release,
};

static void icp_ipe_job_test_fence_put(void *data)
{
	dma_fence_put(data);
}

static void icp_ipe_job_test_producer_fences(struct kunit *test)
{
	struct icp_ipe_job_test_export *state = icp_ipe_job_test_export(test);
	struct device *dev = kunit_device_register(test, "icp-ipe-job-fences");
	struct icp_ipe_job_import image = {};
	struct icp_ipe_job_test_fence *fence;
	int ret;

	KUNIT_ASSERT_NOT_NULL(test, state);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	fence = kzalloc(sizeof(*fence), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, fence);
	spin_lock_init(&fence->lock);
	dma_fence_init(&fence->fence, &icp_ipe_job_test_fence_ops, &fence->lock,
		       dma_fence_context_alloc(1), 1);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, icp_ipe_job_test_fence_put,
		&fence->fence), 0);
	KUNIT_ASSERT_EQ(test, dma_resv_lock(state->caller->resv, NULL), 0);
	ret = dma_resv_reserve_fences(state->caller->resv, 1);
	if (!ret)
		dma_resv_add_fence(state->caller->resv, &fence->fence, DMA_RESV_USAGE_READ);
	dma_resv_unlock(state->caller->resv);
	KUNIT_ASSERT_EQ(test, ret, 0);
	/* An input read can coexist with an older reader. */
	ret = icp_ipe_job_import_map(dev, state->caller, DMA_TO_DEVICE,
		PAGE_SIZE, jiffies + HZ, &image);
	KUNIT_EXPECT_EQ(test, ret, 0);
	icp_ipe_job_import_put(&image);
	/* An output write must wait for that reader and cannot map on timeout. */
	ret = icp_ipe_job_import_map(dev, state->caller, DMA_FROM_DEVICE,
		PAGE_SIZE, jiffies + max_t(unsigned long, 1, msecs_to_jiffies(10)), &image);
	KUNIT_EXPECT_EQ(test, ret, -ETIMEDOUT);
	icp_ipe_job_import_put(&image);
	KUNIT_EXPECT_EQ(test, state->mapped, 1);
	KUNIT_EXPECT_EQ(test, state->unmapped, 1);
	dma_fence_signal(&fence->fence);
}

struct icp_ipe_ccm_dma_test {
	dma_addr_t next;
	unsigned int calls, allocations, frees, fail_call;
};

static void *icp_ipe_ccm_test_alloc(struct device *dev, size_t size,
				    dma_addr_t *dma, gfp_t gfp, unsigned long attrs)
{
	struct icp_ipe_ccm_dma_test *state = dev_get_drvdata(dev);
	void *cpu;

	if (++state->calls == state->fail_call)
		return NULL;
	cpu = alloc_pages_exact(size, gfp | __GFP_ZERO);
	if (!cpu)
		return NULL;
	*dma = state->next;
	state->next += size;
	state->allocations++;
	return cpu;
}

static void icp_ipe_ccm_test_free(struct device *dev, size_t size, void *cpu,
				  dma_addr_t dma, unsigned long attrs)
{
	struct icp_ipe_ccm_dma_test *state = dev_get_drvdata(dev);

	state->frees++;
	free_pages_exact(cpu, size);
}

static const struct dma_map_ops icp_ipe_ccm_test_dma_ops = {
	.alloc = icp_ipe_ccm_test_alloc,
	.free = icp_ipe_ccm_test_free,
};

static void icp_ipe_job_ccm_ownership(struct kunit *test)
{
	const struct icp_ipe_config config = { 128, 96, 128 };
	const struct icp_ipe_requirements requirements = { PAGE_SIZE, PAGE_SIZE };
	static struct icp_ipe_iq ccm = {
		.ccm_enable = true,
		.ccm.coefficient = { { 128 }, { 0, 128 }, { 0, 0, 128 } },
	};
	struct icp_ipe_ccm_dma_test state = { .next = ICP_IPE_IMAGE_IOVA + SZ_16M };
	struct icp_ipe_job_test_export *input = icp_ipe_job_test_export_size(test, 8 * PAGE_SIZE);
	struct icp_ipe_job_test_export *output = icp_ipe_job_test_export_size(test, 8 * PAGE_SIZE);
	struct device *dev = kunit_device_register(test, "ipe-ccm-dma");
	struct icp_ipe_job *job;
	struct icp_hfi_frame_result result = {};
	unsigned int i;
	int ret;

	KUNIT_ASSERT_NOT_NULL(test, input);
	KUNIT_ASSERT_NOT_NULL(test, output);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	output->iova += SZ_1M;
	dev->coherent_dma_mask = DMA_BIT_MASK(32);
	dev->dma_mask = &dev->coherent_dma_mask;
	dev_set_drvdata(dev, &state);
	set_dma_ops(dev, &icp_ipe_ccm_test_dma_ops);
	if (get_dma_ops(dev) != &icp_ipe_ccm_test_dma_ops) {
		kunit_skip(test, "fake coherent operations require ARCH_HAS_DMA_OPS");
		return;
	}
	/* A failed sixth allocation cannot leak the five earlier work regions. */
	state.fail_call = 6;
	job = NULL;
	ret = icp_ipe_job_prepare(dev, &config, &requirements, &ccm,
				  input->caller, output->caller, 1, 0, &job);
	KUNIT_EXPECT_EQ(test, ret, -ENOMEM);
	KUNIT_EXPECT_PTR_EQ(test, job, NULL);
	KUNIT_EXPECT_EQ(test, state.allocations, 5);
	KUNIT_EXPECT_EQ(test, state.frees, 5);
	KUNIT_EXPECT_EQ(test, input->mapped, input->unmapped);
	KUNIT_EXPECT_EQ(test, output->mapped, output->unmapped);

	state.fail_call = 0;
	KUNIT_ASSERT_EQ(test, icp_ipe_job_prepare(dev, &config, &requirements, &ccm,
						  input->caller, output->caller, 2, 0, &job), 0);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, icp_ipe_job_test_put_job, job), 0);
	KUNIT_EXPECT_EQ(test, job->num_regions, 8);
	KUNIT_EXPECT_EQ(test, job->buffers.iq_program.size,
			PAGE_ALIGN(sizeof(struct icp_ipe_iq_program)));
	KUNIT_EXPECT_NE(test, job->buffers.iq_program.iova, job->buffers.cdm.iova);
	ccm.ccm.coefficient[0][0] = 0;
	KUNIT_EXPECT_EQ(test, job->iq.ccm.coefficient[0][0], 128);
	KUNIT_EXPECT_EQ(test, icp_ipe_frame_validate(&config, &requirements,
						     &job->buffers, &job->iq), 0);
	for (i = 0; i < job->num_regions; i++)
		if (job->regions[i].iova == job->buffers.iq_program.iova)
			break;
	KUNIT_EXPECT_LT(test, i, job->num_regions);
	/* Command storage must never qualify as writable firmware dump memory. */
	result.hang_dump_address = job->buffers.iq_program.iova;
	result.hang_dump_size = 44;
	KUNIT_EXPECT_EQ(test, icp_ipe_job_result_validate(job, &result), -ERANGE);
	icp_ipe_job_test_drop_caller(input);
	icp_ipe_job_test_drop_caller(output);
	KUNIT_EXPECT_EQ(test, input->released, 0);
	KUNIT_EXPECT_EQ(test, output->released, 0);
	kunit_release_action(test, icp_ipe_job_test_put_job, job);
	KUNIT_EXPECT_EQ(test, state.allocations, state.frees);
	KUNIT_EXPECT_EQ(test, input->released, 1);
	KUNIT_EXPECT_EQ(test, output->released, 1);
}

static void icp_ipe_job_tf_references(struct kunit *test)
{
	const struct icp_ipe_config config = { 128, 96, 128, .tf_enable = true };
	const struct icp_ipe_requirements requirements = { PAGE_SIZE, PAGE_SIZE };
	struct icp_ipe_buffer refs[2] = {
		{ .iova = ICP_IPE_IMAGE_IOVA + 6 * SZ_1M, .size = 8 * PAGE_SIZE },
		{ .iova = ICP_IPE_IMAGE_IOVA + 8 * SZ_1M, .size = 8 * PAGE_SIZE },
	};
	struct icp_ipe_ccm_dma_test state = { .next = ICP_IPE_IMAGE_IOVA + SZ_16M };
	struct icp_ipe_job_test_export *input = icp_ipe_job_test_export_size(test, 8 * PAGE_SIZE);
	struct icp_ipe_job_test_export *output = icp_ipe_job_test_export_size(test, 8 * PAGE_SIZE);
	struct icp_ipe_iq *iq;
	struct device *dev = kunit_device_register(test, "ipe-tf-dma");
	struct icp_ipe_job *job, *blocked;
	int ret;

	KUNIT_ASSERT_NOT_NULL(test, input);
	KUNIT_ASSERT_NOT_NULL(test, output);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	iq = kunit_kzalloc(test, sizeof(*iq), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, iq);
	iq->tf_enable = true;
	iq->tf.params[0] = 1;
	iq->tf.params[43] = 0;
	iq->tf.refinement[27] = 1;
	output->iova += SZ_1M;
	dev->coherent_dma_mask = DMA_BIT_MASK(32);
	dev->dma_mask = &dev->coherent_dma_mask;
	dev_set_drvdata(dev, &state);
	set_dma_ops(dev, &icp_ipe_ccm_test_dma_ops);
	if (get_dma_ops(dev) != &icp_ipe_ccm_test_dma_ops) {
		kunit_skip(test, "fake coherent operations require ARCH_HAS_DMA_OPS");
		return;
	}
	/* Current-input first frame, followed by separate ping-pong references. */
	job = NULL;
	KUNIT_ASSERT_EQ(test, icp_ipe_job_prepare_tf(dev, &config, &requirements, iq,
		input->caller, output->caller, NULL, &refs[0], 1, 0, &job), 0);
	KUNIT_ASSERT_NOT_NULL(test, job);
	KUNIT_EXPECT_EQ(test, job->num_regions, 9);
	KUNIT_EXPECT_EQ(test, job->buffers.reference_input[0].iova, job->buffers.input[0].iova);
	KUNIT_EXPECT_EQ(test, icp_ipe_frame_validate(&config, &requirements, &job->buffers, iq), 0);
	icp_ipe_job_release(job);
	job = NULL;
	KUNIT_ASSERT_EQ(test, icp_ipe_job_prepare_tf(dev, &config, &requirements, iq,
		input->caller, output->caller, &refs[0], &refs[1], 2, 0, &job), 0);
	KUNIT_ASSERT_NOT_NULL(test, job);
	KUNIT_EXPECT_EQ(test, job->num_regions, 10);
	icp_ipe_job_release(job);
	/* A bad reference is an error, never success with a dangling NULL job. */
	blocked = ERR_PTR(-ELOOP);
	refs[1].iova = input->iova;
	ret = icp_ipe_job_prepare_tf(dev, &config, &requirements, iq, input->caller,
		output->caller, &refs[0], &refs[1], 3, 0, &blocked);
	KUNIT_EXPECT_EQ(test, ret, -EINVAL);
	KUNIT_EXPECT_TRUE(test, IS_ERR(blocked) && PTR_ERR(blocked) == -ELOOP);
	blocked = ERR_PTR(-ELOOP);
	refs[1].size = PAGE_SIZE;
	ret = icp_ipe_job_prepare_tf(dev, &config, &requirements, iq, input->caller,
		output->caller, NULL, &refs[1], 4, 0, &blocked);
	KUNIT_EXPECT_EQ(test, ret, -ENOSPC);
	KUNIT_EXPECT_TRUE(test, IS_ERR(blocked) && PTR_ERR(blocked) == -ELOOP);
	icp_ipe_job_test_drop_caller(input);
	icp_ipe_job_test_drop_caller(output);
	KUNIT_EXPECT_EQ(test, state.allocations, state.frees);
	KUNIT_EXPECT_EQ(test, input->attached, input->detached);
	KUNIT_EXPECT_EQ(test, input->mapped, input->unmapped);
	KUNIT_EXPECT_EQ(test, output->attached, output->detached);
	KUNIT_EXPECT_EQ(test, output->mapped, output->unmapped);
}

/* Still job: five images and the display buffer, over a synthetic template. */
static void icp_ipe_job_still_ownership(struct kunit *test)
{
	static const size_t bytes[2 + ICP_IPE_NUM_DS] = {
		2576 * 1932 * 3 / 2, 2576 * 1932 * 3 / 2, 2688 * 244, 768 * 64, 192 * 16,
	};
	const struct icp_ipe_requirements requirements = { PAGE_SIZE, PAGE_SIZE };
	struct icp_ipe_ccm_dma_test state = { .next = ICP_IPE_IMAGE_IOVA + SZ_256M };
	struct icp_ipe_job_test_export *image[2 + ICP_IPE_NUM_DS];
	struct icp_ipe_still *still = kunit_kzalloc(test, sizeof(*still), GFP_KERNEL);
	/* The smallest size: the main sensor's buffers would hide a wrong check. */
	struct icp_ipe_config config = { 2576, 1932, 2576 };
	struct icp_ipe_iq *iq = kunit_kzalloc(test, sizeof(*iq), GFP_KERNEL);
	struct device *dev = kunit_device_register(test, "ipe-still-dma");
	struct dma_buf *ds[ICP_IPE_NUM_DS];
	struct icp_ipe_job *job = NULL;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, still);
	KUNIT_ASSERT_NOT_NULL(test, iq);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	still->magic = cpu_to_le32(ICP_IPE_STILL_MAGIC);
	still->cylpf_base = cpu_to_le32(1);
	still->grain_base = cpu_to_le32(1);
	still->iq[0] = cpu_to_le32(2576);
	still->iq[1] = cpu_to_le32(1932);
	put_unaligned_le16(15, still->stripes + ICP_IPE_STILL_HEADER_STRIPES);
	put_unaligned_le32(4, still->stripes + ICP_IPE_STILL_HEADER_PASSES);
	put_unaligned_le16(15, still->stripes + 24 + 408);
	put_unaligned_le32(6642788, still->stripes + ICP_IPE_STILL_HEADER_WORK);
	config.still = still;
	iq->asf_enable = true;
	iq->asf.params[ICP_IPE_ASF_EN] = 1;
	iq->asf.params[ICP_IPE_ASF_LAYER_1_EN] = 1;
	iq->asf.params[ICP_IPE_ASF_LAYER_2_EN] = 1;
	iq->asf.params[ICP_IPE_ASF_CONTRAST_EN] = 1;
	iq->asf.params[ICP_IPE_ASF_EDGE_ALIGN_EN] = 1;
	iq->anr_enable = true;
	iq->anr.params[0] = 1;
	for (i = 0; i < ICP_IPE_NUM_DS; i++)
		iq->anr_dc[i].params[0] = 1;
	iq->ltm_enable = true;
	iq->ltm.params[ICP_IPE_LTM_EN] = 1;
	iq->ltm.params[ICP_IPE_LTM_DC_EN] = 1;
	iq->ltm.params[ICP_IPE_LTM_IP_EN] = 1;
	iq->tf_enable = true;
	iq->tf.params[0] = 1;
	iq->tf.refinement[27] = 1;
	for (i = 0; i < ARRAY_SIZE(image); i++) {
		image[i] = icp_ipe_job_test_export_size(test, PAGE_ALIGN(bytes[i]));
		KUNIT_ASSERT_NOT_NULL(test, image[i]);
		image[i]->iova += i * SZ_32M;
	}
	for (i = 0; i < ICP_IPE_NUM_DS; i++)
		ds[i] = image[2 + i]->caller;
	dev->coherent_dma_mask = DMA_BIT_MASK(32);
	dev->dma_mask = &dev->coherent_dma_mask;
	dev_set_drvdata(dev, &state);
	set_dma_ops(dev, &icp_ipe_ccm_test_dma_ops);
	if (get_dma_ops(dev) != &icp_ipe_ccm_test_dma_ops) {
		kunit_skip(test, "fake coherent operations require ARCH_HAS_DMA_OPS");
		return;
	}
	/* The display buffer is the seventh allocation. */
	state.fail_call = 7;
	KUNIT_EXPECT_EQ(test, icp_ipe_job_prepare_cached(dev, &config, &requirements, iq,
			image[0]->caller, image[1]->caller, NULL, NULL, ds, NULL, 0,
			1, 0, &job), -ENOMEM);
	KUNIT_EXPECT_EQ(test, state.allocations, state.frees);
	/* A still needs its pyramid. */
	KUNIT_EXPECT_EQ(test, icp_ipe_job_prepare_cached(dev, &config, &requirements, iq,
			image[0]->caller, image[1]->caller, NULL, NULL, NULL, NULL, 0,
			2, 0, &job), -EINVAL);
	state.fail_call = 0;
	/* A template of another size is refused, and so is a size without a template. */
	still->iq[1] = cpu_to_le32(3468);
	KUNIT_EXPECT_EQ(test, icp_ipe_job_prepare_cached(dev, &config, &requirements, iq,
			image[0]->caller, image[1]->caller, NULL, NULL, ds, NULL, 0,
			2, 0, &job), -EINVAL);
	still->iq[1] = cpu_to_le32(1932);
	config.height = 1930;
	KUNIT_EXPECT_EQ(test, icp_ipe_job_prepare_cached(dev, &config, &requirements, iq,
			image[0]->caller, image[1]->caller, NULL, NULL, ds, NULL, 0,
			2, 0, &job), -EINVAL);
	config.height = 1932;
	KUNIT_ASSERT_EQ(test, icp_ipe_job_prepare_cached(dev, &config, &requirements, iq,
			image[0]->caller, image[1]->caller, NULL, NULL, ds, NULL, 0,
			3, 0, &job), 0);
	/* Seven work buffers and five images. */
	KUNIT_EXPECT_EQ(test, job->num_regions, 12);
	KUNIT_EXPECT_EQ(test, icp_ipe_frame_validate(&config, &requirements,
						     &job->buffers, &job->iq), 0);
	icp_ipe_job_release(job);
	KUNIT_EXPECT_EQ(test, state.allocations, state.frees);
	for (i = 0; i < ARRAY_SIZE(image); i++) {
		KUNIT_EXPECT_EQ(test, image[i]->attached, image[i]->detached);
		KUNIT_EXPECT_EQ(test, image[i]->mapped, image[i]->unmapped);
	}
}

/* The file sets how many stripes the engine runs: all have to be in it and in the room. */
static void icp_ipe_job_still_stripes(struct kunit *test)
{
	static const struct {
		u16 mode, stripes, room, rooms;		/* rooms: 0, refused */
	} t[] = {
		{ 0, 24, 41, 41 }, { 0, 24, 0, 41 }, { 0, 25, 41, 0 }, { 0, 0, 41, 0 },
		{ 4, 47, 71, 71 }, { 4, 41, 0, 41 }, { 4, 42, 41, 0 }, { 4, 48, 71, 0 },
		{ 4, 47, 72, 0 }, { 4, U16_MAX, U16_MAX, 0 },
		{ 5, 35, 54, 54 }, { 5, 36, 54, 0 },
	};
	struct icp_ipe_iq *iq = kunit_kzalloc(test, sizeof(*iq), GFP_KERNEL);
	unsigned int i, j;

	KUNIT_ASSERT_NOT_NULL(test, iq);
	iq->asf_enable = true;
	iq->asf.params[ICP_IPE_ASF_EN] = 1;
	iq->asf.params[ICP_IPE_ASF_LAYER_1_EN] = 1;
	iq->asf.params[ICP_IPE_ASF_LAYER_2_EN] = 1;
	iq->asf.params[ICP_IPE_ASF_CONTRAST_EN] = 1;
	iq->asf.params[ICP_IPE_ASF_EDGE_ALIGN_EN] = 1;
	iq->anr_enable = true;
	iq->anr.params[0] = 1;
	for (i = 0; i < ICP_IPE_NUM_DS; i++)
		iq->anr_dc[i].params[0] = 1;
	iq->ltm_enable = true;
	iq->ltm.params[ICP_IPE_LTM_EN] = 1;
	iq->ltm.params[ICP_IPE_LTM_DC_EN] = 1;
	iq->ltm.params[ICP_IPE_LTM_IP_EN] = 1;
	iq->tf_enable = true;
	iq->tf.params[0] = 1;
	iq->tf.refinement[27] = 1;
	for (i = 0; i < ARRAY_SIZE(t); i++) {
		const struct icp_still_mode *mode = &icp_still_modes[t[i].mode];
		const struct icp_still_plane *size = &mode->image[ICP_STILL_NV12];
		/* No more than the file has, so that KASAN sees a read behind it. */
		struct icp_ipe_still *still = kunit_kzalloc(test, sizeof(*still) +
				mode->ipe_more * ICP_IPE_STILL_STRIPE_SIZE, GFP_KERNEL);
		const struct icp_ipe_config config = {
			.width = size->width, .height = size->height, .stride = size->width,
			.still = still,
		};
		const u32 bytes = ICP_IPE_STILL_STRIPE_HEADER + 4 + t[i].rooms * 632;
		struct icp_ipe_stripe_info info;
		u8 *out;

		KUNIT_ASSERT_NOT_NULL(test, still);
		still->magic = cpu_to_le32(ICP_IPE_STILL_MAGIC);
		still->cylpf_base = cpu_to_le32(1);
		still->grain_base = cpu_to_le32(1);
		put_unaligned_le16(t[i].stripes, still->stripes + ICP_IPE_STILL_HEADER_STRIPES);
		put_unaligned_le16(t[i].room, still->stripes + ICP_IPE_STILL_HEADER_ROOM);
		put_unaligned_le32(4, still->stripes + ICP_IPE_STILL_HEADER_PASSES);
		put_unaligned_le16(t[i].stripes, still->stripes + 24 + 408);
		if (!t[i].rooms) {
			KUNIT_EXPECT_EQ_MSG(test, icp_ipe_stripe_build(&config, iq, NULL, 0, false,
								       &info), -EINVAL, "%u", i);
			continue;
		}
		KUNIT_ASSERT_EQ_MSG(test, icp_ipe_stripe_build(&config, iq, NULL, 0, false, &info),
				    -ENOSPC, "%u", i);
		KUNIT_EXPECT_EQ(test, info.bytes, bytes);
		KUNIT_EXPECT_EQ(test, info.cdm_bytes, 12608 + t[i].rooms * 12064);
		out = kunit_kmalloc(test, bytes, GFP_KERNEL);
		KUNIT_ASSERT_NOT_NULL(test, out);
		KUNIT_EXPECT_EQ(test, icp_ipe_stripe_build(&config, iq, out, bytes - 1, false,
							   &info), -ENOSPC);
		KUNIT_EXPECT_EQ(test, icp_ipe_stripe_build(&config, iq, out, bytes, false, &info),
				0);
		KUNIT_EXPECT_EQ(test, info.stripes, t[i].stripes);
		for (j = info.used_bytes; j < bytes && !out[j]; j++)
			;
		KUNIT_EXPECT_EQ(test, j, bytes);
	}
}

/* The scale job of a merged photo: every failure gives all memory and images back. */
static void icp_ipe_job_mf_ownership(struct kunit *test)
{
	const struct icp_ipe_mf_ports *ports = &icp_ipe_mf_ports[ICP_IPE_MF_SCALE];
	const struct icp_ipe_requirements requirements = { PAGE_SIZE, PAGE_SIZE };
	struct icp_ipe_ccm_dma_test state = { .next = ICP_IPE_IMAGE_IOVA + SZ_256M };
	struct icp_ipe_mf *mf = kunit_kzalloc(test, sizeof(*mf), GFP_KERNEL);
	struct device *dev = kunit_device_register(test, "ipe-mf-dma");
	struct icp_ipe_job_test_export *image[ICP_IPE_MF_MAX_IMAGES];
	struct dma_buf *images[ICP_IPE_MF_MAX_IMAGES] = {};
	struct icp_ipe_config config = {
		.width = 4624, .height = 3468,
		.stride = 4624, .mf = mf, .mf_job = ICP_IPE_MF_SCALE,
	};
	struct icp_ipe_job *job = NULL;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, mf);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	mf->magic = cpu_to_le32(ICP_IPE_MF_MAGIC);
	mf->cylpf_base = cpu_to_le32(1);
	put_unaligned_le16(5, mf->stripes[1] + ICP_IPE_STILL_HEADER_STRIPES);
	put_unaligned_le32(1, mf->stripes[1] + ICP_IPE_STILL_HEADER_WORK);
	for (i = 0; i < ports->images; i++) {
		const size_t size = icp_ipe_mf_layout(config.width, config.height,
						      config.mf_job, i)->size;

		image[i] = icp_ipe_job_test_export_size(test, PAGE_ALIGN(size));
		KUNIT_ASSERT_NOT_NULL(test, image[i]);
		image[i]->iova += i * SZ_32M;
		images[i] = image[i]->caller;
	}
	dev->coherent_dma_mask = DMA_BIT_MASK(32);
	dev->dma_mask = &dev->coherent_dma_mask;
	dev_set_drvdata(dev, &state);
	set_dma_ops(dev, &icp_ipe_ccm_test_dma_ops);
	if (get_dma_ops(dev) != &icp_ipe_ccm_test_dma_ops) {
		kunit_skip(test, "fake coherent operations require ARCH_HAS_DMA_OPS");
		return;
	}
	/* Package, IQ, stripes, scratch and CDM: this job has no IQ programs. */
	for (i = 1; i <= 5; i++) {
		state.calls = 0;
		state.fail_call = i;
		KUNIT_EXPECT_EQ(test, icp_ipe_job_prepare_mf(dev, &config, &requirements, NULL,
							     images, NULL, 1, 0, &job), -ENOMEM);
	}
	state.fail_call = 0;
	for (i = 0; i < ports->images; i++) {
		image[i]->map_error = -EIO;
		KUNIT_EXPECT_EQ(test, icp_ipe_job_prepare_mf(dev, &config, &requirements, NULL,
							     images, NULL, 1, 0, &job), -EIO);
		image[i]->map_error = 0;
		/* A buffer for one picture only, and one that is a page short. */
		images[i] = i ? images[0] : images[1];
		KUNIT_EXPECT_EQ(test, icp_ipe_job_prepare_mf(dev, &config, &requirements, NULL,
							     images, NULL, 1, 0, &job), -EINVAL);
		images[i] = NULL;
		KUNIT_EXPECT_EQ(test, icp_ipe_job_prepare_mf(dev, &config, &requirements, NULL,
							     images, NULL, 1, 0, &job), -EINVAL);
		images[i] = image[i]->caller;
		image[i]->length -= PAGE_SIZE;
		KUNIT_EXPECT_NE(test, icp_ipe_job_prepare_mf(dev, &config, &requirements, NULL,
							     images, NULL, 1, 0, &job), 0);
		image[i]->length += PAGE_SIZE;
	}
	/* The one-frame entry does not take this job. */
	KUNIT_EXPECT_EQ(test, icp_ipe_job_prepare_cached(dev, &config, &requirements, NULL,
			images[0], images[1], NULL, NULL, NULL, NULL, 0, 1, 0, &job), -EINVAL);
	KUNIT_EXPECT_NULL(test, job);
	KUNIT_EXPECT_EQ(test, state.allocations, state.frees);
	KUNIT_ASSERT_EQ(test, icp_ipe_job_prepare_mf(dev, &config, &requirements, NULL, images,
						     NULL, 2, 0, &job), 0);
	KUNIT_EXPECT_EQ(test, job->num_regions, 5 + ports->images);
	KUNIT_EXPECT_EQ(test, icp_ipe_frame_validate(&config, &requirements, &job->buffers, NULL),
			0);
	for (i = 0; i < ports->images; i++) {
		KUNIT_EXPECT_EQ(test, job->regions[5 + i].iova, image[i]->iova);
		KUNIT_EXPECT_EQ(test, image[i]->direction,
				i < ports->inputs ? DMA_TO_DEVICE : DMA_FROM_DEVICE);
	}
	icp_ipe_job_release(job);
	KUNIT_EXPECT_EQ(test, state.allocations, state.frees);
	for (i = 0; i < ports->images; i++) {
		KUNIT_EXPECT_EQ(test, image[i]->attached, image[i]->detached);
		KUNIT_EXPECT_EQ(test, image[i]->mapped, image[i]->unmapped);
	}
}

/*
 * A persistent video session over two frames: the history plan the session
 * uses, the second frame reading the pyramid the first one wrote.
 */
static void ipe_job_video(struct kunit *test, const struct icp_ipe_video_size *size)
{
	const size_t bytes[] = {
		size->width * size->height * 3 / 2, size->out_stride * size->out_lines * 3 / 2,
		icp_ipe_video_ds_bytes(&size->ds[0]), icp_ipe_video_ds_bytes(&size->ds[1]),
	};
	struct icp_ipe_requirements requirements = { PAGE_SIZE, PAGE_SIZE };
	struct icp_ipe_ccm_dma_test state = { .next = ICP_IPE_IMAGE_IOVA + SZ_256M };
	struct icp_ipe_video *video = kunit_kzalloc(test, icp_ipe_video_bytes(size), GFP_KERNEL);
	struct icp_ipe_config config = { size->width, size->height, size->width,
					 .tf_enable = true };
	struct icp_ipe_iq *iq = kunit_kzalloc(test, sizeof(*iq), GFP_KERNEL);
	struct icp_ipe_import_cache *cache = kunit_kzalloc(test, sizeof(*cache), GFP_KERNEL);
	struct device *dev = kunit_device_register(test, "ipe-video-dma");
	struct icp_ipe_job_test_export *image[ARRAY_SIZE(bytes)];
	struct icp_ipe_tf_history history;
	struct icp_ipe_buffer refs[2] = {};
	struct icp_ipe_job *job = NULL;
	struct dma_buf *ds[2];
	u32 written = 0;
	unsigned int i, frame;

	KUNIT_ASSERT_NOT_NULL(test, video);
	KUNIT_ASSERT_NOT_NULL(test, iq);
	KUNIT_ASSERT_NOT_NULL(test, cache);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, dev);
	video->magic = cpu_to_le32(ICP_IPE_VIDEO_MAGIC);
	video->cylpf_base = cpu_to_le32(1);
	video->iq[0] = cpu_to_le32(size->width);
	video->iq[1] = cpu_to_le32(size->height);
	put_unaligned_le32(3, video->tables + ICP_IPE_STILL_HEADER_PASSES);
	put_unaligned_le16(size->stripes, video->tables + ICP_IPE_STILL_HEADER_STRIPES);
	put_unaligned_le16(size->stripes, video->tables + 24 + 408);
	memcpy(video->tables + icp_ipe_video_stripe_bytes(size), video->tables,
	       icp_ipe_video_stripe_bytes(size));
	config.video = video;
	iq->video = true;
	iq->cst_enable = true;
	iq->ccm_enable = true;
	iq->anr_enable = true;
	iq->anr.params[0] = 1;
	iq->ltm_enable = true;
	iq->ltm.params[ICP_IPE_LTM_EN] = 1;
	iq->ltm.params[ICP_IPE_LTM_DC_EN] = 1;
	iq->tf_enable = true;
	iq->tf.params[0] = 1;
	iq->tf.refinement[27] = 1;
	for (i = 0; i < 2; i++) {
		iq->anr_dc[i].params[0] = 1;
		iq->tf_dc[i].params[0] = 1;
		refs[i].iova = ICP_IPE_IMAGE_IOVA + SZ_512M + i * SZ_32M;
		refs[i].size = PAGE_ALIGN(icp_ipe_video_ref_size(size));
	}
	for (i = 0; i < ARRAY_SIZE(image); i++) {
		image[i] = icp_ipe_job_test_export_size(test, PAGE_ALIGN(bytes[i]));
		KUNIT_ASSERT_NOT_NULL(test, image[i]);
		image[i]->iova += i * SZ_32M;
	}
	ds[0] = image[2]->caller;
	ds[1] = image[3]->caller;
	dev->coherent_dma_mask = DMA_BIT_MASK(32);
	dev->dma_mask = &dev->coherent_dma_mask;
	dev_set_drvdata(dev, &state);
	set_dma_ops(dev, &icp_ipe_ccm_test_dma_ops);
	if (get_dma_ops(dev) != &icp_ipe_ccm_test_dma_ops) {
		kunit_skip(test, "fake coherent operations require ARCH_HAS_DMA_OPS");
		return;
	}
	icp_ipe_tf_history_reset(&history);
	for (frame = 0; frame < 3; frame++) {
		const struct icp_ipe_frame_set *set;
		struct icp_ipe_frame_package *package;
		unsigned int read, write;
		u32 in, out;
		int ret;

		icp_ipe_tf_history_plan(&history, &read, &write);
		ret = icp_ipe_job_prepare_cached(dev, &config, &requirements,
				iq, image[0]->caller, image[1]->caller,
				read == ICP_IPE_TF_REFERENCE_CURRENT ? NULL : &refs[read],
				&refs[write], ds, cache, 0, frame + 1, 0, &job);
		KUNIT_ASSERT_EQ(test, ret, 0);
		/* The next frame starts with the same memory, whatever this one left. */
		KUNIT_EXPECT_EQ(test, state.allocations, 6);
		KUNIT_EXPECT_EQ(test, state.frees, 0);
		/* Seven work buffers less the display, four images, one or two pyramids. */
		KUNIT_EXPECT_EQ(test, job->num_regions, frame ? 12 : 11);
		KUNIT_EXPECT_EQ(test, job->buffers.tf_first, !frame);
		KUNIT_EXPECT_EQ(test, icp_ipe_frame_validate(&config, &requirements,
							     &job->buffers, &job->iq), 0);
		package = job->buffers.package.vaddr;
		set = &package->frame.data.frame_set[0];
		in = le32_to_cpu(set->image[ICP_IPE_INPUT_FULL_REF].plane[0]);
		out = le32_to_cpu(set->image[ICP_IPE_OUTPUT_FULL_REF].plane[0]);
		KUNIT_EXPECT_EQ(test, out, refs[write].iova + icp_ipe_video_ref_y(size));
		KUNIT_EXPECT_EQ(test, in, frame ? written : out);
		KUNIT_EXPECT_EQ(test,
				le32_to_cpu(set->image[ICP_IPE_INPUT_FULL_REF + 2].plane[0]) -
				in, icp_ipe_video_ref_ds16(size) - icp_ipe_video_ref_y(size));
		written = out;
		for (i = 0; i < ICP_IPE_JOB_WORK_COUNT; i++)
			if (cache->work.buffer[i].vaddr)
				memset(cache->work.buffer[i].vaddr, 0xa5,
				       cache->work.buffer[i].size);
		icp_ipe_job_release(job);
		job = NULL;
		icp_ipe_tf_history_complete(&history);
	}
	/* Memory the firmware maps is not replaced by a larger one. */
	requirements.scratch_bytes += PAGE_SIZE;
	cache->work.mapped = true;
	KUNIT_EXPECT_EQ(test, icp_ipe_job_prepare_cached(dev, &config, &requirements, iq,
			image[0]->caller, image[1]->caller, NULL, &refs[0], ds, cache, 0, 4, 0,
			&job), -ESTALE);
	KUNIT_EXPECT_EQ(test, state.frees, 0);
	cache->work.mapped = false;
	KUNIT_ASSERT_EQ(test, icp_ipe_job_prepare_cached(dev, &config, &requirements, iq,
			image[0]->caller, image[1]->caller, NULL, &refs[0], ds, cache, 0, 4, 0,
			&job), 0);
	KUNIT_EXPECT_EQ(test, state.allocations, 12);
	KUNIT_EXPECT_EQ(test, state.frees, 6);
	icp_ipe_job_release(job);
	KUNIT_EXPECT_EQ(test, state.frees, 6);
	icp_ipe_import_cache_release(cache);
	KUNIT_EXPECT_EQ(test, state.allocations, state.frees);
	for (i = 0; i < ARRAY_SIZE(image); i++) {
		KUNIT_EXPECT_EQ(test, image[i]->attached, image[i]->detached);
		KUNIT_EXPECT_EQ(test, image[i]->mapped, image[i]->unmapped);
	}
}

static void icp_ipe_job_video_chain(struct kunit *test)
{
	const struct icp_ipe_video_size *size = icp_ipe_video_size(1440, 1080);

	/* The measured layout */
	KUNIT_EXPECT_EQ(test, icp_ipe_video_ds_bytes(&size->ds[0]), ICP_IPE_VIDEO_DS4_SIZE);
	KUNIT_EXPECT_EQ(test, icp_ipe_video_ds_bytes(&size->ds[1]), ICP_IPE_VIDEO_DS16_SIZE);
	KUNIT_EXPECT_EQ(test, icp_ipe_video_ref_y(size), ICP_IPE_VIDEO_REF_Y);
	KUNIT_EXPECT_EQ(test, icp_ipe_video_ref_meta_c(size), ICP_IPE_VIDEO_REF_META_C);
	KUNIT_EXPECT_EQ(test, icp_ipe_video_ref_c(size), ICP_IPE_VIDEO_REF_C);
	KUNIT_EXPECT_EQ(test, icp_ipe_video_ref_ds4(size), ICP_IPE_VIDEO_REF_DS4);
	KUNIT_EXPECT_EQ(test, icp_ipe_video_ref_ds16(size), ICP_IPE_VIDEO_REF_DS16);
	KUNIT_EXPECT_EQ(test, icp_ipe_video_ref_size(size), ICP_IPE_VIDEO_REF_SIZE);
	ipe_job_video(test, size);
}

static void icp_ipe_job_video_fhd(struct kunit *test)
{
	ipe_job_video(test, icp_ipe_video_size(1920, 1088));
}

static void icp_ipe_job_video_uhd(struct kunit *test)
{
	ipe_job_video(test, icp_ipe_video_size(3840, 2176));
}

/* With a second steady striping, and the only size that differs from another in the height alone */
static void icp_ipe_job_video_steady(struct kunit *test)
{
	ipe_job_video(test, icp_ipe_video_size(2400, 1352));
}

static void icp_ipe_job_video_super_steady(struct kunit *test)
{
	ipe_job_video(test, icp_ipe_video_size(3264, 1840));
}

static struct kunit_case icp_ipe_job_test_cases[] = {
	KUNIT_CASE(icp_ipe_job_video_chain),
	KUNIT_CASE(icp_ipe_job_video_fhd),
	KUNIT_CASE(icp_ipe_job_video_uhd),
	KUNIT_CASE(icp_ipe_job_video_steady),
	KUNIT_CASE(icp_ipe_job_video_super_steady),
	KUNIT_CASE(icp_ipe_job_still_ownership),
	KUNIT_CASE(icp_ipe_job_still_stripes),
	KUNIT_CASE(icp_ipe_job_mf_ownership),
	KUNIT_CASE(icp_ipe_job_tf_references),
	KUNIT_CASE(icp_ipe_job_ccm_ownership),
	KUNIT_CASE(icp_ipe_job_test_layout),
	KUNIT_CASE(icp_ipe_job_test_regions),
	KUNIT_CASE(icp_ipe_job_test_result_ranges),
	KUNIT_CASE(icp_ipe_job_test_import_lifetime),
	KUNIT_CASE(icp_ipe_job_test_import_failures),
	KUNIT_CASE(icp_ipe_job_test_import_cache),
	KUNIT_CASE(icp_ipe_job_test_producer_fences),
	{}
};

static struct kunit_suite icp_ipe_job_test_suite = {
	.name = "qcom-icp-ipe-job",
	.test_cases = icp_ipe_job_test_cases,
};

kunit_test_suite(icp_ipe_job_test_suite);
