// SPDX-License-Identifier: GPL-2.0-only
/* Private, kernel-owned images for one opt-in IPE transaction. */

#include <linux/atomic.h>
#include <linux/crc32.h>
#include <linux/debugfs.h>
#include <linux/device.h>
#include <linux/dma-buf.h>
#include <linux/dma-mapping.h>
#include <linux/err.h>
#include <linux/fs.h>
#include <linux/highmem.h>
#include <linux/ktime.h>
#include <linux/kthread.h>
#include <linux/list.h>
#include <linux/limits.h>
#include <linux/math.h>
#include <linux/mm.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/scatterlist.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/vmalloc.h>

#include "icp.h"
#include "icp-hw-test.h"
#include "icp-ipe.h"

#define ICP_HW_TEST_WIDTH	128
#define ICP_HW_TEST_HEIGHT	96
#define ICP_HW_TEST_IMAGE_BYTES	(ICP_HW_TEST_WIDTH * ICP_HW_TEST_HEIGHT * 3 / 2)
#define ICP_HW_TEST_GUARD	0xa5

static bool hw_test;
module_param(hw_test, bool, 0444);
MODULE_PARM_DESC(hw_test, "Run one private synthetic 128x96 IPE transaction after probe and create the debugfs IPE job node");

struct icp_hw_plane_evidence {
	u32 crc, changed, unwritten_rows;
	u64 absolute_difference, swapped_difference;
	u8 minimum, maximum;
};

struct icp_hw_output_evidence {
	struct icp_hw_plane_evidence plane[2];
	bool valid;
};

struct icp_hw_buffer {
	struct page **pages;
	unsigned int num_pages;
	size_t size, image_bytes;
	void *vaddr;
	struct mutex lock;
	struct list_head attachments;
	bool cpu_access;
};

struct icp_hw_attachment {
	struct list_head list;
	struct sg_table table;
	struct device *dev;
	enum dma_data_direction direction;
	unsigned int maps;
};

static int icp_hw_attach(struct dma_buf *dmabuf, struct dma_buf_attachment *attachment)
{
	struct icp_hw_buffer *buffer = dmabuf->priv;
	struct icp_hw_attachment *map;
	int ret;

	map = kzalloc(sizeof(*map), GFP_KERNEL);
	if (!map)
		return -ENOMEM;
	ret = sg_alloc_table_from_pages(&map->table, buffer->pages, buffer->num_pages,
				      0, buffer->size, GFP_KERNEL);
	if (ret) {
		kfree(map);
		return ret;
	}
	map->dev = attachment->dev;
	map->direction = DMA_NONE;
	mutex_lock(&buffer->lock);
	list_add_tail(&map->list, &buffer->attachments);
	mutex_unlock(&buffer->lock);
	attachment->priv = map;
	return 0;
}

static void icp_hw_detach(struct dma_buf *dmabuf, struct dma_buf_attachment *attachment)
{
	struct icp_hw_buffer *buffer = dmabuf->priv;
	struct icp_hw_attachment *map = attachment->priv;

	mutex_lock(&buffer->lock);
	if (WARN_ON(map->maps))
		dma_unmap_sgtable(map->dev, &map->table, map->direction, 0);
	list_del(&map->list);
	mutex_unlock(&buffer->lock);
	sg_free_table(&map->table);
	kfree(map);
}

static struct sg_table *icp_hw_map(struct dma_buf_attachment *attachment,
				 enum dma_data_direction direction)
{
	struct icp_hw_buffer *buffer = attachment->dmabuf->priv;
	struct icp_hw_attachment *map = attachment->priv;
	int ret = 0;

	mutex_lock(&buffer->lock);
	if (buffer->cpu_access || (map->maps && map->direction != direction)) {
		ret = -EBUSY;
		goto unlock;
	}
	if (!map->maps) {
		ret = dma_map_sgtable(map->dev, &map->table, direction, 0);
		if (ret)
			goto unlock;
		map->direction = direction;
	}
	map->maps++;
unlock:
	mutex_unlock(&buffer->lock);
	return ret ? ERR_PTR(ret) : &map->table;
}

static void icp_hw_unmap(struct dma_buf_attachment *attachment, struct sg_table *table,
			 enum dma_data_direction direction)
{
	struct icp_hw_buffer *buffer = attachment->dmabuf->priv;
	struct icp_hw_attachment *map = attachment->priv;

	mutex_lock(&buffer->lock);
	if (WARN_ON(!map->maps || table != &map->table || map->direction != direction))
		goto unlock;
	if (!--map->maps) {
		dma_unmap_sgtable(map->dev, table, direction, 0);
		map->direction = DMA_NONE;
	}
unlock:
	mutex_unlock(&buffer->lock);
}

static int icp_hw_begin_cpu(struct dma_buf *dmabuf, enum dma_data_direction direction)
{
	struct icp_hw_buffer *buffer = dmabuf->priv;
	struct icp_hw_attachment *map;
	int ret = 0;

	mutex_lock(&buffer->lock);
	if (buffer->cpu_access) {
		ret = -EBUSY;
		goto unlock;
	}
	invalidate_kernel_vmap_range(buffer->vaddr, buffer->size);
	list_for_each_entry(map, &buffer->attachments, list)
		if (map->maps)
			dma_sync_sgtable_for_cpu(map->dev, &map->table, map->direction);
	buffer->cpu_access = true;
unlock:
	mutex_unlock(&buffer->lock);
	return ret;
}

static int icp_hw_end_cpu(struct dma_buf *dmabuf, enum dma_data_direction direction)
{
	struct icp_hw_buffer *buffer = dmabuf->priv;
	struct icp_hw_attachment *map;
	int ret = 0;

	mutex_lock(&buffer->lock);
	if (!buffer->cpu_access) {
		ret = -EINVAL;
		goto unlock;
	}
	flush_kernel_vmap_range(buffer->vaddr, buffer->size);
	list_for_each_entry(map, &buffer->attachments, list)
		if (map->maps)
			dma_sync_sgtable_for_device(map->dev, &map->table, map->direction);
	buffer->cpu_access = false;
unlock:
	mutex_unlock(&buffer->lock);
	return ret;
}

static void icp_hw_buffer_free(struct icp_hw_buffer *buffer)
{
	unsigned int i;

	if (buffer->vaddr)
		vunmap(buffer->vaddr);
	for (i = 0; i < buffer->num_pages; i++)
		__free_page(buffer->pages[i]);
	kfree(buffer->pages);
	kfree(buffer);
}

static void icp_hw_release(struct dma_buf *dmabuf)
{
	struct icp_hw_buffer *buffer = dmabuf->priv;

	WARN_ON(!list_empty(&buffer->attachments));
	icp_hw_buffer_free(buffer);
}

/* No mmap/vmap operation and no fd is ever published to userspace. */
static const struct dma_buf_ops icp_hw_buffer_ops = {
	.attach = icp_hw_attach,
	.detach = icp_hw_detach,
	.map_dma_buf = icp_hw_map,
	.unmap_dma_buf = icp_hw_unmap,
	.begin_cpu_access = icp_hw_begin_cpu,
	.end_cpu_access = icp_hw_end_cpu,
	.release = icp_hw_release,
};

static struct dma_buf *icp_hw_buffer_alloc(size_t image_bytes)
{
	DEFINE_DMA_BUF_EXPORT_INFO(info);
	struct icp_hw_buffer *buffer;
	struct dma_buf *dmabuf;
	unsigned int pages, i;

	if (image_bytes != ICP_HW_TEST_IMAGE_BYTES)
		return ERR_PTR(-EINVAL);
	buffer = kzalloc(sizeof(*buffer), GFP_KERNEL);
	if (!buffer)
		return ERR_PTR(-ENOMEM);
	buffer->image_bytes = image_bytes;
	/* The API has no image offset; only a trailing guard is possible. */
	buffer->size = PAGE_ALIGN(image_bytes + PAGE_SIZE);
	pages = buffer->size / PAGE_SIZE;
	buffer->pages = kcalloc(pages, sizeof(*buffer->pages), GFP_KERNEL);
	if (!buffer->pages)
		goto nomem;
	for (i = 0; i < pages; i++) {
		buffer->pages[i] = alloc_page(GFP_KERNEL | __GFP_ZERO);
		if (!buffer->pages[i])
			goto nomem;
		buffer->num_pages++;
	}
	buffer->vaddr = vmap(buffer->pages, pages, VM_MAP, PAGE_KERNEL);
	if (!buffer->vaddr)
		goto nomem;
	mutex_init(&buffer->lock);
	INIT_LIST_HEAD(&buffer->attachments);
	info.ops = &icp_hw_buffer_ops;
	info.size = buffer->size;
	info.flags = O_RDWR;
	info.priv = buffer;
	dmabuf = dma_buf_export(&info);
	if (IS_ERR(dmabuf))
		icp_hw_buffer_free(buffer);
	return dmabuf;
nomem:
	icp_hw_buffer_free(buffer);
	return ERR_PTR(-ENOMEM);
}

static u8 icp_hw_pattern(unsigned int plane, unsigned int y, unsigned int x)
{
	if (!plane)
		return 16 + (x + 3 * y) % 220;
	return x & 1 ? 208 - y : 48 + y;
}

static int icp_hw_fill(struct dma_buf *dmabuf, bool input, u32 *checksum)
{
	struct icp_hw_buffer *buffer = dmabuf->priv;
	u8 *pixels = buffer->vaddr;
	unsigned int x, y;
	int ret;

	ret = dma_buf_begin_cpu_access(dmabuf, DMA_TO_DEVICE);
	if (ret)
		return ret;
	memset(pixels, ICP_HW_TEST_GUARD, buffer->size);
	if (input) {
		for (y = 0; y < ICP_HW_TEST_HEIGHT; y++)
			for (x = 0; x < ICP_HW_TEST_WIDTH; x++)
				pixels[y * ICP_HW_TEST_WIDTH + x] = icp_hw_pattern(0, y, x);
		pixels += ICP_HW_TEST_WIDTH * ICP_HW_TEST_HEIGHT;
		for (y = 0; y < ICP_HW_TEST_HEIGHT / 2; y++)
			for (x = 0; x < ICP_HW_TEST_WIDTH; x++)
				pixels[y * ICP_HW_TEST_WIDTH + x] = icp_hw_pattern(1, y, x);
	}
	*checksum = crc32_le(0, buffer->vaddr, buffer->image_bytes);
	return dma_buf_end_cpu_access(dmabuf, DMA_TO_DEVICE);
}

/* Called only inside a synchronized CPU interval after a successful frame. */
static int icp_hw_output_check(const struct icp_hw_buffer *buffer,
			       struct icp_hw_output_evidence *evidence)
{
	const u8 *pixels = buffer->vaddr;
	unsigned int plane, y, x, rows;
	int ret = 0;

	memset(evidence, 0, sizeof(*evidence));
	for (plane = 0; plane < ARRAY_SIZE(evidence->plane); plane++) {
		struct icp_hw_plane_evidence *stats = &evidence->plane[plane];

		rows = ICP_HW_TEST_HEIGHT / (plane ? 2 : 1);
		stats->crc = crc32_le(0, pixels, ICP_HW_TEST_WIDTH * rows);
		stats->minimum = U8_MAX;
		for (y = 0; y < rows; y++) {
			bool written = false;

			for (x = 0; x < ICP_HW_TEST_WIDTH; x++) {
				u8 value = pixels[y * ICP_HW_TEST_WIDTH + x];

				if (value != ICP_HW_TEST_GUARD) {
					stats->changed++;
					written = true;
				}
				stats->minimum = min(stats->minimum, value);
				stats->maximum = max(stats->maximum, value);
				stats->absolute_difference +=
					abs((int)value - icp_hw_pattern(plane, y, x));
				if (plane)
					stats->swapped_difference +=
						abs((int)value - icp_hw_pattern(plane, y, x ^ 1));
			}
			if (!written) {
				stats->unwritten_rows++;
				ret = -ENODATA;
			}
		}
		pixels += ICP_HW_TEST_WIDTH * rows;
	}
	evidence->valid = true;
	/* Differences are evidence, not an assumed bit-exact bypass oracle. */
	return ret;
}

static int icp_hw_check(struct dma_buf *dmabuf, bool input, u32 expected, u32 *checksum,
			struct icp_hw_output_evidence *evidence)
{
	struct icp_hw_buffer *buffer = dmabuf->priv;
	int ret, end_ret;

	ret = dma_buf_begin_cpu_access(dmabuf, DMA_FROM_DEVICE);
	if (ret)
		return ret;
	*checksum = crc32_le(0, buffer->vaddr, buffer->image_bytes);
	if (memchr_inv(buffer->vaddr + buffer->image_bytes, ICP_HW_TEST_GUARD,
		       buffer->size - buffer->image_bytes))
		ret = -EOVERFLOW;
	else if (input) {
		/* This checks the CPU view under the DMA_TO_DEVICE input contract.
		 * It cannot prove absence of illegal writes hidden by CPU caches.
		 */
		if (*checksum != expected)
			ret = -EILSEQ;
	} else {
		ret = icp_hw_output_check(buffer, evidence);
	}
	end_ret = dma_buf_end_cpu_access(dmabuf, DMA_FROM_DEVICE);
	return ret ?: end_ret;
}

struct icp_hw_test_ops {
	int (*create)(struct device *provider, const atomic_t *cancelled,
		      struct icp_ipe_session **session);
	int (*configure)(struct icp_ipe_session *session, const struct icp_ipe_config *config,
			 struct icp_ipe_requirements *requirements);
	int (*process)(struct icp_ipe_session *session, struct dma_buf *input,
		       struct dma_buf *output, u32 request_id, struct icp_ipe_process_status *status);
	int (*destroy)(struct icp_ipe_session *session);
};

static const struct icp_hw_test_ops icp_hw_test_real_ops = {
	.create = icp_hw_test_session_create,
	.configure = icp_ipe_session_configure,
	.process = icp_ipe_session_process,
	.destroy = icp_ipe_session_destroy,
};

struct icp_hw_test {
	struct device *provider;
	const struct icp_hw_test_ops *ops;
	atomic_t cancelled;
	struct dma_buf *image[2];
	struct icp_ipe_process_status status;
	int error, destroy_error;
	u32 checksum[2];
	struct icp_hw_output_evidence output;
};

static DEFINE_MUTEX(icp_hw_test_lock);
static struct icp_hw_test *icp_hw_test_owner;
static bool icp_hw_test_attempted;

static bool icp_hw_must_retain(const struct icp_ipe_process_status *status,
			       int process_error, int destroy_error)
{
	/* An abort/destroy ACK cannot overrule an uncertain image-engine DMA. */
	return status->dma_uncertain || destroy_error ||
	       (!process_error && (!status->frame_completed || status->dma_retained));
}

static bool icp_hw_can_inspect(const struct icp_ipe_process_status *status, int error)
{
	return !error && status->frame_completed && !status->dma_retained && !status->dma_uncertain;
}

static bool icp_hw_test_run(struct icp_hw_test *test)
{
	const struct icp_ipe_config config = {
		.width = ICP_HW_TEST_WIDTH, .height = ICP_HW_TEST_HEIGHT, .stride = ICP_HW_TEST_WIDTH,
	};
	struct icp_ipe_requirements requirements;
	struct icp_ipe_session *session = NULL;
	u32 before[2];
	int ret, process_error = -ECANCELED;
	unsigned int i;

	test->error = -ECANCELED;
	if (atomic_read(&test->cancelled))
		return false;
	for (i = 0; i < ARRAY_SIZE(test->image); i++) {
		test->image[i] = icp_hw_buffer_alloc(ICP_HW_TEST_IMAGE_BYTES);
		if (IS_ERR(test->image[i])) {
			test->error = PTR_ERR(test->image[i]);
			test->image[i] = NULL;
			goto put_images;
		}
		ret = icp_hw_fill(test->image[i], !i, &before[i]);
		if (ret) {
			test->error = ret;
			goto put_images;
		}
	}
	if (atomic_read(&test->cancelled))
		goto put_images;
	/* These APIs recheck drvdata/removal while holding provider device_lock.
	 * A device reference alone does not preserve resources after unbind.
	 */
	ret = test->ops->create(test->provider, &test->cancelled, &session);
	if (ret) {
		test->error = ret;
		goto put_images;
	}
	if (atomic_read(&test->cancelled))
		goto destroy;
	ret = test->ops->configure(session, &config, &requirements);
	if (ret) {
		test->error = ret;
		goto destroy;
	}
	if (atomic_read(&test->cancelled))
		goto destroy;
	process_error = test->ops->process(session, test->image[0], test->image[1], 1, &test->status);
	test->error = process_error;
	if (icp_hw_can_inspect(&test->status, process_error) && !atomic_read(&test->cancelled)) {
		for (i = 0; i < ARRAY_SIZE(test->image); i++) {
			ret = icp_hw_check(test->image[i], !i, before[i], &test->checksum[i],
					  i ? &test->output : NULL);
			test->error = test->error ?: ret;
		}
	} else if (!process_error) {
		test->error = icp_hw_can_inspect(&test->status, process_error) ? -ECANCELED : -EPROTO;
	}
destroy:
	/* Consumes the handle even on failure. Never race another session call. */
	test->destroy_error = test->ops->destroy(session);
	if (icp_hw_must_retain(&test->status, process_error, test->destroy_error))
		return true;
put_images:
	for (i = 0; i < ARRAY_SIZE(test->image); i++) {
		if (test->image[i])
			dma_buf_put(test->image[i]);
		test->image[i] = NULL;
	}
	return false;
}

static int icp_hw_test_thread(void *data)
{
	struct icp_hw_test *test = data;
	bool retained;

	retained = icp_hw_test_run(test);
	if (retained) {
		/* Exported images pin this module; keep the private client owner too.
		 * No CPU inspection, file descriptor or reusable userspace image exists.
		 */
		dev_crit(test->provider, "private IPE smoke failed (%d, destroy %d); retaining private images until cold reset\n",
			 test->error, test->destroy_error);
	} else {
		unsigned int i;

		dev_info(test->provider,
			 "private IPE 128x96 smoke: error %d, destroy %d, completed %u, CPU-view CRC32 input %08x output %08x; image quality unqualified\n",
			 test->error, test->destroy_error, test->status.frame_completed,
			 test->checksum[0], test->checksum[1]);
		if (test->output.valid)
			for (i = 0; i < ARRAY_SIZE(test->output.plane); i++) {
				const struct icp_hw_plane_evidence *p = &test->output.plane[i];

				dev_info(test->provider,
					 "IPE %s: changed %u, unwritten rows %u, range %u..%u, CRC32 %08x, absolute difference %llu, swapped difference %llu\n",
					 i ? "UV" : "Y", p->changed, p->unwritten_rows,
					 p->minimum, p->maximum, p->crc,
					 p->absolute_difference, p->swapped_difference);
			}
		mutex_lock(&icp_hw_test_lock);
		icp_hw_test_owner = NULL;
		mutex_unlock(&icp_hw_test_lock);
		put_device(test->provider);
		kfree(test);
	}
	module_put_and_kthread_exit(0);
}

/*
 * Private bring-up job node, debugfs qcom-icp/ipe-job, created with hw_test=1.
 * Each ioctl runs one IPE frame in its own session on caller-supplied linear
 * NV12 DMA-BUFs (32-byte aligned stride from the width up to ALIGN(width, 64),
 * CbCr plane right after Y), with the optional IQ stages of struct icp_ipe_iq
 * in its field order. This is not a uAPI; the layout is mirrored only by the
 * evidence tools. A failed frame
 * with uncertain DMA keeps its own buffer references, as for the smoke client.
 */
struct icp_hw_job {
	__s32 input_fd;
	__s32 output_fd;
	__u32 width;
	__u32 height;
	__u32 stride;
	__u32 flags;
	__u32 status;
	__u32 reserved;
	__u64 duration_ns;
	/* icp_ipe_ccm: coefficient[3][3] row-major, then offset[3]; q_factor 0 */
	__s16 ccm[12];
	/* icp_ipe_cst: coefficient[3][3], input_offset[3], output_offset[3], */
	/* clamp_min[3], clamp_max[3] */
	__s16 cst[21];
	/* icp_ipe_cv: luma[3], luma_offset, a[2], b[2], c[2], d[2], kcb, kcr */
	__s16 cv[14];
	/* icp_ipe_glut: knot[3][257] */
	__u16 glut[3][ICP_IPE_GLUT_KNOTS];
	__u16 padding[2];
};

#define ICP_HW_JOB_CCM		BIT(0)
#define ICP_HW_JOB_CST		BIT(1)
#define ICP_HW_JOB_CV		BIT(2)
#define ICP_HW_JOB_GLUT		BIT(3)
#define ICP_HW_JOB_IQ		GENMASK(3, 0)
#define ICP_HW_JOB_COMPLETED	BIT(0)
#define ICP_HW_JOB_RETAINED	BIT(1)
#define ICP_HW_JOB_UNCERTAIN	BIT(2)
#define ICP_HW_JOB_RUN		_IOWR('I', 0x41, struct icp_hw_job)

static_assert(sizeof(struct icp_hw_job) == 1680);

static DEFINE_MUTEX(icp_hw_job_lock);
static struct device *icp_hw_job_provider;
static struct dentry *icp_hw_job_dir;

static int icp_hw_job_run(struct device *provider, struct icp_hw_job *job,
			  struct dma_buf *input, struct dma_buf *output)
{
	const struct icp_ipe_config config = {
		.width = job->width, .height = job->height, .stride = job->stride,
	};
	struct icp_ipe_process_status status = {};
	struct icp_ipe_requirements requirements;
	struct icp_ipe_session *session;
	struct icp_ipe_iq *iq = NULL;
	unsigned int i;
	ktime_t start;
	int ret, destroy_ret;

	if (job->flags & ICP_HW_JOB_IQ) {
		iq = kzalloc_obj(*iq);
		if (!iq)
			return -ENOMEM;
		iq->ccm_enable = job->flags & ICP_HW_JOB_CCM;
		iq->cst_enable = job->flags & ICP_HW_JOB_CST;
		iq->cv_enable = job->flags & ICP_HW_JOB_CV;
		iq->glut_enable = job->flags & ICP_HW_JOB_GLUT;
		for (i = 0; i < 9; i++) {
			iq->ccm.coefficient[i / 3][i % 3] = job->ccm[i];
			iq->cst.coefficient[i / 3][i % 3] = job->cst[i];
		}
		for (i = 0; i < 3; i++) {
			iq->ccm.offset[i] = job->ccm[9 + i];
			iq->cst.input_offset[i] = job->cst[9 + i];
			iq->cst.output_offset[i] = job->cst[12 + i];
			iq->cst.clamp_min[i] = job->cst[15 + i];
			iq->cst.clamp_max[i] = job->cst[18 + i];
			iq->cv.luma[i] = job->cv[i];
		}
		iq->cv.luma_offset = job->cv[3];
		for (i = 0; i < 2; i++) {
			iq->cv.a[i] = job->cv[4 + i];
			iq->cv.b[i] = job->cv[6 + i];
			iq->cv.c[i] = job->cv[8 + i];
			iq->cv.d[i] = job->cv[10 + i];
		}
		iq->cv.kcb = job->cv[12];
		iq->cv.kcr = job->cv[13];
		memcpy(iq->glut.knot, job->glut, sizeof(iq->glut.knot));
	}
	ret = icp_hw_test_session_create(provider, NULL, &session);
	if (ret)
		goto free;
	ret = icp_ipe_session_configure(session, &config, &requirements);
	if (!ret) {
		start = ktime_get();
		ret = icp_ipe_session_process_iq(session, input, output, iq, 1, &status);
		job->duration_ns = ktime_to_ns(ktime_sub(ktime_get(), start));
	}
	destroy_ret = icp_ipe_session_destroy(session);
	job->status = (status.frame_completed ? ICP_HW_JOB_COMPLETED : 0) |
		      (status.dma_retained ? ICP_HW_JOB_RETAINED : 0) |
		      (status.dma_uncertain ? ICP_HW_JOB_UNCERTAIN : 0);
	ret = ret ?: destroy_ret;
free:
	kfree(iq);
	return ret;
}

static long icp_hw_job_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct dma_buf *input, *output;
	struct device *provider;
	struct icp_hw_job *job;
	int ret;

	if (cmd != ICP_HW_JOB_RUN)
		return -ENOTTY;
	job = memdup_user((void __user *)arg, sizeof(*job));
	if (IS_ERR(job))
		return PTR_ERR(job);
	ret = -EINVAL;
	if (job->flags & ~ICP_HW_JOB_IQ || job->reserved)
		goto free;
	job->status = 0;
	job->duration_ns = 0;
	/* Never hold the job lock across session calls: remove holds the device lock. */
	mutex_lock(&icp_hw_job_lock);
	provider = get_device(icp_hw_job_provider);
	mutex_unlock(&icp_hw_job_lock);
	ret = -ENODEV;
	if (!provider)
		goto free;
	input = dma_buf_get(job->input_fd);
	if (IS_ERR(input)) {
		ret = PTR_ERR(input);
		goto put_provider;
	}
	output = dma_buf_get(job->output_fd);
	if (IS_ERR(output)) {
		ret = PTR_ERR(output);
		goto put_input;
	}
	ret = icp_hw_job_run(provider, job, input, output);
	if (copy_to_user((void __user *)arg, job, sizeof(*job)))
		ret = ret ?: -EFAULT;
	dma_buf_put(output);
put_input:
	dma_buf_put(input);
put_provider:
	put_device(provider);
free:
	kfree(job);
	return ret;
}

static const struct file_operations icp_hw_job_fops = {
	.owner = THIS_MODULE,
	.open = nonseekable_open,
	.unlocked_ioctl = icp_hw_job_ioctl,
};

static void icp_hw_job_publish(struct device *provider)
{
	mutex_lock(&icp_hw_job_lock);
	put_device(icp_hw_job_provider);
	icp_hw_job_provider = get_device(provider);
	if (!icp_hw_job_dir) {
		icp_hw_job_dir = debugfs_create_dir("qcom-icp", NULL);
		debugfs_create_file("ipe-job", 0600, icp_hw_job_dir, NULL, &icp_hw_job_fops);
	}
	mutex_unlock(&icp_hw_job_lock);
}

void icp_hw_test_exit(void)
{
	debugfs_remove_recursive(icp_hw_job_dir);
	put_device(icp_hw_job_provider);
}

void icp_hw_test_start(struct device *provider)
{
	struct icp_hw_test *test;
	struct task_struct *task;

	if (!hw_test)
		return;
	icp_hw_job_publish(provider);
	test = kzalloc(sizeof(*test), GFP_KERNEL);
	if (!test) {
		dev_err(provider, "could not allocate private IPE smoke owner\n");
		return;
	}
	mutex_lock(&icp_hw_test_lock);
	if (icp_hw_test_attempted || !try_module_get(THIS_MODULE))
		goto free;
	icp_hw_test_attempted = true;
	test->provider = get_device(provider);
	test->ops = &icp_hw_test_real_ops;
	atomic_set(&test->cancelled, 0);
	icp_hw_test_owner = test;
	/* The thread may wait for probe's device lock; it must never be joined
	 * from remove/shutdown while driver core holds that same lock.
	 */
	task = kthread_run(icp_hw_test_thread, test, "icp-hw-smoke");
	if (IS_ERR(task)) {
		dev_err(provider, "could not start private IPE smoke thread: %ld\n", PTR_ERR(task));
		icp_hw_test_owner = NULL;
		put_device(provider);
		module_put(THIS_MODULE);
		goto free;
	}
	mutex_unlock(&icp_hw_test_lock);
	return;
free:
	mutex_unlock(&icp_hw_test_lock);
	kfree(test);
}

void icp_hw_test_cancel(struct device *provider)
{
	mutex_lock(&icp_hw_job_lock);
	if (icp_hw_job_provider == provider) {
		put_device(icp_hw_job_provider);
		icp_hw_job_provider = NULL;
	}
	mutex_unlock(&icp_hw_job_lock);
	mutex_lock(&icp_hw_test_lock);
	if (icp_hw_test_owner && icp_hw_test_owner->provider == provider)
		atomic_set(&icp_hw_test_owner->cancelled, 1);
	mutex_unlock(&icp_hw_test_lock);
}

MODULE_IMPORT_NS("DMA_BUF");

#if IS_ENABLED(CONFIG_VIDEO_QCOM_ICP_KUNIT_TEST)
#include "icp-hw-test-kunit.c"
#endif
