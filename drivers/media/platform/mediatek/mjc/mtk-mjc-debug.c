// SPDX-License-Identifier: GPL-2.0-only
/*
 * Optional controlled MT6797 MJC hardware-test front end.
 *
 * This intentionally is not a stable userspace ABI or a V4L2 mem2mem driver.
 * It exists to replay a recovered MJC register program against bounded,
 * kernel-owned DMA buffers while developing the userspace integration.
 */

#include <linux/compat.h>
#include <linux/dma-mapping.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/uaccess.h>

#include "mtk-mjc-core.h"
#include "mtk-mjc-program.h"

struct mtk_mjc_test_job {
	struct mtk_mjc_test_run run;
	struct mtk_mjc_test_write *writes;
	struct mtk_mjc_test_buffer *buffers;
	struct mtk_mjc_dma_buffer dma[MTK_MJC_TEST_MAX_BUFFERS];
	void *cpu[MTK_MJC_TEST_MAX_BUFFERS];
	u32 *values;
};

static void mtk_mjc_test_job_free(struct mtk_mjc_dev *mjc,
				  struct mtk_mjc_test_job *job)
{
	u32 i;

	for (i = 0; i < job->run.buffer_count &&
	     i < MTK_MJC_TEST_MAX_BUFFERS; i++) {
		if (job->cpu[i])
			dma_free_coherent(mjc->dev, job->dma[i].size,
					  job->cpu[i], job->dma[i].addr);
	}
	kfree(job->values);
	kfree(job->buffers);
	kfree(job->writes);
	kfree(job);
}

static int mtk_mjc_test_alloc_buffers(struct mtk_mjc_dev *mjc,
				      struct mtk_mjc_test_job *job)
{
	u32 i;

	for (i = 0; i < job->run.buffer_count; i++) {
		const struct mtk_mjc_test_buffer *buffer = &job->buffers[i];

		job->dma[i].size = buffer->size;
		job->cpu[i] = dma_alloc_coherent(mjc->dev, buffer->size,
						 &job->dma[i].addr, GFP_KERNEL);
		if (!job->cpu[i])
			return -ENOMEM;

		/* Never expose previous kernel output to an OUTPUT-only client. */
		memset(job->cpu[i], 0, buffer->size);
		if (buffer->flags & MTK_MJC_TEST_BUFFER_INPUT) {
			if (copy_from_user(job->cpu[i],
					   u64_to_user_ptr(buffer->data),
					   buffer->size))
				return -EFAULT;
		}
	}

	return 0;
}

static int mtk_mjc_test_read_output(struct mtk_mjc_test_job *job)
{
	u32 i;

	for (i = 0; i < job->run.buffer_count; i++) {
		const struct mtk_mjc_test_buffer *buffer = &job->buffers[i];

		if ((buffer->flags & MTK_MJC_TEST_BUFFER_OUTPUT) &&
		    copy_to_user(u64_to_user_ptr(buffer->data), job->cpu[i],
				 buffer->size))
			return -EFAULT;
	}

	return 0;
}

static long mtk_mjc_test_run_ioctl(struct mtk_mjc_dev *mjc,
				   void __user *arg)
{
	struct mtk_mjc_test_job *job;
	int ret;

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;

	job = kzalloc_obj(*job);
	if (!job)
		return -ENOMEM;

	if (copy_from_user(&job->run, arg, sizeof(job->run))) {
		ret = -EFAULT;
		goto out;
	}

	ret = mtk_mjc_validate_run(&job->run, mjc->reg.size);
	if (ret)
		goto out;

	job->writes = memdup_user(u64_to_user_ptr(job->run.writes),
				  job->run.write_count * sizeof(*job->writes));
	if (IS_ERR(job->writes)) {
		ret = PTR_ERR(job->writes);
		job->writes = NULL;
		goto out;
	}

	if (job->run.buffer_count) {
		job->buffers = memdup_user(
			u64_to_user_ptr(job->run.buffers),
			job->run.buffer_count * sizeof(*job->buffers));
		if (IS_ERR(job->buffers)) {
			ret = PTR_ERR(job->buffers);
			job->buffers = NULL;
			goto out;
		}
	}

	ret = mtk_mjc_validate_writes(job->writes, job->run.write_count,
				     mjc->reg.size);
	if (ret)
		goto out;
	ret = mtk_mjc_validate_buffers(job->buffers, job->run.buffer_count);
	if (ret)
		goto out;

	job->values = kcalloc(job->run.write_count, sizeof(*job->values),
			      GFP_KERNEL);
	if (!job->values) {
		ret = -ENOMEM;
		goto out;
	}

	ret = mtk_mjc_test_alloc_buffers(mjc, job);
	if (ret)
		goto out;

	ret = mtk_mjc_resolve_writes(job->writes, job->dma,
				     job->run.buffer_count,
				     job->run.write_count, job->values);
	if (ret)
		goto out;

	ret = mtk_mjc_submit(mjc, job->writes, job->values,
			     job->run.write_count,
			     job->run.flags & MTK_MJC_TEST_WAIT_ENGINE_IRQ,
			     job->run.timeout_ms);
	if (!ret)
		ret = mtk_mjc_test_read_output(job);

out:
	mtk_mjc_test_job_free(mjc, job);
	return ret;
}

static long mtk_mjc_test_ioctl(struct file *file, unsigned int cmd,
			       unsigned long arg)
{
	struct mtk_mjc_dev *mjc = file->private_data;

	if (cmd != MTK_MJC_TEST_IOC_RUN)
		return -ENOTTY;

	return mtk_mjc_test_run_ioctl(mjc, (void __user *)arg);
}

static int mtk_mjc_test_open(struct inode *inode, struct file *file)
{
	struct mtk_mjc_dev *mjc = container_of(file->private_data,
					       struct mtk_mjc_dev, test_misc);

	if (!capable(CAP_SYS_ADMIN))
		return -EPERM;
	file->private_data = mjc;

	return nonseekable_open(inode, file);
}

static const struct file_operations mtk_mjc_test_fops = {
	.owner = THIS_MODULE,
	.open = mtk_mjc_test_open,
	.unlocked_ioctl = mtk_mjc_test_ioctl,
#ifdef CONFIG_COMPAT
	.compat_ioctl = compat_ptr_ioctl,
#endif
	.llseek = noop_llseek,
};

int mtk_mjc_debug_register(struct mtk_mjc_dev *mjc)
{
	mjc->test_misc.minor = MISC_DYNAMIC_MINOR;
	mjc->test_misc.name = "mt6797-mjc-test";
	mjc->test_misc.fops = &mtk_mjc_test_fops;
	mjc->test_misc.parent = mjc->dev;
	mjc->test_misc.mode = 0600;

	return misc_register(&mjc->test_misc);
}

void mtk_mjc_debug_unregister(struct mtk_mjc_dev *mjc)
{
	if (mjc->test_misc.fops)
		misc_deregister(&mjc->test_misc);
}
