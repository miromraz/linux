// SPDX-License-Identifier: GPL-2.0-only
/* The actual outstanding-command dispatcher, without hardware access. */
#include <kunit/test.h>
#include <kunit/device.h>
#include <linux/dma-buf.h>
#include <linux/dma-map-ops.h>
#include <linux/file.h>
#include <linux/kthread.h>
#include <linux/unaligned.h>

enum icp_session_test_failure {
	ICP_TEST_NONE,
	ICP_TEST_REMOTE_ERROR,
	ICP_TEST_PAYLOAD_ERROR,
	ICP_TEST_SHORT_REPLY,
	ICP_TEST_TIMEOUT,
	ICP_TEST_WATCHDOG,
};

struct icp_process_test_image {
	struct dma_buf *caller;
	u32 iova, size;
	unsigned int attached, detached, mapped, unmapped, released;
};

struct icp_session_test_context {
	struct icp_a5 icp;
	struct task_struct *responder;
	unsigned int commands, allocations, releases, stale_replies;
	u32 opcodes[96], types[96];
	u32 map_iova[32], map_size[32], unmap_iova[32], unmap_size[32];
	unsigned int maps, unmaps, frames, work_allocations, work_frees;
	u32 next_dma, full_on_map;
	bool ring_full, stale_frame;
	int dma_error;
	struct { void *cpu; dma_addr_t dma; size_t size; } work[8];
	struct icp_process_test_image image[2];
	u32 frame_request, mf_iova, mf_last;
	u32 next_handle, handle_type, fail_opcode;
	enum icp_session_test_failure failure;
	struct completion held_frame;
	u8 held[80];
	unsigned int held_bytes;
	bool hold_frame;
	bool stale_first, fail_alloc, fail_release;
	int responder_error;
	unsigned int pm_suspends;
	int pm_suspend_error;
};

static bool icp_session_test_frame(struct icp_session_test_context *ctx, u32 iova);
static bool icp_session_test_bps_frame(struct icp_session_test_context *ctx, u32 iova);

static int icp_session_test_alloc(struct icp_a5 *icp, struct icp_config_buffer *buffer)
{
	struct icp_session_test_context *ctx = container_of(icp, typeof(*ctx), icp);

	if (ctx->fail_alloc)
		return -ENOMEM;
	buffer->cpu = kzalloc(PAGE_SIZE, GFP_KERNEL);
	if (!buffer->cpu)
		return -ENOMEM;
	buffer->size = PAGE_SIZE;
	buffer->iova = ICP_IMAGE_IOVA + ctx->allocations++ * PAGE_SIZE;
	return 0;
}

static int icp_session_test_release(struct icp_a5 *icp, struct icp_config_buffer *buffer)
{
	struct icp_session_test_context *ctx = container_of(icp, typeof(*ctx), icp);

	if (!buffer->cpu)
		return 0;
	if (ctx->fail_release)
		return -EIO;
	kfree(buffer->cpu);
	memset(buffer, 0, sizeof(*buffer));
	ctx->releases++;
	return 0;
}

static const struct icp_config_buffer_ops icp_session_test_buffer_ops = {
	.alloc = icp_session_test_alloc,
	.release = icp_session_test_release,
};

/* Read actual published ring commands and feed independent Pixel wire replies. */
/* Record one region of a MAP or UNMAP command; false when it is malformed. */
static bool icp_session_test_map(struct icp_session_test_context *ctx, u32 opcode,
				 u32 iova, u32 size)
{
	if (iova < ICP_IMAGE_IOVA || iova % PAGE_SIZE || !size || size % PAGE_SIZE ||
	    (u64)iova + size > (u64)ICP_IMAGE_IOVA + ICP_IMAGE_SIZE)
		return false;
	if (opcode == ICP_HFI_OP_MEM_MAP) {
		if (ctx->maps == ARRAY_SIZE(ctx->map_iova))
			return false;
		ctx->map_iova[ctx->maps] = iova;
		ctx->map_size[ctx->maps++] = size;
	} else {
		if (ctx->unmaps == ARRAY_SIZE(ctx->unmap_iova))
			return false;
		ctx->unmap_iova[ctx->unmaps] = iova;
		ctx->unmap_size[ctx->unmaps++] = size;
	}
	return true;
}

static int icp_session_test_responder(void *data)
{
	struct icp_session_test_context *ctx = data;
	struct icp_a5 *icp = &ctx->icp;
	__le32 command[9 + ICP_HFI_MEM_MAP_WORDS(ICP_IPE_JOB_MAX_REGIONS)];
	u8 reply[72];
	u32 type, opcode, bytes, reply_type;
	u64 cookie1, cookie2;
	bool async;
	int words, i;

	while (!kthread_should_stop()) {
		if (READ_ONCE(ctx->ring_full)) {
			usleep_range(100, 200);
			continue;
		}
		words = icp_hfi_read(&icp->queues->q[ICP_HFI_Q_CMD],
			icp->shared + ICP_CMD_OFF, ICP_CMD_WORDS, command, ARRAY_SIZE(command));
		if (!words) {
			usleep_range(100, 200);
			continue;
		}
		if (words < 0) {
			ctx->responder_error = words;
			icp_fail(icp, words);
			break;
		}
		type = le32_to_cpu(command[1]);
		memset(reply, 0, sizeof(reply));
		async = false;
		cookie1 = 0;
		cookie2 = 0;
		if (type == ICP_HFI_CMD_SYS_INIT) {
			if (words != 2 || ctx->commands)
				goto bad_command;
			opcode = type;
			bytes = 56;
			reply_type = ICP_HFI_MSG_SYS_INIT_DONE;
			put_unaligned_le32(1, reply + 12);
			put_unaligned_le32(4, reply + 16);
			put_unaligned_le32(0x01000034, reply + 20);
		} else if (type == ICP_HFI_CMD_SYS_SET_PROPERTY) {
			if (words < 5 || le32_to_cpu(command[2]) != 1)
				goto bad_command;
			opcode = le32_to_cpu(command[3]);
			if (ctx->commands == 1) {
				if (words != 6 || opcode != 2 || le32_to_cpu(command[4]) != 0x73 ||
				    le32_to_cpu(command[5]) != 0x1cf)
					goto bad_command;
			} else if (ctx->commands == 2) {
				/* No hang dump: it crashes the firmware over our MEM_MAPs. */
				if (words != 5 || opcode != 8 || command[4])
					goto bad_command;
			} else if (ctx->commands == 3) {
				if (words != 6 || opcode != 5 || command[4] ||
				    le32_to_cpu(command[5]) != 0x30001)
					goto bad_command;
			} else {
				goto bad_command;
			}
			ctx->types[ctx->commands] = type;
			ctx->opcodes[ctx->commands++] = opcode;
			continue; /* SET_PROPERTY has no individual completion. */
		} else if (type == ICP_HFI_CMD_SYS_PING) {
			if (words != 4 || ctx->commands != 4)
				goto bad_command;
			opcode = type;
			bytes = 16;
			reply_type = ICP_HFI_MSG_SYS_PING_ACK;
			cookie1 = get_unaligned_le64((u8 *)command + 8);
			if (!cookie1)
				goto bad_command;
			put_unaligned_le64(cookie1, reply + 8);
		} else if (type == ICP_HFI_CMD_SYS_PC_PREP) {
			opcode = type;
			bytes = sizeof(struct icp_hfi_msg_pc_prep_done);
			reply_type = ICP_HFI_MSG_SYS_PC_PREP_DONE;
		} else if (type == ICP_HFI_CMD_IPEBPS_CREATE_HANDLE) {
			async = true;
			ctx->handle_type = le32_to_cpu(command[2]);
			if (words != 7 || (ctx->handle_type != ICP_HFI_HANDLE_IPE_RT &&
					   ctx->handle_type != ICP_HFI_HANDLE_IPE_NON_RT &&
					   ctx->handle_type != ICP_HFI_HANDLE_BPS))
				goto bad_command;
			opcode = 0;
			cookie1 = get_unaligned_le64((u8 *)command + 12);
			cookie2 = get_unaligned_le64((u8 *)command + 20);
			bytes = 32;
			reply_type = ICP_HFI_MSG_IPEBPS_CREATE_HANDLE_ACK;
			put_unaligned_le32(++ctx->next_handle, reply + 12);
			put_unaligned_le64(cookie1, reply + 16);
			put_unaligned_le64(cookie2, reply + 24);
		} else {
			async = true;
			if (words < 10 || le32_to_cpu(command[7]) != 1 || !command[8])
				goto bad_command;
			opcode = le32_to_cpu(command[2]);
			cookie1 = get_unaligned_le64((u8 *)command + 12);
			cookie2 = get_unaligned_le64((u8 *)command + 20);
			if (opcode == ICP_HFI_OP_IPE_CONFIG_IO) {
				if (words != 10 || type != ICP_HFI_CMD_IPEBPS_ASYNC_INDIRECT ||
				    le32_to_cpu(command[9]) < ICP_IMAGE_IOVA)
					goto bad_command;
				bytes = 56;
				reply_type = ICP_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK;
				put_unaligned_le32(123456, reply + 36);
				put_unaligned_le32(765432, reply + 40);
			} else if (opcode == ICP_HFI_OP_IPE_FRAME_PROCESS) {
				if (words != 10 || type != ICP_HFI_CMD_IPEBPS_ASYNC_INDIRECT ||
				    !icp_session_test_frame(ctx, le32_to_cpu(command[9])))
					goto bad_command;
				ctx->frames++;
				bytes = 72;
				reply_type = ICP_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK;
				put_unaligned_le32(0xabadcafe, reply + 60);
			} else if (opcode == ICP_HFI_OP_BPS_CONFIG_IO) {
				if (words != 10 || type != ICP_HFI_CMD_IPEBPS_ASYNC_INDIRECT ||
				    le32_to_cpu(command[9]) < ICP_IMAGE_IOVA)
					goto bad_command;
				bytes = 48;
				reply_type = ICP_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK;
				put_unaligned_le32(160416, reply + 36);
			} else if (opcode == ICP_HFI_OP_BPS_FRAME_PROCESS) {
				if (words != 10 || type != ICP_HFI_CMD_IPEBPS_ASYNC_INDIRECT ||
				    !icp_session_test_bps_frame(ctx, le32_to_cpu(command[9])))
					goto bad_command;
				ctx->frames++;
				bytes = 56;
				reply_type = ICP_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK;
			} else {
				if (type != ICP_HFI_CMD_IPEBPS_ASYNC_DIRECT)
					goto bad_command;
				reply_type = ICP_HFI_MSG_IPEBPS_ASYNC_DIRECT_ACK;
				if (opcode == ICP_HFI_OP_MEM_MAP || opcode == ICP_HFI_OP_MEM_UNMAP) {
					if (words < 14 || command[9] || command[10] ||
					    words != 12 + 2 * le32_to_cpu(command[11]))
						goto bad_command;
					for (i = 12; i < words; i += 2)
						if (!icp_session_test_map(ctx, opcode,
									  le32_to_cpu(command[i]),
									  le32_to_cpu(command[i + 1])))
							goto bad_command;
					bytes = 44;
				} else if (opcode == ICP_HFI_OP_IPE_ABORT ||
					   opcode == ICP_HFI_OP_BPS_ABORT) {
					if (words != 13 || command[9] || command[10] ||
					    command[11] || command[12])
						goto bad_command;
					bytes = 48;
				} else if (opcode == ICP_HFI_OP_IPE_DESTROY ||
					   opcode == ICP_HFI_OP_BPS_DESTROY) {
					if (words != 11 || command[9] || command[10])
						goto bad_command;
					bytes = 48;
				} else {
					goto bad_command;
				}
			}
			put_unaligned_le32(opcode, reply + 8);
			put_unaligned_le64(cookie1, reply + 12);
			put_unaligned_le64(cookie2, reply + 20);
		}
		if ((async && (!cookie1 || !cookie2)) || ctx->commands >= ARRAY_SIZE(ctx->opcodes))
			goto bad_command;
		ctx->types[ctx->commands] = type;
		ctx->opcodes[ctx->commands++] = opcode;
		put_unaligned_le32(bytes, reply);
		put_unaligned_le32(reply_type, reply + 4);
		if (async && (ctx->stale_first ||
		    (ctx->stale_frame && opcode == ICP_HFI_OP_IPE_FRAME_PROCESS))) {
			unsigned int offset = opcode ? 20 : 24;

			put_unaligned_le64(cookie2 - 1, reply + offset);
			icp_receive(icp, reply, bytes);
			if (list_empty_careful(&icp->waiters))
				goto bad_command;
			ctx->stale_replies++;
			put_unaligned_le64(cookie2, reply + offset);
		}
		if (opcode == ctx->fail_opcode) {
			if (ctx->failure == ICP_TEST_TIMEOUT)
				continue;
			if (ctx->failure == ICP_TEST_WATCHDOG) {
				icp_fail(icp, -EIO);
				continue;
			}
			if (ctx->failure == ICP_TEST_REMOTE_ERROR)
				put_unaligned_le32(1, reply + (opcode ? 28 : 8));
			if (ctx->failure == ICP_TEST_PAYLOAD_ERROR)
				put_unaligned_le32(opcode == ICP_HFI_OP_IPE_FRAME_PROCESS ? 0xa0005 : 1,
						   reply + 32);
			if (ctx->failure == ICP_TEST_SHORT_REPLY) {
				bytes -= 4;
				put_unaligned_le32(bytes, reply);
			}
		}
		if (opcode == ICP_HFI_OP_MEM_MAP && ctx->full_on_map == ctx->maps) {
			struct icp_hfi_qhdr *queue = &icp->queues->q[ICP_HFI_Q_CMD];
			u32 write = le32_to_cpu(READ_ONCE(queue->write_idx));

			/* Park the fake consumer with one free word before FRAME publish. */
			WRITE_ONCE(queue->read_idx, cpu_to_le32((write + 1) % ICP_CMD_WORDS));
			WRITE_ONCE(ctx->ring_full, true);
		}
		if (ctx->hold_frame && opcode == ICP_HFI_OP_IPE_FRAME_PROCESS) {
			memcpy(ctx->held, reply, bytes);
			ctx->held_bytes = bytes;
			complete(&ctx->held_frame);
			continue;
		}
		icp_receive(icp, reply, bytes);
	}
	return 0;

bad_command:
	ctx->responder_error = -EINVAL;
	icp_fail(icp, -EINVAL);
	return -EINVAL;
}

static void icp_session_test_exit(void *data)
{
	struct icp_session_test_context *ctx = data;
	struct icp_a5 *icp = &ctx->icp;
	struct icp_ipe_session *session;
	unsigned int i;

	if (ctx->responder)
		kthread_stop(ctx->responder);
	for (i = 0; i < ARRAY_SIZE(ctx->image); i++)
		if (ctx->image[i].caller) {
			dma_buf_put(ctx->image[i].caller);
			ctx->image[i].caller = NULL;
		}
	ctx->fail_release = false;
	while (!list_empty(&icp->sessions)) {
		session = list_first_entry(&icp->sessions, struct icp_ipe_session, list);
		if (session->pm_held)
			pm_runtime_put_noidle(icp->dev);
		/* Test-only independent STOP boundary: no engine or DMA was run. */
		session->frame_submitted = false;
		icp_ipe_job_release(session->job);
		session->job = NULL;
		icp_bps_release(session);
		icp_session_test_release(icp, &session->config);
		icp_session_free(session);
	}
	pm_runtime_disable(icp->dev);
	while (atomic_read(&icp->dev->power.usage_count) > 0)
		pm_runtime_put_noidle(icp->dev);
	pm_runtime_set_suspended(icp->dev);
	if (icp->context) {
		platform_device_unregister(icp->context);
		icp->context = NULL;
	}
	flush_delayed_fput();
}

static struct icp_session_test_context *icp_session_test_init(struct kunit *test)
{
	static const u32 start[] = { ICP_SHARED_IOVA + ICP_CMD_OFF,
		ICP_SHARED_IOVA + ICP_MSG_OFF, ICP_SHARED_IOVA + ICP_DEBUG_OFF };
	static const u32 words[] = { ICP_CMD_WORDS, ICP_MSG_WORDS, ICP_DEBUG_WORDS };
	struct icp_session_test_context *ctx;
	struct icp_a5 *icp;
	int ret;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	icp = &ctx->icp;
	icp->soc = &icp_sm7150;
	icp->dev = kunit_device_register(test, "icp-session");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, icp->dev);
	dev_set_drvdata(icp->dev, icp);
	icp->shared = kunit_kzalloc(test, ICP_HFI_SIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, icp->shared);
	icp->sierra = (void __iomem *)kunit_kzalloc(test, SZ_4K, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, icp->sierra);
	icp->queues = icp->shared;
	icp_hfi_qtbl_init(icp->queues, start, words);
	kref_init(&icp->reference);
	mutex_init(&icp->session_lock);
	mutex_init(&icp->command_lock);
	spin_lock_init(&icp->reply_lock);
	INIT_LIST_HEAD(&icp->waiters);
	init_waitqueue_head(&icp->idle);
	init_completion(&ctx->held_frame);
	INIT_LIST_HEAD(&icp->sessions);
	icp->buffer_ops = &icp_session_test_buffer_ops;
	icp->hfi_ready = true;
	ctx->fail_opcode = U32_MAX;
	ret = pm_runtime_set_active(icp->dev);
	KUNIT_ASSERT_EQ(test, ret, 0);
	pm_runtime_enable(icp->dev);
	pm_runtime_get_noresume(icp->dev);
	ret = kunit_add_action_or_reset(test, icp_session_test_exit, ctx);
	KUNIT_ASSERT_EQ(test, ret, 0);
	ctx->responder = kthread_run(icp_session_test_responder, ctx, "icp-hfi-test");
	if (IS_ERR(ctx->responder)) {
		ctx->responder = NULL;
		KUNIT_FAIL(test, "could not start firmware responder");
		return NULL;
	}
	return ctx;
}

static void *icp_process_test_dma_alloc(struct device *dev, size_t size,
				       dma_addr_t *dma, gfp_t gfp, unsigned long attrs)
{
	struct icp_session_test_context *ctx = dev_get_drvdata(dev);
	void *cpu;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ctx->work); i++)
		if (!ctx->work[i].cpu)
			break;
	if (i == ARRAY_SIZE(ctx->work))
		return NULL;
	cpu = alloc_pages_exact(size, gfp | __GFP_ZERO);
	if (!cpu)
		return NULL;
	*dma = ctx->next_dma;
	ctx->next_dma += PAGE_ALIGN(size);
	ctx->work[i].cpu = cpu;
	ctx->work[i].dma = *dma;
	ctx->work[i].size = size;
	ctx->work_allocations++;
	return cpu;
}

static void icp_process_test_dma_free(struct device *dev, size_t size, void *cpu,
				     dma_addr_t dma, unsigned long attrs)
{
	struct icp_session_test_context *ctx = dev_get_drvdata(dev);
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ctx->work); i++)
		if (ctx->work[i].cpu == cpu && ctx->work[i].dma == dma &&
		    ctx->work[i].size == size) {
			ctx->work[i].cpu = NULL;
			ctx->work_frees++;
			free_pages_exact(cpu, size);
			return;
		}
	ctx->dma_error = -EINVAL;
}

static const struct dma_map_ops icp_process_test_dma_ops = {
	.alloc = icp_process_test_dma_alloc,
	.free = icp_process_test_dma_free,
};

static int icp_process_test_attach(struct dma_buf *dmabuf,
				   struct dma_buf_attachment *attachment)
{
	struct icp_process_test_image *image = dmabuf->priv;

	image->attached++;
	return 0;
}

static void icp_process_test_detach(struct dma_buf *dmabuf,
				    struct dma_buf_attachment *attachment)
{
	struct icp_process_test_image *image = dmabuf->priv;

	image->detached++;
}

static struct sg_table *icp_process_test_map(struct dma_buf_attachment *attachment,
					    enum dma_data_direction direction)
{
	struct icp_process_test_image *image = attachment->dmabuf->priv;
	struct sg_table *sgt;
	int ret;

	sgt = kzalloc(sizeof(*sgt), GFP_KERNEL);
	if (!sgt)
		return ERR_PTR(-ENOMEM);
	ret = sg_alloc_table(sgt, 1, GFP_KERNEL);
	if (ret) {
		kfree(sgt);
		return ERR_PTR(ret);
	}
	/* The exporter models only a DMA entry; no pages or actual DMA exist. */
	sg_dma_address(sgt->sgl) = image->iova;
	sg_dma_len(sgt->sgl) = image->size;
	image->mapped++;
	return sgt;
}

static void icp_process_test_unmap(struct dma_buf_attachment *attachment,
				    struct sg_table *sgt, enum dma_data_direction direction)
{
	struct icp_process_test_image *image = attachment->dmabuf->priv;

	image->unmapped++;
	sg_free_table(sgt);
	kfree(sgt);
}

static void icp_process_test_image_release(struct dma_buf *dmabuf)
{
	struct icp_process_test_image *image = dmabuf->priv;

	image->released++;
}

static const struct dma_buf_ops icp_process_test_image_ops = {
	.attach = icp_process_test_attach,
	.detach = icp_process_test_detach,
	.map_dma_buf = icp_process_test_map,
	.unmap_dma_buf = icp_process_test_unmap,
	.release = icp_process_test_image_release,
};

static bool icp_session_test_frame(struct icp_session_test_context *ctx, u32 iova)
{
	const struct icp_ipe_frame_package *package = NULL;
	const struct icp_ipe_frame_data *frame;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ctx->work); i++)
		if (ctx->work[i].cpu && ctx->work[i].dma == iova &&
		    ctx->work[i].size >= sizeof(*package)) {
			package = ctx->work[i].cpu;
			break;
		}
	if (!package)
		return false;
	frame = &package->frame.data;
	/* A merge: the first of its images, behind the metadata, and the last. */
	if (ctx->mf_iova)
		return le32_to_cpu(frame->request_id) == ctx->frame_request &&
		       le32_to_cpu(frame->frame_set[0].image[0].plane[0]) ==
				ctx->mf_iova + 0x1c000 &&
		       le32_to_cpu(frame->frame_set[0].image[11].plane[0]) ==
				ctx->mf_last;
	return le32_to_cpu(frame->request_id) == ctx->frame_request &&
	       le32_to_cpu(frame->max_cores) == 1 && le32_to_cpu(frame->batch_count) == 1 &&
	       le32_to_cpu(frame->frame_set[0].image[0].plane[0]) == ctx->image[0].iova &&
	       le32_to_cpu(frame->frame_set[0].image[0].plane[1]) == ctx->image[0].iova + 128 * 96 &&
	       le32_to_cpu(frame->frame_set[0].image[8].plane[0]) == ctx->image[1].iova &&
	       le32_to_cpu(frame->frame_set[0].image[8].plane[1]) == ctx->image[1].iova + 128 * 96;
}

static struct icp_session_test_context *icp_process_test_init(struct kunit *test)
{
	struct icp_session_test_context *ctx = icp_session_test_init(test);
	struct platform_device_info info = {
		.name = "icp-process-dma", .id = PLATFORM_DEVID_AUTO,
		.dma_mask = DMA_BIT_MASK(32),
	};
	unsigned int i;

	if (!ctx)
		return NULL;
	info.parent = ctx->icp.dev;
	ctx->icp.context = platform_device_register_full(&info);
	if (IS_ERR(ctx->icp.context)) {
		ctx->icp.context = NULL;
		KUNIT_FAIL(test, "could not create fake DMA child");
		return NULL;
	}
	dev_set_drvdata(&ctx->icp.context->dev, ctx);
	set_dma_ops(&ctx->icp.context->dev, &icp_process_test_dma_ops);
	if (get_dma_ops(&ctx->icp.context->dev) != &icp_process_test_dma_ops) {
		kunit_skip(test, "fake DMA operations require ARCH_HAS_DMA_OPS");
		return NULL;
	}
	ctx->next_dma = ICP_IMAGE_IOVA + SZ_16M;
	ctx->frame_request = 42;
	for (i = 0; i < ARRAY_SIZE(ctx->image); i++) {
		DEFINE_DMA_BUF_EXPORT_INFO(export);
		struct icp_process_test_image *image = &ctx->image[i];

		image->iova = ICP_IMAGE_IOVA + SZ_32M + i * SZ_16M;
		image->size = PAGE_ALIGN(128 * 96 * 3 / 2);
		export.ops = &icp_process_test_image_ops;
		export.size = image->size;
		export.flags = O_RDWR;
		export.priv = image;
		image->caller = dma_buf_export(&export);
		if (IS_ERR(image->caller)) {
			image->caller = NULL;
			KUNIT_FAIL(test, "could not export fake DMA image");
			return NULL;
		}
	}
	return ctx;
}

static struct icp_a5 *icp_dispatch_test_init(struct kunit *test, struct icp_waiter *waiter)
{
	struct icp_a5 *icp = kunit_kzalloc(test, sizeof(*icp), GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, icp);
	spin_lock_init(&icp->reply_lock);
	INIT_LIST_HEAD(&icp->waiters);
	*waiter = (struct icp_waiter) {
		.type = ICP_HFI_MSG_SYS_PING_ACK, .cookie1 = 0x1234567800000002ULL,
	};
	icp_waiter_add(icp, waiter);
	return icp;
}

static void icp_dispatch_stale_cookie(struct kunit *test)
{
	struct icp_waiter waiter;
	struct icp_a5 *icp = icp_dispatch_test_init(test, &waiter);
	struct icp_hfi_ping ack = {
		.size = cpu_to_le32(sizeof(ack)),
		.type = cpu_to_le32(ICP_HFI_MSG_SYS_PING_ACK),
		.user_data = cpu_to_le64(0x1234567800000001ULL),
	};

	icp_receive(icp, &ack, sizeof(ack));
	KUNIT_EXPECT_FALSE(test, completion_done(&waiter.done));
	KUNIT_EXPECT_FALSE(test, list_empty(&icp->waiters));
	ack.user_data = cpu_to_le64(waiter.cookie1);
	icp_receive(icp, &ack, sizeof(ack));
	KUNIT_EXPECT_TRUE(test, completion_done(&waiter.done));
	KUNIT_EXPECT_TRUE(test, list_empty(&icp->waiters));
	KUNIT_EXPECT_EQ(test, waiter.result, 0);
}

static void icp_dispatch_fault_cancels(struct kunit *test)
{
	struct icp_waiter waiter;
	struct icp_a5 *icp = icp_dispatch_test_init(test, &waiter);
	struct icp_hfi_ping ack = {
		.size = cpu_to_le32(sizeof(ack)),
		.type = cpu_to_le32(ICP_HFI_MSG_SYS_PING_ACK),
		.user_data = cpu_to_le64(waiter.cookie1),
	};

	icp_fail(icp, -EFAULT);
	KUNIT_EXPECT_TRUE(test, completion_done(&waiter.done));
	KUNIT_EXPECT_TRUE(test, list_empty(&icp->waiters));
	KUNIT_EXPECT_EQ(test, waiter.result, -EFAULT);
	icp_receive(icp, &ack, sizeof(ack));
	KUNIT_EXPECT_EQ(test, waiter.result, -EFAULT);
	KUNIT_EXPECT_EQ(test, atomic_read(&icp->fault), -EFAULT);
}

static void icp_dispatch_malformed_reply(struct kunit *test)
{
	struct icp_waiter waiter;
	struct icp_a5 *icp = icp_dispatch_test_init(test, &waiter);
	struct icp_hfi_ping ack = {
		.size = cpu_to_le32(sizeof(ack) - 4),
		.type = cpu_to_le32(ICP_HFI_MSG_SYS_PING_ACK),
		.user_data = cpu_to_le64(waiter.cookie1),
	};

	icp_receive(icp, &ack, sizeof(ack));
	KUNIT_EXPECT_TRUE(test, completion_done(&waiter.done));
	KUNIT_EXPECT_EQ(test, waiter.result, -EPROTO);
	KUNIT_EXPECT_EQ(test, atomic_read(&icp->fault), -EPROTO);
}

static void icp_dispatch_timeout_race(struct kunit *test)
{
	struct icp_waiter waiter;
	struct icp_a5 *icp = icp_dispatch_test_init(test, &waiter);
	struct icp_hfi_ping ack = {
		.size = cpu_to_le32(sizeof(ack)),
		.type = cpu_to_le32(ICP_HFI_MSG_SYS_PING_ACK),
		.user_data = cpu_to_le64(waiter.cookie1),
	};

	icp_expire(icp, &waiter);
	icp_receive(icp, &ack, sizeof(ack));
	KUNIT_EXPECT_EQ(test, waiter.result, -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, atomic_read(&icp->fault), -ETIMEDOUT);
	/* A reply that already won must not be poisoned by a late timeout. */
	icp_waiter_add(icp, &waiter);
	atomic_set(&icp->fault, 0);
	icp_receive(icp, &ack, sizeof(ack));
	icp_expire(icp, &waiter);
	KUNIT_EXPECT_EQ(test, waiter.result, 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&icp->fault), 0);
}

/* Two commands wait at once: replies come in any order, a fault ends both. */
static void icp_dispatch_two_waiters(struct kunit *test)
{
	struct icp_waiter first, second = {
		.type = ICP_HFI_MSG_SYS_PING_ACK, .cookie1 = 0x1234567800000003ULL,
	};
	struct icp_a5 *icp = icp_dispatch_test_init(test, &first);
	struct icp_hfi_ping ack = {
		.size = cpu_to_le32(sizeof(ack)),
		.type = cpu_to_le32(ICP_HFI_MSG_SYS_PING_ACK),
		.user_data = cpu_to_le64(second.cookie1),
	};

	icp_waiter_add(icp, &second);
	icp_receive(icp, &ack, sizeof(ack));
	KUNIT_EXPECT_TRUE(test, completion_done(&second.done));
	KUNIT_EXPECT_EQ(test, second.result, 0);
	KUNIT_EXPECT_FALSE(test, completion_done(&first.done));
	ack.user_data = cpu_to_le64(first.cookie1);
	icp_receive(icp, &ack, sizeof(ack));
	KUNIT_EXPECT_TRUE(test, completion_done(&first.done));
	KUNIT_EXPECT_EQ(test, first.result, 0);
	KUNIT_EXPECT_TRUE(test, list_empty(&icp->waiters));

	icp_waiter_add(icp, &first);
	icp_waiter_add(icp, &second);
	icp_expire(icp, &second);
	KUNIT_EXPECT_TRUE(test, completion_done(&first.done));
	KUNIT_EXPECT_EQ(test, first.result, -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, second.result, -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, atomic_read(&icp->fault), -ETIMEDOUT);
}

static const struct icp_ipe_config icp_session_test_config = {
	.width = 64, .height = 64, .stride = 64,
};

static void icp_session_roundtrip(struct kunit *test)
{
	static const u32 opcodes[] = { 0, ICP_HFI_OP_MEM_MAP, ICP_HFI_OP_IPE_CONFIG_IO,
		ICP_HFI_OP_IPE_ABORT, ICP_HFI_OP_MEM_UNMAP, ICP_HFI_OP_IPE_DESTROY };
	struct icp_session_test_context *ctx = icp_session_test_init(test);
	struct icp_ipe_requirements requirements = {};
	struct icp_ipe_session *session;
	unsigned int i;
	int ret;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->stale_first = true;
	ret = icp_ipe_session_create(ctx->icp.dev, &session);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->icp.dev->power.usage_count), 2);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx->icp.reference), 2);
	ret = icp_ipe_session_configure(session, &icp_session_test_config, &requirements);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, requirements.scratch_bytes, 123456);
	KUNIT_EXPECT_EQ(test, requirements.cdm_bytes, 765432);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(session->config.cpu + 4), 64);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(session->config.cpu + 8), 64);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(session->config.cpu + 8 * 84), 20);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(session->config.cpu + 1208), 0);
	KUNIT_EXPECT_EQ(test, ctx->releases, 0);
	ret = icp_ipe_session_configure(session, &icp_session_test_config, &requirements);
	KUNIT_EXPECT_EQ(test, ret, -EBUSY);
	KUNIT_EXPECT_EQ(test, ctx->commands, 3);
	ret = icp_ipe_session_destroy(session);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_TRUE(test, list_empty(&ctx->icp.sessions));
	KUNIT_EXPECT_EQ(test, ctx->icp.active_sessions, 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->icp.dev->power.usage_count), 1);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx->icp.reference), 1);
	KUNIT_EXPECT_EQ(test, ctx->allocations, 1);
	KUNIT_EXPECT_EQ(test, ctx->releases, 1);
	KUNIT_ASSERT_EQ(test, ctx->commands, ARRAY_SIZE(opcodes));
	KUNIT_EXPECT_EQ(test, ctx->stale_replies, ARRAY_SIZE(opcodes));
	for (i = 0; i < ARRAY_SIZE(opcodes); i++)
		KUNIT_EXPECT_EQ(test, ctx->opcodes[i], opcodes[i]);
	KUNIT_EXPECT_EQ(test, ctx->responder_error, 0);
}

static int icp_session_destroy_test_suspend(struct device *dev)
{
	struct icp_a5 *icp = dev_get_drvdata(dev);
	struct icp_session_test_context *ctx = container_of(icp, typeof(*ctx), icp);

	ctx->pm_suspends++;
	return ctx->pm_suspend_error;
}

static const struct dev_pm_ops icp_session_destroy_test_pm_ops = {
	.runtime_suspend = icp_session_destroy_test_suspend,
};

static void icp_session_destroy_pm_result(struct kunit *test, int error, bool suspended)
{
	struct icp_session_test_context *ctx = icp_session_test_init(test);
	struct icp_ipe_requirements requirements;
	struct icp_ipe_session *session;
	struct device *dev;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	dev = ctx->icp.dev;
	KUNIT_ASSERT_EQ(test, icp_ipe_session_create(dev, &session), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_configure(session, &icp_session_test_config,
							&requirements), 0);
	ctx->pm_suspend_error = error;
	dev->driver->pm = &icp_session_destroy_test_pm_ops;
	/* Remove the fixture's extra reference: destroy must enter runtime PM. */
	pm_runtime_put_noidle(dev);
	if (suspended) {
		pm_runtime_disable(dev);
		KUNIT_ASSERT_EQ(test, pm_runtime_set_suspended(dev), 0);
		pm_runtime_enable(dev);
	}
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(session), error);
	KUNIT_EXPECT_EQ(test, ctx->pm_suspends, suspended ? 0 : 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&dev->power.usage_count), 0);
	KUNIT_EXPECT_EQ(test, pm_runtime_status_suspended(dev), !error);
	KUNIT_EXPECT_TRUE(test, list_empty(&ctx->icp.sessions));
	KUNIT_EXPECT_EQ(test, ctx->icp.active_sessions, 0);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx->icp.reference), 1);
	KUNIT_EXPECT_EQ(test, ctx->releases, 1);
	KUNIT_EXPECT_EQ(test, ctx->responder_error, 0);
	if (suspended) {
		/* Confirm the framework's positive success result on this fixture. */
		pm_runtime_get_noresume(dev);
		KUNIT_EXPECT_EQ(test, pm_runtime_put_sync_suspend(dev), 1);
	}
}

static void icp_session_destroy_suspend_success(struct kunit *test)
{
	icp_session_destroy_pm_result(test, 0, false);
}

static void icp_session_destroy_suspend_busy(struct kunit *test)
{
	icp_session_destroy_pm_result(test, -EBUSY, false);
}

static void icp_session_destroy_suspend_error(struct kunit *test)
{
	icp_session_destroy_pm_result(test, -EIO, false);
}

static void icp_session_destroy_already_suspended(struct kunit *test)
{
	icp_session_destroy_pm_result(test, 0, true);
}

static void icp_session_destroy_preserves_cleanup_error(struct kunit *test)
{
	struct icp_session_test_context *ctx = icp_session_test_init(test);
	struct icp_ipe_requirements requirements;
	struct icp_ipe_session *session;
	struct device *dev;
	void *cpu;
	u32 iova;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	dev = ctx->icp.dev;
	KUNIT_ASSERT_EQ(test, icp_ipe_session_create(dev, &session), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_configure(session, &icp_session_test_config,
							&requirements), 0);
	cpu = session->config.cpu;
	iova = session->config.iova;
	ctx->fail_opcode = ICP_HFI_OP_IPE_ABORT;
	ctx->failure = ICP_TEST_REMOTE_ERROR;
	ctx->pm_suspend_error = -EIO;
	dev->driver->pm = &icp_session_destroy_test_pm_ops;
	pm_runtime_put_noidle(dev);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(session), -EREMOTEIO);
	KUNIT_EXPECT_EQ(test, ctx->pm_suspends, 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&dev->power.usage_count), 0);
	KUNIT_EXPECT_FALSE(test, pm_runtime_status_suspended(dev));
	KUNIT_EXPECT_FALSE(test, list_empty(&ctx->icp.sessions));
	KUNIT_EXPECT_EQ(test, ctx->icp.active_sessions, 0);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx->icp.reference), 2);
	KUNIT_EXPECT_TRUE(test, session->closed);
	KUNIT_EXPECT_FALSE(test, session->pm_held);
	KUNIT_EXPECT_TRUE(test, session->firmware_mapped);
	KUNIT_EXPECT_PTR_EQ(test, session->config.cpu, cpu);
	KUNIT_EXPECT_EQ(test, session->config.iova, iova);
	KUNIT_EXPECT_EQ(test, ctx->releases, 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->icp.fault), -EREMOTEIO);
	KUNIT_EXPECT_EQ(test, ctx->responder_error, 0);
}

static void icp_session_config_failure(struct kunit *test, u32 opcode,
				     enum icp_session_test_failure failure, int expected)
{
	struct icp_session_test_context *ctx = icp_session_test_init(test);
	struct icp_ipe_requirements requirements = { 111, 222 };
	struct icp_ipe_session *session, *other;
	void *owned_cpu;
	u32 owned_iova;
	unsigned int commands;
	int ret;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &session), 0);
	ctx->fail_opcode = opcode;
	ctx->failure = failure;
	ret = icp_ipe_session_configure(session, &icp_session_test_config, &requirements);
	KUNIT_ASSERT_EQ(test, ret, expected);
	KUNIT_EXPECT_FALSE(test, session->configured);
	KUNIT_EXPECT_EQ(test, requirements.scratch_bytes, 111);
	KUNIT_EXPECT_EQ(test, requirements.cdm_bytes, 222);
	KUNIT_EXPECT_EQ(test, ctx->releases, 0);
	KUNIT_EXPECT_NOT_NULL(test, session->config.cpu);
	owned_cpu = session->config.cpu;
	owned_iova = session->config.iova;
	commands = ctx->commands;
	KUNIT_EXPECT_EQ(test,
		icp_ipe_session_configure(session, &icp_session_test_config, &requirements), expected);
	KUNIT_EXPECT_PTR_EQ(test, session->config.cpu, owned_cpu);
	KUNIT_EXPECT_EQ(test, session->config.iova, owned_iova);
	KUNIT_EXPECT_EQ(test, ctx->allocations, 1);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &other), expected);
	KUNIT_EXPECT_PTR_EQ(test, other, NULL);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(session), expected);
	KUNIT_EXPECT_EQ(test, ctx->commands, commands);
	KUNIT_EXPECT_EQ(test, ctx->releases, 0);
	KUNIT_EXPECT_EQ(test, ctx->icp.active_sessions, 0);
	KUNIT_EXPECT_FALSE(test, list_empty(&ctx->icp.sessions));
	/* The fake device pins PM active; exercise the post-halt retire path. */
	mutex_lock(&ctx->icp.session_lock);
	icp_retire_sessions(&ctx->icp);
	mutex_unlock(&ctx->icp.session_lock);
	KUNIT_EXPECT_EQ(test, ctx->releases, 1);
	KUNIT_EXPECT_TRUE(test, list_empty(&ctx->icp.sessions));
	KUNIT_EXPECT_EQ(test, kref_read(&ctx->icp.reference), 1);
	KUNIT_EXPECT_EQ(test, ctx->responder_error, 0);
}

static void icp_session_map_error_retains_buffer(struct kunit *test)
{
	icp_session_config_failure(test, ICP_HFI_OP_MEM_MAP, ICP_TEST_REMOTE_ERROR, -EREMOTEIO);
}

static void icp_session_config_status_error_retains_buffer(struct kunit *test)
{
	icp_session_config_failure(test, ICP_HFI_OP_IPE_CONFIG_IO, ICP_TEST_PAYLOAD_ERROR, -EREMOTEIO);
}

static void icp_session_config_malformed_retains_buffer(struct kunit *test)
{
	icp_session_config_failure(test, ICP_HFI_OP_IPE_CONFIG_IO, ICP_TEST_SHORT_REPLY, -EPROTO);
}

static void icp_session_config_timeout_retains_buffer(struct kunit *test)
{
	icp_session_config_failure(test, ICP_HFI_OP_IPE_CONFIG_IO, ICP_TEST_TIMEOUT, -ETIMEDOUT);
}

static void icp_session_close_failure(struct kunit *test, u32 opcode)
{
	struct icp_session_test_context *ctx = icp_session_test_init(test);
	struct icp_ipe_requirements requirements;
	struct icp_ipe_session *session;
	int ret;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &session), 0);
	KUNIT_ASSERT_EQ(test,
		icp_ipe_session_configure(session, &icp_session_test_config, &requirements), 0);
	ctx->fail_opcode = opcode;
	ctx->failure = ICP_TEST_REMOTE_ERROR;
	ret = icp_ipe_session_destroy(session);
	KUNIT_EXPECT_EQ(test, ret, -EREMOTEIO);
	KUNIT_EXPECT_EQ(test, ctx->releases, 0);
	KUNIT_EXPECT_EQ(test, ctx->icp.active_sessions, 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->icp.dev->power.usage_count), 1);
	KUNIT_EXPECT_FALSE(test, list_empty(&ctx->icp.sessions));
	mutex_lock(&ctx->icp.session_lock);
	icp_retire_sessions(&ctx->icp);
	mutex_unlock(&ctx->icp.session_lock);
	KUNIT_EXPECT_EQ(test, ctx->releases, 1);
	KUNIT_EXPECT_EQ(test, ctx->responder_error, 0);
}

static void icp_session_abort_error_retains_buffer(struct kunit *test)
{
	icp_session_close_failure(test, ICP_HFI_OP_IPE_ABORT);
}

static void icp_session_unmap_error_retains_buffer(struct kunit *test)
{
	icp_session_close_failure(test, ICP_HFI_OP_MEM_UNMAP);
}

static void icp_session_destroy_error_retains_buffer(struct kunit *test)
{
	icp_session_close_failure(test, ICP_HFI_OP_IPE_DESTROY);
}

static void icp_session_create_error_retains_owner(struct kunit *test)
{
	struct icp_session_test_context *ctx = icp_session_test_init(test);
	struct icp_ipe_session *session;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->fail_opcode = 0;
	ctx->failure = ICP_TEST_REMOTE_ERROR;
	KUNIT_EXPECT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &session), -EREMOTEIO);
	KUNIT_EXPECT_PTR_EQ(test, session, NULL);
	KUNIT_EXPECT_EQ(test, ctx->icp.active_sessions, 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->icp.dev->power.usage_count), 1);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx->icp.reference), 2);
	mutex_lock(&ctx->icp.session_lock);
	icp_retire_sessions(&ctx->icp);
	mutex_unlock(&ctx->icp.session_lock);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx->icp.reference), 1);
}

static void icp_session_alloc_error_can_retry(struct kunit *test)
{
	struct icp_session_test_context *ctx = icp_session_test_init(test);
	struct icp_ipe_config invalid = { 65, 64, 64 };
	struct icp_ipe_requirements requirements = { 111, 222 };
	struct icp_ipe_session *session;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &session), 0);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_configure(session, &invalid, &requirements), -EINVAL);
	ctx->fail_alloc = true;
	KUNIT_EXPECT_EQ(test,
		icp_ipe_session_configure(session, &icp_session_test_config, &requirements), -ENOMEM);
	KUNIT_EXPECT_EQ(test, ctx->commands, 1);
	KUNIT_EXPECT_EQ(test, requirements.scratch_bytes, 111);
	KUNIT_EXPECT_EQ(test, requirements.cdm_bytes, 222);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->icp.fault), 0);
	ctx->fail_alloc = false;
	KUNIT_ASSERT_EQ(test,
		icp_ipe_session_configure(session, &icp_session_test_config, &requirements), 0);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(session), 0);
	KUNIT_EXPECT_EQ(test, ctx->responder_error, 0);
}

static void icp_session_host_unmap_failure_retains_buffer(struct kunit *test)
{
	struct icp_session_test_context *ctx = icp_session_test_init(test);
	struct icp_ipe_requirements requirements;
	struct icp_ipe_session *session;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &session), 0);
	KUNIT_ASSERT_EQ(test,
		icp_ipe_session_configure(session, &icp_session_test_config, &requirements), 0);
	ctx->fail_release = true;
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(session), -EIO);
	KUNIT_EXPECT_EQ(test, ctx->releases, 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->icp.fault), -EIO);
	ctx->fail_release = false;
	mutex_lock(&ctx->icp.session_lock);
	icp_retire_sessions(&ctx->icp);
	mutex_unlock(&ctx->icp.session_lock);
	KUNIT_EXPECT_EQ(test, ctx->releases, 1);
}

static void icp_session_removed_provider_rejects_calls(struct kunit *test)
{
	struct icp_session_test_context *ctx = icp_session_test_init(test);
	struct icp_ipe_requirements requirements = { 111, 222 };
	struct icp_ipe_session *session, *other;
	unsigned int commands;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &session), 0);
	KUNIT_ASSERT_EQ(test,
		icp_ipe_session_configure(session, &icp_session_test_config, &requirements), 0);
	commands = ctx->commands;
	mutex_lock(&ctx->icp.session_lock);
	ctx->icp.removing = true;
	icp_drop_session_pm(&ctx->icp);
	icp_retire_sessions(&ctx->icp);
	mutex_unlock(&ctx->icp.session_lock);
	KUNIT_EXPECT_FALSE(test, session->pm_held);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->icp.dev->power.usage_count), 1);
	/* A future binding's PM reference must not be put by this old handle. */
	pm_runtime_get_noresume(ctx->icp.dev);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &other), -ENODEV);
	KUNIT_EXPECT_EQ(test,
		icp_ipe_session_configure(session, &icp_session_test_config, &requirements), -ENODEV);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(session), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->icp.dev->power.usage_count), 2);
	pm_runtime_put_noidle(ctx->icp.dev);
	KUNIT_EXPECT_EQ(test, ctx->commands, commands);
	KUNIT_EXPECT_EQ(test, ctx->releases, 1);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx->icp.reference), 1);
}

static void icp_session_multiple_owners(struct kunit *test)
{
	struct icp_session_test_context *ctx = icp_session_test_init(test);
	struct icp_ipe_requirements requirements;
	struct icp_ipe_session *first, *second;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &first), 0);
	KUNIT_EXPECT_EQ(test, ctx->handle_type, ICP_HFI_HANDLE_IPE_RT);
	/* The multi-pass still only completes in a non real-time handle. */
	KUNIT_ASSERT_EQ(test, icp_ipe_still_session_create(ctx->icp.dev, &second), 0);
	KUNIT_EXPECT_EQ(test, ctx->handle_type, ICP_HFI_HANDLE_IPE_NON_RT);
	KUNIT_EXPECT_NE(test, first->handle, second->handle);
	KUNIT_EXPECT_NE(test, first->cookie, second->cookie);
	KUNIT_ASSERT_EQ(test,
		icp_ipe_session_configure(first, &icp_session_test_config, &requirements), 0);
	KUNIT_ASSERT_EQ(test,
		icp_ipe_session_configure(second, &icp_session_test_config, &requirements), 0);
	KUNIT_EXPECT_NE(test, first->config.iova, second->config.iova);
	KUNIT_EXPECT_EQ(test, icp_runtime_suspend(ctx->icp.dev), -EBUSY);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(first), 0);
	KUNIT_EXPECT_EQ(test, ctx->icp.active_sessions, 1);
	KUNIT_EXPECT_EQ(test, ctx->releases, 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->icp.dev->power.usage_count), 2);
	KUNIT_EXPECT_FALSE(test, second->dead);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(second), 0);
	KUNIT_EXPECT_EQ(test, ctx->releases, 2);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx->icp.reference), 1);
	KUNIT_EXPECT_EQ(test, ctx->responder_error, 0);
}

/* The IPE vote sums the open sessions and drops when one closes. */
static void icp_session_ipe_rate_sum(struct kunit *test)
{
	struct icp_session_test_context *ctx = icp_session_test_init(test);
	struct icp_ipe_session *first, *second;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &first), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &second), 0);
	first->work_pixels = 4448 * 3024;
	second->work_pixels = 2208 * 1512;
	mutex_lock(&ctx->icp.session_lock);
	KUNIT_EXPECT_EQ(test, icp_ipe_set_rate(&ctx->icp), 0);
	mutex_unlock(&ctx->icp.session_lock);
	KUNIT_EXPECT_EQ(test, ctx->icp.ipe_rate, 600000000UL);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(first), 0);
	KUNIT_EXPECT_EQ(test, ctx->icp.ipe_rate, ICP_IPE_RATE_LOW);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(second), 0);
	KUNIT_EXPECT_EQ(test, ctx->icp.ipe_rate, ICP_IPE_RATE_LOW);
	KUNIT_EXPECT_EQ(test, ctx->responder_error, 0);
}

static void icp_session_resume_failure_has_no_command(struct kunit *test)
{
	struct icp_session_test_context *ctx = icp_session_test_init(test);
	struct icp_ipe_session *session;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	pm_runtime_disable(ctx->icp.dev);
	KUNIT_ASSERT_EQ(test, pm_runtime_set_suspended(ctx->icp.dev), 0);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &session), -EACCES);
	KUNIT_EXPECT_PTR_EQ(test, session, NULL);
	KUNIT_EXPECT_EQ(test, ctx->commands, 0);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx->icp.reference), 1);
	KUNIT_EXPECT_TRUE(test, list_empty(&ctx->icp.sessions));
}

static void icp_session_full_ring_retains_owner(struct kunit *test)
{
	struct icp_session_test_context *ctx = icp_session_test_init(test);
	struct icp_ipe_requirements requirements = { 111, 222 };
	struct icp_ipe_session *session;
	unsigned int commands;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &session), 0);
	kthread_stop(ctx->responder);
	ctx->responder = NULL;
	commands = ctx->commands;
	WRITE_ONCE(ctx->icp.queues->q[ICP_HFI_Q_CMD].read_idx, cpu_to_le32(0));
	WRITE_ONCE(ctx->icp.queues->q[ICP_HFI_Q_CMD].write_idx, cpu_to_le32(ICP_CMD_WORDS - 1));
	KUNIT_EXPECT_EQ(test,
		icp_ipe_session_configure(session, &icp_session_test_config, &requirements), -ENOSPC);
	KUNIT_EXPECT_EQ(test, requirements.scratch_bytes, 111);
	KUNIT_EXPECT_EQ(test, requirements.cdm_bytes, 222);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(session), -ENOSPC);
	KUNIT_EXPECT_EQ(test, ctx->commands, commands);
	KUNIT_EXPECT_EQ(test, ctx->releases, 0);
	mutex_lock(&ctx->icp.session_lock);
	icp_retire_sessions(&ctx->icp);
	mutex_unlock(&ctx->icp.session_lock);
	KUNIT_EXPECT_EQ(test, ctx->releases, 1);
}

static void icp_session_cookie_exhaustion_is_terminal(struct kunit *test)
{
	struct icp_session_test_context *ctx = icp_session_test_init(test);
	struct icp_ipe_session *session;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->icp.serial = U64_MAX;
	KUNIT_EXPECT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &session), -EOVERFLOW);
	KUNIT_EXPECT_PTR_EQ(test, session, NULL);
	KUNIT_EXPECT_EQ(test, ctx->commands, 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->icp.fault), -EOVERFLOW);
	mutex_lock(&ctx->icp.session_lock);
	icp_retire_sessions(&ctx->icp);
	mutex_unlock(&ctx->icp.session_lock);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx->icp.reference), 1);
}

static void icp_session_retire_failure_keeps_owner(struct kunit *test)
{
	struct icp_session_test_context *ctx = icp_session_test_init(test);
	struct icp_ipe_requirements requirements;
	struct icp_ipe_session *session;
	void *cpu;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &session), 0);
	KUNIT_ASSERT_EQ(test,
		icp_ipe_session_configure(session, &icp_session_test_config, &requirements), 0);
	cpu = session->config.cpu;
	ctx->fail_opcode = ICP_HFI_OP_IPE_ABORT;
	ctx->failure = ICP_TEST_REMOTE_ERROR;
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(session), -EREMOTEIO);
	ctx->fail_release = true;
	mutex_lock(&ctx->icp.session_lock);
	KUNIT_EXPECT_EQ(test, icp_retire_sessions(&ctx->icp), -EIO);
	mutex_unlock(&ctx->icp.session_lock);
	KUNIT_EXPECT_TRUE(test, ctx->icp.wedged);
	KUNIT_EXPECT_FALSE(test, list_empty(&ctx->icp.sessions));
	KUNIT_EXPECT_PTR_EQ(test, session->config.cpu, cpu);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx->icp.reference), 2);
	KUNIT_EXPECT_EQ(test, ctx->releases, 0);
}

static void icp_session_force_sleep_retires_handles(struct kunit *test)
{
	struct icp_session_test_context *ctx = icp_session_test_init(test);
	struct icp_ipe_requirements requirements;
	struct icp_ipe_session *session;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &session), 0);
	KUNIT_ASSERT_EQ(test,
		icp_ipe_session_configure(session, &icp_session_test_config, &requirements), 0);
	/* Run real force-PM callbacks; the fixture's A5 is already stopped. */
	ctx->icp.dev->driver->pm = &icp_pm_ops;
	pm_runtime_put_noidle(ctx->icp.dev);
	KUNIT_ASSERT_EQ(test, icp_system_suspend(ctx->icp.dev), 0);
	KUNIT_EXPECT_TRUE(test, session->dead);
	KUNIT_EXPECT_EQ(test, ctx->icp.active_sessions, 0);
	KUNIT_EXPECT_FALSE(test, session->pm_held);
	KUNIT_EXPECT_EQ(test, ctx->releases, 1);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->icp.dev->power.usage_count), 0);
	KUNIT_EXPECT_TRUE(test, pm_runtime_status_suspended(ctx->icp.dev));
	KUNIT_ASSERT_EQ(test, pm_runtime_force_resume(ctx->icp.dev), 0);
	KUNIT_EXPECT_TRUE(test, pm_runtime_enabled(ctx->icp.dev));
	KUNIT_EXPECT_EQ(test,
		icp_ipe_session_configure(session, &icp_session_test_config, &requirements), -ENODEV);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(session), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->icp.dev->power.usage_count), 0);
}

static void icp_test_cpu_stays_on(struct icp_a5 *icp)
{
}

static void icp_session_failed_sleep_restores_refs(struct kunit *test)
{
	struct icp_session_test_context *ctx = icp_session_test_init(test);
	struct icp_ipe_requirements requirements;
	struct icp_ipe_session *session;

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &session), 0);
	KUNIT_ASSERT_EQ(test,
		icp_ipe_session_configure(session, &icp_session_test_config, &requirements), 0);
	ctx->icp.dev->driver->pm = &icp_pm_ops;
	pm_runtime_put_noidle(ctx->icp.dev);
	ctx->icp.started = true;
	atomic_set(&ctx->icp.fault, -EIO);
	/* An A5 that stays enabled must refuse release. */
	writel(A5_ENABLE, ctx->icp.sierra + A5_CONTROL);
	kunit_activate_static_stub(test, icp_halt_disable_cpu, icp_test_cpu_stays_on);
	KUNIT_EXPECT_EQ(test, icp_system_suspend(ctx->icp.dev), -EBUSY);
	KUNIT_EXPECT_TRUE(test, ctx->icp.wedged);
	KUNIT_EXPECT_FALSE(test, session->dead);
	KUNIT_EXPECT_TRUE(test, session->pm_held);
	KUNIT_EXPECT_EQ(test, ctx->releases, 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->icp.dev->power.usage_count), 1);
	KUNIT_EXPECT_TRUE(test, pm_runtime_enabled(ctx->icp.dev));
	ctx->icp.dev->driver->pm = NULL;
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(session), -EIO);
	KUNIT_EXPECT_EQ(test, ctx->releases, 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->icp.dev->power.usage_count), 0);
}

struct icp_context_pm_test {
	struct icp_a5 icp;
	unsigned int resumes, suspends;
	int self_resume;
	bool resuming, child_present;
};

static int icp_context_test_resume(struct device *dev)
{
	struct icp_context_pm_test *ctx = dev_get_drvdata(dev);

	ctx->resumes++;
	ctx->resuming = dev->power.runtime_status == RPM_RESUMING;
	ctx->child_present = ctx->icp.context && device_is_registered(&ctx->icp.context->dev);
	/* The synchronous form used by device_add() would wait for this callback. */
	ctx->self_resume = __pm_runtime_resume(dev, RPM_NOWAIT);
	return 0;
}

static int icp_context_test_suspend(struct device *dev)
{
	struct icp_context_pm_test *ctx = dev_get_drvdata(dev);

	ctx->suspends++;
	return 0;
}

static const struct dev_pm_ops icp_context_test_pm_ops = {
	.runtime_resume = icp_context_test_resume,
	.runtime_suspend = icp_context_test_suspend,
};

static void icp_context_test_exit(void *data)
{
	struct icp_context_pm_test *ctx = data;

	pm_runtime_disable(ctx->icp.dev);
	while (atomic_read(&ctx->icp.dev->power.usage_count) > 0)
		pm_runtime_put_noidle(ctx->icp.dev);
	if (ctx->icp.context)
		platform_device_unregister(ctx->icp.context);
	pm_runtime_set_suspended(ctx->icp.dev);
}

static void icp_context_registered_before_runtime_resume(struct kunit *test)
{
	struct icp_context_pm_test *ctx;
	struct device_driver *driver;
	struct platform_device *context;
	unsigned int i;
	int ret;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	driver = kunit_driver_create(test, "icp-context-pm");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, driver);
	driver->pm = &icp_context_test_pm_ops;
	ctx->icp.dev = kunit_device_register_with_driver(test, "icp-context", driver);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, ctx->icp.dev);
	dev_set_drvdata(ctx->icp.dev, ctx);
	ret = kunit_add_action_or_reset(test, icp_context_test_exit, ctx);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_ASSERT_FALSE(test, pm_runtime_enabled(ctx->icp.dev));
	ret = icp_register_context_device(&ctx->icp, NULL);
	KUNIT_ASSERT_EQ(test, ret, 0);
	context = ctx->icp.context;
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->icp.dev->power.usage_count), 0);
	pm_runtime_enable(ctx->icp.dev);
	for (i = 0; i < 2; i++) {
		KUNIT_ASSERT_EQ(test, pm_runtime_resume_and_get(ctx->icp.dev), 0);
		KUNIT_EXPECT_TRUE(test, ctx->resuming);
		KUNIT_EXPECT_TRUE(test, ctx->child_present);
		KUNIT_EXPECT_EQ(test, ctx->self_resume, -EINPROGRESS);
		KUNIT_EXPECT_PTR_EQ(test, ctx->icp.context, context);
		KUNIT_ASSERT_EQ(test, pm_runtime_put_sync_suspend(ctx->icp.dev), 0);
	}
	KUNIT_EXPECT_EQ(test, ctx->resumes, 2);
	KUNIT_EXPECT_EQ(test, ctx->suspends, 2);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->icp.dev->power.usage_count), 0);
}

static void icp_dma_fixed_window_reservations(struct kunit *test)
{
	struct iommu_resv_region low = {
		.start = 0, .length = 0x10c00000, .type = IOMMU_RESV_RESERVED,
	};
	struct iommu_resv_region high = {
		.start = 0xba800000, .length = 0x45800000, .type = IOMMU_RESV_RESERVED,
	};
	LIST_HEAD(regions);

	list_add_tail(&high.list, &regions);
	list_add_tail(&low.list, &regions);
	KUNIT_EXPECT_TRUE(test, icp_reserved_range(&regions, 0, 0x10c00000));
	KUNIT_EXPECT_TRUE(test, icp_reserved_range(&regions, 0xba800000, 0x100000000ULL));
	/* An image-aperture allocation must not be mistaken for a reservation. */
	KUNIT_EXPECT_FALSE(test, icp_reserved_range(&regions, 0, 0x100000000ULL));
	low.length--;
	KUNIT_EXPECT_FALSE(test, icp_reserved_range(&regions, 0, 0x10c00000));
}

static void icp_dma_reservation_union_and_types(struct kunit *test)
{
	struct iommu_resv_region first = {
		.start = 0, .length = 0x07400000, .type = IOMMU_RESV_RESERVED,
	};
	struct iommu_resv_region second = {
		.start = 0x07400000, .length = 0x09800000, .type = IOMMU_RESV_RESERVED,
	};
	struct iommu_resv_region overflow = {
		.start = U64_MAX - 1, .length = 4, .type = IOMMU_RESV_RESERVED,
	};
	LIST_HEAD(regions);

	list_add_tail(&second.list, &regions);
	list_add_tail(&overflow.list, &regions);
	list_add_tail(&first.list, &regions);
	KUNIT_EXPECT_TRUE(test, icp_reserved_range(&regions, 0, 0x10c00000));
	second.type = IOMMU_RESV_DIRECT;
	KUNIT_EXPECT_FALSE(test, icp_reserved_range(&regions, 0, 0x10c00000));
	second.type = IOMMU_RESV_RESERVED;
	second.start++;
	KUNIT_EXPECT_FALSE(test, icp_reserved_range(&regions, 0, 0x10c00000));
	KUNIT_EXPECT_FALSE(test, icp_reserved_range(&regions, U64_MAX - 1, U64_MAX));
}

static void icp_initialize_pc_policy_order(struct kunit *test)
{
	struct icp_session_test_context *ctx = icp_session_test_init(test);

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_EXPECT_FALSE(test, ctx->icp.pc_disabled);
	/* Fresh software fixture: no handles/jobs. The real ring initializer runs. */
	KUNIT_ASSERT_EQ(test, icp_initialize(&ctx->icp), 0);
	KUNIT_EXPECT_TRUE(test, ctx->icp.pc_disabled);
	KUNIT_ASSERT_EQ(test, ctx->commands, 5);
	KUNIT_EXPECT_EQ(test, ctx->types[0], ICP_HFI_CMD_SYS_INIT);
	KUNIT_EXPECT_EQ(test, ctx->types[1], ICP_HFI_CMD_SYS_SET_PROPERTY);
	KUNIT_EXPECT_EQ(test, ctx->opcodes[1], 2);
	KUNIT_EXPECT_EQ(test, ctx->types[2], ICP_HFI_CMD_SYS_SET_PROPERTY);
	KUNIT_EXPECT_EQ(test, ctx->opcodes[2], ICP_HFI_PROP_FW_DUMP_CFG);
	KUNIT_EXPECT_EQ(test, ctx->types[3], ICP_HFI_CMD_SYS_SET_PROPERTY);
	KUNIT_EXPECT_EQ(test, ctx->opcodes[3], 5);
	KUNIT_EXPECT_EQ(test, ctx->types[4], ICP_HFI_CMD_SYS_PING);
	KUNIT_EXPECT_EQ(test, ctx->responder_error, 0);
}

static void icp_initialize_ping_failure_has_no_pc_proof(struct kunit *test)
{
	struct icp_session_test_context *ctx = icp_session_test_init(test);

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->fail_opcode = ICP_HFI_CMD_SYS_PING;
	ctx->failure = ICP_TEST_SHORT_REPLY;
	KUNIT_EXPECT_EQ(test, icp_initialize(&ctx->icp), -EPROTO);
	KUNIT_EXPECT_FALSE(test, ctx->icp.pc_disabled);
	KUNIT_EXPECT_EQ(test, ctx->commands, 5);
	KUNIT_EXPECT_EQ(test, ctx->responder_error, 0);
}

static const struct icp_ipe_config icp_process_test_config = {
	.width = 128, .height = 96, .stride = 128,
};

static void icp_process_test_close_images(struct icp_session_test_context *ctx)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ctx->image); i++)
		if (ctx->image[i].caller) {
			dma_buf_put(ctx->image[i].caller);
			ctx->image[i].caller = NULL;
		}
	flush_delayed_fput();
}

static void icp_process_rejects_unqualified_pc_policy(struct kunit *test)
{
	struct icp_session_test_context *ctx = icp_process_test_init(test);
	struct icp_ipe_process_status status = { true, true, true };
	struct icp_ipe_requirements requirements;
	struct icp_ipe_session *session;

	if (!ctx)
		return;
	KUNIT_ASSERT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &session), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_configure(session, &icp_process_test_config,
		&requirements), 0);
	KUNIT_EXPECT_FALSE(test, ctx->icp.pc_disabled);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_process(session, ctx->image[0].caller,
		ctx->image[1].caller, ctx->frame_request, &status), -EOPNOTSUPP);
	KUNIT_EXPECT_FALSE(test, status.frame_completed);
	KUNIT_EXPECT_FALSE(test, status.dma_retained);
	KUNIT_EXPECT_FALSE(test, status.dma_uncertain);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_process(session, ctx->image[0].caller,
		ctx->image[1].caller, ctx->frame_request, NULL), -EINVAL);
	KUNIT_EXPECT_EQ(test, ctx->work_allocations, 0);
	KUNIT_EXPECT_EQ(test, ctx->image[0].attached, 0);
	KUNIT_EXPECT_EQ(test, ctx->frames, 0);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(session), 0);
}

static void icp_process_roundtrip_with_stale_frame(struct kunit *test)
{
	struct icp_session_test_context *ctx = icp_process_test_init(test);
	struct icp_ipe_process_status status = {};
	struct icp_ipe_requirements requirements;
	struct icp_ipe_session *session;
	unsigned int i;

	if (!ctx)
		return;
	KUNIT_ASSERT_EQ(test, icp_initialize(&ctx->icp), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &session), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_configure(session, &icp_process_test_config,
		&requirements), 0);
	ctx->stale_frame = true;
	status = (struct icp_ipe_process_status) { true, true, true };
	KUNIT_EXPECT_EQ(test, icp_ipe_session_process(session, ctx->image[0].caller,
		ctx->image[0].caller, ctx->frame_request, &status), -EINVAL);
	KUNIT_EXPECT_FALSE(test, status.frame_completed);
	KUNIT_EXPECT_FALSE(test, status.dma_retained);
	KUNIT_EXPECT_FALSE(test, status.dma_uncertain);
	KUNIT_EXPECT_EQ(test, ctx->work_allocations, 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_process(session, ctx->image[0].caller,
		ctx->image[1].caller, ctx->frame_request, &status), 0);
	KUNIT_EXPECT_TRUE(test, status.frame_completed);
	KUNIT_EXPECT_FALSE(test, status.dma_retained);
	KUNIT_EXPECT_FALSE(test, status.dma_uncertain);
	KUNIT_EXPECT_PTR_EQ(test, session->job, NULL);
	KUNIT_EXPECT_FALSE(test, session->frame_submitted);
	KUNIT_EXPECT_TRUE(test, session->imports.work.mapped);
	KUNIT_EXPECT_EQ(test, ctx->frames, 1);
	KUNIT_EXPECT_EQ(test, ctx->stale_replies, 1);
	/* CONFIG_IO and five work buffers, kept for the next frame. No image. */
	KUNIT_EXPECT_EQ(test, ctx->maps, 6);
	KUNIT_EXPECT_EQ(test, ctx->unmaps, 0);
	KUNIT_EXPECT_EQ(test, ctx->work_allocations, 5);
	KUNIT_EXPECT_EQ(test, ctx->work_frees, 0);
	/* One command maps all of them. */
	KUNIT_EXPECT_EQ(test, ctx->commands, 10);
	KUNIT_EXPECT_EQ(test, ctx->opcodes[8], ICP_HFI_OP_MEM_MAP);
	KUNIT_EXPECT_EQ(test, ctx->opcodes[9], ICP_HFI_OP_IPE_FRAME_PROCESS);
	for (i = 0; i < 2; i++) {
		KUNIT_EXPECT_EQ(test, ctx->image[i].mapped, 1);
		KUNIT_EXPECT_EQ(test, ctx->image[i].unmapped, 1);
		KUNIT_EXPECT_EQ(test, ctx->image[i].detached, 1);
	}
	icp_process_test_close_images(ctx);
	KUNIT_EXPECT_EQ(test, ctx->image[0].released, 1);
	KUNIT_EXPECT_EQ(test, ctx->image[1].released, 1);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(session), 0);
	KUNIT_EXPECT_EQ(test, ctx->unmaps, 6);
	KUNIT_EXPECT_EQ(test, ctx->opcodes[10], ICP_HFI_OP_IPE_ABORT);
	KUNIT_EXPECT_EQ(test, ctx->opcodes[11], ICP_HFI_OP_MEM_UNMAP);
	KUNIT_EXPECT_EQ(test, ctx->opcodes[12], ICP_HFI_OP_MEM_UNMAP);
	KUNIT_EXPECT_EQ(test, ctx->opcodes[13], ICP_HFI_OP_IPE_DESTROY);
	for (i = 0; i < 5; i++) {
		KUNIT_EXPECT_EQ(test, ctx->unmap_iova[i], ctx->map_iova[1 + i]);
		KUNIT_EXPECT_EQ(test, ctx->unmap_size[i], ctx->map_size[1 + i]);
	}
	KUNIT_EXPECT_EQ(test, ctx->work_frees, 5);
	KUNIT_EXPECT_EQ(test, ctx->dma_error, 0);
	KUNIT_EXPECT_EQ(test, ctx->responder_error, 0);
}

struct icp_process_test_job {
	struct work_struct work;
	struct icp_session_test_context *ctx;
	struct icp_ipe_session *session;
	struct icp_ipe_process_status status;
	int ret;
};

static void icp_process_test_run(struct work_struct *work)
{
	struct icp_process_test_job *job = container_of(work, struct icp_process_test_job, work);

	job->ret = icp_ipe_session_process(job->session, job->ctx->image[0].caller,
					   job->ctx->image[1].caller, job->ctx->frame_request,
					   &job->status);
}

/* While the firmware owns one session's frame, another session opens and closes. */
static void icp_process_frame_leaves_others_running(struct kunit *test)
{
	struct icp_session_test_context *ctx = icp_process_test_init(test);
	struct icp_ipe_requirements requirements;
	struct icp_ipe_session *other = NULL;
	struct icp_process_test_job job = { .ctx = ctx, .ret = -EINPROGRESS };
	unsigned long held;

	if (!ctx)
		return;
	KUNIT_ASSERT_EQ(test, icp_initialize(&ctx->icp), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &job.session), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_configure(job.session, &icp_process_test_config,
		&requirements), 0);
	ctx->hold_frame = true;
	INIT_WORK_ONSTACK(&job.work, icp_process_test_run);
	queue_work(system_dfl_wq, &job.work);
	held = wait_for_completion_timeout(&ctx->held_frame, HZ / 2);
	KUNIT_EXPECT_NE(test, held, 0);
	if (held) {
		KUNIT_EXPECT_EQ(test, ctx->icp.frames, 1);
		KUNIT_EXPECT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &other), 0);
		if (other)
			KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(other), 0);
		KUNIT_EXPECT_EQ(test, job.ret, -EINPROGRESS);
		icp_receive(&ctx->icp, ctx->held, ctx->held_bytes);
	}
	flush_work(&job.work);
	destroy_work_on_stack(&job.work);
	KUNIT_EXPECT_EQ(test, job.ret, 0);
	KUNIT_EXPECT_TRUE(test, job.status.frame_completed);
	KUNIT_EXPECT_FALSE(test, job.status.dma_retained);
	KUNIT_EXPECT_EQ(test, ctx->icp.frames, 0);
	icp_process_test_close_images(ctx);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(job.session), 0);
	KUNIT_EXPECT_EQ(test, ctx->responder_error, 0);
}

static void icp_process_tf_first_history_reset(struct kunit *test)
{
	struct icp_session_test_context *ctx = icp_process_test_init(test);
	struct icp_ipe_process_status status = {};
	struct icp_ipe_requirements requirements;
	struct icp_ipe_config config = icp_process_test_config;
	struct icp_ipe_session *session;
	struct icp_ipe_iq *iq;
	unsigned int run;

	if (!ctx)
		return;
	iq = kunit_kzalloc(test, sizeof(*iq), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, iq);
	iq->tf_enable = true;
	iq->tf.params[0] = 1;
	iq->tf.params[43] = 0;
	iq->tf.refinement[27] = 1;
	config.tf_enable = true;
	KUNIT_ASSERT_EQ(test, icp_initialize(&ctx->icp), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &session), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_configure(session, &config, &requirements), 0);
	for (run = 0; run < 2; run++) {
		KUNIT_ASSERT_EQ(test, icp_ipe_session_process_iq(session,
			ctx->image[0].caller, ctx->image[1].caller,
			iq, ctx->frame_request, &status), 0);
		KUNIT_EXPECT_TRUE(test, status.frame_completed);
		KUNIT_EXPECT_FALSE(test, status.dma_retained);
		KUNIT_EXPECT_FALSE(test, status.dma_uncertain);
		KUNIT_EXPECT_PTR_EQ(test, session->job, NULL);
		KUNIT_EXPECT_EQ(test, ctx->maps, 7); /* CONFIG_IO and six work buffers. */
		KUNIT_EXPECT_EQ(test, ctx->unmaps, 0);
	}
	KUNIT_EXPECT_EQ(test, session->tf_history.write, 0);
	KUNIT_EXPECT_TRUE(test, session->tf_history.valid);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_reset_tf(session), 0);
	KUNIT_EXPECT_EQ(test, session->tf_history.write, 0);
	KUNIT_EXPECT_FALSE(test, session->tf_history.valid);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_process_iq(session, ctx->image[0].caller,
		ctx->image[1].caller, iq, ctx->frame_request, &status), 0);
	KUNIT_EXPECT_EQ(test, ctx->maps, 7);
	KUNIT_EXPECT_EQ(test, ctx->unmaps, 0);
	KUNIT_EXPECT_EQ(test, ctx->work_frees, 0);
	icp_process_test_close_images(ctx);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(session), 0);
	KUNIT_EXPECT_EQ(test, ctx->unmaps, 7);
	KUNIT_EXPECT_EQ(test, ctx->work_frees, ctx->work_allocations);
	KUNIT_EXPECT_EQ(test, ctx->responder_error, 0);
}

static void icp_process_failure_retains_images(struct kunit *test,
					      enum icp_session_test_failure failure)
{
	struct icp_session_test_context *ctx = icp_process_test_init(test);
	struct icp_ipe_process_status status = {};
	struct icp_ipe_requirements requirements;
	struct icp_ipe_session *session;
	int expected = failure == ICP_TEST_TIMEOUT ? -ETIMEDOUT : -EREMOTEIO;

	if (!ctx)
		return;
	KUNIT_ASSERT_EQ(test, icp_initialize(&ctx->icp), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &session), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_configure(session, &icp_process_test_config,
		&requirements), 0);
	ctx->fail_opcode = ICP_HFI_OP_IPE_FRAME_PROCESS;
	ctx->failure = failure;
	KUNIT_EXPECT_EQ(test, icp_ipe_session_process(session, ctx->image[0].caller,
		ctx->image[1].caller, ctx->frame_request, &status), expected);
	KUNIT_EXPECT_FALSE(test, status.frame_completed);
	KUNIT_EXPECT_TRUE(test, status.dma_retained);
	KUNIT_EXPECT_TRUE(test, status.dma_uncertain);
	KUNIT_ASSERT_NOT_NULL(test, session->job);
	KUNIT_EXPECT_TRUE(test, session->frame_submitted);
	KUNIT_EXPECT_TRUE(test, session->imports.work.mapped);
	KUNIT_EXPECT_EQ(test, ctx->work_frees, 0);
	icp_process_test_close_images(ctx);
	KUNIT_EXPECT_EQ(test, ctx->image[0].released, 0);
	KUNIT_EXPECT_EQ(test, ctx->image[1].released, 0);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(session), expected);
	mutex_lock(&ctx->icp.session_lock);
	KUNIT_EXPECT_EQ(test, icp_retire_sessions(&ctx->icp), -EBUSY);
	KUNIT_EXPECT_EQ(test, ctx->work_frees, 0);
	/* Explicit test-only independent engine STOP; no DMA or AXI was emulated. */
	session->frame_submitted = false;
	KUNIT_EXPECT_EQ(test, icp_retire_sessions(&ctx->icp), 0);
	mutex_unlock(&ctx->icp.session_lock);
	flush_delayed_fput();
	KUNIT_EXPECT_EQ(test, ctx->work_frees, 5);
	KUNIT_EXPECT_EQ(test, ctx->image[0].released, 1);
	KUNIT_EXPECT_EQ(test, ctx->image[1].released, 1);
	KUNIT_EXPECT_TRUE(test, list_empty(&ctx->icp.sessions));
	KUNIT_EXPECT_EQ(test, ctx->responder_error, 0);
}

static void icp_process_nested_error_quarantines(struct kunit *test)
{
	icp_process_failure_retains_images(test, ICP_TEST_PAYLOAD_ERROR);
}

static void icp_process_timeout_quarantines(struct kunit *test)
{
	icp_process_failure_retains_images(test, ICP_TEST_TIMEOUT);
}

static void icp_process_full_ring_does_not_publish_frame(struct kunit *test)
{
	struct icp_session_test_context *ctx = icp_process_test_init(test);
	struct icp_ipe_process_status status = {};
	struct icp_ipe_requirements requirements;
	struct icp_ipe_session *session;

	if (!ctx)
		return;
	KUNIT_ASSERT_EQ(test, icp_initialize(&ctx->icp), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &session), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_configure(session, &icp_process_test_config,
		&requirements), 0);
	ctx->full_on_map = 6;
	KUNIT_EXPECT_EQ(test, icp_ipe_session_process(session, ctx->image[0].caller,
		ctx->image[1].caller, ctx->frame_request, &status), -ENOSPC);
	KUNIT_EXPECT_FALSE(test, status.frame_completed);
	KUNIT_EXPECT_TRUE(test, status.dma_retained);
	KUNIT_EXPECT_FALSE(test, status.dma_uncertain);
	KUNIT_ASSERT_NOT_NULL(test, session->job);
	KUNIT_EXPECT_FALSE(test, session->frame_submitted);
	KUNIT_EXPECT_TRUE(test, session->imports.work.mapped);
	KUNIT_EXPECT_EQ(test, ctx->frames, 0);
	KUNIT_EXPECT_EQ(test, ctx->work_frees, 0);
	icp_process_test_close_images(ctx);
	KUNIT_EXPECT_EQ(test, ctx->image[0].released, 0);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(session), -ENOSPC);
	/* Model confirmed A5 halt: only MEM_MAP/config, no frame was published. */
	mutex_lock(&ctx->icp.session_lock);
	KUNIT_EXPECT_EQ(test, icp_retire_sessions(&ctx->icp), 0);
	mutex_unlock(&ctx->icp.session_lock);
	flush_delayed_fput();
	KUNIT_EXPECT_EQ(test, ctx->work_frees, 5);
	KUNIT_EXPECT_EQ(test, ctx->image[0].released, 1);
	KUNIT_EXPECT_EQ(test, ctx->image[1].released, 1);
	KUNIT_EXPECT_EQ(test, ctx->responder_error, 0);
}

static void icp_process_completed_frame_unmap_failure(struct kunit *test)
{
	struct icp_session_test_context *ctx = icp_process_test_init(test);
	struct icp_ipe_process_status status = {};
	struct icp_ipe_requirements requirements;
	struct icp_ipe_session *session;

	if (!ctx)
		return;
	KUNIT_ASSERT_EQ(test, icp_initialize(&ctx->icp), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &session), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_configure(session, &icp_process_test_config,
		&requirements), 0);
	ctx->fail_opcode = ICP_HFI_OP_MEM_UNMAP;
	ctx->failure = ICP_TEST_REMOTE_ERROR;
	KUNIT_EXPECT_EQ(test, icp_ipe_session_process(session, ctx->image[0].caller,
		ctx->image[1].caller, ctx->frame_request, &status), 0);
	KUNIT_EXPECT_TRUE(test, status.frame_completed);
	KUNIT_EXPECT_FALSE(test, status.dma_retained);
	KUNIT_EXPECT_FALSE(test, status.dma_uncertain);
	KUNIT_EXPECT_PTR_EQ(test, session->job, NULL);
	KUNIT_EXPECT_FALSE(test, session->frame_submitted);
	KUNIT_EXPECT_TRUE(test, session->imports.work.mapped);
	KUNIT_EXPECT_EQ(test, ctx->frames, 1);
	KUNIT_EXPECT_EQ(test, ctx->work_frees, 0);
	icp_process_test_close_images(ctx);
	KUNIT_EXPECT_EQ(test, ctx->image[0].released, 1);
	KUNIT_EXPECT_EQ(test, ctx->image[1].released, 1);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(session), -EREMOTEIO);
	KUNIT_EXPECT_EQ(test, ctx->work_frees, 0);
	/* FRAME completed; model A5 halt before retiring its still-owned mappings. */
	mutex_lock(&ctx->icp.session_lock);
	KUNIT_EXPECT_EQ(test, icp_retire_sessions(&ctx->icp), 0);
	mutex_unlock(&ctx->icp.session_lock);
	flush_delayed_fput();
	KUNIT_EXPECT_EQ(test, ctx->work_frees, 5);
	KUNIT_EXPECT_EQ(test, ctx->image[0].released, 1);
	KUNIT_EXPECT_EQ(test, ctx->image[1].released, 1);
	KUNIT_EXPECT_EQ(test, ctx->dma_error, 0);
	KUNIT_EXPECT_EQ(test, ctx->responder_error, 0);
}

struct icp_cold_test_domain {
	struct generic_pm_domain domain;
	struct device *dev;
	bool attached, runtime_enabled;
};

static void icp_cold_test_cleanup(void *data)
{
	struct icp_cold_test_domain *entry = data;

	if (entry->runtime_enabled) {
		while (atomic_read(&entry->dev->power.usage_count) > 0)
			pm_runtime_put_noidle(entry->dev);
		pm_runtime_disable(entry->dev);
	}
	if (entry->attached)
		pm_genpd_remove_device(entry->dev);
	pm_genpd_remove(&entry->domain);
}

static void icp_cold_test_unregister_device(void *data)
{
	root_device_unregister(data);
}

/* The BPS and both IPEs, each alone in a real power domain that is off. */
static struct icp_cold_test_domain *icp_cold_test_domains(struct kunit *test,
							   struct device *domains[3])
{
	static const char * const names[] = { "icp-cold-bps", "icp-cold-ipe0", "icp-cold-ipe1" };
	struct icp_cold_test_domain *entries;
	unsigned int i;

	entries = kunit_kcalloc(test, ARRAY_SIZE(names), sizeof(*entries), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, entries);
	for (i = 0; i < ARRAY_SIZE(names); i++) {
		/* genpd attachment must happen before a device binds to a driver. */
		entries[i].dev = root_device_register(names[i]);
		KUNIT_ASSERT_NOT_ERR_OR_NULL(test, entries[i].dev);
		KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test,
			icp_cold_test_unregister_device, entries[i].dev), 0);
		entries[i].domain.name = names[i];
		KUNIT_ASSERT_EQ(test, pm_genpd_init(&entries[i].domain, NULL, true), 0);
		KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test, icp_cold_test_cleanup,
			&entries[i]), 0);
		KUNIT_ASSERT_EQ(test, pm_genpd_add_device(&entries[i].domain, entries[i].dev), 0);
		entries[i].attached = true;
		domains[i] = entries[i].dev;
	}
	return entries;
}

static void icp_cold_domains_follow_genpd_state(struct kunit *test)
{
	struct icp_cold_test_domain *entries;
	struct device *domains[3], *missing;

	if (!IS_ENABLED(CONFIG_PM_GENERIC_DOMAINS)) {
		kunit_skip(test, "requires the actual genpd core");
		return;
	}
	entries = icp_cold_test_domains(test, domains);
	KUNIT_EXPECT_EQ(test, icp_require_cold_domains(domains, 3), 0);
	/* Exercise actual genpd runtime transitions, without power-controller MMIO. */
	pm_runtime_enable(domains[2]);
	entries[2].runtime_enabled = true;
	KUNIT_ASSERT_EQ(test, pm_runtime_resume_and_get(domains[2]), 0);
	KUNIT_EXPECT_EQ(test, icp_require_cold_domains(domains, 3), -EBUSY);
	KUNIT_ASSERT_EQ(test, pm_runtime_put_sync_suspend(domains[2]), 0);
	KUNIT_EXPECT_EQ(test, icp_require_cold_domains(domains, 3), 0);
	missing = root_device_register("icp-cold-missing");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, missing);
	KUNIT_ASSERT_EQ(test, kunit_add_action_or_reset(test,
		icp_cold_test_unregister_device, missing), 0);
	domains[1] = missing;
	KUNIT_EXPECT_EQ(test, icp_require_cold_domains(domains, 3), -ENODEV);
	domains[1] = NULL;
	KUNIT_EXPECT_EQ(test, icp_require_cold_domains(domains, 3), -ENODEV);
}

struct icp_halt_test_context {
	struct icp_a5 icp;
	u32 stuck_control, disabled_control;
	unsigned int disables;
};

/* Run the real CONTROL write, then model the observed withdrawal of WFI. */
static void icp_halt_test_disable(struct icp_a5 *icp)
{
	struct icp_halt_test_context *ctx = container_of(icp, typeof(*ctx), icp);
	struct kunit *test = kunit_get_current_test();

	kunit_deactivate_static_stub(test, icp_halt_disable_cpu);
	icp_halt_disable_cpu(icp);
	ctx->disables++;
	ctx->disabled_control = readl(icp->sierra + A5_CONTROL);
	writel(0x200, icp->sierra + A5_STATUS);
	writel(ctx->disabled_control | ctx->stuck_control, icp->sierra + A5_CONTROL);
}

static struct icp_halt_test_context *icp_halt_test_init(struct kunit *test, const char *name)
{
	struct icp_halt_test_context *ctx;
	struct icp_a5 *icp;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	icp = &ctx->icp;
	icp->dev = kunit_device_register(test, name);
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, icp->dev);
	icp->sierra = (void __iomem *)kunit_kzalloc(test, SZ_4K, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, icp->sierra);
	spin_lock_init(&icp->reply_lock);
	INIT_LIST_HEAD(&icp->waiters);
	init_waitqueue_head(&icp->idle);
	icp->started = true;
	icp->hfi_ready = true;
	icp->pc_disabled = true;
	/* Exercise CPU stop without an HFI responder; preserve an earlier fault. */
	atomic_set(&icp->fault, -EIO);
	writel(A5_ENABLE | A5_WAKE | A5_CLOCK_GATE_WFI, icp->sierra + A5_CONTROL);
	writel(0x280, icp->sierra + A5_STATUS);
	writel(0x10, icp->sierra + A5_RESET);
	writel(A5_HOST_IRQ, icp->sierra + A5_INT_ENABLE);
	writel(1, icp->sierra + HFI_INIT_REQUEST);
	kunit_activate_static_stub(test, icp_halt_disable_cpu, icp_halt_test_disable);
	return ctx;
}

static void icp_halt_test_expect_disable(struct kunit *test,
					 struct icp_halt_test_context *ctx)
{
	KUNIT_EXPECT_EQ(test, ctx->disables, 1);
	KUNIT_EXPECT_EQ(test, ctx->disabled_control, A5_CLOCK_GATE_WFI);
	KUNIT_EXPECT_EQ(test, readl(ctx->icp.sierra + A5_RESET), 0x10);
	KUNIT_EXPECT_EQ(test, readl(ctx->icp.sierra + A5_INT_ENABLE), 0);
	KUNIT_EXPECT_EQ(test, readl(ctx->icp.sierra + HFI_INIT_REQUEST), 0);
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->icp.fault), -EIO);
}

static void icp_halt_wfi_withdraws_after_disable(struct kunit *test)
{
	struct icp_halt_test_context *ctx = icp_halt_test_init(test, "icp-halt");

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	KUNIT_EXPECT_EQ(test, icp_halt(&ctx->icp), 0);
	icp_halt_test_expect_disable(test, ctx);
	KUNIT_EXPECT_EQ(test, readl(ctx->icp.sierra + A5_STATUS), 0x200);
	KUNIT_EXPECT_FALSE(test, ctx->icp.started);
	KUNIT_EXPECT_FALSE(test, ctx->icp.hfi_ready);
	KUNIT_EXPECT_FALSE(test, ctx->icp.pc_disabled);
	KUNIT_EXPECT_FALSE(test, ctx->icp.wedged);
}

/* A crashed firmware never idles (seen on the phone: status 0x200). */
static void icp_halt_without_wfi_disables_cpu(struct kunit *test)
{
	struct icp_halt_test_context *ctx = icp_halt_test_init(test, "icp-halt");

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	writel(0x200, ctx->icp.sierra + A5_STATUS);
	KUNIT_EXPECT_EQ(test, icp_halt(&ctx->icp), 0);
	icp_halt_test_expect_disable(test, ctx);
	KUNIT_EXPECT_FALSE(test, ctx->icp.started);
	KUNIT_EXPECT_FALSE(test, ctx->icp.hfi_ready);
	KUNIT_EXPECT_FALSE(test, ctx->icp.pc_disabled);
	KUNIT_EXPECT_FALSE(test, ctx->icp.wedged);
}

static void icp_halt_stuck_control_retains_owner(struct kunit *test)
{
	static const struct {
		const char *name;
		u32 bit;
	} cases[] = {
		{ "icp-halt-enable", A5_ENABLE },
		{ "icp-halt-wake", A5_WAKE },
	};
	struct icp_halt_test_context *ctx;
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		ctx = icp_halt_test_init(test, cases[i].name);
		KUNIT_ASSERT_NOT_NULL(test, ctx);
		ctx->stuck_control = cases[i].bit;
		KUNIT_EXPECT_EQ(test, icp_halt(&ctx->icp), -EBUSY);
		icp_halt_test_expect_disable(test, ctx);
		KUNIT_EXPECT_TRUE(test, ctx->icp.started);
		KUNIT_EXPECT_TRUE(test, ctx->icp.hfi_ready);
		KUNIT_EXPECT_TRUE(test, ctx->icp.pc_disabled);
		KUNIT_EXPECT_TRUE(test, ctx->icp.wedged);
	}
}

static void icp_halt_already_stopped_is_unchanged(struct kunit *test)
{
	struct icp_halt_test_context *ctx = icp_halt_test_init(test, "icp-halt");

	KUNIT_ASSERT_NOT_NULL(test, ctx);
	ctx->icp.started = false;
	KUNIT_EXPECT_EQ(test, icp_halt(&ctx->icp), 0);
	KUNIT_EXPECT_EQ(test, ctx->disables, 0);
	KUNIT_EXPECT_EQ(test, readl(ctx->icp.sierra + A5_CONTROL),
			A5_ENABLE | A5_WAKE | A5_CLOCK_GATE_WFI);
	KUNIT_EXPECT_EQ(test, readl(ctx->icp.sierra + A5_STATUS), 0x280);
	KUNIT_EXPECT_EQ(test, readl(ctx->icp.sierra + A5_INT_ENABLE), A5_HOST_IRQ);
	KUNIT_EXPECT_EQ(test, readl(ctx->icp.sierra + HFI_INIT_REQUEST), 1);
	KUNIT_EXPECT_TRUE(test, ctx->icp.hfi_ready);
	KUNIT_EXPECT_TRUE(test, ctx->icp.pc_disabled);
	KUNIT_EXPECT_FALSE(test, ctx->icp.wedged);
}

struct icp_boot_test_context {
	struct icp_a5 icp;
	unsigned int starts;
	bool queues_before_start;
};

/*
 * Deliberately model a reset which clears the GP bank. This is a regression
 * model, not a claim about observed silicon reset semantics. The actual boot
 * path must publish its queues and GP values after this boundary.
 */
static void icp_boot_test_reset(struct icp_a5 *icp)
{
	struct icp_boot_test_context *ctx = container_of(icp, typeof(*ctx), icp);
	u32 offset;

	ctx->starts++;
	ctx->queues_before_start = !!le32_to_cpu(icp->queues->hdr.version);
	for (offset = HFI_FW_VERSION; offset <= HFI_IMAGE_LEN; offset += sizeof(u32))
		writel(0, icp->sierra + offset);
	icp->started = true;
	/* End the poll without enabling a real IRQ: this test covers publication. */
	writel(2, icp->sierra + HFI_INIT_RESPONSE);
}

static void icp_boot_publishes_after_cpu_start(struct kunit *test)
{
	static const struct {
		u32 offset, value;
	} expected[] = {
		{ HFI_QUEUE_PTR, ICP_SHARED_IOVA },
		{ HFI_SFR_PTR, ICP_SHARED_IOVA + ICP_SFR_OFF },
		{ HFI_SHARED_PTR, ICP_SHARED_IOVA },
		{ HFI_SHARED_LEN, ICP_SHARED_SIZE },
		{ HFI_HEAP_PTR, ICP_SECHEAP_IOVA },
		{ HFI_HEAP_LEN, ICP_HEAP_SIZE },
		{ HFI_TRACE_PTR, ICP_QDSS_IOVA },
		{ HFI_TRACE_LEN, ICP_TRACE_SIZE },
		{ HFI_IMAGE_PTR, ICP_IMAGE_IOVA },
		{ HFI_IMAGE_LEN, ICP_HFI_IMAGE_SIZE },
		{ HFI_INIT_REQUEST, 1 },
	};
	struct icp_boot_test_context *ctx;
	struct icp_a5 *icp;
	unsigned int i;

	ctx = kunit_kzalloc(test, sizeof(*ctx), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, ctx);
	icp = &ctx->icp;
	icp->dev = kunit_device_register(test, "icp-boot");
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, icp->dev);
	icp->sierra = (void __iomem *)kunit_kzalloc(test, SZ_4K, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, icp->sierra);
	icp->shared = kunit_kzalloc(test, ICP_DMA_SIZE, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, icp->shared);
	icp->queues = icp->shared;
	kunit_activate_static_stub(test, icp_boot_start_cpu, icp_boot_test_reset);

	KUNIT_EXPECT_EQ(test, icp_boot(icp), -EPROTO);
	KUNIT_EXPECT_EQ(test, ctx->starts, 1);
	KUNIT_EXPECT_FALSE(test, ctx->queues_before_start);
	KUNIT_EXPECT_TRUE(test, icp->started);
	KUNIT_EXPECT_FALSE(test, icp->irq_enabled);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(icp->queues->hdr.num_q), 3);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(icp->shared + ICP_SFR_OFF), SZ_4K);
	for (i = 0; i < ARRAY_SIZE(expected); i++)
		KUNIT_EXPECT_EQ_MSG(test, readl(icp->sierra + expected[i].offset),
				    expected[i].value, "HFI register %#x", expected[i].offset);
}

/* Stock BPS clock rule: pixels x 1.2 x 30 / 0.76 rounded up to the next stock level. */
static void icp_bps_rate_levels(struct kunit *test)
{
	static const struct {
		u16 width, height;
		unsigned long rate;
	} sizes[] = {
		{ 2576, 1932, 360000000 }, { 3264, 2448, 432000000 },
		{ 4000, 3000, 600000000 }, { 4624, 3468, 600000000 },
		{ 9248, 6936, 600000000 },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(sizes); i++) {
		struct icp_still_mode mode = {
			.image = { { .width = sizes[i].width, .height = sizes[i].height } },
		};

		KUNIT_EXPECT_EQ(test, icp_bps_rate(&mode), sizes[i].rate);
	}
}

/* Stock IPE clock rule: pixels x 30 / 0.73 rounded up to the next stock level. */
static void icp_ipe_rate_levels(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, icp_ipe_rate(&icp_sm7150, 0), 340000000UL);
	/* 2016x1512, 7 stripes with a 16-pixel fetch margin: 2208 x 1512 */
	KUNIT_EXPECT_EQ(test, icp_ipe_rate(&icp_sm7150, 2208ULL * 1512), 340000000UL);
	/* 340 MHz x 0.73 / 30 = 8273333.3 pixels */
	KUNIT_EXPECT_EQ(test, icp_ipe_rate(&icp_sm7150, 8273333), 340000000UL);
	KUNIT_EXPECT_EQ(test, icp_ipe_rate(&icp_sm7150, 8273334), 430000000UL);
	/* 4032x3024, 14 stripes: 4448 x 3024 */
	KUNIT_EXPECT_EQ(test, icp_ipe_rate(&icp_sm7150, 4448ULL * 3024), 600000000UL);
	/* two such sessions stay at the top level */
	KUNIT_EXPECT_EQ(test, icp_ipe_rate(&icp_sm7150, 2 * 4448ULL * 3024), 600000000UL);
	/* SM7125 levels, and the clock table split of its single IPE. */
	KUNIT_EXPECT_EQ(test, icp_ipe_rate(&icp_sm7125, 0), 360000000UL);
	KUNIT_EXPECT_EQ(test, icp_ipe_rate(&icp_sm7125, 4448ULL * 3024), 600000000UL);
	{
		unsigned int first;

		KUNIT_EXPECT_EQ(test, icp_core_clocks(&icp_sm7125, 0, &first), 6);
		KUNIT_EXPECT_EQ(test, icp_core_clocks(&icp_sm7125, 2, &first), 4);
		KUNIT_EXPECT_STREQ(test, icp_sm7125.clock_names[first], "ipe0_ahb");
		KUNIT_EXPECT_EQ(test, icp_core_clocks(&icp_sm7150, 0, &first), 8);
		KUNIT_EXPECT_EQ(test, icp_core_clocks(&icp_sm7150, 3, &first), 4);
		KUNIT_EXPECT_STREQ(test, icp_sm7150.clock_names[first], "ipe1_ahb");
	}
}

static bool icp_session_test_bps_frame(struct icp_session_test_context *ctx, u32 iova)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(ctx->work); i++)
		if (ctx->work[i].cpu && ctx->work[i].dma == iova - ICP_BPS_FRAME_AT &&
		    ctx->work[i].size >= ICP_BPS_FW_SIZE)
			return le32_to_cpup(ctx->work[i].cpu + ICP_BPS_FRAME_AT) >=
			       ICP_IMAGE_IOVA;
	return false;
}

struct icp_bps_test {
	struct icp_session_test_context *ctx;
	struct icp_ipe_session *session;
	unsigned int num;
	struct icp_process_test_image image[ICP_BPS_MAX_IMAGES];
	struct dma_buf *buf[ICP_BPS_MAX_IMAGES];
};

/* A configured BPS session and its fake images; NULL: fake DMA is unavailable. */
static struct icp_bps_test *icp_bps_test_init(struct kunit *test,
					      const struct icp_still_mode *mode)
{
	struct icp_bps_test *t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	struct icp_bps_template *tmpl;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, mode);
	tmpl = kunit_kzalloc(test, sizeof(*tmpl) + mode->bps_more, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	KUNIT_ASSERT_NOT_NULL(test, tmpl);
	t->ctx = icp_process_test_init(test);
	if (!t->ctx)
		return NULL;
	t->num = icp_still_num_images(mode);
	for (i = 0; i < t->num; i++) {
		DEFINE_DMA_BUF_EXPORT_INFO(export);

		t->image[i].iova = ICP_IMAGE_IOVA + SZ_128M + i * SZ_32M;
		t->image[i].size = PAGE_ALIGN(icp_still_size(mode, i));
		export.ops = &icp_process_test_image_ops;
		export.size = t->image[i].size;
		export.flags = O_RDWR;
		export.priv = &t->image[i];
		t->buf[i] = dma_buf_export(&export);
		KUNIT_ASSERT_FALSE(test, IS_ERR(t->buf[i]));
	}
	/* The green balance has its noise filter on, as in a job with nothing off. */
	put_unaligned_le32(1, tmpl->iq + 164);
	KUNIT_ASSERT_EQ(test, icp_initialize(&t->ctx->icp), 0);
	KUNIT_ASSERT_EQ(test, icp_bps_session_create(t->ctx->icp.dev, mode, tmpl, &t->session), 0);
	return t;
}

/* Drop the caller's references: only a session's imports remain. */
static void icp_bps_test_close(struct icp_bps_test *t)
{
	unsigned int i;

	for (i = 0; i < t->num; i++)
		dma_buf_put(t->buf[i]);
	flush_delayed_fput();
}

static void icp_bps_roundtrip_mode(struct kunit *test, const struct icp_still_mode *mode)
{
	struct icp_bps_test *t = icp_bps_test_init(test, mode);
	struct icp_bps_params *p = kunit_kzalloc(test, sizeof(*p), GFP_KERNEL);
	struct icp_ipe_process_status status = {};
	struct icp_session_test_context *ctx;
	struct dma_buf *twice[ICP_BPS_MAX_IMAGES];
	struct icp_ipe_requirements requirements;
	unsigned int i;

	if (!t)
		return;
	ctx = t->ctx;
	KUNIT_ASSERT_NOT_NULL(test, p);
	KUNIT_EXPECT_EQ(test, ctx->maps, 4); /* CONFIG_IO and three work buffers. */
	/* Neither engine's calls take the other's session. */
	KUNIT_EXPECT_EQ(test, icp_ipe_session_configure(t->session, &icp_session_test_config,
							&requirements), -EINVAL);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_process(t->session, t->buf[0], t->buf[1],
						      1, &status), -EINVAL);
	memcpy(twice, t->buf, sizeof(twice));
	twice[t->num - 1] = twice[0];
	KUNIT_EXPECT_EQ(test, icp_bps_session_process(t->session, twice, p, 1, &status),
			-EINVAL);
	twice[t->num - 1] = NULL;
	KUNIT_EXPECT_EQ(test, icp_bps_session_process(t->session, twice, p, 1, &status),
			-EINVAL);
	for (i = 0; i < 2; i++) {
		KUNIT_ASSERT_EQ(test, icp_bps_session_process(t->session, t->buf, p, i + 1,
							      &status), 0);
		KUNIT_EXPECT_TRUE(test, status.frame_completed);
		KUNIT_EXPECT_FALSE(test, status.dma_retained);
		KUNIT_EXPECT_FALSE(test, status.dma_uncertain);
	}
	KUNIT_EXPECT_EQ(test, ctx->frames, 2);
	KUNIT_EXPECT_EQ(test, ctx->maps, 4 + 2 * t->num);
	KUNIT_EXPECT_EQ(test, ctx->unmaps, 2 * t->num);
	for (i = 0; i < t->num; i++) {
		KUNIT_EXPECT_EQ(test, t->image[i].mapped, 2);
		KUNIT_EXPECT_EQ(test, t->image[i].unmapped, 2);
	}
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(t->session), 0);
	KUNIT_EXPECT_EQ(test, ctx->unmaps, ctx->maps);
	KUNIT_EXPECT_EQ(test, ctx->work_frees, 3);
	KUNIT_EXPECT_EQ(test, ctx->releases, 1);
	KUNIT_EXPECT_TRUE(test, list_empty(&ctx->icp.sessions));
	icp_bps_test_close(t);
	for (i = 0; i < t->num; i++)
		KUNIT_EXPECT_EQ(test, t->image[i].released, 1);
	KUNIT_EXPECT_EQ(test, ctx->responder_error, 0);
}

/* The smallest size: buffers of the main sensor's would not show a wrong check. */
static void icp_bps_roundtrip(struct kunit *test)
{
	icp_bps_roundtrip_mode(test, icp_still_mode_find(2576, 1932));
}

static void icp_bps_roundtrip_frame(struct kunit *test)
{
	icp_bps_roundtrip_mode(test, &icp_bps_modes_frame[0]);
}

static void icp_bps_roundtrip_to_plain(struct kunit *test)
{
	icp_bps_roundtrip_mode(test, &icp_bps_mode_to_plain);
}

static void icp_bps_roundtrip_from_plain(struct kunit *test)
{
	icp_bps_roundtrip_mode(test, &icp_bps_mode_from_plain);
}

/*
 * A buffer for the DS4 plane where the plain raw goes: refused before the firmware sees
 * any address, nothing stays mapped, and the session still takes a good job.
 */
static void icp_bps_short_buffer(struct kunit *test, const struct icp_still_mode *mode,
				 enum icp_still_image plain)
{
	struct icp_bps_test *t = icp_bps_test_init(test, mode);
	struct icp_bps_params *p = kunit_kzalloc(test, sizeof(*p), GFP_KERNEL);
	const size_t shorter[] = { PAGE_ALIGN(4800 * 436), PAGE_ALIGN(32072064) - PAGE_SIZE };
	struct icp_ipe_process_status status = {};
	struct dma_buf *buf;
	unsigned int i;
	size_t size;

	if (!t)
		return;
	KUNIT_ASSERT_NOT_NULL(test, p);
	buf = t->buf[plain];
	size = buf->size;
	for (i = 0; i < ARRAY_SIZE(shorter); i++) {
		buf->size = shorter[i];
		KUNIT_EXPECT_EQ(test, icp_bps_session_process(t->session, t->buf, p, 1, &status),
				-ENOSPC);
		KUNIT_EXPECT_FALSE(test, status.dma_retained);
	}
	buf->size = size;
	KUNIT_EXPECT_EQ(test, t->ctx->frames, 0);
	KUNIT_EXPECT_EQ(test, t->ctx->maps, 4);
	for (i = 0; i < t->num; i++)
		KUNIT_EXPECT_EQ(test, t->image[i].mapped, t->image[i].unmapped);
	KUNIT_EXPECT_EQ(test, icp_bps_session_process(t->session, t->buf, p, 1, &status), 0);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(t->session), 0);
	icp_bps_test_close(t);
	for (i = 0; i < t->num; i++)
		KUNIT_EXPECT_EQ(test, t->image[i].released, 1);
}

static void icp_bps_short_to_plain(struct kunit *test)
{
	icp_bps_short_buffer(test, &icp_bps_mode_to_plain, ICP_STILL_NV12);
}

static void icp_bps_short_from_plain(struct kunit *test)
{
	icp_bps_short_buffer(test, &icp_bps_mode_from_plain, ICP_STILL_RAW);
}

static void icp_bps_failure_retains_mode(struct kunit *test, const struct icp_still_mode *mode,
					 enum icp_session_test_failure failure, int expected)
{
	struct icp_bps_test *t = icp_bps_test_init(test, mode);
	struct icp_bps_params *p = kunit_kzalloc(test, sizeof(*p), GFP_KERNEL);
	struct icp_ipe_process_status status = {};
	struct icp_session_test_context *ctx;
	unsigned int i;

	if (!t)
		return;
	ctx = t->ctx;
	KUNIT_ASSERT_NOT_NULL(test, p);
	ctx->fail_opcode = ICP_HFI_OP_BPS_FRAME_PROCESS;
	ctx->failure = failure;
	KUNIT_EXPECT_EQ(test, icp_bps_session_process(t->session, t->buf, p, 1, &status),
			expected);
	KUNIT_EXPECT_FALSE(test, status.frame_completed);
	KUNIT_EXPECT_TRUE(test, status.dma_retained);
	KUNIT_EXPECT_TRUE(test, status.dma_uncertain);
	icp_bps_test_close(t);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(t->session), expected);
	mutex_lock(&ctx->icp.session_lock);
	KUNIT_EXPECT_EQ(test, icp_retire_sessions(&ctx->icp), -EBUSY);
	KUNIT_EXPECT_EQ(test, ctx->work_frees, 0);
	for (i = 0; i < t->num; i++)
		KUNIT_EXPECT_EQ(test, t->image[i].released, 0);
	/* Test-only independent engine STOP; no DMA or AXI was emulated. */
	t->session->frame_submitted = false;
	KUNIT_EXPECT_EQ(test, icp_retire_sessions(&ctx->icp), 0);
	mutex_unlock(&ctx->icp.session_lock);
	flush_delayed_fput();
	KUNIT_EXPECT_EQ(test, ctx->work_frees, 3);
	for (i = 0; i < t->num; i++)
		KUNIT_EXPECT_EQ(test, t->image[i].released, 1);
	KUNIT_EXPECT_TRUE(test, list_empty(&ctx->icp.sessions));
	KUNIT_EXPECT_EQ(test, ctx->responder_error, 0);
}

static void icp_bps_failure_retains(struct kunit *test, enum icp_session_test_failure failure,
				    int expected)
{
	icp_bps_failure_retains_mode(test, icp_still_mode_find(2576, 1932), failure, expected);
}

static void icp_bps_plain_error_quarantines(struct kunit *test)
{
	icp_bps_failure_retains_mode(test, &icp_bps_mode_to_plain, ICP_TEST_PAYLOAD_ERROR,
				     -EREMOTEIO);
}

static void icp_bps_plain_timeout_quarantines(struct kunit *test)
{
	icp_bps_failure_retains_mode(test, &icp_bps_mode_from_plain, ICP_TEST_TIMEOUT,
				     -ETIMEDOUT);
}

static void icp_bps_nested_error_quarantines(struct kunit *test)
{
	icp_bps_failure_retains(test, ICP_TEST_PAYLOAD_ERROR, -EREMOTEIO);
}

static void icp_bps_timeout_quarantines(struct kunit *test)
{
	icp_bps_failure_retains(test, ICP_TEST_TIMEOUT, -ETIMEDOUT);
}

/* The two merges of a photo, with the most images and regions that a job can have. */
static void icp_mf_roundtrip(struct kunit *test, enum icp_ipe_mf_job mf_job,
			     enum icp_session_test_failure failure, int expected)
{
	const struct icp_ipe_mf_ports *ports = &icp_ipe_mf_ports[mf_job];
	struct icp_ipe_mf *mf = kunit_kzalloc(test, sizeof(*mf), GFP_KERNEL);
	struct icp_ipe_iq *iq = kunit_kzalloc(test, sizeof(*iq), GFP_KERNEL);
	const struct icp_ipe_config config = {
		.width = 4624, .height = 3468,
		.stride = 4624, .mf = mf, .mf_job = mf_job,
	};
	struct icp_session_test_context *ctx = icp_process_test_init(test);
	struct icp_process_test_image *image;
	struct dma_buf *images[ICP_IPE_MF_MAX_IMAGES] = {};
	struct icp_ipe_process_status status = {};
	struct icp_ipe_requirements requirements;
	struct icp_ipe_session *session;
	__le32 *words;
	unsigned int i;
	u8 *stripes;

	if (!ctx)
		return;
	KUNIT_ASSERT_NOT_NULL(test, mf);
	KUNIT_ASSERT_NOT_NULL(test, iq);
	image = kunit_kcalloc(test, ports->images, sizeof(*image), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, image);
	iq->video = true;
	iq->anr_enable = true;
	iq->tf_enable = true;
	iq->anr.params[0] = 1;
	iq->tf.params[0] = 1;
	iq->tf.refinement[27] = 1;
	iq->tf_dc[0].params[35] = 1;
	iq->tf_dc[0].params[36] = 1;
	mf->magic = cpu_to_le32(ICP_IPE_MF_MAGIC);
	mf->cylpf_base = cpu_to_le32(1);
	words = mf->iq[mf_job];
	words[offsetof(struct icp_ipe_iq_settings, anr) / 4] = cpu_to_le32(1);
	words[offsetof(struct icp_ipe_iq_settings, tf) / 4] = cpu_to_le32(1);
	stripes = mf->merge_stripes[mf_job - ICP_IPE_MF_MERGE][2];
	put_unaligned_le16(1, stripes + ICP_IPE_STILL_HEADER_STRIPES);
	put_unaligned_le32(1, stripes + ICP_IPE_STILL_HEADER_PASSES);
	put_unaligned_le32(1, stripes + ICP_IPE_STILL_HEADER_WORK);
	put_unaligned_le16(1, stripes + 24 + 408);
	for (i = 0; i < ports->images; i++) {
		DEFINE_DMA_BUF_EXPORT_INFO(export);

		image[i].iova = ICP_IMAGE_IOVA + SZ_128M + i * SZ_64M;
		image[i].size = PAGE_ALIGN(icp_ipe_mf_layout(config.width, config.height,
							     mf_job, i)->size);
		export.ops = &icp_process_test_image_ops;
		export.size = image[i].size;
		export.flags = O_RDWR;
		export.priv = &image[i];
		images[i] = dma_buf_export(&export);
		KUNIT_ASSERT_FALSE(test, IS_ERR(images[i]));
	}
	ctx->mf_iova = image[0].iova;
	ctx->mf_last = image[ports->images - 1].iova;
	KUNIT_ASSERT_EQ(test, icp_initialize(&ctx->icp), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_still_session_create(ctx->icp.dev, &session), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_configure(session, &config, &requirements), 0);
	/* Neither entry takes the other's job. */
	KUNIT_EXPECT_EQ(test, icp_ipe_session_process_iq(session, images[0], images[1], iq, 42,
							 &status), -EINVAL);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_process_mf(session, NULL, iq, 42, &status),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, ctx->maps, 1);
	if (failure != ICP_TEST_NONE) {
		ctx->fail_opcode = ICP_HFI_OP_IPE_FRAME_PROCESS;
		ctx->failure = failure;
	}
	KUNIT_EXPECT_EQ(test, icp_ipe_session_process_mf(session, images, iq, 42, &status),
			expected);
	KUNIT_EXPECT_EQ(test, status.frame_completed, !expected);
	KUNIT_EXPECT_EQ(test, status.dma_retained, !!expected);
	KUNIT_EXPECT_EQ(test, status.dma_uncertain, !!expected);
	KUNIT_EXPECT_EQ(test, ctx->maps, 1 + 6);
	for (i = 0; i < ports->images; i++) {
		KUNIT_EXPECT_EQ(test, image[i].mapped, 1);
		KUNIT_EXPECT_EQ(test, image[i].unmapped, !expected);
		dma_buf_put(images[i]);
	}
	flush_delayed_fput();
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(session), expected);
	if (expected) {
		mutex_lock(&ctx->icp.session_lock);
		KUNIT_EXPECT_EQ(test, icp_retire_sessions(&ctx->icp), -EBUSY);
		KUNIT_EXPECT_EQ(test, ctx->work_frees, 0);
		for (i = 0; i < ports->images; i++)
			KUNIT_EXPECT_EQ(test, image[i].released, 0);
		/* Test-only independent engine STOP; no DMA or AXI was emulated. */
		session->frame_submitted = false;
		KUNIT_EXPECT_EQ(test, icp_retire_sessions(&ctx->icp), 0);
		mutex_unlock(&ctx->icp.session_lock);
		flush_delayed_fput();
	} else {
		KUNIT_EXPECT_EQ(test, ctx->unmaps, ctx->maps);
	}
	KUNIT_EXPECT_EQ(test, ctx->work_frees, 6);
	for (i = 0; i < ports->images; i++)
		KUNIT_EXPECT_EQ(test, image[i].released, 1);
	KUNIT_EXPECT_TRUE(test, list_empty(&ctx->icp.sessions));
	KUNIT_EXPECT_EQ(test, ctx->responder_error, 0);
}

static void icp_mf_merge_roundtrip(struct kunit *test)
{
	icp_mf_roundtrip(test, ICP_IPE_MF_MERGE, ICP_TEST_NONE, 0);
}

static void icp_mf_last_roundtrip(struct kunit *test)
{
	icp_mf_roundtrip(test, ICP_IPE_MF_LAST, ICP_TEST_NONE, 0);
}

static void icp_mf_error_quarantines(struct kunit *test)
{
	icp_mf_roundtrip(test, ICP_IPE_MF_MERGE, ICP_TEST_PAYLOAD_ERROR, -EREMOTEIO);
}

/* The failed frame's hardware: the real suspend runs, only registers are faked. */
struct icp_recover_test {
	struct icp_session_test_context *ctx;
	struct dev_pm_domain_list domains;
	struct device *pd_devs[4];
	struct icp_cold_test_domain *entries;
	unsigned int resets[2], boots;	/* IPE, BPS */
	int reset_error;
	bool cpu_on_at_reset, freed_before_reset;
};

static int icp_recover_test_reset(struct icp_ipe_hw *hw, struct icp_ipe_reset_result *result)
{
	struct icp_recover_test *t = kunit_get_current_test()->priv;
	struct icp_session_test_context *ctx = t->ctx;

	t->resets[(void *)hw == &t->resets[1]]++;
	t->cpu_on_at_reset |= !!(readl(ctx->icp.sierra + A5_CONTROL) & A5_ENABLE);
	t->freed_before_reset |= ctx->work_frees || ctx->releases;
	*result = (struct icp_ipe_reset_result) {};
	return t->reset_error;
}

/* The real resume needs the SoC: model a firmware that booted, then really talk to it. */
static int icp_recover_test_resume(struct device *dev)
{
	struct icp_recover_test *t = kunit_get_current_test()->priv;
	struct icp_a5 *icp = &t->ctx->icp;

	t->boots++;
	t->ctx->commands = 0;
	t->ctx->fail_opcode = U32_MAX;
	atomic_set(&icp->fault, 0);
	writel(A5_ENABLE, icp->sierra + A5_CONTROL);
	icp->started = true;
	return icp_initialize(icp);
}

static const struct dev_pm_ops icp_recover_test_pm_ops = {
	.runtime_suspend = icp_runtime_suspend,
	.runtime_resume = icp_recover_test_resume,
};

/* A running ICP, whose firmware never reaches WFI once it has failed. */
static struct icp_recover_test *icp_recover_test_init(struct kunit *test,
						      struct icp_session_test_context *ctx)
{
	struct icp_recover_test *t;

	if (!ctx)
		return NULL;
	if (!IS_ENABLED(CONFIG_PM_GENERIC_DOMAINS)) {
		kunit_skip(test, "requires the actual genpd core");
		return NULL;
	}
	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	t->ctx = ctx;
	t->entries = icp_cold_test_domains(test, &t->pd_devs[1]);
	t->domains.pd_devs = t->pd_devs;
	t->domains.num_pds = ARRAY_SIZE(t->pd_devs);
	ctx->icp.domains = &t->domains;
	ctx->icp.ipe_hw = (void *)&t->resets[0];
	ctx->icp.bps_hw = (void *)&t->resets[1];
	ctx->icp.started = true;
	writel(A5_ENABLE, ctx->icp.sierra + A5_CONTROL);
	test->priv = t;
	kunit_activate_static_stub(test, icp_ipe_hw_stop, icp_recover_test_reset);
	ctx->icp.dev->driver->pm = &icp_recover_test_pm_ops;
	pm_runtime_put_noidle(ctx->icp.dev);
	return t;
}

/* Both sessions ended, nothing of them is left, and the ICP is off. */
static void icp_recover_test_expect_off(struct kunit *test, struct icp_recover_test *t)
{
	struct icp_session_test_context *ctx = t->ctx;
	struct icp_ipe_session *session;

	KUNIT_EXPECT_FALSE(test, ctx->icp.wedged);
	KUNIT_EXPECT_FALSE(test, ctx->icp.started);
	KUNIT_EXPECT_TRUE(test, pm_runtime_status_suspended(ctx->icp.dev));
	KUNIT_EXPECT_EQ(test, atomic_read(&ctx->icp.dev->power.usage_count), 0);
	KUNIT_EXPECT_EQ(test, t->resets[0], 1);
	KUNIT_EXPECT_EQ(test, t->resets[1], 1);
	KUNIT_EXPECT_FALSE(test, t->cpu_on_at_reset);
	KUNIT_EXPECT_FALSE(test, t->freed_before_reset);
	KUNIT_EXPECT_EQ(test, ctx->work_frees, ctx->work_allocations);
	KUNIT_EXPECT_EQ(test, ctx->icp.active_sessions, 0);
	list_for_each_entry(session, &ctx->icp.sessions, list) {
		KUNIT_EXPECT_TRUE(test, session->dead);
		KUNIT_EXPECT_FALSE(test, session->frame_submitted);
		KUNIT_EXPECT_PTR_EQ(test, session->job, NULL);
		KUNIT_EXPECT_PTR_EQ(test, session->config.cpu, NULL);
	}
}

static void icp_recover_ipe_frame(struct kunit *test, enum icp_session_test_failure failure,
				  int expected)
{
	struct icp_session_test_context *ctx = icp_process_test_init(test);
	struct icp_ipe_session *session, *preview;
	struct icp_ipe_process_status status = {};
	struct icp_ipe_requirements requirements;
	struct icp_recover_test *t;

	t = icp_recover_test_init(test, ctx);
	if (!t)
		return;
	KUNIT_ASSERT_EQ(test, icp_initialize(&ctx->icp), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &preview), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_configure(preview, &icp_process_test_config,
		&requirements), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_still_session_create(ctx->icp.dev, &session), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_configure(session, &icp_process_test_config,
		&requirements), 0);
	ctx->fail_opcode = ICP_HFI_OP_IPE_FRAME_PROCESS;
	ctx->failure = failure;
	KUNIT_EXPECT_EQ(test, icp_ipe_session_process(session, ctx->image[0].caller,
		ctx->image[1].caller, ctx->frame_request, &status), expected);
	KUNIT_EXPECT_FALSE(test, status.frame_completed);
	KUNIT_EXPECT_FALSE(test, status.dma_retained);
	KUNIT_EXPECT_FALSE(test, status.dma_uncertain);
	icp_recover_test_expect_off(test, t);
	KUNIT_EXPECT_EQ(test, ctx->image[0].detached, 1);
	KUNIT_EXPECT_EQ(test, ctx->image[1].detached, 1);
	/* The other session gets an error too. Both can still be closed. */
	KUNIT_EXPECT_EQ(test, icp_ipe_session_process(preview, ctx->image[0].caller,
		ctx->image[1].caller, ctx->frame_request, &status), -ENODEV);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(preview), 0);
	/* The next open works although the failed session is still there. */
	KUNIT_ASSERT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &preview), 0);
	KUNIT_EXPECT_EQ(test, t->boots, 1);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(session), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_configure(preview, &icp_process_test_config,
		&requirements), 0);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_process(preview, ctx->image[0].caller,
		ctx->image[1].caller, ctx->frame_request, &status), 0);
	KUNIT_EXPECT_TRUE(test, status.frame_completed);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(preview), 0);
	KUNIT_EXPECT_TRUE(test, list_empty(&ctx->icp.sessions));
	KUNIT_EXPECT_EQ(test, t->boots, 1);
	KUNIT_EXPECT_EQ(test, t->resets[0], 2);
	/* A clean stop leaves the BPS alone. */
	KUNIT_EXPECT_EQ(test, t->resets[1], 1);
	icp_process_test_close_images(ctx);
	KUNIT_EXPECT_EQ(test, ctx->image[0].released, 1);
	KUNIT_EXPECT_EQ(test, ctx->image[1].released, 1);
	KUNIT_EXPECT_EQ(test, ctx->work_frees, ctx->work_allocations);
	KUNIT_EXPECT_EQ(test, ctx->dma_error, 0);
	KUNIT_EXPECT_EQ(test, ctx->responder_error, 0);
}

static void icp_recover_ipe_error_reply(struct kunit *test)
{
	icp_recover_ipe_frame(test, ICP_TEST_PAYLOAD_ERROR, -EREMOTEIO);
}

static void icp_recover_ipe_timeout(struct kunit *test)
{
	icp_recover_ipe_frame(test, ICP_TEST_TIMEOUT, -ETIMEDOUT);
}

static void icp_recover_ipe_watchdog(struct kunit *test)
{
	icp_recover_ipe_frame(test, ICP_TEST_WATCHDOG, -EIO);
}

static void icp_recover_bps_watchdog(struct kunit *test)
{
	struct icp_bps_params *p = kunit_kzalloc(test, sizeof(*p), GFP_KERNEL);
	struct icp_ipe_process_status status = {};
	struct icp_session_test_context *ctx;
	struct icp_ipe_session *session;
	struct icp_recover_test *t;
	struct icp_bps_test *b;
	unsigned int i;

	KUNIT_ASSERT_NOT_NULL(test, p);
	b = icp_bps_test_init(test, icp_still_mode_find(2576, 1932));
	if (!b)
		return;
	ctx = b->ctx;
	t = icp_recover_test_init(test, ctx);
	if (!t)
		return;
	ctx->fail_opcode = ICP_HFI_OP_BPS_FRAME_PROCESS;
	ctx->failure = ICP_TEST_WATCHDOG;
	KUNIT_EXPECT_EQ(test, icp_bps_session_process(b->session, b->buf, p, 1, &status), -EIO);
	KUNIT_EXPECT_FALSE(test, status.dma_retained);
	KUNIT_EXPECT_FALSE(test, status.dma_uncertain);
	icp_recover_test_expect_off(test, t);
	for (i = 0; i < ICP_BPS_NUM_IMAGES; i++)
		KUNIT_EXPECT_EQ(test, b->image[i].detached, 1);
	KUNIT_EXPECT_EQ(test, icp_bps_session_process(b->session, b->buf, p, 2, &status),
			-ENODEV);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(b->session), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &session), 0);
	KUNIT_EXPECT_EQ(test, t->boots, 1);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(session), 0);
	icp_bps_test_close(b);
	for (i = 0; i < ICP_BPS_NUM_IMAGES; i++)
		KUNIT_EXPECT_EQ(test, b->image[i].released, 1);
	KUNIT_EXPECT_EQ(test, ctx->responder_error, 0);
}

/* Without proof that the engine stopped, its buffers stay owned as before. */
static void icp_recover_unconfirmed(struct kunit *test, bool cpu, bool reset, bool power)
{
	struct icp_session_test_context *ctx = icp_process_test_init(test);
	struct icp_ipe_session *session, *next;
	struct icp_ipe_process_status status = {};
	struct icp_ipe_requirements requirements;
	struct icp_recover_test *t;

	t = icp_recover_test_init(test, ctx);
	if (!t)
		return;
	if (cpu)
		kunit_activate_static_stub(test, icp_halt_disable_cpu, icp_test_cpu_stays_on);
	if (reset)
		t->reset_error = -ETIMEDOUT;
	if (power) {
		pm_runtime_enable(t->pd_devs[2]);
		t->entries[1].runtime_enabled = true;
		KUNIT_ASSERT_EQ(test, pm_runtime_resume_and_get(t->pd_devs[2]), 0);
	}
	KUNIT_ASSERT_EQ(test, icp_initialize(&ctx->icp), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &session), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_configure(session, &icp_process_test_config,
		&requirements), 0);
	ctx->fail_opcode = ICP_HFI_OP_IPE_FRAME_PROCESS;
	ctx->failure = ICP_TEST_WATCHDOG;
	KUNIT_EXPECT_EQ(test, icp_ipe_session_process(session, ctx->image[0].caller,
		ctx->image[1].caller, ctx->frame_request, &status), -EIO);
	KUNIT_EXPECT_TRUE(test, status.dma_retained);
	KUNIT_EXPECT_TRUE(test, status.dma_uncertain);
	KUNIT_EXPECT_TRUE(test, ctx->icp.wedged);
	KUNIT_EXPECT_EQ(test, ctx->work_frees, 0);
	KUNIT_EXPECT_EQ(test, ctx->image[0].detached, 0);
	KUNIT_EXPECT_NE(test, icp_ipe_session_create(ctx->icp.dev, &next), 0);
	KUNIT_EXPECT_NE(test, icp_ipe_session_destroy(session), 0);
	KUNIT_EXPECT_EQ(test, ctx->work_frees, 0);
	KUNIT_EXPECT_EQ(test, t->boots, 0);
	KUNIT_EXPECT_EQ(test, ctx->responder_error, 0);
}

static void icp_recover_cpu_stuck_keeps_buffers(struct kunit *test)
{
	icp_recover_unconfirmed(test, true, false, false);
}

static void icp_recover_reset_failure_keeps_buffers(struct kunit *test)
{
	icp_recover_unconfirmed(test, false, true, false);
}

static void icp_recover_powered_engine_keeps_buffers(struct kunit *test)
{
	icp_recover_unconfirmed(test, false, false, true);
}

/* The firmware dies between frames: the next open ends the old sessions and boots. */
static void icp_recover_idle_at_next_open(struct kunit *test)
{
	struct icp_session_test_context *ctx = icp_session_test_init(test);
	struct icp_ipe_requirements requirements;
	struct icp_ipe_session *old, *next;
	struct icp_recover_test *t;

	t = icp_recover_test_init(test, ctx);
	if (!t)
		return;
	KUNIT_ASSERT_EQ(test, icp_initialize(&ctx->icp), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &old), 0);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_configure(old, &icp_session_test_config,
							&requirements), 0);
	icp_fail(&ctx->icp, -EIO);
	/* While somebody else holds the device it cannot collapse. */
	pm_runtime_get_noresume(ctx->icp.dev);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &next), -EIO);
	KUNIT_EXPECT_EQ(test, t->boots, 0);
	KUNIT_EXPECT_EQ(test, ctx->releases, 0);
	KUNIT_EXPECT_FALSE(test, ctx->icp.wedged);
	pm_runtime_put_noidle(ctx->icp.dev);
	KUNIT_ASSERT_EQ(test, icp_ipe_session_create(ctx->icp.dev, &next), 0);
	KUNIT_EXPECT_EQ(test, t->boots, 1);
	KUNIT_EXPECT_EQ(test, t->resets[0], 1);
	KUNIT_EXPECT_EQ(test, t->resets[1], 1);
	KUNIT_EXPECT_TRUE(test, old->dead);
	KUNIT_EXPECT_EQ(test, ctx->releases, 1);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(old), 0);
	KUNIT_EXPECT_FALSE(test, next->dead);
	KUNIT_EXPECT_EQ(test, icp_ipe_session_destroy(next), 0);
	KUNIT_EXPECT_EQ(test, kref_read(&ctx->icp.reference), 1);
	KUNIT_EXPECT_EQ(test, ctx->responder_error, 0);
}

static struct kunit_case icp_dispatch_cases[] = {
	KUNIT_CASE(icp_bps_rate_levels),
	KUNIT_CASE(icp_ipe_rate_levels),
	KUNIT_CASE(icp_halt_wfi_withdraws_after_disable),
	KUNIT_CASE(icp_halt_without_wfi_disables_cpu),
	KUNIT_CASE(icp_halt_stuck_control_retains_owner),
	KUNIT_CASE(icp_halt_already_stopped_is_unchanged),
	KUNIT_CASE(icp_boot_publishes_after_cpu_start),
	KUNIT_CASE(icp_dispatch_stale_cookie),
	KUNIT_CASE(icp_dispatch_fault_cancels),
	KUNIT_CASE(icp_dispatch_malformed_reply),
	KUNIT_CASE(icp_dispatch_timeout_race),
	KUNIT_CASE(icp_dispatch_two_waiters),
	KUNIT_CASE(icp_session_roundtrip),
	KUNIT_CASE(icp_session_destroy_suspend_success),
	KUNIT_CASE(icp_session_destroy_suspend_busy),
	KUNIT_CASE(icp_session_destroy_suspend_error),
	KUNIT_CASE(icp_session_destroy_already_suspended),
	KUNIT_CASE(icp_session_destroy_preserves_cleanup_error),
	KUNIT_CASE(icp_session_map_error_retains_buffer),
	KUNIT_CASE(icp_session_config_status_error_retains_buffer),
	KUNIT_CASE(icp_session_config_malformed_retains_buffer),
	KUNIT_CASE(icp_session_config_timeout_retains_buffer),
	KUNIT_CASE(icp_session_abort_error_retains_buffer),
	KUNIT_CASE(icp_session_unmap_error_retains_buffer),
	KUNIT_CASE(icp_session_destroy_error_retains_buffer),
	KUNIT_CASE(icp_session_create_error_retains_owner),
	KUNIT_CASE(icp_session_alloc_error_can_retry),
	KUNIT_CASE(icp_session_host_unmap_failure_retains_buffer),
	KUNIT_CASE(icp_session_removed_provider_rejects_calls),
	KUNIT_CASE(icp_session_multiple_owners),
	KUNIT_CASE(icp_session_ipe_rate_sum),
	KUNIT_CASE(icp_session_resume_failure_has_no_command),
	KUNIT_CASE(icp_session_full_ring_retains_owner),
	KUNIT_CASE(icp_session_cookie_exhaustion_is_terminal),
	KUNIT_CASE(icp_context_registered_before_runtime_resume),
	KUNIT_CASE(icp_session_retire_failure_keeps_owner),
	KUNIT_CASE(icp_session_force_sleep_retires_handles),
	KUNIT_CASE(icp_session_failed_sleep_restores_refs),
	KUNIT_CASE(icp_dma_fixed_window_reservations),
	KUNIT_CASE(icp_dma_reservation_union_and_types),
	KUNIT_CASE(icp_initialize_pc_policy_order),
	KUNIT_CASE(icp_initialize_ping_failure_has_no_pc_proof),
	KUNIT_CASE(icp_process_rejects_unqualified_pc_policy),
	KUNIT_CASE(icp_process_roundtrip_with_stale_frame),
	KUNIT_CASE(icp_process_frame_leaves_others_running),
	KUNIT_CASE(icp_process_tf_first_history_reset),
	KUNIT_CASE(icp_process_nested_error_quarantines),
	KUNIT_CASE(icp_process_timeout_quarantines),
	KUNIT_CASE(icp_bps_roundtrip),
	KUNIT_CASE(icp_bps_roundtrip_frame),
	KUNIT_CASE(icp_bps_roundtrip_to_plain),
	KUNIT_CASE(icp_bps_roundtrip_from_plain),
	KUNIT_CASE(icp_bps_short_to_plain),
	KUNIT_CASE(icp_bps_short_from_plain),
	KUNIT_CASE(icp_bps_plain_error_quarantines),
	KUNIT_CASE(icp_bps_plain_timeout_quarantines),
	KUNIT_CASE(icp_bps_nested_error_quarantines),
	KUNIT_CASE(icp_bps_timeout_quarantines),
	KUNIT_CASE(icp_mf_merge_roundtrip),
	KUNIT_CASE(icp_mf_last_roundtrip),
	KUNIT_CASE(icp_mf_error_quarantines),
	KUNIT_CASE(icp_process_full_ring_does_not_publish_frame),
	KUNIT_CASE(icp_process_completed_frame_unmap_failure),
	KUNIT_CASE(icp_cold_domains_follow_genpd_state),
	KUNIT_CASE(icp_recover_ipe_error_reply),
	KUNIT_CASE(icp_recover_ipe_timeout),
	KUNIT_CASE(icp_recover_ipe_watchdog),
	KUNIT_CASE(icp_recover_bps_watchdog),
	KUNIT_CASE(icp_recover_cpu_stuck_keeps_buffers),
	KUNIT_CASE(icp_recover_reset_failure_keeps_buffers),
	KUNIT_CASE(icp_recover_powered_engine_keeps_buffers),
	KUNIT_CASE(icp_recover_idle_at_next_open),
	{}
};

static struct kunit_suite icp_dispatch_suite = {
	.name = "qcom-icp-dispatch",
	.test_cases = icp_dispatch_cases,
};
kunit_test_suite(icp_dispatch_suite);
