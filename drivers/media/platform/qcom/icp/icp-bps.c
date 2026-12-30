// SPDX-License-Identifier: GPL-2.0-only
/*
 * BPS still sessions: the engine-specific half of the ICP session code.
 * Included by icp-a5.c, whose session lifecycle, ownership, fault and
 * quarantine handling it shares.
 */

/* Stock vendor atoll-camera.dtsi cam_bps; 200 MHz is idle. */
static const unsigned long icp_bps_rates[] = { 360000000, 432000000, 480000000, 600000000 };
#define ICP_BPS_RATE_IDLE	200000000UL
/* One frame in and out (46.4 MB) 30 times a second, in kBps. */
#define ICP_BPS_BW_JOB		1400000
/* The fixed bring-up vote of icp_power_on(). */
#define ICP_BPS_BW_IDLE		40000

struct icp_bps_mem {
	const struct icp_still_mode *mode;
	const struct icp_bps_template *tmpl;
	/* Coherent firmware/engine work memory, kept for the session. */
	struct {
		void *cpu;
		dma_addr_t dma;
		size_t size;
		bool mapped;	/* by the firmware */
	} work[3];		/* FW, CDM, LUT */
	u32 work_size;		/* cdmBufferSize of the CONFIG_IO ACK */
	/* The imports of one frame. */
	struct icp_ipe_job_import image[ICP_BPS_MAX_IMAGES];
	unsigned int images_mapped;
};

static const size_t icp_bps_work_size[3] = {
	ICP_BPS_FW_SIZE, ICP_BPS_CDM_SIZE, ICP_BPS_LUT_SIZE,
};

/*
 * Stock CamX needs a frame's pixels x 1.2 / 0.76 cycles within a frame time of
 * 1/30 s (BPSNode::ExecuteProcessRequest), cam_icp votes the lowest level at or
 * above that.
 */
static unsigned long icp_bps_rate(const struct icp_still_mode *mode)
{
	const struct icp_still_plane *raw = &mode->image[ICP_STILL_RAW];
	u64 need = div_u64(30ULL * 120 * raw->width * raw->height, 76);
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(icp_bps_rates) - 1 && icp_bps_rates[i] < need; i++)
		;
	return icp_bps_rates[i];
}

/* Core 1 is BPS; its core clock is the last of its four. 0: no job */
static void icp_bps_vote(struct icp_a5 *icp, unsigned long rate)
{
	unsigned int first;
	u32 bw = rate ? ICP_BPS_BW_JOB : ICP_BPS_BW_IDLE;
	int ret;

	icp_core_clocks(icp->soc, 1, &first);
	ret = clk_set_rate(icp->clocks[first + ICP_CORE_CLOCKS - 1].clk,
			   rate ?: ICP_BPS_RATE_IDLE);
	/* A refused vote only slows the frame. */
	ret = ret ?: icc_set_bw(icp->camnoc, bw, bw);
	ret = ret ?: icc_set_bw(icp->memory, bw, bw);
	if (ret)
		dev_warn_ratelimited(icp->dev, "BPS clock/bandwidth not set: %d\n", ret);
}

static int icp_bps_mem_map(struct icp_ipe_session *session, u32 iova, u32 size, bool map)
{
	const struct icp_hfi_mem_map region = {
		.count = cpu_to_le32(1),
		.start = cpu_to_le32(iova),
		.length = cpu_to_le32(size),
	};

	return icp_session_command(session, map ? ICP_HFI_OP_MEM_MAP : ICP_HFI_OP_MEM_UNMAP,
				   &region, sizeof(region), NULL);
}

static int icp_bps_images_unmap(struct icp_ipe_session *session)
{
	struct icp_bps_mem *bps = session->bps;
	int ret;

	while (bps->images_mapped) {
		struct icp_ipe_job_import *image = &bps->image[bps->images_mapped - 1];

		ret = icp_bps_mem_map(session, image->iova, image->size, false);
		if (ret)
			return ret;
		bps->images_mapped--;
	}
	return 0;
}

static int icp_bps_work_unmap(struct icp_ipe_session *session)
{
	struct icp_bps_mem *bps = session->bps;
	unsigned int i;
	int ret;

	for (i = ARRAY_SIZE(bps->work); i--;) {
		if (!bps->work[i].mapped)
			continue;
		ret = icp_bps_mem_map(session, bps->work[i].dma, bps->work[i].size, false);
		if (ret)
			return ret;
		bps->work[i].mapped = false;
	}
	return 0;
}

static void icp_bps_images_put(struct icp_bps_mem *bps)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(bps->image); i++)
		icp_ipe_job_import_put(&bps->image[i]);
	bps->images_mapped = 0;
}

/* Only once the firmware and the engine no longer own the memory. */
static void icp_bps_release(struct icp_ipe_session *session)
{
	struct icp_bps_mem *bps = session->bps;
	unsigned int i;

	if (!bps)
		return;
	icp_bps_images_put(bps);
	for (i = 0; i < ARRAY_SIZE(bps->work); i++)
		if (bps->work[i].cpu)
			dma_free_coherent(&session->icp->context->dev, bps->work[i].size,
					  bps->work[i].cpu, bps->work[i].dma);
	kfree(bps);
	session->bps = NULL;
}

static int icp_bps_alloc(struct icp_ipe_session *session, const struct icp_still_mode *mode,
			 const struct icp_bps_template *tmpl)
{
	struct device *dev = &session->icp->context->dev;
	struct icp_bps_mem *bps;
	unsigned int i;

	bps = kzalloc_obj(*bps);
	if (!bps)
		return -ENOMEM;
	bps->mode = mode;
	bps->tmpl = tmpl;
	session->bps = bps;
	for (i = 0; i < ARRAY_SIZE(bps->work); i++) {
		u64 end;

		bps->work[i].size = PAGE_ALIGN(icp_bps_work_size[i]);
		bps->work[i].cpu = dma_alloc_coherent(dev, bps->work[i].size,
						      &bps->work[i].dma, GFP_KERNEL);
		if (!bps->work[i].cpu)
			return -ENOMEM;
		end = (u64)bps->work[i].dma + bps->work[i].size;
		if (bps->work[i].dma < ICP_IMAGE_IOVA ||
		    end > (u64)ICP_IMAGE_IOVA + ICP_IMAGE_SIZE)
			return -ERANGE;
	}
	return 0;
}

/* CONFIG_IO and the work memory maps of a freshly created session. */
static int icp_bps_configure(struct icp_ipe_session *session, const struct icp_still_mode *mode,
			     const struct icp_bps_template *tmpl)
{
	struct icp_a5 *icp = session->icp;
	struct icp_hfi_session_result result;
	struct icp_bps_mem *bps;
	__le32 address;
	unsigned int i;
	int ret;

	device_lock(icp->dev);
	mutex_lock(&icp->session_lock);
	ret = atomic_read(&icp->fault);
	if (icp->removing || session->dead)
		ret = -ENODEV;
	else if (icp->system_suspending)
		ret = -EBUSY;
	if (ret)
		goto unlock;
	/* What this leaves allocated, destroy() releases. */
	ret = icp_bps_alloc(session, mode, tmpl);
	if (ret)
		goto unlock;
	bps = session->bps;
	ret = icp->buffer_ops->alloc(icp, &session->config);
	if (ret)
		goto unlock;
	icp_bps_config_io(mode, session->config.cpu);
	dma_wmb();
	ret = icp_session_map(session, true);
	if (ret)
		goto unlock;
	address = cpu_to_le32(session->config.iova);
	ret = icp_session_command(session, ICP_HFI_OP_BPS_CONFIG_IO,
				  &address, sizeof(address), &result);
	if (ret)
		goto unlock;
	if (!result.cdm_size || result.cdm_size > ICP_BPS_WORK_MAX) {
		dev_err(icp->dev, "BPS work size %u out of range\n", result.cdm_size);
		ret = -ERANGE;
		goto unlock;
	}
	bps->work_size = result.cdm_size;
	for (i = 0; i < ARRAY_SIZE(bps->work); i++) {
		/* Even a failed command may have mapped it. */
		bps->work[i].mapped = true;
		ret = icp_bps_mem_map(session, bps->work[i].dma, bps->work[i].size, true);
		if (ret)
			goto unlock;
	}
	session->configured = true;
unlock:
	mutex_unlock(&icp->session_lock);
	device_unlock(icp->dev);
	return ret;
}

int icp_bps_session_create(struct device *provider, const struct icp_still_mode *mode,
			   const struct icp_bps_template *tmpl,
			   struct icp_ipe_session **out)
{
	struct icp_ipe_session *session;
	int ret;

	if (!mode || !tmpl || !out)
		return -EINVAL;
	*out = NULL;
	ret = icp_session_create(provider, NULL, ICP_HFI_HANDLE_BPS, &session);
	if (ret)
		return ret;
	ret = icp_bps_configure(session, mode, tmpl);
	if (ret) {
		icp_ipe_session_destroy(session);
		return ret;
	}
	*out = session;
	return 0;
}

/*
 * One frame. The caller keeps all its buffers queued until this returns. On a
 * frame without a clean ACK every session ends and the ICP restarts, as for the
 * IPE.
 */
int icp_bps_session_process(struct icp_ipe_session *session,
			    struct dma_buf * const images[ICP_BPS_MAX_IMAGES],
			    const struct icp_bps_params *params, u32 request_id,
			    struct icp_ipe_process_status *status)
{
	struct icp_bps_buffers buffers;
	struct icp_bps_addrs addrs;
	struct icp_bps_mem *bps;
	unsigned long deadline;
	struct icp_a5 *icp;
	__le32 packet[10], address;
	bool completed = false;
	unsigned int i, j, num;
	u64 cookie;
	int ret, bytes;

	if (!status)
		return -EINVAL;
	memset(status, 0, sizeof(*status));
	if (!session || !images || !params)
		return -EINVAL;
	icp = session->icp;
	device_lock(icp->dev);
	mutex_lock(&icp->session_lock);
	bps = session->bps;
	ret = atomic_read(&icp->fault);
	if (icp->removing || session->dead)
		ret = -ENODEV;
	else if (icp->system_suspending || (bps && bps->image[0].dmabuf))
		ret = -EBUSY;
	else if (!bps || !session->configured)
		ret = -EINVAL;
	else if (!icp->hfi_ready)
		ret = -EHOSTDOWN;
	else if (!icp->pc_disabled)
		ret = -EOPNOTSUPP;
	if (ret)
		goto unlock;
	num = icp_still_num_images(bps->mode);
	for (i = 0; i < num; i++) {
		if (IS_ERR_OR_NULL(images[i]))
			ret = -EINVAL;
		for (j = 0; j < i; j++)
			if (images[i] == images[j])
				ret = -EINVAL;
	}
	if (ret)
		goto unlock;

	/*
	 * ponytail: every frame imports its buffers; reuse the IPE import cache
	 * if a BPS preview ever needs it.
	 */
	deadline = jiffies + msecs_to_jiffies(1000);
	for (i = 0; i < num; i++) {
		ret = icp_ipe_job_import_map(&icp->context->dev, images[i],
					     i ? DMA_FROM_DEVICE : DMA_TO_DEVICE,
					     icp_still_size(bps->mode, i), deadline,
					     &bps->image[i]);
		if (ret)
			goto release;
	}
	addrs = (struct icp_bps_addrs){
		.raw = bps->image[0].iova, .full = bps->image[1].iova,
		.ds4 = bps->image[2].iova, .ds16 = bps->image[3].iova,
		.ds64 = bps->image[4].iova, .reg = bps->image[ICP_STILL_REG].iova,
		.fw = bps->work[0].dma, .cdm = bps->work[1].dma, .lut = bps->work[2].dma,
		.work_size = bps->work_size, .request_id = request_id,
	};
	buffers = (struct icp_bps_buffers){
		.fw = bps->work[0].cpu, .cdm = bps->work[1].cpu, .lut = bps->work[2].cpu,
	};
	ret = icp_bps_build(bps->mode, bps->tmpl, params, &addrs, &buffers);
	if (ret)
		goto release;
	for (i = 0; i < num; i++) {
		bps->images_mapped++;
		ret = icp_bps_mem_map(session, bps->image[i].iova, bps->image[i].size, true);
		/* A lost MAP reply leaves the extent firmware owned: destroy() decides. */
		if (ret)
			goto unlock;
	}
	ret = icp_session_cookie(icp, &cookie);
	if (ret)
		goto unlock;
	address = cpu_to_le32(addrs.fw + ICP_BPS_FRAME_AT);
	bytes = icp_hfi_async_pack(packet, sizeof(packet), ICP_HFI_CMD_IPEBPS_ASYNC_INDIRECT,
				   ICP_HFI_OP_BPS_FRAME_PROCESS, session->cookie, cookie,
				   session->handle, &address, sizeof(address));
	if (bytes < 0) {
		ret = bytes;
		goto unlock;
	}
	/* The block does one frame after the other, all of a photo have one size. */
	if (!icp->bps_frames++)
		icp_bps_vote(icp, icp_bps_rate(bps->mode));
	dma_wmb();
	icp_frame_begin(session);
	ret = icp_transaction_reply(icp, packet, bytes, ICP_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK,
				    ICP_HFI_OP_BPS_FRAME_PROCESS, session->cookie, cookie,
				    NULL, NULL, &session->frame_submitted);
	mutex_lock(&icp->session_lock);
	icp->bps_frames--;
	if (ret && session->frame_submitted) {
		icp_fail(icp, ret);
		dev_err(icp->dev, "BPS frame %u failed: %d\n", request_id, ret);
	} else if (!icp->bps_frames) {
		icp_bps_vote(icp, 0);
	}
	if (!ret) {
		dma_rmb();
		completed = true;
		session->frame_submitted = false;
		ret = icp_bps_images_unmap(session);
		if (!ret)
			icp_bps_images_put(bps);
	}
	icp_frame_end(session);
	goto unlock;
release:
	icp_bps_images_put(bps);
unlock:
	icp_recover(icp);
	status->frame_completed = completed;
	status->dma_retained = session->bps && session->bps->image[0].dmabuf;
	status->dma_uncertain = session->frame_submitted;
	mutex_unlock(&icp->session_lock);
	device_unlock(icp->dev);
	return ret;
}
