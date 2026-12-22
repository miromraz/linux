// SPDX-License-Identifier: GPL-2.0-only
/*
 * TEST/DEBUG ONLY, not UAPI: replay one captured stock FRAME_PROCESS packet
 * (BPS or IPE) on the A5 and read the outputs back, for byte comparison with
 * stock. Included by icp-a5.c under CONFIG_VIDEO_QCOM_ICP_REPLAY; the format
 * may change at any time.
 *
 * debugfs qcom-icp/replay (root, CAP_SYS_RAWIO). One write() of the whole
 * request runs it; read() then returns the output buffers, concatenated in
 * blob order (lengths are in the blob). One request per open.
 *
 * Request, little endian: u32 handle_type (1 BPS, 2 IPE RT, 3 IPE), u32
 * config_len, CONFIG_IO bytes, then an "ICPR" version 1 blob:
 *   header u32 {magic, version, opcode, request id, FW command handle,
 *               FW command offset, buffer count, patch count}
 *   buffers {u32 handle, iova, len, role (0 data, 1 output)}
 *   patches {u32 dst handle, dst offset, src handle, src offset}
 *   bytes of every data buffer in table order
 *
 * All memory is allocated here. A buffer's blob IOVA only selects its window:
 * in the image aperture it gets whatever IOVA the DMA API returns (and is
 * reached through patches only); below it (shared aperture) or above it
 * (reserved IO region) it is mapped at the blob IOVA. Anything else is
 * rejected, as is every patch outside its buffers.
 *
 * ponytail: the program bytes themselves are not audited. They can name any
 * IOVA, so a replay runs only while no other session exists: the context then
 * maps nothing but the A5's own memory and these buffers. Root can still
 * misprogram the image engines.
 */
#include <linux/capability.h>
#include <linux/debugfs.h>
#include <linux/scatterlist.h>
#include <linux/unaligned.h>

#define ICP_REPLAY_MAGIC	0x52504349	/* "ICPR" */
#define ICP_REPLAY_MAX_BUFS	16
#define ICP_REPLAY_MAX_PATCHES	256
#define ICP_REPLAY_MAX_REQUEST	SZ_64M
#define ICP_REPLAY_MAX_MEM	SZ_256M
#define ICP_REPLAY_POISON	0xcd

#define ICP_REPLAY_SHARED_LO	(ICP_SHARED_IOVA + ICP_HFI_SIZE)
#define ICP_REPLAY_SHARED_HI	ICP_SECHEAP_IOVA
#define ICP_REPLAY_IMAGE_HI	((u64)ICP_IMAGE_IOVA + ICP_IMAGE_SIZE)
#define ICP_REPLAY_HIGH_HI	((u64)ICP_IMAGE_IOVA + ICP_HFI_IMAGE_SIZE)

#define ICP_REPLAY_BPS_FRAME_LEN	192
#define ICP_REPLAY_IPE_FRAME_LEN	3816

enum icp_replay_window {
	ICP_REPLAY_SHARED,
	ICP_REPLAY_IMAGE,
	ICP_REPLAY_HIGH,
	ICP_REPLAY_BAD,
};

struct icp_replay_hdr {
	__le32 magic, version, opcode, request_id, fw_handle, fw_offset, num_bufs, num_patches;
};

struct icp_replay_desc {
	__le32 handle, iova, len, role;	/* role: 0 data, 1 output */
};

struct icp_replay_patch {
	__le32 dst, dst_off, src, src_off;
};

struct icp_replay {
	u32 handle_type, config_len;
	const u8 *config, *data;
	const struct icp_replay_hdr *hdr;
	const struct icp_replay_desc *desc;
	const struct icp_replay_patch *patch;
	u32 num_bufs, num_patches;
};

struct icp_replay_mem {
	void *cpu;
	dma_addr_t dma;
	size_t size;
	u32 iova;	/* as the firmware sees it */
	bool fixed;	/* additionally mapped at iova */
};

static enum icp_replay_window icp_replay_window(u64 start, u64 size)
{
	u64 end = start + size;

	if (start >= ICP_REPLAY_SHARED_LO && end <= ICP_REPLAY_SHARED_HI)
		return ICP_REPLAY_SHARED;
	if (start >= ICP_IMAGE_IOVA && end <= ICP_REPLAY_IMAGE_HI)
		return ICP_REPLAY_IMAGE;
	if (start >= ICP_REPLAY_IMAGE_HI && end <= ICP_REPLAY_HIGH_HI)
		return ICP_REPLAY_HIGH;
	return ICP_REPLAY_BAD;
}

static int icp_replay_find(const struct icp_replay *r, __le32 handle)
{
	unsigned int i;

	for (i = 0; i < r->num_bufs; i++)
		if (r->desc[i].handle == handle)
			return i;
	return -ENOENT;
}

/* Every size, offset and IOVA of the request is checked here. */
static int icp_replay_parse(const u8 *req, size_t size, struct icp_replay *r)
{
	u64 tables, data = 0, mem = 0;
	u32 opcode, config_len, fw_len, fw_offset;
	unsigned int i, j;
	bool fw = false;

	if (size < 8)
		return -EINVAL;
	r->handle_type = get_unaligned_le32(req);
	r->config_len = get_unaligned_le32(req + 4);
	switch (r->handle_type) {
	case ICP_HFI_HANDLE_BPS:
		config_len = 768;
		opcode = ICP_HFI_OP_BPS_FRAME_PROCESS;
		fw_len = ICP_REPLAY_BPS_FRAME_LEN;
		break;
	case ICP_HFI_HANDLE_IPE_RT:
	case ICP_HFI_HANDLE_IPE_NON_RT:
		config_len = 1216;
		opcode = ICP_HFI_OP_IPE_FRAME_PROCESS;
		fw_len = ICP_REPLAY_IPE_FRAME_LEN;
		break;
	default:
		return -EINVAL;
	}
	if (r->config_len != config_len || size < 8 + config_len + sizeof(*r->hdr))
		return -EINVAL;
	r->config = req + 8;
	/* config_len is a multiple of 4: the tables stay aligned. */
	r->hdr = (const void *)(r->config + config_len);
	req = (const u8 *)r->hdr;
	size -= 8 + config_len;

	if (le32_to_cpu(r->hdr->magic) != ICP_REPLAY_MAGIC ||
	    le32_to_cpu(r->hdr->version) != 1 || le32_to_cpu(r->hdr->opcode) != opcode)
		return -EINVAL;
	r->num_bufs = le32_to_cpu(r->hdr->num_bufs);
	r->num_patches = le32_to_cpu(r->hdr->num_patches);
	if (!r->num_bufs || r->num_bufs > ICP_REPLAY_MAX_BUFS ||
	    r->num_patches > ICP_REPLAY_MAX_PATCHES)
		return -EINVAL;
	tables = sizeof(*r->hdr) + r->num_bufs * sizeof(*r->desc) +
		 r->num_patches * sizeof(*r->patch);
	if (tables > size)
		return -EINVAL;
	r->desc = (const void *)(req + sizeof(*r->hdr));
	r->patch = (const void *)(r->desc + r->num_bufs);
	r->data = req + tables;

	fw_offset = le32_to_cpu(r->hdr->fw_offset);
	for (i = 0; i < r->num_bufs; i++) {
		const struct icp_replay_desc *d = &r->desc[i], *o;
		u32 len = le32_to_cpu(d->len), role = le32_to_cpu(d->role);
		u64 start = le32_to_cpu(d->iova), asize = ALIGN((u64)len, PAGE_SIZE);
		enum icp_replay_window window = icp_replay_window(start, asize);

		if (!len || len > ICP_REPLAY_MAX_REQUEST || role > 1 ||
		    !IS_ALIGNED(start, PAGE_SIZE) || window == ICP_REPLAY_BAD ||
		    (role && window != ICP_REPLAY_IMAGE))
			return -EINVAL;
		mem += asize;
		for (j = 0, o = r->desc; j < i; j++, o++) {
			u64 ostart = le32_to_cpu(o->iova);
			u64 oend = ostart + ALIGN((u64)le32_to_cpu(o->len), PAGE_SIZE);

			if (o->handle == d->handle ||
			    (window != ICP_REPLAY_IMAGE && start < oend && ostart < start + asize))
				return -EINVAL;
		}
		if (role)
			continue;
		/* The A5 reads the FW command: it must be MEM_MAPped (shared). */
		if (d->handle == r->hdr->fw_handle)
			fw = window == ICP_REPLAY_SHARED && IS_ALIGNED(fw_offset, 4) &&
			     (u64)fw_offset + fw_len <= len;
		data += len;
	}
	if (!fw || mem > ICP_REPLAY_MAX_MEM || tables + data != size)
		return -EINVAL;

	for (i = 0; i < r->num_patches; i++) {
		const struct icp_replay_patch *p = &r->patch[i];
		int dst = icp_replay_find(r, p->dst), src = icp_replay_find(r, p->src);

		if (dst < 0 || src < 0 ||
		    (u64)le32_to_cpu(p->dst_off) + 4 > le32_to_cpu(r->desc[dst].len) ||
		    le32_to_cpu(p->src_off) >= le32_to_cpu(r->desc[src].len))
			return -EINVAL;
	}
	return 0;
}

/*
 * ACK of CONFIG_IO, FRAME_PROCESS, ABORT or DESTROY for either engine: header
 * error and, where rc is wanted, the first payload word.
 */
static int icp_replay_match(const void *buf, size_t size, u32 type, u32 opcode,
			    u64 cookie1, u64 cookie2, u32 *rc)
{
	const struct icp_hfi_async_ack *ack = buf;
	u32 error;

	if (size < sizeof(struct icp_hfi_pkt_hdr) || size % 4 || get_unaligned_le32(buf) != size)
		return -EPROTO;
	if (get_unaligned_le32(&ack->type) != type)
		return -EAGAIN;
	if (size < sizeof(*ack))
		return -EPROTO;
	if (get_unaligned_le32(&ack->opcode) != opcode ||
	    get_unaligned_le64(&ack->user_data1) != cookie1 ||
	    get_unaligned_le64(&ack->user_data2) != cookie2)
		return -EAGAIN;
	error = get_unaligned_le32(&ack->err);
	if (opcode == ICP_HFI_OP_BPS_ABORT || opcode == ICP_HFI_OP_IPE_ABORT)
		return error && error != ICP_HFI_ERR_ABORTED ? -EREMOTEIO : 0;
	if (opcode == ICP_HFI_OP_BPS_DESTROY || opcode == ICP_HFI_OP_IPE_DESTROY)
		return error ? -EREMOTEIO : 0;
	if (size < sizeof(*ack) + 4)
		return -EPROTO;
	*rc = get_unaligned_le32((const u8 *)buf + sizeof(*ack));
	return error || *rc ? -EREMOTEIO : 0;
}

/* One transaction with the session's cookie; session_lock held. */
static int icp_replay_cmd(struct icp_a5 *icp, u32 type, u32 opcode, u64 session_cookie,
			  u32 handle, const void *payload, size_t size, bool *published)
{
	struct icp_hfi_session_result result;
	__le32 packet[14];
	u32 reply, rc = 0;
	u64 cookie;
	int ret, bytes;

	ret = icp_session_cookie(icp, &cookie);
	if (ret)
		return ret;
	bytes = icp_hfi_async_pack(packet, sizeof(packet), type, opcode, session_cookie,
				   cookie, handle, payload, size);
	if (bytes < 0)
		return bytes;
	reply = type == ICP_HFI_CMD_IPEBPS_ASYNC_INDIRECT ?
		ICP_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK : ICP_HFI_MSG_IPEBPS_ASYNC_DIRECT_ACK;
	/* MEM_(UN)MAP replies are already understood. */
	icp->replay_rc = opcode == ICP_HFI_OP_MEM_MAP || opcode == ICP_HFI_OP_MEM_UNMAP ?
			 NULL : &rc;
	dma_wmb();
	ret = icp_transaction_reply(icp, packet, bytes, reply, opcode, session_cookie,
				    cookie, &result, NULL, published);
	icp->replay_rc = NULL;
	if (ret)
		dev_err(icp->dev, "replay opcode %u failed: %d, rc %#x\n", opcode, ret, rc);
	return ret;
}

static int icp_replay_mem_map(struct icp_a5 *icp, u32 opcode, u64 cookie, u32 handle,
			      const struct icp_replay_mem *m)
{
	const struct icp_hfi_mem_map region = {
		.count = cpu_to_le32(1),
		.start = cpu_to_le32(m->iova),
		.length = cpu_to_le32(m->size),
	};

	return icp_replay_cmd(icp, ICP_HFI_CMD_IPEBPS_ASYNC_DIRECT, opcode, cookie, handle,
			      &region, sizeof(region), NULL);
}

static int icp_replay_alloc(struct icp_a5 *icp, struct icp_replay_mem *m, u32 iova, u32 len)
{
	struct device *dev = &icp->context->dev;
	struct sg_table sgt;
	ssize_t mapped;
	int ret;

	m->size = PAGE_ALIGN(len);
	m->cpu = dma_alloc_coherent(dev, m->size, &m->dma, GFP_KERNEL);
	if (!m->cpu)
		return -ENOMEM;
	if (icp_replay_window(iova, m->size) == ICP_REPLAY_IMAGE) {
		m->iova = m->dma;
		return icp_replay_window(m->dma, m->size) == ICP_REPLAY_IMAGE ? 0 : -ERANGE;
	}
	m->iova = iova;
	ret = dma_get_sgtable(dev, &sgt, m->cpu, m->dma, m->size);
	if (ret)
		return ret;
	mapped = iommu_map_sg(icp->domain, iova, sgt.sgl, sgt.orig_nents,
			      IOMMU_READ | IOMMU_WRITE, GFP_KERNEL);
	sg_free_table(&sgt);
	if (mapped < 0)
		return mapped;
	m->fixed = true;
	return mapped == m->size ? 0 : -EIO;
}

static void icp_replay_free(struct icp_a5 *icp, struct icp_replay_mem *m)
{
	if (!m->cpu)
		return;
	if (m->fixed && iommu_unmap(icp->domain, m->iova, m->size) != m->size)
		dev_err(icp->dev, "replay unmap %#x failed\n", m->iova);
	dma_free_coherent(&icp->context->dev, m->size, m->cpu, m->dma);
	m->cpu = NULL;
}

/* Called with session_lock held and the A5 up with no session. */
static int icp_replay_submit(struct icp_a5 *icp, const struct icp_replay *r,
			     struct icp_replay_mem *mem, u8 **out, size_t *out_len)
{
	struct icp_replay_mem *config = &mem[ICP_REPLAY_MAX_BUFS];
	bool bps = r->handle_type == ICP_HFI_HANDLE_BPS;
	struct icp_hfi_create_handle create = {
		.size = cpu_to_le32(sizeof(create)),
		.type = cpu_to_le32(ICP_HFI_CMD_IPEBPS_CREATE_HANDLE),
		.handle_type = cpu_to_le32(r->handle_type),
	};
	struct icp_hfi_session_result result;
	const __le32 abort[4] = {};
	const __le64 destroy = 0;
	const u8 *data = r->data;
	bool published = false;
	__le32 address = 0, config_address;
	size_t total = 0, pos = 0;
	u64 session, cookie;
	unsigned int i;
	u32 handle;
	int ret;

	for (i = 0; i < r->num_bufs; i++) {
		u32 len = le32_to_cpu(r->desc[i].len);

		ret = icp_replay_alloc(icp, &mem[i], le32_to_cpu(r->desc[i].iova), len);
		if (ret)
			return ret;
		if (r->desc[i].role) {
			memset(mem[i].cpu, ICP_REPLAY_POISON, mem[i].size);
			total += len;
		} else {
			memcpy(mem[i].cpu, data, len);
			data += len;
		}
		if (r->desc[i].handle == r->hdr->fw_handle)
			address = cpu_to_le32(mem[i].iova + le32_to_cpu(r->hdr->fw_offset));
	}
	/* Bounds were checked by icp_replay_parse(). */
	for (i = 0; i < r->num_patches; i++) {
		const struct icp_replay_patch *p = &r->patch[i];

		put_unaligned_le32(mem[icp_replay_find(r, p->src)].iova + le32_to_cpu(p->src_off),
				   mem[icp_replay_find(r, p->dst)].cpu + le32_to_cpu(p->dst_off));
	}
	/* The config buffer sits in the image aperture, as in a real session. */
	ret = icp_replay_alloc(icp, config, ICP_IMAGE_IOVA, r->config_len);
	if (ret)
		return ret;
	memcpy(config->cpu, r->config, r->config_len);
	config_address = cpu_to_le32(config->iova);

	ret = icp_session_cookie(icp, &session);
	if (!ret)
		ret = icp_session_cookie(icp, &cookie);
	if (ret)
		return ret;
	create.user_data1 = cpu_to_le64(session);
	create.user_data2 = cpu_to_le64(cookie);
	ret = icp_transaction_result(icp, &create, sizeof(create),
				     ICP_HFI_MSG_IPEBPS_CREATE_HANDLE_ACK, 0,
				     session, cookie, &result);
	if (ret)
		return ret;
	handle = result.handle;

	ret = icp_replay_mem_map(icp, ICP_HFI_OP_MEM_MAP, session, handle, config);
	if (ret)
		return ret;
	ret = icp_replay_cmd(icp, ICP_HFI_CMD_IPEBPS_ASYNC_INDIRECT,
			     bps ? ICP_HFI_OP_BPS_CONFIG_IO : ICP_HFI_OP_IPE_CONFIG_IO,
			     session, handle, &config_address, sizeof(config_address), NULL);
	for (i = 0; !ret && i < r->num_bufs; i++)
		if (icp_replay_window(mem[i].iova, mem[i].size) == ICP_REPLAY_SHARED)
			ret = icp_replay_mem_map(icp, ICP_HFI_OP_MEM_MAP, session, handle, &mem[i]);
	if (ret)
		return ret;

	ret = icp_replay_cmd(icp, ICP_HFI_CMD_IPEBPS_ASYNC_INDIRECT, le32_to_cpu(r->hdr->opcode),
			     session, handle, &address, sizeof(address), &published);
	if (ret) {
		/* As a failed session frame: the engine may still own the DMA. */
		if (published)
			icp->wedged = true;
		return ret;
	}
	dma_rmb();
	*out = kvmalloc(total, GFP_KERNEL);
	if (*out) {
		for (i = 0; i < r->num_bufs; i++) {
			if (!r->desc[i].role)
				continue;
			memcpy(*out + pos, mem[i].cpu, le32_to_cpu(r->desc[i].len));
			pos += le32_to_cpu(r->desc[i].len);
		}
		*out_len = total;
	}

	ret = icp_replay_cmd(icp, ICP_HFI_CMD_IPEBPS_ASYNC_DIRECT,
			     bps ? ICP_HFI_OP_BPS_ABORT : ICP_HFI_OP_IPE_ABORT,
			     session, handle, abort, sizeof(abort), NULL);
	for (i = 0; !ret && i < r->num_bufs; i++)
		if (icp_replay_window(mem[i].iova, mem[i].size) == ICP_REPLAY_SHARED)
			ret = icp_replay_mem_map(icp, ICP_HFI_OP_MEM_UNMAP, session, handle,
						 &mem[i]);
	if (!ret)
		ret = icp_replay_mem_map(icp, ICP_HFI_OP_MEM_UNMAP, session, handle, config);
	if (!ret)
		ret = icp_replay_cmd(icp, ICP_HFI_CMD_IPEBPS_ASYNC_DIRECT,
				     bps ? ICP_HFI_OP_BPS_DESTROY : ICP_HFI_OP_IPE_DESTROY,
				     session, handle, &destroy, sizeof(destroy), NULL);
	if (ret)
		return ret;
	return *out ? 0 : -ENOMEM;
}

static int icp_replay_run(struct icp_a5 *icp, const struct icp_replay *r,
			  u8 **out, size_t *out_len)
{
	struct icp_replay_mem *mem;
	unsigned int i;
	int ret;

	mem = kcalloc(ICP_REPLAY_MAX_BUFS + 1, sizeof(*mem), GFP_KERNEL);
	if (!mem)
		return -ENOMEM;
	/* No device_lock(): remove() holds it while draining this write. */
	ret = pm_runtime_resume_and_get(icp->dev);
	if (ret < 0)
		goto free;
	mutex_lock(&icp->session_lock);
	ret = atomic_read(&icp->fault);
	if (icp->removing || icp->wedged)
		ret = -ENODEV;
	else if (icp->system_suspending || !list_empty(&icp->sessions))
		ret = -EBUSY;
	else if (!ret && (!icp->hfi_ready || !icp->pc_disabled))
		ret = -EHOSTDOWN;
	if (ret)
		goto unlock;

	ret = icp_replay_submit(icp, r, mem, out, out_len);
	if (ret) {
		/* Stop the A5 before its memory goes; the next resume reboots it. */
		icp_fail(icp, ret);
		if (icp_halt(icp))
			icp->wedged = true;
	}
	if (icp->wedged) {
		dev_err(icp->dev, "replay: DMA retained/uncertain, keeping buffers until reboot\n");
		goto unlock;
	}
	for (i = 0; i <= ICP_REPLAY_MAX_BUFS; i++)
		icp_replay_free(icp, &mem[i]);
unlock:
	mutex_unlock(&icp->session_lock);
	pm_runtime_put_sync_suspend(icp->dev);
free:
	/* A wedged run keeps pages and mappings until reboot; only this table goes. */
	kfree(mem);
	return ret;
}

struct icp_replay_file {
	struct icp_a5 *icp;
	struct mutex lock;
	bool used;
	u8 *out;
	size_t out_len;
};

static int icp_replay_open(struct inode *inode, struct file *file)
{
	struct icp_replay_file *f;

	if (!capable(CAP_SYS_RAWIO))
		return -EPERM;
	f = kzalloc(sizeof(*f), GFP_KERNEL);
	if (!f)
		return -ENOMEM;
	f->icp = inode->i_private;
	mutex_init(&f->lock);
	file->private_data = f;
	return 0;
}

static ssize_t icp_replay_write(struct file *file, const char __user *buf,
				size_t count, loff_t *ppos)
{
	struct icp_replay_file *f = file->private_data;
	struct icp_replay r;
	ssize_t ret;
	u8 *req;

	if (*ppos || count > ICP_REPLAY_MAX_REQUEST)
		return -EINVAL;
	req = vmemdup_user(buf, count);
	if (IS_ERR(req))
		return PTR_ERR(req);
	mutex_lock(&f->lock);
	ret = f->used ? -EBUSY : icp_replay_parse(req, count, &r);
	if (!ret) {
		f->used = true;
		ret = icp_replay_run(f->icp, &r, &f->out, &f->out_len);
		if (ret) {
			kvfree(f->out);
			f->out = NULL;
			f->out_len = 0;
		}
	}
	mutex_unlock(&f->lock);
	kvfree(req);
	return ret ?: count;
}

/* *ppos counts from the start of the outputs; the request does not move it. */
static ssize_t icp_replay_read(struct file *file, char __user *buf, size_t count, loff_t *ppos)
{
	struct icp_replay_file *f = file->private_data;
	ssize_t ret;

	mutex_lock(&f->lock);
	ret = simple_read_from_buffer(buf, count, ppos, f->out, f->out_len);
	mutex_unlock(&f->lock);
	return ret;
}

static int icp_replay_release(struct inode *inode, struct file *file)
{
	struct icp_replay_file *f = file->private_data;

	kvfree(f->out);
	kfree(f);
	return 0;
}

/* write() leaves the file position alone: read() starts at the first output. */
static const struct file_operations icp_replay_fops = {
	.owner = THIS_MODULE,
	.open = icp_replay_open,
	.write = icp_replay_write,
	.read = icp_replay_read,
	.llseek = default_llseek,
	.release = icp_replay_release,
};

static void icp_replay_register(struct icp_a5 *icp)
{
	icp->replay_dir = debugfs_create_dir("qcom-icp", NULL);
	debugfs_create_file("replay", 0600, icp->replay_dir, icp, &icp_replay_fops);
}

/* Waits for a running replay; no new one starts afterwards. */
static void icp_replay_unregister(struct icp_a5 *icp)
{
	debugfs_remove(icp->replay_dir);
	icp->replay_dir = NULL;
}

#if IS_ENABLED(CONFIG_VIDEO_QCOM_ICP_KUNIT_TEST)
#include "icp-replay-test.c"
#endif
