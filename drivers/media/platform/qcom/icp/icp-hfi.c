// SPDX-License-Identifier: GPL-2.0-only
/*
 * Titan 170 ICP host firmware interface: queues and firmware image loading.
 * Hardware independent so it can be unit tested.
 */

#include <linux/bits.h>
#include <linux/elf.h>
#include <linux/errno.h>
#include <linux/limits.h>
#include <linux/log2.h>
#include <linux/math.h>
#include <linux/minmax.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <asm/barrier.h>

#include "icp-hfi.h"

/* Bound quadratic overlap checks independently of untrusted e_phnum. */
#define ICP_ELF_MAX_PHDRS 128

/*
 * Interrupt driven queues as the downstream driver configures them
 * (event_driven_mode 0); the debug queue raises its interrupt only at a
 * 1024-word watermark.
 */
void icp_hfi_qtbl_init(struct icp_hfi_qtbl *t,
		       const u32 start[ICP_HFI_NUM_Q],
		       const u32 words[ICP_HFI_NUM_Q])
{
	unsigned int i;

	memset(t, 0, sizeof(*t));
	t->hdr.version = cpu_to_le32(0xffffffff);
	t->hdr.size = cpu_to_le32(sizeof(*t));
	t->hdr.qhdr0_offset = cpu_to_le32(sizeof(t->hdr));
	t->hdr.qhdr_size = cpu_to_le32(sizeof(t->q[0]));
	t->hdr.num_q = cpu_to_le32(ICP_HFI_NUM_Q);
	t->hdr.num_active_q = cpu_to_le32(ICP_HFI_NUM_Q);

	for (i = 0; i < ICP_HFI_NUM_Q; i++) {
		struct icp_hfi_qhdr *q = &t->q[i];

		q->status = cpu_to_le32(1);
		q->start_addr = cpu_to_le32(start[i]);
		q->type = cpu_to_le32(i);
		q->q_size = cpu_to_le32(words[i]);
		q->rx_wm = cpu_to_le32(1);
		q->tx_wm = cpu_to_le32(i == ICP_HFI_Q_DBG ? 1024 : 1);
		q->rx_req = cpu_to_le32(i == ICP_HFI_Q_DBG ? 0 : 1);
	}
}

/*
 * Copy one packet into a ring and publish it. The caller serializes
 * producers and rings the doorbell afterwards. One word always stays free,
 * as in the firmware's own producer.
 */
int icp_hfi_write(struct icp_hfi_qhdr *q, __le32 *ring, u32 ring_words,
		  const void *pkt, u32 bytes)
{
	const struct icp_hfi_pkt_hdr *hdr = pkt;
	u32 words = bytes / 4;
	u32 r, w, space, first;

	if (ring_words < 3 || ring_words > U32_MAX / sizeof(*ring) ||
	    bytes < sizeof(*hdr) || bytes % 4 ||
	    get_unaligned_le32(pkt) != bytes)
		return -EINVAL;
	if (le32_to_cpu(READ_ONCE(q->q_size)) != ring_words)
		return -EIO;

	r = le32_to_cpu(READ_ONCE(q->read_idx));
	w = le32_to_cpu(READ_ONCE(q->write_idx));
	if (r >= ring_words || w >= ring_words)
		return -EIO;

	space = w >= r ? ring_words - (w - r) : r - w;
	if (space <= words)
		return -ENOSPC;
	/* Firmware must finish consuming the released slots before reuse. */
	dma_mb();

	first = min(words, ring_words - w);
	memcpy(ring + w, pkt, first * 4);
	memcpy(ring, (const u8 *)pkt + first * 4, (words - first) * 4);

	/* Packet contents before the index that publishes them. */
	dma_wmb();
	WRITE_ONCE(q->write_idx, cpu_to_le32((w + words) % ring_words));

	return 0;
}

/*
 * Copy out one framed packet. Returns its length in words, 0 when the ring
 * is empty, or a negative error for corrupt indices or packet sizes. On error
 * the indices are left untouched for inspection.
 */
int icp_hfi_read(struct icp_hfi_qhdr *q, const __le32 *ring, u32 ring_words,
		 __le32 *out, u32 out_words)
{
	u32 r, w, avail, bytes, words, first;

	if (ring_words < 3 || ring_words > U32_MAX / sizeof(*ring))
		return -EINVAL;
	if (le32_to_cpu(READ_ONCE(q->q_size)) != ring_words)
		return -EIO;
	r = le32_to_cpu(READ_ONCE(q->read_idx));
	w = le32_to_cpu(READ_ONCE(q->write_idx));
	if (r >= ring_words || w >= ring_words)
		return -EIO;
	if (r == w)
		return 0;

	/* Observe the index before the packet it publishes. */
	dma_rmb();

	avail = w > r ? w - r : ring_words - r + w;
	bytes = le32_to_cpu(READ_ONCE(ring[r]));
	words = bytes / 4;
	if (bytes % 4 || words < 2 || words > avail || words > out_words)
		return -EIO;

	first = min(words, ring_words - r);
	memcpy(out, ring + r, first * 4);
	memcpy(out + first, ring, (words - first) * 4);

	/* Finish reading before handing the space back. */
	dma_mb();
	WRITE_ONCE(q->read_idx, cpu_to_le32((r + words) % ring_words));

	return words;
}

/*
 * Place the PT_LOAD segments of a 32-bit ARM ELF at their virtual addresses
 * inside dst, which the A5 sees at IOVA 0. Memory-only tails are zeroed.
 * Every segment is validated before anything is written. Returns the number
 * of loaded segments.
 */
int icp_a5_load_elf(void *dst, size_t dst_size, const u8 *elf, size_t size)
{
	const struct elf32_hdr *eh = (const void *)elf;
	const struct elf32_phdr *ph, *other;
	u32 phoff, off, va, pa, filesz, memsz, align;
	u16 phnum;
	unsigned int i, j;
	bool entry_backed = false;
	int loaded = 0;

	if (size < sizeof(*eh) || memcmp(elf, ELFMAG, SELFMAG) ||
	    eh->e_ident[EI_CLASS] != ELFCLASS32 ||
	    eh->e_ident[EI_DATA] != ELFDATA2LSB ||
	    eh->e_ident[EI_VERSION] != EV_CURRENT ||
	    get_unaligned_le16(&eh->e_type) != ET_EXEC ||
	    get_unaligned_le16(&eh->e_machine) != EM_ARM ||
	    get_unaligned_le32(&eh->e_version) != EV_CURRENT ||
	    get_unaligned_le16(&eh->e_ehsize) != sizeof(*eh) ||
	    get_unaligned_le16(&eh->e_phentsize) != sizeof(*ph) ||
	    get_unaligned_le32(&eh->e_entry))
		return -EINVAL;

	phnum = get_unaligned_le16(&eh->e_phnum);
	phoff = get_unaligned_le32(&eh->e_phoff);
	if (!phnum || phnum > ICP_ELF_MAX_PHDRS ||
	    phoff < sizeof(*eh) || (u64)phoff + (u64)phnum * sizeof(*ph) > size)
		return -EINVAL;

	for (i = 0; i < phnum; i++) {
		ph = (const void *)(elf + phoff + i * sizeof(*ph));
		if (get_unaligned_le32(&ph->p_type) != PT_LOAD)
			continue;
		off = get_unaligned_le32(&ph->p_offset);
		va = get_unaligned_le32(&ph->p_vaddr);
		pa = get_unaligned_le32(&ph->p_paddr);
		filesz = get_unaligned_le32(&ph->p_filesz);
		memsz = get_unaligned_le32(&ph->p_memsz);
		align = get_unaligned_le32(&ph->p_align);
		if (filesz > memsz || (u64)off + filesz > size || pa != va ||
		    (u64)va + memsz > dst_size || (u64)va + memsz > U32_MAX + 1ULL ||
		    (align > 1 && (!is_power_of_2(align) || ((va - off) & (align - 1)))))
			return -EINVAL;
		if (!memsz)
			continue;

		for (j = 0; j < i; j++) {
			u32 start, len;

			other = (const void *)(elf + phoff + j * sizeof(*other));
			if (get_unaligned_le32(&other->p_type) != PT_LOAD)
				continue;
			start = get_unaligned_le32(&other->p_vaddr);
			len = get_unaligned_le32(&other->p_memsz);
			if (len && (u64)va < (u64)start + len &&
			    (u64)start < (u64)va + memsz)
				return -EINVAL;
		}
		if (!va && filesz && (get_unaligned_le32(&ph->p_flags) & PF_X))
			entry_backed = true;
		loaded++;
	}
	if (!loaded || !entry_backed)
		return -EINVAL;

	/* Do not alter destination memory until every segment has passed. */
	for (i = 0; i < phnum; i++) {
		ph = (const void *)(elf + phoff + i * sizeof(*ph));
		if (get_unaligned_le32(&ph->p_type) != PT_LOAD)
			continue;
		va = get_unaligned_le32(&ph->p_vaddr);
		off = get_unaligned_le32(&ph->p_offset);
		filesz = get_unaligned_le32(&ph->p_filesz);
		memsz = get_unaligned_le32(&ph->p_memsz);
		if (!memsz)
			continue;
		memcpy((u8 *)dst + va, elf + off, filesz);
		memset((u8 *)dst + va + filesz, 0, memsz - filesz);
	}

	return loaded;
}

/*
 * BPS replies (A52 firmware): header, then status and, for CONFIG_IO, the CDM
 * work buffer size. Only those two words are consumed; the replay that ran the
 * captured stock job accepted the same.
 */
static int icp_hfi_match_bps_response(const u8 *data, size_t size, u32 type, u32 opcode,
				      u64 cookie1, u64 cookie2,
				      struct icp_hfi_session_result *result)
{
	bool indirect = opcode == ICP_HFI_OP_BPS_CONFIG_IO ||
			opcode == ICP_HFI_OP_BPS_FRAME_PROCESS;
	bool abort = opcode == ICP_HFI_OP_BPS_ABORT;
	bool done = abort || opcode == ICP_HFI_OP_BPS_DESTROY;
	const size_t header = sizeof(struct icp_hfi_async_ack);
	struct icp_hfi_session_result value = {};
	u32 error;

	if (type != (indirect ? ICP_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK :
				ICP_HFI_MSG_IPEBPS_ASYNC_DIRECT_ACK))
		return -EINVAL;
	if (size < sizeof(struct icp_hfi_pkt_hdr) || size > U32_MAX ||
	    size % 4 || get_unaligned_le32(data) != size)
		return -EPROTO;
	if (get_unaligned_le32(data + 4) != type)
		return -EAGAIN;
	if (size < header)
		return -EPROTO;
	if (get_unaligned_le32(data + 8) != opcode ||
	    get_unaligned_le64(data + 12) != cookie1 ||
	    get_unaligned_le64(data + 20) != cookie2)
		return -EAGAIN;
	error = get_unaligned_le32(data + 28);
	if (error && (!abort || error != ICP_HFI_ERR_ABORTED))
		return -EREMOTEIO;
	if (!done) {
		if (size < header + (opcode == ICP_HFI_OP_BPS_CONFIG_IO ? 8 : 4))
			return -EPROTO;
		if (get_unaligned_le32(data + header))
			return -EREMOTEIO;
		if (opcode == ICP_HFI_OP_BPS_CONFIG_IO)
			value.cdm_size = get_unaligned_le32(data + header + 4);
	}
	if (result)
		*result = value;
	return 0;
}

/*
 * Match both opaque host arguments before accepting a session result. Pixel's
 * CONFIG_IO result is nested after a command status, not at the ACK payload's
 * first word. MEM_MAP and MEM_UNMAP allocate a payload without writing it;
 * only their ACK header carries a result.
 * Leave the caller's result untouched for stale, failed or malformed replies.
 */
int icp_hfi_match_session_response(const void *buf, size_t size, u32 type,
				   u32 opcode, u64 cookie1, u64 cookie2,
				   struct icp_hfi_session_result *result)
{
	const u8 *data = buf;
	struct icp_hfi_session_result value = {};
	size_t payload_size, user_arg_offset;
	bool opaque_payload = false;
	u32 error;

	if (!result || !cookie1 || !cookie2)
		return -EINVAL;
	if (opcode >= ICP_HFI_OP_BPS_CONFIG_IO && opcode <= ICP_HFI_OP_BPS_DESTROY)
		return icp_hfi_match_bps_response(data, size, type, opcode, cookie1,
						  cookie2, result);
	if (type == ICP_HFI_MSG_IPEBPS_CREATE_HANDLE_ACK) {
		if (opcode)
			return -EINVAL;
	} else if (type == ICP_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK &&
		   opcode == ICP_HFI_OP_IPE_CONFIG_IO) {
		payload_size = sizeof(struct icp_hfi_ipe_config_done);
		user_arg_offset = offsetof(struct icp_hfi_ipe_config_done, user_arg);
	} else if (type == ICP_HFI_MSG_IPEBPS_ASYNC_DIRECT_ACK &&
		   (opcode == ICP_HFI_OP_IPE_ABORT || opcode == ICP_HFI_OP_IPE_DESTROY)) {
		payload_size = sizeof(struct icp_hfi_ipe_done);
		user_arg_offset = offsetof(struct icp_hfi_ipe_done, user_arg);
	} else if (type == ICP_HFI_MSG_IPEBPS_ASYNC_DIRECT_ACK &&
		   (opcode == ICP_HFI_OP_MEM_MAP || opcode == ICP_HFI_OP_MEM_UNMAP)) {
		payload_size = sizeof(struct icp_hfi_mem_map_done);
		opaque_payload = true;
	} else {
		return -EINVAL;
	}
	if (size < sizeof(struct icp_hfi_pkt_hdr) || size > U32_MAX ||
	    size % 4 || get_unaligned_le32(data) != size)
		return -EPROTO;
	if (get_unaligned_le32(data + 4) != type)
		return -EAGAIN;
	if (size < sizeof(struct icp_hfi_async_ack))
		return -EPROTO;
	if (type == ICP_HFI_MSG_IPEBPS_CREATE_HANDLE_ACK) {
		if (get_unaligned_le64(data + 16) != cookie1 ||
		    get_unaligned_le64(data + 24) != cookie2)
			return -EAGAIN;
		if (size != sizeof(struct icp_hfi_create_handle_ack))
			return -EPROTO;
		if (get_unaligned_le32(data + 8))
			return -EREMOTEIO;
		value.handle = get_unaligned_le32(data + 12);
		if (!value.handle)
			return -EPROTO;
	} else {
		if (get_unaligned_le32(data + 8) != opcode ||
		    get_unaligned_le64(data + 12) != cookie1 ||
		    get_unaligned_le64(data + 20) != cookie2)
			return -EAGAIN;
		if (opaque_payload && size != sizeof(struct icp_hfi_async_ack) + payload_size)
			return -EPROTO;
		error = get_unaligned_le32(data + 28);
		/* A firmware error may have no command-specific result payload. */
		if (error && (opcode != ICP_HFI_OP_IPE_ABORT || error != ICP_HFI_ERR_ABORTED))
			return -EREMOTEIO;
		if (size != sizeof(struct icp_hfi_async_ack) + payload_size)
			return -EPROTO;
		if (!opaque_payload) {
			data += sizeof(struct icp_hfi_async_ack);
			if (get_unaligned_le32(data) != (error ? ICP_HFI_STATUS_ABORTED : 0))
				return -EREMOTEIO;
			if (get_unaligned_le64(data + user_arg_offset))
				return -EPROTO;
			if (opcode == ICP_HFI_OP_IPE_CONFIG_IO) {
				value.scratch_size = get_unaligned_le32(data + 4);
				value.cdm_size = get_unaligned_le32(data + 8);
			}
		}
	}
	*result = value;
	return 0;
}

/*
 * Pixel OnDone_IpeFrameProcess emits exactly header32 + IpeFrameProcessDone40.
 * Match the session generation and independent request cookie before consuming
 * anything. Header error zero is insufficient: firmware status 0xa0005 is
 * translated to zero by ReleaseCallbackData but remains a nonzero result.
 *
 * Return only device values. The job layer still owns bounds checks, DMA
 * ownership and engine recovery; this parser cannot authorize an unmap/free.
 */
int icp_hfi_match_frame_response(const void *buf, size_t size, u64 session_cookie,
				 u64 request_cookie, struct icp_hfi_frame_result *result)
{
	const struct icp_hfi_async_ack *ack = buf;
	const struct icp_hfi_ipe_frame_done *done;
	struct icp_hfi_frame_result value;

	if (!buf || !result || !session_cookie || !request_cookie)
		return -EINVAL;
	if (size < sizeof(struct icp_hfi_pkt_hdr) || size > U32_MAX ||
	    size % sizeof(__le32) || get_unaligned_le32(buf) != size)
		return -EPROTO;
	if (get_unaligned_le32(&ack->type) != ICP_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK)
		return -EAGAIN;
	if (size < sizeof(*ack))
		return -EPROTO;
	if (get_unaligned_le32(&ack->opcode) != ICP_HFI_OP_IPE_FRAME_PROCESS ||
	    get_unaligned_le64(&ack->user_data1) != session_cookie ||
	    get_unaligned_le64(&ack->user_data2) != request_cookie)
		return -EAGAIN;
	if (size != sizeof(*ack) + sizeof(*done))
		return -EPROTO;
	done = (const void *)((const u8 *)buf + sizeof(*ack));
	/* The callback clears user_arg, but copies its natural padding verbatim. */
	if (get_unaligned_le64(&done->user_arg))
		return -EPROTO;
	if (get_unaligned_le32(&ack->err) || get_unaligned_le32(&done->status))
		return -EREMOTEIO;

	value.scratch_address = get_unaligned_le32(&done->scratch_address);
	value.pdi_offset = get_unaligned_le32(&done->pdi_offset);
	value.tfi_offset = get_unaligned_le32(&done->tfi_offset);
	value.tfr_offset = get_unaligned_le32(&done->tfr_offset);
	value.hang_dump_address = get_unaligned_le32(&done->hang_dump_address);
	value.hang_dump_size = get_unaligned_le32(&done->hang_dump_size);
	*result = value;
	return 0;
}

/*
 * Serialize an IPE/BPS async command for one firmware handle. payload is
 * the direct payload, or for the INDIRECT type one little-endian IOVA.
 * Returns the packet size in bytes.
 */
int icp_hfi_async_pack(void *buf, size_t cap, u32 type, u32 opcode,
		       u64 user_data1, u64 user_data2, u32 handle,
		       const void *payload, u32 payload_len)
{
	struct icp_hfi_async *a = buf;
	size_t size = sizeof(*a) + 4 + payload_len;

	if ((type != ICP_HFI_CMD_IPEBPS_ASYNC_DIRECT &&
	     type != ICP_HFI_CMD_IPEBPS_ASYNC_INDIRECT) ||
	    (type == ICP_HFI_CMD_IPEBPS_ASYNC_INDIRECT && payload_len != 4) ||
	    !handle || !payload || !payload_len || payload_len % 4 ||
	    payload_len > INT_MAX - sizeof(*a) - 4 || size > cap)
		return -EINVAL;

	a->size = cpu_to_le32(size);
	a->type = cpu_to_le32(type);
	a->opcode = cpu_to_le32(opcode);
	a->user_data1 = cpu_to_le64(user_data1);
	a->user_data2 = cpu_to_le64(user_data2);
	a->num_handles = cpu_to_le32(1);
	put_unaligned_le32(handle, a + 1);
	memcpy((u8 *)(a + 1) + 4, payload, payload_len);

	return size;
}

/* A SET_PROPERTY command has one property ID followed by its value words. */
int icp_hfi_set_property_pack(void *buf, size_t cap, const u32 *props,
			      u32 count)
{
	u32 bytes, i;

	if (!count || !props || count > (INT_MAX - 12) / 4 ||
	    (size_t)count * 4 + 12 > cap)
		return -EINVAL;
	bytes = count * 4 + 12;
	put_unaligned_le32(bytes, buf);
	put_unaligned_le32(ICP_HFI_CMD_SYS_SET_PROPERTY, (u8 *)buf + 4);
	put_unaligned_le32(1, (u8 *)buf + 8);
	for (i = 0; i < count; i++)
		put_unaligned_le32(props[i], (u8 *)buf + 12 + i * 4);

	return bytes;
}

/*
 * Only a complete reply for the outstanding transaction can wake its waiter.
 * Other (including unknown) messages are drained without consuming a cookie.
 * INIT has no cookie on the wire: the platform must drain old queues and
 * serialize boot/reset before submitting another INIT.
 */
int icp_hfi_match_response(const void *buf, size_t size, u32 expected_type,
			   u64 expected_cookie)
{
	const u8 *data = buf;
	u32 type;

	if (expected_type != ICP_HFI_MSG_SYS_INIT_DONE &&
	    expected_type != ICP_HFI_MSG_SYS_PING_ACK &&
	    expected_type != ICP_HFI_MSG_SYS_PC_PREP_DONE)
		return -EINVAL;
	if (size < sizeof(struct icp_hfi_pkt_hdr) || size > U32_MAX ||
	    size % 4 || get_unaligned_le32(data) != size)
		return -EPROTO;
	type = get_unaligned_le32(data + 4);
	if (type != expected_type)
		return -EAGAIN;

	switch (type) {
	case ICP_HFI_MSG_SYS_PING_ACK:
		if (size != sizeof(struct icp_hfi_ping))
			return -EPROTO;
		return get_unaligned_le64(data + 8) == expected_cookie ? 0 : -EAGAIN;
	case ICP_HFI_MSG_SYS_PC_PREP_DONE:
		if (size != sizeof(struct icp_hfi_msg_pc_prep_done))
			return -EPROTO;
		return get_unaligned_le32(data + 8) ? -EREMOTEIO : 0;
	case ICP_HFI_MSG_SYS_INIT_DONE:
		if (size < sizeof(struct icp_hfi_msg_init_done))
			return -EPROTO;
		if (get_unaligned_le32(data + 8))
			return -EREMOTEIO;
		/* One supported-system property: ID plus the 36-byte payload.
		 * This is the supported API revision, not a measured Pixel reply.
		 */
		if (size != 56 || get_unaligned_le32(data + 12) != 1 ||
		    get_unaligned_le32(data + 16) != ICP_HFI_PROP_SYS_SUPPORTED ||
		    get_unaligned_le32(data + 20) != ICP_HFI_API_VERSION)
			return -EPROTO;
		return 0;
	default:
		return -EAGAIN;
	}
}

#if IS_ENABLED(CONFIG_VIDEO_QCOM_ICP_KUNIT_TEST)
#include "icp-hfi-test.c"
#endif
