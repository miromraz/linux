// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the ICP HFI queues and firmware image loader.
 * Included from icp-hfi.c.
 */

#include <kunit/test.h>
#include <linux/unaligned.h>

#define TEST_RING_WORDS	16

struct icp_hfi_test_q {
	struct icp_hfi_qhdr q;
	__le32 ring[TEST_RING_WORDS];
};

static void icp_hfi_test_set_idx(struct icp_hfi_test_q *t, u32 r, u32 w)
{
	t->q.q_size = cpu_to_le32(TEST_RING_WORDS);
	t->q.read_idx = cpu_to_le32(r);
	t->q.write_idx = cpu_to_le32(w);
}

static void icp_hfi_test_pkt(__le32 *pkt, u32 words, u32 type)
{
	u32 i;

	pkt[0] = cpu_to_le32(words * 4);
	pkt[1] = cpu_to_le32(type);
	for (i = 2; i < words; i++)
		pkt[i] = cpu_to_le32(0xa5000000 | i);
}

/* Offsets from the firmware DWARF, ICP-ABI.md "Queue layout". */
static void icp_hfi_test_layout(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, sizeof(struct icp_hfi_qtbl_hdr), 24);
	KUNIT_EXPECT_EQ(test, sizeof(struct icp_hfi_qhdr), 956);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_qhdr, status), 60);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_qhdr, start_addr), 124);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_qhdr, type), 188);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_qhdr, q_size), 252);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_qhdr, pkt_size), 316);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_qhdr, pkt_drop_cnt), 380);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_qhdr, rx_wm), 444);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_qhdr, tx_wm), 508);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_qhdr, rx_req), 572);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_qhdr, tx_req), 636);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_qhdr, rx_irq_status), 700);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_qhdr, tx_irq_status), 764);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_qhdr, read_idx), 828);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_qhdr, write_idx), 892);
	KUNIT_EXPECT_EQ(test, sizeof(struct icp_hfi_qtbl), 3848);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_qtbl, q[1]), 24 + 956);
	KUNIT_EXPECT_EQ(test, sizeof(struct icp_hfi_ping), 16);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_ping, user_data), 8);
	KUNIT_EXPECT_EQ(test, sizeof(struct icp_hfi_msg_init_done), 16);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_msg_init_done, err), 8);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_msg_init_done, num_prop), 12);
	KUNIT_EXPECT_EQ(test, sizeof(struct icp_hfi_msg_pc_prep_done), 12);
	KUNIT_EXPECT_EQ(test, sizeof(struct icp_hfi_msg_debug), 24);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_msg_debug, msg_size), 12);
	/* ICP-ABI.md "Packet ABI": CREATE_HANDLE, its ACK and ASYNC. */
	KUNIT_EXPECT_EQ(test, sizeof(struct icp_hfi_create_handle), 28);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_create_handle, user_data1), 12);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_create_handle, user_data2), 20);
	KUNIT_EXPECT_EQ(test, sizeof(struct icp_hfi_create_handle_ack), 32);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_create_handle_ack, handle), 12);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_create_handle_ack, user_data1), 16);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_create_handle_ack, user_data2), 24);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_async, num_handles), 28);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_async_ack, err), 28);
	KUNIT_EXPECT_EQ(test, sizeof(struct icp_hfi_async_ack), 32);
}

static void icp_hfi_test_async_pack(struct kunit *test)
{
	u8 buf[64], direct[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
	__le32 iova = cpu_to_le32(0x07a45600);

	memset(buf, 0xee, sizeof(buf));
	/* Single-handle INDIRECT command: 40 bytes, payload at 36. */
	KUNIT_ASSERT_EQ(test,
			icp_hfi_async_pack(buf, sizeof(buf),
					   ICP_HFI_CMD_IPEBPS_ASYNC_INDIRECT,
					   ICP_HFI_OP_IPE_CONFIG_IO,
					   0x1122334455667788ULL,
					   7,
					   0xabcd,
					   &iova,
					   sizeof(iova)),
			40);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(buf), 40);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(buf + 4), 0x0101000e);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(buf + 8), 5);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(buf + 12), 0x1122334455667788ULL);
	KUNIT_EXPECT_EQ(test, get_unaligned_le64(buf + 20), 7);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(buf + 28), 1);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(buf + 32), 0xabcd);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(buf + 36), 0x07a45600);
	KUNIT_EXPECT_EQ(test, buf[40], 0xee);

	/* Downstream DESTROY: 8-byte direct payload, 44 bytes in all. */
	KUNIT_EXPECT_EQ(test,
			icp_hfi_async_pack(buf, sizeof(buf),
					   ICP_HFI_CMD_IPEBPS_ASYNC_DIRECT,
					   ICP_HFI_OP_IPE_DESTROY,
					   0,
					   0,
					   1,
					   direct,
					   8),
			44);
	KUNIT_EXPECT_MEMEQ(test, buf + 36, direct, 8);

	KUNIT_EXPECT_EQ(test,
			icp_hfi_async_pack(buf, 43,
					   ICP_HFI_CMD_IPEBPS_ASYNC_DIRECT,
					   ICP_HFI_OP_IPE_DESTROY,
					   0,
					   0,
					   1,
					   direct,
					   8),
			-EINVAL);
	KUNIT_EXPECT_EQ(test,
			icp_hfi_async_pack(buf, sizeof(buf),
					   ICP_HFI_CMD_IPEBPS_ASYNC_DIRECT,
					   ICP_HFI_OP_IPE_DESTROY,
					   0,
					   0,
					   1,
					   direct,
					   6),
			-EINVAL);
}

static void icp_hfi_test_qtbl(struct kunit *test)
{
	static const u32 start[] = { 0x07401000, 0x07402000, 0x07408000 };
	static const u32 words[] = { 1024, 1024, 25600 };
	struct icp_hfi_qtbl *t;
	u8 *raw;

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	memset(t, 0xff, sizeof(*t));
	icp_hfi_qtbl_init(t, start, words);
	raw = (u8 *)t;

	KUNIT_EXPECT_EQ(test, le32_to_cpu(t->hdr.version), 0xffffffff);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(t->hdr.size), 3848);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(t->hdr.qhdr0_offset), 24);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(t->hdr.qhdr_size), 956);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(t->hdr.num_q), 3);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(t->hdr.num_active_q), 3);

	/* Message queue header: start address and words at raw offsets. */
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(raw + 24 + 956 + 60), 1);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(raw + 24 + 956 + 124),
			0x07402000);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(raw + 24 + 956 + 188), 1);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(raw + 24 + 956 + 252), 1024);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(t->q[ICP_HFI_Q_DBG].q_size), 25600);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(t->q[ICP_HFI_Q_DBG].tx_wm), 1024);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(t->q[ICP_HFI_Q_DBG].rx_req), 0);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(t->q[ICP_HFI_Q_CMD].rx_req), 1);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(t->q[ICP_HFI_Q_CMD].read_idx), 0);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(t->q[ICP_HFI_Q_CMD].write_idx), 0);
	/* Fourth slot is reserved and stays clear. */
	KUNIT_EXPECT_EQ(test, le32_to_cpu(t->q[3].status), 0);
}

static void icp_hfi_test_roundtrip_wrap(struct kunit *test)
{
	struct icp_hfi_test_q *t;
	struct icp_hfi_ping ping = {
		.size = cpu_to_le32(sizeof(ping)),
		.type = cpu_to_le32(ICP_HFI_CMD_SYS_PING),
		.user_data = cpu_to_le64(0x1122334455667788ULL),
	};
	__le32 out[8];
	u32 start;

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);

	/* Every start position, including those splitting the packet. */
	for (start = 0; start < TEST_RING_WORDS; start++) {
		memset(t->ring, 0, sizeof(t->ring));
		icp_hfi_test_set_idx(t, start, start);
		KUNIT_ASSERT_EQ(test, icp_hfi_write(&t->q, t->ring,
						    TEST_RING_WORDS, &ping,
						    sizeof(ping)), 0);
		KUNIT_EXPECT_EQ(test, le32_to_cpu(t->q.write_idx),
				(start + 4) % TEST_RING_WORDS);
		KUNIT_ASSERT_EQ(test, icp_hfi_read(&t->q, t->ring,
						   TEST_RING_WORDS, out, 8), 4);
		KUNIT_EXPECT_MEMEQ(test, out, &ping, sizeof(ping));
		KUNIT_EXPECT_EQ(test, le32_to_cpu(t->q.read_idx),
				(start + 4) % TEST_RING_WORDS);
		KUNIT_EXPECT_EQ(test, icp_hfi_read(&t->q, t->ring,
						   TEST_RING_WORDS, out, 8), 0);
	}
}

static void icp_hfi_test_drain_in_order(struct kunit *test)
{
	struct icp_hfi_test_q *t;
	__le32 a[3], b[5], out[8];

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	icp_hfi_test_set_idx(t, 13, 13);
	icp_hfi_test_pkt(a, 3, ICP_HFI_MSG_SYS_PC_PREP_DONE);
	icp_hfi_test_pkt(b, 5, ICP_HFI_MSG_SYS_DEBUG);
	KUNIT_ASSERT_EQ(test, icp_hfi_write(&t->q, t->ring, TEST_RING_WORDS,
					    a, sizeof(a)), 0);
	KUNIT_ASSERT_EQ(test, icp_hfi_write(&t->q, t->ring, TEST_RING_WORDS,
					    b, sizeof(b)), 0);

	KUNIT_ASSERT_EQ(test, icp_hfi_read(&t->q, t->ring, TEST_RING_WORDS,
					   out, 8), 3);
	KUNIT_EXPECT_MEMEQ(test, out, a, sizeof(a));
	KUNIT_ASSERT_EQ(test, icp_hfi_read(&t->q, t->ring, TEST_RING_WORDS,
					   out, 8), 5);
	KUNIT_EXPECT_MEMEQ(test, out, b, sizeof(b));
	KUNIT_EXPECT_EQ(test, icp_hfi_read(&t->q, t->ring, TEST_RING_WORDS,
					   out, 8), 0);
}

static void icp_hfi_test_full(struct kunit *test)
{
	struct icp_hfi_test_q *t;
	__le32 pkt[4];

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	icp_hfi_test_pkt(pkt, 4, ICP_HFI_CMD_SYS_PING);

	/* 16 words, one kept free: three packets fit, the fourth does not. */
	icp_hfi_test_set_idx(t, 5, 5);
	KUNIT_EXPECT_EQ(test, icp_hfi_write(&t->q, t->ring, TEST_RING_WORDS,
					    pkt, sizeof(pkt)), 0);
	KUNIT_EXPECT_EQ(test, icp_hfi_write(&t->q, t->ring, TEST_RING_WORDS,
					    pkt, sizeof(pkt)), 0);
	KUNIT_EXPECT_EQ(test, icp_hfi_write(&t->q, t->ring, TEST_RING_WORDS,
					    pkt, sizeof(pkt)), 0);
	KUNIT_EXPECT_EQ(test, icp_hfi_write(&t->q, t->ring, TEST_RING_WORDS,
					    pkt, sizeof(pkt)), -ENOSPC);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(t->q.write_idx), 1);

	/* Thirteen free words take a packet; four free words do not. */
	icp_hfi_test_set_idx(t, 4, 7);
	KUNIT_EXPECT_EQ(test, icp_hfi_write(&t->q, t->ring, TEST_RING_WORDS,
					    pkt, sizeof(pkt)), 0);
	icp_hfi_test_set_idx(t, 7, 3);
	KUNIT_EXPECT_EQ(test, icp_hfi_write(&t->q, t->ring, TEST_RING_WORDS,
					    pkt, sizeof(pkt)), -ENOSPC);
}

static void icp_hfi_test_write_rejects(struct kunit *test)
{
	struct icp_hfi_test_q *t;
	__le32 pkt[4];

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	icp_hfi_test_pkt(pkt, 4, ICP_HFI_CMD_SYS_PING);

	KUNIT_EXPECT_EQ(test, icp_hfi_write(&t->q, t->ring, TEST_RING_WORDS,
					    pkt, 12), -EINVAL);
	KUNIT_EXPECT_EQ(test, icp_hfi_write(&t->q, t->ring, TEST_RING_WORDS,
					    pkt, 4), -EINVAL);
	pkt[0] = cpu_to_le32(14);
	KUNIT_EXPECT_EQ(test, icp_hfi_write(&t->q, t->ring, TEST_RING_WORDS,
					    pkt, 14), -EINVAL);
	icp_hfi_test_pkt(pkt, 4, ICP_HFI_CMD_SYS_PING);
	icp_hfi_test_set_idx(t, TEST_RING_WORDS, 0);
	KUNIT_EXPECT_EQ(test, icp_hfi_write(&t->q, t->ring, TEST_RING_WORDS,
					    pkt, sizeof(pkt)), -EIO);
	icp_hfi_test_set_idx(t, 0, 0x80000000);
	KUNIT_EXPECT_EQ(test, icp_hfi_write(&t->q, t->ring, TEST_RING_WORDS,
					    pkt, sizeof(pkt)), -EIO);
}

static void icp_hfi_test_read_rejects(struct kunit *test)
{
	struct icp_hfi_test_q *t;
	__le32 out[4];

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);

	/* Size word claims more than was published. */
	icp_hfi_test_set_idx(t, 2, 6);
	icp_hfi_test_pkt(t->ring + 2, 4, ICP_HFI_MSG_SYS_PING_ACK);
	t->ring[2] = cpu_to_le32(20);
	KUNIT_EXPECT_EQ(test, icp_hfi_read(&t->q, t->ring, TEST_RING_WORDS,
					   out, 8), -EIO);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(t->q.read_idx), 2);

	/* Zero, one-word and unaligned sizes. */
	t->ring[2] = cpu_to_le32(0);
	KUNIT_EXPECT_EQ(test, icp_hfi_read(&t->q, t->ring, TEST_RING_WORDS,
					   out, 8), -EIO);
	t->ring[2] = cpu_to_le32(4);
	KUNIT_EXPECT_EQ(test, icp_hfi_read(&t->q, t->ring, TEST_RING_WORDS,
					   out, 8), -EIO);
	t->ring[2] = cpu_to_le32(10);
	KUNIT_EXPECT_EQ(test, icp_hfi_read(&t->q, t->ring, TEST_RING_WORDS,
					   out, 8), -EIO);

	/* Valid packet but larger than the destination. */
	t->ring[2] = cpu_to_le32(16);
	KUNIT_EXPECT_EQ(test, icp_hfi_read(&t->q, t->ring, TEST_RING_WORDS,
					   out, 3), -EIO);
	KUNIT_EXPECT_EQ(test, icp_hfi_read(&t->q, t->ring, TEST_RING_WORDS,
					   out, 4), 4);

	/* Indices beyond the host-owned ring size. */
	icp_hfi_test_set_idx(t, 0, TEST_RING_WORDS);
	KUNIT_EXPECT_EQ(test, icp_hfi_read(&t->q, t->ring, TEST_RING_WORDS,
					   out, 4), -EIO);
	icp_hfi_test_set_idx(t, 0xffffffff, 0);
	KUNIT_EXPECT_EQ(test, icp_hfi_read(&t->q, t->ring, TEST_RING_WORDS,
					   out, 4), -EIO);
}

/* A minimal ELF: header, two program headers, then segment data. */
struct icp_hfi_test_elf {
	struct elf32_hdr eh;
	struct elf32_phdr ph[2];
	u8 text[8];
	u8 data[4];
} __packed;

static void icp_hfi_test_elf_init(struct icp_hfi_test_elf *e)
{
	memset(e, 0, sizeof(*e));
	memcpy(e->eh.e_ident, ELFMAG, SELFMAG);
	e->eh.e_ident[EI_CLASS] = ELFCLASS32;
	e->eh.e_ident[EI_DATA] = ELFDATA2LSB;
	e->eh.e_ident[EI_VERSION] = EV_CURRENT;
	e->eh.e_type = ET_EXEC;
	e->eh.e_version = EV_CURRENT;
	e->eh.e_ehsize = sizeof(e->eh);
	e->eh.e_machine = EM_ARM;
	e->eh.e_phoff = offsetof(struct icp_hfi_test_elf, ph);
	e->eh.e_phentsize = sizeof(struct elf32_phdr);
	e->eh.e_phnum = 2;

	e->ph[0].p_type = PT_LOAD;
	e->ph[0].p_flags = PF_R | PF_X;
	e->ph[0].p_offset = offsetof(struct icp_hfi_test_elf, text);
	e->ph[0].p_vaddr = 0;
	e->ph[0].p_filesz = sizeof(e->text);
	e->ph[0].p_memsz = 16;
	memset(e->text, 0xab, sizeof(e->text));

	e->ph[1].p_type = PT_LOAD;
	e->ph[1].p_offset = offsetof(struct icp_hfi_test_elf, data);
	e->ph[1].p_vaddr = 32;
	e->ph[1].p_paddr = 32;
	e->ph[1].p_filesz = sizeof(e->data);
	e->ph[1].p_memsz = sizeof(e->data);
	memset(e->data, 0xcd, sizeof(e->data));
}

static void icp_hfi_test_elf_load(struct kunit *test)
{
	struct icp_hfi_test_elf e;
	u8 dst[40], want[40];

	icp_hfi_test_elf_init(&e);
	memset(dst, 0x55, sizeof(dst));
	memcpy(want, dst, sizeof(want));
	memset(want, 0xab, 8);
	memset(want + 8, 0, 8);
	memset(want + 32, 0xcd, 4);

	KUNIT_EXPECT_EQ(test, icp_a5_load_elf(dst, sizeof(dst), (u8 *)&e,
					      sizeof(e)), 2);
	KUNIT_EXPECT_MEMEQ(test, dst, want, sizeof(dst));

	/* Non-load and empty segments are skipped. */
	e.ph[1].p_type = PT_NOTE;
	KUNIT_EXPECT_EQ(test, icp_a5_load_elf(dst, sizeof(dst), (u8 *)&e,
					      sizeof(e)), 1);
	e.ph[0].p_memsz = 0;
	e.ph[0].p_filesz = 0;
	KUNIT_EXPECT_EQ(test, icp_a5_load_elf(dst, sizeof(dst), (u8 *)&e,
					      sizeof(e)), -EINVAL);
}

static void icp_hfi_test_elf_rejects(struct kunit *test)
{
	struct icp_hfi_test_elf e;
	u8 dst[40], before[40];

#define EXPECT_ELF_REJECT(mutation)					\
	do {								\
		icp_hfi_test_elf_init(&e);				\
		mutation;						\
		memset(dst, 0x55, sizeof(dst));				\
		memcpy(before, dst, sizeof(dst));			\
		KUNIT_EXPECT_EQ(test, icp_a5_load_elf(dst, sizeof(dst),	\
				(u8 *)&e, sizeof(e)), -EINVAL);		\
		KUNIT_EXPECT_MEMEQ(test, dst, before, sizeof(dst));	\
	} while (0)

	EXPECT_ELF_REJECT(e.eh.e_ident[1] = 'X');
	EXPECT_ELF_REJECT(e.eh.e_ident[EI_CLASS] = ELFCLASS64);
	EXPECT_ELF_REJECT(e.eh.e_ident[EI_DATA] = ELFDATA2MSB);
	EXPECT_ELF_REJECT(e.eh.e_machine = EM_AARCH64);
	EXPECT_ELF_REJECT(e.eh.e_ident[EI_VERSION] = EV_NONE);
	EXPECT_ELF_REJECT(e.eh.e_version = EV_NONE);
	EXPECT_ELF_REJECT(e.eh.e_type = ET_DYN);
	EXPECT_ELF_REJECT(e.eh.e_ehsize = 0);
	EXPECT_ELF_REJECT(e.eh.e_entry = 4);
	EXPECT_ELF_REJECT(e.eh.e_phentsize = sizeof(struct elf32_phdr) + 4);
	EXPECT_ELF_REJECT(e.eh.e_phnum = 0);
	EXPECT_ELF_REJECT(e.eh.e_phnum = 0xffff);
	EXPECT_ELF_REJECT(e.eh.e_phoff = 0xfffffff0);
	EXPECT_ELF_REJECT(e.ph[1].p_filesz = 5);
	EXPECT_ELF_REJECT(e.ph[1].p_offset = sizeof(e) - 2);
	EXPECT_ELF_REJECT(e.ph[1].p_offset = 0xfffffffe);
	/* Second segment invalid: first must not have been written. */
	EXPECT_ELF_REJECT(e.ph[1].p_vaddr = 37);
	EXPECT_ELF_REJECT(e.ph[1].p_vaddr = 0xfffffffe);
	EXPECT_ELF_REJECT(e.ph[0].p_memsz = 0xffffffff);
	EXPECT_ELF_REJECT(e.ph[0].p_memsz = 0);
	EXPECT_ELF_REJECT(e.ph[0].p_flags = PF_R);
	EXPECT_ELF_REJECT(e.ph[1].p_paddr = 0);
	/* File bytes are separate, but the second segment overlaps text's BSS. */
	EXPECT_ELF_REJECT(e.ph[1].p_vaddr = 12; e.ph[1].p_paddr = 12);
	EXPECT_ELF_REJECT(e.ph[1].p_vaddr = 0; e.ph[1].p_paddr = 0);
	EXPECT_ELF_REJECT(e.ph[0].p_align = 3);
#undef EXPECT_ELF_REJECT

	/* Truncated header. */
	icp_hfi_test_elf_init(&e);
	KUNIT_EXPECT_EQ(test, icp_a5_load_elf(dst, sizeof(dst), (u8 *)&e,
					      sizeof(e.eh) - 1), -EINVAL);
}

static void icp_hfi_test_invalid_ring_extent(struct kunit *test)
{
	struct icp_hfi_test_q *t;
	__le32 pkt[4], out[4];

	t = kunit_kzalloc(test, sizeof(*t), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, t);
	icp_hfi_test_set_idx(t, 0, 0);
	icp_hfi_test_pkt(pkt, 4, ICP_HFI_CMD_SYS_PING);
	KUNIT_EXPECT_EQ(test, icp_hfi_write(&t->q, t->ring, 0, pkt, sizeof(pkt)), -EINVAL);
	KUNIT_EXPECT_EQ(test, icp_hfi_read(&t->q, t->ring, 0, out, 4), -EINVAL);
	KUNIT_EXPECT_EQ(test, icp_hfi_write(&t->q, t->ring, U32_MAX, pkt, sizeof(pkt)), -EINVAL);
	t->q.q_size = cpu_to_le32(TEST_RING_WORDS + 1);
	KUNIT_EXPECT_EQ(test, icp_hfi_write(&t->q, t->ring, TEST_RING_WORDS,
					    pkt, sizeof(pkt)), -EIO);
	KUNIT_EXPECT_EQ(test, icp_hfi_read(&t->q, t->ring, TEST_RING_WORDS, out, 4), -EIO);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(t->q.write_idx), 0);
	KUNIT_EXPECT_EQ(test, le32_to_cpu(t->q.read_idx), 0);
}

static void icp_hfi_test_elf_bss_and_alignment(struct kunit *test)
{
	struct icp_hfi_test_elf e;
	u8 dst[40];
	u8 unaligned[sizeof(e) + 1];

	icp_hfi_test_elf_init(&e);
	/* A pure BSS segment is valid and zeroed, including its last byte. */
	e.ph[1].p_filesz = 0;
	memset(dst, 0xa5, sizeof(dst));
	memcpy(unaligned + 1, &e, sizeof(e));
	KUNIT_ASSERT_EQ(test, icp_a5_load_elf(dst, sizeof(dst), unaligned + 1,
					      sizeof(e)), 2);
	KUNIT_EXPECT_EQ(test, dst[8], 0);
	KUNIT_EXPECT_EQ(test, dst[15], 0);
	KUNIT_EXPECT_EQ(test, dst[16], 0xa5);
	KUNIT_EXPECT_EQ(test, dst[32], 0);
	KUNIT_EXPECT_EQ(test, dst[35], 0);
	KUNIT_EXPECT_EQ(test, dst[36], 0xa5);
	/* The device is 32-bit even on a host with a larger size_t. */
	e.ph[1].p_vaddr = U32_MAX - 1;
	e.ph[1].p_paddr = U32_MAX - 1;
	e.ph[1].p_memsz = 8;
	KUNIT_EXPECT_EQ(test, icp_a5_load_elf(dst, SIZE_MAX, (u8 *)&e, sizeof(e)), -EINVAL);
}

static void icp_hfi_test_control_reply_matching(struct kunit *test)
{
	__le32 data[14] = { cpu_to_le32(sizeof(data)),
		cpu_to_le32(ICP_HFI_MSG_SYS_INIT_DONE), 0, cpu_to_le32(1),
		cpu_to_le32(ICP_HFI_PROP_SYS_SUPPORTED), cpu_to_le32(ICP_HFI_API_VERSION) };
	struct icp_hfi_ping ping = {
		.size = cpu_to_le32(sizeof(ping)),
		.type = cpu_to_le32(ICP_HFI_MSG_SYS_PING_ACK),
		.user_data = cpu_to_le64(0x1234567800000001ULL),
	};
	struct icp_hfi_msg_pc_prep_done pc = {
		.size = cpu_to_le32(sizeof(pc)),
		.type = cpu_to_le32(ICP_HFI_MSG_SYS_PC_PREP_DONE),
	};
	u64 cookie = 0x1234567800000001ULL;

	KUNIT_EXPECT_EQ(test,
			icp_hfi_match_response(data, sizeof(data),
					       ICP_HFI_MSG_SYS_INIT_DONE,
					       0),
			0);
	data[3] = cpu_to_le32(2);
	KUNIT_EXPECT_EQ(test,
			icp_hfi_match_response(data, sizeof(data),
					       ICP_HFI_MSG_SYS_INIT_DONE,
					       0),
			-EPROTO);
	data[3] = cpu_to_le32(1);
	data[5] = cpu_to_le32(ICP_HFI_API_VERSION + 1);
	KUNIT_EXPECT_EQ(test,
			icp_hfi_match_response(data, sizeof(data),
					       ICP_HFI_MSG_SYS_INIT_DONE,
					       0),
			-EPROTO);
	data[2] = cpu_to_le32(1);
	KUNIT_EXPECT_EQ(test,
			icp_hfi_match_response(data, sizeof(data),
					       ICP_HFI_MSG_SYS_INIT_DONE,
					       0),
			-EREMOTEIO);
	KUNIT_EXPECT_EQ(test,
			icp_hfi_match_response(&ping, sizeof(ping),
					       ICP_HFI_MSG_SYS_PING_ACK,
					       cookie),
			0);
	/* Previous request, previous boot generation, or a foreign cookie. */
	KUNIT_EXPECT_EQ(test,
			icp_hfi_match_response(&ping, sizeof(ping),
					       ICP_HFI_MSG_SYS_PING_ACK,
					       cookie - 1),
			-EAGAIN);
	KUNIT_EXPECT_EQ(test,
			icp_hfi_match_response(&ping, sizeof(ping),
					       ICP_HFI_MSG_SYS_PING_ACK,
					       cookie ^ BIT_ULL(32)),
			-EAGAIN);
	KUNIT_EXPECT_EQ(test,
			icp_hfi_match_response(&ping, sizeof(ping),
					       ICP_HFI_MSG_SYS_INIT_DONE,
					       0),
			-EAGAIN);
	ping.type = cpu_to_le32(0xdeadbeef);
	KUNIT_EXPECT_EQ(test,
			icp_hfi_match_response(&ping, sizeof(ping),
					       ICP_HFI_MSG_SYS_PING_ACK,
					       cookie),
			-EAGAIN);
	ping.type = cpu_to_le32(ICP_HFI_MSG_SYS_PING_ACK);
	ping.size = cpu_to_le32(sizeof(ping) - 1);
	KUNIT_EXPECT_EQ(test,
			icp_hfi_match_response(&ping, sizeof(ping),
					       ICP_HFI_MSG_SYS_PING_ACK,
					       cookie),
			-EPROTO);
	KUNIT_EXPECT_EQ(test,
			icp_hfi_match_response(&pc, sizeof(pc),
					       ICP_HFI_MSG_SYS_PC_PREP_DONE,
					       0),
			0);
	pc.err = cpu_to_le32(U32_MAX);
	KUNIT_EXPECT_EQ(test,
			icp_hfi_match_response(&pc, sizeof(pc),
					       ICP_HFI_MSG_SYS_PC_PREP_DONE,
					       0),
			-EREMOTEIO);
}

static void icp_hfi_test_property_packet(struct kunit *test)
{
	u8 data[32];
	const u32 props[] = { ICP_HFI_PROP_UBWC_CFG, 0x22, 0x33 };

	memset(data, 0xa5, sizeof(data));
	KUNIT_ASSERT_EQ(test, icp_hfi_set_property_pack(data, sizeof(data), props, 3), 24);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(data), 24);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(data + 4), ICP_HFI_CMD_SYS_SET_PROPERTY);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(data + 8), 1);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(data + 12), ICP_HFI_PROP_UBWC_CFG);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(data + 20), 0x33);
	KUNIT_EXPECT_EQ(test, data[24], 0xa5);
	KUNIT_EXPECT_EQ(test, icp_hfi_set_property_pack(data, 23, props, 3), -EINVAL);
	KUNIT_EXPECT_EQ(test,
			icp_hfi_set_property_pack(data, sizeof(data),
						  props,
						  U32_MAX),
			-EINVAL);
	KUNIT_EXPECT_EQ(test, icp_hfi_set_property_pack(data, sizeof(data), props, 0), -EINVAL);
}

static void icp_hfi_test_session_replies(struct kunit *test)
{
	struct icp_hfi_session_result result = { .handle = 99 };
	u8 ack[60] = {};
	unsigned int bytes;
	int ret;

	/* Exact Pixel completion: header32, rc4, result8, gap4, userArg8. */
	put_unaligned_le32(56, ack);
	put_unaligned_le32(ICP_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK, ack + 4);
	put_unaligned_le32(ICP_HFI_OP_IPE_CONFIG_IO, ack + 8);
	put_unaligned_le64(0x123400000001ULL, ack + 12);
	put_unaligned_le64(0x567800000002ULL, ack + 20);
	put_unaligned_le32(123456, ack + 36);
	put_unaligned_le32(U32_MAX, ack + 40);
	put_unaligned_le32(0xa5a5a5a5, ack + 44); /* Alignment gap is not a size. */
	ret = icp_hfi_match_session_response(ack, 56,
		ICP_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK, ICP_HFI_OP_IPE_CONFIG_IO,
		0x123400000001ULL, 0x567800000002ULL, &result);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, result.handle, 0);
	KUNIT_EXPECT_EQ(test, result.scratch_size, 123456);
	KUNIT_EXPECT_EQ(test, result.cdm_size, U32_MAX);
	put_unaligned_le32(0, ack + 36);
	put_unaligned_le32(0, ack + 40);
	ret = icp_hfi_match_session_response(ack, 56,
		ICP_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK, ICP_HFI_OP_IPE_CONFIG_IO,
		0x123400000001ULL, 0x567800000002ULL, &result);
	KUNIT_ASSERT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, result.scratch_size, 0);
	KUNIT_EXPECT_EQ(test, result.cdm_size, 0);

	for (bytes = 0; bytes <= sizeof(ack); bytes += 4) {
		if (bytes == 56)
			continue;
		result.handle = 99;
		put_unaligned_le32(bytes, ack);
		ret = icp_hfi_match_session_response(ack, bytes,
			ICP_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK, ICP_HFI_OP_IPE_CONFIG_IO,
			0x123400000001ULL, 0x567800000002ULL, &result);
		KUNIT_EXPECT_EQ_MSG(test, ret, -EPROTO, "size %u", bytes);
		KUNIT_EXPECT_EQ(test, result.handle, 99);
	}
}

static void icp_hfi_test_session_cookies_and_errors(struct kunit *test)
{
	struct icp_hfi_session_result result = { .handle = 99 };
	u8 ack[56] = {};
	unsigned int offset;
	int ret;

	put_unaligned_le32(sizeof(ack), ack);
	put_unaligned_le32(ICP_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK, ack + 4);
	put_unaligned_le32(ICP_HFI_OP_IPE_CONFIG_IO, ack + 8);
	put_unaligned_le64(1, ack + 12);
	put_unaligned_le64(2, ack + 20);
	for (offset = 4; offset <= 24; offset += 4) {
		ack[offset] ^= 1;
		ret = icp_hfi_match_session_response(ack, sizeof(ack),
			ICP_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK, ICP_HFI_OP_IPE_CONFIG_IO,
			1, 2, &result);
		KUNIT_EXPECT_EQ_MSG(test, ret, -EAGAIN, "offset %u", offset);
		KUNIT_EXPECT_EQ(test, result.handle, 99);
		ack[offset] ^= 1;
	}
	for (offset = 28; offset <= 32; offset += 4) {
		put_unaligned_le32(1, ack + offset);
		ret = icp_hfi_match_session_response(ack, sizeof(ack),
			ICP_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK, ICP_HFI_OP_IPE_CONFIG_IO,
			1, 2, &result);
		KUNIT_EXPECT_EQ(test, ret, -EREMOTEIO);
		KUNIT_EXPECT_EQ(test, result.handle, 99);
		put_unaligned_le32(0, ack + offset);
	}
	put_unaligned_le64(1, ack + 48);
	KUNIT_EXPECT_EQ(test, icp_hfi_match_session_response(ack, sizeof(ack),
		ICP_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK, ICP_HFI_OP_IPE_CONFIG_IO,
		1, 2, &result), -EPROTO);
	KUNIT_EXPECT_EQ(test, result.handle, 99);
}

static void icp_hfi_test_session_create_and_direct_layouts(struct kunit *test)
{
	static const u32 opcodes[] = {
		ICP_HFI_OP_MEM_MAP, ICP_HFI_OP_MEM_UNMAP,
		ICP_HFI_OP_IPE_ABORT, ICP_HFI_OP_IPE_DESTROY,
	};
	struct icp_hfi_create_handle_ack create = {
		.size = cpu_to_le32(32),
		.type = cpu_to_le32(ICP_HFI_MSG_IPEBPS_CREATE_HANDLE_ACK),
		.handle = cpu_to_le32(123),
		.user_data1 = cpu_to_le64(1), .user_data2 = cpu_to_le64(2),
	};
	struct icp_hfi_session_result result;
	u8 ack[48] = {};
	unsigned int i, size;

	KUNIT_ASSERT_EQ(test, icp_hfi_match_session_response(&create, sizeof(create),
		ICP_HFI_MSG_IPEBPS_CREATE_HANDLE_ACK, 0, 1, 2, &result), 0);
	KUNIT_EXPECT_EQ(test, result.handle, 123);
	create.handle = 0;
	KUNIT_EXPECT_EQ(test, icp_hfi_match_session_response(&create, sizeof(create),
		ICP_HFI_MSG_IPEBPS_CREATE_HANDLE_ACK, 0, 1, 2, &result), -EPROTO);
	KUNIT_EXPECT_EQ(test, result.handle, 123);
	for (i = 0; i < ARRAY_SIZE(opcodes); i++) {
		size = i < 2 ? 44 : 48;
		put_unaligned_le32(size, ack);
		put_unaligned_le32(ICP_HFI_MSG_IPEBPS_ASYNC_DIRECT_ACK, ack + 4);
		put_unaligned_le32(opcodes[i], ack + 8);
		put_unaligned_le64(1, ack + 12);
		put_unaligned_le64(2, ack + 20);
		KUNIT_EXPECT_EQ(test, icp_hfi_match_session_response(ack, size,
			ICP_HFI_MSG_IPEBPS_ASYNC_DIRECT_ACK, opcodes[i], 1, 2, &result), 0);
		put_unaligned_le32(size == 44 ? 48 : 44, ack);
		KUNIT_EXPECT_EQ(test, icp_hfi_match_session_response(ack,
			size == 44 ? 48 : 44, ICP_HFI_MSG_IPEBPS_ASYNC_DIRECT_ACK,
			opcodes[i], 1, 2, &result), -EPROTO);
	}
}

#define TEST_MAP_COOKIE1	0x123456789abcdef0ULL
#define TEST_MAP_COOKIE2	0xfedcba9876543210ULL

static void icp_hfi_test_map_packet(u8 *packet, u32 opcode)
{
	memset(packet, 0xa5, 44);
	put_unaligned_le32(44, packet);
	put_unaligned_le32(ICP_HFI_MSG_IPEBPS_ASYNC_DIRECT_ACK, packet + 4);
	put_unaligned_le32(opcode, packet + 8);
	put_unaligned_le64(TEST_MAP_COOKIE1, packet + 12);
	put_unaligned_le64(TEST_MAP_COOKIE2, packet + 20);
	put_unaligned_le32(0, packet + 28);
}

static int icp_hfi_test_direct(const u8 *packet, size_t size, u32 opcode,
			       struct icp_hfi_session_result *result)
{
	return icp_hfi_match_session_response(packet, size,
					      ICP_HFI_MSG_IPEBPS_ASYNC_DIRECT_ACK, opcode,
					      TEST_MAP_COOKIE1, TEST_MAP_COOKIE2, result);
}

static void icp_hfi_test_map_opaque_payload(struct kunit *test)
{
	static const u32 opcodes[] = { ICP_HFI_OP_MEM_MAP, ICP_HFI_OP_MEM_UNMAP };
	static const u32 payloads[][3] = {
		{ 0, 0, 0 },
		{ 0xa5a5a5a5, 0xa5a5a5a5, 0xa5a5a5a5 },
		{ U32_MAX, U32_MAX, U32_MAX },
		/* Synthetic CONFIG_IO prefix reused by the callback allocator. */
		{ 0, 0x30, 0x80000 },
	};
	const struct icp_hfi_session_result empty = {};
	struct icp_hfi_session_result result;
	u8 storage[44 + 7], *packet;
	unsigned int i, j, k, alignment;
	int ret;

	/* The original MAP/UNMAP sender never writes the allocated 12 bytes. */
	for (i = 0; i < ARRAY_SIZE(opcodes); i++)
		for (j = 0; j < ARRAY_SIZE(payloads); j++)
			for (alignment = 0; alignment < 8; alignment++) {
				packet = storage + alignment;
				icp_hfi_test_map_packet(packet, opcodes[i]);
				for (k = 0; k < ARRAY_SIZE(payloads[j]); k++)
					put_unaligned_le32(payloads[j][k], packet + 32 + k * 4);
				memset(&result, 0xa5, sizeof(result));
				ret = icp_hfi_test_direct(packet, 44, opcodes[i], &result);
				KUNIT_ASSERT_EQ(test, ret, 0);
				KUNIT_EXPECT_MEMEQ(test, &result, &empty, sizeof(result));
			}
}

static void icp_hfi_test_map_identity(struct kunit *test)
{
	static const u32 opcodes[] = { ICP_HFI_OP_MEM_MAP, ICP_HFI_OP_MEM_UNMAP };
	struct icp_hfi_session_result before, result;
	u8 packet[44];
	unsigned int i, offset;
	int ret;

	memset(&before, 0x5a, sizeof(before));
	for (i = 0; i < ARRAY_SIZE(opcodes); i++) {
		icp_hfi_test_map_packet(packet, opcodes[i]);
		/* Type, opcode and both halves of each opaque transaction cookie. */
		for (offset = 4; offset <= 24; offset += 4) {
			result = before;
			packet[offset] ^= 1;
			ret = icp_hfi_test_direct(packet, sizeof(packet), opcodes[i], &result);
			KUNIT_EXPECT_EQ_MSG(test, ret, -EAGAIN,
					    "opcode %#x offset %u", opcodes[i], offset);
			KUNIT_EXPECT_MEMEQ(test, &result, &before, sizeof(result));
			packet[offset] ^= 1;
		}
	}
}

static void icp_hfi_test_map_lengths_and_errors(struct kunit *test)
{
	static const u32 opcodes[] = { ICP_HFI_OP_MEM_MAP, ICP_HFI_OP_MEM_UNMAP };
	static const u32 errors[] = { 0, 1, U32_MAX };
	struct icp_hfi_session_result before, result;
	u8 packet[52];
	unsigned int i, j, bytes;
	int expected, ret;

	memset(&before, 0x5a, sizeof(before));
	for (i = 0; i < ARRAY_SIZE(opcodes); i++) {
		icp_hfi_test_map_packet(packet, opcodes[i]);
		for (j = 0; j < ARRAY_SIZE(errors); j++) {
			put_unaligned_le32(errors[j], packet + 28);
			for (bytes = 0; bytes <= sizeof(packet); bytes++) {
				if (bytes == 44 && !errors[j])
					continue;
				expected = bytes == 44 ? -EREMOTEIO : -EPROTO;
				result = before;
				put_unaligned_le32(bytes, packet);
				ret = icp_hfi_test_direct(packet, bytes, opcodes[i], &result);
				KUNIT_EXPECT_EQ_MSG(test, ret, expected,
						    "opcode %#x size %u error %#x",
						    opcodes[i], bytes, errors[j]);
				KUNIT_EXPECT_MEMEQ(test, &result, &before, sizeof(result));
			}
		}
		/* An otherwise valid extent cannot hide a different declared size. */
		put_unaligned_le32(0, packet + 28);
		put_unaligned_le32(48, packet);
		result = before;
		ret = icp_hfi_test_direct(packet, 44, opcodes[i], &result);
		KUNIT_EXPECT_EQ(test, ret, -EPROTO);
		KUNIT_EXPECT_MEMEQ(test, &result, &before, sizeof(result));
	}
}

static void icp_hfi_test_direct_result_payloads(struct kunit *test)
{
	static const u32 opcodes[] = { ICP_HFI_OP_IPE_ABORT, ICP_HFI_OP_IPE_DESTROY };
	struct icp_hfi_session_result before, result;
	u8 packet[48] = {};
	unsigned int i;
	int ret;

	memset(&before, 0x5a, sizeof(before));
	put_unaligned_le32(sizeof(packet), packet);
	put_unaligned_le32(ICP_HFI_MSG_IPEBPS_ASYNC_DIRECT_ACK, packet + 4);
	put_unaligned_le64(TEST_MAP_COOKIE1, packet + 12);
	put_unaligned_le64(TEST_MAP_COOKIE2, packet + 20);
	for (i = 0; i < ARRAY_SIZE(opcodes); i++) {
		put_unaligned_le32(opcodes[i], packet + 8);
		result = before;
		put_unaligned_le32(1, packet + 32);
		ret = icp_hfi_test_direct(packet, sizeof(packet), opcodes[i], &result);
		KUNIT_EXPECT_EQ(test, ret, -EREMOTEIO);
		KUNIT_EXPECT_MEMEQ(test, &result, &before, sizeof(result));
		put_unaligned_le32(0, packet + 32);
		put_unaligned_le64(1, packet + 40);
		ret = icp_hfi_test_direct(packet, sizeof(packet), opcodes[i], &result);
		KUNIT_EXPECT_EQ(test, ret, -EPROTO);
		KUNIT_EXPECT_MEMEQ(test, &result, &before, sizeof(result));
		put_unaligned_le64(0, packet + 40);
	}
}

/* ACK of an idle-session IPE ABORT captured on a Pixel 4a, 2026-12-13. */
static void icp_hfi_test_abort_aborted_status(struct kunit *test)
{
	static const u32 opcodes[] = { ICP_HFI_OP_IPE_ABORT, ICP_HFI_OP_IPE_DESTROY };
	static const struct {
		u32 error, status;
	} cases[] = {
		{ 10, 0xa0006 }, { 10, 0 }, { 0, 0xa0006 }, { 10, 0xa0005 }, { 9, 0xa0006 },
	};
	struct icp_hfi_session_result before, result;
	u8 packet[48] = {};
	unsigned int i, j;
	int ret;

	memset(&before, 0x5a, sizeof(before));
	put_unaligned_le32(sizeof(packet), packet);
	put_unaligned_le32(ICP_HFI_MSG_IPEBPS_ASYNC_DIRECT_ACK, packet + 4);
	put_unaligned_le64(TEST_MAP_COOKIE1, packet + 12);
	put_unaligned_le64(TEST_MAP_COOKIE2, packet + 20);
	/* The firmware leaves its natural padding word uninitialised. */
	put_unaligned_le32(8, packet + 36);
	for (i = 0; i < ARRAY_SIZE(opcodes); i++) {
		put_unaligned_le32(opcodes[i], packet + 8);
		for (j = 0; j < ARRAY_SIZE(cases); j++) {
			put_unaligned_le32(cases[j].error, packet + 28);
			put_unaligned_le32(cases[j].status, packet + 32);
			result = before;
			ret = icp_hfi_test_direct(packet, sizeof(packet), opcodes[i], &result);
			if (!i && !j) {
				KUNIT_EXPECT_EQ(test, ret, 0);
				continue;
			}
			KUNIT_EXPECT_EQ_MSG(test, ret, -EREMOTEIO, "opcode %u error %u status %#x",
					    opcodes[i], cases[j].error, cases[j].status);
			KUNIT_EXPECT_MEMEQ(test, &result, &before, sizeof(result));
		}
	}
}

#define TEST_FRAME_SESSION_COOKIE	0x123456789abcdef0ULL
#define TEST_FRAME_REQUEST_COOKIE	0xfedcba9876543210ULL

/*
 * Field facts from the independently executed Pixel callback, not a packet
 * generated by the parser's own wire structures. The private 182-case report
 * is pinned by docs/camera/ipe-frame-lifecycle-20261111.md in the Pixel project.
 */
static void icp_hfi_test_frame_packet(u8 *packet)
{
	memset(packet, 0, 72);
	put_unaligned_le32(72, packet);
	put_unaligned_le32(0x0102000e, packet + 4);
	put_unaligned_le32(6, packet + 8);
	put_unaligned_le64(TEST_FRAME_SESSION_COOKIE, packet + 12);
	put_unaligned_le64(TEST_FRAME_REQUEST_COOKIE, packet + 20);
	put_unaligned_le32(0x18200000, packet + 36);
	put_unaligned_le32(0x100, packet + 40);
	put_unaligned_le32(0x200, packet + 44);
	put_unaligned_le32(0x300, packet + 48);
	put_unaligned_le32(0x400, packet + 52);
	put_unaligned_le32(0x18300000, packet + 56);
	put_unaligned_le32(0xabadcafe, packet + 60);
}

static void icp_hfi_test_frame_result(struct kunit *test)
{
	struct icp_hfi_frame_result result;
	u8 packet[72 + 7];
	u8 *data;
	unsigned int i;

	/* Ring packets need no native structure or 64-bit cookie alignment. */
	for (i = 0; i < 8; i++) {
		data = packet + i;
		icp_hfi_test_frame_packet(data);
		KUNIT_ASSERT_EQ(test, icp_hfi_match_frame_response(data, 72,
			TEST_FRAME_SESSION_COOKIE, TEST_FRAME_REQUEST_COOKIE, &result), 0);
		KUNIT_EXPECT_EQ(test, result.scratch_address, 0x18200000);
		KUNIT_EXPECT_EQ(test, result.pdi_offset, 0x100);
		KUNIT_EXPECT_EQ(test, result.tfi_offset, 0x200);
		KUNIT_EXPECT_EQ(test, result.tfr_offset, 0x300);
		KUNIT_EXPECT_EQ(test, result.hang_dump_size, 0x400);
		KUNIT_EXPECT_EQ(test, result.hang_dump_address, 0x18300000);
	}
	KUNIT_EXPECT_EQ(test, sizeof(struct icp_hfi_ipe_frame_done), 40);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_ipe_frame_done, scratch_address), 4);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_ipe_frame_done, pdi_offset), 8);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_ipe_frame_done, tfi_offset), 12);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_ipe_frame_done, tfr_offset), 16);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_ipe_frame_done, hang_dump_size), 20);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_ipe_frame_done, hang_dump_address), 24);
	KUNIT_EXPECT_EQ(test, offsetof(struct icp_hfi_ipe_frame_done, user_arg), 32);
}

static void icp_hfi_test_frame_identity(struct kunit *test)
{
	struct icp_hfi_frame_result result, before;
	u8 packet[72];
	unsigned int offset;
	int ret;

	icp_hfi_test_frame_packet(packet);
	memset(&before, 0xa5, sizeof(before));
	/* Includes both halves of both cookies, the packet type and opcode. */
	for (offset = 4; offset <= 24; offset += 4) {
		result = before;
		packet[offset] ^= 1;
		ret = icp_hfi_match_frame_response(packet, sizeof(packet),
			TEST_FRAME_SESSION_COOKIE, TEST_FRAME_REQUEST_COOKIE, &result);
		KUNIT_EXPECT_EQ_MSG(test, ret, -EAGAIN, "offset %u", offset);
		KUNIT_EXPECT_MEMEQ(test, &result, &before, sizeof(result));
		packet[offset] ^= 1;
	}
	/* A late reply to the preceding request cannot complete the current job. */
	KUNIT_EXPECT_EQ(test, icp_hfi_match_frame_response(packet, sizeof(packet),
		TEST_FRAME_SESSION_COOKIE, TEST_FRAME_REQUEST_COOKIE - 1, &result), -EAGAIN);
	put_unaligned_le32(ICP_HFI_MSG_IPEBPS_ASYNC_DIRECT_ACK, packet + 4);
	KUNIT_EXPECT_EQ(test, icp_hfi_match_frame_response(packet, sizeof(packet),
		TEST_FRAME_SESSION_COOKIE, TEST_FRAME_REQUEST_COOKIE, &result), -EAGAIN);
}

static void icp_hfi_test_frame_lengths(struct kunit *test)
{
	struct icp_hfi_frame_result result, before;
	u8 packet[76] = {};
	unsigned int size;
	int ret;

	icp_hfi_test_frame_packet(packet);
	memset(&before, 0xa5, sizeof(before));
	for (size = 0; size <= sizeof(packet); size++) {
		if (size == 72)
			continue;
		result = before;
		put_unaligned_le32(size, packet);
		ret = icp_hfi_match_frame_response(packet, size,
			TEST_FRAME_SESSION_COOKIE, TEST_FRAME_REQUEST_COOKIE, &result);
		KUNIT_EXPECT_EQ_MSG(test, ret, -EPROTO, "size %u", size);
		KUNIT_EXPECT_MEMEQ(test, &result, &before, sizeof(result));
	}
	/* Both a false wire size and a matching header-only error remain invalid. */
	put_unaligned_le32(71, packet);
	KUNIT_EXPECT_EQ(test, icp_hfi_match_frame_response(packet, 72,
		TEST_FRAME_SESSION_COOKIE, TEST_FRAME_REQUEST_COOKIE, &result), -EPROTO);
	put_unaligned_le32(32, packet);
	put_unaligned_le32(1, packet + 28);
	KUNIT_EXPECT_EQ(test, icp_hfi_match_frame_response(packet, 32,
		TEST_FRAME_SESSION_COOKIE, TEST_FRAME_REQUEST_COOKIE, &result), -EPROTO);
	if (sizeof(size_t) > sizeof(u32))
		KUNIT_EXPECT_EQ(test, icp_hfi_match_frame_response(packet,
			(size_t)U32_MAX + 1, TEST_FRAME_SESSION_COOKIE,
			TEST_FRAME_REQUEST_COOKIE, &result), -EPROTO);
}

static void icp_hfi_test_frame_callback_errors(struct kunit *test)
{
	/* Exact original ReleaseCallbackData translation for all tested statuses. */
	static const struct {
		u32 status;
		u32 error;
	} cases[] = {
		{ 0, 0 }, { 1, 1 }, { 0xa0000, 1 }, { 0xa0001, 4 },
		{ 0xa0002, 2 }, { 0xa0003, 7 }, { 0xa0004, 7 },
		{ 0xa0005, 0 }, { 0xa0006, 10 }, { 0xa0007, 9 },
		{ 0xa0008, 12 }, { 0xa0009, 11 }, { U32_MAX, 1 },
	};
	struct icp_hfi_frame_result result, before;
	u8 packet[72];
	unsigned int i;
	int ret;

	icp_hfi_test_frame_packet(packet);
	memset(&before, 0xa5, sizeof(before));
	for (i = 0; i < ARRAY_SIZE(cases); i++) {
		result = before;
		put_unaligned_le32(cases[i].error, packet + 28);
		put_unaligned_le32(cases[i].status, packet + 32);
		ret = icp_hfi_match_frame_response(packet, sizeof(packet),
			TEST_FRAME_SESSION_COOKIE, TEST_FRAME_REQUEST_COOKIE, &result);
		KUNIT_EXPECT_EQ_MSG(test, ret, cases[i].status ? -EREMOTEIO : 0,
				    "firmware status %#x", cases[i].status);
		if (ret)
			KUNIT_EXPECT_MEMEQ(test, &result, &before, sizeof(result));
	}
	/* Check the header independently, including its full unsigned range. */
	put_unaligned_le32(U32_MAX, packet + 28);
	put_unaligned_le32(0, packet + 32);
	result = before;
	KUNIT_EXPECT_EQ(test, icp_hfi_match_frame_response(packet, sizeof(packet),
		TEST_FRAME_SESSION_COOKIE, TEST_FRAME_REQUEST_COOKIE, &result), -EREMOTEIO);
	KUNIT_EXPECT_MEMEQ(test, &result, &before, sizeof(result));
}

static void icp_hfi_test_frame_payload_and_arguments(struct kunit *test)
{
	struct icp_hfi_frame_result result, before;
	u8 packet[72];
	unsigned int offset;

	icp_hfi_test_frame_packet(packet);
	memset(&before, 0xa5, sizeof(before));
	result = before;
	put_unaligned_le64(1, packet + 64);
	KUNIT_EXPECT_EQ(test, icp_hfi_match_frame_response(packet, sizeof(packet),
		TEST_FRAME_SESSION_COOKIE, TEST_FRAME_REQUEST_COOKIE, &result), -EPROTO);
	KUNIT_EXPECT_MEMEQ(test, &result, &before, sizeof(result));
	put_unaligned_le64(0, packet + 64);
	KUNIT_EXPECT_EQ(test, icp_hfi_match_frame_response(packet, sizeof(packet),
		0, TEST_FRAME_REQUEST_COOKIE, &result), -EINVAL);
	KUNIT_EXPECT_EQ(test, icp_hfi_match_frame_response(packet, sizeof(packet),
		TEST_FRAME_SESSION_COOKIE, 0, &result), -EINVAL);
	KUNIT_EXPECT_EQ(test, icp_hfi_match_frame_response(NULL, sizeof(packet),
		TEST_FRAME_SESSION_COOKIE, TEST_FRAME_REQUEST_COOKIE, &result), -EINVAL);
	KUNIT_EXPECT_EQ(test, icp_hfi_match_frame_response(packet, sizeof(packet),
		TEST_FRAME_SESSION_COOKIE, TEST_FRAME_REQUEST_COOKIE, NULL), -EINVAL);
	KUNIT_EXPECT_MEMEQ(test, &result, &before, sizeof(result));

	/* Decoding never dereferences or blesses returned device ranges. */
	for (offset = 36; offset <= 56; offset += 4)
		put_unaligned_le32(U32_MAX, packet + offset);
	KUNIT_ASSERT_EQ(test, icp_hfi_match_frame_response(packet, sizeof(packet),
		TEST_FRAME_SESSION_COOKIE, TEST_FRAME_REQUEST_COOKIE, &result), 0);
	KUNIT_EXPECT_EQ(test, result.scratch_address, U32_MAX);
	KUNIT_EXPECT_EQ(test, result.pdi_offset, U32_MAX);
	KUNIT_EXPECT_EQ(test, result.tfi_offset, U32_MAX);
	KUNIT_EXPECT_EQ(test, result.tfr_offset, U32_MAX);
	KUNIT_EXPECT_EQ(test, result.hang_dump_size, U32_MAX);
	KUNIT_EXPECT_EQ(test, result.hang_dump_address, U32_MAX);
}

static struct kunit_case icp_hfi_test_cases[] = {
	KUNIT_CASE(icp_hfi_test_layout),
	KUNIT_CASE(icp_hfi_test_qtbl),
	KUNIT_CASE(icp_hfi_test_roundtrip_wrap),
	KUNIT_CASE(icp_hfi_test_drain_in_order),
	KUNIT_CASE(icp_hfi_test_full),
	KUNIT_CASE(icp_hfi_test_write_rejects),
	KUNIT_CASE(icp_hfi_test_read_rejects),
	KUNIT_CASE(icp_hfi_test_invalid_ring_extent),
	KUNIT_CASE(icp_hfi_test_elf_load),
	KUNIT_CASE(icp_hfi_test_elf_rejects),
	KUNIT_CASE(icp_hfi_test_elf_bss_and_alignment),
	KUNIT_CASE(icp_hfi_test_async_pack),
	KUNIT_CASE(icp_hfi_test_control_reply_matching),
	KUNIT_CASE(icp_hfi_test_property_packet),
	KUNIT_CASE(icp_hfi_test_session_replies),
	KUNIT_CASE(icp_hfi_test_session_cookies_and_errors),
	KUNIT_CASE(icp_hfi_test_session_create_and_direct_layouts),
	KUNIT_CASE(icp_hfi_test_map_opaque_payload),
	KUNIT_CASE(icp_hfi_test_map_identity),
	KUNIT_CASE(icp_hfi_test_map_lengths_and_errors),
	KUNIT_CASE(icp_hfi_test_direct_result_payloads),
	KUNIT_CASE(icp_hfi_test_abort_aborted_status),
	KUNIT_CASE(icp_hfi_test_frame_result),
	KUNIT_CASE(icp_hfi_test_frame_identity),
	KUNIT_CASE(icp_hfi_test_frame_lengths),
	KUNIT_CASE(icp_hfi_test_frame_callback_errors),
	KUNIT_CASE(icp_hfi_test_frame_payload_and_arguments),
	{}
};

static struct kunit_suite icp_hfi_test_suite = {
	.name = "qcom-icp-hfi",
	.test_cases = icp_hfi_test_cases,
};

kunit_test_suite(icp_hfi_test_suite);

