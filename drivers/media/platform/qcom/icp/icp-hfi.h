/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Titan 170 ICP (A5) host firmware interface.
 *
 * Layouts verified against the Pixel 4a CAMERA_ICP.elf (c1ebae1b18dd),
 * using the Pixel project's icp-inspect.py. Packet identifiers follow the
 * downstream hfi_sys_defs.h. All words are little endian.
 */
#ifndef QCOM_ICP_HFI_H
#define QCOM_ICP_HFI_H

#include <linux/build_bug.h>
#include <linux/stddef.h>
#include <linux/types.h>

/* Packet types. */
#define ICP_HFI_CMD_SYS_INIT		0x00010001
#define ICP_HFI_CMD_SYS_PC_PREP		0x00010002
#define ICP_HFI_CMD_SYS_PING		0x00010005
#define ICP_HFI_CMD_SYS_SET_PROPERTY	0x00010003
#define ICP_HFI_MSG_SYS_INIT_DONE	0x00020001
#define ICP_HFI_MSG_SYS_PC_PREP_DONE	0x00020002
#define ICP_HFI_MSG_SYS_DEBUG		0x00020003
#define ICP_HFI_MSG_SYS_PING_ACK	0x00020006
#define ICP_HFI_MSG_EVENT_NOTIFY	0x00020008
#define ICP_HFI_CMD_IPEBPS_CREATE_HANDLE	0x01010008
#define ICP_HFI_CMD_IPEBPS_ASYNC_DIRECT		0x0101000a
#define ICP_HFI_CMD_IPEBPS_ASYNC_INDIRECT	0x0101000e
#define ICP_HFI_MSG_IPEBPS_CREATE_HANDLE_ACK	0x01020008
#define ICP_HFI_MSG_IPEBPS_ASYNC_DIRECT_ACK	0x0102000a
#define ICP_HFI_MSG_IPEBPS_ASYNC_INDIRECT_ACK	0x0102000e

/* Firmware handle types, internal to the transport. */
#define ICP_HFI_HANDLE_BPS		1
#define ICP_HFI_HANDLE_IPE_RT		2
#define ICP_HFI_HANDLE_IPE_NON_RT	3

/* SET_PROPERTY identifiers from downstream hfi_sys_defs.h. */
#define ICP_HFI_PROP_SYS_SUPPORTED	0x4
#define ICP_HFI_API_VERSION		0x01000034
#define ICP_HFI_PROP_DEBUG_CFG		0x1
#define ICP_HFI_DEBUG_QUEUE		0x1	/* log to the debug queue */
#define ICP_HFI_PROP_UBWC_CFG		0x2
#define ICP_HFI_PROP_IPE_BPS_PC		0x5
/* IPE_BPS_PC core mask, vendor ICP_PWR_CLP_*. */
#define ICP_HFI_PC_BPS			0x00000001
#define ICP_HFI_PC_IPE0			0x00010000
#define ICP_HFI_PC_IPE1			0x00020000
#define ICP_HFI_PROP_FW_DUMP_CFG	0x8
#define ICP_HFI_FW_DUMP_DISABLED	0x0
#define ICP_HFI_FW_DUMP_ON_FAILURE	0x1

/* Async opcodes. */
#define ICP_HFI_OP_BPS_CONFIG_IO	1
#define ICP_HFI_OP_BPS_FRAME_PROCESS	2
#define ICP_HFI_OP_BPS_ABORT		3
#define ICP_HFI_OP_BPS_DESTROY		4
#define ICP_HFI_OP_IPE_CONFIG_IO	5
#define ICP_HFI_OP_IPE_FRAME_PROCESS	6
#define ICP_HFI_OP_IPE_ABORT		7
#define ICP_HFI_OP_IPE_DESTROY		8
/*
 * A successful IPE ABORT completes with callback status 0xa0006, which the
 * Pixel ReleaseCallbackData translates to header error 10 (CAMERAICP_EABORTED).
 */
#define ICP_HFI_ERR_ABORTED		10
#define ICP_HFI_STATUS_ABORTED		0x000a0006
/*
 * Map regions into the A5's own MMU (ASYNC_DIRECT). Payload: u64 user
 * data, u32 count, then count x {u32 start, u32 len}; start 4 KiB aligned.
 */
#define ICP_HFI_OP_MEM_MAP		0xe
#define ICP_HFI_OP_MEM_UNMAP		0xf

/* Queues: command (host to A5), message and debug (A5 to host). */
#define ICP_HFI_Q_CMD			0
#define ICP_HFI_Q_MSG			1
#define ICP_HFI_Q_DBG			2
#define ICP_HFI_NUM_Q			3
/* The firmware queue table reserves four headers but uses three. */
#define ICP_HFI_QTBL_SLOTS		4

struct icp_hfi_qtbl_hdr {
	__le32 version;
	__le32 size;
	__le32 qhdr0_offset;
	__le32 qhdr_size;
	__le32 num_q;
	__le32 num_active_q;
} __packed;

/* Each field sits in its own 64-byte slot; q_size and indices are words. */
struct icp_hfi_qhdr {
	__le32 rsvd0[15];
	__le32 status;
	__le32 rsvd1[15];
	__le32 start_addr;
	__le32 rsvd2[15];
	__le32 type;
	__le32 rsvd3[15];
	__le32 q_size;
	__le32 rsvd4[15];
	__le32 pkt_size;
	__le32 rsvd5[15];
	__le32 pkt_drop_cnt;
	__le32 rsvd6[15];
	__le32 rx_wm;
	__le32 rsvd7[15];
	__le32 tx_wm;
	__le32 rsvd8[15];
	__le32 rx_req;
	__le32 rsvd9[15];
	__le32 tx_req;
	__le32 rsvd10[15];
	__le32 rx_irq_status;
	__le32 rsvd11[15];
	__le32 tx_irq_status;
	__le32 rsvd12[15];
	__le32 read_idx;
	__le32 rsvd13[15];
	__le32 write_idx;
	__le32 rsvd14[15];
} __packed;

struct icp_hfi_qtbl {
	struct icp_hfi_qtbl_hdr hdr;
	struct icp_hfi_qhdr q[ICP_HFI_QTBL_SLOTS];
} __packed;

struct icp_hfi_pkt_hdr {
	__le32 size;
	__le32 type;
} __packed;

/* SYS_PING and its ACK; the cookie is opaque to the firmware. */
struct icp_hfi_ping {
	__le32 size;
	__le32 type;
	__le64 user_data;
} __packed;

/* Fixed part of SYS_INIT_DONE; property words follow. */
struct icp_hfi_msg_init_done {
	__le32 size;
	__le32 type;
	__le32 err;
	__le32 num_prop;
} __packed;

struct icp_hfi_msg_pc_prep_done {
	__le32 size;
	__le32 type;
	__le32 err;
} __packed;

/* Fixed part of SYS_DEBUG; message bytes follow. */
struct icp_hfi_msg_debug {
	__le32 size;
	__le32 type;
	__le32 msg_type;
	__le32 msg_size;
	__le32 timestamp_hi;
	__le32 timestamp_lo;
} __packed;

struct icp_hfi_create_handle {
	__le32 size;
	__le32 type;
	__le32 handle_type;
	__le64 user_data1;
	__le64 user_data2;
} __packed;

struct icp_hfi_create_handle_ack {
	__le32 size;
	__le32 type;
	__le32 err;
	__le32 handle;
	__le64 user_data1;
	__le64 user_data2;
} __packed;

/* Fixed part of an IPE/BPS async command; handles, then payload, follow. */
struct icp_hfi_async {
	__le32 size;
	__le32 type;
	__le32 opcode;
	__le64 user_data1;
	__le64 user_data2;
	__le32 num_handles;
} __packed;

/* Fixed part of its ACK; the result payload follows. */
struct icp_hfi_async_ack {
	__le32 size;
	__le32 type;
	__le32 opcode;
	__le64 user_data1;
	__le64 user_data2;
	__le32 err;
} __packed;

/* Pixel firmware's naturally aligned IpeConfigIoDone command payload. */
struct icp_hfi_ipe_config_done {
	__le32 status;
	__le32 scratch_size;
	__le32 cdm_size;
	__le32 padding;
	__le64 user_arg;
} __packed;

/* Pixel's IpeFrameProcessDone payload; padding reflects natural u64 alignment. */
struct icp_hfi_ipe_frame_done {
	__le32 status;
	__le32 scratch_address;
	__le32 pdi_offset;
	__le32 tfi_offset;
	__le32 tfr_offset;
	__le32 hang_dump_size;
	__le32 hang_dump_address;
	__le32 padding;
	__le64 user_arg;
} __packed;

/* Abort/destroy use natural u64 alignment. */
struct icp_hfi_ipe_done {
	__le32 status;
	__le32 padding;
	__le64 user_arg;
} __packed;

struct icp_hfi_mem_map {
	__le64 user_arg;
	__le32 count;
	__le32 start;
	__le32 length;
} __packed;

/* The firmware takes any number of start and length pairs in one command. */
#define ICP_HFI_MEM_MAP_WORDS(count)	(3 + 2 * (count))

struct icp_hfi_mem_map_done {
	/* MAP/UNMAP emit these allocated bytes without initializing them. */
	__le32 unused[3];
} __packed;

struct icp_hfi_session_result {
	u32 handle;
	u32 scratch_size;
	u32 cdm_size;
};

/*
 * Decoded device values only, not validated DMA ranges or CPU pointers.
 * The job owner must check them against its still-mapped owned buffers before
 * use. A matched ACK does not prove that an engine has stopped after a fault.
 */
struct icp_hfi_frame_result {
	u32 scratch_address;
	u32 pdi_offset;
	u32 tfi_offset;
	u32 tfr_offset;
	u32 hang_dump_address;
	u32 hang_dump_size;
};

static_assert(sizeof(struct icp_hfi_qtbl_hdr) == 24);
static_assert(sizeof(struct icp_hfi_qhdr) == 956);
static_assert(offsetof(struct icp_hfi_qhdr, status) == 60);
static_assert(offsetof(struct icp_hfi_qhdr, start_addr) == 124);
static_assert(offsetof(struct icp_hfi_qhdr, type) == 188);
static_assert(offsetof(struct icp_hfi_qhdr, q_size) == 252);
static_assert(offsetof(struct icp_hfi_qhdr, pkt_size) == 316);
static_assert(offsetof(struct icp_hfi_qhdr, pkt_drop_cnt) == 380);
static_assert(offsetof(struct icp_hfi_qhdr, rx_wm) == 444);
static_assert(offsetof(struct icp_hfi_qhdr, tx_wm) == 508);
static_assert(offsetof(struct icp_hfi_qhdr, rx_req) == 572);
static_assert(offsetof(struct icp_hfi_qhdr, tx_req) == 636);
static_assert(offsetof(struct icp_hfi_qhdr, rx_irq_status) == 700);
static_assert(offsetof(struct icp_hfi_qhdr, tx_irq_status) == 764);
static_assert(offsetof(struct icp_hfi_qhdr, read_idx) == 828);
static_assert(offsetof(struct icp_hfi_qhdr, write_idx) == 892);
static_assert(sizeof(struct icp_hfi_qtbl) == 3848);
static_assert(sizeof(struct icp_hfi_ping) == 16);
static_assert(offsetof(struct icp_hfi_ping, user_data) == 8);
static_assert(sizeof(struct icp_hfi_msg_init_done) == 16);
static_assert(offsetof(struct icp_hfi_msg_init_done, num_prop) == 12);
static_assert(sizeof(struct icp_hfi_msg_pc_prep_done) == 12);
static_assert(sizeof(struct icp_hfi_msg_debug) == 24);
static_assert(sizeof(struct icp_hfi_create_handle) == 28);
static_assert(offsetof(struct icp_hfi_create_handle, user_data1) == 12);
static_assert(offsetof(struct icp_hfi_create_handle, user_data2) == 20);
static_assert(sizeof(struct icp_hfi_create_handle_ack) == 32);
static_assert(offsetof(struct icp_hfi_create_handle_ack, handle) == 12);
static_assert(offsetof(struct icp_hfi_create_handle_ack, user_data1) == 16);
static_assert(offsetof(struct icp_hfi_create_handle_ack, user_data2) == 24);
static_assert(sizeof(struct icp_hfi_async) == 28 + 4);
static_assert(offsetof(struct icp_hfi_async, user_data1) == 12);
static_assert(offsetof(struct icp_hfi_async, user_data2) == 20);
static_assert(offsetof(struct icp_hfi_async, num_handles) == 28);
static_assert(sizeof(struct icp_hfi_async_ack) == 32);
static_assert(offsetof(struct icp_hfi_async_ack, err) == 28);
static_assert(sizeof(struct icp_hfi_ipe_config_done) == 24);
static_assert(offsetof(struct icp_hfi_ipe_config_done, user_arg) == 16);
static_assert(sizeof(struct icp_hfi_ipe_frame_done) == 40);
static_assert(offsetof(struct icp_hfi_ipe_frame_done, scratch_address) == 4);
static_assert(offsetof(struct icp_hfi_ipe_frame_done, pdi_offset) == 8);
static_assert(offsetof(struct icp_hfi_ipe_frame_done, tfi_offset) == 12);
static_assert(offsetof(struct icp_hfi_ipe_frame_done, tfr_offset) == 16);
static_assert(offsetof(struct icp_hfi_ipe_frame_done, hang_dump_size) == 20);
static_assert(offsetof(struct icp_hfi_ipe_frame_done, hang_dump_address) == 24);
static_assert(offsetof(struct icp_hfi_ipe_frame_done, user_arg) == 32);
static_assert(sizeof(struct icp_hfi_ipe_done) == 16);
static_assert(sizeof(struct icp_hfi_mem_map) == 20);
static_assert(sizeof(struct icp_hfi_mem_map_done) == 12);

void icp_hfi_qtbl_init(struct icp_hfi_qtbl *t,
		       const u32 start[ICP_HFI_NUM_Q],
		       const u32 words[ICP_HFI_NUM_Q]);
int icp_hfi_write(struct icp_hfi_qhdr *q, __le32 *ring, u32 ring_words,
		  const void *pkt, u32 bytes);
int icp_hfi_read(struct icp_hfi_qhdr *q, const __le32 *ring, u32 ring_words,
		 __le32 *out, u32 out_words);
int icp_a5_load_elf(void *dst, size_t dst_size, const u8 *elf, size_t size);
int icp_hfi_async_pack(void *buf, size_t cap, u32 type, u32 opcode,
		       u64 user_data1, u64 user_data2, u32 handle,
		       const void *payload, u32 payload_len);
int icp_hfi_match_response(const void *buf, size_t size, u32 expected_type,
			   u64 expected_cookie);
int icp_hfi_set_property_pack(void *buf, size_t cap, const u32 *props,
			      u32 count);
int icp_hfi_match_session_response(const void *buf, size_t size, u32 type,
				   u32 opcode, u64 cookie1, u64 cookie2,
				   struct icp_hfi_session_result *result);
/* Leaves result untouched unless the complete frame reply is successful. */
int icp_hfi_match_frame_response(const void *buf, size_t size, u64 session_cookie,
				 u64 request_cookie, struct icp_hfi_frame_result *result);

#endif
