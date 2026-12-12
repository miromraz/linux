/* SPDX-License-Identifier: GPL-2.0 */
/* Titan 170 receiver observations; no status is cleared by this trace. */
#ifndef _CAMSS_CSID_GEN2_SNAPSHOT_H
#define _CAMSS_CSID_GEN2_SNAPSHOT_H

#include <linux/types.h>

struct csid_gen2_rx_snapshot {
	u8 csid;
	bool enable;
	u8 rdi_mask;
	u32 ports;
	u32 rx_status;
	u32 rx_cfg0;
	u32 rx_cfg1;
	u32 lane_misr[4];
	u32 packets;
	u32 ecc;
	u32 crc;
	u32 rdi_cfg0[3];
	u32 rdi_misr[12];
	u32 rdi_format[9];
	u32 rdi_bytes[6];
};

enum csid_gen2_pkt_event {
	CSID_PKT_START,
	CSID_PKT_IRQ,
	CSID_PKT_STOP,
};

struct csid_gen2_pkt {
	u64 timestamp_ns;
	u8 csid;
	u8 event;
	u8 port;
	u32 rx_status;
	u32 short_pkt;
	u32 short_ecc;
	u32 long_hdr;
	u32 long_ecc;
	u32 long_ftr;
	u32 packets;
	u32 ecc;
	u32 crc;
	u32 measure;
};

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_SM7150_IRQ_DIAG)
enum csid_gen2_irq_reason {
	CSID_IRQ_DIAG_START,
	CSID_IRQ_DIAG_IRQ,
	CSID_IRQ_DIAG_STOP,
	CSID_IRQ_DIAG_BUDGET,
};

struct csid_gen2_irq_snapshot {
	u64 timestamp_ns;
	u32 generation;
	u32 sof;
	u32 irqs;
	u8 csid;
	u8 reason;
	bool exhausted;
	u32 top;
	u32 rx;
	u32 rdi;
	u32 top_mask;
	u32 rx_mask;
	u32 rdi_mask;
	u32 packets;
	u32 ecc;
	u32 crc;
	u32 cfg0;
	u32 cfg1;
	u32 timestamps[8];
};
#endif

#endif

#undef TRACE_SYSTEM
#define TRACE_SYSTEM camss_csid

#if !defined(_CAMSS_CSID_GEN2_TRACE_H) || defined(TRACE_HEADER_MULTI_READ)
#define _CAMSS_CSID_GEN2_TRACE_H

#include <linux/tracepoint.h>

/*
 * Sequential, unlatched reads after enable configuration or before disable
 * writes. Only entries selected by rdi_mask are valid in the RDI arrays;
 * port 3 feeds IPP and has no RDI entry. Each RDI's values are consecutive.
 * Counters may be disabled, wrap or have different reset semantics. Zero CRC
 * alone does not establish that the wire is error free.
 */
TRACE_EVENT(camss_csid_rx_snapshot,
	TP_PROTO(const struct csid_gen2_rx_snapshot *s),
	TP_ARGS(s),
	TP_STRUCT__entry(
		__field(u8, csid)
		__field(bool, enable)
		__field(u8, rdi_mask)
		__field(u32, ports)
		__field(u32, rx_status)
		__field(u32, rx_cfg0)
		__field(u32, rx_cfg1)
		__array(u32, lane_misr, 4)
		__field(u32, packets)
		__field(u32, ecc)
		__field(u32, crc)
		__array(u32, rdi_cfg0, 3)
		__array(u32, rdi_misr, 12)
		__array(u32, rdi_format, 9)
		__array(u32, rdi_bytes, 6)
	),
	TP_fast_assign(
		__entry->csid = s->csid;
		__entry->enable = s->enable;
		__entry->rdi_mask = s->rdi_mask;
		__entry->ports = s->ports;
		__entry->rx_status = s->rx_status;
		__entry->rx_cfg0 = s->rx_cfg0;
		__entry->rx_cfg1 = s->rx_cfg1;
		memcpy(__entry->lane_misr, s->lane_misr, sizeof(s->lane_misr));
		__entry->packets = s->packets;
		__entry->ecc = s->ecc;
		__entry->crc = s->crc;
		memcpy(__entry->rdi_cfg0, s->rdi_cfg0, sizeof(s->rdi_cfg0));
		memcpy(__entry->rdi_misr, s->rdi_misr, sizeof(s->rdi_misr));
		memcpy(__entry->rdi_format, s->rdi_format, sizeof(s->rdi_format));
		memcpy(__entry->rdi_bytes, s->rdi_bytes, sizeof(s->rdi_bytes));
	),
	TP_printk("csid%u enable=%u ports=0x%x rdi_mask=0x%x rx_status=0x%08x "
		  "rx_cfg0=0x%08x rx_cfg1=0x%08x lane_misr=%s packets=%u ecc=0x%08x "
		  "crc=%u rdi_cfg0=%s rdi_misr=%s rdi_format=%s rdi_bytes=%s",
		  __entry->csid, __entry->enable, __entry->ports, __entry->rdi_mask,
		  __entry->rx_status, __entry->rx_cfg0, __entry->rx_cfg1,
		  __print_array(__entry->lane_misr, 4, sizeof(u32)),
		  __entry->packets, __entry->ecc, __entry->crc,
		  __print_array(__entry->rdi_cfg0, 3, sizeof(u32)),
		  __print_array(__entry->rdi_misr, 12, sizeof(u32)),
		  __print_array(__entry->rdi_format, 9, sizeof(u32)),
		  __print_array(__entry->rdi_bytes, 6, sizeof(u32)))
);

/*
 * event: 0 stream start, 1 IRQ, 2 stream stop. rx is the CSI-2 RX IRQ status
 * (sampled before clear for an IRQ). short is the captured short packet
 * (VC [31:22], DT [20:16], data [15:0]: the frame number of a Frame Start or
 * End), valid if rx bit 9 is set. long/ftr are the captured long packet
 * header (VC [31:22], DT [21:16], word count [15:0]) and its CRC (computed
 * [31:16], received [15:0]), valid if rx bit 8 is set; secc/lecc are the
 * captured ECC words. The capture holds the first matching packet after
 * it was armed; each short packet interrupt re-arms it. packets, ecc and crc
 * are the RX packet, ECC statistics and CRC error counters; measure is the
 * RDI format measure (lines [31:16], width [15:0]) of the traced port. All
 * reads are sequential and unlatched.
 */
TRACE_EVENT(camss_csid_pkt,
	TP_PROTO(const struct csid_gen2_pkt *p),
	TP_ARGS(p),
	TP_STRUCT__entry(
		__field(u64, ts)
		__field(u8, csid)
		__field(u8, event)
		__field(u8, port)
		__field(u32, rx)
		__field(u32, short_pkt)
		__field(u32, short_ecc)
		__field(u32, long_hdr)
		__field(u32, long_ecc)
		__field(u32, long_ftr)
		__field(u32, packets)
		__field(u32, ecc)
		__field(u32, crc)
		__field(u32, measure)
	),
	TP_fast_assign(
		__entry->ts = p->timestamp_ns;
		__entry->csid = p->csid;
		__entry->event = p->event;
		__entry->port = p->port;
		__entry->rx = p->rx_status;
		__entry->short_pkt = p->short_pkt;
		__entry->short_ecc = p->short_ecc;
		__entry->long_hdr = p->long_hdr;
		__entry->long_ecc = p->long_ecc;
		__entry->long_ftr = p->long_ftr;
		__entry->packets = p->packets;
		__entry->ecc = p->ecc;
		__entry->crc = p->crc;
		__entry->measure = p->measure;
	),
	TP_printk("csid=%u event=%u port=%u ts=%llu rx=0x%08x short=0x%08x secc=0x%08x long=0x%08x lecc=0x%08x ftr=0x%08x packets=%u ecc=0x%08x crc=%u measure=0x%08x",
		  __entry->csid, __entry->event, __entry->port, __entry->ts,
		  __entry->rx, __entry->short_pkt, __entry->short_ecc,
		  __entry->long_hdr, __entry->long_ecc, __entry->long_ftr,
		  __entry->packets, __entry->ecc, __entry->crc,
		  __entry->measure)
);

#if IS_ENABLED(CONFIG_VIDEO_QCOM_CAMSS_SM7150_IRQ_DIAG)
/*
 * reason: 0 start, 1 IRQ, 2 stop, 3 exhausted budget. Status is sampled
 * before clear; sof counts observed INPUT_SOF bits, not delivered buffers.
 * Raw RDI0 timestamp words: current SOF lo/hi, previous SOF lo/hi, current
 * EOF lo/hi, previous EOF lo/hi. Reads are unlatched and may cross updates.
 * No conversion, packet VC/DT attribution or CRC timestamp is implied.
 */
TRACE_EVENT(camss_csid_irq,
	TP_PROTO(const struct csid_gen2_irq_snapshot *s),
	TP_ARGS(s),
	TP_STRUCT__entry(
		__field(u64, timestamp_ns)
		__field(u32, generation)
		__field(u32, sof)
		__field(u32, irqs)
		__field(u8, csid)
		__field(u8, reason)
		__field(bool, exhausted)
		__field(u32, top)
		__field(u32, rx)
		__field(u32, rdi)
		__field(u32, top_mask)
		__field(u32, rx_mask)
		__field(u32, rdi_mask)
		__field(u32, packets)
		__field(u32, ecc)
		__field(u32, crc)
		__field(u32, cfg0)
		__field(u32, cfg1)
		__array(u32, timestamps, 8)
	),
	TP_fast_assign(
		__entry->timestamp_ns = s->timestamp_ns;
		__entry->generation = s->generation;
		__entry->sof = s->sof;
		__entry->irqs = s->irqs;
		__entry->csid = s->csid;
		__entry->reason = s->reason;
		__entry->exhausted = s->exhausted;
		__entry->top = s->top;
		__entry->rx = s->rx;
		__entry->rdi = s->rdi;
		__entry->top_mask = s->top_mask;
		__entry->rx_mask = s->rx_mask;
		__entry->rdi_mask = s->rdi_mask;
		__entry->packets = s->packets;
		__entry->ecc = s->ecc;
		__entry->crc = s->crc;
		__entry->cfg0 = s->cfg0;
		__entry->cfg1 = s->cfg1;
		memcpy(__entry->timestamps, s->timestamps, sizeof(s->timestamps));
	),
	TP_printk("csid%u gen=%u reason=%u ns=%llu sof=%u irqs=%u exhausted=%u "
		  "top=0x%08x rx=0x%08x rdi=0x%08x masks=0x%x,0x%x,0x%x "
		  "packets=%u ecc=0x%x crc=%u cfg=0x%x,0x%x timestamps=%s",
		  __entry->csid, __entry->generation, __entry->reason,
		  __entry->timestamp_ns, __entry->sof, __entry->irqs,
		  __entry->exhausted, __entry->top, __entry->rx, __entry->rdi,
		  __entry->top_mask, __entry->rx_mask, __entry->rdi_mask,
		  __entry->packets, __entry->ecc, __entry->crc,
		  __entry->cfg0, __entry->cfg1,
		  __print_array(__entry->timestamps, 8, sizeof(u32)))
);
#endif

#endif /* _CAMSS_CSID_GEN2_TRACE_H */

#undef TRACE_INCLUDE_PATH
#define TRACE_INCLUDE_PATH .
#undef TRACE_INCLUDE_FILE
#define TRACE_INCLUDE_FILE camss-csid-gen2-trace
#include <trace/define_trace.h>
