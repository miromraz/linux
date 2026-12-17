/* SPDX-License-Identifier: GPL-2.0 */
/* Private SM7150 diagnostic: final PHY configuration, read only. */
#ifndef _CAMSS_CSIPHY_SM7150_SNAPSHOT_H
#define _CAMSS_CSIPHY_SM7150_SNAPSHOT_H

#include <linux/types.h>

struct csiphy_sm7150_config_snapshot {
	u8 csiphy;
	bool stock_aux;
	u8 lane_mask;
	s64 link_freq;
	u32 timer_hz;
	u32 aux[10];
	u32 settle[5];
};

#endif

#undef TRACE_SYSTEM
#define TRACE_SYSTEM camss_csiphy

#if !defined(_CAMSS_CSIPHY_SM7150_TRACE_H) || defined(TRACE_HEADER_MULTI_READ)
#define _CAMSS_CSIPHY_SM7150_TRACE_H

#include <linux/tracepoint.h>

/*
 * Once per normal SM7150 PHY enable, after its final programming writes.
 * aux: 0900,0908,0c80,0c88,0a00,0a08,0b00,0b08,0c00,0c08.
 * settle: 0008,0708,0208,0408,0608. These are sequential configuration
 * readbacks, not an analog-state or receiver-integrity measurement.
 */
TRACE_EVENT(camss_csiphy_sm7150_config,
	TP_PROTO(const struct csiphy_sm7150_config_snapshot *s),
	TP_ARGS(s),
	TP_STRUCT__entry(
		__field(u8, csiphy)
		__field(bool, stock_aux)
		__field(u8, lane_mask)
		__field(s64, link_freq)
		__field(u32, timer_hz)
		__array(u32, aux, 10)
		__array(u32, settle, 5)
	),
	TP_fast_assign(
		__entry->csiphy = s->csiphy;
		__entry->stock_aux = s->stock_aux;
		__entry->lane_mask = s->lane_mask;
		__entry->link_freq = s->link_freq;
		__entry->timer_hz = s->timer_hz;
		memcpy(__entry->aux, s->aux, sizeof(s->aux));
		memcpy(__entry->settle, s->settle, sizeof(s->settle));
	),
	TP_printk("csiphy%u stock_aux=%u lane_mask=0x%x link_freq=%lld timer_hz=%u "
		  "aux=%s settle=%s",
		  __entry->csiphy, __entry->stock_aux, __entry->lane_mask,
		  __entry->link_freq, __entry->timer_hz,
		  __print_array(__entry->aux, 10, sizeof(u32)),
		  __print_array(__entry->settle, 5, sizeof(u32)))
);

#endif /* _CAMSS_CSIPHY_SM7150_TRACE_H */

#undef TRACE_INCLUDE_PATH
#define TRACE_INCLUDE_PATH .
#undef TRACE_INCLUDE_FILE
#define TRACE_INCLUDE_FILE camss-csiphy-sm7150-trace
#include <trace/define_trace.h>
