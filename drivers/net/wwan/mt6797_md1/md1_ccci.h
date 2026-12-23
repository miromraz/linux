/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MD1_CCCI_H__
#define __MD1_CCCI_H__

#include <linux/miscdevice.h>
#include <linux/skbuff.h>
#include <linux/types.h>
#include <linux/wait.h>

#include "md1_cldma.h"

/* Channel numbers, one per direction; the network links have the last ones. */
#define CCCI_CONTROL_RX		0
#define CCCI_CONTROL_TX		1
#define CCCI_SPEECH_RX		4
#define CCCI_SPEECH_TX		5
#define CCCI_AT_RX		10
#define CCCI_AT_TX		12
#define CCCI_FS_RX		14
#define CCCI_FS_TX		15
#define CCCI_RPC_RX		32
#define CCCI_RPC_TX		33
#define CCCI_CHANNELS		92

#define CCCI_LINKS		8

/* Header of every packet. */
struct ccci_header {
	__le32 data[2];		/* data[1] is the length or the message id */
	__le16 channel;
	__le16 seq;
	__le32 reserved;
};

static_assert(sizeof(struct ccci_header) == 16);

#define CCCI_MSG_HS		0	/* data[1] of a handshake message */
#define CCCI_MSG_EXCEPTION	4	/* ... and of a crash report */

/*
 * What the modem asks about the card detect interrupt of each SIM slot, in the
 * order of its query types.
 */
enum {
	MD1_SIM_EINT_NUMBER,
	MD1_SIM_DEBOUNCE_MS,
	MD1_SIM_POLARITY,
	MD1_SIM_SENSITIVITY,
	MD1_SIM_SOCKET_TYPE,
	MD1_SIM_DEDICATED,
	MD1_SIM_SOURCE_PIN,
	MD1_SIM_ATTRS,
};

#define MD1_SIMS		4

struct md1_sim {
	bool present;
	u8 valid;		/* one bit per attribute */
	s32 value[MD1_SIM_ATTRS];
};

enum {
	CCCI_FILES,
	CCCI_SPEECH,
	CCCI_SERVICES,
};

struct ccci;

/* A channel that belongs to a daemon on the host. */
struct ccci_service {
	struct ccci *ccci;
	struct miscdevice misc;
	struct sk_buff_head rx;
	unsigned long flags;
};

struct rproc;
struct wwan_port;

struct ccci {
	struct device *dev;
	struct rproc *rproc;
	struct cldma cldma;
	struct md1_sim sim[MD1_SIMS];
	u16 tx_seq[CCCI_CHANNELS];	/* under the lock of the channel's queue */
	bool ready;			/* handshake 2 is done */
	struct sk_buff_head control;
	wait_queue_head_t wait;

	struct wwan_port *at;
	struct net_device __rcu *link[CCCI_LINKS];
	bool wwan;

	struct ccci_service service[CCCI_SERVICES];
	bool files_active;
	unsigned long full;		/* one bit per queue */
};

int ccci_init(struct ccci *ccci);
int ccci_start(struct ccci *ccci);
int ccci_ready(struct ccci *ccci);
int ccci_stop(struct ccci *ccci);
struct sk_buff *ccci_wait_control(struct ccci *ccci);
int ccci_send_control(struct ccci *ccci, u32 reserved, const void *data,
		      size_t len);

#endif
