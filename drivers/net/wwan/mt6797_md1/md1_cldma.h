/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef __MD1_CLDMA_H__
#define __MD1_CLDMA_H__

#include <linux/netdevice.h>
#include <linux/skbuff.h>
#include <linux/spinlock.h>
#include <linux/types.h>

#define CLDMA_QUEUES		8
/* Receive buffer size, also the longest packet the modem is allowed to send. */
#define CLDMA_BUF_SIZE		3584

struct cldma_desc;
struct cldma_rxbuf;
struct regmap;

struct cldma_rxq {
	struct cldma_desc *ring;
	dma_addr_t ring_dma;
	struct cldma_rxbuf *buf;
	unsigned int size;
	unsigned int next;
};

struct cldma_txq {
	spinlock_t lock;		/* the ring, and c->up while sending */
	struct cldma_desc *ring;
	dma_addr_t ring_dma;
	struct sk_buff **skb;
	dma_addr_t *map;
	unsigned int size;
	unsigned int head;
	unsigned int used;
	bool started;
	bool full;
};

/**
 * struct cldma_ops - what the CCCI layer does for the queues
 * @tx_prepare: last change to a packet; runs in ring order under the ring lock
 * @tx_flow: a send ring has become full, or has room again; under the ring lock
 * @rx: takes a received packet, in NAPI context
 */
struct cldma_ops {
	void (*tx_prepare)(void *ctx, struct sk_buff *skb);
	void (*tx_flow)(void *ctx, unsigned int q, bool on);
	void (*rx)(void *ctx, struct sk_buff *skb, struct napi_struct *napi);
};

struct cldma {
	struct device *dev;
	void __iomem *ao;
	void __iomem *pdn;
	struct regmap *infracfg;
	int irq;
	const struct cldma_ops *ops;
	void *ctx;
	struct net_device *napi_dev;
	struct napi_struct napi;
	struct cldma_rxq rxq[CLDMA_QUEUES];
	struct cldma_txq txq[CLDMA_QUEUES];
	bool up;
};

int cldma_init(struct cldma *c);
int cldma_start(struct cldma *c);
int cldma_stop(struct cldma *c);
int cldma_send(struct cldma *c, unsigned int q, struct sk_buff *skb);
void cldma_log(struct cldma *c);

#endif
