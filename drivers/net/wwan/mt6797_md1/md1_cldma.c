// SPDX-License-Identifier: GPL-2.0-only
/*
 * MT6797 cross layer DMA (CLDMA): the packet queues between the application
 * processor and the modem MD1.
 *
 * The register map and the order of the operations are those of MediaTek's
 * 3.18 kernel, drivers/misc/mediatek/eccci/modem_cldma.c and
 * mt6797/cldma_reg.h.
 */

#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/regmap.h>
#include <linux/slab.h>

#include "md1_cldma.h"

/* Infracfg reset registers */
#define INFRA_PDN_RST_SET		0x120
#define INFRA_PDN_RST_CLR		0x124
#define INFRA_PDN_RST_CLDMA		BIT(13)
#define INFRA_AO_RST_SET		0x140
#define INFRA_AO_RST_CLR		0x144
#define INFRA_AO_RST_CLDMA		BIT(4)

/* Always-on part */
#define CLDMA_UL_START_ADDR_BK(q)	(0x804 + 4 * (q))
#define CLDMA_SO_CFG			0xa04
#define CLDMA_SO_CHECKSUM		0xa74
#define CLDMA_SO_START_ADDR(q)		(0xa78 + 4 * (q))
#define CLDMA_SO_STATUS			0xab8
#define CLDMA_DEBUG_ID_EN		0xac8
#define CLDMA_L2RIMCR0			0xc60
#define CLDMA_L2RIMSR0			0xc68
#define CLDMA_BUS_CFG			0xc90

/* Power-down part */
#define CLDMA_UL_START_ADDR(q)		(0x004 + 4 * (q))
#define CLDMA_UL_STATUS			0x050
#define CLDMA_UL_START_CMD		0x054
#define CLDMA_UL_RESUME_CMD		0x058
#define CLDMA_UL_STOP_CMD		0x05c
#define CLDMA_UL_ERROR			0x060
#define CLDMA_UL_CFG			0x074
#define CLDMA_HPQR			0x118
#define CLDMA_UL_CHECKSUM		0x140
#define CLDMA_SO_ERROR			0x300
#define CLDMA_SO_START_CMD		0x3bc
#define CLDMA_SO_RESUME_CMD		0x3c0
#define CLDMA_SO_STOP_CMD		0x3c4
#define CLDMA_L2TISAR0			0x410
#define CLDMA_L2TIMCR0			0x420
#define CLDMA_L2TIMSR0			0x428
#define CLDMA_L3TISAR0			0x430
#define CLDMA_L3TISAR1			0x434
#define CLDMA_L3TIMCR0			0x440
#define CLDMA_L3TIMCR1			0x444
#define CLDMA_L2RISAR0			0x450
#define CLDMA_L3RISAR0			0x470
#define CLDMA_L3RISAR1			0x474
#define CLDMA_L3RIMCR0			0x480
#define CLDMA_L3RIMCR1			0x484
#define CLDMA_IP_BUSY			0x4b4

#define CLDMA_INT_DONE			GENMASK(7, 0)
#define CLDMA_INT_ERROR			GENMASK(23, 16)
#define CLDMA_INT_USED			(CLDMA_INT_DONE | CLDMA_INT_ERROR)

#define CLDMA_DESC_HWO			BIT(0)	/* owned by the engine */
#define CLDMA_DESC_IOC			BIT(7)	/* interrupt on completion */

struct cldma_desc {
	u8 flags;
	u8 checksum;
	__le16 rx_size;
	__le32 next;
	__le32 data;
	__le16 len;
	__le16 reserved;
};

static_assert(sizeof(struct cldma_desc) == 16);

struct cldma_rxbuf {
	struct page *page;
	dma_addr_t dma;
};

/*
 * The modem can send logs on queue 2 and IMS on queue 6 even without
 * users of those ports. Give both a receive ring so the modem can finish
 * sending and drop its wake request. The vendor starts RX queues 0 to 6.
 */
static const u16 cldma_rx_size[CLDMA_QUEUES] = { 16, 32, 16, 128, 128, 64, 16 };
static const u16 cldma_tx_size[CLDMA_QUEUES] = { 16, 32, 0, 128, 0, 64 };

static u32 cldma_mask(const u16 *size)
{
	u32 mask = 0;
	unsigned int q;

	for (q = 0; q < CLDMA_QUEUES; q++)
		if (size[q])
			mask |= BIT(q);
	return mask;
}

static void cldma_irq_mask(struct cldma *c)
{
	writel(CLDMA_INT_USED, c->pdn + CLDMA_L2TIMSR0);
	writel(CLDMA_INT_USED, c->ao + CLDMA_L2RIMSR0);
	/* The line has to be low before the handler returns. */
	readl(c->ao + CLDMA_L2RIMSR0);
}

static void cldma_irq_unmask(struct cldma *c)
{
	writel(CLDMA_INT_USED, c->pdn + CLDMA_L2TIMCR0);
	writel(CLDMA_INT_USED, c->ao + CLDMA_L2RIMCR0);
}

static irqreturn_t cldma_irq(int irq, void *data)
{
	struct cldma *c = data;

	cldma_irq_mask(c);
	napi_schedule(&c->napi);
	return IRQ_HANDLED;
}

static void cldma_tx_done(struct cldma *c, unsigned int q, int budget)
{
	struct cldma_txq *txq = &c->txq[q];

	spin_lock(&txq->lock);
	while (txq->used) {
		unsigned int i = (txq->head + txq->size - txq->used) % txq->size;
		struct sk_buff *skb = txq->skb[i];

		if (READ_ONCE(txq->ring[i].flags) & CLDMA_DESC_HWO)
			break;
		dma_unmap_single(c->dev, txq->map[i], skb->len, DMA_TO_DEVICE);
		txq->skb[i] = NULL;
		txq->used--;
		napi_consume_skb(skb, budget);
	}
	if (txq->full && txq->used <= txq->size / 2) {
		txq->full = false;
		c->ops->tx_flow(c->ctx, q, true);
	}
	spin_unlock(&txq->lock);
}

static void cldma_rx_arm(struct cldma_desc *desc)
{
	desc->len = 0;
	/* The descriptor is complete before the engine may take it. */
	dma_wmb();
	WRITE_ONCE(desc->flags, CLDMA_DESC_IOC | CLDMA_DESC_HWO);
}

static int cldma_rx(struct cldma *c, unsigned int q, int budget)
{
	struct cldma_rxq *rxq = &c->rxq[q];
	int done;

	for (done = 0; done < budget; done++) {
		struct cldma_desc *desc = &rxq->ring[rxq->next];
		struct cldma_rxbuf *buf = &rxq->buf[rxq->next];
		struct sk_buff *skb = NULL;
		unsigned int len;

		if (READ_ONCE(desc->flags) & CLDMA_DESC_HWO)
			break;
		/* Read the rest only after the engine gave it up. */
		dma_rmb();
		len = le16_to_cpu(desc->len);
		if (len <= CLDMA_BUF_SIZE)
			skb = napi_alloc_skb(&c->napi, len);
		if (skb) {
			dma_sync_single_for_cpu(c->dev, buf->dma, len,
						DMA_FROM_DEVICE);
			skb_put_data(skb, page_address(buf->page), len);
			dma_sync_single_for_device(c->dev, buf->dma, len,
						   DMA_FROM_DEVICE);
		} else {
			dev_warn_ratelimited(c->dev, "queue %u: packet of %u bytes dropped\n",
					     q, len);
		}
		cldma_rx_arm(desc);
		rxq->next = (rxq->next + 1) % rxq->size;
		if (skb)
			c->ops->rx(c->ctx, skb, &c->napi);
	}
	if (done) {
		/* The descriptors are written before the engine looks again. */
		wmb();
		writel(BIT(q), c->pdn + CLDMA_SO_RESUME_CMD);
	}
	return done;
}

static int cldma_poll(struct napi_struct *napi, int budget)
{
	struct cldma *c = container_of(napi, struct cldma, napi);
	u32 tx = readl(c->pdn + CLDMA_L2TISAR0);
	u32 rx = readl(c->pdn + CLDMA_L2RISAR0);
	unsigned int q;
	int done = 0;

	/* Acknowledge first: what completes from here on interrupts again. */
	writel(tx, c->pdn + CLDMA_L2TISAR0);
	writel(rx, c->pdn + CLDMA_L2RISAR0);
	/* This keeps the wake-up request to the SPM up until it is cleared. */
	writel(readl(c->pdn + CLDMA_IP_BUSY), c->pdn + CLDMA_IP_BUSY);
	if ((tx | rx) & CLDMA_INT_ERROR)
		dev_err_ratelimited(c->dev, "CLDMA error: tx %#x %#x %#x, rx %#x %#x %#x\n",
				    tx, readl(c->pdn + CLDMA_L3TISAR0),
				    readl(c->pdn + CLDMA_L3TISAR1), rx,
				    readl(c->pdn + CLDMA_L3RISAR0),
				    readl(c->pdn + CLDMA_L3RISAR1));

	for (q = 0; q < CLDMA_QUEUES; q++)
		if (c->txq[q].size)
			cldma_tx_done(c, q, budget);
	for (q = 0; q < CLDMA_QUEUES && done < budget; q++)
		if (c->rxq[q].size)
			done += cldma_rx(c, q, budget - done);

	if (done < budget && napi_complete_done(napi, done))
		cldma_irq_unmask(c);
	return done;
}

/**
 * cldma_send() - queue a packet
 * @c: the engine
 * @q: queue number
 * @skb: a linear packet, freed when it has been sent
 *
 * Context: process or softirq.
 * Return: 0, or an error, and then the packet is still the caller's.
 */
int cldma_send(struct cldma *c, unsigned int q, struct sk_buff *skb)
{
	struct cldma_txq *txq = &c->txq[q];
	struct cldma_desc *desc;
	dma_addr_t dma;
	int ret = 0;

	spin_lock_bh(&txq->lock);
	if (!c->up) {
		ret = -ENETDOWN;
		goto unlock;
	}
	if (txq->used == txq->size) {
		ret = -ENOSPC;
		goto unlock;
	}
	c->ops->tx_prepare(c->ctx, skb);
	dma = dma_map_single(c->dev, skb->data, skb->len, DMA_TO_DEVICE);
	if (dma_mapping_error(c->dev, dma)) {
		ret = -ENOMEM;
		goto unlock;
	}

	desc = &txq->ring[txq->head];
	txq->skb[txq->head] = skb;
	txq->map[txq->head] = dma;
	txq->head = (txq->head + 1) % txq->size;
	txq->used++;
	desc->data = cpu_to_le32(dma);
	desc->len = cpu_to_le16(skb->len);
	/* The descriptor is complete before the engine may take it, ... */
	dma_wmb();
	WRITE_ONCE(desc->flags, CLDMA_DESC_IOC | CLDMA_DESC_HWO);
	/* ... and taken over before the engine is told to look. */
	wmb();
	writel(BIT(q), c->pdn + (txq->started ? CLDMA_UL_RESUME_CMD :
						CLDMA_UL_START_CMD));
	txq->started = true;

	if (txq->used == txq->size) {
		txq->full = true;
		c->ops->tx_flow(c->ctx, q, false);
	}
unlock:
	spin_unlock_bh(&txq->lock);
	return ret;
}

void cldma_log(struct cldma *c)
{
	dev_info(c->dev, "CLDMA: tx status %#x error %#x, rx status %#x error %#x\n",
		 readl(c->pdn + CLDMA_UL_STATUS), readl(c->pdn + CLDMA_UL_ERROR),
		 readl(c->ao + CLDMA_SO_STATUS), readl(c->pdn + CLDMA_SO_ERROR));
}

static void cldma_free_rings(struct cldma *c)
{
	unsigned int q, i;

	for (q = 0; q < CLDMA_QUEUES; q++) {
		struct cldma_rxq *rxq = &c->rxq[q];
		struct cldma_txq *txq = &c->txq[q];

		for (i = 0; rxq->buf && i < rxq->size; i++)
			if (rxq->buf[i].page)
				dma_free_pages(c->dev, PAGE_SIZE, rxq->buf[i].page,
					       rxq->buf[i].dma, DMA_FROM_DEVICE);
		kfree(rxq->buf);
		rxq->buf = NULL;
		if (rxq->ring)
			dma_free_coherent(c->dev, rxq->size * sizeof(*rxq->ring),
					  rxq->ring, rxq->ring_dma);
		rxq->ring = NULL;

		for (i = 0; txq->skb && i < txq->size; i++) {
			if (!txq->skb[i])
				continue;
			dma_unmap_single(c->dev, txq->map[i], txq->skb[i]->len,
					 DMA_TO_DEVICE);
			kfree_skb(txq->skb[i]);
		}
		kfree(txq->skb);
		txq->skb = NULL;
		kfree(txq->map);
		txq->map = NULL;
		if (txq->ring)
			dma_free_coherent(c->dev, txq->size * sizeof(*txq->ring),
					  txq->ring, txq->ring_dma);
		txq->ring = NULL;
	}
}

static int cldma_alloc_rxq(struct cldma *c, struct cldma_rxq *rxq)
{
	unsigned int i;

	rxq->next = 0;
	rxq->buf = kcalloc(rxq->size, sizeof(*rxq->buf), GFP_KERNEL);
	rxq->ring = dma_alloc_coherent(c->dev, rxq->size * sizeof(*rxq->ring),
				       &rxq->ring_dma, GFP_KERNEL);
	if (!rxq->buf || !rxq->ring)
		return -ENOMEM;
	for (i = 0; i < rxq->size; i++) {
		struct cldma_rxbuf *buf = &rxq->buf[i];

		buf->page = dma_alloc_pages(c->dev, PAGE_SIZE, &buf->dma,
					    DMA_FROM_DEVICE, GFP_KERNEL);
		if (!buf->page)
			return -ENOMEM;
		rxq->ring[i].rx_size = cpu_to_le16(CLDMA_BUF_SIZE);
		rxq->ring[i].next = cpu_to_le32(rxq->ring_dma +
						(i + 1) % rxq->size * sizeof(*rxq->ring));
		rxq->ring[i].data = cpu_to_le32(buf->dma);
		cldma_rx_arm(&rxq->ring[i]);
	}
	return 0;
}

static int cldma_alloc_txq(struct cldma *c, struct cldma_txq *txq)
{
	unsigned int i;

	txq->head = 0;
	txq->used = 0;
	txq->started = false;
	txq->full = false;
	txq->skb = kcalloc(txq->size, sizeof(*txq->skb), GFP_KERNEL);
	txq->map = kcalloc(txq->size, sizeof(*txq->map), GFP_KERNEL);
	txq->ring = dma_alloc_coherent(c->dev, txq->size * sizeof(*txq->ring),
				       &txq->ring_dma, GFP_KERNEL);
	if (!txq->skb || !txq->map || !txq->ring)
		return -ENOMEM;
	for (i = 0; i < txq->size; i++) {
		txq->ring[i].flags = CLDMA_DESC_IOC;
		txq->ring[i].next = cpu_to_le32(txq->ring_dma +
						(i + 1) % txq->size * sizeof(*txq->ring));
	}
	return 0;
}

static void cldma_set(void __iomem *reg, u32 bits)
{
	writel(readl(reg) | bits, reg);
}

static void cldma_reset(struct cldma *c)
{
	regmap_write(c->infracfg, INFRA_AO_RST_SET, INFRA_AO_RST_CLDMA);
	regmap_write(c->infracfg, INFRA_AO_RST_CLR, INFRA_AO_RST_CLDMA);
	regmap_write(c->infracfg, INFRA_PDN_RST_SET, INFRA_PDN_RST_CLDMA);
	regmap_write(c->infracfg, INFRA_PDN_RST_CLR, INFRA_PDN_RST_CLDMA);
}

static bool cldma_running(struct cldma *c)
{
	return readl(c->pdn + CLDMA_UL_STATUS) & cldma_mask(cldma_tx_size) ||
	       readl(c->ao + CLDMA_SO_STATUS) & cldma_mask(cldma_rx_size);
}

/**
 * cldma_start() - set up the queues and start receiving
 * @c: the engine; its clock must be on until cldma_stop() has returned 0
 *
 * Return: 0 or a negative error.
 */
int cldma_start(struct cldma *c)
{
	unsigned int q;
	int ret;

	for (q = 0; q < CLDMA_QUEUES; q++) {
		ret = c->rxq[q].size ? cldma_alloc_rxq(c, &c->rxq[q]) : 0;
		if (!ret && c->txq[q].size)
			ret = cldma_alloc_txq(c, &c->txq[q]);
		if (ret) {
			cldma_free_rings(c);
			return ret;
		}
	}

	cldma_reset(c);
	/* Receive enable and wait for descriptor writes; split transactions. */
	cldma_set(c->ao + CLDMA_SO_CFG, 0x5);
	cldma_set(c->ao + CLDMA_BUS_CFG, 0x2);
	writel(0, c->pdn + CLDMA_HPQR);
	writel(0, c->pdn + CLDMA_UL_CHECKSUM);
	writel(0, c->ao + CLDMA_SO_CHECKSUM);
	/* Address mode of the vendor's 64-bit kernel. */
	cldma_set(c->pdn + CLDMA_UL_CFG, 0x40);
	cldma_set(c->ao + CLDMA_SO_CFG, 0x40);
	writel(0, c->ao + CLDMA_DEBUG_ID_EN);

	for (q = 0; q < CLDMA_QUEUES; q++) {
		if (c->txq[q].size) {
			writel(c->txq[q].ring_dma, c->pdn + CLDMA_UL_START_ADDR(q));
			writel(c->txq[q].ring_dma, c->ao + CLDMA_UL_START_ADDR_BK(q));
		}
		if (c->rxq[q].size)
			writel(c->rxq[q].ring_dma, c->ao + CLDMA_SO_START_ADDR(q));
	}

	napi_enable(&c->napi);
	c->up = true;
	writel(cldma_mask(cldma_rx_size), c->pdn + CLDMA_SO_START_CMD);
	writel(U32_MAX, c->pdn + CLDMA_L3TIMCR0);
	writel(U32_MAX, c->pdn + CLDMA_L3TIMCR1);
	writel(U32_MAX, c->pdn + CLDMA_L3RIMCR0);
	writel(U32_MAX, c->pdn + CLDMA_L3RIMCR1);
	cldma_irq_unmask(c);
	enable_irq(c->irq);
	return 0;
}

/**
 * cldma_stop() - stop the queues and drop what they hold
 * @c: the engine
 *
 * No callback runs and nothing is sent once this returns.
 *
 * Return: 0, or -EBUSY if the engine would not stop.  Its memory is leaked
 * then, because it may still write there.
 */
int cldma_stop(struct cldma *c)
{
	unsigned int q, i;

	if (!c->up)
		return 0;
	disable_irq(c->irq);
	napi_disable(&c->napi);
	/* A sender holds one of these locks from its look at c->up on. */
	for (q = 0; q < CLDMA_QUEUES; q++) {
		spin_lock_bh(&c->txq[q].lock);
		c->up = false;
		spin_unlock_bh(&c->txq[q].lock);
	}

	cldma_irq_mask(c);
	for (i = 0; i < 1000 && cldma_running(c); i++) {
		writel(cldma_mask(cldma_tx_size), c->pdn + CLDMA_UL_STOP_CMD);
		writel(cldma_mask(cldma_rx_size), c->pdn + CLDMA_SO_STOP_CMD);
		usleep_range(100, 200);
	}
	cldma_reset(c);
	if (cldma_running(c)) {
		dev_err(c->dev, "CLDMA does not stop\n");
		return -EBUSY;
	}
	cldma_free_rings(c);
	return 0;
}

static void cldma_free_napi(void *data)
{
	struct cldma *c = data;

	netif_napi_del(&c->napi);
	free_netdev(c->napi_dev);
}

/**
 * cldma_init() - one-time setup, undone with the device
 * @c: the engine, with @dev, @ao, @pdn, @infracfg, @irq, @ops and @ctx set
 *
 * Return: 0 or a negative error.
 */
int cldma_init(struct cldma *c)
{
	unsigned int q;
	int ret;

	for (q = 0; q < CLDMA_QUEUES; q++) {
		spin_lock_init(&c->txq[q].lock);
		c->rxq[q].size = cldma_rx_size[q];
		c->txq[q].size = cldma_tx_size[q];
	}
	ret = dma_set_mask_and_coherent(c->dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	c->napi_dev = alloc_netdev_dummy(0);
	if (!c->napi_dev)
		return -ENOMEM;
	netif_napi_add(c->napi_dev, &c->napi, cldma_poll);
	ret = devm_add_action_or_reset(c->dev, cldma_free_napi, c);
	if (ret)
		return ret;
	return devm_request_irq(c->dev, c->irq, cldma_irq, IRQF_NO_AUTOEN,
				"mt6797-md1-cldma", c);
}
