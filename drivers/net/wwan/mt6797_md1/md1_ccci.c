// SPDX-License-Identifier: GPL-2.0-only
/*
 * CCCI, the packet protocol between the MT6797 and its modem MD1: channels for
 * control messages, AT commands, files, remote procedure calls and network
 * data on top of the CLDMA queues.
 *
 * "vendor" is MediaTek's 3.18 kernel, drivers/misc/mediatek/eccci/.
 */

#include <linux/etherdevice.h>
#include <linux/if_arp.h>
#include <linux/poll.h>
#include <linux/remoteproc.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/wwan.h>
#include <net/ip_tunnels.h>
#include <net/pkt_sched.h>

#include "md1_ccci.h"

#define CCCI_SEQ_ASSERT		BIT(15)	/* the modem checks this number */
#define CCCI_QLEN		64

/* Queues, as in the port table of vendor port_cfg.c. */
#define CCCI_CONTROL_QUEUE	0
#define CCCI_PORT_QUEUE		1	/* AT, files, RPC */

/* The modem waits for files while it starts, so requests extend the timeout. */
#define CCCI_HS_TIMEOUT		(10 * HZ)
#define CCCI_HS_TIMEOUT_MAX	(120 * HZ)

#define CCCI_FS_SLOTS		5

#define CCCI_SERVICE_OPEN	0	/* bits in the flags of a service */
#define CCCI_SERVICE_RESET	1

#define RPC_MAX_SLOT		2
#define RPC_MAX_ARGS		6
#define RPC_MAX_PARAMS		2048
#define RPC_REPLY_MAX		64
#define RPC_REPLY		0xffff0000
#define RPC_SIM_EINT		0x4005
#define RPC_USIM2NFC		0x400a
#define RPC_ERR_NO_OP		(-1)
#define RPC_ERR_PARAM		(-2)
#define RPC_ERR_TYPE		(-14)
#define RPC_ERR_NAME		(-15)

static const struct {
	u8 rx, tx;		/* channels */
	u8 rxq, txq;
} ccci_links[CCCI_LINKS] = {
	{ 20, 22, 3, 3 },
	{ 24, 26, 4, 3 },
	{ 28, 30, 5, 5 },
	{ 69, 71, 5, 5 },
	{ 74, 76, 5, 5 },
	{ 79, 81, 5, 5 },
	{ 84, 86, 5, 5 },
	{ 89, 91, 3, 3 },
};

static const struct {
	const char *name;
	u8 tx;			/* channel */
	u8 txq;
} ccci_services[CCCI_SERVICES] = {
	[CCCI_FILES] = { "mt6797-md1-fs", CCCI_FS_TX, CCCI_PORT_QUEUE },
	[CCCI_SPEECH] = { "mt6797-md1-speech", CCCI_SPEECH_TX, CCCI_CONTROL_QUEUE },
};

struct ccci_link {
	struct ccci *ccci;
	unsigned int id;
};

/*
 * Sequence numbers count per channel.  The modem checks them on the control
 * channel always, on the others until handshake 2 (vendor ccci_modem.h).
 */
static void ccci_tx_prepare(void *ctx, struct sk_buff *skb)
{
	struct ccci_header *hdr = (struct ccci_header *)skb->data;
	unsigned int channel = le16_to_cpu(hdr->channel);
	struct ccci *ccci = ctx;
	u16 seq = ccci->tx_seq[channel]++ & ~CCCI_SEQ_ASSERT;

	if (channel == CCCI_CONTROL_TX || !READ_ONCE(ccci->ready))
		seq |= CCCI_SEQ_ASSERT;
	hdr->seq = cpu_to_le16(seq);
}

static void ccci_push_header(struct sk_buff *skb, unsigned int channel)
{
	struct ccci_header *hdr = skb_push(skb, sizeof(*hdr));

	*hdr = (struct ccci_header) {
		.data[1] = cpu_to_le32(skb->len),
		.channel = cpu_to_le16(channel),
	};
}

/**
 * ccci_send_control() - send a handshake message
 * @ccci: the modem link
 * @reserved: last word of the header
 * @data: payload
 * @len: its length
 *
 * Return: 0 or a negative error.
 */
int ccci_send_control(struct ccci *ccci, u32 reserved, const void *data,
		      size_t len)
{
	struct sk_buff *skb;
	int ret;

	skb = alloc_skb(sizeof(struct ccci_header) + len, GFP_KERNEL);
	if (!skb)
		return -ENOMEM;
	skb_reserve(skb, sizeof(struct ccci_header));
	skb_put_data(skb, data, len);
	ccci_push_header(skb, CCCI_CONTROL_TX);
	((struct ccci_header *)skb->data)->reserved = cpu_to_le32(reserved);
	ret = cldma_send(&ccci->cldma, CCCI_CONTROL_QUEUE, skb);
	if (ret)
		kfree_skb(skb);
	return ret;
}

/**
 * ccci_wait_control() - wait for a control message before handshake 2
 * @ccci: the modem link
 *
 * Return: the message, header first, or an error pointer.
 */
struct sk_buff *ccci_wait_control(struct ccci *ccci)
{
	unsigned long end = jiffies + CCCI_HS_TIMEOUT_MAX;
	struct sk_buff *skb;

	do {
		WRITE_ONCE(ccci->files_active, false);
		wait_event_timeout(ccci->wait, !skb_queue_empty(&ccci->control),
				   CCCI_HS_TIMEOUT);
		skb = skb_dequeue(&ccci->control);
		if (skb)
			return skb;
	} while (READ_ONCE(ccci->files_active) && time_before(jiffies, end));

	return ERR_PTR(-ETIMEDOUT);
}

static void ccci_control_rx(struct ccci *ccci, struct sk_buff *skb)
{
	const struct ccci_header *hdr = (const struct ccci_header *)skb->data;
	u32 msg = le32_to_cpu(hdr->data[1]);

	if (!READ_ONCE(ccci->ready) &&
	    skb_queue_len(&ccci->control) < CCCI_QLEN) {
		skb_queue_tail(&ccci->control, skb);
		wake_up(&ccci->wait);
		return;
	}
	if (msg == CCCI_MSG_EXCEPTION) {
		dev_err(ccci->dev, "the modem reports an exception\n");
		rproc_report_crash(ccci->rproc, RPROC_FATAL_ERROR);
	} else {
		dev_dbg(ccci->dev, "control message %#x\n", msg);
	}
	kfree_skb(skb);
}

/* AT commands */

static int ccci_at_start(struct wwan_port *port)
{
	return 0;
}

static void ccci_at_stop(struct wwan_port *port)
{
}

static int ccci_at_tx(struct wwan_port *port, struct sk_buff *skb)
{
	struct ccci *ccci = wwan_port_get_drvdata(port);

	if (skb->len > CLDMA_BUF_SIZE - sizeof(struct ccci_header))
		return -EMSGSIZE;
	ccci_push_header(skb, CCCI_AT_TX);
	return cldma_send(&ccci->cldma, CCCI_PORT_QUEUE, skb);
}

static const struct wwan_port_ops ccci_at_ops = {
	.start = ccci_at_start,
	.stop = ccci_at_stop,
	.tx = ccci_at_tx,
};

/*
 * Services.  The modem keeps its calibration and settings in files on the host
 * and asks for them on one channel.  On another one the host switches the
 * speech processing of a call.  Both take one packet per read() or write(), with
 * its header.  The WWAN core has no port type for them, and a modem manager must
 * not probe them, so they are misc devices.
 */

static struct ccci_service *ccci_service(struct file *file)
{
	return container_of(file->private_data, struct ccci_service, misc);
}

static void ccci_service_rx(struct ccci *ccci, unsigned int id,
			    struct sk_buff *skb)
{
	struct ccci_service *service = &ccci->service[id];

	/* The modem reports speech events whether or not somebody listens. */
	if (id == CCCI_SPEECH && !test_bit(CCCI_SERVICE_OPEN, &service->flags)) {
		kfree_skb(skb);
		return;
	}
	if (skb_queue_len(&service->rx) >= CCCI_QLEN) {
		dev_warn_ratelimited(ccci->dev, "%s: packet dropped\n",
				     ccci_services[id].name);
		kfree_skb(skb);
		return;
	}
	skb_queue_tail(&service->rx, skb);
	if (id == CCCI_FILES)
		WRITE_ONCE(ccci->files_active, true);
	wake_up(&ccci->wait);
}

static int ccci_service_open(struct inode *inode, struct file *file)
{
	struct ccci_service *service = ccci_service(file);

	if (test_and_set_bit(CCCI_SERVICE_OPEN, &service->flags))
		return -EBUSY;
	clear_bit(CCCI_SERVICE_RESET, &service->flags);
	return nonseekable_open(inode, file);
}

static int ccci_service_release(struct inode *inode, struct file *file)
{
	clear_bit(CCCI_SERVICE_OPEN, &ccci_service(file)->flags);
	return 0;
}

static bool ccci_service_readable(struct ccci_service *service)
{
	return !skb_queue_empty(&service->rx) ||
	       test_bit(CCCI_SERVICE_RESET, &service->flags);
}

static bool ccci_service_writable(struct ccci_service *service)
{
	unsigned int id = service - service->ccci->service;

	return !test_bit(ccci_services[id].txq, &service->ccci->full);
}

/* A read of 0 bytes says that the modem stopped and forgot its state. */
static ssize_t ccci_service_read(struct file *file, char __user *buf,
				 size_t count, loff_t *ppos)
{
	struct ccci_service *service = ccci_service(file);
	struct sk_buff *skb;
	ssize_t ret;

	for (;;) {
		if (test_and_clear_bit(CCCI_SERVICE_RESET, &service->flags))
			return 0;
		skb = skb_dequeue(&service->rx);
		if (skb)
			break;
		if (file->f_flags & O_NONBLOCK)
			return -EAGAIN;
		ret = wait_event_interruptible(service->ccci->wait,
					       ccci_service_readable(service));
		if (ret)
			return ret;
	}
	if (count < skb->len) {
		skb_queue_head(&service->rx, skb);
		return -EMSGSIZE;
	}
	ret = skb->len;
	if (copy_to_user(buf, skb->data, skb->len))
		ret = -EFAULT;
	consume_skb(skb);
	return ret;
}

static ssize_t ccci_service_write(struct file *file, const char __user *buf,
				  size_t count, loff_t *ppos)
{
	struct ccci_service *service = ccci_service(file);
	struct ccci *ccci = service->ccci;
	unsigned int id = service - ccci->service;
	struct ccci_header *hdr;
	struct sk_buff *skb;
	int ret;

	if (count < sizeof(*hdr) || count > CLDMA_BUF_SIZE)
		return -EINVAL;
	/* The modem needs files to finish the handshake, but no speech. */
	if (id != CCCI_FILES && !READ_ONCE(ccci->ready))
		return -ENETDOWN;
	skb = alloc_skb(count, GFP_KERNEL);
	if (!skb)
		return -ENOMEM;
	if (copy_from_user(skb_put(skb, count), buf, count)) {
		ret = -EFAULT;
		goto free;
	}
	/* The channel and the sequence number are not the caller's. */
	hdr = (struct ccci_header *)skb->data;
	hdr->channel = cpu_to_le16(ccci_services[id].tx);
	if (id == CCCI_FILES) {
		hdr->data[1] = cpu_to_le32(count);
		if (le32_to_cpu(hdr->reserved) >= CCCI_FS_SLOTS ||
		    count < sizeof(*hdr) + 4) {
			ret = -EINVAL;
			goto free;
		}
	}

	while ((ret = cldma_send(&ccci->cldma, ccci_services[id].txq, skb)) ==
	       -ENOSPC) {
		if (file->f_flags & O_NONBLOCK) {
			ret = -EAGAIN;
			goto free;
		}
		ret = wait_event_interruptible(ccci->wait,
					       ccci_service_writable(service));
		if (ret)
			goto free;
	}
	if (ret)
		goto free;
	if (id == CCCI_FILES)
		WRITE_ONCE(ccci->files_active, true);
	return count;
free:
	kfree_skb(skb);
	return ret;
}

static __poll_t ccci_service_poll(struct file *file, poll_table *wait)
{
	struct ccci_service *service = ccci_service(file);
	__poll_t mask = 0;

	poll_wait(file, &service->ccci->wait, wait);
	if (ccci_service_readable(service))
		mask |= EPOLLIN | EPOLLRDNORM;
	if (ccci_service_writable(service))
		mask |= EPOLLOUT | EPOLLWRNORM;
	return mask;
}

static const struct file_operations ccci_service_fops = {
	.owner = THIS_MODULE,
	.open = ccci_service_open,
	.release = ccci_service_release,
	.read = ccci_service_read,
	.write = ccci_service_write,
	.poll = ccci_service_poll,
};

/* Remote procedure calls */

static void ccci_rpc_put(u8 *out, size_t *off, s32 value)
{
	put_unaligned_le32(sizeof(value), out + *off);
	put_unaligned_le32(value, out + *off + 4);
	*off += 8;
}

/* vendor port_rpc.c get_eint_attr_DTSVal() */
static int ccci_rpc_sim_eint(const struct md1_sim *sim, const u8 *name,
			     u32 name_len, u32 type, s32 *value)
{
	size_t len = strnlen(name, name_len);
	char node[] = "MD1_SIM0_HOT_PLUG_EINT";
	unsigned int i;

	if (type >= MD1_SIM_ATTRS)
		return RPC_ERR_TYPE;
	for (i = 0; i < MD1_SIMS; i++) {
		node[7] = '1' + i;
		if (!sim[i].present || len != strlen(node) ||
		    memcmp(name, node, len))
			continue;
		if (!(sim[i].valid & BIT(type)))
			return RPC_ERR_TYPE;
		*value = sim[i].value[type];
		return 0;
	}
	return RPC_ERR_NAME;
}

/*
 * Answer one request: vendor port_rpc.c ccci_rpc_work_helper().  @out holds
 * RPC_REPLY_MAX bytes.  Returns the length of the reply, header included, or
 * -EINVAL for a request too broken to answer.
 */
static int ccci_rpc_reply(const struct md1_sim *sim, const u8 *req, size_t len,
			  u8 *out)
{
	const size_t params = sizeof(struct ccci_header) + 8;
	const struct ccci_header *hdr = (const struct ccci_header *)req;
	const u8 *arg[RPC_MAX_ARGS];
	u32 arg_len[RPC_MAX_ARGS];
	size_t off = params;
	u32 op, count, i;
	s32 value = 0;
	int ret;

	if (len < params || len > params + RPC_MAX_PARAMS)
		return -EINVAL;
	op = get_unaligned_le32(req + sizeof(*hdr));
	count = get_unaligned_le32(req + sizeof(*hdr) + 4);
	if (le32_to_cpu(hdr->reserved) > RPC_MAX_SLOT || count > RPC_MAX_ARGS)
		return -EINVAL;
	for (i = 0; i < count; i++) {
		if (off > len || len - off < 4)
			return -EINVAL;
		arg_len[i] = get_unaligned_le32(req + off);
		off += 4;
		if (arg_len[i] > len - off)
			return -EINVAL;
		arg[i] = req + off;
		off += ALIGN(arg_len[i], 4);
	}

	off = params;
	switch (op) {
	case RPC_SIM_EINT:
		if (count < 3 || !arg_len[0] || arg_len[2] < 4)
			ret = RPC_ERR_PARAM;
		else
			ret = ccci_rpc_sim_eint(sim, arg[0], arg_len[0],
						get_unaligned_le32(arg[2]),
						&value);
		ccci_rpc_put(out, &off, ret);
		ccci_rpc_put(out, &off, ret ?: value);
		count = 2;
		break;
	case RPC_USIM2NFC:
		/* There is no NFC controller to tell: say yes to it. */
		ret = count == 1 && arg_len[0] ? 0 : RPC_ERR_PARAM;
		ccci_rpc_put(out, &off, ret);
		if (ret) {
			ccci_rpc_put(out, &off, ret);
		} else {
			put_unaligned_le32(1, out + off);
			put_unaligned_le32(arg[0][0], out + off + 4);
			off += 8;
		}
		count = 2;
		break;
	default:
		ccci_rpc_put(out, &off, RPC_ERR_NO_OP);
		count = 1;
		break;
	}

	memcpy(out, hdr, sizeof(*hdr));
	put_unaligned_le32(op | RPC_REPLY, out + sizeof(*hdr));
	put_unaligned_le32(count, out + sizeof(*hdr) + 4);
	return off;
}

static void ccci_rpc_rx(struct ccci *ccci, const struct sk_buff *req)
{
	struct sk_buff *skb = alloc_skb(RPC_REPLY_MAX, GFP_ATOMIC);
	struct ccci_header *hdr;
	int ret;

	if (!skb)
		return;
	ret = ccci_rpc_reply(ccci->sim, req->data, req->len, skb->data);
	if (ret < 0) {
		dev_warn_ratelimited(ccci->dev, "bad RPC request\n");
		goto free;
	}
	dev_dbg(ccci->dev, "RPC %#x\n", get_unaligned_le32(req->data + sizeof(*hdr)));
	hdr = skb_put(skb, ret);
	hdr->data[1] = cpu_to_le32(ret);
	hdr->channel = cpu_to_le16(CCCI_RPC_TX);
	ret = cldma_send(&ccci->cldma, CCCI_PORT_QUEUE, skb);
	if (!ret)
		return;
	dev_warn_ratelimited(ccci->dev, "RPC reply not sent: %d\n", ret);
free:
	kfree_skb(skb);
}

/* Network links: raw IP packets, one per PDN connection */

static int ccci_net_open(struct net_device *dev)
{
	netif_start_queue(dev);
	return 0;
}

static int ccci_net_stop(struct net_device *dev)
{
	netif_stop_queue(dev);
	return 0;
}

static netdev_tx_t ccci_net_xmit(struct sk_buff *skb, struct net_device *dev)
{
	struct ccci_link *link = wwan_netdev_drvpriv(dev);
	unsigned int len = skb->len;
	int ret;

	if (skb_cow_head(skb, sizeof(struct ccci_header)))
		goto drop;
	ccci_push_header(skb, ccci_links[link->id].tx);
	ret = cldma_send(&link->ccci->cldma, ccci_links[link->id].txq, skb);
	if (!ret) {
		dev_sw_netstats_tx_add(dev, 1, len);
		return NETDEV_TX_OK;
	}
	if (ret == -ENOSPC) {
		skb_pull(skb, sizeof(struct ccci_header));
		return NETDEV_TX_BUSY;
	}
drop:
	dev_core_stats_tx_dropped_inc(dev);
	dev_kfree_skb_any(skb);
	return NETDEV_TX_OK;
}

static const struct net_device_ops ccci_net_ops = {
	.ndo_open = ccci_net_open,
	.ndo_stop = ccci_net_stop,
	.ndo_start_xmit = ccci_net_xmit,
};

static void ccci_net_setup(struct net_device *dev)
{
	dev->netdev_ops = &ccci_net_ops;
	dev->type = ARPHRD_NONE;
	dev->flags = IFF_POINTOPOINT | IFF_NOARP;
	dev->mtu = ETH_DATA_LEN;
	dev->min_mtu = ETH_MIN_MTU;
	dev->max_mtu = ETH_DATA_LEN;
	dev->tx_queue_len = DEFAULT_TX_QUEUE_LEN;
	dev->needed_headroom = sizeof(struct ccci_header);
	dev->needs_free_netdev = true;
	dev->pcpu_stat_type = NETDEV_PCPU_STAT_TSTATS;
}

static int ccci_net_newlink(void *ctx, struct net_device *dev, u32 id,
			    struct netlink_ext_ack *extack)
{
	struct ccci_link *link = wwan_netdev_drvpriv(dev);
	struct ccci *ccci = ctx;
	int ret;

	if (id >= CCCI_LINKS) {
		NL_SET_ERR_MSG(extack, "link id out of range");
		return -EINVAL;
	}
	if (rtnl_dereference(ccci->link[id]))
		return -EBUSY;
	link->ccci = ccci;
	link->id = id;
	ret = register_netdevice(dev);
	if (!ret)
		rcu_assign_pointer(ccci->link[id], dev);
	return ret;
}

static void ccci_net_dellink(void *ctx, struct net_device *dev,
			     struct list_head *head)
{
	struct ccci_link *link = wwan_netdev_drvpriv(dev);

	RCU_INIT_POINTER(link->ccci->link[link->id], NULL);
	unregister_netdevice_queue(dev, head);
}

static const struct wwan_ops ccci_wwan_ops = {
	.priv_size = sizeof(struct ccci_link),
	.setup = ccci_net_setup,
	.newlink = ccci_net_newlink,
	.dellink = ccci_net_dellink,
};

static bool ccci_net_rx(struct ccci *ccci, unsigned int channel,
			struct sk_buff *skb, struct napi_struct *napi)
{
	struct net_device *dev;
	unsigned int i;

	for (i = 0; i < CCCI_LINKS; i++)
		if (ccci_links[i].rx == channel)
			break;
	if (i == CCCI_LINKS)
		return false;

	rcu_read_lock();
	dev = rcu_dereference(ccci->link[i]);
	if (dev && netif_running(dev) && skb->len > sizeof(struct ccci_header)) {
		skb_pull(skb, sizeof(struct ccci_header));
		skb->dev = dev;
		skb->protocol = ip_tunnel_parse_protocol(skb);
		skb_reset_mac_header(skb);
		dev_sw_netstats_rx_add(dev, skb->len);
		napi_gro_receive(napi, skb);
		skb = NULL;
	}
	rcu_read_unlock();
	kfree_skb(skb);
	return true;
}

static void ccci_tx_flow(void *ctx, unsigned int q, bool on)
{
	struct ccci *ccci = ctx;
	struct net_device *dev;
	unsigned int i;

	assign_bit(q, &ccci->full, !on);
	if (on)
		wake_up(&ccci->wait);

	if (q == CCCI_PORT_QUEUE) {
		/* Pairs with ccci_ready(). */
		struct wwan_port *at = smp_load_acquire(&ccci->at);

		if (at && on)
			wwan_port_txon(at);
		else if (at)
			wwan_port_txoff(at);
		return;
	}

	rcu_read_lock();
	for (i = 0; i < CCCI_LINKS; i++) {
		dev = rcu_dereference(ccci->link[i]);
		if (!dev || ccci_links[i].txq != q)
			continue;
		if (on)
			netif_wake_queue(dev);
		else
			netif_stop_queue(dev);
	}
	rcu_read_unlock();
}

static void ccci_rx(void *ctx, struct sk_buff *skb, struct napi_struct *napi)
{
	struct ccci *ccci = ctx;
	struct wwan_port *at;
	unsigned int channel;

	if (skb->len < sizeof(struct ccci_header)) {
		dev_warn_ratelimited(ccci->dev, "short packet\n");
		kfree_skb(skb);
		return;
	}
	channel = le16_to_cpu(((struct ccci_header *)skb->data)->channel);
	switch (channel) {
	case CCCI_CONTROL_RX:
		ccci_control_rx(ccci, skb);
		return;
	case CCCI_FS_RX:
		ccci_service_rx(ccci, CCCI_FILES, skb);
		return;
	case CCCI_SPEECH_RX:
		ccci_service_rx(ccci, CCCI_SPEECH, skb);
		return;
	case CCCI_RPC_RX:
		ccci_rpc_rx(ccci, skb);
		break;
	case CCCI_AT_RX:
		/* Pairs with ccci_ready(). */
		at = smp_load_acquire(&ccci->at);
		if (!at)
			break;
		skb_pull(skb, sizeof(struct ccci_header));
		wwan_port_rx(at, skb);
		return;
	default:
		if (ccci_net_rx(ccci, channel, skb, napi))
			return;
		/* Logs, IMS, ...: nothing here listens to them. */
		dev_dbg(ccci->dev, "packet on channel %u dropped\n", channel);
		break;
	}
	kfree_skb(skb);
}

static const struct cldma_ops ccci_cldma_ops = {
	.tx_prepare = ccci_tx_prepare,
	.tx_flow = ccci_tx_flow,
	.rx = ccci_rx,
};

/**
 * ccci_start() - start the queues for the handshake
 * @ccci: the modem link
 *
 * Return: 0 or a negative error.
 */
int ccci_start(struct ccci *ccci)
{
	ccci->ready = false;
	ccci->full = 0;
	memset(ccci->tx_seq, 0, sizeof(ccci->tx_seq));
	return cldma_start(&ccci->cldma);
}

/**
 * ccci_ready() - handshake 2 is done: offer the AT port and the network links
 * @ccci: the modem link
 *
 * Return: 0 or a negative error, and then ccci_stop() cleans up.
 */
int ccci_ready(struct ccci *ccci)
{
	struct wwan_port_caps caps = {
		.frag_len = SIZE_MAX,
		.headroom_len = sizeof(struct ccci_header),
	};
	struct wwan_port *at;
	int ret;

	WRITE_ONCE(ccci->ready, true);
	ret = wwan_register_ops(ccci->dev, &ccci_wwan_ops, ccci, 0);
	if (ret)
		return ret;
	ccci->wwan = true;

	at = wwan_create_port(ccci->dev, WWAN_PORT_AT, &ccci_at_ops, &caps, ccci);
	if (IS_ERR(at))
		return PTR_ERR(at);
	/* The port is complete before the queues use it. */
	smp_store_release(&ccci->at, at);
	return 0;
}

/**
 * ccci_stop() - stop the queues and withdraw the ports
 * @ccci: the modem link
 *
 * Return: 0, or -EBUSY if the queues may still be active.
 */
int ccci_stop(struct ccci *ccci)
{
	int ret = cldma_stop(&ccci->cldma);
	unsigned int i;

	WRITE_ONCE(ccci->ready, false);
	if (ccci->at)
		wwan_remove_port(ccci->at);
	ccci->at = NULL;
	if (ccci->wwan)
		wwan_unregister_ops(ccci->dev);
	ccci->wwan = false;
	skb_queue_purge(&ccci->control);
	ccci->full = 0;
	for (i = 0; i < CCCI_SERVICES; i++) {
		skb_queue_purge(&ccci->service[i].rx);
		set_bit(CCCI_SERVICE_RESET, &ccci->service[i].flags);
	}
	wake_up(&ccci->wait);
	return ret;
}

static void ccci_service_deregister(void *data)
{
	struct ccci_service *service = data;

	misc_deregister(&service->misc);
}

static int ccci_service_register(struct ccci *ccci, unsigned int id)
{
	struct ccci_service *service = &ccci->service[id];
	int ret;

	service->ccci = ccci;
	service->misc.minor = MISC_DYNAMIC_MINOR;
	service->misc.name = ccci_services[id].name;
	service->misc.fops = &ccci_service_fops;
	service->misc.parent = ccci->dev;
	service->misc.mode = 0600;
	ret = misc_register(&service->misc);
	if (ret)
		return ret;
	return devm_add_action_or_reset(ccci->dev, ccci_service_deregister,
					service);
}

/**
 * ccci_init() - one-time setup, undone with the device
 * @ccci: the modem link, with @dev, @sim and the resources of @cldma set
 *
 * Return: 0 or a negative error.
 */
int ccci_init(struct ccci *ccci)
{
	unsigned int i;
	int ret;

	skb_queue_head_init(&ccci->control);
	for (i = 0; i < CCCI_SERVICES; i++)
		skb_queue_head_init(&ccci->service[i].rx);
	init_waitqueue_head(&ccci->wait);
	ccci->cldma.dev = ccci->dev;
	ccci->cldma.ops = &ccci_cldma_ops;
	ccci->cldma.ctx = ccci;
	ret = cldma_init(&ccci->cldma);
	if (ret)
		return ret;

	for (i = 0; i < CCCI_SERVICES; i++) {
		ret = ccci_service_register(ccci, i);
		if (ret)
			return ret;
	}
	return 0;
}
