// SPDX-License-Identifier: GPL-2.0
/*
 * AF_QCONCRPC - rpmsg transport bridge.
 *
 * Carries ONC RPC (Sun RPC) CALL/REPLY messages between the QCONCRPC socket
 * family (af_qconcrpc.c) and the Qualcomm modem over rpmsg. Each wire packet
 * is a fixed 24-byte big-endian qconcrpc_hdr immediately followed by the
 * opaque RPC body.
 *
 * The module entry points (module_init/exit, MODULE_LICENSE) live in
 * af_qconcrpc.c; this file only provides the transport helpers declared in
 * qconcrpc.h and is linked into the same module.
 */

#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/rpmsg.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <net/sock.h>

#include "qconcrpc.h"

/*
 * The currently bound transport channel, set in probe() and cleared in
 * remove(). NULL when no channel is available. Protected by qconcrpc_tx_lock
 * on the send/probe/remove paths; read locklessly via READ_ONCE() in
 * qconcrpc_transport_ready().
 */
static struct rpmsg_device *qconcrpc_rpdev;

/*
 * Serialises qconcrpc_send_skb() against probe()/remove() updating
 * qconcrpc_rpdev. rpmsg_send() may sleep, so this must be a mutex (held
 * across the whole send), not a spinlock.
 */
static DEFINE_MUTEX(qconcrpc_tx_lock);

/*
 * Inbound message handler. Invoked by the rpmsg backend (qcom_smd) from its
 * edge IRQ handler in hardirq context, so this path must not sleep: skb
 * allocation uses GFP_ATOMIC and no mutex is taken.
 *
 * The @data buffer is only valid for the duration of this call, so the body
 * is copied into a freshly allocated skb before delivery.
 */
static int qconcrpc_rx_cb(struct rpmsg_device *rpdev, void *data, int len,
			  void *priv, u32 src)
{
	const struct qconcrpc_hdr *hdr = data;
	struct sk_buff *skb;
	const void *body;
	int bodylen;
	struct sock *sk;
	u32 type;

	/* Drop runts that cannot even hold the fixed header. */
	if (len < QCONCRPC_HDR_SIZE)
		return 0;

	type = ntohl(hdr->type);
	body = (const u8 *)data + QCONCRPC_HDR_SIZE;
	bodylen = len - QCONCRPC_HDR_SIZE;

	/* Route by message type; the lookup helpers raise the sock refcount. */
	if (type == QCONCRPC_CALL)
		sk = qconcrpc_lookup_prog(ntohl(hdr->prog), ntohl(hdr->vers));
	else if (type == QCONCRPC_REPLY)
		sk = qconcrpc_consume_xid(ntohl(hdr->xid));
	else
		return 0;

	/* No socket is interested in this message; drop it. */
	if (!sk)
		return 0;

	skb = alloc_skb(bodylen, GFP_ATOMIC);
	if (!skb) {
		/* Delivery never ran, so release the lookup reference here. */
		sock_put(sk);
		return -ENOMEM;
	}

	/* Copy the body out of the transient rpmsg buffer. */
	skb_put_data(skb, body, bodylen);

	/* Preserve the header (xid/prog/vers/proc) for recvmsg(). */
	memcpy(&QCONCRPC_SKB_CB(skb)->hdr, hdr, QCONCRPC_HDR_SIZE);

	/* Consumes both the sock reference and the skb. */
	qconcrpc_deliver_skb(sk, skb);

	return 0;
}

int qconcrpc_send_skb(struct sk_buff *skb)
{
	struct qconcrpc_hdr hdr;
	int ret;

	/*
	 * Snapshot the staged header before skb_push(); skb->cb is not touched
	 * by skb_push(), but copying first keeps the ordering obviously safe.
	 */
	hdr = QCONCRPC_SKB_CB(skb)->hdr;

	mutex_lock(&qconcrpc_tx_lock);

	if (!qconcrpc_rpdev) {
		mutex_unlock(&qconcrpc_tx_lock);
		kfree_skb(skb);
		return -ENXIO;
	}

	/* Prepend the 24-byte header into the headroom the af layer reserved. */
	skb_push(skb, QCONCRPC_HDR_SIZE);
	memcpy(skb->data, &hdr, QCONCRPC_HDR_SIZE);

	ret = rpmsg_send(qconcrpc_rpdev->ept, skb->data, skb->len);

	mutex_unlock(&qconcrpc_tx_lock);

	kfree_skb(skb);

	return ret;
}

bool qconcrpc_transport_ready(void)
{
	return READ_ONCE(qconcrpc_rpdev);
}

static int qconcrpc_rpmsg_probe(struct rpmsg_device *rpdev)
{
	mutex_lock(&qconcrpc_tx_lock);
	qconcrpc_rpdev = rpdev;
	mutex_unlock(&qconcrpc_tx_lock);

	dev_info(&rpdev->dev, "qconcrpc transport channel ready (src 0x%x -> dst 0x%x)\n",
		 rpdev->src, rpdev->dst);

	return 0;
}

static void qconcrpc_rpmsg_remove(struct rpmsg_device *rpdev)
{
	mutex_lock(&qconcrpc_tx_lock);
	if (qconcrpc_rpdev == rpdev)
		qconcrpc_rpdev = NULL;
	mutex_unlock(&qconcrpc_tx_lock);
}

static struct rpmsg_device_id qconcrpc_rpmsg_id_table[] = {
	{ .name = QCONCRPC_CHANNEL_NAME },
	{ /* sentinel */ },
};
MODULE_DEVICE_TABLE(rpmsg, qconcrpc_rpmsg_id_table);

static struct rpmsg_driver qconcrpc_rpmsg_drv = {
	.drv.name	= "qconcrpc",
	.id_table	= qconcrpc_rpmsg_id_table,
	.probe		= qconcrpc_rpmsg_probe,
	.remove		= qconcrpc_rpmsg_remove,
	.callback	= qconcrpc_rx_cb,
};

int qconcrpc_transport_init(void)
{
	return register_rpmsg_driver(&qconcrpc_rpmsg_drv);
}

void qconcrpc_transport_exit(void)
{
	unregister_rpmsg_driver(&qconcrpc_rpmsg_drv);
}
