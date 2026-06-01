// SPDX-License-Identifier: GPL-2.0
/*
 * AF_QCONCRPC - ONC RPC (Sun RPC) over Qualcomm rpmsg.
 *
 * Socket-family core. A datagram socket is bound to an ONC RPC
 * (program, version) pair. On transmit the payload carries a leading
 * big-endian procedure number followed by the procedure arguments; the
 * 24-byte RPC header is built here and prepended by the rpmsg transport.
 * On receive the transport stashes the parsed header in the skb control
 * block and routes the skb to the owning socket (by xid for a REPLY, by
 * program/version for a CALL).
 */
#include <linux/hashtable.h>
#include <linux/idr.h>
#include <linux/module.h>
#include <linux/net.h>
#include <linux/rcupdate.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/socket.h>
#include <linux/spinlock.h>

#include <net/sock.h>

#include "qconcrpc.h"

/*
 * struct qconcrpc_xid - one outstanding CALL awaiting its REPLY.
 * @node:	linkage in the owning socket's qs->xids list.
 * @xid:	transaction id allocated for the CALL.
 */
struct qconcrpc_xid {
	struct list_head	node;
	u32			xid;
};

/* (prog, vers) routing table for inbound CALLs. */
static DEFINE_HASHTABLE(qconcrpc_prog_ht, 8);
static DEFINE_SPINLOCK(qconcrpc_prog_lock);

/* xid -> sock table for routing inbound replies. */
static DEFINE_IDR(qconcrpc_xid_idr);
static DEFINE_SPINLOCK(qconcrpc_xid_lock);

static u32 qconcrpc_prog_key(u32 prog, u32 vers)
{
	return prog ^ vers;
}

/*
 * Route an inbound CALL to the socket bound to (prog, vers).
 *
 * Runs from the rpmsg rx callback (hardirq context). Returns the matching
 * sock with its refcount raised, or NULL. The caller releases the reference
 * with sock_put() or hands it to qconcrpc_deliver_skb().
 */
struct sock *qconcrpc_lookup_prog(u32 prog, u32 vers)
{
	struct qconcrpc_sock *qs;
	struct sock *sk = NULL;
	u32 key = qconcrpc_prog_key(prog, vers);

	rcu_read_lock();
	hash_for_each_possible_rcu(qconcrpc_prog_ht, qs, hash_node, key) {
		if (qs->prog == prog && qs->vers == vers) {
			sk = &qs->sk;
			sock_hold(sk);
			break;
		}
	}
	rcu_read_unlock();

	return sk;
}

/*
 * Route an inbound REPLY to the socket that issued @xid.
 *
 * Runs from the rpmsg rx callback (hardirq context). Removes the xid from
 * the global table and from the owning socket's outstanding list, and
 * returns that sock with its refcount raised, or NULL.
 */
struct sock *qconcrpc_consume_xid(u32 xid)
{
	struct qconcrpc_sock *qs;
	struct qconcrpc_xid *cur;
	struct sock *sk;
	unsigned long flags;

	spin_lock_irqsave(&qconcrpc_xid_lock, flags);
	sk = idr_remove(&qconcrpc_xid_idr, xid);
	if (sk)
		sock_hold(sk);
	spin_unlock_irqrestore(&qconcrpc_xid_lock, flags);

	if (!sk)
		return NULL;

	qs = qconcrpc_sk(sk);
	spin_lock_irqsave(&qs->xid_lock, flags);
	list_for_each_entry(cur, &qs->xids, node) {
		if (cur->xid == xid) {
			list_del(&cur->node);
			kfree(cur);
			break;
		}
	}
	spin_unlock_irqrestore(&qs->xid_lock, flags);

	return sk;
}

/*
 * Enqueue @skb (header already stripped) onto @sk's receive queue.
 *
 * Consumes the reference taken by the lookup helpers. Safe to call from
 * atomic context. sock_queue_rcv_skb() does not free on error, so do that
 * here. Returns 0 or a negative errno.
 */
int qconcrpc_deliver_skb(struct sock *sk, struct sk_buff *skb)
{
	int err = sock_queue_rcv_skb(sk, skb);

	if (err)
		kfree_skb(skb);
	sock_put(sk);

	return err;
}

static int qconcrpc_bind(struct socket *sock, struct sockaddr *saddr, int len)
{
	DECLARE_SOCKADDR(struct sockaddr_qconcrpc *, addr, saddr);
	struct qconcrpc_sock *qs = qconcrpc_sk(sock->sk);
	struct qconcrpc_sock *other;
	struct sock *sk = sock->sk;
	u32 key;
	int rc = 0;

	if (len != sizeof(*addr) || addr->sq_family != AF_QCONCRPC)
		return -EINVAL;

	key = qconcrpc_prog_key(addr->sq_prog, addr->sq_vers);

	lock_sock(sk);

	if (qs->bound) {
		rc = -EINVAL;
		goto out;
	}

	spin_lock(&qconcrpc_prog_lock);
	hash_for_each_possible(qconcrpc_prog_ht, other, hash_node, key) {
		if (other->prog == addr->sq_prog &&
		    other->vers == addr->sq_vers) {
			rc = -EADDRINUSE;
			break;
		}
	}
	if (!rc) {
		qs->prog = addr->sq_prog;
		qs->vers = addr->sq_vers;
		qs->bound = true;
		hash_add_rcu(qconcrpc_prog_ht, &qs->hash_node, key);
	}
	spin_unlock(&qconcrpc_prog_lock);

out:
	release_sock(sk);

	return rc;
}

static int qconcrpc_connect(struct socket *sock, struct sockaddr *saddr,
			    int len, int flags)
{
	DECLARE_SOCKADDR(struct sockaddr_qconcrpc *, addr, saddr);
	struct qconcrpc_sock *qs = qconcrpc_sk(sock->sk);
	struct sock *sk = sock->sk;

	if (len != sizeof(*addr) || addr->sq_family != AF_QCONCRPC)
		return -EINVAL;

	lock_sock(sk);
	qs->prog = addr->sq_prog;
	qs->vers = addr->sq_vers;
	sock->state = SS_CONNECTED;
	release_sock(sk);

	return 0;
}

static int qconcrpc_getname(struct socket *sock, struct sockaddr *saddr,
			    int peer)
{
	struct qconcrpc_sock *qs = qconcrpc_sk(sock->sk);
	struct sockaddr_qconcrpc addr = {};
	struct sock *sk = sock->sk;

	lock_sock(sk);
	addr.sq_family = AF_QCONCRPC;
	addr.sq_prog = qs->prog;
	addr.sq_vers = qs->vers;
	release_sock(sk);

	memcpy(saddr, &addr, sizeof(addr));

	return sizeof(addr);
}

static int qconcrpc_sendmsg(struct socket *sock, struct msghdr *msg,
			    size_t len)
{
	DECLARE_SOCKADDR(struct sockaddr_qconcrpc *, addr, msg->msg_name);
	struct qconcrpc_sock *qs = qconcrpc_sk(sock->sk);
	struct sock *sk = sock->sk;
	struct qconcrpc_skb_cb *cb;
	struct qconcrpc_xid *xnode;
	struct sk_buff *skb;
	unsigned long flags;
	size_t bodylen;
	__be32 beproc;
	u32 prog, vers;
	int xid;
	int rc;

	if (len < sizeof(beproc))
		return -EINVAL;

	lock_sock(sk);

	if (addr) {
		if (msg->msg_namelen != sizeof(*addr) ||
		    addr->sq_family != AF_QCONCRPC) {
			rc = -EINVAL;
			goto out;
		}
		prog = addr->sq_prog;
		vers = addr->sq_vers;
	} else if (sock->state == SS_CONNECTED) {
		prog = qs->prog;
		vers = qs->vers;
	} else {
		rc = -EDESTADDRREQ;
		goto out;
	}

	if (!qconcrpc_transport_ready()) {
		rc = -ENETDOWN;
		goto out;
	}

	/* Pop the leading big-endian procedure number off the payload. */
	if (memcpy_from_msg(&beproc, msg, sizeof(beproc))) {
		rc = -EFAULT;
		goto out;
	}

	bodylen = len - sizeof(beproc);

	skb = alloc_skb(QCONCRPC_HDR_SIZE + bodylen, GFP_KERNEL);
	if (!skb) {
		rc = -ENOMEM;
		goto out;
	}
	skb_reserve(skb, QCONCRPC_HDR_SIZE);

	if (bodylen) {
		rc = memcpy_from_msg(skb_put(skb, bodylen), msg, bodylen);
		if (rc) {
			kfree_skb(skb);
			goto out;
		}
	}

	xnode = kmalloc(sizeof(*xnode), GFP_KERNEL);
	if (!xnode) {
		kfree_skb(skb);
		rc = -ENOMEM;
		goto out;
	}

	/* Allocate the transaction id and record the routing state. The IDR is
	 * also touched from hardirq context (qconcrpc_consume_xid), so the lock
	 * is irq-safe and the allocation must not sleep.
	 */
	spin_lock_irqsave(&qconcrpc_xid_lock, flags);
	xid = idr_alloc_cyclic(&qconcrpc_xid_idr, sk, 1, 0, GFP_ATOMIC);
	spin_unlock_irqrestore(&qconcrpc_xid_lock, flags);
	if (xid < 0) {
		kfree(xnode);
		kfree_skb(skb);
		rc = xid;
		goto out;
	}

	xnode->xid = xid;
	spin_lock_irqsave(&qs->xid_lock, flags);
	list_add_tail(&xnode->node, &qs->xids);
	spin_unlock_irqrestore(&qs->xid_lock, flags);

	cb = QCONCRPC_SKB_CB(skb);
	cb->hdr.xid = htonl(xid);
	cb->hdr.type = htonl(QCONCRPC_CALL);
	cb->hdr.rpcvers = htonl(QCONCRPC_RPC_VERSION);
	cb->hdr.prog = htonl(prog);
	cb->hdr.vers = htonl(vers);
	cb->hdr.proc = beproc;

	rc = qconcrpc_send_skb(skb);
	if (rc) {
		/* qconcrpc_send_skb() consumed the skb; undo the routing. */
		spin_lock_irqsave(&qs->xid_lock, flags);
		list_del(&xnode->node);
		spin_unlock_irqrestore(&qs->xid_lock, flags);

		spin_lock_irqsave(&qconcrpc_xid_lock, flags);
		idr_remove(&qconcrpc_xid_idr, xid);
		spin_unlock_irqrestore(&qconcrpc_xid_lock, flags);

		kfree(xnode);
		goto out;
	}

	rc = len;

out:
	release_sock(sk);

	return rc;
}

static int qconcrpc_recvmsg(struct socket *sock, struct msghdr *msg,
			    size_t len, int flags)
{
	DECLARE_SOCKADDR(struct sockaddr_qconcrpc *, addr, msg->msg_name);
	struct sock *sk = sock->sk;
	struct qconcrpc_skb_cb *cb;
	struct sk_buff *skb;
	int copied;
	int rc;

	skb = skb_recv_datagram(sk, flags, &rc);
	if (!skb)
		return rc;

	cb = QCONCRPC_SKB_CB(skb);

	copied = skb->len;
	if (copied > len) {
		copied = len;
		msg->msg_flags |= MSG_TRUNC;
	}

	rc = skb_copy_datagram_msg(skb, 0, msg, copied);
	if (rc < 0)
		goto out;

	if (flags & MSG_TRUNC)
		rc = skb->len;
	else
		rc = copied;

	if (addr) {
		memset(addr, 0, sizeof(*addr));
		addr->sq_family = AF_QCONCRPC;
		addr->sq_prog = ntohl(cb->hdr.prog);
		addr->sq_vers = ntohl(cb->hdr.vers);
		msg->msg_namelen = sizeof(*addr);
	}

out:
	skb_free_datagram(sk, skb);

	return rc;
}

static int qconcrpc_release(struct socket *sock)
{
	struct sock *sk = sock->sk;
	struct qconcrpc_xid *cur, *tmp;
	struct qconcrpc_sock *qs;
	unsigned long flags;

	if (!sk)
		return 0;

	lock_sock(sk);

	qs = qconcrpc_sk(sk);

	if (qs->bound) {
		spin_lock(&qconcrpc_prog_lock);
		hash_del_rcu(&qs->hash_node);
		spin_unlock(&qconcrpc_prog_lock);
		qs->bound = false;
		/* Wait for in-flight RCU lookups before the sock can be freed. */
		synchronize_rcu();
	}

	/* Drop every outstanding xid so a late REPLY cannot reach us. */
	spin_lock_irqsave(&qs->xid_lock, flags);
	list_for_each_entry_safe(cur, tmp, &qs->xids, node) {
		spin_lock(&qconcrpc_xid_lock);
		idr_remove(&qconcrpc_xid_idr, cur->xid);
		spin_unlock(&qconcrpc_xid_lock);
		list_del(&cur->node);
		kfree(cur);
	}
	spin_unlock_irqrestore(&qs->xid_lock, flags);

	sk->sk_shutdown = SHUTDOWN_MASK;
	if (!sock_flag(sk, SOCK_DEAD))
		sk->sk_state_change(sk);

	sock_set_flag(sk, SOCK_DEAD);
	sock_orphan(sk);
	sock->sk = NULL;

	skb_queue_purge(&sk->sk_receive_queue);

	release_sock(sk);
	sock_put(sk);

	return 0;
}

static int qconcrpc_ioctl(struct socket *sock, unsigned int cmd,
			  unsigned long arg)
{
	return -ENOIOCTLCMD;
}

static const struct proto_ops qconcrpc_proto_ops = {
	.family		= PF_QCONCRPC,
	.owner		= THIS_MODULE,
	.release	= qconcrpc_release,
	.bind		= qconcrpc_bind,
	.connect	= qconcrpc_connect,
	.socketpair	= sock_no_socketpair,
	.accept		= sock_no_accept,
	.getname	= qconcrpc_getname,
	.poll		= datagram_poll,
	.ioctl		= qconcrpc_ioctl,
	.listen		= sock_no_listen,
	.shutdown	= sock_no_shutdown,
	.sendmsg	= qconcrpc_sendmsg,
	.recvmsg	= qconcrpc_recvmsg,
	.mmap		= sock_no_mmap,
};

static struct proto qconcrpc_proto = {
	.name		= "QCONCRPC",
	.owner		= THIS_MODULE,
	.obj_size	= sizeof(struct qconcrpc_sock),
};

static int qconcrpc_create(struct net *net, struct socket *sock,
			   int protocol, int kern)
{
	struct qconcrpc_sock *qs;
	struct sock *sk;

	if (sock->type != SOCK_DGRAM)
		return -ESOCKTNOSUPPORT;

	sk = sk_alloc(net, AF_QCONCRPC, GFP_KERNEL, &qconcrpc_proto, kern);
	if (!sk)
		return -ENOMEM;

	sock_init_data(sock, sk);
	sock->ops = &qconcrpc_proto_ops;

	qs = qconcrpc_sk(sk);
	qs->prog = 0;
	qs->vers = 0;
	qs->bound = false;
	INIT_LIST_HEAD(&qs->xids);
	spin_lock_init(&qs->xid_lock);

	return 0;
}

static const struct net_proto_family qconcrpc_family = {
	.owner	= THIS_MODULE,
	.family	= AF_QCONCRPC,
	.create	= qconcrpc_create,
};

/*
 * Verbose probe / NEW_SERVER trace toggle. Default 0 (quiet); flip via
 *   /sys/module/qconcrpc/parameters/debug
 * or qconcrpc.debug=1 on the kernel cmdline. Used by qconcrpc_dbg() in
 * net/qconcrpc/qconcrpc.h to gate the bring-up "msm7x30-status:" and
 * "qconcrpc:" pr_info trail.
 */
int qconcrpc_debug;
EXPORT_SYMBOL_GPL(qconcrpc_debug);
module_param_named(debug, qconcrpc_debug, int, 0644);
MODULE_PARM_DESC(debug,
		 "Verbose probe + NEW_SERVER trace (default 0; set 1 via /sys/module/qconcrpc/parameters/debug or qconcrpc.debug=1 cmdline)");

static int __init qconcrpc_init(void)
{
	int rc;

	qconcrpc_dbg("qconcrpc: init enter\n");

	rc = proto_register(&qconcrpc_proto, 1);
	qconcrpc_dbg("qconcrpc: proto_register returned %d\n", rc);
	if (rc)
		return rc;

	rc = sock_register(&qconcrpc_family);
	qconcrpc_dbg("qconcrpc: sock_register returned %d (family=%d)\n",
		     rc, AF_QCONCRPC);
	if (rc)
		goto err_proto;

	rc = qconcrpc_bus_init();
	if (rc)
		goto err_sock;

	rc = qconcrpc_transport_init();
	qconcrpc_dbg("qconcrpc: qconcrpc_transport_init returned %d\n", rc);
	if (rc)
		goto err_bus;

	qconcrpc_dbg("qconcrpc: init complete (success)\n");
	return 0;

err_bus:
	qconcrpc_bus_exit();
err_sock:
	sock_unregister(AF_QCONCRPC);
err_proto:
	proto_unregister(&qconcrpc_proto);

	pr_warn("qconcrpc: init failed rc=%d\n", rc);
	return rc;
}
/*
 * Bring the socket family, the qconcrpc_bus_type and the rpmsg transport
 * up at subsys_initcall (level 4) rather than the default device_initcall
 * (level 6) that module_init would select. drivers/ links before net/ so
 * consumer drivers built under drivers/ (e.g. drivers/soc/qcom/msm7x30-
 * vibrator-rpc.c, drivers/phy/qualcomm/phy-qcom-msm7x30-hsusb.c) would
 * otherwise hit:
 *
 *   Driver 'msm7x30-vibrator-rpc' was unable to register with bus_type
 *   'qconcrpc' because the bus was not initialized.
 *
 * Lifting our init to L4 guarantees qconcrpc_bus_type is registered
 * before any L6 module_init consumer fires.
 */
subsys_initcall(qconcrpc_init);

static void __exit qconcrpc_exit(void)
{
	qconcrpc_transport_exit();
	qconcrpc_bus_exit();
	sock_unregister(AF_QCONCRPC);
	proto_unregister(&qconcrpc_proto);
	idr_destroy(&qconcrpc_xid_idr);
}
module_exit(qconcrpc_exit);

MODULE_DESCRIPTION("Qualcomm ONC RPC socket family");
MODULE_LICENSE("GPL v2");
MODULE_ALIAS_NETPROTO(PF_QCONCRPC);
