// SPDX-License-Identifier: GPL-2.0
/*
 * AF_QCONCRPC - in-kernel synchronous ONC RPC client.
 *
 * Driver-facing wrapper around the qconcrpc rpmsg transport that:
 *   - builds a full rpcrouter DATA frame around an ONC RPC CALL message,
 *   - sends it via the existing qconcrpc rpmsg endpoint,
 *   - parks on a per-call wait_queue keyed by xid,
 *   - copies back the REPLY payload when the rx callback delivers it.
 *
 * Wire layout, low to high address:
 *
 *   [ rr_header ]   32 bytes, little-endian (rpcrouter)
 *   [ pacmark   ]    4 bytes, little-endian (rpcrouter frag header)
 *   [ ONC RPC CALL  payload, big-endian per RFC 5531 ]
 *       xid, type=CALL(0), rpcvers=2, prog, vers, proc,
 *       cred (AUTH_NONE: flavor=0, length=0),
 *       verf (AUTH_NONE: flavor=0, length=0),
 *       args (caller-supplied, already XDR-encoded)
 *
 * The reply has the same wrapping, with ONC RPC REPLY in the body:
 *   xid, type=REPLY(1), reply_stat (ACCEPTED=0/DENIED=1), verf,
 *   accept_stat (SUCCESS=0/...), results.
 *
 * Kernel cids are allocated from a private range (>= 0x100) so they don't
 * collide with the user-socket cid space (TBD). Pending calls are linked
 * on a single list; we expect on the order of one or two outstanding
 * calls at a time during USB/audio/charger bring-up, so an O(N) lookup
 * keyed by xid is fine.
 */

#include <linux/atomic.h>
#include <linux/completion.h>
#include <linux/errno.h>
#include <linux/kernel.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

#include "qconcrpc.h"

/* Constants duplicated from rpmsg_qconcrpc.c -- kept local so kcall.c is
 * standalone. Both files MUST stay in sync if the rpcrouter wire format
 * is ever revised. */
#define RR_VERSION		1
#define RR_PID_LOCAL		1	/* apps */
#define RR_CMD_DATA		1

/* Kernel-side cid range: start above 0xff to leave room for any
 * router-allocated low cids. Each qconcrpc_kcall() bumps and assigns. */
#define QCONCRPC_KCALL_CID_BASE	0x100u

/* ONC RPC constants (RFC 5531). */
#define ONC_RPC_CALL		0
#define ONC_RPC_REPLY		1
#define ONC_RPC_VERSION		2
#define ONC_MSG_ACCEPTED	0
#define ONC_AUTH_NONE		0
#define ONC_ACCEPT_SUCCESS	0

struct rr_header_le {
	__le32 version;
	__le32 type;
	__le32 src_pid;
	__le32 src_cid;
	__le32 confirm_rx;
	__le32 size;
	__le32 dst_pid;
	__le32 dst_cid;
};

struct onc_rpc_call_hdr {
	__be32 xid;
	__be32 type;		/* CALL */
	__be32 rpcvers;
	__be32 prog;
	__be32 vers;
	__be32 proc;
	__be32 cred_flavor;	/* AUTH_NONE */
	__be32 cred_length;
	__be32 verf_flavor;	/* AUTH_NONE */
	__be32 verf_length;
};

struct onc_rpc_reply_hdr {
	__be32 xid;
	__be32 type;		/* REPLY */
	__be32 reply_stat;	/* MSG_ACCEPTED */
	__be32 verf_flavor;
	__be32 verf_length;
	__be32 accept_stat;	/* SUCCESS */
};

struct qconcrpc_pending {
	struct list_head	list;
	u32			xid;
	u32			cid;
	struct completion	done;
	void			*reply_buf;
	size_t			reply_cap;
	size_t			reply_actual;
	int			status;	/* 0 ok, negative errno on failure */
};

static DEFINE_SPINLOCK(qconcrpc_kcall_lock);
static LIST_HEAD(qconcrpc_kcall_pending);
static atomic_t qconcrpc_kcall_next_xid = ATOMIC_INIT(1);
static atomic_t qconcrpc_kcall_next_cid = ATOMIC_INIT(QCONCRPC_KCALL_CID_BASE);

bool qconcrpc_kcall_owns_cid(u32 cid)
{
	/* Any cid we've ever allocated falls in [BASE, next_cid). next_cid
	 * monotonically grows; checking the lower bound is enough. */
	return cid >= QCONCRPC_KCALL_CID_BASE;
}

/* ------- pacmark helper ------- */
static __le32 qconcrpc_pacmark(u32 len)
{
	/* downstream PACMARK(len, mid=0, first=1, last=1):
	 *   bits[15:0]  = len
	 *   bits[23:16] = mid
	 *   bit 30      = first
	 *   bit 31      = last
	 */
	return cpu_to_le32((len & 0xffffu) | BIT(30) | BIT(31));
}

int qconcrpc_kcall(u32 prog, u32 vers, u32 proc,
		   const void *args, size_t args_len,
		   void *reply, size_t reply_cap,
		   size_t *reply_actual,
		   unsigned int timeout_ms)
{
	struct qconcrpc_pending *p;
	struct rr_header_le *rr;
	__le32 *pmk;
	struct onc_rpc_call_hdr *rpc;
	u8 *buf;
	size_t rpc_len, wire_len;
	u32 xid, cid, remote_pid = 0, remote_cid = 0;
	unsigned long flags;
	int ret;

	if (args_len > 0xfff0 || reply_cap > SIZE_MAX / 2)
		return -EINVAL;

	pr_info("qconcrpc_kcall: enter prog=0x%08x vers=0x%08x proc=%u args_len=%zu reply_cap=%zu timeout=%ums\n",
		prog, vers, proc, args_len, reply_cap, timeout_ms);

	if (!qconcrpc_transport_ready()) {
		pr_warn("qconcrpc_kcall: transport not ready -> -ENXIO\n");
		return -ENXIO;
	}

	ret = qconcrpc_lookup_server(prog, vers, &remote_pid, &remote_cid);
	if (ret) {
		pr_warn("qconcrpc_kcall: server prog=0x%08x vers=0x%08x not advertised (%d)\n",
			prog, vers, ret);
		return ret;
	}
	pr_info("qconcrpc_kcall: server prog=0x%08x vers=0x%08x at pid=%u cid=0x%x\n",
		prog, vers, remote_pid, remote_cid);

	xid = (u32)atomic_inc_return(&qconcrpc_kcall_next_xid);
	cid = (u32)atomic_inc_return(&qconcrpc_kcall_next_cid);

	p = kzalloc(sizeof(*p), GFP_KERNEL);
	if (!p)
		return -ENOMEM;
	p->xid		= xid;
	p->cid		= cid;
	p->reply_buf	= reply;
	p->reply_cap	= reply_cap;
	init_completion(&p->done);

	/* Build the wire frame in one buffer: rr_header + pacmark +
	 * ONC RPC CALL header + args. */
	rpc_len = sizeof(*rpc) + args_len;
	wire_len = sizeof(*rr) + sizeof(*pmk) + rpc_len;
	buf = kzalloc(wire_len, GFP_KERNEL);
	if (!buf) {
		kfree(p);
		return -ENOMEM;
	}

	rr = (void *)buf;
	rr->version	= cpu_to_le32(RR_VERSION);
	rr->type	= cpu_to_le32(RR_CMD_DATA);
	rr->src_pid	= cpu_to_le32(RR_PID_LOCAL);
	rr->src_cid	= cpu_to_le32(cid);
	rr->confirm_rx	= 0;
	rr->size	= cpu_to_le32(sizeof(*pmk) + rpc_len);
	rr->dst_pid	= cpu_to_le32(remote_pid);
	rr->dst_cid	= cpu_to_le32(remote_cid);

	pmk = (void *)(buf + sizeof(*rr));
	*pmk = qconcrpc_pacmark(rpc_len);

	rpc = (void *)(buf + sizeof(*rr) + sizeof(*pmk));
	rpc->xid	  = cpu_to_be32(xid);
	rpc->type	  = cpu_to_be32(ONC_RPC_CALL);
	rpc->rpcvers	  = cpu_to_be32(ONC_RPC_VERSION);
	rpc->prog	  = cpu_to_be32(prog);
	rpc->vers	  = cpu_to_be32(vers);
	rpc->proc	  = cpu_to_be32(proc);
	rpc->cred_flavor  = cpu_to_be32(ONC_AUTH_NONE);
	rpc->cred_length  = 0;
	rpc->verf_flavor  = cpu_to_be32(ONC_AUTH_NONE);
	rpc->verf_length  = 0;

	if (args_len)
		memcpy(buf + sizeof(*rr) + sizeof(*pmk) + sizeof(*rpc),
		       args, args_len);

	/* Add to pending BEFORE send -- the reply could (theoretically) arrive
	 * during transport_send. */
	spin_lock_irqsave(&qconcrpc_kcall_lock, flags);
	list_add(&p->list, &qconcrpc_kcall_pending);
	spin_unlock_irqrestore(&qconcrpc_kcall_lock, flags);

	pr_info("qconcrpc_kcall: send prog=0x%08x vers=0x%08x proc=%u xid=%u cid=0x%x -> pid=%u cid=0x%x (wire=%zu)\n",
		prog, vers, proc, xid, cid, remote_pid, remote_cid, wire_len);

	ret = qconcrpc_transport_send(buf, wire_len);
	kfree(buf);
	if (ret) {
		spin_lock_irqsave(&qconcrpc_kcall_lock, flags);
		list_del(&p->list);
		spin_unlock_irqrestore(&qconcrpc_kcall_lock, flags);
		kfree(p);
		pr_err("qconcrpc_kcall: transport_send xid=%u failed: %d\n",
		       xid, ret);
		return ret;
	}
	pr_info("qconcrpc_kcall: xid=%u sent, waiting up to %ums\n",
		xid, timeout_ms);

	if (!wait_for_completion_timeout(&p->done,
					 msecs_to_jiffies(timeout_ms))) {
		spin_lock_irqsave(&qconcrpc_kcall_lock, flags);
		list_del(&p->list);
		spin_unlock_irqrestore(&qconcrpc_kcall_lock, flags);
		kfree(p);
		pr_warn("qconcrpc_kcall: xid=%u TIMEOUT (%ums)\n",
			xid, timeout_ms);
		return -ETIMEDOUT;
	}

	ret = p->status;
	pr_info("qconcrpc_kcall: xid=%u reply status=%d actual=%zu\n",
		xid, ret, p->reply_actual);
	if (reply_actual)
		*reply_actual = p->reply_actual;
	kfree(p);
	return ret;
}
EXPORT_SYMBOL_GPL(qconcrpc_kcall);

bool qconcrpc_kcall_rx(const void *data, size_t len)
{
	const struct rr_header_le *rr = data;
	const __le32 *pmk;
	const struct onc_rpc_reply_hdr *rpc;
	struct qconcrpc_pending *p, *match = NULL;
	unsigned long flags;
	size_t payload_off, payload_len, reply_body_len;
	u32 xid, reply_stat, accept_stat;
	int status;

	if (len < sizeof(*rr) + sizeof(*pmk) + sizeof(*rpc))
		return false;

	/* rr_header tells us where the ONC RPC body starts. We don't trust
	 * rr->size blindly -- just step past header + pacmark and read the
	 * fixed REPLY prefix. */
	pmk = (const void *)((const u8 *)data + sizeof(*rr));
	rpc = (const void *)((const u8 *)data + sizeof(*rr) + sizeof(*pmk));
	payload_off = sizeof(*rr) + sizeof(*pmk);
	payload_len = len - payload_off;

	xid = be32_to_cpu(rpc->xid);
	if (be32_to_cpu(rpc->type) != ONC_RPC_REPLY) {
		pr_info("qconcrpc_kcall_rx: xid=%u not a REPLY (type=%u), ignoring\n",
			xid, be32_to_cpu(rpc->type));
		return false;
	}

	reply_stat = be32_to_cpu(rpc->reply_stat);
	accept_stat = be32_to_cpu(rpc->accept_stat);
	pr_info("qconcrpc_kcall_rx: xid=%u reply_stat=%u accept_stat=%u payload=%zu\n",
		xid, reply_stat, accept_stat, payload_len);

	/* Match by xid. Cid match is implicit because the modem replies to
	 * the (src_pid, src_cid) we put in the Call. */
	spin_lock_irqsave(&qconcrpc_kcall_lock, flags);
	list_for_each_entry(p, &qconcrpc_kcall_pending, list) {
		if (p->xid == xid) {
			match = p;
			list_del(&p->list);
			break;
		}
	}
	spin_unlock_irqrestore(&qconcrpc_kcall_lock, flags);

	if (!match) {
		pr_warn("qconcrpc_kcall_rx: REPLY xid=%u with no pending call\n",
			xid);
		return true;	/* still consumed -- prevents socket-path fallthrough */
	}

	if (reply_stat != ONC_MSG_ACCEPTED) {
		pr_warn("qconcrpc_kcall_rx: xid=%u REJECTED (reply_stat=%u)\n",
			xid, reply_stat);
		status = -EREMOTEIO;
		reply_body_len = 0;
	} else if (accept_stat != ONC_ACCEPT_SUCCESS) {
		pr_warn("qconcrpc_kcall_rx: xid=%u ACCEPTED but accept_stat=%u (PROG_UNAVAIL/etc)\n",
			xid, accept_stat);
		status = -EREMOTEIO;
		reply_body_len = 0;
	} else {
		/* Body follows the fixed REPLY header. */
		reply_body_len = payload_len > sizeof(*rpc)
				 ? payload_len - sizeof(*rpc) : 0;
		status = 0;
	}

	if (status == 0 && match->reply_buf && reply_body_len) {
		size_t copy = min(reply_body_len, match->reply_cap);

		memcpy(match->reply_buf,
		       (const u8 *)rpc + sizeof(*rpc), copy);
	}
	match->reply_actual = reply_body_len;
	match->status = status;
	complete(&match->done);
	return true;
}
