// SPDX-License-Identifier: GPL-2.0
/*
 * AF_QCONCRPC - in-kernel M2A ONC RPC server.
 *
 * Counterpart to the synchronous client in kcall.c: where kcall sends a
 * CALL and waits for a REPLY, kserver receives a CALL, dispatches it to
 * a registered handler, and sends a REPLY back to the modem.
 *
 * Wire layout for incoming CALLs mirrors outgoing CALLs in kcall.c (rr
 * header + pacmark + ONC RPC body); the REPLY uses onc_rpc_reply_hdr in
 * place of the call header.
 *
 * Each registered (prog, vers) is announced to the modem via an
 * RR_CMD_NEW_SERVER control message at register time -- without it the
 * modem's rpcrouter has no apps-side address to route M2A CALLs to.
 */

#include <linux/atomic.h>
#include <linux/errno.h>
#include <linux/list.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#include "qconcrpc.h"

/* Mirror of the wire structs from kcall.c. The fields we need are the
 * same; redeclared here so this file isn't coupled to kcall.c internals. */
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

struct onc_rpc_call_hdr_be {
	__be32 xid;
	__be32 type;		/* CALL = 0 */
	__be32 rpcvers;		/* 2 */
	__be32 prog;
	__be32 vers;
	__be32 proc;
	__be32 cred_flavor;
	__be32 cred_length;
	__be32 verf_flavor;
	__be32 verf_length;
};

struct onc_rpc_reply_hdr_be {
	__be32 xid;
	__be32 type;		/* REPLY = 1 */
	__be32 reply_stat;	/* MSG_ACCEPTED = 0 */
	__be32 verf_flavor;
	__be32 verf_length;
	__be32 accept_stat;	/* SUCCESS = 0 */
};

/* Wire constants -- mirror kcall.c / rpmsg_qconcrpc.c. */
#define RR_VERSION		1
#define RR_ROUTER_ADDRESS	0xfffffffeu	/* control-port cid */
#define RR_PID_LOCAL		1
#define RR_PID_REMOTE		0
#define RR_CMD_DATA		1
#define RR_CMD_NEW_SERVER	4
#define ONC_RPC_CALL		0
#define ONC_RPC_REPLY		1
#define ONC_RPC_VERSION_2	2
#define ONC_MSG_ACCEPTED	0
#define ONC_ACCEPT_SUCCESS	0
#define ONC_AUTH_NONE		0

/*
 * Server cids live below kcall's 0x100+ range so the rpmsg dispatcher
 * routes incoming CALLs to kserver_rx (kcall_owns_cid is false here).
 */
#define QCONCRPC_KSERVER_CID_BASE	0x80u
static atomic_t qconcrpc_kserver_next_cid =
	ATOMIC_INIT(QCONCRPC_KSERVER_CID_BASE - 1);

/* rpcrouter control message -- mirrors the union in rpmsg_qconcrpc.c
 * but specialised to the NEW_SERVER form we send. */
struct rr_new_server_msg {
	__le32	cmd;	/* RR_CMD_NEW_SERVER */
	__le32	prog;
	__le32	vers;
	__le32	pid;
	__le32	cid;
};

struct qconcrpc_kserver_entry {
	struct list_head	list;
	u32			prog;
	u32			vers;
	u32			cid;	/* our advertised CID for M2A dst_cid */
	qconcrpc_kserver_fn	fn;
	void			*ctx;
};

/*
 * Announce (prog, vers, pid, cid) to the modem on the control port so
 * the modem's rpcrouter has an apps-side address for M2A CALLs.
 */
static int qconcrpc_kserver_announce(u32 prog, u32 vers, u32 cid)
{
	struct {
		struct rr_header_le		hdr;
		struct rr_new_server_msg	msg;
	} __packed pkt = { };

	pkt.hdr.version		= cpu_to_le32(RR_VERSION);
	pkt.hdr.type		= cpu_to_le32(RR_CMD_NEW_SERVER);
	pkt.hdr.src_pid		= cpu_to_le32(RR_PID_LOCAL);
	pkt.hdr.src_cid		= cpu_to_le32(RR_ROUTER_ADDRESS);
	pkt.hdr.confirm_rx	= 0;
	pkt.hdr.size		= cpu_to_le32(sizeof(pkt.msg));
	pkt.hdr.dst_pid		= cpu_to_le32(RR_PID_REMOTE);
	pkt.hdr.dst_cid		= cpu_to_le32(RR_ROUTER_ADDRESS);

	pkt.msg.cmd		= cpu_to_le32(RR_CMD_NEW_SERVER);
	pkt.msg.prog		= cpu_to_le32(prog);
	pkt.msg.vers		= cpu_to_le32(vers);
	pkt.msg.pid		= cpu_to_le32(RR_PID_LOCAL);
	pkt.msg.cid		= cpu_to_le32(cid);

	return qconcrpc_transport_send(&pkt, sizeof(pkt));
}

static DEFINE_SPINLOCK(qconcrpc_kserver_lock);
static LIST_HEAD(qconcrpc_kservers);

int qconcrpc_kserver_register(u32 prog, u32 vers,
			      qconcrpc_kserver_fn fn, void *ctx)
{
	struct qconcrpc_kserver_entry *e, *dup = NULL;
	unsigned long flags;
	u32 cid;
	int ret;

	if (!fn)
		return -EINVAL;
	e = kzalloc(sizeof(*e), GFP_KERNEL);
	if (!e)
		return -ENOMEM;
	cid = (u32)atomic_inc_return(&qconcrpc_kserver_next_cid);
	e->prog = prog;
	e->vers = vers;
	e->cid  = cid;
	e->fn   = fn;
	e->ctx  = ctx;

	spin_lock_irqsave(&qconcrpc_kserver_lock, flags);
	list_for_each_entry(dup, &qconcrpc_kservers, list) {
		if (dup->prog == prog && dup->vers == vers) {
			spin_unlock_irqrestore(&qconcrpc_kserver_lock, flags);
			kfree(e);
			pr_warn("qconcrpc_kserver: prog=0x%08x vers=0x%08x already registered\n",
				prog, vers);
			return -EEXIST;
		}
	}
	list_add_rcu(&e->list, &qconcrpc_kservers);
	spin_unlock_irqrestore(&qconcrpc_kserver_lock, flags);

	/* Announce after the entry is on the list, so a fast modem CALL
	 * arriving before announce() returns finds a handler. Announce
	 * failure isn't fatal: the entry stays registered so a future
	 * transport re-init / retry can pick it up. */
	ret = qconcrpc_kserver_announce(prog, vers, cid);
	if (ret)
		pr_warn("qconcrpc_kserver: NEW_SERVER announce prog=0x%08x failed: %d (modem won't push)\n",
			prog, ret);
	pr_info("qconcrpc_kserver: registered prog=0x%08x vers=0x%08x cid=0x%x (announce ret=%d)\n",
		prog, vers, cid, ret);
	return 0;
}
EXPORT_SYMBOL_GPL(qconcrpc_kserver_register);

/*
 * Re-send NEW_SERVER for an already-registered handler. Use after
 * receiving an M2A update if the modem's push subscription appears to
 * fall off (observed empirically on Speedy: first M2A arrives, none
 * after). Cheap -- one control-port packet.
 */
int qconcrpc_kserver_reannounce(u32 prog, u32 vers)
{
	struct qconcrpc_kserver_entry *e;
	u32 cid = 0;

	rcu_read_lock();
	list_for_each_entry_rcu(e, &qconcrpc_kservers, list) {
		if (e->prog == prog && e->vers == vers) {
			cid = e->cid;
			break;
		}
	}
	rcu_read_unlock();
	if (!cid)
		return -ENOENT;
	return qconcrpc_kserver_announce(prog, vers, cid);
}
EXPORT_SYMBOL_GPL(qconcrpc_kserver_reannounce);

void qconcrpc_kserver_unregister(u32 prog, u32 vers)
{
	struct qconcrpc_kserver_entry *e, *tmp, *match = NULL;
	unsigned long flags;

	spin_lock_irqsave(&qconcrpc_kserver_lock, flags);
	list_for_each_entry_safe(e, tmp, &qconcrpc_kservers, list) {
		if (e->prog == prog && e->vers == vers) {
			list_del_rcu(&e->list);
			match = e;
			break;
		}
	}
	spin_unlock_irqrestore(&qconcrpc_kserver_lock, flags);
	if (match) {
		synchronize_rcu();
		kfree(match);
		pr_info("qconcrpc_kserver: unregistered prog=0x%08x vers=0x%08x\n",
			prog, vers);
	}
}
EXPORT_SYMBOL_GPL(qconcrpc_kserver_unregister);

/*
 * REPLY is deferred to a workqueue because the rpmsg rx callback runs
 * in hard-IRQ context (drivers/rpmsg/qcom_smd.c invokes ept->cb from
 * the SMD edge IRQ handler) and qconcrpc_transport_send() takes a
 * sleeping mutex. Sending the REPLY synchronously from rx WORKS for
 * the first CALL (mutex uncontested, kernel may not have RT debug on)
 * but silently breaks all subsequent CALLs once the IRQ-context
 * locking violation puts the path in a bad state.
 *
 * Per-CALL work struct copies just enough of the incoming rr_header
 * to address the REPLY back to the caller. Allocated GFP_ATOMIC since
 * we're in IRQ context; freed by the worker. Bounded queueing isn't
 * required -- CALLs arrive at human (cable-plug) cadence, not at line
 * rate -- so the system_wq is fine.
 */
struct qconcrpc_kserver_reply_work {
	struct work_struct	work;
	u32			xid;
	__le32			src_pid;	/* modem's src_pid from CALL */
	__le32			src_cid;	/* modem's src_cid from CALL */
	__le32			dst_cid;	/* our cid (echoed as src in REPLY) */
};

static void qconcrpc_kserver_reply_worker(struct work_struct *w)
{
	struct qconcrpc_kserver_reply_work *rw =
		container_of(w, struct qconcrpc_kserver_reply_work, work);
	struct rr_header_le *rr;
	__le32 *pmk;
	struct onc_rpc_reply_hdr_be *rpc;
	size_t wire_len = sizeof(*rr) + sizeof(*pmk) + sizeof(*rpc);
	u8 *buf;
	int ret;

	buf = kzalloc(wire_len, GFP_KERNEL);
	if (!buf) {
		pr_warn("qconcrpc_kserver: reply buf alloc failed for xid=%u\n",
			rw->xid);
		goto out_free_work;
	}

	rr = (void *)buf;
	rr->version	= cpu_to_le32(RR_VERSION);
	rr->type	= cpu_to_le32(RR_CMD_DATA);
	rr->src_pid	= cpu_to_le32(RR_PID_LOCAL);
	rr->src_cid	= rw->dst_cid;		/* our cid echoed back */
	rr->confirm_rx	= 0;
	rr->size	= cpu_to_le32(sizeof(*pmk) + sizeof(*rpc));
	rr->dst_pid	= rw->src_pid;		/* modem pid */
	rr->dst_cid	= rw->src_cid;		/* modem cid */

	pmk = (void *)(buf + sizeof(*rr));
	/* PACMARK: bits[15:0]=len, bit 30=first, bit 31=last */
	*pmk = cpu_to_le32((u32)sizeof(*rpc) | BIT(30) | BIT(31));

	rpc = (void *)(buf + sizeof(*rr) + sizeof(*pmk));
	rpc->xid	  = cpu_to_be32(rw->xid);
	rpc->type	  = cpu_to_be32(ONC_RPC_REPLY);
	rpc->reply_stat	  = cpu_to_be32(ONC_MSG_ACCEPTED);
	rpc->verf_flavor  = cpu_to_be32(ONC_AUTH_NONE);
	rpc->verf_length  = 0;
	rpc->accept_stat  = cpu_to_be32(ONC_ACCEPT_SUCCESS);

	ret = qconcrpc_transport_send(buf, wire_len);
	if (ret)
		pr_warn("qconcrpc_kserver: reply xid=%u send failed: %d\n",
			rw->xid, ret);
	kfree(buf);

out_free_work:
	kfree(rw);
}

static int qconcrpc_kserver_send_reply(const struct rr_header_le *in_rr,
				       u32 xid)
{
	struct qconcrpc_kserver_reply_work *rw;

	/* IRQ-safe allocation, since the caller (kserver_rx) is in hard
	 * IRQ context. */
	rw = kmalloc(sizeof(*rw), GFP_ATOMIC);
	if (!rw)
		return -ENOMEM;

	rw->xid     = xid;
	rw->src_pid = in_rr->src_pid;
	rw->src_cid = in_rr->src_cid;
	rw->dst_cid = in_rr->dst_cid;
	INIT_WORK(&rw->work, qconcrpc_kserver_reply_worker);
	schedule_work(&rw->work);
	return 0;
}

bool qconcrpc_kserver_rx(const void *data, size_t len)
{
	const struct rr_header_le *rr = data;
	const __le32 *pmk;
	const struct onc_rpc_call_hdr_be *rpc;
	const void *args;
	size_t fixed_off, args_off, args_len;
	u32 xid, prog, vers, proc;
	struct qconcrpc_kserver_entry *e;
	qconcrpc_kserver_fn fn = NULL;
	void *ctx = NULL;
	int handler_ret;

	if (len < sizeof(*rr) + sizeof(*pmk) + sizeof(*rpc))
		return false;

	fixed_off = sizeof(*rr) + sizeof(*pmk);
	pmk = (const void *)((const u8 *)data + sizeof(*rr));
	rpc = (const void *)((const u8 *)data + fixed_off);

	if (be32_to_cpu(rpc->type) != ONC_RPC_CALL)
		return false;	/* not for us -- caller's other rx paths take it */

	xid	= be32_to_cpu(rpc->xid);
	prog	= be32_to_cpu(rpc->prog);
	vers	= be32_to_cpu(rpc->vers);
	proc	= be32_to_cpu(rpc->proc);

	/*
	 * args follow the fixed call header. Some callers tack cred/verf
	 * bytes after the fixed header before the proc args, but we set
	 * AUTH_NONE on our outgoing calls and the modem honours that on
	 * its M2A pushes too -- cred_length/verf_length are zero. If they
	 * aren't, skip those bytes before computing the args pointer.
	 */
	args_off = fixed_off + sizeof(*rpc);
	args_off += be32_to_cpu(rpc->cred_length);
	args_off += be32_to_cpu(rpc->verf_length);
	if (args_off > len)
		return false;
	args = (const u8 *)data + args_off;
	args_len = len - args_off;

	pr_debug("qconcrpc_kserver_rx: CALL xid=%u prog=0x%08x vers=0x%08x proc=%u args=%zu\n",
		 xid, prog, vers, proc, args_len);

	rcu_read_lock();
	list_for_each_entry_rcu(e, &qconcrpc_kservers, list) {
		if (e->prog == prog && e->vers == vers) {
			fn  = e->fn;
			ctx = e->ctx;
			break;
		}
	}
	rcu_read_unlock();

	if (!fn) {
		pr_debug("qconcrpc_kserver_rx: no handler for prog=0x%08x vers=0x%08x (proc=%u)\n",
			 prog, vers, proc);
		return false;	/* let the caller try other rx paths */
	}

	handler_ret = fn(xid, proc, args, args_len, ctx);
	if (handler_ret)
		pr_warn("qconcrpc_kserver: handler prog=0x%08x proc=%u returned %d (still ACK'ing)\n",
			prog, proc, handler_ret);

	/*
	 * Always ACK. The modem's M2A push procs in downstream don't
	 * decode REJECT vs accept_stat=non-SUCCESS, and an unanswered
	 * CALL would leave the modem-side rpcrouter holding state.
	 */
	(void)qconcrpc_kserver_send_reply(rr, xid);
	return true;
}
