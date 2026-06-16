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

#include <linux/io.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/rpmsg.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <net/sock.h>

#include "qconcrpc.h"

/*
 * QC rpcrouter protocol (per the downstream smd_rpcrouter) carried on the
 * SMD_RPCCALL channel. Every packet is a 32-byte rr_header followed by a
 * payload. Control traffic (HELLO, NEW_SERVER, ...) uses the reserved
 * control-port cid RR_ROUTER_ADDRESS on both ends; data uses per-endpoint
 * cids. The handshake-first bring-up only sends HELLO and watches for the
 * modem's control replies -- it does not yet implement the data path.
 */
#define RR_VERSION		1
#define RR_ROUTER_ADDRESS	0xfffffffeu	/* control-port cid */
#define RR_PID_LOCAL		1		/* apps */
#define RR_PID_REMOTE		0		/* modem */
#define RR_CMD_DATA		1
#define RR_CMD_HELLO		2
#define RR_CMD_NEW_SERVER	4

struct rr_header {
	__le32	version;
	__le32	type;
	__le32	src_pid;
	__le32	src_cid;
	__le32	confirm_rx;
	__le32	size;
	__le32	dst_pid;
	__le32	dst_cid;
};

union rr_control_msg {
	__le32	cmd;
	struct {
		__le32	cmd;
		__le32	prog;
		__le32	vers;
		__le32	pid;
		__le32	cid;
	} srv;
};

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
 * Server directory populated from RR_CMD_NEW_SERVER messages. Modems
 * typically advertise on the order of 10-30 services; cap at 64 with a
 * fixed array so lookups stay O(N) over a single cache-friendly buffer
 * without any allocation. spin_lock protects against concurrent
 * appends from the rx callback (called from rpmsg/SMD softirq context)
 * and lookups from process-context callers.
 */
struct qconcrpc_server {
	u32 prog;
	u32 vers;
	u32 pid;
	u32 cid;
};
#define QCONCRPC_MAX_SERVERS	64
static DEFINE_SPINLOCK(qconcrpc_srv_lock);
static struct qconcrpc_server qconcrpc_srv_tbl[QCONCRPC_MAX_SERVERS];
static int qconcrpc_srv_count;

/*
 * Workqueue + per-server work items used to lift device_register() out of
 * the rpmsg rx callback (which runs in atomic context and can't sleep).
 * The lookup table above remains the source of truth for fast (atomic)
 * lookups from qconcrpc_kcall(); the workqueue path is just for spawning
 * the corresponding qconcrpc_device on the qconcrpc_bus_type.
 */
static struct workqueue_struct *qconcrpc_srv_wq;
struct qconcrpc_srv_work {
	struct work_struct work;
	u32 prog, vers, pid, cid;
};
static void qconcrpc_srv_register_work(struct work_struct *w)
{
	struct qconcrpc_srv_work *sw =
		container_of(w, struct qconcrpc_srv_work, work);
	int ret = qconcrpc_register_device(sw->prog, sw->vers,
					   sw->pid, sw->cid);
	if (ret)
		pr_warn("qconcrpc: device_register for prog=0x%08x vers=0x%08x failed: %d\n",
			sw->prog, sw->vers, ret);
	kfree(sw);
}

static void qconcrpc_remember_server(u32 prog, u32 vers, u32 pid, u32 cid)
{
	unsigned long flags;
	bool added = false;
	int i;
	struct qconcrpc_srv_work *sw;

	spin_lock_irqsave(&qconcrpc_srv_lock, flags);
	/* dedup -- modem repeats NEW_SERVER announcements over time */
	for (i = 0; i < qconcrpc_srv_count; i++) {
		if (qconcrpc_srv_tbl[i].prog == prog &&
		    qconcrpc_srv_tbl[i].vers == vers) {
			qconcrpc_srv_tbl[i].pid = pid;
			qconcrpc_srv_tbl[i].cid = cid;
			goto out;
		}
	}
	if (qconcrpc_srv_count < QCONCRPC_MAX_SERVERS) {
		qconcrpc_srv_tbl[qconcrpc_srv_count++] = (struct qconcrpc_server){
			.prog = prog, .vers = vers, .pid = pid, .cid = cid,
		};
		added = true;
	}
out:
	spin_unlock_irqrestore(&qconcrpc_srv_lock, flags);

	if (!added)
		return;

	qconcrpc_dbg_t("msm7x30-status: qconcrpc NEW_SERVER prog=0x%08x vers=0x%08x pid=0x%x cid=0x%x (total=%d)\n",
		       prog, vers, pid, cid, qconcrpc_srv_count);

	/*
	 * Spawn a qconcrpc_device on qconcrpc_bus_type for this service so
	 * standard driver-bind machinery picks it up. device_register()
	 * can sleep, so defer to a workqueue (we're in rpmsg rx context).
	 */
	if (!qconcrpc_srv_wq)
		return;
	sw = kmalloc(sizeof(*sw), GFP_ATOMIC);
	if (!sw)
		return;
	sw->prog = prog;
	sw->vers = vers;
	sw->pid  = pid;
	sw->cid  = cid;
	INIT_WORK(&sw->work, qconcrpc_srv_register_work);
	queue_work(qconcrpc_srv_wq, &sw->work);
}

int qconcrpc_lookup_server(u32 prog, u32 vers, u32 *pid, u32 *cid)
{
	unsigned long flags;
	int i, ret = -ENOENT;

	spin_lock_irqsave(&qconcrpc_srv_lock, flags);
	for (i = 0; i < qconcrpc_srv_count; i++) {
		if (qconcrpc_srv_tbl[i].prog == prog &&
		    qconcrpc_srv_tbl[i].vers == vers) {
			if (pid)
				*pid = qconcrpc_srv_tbl[i].pid;
			if (cid)
				*cid = qconcrpc_srv_tbl[i].cid;
			ret = 0;
			break;
		}
	}
	spin_unlock_irqrestore(&qconcrpc_srv_lock, flags);
	return ret;
}
EXPORT_SYMBOL_GPL(qconcrpc_lookup_server);

/*
 * Send the rpcrouter HELLO. Both ends emit HELLO on the control port when the
 * channel opens; the modem will not route anything until the handshake has
 * happened. Best-effort from probe context (process context, may sleep).
 */
static void qconcrpc_router_send_hello(struct rpmsg_device *rpdev)
{
	struct {
		struct rr_header	hdr;
		union rr_control_msg	msg;
	} __packed pkt = { };
	int ret;

	pkt.hdr.version		= cpu_to_le32(RR_VERSION);
	pkt.hdr.type		= cpu_to_le32(RR_CMD_HELLO);
	pkt.hdr.src_pid		= cpu_to_le32(RR_PID_LOCAL);
	pkt.hdr.src_cid		= cpu_to_le32(RR_ROUTER_ADDRESS);
	pkt.hdr.confirm_rx	= 0;
	pkt.hdr.size		= cpu_to_le32(sizeof(pkt.msg));
	pkt.hdr.dst_pid		= cpu_to_le32(RR_PID_REMOTE);
	pkt.hdr.dst_cid		= cpu_to_le32(RR_ROUTER_ADDRESS);
	pkt.msg.cmd		= cpu_to_le32(RR_CMD_HELLO);

	ret = rpmsg_send(rpdev->ept, &pkt, sizeof(pkt));
	dev_info(&rpdev->dev, "rpcrouter HELLO sent (%d)\n", ret);
}

/*
 * Inbound message handler. Invoked by the rpmsg backend (qcom_smd) from its
 * edge IRQ handler in hardirq context, so this path must not sleep.
 *
 * Handshake-first bring-up: parse the rpcrouter header and log the first
 * control-port messages from the modem (HELLO/NEW_SERVER/...), which confirm
 * the SMD link and the router handshake are alive. The data path
 * (rr_header(DATA) -> ONC RPC -> socket) is not wired here yet.
 */
static int qconcrpc_rx_cb(struct rpmsg_device *rpdev, void *data, int len,
			  void *priv, u32 src)
{
	const struct rr_header *hdr = data;

	if (len < (int)sizeof(*hdr))
		return 0;
	if (le32_to_cpu(hdr->version) != RR_VERSION)
		return 0;

	if (le32_to_cpu(hdr->dst_cid) == RR_ROUTER_ADDRESS) {
		u32 cmd = le32_to_cpu(hdr->type);
		u32 msg_size = le32_to_cpu(hdr->size);

		/*
		 * NEW_SERVER carries the per-service announcement: (prog,
		 * vers, pid, cid). Capture it in the directory so the
		 * kernel-side RPC client (and any consumer like the USB PHY
		 * driver) can ask "does the modem advertise this service?"
		 * before issuing a CALL. Header is followed by the union
		 * rr_control_msg payload; validate the size before parsing.
		 */
		if (cmd == RR_CMD_NEW_SERVER &&
		    len >= (int)(sizeof(*hdr) + sizeof(struct {
				__le32 cmd; __le32 prog; __le32 vers;
				__le32 pid; __le32 cid;
		    }))) {
			const union rr_control_msg *m =
				(const void *)(hdr + 1);
			qconcrpc_remember_server(le32_to_cpu(m->srv.prog),
						 le32_to_cpu(m->srv.vers),
						 le32_to_cpu(m->srv.pid),
						 le32_to_cpu(m->srv.cid));
		} else {
			/*
			 * Unfamiliar / housekeeping control messages -- the modem
			 * emits these continuously once we've announced an M2A
			 * server (RR_CMD_NEW_SERVER for our own announcement coming
			 * back, RR_CMD_PING/RESUME_TX/etc.). Was dev_info but the
			 * volume drowned out per-event battery logs in dmesg; drop
			 * to dev_dbg so dyndbg can re-enable when needed.
			 */
			dev_dbg(&rpdev->dev,
				"rpcrouter ctrl from modem: cmd=%u size=%u\n",
				cmd, msg_size);
		}
		return 0;
	}

	/*
	 * rr_header(DATA) addressed to a kernel-side endpoint: hand to the
	 * in-kernel RPC client, which parses the ONC RPC REPLY and wakes the
	 * blocked qconcrpc_kcall(). Returns true if it consumed the message.
	 *
	 * TODO: socket-side delivery (dst_cid in the user-socket range) --
	 * strip the router header + pacmark and route to the owning socket
	 * via qconcrpc_lookup_prog()/qconcrpc_consume_xid() +
	 * qconcrpc_deliver_skb(). Not wired in the handshake-first step.
	 */
	if (le32_to_cpu(hdr->type) == RR_CMD_DATA) {
		/*
		 * Two paths split by ONC RPC message type: kcall_rx handles
		 * REPLYs to outbound CALLs we initiated; kserver_rx handles
		 * CALLs the modem is pushing into apps (M2A: battery level
		 * updates, cable status changes, ...). Both peek at the wire
		 * type internally and return false if it isn't theirs, so it
		 * doesn't matter which we try first.
		 */
		if (qconcrpc_kcall_owns_cid(le32_to_cpu(hdr->dst_cid))) {
			(void)qconcrpc_kcall_rx(data, len);
			return 0;
		}
		if (qconcrpc_kserver_rx(data, len))
			return 0;
	}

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

int qconcrpc_transport_send(const void *buf, size_t len)
{
	int ret;

	mutex_lock(&qconcrpc_tx_lock);
	if (!qconcrpc_rpdev) {
		mutex_unlock(&qconcrpc_tx_lock);
		return -ENXIO;
	}
	ret = rpmsg_send(qconcrpc_rpdev->ept, (void *)buf, len);
	mutex_unlock(&qconcrpc_tx_lock);
	return ret;
}

static int qconcrpc_rpmsg_probe(struct rpmsg_device *rpdev)
{
	/* Status print first thing -- if something later in this probe
	 * hangs, we still know the match fired and which name matched. */
	qconcrpc_dbg("msm7x30-status: qconcrpc BOUND to rpdev id.name='%s' src=0x%x dst=0x%x\n",
		rpdev->id.name, rpdev->src, rpdev->dst);

	mutex_lock(&qconcrpc_tx_lock);
	qconcrpc_rpdev = rpdev;
	mutex_unlock(&qconcrpc_tx_lock);

	/* Kick the handshake; the modem answers with HELLO/NEW_SERVER. */
	qconcrpc_router_send_hello(rpdev);

	qconcrpc_dbg("msm7x30-status: qconcrpc HELLO kicked, awaiting modem response\n");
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
	int rc;

	qconcrpc_srv_wq = alloc_workqueue("qconcrpc_srv", 0, 0);
	if (!qconcrpc_srv_wq)
		return -ENOMEM;

	qconcrpc_dbg("msm7x30-status: qconcrpc register_rpmsg_driver name='%s' id_table[0]='%s'\n",
		qconcrpc_rpmsg_drv.drv.name,
		qconcrpc_rpmsg_id_table[0].name);
	rc = register_rpmsg_driver(&qconcrpc_rpmsg_drv);
	qconcrpc_dbg("msm7x30-status: qconcrpc register_rpmsg_driver returned %d, post-register bound=%s\n",
		rc, qconcrpc_rpdev ? "yes" : "no");
	if (rc) {
		destroy_workqueue(qconcrpc_srv_wq);
		qconcrpc_srv_wq = NULL;
	}
	return rc;
}

/*
 * Late-initcall final status: definitive answer to "did the bind work?"
 * Prints once at L7 regardless of whether the probe-time line scrolled
 * off the placeholder console or was eaten by an autoflush race.
 */
static int __init qconcrpc_status_late(void)
{
	qconcrpc_dbg("msm7x30-status: late_initcall qconcrpc final rpdev=%s\n",
		qconcrpc_rpdev ? "BOUND" : "(not bound -- RPCCALL never matched)");
	return 0;
}
late_initcall(qconcrpc_status_late);

void qconcrpc_transport_exit(void)
{
	unregister_rpmsg_driver(&qconcrpc_rpmsg_drv);
	if (qconcrpc_srv_wq) {
		destroy_workqueue(qconcrpc_srv_wq);
		qconcrpc_srv_wq = NULL;
	}
}
