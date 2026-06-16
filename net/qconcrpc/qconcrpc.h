/* SPDX-License-Identifier: GPL-2.0 */
/*
 * AF_QCONCRPC - kernel-internal definitions and the contract between the
 * socket core (af_qconcrpc.c) and the rpmsg transport (rpmsg_qconcrpc.c).
 */
#ifndef _NET_QCONCRPC_H
#define _NET_QCONCRPC_H

#include <linux/ktime.h>
#include <linux/list.h>
#include <linux/printk.h>
#include <linux/skbuff.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <net/sock.h>
#include <uapi/linux/qconcrpc.h>

/* rpmsg channel name of the legacy ONC RPC call endpoint. The MSM7x30 modem
 * advertises this SMD channel as "RPCCALL" (confirmed from the channel-alloc
 * table dump); the downstream smd_rpcrouter referred to it as "SMD_RPCCALL". */
#define QCONCRPC_CHANNEL_NAME	"RPCCALL"

/*
 * Diagnostic verbosity gate. 0 = quiet (default), nonzero = emit the
 * "msm7x30-status:" + "qconcrpc:" pr_info trail that's useful during
 * bring-up but pure noise once things work. Set via:
 *
 *   /sys/module/qconcrpc/parameters/debug   (runtime)
 *   qconcrpc.debug=1                        (kernel cmdline at boot)
 *
 * Exported by net/qconcrpc/af_qconcrpc.c.
 */
extern int qconcrpc_debug;

#define qconcrpc_dbg(fmt, ...)						\
	do {								\
		if (qconcrpc_debug)					\
			pr_info(fmt, ##__VA_ARGS__);			\
	} while (0)

/*
 * Same as qconcrpc_dbg() but also prefixes the boot-time stamp in ms.
 * Block-gated on qconcrpc_debug so ktime_get_boottime() doesn't run
 * when debug is off. Useful for "when did X happen since boot" traces
 * that survive the printk-timestamp domain being unreliable.
 */
#define qconcrpc_dbg_t(fmt, ...)						\
	do {									\
		if (qconcrpc_debug) {						\
			u64 _qcrpc_t_ms = ktime_to_ms(ktime_get_boottime());	\
			pr_info("[t=%llu ms] " fmt, _qcrpc_t_ms, ##__VA_ARGS__);\
		}								\
	} while (0)

/*
 * struct qconcrpc_sock - per-socket state.
 * @sk:		embedded struct sock; MUST be the first member.
 * @prog:	bound program number (valid when @bound).
 * @vers:	bound program version (valid when @bound).
 * @bound:	set once bind() has registered the socket in the prog table.
 * @hash_node:	linkage in the (prog, vers) routing hash table (RCU).
 * @xids:	list of qconcrpc_xid for outstanding CALLs awaiting a REPLY.
 * @xid_lock:	protects @xids.
 *
 * Access the embedded sock via qconcrpc_sk().
 */
struct qconcrpc_sock {
	struct sock		sk;
	u32			prog;
	u32			vers;
	bool			bound;
	struct hlist_node	hash_node;
	struct list_head	xids;
	spinlock_t		xid_lock;	/* protects @xids */
};

static inline struct qconcrpc_sock *qconcrpc_sk(const struct sock *sk)
{
	return container_of(sk, struct qconcrpc_sock, sk);
}

/*
 * struct qconcrpc_skb_cb - per-skb control block.
 *
 * On the transmit path af_qconcrpc.c fills @hdr (it knows xid/prog/vers/proc)
 * and hands the payload-only skb to qconcrpc_send_skb(); the transport pushes
 * @hdr in front of the data before rpmsg_send(). Sits inside skb->cb (48B),
 * which comfortably holds the 24-byte header.
 */
struct qconcrpc_skb_cb {
	struct qconcrpc_hdr	hdr;
};

#define QCONCRPC_SKB_CB(skb)	((struct qconcrpc_skb_cb *)((skb)->cb))

/* -------------------------------------------------------------------------
 * Contract implemented in af_qconcrpc.c, called from rpmsg_qconcrpc.c.
 *
 * The lookups run from the rpmsg rx callback (soft/atomic context): they take
 * rcu_read_lock internally, and on success return a sock with its refcount
 * raised (sock_hold). The caller must sock_put() when done, or hand the ref
 * to qconcrpc_deliver_skb() which consumes it.
 * -------------------------------------------------------------------------
 */

/* Route an inbound CALL: find the socket bound to (prog, vers). */
struct sock *qconcrpc_lookup_prog(u32 prog, u32 vers);

/* Route an inbound REPLY: find and remove the socket that issued @xid. */
struct sock *qconcrpc_consume_xid(u32 xid);

/*
 * Enqueue @skb (header already stripped) onto @sk's receive queue and wake
 * waiters. Consumes the reference taken by the lookup helpers above. Safe to
 * call from atomic context. Returns 0 or a negative errno (skb freed on
 * error, e.g. -ENOMEM when the receive buffer is full).
 */
int qconcrpc_deliver_skb(struct sock *sk, struct sk_buff *skb);

/* -------------------------------------------------------------------------
 * Contract implemented in rpmsg_qconcrpc.c, called from af_qconcrpc.c.
 * -------------------------------------------------------------------------
 */

/*
 * Register/unregister the rpmsg driver. Called from the module init/exit in
 * af_qconcrpc.c (the module has a single entry point), after the socket
 * family is registered / before it is torn down.
 */
int qconcrpc_transport_init(void);
void qconcrpc_transport_exit(void);

/* True once an rpmsg QCONCRPC channel has probed and is ready to send. */
bool qconcrpc_transport_ready(void);

/*
 * Raw rpmsg_send() onto the bound qconcrpc channel. Used by the kernel
 * RPC client (kcall.c) which builds its own rpcrouter+pacmark+ONC RPC
 * wire frame. Takes the transport mutex; safe from process context only.
 * Returns 0 or a negative errno.
 */
int qconcrpc_transport_send(const void *buf, size_t len);

/*
 * Server directory populated from rpcrouter RR_CMD_NEW_SERVER messages the
 * modem sends after our HELLO. Each entry pairs an ONC RPC (prog, vers) with
 * the (pid, cid) the modem assigned -- the remote endpoint to address.
 *
 * qconcrpc_lookup_server() returns 0 + writes *pid / *cid on hit, -ENOENT
 * on miss. Both arguments may be NULL if the caller only wants to ask
 * "does the modem advertise this service?".
 */
int qconcrpc_lookup_server(u32 prog, u32 vers, u32 *pid, u32 *cid);

/*
 * Kernel-side synchronous RPC call. Sends an ONC RPC CALL (rpcvers=2,
 * AUTH_NONE) to the (prog, vers, proc) endpoint advertised by the modem
 * (looked up via qconcrpc_lookup_server) and blocks until the matching
 * REPLY arrives or @timeout_ms elapses.
 *
 *   @args / @args_len: serialised (XDR-encoded, network byte order)
 *                      procedure arguments; may be 0/NULL for void args.
 *   @reply / @reply_cap: caller-provided buffer to receive reply payload
 *                        (the ONC RPC accept_stat + procedure results).
 *                        Buffer is filled to min(actual, @reply_cap).
 *   @reply_actual: optional out-parameter giving the full reply size.
 *   @timeout_ms: round-trip budget; on expiry returns -ETIMEDOUT.
 *
 * Returns 0 on a clean ACCEPTED+SUCCESS reply, -ENOENT if the modem
 * doesn't advertise (prog, vers), -ENXIO if the transport isn't up,
 * -ENOMEM, -ETIMEDOUT, or -EREMOTEIO for an RPC-level error (REJECTED
 * or accept_stat != SUCCESS).
 */
int qconcrpc_kcall(u32 prog, u32 vers, u32 proc,
		   const void *args, size_t args_len,
		   void *reply, size_t reply_cap,
		   size_t *reply_actual,
		   unsigned int timeout_ms);

/*
 * Called by the rpmsg rx callback for every rr_header(DATA) message whose
 * dst_cid is in the kernel-RPC-client cid range. Parses the ONC RPC REPLY,
 * finds the pending call by xid, and wakes the waiter. Returns true if
 * the message was consumed by the kernel client (do not route further),
 * false otherwise.
 */
bool qconcrpc_kcall_rx(const void *data, size_t len);

/* True if @cid was allocated by qconcrpc_kcall (i.e. an rr_header dst_cid
 * targeting this value should be delivered to qconcrpc_kcall_rx). */
bool qconcrpc_kcall_owns_cid(u32 cid);

/* -------------------------------------------------------------------------
 * Kernel-side M2A RPC server (implemented in kserver.c).
 *
 * Symmetric to qconcrpc_kcall: where kcall sends a CALL and waits for the
 * REPLY, kserver registers a handler that receives a CALL and acks it with
 * a REPLY. Used for modem-pushed notifications -- battery level updates,
 * cable plug/unplug events, charger enable/disable callbacks.
 *
 * Handler signature: @xid identifies the CALL, @proc selects the
 * procedure within the (prog, vers) the modem invoked, @args / @args_len
 * are the XDR-encoded procedure arguments (big-endian on the wire). The
 * handler returns 0 on success or a negative errno; either way an
 * ACCEPTED+SUCCESS REPLY is sent so the modem's rpcrouter doesn't stall
 * (the modem doesn't decode our reply body, just acknowledges the xid).
 * ------------------------------------------------------------------------- */
typedef int (*qconcrpc_kserver_fn)(u32 xid, u32 proc,
				   const void *args, size_t args_len,
				   void *ctx);

int qconcrpc_kserver_register(u32 prog, u32 vers,
			      qconcrpc_kserver_fn fn, void *ctx);
void qconcrpc_kserver_unregister(u32 prog, u32 vers);
int qconcrpc_kserver_reannounce(u32 prog, u32 vers);

/* Try to dispatch an inbound CALL packet. Returns true if a registered
 * handler matched and was invoked (the message is consumed). False
 * otherwise -- caller should try other rx paths. */
bool qconcrpc_kserver_rx(const void *data, size_t len);

/* ----------------------------------------------------------------------- *
 * Bus interface (implemented in bus.c, called from af_qconcrpc.c init and
 * from rpmsg_qconcrpc.c's NEW_SERVER handler).
 * ----------------------------------------------------------------------- */

/* Register / unregister qconcrpc_bus_type at module init/exit time. */
int  qconcrpc_bus_init(void);
void qconcrpc_bus_exit(void);

/*
 * Allocate and device_register() a qconcrpc_device representing the modem-
 * side service (program, version, pid, cid). Called from a workqueue
 * because device_register() can sleep -- never from atomic context.
 * Returns 0 on success or a negative errno; on failure no device is added.
 */
int qconcrpc_register_device(u32 program, u32 version, u32 pid, u32 cid);

/*
 * Transmit @skb. The 24-byte header staged in QCONCRPC_SKB_CB(skb)->hdr is
 * prepended to the payload and the result is rpmsg_send()'d. Consumes @skb
 * (frees it on both success and failure). Returns 0 or a negative errno;
 * -ENXIO if no transport channel is bound.
 */
int qconcrpc_send_skb(struct sk_buff *skb);

#endif /* _NET_QCONCRPC_H */
