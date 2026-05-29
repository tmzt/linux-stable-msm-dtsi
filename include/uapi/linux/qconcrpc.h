/* SPDX-License-Identifier: GPL-2.0 WITH Linux-syscall-note */
/*
 * AF_QCONCRPC - ONC RPC (Sun RPC) over Qualcomm rpmsg.
 *
 * User-space API for the QCONCRPC socket family. A socket is bound to an
 * ONC RPC (program, version) pair; datagrams carry RPC CALL/REPLY message
 * bodies. The 24-byte RPC header is prepended/stripped by the kernel, so
 * payloads exchanged on the socket are the procedure arguments/results only.
 */
#ifndef _UAPI_LINUX_QCONCRPC_H
#define _UAPI_LINUX_QCONCRPC_H

#include <linux/types.h>
#include <linux/socket.h>

/* ONC RPC protocol version carried in the call header (RFC 5531). */
#define QCONCRPC_RPC_VERSION	2

/* RPC message types (the "call type" field of the header). */
#define QCONCRPC_CALL		0
#define QCONCRPC_REPLY		1

/*
 * struct sockaddr_qconcrpc - address of a QCONCRPC endpoint.
 * @sq_family:	always AF_QCONCRPC.
 * @sq_prog:	ONC RPC program number (host byte order).
 * @sq_vers:	ONC RPC program version (host byte order).
 *
 * bind() with sq_prog/sq_vers registers the socket to receive inbound CALLs
 * for that (program, version). connect()/sendmsg() use the same pair as the
 * remote program being called.
 */
struct sockaddr_qconcrpc {
	__kernel_sa_family_t	sq_family;
	__u32			sq_prog;
	__u32			sq_vers;
};

/*
 * struct qconcrpc_hdr - the fixed 24-byte ONC RPC message header.
 *
 * All fields are big-endian (XDR / network byte order), matching the
 * on-wire representation used by the Qualcomm modem RPC endpoints. For a
 * CALL all six fields are meaningful; for a REPLY only @xid and @type are
 * used for routing (the remaining words carry reply/accept status and are
 * passed through to user space as part of the payload-less header view).
 */
struct qconcrpc_hdr {
	__be32	xid;		/* transaction id */
	__be32	type;		/* QCONCRPC_CALL or QCONCRPC_REPLY */
	__be32	rpcvers;	/* QCONCRPC_RPC_VERSION for a CALL */
	__be32	prog;		/* program number */
	__be32	vers;		/* program version */
	__be32	proc;		/* procedure number */
};

#define QCONCRPC_HDR_SIZE	24

#endif /* _UAPI_LINUX_QCONCRPC_H */
