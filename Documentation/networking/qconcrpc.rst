.. SPDX-License-Identifier: GPL-2.0

=========================================
AF_QCONCRPC - Qualcomm ONC RPC over rpmsg
=========================================

Overview
========

``AF_QCONCRPC`` is a socket family that carries ONC RPC (Sun RPC, RFC 5531)
CALL and REPLY messages to and from the Qualcomm modem/DSP remote-procedure
endpoints. It is a clean-room replacement for the legacy out-of-tree
``smd_rpcrouter``: instead of driving the shared-memory ring buffers directly,
it sits on top of the in-kernel ``rpmsg`` bus and uses whichever rpmsg backend
the platform provides (typically ``RPMSG_QCOM_SMD``).

The family is intentionally small. It does not interpret RPC arguments or
results, perform XDR (de)serialisation, or implement authentication flavours;
those belong to user space (or to a thin in-kernel client built on top). The
kernel's job is limited to:

* presenting a datagram socket bound to an RPC ``(program, version)`` pair;
* framing each datagram with the fixed 24-byte ONC RPC message header;
* routing inbound messages to the correct socket; and
* moving bytes across the rpmsg channel.

Design at a glance::

    user socket (SOCK_DGRAM, AF_QCONCRPC)
        |  bind(prog, vers) / sendmsg / recvmsg
        v
    af_qconcrpc.c        proto_ops, (prog,vers) routing table (RCU),
        |                xid -> sock table (IDR)
        v
    rpmsg_qconcrpc.c     rpmsg_driver bound to channel "SMD_RPCCALL"
        |                prepends/strips the 24-byte header
        v
    rpmsg core  ->  qcom_smd (or other backend)  ->  modem

Socket API
==========

Address
-------

.. code-block:: c

    struct sockaddr_qconcrpc {
            __kernel_sa_family_t    sq_family;  /* AF_QCONCRPC */
            __u32                   sq_prog;    /* RPC program number  */
            __u32                   sq_vers;    /* RPC program version */
    };

``sq_prog`` and ``sq_vers`` are in host byte order.

Only ``SOCK_DGRAM`` is supported. ``socket(AF_QCONCRPC, SOCK_DGRAM, 0)``
returns a socket that can act as an RPC client (the common case: the
applications processor calling the modem) and/or, once bound, receive inbound
CALLs for a given program.

Operations
----------

bind()
    Registers the socket as the owner of ``(sq_prog, sq_vers)``. Inbound CALLs
    for that pair are delivered to this socket. A program/version may be bound
    by only one socket (``-EADDRINUSE`` otherwise); a socket may be bound once
    (``-EINVAL`` on rebind).

connect()
    Records a default remote ``(prog, vers)`` so subsequent ``sendmsg()`` calls
    may omit ``msg_name``. No packets are exchanged.

sendmsg()
    Sends an RPC CALL. The destination ``(prog, vers)`` comes from ``msg_name``
    (a ``struct sockaddr_qconcrpc``) or, if absent, from a prior ``connect()``
    (``-EDESTADDRREQ`` if neither is available).

    **Payload convention:** the message begins with a 4-byte big-endian
    procedure number, followed by the opaque procedure arguments::

        +-----------------+--------------------------------+
        | be32 proc       | arguments (opaque to kernel)   |
        +-----------------+--------------------------------+

    The kernel pops ``proc`` and builds the 24-byte header (allocating a fresh
    XID); the arguments become the body. The minimum message length is 4 bytes.
    Returns ``-ENETDOWN`` if no rpmsg transport channel is currently bound.

recvmsg()
    Returns the body of an inbound CALL or REPLY (the 24-byte header has been
    stripped). If ``msg_name`` is supplied it is filled with the source
    ``(prog, vers)``. ``MSG_TRUNC`` is honoured.

poll()
    Standard datagram semantics (``datagram_poll``).

Wire format
===========

Every rpmsg packet is a fixed 24-byte header immediately followed by the body:

.. code-block:: c

    struct qconcrpc_hdr {
            __be32  xid;        /* transaction id                */
            __be32  type;       /* QCONCRPC_CALL or QCONCRPC_REPLY */
            __be32  rpcvers;    /* QCONCRPC_RPC_VERSION (2) for a CALL */
            __be32  prog;       /* program number                */
            __be32  vers;       /* program version               */
            __be32  proc;       /* procedure number              */
    };

All fields are big-endian (XDR / network byte order), matching the on-wire
representation the modem RPC endpoints expect. For a REPLY only ``xid`` and
``type`` are used for routing.

Routing
=======

Two tables in ``af_qconcrpc.c`` decide where an inbound message goes:

CALL (``type == QCONCRPC_CALL``)
    Looked up by ``(prog, vers)`` in an RCU-protected hash table populated by
    ``bind()``. Delivered to the bound server socket.

REPLY (``type == QCONCRPC_REPLY``)
    Looked up by ``xid`` in an IDR that maps each outstanding transaction to
    the socket that issued the CALL. ``sendmsg()`` allocates the XID and
    inserts the mapping; the REPLY consumes (removes) it.

Each socket also keeps a list of its outstanding XIDs so that ``close()`` can
drop them, ensuring a late REPLY can never be delivered to a freed socket.

Concurrency and context
========================

The rpmsg receive callback runs in **hardirq context** on the qcom_smd backend
(it is invoked from the SMD edge interrupt handler while a channel spinlock is
held). The receive path is written accordingly:

* skbs are allocated with ``GFP_ATOMIC`` and the transient rpmsg buffer is
  copied out immediately (never referenced after the callback returns);
* the ``(prog, vers)`` lookup is lock-free for readers (RCU); writers
  (``bind``/``release``) serialise on a spinlock and use
  ``synchronize_rcu()`` before a bound socket can be freed;
* the XID IDR is shared between ``sendmsg()`` (process context) and the
  receive callback (hardirq), so it is always taken with
  ``spin_lock_irqsave()``;
* delivery uses ``sock_queue_rcv_skb()``, which is safe from atomic context.

The transmit path (``qconcrpc_send_skb``) may sleep inside ``rpmsg_send()``,
so the pointer to the bound rpmsg device is protected by a mutex held across
the send; ``probe()``/``remove()`` take the same mutex when (un)publishing it.

Transport binding
=================

``rpmsg_qconcrpc.c`` registers an ``rpmsg_driver`` whose id table matches the
channel name ``"SMD_RPCCALL"``. When the backend announces that channel the
driver's ``probe()`` records the ``rpmsg_device`` and the family becomes ready
to send (``qconcrpc_transport_ready()``). ``remove()`` clears it.

The whole subsystem is a single module, ``qconcrpc.ko``, linking
``af_qconcrpc.o`` (socket core, owns ``module_init``/``module_exit``) and
``rpmsg_qconcrpc.o`` (transport). The socket family is registered first; the
rpmsg driver is registered from the module init via
``qconcrpc_transport_init()``.

Build / configuration
======================

``CONFIG_QCONCRPC`` (tristate) depends on ``RPMSG`` and ``NET``. A typical
configuration also enables an rpmsg backend, e.g. ``CONFIG_RPMSG_QCOM_SMD``
(which selects ``RPMSG`` and pulls in ``QCOM_SMEM`` / ``HWSPINLOCK`` /
``MAILBOX``).

.. note::

   Minimal bring-up defconfigs that disable networking entirely
   (``# CONFIG_NET is not set``) must enable ``CONFIG_NET`` before
   ``CONFIG_QCONCRPC`` can be selected.

Limitations and future work
===========================

* Server-side REPLY correlation: inbound CALLs are delivered as body-only
  datagrams with the source ``(prog, vers)`` in ``msg_name``. A server that
  needs to reply with the matching XID/procedure would need that metadata
  surfaced (e.g. via ancillary ``cmsg`` data); this is not yet implemented.
  The client path (issue CALL, receive XID-matched REPLY) is complete.
* No XDR, authentication (``AUTH_NONE`` assumed), or RPC port-mapper logic;
  these are deliberately left to user space.
* A single transport channel (``SMD_RPCCALL``) is supported.
