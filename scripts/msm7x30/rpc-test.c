/*
 * rpc-test: minimal AF_QCONCRPC socket-based RPC test utility for
 * MSM7x30 bring-up. Issues a single synchronous ONC RPC call to the
 * modem-side service identified by (program, version) and prints the
 * reply.
 *
 * Counterpart to the /sys/bus/qconcrpc/devices/<dev>/call sysfs
 * attribute -- this tool exercises the same backend through the
 * production socket interface so any wire-format quirks specific to
 * the userspace path also get tested.
 *
 * Usage:
 *   rpc-test <prog_hex> <vers_hex> <proc_dec> [hex_byte ...]
 *
 * Examples:
 *   # pm_lib SET_VIB_ON_OFF=21, level=3000
 *   rpc-test 30000061 30001 21 00 00 0b b8
 *
 *   # HSUSB_API init_phy=2, no args
 *   rpc-test 30000064 10002 2
 *
 *   # ping_mdm NULL=0, no args (cheap "is the modem alive" probe)
 *   rpc-test 30100002 0 0
 *
 * Hex bytes can be in any reasonable layout: "00000bb8", "00 00 0b b8",
 * "00,00,0b,b8", "00:00:0b:b8" all decode the same.
 *
 * Statically linked to live next to busybox in the bring-up initramfs.
 *
 * SPDX-License-Identifier: GPL-2.0
 */

#include <ctype.h>
#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>

/* AF/PF numbers reserved for QCONCRPC. Hardcoded so we don't depend on
 * a libc that knows about the new family. */
#define AF_QCONCRPC	46
#define PF_QCONCRPC	46

/* Mirrors include/uapi/linux/qconcrpc.h struct sockaddr_qconcrpc. */
struct sockaddr_qconcrpc {
	uint16_t sq_family;
	uint32_t sq_prog;
	uint32_t sq_vers;
};

static int hexdigit(int c)
{
	if (c >= '0' && c <= '9') return c - '0';
	if (c >= 'a' && c <= 'f') return c - 'a' + 10;
	if (c >= 'A' && c <= 'F') return c - 'A' + 10;
	return -1;
}

/* Decode a single argv hex chunk (e.g. "00000bb8" or "00,00,0b,b8") into
 * @out, appending to *@len. Tolerant of separators between byte pairs.
 * Returns 0 on success, -1 on parse error. */
static int parse_hex_chunk(const char *src, uint8_t *out, size_t cap,
			   size_t *len)
{
	int hi = -1, lo;

	while (*src) {
		if (*src == ' ' || *src == '\t' || *src == ':' ||
		    *src == ',' || *src == '-') {
			if (hi >= 0)
				return -1;
			src++;
			continue;
		}
		lo = hexdigit((unsigned char)*src++);
		if (lo < 0)
			return -1;
		if (hi < 0) {
			hi = lo;
		} else {
			if (*len >= cap)
				return -1;
			out[(*len)++] = (uint8_t)((hi << 4) | lo);
			hi = -1;
		}
	}
	return hi >= 0 ? -1 : 0;
}

static void usage(const char *argv0)
{
	fprintf(stderr,
		"usage: %s <prog_hex> <vers_hex> <proc_dec> [hex_byte ...]\n"
		"example:\n"
		"  %s 30000061 30001 21 00 00 0b b8\n",
		argv0, argv0);
	exit(2);
}

int main(int argc, char **argv)
{
	struct sockaddr_qconcrpc dst = { .sq_family = AF_QCONCRPC };
	uint8_t buf[1024];
	uint8_t reply[1024];
	size_t args_len = 0;
	unsigned long prog, vers;
	unsigned int proc;
	int sock;
	ssize_t n;
	struct timeval tv;
	char *endp;
	int i;

	if (argc < 4)
		usage(argv[0]);

	prog = strtoul(argv[1], &endp, 16);
	if (*endp || prog > 0xffffffffUL) usage(argv[0]);
	vers = strtoul(argv[2], &endp, 16);
	if (*endp || vers > 0xffffffffUL) usage(argv[0]);
	proc = (unsigned int)strtoul(argv[3], &endp, 10);
	if (*endp) usage(argv[0]);

	dst.sq_prog = (uint32_t)prog;
	dst.sq_vers = (uint32_t)vers;

	/* Layout the sendmsg payload: [__be32 proc][args...]. The kernel
	 * (af_qconcrpc.c::qconcrpc_sendmsg) consumes the first four bytes
	 * as the procedure number and treats the rest as the procedure
	 * argument buffer (already big-endian / XDR-encoded by the caller). */
	buf[0] = (proc >> 24) & 0xff;
	buf[1] = (proc >> 16) & 0xff;
	buf[2] = (proc >>  8) & 0xff;
	buf[3] = (proc      ) & 0xff;
	args_len = 4;

	for (i = 4; i < argc; i++) {
		size_t before = args_len;

		if (parse_hex_chunk(argv[i], buf, sizeof(buf), &args_len) < 0) {
			fprintf(stderr, "%s: bad hex argument: '%s'\n",
				argv[0], argv[i]);
			return 2;
		}
		if (args_len == before) {
			fprintf(stderr,
				"%s: hex argument '%s' decoded to 0 bytes\n",
				argv[0], argv[i]);
			return 2;
		}
	}

	sock = socket(PF_QCONCRPC, SOCK_DGRAM, 0);
	if (sock < 0) {
		fprintf(stderr, "%s: socket(AF_QCONCRPC): %s\n",
			argv[0], strerror(errno));
		return 1;
	}

	/* 2 second receive timeout -- the modem typically replies in tens
	 * of milliseconds. A timeout here usually means PROG/VERS aren't
	 * advertised at all and the kernel never matched the reply. */
	tv.tv_sec = 2;
	tv.tv_usec = 0;
	setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

	n = sendto(sock, buf, args_len, 0,
		   (struct sockaddr *)&dst, sizeof(dst));
	if (n < 0) {
		fprintf(stderr, "%s: sendto: %s\n",
			argv[0], strerror(errno));
		close(sock);
		return 1;
	}

	n = recv(sock, reply, sizeof(reply), 0);
	if (n < 0) {
		fprintf(stderr, "%s: recv: %s\n",
			argv[0], strerror(errno));
		close(sock);
		return 1;
	}

	close(sock);

	printf("status=0 reply_len=%zd reply=", n);
	for (i = 0; i < n; i++)
		printf("%02x", reply[i]);
	printf("\n");
	return 0;
}
