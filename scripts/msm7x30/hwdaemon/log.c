// SPDX-License-Identifier: GPL-2.0-only
/*
 * hwdaemon log target.
 *
 * Append to /tmp/hwdaemon.log (line-buffered, fflush after each
 * record) so `tail -F` from a serial console sees daemon state in
 * real time without us spamming kmsg via stderr -> /dev/kmsg from
 * inittab. log_open() is called once from main(); job threads call
 * log_msg() at any time.
 */

#include <errno.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "common.h"

#define HWDAEMON_LOG	"/tmp/hwdaemon.log"

static FILE *log_fp;

void log_open(void)
{
	log_fp = fopen(HWDAEMON_LOG, "ae");
	if (!log_fp) {
		/* Fall back to stderr so we at least see startup failure
		 * before inittab eats it. */
		log_fp = stderr;
		fprintf(stderr,
			"hwdaemon: open %s: %s; logging to stderr\n",
			HWDAEMON_LOG, strerror(errno));
	}
}

void log_msg(const char *fmt, ...)
{
	va_list ap;

	if (!log_fp)
		return;
	va_start(ap, fmt);
	vfprintf(log_fp, fmt, ap);
	va_end(ap);
	fputc('\n', log_fp);
	fflush(log_fp);
}

void log_warn(const char *fmt, ...)
{
	va_list ap;
	char buf[256];
	int fd;

	/*
	 * Format once into a stack buffer so the file and kmsg sides emit
	 * the same text. KERN_WARNING level is "<4>"; dmesg shows it
	 * highlighted and serial-console picks it up via printk routing.
	 */
	va_start(ap, fmt);
	vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);

	if (log_fp) {
		fputs(buf, log_fp);
		fputc('\n', log_fp);
		fflush(log_fp);
	}

	fd = open("/dev/kmsg", O_WRONLY | O_CLOEXEC);
	if (fd >= 0) {
		/* dprintf would be tidy here but pulls _GNU_SOURCE; cheap
		 * to just write twice. */
		(void)write(fd, "<4>hwdaemon: ", 13);
		(void)write(fd, buf, strlen(buf));
		(void)write(fd, "\n", 1);
		close(fd);
	}
}
