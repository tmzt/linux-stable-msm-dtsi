// SPDX-License-Identifier: GPL-2.0
/*
 * gpio-watch: walk /dev/gpiochipN and dump per-line state via the
 * upstream GPIO uapi v2 ioctls. Bring-up tool for MSM7x30 -- shows
 * which gpiochips are present, who owns each line, current direction
 * and bias, and (for lines we can request transiently) the current
 * level.
 *
 * Usage:
 *   gpio-watch                       # one-shot, every /dev/gpiochipN
 *   gpio-watch 0                     # one-shot /dev/gpiochip0
 *   gpio-watch /dev/gpiochip2        # one specific chip
 *   gpio-watch 1 0-7                 # chip1 lines 0..7 only
 *   gpio-watch -w                    # watch all chips, redraw every 500 ms
 *   gpio-watch -w 2                  # watch chip 2 only
 *   gpio-watch -w -i 200 2 0-15      # watch chip 2 lines 0..15, 200 ms
 *
 * Static-linked busybox-style. Uses only <linux/gpio.h> v2 API
 * (LINEINFO ioctl works without requesting the line; LINE request
 * + GET_VALUES used only for lines currently free).
 */

#include <errno.h>
#include <fcntl.h>
#include <linux/gpio.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>

static const char *dir_name(uint64_t f)
{
	if (f & GPIO_V2_LINE_FLAG_INPUT)  return "in ";
	if (f & GPIO_V2_LINE_FLAG_OUTPUT) return "out";
	return "?  ";
}

static const char *bias_name(uint64_t f)
{
	if (f & GPIO_V2_LINE_FLAG_BIAS_PULL_UP)   return "pull-up";
	if (f & GPIO_V2_LINE_FLAG_BIAS_PULL_DOWN) return "pull-dn";
	if (f & GPIO_V2_LINE_FLAG_BIAS_DISABLED)  return "bias-dis";
	return "-";
}

static const char *drive_name(uint64_t f)
{
	if (f & GPIO_V2_LINE_FLAG_OPEN_DRAIN)  return "od ";
	if (f & GPIO_V2_LINE_FLAG_OPEN_SOURCE) return "os ";
	return "pp ";
}

static int try_read_value(int fd, unsigned int offset, int *out)
{
	struct gpio_v2_line_request req = {0};
	struct gpio_v2_line_values vals = { .mask = 1 };
	int ret;

	req.num_lines = 1;
	req.offsets[0] = offset;
	req.config.flags = GPIO_V2_LINE_FLAG_INPUT;
	snprintf(req.consumer, sizeof(req.consumer), "gpio-watch");

	if (ioctl(fd, GPIO_V2_GET_LINE_IOCTL, &req) < 0)
		return -errno;

	ret = ioctl(req.fd, GPIO_V2_LINE_GET_VALUES_IOCTL, &vals);
	if (ret < 0)
		ret = -errno;
	else
		*out = vals.bits & 1;

	close(req.fd);
	return ret;
}

static void dump_chip(const char *path, int lo, int hi)
{
	int fd = open(path, O_RDONLY);
	if (fd < 0) {
		if (errno != ENOENT)
			fprintf(stderr, "gpio-watch: open(%s): %s\n",
				path, strerror(errno));
		return;
	}

	struct gpiochip_info info;
	if (ioctl(fd, GPIO_GET_CHIPINFO_IOCTL, &info) < 0) {
		fprintf(stderr, "gpio-watch: %s GET_CHIPINFO: %s\n",
			path, strerror(errno));
		close(fd);
		return;
	}

	printf("%s  label=%-24.24s name=%-16.16s lines=%u\n",
	       path, info.label, info.name, info.lines);

	if (lo < 0) lo = 0;
	if (hi < 0 || (unsigned)hi >= info.lines) hi = (int)info.lines - 1;

	for (int i = lo; i <= hi; i++) {
		struct gpio_v2_line_info line = { .offset = (uint32_t)i };
		if (ioctl(fd, GPIO_V2_GET_LINEINFO_IOCTL, &line) < 0)
			continue;

		const char *used = (line.flags & GPIO_V2_LINE_FLAG_USED)
				   ? "USED" : "    ";
		const char *al = (line.flags & GPIO_V2_LINE_FLAG_ACTIVE_LOW)
				 ? "AL" : "AH";

		printf("  [%3u] %s %s %s drv=%s bias=%-8s",
		       line.offset, used,
		       dir_name(line.flags),
		       al,
		       drive_name(line.flags),
		       bias_name(line.flags));

		if (line.name[0])
			printf(" name=\"%.32s\"", line.name);
		if (line.consumer[0])
			printf(" consumer=\"%.32s\"", line.consumer);

		if (!(line.flags & GPIO_V2_LINE_FLAG_USED)) {
			int v = -1;
			int rc = try_read_value(fd, line.offset, &v);
			if (rc == 0)
				printf(" value=%d", v);
			else
				printf(" value=? (%s)", strerror(-rc));
		}

		printf("\n");
	}

	close(fd);
}

static int parse_range(const char *s, int *lo, int *hi)
{
	char *dash = strchr(s, '-');
	*lo = atoi(s);
	if (dash)
		*hi = atoi(dash + 1);
	else
		*hi = *lo;
	return 0;
}

static void resolve_chip(char *out, size_t out_sz, const char *arg)
{
	if (arg[0] >= '0' && arg[0] <= '9' && !arg[1])
		snprintf(out, out_sz, "/dev/gpiochip%c", arg[0]);
	else if (arg[0] >= '0' && arg[0] <= '9' && arg[1] >= '0' && arg[1] <= '9' && !arg[2])
		snprintf(out, out_sz, "/dev/gpiochip%c%c", arg[0], arg[1]);
	else
		snprintf(out, out_sz, "%s", arg);
}

static volatile sig_atomic_t stop_flag;

static void on_sigint(int sig)
{
	(void)sig;
	stop_flag = 1;
}

static void dump_session(const char *path_arg, int lo, int hi)
{
	if (path_arg) {
		char path[64];
		resolve_chip(path, sizeof(path), path_arg);
		dump_chip(path, lo, hi);
	} else {
		for (int n = 0; n < 32; n++) {
			char path[32];
			snprintf(path, sizeof(path), "/dev/gpiochip%d", n);
			dump_chip(path, -1, -1);
		}
	}
}

static void usage(void)
{
	fprintf(stderr,
		"Usage: gpio-watch [-w] [-i MS] [chip [lo[-hi]]]\n"
		"  -w        watch (clear+redraw on each tick)\n"
		"  -i MS     interval in ms (default 500; only with -w)\n"
		"  chip      /dev/gpiochipN or just N\n"
		"  lo[-hi]   restrict to line offset(s)\n");
}

int main(int argc, char **argv)
{
	int watch = 0;
	int interval_ms = 500;
	int argi = 1;
	int lo = -1, hi = -1;
	const char *chip_arg = NULL;

	while (argi < argc && argv[argi][0] == '-') {
		if (!strcmp(argv[argi], "-w")) {
			watch = 1;
			argi++;
		} else if (!strcmp(argv[argi], "-i") && argi + 1 < argc) {
			interval_ms = atoi(argv[argi + 1]);
			if (interval_ms < 50)
				interval_ms = 50;
			argi += 2;
		} else if (!strcmp(argv[argi], "-h") ||
			   !strcmp(argv[argi], "--help")) {
			usage();
			return 0;
		} else {
			fprintf(stderr, "gpio-watch: unknown option %s\n",
				argv[argi]);
			usage();
			return 2;
		}
	}

	if (argi < argc)
		chip_arg = argv[argi++];
	if (argi < argc)
		parse_range(argv[argi++], &lo, &hi);

	if (!watch) {
		dump_session(chip_arg, lo, hi);
		return 0;
	}

	signal(SIGINT, on_sigint);
	signal(SIGTERM, on_sigint);

	while (!stop_flag) {
		/* CSI 2J = clear screen, CSI H = cursor home. */
		fputs("\x1b[2J\x1b[H", stdout);

		struct timespec ts;
		clock_gettime(CLOCK_MONOTONIC, &ts);
		printf("gpio-watch -w (interval=%d ms, t=%lld.%03ld) -- Ctrl-C to stop\n\n",
		       interval_ms,
		       (long long)ts.tv_sec, ts.tv_nsec / 1000000);

		dump_session(chip_arg, lo, hi);
		fflush(stdout);

		usleep((useconds_t)interval_ms * 1000);
	}
	/* Leave the terminal at a sensible place on exit. */
	fputs("\n", stdout);
	return 0;
}
