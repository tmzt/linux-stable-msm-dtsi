// SPDX-License-Identifier: GPL-2.0
/*
 * evdev-watch: minimal /dev/input/eventN dumper for MSM7x30 bring-up.
 *
 * Usage:
 *   evdev-watch                  # default /dev/input/event0
 *   evdev-watch /dev/input/event1
 *   evdev-watch 1                # shorthand: /dev/input/event1
 *
 * Prints one line per input_event:
 *   type=EV_KEY code=KEY_Q (16) value=1
 *
 * Static-linked busybox-style. No keymap tables -- just the kernel
 * KEY_* name registry, looked up via a small embedded table for the
 * keys Speedy actually has wired (qwerty matrix + vol rocker + lid).
 */

#include <errno.h>
#include <fcntl.h>
#include <linux/input.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

struct code_name {
	int code;
	const char *name;
};

static const struct code_name ev_types[] = {
	{ EV_SYN, "EV_SYN" }, { EV_KEY, "EV_KEY" }, { EV_REL, "EV_REL" },
	{ EV_ABS, "EV_ABS" }, { EV_MSC, "EV_MSC" }, { EV_SW,  "EV_SW"  },
	{ EV_LED, "EV_LED" }, { EV_SND, "EV_SND" }, { EV_REP, "EV_REP" },
	{ 0, NULL }
};

/* Speedy's matrix keymap + vol rocker + lid, in one flat table. Codes
 * not listed print as raw decimal. */
static const struct code_name key_names[] = {
	{ KEY_RESERVED,    "KEY_RESERVED" },
	{ KEY_ESC,         "KEY_ESC" },
	{ KEY_1, "KEY_1" }, { KEY_2, "KEY_2" }, { KEY_3, "KEY_3" },
	{ KEY_4, "KEY_4" }, { KEY_5, "KEY_5" }, { KEY_6, "KEY_6" },
	{ KEY_7, "KEY_7" }, { KEY_8, "KEY_8" }, { KEY_9, "KEY_9" },
	{ KEY_0, "KEY_0" },
	{ KEY_Q, "KEY_Q" }, { KEY_W, "KEY_W" }, { KEY_E, "KEY_E" },
	{ KEY_R, "KEY_R" }, { KEY_T, "KEY_T" }, { KEY_Y, "KEY_Y" },
	{ KEY_U, "KEY_U" }, { KEY_I, "KEY_I" }, { KEY_O, "KEY_O" },
	{ KEY_P, "KEY_P" },
	{ KEY_A, "KEY_A" }, { KEY_S, "KEY_S" }, { KEY_D, "KEY_D" },
	{ KEY_F, "KEY_F" }, { KEY_G, "KEY_G" }, { KEY_H, "KEY_H" },
	{ KEY_J, "KEY_J" }, { KEY_K, "KEY_K" }, { KEY_L, "KEY_L" },
	{ KEY_Z, "KEY_Z" }, { KEY_X, "KEY_X" }, { KEY_C, "KEY_C" },
	{ KEY_V, "KEY_V" }, { KEY_B, "KEY_B" }, { KEY_N, "KEY_N" },
	{ KEY_M, "KEY_M" },
	{ KEY_COMMA,       "KEY_COMMA" },
	{ KEY_DOT,         "KEY_DOT" },
	{ KEY_QUESTION,    "KEY_QUESTION" },
	{ KEY_SPACE,       "KEY_SPACE" },
	{ KEY_BACKSPACE,   "KEY_BACKSPACE" },
	{ KEY_ENTER,       "KEY_ENTER" },
	{ KEY_LEFTSHIFT,   "KEY_LEFTSHIFT" },
	{ KEY_LEFTALT,     "KEY_LEFTALT" },
	{ KEY_UP,          "KEY_UP" },
	{ KEY_DOWN,        "KEY_DOWN" },
	{ KEY_LEFT,        "KEY_LEFT" },
	{ KEY_RIGHT,       "KEY_RIGHT" },
	{ KEY_MENU,        "KEY_MENU" },
	{ KEY_SEARCH,      "KEY_SEARCH" },
	{ KEY_EMAIL,       "KEY_EMAIL" },
	{ KEY_POWER,       "KEY_POWER" },
	{ KEY_VOLUMEUP,    "KEY_VOLUMEUP" },
	{ KEY_VOLUMEDOWN,  "KEY_VOLUMEDOWN" },
	{ KEY_HOME,        "KEY_HOME" },
	{ KEY_BACK,        "KEY_BACK" },
	{ 0, NULL }
};

static const struct code_name sw_names[] = {
	{ SW_LID,          "SW_LID" },
	{ SW_HEADPHONE_INSERT, "SW_HEADPHONE_INSERT" },
	{ 0, NULL }
};

static const char *lookup(const struct code_name *tbl, int code)
{
	for (; tbl->name; tbl++)
		if (tbl->code == code)
			return tbl->name;
	return NULL;
}

static void resolve_path(char *out, size_t out_sz, const char *arg)
{
	if (arg[0] >= '0' && arg[0] <= '9' && !arg[1])
		snprintf(out, out_sz, "/dev/input/event%c", arg[0]);
	else
		snprintf(out, out_sz, "%s", arg);
}

int main(int argc, char **argv)
{
	char path[64];
	char name[128] = "?";
	struct input_event ev;
	int fd;

	resolve_path(path, sizeof(path),
		     argc > 1 ? argv[1] : "/dev/input/event0");

	fd = open(path, O_RDONLY);
	if (fd < 0) {
		fprintf(stderr, "evdev-watch: open(%s): %s\n",
			path, strerror(errno));
		return 1;
	}

	if (ioctl(fd, EVIOCGNAME(sizeof(name)), name) < 0)
		snprintf(name, sizeof(name), "?");

	printf("evdev-watch: %s = \"%s\" (Ctrl-C to stop)\n", path, name);
	fflush(stdout);

	for (;;) {
		ssize_t n = read(fd, &ev, sizeof(ev));
		if (n != sizeof(ev)) {
			if (n < 0 && errno == EINTR)
				continue;
			fprintf(stderr, "evdev-watch: short read (%zd): %s\n",
				n, strerror(errno));
			break;
		}
		const char *tname = lookup(ev_types, ev.type);
		const char *cname = NULL;
		if (ev.type == EV_KEY)
			cname = lookup(key_names, ev.code);
		else if (ev.type == EV_SW)
			cname = lookup(sw_names, ev.code);

		if (ev.type == EV_SYN) {
			/* SYN_REPORT is the per-frame separator; print
			 * a blank line so multi-key chords stay visually
			 * grouped without flooding. */
			printf("\n");
		} else if (tname && cname) {
			printf("%s %s (%d) value=%d\n",
			       tname, cname, ev.code, ev.value);
		} else if (tname) {
			printf("%s code=%d value=%d\n",
			       tname, ev.code, ev.value);
		} else {
			printf("type=%d code=%d value=%d\n",
			       ev.type, ev.code, ev.value);
		}
		fflush(stdout);
	}

	close(fd);
	return 0;
}
