// SPDX-License-Identifier: GPL-2.0-only
/*
 * slider-monitor job.
 *
 * Polls SW_KEYPAD_SLIDE on the slider-switch gpio-keys input device
 * and drives two device knobs in sync from the same thread:
 *
 *   /sys/class/graphics/fbcon/rotate
 *     SW_KEYPAD_SLIDE = 1 (qwerty slid out) -> "1" (90 deg)
 *     SW_KEYPAD_SLIDE = 0 (qwerty stowed)   -> "0" (upright)
 *   /sys/class/leds/speedy:white:kbd-backlight/brightness
 *     SW_KEYPAD_SLIDE = 1 -> "63" (full duty)
 *     SW_KEYPAD_SLIDE = 0 -> "0"  (off)
 */

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <linux/input.h>

#include "common.h"

#define FBCON_ROTATE	"/sys/class/graphics/fbcon/rotate"
#define KBD_BACKLIGHT	"/sys/class/leds/speedy:white:kbd-backlight/brightness"

#define BIT_WORD(b)	((b) / (8 * sizeof(unsigned long)))
#define BIT_MASK(b)	(1UL << ((b) % (8 * sizeof(unsigned long))))
#define BITS_TO_LONGS(n) \
	(((n) + 8 * sizeof(unsigned long) - 1) / (8 * sizeof(unsigned long)))

#define SLIDER_POLL_MS		200	/* state-check cadence */
#define SLIDER_RESCAN_MS	2000	/* device-rediscovery cadence */

static int write_str(const char *path, const char *value)
{
	int fd, ret = 0;
	ssize_t n;

	fd = open(path, O_WRONLY | O_CLOEXEC);
	if (fd < 0)
		return -errno;
	n = write(fd, value, strlen(value));
	if (n < 0)
		ret = -errno;
	close(fd);
	return ret;
}

static bool test_bit(const unsigned long *bits, unsigned int bit)
{
	return (bits[BIT_WORD(bit)] & BIT_MASK(bit)) != 0;
}

/*
 * Walk /dev/input/event* and return the path of the first device whose
 * EV_SW bitmap exposes @sw_code. Caller-owned buffer @out must be at
 * least @out_sz bytes. Returns 0 on found, -ENOENT otherwise.
 */
static int scan_evdev_with_sw(unsigned int sw_code, char *out, size_t out_sz)
{
	DIR *dir;
	struct dirent *d;
	unsigned long ev_bits[BITS_TO_LONGS(EV_CNT)];
	unsigned long sw_bits[BITS_TO_LONGS(SW_CNT)];
	int found = -ENOENT;

	dir = opendir("/dev/input");
	if (!dir)
		return -errno;

	while ((d = readdir(dir))) {
		char path[64];
		int fd;

		if (strncmp(d->d_name, "event", 5))
			continue;
		snprintf(path, sizeof(path), "/dev/input/%s", d->d_name);
		fd = open(path, O_RDONLY | O_CLOEXEC);
		if (fd < 0)
			continue;

		memset(ev_bits, 0, sizeof(ev_bits));
		memset(sw_bits, 0, sizeof(sw_bits));
		if (ioctl(fd, EVIOCGBIT(0, sizeof(ev_bits)), ev_bits) < 0 ||
		    !test_bit(ev_bits, EV_SW)) {
			close(fd);
			continue;
		}
		if (ioctl(fd, EVIOCGBIT(EV_SW, sizeof(sw_bits)), sw_bits) < 0 ||
		    !test_bit(sw_bits, sw_code)) {
			close(fd);
			continue;
		}

		snprintf(out, out_sz, "%s", path);
		close(fd);
		found = 0;
		break;
	}
	closedir(dir);
	return found;
}

static int slider_apply(int slide_state)
{
	const char *rotate = slide_state ? "1\n" : "0\n";
	const char *kbd_bl = slide_state ? "63\n" : "0\n";
	int ret, first_err = 0;

	ret = write_str(FBCON_ROTATE, rotate);
	if (ret < 0) {
		log_msg("slider-monitor: write %s -> %s failed: %s",
			FBCON_ROTATE, rotate, strerror(-ret));
		first_err = ret;
	}
	ret = write_str(KBD_BACKLIGHT, kbd_bl);
	if (ret < 0) {
		log_msg("slider-monitor: write %s -> %s failed: %s",
			KBD_BACKLIGHT, kbd_bl, strerror(-ret));
		if (!first_err)
			first_err = ret;
	}
	return first_err;
}

void *slider_monitor(void *unused)
{
	(void)unused;

	unsigned int rescan_attempts = 0;

	for (;;) {
		unsigned long sw_state[BITS_TO_LONGS(SW_CNT)];
		char dev[64];
		char name[128] = { 0 };
		char sysfs[128] = { 0 };
		int fd, last_state = -1, ret;

		if (scan_evdev_with_sw(SW_KEYPAD_SLIDE, dev, sizeof(dev)) < 0) {
			if (rescan_attempts++ % 5 == 0)
				log_msg("slider-monitor: no input device exposes"
					" SW_KEYPAD_SLIDE yet (rescan #%u)",
					rescan_attempts);
			usleep(SLIDER_RESCAN_MS * 1000);
			continue;
		}
		rescan_attempts = 0;

		{
			char link[64];
			ssize_t n;

			snprintf(link, sizeof(link),
				 "/sys/class/input/%s/device",
				 strrchr(dev, '/') + 1);
			n = readlink(link, sysfs, sizeof(sysfs) - 1);
			if (n > 0)
				sysfs[n] = '\0';
			else
				snprintf(sysfs, sizeof(sysfs), "(readlink: %s)",
					 strerror(errno));
		}

		fd = open(dev, O_RDONLY | O_CLOEXEC);
		if (fd < 0) {
			log_msg("slider-monitor: found %s but open failed: %s;"
				" retrying in %d ms",
				dev, strerror(errno), SLIDER_RESCAN_MS);
			usleep(SLIDER_RESCAN_MS * 1000);
			continue;
		}

		if (ioctl(fd, EVIOCGNAME(sizeof(name)), name) < 0)
			snprintf(name, sizeof(name), "(EVIOCGNAME: %s)",
				 strerror(errno));

		log_msg("slider-monitor: found device %s (name=\"%s\","
			" sysfs=%s)", dev, name, sysfs);
		log_msg("slider-monitor: opened fd %d on %s", fd, dev);

		for (;;) {
			int state;

			memset(sw_state, 0, sizeof(sw_state));
			ret = ioctl(fd, EVIOCGSW(sizeof(sw_state)), sw_state);
			if (ret < 0) {
				log_msg("slider-monitor: EVIOCGSW failed: %s;"
					" rescanning device",
					strerror(errno));
				break;
			}
			state = test_bit(sw_state, SW_KEYPAD_SLIDE) ? 1 : 0;

			if (state != last_state) {
				log_msg("slider-monitor: SW_KEYPAD_SLIDE %d -> %d",
					last_state, state);
				slider_apply(state);
				last_state = state;
			}

			usleep(SLIDER_POLL_MS * 1000);
		}

		close(fd);
	}
	/* unreachable */
	return NULL;
}
