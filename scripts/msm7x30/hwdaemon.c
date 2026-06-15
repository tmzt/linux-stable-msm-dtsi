// SPDX-License-Identifier: GPL-2.0-only
/*
 * hwdaemon -- userspace event glue.
 *
 * Spawns one pthread per job. Each job has its own input source and
 * its own response; the daemon itself just owns startup, the job
 * table, and join-on-exit semantics. Add new jobs by appending to
 * @jobs[] and writing a void *thread function.
 *
 * Currently registered jobs:
 *   slider-monitor   -- track SW_LID transitions from the
 *                       slider-switch gpio-keys node, drive fbcon
 *                       rotation accordingly.
 *
 * inittab respawns the daemon on exit, so any single job dying takes
 * the whole daemon down and a fresh process picks up clean state.
 */

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>

#include <linux/input.h>

#define ARRAY_SIZE(a)	(sizeof(a) / sizeof((a)[0]))
#define BIT_WORD(b)	((b) / (8 * sizeof(unsigned long)))
#define BIT_MASK(b)	(1UL << ((b) % (8 * sizeof(unsigned long))))
#define BITS_TO_LONGS(n) \
	(((n) + 8 * sizeof(unsigned long) - 1) / (8 * sizeof(unsigned long)))

#define FBCON_ROTATE	"/sys/class/graphics/fbcon/rotate"
#define KBD_BACKLIGHT	"/sys/class/leds/speedy:white:kbd-backlight/brightness"
#define HWDAEMON_LOG	"/tmp/hwdaemon.log"

/* ------------------------------------------------------------------ */
/* logging                                                            */
/*                                                                    */
/* Append to /tmp/hwdaemon.log (line-buffered, fflush after each       */
/* record) so `tail -F` from a serial console sees daemon state in    */
/* real time without us spamming kmsg via stderr -> /dev/kmsg from    */
/* inittab.                                                           */

static FILE *log_fp;

static void log_open(void)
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

static void log_msg(const char *fmt, ...)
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

/* ------------------------------------------------------------------ */
/* helpers                                                            */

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

/* ------------------------------------------------------------------ */
/* slider-monitor job                                                 */
/*                                                                    */
/* Reads SW_KEYPAD_SLIDE transitions and drives two device knobs in   */
/* sync from the same thread:                                         */
/*   /sys/class/graphics/fbcon/rotate                                 */
/*     SW_KEYPAD_SLIDE = 1 (qwerty slid out) -> "1" (90 deg)          */
/*     SW_KEYPAD_SLIDE = 0 (qwerty stowed)   -> "0" (upright)         */
/*   /sys/class/leds/speedy:white:kbd-backlight/brightness            */
/*     SW_KEYPAD_SLIDE = 1 -> "63" (full duty)                        */
/*     SW_KEYPAD_SLIDE = 0 -> "0"  (off)                              */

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
		/* LED may legitimately not exist (built without LPG, or
		 * board doesn't have the rail). Log once at error level
		 * so it's visible but don't treat it as a fatal seed. */
		log_msg("slider-monitor: write %s -> %s failed: %s",
		     KBD_BACKLIGHT, kbd_bl, strerror(-ret));
		if (!first_err)
			first_err = ret;
	}
	return first_err;
}

#define SLIDER_POLL_MS	200	/* state-check cadence */
#define SLIDER_RESCAN_MS	2000	/* device-rediscovery cadence */

static void *slider_monitor(void *unused)
{
	(void)unused;

	/*
	 * Outer (re)scan loop: each iteration tries to find the input
	 * device that exposes SW_KEYPAD_SLIDE. If the device doesn't
	 * exist yet (gpio-keys hasn't registered), or if we lost the
	 * one we had, we sleep SLIDER_RESCAN_MS and try again forever.
	 * The thread never exits voluntarily -- previous versions
	 * returned NULL after a timeout and let inittab respawn us, but
	 * that turned out to be flaky on heavy IO (respawn could race
	 * the rest of init).
	 *
	 * Inner loop: poll EVIOCGSW every SLIDER_POLL_MS to read the
	 * current switch state. Apply changes when state differs from
	 * last seen. Polling beats the event-driven read() path because
	 * (a) it survives kernel-queued events lost across a gpio-keys
	 * rebind, and (b) it self-corrects if a sysfs writer (or another
	 * hwdaemon job) clobbers fbcon/rotate while the keyboard is
	 * still stowed/extended.
	 */
	unsigned int rescan_attempts = 0;

	for (;;) {
		unsigned long sw_state[BITS_TO_LONGS(SW_CNT)];
		char dev[64];
		char name[128] = { 0 };
		char sysfs[128] = { 0 };
		int fd, last_state = -1, ret;

		if (scan_evdev_with_sw(SW_KEYPAD_SLIDE, dev, sizeof(dev)) < 0) {
			/*
			 * Heartbeat every ~10 s (every 5 rescans at 2 s
			 * cadence) so a stuck "no slider device" condition
			 * is visible in /tmp/hwdaemon.log without spamming
			 * once per cycle.
			 */
			if (rescan_attempts++ % 5 == 0)
				log_msg("slider-monitor: no input device exposes"
					" SW_KEYPAD_SLIDE yet (rescan #%u)",
					rescan_attempts);
			usleep(SLIDER_RESCAN_MS * 1000);
			continue;
		}
		rescan_attempts = 0;

		/*
		 * Resolve the sysfs node for the evdev so the log line is
		 * trace-able back to the underlying gpio-keys device, not
		 * just the (possibly renumbered) /dev/input/eventN name.
		 */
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

		/* EVIOCGNAME is what `lsinput` prints; correlates with the
		 * gpio-keys DT node's "label" property. */
		if (ioctl(fd, EVIOCGNAME(sizeof(name)), name) < 0)
			snprintf(name, sizeof(name), "(EVIOCGNAME: %s)",
				 strerror(errno));

		log_msg("slider-monitor: found device %s (name=\"%s\","
			" sysfs=%s)", dev, name, sysfs);
		log_msg("slider-monitor: opened fd %d on %s", fd, dev);

		/*
		 * Seed the state machine: first poll always applies so the
		 * rotation file matches reality on startup regardless of
		 * what userspace last wrote there.
		 */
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
		/* Fall through to outer loop -- scan_evdev_with_sw runs
		 * again to rediscover the (possibly renumbered) device. */
	}
	/* unreachable */
	return NULL;
}

/* ------------------------------------------------------------------ */
/* job table                                                          */

struct hwdaemon_job {
	const char *name;
	void *(*fn)(void *);
	void *arg;
};

static const struct hwdaemon_job jobs[] = {
	{ "slider-monitor", slider_monitor, NULL },
};

/* ------------------------------------------------------------------ */
/* main                                                               */

int main(int argc, char **argv)
{
	pthread_t tids[ARRAY_SIZE(jobs)];
	size_t i;

	(void)argc; (void)argv;

	log_open();
	log_msg("hwdaemon: starting %zu job(s)", ARRAY_SIZE(jobs));
	for (i = 0; i < ARRAY_SIZE(jobs); i++) {
		int err = pthread_create(&tids[i], NULL, jobs[i].fn,
					 jobs[i].arg);
		if (err) {
			log_msg("hwdaemon: pthread_create %s: %s",
			     jobs[i].name, strerror(err));
			return 1;
		}
		log_msg("hwdaemon: spawned %s", jobs[i].name);
	}

	/*
	 * Join the first job to exit; inittab will respawn us and a fresh
	 * process will recover all jobs cleanly.
	 */
	for (i = 0; i < ARRAY_SIZE(jobs); i++)
		pthread_join(tids[i], NULL);

	log_msg("hwdaemon: all jobs exited");
	return 0;
}
