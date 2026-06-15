// SPDX-License-Identifier: GPL-2.0-only
/*
 * battery-monitor job.
 *
 * Polls /sys/class/power_supply/battery/voltage_now periodically and
 * logs:
 *   - a one-line summary every BATTERY_POLL_MS (low-frequency
 *     heartbeat -- handy for tail -F debugging)
 *   - a WARN-level line each time voltage crosses below a configured
 *     threshold, regardless of charger online state. Charging on
 *     Speedy isn't actually happening on USB-only links (TPS65200
 *     stays in low-current mode without modem cooperation), so the
 *     warning fires even when /sys/.../usb/online = 1.
 *
 * The voltage source is the PCOM-backed battery driver
 * (qcom-pcom-battery-msm7x30), which has to be modprobed before the
 * sysfs node appears. We treat ENOENT on the sysfs read as "driver
 * not loaded yet" and retry slowly instead of bailing out.
 */

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "common.h"

#define VOLTAGE_NOW	"/sys/class/power_supply/battery/voltage_now"
#define USB_ONLINE	"/sys/class/power_supply/usb/online"

/*
 * Threshold below which we emit a WARN line each poll. 3500 mV is
 * comfortably above Li-Ion cut-off (~3200-3300 mV) but well into the
 * "you probably want to plug in" zone for a Speedy at idle drain.
 */
#define WARN_THRESHOLD_UV	3500000	/* µV */
#define BATTERY_POLL_MS		60000	/* heartbeat cadence */
#define BATTERY_RESCAN_MS	10000	/* retry while sysfs missing */

static int read_int_file(const char *path, long long *out)
{
	int fd;
	char buf[32];
	ssize_t n;

	fd = open(path, O_RDONLY | O_CLOEXEC);
	if (fd < 0)
		return -errno;
	n = read(fd, buf, sizeof(buf) - 1);
	close(fd);
	if (n <= 0)
		return n < 0 ? -errno : -EIO;
	buf[n] = '\0';
	*out = strtoll(buf, NULL, 10);
	return 0;
}

void *battery_monitor(void *unused)
{
	(void)unused;

	long long last_uv = -1;
	bool was_below = false;
	unsigned int missing_loops = 0;

	for (;;) {
		long long uv = -1, online = -1;
		int ret;

		ret = read_int_file(VOLTAGE_NOW, &uv);
		if (ret < 0) {
			if (missing_loops++ % 6 == 0)
				log_msg("battery-monitor: %s not readable: %s"
					" (driver not loaded?)",
					VOLTAGE_NOW, strerror(-ret));
			usleep(BATTERY_RESCAN_MS * 1000);
			continue;
		}
		missing_loops = 0;

		(void)read_int_file(USB_ONLINE, &online);

		bool below = uv < WARN_THRESHOLD_UV;

		if (below) {
			/*
			 * Always log when under threshold -- regardless of
			 * online state, because USB online doesn't imply
			 * charging on Speedy. Trend (delta from previous
			 * sample) helps eyeball whether shutdown is
			 * imminent.
			 */
			long long delta = (last_uv > 0) ? (uv - last_uv) : 0;
			/*
			 * log_warn mirrors to /dev/kmsg so the user sees
			 * the warning in dmesg + on the serial console
			 * without tailing the log file -- important for
			 * "your phone is about to die" warnings.
			 */
			log_warn("battery-monitor: WARN %lld mV (delta %+lld mV,"
				 " usb_online=%lld, threshold=%d mV)",
				 uv / 1000, delta / 1000, online,
				 WARN_THRESHOLD_UV / 1000);
		} else {
			/* Heartbeat above threshold -- log only the first
			 * time we cross back up plus a periodic line. */
			if (was_below) {
				log_msg("battery-monitor: voltage recovered to"
					" %lld mV (usb_online=%lld)",
					uv / 1000, online);
			} else {
				log_msg("battery-monitor: %lld mV"
					" (usb_online=%lld)",
					uv / 1000, online);
			}
		}

		was_below = below;
		last_uv = uv;
		usleep(BATTERY_POLL_MS * 1000);
	}
	/* unreachable */
	return NULL;
}
