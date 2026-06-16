// SPDX-License-Identifier: GPL-2.0-only
/*
 * charging-state monitor job.
 *
 * Polls power_supply class every CHARGING_POLL_MS and drives the
 * front bicolor notification LED accordingly:
 *
 *   AMBER  -- USB online AND status == "Charging" (charging in
 *             progress).
 *   GREEN  -- USB online AND (status == "Full" OR capacity == 100)
 *             (charging complete, still plugged in).
 *   OFF    -- USB offline (running on battery, no need to nag).
 *
 * The LED is exposed by the leds-group-multicolor wrapper at
 *   /sys/class/leds/multicolor:indicator/{brightness,multi_intensity}
 * which expects a "green amber" intensity vector and a separate
 * brightness scalar that gates / scales the mix. We write the mix
 * first, then the brightness -- the framework only re-pushes per-
 * channel values when brightness is written.
 *
 * State-machine semantics: log_msg fires only on transitions, so a
 * steady-state Charging or Full session doesn't spam the log.
 *
 * Tolerant of missing sysfs nodes: qcom-pcom-battery /
 * qconcrpc-battery has to be modprobed before the battery psy
 * appears, and leds-group-multicolor has to be modprobed before the
 * multicolor LED appears. Both are treated as "not loaded yet" and
 * polled at a slower cadence until they materialize.
 */

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "common.h"

#define BATT_STATUS	"/sys/class/power_supply/battery/status"
#define BATT_CAPACITY	"/sys/class/power_supply/battery/capacity"
#define USB_ONLINE	"/sys/class/power_supply/usb/online"

#define LED_BRIGHTNESS	"/sys/class/leds/multicolor:indicator/brightness"
#define LED_INTENSITY	"/sys/class/leds/multicolor:indicator/multi_intensity"
#define LED_TRIGGER	"/sys/class/leds/multicolor:indicator/trigger"
#define LED_DELAY_ON	"/sys/class/leds/multicolor:indicator/delay_on"
#define LED_DELAY_OFF	"/sys/class/leds/multicolor:indicator/delay_off"

/* multi_intensity order matches DT `leds = <&green>, <&amber>;` -- green first. */
#define LED_INTENSITY_GREEN	"63 0"
#define LED_INTENSITY_AMBER	"0 63"

#define LED_BRIGHTNESS_ON	"63"
#define LED_BRIGHTNESS_OFF	"0"

#define CHARGING_POLL_MS	5000	/* responsive to plug/unplug */
#define MISSING_POLL_MS		15000	/* slow retry while modules absent */

enum charging_led {
	LED_STATE_OFF,
	LED_STATE_AMBER,
	LED_STATE_GREEN,
};

static const char *led_name(enum charging_led s)
{
	switch (s) {
	case LED_STATE_OFF:   return "off";
	case LED_STATE_AMBER: return "amber";
	case LED_STATE_GREEN: return "green";
	}
	return "?";
}

static int write_file(const char *path, const char *buf)
{
	int fd = open(path, O_WRONLY | O_CLOEXEC);
	ssize_t n;

	if (fd < 0)
		return -errno;
	n = write(fd, buf, strlen(buf));
	close(fd);
	if (n < 0)
		return -errno;
	return 0;
}

/*
 * Read a small sysfs file into a NUL-terminated buffer with trailing
 * whitespace stripped. On error returns -errno (and leaves buf empty
 * so callers can compare-and-skip cleanly).
 */
static int read_trim(const char *path, char *buf, size_t bufsz)
{
	int fd, ret = 0;
	ssize_t n;

	buf[0] = '\0';
	fd = open(path, O_RDONLY | O_CLOEXEC);
	if (fd < 0)
		return -errno;
	n = read(fd, buf, bufsz - 1);
	if (n < 0) {
		ret = -errno;
	} else {
		buf[n] = '\0';
		while (n > 0 && (buf[n - 1] == '\n' || buf[n - 1] == ' '))
			buf[--n] = '\0';
	}
	close(fd);
	return ret;
}

/*
 * Blink helper. Mirrors downstream's pm8058 LED `blink` sysfs attr in
 * spirit (frequency-based on/off) but rides the kernel-standard timer
 * trigger, which gives us 50% duty cycle at any positive Hz.
 *
 *   hz == 0  -> stop blink, restore solid behaviour (trigger=none).
 *              cdev->brightness is preserved; the LED snaps back to
 *              whatever apply_led last set.
 *   hz  > 0  -> trigger=timer, delay_on = delay_off = 500/hz ms.
 *              Cap at 1 ms minimum to avoid degenerate values.
 *
 * Quiet on success, log on failure (the trigger/delay nodes don't
 * exist if the multicolor LED isn't loaded yet).
 */
static int set_blink_hz(unsigned int hz)
{
	char delay_buf[16];
	int half_ms;
	int err;

	if (hz == 0) {
		err = write_file(LED_TRIGGER, "none");
		if (err)
			return err;
		return 0;
	}

	err = write_file(LED_TRIGGER, "timer");
	if (err)
		return err;

	half_ms = 500 / hz;
	if (half_ms < 1)
		half_ms = 1;
	snprintf(delay_buf, sizeof(delay_buf), "%d", half_ms);
	err = write_file(LED_DELAY_ON, delay_buf);
	if (err)
		return err;
	return write_file(LED_DELAY_OFF, delay_buf);
}

static int apply_led(enum charging_led desired, enum charging_led *cached)
{
	const char *mix = NULL;
	const char *bright = LED_BRIGHTNESS_OFF;
	int err;

	if (desired == *cached)
		return 0;

	switch (desired) {
	case LED_STATE_AMBER:
		mix = LED_INTENSITY_AMBER;
		bright = LED_BRIGHTNESS_ON;
		break;
	case LED_STATE_GREEN:
		mix = LED_INTENSITY_GREEN;
		bright = LED_BRIGHTNESS_ON;
		break;
	case LED_STATE_OFF:
		/* leave intensity vector untouched; brightness=0 gates both
		 * channels off via leds_gmc_set scaling. */
		break;
	}

	/* Always clear any prior blink trigger first so a previous
	 * blinking state doesn't bleed through into the new solid state.
	 * Ignore errors -- the trigger node may not exist on every build
	 * (LEDS_TRIGGER_TIMER disabled, or LED not loaded yet), and that
	 * isn't fatal: solid colour still works. */
	(void)set_blink_hz(0);

	if (mix) {
		err = write_file(LED_INTENSITY, mix);
		if (err)
			return err;
	}
	err = write_file(LED_BRIGHTNESS, bright);
	if (err)
		return err;
	*cached = desired;
	return 0;
}

/*
 * Decide which LED state the current readings call for. Capacity may
 * be ENODATA (qconcrpc battery not loaded yet, or modem hasn't
 * reported a level). We treat that as "unknown" and fall back to the
 * status string, which is always at least Charging/Discharging/
 * Unknown.
 */
static enum charging_led classify(const char *status, long capacity,
				  bool usb_online)
{
	if (!usb_online)
		return LED_STATE_OFF;

	if (!strcmp(status, "Full") || capacity == 100)
		return LED_STATE_GREEN;

	if (!strcmp(status, "Charging"))
		return LED_STATE_AMBER;

	/* Status == Discharging while USB online means the charger isn't
	 * actually pulling current (TPS65200 in low-power mode, or
	 * CHARGER_SWITCH not yet enabled). Treat as "off" -- showing
	 * amber here would be a lie. */
	return LED_STATE_OFF;
}

void *charging_monitor(void *unused)
{
	enum charging_led cached = LED_STATE_OFF;
	enum charging_led last_logged = (enum charging_led)-1;
	unsigned int missing_loops = 0;

	(void)unused;

	for (;;) {
		char status[32] = "";
		char cap_buf[16] = "";
		char usb_buf[8] = "";
		long capacity = -1;
		bool usb_online = false;
		enum charging_led desired;
		int err;

		/* Required: battery status. If absent, the psy isn't up yet. */
		err = read_trim(BATT_STATUS, status, sizeof(status));
		if (err) {
			if (missing_loops++ % 4 == 0)
				log_msg("charging-monitor: %s not readable: %s"
					" (battery psy not loaded?)",
					BATT_STATUS, strerror(-err));
			usleep(MISSING_POLL_MS * 1000);
			continue;
		}
		missing_loops = 0;

		/* Optional: capacity (qconcrpc returns ENODATA if level is
		 * unknown). Negative on failure -> "don't trust 100%". */
		err = read_trim(BATT_CAPACITY, cap_buf, sizeof(cap_buf));
		if (!err && cap_buf[0])
			capacity = strtol(cap_buf, NULL, 10);

		/* Optional: usb online. Without it we can't distinguish
		 * "plugged but full" from "unplugged" -- treat as offline. */
		err = read_trim(USB_ONLINE, usb_buf, sizeof(usb_buf));
		if (!err)
			usb_online = (usb_buf[0] == '1');

		desired = classify(status, capacity, usb_online);

		if (desired != last_logged) {
			log_msg("charging-monitor: %s -> %s"
				" (status=%s capacity=%ld usb_online=%d)",
				led_name(last_logged == (enum charging_led)-1
					 ? LED_STATE_OFF : last_logged),
				led_name(desired), status, capacity,
				usb_online);
			last_logged = desired;
		}

		err = apply_led(desired, &cached);
		if (err) {
			/* LED node may not exist (multicolor module not
			 * modprobed yet). Don't reset `cached` so we'll
			 * re-attempt next cycle without flooding. */
			static int led_throttle;
			if (led_throttle++ % 6 == 0)
				log_msg("charging-monitor: LED write failed:"
					" %s (multicolor module loaded?)",
					strerror(-err));
		}

		usleep(CHARGING_POLL_MS * 1000);
	}
	return NULL;
}
