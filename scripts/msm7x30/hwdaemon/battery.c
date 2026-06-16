// SPDX-License-Identifier: GPL-2.0-only
/*
 * battery-monitor job. Single polling thread (1 Hz) that emits:
 *
 *   - /tmp/hwdaemon.log heartbeat + low-voltage WARN, with log_warn
 *     mirroring to /dev/kmsg so the user notices on dmesg/console.
 *
 *   - LED state on /sys/class/leds/multicolor:indicator/. Priority:
 *       capacity < LOW_CAPACITY_PCT -> amber blink (regardless of USB)
 *       USB online + capacity 100%  -> green solid
 *       USB online + otherwise      -> amber solid (charging)
 *       USB offline + capacity ok   -> off
 *
 * USB-online is read from /sys/class/udc/ci_hdrc.0/state -- the
 * chipidea controller knows VBUS within ms, vs the modem-routed
 * /sys/class/power_supply/usb/online which lags ~10 s.
 *
 * Tolerant of "psy not loaded yet": if voltage_now is missing we
 * slow-poll until it appears rather than failing the thread.
 */

#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "common.h"

/* power_supply class paths */
#define VOLTAGE_NOW	"/sys/class/power_supply/battery/voltage_now"
#define BATT_STATUS	"/sys/class/power_supply/battery/status"
#define BATT_CAPACITY	"/sys/class/power_supply/battery/capacity"
/*
 * UDC states (drivers/usb/gadget/udc/core.c) that count as USB-online.
 * "not attached" and "suspended" are excluded -- on Speedy, chipidea
 * transitions through suspended immediately on unplug (bus idle, no
 * separate detach notification), so suspended must be offline.
 */
#define UDC_STATE	"/sys/class/udc/ci_hdrc.0/state"

static const char * const udc_online_states[] = {
	"configured",	/* host enumerated us */
	"attached",	/* VBUS, no enum yet */
	"powered",	/* VBUS + reset signalling */
	"default",	/* enumerating */
	"address",	/* assigned */
};

/* multicolor LED paths -- order in multi_intensity matches DT
 * leds = <&green>, <&amber>; so green first. */
#define LED_BRIGHTNESS	"/sys/class/leds/multicolor:indicator/brightness"
#define LED_INTENSITY	"/sys/class/leds/multicolor:indicator/multi_intensity"
#define LED_TRIGGER	"/sys/class/leds/multicolor:indicator/trigger"
#define LED_DELAY_ON	"/sys/class/leds/multicolor:indicator/delay_on"
#define LED_DELAY_OFF	"/sys/class/leds/multicolor:indicator/delay_off"

#define LED_MIX_GREEN	"63 0"
#define LED_MIX_AMBER	"0 63"
#define LED_ON		"63"
#define LED_OFF		"0"

/*
 * 3500 mV is comfortably above Li-Ion cut-off (~3200-3300 mV) but well
 * into "you probably want to plug in" territory for a Speedy at idle
 * drain.
 */
#define WARN_THRESHOLD_UV	3500000	/* µV -- kmsg WARN cadence only */
#define LOW_CAPACITY_PCT	20	/* below this %, blink amber while plugged */
#define LOW_BLINK_HZ		1	/* 1 Hz amber blink */

#define POLL_MS			1000	/* main cadence -- LED responsiveness */
#define POLL_RESCAN_MS		15000	/* slow retry while sysfs missing */
#define HEARTBEAT_EVERY		60	/* one log_msg every 60 polls (60 s) */
#define WARN_EVERY		30	/* log_warn cadence while low (30 s) */

enum led_state {
	LED_STATE_OFF,
	LED_STATE_AMBER,
	LED_STATE_GREEN,
	LED_STATE_AMBER_BLINK,
};

static const char *led_name(enum led_state s)
{
	switch (s) {
	case LED_STATE_OFF:		return "off";
	case LED_STATE_AMBER:		return "amber";
	case LED_STATE_GREEN:		return "green";
	case LED_STATE_AMBER_BLINK:	return "amber-blink";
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

static int read_long(const char *path, long *out)
{
	char buf[32];
	int err;

	err = read_trim(path, buf, sizeof(buf));
	if (err)
		return err;
	if (!buf[0])
		return -EIO;
	*out = strtol(buf, NULL, 10);
	return 0;
}

/*
 * set_blink_hz -- wraps the kernel-standard `timer` trigger.
 *   hz == 0: stop blink (trigger=none), preserve last brightness.
 *   hz  > 0: trigger=timer with delay_on = delay_off = 500/hz ms,
 *            capped at 1 ms minimum.
 */
static int set_blink_hz(unsigned int hz)
{
	char delay_buf[16];
	int half_ms;
	int err;

	if (hz == 0)
		return write_file(LED_TRIGGER, "none");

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

static int apply_led(enum led_state desired, enum led_state *cached)
{
	const char *mix = NULL;
	const char *bright = LED_OFF;
	int err;

	if (desired == *cached)
		return 0;

	switch (desired) {
	case LED_STATE_AMBER:
	case LED_STATE_AMBER_BLINK:
		mix = LED_MIX_AMBER;
		bright = LED_ON;
		break;
	case LED_STATE_GREEN:
		mix = LED_MIX_GREEN;
		bright = LED_ON;
		break;
	case LED_STATE_OFF:
		break;
	}

	/* Always clear the trigger first so leaving a blink state lands
	 * cleanly on a solid one. Then re-apply blink if the target
	 * state wants it. Errors here aren't fatal (trigger node may
	 * not exist on every build / before LEDs are up). */
	(void)set_blink_hz(0);

	if (mix) {
		err = write_file(LED_INTENSITY, mix);
		if (err)
			return err;
	}
	err = write_file(LED_BRIGHTNESS, bright);
	if (err)
		return err;

	if (desired == LED_STATE_AMBER_BLINK)
		(void)set_blink_hz(LOW_BLINK_HZ);

	*cached = desired;
	return 0;
}

/*
 * Classify the current readings into an LED state.
 *
 *   capacity < LOW                 -> amber blink (regardless of usb)
 *                                     "plug in soon" if unplugged,
 *                                     "charging but still low" if plugged
 *   USB online + capacity == 100   -> green solid (fully charged)
 *   USB online + otherwise         -> amber solid (charging)
 *   USB offline + capacity ok      -> LED off (no nag while running on
 *                                     battery with headroom)
 *
 * The `status` string isn't used here -- it's redundant with capacity
 * and lagged behind usb/online on Speedy firmware (modem-side cycle).
 * Voltage WARN to kmsg still fires below WARN_THRESHOLD_UV regardless;
 * the LED amber-blink is the visual companion to that.
 */
static enum led_state classify(long capacity, bool usb_online)
{
	if (capacity >= 0 && capacity < LOW_CAPACITY_PCT)
		return LED_STATE_AMBER_BLINK;
	if (!usb_online)
		return LED_STATE_OFF;
	if (capacity >= 100)
		return LED_STATE_GREEN;
	return LED_STATE_AMBER;
}

void *battery_monitor(void *unused)
{
	enum led_state cached = LED_STATE_OFF;
	enum led_state last_logged = (enum led_state)-1;
	long long last_uv = -1;
	unsigned int missing_loops = 0;
	unsigned int loop = 0;

	(void)unused;

	for (;;) {
		long long uv = -1;
		long capacity = -1;
		char status[32] = "";
		char udc[32] = "";
		bool usb_online = false;
		enum led_state desired;
		bool below;
		int err;

		/* voltage_now is the canonical "is the psy alive?" signal.
		 * If it's missing, all other reads will be too, so just
		 * slow-poll until it appears. */
		err = read_long(VOLTAGE_NOW, (long *)&uv);
		if (err) {
			if (missing_loops++ % 4 == 0)
				log_msg("battery-monitor: %s not readable: %s"
					" (driver not loaded?)",
					VOLTAGE_NOW, strerror(-err));
			usleep(POLL_RESCAN_MS * 1000);
			continue;
		}
		missing_loops = 0;

		(void)read_trim(BATT_STATUS, status, sizeof(status));
		(void)read_long(BATT_CAPACITY, &capacity);
		if (read_trim(UDC_STATE, udc, sizeof(udc)) == 0) {
			size_t i;
			for (i = 0; i < ARRAY_SIZE(udc_online_states); i++) {
				if (!strcmp(udc, udc_online_states[i])) {
					usb_online = true;
					break;
				}
			}
		}

		below = uv < WARN_THRESHOLD_UV;

		desired = classify(capacity, usb_online);

		/* LED transition log -- once per change. */
		if (desired != last_logged) {
			log_msg("battery-monitor: LED %s -> %s"
				" (uv=%lld status=%s capacity=%ld usb=%d)",
				led_name(last_logged == (enum led_state)-1
					 ? LED_STATE_OFF : last_logged),
				led_name(desired), uv, status, capacity,
				usb_online);
			last_logged = desired;
		}

		err = apply_led(desired, &cached);
		if (err) {
			static int led_throttle;
			if (led_throttle++ % 6 == 0)
				log_msg("battery-monitor: LED write failed:"
					" %s (multicolor LED ready?)",
					strerror(-err));
		}

		/* WARN cadence: while below threshold, log_warn every
		 * WARN_EVERY polls so the kmsg side gets visible nag
		 * without flooding. Always log the FIRST below-threshold
		 * poll regardless of cadence. */
		if (below) {
			long long delta = (last_uv > 0) ? (uv - last_uv) : 0;
			bool first_below = (last_uv < 0) ||
					   (last_uv >= WARN_THRESHOLD_UV);
			if (first_below || (loop % WARN_EVERY) == 0) {
				log_warn("battery-monitor: WARN %lld mV"
					 " (delta %+lld mV, status=%s"
					 " capacity=%ld usb=%d,"
					 " threshold=%d mV)",
					 uv / 1000, delta / 1000, status,
					 capacity, usb_online,
					 WARN_THRESHOLD_UV / 1000);
			}
		} else if ((loop % HEARTBEAT_EVERY) == 0) {
			/* Periodic heartbeat above threshold. */
			log_msg("battery-monitor: %lld mV status=%s"
				" capacity=%ld usb=%d",
				uv / 1000, status, capacity, usb_online);
		}

		last_uv = uv;
		loop++;
		usleep(POLL_MS * 1000);
	}
	return NULL;
}
