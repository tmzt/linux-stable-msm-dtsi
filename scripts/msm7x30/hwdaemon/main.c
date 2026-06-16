// SPDX-License-Identifier: GPL-2.0-only
/*
 * hwdaemon -- userspace event glue. Spawns one pthread per job; each
 * job lives in its own translation unit under hwdaemon/.
 *
 * Currently registered jobs:
 *   slider-monitor   -- slider.c:slider_monitor
 *                       SW_KEYPAD_SLIDE -> fbcon rotate + kbd backlight
 *   battery-monitor  -- battery.c:battery_monitor
 *                       voltage_now polling + WARN on low threshold
 *   charging-monitor -- charging.c:charging_monitor
 *                       drives multicolor:indicator: amber while
 *                       charging, green when full + plugged, off
 *                       otherwise.
 *
 * inittab respawns the daemon on exit, so any single job dying takes
 * the whole daemon down and a fresh process picks up clean state.
 */

#include <pthread.h>
#include <stdio.h>
#include <string.h>

#include "common.h"

struct hwdaemon_job {
	const char	*name;
	void		*(*fn)(void *);
	void		*arg;
};

static const struct hwdaemon_job jobs[] = {
	{ "slider-monitor",   slider_monitor,   NULL },
	{ "battery-monitor",  battery_monitor,  NULL },
	{ "charging-monitor", charging_monitor, NULL },
};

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
