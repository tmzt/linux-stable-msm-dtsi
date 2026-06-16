/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * hwdaemon -- shared declarations across all job translation units.
 *
 * Each job lives in its own .c file (slider.c, battery.c, ...) and
 * provides a `void *<job>_main(void *unused)` entry point listed in
 * the @jobs[] table in main.c. log.c owns the shared log target.
 */
#ifndef HWDAEMON_COMMON_H
#define HWDAEMON_COMMON_H

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>

#define ARRAY_SIZE(a)	(sizeof(a) / sizeof((a)[0]))

/* logging -- log.c */
void log_open(void);
void log_msg(const char *fmt, ...);
/*
 * log_warn -- write to /tmp/hwdaemon.log AND mirror to /dev/kmsg
 * with KERN_WARNING priority. Use for events the user should notice
 * in dmesg + console without having to tail the log file.
 */
void log_warn(const char *fmt, ...);

/* job entry points -- one per .c file under hwdaemon/ */
void *slider_monitor(void *unused);
void *battery_monitor(void *unused);
void *charging_monitor(void *unused);

#endif /* HWDAEMON_COMMON_H */
