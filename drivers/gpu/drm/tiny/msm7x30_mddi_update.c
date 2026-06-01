// SPDX-License-Identifier: GPL-2.0
/*
 * MSM7x30 MDDI cadence-backup push worker.
 *
 * The primary push path is DRM .update -> msm7x30_mddi_push_frame() per
 * atomic commit (one push per commit -- fbcon damage now reaches that
 * path through drm_atomic_helper_dirtyfb thanks to .fb_create_with_dirty).
 * This worker is the backup: it fires every MSM7X30_MDDI_BACKUP_REFRESH_MS
 * and pushes the current m->drm_fb_dma, but only if no cadence-driven
 * push has happened within MSM7X30_MDDI_BACKUP_SKIP_RECENT_MS. So while
 * fbcon / a userspace DRM client is actively committing, the worker
 * sleeps; the backup only kicks in when the system goes idle and
 * something might still need refreshing.
 *
 * Copyright (C) 2025 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/delay.h>
#include <linux/jiffies.h>
#include <linux/printk.h>
#include <linux/workqueue.h>

#include "msm7x30_mddi.h"
#include "msm7x30_mddi_hw.h"

/*
 * Backup tick interval: how often the worker considers pushing when no
 * cadence-driven (DRM commit) push has happened in a while.
 */
#define MSM7X30_MDDI_DEFAULT_REFRESH_MS	5000u

/*
 * Skip a backup tick if a cadence-driven push happened within this
 * window. Stops the worker from racing the active-commit path.
 */
#define MSM7X30_MDDI_BACKUP_SKIP_RECENT_MS	1000u

static void msm7x30_mddi_refresh_work(struct work_struct *w)
{
	struct msm7x30_mddi *m = container_of(to_delayed_work(w),
					      struct msm7x30_mddi,
					      refresh_work);
	unsigned long since_last_push;
	int ret;

	/* Skip the backup push if a cadence-driven one (DRM .update or
	 * any other caller of msm7x30_mddi_push_frame) ran recently --
	 * no point fighting an active commit stream. last_push_jiffies
	 * is stamped inside msm7x30_mddi_push_frame() regardless of
	 * return code, so even -EINVAL "no fb yet" attempts count. */
	since_last_push = jiffies - m->last_push_jiffies;
	if (m->last_push_jiffies &&
	    since_last_push < msecs_to_jiffies(MSM7X30_MDDI_BACKUP_SKIP_RECENT_MS))
		goto reschedule;

	/* If we got here, no cadence-driven push has stamped
	 * last_push_jiffies recently -- the cadence path missed an
	 * update (or nothing has committed yet). Log unconditionally so
	 * the trail shows when the backup actually had to do work. */
	dev_info(m->dev,
		 "backup refresh firing (no cadence push in >=%u ms)\n",
		 MSM7X30_MDDI_BACKUP_SKIP_RECENT_MS);

	ret = msm7x30_mddi_push_frame(m);
	if (ret && ret != -EINVAL)
		dev_warn_ratelimited(m->dev,
				     "backup refresh push_frame returned %d\n",
				     ret);

reschedule:
	schedule_delayed_work(&m->refresh_work,
			      msecs_to_jiffies(m->refresh_interval_ms));
}

int msm7x30_mddi_refresh_start(struct msm7x30_mddi *m)
{
	if (!m->refresh_interval_ms)
		m->refresh_interval_ms = MSM7X30_MDDI_DEFAULT_REFRESH_MS;

	INIT_DELAYED_WORK(&m->refresh_work, msm7x30_mddi_refresh_work);
	dev_info(m->dev,
		 "backup refresh worker: ticking every %u ms (skip if cadence push within %u ms)\n",
		 m->refresh_interval_ms, MSM7X30_MDDI_BACKUP_SKIP_RECENT_MS);
	schedule_delayed_work(&m->refresh_work,
			      msecs_to_jiffies(m->refresh_interval_ms));
	return 0;
}

void msm7x30_mddi_refresh_stop(struct msm7x30_mddi *m)
{
	cancel_delayed_work_sync(&m->refresh_work);
}

/*
 * Weak-override stub kept around so vprintk_emit's
 * CONFIG_MSM7X30_PRINTK_AUTOFLUSH path resolves to a real symbol when
 * the autoflush is enabled. The worker is the steady-state refresh;
 * this is a one-shot trigger callers can use to shorten latency.
 */
void msm_fb_flush_panel(void)
{
	/* TODO: schedule_delayed_work(... &m->refresh_work, 0) once we
	 * have a stable way to find @m from the printk context. For now
	 * the worker tick is plenty for kmsg-style tail rendering. */
}
