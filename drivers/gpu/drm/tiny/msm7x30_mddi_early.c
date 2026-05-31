// SPDX-License-Identifier: GPL-2.0
/*
 * MSM7x30 MDDI periodic-push worker.
 *
 * MDDI command-mode panels don't auto-scan host system memory -- they
 * scan their own internal RAM. For pixels written to system memory to
 * become visible, something has to kick MDP4 to DMA them across the
 * MDDI link to the panel's internal RAM. earlycon-fb and (later)
 * simpledrm fill the simplefb buffer at chosen/stdout-path=&fb0 with
 * boot text / framebuffer content; this worker is what makes that
 * content actually appear on the panel.
 *
 * Each tick:
 *   - schedule_delayed_work fires us from kworker context
 *   - call msm7x30_mddi_push_frame(m) -- routes through m->ops, picks
 *     the source via the drm_takeover gate (simplefb buffer pre-handoff,
 *     DRM GEM buffer post-handoff)
 *   - reschedule
 *
 * Worker driven instead of an autoflush printk hook because the panel
 * needs continuous pushes to track external writes -- a one-shot kick
 * doesn't keep the panel live as the simplefb buffer changes.
 *
 * Copyright (C) 2025 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/delay.h>
#include <linux/printk.h>
#include <linux/workqueue.h>

#include "msm7x30_mddi.h"
#include "msm7x30_mddi_hw.h"

#define MSM7X30_MDDI_DEFAULT_REFRESH_MS	100u

static void msm7x30_mddi_refresh_work(struct work_struct *w)
{
	struct msm7x30_mddi *m = container_of(to_delayed_work(w),
					      struct msm7x30_mddi,
					      refresh_work);
	int ret;

	ret = msm7x30_mddi_push_frame(m);
	if (ret && ret != -EINVAL)
		dev_warn_ratelimited(m->dev,
				     "refresh push_frame returned %d\n", ret);

	schedule_delayed_work(&m->refresh_work,
			      msecs_to_jiffies(m->refresh_interval_ms));
}

int msm7x30_mddi_refresh_start(struct msm7x30_mddi *m)
{
	if (!m->refresh_interval_ms)
		m->refresh_interval_ms = MSM7X30_MDDI_DEFAULT_REFRESH_MS;

	INIT_DELAYED_WORK(&m->refresh_work, msm7x30_mddi_refresh_work);
	dev_info(m->dev,
		 "refresh worker: pushing every %u ms, source=%pad (simplefb)\n",
		 m->refresh_interval_ms, &m->simplefb_dma);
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
