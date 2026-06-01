/* SPDX-License-Identifier: GPL-2.0 */
/*
 * pr_info_flush(): pr_info() followed by msm_fb_flush_panel(), so the new log
 * line is rendered to a panel surface immediately after the printk. Lets a
 * driver probe report progress past the point where it would otherwise
 * silently hang -- the last successful pr_info_flush() identifies how far
 * the init thread actually got.
 *
 * The flush hook only exists when CONFIG_FB_MSM7X30 builds the placeholder
 * console (drivers/video/fbdev/msm/msm_fb.c) and CONFIG_MSM7X30_PRINTK_AUTOFLUSH
 * wires the per-printk call site in kernel/printk/printk.c. With either off
 * the macro collapses to a plain pr_info() -- no weak no-op stub call, no
 * leftover coupling between the printk fast path and a disabled driver.
 */
#ifndef _LINUX_PR_INFO_FLUSH_H
#define _LINUX_PR_INFO_FLUSH_H

#include <linux/kconfig.h>
#include <linux/printk.h>

#if IS_ENABLED(CONFIG_FB_MSM7X30)
void msm_fb_flush_panel(void);

/*
 * AUTOFLUSH=y: the printk core itself calls msm_fb_flush_panel() at the end
 * of vprintk_emit(), so an explicit flush here would render twice. Collapse.
 * AUTOFLUSH=n: keep the two-step form so the L6 initcall trace still pushes.
 */
#if IS_ENABLED(CONFIG_MSM7X30_PRINTK_AUTOFLUSH)
#define pr_info_flush(fmt, ...)		pr_info(fmt, ##__VA_ARGS__)
#else
#define pr_info_flush(fmt, ...)				\
	do {						\
		pr_info(fmt, ##__VA_ARGS__);		\
		msm_fb_flush_panel();			\
	} while (0)
#endif

#else	/* CONFIG_FB_MSM7X30=n */

/*
 * Placeholder driver isn't built; no consumer for msm_fb_flush_panel exists.
 * Don't declare the symbol, don't emit any call site -- the printk path is
 * fully decoupled from the placeholder fbdev infrastructure.
 */
#define pr_info_flush(fmt, ...)		pr_info(fmt, ##__VA_ARGS__)

#endif	/* CONFIG_FB_MSM7X30 */

#endif /* _LINUX_PR_INFO_FLUSH_H */
