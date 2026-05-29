/* SPDX-License-Identifier: GPL-2.0 */
/*
 * pr_info_flush(): pr_info() followed by msm_fb_flush_panel(), so the new log
 * line is rendered to a panel surface immediately after the printk. Lets a
 * driver probe report progress past the point where it would otherwise
 * silently hang -- the last successful pr_info_flush() identifies how far
 * the init thread actually got.
 *
 * msm_fb_flush_panel() has a weak no-op stub in init/main.c. A console driver
 * (such as drivers/video/fbdev/msm/msm_fb.c on MSM7x30) provides the strong
 * override; without it pr_info_flush() degrades to a plain pr_info().
 */
#ifndef _LINUX_PR_INFO_FLUSH_H
#define _LINUX_PR_INFO_FLUSH_H

#include <linux/printk.h>

void msm_fb_flush_panel(void);

#define pr_info_flush(fmt, ...)				\
	do {						\
		pr_info(fmt, ##__VA_ARGS__);		\
		msm_fb_flush_panel();			\
	} while (0)

#endif /* _LINUX_PR_INFO_FLUSH_H */
