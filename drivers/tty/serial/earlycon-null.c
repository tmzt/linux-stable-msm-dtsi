// SPDX-License-Identifier: GPL-2.0
/*
 * Null earlycon backend.
 *
 * Activates a "discard everything" early console when the kernel command
 * line specifies "earlycon=null". The console framework is then happy
 * that an early console exists (which can matter for things like
 * CONFIG_FRAMEBUFFER_CONSOLE_DEFERRED_TAKEOVER), but boot-time printk
 * output produces no visible side effect. The full log stays in the
 * kmsg ring buffer and is replayed when the real console -- e.g. a USB
 * gadget tty at console=ttyGS0,115200 -- registers.
 *
 * Intended for platforms that have no UART earlycon and no usable
 * pre-initialised framebuffer to attach earlycon-fb to.
 */

#include <linux/console.h>
#include <linux/init.h>
#include <linux/serial_core.h>

static void null_earlycon_write(struct console *con, const char *s,
				unsigned int n)
{
	/* discard */
}

static int __init null_earlycon_setup(struct earlycon_device *device,
				      const char *opt)
{
	device->con->write = null_earlycon_write;
	return 0;
}
EARLYCON_DECLARE(null, null_earlycon_setup);
