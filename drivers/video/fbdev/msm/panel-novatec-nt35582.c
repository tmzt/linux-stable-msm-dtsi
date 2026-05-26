// SPDX-License-Identifier: GPL-2.0
/*
 * Novatec NT35582 MDDI command-mode panel driver — skeleton.
 *
 * Used on HTC Speedy (HTC EVO Shift 4G). Panel init is assumed to have
 * been performed by HBOOT; this driver currently does nothing on its own.
 * Real probe + backlight control lands in a follow-on commit.
 */

#include <linux/module.h>

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("Novatec NT35582 MDDI panel driver");
MODULE_LICENSE("GPL");
