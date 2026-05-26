// SPDX-License-Identifier: GPL-2.0
/*
 * MSM7x30 MDDI host driver — skeleton.
 *
 * Real implementation lands in a follow-on commit. For now this just
 * defines an opaque type so msm_fb.c and the panel driver can refer to it.
 */

#include "mdp4.h"

struct mddi_host {
	struct device		*dev;
	void __iomem		*base;
};
