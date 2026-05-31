// SPDX-License-Identifier: GPL-2.0
/*
 * msm7x30_mddi_drv.c -- DRM simple-display-pipe driver for the MSM7x30
 * MDDI command-mode display path.
 *
 * Pipeline shape (driven entirely from the embedded simple-display pipe
 * callbacks below):
 *
 *   userspace FB GEM (RGB565)
 *       -> drm_simple_display_pipe.update
 *            -> msm7x30_mddi_send_dcs(0x2C)       (single DCS per frame)
 *            -> msm7x30_mdp4_setup_full_frame()   (program MDP4 + DMA_P)
 *            -> msm7x30_mdp4_kickoff_on_te()      (TE-gated OVLP0 kick)
 *
 * Architectural choices that differ from the master prompt and are
 * intentional:
 *
 *   - Full-frame update model. Every commit pushes the whole panel from
 *     a single contiguous DMA buffer. We never call
 *     drm_atomic_helper_damage_iter() / drm_rect_merge(), and we do not
 *     issue DCS 0x2A / 0x2B per frame -- only DCS_WRITE_MEMORY_START.
 *     The b9f6_5560 panel client streams pixels autonomously into its
 *     own GRAM with the cursor reset by 0x2C.
 *
 *   - Container approach. We extend struct msm7x30_mddi (from phase 2)
 *     to embed drm_device + drm_simple_display_pipe + drm_connector
 *     directly, and recover the driver state via container_of() in the
 *     pipe hooks. This is the mipi_dbi.c / repaper.c idiom and avoids
 *     the indirection of a wrapping drm-only struct.
 *
 *   - SH2 clock quirk. MSM7x30 keeps the MDP/MDDI clock-control window
 *     at SH2 base + 0x201000 (not the canonical 0x000000). That offset
 *     is already absorbed by the gcc-msm7x30 clk driver, so we obtain
 *     clocks through the standard clk_bulk_*() API and never touch SH2
 *     registers from here.
 *
 *   - TE delivery. Phase 2 wires the MDDI ISR to signal te_done on
 *     MDDI_INT_REV_DATA_AVAIL; .update simply blocks on the kickoff
 *     helper which gates OVLP0 on that completion.
 *
 *   - DT topology. The qcom,msm7x30-mdp4 node owns both the MDP4 reg
 *     window and the MDDI host reg window (reg = <mdp 0x100000>,
 *     <mddi 0x1000>) plus both interrupts. The dtsi was previously
 *     carrying mddi@ad600000 as a separate disabled node; that node is
 *     intentionally left as documentation of the address space but the
 *     driver no longer relies on a second platform device. This keeps
 *     the driver self-contained without an of_parse_phandle dance.
 *
 * Copyright (C) 2025 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/of_irq.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>

#include <drm/drm_atomic_helper.h>
#include <drm/drm_connector.h>
#include <drm/drm_drv.h>
#include <drm/drm_fb_dma_helper.h>
#include <drm/drm_fbdev_dma.h>
#include <drm/drm_gem_atomic_helper.h>
#include <drm/drm_gem_dma_helper.h>
#include <drm/drm_gem_framebuffer_helper.h>
#include <drm/drm_managed.h>
#include <drm/drm_modes.h>
#include <drm/drm_probe_helper.h>
#include <drm/drm_simple_kms_helper.h>

#include "msm7x30_mddi.h"
#include "msm7x30_mddi_hw.h"

/* Forward decls -- sysfs group is defined further down, near remove(),
 * but probe() needs to register it. */
static const struct attribute_group msm7x30_mddi_attr_group;

/*
 * In-kernel auto-handoff: if userspace doesn't flip drm_takeover within
 * this many milliseconds after probe completes, do it ourselves so the
 * panel doesn't sit on the kmsg console forever. 0 disables -- which
 * is currently the default while we debug the kmsg push path in
 * isolation; flip to a positive value (e.g. 5000) once the kmsg
 * console is reliably painting and DRM can take over.
 * Override via the msm7x30_mddi.takeover_after_ms= module parameter.
 */
static unsigned int takeover_after_ms;
module_param(takeover_after_ms, uint, 0644);
MODULE_PARM_DESC(takeover_after_ms,
		 "Auto-flip drm_takeover this many ms after probe (0 disables)");

/*
 * Bisection knob -- skip the kmsg console setup (and the MDDI link
 * wake that hw_init does to support it). With skip_kmsg=1 the probe
 * sequence matches what worked on usb-mddi-06 (DRM only, no panel
 * rendering during boot). Flip to =0 to bring back the kmsg surface.
 */
static bool skip_kmsg = true;
module_param(skip_kmsg, bool, 0644);
MODULE_PARM_DESC(skip_kmsg,
		 "Skip msm7x30_mddi_kmsg_init() in probe (bisection)");

/* Single in-kernel callsite for raising drm_takeover. Sysfs store path
 * shares this so userspace and the auto-timer hit the same code. */
static void msm7x30_mddi_set_takeover(struct msm7x30_mddi *m, bool on,
				      const char *who)
{
	int prev = atomic_xchg(&m->drm_takeover, on ? 1 : 0);

	if (prev != (on ? 1 : 0))
		dev_info(m->dev, "drm_takeover -> %d (by %s)\n",
			 on ? 1 : 0, who ?: "?");
}

static void msm7x30_mddi_auto_takeover_work(struct work_struct *w)
{
	struct msm7x30_mddi *m = container_of(to_delayed_work(w),
					      struct msm7x30_mddi,
					      auto_takeover_work);

	msm7x30_mddi_set_takeover(m, true, "kernel auto-timer");
}

#define MSM7X30_MDDI_PANEL_WIDTH	480
#define MSM7X30_MDDI_PANEL_HEIGHT	800

/* Post-Sleep-Out wait. MIPI DCS mandates >= 120 ms before the next
 * sleep-related command; downstream waits 150 ms. Use 120 ms here.
 */
#define MSM7X30_MDDI_SLEEP_OUT_DELAY_MS	120

/* --- MDDI link wake helpers ----------------------------------------- *
 *
 * Mirror the verbatim sequence from drivers/video/fbdev/msm/msm_fb.c
 * (write 0x0900 to MDDI_CMD, udelay 100, write 0x0300, udelay 100):
 *   - LINK_ACTIVE  (0x0900)        ; wake the link from idle
 *   - HIBERNATE|0  (0x0300)        ; disable auto-hibernation so the
 *                                    link stays up between commits
 *
 * Kept local (not exported through msm7x30_mddi.h) so other phases do
 * not grow new call sites; the link wake belongs to enable-time only.
 */
static void msm7x30_mddi_link_wake(struct msm7x30_mddi *m)
{
	writel(MDDI_CMD_LINK_ACTIVE, m->mddi_base + MDDI_CMD);
	udelay(100);
	writel(MDDI_CMD_HIBERNATE, m->mddi_base + MDDI_CMD);
	udelay(100);
}

/* ==================================================================
 * drm_simple_display_pipe hooks
 * ==================================================================
 */

/**
 * msm7x30_mddi_pipe_enable - bring the display pipeline up
 * @pipe:        embedded simple-display pipe
 * @crtc_state:  new CRTC state (unused; mode is fixed)
 * @plane_state: new plane state (unused; FB is consumed in .update)
 *
 * Called when the CRTC transitions from off to on. Sequence:
 *
 *   1. clk_bulk_prepare_enable -- DT-declared MDP/MDDI clocks. The
 *      gcc-msm7x30 driver handles the SH2 offset internally; we never
 *      touch SH2 here.
 *   2. regulator_bulk_enable   -- DT-declared supplies. Treated as
 *      optional; current bring-up DT declares none.
 *   3. MDDI link wake          -- LINK_ACTIVE then HIBERNATE|0, with
 *      100 us spacing matching msm_fb.c.
 *   4. DCS Sleep Out (0x11)    -- exit panel sleep
 *   5. msleep(120)             -- MIPI post-Sleep-Out hold time
 *   6. DCS Display On (0x29)   -- enable panel pixel scanout
 */
/*
 * Optional handover from drivers/video/fbdev/msm/msm_fb.c -- the kmsg
 * placeholder console. When it's built in, it pushes kmsg to the panel
 * during boot via msm_fb_flush_panel(). Once we are about to drive the
 * panel ourselves, tell it to go quiet. Weakly linked so the DRM driver
 * works fine without the placeholder.
 */
void msm7x30_kmsg_console_yield(void) __attribute__((weak));

static void msm7x30_mddi_pipe_enable(struct drm_simple_display_pipe *pipe,
				     struct drm_crtc_state *crtc_state,
				     struct drm_plane_state *plane_state)
{
	struct msm7x30_mddi *m = pipe_to_msm7x30_mddi(pipe);
	int ret;

	dev_info(m->dev, ".enable: bringing up MDP/MDDI pipe\n");

	if (msm7x30_kmsg_console_yield) {
		dev_info(m->dev, ".enable: yielding kmsg placeholder console\n");
		msm7x30_kmsg_console_yield();
	}

	ret = clk_bulk_prepare_enable(m->n_clks, m->clks);
	if (ret) {
		dev_err(m->dev, "clk_bulk_prepare_enable failed: %d\n", ret);
		return;
	}
	dev_info(m->dev, ".enable: clocks enabled (n=%d)\n", m->n_clks);

	if (m->n_regs) {
		ret = regulator_bulk_enable(m->n_regs, m->regs);
		if (ret) {
			dev_err(m->dev, "regulator_bulk_enable failed: %d\n", ret);
			goto err_clk;
		}
		dev_info(m->dev, ".enable: regulators enabled (n=%d)\n", m->n_regs);
	}

	msm7x30_mddi_link_wake(m);
	dev_info(m->dev, ".enable: MDDI link wake done, MDDI_STAT=0x%08x\n",
		 readl(m->mddi_base + MDDI_STAT));

	ret = msm7x30_mddi_send_dcs(m, 0x11);
	if (ret) {
		dev_err(m->dev, "Sleep Out (0x11) failed: %d\n", ret);
		goto err_reg;
	}
	dev_info(m->dev, ".enable: DCS 0x11 (Sleep Out) sent\n");

	msleep(MSM7X30_MDDI_SLEEP_OUT_DELAY_MS);

	ret = msm7x30_mddi_send_dcs(m, 0x29);
	if (ret) {
		dev_err(m->dev, "Display On (0x29) failed: %d\n", ret);
		goto err_reg;
	}
	dev_info(m->dev, ".enable: DCS 0x29 (Display On) sent\n");

	dev_info(m->dev, "panel enabled\n");
	return;

err_reg:
	if (m->n_regs)
		regulator_bulk_disable(m->n_regs, m->regs);
err_clk:
	clk_bulk_disable_unprepare(m->n_clks, m->clks);
}

/**
 * msm7x30_mddi_pipe_disable - tear the display pipeline down
 * @pipe: embedded simple-display pipe
 *
 * Inverse of @msm7x30_mddi_pipe_enable, minus the MDDI link teardown.
 * The link is left in HIBERNATE-disabled state to match what HBOOT
 * hands us on the next cold boot, so re-enable is a no-link-bring-up
 * fast path.
 */
static void msm7x30_mddi_pipe_disable(struct drm_simple_display_pipe *pipe)
{
	struct msm7x30_mddi *m = pipe_to_msm7x30_mddi(pipe);

	dev_info(m->dev, ".disable: tearing down panel\n");

	msm7x30_mddi_send_dcs(m, 0x28);	/* Display Off */
	msm7x30_mddi_send_dcs(m, 0x10);	/* Sleep In */

	if (m->n_regs)
		regulator_bulk_disable(m->n_regs, m->regs);
	clk_bulk_disable_unprepare(m->n_clks, m->clks);
}

/**
 * msm7x30_mddi_pipe_update - push one full frame to the panel
 * @pipe:      embedded simple-display pipe
 * @old_state: previous plane state (unused; we are full-frame only)
 *
 * The headline hot path. One DCS 0x2C resets the panel's GRAM cursor,
 * one MDP4 setup arms the OVLP0 -> DMA_P -> MDDI chain at the new FB
 * address, and one TE-gated kickoff blocks until OVERLAY0_DONE before
 * returning. No damage iteration, no per-rect column/page DCS, no
 * partial updates -- treat every commit as full-screen.
 *
 * Note: dev_dbg / dev_err_ratelimited only -- this fires once per
 * frame at the panel rate, so unrate-limited dev_info() would flood.
 */
static void msm7x30_mddi_pipe_update(struct drm_simple_display_pipe *pipe,
				     struct drm_plane_state *old_state)
{
	struct msm7x30_mddi *m = pipe_to_msm7x30_mddi(pipe);
	struct drm_plane_state *state = pipe->plane.state;
	static bool first_frame;
	struct drm_framebuffer *fb;
	dma_addr_t fb_phys;
	int ret;

	if (!pipe->crtc.state->active)
		return;

	fb = state->fb;
	if (!fb)
		return;

	fb_phys = drm_fb_dma_get_gem_addr(fb, state, 0);

	if (!first_frame) {
		first_frame = true;
		dev_info(m->dev,
			 ".update: first frame %ux%u fb_phys=%pad (takeover=%d)\n",
			 m->width, m->height, &fb_phys,
			 msm7x30_mddi_drm_in_charge(m));
	}

	/*
	 * Soft handover: while the kmsg console is still painting the
	 * panel (drm_takeover == 0), DRM atomic commits land in the GEM
	 * buffer but we skip the MDP4 readout reprogram + DMA_P kick so
	 * we don't fight the kmsg autoflush. Once userspace writes 1 to
	 * the drm_takeover sysfs attribute, this path starts kicking
	 * and the next printk-driven autoflush short-circuits.
	 */
	/* Stash the current GEM source address so push_frame() can find it
	 * even while the takeover gate is still 0 (no kick yet, but the
	 * field tracks the freshest commit so a userspace flip immediately
	 * lands the most recent frame). */
	m->drm_fb_dma = fb_phys;

	if (!msm7x30_mddi_drm_in_charge(m))
		return;

	ret = msm7x30_mddi_push_frame(m);
	if (ret)
		dev_warn_ratelimited(m->dev,
				     "push_frame failed: %d\n", ret);
}

static const struct drm_simple_display_pipe_funcs msm7x30_mddi_pipe_funcs = {
	.enable  = msm7x30_mddi_pipe_enable,
	.disable = msm7x30_mddi_pipe_disable,
	.update  = msm7x30_mddi_pipe_update,
};

/* ==================================================================
 * Connector (fixed-mode, always-connected)
 * ==================================================================
 */

static const struct drm_display_mode msm7x30_mddi_mode = {
	DRM_SIMPLE_MODE(MSM7X30_MDDI_PANEL_WIDTH, MSM7X30_MDDI_PANEL_HEIGHT,
			52, 86),	/* approx mm dimensions for a 3.7" WVGA */
};

static int msm7x30_mddi_connector_get_modes(struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, &msm7x30_mddi_mode);
}

static const struct drm_connector_helper_funcs msm7x30_mddi_connector_hfuncs = {
	.get_modes = msm7x30_mddi_connector_get_modes,
};

static enum drm_connector_status
msm7x30_mddi_connector_detect(struct drm_connector *connector, bool force)
{
	return connector_status_connected;
}

static const struct drm_connector_funcs msm7x30_mddi_connector_funcs = {
	.detect			= msm7x30_mddi_connector_detect,
	.reset			= drm_atomic_helper_connector_reset,
	.fill_modes		= drm_helper_probe_single_connector_modes,
	.destroy		= drm_connector_cleanup,
	.atomic_duplicate_state	= drm_atomic_helper_connector_duplicate_state,
	.atomic_destroy_state	= drm_atomic_helper_connector_destroy_state,
};

static const struct drm_mode_config_funcs msm7x30_mddi_mode_config_funcs = {
	.fb_create	= drm_gem_fb_create,
	.atomic_check	= drm_atomic_helper_check,
	.atomic_commit	= drm_atomic_helper_commit,
};

static const uint32_t msm7x30_mddi_formats[] = {
	DRM_FORMAT_RGB565,
};

DEFINE_DRM_GEM_DMA_FOPS(msm7x30_mddi_fops);

static const struct drm_driver msm7x30_mddi_driver = {
	.driver_features	= DRIVER_GEM | DRIVER_MODESET | DRIVER_ATOMIC,
	.fops			= &msm7x30_mddi_fops,
	DRM_GEM_DMA_DRIVER_OPS_VMAP,
	.name			= "msm7x30-mddi",
	.desc			= "Qualcomm MSM7x30 MDDI command-mode DRM driver",
	.date			= "20260529",
	.major			= 1,
	.minor			= 0,
};

/* ==================================================================
 * Probe / remove
 * ==================================================================
 */

/*
 * Acquire one register window from a phandle target. We use devm_ on the
 * aggregator's dev (the caller), so the mapping is released when the
 * aggregator driver unbinds even though the underlying node belongs to a
 * different platform_device. of_iomap+devm_add_action would also work; this
 * is the same thing in one call.
 */
static void __iomem *msm7x30_disp_iomap(struct device *dev,
					struct device_node *np,
					const char *what)
{
	void __iomem *base;

	base = devm_of_iomap(dev, np, 0, NULL);
	if (IS_ERR(base))
		dev_err(dev, "failed to map %s regs from %pOF: %ld\n",
			what, np, PTR_ERR(base));
	return base;
}

/*
 * Pull all clocks declared on @child_np and stash them in @bulk. We grab
 * the underlying platform_device so devm_clk_bulk_get_all sees the right
 * of_node; the device reference is released via devm_add_action_or_reset
 * on the aggregator. Returns clock count or negative errno.
 */
static int msm7x30_disp_get_child_clocks(struct device *agg_dev,
					 struct device_node *child_np,
					 struct clk_bulk_data **bulk)
{
	struct platform_device *child_pdev;
	int n;

	child_pdev = of_find_device_by_node(child_np);
	if (!child_pdev)
		return -EPROBE_DEFER;	/* DT parse hasn't created it yet */

	n = devm_clk_bulk_get_all(&child_pdev->dev, bulk);

	/* devm_clk_bulk_get_all retains its own references to the clks; we
	 * can drop the platform_device ref now that we have the clk handles.
	 */
	put_device(&child_pdev->dev);
	return n;
}

static int msm7x30_mddi_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *mdp_np, *mddi_np;
	struct msm7x30_mddi *m;
	struct drm_device *drm;
	int n_mdp_clks, n_mddi_clks;
	struct clk_bulk_data *mdp_clks = NULL, *mddi_clks = NULL;
	int ret;

	dev_info(dev, "probing msm7x30-mddi DRM driver (qcom,msm7x30-display aggregator)\n");

	if (!dev->coherent_dma_mask) {
		ret = dma_coerce_mask_and_coherent(dev, DMA_BIT_MASK(32));
		if (ret)
			return dev_err_probe(dev, ret, "32-bit DMA mask failed\n");
	}

	mdp_np = of_parse_phandle(dev->of_node, "qcom,mdp", 0);
	if (!mdp_np)
		return dev_err_probe(dev, -EINVAL,
				     "missing qcom,mdp phandle on display node\n");
	dev_info(dev, "phandle qcom,mdp = %pOF\n", mdp_np);

	mddi_np = of_parse_phandle(dev->of_node, "qcom,mddi", 0);
	if (!mddi_np) {
		of_node_put(mdp_np);
		return dev_err_probe(dev, -EINVAL,
				     "missing qcom,mddi phandle on display node\n");
	}
	dev_info(dev, "phandle qcom,mddi = %pOF\n", mddi_np);

	m = devm_drm_dev_alloc(dev, &msm7x30_mddi_driver,
			       struct msm7x30_mddi, drm);
	if (IS_ERR(m)) {
		of_node_put(mddi_np);
		of_node_put(mdp_np);
		return PTR_ERR(m);
	}
	dev_info(dev, "drm_dev allocated\n");

	drm = &m->drm;
	m->dev = dev;
	m->width  = MSM7X30_MDDI_PANEL_WIDTH;
	m->height = MSM7X30_MDDI_PANEL_HEIGHT;
	m->stride = m->width * 2;		/* RGB565 */
	platform_set_drvdata(pdev, drm);

	/*
	 * Stage 1: resource enumeration that does NOT collide with the
	 * placeholder console's holdings. We resolve IRQs (queries the
	 * DT only -- no platform_device claim) and get clk references
	 * (devm-managed on the child pdevs, not on shared registers)
	 * BEFORE asking the placeholder to hand off. Every step prints
	 * a status line so autoflush paints them to the panel before
	 * the placeholder goes dark.
	 */
	m->mdp_irq = of_irq_get(mdp_np, 0);
	if (m->mdp_irq < 0) {
		ret = dev_err_probe(dev, m->mdp_irq, "missing MDP IRQ\n");
		goto err_put_nodes;
	}
	m->mddi_irq = of_irq_get(mddi_np, 0);
	if (m->mddi_irq < 0) {
		ret = dev_err_probe(dev, m->mddi_irq, "missing MDDI IRQ\n");
		goto err_put_nodes;
	}
	dev_info(dev, "IRQs resolved: MDP=%d MDDI=%d\n", m->mdp_irq, m->mddi_irq);

	n_mdp_clks = msm7x30_disp_get_child_clocks(dev, mdp_np, &mdp_clks);
	if (n_mdp_clks < 0) {
		ret = dev_err_probe(dev, n_mdp_clks, "failed to get MDP clocks\n");
		goto err_put_nodes;
	}
	dev_info(dev, "got %d MDP clocks\n", n_mdp_clks);
	n_mddi_clks = msm7x30_disp_get_child_clocks(dev, mddi_np, &mddi_clks);
	if (n_mddi_clks < 0) {
		ret = dev_err_probe(dev, n_mddi_clks, "failed to get MDDI clocks\n");
		goto err_put_nodes;
	}
	dev_info(dev, "got %d MDDI clocks\n", n_mddi_clks);

	/* Concatenate the two clk-bulk arrays into m->clks so the existing
	 * msm7x30_mddi_hw_* paths that prepare_enable / disable_unprepare in
	 * bulk keep working unchanged. */
	m->n_clks = n_mdp_clks + n_mddi_clks;
	m->clks = devm_kcalloc(dev, m->n_clks, sizeof(*m->clks), GFP_KERNEL);
	if (!m->clks) {
		ret = -ENOMEM;
		goto err_put_nodes;
	}
	memcpy(m->clks,              mdp_clks,  n_mdp_clks  * sizeof(*m->clks));
	memcpy(m->clks + n_mdp_clks, mddi_clks, n_mddi_clks * sizeof(*m->clks));
	dev_info(dev, "claimed %d clocks total (%d MDP + %d MDDI)\n",
		 m->n_clks, n_mdp_clks, n_mddi_clks);

	/*
	 * Stage 2: claim MDP and MDDI register windows. We're the only
	 * driver that wants these (the placeholder console no longer
	 * registers as a platform_driver -- its rendering code is part
	 * of this same module via msm7x30_mddi_kmsg.c).
	 */
	m->mdp_base  = msm7x30_disp_iomap(dev, mdp_np,  "MDP4");
	if (IS_ERR(m->mdp_base)) {
		ret = PTR_ERR(m->mdp_base);
		goto err_put_nodes;
	}
	m->mddi_base = msm7x30_disp_iomap(dev, mddi_np, "MDDI");
	if (IS_ERR(m->mddi_base)) {
		ret = PTR_ERR(m->mddi_base);
		goto err_put_nodes;
	}
	dev_info(dev, "regs mapped: mdp=%p mddi=%p\n",
		 m->mdp_base, m->mddi_base);

	/* Phandle nodes no longer needed after this point. */
	of_node_put(mddi_np);
	of_node_put(mdp_np);
	mdp_np = NULL;
	mddi_np = NULL;

	/*
	 * Regulators: bring-up DT declares none yet. Leave m->regs / m->n_regs
	 * zero so the .enable / .disable hooks short-circuit the regulator
	 * path. If a future board needs explicit supplies, wire them in here
	 * (no _get_all helper exists for regulators in 6.12; populate a small
	 * devm_kcalloc()'d array with names and call devm_regulator_bulk_get).
	 */
	m->n_regs = 0;
	m->regs = NULL;

	/* Bring the MDDI/MDP4 hardware to a known state and request IRQs. */
	ret = msm7x30_mddi_hw_init(m);
	if (ret) {
		ret = dev_err_probe(dev, ret, "msm7x30_mddi_hw_init failed\n");
		goto err_put_nodes;
	}

	/*
	 * Pre-DRM kmsg console: paint the kmsg tail to a private CMA
	 * framebuffer and arm the autoflush hook so subsequent printk()
	 * calls re-render to the panel. Skipped (default) while we
	 * bisect why probe wedges with kmsg enabled -- flip the
	 * skip_kmsg module parameter to bring it back.
	 */
	if (!skip_kmsg) {
		if (msm7x30_mddi_kmsg_init(m))
			dev_warn(dev, "kmsg console init failed; panel stays on splash until DRM\n");
	} else {
		dev_info(dev, "kmsg console init skipped (skip_kmsg=1)\n");
	}

	ret = drmm_mode_config_init(drm);
	if (ret)
		goto err_put_nodes;
	drm->mode_config.min_width  = MSM7X30_MDDI_PANEL_WIDTH;
	drm->mode_config.max_width  = MSM7X30_MDDI_PANEL_WIDTH;
	drm->mode_config.min_height = MSM7X30_MDDI_PANEL_HEIGHT;
	drm->mode_config.max_height = MSM7X30_MDDI_PANEL_HEIGHT;
	drm->mode_config.funcs = &msm7x30_mddi_mode_config_funcs;

	drm_connector_helper_add(&m->connector, &msm7x30_mddi_connector_hfuncs);
	ret = drm_connector_init(drm, &m->connector,
				 &msm7x30_mddi_connector_funcs,
				 DRM_MODE_CONNECTOR_DPI);
	if (ret)
		goto err_put_nodes;

	ret = drm_simple_display_pipe_init(drm, &m->pipe,
					   &msm7x30_mddi_pipe_funcs,
					   msm7x30_mddi_formats,
					   ARRAY_SIZE(msm7x30_mddi_formats),
					   NULL, &m->connector);
	if (ret)
		goto err_put_nodes;

	drm_mode_config_reset(drm);

	ret = drm_dev_register(drm, 0);
	if (ret)
		goto err_put_nodes;
	dev_info(dev, "DRM device registered (panel %ux%u RGB565)\n",
		 m->width, m->height);

#if IS_ENABLED(CONFIG_DRM_MSM7X30_MDDI_FBDEV)
	drm_fbdev_dma_setup(drm, 16);	/* preferred BPP 16 (RGB565) */
	dev_info(dev, "drm_fbdev_dma_setup done -- fbcon takeover follows\n");
#else
	dev_info(dev, "fbdev shim disabled (CONFIG_DRM_MSM7X30_MDDI_FBDEV=n)\n");
#endif

	ret = sysfs_create_group(&pdev->dev.kobj, &msm7x30_mddi_attr_group);
	if (ret)
		dev_warn(dev, "sysfs drm_takeover unavailable: %d\n", ret);

	/*
	 * Kernel-side auto-handoff: if userspace doesn't flip the gate
	 * within takeover_after_ms (default 5 s), do it ourselves. The
	 * sysfs store path cancels this if userspace beats the timer.
	 */
	INIT_DELAYED_WORK(&m->auto_takeover_work, msm7x30_mddi_auto_takeover_work);
	if (takeover_after_ms) {
		dev_info(dev,
			 "msm7x30_mddi probe complete; auto-handoff in %u ms (or echo 1 > .../drm_takeover)\n",
			 takeover_after_ms);
		schedule_delayed_work(&m->auto_takeover_work,
				      msecs_to_jiffies(takeover_after_ms));
	} else {
		dev_info(dev,
			 "msm7x30_mddi probe complete; auto-handoff disabled, awaiting sysfs drm_takeover\n");
	}
	return 0;

err_put_nodes:
	of_node_put(mddi_np);
	of_node_put(mdp_np);
	return ret;
}

/*
 * sysfs: /sys/devices/.../drm_takeover -- soft handover gate. Reading
 * returns the current state (0/1); writing 0 or 1 toggles. Once set to
 * 1, DRM atomic commits start kicking MDP4 (with the GEM framebuffer
 * as source) and the kmsg autoflush becomes a paint-into-stale-buffer
 * no-op. Userspace is expected to flip this after init has settled and
 * the kmsg surface is no longer interesting.
 */
static ssize_t drm_takeover_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct drm_device *drm = dev_get_drvdata(dev);
	struct msm7x30_mddi *m = drm_to_msm7x30_mddi(drm);

	return sysfs_emit(buf, "%d\n", atomic_read(&m->drm_takeover));
}

static ssize_t drm_takeover_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct drm_device *drm = dev_get_drvdata(dev);
	struct msm7x30_mddi *m = drm_to_msm7x30_mddi(drm);
	bool v;
	int ret;

	ret = kstrtobool(buf, &v);
	if (ret)
		return ret;

	/* If userspace flips it, cancel the auto-handoff -- whatever the
	 * user picked wins. */
	cancel_delayed_work_sync(&m->auto_takeover_work);
	msm7x30_mddi_set_takeover(m, v, "sysfs");
	return count;
}

static DEVICE_ATTR_RW(drm_takeover);

static struct attribute *msm7x30_mddi_attrs[] = {
	&dev_attr_drm_takeover.attr,
	NULL,
};

static const struct attribute_group msm7x30_mddi_attr_group = {
	.attrs = msm7x30_mddi_attrs,
};

static void msm7x30_mddi_remove(struct platform_device *pdev)
{
	struct drm_device *drm = platform_get_drvdata(pdev);
	struct msm7x30_mddi *m = drm_to_msm7x30_mddi(drm);

	cancel_delayed_work_sync(&m->auto_takeover_work);
	sysfs_remove_group(&pdev->dev.kobj, &msm7x30_mddi_attr_group);
	drm_dev_unplug(drm);
	drm_atomic_helper_shutdown(drm);
	msm7x30_mddi_kmsg_release(m);
	msm7x30_mddi_hw_fini(m);
}

static void msm7x30_mddi_shutdown(struct platform_device *pdev)
{
	drm_atomic_helper_shutdown(platform_get_drvdata(pdev));
}

static const struct of_device_id msm7x30_mddi_of_match[] = {
	{ .compatible = "qcom,msm7x30-display" },
	{ }
};
MODULE_DEVICE_TABLE(of, msm7x30_mddi_of_match);

static struct platform_driver msm7x30_mddi_platform_driver = {
	.driver = {
		/*
		 * Name matches the aggregator's compatible to keep
		 * /sys/bus/platform/drivers/ legible AND to avoid colliding
		 * with the placeholder console's mddi_host driver, which
		 * binds to mddi@ad600000 with name "msm7x30-mddi" and is
		 * still registered until msm_fb_unload() runs.
		 */
		.name		= "msm7x30-display",
		.of_match_table	= msm7x30_mddi_of_match,
	},
	.probe		= msm7x30_mddi_probe,
	.remove		= msm7x30_mddi_remove,
	.shutdown	= msm7x30_mddi_shutdown,
};

/*
 * Register at late_initcall (level 7), not the default device_initcall
 * (level 6). USB enumeration -- chipidea + qconcrpc + g_serial + the
 * ttyGS0 console attach -- all happens during level 6; by registering one
 * level later, the cable is up and ttyGS0 is the kernel-printk path
 * before this driver touches MDP/MDDI registers. Any wedge during
 * display bring-up is observable over the cable instead of leaving the
 * panel as the only output channel.
 */
static int __init msm7x30_mddi_drv_init(void)
{
	return platform_driver_register(&msm7x30_mddi_platform_driver);
}
late_initcall(msm7x30_mddi_drv_init);

static void __exit msm7x30_mddi_drv_exit(void)
{
	platform_driver_unregister(&msm7x30_mddi_platform_driver);
}
module_exit(msm7x30_mddi_drv_exit);

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("Qualcomm MSM7x30 MDDI command-mode DRM driver");
MODULE_LICENSE("GPL");
