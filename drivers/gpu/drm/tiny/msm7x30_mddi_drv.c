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
#include <drm/drm_blend.h>
#include <drm/drm_connector.h>
#include <drm/drm_drv.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_fourcc.h>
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

/*
 * Runtime gate for the fbdev/fbcon shim. When fbdev=Y, probe calls
 * drm_fbdev_dma_setup() which lets fbcon take over and paint the panel
 * with kernel text automatically. When N (default), no fbcon -- the
 * panel only updates when a userspace DRM client (e.g. drm-test) does
 * a modeset/commit. Useful for isolating bring-up issues:
 *
 *     modprobe msm7x30_mddi fbdev=1   -- fbcon drives panel
 *     modprobe msm7x30_mddi           -- userspace DRM client drives
 *
 * Requires CONFIG_DRM_MSM7X30_MDDI_FBDEV=y at build time (selects
 * DRM_FBDEV_EMULATION so drm_fbdev_dma_setup is linkable).
 */
static bool fbdev = true;
module_param(fbdev, bool, 0644);
MODULE_PARM_DESC(fbdev,
		 "Call drm_fbdev_dma_setup() in probe so fbcon takes over the panel (default: Y; cmdline msm7x30_mddi.fbdev=0 to disable)");

/*
 * Skip DCS Sleep Out (0x11) + Display On (0x29) in pipe_enable, and the
 * mirror Display Off (0x28) + Sleep In (0x10) in pipe_disable. HBOOT has
 * already brought the panel out of sleep and turned the display on for us,
 * so these are redundant in the hand-off scenario AND they hang for
 * ~200 ms each on wait_for_completion_timeout because we have no MDDI ISR
 * acking them yet (IRQs intentionally not installed -- the ops table will
 * own this once we know which INT bits to unmask).
 *
 * Set to N once the MDDI ISR is wired so .enable can properly sequence
 * the panel state machine from a cold start.
 */
static bool skip_dcs_init = 1;
module_param(skip_dcs_init, bool, 0644);
MODULE_PARM_DESC(skip_dcs_init,
		 "Skip Sleep Out / Display On / Display Off / Sleep In DCS in pipe enable/disable (default: Y; HBOOT already brought the panel up)");

/*
 * Diagnostic verbose-update toggle. When Y, every pipe_update call logs
 * the fb_phys + fourcc; when N (default), only the first commit logs and
 * the steady-state hot path stays quiet. Useful for confirming whether
 * fbcon / drm_fb_helper damage tracking is actually generating atomic
 * commits, or whether the dirty path is stuck somewhere upstream.
 *
 *   echo Y > /sys/module/msm7x30_mddi/parameters/verbose_update
 */
static bool verbose_update;
module_param(verbose_update, bool, 0644);
MODULE_PARM_DESC(verbose_update,
		 "Log every pipe_update commit (default N; otherwise log only the first)");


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

	if (skip_dcs_init) {
		dev_info(m->dev, ".enable: Sleep Out / Display On SKIPPED (skip_dcs_init=Y; HBOOT brought panel up)\n");
	} else {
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
	}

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

	/*
	 * Stop the refresh worker from pushing what is now a stale
	 * framebuffer address. When the DRM client (drm-test, fbcon, etc.)
	 * detaches and the underlying GEM buffer is freed, m->drm_fb_dma
	 * still holds its old bus address; the periodic refresh worker
	 * would happily MDP4-DMA from that freed range and the panel ends
	 * up showing uninitialised memory ("urandom-like corruption a few
	 * seconds after drm-test exits"). Clear it here so push_frame
	 * returns -EINVAL and the worker no-ops until the next .update.
	 */
	m->drm_fb_dma = 0;

	if (skip_dcs_init) {
		dev_info(m->dev, ".disable: Display Off / Sleep In SKIPPED (skip_dcs_init=Y; leave panel awake so next enable doesn't need Sleep Out)\n");
	} else {
		msm7x30_mddi_send_dcs(m, 0x28);	/* Display Off */
		msm7x30_mddi_send_dcs(m, 0x10);	/* Sleep In */
	}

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
/*
 * Coalesced push_frame -- runs from process context after pipe_update
 * stops rearming the delayed_work. Multiple atomic commits within
 * commit_debounce_ms collapse to one push.
 */
static void msm7x30_mddi_commit_work(struct work_struct *w)
{
	struct msm7x30_mddi *m = container_of(to_delayed_work(w),
					      struct msm7x30_mddi,
					      commit_work);
	int ret;

	if (!m->drm_fb_dma)
		return;

	ret = msm7x30_mddi_push_frame(m);
	if (ret && ret != -EINVAL)
		dev_warn_ratelimited(m->dev,
				     "commit push_frame returned %d\n", ret);
}

static void msm7x30_mddi_pipe_update(struct drm_simple_display_pipe *pipe,
				     struct drm_plane_state *old_state)
{
	struct msm7x30_mddi *m = pipe_to_msm7x30_mddi(pipe);
	struct drm_plane_state *state = pipe->plane.state;
	static bool first_frame;
	struct drm_framebuffer *fb;
	dma_addr_t fb_phys;

	if (!pipe->crtc.state->active)
		return;

	fb = state->fb;
	if (!fb)
		return;

	fb_phys = drm_fb_dma_get_gem_addr(fb, state, 0);

	if (verbose_update || !first_frame) {
		first_frame = true;
		dev_info(m->dev,
			 ".update: %ux%u fb_phys=%pad fourcc=0x%08x\n",
			 m->width, m->height, &fb_phys, fb->format->format);
	}

	/*
	 * Pick the MDP4 RGB-pipe UNPACK_PATTERN that matches the source
	 * framebuffer's pixel-format. The downstream values come from
	 * mdp4_overlay_format2pipe in the CodeAurora MSM7x30 tree:
	 *   RGB565 (R-high, G-mid, B-low): 0x00020001
	 *   BGR565 (B-high, G-mid, R-low): 0x00010002
	 * setup_full_frame writes this when programming the pipe.
	 */
	if (fb->format->format == DRM_FORMAT_RGB565)
		m->src_unpack_pattern = 0x00020001;
	else
		m->src_unpack_pattern = 0x00010002;	/* BGR565 + default */

	/*
	 * Translate plane rotation into MDP4 RGB-pipe OP_MODE flip bits.
	 * 180-degree rotation is FLIP_LR | FLIP_UD. 90 and 270 require
	 * the rotator block, handled in push_frame; treat the FLIP bits
	 * as accumulating with REFLECT_X / REFLECT_Y so an explicit
	 * reflect XOR'd with a 180 rotation cancels in the expected way.
	 */
	m->src_op_mode = 0;
	switch (state->rotation & DRM_MODE_ROTATE_MASK) {
	case DRM_MODE_ROTATE_180:
		m->src_op_mode ^= MDP4_PIPE_OP_FLIP_LR | MDP4_PIPE_OP_FLIP_UD;
		break;
	default:
		break;
	}
	if (state->rotation & DRM_MODE_REFLECT_X)
		m->src_op_mode ^= MDP4_PIPE_OP_FLIP_LR;
	if (state->rotation & DRM_MODE_REFLECT_Y)
		m->src_op_mode ^= MDP4_PIPE_OP_FLIP_UD;

	m->rotation = state->rotation;
	m->drm_fb_dma = fb_phys;

	/*
	 * Push synchronously from the atomic-commit context. pipe_update
	 * runs in process context (drm_atomic_helper commit thread); we
	 * can sleep here (the kickoff busy-polls for DONE up to 100 ms).
	 * Swap-to-pixel latency is one MDP4 kick. fbcon damage-coalescing,
	 * if needed, lives in drm_fb_helper / fb_defio above us -- this
	 * path serves every DRM atomic commit equally and shouldn't try to
	 * second-guess what fed it.
	 */
	{
		int ret = msm7x30_mddi_push_frame(m);

		if (ret && ret != -EINVAL)
			dev_warn_ratelimited(m->dev,
					     ".update push returned %d\n",
					     ret);
	}
}

/*
 * Reject commits whose framebuffer dimensions don't match the panel
 * mode rotated by the requested rotation:
 *
 *   rotation 0 or 180 (or pure reflect): fb dims = panel
 *   rotation 90 or 270:                  fb dims = swapped panel dims
 *
 * Also reject 90/270 outright when the rotator hardware isn't mapped.
 */
static int msm7x30_mddi_pipe_check(struct drm_simple_display_pipe *pipe,
				   struct drm_plane_state *plane_state,
				   struct drm_crtc_state *crtc_state)
{
	struct msm7x30_mddi *m = pipe_to_msm7x30_mddi(pipe);
	struct drm_framebuffer *fb = plane_state->fb;
	unsigned int quad;

	if (!fb)
		return 0;

	quad = plane_state->rotation & DRM_MODE_ROTATE_MASK;
	if (quad == DRM_MODE_ROTATE_90 || quad == DRM_MODE_ROTATE_270) {
		if (!m->rotator_base)
			return -EINVAL;
		if (fb->width != m->height || fb->height != m->width)
			return -EINVAL;
	} else {
		if (fb->width != m->width || fb->height != m->height)
			return -EINVAL;
	}
	return 0;
}

static const struct drm_simple_display_pipe_funcs msm7x30_mddi_pipe_funcs = {
	.enable  = msm7x30_mddi_pipe_enable,
	.disable = msm7x30_mddi_pipe_disable,
	.check   = msm7x30_mddi_pipe_check,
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
	/*
	 * drm_gem_fb_create_with_dirty (vs plain drm_gem_fb_create) installs
	 * a drm_framebuffer_funcs.dirty hook (= drm_atomic_helper_dirtyfb) on
	 * each fb. Without that hook drm_fb_helper_damage_work checks
	 * helper->fb->funcs->dirty, sees NULL, and silently returns -- which
	 * is exactly why fbcon writes weren't reaching the panel after the
	 * initial set_par commit. With it, every fbcon damage burst -> dirty
	 * hook -> atomic commit -> our pipe_update -> push_frame.
	 */
	.fb_create	= drm_gem_fb_create_with_dirty,
	.atomic_check	= drm_atomic_helper_check,
	.atomic_commit	= drm_atomic_helper_commit,
};

/*
 * Both RGB565 and BGR565 are advertised. The driver switches the MDP4
 * UNPACK_PATTERN per atomic commit based on fb->format->format (see
 * msm7x30_mddi_pipe_update), so userspace can produce either layout
 * and the hardware reads channels back into the right output positions:
 *
 *   DRM_FORMAT_RGB565 -> UNPACK 0x00020001  (downstream MDP_RGB_565)
 *   DRM_FORMAT_BGR565 -> UNPACK 0x00010002  (downstream MDP_BGR_565)
 *
 * Advertising both is what lets drm_fbdev_dma's generic emulator bind
 * (it requires DRM_FORMAT_RGB565 specifically), while drm-test and
 * other userspace clients can still pick BGR565 explicitly via ADDFB2.
 */
/*
 * Order matters: drm-test (and most userspace) picks the first advertised
 * format by default. Empirically the NT35582 + MDP4 path on this hardware
 * wants BGR565 byte order with UNPACK_PATTERN 0x00010002 (downstream
 * drm-tiny working config); feeding RGB565 + 0x00020001 there produces
 * R/B-swapped colours (drm-test b -> pink/salmon, drm-test r -> ~teal).
 *
 * Userspace that explicitly wants RGB565 can still pick it -- both are
 * advertised, the driver swaps UNPACK_PATTERN per .update.
 */
static const uint32_t msm7x30_mddi_formats[] = {
	DRM_FORMAT_BGR565,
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
 * Acquire one register window from a phandle target. devm_of_iomap()
 * would be more concise but it internally calls devm_request_mem_region,
 * which clashes with the in-tree FB_MSM7X30 placeholder driver: the
 * placeholder's msm-fb probe binds first and request_mem_region's the MDP
 * window, so we'd then get -EBUSY when modprobed. Do the two-step
 * (of_address_to_resource + devm_ioremap) by hand so we share the region
 * without claiming exclusive ownership.
 */
static void __iomem *msm7x30_disp_iomap(struct device *dev,
					struct device_node *np,
					const char *what)
{
	struct resource res;
	void __iomem *base;
	int ret;

	ret = of_address_to_resource(np, 0, &res);
	if (ret) {
		dev_err(dev, "failed to resolve %s regs from %pOF: %d\n",
			what, np, ret);
		return ERR_PTR(ret);
	}

	base = devm_ioremap(dev, res.start, resource_size(&res));
	if (!base) {
		dev_err(dev, "failed to map %s regs from %pOF (%pR)\n",
			what, np, &res);
		return ERR_PTR(-ENOMEM);
	}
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

	/* Optional MSM rotator (90/270 rotation pre-pass). */
	{
		struct device_node *rot_np;

		rot_np = of_parse_phandle(dev->of_node, "qcom,rotator", 0);
		if (rot_np) {
			m->rotator_base = msm7x30_disp_iomap(dev, rot_np,
							     "ROTATOR");
			if (IS_ERR(m->rotator_base)) {
				ret = PTR_ERR(m->rotator_base);
				m->rotator_base = NULL;
			} else {
				m->rotator_irq = of_irq_get(rot_np, 0);
				if (m->rotator_irq < 0)
					m->rotator_irq = 0;
				dev_info(dev,
					 "rotator regs mapped: base=%p irq=%d\n",
					 m->rotator_base, m->rotator_irq);
			}
			of_node_put(rot_np);
			if (ret)
				goto err_put_nodes;
		}
	}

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
	 * Tell push_frame where the simplefb buffer is. earlycon-fb and
	 * (later) simpledrm fbdev write into this; the refresh worker
	 * kicks MDP4 to push it to the panel. Hard-coded for now -- the
	 * speedy chosen node carries reg = <0x2fd00000 ...>.
	 *
	 * TODO: parse from chosen { framebuffer { reg = ...; }; } via
	 * of_get_property so different boards pick up their own address.
	 */
	m->simplefb_dma = 0x2fd00000;

	/* Periodic MDP4 push worker. Kicks every refresh_interval_ms
	 * (default 100 ms) so anything written into the simplefb buffer
	 * by earlycon-fb / simpledrm becomes visible on the panel. */
	msm7x30_mddi_refresh_start(m);

	/*
	 * Commit-debounce work. pipe_update mod_delayed_work()s this so
	 * a burst of atomic commits coalesces into one push_frame.
	 * Default 50 ms; the periodic refresh worker above remains as a
	 * safety net while we validate the commit-driven path.
	 */
	/* commit_work + commit_debounce_ms stay in struct msm7x30_mddi for
	 * future fbcon damage-coalescing; pipe_update pushes synchronously
	 * now and never uses them. */
	INIT_DELAYED_WORK(&m->commit_work, msm7x30_mddi_commit_work);
	m->commit_debounce_ms = 0;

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

	/*
	 * Expose all four rotations plus horizontal/vertical reflect.
	 * 0 and 180 (plus reflects) go through the RGB-pipe OP_MODE flip
	 * bits in pipe_update; 90 and 270 will route through the MDP4
	 * rotator block in a follow-up commit. Default to 0 so existing
	 * userspace and fbcon behaviour is unchanged.
	 */
	ret = drm_plane_create_rotation_property(&m->pipe.plane,
						 DRM_MODE_ROTATE_0,
						 DRM_MODE_ROTATE_0 |
						 DRM_MODE_ROTATE_90 |
						 DRM_MODE_ROTATE_180 |
						 DRM_MODE_ROTATE_270 |
						 DRM_MODE_REFLECT_X |
						 DRM_MODE_REFLECT_Y);
	if (ret)
		goto err_put_nodes;

	drm_mode_config_reset(drm);

	ret = drm_dev_register(drm, 0);
	if (ret)
		goto err_put_nodes;
	dev_info(dev, "DRM device registered (panel %ux%u RGB565)\n",
		 m->width, m->height);

#if IS_ENABLED(CONFIG_DRM_MSM7X30_MDDI_FBDEV)
	if (fbdev) {
		drm_fbdev_dma_setup(drm, 16);	/* preferred BPP 16 (RGB565) */
		dev_info(dev, "drm_fbdev_dma_setup done -- fbcon takeover follows\n");
	} else {
		dev_info(dev, "fbdev shim available but disabled at runtime (modprobe fbdev=1 to enable)\n");
	}
#else
	dev_info(dev, "fbdev shim not built in (CONFIG_DRM_MSM7X30_MDDI_FBDEV=n)\n");
#endif

	dev_info(dev, "msm7x30_mddi probe complete\n");
	return 0;

err_put_nodes:
	of_node_put(mddi_np);
	of_node_put(mdp_np);
	return ret;
}

static void msm7x30_mddi_remove(struct platform_device *pdev)
{
	struct drm_device *drm = platform_get_drvdata(pdev);
	struct msm7x30_mddi *m = drm_to_msm7x30_mddi(drm);

	drm_dev_unplug(drm);
	drm_atomic_helper_shutdown(drm);
	cancel_delayed_work_sync(&m->commit_work);
	msm7x30_mddi_refresh_stop(m);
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
