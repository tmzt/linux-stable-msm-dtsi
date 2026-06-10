// SPDX-License-Identifier: GPL-2.0
/*
 * msm7x30_mddi_hw.c — low-level MDDI host + MDP4 routines for the
 * MSM7x30 MDDI command-mode DRM driver.
 *
 * The display path implemented here is:
 *
 *   framebuffer -> MDP4 RGB1 pipe -> OVLP0 mixer (base stage)
 *                                 -> DMA_P -> MDDI host -> panel RAM
 *
 * The panel runs in autonomous full-frame command mode. Per update the
 * CPU only sends DCS 0x2C (WRITE_MEMORY_START) on the MDDI control
 * plane (PRI_PTR); the actual pixel bytes are pushed by MDP4 DMA. The
 * panel signals each Tearing-Effect (TE) pulse as an MDDI reverse-link
 * packet which the host surfaces as MDDI_INT_REV_DATA_AVAIL — we wait
 * on that IRQ rather than polling.
 *
 * Register sequencing here is mirrored from the fbdev bring-up code in
 * drivers/video/fbdev/msm/{mddi_host,mdp4_mddi,mdp4_overlay}.c, which
 * was validated on real hardware. Refer to those files when reading
 * this driver.
 *
 * Copyright (C) 2025 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ktime.h>
#include <linux/iopoll.h>

#include <drm/drm_blend.h>

#include "msm7x30_mddi.h"
#include "msm7x30_mddi_hw.h"

/* TE / OVERLAY0_DONE wait budget. The b9f6_5560 panel runs ~60 Hz, so 50 ms
 * is ~3 frames of slack — enough to absorb a missed TE without hanging. */
#define MSM7X30_MDDI_TE_TIMEOUT_MS	50
#define MSM7X30_MDDI_DCS_TIMEOUT_MS	50

/* --- low-level register helpers ------------------------------------- */

static inline u32 mddi_rd(struct msm7x30_mddi *m, u32 reg)
{
	return readl(m->mddi_base + reg);
}

static inline void mddi_wr(struct msm7x30_mddi *m, u32 reg, u32 val)
{
	writel(val, m->mddi_base + reg);
}

static inline u32 mdp_rd(struct msm7x30_mddi *m, u32 reg)
{
	return readl(m->mdp_base + reg);
}

static inline void mdp_wr(struct msm7x30_mddi *m, u32 reg, u32 val)
{
	writel(val, m->mdp_base + reg);
}

static inline u32 rot_rd(struct msm7x30_mddi *m, u32 reg)
{
	return readl(m->rotator_base + reg);
}

static inline void rot_wr(struct msm7x30_mddi *m, u32 reg, u32 val)
{
	writel(val, m->rotator_base + reg);
}

/* --- interrupt service routines ------------------------------------- */

/*
 * MDDI host ISR.
 *
 * Reads MDDI_INT, write-1-to-clears whatever was latched, and signals
 * the corresponding completion. REV_DATA_AVAIL is the TE pulse from the
 * panel; PRI_LINK_LIST_DONE is the host saying our DCS submit drained.
 *
 * We also clear the "noise" bits in MDDI_INT_NEED_CLEAR so transient
 * link conditions (CRC errors, RTD failures, etc) don't latch forever.
 */
static irqreturn_t msm7x30_mddi_isr(int irq, void *dev_id)
{
	struct msm7x30_mddi *m = dev_id;
	static bool first_te, first_dcs_done;
	u32 status, unexpected;

	status = mddi_rd(m, MDDI_INT);
	if (!status)
		return IRQ_NONE;

	/* W1C everything we observed in one shot; downstream does the same. */
	mddi_wr(m, MDDI_INT, status);

	if (status & MDDI_INT_REV_DATA_AVAIL) {
		/* TODO(phase3): actually drain MDDI_REV_PTR buffer and check
		 * the packet's client_id to confirm it is the panel's TE
		 * report. For now any reverse-link packet is treated as TE,
		 * which matches the panel's behaviour during bring-up. */
		if (!first_te) {
			first_te = true;
			dev_info(m->dev, "first TE (MDDI rev-data, INT=0x%08x)\n",
				 status);
		}
		complete(&m->te_done);
	}

	if (status & MDDI_INT_PRI_LINK_LIST_DONE) {
		if (!first_dcs_done) {
			first_dcs_done = true;
			dev_info(m->dev, "first DCS-done IRQ (INT=0x%08x)\n",
				 status);
		}
		complete(&m->dcs_done);
	}

	/*
	 * Surface any other bits at warn_ratelimited so a runaway link
	 * (CRC, RTD failure, underflow, overwrite) shows up in dmesg.
	 * MDDI_INT_NEED_CLEAR are the "informational" bits we don't act on.
	 */
	unexpected = status &
		     ~(MDDI_INT_REV_DATA_AVAIL | MDDI_INT_PRI_LINK_LIST_DONE |
		       MDDI_INT_NEED_CLEAR);
	if (unexpected)
		dev_warn_ratelimited(m->dev,
				     "MDDI INT unexpected bits 0x%08x (full=0x%08x)\n",
				     unexpected, status);

	return IRQ_HANDLED;
}

/*
 * MDP4 ISR. Reads INTR_STATUS, W1Cs via INTR_CLEAR (per the
 * mainline-mdp4 docs, INTR_STATUS itself is read-only). Signals
 * frame_done on OVERLAY0_DONE; DMA_P_DONE is observed and cleared but
 * not consumed (the kickoff sequence treats OVERLAY0_DONE as the
 * authoritative "next-frame-OK" event, matching mdp4_mddi.c).
 */
static irqreturn_t msm7x30_mdp_isr(int irq, void *dev_id)
{
	struct msm7x30_mddi *m = dev_id;
	static bool first_overlay_done, first_dma_p_done;
	u32 status;

	status = mdp_rd(m, MDP4_INTR_STATUS);
	if (!status)
		return IRQ_NONE;

	mdp_wr(m, MDP4_INTR_CLEAR, status);

	if (status & MDP4_INTR_OVERLAY0_DONE) {
		if (!first_overlay_done) {
			first_overlay_done = true;
			dev_info(m->dev,
				 "first MDP OVERLAY0_DONE (STATUS=0x%08x)\n",
				 status);
		}
		complete(&m->frame_done);
	}

	if ((status & MDP4_INTR_DMA_P_DONE) && !first_dma_p_done) {
		first_dma_p_done = true;
		dev_info(m->dev, "first MDP DMA_P_DONE (STATUS=0x%08x)\n",
			 status);
	}

	return IRQ_HANDLED;
}

/*
 * MSM Rotator ISR. The rotator signals completion via INTR_STATUS bit
 * 0 (MSM_ROTATOR_INTR_DONE); ack via W1C to INTR_CLEAR and wake the
 * push_frame() path waiting on @rotator_done.
 */
irqreturn_t msm7x30_rotator_irq(int irq, void *dev_id)
{
	struct msm7x30_mddi *m = dev_id;
	u32 status;

	status = rot_rd(m, MSM_ROTATOR_INTR_STATUS);
	if (!status)
		return IRQ_NONE;

	rot_wr(m, MSM_ROTATOR_INTR_CLEAR, status);

	if (status & MSM_ROTATOR_INTR_DONE)
		complete(&m->rotator_done);

	return IRQ_HANDLED;
}

/* --- exported low-level API ----------------------------------------- */

/**
 * msm7x30_mddi_hw_init() - one-time hardware bring-up for the driver
 * @m: driver state (must have dev/mddi_base/mdp_base/irqs populated)
 *
 * Allocates the reused DCS link-list entry, initialises the per-event
 * completions, requests the MDDI and MDP IRQs, then programs the MDP4
 * top-level registers (portmap, interface select, read-pending,
 * INTR_ENABLE) and enables the MDDI interrupts the driver actually
 * uses (REV_DATA_AVAIL for TE, PRI_LINK_LIST_DONE for DCS completion).
 *
 * Clocks are NOT touched here — on MSM7x30 the apps CPU does not own
 * the MDDI/MDP clocks and writing the clock-control registers AXI-
 * faults. The fbdev bring-up demonstrated HBOOT leaves both blocks
 * clocked at hand-off and clk_ignore_unused keeps them alive. Phase 3
 * will revisit when proper clock-tree ownership lands.
 *
 * Return: 0 on success, negative errno on failure.
 */
int msm7x30_mddi_hw_init(struct msm7x30_mddi *m)
{
	u32 mdp_hw_version, mddi_version, mddi_stat, mddi_int_en_rb;
	int ret;

	if (!m || !m->dev || !m->mddi_base || !m->mdp_base)
		return -EINVAL;

	/*
	 * Default to the placeholder-style busy-poll kickoff -- this is
	 * what the old drivers/video/fbdev/msm/ placeholder console did,
	 * and it's known to work during early boot when the TE / reverse
	 * link is not yet behaving deterministically. The DRM path can
	 * switch to msm7x30_mddi_ops_te_gated at runtime once vblank /
	 * TE is observable.
	 */
	if (!m->ops)
		m->ops = &msm7x30_mddi_ops_placeholder;

	/*
	 * Read hardware identity / state before we touch anything. These
	 * three values are the single most useful thing the bring-up log
	 * can carry: HBOOT's MDP and MDDI state at hand-off.
	 */
	mdp_hw_version = mdp_rd(m, MDP4_VERSION);
	mddi_version   = mddi_rd(m, MDDI_VERSION);
	mddi_stat      = mddi_rd(m, MDDI_STAT);
	dev_info(m->dev,
		 "hw_init entry: MDP HW_VERSION=0x%08x, MDDI VERSION=0x%08x STAT=0x%08x\n",
		 mdp_hw_version, mddi_version, mddi_stat);

	init_completion(&m->te_done);
	init_completion(&m->dcs_done);
	init_completion(&m->frame_done);

	m->cmd_ll = dma_alloc_coherent(m->dev, sizeof(*m->cmd_ll),
				       &m->cmd_ll_dma, GFP_KERNEL);
	if (!m->cmd_ll)
		return -ENOMEM;

	/*
	 * IRQs intentionally NOT requested here. The post-USB modprobe path
	 * triggered an interrupt storm (HBOOT left status bits latched; our
	 * ISR W1Cs them but the level is held by another bit we don't clear)
	 * that wedged the single-CPU system. DCS sends fall back to
	 * wait_for_completion_timeout and time out gracefully. The IRQ-based
	 * fast path will be enabled via an alternative m->ops entry once we
	 * understand which status bits to mask, so the choice is made at
	 * activation time rather than at hw_init time.
	 */
	dev_info(m->dev, "MDP/MDDI IRQs not installed (ops table will own this when ready)\n");

	/*
	 * MDP4 top-level bring-up. Mirrors msm_fb.c::mdp4_hw_init equivalent:
	 *   - EBI2 port mapping (MDP DMAs out of EBI-mapped RAM)
	 *   - MDDI primary as the display interface
	 *   - 3 outstanding read-requests (recommended when MDP clk < AXI clk)
	 *   - per-frame DONE interrupts enabled so STATUS latches them and
	 *     the IRQ line fires.
	 */
	mdp_wr(m, MDP4_PORTMAP_MODE,  MDP4_PORTMAP_MODE_EBI2);
	mdp_wr(m, MDP4_DISP_INTF_SEL, MDP4_DISP_INTF_MDDI_PRIMARY);
	mdp_wr(m, MDP4_RD_REQ,        MDP4_RD_REQ_3PENDING);
	mdp_wr(m, MDP4_INTR_CLEAR,    MDP4_INTR_OVERLAY0_DONE |
				      MDP4_INTR_DMA_P_DONE);
	mdp_wr(m, MDP4_INTR_ENABLE,   MDP4_INTR_OVERLAY0_DONE |
				      MDP4_INTR_DMA_P_DONE);

	/*
	 * Enable the MDP and MDDI clocks for the lifetime of the driver.
	 * Only USB_HS_CORE/AHB are CLK_IS_CRITICAL in gcc-msm7x30, so
	 * clk_disable_unused() at late_initcall would otherwise gate the
	 * MDP/PMDH clocks HBOOT left running -- and any subsequent MDP4
	 * DMA / MDDI write would do nothing because the internal logic
	 * is clock-gated even though the AHB-side register interface
	 * still responds. (This is why the original placeholder console
	 * "worked" -- it was hitting registers but the DMA was a no-op
	 * unless something else kept the clocks alive.)
	 */
	ret = clk_bulk_prepare_enable(m->n_clks, m->clks);
	if (ret) {
		dev_err(m->dev,
			"failed to prepare+enable MDP/MDDI clocks: %d\n", ret);
		goto err_free_ll;
	}
	dev_info(m->dev,
		 "clocks prepared+enabled: %d entries from MDP+MDDI\n",
		 m->n_clks);

	/*
	 * MDDI host interrupts: clear any HBOOT-latched bits but DO NOT
	 * enable any sources here. The placeholder-style push path
	 * (default at probe-time) drives the panel entirely by busy-
	 * polling MDP4_INTR_STATUS -- it doesn't need TE or DCS-done
	 * IRQs. The TE-gated path enables MDDI_INT_REV_DATA_AVAIL +
	 * PRI_LINK_LIST_DONE itself when it switches in.
	 *
	 * Enabling REV_DATA_AVAIL here while the link is also being
	 * woken below produced an IRQ storm: as soon as the link comes
	 * up the panel starts sending periodic reverse-link TE packets,
	 * the ISR W1Cs the status bit but the underlying MDDI_REV_PTR
	 * buffer stays non-empty so HW re-raises immediately. The
	 * single-core CPU gets stuck serving the storm and no other
	 * initcall makes forward progress (USB chipidea retry never
	 * fires, etc.). Wait until TE is actually needed.
	 */
	mddi_wr(m, MDDI_INT_EN, 0);
	mddi_wr(m, MDDI_INT,    ~0u);
	mddi_int_en_rb = mddi_rd(m, MDDI_INT_EN);

	/*
	 * Wake the MDDI link out of HBOOT's idle state and disable
	 * auto-hibernate. The refresh worker (and any pre-DRM-.enable
	 * push path) needs the link active before its DMA bursts will
	 * actually reach the panel.
	 *   0x0900 = MDDI_CMD_LINK_ACTIVE  -- request the link be active
	 *   0x0300 = MDDI_CMD_HIBERNATE|0  -- disable auto-hibernate
	 *
	 * MDDI_INT_EN is left at 0 above so the panel's reverse-link TE
	 * packets don't cause an ISR storm (the placeholder ops don't
	 * need TE; the te_gated ops enables its own IRQs when needed).
	 */
	mddi_wr(m, MDDI_CMD, MDDI_CMD_LINK_ACTIVE);
	udelay(100);
	mddi_wr(m, MDDI_CMD, MDDI_CMD_HIBERNATE);
	udelay(100);
	dev_info(m->dev,
		 "MDDI link woken: STAT=0x%08x (link_active bit=%u)\n",
		 mddi_rd(m, MDDI_STAT),
		 !!(mddi_rd(m, MDDI_STAT) & MDDI_STAT_LINK_ACTIVE));

	/*
	 * Optional MSM rotator block (90/270 rotation pre-pass). The probe
	 * populates @rotator_base and @rotator_irq from a phandle if the DT
	 * provides one; otherwise the rotator stays unmapped and 90/270 are
	 * rejected in atomic_check.
	 */
	if (m->rotator_base) {
		init_completion(&m->rotator_done);
		m->rotator_first_session = false;

		m->rotator_intermediate_size = m->width * m->height * 2;
		m->rotator_intermediate =
			dma_alloc_coherent(m->dev,
					   m->rotator_intermediate_size,
					   &m->rotator_intermediate_dma,
					   GFP_KERNEL);
		if (!m->rotator_intermediate) {
			ret = -ENOMEM;
			goto err_free_ll;
		}

		rot_wr(m, MSM_ROTATOR_INTR_CLEAR, ~0u);
		rot_wr(m, MSM_ROTATOR_INTR_ENABLE, 0);

		if (m->rotator_irq > 0) {
			ret = devm_request_irq(m->dev, m->rotator_irq,
					       msm7x30_rotator_irq, 0,
					       "msm7x30-rotator", m);
			if (ret) {
				dev_err(m->dev,
					"failed to request rotator IRQ %d: %d\n",
					m->rotator_irq, ret);
				goto err_free_rot;
			}
		}
		dev_info(m->dev,
			 "rotator ready: irq=%d intermediate=%pad (%zu bytes)\n",
			 m->rotator_irq,
			 &m->rotator_intermediate_dma,
			 m->rotator_intermediate_size);
	}

	dev_info(m->dev,
		 "hw_init done: MDDI IRQ=%d MDP IRQ=%d, INT_EN(rb)=0x%08x, cmd_ll @%pad\n",
		 m->mddi_irq, m->mdp_irq, mddi_int_en_rb, &m->cmd_ll_dma);
	return 0;

err_free_rot:
	dma_free_coherent(m->dev, m->rotator_intermediate_size,
			  m->rotator_intermediate, m->rotator_intermediate_dma);
	m->rotator_intermediate = NULL;
err_free_ll:
	dma_free_coherent(m->dev, sizeof(*m->cmd_ll), m->cmd_ll, m->cmd_ll_dma);
	m->cmd_ll = NULL;
	return ret;
}

/**
 * msm7x30_mddi_hw_fini() - tear down what hw_init() set up
 * @m: driver state previously passed to msm7x30_mddi_hw_init()
 *
 * Masks the MDDI interrupts, masks the MDP per-frame DONE
 * interrupts, then frees the coherent DCS link-list entry. IRQ
 * handlers were registered with devm_request_irq() and are released
 * automatically when the device unbinds, so we don't free_irq() here.
 */
void msm7x30_mddi_hw_fini(struct msm7x30_mddi *m)
{
	if (!m)
		return;

	/* Mask before tearing down so a stray IRQ can't touch freed state. */
	if (m->mddi_base) {
		mddi_wr(m, MDDI_INT_EN, 0);
		mddi_wr(m, MDDI_INT, ~0u);
	}
	if (m->mdp_base) {
		mdp_wr(m, MDP4_INTR_ENABLE, 0);
		mdp_wr(m, MDP4_INTR_CLEAR,
		       MDP4_INTR_OVERLAY0_DONE | MDP4_INTR_DMA_P_DONE);
	}

	/* Drop the lifetime-enable reference that hw_init took. */
	clk_bulk_disable_unprepare(m->n_clks, m->clks);

	if (m->rotator_base) {
		rot_wr(m, MSM_ROTATOR_INTR_ENABLE, 0);
		rot_wr(m, MSM_ROTATOR_INTR_CLEAR, ~0u);
	}
	if (m->rotator_intermediate) {
		dma_free_coherent(m->dev, m->rotator_intermediate_size,
				  m->rotator_intermediate,
				  m->rotator_intermediate_dma);
		m->rotator_intermediate = NULL;
	}

	if (m->cmd_ll) {
		dma_free_coherent(m->dev, sizeof(*m->cmd_ll),
				  m->cmd_ll, m->cmd_ll_dma);
		m->cmd_ll = NULL;
	}
}

/**
 * msm7x30_mddi_send_dcs() - send a one-byte DCS opcode to the panel
 * @m:       driver state
 * @dcs_cmd: DCS opcode (e.g. DCS_WRITE_MEMORY_START = 0x2c)
 *
 * Builds a single REGISTER_ACCESS link-list entry in m->cmd_ll, points
 * MDDI_PRI_PTR at it, and waits for the host to drain it.
 *
 * Per-frame this only ever carries DCS 0x2C: the panel's autonomous-
 * pixel mode means the actual pixel bytes follow as the MDP4 DMA
 * stream, not as the reg_data payload of this packet. We still emit
 * a 1-dword payload of zero because the host's register-access packet
 * format requires header_count + data_count > 0; the panel ignores
 * the data and just sees the opcode in register_address[15:8].
 *
 * DCS-completion design decision
 * ------------------------------
 * The DCS submit is short (a handful of bytes over a 200 MHz MDDI
 * link), so we wait on a dedicated &m->dcs_done completion that the
 * MDDI ISR signals from MDDI_INT_PRI_LINK_LIST_DONE. We deliberately
 * chose this over the simpler udelay-poll-of-MDDI_STAT path:
 *
 *   - The IRQ path was already required for TE (REV_DATA_AVAIL) so
 *     adding a second completion is one line; no extra latency cost.
 *   - It composes cleanly with the kickoff sequence (kickoff blocks
 *     on te_done then frame_done; the DCS that triggers the frame can
 *     thus also run interrupt-driven without busy-looping).
 *   - It avoids reusing te_done or frame_done, which would race the
 *     panel's TE pulse against the DCS drain.
 *
 * Return: 0 on success, -ETIMEDOUT if the host never reports DONE.
 */
int msm7x30_mddi_send_dcs(struct msm7x30_mddi *m, u8 dcs_cmd)
{
	struct mddi_llentry *ll;
	unsigned long left;

	if (!m || !m->cmd_ll)
		return -EINVAL;

	ll = m->cmd_ll;
	memset(ll, 0, sizeof(*ll));

	/*
	 * Packet shape mirrors mddi_host.c::mddi_cmd_write — the values
	 * here are validated on real hardware:
	 *
	 *   flags=1                : entry valid
	 *   header_count=14        : reg-access packet header bytes
	 *   data_count=4           : one dword of (sentinel) reg_data
	 *   data                   : DMA address of the reg_data field
	 *   length=14+4            : total payload size for the host
	 *   type=REGISTER_ACCESS   : MDDI packet type 146
	 *   read_write_info=WRITE|1: one dword of write data
	 *   register_address       : panel register, DCS opcode in [15:8]
	 *
	 * The register_address layout (dcs_cmd << 8) is how the panel
	 * client decodes MDDI register writes as DCS opcodes.
	 */
	ll->flags		= 1;
	ll->header_count	= 14;
	ll->data_count		= 4;
	ll->data		= m->cmd_ll_dma +
				  offsetof(struct mddi_llentry, reg_data);
	ll->next		= 0;
	ll->length		= 14 + 4;
	ll->type		= MDDI_TYPE_REGISTER_ACCESS;
	ll->client_id		= 0;
	ll->read_write_info	= MDDI_RW_WRITE | 1;
	ll->register_address	= (u32)dcs_cmd << 8;
	ll->reg_data		= 0;	/* sentinel — pixel stream is via MDP4 */
	wmb();

	reinit_completion(&m->dcs_done);

	mddi_wr(m, MDDI_PRI_PTR, m->cmd_ll_dma);

	left = wait_for_completion_timeout(&m->dcs_done,
		msecs_to_jiffies(MSM7X30_MDDI_DCS_TIMEOUT_MS));
	if (!left) {
		dev_err(m->dev,
			"DCS 0x%02x timed out (MDDI_STAT=0x%08x INT=0x%08x)\n",
			dcs_cmd, mddi_rd(m, MDDI_STAT), mddi_rd(m, MDDI_INT));
		return -ETIMEDOUT;
	}

	dev_dbg(m->dev, "DCS 0x%02x ok\n", dcs_cmd);
	return 0;
}

/**
 * msm7x30_mdp4_setup_full_frame() - program the MDP4 pipeline for one
 *                                   full-frame RGB565 update
 * @m:       driver state — width/height/stride must be set
 * @fb_phys: physical/bus address of the framebuffer
 *
 * Programs the entire MDP4 chain for a single full-frame update:
 *   RGB1 pipe -> OVLP0 (mixer 0, base stage) -> DMA_P -> MDDI.
 *
 * Source XY and output XY are always (0,0); src and out sizes both
 * equal the panel dimensions — no clipping, no per-rect setup. The
 * MDDI VDO packet descriptor (RGB565 + PRIM) is also seeded here so
 * MDP4 generates the packet itself when DMA_P writes out the MDDI
 * port; this is what the fbdev bring-up demonstrated as the working
 * sequence (mdp4_mddi.c::mdp4_overlay_update_lcd).
 *
 * Clocks are not touched (see hw_init for the rationale).
 */
void msm7x30_mdp4_setup_full_frame(struct msm7x30_mddi *m, dma_addr_t fb_phys)
{
	u32 w, h, stride;
	u32 lm;

	if (!m)
		return;

	w      = m->width;
	h      = m->height;
	stride = m->stride;

	/* --- MDDI VDO descriptor (one-shot but cheap to redo each setup) --
	 * Mirrors mdp4_mddi.c::mdp4_overlay_update_lcd. The "0" select picks
	 * the primary MDDI param window; 0x01 in DATA_XFR arms the writer. */
	mdp_wr(m, MDP4_MDDI_PARAM_WR_SEL, 0);
	mdp_wr(m, MDP4_MDDI_PARAM,
	       ((u32)MDDI_VDO_FMT_RGB565 << 16) | MDDI_VDO_ATTR_PRIM);
	mdp_wr(m, MDP4_MDDI_DATA_XFR, 0x01);

	/* --- RGB pipe 1 (the source) -------------------------------------
	 * src and out cover the full panel; XY origins are (0,0). */
	mdp_wr(m, MDP4_PIPE0_SRC_SIZE,           MDP4_REG_WH(w, h));
	mdp_wr(m, MDP4_PIPE0_SRC_XY,             MDP4_REG_XY(0, 0));
	mdp_wr(m, MDP4_PIPE0_OUT_SIZE,           MDP4_REG_WH(w, h));
	mdp_wr(m, MDP4_PIPE0_OUT_XY,             MDP4_REG_XY(0, 0));
	mdp_wr(m, MDP4_PIPE0_SRC_BASE,           (u32)fb_phys);
	mdp_wr(m, MDP4_PIPE0_SRC_YSTRIDE,        stride);
	mdp_wr(m, MDP4_PIPE0_SRC_FORMAT,         MDP4_PIPE_SRC_FORMAT_RGB565);
	/*
	 * UNPACK_PATTERN per-format: m->src_unpack_pattern is updated by
	 * msm7x30_mddi_pipe_update from fb->format->format. The default
	 * (BGR565 = MDP4_PIPE_UNPACK_RGB565 = 0x00010002) covers callers
	 * that don't go through DRM .update (e.g. the refresh worker
	 * before any commit).
	 */
	mdp_wr(m, MDP4_PIPE0_SRC_UNPACK_PATTERN,
	       m->src_unpack_pattern ? m->src_unpack_pattern
				     : MDP4_PIPE_UNPACK_RGB565);
	mdp_wr(m, MDP4_PIPE0_OP_MODE,            m->src_op_mode);

	/* --- Overlay processor 0 (mixer 0 feeding DMA_P) ----------------- */
	mdp_wr(m, MDP4_OVERLAYPROC0_CFG,
	       MDP4_OVERLAYPROC0_CFG_DIRECT_OUT);
	mdp_wr(m, MDP4_OVERLAYPROC0_SIZE,      MDP4_REG_WH(w, h));
	mdp_wr(m, MDP4_OVERLAYPROC0_BASE_ADDR, (u32)fb_phys);
	mdp_wr(m, MDP4_OVERLAYPROC0_STRIDE,    stride);

	/* Layer-mixer routing: place RGB1 at the base stage of mixer 0.
	 * Layout from mdp4_overlay.c: RGB1 occupies bits [11:8], stage 1
	 * == base. Read-modify-write so existing slots aren't disturbed. */
	lm  = mdp_rd(m, MDP4_LAYERMIXER_IN_CFG);
	lm &= ~(0xfu << 8);
	lm |=  ((u32)(MDP4_LAYERMIXER_STAGE_FG1) << 8);
	mdp_wr(m, MDP4_LAYERMIXER_IN_CFG, lm);

	/* --- DMA_P (primary output to MDDI) ------------------------------ */
	mdp_wr(m, MDP4_DMA_P_SIZE,         MDP4_REG_WH(w, h));
	mdp_wr(m, MDP4_DMA_P_IBUF_ADDR,    (u32)fb_phys);
	mdp_wr(m, MDP4_DMA_P_IBUF_Y_STRIDE, stride);
	mdp_wr(m, MDP4_DMA_P_OUT_XY,       MDP4_REG_XY(0, 0));
	mdp_wr(m, MDP4_DMA_P_CONFIG,       MDP4_DMA_CONFIG_RGB565);
}

/**
 * msm7x30_mdp4_kickoff_on_te() - block on TE, then kick one frame
 * @m: driver state
 *
 * One full atomic-flush cycle in the command-mode display loop:
 *
 *   1. Arm completions (reinit, so we only see future events).
 *   2. Wait for the panel's next TE pulse (reverse-link packet that
 *      surfaces as MDDI_INT_REV_DATA_AVAIL).
 *   3. Commit the overlay shadow registers via MDP4_OVERLAY_FLUSH.
 *   4. Trigger OVLP0 by writing 0 to MDP4_OVERLAY0_KICKOFF (matches
 *      the bring-up sequence in mdp4_mddi.c::mdp4_mddi_overlay_kickoff).
 *   5. Wait for the per-frame OVERLAY0_DONE IRQ.
 *
 * The caller is responsible for having sent DCS 0x2C just before this
 * routine so the panel is ready to absorb the next memory write.
 *
 * Return: 0 on success, -ETIMEDOUT on either the TE wait or the
 *         OVERLAY0_DONE wait. On TE timeout the caller can simply
 *         retry next frame.
 */

/*
 * Translate the DRM rotation property's quadrant into the MSM rotator
 * SUB_BLOCK_CFG bits. Both 90 and 270 use ROT_EN | ROT_90; the
 * difference is FLIP_LR | FLIP_UD on 270 so the rotated output is
 * mirrored to give CCW vs CW orientation.
 */
static u32 msm7x30_rotator_sub_cfg(unsigned int rotation)
{
	u32 cfg = MSM_ROTATOR_SUB_ROT_EN;

	switch (rotation & DRM_MODE_ROTATE_MASK) {
	case DRM_MODE_ROTATE_90:
		cfg |= MSM_ROTATOR_SUB_ROT_90;
		break;
	case DRM_MODE_ROTATE_270:
		cfg |= MSM_ROTATOR_SUB_ROT_90 |
		       MSM_ROTATOR_SUB_FLIP_LR | MSM_ROTATOR_SUB_FLIP_UD;
		break;
	default:
		/* caller should have filtered this out */
		break;
	}
	return cfg;
}

/**
 * msm7x30_rotator_run() - synchronously rotate @src_phys into the
 *                         driver's intermediate buffer
 * @m:        driver state with @rotator_base mapped and the
 *            intermediate buffer allocated
 * @src_phys: bus address of the source framebuffer (panel-rotated dims,
 *            i.e. panel_h x panel_w for 90/270)
 * @rotation: DRM rotation property value; only 90 / 270 are valid here
 *
 * Programs the rotator session registers on the first call and the
 * per-frame registers (src/dst addr, image size, sub-block config) on
 * every call, then writes 1 to MSM_ROTATOR_START and waits on the
 * rotator-done completion.
 *
 * Return: 0 on success, -ENODEV if the rotator isn't mapped,
 *         -ETIMEDOUT on no completion within 100 ms.
 */
int msm7x30_rotator_run(struct msm7x30_mddi *m, dma_addr_t src_phys,
			unsigned int rotation)
{
	unsigned int src_w, src_h;
	unsigned long left;

	if (!m->rotator_base)
		return -ENODEV;

	/* Source has the panel-rotated dimensions (height x width). */
	src_w = m->height;
	src_h = m->width;

	if (!m->rotator_first_session) {
		rot_wr(m, MSM_ROTATOR_SRC_FORMAT,
		       MSM_ROTATOR_SRC_FORMAT_RGB565);
		rot_wr(m, MSM_ROTATOR_SRC_UNPACK_PATTERN1,
		       MDP4_PIPE_UNPACK_RGB565);
		rot_wr(m, MSM_ROTATOR_OUT_PACK_PATTERN1,
		       MDP4_PIPE_UNPACK_RGB565);
		rot_wr(m, MSM_ROTATOR_SRC_YSTRIDE1, src_w * 2);
		rot_wr(m, MSM_ROTATOR_OUT_YSTRIDE1, m->stride);
		rot_wr(m, MSM_ROTATOR_INTR_ENABLE,
		       MSM_ROTATOR_INTR_DONE);
		m->rotator_first_session = true;
	}

	reinit_completion(&m->rotator_done);

	rot_wr(m, MSM_ROTATOR_SRCP0_ADDR, src_phys);
	rot_wr(m, MSM_ROTATOR_OUTP0_ADDR, m->rotator_intermediate_dma);
	rot_wr(m, MSM_ROTATOR_SRC_SIZE, src_w | (src_h << 16));
	rot_wr(m, MSM_ROTATOR_SRC_IMAGE_SIZE, src_w | (src_h << 16));
	rot_wr(m, MSM_ROTATOR_SRC_XY, 0);
	rot_wr(m, MSM_ROTATOR_SUB_BLOCK_CFG,
	       msm7x30_rotator_sub_cfg(rotation));

	rot_wr(m, MSM_ROTATOR_START, 1);

	left = wait_for_completion_timeout(&m->rotator_done,
					   msecs_to_jiffies(100));
	if (!left) {
		dev_err_ratelimited(m->dev,
				    "rotator timeout (status=0x%08x)\n",
				    rot_rd(m, MSM_ROTATOR_INTR_STATUS));
		return -ETIMEDOUT;
	}
	return 0;
}

int msm7x30_mdp4_kickoff_on_te(struct msm7x30_mddi *m)
{
	static bool first_kickoff;
	unsigned long left;

	if (!m)
		return -EINVAL;

	if (!first_kickoff) {
		first_kickoff = true;
		dev_info(m->dev,
			 "first kickoff: %ux%u stride=%u, waiting on TE\n",
			 m->width, m->height, m->stride);
	}

	reinit_completion(&m->te_done);
	reinit_completion(&m->frame_done);

	left = wait_for_completion_timeout(&m->te_done,
		msecs_to_jiffies(MSM7X30_MDDI_TE_TIMEOUT_MS));
	if (!left) {
		dev_warn_ratelimited(m->dev,
				     "TE wait timed out (MDDI INT=0x%08x STAT=0x%08x)\n",
				     mddi_rd(m, MDDI_INT),
				     mddi_rd(m, MDDI_STAT));
		return -ETIMEDOUT;
	}

	/* Commit shadow regs then kick — order matters: the MDP can ignore
	 * a later kick if the shadow flush hasn't been re-armed. */
	mdp_wr(m, MDP4_OVERLAY_FLUSH, MDP4_FLUSH_MIXER0 | MDP4_FLUSH_RGB1);
	mdp_wr(m, MDP4_OVERLAY0_KICKOFF, 0);

	left = wait_for_completion_timeout(&m->frame_done,
		msecs_to_jiffies(MSM7X30_MDDI_TE_TIMEOUT_MS));
	if (!left) {
		dev_err(m->dev,
			"OVERLAY0_DONE wait timed out (MDP4_INTR_STATUS=0x%08x)\n",
			mdp_rd(m, MDP4_INTR_STATUS));
		return -ETIMEDOUT;
	}

	dev_dbg(m->dev, "kickoff complete\n");
	return 0;
}

/*
 * Placeholder-style kickoff: matches the old drivers/video/fbdev/msm/
 * mdp4_mddi_overlay_kickoff() exactly. No TE wait, no DCS -- the MDDI
 * VDO packet descriptor seeded in setup_full_frame() makes MDP4 emit
 * the right packet type on its own, and the panel keeps its memory-write
 * cursor across frames (HBOOT initialised it). Sequence:
 *
 *   1. Clear stale OVERLAY0_DONE / DMA_P_DONE bits in INTR_STATUS.
 *   2. OVERLAY_FLUSH(MIXER0 | RGB1) so the shadow regs commit.
 *   3. OVERLAY0_KICKOFF = 0 (writing 0 is the kick on MDP4).
 *   4. Busy-poll INTR_STATUS up to 100 ms for the DONE bits.
 *   5. W1C the DONE bits so they don't accumulate.
 *
 * This is the path that demonstrably worked under the old placeholder
 * console; the TE-gated kickoff is kept around for steady-state DRM
 * use once the TE / reverse-link is reliably wired up.
 */
static int msm7x30_mdp4_kickoff_busypoll(struct msm7x30_mddi *m)
{
	const u32 done = MDP4_INTR_OVERLAY0_DONE | MDP4_INTR_DMA_P_DONE;
	int t;

	mdp_wr(m, MDP4_INTR_CLEAR, done);
	mdp_wr(m, MDP4_OVERLAY_FLUSH, MDP4_FLUSH_MIXER0 | MDP4_FLUSH_RGB1);
	mdp_wr(m, MDP4_OVERLAY0_KICKOFF, 0);

	for (t = 0; t < 5000; t++) {
		if (mdp_rd(m, MDP4_INTR_STATUS) & done)
			break;
		udelay(20);
	}
	mdp_wr(m, MDP4_INTR_CLEAR, done);
	if (t >= 5000) {
		dev_warn_ratelimited(m->dev,
				     "MDP4 kickoff busy-poll timeout (status=0x%08x)\n",
				     mdp_rd(m, MDP4_INTR_STATUS));
		return -ETIMEDOUT;
	}
	return 0;
}

/*
 * push_frame implementations. Both consume the DRM GEM source address
 * from @m (m->drm_fb_dma, updated by msm7x30_mddi_pipe_update on each
 * atomic commit), share setup_full_frame(), and differ only in the
 * kickoff style.
 */
static dma_addr_t msm7x30_mddi_active_source(struct msm7x30_mddi *m)
{
	return m->drm_fb_dma;
}

/*
 * Test whether the current rotation requires the rotator pre-pass.
 * Marked __always_inline + likely(false) -- 0/180/reflects are the
 * common case and skip the rotator entirely.
 */
static __always_inline bool msm7x30_needs_rotator(unsigned int rotation)
{
	unsigned int quad = rotation & DRM_MODE_ROTATE_MASK;

	return quad == DRM_MODE_ROTATE_90 || quad == DRM_MODE_ROTATE_270;
}

static int msm7x30_mddi_push_frame_placeholder(struct msm7x30_mddi *m)
{
	dma_addr_t fb_phys = msm7x30_mddi_active_source(m);
	int ret;

	if (!fb_phys)
		return -EINVAL;

	if (unlikely(msm7x30_needs_rotator(m->rotation))) {
		ret = msm7x30_rotator_run(m, fb_phys, m->rotation);
		if (ret)
			return ret;
		fb_phys = m->rotator_intermediate_dma;
	}

	msm7x30_mdp4_setup_full_frame(m, fb_phys);
	return msm7x30_mdp4_kickoff_busypoll(m);
}

static int msm7x30_mddi_push_frame_te_gated(struct msm7x30_mddi *m)
{
	dma_addr_t fb_phys = msm7x30_mddi_active_source(m);
	int ret;

	if (!fb_phys)
		return -EINVAL;

	if (unlikely(msm7x30_needs_rotator(m->rotation))) {
		ret = msm7x30_rotator_run(m, fb_phys, m->rotation);
		if (ret)
			return ret;
		fb_phys = m->rotator_intermediate_dma;
	}

	ret = msm7x30_mddi_send_dcs(m, DCS_WRITE_MEMORY_START);
	if (ret)
		return ret;
	msm7x30_mdp4_setup_full_frame(m, fb_phys);
	return msm7x30_mdp4_kickoff_on_te(m);
}

const struct msm7x30_mddi_ops msm7x30_mddi_ops_placeholder = {
	.push_frame = msm7x30_mddi_push_frame_placeholder,
};

const struct msm7x30_mddi_ops msm7x30_mddi_ops_te_gated = {
	.push_frame = msm7x30_mddi_push_frame_te_gated,
};

/**
 * msm7x30_mddi_push_frame() - push one full RGB565 frame to the panel
 * @m: driver state previously passed to msm7x30_mddi_hw_init()
 *
 * Single canonical sequence for getting one frame onto the panel. The
 * source framebuffer comes from m->drm_fb_dma -- updated by the DRM
 * simple_display_pipe .update path (msm7x30_mddi_drv.c) on each
 * atomic commit.
 *
 * Steps:
 *   1. DCS_WRITE_MEMORY_START -- panel won't accept incoming pixels
 *      otherwise; it discards the DMA burst silently.
 *   2. msm7x30_mdp4_setup_full_frame -- (re)program the MDP4 source
 *      address + dimensions.
 *   3. msm7x30_mdp4_kickoff_on_te -- block on TE, then DMA_P kick;
 *      blocks for up to MSM7X30_MDDI_TE_TIMEOUT_MS each on TE and on
 *      OVERLAY0_DONE.
 *
 * Returns 0 on success, -EINVAL when m->drm_fb_dma is not populated
 * yet (no commit has run), or a negative errno from the underlying
 * DCS send / TE / OVERLAY0_DONE waits.
 */
int msm7x30_mddi_push_frame(struct msm7x30_mddi *m)
{
	ktime_t t0;
	s64 us;
	int ret;

	if (!m || !m->ops || !m->ops->push_frame)
		return -EINVAL;

	t0 = ktime_get();
	ret = m->ops->push_frame(m);
	us = ktime_us_delta(ktime_get(), t0);

	/* Mark the wall time of any push regardless of result -- the
	 * refresh worker treats -EINVAL "no fb yet" the same as success
	 * for cadence-skip purposes; it just means we attempted recently. */
	m->last_push_jiffies = jiffies;

	/* dev_dbg so push cadence doesn't drown the console; enable via
	 * `echo 'file msm7x30_mddi_hw.c +p' > /sys/kernel/debug/dynamic_debug/control`
	 * or kernel cmdline `dyndbg='file msm7x30_mddi_hw.c +p'` when
	 * characterising push latency. */
	dev_dbg(m->dev, "push_frame: ret=%d took=%lld us fb_phys=0x%pad\n",
		ret, us, &m->drm_fb_dma);
	return ret;
}
