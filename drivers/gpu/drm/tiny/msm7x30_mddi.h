/* SPDX-License-Identifier: GPL-2.0 */
/*
 * msm7x30_mddi.h — driver-private state for the MSM7x30 MDDI command-mode
 * DRM driver (drm/tiny/msm7x30-mddi).
 *
 * This header is the in-driver counterpart to msm7x30_mddi_hw.h. The
 * hw_h file is pure hardware (register offsets, bit names); this file
 * holds the software-side runtime state and the prototypes of the
 * low-level routines exported by msm7x30_mddi_hw.c to the rest of the
 * driver (modesetting, panel ops added in phase 3+).
 *
 * mddi_llentry note
 * -----------------
 * The hardware link-list-entry shape (struct mddi_llentry, 32 bytes,
 * packed) is locally redefined here rather than cross-included from
 * drivers/video/fbdev/msm/mddi_host.h. The two options were:
 *
 *   (a) #include the fbdev bring-up header for the struct only.
 *   (b) Redefine the struct here and treat the fbdev header as
 *       documentation only.
 *
 * We picked (b). The fbdev header isn't a pure layout declaration —
 * it also defines a parallel set of register-offset and bit-name
 * macros (MDDI_CMD, MDDI_STAT_LINK_ACTIVE, MDDI_INT_PRI_LINK_LIST_DONE,
 * etc.) with the SAME spellings as msm7x30_mddi_hw.h but different
 * representations (raw hex vs BIT()). Including it here triggers a
 * cascade of "macro redefined" warnings and locks us into the fbdev
 * definitions. The struct layout is hardware-fixed; redefining it
 * here cleanly is a single 32-byte declaration and we get to keep
 * msm7x30_mddi_hw.h as the single source of truth for the bit names.
 *
 * Copyright (C) 2025 Timothy Meade <zt.tmzt@gmail.com>
 */
#ifndef _MSM7X30_MDDI_H_
#define _MSM7X30_MDDI_H_

#include <linux/atomic.h>
#include <linux/workqueue.h>

#include <linux/completion.h>
#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/kconfig.h>
#include <linux/types.h>

#if IS_ENABLED(CONFIG_DRM_MSM7X30_MDDI)
#include <drm/drm_connector.h>
#include <drm/drm_device.h>
#include <drm/drm_simple_kms_helper.h>
#endif

struct clk_bulk_data;
struct regulator_bulk_data;

/**
 * struct mddi_llentry - MDDI host DMA link-list entry + register-access
 *                       packet payload
 *
 * The host reads one of these from memory when MDDI_PRI_PTR is written
 * with its bus address. Layout is fixed by hardware (downstream
 * mddi_hw.h "struct mddi_llentry" / "struct mddi_register_access"
 * concatenation) — keep packed and in this exact field order.
 *
 * @flags: entry valid flag (1 = valid)
 * @header_count: packet header bytes (14 for register-access)
 * @data_count: payload byte count
 * @data: bus address of the payload buffer
 * @next: bus address of the next entry, 0 = end of list
 * @reserved: pad to align the packet header
 * @length: header_count + data_count
 * @type: MDDI packet type (146 = register-access)
 * @client_id: target client (panel) id, 0 = broadcast
 * @read_write_info: high bits = R/W, low bits = data dwords
 * @register_address: target register; for DCS commands, opcode << 8
 * @crc16: packet header CRC (host computes)
 * @reg_data: inline one-dword payload for short writes
 * @crc_data: payload CRC (host computes)
 */
struct mddi_llentry {
	u16	flags;
	u16	header_count;
	u16	data_count;
	u32	data;
	u32	next;
	u16	reserved;
	u16	length;
	u16	type;
	u16	client_id;
	u16	read_write_info;
	u32	register_address;
	u16	crc16;
	u32	reg_data;
	u16	crc_data;
} __packed;

/**
 * struct msm7x30_mddi - driver-private runtime state
 * @drm:        embedded DRM device. container_of() the drm pointer to recover
 *              the driver state; matches the mipi_dbi.c / repaper.c idiom.
 * @pipe:       embedded drm_simple_display_pipe (one plane + one crtc +
 *              one encoder; the panel is the sole consumer).
 * @connector:  embedded panel connector. Always reports a single fixed mode
 *              (the panel's native @width x @height); detect() always
 *              returns connector_status_connected since the panel is
 *              soldered.
 * @clks:       devm-managed bulk-clock array sourced from the DT node
 *              (MDP_CLK + AHB + AXI, plus MDDI PMDH_CLK + AHB when the
 *              MDDI window is reachable from the same node).
 * @n_clks:     number of entries in @clks.
 * @regs:       devm-managed bulk-regulator array. Pre-bring-up the panel
 *              has no declared regulators; the array exists so future DT
 *              additions wire in without touching the .c file.
 * @n_regs:     number of entries in @regs.
 * @dev:        backing platform device for dev_*() and DMA ops
 * @mddi_base:  ioremapped MDDI host register window (phys 0xAD600000)
 * @mdp_base:   ioremapped MDP4 register window      (phys 0xA3F00000)
 * @mddi_irq:   VIC line 44 (INT_PMDH), MDDI host interrupt
 * @mdp_irq:    VIC line 80 (INT_MDP),  MDP4 interrupt
 * @te_done:    signalled by the MDDI ISR on MDDI_INT_REV_DATA_AVAIL.
 *              The TE (Tearing-Effect) pulse arrives as a reverse-link
 *              packet from the panel; the kickoff path blocks on this
 *              completion before triggering OVLP0.
 * @dcs_done:   signalled by the MDDI ISR on MDDI_INT_PRI_LINK_LIST_DONE.
 *              See the DCS-completion design note in msm7x30_mddi_hw.c
 *              for why this is a separate completion (not te_done).
 * @frame_done: signalled by the MDP4 ISR on MDP4_INTR_OVERLAY0_DONE.
 *              The kickoff blocks on this after triggering OVLP0 so the
 *              caller can sequence the next frame without races.
 * @cmd_ll:     coherent DMA buffer holding one struct mddi_llentry,
 *              reused for every DCS submit (the only DCS we send per
 *              frame is 0x2C, so a single entry is sufficient).
 * @cmd_ll_dma: bus address of @cmd_ll, written to MDDI_PRI_PTR.
 * @width:      panel width  in pixels (e.g. 480).
 * @height:     panel height in pixels (e.g. 800).
 * @stride:     framebuffer stride in bytes (e.g. width * 2 for RGB565).
 */
struct msm7x30_mddi;

/*
 * Internal driver ops shared by the kmsg and DRM "mini-drivers".
 * push_frame() is the single canonical way to get one full RGB565 frame
 * to the panel; the source address is selected from the dev (kmsg buffer
 * vs DRM GEM buffer) based on the soft-handover gate. We keep this as
 * an ops vtable so the implementation can be swapped between the
 * placeholder-style busy-poll kickoff (works during early boot before
 * TE is reliably reaching us) and a TE-gated path (preferred steady
 * state once the panel's reverse channel has been observed) without
 * touching either caller.
 */
struct msm7x30_mddi_ops {
	int (*push_frame)(struct msm7x30_mddi *m);
};

extern const struct msm7x30_mddi_ops msm7x30_mddi_ops_placeholder;
extern const struct msm7x30_mddi_ops msm7x30_mddi_ops_te_gated;

struct msm7x30_mddi {
#if IS_ENABLED(CONFIG_DRM_MSM7X30_MDDI)
	struct drm_device		drm;
	struct drm_simple_display_pipe	pipe;
	struct drm_connector		connector;
#endif

	/* See struct msm7x30_mddi_ops; selected at probe-time. */
	const struct msm7x30_mddi_ops	*ops;

	struct clk_bulk_data		*clks;
	int				n_clks;
	struct regulator_bulk_data	*regs;
	int				n_regs;

	struct device		*dev;
	void __iomem		*mddi_base;
	void __iomem		*mdp_base;
	int			mddi_irq;
	int			mdp_irq;
	struct completion	te_done;
	struct completion	dcs_done;
	struct completion	frame_done;
	struct mddi_llentry	*cmd_ll;
	dma_addr_t		cmd_ll_dma;
	u32			width;
	u32			height;
	u32			stride;

	/*
	 * MDP4 RGB-pipe UNPACK_PATTERN register value for the currently
	 * committed source framebuffer. Defaults to the BGR565 value at
	 * driver-state alloc; updated per atomic commit in pipe_update
	 * from fb->format->format (RGB565 vs BGR565) before push_frame.
	 * Owned by the DRM .update callback; setup_full_frame reads it.
	 */
	u32			src_unpack_pattern;

	/*
	 * MDP4 RGB-pipe OP_MODE register value. Currently carries the
	 * FLIP_LR / FLIP_UD bits derived from the plane's DRM rotation
	 * property in pipe_update; 90/270 rotation goes through the
	 * separate rotator block (see msm7x30_mdp4_setup_rotator).
	 */
	u32			src_op_mode;

	/*
	 * Cached plane rotation from the most recent pipe_update.
	 * push_frame uses this to decide whether the rotator pre-pass
	 * is needed (90/270 require it; 0/180/reflects don't).
	 */
	unsigned int		rotation;

	/*
	 * MSM Rotator block (phys 0xA3E00000). Mapped optionally: when
	 * the DT node doesn't provide the second reg/interrupt entry,
	 * @rotator_base stays NULL and 90/270 rotation is rejected in
	 * atomic_check.
	 *
	 * @rotator_intermediate is a once-allocated coherent DMA buffer
	 * the rotator writes for 90/270 rotation; the RGB pipe then
	 * reads from it. Sized for the panel (panel_h x panel_w x bpp
	 * = swapped dims).
	 *
	 * @rotator_done is signalled by the rotator ISR on
	 * MSM_ROTATOR_INTR_DONE. push_frame() waits on it before
	 * issuing the regular MDP4 kickoff.
	 *
	 * @rotator_first_session is set the first time a 90/270 commit
	 * runs, so setup_rotator() can program the one-shot session
	 * registers (format, unpack pattern, stride) just once.
	 */
	void __iomem		*rotator_base;
	int			rotator_irq;
	void			*rotator_intermediate;
	dma_addr_t		rotator_intermediate_dma;
	size_t			rotator_intermediate_size;
	struct completion	rotator_done;
	bool			rotator_first_session;

	/*
	 * Coalescing/debounce work for atomic-commit-driven panel pushes.
	 * Each pipe_update updates m->drm_fb_dma (+ unpack pattern), then
	 * mod_delayed_work()s this delayed item, which cancels any pending
	 * fire and rearms for commit_debounce_ms. Bursts of fbcon writes
	 * (or repeated drm-test SETCRTC calls) coalesce into a single
	 * push_frame() at the end of the burst.
	 */
	struct delayed_work	commit_work;
	unsigned int		commit_debounce_ms;

	/*
	 * Optional pre-DRM kmsg console framebuffer. Allocated by
	 * msm7x30_mddi_kmsg_init() and used by msm_fb_flush_panel() to
	 * render the kmsg tail to the panel during boot. Persists for
	 * the lifetime of the driver; the takeover flag below selects
	 * whether MDP4 actually scans from this buffer or from a DRM
	 * GEM-DMA framebuffer.
	 */
	/*
	 * Address of the simplefb / earlycon-fb framebuffer (HBOOT-
	 * allocated, declared via chosen { stdout-path = &fb0; }).
	 * earlycon-fb and (later) simpledrm fbdev fill it; our refresh
	 * worker just kicks MDP4 to push it to the panel.
	 */
	dma_addr_t		simplefb_dma;

	/*
	 * Periodic MDP4 push worker. Self-reschedules every
	 * refresh_interval_ms; each tick calls msm7x30_mddi_push_frame()
	 * which uses ops->push_frame to do DCS + setup + kickoff via the
	 * source selected by the takeover gate (simplefb or DRM GEM).
	 */
	struct delayed_work	refresh_work;
	unsigned int		refresh_interval_ms;

	/*
	 * Current DRM source framebuffer (bus address). Updated by
	 * msm7x30_mddi_pipe_update() from drm_fb_dma_get_gem_addr() on
	 * each atomic commit. Read by msm7x30_mddi_push_frame().
	 */
	dma_addr_t		drm_fb_dma;

	/*
	 * jiffies-stamp of the most recent successful push_frame, set inside
	 * msm7x30_mddi_push_frame(). The periodic refresh worker uses this
	 * to skip a tick when a cadence-driven (DRM atomic commit) push
	 * happened recently -- the worker only fires as a backup, not
	 * unconditionally in parallel with active commits.
	 */
	unsigned long		last_push_jiffies;
};

int  msm7x30_mddi_refresh_start(struct msm7x30_mddi *m);
void msm7x30_mddi_refresh_stop(struct msm7x30_mddi *m);

#if IS_ENABLED(CONFIG_DRM_MSM7X30_MDDI)
static inline struct msm7x30_mddi *drm_to_msm7x30_mddi(struct drm_device *drm)
{
	return container_of(drm, struct msm7x30_mddi, drm);
}

static inline struct msm7x30_mddi *
pipe_to_msm7x30_mddi(struct drm_simple_display_pipe *pipe)
{
	return container_of(pipe, struct msm7x30_mddi, pipe);
}
#endif /* CONFIG_DRM_MSM7X30_MDDI */

/* Low-level routines exported by msm7x30_mddi_hw.c. */
int  msm7x30_mddi_hw_init(struct msm7x30_mddi *m);
void msm7x30_mddi_hw_fini(struct msm7x30_mddi *m);
int  msm7x30_mddi_send_dcs(struct msm7x30_mddi *m, u8 dcs_cmd);
void msm7x30_mdp4_setup_full_frame(struct msm7x30_mddi *m, dma_addr_t fb_phys);
int  msm7x30_mdp4_kickoff_on_te(struct msm7x30_mddi *m);

/* MSM Rotator helpers (only callable when m->rotator_base is non-NULL). */
int  msm7x30_rotator_run(struct msm7x30_mddi *m, dma_addr_t src_phys,
			 unsigned int rotation);
irqreturn_t msm7x30_rotator_irq(int irq, void *dev_id);

/*
 * Canonical "push one frame" helper. Uses m->drm_fb_dma (updated by
 * msm7x30_mddi_pipe_update on each atomic commit) as the source, then
 * runs DCS_WRITE_MEMORY_START + setup_full_frame + kickoff_on_te.
 */
int  msm7x30_mddi_push_frame(struct msm7x30_mddi *m);

#endif /* _MSM7X30_MDDI_H_ */
