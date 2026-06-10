/* SPDX-License-Identifier: GPL-2.0 */
/*
 * msm7x30_mddi_hw.h — hardware-abstraction header for the MSM7x30 MDDI
 * command-mode DRM driver (drm/tiny/msm7x30-mddi).
 *
 * The target hardware is the MSM7x30 SoC's MDDI host (base 0xAD600000)
 * driving a command-mode panel through the MDP4 overlay engine (base
 * 0xA3F00000). The display path used by this driver is:
 *
 *   framebuffer -> MDP4 RGB pipe 1 -> OVLP0 mixer -> DMA_P -> MDDI
 *
 * Updates always cover the full frame; the panel client does not stage
 * per-frame column/page address windows, so only DCS WRITE_MEMORY_START
 * (0x2C) is defined here.
 *
 * This file is hardware-only: register offsets, bit fields and a handful
 * of helper constants. It deliberately contains no struct declarations
 * and no function prototypes -- those belong in the driver headers.
 *
 * Register offsets and bit layouts derived from the downstream MSM7x30
 * kernel (drivers/video/msm/mddi_hw.h, mdp_hw.h, mdp4_overlay.c,
 * mddi_client_novb9f6_5560.c) and cross-checked against the prior
 * bring-up headers drivers/video/fbdev/msm/{mddi_host.h,mdp4_hw.h}.
 * Where the bring-up tree's offsets differ from downstream, the
 * bring-up values are authoritative (they were validated on real HW).
 *
 * Copyright (C) 2025 Timothy Meade <zt.tmzt@gmail.com>
 */
#ifndef _MSM7X30_MDDI_HW_H_
#define _MSM7X30_MDDI_HW_H_

#include <linux/bits.h>

/* ===================================================================
 * MDDI host registers — physical base 0xAD600000
 * =================================================================== */

#define MDDI_CMD			0x0000	/* link state command */
#define MDDI_VERSION			0x0004	/* host core version */
#define MDDI_PRI_PTR			0x0008	/* primary link-list DMA ptr */
#define MDDI_SEC_PTR			0x000c	/* secondary link-list DMA ptr */
#define MDDI_BPS			0x0010	/* bytes-per-subframe */
#define MDDI_SPM			0x0014	/* subframes-per-media */
#define MDDI_INT			0x0018	/* interrupt status (W1C) */
#define MDDI_INT_EN			0x001c	/* interrupt enable mirror
						 * (downstream "MDDI_INTEN") */
#define MDDI_REV_PTR			0x0020	/* reverse-link buffer DMA ptr */
#define MDDI_REV_SIZE			0x0024	/* reverse-link buffer size */
#define MDDI_STAT			0x0028	/* link/HW status */
#define MDDI_REV_RATE_DIV		0x002c
#define MDDI_REV_CRC_ERR		0x0030
#define MDDI_TA1_LEN			0x0034
#define MDDI_TA2_LEN			0x0038
#define MDDI_TEST_BUS			0x003c
#define MDDI_TEST			0x0040
#define MDDI_REV_PKT_CNT		0x0044	/* received reverse packets */
#define MDDI_DRIVE_HI			0x0048
#define MDDI_DRIVE_LO			0x004c
#define MDDI_DISP_WAKE			0x0050
#define MDDI_REV_ENCAP_SZ		0x0054
#define MDDI_RTD_VAL			0x0058
#define MDDI_PAD_CTL			0x0068
#define MDDI_DRIVER_START_CNT		0x006c
#define MDDI_NEXT_PRI_PTR		0x0070
#define MDDI_NEXT_SEC_PTR		0x0074
#define MDDI_MISR_CTL			0x0078
#define MDDI_MISR_DATA			0x007c
#define MDDI_SF_CNT			0x0080
#define MDDI_MF_CNT			0x0084
#define MDDI_CURR_REV_PTR		0x0088
#define MDDI_CORE_VER			0x008c
#define MDDI_SF_LEN_CTL_REG		0x0094
#define MDDI_PAD_IO_CTL			0x00a0
#define MDDI_PAD_CAL			0x00a4

/* MDDI_CMD — link state commands. Writing the high byte selects the
 * state; the low byte is an attribute. HIBERNATE|0 explicitly *disables*
 * the auto-hibernate timer (sub-mode 0 = "do not auto hibernate"), which
 * is what we want in command-mode where the link must stay up between
 * panel updates. HIBERNATE|1 would re-enable auto-hibernate. */
#define MDDI_CMD_POWERDOWN		0x0100
#define MDDI_CMD_POWERUP		0x0200
#define MDDI_CMD_HIBERNATE		0x0300	/* | 0 disables auto-hibernate */
#define MDDI_CMD_RESET			0x0400
#define MDDI_CMD_DISP_LISTEN		0x0500
#define MDDI_CMD_DISP_IGNORE		0x0501
#define MDDI_CMD_SEND_REV_ENCAP		0x0600
#define MDDI_CMD_GET_CLIENT_CAP		0x0601
#define MDDI_CMD_GET_CLIENT_STATUS	0x0602
#define MDDI_CMD_SEND_RTD		0x0700
#define MDDI_CMD_LINK_ACTIVE		0x0900	/* request active link */
#define MDDI_CMD_PERIODIC_REV_ENCAP	0x0a00
#define MDDI_CMD_FORCE_NEW_REV_PTR	0x0c00
#define MDDI_CMD_SKEW_CALIBRATION	0x0d00

/* MDDI_STAT — read-only link state. */
#define MDDI_STAT_LINK_ACTIVE		BIT(0)
#define MDDI_STAT_NEW_REV_PTR		BIT(1)
#define MDDI_STAT_NEW_PRI_PTR		BIT(2)
#define MDDI_STAT_NEW_SEC_PTR		BIT(3)
#define MDDI_STAT_IN_HIBERNATION	BIT(4)
#define MDDI_STAT_PRI_LINK_LIST_DONE	BIT(5)
#define MDDI_STAT_SEC_LINK_LIST_DONE	BIT(6)
#define MDDI_STAT_PENDING_TIMING_PKT	BIT(7)
#define MDDI_STAT_PENDING_REV_ENCAP	BIT(8)
#define MDDI_STAT_PENDING_POWERDOWN	BIT(9)
#define MDDI_STAT_RTD_MEAS_FAIL		BIT(11)
#define MDDI_STAT_CLIENT_WAKEUP_REQ	BIT(12)

/*
 * Tearing-Effect (vsync) delivery on this panel:
 *
 *   The b9f6_5560 (Novatek) panel client signals TE by sending a
 *   reverse-link CLIENT_STATUS packet back to the host. The MDDI host
 *   surfaces a received reverse packet by raising
 *   MDDI_INT_REV_DATA_AVAIL (and, when more than one packet is queued,
 *   MDDI_INT_REV_PKTS_AVAIL) in MDDI_INT. The driver gates kickoff on
 *   that bit: each frame waits for REV_DATA_AVAIL, inspects the packet's
 *   client_id, and on match treats it as the TE pulse before issuing the
 *   MDP4 OVLP0 kickoff.
 *
 *   Downstream (mddi_client_novb9f6_5560.c) actually wired TE through a
 *   side-band GPIO IRQ (GPIO 30 on MSM7x30) instead of using the MDDI
 *   reverse link. We do *not* mirror that here: the reverse-link path is
 *   the device-class-correct route, the GPIO was a downstream shortcut,
 *   and we want to keep the panel binding portable. The bits below are
 *   what the IRQ handler will look at.
 *
 * MDDI_INT — full 20-bit interrupt status register. W1C: write a 1 to
 * a bit to clear it. MDDI_INT_EN (0x1c) is the matching enable mask.
 */
#define MDDI_INT_PRI_PTR_READ		BIT(0)
#define MDDI_INT_SEC_PTR_READ		BIT(1)
#define MDDI_INT_REV_DATA_AVAIL		BIT(2)	/* TE / panel response packet */
#define MDDI_INT_DISP_REQ		BIT(3)
#define MDDI_INT_PRI_UNDERFLOW		BIT(4)
#define MDDI_INT_SEC_UNDERFLOW		BIT(5)
#define MDDI_INT_REV_OVERFLOW		BIT(6)
#define MDDI_INT_CRC_ERROR		BIT(7)
#define MDDI_INT_MDDI_IN		BIT(8)
#define MDDI_INT_PRI_OVERWRITE		BIT(9)
#define MDDI_INT_SEC_OVERWRITE		BIT(10)
#define MDDI_INT_REV_OVERWRITE		BIT(11)
#define MDDI_INT_DMA_FAILURE		BIT(12)
#define MDDI_INT_LINK_ACTIVE		BIT(13)
#define MDDI_INT_IN_HIBERNATION		BIT(14)
#define MDDI_INT_PRI_LINK_LIST_DONE	BIT(15)	/* primary list completed */
#define MDDI_INT_SEC_LINK_LIST_DONE	BIT(16)
#define MDDI_INT_NO_CMD_PKTS_PEND	BIT(17)
#define MDDI_INT_RTD_FAILURE		BIT(18)
#define MDDI_INT_REV_PKT_RECEIVED	BIT(19)
#define MDDI_INT_REV_PKTS_AVAIL		BIT(20)

/* Composite "always clear if seen" mask for the ISR. */
#define MDDI_INT_NEED_CLEAR		(MDDI_INT_REV_DATA_AVAIL | \
					 MDDI_INT_PRI_UNDERFLOW  | \
					 MDDI_INT_SEC_UNDERFLOW  | \
					 MDDI_INT_REV_OVERFLOW   | \
					 MDDI_INT_CRC_ERROR      | \
					 MDDI_INT_REV_PKT_RECEIVED)

/* MDDI reverse-link tunables — MSM7x30 variants. */
#define MDDI_HOST_BYTES_PER_SUBFRAME	0x3c00
#define MDDI_HOST_TA2_LEN		0x001a
#define MDDI_HOST_REV_RATE_DIV		0x0010
#define MDDI_MAX_REV_PKT_SIZE		0x60
#define MDDI_REV_BUFFER_SIZE		(MDDI_MAX_REV_PKT_SIZE * 4)

/* MDDI packet types (LSB of the type word in a packet header). */
#define MDDI_TYPE_VIDEO_STREAM		16
#define MDDI_TYPE_CLIENT_CAPS		66
#define MDDI_TYPE_CLIENT_STATUS		70
#define MDDI_TYPE_REGISTER_ACCESS	146

/* register-access read_write_info high bits */
#define MDDI_RW_WRITE			(0 << 14)
#define MDDI_RW_READ			(2 << 14)
#define MDDI_RW_READ_RESP		(3 << 14)

/* VIDEO_STREAM descriptor + attribute words for an RGB565 primary frame. */
#define MDDI_VDO_FMT_RGB565		0x5565
#define MDDI_VDO_ATTR_PRIM		0x00c3

/* ===================================================================
 * MDP4 registers — physical base 0xA3F00000
 *
 * Offsets here mirror the values in drivers/video/fbdev/msm/mdp4_hw.h,
 * which were validated during the fbdev bring-up. Where downstream
 * (drivers/video/msm/mdp_hw.h) used a different mnemonic for the same
 * register, both are noted in the comment.
 * =================================================================== */

#define MDP4_VERSION			0x00000
#define MDP4_OVERLAY0_KICKOFF		0x00004	/* OVLP0 commit/kick trigger */
#define MDP4_OVERLAY1_KICKOFF		0x00008
#define MDP4_DMA_P_KICKOFF		0x0000c	/* downstream MDP_DMA_P_START */
#define MDP4_DMA_S_KICKOFF		0x00010
#define MDP4_DMA_E_KICKOFF		0x00014
#define MDP4_DISP_STATUS		0x00018
#define MDP4_DISP_INTF_SEL		0x00038
#define MDP4_INTR_ENABLE		0x00050
#define MDP4_INTR_STATUS		0x00054
#define MDP4_INTR_CLEAR			0x00058	/* W1C */
#define MDP4_EBI2_LCD0			0x00060
#define MDP4_EBI2_LCD1			0x00064
#define MDP4_PORTMAP_MODE		0x00070
#define MDP4_RD_REQ			0x0004c	/* max read pending cmd */

/* MDDI parameter window — used to push the video-stream packet
 * descriptor to MDDI when MDP4 generates the packet itself. */
#define MDP4_MDDI_PARAM_WR_SEL		0x00090
#define MDP4_MDDI_PARAM			0x00094
#define MDP4_MDDI_DATA_XFR		0x00098

/* MDP4_INTR_{ENABLE,STATUS,CLEAR} bits we care about for command mode. */
#define MDP4_INTR_OVERLAY0_DONE		BIT(0)
#define MDP4_INTR_DMA_P_DONE		BIT(4)

/* MDP4_DISP_INTF_SEL — value selecting MDDI as the primary interface.
 * Downstream hard-codes 0xa (primary MDDI + external MDDI) on MSM7x30. */
#define MDP4_DISP_INTF_MDDI_PRIMARY	0x0000000a

/* MDP4_PORTMAP_MODE — EBI2 port mapping used by MSM7x30. */
#define MDP4_PORTMAP_MODE_EBI2		0x00000003

/* MDP4_RD_REQ — 3 outstanding read requests (recommended when MDP clock
 * is slower than the AXI clock, which is the MSM7x30 case). */
#define MDP4_RD_REQ_3PENDING		0x02222

/* Overlay flush — W1S commit window for shadow registers. Each bit
 * flushes one block; mixer0 + RGB1 are what the command-mode path uses. */
#define MDP4_OVERLAY_FLUSH		0x18000
#define MDP4_FLUSH_MIXER0		BIT(0)
#define MDP4_FLUSH_RGB1			BIT(4)

/* ---- Overlay processor 0 (mixer feeding DMA_P) -------------------- */
#define MDP4_OVERLAYPROC0_BASE		0x10000
#define MDP4_OVERLAYPROC0_CFG		(MDP4_OVERLAYPROC0_BASE + 0x004)
#define MDP4_OVERLAYPROC0_SIZE		(MDP4_OVERLAYPROC0_BASE + 0x008)
#define MDP4_OVERLAYPROC0_BASE_ADDR	(MDP4_OVERLAYPROC0_BASE + 0x00c)
#define MDP4_OVERLAYPROC0_STRIDE	(MDP4_OVERLAYPROC0_BASE + 0x010)
#define MDP4_OVERLAYPROC0_OPMODE	(MDP4_OVERLAYPROC0_BASE + 0x014)
#define MDP4_LAYERMIXER_IN_CFG		0x10100

/* OVLP0_CFG bit: drive overlay output straight to DMA_P (no BLT FIFO). */
#define MDP4_OVERLAYPROC0_CFG_DIRECT_OUT	BIT(0)

/* ---- DMA_P (primary display DMA, feeds MDDI) ---------------------- */
#define MDP4_DMA_P_CONFIG		0x90000
#define MDP4_DMA_P_SIZE			0x90004
#define MDP4_DMA_P_IBUF_ADDR		0x90008
#define MDP4_DMA_P_IBUF_Y_STRIDE	0x9000c
#define MDP4_DMA_P_OUT_XY		0x90010
#define MDP4_DMA_P_OP_MODE		0x90070

/* DMA_P_CONFIG bit fields (per mainline mdp4.xml):
 *   bits  0-1 G_BPC, bits  2-3 B_BPC, bits  4-5 R_BPC
 *   (mdp_bpc enum: 1=5bit, 2=6bit, 3=8bit)
 *   bit  24    DITHER_EN
 * RGB565 panel => G=6, B=5, R=5 + dither.
 * Note: the *very first* bring-up value here had only DITHER_EN set with
 * all BPC fields = 0, which silently fed zero bits per component and
 * pushed no pixels. That bug is fixed in mdp4_hw.h; keep the named
 * symbols in sync. */
#define MDP4_DMA_CONFIG_G_BPC_6BITS	(2 << 0)
#define MDP4_DMA_CONFIG_B_BPC_5BITS	(1 << 2)
#define MDP4_DMA_CONFIG_R_BPC_5BITS	(1 << 4)
#define MDP4_DMA_CONFIG_DITHER_EN	BIT(24)
#define MDP4_DMA_CONFIG_RGB565		(MDP4_DMA_CONFIG_G_BPC_6BITS | \
					 MDP4_DMA_CONFIG_B_BPC_5BITS | \
					 MDP4_DMA_CONFIG_R_BPC_5BITS | \
					 MDP4_DMA_CONFIG_DITHER_EN)

/* ---- RGB pipe 0 / 1 ----------------------------------------------- *
 *
 * The fbdev bring-up uses RGB pipe 1 (base 0x40000). The master prompt
 * asked for "PIPE0_*" names; for clarity we keep one canonical block
 * named after the pipe-0 *role* it plays in this driver (the sole RGB
 * input feeding OVLP0) but the offsets are the RGB1 hardware block
 * because that is what the panel actually consumed during bring-up.
 *
 * If a future revision decides to use the RGB0 hardware block instead,
 * the base address moves to 0x30000 (downstream MDP4_RGB1/RGB2 base
 * spacing is 0x10000) and the per-register offsets below stay the same.
 * TODO(phase2): pick a final pipe at driver init time and stop hard-
 * coding the base in the offset macros below.
 */
#define MDP4_RGB_PIPE0_BASE		0x40000	/* HW RGB1 block */
#define MDP4_PIPE0_SRC_SIZE		(MDP4_RGB_PIPE0_BASE + 0x000)
#define MDP4_PIPE0_SRC_XY		(MDP4_RGB_PIPE0_BASE + 0x004)
#define MDP4_PIPE0_OUT_SIZE		(MDP4_RGB_PIPE0_BASE + 0x008)
#define MDP4_PIPE0_OUT_XY		(MDP4_RGB_PIPE0_BASE + 0x00c)
#define MDP4_PIPE0_SRC_BASE		(MDP4_RGB_PIPE0_BASE + 0x010)
#define MDP4_PIPE0_SRC_YSTRIDE		(MDP4_RGB_PIPE0_BASE + 0x040)
#define MDP4_PIPE0_SRC_FORMAT		(MDP4_RGB_PIPE0_BASE + 0x050)
#define MDP4_PIPE0_SRC_UNPACK_PATTERN	(MDP4_RGB_PIPE0_BASE + 0x054)
#define MDP4_PIPE0_OP_MODE		(MDP4_RGB_PIPE0_BASE + 0x058)

/* MDP4 RGB pipe OP_MODE flip bits. Combined FLIP_LR | FLIP_UD gives a
 * 180-degree rotation in a single pass; 90/270 needs the rotator block.
 */
#define MDP4_PIPE_OP_FLIP_LR		BIT(13)
#define MDP4_PIPE_OP_FLIP_UD		BIT(14)

/* SRC_FORMAT packed values, computed as downstream mdp4_overlay_format()
 *   (unpack_count-1)<<13 | (bpp-1)<<9 | a<<6 | r<<4 | b<<2 | g
 *   per-component field: 1=5/4bit, 2=6bit, 3=8bit.
 * RGB565 : unpack=3, bpp=2, R=5(1) B=5(1) G=6(2) => 0x4216
 * XRGB8888: unpack=4, bpp=4, A/R/B/G=8(3)       => 0x66ff */
#define MDP4_PIPE_SRC_FORMAT_RGB565	0x4216
#define MDP4_PIPE_SRC_FORMAT_XRGB8888	0x66ff
/*
 * UNPACK_PATTERN encoding (from downstream mdp4_overlay.c):
 *
 *   pattern = (element3 << 24) | (element2 << 16) |
 *             (element1 << 8)  |  element0;
 *
 * where the element values are component IDs:
 *
 *   C0_G_Y   = 0   green / luma
 *   C1_B_Cb  = 1   blue  / Cb
 *   C2_R_Cr  = 2   red   / Cr
 *   C3_ALPHA = 3   alpha
 *
 * The element slots specify which colour component each source field
 * maps to in the output stream.
 *
 * Downstream MDP_BGR_565 (memory bytes: B-high, G-mid, R-low) uses:
 *   element0 = C2_R = 2,  element1 = C0_G = 0,  element2 = C1_B = 1
 *   -> pattern = 0x00010002
 *
 * Driver advertises DRM_FORMAT_BGR565 to userspace; this value tells
 * the MDP4 RGB pipe to read those memory bytes back as the right
 * components for the output stream (no swizzle in the driver).
 */
#define MDP4_PIPE_UNPACK_RGB565		0x00010002
#define MDP4_PIPE_UNPACK_XRGB8888	0x03020001

/* Layermixer stage IDs (3 bits per pipe slot in LAYERMIXER_IN_CFG). */
#define MDP4_LAYERMIXER_STAGE_BASE	0
#define MDP4_LAYERMIXER_STAGE_FG1	1
#define MDP4_LAYERMIXER_STAGE_FG2	2
#define MDP4_LAYERMIXER_STAGE_FG3	3

/* Pack helpers — both X/Y and W/H share the (low=x|w, high=y|h) layout. */
#define MDP4_REG_XY(x, y)	((((y) & 0xffff) << 16) | ((x) & 0xffff))
#define MDP4_REG_WH(w, h)	MDP4_REG_XY((w), (h))

/* ===================================================================
 * MIPI DCS — the command-mode panel only ever receives a full-frame
 * memory-write. Column/page address windows are NOT staged per update
 * (the b9f6_5560 client driver does not issue 0x2A/0x2B per frame), so
 * those opcodes are deliberately *not* defined here.
 * =================================================================== */
#define DCS_WRITE_MEMORY_START		0x2c

/* ===================================================================
 * MSM Rotator (phys 0xA3E00000, size 1 MiB, VIC irq 84)
 *
 * The rotator is a standalone hardware block independent of MDP4: it
 * reads a source buffer in memory, rotates it 90 / 180 / 270 degrees
 * with optional horizontal/vertical flip, and writes the result to a
 * destination buffer. Used here as a pre-pass when the plane's DRM
 * rotation property is 90 or 270 -- the rotator's destination buffer
 * then becomes the RGB pipe's source for the regular full-frame push.
 *
 * Register offsets are relative to the rotator's own register window;
 * msm7x30->rotator_base in driver state is the ioremap of that window.
 * =================================================================== */
#define MSM_ROTATOR_INTR_ENABLE			0x0020
#define MSM_ROTATOR_INTR_STATUS			0x0024
#define MSM_ROTATOR_INTR_CLEAR			0x0028	/* W1C */
#define MSM_ROTATOR_START			0x0030

#define MSM_ROTATOR_SRC_SIZE			0x1108	/* width | width<<16 */
#define MSM_ROTATOR_SRCP0_ADDR			0x110c
#define MSM_ROTATOR_SRC_YSTRIDE1		0x111c
#define MSM_ROTATOR_SRC_FORMAT			0x1124
#define MSM_ROTATOR_SRC_UNPACK_PATTERN1		0x1128
#define MSM_ROTATOR_SUB_BLOCK_CFG		0x1138
#define MSM_ROTATOR_OUT_PACK_PATTERN1		0x1154
#define MSM_ROTATOR_OUTP0_ADDR			0x1168
#define MSM_ROTATOR_OUT_YSTRIDE1		0x1178
#define MSM_ROTATOR_SRC_XY			0x1200
#define MSM_ROTATOR_SRC_IMAGE_SIZE		0x1208

/*
 * SUB_BLOCK_CFG rotation-direction bits, in bits [11:9]. Values map
 * to the same 3-bit MDP_ROT field downstream uses:
 *   bit 9 (0x200) = ROT_90
 *   bit 10 (0x400) = FLIP_LR
 *   bit 11 (0x800) = FLIP_UD
 * ROT_180 = FLIP_LR | FLIP_UD; ROT_270 = ROT_90 | FLIP_LR | FLIP_UD.
 */
#define MSM_ROTATOR_SUB_ROT_90			BIT(9)
#define MSM_ROTATOR_SUB_FLIP_LR			BIT(10)
#define MSM_ROTATOR_SUB_FLIP_UD			BIT(11)
#define MSM_ROTATOR_SUB_ROT_EN			BIT(8)
#define MSM_ROTATOR_INTR_DONE			BIT(0)

/* RGB565 SRC_FORMAT word for the rotator. Decoded as:
 *   unpack tight (1<<17), unpack count = 3 (2<<13), bpp-1 = 1 (1<<9),
 *   r=5 (1<<4), b=5 (1<<2), g=6 (2<<0). Same numeric value as the
 *   matching MDP4 RGB pipe SRC_FORMAT.
 */
#define MSM_ROTATOR_SRC_FORMAT_RGB565		0x24216

#endif /* _MSM7X30_MDDI_HW_H_ */
