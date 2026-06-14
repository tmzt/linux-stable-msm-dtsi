/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * head-msm7x30-beacon.h -- shared early-boot beacon macros for MSM7x30
 * (HTC Speedy). Three primitives the kernel-stext and decompressor-entry
 * paths both use:
 *
 *   MSM7X30_BEACON_SETUP        save SCTLR.I-bit to r3, disable I-cache
 *                               so the busy-wait loops run at the
 *                               ~100 MIPS pre-MMU pre-cache rate
 *                               they're sized for.
 *
 *   MSM7X30_BEACON_PCOM_GP10    issue a PCOM call to enable VREG_GP10
 *                               (id 35) with bounded ~12 s status-wait
 *                               timeouts. Requires the modem-side PCOM
 *                               firmware to be ready, so safe to call
 *                               from kernel stext (modem is alive by
 *                               then) but NOT from the decompressor
 *                               (PCOM transport not necessarily up).
 *
 *   MSM7X30_BEACON_LED delay    3x flashes of the front-button
 *                               capacitive backlight (PM7x30 LED_DRV2
 *                               at reg 0x133, COMMON brightness layout
 *                               with max=0xF8). \delay sets the iter
 *                               count of the busy-loop between
 *                               ON/OFF; sized as ~50M iter @ I-cache
 *                               off => ~500 ms.  Use a larger value
 *                               (e.g. 0x9000000 ~= 1.5 s) for the
 *                               longer/slower decompressor beacon.
 *
 *   MSM7X30_BEACON_RESTORE      restore the saved SCTLR (I-bit state
 *                               at entry).
 *
 * Labels inside each macro use the `.L<name>\@` form so a single .S
 * file can invoke the same macro multiple times without colliding;
 * `\@` expands to a unique counter per invocation.
 *
 * Register usage (all macros together):
 *   r0 -- SSBI6 base 0xAD900000 (LED stage)
 *   r1 -- scratch (status reads, cmd writes, SCTLR copy)
 *   r2 -- *** never touched *** (atags/dtb from decompressor)
 *   r3 -- saved SCTLR (live from SETUP through RESTORE)
 *   r4 -- PCOM base 0x00400000 (PCOM stage), flash counter (LED)
 *   r5 -- gcc_ipc base 0xC0182000 (PCOM stage), poll/delay counter (LED)
 *   r6 -- PCOM poll-timeout counter (PCOM stage only)
 *
 * For the decompressor (arch/arm/boot/compressed/head.S) the caller
 * must also preserve r7/r8/r9 which hold the architecture id, atags
 * pointer, and entry-time CPSR -- the macros only clobber r0-r6.
 *
 * Example usage -- the canonical placements proven on Speedy hardware.
 * Drop these blocks back into the respective head.S files when chasing
 * an early-boot wedge; remove them once the wedge is bisected.
 *
 * 1) arch/arm/kernel/head.S, immediately after the THUMB-mode switch
 *    block at the top of stext (before any C-side init):
 *
 *      @ MSM7x30 (HTC Speedy) stext-entry beacon: PCOM gp10 enable + 3x
 *      @ button-backlight flashes via SSBI6 to PMIC LED_DRV2 (0x133).
 *      @ The decompressor (arch/arm/boot/compressed/head.S) runs a
 *      @ parallel but longer beacon before this -- if both fire
 *      @ visibly, kernel decompress reached stext; if only the
 *      @ decompressor one fires, the kernel image is wedging between
 *      @ decompress-exit and stext. Delay 0x3000000 = ~50M iters @
 *      @ I-cache off = ~500 ms per pulse.
 *      #include "head-msm7x30-beacon.h"
 *              MSM7X30_BEACON_SETUP
 *              MSM7X30_BEACON_PCOM_GP10
 *              MSM7X30_BEACON_LED 0x3000000
 *              MSM7X30_BEACON_RESTORE
 *
 * 2) arch/arm/boot/compressed/head.S, after r7/r8 are saved
 *    (architecture id, atags pointer) and inside the
 *    `#ifndef CONFIG_CPU_V7M` guard that wraps the Angel-mode block:
 *
 *      @ MSM7x30 decompressor-entry beacon: 3x button-backlight flashes
 *      @ via PMIC SSBI poke. SAME header / SAME macros as the stext
 *      @ beacon (arch/arm/kernel/head.S), but with a longer delay
 *      @ (0x9000000 ~= 1.5 s per pulse, ~9 s total) so the two beacons
 *      @ are distinguishable visually: slow here, quick at stext.
 *      @ No PCOM call here -- the modem proc_comm transport may not be
 *      @ reachable this early. LED+SCTLR-save only.
 *      @
 *      @ Registers: macros clobber r0/r1/r3-r6. r7/r8/r9 (arch id,
 *      @ atags, boot-mode cpsr) are preserved as the decompressor
 *      @ needs; r2 was already saved into r8 above.
 *      #include "../../kernel/head-msm7x30-beacon.h"
 *              MSM7X30_BEACON_SETUP
 *              MSM7X30_BEACON_LED 0x9000000
 *              MSM7X30_BEACON_RESTORE
 */

	.macro MSM7X30_BEACON_SETUP
	mrc	p15, 0, r3, c1, c0, 0		@ save original SCTLR -> r3
	bic	r1, r3, #(1 << 12)		@ I = 0 in a copy
	mcr	p15, 0, r1, c1, c0, 0		@ write modified SCTLR (I off)
	mcr	p15, 0, r1, c7, c5, 4		@ ISB
	.endm

	.macro MSM7X30_BEACON_RESTORE
	mcr	p15, 0, r3, c1, c0, 0		@ restore SCTLR from r3
	mcr	p15, 0, r3, c7, c5, 4		@ ISB
	.endm

	@
	@ PCOM gp10 enable. Mirrors drivers/soc/qcom/qcom-pcom-msm7x30.c
	@ qcom_pcom_call: wait MDM_STATUS=READY, write APP_COMMAND/DATA1/2,
	@ kick A2M doorbell (BIT(6) at gcc_ipc+0x08 == 0xC0182008), wait
	@ APP_COMMAND=PCOM_CMD_DONE, release with PCOM_CMD_IDLE. Both
	@ status polls bail to .Lpcom_done\@ after ~256M loop iters
	@ (~12 s wall budget at I-cache-off ~20M loops/sec). Skip silently
	@ if the modem isn't responding; pcom_vreg will retry from the
	@ regulator framework later if running on the kernel side.
	@
	.macro MSM7X30_BEACON_PCOM_GP10
	mov	r4, #0x00400000			@ PCOM base (SMEM @ phys 0x400000)
	mov	r5, #0xC0000000			@ build gcc_ipc base...
	orr	r5, r5, #0x180000
	orr	r5, r5, #0x2000			@ r5 = 0xC0182000

	mov	r6, #0x10000000			@ ~12 s poll budget
.Lpcom_wait_ready_in\@:
	ldr	r1, [r4, #0x14]			@ PCOM_MDM_STATUS
	cmp	r1, #1				@ PCOM_READY
	beq	.Lpcom_send\@
	subs	r6, r6, #1
	bne	.Lpcom_wait_ready_in\@
	b	.Lpcom_done\@			@ timeout -> skip entirely

.Lpcom_send\@:
	mov	r1, #30				@ PCOM_VREG_SWITCH
	str	r1, [r4, #0x00]			@ PCOM_APP_COMMAND
	mov	r1, #35				@ PCOM_VREG_GP10
	str	r1, [r4, #0x08]			@ PCOM_APP_DATA1
	mov	r1, #1				@ enable
	str	r1, [r4, #0x0C]			@ PCOM_APP_DATA2

	mov	r1, #0x40			@ BIT(6) doorbell
	str	r1, [r5, #0x08]			@ gcc_ipc + 0x08, kick A2M

	mov	r6, #0x10000000			@ ~12 s poll budget
.Lpcom_wait_done\@:
	ldr	r1, [r4, #0x00]			@ PCOM_APP_COMMAND
	cmp	r1, #1				@ PCOM_CMD_DONE
	beq	.Lpcom_release\@
	subs	r6, r6, #1
	bne	.Lpcom_wait_done\@
	b	.Lpcom_done\@

.Lpcom_release\@:
	mov	r1, #0				@ PCOM_CMD_IDLE
	str	r1, [r4, #0x00]

.Lpcom_done\@:
	.endm

	@
	@ LED beacon: 3 flashes of PM7x30 LED_DRV2 (front-button backlight,
	@ "speedy:white:button-backlight") via SSBI6. \delay sets the iter
	@ count for the ~ON / ~OFF busy-delay loops between flashes.
	@   * SSBI6 MMIO 0xAD900000:
	@       0x08 = SSBI2_CMD     ((addr_lo<<16)|byte to issue a write)
	@       0x14 = SSBI2_STATUS  bit 1 = READY, bit 0 = MCHN_BUSY
	@       0x1C = SSBI2_MODE2   bits 4-10 = addr[15:8]
	@   * LED_DRV2 at PMIC reg 0x133. Set MODE2 upper-address bits to
	@     0x01 (high byte of 0x133) before the loop, restore to 0 after.
	@   * COMMON brightness layout: 5-bit brightness in bits 3-7 of the
	@     data byte (mask 0xF8). Max = 31<<3 = 0xF8, OFF = 0x00.
	@   * Status-poll bound 0x40000 (~2.5 ms with I-cache off): bounded
	@     so a wedged SSBI bus only delays boot by a few ms per step.
	@
	.macro MSM7X30_BEACON_LED delay
	mov	r0, #0xAD000000			@ SSBI6 base
	orr	r0, r0, #0x900000		@ r0 = 0xAD900000

	@ Set SSBI2_MODE2 upper-address bits to 0x01 (high byte of 0x133).
	ldr	r1, [r0, #0x1C]			@ read SSBI2_MODE2
	bic	r1, r1, #0x7F0			@ clear bits 4-10
	orr	r1, r1, #0x010			@ set bits 4-10 = 0x01
	str	r1, [r0, #0x1C]

	mov	r4, #3				@ flash counter

.Lled_flash_top\@:
	mov	r5, #0x40000			@ READY poll bound (ON)
.Lled_wait_ready_on\@:
	ldr	r1, [r0, #0x14]
	tst	r1, #2				@ SSBI_STATUS_READY (bit 1)
	bne	.Lled_send_on\@
	subs	r5, r5, #1
	bne	.Lled_wait_ready_on\@
	b	.Lled_skip_flash\@		@ timeout, skip rest of flash

.Lled_send_on\@:
	mov	r1, #0x330000			@ low byte of LED_DRV2 (0x133)
	orr	r1, r1, #0xF8			@ data = 0xF8 (max, COMMON layout)
	str	r1, [r0, #0x08]			@ SSBI2_CMD

	mov	r5, #0x40000			@ BUSY clear poll
.Lled_wait_busy_on\@:
	ldr	r1, [r0, #0x14]
	tst	r1, #1				@ MCHN_BUSY (bit 0)
	beq	.Lled_on_delay\@
	subs	r5, r5, #1
	bne	.Lled_wait_busy_on\@

.Lled_on_delay\@:
	mov	r5, #\delay			@ ON delay
.Lled_on_delay_loop\@:
	subs	r5, r5, #1
	bne	.Lled_on_delay_loop\@

	mov	r5, #0x40000			@ READY poll bound (OFF)
.Lled_wait_ready_off\@:
	ldr	r1, [r0, #0x14]
	tst	r1, #2
	bne	.Lled_send_off\@
	subs	r5, r5, #1
	bne	.Lled_wait_ready_off\@
	b	.Lled_skip_flash\@

.Lled_send_off\@:
	mov	r1, #0x330000			@ LED_DRV2 = 0x00 (OFF)
	str	r1, [r0, #0x08]

	mov	r5, #0x40000			@ BUSY clear poll; ignore timeout
.Lled_wait_busy_off\@:
	ldr	r1, [r0, #0x14]
	tst	r1, #1
	beq	.Lled_off_delay\@
	subs	r5, r5, #1
	bne	.Lled_wait_busy_off\@
	b	.Lled_off_delay\@

.Lled_skip_flash\@:				@ partial-flash early-exit
.Lled_off_delay\@:
	mov	r5, #\delay			@ OFF delay
.Lled_off_delay_loop\@:
	subs	r5, r5, #1
	bne	.Lled_off_delay_loop\@

	subs	r4, r4, #1
	bne	.Lled_flash_top\@

	@ Restore SSBI2_MODE2 upper-address bits to 0 so any subsequent
	@ 8-bit-addressed PMIC writes don't land at unexpected addresses.
	ldr	r1, [r0, #0x1C]
	bic	r1, r1, #0x7F0
	str	r1, [r0, #0x1C]
	.endm
