/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * head-msm7x30-beacon.h -- early-stext PCOM gp10 enable + LED keypad
 * backlight beacon for MSM7x30 (HTC Speedy).
 *
 * Designed to be #include'd from arch/arm/kernel/head.S immediately
 * after the THUMB(1:) label, before any other stext code runs.
 * Including this file expands into ARM asm in-place.
 *
 * Self-contained:
 *  - Saves the original SCTLR.I-bit into r3 and disables I-cache so
 *    the busy-wait timing matches the ~100 MIPS pre-MMU pre-cache rate
 *    the loops are sized for. Restores SCTLR at the tail.
 *  - Issues a PCOM_VREG_SWITCH for PCOM_VREG_GP10 (id 35) -- enables
 *    the shared WiFi+microSD rail before any consumer driver probes.
 *    Bails after ~12 s wall-clock if the modem isn't responding.
 *  - Flashes the PM7x30 LED_KP keypad backlight 3x via SSBI6 PMIC
 *    writes (~500 ms ON / ~500 ms OFF each, ~3 s total). Visible
 *    flash count is the diagnostic signal: 0 = wedged before stext,
 *    1/2/3 = wedged mid-beacon, 3 + fbcon = past beacon and onward.
 *
 * Register usage:
 *   r0  -- SSBI6 base 0xAD900000 (LED beacon stage)
 *   r1  -- scratch (status reads, cmd value writes, SCTLR copy)
 *   r2  -- *** NEVER TOUCHED *** -- atags/dtb pointer from
 *          decompressor; head.S needs it intact for __vet_atags.
 *   r3  -- saved SCTLR (preserved across the full block)
 *   r4  -- PCOM base 0x00400000 (PCOM stage), then outer flash
 *          counter (LED stage). Genuinely scratch through stext.
 *   r5  -- gcc_ipc base 0xC0182000 (PCOM stage), then poll/delay
 *          counter (LED stage).
 *   r6  -- PCOM poll-timeout counter (PCOM stage only).
 *
 * All labels are numeric in the 1100/1200 ranges to avoid colliding
 * with the rest of head.S.
 */

	@ ---------------------------------------------------------------
	@ Disable I-cache so the delay loops run at the rate they're
	@ sized for. Save original SCTLR in r3 -> restore at the end so
	@ stext continues with whatever cache state it inherited.
	@ ---------------------------------------------------------------
	mrc	p15, 0, r3, c1, c0, 0	@ save original SCTLR -> r3
	bic	r1, r3, #(1 << 12)	@ I = 0 in a copy
	mcr	p15, 0, r1, c1, c0, 0	@ write modified SCTLR (I off)
	mcr	p15, 0, r1, c7, c5, 4	@ ISB

	@ ---------------------------------------------------------------
	@ Early gp10 enable via PCOM. Same protocol as
	@ drivers/soc/qcom/qcom-pcom-msm7x30.c qcom_pcom_call:
	@
	@   1. Wait MDM_STATUS @ PCOM+0x14 == PCOM_READY (1)
	@   2. Write APP_COMMAND @ PCOM+0x00 = PCOM_VREG_SWITCH (30)
	@      Write APP_DATA1   @ PCOM+0x08 = PCOM_VREG_GP10  (35)
	@      Write APP_DATA2   @ PCOM+0x0C = enable          (1)
	@   3. Trigger A2M IRQ: write BIT(6) = 0x40 to gcc_ipc+0x08
	@                                              (= 0xC0182008)
	@   4. Wait APP_COMMAND == PCOM_CMD_DONE (1)
	@   5. Release: write APP_COMMAND = PCOM_CMD_IDLE (0)
	@
	@ PCOM lives at offset 0 of SMEM (physical 0x00400000 per
	@ qcom-msm7x30.dtsi smem_mem).
	@
	@ Both status polls bail to 1209f (skip-pcom) after ~256M loop
	@ iterations -- ~12 s wall budget per poll with I-cache off.
	@ Skip silently if the modem isn't responding; pcom_vreg will
	@ retry from the regulator framework later.
	@ ---------------------------------------------------------------

	mov	r4, #0x00400000		@ PCOM base
	mov	r5, #0xC0000000		@ build gcc_ipc base ...
	orr	r5, r5, #0x180000
	orr	r5, r5, #0x2000		@ r5 = 0xC0182000

	mov	r6, #0x10000000		@ ~12 s poll budget
1201:	ldr	r1, [r4, #0x14]		@ PCOM_MDM_STATUS
	cmp	r1, #1			@ PCOM_READY
	beq	1202f
	subs	r6, r6, #1
	bne	1201b
	b	1209f			@ timeout -> skip the call entirely

1202:	mov	r1, #30			@ PCOM_VREG_SWITCH
	str	r1, [r4, #0x00]		@ PCOM_APP_COMMAND
	mov	r1, #35			@ PCOM_VREG_GP10
	str	r1, [r4, #0x08]		@ PCOM_APP_DATA1
	mov	r1, #1			@ enable = 1
	str	r1, [r4, #0x0C]		@ PCOM_APP_DATA2

	mov	r1, #0x40		@ BIT(6) doorbell
	str	r1, [r5, #0x08]		@ gcc_ipc + 0x08 -- kick A2M

	mov	r6, #0x10000000		@ ~12 s poll budget
1203:	ldr	r1, [r4, #0x00]		@ PCOM_APP_COMMAND
	cmp	r1, #1			@ PCOM_CMD_DONE
	beq	1204f
	subs	r6, r6, #1
	bne	1203b
	b	1209f

1204:	mov	r1, #0			@ PCOM_CMD_IDLE
	str	r1, [r4, #0x00]		@ release the mailbox

1209:	@ end-of-pcom (success or timeout)

	@ ---------------------------------------------------------------
	@ Button-backlight beacon: 3x flashes via SSBI6 PMIC poke to
	@ LED_DRV2 at PMIC reg 0x133 (Speedy front capacitive buttons,
	@ "speedy:white:button-backlight" -- verified working from
	@ userspace echo into /sys/class/leds/.../brightness without any
	@ regulator state change).
	@
	@ NOT the slide-out keyboard backlight (LED_KP @ 0x48); that's
	@ KEYPAD layout (mask 0xF0, shift 4) and didn't visibly fire on
	@ earlier builds. LED_DRV2 is COMMON layout: 5-bit brightness in
	@ bits 3-7, mask 0xF8; max = 31 << 3 = 0xF8, OFF = 0x00.
	@
	@ SSBI6 controller MMIO 0xAD900000 (MSM_SSBI6_PHYS):
	@   0x08 = SSBI2_CMD     ((addr_lo<<16)|byte to issue a write)
	@   0x14 = SSBI2_STATUS  bit 1 = READY, bit 0 = MCHN_BUSY
	@   0x1C = SSBI2_MODE2   bits 0-3 = mode, bits 4-10 = addr[15:8]
	@
	@ 0x133 is a 16-bit address, so SSBI 2.0 needs MODE2's
	@ upper-address bits set to the high byte (0x01) -- write
	@ MODE2 once before the loop, restore to 0 after. Per drivers/
	@ mfd/ssbi.c SET_SSBI_MODE2_REG_ADDR_15_8: upper-byte goes into
	@ bits 4-10, low 4 bits stay (mode).
	@
	@ Status-poll bound 0x40000 (~2.5 ms with I-cache off): wide
	@ enough that an idle SSBI bus's READY check always succeeds,
	@ bounded so a wedged bus only delays boot by a few ms.
	@ ---------------------------------------------------------------

	mov	r0, #0xAD000000		@ SSBI6 base (PMIC)
	orr	r0, r0, #0x900000	@ r0 = 0xAD900000

	@ Set SSBI2_MODE2 upper-address bits to 0x01 (high byte of 0x133)
	@ so subsequent CMD writes with low byte 0x33 land at PMIC reg
	@ 0x133. RMW preserves bits 0-3 (mode); upper-address goes in
	@ bits 4-10 == 0x010 == (0x01 << 4).
	ldr	r1, [r0, #0x1C]		@ read SSBI2_MODE2
	bic	r1, r1, #0x7F0		@ clear bits 4-10 (upper-address)
	orr	r1, r1, #0x010		@ set bits 4-10 = 0x01 (addr[15:8])
	str	r1, [r0, #0x1C]		@ write back

	mov	r4, #3			@ flash counter

1100:	@ ---- per-flash: ON / delay / OFF / delay ----
	mov	r5, #0x40000		@ READY poll bound (ON)
1101:	ldr	r1, [r0, #0x14]
	tst	r1, #2			@ SSBI_STATUS_READY (bit 1)
	bne	1102f
	subs	r5, r5, #1
	bne	1101b
	b	1109f			@ timeout -> skip rest of this flash

1102:	mov	r1, #0x330000		@ low byte of LED_DRV2 (0x133)
	orr	r1, r1, #0xF8		@ data = 0xF8 (ON, COMMON layout max)
	str	r1, [r0, #0x08]		@ SSBI2_CMD

	mov	r5, #0x40000		@ BUSY clear poll
1103:	ldr	r1, [r0, #0x14]
	tst	r1, #1			@ MCHN_BUSY (bit 0)
	beq	1104f
	subs	r5, r5, #1
	bne	1103b

1104:	mov	r5, #0x3000000		@ ~500 ms ON delay
1105:	subs	r5, r5, #1
	bne	1105b

	mov	r5, #0x40000		@ READY poll bound (OFF)
1106:	ldr	r1, [r0, #0x14]
	tst	r1, #2
	bne	1107f
	subs	r5, r5, #1
	bne	1106b
	b	1109f

1107:	mov	r1, #0x330000		@ LED_DRV2 = 0x00 (OFF)
	str	r1, [r0, #0x08]

	mov	r5, #0x40000		@ BUSY clear poll, ignore timeout
1108:	ldr	r1, [r0, #0x14]
	tst	r1, #1
	beq	1110f
	subs	r5, r5, #1
	bne	1108b
	b	1110f

1109:	@ partial-flash early-exit: still observe the 500 ms gap so the
	@ flash count is countable even when a poll times out.
1110:	mov	r5, #0x3000000		@ ~500 ms OFF delay
1111:	subs	r5, r5, #1
	bne	1111b

	subs	r4, r4, #1
	bne	1100b

	@ Restore SSBI2_MODE2 upper-address bits to 0 so any subsequent
	@ 8-bit-addressed PMIC writes (none in stext, but defensive)
	@ don't land at unexpected addresses.
	ldr	r1, [r0, #0x1C]
	bic	r1, r1, #0x7F0
	str	r1, [r0, #0x1C]

	@ Restore the original SCTLR (I-bit state at stext entry).
	mcr	p15, 0, r3, c1, c0, 0	@ restore SCTLR from r3
	mcr	p15, 0, r3, c7, c5, 4	@ ISB
