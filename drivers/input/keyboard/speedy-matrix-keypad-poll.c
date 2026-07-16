// SPDX-License-Identifier: GPL-2.0
/*
 * speedy-matrix-keypad-poll: polled GPIO matrix keypad for HTC Speedy.
 *
 * gpio-matrix-keypad (mainline) needs working row IRQs to trigger its
 * scan. On Speedy with the PM8058 sense rows on PMGPIO 1..7, those IRQs
 * generate spurious events without any physical press (specifically
 * KEY_ENTER fires constantly on the (row=6, col=6) intersection when
 * the slide-out keyboard is closed -- whether due to a stuck mechanical
 * ENTER or PMGPIO 7 <-> PMGPIO 15 electrical coupling is still tbd),
 * which makes the IRQ-driven driver unusable here. The chip-side IRQ
 * chain for the rocker via speedy-page-keys works correctly because
 * those keys live in PM8058 block 27, not block 24 (matrix rows).
 *
 * This driver bypasses the matrix IRQ side entirely: it polls the
 * matrix periodically using kernel input_setup_polling(). The scan
 * loop is the standard "drive each col active in turn, read rows"
 * pattern from gpio_matrix_keypad. Diffing the last-state vs new-state
 * gives us key-press / key-release events; a key stuck-pressed shows
 * up as one press at first scan and stays pressed until detected
 * released, instead of the press+release flood the IRQ version emits.
 *
 * Bindings: reuses the same DT properties as gpio-matrix-keypad:
 *   compatible = "htc,speedy-matrix-keypad-poll";
 *   row-gpios = <&pm8058_gpio R GPIO_ACTIVE_LOW>, ...;
 *   col-gpios = <&pm8058_gpio C GPIO_ACTIVE_LOW>, ...;
 *   linux,keymap = <MATRIX_KEY(row, col, KEY_...)>, ...;
 *   col-scan-delay-us  (optional, default 40)
 *   poll-interval-ms   (optional, default 30)
 *
 * Copyright (C) 2026 Timothy Meade <zt.tmzt@gmail.com>
 */

#include <linux/delay.h>
#include <linux/input.h>
#include <linux/input/matrix_keypad.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/slab.h>

#define SPEEDY_MK_DEFAULT_POLL_MS	30
#define SPEEDY_MK_DEFAULT_SCAN_US	40

/*
 * Fn-layer override table.
 *
 * The slide-out keyboard has yellow labels on the alpha keys showing what
 * Fn+key should produce (digits on the top row, common punctuation on the
 * lower rows). The userspace keymap can't easily express "Fn = layer
 * modifier" so we translate in the driver: when Fn is held and one of
 * these positions is pressed, we emit the override keycode instead of the
 * DT-mapped letter. needs_shift=true means the override also wants
 * KEY_LEFTSHIFT held so userspace produces the shifted variant (e.g.
 * Shift+3 = "#", Shift+\ = "|").
 *
 * Positions match the matrix layout in the DT keymap.
 */
struct speedy_fn_override {
	u8		row;
	u8		col;
	unsigned short	keycode;
	bool		needs_shift;
	bool		needs_alt;	/* hold KEY_LEFTALT around the override
					 * keycode. */
	bool		needs_ctrl;	/* hold KEY_LEFTCTRL around the override
					 * keycode -- combined with needs_alt
					 * gives Ctrl+Alt chords, which kbd
					 * loadkeys typically bind to console
					 * decr/incr (cycle VTs). */
};

static const struct speedy_fn_override speedy_fn_overrides[] = {
	/* Top alpha row -> digits */
	{ 0, 1, KEY_1, false },		/* Q -> 1 */
	{ 0, 2, KEY_2, false },		/* W -> 2 */
	{ 0, 3, KEY_3, false },		/* E -> 3 */
	{ 0, 4, KEY_4, false },		/* R -> 4 */
	{ 0, 5, KEY_5, false },		/* T -> 5 */
	{ 0, 6, KEY_6, false },		/* Y -> 6 */
	{ 4, 3, KEY_7, false },		/* U -> 7 */
	{ 4, 4, KEY_8, false },		/* I -> 8 */
	{ 5, 4, KEY_9, false },		/* O -> 9 */
	{ 6, 4, KEY_0, false },		/* P -> 0 */

	/* Second row -> shifted-digit symbols + a couple of plain ones */
	{ 1, 1, KEY_3,          true  },	/* A -> # */
	{ 1, 2, KEY_8,          true  },	/* S -> * */
	{ 1, 3, KEY_9,          true  },	/* D -> ( */
	{ 1, 4, KEY_0,          true  },	/* F -> ) */
	{ 1, 5, KEY_SLASH,      false },	/* G -> / */
	{ 1, 6, KEY_5,          true  },	/* H -> % */
	{ 5, 2, KEY_4,          true  },	/* J -> $ */
	{ 4, 5, KEY_APOSTROPHE, false },	/* K -> ' */
	{ 5, 5, KEY_APOSTROPHE, true  },	/* L -> " */

	/* Third row -> punctuation / arithmetic */
	{ 2, 1, KEY_EQUAL,      true  },	/* Z -> + */
	{ 2, 2, KEY_MINUS,      false },	/* X -> - */
	{ 2, 3, KEY_APOSTROPHE, false },	/* C -> ' */
	{ 2, 4, KEY_EQUAL,      false },	/* V -> = */
	{ 2, 5, KEY_7,          true  },	/* B -> & */
	{ 2, 6, KEY_SEMICOLON,  true  },	/* N -> : */
	{ 4, 2, KEY_SEMICOLON,  false },	/* M -> ; */

	/*
	 * @ key (DT keycap base = KEY_DOT at (4,6) -- the "@" keycap to
	 * the right of the ".com" keycap (3,6)). The base press is
	 * overridden separately to emit "@" (Shift+2) via the
	 * speedy_base_overrides[] table below; the Fn-layer entry below
	 * keeps the SAME behaviour so Fn+@ stays "@".
	 */
	{ 4, 6, KEY_2,          true  },	/* Fn+@ -> @ (Shift+2, same as base) */
	/*
	 * Enter has no secondary silkscreen glyph, but the slide-out
	 * layout also has no dedicated menu key (the on-keycap "menu"
	 * word at (3,1) was remapped to KEY_LEFTCTRL in DT). Repurpose
	 * Fn+Enter as a reserved userspace hook for menu / contextual
	 * actions.
	 */
	{ 6, 6, KEY_MENU,       false },	/* Enter -> Menu */

	/* Fn+Backspace ("Del" silkscreen) -> Esc */
	{ 6, 5, KEY_ESC,        false },
	/* Fn+Space -> "<" (Shift+,) */
	{ 3, 5, KEY_COMMA,      true  },

	/*
	 * VT cycle chords. Emit Ctrl+Alt+Left / Ctrl+Alt+Right; rootfs
	 * userspace (kbd loadkeys) is expected to have these bound to
	 * decr_console / incr_console so the chord cycles backwards /
	 * forwards through active VTs. The kernel default keymap doesn't
	 * bind these out of the box -- that's a userspace concern.
	 */
	{ 5, 0, KEY_LEFT,       false, true, true },	/* Fn+Left  -> Ctrl+Alt+Left  */
	{ 4, 1, KEY_RIGHT,      false, true, true },	/* Fn+Right -> Ctrl+Alt+Right */
};

/*
 * Base-press position overrides. Applied when Fn is NOT held; supersede
 * the DT keycode for the named position. Used for keys whose printed
 * glyph is only reachable as a shifted variant of some other keycode in
 * the default kbd layer:
 *
 *   (4,6) "@" keycap -- DT base is KEY_DOT (shared with (3,6) ".com").
 *     We want a bare press to emit "@" (Shift+2), not ".". Synthesise
 *     KEY_LEFTSHIFT around KEY_2 just like the Fn-shifted entries do.
 *
 * Release tracking reuses fn_shifted / fn_override_keycode -- the
 * shape is identical (emit alt keycode + optional Shift; mirror on
 * release).
 */
struct speedy_base_override {
	u8		row;
	u8		col;
	unsigned short	keycode;
	bool		needs_shift;
};

static const struct speedy_base_override speedy_base_overrides[] = {
	{ 4, 6, KEY_2, true },		/* @ keycap base = Shift+2 = "@" */
};

static const struct speedy_base_override *
speedy_base_lookup(unsigned int row, unsigned int col)
{
	size_t i;

	for (i = 0; i < ARRAY_SIZE(speedy_base_overrides); i++) {
		if (speedy_base_overrides[i].row == row &&
		    speedy_base_overrides[i].col == col)
			return &speedy_base_overrides[i];
	}
	return NULL;
}

struct speedy_mk {
	struct input_dev	*input;
	struct gpio_descs	*row_gpios;
	struct gpio_descs	*col_gpios;
	unsigned int		row_shift;
	unsigned int		col_scan_delay_us;
	/* one bit per row, indexed by col */
	uint32_t		last_state[MATRIX_MAX_COLS];

	/*
	 * Fn-layer state: track per-(row,col) which presses were redirected
	 * through the override table so the release path emits the matching
	 * Shift(up)/override-keycode(up) sequence. fn_shift_held_count
	 * shares one held KEY_LEFTSHIFT across multiple simultaneously
	 * Fn-shifted keys; fn_override_keycode[] remembers which keycode
	 * we emitted on press (so release matches even if Fn was released
	 * between press and release).
	 */
	uint32_t		fn_shifted[MATRIX_MAX_COLS];
	unsigned int		fn_shift_held_count;
	unsigned int		fn_alt_held_count;
	unsigned int		fn_ctrl_held_count;
	unsigned short		fn_override_keycode[MATRIX_MAX_ROWS][MATRIX_MAX_COLS];
};

static const struct speedy_fn_override *
speedy_fn_lookup(unsigned int row, unsigned int col)
{
	size_t i;

	for (i = 0; i < ARRAY_SIZE(speedy_fn_overrides); i++) {
		if (speedy_fn_overrides[i].row == row &&
		    speedy_fn_overrides[i].col == col)
			return &speedy_fn_overrides[i];
	}
	return NULL;
}

static void speedy_mk_poll(struct input_dev *input)
{
	struct speedy_mk *kp = input_get_drvdata(input);
	const unsigned short *keycodes = input->keycode;
	uint32_t new_state[MATRIX_MAX_COLS];
	unsigned int row, col;
	int code;

	/*
	 * Start with all columns inactive (logical 0 = ACTIVE_LOW high =
	 * driven high so they don't pull any row low). Then walk each
	 * column one at a time: drive it active, settle, read all rows,
	 * record which rows asserted, drive it inactive again.
	 */
	memset(new_state, 0, sizeof(new_state));
	for (col = 0; col < kp->col_gpios->ndescs; col++)
		gpiod_set_value_cansleep(kp->col_gpios->desc[col], 0);

	for (col = 0; col < kp->col_gpios->ndescs; col++) {
		gpiod_set_value_cansleep(kp->col_gpios->desc[col], 1);
		if (kp->col_scan_delay_us)
			udelay(kp->col_scan_delay_us);

		for (row = 0; row < kp->row_gpios->ndescs; row++) {
			if (gpiod_get_value_cansleep(kp->row_gpios->desc[row]))
				new_state[col] |= BIT(row);
		}

		gpiod_set_value_cansleep(kp->col_gpios->desc[col], 0);
	}

	/*
	 * Determine whether Fn (KEY_FN) is currently held by scanning
	 * the freshly-computed new_state for any bit whose keycode is
	 * KEY_FN. We do this before emitting changes so a newly-pressed
	 * layer key in this same poll cycle sees the right Fn state.
	 */
	bool fn_now = false;
	for (col = 0; col < kp->col_gpios->ndescs && !fn_now; col++) {
		uint32_t bits = new_state[col];

		while (bits) {
			row = __ffs(bits);
			bits &= ~BIT(row);
			code = MATRIX_SCAN_CODE(row, col, kp->row_shift);
			if (keycodes[code] == KEY_FN) {
				fn_now = true;
				break;
			}
		}
	}

	for (col = 0; col < kp->col_gpios->ndescs; col++) {
		uint32_t changed = kp->last_state[col] ^ new_state[col];

		if (!changed)
			continue;
		for (row = 0; row < kp->row_gpios->ndescs; row++) {
			unsigned short keycode;
			const struct speedy_fn_override *ov;
			bool press;

			if (!(changed & BIT(row)))
				continue;
			code = MATRIX_SCAN_CODE(row, col, kp->row_shift);
			keycode = keycodes[code];
			press = !!(new_state[col] & BIT(row));

			if (press && fn_now &&
			    (ov = speedy_fn_lookup(row, col)) != NULL) {
				/* Fn+layer press: optionally hold Shift /
				 * Alt, emit override keycode, remember what
				 * we emitted so release matches. */
				if (ov->needs_shift) {
					if (kp->fn_shift_held_count == 0)
						input_report_key(input,
								 KEY_LEFTSHIFT, 1);
					kp->fn_shift_held_count++;
				}
				if (ov->needs_alt) {
					if (kp->fn_alt_held_count == 0)
						input_report_key(input,
								 KEY_LEFTALT, 1);
					kp->fn_alt_held_count++;
				}
				if (ov->needs_ctrl) {
					if (kp->fn_ctrl_held_count == 0)
						input_report_key(input,
								 KEY_LEFTCTRL, 1);
					kp->fn_ctrl_held_count++;
				}
				input_event(input, EV_MSC, MSC_SCAN, code);
				input_report_key(input, ov->keycode, 1);
				kp->fn_shifted[col] |= BIT(row);
				kp->fn_override_keycode[row][col] = ov->keycode;
				continue;
			}
			if (!press && (kp->fn_shifted[col] & BIT(row))) {
				/* Layer-key release: mirror what we emitted
				 * on press -- always release the override
				 * keycode, drop shared Shift / Alt if this
				 * entry had needs_shift / needs_alt and was
				 * the last shifted / alted key held. The
				 * needs_shift lookup checks both the Fn-
				 * override table and the base-override table
				 * because either kind of synth-emit can
				 * populate fn_shifted (base path can't
				 * synth-emit Alt today). */
				unsigned short ov_kc =
					kp->fn_override_keycode[row][col];
				bool was_shifted = false;
				bool was_alted = false;
				bool was_ctrled = false;
				const struct speedy_base_override *bov;

				input_event(input, EV_MSC, MSC_SCAN, code);
				input_report_key(input, ov_kc, 0);
				kp->fn_shifted[col] &= ~BIT(row);
				kp->fn_override_keycode[row][col] = 0;

				ov = speedy_fn_lookup(row, col);
				if (ov) {
					if (ov->needs_shift)
						was_shifted = true;
					if (ov->needs_alt)
						was_alted = true;
					if (ov->needs_ctrl)
						was_ctrled = true;
				} else if ((bov = speedy_base_lookup(row, col)) &&
					   bov->needs_shift) {
					was_shifted = true;
				}

				if (was_shifted) {
					kp->fn_shift_held_count--;
					if (kp->fn_shift_held_count == 0)
						input_report_key(input,
								 KEY_LEFTSHIFT, 0);
				}
				if (was_alted) {
					kp->fn_alt_held_count--;
					if (kp->fn_alt_held_count == 0)
						input_report_key(input,
								 KEY_LEFTALT, 0);
				}
				if (was_ctrled) {
					kp->fn_ctrl_held_count--;
					if (kp->fn_ctrl_held_count == 0)
						input_report_key(input,
								 KEY_LEFTCTRL, 0);
				}
				continue;
			}
			if (press && !fn_now) {
				/* Base-press override: applies regardless of
				 * Fn (we only get here when fn_now is false,
				 * and the Fn-override branch above handles the
				 * fn_now case). Used for keys whose printed
				 * glyph requires a synthesised Shift (e.g.
				 * "@" = Shift+2 at (4,6)). */
				const struct speedy_base_override *bov =
					speedy_base_lookup(row, col);

				if (bov) {
					if (bov->needs_shift) {
						if (kp->fn_shift_held_count == 0)
							input_report_key(input,
									 KEY_LEFTSHIFT, 1);
						kp->fn_shift_held_count++;
					}
					input_event(input, EV_MSC, MSC_SCAN, code);
					input_report_key(input, bov->keycode, 1);
					kp->fn_shifted[col] |= BIT(row);
					kp->fn_override_keycode[row][col] = bov->keycode;
					continue;
				}
			}
			input_event(input, EV_MSC, MSC_SCAN, code);
			input_report_key(input, keycode, press);
		}
	}
	input_sync(input);

	memcpy(kp->last_state, new_state, sizeof(new_state));
}

static int speedy_mk_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct speedy_mk *kp;
	unsigned int rows, cols, poll_ms, scan_us, i;
	int ret;

	kp = devm_kzalloc(dev, sizeof(*kp), GFP_KERNEL);
	if (!kp)
		return -ENOMEM;

	kp->row_gpios = devm_gpiod_get_array(dev, "row", GPIOD_IN);
	if (IS_ERR(kp->row_gpios))
		return dev_err_probe(dev, PTR_ERR(kp->row_gpios),
				     "failed to get row-gpios\n");

	kp->col_gpios = devm_gpiod_get_array(dev, "col", GPIOD_OUT_LOW);
	if (IS_ERR(kp->col_gpios))
		return dev_err_probe(dev, PTR_ERR(kp->col_gpios),
				     "failed to get col-gpios\n");

	rows = kp->row_gpios->ndescs;
	cols = kp->col_gpios->ndescs;
	if (rows > MATRIX_MAX_ROWS || cols > MATRIX_MAX_COLS)
		return dev_err_probe(dev, -EINVAL,
				     "too many rows/cols (%u/%u)\n",
				     rows, cols);

	kp->row_shift = get_count_order(cols);

	if (device_property_read_u32(dev, "col-scan-delay-us", &scan_us))
		scan_us = SPEEDY_MK_DEFAULT_SCAN_US;
	kp->col_scan_delay_us = scan_us;

	if (device_property_read_u32(dev, "poll-interval-ms", &poll_ms))
		poll_ms = SPEEDY_MK_DEFAULT_POLL_MS;

	kp->input = devm_input_allocate_device(dev);
	if (!kp->input)
		return -ENOMEM;

	kp->input->name		= "speedy-matrix-keypad-poll";
	kp->input->phys		= "speedy-matrix-keypad-poll/input0";
	kp->input->id.bustype	= BUS_HOST;
	input_set_drvdata(kp->input, kp);

	ret = matrix_keypad_build_keymap(NULL, "linux,keymap",
					 rows, cols, NULL, kp->input);
	if (ret)
		return dev_err_probe(dev, ret, "failed to build keymap\n");

	/*
	 * matrix_keypad_build_keymap declared capability bits only for
	 * keycodes that appear in the DT keymap. The Fn-layer overrides
	 * (KEY_1, KEY_3, KEY_BACKSLASH, ...) and the synthesised modifier
	 * (KEY_LEFTSHIFT) may not appear there. Register them explicitly
	 * so input_report_key() for these doesn't get silently dropped.
	 */
	for (i = 0; i < ARRAY_SIZE(speedy_fn_overrides); i++)
		input_set_capability(kp->input, EV_KEY,
				     speedy_fn_overrides[i].keycode);
	for (i = 0; i < ARRAY_SIZE(speedy_base_overrides); i++)
		input_set_capability(kp->input, EV_KEY,
				     speedy_base_overrides[i].keycode);
	input_set_capability(kp->input, EV_KEY, KEY_LEFTSHIFT);
	input_set_capability(kp->input, EV_KEY, KEY_LEFTALT);
	input_set_capability(kp->input, EV_KEY, KEY_LEFTCTRL);

	ret = input_setup_polling(kp->input, speedy_mk_poll);
	if (ret)
		return dev_err_probe(dev, ret, "setup_polling failed\n");
	input_set_poll_interval(kp->input, poll_ms);

	ret = input_register_device(kp->input);
	if (ret)
		return dev_err_probe(dev, ret, "input_register failed\n");

	for (i = 0; i < MATRIX_MAX_COLS; i++)
		kp->last_state[i] = 0;

	platform_set_drvdata(pdev, kp);
	dev_info(dev,
		 "polled matrix %ux%u, poll=%u ms, scan-settle=%u us\n",
		 rows, cols, poll_ms, scan_us);
	return 0;
}

static const struct of_device_id speedy_mk_of_match[] = {
	{ .compatible = "htc,speedy-matrix-keypad-poll" },
	{ }
};
MODULE_DEVICE_TABLE(of, speedy_mk_of_match);

static struct platform_driver speedy_mk_driver = {
	.probe	= speedy_mk_probe,
	.driver	= {
		.name		= "speedy-matrix-keypad-poll",
		.of_match_table	= speedy_mk_of_match,
	},
};
module_platform_driver(speedy_mk_driver);

MODULE_AUTHOR("Timothy Meade <zt.tmzt@gmail.com>");
MODULE_DESCRIPTION("HTC Speedy polled matrix keypad (PM8058 GPIO rows/cols)");
MODULE_LICENSE("GPL");
