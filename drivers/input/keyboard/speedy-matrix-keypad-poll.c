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

struct speedy_mk {
	struct input_dev	*input;
	struct gpio_descs	*row_gpios;
	struct gpio_descs	*col_gpios;
	unsigned int		row_shift;
	unsigned int		col_scan_delay_us;
	/* one bit per row, indexed by col */
	uint32_t		last_state[MATRIX_MAX_COLS];

	/*
	 * Fn-shift synthesis: when KEY_LEFTALT (the slide-out "Fn" key
	 * in our DT keymap) is currently held and the user presses the
	 * "@" key (mapped to KEY_BACKSLASH in DT), we want the host to
	 * see the character "|". The kernel kbd handler has no built-in
	 * Alt+\ -> "|" mapping; "|" is produced by Shift+Backslash in the
	 * default keymap. So we synthesise the modifier swap here: when
	 * Fn+@ is detected, emit KEY_LEFTSHIFT(down) + KEY_BACKSLASH(down)
	 * in place of the bare KEY_BACKSLASH(down). On release we mirror
	 * the sequence. fn_shifted tracks per-key which presses were
	 * substituted so the release path knows whether to emit the
	 * Shift(up) too. fn_shift_held_count lets us share one held
	 * KEY_LEFTSHIFT across multiple simultaneously Fn-shifted keys.
	 */
	/*
	 * Fn-remap state. Each silkscreened secondary glyph on the slide-out
	 * keyboard turns into either (a) a different bare keycode (digits on
	 * the QWERTY row, plus a few unshifted punctuation like '-' '=' ';')
	 * or (b) a Shifted keycode (everything that mainline kbd produces
	 * via Shift+digit/Shift+punct -- #, $, %, &, *, (, ), _, +, :, ?,
	 * ", and the legacy Fn+@ -> "|" via Shift+\).
	 *
	 * fn_remapped[col] & BIT(row) marks press-time that a key was
	 * remapped, so the release path re-looks-up the same table entry
	 * and emits the matching release even if Fn was already released.
	 * fn_shifted[col] & BIT(row) is the subset of that whose press
	 * also asserted KEY_LEFTSHIFT, so we know whether to release Shift
	 * on the way back. fn_shift_held_count lets us share a single
	 * synthesised Shift across multiple simultaneously-held Fn-shifted
	 * keys.
	 */
	uint32_t		fn_remapped[MATRIX_MAX_COLS];
	uint32_t		fn_shifted[MATRIX_MAX_COLS];
	unsigned int		fn_shift_held_count;
};

struct speedy_mk_remap {
	unsigned short	from;	/* base DT keycode */
	unsigned short	to;	/* alternate keycode emitted under Fn */
	bool		shift;	/* synthesise KEY_LEFTSHIFT alongside @to */
};

/*
 * Fn-shift glyph table. Order is silkscreen-walk (top row left to right,
 * home row, bottom letter row, then the function strip). The base keycode
 * is what the DT keymap reports for that physical key. The alternate
 * keycode + shift bit is what the user's kbd-layer translation expects
 * to see for the printed yellow glyph.
 */
static const struct speedy_mk_remap speedy_mk_fn_remap[] = {
	/* Top row: Q¹ W² E³ R⁴ T⁵ Y⁶ U⁷ I⁸ O⁹ P⁰ -- bare digits */
	{ KEY_Q, KEY_1, false },
	{ KEY_W, KEY_2, false },
	{ KEY_E, KEY_3, false },
	{ KEY_R, KEY_4, false },
	{ KEY_T, KEY_5, false },
	{ KEY_Y, KEY_6, false },
	{ KEY_U, KEY_7, false },
	{ KEY_I, KEY_8, false },
	{ KEY_O, KEY_9, false },
	{ KEY_P, KEY_0, false },
	/* Home row: A# S* D( F) G_ H% J$ K' L" */
	{ KEY_A, KEY_3,          true  },	/* # = Shift+3 */
	{ KEY_S, KEY_8,          true  },	/* * = Shift+8 */
	{ KEY_D, KEY_9,          true  },	/* ( = Shift+9 */
	{ KEY_F, KEY_0,          true  },	/* ) = Shift+0 */
	{ KEY_G, KEY_MINUS,      true  },	/* _ = Shift+- */
	{ KEY_H, KEY_5,          true  },	/* % = Shift+5 */
	{ KEY_J, KEY_4,          true  },	/* $ = Shift+4 */
	{ KEY_K, KEY_APOSTROPHE, false },	/* ' = bare ' */
	{ KEY_L, KEY_APOSTROPHE, true  },	/* " = Shift+' */
	/* Bottom letter row: Z+ X- C= V; B& N: M? */
	{ KEY_Z, KEY_EQUAL,      true  },	/* + = Shift+= */
	{ KEY_X, KEY_MINUS,      false },	/* - = bare - */
	{ KEY_C, KEY_EQUAL,      false },	/* = = bare = */
	{ KEY_V, KEY_SEMICOLON,  false },	/* ; = bare ; */
	{ KEY_B, KEY_7,          true  },	/* & = Shift+7 */
	{ KEY_N, KEY_SEMICOLON,  true  },	/* : = Shift+; */
	{ KEY_M, KEY_SLASH,      true  },	/* ? = Shift+/ */
	/*
	 * Bottom strip: the ".com" (3,6) and "@" (4,6) keycaps both have
	 * base KEY_DOT in DT (the "@" keycap silkscreens "@" alongside
	 * a smiley emoji, but at the kernel level it's just another KEY_DOT
	 * physical row). Fn+. -> KEY_ESC -- gives the slide-out keyboard a
	 * dedicated escape key it otherwise lacks.
	 */
	{ KEY_DOT, KEY_ESC, false },
	/*
	 * Enter has no secondary silkscreen, but the slide-out layout has
	 * no dedicated Menu key either (the on-keycap "menu" word at (3,1)
	 * is remapped to KEY_LEFTCTRL in DT). Use Fn+Enter as a reserved
	 * userspace hook for menu/contextual actions.
	 */
	{ KEY_ENTER, KEY_MENU, false },
};

static const struct speedy_mk_remap *
speedy_mk_fn_remap_lookup(unsigned short kc)
{
	size_t i;

	for (i = 0; i < ARRAY_SIZE(speedy_mk_fn_remap); i++)
		if (speedy_mk_fn_remap[i].from == kc)
			return &speedy_mk_fn_remap[i];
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
	 * Determine whether the slide-out keyboard's dedicated Fn key
	 * (DT maps it to KEY_FN at row 3 col 0) is currently held. Scan
	 * the freshly-computed new_state for any bit whose keycode is
	 * KEY_FN. We do this before emitting changes so a newly-pressed
	 * remapped key in this same poll cycle sees the right Fn state.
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
			bool press;

			if (!(changed & BIT(row)))
				continue;
			code = MATRIX_SCAN_CODE(row, col, kp->row_shift);
			keycode = keycodes[code];
			press = !!(new_state[col] & BIT(row));

			/*
			 * Fn-shift glyph remap: if Fn is held at press time
			 * and this keycode has a silkscreen alternate, emit
			 * the alternate instead (synthesising Shift if the
			 * remap entry requests it). On release we look up the
			 * same entry again so the matching alternate goes up
			 * even if Fn was released before the letter.
			 */
			if (press && fn_now) {
				const struct speedy_mk_remap *r =
					speedy_mk_fn_remap_lookup(keycode);

				if (r) {
					if (r->shift) {
						if (kp->fn_shift_held_count == 0)
							input_report_key(input,
								KEY_LEFTSHIFT, 1);
						kp->fn_shifted[col] |= BIT(row);
						kp->fn_shift_held_count++;
					}
					input_event(input, EV_MSC, MSC_SCAN, code);
					input_report_key(input, r->to, 1);
					kp->fn_remapped[col] |= BIT(row);
					continue;
				}
			}
			if (!press && (kp->fn_remapped[col] & BIT(row))) {
				const struct speedy_mk_remap *r =
					speedy_mk_fn_remap_lookup(keycode);
				bool was_shifted =
					!!(kp->fn_shifted[col] & BIT(row));

				if (r) {
					input_event(input, EV_MSC, MSC_SCAN, code);
					input_report_key(input, r->to, 0);
				}
				kp->fn_remapped[col] &= ~BIT(row);
				if (was_shifted) {
					kp->fn_shifted[col] &= ~BIT(row);
					kp->fn_shift_held_count--;
					if (kp->fn_shift_held_count == 0)
						input_report_key(input,
								 KEY_LEFTSHIFT, 0);
				}
				continue;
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
