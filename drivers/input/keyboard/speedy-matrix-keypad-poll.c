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
	uint32_t		fn_shifted[MATRIX_MAX_COLS];
	unsigned int		fn_shift_held_count;
};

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
	 * Determine whether Fn (KEY_LEFTALT) is currently held by scanning
	 * the freshly-computed new_state for any bit whose keycode is
	 * KEY_LEFTALT. We do this before emitting changes so a newly-pressed
	 * "@" key in this same poll cycle sees the right Fn state.
	 */
	bool fn_now = false;
	for (col = 0; col < kp->col_gpios->ndescs && !fn_now; col++) {
		uint32_t bits = new_state[col];

		while (bits) {
			row = __ffs(bits);
			bits &= ~BIT(row);
			code = MATRIX_SCAN_CODE(row, col, kp->row_shift);
			if (keycodes[code] == KEY_LEFTALT) {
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

			if (keycode == KEY_BACKSLASH && press && fn_now) {
				/* Fn+@ press: synthesise Shift+Backslash. */
				if (kp->fn_shift_held_count == 0)
					input_report_key(input,
							 KEY_LEFTSHIFT, 1);
				input_event(input, EV_MSC, MSC_SCAN, code);
				input_report_key(input, KEY_BACKSLASH, 1);
				kp->fn_shifted[col] |= BIT(row);
				kp->fn_shift_held_count++;
				continue;
			}
			if (keycode == KEY_BACKSLASH && !press &&
			    (kp->fn_shifted[col] & BIT(row))) {
				/* Fn+@ release: emit Backslash up, then
				 * release shared Shift if this was the last
				 * Fn-shifted key held. */
				input_event(input, EV_MSC, MSC_SCAN, code);
				input_report_key(input, KEY_BACKSLASH, 0);
				kp->fn_shifted[col] &= ~BIT(row);
				kp->fn_shift_held_count--;
				if (kp->fn_shift_held_count == 0)
					input_report_key(input,
							 KEY_LEFTSHIFT, 0);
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
