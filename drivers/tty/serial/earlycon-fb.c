// SPDX-License-Identifier: GPL-2.0
/*
 * Generic framebuffer earlycon backend.
 *
 * Renders text to a pre-initialised "simple-framebuffer" device tree node,
 * using a built-in VGA 8x16 font. Intended for platforms where the
 * bootloader has set up a usable framebuffer but Linux has no working
 * UART/earlycon driver yet (HTC Vision / Speedy MSM7x30 is the original
 * motivation).
 *
 * Activates either as `earlycon` (when stdout-path in the device tree
 * points at the simple-framebuffer node) or explicitly via the kernel
 * command line `earlycon=fb`.
 *
 * Modelled on drivers/firmware/efi/earlycon.c, but reads framebuffer
 * geometry from the device tree instead of from EFI screen_info.
 */

#include <linux/console.h>
#include <linux/font.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/of.h>
#include <linux/of_fdt.h>
#include <linux/serial_core.h>
#include <linux/string.h>

#include <asm/early_ioremap.h>

enum fb_format {
	FB_FMT_UNSUPPORTED = 0,
	FB_FMT_R8G8B8,		/* 24bpp, 3 bytes per pixel, R first */
	FB_FMT_X8R8G8B8,	/* 32bpp, RGB in low 24 bits */
};

static phys_addr_t fb_base;
static u32 fb_width, fb_height, fb_stride;
static enum fb_format fb_fmt;
static const struct font_desc *font;
static u32 cur_x, cur_y;

static enum fb_format parse_format(const char *s)
{
	if (!s)
		return FB_FMT_UNSUPPORTED;
	if (!strcmp(s, "r8g8b8"))
		return FB_FMT_R8G8B8;
	if (!strcmp(s, "a8r8g8b8") || !strcmp(s, "x8r8g8b8"))
		return FB_FMT_X8R8G8B8;
	return FB_FMT_UNSUPPORTED;
}

/* Scan callback: find the first simple-framebuffer node. */
static int __init fb_earlycon_scan(unsigned long node, const char *uname,
				   int depth, void *data)
{
	if (!of_flat_dt_is_compatible(node, "simple-framebuffer"))
		return 0;
	*(unsigned long *)data = node;
	return 1;
}

static int __init fb_earlycon_read_node(void)
{
	unsigned long node = 0;
	const __be32 *prop;
	const char *fmt;
	int len;

	of_scan_flat_dt(fb_earlycon_scan, &node);
	if (!node)
		return -ENODEV;

	fb_base = of_flat_dt_translate_address(node);
	if (fb_base == OF_BAD_ADDR)
		return -ENXIO;

	prop = of_get_flat_dt_prop(node, "width", &len);
	if (!prop || len < 4)
		return -EINVAL;
	fb_width = be32_to_cpup(prop);

	prop = of_get_flat_dt_prop(node, "height", &len);
	if (!prop || len < 4)
		return -EINVAL;
	fb_height = be32_to_cpup(prop);

	prop = of_get_flat_dt_prop(node, "stride", &len);
	if (!prop || len < 4)
		return -EINVAL;
	fb_stride = be32_to_cpup(prop);

	fmt = of_get_flat_dt_prop(node, "format", &len);
	fb_fmt = parse_format(fmt);
	if (fb_fmt == FB_FMT_UNSUPPORTED)
		return -EINVAL;

	return 0;
}

static void fb_earlycon_putpixel(void *line, u32 x, bool on)
{
	u32 color = on ? 0x00ffffff : 0x00000000;

	switch (fb_fmt) {
	case FB_FMT_R8G8B8: {
		u8 *p = (u8 *)line + x * 3;
		p[0] = (color >> 16) & 0xff;
		p[1] = (color >> 8)  & 0xff;
		p[2] =  color        & 0xff;
		break;
	}
	case FB_FMT_X8R8G8B8: {
		u32 *p = (u32 *)line + x;
		*p = color;
		break;
	}
	default:
		break;
	}
}

static void fb_earlycon_render_char(void *line, u32 px, u8 ch, u32 row)
{
	unsigned int bytes = BITS_TO_BYTES(font->width);
	const u8 *src = font->data + ch * font->height * bytes + row * bytes;
	u32 m;

	for (m = 0; m < font->width; m++) {
		u8 x = src[m / 8];
		bool on = (x >> (7 - (m % 8))) & 1;

		fb_earlycon_putpixel(line, px + m, on);
	}
}

static void fb_earlycon_clear_row(u32 y_start, u32 rows)
{
	void *mem;
	u32 i;

	for (i = 0; i < rows; i++) {
		mem = early_memremap(fb_base + (y_start + i) * fb_stride,
				     fb_stride);
		if (!mem)
			return;
		memset(mem, 0, fb_stride);
		early_memunmap(mem, fb_stride);
	}
}

/*
 * Paint the entire framebuffer with a solid byte pattern. Used as a "we got
 * this far" beacon at the start of setup so a user can confirm earlycon
 * activated even if the kernel hangs immediately afterwards.
 *
 * 0xff produces white on r8g8b8 and x8r8g8b8; the colour itself isn't
 * important, only that it visibly displaces whatever splash the bootloader
 * left on the screen.
 */
static void fb_earlycon_flash(u8 byte)
{
	void *mem;
	u32 i;

	for (i = 0; i < fb_height; i++) {
		mem = early_memremap(fb_base + i * fb_stride, fb_stride);
		if (!mem)
			return;
		memset(mem, byte, fb_stride);
		early_memunmap(mem, fb_stride);
	}
}

static void fb_earlycon_scroll(void)
{
	void *dst, *src;
	u32 i;

	for (i = 0; i + font->height < fb_height; i++) {
		dst = early_memremap(fb_base + i * fb_stride, fb_stride);
		if (!dst)
			return;
		src = early_memremap(fb_base + (i + font->height) * fb_stride,
				     fb_stride);
		if (!src) {
			early_memunmap(dst, fb_stride);
			return;
		}
		memcpy(dst, src, fb_stride);
		early_memunmap(src, fb_stride);
		early_memunmap(dst, fb_stride);
	}

	fb_earlycon_clear_row(fb_height - font->height, font->height);
}

static void fb_earlycon_putchar(u8 ch)
{
	void *line;
	u32 row;

	if (ch == '\n' || cur_x + font->width > fb_width) {
		cur_x = 0;
		cur_y += font->height;
		if (cur_y + font->height > fb_height) {
			fb_earlycon_scroll();
			cur_y -= font->height;
		}
		if (ch == '\n')
			return;
	}
	if (ch == '\r') {
		cur_x = 0;
		return;
	}
	if (ch < 32 || ch >= 127)
		ch = '?';

	for (row = 0; row < font->height; row++) {
		line = early_memremap(fb_base + (cur_y + row) * fb_stride,
				      fb_stride);
		if (!line)
			return;
		fb_earlycon_render_char(line, cur_x, ch, row);
		early_memunmap(line, fb_stride);
	}
	cur_x += font->width;
}

static void fb_earlycon_write(struct console *con, const char *s,
			      unsigned int n)
{
	while (n--)
		fb_earlycon_putchar(*s++);
}

static int __init fb_earlycon_setup(struct earlycon_device *device,
				    const char *opt)
{
	int ret;

	ret = fb_earlycon_read_node();
	if (ret)
		return ret;

	font = find_font("VGA8x16");
	if (!font)
		font = get_default_font(fb_width, fb_height, NULL, NULL);
	if (!font)
		return -ENODEV;

	cur_x = 0;
	cur_y = 0;

	/*
	 * Early visual heartbeat: paint the screen white, then black, before
	 * any text is rendered. This displaces the bootloader splash so a
	 * user can confirm at a glance that the kernel reached earlycon
	 * setup, even if it hangs immediately afterwards. The double-flip
	 * is intentional: a single clear could be confused with a blank
	 * screen caused by a panel-off issue.
	 */
	fb_earlycon_flash(0xff);
	fb_earlycon_flash(0x00);
	fb_earlycon_flash(0xff);
	fb_earlycon_flash(0x00);

	device->con->write = fb_earlycon_write;
	return 0;
}
OF_EARLYCON_DECLARE(fb, "simple-framebuffer", fb_earlycon_setup);
EARLYCON_DECLARE(fb, fb_earlycon_setup);
